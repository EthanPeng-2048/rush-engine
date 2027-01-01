module;
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exstl/errors.hpp>
#include <memory>
#include <string>
#include <utility>
#include <vector>

export module rush.engine.audio;

import rush.engine.core;

// 音频 DSP 核心（docs/audio.md）。
//
// 分层：本模块只有"状态 + 时间步 -> 采样"。它不碰设备、不读真实时钟、没有全局
// 单例、不 include 游戏层任何东西，所以同一组输入逐位可复现，apex-tests 能逐采样
// 比对。设备层（miniaudio 真设备 / 离线抓取设备）在游戏层实现 IAudio，把控制量
// 塞进来、把交织立体声取走。
//
// 可替换部件（每件先有接口、后有两个实现）：
//   INoiseSource    白噪          / 一阶粉化波表噪声
//   ISoundSource    8 个声源      （发动机/涡轮/ERS/轮胎/风/事件/传动/邻车）
//   IBusProcessor   真峰值限幅器   / 直通
//   IReverb   Schroeder 轻混响    / 无混响
//   IAudio（游戏层） miniaudio 设备 / 离线抓取设备
//
// 所有音色参数来自 assets/audio/*.csv（字段表见 docs/audio.md §4）。.cpp 里没有
// 音色数字，也没有 "if (品牌 == X)" 这类分支：季节/挡位这类差异是**数据前缀**，
// 走同一套查表。
export namespace apex {

// 邻车声源的上限（超出的邻车不发声，设备层负责挑最近的那几个）。
inline constexpr int kAudioMaxNeighbors = 6;

// --------------------------------------------------------------------- 数据 --

// assets/audio/engine_harmonics.csv 的一行：点火频率的整数阶谐波。
struct EngineHarmonicRow {
    float order = 1.f;      // 点火频率的倍数（0.5 = 次阶轰鸣）
    float amplitude = 0.f;  // 相对幅度
    float phaseDeg = 0.f;   // 相位（决定排气脉冲的"方"度）
    float loadSlope = 0.f;  // 幅度对节气门的斜率（1.0 = 满油门 +100%）
    float roughness = 0.f;  // 燃烧粗糙感权重（灌进噪声带）
};

// assets/audio/events.csv 的一行：一次性事件（路肩/触底/碰撞/换挡/UI）。
struct EventRow {
    std::string kind;
    float gain = 0.f;
    float noiseHz = 900.f;     // 噪声带中心
    float noiseQ = 1.2f;
    float toneHz = 90.f;       // 低频"闷响"分量
    float toneDecayS = 0.06f;
    float decayS = 0.12f;      // 噪声包络衰减
    float attackS = 0.002f;    // 起振（不许有咔嗒声）
};

// assets/audio/engine_level.csv 的一行：转速 -> 发动机总线响度。
struct LevelPoint {
    float rpm = 0.f;
    float gainDb = 0.f;
};

// 数据表的唯一容器。缺文件 = 硬错误（不提供"默认音色"兜底，AP-10）。
class AudioTables {
public:
    static rush::Result<AudioTables> Load(const std::string& scalarCsv,
                                          const std::string& harmonicsCsv,
                                          const std::string& eventsCsv,
                                          const std::string& levelCsv);

    // 标量键（sources.csv / mix.csv 的 key,value）。false = 没有这个键。
    bool Find(const char* key, float& out) const;
    float GetOr(const char* key, float fallback) const;
    // 转速-响度曲线（分段线性，表外取端点值）。
    float LevelDb(float rpm) const;
    const std::vector<EngineHarmonicRow>& Harmonics() const { return harmonics_; }
    const EventRow* FindEvent(const char* kind) const;

private:
    std::vector<std::pair<std::string, float>> scalars_;
    std::vector<EngineHarmonicRow> harmonics_;
    std::vector<EventRow> events_;
    std::vector<LevelPoint> level_;
};

// 必需键读取器：每个声源把依赖的键名报上来，缺任何一个都让 Prepare() 失败并把
// 键名带进错误里。禁止"取不到就当 0"（AP-10：不许静默失效）。
class ParamSet {
public:
    explicit ParamSet(const AudioTables& tables) : tables_(tables) {}

    float Req(const char* key) {
        float value = 0.f;
        if (!tables_.Find(key, value)) Fail(key);
        return value;
    }
    float Opt(const char* key, float fallback) const {
        float value = fallback;
        tables_.Find(key, value);
        return value;
    }
    void Fail(const char* key) {
        if (failed_) return;
        failed_ = true;
        why_ = std::string("missing audio data key '") + key + "'";
    }
    bool Failed() const { return failed_; }
    const std::string& Why() const { return why_; }

private:
    const AudioTables& tables_;
    bool failed_ = false;
    std::string why_;
};

// ------------------------------------------------------------------ 控制量 --

// 一个控制块（默认 128 采样）的车辆状态。设备层每块填一次。
struct AudioSourceInput {
    float rpm = 0.f;
    float throttle = 0.f;      // 0..1
    float brake = 0.f;         // 0..1
    float speed = 0.f;         // m/s
    float slipRatio = 0.f;     // 四轮极值（负 = 锁死方向）
    float slipAngleDeg = 0.f;  // 四轮最大滑移角
    float ersKw = 0.f;         // 部署为正、回收为负
    float lateralG = 0.f;
    int gear = 1;              // 1..N，0 = 倒挡
    bool lockup = false;       // 有轮子处于锁死
    bool grounded = true;
    float trackside = 0.f; // 0 open field, 1 alongside occupied stands
};

// 混音总线。表计与独奏（测量）都按这个顺序。
enum class AudioBus : std::uint8_t { Engine = 0, Tyre, Wind, Events, Neighbor, Count };

// 一次性事件种类。表行按 kind 名字查（assets/audio/events.csv）。
enum class AudioEventKind : std::uint8_t {
    Kerb = 0,      // 路肩接触
    BottomOut,     // 悬挂触底
    Collision,     // 车体碰撞
    GearShift,     // 换挡
    UiClick,       // 界面
    Count,
};

struct AudioEvent {
    AudioEventKind kind = AudioEventKind::Kerb;
    float strength = 0.f;    // 0..1
    std::uint32_t seed = 0;  // 随机相位；同一 seed 逐位相同（确定性要求）
};

// 一辆邻车。distance/closing 由游戏层按本车坐标系算好。
struct AudioNeighborInput {
    float distanceM = 0.f;
    float closingMps = 0.f;   // 径向速度，正在接近为正
    float speedMps = 0.f;
    float rpm = 0.f;
    float throttle = 0.f;
    float azimuthDeg = 0.f;   // 方位（0 = 正前方，+90 = 左）
    float elevationDeg = 0.f;
    int sourceId = 0;  // stable roster slot within a race
    bool active = false;
};

// ------------------------------------------------------------------ 基础件 --

enum class FilterType : std::uint8_t { LowPass, HighPass, BandPass, Peak };

// RBJ 双二阶。系数与状态分离，可以在控制率上随时换中心频率/Q。
class Biquad {
public:
    void Configure(FilterType type, double sampleRate, double freqHz, double q,
                   double gainDb = 0.0);
    void Reset();
    float Process(float x);
    bool Active() const { return active_; }

private:
    double b0_ = 1.0, b1_ = 0.0, b2_ = 0.0, a1_ = 0.0, a2_ = 0.0;
    double z1_ = 0.0, z2_ = 0.0;
    bool active_ = false;
};

// 一阶平滑跟随器：上升/下降时间常数分开。涡轮迟滞、增益去拉链都用它。
// 两种时间基准：Configure() 是**每采样**调用一次；ConfigureInterval() 是**每
// dt 秒**调用一次（控制率上的平滑，系数按 dt 而不是按 1/采样率算——两者混用会
// 让时间常数差 128 倍）。
class OnePoleLag {
public:
    void Configure(double sampleRate, double tauUpS, double tauDownS);
    void ConfigureInterval(double dtSeconds, double tauUpS, double tauDownS);
    void Reset(float value);
    float Process(float target);
    float Value() const { return value_; }

private:
    void SetCoefficients(double dtSeconds, double tauUpS, double tauDownS);
    double up_ = 1.0;
    double down_ = 1.0;
    float value_ = 0.f;
};

// 4 倍过采样的真峰值估计器（12 抽头 Hann 窗 sinc）。限幅器与表计用同一份
// 实现：判据量的就是限幅器盯着的那个量（docs/audio.md §5）。
class TruePeakInterpolator {
public:
    void Reset();
    // 推入一个采样，返回 [上一采样, 本采样] 之间 4 个子采样的最大绝对值。
    float Push(float x);

private:
    float hist_[16]{};
    int idx_ = 0;
    double coeff_[4][12]{};
    bool ready_ = false;
};

// 噪声发生器（可替换部件 #1）。
class INoiseSource {
public:
    virtual ~INoiseSource() = default;
    virtual void Reset(std::uint32_t seed) = 0;
    virtual float Next() = 0;  // -1..1
};

std::unique_ptr<INoiseSource> MakeWhiteNoise(std::uint32_t seed);
std::unique_ptr<INoiseSource> MakePinkNoise(std::uint32_t seed);

// --------------------------------------------------------------------- 声源 --

// 所有声源共用：Prepare 读数据、SetInput 收控制量、Render 叠加进单声道总线缓冲
// （只做 dst[i] += ...，声像/总线增益/限幅在 AudioEngine 里）。
class ISoundSource {
public:
    virtual ~ISoundSource() = default;

    virtual const char* Name() const = 0;
    virtual AudioBus Bus() const = 0;

    // false 时 why 里是缺的键或非法表行；绝不静默降级。
    virtual bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) = 0;

    // 数据/季节切换后重新读表（ERS 的 2025/2026 规则差异走这里）。
    virtual void Reload(const AudioTables& tables) {}

    // 变体选择（季节/车型）：只在数据表里换前缀，不写 if (车 == X)。默认忽略。
    virtual void SetVariant(const char* name) {}

    virtual void Reset() = 0;
    virtual void SetInput(const AudioSourceInput& input) = 0;
    virtual void Render(float* dst, int frames) = 0;

    // 表计用（不参与 DSP）：涡轮 = 归一化转速，ERS = 功率比，邻车 = 多普勒比。
    virtual float MeterValue() const { return 0.f; }
};

// 事件声源的触发口（与 ISoundSource 分开，是因为"能触发"不是每个声源都有）。
class IEventSink {
public:
    virtual ~IEventSink() = default;
    virtual void Trigger(const AudioEvent& event) = 0;
    virtual std::uint32_t Pending() const = 0;
};

// 邻车声源的写入口。
class INeighborSink {
public:
    virtual ~INeighborSink() = default;
    virtual int Capacity() const = 0;
    virtual void SetSide(float* side) = 0;
    virtual void Set(int index, const AudioNeighborInput& input) = 0;
};

std::unique_ptr<ISoundSource> MakeEngineVoice();
std::unique_ptr<ISoundSource> MakeTurboVoice();
std::unique_ptr<ISoundSource> MakeErsVoice();
std::unique_ptr<ISoundSource> MakeTyreVoice();
std::unique_ptr<ISoundSource> MakeWindVoice();
std::unique_ptr<ISoundSource> MakeGearboxVoice();
std::unique_ptr<ISoundSource> MakeEventVoice(IEventSink** sinkOut);
std::unique_ptr<ISoundSource> MakeNeighborVoice(INeighborSink** sinkOut);

// ------------------------------------------------------------- 总线处理器 --

// 总线末端处理器（可替换部件 #3）：真峰值限幅 / 直通。
class IBusProcessor {
public:
    virtual ~IBusProcessor() = default;
    virtual void Reset() = 0;
    virtual void Process(float* stereo, int frames) = 0;
    virtual float GainReductionDb() const = 0;
};

std::unique_ptr<IBusProcessor> MakeTruePeakLimiter(const AudioTables& tables, float sampleRate,
                                                   std::string& why);
std::unique_ptr<IBusProcessor> MakeBypassProcessor();

// 轻混响（可替换部件 #4）：Schroeder 梳状+全通 / 无混响。
class IReverb {
public:
    virtual ~IReverb() = default;
    virtual bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) = 0;
    virtual void Reset() = 0;
    // wet = 0 时直通（"可选轻混响"就是这么关掉的）。
    virtual void Process(float* stereo, int frames, float wet) = 0;
};

std::unique_ptr<IReverb> MakeSchroederReverb();
std::unique_ptr<IReverb> MakeNullReverb();

// --------------------------------------------------------------- 混音核心 --

class AudioEngine {
public:
    struct Config {
        std::string scalarCsv;     // assets/audio/sources.csv
        std::string harmonicsCsv;  // assets/audio/engine_harmonics.csv
        std::string eventsCsv;     // assets/audio/events.csv
        std::string levelCsv;      // assets/audio/engine_level.csv
        int sampleRate = 48000;
        int blockFrames = 128;     // 控制率 = sampleRate / blockFrames
        std::uint32_t seed = 0x5eed1234u;
        std::string ersSeason = "2025";
    };

    struct Meters {
        float truePeakDb = -160.f;                            // 末级真峰值
        float limiterGrDb = 0.f;                              // 限幅器压了多少 dB
        float busPeakDb[static_cast<int>(AudioBus::Count)]{}; // 各总线块峰值
        std::uint32_t eventsRendered = 0;
        std::uint32_t eventsDropped = 0;
        int activeNeighbors = 0;
        float dopplerRatio = 1.f;   // 最近邻车的多普勒系数（实测量，非设定值）
        float turboSpeed = 0.f;     // 涡轮归一化转速（迟滞的实测量）
        float ersPowerFrac = 0.f;   // ERS 功率比（= 0 表示没在部署/回收）
    };

    static rush::Result<std::unique_ptr<AudioEngine>> Create(const Config& config);
    ~AudioEngine();

    AudioEngine(const AudioEngine&) = delete;
    AudioEngine& operator=(const AudioEngine&) = delete;

    int SampleRate() const;
    int BlockFrames() const;

    void SetInput(const AudioSourceInput& input);
    void SetErsSeason(const char* season);
    void SetMasterVolume(float volume);   // 0..1

    // 测量/调试：按名字静音单个声源（例如只留发动机量转速-响度曲线）。总线增益
    // 与声像只来自数据表，所以没有运行时的 SetBusGain/SetBusSolo——少一个能被
    // 误用成"调音色"的口子。
    void SetSourceMute(const char* name, bool muted);

    void SetLimiterEnabled(bool on);
    void SetReverbWet(float wet);

    // 事件可在任意线程推入；渲染块边界被取走，所以事件延迟 ≤ 一块。
    void PushEvent(const AudioEvent& event);
    void SetNeighbor(int index, const AudioNeighborInput& input);

    // 渲染交织立体声（任意帧数；内部按 blockFrames 切块）。
    void RenderInterleaved(float* stereo, int frames);

    const Meters& GetMeters() const;
    void ResetMeters();
    // 清声源/滤波/限幅器状态（保留数据与设置），确定性测试用。
    void ResetState();

private:
    AudioEngine();
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace apex
