module;
#include <array>
#include <string>
#include <vector>
#include <cstdint>
#include <exstl/errors.hpp>

export module rush.engine.lapsim;

import rush.engine.core;
import rush.engine.track;
// CarSpec → VehicleParams 的桥要见车辆参数集（physics）。方向是 lapsim → physics：
// track 已 import physics，physics 反过来 import lapsim 会成环，所以桥只能放这一层。
import rush.engine.physics;

// L2 圈速标尺（docs/physics-v3.md §4）：在 Track 的中线上算准静态速度剖面
// （弯道半径定侧向极限 → 牵引/制动/阻力定纵向加减速 → 前向-后向传播），再把
// 剖面交给一个纯追踪驾驶员消费。
//
// 三条硬规矩：
//  1. **车是数据**：两套车 = 同一份实现 + 两份 CarSpec（assets/cars/*.csv）。
//     这个文件里不许出现"if (season == 2025)"这类分支。
//  2. **几何只有一份**：位置/曲率全部来自 Track（Track::PositionAt），不另存
//     中线、不另算一条走线（AP-01）。走线优化明确不做（docs §5：要标尺不要最优圈）。
//  3. **驾驶员不按车调**：纯追踪的前视距离只由速度定，控制器参数在 CarSpec 之外。
//
// 输出（圈速 / 分段时间 / 尾速 / 弯心速度）是门禁读的唯一来源。
export namespace apex {

// 一套车的物理输入。字段与 assets/cars/<label>.csv 一一对应，单位与真实依据
// 写在那份 CSV 的第四列（assets/cars/README.md 有字段表）。
struct CarSpec {
    std::string label;

    // 质量与几何（几何字段只进报告：QSS 不做转向几何）
    float mass = 800.f;              // kg，含车手
    float wheelbase = 3.60f;         // m
    float width = 2.00f;             // m

    // 轮胎：μ(Fz) = muPeak * (Fz/fzRef)^-loadExp（单轮载荷，峰值摩擦）。
    // 峰值律本身在 `rush.engine.physics` 的 TireLaw 里（驾驶侧与标尺共用同一支）；
    // 这里的三个数是 CSV 的口径，进模型时换成力指数 loadExp = 1 - n。
    float muPeak = 1.55f;            // –
    float fzRef = 2000.f;            // N，单轮参考载荷
    float loadExp = 0.26f;           // – ，>0 表示载荷越大 μ 越低
    float muLonRatio = 1.0f;         // 纵向峰值 / 横向峰值

    // 气动：力 = q * ClA（下压）/ q * CdA（阻），q = 0.5*rho*v^2
    float claCorner = 6.60f;         // m^2
    float cdaCorner = 1.72f;         // m^2
    float claStraightRatio = 1.0f;   // – ，低阻位（X 模式 / DRS）乘系数
    float cdaStraightRatio = 1.0f;   // –
    bool activeAero = false;         // 2026：按曲率自动 Z↔X
    bool drs = false;                // 2025：只在 DRS 区可用（杆位无前车 → 关）
    float actuatorMs = 0.f;          // ms，模式切换最小驻留时间（规则 ≤400）
    float straightRadius = 400.f;    // m，低阻位启用半径阈值

    // 动力：ICE 功率 + MGU-K 部署功率；部署受每圈电量预算约束（见 §ERS 能量账）
    float icePowerKw = 620.f;        // kW
    float ersDeployKw = 120.f;       // kW，MGU-K 峰值
    float ersRegenKw = 120.f;        // kW，制动回收峰值
    float ersEnergyMJ = 4.0f;        // MJ，ES 每圈可部署的电量
    float ersRecoverMJ = 2.0f;       // MJ，每圈可回收的电量（规则上限）
    // true = MGU-H 直供 MGU-K（2025）：129 kW 可连续用，ES 的 4 MJ 只是电池那条路；
    // false = 电全部来自 ES（2026，无 MGU-H）：部署总量 ≤ 回收到的电量。
    bool ersContinuous = true;

    // 传动 / 制动
    float driveShare = 0.545f;       // – ，后轴静态载荷比
    float brakeDecelCapG = 5.5f;     // g，制动系统/稳定性上限
    float rollingResistance = 0.012f;  // –

    float PowerW() const { return (icePowerKw + ersDeployKw) * 1000.f; }
};

// 一辆车的整圈结果。
struct LapSimCorner {
    int index = 0;             // 1 起的弯序号
    float apexDistance = 0.f;  // m，沿弧长
    float apexSpeedKmh = 0.f;
    float radius = 0.f;        // m，弯心曲率半径
    float timeFromPrev = 0.f;  // s，从上一个弯心（首弯从起点）到这里
};

struct LapSimSegment {
    float distance = 0.f;      // m
    float speed = 0.f;         // m/s
    // 下面四个是这一点的**状态**，不是另一套物理：拿来做 --lap-sim-trace 导出，
    // 让"我们的剖面"和真实遥测能逐点对齐（docs/lap-sim-trace.md）。
    bool lowDrag = false;      // 低阻位（X 模式 / DRS）在这段是否启用
    bool deploy = false;       // MGU-K 在这段是否部署
    float availAccel = 0.f;    // m/s^2，引擎全力时的可用纵向加速度（减完阻力）
    float thrust = 0.f;        // N，可用推力（减阻力之前）
};

struct LapSimResult {
    bool ok = false;
    std::string error;
    std::string carLabel;
    std::string mapName;

    float trackLength = 0.f;       // m
    float lapTime = 0.f;           // s
    std::array<float, 3> sector{}; // s，按 zones.csv 的 sector 切分（缺省按 1/3）
    float topSpeedKmh = 0.f;
    float topSpeedAt = 0.f;        // m
    float minSpeedKmh = 0.f;
    float minSpeedAt = 0.f;        // m
    int straightModeSamples = 0;   // 低阻位覆盖的样品数（诊断：模式有没有接上）
    float deployEnergyMJ = 0.f;    // 本圈电侧用掉的能量（总）
    float deployFromEsMJ = 0.f;    // 其中经过电池（ES）的那部分：门禁只对这一条
    float recoverEnergyMJ = 0.f;   // 本圈制动回收到的能量
    float deployBudgetMJ = 0.f;    // 允许部署的能量（ES 规则值 / 回收到的电量）
    int deploySamples = 0;         // 开部署的样品数
    int cornerCandidates = 0;      // 剖面里的候选局部极小总数（> 弯数时说明有噪声）

    std::vector<LapSimCorner> corners;
    std::vector<LapSimSegment> profile;   // 完整剖面，门禁/调试用
};

// 一条"这台车在这条赛道上的真实圈速"记录，来自 assets/maps/<map>/lap_reference.csv。
// 它是**门禁阈值**，不是物理输入：模型跑出来的圈速要和它比。放在地图里是因为
// 杆位是"赛道 × 赛季"的事实，不属于 CarSpec（那份文件只描述车）。
struct LapReference {
    std::string season;   // "2025" / "2026"，与 assets/cars/<season>.csv 同名
    float windowLo = 0.f; // s，窗口下沿
    float windowHi = 0.f; // s，窗口上沿
    float pole = 0.f;     // s，真车杆位（报告里打 err）
};

// 读 `assets/maps/<map>/lap_reference.csv`。缺文件、缺列、重复赛季一律报错：
// 没有标尺就不能声称"标定过"（AP-10，静默用默认值等于没标定）。
[[nodiscard]] rush::Result<std::vector<LapReference>> LoadLapReference(const std::string& path);

// 读一份 CarSpec。字段名与 assets/cars/README.md 的表一致；未知字段报错（拼错
// 的名字不许静默变成默认值 —— 那等于用旧数据跑新模型）。
// seenKeys：可选出参，带回本文件里真的出现过的字段名。桥接层用它对"CSV 里没写的
// 字段"逐个点名（缺字段不许静默吃 CarSpec 的默认值）。
[[nodiscard]] rush::Result<CarSpec> LoadCarSpec(const std::string& path,
                                                std::vector<std::string>* seenKeys = nullptr);

// **驾驶车**的参数集（不是标尺车）：把 assets/cars/<season>.csv 的规则数据接到
// VehicleParams 上，让玩家开的那台车与 --lap-sim 用的是同一份真实数据。
//   season  : "2025" / "2026"，由调用方的 [season] 开关决定
//   base    : 内置默认值；文件缺失/字段缺失时**回退到它并按字段打印警告**
// 返回值永远是 base 或 base+已读到的字段，绝不返回"半个默认值而不说话"。
[[nodiscard]] VehicleParams VehicleParamsForSeason(const std::string& season,
                                                   const VehicleParams& base);

// 在一条走廊上跑单圈。step 是弧长采样步长 [m]，curvatureHalfWindow 是求曲率的
// 半基线 [m]（切线与 i±half 两点的连线夹角，见 docs/lap-sim-model.md §3）。
[[nodiscard]] LapSimResult SimulateLap(const Track& track, const CarSpec& spec,
                                       float step = 2.f, float curvatureHalfWindow = 6.f,
                                       int corridorId = 0);

// 剖面 → 弯。弯的定义是这个模型自己的：速度剖面的局部极小，且从弯心到两侧
// ±120 m 之内的最高速度至少掉了 minDropKmh —— 直道上的平台不会被当成弯。
// 候选多于 maxCorners 时取**下降幅度最大的前 maxCorners 个**：SIC 官方 16 弯是
// 赛道事实，用它当输入比自己拍一个阈值干净（候选总数会一起打印出来）。
std::vector<LapSimCorner> DetectCorners(const std::vector<LapSimSegment>& profile,
                                        float minGapMeters = 50.f,
                                        int maxCorners = 16,
                                        float minDropKmh = 6.f);

}  // namespace apex
