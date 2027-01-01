module;
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

module rush.engine.audio;

// 发动机声源（docs/feel-metrics.md §4 第一行）。
//
// 点火频率 f = rpm/60 × 气缸数 × 2 / 冲程数（1.6 L V6 四冲程 = 每转 3 次点火）。
// 音色 = 半阶/整数阶谐波叠加，每阶的幅度、相位、随油门的变化率、燃烧噪声权重全部
// 来自 assets/audio/engine_harmonics.csv；整体响度来自 engine_level.csv 的
// 转速-响度曲线。粗糙感 = 与点火同步的带通噪声 + 逐循环频率抖动（确定性 RNG，
// 逐位可复现）。
namespace apex {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr int kMaxHarmonics = 32;
// Reset() 里要做一次控制量更新，但那时还没有块长；用引擎默认块长（128 @48 kHz）。
constexpr float kNominalBlockS = 128.f / 48000.f;

class EngineVoice final : public ISoundSource {
public:
    const char* Name() const override { return "engine"; }
    AudioBus Bus() const override { return AudioBus::Engine; }

    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) override {
        if (sampleRate <= 0.f) {
            why = "engine: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        tables_ = &tables;
        ParamSet params(tables);

        const float cylinders = params.Req("engine.cylinders");
        const float strokes = params.Req("engine.strokes");
        gain_ = params.Req("engine.gain");
        roughGain_ = params.Req("engine.rough_gain");
        roughOrder_ = params.Req("engine.rough_order");
        roughQ_ = params.Req("engine.rough_q");
        jitter_ = params.Req("engine.jitter");
        maxHzFrac_ = params.Req("engine.harmonics_max_hz_frac");
        rpmLagTau_ = params.Req("engine.rpm_lag_s");
        levelGain_ = params.Req("engine.level_gain");
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        if (cylinders < 1.f || strokes < 2.f) {
            why = "engine: cylinders/strokes out of range";
            return false;
        }
        if (tables.Harmonics().empty()) {
            why = "engine: harmonic table is empty";
            return false;
        }

        ignitionsPerRev_ = cylinders * 2.f / strokes;
        harmonics_.assign(tables.Harmonics().begin(), tables.Harmonics().end());
        if (harmonics_.size() > static_cast<std::size_t>(kMaxHarmonics)) {
            harmonics_.resize(static_cast<std::size_t>(kMaxHarmonics));
        }

        // A reflected pressure wave returns after a round trip along the
        // exhaust. Size the delay once. No allocation in the device callback.
        const float travel = params.Opt("engine.pipe_roundtrip_ms", 3.2f);
        if (!(travel >= .25f && travel <= 30.f)) {
            why = "engine.pipe_roundtrip_ms out of range";
            return false;
        }
        pipe_.resize(static_cast<size_t>(sr_ * travel * .001f));
        noise_ = MakeWhiteNoise(0x1f1e2d3cu);
        gainLag_.Configure(sr_, 0.015, 0.015);
        Reset();
        return true;
    }

    void Reset() override {
        theta_ = 0.0;
        firing_ = 0;
        cycleStrength_ = 1.f;
        pulseStrength_ = 1.f;
        pipeIndex_ = 0;
        for (float& sample : pipe_) sample = 0.f;
        exhaustAir_.Configure(FilterType::BandPass,sr_,3100.f,.78f);
        exhaustAir_.Reset();
        intake_.Configure(FilterType::BandPass,sr_,365.f,.84f);
        intake_.Reset();
        pulseLag_.Configure(sr_,.00031f,.00055f);
        pulseLag_.Reset(1.f);
        pop_ = popPhase_ = 0.f;
        popDecay_ = std::exp(-1.f/(sr_*.022f));
        gear_ = -1;
        cut_ = lift_ = lastLoad_ = previousHz_ = 0.f;
        cutDecay_ = std::exp(-1.f/(sr_*.030f));
        liftDecay_ = std::exp(-1.f/(sr_*.115f));
        exhaust_.Configure(FilterType::BandPass,sr_,840.f,.82f);
        exhaust_.Reset();
        cycleMul_ = 1.f;
        rng_ = 0x9e3779b9u;
        // 输入也清掉：Reset 之后不许再看上一场的车辆状态，否则"两个实例同脚本"
        // 会因为残留 rpm 不同而在第一个块就分叉（实测踩过）。
        input_ = AudioSourceInput{};
        // 平滑状态一律从 0 起（不是从"上一场的输入"起）：Reset 的语义是"回到刚
        // 创建"，所以不许读 input_ 的历史值，否则两个实例同脚本跑不出逐位相同。
        rpmLag_.Reset(0.f);
        loadLag_.Reset(0.f);
        gainLag_.Reset(0.f);
        rough_.Reset();
        if (noise_) noise_->Reset(0x1f1e2d3cu);
        UpdateBlock(kNominalBlockS);
    }

    void SetInput(const AudioSourceInput& input) override { input_ = input; }

    void Render(float* dst, int frames) override {
        const float dt = frames > 0 ? static_cast<float>(frames) / sr_ : 0.f;
        UpdateBlock(dt);
        for (int i = 0; i < frames; ++i) {
            // Interpolate pitch through the audio block instead of stepping it.
            const float hz = previousHz_ + (fireHz_-previousHz_)*(i+1.f)/frames;
            theta_ += kTwoPi * hz * cycleMul_ / sr_;
            if (theta_ >= kTwoPi) {
                theta_ -= kTwoPi;
                firing_ = (firing_ + 1) % 6;
                // 逐循环抖动：每次点火循环换一个频率微扰，听感上是"喘"而不是
                // 整体音高抖动。RNG 是对象私有的，所以逐位可复现。
                rng_ = rng_ * 1664525u + 1013904223u;
                const float r = static_cast<float>(rng_ >> 8) / 8388608.f - 1.f;
                cycleMul_ = 1.f + jitter_ * r;
                // Uneven runner lengths and combustion pressure break up the
                // otherwise perfectly periodic high-rpm oscillator.
                constexpr float runner[6] = {1.15f, .89f, .96f, 1.11f, .95f, .94f};
                cycleStrength_ = runner[firing_] * (1.f + .24f*r);
                pulseStrength_ = lift_ * (r > .64f ? 1.f : .08f);
            }

            // Half orders need two firings to complete their period.
            const float theta = static_cast<float>(theta_ + (firing_ % 2 ? kTwoPi : 0.));
            const float crank = static_cast<float>((theta_+firing_*kTwoPi)/6.);
            float sum = 0.f;
            for (int k = 0; k < count_; ++k) sum += amp_[k] * std::sin(order_[k] * theta + phase_[k]);

            // 燃烧粗糙感：噪声带中心跟着点火频率走，并随点火相位起伏。
            const float white = noise_->Next();
            const float rough = rough_.Process(white);
            const float pulse = .5f+.5f*std::sin(theta);
            const float exhaust = exhaust_.Process(white);
            const float pressure = pulseLag_.Process(cycleStrength_);
            sum *= pressure;
            sum += .13f*std::sin(2.f*crank) + .085f*std::sin(4.f*crank+.43f);
            sum += intake_.Process(white)*(.72f+.54f*loadLag_.Value());
            sum += rough * noiseGain_ * (.30f+.70f*pulse);
            sum += exhaust * (.35f+lift_*1.4f) * (.4f+pulse);
            const float blast = exhaustAir_.Process(white);
            sum += blast * (.11f+.28f*loadLag_.Value()+pulseStrength_) * (.4f+pulse);
            const float reflected = pipe_[pipeIndex_];
            pipe_[pipeIndex_] = .43f*sum - .32f*reflected;
            if (++pipeIndex_ == pipe_.size()) pipeIndex_=0;
            sum = (.92f*sum + .33f*reflected) * (1.f-cut_);
            // Short pressure pulse with falling resonance on hot overrun.
            if (pop_ > .0001f) {
                popPhase_ += kTwoPi * (92.f + 130.f*pop_) / sr_;
                sum += pop_ * (.68f*std::sin(popPhase_) + .82f*blast);
                pop_ *= popDecay_;
            }
            cut_ *= cutDecay_;
            lift_ *= liftDecay_;

            dst[i] += sum * gainLag_.Process(gainTarget_);
        }
        previousHz_ = fireHz_;
    }

private:
    void UpdateBlock(float dt) {
        // rpm/load 的平滑是"每块一次"，所以时间常数必须按块时长换算，不是按
        // 1/采样率（混用会让时间常数差 128 倍，实测把 6000 rpm 的读数拖到 9000+）。
        rpmLag_.ConfigureInterval(dt, rpmLagTau_, rpmLagTau_);
        loadLag_.ConfigureInterval(dt, 0.02, 0.02);
        const float rpm = rpmLag_.Process(input_.rpm);
        float load = input_.throttle;
        if (load < 0.f) load = 0.f;
        if (load > 1.f) load = 1.f;
        if (gear_ >= 1 && input_.gear > gear_ && lastLoad_ > .3f) cut_ = .86f;
        if (lastLoad_ - load > .2f && rpm > 5000.f) lift_ = lastLoad_-load;
        if (rpm > 7500.f && lastLoad_ > .65f &&
            (load < .2f || (gear_ > 0 && input_.gear > gear_))) {
            pop_ = lastLoad_ * (load < .2f ? 1.f : .55f);
            popPhase_ = 0.f;
        }
        gear_ = input_.gear;
        lastLoad_ = load;
        load = loadLag_.Process(load);
        fireHz_ = rpm * ignitionsPerRev_ / 60.f;
        if (fireHz_ < 1.f) fireHz_ = 1.f;

        // 每阶幅度 = 表幅度 × (1 + load_slope × 油门)；超出 Nyquist 余量的高阶丢掉
        // （表按 order 升序，所以被丢的是尾巴）。
        count_ = 0;
        noiseWeightSum_ = 0.f;
        const float limitHz = maxHzFrac_ * sr_;
        for (const EngineHarmonicRow& row : harmonics_) {
            if (row.order * fireHz_ > limitHz) break;
            // Fixed exhaust resonance: orders sweep through it as rpm rises.
            const float hz = row.order * fireHz_;
            const float d = (hz-1180.f)/520.f;
            const float formant = .9f+.22f/(1.f+d*d);
            const float air = row.order > 2.f ? .52f+.48f*load : 1.f;
            amp_[count_] = row.amplitude * (1.f + row.loadSlope * load) * air * formant;
            order_[count_] = row.order;
            phase_[count_] = row.phaseDeg * 0.01745329252f;
            noiseWeightSum_ += row.roughness;
            ++count_;
        }

        rough_.Configure(FilterType::BandPass, sr_, roughOrder_ * fireHz_, roughQ_);
        noiseGain_ = roughGain_ * noiseWeightSum_ * (0.35f + 0.65f * load);

        const float levelDb = tables_->LevelDb(rpm);
        gainTarget_ = (.74f + .26f*load) * gain_ * levelGain_ * std::pow(10.f, levelDb / 20.f);
    }

    float sr_ = 48000.f;
    const AudioTables* tables_ = nullptr;
    std::vector<EngineHarmonicRow> harmonics_;
    float ignitionsPerRev_ = 3.f;
    float gain_ = 0.f;
    float levelGain_ = 1.f;
    float roughGain_ = 0.f;
    float roughOrder_ = 3.f;
    float roughQ_ = 1.1f;
    float jitter_ = 0.f;
    float maxHzFrac_ = 0.45f;
    float rpmLagTau_ = 0.02f;

    AudioSourceInput input_{};
    OnePoleLag rpmLag_, loadLag_, gainLag_;
    Biquad rough_, exhaust_;
    int firing_ = 0;
    OnePoleLag pulseLag_;
    Biquad exhaustAir_, intake_;
    float cycleStrength_ = 1.f, pulseStrength_ = 1.f;
    std::vector<float> pipe_;
    size_t pipeIndex_ = 0;
    int gear_ = -1;
    float pop_ = 0.f, popPhase_ = 0.f, popDecay_ = 0.f;
    float previousHz_ = 0.f, lastLoad_ = 0.f, cut_ = 0.f, lift_ = 0.f;
    float cutDecay_ = 0.f, liftDecay_ = 0.f;
    std::unique_ptr<INoiseSource> noise_;
    std::uint32_t rng_ = 0x9e3779b9u;

    double theta_ = 0.0;
    float cycleMul_ = 1.f;
    float fireHz_ = 1.f;
    float noiseWeightSum_ = 0.f;
    float noiseGain_ = 0.f;
    float gainTarget_ = 0.f;
    float amp_[kMaxHarmonics]{};
    float order_[kMaxHarmonics]{};
    float phase_[kMaxHarmonics]{};
    int count_ = 0;
};

}  // namespace

std::unique_ptr<ISoundSource> MakeEngineVoice() {
    return std::make_unique<EngineVoice>();
}

}  // namespace apex
