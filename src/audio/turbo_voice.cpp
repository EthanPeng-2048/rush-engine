module;
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

module rush.engine.audio;

// 涡轮声源：转速相关啸叫 + 收油时的泄压/失速噪声（喘振）。
//
// 涡轮不是"油门 -> 音高"的直连：它有自己的转速状态，上升/下降时间常数不同
// （turbo.spool_tau_up_s / _down_s），所以听感上有物理迟滞。啸叫中心频率随涡轮
// 转速在 turbo.whistle_hz_min..max 之间走（听感 ~1.5–8 kHz），幅度 ∝ 转速²。
namespace apex {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr float kRpmNormMax = 13000.f;  // 归一化上界（与 assets/cars/*.csv 一致）

class TurboVoice final : public ISoundSource {
public:
    const char* Name() const override { return "turbo"; }
    AudioBus Bus() const override { return AudioBus::Engine; }

    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) override {
        if (sampleRate <= 0.f) {
            why = "turbo: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        ParamSet params(tables);
        tauUp_ = params.Req("turbo.spool_tau_up_s");
        tauDown_ = params.Req("turbo.spool_tau_down_s");
        flowIdle_ = params.Req("turbo.flow_idle");
        rpmGain_ = params.Req("turbo.rpm_gain");
        hzMin_ = params.Req("turbo.whistle_hz_min");
        hzMax_ = params.Req("turbo.whistle_hz_max");
        curve_ = params.Req("turbo.whistle_curve");
        whistleGain_ = params.Req("turbo.whistle_gain");
        whistleQ_ = params.Req("turbo.whistle_q");
        toneBlend_ = params.Req("turbo.whistle_tone");
        surgeGain_ = params.Req("turbo.surge_gain");
        surgeHz_ = params.Req("turbo.surge_hz");
        surgeQ_ = params.Req("turbo.surge_q");
        surgeDecay_ = params.Req("turbo.surge_decay_s");
        surgeThreshold_ = params.Req("turbo.surge_threshold");
        surgeDropRate_ = params.Req("turbo.surge_drop_rate");
        chuffHz_ = params.Req("turbo.chuff_hz");
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        if (hzMax_ <= hzMin_ || tauUp_ <= 0.f || tauDown_ <= 0.f || surgeDecay_ <= 0.f) {
            why = "turbo: frequency/tau ranges are invalid";
            return false;
        }

        speed_.Configure(sr_, tauUp_, tauDown_);
        noise_ = MakeWhiteNoise(0x7012ab34u);
        Reset();
        return true;
    }

    void Reset() override {
        speed_.Reset(0.f);
        whistle_.Reset();
        surgeFilter_.Reset();
        vent_.Reset();
        vent_.Configure(FilterType::BandPass, sr_, 4400.f, .72f);
        ventEnv_ = 0.f;
        ventDecay_ = std::exp(-1.f / (sr_ * .072f));
        surgeEnv_ = 0.f;
        surgePhase_ = 0.f;
        whistlePhase_ = 0.f;
        prevThrottle_ = 0.f;
        havePrev_ = false;
        if (noise_) noise_->Reset(0x7012ab34u);
    }

    void SetInput(const AudioSourceInput& input) override { input_ = input; }

    float MeterValue() const override { return speed_.Value(); }

    void Render(float* dst, int frames) override {
        const float dt = frames > 0 ? static_cast<float>(frames) / sr_ : 0.f;
        UpdateBlock(dt);
        const float invSr = 1.f / sr_;
        for (int i = 0; i < frames; ++i) {
            const float nt = speed_.Process(target_);
            const float f = hzMin_ + (hzMax_ - hzMin_) * std::pow(nt, curve_);

            // 啸叫：窄带噪声 + 正弦按 whistle_tone 混合（涡轮哨音是窄带而不是纯音）。
            whistlePhase_ += static_cast<float>(kTwoPi * f * invSr);
            if (whistlePhase_ > 6.2831853f) whistlePhase_ -= 6.2831853f;
            const float band = whistle_.Process(noise_->Next());
            const float tone = std::sin(whistlePhase_);
            const float whistle = (toneBlend_ * tone + (1.f - toneBlend_) * band * 2.2f) * nrGain_;

            // 喘振：一次性的失速噪声 + 低频"突突"，包络指数衰减。
            float surge = 0.f;
            if (surgeEnv_ > 1e-4f) {
                surgePhase_ += static_cast<float>(kTwoPi * chuffHz_ * invSr);
                if (surgePhase_ > 6.2831853f) surgePhase_ -= 6.2831853f;
                const float flutter = 0.55f + 0.45f * std::sin(surgePhase_);
                surge = (surgeFilter_.Process(noise_->Next()) * 2.0f +
                         0.35f * std::sin(surgePhase_)) *
                        surgeEnv_ * surgeGain_ * flutter;
                surgeEnv_ *= surgeDecayCoef_;
            }
            // Broadband bypass-valve discharge precedes the slower flutter.
            if (ventEnv_ > .0001f) {
                surge += vent_.Process(noise_->Next()) * ventEnv_ * surgeGain_;
                ventEnv_ *= ventDecay_;
            }
            dst[i] += whistle + surge;
        }
    }

private:
    void UpdateBlock(float dt) {
        float throttle = input_.throttle;
        if (throttle < 0.f) throttle = 0.f;
        if (throttle > 1.f) throttle = 1.f;
        float rpmNorm = input_.rpm / kRpmNormMax;
        if (rpmNorm < 0.f) rpmNorm = 0.f;
        if (rpmNorm > 1.f) rpmNorm = 1.f;

        const float rpmTerm = 0.25f + rpmGain_ * rpmNorm;
        target_ = rpmTerm * (flowIdle_ + (1.f - flowIdle_) * throttle);
        if (target_ > 1.f) target_ = 1.f;

        const float nt = speed_.Value();
        nrGain_ = whistleGain_ * nt * nt;
        const float f = hzMin_ + (hzMax_ - hzMin_) * std::pow(nt, curve_);
        whistle_.Configure(FilterType::BandPass, sr_, f, whistleQ_);
        surgeFilter_.Configure(FilterType::BandPass, sr_, surgeHz_, surgeQ_);
        surgeDecayCoef_ = std::exp(-1.f / (sr_ * surgeDecay_));

        // 收油速率触发喘振：节气门掉得够快、涡轮还在高转速。
        if (havePrev_ && dt > 0.f) {
            const float dropRate = (prevThrottle_ - throttle) / dt;
            if (dropRate > surgeDropRate_ && nt > surgeThreshold_ && prevThrottle_ - throttle > .12f) {
                ventEnv_ = nt * (prevThrottle_ - throttle);
                surgeEnv_ = ventEnv_;
            }
        }
        prevThrottle_ = throttle;
        havePrev_ = true;
    }

    float sr_ = 48000.f;
    AudioSourceInput input_{};
    OnePoleLag speed_;
    float ventEnv_ = 0.f, ventDecay_ = 0.f;
    Biquad vent_;
    Biquad whistle_, surgeFilter_;
    std::unique_ptr<INoiseSource> noise_;

    float tauUp_ = 0.4f, tauDown_ = 0.55f, flowIdle_ = 0.25f, rpmGain_ = 0.65f;
    float hzMin_ = 1500.f, hzMax_ = 8000.f, curve_ = 0.8f;
    float whistleGain_ = 0.09f, whistleQ_ = 8.f, toneBlend_ = 0.5f;
    float surgeGain_ = 0.16f, surgeHz_ = 2600.f, surgeQ_ = 1.6f, surgeDecay_ = 0.16f;
    float surgeThreshold_ = 0.5f, surgeDropRate_ = 1.2f, chuffHz_ = 42.f;

    float target_ = 0.f;
    float nrGain_ = 0.f;
    float surgeEnv_ = 0.f;
    float surgePhase_ = 0.f;
    float whistlePhase_ = 0.f;
    float surgeDecayCoef_ = 1.f;
    float prevThrottle_ = 0.f;
    bool havePrev_ = false;
};

}  // namespace

std::unique_ptr<ISoundSource> MakeTurboVoice() {
    return std::make_unique<TurboVoice>();
}

}  // namespace apex
