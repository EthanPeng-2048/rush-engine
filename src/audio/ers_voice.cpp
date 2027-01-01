module;
#include <cmath>
#include <memory>
#include <string>

module rush.engine.audio;

// MGU-K / ERS 啸叫：按电功率变频的窄带啸叫（~3–12 kHz）。2025 与 2026 两套规则
// 在数据里是**同一组键的不同前缀**（ers.2025.* / ers.2026.*），SetVariant 只换
// 前缀，代码里没有 if (季节 == …)。
namespace apex {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;

class ErsVoice final : public ISoundSource {
public:
    const char* Name() const override { return "ers"; }
    AudioBus Bus() const override { return AudioBus::Engine; }

    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) override {
        if (sampleRate <= 0.f) {
            why = "ers: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        tables_ = &tables;
        gain_ = 0.f;
        ParamSet common(tables);
        gain_ = common.Req("ers.gain");
        q_ = common.Req("ers.q");
        harm2_ = common.Req("ers.harm2");
        toneBlend_ = common.Req("ers.tone_blend");
        attackS_ = common.Req("ers.attack_s");
        recoverRatio_ = common.Req("ers.recover_ratio");
        recoverGain_ = common.Req("ers.recover_gain");
        if (common.Failed()) {
            why = common.Why();
            return false;
        }
        level_.Configure(sr_, attackS_, attackS_);
        noise_ = MakeWhiteNoise(0x31c0ffeeu);
        if (!LoadVariant(why)) return false;
        Reset();
        return true;
    }

    void Reload(const AudioTables& tables) override {
        std::string why;
        LoadVariant(why);
    }

    void SetVariant(const char* name) override {
        if (name == nullptr || name[0] == '\0') return;
        season_ = name;
        std::string why;
        LoadVariant(why);
    }

    void Reset() override {
        pitch_.Configure(sr_, .012f, .012f);
        pitch_.Reset(0.f);
        phase_ = 0.f;
        band_.Reset();
        if (noise_) noise_->Reset(0x31c0ffeeu);
        level_.Reset(0.f);
    }

    void SetInput(const AudioSourceInput& input) override { input_ = input; }

    float MeterValue() const override { return powerFrac_; }

    void Render(float* dst, int frames) override {
        UpdateBlock();
        const float invSr = 1.f / sr_;
        for (int i = 0; i < frames; ++i) {
            const float level = level_.Process(blockGain_);
            const float f = pitch_.Process(freq_);
            phase_ += static_cast<float>(kTwoPi * f * invSr);
            if (phase_ > 6.2831853f) phase_ -= 6.2831853f;
            const float s1 = std::sin(phase_);
            const float s2 = f < .235f*sr_ ? std::sin(2.f * phase_) : 0.f;
            const float band = band_.Process(noise_->Next());
            const float out = (toneBlend_ * (s1 + harm2_ * s2) + (1.f - toneBlend_) * band * 2.0f) * level;
            dst[i] += out;
        }
    }

private:
    bool LoadVariant(std::string& why) {
        const std::string prefix = "ers." + season_ + ".";
        ParamSet params(*tables_);
        deployKw_ = params.Req((prefix + "deploy_kw").c_str());
        freqBase_ = params.Req((prefix + "freq_base_hz").c_str());
        freqSpan_ = params.Req((prefix + "freq_span_hz").c_str());
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        if (deployKw_ <= 0.f || freqBase_ <= 0.f || freqSpan_ < 0.f) {
            why = "ers: deploy_kw/freq ranges are invalid for season '" + season_ + "'";
            return false;
        }
        return true;
    }

    void UpdateBlock() {
        const float magnitude = std::fabs(input_.ersKw);
        const bool deploying = input_.ersKw >= 0.f;
        powerFrac_ = magnitude / deployKw_;
        if (powerFrac_ > 1.f) powerFrac_ = 1.f;

        // 回收时换成窄带低一档的"发电机"音色，增益按数据降。
        freq_ = deploying ? freqBase_ + freqSpan_ * powerFrac_ : freqBase_ * recoverRatio_;
        // MGU-K is geared to the crank. Power sets loudness, shaft speed
        // tracks the sweep even when electrical power is capped.
        freq_ *= .45f + .55f * std::fmin(1.f, std::fabs(input_.rpm)/12000.f);
        freq_ = std::fmin(freq_, .45f*sr_);
        const float curveGain = std::pow(powerFrac_, 0.7f);
        blockGain_ = gain_ * curveGain * (deploying ? 1.f : recoverGain_);
        band_.Configure(FilterType::BandPass, sr_, freq_, q_);
    }

    OnePoleLag pitch_;
    float sr_ = 48000.f;
    const AudioTables* tables_ = nullptr;
    std::string season_ = "2025";
    AudioSourceInput input_{};
    OnePoleLag level_;
    Biquad band_;
    std::unique_ptr<INoiseSource> noise_;

    float gain_ = 0.f, q_ = 8.f, harm2_ = 0.15f, toneBlend_ = 0.6f, attackS_ = 0.02f;
    float recoverRatio_ = 0.55f, recoverGain_ = 0.45f;
    float deployKw_ = 120.f, freqBase_ = 3000.f, freqSpan_ = 4500.f;

    float phase_ = 0.f;
    float powerFrac_ = 0.f;
    float freq_ = 3000.f;
    float blockGain_ = 0.f;
};

}  // namespace

std::unique_ptr<ISoundSource> MakeErsVoice() {
    return std::make_unique<ErsVoice>();
}

}  // namespace apex
