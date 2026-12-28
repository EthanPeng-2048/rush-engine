module;
#include <cmath>
#include <memory>
#include <string>

module rush.engine.audio;

// 风噪：随车速增长（默认 v²，指数在 wind.power_law 里），噪声过低切滤波，
// 截止频率随车速上移（越快越"亮"）。座舱视角权重更高由风噪总线增益给
// （mix.bus.wind）。
namespace apex {
namespace {

class WindVoice final : public ISoundSource {
public:
    const char* Name() const override { return "wind"; }
    AudioBus Bus() const override { return AudioBus::Wind; }

    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) override {
        if (sampleRate <= 0.f) {
            why = "wind: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        ParamSet params(tables);
        gain_ = params.Req("wind.gain");
        speedRef_ = params.Req("wind.speed_ref_ms");
        powerLaw_ = params.Req("wind.power_law");
        cutMin_ = params.Req("wind.cut_hz_min");
        cutMax_ = params.Req("wind.cut_hz_max");
        turbHz_ = params.Req("wind.turbulence_hz");
        turbDepth_ = params.Req("wind.turbulence_depth");
        hpHz_ = params.Req("wind.highpass_hz");
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        if (speedRef_ <= 0.f || powerLaw_ <= 0.f || cutMax_ <= cutMin_) {
            why = "wind: speed_ref/power_law/cutoff ranges are invalid";
            return false;
        }
        noise_ = MakePinkNoise(0x5a17c0deu);
        level_.Configure(sr_, 0.05, 0.05);
        turbLag_.Configure(sr_, 1.f / (6.2831853f * turbHz_), 1.f / (6.2831853f * turbHz_));
        Reset();
        return true;
    }

    void Reset() override {
        bodyA_.Reset();
        bodyB_.Reset();
        rumbleCut_.Reset();
        level_.Reset(0.f);
        turbLag_.Reset(0.f);
        if (noise_) noise_->Reset(0x5a17c0deu);
    }

    void SetInput(const AudioSourceInput& input) override { input_ = input; }

    float MeterValue() const override { return level_.Value(); }

    void Render(float* dst, int frames) override {
        UpdateBlock();
        for (int i = 0; i < frames; ++i) {
            const float level = level_.Process(blockGain_);
            const float turb = turbLag_.Process(noise_->Next());
            const float lfo = 1.f + turbDepth_ * turb;
            const float n = noise_->Next();
            const float lowCut = rumbleCut_.Process(n);
            const float body = bodyB_.Process(bodyA_.Process(lowCut));
            dst[i] += body * level * lfo;
        }
    }

private:
    void UpdateBlock() {
        float speed = input_.speed;
        if (speed < 0.f) speed = -speed;
        const float frac = speed / speedRef_;
        blockGain_ = gain_ * std::pow(frac, powerLaw_);

        float cut = cutMin_ + (cutMax_ - cutMin_) * (frac < 1.f ? frac : 1.f);
        if (cut < 30.f) cut = 30.f;
        bodyA_.Configure(FilterType::LowPass, sr_, cut, 0.707);
        bodyB_.Configure(FilterType::LowPass, sr_, cut * 1.6f, 0.707);
        rumbleCut_.Configure(FilterType::HighPass, sr_, hpHz_, 0.707);
    }

    float sr_ = 48000.f;
    AudioSourceInput input_{};
    Biquad bodyA_, bodyB_, rumbleCut_;
    OnePoleLag level_, turbLag_;
    std::unique_ptr<INoiseSource> noise_;

    float gain_ = 0.f, speedRef_ = 90.f, powerLaw_ = 2.f;
    float cutMin_ = 0.f, cutMax_ = 0.f, turbHz_ = 0.f, turbDepth_ = 0.f, hpHz_ = 0.f;
    float blockGain_ = 0.f;
};

}  // namespace

std::unique_ptr<ISoundSource> MakeWindVoice() {
    return std::make_unique<WindVoice>();
}

}  // namespace apex
