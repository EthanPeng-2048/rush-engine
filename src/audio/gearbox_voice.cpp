module;
#include <cmath>
#include <memory>
#include <string>

module rush.engine.audio;

// 传动直齿啸叫：窄带 1–4 kHz，频率由"车轮转速 × 主减速比 × 挡位比 × 齿数"给出
// （gearbox.* 数据）。挡位比的差异走数据键 gearbox.ratio.<n>，代码里没有
// if (挡位 == X)。
namespace apex {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr int kMaxGears = 8;

class GearboxVoice final : public ISoundSource {
public:
    const char* Name() const override { return "gearbox"; }
    AudioBus Bus() const override { return AudioBus::Engine; }

    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) override {
        if (sampleRate <= 0.f) {
            why = "gearbox: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        ParamSet params(tables);
        wheelRadius_ = params.Req("gearbox.wheel_radius_m");
        finalDrive_ = params.Req("gearbox.final_drive");
        teeth_ = params.Req("gearbox.teeth");
        gain_ = params.Req("gearbox.gain");
        q_ = params.Req("gearbox.q");
        toneBlend_ = params.Req("gearbox.tone_blend");
        hzMin_ = params.Req("gearbox.hz_min");
        hzMax_ = params.Req("gearbox.hz_max");
        noiseGain_ = params.Req("gearbox.mesh_noise_gain");
        gears_ = static_cast<int>(params.Req("gearbox.gears"));
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        if (gears_ < 1 || gears_ > kMaxGears) {
            why = "gearbox: gearbox.gears must be 1..8";
            return false;
        }
        for (int gear = 1; gear <= gears_; ++gear) {
            const std::string key = "gearbox.ratio." + std::to_string(gear);
            ratio_[gear - 1] = params.Req(key.c_str());
            if (ratio_[gear - 1] <= 0.f) {
                why = "gearbox: " + key + " must be > 0";
                return false;
            }
        }
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        noise_ = MakeWhiteNoise(0x6ea4b00du);
        level_.Configure(sr_, 0.03, 0.05);
        Reset();
        return true;
    }

    void Reset() override {
        tonePhase_ = 0.f;
        band_.Reset();
        level_.Reset(0.f);
        if (noise_) noise_->Reset(0x6ea4b00du);
    }

    void SetInput(const AudioSourceInput& input) override { input_ = input; }

    void Render(float* dst, int frames) override {
        UpdateBlock();
        const float invSr = 1.f / sr_;
        for (int i = 0; i < frames; ++i) {
            const float level = level_.Process(blockGain_);
            tonePhase_ += static_cast<float>(kTwoPi * freq_ * invSr);
            if (tonePhase_ > 6.2831853f) tonePhase_ -= 6.2831853f;
            const float tone = std::sin(tonePhase_);
            const float band = band_.Process(noise_->Next());
            dst[i] += (toneBlend_ * tone + (1.f - toneBlend_) * band * 2.0f * noiseGain_) * level;
        }
    }

private:
    void UpdateBlock() {
        float speed = input_.speed;
        if (speed < 0.f) speed = -speed;
        int gear = input_.gear;
        if (gear < 1 || gear > gears_) gear = (gear < 1) ? 1 : gears_;  // 倒挡/越界用 1 挡比

        // 车轮转/秒 × 主减速比 × 挡位比 × 齿数 = 直齿啮合频率
        const float wheelRevPerSec = speed / static_cast<float>(kTwoPi * wheelRadius_);
        freq_ = wheelRevPerSec * finalDrive_ * ratio_[gear - 1] * teeth_;

        // 可听窄带以外按余弦窗衰减（超出 1–4 kHz 的直齿啸叫在混音里被掩蔽）。
        float window = 0.f;
        if (freq_ > hzMin_ * 0.5f && freq_ < hzMax_ * 2.f) {
            const float lo = std::log(freq_ / (hzMin_ * 0.5f)) / std::log(hzMax_ / hzMin_ * 2.f);
            window = lo < 0.f ? 0.f : (lo > 1.f ? 1.f : 0.5f - 0.5f * std::cos(3.14159265f * lo));
        }
        float speedFrac = speed / 70.f;
        if (speedFrac > 1.f) speedFrac = 1.f;
        blockGain_ = gain_ * window * speedFrac;
        band_.Configure(FilterType::BandPass, sr_, freq_ > 1.f ? freq_ : 1.f, q_);
    }

    float sr_ = 48000.f;
    AudioSourceInput input_{};
    Biquad band_;
    OnePoleLag level_;
    std::unique_ptr<INoiseSource> noise_;

    float wheelRadius_ = 0.33f, finalDrive_ = 3.6f, teeth_ = 12.f;
    float gain_ = 0.f, q_ = 10.f, toneBlend_ = 0.7f, hzMin_ = 1000.f, hzMax_ = 4000.f;
    float noiseGain_ = 0.f;
    int gears_ = 8;
    float ratio_[kMaxGears]{};

    float freq_ = 0.f, blockGain_ = 0.f, tonePhase_ = 0.f;
};

}  // namespace

std::unique_ptr<ISoundSource> MakeGearboxVoice() {
    return std::make_unique<GearboxVoice>();
}

}  // namespace apex
