module;
#include <cmath>
#include <memory>
#include <string>

module rush.engine.audio;

// 轮胎声源：滑移率/滑移角驱动的**连续**噪声（不是开关）。
//   * 滚动底噪：粉噪过随车速升高的低通，幅度 ∝ 车速。
//   * 滑移尖叫：白噪过带通，中心频率与 Q 随综合滑移率连续上移，幅度 ∝ 滑移率。
//   * 锁死尖叫：单独一条窄带（tyre.lock_hz），只在 lockup 时缓慢起振。
namespace apex {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;

class TyreVoice final : public ISoundSource {
public:
    const char* Name() const override { return "tyre"; }
    AudioBus Bus() const override { return AudioBus::Tyre; }

    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) override {
        if (sampleRate <= 0.f) {
            why = "tyre: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        ParamSet params(tables);
        slipRatioRef_ = params.Req("tyre.slip_ratio_ref");
        slipAngleRef_ = params.Req("tyre.slip_angle_ref_deg");
        rollGain_ = params.Req("tyre.roll_gain");
        rollHzPerMs_ = params.Req("tyre.roll_hz_per_ms");
        rollHzMax_ = params.Req("tyre.roll_hz_max");
        screechGain_ = params.Req("tyre.screech_gain");
        centerMin_ = params.Req("tyre.center_hz_min");
        centerMax_ = params.Req("tyre.center_hz_max");
        qMin_ = params.Req("tyre.q_min");
        qMax_ = params.Req("tyre.q_max");
        slipCurve_ = params.Req("tyre.slip_curve");
        lockHz_ = params.Req("tyre.lock_hz");
        lockGain_ = params.Req("tyre.lock_gain");
        lockQ_ = params.Req("tyre.lock_q");
        lockWobbleHz_ = params.Req("tyre.lock_wobble_hz");
        lockWobbleDepth_ = params.Req("tyre.lock_wobble_depth");
        lockAttackS_ = params.Req("tyre.lock_attack_s");
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        if (slipRatioRef_ <= 0.f || slipAngleRef_ <= 0.f || centerMax_ <= centerMin_) {
            why = "tyre: reference/centre ranges are invalid";
            return false;
        }

        white_ = MakeWhiteNoise(0x2b0b1e11u);
        pink_ = MakePinkNoise(0x2b0b1e12u);
        lockLevel_.Configure(sr_, lockAttackS_, 0.05);
        resetFilters();
        Reset();
        return true;
    }

    void Reset() override {
        roll_.Reset();
        screech_.Reset();
        lock_.Reset();
        lockLevel_.Reset(0.f);
        wobblePhase_ = 0.f;
        lockTonePhase_ = 0.f;
        combined_ = 0.f;
        if (white_) white_->Reset(0x2b0b1e11u);
        if (pink_) pink_->Reset(0x2b0b1e12u);
    }

    void SetInput(const AudioSourceInput& input) override { input_ = input; }

    float MeterValue() const override { return combined_; }

    void Render(float* dst, int frames) override {
        UpdateBlock();
        const float invSr = 1.f / sr_;
        for (int i = 0; i < frames; ++i) {
            const float low = roll_.Process(pink_->Next()) * rollGainNow_;
            const float bright = screech_.Process(white_->Next()) * screechGainNow_;

            const float lockLevel = lockLevel_.Process(input_.lockup ? 1.f : 0.f);
            wobblePhase_ += static_cast<float>(kTwoPi * lockWobbleHz_ * invSr);
            if (wobblePhase_ > 6.2831853f) wobblePhase_ -= 6.2831853f;
            const float wobble = 1.f + lockWobbleDepth_ * std::sin(wobblePhase_);
            lockTonePhase_ += static_cast<float>(kTwoPi * lockHz_ * wobble * invSr);
            if (lockTonePhase_ > 6.2831853f) lockTonePhase_ -= 6.2831853f;
            const float squeal = (0.7f * std::sin(lockTonePhase_) +
                                  0.3f * lock_.Process(white_->Next()) * 2.0f) *
                                 lockGain_ * lockLevel;

            dst[i] += low + bright + squeal;
        }
    }

private:
    void resetFilters() {
        rollHz_ = rollHzPerMs_ * 10.f;
        roll_.Configure(FilterType::LowPass, sr_, rollHz_, 0.7);
        screech_.Configure(FilterType::BandPass, sr_, centerMin_, qMin_);
        lock_.Configure(FilterType::BandPass, sr_, lockHz_, lockQ_);
    }

    void UpdateBlock() {
        float speed = input_.speed;
        if (speed < 0.f) speed = -speed;

        // 综合滑移率：纵向（滑移率）与横向（滑移角）各自归一化后取模，连续无阈值。
        const float ratio = std::fabs(input_.slipRatio) / slipRatioRef_;
        const float angle = std::fabs(input_.slipAngleDeg) / slipAngleRef_;
        float slip = std::sqrt(ratio * ratio + angle * angle);
        if (slip > 1.f) slip = 1.f;
        combined_ = slip;

        const float speedFrac = speed / 80.f < 1.f ? speed / 80.f : 1.f;
        float rollHz = rollHzPerMs_ * speed;
        if (rollHz < 40.f) rollHz = 40.f;
        if (rollHz > rollHzMax_) rollHz = rollHzMax_;
        rollHz_ = rollHz;
        roll_.Configure(FilterType::LowPass, sr_, rollHz_, 0.7);
        rollGainNow_ = rollGain_ * speedFrac;

        const float center = centerMin_ + (centerMax_ - centerMin_) * slip;
        const float q = qMin_ + (qMax_ - qMin_) * slip;
        screech_.Configure(FilterType::BandPass, sr_, center, q);
        screechGainNow_ = screechGain_ * std::pow(slip, slipCurve_);

        lock_.Configure(FilterType::BandPass, sr_, lockHz_, lockQ_);
    }

    float sr_ = 48000.f;
    AudioSourceInput input_{};
    OnePoleLag lockLevel_;
    Biquad roll_, screech_, lock_;
    std::unique_ptr<INoiseSource> white_, pink_;

    float slipRatioRef_ = 0.35f, slipAngleRef_ = 12.f;
    float rollGain_ = 0.f, rollHzPerMs_ = 0.f, rollHzMax_ = 0.f, rollHz_ = 0.f;
    float screechGain_ = 0.f, centerMin_ = 0.f, centerMax_ = 0.f, qMin_ = 0.f, qMax_ = 0.f;
    float slipCurve_ = 1.f;
    float lockHz_ = 0.f, lockGain_ = 0.f, lockQ_ = 1.f, lockWobbleHz_ = 0.f, lockWobbleDepth_ = 0.f;
    float lockAttackS_ = 0.03f;
    float rollGainNow_ = 0.f, screechGainNow_ = 0.f;
    float combined_ = 0.f;
    float wobblePhase_ = 0.f;
    float lockTonePhase_ = 0.f;
};

}  // namespace

std::unique_ptr<ISoundSource> MakeTyreVoice() {
    return std::make_unique<TyreVoice>();
}

}  // namespace apex
