module;
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

module rush.engine.audio;

// 总线末端的真峰值限幅器（可替换部件 #3）。
//
// 判据是"末级真峰值 ≤ 0 dBFS"，所以限幅器盯的量与表计量的量必须是同一个：
// 两边都用 TruePeakInterpolator（4 倍过采样、12 抽头 Hann 窗 sinc）。
// 攻击是**立即**的（检测到就压），释放按 mix.limiter.release_ms 平滑；前瞻延迟
// 让增益在峰值到达之前就已经到位。直通实现（MakeBypassProcessor）不是摆设：它
// 由 mix.limiter.enabled=0 与 A/B 对照（tools/audio_stats.py 的 limiter 一节）用到。
namespace apex {
namespace {

class TruePeakLimiter final : public IBusProcessor {
public:
    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) {
        if (sampleRate <= 0.f) {
            why = "limiter: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        ParamSet params(tables);
        ceilingDb_ = params.Req("mix.limiter.ceiling_db");
        attackMs_ = params.Req("mix.limiter.attack_ms");
        releaseMs_ = params.Req("mix.limiter.release_ms");
        lookaheadMs_ = params.Req("mix.limiter.lookahead_ms");
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        if (ceilingDb_ > 0.f || releaseMs_ <= 0.f || lookaheadMs_ <= 0.f) {
            why = "limiter: ceiling must be <= 0 dBFS and release/lookahead > 0";
            return false;
        }
        ceiling_ = std::pow(10.f, ceilingDb_ / 20.f);
        lookahead_ = std::max(2, static_cast<int>(lookaheadMs_ * 0.001f * sr_));
        size_ = lookahead_ + 8;
        delayL_.assign(static_cast<std::size_t>(size_), 0.f);
        delayR_.assign(static_cast<std::size_t>(size_), 0.f);
        releaseCoef_ = 1.f - std::exp(-1.f / (releaseMs_ * 0.001f * sr_));
        attackCoef_ = 1.f - std::exp(-1.f / (std::max(attackMs_, 0.05f) * 0.001f * sr_));
        Reset();
        return true;
    }

    void Reset() override {
        std::fill(delayL_.begin(), delayL_.end(), 0.f);
        std::fill(delayR_.begin(), delayR_.end(), 0.f);
        idx_ = 0;
        gain_ = 1.f;
        minGain_ = 1.f;
        grDb_ = 0.f;
        tpL_.Reset();
        tpR_.Reset();
    }

    void Process(float* stereo, int frames) override {
        if (size_ <= 0) return;
        minGain_ = 1.f;
        for (int i = 0; i < frames; ++i) {
            const float inL = stereo[i * 2 + 0];
            const float inR = stereo[i * 2 + 1];
            delayL_[static_cast<std::size_t>(idx_)] = inL;
            delayR_[static_cast<std::size_t>(idx_)] = inR;

            // 检测（真峰值，含子采样峰）
            float peak = tpL_.Push(inL);
            const float peakR = tpR_.Push(inR);
            if (peakR > peak) peak = peakR;

            const float target = peak > ceiling_ ? ceiling_ / peak : 1.f;
            if (target < gain_) {
                // 立即压：前瞻延迟保证峰值还没到输出（扣掉攻击时间的软化）
                gain_ += (target - gain_) * std::max(attackCoef_, 0.25f);
                if (gain_ > target) gain_ = target;
            } else {
                gain_ += (target - gain_) * releaseCoef_;
            }
            if (gain_ < minGain_) minGain_ = gain_;

            const int outIdx = (idx_ - lookahead_ + size_) % size_;
            stereo[i * 2 + 0] = delayL_[static_cast<std::size_t>(outIdx)] * gain_;
            stereo[i * 2 + 1] = delayR_[static_cast<std::size_t>(outIdx)] * gain_;
            idx_ = (idx_ + 1) % size_;
        }
        if (minGain_ > 1e-6f) {
            const float gr = -20.f * std::log10(minGain_);
            if (gr > grDb_) grDb_ = gr;  // 块内保持峰值
        }
        grDb_ *= 0.9f;  // 慢回落，给表计一个稳定读数
    }

    float GainReductionDb() const override { return grDb_; }

private:
    float sr_ = 48000.f;
    float ceilingDb_ = -0.3f;
    float ceiling_ = 0.966f;
    float attackMs_ = 1.f;
    float releaseMs_ = 90.f;
    float lookaheadMs_ = 1.3f;
    float attackCoef_ = 0.25f;
    float releaseCoef_ = 0.f;
    int lookahead_ = 64;
    int size_ = 0;
    int idx_ = 0;
    float gain_ = 1.f;
    float minGain_ = 1.f;
    float grDb_ = 0.f;
    std::vector<float> delayL_, delayR_;
    TruePeakInterpolator tpL_, tpR_;
};

class BypassProcessor final : public IBusProcessor {
public:
    void Reset() override {}
    void Process(float*, int) override {}
    float GainReductionDb() const override { return 0.f; }
};

}  // namespace

std::unique_ptr<IBusProcessor> MakeTruePeakLimiter(const AudioTables& tables, float sampleRate,
                                                   std::string& why) {
    auto limiter = std::make_unique<TruePeakLimiter>();
    if (!limiter->Prepare(tables, sampleRate, why)) return nullptr;
    return limiter;
}

std::unique_ptr<IBusProcessor> MakeBypassProcessor() {
    return std::make_unique<BypassProcessor>();
}

}  // namespace apex
