module;
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

module rush.engine.audio;

// 可选轻混响（可替换部件 #4）：Schroeder 结构（4 个并联梳状 + 2 级串联全通）。
// 梳状延迟、RT60、阻尼、立体声宽度全部来自 mix.reverb.*。关掉时用 NullReverb
// （mix.reverb.wet = 0 或 SetReverbWet(0)），所以它不是"沉默的分支"。
namespace apex {
namespace {

class SchroederReverb final : public IReverb {
public:
    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) override {
        if (sampleRate <= 0.f) {
            why = "reverb: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        ParamSet params(tables);
        for (int k = 0; k < 4; ++k) {
            const std::string key = "mix.reverb.comb_ms_" + std::to_string(k + 1);
            combMs_[k] = params.Req(key.c_str());
        }
        for (int k = 0; k < 2; ++k) {
            const std::string key = "mix.reverb.ap_ms_" + std::to_string(k + 1);
            apMs_[k] = params.Req(key.c_str());
        }
        decayS_ = params.Req("mix.reverb.decay_s");
        damping_ = params.Req("mix.reverb.damping");
        width_ = params.Req("mix.reverb.width");
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        if (decayS_ <= 0.f || damping_ < 0.f || damping_ > 1.f) {
            why = "reverb: decay_s must be > 0 and damping in 0..1";
            return false;
        }

        for (int k = 0; k < 4; ++k) {
            const int len = std::max(1, static_cast<int>(combMs_[k] * 0.001f * sr_));
            comb_[k].assign(static_cast<std::size_t>(len), 0.f);
            combIdx_[k] = 0;
            combGain_[k] = std::pow(10.f, -3.f * (static_cast<float>(len) / sr_) / decayS_);
            combLp_[k] = 0.f;
        }
        for (int k = 0; k < 2; ++k) {
            const int len = std::max(1, static_cast<int>(apMs_[k] * 0.001f * sr_));
            ap_[k].assign(static_cast<std::size_t>(len), 0.f);
            apIdx_[k] = 0;
        }
        Reset();
        return true;
    }

    void Reset() override {
        for (auto& line : comb_) std::fill(line.begin(), line.end(), 0.f);
        for (auto& line : ap_) std::fill(line.begin(), line.end(), 0.f);
        for (int k = 0; k < 4; ++k) {
            combIdx_[k] = 0;
            combLp_[k] = 0.f;
        }
        apIdx_[0] = 0;
        apIdx_[1] = 0;
    }

    void Process(float* stereo, int frames, float wet) override {
        if (wet <= 0.f) return;
        for (int i = 0; i < frames; ++i) {
            const float dry = 0.5f * (stereo[i * 2 + 0] + stereo[i * 2 + 1]);
            float wetSig = 0.f;
            for (int k = 0; k < 4; ++k) {
                const int len = static_cast<int>(comb_[k].size());
                const float delayed = comb_[k][static_cast<std::size_t>(combIdx_[k])];
                // 阻尼：反馈通路上一阶低通
                combLp_[k] = delayed + (combLp_[k] - delayed) * damping_;
                comb_[k][static_cast<std::size_t>(combIdx_[k])] = dry + combLp_[k] * combGain_[k];
                combIdx_[k] = (combIdx_[k] + 1) % len;
                wetSig += delayed;
            }
            wetSig *= 0.25f;
            for (int k = 0; k < 2; ++k) {
                const int len = static_cast<int>(ap_[k].size());
                const float delayed = ap_[k][static_cast<std::size_t>(apIdx_[k])];
                const float out = -wetSig + delayed;
                ap_[k][static_cast<std::size_t>(apIdx_[k])] = wetSig + delayed * 0.5f;
                apIdx_[k] = (apIdx_[k] + 1) % len;
                wetSig = out;
            }

            const float w = wet * width_;
            const float addL = wetSig * (1.f + w);
            const float addR = wetSig * (1.f - w);
            stereo[i * 2 + 0] = stereo[i * 2 + 0] * (1.f - wet) + addL * wet * 0.5f;
            stereo[i * 2 + 1] = stereo[i * 2 + 1] * (1.f - wet) + addR * wet * 0.5f;
        }
    }

private:
    float sr_ = 48000.f;
    float combMs_[4]{};
    float apMs_[2]{};
    float decayS_ = 1.f;
    float damping_ = 0.f;
    float width_ = 0.5f;
    std::vector<float> comb_[4];
    std::vector<float> ap_[2];
    int combIdx_[4]{};
    int apIdx_[2]{};
    float combGain_[4]{};
    float combLp_[4]{};
};

class NullReverb final : public IReverb {
public:
    bool Prepare(const AudioTables&, float, std::string&) override { return true; }
    void Reset() override {}
    void Process(float*, int, float) override {}
};

}  // namespace

std::unique_ptr<IReverb> MakeSchroederReverb() {
    return std::make_unique<SchroederReverb>();
}

std::unique_ptr<IReverb> MakeNullReverb() {
    return std::make_unique<NullReverb>();
}

}  // namespace apex
