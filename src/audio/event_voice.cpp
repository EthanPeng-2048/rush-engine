module;
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

module rush.engine.audio;

// 一次性事件声源：路肩接触 / 悬挂触底 / 碰撞 / 换挡 / UI。
// 每个事件 = 带通噪声突发 + 衰减正弦"闷响"，参数全部来自 assets/audio/events.csv
// （按 kind 名字查表）。事件由设备层推入、在渲染块边界被取走，所以"事件 -> 出声"
// 的延迟 ≤ 一个渲染块（128 采样 = 2.67 ms），远小于 20 ms 的目标。
namespace apex {
namespace {

constexpr int kPolyphony = 10;
constexpr int kKindCount = static_cast<int>(AudioEventKind::Count);
constexpr const char* kKindNames[kKindCount] = {"kerb", "bottom_out", "collision", "gearshift",
                                                "ui_click"};
constexpr double kTwoPi = 6.28318530717958647692;

class EventVoice final : public ISoundSource, public IEventSink {
public:
    const char* Name() const override { return "events"; }
    AudioBus Bus() const override { return AudioBus::Events; }

    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) override {
        if (sampleRate <= 0.f) {
            why = "events: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        for (int k = 0; k < kKindCount; ++k) {
            const EventRow* row = tables.FindEvent(kKindNames[k]);
            if (row == nullptr) {
                why = std::string("events.csv: missing kind '") + kKindNames[k] + "'";
                return false;
            }
            rows_[k] = *row;
        }
        noise_ = MakeWhiteNoise(0x7e570123u);
        Reset();
        return true;
    }

    void Reset() override {
        for (Slot& slot : slots_) slot.active = false;
        for (Slot& slot : slots_) slot.band.Reset();
        if (noise_) noise_->Reset(0x7e570123u);
    }

    void SetInput(const AudioSourceInput&) override {}

    void Trigger(const AudioEvent& event) override {
        const int kind = static_cast<int>(event.kind);
        if (kind < 0 || kind >= kKindCount) return;

        // 找一个空槽；全忙就抢"最老"的那个（语音窃取，写进文档）。
        int chosen = -1;
        float oldest = -1.f;
        for (int i = 0; i < kPolyphony; ++i) {
            if (!slots_[i].active) {
                chosen = i;
                break;
            }
            if (slots_[i].t > oldest) {
                oldest = slots_[i].t;
                chosen = i;
            }
        }
        if (chosen < 0) return;

        Slot& slot = slots_[chosen];
        slot.row = rows_[kind];
        slot.active = true;
        slot.t = 0.f;
        slot.strength = event.strength < 0.f ? 0.f : (event.strength > 1.f ? 1.f : event.strength);
        slot.rng = event.seed != 0 ? event.seed : (0x9e3779b9u + static_cast<std::uint32_t>(chosen));
        slot.band.Reset();
        slot.band.Configure(FilterType::BandPass, sr_, slot.row.noiseHz, slot.row.noiseQ);
        // 随机相位（确定性）：噪声起点相位与低频分量的相位都从 seed 推。
        slot.phase0 = NextRand(slot) * 6.2831853f;
        const int noiseSkip = 1 + static_cast<int>(NextRand(slot) * 17.f);
        for (int i = 0; i < noiseSkip; ++i) noise_->Next();
        ++triggered_;
    }

    std::uint32_t Pending() const override {
        std::uint32_t count = 0;
        for (const Slot& slot : slots_) count += slot.active ? 1u : 0u;
        return count;
    }

    void Render(float* dst, int frames) override {
        const float invSr = 1.f / sr_;
        for (Slot& slot : slots_) {
            if (!slot.active) continue;
            for (int i = 0; i < frames; ++i) {
                const float t = slot.t;
                // 起振斜坡（不许咔嗒）后指数衰减
                float env = 1.f;
                if (slot.row.attackS > 0.f && t < slot.row.attackS) env = t / slot.row.attackS;
                env *= std::exp(-(t > slot.row.attackS ? t - slot.row.attackS : 0.f) / slot.row.decayS);

                const float band = slot.band.Process(noise_->Next());
                const float tone = std::sin(static_cast<float>(kTwoPi * slot.row.toneHz * t) + slot.phase0);
                const float toneEnv =
                    std::exp(-t / (slot.row.toneDecayS > 0.f ? slot.row.toneDecayS : 0.05f));
                const float sample = (band * 2.0f + 0.55f * tone * toneEnv) * slot.row.gain *
                                     (0.25f + 0.75f * slot.strength) * env;
                dst[i] += sample;
                slot.t += invSr;
            }
            if (slot.t > 12.f * slot.row.decayS + 0.05f) slot.active = false;
        }
    }

private:
    struct Slot {
        EventRow row{};
        bool active = false;
        float t = 0.f;
        float strength = 0.f;
        float phase0 = 0.f;
        std::uint32_t rng = 1u;
        Biquad band;
    };

    static float NextRand(Slot& slot) {
        slot.rng = slot.rng * 1664525u + 1013904223u;
        return static_cast<float>(slot.rng >> 8) / 8388608.f;  // 0..1
    }

    float sr_ = 48000.f;
    EventRow rows_[kKindCount]{};
    Slot slots_[kPolyphony];
    std::unique_ptr<INoiseSource> noise_;
    std::uint32_t triggered_ = 0;
};

}  // namespace

std::unique_ptr<ISoundSource> MakeEventVoice(IEventSink** sinkOut) {
    auto voice = std::make_unique<EventVoice>();
    if (sinkOut != nullptr) *sinkOut = voice.get();
    return voice;
}

}  // namespace apex
