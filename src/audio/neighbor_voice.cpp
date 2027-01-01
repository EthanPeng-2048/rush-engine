module;
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

module rush.engine.audio;

// 邻车声源：多普勒移调 + 距离衰减 + 空气吸收 + 距离低通。
//
// 实现方式：每台邻车有自己的紧凑合成器（点火谐波 + 胎噪 + 风噪），写进一条分数
// 延迟线；读指针以多普勒系数 1/(1 - v_r/c) 前进，读出来的就是移调后的信号，
// 距离变化同时体现在延迟量上（传播延迟 = d/c）。没有采样素材，所以"合成频率
// ×系数"与"重采样"在谱上等价这件事写进 docs/audio.md §5，这里的做法是后者
// （真延迟线），因为它同时给出了传播延迟。
namespace apex {
namespace {

#include "kemar.inc"

// 48 kHz KEMAR HRIRs, mirrored for the right ear. Interpolate directions
// once per block and crossfade the filters across the block.
struct Ears {
    float history[192]{}, taps[2][96]{}, target[2][96]{};
    int cursor = 0;
    float lastAz = 0.f, lastEl = 0.f;
    bool moving = false;

    void Aim(float az, float el, bool fresh) {
        moving = !fresh && (az != lastAz || el != lastEl);
        if (!fresh && !moving) return;
        lastAz = az;
        lastEl = el;
        const float y = std::clamp(el / 20.f + 2.f, 0.f, 4.f);
        const int row = std::min(3, static_cast<int>(y));
        for (int ear = 0; ear < 2; ++ear) {
            const float x = (ear ? -az : az) / 15.f;
            const int col = static_cast<int>(std::floor(x));
            const int a = (col % 24 + 24) % 24, b = (a + 1) % 24;
            for (int j = 0; j < 96; ++j) {
                auto horizontal = [&](int r) {
                    return kLeft[r][a][j] + (x-col)*(kLeft[r][b][j]-kLeft[r][a][j]);
                };
                const float lo = horizontal(row);
                if (!fresh) taps[ear][j] = target[ear][j];
                target[ear][j] = (lo + (y-row)*(horizontal(row+1)-lo)) / 16384.f;
                if (fresh) taps[ear][j] = target[ear][j];
            }
        }
    }

    void Mix(float sample, float t, float& mid, float& side) {
        cursor = cursor ? cursor-1 : 95;
        history[cursor] = history[cursor+96] = sample;
        float output[2]{};
        for (int ear = 0; ear < 2; ++ear) {
            // Independent partial sums allow SIMD without fast-math.
            float partial[8]{};
            for (int j = 0; j < 96; j += 8) {
                for (int lane = 0; lane < 8; ++lane) {
                    const int k = j + lane;
                    const float end = target[ear][k];
                    const float coeff = moving ? end + (1.f-t)*(taps[ear][k]-end) : end;
                    partial[lane] += history[cursor+k]*coeff;
                }
            }
            for (float v : partial) output[ear] += v;
        }
        mid += .5f*(output[0]+output[1]);
        side += .5f*(output[0]-output[1]);
    }
};

constexpr double kTwoPi = 6.28318530717958647692;

class NeighborVoice final : public ISoundSource, public INeighborSink {
public:
    const char* Name() const override { return "neighbor"; }
    AudioBus Bus() const override { return AudioBus::Neighbor; }

    bool Prepare(const AudioTables& tables, float sampleRate, std::string& why) override {
        if (sampleRate <= 0.f) {
            why = "neighbor: sample rate must be positive";
            return false;
        }
        sr_ = sampleRate;
        ParamSet params(tables);
        soundSpeed_ = params.Req("neighbor.speed_of_sound");
        refDist_ = params.Req("neighbor.ref_distance_m");
        maxDist_ = params.Req("neighbor.max_distance_m");
        attenExp_ = params.Req("neighbor.atten_exponent");
        airCutRef_ = params.Req("neighbor.air_cut_ref_hz");
        airCutMin_ = params.Req("neighbor.air_cut_min_hz");
        airCurve_ = params.Req("neighbor.air_curve");
        gain_ = params.Req("neighbor.gain");
        orders_ = static_cast<int>(params.Req("neighbor.harmonic_orders"));
        tyreGain_ = params.Req("neighbor.tyre_gain");
        windGain_ = params.Req("neighbor.wind_gain");
        dopplerTau_ = params.Req("neighbor.doppler_tau_s");
        maxDelayS_ = params.Req("neighbor.max_delay_s");
        if (params.Failed()) {
            why = params.Why();
            return false;
        }
        if (soundSpeed_ <= 0.f || refDist_ <= 0.f || maxDist_ <= refDist_ || maxDelayS_ <= 0.f) {
            why = "neighbor: speed/distance ranges are invalid";
            return false;
        }
        if (orders_ < 1 || orders_ > 16) {
            why = "neighbor: harmonic_orders must be 1..16";
            return false;
        }
        harmonics_.assign(tables.Harmonics().begin(), tables.Harmonics().end());
        if (harmonics_.size() > static_cast<std::size_t>(orders_)) {
            harmonics_.resize(static_cast<std::size_t>(orders_));
        }
        const int delaySize = static_cast<int>(maxDelayS_ * sr_) + 8;
        for (Car& car : cars_) {
            car.delay.assign(static_cast<std::size_t>(delaySize), 0.f);
            car.dopplerLag.Configure(sr_, dopplerTau_, dopplerTau_);
        }
        Reset();
        return true;
    }

    void Reset() override {
        for (std::size_t i = 0; i < static_cast<std::size_t>(kAudioMaxNeighbors); ++i) {
            Car& car = cars_[i];
            std::fill(car.delay.begin(), car.delay.end(), 0.f);
            car.theta = 0.0;
            car.rng = 0x51ed0000u + static_cast<std::uint32_t>(i) * 7919u;
            car.writeIdx = 0;
            car.readPos = 0.0;
            car.tyreBand.Reset();
            car.airLpf.Reset();
            car.dopplerLag.Reset(1.f);
            car.in = AudioNeighborInput{};
            car.wasActive = false;
        }
        nearestDoppler_ = 1.f;
        nearestIndex_ = -1;
    }

    void SetSide(float* side) override { side_ = side; }
    int Capacity() const override { return kAudioMaxNeighbors; }

    void Set(int index, const AudioNeighborInput& input) override {
        if (index < 0 || index >= kAudioMaxNeighbors) return;
        Car& car = cars_[static_cast<std::size_t>(index)];
        if (car.in.sourceId != input.sourceId) car.wasActive = false;
        cars_[static_cast<std::size_t>(index)].in = input;
    }

    void SetInput(const AudioSourceInput&) override {}

    float MeterValue() const override { return nearestDoppler_; }

    void Render(float* dst, int frames) override {
        UpdateBlock(frames);
        const float invSr = 1.f / sr_;
        for (int i = 0; i < frames; ++i) {
            for (Car& car : cars_) {
                if (!car.in.active) continue;
                // --- 合成器 ---------------------------------------------------
                car.theta += kTwoPi * car.fireHz * invSr;
                if (car.theta >= 2.*kTwoPi) car.theta -= 2.*kTwoPi;
                const float theta = static_cast<float>(car.theta);
                float sample = 0.f;
                for (std::size_t k = 0; k < harmonics_.size(); ++k) {
                    if (harmonics_[k].order * car.fireHz > 0.45f * sr_) break;
                    const float amp = harmonics_[k].amplitude * (1.f + harmonics_[k].loadSlope * car.in.throttle);
                    sample += amp * std::sin(harmonics_[k].order * theta + harmonics_[k].phaseDeg * 0.01745329252f);
                }
                // 胎噪带（窄带噪声，中心随车速）
                const float noise = NextRand(car);
                sample += car.tyreBand.Process(noise) * car.tyreGainNow;
                sample += noise * car.windGainNow;

                // --- 延迟线：写 1.0，读按多普勒系数 --------------------------
                const int size = static_cast<int>(car.delay.size());
                car.delay[static_cast<std::size_t>(car.writeIdx)] = sample;
                car.writeIdx = (car.writeIdx + 1) % size;

                car.readPos += car.readStep + car.correction;
                while (car.readPos < 0.0) car.readPos += static_cast<double>(size);
                while (car.readPos >= static_cast<double>(size)) car.readPos -= static_cast<double>(size);

                const int i0 = static_cast<int>(car.readPos);
                const float frac = static_cast<float>(car.readPos - static_cast<double>(i0));
                const int i1 = (i0 + 1) % size;
                const float a = car.delay[static_cast<std::size_t>(i0)];
                const float b = car.delay[static_cast<std::size_t>(i1)];
                const float delayed = a + (b - a) * frac;

                // --- 空气吸收 + 距离低通 + 距离衰减 --------------------------
                const float out = car.airLpf.Process(delayed) * car.attenNow;
                if (side_) car.ears.Mix(out, float(i+1)/frames, dst[i], side_[i]);
                else dst[i] += out;
            }
        }
    }

private:
    struct Car {
        Ears ears;
        AudioNeighborInput in{};
        bool wasActive = false;
        double theta = 0.0;
        std::uint32_t rng = 1u;
        std::vector<float> delay;
        int writeIdx = 0;
        double readPos = 0.0;
        double delaySamples = 0.0;
        float doppler = 1.f;
        double readStep = 1.0;
        double correction = 0.0;
        float fireHz = 1.f;
        float tyreGainNow = 0.f;
        float windGainNow = 0.f;
        float attenNow = 0.f;
        Biquad tyreBand;
        Biquad airLpf;
        OnePoleLag dopplerLag;
    };

    static float NextRand(Car& car) {
        car.rng ^= car.rng << 13;
        car.rng ^= car.rng >> 17;
        car.rng ^= car.rng << 5;
        return static_cast<float>(car.rng >> 8) / 8388608.f - 1.f;
    }

    void UpdateBlock(int frames) {
        const float dt = frames > 0 ? static_cast<float>(frames) / sr_ : 0.f;
        nearestDoppler_ = 1.f;
        nearestIndex_ = -1;
        float nearestDist = 1e9f;
        for (int index = 0; index < kAudioMaxNeighbors; ++index) {
            Car& car = cars_[static_cast<std::size_t>(index)];
            if (!car.in.active) {
                car.wasActive = false;
                continue;
            }
            const bool fresh = !car.wasActive;
            if (fresh) {
                car.ears = {};
                std::fill(car.delay.begin(), car.delay.end(), 0.f);
                car.airLpf.Reset();
                car.tyreBand.Reset();
            }
            car.ears.Aim(car.in.azimuthDeg, car.in.elevationDeg, fresh);
            car.wasActive = true;
            float dist = car.in.distanceM;
            if (dist < refDist_) dist = refDist_;  // 近场：不衰减
            if (dist > maxDist_) dist = maxDist_;

            car.fireHz = car.in.rpm * 3.f / 60.f;  // 邻车按 6 缸四冲程（docs/audio.md §4）
            if (car.fireHz < 1.f) car.fireHz = 1.f;

            // 多普勒：1 / (1 - v_r/c)，v_r 是径向接近速度。
            float closing = car.in.closingMps;
            const float limit = 0.85f * soundSpeed_;
            if (closing > limit) closing = limit;
            if (closing < -limit) closing = -limit;
            const float target = 1.f / (1.f - closing / soundSpeed_);
            car.dopplerLag.ConfigureInterval(dt, dopplerTau_, dopplerTau_);
            if (fresh) car.dopplerLag.Reset(target);
            car.doppler = car.dopplerLag.Process(target);
            car.readStep = static_cast<double>(car.doppler);
            car.delaySamples = static_cast<double>(std::max(.1f, car.in.distanceM) / soundSpeed_ * sr_ * car.doppler);
            const double maxSamples = static_cast<double>(car.delay.size() - 4);
            if (car.delaySamples > maxSamples) car.delaySamples = maxSamples;

            // Retarded distance for constant radial speed. Slew telemetry
            // jitter slowly so frame updates do not modulate pitch.
            const double size = static_cast<double>(car.delay.size());
            const double desired = car.writeIdx - car.delaySamples;
            if (fresh) car.readPos = desired;
            double error = desired - car.readPos;
            while (error > .5*size) error -= size;
            while (error < -.5*size) error += size;
            car.correction = std::clamp(error / (.12*sr_), -.15, .15);
            const double lag = car.delaySamples + error;
            if (frames > 0)
                car.correction = std::clamp(car.readStep + car.correction,
                    1.0+(lag-size+2)/frames, 1.0+(lag-2)/frames) - car.readStep;

            car.attenNow = gain_ * std::pow(refDist_ / dist, attenExp_);
            float speed = std::fabs(car.in.speedMps);
            car.tyreGainNow = tyreGain_ * (speed / 80.f < 1.f ? speed / 80.f : 1.f);
            car.windGainNow = windGain_ * std::pow(speed / 90.f, 2.f);

            float cut = airCutRef_ * std::pow(refDist_ / dist, airCurve_);
            if (cut < airCutMin_) cut = airCutMin_;
            car.airLpf.Configure(FilterType::LowPass, sr_, cut, 0.707);
            car.tyreBand.Configure(FilterType::BandPass, sr_, 700.f + 900.f * (speed / 80.f), 1.6);

            if (car.in.distanceM < nearestDist) {
                nearestDist = car.in.distanceM;
                nearestDoppler_ = car.doppler;
                nearestIndex_ = index;
            }
        }
    }

    float sr_ = 48000.f;
    float* side_ = nullptr;
    Car cars_[kAudioMaxNeighbors];
    std::vector<EngineHarmonicRow> harmonics_;
    float soundSpeed_ = 343.f, refDist_ = 10.f, maxDist_ = 120.f, attenExp_ = 1.f;
    float airCutRef_ = 9000.f, airCutMin_ = 700.f, airCurve_ = 1.f;
    float gain_ = 0.5f, tyreGain_ = 0.4f, windGain_ = 0.15f;
    float dopplerTau_ = 0.02f, maxDelayS_ = 0.45f;
    int orders_ = 8;
    float nearestDoppler_ = 1.f;
    int nearestIndex_ = -1;
};

}  // namespace

std::unique_ptr<ISoundSource> MakeNeighborVoice(INeighborSink** sinkOut) {
    auto voice = std::make_unique<NeighborVoice>();
    if (sinkOut != nullptr) *sinkOut = voice.get();
    return voice;
}

}  // namespace apex
