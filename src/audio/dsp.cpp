module;
#include <cmath>
#include <cstdint>
#include <memory>

module rush.engine.audio;

// DSP 基础件：双二阶、一阶跟随器、4 倍真峰值插值、两种噪声发生器。
// 全部是"状态在对象里"的纯函数，没有全局单例，所以逐位可复现。
namespace apex {
namespace {

constexpr double kPiD = 3.14159265358979323846;

double Sinc(double x) {
    if (std::fabs(x) < 1e-9) return 1.0;
    return std::sin(kPiD * x) / (kPiD * x);
}

}  // namespace

// ------------------------------------------------------------------- Biquad --

void Biquad::Configure(FilterType type, double sampleRate, double freqHz, double q, double gainDb) {
    if (sampleRate <= 0.0) return;
    double f = freqHz;
    const double fMax = 0.45 * sampleRate;
    if (f < 10.0) f = 10.0;
    if (f > fMax) f = fMax;
    double qq = q;
    if (qq < 0.1) qq = 0.1;
    if (qq > 40.0) qq = 40.0;

    const double w0 = 2.0 * kPiD * f / sampleRate;
    const double cosW = std::cos(w0);
    const double sinW = std::sin(w0);
    const double alpha = sinW / (2.0 * qq);

    double b0 = 1.0, b1 = 0.0, b2 = 0.0, a0 = 1.0, a1 = 0.0, a2 = 0.0;
    switch (type) {
        case FilterType::LowPass:
            b0 = 0.5 * (1.0 - cosW);
            b1 = 1.0 - cosW;
            b2 = 0.5 * (1.0 - cosW);
            a0 = 1.0 + alpha;
            a1 = -2.0 * cosW;
            a2 = 1.0 - alpha;
            break;
        case FilterType::HighPass:
            b0 = 0.5 * (1.0 + cosW);
            b1 = -(1.0 + cosW);
            b2 = 0.5 * (1.0 + cosW);
            a0 = 1.0 + alpha;
            a1 = -2.0 * cosW;
            a2 = 1.0 - alpha;
            break;
        case FilterType::BandPass:  // 0 dB 峰值型
            b0 = alpha;
            b1 = 0.0;
            b2 = -alpha;
            a0 = 1.0 + alpha;
            a1 = -2.0 * cosW;
            a2 = 1.0 - alpha;
            break;
        case FilterType::Peak: {
            const double A = std::pow(10.0, gainDb / 40.0);
            b0 = 1.0 + alpha * A;
            b1 = -2.0 * cosW;
            b2 = 1.0 - alpha * A;
            a0 = 1.0 + alpha / A;
            a1 = -2.0 * cosW;
            a2 = 1.0 - alpha / A;
            break;
        }
    }

    b0_ = b0 / a0;
    b1_ = b1 / a0;
    b2_ = b2 / a0;
    a1_ = a1 / a0;
    a2_ = a2 / a0;
    active_ = true;
}

void Biquad::Reset() {
    z1_ = 0.0;
    z2_ = 0.0;
}

float Biquad::Process(float x) {
    if (!active_) return x;
    const double y = b0_ * x + z1_;
    z1_ = b1_ * x - a1_ * y + z2_;
    z2_ = b2_ * x - a2_ * y;
    return static_cast<float>(y);
}

// --------------------------------------------------------------- OnePoleLag --

void OnePoleLag::SetCoefficients(double dtSeconds, double tauUpS, double tauDownS) {
    const auto coef = [dtSeconds](double tau) {
        if (dtSeconds <= 0.0 || tau <= 0.0) return 1.0;
        return 1.0 - std::exp(-dtSeconds / tau);
    };
    up_ = coef(tauUpS);
    down_ = coef(tauDownS);
}

void OnePoleLag::Configure(double sampleRate, double tauUpS, double tauDownS) {
    SetCoefficients(sampleRate > 0.0 ? 1.0 / sampleRate : 0.0, tauUpS, tauDownS);
}

void OnePoleLag::ConfigureInterval(double dtSeconds, double tauUpS, double tauDownS) {
    SetCoefficients(dtSeconds, tauUpS, tauDownS);
}

void OnePoleLag::Reset(float value) { value_ = value; }

float OnePoleLag::Process(float target) {
    const double k = (target > value_) ? up_ : down_;
    value_ = static_cast<float>(value_ + (target - value_) * k);
    return value_;
}

// ---------------------------------------------------- TruePeakInterpolator ---

void TruePeakInterpolator::Reset() {
    for (float& v : hist_) v = 0.f;
    idx_ = 0;
    if (ready_) return;
    // 4 个相位 × 12 抽头：Hann 窗 sinc，中心在被插值的两个采样之间。
    // 插值区间取"最新采样往回第 2 个"（真峰值检测天生要 2 采样延迟：区间两侧
    // 都要有已知采样）。
    for (int phase = 0; phase < 4; ++phase) {
        const double t = static_cast<double>(phase) / 4.0;
        double sum = 0.0;
        for (int j = 0; j < 12; ++j) {
            const double u = static_cast<double>(j - 8) - t;
            const double window = (std::fabs(u) < 6.0) ? 0.5 * (1.0 + std::cos(kPiD * u / 6.0)) : 0.0;
            const double h = Sinc(u) * window;
            coeff_[phase][j] = h;
            sum += h;
        }
        if (std::fabs(sum) > 1e-9) {  // 每相位 DC 增益归一到 1
            for (int j = 0; j < 12; ++j) coeff_[phase][j] /= sum;
        }
    }
    ready_ = true;
}

float TruePeakInterpolator::Push(float x) {
    if (!ready_) Reset();
    hist_[idx_] = x;
    idx_ = (idx_ + 1) % 12;

    // hist_ 现在是环形；直方索引 old[i] = hist_[(idx_ + i) % 12]，old[11] = 最新。
    float ordered[12];
    for (int i = 0; i < 12; ++i) ordered[i] = hist_[(idx_ + i) % 12];

    float peak = std::fabs(ordered[8]);
    const float second = std::fabs(ordered[9]);
    if (second > peak) peak = second;
    for (int phase = 0; phase < 4; ++phase) {
        double acc = 0.0;
        for (int j = 0; j < 12; ++j) acc += coeff_[phase][j] * ordered[j];
        const float v = static_cast<float>(std::fabs(acc));
        if (v > peak) peak = v;
    }
    return peak;
}

// ------------------------------------------------------------ 噪声发生器 ----

namespace {

class WhiteNoise final : public INoiseSource {
public:
    explicit WhiteNoise(std::uint32_t seed) : state_(seed ? seed : 0x1234567u) {}

    void Reset(std::uint32_t seed) override { state_ = seed ? seed : 0x1234567u; }

    float Next() override {
        // xorshift32：确定性、无全局状态。
        state_ ^= state_ << 13;
        state_ ^= state_ >> 17;
        state_ ^= state_ << 5;
        return static_cast<float>(state_ >> 8) / 8388608.f - 1.f;
    }

private:
    std::uint32_t state_;
};

// Paul Kellet 的粉化滤波器（-3 dB/oct 量级），低频比白噪厚，用于风噪底噪与
// 滚动噪声。也是"噪声发生器可替换"的第二个实现。
class PinkNoise final : public INoiseSource {
public:
    explicit PinkNoise(std::uint32_t seed) : white_(seed ? seed : 0x1234567u) {}

    void Reset(std::uint32_t seed) override {
        white_.Reset(seed);
        // 粉化滤波器的状态也必须清零，否则"重置后逐位相同"不成立（实测踩过）。
        b0_ = b1_ = b2_ = b3_ = b4_ = b5_ = b6_ = 0.0;
    }

    float Next() override {
        const double w = white_.Next();
        b0_ = 0.99886 * b0_ + w * 0.0555179;
        b1_ = 0.99332 * b1_ + w * 0.0750759;
        b2_ = 0.96900 * b2_ + w * 0.1538520;
        b3_ = 0.86650 * b3_ + w * 0.3104856;
        b4_ = 0.55000 * b4_ + w * 0.5329522;
        b5_ = -0.7616 * b5_ - w * 0.0168980;
        const double out = b0_ + b1_ + b2_ + b3_ + b4_ + b5_ + b6_ + w * 0.5362;
        b6_ = w * 0.115926;
        return static_cast<float>(out * 0.18);  // 归一化到 ~±1
    }

private:
    WhiteNoise white_;
    double b0_ = 0, b1_ = 0, b2_ = 0, b3_ = 0, b4_ = 0, b5_ = 0, b6_ = 0;
};

}  // namespace

std::unique_ptr<INoiseSource> MakeWhiteNoise(std::uint32_t seed) {
    return std::make_unique<WhiteNoise>(seed);
}

std::unique_ptr<INoiseSource> MakePinkNoise(std::uint32_t seed) {
    return std::make_unique<PinkNoise>(seed);
}

}  // namespace apex
