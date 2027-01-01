module;
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
#include <exstl/errors.hpp>

module rush.engine.lapsim;

import rush.engine.core;
import rush.engine.track;
import rush.engine.physics;

// 准静态（QSS）圈速标尺。模型与标定过程写在 docs/lap-sim-model.md：
//   §3 算法（曲率 → 侧向极限 → 前向/后向传播）
//   §4 每个反推参数的依据
//   §5 ±10% 敏感度表（证明没有停在恰好及格的尖尖上）
namespace apex {

namespace {

constexpr float kAirDensity = 1.225f;
constexpr float kGravity = 9.81f;
constexpr float kSpeedCapMS = 120.f;   // 420 km/h：坏数据护栏，不是物理假设

struct AeroCoeffs {
    float cla = 0.f;
    float cda = 0.f;
};

// 整车等效摩擦系数：QSS 只有整车载荷 N，四轮等载 → 单轮载荷 N/4，μ 由 TireLaw
// 给出（peak 的系数读法）。峰值律本身在 `physics.cppm` 的 TireLaw 里，与驾驶侧
// 共用同一支 —— 这里不再写第二份公式（docs/lap-sim-model.md §3.2）。
//
// 以前这里写的是 μ = muPeak*(Fz/fzRef)^-n，与驾驶侧的 peak = D0*Fz0*(Fz/Fz0)^loadExp
// 是同一支律的两份抄写，靠 loadExp = 1-n 的约定对齐；现在换算只在下面 TireLaw
// 的构造处出现一次。
float MuAt(const TireLaw& law, float totalNormal) {
    return law.Mu(std::max(totalNormal * 0.25f, 1.f));
}

AeroCoeffs AeroAt(const CarSpec& spec, bool lowDrag) {
    if (!lowDrag) return AeroCoeffs{spec.claCorner, spec.cdaCorner};
    return AeroCoeffs{spec.claCorner * spec.claStraightRatio,
                      spec.cdaCorner * spec.cdaStraightRatio};
}

// 该点的**可用**纵向加速度：推力取 功率/驱动轴抓地/摩擦椭圆 三者最小值，再减
// 气动阻力与滚阻。前向传播和 trace 导出共用这一个表达式 —— 否则导出的"油门"会
// 和真正决定剖面的那条公式各说各话（AP-01：同一个物理量只写一遍）。
struct ForwardAx {
    float a = 0.f;         // m/s^2，可用纵向加速度（引擎全力时）
    float thrustN = 0.f;   // N，推力（减阻力之前）
};
ForwardAx ForwardAxAt(const CarSpec& spec, const TireLaw& tire, float v, float kappa,
                      AeroCoeffs aero, bool boost) {
    const float powerW = (spec.icePowerKw + (boost ? spec.ersDeployKw : 0.f)) * 1000.f;
    const float q = 0.5f * kAirDensity * v * v;
    const float normal = spec.mass * kGravity + q * aero.cla;
    const float mu = MuAt(tire, normal);
    const float fMax = mu * normal;
    const float fLat = spec.mass * v * v * kappa;
    const float ellipse = fLat < fMax ? std::sqrt(fMax * fMax - fLat * fLat) : 0.f;
    const float traction = mu * spec.muLonRatio * normal * spec.driveShare;
    const float thrust = std::min(std::min(powerW / std::max(v, 1.f), traction), ellipse);
    const float drag = q * aero.cda + spec.rollingResistance * spec.mass * kGravity;
    return ForwardAx{(thrust - drag) / spec.mass, thrust};
}

// 弯道极限：m*v^2*k = mu(N)*N，N = m*g + q*ClA。左边随 v 增、右边也随 v 增
// （下压力），所以解可能不存在（下压力把侧向"变成免费"）——此时返回上限。
// 单调性：f(v) = m v^2 k - mu(N) N，在 k 足够大时 f 单调增 → 二分收敛。
float CornerLimit(const CarSpec& spec, const TireLaw& tire, float k, AeroCoeffs aero) {
    if (!(k > 1e-7f)) return kSpeedCapMS;
    const float w = spec.mass * kGravity;
    auto excess = [&](float v) {
        const float q = 0.5f * kAirDensity * v * v;
        const float n = w + q * aero.cla;
        return spec.mass * v * v * k - MuAt(tire, n) * n;
    };
    if (excess(kSpeedCapMS) <= 0.f) return kSpeedCapMS;
    float lo = 1.f, hi = kSpeedCapMS;
    for (int i = 0; i < 60; ++i) {
        const float mid = 0.5f * (lo + hi);
        if (excess(mid) <= 0.f) lo = mid;
        else hi = mid;
    }
    return 0.5f * (lo + hi);
}

std::vector<std::string> SplitCsvLine(const std::string& line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) {
        const size_t b = field.find_first_not_of(" \t\r\n");
        const size_t e = field.find_last_not_of(" \t\r\n");
        out.push_back(b == std::string::npos ? std::string() : field.substr(b, e - b + 1));
    }
    return out;
}

bool IsBlankOrComment(const std::string& line) {
    for (char c : line) {
        if (c == '#') return true;
        if (c != ' ' && c != '\t' && c != '\r' && c != '\n') return false;
    }
    return true;
}

// Windows 编辑器（含 PowerShell 5.1 的 Set-Content -Encoding utf8）会写 UTF-8 BOM。
// 它是真实存在的外部输入差异，在边界上吃掉一次，别让第一行变成"未知字段"。
std::string StripBom(std::string line) {
    if (line.size() >= 3 && static_cast<unsigned char>(line[0]) == 0xEF &&
        static_cast<unsigned char>(line[1]) == 0xBB &&
        static_cast<unsigned char>(line[2]) == 0xBF) {
        line.erase(0, 3);
    }
    return line;
}

// 低阻位区段 → 逐样品布尔。先按几何（半径阈值）取，再把短于作动器时间的区段
// 丢掉：2026 的 Z↔X 是 ≤400 ms 的机械切换，"在直道上来回翻"不是物理。
std::vector<char> BuildLowDragMask(const CarSpec& spec, const Track& track, int corridorId,
                                   const std::vector<float>& k, const std::vector<float>& speed,
                                   float step) {
    const size_t n = k.size();
    std::vector<char> mask(n, 0);
    const bool automatic = spec.activeAero;
    const bool drsMode = spec.drs;
    if (!automatic && !drsMode) return mask;

    for (size_t i = 0; i < n; ++i) {
        const float d = static_cast<float>(i) * step;
        if (automatic) {
            const float radius = k[i] > 1e-6f ? 1.f / k[i] : 1e6f;
            mask[i] = radius > spec.straightRadius ? 1 : 0;
        } else if (corridorId == 0 && track.InDrsZone(d)) {
            mask[i] = 1;
        }
    }
    if (!automatic || spec.actuatorMs <= 0.f) return mask;

    // 最小驻留长度：0.4 s × 该处速度（用第一遍剖面的速度，避免又一层耦合）。
    const float dwell = spec.actuatorMs * 0.001f;
    {
        std::vector<char> out(n, 0);
        size_t i = 0;
        while (i < n) {
            const char value = mask[i];
            size_t j = i;
            while (j < n && mask[j] == value) ++j;
            // 环状首尾相同区间在 wrap 处会被切开，按两段分别判；短段直接归零。
            const float span = static_cast<float>(j - i) * step;
            float vRef = 0.f;
            for (size_t q = i; q < j; ++q) vRef = std::max(vRef, speed[q]);
            const bool keep = (value == 0) || span >= dwell * std::max(vRef, 10.f);
            if (keep) {
                for (size_t q = i; q < j; ++q) out[q] = value;
            }
            i = j;
        }
        mask.swap(out);
    }
    return mask;
}

}  // namespace

rush::Result<std::vector<LapReference>> LoadLapReference(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        EX_FAIL("lapsim: cannot open lap reference '" + path + "'");
    }
    std::vector<LapReference> out;
    std::string line;
    int lineNo = 0;
    while (std::getline(in, line)) {
        ++lineNo;
        if (lineNo == 1) line = StripBom(std::move(line));
        if (IsBlankOrComment(line)) continue;
        const std::vector<std::string> f = SplitCsvLine(line);
        if (f.size() < 4) {
            EX_FAIL("lapsim: " + path + ":" + std::to_string(lineNo) +
                    " needs 'season,window_lo_s,window_hi_s,pole_s'");
        }
        LapReference r;
        r.season = f[0];
        r.windowLo = std::strtof(f[1].c_str(), nullptr);
        r.windowHi = std::strtof(f[2].c_str(), nullptr);
        r.pole = std::strtof(f[3].c_str(), nullptr);
        if (r.season.empty()) {
            EX_FAIL("lapsim: " + path + ":" + std::to_string(lineNo) + " has an empty season");
        }
        if (!(r.pole > 1.f) || !(r.windowLo > 1.f) || !(r.windowHi > r.windowLo)) {
            EX_FAIL("lapsim: " + path + ":" + std::to_string(lineNo) +
                    " has a bad window (need 1 < lo < hi and pole > 1)");
        }
        for (const LapReference& prev : out) {
            if (prev.season == r.season) {
                EX_FAIL("lapsim: " + path + ": season '" + r.season + "' appears twice");
            }
        }
        out.push_back(r);
    }
    if (out.empty()) EX_FAIL("lapsim: " + path + " has no rows");
    return out;
}

rush::Result<CarSpec> LoadCarSpec(const std::string& path, std::vector<std::string>* seenKeys) {
    std::ifstream in(path);
    if (!in) {
        EX_FAIL("lapsim: cannot open car spec '" + path + "'");
    }
    CarSpec spec;
    bool sawLabel = false;
    std::string line;
    int lineNo = 0;
    while (std::getline(in, line)) {
        ++lineNo;
        if (lineNo == 1) line = StripBom(std::move(line));
        if (IsBlankOrComment(line)) continue;
        const std::vector<std::string> f = SplitCsvLine(line);
        if (f.size() < 2) {
            EX_FAIL("lapsim: " + path + ":" + std::to_string(lineNo) +
                    " needs at least 'key,value'");
        }
        const std::string& key = f[0];
        const std::string& raw = f[1];
        if (seenKeys && !key.empty()) seenKeys->push_back(key);
        const float v = std::strtof(raw.c_str(), nullptr);
        const bool flag = (raw == "1" || raw == "true" || raw == "yes");

        if (key == "label") { spec.label = raw; sawLabel = true; }
        else if (key == "mass_kg") spec.mass = v;
        else if (key == "wheelbase_mm") spec.wheelbase = v * 0.001f;
        else if (key == "width_mm") spec.width = v * 0.001f;
        else if (key == "tyre_mu_peak") spec.muPeak = v;
        else if (key == "tyre_fz_ref_n") spec.fzRef = v;
        else if (key == "tyre_load_exp") spec.loadExp = v;
        else if (key == "tyre_mu_lon_ratio") spec.muLonRatio = v;
        else if (key == "aero_cla_corner") spec.claCorner = v;
        else if (key == "aero_cda_corner") spec.cdaCorner = v;
        else if (key == "aero_cla_straight_ratio") spec.claStraightRatio = v;
        else if (key == "aero_cda_straight_ratio") spec.cdaStraightRatio = v;
        else if (key == "aero_active") spec.activeAero = flag;
        else if (key == "aero_drs") spec.drs = flag;
        else if (key == "aero_actuator_ms") spec.actuatorMs = v;
        else if (key == "aero_straight_radius_m") spec.straightRadius = v;
        else if (key == "power_ice_kw") spec.icePowerKw = v;
        else if (key == "power_ers_deploy_kw") spec.ersDeployKw = v;
        else if (key == "power_ers_regen_kw") spec.ersRegenKw = v;
        else if (key == "ers_energy_mj") spec.ersEnergyMJ = v;
        else if (key == "ers_recover_mj") spec.ersRecoverMJ = v;
        else if (key == "ers_continuous") spec.ersContinuous = flag;
        else if (key == "drive_share") spec.driveShare = v;
        else if (key == "brake_decel_cap_g") spec.brakeDecelCapG = v;
        else if (key == "rolling_resistance") spec.rollingResistance = v;
        else {
            // 拼错的名字不许静默变成默认值：那等于用旧数据跑新模型（AP-10）。
            EX_FAIL("lapsim: " + path + ":" + std::to_string(lineNo) + " unknown field '" +
                    key + "'");
        }
    }
    if (!sawLabel || spec.label.empty()) EX_FAIL("lapsim: " + path + " has no 'label'");
    if (!(spec.mass > 1.f)) EX_FAIL("lapsim: " + path + " mass_kg must be > 1");
    if (!(spec.claCorner >= 0.f) || !(spec.cdaCorner > 0.f)) {
        EX_FAIL("lapsim: " + path + " aero coefficients out of range");
    }
    return spec;
}

// ---------------------------------------------------------------------------
// CarSpec → VehicleParams（驾驶车的参数集）
//
// 之前驾驶侧全是写死常量（physics.cppm 的默认值），与 assets/cars/*.csv 没有
// 任何共享代码：标定出来的是"标尺上的车"，开的是另一台。这里把两者接上，
// 并且**逐字段点名**：
//   · 文件打不开     → 一行 WARN + 打印回退值，返回 base
//   · 字段没写       → 一行 WARN + 打印该字段回退到多少
//   · 有值但驾驶侧没有对应参数 → 一行 WARN 列出来（不许"读进来了但没用"）
// 所有单位换算都写在这里，CSV 保持规则原单位。
VehicleParams VehicleParamsForSeason(const std::string& season, const VehicleParams& base) {
    VehicleParams p = base;
    const std::string path = DataPath("assets/cars/" + season + ".csv");
    std::vector<std::string> seen;
    auto loaded = LoadCarSpec(path, &seen);
    if (!loaded) {
        std::printf("[car-data] WARN %s: %s\n", path.c_str(), loaded.error().message.c_str());
        std::printf("[car-data] WARN 回退到内置默认值：mass %.0f kg / ClA %.2f / CdA %.2f / "
                    "μ0 %.2f (Fz0 %.0f N, n %.2f) / ICE@%.0f rpm %.1f Nm / brake %.0f N\n",
                    static_cast<double>(p.mass), static_cast<double>(p.aero.downforceArea),
                    static_cast<double>(p.aero.dragArea),
                    static_cast<double>(p.frontTire.D0), static_cast<double>(p.frontTire.Fz0),
                    static_cast<double>(TireLaw::CsvFromLoadExp(p.frontTire.loadExp)),
                    static_cast<double>(p.engine.peakRpm),
                    static_cast<double>(p.engine.maxTorque),
                    static_cast<double>(p.gearbox.brakeForceMax));
        return p;
    }
    const CarSpec& s = *loaded;

    auto have = [&seen](const char* key) {
        return std::find(seen.begin(), seen.end(), key) != seen.end();
    };
    auto missing = [&path](const char* key, double fallback) {
        std::printf("[car-data] WARN %s: 缺少字段 '%s' → 该字段回退 %g\n", path.c_str(), key,
                    fallback);
    };

    if (have("mass_kg")) p.mass = s.mass; else missing("mass_kg", p.mass);
    if (have("wheelbase_mm")) p.wheelbase = s.wheelbase; else missing("wheelbase_mm", p.wheelbase);

    // 轮胎：驾驶侧存的是 TireLaw 的参数（physics.cppm），peak = D0·Fz0·(Fz/Fz0)^loadExp，
    // 有效 μ = D0·(Fz/Fz0)^(loadExp-1)。CSV 的 μ = μ0·(Fz/Fz0)^-n 要换成力指数，换算
    // 由 TireLaw::LoadExpFromCsv / CsvFromLoadExp 给（报告回退值时用同一条，不手写 1-…）。
    if (have("tyre_mu_peak")) {
        p.frontTire.D0 = s.muPeak;
        p.rearTire.D0 = s.muPeak;
    } else {
        missing("tyre_mu_peak", p.frontTire.D0);
    }
    if (have("tyre_fz_ref_n")) {
        p.frontTire.Fz0 = s.fzRef;
        p.rearTire.Fz0 = s.fzRef;
    } else {
        missing("tyre_fz_ref_n", p.frontTire.Fz0);
    }
    if (have("tyre_load_exp")) {
        p.frontTire.loadExp = TireLaw::LoadExpFromCsv(s.loadExp);
        p.rearTire.loadExp = TireLaw::LoadExpFromCsv(s.loadExp);
    } else {
        missing("tyre_load_exp", TireLaw::CsvFromLoadExp(p.frontTire.loadExp));
    }

    if (have("aero_cla_corner")) p.aero.downforceArea = s.claCorner;
    else missing("aero_cla_corner", p.aero.downforceArea);
    if (have("aero_cda_corner")) p.aero.dragArea = s.cdaCorner;
    else missing("aero_cda_corner", p.aero.dragArea);

    // 动力：驾驶侧的 engine 只认峰值扭矩，功率 = 扭矩 × peakRpm。
    if (have("power_ice_kw")) {
        const float peakOmega = p.engine.peakRpm * 2.f * 3.14159265358979f / 60.f;
        p.engine.maxTorque = s.icePowerKw * 1000.f / peakOmega;
    } else {
        missing("power_ice_kw", p.engine.maxTorque / (p.engine.peakRpm * 2.f * 3.14159265358979f / 60.f) * 0.001);
    }
    if (have("power_ers_deploy_kw")) {
        // CSV already specifies peak electrical power, including override.
        p.ers.deployPower = s.ersDeployKw * 1000.f;
        p.ers.overtakeMultiplier = 1.f;
    }
    else missing("power_ers_deploy_kw", p.ers.deployPower * 0.001);
    if (have("power_ers_regen_kw")) p.ers.regenPower = s.ersRegenKw * 1000.f;
    else missing("power_ers_regen_kw", p.ers.regenPower * 0.001);
    if (have("ers_energy_mj")) p.ers.capacity = s.ersEnergyMJ * 1.0e6f;
    else missing("ers_energy_mj", p.ers.capacity * 1.0e-6);

    // 制动：CSV 给的是减速度上限 [g]，驾驶侧给的是总制动力 [N]。
    if (have("brake_decel_cap_g")) {
        p.gearbox.brakeForceMax = s.brakeDecelCapG * p.mass * 9.81f;
    } else {
        missing("brake_decel_cap_g", p.gearbox.brakeForceMax / (p.mass * 9.81f));
    }

    // 静态配重：drive_share 是**后轴**静态载荷比。前后轴硬点在 ±wheelbase/2，
    // 对质心取矩得
    //   后轴载荷比 = 0.5 − comZ / wheelbase      （= drive_share）
    //   前轴载荷比 = 0.5 + comZ / wheelbase      （= 1 − drive_share）
    // 所以反过来解 comZ = (0.5 − drive_share)·wheelbase（负值 = 质心后移 → 后轴更重）。
    // 轴距必须用同一份数据里的值（上面已按 CSV 覆盖过 p.wheelbase）。
    if (have("drive_share")) {
        p.comTargetZ = (0.5f - s.driveShare) * p.wheelbase;
        // Equivalent wheel rates (tyre and spring in series), 5 Hz, zeta 0.52.
        const float omega = 31.415927f;
        const float front = 0.5f * p.mass * (1.f - s.driveShare);
        const float rear = 0.5f * p.mass * s.driveShare;
        auto& ride = p.suspension;
        ride.springKf = front * omega * omega;
        ride.springKr = rear * omega * omega;
        ride.damperCf = 1.04f * front * omega;
        ride.damperCr = 1.04f * rear * omega;
        // Keep roll support as wheel rates rise (bar acts on differential travel).
        ride.kArbF = .16f * ride.springKf;
        ride.kArbR = .12f * ride.springKr;
        ride.suspensionRestLength = 0.112f + 9.81f / (omega * omega);
        ride.suspensionMaxTravel = 0.055f;
        ride.bumpStopTravel = 0.020f;
    } else {
        missing("drive_share", 0.5f - p.comTargetZ / p.wheelbase);
    }
    // 滚阻是轮端力矩，驾驶侧按 Crr 直接吃（vehicle_impl.cpp 的轮循环，独立实参）。
    if (have("rolling_resistance")) p.rollingResistance = s.rollingResistance;
    else missing("rolling_resistance", p.rollingResistance);

    // 读到了但驾驶侧没有对应参数：点名，不许静默丢弃。
    const char* unmapped[] = {
        "width_mm",           "tyre_mu_lon_ratio",   "aero_cla_straight_ratio",
        "aero_cda_straight_ratio", "aero_active",    "aero_drs",
        "aero_actuator_ms",   "aero_straight_radius_m", "ers_recover_mj",
        "ers_continuous",
    };
    std::string dropped;
    for (const char* key : unmapped) {
        if (!have(key)) continue;
        if (!dropped.empty()) dropped += ", ";
        dropped += key;
    }
    if (!dropped.empty()) {
        std::printf("[car-data] WARN %s: 这些字段在驾驶侧没有对应参数，未生效：%s\n",
                    path.c_str(), dropped.c_str());
    }

    std::printf("[car-data] season=%s 已接线：mass %.0f kg, wheelbase %.2f m, "
                "mu0 %.2f @ %.0f N (n %.2f), ClA %.2f, CdA %.2f, "
                "ICE %.1f Nm@%.0f rpm (%.0f kW), ERS %.0f/%.0f kW, ES %.2f MJ, "
                "brake %.2f g -> %.0f N, comZ %+.4f m (rear %.3f), Crr %.4f\n",
                season.c_str(), static_cast<double>(p.mass), static_cast<double>(p.wheelbase),
                static_cast<double>(p.frontTire.D0), static_cast<double>(p.frontTire.Fz0),
                static_cast<double>(TireLaw::CsvFromLoadExp(p.frontTire.loadExp)),
                static_cast<double>(p.aero.downforceArea), static_cast<double>(p.aero.dragArea),
                static_cast<double>(p.engine.maxTorque), static_cast<double>(p.engine.peakRpm),
                static_cast<double>(p.engine.maxTorque * p.engine.peakRpm * 2.f *
                                    3.14159265358979f / 60.f * 0.001),
                static_cast<double>(p.ers.deployPower * 1e-3f),
                static_cast<double>(p.ers.regenPower * 1e-3f),
                static_cast<double>(p.ers.capacity * 1e-6f),
                static_cast<double>(p.gearbox.brakeForceMax / (p.mass * 9.81f)),
                static_cast<double>(p.gearbox.brakeForceMax),
                static_cast<double>(p.comTargetZ),
                static_cast<double>(0.5f - p.comTargetZ / p.wheelbase),
                static_cast<double>(p.rollingResistance));
    return p;
}

LapSimResult SimulateLap(const Track& track, const CarSpec& spec, float step,
                         float curvatureHalfWindow, int corridorId) {
    LapSimResult r;
    r.carLabel = spec.label;
    if (corridorId < 0 || corridorId >= track.CorridorCount()) {
        r.error = "lapsim: bad corridor id";
        return r;
    }
    const TrackCorridor& corridor = track.CorridorAt(corridorId);
    const float length = corridor.length;
    if (!(length > 50.f) || !(step > 0.1f)) {
        r.error = "lapsim: track too short or bad step";
        return r;
    }
    const int n = static_cast<int>(length / step);
    if (n < 16) {
        r.error = "lapsim: not enough samples";
        return r;
    }
    const int half = std::max(1, static_cast<int>(std::lround(curvatureHalfWindow / step)));

    // 本车的峰值律：CarSpec 的 (muPeak, fzRef, n) 是 CSV 口径，换算经由 TireLaw 自
    // 己的 `FromCsv`（n = -muExp，见 LoadExpFromMuExp），这里不写算式。构建一次共用。
    const TireLaw tire = TireLaw::FromCsv(spec.muPeak, spec.fzRef, spec.loadExp);

    // ---- 1. 曲率：±half 两点的切线夹角 / 基线长度（|κ|，只关心半径）----------
    // 位置一律来自 Track::PositionAt（唯一那份中线几何，AP-01）；曲率是速度模型
    // 的派生量，不是第二份几何。
    std::vector<Vec3> pts(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) pts[static_cast<size_t>(i)] = track.PositionAt(corridorId, i * step);
    std::vector<float> k(static_cast<size_t>(n), 0.f);
    for (int i = 0; i < n; ++i) {
        const Vec3 a = pts[static_cast<size_t>((i - half + n) % n)];
        const Vec3 b = pts[static_cast<size_t>((i + half) % n)];
        const Vec3 c = pts[static_cast<size_t>(i)];
        const float h1 = std::atan2(b.z - c.z, b.x - c.x);
        const float h0 = std::atan2(c.z - a.z, c.x - a.x);
        float d = h1 - h0;
        while (d > kPi) d -= 2.f * kPi;
        while (d < -kPi) d += 2.f * kPi;
        k[static_cast<size_t>(i)] = std::fabs(d) / (2.f * static_cast<float>(half) * step);
    }

    // ---- 2. 循环：先按"全 Z 模式"求一遍剖面，再用它定低阻位区段 ---------------
    // 模式按**几何**判定（半径阈值），只有"最小驻留长度"要用到速度，所以两遍足够。
    std::vector<float> speed(static_cast<size_t>(n), kSpeedCapMS);
    std::vector<char> lowDrag;
    std::vector<char> deploy(static_cast<size_t>(n), 1);   // 第 1 轮按"电够用"算
    const float ersW = spec.ersDeployKw * 1000.f;
    const float brakeCapN = spec.brakeDecelCapG * kGravity * spec.mass;
    float recoverJ = 0.f;
    float budgetJ = spec.ersEnergyMJ * 1e6f;
    float deployJ = 0.f;

    for (int round = 0; round < 5; ++round) {
        std::fill(speed.begin(), speed.end(), kSpeedCapMS);
        std::vector<float> cap(static_cast<size_t>(n), 0.f);
        for (int i = 0; i < n; ++i) {
            const bool low = !lowDrag.empty() && lowDrag[static_cast<size_t>(i)] != 0;
            cap[static_cast<size_t>(i)] =
                CornerLimit(spec, tire, k[static_cast<size_t>(i)], AeroAt(spec, low));
            speed[static_cast<size_t>(i)] = cap[static_cast<size_t>(i)];
        }

        // 前向：牵引受 功率 / 驱动轴抓地 / 摩擦椭圆 三者约束。
        for (int sweep = 0; sweep < 30; ++sweep) {
            float worst = 0.f;
            for (int i = 0; i < n; ++i) {
                const int j = (i + 1) % n;
                const bool low = !lowDrag.empty() && lowDrag[static_cast<size_t>(i)] != 0;
                const float v = speed[static_cast<size_t>(i)];
                const bool boost = deploy[static_cast<size_t>(i)] != 0;
                const float a =
                    ForwardAxAt(spec, tire, v, k[static_cast<size_t>(i)], AeroAt(spec, low), boost).a;
                const float allow =
                    std::min(std::sqrt(std::max(0.f, v * v + 2.f * a * step)), cap[static_cast<size_t>(j)]);
                if (allow < speed[static_cast<size_t>(j)] - 1e-9f) {
                    worst = std::max(worst, speed[static_cast<size_t>(j)] - allow);
                    speed[static_cast<size_t>(j)] = allow;
                }
            }
            if (worst < 1e-7f) break;
        }

        // 后向：制动受 系统上限 / 纵向抓地 / 摩擦椭圆 三者约束，另加气动阻力。
        for (int sweep = 0; sweep < 40; ++sweep) {
            float worst = 0.f;
            for (int i = n - 1; i >= 0; --i) {
                const int j = (i + 1) % n;
                const bool low = !lowDrag.empty() && lowDrag[static_cast<size_t>(j)] != 0;
                const AeroCoeffs aero = AeroAt(spec, low);
                const float v = speed[static_cast<size_t>(j)];
                const float q = 0.5f * kAirDensity * v * v;
                const float normal = spec.mass * kGravity + q * aero.cla;
                const float mu = MuAt(tire, normal);
                const float fMax = mu * normal;
                const float fLat = spec.mass * v * v * k[static_cast<size_t>(j)];
                const float ellipse = fLat < fMax ? std::sqrt(fMax * fMax - fLat * fLat) : 0.f;
                const float grip = mu * spec.muLonRatio * normal;
                const float brakeN = std::min(std::min(brakeCapN, grip), ellipse);
                const float drag = q * aero.cda + spec.rollingResistance * spec.mass * kGravity;
                const float a = (brakeN + drag) / spec.mass;
                const float allow = std::min(std::sqrt(std::max(0.f, v * v + 2.f * a * step)),
                                             speed[static_cast<size_t>(i)]);
                if (allow < speed[static_cast<size_t>(i)] - 1e-9f) {
                    worst = std::max(worst, speed[static_cast<size_t>(i)] - allow);
                    speed[static_cast<size_t>(i)] = allow;
                }
            }
            if (worst < 1e-7f) break;
        }

        const std::vector<char> next = BuildLowDragMask(spec, track, corridorId, k, speed, step);
        if (!(next == lowDrag)) lowDrag = next;

        // ---- ERS 能量账（docs/lap-sim-model.md §3.6）--------------------------
        // 1) 回收：制动段上 MGU-K 最多吃掉 min(峰值, F_brake*v)，总量受规则上限约束。
        // 2) 预算：没有 MGU-H（2026）时"能部署的 = 回收到的"；有 MGU-H（2025）
        //    时 MGU-K 由 MGU-H 直供，ES 的 4 MJ 只是电池那条路，不构成峰值约束。
        // 3) 部署点位：同样的焦耳，放在低速端换来的 Δv 最大（Δv = ΔP·ds/v²），
        //    所以按速度从低到高分配，用尽即止 —— 这也自然复现真车的"直道末端
        //    电用完"（2026 的 deployment cliff），而不是把尾速越推越高。
        float recovered = 0.f;
        for (int i = 0; i < n; ++i) {
            const int j = (i + 1) % n;
            const float v0 = speed[static_cast<size_t>(i)];
            const float v1 = speed[static_cast<size_t>(j)];
            const float accel = (v1 * v1 - v0 * v0) / (2.f * step);
            if (accel >= 0.f) continue;
            const float force = spec.mass * (-accel);
            const float pRegen = std::min(spec.ersRegenKw * 1000.f, force * v0);
            recovered += pRegen * (step / std::max(v0, 1.f));
            if (recovered >= spec.ersRecoverMJ * 1e6f) {
                recovered = spec.ersRecoverMJ * 1e6f;
                break;
            }
        }
        recoverJ = recovered;
        budgetJ = spec.ersContinuous ? spec.ersEnergyMJ * 1e6f
                                     : std::min(spec.ersEnergyMJ * 1e6f, recovered);

        std::vector<char> nextDeploy(static_cast<size_t>(n), 0);
        if (spec.ersContinuous) {
            std::fill(nextDeploy.begin(), nextDeploy.end(), 1);
        } else {
            // 候选 = 功率受限（P/v 就是推力瓶颈）的样品；按 v 升序买到预算用尽。
            struct Slot { float v; float cost; int idx; };
            std::vector<Slot> slots;
            slots.reserve(static_cast<size_t>(n));
            for (int i = 0; i < n; ++i) {
                const float v = speed[static_cast<size_t>(i)];
                if (v < 1.f) continue;
                const bool low = !lowDrag.empty() && lowDrag[static_cast<size_t>(i)] != 0;
                const AeroCoeffs aero = AeroAt(spec, low);
                const float q = 0.5f * kAirDensity * v * v;
                const float normal = spec.mass * kGravity + q * aero.cla;
                const float traction =
                    MuAt(tire, normal) * spec.muLonRatio * normal * spec.driveShare;
                if (spec.PowerW() / v > traction) continue;   // 抓地受限，电帮不上忙
                slots.push_back(Slot{v, ersW * (step / v), i});
            }
            std::stable_sort(slots.begin(), slots.end(), [](const Slot& a, const Slot& b) {
                if (a.v != b.v) return a.v < b.v;
                return a.idx < b.idx;
            });
            float spent = 0.f;
            for (const Slot& s : slots) {
                if (spent + s.cost > budgetJ) break;
                nextDeploy[static_cast<size_t>(s.idx)] = 1;
                spent += s.cost;
            }
        }
        const bool dragStable = (next == lowDrag);
        lowDrag = next;
        const bool deployStable = (nextDeploy == deploy);
        deploy = nextDeploy;
        if (dragStable && deployStable) break;
    }

    // ---- 3. 统计 -----------------------------------------------------------------
    r.ok = true;
    r.trackLength = length;
    float lap = 0.f;
    int topIdx = 0, minIdx = 0;
    r.profile.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        const float v = std::max(speed[static_cast<size_t>(i)], 1.f);
        lap += step / v;
        if (speed[static_cast<size_t>(i)] > speed[static_cast<size_t>(topIdx)]) topIdx = i;
        if (speed[static_cast<size_t>(i)] < speed[static_cast<size_t>(minIdx)]) minIdx = i;
        const bool low = !lowDrag.empty() && lowDrag[static_cast<size_t>(i)] != 0;
        const bool boost = deploy[static_cast<size_t>(i)] != 0;
        const float vRaw = speed[static_cast<size_t>(i)];
        const ForwardAx fwd =
            ForwardAxAt(spec, tire, vRaw, k[static_cast<size_t>(i)], AeroAt(spec, low), boost);
        r.profile.push_back(LapSimSegment{static_cast<float>(i) * step, vRaw, low, boost,
                                          fwd.a, fwd.thrustN});
        if (low) ++r.straightModeSamples;
        // 电侧能量账：只在真的开了部署的样品上计（部署点位由上面那轮 ERS 分配定）。
        if (!deploy.empty() && deploy[static_cast<size_t>(i)] != 0) {
            ++r.deploySamples;
            deployJ += ersW * (step / v);
        }
    }
    r.lapTime = lap;
    r.topSpeedKmh = speed[static_cast<size_t>(topIdx)] * 3.6f;
    r.topSpeedAt = static_cast<float>(topIdx) * step;
    r.minSpeedKmh = speed[static_cast<size_t>(minIdx)] * 3.6f;
    r.minSpeedAt = static_cast<float>(minIdx) * step;
    r.deployEnergyMJ = deployJ * 1e-6f;
    r.recoverEnergyMJ = recoverJ * 1e-6f;
    r.deployBudgetMJ = budgetJ * 1e-6f;
    // MGU-H 直供的车：ES 那条路最多出 ersEnergyMJ，其余由 MGU-H 直供（不经过电池）。
    // 门禁要对的是**电池那条路**，不是总部署能量。
    if (spec.ersContinuous) {
        r.deployFromEsMJ = std::min(r.deployEnergyMJ, spec.ersEnergyMJ);
        r.deployBudgetMJ = spec.ersEnergyMJ;
    } else {
        r.deployFromEsMJ = r.deployEnergyMJ;
    }

    // ---- 4. 分段：读地图自己的 sector 区（zones.csv），没有就按三等分 -------------
    std::array<float, 4> bounds{0.f, 1.f / 3.f, 2.f / 3.f, 1.f};
    int sectorZones = 0;
    for (const ZoneRange& z : corridor.zones) {
        if (z.kind != ZoneKind::Sector || length <= 0.f) continue;
        if (sectorZones < 3) {
            bounds[static_cast<size_t>(sectorZones)] = z.start / length;
            bounds[static_cast<size_t>(sectorZones) + 1] = z.end / length;
            ++sectorZones;
        }
    }
    if (sectorZones == 3) {
        bounds[0] = std::min(bounds[0], 0.f);
        bounds[3] = std::max(bounds[3], 1.f);
    } else {
        bounds = {0.f, 1.f / 3.f, 2.f / 3.f, 1.f};
    }
    r.sector = {0.f, 0.f, 0.f};
    for (int i = 0; i < n; ++i) {
        const float t = static_cast<float>(i) * step / length;
        int s = 0;
        while (s < 2 && t >= bounds[static_cast<size_t>(s) + 1]) ++s;
        r.sector[static_cast<size_t>(s)] += step / std::max(speed[static_cast<size_t>(i)], 1.f);
    }

    r.corners = DetectCorners(r.profile);
    {
        // 候选总数（未截断）——报告里和 16 一起打印，噪声变多了一眼能看见。
        int peaks = 0;
        for (size_t i = 0; i < r.profile.size(); ++i) {
            const size_t prev = (i + r.profile.size() - 1) % r.profile.size();
            const size_t next = (i + 1) % r.profile.size();
            const float v = r.profile[i].speed;
            if (v <= r.profile[prev].speed && v <= r.profile[next].speed) ++peaks;
        }
        r.cornerCandidates = peaks;
    }
    for (LapSimCorner& c : r.corners) {
        const int idx = std::clamp(static_cast<int>(std::lround(c.apexDistance / step)), 0, n - 1);
        c.radius = k[static_cast<size_t>(idx)] > 1e-6f ? 1.f / k[static_cast<size_t>(idx)] : 0.f;
    }
    return r;
}

std::vector<LapSimCorner> DetectCorners(const std::vector<LapSimSegment>& profile,
                                       float minGapMeters, int maxCorners, float minDropKmh) {
    std::vector<LapSimCorner> out;
    const int n = static_cast<int>(profile.size());
    if (n < 16) return out;
    const float step = profile.size() > 1 ? profile[1].distance - profile[0].distance : 1.f;
    const int win = std::max(1, static_cast<int>(std::lround(8.f / std::max(step, 0.1f))));
    const int reach = std::max(1, static_cast<int>(std::lround(120.f / std::max(step, 0.1f))));

    // 1) 候选：±win 内的局部极小，且 ±reach 内的最高速度比它高 minDropKmh。
    struct Cand { float distance; float speed; float drop; };
    std::vector<Cand> cands;
    for (int i = 0; i < n; ++i) {
        const float v = profile[static_cast<size_t>(i)].speed;
        bool lowest = true;
        for (int dsl = -win; dsl <= win && lowest; ++dsl) {
            if (dsl == 0) continue;
            const int j = ((i + dsl) % n + n) % n;
            if (profile[static_cast<size_t>(j)].speed < v) lowest = false;
        }
        if (!lowest) continue;
        float peak = v;
        for (int dsl = -reach; dsl <= reach; ++dsl) {
            const int j = ((i + dsl) % n + n) % n;
            peak = std::max(peak, profile[static_cast<size_t>(j)].speed);
        }
        const float drop = (peak - v) * 3.6f;
        if (drop < minDropKmh) continue;
        cands.push_back(Cand{profile[static_cast<size_t>(i)].distance, v, drop});
    }

    // 2) 相邻 minGapMeters 之内的候选合成一个（同一弯的多次触底）。
    std::vector<Cand> merged;
    for (const Cand& c : cands) {
        if (!merged.empty() && c.distance - merged.back().distance < minGapMeters) {
            if (c.speed < merged.back().speed) merged.back() = c;
        } else {
            merged.push_back(c);
        }
    }

    // 3) 候选多于 maxCorners 时按下降幅度取前 N（再按弧长排回去）。
    std::vector<Cand> kept = merged;
    if (maxCorners > 0 && static_cast<int>(kept.size()) > maxCorners) {
        std::stable_sort(kept.begin(), kept.end(),
                         [](const Cand& a, const Cand& b) { return a.drop > b.drop; });
        kept.resize(static_cast<size_t>(maxCorners));
        std::sort(kept.begin(), kept.end(),
                  [](const Cand& a, const Cand& b) { return a.distance < b.distance; });
    }

    int index = 0;
    for (const Cand& m : kept) {
        LapSimCorner c;
        c.index = ++index;
        c.apexDistance = m.distance;
        c.apexSpeedKmh = m.speed * 3.6f;
        c.timeFromPrev = 0.f;
        c.radius = 0.f;   // 由调用方按曲率补（保持本函数只吃剖面）
        out.push_back(c);
    }
    // 段用时：相邻弯心之间按剖面求和（首弯从起点算）。
    size_t seg = 0;
    float acc = 0.f;
    for (auto& c : out) {
        while (seg < profile.size() && profile[seg].distance < c.apexDistance) {
            acc += step / std::max(profile[seg].speed, 1.f);
            ++seg;
        }
        c.timeFromPrev = acc;
        acc = 0.f;
    }
    // 最后一个弯心到终点线的时间（闭环绕回来），加到首弯之外的总账里：
    // 这里不消耗，交给调用方用 lapTime 减各段和自然得到。
    (void)cands;
    return out;
}

}  // namespace apex
