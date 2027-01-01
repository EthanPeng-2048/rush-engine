module;
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

module rush.engine.core;

// 参数场求值（docs/track-v4.md §4.1）：弧长 → 剖面参数 → 横断面。
//
// 这里是 v4 的**唯一**几何生成点。网格构建器、碰撞构建器、剖面查询、地形外延
// 全部读同一份 CrossProfile，所以"网格看着是坡、碰撞是平的"在结构上不可能。
// v3 的 NormProfile/AlignProfiles（两条折线按归一化横向参数插值）整段删除：
// 那条机制默认"两条剖面拓扑一致"，而 pit 入口恰恰要求拓扑不同。

namespace apex {

namespace {

float Smooth(float t) {
    const float x = Clampf(t, 0.f, 1.f);
    return x * x * (3.f - 2.f * x);
}

// ProfileParams 全是 float 的平凡布局：整体当 14 个 float 处理，插值与落盘都
// 不会漏字段。新增字段时这个断言会先炸。
static_assert(sizeof(ProfileParams) == kProfileParamCount * sizeof(float),
              "ProfileParams 必须正好是 kProfileParamCount 个 float（插值/落盘按刀片遍历）");

}  // namespace

const std::vector<BandDef>& DefaultBands() {
    // 顺序即契约（车手右外 → 左外）。默认把两侧缓冲当砂石，作者源用 bands.csv 覆盖。
    static const std::vector<BandDef> kDefault = {
        {BandKind::Runoff, 5},   // gravel
        {BandKind::Runoff, 5},
        {BandKind::Kerb, 2},     // kerb
        {BandKind::Line, 1},     // line
        {BandKind::Asphalt, 0},  // asphalt
        {BandKind::Line, 1},
        {BandKind::Kerb, 2},
        {BandKind::Runoff, 5},
        {BandKind::Runoff, 5},
    };
    return kDefault;
}

int ProfileQuadBand(int quad) {
    // 0..3 = 车手右侧四条带；4/5 = 沥青的左右两格；6..9 = 车手左侧四条带。
    if (quad < 4) return quad;
    if (quad < 6) return 4;
    return quad - 1;
}

CrossProfile EvaluateProfile(const ProfileParams& p, const std::vector<BandDef>& bands) {
    CrossProfile out;
    const std::vector<BandDef>& table = bands.empty() ? DefaultBands() : bands;
    if (static_cast<int>(table.size()) != kBandCount) return out;
    for (int k = 0; k < kBandCount; ++k) out.material[k] = table[static_cast<size_t>(k)].material;

    const float hwR = std::max(p.halfWidthR, 0.f);
    const float hwL = std::max(p.halfWidthL, 0.f);
    const float lineW = std::max(p.lineWidth, 0.f);
    const float kerbW = std::max(p.kerbWidth, 0.f);
    const float rInR = std::max(p.runoffInnerR, 0.f);
    const float rInL = std::max(p.runoffInnerL, 0.f);
    const float rOutR = std::max(p.runoffOuterR, 0.f);
    const float rOutL = std::max(p.runoffOuterL, 0.f);
    const float slope = std::tan(p.bankDeg * kDegToRad);

    // 沥青面：中线 0，向两侧按路拱下沉，再叠加倾角平面。
    auto asphaltDh = [&](float lat) {
        const float hw = lat < 0.f ? hwR : hwL;
        const float t = hw > 1e-6f ? Clampf(std::fabs(lat) / hw, 0.f, 1.f) : 0.f;
        return -p.camber * t - slope * lat;
    };
    // 平台（沥青 + 边线）在两侧边沿的横向斜率，边线与路缘沿它延伸。
    const float gradR = (hwR > 1e-6f ? p.camber / hwR : 0.f) - slope;
    const float gradL = (hwL > 1e-6f ? -p.camber / hwL : 0.f) - slope;

    float& b0 = out.lateral[0];
    float& b1 = out.lateral[1];
    float& b2 = out.lateral[2];
    float& b3 = out.lateral[3];
    float& b4 = out.lateral[4];
    float& b5 = out.lateral[5];
    float& b6 = out.lateral[6];
    float& b7 = out.lateral[7];
    float& b8 = out.lateral[8];
    float& b9 = out.lateral[9];
    float& b10 = out.lateral[10];

    b5 = 0.f;
    b4 = -hwR;
    b6 = hwL;
    b3 = b4 - lineW;
    b7 = b6 + lineW;
    b2 = b3 - kerbW;
    b8 = b7 + kerbW;
    b1 = b2 - rInR;
    b9 = b8 + rInL;
    b0 = b1 - rOutR;
    b10 = b9 + rOutL;

    out.dh[5] = asphaltDh(0.f);
    out.dh[4] = asphaltDh(b4);
    out.dh[6] = asphaltDh(b6);
    out.dh[3] = out.dh[4] + gradR * (b3 - b4);
    out.dh[7] = out.dh[6] + gradL * (b7 - b6);
    // 路缘石是"从边线外沿起一个小台阶"，不跟着平台坡度延伸：真赛道里它是一块
    // 独立的路肩，倾角变了它也跟着变高（v3 的 spawn 数据就是恒 +4 cm），跟着平台
    // 坡度走反而会在带倾角的地方把路缘拽下去几十厘米。
    out.dh[2] = out.dh[3] + p.kerbRise;
    out.dh[8] = out.dh[7] + p.kerbRise;

    // 缓冲带：每条带自己的落差（内段从路缘外沿起，外段接在后面）。
    if (rInR > 1e-6f) {
        out.dh[1] = out.dh[2] - p.runoffDropInR;
    } else {
        out.dh[1] = out.dh[2];
    }
    out.dh[0] = rOutR > 1e-6f ? out.dh[1] - p.runoffDropOutR : out.dh[1];
    if (rInL > 1e-6f) {
        out.dh[9] = out.dh[8] - p.runoffDropInL;
    } else {
        out.dh[9] = out.dh[8];
    }
    out.dh[10] = rOutL > 1e-6f ? out.dh[9] - p.runoffDropOutL : out.dh[9];

    // 边界必须横向非降（等宽 = 该带宽度为 0，合法；倒退 = 参数或代码算错了）。
    out.valid = true;
    for (int k = 0; k + 1 < kBandBoundaryCount; ++k) {
        if (!(out.lateral[k] <= out.lateral[k + 1] + 1e-4f)) out.valid = false;
        if (!std::isfinite(out.lateral[k]) || !std::isfinite(out.dh[k])) out.valid = false;
    }
    if (!std::isfinite(out.lateral[kBandBoundaryCount - 1]) ||
        !std::isfinite(out.dh[kBandBoundaryCount - 1])) {
        out.valid = false;
    }
    return out;
}

ProfileValue SampleCrossProfile(const CrossProfile& profile, float lateral) {
    ProfileValue out;
    if (!profile.valid) return out;
    out.inside = lateral >= profile.lateral[0] &&
                 lateral <= profile.lateral[kBandBoundaryCount - 1];
    out.lateral = Clampf(lateral, profile.lateral[0], profile.lateral[kBandBoundaryCount - 1]);

    int quad = 0;
    while (quad + 2 < kBandBoundaryCount && profile.lateral[quad + 1] < out.lateral) ++quad;
    const float l0 = profile.lateral[quad];
    const float l1 = profile.lateral[quad + 1];
    const float span = l1 - l0;
    const float s = span > 1e-6f ? Clampf((out.lateral - l0) / span, 0.f, 1.f) : 0.f;
    out.dh = Lerp(profile.dh[quad], profile.dh[quad + 1], s);
    out.material = profile.material[ProfileQuadBand(quad)];
    return out;
}

ProfileParams ParamsAtFraction(const Corridor& corridor, float u) {
    const std::vector<ProfileKey>& keys = corridor.profile;
    if (keys.empty()) return ProfileParams{};
    if (keys.size() == 1) return keys.front().params;

    const size_t n = keys.size();
    const float t = corridor.closed ? u - std::floor(u) : Clampf(u, 0.f, 1.f);

    auto blend = [](const ProfileParams& a, const ProfileParams& b, float s) {
        float fa[kProfileParamCount];
        float fb[kProfileParamCount];
        std::memcpy(fa, &a, sizeof(fa));
        std::memcpy(fb, &b, sizeof(fb));
        const float w = Smooth(s);
        float out[kProfileParamCount];
        for (int k = 0; k < kProfileParamCount; ++k) out[k] = Lerp(fa[k], fb[k], w);
        ProfileParams result;
        std::memcpy(&result, out, sizeof(result));
        return result;
    };

    const auto segment = [&](size_t lo, const ProfileKey& hi, float hiU, float tq) {
        const float span = hiU - keys[lo].u;
        const float s = span > 1e-9f ? (tq - keys[lo].u) / span : 0.f;
        return blend(keys[lo].params, hi.params, s);
    };

    if (t < keys.front().u) {
        if (!corridor.closed) return keys.front().params;
        // 首帧之前的尾段：last → front + 1（循环闭合，收尾处没有台阶）。
        return segment(n - 1, keys.front(), keys.front().u + 1.f, t + 1.f);
    }

    size_t lo = 0;
    while (lo + 1 < n && keys[lo + 1].u <= t) ++lo;
    if (lo + 1 >= n) {
        if (!corridor.closed) return keys[lo].params;
        return segment(lo, keys.front(), keys.front().u + 1.f, t);
    }
    return segment(lo, keys[lo + 1], keys[lo + 1].u, t);
}

}  // namespace apex
