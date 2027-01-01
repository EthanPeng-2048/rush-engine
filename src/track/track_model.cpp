module;
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

module rush.engine.track;

// 采样、剖面求值与地形：v4 的唯一几何来源（docs/track-v4.md §4）。
// 网格构建器与碰撞构建器都只从 BandsAt 取几何。

namespace apex {

namespace {

const Vec3 kUp{0.f, 1.f, 0.f};

// 样品平面上的点：中线 + 横向偏移 + 相对中线的高差。网格、碰撞、细分三处都
// 用这一个式子，横向偏移的符号搞反会让整条赛道镜像。
Vec3 OnSample(const TrackSample& s, float lateral, float dh) {
    return s.position + s.right * lateral + kUp * dh;
}

// CorridorIdAt 的两层判定容差：高度差在这个量级以内算"同一层"，改比横向偏移。
constexpr float kCorridorLayerTie = 0.5f;

// 地形薄壳：路面剖面底下压多厚。写在这里而不是构建器里，门禁读同一份。
//
// 这个值不是"好看"调出来的，是网格直边的弦高预算：地形是 kTerrainMeshStep 的
// 格子，顶点都压在路面之下，但格子的直边会切进凹下去的路面（路拱、倾角、缓冲带
// 的落差）。弦高 ≈ κ·h²/8，实测最坏 κ ≈ 0.004 /m：25 m 格子要 0.32 m 才够
// （真机上就是"弯道外侧草地浮在路肩上"，实测冒头 0.22 m），10 m 格子只要 0.05 m。
// 取 0.20 m 留 4 倍余量；代价是路肩外沿的草地比路面低 20 cm —— 路肩外本来就有
// 这个落差，不是凹陷。
constexpr float kTerrainShell = 0.20f;


// Cubic Hermite with chord-length-bounded tangents (the road-spline standard):
// the tangent at each knot is the neighbor-chord DIRECTION scaled to the
// segment length, so wildly different segment lengths (long straights next to
// short corners — real circuits always have both) cannot whip a hook into the
// curve the way finite-difference Catmull-Rom tangents do.
Vec3 HermiteCR(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3, float u) {
    const float chord = std::max(Length(p2 - p1), 1e-4f);
    const Vec3 d0 = p2 - p0;
    const Vec3 d1 = p3 - p1;
    const Vec3 m1 = (LengthSq(d0) > 1e-8f) ? Normalize(d0) * chord : Vec3{};
    const Vec3 m2 = (LengthSq(d1) > 1e-8f) ? Normalize(d1) * chord : Vec3{};
    const float u2 = u * u;
    const float u3 = u2 * u;
    return p1 * (2.f * u3 - 3.f * u2 + 1.f) + m1 * (u3 - 2.f * u2 + u) +
           p2 * (-2.f * u3 + 3.f * u2) + m2 * (u3 - u2);
}

size_t WrapIndex(long long i, size_t n) {
    const long long m = static_cast<long long>(n);
    long long r = i % m;
    if (r < 0) r += m;
    return static_cast<size_t>(r);
}

// 要素区间（归一化弧长）→ 段区间（段 k = 样品 k → k+1，闭环末段回到样品 0）。
//
// 按**段中点**归属，不按样品归属：按样品判会让相邻两行各丢最后一段——每行一个
// ~2 m 的缺口，弯道上一整条护栏就成了"一段一段断开"的方块（P0.1 的真机症状）。
// 墙和标线（V4-P2）共用这一份规则，两者的区间语义才是同一个。
bool SegmentRangeFor(const TrackCorridor& c, float u0, float u1, size_t& first, size_t& last) {
    const size_t n = c.samples.size();
    if (n < 3 || !(c.length > 0.f)) return false;
    const size_t segCount = c.closed ? n : n - 1;
    auto midU = [&](size_t k) {
        const size_t j = (k + 1 < n) ? k + 1 : 0;
        const float ua = c.samples[k].distance / c.length;
        const float ub = (j == 0) ? 1.f : c.samples[j].distance / c.length;
        return 0.5f * (ua + ub);
    };
    int f = -1, l = -1;
    for (size_t k = 0; k < segCount; ++k) {
        const float uMid = midU(k);
        if (uMid + 1e-6f >= u0 && uMid - 1e-6f <= u1) {
            if (f < 0) f = static_cast<int>(k);
            l = static_cast<int>(k);
        }
    }
    if (f < 0) {
        // 区间短于一个采样段：找中点最近的那一段，别让这个要素在几何里消失。
        float bestErr = 1e30f;
        const float target = 0.5f * (u0 + u1);
        for (size_t k = 0; k < segCount; ++k) {
            const float err = std::fabs(midU(k) - target);
            if (err < bestErr) {
                bestErr = err;
                f = l = static_cast<int>(k);
            }
        }
        if (f < 0) return false;
    }
    first = static_cast<size_t>(f);
    last = static_cast<size_t>(l);
    return true;
}

}  // namespace

std::vector<float> KnotFractions(const Corridor& corridor) {
    const int knotCount = static_cast<int>(corridor.points.size());
    std::vector<float> out(static_cast<size_t>(std::max(knotCount, 0)), 0.f);
    if (knotCount < 3) return out;
    const int segments = corridor.closed ? knotCount : knotCount - 1;
    constexpr int kPerSegment = 24;
    auto knot = [&](int k) -> const Vec3& {
        if (corridor.closed) return corridor.points[WrapIndex(k, knotCount)].position;
        return corridor.points[static_cast<size_t>(std::clamp(k, 0, knotCount - 1))].position;
    };
    std::vector<float> perKnot(static_cast<size_t>(knotCount), 0.f);
    float acc = 0.f;
    for (int s = 0; s < segments; ++s) {
        Vec3 prev = knot(s);
        for (int k = 1; k <= kPerSegment; ++k) {
            const float t = static_cast<float>(k) / kPerSegment;
            const Vec3 cur = HermiteCR(knot(s - 1), knot(s), knot(s + 1), knot(s + 2), t);
            acc += Length(cur - prev);
            prev = cur;
        }
        if (s + 1 < knotCount) perKnot[static_cast<size_t>(s + 1)] = acc;
    }
    if (acc < 1e-3f) return out;
    for (int k = 0; k < knotCount; ++k) {
        out[static_cast<size_t>(k)] = perKnot[static_cast<size_t>(k)] / acc;
    }
    return out;
}

const TrackCorridor& Track::Main() const {
    static const TrackCorridor kEmpty;
    return corridors_.empty() ? kEmpty : corridors_.front();
}

const TrackCorridor& Track::CorridorAt(int id) const {
    // 越界返回空走廊而不是崩溃：查询面是 L3 的日常路径，坏 id 不该是致命错误。
    static const TrackCorridor kEmpty;
    if (id < 0 || static_cast<size_t>(id) >= corridors_.size()) return kEmpty;
    return corridors_[static_cast<size_t>(id)];
}

void Track::Resample(const MapData& map, float spacing) {
    corridors_.clear();
    pitMainProgress_.clear();
    pitProgressCorridor_ = -1;
    terrainRefs_.clear();
    wallStrips_.clear();
    markingStrips_.clear();
    gridX_ = map.gridX;
    gridZ_ = map.gridZ;
    gridY_ = map.gridY;
    bands_ = BandTable(map);
    materials_ = MaterialTable(map);
    spacing_ = spacing;
    totalLength_ = 0.f;
    if (map.corridors.empty()) return;

    for (const Corridor& src : map.corridors) {
        const int knotCount = static_cast<int>(src.points.size());
        if (knotCount < 3) continue;

        // ---- 1. 沿作者折点做稠密样条 ----
        std::vector<Vec3> dense;
        const int segments = src.closed ? knotCount : knotCount - 1;
        constexpr int kPerSegment = 24;
        auto knot = [&](int k) -> const Vec3& {
            if (src.closed) return src.points[WrapIndex(k, knotCount)].position;
            return src.points[static_cast<size_t>(std::clamp(k, 0, knotCount - 1))].position;
        };
        dense.reserve(static_cast<size_t>(segments) * kPerSegment + 1);
        for (int s = 0; s < segments; ++s) {
            for (int k = 0; k < kPerSegment; ++k) {
                const float u = static_cast<float>(k) / kPerSegment;
                dense.push_back(HermiteCR(knot(s - 1), knot(s), knot(s + 1), knot(s + 2), u));
            }
        }
        dense.push_back(knot(segments));

        std::vector<float> cum(dense.size(), 0.f);
        for (size_t k = 1; k < dense.size(); ++k) {
            cum[k] = cum[k - 1] + Length(dense[k] - dense[k - 1]);
        }
        const float total = cum.back();
        if (total < 1.f) continue;

        // ---- 2. 按曲率自适应间距重采样 ----
        // 固定间距在弯道上会把边线画成折线：R=45 m 用 4 m 间距，弦高 4.5 cm、每
        // 4 m 拐 5°，真机上两侧路肩就是肉眼可见的锯齿。间距按"弦高 ≤ kSagitta"
        // 定（step = 2*sqrt(2*R*sagitta)），直道仍然用 spacing 上限。
        constexpr float kSagitta = 0.01f;   // m
        constexpr float kMinStep = 1.5f;    // m，别让急弯把样品数炸掉
        // 剖面场预算允许的最小步长。它只是防坏数据的兜底，**不是**预算的一部分：
        // 取 0.1 m 时上赛最紧的一段（维修区入口楔形）由预算自己定步长。
        constexpr float kMinSampleStep = 0.1f;
        std::vector<float> denseCurv(dense.size(), 0.f);
        for (size_t k = 1; k + 1 < dense.size(); ++k) {
            const Vec3 f0 = dense[k] - dense[k - 1];
            const Vec3 f1 = dense[k + 1] - dense[k];
            const float l0 = Length(f0);
            const float l1 = Length(f1);
            if (l0 < 1e-5f || l1 < 1e-5f) continue;
            const float angle = std::acos(Clampf(Dot(f0, f1) / (l0 * l1), -1.f, 1.f));
            denseCurv[k] = angle / (0.5f * (l0 + l1));
        }

        // ---- 2b. 剖面场自己的弦高预算 ----
        // 中线曲率只管得到"路往哪拐"，管不到"路的各条带沿 u 怎么变高、怎么变宽"。
        // 剖面参数在相邻关键帧之间是 smoothstep（二阶导最大 6ΔP/U²），间距 h 的
        // 线性插值误差 ≈ h²·f''/8：测试赛道有一段路拱渐变实测被 4 m 间距抹平了
        // **3 cm**（网格、碰撞、门禁全都跟着那 3 cm 走，门禁里看不出来）。
        //   h²·f''/8 ≤ kChordError  ⇒  h ≤ U·sqrt(4·kChordError/(3·ΔP))
        // ΔP 取整条剖面上**高差或横向边界**变化最大的那一个：v4 的维修区是个楔形
        // （平台从 1.3 m 长到 12.4 m），只盯 dh 会让横向变化被按"1 m 量级"采样，
        // 解析曲面与细分面实测差到 2.7 cm，而每个格子都以为自己没超预算。
        std::vector<float> profileStep(src.profile.size(), 1e9f);
        auto budgetBetween = [&](const CrossProfile& pa, const CrossProfile& pb, float du) {
            if (!pa.valid || !pb.valid || du < 1e-3f) return 1e9f;
            float dH = 0.f;
            for (int k = 0; k < kBandBoundaryCount; ++k) {
                dH = std::max(dH, std::fabs(pb.dh[k] - pa.dh[k]));
                dH = std::max(dH, std::fabs(pb.lateral[k] - pa.lateral[k]));
            }
            if (dH < 1e-4f) return 1e9f;
            return du * std::sqrt(2.f * kChordError / (3.f * dH));
        };
        for (size_t q = 0; q + 1 < src.profile.size(); ++q) {
            const float du = std::max(src.profile[q + 1].u - src.profile[q].u, 0.f) * total;
            profileStep[q] = budgetBetween(EvaluateProfile(src.profile[q].params, bands_),
                                          EvaluateProfile(src.profile[q + 1].params, bands_), du);
        }
        // 闭环的收尾段（最后一个关键帧 → 第一个关键帧）是**自己一段**：它的预算
        // 要用这两帧的参数差单独算。这里原来返回 profileStep.back()——那是循环
        // 没填的最后一个槽位（恒 1e9），于是收尾段只按路形采样：实测 T4 出口的
        // 倾角 2°→0° 被 2.4 m 步长截断，沥青带解析曲面差 14 mm。收尾段与首帧
        // 之前的那一小段（u < keys.front().u）是同一条缝，共用这个预算。
        float closureStep = 1e9f;
        if (src.closed && src.profile.size() >= 2) {
            const float du = std::max(1.f - src.profile.back().u, 0.f) * total;
            closureStep = budgetBetween(EvaluateProfile(src.profile.back().params, bands_),
                                        EvaluateProfile(src.profile.front().params, bands_), du);
        }
        auto profileSpacing = [&](float d) {
            const float u = total > 0.f ? d / total : 0.f;
            for (size_t q = 0; q + 1 < src.profile.size(); ++q) {
                if (u >= src.profile[q].u && u <= src.profile[q + 1].u) {
                    return profileStep[q];
                }
            }
            if (src.closed && (!src.profile.empty() && u > src.profile.back().u)) {
                return closureStep;
            }
            return closureStep;   // 首帧之前（u < keys.front().u）：同一条收尾缝
        };

        TrackCorridor c;
        c.name = src.name;
        c.closed = src.closed;
        c.terrainBlend = src.terrainBlend;
        c.length = total;
        c.lapLine = total > 0.f ? std::fmod(src.lapLine, total) : 0.f;   // 作者可能写超一圈
        if (c.lapLine < 0.f) c.lapLine += total;
        std::vector<TrackSample> outSamples;
        const size_t kMaxSamples = 200000;   // 保险：坏数据别把内存吃光
        float target = 0.f;
        size_t idx = 1;
        while (target < total - 1e-3f && outSamples.size() < kMaxSamples) {
            while (idx + 1 < cum.size() && cum[idx] < target) ++idx;
            const float segLen = cum[idx] - cum[idx - 1];
            const float u = segLen > 1e-6f ? (target - cum[idx - 1]) / segLen : 0.f;
            TrackSample s;
            s.position = dense[idx - 1] + (dense[idx] - dense[idx - 1]) * u;
            s.distance = target;
            outSamples.push_back(s);
            const float curv = std::max(denseCurv[idx], denseCurv[idx - 1]);
            const float radius = curv > 1e-6f ? 1.f / curv : 1e6f;
            float step = 2.f * std::sqrt(2.f * radius * kSagitta);
            step = std::clamp(step, kMinStep, spacing);
            // 曲率也必须看这一步的**终点**：按起点算间距时，起点在缓弯、终点已经
            // 进了紧弯（或坡顶），一个步长就把那段曲率吃掉了——弦高预算名义上
            // 1 cm，实际接缝处折到 4.6°。真机反馈的"倾斜弯道有棱角"正是这一类：
            // 路面是 unlit 顶点色，能看见的棱角只有几何折角，而折角就是接缝处的
            // 法线夹角。取两端里更紧的那个（曲率分段给出，迭代两次就收敛）。
            for (int guard = 0; guard < 2; ++guard) {
                size_t ahead = idx;
                while (ahead + 1 < cum.size() && cum[ahead] < target + step) ++ahead;
                const float curvAhead = std::max(denseCurv[ahead], denseCurv[ahead - 1]);
                if (!(curvAhead > curv)) break;
                step = std::min(step, std::max(2.f * std::sqrt(2.f * kSagitta / curvAhead),
                                               kMinStep));
            }
            // 剖面场比路形变得快的地方（倾角/路拱/路缘/缓冲落差的渐变段）按它自己
            // 的上限来；预算给 kChordError 的一半，另一半留给细分的扭转误差，
            // 两者相加才是门禁核对的"真曲面 vs 碰撞面"。
            // 下限从 0.5 m 收到 kMinSampleStep：0.5 m 那条地板原本自称"只防坏数据"，
            // 实测它才是**压住预算的那一个** —— 上赛 d≈529 m 的维修区入口楔形上
            // 剖面预算要求小于 0.5 m 的步长，地板把步长抬回 0.5 m，于是碰撞面离
            // 解析剖面 12.9 mm（门禁预算 5 mm，`ride: chord budget` 红）。
            step = std::min(step, std::max(profileSpacing(target), kMinSampleStep));
            // 这一步还可能**跨过关键帧边界**落进更陡的区间，而预算是在起点查的：
            // 作者源里成对的"平台关键帧"（2°→2°、4°→4°）让这一段 ΔP=0、预算无穷，
            // 于是 3 m 的大步长直接跨进 2°→4° 的起点，那一段的曲率被一个步长截断。
            // 实测：T1 的 2°→4° 起点解析曲面差 8.6 mm（预算 5 mm），细分片数被迫
            // 翻倍也压不下去——因为错在采样，不在细分。所以取两端预算的最小值。
            const float nextBudget = profileSpacing(target + step);
            if (nextBudget < step) step = std::max(nextBudget, kMinSampleStep);
            target += step;
        }
        if (outSamples.size() < 3) continue;

        // 开放走廊的末样品必须**正好**落在 total 上。上面的循环按步长推进，最后一步
        // 剩下的余量不会补：实测 pit 出口的 length 是 700.5 m，末样品在 699.46 m，
        // 那 1.04 m 的格子（cells_ 只铺到末样品）根本不存在，而 ProfileAt /
        // PositionAt 在 (699.46, 700.5] 上照常给答案——解析面有、碰撞面没有，
        // 车从 pit 出口开出去直接掉到 2.5 m 下的安全平面（docs/track-v4.md
        // 的 A-13；d≈700 m、横向 ±0.4 m 那条缝就是这么来的）。
        //
        // 闭环走廊不走这里：它的收尾段由"末样品 → 首样品"那一段负责（Tessellate
        // 里 d1 = c.length），补一个末样品反而会让收尾段退化成一个点。
        if (!c.closed && outSamples.back().distance < total - 1e-3f) {
            TrackSample tail = outSamples.back();
            tail.position = dense.back();
            tail.distance = total;
            outSamples.push_back(tail);
        }

        // ---- 3. 剖面参数：u → 关键帧插值 ----
        // 样品的 u 由弧长给出，剖面是 u 的连续函数；这就是"参数场"的全部含义，
        // 也是收尾段（末样品 → 首样品）不再有台阶的原因。
        for (TrackSample& s : outSamples) {
            s.params = ParamsAtFraction(src, total > 0.f ? s.distance / total : 0.f);
        }
        c.samples = std::move(outSamples);
        c.spacing = total / static_cast<float>(c.samples.size());   // 平均间距，只给窗口估算用

        // ---- 4. 切线 / 右向：用前后样品连线，避免段边界处的折角 ----
        const size_t n = c.samples.size();
        for (size_t k = 0; k < n; ++k) {
            const size_t prev = c.closed ? (k + n - 1) % n : (k > 0 ? k - 1 : 0);
            const size_t next = c.closed ? (k + 1) % n : std::min(k + 1, n - 1);
            Vec3 forward = Normalize(c.samples[next].position - c.samples[prev].position);
            if (LengthSq(forward) < 1e-8f) forward = Vec3{0.f, 0.f, 1.f};
            c.samples[k].forward = forward;
            c.samples[k].right = Normalize(Cross(kUp, forward));
        }

        // ---- 5. 水平曲率（1/半径），三点平滑；俯仰不算曲率 ----
        if (n > 2) {
            std::vector<float> raw(n, 0.f);
            for (size_t k = 0; k < n; ++k) {
                const size_t prev = c.closed ? (k + n - 1) % n : (k > 0 ? k - 1 : 0);
                Vec3 f0 = c.samples[prev].forward;
                Vec3 f1 = c.samples[k].forward;
                f0.y = 0.f;
                f1.y = 0.f;
                if (LengthSq(f0) > 1e-8f && LengthSq(f1) > 1e-8f) {
                    const size_t next = c.closed ? (k + 1) % n : std::min(k + 1, n - 1);
                    const float local = std::max(c.samples[next].distance - c.samples[k].distance,
                                                 1e-3f);
                    raw[k] = std::acos(Clampf(Dot(Normalize(f0), Normalize(f1)), -1.f, 1.f)) / local;
                }
            }
            for (size_t k = 0; k < n; ++k) {
                float acc = 0.f;
                for (int d = -1; d <= 1; ++d) {
                    const long long j = static_cast<long long>(k) + d;
                    const size_t jj = c.closed ? WrapIndex(j, n)
                                               : static_cast<size_t>(std::clamp<long long>(j, 0, static_cast<long long>(n) - 1));
                    acc += raw[jj];
                }
                c.samples[k].curvature = acc / 3.f;
            }
        }

        // Keep discrete material changes on segment boundaries. The same
        // sample feeds the road mesh, collision triangles and terrain apron.
        for (auto& s : c.samples) {
            s.outerMaterial[0] = bands_.front().material;
            s.outerMaterial[1] = bands_.back().material;
            for (const Zone& z : src.zones) {
                if (z.kind != ZoneKind::RunoffLeft && z.kind != ZoneKind::RunoffRight) continue;
                if (s.distance >= z.startFrac * total && s.distance < z.endFrac * total &&
                    z.material >= 0 && static_cast<size_t>(z.material) < materials_.size())
                    s.outerMaterial[z.kind == ZoneKind::RunoffLeft ? 1 : 0] = z.material;
            }
        }
        // ---- 6. 语义区：比例 → 弧长 ----
        for (const Zone& z : src.zones) {
            if (z.endFrac <= z.startFrac) continue;
            c.zones.push_back({z.kind, z.startFrac * total, z.endFrac * total});
        }

        // ---- 7. 地形混合参考点（只收参与混合的走廊） ----
        if (c.terrainBlend) {
            const int corridorId = static_cast<int>(corridors_.size());
            const size_t refBase = terrainRefs_.size();
            for (size_t si = 0; si < c.samples.size(); ++si) {
                const TrackSample& s = c.samples[si];
                // 这个样品能代表的纵向半径：相邻段里较长的那条 × 0.75。取"平均
                // 间距 × 2"会把 8 m 外另一个样品也算进来，而它的平台在几何上
                // 根本不在这儿——剖面的落差沿 u 变化时，那会让地面被压下去。
                float segLen = 0.f;
                if (si > 0) segLen = std::max(segLen, s.distance - c.samples[si - 1].distance);
                if (si + 1 < c.samples.size()) {
                    segLen = std::max(segLen, c.samples[si + 1].distance - s.distance);
                }
                const float cover = std::max(0.75f * segLen, 1.f);
                const CrossProfile cp = EvaluateProfile(s.params, bands_);
                float reach = 0.f;
                float lowDh = 0.f;
                for (int k = 0; k < kBandBoundaryCount; ++k) {
                    reach = std::max(reach, std::fabs(cp.lateral[k]));
                    lowDh = std::min(lowDh, cp.dh[k]);
                }
                TerrainRef ref;
                ref.position = s.position;
                ref.right = s.right;
                ref.forward = s.forward;
                ref.cover = cover;
                ref.reach = reach;
                ref.blend = s.params.blend;
                ref.lowDh = lowDh;
                ref.corridor = corridorId;
                // 两侧外沿的位置/高度/坡度：地形是这一层的解析外延（V4-P2）。
                // 坡度取最外那条带自己的坡度；最外的带宽度为 0 时退到里面那条
                // （带宽写成 0 的图很常见：pit 区间不需要外侧缓冲）。
                const int last = kBandBoundaryCount - 1;
                for (int side = 0; side < 2; ++side) {
                    const int edge = side == 0 ? 0 : last;
                    const int inward = side == 0 ? 1 : last - 1;
                    ref.outerMaterial[side] = s.outerMaterial[side];
                    ref.edgeLat[side] = cp.lateral[edge];
                    ref.edgeDh[side] = cp.dh[edge];
                    const float span = std::fabs(cp.lateral[inward] - cp.lateral[edge]);
                    float slope = 0.f;
                    if (span > 1e-3f) {
                        slope = (cp.dh[inward] - cp.dh[edge]) / span;
                    }
                    ref.slope[side] = Clampf(slope, -1.f, 1.f);
                }
                terrainRefs_.push_back(ref);
            }
            // 沿边的邻居：同一条走廊的相邻样品，闭环时首尾相接。平台外沿是这些
            // 样品外沿点连成的折线，TerrainSampleAt 按弧长在两者之间插值。
            const size_t sampleCount = c.samples.size();
            for (size_t si = 0; si < sampleCount; ++si) {
                TerrainRef& r = terrainRefs_[refBase + si];
                const bool hasPrev = si > 0 || c.closed;
                const bool hasNext = si + 1 < sampleCount || c.closed;
                if (hasPrev) {
                    const size_t pi = (si > 0) ? si - 1 : sampleCount - 1;
                    r.prev = static_cast<int>(refBase + pi);
                    r.prevLen = (si > 0)
                                    ? c.samples[si].distance - c.samples[pi].distance
                                    : c.samples[si].distance + (c.length - c.samples[pi].distance);
                }
                if (hasNext) {
                    const size_t ni = (si + 1 < sampleCount) ? si + 1 : 0;
                    r.next = static_cast<int>(refBase + ni);
                    r.nextLen = (si + 1 < sampleCount)
                                    ? c.samples[ni].distance - c.samples[si].distance
                                    : (c.length - c.samples[si].distance) + c.samples[ni].distance;
                }
            }
        }

        corridors_.push_back(std::move(c));
    }
    totalLength_ = Main().length;
    // 计时线：地图给的是米（Corridor::lapLine），Resample 已经按 length 取模收下。
    lapLine_ = Main().lapLine;
    BuildPitProgress();
    BuildTerrainIndex();
    ExpandWalls(map);
    ExpandMarkings(map);
    Tessellate();
}

// 横向细分：带表切出的 10 格，按"出平面扭转 ≤ kChordError"再切成若干片。
//
// 这一份格子是网格与碰撞的**共同**来源。切成 N 片以后每片的扭转正好是原来的
// 1/N（四个角对切片序号是仿射的），所以 N = ceil(扭转 / kChordError) 就是
// "误差上界 ≤ kChordError"，不需要迭代、不需要试。
//
// 扭转取的是 a + d - b - c 在面法线上的投影，不是 dh 之差：水平弯道上的四个角
// 是共面的（都在同一个水平面里），3D 扭转向量很大但在平面内——按 dh 或者按 3D
// 长度判都会在弯里过切几十上百片。反过来，纵向有坡度的弯道上四个角确实不共面
// （投影到法线上不为零），那才是该切的地方。
void Track::Tessellate() {
    cells_.clear();
    if (corridors_.empty()) return;
    // 一片带最多切几片。实测最大扭转（上海 8° 倾角渐变、14.5 m 宽沥青带）约 26
    // 片；这个上限只防坏数据，不参与预算。
    constexpr int kMaxCellSlices = 128;

    for (int ci = 0; ci < static_cast<int>(corridors_.size()); ++ci) {
        const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
        const size_t n = c.samples.size();
        if (n < 2) continue;
        const size_t segCount = c.closed ? n : n - 1;
        for (size_t i = 0; i < segCount; ++i) {
            const size_t j = (i + 1 < n) ? i + 1 : 0;
            const TrackSample& s0 = c.samples[i];
            const TrackSample& s1 = c.samples[j];
            const CrossProfile prev = BandsAt(ci, s0.distance);
            // 收尾段（末样品 → 首样品）的终点弧长是走廊总长，不是 0。
            const float d1 = (j == 0) ? c.length : s1.distance;
            const CrossProfile cur = BandsAt(ci, d1);
            if (!prev.valid || !cur.valid) continue;
            const float latLo = prev.lateral[0];
            const float latSpan =
                std::max(prev.lateral[kBandBoundaryCount - 1] - latLo, 1e-3f);

            for (int k = 0; k < kBandQuadCount; ++k) {
                const int mi = prev.material[ProfileQuadBand(k)];
                if (mi < 0 || static_cast<size_t>(mi) >= materials_.size()) continue;
                const Vec3 a = OnSample(s0, prev.lateral[k], prev.dh[k]);
                const Vec3 b = OnSample(s0, prev.lateral[k + 1], prev.dh[k + 1]);
                const Vec3 cc = OnSample(s1, cur.lateral[k], cur.dh[k]);
                const Vec3 dd = OnSample(s1, cur.lateral[k + 1], cur.dh[k + 1]);
                const Vec3 lateralVec = b - a;
                if (LengthSq(lateralVec) < 1e-8f) continue;
                // 带被剖面渐变压成一条线时（维修区入口的楔形、行车道边界收窄到零），
                // 这一段的四个角几乎共线，三角形没有面积、法线是噪声——实测
                // test_circuit 有 1 mm 宽的带，其碰撞三角形法线偏离解析面 9.7°。
                // 1 cm 以下的带不是路面，不生成格子：相邻的带各自覆盖自己的区间，
                // 所以这里不留洞（留洞的是"路段中间丢一整段"，不是这种收尖）。
                // 只在**两端**都窄时丢：一端宽一端窄的楔形是合法四边形。
                constexpr float kMinCellWidth = 0.01f;   // m
                if (std::max(Length(lateralVec), Length(dd - cc)) < kMinCellWidth) continue;
                Vec3 normal = Normalize(Cross(lateralVec, cc - a));
                if (normal.y < 0.f) normal = -normal;
                if (LengthSq(normal) < 1e-8f) normal = kUp;

                const float twist = std::fabs(Dot(a + dd - b - cc, normal));
                const float uA = (prev.lateral[k] - latLo) / latSpan;
                const float uB = (prev.lateral[k + 1] - latLo) / latSpan;
                const Vec3 farVec = dd - cc;
                // 一片的几何：四个角、它自己的平面法线、第四角到该平面的距离。
                // 法线与扭转都按**这一片自己**的角算：用整条带的法线会把横向倾斜
                // 算进扭转里——切片离带中线越远，"到带的平面"的距离就越大，量出来
                // 的是倾斜而不是四角的不共面（门禁会为此白报一堆 3 cm 的假偏离）。
                struct SliceGeom {
                    Vec3 corner[4];
                    Vec3 normal;
                    float twist = 0.f;
                };
                auto sliceGeometry = [&](int s, int total, SliceGeom& out) {
                    const float w0 = static_cast<float>(s) / static_cast<float>(total);
                    const float w1 = static_cast<float>(s + 1) / static_cast<float>(total);
                    out.corner[0] = a + lateralVec * w0;
                    out.corner[1] = a + lateralVec * w1;
                    out.corner[2] = cc + farVec * w0;
                    out.corner[3] = cc + farVec * w1;
                    Vec3 nrm = Normalize(Cross(out.corner[1] - out.corner[0],
                                               out.corner[2] - out.corner[0]));
                    if (nrm.y < 0.f) nrm = -nrm;
                    if (LengthSq(nrm) < 1e-8f) nrm = normal;
                    out.normal = nrm;
                    out.twist = std::fabs(Dot(out.corner[0] + out.corner[3] - out.corner[1] -
                                                  out.corner[2],
                                              nrm));
                };
                // 片数取**阶梯**上的一档，不是连续值：ceil(扭转/chordError) 会随
                // 扭转连续变化，在上海那种 18↔19 来回跳，而片数一变这条带的全部
                // 车道都得收尾——沿 u 的合并就白做了（实测一半的块死于"断开"）。
                // 阶梯只要求不小于需要的片数，代价是有些位置多切一刀。
                static constexpr int kSliceLadder[] = {1,  2,  3,  4,  6,  8,  12, 16,
                                                       24, 32, 48, 64, 96, 128};
                auto ladderAtLeast = [](int want) {
                    for (const int step : kSliceLadder) {
                        if (step >= want) return step;
                    }
                    return kSliceLadder[13];
                };
                int slices = ladderAtLeast(std::clamp(
                    static_cast<int>(std::ceil(twist / kChordError)), 1, kMaxCellSlices));
                for (int guard = 0; guard < 8 && slices < kMaxCellSlices; ++guard) {
                    float worst = 0.f;
                    for (int s = 0; s < slices; ++s) {
                        SliceGeom g;
                        sliceGeometry(s, slices, g);
                        worst = std::max(worst, g.twist);
                    }
                    if (worst <= kChordError + 1e-6f) break;
                    const int want = ladderAtLeast(static_cast<int>(std::ceil(
                        static_cast<float>(slices) * worst / kChordError)));
                    slices = std::clamp(std::max(want, slices + 1), slices + 1, kMaxCellSlices);
                }
                for (int s = 0; s < slices; ++s) {
                    SliceGeom g;
                    sliceGeometry(s, slices, g);
                    TrackCell cell;
                    cell.corridor = ci;
                    cell.band = k;
                    cell.slice = s;
                    cell.sliceCount = slices;
                    cell.segment = i;
                    cell.d0 = s0.distance;
                    cell.d1 = d1;
                    for (int q = 0; q < 4; ++q) cell.corner[q] = g.corner[q];
                    cell.normal = g.normal;
                    cell.twist = g.twist;
                    cell.u0 = Lerp(uA, uB, static_cast<float>(s) / static_cast<float>(slices));
                    cell.u1 = Lerp(uA, uB,
                                   static_cast<float>(s + 1) / static_cast<float>(slices));
                    cell.material = mi;
                    cells_.push_back(cell);
                }
            }
        }
    }
}

// 曲面上任意一点的法线：**只读 (走廊, 弧长, 横向偏移, 朝内方向)**，与"这是哪一格"
// 无关。这一条是折痕消失的全部原因——相邻格在共享角点上给出的是同一个向量，不是
// 两个几乎相等的向量（olds：一格一个平面法线铺满四角，docs/never-again.md AP-08）。
//
// 两个方向的差法不一样，因为两处几何不一样：
//   - 沿 u **中心差分**：同一个弧长处该用什么切线，跟格子怎么切无关；中心差分让
//     法线在段边界的折点两侧连续（单侧差分会随所在格跳）。
//   - 沿横向 **朝格内单侧差分**：带边界上剖面本来就允许有折角（路缘石是一个台阶），
//     取两侧平均等于把作者写下的折角抹平。
Vec3 Track::CellCornerNormal(const TrackCell& cell, int corner) const {
    constexpr float kDu = 0.6f;    // 沿 u 的中心差分半跨，米
    constexpr float kDl = 0.05f;   // 沿横向的单侧差分步长，米
    // corner 顺序同 TrackCell::corner：0=a 左首、1=b 右首、2=c 左末、3=d 右末。
    const bool atEnd = (corner == 2 || corner == 3);
    const bool highSide = (corner == 1 || corner == 3);
    const float d = atEnd ? cell.d1 : cell.d0;
    const CrossProfile cp = BandsAt(cell.corridor, d);
    if (!cp.valid) return cell.normal;
    // 横向位置直接由带边界 + 该格在带内切第几片算出来。**不要**回头去投影角点的
    // 世界坐标：带边界上两个边界可能重合（宽度为 0 的带是合法的），毫米级的投影
    // 噪声会把角点分到隔壁那条带，法线就跟着跳。
    const int band = std::clamp(cell.band, 0, kBandBoundaryCount - 2);
    const float slices = static_cast<float>(std::max(cell.sliceCount, 1));
    const float s = static_cast<float>(highSide ? cell.slice + 1 : cell.slice) / slices;
    const float lateral = Lerp(cp.lateral[band], cp.lateral[band + 1], s);
    const float inward = highSide ? -1.f : 1.f;

    // (弧长, 横向) → 世界点。横向超出剖面时按剖面的钳制值继续（法线在剖面外沿
    // 依然有定义）；剖面不存在才认输。
    auto point = [&](float dd, float lat, Vec3& out) {
        const ProfileHit h = ProfileAt(cell.corridor, dd, lat);
        const Vec3 c = PositionAt(cell.corridor, dd);
        const Vec3 r = Normalize(Cross(kUp, ForwardAt(cell.corridor, dd)));
        out = Vec3{c.x + r.x * h.lateral, h.height, c.z + r.z * h.lateral};
        return LengthSq(r) > 0.5f;
    };
    Vec3 p{}, uBefore{}, uAfter{}, side{};
    if (!point(d, lateral, p) || !point(d - kDu, lateral, uBefore) ||
        !point(d + kDu, lateral, uAfter) || !point(d, lateral + inward * kDl, side)) {
        return kUp;
    }
    Vec3 n = Cross(side - p, uAfter - uBefore);
    if (LengthSq(n) < 1e-14f) return kUp;
    n = Normalize(n);
    return n.y < 0.f ? -n : n;
}

void Track::ExpandWalls(const MapData& map) {
    wallStrips_.clear();
    for (const WallSegment& w : map.walls) {
        if (w.corridor < 0 || static_cast<size_t>(w.corridor) >= corridors_.size()) continue;
        const TrackCorridor& c = corridors_[static_cast<size_t>(w.corridor)];
        size_t firstSeg = 0, lastSeg = 0;
        if (!SegmentRangeFor(c, w.u0, w.u1, firstSeg, lastSeg)) continue;
        for (int side = 0; side < 2; ++side) {
            const bool left = side == 1;
            if (w.side == WallSide::Left && !left) continue;
            if (w.side == WallSide::Right && left) continue;
            WallStrip strip;
            strip.corridor = w.corridor;
            strip.left = left;
            strip.material = w.material;
            strip.height = w.height;
            strip.thickness = w.thickness;
            strip.offset = w.offset;
            strip.offsetEnd = w.offsetEnd;
            strip.u0 = w.u0;
            strip.u1 = w.u1;
            strip.firstSegment = firstSeg;
            strip.lastSegment = lastSeg;
            strip.wall = static_cast<int>(&w - map.walls.data());
            wallStrips_.push_back(strip);
        }
    }
}

// 标线要素 → 逐段条带（V4-P2）。横向范围写入时按**该区间内所有剖面边界的并集**
// 钳一次：作者可以写"整条路宽"（-7.5..7.5），但画不出路面之外去。
void Track::ExpandMarkings(const MapData& map) {
    markingStrips_.clear();
    for (size_t mi = 0; mi < map.markings.size(); ++mi) {
        const MarkingSegment& m = map.markings[mi];
        if (m.corridor < 0 || static_cast<size_t>(m.corridor) >= corridors_.size()) continue;
        const TrackCorridor& c = corridors_[static_cast<size_t>(m.corridor)];
        size_t firstSeg = 0, lastSeg = 0;
        if (!SegmentRangeFor(c, m.u0, m.u1, firstSeg, lastSeg)) continue;

        float latMin = 1e30f, latMax = -1e30f;
        for (size_t k = firstSeg; k <= lastSeg && k < c.samples.size(); ++k) {
            const CrossProfile cp = BandsAt(m.corridor, c.samples[k].distance);
            if (!cp.valid) continue;
            latMin = std::min(latMin, cp.lateral[0]);
            latMax = std::max(latMax, cp.lateral[kBandBoundaryCount - 1]);
        }
        if (!(latMax > latMin)) continue;

        MarkingStrip strip;
        strip.corridor = m.corridor;
        strip.kind = m.kind;
        strip.material = m.material;
        strip.material2 = m.material2 >= 0 ? m.material2 : m.material;
        strip.u0 = m.u0;
        strip.u1 = m.u1;
        strip.lateral0 = Clampf(m.lateral0, latMin, latMax);
        strip.lateral1 = Clampf(m.lateral1, latMin, latMax);
        if (!(strip.lateral1 > strip.lateral0)) continue;
        strip.firstSegment = firstSeg;
        strip.lastSegment = lastSeg;
        strip.marking = static_cast<int>(mi);
        markingStrips_.push_back(strip);
    }
}

CrossProfile Track::BandsAt(int corridorId, float distance) const {
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) return {};
    const TrackCorridor& c = corridors_[static_cast<size_t>(corridorId)];
    if (c.samples.size() < 2) return {};
    size_t i = 0;
    float t = 0.f;
    FindSample(c, distance, i, t);
    const size_t j = (i + 1 < c.samples.size()) ? i + 1 : (c.closed ? 0 : i);
    CrossProfile a = EvaluateProfile(c.samples[i].params, bands_);
    a.material[0] = c.samples[i].outerMaterial[0];
    a.material[kBandCount - 1] = c.samples[i].outerMaterial[1];
    if (j == i || t <= 1e-6f) return a;
    const CrossProfile b = EvaluateProfile(c.samples[j].params, bands_);
    if (!a.valid || !b.valid) return {};
    // 带表恒定 → 逐边界插值是安全的：第 k 个边界永远是同一个带边界。
    CrossProfile out = a;
    for (int k = 0; k < kBandBoundaryCount; ++k) {
        out.lateral[k] = Lerp(a.lateral[k], b.lateral[k], t);
        out.dh[k] = Lerp(a.dh[k], b.dh[k], t);
    }
    return out;
}

float Track::EdgeLateralAt(int corridorId, float distance, bool left) const {
    const CrossProfile cp = BandsAt(corridorId, distance);
    if (!cp.valid) return 0.f;
    return left ? cp.lateral[kBandBoundaryCount - 1] : cp.lateral[0];
}

void Track::FindSample(const TrackCorridor& c, float distance, size_t& index, float& t) const {
    index = 0;
    t = 0.f;
    const size_t n = c.samples.size();
    if (n < 2 || c.length <= 0.f) return;
    float d = distance;
    if (c.closed) {
        d = std::fmod(d, c.length);
        if (d < 0.f) d += c.length;
    } else {
        d = Clampf(d, 0.f, c.length);
    }
    // 间距是自适应的（弯道加密），不能再按 d / spacing 取下标：二分找最后一个
    // distance <= d 的样品，t 用该段自身的长度算。
    size_t lo = 0;
    size_t hi = n;   // 上界（开区间）：取 n-1 才能保证收尾段上的点归到最后一个样品
    while (lo + 1 < hi) {
        const size_t mid = (lo + hi) / 2;
        if (c.samples[mid].distance <= d) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    index = lo;
    const float d0 = c.samples[lo].distance;
    const float d1 = (lo + 1 < n) ? c.samples[lo + 1].distance : c.length;
    const float span = d1 - d0;
    t = span > 1e-6f ? Clampf((d - d0) / span, 0.f, 1.f) : 0.f;
}

ProfileHit Track::ProfileAt(int corridorId, float distance, float lateral) const {
    ProfileHit hit;
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) return hit;
    const TrackCorridor& c = corridors_[static_cast<size_t>(corridorId)];
    if (c.samples.size() < 2) return hit;
    size_t i = 0;
    float t = 0.f;
    FindSample(c, distance, i, t);
    const CrossProfile cp = BandsAt(corridorId, distance);
    if (!cp.valid) return hit;

    const float latMin = cp.lateral[0];
    const float latMax = cp.lateral[kBandBoundaryCount - 1];
    hit.inside = lateral >= latMin && lateral <= latMax;
    hit.lateral = Clampf(lateral, latMin, latMax);
    const ProfileValue value = SampleCrossProfile(cp, hit.lateral);
    hit.material = value.material;

    // 世界高度：中线高度按样品插值，再加横断面上的高差。
    const size_t j = (i + 1 < c.samples.size()) ? i + 1 : (c.closed ? 0 : i);
    const float y0 = c.samples[i].position.y;
    const float y1 = (j == i) ? y0 : c.samples[j].position.y;
    hit.height = Lerp(y0, y1, t) + value.dh;
    return hit;
}

float Track::GridHeightAt(float x, float z) const {
    if (!hasGrid()) return 0.f;
    const size_t nx = gridX_.size(), nz = gridZ_.size();
    if (gridY_.size() < nx * nz) return 0.f;
    auto axis = [](const std::vector<float>& a, float v, size_t& i, float& t) {
        if (a.size() < 2) {
            i = 0;
            t = 0.f;
            return;
        }
        if (v <= a.front()) {
            i = 0;
            t = 0.f;
            return;
        }
        if (v >= a.back()) {
            i = a.size() - 2;
            t = 1.f;
            return;
        }
        size_t lo = 0;
        while (lo + 2 < a.size() && a[lo + 1] <= v) ++lo;
        const float span = a[lo + 1] - a[lo];
        i = lo;
        t = span > 1e-6f ? (v - a[lo]) / span : 0.f;
    };
    size_t ix = 0, iz = 0;
    float tx = 0.f, tz = 0.f;
    axis(gridX_, x, ix, tx);
    axis(gridZ_, z, iz, tz);
    const float h00 = gridY_[iz * nx + ix];
    const float h10 = gridY_[iz * nx + std::min(ix + 1, nx - 1)];
    const float h01 = gridY_[std::min(iz + 1, nz - 1) * nx + ix];
    const float h11 = gridY_[std::min(iz + 1, nz - 1) * nx + std::min(ix + 1, nx - 1)];
    return Lerp(Lerp(h00, h10, tx), Lerp(h01, h11, tx), tz);
}

Track::GroundLoc Track::LocateGround(float x, float z) const {
    GroundLoc out;
    float bestD2 = 1e30f;
    for (const TerrainRef& r : terrainRefs_) {
        const float dx = x - r.position.x;
        const float dz = z - r.position.z;
        const float d2 = dx * dx + dz * dz;
        if (d2 < bestD2) {
            bestD2 = d2;
            out.ref = &r;
        }
    }
    if (out.ref) {
        out.lateral = (x - out.ref->position.x) * out.ref->right.x +
                      (z - out.ref->position.z) * out.ref->right.z;
    }
    return out;
}

float Track::ApronDh(const TerrainRef& r, bool leftSide, float lateralAbs) const {
    const int side = leftSide ? 0 : 1;
    const float edgeAbs = std::fabs(r.edgeLat[side]);
    // 坡度向上时钳平：地面不会从路肩外侧长起来（那等于地形压路面的另一种写法）。
    const float slope = std::min(r.slope[side], 0.f);
    // 外推距离最多 2 m：再远就交给远景地形（下面按 blend 混合）。不钳的话，
    // 弯道内侧平台外沿离圆心近、样品的横向投影又偏大，"顺最外带坡度继续走"
    // 会在外沿外 1 m 处推出一米多的坑（实测 T1 内侧 1.15 m）。
    const float ext = std::min(std::max(lateralAbs - edgeAbs, 0.f), 2.f);
    return r.edgeDh[side] + slope * ext;
}

void Track::BuildTerrainIndex() {
    terrainBuckets_.clear();
    bucketNx_ = 0;
    bucketNz_ = 0;
    if (terrainRefs_.empty()) return;

    constexpr float kBucket = 32.f;
    // 一条 ref 的**影响半径**：横向外沿 + 交给远景地形的那一格 + blend。超过这个
    // 距离以后 t = 1、h 恒等于 grid，是哪一条 ref 已经无所谓了（见 TerrainHeightAt）。
    auto radiusOf = [](const TerrainRef& r) {
        return r.reach + kTerrainMeshStep + std::max(r.blend, 1.f) + 4.f;
    };

    float minX = 1e30f, maxX = -1e30f, minZ = 1e30f, maxZ = -1e30f;
    float maxR = 0.f;
    for (const TerrainRef& r : terrainRefs_) {
        minX = std::min(minX, r.position.x);
        maxX = std::max(maxX, r.position.x);
        minZ = std::min(minZ, r.position.z);
        maxZ = std::max(maxZ, r.position.z);
        maxR = std::max(maxR, radiusOf(r));
    }
    bucketOriginX_ = minX - maxR - kBucket;
    bucketOriginZ_ = minZ - maxR - kBucket;
    bucketNx_ = static_cast<int>((maxX - minX + 2.f * (maxR + kBucket)) / kBucket) + 2;
    bucketNz_ = static_cast<int>((maxZ - minZ + 2.f * (maxR + kBucket)) / kBucket) + 2;
    if (bucketNx_ < 1 || bucketNz_ < 1) {
        bucketNx_ = 0;
        bucketNz_ = 0;
        return;
    }
    // 坏数据（blend 写成几千米）别把桶表炸成内存炸弹：退化成全扫。
    if (static_cast<long long>(bucketNx_) * bucketNz_ > 4000000LL) {
        bucketNx_ = 0;
        bucketNz_ = 0;
        return;
    }
    terrainBuckets_.resize(static_cast<size_t>(bucketNx_) * static_cast<size_t>(bucketNz_));
    auto bucketOf = [&](float v, float origin) {
        return static_cast<int>((v - origin) / kBucket);
    };
    for (size_t i = 0; i < terrainRefs_.size(); ++i) {
        const TerrainRef& r = terrainRefs_[i];
        if (!(r.reach > 0.f)) continue;
        const float rad = radiusOf(r);
        const int x0 = std::clamp(bucketOf(r.position.x - rad, bucketOriginX_), 0, bucketNx_ - 1);
        const int x1 = std::clamp(bucketOf(r.position.x + rad, bucketOriginX_), 0, bucketNx_ - 1);
        const int z0 = std::clamp(bucketOf(r.position.z - rad, bucketOriginZ_), 0, bucketNz_ - 1);
        const int z1 = std::clamp(bucketOf(r.position.z + rad, bucketOriginZ_), 0, bucketNz_ - 1);
        for (int iz = z0; iz <= z1; ++iz) {
            for (int ix = x0; ix <= x1; ++ix) {
                terrainBuckets_[static_cast<size_t>(iz) * static_cast<size_t>(bucketNx_) +
                                static_cast<size_t>(ix)]
                    .push_back(static_cast<int>(i));
            }
        }
    }
}

float Track::TerrainHeightAt(float x, float z) const { return TerrainSampleAt(x, z).height; }

Track::TerrainSample Track::TerrainSampleAt(float x, float z) const {
    TerrainSample out;
    const float grid = GridHeightAt(x, z);
    out.height = grid;
    if (terrainRefs_.empty()) return out;

    // 一遍扫描回答三件事：
    //   1) 覆盖这个点的**每一条**剖面都是上限（并排走廊、插值接缝）；
    //   2) 哪个样品的平台外沿离这个点最近 —— 外延只能从它自己那条边出发。
    //      不能拿"最近样品"代替：R=25 m 的弯里，平台外沿往外 0.25 m 的那一点
    //      离另一条直道的样品可能更近，算出来的横向偏移就是另一个意思；
    //   3) 那条边的 blend（外延多长之后交给作者地形）。
    //
    // 候选集来自 bucket 索引（BuildTerrainIndex）：桶表的半径是"这条 ref 还能
    // 影响结果的最近距离"，所以桶里没有候选就等于直接返回 grid。索引没建成
    // （空表）时退化成全扫——结果一样，只是慢。
    float ceiling = 1e30f;
    const TerrainRef* near = nullptr;
    float nearSigned = 1e30f;   // 到该 ref 平台外沿的有符号距离（<0 = 在平台内）
    float nearAbs = 0.f;
    bool nearLeft = false;
    // 这个点落在哪些样品的平台**里面**。那些平台都是天花板（地面必须待在它们
    // 底下），但选中的那个样品要除外——它自己的外沿那一支本来就保证在路面之下，
    // 再拿它的低壳去压，就会在平台外沿上造出一道 0.26 m 的崖（门禁在外沿外 1 m
    // 读到 0.386 m 的"台阶"就是这么来的）。
    const TerrainRef* covering[64];
    int coveringCount = 0;
    // cover 缝的兜底：桶内**中心最近**的样品（不做 cover 判定）。侧向 45 m 外的
    // 点，沿轴零点可能落在相邻两样品之间、两者的 |along| 都略超 cover（实测
    // 1.62/1.27 vs 1.12），整格候选全灭时 TerrainSampleAt 会掉回纯网格，与
    // 1 m 外还在走外延的邻居差 0.17 m（ground: follows 0.098 → 需要 ≤0.05）。
    // 最近样品不会是注释里防的"几百米外直道样品"（那种中心距离更远），高度也
    // 走同一条外延公式，与邻点连续。
    const TerrainRef* nearestAny = nullptr;
    float nearestAnyD2 = 1e30f;
    float nearestAnyE = 0.f;
    float nearestAnyAbs = 0.f;
    bool nearestAnyLeft = false;
    auto consider = [&](const TerrainRef& r) {
        if (!(r.reach > 0.f)) return;
        const Vec3 delta{x - r.position.x, 0.f, z - r.position.z};
        const float d2 = delta.x * delta.x + delta.z * delta.z;
        if (d2 < nearestAnyD2) {
            const float lat0 = Dot(delta, r.right);
            const float abs0 = std::fabs(lat0);
            const float e0 = abs0 - std::fabs(r.edgeLat[lat0 < 0.f ? 0 : 1]);
            nearestAnyD2 = d2;
            nearestAny = &r;
            nearestAnyE = e0;
            nearestAnyAbs = abs0;
            nearestAnyLeft = lat0 < 0.f;
        }
        // 只比横向偏移是不够的：直道上几百米外的样品横向偏移也是 0，它会把整张
        // 地图的最低平台当成这里的天花板（实测把 5 m 高架旁边的地面压到 -0.12 m）。
        if (std::fabs(Dot(delta, r.forward)) > r.cover) return;
        const float lat = Dot(delta, r.right);
        const float absLat = std::fabs(lat);
        const bool left = lat < 0.f;
        const float edgeAbs = std::fabs(r.edgeLat[left ? 0 : 1]);
        if (absLat <= edgeAbs + 0.02f && coveringCount < 64) covering[coveringCount++] = &r;
        const float e = absLat - edgeAbs;
        if (std::fabs(e) < std::fabs(nearSigned)) {
            nearSigned = e;
            near = &r;
            nearAbs = absLat;
            nearLeft = left;
        }
    };
    if (!terrainBuckets_.empty() && bucketNx_ > 0 && bucketNz_ > 0) {
        constexpr float kBucket = 32.f;
        const int ix = static_cast<int>(std::floor((x - bucketOriginX_) / kBucket));
        const int iz = static_cast<int>(std::floor((z - bucketOriginZ_) / kBucket));
        if (ix < 0 || ix >= bucketNx_ || iz < 0 || iz >= bucketNz_) {
            out.height = std::min(grid, ceiling);
            return out;
        }
        for (const int idx : terrainBuckets_[static_cast<size_t>(iz) *
                                                 static_cast<size_t>(bucketNx_) +
                                             static_cast<size_t>(ix)]) {
            consider(terrainRefs_[static_cast<size_t>(idx)]);
        }
    } else {
        for (const TerrainRef& r : terrainRefs_) consider(r);
    }

    // cover 缝兜底：采纳中心最近的样品，走正常外延路径（不掉纯网格）。
    if (!near && nearestAny) {
        near = nearestAny;
        nearSigned = nearestAnyE;
        nearAbs = nearestAnyAbs;
        nearLeft = nearestAnyLeft;
    }

    if (!near) {
        for (int k = 0; k < coveringCount; ++k) {
            ceiling = std::min(ceiling, covering[k]->position.y + covering[k]->lowDh -
                                            kTerrainShell);
        }
        out.height = std::min(grid, ceiling);
        return out;
    }
    // 天花板 = 别的样品平台底下的深壳。自己的那份不算（见 consider 的注释）。
    for (int k = 0; k < coveringCount; ++k) {
        if (covering[k] == near) continue;
        ceiling = std::min(ceiling, covering[k]->position.y + covering[k]->lowDh - kTerrainShell);
    }
    const int side = nearLeft ? 0 : 1;

    // 沿边插值：平台外沿是样品外沿点连成的**折线**，不是每个样品自己那条无限长
    // 的边线。只取最近样品时，相邻样品外沿差多少，地面就在两者之间跳多少——上赛
    // d≈2803.7 左外沿相邻样品相差 1.1 m，于是"外沿外 1 m"的那一点被判成"平台内
    // 7 mm"，草地比路肩低 0.386 m。t 钳到 ±0.5：宁可相邻两个样品给出同一个中点
    // 值，也不让"最近样品"在地面上翻脸。
    const Vec3 nearDelta{x - near->position.x, 0.f, z - near->position.z};
    const float along = Dot(nearDelta, near->forward);
    const TerrainRef* toward = nullptr;
    float t = 0.f;
    if (along >= 0.f && near->next >= 0 && near->nextLen > 1e-3f) {
        toward = &terrainRefs_[static_cast<size_t>(near->next)];
        t = std::min(along / near->nextLen, 0.5f);
    } else if (along < 0.f && near->prev >= 0 && near->prevLen > 1e-3f) {
        toward = &terrainRefs_[static_cast<size_t>(near->prev)];
        t = std::max(along / near->prevLen, -0.5f);
    }
    const float w = std::fabs(t);
    const float edgeLatI =
        toward ? Lerp(near->edgeLat[side], toward->edgeLat[side], w) : near->edgeLat[side];
    const float edgeDhI =
        toward ? Lerp(near->edgeDh[side], toward->edgeDh[side], w) : near->edgeDh[side];
    const float slopeI = toward ? Lerp(near->slope[side], toward->slope[side], w) : near->slope[side];
    const float lowDhI = toward ? Lerp(near->lowDh, toward->lowDh, w) : near->lowDh;
    const float centerY =
        toward ? Lerp(near->position.y, toward->position.y, w) : near->position.y;
    const float blendRef = toward ? Lerp(near->blend, toward->blend, w) : near->blend;
    const float signedEdge = nearAbs - std::fabs(edgeLatI);

    out.corridor = near->corridor;
    out.signedEdge = signedEdge;
    out.onLeft = nearLeft;
    out.edgeLat = edgeLatI;
    out.edgeDh = edgeDhI;
    out.slope = slopeI;
    out.lowDh = lowDhI;
    out.blend = blendRef;
    out.center = Vec3{near->position.x, centerY, near->position.z};
    out.inside = signedEdge <= 0.f;

    const float blend = std::max(blendRef, 1.f);
    // 外沿两侧给**同一个高度**，平台内的降深在路面底下完成。原来这里是硬切换
    // （外沿外 2 cm / 内 28 cm），跳变正好落在平台外沿上：门禁在外沿外 1 m 读到
    // 深壳（0.386 m 的"台阶"），而 2 m 的地面网格跨着这道崖插值又会在路面上冒头
    // （实测 +13 mm）。rampLen 取 1.5 m：降深全部发生在最外那条带（≥3 m）底下。
    const float apronAtEdge = centerY + edgeDhI - kTerrainApronDroop;
    const float floorH = centerY + lowDhI - kTerrainShell;
    const float inside = Clampf(-signedEdge / 1.5f, 0.f, 1.f);
    TerrainRef edge = *near;
    edge.edgeLat[side] = edgeLatI;
    edge.edgeDh[side] = edgeDhI;
    edge.slope[side] = slopeI;
    const float apron = centerY + ApronDh(edge, nearLeft, nearAbs) - kTerrainApronDroop;
    float h = out.inside ? Lerp(apronAtEdge, floorH, inside) : apron;
    // 交给远景地形之前先走完**一格**：网格的直边跨在平台外沿上，若顶点已经在
    // 往远景爬，三角形就会以毫米级顶到路面上（实测 3 个点 2 mm）。P0 在同样的
    // 位置铺的是一圈死平的肩，P2 换成"继续最外带的坡度"——这 10 m 现在是坡。
    const float tBlend = Clampf((signedEdge - kTerrainMeshStep) / blend, 0.f, 1.f);
    const float s = tBlend * tBlend * (3.f - 2.f * tBlend);
    h = Lerp(h, grid, s);
    out.height = std::min(h, ceiling);
    return out;
}

float Track::ProfileReach(int corridorId, float distance) const {
    const CrossProfile cp = BandsAt(corridorId, distance);
    if (!cp.valid) return 0.f;
    float reach = 0.f;
    for (float v : cp.lateral) reach = std::max(reach, std::fabs(v));
    return reach;
}

float Track::WidthAt(float distance) const {
    if (corridors_.empty()) return 12.f;
    const TrackCorridor& c = Main();
    if (c.samples.size() < 2) return 12.f;
    const CrossProfile cp = BandsAt(0, distance);
    if (!cp.valid) return 12.f;
    float width = 0.f;
    for (int quad = 0; quad < kBandQuadCount; ++quad) {
        const int mi = cp.material[ProfileQuadBand(quad)];
        if (mi < 0 || static_cast<size_t>(mi) >= materials_.size()) continue;
        if (materials_[static_cast<size_t>(mi)].surface != SurfaceClass::Road) continue;
        width += std::fabs(cp.lateral[quad + 1] - cp.lateral[quad]);
    }
    return width;
}

Vec3 Track::PositionAt(int corridorId, float distance) const {
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) return {};
    const TrackCorridor& c = corridors_[static_cast<size_t>(corridorId)];
    if (c.samples.empty()) return {};
    size_t i = 0;
    float t = 0.f;
    FindSample(c, distance, i, t);
    const size_t j = (i + 1 < c.samples.size()) ? i + 1
                                                : (c.closed ? 0 : i);
    const Vec3 a = c.samples[i].position;
    const Vec3 b = c.samples[j].position;
    return Vec3{Lerp(a.x, b.x, t), Lerp(a.y, b.y, t), Lerp(a.z, b.z, t)};
}

float Track::CurvatureAt(int corridorId, float distance) const {
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) return 0.f;
    const TrackCorridor& c = corridors_[static_cast<size_t>(corridorId)];
    if (c.samples.empty()) return 0.f;
    size_t i = 0;
    float t = 0.f;
    FindSample(c, distance, i, t);
    return c.samples[i].curvature;
}

float Track::CurvatureSignedAt(int corridorId, float distance) const {
    const float magnitude = CurvatureAt(corridorId, distance);
    if (magnitude == 0.f) return 0.f;
    const auto& c = corridors_[static_cast<size_t>(corridorId)];
    const size_t n = c.samples.size();
    if (n < 3) return 0.f;
    size_t i = 0;
    float t = 0.f;
    FindSample(c, distance, i, t);
    const size_t prev = i ? i - 1 : (c.closed ? n - 1 : 0);
    const size_t next = i + 1 < n ? i + 1 : (c.closed ? 0 : i);
    const float turn = Cross(c.samples[prev].forward, c.samples[next].forward).y;
    return turn == 0.f ? 0.f : std::copysign(magnitude, turn);
}

float Track::ProjectDistance(int corridorId, const Vec3& worldPos, float hint) const {
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) return 0.f;
    const TrackCorridor& c = corridors_[static_cast<size_t>(corridorId)];
    if (c.samples.empty()) return 0.f;

    // 1) 先找最近的样品。hint 给了就只在 ±20 m 窗口里找（一帧车移动不到 1 m），
    //    窗口里找不到合适的再退回全量扫描。
    const int n = static_cast<int>(c.samples.size());
    int best = -1;
    float bestErr = 1e30f;
    auto consider = [&](int idx) {
        const TrackSample& s = c.samples[static_cast<size_t>(idx)];
        const float err = LengthSq(s.position - worldPos);
        if (err < bestErr) {
            bestErr = err;
            best = idx;
        }
    };
    if (hint >= 0.f && c.length > 0.f) {
        const float h = c.closed ? std::fmod(hint, c.length) : Clampf(hint, 0.f, c.length);
        size_t centerIdx = 0;
        float centerT = 0.f;
        FindSample(c, h, centerIdx, centerT);
        const int center = static_cast<int>(centerIdx);
        const int win = static_cast<int>(20.f / std::max(c.spacing, 0.5f)) + 2;  // +-20 m
        for (int k = -win; k <= win; ++k) {
            int idx = center + k;
            if (c.closed) {
                idx = ((idx % n) + n) % n;
            } else if (idx < 0 || idx >= n) {
                continue;
            }
            consider(idx);
        }
        if (bestErr > 25.f * 25.f) best = -1;   // hint 太偏，别信它
    }
    if (best < 0) {
        bestErr = 1e30f;
        for (int idx = 0; idx < n; ++idx) consider(idx);
        if (best < 0) return 0.f;
    }

    // 2) 再投影到相邻两条线段上。只返回最近样品的距离会把进度量化到采样间距
    //    （4 m）—— 圈速计时在 80 m/s 下就是 50 ms 的误差，所以这一步不是精度洁癖。
    float out = c.samples[static_cast<size_t>(best)].distance;
    float outErr = 1e30f;
    // wrap=true 是闭环的收尾段（最后一个样品 -> 第一个样品），它的终点距离是
    // 走廊总长，不是 samples[0].distance（0），否则插值出来的进度会倒着走。
    auto project = [&](int ia, int ib, bool wrap) {
        if (ia < 0 || ib < 0 || ia >= n || ib >= n) return;
        const TrackSample& a = c.samples[static_cast<size_t>(ia)];
        const TrackSample& b = c.samples[static_cast<size_t>(ib)];
        const float endDist = wrap ? c.length : b.distance;
        const Vec3 ab = b.position - a.position;
        const float len2 = LengthSq(ab);
        const float t = len2 > 1e-8f ? Clampf(Dot(worldPos - a.position, ab) / len2, 0.f, 1.f) : 0.f;
        const Vec3 foot = a.position + ab * t;
        const float err = LengthSq(foot - worldPos);
        if (err < outErr) {
            outErr = err;
            out = a.distance + (endDist - a.distance) * t;
        }
    };
    project(best - 1, best, false);
    project(best, best + 1, false);
    // 闭环的收尾段始终参与候选：赛道末端的点，最近**样品**可能是 n-2（几何上确实
    // 更近），但点本身落在 n-1 -> 0 那一段上，只在 best==0 / best==n-1 时试收尾段
    // 会把它钳在段末，进度直接差出 2 m。
    if (c.closed) project(n - 1, 0, true);
    return out;
}

bool Track::InZone(ZoneKind kind, float distance, int corridorId) const {
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) return false;
    for (const ZoneRange& z : corridors_[static_cast<size_t>(corridorId)].zones) {
        if (z.kind == kind && z.Contains(distance)) return true;
    }
    return false;
}

int Track::CorridorIdAt(const Vec3& worldPos, float maxVerticalError) const {
    int best = -1;
    float bestError = maxVerticalError;
    float bestLateral = 0.f;
    for (int ci = 0; ci < static_cast<int>(corridors_.size()); ++ci) {
        const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
        if (c.samples.size() < 2) continue;
        const float d = ProjectDistance(ci, worldPos);
        size_t i = 0;
        float t = 0.f;
        FindSample(c, d, i, t);
        (void)t;
        const float lateral = Dot(worldPos - c.samples[i].position, c.samples[i].right);
        const ProfileHit hit = ProfileAt(ci, d, lateral);
        if (!hit.inside) continue;
        const float error = std::fabs(worldPos.y - hit.height);
        if (error > maxVerticalError) continue;
        // 层高差明显时取更近的那一层（桥上桥下）；两层几乎共面（并排的 pit
        // lane 与主赛道在接缝处）时才比横向偏移谁更靠近自己的中线。
        const bool lower = best < 0 || error < bestError - kCorridorLayerTie;
        const bool tie = best >= 0 && std::fabs(error - bestError) <= kCorridorLayerTie;
        if (lower || (tie && std::fabs(hit.lateral) < bestLateral)) {
            best = ci;
            bestError = error;
            bestLateral = std::fabs(hit.lateral);
        }
    }
    return best;
}

SurfacePoint Track::SurfacePointAt(const Vec3& worldPos, int corridorId) const {
    SurfacePoint out;

    // 1) 选层：剖面覆盖这个点、且高度最接近的那一层（多层道路靠高度差分层，
    //    并排走廊靠横向偏移打破平局）。与 CorridorIdAt 是同一套判据。
    int best = -1;
    float bestError = 1e30f;
    float bestLateral = 0.f;
    auto consider = [&](int ci) {
        const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
        if (c.samples.size() < 2) return;
        const float d = ProjectDistance(ci, worldPos);
        size_t i = 0;
        float t = 0.f;
        FindSample(c, d, i, t);
        const float lateral = Dot(worldPos - c.samples[i].position, c.samples[i].right);
        const ProfileHit hit = ProfileAt(ci, d, lateral);
        if (!hit.inside) return;
        const float error = std::fabs(worldPos.y - hit.height);
        const bool lower = best < 0 || error < bestError - kCorridorLayerTie;
        const bool tie = best >= 0 && std::fabs(error - bestError) <= kCorridorLayerTie;
        if (lower || (tie && std::fabs(hit.lateral) < bestLateral)) {
            best = ci;
            bestError = error;
            bestLateral = std::fabs(hit.lateral);
        }
    };
    if (corridorId >= 0) {
        if (static_cast<size_t>(corridorId) < corridors_.size()) consider(corridorId);
    } else {
        for (int ci = 0; ci < static_cast<int>(corridors_.size()); ++ci) consider(ci);
    }

    // 2a) 落在某条走廊的剖面上：剖面就是表面（材质也从剖面来）。
    if (best >= 0) {
        const float d = ProjectDistance(best, worldPos);
        size_t i = 0;
        float t = 0.f;
        FindSample(corridors_[static_cast<size_t>(best)], d, i, t);
        const float lateral =
            Dot(worldPos - corridors_[static_cast<size_t>(best)].samples[i].position,
                corridors_[static_cast<size_t>(best)].samples[i].right);
        const ProfileHit hit = ProfileAt(best, d, lateral);
        out.height = hit.height;
        out.material = hit.material;
        out.corridor = best;
        out.lateral = hit.lateral;
        out.onProfile = true;
        return out;
    }

    // 2b) 剖面之外：表面函数继续（解析外延 + 作者地形）。材质取该侧最外带的
    //     材质——地面不是"没有表面"，草地/砂石也是材质表里的东西。
    const GroundLoc loc = LocateGround(worldPos.x, worldPos.z);
    out.height = TerrainHeightAt(worldPos.x, worldPos.z);
    out.corridor = loc.ref ? loc.ref->corridor : -1;
    out.lateral = loc.ref ? Clampf(loc.lateral, loc.ref->edgeLat[0], loc.ref->edgeLat[1]) : 0.f;
    out.onProfile = false;
    out.material = 0;
    if (!bands_.empty()) {
        const bool left = !loc.ref || loc.lateral < 0.f;
        const int band = left ? 0 : kBandCount - 1;
        const int mat = loc.ref ? loc.ref->outerMaterial[left ? 0 : 1]
                                : bands_[static_cast<size_t>(band)].material;
        if (mat >= 0 && static_cast<size_t>(mat) < materials_.size()) out.material = mat;
    }
    if (loc.ref) {
        const int side = loc.lateral < 0.f ? 0 : 1;
        const float edgeAbs = std::fabs(loc.ref->edgeLat[side]);
        const float blend = std::max(loc.ref->blend, 1.f);
        out.blendT = Clampf((std::fabs(loc.lateral) - edgeAbs) / blend, 0.f, 1.f);
    }
    return out;
}

Vec3 Track::StartPosition(int gridSlot) const {
    if (corridors_.empty() || Main().samples.empty()) return {0.f, 1.f, 0.f};
    // Stagger grid slots back along the centerline, alternating sides.
    // 发车格贴着**计时线**往后排（不是往后扎根在走廊原点）：车必须停在线前，
    // 否则第一圈会凭空少跑一段。线在 L−312 m 时，格子也就整体挪到那里。
    const float back = 8.f + static_cast<float>(gridSlot) * 9.f;
    float d = lapLine_ - back;
    if (totalLength_ > 0.f) {
        d = std::fmod(d, totalLength_);
        if (d < 0.f) d += totalLength_;
    }
    const Vec3 center = PositionAt(d);
    const Vec3 fwd = ForwardAt(d);
    const Vec3 right = Normalize(Cross(kUp, fwd));
    const float side = (gridSlot % 2 == 0) ? -2.6f : 2.6f;
    return center + right * side + Vec3{0.f, 0.55f, 0.f};
}

Quat Track::StartRotation() const {
    const Vec3 fwd = ForwardAt(lapLine_ - 8.f);
    return Quat::FromAxisAngle(kUp, std::atan2(fwd.x, fwd.z));
}

float Track::TotalLength() const { return totalLength_; }

float Track::LapLine() const { return lapLine_; }

float Track::LapDistance(float distance) const {
    if (totalLength_ <= 0.f) return 0.f;
    float x = std::fmod(distance - lapLine_, totalLength_);
    if (x < 0.f) x += totalLength_;
    return x;
}

bool Track::CrossedLapLine(float prevDistance, float curDistance) const {
    if (totalLength_ <= 0.f) return false;
    // 圈内弧长从"接近整圈"跳到"接近 0"才算越线；反过来（倒车过线）不算。
    // 半步的门槛同时挡住了"一帧跑过半圈"这种不可能事件带来的假越线。
    const float a = LapDistance(prevDistance);
    const float b = LapDistance(curDistance);
    return b < a && (a - b) > totalLength_ * 0.5f;
}

Vec3 Track::PositionAt(float distance) const { return PositionAt(0, distance); }

float Track::CurvatureAt(float distance) const { return CurvatureAt(0, distance); }

void Track::BuildPitProgress() {
    if (!Main().closed || totalLength_ <= 0.f) return;
    for (int id = 1; id < CorridorCount(); ++id) {
        const TrackCorridor& pit = CorridorAt(id);
        if (pit.name != "pit" || pit.closed || pit.samples.size() < 2) continue;
        const Vec3 entrance = pit.samples.front().position;
        const Vec3 exit = pit.samples.back().position;
        const float start = ProjectDistance(0, entrance);
        const float end = ProjectDistance(0, exit);
        const float span = end >= start ? end - start : totalLength_ - start + end;
        if (span <= 0.f || span >= totalLength_ * .5f) continue;
        if (Length(entrance - PositionAt(0, start)) > ProfileReach(0, start) ||
            Length(exit - PositionAt(0, end)) > ProfileReach(0, end)) continue;

        const auto& main = Main().samples;
        size_t first = 0;
        float fraction = 0.f;
        FindSample(Main(), start, first, fraction);
        auto forwardDistance = [&](float d) {
            return d >= start ? d - start : totalLength_ - start + d;
        };

        std::vector<float> progress;
        progress.reserve(pit.samples.size());
        Vec3 lower = entrance, upper = entrance;
        bool needsMapping = false;
        for (const TrackSample& sample : pit.samples) {
            const Vec3 p = sample.position;
            const float nearest = ProjectDistance(0, p);
            const float natural = forwardDistance(nearest);
            // Sample rounding can put a connected mouth marginally outside the span.
            needsMapping |= natural > span + Main().spacing &&
                            natural < totalLength_ - Main().spacing;
            float bestError = 1e30f;
            float bestD = 0.f;
            for (size_t step = 0; step < main.size(); ++step) {
                const size_t index = (first + step) % main.size();
                const size_t next = (index + 1) % main.size();
                const float d0 = step == 0 ? main[index].distance - start
                                           : forwardDistance(main[index].distance);
                if (d0 > span) break;
                const float d1 = forwardDistance(main[next].distance);
                const Vec3 a = main[index].position;
                const Vec3 segment = main[next].position - a;
                if (d1 <= d0 || LengthSq(segment) <= 1e-8f) continue;
                const float t = Clampf(Dot(p - a, segment) / LengthSq(segment),
                                       std::max(0.f, -d0 / (d1 - d0)),
                                       std::min(1.f, (span - d0) / (d1 - d0)));
                const float error = LengthSq(p - (a + segment * t));
                if (error < bestError) {
                    bestError = error;
                    bestD = Lerp(d0, d1, t);
                }
            }
            progress.push_back(start + bestD);
            const float reach = ProfileReach(id, sample.distance);
            lower.x = std::min(lower.x, p.x - reach);
            lower.z = std::min(lower.z, p.z - reach);
            upper.x = std::max(upper.x, p.x + reach);
            upper.z = std::max(upper.z, p.z + reach);
        }
        if (needsMapping) {
            pitMainProgress_ = std::move(progress);
            pitProgressCorridor_ = id;
            pitProgressMin_ = lower;
            pitProgressMax_ = upper;
        }
        return;
    }
}

float Track::ProjectDistance(const Vec3& worldPos, float hint) const {
    if (pitProgressCorridor_ >= 0 && worldPos.x >= pitProgressMin_.x &&
        worldPos.x <= pitProgressMax_.x && worldPos.z >= pitProgressMin_.z &&
        worldPos.z <= pitProgressMax_.z && CorridorIdAt(worldPos) == pitProgressCorridor_) {
        const TrackCorridor& pit = CorridorAt(pitProgressCorridor_);
        const float d = ProjectDistance(pitProgressCorridor_, worldPos);
        size_t i = 0;
        float t = 0.f;
        FindSample(pit, d, i, t);
        const size_t next = std::min(i + 1, pitMainProgress_.size() - 1);
        return std::fmod(Lerp(pitMainProgress_[i], pitMainProgress_[next], t), totalLength_);
    }
    return ProjectDistance(0, worldPos, hint);
}

bool Track::InDrsZone(float distance) const { return InZone(ZoneKind::Drs, distance, 0); }

Vec3 Track::ForwardAt(float distance) const { return ForwardAt(0, distance); }

Vec3 Track::ForwardAt(int corridorId, float distance) const {
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) {
        return {0.f, 0.f, 1.f};
    }
    const TrackCorridor& c = corridors_[static_cast<size_t>(corridorId)];
    if (c.samples.empty()) return {0.f, 0.f, 1.f};
    size_t i = 0;
    float t = 0.f;
    FindSample(c, distance, i, t);
    Vec3 forward = c.samples[i].forward;
    const size_t j = (i + 1 < c.samples.size()) ? i + 1 : (c.closed ? 0 : i);
    if (j != i) forward = Normalize(c.samples[i].forward * (1.f - t) + c.samples[j].forward * t);
    return LengthSq(forward) > 1e-8f ? forward : Vec3{0.f, 0.f, 1.f};
}

Quat Track::RotationAt(int corridorId, float distance) const {
    const Vec3 fwd = ForwardAt(corridorId, distance);
    return Quat::FromAxisAngle(kUp, std::atan2(fwd.x, fwd.z));
}

void Track::Build(const MapData& map, IPhysicsWorld& world, IRenderer& renderer) {
    Dispose(renderer);
    BuildOffline(map, world);
    BuildMeshes(map, renderer);
}

void Track::BuildOffline(const MapData& map, IPhysicsWorld& world) {
    Resample(map, 4.f);
    BuildCollision(map, world);
}

void Track::BuildTessellation(const MapData& map) { Resample(map, 4.f); }

void Track::BuildMeshes(const MapData& map, IRenderResources& renderer) {
    // 天光属于地图（V4-P4）：渲染端不再有写死的清屏色、方向光与环环境色。作者
    // 没写 environment.csv 时用 DefaultEnvironment()，两侧读的是同一个函数。
    renderer.SetEnvironment(map.hasEnvironment ? map.environment : DefaultEnvironment());
    BuildGeometry(map, renderer);
}

void Track::Dispose(IRenderResources& renderer) {
    for (const Draw& d : draws_) {
        if (d.mesh != kInvalidMesh) renderer.DestroyMesh(d.mesh);
    }
    draws_.clear();
    for (TextureHandle t : textures_) {
        if (t != kInvalidTexture) renderer.DestroyTexture(t);
    }
    textures_.clear();
    bodyHandles_.clear();
}

}  // namespace apex
