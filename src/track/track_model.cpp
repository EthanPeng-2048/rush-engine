module;
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

module rush.engine.track;

// 采样与剖面求值：v3 的唯一几何真源。网格构建器与碰撞构建器都只从这里取
// 几何（docs/track-v3.md §4.1/§4.2）。

namespace apex {

namespace {

const Vec3 kUp{0.f, 1.f, 0.f};

// CorridorIdAt 的两层判定容差：高度差在这个量级以内算"同一层"，改比横向偏移。
constexpr float kCorridorLayerTie = 0.5f;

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

// 归一化剖面：把剖面的横向坐标映射到 [0,1]，好让两份结构不同的剖面按
// "归一化横向参数"对齐（§4.3）。
struct NormProfile {
    const CrossSection* section = nullptr;
    float lo = 0.f, hi = 1.f;
    bool ok = false;

    NormProfile() = default;
    explicit NormProfile(const CrossSection& s) : section(&s) {
        if (s.points.size() < 2) return;
        lo = s.points.front().lateral;
        hi = s.points.back().lateral;
        ok = hi > lo;
    }

    // 中线锚定：lateral=0 恒在 l=0.5，左右两侧各自线性映射到 [0,0.5]/[0.5,1]。
    // 按 [min,max] 整体归一化在左右缓冲带不对称时会把中线推走（上海/测试赛道都
    // 是不对称的），过渡带里的路面会整体侧移。
    float Norm(float lateral) const {
        if (!ok) return 0.5f;
        if (lateral <= 0.f) return lo < 0.f ? 0.5f - 0.5f * lateral / lo : 0.5f;
        return hi > 0.f ? 0.5f + 0.5f * lateral / hi : 0.5f;
    }

    size_t SegmentAt(float l) const {
        const auto& pts = section->points;
        size_t k = 0;
        while (k + 2 < pts.size() && Norm(pts[k + 1].lateral) <= l) ++k;
        return k;
    }

    float LateralAt(float l) const {
        const auto& pts = section->points;
        const size_t k = SegmentAt(l);
        const float l0 = Norm(pts[k].lateral);
        const float l1 = Norm(pts[k + 1].lateral);
        const float u = l1 > l0 ? Clampf((l - l0) / (l1 - l0), 0.f, 1.f) : 0.f;
        return Lerp(pts[k].lateral, pts[k + 1].lateral, u);
    }

    float DhAt(float l) const {
        const auto& pts = section->points;
        const size_t k = SegmentAt(l);
        const float l0 = Norm(pts[k].lateral);
        const float l1 = Norm(pts[k + 1].lateral);
        const float u = l1 > l0 ? Clampf((l - l0) / (l1 - l0), 0.f, 1.f) : 0.f;
        return Lerp(pts[k].dh, pts[k + 1].dh, u);
    }

    int MaterialAt(float l) const { return section->points[SegmentAt(l)].material; }
};

}  // namespace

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
    terrainRefs_.clear();
    gridX_ = map.gridX;
    gridZ_ = map.gridZ;
    gridY_ = map.gridY;
    sections_ = map.sections;
    materials_ = MaterialTable(map);
    spacing_ = spacing;
    totalLength_ = 0.f;
    if (sections_.empty()) return;

    for (const Corridor& src : map.corridors) {
        const int knotCount = static_cast<int>(src.samples.size());
        if (knotCount < 3) continue;

        // ---- 1. 沿作者折点做稠密样条，段起点剖面随行 ----
        struct Dense {
            Vec3 position;
            int section = 0;
        };
        std::vector<Dense> dense;
        const int segments = src.closed ? knotCount : knotCount - 1;
        constexpr int kPerSegment = 24;
        auto knot = [&](int k) -> const CorridorSample& {
            if (src.closed) return src.samples[WrapIndex(k, knotCount)];
            return src.samples[static_cast<size_t>(std::clamp(k, 0, knotCount - 1))];
        };
        dense.reserve(static_cast<size_t>(segments) * kPerSegment + 1);
        for (int s = 0; s < segments; ++s) {
            const CorridorSample& p0 = knot(s - 1);
            const CorridorSample& p1 = knot(s);
            const CorridorSample& p2 = knot(s + 1);
            const CorridorSample& p3 = knot(s + 2);
            for (int k = 0; k < kPerSegment; ++k) {
                const float u = static_cast<float>(k) / kPerSegment;
                Dense d;
                d.position = HermiteCR(p0.position, p1.position, p2.position, p3.position, u);
                d.section = p1.section;
                dense.push_back(d);
            }
        }
        dense.push_back({knot(segments).position, knot(segments - 1).section});

        std::vector<float> cum(dense.size(), 0.f);
        for (size_t k = 1; k < dense.size(); ++k) {
            cum[k] = cum[k - 1] + Length(dense[k].position - dense[k - 1].position);
        }
        const float total = cum.back();
        if (total < 1.f) continue;

        // ---- 2. 按曲率自适应间距重采样 ----
        // 固定间距在弯道上会把边线画成折线：R=45 m 用 4 m 间距，弦高 4.5 cm、每
        // 4 m 拐 5°，真机上两侧路肩就是肉眼可见的锯齿。间距按"弦高 ≤ kSagitta"
        // 定（step = 2*sqrt(2*R*sagitta)），直道仍然用 spacing 上限。
        constexpr float kSagitta = 0.01f;   // m
        constexpr float kMinStep = 1.5f;    // m，别让急弯把样品数炸掉
        std::vector<float> denseCurv(dense.size(), 0.f);
        for (size_t k = 1; k + 1 < dense.size(); ++k) {
            const Vec3 f0 = dense[k].position - dense[k - 1].position;
            const Vec3 f1 = dense[k + 1].position - dense[k].position;
            const float l0 = Length(f0);
            const float l1 = Length(f1);
            if (l0 < 1e-5f || l1 < 1e-5f) continue;
            const float angle = std::acos(Clampf(Dot(f0, f1) / (l0 * l1), -1.f, 1.f));
            denseCurv[k] = angle / (0.5f * (l0 + l1));
        }

        TrackCorridor c;
        c.name = src.name;
        c.closed = src.closed;
        c.terrainBlend = src.terrainBlend;
        c.length = total;
        std::vector<TrackSample> outSamples;
        const size_t kMaxSamples = 200000;   // 保险：坏数据别把内存吃光
        float target = 0.f;
        size_t idx = 1;
        while (target < total - 1e-3f && outSamples.size() < kMaxSamples) {
            while (idx + 1 < cum.size() && cum[idx] < target) ++idx;
            const float segLen = cum[idx] - cum[idx - 1];
            const float u = segLen > 1e-6f ? (target - cum[idx - 1]) / segLen : 0.f;
            TrackSample s;
            s.position = dense[idx - 1].position + (dense[idx].position - dense[idx - 1].position) * u;
            s.section = dense[idx - 1].section;
            s.distance = target;
            outSamples.push_back(s);
            const float curv = std::max(denseCurv[idx], denseCurv[idx - 1]);
            const float radius = curv > 1e-6f ? 1.f / curv : 1e6f;
            float step = 2.f * std::sqrt(2.f * radius * kSagitta);
            step = std::clamp(step, kMinStep, spacing);
            target += step;
        }
        if (outSamples.size() < 3) continue;
        c.samples = std::move(outSamples);
        c.spacing = total / static_cast<float>(c.samples.size());   // 平均间距，只给窗口估算用

        // ---- 3. 切线 / 右向：用前后样品连线，避免段边界处的折角 ----
        const size_t n = c.samples.size();
        for (size_t k = 0; k < n; ++k) {
            const size_t prev = c.closed ? (k + n - 1) % n : (k > 0 ? k - 1 : 0);
            const size_t next = c.closed ? (k + 1) % n : std::min(k + 1, n - 1);
            Vec3 forward = Normalize(c.samples[next].position - c.samples[prev].position);
            if (LengthSq(forward) < 1e-8f) forward = Vec3{0.f, 0.f, 1.f};
            c.samples[k].forward = forward;
            c.samples[k].right = Normalize(Cross(kUp, forward));
        }

        // ---- 4. 水平曲率（1/半径），三点平滑；俯仰不算曲率 ----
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

        // ---- 5. 语义区：比例 → 弧长 ----
        for (const Zone& z : src.zones) {
            if (z.endFrac <= z.startFrac) continue;
            c.zones.push_back({z.kind, z.startFrac * total, z.endFrac * total});
        }

        // ---- 6. 地形混合参考点（只收参与混合的走廊） ----
        if (c.terrainBlend) {
            for (const TrackSample& s : c.samples) {
                float reach = 0.f;
                if (s.section >= 0 && static_cast<size_t>(s.section) < sections_.size()) {
                    for (const ProfilePoint& p : sections_[static_cast<size_t>(s.section)].points) {
                        reach = std::max(reach, std::fabs(p.lateral));
                    }
                }
                terrainRefs_.push_back({s.position, s.right, reach, s.section, static_cast<int>(corridors_.size())});
            }
        }

        corridors_.push_back(std::move(c));
    }
    totalLength_ = Main().length;
}

Track::AlignedProfile Track::AlignProfiles(int corridorId, size_t sampleIndex) const {
    AlignedProfile out;
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) return out;
    const TrackCorridor& c = corridors_[static_cast<size_t>(corridorId)];
    const size_t n = c.samples.size();
    if (n < 2) return out;
    size_t j = sampleIndex + 1;
    if (j >= n) {
        if (!c.closed) return out;
        j = 0;
    }
    const int secA = c.samples[sampleIndex].section;
    const int secB = c.samples[j].section;
    if (secA < 0 || secB < 0) return out;
    if (static_cast<size_t>(secA) >= sections_.size() ||
        static_cast<size_t>(secB) >= sections_.size()) {
        return out;
    }
    const NormProfile a(sections_[static_cast<size_t>(secA)]);
    const NormProfile b(sections_[static_cast<size_t>(secB)]);
    if (!a.ok || !b.ok) return out;

    // 归一化折点位置的并集：两份剖面结构不同时也能逐点对齐。
    std::vector<float> ls;
    ls.reserve(sections_[static_cast<size_t>(secA)].points.size() +
               sections_[static_cast<size_t>(secB)].points.size());
    for (const ProfilePoint& p : sections_[static_cast<size_t>(secA)].points) {
        ls.push_back(a.Norm(p.lateral));
    }
    for (const ProfilePoint& p : sections_[static_cast<size_t>(secB)].points) {
        ls.push_back(b.Norm(p.lateral));
    }
    ls.push_back(0.5f);   // 中线锚点：两侧各自归一化后必须显式对齐
    std::sort(ls.begin(), ls.end());
    ls.erase(std::unique(ls.begin(), ls.end(),
                         [](float x, float y) { return std::fabs(x - y) < 1e-5f; }),
             ls.end());
    if (ls.size() < 2) return out;

    out.l = ls;
    out.latA.reserve(ls.size());
    out.dhA.reserve(ls.size());
    out.latB.reserve(ls.size());
    out.dhB.reserve(ls.size());
    for (float l : ls) {
        out.latA.push_back(a.LateralAt(l));
        out.dhA.push_back(a.DhAt(l));
        out.latB.push_back(b.LateralAt(l));
        out.dhB.push_back(b.DhAt(l));
    }
    // 段的材质：两份剖面一致就用它；不一致时取 |lateral| 更靠外的那一份，
    // 过渡带里不会混出第三种材质（§4.3）。
    out.material.reserve(ls.size() - 1);
    for (size_t k = 0; k + 1 < ls.size(); ++k) {
        const float mid = 0.5f * (ls[k] + ls[k + 1]);
        const int ma = a.MaterialAt(mid);
        const int mb = b.MaterialAt(mid);
        int m = ma;
        if (ma != mb) {
            m = std::fabs(a.LateralAt(mid)) >= std::fabs(b.LateralAt(mid)) ? ma : mb;
        }
        out.material.push_back(m);
    }
    out.valid = true;
    return out;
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
    const AlignedProfile p = AlignProfiles(corridorId, i);
    if (!p.valid) return hit;

    const size_t j = (i + 1 < c.samples.size()) ? i + 1 : 0;
    const float lo = p.l.front();
    const float hi = p.l.back();
    // lateral(t, l) 单调递增 → 二分求 l
    auto lateralAt = [&](float l) {
        size_t k = 0;
        while (k + 2 < p.l.size() && p.l[k + 1] <= l) ++k;
        const float span = p.l[k + 1] - p.l[k];
        const float u = span > 1e-8f ? Clampf((l - p.l[k]) / span, 0.f, 1.f) : 0.f;
        const float a = Lerp(p.latA[k], p.latA[k + 1], u);
        const float b = Lerp(p.latB[k], p.latB[k + 1], u);
        return Lerp(a, b, t);
    };
    // 参考面是双线性插值（沿弧长 t 与横向 l 各自线性）。网格与碰撞把它按横向
    // 拆成若干近似平面（见 kSlabPlanarTwist），所以这里的偏差是"细分误差"，
    // 不是两套几何——门禁盯的就是这个误差有没有超限。
    const float y0 = c.samples[i].position.y;
    const float y1 = c.samples[j].position.y;
    auto lookup = [&](float l, float& heightOut, int& matOut) {
        size_t k = 0;
        while (k + 2 < p.l.size() && p.l[k + 1] <= l) ++k;
        const float span = p.l[k + 1] - p.l[k];
        const float u = span > 1e-8f ? Clampf((l - p.l[k]) / span, 0.f, 1.f) : 0.f;
        const float hA = Lerp(y0 + p.dhA[k], y0 + p.dhA[k + 1], u);
        const float hB = Lerp(y1 + p.dhB[k], y1 + p.dhB[k + 1], u);
        heightOut = Lerp(hA, hB, t);
        matOut = p.material[k];
    };

    const float latMin = lateralAt(lo);
    const float latMax = lateralAt(hi);
    hit.inside = lateral >= latMin && lateral <= latMax;
    hit.lateral = Clampf(lateral, latMin, latMax);

    float l = 0.5f;
    if (latMax - latMin > 1e-5f) {
        float a = lo, b = hi;
        for (int it = 0; it < 32; ++it) {
            const float mid = 0.5f * (a + b);
            if (lateralAt(mid) < hit.lateral) {
                a = mid;
            } else {
                b = mid;
            }
        }
        l = 0.5f * (a + b);
    }
    float height = 0.f;
    int mat = 0;
    lookup(l, height, mat);
    hit.height = height;
    hit.material = mat;
    return hit;
}

float Track::ProfileDhAt(int section, float lateral) const {
    if (section < 0 || static_cast<size_t>(section) >= sections_.size()) return 0.f;
    const std::vector<ProfilePoint>& pts = sections_[static_cast<size_t>(section)].points;
    if (pts.empty()) return 0.f;
    if (lateral <= pts.front().lateral) return pts.front().dh;
    for (size_t k = 0; k + 1 < pts.size(); ++k) {
        if (lateral <= pts[k + 1].lateral) {
            const float span = pts[k + 1].lateral - pts[k].lateral;
            const float t = span > 1e-6f ? (lateral - pts[k].lateral) / span : 0.f;
            return Lerp(pts[k].dh, pts[k + 1].dh, t);
        }
    }
    return pts.back().dh;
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

float Track::TerrainHeightAt(float x, float z) const {
    const float grid = GridHeightAt(x, z);
    if (terrainRefs_.empty()) return grid;

    size_t bestIdx = terrainRefs_.size();
    float bestD2 = 1e30f;
    for (size_t k = 0; k < terrainRefs_.size(); ++k) {
        const TerrainRef& r = terrainRefs_[k];
        const float dx = x - r.position.x;
        const float dz = z - r.position.z;
        const float d2 = dx * dx + dz * dz;
        if (d2 < bestD2) {
            bestD2 = d2;
            bestIdx = k;
        }
    }
    if (bestIdx >= terrainRefs_.size()) return grid;

    // 关键：贴着路面走的是**剖面**高度，不是中线高度。用中线高度当基准的话，
    // 剖面沉到中线以下的地方（沥青缓冲 −0.20、护栏基座 −0.26）地形就压在路面上，
    // 从外面看是一圈咬进路肩的绿色三角齿。
    auto lateralOf = [&](const TerrainRef& r) {
        return (x - r.position.x) * r.right.x + (z - r.position.z) * r.right.z;
    };
    auto roadAt = [&](const TerrainRef& r, float lat) {
        return r.position.y + ProfileDhAt(r.section, lat);
    };
    const TerrainRef& best = terrainRefs_[bestIdx];
    // 地形必须待在**所有覆盖该点的剖面**之下，不能只跟最近样品：
    //  - 相邻样品的剖面是混合的（§4.3），只取一个会在接缝处冒出几厘米；
    //  - 两条走廊可以并排而高度不同（pit 末端旁边就是主赛道缓冲带，差 13 cm），
    //    最近样品完全可能属于另一条走廊。
    float road = roadAt(best, lateralOf(best));
    for (const TerrainRef& r : terrainRefs_) {
        const float lat = lateralOf(r);
        if (std::fabs(lat) > r.reach + 0.5f) continue;
        road = std::min(road, roadAt(r, lat));
    }
    const float lateral = lateralOf(best);
    const float shell = road - 0.10f;   // 路面底下 10 cm 的一层薄壳
    const float t = Clampf((std::fabs(lateral) - (best.reach + 4.f)) / 30.f, 0.f, 1.f);
    const float s = t * t * (3.f - 2.f * t);
    return Lerp(shell, grid, s);
}

float Track::ProfileReach(int corridorId, float distance) const {
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) return 0.f;
    const TrackCorridor& c = corridors_[static_cast<size_t>(corridorId)];
    size_t i = 0;
    float t = 0.f;
    FindSample(c, distance, i, t);
    const AlignedProfile p = AlignProfiles(corridorId, i);
    if (!p.valid) return 0.f;
    float reach = 0.f;
    for (float v : p.latA) reach = std::max(reach, std::fabs(v));
    for (float v : p.latB) reach = std::max(reach, std::fabs(v));
    return reach;
}

float Track::WidthAt(float distance) const {
    if (corridors_.empty()) return 12.f;
    const TrackCorridor& c = Main();
    size_t i = 0;
    float t = 0.f;
    FindSample(c, distance, i, t);
    const AlignedProfile p = AlignProfiles(0, i);
    if (!p.valid) return 12.f;
    float width = 0.f;
    for (size_t k = 0; k + 1 < p.l.size(); ++k) {
        const int mi = p.material[k];
        if (mi < 0 || static_cast<size_t>(mi) >= materials_.size()) continue;
        if (materials_[static_cast<size_t>(mi)].surface != SurfaceClass::Road) continue;
        const float a = Lerp(p.latA[k], p.latB[k], t);
        const float b = Lerp(p.latA[k + 1], p.latB[k + 1], t);
        width += std::fabs(b - a);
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

int Track::SurfaceAt(const Vec3& worldPos, int corridorId) const {
    if (corridorId < 0 || static_cast<size_t>(corridorId) >= corridors_.size()) return -1;
    const TrackCorridor& c = corridors_[static_cast<size_t>(corridorId)];
    const float d = ProjectDistance(corridorId, worldPos);
    size_t i = 0;
    float t = 0.f;
    FindSample(c, d, i, t);
    const Vec3 right = c.samples[i].right;
    const float lateral = Dot(worldPos - c.samples[i].position, right);
    const ProfileHit hit = ProfileAt(corridorId, d, lateral);
    return hit.inside ? hit.material : -1;
}

Vec3 Track::StartPosition(int gridSlot) const {
    if (corridors_.empty() || Main().samples.empty()) return {0.f, 1.f, 0.f};
    // Stagger grid slots back along the centerline, alternating sides.
    const float back = 8.f + static_cast<float>(gridSlot) * 9.f;
    const float d = totalLength_ - back;
    const Vec3 center = PositionAt(d);
    const Vec3 fwd = ForwardAt(d);
    const Vec3 right = Normalize(Cross(kUp, fwd));
    const float side = (gridSlot % 2 == 0) ? -2.6f : 2.6f;
    return center + right * side + Vec3{0.f, 0.55f, 0.f};
}

Quat Track::StartRotation() const {
    const Vec3 fwd = ForwardAt(totalLength_ - 8.f);
    return Quat::FromAxisAngle(kUp, std::atan2(fwd.x, fwd.z));
}

float Track::TotalLength() const { return totalLength_; }

Vec3 Track::PositionAt(float distance) const { return PositionAt(0, distance); }

float Track::CurvatureAt(float distance) const { return CurvatureAt(0, distance); }

float Track::ProjectDistance(const Vec3& worldPos, float hint) const {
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

void Track::BuildMeshes(const MapData& map, IRenderer& renderer) {
    BuildGeometry(map, renderer);
}

void Track::Dispose(IRenderer& renderer) {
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
