module;
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

module rush.engine.track;

// 静态碰撞：细分的每一格 → 静态斜盒，墙要素 → 竖直盒。
//
// 格子和网格是**同一份**（Track::Tessellate 的 TrackCell），所以"看着是坡、开
// 着是平的"不可能发生（docs/track-v4.md §4.2）。
//
// P1 起同一车道（走廊 × 带 × 切片）上首尾相接的格子沿 u 合并成长条盒：判据只
// 有三条（长度上限 + 出平面高度 + 弯道外鼓），全部由 kChordError / kSlabMaxLen
// 给出。v3 是"每个剖面段一个静态体"，5.5 km 的赛道因此有万级静态体。
//
// material.surface 决定物理行为类（road/grass/gravel/wall），friction/restitution
// 直接进 BodyDesc —— 构建器里没有硬编码常量。

namespace apex {

namespace {

const Vec3 kUp{0.f, 1.f, 0.f};
constexpr float kSlabHalfThickness = 0.35f;
// 一条合并块最多记多少条横断面中心（用来量弯道外鼓）。两块之间样本最密
// 0.5 m，12 m 的块也就 24 段；撞到这个上限就提前收尾，不是预算的一部分。
constexpr int kMaxRunCenters = 32;

Vec3 OnSample(const TrackSample& s, float lateral, float dh) {
    return s.position + s.right * lateral + kUp * dh;
}

// 首尾四角（a,b = 首断面左/右；c,d = 末断面左/右）→ 盒子朝向、顶面中心与尺寸。
//
// 顶面取四条边中点那张"平均面"：四个角各自只吃一半扭转。旧实现拿三个角定面、
// 第四个角独自吃满扭转——单格时看不出来，沿 u 合并以后每一块的接缝都是一道
// 最多一个扭转量的台阶，车在这种缝上就是"每 10 m 颠一下"。
//
// `extraX` 是弯道外鼓量：盒子摆直以后中间横断面会跑到横向尺寸之外，横向尺寸
// 就按合并时量到的外鼓量撑出去，所以盒子的覆盖范围永远包含整条带——不会在
// 路沿外侧留一条没有碰撞体的缝（缝里轮子会掉到 2.5 m 下的安全平面）。
struct BoxFrame {
    Vec3 x{1.f, 0.f, 0.f};
    Vec3 n{0.f, 1.f, 0.f};
    Vec3 z{0.f, 0.f, 1.f};
    Vec3 topCenter{};
    float halfX = 0.02f;
    float halfZ = 0.02f;
    float span = 0.f;   // 沿 u 的长度（合并判据与门禁都读它）
    bool valid = false;
};

BoxFrame FitBox(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, float extraX = 0.f,
                float padX = kChordError) {
    BoxFrame f;
    const Vec3 midStart = (a + b) * 0.5f;
    const Vec3 midEnd = (c + d) * 0.5f;
    const Vec3 along = midEnd - midStart;
    f.span = Length(along);
    if (f.span < 1e-4f) return f;
    f.z = along / f.span;
    Vec3 lateral = (b + d) * 0.5f - (a + c) * 0.5f;
    lateral = lateral - f.z * Dot(lateral, f.z);
    if (LengthSq(lateral) < 1e-10f) return f;
    f.x = Normalize(lateral);
    f.n = Normalize(Cross(f.z, f.x));
    if (f.n.y < 0.f) {
        f.n = -f.n;
        f.x = -f.x;
    }
    const Vec3 center = (midStart + midEnd) * 0.5f;
    // 顶面放在四角在法向上投影的**中点**（不是平均）：盒子的顶面是刚性平面，
    // 四角相对它的残差按仿射函数分布，最小最大残差 = 扭转/2 只能在"跨度中点"
    // 取到（四角是三个共面 + 一个偏出扭转，任何倾斜都只会把最大的那个推大）。
    float minDot = 1e30f, maxDot = -1e30f;
    float minX = 1e30f, maxX = -1e30f, minZ = 1e30f, maxZ = -1e30f;
    const Vec3 corners[4] = {a, b, c, d};
    for (const Vec3& p : corners) {
        const float along = Dot(p, f.n);
        minDot = std::min(minDot, along);
        maxDot = std::max(maxDot, along);
        const Vec3 rel = p - center;
        minX = std::min(minX, Dot(rel, f.x));
        maxX = std::max(maxX, Dot(rel, f.x));
        minZ = std::min(minZ, Dot(rel, f.z));
        maxZ = std::max(maxZ, Dot(rel, f.z));
    }
    const float offset = 0.5f * (minDot + maxDot);
    f.topCenter = center + f.n * (offset - Dot(center, f.n)) + f.x * (0.5f * (minX + maxX)) +
                  f.z * (0.5f * (minZ + maxZ));
    // 1 cm 的沿向重叠：相邻两块顶面各自有半个扭转的倾角差，边对边贴着会在
    // 接缝上留一道亚厘米的缝；横向同理。
    f.halfX = std::max(0.5f * (maxX - minX), 0.02f) + extraX + padX;
    f.halfZ = std::max(0.5f * (maxZ - minZ), 0.02f) + kChordError;
    f.valid = true;
    return f;
}

void EmitSlab(IPhysicsWorld& world, const Material& mat, const BoxFrame& f) {
    if (!f.valid) return;
    BodyDesc body;
    body.mass = 0.f;
    body.friction = mat.friction;
    body.restitution = mat.restitution;
    body.userData = SurfaceTag(static_cast<SurfaceType>(mat.surface));
    body.transform.position = f.topCenter - f.n * kSlabHalfThickness;
    body.transform.rotation = QuatFromBasis(f.x, f.n, f.z);
    body.halfExtents = {f.halfX, kSlabHalfThickness, f.halfZ};
    (void)world.CreateBody(body);
}

// 墙：同一副朝向，但盒子从 footprint **往上**长 height（底面压在路面外沿上）。
void EmitWall(IPhysicsWorld& world, const Material& mat, const BoxFrame& f, float height) {
    if (!f.valid) return;
    const float h = std::max(height, 0.05f);
    BodyDesc body;
    body.mass = 0.f;
    body.friction = mat.friction;
    body.restitution = mat.restitution;
    body.userData = SurfaceTag(static_cast<SurfaceType>(mat.surface));
    body.transform.position = f.topCenter + f.n * (0.5f * h);
    body.transform.rotation = QuatFromBasis(f.x, f.n, f.z);
    body.halfExtents = {f.halfX, 0.5f * h, f.halfZ};
    (void)world.CreateBody(body);
}

}  // namespace

void Track::BuildCollision(const MapData& map, IPhysicsWorld& world) {
    // Safety plane below the whole scene so a car that somehow escapes the
    // barriers never falls forever. It must clear the LOWEST track surface, not
    // just the lowest terrain post: a banked section dips below the centerline
    // (Shanghai's 8° spiral drops 1.15 m) and a plane placed off the terrain
    // alone ends up *above* the inside of the banking — the suspension rays then
    // hit the safety plane and the car drives on a floor 0.5 m below the road.
    float floorY = map.MinTerrainY();
    for (const TrackCorridor& c : corridors_) {
        for (const TrackSample& s : c.samples) {
            const CrossProfile cp = EvaluateProfile(s.params, bands_);
            for (int k = 0; k < kBandBoundaryCount; ++k) {
                floorY = std::min(floorY, s.position.y + cp.dh[k]);
            }
        }
    }
    BodyDesc ground;
    ground.transform.position = {0.f, floorY - 2.5f, 0.f};
    ground.halfExtents = {1200.f, 2.f, 1200.f};
    ground.mass = 0.f;
    ground.friction = 0.7f;
    ground.userData = SurfaceTag(SurfaceType::Grass);
    if (auto id = world.CreateBody(ground)) {
        safetyPlane_ = *id;
        bodyHandles_.push_back(*id);
    }
    slabRuns_.clear();

    // 合并中的一块。格子首尾相接（前一块的 c/d 就是后一块的 a/b），所以累积
    // 扭转是 telescoping 的：判据不用回头重算整段。
    struct Run {
        int corridor = 0;
        int band = -1;
        int slice = 0;
        int slices = 0;
        int material = -1;
        bool wall = false;
        float height = 0.f;
        int cells = 0;
        size_t segment = 0;
        Vec3 a{}, b{}, c{}, d{};
        Vec3 twist{};    // a + d - b - c 的累积（首断面 → 末断面）
        Vec3 p0{};
        Vec3 centers[kMaxRunCenters]{};   // 各条横断面中心，用来量弯道外鼓
        int centerCount = 0;
        float covered = 0.f;
        float bulge = 0.f;
        bool open = false;
    };
    Run run;

    // 外鼓量：整块范围内横断面偏离首尾连线的最大横向距离。样品中心 + 相邻样品
    // 的中点一起量——中点正好落在弦的中点附近，抛物线/圆弧的峰值就在那儿。
    auto bulgeOfRun = [&]() {
        const Vec3 from = run.centers[0];
        const Vec3 to = run.centers[run.centerCount - 1];
        const Vec3 chord = to - from;
        const float len = Length(chord);
        if (len < 1e-4f) return 0.f;
        const Vec3 dir = chord / len;
        float worst = 0.f;
        for (int i = 0; i < run.centerCount; ++i) {
            const Vec3 rel = run.centers[i] - from;
            worst = std::max(worst, Length(rel - dir * Dot(rel, dir)));
            if (i + 1 < run.centerCount) {
                const Vec3 mid = (run.centers[i] + run.centers[i + 1]) * 0.5f - from;
                worst = std::max(worst, Length(mid - dir * Dot(mid, dir)));
            }
        }
        return worst;
    };

    auto beginRun = [&](int corridor, int band, int slice, int slices, int material, bool wall,
                        float height, size_t segment, const Vec3& a, const Vec3& b,
                        const Vec3& c, const Vec3& d, float arc) {
        run.corridor = corridor;
        run.band = band;
        run.slice = slice;
        run.slices = slices;
        run.material = material;
        run.wall = wall;
        run.height = height;
        run.segment = segment;
        run.a = a;
        run.b = b;
        run.c = c;
        run.d = d;
        run.twist = a + d - b - c;
        run.p0 = (a + b) * 0.5f;
        run.centers[0] = run.p0;
        run.centerCount = 1;
        run.covered = arc;
        run.bulge = 0.f;
        run.cells = 1;
        run.open = true;
    };

    // 四条判据；返回 None = 并进去了，否则是这一块为什么必须收尾。
    auto extendRun = [&](const Vec3& c, const Vec3& d, float arc) -> SlabLimit {
        if (run.centerCount >= kMaxRunCenters) return SlabLimit::Span;
        const BoxFrame f = FitBox(run.a, run.b, c, d);
        if (!f.valid || f.span > kSlabMaxLen) return SlabLimit::Span;
        const Vec3 twist = run.twist + (run.c + d - run.d - c);
        // 顶面是跨度中点面，四角残差最大 = 累积扭转/2；合并范围里中间那些横断面
        // 相对它最多再多半个扭转，所以累积扭转的预算取 kChordError 本身。
        if (std::fabs(Dot(twist, f.n)) > kChordError) return SlabLimit::Twist;
        run.centers[run.centerCount++] = 0.5f * (c + d);
        // **纵向起伏**：合并跨过参数渐变段（倾角/路拱/keyframe 之间的 smoothstep）时，
        // 中间那些横截面的高度会离开"首尾两断面定出来的平面"弯下去——这一项不是
        // 扭转：扭转只罚四条边合不拢，一个等高横断面平移的四边形扭转是 0，可它沿
        // u 是弯的。漏了这项的后果是实测出来的：上海起步区一块 12 m 的盒子中间矮
        // 4.9 cm，车压上去就颠，转向门禁直接从 −6.4° 翻到 +11.9°。
        float sag = 0.f;
        for (int i = 0; i < run.centerCount; ++i) {
            sag = std::max(sag, std::fabs(Dot(run.centers[i] - f.topCenter, f.n)));
        }
        if (sag > kChordError) {
            --run.centerCount;
            return SlabLimit::Twist;
        }
        const float bulge = bulgeOfRun();
        if (bulge > (run.wall ? kChordError : kSlabBulge)) {
            --run.centerCount;
            return SlabLimit::Bulge;
        }
        // **边界漂移**：盒子是直的梯形/平行四边形，它的横向尺寸取首尾两断面的
        // 并集。带宽沿 u 变的时候（作者用宽度渐变让某条带消失），这个并集比本地
        // 那条带宽得多——多出来的部分仍然铺着这块盒子的平面，而平面的横向斜率
        // 是首尾两端平均出来的。实测上海起步区（外侧带正在收窄）一块 12 m 的
        // 盒子把平面铺到隔壁边线带上，高了 4.9 cm。这一项和"外鼓"是同一件事的
        // 两个来源，共用 kSlabBulge 预算。
        const float driftA = std::fabs(Dot(c - run.a, f.x));
        const float driftB = std::fabs(Dot(d - run.b, f.x));
        if (std::max(driftA, driftB) > kSlabBulge) {
            --run.centerCount;
            return SlabLimit::Bulge;
        }
        // **高度漂移**：盒子只有一个平面，块内断面高度在变（倾角/缓冲带落差在
        // 渐变段里走一条 smoothstep）时，首尾高差多少、中间就偏多少。实测 T3
        // 入口一块 12 m 的盒子把 0°→2° 的倾角渐变压平，解析曲面与碰撞面差
        // 2.2 cm。这一项用 kChordError 做预算，和"出平面高度"同一个量纲。
        const float driftHA = std::fabs(Dot(c - run.a, f.n));
        const float driftHB = std::fabs(Dot(d - run.b, f.n));
        if (std::max(driftHA, driftHB) > kChordError) {
            --run.centerCount;
            return SlabLimit::Twist;
        }
        run.twist = twist;
        run.c = c;
        run.d = d;
        run.covered += arc;
        run.bulge = bulge;
        ++run.cells;
        return SlabLimit::None;
    };

    auto closeRun = [&](SlabLimit why) {
        if (!run.open) return;
        run.open = false;
        const BoxFrame f = FitBox(run.a, run.b, run.c, run.d, run.wall ? 0.f : run.bulge,
                                  run.wall ? 0.f : kChordError);
        if (run.material >= 0 && static_cast<size_t>(run.material) < materials_.size()) {
            const Material& mat = materials_[static_cast<size_t>(run.material)];
            if (run.wall) {
                EmitWall(world, mat, f, run.height);
            } else {
                EmitSlab(world, mat, f);
            }
        }
        SlabRun rec;
        rec.corridor = run.corridor;
        rec.band = run.band;
        rec.slice = run.slice;
        rec.wall = run.wall;
        rec.cells = run.cells;
        rec.covered = run.covered;
        rec.span = f.span;
        rec.stop = why;
        slabRuns_.push_back(rec);
    };

    // ---- 1) 路面：同一条车道（走廊 × 带 × 切片）上的格子沿 u 贪心合并 ----
    // 格子按段号顺序排好，车道是连续的一段；切片数变了（阶梯跨档）就断开，
    // 否则相邻两格的横向位置对不上。
    {
        std::vector<size_t> order(cells_.size());
        for (size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::sort(order.begin(), order.end(), [&](size_t lhs, size_t rhs) {
            const TrackCell& x = cells_[lhs];
            const TrackCell& y = cells_[rhs];
            if (x.corridor != y.corridor) return x.corridor < y.corridor;
            if (x.band != y.band) return x.band < y.band;
            if (x.slice != y.slice) return x.slice < y.slice;
            return x.segment < y.segment;
        });
        for (const size_t idx : order) {
            const TrackCell& cell = cells_[idx];
            const float arc = std::max(cell.d1 - cell.d0, 0.f);
            const bool continues =
                run.open && run.corridor == cell.corridor && run.band == cell.band &&
                run.slice == cell.slice && run.material == cell.material &&
                run.slices == cell.sliceCount && cell.segment == run.segment + 1;
            if (!continues) {
                if (run.open) {
                    const bool sameLane = run.corridor == cell.corridor &&
                                          run.band == cell.band && run.slice == cell.slice;
                    closeRun(sameLane ? SlabLimit::Split : SlabLimit::None);
                }
                beginRun(cell.corridor, cell.band, cell.slice, cell.sliceCount, cell.material,
                         false, 0.f, cell.segment, cell.corner[0], cell.corner[1],
                         cell.corner[2], cell.corner[3], arc);
                continue;
            }
            const SlabLimit why = extendRun(cell.corner[2], cell.corner[3], arc);
            if (why == SlabLimit::None) {
                run.segment = cell.segment;
                continue;
            }
            closeRun(why);
            beginRun(cell.corridor, cell.band, cell.slice, cell.sliceCount, cell.material, false,
                     0.f, cell.segment, cell.corner[0], cell.corner[1], cell.corner[2],
                     cell.corner[3], arc);
        }
        closeRun(SlabLimit::None);
    }

    // ---- 2) 墙/护栏：与网格同一份 WallStrip，逐段沿 u 合并 ----
    // 车道 = (走廊, 侧别)；一个要素展开出来的两道墙各合并各的，不跨要素。
    for (const WallStrip& strip : wallStrips_) {
        if (run.open) closeRun(SlabLimit::None);
        const int ci = strip.corridor;
        if (ci < 0 || static_cast<size_t>(ci) >= corridors_.size()) continue;
        if (strip.material < 0 || static_cast<size_t>(strip.material) >= materials_.size()) {
            continue;
        }
        const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
        const size_t n = c.samples.size();
        const int edgeIndex = strip.left ? 0 : kBandBoundaryCount - 1;
        const float sign = strip.left ? -1.f : 1.f;
        for (size_t k = strip.firstSegment; k <= strip.lastSegment && k < n; ++k) {
            size_t j = k + 1;
            if (j >= n) {
                if (!c.closed) break;
                j = 0;
            }
            const CrossProfile pa = BandsAt(ci, c.samples[k].distance);
            const CrossProfile pb = BandsAt(ci, c.samples[j].distance);
            if (!pa.valid || !pb.valid) continue;
            const float innerA = pa.lateral[edgeIndex] + sign * strip.OffsetAt(c, c.samples[k].distance);
            const float innerB = pb.lateral[edgeIndex] + sign * strip.OffsetAt(c, c.samples[j].distance);
            const Vec3 a = OnSample(c.samples[k], innerA, pa.dh[edgeIndex]);
            const Vec3 b = OnSample(c.samples[k], innerA + sign * strip.thickness,
                                    pa.dh[edgeIndex]);
            const Vec3 cc = OnSample(c.samples[j], innerB, pb.dh[edgeIndex]);
            const Vec3 dd = OnSample(c.samples[j], innerB + sign * strip.thickness,
                                     pb.dh[edgeIndex]);
            const float endDist = (j == 0) ? c.length : c.samples[j].distance;
            const float arc = std::max(endDist - c.samples[k].distance, 0.f);
            // 车道 = (走廊, 墙要素, 侧别)：不同要素各合并各的，不跨要素。
            const bool continues = run.open && run.wall && run.corridor == ci &&
                                   run.band == strip.wall && run.slice == (strip.left ? 0 : 1) &&
                                   k == run.segment + 1;
            if (!continues) {
                closeRun(SlabLimit::None);
                beginRun(ci, strip.wall, strip.left ? 0 : 1, 1, strip.material, true, strip.height, k,
                         a, b, cc, dd, arc);
                continue;
            }
            const SlabLimit why = extendRun(cc, dd, arc);
            if (why == SlabLimit::None) {
                run.segment = k;
                continue;
            }
            closeRun(why);
            beginRun(ci, strip.wall, strip.left ? 0 : 1, 1, strip.material, true, strip.height, k, a, b,
                     cc, dd, arc);
        }
    }
    closeRun(SlabLimit::None);
}

}  // namespace apex
