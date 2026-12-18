module;
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

module rush.engine.track;

// 静态碰撞：横断面的每一格 → 静态斜盒，墙要素 → 竖直盒。与网格走同一份
// BandsAt，所以"看着是坡、开着是平的"不可能发生（docs/track-v4.md §4.2）。
//
// material.surface 决定物理行为类（road/grass/gravel/wall），friction/restitution
// 直接进 BodyDesc —— 构建器里没有硬编码常量。

namespace apex {

namespace {

const Vec3 kUp{0.f, 1.f, 0.f};
constexpr float kSlabHalfThickness = 0.35f;
// 斜盒是一块平面，四边形的双线性面在倾斜过渡处是扭转的。按横向把一格切成
// splits 块，让每块的扭转量小于 kSlabPlanarTwist —— 网格用同一个规则细分，
// 所以视觉、碰撞、BandsAt 三者的差就是这点细分误差。
constexpr float kSlabPlanarTwist = 0.005f;
constexpr int kMaxSlabSplits = 96;

Vec3 OnSample(const TrackSample& s, float lateral, float dh) {
    return s.position + s.right * lateral + kUp * dh;
}

// 一块多边形（3 或 4 个共面角点）→ 一个静态盒。`x` 是面内横向轴、`normal` 是
// 面法线（两者正交且已归一化），都由调用方从同一个四边形算好——三角面共用同一
// 组基底，拼出来才不会歪。
void EmitSlab(IPhysicsWorld& world, const Material& mat, const std::vector<Vec3>& corners) {
    if (corners.size() < 3) return;
    // corners[0] -> [1] 沿横向，[0] -> [2] 沿前进方向。
    const Vec3 lateralVec = corners[1] - corners[0];
    if (LengthSq(lateralVec) < 1e-6f) return;
    const Vec3 x = Normalize(lateralVec);
    Vec3 normal = Normalize(Cross(lateralVec, corners[2] - corners[0]));
    if (LengthSq(normal) < 1e-8f) normal = kUp;
    if (normal.y < 0.f) normal = -normal;
    const Vec3 z = Normalize(Cross(x, normal));
    if (LengthSq(z) < 1e-8f) return;

    Vec3 faceCenter{};
    for (const Vec3& c : corners) faceCenter += c;
    faceCenter = faceCenter / static_cast<float>(corners.size());

    float minX = 1e30f, maxX = -1e30f, minZ = 1e30f, maxZ = -1e30f;
    for (const Vec3& c : corners) {
        const Vec3 rel = c - faceCenter;
        minX = std::min(minX, Dot(rel, x));
        maxX = std::max(maxX, Dot(rel, x));
        minZ = std::min(minZ, Dot(rel, z));
        maxZ = std::max(maxZ, Dot(rel, z));
    }

    BodyDesc body;
    body.mass = 0.f;
    body.friction = mat.friction;
    body.restitution = mat.restitution;
    body.userData = SurfaceTag(static_cast<SurfaceType>(mat.surface));
    body.transform.position = faceCenter + x * (0.5f * (minX + maxX)) +
                              z * (0.5f * (minZ + maxZ)) - normal * kSlabHalfThickness;
    body.transform.rotation = QuatFromBasis(x, normal, z);
    body.halfExtents = {std::max(0.5f * (maxX - minX), 0.05f), kSlabHalfThickness,
                        std::max(0.5f * (maxZ - minZ), 0.05f)};
    (void)world.CreateBody(body);
}

// 墙：一块竖直盒。底面四角分别是内壁/外壁在相邻两个样品上的落点，向上长 height。
void EmitWallBody(IPhysicsWorld& world, const Material& mat, const Vec3& inA, const Vec3& outA,
                   const Vec3& inB, const Vec3& outB, float height) {
    const Vec3 thicknessVec = outA - inA;
    if (LengthSq(thicknessVec) < 1e-6f) return;
    const Vec3 midA = (inA + outA) * 0.5f;
    const Vec3 midB = (inB + outB) * 0.5f;
    const Vec3 along = midB - midA;
    const float length = Length(along);
    if (length < 1e-4f) return;

    const Vec3 x = Normalize(thicknessVec);
    const Vec3 y = Normalize(Cross(along / length, x));
    if (LengthSq(y) < 1e-8f) return;
    const Vec3 z = Normalize(Cross(x, y));
    if (LengthSq(z) < 1e-8f) return;

    BodyDesc body;
    body.mass = 0.f;
    body.friction = mat.friction;
    body.restitution = mat.restitution;
    body.userData = SurfaceTag(static_cast<SurfaceType>(mat.surface));
    body.transform.position = (midA + midB) * 0.5f + kUp * (0.5f * height);
    body.transform.rotation = QuatFromBasis(x, y, z);
    body.halfExtents = {std::max(0.5f * Length(thicknessVec), 0.05f), 0.5f * height,
                        std::max(0.5f * length, 0.05f)};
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
    if (auto id = world.CreateBody(ground)) bodyHandles_.push_back(*id);

    for (int ci = 0; ci < static_cast<int>(corridors_.size()); ++ci) {
        const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
        const size_t n = c.samples.size();
        if (n < 2) continue;
        CrossProfile prev = BandsAt(ci, c.samples[0].distance);
        for (size_t i = 0; i < n; ++i) {
            const size_t j = (i + 1 < n) ? i + 1 : (c.closed ? 0 : i);
            if (j == i) break;
            const CrossProfile cur = BandsAt(ci, c.samples[j].distance);
            if (!prev.valid || !cur.valid) {
                prev = cur;
                continue;
            }
            const TrackSample& s0 = c.samples[i];
            const TrackSample& s1 = c.samples[j];

            // 一格至少一个静态体：camber/倾角只有这样才能被斜盒表达出来。
            // 体数量（每样品 ~10 个）与合并是 V4-P1 的专题。
            for (int k = 0; k < kBandQuadCount; ++k) {
                const int mi = prev.material[ProfileQuadBand(k)];
                if (mi < 0 || static_cast<size_t>(mi) >= materials_.size()) continue;
                const Material& mat = materials_[static_cast<size_t>(mi)];

                const Vec3 a = OnSample(s0, prev.lateral[k], prev.dh[k]);
                const Vec3 b = OnSample(s0, prev.lateral[k + 1], prev.dh[k + 1]);
                const Vec3 cc = OnSample(s1, cur.lateral[k], cur.dh[k]);
                const Vec3 d = OnSample(s1, cur.lateral[k + 1], cur.dh[k + 1]);
                const Vec3 lateralVec = b - a;
                if (LengthSq(lateralVec) < 1e-6f) continue;

                // 扭转量 = 双线性面与平面的最大偏离的两倍。
                const float twist =
                    std::fabs(prev.dh[k] + cur.dh[k + 1] - prev.dh[k + 1] - cur.dh[k]);
                const int splits =
                    std::clamp(static_cast<int>(std::ceil(twist / kSlabPlanarTwist)), 1,
                               kMaxSlabSplits);
                for (int s = 0; s < splits; ++s) {
                    const float w0 = static_cast<float>(s) / static_cast<float>(splits);
                    const float w1 = static_cast<float>(s + 1) / static_cast<float>(splits);
                    const Vec3 p0 = a + lateralVec * w0;
                    const Vec3 p1 = a + lateralVec * w1;
                    const Vec3 q0 = cc + (d - cc) * w0;
                    const Vec3 q1 = cc + (d - cc) * w1;
                    EmitSlab(world, mat, {p0, p1, q0, q1});
                }
            }
            prev = cur;
        }
    }

    // 墙/护栏：与网格同一份 WallStrip，所以看到的墙和撞到的墙是同一个。
    for (const WallStrip& strip : wallStrips_) {
        const int ci = strip.corridor;
        const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
        const size_t n = c.samples.size();
        if (strip.material < 0 || static_cast<size_t>(strip.material) >= materials_.size()) {
            continue;
        }
        const Material& mat = materials_[static_cast<size_t>(strip.material)];
        const int edgeIndex = strip.left ? 0 : kBandBoundaryCount - 1;
        const float sign = strip.left ? -1.f : 1.f;
        for (size_t k = strip.firstSegment; k <= strip.lastSegment && k < n; ++k) {
            size_t j = k + 1;
            if (j >= n) {
                if (!c.closed) break;
                j = 0;
            }
            const CrossProfile a = BandsAt(ci, c.samples[k].distance);
            const CrossProfile b = BandsAt(ci, c.samples[j].distance);
            if (!a.valid || !b.valid) continue;
            const float innerA = a.lateral[edgeIndex] + sign * strip.offset;
            const float innerB = b.lateral[edgeIndex] + sign * strip.offset;
            EmitWallBody(world, mat,
                         OnSample(c.samples[k], innerA, a.dh[edgeIndex]),
                         OnSample(c.samples[k], innerA + sign * strip.thickness,
                                  a.dh[edgeIndex]),
                         OnSample(c.samples[j], innerB, b.dh[edgeIndex]),
                         OnSample(c.samples[j], innerB + sign * strip.thickness,
                                  b.dh[edgeIndex]),
                         strip.height);
        }
    }
}

}  // namespace apex
