module;
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

module rush.engine.track;

// 静态碰撞：剖面段 → 静态斜盒。与网格走同一份 ProfileAt 数据（AlignProfiles），
// 所以"看着是坡、开着是平的"不可能发生。
//
// material.surface 决定物理行为类（road/grass/gravel/wall），friction/restitution
// 直接进 BodyDesc —— v2 里散落在构建器的硬编码常量不再存在。

namespace apex {

namespace {

const Vec3 kUp{0.f, 1.f, 0.f};
constexpr float kSlabHalfThickness = 0.35f;
constexpr float kWallHalfHeight = 0.6f;
// 斜盒是一块平面，四边形的双线性面在倾斜过渡处是扭转的。按横向把一段切成
// splits 块，让每块的扭转量小于 kSlabPlanarTwist —— 网格用同一个规则细分，
// 所以视觉、碰撞、ProfileAt 三者的差就是这点细分误差。
constexpr float kSlabPlanarTwist = 0.005f;
constexpr int kMaxSlabSplits = 96;

Vec3 OnSample(const TrackSample& s, float lateral, float dh) {
    return s.position + s.right * lateral + kUp * dh;
}

// 一块多边形（3 或 4 个共面角点）→ 一个静态盒。`x` 是面内横向轴、`normal` 是
// 面法线（两者正交且已归一化），都由调用方从同一个四边形算好——三角面共用同一
// 组基底，拼出来才不会歪。
void EmitSlab(IPhysicsWorld& world, const Material& mat, const std::vector<Vec3>& corners,
              bool vertical) {
    if (corners.size() < 3) return;
    // corners[0] -> [1] 沿横向，[0] -> [2] 沿前进方向。
    const Vec3 lateralVec = corners[1] - corners[0];
    if (LengthSq(lateralVec) < 1e-6f) return;
    Vec3 x = Normalize(lateralVec);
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

    if (vertical) {
        // 护栏：剖面里那一段横跨就是墙的厚度，竖直挤出到墙高。
        body.transform.position = faceCenter + kUp * kWallHalfHeight;
        body.transform.rotation = QuatFromBasis(x, kUp, Normalize(Cross(x, kUp)));
        body.halfExtents = {std::max(0.5f * (maxX - minX), 0.05f), kWallHalfHeight,
                            std::max(0.5f * (maxZ - minZ), 0.05f)};
    } else {
        body.transform.position = faceCenter + x * (0.5f * (minX + maxX)) +
                                  z * (0.5f * (minZ + maxZ)) - normal * kSlabHalfThickness;
        body.transform.rotation = QuatFromBasis(x, normal, z);
        body.halfExtents = {std::max(0.5f * (maxX - minX), 0.05f), kSlabHalfThickness,
                            std::max(0.5f * (maxZ - minZ), 0.05f)};
    }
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
            if (s.section < 0 || static_cast<size_t>(s.section) >= sections_.size()) continue;
            for (const ProfilePoint& point : sections_[static_cast<size_t>(s.section)].points) {
                floorY = std::min(floorY, s.position.y + point.dh);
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
        for (size_t i = 0; i < n; ++i) {
            const size_t j = (i + 1 < n) ? i + 1 : (c.closed ? 0 : i);
            if (j == i) continue;
            const AlignedProfile p = AlignProfiles(ci, i);
            if (!p.valid) continue;
            const TrackSample& s0 = c.samples[i];
            const TrackSample& s1 = c.samples[j];

            // 一个剖面段至少一个静态体：camber/倾角只有这样才能被斜盒表达出来。
            // 体数量（每样品 ~12 个）与 raycast 成本是 P1 的专题。
            for (size_t k = 0; k + 1 < p.l.size(); ++k) {
                const int mi = p.material[k];
                if (mi < 0 || static_cast<size_t>(mi) >= materials_.size()) continue;
                const Material& mat = materials_[static_cast<size_t>(mi)];

                const Vec3 a = OnSample(s0, p.latA[k], p.dhA[k]);
                const Vec3 b = OnSample(s0, p.latA[k + 1], p.dhA[k + 1]);
                const Vec3 cc = OnSample(s1, p.latB[k], p.dhB[k]);
                const Vec3 d = OnSample(s1, p.latB[k + 1], p.dhB[k + 1]);
                const Vec3 lateralVec = b - a;
                if (LengthSq(lateralVec) < 1e-6f) continue;

                if (mat.surface == SurfaceClass::Wall) {
                    EmitSlab(world, mat, {a, b, cc, d}, true);
                    continue;
                }

                // 扭转量 = 双线性面与平面的最大偏离的两倍。
                const float twist = std::fabs(p.dhA[k] + p.dhB[k + 1] - p.dhA[k + 1] - p.dhB[k]);
                const int splits =
                    std::clamp(static_cast<int>(std::ceil(twist / kSlabPlanarTwist)), 1,
                               kMaxSlabSplits);
                for (int s = 0; s < splits; ++s) {
                    const float u0 = static_cast<float>(s) / static_cast<float>(splits);
                    const float u1 = static_cast<float>(s + 1) / static_cast<float>(splits);
                    const Vec3 p0 = a + lateralVec * u0;
                    const Vec3 p1 = a + lateralVec * u1;
                    const Vec3 q0 = cc + (d - cc) * u0;
                    const Vec3 q1 = cc + (d - cc) * u1;
                    EmitSlab(world, mat, {p0, p1, q0, q1}, false);
                }
            }
        }
    }
}

}  // namespace apex
