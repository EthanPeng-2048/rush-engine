module;
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <vector>

module rush.engine.track;

// 静态碰撞（docs/track-surface-rework.md §3.2 (c)）：
//
//   1) 安全平面 —— 几何出 bug 时兜住车，不是"正常的下限"（§3.6）
//   2) **一整张三角网格** —— cells_ 的顶点原样交给后端，行驶面只有这一个静态体
//   3) 墙 / 护栏 —— 逐段的竖直盒（它们是障碍物，不是行驶面）
//
// 为什么行驶面不是盒子（哪怕一格一个盒）：盒顶面是平面，而四边形的四个角一般
// 不共面，所以任何盒子表示在格与格之间都留高度跳变——格子切得再小也只是把折角
// 变小，never-again AP-02 的判据是"接缝高度跳变恒等于 0"，只有共享顶点的三角形
// 能满足。同一批顶点也同时是渲染用的顶点，所以"看到的曲面"和"踩到的曲面"是同一
// 份数据（AP-01）。
//
// material.surface 决定物理行为类（road/grass/gravel/wall），friction/restitution
// 随材质进网格材质的表（后端的每个材质一条），构建器里没有硬编码常量。

namespace apex {

namespace {

const Vec3 kUp{0.f, 1.f, 0.f};

// 出赛道地面网格的采样间距，米。定档依据是 `ground: follows the analytic terrain`
// 那条门禁的 5 cm 预算（推导写在 main.cpp 里）：2 m 在两张图上最大偏离 2.3 / 4.4 cm，
// 而且仍然**比玩家真正看到的那张 10 m 视觉地形网格更贴解析面**。再密一档只是把
// test_circuit 推到 76 万三角形去换几毫米——分辨率按误差预算定，不按"越小越好"。
constexpr float kGroundMeshStep = 2.f;

Vec3 OnSample(const TrackSample& s, float lateral, float dh) {
    return s.position + s.right * lateral + kUp * dh;
}

// 墙的盒：footprint 四角 → 朝向、顶面中心与尺寸。
//
// 顶面取四条边中点那张"平均面"（四个角各自只吃一半扭转）。墙的 footprint 每个
// 段都要重新求一次，没有跨段合并——墙是障碍物，不是行驶面，形状对不对由驾驶者
// 从侧面判断，不需要用合并去省静态体数量。
struct BoxFrame {
    Vec3 x{1.f, 0.f, 0.f};
    Vec3 n{0.f, 1.f, 0.f};
    Vec3 z{0.f, 0.f, 1.f};
    Vec3 topCenter{};
    float halfX = 0.02f;
    float halfZ = 0.02f;
    bool valid = false;
};

BoxFrame FrameOf(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    BoxFrame f;
    const Vec3 midStart = (a + b) * 0.5f;
    const Vec3 midEnd = (c + d) * 0.5f;
    const Vec3 along = midEnd - midStart;
    const float span = Length(along);
    if (span < 1e-4f) return f;
    f.z = along / span;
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
    float minDot = 1e30f, maxDot = -1e30f;
    float minX = 1e30f, maxX = -1e30f, minZ = 1e30f, maxZ = -1e30f;
    const Vec3 corners[4] = {a, b, c, d};
    for (const Vec3& p : corners) {
        const float alongN = Dot(p, f.n);
        minDot = std::min(minDot, alongN);
        maxDot = std::max(maxDot, alongN);
        const Vec3 rel = p - center;
        minX = std::min(minX, Dot(rel, f.x));
        maxX = std::max(maxX, Dot(rel, f.x));
        minZ = std::min(minZ, Dot(rel, f.z));
        maxZ = std::max(maxZ, Dot(rel, f.z));
    }
    const float offset = 0.5f * (minDot + maxDot);
    f.topCenter = center + f.n * (offset - Dot(center, f.n)) + f.x * (0.5f * (minX + maxX)) +
                  f.z * (0.5f * (minZ + maxZ));
    f.halfX = std::max(0.5f * (maxX - minX), 0.02f);
    f.halfZ = std::max(0.5f * (maxZ - minZ), 0.02f);
    f.valid = true;
    return f;
}

// 墙：同一副朝向，但盒子从 footprint **往上**长 height（底面压在路面外沿上）。
// 返回 false = CreateBody 失败（物理堆耗尽等）——调用方汇总上报，不许静默丢墙。
bool EmitWall(IPhysicsWorld& world, const Material& mat, const BoxFrame& f, float height) {
    if (!f.valid) return true;
    const float h = std::max(height, 0.05f);
    BodyDesc body;
    body.mass = 0.f;
    body.friction = mat.friction;
    body.restitution = mat.restitution;
    body.userData = SurfaceTag(static_cast<SurfaceType>(mat.surface));
    body.transform.position = f.topCenter + f.n * (0.5f * h);
    body.transform.rotation = QuatFromBasis(f.x, f.n, f.z);
    body.halfExtents = {f.halfX, 0.5f * h, f.halfZ};
    auto id = world.CreateBody(body);
    if (!id) return false;
    return true;
}

}  // namespace

void Track::BuildCollision(const MapData& map, IPhysicsWorld& world) {
    // Safety plane below the whole scene so a car that somehow escapes the
    // barriers never falls forever. It must clear the LOWEST track surface, not
    // just the lowest terrain post: a banked section dips below the centerline
    // (Shanghai's 8° spiral drops 1.15 m) and a plane placed off the terrain
    // alone ends up *above* the inside of the banking — the suspension rays then
    // hit the safety plane and the car drives on a floor 0.5 m below the road.
    //
    // It is a BUG NET, not a lower bound: docs/track-surface-rework.md §3.6 and
    // the `ride: no probe ever reaches the safety plane` gate treat any contact
    // with it as a geometry defect.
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

    // ---- 1) 行驶面：一整张三角网格 ----
    //
    // 顶点就是 cells_ 的四角，三角形就是渲染器发的那两个（绕序也一致）。碰撞体
    // 数量与格子数无关：后端内部按三角形建 BVH，broadphase 只看到一个静态体。
    {
        SurfaceMeshDesc surface;
        surface.materials.resize(materials_.size());
        for (size_t i = 0; i < materials_.size(); ++i) {
            surface.materials[i].friction = materials_[i].friction;
            surface.materials[i].restitution = materials_[i].restitution;
            surface.materials[i].surface = static_cast<SurfaceType>(materials_[i].surface);
        }
        surface.triangles.reserve(cells_.size() * 2);
        for (const TrackCell& cell : cells_) {
            if (cell.material < 0 ||
                static_cast<size_t>(cell.material) >= materials_.size()) {
                continue;
            }
            // 绕序与 PushQuadN 完全一致：(a, c, b) 与 (b, c, d)。
            SurfaceTriangle first;
            first.a = cell.corner[0];
            first.b = cell.corner[2];
            first.c = cell.corner[1];
            first.material = cell.material;
            SurfaceTriangle second;
            second.a = cell.corner[1];
            second.b = cell.corner[2];
            second.c = cell.corner[3];
            second.material = cell.material;
            if (Cross(first.b - first.a, first.c - first.a).y < 0.f) std::swap(first.b, first.c);
            surface.triangles.push_back(first);
            if (Cross(second.b - second.a, second.c - second.a).y < 0.f) std::swap(second.b, second.c);
            surface.triangles.push_back(second);
        }
        surfaceMeshTriangles_ = static_cast<int>(surface.triangles.size());
        if (!surface.triangles.empty()) {
            surfaceMeshAccepted_ = world.AddSurfaceMesh(surface);
        }
    }

    // ---- 2) 出赛道的地面：同一张表面函数的加密三角化 ----
    //
    // 在这之前，路面以外**没有任何碰撞体**：车一出赛道，四个轮子的射线全部打空，
    // 车掉进 floorY-2.5 那张安全平面（还看得见"地面"在脚下几米）。安全平面是给
    // 几何 bug 兜底的 bug 网（§3.6），不是"正常的下界"；出赛道必须有真地面。
    //
    // 这张网格**不是第二份表面**：高度全读 TerrainHeightAt（= 渲染地形网格读的
    // 同一个函数），只是采样更密。它不需要和路面网格接缝对齐——它本来就压在路面
    // 之下（平台以内是小 20 cm 的薄壳），是兜底层。
    {
        SurfaceMeshDesc ground;
        ground.materials.resize(1);
        // 出赛道的物理行为：地表材质表里有 grass 就用它的参数，没有就给一组
        // 砂土级别的默认值。**不硬编码成沥青**——草地/砂石和沥青的差别正是
        // 车手跑宽了以后应该立刻感觉到的东西。
        float groundFriction = 0.55f;
        float groundRestitution = 0.05f;
        for (const Material& m : materials_) {
            if (m.surface == SurfaceClass::Grass) {
                groundFriction = m.friction;
                groundRestitution = m.restitution;
                break;
            }
        }
        ground.materials[0].friction = groundFriction;
        ground.materials[0].restitution = groundRestitution;
        ground.materials[0].surface = SurfaceType::Grass;

        // 覆盖范围：所有走廊样品的包围盒 + 一圈余量。车能去的地方就在这里面；
        // 更远的地方仍然有安全平面兜着（再远已经不是比赛场地了）。
        float minX = 1e30f, maxX = -1e30f, minZ = 1e30f, maxZ = -1e30f;
        for (const TrackCorridor& c : corridors_) {
            for (const TrackSample& s : c.samples) {
                minX = std::min(minX, s.position.x);
                maxX = std::max(maxX, s.position.x);
                minZ = std::min(minZ, s.position.z);
                maxZ = std::max(maxZ, s.position.z);
            }
        }
        if (maxX > minX && maxZ > minZ) {
            const float kMargin = 40.f;
            minX -= kMargin;
            maxX += kMargin;
            minZ -= kMargin;
            maxZ += kMargin;
            // 网格对齐到世界整格：重烧地图时同一片地形拿到同一批顶点，碰撞面的
            // 小台阶不会随包围盒的小数位抖动。
            const int ix0 = static_cast<int>(std::floor(minX / kGroundMeshStep));
            const int ix1 = static_cast<int>(std::ceil(maxX / kGroundMeshStep));
            const int iz0 = static_cast<int>(std::floor(minZ / kGroundMeshStep));
            const int iz1 = static_cast<int>(std::ceil(maxZ / kGroundMeshStep));
            groundMeshQuads_ = 0;
            ground.triangles.reserve(static_cast<size_t>((ix1 - ix0) * (iz1 - iz0)) * 2);
            // 先把整张高度场求出来（顶点复用：一个顶点只问一次地形函数，不是每个
            // 格子问四次）。TerrainHeightAt 走桶索引，单次是几十条候选。
            std::vector<float> heights(static_cast<size_t>(ix1 - ix0 + 1) *
                                       static_cast<size_t>(iz1 - iz0 + 1));
            const size_t stride = static_cast<size_t>(ix1 - ix0 + 1);
            for (int iz = iz0; iz <= iz1; ++iz) {
                for (int ix = ix0; ix <= ix1; ++ix) {
                    const float x = static_cast<float>(ix) * kGroundMeshStep;
                    const float z = static_cast<float>(iz) * kGroundMeshStep;
                    heights[static_cast<size_t>(iz - iz0) * stride +
                            static_cast<size_t>(ix - ix0)] = TerrainHeightAt(x, z);
                }
            }
            auto at = [&](int ix, int iz) {
                return Vec3{static_cast<float>(ix) * kGroundMeshStep,
                            heights[static_cast<size_t>(iz - iz0) * stride +
                                    static_cast<size_t>(ix - ix0)],
                            static_cast<float>(iz) * kGroundMeshStep};
            };
            for (int iz = iz0; iz < iz1; ++iz) {
                for (int ix = ix0; ix < ix1; ++ix) {
                    const Vec3 a = at(ix, iz);
                    const Vec3 b = at(ix + 1, iz);
                    const Vec3 c = at(ix, iz + 1);
                    const Vec3 d = at(ix + 1, iz + 1);
                    // 绕序与行驶面一致（a,c,b）与（b,c,d）：法线朝上。
                    SurfaceTriangle t0;
                    t0.a = a;
                    t0.b = c;
                    t0.c = b;
                    t0.material = 0;
                    SurfaceTriangle t1;
                    t1.a = b;
                    t1.b = c;
                    t1.c = d;
                    t1.material = 0;
                    if (Cross(t0.b - t0.a, t0.c - t0.a).y < 0.f) std::swap(t0.b, t0.c);
                    ground.triangles.push_back(t0);
                    if (Cross(t1.b - t1.a, t1.c - t1.a).y < 0.f) std::swap(t1.b, t1.c);
                    ground.triangles.push_back(t1);
                    ++groundMeshQuads_;
                }
            }
            if (!ground.triangles.empty()) {
                groundMeshAccepted_ = world.AddSurfaceMesh(ground);
                groundMeshTriangles_ = static_cast<int>(ground.triangles.size());
            }
        }
    }

    // ---- 3) 墙/护栏：与网格同一份 WallStrip，逐段一个竖直盒 ----
    int wallBodyFailures = 0;
    for (const WallStrip& strip : wallStrips_) {
        const int ci = strip.corridor;
        if (ci < 0 || static_cast<size_t>(ci) >= corridors_.size()) continue;
        if (strip.material < 0 || static_cast<size_t>(strip.material) >= materials_.size()) {
            continue;
        }
        const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
        const size_t n = c.samples.size();
        const int edgeIndex = !strip.left ? 0 : kBandBoundaryCount - 1;
        const float sign = !strip.left ? -1.f : 1.f;
        const Material& mat = materials_[static_cast<size_t>(strip.material)];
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
            const Vec3 b = OnSample(c.samples[k], innerA + sign * strip.thickness, pa.dh[edgeIndex]);
            const Vec3 cc = OnSample(c.samples[j], innerB, pb.dh[edgeIndex]);
            const Vec3 dd = OnSample(c.samples[j], innerB + sign * strip.thickness, pb.dh[edgeIndex]);
            if (!EmitWall(world, mat, FrameOf(a, b, cc, dd), strip.height)) ++wallBodyFailures;
        }
    }
    if (wallBodyFailures > 0) {
        std::fprintf(stderr,
                     "[collision] FAIL: %d wall bodies could not be created "
                     "(physics heap exhausted?)\n",
                     wallBodyFailures);
    }
}

}  // namespace apex
