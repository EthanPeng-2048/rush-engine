module;
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>
#include <exstl/errors.hpp>

export module rush.engine.physics;

import rush.engine.core;
import rush.engine.render;
import rush.engine.events;

export namespace apex {


using BodyHandle = uint32_t;
constexpr BodyHandle kInvalidBody = 0;

// One-shot chassis state fetch: the vehicle hot path reads transform +
// velocities every substep — three separate getters would cost three handle
// lookups per substep. Invalid handles yield a default snapshot (compat).
struct ChassisSnapshot {
    Transform transform;
    Vec3 linearVelocity;
    Vec3 angularVelocity;
};

// Convention for BodyDesc.userData on track surfaces: the pointer carries a
// SurfaceClass value cast through uintptr_t — never a real pointer. Ray hits
// and contact events report it back so the vehicle can pick grip / damage per
// surface without coordinate hacks.
//
// The enum lives in rush.engine.core: the same value is the surface field of
// a map Material (docs/track-v3.md §3), so physics and map data must not each
// own a copy of it.
using SurfaceType = SurfaceClass;

inline void* SurfaceTag(SurfaceType type) {
    return reinterpret_cast<void*>(static_cast<uintptr_t>(type));
}

inline SurfaceType SurfaceFromTag(const void* tag) {
    return static_cast<SurfaceType>(reinterpret_cast<uintptr_t>(tag));
}

struct ShapeDesc {
    Transform localTransform;      // pose relative to the body
    Vec3 halfExtents{0.5f, 0.5f, 0.5f};
    int partTag = -1;              // part label (CarPart value), -1 = none.
                                   // Type-safe: CarPart 0 must not collide
                                   // with "no tag" (void* 0 == nullptr).
    void* userData = nullptr;      // arbitrary payload (unused by vehicles)
    float friction = 0.f;          // 0 = inherit body friction
};

struct BodyDesc {
    Transform transform;
    Vec3 halfExtents{0.5f, 0.5f, 0.5f};
    float mass = 0.f;          // 0 => static
    float friction = 0.4f;
    float restitution = 0.1f;
    float linearDamping = 0.f;
    float angularDamping = 0.05f;
    bool allowSleep = false;   // vehicles must never sleep
    void* userData = nullptr;
    // Multi-shape (composite rigid body): empty = legacy single box
    // (halfExtents). Non-empty backends place every shape on the body and
    // derive mass/inertia from density * sum of volumes.
    std::vector<ShapeDesc> shapes;
    // Explicit centre-of-mass OFFSET in body-local space, added to the shape
    // centroid the backend derives from the boxes. Zero keeps the centroid
    // exactly — what a static prop or a symmetric box layout wants. A car gives
    // its static weight distribution here instead of moving collision boxes:
    // the mass-centre offset is the only thing that determines how much of the
    // weight sits on each axle (moments about the centre of mass).
    Vec3 localCenterOffset{};
};

struct RayHit {
    bool hit = false;
    BodyHandle body = kInvalidBody;
    Vec3 point;
    Vec3 normal;
    float fraction = 0.f;      // 0..1 along the ray
    void* userData = nullptr;
    // Coulomb mu of the hit surface (from the hit body/shape). 0 when miss.
    float friction = 0.f;
};

// ---- 轮子探针的接触 ---------------------------------------------------------
//
// 与 RayHit 的区别不是"多了个形状"，是语义：RayHit 描述"射线第一个打到的面"，
// WheelContact 描述"球体陷进地面多深"。悬挂要的是后者（压缩量 = 穿透量），
// 而射线只能靠"命中距离 - 轮半径"反推，反推的两端各带一个假设（起点在轮心、
// 路面在正下方）。
struct WheelContact {
    bool hit = false;
    BodyHandle body = kInvalidBody;
    Vec3 point;          // 碰撞面上的接触点（球心正下方那个点）
    Vec3 normal;         // 碰撞面法线（单位、朝外）
    float depth = 0.f;   // 穿透深度 [m]，>= 0
    void* userData = nullptr;   // 表面类标签（与 RayHit 同一套）
    float friction = 0.f;
};

// ---- 静态三角网格碰撞面（docs/track-surface-rework.md §3.2 (c)）------------
//
// 一张曲面只有一份几何：这个网格的顶点就是渲染用的那批顶点，后端**不许**再
// 细分、合并、抽稀或膨胀（never-again AP-01/AP-02）。后端把它当静态几何收进来，
// 射线与接触都从同一批三角形出发。
//
// 为什么不是"每格一个盒"或"合并成长条盒"：盒顶面是平面、四边形四角一般不共面，
// 所以任何盒子表示在接缝上都有高度跳变——折角只是更小，问题还在。共享顶点的
// 三角形能让接缝的高度跳变恒等于 0。
struct SurfaceTriangle {
    Vec3 a, b, c;      // 世界坐标；绕序与渲染网格一致（法线朝上）
    int material = 0;  // SurfaceMeshDesc::materials 的下标
};

struct SurfaceMeshDesc {
    // 每个材质一条：Coulomb mu、恢复系数、以及射线命中/接触事件上报的表面类。
    struct Material {
        float friction = 0.4f;
        float restitution = 0.f;
        SurfaceType surface = SurfaceType::None;
    };

    std::vector<SurfaceTriangle> triangles;
    std::vector<Material> materials;
};

// Contact reported for damage mapping. `localPointA/B` are contact points in
// each body's local space so the game layer can map them to car parts.
// `impactSpeed` is the CLOSING speed along worldNormal (relative velocity at
// the contact point projected on the normal) — resting/scraping contacts
// report ~0 even at 250 km/h, real crashes report their approach speed.
struct ContactEvent {
    BodyHandle bodyA = kInvalidBody;
    BodyHandle bodyB = kInvalidBody;
    Vec3 worldPoint;
    Vec3 worldNormal;          // from A toward B
    float impactSpeed = 0.f;
    void* userDataA = nullptr;
    void* userDataB = nullptr;
    // Shape tags of the boxes involved (partA belongs to bodyA's box,
    // partB to bodyB's). -1 = unknown (legacy single-box / nudge backend).
    int partA = -1, partB = -1;
};

// Generic Coulomb mix — same geometric-mean rule as q3/rpc/nudge contact
// solvers. Used as the compatibility path when a backend lacks a native mix.
inline float MixFriction(float a, float b) {
    const float ua = a > 0.f ? a : 0.f;
    const float ub = b > 0.f ? b : 0.f;
    return std::sqrt(ua * ub);
}

// Which contact-friction / raycast extras the backend implements natively.
// Compat (non-native) paths still work but may only affect queries, not the
// contact solver (e.g. nudge has no runtime body-friction setter).
enum class PhysicsCapability : uint32_t {
    None = 0,
    NativeSetFriction = 1u << 0,       // SetFriction feeds the solver
    NativeRaycastFriction = 1u << 1,   // Raycast.friction from native shapes
    NativeContactFriction = 1u << 2,   // GetContactFriction uses native mix
};

inline PhysicsCapability operator|(PhysicsCapability a, PhysicsCapability b) {
    return static_cast<PhysicsCapability>(static_cast<uint32_t>(a) |
                                          static_cast<uint32_t>(b));
}
inline bool HasCapability(PhysicsCapability set, PhysicsCapability flag) {
    return (static_cast<uint32_t>(set) & static_cast<uint32_t>(flag)) != 0;
}

// Unified physics/collision interface. The vehicle model drives the world
// through this interface only, so the backend can be swapped (CCD, convex
// hulls) without touching gameplay code.
//
// Error contract (rush::Result = exstl::Result, no exceptions):
//  - Fallible body ops return Result; invalid handles are errors on RPC
//    (EX_FAIL). Raycast miss is not an error (RayHit.hit == false).
//  - Hot-path callers should use value_or / discard Result<void>; creation
//    paths may inspect the error. L1 physics cores stay assert/bool only —
//    Result lives in this L2 interface, not inside rpc*.
class IPhysicsWorld {
public:
    virtual ~IPhysicsWorld() = default;

    virtual void SetGravity(const Vec3& gravity) = 0;
    virtual void Step(float dt) = 0;

    [[nodiscard]] virtual rush::Result<BodyHandle> CreateBody(const BodyDesc& desc) = 0;
    [[nodiscard]] virtual rush::Result<void> DestroyBody(BodyHandle body) = 0;

    // 加入一张静态三角网格碰撞面。成功时返回 true：此后射线与接触都由这张网格
    // 提供，调用方不再需要（也不许）为同一张曲面建盒子。
    // 返回 false = 该后端没有网格支持。默认实现返回 false，而不是让每个适配器
    // 各写一遍"我做不到"；RPC 覆盖它并返回 true（docs/track-surface-rework.md
    // §3.2 c）。
    virtual bool AddSurfaceMesh(const SurfaceMeshDesc& mesh) {
        (void)mesh;
        return false;
    }

    [[nodiscard]] virtual rush::Result<Transform> GetTransform(BodyHandle body) const = 0;
    [[nodiscard]] virtual rush::Result<void> SetTransform(BodyHandle body,
                                                          const Transform& transform) = 0;

    [[nodiscard]] virtual rush::Result<Vec3> GetLinearVelocity(BodyHandle body) const = 0;
    [[nodiscard]] virtual rush::Result<Vec3> GetAngularVelocity(BodyHandle body) const = 0;
    [[nodiscard]] virtual rush::Result<void> SetLinearVelocity(BodyHandle body,
                                                               const Vec3& velocity) = 0;
    [[nodiscard]] virtual rush::Result<void> SetAngularVelocity(BodyHandle body,
                                                                const Vec3& velocity) = 0;
    [[nodiscard]] virtual rush::Result<Vec3> GetVelocityAtPoint(BodyHandle body,
                                                                const Vec3& worldPoint) const = 0;

    // Batch fetch for the per-substep vehicle hot path (transform + linear +
    // angular velocity in one backend round-trip instead of three lookups).
    [[nodiscard]] virtual rush::Result<ChassisSnapshot> FetchChassis(BodyHandle body) const = 0;

    [[nodiscard]] virtual rush::Result<void> ApplyForce(BodyHandle body, const Vec3& force,
                                                        const Vec3& worldPoint) = 0;
    [[nodiscard]] virtual rush::Result<void> ApplyImpulse(BodyHandle body, const Vec3& impulse,
                                                          const Vec3& worldPoint) = 0;
    [[nodiscard]] virtual rush::Result<void> ApplyTorque(BodyHandle body, const Vec3& torque) = 0;

    // Raycast against all bodies. `ignore` skips one body (usually the caster).
    // On hit, friction is the surface Coulomb mu (native when supported).
    // Miss is not an error — returns RayHit{hit=false}.
    virtual RayHit Raycast(const Vec3& origin, const Vec3& direction, float maxDistance,
                           BodyHandle ignore = kInvalidBody) const = 0;

    // Contacts from the most recent Step(). Used for damage part mapping.
    virtual std::vector<ContactEvent> DrainContacts() = 0;

    // --- 轮子探针（docs/track-surface-rework.md §3.4 / §6 R3）---------------
    //
    // 一个球体与碰撞世界的最深接触。悬挂读这个，不读射线：
    //  - 射线没有宽度，压在路肩/板边上一半悬空时有它看不到的东西；球有。
    //  - 射线的起点落在碰撞体里时没有入口点也没有可信法线（"buried"），
    //    球体只是"穿透更深"，同一个量继续有效——没有第二种状态要特判。
    //  - 球心的位置只由车体位姿决定，所以它是**纯函数**：不会因为上一子步的
    //    状态而闪烁，回滚重放逐位一致。
    //
    // `depth` 是穿透深度（>0）。悬挂把它当压缩量用：探针球放在**全伸展**位置，
    // 穿透多少就是压缩多少——这也是为什么不需要再从射线长度反推行程。
    //
    // 纯虚：给它一个"返回未命中"的默认实现，漏实现就是四轮永远腾空、车直接穿地，
    // 而且编译器和测试都不会响（只有真机上"车掉下去"）。
    virtual WheelContact ProbeWheel(const Vec3& center, float radius,
                                    BodyHandle ignore = kInvalidBody) const = 0;

    // Optional parallel island solving (RPC backend). Bit-identical numerics
    // to serial — only execution order changes. Default off: deterministic
    // paths (drive-test) never enable it. Other backends ignore the call.
    virtual void SetParallelIslands(bool enabled) { (void)enabled; }

    // Per-stage cost, for benchmarks and tuning. Reported as MEANS over every
    // Step() since construction (a quiet final substep would otherwise fake a
    // zero report); peaks are reported separately. Backends that do not
    // instrument themselves leave the default (steps == 0), which callers must
    // read as "not available", never as "free".
    struct StageStats {
        double broadphaseMs = 0.0;   // proxy sync + pair generation
        double narrowphaseMs = 0.0;  // contact manifold generation
        double islandBuildMs = 0.0;  // island graph + solver setup
        double solveMs = 0.0;        // constraint iterations
        double proxyMs = 0.0;        // per-shape AABB + index updates
        double syncMs = 0.0;         // whole SyncAndFind (proxy + pairs + clears)
        double pairMs = 0.0;         // pair generation (queries + sort + contacts)
        double forceMs = 0.0;        // clearing per-body force accumulators
        double stepMs = 0.0;         // whole backend Step() (closes the accounting)
        double wrapMs = 0.0;         // adapter work around Step(): force push + events
        int movedProxies = 0;        // peak shape proxies re-queried per step
        int pairsProduced = 0;       // peak candidate pairs per step
        int newContacts = 0;         // peak constraints created in one step
        int deferredPairs = 0;       // peak pairs queued by the new-contact budget
        // Worst single step per stage (means hide the hitch that the player
        // actually feels: a pile-up is a burst, not a steady state).
        struct Peak {
            double stepMs = 0.0;
            double proxyMs = 0.0;
            double pairMs = 0.0;
            double narrowphaseMs = 0.0;
            double islandBuildMs = 0.0;
            double solveMs = 0.0;
            double forceMs = 0.0;
            double syncMs = 0.0;
            int contacts = 0;
            int pairsProduced = 0;
            int movedProxies = 0;
            int newContacts = 0;
            int deferredPairs = 0;
        } peak;
        int contacts = 0;            // peak live contacts
        int contactPoints = 0;       // peak contact points
        int islands = 0;             // peak island count
        int gridCells = 0;           // static ray-grid cells (0 = no grid)
        long steps = 0;              // samples behind the means (0 = no data)
    };
    virtual void ReadStageStats(StageStats& out) const { (void)out; }
    // Drop accumulated stage means (bench warm-up → measured window).
    virtual void ResetStageStats() {}
    // Toggle the per-stage timers above (off by default: they cost clock reads).
    virtual void SetDiagnostics(bool on) { (void)on; }

    // --- Contact friction / extended raycast ------------------------------
    // RPC forwards these straight to rush-physics-core. A backend that cannot
    // expose the data uses the generic path (MixFriction / BodyDesc cache).
    // See Capabilities().

    [[nodiscard]] virtual PhysicsCapability Capabilities() const = 0;

    // Coulomb mu stored on the body (first shape / body default).
    [[nodiscard]] virtual rush::Result<float> GetFriction(BodyHandle body) const = 0;

    // Runtime mu update. Native backends write through to the solver shapes;
    // compat backends may only update query-visible state (see Capabilities).
    [[nodiscard]] virtual rush::Result<void> SetFriction(BodyHandle body, float friction) = 0;

    // Effective contact mu for a pair (native mix or MixFriction fallback).
    [[nodiscard]] virtual rush::Result<float> GetContactFriction(BodyHandle a,
                                                                 BodyHandle b) const = 0;
};




// Rush Physics Core — first-party fork of qu3e (symbols rpc*), and the ONLY
// collision backend (docs/track-surface-rework.md §4.1: qu3e and nudge were
// removed rather than upgraded — neither can express a triangle-mesh surface
// and nudge’s convex-hull capability never paid for its runtime cost).
// Vehicle dynamics stay on the shared Vehicle API in L2 and never move into
// rush-physics-core (see third_party/rush-physics-core/vehicle/README.md).
// Contact friction / raycast extras forward straight to rpc* native data.
// Unlike the compat adapters it replaces, RPC reports invalid handles and
// bad BodyDesc fields as rush::Result errors (EX_FAIL).
class RushPhysicsCore final : public IPhysicsWorld {
public:
    // stepDt: rpcScene advances this fixed dt on every Step() — pass the
    // game's physics rate ([physics] hz) so the setting is real.
    explicit RushPhysicsCore(float stepDt = 1.f / 240.f);
    ~RushPhysicsCore() override;
    void SetGravity(const Vec3& gravity) override;
    void Step(float dt) override;

    rush::Result<BodyHandle> CreateBody(const BodyDesc& desc) override;
    rush::Result<void> DestroyBody(BodyHandle body) override;
    // 静态三角网格碰撞面（SurfaceMeshDesc）。RPC 把三角形连同每材质一条的
    // "代理盒"一起收进场景：代理只负责 broadphase 配对与材质参数，几何永远来自
    // 三角形（docs/track-surface-rework.md §3.2 c）。
    bool AddSurfaceMesh(const SurfaceMeshDesc& mesh) override;

    rush::Result<Transform> GetTransform(BodyHandle body) const override;
    rush::Result<void> SetTransform(BodyHandle body, const Transform& transform) override;

    rush::Result<Vec3> GetLinearVelocity(BodyHandle body) const override;
    rush::Result<Vec3> GetAngularVelocity(BodyHandle body) const override;
    rush::Result<void> SetLinearVelocity(BodyHandle body, const Vec3& velocity) override;
    rush::Result<void> SetAngularVelocity(BodyHandle body, const Vec3& velocity) override;
    rush::Result<Vec3> GetVelocityAtPoint(BodyHandle body, const Vec3& worldPoint) const override;
    rush::Result<ChassisSnapshot> FetchChassis(BodyHandle body) const override;

    rush::Result<void> ApplyForce(BodyHandle body, const Vec3& force,
                                  const Vec3& worldPoint) override;
    rush::Result<void> ApplyImpulse(BodyHandle body, const Vec3& impulse,
                                    const Vec3& worldPoint) override;
    rush::Result<void> ApplyTorque(BodyHandle body, const Vec3& torque) override;

    void SetParallelIslands(bool enabled) override;
    void ReadStageStats(StageStats& out) const override;
    void SetDiagnostics(bool on) override;
    void ResetStageStats() override;

    RayHit Raycast(const Vec3& origin, const Vec3& direction, float maxDistance,
                   BodyHandle ignore = kInvalidBody) const override;

    // 球体探针（悬挂读的那份接触）：静态网格 + 盒子一起比，取最深的一个。
    WheelContact ProbeWheel(const Vec3& center, float radius,
                            BodyHandle ignore = kInvalidBody) const override;

    std::vector<ContactEvent> DrainContacts() override;

    PhysicsCapability Capabilities() const override;
    rush::Result<float> GetFriction(BodyHandle body) const override;
    rush::Result<void> SetFriction(BodyHandle body, float friction) override;
    rush::Result<float> GetContactFriction(BodyHandle a, BodyHandle b) const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    // Stage-timing accumulators. ReadStageStats reports means over every step
    // since construction, so a quiet final substep cannot fake a zero report.
    double stageBroadMs_ = 0.0;
    double stageProxyMs_ = 0.0;
    double stagePairMs_ = 0.0;
    double stageNarrowMs_ = 0.0;
    double stageBuildMs_ = 0.0;
    double stageSolveMs_ = 0.0;
    double stageSyncMs_ = 0.0;
    double stageForceMs_ = 0.0;
    double stageStepMs_ = 0.0;
    double stageWrapMs_ = 0.0;
    double stagePairQueryMs_ = 0.0;
    int stageMovedPeak_ = 0;
    int stagePairsProducedPeak_ = 0;
    int stageNewContactsPeak_ = 0;
    int stageDeferredPeak_ = 0;
    IPhysicsWorld::StageStats::Peak stagePeak_;
    bool diag_ = false;
    long stageSteps_ = 0;
    int stageContactsPeak_ = 0;
    int stagePointsPeak_ = 0;
    int stageIslandsPeak_ = 0;
};




// Collision event bus: physics Step Publish()es contact events here; the
// game layer Drain()es on its own stage (never from inside Step).
rush::EventBus<ContactEvent>& CollisionBus();

// --- Vehicle dynamics (P2: moved from game layer) ---

// --- Tire law: 轮胎律的唯一实现（docs/tyre-model-v2.md §3.1）-------------------
// 轮胎律只有两个量与三个参数，定义只在这一个地方：
//
//   peak(Fz) = D0 * Fz0 * (Fz/Fz0)^loadExp                    [N，单轮峰值]
//   shape(s) = sin(C*atan(By*s - E*(By*s - atan(By*s))))       [-1,1]，奇函数
//
// 两侧消费者：
//   · 驾驶侧 `TireModel::Compute`（每轮力，vehicle_impl.cpp）——峰值与形状都取这里；
//   · 圈速标尺 `--lap-sim`（准静态点质量，lapsim.cpp）——只要峰值（侧向极限 /
//     牵引 / 制动 / 电部署都按它算），形状不参与 QSS。
//
// 这条抽取之前，同一支律在两边各写了一遍：标尺侧写 μ = μ0·(Fz/Fz0)^-n 再乘载荷，
// 驾驶侧写 peak = D0·Fz0·(Fz/Fz0)^loadExp，靠 `loadExp = 1 - n` 这个**约定**
// 对齐。公式两份就是两份行为：改指数、改参考载荷、加载荷下限，都不会互相传导
// （AP-01 的数值版）。
//
// 口径换算也只有一处：同一支律有三个指数写法 —— μ 的指数 muExp、力的指数 loadExp、
// CSV/CLI 的 `tyre_load_exp` n（n>0 表示载荷越大 μ 越低）。关系只有两条
//   loadExp = 1 + muExp，   n = -muExp
// 它们只写在 TireLaw 的 `LoadExpFromMuExp` / `MuExpFromLoadExp` 与两个 CSV 包装里；
// 调用方（lapsim.cpp 的 VehicleParamsForSeason / SimulateLap）一律经由这些函数，
// 不许再手写 `1 - ...`（抽取前那里有四处手写）。
//
// 载荷比下限只为让 Fz→0 时 pow 有定义；真实轮荷 ~2 kN（比值 ≥ 0.98），这个下限
// 在物理上永不触发 —— 它不是"补两个表示之间差异"的容差（AP-03）。
// 边界说明：抽取前标尺把下限放在**载荷**上（`max(N/4, 1 N)`），现在下限在**载荷比**
// 上（`fz/Fz0 ≥ 1e-3`，即 fz ≥ Fz0/1000 ≈ 1.8 N）。两者只在 fz ∈ [1 N, 1.8 N] 上
// 有差别，而任何真实轮荷都 ≥ 1.9 kN（静态 ¼ 车重），所以这是不可达的边界漂移，
// 记在这里而不是当成"同一件事"。
constexpr float kTireMinLoadRatio = 1e-3f;

// 同一支律的**两种读法**，都定义在这里，不散到调用方：
//   PeakForce(fz) —— 力：peak = D0·Fz0·(Fz/Fz0)^loadExp       [N]
//   Mu(fz)        —— 系数：μ = D0·(Fz/Fz0)^muExp = peak/fz
// 两者数学上等价，但**不能互相现算**：peak/fz 或 μ·fz 都要多一次舍入，会把另一侧
// 的数值路径移动 1 ULP（实测：这种写法会让标尺的 S2 从 30.570 变 30.569）。
// 驾驶侧要的是力（每轮力积分，不必先除回载荷）；标尺要的是系数（QSS 只有整车载荷
// N，四轮等载 → Fmax = μ·N）。所以两种读法都留，两条读法的一致性由
// `RunTireLawTest`（src/tests/physics_tests.cpp）在每张图的 --drive-test 里量
// （8 ULP 判据 + 逐位工厂判据，两条都带 AP-09 自证）。
//
// 三个工厂各自从**调用方本来的口径**建律，保证那一侧一个舍入都不多：
//   FromMuExp   —— μ 的指数（数学口径）
//   FromLoadExp —— 驾驶侧 TireModel::Params::loadExp（力的指数）
//   FromCsv     —— CSV/CLI 的 n（标尺侧）
//
// 未收进 TireLaw 的东西（记录，不留成隐性分叉）：轮胎参数的**默认值仍有两套** ——
// `TireModel::Params::Front/Rear`（1.58/0.87、1.62/0.83）与 `CarSpec`（μ0 1.55 @
// 2000 N、n 0.26）。两者只在"CSV 缺字段、两侧各自回退"时才相遇，本次抽取只收公式
// 与换算，不收默认值；要收得先定"一套车一套默认"的口径，见 docs/lap-sim-model.md §3.2。
class TireLaw {
public:
    TireLaw() = default;

    // --- 指数换算（三个写法之间的唯一通道）---------------------------------
    // 力的指数 ← μ 的指数。
    static float LoadExpFromMuExp(float muExp) { return 1.f + muExp; }
    // μ 的指数 ← 力的指数。
    static float MuExpFromLoadExp(float loadExp) { return loadExp - 1.f; }
    // CSV/CLI 的 n（μ 的指数取负）与另外两个的换算，也由上面两条推出，不另写算式。
    static float LoadExpFromCsv(float csvLoadExp) { return LoadExpFromMuExp(-csvLoadExp); }
    static float CsvFromLoadExp(float loadExp) { return -MuExpFromLoadExp(loadExp); }

    static TireLaw FromMuExp(float d0, float fz0, float muExp) {
        TireLaw law;
        law.D0 = d0;
        law.Fz0 = fz0;
        law.muExp_ = muExp;
        law.loadExp_ = LoadExpFromMuExp(muExp);
        return law;
    }
    static TireLaw FromLoadExp(float d0, float fz0, float loadExp) {
        TireLaw law;
        law.D0 = d0;
        law.Fz0 = fz0;
        law.loadExp_ = loadExp;
        law.muExp_ = MuExpFromLoadExp(loadExp);
        return law;
    }
    static TireLaw FromCsv(float d0, float fz0, float csvLoadExp) {
        return FromMuExp(d0, fz0, -csvLoadExp);
    }

    // 单轮垂直载荷 fz [N] 下轮胎能给出的峰值力 [N]。
    float PeakForce(float fz) const {
        return D0 * Fz0 * std::pow(LoadRatio(fz), loadExp_);
    }
    // 同一支律的摩擦系数读法（QSS 侧用）：μ(fz) = peak(fz)/fz，数学等价。
    float Mu(float fz) const { return D0 * std::pow(LoadRatio(fz), muExp_); }

    float D0 = 1.60f;   // 参考载荷下的峰值摩擦系数 [–]
    float Fz0 = 1840.f; // 参考载荷（单轮静态载荷）[N]

private:
    float LoadRatio(float fz) const {
        return std::max(fz / Fz0, kTireMinLoadRatio);
    }
    // μ 的载荷指数（<0 表示载荷越大 μ 越低）与力的载荷指数，只由上面的工厂赋值。
    float muExp_ = -0.15f;
    float loadExp_ = 0.85f;
};

// 归一化 Magic Formula 形状（奇函数，值域 [-1,1]）：峰值在 s ≈ tan(pi/(2C))/By。
// s 是归一化滑移（tanα / κ / σ），By 是滑移刚度，C 是形状，E 是峰后曲率。
inline float TireShape(float By, float C, float E, float s) {
    const float Bs = By * s;
    return std::sin(C * std::atan(Bs - E * (Bs - std::atan(Bs))));
}

// Per-wheel tire model:
//  - longitudinal: wheel-spin dynamics (omega) with an implicitly damped
//    contact force, so kappa is a real slip ratio (omega*r - v)/vRef and the
//    wheel can lock / spin. This is the hook TC and ABS modulate.
//  - lateral: load-sensitive Magic Formula on the transient (relaxation)
//    slip angle, reduced by longitudinal usage (friction ellipse) plus a
//    simplified camber-thrust term.
//  - wear accrues from sliding dissipation and lowers peak grip.
class TireModel {
public:
    struct Params {
        // 纵向隐式求解用的**滑移刚度**（N per unit slip 的线性段斜率 / peak）。
        // 力本身由曲线（By/C/E）给出，峰值位置也由曲线决定；这个数只定义
        // "亚峰值区随滑移涨多快"，供隐式滑移解用。
        float kStiff = 11.f;

        // 滑移率分母地板 [m/s]：低于它 κ 不再"真实"。旧值 2.0（7.2 km/h）让 ABS/TC
        // 在低速段拿到无意义的滑移；0.5 仍保数值，但已进入真的会走的速度区间
        // （docs/tyre-model-v2.md §3.2）。
        float slipDenomFloor = 0.5f;

        // 峰值与形状的公式在 TireLaw（本文件上方）：这三个数是它的参数，形状
        // 三个数是 TireShape 的参数。这里只存车的数据，不存公式。
        //   peak(Fz) = D0*Fz0*(Fz/Fz0)^loadExp
        //   shape    = sin(C*atan(By*s - E*(By*s - atan(By*s)))),  s = tan(alpha)
        float C = 1.35f;
        float By = 11.5f;
        float E = 0.97f;
        float D0 = 1.60f;       // friction coefficient at reference load
        float Fz0 = 1840.f;     // reference vertical load (static corner) [N]
        float loadExp = 0.85f;  // 力的载荷指数；<1 => mu falls as load grows

        // Wheel spin dynamics: Iw * domega = Tdrive - Tbrake - Fx * r.
        float wheelInertia = 1.3f;   // kg m^2
        float wheelRadius = 0.33f;   // m

        // Lateral transient slip: first-order lag with this length [m].
        float relaxLength = 0.40f;

        // Simplified camber: thrust = camberCoef * Fz * lean (rad).
        float camberCoef = 3.0f;

        float wearRate = 2.5e-6f;
        float wearGripLoss = 0.35f;
        float minGrip = 0.55f;

        // F1-style split calibrated to real racing-slick behaviour: the
        // lateral curve peaks at 6.5-7.5 deg slip (By at C=1.35), the front
        // is the steering tire (slower build-up), the rear is stiffer and
        // more load-sensitive so heavy throttle / load transfer walks the
        // car into gentle oversteer.
        static Params Front() {
            Params p;
            p.By = 18.f;
            p.D0 = 1.58f;
            p.loadExp = 0.87f;
            p.wheelInertia = 1.2f;
            p.relaxLength = 0.35f;
            return p;
        }
        static Params Rear() {
            Params p;
            p.By = 20.f;
            p.D0 = 1.62f;
            p.loadExp = 0.83f;
            p.wheelInertia = 1.5f;
            p.relaxLength = 0.45f;
            return p;
        }

        // 这条曲线的峰值滑移率（归一化形状 sin(C·atan(By·s)) 取到 1 的位置）。
        //
        // 推导：形状在 sin 的自变量 C·atan(By·s) = π/2 时取峰，反解得
        //   s_peak = tan(π/(2C)) / By.
        // 与 Shape() 顶部那句 "peak at s ~ tan(pi/(2C))/By" 是同一个式子，这里只是
        // 把它做成函数，好让消费者（ABS 的泄压起点）自己算，而不是各自抄一份常量
        // （never-again AP-01 的双源）。C 由峰值滑移角标定、By 由峰值位置标定，
        // 所以这个数**跟着曲线走**：改曲线参数，门限自动跟着改。
        //
        // 注意：这里的 s 是滑移的自变量本身（纵向是 κ、横向是 tanα），峰值位置
        // 因此是 κ_peak 而不是 α_peak。E（曲率因子）不改变峰值**位置**的闭式解，
        // 只改变峰后的形状；仓内横向 6.5–7.5° 的标定就是按这个闭式算的。
        float PeakSlipRatio() const { return std::tan(kPi / (2.f * C)) / By; }
    };

    struct Output {
        Vec3 force;              // world-space tire force
        float slipRatio = 0.f;   // kappa = (omega*r - vLong)/vRef
        float slipAngleDeg = 0.f;
        float slipMagnitude = 0.f;
        float wearDelta = 0.f;
        float alignMoment = 0.f; // self-aligning yaw moment (body-up axis):
                                 // -fyLat * casterTrail, positive restores a
                                 // right-hand turn (negative yaw) to center.
    };

    // Separate default ctor: clang rejects `= {}` as a default argument here
    // (default member initializers of Params are not yet available at that
    // point in the enclosing class).
    TireModel() = default;
    explicit TireModel(const Params& params);

    // contactVelocity: velocity of the contact patch (world).
    // forward/right: unit wheel frame axes in world (right = +X chassis axis,
    // i.e. the geometric LEFT side — see Vehicle.cpp frame notes).
    // driveForce/brakeForce: contact-plane forces [N] for this wheel.
    // camberLean: wheel-top lean toward the geometric right [rad].
    // slaved: wheel spin is externally commanded (driven axle slaved to the
    // crank through the gear); the tire then only resolves the slip force —
    // no free spin integration, drive/brake torque no longer spins the wheel.
    // casterTrail: suspension caster trail [m]; the lateral force then emits
    // a self-aligning yaw moment (0 = no align moment, e.g. rear wheels).
    //
    // rollResistForce: 滚阻的轮端等效阻力 [N]（Crr·Fz）。**必须与 brakeForce 分开**：
    //  brakeForce 是"驾驶员在踩刹车"的信号，M6 的握住谓词（`brakeForce > 1`）靠它；
    //  滚阻在纯滑行时也有 20 N 量级，混进去会让谓词恒真，握住分支被一次滑行触发、
    //  把 20 N 换成全锁死力并自锁。它只进两处：轮速积分的力矩项、传动系负载累计。
    Output Compute(float verticalLoad, const Vec3& contactVelocity, const Vec3& forward,
                   const Vec3& right, float driveForce, float brakeForce, float dt,
                   float camberLean = 0.f, bool slaved = false,
                   float omegaCommanded = 0.f, float casterTrail = 0.f,
                   float rollResistForce = 0.f);

    float Wear() const { return wear_; }
    void SetWear(float wear) { wear_ = Clampf(wear, 0.f, 1.f); }
    float GripMultiplier() const;
    float Omega() const { return omega_; }
    // Integrator state access for rollback (Vehicle::SaveState/RestoreState):
    // omega is the wheel spin [rad/s], alpha the relaxed lateral slip [rad].
    float Alpha() const { return alpha_; }
    // 纵向滑移的松弛状态（与侧向 alpha 对称，见 docs/tyre-model-v2.md 6.5 第 4 条）。
    float KappaRelax() const { return kappaRelax_; }
    void SetIntegrator(float omega, float alphaRad, float kappaRelax = 0.f) {
        omega_ = omega;
        alpha_ = alphaRad;
        kappaRelax_ = kappaRelax;
    }
    void Reset();

private:
    Params params_;
    // 本轮的峰值律 = params_ 的三个轮胎数（同一支律的唯一实例，见 TireLaw）。
    TireLaw law_;
    float wear_ = 0.f;
    float omega_ = 0.f;      // wheel spin [rad/s]
    float alpha_ = 0.f;      // relaxed lateral slip angle [rad]
    float kappaRelax_ = 0.f; // relaxed longitudinal slip (same relaxation length)
};




// Aerodynamic parts that can be damaged. Damage lowers part health in [0,1].
// How that health maps onto drag/downforce is a game rule — the game writes
// the resulting areas into VehicleInput; the engine only applies forces.
enum class CarPart : int {
    FrontWing = 0,
    RearWing = 1,
    Sidepods = 2,
    Floor = 3,
    Count = 4,
};

enum class WingMode : int {
    ZMode = 0,   // 2026 high-downforce (corners)
    XMode = 1,   // 2026 low-drag (straights)
};

// Fitted vehicle features. This is the single gate for "does this car have the
// system at all" — it replaces the old per-feature bools, so a subsystem, its
// telemetry, the HUD and the network rules all agree by construction. A clear
// bit means the part is NOT on the car: no state, no force, no readout.
enum class VehicleCapability : std::uint8_t {
    None = 0,
    Drs = 1u << 0,          // rear-wing flap on straights (classic rules)
    ActiveAero = 1u << 1,   // X/Z wing modes (2026 rules)
    Ers = 1u << 2,          // hybrid energy store: regen under braking + deploy
    Overtake = 1u << 3,     // overtake deployment profile (2026 rules)
};

constexpr std::uint8_t CapabilityBit(VehicleCapability c) {
    return static_cast<std::uint8_t>(c);
}

constexpr std::uint8_t operator|(VehicleCapability a, VehicleCapability b) {
    return static_cast<std::uint8_t>(a) | static_cast<std::uint8_t>(b);
}

constexpr std::uint8_t operator|(std::uint8_t mask, VehicleCapability c) {
    return mask | CapabilityBit(c);
}

constexpr std::uint8_t& operator|=(std::uint8_t& mask, VehicleCapability c) {
    mask = static_cast<std::uint8_t>(mask | CapabilityBit(c));
    return mask;
}

constexpr bool HasCapability(std::uint8_t mask, VehicleCapability c) {
    return (mask & CapabilityBit(c)) != 0;
}

// Driver aids, graded like the F1 games: Off / Sport / Full.
enum class AssistLevel : int {
    Off = 0,
    Sport = 1,
    Full = 2,
};

// ============================================================================
// Component parameter sets. Each car component owns its tuning knobs so the
// game can swap parts (改车) or replace whole systems (engine/gearbox) without
// touching the others.

// Engine: torque curve, crankshaft dynamics (I_c * dw = T_gas - T_fric -
// T_load) and simplified combustion (firing pulses / rev limiter / misfire).
// rpm is a force-balance result, not a table. The engine does NOT own the
// hybrid store: it takes deploy power as StepInput.ersPower and knows nothing
// about where it came from (see ErsUnit).
struct EngineParams {
    float maxTorque = 420.f;          // Nm at the crank (gas torque, WOT, peak)
    float idleRpm = 3800.f;
    float peakRpm = 10500.f;
    float redlineRpm = 12500.f;

    // Crankshaft dynamics
    float crankInertia = 0.45f;       // kg m^2
    int cylinders = 6;                // firing rate = rpm/60 * cylinders/2
    float intakeLag = 0.025f;         // s — throttle -> airflow (first order)
    float torquePulse = 0.05f;        // per-firing torque ripple (frac of maxTorque)
    float misfireRate = 0.02f;        // per firing event
    uint32_t misfireSeed = 0x5EED2026u;  // fixed seed: replay-safe randomness

    // Rev limiter (hysteretic fuel cut)
    float fuelCutRpm = 12500.f;
    float fuelCutResumeRpm = 12150.f;

    // Engine braking = crank friction + throttle pumping (replaces the old
    // wheel-side engineBrakeTorque).
    float frictionC0 = 12.f;          // Nm base
    float frictionC1 = 0.004f;        // Nm per rad/s
    float pumpingTorque = 25.f;       // Nm at fully closed throttle
    float idleHoldTorque = 320.f;     // idle governor cap [Nm]
};

// ERS (hybrid energy store): a self-contained part — the 2026 turbo-hybrid
// store, its regen under braking and its deploy onto the crank. Split out of
// Engine so a car can run without one (VehicleCapability::Ers) and so the
// store can be tuned/replaced like any other part.
struct ErsParams {
    float capacity = 4.0e6f;         // J
    float deployPower = 350000.f;    // W
    float regenPower = 250000.f;     // W under braking
    float baseCharge = 0.55f;        // charge at spawn / after a reset
    float overtakeMultiplier = 1.28f;  // deploy profile while overriding
};

// Transmission: gear ratios / final drive / shift logic + drive & brake split.
struct TransmissionParams {
    float finalDrive = 3.0f;
    std::array<float, 8> gearRatios = {3.5f, 2.95f, 2.55f, 2.25f, 2.0f, 1.8f, 1.62f, 1.48f};
    float shiftUpRpm = 11800.f;
    float shiftDownRpm = 7200.f;
    float shiftTime = 0.06f;
    float brakeForceMax = 24000.f;    // N total
};

// Clutch-type LSD on the driven axle. The diff case is rigidly coupled to the
// crank (omega_case = crank/ratio, average wheel speed locked); the only free
// degree is the split delta = (wL - wR)/2. Bias torque T_b clamps to
// +/- lockFactor*|T_axle|, so 1 = spool, 0 = open. Acceleration and decel
// (engine braking) run separate parameter sets: F1 LSDs lock hard on power,
// open up under braking so the tail does not step out.
struct DifferentialParams {
    float preloadAccel = 40.f;        // Nm base bias on power
    float rampAccel = 120.f;          // Nm per rad/s of (wL - wR)
    float lockFactorAccel = 0.65f;    // bias cap as fraction of |T_axle|
    float preloadDecel = 8.f;         // Nm base bias under engine braking
    float rampDecel = 30.f;           // Nm per rad/s
    float lockFactorDecel = 0.35f;
    float biasRateLimit = 4000.f;     // Nm/s slew limit on the bias torque
    float deltaDamping = 20.f;        // 1/s — split-state damper. The tire
                                      // force difference only restores the
                                      // split in the unsaturated regime;
                                      // under full spin-up (launch) both
                                      // tires saturate and the bias would
                                      // otherwise grow the split without
                                      // bound. Models internal diff friction.
    float deltaMax = 1.0f;            // rad/s — clutch slip limit of the LSD:
                                      // the commanded per-wheel spin offset
                                      // is clamped to +/- deltaMax, i.e. the
                                      // split never outruns the case command
                                      // (a locked case is delta == 0).
};

// Suspension: spring/damper per axle (front/rear independent), travel, camber,
// anti-roll bars and the equivalent geometry parameters (caster trail for
// self-aligning torque, static toe, per-axle camber, roll steer).
struct SuspensionParams {
    float springKf = 38000.f;         // front spring N/m
    float damperCf = 2100.f;          // front damper Ns/m
    float springKr = 38000.f;         // rear spring N/m
    float damperCr = 2100.f;          // rear damper Ns/m
    float suspensionRestLength = 0.16f;
    float suspensionMaxTravel = 0.22f;

    // Rising-rate bump stop over the last part of the travel. The corner load
    // must keep growing at the travel limit: with a hard clamp at
    // suspensionMaxTravel the spring force saturated (k * travel per corner),
    // so under full downforce plus roll/pitch transfer the four corners could
    // carry less than the load, the body sank until the chassis was inside the
    // road, and the suspension rays — one per corner, starting inside the
    // collider — lost the ground entirely (free fall through the slab).
    float bumpStopStiffnessRatio = 10.f;  // x springK beyond suspensionMaxTravel
    float bumpStopTravel = 0.05f;         // m of extra compression it absorbs

    // Deepest compression the strut reaches: main travel + bump stop. The
    // spring is clamped here (the strut is mechanically bottomed out).
    float CompressionLimit() const { return suspensionMaxTravel + bumpStopTravel; }

    // Spring force [N] for a compression [m]: main spring inside the travel
    // range, then the stiffer bump-stop spring on top of it. Continuous at
    // suspensionMaxTravel (the bump stop contributes 0 there), so the ride on
    // the main spring is unchanged.
    float SpringForce(float compression, float springK) const {
        float force = springK * (compression > 0.f ? compression : 0.f);
        const float beyond = compression - suspensionMaxTravel;
        if (beyond > 0.f) force += springK * bumpStopStiffnessRatio * beyond;
        return force;
    }

    // Anti-roll bars: equal-and-opposite load correction from the axle's
    // compression difference (0 = no bar). Front/rear ratio tunes the roll
    // stiffness split = cornering balance.
    float kArbF = 9000.f;             // N/m equivalent
    float kArbR = 12000.f;

    // Caster trail: front self-aligning torque = Fy * trail, applied as yaw
    // moment about the body up axis (rear wheels run trail = 0).
    float casterTrailF = 0.035f;      // m

    // Static toe (rad): front on top of steer, rear direct.
    float toeF = 0.0015f;             // ~0.09 deg toe-in
    float toeR = -0.0005f;

    // Camber per axle (static negative) and roll claw-back ratio.
    float camberStaticF = 0.030f;
    float camberStaticR = 0.040f;
    float camberGainF = 0.60f;
    float camberGainR = 0.70f;

    // Roll steer (rad/rad): steer += rollSteerF * frontRoll (default off).
    float rollSteerF = 0.f;

    // 轮子探针在胎宽上的采样半宽 [m]：每个轮子放两个球（±这个偏移），
    // 取最深的那个接触。胎宽 0.30 m → 0.15。0 = 只放一个球（回到"点探测"）。
    float wheelProbeHalfWidth = 0.15f;
};

// Aero kit: front wing / rear wing / sidepods / floor. Owns part health and
// the damage→area / DRS / X-Z / pitch rules (was game-layer WriteVehicleAero).
// Also the directional-stability derivatives: body slip beta feeds an aero
// side force and yaw moment (the >80 km/h stability source in real F1).
struct AeroKitParams {
    float airDensity = 1.225f;
    float dragArea = 1.02f;           // Cd*A
    float downforceArea = 5.7f;       // Cl*A ≈ 2.3x car weight at 250 km/h
    float frontDownforceShare = 0.44f;
    float centerOfPressureOffset = 0.1f;  // +Z moves aero balance rearward
    float aeroPitchBalance = 0.35f;   // front-share shift per rad of nose-up pitch

    // Directional stability: side force = -q*sideArea*ClBeta*beta along the
    // body right axis (geometric left), yaw moment = -q*sideArea*Lref*
    // (CnBeta*beta + CnR*yawRate) about body up. q = 0.5*rho*v^2.
    float sideArea = 1.15f;           // m^2 lateral reference area
    float aeroClBeta = 2.6f;          // /rad side-force derivative
    float aeroCnBeta = 0.9f;          // /rad yaw-moment derivative
    float aeroCnR = 0.10f;            // 1/(rad/s) yaw damping derivative
    float aeroRefLength = 3.6f;       // m moment reference length (= wheelbase)

    // COP height above CG: the aero resultant acts at this height, so the
    // side force produces roll moment (balanced by the suspension roll
    // stiffness) and drag/downforce keep their pitch moments.
    float copHeight = 0.22f;          // m
};

// Driver assistance (TCS/ESC/ABS): modulates actuator requests, NOT input.
struct DriverAssistanceParams {
    AssistLevel absLevel = AssistLevel::Sport;
    AssistLevel tcLevel = AssistLevel::Sport;
    AssistLevel escLevel = AssistLevel::Sport;

    // TCS
    float tcThreshFull = 0.115f;
    float tcThreshSport = 0.20f;
    float tcCutGain = 6.1f;
    float tcBudgetReserveFull = 0.94f;   // traction budget for the driven axle
    float tcBudgetReserveSport = 1.10f;

    // ABS
    //
    // 泄压起点不再是绝对滑移率常量（旧值 Sport 0.18 / Full 0.115），而是**轮胎曲线
    // 峰值滑移率的倍数**：门限 = 倍数 × TireModel::Params::PeakSlipRatio()，逐轮取
    // 该轴自己的曲线（前 By=18 / 后 By=20，见 Front()/Rear()）。
    //
    // 为什么是这两个倍数：曲线在 κ_peak 之前力单调上涨、之后（真实轮胎）开始掉。
    // 泄压太早 = 把还能用的制动压力扔掉；太晚 = 轮子已经滑过峰值才救。所以
    //   · Sport 1.3 —— 峰值稍后一点才泄压，把峰值区整段用满（跑得快，代价是深滑移
    //     时前轮侧向余量小，要玩家自己收油/回方向）；
    //   · Full  1.0 —— 一到峰值就泄压，侧向余量保得最足（保稳）。
    // 两者同一条泄压律、只差一个倍数，所以"Full 比 Sport 更早介入"是结构保证的。
    float absPeakSlipSport = 1.3f;
    float absPeakSlipFull = 1.0f;
    // 满锁死时允许泄掉的比例（阀门权限）。0.91 = 最多把制动请求压到 9%。
    float absMaxRelease = 0.91f;

    // ESC
    float escStrengthFull = 1.f;
    float escStrengthSport = 0.58f;
    float escYawFull = 6.6f;
    float escYawSport = 4.3f;
    float escLateral = 1.9f;
    float escRearBrakeReserve = 0.39f;
    float escRearBrakeGain = 5.7f;
    float escOversteerYaw = 0.25f;
    float escOversteerBeta = 0.06f;
    float escBetaDeepFull = 0.14f;
    float escBetaDeepSport = 0.18f;
};

// Driver controls: keyboard smoothing + counter-steer/anti-spin. This is
// input processing — explicitly NOT part of the assistance component.
struct DriverControlsParams {
    float steerTauUnwind = 0.11f;          // faster release easing
    float steerTauWindBase = 0.10f;
    float steerTauWindPerSpeed = 0.0032f;  // wind-up slows with speed
    float steerTauWindMax = 0.34f;
    float throttleRate = 10.f;             // /s easing toward full
    float brakeRate = 14.f;
    float counterSteerMaxFull = 0.85f;     // of steer range
    float counterSteerMaxSport = 0.45f;
    float counterSteerBetaNorm = 0.15f;
    float counterSteerExcessNorm = 0.6f;
    float oversteerYaw = 0.2f;
    float oversteerBeta = 0.06f;
    float oversteerBetaDeep = 0.18f;
    float counterSteerMinSpeed = 6.f;
    // 默认 Sport：Full 的反打上限 0.85 行程会把玩家该做的救车接过去
    // （docs/feel-metrics.md §6 O-2 补正四的 A/B）。与 game/AssistLevels.h 的默认档
    // 一致 —— 那一个是游戏侧真源，这里是引擎侧的出厂值，两处必须同档。
    AssistLevel steerLevel = AssistLevel::Sport;
};

// Complete parameter set for one car. Defaults approximate a 2026-spec F1
// car at simcade level (Real Racing 3 / Monoposto feel).
struct PartBoxDesc {
    Vec3 position = {};          // local offset from the chassis origin
    Vec3 halfExtents = {};       // box half size (0 = no box)
};

struct VehicleParams {
    // Chassis
    float mass = 750.f;               // kg
    float wheelbase = 3.60f;
    float trackWidth = 1.58f;
    float wheelRadius = 0.33f;

    // 静态配重：**目标**质心沿车身局部 +Z（向前）相对**车身原点**的位置 [m]（前后轴
    // 硬点就在 ±wheelbase/2 上）。0 = 质心落在原点 ⇒ 前/后各 50%；它**不是**偏移量，
    // 与 BodyDesc.localCenterOffset 的语义不同名（后者是相对盒体质心的增量）。
    // 车从 assets/cars 的 drive_share 换算：comTargetZ = (0.5 − drive_share)·wheelbase
    // （负值 = 质心后移 → 后轴载荷比上升）。Vehicle::Spawn 再把它换算成相对**盒体
    // 几何质心**的偏移，所以盒体怎么摆都不会在这里变成第二个真源。
    // 这是**唯一**能改变静态轴荷比的量：改弹簧刚度/静止长度/轮半径都不改变两轴分配。
    float comTargetZ = 0.f;

    // 滚阻系数 Crr（轮端力矩，地面表现 Fx ≈ Crr·Fz）。0 = 关。
    float rollingResistance = 0.f;

    // Legacy single collision box (fallback only: used when partBoxes is
    // empty, otherwise the multi-box layout below replaces it).
    float chassisHalfX = 0.72f;       // half width [m]
    float chassisHalfY = 0.22f;       // half height [m]
    float chassisHalfZ = 1.85f;       // half length [m]

    // Composite collision layout: one box per CarPart plus the
    // main chassis box. Sidepods position.x is the symmetric +/- offset.
    // The main box carries no part tag (damage maps it via the fallback).
    std::array<PartBoxDesc, 4> partBoxes{{
        {{0.f, 0.06f, 1.68f}, {0.72f, 0.05f, 0.18f}},    // FrontWing
        {{0.f, 0.62f, -1.66f}, {0.70f, 0.12f, 0.15f}},   // RearWing
        {{0.70f, 0.20f, 0.f}, {0.14f, 0.16f, 1.05f}},    // Sidepods (L/R)
        {{0.f, -0.02f, 0.5f}, {0.55f, 0.06f, 1.0f}},     // Floor
    }};
    PartBoxDesc chassisBox{{0.f, 0.15f, 0.f}, {0.58f, 0.18f, 1.35f}};

    // Tires (front = steering tire, rear = drive tire; see Params::Front/Rear)
    TireModel::Params frontTire = TireModel::Params::Front();
    TireModel::Params rearTire = TireModel::Params::Rear();

    // Components — replace / tune each independently (改车).
    EngineParams engine;
    ErsParams ers;
    TransmissionParams gearbox;
    DifferentialParams differential;
    SuspensionParams suspension;
    AeroKitParams aero;
    DriverAssistanceParams assists;
    DriverControlsParams controls;

    // No-damage mode: collisions still bounce, but parts never lose health.
    bool damageEnabled = true;

    // Fitted features (see VehicleCapability). A car without a bit has no such
    // system at all: the subsystem must be a no-op (no state, no force, no
    // telemetry), which is what lets the HUD/UI decide visibility from the car
    // itself instead of from season globals. Game sets this once at spawn
    // (SpawnRacersInto); L2 never reads a season/rule global.
    std::uint8_t capabilities = CapabilityBit(VehicleCapability::Drs);
};

// Digest of every parameter value that changes the simulation, so two machines
// can prove they run the same physics (the LAN build signature folds it in).
// Covers member values only — never the object's bytes: the struct ends in
// one-byte members, so its tail padding is uninitialised, and hashing that made
// the signature differ between runs of the very same executable.
// `seed` lets the caller mix in its own version tag.
std::uint32_t ParamsDigest(const VehicleParams& params, std::uint32_t seed);

// Live state of one wheel.
struct WheelState {
    bool grounded = false;
    float suspensionLength = 0.f;
    float compression = 0.f;
    float load = 0.f;
    Vec3 contactPoint;
    Vec3 contactNormal;
    Vec3 contactVelocity;
    Vec3 force;
    float slipRatio = 0.f;
    float slipAngleDeg = 0.f;
    float wear = 0.f;
    float temperature = 70.f;
};

// Full per-frame vehicle state exposed to game/HUD/network.
struct VehicleState {
    Transform transform;
    Vec3 velocity;
    Vec3 angularVelocity;
    float speed = 0.f;              // m/s
    float speedKmh = 0.f;
    float forwardSpeed = 0.f;       // signed, + = moving forward
    float rpm = 0.f;
    int gear = 1;                   // 1..N, 0 = reverse
    float throttle = 0.f;
    float brake = 0.f;
    float steerAngleDeg = 0.f;
    std::array<WheelState, 4> wheels;
    float ersCharge = 0.f;            // 0..1
    bool ersDeploying = false;
    bool drsActive = false;
    bool drsAvailable = false;
    WingMode wingMode = WingMode::ZMode;
    float frontDownforce = 0.f;
    float rearDownforce = 0.f;
    float dragForce = 0.f;
    float wheelSpin = 0.f;  // visual wheel rotation [rad]
};

// Driver intent. Written raw by the game / AI; Vehicle::Update runs it through
// DriverControls (smoothing / counter-steer) before the components see it.
// Aero areas are NOT here — they live in AeroKit (part health / DRS / X-Z).
struct CarInput {
    float throttle = 0.f;
    float brake = 0.f;
    float steer = 0.f;
    bool handbrake = false;
    bool reverse = false;
    bool drsRequest = false;  // driver wants DRS open (latched by the game)
    bool drsZone = false;     // car is inside a map-marked DRS activation zone
    bool wingToggle = false;
    bool overtake = false;
};

// Read-only chassis frame handed to components each substep.
struct CarFrame {
    IPhysicsWorld* world = nullptr;   // components may ApplyForce / Raycast
    Transform chassis;
    Vec3 velocity, angularVelocity;
    Vec3 forward, right, up;   // +Z fwd, +X geometric-left, +Y up (vehicle frame)
    float speed = 0.f, forwardSpeed = 0.f;
    float dt = 0.f;
};

// Speed-sensitive full-lock road-wheel angle [deg]. Full lock sits at 1.2x the
// kinematic grip angle delta = L * a_max(v) / v^2 (see Vehicle::SteerEnvelope).
float SteerEnvelopeDeg(const VehicleParams& p, float speed);

// 横向抓地预算 [m/s²]：轮胎项（前后 D0 均值 × 0.92）×g + 气动下压力项。
// **这是唯一的真源。** 它原来散在四处：AI 的速度目标（Game.cpp）、判罚 R-07 的
// 限速（RuleSystem）、门禁的标定车（RuleGates 的 kGripRef=0.75）以及
// SteerEnvelopeDeg 自己 —— 其中门禁那份只有真车的一半，导致黄旗限速门禁对生产
// 路径没有判别力（docs/never-again.md AP-01）。
// speed=0 即"只算轮胎"（AI 的用法：这套模型里下压力不等于额外横向抓地）。
float LateralGripLimit(const VehicleParams& p, float speed);

// ============================================================================
// Car components. Each owns Params + State + Step; none touches L1 directly
// except where the job is geometric (Suspension raycast, AeroKit reads frame).

// --- Engine ---------------------------------------------------------------
// Crank dynamics against a driveline load (I_c * dw = T_gas - T_fric - T_load)
// with simplified combustion: intake lag, per-firing torque pulses, hysteretic
// rev-limiter fuel cut, seeded misfire, idle governor. The crank owns its rpm;
// the driven wheels are slaved to it through the current gear.
class Engine {
public:
    struct State {
        float rpm = 0.f;              // crank [rpm] (>= 0; floor prevents stall)
        float omega = 0.f;            // crank [rad/s]
        float firingPhase = 0.f;      // [0,1) within one firing interval (audio phase source)
        float intakeFill = 0.f;       // throttle lag state [0..1]
        bool fuelCut = false;
    };

    struct StepInput {
        float throttle = 0.f;         // smoothed + assistance-cut throttle [0..1]
        float loadTorque = 0.f;       // driveline load reflected to the crank [Nm]
        float ersPower = 0.f;         // hybrid deploy power [W] -> crank torque
        float inertia = 0.f;          // total effective inertia at the crank [kg m^2]
        float dt = 0.f;
    };

    struct StepOutput {
        float crankTorque = 0.f;      // net driveline torque (gas - friction + ers) [Nm]
        float rpm = 0.f;
        float firingPhase = 0.f;
        bool fuelCut = false;
        bool misfire = false;
    };

    void Init(const EngineParams& p) {
        params_ = p;
        st_ = State{};
        rng_ = p.misfireSeed;
    }
    // One crank step: intake lag -> fuel cut -> firing pulses/misfire -> idle
    // governor -> integrate omega against the load. ersPower is the deploy
    // power handed in by the vehicle's energy store [W] (0 = none).
    StepOutput Step(const StepInput& in);
    // Rigid-driveline ratio change (gear shift): omega *= factor.
    void Rescale(float factor);
    const State& StateRef() const { return st_; }
    void Reset();

private:
    float TorqueFactor() const;
    float FrictionTorque(float throttleEff) const;
    EngineParams params_;
    State st_;
    uint32_t rng_ = 0u;               // xorshift misfire rolls (seeded, deterministic)
};

// --- ERS (hybrid energy store) ---------------------------------------------
// Owns the store's charge and the regen / deploy law. The vehicle steps it
// BEFORE the crank and hands the resulting power to Engine::StepInput.ersPower,
// so the engine only sees an electrical torque contribution.
//
// Capability gate: a car without VehicleCapability::Ers has no store at all —
// charge stays 0, nothing regenerates, nothing deploys, power stays 0. Deploy
// additionally needs VehicleCapability::Overtake plus the driver's override,
// charge above the reserve and real throttle.
class ErsUnit {
public:
    struct State {
        float charge = 0.f;        // [0..1] of capacity
        bool deploying = false;
        float power = 0.f;         // deployed power [W] for the crank this substep
    };

    // Driver-facing inputs, already smoothed by DriverControls.
    struct StepInput {
        float throttle = 0.f;      // [0..1]
        float brake = 0.f;         // [0..1]
        float speed = 0.f;         // |v| [m/s]
        bool overtake = false;     // driver pressed the override
        float dt = 0.f;
    };

    // capabilities: the car's VehicleCapability mask. Fitting (and the
    // override profile) are read from it once, so the part is either on the car
    // or it is not — never half-present.
    void Init(const ErsParams& p, std::uint8_t capabilities);
    // One substep: deploy on override, else regen under braking.
    void Step(const StepInput& in);
    void Reset();

    bool Fitted() const { return fitted_; }
    const State& StateRef() const { return st_; }

private:
    ErsParams params_;
    State st_;
    bool fitted_ = false;          // VehicleCapability::Ers
    bool overtakeFitted_ = false;  // VehicleCapability::Overtake
};

// --- Transmission ----------------------------------------------------------
// Gear ratios / final drive / shift logic + axle-level drive, per-wheel brake.
class Transmission {
public:
    struct State { int gear = 1; float shiftTimer = 0.f; };  // gear 0 = reverse
    struct Output {
        float rearAxleDrive = 0.f;       // rear-axle total drive [N] (signed:
                                         // negative in reverse / engine braking)
        std::array<float, 4> brakePerWheel{};
    };

    void Init(const TransmissionParams& p) { params_ = p; st_ = State{}; }
    // Shift logic + drive/brake split. `crankTorque` is the engine's net
    // driveline torque (throttle-inclusive, engine braking included, ERS
    // already added at the crank); the Differential component then splits the
    // axle drive between the driven wheels. rearBrakeScale comes from
    // assistance (ESC tail-brake reserve).
    Output Compute(const CarInput& intent, float crankTorque, float rpm, float speed,
                   float forwardSpeed, float wheelRadius, float rearBrakeScale, float dt);
    const State& StateRef() const { return st_; }
    void Reset();

private:
    TransmissionParams params_;
    State st_;
};

// --- Differential (clutch-type LSD on the driven axle) ----------------------
// Case kinematics: (wL + wR)/2 = crank/ratio, enforced by the orchestrator
// commanding each driven wheel at caseOmega +/- split (slaved). The split
// state delta = (wL - wR)/2 feeds the bias law; its dynamics live in the
// orchestrator, which owns the tire reaction forces:
//   d(delta)/dt = (bias - (FxL - FxR)*r) / (2*Iw) - deltaDamping*delta
// Splits the axle drive, never the brakes (ABS stays per-wheel).
class Differential {
public:
    struct State {
        float delta = 0.f;   // (wL - wR)/2 [rad/s], fed back into the bias law
        float bias = 0.f;    // current bias torque [Nm] (HUD/debug readout)
    };
    struct Input {
        float axleDrive = 0.f;  // rear-axle total drive [N] (signed)
        float wheelRadius = 0.f;
        float dt = 0.f;
        float fxTorqueDiff = 0.f;  // (FxL - FxR) * r: tire reaction diff [Nm]
        float wheelInertia = 0.f;  // per driven wheel [kg m^2]
    };
    struct Output { float driveL = 0.f, driveR = 0.f; };  // wheel-end drive [N]

    void Init(const DifferentialParams& p) { params_ = p; st_ = State{}; }
    // Bias law (clamp to +/- lockFactor*|T_axle|, slew-limited) -> split,
    // then integrate the split state against tire reactions and damping.
    Output Step(const Input& in);
    const State& StateRef() const { return st_; }
    void Reset() { st_ = State{}; }

private:
    DifferentialParams params_;
    State st_;
};

// --- Suspension (front/rear) -----------------------------------------------
// 4 wheel probes → per-corner compression / load / contact, anti-roll bars, and
// the equivalent geometry (toe, per-axle camber, roll steer). Front/rear params
// independent. Emits the simplified camber for the tire model.
//
// 压缩量由**碰撞**给出（探针球陷进地面多深），不再由射线长度反推行程：
// 反推要假设"起点在轮心正上方、路面恰在正下方"，而这两条在压路肩、压板边、
// 车身已经沉进路面（buried）时全都不成立。
class Suspension {
public:
    struct Corner {
        bool grounded = false;
        float compression = 0.f, load = 0.f, suspensionLength = 0.f;
        SurfaceType surface = SurfaceType::None;
        Vec3 contactPoint, contactNormal, contactVelocity;
        // Wheel frame axes in world (toe applied, steer NOT — the orchestrator
        // adds the ESC-corrected steer + roll steer on top).
        Vec3 wheelForward, wheelRight;
    };
    struct State { std::array<Corner, 4> corner; };

    void Init(const SuspensionParams& p) { params_ = p; st_ = State{}; }
    // Per-wheel probe. hardpoints are chassis-local attach points; front wheels
    // get static toe (steer is applied by the orchestrator with the assistance
    // trim). Fills camber[4] (rad) for the tire model.
    void Step(const CarFrame& frame, BodyHandle chassis, float wheelRadius,
              float trackWidth, const std::array<Vec3, 4>& hardpoints,
              float camber[4], float dt);
    const State& StateRef() const { return st_; }
    void Reset();

private:
    SuspensionParams params_;
    State st_;
};

// --- Aero kit (front wing / rear wing / sidepods / floor) ------------------
// Owns part health and the damage→area / DRS / X-Z / pitch rules — this was
// the game-layer WriteVehicleAero.
class AeroKit {
public:
    struct State {
        float frontDownforce = 0.f, rearDownforce = 0.f, dragForce = 0.f;
        std::array<float, 4> partHealth{1.f, 1.f, 1.f, 1.f};  // CarPart indexed
    };
    struct Output {
        Vec3 cop;                      // aero resultant application point
                                       // (chassis space, raised by copHeight)
        float frontDF = 0.f, rearDF = 0.f, drag = 0.f;
        Vec3 sideForce;                // directional-stability side force (world)
        Vec3 yawMoment;                // directional-stability yaw moment (world)
    };

    void Init(const AeroKitParams& p) { params_ = p; st_ = State{}; }
    void ApplyDamage(CarPart part, float amount);
    // damage→area / DRS / X-Z / pitch rules → aero forces (was WriteVehicleAero).
    Output Compute(const CarFrame& frame, WingMode wingMode, bool drsActive);
    float DamageTotal() const;
    const State& StateRef() const { return st_; }
    void Reset();

private:
    AeroKitParams params_;
    State st_;
};

// --- Driver assistance (TCS / ESC / ABS) -----------------------------------
// Modulates actuator requests from car state — NOT input processing.
class DriverAssistance {
public:
    struct State { float escStrength = 0.f; };
    struct Output {
        float throttle = 0.f;        // post-TC cut
        float steer = 0.f;           // post-ESC trim (rad)
        float rearBrakeScale = 1.f;  // ESC tail-brake reserve
        float tcDriveCap = 3.4e38f;  // traction budget for the driven axle
        std::array<float, 4> absBrakeScale{1.f, 1.f, 1.f, 1.f};
        Vec3 yawTorque;              // ESC yaw damping (world)
        Vec3 lateralForce;           // ESC lateral damping (world)
    };

    void Init(const DriverAssistanceParams& p) { params_ = p; st_ = State{}; }
    // wheels = previous substep state (slip ratios for TC/ABS). rearLoad is the
    // driven-axle load for the TC traction budget.
    Output Step(const CarInput& intent, const CarFrame& frame, float steerAngle,
                const std::array<WheelState, 4>& wheels, float rearLoad,
                const VehicleParams& p, float dt);
    const State& StateRef() const { return st_; }
    void Reset();

private:
    DriverAssistanceParams params_;
    State st_;
};

// --- Driver controls (input processing — NOT a car component) --------------
// Keyboard smoothing + counter-steer/anti-spin. Sits on the input→intent edge.
//
// 它**不是**车的动力学：把方向轴变成轮角的限速斜坡（`steerTauWind`）、反打辅助、
// 油门/刹车平滑都在这里。单列的理由：这些是"输入怎么被实现"的问题，不是"车怎么
// 响应"的问题；两者混在一起时，测量台量到的 rise / overshoot / 相位里有一半是这个
// 斜坡贡献的（100 km/h 下可用转向速率只有 30.3 °/s，扫频到 5 Hz 就削顶）。
// 所以 Vehicle 有两个入口看它：`Update()` 走整形（玩家路径），`UpdateUnshaped()`
// 绕开整形（测量台要走这条才看得见车本身，docs/feel-metrics.md §7 T-02）。
class DriverControls {
public:
    struct State {
        float steerAngle = 0.f;      // [rad] realized road-wheel angle
        float throttleSmooth = 0.f;
        float brakeSmooth = 0.f;
        bool wingTogglePrev = false;
    };
    struct Output {
        float throttle = 0.f, brake = 0.f;
        float steer = 0.f;           // [rad] realized angle (see State)
        bool handbrake = false, reverse = false;
        bool drsRequest = false, drsZone = false, wingToggle = false, overtake = false;
    };

    void Init(const DriverControlsParams& p) { params_ = p; st_ = State{}; }
    // Smooth raw input (keyboard easing) + counter-steer/anti-spin.
    Output Process(const CarInput& raw, const CarFrame& frame, const VehicleParams& p);
    // 直通：不限速、不反打、不平滑，把 raw 轴**一次**映射成已实现轮角。只给测量台
    // 用（要的是"裸车响应"）；玩家路径不许走 —— 键盘一次跳到满舵不是可玩的手感，
    // 那正是 `steerTauWind` 存在的理由。无状态，所以是 static。
    static Output Passthrough(const CarInput& raw, float speed, const VehicleParams& p);
    void Reset();
    const State& StateRef() const { return st_; }

private:
    DriverControlsParams params_;
    State st_;
};

// ============================================================================
// Full simulation state of one car: everything Update() carries across
// substeps, plus the body pose that lives in the collision backend.
//
// SaveState()/RestoreState() round-trip bit-exactly on the same machine, which
// is what client-side rollback (LAN prediction) needs: restore an authoritative
// tick, replay the unconfirmed inputs, keep going.
//
// A caller that only knows part of the state (e.g. the compact fields carried
// over the network) can SaveState(), overwrite the fields it knows, then
// RestoreState(): integrator state is taken from `state.wheels`/wheelOmega, so
// the car stays self-consistent.
struct VehicleSnapshotState {
    VehicleState state;                 // public readout (wheels[], gear, ers…)
    Transform transform;                // chassis pose (authoritative copy)
    Vec3 linearVelocity;
    Vec3 angularVelocity;

    // Tire integrators per wheel (kept explicit: `state.wheels` carries the
    // readout, these are the values Update() integrates forward).
    std::array<float, 4> wheelOmega{};
    std::array<float, 4> wheelAlpha{};
    // 纵向滑移松弛状态（T-16）。与 wheelAlpha 一样是**本地**回滚状态：
    // 网码的契约是先 SaveState 再用线上字段覆盖、最后 RestoreState，没传的字段保持本地值。
    std::array<float, 4> wheelKappaRelax{};

    Engine engine;
    ErsUnit ers;
    Transmission gearbox;
    Differential diff;
    Suspension susp;
    AeroKit aero;
    DriverAssistance assists;
    DriverControls controls;

    bool wingTogglePrev = false;
    std::array<float, 4> brakePerWheel{};
    float rearAxleDrive = 0.f;
    float drivelineLoad = 0.f;
    int gearPrev = 1;
    float wheelSpinAngle = 0.f;
};

// ============================================================================
// Chassis rigid body + 4 suspended wheels + combined-slip tires.
// Orchestrates the components; all physics goes through IPhysicsWorld so the
// collision backend stays replaceable.
class Vehicle {
public:
    Vehicle() = default;

    void Spawn(IPhysicsWorld& world, const Transform& pose, const VehicleParams& params,
               void* userData = nullptr);
    void Despawn();

    // One fixed physics substep. Orchestrates DriverControls → Suspension →
    // Assistance → Powertrain → Tires → Aero, then applies the summed forces.
    void Update(const CarInput& input, float dt);

    // 测量台入口：**不经过** DriverControls（不限速、不反打、不平滑）。`input.steer`
    // 仍是 -1..1 的归一化轴，由 `Passthrough` 一次映射成轮角。其余输入（油门/刹车/
    // 辅助/换挡）完全同 `Update` —— 两条入口落到同一个 `StepShaped`，不存在"绕过
    // 整形就等于绕过物理"的第二条力路径（AP-01）。`controls_` 的状态原地不动，
    // 所以混用两条入口不会污染 rollback 快照。
    void UpdateUnshaped(const CarInput& input, float dt);

    void ProcessContacts(const std::vector<ContactEvent>& contacts, float dt);

    void Reset(const Transform& pose);

    // Rollback support: complete simulation state in / out. RestoreState also
    // writes the body pose and velocities back through the physics world.
    VehicleSnapshotState SaveState() const;
    void RestoreState(const VehicleSnapshotState& snapshot);

    const VehicleState& State() const { return state_; }
    const VehicleParams& Params() const { return params_; }
    BodyHandle Chassis() const { return chassis_; }
    // Part health lives in the aero kit (HUD / snapshot read it from here).
    const AeroKit& Aero() const { return aero_; }

    // Speed-sensitive full-lock road-wheel angle [deg] — shared with the AI.
    float SteerEnvelopeDeg(float speed) const;
    float PartHealth(CarPart part) const {
        return aero_.StateRef().partHealth[static_cast<int>(part)];
    }

    void Render(IRenderer& renderer, const Color& tint,
                CarPresentation view = {}) const;
    // Snapshot-friendly draw: no IPhysicsWorld access — used by the async
    // render stage from a published VehicleState + chassis transform.
    static void RenderPose(IRenderer& renderer, const Transform& chassis,
                           const VehicleState& state, const VehicleParams& params,
                           const Color& tint, CarPresentation view = {});

private:
    void UpdateDamageFromContact(const ContactEvent& event);

    // 车架快照（位姿 + 速度 + 三个轴）。`Update` / `UpdateUnshaped` 各造一次，
    // 只为了让"整形器要不要参与"成为唯一的分叉点。
    CarFrame FetchFrame(float dt) const;
    // 两条入口的唯一实现：从这里往下，组件只认**已整形**的输入。
    void StepShaped(const CarInput& input, const DriverControls::Output& shaped,
                    const CarFrame& frame, float dt);

    IPhysicsWorld* world_ = nullptr;
    BodyHandle chassis_ = kInvalidBody;
    VehicleParams params_;
    VehicleState state_;

    // Component assembly
    Engine engine_;
    ErsUnit ers_;
    Transmission gearbox_;
    Differential diff_;
    Suspension susp_;
    AeroKit aero_;
    DriverAssistance assists_;
    DriverControls controls_;
    std::array<TireModel, 4> tires_;

    std::array<Vec3, 4> hardpoints_;  // suspension attach points in local space

    // Mode latch (edge on wingToggle) — orchestrated in Update().
    bool wingTogglePrev_ = false;

    // Per-wheel brake split (N) + rear-axle drive (N), filled each substep.
    std::array<float, 4> brakePerWheel_{};
    float rearAxleDrive_ = 0.f;

    // Powertrain coupling state (engine <-> driveline).
    float drivelineLoad_ = 0.f;  // reflected load the engine stepped against
    int gearPrev_ = 1;           // last gear the crank was rescaled for

    // Visual-only wheel rotation (radians), accumulated from road speed.
    float wheelSpinAngle_ = 0.f;
};


}  // namespace apex
