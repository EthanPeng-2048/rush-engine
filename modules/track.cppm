module;
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

export module rush.engine.track;

import rush.engine.core;
import rush.engine.physics;
import rush.engine.render;

// L2 赛道：MapData → 采样后的 TrackModel → 渲染网格与静态碰撞。
//
// 硬规则（docs/track-v4.md §4.2）：网格与碰撞都只从**同一个横断面**（CrossProfile）
// 取几何，任何构建器都不得自己推算横向偏移或高度。剖面是弧长的连续函数
// （ProfileParams 关键帧），不再逐样品引用"具名折线"，所以：
//   - 带的数量/顺序恒定 → 墙不可能被横向插值拖到路面上；
//   - 相邻样品之间只差参数的一小步 → 发车线、倾角过渡处没有台阶；
//   - 网格与碰撞同时读 CrossProfile → "看着是坡、开着是平的"不存在。
//
// 一个 corridor（走廊）= 一条可按弧长查询的中心线 + 一条剖面参数场。
// corridors[0] 是主赛道，L3 的比赛逻辑只用它的查询面。

export namespace apex {

// 采样后的走廊样品。distance 由弧长求出（自适应间距）。
struct TrackSample {
    Vec3 position;
    Vec3 forward;        // 单位切线
    Vec3 right;          // 水平右向（未含坡度/倾角修正）
    float distance = 0.f;
    ProfileParams params;   // 该弧长处的剖面参数（v4：不再引用具名断面）
    float curvature = 0.f;
};

// 语义区，比例已换成弧长（米）。
struct ZoneRange {
    ZoneKind kind = ZoneKind::Drs;
    float start = 0.f;
    float end = 0.f;

    bool Contains(float d) const { return d >= start && d <= end; }
};

struct TrackCorridor {
    std::string name;
    std::vector<TrackSample> samples;
    std::vector<ZoneRange> zones;
    bool closed = true;
    bool terrainBlend = true;
    float length = 0.f;
    float spacing = 4.f;
};

// 剖面查询结果。inside=false 表示超出最外边界（交给地形处理）。
struct ProfileHit {
    float height = 0.f;   // 世界高度
    int material = 0;     // 命中带的材质索引
    float lateral = 0.f;  // 裁剪到剖面范围内的横向偏移
    bool inside = false;
};

// 合并分块：raylib 的索引缓冲是 16 位，单 mesh 顶点数有硬顶。所有大网格
// （条带 / 树 / props）都过这里，分块是机制而不是各构建器的自觉。
class MeshChunker {
public:
    explicit MeshChunker(size_t maxVertices = 60000);

    // 追加一个顶点，返回它在当前块里的索引。
    uint32_t Push(const Vec3& position, const Vec3& normal, float u, float v, const Color& color);
    void PushTriangle(uint32_t a, uint32_t b, uint32_t c);

    // 当前块再加 extra 个顶点会不会溢出（调用方在写一整个图元前问一次）。
    bool WouldOverflow(size_t extra) const;
    size_t VertexCount() const { return current_.positions.size(); }

    // 取走所有非空块（调用后分块器回到空状态）。
    std::vector<MeshData> Flush();

private:
    size_t maxVertices_;
    MeshData current_;
    std::vector<MeshData> chunks_;
};

// 一条展开成"逐段"的墙：几何与碰撞共用同一份展开结果，所以看到的墙和撞到
// 的墙是同一个东西（v3 里墙是剖面里的一段，才有护栏横穿路面）。
// 段 k 是样品 k → k+1 那一段（闭环最后一段回到样品 0）。
struct WallStrip {
    int corridor = 0;
    bool left = false;
    int material = 0;
    float height = 1.1f;
    float thickness = 0.6f;
    float offset = 0.f;
    size_t firstSegment = 0;
    size_t lastSegment = 0;   // 含
    int wall = -1;            // 来自 map.walls 的下标（门禁要按要素核对有没有丢段）
};

// 作者折点的弧长比例（0..1）：剖面关键帧的 u 与它必须是同一个数，否则作者把
// 关键帧写在"第 12 个折点"上，运行时却落在别处。Resample 与 mapconv --upgrade
// 都调这一个函数。
std::vector<float> KnotFractions(const Corridor& corridor);

// 地形网格步长（米）。构建器与"地形会不会压到路面上"的门禁读同一个数——
// 顶点都压在剖面之下不代表三角形也一样，格子越粗直边越容易切进路面。
constexpr float kTerrainMeshStep = 10.f;

class Track {
public:
    // 全量构建（同步）。可对已有 Track 再次调用：先释放旧网格。
    void Build(const MapData& map, IPhysicsWorld& world, IRenderer& renderer);

    // 线程安全的一半：重采样 + 静态碰撞 + 语义区。不碰渲染器，可由后台线程
    // 用私有 world 跑。只在新建/Dispose 后的 Track 上有效（体是累加的）。
    void BuildOffline(const MapData& map, IPhysicsWorld& world);

    // 主线程的一半：生成并上传渲染网格（渲染器非线程安全）。
    void BuildMeshes(const MapData& map, IRenderer& renderer);

    void Dispose(IRenderer& renderer);

    // ---- 唯一的几何来源（docs/track-v4.md §4.1）----
    // 弧长处的横断面：与两侧样品各自的断面按 t 线性插值。网格、碰撞、查询、
    // 地形都读它；带表由 map.bands 决定，所以调用方不能再自己算偏移。
    CrossProfile BandsAt(int corridorId, float distance) const;
    float EdgeLateralAt(int corridorId, float distance, bool left) const;

    // ---- 主走廊查询面（L3 比赛逻辑）----
    float TotalLength() const;
    Vec3 PositionAt(float distance) const;
    Vec3 ForwardAt(float distance) const;
    float CurvatureAt(float distance) const;
    // 剖面中 Road 类表面（沥青 + 标线 + 路缘 + 沥青缓冲）的总宽。
    float WidthAt(float distance) const;
    float ProjectDistance(const Vec3& worldPos, float hint = -1.f) const;
    bool InDrsZone(float distance) const;
    Vec3 StartPosition(int gridSlot) const;
    Quat StartRotation() const;
    // 任意走廊上某弧长处的朝向（pit / 桥面一样用）。StartRotation 只服务发车格，
    // 它取的是"终点前 8 m"的切线，别拿它给别的走廊摆车。
    Quat RotationAt(int corridorId, float distance) const;

    // ---- 多走廊 / 几何查询 ----
    int CorridorCount() const { return static_cast<int>(corridors_.size()); }
    const TrackCorridor& CorridorAt(int id) const;
    Vec3 PositionAt(int corridorId, float distance) const;
    Vec3 ForwardAt(int corridorId, float distance) const;
    float CurvatureAt(int corridorId, float distance) const;
    float ProjectDistance(int corridorId, const Vec3& pos, float hint = -1.f) const;
    bool InZone(ZoneKind kind, float distance, int corridorId = 0) const;
    ProfileHit ProfileAt(int corridorId, float distance, float lateral) const;
    // 命中点的材质索引；-1 = 不在任何走廊的剖面范围内。
    int SurfaceAt(const Vec3& worldPos, int corridorId = 0) const;
    // 点落在哪个走廊上（主赛道 0 / pit lane 1 / 桥上桥下…）。多层道路靠"与
    // 该层剖面表面的高度差最小"区分；返回 -1 = 不在任何走廊剖面范围内。
    int CorridorIdAt(const Vec3& worldPos, float maxVerticalError = 2.0f) const;
    // 剖面最外边界离中线的横向距离（地形混合带宽、AI 走廊边界）。
    float ProfileReach(int corridorId, float distance) const;

    // 墙/护栏：要素表按走廊弧长展开成逐样品的条带，越界或空区间返回空。
    const std::vector<WallStrip>& Walls() const { return wallStrips_; }

    // 地形在 (x,z) 的构建高度：走廊剖面**底下**一层薄壳，随横向距离向外平滑过渡
    // 到作者地形。渲染构建器与门禁读同一份——"地形压在路面上"这类问题只能在这里
    // 断言，看网格是看不出来的。
    float TerrainHeightAt(float x, float z) const;

    void Render(IRenderer& renderer) const;

private:
    struct Draw {
        MeshHandle mesh = kInvalidMesh;
        TextureHandle texture = kInvalidTexture;
    };

    void Resample(const MapData& map, float spacing);
    void BuildCollision(const MapData& map, IPhysicsWorld& world);
    void BuildGeometry(const MapData& map, IRenderer& renderer);
    void ExpandWalls(const MapData& map);
    void FindSample(const TrackCorridor& c, float distance, size_t& index, float& t) const;
    const TrackCorridor& Main() const;

    // 地形混合：所有参与混合的走廊样品摊平成一张表，(x,z) 最近点查询。
    struct TerrainRef {
        Vec3 position;
        Vec3 right;
        float reach = 0.f;
        float blend = 30.f;        // 该样品与远景地形的过渡长度
        // 该样品横断面的**最低点**（相对中线）。地形基准用它，不用"该横向偏移处
        // 的高度"：后者在路缘台阶、缓冲带坡度变化处有折点，10 m 网格的直边会从
        // 折点上方切进路面（真机上就是"弯道外侧草地浮在路肩上"）。最低点沿 u 是
        // 连续的，横向是常数，格子的直边永远压不出路面。
        float lowDh = 0.f;
        int corridor = 0;
    };

    // 作者地形高度柱的双线性插值（没有网格时返回 0）。
    float GridHeightAt(float x, float z) const;
    bool hasGrid() const { return gridX_.size() >= 2 && gridZ_.size() >= 2; }

    std::vector<TrackCorridor> corridors_;
    std::vector<BandDef> bands_;
    std::vector<Material> materials_;
    std::vector<WallStrip> wallStrips_;
    std::vector<BodyHandle> bodyHandles_;
    std::vector<Draw> draws_;
    std::vector<TextureHandle> textures_;
    std::vector<TerrainRef> terrainRefs_;
    // 地形高度柱在 Resample 时拷一份：TerrainHeightAt 要能独立算，不回头找 MapData。
    std::vector<float> gridX_, gridZ_, gridY_;
    float spacing_ = 4.f;
    float totalLength_ = 0.f;
};

}  // namespace apex
