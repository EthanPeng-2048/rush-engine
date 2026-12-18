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
// 硬规则（docs/track-v3.md §4.1）：网格与碰撞都只通过剖面求值取几何，任何
// 构建器都不得自己推算横向偏移或高度。v2 的"视觉与碰撞双写"因此在结构上不存在。
//
// 一个 corridor（走廊）= 一条可按弧长查询的中心线 + 每样品引用的剖面。
// corridors[0] 是主赛道，L3 的比赛逻辑只用它的查询面。

export namespace apex {

// 采样后的走廊样品。distance 由弧长求出（等间距）。
struct TrackSample {
    Vec3 position;
    Vec3 forward;        // 单位切线
    Vec3 right;          // 水平右向（未含坡度/倾角修正）
    float distance = 0.f;
    int section = 0;     // CrossSection 索引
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

// 剖面求值结果。inside=false 表示超出最外折点（交给地形/护栏处理）。
struct ProfileHit {
    float height = 0.f;   // 世界高度
    int material = 0;     // 命中段的材质索引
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
    // 剖面最外折点离中线的横向距离（地形混合带宽、AI 走廊边界）。
    float ProfileReach(int corridorId, float distance) const;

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

    // 相邻样品之间按归一化横向参数对齐的两份剖面。
    struct AlignedProfile {
        std::vector<float> l;                  // 归一化横向参数（升序并集）
        std::vector<float> latA, dhA, latB, dhB;
        std::vector<int> material;             // size() = l.size() - 1
        bool valid = false;
    };

    void Resample(const MapData& map, float spacing);
    void BuildCollision(const MapData& map, IPhysicsWorld& world);
    void BuildGeometry(const MapData& map, IRenderer& renderer);
    AlignedProfile AlignProfiles(int corridorId, size_t sampleIndex) const;
    void FindSample(const TrackCorridor& c, float distance, size_t& index, float& t) const;
    const TrackCorridor& Main() const;

    // 地形混合：所有参与混合的走廊样品摊平成一张表，(x,z) 最近点查询。
    struct TerrainRef {
        Vec3 position;
        Vec3 right;
        float reach = 0.f;
        int section = 0;
        int corridor = 0;
    };

    // 剖面在某个横向偏移处的高差（超出折点范围就取端点值）。
    float ProfileDhAt(int section, float lateral) const;
    // 作者地形高度柱的双线性插值（没有网格时返回 0）。
    float GridHeightAt(float x, float z) const;
    bool hasGrid() const { return gridX_.size() >= 2 && gridZ_.size() >= 2; }

    std::vector<TrackCorridor> corridors_;
    std::vector<CrossSection> sections_;   // Resample 时从 MapData 拷一份，Track 自足
    std::vector<Material> materials_;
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
