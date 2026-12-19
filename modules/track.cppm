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
// V4-P1 再进一步：横向细分**做一次**（Tessellate → TrackCell），网格与碰撞
// 消费同一份格子；细分规则只存在一处，两边不可能各自漂移。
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
    // 写图元之前先占位。顶点是 4 个一批推的：如果第 2 个顶点才触发分块，前 2 个
    // 留在旧块、返回的索引又是从 0 开始，那个三角形就跨了块，成了一片垃圾。
    void Reserve(size_t vertices);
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
    float offsetEnd = 0.f;    // 沿 u 线性从 offset 过渡到它（见 core.cppm WallSegment）
    float u0 = 0.f, u1 = 0.f; // 要素区间：offset 的插值按它归一化
    size_t firstSegment = 0;
    size_t lastSegment = 0;   // 含
    int wall = -1;            // 来自 map.walls 的下标（门禁要按要素核对有没有丢段）

    // 该弧长处的横向偏移：offset → offsetEnd 过渡（区间按要素自己的 u0..u1
    // 归一化）。**用 smoothstep 而不是线性**：剖面参数在关键帧之间也是
    // smoothstep，墙的偏移只有走同一条曲线，墙位置才稳得住；线性偏移会在缓冲带
    // 收放的中间段跟平台外沿错开好几米（实测墙内壁压进路面 6.7 m）。
    float OffsetAt(const TrackCorridor& c, float distance) const {
        const float span = u1 - u0;
        const float t = (span > 1e-6f && c.length > 1e-6f)
                            ? Clampf((distance / c.length - u0) / span, 0.f, 1.f)
                            : 0.f;
        const float s = t * t * (3.f - 2.f * t);
        return offset + (offsetEnd - offset) * s;
    }
};

// 标线要素展开成"逐段"的条带（V4-P2）：与墙同一套归属规则（段中点落在谁的
// 区间里），横向范围以米给出、读同一个 CrossProfile 求高度。所以标线永远贴在
// 它所在的那块表面上——倾角/路拱下不会悬空（v3 的 DrsLine 是拿 sample.right
// 直接横过去的，8° 倾角里两端高差 2 m 以上）。
struct MarkingStrip {
    int corridor = 0;
    MarkingKind kind = MarkingKind::Solid;
    int material = 0;
    int material2 = -1;
    float u0 = 0.f, u1 = 0.f;               // 要素的精确区间（网格按弧长裁两端）
    float lateral0 = 0.f, lateral1 = 0.f;   // 已钳到该段剖面的横向范围内
    size_t firstSegment = 0;
    size_t lastSegment = 0;                 // 含
    int marking = -1;                       // 来自 map.markings 的下标
};

// 整张地图的**唯一表面函数**（V4-P2，docs/track-v4.md §4.4）：剖面以内取剖面，
// 剖面外沿之外取剖面的解析外延（继续最外带的坡度），再按 params.blend 过渡到
// 作者地形。网格、道具落点、查询面都读它，所以"地形压在路面上"在结构上不可能。
struct SurfacePoint {
    float height = 0.f;       // 世界高度
    int material = 0;         // 材质索引（剖面外 = 该侧最外带的材质）
    int corridor = -1;        // 覆盖该点的走廊（-1 = 只有作者地形）
    float lateral = 0.f;      // 相对中线的横向偏移（剖面内已钳到范围内）
    float blendT = 0.f;       // 剖面外：0 = 还是路面外延，1 = 完全是作者地形
    bool onProfile = false;   // true = 落在某条走廊的剖面范围内
};


// 作者折点的弧长比例（0..1）：剖面关键帧的 u 与它必须是同一个数，否则作者把
// 关键帧写在"第 12 个折点"上，运行时却落在别处。Resample 与 mapconv --upgrade
// 都调这一个函数。
std::vector<float> KnotFractions(const Corridor& corridor);

// 地形网格步长（米）。构建器与"地形会不会压到路面上"的门禁读同一个数——
// 顶点都压在剖面之下不代表三角形也一样，格子越粗直边越容易切进路面。
constexpr float kTerrainMeshStep = 10.f;

// 平台外沿之外，地面比"解析外延"再低这么多。2 cm 不是审美：网格的直边跨在
// 外沿上时插值出来的三角形会以毫米级顶到路面（实测 2 mm / 3 个采样点），留
// 2 cm 就再也碰不到。P0 这里是 20 cm（薄壳一路铺到外沿），那正是"草地比路肩
// 外沿低一截"的来源。门禁的允许落差也读它。
constexpr float kTerrainApronDroop = 0.02f;

// ---- 细分与静态体预算（V4-P1，docs/track-v4.md §4.2）------------------------
//
// 唯一的误差常量：一格（或一条合并出来的长条盒）四个角的**扭转**上限，米。
// 扭转 = (a + d - b - c) 在面法线上的投影——四条边合不上平面的那个量。发出去
// 的平面（网格三角形 / 碰撞块顶面）到四个角的距离是扭转的一半，所以形面误差
// ≤ kChordError/2 = 2.5 mm，与 P0 打平时实测的 2.5 mm 同量级。这个数不能拿块数
// 去换：放宽到 1 cm 时真车行为就变了（上海那张图的转向门禁从 −6.4° 翻到 +11.9°）。
// 要不要横向切开、两块能不能并成一块、采样间距够不够、门禁判多少，都只读这
// 一个数。v3 的病根是"网格一套细分规则、碰撞另一套，两边必须一致"靠人记；
// v4 把细分做成一次求值（Tessellate），两个构建器消费的是同一份 TrackCell。
constexpr float kChordError = 0.005f;   // 米

// 碰撞块沿 u 的长度上限。实际长度由曲率与 kChordError 决定（弯道上盒子摆直
// 以后中间会外鼓 L²/8R），这个上限只管"直道别把盒子拉太长"。
constexpr float kSlabMaxLen = 12.f;     // 米

// 合并块的**横向超覆盖**预算（米）。弯道里的路面是弯的，盒子是直的：摆直以后
// 盒子在弯心一侧必然多盖一点（多盖多少由合并时量到的外鼓量决定，盒子的横向
// 尺寸就按它撑出去，所以永远不会在路沿外侧留缝——缝里没碰撞体，轮子会掉到
// 2.5 m 下的安全平面）。这个常量管的是"多出来的这块不可见碰撞面允许多大"。
constexpr float kSlabBulge = 0.10f;        // 米

// 合并块实际会压进**隔壁带**的深度上限（米）。它比 kSlabBulge 大一点：盒子
// 的横向尺寸是"四角在自身横向轴上投影的并集"，而合并块两端的角在横向上本来
// 就差一个外鼓量，所以实际侵入 = 缝补 5 mm + 外鼓 ≤100 mm + 端部投影差。
// 实测测试赛道收尾处那条 0.22 m 宽的砾石带：侵入 0.11 m，中点读到的是隔壁
// 草带的平面。**窄于 2×这个值的带没法宣誓自己的表面类**——门禁据此排除，
// 而这是"允差必须按侧对称、不许留缝"的必然代价（去掉内侧允差实测留 5.4 m 深
// 的缝，见 section: no holes on the band boundaries）。
constexpr float kSlabSeamIntrusion = 0.15f;   // 米

// 一个细分格：带 band 的第 slice 片，沿样品段 segment（样品 i → i+1）。
// 网格的四边形、碰撞的斜盒都从这里取四角，所以"看着是坡、开着是平的"在
// 结构上不可能——它们是同一组点。
struct TrackCell {
    int corridor = 0;
    int band = 0;              // 0..kBandQuadCount-1
    int slice = 0;             // 带内横向切片序号
    int sliceCount = 1;        // 该带在这一段上切成几片
    size_t segment = 0;        // 段号 = 样品 i → i+1（闭环末段回到样品 0）
    float d0 = 0.f, d1 = 0.f;  // 段的弧长区间（顶点色的交替周期用）
    float twist = 0.f;         // |(a + d - b - c)·n|，已切到 ≤ kChordError
    float u0 = 0.f, u1 = 0.f;  // 横向 UV（按整条剖面外沿归一）
    Vec3 corner[4];            // a,b = 段首左/右；c,d = 段末左/右
    Vec3 normal;               // 面法线（已翻到 +y）
    int material = -1;
};

// 一块静态体收尾的原因。门禁据此证明"合并是贪心的"：每一块的下一格都真的
// 会被某条上限挡住，而不是提前收工把块数刷上去。
enum class SlabLimit : uint8_t {
    None = 0,    // 车道走完了（走廊终点）
    Span = 1,    // 撞到 kSlabMaxLen
    Twist = 2,   // 出平面高度超 kChordError：累积扭转，或纵向起伏（跨过参数渐变段）
    Bulge = 3,   // 横向超覆盖超 kSlabBulge：弯道外鼓（L²/8R），或带宽沿 u 漂移
    Split = 4,   // 横向切片数跨了阶梯一档 / 车道断开
};

// 一条合并出来的长条盒：同一条车道（走廊 × 带 × 切片）上首尾相接、平面偏离
// 在 kChordError 以内的若干格并成一块。门禁按 (corridor, band, slice) 分组
// 数块数，所以"多少块"是可数的，不是估的。
struct SlabRun {
    int corridor = 0;
    int band = 0;             // 墙的块用墙要素下标（map.walls 的序号）
    int slice = 0;            // 墙的块用侧别（0 左 / 1 右）
    bool wall = false;
    int cells = 0;            // 并了几格（墙是几段）
    float covered = 0.f;      // 覆盖的弧长
    float span = 0.f;         // 盒子的长度（≤ kSlabMaxLen）
    SlabLimit stop = SlabLimit::None;
};

class Track {
public:
    // 全量构建（同步）。可对已有 Track 再次调用：先释放旧网格。
    void Build(const MapData& map, IPhysicsWorld& world, IRenderer& renderer);

    // 线程安全的一半：重采样 + 静态碰撞 + 语义区。不碰渲染器，可由后台线程
    // 用私有 world 跑。只在新建/Dispose 后的 Track 上有效（体是累加的）。
    void BuildOffline(const MapData& map, IPhysicsWorld& world);

    // 只做重采样 + 细分，不建碰撞体也不出网格（V4-P3）：`mapconv --preview` 要
    // 报"哪里的细分不够"，不该为了一个数值去造一个物理世界。Cells() 之后可用。
    void BuildTessellation(const MapData& map);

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
    // 整张地图唯一的表面函数：剖面内给剖面，剖面外给解析外延 + 作者地形。
    // corridorId < 0 时按"与该层剖面高度的差最小"选层（多层道路），找不到覆盖
    // 它的剖面就退到地形（此时 corridor = -1、onProfile = false，仍然有答案）。
    // L3 的落点/判罚、道具落点、地形网格与门禁都读这一个函数。
    SurfacePoint SurfacePointAt(const Vec3& worldPos, int corridorId = -1) const;
    // 点落在哪个走廊上（主赛道 0 / pit lane 1 / 桥上桥下…）。多层道路靠"与
    // 该层剖面表面的高度差最小"区分；返回 -1 = 不在任何走廊剖面范围内。
    int CorridorIdAt(const Vec3& worldPos, float maxVerticalError = 2.0f) const;
    // 剖面最外边界离中线的横向距离（地形混合带宽、AI 走廊边界）。
    float ProfileReach(int corridorId, float distance) const;

    // 墙/护栏：要素表按走廊弧长展开成逐样品的条带，越界或空区间返回空。
    const std::vector<WallStrip>& Walls() const { return wallStrips_; }

    // 标线：同一套要素展开（V4-P2）。网格与门禁读同一份，所以"标线贴在表面上"
    // 有一个地方能断言。
    const std::vector<MarkingStrip>& Markings() const { return markingStrips_; }

    // 细分格：网格与碰撞的**唯一**几何来源（v4 §4.2 的"一次求值、两边消费"）。
    // 每格已经被切到 |出平面扭转| ≤ kChordError，所以两个构建器都不再自己做
    // 细分——"两套细分规则必须一致"这条最易破的约定也就不存在了。
    const std::vector<TrackCell>& Cells() const { return cells_; }
    // 合并出来的静态体清单（门禁数预算；墙的块 band = -1）。
    const std::vector<SlabRun>& Slabs() const { return slabRuns_; }

    // 渲染用的**顶点法线**：网格构建器与门禁读同一个函数（V4-P8）。
    // corner 顺序同 TrackCell::corner：0=a 左首、1=b 右首、2=c 左末、3=d 右末。
    // 现阶段返回格子平面法线（= 四个角同一个值，也就是"一格一个法线铺满四角"）；
    // R2 改成解析法线后，同一处曲面在相邻格共享角点上会得到**同一个法线**，
    // 沿 u 的折痕才消失（docs/track-surface-rework.md §3.3，never-again AP-08）。
    Vec3 CellCornerNormal(const TrackCell& cell, int corner) const;

    // 安全平面（floorY − 2.5 那张兜底地板）的 body。门禁据此断言"正常驾驶时
    // 任何轮子的任何接触点都不得出现在它上面"（docs/track-surface-rework.md §3.6）：
    // 打到它就是几何有洞，不是"正常的下限"。
    BodyHandle SafetyPlaneBody() const { return safetyPlane_; }

    // 地形网格在 (x,z) 的高度（V4-P2：SurfacePointAt 的网格版）。
    //   - 平台以内：表面函数 - kTerrainShell（网格要在路面底下，别和路面抢 z）
    //   - 平台之外：表面函数本身（= 解析外延 + 作者地形），所以草地与路肩外沿
    //     齐平，不再有那一圈 20 cm 的台阶
    // 渲染构建器与门禁读同一份——"地形压在路面上"这类问题只能在这里断言。
    float TerrainHeightAt(float x, float z) const;

    void Render(IRenderer& renderer) const;

private:
    struct Draw {
        MeshHandle mesh = kInvalidMesh;
        TextureHandle texture = kInvalidTexture;
    };

    void Resample(const MapData& map, float spacing);
    void Tessellate();
    void BuildCollision(const MapData& map, IPhysicsWorld& world);
    void BuildGeometry(const MapData& map, IRenderer& renderer);
    void ExpandWalls(const MapData& map);
    void ExpandMarkings(const MapData& map);
    void FindSample(const TrackCorridor& c, float distance, size_t& index, float& t) const;
    const TrackCorridor& Main() const;

    // 地形混合：所有参与混合的走廊样品摊平成一张表，(x,z) 最近点查询。
    struct TerrainRef {
        Vec3 position;
        Vec3 right;
        Vec3 forward;              // 水平切线：判断"这个样品是否贴着这条边"
        float cover = 6.f;         // 该样品能代表这条边的纵向半径（≈ 2 × 样品间距）
        float reach = 0.f;
        float blend = 30.f;        // 该样品与远景地形的过渡长度
        // 该样品横断面的**最低点**（相对中线）。平台以内（网格在路面底下那层）
        // 用它：路缘台阶、缓冲带坡度变化都是折点，用"该横向偏移处的高度"时
        // 10 m 网格的直边会从折点上方切进路面（真机：弯道外侧草地浮在路肩上，
        // 实测冒头 0.22 m）。最低点横向是常数、沿 u 连续，直边压不出路面。
        float lowDh = 0.f;
        // 平台外沿（左右各一个）的横向位置与外延坡度：V4-P2 的"地形 = 表面函数
        // 的外延"全靠这三个量。坡度取最外带自身的坡度（缓冲带本来就往下走），
        // 所以地面出了平台就顺着路肩的坡继续，不是突然变水平。
        float edgeLat[2] = {0.f, 0.f};
        float edgeDh[2] = {0.f, 0.f};
        float slope[2] = {0.f, 0.f};
        int corridor = 0;
    };

    // 作者地形高度柱的双线性插值（没有网格时返回 0）。
    float GridHeightAt(float x, float z) const;
    bool hasGrid() const { return gridX_.size() >= 2 && gridZ_.size() >= 2; }

    // (x,z) 落在哪个样品的哪一侧、外边多少米。TerrainHeightAt 与 SurfacePointAt
    // 共用它——两处各写一套"最近样品"算法，才会有"门禁量的是 A、网格画的是 B"。
    struct GroundLoc {
        const TerrainRef* ref = nullptr;
        float lateral = 0.f;
    };
    GroundLoc LocateGround(float x, float z) const;
    // 平台外沿之外的解析外延（相对中线的高差）。坡度向上时钳平：地面不会从
    // 路肩外侧长起来。
    float ApronDh(const TerrainRef& r, bool leftSide, float lateralAbs) const;

    std::vector<TrackCorridor> corridors_;
    std::vector<BandDef> bands_;
    std::vector<Material> materials_;
    std::vector<WallStrip> wallStrips_;
    std::vector<MarkingStrip> markingStrips_;
    std::vector<TrackCell> cells_;
    std::vector<SlabRun> slabRuns_;
    std::vector<BodyHandle> bodyHandles_;
    BodyHandle safetyPlane_ = kInvalidBody;
    std::vector<Draw> draws_;
    std::vector<TextureHandle> textures_;
    std::vector<TerrainRef> terrainRefs_;
    // 地形高度柱在 Resample 时拷一份：TerrainHeightAt 要能独立算，不回头找 MapData。
    std::vector<float> gridX_, gridZ_, gridY_;
    float spacing_ = 4.f;
    float totalLength_ = 0.f;
};

}  // namespace apex
