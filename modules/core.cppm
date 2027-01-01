module;
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
#include <exstl/errors.hpp>
#include <exstl/error_macros.hpp>

export module rush.engine.core;

export namespace apex {


// Engine-agnostic math types. Render/physics backends convert to their own
// representations at the boundary so core code never depends on a library.
struct Vec3 {
    float x = 0.f, y = 0.f, z = 0.f;

    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
};

inline Vec3 operator*(float s, const Vec3& v) { return v * s; }

inline float Dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline Vec3 Cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

inline float LengthSq(const Vec3& v) { return Dot(v, v); }
inline float Length(const Vec3& v) { return std::sqrt(LengthSq(v)); }

inline Vec3 Normalize(const Vec3& v) {
    const float len = Length(v);
    return len > 1e-6f ? v / len : Vec3{0.f, 0.f, 0.f};
}

// Quaternion, Hamilton convention, rotates vectors: v' = q * v * q^-1.
struct Quat {
    float x = 0.f, y = 0.f, z = 0.f, w = 1.f;

    Quat() = default;
    Quat(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}

    static Quat Identity() { return {}; }

    static Quat FromAxisAngle(const Vec3& axis, float angleRad) {
        const Vec3 n = Normalize(axis);
        const float h = angleRad * 0.5f;
        const float s = std::sin(h);
        return {n.x * s, n.y * s, n.z * s, std::cos(h)};
    }
};

inline Quat operator*(const Quat& a, const Quat& b) {
    return {
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    };
}

inline Vec3 Rotate(const Quat& q, const Vec3& v) {
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t = Cross(u, v) * 2.f;
    return v + t * q.w + Cross(u, t);
}

// Inverse of a unit quaternion is its conjugate.
inline Quat Conjugate(const Quat& q) { return {-q.x, -q.y, -q.z, q.w}; }

inline Vec3 RotateInv(const Quat& q, const Vec3& v) { return Rotate(Conjugate(q), v); }

struct Transform {
    Vec3 position;
    Quat rotation;
};

inline Vec3 TransformPoint(const Transform& t, const Vec3& p) {
    return Rotate(t.rotation, p) + t.position;
}

inline Vec3 TransformDirection(const Transform& t, const Vec3& d) {
    return Rotate(t.rotation, d);
}

// 从正交基构造四元数（参数是列：x/y/z 方向）。碰撞斜盒要贴合路面段的真实
// 平面取向——倾角（roll）+ 坡度（pitch）+ 航向（yaw）用三次轴角拼出来的顺序
// 会引入误差，直接给基更准也更省。
inline Quat QuatFromBasis(const Vec3& bx, const Vec3& by, const Vec3& bz) {
    const float m00 = bx.x, m01 = by.x, m02 = bz.x;
    const float m10 = bx.y, m11 = by.y, m12 = bz.y;
    const float m20 = bx.z, m21 = by.z, m22 = bz.z;
    const float trace = m00 + m11 + m22;
    if (trace > 0.f) {
        const float s = std::sqrt(trace + 1.f) * 2.f;
        return Quat{(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s};
    }
    if (m00 > m11 && m00 > m22) {
        const float s = std::sqrt(1.f + m00 - m11 - m22) * 2.f;
        return Quat{0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s};
    }
    if (m11 > m22) {
        const float s = std::sqrt(1.f + m11 - m00 - m22) * 2.f;
        return Quat{(m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s};
    }
    const float s = std::sqrt(1.f + m22 - m00 - m11) * 2.f;
    return Quat{(m02 + m20) / s, (m12 + m21) / s, 0.25f * s, (m10 - m01) / s};
}

// Stores the 4x4 matrix M with M * (p, 1) == TransformPoint(t, p) as 16
// floats in row-major order (out[row*4 + col]). This matches raylib's Matrix
// aggregate member order (m0, m4, m8, m12, m1, ...), so the values can be
// copied straight into it. Getting the transpose wrong inverts the rotation
// and hides the translation in the w row, which stretches vertices wildly.
inline void TransformToMatrix(const Transform& t, float out[16]) {
    const float x = t.rotation.x, y = t.rotation.y, z = t.rotation.z, w = t.rotation.w;
    out[0] = 1.f - 2.f * (y * y + z * z);
    out[1] = 2.f * (x * y - z * w);
    out[2] = 2.f * (x * z + y * w);
    out[3] = t.position.x;
    out[4] = 2.f * (x * y + z * w);
    out[5] = 1.f - 2.f * (x * x + z * z);
    out[6] = 2.f * (y * z - x * w);
    out[7] = t.position.y;
    out[8] = 2.f * (x * z - y * w);
    out[9] = 2.f * (y * z + x * w);
    out[10] = 1.f - 2.f * (x * x + y * y);
    out[11] = t.position.z;
    out[12] = 0.f;
    out[13] = 0.f;
    out[14] = 0.f;
    out[15] = 1.f;
}

constexpr float kPi = 3.14159265358979f;
constexpr float kDegToRad = kPi / 180.f;
constexpr float kRadToDeg = 180.f / kPi;

inline float Clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float Lerp(float a, float b, float t) { return a + (b - a) * t; }
inline float Signf(float v) { return v >= 0.f ? 1.f : -1.f; }




// ---- 表面与断面（docs/track-v4.md §4）----------------------------------
// 材质是表面语义的唯一真源：物理摩擦、渲染颜色、L3 判罚都读同一处。
// SurfaceClass 是物理行为类（碰撞语义），SurfaceType 在 rush.engine.physics
// 里就是它的别名 —— 一个枚举一处定义。
enum class SurfaceClass : uintptr_t {
    None = 0,
    Road = 1,
    Grass = 2,
    Gravel = 3,
    Wall = 4,
};

struct Material {
    std::string id;                  // "asphalt" / "kerb" / "grass" ...
    float friction = 0.9f;           // 物理：库仑摩擦
    float restitution = 0.f;
    float color[4] = {1.f, 1.f, 1.f, 1.f};
    // 沿弧长交替的第二色（路缘红白、上海蓝白沥青缓冲）。period = 0 不交替。
    float altColor[4] = {1.f, 1.f, 1.f, 1.f};
    float altPeriod = 0.f;           // 米
    SurfaceClass surface = SurfaceClass::Road;
};

// ---- 横向带：固定拓扑（docs/track-v4.md §4.1）--------------------------
// 带表的顺序与数量是契约，作者只能改带的**宽度**，不能改顺序、不能增删。
// v3 的"具名断面折线 + 逐折点引用 + 归一化横向插值"因此被整条删掉：
// 两条剖面的拓扑不同 → 带被拖到别处（护栏横穿路面）这类事在结构上不存在。
//
// 横向正方向 = Cross(up, forward)：车头朝 +Z 时 +lateral 指向 +X，也就是车手
// 的左手侧。左右不对称（缓冲/堤坡）靠这个定侧，方向搞反整条赛道会镜像。
enum class BandKind : uint8_t {
    Runoff = 0,   // 缓冲带（沥青/草地/砂石都由材质表说，不在这里分）
    Kerb = 1,
    Line = 2,
    Asphalt = 3,
};

// 9 带（左外 → 右外）：runoff | runoff | kerb | line | asphalt | line | kerb | runoff | runoff
constexpr int kBandCount = 9;
// 10 个带边界之外再加中线的沥青折点（路拱/倾角在这里换向），共 11 个边界。
constexpr int kBandBoundaryCount = 11;
// 网格与碰撞的四边形数：11 个边界切出 10 格。
constexpr int kBandQuadCount = kBandBoundaryCount - 1;

struct BandDef {
    BandKind kind = BandKind::Runoff;
    int material = 0;     // Material 索引
};

// 默认带表（作者源没写 bands.csv 时用它）。材质按内置材质表的下标。
const std::vector<BandDef>& DefaultBands();

// ---- 参数场：弧长 → 剖面参数（连续，插值是契约的一部分）----------------
// 字段顺序即 .rushmap 里的 blob 顺序（docs/track-v4.md §4.5），改动要升
// format_version。单位：米 / 度；倾角正数 = +lateral 侧下沉。
struct ProfileParams {
    float halfWidthL = 8.f;    // 沥青半宽（左）
    float halfWidthR = 8.f;    // 沥青半宽（右）
    float lineWidth = 0.25f;   // 边线宽（两侧同宽：线是画上去的，不随位置变）
    float camber = 0.10f;      // 路拱：中线到沥青边的高差
    float bankDeg = 0.f;       // 倾角
    float kerbWidth = 0.f;
    float kerbRise = 0.f;      // 路缘石相对平台平面抬高
    float runoffInnerL = 0.f;  // 左内侧缓冲宽（贴路缘）
    float runoffInnerR = 0.f;
    float runoffOuterL = 0.f;  // 左外侧缓冲宽（贴地形）
    float runoffOuterR = 0.f;
    // 每条缓冲带各自的下沉量：真实赛道里"草坡缓、砂石陡"是常态，一个总落差
    // 表达不了两段不同的坡（v3 的测试赛道里砂石段有 19% 的坡）。
    float runoffDropInL = 0.f;   // 左内侧缓冲的落差
    float runoffDropInR = 0.f;
    float runoffDropOutL = 0.f;  // 左外侧缓冲的落差
    float runoffDropOutR = 0.f;
    float blend = 30.f;        // 与远景地形的过渡长度（米），替代 v3 的魔法常数
};
constexpr int kProfileParamCount = 16;

// 一个横断面：带边界与相对中线的高差。网格与碰撞都只从这里取几何。
struct CrossProfile {
    float lateral[kBandBoundaryCount] = {};   // 严格升序
    float dh[kBandBoundaryCount] = {};        // 相对中线平面（负 = 下沉）
    int material[kBandCount] = {};            // 带表材质
    bool valid = false;
};

// 参数 + 带表 → 横断面。v4 的唯一几何生成函数：网格、碰撞、查询、地形都走它。
CrossProfile EvaluateProfile(const ProfileParams& p, const std::vector<BandDef>& bands);

// 横断面上某个横向偏移处的取值（越界钳到端点，inside=false）。
struct ProfileValue {
    float dh = 0.f;          // 相对中线的高差
    int material = 0;        // 该格所属带的材质
    float lateral = 0.f;     // 钳到剖面范围内的横向偏移
    bool inside = false;
};
ProfileValue SampleCrossProfile(const CrossProfile& profile, float lateral);

// 第 quad 格（0..kBandQuadCount-1）属于哪条带（沥青被中线切成两格）。
int ProfileQuadBand(int quad);

// 剖面关键帧：u = 归一化弧长；相邻关键帧之间逐参数 smoothstep。
struct ProfileKey {
    float u = 0.f;
    ProfileParams params;
};

// 走廊控制点：稀疏折点，v4 不逐点引用剖面（剖面是 u 的函数）。
struct CorridorPoint {
    Vec3 position;
};

enum class ZoneKind : int {
    Drs = 0,
    PitSpeed = 1,
    Sector = 2,
    RunoffLeft = 3, RunoffRight = 4,
};

// 语义区：按所属走廊的弧长比例（0..1）。
struct Zone {
    ZoneKind kind = ZoneKind::Drs;
    float startFrac = 0.f, endFrac = 0.f;
    int material = -1; // Optional outer runoff override
};

// 走廊：主赛道 / pit lane。open 走廊（pit）不首尾相连。
// 剖面不再挂在折点上：它是 u 的连续函数（profile 关键帧），所以"某两个样品
// 带不同的剖面"这件事不存在，收尾段也就没有台阶（v4 修掉的真机症状之二）。
struct Corridor {
    std::string name;
    std::vector<CorridorPoint> points;   // 控制点，≥3
    std::vector<ProfileKey> profile;     // 关键帧，按 u 升序，≥1
    std::vector<Zone> zones;
    bool closed = true;
    bool terrainBlend = true;   // false = 不参与地形混合（上跨桥/隧道）
    // 计时线（起终点线）在本走廊弧长上的位置（米，0 ≤ lapLine < 周长）。
    // **它与 u=0 是两件事**：u=0 只是参数原点（数值约定），计时线是赛道上的一
    // 个物理特征。上赛的 OSM 折线起点本来就在真实计时线上，作者却把 u=0 挪到
    // 它之后 312 m（`tools/make_shanghai_intl.py` 的 rotate_to_origin），于是
    // "原点"与"线"分家。旧口径拿"d 越过 0"当越线，圈时/进度/发车格就整体偏
    // 312 m（docs/lap-sim-trace.md §2）。缺省 0 = 线在原点（老地图的行为）。
    float lapLine = 0.f;
};

// 弧长比例处的剖面参数。closed 走廊在首尾之间**循环**插值（0 与 1 是同一个
// 断面），open 走廊两端钳住——这是发车线折痕的根治点。
ProfileParams ParamsAtFraction(const Corridor& corridor, float u);

// 墙/护栏的侧别。both = 两侧各一道（同一个要素展开成两道）。
enum class WallSide : uint8_t {
    Left = 0,
    Right = 1,
    Both = 2,
};

// 墙/护栏是一个**要素**：有起止的区间 + 侧别 + 位置。它不在剖面里，所以
// 不可能被"横向插值"拖到路面上（v4 修掉的真机症状之一）。
// offset = 该侧平台外沿之外的额外偏移（米，可为负 = 往赛道侧收）；墙从内壁向外
// 长 thickness。`offsetEnd` 是 u1 处的偏移，两者之间按弧长**线性**过渡——真实
// 赛道的护栏就是这样：主直道贴着赛道边（平台外沿却在 12 m 外的缓冲带边缘），
// 入弯时再平滑地让到缓冲带外沿。没有这个字段时墙只能整段一个偏移，缓冲带一变宽
// 就把护栏拽着一起走（真机症状：pit 入口前"护栏朝内收口"）。
struct WallSegment {
    int corridor = 0;
    float u0 = 0.f, u1 = 0.f;   // 归一化弧长区间
    WallSide side = WallSide::Both;
    float offset = 0.f;
    float offsetEnd = 0.f;
    float height = 1.1f;
    float thickness = 0.6f;
    int material = 0;
};

// 标线也是**要素**（docs/track-v4.md §4.3）：走廊上的弧长区间 + 横向范围 + 材质。
// v3 的 Marking 是"主走廊上的一个比例点 + 宽/长两个参数"，于是三件事只能靠人记：
//   - 只能落在主走廊上（pit 入口线画不出来）；
//   - 画的时候沿 sample.right 一横，倾角/路拱下整条线悬在路面上方（v3 的
//     DrsLine 直接把"横向中心偏移"当半宽用，宽度跟着剖面走）；
//   - "多宽"和"哪两条带之间"没有关系，作者改半宽要顺手改标线。
// 要素表读的是同一个 CrossProfile，所以标线永远贴在它所在的那块表面上。
enum class MarkingKind : uint8_t {
    Solid = 0,     // 单色横带（DRS 线 / 分区线 / pit 入口线）
    Checker = 1,   // 起跑格：横向按格交替 material / material2
};

struct MarkingSegment {
    int corridor = 0;
    float u0 = 0.f, u1 = 0.f;              // 归一化弧长区间，u1 > u0（不跨收尾段）
    MarkingKind kind = MarkingKind::Solid;
    float lateral0 = 0.f, lateral1 = 0.f;  // 横向范围（米，相对中线），lateral1 > lateral0
    int material = 0;
    int material2 = -1;                    // Checker 的第二色；-1 = 与 material 同色
};

// 整数中心的轴对齐盒，供 props 持久化碰撞用（运行时见 §12：只存不建）。
struct BoxCollider {
    Vec3 center;
    Vec3 halfExtents;
};

// 放置物原型：程序化几何（builtin >= 0）或内嵌网格（builtin == -1）二选一。
// 内嵌网格字段与 v2 建筑原型一一对应（positions/normals/uvs/colors/indices/
// textureBytes 压缩字节原样保存）。
struct PropProto {
    std::string name;
    int builtin = -1;                  // 0 = tree；-1 = 用下面内嵌网格
    std::vector<float> positions;      // 3 per vertex
    std::vector<float> normals;        // 3 per vertex
    std::vector<float> uvs;            // 2 per vertex（空 = 无贴图）
    std::vector<uint8_t> colors;       // 4 RGBA per vertex
    std::vector<uint32_t> indices;
    std::vector<uint8_t> textureBytes;
    std::vector<uint8_t> normalBytes, armBytes;
    std::vector<BoxCollider> colliders;   // 仅持久化
};

struct PropInstance {
    int proto = 0;
    Vec3 position;          // y 是地形相对偏移
    float yawDeg = 0.f;
    float scale = 1.f;
};

// 一条赛道一种天光：清屏渐变 / 雾 / 方向光都从这里取。
struct Environment {
    float skyTop[3] = {0.35f, 0.55f, 0.82f};
    float skyBottom[3] = {0.80f, 0.87f, 0.93f};
    float fogColor[3] = {0.78f, 0.83f, 0.88f};
    float fogDensity = 0.0012f;        // 0 = 无雾
    float sunDir[3] = {0.42f, 0.78f, 0.22f};   // 光行进的方向
    float sunIntensity = 1.f;
    float ambient[3] = {0.30f, 0.33f, 0.37f};
};

// 作者没写 environment.csv 时的天光（V4-P4）。渲染端与工具读同一份：以前"没有
// environment"意味着清屏色写死在渲染后端里，于是同一张图在门禁与真机上不是一种光。
Environment DefaultEnvironment();

// Key-value config persisted next to the EXE as config.rushconf (KVRec).
// Section/key API is unchanged for game code; storage is KVRec under the hood.
class Config {
public:
    // Test/automation mode: Load() and Save() become no-ops so CLI automation
    // (--drive-test / --bench / QA shots / --dump-scene) never reads or writes
    // the user's config.rushconf. Off by default — normal play persists as
    // usual. Set once at startup before any Load/Save.
    static void SetTestMode(bool on);

    bool Load(const std::string& path);
    bool Save(const std::string& path) const;

    std::string GetString(const std::string& section, const std::string& key,
                          const std::string& fallback = "") const;
    float GetFloat(const std::string& section, const std::string& key, float fallback = 0.f) const;
    int GetInt(const std::string& section, const std::string& key, int fallback = 0) const;
    bool GetBool(const std::string& section, const std::string& key, bool fallback = false) const;

    void SetString(const std::string& section, const std::string& key, const std::string& value);

private:
    std::unordered_map<std::string, std::unordered_map<std::string, std::string>> values_;
};

// Data-driven map loaded from a .rushmap file (KVRec, format_version 4).
// Authoring goes CSV -> tools/mapconv -> <name>.rushmap; runtime only reads
// the binary form.
struct MapData {
    std::string name;

    // --- v4（docs/track-v4.md §4）：材质 + 带表 + 走廊（参数场）+ 墙要素 + props ---
    // 空 materials = 用内置缺省表（DefaultMaterials 的顺序即索引）。
    std::vector<Material> materials;
    // 空 bands = 用 DefaultBands()。带表的顺序/数量是全地图的拓扑契约。
    std::vector<BandDef> bands;
    std::vector<Corridor> corridors;      // [0] = 主赛道
    std::vector<WallSegment> walls;       // 要素表：墙/护栏
    std::vector<MarkingSegment> markings; // 要素表：标线（v4 P2：与墙同一套区间语义）
    std::vector<PropProto> propProtos;
    std::vector<PropInstance> props;
    Environment environment;
    bool hasEnvironment = false;   // 作者未写 environment.csv 时由渲染端兜底

    // Regular height-post grid (sorted unique axes + row-major heights).
    std::vector<float> gridX, gridZ;
    std::vector<float> gridY;  // gridZ.size() rows x gridX.size() cols

    bool ok = false;

    // Bilinear terrain height (gridY outside clamps to the edge value).
    float TerrainHeight(float x, float z) const;
    float MinTerrainY() const;
};

// 内置材质表：mapconv 缺省与运行时兜底读同一份，id 顺序稳定（索引即契约）。
std::vector<Material> DefaultMaterials();

// 材质表访问：map.materials 为空时返回 DefaultMaterials() 的副本引用。
const std::vector<Material>& MaterialTable(const MapData& map);

// 带表访问：map.bands 为空时返回 DefaultBands()。
const std::vector<BandDef>& BandTable(const MapData& map);

// 结构校验（作者源与写入前的统一门禁）：材质索引/带表拓扑/参数范围/关键帧
// 顺序/墙要素/语义区越界。false 时 why 给出第一条错误。
bool ValidateMap(const MapData& map, std::string& why);

// Load mapsRoot/<name>.rushmap (optional .rushmap suffix on name tolerated).
// Missing/corrupt file or corridors[0] with < 3 control points => ok=false.
// format_version != 4 直接拒绝（v3 文件请先跑 `mapconv --upgrade`）。
MapData LoadMapData(const std::string& mapsRoot, const std::string& name);

// Map basenames under mapsRoot (*.rushmap). Empty on failure.
std::vector<std::string> ListMaps(const std::string& mapsRoot);

// Write mapsRoot/<name>.rushmap from map (mapconv / editor).
bool SaveMapData(const std::string& mapsRoot, const std::string& name, const MapData& map);

// Read/write a single file path (mapconv CLI).
MapData LoadMapFromFile(const std::string& path);
bool SaveMapToFile(const std::string& path, const MapData& map);

// Authoring import: read a v4 CSV map directory (centerline/profile/bands/
// walls/materials/markings/zones/props/environment/terrain + props/*.obj).
// Used by tools/mapconv; runtime game path uses LoadMapData only. v3 源
// （track.csv/sections.csv）在这里明确报错并指向 `mapconv --upgrade`。
MapData LoadMapFromCsvDir(const std::string& dir);

// Authoring import: parse one embedded-mesh prop prototype from an OBJ file
// (plus sibling MTL texture, optional <name>.colliders.csv). Texture bytes are
// stored compressed exactly as authored. False when the file is missing or has
// no triangles.
bool LoadPropProtoFromObj(const std::string& objPath, PropProto& out);

// Data root for config.rushconf and assets/: resolved once at first use so the
// game finds its data regardless of the working directory. Search order:
//   1. current directory (normal in-tree runs)
//   2. the executable's directory (shipped layout: exe next to assets/)
//   3. the executable's parent (running build\apex-rush.exe in-tree)
// The first root containing assets/maps wins; config.rushconf lives in the same
// root so settings never split across directories.
const std::string& DataRoot();

// DataRoot() + "/" + rel ("config.rushconf", "assets/maps", ...).
std::string DataPath(const std::string& rel);


}  // namespace apex

export namespace rush {
using Error = exstl::Error;
template <typename T> using Result = exstl::Result<T>;
using exstl::check_result;
}  // namespace rush
