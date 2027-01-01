module;
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <unordered_map>
#include <vector>

export module rush.engine.render;

import rush.engine.core;

export namespace apex {


struct Vec2f {
    float x = 0.f, y = 0.f;
};

struct Color {
    float r = 1.f, g = 1.f, b = 1.f, a = 1.f;

    static Color White() { return {1.f, 1.f, 1.f, 1.f}; }
    static Color Black() { return {0.f, 0.f, 0.f, 1.f}; }
    static Color Red() { return {1.f, 0.2f, 0.2f, 1.f}; }
    static Color Green() { return {0.2f, 1.f, 0.3f, 1.f}; }
    static Color Blue() { return {0.25f, 0.5f, 1.f, 1.f}; }
    static Color Yellow() { return {1.f, 0.9f, 0.2f, 1.f}; }
    static Color Gray() { return {0.55f, 0.55f, 0.58f, 1.f}; }
    static Color DarkGray() { return {0.22f, 0.22f, 0.25f, 1.f}; }
    static Color Orange() { return {1.f, 0.55f, 0.15f, 1.f}; }
};

struct CameraDesc {
    Vec3 position{0.f, 5.f, -10.f};
    Vec3 target{0.f, 0.f, 0.f};
    Vec3 up{0.f, 1.f, 0.f};
    float fovYDeg = 65.f;
};

// Video settings applied at runtime from the settings menu. Backends
// implement what they support and ignore the rest (headless = everything).
struct VideoConfig {
    bool borderlessFullscreen = false;
    int width = 1280;
    int height = 720;
    int fpsLimit = 0;       // 0 = uncapped
    bool shadows = true;    // directional depth or fallback footprint
};

// Triangle mesh in engine-agnostic form. Winding is counter-clockwise.
struct MeshData {
    std::vector<Vec3> positions;
    std::vector<Vec3> normals;
    std::vector<float> uvs;              // 2 floats per vertex
    std::vector<uint8_t> colors;         // optional RGBA bytes per vertex
    std::vector<uint32_t> indices;
};

using MeshHandle = uint32_t;
constexpr MeshHandle kInvalidMesh = 0;

// CPU-side RGBA8 texture pixels handed to IRenderer::CreateTexture. The
// backend copies the data immediately, so the caller may free `pixels` after
// the call returns. Rows are top to bottom (origin = top-left), matching the
// UV convention (v=0 at the top of the texture).
enum class SurfaceFinish : int { Standard, Turf, Pavement, Kerb, Wire };

struct TextureData {
    int width = 0;
    int height = 0;
    const uint8_t* pixels = nullptr;
    // Optional linear RGBA8 maps matching the albedo dimensions and lifetime.
    const uint8_t* normalGL = nullptr;
    const uint8_t* arm = nullptr; // RGB = ambient occlusion, roughness, metallic
    SurfaceFinish finish = SurfaceFinish::Standard;
    int mipLevels = 1;  // packed RGBA8 levels, shared count for each present map
};

// Scratch storage for a single background upload. Returned pointers live
// until the next Prepare or destruction. Non-power-of-two images retain
// backend mip generation to preserve edge filtering.
class TexturePyramid {
public:
    TextureData Prepare(TextureData source);
private:
    std::array<std::vector<uint8_t>, 3> maps_;
};

// Decode a compressed image payload (PNG/JPG) into RGBA8 pixels (stb_image).
// The pixels are decoder-allocated: free with FreeTexturePixels after handing
// them to IRenderer::CreateTexture, which copies immediately. An empty
// TextureData means the payload was missing or undecodable.
TextureData DecodeTexture(const std::vector<uint8_t>& compressed);
void FreeTexturePixels(const uint8_t* pixels);

using TextureHandle = uint32_t;
constexpr TextureHandle kInvalidTexture = 0;

// ---------------------------------------------------------------------------
// 天空里的太阳高光（V4-P8）
//
// 天空原来只是两段纵向渐变：抬头/转身时完全看不出「光从哪个方向来」，这是假天
// 空最明显的破绽。引擎没有环境贴图通道，所以这里用**屏幕空间**的径向渐变近似：
// 把 environment.csv 的 sun_dir（两个着色器都把它当 L 用，即**指向太阳**的方向）
// 投到屏幕上，从外到内叠若干层「中心有 alpha、外沿 alpha=0」的圆。
//
// 两个后端都只从这一份计划出图（raylib 用 DrawCircleGradient 画，headless 逐像素
// 按同一公式铺）：投影和层参数只有一处，不会出现「改了一边另一边悄悄不一致」
// （AP-01）。
struct SunLayer {
    Vec2f center{};        // 屏幕像素坐标（原点左上）
    float radius = 0.f;    // 像素
    Color color{};         // rgb 固定，强度在 alpha 里；外沿 alpha 恒为 0
};

constexpr int kSunLayerCount = 6;

struct SunGlowPlan {
    bool visible = false;
    std::array<SunLayer, kSunLayerCount> layers{};
};

// 太阳在地平线以上时给出 5 层（宽雾 → 辉光 → 核心），否则 visible = false。
SunGlowPlan PlanSunGlow(const CameraDesc& camera, const Environment& env, int width, int height);

inline Vec3 SunCross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

inline float SunDot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline SunGlowPlan PlanSunGlow(const CameraDesc& camera, const Environment& env, int width,
                               int height) {
    SunGlowPlan plan;
    if (width <= 0 || height <= 0) return plan;

    // sun_dir 在着色器里就是 L（指向太阳），所以这里直接用，不要取反。
    Vec3 sun{env.sunDir[0], env.sunDir[1], env.sunDir[2]};
    const float sunLen =
        std::sqrt(SunDot(sun, sun));
    if (sunLen < 1e-5f) return plan;
    sun = {sun.x / sunLen, sun.y / sunLen, sun.z / sunLen};
    const float altitude = std::asin(Clampf(sun.y, -1.f, 1.f));
    // 太阳落在地平线以下就没有高光（这张图的「地平线」就是 fog 色那条线）。
    if (altitude <= -0.02f) return plan;

    const Vec3 forwardV{camera.target.x - camera.position.x, camera.target.y - camera.position.y,
                        camera.target.z - camera.position.z};
    const float fwdLen = std::sqrt(SunDot(forwardV, forwardV));
    if (fwdLen < 1e-5f) return plan;
    const Vec3 forward{forwardV.x / fwdLen, forwardV.y / fwdLen, forwardV.z / fwdLen};
    const Vec3 rightV = SunCross(forward, camera.up);
    const float rightLen = std::sqrt(SunDot(rightV, rightV));
    if (rightLen < 1e-5f) return plan;   // 视线与 up 平行：没有可用的屏幕基
    const Vec3 right{rightV.x / rightLen, rightV.y / rightLen, rightV.z / rightLen};
    const Vec3 up = SunCross(right, forward);

    const float halfFov = 0.5f * camera.fovYDeg * 0.017453292519943295f;
    const float tanHalfY = std::tan(halfFov);
    if (std::fabs(tanHalfY) < 1e-6f) return plan;
    const float aspect = static_cast<float>(width) / static_cast<float>(height);
    const float tanHalfX = tanHalfY * aspect;

    // 方向 → 屏幕像素。透视投影：NDC = (d·right / (d·forward · tanHalf))，屏幕 y 向下。
    const auto project = [&](const Vec3& d, Vec2f& out) {
        const float depth = SunDot(d, forward);
        if (depth <= 0.05f) return false;   // 在背后（或贴着近平面）
        const float ndcX = SunDot(d, right) / (depth * tanHalfX);
        const float ndcY = SunDot(d, up) / (depth * tanHalfY);
        out.x = (ndcX * 0.5f + 0.5f) * static_cast<float>(width);
        out.y = (0.5f - ndcY * 0.5f) * static_cast<float>(height);
        return true;
    };
    // 角半径 → 像素半径（竖直方向的角度尺度；天空的横向拉伸交给屏幕投影自然产生）。
    const auto radiusFor = [&](float angleRad) {
        return std::tan(Clampf(angleRad, 0.f, 1.5f)) / tanHalfY * (0.5f * static_cast<float>(height));
    };

    Vec2f center{};
    if (!project(sun, center)) return plan;

    // 低太阳时地平线附近才起雾：太阳越高，那圈暖色越淡（但保留一点余量）。
    const float lowerHaze = Clampf(1.f - altitude / 1.1f, 0.15f, 1.f);
    // 高光强度跟地图写的 sun_intensity 走：1.25（上海）刚好满强度。
    // APEX_SUN=0 关掉整层（A/B 截图与帧时对照用，和 APEX_MSAA 一样是 QA 旋钮）。
    const char* sunEnv = std::getenv("APEX_SUN");
    if (sunEnv != nullptr && sunEnv[0] == '0') return plan;
    const float strength = Clampf(env.sunIntensity * 0.8f, 0.f, 1.f);

    // 地平线雾块的中心：太阳的方位角，但压到地平线上方一点点。
    Vec3 horizonDir{sun.x, 0.f, sun.z};
    const float horizonLen = std::sqrt(SunDot(horizonDir, horizonDir));
    if (horizonLen < 1e-5f) horizonDir = {1.f, 0.f, 0.f};
    else horizonDir = {horizonDir.x / horizonLen, horizonDir.y / horizonLen,
                       horizonDir.z / horizonLen};
    const float hazeElev = 0.06f;
    const Vec3 hazeDir{horizonDir.x * std::cos(hazeElev), std::sin(hazeElev),
                       horizonDir.z * std::cos(hazeElev)};
    Vec2f hazeCenter{};
    const bool hazeVisible = project(hazeDir, hazeCenter);

    struct LayerSpec {
        float angle;   // 角半径（rad）
        float alpha;   // 中心 alpha（未乘强度）
        float rgb[3];
    };
    // 从外到内。最外两圈是「大气散射」：太阳在天上 50° 时，朝向它的那半片天本来
    // 就比背对它的一侧亮——半径必须够大，否则太阳一离开视锥，整片天空又变回平的
    // （实测：半径 0.3 rad 时，追车视角里只碰到视锥的一个角，等于没开）。往里
    // 依次是辉光、高光晕、日面本体。
    const LayerSpec specs[kSunLayerCount] = {
        {0.62f, 0.16f, {1.00f, 0.94f, 0.84f}},   // 大气（径向大范围）
        {0.62f, 0.11f, {1.00f, 0.92f, 0.80f}},   // 地平线暖雾（压在地平线上）
        {0.30f, 0.22f, {1.00f, 0.95f, 0.86f}},   // 大辉光
        {0.12f, 0.34f, {1.00f, 0.98f, 0.92f}},   // 中辉光
        {0.050f, 0.55f, {1.00f, 0.99f, 0.96f}},  // 高光晕
        {0.014f, 0.95f, {1.00f, 1.00f, 0.99f}},  // 日面
    };
    // 第 0、1 层同心但不同心源：0 在太阳上，1 压在地平线的同一方位。
    plan.layers[1].center = hazeVisible ? hazeCenter : center;
    plan.layers[1].radius = radiusFor(specs[1].angle);
    plan.layers[1].color = {specs[1].rgb[0], specs[1].rgb[1], specs[1].rgb[2],
                            specs[1].alpha * strength * lowerHaze};
    for (int i = 0; i < kSunLayerCount; ++i) {
        if (i == 1) continue;
        plan.layers[i].center = center;
        plan.layers[i].radius = radiusFor(specs[i].angle);
        plan.layers[i].color = {specs[i].rgb[0], specs[i].rgb[1], specs[i].rgb[2],
                                specs[i].alpha * strength};
    }
    plan.visible = true;
    return plan;
}

// Unified render interface. The game layer only talks to this, so the
// backend (raylib today, something else later) is replaceable.
// Input lives in rush.engine.input — this interface is render-only.
// Asset builders only need this subset. A loader can marshal these calls
// onto the graphics thread without exposing any frame/draw operations.
class IRenderResources {
public:
    virtual ~IRenderResources() = default;
    // 天光（V4-P4）：天空渐变、雾、方向光与环环境色都从这一份 Environment 来。
    // 后端各自决定怎么用（raylib 画渐变 + 着色器加雾；headless 只记下来给门禁读），
    // 但数据只有一个真源——地图作者写的 environment.csv。
    virtual void SetEnvironment(const Environment& environment) = 0;
    virtual MeshHandle CreateMesh(const MeshData& data) = 0;
    virtual void DestroyMesh(MeshHandle handle) = 0;
    // Upload CPU RGBA8 pixels as a GPU texture; the backend copies the data.
    // Returns kInvalidTexture on failure.
    virtual TextureHandle CreateTexture(const TextureData& data) = 0;
    virtual void DestroyTexture(TextureHandle handle) = 0;
};

class IRenderer : public IRenderResources {
public:
    virtual ~IRenderer() = default;

    virtual bool Init(int width, int height, const std::string& title) = 0;
    virtual void Shutdown() = 0;

    virtual bool ShouldClose() const = 0;
    // Frame lifecycle: BeginFrame/Clear -> BeginScene/EndScene (3D) ->
    // 2D overlay calls -> EndFrame.
    virtual void BeginFrame() = 0;
    virtual void BeginUiFrame() { BeginFrame(); }
    // Called while the scene is parked. Prepare on main, bind/unbind on
    // the single asset worker. Only texture creation may use this context.
    virtual bool PrepareTextureContext() { return false; }
    virtual bool BindTextureContext() { return false; }
    virtual void ReleaseTextureContext() {}
    virtual void BeginScene() = 0;
    virtual void EndScene() = 0;
    virtual void EndFrame() = 0;

    virtual void SetCamera(const CameraDesc& camera) = 0;
    virtual int ScreenWidth() const = 0;
    virtual int ScreenHeight() const = 0;

    virtual void ApplyVideo(const VideoConfig& video) = 0;
    virtual bool ShadowsEnabled() const = 0;

    // Draw a mesh. When `texture` is set, the mesh's albedo is sampled from it
    // and a lit material is applied (diffuse + specular); when it is
    // kInvalidTexture the mesh falls back to the unlit vertex-color path.
    // unlit selects baked diffuse. Raylib adds tangent-space detail,
    // specular and sun visibility without applying diffuse lighting twice.
    virtual void DrawMesh(MeshHandle handle, const Transform& transform, const Color& tint,
                          TextureHandle texture = kInvalidTexture, bool unlit = false,
                          bool twoSided = false) = 0;
    // Soft contact occlusion on a tangent plane, axes include radii in metres.
    virtual void DrawContact(const Vec3&, const Vec3&, const Vec3&, float) {}
    // Fallback footprint. Ignored while the directional depth pass is active.
    virtual void DrawMeshShadow(MeshHandle handle, const Transform& transform, float groundY,
                                const Color& tint) = 0;

    // Immediate primitives for debugging, HUD and low-poly bodies.
    virtual void DrawBox(const Vec3& halfExtents, const Transform& transform, const Color& color) = 0;
    virtual void DrawLine3D(const Vec3& start, const Vec3& end, const Color& color) = 0;
    virtual void DrawGrid(int slices, float spacing) = 0;

    virtual void DrawRect2D(float x, float y, float w, float h, const Color& color) = 0;
    virtual void DrawText2D(const std::string& text, float x, float y, int size, const Color& color) = 0;
    virtual Vec2f MeasureText2D(const std::string& text, int size) const = 0;

    virtual double TimeSeconds() const = 0;
    virtual float FrameTime() const = 0;
    virtual void CaptureScreenshot(const std::string& path) = 0;
};




// Headless renderer with no window, so the game logic (physics, race rules,
// AI) can run in automated tests and on machines without a display. Doubles
// as proof that the render layer is replaceable. Input is separate — tests
// drive it via NullInputSource + InputSystem (rush.engine.input).
class NullBackend final : public IRenderer {
public:
    // Fixed timestep reported by FrameTime(); physics runs deterministically.
    float frameDt = 1.f / 60.f;

    bool Init(int width, int height, const std::string& title) override;
    void Shutdown() override;
    bool ShouldClose() const override;
    void BeginFrame() override;
    void BeginScene() override;
    void EndScene() override;
    void EndFrame() override;
    void SetCamera(const CameraDesc& camera) override;
    void SetEnvironment(const Environment& environment) override;
    int ScreenWidth() const override;
    int ScreenHeight() const override;
    void ApplyVideo(const VideoConfig& video) override;
    bool ShadowsEnabled() const override;
    MeshHandle CreateMesh(const MeshData& data) override;
    void DestroyMesh(MeshHandle handle) override;
    void DrawMesh(MeshHandle handle, const Transform& transform, const Color& tint,
                  TextureHandle texture = kInvalidTexture, bool unlit = false,
                  bool twoSided = false) override;
    void DrawMeshShadow(MeshHandle handle, const Transform& transform, float groundY,
                        const Color& tint) override;
    TextureHandle CreateTexture(const TextureData& data) override;
    void DestroyTexture(TextureHandle handle) override;
    void DrawBox(const Vec3& halfExtents, const Transform& transform, const Color& color) override;
    void DrawLine3D(const Vec3& start, const Vec3& end, const Color& color) override;
    void DrawGrid(int slices, float spacing) override;
    void DrawRect2D(float x, float y, float w, float h, const Color& color) override;
    void DrawText2D(const std::string& text, float x, float y, int size, const Color& color) override;
    Vec2f MeasureText2D(const std::string& text, int size) const override;
    double TimeSeconds() const override;
    float FrameTime() const override;
    void CaptureScreenshot(const std::string& path) override;

    // Headless gates: the meshes this backend was handed (it keeps its own copy).
    // 绕序这类只在真机上才看得出的问题，门禁得能从这份数据里查。
    const std::unordered_map<MeshHandle, MeshData>& Meshes() const { return meshes_; }
    // 最近一次 SetEnvironment 收到的那份（门禁据此断言"天光确实来自地图"）。
    const Environment& AppliedEnvironment() const { return environment_; }
    bool EnvironmentSet() const { return environmentSet_; }

    // Debug capture: record DrawMesh calls so the composed scene can be
    // exported (DumpObj) and inspected without a GPU/window.
    bool captureDraws = false;
    void DumpObj(const std::string& path) const;

private:
    struct DrawCmd {
        MeshHandle mesh = kInvalidMesh;
        Transform transform;
        Color tint;
        TextureHandle texture = kInvalidTexture;
    };

    int width_ = 1280;
    int height_ = 720;
    VideoConfig video_;
    double time_ = 0.0;
    MeshHandle nextMesh_ = 1;
    TextureHandle nextTexture_ = 1;
    std::unordered_map<MeshHandle, MeshData> meshes_;
    struct OwnedTexture {
        int width = 0;
        int height = 0;
        std::vector<uint8_t> pixels;  // RGBA8 copy (backend owns it)
    };
    std::unordered_map<TextureHandle, OwnedTexture> textures_;
    std::vector<DrawCmd> draws_;
    Environment environment_;
    bool environmentSet_ = false;
    bool closeRequested_ = false;
};




// Raylib implementation of the render interface. All raylib types stay
// inside this class so the game layer never sees them. Input is sampled by
// RaylibInputSource (rush.engine.input), not here.
class RaylibBackend final : public IRenderer {
public:
    ~RaylibBackend() override;

    bool Init(int width, int height, const std::string& title) override;
    void Shutdown() override;
    bool ShouldClose() const override;
    void BeginFrame() override;
    void BeginUiFrame() override;
    bool PrepareTextureContext() override;
    bool BindTextureContext() override;
    void ReleaseTextureContext() override;
    void BeginScene() override;
    void EndScene() override;
    void EndFrame() override;
    void SetCamera(const CameraDesc& camera) override;
    void SetEnvironment(const Environment& environment) override;
    int ScreenWidth() const override;
    int ScreenHeight() const override;
    void ApplyVideo(const VideoConfig& video) override;
    bool ShadowsEnabled() const override;
    MeshHandle CreateMesh(const MeshData& data) override;
    void DestroyMesh(MeshHandle handle) override;
    void DrawMesh(MeshHandle handle, const Transform& transform, const Color& tint,
                  TextureHandle texture = kInvalidTexture, bool unlit = false,
                  bool twoSided = false) override;
    void DrawContact(const Vec3& centre, const Vec3& lateral, const Vec3& longitudinal,
                     float opacity) override;
    void DrawMeshShadow(MeshHandle handle, const Transform& transform, float groundY,
                        const Color& tint) override;
    TextureHandle CreateTexture(const TextureData& data) override;
    void DestroyTexture(TextureHandle handle) override;
    void DrawBox(const Vec3& halfExtents, const Transform& transform, const Color& color) override;
    void DrawLine3D(const Vec3& start, const Vec3& end, const Color& color) override;
    void DrawGrid(int slices, float spacing) override;
    void DrawRect2D(float x, float y, float w, float h, const Color& color) override;
    void DrawText2D(const std::string& text, float x, float y, int size, const Color& color) override;
    Vec2f MeasureText2D(const std::string& text, int size) const override;
    double TimeSeconds() const override;
    float FrameTime() const override;
    void CaptureScreenshot(const std::string& path) override;

private:
    struct Impl;
    Impl* impl_ = nullptr;
};


// 软件光栅化后端：没有窗口、没有 GPU、不碰显示会话。它把三角形、2D 矩形和文字
// 真的画进一张 CPU 像素缓冲，所以远程会话断开 / 锁屏（raylib 的 InitWindow 直接
// 报 "Failed to initialize platform"）时 `--shot` 与视觉门禁仍然能出图。
//
// 与 RaylibBackend 共用投影和布局约定，CPU 截图只验几何与排版。
//   - 透视相机用 raylib 的 near/far（0.01 / 1000），屏幕 y 向下；
//   - 软件近似保留旧通路：带贴图的走 lit
//     （ambient + N·L + H 的 40 次幂高光 + 雾），顶点色的走 color（不打光 + 雾）；
//   - BeginFrame 的天空渐变、DrawGrid 的线与颜色、文字的度量（10px 位图字库，
//     字距 = size/10）都按 raylib 的算法实现，HUD 排版才不会歪。
// 做不到的地方**显式记账**（Diagnostics，AP-10 不许静默失效）：
//   - 贴图只有最近邻点采样，没有 mipmap / 双线性 / 各向异性；
//   - 没有抗锯齿、没有 MSAA，DrawLine3D 是 1px；
//   - ApplyVideo 只能改分辨率：无窗口，无 vsync，无全屏。
class HeadlessBackend final : public IRenderer {
public:
    ~HeadlessBackend() override;

    bool Init(int width, int height, const std::string& title) override;
    void Shutdown() override;
    bool ShouldClose() const override;
    void BeginFrame() override;
    void BeginScene() override;
    void EndScene() override;
    void EndFrame() override;
    void SetCamera(const CameraDesc& camera) override;
    void SetEnvironment(const Environment& environment) override;
    int ScreenWidth() const override;
    int ScreenHeight() const override;
    void ApplyVideo(const VideoConfig& video) override;
    bool ShadowsEnabled() const override;
    MeshHandle CreateMesh(const MeshData& data) override;
    void DestroyMesh(MeshHandle handle) override;
    void DrawMesh(MeshHandle handle, const Transform& transform, const Color& tint,
                  TextureHandle texture = kInvalidTexture, bool unlit = false,
                  bool twoSided = false) override;
    void DrawMeshShadow(MeshHandle handle, const Transform& transform, float groundY,
                        const Color& tint) override;
    TextureHandle CreateTexture(const TextureData& data) override;
    void DestroyTexture(TextureHandle handle) override;
    void DrawBox(const Vec3& halfExtents, const Transform& transform, const Color& color) override;
    void DrawLine3D(const Vec3& start, const Vec3& end, const Color& color) override;
    void DrawGrid(int slices, float spacing) override;
    void DrawRect2D(float x, float y, float w, float h, const Color& color) override;
    void DrawText2D(const std::string& text, float x, float y, int size, const Color& color) override;
    Vec2f MeasureText2D(const std::string& text, int size) const override;
    double TimeSeconds() const override;
    float FrameTime() const override;
    void CaptureScreenshot(const std::string& path) override;

    // 最近一帧的像素（RGBA8，行主序，第 0 行是屏幕顶行）。门禁可以直接读像素
    // 断言颜色，不必先解 PNG。
    const std::vector<uint8_t>& Pixels() const;
    int FrameCount() const;

    // 降级/失败路径的计数：门禁据此断言"这张图里没有静默丢失的部分"。
    struct Diagnostics {
        static constexpr bool hasNormalMaps = false, hasGGX = false, hasPCF = false;
        int frames = 0;
        int meshesDrawn = 0;
        int meshesSkipped = 0;      // 未知或空 mesh 的 handle
        int trianglesDrawn = 0;
        int trianglesCulled = 0;    // 背面剔除
        int texturedSamples = 0;    // 点采样贴图的次数（无 mip）
        int shadowsDrawn = 0;
        int linesDrawn = 0;
        int textGlyphs = 0;
        int screenshotsWritten = 0;
        int screenshotsFailed = 0;
    };
    const Diagnostics& Stats() const;

    // 每帧固定的 dt（与 NullBackend 一致）：截图必须可重放，所以时间不读墙钟。
    float frameDt = 1.f / 60.f;

private:
    struct Impl;
    Impl* impl_ = nullptr;
};


// ---------------------------------------------------------------------------
// 车模外观。两套车是**两份烘好的资产**（`assets/models/cars/*.cvb`），不是两套
// 代码：本模块只负责把几何放上去，赛季选择由调用方给（见 Vehicle::RenderPose）。
//
// CVB v2 按部件上传 UV、底色和 ARM。旧版文件保留顶点色与常量粗糙度。
// 材质编码和轮心约定见
// tools/make_car_visuals.py 与 assets/models/cars/README.md。
enum class CarAppearance : std::uint8_t {
    F1_2025 = 0,   // 2025 技术规则外观（默认）
    F1_2026 = 1,   // 2026 概念外观
};

// Render-thread state only. A negative flap uses the simulation switch directly.
struct CarPresentation {
    float flap = -1.f;
    bool cockpit = false;
    bool instruments = false;
    void Advance(bool open, float seconds) {
        const float target = open ? 1.f : 0.f;
        const float step = Clampf(seconds,0.f,.16f)/.16f;
        flap = flap < 0.f ? target : flap+Clampf(target-flap,-step,step);
    }
};
CameraDesc MountedCamera(const Transform& chassis, CarAppearance appearance, bool cockpit);

// 一帧的车辆绘制输入。只带数值，不带 VehicleState —— 渲染层不认识物理层的
// 类型（分层：render 不 import physics）。
struct CarDrawInput {
    Transform chassis;
    // 模型「地面平面」相对底盘原点的下沉量 [m]。资产把轮胎接地面定在 y=0，
    // 所以这个值 = 静态悬挂长度 + 物理轮半径。
    float bodyDrop = 0.f;
    // 物理轮半径：视觉轮胎的接地面与车身对齐到同一条线上（见 DrawCarVisual）。
    float wheelRadius = 0.33f;
    float steerRad = 0.f;
    float spinRad = 0.f;
    CarPresentation view;
    float rpm = 0.f;
    int gear = 0;
    // 四个轮的实际悬挂长度 [m]，索引 0=前左 1=前右 2=后左 3=后右。
    std::array<float, 4> suspensionLength{};
    std::array<Vec3, 4> contactNormal{}; // Zero when airborne.
    // 贴地阴影（质量选项）：grounded 为 false 时不画。
    bool shadowGrounded = false;
    float shadowGroundY = 0.f;
};

// 画一台车（车身 + 四个独立车轮）。资产缺失时返回 false，并在 stderr 说明
// 原因（AP-10：不许静默失效），调用方据此退回自己的兜底模型。
bool DrawCarVisual(IRenderer& renderer, CarAppearance appearance,
                   const CarDrawInput& input, const Color& tint);

// Serialize with DrawCarVisual: invoke only while the scene is parked.
void PrepareCarVisual(IRenderResources& resources, CarAppearance appearance);
// 资产是否已成功载入（门禁/自检用；不会触发加载）。
bool CarVisualLoaded(CarAppearance appearance);
// 资产自报的渲染尺寸 [m]：length(Z) / width(X) / height(Y)。未载入时为 0。
void CarVisualExtent(CarAppearance appearance, float& length, float& width, float& height);
const char* CarAppearanceName(CarAppearance appearance);


}  // namespace apex
