module;
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <unordered_map>
#include <string>
#include <vector>
#include <cstdint>
#include "raylib.h"
#include "rlgl.h"

module rush.engine.render;
import rush.engine.core;

namespace apex {

namespace {

// Simple lit material for textured meshes. raylib's default shader is unlit
// (vertex color * texture color), which is why meshes looked flat; this shader
// adds a directional key light plus a specular term so paint reads like paint.
// We embed two GLSL variants because desktop raylib is OpenGL 3.3 and the
// emscripten build is WebGL2 (GLES 3.0). raylib binds the standard attribute
// and uniform names (vertexPosition, matModel, colDiffuse, texture0, mvp).
// `#version` must be the very first characters of each source: ANGLE (WebGL)
// rejects a leading newline outright, while desktop drivers happened to tolerate
// it — which is why the web build aborted on shader compile.
#if defined(__EMSCRIPTEN__)
constexpr const char* kLitVert = R"GLSL(#version 300 es
precision highp float;
in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec3 vertexNormal;
in vec4 vertexColor;
uniform mat4 mvp;
uniform mat4 matModel;
out vec2 fragTexCoord;
out vec3 fragNormal;
out vec3 fragPos;
out vec4 fragColor;
void main() {
    fragTexCoord = vertexTexCoord;
    fragColor = vertexColor;
    mat3 normalMatrix = mat3(matModel);
    fragNormal = normalize(normalMatrix * vertexNormal);
    fragPos = (matModel * vec4(vertexPosition, 1.0)).xyz;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)GLSL";
constexpr const char* kLitFrag = R"GLSL(#version 300 es
precision highp float;
in vec2 fragTexCoord;
in vec3 fragNormal;
in vec3 fragPos;
in vec4 fragColor;
uniform sampler2D texture0;
uniform vec4 colDiffuse;
uniform vec3 viewPos;
uniform vec3 lightDir;
uniform vec3 lightColor;
uniform float lightIntensity;
uniform vec3 ambientColor;
uniform vec3 fogColor;
uniform float fogDensity;
out vec4 finalColor;
void main() {
    vec4 texColor = texture(texture0, fragTexCoord) * fragColor * colDiffuse;
    vec3 N = normalize(fragNormal);
    vec3 L = normalize(lightDir);
    float diff = max(dot(N, L), 0.0);
    vec3 V = normalize(viewPos - fragPos);
    vec3 H = normalize(L + V);
    float spec = pow(max(dot(N, H), 0.0), 40.0);
    vec3 lighting = ambientColor + diff * lightColor * lightIntensity;
    vec3 color = texColor.rgb * lighting + spec * lightColor * lightIntensity * 0.5;
    float fogDist = length(viewPos - fragPos);
    float fogAmount = 1.0 - exp(-fogDensity * fogDensity * fogDist * fogDist);
    vec3 fogged = mix(color, fogColor, clamp(fogAmount, 0.0, 1.0));
    finalColor = vec4(fogged, texColor.a);
}
)GLSL";
#else
constexpr const char* kLitVert = R"GLSL(#version 330
in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec3 vertexNormal;
in vec4 vertexColor;
uniform mat4 mvp;
uniform mat4 matModel;
out vec2 fragTexCoord;
out vec3 fragNormal;
out vec3 fragPos;
out vec4 fragColor;
void main() {
    fragTexCoord = vertexTexCoord;
    fragColor = vertexColor;
    mat3 normalMatrix = mat3(matModel);
    fragNormal = normalize(normalMatrix * vertexNormal);
    fragPos = (matModel * vec4(vertexPosition, 1.0)).xyz;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)GLSL";
constexpr const char* kLitFrag = R"GLSL(#version 330
in vec2 fragTexCoord;
in vec3 fragNormal;
in vec3 fragPos;
in vec4 fragColor;
uniform sampler2D texture0;
uniform vec4 colDiffuse;
uniform vec3 viewPos;
uniform vec3 lightDir;
uniform vec3 lightColor;
uniform float lightIntensity;
uniform vec3 ambientColor;
uniform vec3 fogColor;
uniform float fogDensity;
out vec4 finalColor;
void main() {
    vec4 texColor = texture(texture0, fragTexCoord) * fragColor * colDiffuse;
    vec3 N = normalize(fragNormal);
    vec3 L = normalize(lightDir);
    float diff = max(dot(N, L), 0.0);
    vec3 V = normalize(viewPos - fragPos);
    vec3 H = normalize(L + V);
    float spec = pow(max(dot(N, H), 0.0), 40.0);
    vec3 lighting = ambientColor + diff * lightColor * lightIntensity;
    vec3 color = texColor.rgb * lighting + spec * lightColor * lightIntensity * 0.5;
    float fogDist = length(viewPos - fragPos);
    float fogAmount = 1.0 - exp(-fogDensity * fogDensity * fogDist * fogDist);
    vec3 fogged = mix(color, fogColor, clamp(fogAmount, 0.0, 1.0));
    finalColor = vec4(fogged, texColor.a);
}
)GLSL";
#endif

// 顶点色路径的着色器（V4-P4）：路面的颜色是烘在顶点里的，不能加方向光（墙的
// 竖直面会立刻黑掉一半），但雾必须**对整场生效**——否则远处的地形在雾里、脚下
// 的路不在，看上去像两套场景。所以这里只做 "顶点色 * tint + 雾"。
#if defined(__EMSCRIPTEN__)
constexpr const char* kColorVert = R"GLSL(#version 300 es
precision highp float;
in vec3 vertexPosition;
in vec3 vertexNormal;
in vec4 vertexColor;
uniform mat4 mvp;
uniform mat4 matModel;
out vec4 fragColor;
out vec3 fragPos;
void main() {
    fragColor = vertexColor;
    fragPos = (matModel * vec4(vertexPosition, 1.0)).xyz;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)GLSL";
constexpr const char* kColorFrag = R"GLSL(#version 300 es
precision highp float;
in vec4 fragColor;
in vec3 fragPos;
uniform vec4 colDiffuse;
uniform vec3 viewPos;
uniform vec3 fogColor;
uniform float fogDensity;
out vec4 finalColor;
void main() {
    vec3 color = fragColor.rgb * colDiffuse.rgb;
    float fogDist = length(viewPos - fragPos);
    float fogAmount = 1.0 - exp(-fogDensity * fogDensity * fogDist * fogDist);
    finalColor = vec4(mix(color, fogColor, clamp(fogAmount, 0.0, 1.0)),
                      fragColor.a * colDiffuse.a);
}
)GLSL";
#else
constexpr const char* kColorVert = R"GLSL(#version 330
in vec3 vertexPosition;
in vec3 vertexNormal;
in vec4 vertexColor;
uniform mat4 mvp;
uniform mat4 matModel;
out vec4 fragColor;
out vec3 fragPos;
void main() {
    fragColor = vertexColor;
    fragPos = (matModel * vec4(vertexPosition, 1.0)).xyz;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)GLSL";
constexpr const char* kColorFrag = R"GLSL(#version 330
in vec4 fragColor;
in vec3 fragPos;
uniform vec4 colDiffuse;
uniform vec3 viewPos;
uniform vec3 fogColor;
uniform float fogDensity;
out vec4 finalColor;
void main() {
    vec3 color = fragColor.rgb * colDiffuse.rgb;
    float fogDist = length(viewPos - fragPos);
    float fogAmount = 1.0 - exp(-fogDensity * fogDensity * fogDist * fogDist);
    finalColor = vec4(mix(color, fogColor, clamp(fogAmount, 0.0, 1.0)),
                      fragColor.a * colDiffuse.a);
}
)GLSL";
#endif

// 第三条通路：**带贴图但不打光**。地面（沥青/草地）的顶点色是"材质色 ÷ 贴图均值
// × 方向光"——反照率与光照都在构建期烘好了（track/geometry.cpp 的 LightBake），贴图
// 只提供细节。如果走 lit 通路，反照率会被乘上 ambient + N·L（本图 ×1.4）再加一层
// 加法高光，结果是路面整体发白、细节被面纱糊平——这正是之前"沥青变淡变平"的原因。
// 复用 kLitVert（它已经输出 fragTexCoord / fragColor / fragPos），只换片元。
#if defined(PLATFORM_WEB)
constexpr const char* kTexUnlitFrag = R"GLSL(#version 300 es
precision mediump float;
in vec2 fragTexCoord;
in vec4 fragColor;
in vec3 fragPos;
uniform sampler2D texture0;
uniform vec4 colDiffuse;
uniform vec3 viewPos;
uniform vec3 fogColor;
uniform float fogDensity;
out vec4 finalColor;
void main() {
    vec3 color = texture(texture0, fragTexCoord).rgb * fragColor.rgb * colDiffuse.rgb;
    float fogDist = length(viewPos - fragPos);
    float fogAmount = 1.0 - exp(-fogDensity * fogDensity * fogDist * fogDist);
    finalColor = vec4(mix(color, fogColor, clamp(fogAmount, 0.0, 1.0)),
                      fragColor.a * colDiffuse.a);
}
)GLSL";
#else
constexpr const char* kTexUnlitFrag = R"GLSL(#version 330
in vec2 fragTexCoord;
in vec4 fragColor;
in vec3 fragPos;
uniform sampler2D texture0;
uniform vec4 colDiffuse;
uniform vec3 viewPos;
uniform vec3 fogColor;
uniform float fogDensity;
out vec4 finalColor;
void main() {
    vec3 color = texture(texture0, fragTexCoord).rgb * fragColor.rgb * colDiffuse.rgb;
    float fogDist = length(viewPos - fragPos);
    float fogAmount = 1.0 - exp(-fogDensity * fogDensity * fogDist * fogDist);
    finalColor = vec4(mix(color, fogColor, clamp(fogAmount, 0.0, 1.0)),
                      fragColor.a * colDiffuse.a);
}
)GLSL";
#endif

// 只给 APEX_RENDER_STATS 用的同步点。raylib/rlgl 没有导出 glFinish，而"这帧到底
// 画了多久"必须有它：没有同步就只能量到提交（GPU 还在后面排队）。从 opengl32.dll
// 直接进，x64 只有一个调用约定，声明即可。
extern "C" void glFinish(void);

// 光照/环环境色由地图的 Environment 决定（V4-P4）；这里只留一个兜底。
constexpr float kDefaultLightColor[3] = {1.0f, 0.97f, 0.92f};

::Color ToRaylib(const Color& c) {
    return {static_cast<unsigned char>(Clampf(c.r, 0.f, 1.f) * 255.f),
            static_cast<unsigned char>(Clampf(c.g, 0.f, 1.f) * 255.f),
            static_cast<unsigned char>(Clampf(c.b, 0.f, 1.f) * 255.f),
            static_cast<unsigned char>(Clampf(c.a, 0.f, 1.f) * 255.f)};
}

Vector3 ToRaylib(const Vec3& v) { return {v.x, v.y, v.z}; }

// 天光的取样坐标是**视线仰角**，不是屏幕行。地平线（仰角 0）永远拿 sky_bottom，
// 抬到半视场角就是 sky_top：抬头/低头时整条渐变跟着上下跑，改 FOV 也自动吻合。
// 改之前这里是一句 DrawRectangleGradientV 铺满屏幕，渐变钉死在屏幕上——低头时
// 地平线一路上移到屏幕外，天空却纹丝不动，是最假的一处（V4-P4 遗留）。
::Color SkyColorAt(float elevationRad, float halfFovRad, const Environment& e) {
    const float span = halfFovRad > 1e-4f ? halfFovRad : 1e-4f;
    const float t = Clampf(elevationRad / span, 0.f, 1.f);
    return ToRaylib(Color{e.skyBottom[0] + (e.skyTop[0] - e.skyBottom[0]) * t,
                          e.skyBottom[1] + (e.skyTop[1] - e.skyBottom[1]) * t,
                          e.skyBottom[2] + (e.skyTop[2] - e.skyBottom[2]) * t, 1.f});
}

// Minimal Win32 query (avoids including windows.h): raylib's InitWindow aborts
// when the requested window does not fit any monitor, so clamp to the screen.
#ifdef _WIN32
extern "C" __declspec(dllimport) int __stdcall GetSystemMetrics(int nIndex);
constexpr int kSmCxScreen = 0;
constexpr int kSmCyScreen = 1;
// IME (Chinese/Japanese input methods) swallows game keys between keydown and
// keyup ("卡键"). Disable it for the game thread so keystrokes go straight
// through — the game takes the input system back.
extern "C" __declspec(dllimport) int __stdcall ImmDisableIME(unsigned long dwThreadId);
#pragma comment(lib, "imm32.lib")
#endif

// Clamp a windowed size to the visible screen: raylib's InitWindow terminates
// GLFW when the window does not fit any monitor ("Failed to determine Monitor
// to center").
void ClampToScreen(int& width, int& height) {
#ifdef _WIN32
    width = std::min(width, GetSystemMetrics(kSmCxScreen) - 40);
    height = std::min(height, GetSystemMetrics(kSmCyScreen) - 90);  // title bar + taskbar
#endif
}

}  // namespace

struct RaylibBackend::Impl {
    ::Camera3D camera{};
    // SetCamera 收到的那份（BeginFrame 算太阳高光要用 up/fovy，::Camera3D 里也有，
    // 但 PlanSunGlow 吃的是引擎的 CameraDesc，留一份免得来回转换）。
    CameraDesc cameraDesc;
    std::unordered_map<MeshHandle, ::Mesh> meshes;
    std::unordered_map<MeshHandle, ::Model> models;
    std::unordered_map<TextureHandle, ::Texture2D> textures;
    MeshHandle nextMesh = 1;
    TextureHandle nextTexture = 1;
    ::Shader litShader{};
    ::Shader colorShader{};
    // 贴图 + 不打光（地面用，见 kTexUnlitFrag）。
    ::Shader texUnlitShader{};
    int litViewPosLoc = -1;
    int colorViewPosLoc = -1;
    int texUnlitViewPosLoc = -1;
    bool shadows = true;
    Environment env;            // 最近一次 SetEnvironment 收到的那份
    bool envSet = false;
    // 当前帧要推给两个着色器的 uniform（BeginScene 设置一次）。
    float fogColor[3] = {0.62f, 0.74f, 0.86f};
    float fogDensity = 0.f;
    // APEX_RENDER_STATS=1 时的帧时采样（默认完全关闭）。
    bool statsEnabled = false;
    // APEX_NO_CULL=1 关掉背面剔除（QA 用：区分"缺面"和"绕序反了被剔除"）。
    bool noCull = false;
    double frameStartSeconds = 0.0;
    std::vector<float> frameMs;
    // 3D 场景的提交时间单独记一份：主循环被 240 Hz 步进节拍卡住时，整帧时间
    // 看不出一帧到底画了多久，这一份才是"这次改动多花的时间"。
    double sceneStartSeconds = 0.0;
    std::vector<float> sceneMs;
};

RaylibBackend::~RaylibBackend() {
    Shutdown();
}

bool RaylibBackend::Init(int width, int height, const std::string& title) {
    if (impl_) return true;
    SetTraceLogLevel(LOG_WARNING);
    ClampToScreen(width, height);
    // 抗锯齿（V4-P8）：raylib 的 MSAA 是**窗口创建提示**，必须在 InitWindow 之前
    // 设；之后再设完全无效（只有建上下文时才会读）。4x 让几何与 2D 图元的边缘在
    // 默认帧缓冲里就被多重采样，呈现时由驱动解析——本项目没有后处理链/渲染纹理，
    // 所以这是唯一"零额外 pass"就能拿到的 AA。代价是默认帧缓冲变成多重采样，
    // 填充带宽上升（见 APEX_RENDER_STATS 的 p50 对比）。APEX_MSAA=0 关闭，A/B 用。
    const char* msaaEnv = std::getenv("APEX_MSAA");
    if (!(msaaEnv != nullptr && msaaEnv[0] == '0')) SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(width, height, title.c_str());
    if (!IsWindowReady()) return false;    // raylib closes the window on ESC by default, which hijacked the game's
    // pause/back-to-menu handling ("ESC quits instead of pausing"). Hand ESC
    // to the game instead.
    SetExitKey(KEY_NULL);
#ifdef _WIN32
    ImmDisableIME(0xFFFFFFFFul);  // current thread
#endif
#if defined(__EMSCRIPTEN__)
    // Web builds run the blocking loop through ASYNCIFY and must yield to the
    // browser once per frame — raylib does that inside WaitTime at the target
    // rate, so an uncapped loop would freeze the page.
    SetTargetFPS(60);
#else
    SetTargetFPS(0);  // uncapped; fixed-step physics is decoupled from render
#endif
    impl_ = new Impl();
    impl_->camera.position = {0.f, 8.f, -12.f};
    impl_->camera.target = {0.f, 0.f, 0.f};
    impl_->camera.up = {0.f, 1.f, 0.f};
    impl_->camera.fovy = 50.f;
    impl_->camera.projection = CAMERA_PERSPECTIVE;
    impl_->cameraDesc.position = {0.f, 8.f, -12.f};
    impl_->cameraDesc.target = {0.f, 0.f, 0.f};
    impl_->cameraDesc.up = {0.f, 1.f, 0.f};
    impl_->cameraDesc.fovYDeg = 50.f;
    // Lit material used by textured meshes; built once and shared. Loaded from
    // embedded GLSL so no shader files must ship (Web + desktop).
    impl_->litShader = LoadShaderFromMemory(kLitVert, kLitFrag);
    impl_->litViewPosLoc = GetShaderLocation(impl_->litShader, "viewPos");
    impl_->colorShader = LoadShaderFromMemory(kColorVert, kColorFrag);
    impl_->colorViewPosLoc = GetShaderLocation(impl_->colorShader, "viewPos");
    // 地面：贴图 × 顶点色 + 雾，不打光。复用 lit 的顶点着色器（它已输出
    // fragTexCoord / fragColor / fragPos），只换片元。
    impl_->texUnlitShader = LoadShaderFromMemory(kLitVert, kTexUnlitFrag);
    impl_->texUnlitViewPosLoc = GetShaderLocation(impl_->texUnlitShader, "viewPos");
    // 着色器编译失败时 raylib 只打一条 warning，然后 shader.id == 0：那种情况下
    // 我们退回默认（无光照、无雾）着色器，画面还是能开，但天光不会生效。把这件事
    // 说出来，免得"改了 environment.csv 没反应"变成一个谜。
    if (impl_->litShader.id == 0 || impl_->colorShader.id == 0) {
        std::fprintf(stderr, "render: 着色器编译失败（lit=%u color=%u），退回默认着色器："
                             "方向光与雾不会生效\n",
                     impl_->litShader.id, impl_->colorShader.id);
    }
    // 帧时采样默认关闭：`--bench` / `--stress` 用的是 NullBackend（一个像素都不画），
    // 所以"贴图 + 天光改完 240 Hz 还够不够"只能在真渲染循环里量。打开后每帧记一次
    // BeginFrame→EndFrame 的墙钟，退出时打 p50/p99（这是 CPU 侧提交流程的时间，
    // 不是 GPU 计数器；主循环无 vsync、无 fps 上限）。
    const char* stats = std::getenv("APEX_RENDER_STATS");
    impl_->statsEnabled = stats != nullptr && stats[0] != '\0' && stats[0] != '0';
    // QA：关掉背面剔除。用来区分"几何缺面"和"绕序反了被剔除"——后者一关就变实。
    const char* noCull = std::getenv("APEX_NO_CULL");
    impl_->noCull = noCull != nullptr && noCull[0] != '\0' && noCull[0] != '0';
    return true;
}

void RaylibBackend::Shutdown() {
    if (!impl_) return;
    if (impl_->statsEnabled && impl_->frameMs.size() > 24) {
        // 前 24 帧是首帧编译/上传/VAO 建立，不代表稳态，丢掉再统计。
        const auto report = [](const char* tag, std::vector<float>& src) {
            if (src.size() <= 24) return;
            std::vector<float> v(src.begin() + 24, src.end());
            std::sort(v.begin(), v.end());
            const auto at = [&v](double p) { return v[static_cast<size_t>(p * (v.size() - 1))]; };
            double sum = 0.0;
            for (const float ms : v) sum += ms;
            std::printf("render[%s]: frames=%zu mean=%.2f ms p50=%.2f p99=%.2f max=%.2f\n", tag,
                        v.size(), sum / static_cast<double>(v.size()), at(0.50), at(0.99), v.back());
        };
        report("frame", impl_->frameMs);
        report("scene3d", impl_->sceneMs);
    }
    for (auto& [handle, model] : impl_->models) UnloadModel(model);
    impl_->models.clear();
    // Meshes owned by models are freed by UnloadModel; standalone meshes that
    // never became models must be freed explicitly.
    for (auto& [handle, mesh] : impl_->meshes) {
        if (impl_->models.find(handle) == impl_->models.end()) UnloadMesh(mesh);
    }
    impl_->meshes.clear();
    for (auto& [handle, texture] : impl_->textures) UnloadTexture(texture);
    impl_->textures.clear();
    if (impl_->litShader.id != 0) UnloadShader(impl_->litShader);
    if (impl_->colorShader.id != 0) UnloadShader(impl_->colorShader);
    delete impl_;
    impl_ = nullptr;
    if (IsWindowReady()) CloseWindow();
}

bool RaylibBackend::ShouldClose() const {
    return ::WindowShouldClose();
}

void RaylibBackend::BeginFrame() {
    ::BeginDrawing();
    if (impl_->statsEnabled) impl_->frameStartSeconds = ::GetTime();
    // 天空 = Environment 的渐变（V4-P4），但渐变参数是**相机俯仰**（见 SkyColorAt）。
    const Environment& e = impl_->env;
    const ::Camera3D& cam = impl_->camera;
    const int width = ::GetScreenWidth();
    const int height = ::GetScreenHeight();
    const float halfFov = 0.5f * cam.fovy * kDegToRad;
    const float tanHalf = std::tan(halfFov);
    const float dx = cam.target.x - cam.position.x;
    const float dy = cam.target.y - cam.position.y;
    const float dz = cam.target.z - cam.position.z;
    const float len = std::sqrt(dx * dx + dy * dy + dz * dz);
    const float pitch = len > 1e-6f ? std::asin(Clampf(dy / len, -1.f, 1.f)) : 0.f;
    // 透视相机里 NDC.y 与 tan(仰角) 成正比，所以仰角 0 那一行（地平线）落在
    // y = H/2 · (1 + tan(pitch)/tan(halfFov))：低头时它上移，抬头时它下移。
    const float horizonFrac =
        std::fabs(tanHalf) > 1e-6f ? 0.5f * (1.f + std::tan(pitch) / tanHalf) : 0.5f;
    const int horizonY = static_cast<int>(
        Clampf(horizonFrac, 0.f, 1.f) * static_cast<float>(height) + 0.5f);
    const ::Color horizon = SkyColorAt(0.f, halfFov, e);
    // 屏幕最上一行对应的仰角 = pitch + 半视场角；低头时它可能仍在地平线以上。
    const ::Color zenith = SkyColorAt(pitch + halfFov, halfFov, e);
    // 地平线以下交给远景雾色：地形网格铺不到的地方（地图边）必须是天空之外的
    // 同一片雾，否则远处地面在雾里、脚下在纯色里，像两套场景。
    const ::Color below = ToRaylib(Color{e.fogColor[0], e.fogColor[1], e.fogColor[2], 1.f});
    ::ClearBackground(below);
    if (horizonY > 0) ::DrawRectangleGradientV(0, 0, width, horizonY, zenith, horizon);
    if (horizonY < height) {
        ::DrawRectangleGradientV(0, horizonY, width, height - horizonY, horizon, below);
    }
    // 太阳高光（V4-P8）：几何与强度全部来自 PlanSunGlow（和 headless 后端共用一份），
    // 这里只负责把每层画成径向渐变圆。圆心 alpha、外沿 alpha=0，所以没有硬边，
    // 叠加后近似二次衰减；被 3D 几何遮挡是自动的（这段在 BeginMode3D 之前）。
    const SunGlowPlan sun = PlanSunGlow(impl_->cameraDesc, e, width, height);
    if (sun.visible) {
        for (const SunLayer& layer : sun.layers) {
            if (layer.color.a <= 0.002f || layer.radius < 0.5f) continue;
            ::Color inner = ToRaylib(layer.color);
            ::Color outer = inner;
            outer.a = 0;
            ::DrawCircleGradient(
                ::Vector2{layer.center.x + 0.5f, layer.center.y + 0.5f}, layer.radius, inner,
                outer);
        }
    }
}

void RaylibBackend::BeginScene() {
    if (impl_->statsEnabled) impl_->sceneStartSeconds = ::GetTime();
    ::BeginMode3D(impl_->camera);
    // Push the shared lit-material uniforms for this frame. SetShaderValue
    // writes to the currently-bound program, so bind the lit shader first; the
    // values persist on the program and DrawMesh's textured path reuses them.
    // 两个着色器吃到同一份天光：方向光/强度/环环境色给 lit，雾两边都给。
    auto pushCommon = [&](::Shader& shader, int viewPosLoc) {
        if (shader.id == 0) return;
        const ::Vector3 camPos = impl_->camera.position;
        SetShaderValue(shader, viewPosLoc, &camPos, SHADER_UNIFORM_VEC3);
        SetShaderValue(shader, GetShaderLocation(shader, "fogColor"), &impl_->fogColor[0],
                       SHADER_UNIFORM_VEC3);
        SetShaderValue(shader, GetShaderLocation(shader, "fogDensity"), &impl_->fogDensity,
                       SHADER_UNIFORM_FLOAT);
    };
    ::BeginShaderMode(impl_->litShader);
    pushCommon(impl_->litShader, impl_->litViewPosLoc);
    if (impl_->litShader.id != 0) {
        SetShaderValue(impl_->litShader, GetShaderLocation(impl_->litShader, "lightDir"),
                       &impl_->env.sunDir[0], SHADER_UNIFORM_VEC3);
        const float intensity = impl_->env.sunIntensity;
        SetShaderValue(impl_->litShader, GetShaderLocation(impl_->litShader, "lightColor"),
                       &kDefaultLightColor[0], SHADER_UNIFORM_VEC3);
        SetShaderValue(impl_->litShader, GetShaderLocation(impl_->litShader, "lightIntensity"),
                       &intensity, SHADER_UNIFORM_FLOAT);
        SetShaderValue(impl_->litShader, GetShaderLocation(impl_->litShader, "ambientColor"),
                       &impl_->env.ambient[0], SHADER_UNIFORM_VEC3);
    }
    ::EndShaderMode();
    ::BeginShaderMode(impl_->colorShader);
    pushCommon(impl_->colorShader, impl_->colorViewPosLoc);
    ::EndShaderMode();
    // 地面那条 unlit 贴图通路也吃雾（viewPos/fogColor/fogDensity），否则远处的地面
    // 不跟着雾走，天与地接缝处会露出一条硬边。
    ::BeginShaderMode(impl_->texUnlitShader);
    pushCommon(impl_->texUnlitShader, impl_->texUnlitViewPosLoc);
    ::EndShaderMode();
}

void RaylibBackend::EndScene() {
    ::EndMode3D();
    if (impl_->statsEnabled) {
        // 先等 GPU 画完再读时间，否则量到的是提交延迟。
        glFinish();
        impl_->sceneMs.push_back(
            static_cast<float>((::GetTime() - impl_->sceneStartSeconds) * 1e3));
    }
}

void RaylibBackend::EndFrame() {
    ::EndDrawing();
    if (impl_->statsEnabled) {
        impl_->frameMs.push_back(static_cast<float>((::GetTime() - impl_->frameStartSeconds) * 1e3));
    }
}

void RaylibBackend::SetEnvironment(const Environment& environment) {
    if (!impl_) return;
    impl_->env = environment;
    impl_->envSet = true;
    for (int k = 0; k < 3; ++k) impl_->fogColor[k] = environment.fogColor[k];
    impl_->fogDensity = std::max(environment.fogDensity, 0.f);
}

void RaylibBackend::SetCamera(const CameraDesc& camera) {
    impl_->cameraDesc = camera;
    impl_->camera.position = ToRaylib(camera.position);
    impl_->camera.target = ToRaylib(camera.target);
    impl_->camera.up = ToRaylib(camera.up);
    impl_->camera.fovy = camera.fovYDeg;
}

int RaylibBackend::ScreenWidth() const { return ::GetScreenWidth(); }
int RaylibBackend::ScreenHeight() const { return ::GetScreenHeight(); }

void RaylibBackend::ApplyVideo(const VideoConfig& video) {
    if (!impl_) return;
    impl_->shadows = video.shadows;
#if defined(__EMSCRIPTEN__)
    // Web builds must yield to the browser through WaitTime at a bounded rate
    // (ASYNCIFY), so the FPS cap is fixed and window mode is the canvas's.
    (void)video;
    SetTargetFPS(60);
#else
    SetTargetFPS(video.fpsLimit);
    const bool isBorderless = IsWindowState(FLAG_BORDERLESS_WINDOWED_MODE);
    if (video.borderlessFullscreen != isBorderless) ToggleBorderlessWindowed();
    if (!video.borderlessFullscreen) {
        int width = video.width;
        int height = video.height;
        ClampToScreen(width, height);
        SetWindowSize(width, height);
    }
#endif
}

bool RaylibBackend::ShadowsEnabled() const { return impl_ && impl_->shadows; }

MeshHandle RaylibBackend::CreateMesh(const MeshData& data) {
    ::Mesh mesh{};
    mesh.vertexCount = static_cast<int>(data.positions.size());
    mesh.triangleCount = static_cast<int>(data.indices.size() / 3);

    mesh.vertices = static_cast<float*>(MemAlloc(mesh.vertexCount * 3 * sizeof(float)));
    for (int i = 0; i < mesh.vertexCount; ++i) {
        mesh.vertices[i * 3 + 0] = data.positions[i].x;
        mesh.vertices[i * 3 + 1] = data.positions[i].y;
        mesh.vertices[i * 3 + 2] = data.positions[i].z;
    }

    if (!data.normals.empty()) {
        mesh.normals = static_cast<float*>(MemAlloc(mesh.vertexCount * 3 * sizeof(float)));
        for (int i = 0; i < mesh.vertexCount; ++i) {
            mesh.normals[i * 3 + 0] = data.normals[i].x;
            mesh.normals[i * 3 + 1] = data.normals[i].y;
            mesh.normals[i * 3 + 2] = data.normals[i].z;
        }
    }

    if (!data.uvs.empty()) {
        mesh.texcoords = static_cast<float*>(MemAlloc(mesh.vertexCount * 2 * sizeof(float)));
        for (int i = 0; i < mesh.vertexCount * 2; ++i) mesh.texcoords[i] = data.uvs[i];
    }

    if (!data.colors.empty()) {
        mesh.colors = static_cast<unsigned char*>(MemAlloc(mesh.vertexCount * 4 * sizeof(unsigned char)));
        for (int i = 0; i < mesh.vertexCount * 4; ++i) mesh.colors[i] = data.colors[i];
    }

    mesh.indices = static_cast<unsigned short*>(MemAlloc(data.indices.size() * sizeof(unsigned short)));
    for (size_t i = 0; i < data.indices.size(); ++i) {
        mesh.indices[i] = static_cast<unsigned short>(data.indices[i]);
    }

    UploadMesh(&mesh, false);

    ::Model model = LoadModelFromMesh(mesh);
    const MeshHandle handle = impl_->nextMesh++;
    impl_->models[handle] = model;
    return handle;
}

void RaylibBackend::DestroyMesh(MeshHandle handle) {
    const auto it = impl_->models.find(handle);
    if (it == impl_->models.end()) return;
    UnloadModel(it->second);
    impl_->models.erase(it);
}

TextureHandle RaylibBackend::CreateTexture(const TextureData& data) {
    if (!impl_ || !data.pixels || data.width <= 0 || data.height <= 0) return kInvalidTexture;
    ::Image img{};
    img.data = const_cast<unsigned char*>(data.pixels);
    img.width = data.width;
    img.height = data.height;
    img.mipmaps = 1;
    img.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8;
    ::Texture2D tex = LoadTextureFromImage(img);
    if (tex.id == 0) return kInvalidTexture;
    // mipmap + 三线性（V4-P6）。rlgl 默认是 FILTER_NEAREST 且 mipmaps=1：1K 贴图
    // 铺在路面上，远处一个像素覆盖几十个纹素，点采样会闪成噪点——这不是"画质选项"，
    // 是"路面能不能挂贴图"的前置条件。地形/路面是斜着看的，三线性的 mip 过渡
    // 至少保证远处不发抖（各向异性可以再上，见 docs）。
    // 1×1 的占位贴图（车壳用 1×1 白贴图去走 lit 分支，见 car_visual.cpp）没有 mip
    // 可生成，raylib 会为此告警，所以小图只开双线性。
    if (tex.width > 1 && tex.height > 1) {
        ::GenTextureMipmaps(&tex);
        ::SetTextureFilter(tex, TEXTURE_FILTER_TRILINEAR);
    } else {
        ::SetTextureFilter(tex, TEXTURE_FILTER_BILINEAR);
    }
    const TextureHandle handle = impl_->nextTexture++;
    impl_->textures[handle] = tex;
    return handle;
}

void RaylibBackend::DestroyTexture(TextureHandle handle) {
    const auto it = impl_->textures.find(handle);
    if (it == impl_->textures.end()) return;
    UnloadTexture(it->second);
    impl_->textures.erase(it);
}

void RaylibBackend::DrawMesh(MeshHandle handle, const Transform& transform, const Color& tint,
                             TextureHandle texture, bool unlit, bool twoSided) {
    const auto it = impl_->models.find(handle);
    if (it == impl_->models.end()) return;
    ::Model& model = it->second;

    // QA 旋钮：rlgl 在 rlglInit 里就把 GL_CULL_FACE 打开了，整个场景都用背面剔除画。
    // 关掉它能一眼区分"几何本身缺面"和"三角形绕序反了被剔掉"——后者一关就变实，
    // 前者不会。查绕序问题的时候先跑这个开关，别拿截图猜。
    // twoSided：源模型里有些网格（四个车轮最典型）的节点矩阵带负行列式，三角形绕序
    // 是反的，开着背面剔除就整块被剔掉 —— 真机症状就是"能从轮胎看进去、看见轮毂"。
    // 引擎自己的程序化几何绕序都是对的，所以只有汽车外观走这条双面路径。
    if (impl_->noCull || twoSided) {
        ::rlDisableBackfaceCulling();
    } else {
        ::rlEnableBackfaceCulling();
    }

    // Rebuild the model matrix from our transform each draw. raylib's Matrix
    // aggregate order is the matrix written row by row (translation in the
    // 4th slot of the first three rows) — TransformToMatrix matches it.
    float m[16];
    TransformToMatrix(transform, m);
    model.transform = {m[0], m[1], m[2],  m[3],
                       m[4], m[5], m[6],  m[7],
                       m[8], m[9], m[10], m[11],
                       m[12], m[13], m[14], m[15]};

    // Textured meshes use the shared lit material (diffuse + specular); the
    // default material is unlit. Restore the prior material so the model stays
    // reusable for both paths (e.g. the squashed shadow draw).
    const ::Shader prevShader = model.materials[0].shader;
    const ::Texture2D prevTex = model.materials[0].maps[MATERIAL_MAP_ALBEDO].texture;
    bool switched = false;
    if (texture != kInvalidTexture) {
        const auto tit = impl_->textures.find(texture);
        if (tit != impl_->textures.end()) {
            // 地面走 unlit（贴图 × 顶点色），方向和太阳已经烘在顶点色里了。
            ::Shader& shader = unlit ? impl_->texUnlitShader : impl_->litShader;
            if (shader.id != 0) {
                model.materials[0].shader = shader;
                model.materials[0].maps[MATERIAL_MAP_ALBEDO].texture = tit->second;
                switched = true;
            }
        }
    } else if (impl_->colorShader.id != 0) {
        // 顶点色路径：只加雾，不打光（路面颜色是烘好的，打光会改变观感）。
        model.materials[0].shader = impl_->colorShader;
        switched = true;
    }
    DrawModel(model, {0.f, 0.f, 0.f}, 1.f, ToRaylib(tint));
    if (switched) {
        model.materials[0].shader = prevShader;
        model.materials[0].maps[MATERIAL_MAP_ALBEDO].texture = prevTex;
    }
    // Restore identity so the next frame's transform starts clean.
    model.transform = {1.f, 0.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f,
                       0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 0.f, 1.f};
}

void RaylibBackend::DrawMeshShadow(MeshHandle handle, const Transform& transform, float groundY,
                                   const Color& tint) {
    const auto it = impl_->models.find(handle);
    if (it == impl_->models.end()) return;
    ::Model& model = it->second;

    // Squash Y about the ground plane: the mesh collapses into its top-down
    // footprint sitting just above groundY (see TransformToMatrix row layout).
    float m[16];
    TransformToMatrix(transform, m);
    m[4] *= 0.01f;
    m[5] *= 0.01f;
    m[6] *= 0.01f;
    m[7] = m[7] * 0.01f + groundY * 0.99f + 0.02f;

    model.transform = {m[0], m[1], m[2],  m[3],
                       m[4], m[5], m[6],  m[7],
                       m[8], m[9], m[10], m[11],
                       m[12], m[13], m[14], m[15]};
    DrawModel(model, {0.f, 0.f, 0.f}, 1.f, ToRaylib(tint));
    model.transform = {1.f, 0.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f,
                       0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 0.f, 1.f};
}

void RaylibBackend::DrawBox(const Vec3& halfExtents, const Transform& transform, const Color& color) {
    // DrawCubeV is axis-aligned; use a wire cube rotated via DrawCubeWiresV
    // approximation: draw the box in local space by transforming the center
    // and using raylib's rotated cube through a temporary model-free path.
    const Vec3 world = transform.position;
    DrawCubeV(ToRaylib(world), {halfExtents.x * 2.f, halfExtents.y * 2.f, halfExtents.z * 2.f},
              ToRaylib(color));
}

void RaylibBackend::DrawLine3D(const Vec3& start, const Vec3& end, const Color& color) {
    ::DrawLine3D(ToRaylib(start), ToRaylib(end), ToRaylib(color));
}

void RaylibBackend::DrawGrid(int slices, float spacing) {
    ::DrawGrid(slices, spacing);
}

void RaylibBackend::DrawRect2D(float x, float y, float w, float h, const Color& color) {
    ::DrawRectangle(static_cast<int>(x), static_cast<int>(y), static_cast<int>(w),
                    static_cast<int>(h), ToRaylib(color));
}

void RaylibBackend::DrawText2D(const std::string& text, float x, float y, int size, const Color& color) {
    ::DrawText(text.c_str(), static_cast<int>(x), static_cast<int>(y), size, ToRaylib(color));
}

Vec2f RaylibBackend::MeasureText2D(const std::string& text, int size) const {
    return {static_cast<float>(::MeasureText(text.c_str(), size)), static_cast<float>(size)};
}

double RaylibBackend::TimeSeconds() const { return ::GetTime(); }
float RaylibBackend::FrameTime() const { return ::GetFrameTime(); }

void RaylibBackend::CaptureScreenshot(const std::string& path) {
    ::TakeScreenshot(path.c_str());
}

}  // namespace apex
