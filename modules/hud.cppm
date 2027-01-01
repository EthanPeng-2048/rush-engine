module;
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

export module rush.engine.hud;

import rush.engine.core;
import rush.engine.render;

// 比赛 HUD（2D 叠层）。L2 组件层：引擎拥有全部绘制，游戏只把一帧要显示的东西
// 装配成一个 Model 交进来（"数据一处取、一处画"），绘制中途不会再去摸 sim 线程
// 正在写的东西。
//
// 归属：
//   * Game：取数、判语义（哪些系统这台车有、圈速有效、罚时多少），填 Model。
//   * Engine：调色板、2D 原语（描边/细线/小地图轮廓/圆点都是在 DrawRect2D +
//     DrawText2D 两个原语上拼的）、面板布局、阶段叠层与它们的绘制顺序。
// 这里不认识赛道、物理和判罚：Model 里的每个字段都是已算好的显示量。
//
// 换一份 HUD 实现只需要替换本模块的实现单元（src/ui/hud.cpp）：Draw 是本模块
// 唯一入口，游戏侧只有一次 `hud::Draw(renderer_, model)` 调用。
export namespace rush::engine::hud {

// 数学 / 渲染的基础类型仍是引擎的 apex 命名空间里的那一份（Vec3、Color、
// IRenderer、Clampf）；这里只是把它们引进 HUD 的命名空间，不复制任何定义。
using apex::Clampf;
using apex::Color;
using apex::IRenderer;
using apex::Vec3;

// 只声明 HUD 真的会画叠层的三个阶段。菜单/大厅/赛前设置页在游戏侧就已经
// 提前返回了，落到这里的一律是 Other（不画叠层）。
enum class Phase : std::uint8_t {
    Countdown,
    Racing,
    Finished,
    Other,
};

// 名次板一行。gap 只在两边都有进展时才算，算不出来就显示 "--"（不编造）。
struct Rival {
    int position = 1;
    int grid = 0;            // 发车格位（车是按格位顺序生成的，= 序号）
    int lap = 1;
    float progress = 0.f;    // 圈数 + 圈内比例（Racer::progress）
    float raceTime = 0.f;
    float bestLapTime = 0.f;
    Vec3 worldPosition{};
    float arcFrac = 0.f;     // 本圈内位置 0..1（小地图用）
    bool isPlayer = false;
    std::string name;
};

// 一帧 HUD 的全部输入。
struct Model {
    float w = 1280.f;
    float h = 720.f;
    // 名次 / 计时
    int position = 1;
    int carCount = 1;
    int lap = 1;
    int totalLaps = 3;
    float lapClock = 0.f;   // 本圈已用时
    float lastLapTime = 0.f;
    float bestLapTime = 0.f;
    float totalTime = 0.f;  // 完赛用时（没完赛时 = 已跑的比赛时钟）
    float raceClock = 0.f;
    bool lastLapInvalid = false;
    float penaltySeconds = 0.f;
    // 小地图
    std::vector<Vec3> outline;   // 中线等弧长采样（世界坐标，首尾不重复）
    float playerArcFrac = 0.f;
    std::vector<Rival> rivals;   // 已按名次升序
    bool ranked = false;   // 名次是否已经算出来（发车前用的是发车格位）
    // 车况
    float speedKmh = 0.f;
    float rpm = 0.f;
    int gear = 1;
    float rpmScale = 12500.f;   // 转速条满量程（车自己的红线）
    float rpmAmber = 0.f;       // 峰值扭矩转速
    float rpmRed = 0.f;         // 升挡转速
    std::array<float, 4> tireWear{0.f, 0.f, 0.f, 0.f};
    std::array<float, 4> partHealth{1.f, 1.f, 1.f, 1.f};
    float ersCharge = 0.f;
    bool ersDeploying = false;
    bool hasErs = false;
    bool drsActive = false;
    bool drsAvailable = false;
    bool showDrs = false;
    bool showAero = false;
    bool wingX = false;
    // 阶段
    Phase phase = Phase::Racing;
    float phaseTimer = 0.f;
};

// 转播色板。0–1 浮点，与 Color 同量纲（写 0–255 会让整块 HUD 变纯白）。
// 这些是本模块的配色，不是业务数值：换主题只改这里。
inline constexpr Color kInk{0.97f, 0.98f, 1.00f, 1.f};      // 主文字
inline constexpr Color kDim{0.62f, 0.66f, 0.74f, 1.f};      // 次文字
inline constexpr Color kFaint{0.40f, 0.43f, 0.50f, 1.f};    // 标签 / 刻度
inline constexpr Color kPlate{0.02f, 0.03f, 0.05f, 1.f};    // 底板（alpha 另给）
inline constexpr Color kAccent{0.88f, 0.12f, 0.18f, 1.f};   // 强调条
inline constexpr Color kGo{0.36f, 1.00f, 0.45f, 1.f};       // 发车绿
inline constexpr Color kFast{0.30f, 0.96f, 0.50f, 1.f};     // 比最佳快
inline constexpr Color kSlow{1.00f, 0.74f, 0.22f, 1.f};     // 比最佳慢
inline constexpr Color kBestLap{0.76f, 0.44f, 1.00f, 1.f};  // 全场最佳（F1 紫）
inline constexpr Color kRivalDot[4] = {{1.00f, 0.72f, 0.24f, 1.f},
                                       {0.42f, 0.78f, 1.00f, 1.f},
                                       {1.00f, 0.45f, 0.55f, 1.f},
                                       {0.55f, 0.95f, 0.65f, 1.f}};

inline Color Alpha(const Color& c, float a) { return Color{c.r, c.g, c.b, a}; }

// 右对齐 / 居中：MeasureText2D 是唯一能知道字宽的办法。
void TextRight(IRenderer& r, const std::string& text, float right, float y, int size,
               const Color& color);
void TextCenter(IRenderer& r, const std::string& text, float cx, float y, int size,
                const Color& color);
// 细描边：先按 8 邻域铺一圈暗色，再压主色。没有底板也不会糊在路面/天空上。
void TextOutlined(IRenderer& r, const std::string& text, float x, float y, int size,
                  const Color& color);

// 叠层底板：左边实、向右淡出，最后 `tail` px 再淡到全透明。
void PlateFade(IRenderer& r, float x, float y, float w, float h, float a0, float a1,
               float tail);
// 均匀底板 + 一条顶边细线（小地图 / 车况用）。
void PlateBox(IRenderer& r, float x, float y, float w, float h, float a);
void Bar2D(IRenderer& r, float x, float y, float w, float h, float frac, const Color& fill);
// 2D 线段：IRenderer 没有画线，沿线按 1 px 步长盖小方块。
void Line2D(IRenderer& r, float x0, float y0, float x1, float y1, float thick,
            const Color& color);
// 小圆点：半径 ≤ 7 px 时按行铺横条就够圆了（方点一眼看得出是方块）。
void Dot2D(IRenderer& r, float cx, float cy, float radius, const Color& fill,
           const Color& ring);

// 画一帧 HUD：计时栏 → 名次板 → 小地图 → 车况图 → 速度板 → 辅助灯 → 阶段叠层。
// 顺序在这个函数里固定，调用方不再自己排（重复画同一个叠层就是从这里漏出去的）。
void Draw(IRenderer& r, const Model& m);

}  // namespace rush::engine::hud

// 模块内部：面板与显示量格式化。接口单元里不 export 的声明只对本模块的实现单元
// 可见，所以外部既画不了半个 HUD，也改不了面板顺序。
namespace rush::engine::hud::detail {
std::string FormatTime(float seconds);
std::string ClockText(float seconds);
Color HealthColor(float bad);
std::string GapText(const Rival& me, const Rival& other);
std::string UpperName(const std::string& s, std::size_t cap);
float CarProfAt(const float* ys, const float* ws, int n, float y);

void Timing(IRenderer& r, const Model& m);
void Standings(IRenderer& r, const Model& m);
void Minimap(IRenderer& r, const Model& m);
void CarDiagram(IRenderer& r, const Model& m);
void Speed(IRenderer& r, const Model& m);
void Aids(IRenderer& r, const Model& m);
void Countdown(IRenderer& r, const Model& m);
void GoFlash(IRenderer& r, const Model& m);
void Finish(IRenderer& r, const Model& m);
}  // namespace rush::engine::hud::detail
