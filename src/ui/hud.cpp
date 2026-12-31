// 比赛 HUD 的绘制实现（rush.engine.hud 的实现单元）。
//
// 2D 原语只有两个（IRenderer::DrawRect2D / DrawText2D），所以描边、细线、
// 小地图轮廓、圆点都在它们上面拼出来。这里的函数只画、不取数：游戏侧
// Game::RenderHUD 把一帧要显示的东西装配成一个 hud::Model，Draw 只读它
// ——数据一处取、一处画，绘制中途不会再去摸 sim 线程正在写的东西。
//
// 面板顺序固定在 Draw 里（计时栏 → 名次板 → 小地图 → 车况图 → 速度板 →
// 辅助灯 → 阶段叠层）：调用方只交数据，不再自己排顺序。

module;

#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

module rush.engine.hud;

import rush.engine.core;
import rush.engine.render;

namespace rush::engine::hud {

// 右对齐 / 居中：MeasureText2D 是唯一能知道字宽的办法。
void TextRight(IRenderer& r, const std::string& text, float right, float y, int size,
               const Color& color) {
    r.DrawText2D(text, right - r.MeasureText2D(text, size).x, y, size, color);
}

void TextCenter(IRenderer& r, const std::string& text, float cx, float y, int size,
                const Color& color) {
    r.DrawText2D(text, cx - r.MeasureText2D(text, size).x * 0.5f, y, size, color);
}

// 细描边：先按 8 邻域铺一圈暗色，再压主色。没有底板也不会糊在路面/天空上。
void TextOutlined(IRenderer& r, const std::string& text, float x, float y, int size,
                  const Color& color) {
    const int o = std::max(1, size / 20);
    const Color edge = Alpha(kPlate, 0.85f * color.a);
    for (int dy = -o; dy <= o; dy += o) {
        for (int dx = -o; dx <= o; dx += o) {
            if (dx == 0 && dy == 0) continue;
            r.DrawText2D(text, x + static_cast<float>(dx), y + static_cast<float>(dy), size, edge);
        }
    }
    r.DrawText2D(text, x, y, size, color);
}

// 叠层底板：左边实、向右淡出，最后 `tail` px 再淡到全透明——底板的右缘和
// 下缘都不会在天空/看台上切出硬边（硬边会被读成"一块半透明四边形"）。
// 段数给够（40）：段少的时候每段之间有可见的色阶台阶。
// 分段边界先取整再切，段与段严丝合缝：重叠 1 px 会让同一处叠两层 alpha，
// 在亮天空上就变成一条条深竖线（曾经真的发生过）。
void PlateFade(IRenderer& r, float x, float y, float w, float h, float a0, float a1,
               float tail) {
    constexpr int kStrips = 40;
    constexpr int kFeather = 12;  // 底边羽化像素
    const int left = static_cast<int>(x);
    const int width = std::max(1, static_cast<int>(x + w) - left);
    const int tailPx = std::min(width, std::max(1, static_cast<int>(tail)));
    const int bodyPx = std::max(1, width - tailPx);
    const float bodyH = std::max(0.f, h - static_cast<float>(kFeather));
    for (int i = 0; i < kStrips; ++i) {
        const int x0 = left + width * i / kStrips;
        const int x1 = left + width * (i + 1) / kStrips;
        if (x1 <= x0) continue;
        const float px = static_cast<float>(x0 - left);
        const float a = (px < static_cast<float>(bodyPx))
                            ? a0 + (a1 - a0) * (px / static_cast<float>(bodyPx))
                            : a1 * (1.f - (px - static_cast<float>(bodyPx)) /
                                              static_cast<float>(tailPx));
        if (a <= 0.f) continue;
        const float sw = static_cast<float>(x1 - x0);
        r.DrawRect2D(static_cast<float>(x0), y, sw, bodyH, Alpha(kPlate, a));
        // 底边用 4 层横向薄片把 alpha 收到 0（同一处只画一次，不叠 alpha）
        for (int k = 0; k < 4; ++k) {
            const float t0 = static_cast<float>(k) * 0.25f;
            const float t1 = static_cast<float>(k + 1) * 0.25f;
            r.DrawRect2D(static_cast<float>(x0), y + bodyH + t0 * static_cast<float>(kFeather),
                         sw, (t1 - t0) * static_cast<float>(kFeather),
                         Alpha(kPlate, a * (1.f - t1)));
        }
    }
}

// 均匀底板 + 一条顶边细线（小地图 / 车况用）。
void PlateBox(IRenderer& r, float x, float y, float w, float h, float a) {
    r.DrawRect2D(x, y, w, h, Alpha(kPlate, a));
    r.DrawRect2D(x, y, w, 1.f, Alpha(kInk, 0.10f));
}

void Bar2D(IRenderer& r, float x, float y, float w, float h, float frac, const Color& fill) {
    r.DrawRect2D(x, y, w, h, Alpha(kPlate, 0.55f));
    const float fw = Clampf(frac, 0.f, 1.f) * (w - 2.f);
    if (fw > 0.4f) r.DrawRect2D(x + 1.f, y + 1.f, fw, h - 2.f, fill);
}

// 2D 线段：IRenderer 没有画线，沿线按 1 px 步长盖小方块。全程有步数上限，
// 一帧所有线段加起来的方块数不到两千。
void Line2D(IRenderer& r, float x0, float y0, float x1, float y1, float thick,
            const Color& color) {
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float len = std::sqrt(dx * dx + dy * dy);
    const int steps = std::min(512, static_cast<int>(len) + 1);
    const float hs = thick * 0.5f;
    for (int i = 0; i <= steps; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(steps);
        r.DrawRect2D(x0 + dx * t - hs, y0 + dy * t - hs, thick, thick, color);
    }
}

// 小圆点：半径 ≤ 7 px 时按行铺横条就够圆了（方点一眼看得出是方块）。
void Dot2D(IRenderer& r, float cx, float cy, float radius, const Color& fill,
           const Color& ring) {
    const int ir = static_cast<int>(radius);
    for (int pass = 0; pass < 2; ++pass) {
        const float rad = (pass == 0) ? radius : std::max(0.f, radius - 1.5f);
        if (rad <= 0.f) continue;
        const Color& c = (pass == 0) ? ring : fill;
        for (int dy = -ir; dy <= ir; ++dy) {
            const float t = static_cast<float>(dy);
            if (std::fabs(t) > rad) continue;
            const float half = std::sqrt(std::max(0.f, rad * rad - t * t));
            r.DrawRect2D(cx - half, cy + t, half * 2.f, 1.f, c);
        }
    }
}

namespace detail {

std::string FormatTime(float seconds) {
    if (seconds <= 0.f) return "--:--.---";
    const int minutes = static_cast<int>(seconds / 60.f);
    const float rest = seconds - minutes * 60.f;
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%d:%06.3f", minutes, rest);
    return buffer;
}

std::string UpperName(const std::string& s, size_t cap) {
    std::string out = s.substr(0, cap);
    for (char& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

// 本圈计时始终有个数：FormatTime(0) 给的是 "--:--.---"（"还没跑过"），
// 但倒计时里本圈确实是从 0 起算的，所以这里单独处理 0。
std::string ClockText(float seconds) {
    if (seconds < 0.f) return "--:--.---";
    const int minutes = static_cast<int>(seconds / 60.f);
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%d:%06.3f", minutes,
                  seconds - static_cast<float>(minutes) * 60.f);
    return buf;
}

// 磨损/损伤 → 颜色（绿 → 黄 → 橙 → 红）。入参是"坏掉的比例"。
Color HealthColor(float bad) {
    if (bad < 0.30f) return kFast;
    if (bad < 0.55f) return kSlow;
    if (bad < 0.78f) return Color::Orange();
    return Color::Red();
}

// 与"我"的差距（秒）。快照里没有分段计时/过线时刻，所以用落后一方自己的
// 平均速度换算：gap = Δprogress ÷ (progress_behind / raceTime_behind)。
// 两个量来自同一场比赛的同一条时间轴，开赛 0.5 s 也不会算出荒谬的秒数。
std::string GapText(const Rival& me, const Rival& other) {
    const float dp = other.progress - me.progress;
    if (std::fabs(dp) < 1e-5f) return "--";
    const Rival& behind = (dp > 0.f) ? me : other;
    // 进展或时间还没攒够时除法没有意义，宁可显示 "—"。
    if (behind.progress <= 1e-3f || behind.raceTime <= 0.25f) return "--";
    const float gap = std::fabs(dp) * behind.raceTime / behind.progress;
    char buf[24];
    if (gap < 10.f) {
        std::snprintf(buf, sizeof(buf), "+%.3f", gap);
    } else if (gap < 60.f) {
        std::snprintf(buf, sizeof(buf), "+%.2f", gap);
    } else {
        std::snprintf(buf, sizeof(buf), "+%d:%02.0f", static_cast<int>(gap / 60.f),
                      std::fmod(gap, 60.f));
    }
    return buf;
}

// 顶左：名次 + 本圈 / 上一圈 / 最佳。快照里没有 S1/S2/S3，所以只做
// "本圈内 vs 最佳圈"的对比，不编造分段。
void Timing(IRenderer& r, const Model& m) {
    const float pw = 322.f;
    const float ph = 168.f;
    // 底板比文字宽出 56 px 用作淡出尾巴：文字区仍在 a1 的浓度上，右缘不留硬边。
    PlateFade(r, 0.f, 0.f, pw + 56.f, ph, 0.82f, 0.34f, 56.f);
    r.DrawRect2D(0.f, 0.f, 3.f, ph, kAccent);

    const std::string pos = "P" + std::to_string(m.position);
    const float posW = r.MeasureText2D(pos, 34).x;
    r.DrawText2D(pos, 14.f, 6.f, 34, kInk);
    r.DrawText2D("/" + std::to_string(m.carCount), 14.f + posW + 2.f, 20.f, 18, kDim);
    TextRight(r, "LAP " + std::to_string(m.lap) + "/" + std::to_string(m.totalLaps),
                 pw - 14.f, 16.f, 18, kInk);

    // CURRENT：本圈跑到哪儿了（raceClock − 本圈起始时刻）。
    r.DrawText2D("CURRENT", 14.f, 56.f, 15, kDim);
    TextRight(r, ClockText(m.lapClock), pw - 14.f, 52.f, 22, kInk);

    // LAST：本圈刚跑完的那圈；就是最佳圈 → 紫，慢于最佳 → 琥珀。
    const bool haveBest = m.bestLapTime > 0.f;
    Color lastColor = kInk;
    if (m.lastLapInvalid) {
        lastColor = kFaint;
    } else if (haveBest && m.lastLapTime > 0.f) {
        lastColor = (m.lastLapTime <= m.bestLapTime) ? kBestLap : kSlow;
    }
    r.DrawText2D("LAST", 14.f, 84.f, 15, kDim);
    TextRight(r, FormatTime(m.lastLapTime), pw - 78.f, 80.f, 22, lastColor);
    if (m.lastLapInvalid) {
        r.DrawText2D("INV", pw - 66.f, 88.f, 14, kFaint);
    } else if (haveBest && m.lastLapTime > 0.f) {
        char delta[24];
        std::snprintf(delta, sizeof(delta), "%+.3f", m.lastLapTime - m.bestLapTime);
        r.DrawText2D(delta, pw - 66.f, 88.f, 14,
                     (m.lastLapTime <= m.bestLapTime) ? kBestLap : kSlow);
    }

    // BEST
    r.DrawText2D("BEST", 14.f, 112.f, 15, kDim);
    TextRight(r, FormatTime(m.bestLapTime), pw - 14.f, 108.f, 22, kBestLap);

    // 罚时 / 比赛总时钟（R-12：罚时单独一段，不混进圈速）。
    if (m.penaltySeconds > 0.f) {
        char pen[32];
        std::snprintf(pen, sizeof(pen), "+%.1f s PENALTY", m.penaltySeconds);
        r.DrawText2D(pen, 14.f, 143.f, 14, Color::Orange());
    } else {
        r.DrawText2D("RACE " + FormatTime(m.raceClock), 14.f, 143.f, 14, kFaint);
    }
}

// 左侧竖排名次板：P1..PN、车手名、与"我"的差距。
void Standings(IRenderer& r, const Model& m) {
    if (m.rivals.size() < 2) return;
    const float pw = 322.f;
    const float rowH = 25.f;
    const float y = 176.f;
    const float ph = 20.f + rowH * static_cast<float>(m.rivals.size());
    PlateFade(r, 0.f, y, pw + 56.f, ph, 0.70f, 0.34f, 56.f);
    r.DrawText2D("POS", 14.f, y + 4.f, 12, kDim);
    r.DrawText2D("DRIVER", 66.f, y + 4.f, 12, kDim);
    TextRight(r, "GAP", pw - 14.f, y + 4.f, 12, kDim);

    const Rival* me = nullptr;
    for (const Rival& v : m.rivals) {
        if (v.isPlayer) me = &v;
    }
    for (std::size_t i = 0; i < m.rivals.size(); ++i) {
        const Rival& v = m.rivals[i];
        const float ry = y + 20.f + rowH * static_cast<float>(i);
        if (v.isPlayer) {
            r.DrawRect2D(0.f, ry, pw, rowH, Alpha(Color{0.16f, 0.22f, 0.34f, 1.f}, 0.6f));
            r.DrawRect2D(0.f, ry, 3.f, rowH, kAccent);
        }
        const Color text = v.isPlayer ? kInk : kDim;
        // 发车前名次还没算（全部是 1），这时显示发车格位 —— 那不是编的，
        // 就是 GridPose 用的那个格位顺序。
        const int shown = m.ranked ? v.position : (v.grid + 1);
        r.DrawText2D("P" + std::to_string(shown), 14.f, ry + 4.f, 17, text);
        r.DrawText2D(UpperName(v.name, 12), 66.f, ry + 5.f, 16, text);
        const std::string gap =
            (v.isPlayer || me == nullptr) ? std::string("--") : GapText(*me, v);
        TextRight(r, gap, pw - 14.f, ry + 5.f, 16, (shown == 1) ? kBestLap : text);
    }
}

// 右下角的小地图：中线轮廓 + 已跑过的一段 + 起终点刻度 + 各车圆点。
void Minimap(IRenderer& r, const Model& m) {
    if (m.outline.size() < 3) return;
    const float boxW = 214.f;
    const float boxH = 188.f;
    const float x = m.w - boxW - 18.f;
    const float y = m.h - boxH - 236.f;
    PlateBox(r, x, y, boxW, boxH, 0.55f);

    // 世界 XZ 包围盒 → 版面（等比缩放，别把赛道拉扁）。
    float minX = m.outline[0].x, maxX = minX;
    float minZ = m.outline[0].z, maxZ = minZ;
    for (const Vec3& p : m.outline) {
        minX = std::min(minX, p.x);
        maxX = std::max(maxX, p.x);
        minZ = std::min(minZ, p.z);
        maxZ = std::max(maxZ, p.z);
    }
    const float pad = 15.f;
    const float scale = std::min((boxW - 2.f * pad) / std::max(1.f, maxX - minX),
                                (boxH - 2.f * pad) / std::max(1.f, maxZ - minZ));
    const float ox = x + boxW * 0.5f - (minX + maxX) * 0.5f * scale;
    const float oz = y + boxH * 0.5f - (minZ + maxZ) * 0.5f * scale;

    const std::size_t n = m.outline.size();
    // 两遍画：先整条暗底（4 px），再压亮线（2 px）。这样不论落在路面、
    // 草地还是天空上都有对比度，而不是一条灰线糊在灰板上。
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3& a = m.outline[i];
        const Vec3& b = m.outline[(i + 1) % n];
        Line2D(r, ox + a.x * scale, oz + a.z * scale, ox + b.x * scale, oz + b.z * scale,
                  4.f, Alpha(kPlate, 0.85f));
    }
    // 已经跑过的一段比剩下的亮（弧长进度，不用另算）
    const std::size_t driven = static_cast<std::size_t>(
        Clampf(m.playerArcFrac, 0.f, 1.f) * static_cast<float>(n));
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3& a = m.outline[i];
        const Vec3& b = m.outline[(i + 1) % n];
        Line2D(r, ox + a.x * scale, oz + a.z * scale, ox + b.x * scale, oz + b.z * scale,
                  2.f, Alpha(kInk, (i < driven) ? 0.95f : 0.45f));
    }
    // 起终点刻度（垂直于中线的一小横）
    {
        const Vec3& p0 = m.outline[0];
        const Vec3& p1 = m.outline[1];
        const float dx = (p1.x - p0.x) * scale;
        const float dz = (p1.z - p0.z) * scale;
        const float len = std::max(1e-3f, std::sqrt(dx * dx + dz * dz));
        const float nx = -dz / len * 6.f;
        const float nz = dx / len * 6.f;
        const float cx = ox + p0.x * scale;
        const float cy = oz + p0.z * scale;
        Line2D(r, cx - nx, cy - nz, cx + nx, cy + nz, 2.f, kInk);
    }
    // 对手小色点（按名次取色），我在最上层：白点 + 红圈。
    for (const Rival& v : m.rivals) {
        if (v.isPlayer) continue;
        const std::size_t idx = static_cast<std::size_t>(
            Clampf(v.arcFrac, 0.f, 1.f) * static_cast<float>(n)) % n;
        const Vec3& p = m.outline[idx];
        Dot2D(r, ox + p.x * scale, oz + p.z * scale, 4.f,
                 kRivalDot[static_cast<std::size_t>(std::max(0, v.position - 1)) % 4],
                 Alpha(kPlate, 0.9f));
    }
    {
        const std::size_t idx = static_cast<std::size_t>(
            Clampf(m.playerArcFrac, 0.f, 1.f) * static_cast<float>(n)) % n;
        const Vec3& p = m.outline[idx];
        Dot2D(r, ox + p.x * scale, oz + p.z * scale, 6.f, kInk, kAccent);
    }
}

// 各段的左右半宽是分段线性的：按 y（米）在 breakpoint 之间插值。
float CarProfAt(const float* ys, const float* ws, int n, float y) {
    if (y <= ys[0]) return ws[0];
    for (int i = 0; i + 1 < n; ++i) {
        if (y <= ys[i + 1]) {
            const float span = ys[i + 1] - ys[i];
            const float t = span > 1e-6f ? (y - ys[i]) / span : 0.f;
            return ws[i] + (ws[i + 1] - ws[i]) * t;
        }
    }
    return ws[n - 1];
}

// 左下：一辆俯视 F1。比例取自 2025 车资产（5.300 m 长 / 1.909 m 宽 /
// 轴距 3.600 m / 前胎径 0.680 / 后胎径 0.754），所以轮子位置和车身宽度
// 与跑在赛道上的那台车是同一套数。
//   四个车轮 = FL / FR / RL / RR 的轮胎磨损
//   前翼 = partHealth[0] · 后翼 = [1] · 侧箱 = [2]（左右共用一个值）· 底盘 = [3]
// 坏到阈值以上会闪。几何在 tools/hud_car_preview.py 里有一份离线预览，
// 改这里的数字时同步改那份，否则截图坏了没法查（图形会话断时截不了图）。
void CarDiagram(IRenderer& r, const Model& m) {
    const float pw = 160.f;
    const float ph = 290.f;
    const float x = 14.f;
    const float y = m.h - ph - 16.f;
    // 比别的面板实很多：这是张示意图，赛道从底下透过来会把轮廓搞花。
    PlateBox(r, x, y, pw, ph, 0.82f);
    r.DrawRect2D(x, y, 3.f, ph, Alpha(kAccent, 0.6f));
    r.DrawText2D("CAR", x + 12.f, y + 6.f, 12, kDim);

    // 车长占满面板，其余按真车比例推出来。元 → 像素的标度 s。
    const float carTop = y + 24.f;
    const float carLenPx = ph - 24.f - (m.hasErs ? 34.f : 20.f);
    const float s = carLenPx / 5.30f;
    const float cx = x + pw * 0.5f;
    auto X = [&](float metres) { return cx + metres * s; };
    auto Y = [&](float metres) { return carTop + metres * s; };

    const float bad[4] = {
        1.f - m.partHealth[0],   // FW
        1.f - m.partHealth[1],   // RW
        1.f - m.partHealth[2],   // SP
        1.f - m.partHealth[3],   // FL
    };
    const Color cFloor = HealthColor(bad[3]);
    const Color cPod = HealthColor(bad[2]);
    const Color cFrontWing = HealthColor(bad[0]);
    const Color cRearWing = HealthColor(bad[1]);
    const Color cBody{0.22f, 0.24f, 0.28f, 1.f};
    const Color cDark{0.10f, 0.11f, 0.13f, 1.f};
    const Color cHalo{0.40f, 0.43f, 0.48f, 1.f};
    const Color cArm{0.30f, 0.33f, 0.38f, 1.f};
    // 发动机罩用底盘色的暗调，既保持部件可读，又不至于把后半段吞成灰块。
    const Color cCover{cFloor.r * 0.72f, cFloor.g * 0.72f,
                       cFloor.b * 0.72f, 1.f};

    auto pulse = [&](float bx, float by, float bw, float bh, float badv) {
        if (badv < 0.78f) return;
        if (std::fmod(m.raceClock, 0.7f) >= 0.35f) return;
        const Color halo = Alpha(HealthColor(badv), 1.f);
        r.DrawRect2D(bx - 2.f, by - 2.f, bw + 4.f, 2.f, halo);
        r.DrawRect2D(bx - 2.f, by + bh, bw + 4.f, 2.f, halo);
        r.DrawRect2D(bx - 2.f, by - 2.f, 2.f, bh + 4.f, halo);
        r.DrawRect2D(bx + bw, by - 2.f, 2.f, bh + 4.f, halo);
    };

    // 沿纵向一段段填一个左右对称的形体（halfW 由 y 决定）。
    auto taper = [&](float y0, float y1, const float* ys, const float* ws, int n,
                     Color c) {
        const float step = 1.f;
        for (float py = Y(y0); py < Y(y1); py += step) {
            const float m0 = (py - carTop) / s;
            const float hw = CarProfAt(ys, ws, n, m0 + 0.5f * step / s);
            if (hw <= 0.004f) continue;
            r.DrawRect2D(X(-hw), py, 2.f * hw * s, step + 1.f, c);
        }
    };

    // 侧箱（SP 色）：从中段最宽处向两端收。
    {
        const float py0 = 1.92f, py1 = 3.46f;
        const float ys[4] = {1.92f, 2.28f, 3.12f, 3.46f};
        const float ws[4] = {0.26f, 0.50f, 0.48f, 0.26f};
        for (int side = -1; side <= 1; side += 2) {
            const float step = 1.f;
            for (float py = Y(py0); py < Y(py1); py += step) {
                const float m0 = (py - carTop) / s;
                const float outer = CarProfAt(ys, ws, 4, m0 + 0.5f * step / s);
                const float xa = X(side * 0.165f);
                const float xb = X(side * outer);
                r.DrawRect2D(std::min(xa, xb), py, std::fabs(xb - xa), step + 1.f,
                             cPod);
            }
        }
    }

    // 底盘 / 中龙骨（FL 色）
    {
        const float ys[4] = {0.72f, 2.20f, 3.90f, 4.56f};
        const float ws[4] = {0.150f, 0.190f, 0.160f, 0.105f};
        taper(0.72f, 4.56f, ys, ws, 4, cFloor);
    }
    // 鼻锥（中性色）
    {
        const float ys[2] = {0.10f, 0.74f};
        const float ws[2] = {0.080f, 0.148f};
        taper(0.10f, 0.74f, ys, ws, 2, cBody);
    }
    // 发动机罩（底盘暗调）
    {
        const float ys[3] = {3.42f, 4.10f, 4.56f};
        const float ws[3] = {0.155f, 0.115f, 0.070f};
        taper(3.42f, 4.56f, ys, ws, 3, cCover);
    }

    // 座舱开口 + 光环
    r.DrawRect2D(X(-0.135f), Y(2.10f), 0.270f * s, 0.52f * s, cDark);
    r.DrawRect2D(X(-0.200f), Y(1.94f), 0.400f * s, 0.16f * s, cHalo);
    r.DrawRect2D(X(-0.055f), Y(1.72f), 0.110f * s, 0.22f * s, cHalo);

    // 前翼（FW 色）+ 端板
    r.DrawRect2D(X(-0.955f), Y(0.00f), 1.910f * s, 0.075f * s, cFrontWing);
    r.DrawRect2D(X(-0.955f), Y(0.00f), 0.050f * s, 0.185f * s, cDark);
    r.DrawRect2D(X(0.905f), Y(0.00f), 0.050f * s, 0.185f * s, cDark);
    pulse(X(-0.955f), Y(0.00f), 1.910f * s, 0.075f * s, bad[0]);

    // 后翼（RW 色）+ 立柱 + 端板
    r.DrawRect2D(X(-0.045f), Y(4.62f), 0.090f * s, 0.44f * s, cDark);
    r.DrawRect2D(X(-0.505f), Y(5.06f), 1.010f * s, 0.18f * s, cRearWing);
    r.DrawRect2D(X(-0.505f), Y(5.06f), 0.030f * s, 0.24f * s, cDark);
    r.DrawRect2D(X(0.475f), Y(5.06f), 0.030f * s, 0.24f * s, cDark);
    pulse(X(-0.505f), Y(5.06f), 1.010f * s, 0.18f * s, bad[1]);

    // 悬挂臂：把轮子和车身连起来，否则四个色块看着像漂浮的方框。
    const float tyreLen[4] = {0.680f, 0.680f, 0.754f, 0.754f};
    const float tyreWid[4] = {0.300f, 0.300f, 0.400f, 0.400f};
    const float tyreX[4] = {-0.800f, 0.800f, -0.785f, 0.785f};
    const float tyreY[4] = {0.85f, 0.85f, 4.45f, 4.45f};
    const int wearIdx[4] = {0, 1, 2, 3};   // FL / FR / RL / RR
    for (int w = 0; w < 4; ++w) {
        const float inner = tyreY[w] < 2.f ? 0.135f : 0.115f;
        const float sgn = tyreX[w] > 0.f ? 1.f : -1.f;
        const float xa = X(inner * sgn);
        const float xb = X(tyreX[w]);
        const float armW = std::fabs(xb - xa);
        for (int k = -1; k <= 1; k += 2) {
            r.DrawRect2D(std::min(xa, xb), Y(tyreY[w] + 0.10f * k) - 1.f, armW, 2.f,
                         cArm);
        }
    }
    // 轮胎：色 = 磨损，中间一道暗轮辋，一眼看出是轮子。
    for (int w = 0; w < 4; ++w) {
        const Color c = HealthColor(m.tireWear[wearIdx[w]]);
        const float hl = tyreLen[w] * 0.5f;
        const float hw = tyreWid[w] * 0.5f;
        r.DrawRect2D(X(tyreX[w] - hw), Y(tyreY[w] - hl), tyreWid[w] * s,
                     tyreLen[w] * s, c);
        // 轮毂按中心对齐：之前从 tyreX - hw*0.30 起画、宽 0.60×胎宽，
        // 实际跨 -0.15w..+0.45w，整个偏到一边去了。
        const float rimW = tyreWid[w] * 0.34f * s;
        const float rimH = tyreLen[w] * 0.46f * s;
        r.DrawRect2D(X(tyreX[w]) - rimW * 0.5f, Y(tyreY[w]) - rimH * 0.5f, rimW, rimH,
                     cDark);
        pulse(X(tyreX[w] - hw), Y(tyreY[w] - hl), tyreWid[w] * s, tyreLen[w] * s,
              m.tireWear[wearIdx[w]]);
    }

    if (m.hasErs) {
        r.DrawText2D("ERS", x + 12.f, y + ph - 20.f, 12, kDim);
        Bar2D(r, x + 48.f, y + ph - 21.f, 96.f, 10.f, m.ersCharge,
                 m.ersDeploying ? kSlow : Color::Blue());
    }
}

// 右下：速度 / 挡位 / 转速条。数字放在自己的底板里边，右边缘留出内边距，
// 不会被屏幕边缘切掉。
void Speed(IRenderer& r, const Model& m) {
    const float pw = 252.f;
    const float ph = 92.f;
    const float x = m.w - pw - 18.f;
    const float y = m.h - ph - 46.f;
    PlateBox(r, x, y, pw, ph, 0.44f);
    r.DrawRect2D(x, y, 3.f, ph, kAccent);

    // 挡位方块
    const std::string gear = (m.gear == 0) ? "R" : std::to_string(m.gear);
    const float gw = 52.f;
    const float gx = x + 12.f;
    r.DrawRect2D(gx, y + 20.f, gw, gw, Alpha(kPlate, 0.6f));
    r.DrawRect2D(gx, y + 20.f, gw, 2.f, kAccent);
    TextCenter(r, gear, gx + gw * 0.5f, y + 26.f, 34, kInk);

    // 速度：右对齐到面板内边距
    const float right = x + pw - 14.f;
    const std::string speed = std::to_string(static_cast<int>(std::lround(m.speedKmh)));
    TextOutlined(r, speed, right - r.MeasureText2D(speed, 46).x, y + 10.f, 46, kInk);
    TextRight(r, "KM/H", right, y + 60.f, 12, kDim);

    // 转速条：26 段，峰值扭矩以上转琥珀、升挡转速以上转红。
    // 和上面的速度板留 12 px 空隙，两块不再贴着。
    const float barW = pw;
    const float barX = x;
    const float barY = y + ph + 12.f;
    const float scale = std::max(1.f, m.rpmScale);
    const float frac = Clampf(m.rpm / scale, 0.f, 1.f);
    constexpr int segments = 26;
    const float pitch = barW / segments;
    r.DrawRect2D(barX - 3.f, barY - 3.f, barW + 6.f, 18.f, Alpha(kPlate, 0.82f));
    for (int i = 0; i < segments; ++i) {
        const float end = static_cast<float>(i + 1) / segments;
        const float left = barX + i * pitch + 1.f;
        const float fill = Clampf(frac * segments - i, 0.f, 1.f);
        const bool warning = m.rpmAmber > 0.f && end * scale >= m.rpmAmber;
        const bool shift = m.rpmRed > 0.f && m.rpm >= m.rpmRed;
        const float top = warning ? barY : barY + 2.f;
        const float h = warning ? 12.f : 10.f;
        r.DrawRect2D(left, top, pitch - 2.f, h, Alpha(kInk, 0.16f));
        if (fill > 0.f)
            r.DrawRect2D(left, top, (pitch - 2.f) * fill, h,
                         shift ? Color::Red() : (warning ? kSlow : kFast));
    }
}

// 右上：DRS / 主动尾翼。只显示这台车真的有的系统（VehicleCapability）。
void Aids(IRenderer& r, const Model& m) {
    float y = 14.f;
    auto pill = [&](const std::string& text, const Color& c) {
        const float tw = r.MeasureText2D(text, 17).x;
        const float bx = m.w - tw - 34.f;
        r.DrawRect2D(bx, y, tw + 20.f, 25.f, Alpha(kPlate, 0.55f));
        r.DrawRect2D(bx, y, 3.f, 25.f, c);
        r.DrawText2D(text, bx + 11.f, y + 4.f, 17, c);
        y += 31.f;
    };
    if (m.showDrs && m.drsActive) pill("DRS OPEN", kFast);
    else if (m.showDrs && m.drsAvailable) pill("DRS RDY", kSlow);
    if (m.showAero) pill(m.wingX ? "X-MODE" : "Z-MODE", m.wingX ? Color::Blue() : kSlow);
}

// 顶中：五盏红灯 + 抽干的细轨 + 大号描边数字。整个簇贴在上边缘（y = 10），
// 数字在灯座正下方，始终不进入画面中部的路面区域。
void Countdown(IRenderer& r, const Model& m) {
    const float cx = m.w * 0.5f;
    const float cell = 26.f;
    const float gap = 10.f;
    const float lights = 5.f * cell + 4.f * gap;
    const float houseW = lights + 28.f;
    const float houseH = cell + 20.f;
    const float houseX = cx - houseW * 0.5f;
    const float houseY = 10.f;
    // 灯座横条：五盏灯被一条横条包住，读起来是 HUD 部件，而不是悬在
    // 龙门架前面的几个方块。
    r.DrawRect2D(houseX, houseY, houseW, houseH, Alpha(kPlate, 0.62f));
    r.DrawRect2D(houseX, houseY, houseW, 2.f, Alpha(kAccent, 0.9f));
    const float ly = houseY + 10.f;
    for (int i = 0; i < 5; ++i) {
        // 灯序沿用原判据：0.7 s 一盏，第五盏亮起时正好 3.5 s 绿灯。
        const bool on = m.phaseTimer > 3.5f - static_cast<float>(i + 1) * 0.7f;
        const float lx = houseX + 14.f + static_cast<float>(i) * (cell + gap);
        r.DrawRect2D(lx, ly, cell, cell,
                     on ? Color{1.f, 0.13f, 0.10f, 1.f} : Color{0.14f, 0.15f, 0.19f, 1.f});
        if (on) r.DrawRect2D(lx + 4.f, ly + 4.f, cell - 8.f, cell - 8.f, Color{1.f, 0.48f, 0.34f, 1.f});
    }
    // 抽干的细轨：横条下沿，2 px（不是底板）。
    const float railY = houseY + houseH;
    const float rail = Clampf(m.phaseTimer / 3.5f, 0.f, 1.f);
    r.DrawRect2D(houseX, railY, houseW, 2.f, Alpha(kPlate, 0.45f));
    r.DrawRect2D(houseX, railY, houseW * rail, 2.f, Alpha(kInk, 0.8f));

    // 数字：紧贴灯座下方，每秒起手大一点、当秒内回落；纯描边无底板。
    const int count = std::min(3, std::max(1, static_cast<int>(std::ceil(m.phaseTimer))));
    const float within = m.phaseTimer - std::floor(m.phaseTimer);
    const int size = 76 + static_cast<int>(12.f * within);
    const std::string digits = std::to_string(count);
    TextOutlined(r, digits, cx - r.MeasureText2D(digits, size).x * 0.5f, railY + 12.f, size,
                 kInk);
}

void GoFlash(IRenderer& r, const Model& m) {
    // GO! 短促强调：0.9 s 内从大字号回落到静止字号，末段快速淡出。
    const float t = Clampf(m.raceClock / 0.9f, 0.f, 1.f);
    const int size = static_cast<int>(104.f - 26.f * t);
    const float a = 1.f - t * t * t;
    const std::string text = "GO!";
    const float tw = r.MeasureText2D(text, size).x;
    TextOutlined(r, text, m.w * 0.5f - tw * 0.5f, m.h * 0.10f, size, Alpha(kGo, a));
}

void Finish(IRenderer& r, const Model& m) {
    const float pw = 460.f;
    const float ph = 200.f;
    const float x = m.w * 0.5f - pw * 0.5f;
    const float y = m.h * 0.5f - ph * 0.5f;
    PlateBox(r, x, y, pw, ph, 0.55f);
    r.DrawRect2D(x, y, pw, 3.f, kAccent);
    TextCenter(r, "RACE FINISHED", m.w * 0.5f, y + 24.f, 34, kInk);
    TextCenter(r, "P" + std::to_string(m.position) + " / " + std::to_string(m.carCount),
               m.w * 0.5f, y + 76.f, 26, kInk);
    TextCenter(r, "TIME " + FormatTime(m.totalTime), m.w * 0.5f, y + 110.f, 20, kInk);
    TextCenter(r, "BEST " + FormatTime(m.bestLapTime), m.w * 0.5f, y + 136.f, 20, kBestLap);
    TextCenter(r, "ENTER = RESTART     ESC = MENU", m.w * 0.5f, y + 168.f, 18, kDim);
}

}  // namespace detail

// 一帧 HUD 的唯一入口。顺序就是下面这九步，任何面板都不许在别处再画一遍。
void Draw(IRenderer& r, const Model& m) {
    detail::Timing(r, m);
    detail::Standings(r, m);
    detail::Minimap(r, m);
    detail::CarDiagram(r, m);
    detail::Speed(r, m);
    detail::Aids(r, m);
    if (m.phase == Phase::Countdown) {
        detail::Countdown(r, m);
    } else if (m.phase == Phase::Racing && m.raceClock < 0.9f) {
        detail::GoFlash(r, m);
    } else if (m.phase == Phase::Finished) {
        detail::Finish(r, m);
    }
}

}  // namespace rush::engine::hud
