module;
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

module rush.engine.render;
import rush.engine.core;

// 软件光栅化的无头渲染后端（见 render.cppm 里的类注释）。它不建窗口、不碰 GPU，
// 只往一张 CPU 像素缓冲里画，所以 `--shot` 在锁屏 / 远程会话断开时照样能出图。
//
// 对齐目标不是"看起来差不多"，而是"和 raylib 后端同一种光、同一套字距"：
// 着色公式照抄 raylib_impl.cpp 的 GLSL，天空渐变照抄 BeginFrame，文字度量照抄
// raylib 默认字体（rtext.c，10px 1-bit 图集）。改这里的任何一条之前，先去那边
// 看一眼——两条通路一旦分叉，--shot 出来的图就不再能代表真机画面。

namespace apex {

namespace {

// ---------------------------------------------------------------------------
// 4x4 float 矩阵：行主序，列向量（out = M * v）。行主序是刻意的：core.cppm 的
// TransformToMatrix 就是行主序（a[3]/a[7]/a[11] 是平移），模型矩阵可以原样喂进来。
// ---------------------------------------------------------------------------
struct Mat4 {
    float a[16] = {1.f, 0.f, 0.f, 0.f,
                   0.f, 1.f, 0.f, 0.f,
                   0.f, 0.f, 1.f, 0.f,
                   0.f, 0.f, 0.f, 1.f};
};

inline Vec3 MulPoint(const Mat4& m, const Vec3& p) {
    return {m.a[0] * p.x + m.a[1] * p.y + m.a[2] * p.z + m.a[3],
            m.a[4] * p.x + m.a[5] * p.y + m.a[6] * p.z + m.a[7],
            m.a[8] * p.x + m.a[9] * p.y + m.a[10] * p.z + m.a[11]};
}

// 法线走 3x3 部分（raylib 的 lit 着色器用 mat3(matModel) * n，没有逆转置矩阵）。
inline Vec3 MulDirection(const Mat4& m, const Vec3& d) {
    return {m.a[0] * d.x + m.a[1] * d.y + m.a[2] * d.z,
            m.a[4] * d.x + m.a[5] * d.y + m.a[6] * d.z,
            m.a[8] * d.x + m.a[9] * d.y + m.a[10] * d.z};
}

// rlgl 的 MatrixLookAt：右手系，相机 +Z 指向背后，视线方向是 -Z。
Mat4 ViewMatrix(const CameraDesc& cam) {
    const Vec3 z = Normalize(cam.position - cam.target);
    Vec3 x = Cross(cam.up, z);
    if (LengthSq(x) < 1e-12f) x = Cross(Vec3{0.f, 0.f, 1.f}, z);   // up 与视线平行时的兜底
    x = Normalize(x);
    const Vec3 y = Cross(z, x);
    Mat4 m;
    m.a[0] = x.x; m.a[1] = x.y; m.a[2] = x.z;  m.a[3] = -Dot(x, cam.position);
    m.a[4] = y.x; m.a[5] = y.y; m.a[6] = y.z;  m.a[7] = -Dot(y, cam.position);
    m.a[8] = z.x; m.a[9] = z.y; m.a[10] = z.z; m.a[11] = -Dot(z, cam.position);
    return m;
}

// raylib BeginMode3D 的裁剪面：rlFrustum(-right, right, -top, top, 0.01, 1000.0)。
constexpr float kNearPlane = 0.01f;
// raylib 默认光照颜色（raylib_impl.cpp kDefaultLightColor），不是环境里的太阳色。
constexpr float kLightColor[3] = {1.0f, 0.97f, 0.92f};
// 高光指数：lit 着色器里是 pow(..., 40.0)。
constexpr float kSpecularPower = 40.f;

inline uint8_t ToByte(float v) {
    const float c = Clampf(v, 0.f, 1.f) * 255.f + 0.5f;
    return static_cast<uint8_t>(c < 0.f ? 0.f : (c > 255.f ? 255.f : c));
}

inline Vec3 ToVec3(const float v[3]) { return {v[0], v[1], v[2]}; }

// ---------------------------------------------------------------------------
// 内置位图字库 = raylib 的默认字体（rtext.c LoadFontDefault）：128x128 的 1-bit
// 图集，字符高 10px，每格之间 1px 间隔。宽度表与图集位同样从那里逐字搬过来，
// 所以 MeasureText / DrawText 的结果和 raylib 后端一致（HUD 排版不会歪）。
// 只搬 ASCII 32..126（95 个字符）：HUD 与调试文字够用，超出的码位按 '?' 画。
// ---------------------------------------------------------------------------
constexpr int kFontBaseSize = 10;    // raylib defaultFont.baseSize
constexpr int kFontAtlasWidth = 128;
constexpr int kFontGlyphCount = 95;  // ASCII 32..126
constexpr int kTextLineSpacing = 2;  // rtext.c: static int textLineSpacing = 2

// 图集位：raylib rtext.c LoadFontDefault 的 defaultFontData[512] 原样搬来。
constexpr uint32_t kFontAtlasBits[512] = {
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00200020u, 0x0001b000u, 0x00000000u, 0x00000000u,
    0x8ef92520u, 0x00020a00u, 0x7dbe8000u, 0x1f7df45fu, 0x4a2bf2a0u, 0x0852091eu, 0x41224000u, 0x10041450u,
    0x2e292020u, 0x08220812u, 0x41222000u, 0x10041450u, 0x10f92020u, 0x3efa084cu, 0x7d22103cu, 0x107df7deu,
    0xe8a12020u, 0x08220832u, 0x05220800u, 0x10450410u, 0xa4a3f000u, 0x08520832u, 0x05220400u, 0x10450410u,
    0xe2f92020u, 0x0002085eu, 0x7d3e0281u, 0x107df41fu, 0x00200000u, 0x8001b000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0xc0000fbeu, 0xfbf7e00fu, 0x5fbf7e7du, 0x0050bee8u,
    0x440808a2u, 0x0a142fe8u, 0x50810285u, 0x0050a048u, 0x49e428a2u, 0x0a142828u, 0x40810284u, 0x0048a048u,
    0x10020fbeu, 0x09f7ebafu, 0xd89f3e84u, 0x0047a04fu, 0x09e48822u, 0x0a142aa1u, 0x50810284u, 0x0048a048u,
    0x04082822u, 0x0a142fa0u, 0x50810285u, 0x0050a248u, 0x00008fbeu, 0xfbf42021u, 0x5f817e7du, 0x07d09ce8u,
    0x00008000u, 0x00000fe0u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x000c0180u,
    0xdfbf4282u, 0x0bfbf7efu, 0x42850505u, 0x004804bfu, 0x50a142c6u, 0x08401428u, 0x42852505u, 0x00a808a0u,
    0x50a146aau, 0x08401428u, 0x42852505u, 0x00081090u, 0x5fa14a92u, 0x0843f7e8u, 0x7e792505u, 0x00082088u,
    0x40a15282u, 0x08420128u, 0x40852489u, 0x00084084u, 0x40a16282u, 0x0842022au, 0x40852451u, 0x00088082u,
    0xc0bf4282u, 0xf843f42fu, 0x7e85fc21u, 0x3e0900bfu, 0x00000000u, 0x00000004u, 0x00000000u, 0x000c0180u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x04000402u, 0x41482000u, 0x00000000u, 0x00000800u,
    0x04000404u, 0x4100203cu, 0x00000000u, 0x00000800u, 0xf7df7df0u, 0x514bef85u, 0xbefbefbeu, 0x04513befu,
    0x14414500u, 0x494a2885u, 0xa28a28aau, 0x04510820u, 0xf44145f0u, 0x474a289du, 0xa28a28aau, 0x04510be0u,
    0x14414510u, 0x494a2884u, 0xa28a28aau, 0x02910a00u, 0xf7df7df0u, 0xd14a2f85u, 0xbefbe8aau, 0x011f7be0u,
    0x00000000u, 0x00400804u, 0x20080000u, 0x00000000u, 0x00000000u, 0x00600f84u, 0x20080000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0xac000000u, 0x00000f01u, 0x00000000u, 0x00000000u,
    0x24000000u, 0x00000f01u, 0x00000000u, 0x06000000u, 0x24000000u, 0x00000f01u, 0x00000000u, 0x09108000u,
    0x24fa28a2u, 0x00000f01u, 0x00000000u, 0x013e0000u, 0x2242252au, 0x00000f52u, 0x00000000u, 0x038a8000u,
    0x2422222au, 0x00000f29u, 0x00000000u, 0x010a8000u, 0x2412252au, 0x00000f01u, 0x00000000u, 0x010a8000u,
    0x24fbe8beu, 0x00000f01u, 0x00000000u, 0x0ebe8000u, 0xac020000u, 0x00000f01u, 0x00000000u, 0x00048000u,
    0x0003e000u, 0x00000f00u, 0x00000000u, 0x00008000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000038u, 0x8443b80eu, 0x00203a03u, 0x02bea080u, 0xf0000020u, 0xc452208au, 0x04202b02u,
    0xf8029122u, 0x07f0003bu, 0xe44b388eu, 0x02203a02u, 0x081e8a1cu, 0x0411e92au, 0xf4420be0u, 0x01248202u,
    0xe8140414u, 0x05d104bau, 0xe7c3b880u, 0x00893a0au, 0x283c0e1cu, 0x04500902u, 0xc4400080u, 0x00448002u,
    0xe8208422u, 0x04500002u, 0x80400000u, 0x05200002u, 0x083e8e00u, 0x04100002u, 0x804003e0u, 0x07000042u,
    0xf8008400u, 0x07f00003u, 0x80400000u, 0x04000022u, 0x00000000u, 0x00000000u, 0x80400000u, 0x04000002u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00800702u, 0x1848a0c2u, 0x84010000u, 0x02920921u,
    0x01042642u, 0x00005121u, 0x42023f7fu, 0x00291002u, 0xefc01422u, 0x7efdfbf7u, 0xefdfa109u, 0x03bbbbf7u,
    0x28440f12u, 0x42850a14u, 0x20408109u, 0x01111010u, 0x28440408u, 0x42850a14u, 0x2040817fu, 0x01111010u,
    0xefc78204u, 0x7efdfbf7u, 0xe7cf8109u, 0x011111f3u, 0x2850a932u, 0x42850a14u, 0x2040a109u, 0x01111010u,
    0x2850b840u, 0x42850a14u, 0xefdfbf79u, 0x03bbbbf7u, 0x001fa020u, 0x00000000u, 0x00001000u, 0x00000000u,
    0x00002070u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x08022800u, 0x00012283u, 0x02430802u, 0x01010001u, 0x8404147cu, 0x20000144u, 0x80048404u, 0x00823f08u,
    0xdfbf4284u, 0x7e03f7efu, 0x142850a1u, 0x0000210au, 0x50a14684u, 0x528a1428u, 0x142850a1u, 0x03efa17au,
    0x50a14a9eu, 0x52521428u, 0x142850a1u, 0x02081f4au, 0x50a15284u, 0x4a221428u, 0xf42850a1u, 0x03efa14bu,
    0x50a16284u, 0x4a521428u, 0x042850a1u, 0x0228a17au, 0xdfbf427cu, 0x7e8bf7efu, 0xf7efdfbfu, 0x03efbd0bu,
    0x00000000u, 0x04000000u, 0x00000000u, 0x00000008u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00200508u, 0x00840400u, 0x11458122u, 0x00014210u,
    0x00514294u, 0x51420800u, 0x20a22a94u, 0x0050a508u, 0x00200000u, 0x00000000u, 0x00050000u, 0x08000000u,
    0xfefbefbeu, 0xfbefbefbu, 0xfbeb9114u, 0x00fbefbeu, 0x20820820u, 0x8a28a20au, 0x8a289114u, 0x3e8a28a2u,
    0xfefbefbeu, 0xfbefbe0bu, 0x8a289114u, 0x008a28a2u, 0x228a28a2u, 0x08208208u, 0x8a289114u, 0x088a28a2u,
    0xfefbefbeu, 0xfbefbefbu, 0xfa2f9114u, 0x00fbefbeu, 0x00000000u, 0x00000040u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000020u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00210100u, 0x00000004u, 0x00000000u, 0x00000000u, 0x14508200u, 0x00001402u, 0x00000000u, 0x00000000u,
    0x00000010u, 0x00000020u, 0x00000000u, 0x00000000u, 0xa28a28beu, 0x00002228u, 0x00000000u, 0x00000000u,
    0xa28a28aau, 0x000022e8u, 0x00000000u, 0x00000000u, 0xa28a28aau, 0x000022a8u, 0x00000000u, 0x00000000u,
    0xa28a28aau, 0x000022e8u, 0x00000000u, 0x00000000u, 0xbefbefbeu, 0x00003e2fu, 0x00000000u, 0x00000000u,
    0x00000004u, 0x00002028u, 0x00000000u, 0x00000000u, 0x80000000u, 0x00003e0fu, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u
};

// 字形宽度（ASCII 32..126）：raylib charsWidth[] 的前 95 项。MeasureText 用它，
// 所以测量结果和 raylib 后端逐像素一致。
constexpr uint8_t kGlyphAdvanceWidth[95] = {
    3, 1, 4, 6, 5, 7, 6, 2, 3, 3, 5, 5, 2, 4, 1, 7,
    5, 2, 5, 5, 5, 5, 5, 5, 5, 5, 1, 1, 3, 4, 3, 6,
    7, 6, 6, 6, 6, 6, 6, 6, 6, 3, 5, 6, 5, 7, 6, 6,
    6, 6, 6, 6, 7, 6, 7, 7, 6, 6, 6, 2, 7, 2, 3, 5,
    2, 5, 5, 5, 5, 5, 4, 5, 5, 1, 2, 5, 2, 5, 5, 5,
    5, 5, 5, 5, 4, 5, 5, 5, 5, 5, 5, 3, 1, 3, 4
};

struct GlyphRect {
    int x = 0, y = 0, w = 0, h = 0;
};

// raylib 的图集布局是顺序铺 + 换行，不是等宽网格：必须照它的算法走一遍才对得上
// 每个字符的矩形（见 rtext.c 里 currentPosX / testPosX 那段）。
const std::vector<GlyphRect>& GlyphTable() {
    static const std::vector<GlyphRect> table = [] {
        std::vector<GlyphRect> rects(kFontGlyphCount);
        const int divisor = 1;
        int currentLine = 0;
        int currentPosX = divisor;
        int testPosX = divisor;
        for (int i = 0; i < kFontGlyphCount; ++i) {
            GlyphRect& r = rects[i];
            r.x = currentPosX;
            r.y = divisor + currentLine * (kFontBaseSize + divisor);
            r.w = kGlyphAdvanceWidth[i];
            r.h = kFontBaseSize;
            testPosX += r.w + divisor;
            if (testPosX >= kFontAtlasWidth) {
                ++currentLine;
                currentPosX = 2 * divisor + r.w;
                testPosX = currentPosX;
                r.x = divisor;
                r.y = divisor + currentLine * (kFontBaseSize + divisor);
            } else {
                currentPosX = testPosX;
            }
        }
        return rects;
    }();
    return table;
}

// 码位 → 字形矩形；字库里没有的一律退到 '?'（和 raylib GetGlyphIndex 同一种兜底）。
const GlyphRect& GlyphFor(unsigned char ch) {
    int index = static_cast<int>(ch) - 32;
    if (index < 0 || index >= kFontGlyphCount) index = '?' - 32;
    return GlyphTable()[static_cast<size_t>(index)];
}

// 图集的 1-bit 数据是 32 位字按位展开的：像素 p 取第 (p>>5) 个字的第 (p&31) 位。
inline bool AtlasBit(int x, int y) {
    if (x < 0 || x >= kFontAtlasWidth || y < 0 || y >= kFontAtlasWidth) return false;
    const int bit = y * kFontAtlasWidth + x;
    return ((kFontAtlasBits[bit >> 5] >> (bit & 31)) & 1u) != 0u;
}

// raylib MeasureTextEx 的宽度：每字符累加图集字形宽（advanceX 为 0 时用 recs.width），
// 最后一并乘缩放，再加上 (字符数-1) 个间距。spacing = size/10，是**整数除法**。
Vec2f MeasureTextLikeRaylib(const std::string& text, int size) {
    const int fontSize = size < kFontBaseSize ? kFontBaseSize : size;
    const int spacing = fontSize / kFontBaseSize;
    const float scale = static_cast<float>(fontSize) / static_cast<float>(kFontBaseSize);

    float lineWidth = 0.f, widestLine = 0.f;
    int lineChars = 0, widestChars = 0;
    for (unsigned char ch : text) {
        if (ch == '\n') {
            widestLine = std::max(widestLine, lineWidth);
            widestChars = std::max(widestChars, lineChars);
            lineWidth = 0.f;
            lineChars = 0;
        } else {
            lineWidth += static_cast<float>(GlyphFor(ch).w);
            ++lineChars;
        }
    }
    widestLine = std::max(widestLine, lineWidth);
    widestChars = std::max(widestChars, lineChars);

    // raylib 的 MeasureText 返回 (int)，这里保持同样的截断，调用方的布局才对得上。
    const float width = widestLine * scale +
                        (widestChars > 0 ? static_cast<float>(widestChars - 1) * spacing : 0.f);
    // raylib_impl.cpp 的 MeasureText2D 报的高度就是字号（单行）；多行时 raylib 的
    // MeasureTextEx 会加 (size + 2) 每行，两者一致的是单行这一档。
    return {static_cast<float>(static_cast<int>(width)), static_cast<float>(fontSize)};
}

// ---------------------------------------------------------------------------
// minimál PNG 写入器（zlib 的 stored block，不做压缩）。不引第三方头是为了不碰
// CMakeLists：stb_image_write.h 在 raylib-src/src/external/ 下，不属于任何目标的
// include 路径。stored block 只是"不压缩"，PNG 结构（CRC32 / Adler-32 / 块序）是
// 完整的，任何解码器都能读。
// ---------------------------------------------------------------------------
uint32_t Crc32Update(uint32_t crc, const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320u & (~(crc & 1u) + 1u));
    }
    return crc;
}

uint32_t Adler32(const std::vector<uint8_t>& data) {
    uint32_t a = 1, b = 0;
    for (const uint8_t byte : data) {
        a = (a + byte) % 65521u;
        b = (b + a) % 65521u;
    }
    return (b << 16) | a;
}

void PushU32BE(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(static_cast<uint8_t>((v >> 24) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 16) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
}

void PushChunk(std::vector<uint8_t>& out, const char type[5], const std::vector<uint8_t>& body) {
    PushU32BE(out, static_cast<uint32_t>(body.size()));
    const size_t crcStart = out.size();
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(type[i]));
    out.insert(out.end(), body.begin(), body.end());
    const uint32_t crc = Crc32Update(0xFFFFFFFFu, out.data() + crcStart, out.size() - crcStart) ^
                         0xFFFFFFFFu;
    PushU32BE(out, crc);
}

bool WritePng(const std::string& path, int width, int height, const std::vector<uint8_t>& rgba) {
    if (width <= 0 || height <= 0) return false;
    if (rgba.size() < static_cast<size_t>(width) * static_cast<size_t>(height) * 4u) return false;

    // 原始扫描线：每行前置一个 filter 字节（0 = None）。
    std::vector<uint8_t> raw;
    raw.reserve(static_cast<size_t>(height) * (static_cast<size_t>(width) * 4u + 1u));
    for (int y = 0; y < height; ++y) {
        raw.push_back(0);
        const size_t rowStart = static_cast<size_t>(y) * static_cast<size_t>(width) * 4u;
        raw.insert(raw.end(), rgba.begin() + static_cast<ptrdiff_t>(rowStart),
                   rgba.begin() + static_cast<ptrdiff_t>(rowStart + static_cast<size_t>(width) * 4u));
    }

    // zlib 容器 + 若干 stored deflate 块（每块 <= 65535 字节）。
    std::vector<uint8_t> z;
    z.reserve(raw.size() + raw.size() / 65535u * 5u + 16u);
    z.push_back(0x78);   // CMF: deflate, 32K window
    z.push_back(0x01);   // FLG: no dict, fastest
    size_t offset = 0;
    do {
        const size_t chunk = std::min<size_t>(65535u, raw.size() - offset);
        const bool final = offset + chunk >= raw.size();
        z.push_back(static_cast<uint8_t>(final ? 1u : 0u));
        z.push_back(static_cast<uint8_t>(chunk & 0xFFu));
        z.push_back(static_cast<uint8_t>((chunk >> 8) & 0xFFu));
        z.push_back(static_cast<uint8_t>(~chunk & 0xFFu));
        z.push_back(static_cast<uint8_t>((~chunk >> 8) & 0xFFu));
        z.insert(z.end(), raw.begin() + static_cast<ptrdiff_t>(offset),
                 raw.begin() + static_cast<ptrdiff_t>(offset + chunk));
        offset += chunk;
    } while (offset < raw.size());
    PushU32BE(z, Adler32(raw));

    std::vector<uint8_t> png;
    const uint8_t signature[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    png.insert(png.end(), signature, signature + 8);

    std::vector<uint8_t> ihdr;
    PushU32BE(ihdr, static_cast<uint32_t>(width));
    PushU32BE(ihdr, static_cast<uint32_t>(height));
    ihdr.push_back(8);   // bit depth
    ihdr.push_back(6);   // colour type: RGBA
    ihdr.push_back(0);   // compression
    ihdr.push_back(0);   // filter
    ihdr.push_back(0);   // interlace
    PushChunk(png, "IHDR", ihdr);
    PushChunk(png, "IDAT", z);
    PushChunk(png, "IEND", {});

    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    out.write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));
    out.close();
    return static_cast<bool>(out);
}

// ---------------------------------------------------------------------------
// 一帧的画布：像素、深度、相机、天光。所有绘制都以 Canvas& 为参数的自由函数，
// 这样后端类本身只是一个薄壳（纯虚接口的实现 + 资源表）。
// ---------------------------------------------------------------------------
struct OwnedTexture {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> pixels;   // RGBA8 copy
};

struct Canvas {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> color;    // RGBA8，行主序，第 0 行 = 屏幕顶行
    std::vector<float> depth;      // 1/w，0 = 远平面
    CameraDesc camera;
    Mat4 view;
    float focalX = 1.f;            // 1/(tan(fov/2)*aspect)
    float focalY = 1.f;            // 1/tan(fov/2)
    Environment env;
    float fogColor[3] = {0.78f, 0.83f, 0.88f};
    float fogDensity = 0.f;
};

void UpdateCamera(Canvas& c) {
    c.view = ViewMatrix(c.camera);
    const float halfFov = 0.5f * c.camera.fovYDeg * kDegToRad;
    const float tanHalf = std::tan(halfFov);
    const float aspect = c.height > 0 ? static_cast<float>(c.width) / static_cast<float>(c.height)
                                      : 1.f;
    c.focalY = std::fabs(tanHalf) > 1e-6f ? 1.f / tanHalf : 1.f;
    c.focalX = c.focalY / (aspect > 1e-6f ? aspect : 1.f);
}

bool ResizeCanvas(Canvas& c, int width, int height) {
    if (width <= 0 || height <= 0) return false;
    if (c.width == width && c.height == height && !c.color.empty()) return true;
    c.width = width;
    c.height = height;
    c.color.assign(static_cast<size_t>(width) * static_cast<size_t>(height) * 4u, 0);
    c.depth.assign(static_cast<size_t>(width) * static_cast<size_t>(height), 0.f);
    UpdateCamera(c);
    return true;
}

inline void StorePixel(Canvas& c, int index, float r, float g, float b, float a) {
    uint8_t* p = &c.color[static_cast<size_t>(index) * 4u];
    const float alpha = Clampf(a, 0.f, 1.f);
    const float inv = 1.f - alpha;
    const float dr = static_cast<float>(p[0]) / 255.f;
    const float dg = static_cast<float>(p[1]) / 255.f;
    const float db = static_cast<float>(p[2]) / 255.f;
    const float da = static_cast<float>(p[3]) / 255.f;
    // raylib 的默认混合是 BLEND_ALPHA：src*a + dst*(1-a)。这是叠加，不是覆盖。
    p[0] = ToByte(r * alpha + dr * inv);
    p[1] = ToByte(g * alpha + dg * inv);
    p[2] = ToByte(b * alpha + db * inv);
    p[3] = ToByte(alpha + da * inv);
}

// raylib_impl.cpp BeginFrame 的天空：纵向渐变，参数是**相机俯仰**而不是屏幕行。
// 地平线（仰角 0）落在 y = H/2 * (1 + tan(pitch)/tan(halfFov))，抬头/低头整条渐变
// 跟着上下跑。地平线以下用雾色——远景地形铺不到的地方必须和雾是同一片颜色。
void DrawSky(Canvas& c) {
    const Environment& e = c.env;
    const Vec3 look = c.camera.target - c.camera.position;
    const float len = Length(look);
    const float halfFov = 0.5f * c.camera.fovYDeg * kDegToRad;
    const float tanHalf = std::tan(halfFov);
    const float pitch = len > 1e-6f ? std::asin(Clampf(look.y / len, -1.f, 1.f)) : 0.f;
    const float horizonFrac =
        std::fabs(tanHalf) > 1e-6f ? 0.5f * (1.f + std::tan(pitch) / tanHalf) : 0.5f;
    const int horizonY = static_cast<int>(Clampf(horizonFrac, 0.f, 1.f) *
                                          static_cast<float>(c.height) + 0.5f);

    const auto skyAt = [&](float elevationRad) {
        const float span = std::max(halfFov, 1e-4f);
        const float t = Clampf(elevationRad / span, 0.f, 1.f);
        return Vec3{e.skyBottom[0] + (e.skyTop[0] - e.skyBottom[0]) * t,
                    e.skyBottom[1] + (e.skyTop[1] - e.skyBottom[1]) * t,
                    e.skyBottom[2] + (e.skyTop[2] - e.skyBottom[2]) * t};
    };
    const Vec3 zenith = skyAt(pitch + halfFov);   // 屏幕最上一行的仰角
    const Vec3 horizon = skyAt(0.f);
    const Vec3 below = ToVec3(e.fogColor);

    // 太阳高光（V4-P8）：与 raylib 后端共用 PlanSunGlow 的几何/强度，这里按
    // DrawCircleGradient 的公式逐像素铺（rgb 恒定、alpha 从中心线性到 0）。
    const SunGlowPlan sun = PlanSunGlow(c.camera, c.env, c.width, c.height);
    const auto applySun = [&sun](float& r, float& g, float& b, float px, float py) {
        for (const SunLayer& layer : sun.layers) {
            if (layer.color.a <= 0.002f || layer.radius <= 0.f) continue;
            const float dx = px - layer.center.x;
            const float dy = py - layer.center.y;
            if (std::fabs(dx) >= layer.radius || std::fabs(dy) >= layer.radius) continue;
            const float d2 = dx * dx + dy * dy;
            if (d2 >= layer.radius * layer.radius) continue;
            const float a = layer.color.a * (1.f - std::sqrt(d2) / layer.radius);
            r += (layer.color.r - r) * a;
            g += (layer.color.g - g) * a;
            b += (layer.color.b - b) * a;
        }
    };

    for (int y = 0; y < c.height; ++y) {
        Vec3 row;
        if (y < horizonY) {
            const float t = (static_cast<float>(y) + 0.5f) / static_cast<float>(std::max(horizonY, 1));
            row = zenith + (horizon - zenith) * t;
        } else {
            const int span = std::max(c.height - horizonY, 1);
            const float t = (static_cast<float>(y - horizonY) + 0.5f) / static_cast<float>(span);
            row = horizon + (below - horizon) * t;
        }
        const float py = static_cast<float>(y) + 0.5f;
        for (int x = 0; x < c.width; ++x) {
            float r = row.x, g = row.y, b = row.z;
            if (sun.visible) applySun(r, g, b, static_cast<float>(x) + 0.5f, py);
            const size_t i = static_cast<size_t>(y * c.width + x) * 4u;
            c.color[i + 0] = ToByte(r);
            c.color[i + 1] = ToByte(g);
            c.color[i + 2] = ToByte(b);
            c.color[i + 3] = 255;
        }
    }
}

// ---------------------------------------------------------------------------
// 3D 管线：模型 → 视图 → 近平面裁剪 → 投影 → z-buffer 光栅 → 着色
// ---------------------------------------------------------------------------

// 一个已经过模型/视图变换的顶点。normal 是世界空间的**未归一化**向量：raylib 的
// lit 着色器也是在片元里才 normalize（插值后再归一化，长三角形的高光才对）。
struct Vtx {
    Vec3 view;
    Vec3 world;
    Vec3 normal;
    float rgba[4] = {1.f, 1.f, 1.f, 1.f};
    float uv[2] = {0.f, 0.f};
};

// 屏空间顶点。attr 是 {世界坐标3, 世界法线3, 颜色4, uv2} 各除以 w 之后的缓存——
// 透视正确插值就是把 a/w 在屏幕空间线性插值，再用插出来的 1/w 除回去。
struct PVtx {
    float x = 0.f, y = 0.f;
    float invW = 0.f;
    float attr[13] = {};
};

struct DrawState {
    const OwnedTexture* tex = nullptr;
    bool lit = false;    // 带贴图才走方向光 + 高光的 lit 通路
    bool cull = true;    // 背面剔除；汽车外观那种绕序反了的网格要关掉
    bool fog = true;     // DrawMeshShadow 在真机上用的是 raylib 默认着色器，没有雾
    HeadlessBackend::Diagnostics* stats = nullptr;
};

inline Vtx MakeVertex(const MeshData& mesh, uint32_t index, const Mat4& model, const Mat4& view,
                      const Color& tint) {
    Vtx v;
    v.world = MulPoint(model, mesh.positions[index]);
    v.view = MulPoint(view, v.world);
    // raylib 对缺失的法线/顶点色有属性默认值（法线 (0,0,1)、颜色白），这里照做。
    const Vec3 n = index < mesh.normals.size() ? mesh.normals[index] : Vec3{0.f, 0.f, 1.f};
    v.normal = MulDirection(model, n);
    if (!mesh.colors.empty()) {
        const size_t c = static_cast<size_t>(index) * 4u;
        v.rgba[0] = static_cast<float>(mesh.colors[c + 0]) / 255.f;
        v.rgba[1] = static_cast<float>(mesh.colors[c + 1]) / 255.f;
        v.rgba[2] = static_cast<float>(mesh.colors[c + 2]) / 255.f;
        v.rgba[3] = static_cast<float>(mesh.colors[c + 3]) / 255.f;
    }
    if (!mesh.uvs.empty() && index * 2u + 1u < mesh.uvs.size()) {
        v.uv[0] = mesh.uvs[index * 2u + 0u];
        v.uv[1] = mesh.uvs[index * 2u + 1u];
    }
    // tint 就是 raylib 的 colDiffuse：lit 与 color 两条通路都乘它（alpha 也乘）。
    v.rgba[0] *= Clampf(tint.r, 0.f, 1.f);
    v.rgba[1] *= Clampf(tint.g, 0.f, 1.f);
    v.rgba[2] *= Clampf(tint.b, 0.f, 1.f);
    v.rgba[3] *= Clampf(tint.a, 0.f, 1.f);
    return v;
}

inline Vtx LerpVtx(const Vtx& a, const Vtx& b, float t) {
    const auto mix = [t](float x, float y) { return x + (y - x) * t; };
    Vtx v;
    v.view = {mix(a.view.x, b.view.x), mix(a.view.y, b.view.y), mix(a.view.z, b.view.z)};
    v.world = {mix(a.world.x, b.world.x), mix(a.world.y, b.world.y), mix(a.world.z, b.world.z)};
    v.normal = {mix(a.normal.x, b.normal.x), mix(a.normal.y, b.normal.y), mix(a.normal.z, b.normal.z)};
    for (int i = 0; i < 4; ++i) v.rgba[i] = mix(a.rgba[i], b.rgba[i]);
    for (int i = 0; i < 2; ++i) v.uv[i] = mix(a.uv[i], b.uv[i]);
    return v;
}

// 近平面裁剪（Sutherland-Hodgman，只有一个平面：视图空间 z <= -near）。不做这一步，
// 相机后方的顶点会除以负的 w，三角形直接翻面——屏幕上是乱飞的"反向"多边形。
int ClipNear(const Vtx in[3], Vtx out[4]) {
    int count = 0;
    for (int i = 0; i < 3; ++i) {
        const Vtx& cur = in[i];
        const Vtx& next = in[(i + 1) % 3];
        const bool curIn = cur.view.z <= -kNearPlane;
        const bool nextIn = next.view.z <= -kNearPlane;
        if (curIn) out[count++] = cur;
        if (curIn != nextIn) {
            const float dz = next.view.z - cur.view.z;
            const float t = std::fabs(dz) > 1e-9f ? (-kNearPlane - cur.view.z) / dz : 0.f;
            out[count++] = LerpVtx(cur, next, Clampf(t, 0.f, 1.f));
        }
    }
    return count;
}

PVtx Project(const Canvas& c, const Vtx& v) {
    const float w = -v.view.z;             // 裁剪之后必然 > 0
    const float invW = w > 1e-9f ? 1.f / w : 0.f;
    const float ndcX = v.view.x * c.focalX * invW;
    const float ndcY = v.view.y * c.focalY * invW;
    PVtx p;
    p.x = (ndcX * 0.5f + 0.5f) * static_cast<float>(c.width);
    p.y = (0.5f - ndcY * 0.5f) * static_cast<float>(c.height);   // 屏幕 y 向下
    p.invW = invW;
    p.attr[0] = v.world.x * invW;
    p.attr[1] = v.world.y * invW;
    p.attr[2] = v.world.z * invW;
    p.attr[3] = v.normal.x * invW;
    p.attr[4] = v.normal.y * invW;
    p.attr[5] = v.normal.z * invW;
    p.attr[6] = v.rgba[0] * invW;
    p.attr[7] = v.rgba[1] * invW;
    p.attr[8] = v.rgba[2] * invW;
    p.attr[9] = v.rgba[3] * invW;
    p.attr[10] = v.uv[0] * invW;
    p.attr[11] = v.uv[1] * invW;
    return p;
}

// 片元着色。逐条对齐 raylib_impl.cpp 的两个 GLSL：
//   lit   = texColor * lighting + spec * lightColor * intensity * 0.5，再按距离混雾；
//   color = 顶点色 * tint，不打光，只混雾。
void ShadeFragment(const Canvas& c, const DrawState& st, const float at[13], float out[4]) {
    float r = at[6], g = at[7], b = at[8];
    float a = at[9];
    if (st.tex != nullptr) {
        const OwnedTexture& t = *st.tex;
        // 最近邻点采样（raylib 那边是三线性 + mipmap；这里只是点采样，报告里写明）。
        const float u = at[10] - std::floor(at[10]);   // 默认 REPEAT 环绕
        const float v = at[11] - std::floor(at[11]);
        int tx = static_cast<int>(u * static_cast<float>(t.width));
        int ty = static_cast<int>(v * static_cast<float>(t.height));
        tx = std::min(std::max(tx, 0), t.width - 1);
        ty = std::min(std::max(ty, 0), t.height - 1);
        const size_t i =
            (static_cast<size_t>(ty) * static_cast<size_t>(t.width) + static_cast<size_t>(tx)) * 4u;
        r *= static_cast<float>(t.pixels[i + 0u]) / 255.f;
        g *= static_cast<float>(t.pixels[i + 1u]) / 255.f;
        b *= static_cast<float>(t.pixels[i + 2u]) / 255.f;
        a *= static_cast<float>(t.pixels[i + 3u]) / 255.f;
        if (st.stats != nullptr) ++st.stats->texturedSamples;
    }
    const Vec3 p{at[0], at[1], at[2]};
    if (st.lit) {
        const Vec3 n = Normalize(Vec3{at[3], at[4], at[5]});
        const Vec3 l = Normalize(ToVec3(c.env.sunDir));   // 光行进方向，不是朝向光源
        const Vec3 v = Normalize(c.camera.position - p);
        const float diff = std::max(Dot(n, l), 0.f);
        const Vec3 h = Normalize(l + v);
        const float spec = std::pow(std::max(Dot(n, h), 0.f), kSpecularPower);
        const float intensity = c.env.sunIntensity;
        const float base[3] = {r, g, b};
        float shaded[3];
        for (int k = 0; k < 3; ++k) {
            const float ambient = c.env.ambient[k];
            const float direct = diff * kLightColor[k] * intensity;
            shaded[k] = base[k] * (ambient + direct) + spec * kLightColor[k] * intensity * 0.5f;
        }
        r = shaded[0];
        g = shaded[1];
        b = shaded[2];
    }
    if (st.fog) {
        const float dist = Length(c.camera.position - p);
        const float density = std::max(c.fogDensity, 0.f);
        const float amount = Clampf(1.f - std::exp(-density * density * dist * dist), 0.f, 1.f);
        r += (c.fogColor[0] - r) * amount;
        g += (c.fogColor[1] - g) * amount;
        b += (c.fogColor[2] - b) * amount;
    }
    out[0] = r;
    out[1] = g;
    out[2] = b;
    out[3] = a;
}

void RasterTriangle(Canvas& c, const PVtx& p0, const PVtx& p1, const PVtx& p2, const DrawState& st) {
    const float det = (p1.y - p2.y) * (p0.x - p2.x) + (p2.x - p1.x) * (p0.y - p2.y);
    if (std::fabs(det) < 1e-6f) return;   // 退化
    // 屏幕 y 向下，所以正面（CCW、法线朝外）的 det 是负的：det > 0 就是背面。
    // 和 rlgl 一样开背面剔除（glEnable(GL_CULL_FACE) + glCullFace(GL_BACK)）。
    if (st.cull && det > 0.f) {
        if (st.stats != nullptr) ++st.stats->trianglesCulled;
        return;
    }
    const float invDet = 1.f / det;
    const float minXf = std::min(std::min(p0.x, p1.x), p2.x);
    const float maxXf = std::max(std::max(p0.x, p1.x), p2.x);
    const float minYf = std::min(std::min(p0.y, p1.y), p2.y);
    const float maxYf = std::max(std::max(p0.y, p1.y), p2.y);
    const int minX = std::max(0, static_cast<int>(std::floor(minXf)));
    const int maxX = std::min(c.width - 1, static_cast<int>(std::ceil(maxXf)));
    const int minY = std::max(0, static_cast<int>(std::floor(minYf)));
    const int maxY = std::min(c.height - 1, static_cast<int>(std::ceil(maxYf)));
    if (minX > maxX || minY > maxY) return;
    if (st.stats != nullptr) ++st.stats->trianglesDrawn;

    for (int y = minY; y <= maxY; ++y) {
        const float py = static_cast<float>(y) + 0.5f;
        for (int x = minX; x <= maxX; ++x) {
            const float px = static_cast<float>(x) + 0.5f;
            const float w0 = ((p1.y - p2.y) * (px - p2.x) + (p2.x - p1.x) * (py - p2.y)) * invDet;
            const float w1 = ((p2.y - p0.y) * (px - p2.x) + (p0.x - p2.x) * (py - p2.y)) * invDet;
            const float w2 = 1.f - w0 - w1;
            if (w0 < 0.f || w1 < 0.f || w2 < 0.f) continue;
            const float invW = w0 * p0.invW + w1 * p1.invW + w2 * p2.invW;
            const int index = y * c.width + x;
            if (invW <= c.depth[static_cast<size_t>(index)]) continue;   // 1/w 越大越近
            float attr[13];
            for (int k = 0; k < 13; ++k) {
                attr[k] = (w0 * p0.attr[k] + w1 * p1.attr[k] + w2 * p2.attr[k]) / invW;
            }
            float rgba[4];
            ShadeFragment(c, st, attr, rgba);
            if (st.tex && rgba[3] < 0.36f) continue;
            c.depth[static_cast<size_t>(index)] = invW;
            StorePixel(c, index, rgba[0], rgba[1], rgba[2], rgba[3]);
        }
    }
}

void DrawClippedTriangle(Canvas& c, const Vtx in[3], const DrawState& st) {
    Vtx poly[4];
    const int count = ClipNear(in, poly);
    if (count < 3) return;
    PVtx proj[4];
    for (int i = 0; i < count; ++i) proj[i] = Project(c, poly[i]);
    for (int i = 1; i + 1 < count; ++i) {
        RasterTriangle(c, proj[0], proj[i], proj[i + 1], st);
    }
}

void DrawMeshInternal(Canvas& c, const MeshData& mesh, const Mat4& model, const Color& tint,
                      const DrawState& st) {
    const size_t triangleCount = mesh.indices.size() / 3;
    for (size_t t = 0; t < triangleCount; ++t) {
        Vtx tri[3];
        for (int k = 0; k < 3; ++k) {
            const uint32_t index = mesh.indices[t * 3 + static_cast<size_t>(k)];
            if (index >= mesh.positions.size()) continue;
            tri[k] = MakeVertex(mesh, index, model, c.view, tint);
        }
        DrawClippedTriangle(c, tri, st);
    }
}

// 3D 线段：近平面裁剪 → 投影 → DDA，逐像素做深度测试（raylib 的 DrawLine3D 是
// RL_LINES，1px、参与深度测试、不受光照影响）。
void DrawLineInternal(Canvas& c, Vtx a, Vtx b, const Color& color) {
    const bool aIn = a.view.z <= -kNearPlane;
    const bool bIn = b.view.z <= -kNearPlane;
    if (!aIn && !bIn) return;
    if (aIn != bIn) {
        const float dz = b.view.z - a.view.z;
        const float t = std::fabs(dz) > 1e-9f ? (-kNearPlane - a.view.z) / dz : 0.f;
        const Vtx mid = LerpVtx(a, b, Clampf(t, 0.f, 1.f));
        if (!aIn) a = mid; else b = mid;
    }
    const PVtx pa = Project(c, a);
    const PVtx pb = Project(c, b);
    const float dx = pb.x - pa.x;
    const float dy = pb.y - pa.y;
    const int steps = static_cast<int>(std::max(std::fabs(dx), std::fabs(dy)));
    for (int i = 0; i <= steps; ++i) {
        const float t = steps > 0 ? static_cast<float>(i) / static_cast<float>(steps) : 0.f;
        const float x = pa.x + dx * t;
        const float y = pa.y + dy * t;
        const float invW = pa.invW + (pb.invW - pa.invW) * t;
        const int px = static_cast<int>(std::floor(x));
        const int py = static_cast<int>(std::floor(y));
        if (px < 0 || px >= c.width || py < 0 || py >= c.height) continue;
        const int index = py * c.width + px;
        if (invW <= c.depth[static_cast<size_t>(index)]) continue;
        c.depth[static_cast<size_t>(index)] = invW;
        StorePixel(c, index, color.r, color.g, color.b, color.a);
    }
}

void DrawGlyph(Canvas& c, const GlyphRect& r, float dstX, float dstY, float scale,
               const Color& color) {
    if (r.w <= 0 || r.h <= 0) return;
    const float dstW = static_cast<float>(r.w) * scale;
    const float dstH = static_cast<float>(r.h) * scale;
    const int x0 = static_cast<int>(std::floor(dstX));
    const int y0 = static_cast<int>(std::floor(dstY));
    const int x1 = static_cast<int>(std::ceil(dstX + dstW));
    const int y1 = static_cast<int>(std::ceil(dstY + dstH));
    for (int py = std::max(y0, 0); py < std::min(y1, c.height); ++py) {
        const int sy = static_cast<int>(std::floor((static_cast<float>(py) + 0.5f - dstY) /
                                                   dstH * static_cast<float>(r.h)));
        if (sy < 0 || sy >= r.h) continue;
        for (int px = std::max(x0, 0); px < std::min(x1, c.width); ++px) {
            const int sx = static_cast<int>(std::floor((static_cast<float>(px) + 0.5f - dstX) /
                                                       dstW * static_cast<float>(r.w)));
            if (sx < 0 || sx >= r.w) continue;
            if (!AtlasBit(r.x + sx, r.y + sy)) continue;
            StorePixel(c, py * c.width + px, color.r, color.g, color.b, color.a);
        }
    }
}

}  // namespace

struct HeadlessBackend::Impl {
    Canvas canvas;
    std::unordered_map<MeshHandle, MeshData> meshes;
    std::unordered_map<TextureHandle, OwnedTexture> textures;
    VideoConfig video;
    MeshHandle nextMesh = 1;
    TextureHandle nextTexture = 1;
    double time = 0.0;
    Diagnostics stats;
};

HeadlessBackend::~HeadlessBackend() { Shutdown(); }

bool HeadlessBackend::Init(int width, int height, const std::string& title) {
    if (impl_ != nullptr) return true;
    (void)title;   // 无窗口：没有标题栏可写
    impl_ = new Impl();
    if (!ResizeCanvas(impl_->canvas, width > 0 ? width : 1280, height > 0 ? height : 720)) {
        delete impl_;
        impl_ = nullptr;
        return false;
    }
    impl_->canvas.camera = CameraDesc{};
    UpdateCamera(impl_->canvas);
    std::printf("render[headless]: software raster %dx%d (no window, no GPU)\n",
                impl_->canvas.width, impl_->canvas.height);
    return true;
}

void HeadlessBackend::Shutdown() {
    delete impl_;
    impl_ = nullptr;
}

// 无输入、无事件循环：截图/门禁自己数帧，不存在"用户关窗"。
bool HeadlessBackend::ShouldClose() const { return false; }

void HeadlessBackend::BeginFrame() {
    if (impl_ == nullptr) return;
    impl_->time += static_cast<double>(frameDt);
    ++impl_->stats.frames;
    std::fill(impl_->canvas.depth.begin(), impl_->canvas.depth.end(), 0.f);   // 清深度
    DrawSky(impl_->canvas);                                                  // 清颜色 = 天空
}

// 软件后端没有需要切换的状态：3D 与 2D 共用一张缓冲，深度测试只由 3D 路径自己做。
void HeadlessBackend::BeginScene() {}
void HeadlessBackend::EndScene() {}
void HeadlessBackend::EndFrame() {}

void HeadlessBackend::SetCamera(const CameraDesc& camera) {
    if (impl_ == nullptr) return;
    impl_->canvas.camera = camera;
    UpdateCamera(impl_->canvas);
}

void HeadlessBackend::SetEnvironment(const Environment& environment) {
    if (impl_ == nullptr) return;
    impl_->canvas.env = environment;
    for (int k = 0; k < 3; ++k) impl_->canvas.fogColor[k] = environment.fogColor[k];
    impl_->canvas.fogDensity = std::max(environment.fogDensity, 0.f);
}

int HeadlessBackend::ScreenWidth() const { return impl_ != nullptr ? impl_->canvas.width : 0; }
int HeadlessBackend::ScreenHeight() const { return impl_ != nullptr ? impl_->canvas.height : 0; }

void HeadlessBackend::ApplyVideo(const VideoConfig& video) {
    if (impl_ == nullptr) return;
    impl_->video = video;
    // 无窗口：全屏/vsync 无从谈起，只认分辨率。shadows 由 ShadowsEnabled() 报出去。
    ResizeCanvas(impl_->canvas, video.width, video.height);
}

bool HeadlessBackend::ShadowsEnabled() const { return impl_ != nullptr && impl_->video.shadows; }

MeshHandle HeadlessBackend::CreateMesh(const MeshData& data) {
    if (impl_ == nullptr) return kInvalidMesh;
    if (data.positions.empty() || data.indices.size() < 3) {
        std::fprintf(stderr,
                     "render[headless]: CreateMesh skipped an empty mesh (%zu verts / %zu indices)\n",
                     data.positions.size(), data.indices.size());
        return kInvalidMesh;
    }
    const MeshHandle handle = impl_->nextMesh++;
    impl_->meshes[handle] = data;   // CPU 副本：后端自己拥有几何
    return handle;
}

void HeadlessBackend::DestroyMesh(MeshHandle handle) {
    if (impl_ != nullptr) impl_->meshes.erase(handle);
}

void HeadlessBackend::DrawMesh(MeshHandle handle, const Transform& transform, const Color& tint,
                               TextureHandle texture, bool unlit, bool twoSided) {
    if (impl_ == nullptr) return;
    const auto it = impl_->meshes.find(handle);
    if (it == impl_->meshes.end()) {
        ++impl_->stats.meshesSkipped;
        return;
    }
    float matrix[16];
    TransformToMatrix(transform, matrix);
    Mat4 model;
    for (int i = 0; i < 16; ++i) model.a[i] = matrix[i];

    DrawState st;
    st.stats = &impl_->stats;
    st.cull = !twoSided;   // 与 raylib 后端同义：双面几何不做背面剔除
    const auto texIt = texture != kInvalidTexture ? impl_->textures.find(texture)
                                                  : impl_->textures.end();
    if (texIt != impl_->textures.end()) {
        st.tex = &texIt->second;
        // 带贴图默认走 lit（raylib_impl.cpp 的 kLitFrag）；unlit 是"贴图 × 顶点色"，
        // 地面用——它的光和太阳已经烘进顶点色了。
        st.lit = !unlit;
    }
    DrawMeshInternal(impl_->canvas, it->second, model, tint, st);
    ++impl_->stats.meshesDrawn;
}

void HeadlessBackend::DrawMeshShadow(MeshHandle handle, const Transform& transform, float groundY,
                                     const Color& tint) {
    if (impl_ == nullptr) return;
    const auto it = impl_->meshes.find(handle);
    if (it == impl_->meshes.end()) {
        ++impl_->stats.meshesSkipped;
        return;
    }
    // 与 raylib_impl.cpp 同一套压扁：矩阵的第二行是 y 输出行，把它缩到 0.01、平移重算，
    // 网格就塌成 groundY 之上的一层俯视 footprint。
    float matrix[16];
    TransformToMatrix(transform, matrix);
    matrix[4] *= 0.01f;
    matrix[5] *= 0.01f;
    matrix[6] *= 0.01f;
    matrix[7] = matrix[7] * 0.01f + groundY * 0.99f + 0.02f;
    Mat4 model;
    for (int i = 0; i < 16; ++i) model.a[i] = matrix[i];

    DrawState st;
    st.stats = &impl_->stats;
    st.fog = false;   // 真机走的是 raylib 默认着色器：无光照、无雾
    DrawMeshInternal(impl_->canvas, it->second, model, tint, st);
    ++impl_->stats.shadowsDrawn;
}

TextureHandle HeadlessBackend::CreateTexture(const TextureData& data) {
    if (impl_ == nullptr || data.pixels == nullptr || data.width <= 0 || data.height <= 0) {
        return kInvalidTexture;
    }
    const size_t bytes = static_cast<size_t>(data.width) * static_cast<size_t>(data.height) * 4u;
    OwnedTexture& tex = impl_->textures[impl_->nextTexture];
    tex.width = data.width;
    tex.height = data.height;
    tex.pixels.assign(data.pixels, data.pixels + bytes);
    return impl_->nextTexture++;
}

void HeadlessBackend::DestroyTexture(TextureHandle handle) { impl_->textures.erase(handle); }

void HeadlessBackend::DrawBox(const Vec3& halfExtents, const Transform& transform,
                              const Color& color) {
    if (impl_ == nullptr || color.a <= 0.f) return;
    // 刻意与 raylib 后端一致（raylib_impl.cpp 的 DrawBox 用 DrawCubeV：轴对齐、不吃
    // rotation）。两条通路出的图必须能互相替换，所以这里的"偏差"是照抄，不是漏做。
    const Vec3 center = transform.position;
    const float hx = halfExtents.x, hy = halfExtents.y, hz = halfExtents.z;
    const Vec3 corner[8] = {
        {center.x - hx, center.y - hy, center.z - hz},   // 0
        {center.x + hx, center.y - hy, center.z - hz},   // 1
        {center.x + hx, center.y + hy, center.z - hz},   // 2
        {center.x - hx, center.y + hy, center.z - hz},   // 3
        {center.x - hx, center.y - hy, center.z + hz},   // 4
        {center.x + hx, center.y - hy, center.z + hz},   // 5
        {center.x + hx, center.y + hy, center.z + hz},   // 6
        {center.x - hx, center.y + hy, center.z + hz},   // 7
    };
    const int faces[6][4] = {
        {4, 5, 6, 7},   // +Z
        {1, 0, 3, 2},   // -Z
        {0, 4, 7, 3},   // -X
        {5, 1, 2, 6},   // +X
        {7, 6, 2, 3},   // +Y
        {0, 1, 5, 4},   // -Y
    };
    DrawState st;
    st.stats = &impl_->stats;
    st.fog = false;   // 真机是默认着色器的即时图形：不打光、不加雾
    for (int f = 0; f < 6; ++f) {
        Vtx quad[4];
        for (int k = 0; k < 4; ++k) {
            Vtx v;
            v.world = corner[faces[f][k]];
            v.view = MulPoint(impl_->canvas.view, v.world);
            v.normal = {0.f, 0.f, 1.f};
            v.rgba[0] = color.r;
            v.rgba[1] = color.g;
            v.rgba[2] = color.b;
            v.rgba[3] = color.a;
            quad[k] = v;
        }
        const Vtx tri0[3] = {quad[0], quad[1], quad[2]};
        const Vtx tri1[3] = {quad[0], quad[2], quad[3]};
        DrawClippedTriangle(impl_->canvas, tri0, st);
        DrawClippedTriangle(impl_->canvas, tri1, st);
    }
}

void HeadlessBackend::DrawLine3D(const Vec3& start, const Vec3& end, const Color& color) {
    if (impl_ == nullptr || color.a <= 0.f) return;
    Vtx a;
    a.world = start;
    a.view = MulPoint(impl_->canvas.view, start);
    Vtx b;
    b.world = end;
    b.view = MulPoint(impl_->canvas.view, end);
    DrawLineInternal(impl_->canvas, a, b, color);
    ++impl_->stats.linesDrawn;
}

void HeadlessBackend::DrawGrid(int slices, float spacing) {
    if (impl_ == nullptr) return;
    // raylib DrawGrid（rmodels.c）：半宽 slices/2，中线用 0.5 灰、其余 0.75 灰。
    const int halfSlices = slices / 2;
    const float span = static_cast<float>(halfSlices) * spacing;
    for (int i = -halfSlices; i <= halfSlices; ++i) {
        const float shade = i == 0 ? 0.5f : 0.75f;
        const Color line{shade, shade, shade, 1.f};
        const float at = static_cast<float>(i) * spacing;
        DrawLine3D({at, 0.f, -span}, {at, 0.f, span}, line);
        DrawLine3D({-span, 0.f, at}, {span, 0.f, at}, line);
    }
}

void HeadlessBackend::DrawRect2D(float x, float y, float w, float h, const Color& color) {
    if (impl_ == nullptr) return;
    Canvas& c = impl_->canvas;
    // raylib 的 DrawRectangle 吃 int，raylib_impl.cpp 也是 (int) 截断：保持一致。
    const int ix = static_cast<int>(x);
    const int iy = static_cast<int>(y);
    const int iw = static_cast<int>(w);
    const int ih = static_cast<int>(h);
    if (iw <= 0 || ih <= 0) return;
    const int x0 = std::max(ix, 0);
    const int y0 = std::max(iy, 0);
    const int x1 = std::min(ix + iw, c.width);
    const int y1 = std::min(iy + ih, c.height);
    for (int py = y0; py < y1; ++py) {
        for (int px = x0; px < x1; ++px) {
            StorePixel(c, py * c.width + px, color.r, color.g, color.b, color.a);
        }
    }
}

void HeadlessBackend::DrawText2D(const std::string& text, float x, float y, int size,
                                 const Color& color) {
    if (impl_ == nullptr) return;
    Canvas& c = impl_->canvas;
    // raylib DrawText：字号 < 10 抬到 10；字距 = 字号/10（整数除法）。
    const int fontSize = size < kFontBaseSize ? kFontBaseSize : size;
    const int spacing = fontSize / kFontBaseSize;
    const float scale = static_cast<float>(fontSize) / static_cast<float>(kFontBaseSize);
    float penX = x;
    float penY = y;
    for (const unsigned char ch : text) {
        if (ch == '\n') {
            penY += static_cast<float>(fontSize + kTextLineSpacing);
            penX = x;
            continue;
        }
        const GlyphRect& r = GlyphFor(ch);
        if (ch != ' ' && ch != '\t') DrawGlyph(c, r, penX, penY, scale, color);
        penX += static_cast<float>(r.w) * scale + static_cast<float>(spacing);
        ++impl_->stats.textGlyphs;
    }
}

Vec2f HeadlessBackend::MeasureText2D(const std::string& text, int size) const {
    if (impl_ == nullptr) return {0.f, 0.f};
    return MeasureTextLikeRaylib(text, size);
}

double HeadlessBackend::TimeSeconds() const { return impl_ != nullptr ? impl_->time : 0.0; }
float HeadlessBackend::FrameTime() const { return frameDt; }

void HeadlessBackend::CaptureScreenshot(const std::string& path) {
    if (impl_ == nullptr) return;
    const Canvas& c = impl_->canvas;
    if (WritePng(path, c.width, c.height, c.color)) {
        ++impl_->stats.screenshotsWritten;
    } else {
        ++impl_->stats.screenshotsFailed;
        std::fprintf(stderr, "render[headless]: screenshot failed to write: %s\n", path.c_str());
    }
}

const std::vector<uint8_t>& HeadlessBackend::Pixels() const {
    static const std::vector<uint8_t> kEmpty;
    return impl_ != nullptr ? impl_->canvas.color : kEmpty;
}

int HeadlessBackend::FrameCount() const { return impl_ != nullptr ? impl_->stats.frames : 0; }

const HeadlessBackend::Diagnostics& HeadlessBackend::Stats() const {
    static const Diagnostics kEmpty;
    return impl_ != nullptr ? impl_->stats : kEmpty;
}

}  // namespace apex
