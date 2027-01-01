module;
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

module rush.engine.track;

// 渲染网格构建器。每个构建器只做一件事，并且只从**同一个横断面**取几何：
//   strips   —— 带表切出的格（沥青/标线/路缘/缓冲同一个机制）
//   barriers —— 墙要素表（WallStrip），竖直挤出
//   markings —— 标线要素表（MarkingStrip），贴在剖面上（V4-P2）
//   terrain  —— 表面函数的外延（V4-P2：解析外延 -> 作者地形）
//   props    —— 程序化树 与 内嵌网格原型
// 墙不再是剖面里的一段，所以"墙被横向插值拖到路面上"不可能发生（v4 §4.3）。

namespace apex {

namespace {

const Vec3 kUp{0.f, 1.f, 0.f};


Color MaterialColor(const Material& m, float arcLength) {
    const float* src = m.color;
    if (m.altPeriod > 0.f) {
        const float phase = std::floor(arcLength / m.altPeriod);
        if (std::fmod(std::fabs(phase), 2.f) >= 1.f) src = m.altColor;
    }
    return Color{src[0], src[1], src[2], src[3]};
}

// ---------------- 表面贴图（沥青 / 草地，V4-P6）----------------
// v4 的 .rushmap 里**没有**"材质 → 贴图"的槽位（materials.csv 只有颜色），所以
// 这张表是当前唯一的贴图来源声明。等 materials.csv 长出一列 `texture=` 时，这张表
// 连同 LoadSurfaceTexture 的文件名一起删掉（UV 是按米铺的，尺寸也得一起进表）。
struct SurfaceMap {
    const char* materialId;
    const char* file;
    SurfaceFinish finish;
    float tileMeters;   // 一张贴图铺多少米（UV 按米算，跨格子才连续）
};
constexpr SurfaceMap kSurfaceMaps[] = {
    {"asphalt", "assets/import/textures/asphalt_pit_lane_diff_1k.jpg", SurfaceFinish::Pavement, 4.3f},
    {"kerb", "assets/import/textures/anti_slip_concrete_diff_1k.jpg", SurfaceFinish::Kerb, 2.5f},
    {"gravel", "assets/import/textures/gravel_floor_02_diff_1k.jpg", SurfaceFinish::Standard, 2.7f},
    {"grass", "assets/import/textures/leafy_grass_diff_1k.jpg", SurfaceFinish::Turf, 5.4f},
};
constexpr size_t kSurfaceMapCount = sizeof(kSurfaceMaps) / sizeof(kSurfaceMaps[0]);

// 一张可平铺的漫反射贴图 + 它的平均色。
//
// 材质色（materials.csv）已经烘在顶点里，贴图在着色器里又**乘一次**顶点色
// （render 的 lit 着色器：texture × vertexColor × tint）。直接挂上去 = albedo 乘两遍，
// 路面会暗两次（0.23 × 0.23）。规矩定成"材质色 = 这一层表面的平均反照率，贴图只提供
// 细节"：顶点色取 材质色 ÷ 贴图平均色，于是平均亮度回到材质色，细节由贴图带。
struct SurfaceTexture {
    TextureHandle handle = kInvalidTexture;
    float invMean[3] = {1.f, 1.f, 1.f};
    float tile = 6.f;
};

bool ReadFileBytes(const std::string& path, std::vector<uint8_t>& out) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    in.seekg(0, std::ios::end);
    const std::streamoff size = in.tellg();
    if (size <= 0) return false;
    in.seekg(0, std::ios::beg);
    out.resize(static_cast<size_t>(size));
    in.read(reinterpret_cast<char*>(out.data()), size);
    return static_cast<bool>(in);
}

SurfaceTexture LoadSurfaceTexture(IRenderResources& renderer, const SurfaceMap& spec) {
    SurfaceTexture out;
    out.tile = spec.tileMeters;
    const std::string path = DataPath(spec.file);
    std::vector<uint8_t> bytes;
    // 缺文件/坏数据都**说出来**（AP-10：不许静默失效），然后退回顶点色。
    if (!ReadFileBytes(path, bytes)) {
        std::fprintf(stderr, "track: 贴图读不到 %s（材质 %s 退回顶点色）\n", path.c_str(),
                     spec.materialId);
        return out;
    }
    const TextureData decoded = DecodeTexture(bytes);
    if (!decoded.pixels || decoded.width <= 0 || decoded.height <= 0) {
        std::fprintf(stderr, "track: 贴图解不开 %s（材质 %s 退回顶点色）\n", path.c_str(),
                     spec.materialId);
        return out;
    }
    const size_t count = static_cast<size_t>(decoded.width) * static_cast<size_t>(decoded.height);
    double sum[3] = {0.0, 0.0, 0.0};
    for (size_t i = 0; i < count; ++i) {
        for (int c = 0; c < 3; ++c) sum[c] += decoded.pixels[i * 4 + static_cast<size_t>(c)];
    }
    for (int c = 0; c < 3; ++c) {
        const double mean = count > 0 ? sum[c] / (255.0 * static_cast<double>(count)) : 1.0;
        out.invMean[c] = static_cast<float>(1.0 / std::max(mean, 1e-3));
    }
    auto companion = [&](const char* suffix) -> TextureData {
        const auto file = path.substr(0, path.rfind("_diff_")) + suffix;
        if (ReadFileBytes(file, bytes)) {
            auto image = DecodeTexture(bytes);
            if (image.pixels && image.width == decoded.width && image.height == decoded.height)
                return image;
            if (image.pixels) FreeTexturePixels(image.pixels);
        }
        std::fprintf(stderr, "track: missing or invalid %s; using neutral map\n", file.c_str());
        return {};
    };
    auto material = decoded;
    material.finish = spec.finish;
    material.normalGL = companion("_nor_gl_1k.jpg").pixels;
    material.arm = companion("_arm_1k.jpg").pixels;
    // Painted kerbs retain the authored stripe colours. Only the relief
    // and roughness come from the underlying unpainted concrete.
    std::vector<uint8_t> paint;
    if (std::strcmp(spec.materialId, "kerb") == 0) {
        paint.assign(count * 4, 255);
        for (size_t i = 0; i < count; ++i) {
            const auto value = static_cast<uint8_t>(189 + decoded.pixels[4*i+1]/4);
            for (size_t c=0; c<3; ++c) paint[4*i+c] = value;
        }
        material.pixels = paint.data();
        for (auto& channel : out.invMean) channel = 1.f;
    } else if (std::strcmp(spec.materialId, "gravel") != 0) {
        // Leave tint headroom even for dark scans. A clamped tint on only
        // the blue channel otherwise turns neutral asphalt brown.
        paint.resize(count * 4);
        for (size_t i = 0; i < count * 4; ++i) {
            const size_t channel = i % 4;
            paint[i] = channel == 3 ? decoded.pixels[i] : static_cast<uint8_t>(
                std::min(255.f, decoded.pixels[i] * out.invMean[channel] * 0.55f + 0.5f));
        }
        material.pixels = paint.data();
        for (auto& channel : out.invMean) channel = 1.f / 0.55f;
    }
    out.handle = renderer.CreateTexture(material);
    if (material.normalGL) FreeTexturePixels(material.normalGL);
    if (material.arm) FreeTexturePixels(material.arm);
    FreeTexturePixels(decoded.pixels);
    if (out.handle == kInvalidTexture) {
        std::fprintf(stderr, "track: 贴图上传失败 %s（材质 %s 退回顶点色）\n", path.c_str(),
                     spec.materialId);
    }
    return out;
}

// 顶点色 = 材质色 ÷ 贴图平均色（见 SurfaceTexture 的注释）。
Color TextureTint(Color m, const SurfaceTexture& s) {
    return Color{Clampf(m.r * s.invMean[0], 0.f, 1.f),
                 Clampf(m.g * s.invMean[1], 0.f, 1.f),
                 Clampf(m.b * s.invMean[2], 0.f, 1.f), m.a};
}

// 构建期的方向光烘焙（V4-P4）：albedo × (ambient + N·L × sun)。
//
// 只给**朝向丰富**的几何用（props/建筑/看台/伞盖）：它们走"顶点色 + 雾"的着色器，
// 不烘的话同一个材质的所有朝向是同一个颜色，白色膜结构就成了一片没有形体的白块
// （2026-12 实机截图：副看台的荷叶伞盖看着像挂在杆子上的白树）。
//
// **地面不烘**（条带/地形走 unlit 贴图通路，见 TextureTint）。理由是量纲：光增益在本图
// 是 ×1.39，顶点色是 8 位存不下 >1 的值——烘进去等于被裁掉，白烘一场；而本作对水平
// 贴地表面（路缘漆、标线、缓冲区）的既有约定就是"反照率即显示色"，不叠增益。地面跟着
// 这个约定，路面才和它自己的路缘、标线在同一个亮度体系里。
struct LightBake {
    Vec3 sun{0.f, 1.f, 0.f};
    float sunPower = 1.f;
    float ambient[3] = {0.f, 0.f, 0.f};

    Color Apply(const Vec3& normal, const Color& albedo) const {
        const Vec3 n = LengthSq(normal) > 1e-12f ? Normalize(normal) : Vec3{0.f, 1.f, 0.f};
        const float lambert = std::max(Dot(n, sun), 0.f) * sunPower;
        return Color{Clampf(albedo.r * (ambient[0] + lambert), 0.f, 1.f),
                     Clampf(albedo.g * (ambient[1] + lambert), 0.f, 1.f),
                     Clampf(albedo.b * (ambient[2] + lambert), 0.f, 1.f), albedo.a};
    }
};

// 四边形：a,b 沿横向，a,c 沿前进方向。
//
// 绕序必须让几何法线 = 传入的 normal（也就是说：路面这类水平面从**上方**看是正面）。
// a,b 沿 +right、a,c 沿 +forward 时 Cross(b-a, c-a) = Cross(right, forward) = -up，
// 所以三角形要按 (a, c, b) 发——反着发在 rlgl 的默认背面剔除下等于路面整片消失：
// 导出 OBJ 有面、物理能开、headless 门禁全绿，只有真机上什么都看不见。
// 同上，但四个角各带自己的法线。曲面必须走这条：法线是连续的（解析值），
// 同一格四角本来就不一样，一格一个法线铺满四角等于把曲面画成折面（AP-08）。
void PushQuadNColors(MeshChunker& chunker, const Vec3& a, const Vec3& b, const Vec3& c,
                     const Vec3& d, const Vec3* n, const Color* colors, float u0, float u1,
                     float v0, float v1) {
    chunker.Reserve(4);
    const uint32_t ia = chunker.Push(a, n[0], u0, v0, colors[0]);
    const uint32_t ib = chunker.Push(b, n[1], u1, v0, colors[1]);
    const uint32_t ic = chunker.Push(c, n[2], u0, v1, colors[2]);
    const uint32_t id = chunker.Push(d, n[3], u1, v1, colors[3]);
    chunker.PushTriangle(ia, ic, ib);
    chunker.PushTriangle(ib, ic, id);
}

void PushQuadN(MeshChunker& chunker, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
               const Vec3* n, const Color& color, float u0, float u1, float v0, float v1) {
    const Color colors[4] = {color, color, color, color};
    PushQuadNColors(chunker, a, b, c, d, n, colors, u0, u1, v0, v1);
}

void PushQuad(MeshChunker& chunker, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
              const Vec3& normal, const Color& color, float u0, float u1, float v0, float v1) {
    const Vec3 n[4] = {normal, normal, normal, normal};
    PushQuadN(chunker, a, b, c, d, n, color, u0, u1, v0, v1);
}

// 同上，但四个角各带自己的颜色。环境/远景色这类**连续渐变色**必须走这条：
// 一格一个色的铺法会把渐变切成网格补丁（地形 10 m 一块平色，真机上看就是折面）。
void PushQuadColors(MeshChunker& chunker, const Vec3& a, const Vec3& b, const Vec3& c,
                    const Vec3& d, const Vec3& normal, const Color& ca, const Color& cb,
                    const Color& cc, const Color& cd, float u0, float u1, float v0, float v1) {
    const Vec3 n[4] = {normal, normal, normal, normal};
    const Color colors[4] = {ca, cb, cc, cd};
    PushQuadNColors(chunker, a, b, c, d, n, colors, u0, u1, v0, v1);
}

#include "barrier_finish.inc"

// A four-metre precast panel with tie holes, joints and road grime.
// Same vertex budget and batching as a plain vertical wall.
TextureHandle PanelTexture(IRenderResources& renderer) {
    constexpr int w = 256, h = 64;
    std::vector<uint8_t> pixels(w * h * 4, 255);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const int dx = std::min(x, w - 1 - x) - 18;
            const int dy = std::min(y, h - 1 - y) - 14;
            const int grain = (x * 97 + y * 43 + x * y * 7) % 13;
            int value = 223 + grain - std::max(0, 16 - y) * 5;
            if (dx * dx + dy * dy < 5 || x < 2 || y == 0) value = 105;
            if (y >= 61 || x == 2) value = 250;
            for (int c = 0; c < 3; ++c) pixels[(y * w + x) * 4 + c] = static_cast<uint8_t>(value);
        }
    }
    TextureData data{};
    data.width = w;
    data.height = h;
    data.pixels = pixels.data();
    // Formwork recesses are deeper than the aggregate. Repeat across joints.
    std::vector<uint8_t> normal(w*h*4,255), arm(w*h*4,255);
    auto relief = [&](int x, int y) {
        int luma = pixels[4*((y+h)%h*w+(x+w)%w)];
        return luma==105 ? -.62f : luma==250 ? .12f : .007f*(luma-223);
    };
    for (int y=0; y<h; ++y) for (int x=0; x<w; ++x) {
        const int i = 4*(y*w+x);
        Vec3 n = Normalize({relief(x-1,y)-relief(x+1,y),relief(x,y-1)-relief(x,y+1),2.f});
        normal[i] = static_cast<uint8_t>(128+127*n.x);
        normal[i+1] = static_cast<uint8_t>(128+127*n.y);
        normal[i+2] = static_cast<uint8_t>(128+127*n.z);
        arm[i] = pixels[i]==105 ? 174 : 255;
        arm[i+1] = static_cast<uint8_t>(187+pixels[i]%22);
        arm[i+2] = 0;
    }
    data.normalGL = normal.data();
    data.arm = arm.data();
    return renderer.CreateTexture(data);
}

// 竖直面（护栏侧壁），双面绘制。
void PushWallFace(MeshChunker& chunker, const Vec3& p0, const Vec3& p1, float height,
                  const Color& color, float u0, float u1) {
    const Vec3 up = kUp * height;
    Vec3 outward = Normalize(Cross(p1 - p0, kUp));
    if (LengthSq(outward) < 1e-8f) return;
    chunker.Reserve(8);   // 双面 = 两个四边形
    for (int side = 0; side < 2; ++side) {
        const Vec3 n = side == 0 ? outward : -outward;
        const uint32_t a = chunker.Push(p0, n, u0, 0.f, color);
        const uint32_t b = chunker.Push(p1, n, u1, 0.f, color);
        const uint32_t c = chunker.Push(p0 + up, n, u0, 0.99f, color);
        const uint32_t d = chunker.Push(p1 + up, n, u1, 0.99f, color);
        if (side == 0) {
            chunker.PushTriangle(a, b, c);
            chunker.PushTriangle(b, d, c);
        } else {
            chunker.PushTriangle(a, c, b);
            chunker.PushTriangle(b, c, d);
        }
    }
}

Vec3 OnSample(const TrackSample& s, float lateral, float dh) {
    return s.position + s.right * lateral + kUp * dh;
}

// 沿弧长把一格按材质的交替周期切开。颜色是烘在顶点上的，不切的话一格一色、
// 条纹周期就跟着采样间距跑：直道上 4 m 一格几乎看不出变化，急弯里 1.5 m 一格
// 变飞快 —— 真机上看就是"路肩条纹越靠弯里越密"。切开后周期只由 altPeriod 决定。
//
// u0/u1 是**横向米数**（剖面自己的 lateral），v 是弧长米数；surface 非空时两者都
// 除上贴图尺寸（一张贴图 = surface.tile 米），顶点色退成 TextureTint。
//
// 挂贴图的条带（沥青/草地）走 unlit 通路，顶点色就是"反照率 ÷ 贴图均值"，**不烘光**
// （理由见 LightBake 的说明）。不挂贴图的（护栏/标线）走顶点色着色器，颜色是
// 数据里的原值——竖直面不能吃方向光。
// Cut paint on the original two collision triangles, retaining the B-C
// diagonal. Re-triangulating the shortened quad changes banked surfaces.
void PushPaintSlice(MeshChunker& mesh, const Vec3* points, const Vec3* normals,
                    float u0, float u1, float v0, float v1, const Color& color,
                    float t0, float t1, bool transverse) {
    if (t0 >= t1) return;
    if (t0 == 0.f && t1 == 1.f) {
        PushQuadN(mesh, points[0], points[1], points[2], points[3], normals, color, u0,u1,v0,v1);
        return;
    }
    mesh.Reserve(6);
    auto vertex = [&](int i, int j, float t) {
        const auto lerp = [&](float a, float b) { return Lerp(a,b,t); };
        const Vec3 pos = points[i] + (points[j]-points[i])*t;
        const Vec3 n = Normalize(normals[i]+(normals[j]-normals[i])*t);
        return mesh.Push(pos,n,lerp(i%2 ? u1:u0,j%2 ? u1:u0),
                         lerp(i>=2 ? v1:v0,j>=2 ? v1:v0),color);
    };
    auto triangle = [&](uint32_t a, uint32_t b, uint32_t c) {
        if (transverse) mesh.PushTriangle(a,c,b);
        else mesh.PushTriangle(a,b,c);
    };
    const int b = transverse ? 2 : 1, c = 3-b;
    const auto left0 = vertex(0,c,t0), left1 = vertex(0,c,t1);
    const auto right0 = vertex(b,3,t0), right1 = vertex(b,3,t1);
    const auto mid0 = t0 == 0.f ? right0 : vertex(b,c,t0);
    const auto mid1 = t1 == 1.f ? left1 : vertex(b,c,t1);
    if (t1 < 1.f) triangle(left0,left1,mid1);
    triangle(left0,mid1,mid0);
    triangle(mid0,mid1,right1);
    if (t0 > 0.f) triangle(mid0,right1,right0);
}

void PushStripQuad(MeshChunker& chunker, const Vec3& a, const Vec3& b, const Vec3& c,
                   const Vec3& d, const Vec3* n, const Material& mat, float d0, float d1,
                   float u0, float u1, const SurfaceTexture* surface) {
    const float period = mat.altPeriod;
    const float span = d1 - d0;
    const float invTile = surface != nullptr ? 1.f / std::max(surface->tile, 1e-3f) : 1.f;
    const Vec3 points[] = {a,b,c,d};
    auto emit = [&](float t0, float t1, float arcMid) {
        const Color color = surface ? TextureTint(MaterialColor(mat,arcMid),*surface)
                                    : MaterialColor(mat,arcMid);
        PushPaintSlice(chunker,points,n,u0*invTile,u1*invTile,d0*invTile,d1*invTile,color,t0,t1,false);
    };
    if (!(period > 1e-3f) || std::fabs(span) < 1e-4f) {
        emit(0.f, 1.f, 0.5f * (d0 + d1));
        return;
    }
    // 切点 = 每个周期边界（最多 64 刀，防止坏材质把顶点数炸掉）。
    float prev = d0;
    float cut = (std::floor(std::min(d0, d1) / period) + 1.f) * period;
    for (int guard = 0; guard < 64; ++guard) {
        const bool done = (span > 0.f) ? (cut >= d1 - 1e-4f) : (cut <= d1 + 1e-4f);
        if (done) break;
        const float next = cut;
        emit((prev - d0) / span, (next - d0) / span, 0.5f * (prev + next));
        prev = next;
        cut += (span > 0.f) ? period : -period;
    }
    emit((prev - d0) / span, 1.f, 0.5f * (prev + d1));
}

}  // namespace

void Track::BuildGeometry(const MapData& map, IRenderResources& renderer) {
    if (corridors_.empty()) return;

    constexpr size_t kMaxVerts = 60000;
    // unlit = 挂贴图但**不打光**（地面/条带）：顶点色是"反照率 ÷ 贴图均值"，显示亮度
    // 就等于 materials.csv 里的反照率，和路缘漆、标线这些贴地表面同一个量纲。
    auto upload = [&](MeshChunker& chunker, TextureHandle texture, bool unlit,
                      bool twoSided = false) {
        for (MeshData& mesh : chunker.Flush()) {
            if (mesh.positions.empty()) continue;
            Draw draw;
            draw.mesh = renderer.CreateMesh(mesh);
            draw.texture = texture;
            draw.unlit = unlit;
            draw.twoSided = twoSided;
            if (draw.mesh != kInvalidMesh) draws_.push_back(draw);
        }
    };

    // 方向光，只给 props 烘（地面不烘，见 LightBake 的说明）。
    // 光源只有一份真源：地图的 environment.csv。
    const Environment sky = map.hasEnvironment ? map.environment : DefaultEnvironment();
    LightBake light;
    light.sun = Normalize(Vec3{sky.sunDir[0], sky.sunDir[1], sky.sunDir[2]});
    light.sunPower = std::max(sky.sunIntensity, 0.f);
    for (int c = 0; c < 3; ++c) light.ambient[c] = sky.ambient[c];

    // 地形高度：走廊剖面底下的薄壳 + 向外过渡到作者地形。算法在 Track 里
    // （TerrainHeightAt），门禁读同一份，否则"地形压在路面上"只能在真机上看见。
    const bool hasGrid = map.gridX.size() >= 2 && map.gridZ.size() >= 2;
    auto blendedHeight = [&](float x, float z) { return TerrainHeightAt(x, z); };

    // 表面贴图：一张表决定哪层材质挂哪张贴图（见 kSurfaceMaps）。挂上就进 textures_，
    // Dispose 里和其它贴图一起释放；取不到的条目退回顶点色并在 stderr 说明。
    std::vector<SurfaceTexture> surfaces(kSurfaceMapCount);
    for (size_t i = 0; i < kSurfaceMapCount; ++i) {
        surfaces[i] = LoadSurfaceTexture(renderer, kSurfaceMaps[i]);
        if (surfaces[i].handle != kInvalidTexture) textures_.push_back(surfaces[i].handle);
    }
    const auto surfaceById = [&](const char* id) -> const SurfaceTexture* {
        if (std::strcmp(id, "asphalt_runoff") == 0) id = "asphalt";
        for (size_t i = 0; i < kSurfaceMapCount; ++i) {
            if (surfaces[i].handle != kInvalidTexture &&
                std::strcmp(kSurfaceMaps[i].materialId, id) == 0) {
                return &surfaces[i];
            }
        }
        return nullptr;
    };

    // ---------------- 条带 + 墙 ----------------
    // 条带直接消费 Tessellate 的格子（V4-P1）：细分只算一次，碰撞那边读的是
    // 同一份 TrackCell，所以不存在"网格切 20 刀、碰撞切 21 刀"这种漂移。
    // 顶点色仍是逐格烘的，格沿弧长按材质的交替周期再切（PushStripQuad）。
    MeshChunker strips(kMaxVerts);                 // 顶点色路径（护栏/路缘/标线/缓冲）
    MeshChunker stripsTextured[kSurfaceMapCount];  // 每种贴图一桶
    MeshChunker barriers(kMaxVerts), fence(kMaxVerts), tyres(kMaxVerts);
    bool hasFence = false, hasTyres = false;
    // 横向 UV 用**米**。原先是 cell.u0/u1（整条剖面外沿归一化的 0..1）：一条 3 m 的
    // 沥青带在里面只占 0.02，整张 1K 贴图被拉成一条竖线——这就是"路面没有材质"的
    // 一半原因。改成剖面自己的 lateral（米），切片按 slice 插值：跨切片、跨段都连续，
    // 贴图不会在格子接缝处跳。BandsAt 按段缓存：同一段的 10 条带共用一份剖面。
    int profileCorridor = -1;
    size_t profileSegment = static_cast<size_t>(-1);
    CrossProfile profile;
    const auto lateralAt = [&](int ci, const TrackCell& cell, float frac) {
        if (profileCorridor != ci || profileSegment != cell.segment) {
            profile = BandsAt(ci, cell.d0);
            profileCorridor = ci;
            profileSegment = cell.segment;
        }
        if (!profile.valid) return 0.f;
        const float lo = profile.lateral[cell.band];
        return lo + (profile.lateral[cell.band + 1] - lo) * frac;
    };
    for (const TrackCell& cell : cells_) {
        if (cell.material < 0 || static_cast<size_t>(cell.material) >= materials_.size()) {
            continue;
        }
        const Material& mat = materials_[static_cast<size_t>(cell.material)];
        // 法线走 CellCornerNormal（渲染器与门禁共读同一个函数），四角各取一次。
        const Vec3 n[4] = {CellCornerNormal(cell, 0), CellCornerNormal(cell, 1),
                           CellCornerNormal(cell, 2), CellCornerNormal(cell, 3)};
        const SurfaceTexture* surface = surfaceById(mat.id.c_str());
        int surfaceIndex = -1;
        for (size_t i = 0; i < kSurfaceMapCount; ++i) {
            if (surface != nullptr && surface == &surfaces[i]) surfaceIndex = static_cast<int>(i);
        }
        const float sliceCount = static_cast<float>(std::max(cell.sliceCount, 1));
        const float u0 = lateralAt(cell.corridor, cell, static_cast<float>(cell.slice) / sliceCount);
        const float u1 =
            lateralAt(cell.corridor, cell, static_cast<float>(cell.slice + 1) / sliceCount);
        MeshChunker& target = surfaceIndex >= 0 ? stripsTextured[surfaceIndex] : strips;
        if (mat.id == "asphalt_runoff" && surface &&
            (cell.band == 1 || cell.band == kBandQuadCount-2)) {
            const bool left = cell.band == 1;
            const int edge = left ? 2 : kBandBoundaryCount-3;
            const float kerb = std::fabs(profile.lateral[edge]-profile.lateral[left ? edge+1 : edge-1]);
            const float apron = std::fabs(profile.lateral[edge]-profile.lateral[left ? edge-1 : edge+1]);
            if (kerb > .03f && u1-u0 > 1e-5f) {
                const float stripe = std::min({kerb*.8f, apron, .9f});
                const float cut = profile.lateral[edge] + (left ? -stripe : stripe);
                const float mid = Clampf((cut-u0)/(u1-u0),0.f,1.f);
                const float scale = 1.f / surface->tile;
                auto section = [&](float t0, float t1, bool paint) {
                    const Color c = paint ? Color{.08f,.39f,.30f,1} : MaterialColor(mat,cell.d0);
                    PushPaintSlice(target,&cell.corner[0],n,u0*scale,u1*scale,cell.d0*scale,cell.d1*scale,
                                   TextureTint(c,*surface),t0,t1,true);
                };
                section(0.f,mid,!left);
                section(mid,1.f,left);
                continue;
            }
        }
        PushStripQuad(target, cell.corner[0], cell.corner[1], cell.corner[2], cell.corner[3], n,
                      mat, cell.d0, cell.d1, u0, u1, surface);
    }

    // 墙/护栏：要素表 → 逐**段**条带（段 k = 样品 k → k+1，闭环最后一段回到 0）。
    // 相邻两行墙共用一个边界段：按样品归属会在每行末尾丢一段，弯道上一整条
    // 护栏就成了"一段一段断开"（真机症状）。
    for (const WallStrip& strip : wallStrips_) {
        const int ci = strip.corridor;
        const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
        const size_t n = c.samples.size();
        if (strip.material < 0 || static_cast<size_t>(strip.material) >= materials_.size()) {
            continue;
        }
        const Material& mat = materials_[static_cast<size_t>(strip.material)];
        const int edgeIndex = !strip.left ? 0 : kBandBoundaryCount - 1;
        const float sign = !strip.left ? -1.f : 1.f;
        const bool packs = mat.id == "tyre_fence";
        const bool screened = packs || mat.id == "catch_fence";
        Vec3 lastPost{};
        float lastU = 0.f;
        bool started = false;
        const size_t stripEnd = (strip.lastSegment + 1) % n;
        auto connected = [&](size_t joint, bool start) {
            for (const WallStrip& adjacent : wallStrips_) {
                if (adjacent.corridor != ci || adjacent.left != strip.left ||
                    adjacent.height != strip.height || adjacent.thickness != strip.thickness) {
                    continue;
                }
                const size_t otherJoint =
                    start ? (adjacent.lastSegment + 1) % n : adjacent.firstSegment;
                if (joint != otherJoint) continue;
                const float distance = c.samples[joint].distance;
                if (adjacent.OffsetAt(c, distance) == strip.OffsetAt(c, distance)) return true;
            }
            return false;
        };
        const bool closeStart = !connected(strip.firstSegment, true);
        const bool closeEnd = !connected(stripEnd, false);
        auto cap = [&](const Vec3& a, const Vec3& b, const Vec3& up, const Color& color) {
            const Vec3 normal = Normalize(Cross(up, b - a));
            const float halfU = strip.thickness / 8.f;  // Same 4 m concrete repeat as the sides.
            PushQuad(barriers, a, b, a + up, b + up, normal, color,
                     0.5f - halfU, 0.5f + halfU, 0.f, 0.99f);
        };
        for (size_t k = strip.firstSegment; k <= strip.lastSegment && k < n; ++k) {
            size_t j = k + 1;
            if (j >= n) {
                if (!c.closed) break;
                j = 0;
            }
            const CrossProfile a = BandsAt(ci, c.samples[k].distance);
            const CrossProfile b = BandsAt(ci, c.samples[j].distance);
            if (!a.valid || !b.valid) continue;
            const float innerA = a.lateral[edgeIndex] + sign * strip.OffsetAt(c, c.samples[k].distance);
            const float innerB = b.lateral[edgeIndex] + sign * strip.OffsetAt(c, c.samples[j].distance);
            const float outerA = innerA + sign * strip.thickness;
            const float outerB = innerB + sign * strip.thickness;
            const Color color = MaterialColor(mat, c.samples[k].distance);
            const Vec3 inA = OnSample(c.samples[k], innerA, a.dh[edgeIndex]);
            const Vec3 inB = OnSample(c.samples[j], innerB, b.dh[edgeIndex]);
            const Vec3 outA = OnSample(c.samples[k], outerA, a.dh[edgeIndex]);
            const Vec3 outB = OnSample(c.samples[j], outerB, b.dh[edgeIndex]);
            const Vec3 top = kUp * strip.height;
            const float u0 = c.samples[k].distance * 0.25f;
            const float u1 = j ? c.samples[j].distance * 0.25f : u0 + Length(inB - inA) * 0.25f;
            if (screened) {
                const Vec3 postA = (inA + outA) * .5f + top;
                const Vec3 postB = (inB + outB) * .5f + top;
                if (!started) { lastPost = postA; lastU = u0; started = true; }
                // Span several road cells on straights. Shorten the chord in corners.
                const float step = c.samples[k].curvature > .015f ? 1.5f : 3.5f;
                if (LengthSq(postB-lastPost) >= step*step || k == strip.lastSegment || !j) {
                    const Vec3 rise = kUp * 3.f;
                    const Vec3 normal = Normalize(Cross(postB-lastPost, kUp));
                    PushQuad(fence, lastPost, postB, lastPost+rise, postB+rise, normal,
                             Color{1,1,1,1}, lastU, u1, 0.f, 1.f);
                    lastPost = postB;
                    lastU = u1;
                    hasFence = true;
                }
            }
            if (packs) {
                PushWallFace(tyres, inA, inB, strip.height, Color{1,1,1,1}, 2.f*u0, 2.f*u1);
                hasTyres = true;
            } else {
                PushWallFace(barriers, inA, inB, strip.height, color, u0, u1);
            }
            PushWallFace(barriers, outA, outB, strip.height, color, u0, u1);
            if (closeStart && k == strip.firstSegment) {
                cap(strip.left ? inA : outA, strip.left ? outA : inA, top, color);
            }
            if (closeEnd && k == strip.lastSegment) {
                cap(strip.left ? outB : inB, strip.left ? inB : outB, top, color);
            }
            // 顶面：PushQuad 的约定是"a→b 沿 +right、a→c 沿 +forward"才朝上。墙的
            // 内外方向在一侧恰好是 +right、在另一侧是 -right，所以顶面必须**按横向
            // 从右到左**发（而不是"从内到外"）：否则有一侧的顶面法线朝下，被背面
            // 剔除吃掉——真机症状就是"只有一道护栏看得到顶面"（实测朝下的顶面
            // 1304 个全在 lateral<0 那一侧，另一侧 0 个）。
            const Vec3 ta = !strip.left ? outA + top : inA + top;
            const Vec3 tb = !strip.left ? inA + top : outA + top;
            const Vec3 tc = !strip.left ? outB + top : inB + top;
            const Vec3 td = !strip.left ? inB + top : outB + top;
            PushQuad(barriers, ta, tb, tc, td, kUp, color, 0.5f, 0.5f, 0.975f, 0.975f);
        }
    }
    upload(strips, kInvalidTexture, false);
    for (size_t i = 0; i < kSurfaceMapCount; ++i) {
        upload(stripsTextured[i], surfaces[i].handle, true);
    }
    const auto panel = wallStrips_.empty() ? kInvalidTexture : PanelTexture(renderer);
    if (panel != kInvalidTexture) textures_.push_back(panel);
    else if (!wallStrips_.empty()) std::fprintf(stderr, "track: wall texture unavailable, using vertex colors\n");
    upload(barriers, panel, false);
    if (hasFence) {
        const auto wire = FenceTexture(renderer);
        if (wire != kInvalidTexture) {
            textures_.push_back(wire);
            upload(fence, wire, false, true);
        } else std::fprintf(stderr, "track: fence texture failed, omitting wire mesh\n");
    }
    if (hasTyres) {
        const auto rubber = TyreTexture(renderer);
        if (rubber != kInvalidTexture) textures_.push_back(rubber);
        else std::fprintf(stderr, "track: tyre barrier texture failed, using concrete\n");
        upload(tyres, rubber == kInvalidTexture ? panel : rubber, false);
    }

    // ---------------- 标线（要素表，V4-P2） ----------------
    // 高度读同一个 BandsAt：倾角/路拱下标线贴在它所在的那块表面上。v3 是沿
    // sample.right 一横 + kUp*0.02，8° 倾角里线两端高差 2 m 以上，整条线悬空。
    {
        MeshChunker markings(kMaxVerts);
        for (const MarkingStrip& strip : markingStrips_) {
            const int ci = strip.corridor;
            const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
            const size_t n = c.samples.size();
            // 要素有精确的起止：条带只给出"涉及哪几段"，两端的段要按弧长裁一刀。
            // 不裁的话 1.2 m 的起跑格会整整占掉一段（4 m），线宽跟着采样密度跑。
            const float dStart = strip.u0 * c.length;
            const float dEnd = strip.u1 * c.length;
            for (size_t k = strip.firstSegment; k <= strip.lastSegment && k < n; ++k) {
                size_t j = k + 1;
                if (j >= n) {
                    if (!c.closed) break;
                    j = 0;
                }
                const float dk = c.samples[k].distance;
                const float dj = (j == 0) ? c.length : c.samples[j].distance;
                const float span = dj - dk;
                if (!(span > 1e-4f)) continue;
                const float s0 = std::max(dk, dStart);
                const float s1 = std::min(dj, dEnd);
                if (!(s1 > s0)) continue;
                const float t0 = (s0 - dk) / span;
                const float t1 = (s1 - dk) / span;
                const CrossProfile a = BandsAt(ci, s0);
                const CrossProfile b = BandsAt(ci, s1);
                if (!a.valid || !b.valid) continue;
                // 段内按 t 插出中线点与右向（与 PositionAt 同一套线性插值），
                // 两端才是要素真正的起止，而不是样品位置。
                auto at = [&](float t, float lateral, float dh) {
                    const Vec3 p = c.samples[k].position +
                                   (c.samples[j].position - c.samples[k].position) * t;
                    const Vec3 r = c.samples[k].right +
                                   (c.samples[j].right - c.samples[k].right) * t;
                    return p + r * lateral + kUp * dh;
                };
                int cells = 1;
                if (strip.kind == MarkingKind::Checker) {
                    cells = std::max(1, static_cast<int>(std::lround(
                                            (strip.lateral1 - strip.lateral0) / 0.55f)));
                }
                const float cellW = (strip.lateral1 - strip.lateral0) / static_cast<float>(cells);
                for (int q = 0; q < cells; ++q) {
                    const float l0 = strip.lateral0 + cellW * static_cast<float>(q);
                    const float l1 = l0 + cellW;
                    const int matIndex = (q % 2 == 0) ? strip.material : strip.material2;
                    if (matIndex < 0 || static_cast<size_t>(matIndex) >= materials_.size()) {
                        continue;
                    }
                    const Color color =
                        MaterialColor(materials_[static_cast<size_t>(matIndex)], 0.f);
                    const Vec3 lift = kUp * 0.02f;
                    PushQuad(markings, at(t0, l0, SampleCrossProfile(a, l0).dh) + lift,
                             at(t0, l1, SampleCrossProfile(a, l1).dh) + lift,
                             at(t1, l0, SampleCrossProfile(b, l0).dh) + lift,
                             at(t1, l1, SampleCrossProfile(b, l1).dh) + lift, kUp, color, 0.f,
                             1.f, s0, s1);
                }
            }
        }
        upload(markings, kInvalidTexture, false);
    }

    // ---------------- 地形（表面函数的外延，V4-P2） ----------------
    // 高度来自 TerrainHeightAt（= SurfacePointAt 的网格版），门禁读同一份。
    // 颜色也来自同一个函数：平台外延那一段用该侧最外带的材质（砂石/草地），
    // 越远越交给远景地形色（terrain.csv 只是看的东西，没有材质语义）。
    if (hasGrid) {
        Color scenery{0.20f, 0.42f, 0.20f, 1.f};
        for (const auto& mat : materials_) {
            if (mat.id == "grass") scenery = MaterialColor(mat, 0.f);
        }
        MeshChunker terrain(kMaxVerts);
        // 草地贴图：地形是整张图上最大的一片"均匀色"，不铺贴图时它就是一块平板。
        // UV 用世界坐标平面投影（x/z 除贴图尺寸）：格子上任意位置的纹素密度都一样，
        // 相邻格之间也天然连续（不需要像条带那样按剖面算横向米数）。
        const SurfaceTexture* ground = surfaceById("grass");
        const float groundInvTile = ground != nullptr ? 1.f / std::max(ground->tile, 1e-3f) : 1.f;
        const float step = kTerrainMeshStep;
        const float minX = map.gridX.front(), maxX = map.gridX.back();
        const float minZ = map.gridZ.front(), maxZ = map.gridZ.back();
        const size_t cols = static_cast<size_t>((maxX - minX) / step) + 1;
        const size_t rows = static_cast<size_t>((maxZ - minZ) / step) + 1;
        std::vector<Vec3> verts(cols * rows);
        // 颜色是**顶点**属性，必须按顶点求：按格子中心取一个色再铺满四个角，
        // 相邻两格就是两块平色补丁，真机上看就是"地面上有 10 m 的折面"——
        // 平台外延那圈材质色（砂石/草地）与远景色的过渡本来是一条连续的渐变色带，
        // 按格取色会把它切成方格。高度仍然按网格求（TerrainHeightAt），两者同一个
        // 表面函数，只是采样点不同。
        std::vector<Color> colors(cols * rows);
        for (size_t r = 0; r < rows; ++r) {
            for (size_t col = 0; col < cols; ++col) {
                const float x = std::min(minX + static_cast<float>(col) * step, maxX);
                const float z = std::min(minZ + static_cast<float>(r) * step, maxZ);
                const size_t i = r * cols + col;
                verts[i] = Vec3{x, blendedHeight(x, z), z};
                const SurfacePoint sp = SurfacePointAt(Vec3{x, 0.f, z}, -1);
                Color c = scenery;
                const float growth = std::sin(x * 0.067f + z * 0.023f) *
                                     std::sin(z * 0.042f - x * 0.017f);
                c.r *= 1.f + 0.11f * growth;
                c.g *= 1.f + 0.07f * growth;
                if (!sp.onProfile && sp.material >= 0 &&
                    static_cast<size_t>(sp.material) < materials_.size()) {
                    const Color apron = MaterialColor(materials_[static_cast<size_t>(sp.material)], 0.f);
                    const float t = sp.blendT;
                    c = Color{Lerp(apron.r, c.r, t), Lerp(apron.g, c.g, t),
                              Lerp(apron.b, scenery.b, t), 1.f};
                }
                // 挂贴图时顶点色退成 tint（= 这里的渐变色 ÷ 贴图平均色），规矩与条带相同。
                if (ground != nullptr) {
                    c = Color{Clampf(c.r * ground->invMean[0], 0.f, 1.f),
                              Clampf(c.g * ground->invMean[1], 0.f, 1.f),
                              Clampf(c.b * ground->invMean[2], 0.f, 1.f), c.a};
                }
                // 地形是 unlit 通路：顶点色就是反照率本身，不叠曝光增益（见 LightBake）。
                colors[i] = c;
            }
        }
        for (size_t r = 0; r + 1 < rows; ++r) {
            for (size_t col = 0; col + 1 < cols; ++col) {
                const size_t i00 = r * cols + col;
                const size_t i01 = r * cols + col + 1;
                const size_t i10 = (r + 1) * cols + col;
                const size_t i11 = (r + 1) * cols + col + 1;
                const Vec3& v00 = verts[i00];
                const Vec3& v01 = verts[i01];
                const Vec3& v10 = verts[i10];
                const Vec3& v11 = verts[i11];
                PushQuadColors(terrain, v00, v01, v10, v11, kUp, colors[i00], colors[i01],
                               colors[i10], colors[i11], v00.x * groundInvTile, v01.x * groundInvTile,
                               v00.z * groundInvTile, v10.z * groundInvTile);
            }
        }
        upload(terrain, ground != nullptr ? ground->handle : kInvalidTexture, true);
    }

    // ---------------- props ----------------
    // props 走的是"顶点色 + 雾"的着色器（不打光，见 render/raylib_impl.cpp 的 kColorFrag）
    // ——建筑/看台/伞盖也走这条路时，同一个材质的所有朝向是同一个颜色：看台的白色膜结构
    // 就成了一片**没有形体的白块**（2026-12 实机截图：副看台的荷叶伞盖看着像挂在杆子上
    // 的白树）。顶点色本来就是逐顶点的（AP-08），所以照样把 N·L 烘进去（LightBake）。
    const auto shade = [&](const Vec3& normal, const Color& albedo) {
        return light.Apply(normal, albedo);
    };

    // Preserve one GPU allocation per distinct material set. In particular,
    // sharing a 2K facade across 15 buildings saves 14 mipmapped triples.
    std::vector<TextureHandle> atlasHandles(map.propProtos.size(),kInvalidTexture);
    for (size_t pi = 0; pi < map.propProtos.size(); ++pi) {
        const PropProto& proto = map.propProtos[pi];

        if (proto.builtin == 0) {
            // 程序化树：单位树 6 m 高，实例缩放直接烘进顶点。
            const Color trunk{0.42f, 0.30f, 0.20f, 1.f};
            const Color leaf{0.14f, 0.36f, 0.16f, 1.f};
            MeshChunker trees(kMaxVerts);
            for (const PropInstance& inst : map.props) {
                if (inst.proto != static_cast<int>(pi)) continue;
                const Vec3 base{inst.position.x,
                                blendedHeight(inst.position.x, inst.position.z) + inst.position.y,
                                inst.position.z};
                const float scale = inst.scale;
                if (trees.WouldOverflow(64)) upload(trees, kInvalidTexture, false);

                const float tw = 0.16f * scale, th = 2.3f * scale;
                // 环形顶点从上往下看必须逆时针：顺时针的话 Cross(b-a, up) 指向柱心，
                // 树干四个侧面和树冠一起变成内翻，真机上被背面剔除吃掉（树只剩空壳）。
                const Vec3 corners[4] = {base + Vec3{-tw, 0.f, -tw}, base + Vec3{-tw, 0.f, tw},
                                         base + Vec3{tw, 0.f, tw}, base + Vec3{tw, 0.f, -tw}};
                for (int k = 0; k < 4; ++k) {
                    const Vec3& a = corners[k];
                    const Vec3& b = corners[(k + 1) % 4];
                    const Vec3 n = Normalize(Cross(b - a, kUp));
                    const Color bark = shade(n, trunk);
                    const uint32_t i0 = trees.Push(a, n, 0.f, 0.f, bark);
                    const uint32_t i1 = trees.Push(b, n, 1.f, 0.f, bark);
                    const uint32_t i2 = trees.Push(a + kUp * th, n, 0.f, 1.f, bark);
                    const uint32_t i3 = trees.Push(b + kUp * th, n, 1.f, 1.f, bark);
                    trees.PushTriangle(i0, i1, i2);
                    trees.PushTriangle(i1, i3, i2);
                }
                uint32_t low[6], high[6];
                auto ring = [&](float radius, float y, float ny, uint32_t* out) {
                    for (int k = 0; k < 6; ++k) {
                        const float ang = (static_cast<float>(k) / 6.f) * 2.f * kPi;
                        const Vec3 dir{std::cos(ang), 0.f, -std::sin(ang)};   // 逆时针（见上）
                        const Vec3 n = Normalize(dir + kUp * ny);
                        out[k] = trees.Push(base + dir * (radius * scale) + kUp * (y * scale), n,
                                            0.f, 0.f, shade(n, leaf));
                    }
                };
                ring(1.55f, 2.15f, 0.4f, low);
                ring(1.05f, 4.05f, 0.5f, high);
                const uint32_t apex =
                    trees.Push(base + kUp * (5.8f * scale), kUp, 0.f, 0.f, shade(kUp, leaf));
                for (int k = 0; k < 6; ++k) {
                    const int k1 = (k + 1) % 6;
                    trees.PushTriangle(low[k], low[k1], high[k]);
                    trees.PushTriangle(low[k1], high[k1], high[k]);
                    trees.PushTriangle(high[k], high[k1], apex);
                }
            }
            upload(trees, kInvalidTexture, false);
            continue;
        }

        // 内嵌网格原型：实例的 yaw/scale 烘进顶点（Transform 没有缩放）。
        const size_t vertCount = proto.positions.size() / 3;
        if (vertCount < 3 || proto.indices.size() < 3 ||
            proto.normals.size() < vertCount * 3) {
            continue;
        }
        TextureHandle texture = kInvalidTexture;
        for (size_t j = 0; j < pi; ++j) {
            if (atlasHandles[j]==kInvalidTexture) continue;
            const auto& other = map.propProtos[j];
            if (proto.textureBytes==other.textureBytes && proto.normalBytes==other.normalBytes &&
                proto.armBytes==other.armBytes) {
                texture = atlasHandles[j];
                break;
            }
        }
        if (texture==kInvalidTexture && !proto.textureBytes.empty()) {
            TextureData decoded = DecodeTexture(proto.textureBytes);
            if (decoded.pixels) {
                auto companion = [&](const auto& bytes) -> const uint8_t* {
                    if (bytes.empty()) return nullptr;
                    auto image = DecodeTexture(bytes);
                    if (image.pixels && image.width == decoded.width && image.height == decoded.height)
                        return image.pixels;
                    if (image.pixels) FreeTexturePixels(image.pixels);
                    std::fprintf(stderr,"track: invalid companion texture for %s\n",proto.name.c_str());
                    return nullptr;
                };
                decoded.normalGL = companion(proto.normalBytes);
                decoded.arm = companion(proto.armBytes);
                texture = renderer.CreateTexture(decoded);
                if (decoded.normalGL) FreeTexturePixels(decoded.normalGL);
                if (decoded.arm) FreeTexturePixels(decoded.arm);
                FreeTexturePixels(decoded.pixels);
            }
            if (texture != kInvalidTexture) {
                atlasHandles[pi] = texture;
                textures_.push_back(texture);
            }
        }

        MeshChunker meshes(kMaxVerts);
        for (const PropInstance& inst : map.props) {
            if (inst.proto != static_cast<int>(pi)) continue;
            if (meshes.WouldOverflow(vertCount)) upload(meshes, texture, false, true);
            const Quat yaw = Quat::FromAxisAngle(kUp, inst.yawDeg * kDegToRad);
            const Vec3 base{inst.position.x,
                            blendedHeight(inst.position.x, inst.position.z) + inst.position.y,
                            inst.position.z};
            const uint32_t first = static_cast<uint32_t>(meshes.VertexCount());
            for (size_t v = 0; v < vertCount; ++v) {
                const Vec3 local{proto.positions[v * 3 + 0], proto.positions[v * 3 + 1],
                                 proto.positions[v * 3 + 2]};
                const Vec3 position = Rotate(yaw, local * inst.scale) + base;
                const Vec3 normal = Rotate(yaw, Vec3{proto.normals[v * 3 + 0],
                                                    proto.normals[v * 3 + 1],
                                                    proto.normals[v * 3 + 2]});
                Color color = Color::White();
                if (proto.colors.size() >= (v + 1) * 4) {
                    color.r = proto.colors[v * 4 + 0] / 255.f;
                    color.g = proto.colors[v * 4 + 1] / 255.f;
                    color.b = proto.colors[v * 4 + 2] / 255.f;
                    color.a = proto.colors[v * 4 + 3] / 255.f;
                }
                // 无贴图的原型走"顶点色 + 雾"的着色器（不打光），所以把 N·L 烘进
                // 顶点色；带贴图的原型走 lit 着色器，光照在运行时已经算过一次，
                // 在这里烘就成了两次。
                if (texture == kInvalidTexture) color = shade(normal, color);
                meshes.Push(position, normal, proto.uvs.empty() ? 0.f : proto.uvs[v * 2 + 0],
                            proto.uvs.empty() ? 0.f : proto.uvs[v * 2 + 1], color);
            }
            for (size_t k = 0; k + 2 < proto.indices.size(); k += 3) {
                meshes.PushTriangle(first + proto.indices[k], first + proto.indices[k + 1],
                                    first + proto.indices[k + 2]);
            }
        }
        upload(meshes, texture, false, true);   // 道具是薄壳，见 Draw::twoSided
    }
}

void Track::Render(IRenderer& renderer) const {
    const Transform origin{};
    // 颜色烘在顶点里（材质色 × 贴图均值补偿 × 方向光），所以统一用白色着色；
    // 带贴图的那几桶标记为 unlit，走"贴图 × 顶点色"的通路（见 LightBake 的说明）。
    for (const Draw& d : draws_) {
        if (d.mesh != kInvalidMesh)
            renderer.DrawMesh(d.mesh, origin, Color::White(), d.texture, d.unlit, d.twoSided);
    }
}

}  // namespace apex
