module;
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

module rush.engine.track;

// 渲染网格构建器。每个构建器只做一件事，并且只从**同一个横断面**取几何：
//   strips   —— 带表切出的格（沥青/标线/路缘/缓冲同一个机制）
//   barriers —— 墙要素表（WallStrip），竖直挤出
//   markings —— 起跑格 / DRS 线 / 分段线
//   terrain  —— 高度柱 + 走廊剖面薄壳
//   props    —— 程序化树 与 内嵌网格原型
// 墙不再是剖面里的一段，所以"墙被横向插值拖到路面上"不可能发生（v4 §4.3）。

namespace apex {

namespace {

const Vec3 kUp{0.f, 1.f, 0.f};
// 与 Track::BuildCollision 的细分规则保持一致（数值相同、含义相同）。
constexpr float kStripPlanarTwist = 0.005f;
constexpr int kMaxStripSplits = 96;


Color MaterialColor(const Material& m, float arcLength) {
    const float* src = m.color;
    if (m.altPeriod > 0.f) {
        const float phase = std::floor(arcLength / m.altPeriod);
        if (std::fmod(std::fabs(phase), 2.f) >= 1.f) src = m.altColor;
    }
    return Color{src[0], src[1], src[2], src[3]};
}

// 四边形：a,b 沿横向，a,c 沿前进方向。
//
// 绕序必须让几何法线 = 传入的 normal（也就是说：路面这类水平面从**上方**看是正面）。
// a,b 沿 +right、a,c 沿 +forward 时 Cross(b-a, c-a) = Cross(right, forward) = -up，
// 所以三角形要按 (a, c, b) 发——反着发在 rlgl 的默认背面剔除下等于路面整片消失：
// 导出 OBJ 有面、物理能开、headless 门禁全绿，只有真机上什么都看不见。
void PushQuad(MeshChunker& chunker, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
              const Vec3& normal, const Color& color, float u0, float u1, float v0, float v1) {
    const uint32_t ia = chunker.Push(a, normal, u0, v0, color);
    const uint32_t ib = chunker.Push(b, normal, u1, v0, color);
    const uint32_t ic = chunker.Push(c, normal, u0, v1, color);
    const uint32_t id = chunker.Push(d, normal, u1, v1, color);
    chunker.PushTriangle(ia, ic, ib);
    chunker.PushTriangle(ib, ic, id);
}

// 竖直面（护栏侧壁），双面绘制。
void PushWallFace(MeshChunker& chunker, const Vec3& p0, const Vec3& p1, float height,
                  const Color& color) {
    const Vec3 up = kUp * height;
    Vec3 outward = Normalize(Cross(p1 - p0, kUp));
    if (LengthSq(outward) < 1e-8f) return;
    for (int side = 0; side < 2; ++side) {
        const Vec3 n = side == 0 ? outward : -outward;
        const uint32_t a = chunker.Push(p0, n, 0.f, 0.f, color);
        const uint32_t b = chunker.Push(p1, n, 1.f, 0.f, color);
        const uint32_t c = chunker.Push(p0 + up, n, 0.f, 1.f, color);
        const uint32_t d = chunker.Push(p1 + up, n, 1.f, 1.f, color);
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
void PushStripQuad(MeshChunker& chunker, const Vec3& a, const Vec3& b, const Vec3& c,
                   const Vec3& d, const Vec3& normal, const Material& mat, float d0, float d1,
                   float u0, float u1) {
    const float period = mat.altPeriod;
    const float span = d1 - d0;
    if (!(period > 1e-3f) || std::fabs(span) < 1e-4f) {
        PushQuad(chunker, a, b, c, d, normal, MaterialColor(mat, 0.5f * (d0 + d1)), u0, u1, d0, d1);
        return;
    }
    // 切点 = 每个周期边界（最多 64 刀，防止坏材质把顶点数炸掉）。
    float prev = d0;
    float cut = (std::floor(std::min(d0, d1) / period) + 1.f) * period;
    for (int guard = 0; guard < 64; ++guard) {
        const bool done = (span > 0.f) ? (cut >= d1 - 1e-4f) : (cut <= d1 + 1e-4f);
        if (done) break;
        const float next = cut;
        const float t0 = (prev - d0) / span;
        const float t1 = (next - d0) / span;
        PushQuad(chunker, a + (c - a) * t0, b + (d - b) * t0, a + (c - a) * t1, b + (d - b) * t1,
                 normal, MaterialColor(mat, 0.5f * (prev + next)), u0, u1, prev, next);
        prev = next;
        cut += (span > 0.f) ? period : -period;
    }
    const float t0 = (prev - d0) / span;
    PushQuad(chunker, a + (c - a) * t0, b + (d - b) * t0, c, d, normal,
             MaterialColor(mat, 0.5f * (prev + d1)), u0, u1, prev, d1);
}

}  // namespace

void Track::BuildGeometry(const MapData& map, IRenderer& renderer) {
    if (corridors_.empty()) return;

    constexpr size_t kMaxVerts = 60000;
    auto upload = [&](MeshChunker& chunker, TextureHandle texture) {
        for (MeshData& mesh : chunker.Flush()) {
            if (mesh.positions.empty()) continue;
            Draw draw;
            draw.mesh = renderer.CreateMesh(mesh);
            draw.texture = texture;
            if (draw.mesh != kInvalidMesh) draws_.push_back(draw);
        }
    };

    // 地形高度：走廊剖面底下的薄壳 + 向外过渡到作者地形。算法在 Track 里
    // （TerrainHeightAt），门禁读同一份，否则"地形压在路面上"只能在真机上看见。
    const bool hasGrid = map.gridX.size() >= 2 && map.gridZ.size() >= 2;
    auto blendedHeight = [&](float x, float z) { return TerrainHeightAt(x, z); };

    // ---------------- 条带 + 墙 ----------------
    MeshChunker strips(kMaxVerts);
    MeshChunker barriers(kMaxVerts);
    for (int ci = 0; ci < static_cast<int>(corridors_.size()); ++ci) {
        const TrackCorridor& c = corridors_[static_cast<size_t>(ci)];
        const size_t n = c.samples.size();
        if (n < 2) continue;
        const float latLo = BandsAt(ci, c.samples.front().distance).lateral[0];
        const float latHi = BandsAt(ci, c.samples.front().distance).lateral[kBandBoundaryCount - 1];
        const float latSpan = std::max(latHi - latLo, 1e-3f);
        CrossProfile prev = BandsAt(ci, c.samples[0].distance);
        for (size_t i = 0; i < n; ++i) {
            const size_t j = (i + 1 < n) ? i + 1 : (c.closed ? 0 : i);
            if (j == i) break;
            const CrossProfile cur = BandsAt(ci, c.samples[j].distance);
            if (!prev.valid || !cur.valid) {
                prev = cur;
                continue;
            }
            const TrackSample& s0 = c.samples[i];
            const TrackSample& s1 = c.samples[j];

            for (int k = 0; k < kBandQuadCount; ++k) {
                const int mi = prev.material[ProfileQuadBand(k)];
                if (mi < 0 || static_cast<size_t>(mi) >= materials_.size()) continue;
                const Material& mat = materials_[static_cast<size_t>(mi)];

                const Vec3 a = OnSample(s0, prev.lateral[k], prev.dh[k]);
                const Vec3 b = OnSample(s0, prev.lateral[k + 1], prev.dh[k + 1]);
                const Vec3 cc = OnSample(s1, cur.lateral[k], cur.dh[k]);
                const Vec3 d = OnSample(s1, cur.lateral[k + 1], cur.dh[k + 1]);
                if (LengthSq(b - a) < 1e-8f) continue;

                Vec3 normal = Normalize(Cross(b - a, cc - a));
                if (normal.y < 0.f) normal = -normal;
                if (LengthSq(normal) < 1e-8f) normal = kUp;
                // 与碰撞同一个细分规则：扭转大的格按横向切开，视觉面与碰撞面一致。
                const float twist =
                    std::fabs(prev.dh[k] + cur.dh[k + 1] - prev.dh[k + 1] - cur.dh[k]);
                const int splits =
                    std::clamp(static_cast<int>(std::ceil(twist / kStripPlanarTwist)), 1,
                               kMaxStripSplits);
                const Vec3 lateralVec = b - a;
                const Vec3 farVec = d - cc;
                for (int sIdx = 0; sIdx < splits; ++sIdx) {
                    const float w0 = static_cast<float>(sIdx) / static_cast<float>(splits);
                    const float w1 = static_cast<float>(sIdx + 1) / static_cast<float>(splits);
                    PushStripQuad(strips, a + lateralVec * w0, a + lateralVec * w1,
                                  cc + farVec * w0, cc + farVec * w1, normal, mat, s0.distance,
                                  s1.distance, (prev.lateral[k] - latLo) / latSpan,
                                  (prev.lateral[k + 1] - latLo) / latSpan);
                }
            }
            prev = cur;
        }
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
        const int edgeIndex = strip.left ? 0 : kBandBoundaryCount - 1;
        const float sign = strip.left ? -1.f : 1.f;
        for (size_t k = strip.firstSegment; k <= strip.lastSegment && k < n; ++k) {
            size_t j = k + 1;
            if (j >= n) {
                if (!c.closed) break;
                j = 0;
            }
            const CrossProfile a = BandsAt(ci, c.samples[k].distance);
            const CrossProfile b = BandsAt(ci, c.samples[j].distance);
            if (!a.valid || !b.valid) continue;
            const float innerA = a.lateral[edgeIndex] + sign * strip.offset;
            const float innerB = b.lateral[edgeIndex] + sign * strip.offset;
            const float outerA = innerA + sign * strip.thickness;
            const float outerB = innerB + sign * strip.thickness;
            const Color color = MaterialColor(mat, c.samples[k].distance);
            const Vec3 inA = OnSample(c.samples[k], innerA, a.dh[edgeIndex]);
            const Vec3 inB = OnSample(c.samples[j], innerB, b.dh[edgeIndex]);
            const Vec3 outA = OnSample(c.samples[k], outerA, a.dh[edgeIndex]);
            const Vec3 outB = OnSample(c.samples[j], outerB, b.dh[edgeIndex]);
            const Vec3 top = kUp * strip.height;
            PushWallFace(barriers, inA, inB, strip.height, color);
            PushWallFace(barriers, outA, outB, strip.height, color);
            PushQuad(barriers, inA + top, outA + top, inB + top, outB + top, kUp, color, 0.f, 1.f,
                     0.f, 1.f);
        }
    }
    upload(strips, kInvalidTexture);
    upload(barriers, kInvalidTexture);

    // ---------------- 标线 ----------------
    {
        MeshChunker markings(kMaxVerts);
        const TrackCorridor& c = Main();
        for (const Marking& m : map.markings) {
            if (c.samples.empty()) break;
            const float distance = Clampf(m.startFrac, 0.f, 1.f) * c.length;
            size_t i = 0;
            float t = 0.f;
            FindSample(c, distance, i, t);
            const TrackSample& s = c.samples[i];
            const float reach = ProfileReach(0, distance);

            if (m.kind == MarkingKind::StartFinish) {
                const float halfWidth = Clampf(m.param0, 1.f, 2.f * reach) * 0.5f;
                const float halfLength = std::max(m.param1, 0.1f) * 0.5f;
                const int cells = std::max(1, static_cast<int>(std::lround(2.f * halfWidth / 0.55f)));
                const float cellWidth = 2.f * halfWidth / static_cast<float>(cells);
                for (int k = 0; k < cells; ++k) {
                    const float l0 = -halfWidth + static_cast<float>(k) * cellWidth;
                    const float l1 = l0 + cellWidth;
                    const Color color =
                        (k % 2 == 0) ? Color::White() : Color{0.10f, 0.10f, 0.10f, 1.f};
                    PushQuad(markings, s.position + s.right * l0 - s.forward * halfLength + kUp * 0.02f,
                             s.position + s.right * l1 - s.forward * halfLength + kUp * 0.02f,
                             s.position + s.right * l0 + s.forward * halfLength + kUp * 0.02f,
                             s.position + s.right * l1 + s.forward * halfLength + kUp * 0.02f, kUp,
                             color, 0.f, 1.f, 0.f, 1.f);
                }
            } else {
                const float halfLength = std::max(m.param1, 0.05f) * 0.5f;
                const float l0 = m.param0 - reach;
                const float l1 = m.param0 + reach;
                PushQuad(markings, s.position + s.right * l0 - s.forward * halfLength + kUp * 0.02f,
                         s.position + s.right * l1 - s.forward * halfLength + kUp * 0.02f,
                         s.position + s.right * l0 + s.forward * halfLength + kUp * 0.02f,
                         s.position + s.right * l1 + s.forward * halfLength + kUp * 0.02f, kUp,
                         Color::White(), 0.f, 1.f, 0.f, 1.f);
            }
        }
        upload(markings, kInvalidTexture);
    }

    // ---------------- 地形 ----------------
    if (hasGrid) {
        const Color grass{0.20f, 0.42f, 0.20f, 1.f};
        MeshChunker terrain(kMaxVerts);
        const float step = kTerrainMeshStep;
        const float minX = map.gridX.front(), maxX = map.gridX.back();
        const float minZ = map.gridZ.front(), maxZ = map.gridZ.back();
        const size_t cols = static_cast<size_t>((maxX - minX) / step) + 1;
        const size_t rows = static_cast<size_t>((maxZ - minZ) / step) + 1;
        std::vector<Vec3> verts(cols * rows);
        for (size_t r = 0; r < rows; ++r) {
            for (size_t col = 0; col < cols; ++col) {
                const float x = std::min(minX + static_cast<float>(col) * step, maxX);
                const float z = std::min(minZ + static_cast<float>(r) * step, maxZ);
                verts[r * cols + col] = Vec3{x, blendedHeight(x, z), z};
            }
        }
        for (size_t r = 0; r + 1 < rows; ++r) {
            for (size_t col = 0; col + 1 < cols; ++col) {
                PushQuad(terrain, verts[r * cols + col], verts[r * cols + col + 1],
                         verts[(r + 1) * cols + col], verts[(r + 1) * cols + col + 1], kUp, grass,
                         0.f, 1.f, 0.f, 1.f);
            }
        }
        upload(terrain, kInvalidTexture);
    }

    // ---------------- props ----------------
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
                if (trees.WouldOverflow(64)) upload(trees, kInvalidTexture);

                const float tw = 0.16f * scale, th = 2.3f * scale;
                // 环形顶点从上往下看必须逆时针：顺时针的话 Cross(b-a, up) 指向柱心，
                // 树干四个侧面和树冠一起变成内翻，真机上被背面剔除吃掉（树只剩空壳）。
                const Vec3 corners[4] = {base + Vec3{-tw, 0.f, -tw}, base + Vec3{-tw, 0.f, tw},
                                         base + Vec3{tw, 0.f, tw}, base + Vec3{tw, 0.f, -tw}};
                for (int k = 0; k < 4; ++k) {
                    const Vec3& a = corners[k];
                    const Vec3& b = corners[(k + 1) % 4];
                    const Vec3 n = Normalize(Cross(b - a, kUp));
                    const uint32_t i0 = trees.Push(a, n, 0.f, 0.f, trunk);
                    const uint32_t i1 = trees.Push(b, n, 1.f, 0.f, trunk);
                    const uint32_t i2 = trees.Push(a + kUp * th, n, 0.f, 1.f, trunk);
                    const uint32_t i3 = trees.Push(b + kUp * th, n, 1.f, 1.f, trunk);
                    trees.PushTriangle(i0, i1, i2);
                    trees.PushTriangle(i1, i3, i2);
                }
                uint32_t low[6], high[6];
                auto ring = [&](float radius, float y, float ny, uint32_t* out) {
                    for (int k = 0; k < 6; ++k) {
                        const float ang = (static_cast<float>(k) / 6.f) * 2.f * kPi;
                        const Vec3 dir{std::cos(ang), 0.f, -std::sin(ang)};   // 逆时针（见上）
                        out[k] = trees.Push(base + dir * (radius * scale) + kUp * (y * scale),
                                            Normalize(dir + kUp * ny), 0.f, 0.f, leaf);
                    }
                };
                ring(1.55f, 2.15f, 0.4f, low);
                ring(1.05f, 4.05f, 0.5f, high);
                const uint32_t apex = trees.Push(base + kUp * (5.8f * scale), kUp, 0.f, 0.f, leaf);
                for (int k = 0; k < 6; ++k) {
                    const int k1 = (k + 1) % 6;
                    trees.PushTriangle(low[k], low[k1], high[k]);
                    trees.PushTriangle(low[k1], high[k1], high[k]);
                    trees.PushTriangle(high[k], high[k1], apex);
                }
            }
            upload(trees, kInvalidTexture);
            continue;
        }

        // 内嵌网格原型：实例的 yaw/scale 烘进顶点（Transform 没有缩放）。
        const size_t vertCount = proto.positions.size() / 3;
        if (vertCount < 3 || proto.indices.size() < 3 ||
            proto.normals.size() < vertCount * 3) {
            continue;
        }
        TextureHandle texture = kInvalidTexture;
        if (!proto.textureBytes.empty()) {
            const TextureData decoded = DecodeTexture(proto.textureBytes);
            if (decoded.pixels) {
                texture = renderer.CreateTexture(decoded);
                FreeTexturePixels(decoded.pixels);
            }
            if (texture != kInvalidTexture) textures_.push_back(texture);
        }

        MeshChunker meshes(kMaxVerts);
        for (const PropInstance& inst : map.props) {
            if (inst.proto != static_cast<int>(pi)) continue;
            if (meshes.WouldOverflow(vertCount)) upload(meshes, texture);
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
                meshes.Push(position, normal, proto.uvs.empty() ? 0.f : proto.uvs[v * 2 + 0],
                            proto.uvs.empty() ? 0.f : proto.uvs[v * 2 + 1], color);
            }
            for (size_t k = 0; k + 2 < proto.indices.size(); k += 3) {
                meshes.PushTriangle(first + proto.indices[k], first + proto.indices[k + 1],
                                    first + proto.indices[k + 2]);
            }
        }
        upload(meshes, texture);
    }
}

void Track::Render(IRenderer& renderer) const {
    const Transform origin{};
    // 颜色烘在顶点里，所以统一用白色着色；带贴图的原型把贴图一起传下去。
    for (const Draw& d : draws_) {
        if (d.mesh != kInvalidMesh) renderer.DrawMesh(d.mesh, origin, Color::White(), d.texture);
    }
}

}  // namespace apex
