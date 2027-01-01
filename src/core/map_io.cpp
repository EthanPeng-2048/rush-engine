module;
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <kvrec/kvrecord.hpp>

module rush.engine.core;

namespace apex {

namespace {
#include "LegacySides.h"

// v4 模型的 blob 版本。P2 把标线从"比例点 + 两个魔法参数"换成要素表
// （corridor / u0 / u1 / 横向范围 / 材质），字段布局变了，所以序列化升到 5：
// 旧的 .rushmap 会被明确拒绝（重新 mapconv 一遍即可），而不是静默丢掉发车线。
//
// 6：走廊多一个 `lap_line`（计时线弧长，docs/lap-sim-trace.md §2.4）。多一个
// key 本可以"读到就有、读不到就是 0"地兼容旧文件，但那样一张过期的上赛图会
// **静默**把计时线放回原点、整体偏 312 m —— 正是 never-again AP-06 那类"门禁
// 看不见"。所以照旧要求精确版本：没有 lap_line 的文件请重新 mapconv。
constexpr std::uint64_t kMapFormatVersion = 6;

std::uint64_t FloatBits(float f) {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &f, sizeof(bits));
    return bits;
}

float BitsFloat(std::uint64_t v) {
    const std::uint32_t bits = static_cast<std::uint32_t>(v);
    float f = 0.f;
    std::memcpy(&f, &bits, sizeof(f));
    return f;
}

std::vector<float> UnpackFloats(const std::vector<std::uint64_t>& in) {
    std::vector<float> out;
    out.reserve(in.size());
    for (std::uint64_t v : in) out.push_back(BitsFloat(v));
    return out;
}

std::vector<std::uint64_t> PackFloats(const std::vector<float>& in) {
    std::vector<std::uint64_t> out;
    out.reserve(in.size());
    for (float f : in) out.push_back(FloatBits(f));
    return out;
}

// Building mesh payloads ride as raw little-endian blobs (Str fields) so a
// float costs 4 bytes instead of the 8-byte bit-packed UIntArray convention.
std::string BlobFromFloats(const std::vector<float>& in) {
    std::string out(in.size() * sizeof(float), '\0');
    if (!in.empty()) std::memcpy(out.data(), in.data(), in.size() * sizeof(float));
    return out;
}

std::string BlobFromU32s(const std::vector<std::uint32_t>& in) {
    std::string out(in.size() * sizeof(std::uint32_t), '\0');
    if (!in.empty()) std::memcpy(out.data(), in.data(), in.size() * sizeof(std::uint32_t));
    return out;
}

std::vector<float> BlobToFloats(const std::string& in) {
    const size_t n = in.size() / sizeof(float);
    std::vector<float> out(n);
    if (n) std::memcpy(out.data(), in.data(), n * sizeof(float));
    return out;
}

std::vector<std::uint32_t> BlobToU32s(const std::string& in) {
    const size_t n = in.size() / sizeof(std::uint32_t);
    std::vector<std::uint32_t> out(n);
    if (n) std::memcpy(out.data(), in.data(), n * sizeof(std::uint32_t));
    return out;
}

std::uint32_t U32At(const std::vector<std::uint32_t>& a, size_t i, std::uint32_t fallback) {
    return i < a.size() ? a[i] : fallback;
}

std::string MapFilePath(const std::string& mapsRoot, const std::string& name) {
    std::string base = name;
    constexpr const char* kExt = ".rushmap";
    if (base.size() > 8 && base.compare(base.size() - 8, 8, kExt) == 0) {
        base.resize(base.size() - 8);
    }
    return (std::filesystem::path(mapsRoot) / (base + kExt)).string();
}

bool ReadWholeFile(const std::string& path, std::string& out) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) return false;
    out.assign((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    return true;
}

bool WriteWholeFile(const std::string& path, const std::string& bytes) {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file.is_open()) return false;
    file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    return static_cast<bool>(file);
}

}  // namespace

float MapData::TerrainHeight(float x, float z) const {
    if (gridX.size() < 2 || gridZ.size() < 2 || gridY.empty()) return 0.f;
    auto locate = [](const std::vector<float>& axis, float v) {
        if (v <= axis.front()) return std::pair<size_t, float>{0, 0.f};
        if (v >= axis.back()) return std::pair<size_t, float>{axis.size() - 2, 1.f};
        const size_t i = static_cast<size_t>(
            std::upper_bound(axis.begin(), axis.end(), v) - axis.begin() - 1);
        const float t = (v - axis[i]) / std::max(1e-4f, axis[i + 1] - axis[i]);
        return std::pair<size_t, float>{i, t};
    };
    const auto [ix, tx] = locate(gridX, x);
    const auto [iz, tz] = locate(gridZ, z);
    const size_t cols = gridX.size();
    const float h00 = gridY[iz * cols + ix];
    const float h10 = gridY[iz * cols + ix + 1];
    const float h01 = gridY[(iz + 1) * cols + ix];
    const float h11 = gridY[(iz + 1) * cols + ix + 1];
    const float a = Lerp(h00, h10, tx);
    const float b = Lerp(h01, h11, tx);
    return Lerp(a, b, tz);
}

float MapData::MinTerrainY() const {
    float m = 0.f;
    for (float y : gridY) m = std::min(m, y);
    return m;
}

bool SaveMapToFile(const std::string& path, const MapData& map) {
    if (map.corridors.empty() || map.corridors.front().points.size() < 3) return false;

    kvrec::KeyValueRecord root;
    root.set("format_version", kMapFormatVersion);
    root.set("schema", std::string("apex.map"));
    root.set("name", map.name);

    if (!map.gridX.empty() && !map.gridZ.empty() && !map.gridY.empty()) {
        kvrec::KeyValueRecord terrain;
        terrain.set("grid_x", PackFloats(map.gridX));
        terrain.set("grid_z", PackFloats(map.gridZ));
        terrain.set("grid_y", PackFloats(map.gridY));
        root.set("terrain", terrain);
    }

    // ---- v4：材质 / 带表 / 走廊（参数场）/ 墙要素 / 标线 / props / 环境 ----
    // （docs/track-v4.md §4）数字列一律走 4 字节 blob（Str 字段），与建筑网格
    // payload 同一套约定：UIntArray 每个元素 8 字节，对整表浮点是纯浪费。
    if (!map.materials.empty()) {
        kvrec::KeyValueRecord materials;
        materials.set("count", static_cast<std::uint64_t>(map.materials.size()));
        for (size_t i = 0; i < map.materials.size(); ++i) {
            const Material& m = map.materials[i];
            kvrec::KeyValueRecord rec;
            rec.set("id", m.id);
            rec.set("fric", FloatBits(m.friction));
            rec.set("rest", FloatBits(m.restitution));
            rec.set("col", BlobFromFloats({m.color[0], m.color[1], m.color[2], m.color[3]}));
            rec.set("alt",
                    BlobFromFloats({m.altColor[0], m.altColor[1], m.altColor[2], m.altColor[3]}));
            rec.set("altp", FloatBits(m.altPeriod));
            rec.set("surf", static_cast<std::uint64_t>(m.surface));
            materials.set(std::to_string(i), rec);
        }
        root.set("materials", materials);
    }

    if (!map.bands.empty()) {
        std::vector<std::uint32_t> kind, mat;
        kind.reserve(map.bands.size());
        mat.reserve(map.bands.size());
        for (const BandDef& b : map.bands) {
            kind.push_back(static_cast<std::uint32_t>(b.kind));
            mat.push_back(static_cast<std::uint32_t>(b.material));
        }
        kvrec::KeyValueRecord bands;
        bands.set("count", static_cast<std::uint64_t>(map.bands.size()));
        bands.set("kind", BlobFromU32s(kind));
        bands.set("mat", BlobFromU32s(mat));
        root.set("bands", bands);
    }

    if (!map.corridors.empty()) {
        kvrec::KeyValueRecord corridors;
        corridors.set("count", static_cast<std::uint64_t>(map.corridors.size()));
        for (size_t i = 0; i < map.corridors.size(); ++i) {
            const Corridor& c = map.corridors[i];
            std::vector<float> sx, sy, sz;
            sx.reserve(c.points.size());
            sy.reserve(c.points.size());
            sz.reserve(c.points.size());
            for (const CorridorPoint& p : c.points) {
                sx.push_back(p.position.x);
                sy.push_back(p.position.y);
                sz.push_back(p.position.z);
            }
            // 关键帧：u 一列 + 每帧 14 个参数（ProfileParams 的字段顺序即契约）。
            std::vector<float> profU, profP;
            profU.reserve(c.profile.size());
            profP.reserve(c.profile.size() * kProfileParamCount);
            for (const ProfileKey& key : c.profile) {
                profU.push_back(key.u);
                float packed[kProfileParamCount];
                const auto stored = LegacySides(key.params);
                std::memcpy(packed, &stored, sizeof(packed));
                profP.insert(profP.end(), packed, packed + kProfileParamCount);
            }
            kvrec::KeyValueRecord rec;
            rec.set("name", c.name);
            rec.set("closed", static_cast<std::uint64_t>(c.closed ? 1 : 0));
            rec.set("blend", static_cast<std::uint64_t>(c.terrainBlend ? 1 : 0));
            rec.set("lap_line", FloatBits(c.lapLine));
            rec.set("n", static_cast<std::uint64_t>(c.points.size()));
            rec.set("sx", BlobFromFloats(sx));
            rec.set("sy", BlobFromFloats(sy));
            rec.set("sz", BlobFromFloats(sz));
            rec.set("prof_n", static_cast<std::uint64_t>(c.profile.size()));
            rec.set("prof_u", BlobFromFloats(profU));
            rec.set("prof_p", BlobFromFloats(profP));
            if (!c.zones.empty()) {
                std::vector<std::uint32_t> kind, zoneMaterials;
                std::vector<float> zs, ze;
                kind.reserve(c.zones.size());
                zs.reserve(c.zones.size());
                ze.reserve(c.zones.size());
                for (const Zone& z : c.zones) {
                    kind.push_back(static_cast<std::uint32_t>(LegacySides(z.kind)));
                    zoneMaterials.push_back(static_cast<std::uint32_t>(z.material + 1));
                    zs.push_back(z.startFrac);
                    ze.push_back(z.endFrac);
                }
                kvrec::KeyValueRecord zones;
                zones.set("kind", BlobFromU32s(kind));
                zones.set("material", BlobFromU32s(zoneMaterials));
                zones.set("start", BlobFromFloats(zs));
                zones.set("end", BlobFromFloats(ze));
                rec.set("zones", zones);
            }
            corridors.set(std::to_string(i), rec);
        }
        root.set("corridors", corridors);
    }

    if (!map.walls.empty()) {
        std::vector<std::uint32_t> corridor, side, material;
        std::vector<float> u0, u1, offset, offsetEnd, height, thickness;
        corridor.reserve(map.walls.size());
        for (const WallSegment& w : map.walls) {
            corridor.push_back(static_cast<std::uint32_t>(w.corridor));
            u0.push_back(w.u0);
            u1.push_back(w.u1);
            side.push_back(static_cast<std::uint32_t>(LegacySides(w.side)));
            offset.push_back(w.offset);
            offsetEnd.push_back(w.offsetEnd);
            height.push_back(w.height);
            thickness.push_back(w.thickness);
            material.push_back(static_cast<std::uint32_t>(w.material));
        }
        kvrec::KeyValueRecord walls;
        walls.set("count", static_cast<std::uint64_t>(map.walls.size()));
        walls.set("corridor", BlobFromU32s(corridor));
        walls.set("u0", BlobFromFloats(u0));
        walls.set("u1", BlobFromFloats(u1));
        walls.set("side", BlobFromU32s(side));
        walls.set("offset", BlobFromFloats(offset));
        walls.set("offsetEnd", BlobFromFloats(offsetEnd));
        walls.set("height", BlobFromFloats(height));
        walls.set("thickness", BlobFromFloats(thickness));
        walls.set("material", BlobFromU32s(material));
        root.set("walls", walls);
    }

    if (!map.markings.empty()) {
        std::vector<std::uint32_t> corridor, kind, material, material2;
        std::vector<float> u0, u1, lateral0, lateral1;
        corridor.reserve(map.markings.size());
        for (const MarkingSegment& m : map.markings) {
            corridor.push_back(static_cast<std::uint32_t>(m.corridor));
            u0.push_back(m.u0);
            u1.push_back(m.u1);
            kind.push_back(static_cast<std::uint32_t>(m.kind));
            lateral0.push_back(m.lateral0);
            lateral1.push_back(m.lateral1);
            material.push_back(static_cast<std::uint32_t>(m.material));
            // material2 只在 Checker 里有意义；-1 写成一个越界值（读回来就是 -1）。
            material2.push_back(m.material2 < 0 ? 0xFFFFFFFFu
                                               : static_cast<std::uint32_t>(m.material2));
        }
        kvrec::KeyValueRecord markings;
        markings.set("count", static_cast<std::uint64_t>(map.markings.size()));
        markings.set("corridor", BlobFromU32s(corridor));
        markings.set("u0", BlobFromFloats(u0));
        markings.set("u1", BlobFromFloats(u1));
        markings.set("kind", BlobFromU32s(kind));
        markings.set("lateral0", BlobFromFloats(lateral0));
        markings.set("lateral1", BlobFromFloats(lateral1));
        markings.set("material", BlobFromU32s(material));
        markings.set("material2", BlobFromU32s(material2));
        root.set("markings", markings);
    }

    if (!map.propProtos.empty()) {
        kvrec::KeyValueRecord protos;
        for (size_t i = 0; i < map.propProtos.size(); ++i) {
            const PropProto& p = map.propProtos[i];
            kvrec::KeyValueRecord rec;
            rec.set("name", p.name);
            // 0 = 内嵌网格，N+1 = builtin N（uint64 字段里没有负数）。
            rec.set("builtin", static_cast<std::uint64_t>(p.builtin < 0 ? 0 : p.builtin + 1));
            if (!p.positions.empty()) rec.set("pos", BlobFromFloats(p.positions));
            if (!p.normals.empty()) rec.set("nrm", BlobFromFloats(p.normals));
            if (!p.uvs.empty()) rec.set("uv", BlobFromFloats(p.uvs));
            if (!p.colors.empty()) rec.set("col", std::string(p.colors.begin(), p.colors.end()));
            if (!p.indices.empty()) rec.set("idx", BlobFromU32s(p.indices));
            if (!p.textureBytes.empty()) {
                rec.set("tex", std::string(p.textureBytes.begin(), p.textureBytes.end()));
                if (!p.normalBytes.empty()) rec.set("nor", std::string(p.normalBytes.begin(),p.normalBytes.end()));
                if (!p.armBytes.empty()) rec.set("arm", std::string(p.armBytes.begin(),p.armBytes.end()));
            }
            if (!p.colliders.empty()) {
                std::vector<float> box;
                box.reserve(p.colliders.size() * 6);
                for (const BoxCollider& c : p.colliders) {
                    box.push_back(c.center.x);
                    box.push_back(c.center.y);
                    box.push_back(c.center.z);
                    box.push_back(c.halfExtents.x);
                    box.push_back(c.halfExtents.y);
                    box.push_back(c.halfExtents.z);
                }
                rec.set("box", BlobFromFloats(box));
            }
            protos.set(std::to_string(i), rec);
        }
        root.set("prop_protos", protos);
    }

    if (!map.props.empty()) {
        std::vector<std::uint32_t> proto;
        std::vector<float> px, py, pz, yaw, scl;
        proto.reserve(map.props.size());
        for (const PropInstance& p : map.props) {
            proto.push_back(static_cast<std::uint32_t>(p.proto));
            px.push_back(p.position.x);
            py.push_back(p.position.y);
            pz.push_back(p.position.z);
            yaw.push_back(p.yawDeg);
            scl.push_back(p.scale);
        }
        kvrec::KeyValueRecord props;
        props.set("proto", BlobFromU32s(proto));
        props.set("x", BlobFromFloats(px));
        props.set("y", BlobFromFloats(py));
        props.set("z", BlobFromFloats(pz));
        props.set("yaw", BlobFromFloats(yaw));
        props.set("scale", BlobFromFloats(scl));
        root.set("props", props);
    }

    if (map.hasEnvironment) {
        const Environment& e = map.environment;
        kvrec::KeyValueRecord env;
        env.set("sky_top", BlobFromFloats({e.skyTop[0], e.skyTop[1], e.skyTop[2]}));
        env.set("sky_bottom", BlobFromFloats({e.skyBottom[0], e.skyBottom[1], e.skyBottom[2]}));
        env.set("fog", BlobFromFloats({e.fogColor[0], e.fogColor[1], e.fogColor[2]}));
        env.set("fog_density", FloatBits(e.fogDensity));
        env.set("sun_dir", BlobFromFloats({e.sunDir[0], e.sunDir[1], e.sunDir[2]}));
        env.set("sun_intensity", FloatBits(e.sunIntensity));
        env.set("ambient", BlobFromFloats({e.ambient[0], e.ambient[1], e.ambient[2]}));
        root.set("environment", env);
    }

    return WriteWholeFile(path, root.serialize_v2());
}

MapData LoadMapFromFile(const std::string& path) {
    MapData map;
    std::string bytes;
    if (!ReadWholeFile(path, bytes)) return map;

    auto parsed = kvrec::KeyValueRecord::parse(bytes);
    if (!parsed) return map;

    std::string schema;
    if (parsed->get("schema", schema) && schema != "apex.map") return map;

    // 只认当前格式：v3 的"断面折线 + 逐折点引用"在运行时已经不存在，半懂地读
    // 进来只会得到一条静默错误的赛道（墙横穿路面、发车线折痕）。宁可拒绝并
    // 告诉作者跑 `mapconv --upgrade`（docs/track-v4.md §5）。
    std::uint64_t version = 0;
    if (!parsed->get("format_version", version)) {
        std::fprintf(stderr, "map_io: '%s' 没有 format_version，不是 apex.map 文件\n",
                     path.c_str());
        return MapData{};
    }
    if (version != kMapFormatVersion) {
        std::fprintf(stderr,
                     "map_io: '%s' 是 format_version=%llu，本引擎只读 %llu。"
                     "v3 作者源请先跑 `mapconv --upgrade <v3_csv_dir> <v4_csv_dir>`；"
                     "旧版 v4/v5 地图重新跑一次 mapconv 即可（v5→v6 多了走廊的 lap_line）\n",
                     path.c_str(), static_cast<unsigned long long>(version),
                     static_cast<unsigned long long>(kMapFormatVersion));
        return MapData{};
    }

    std::string name;
    if (parsed->get("name", name)) map.name = name;

    kvrec::KeyValueRecord terrain;
    if (parsed->get("terrain", terrain)) {
        std::vector<std::uint64_t> gx, gy, gz;
        if (terrain.get("grid_x", gx) && terrain.get("grid_z", gz) && terrain.get("grid_y", gy)) {
            map.gridX = UnpackFloats(gx);
            map.gridZ = UnpackFloats(gz);
            map.gridY = UnpackFloats(gy);
        }
    }

    // ---- v4 段：材质 / 带表 / 走廊（参数场）/ 墙要素 ----
    kvrec::KeyValueRecord materials;
    if (parsed->get("materials", materials)) {
        std::uint64_t count = 0;
        (void)materials.get("count", count);
        for (std::uint64_t i = 0; i < count; ++i) {
            kvrec::KeyValueRecord rec;
            if (!materials.get(std::to_string(i), rec)) break;
            Material m;
            (void)rec.get("id", m.id);
            std::uint64_t fric = 0, rest = 0, altp = 0, surf = 0;
            (void)rec.get("fric", fric);
            (void)rec.get("rest", rest);
            (void)rec.get("altp", altp);
            (void)rec.get("surf", surf);
            m.friction = BitsFloat(fric);
            m.restitution = BitsFloat(rest);
            m.altPeriod = BitsFloat(altp);
            m.surface = static_cast<SurfaceClass>(surf);
            std::string blob;
            if (rec.get("col", blob)) {
                const std::vector<float> c = BlobToFloats(blob);
                for (size_t k = 0; k < 4 && k < c.size(); ++k) m.color[k] = c[k];
            }
            if (rec.get("alt", blob)) {
                const std::vector<float> c = BlobToFloats(blob);
                for (size_t k = 0; k < 4 && k < c.size(); ++k) m.altColor[k] = c[k];
            }
            map.materials.push_back(std::move(m));
        }
    }

    kvrec::KeyValueRecord bandsRec;
    if (parsed->get("bands", bandsRec)) {
        std::string blob;
        std::vector<std::uint32_t> kind, mat;
        if (bandsRec.get("kind", blob)) kind = BlobToU32s(blob);
        if (bandsRec.get("mat", blob)) mat = BlobToU32s(blob);
        for (size_t k = 0; k < kind.size(); ++k) {
            BandDef b;
            b.kind = static_cast<BandKind>(kind[k]);
            b.material = static_cast<int>(U32At(mat, k, 0));
            map.bands.push_back(b);
        }
    }

    kvrec::KeyValueRecord corridors;
    if (parsed->get("corridors", corridors)) {
        std::uint64_t count = 0;
        (void)corridors.get("count", count);
        for (std::uint64_t i = 0; i < count; ++i) {
            kvrec::KeyValueRecord rec;
            if (!corridors.get(std::to_string(i), rec)) break;
            Corridor c;
            (void)rec.get("name", c.name);
            std::uint64_t closed = 1, blend = 1, lapLineBits = 0;
            (void)rec.get("closed", closed);
            (void)rec.get("blend", blend);
            (void)rec.get("lap_line", lapLineBits);
            c.closed = closed != 0;
            c.terrainBlend = blend != 0;
            c.lapLine = BitsFloat(lapLineBits);
            std::string blob;
            std::vector<float> sx, sy, sz;
            if (rec.get("sx", blob)) sx = BlobToFloats(blob);
            if (rec.get("sy", blob)) sy = BlobToFloats(blob);
            if (rec.get("sz", blob)) sz = BlobToFloats(blob);
            c.points.reserve(sx.size());
            for (size_t k = 0; k < sx.size(); ++k) {
                CorridorPoint p;
                p.position = {sx[k], k < sy.size() ? sy[k] : 0.f, k < sz.size() ? sz[k] : 0.f};
                c.points.push_back(p);
            }
            std::vector<float> profU, profP;
            if (rec.get("prof_u", blob)) profU = BlobToFloats(blob);
            if (rec.get("prof_p", blob)) profP = BlobToFloats(blob);
            for (size_t k = 0; k < profU.size(); ++k) {
                const size_t base = k * static_cast<size_t>(kProfileParamCount);
                if (base + kProfileParamCount > profP.size()) break;
                ProfileKey key;
                key.u = profU[k];
                std::memcpy(&key.params, profP.data() + base, sizeof(ProfileParams));
                key.params = LegacySides(key.params);
                c.profile.push_back(key);
            }
            kvrec::KeyValueRecord zones;
            if (rec.get("zones", zones)) {
                std::vector<std::uint32_t> kind, zoneMaterials;
                std::vector<float> zs, ze;
                std::string zb;
                const bool hasMaterials = zones.get("material", zb);
                if (hasMaterials) zoneMaterials = BlobToU32s(zb);
                if (zones.get("kind", zb)) kind = BlobToU32s(zb);
                if (zones.get("start", zb)) zs = BlobToFloats(zb);
                if (zones.get("end", zb)) ze = BlobToFloats(zb);
                if (zs.empty() || kind.size() != zs.size() || ze.size() != zs.size() ||
                    (hasMaterials && zoneMaterials.size() != zs.size())) {
                    std::fprintf(stderr, "map: missing or inconsistent zone arrays\n");
                    return MapData{};
                }
                for (size_t k = 0; k < zs.size(); ++k) {
                    Zone z;
                    if (kind[k] > static_cast<std::uint32_t>(ZoneKind::RunoffRight) ||
                        !(zs[k] >= 0 && zs[k] < ze[k] && ze[k] <= 1)) {
                        std::fprintf(stderr, "map: invalid zone kind or range\n");
                        return MapData{};
                    }
                    z.kind = LegacySides(static_cast<ZoneKind>(kind[k]));
                    if (z.kind == ZoneKind::RunoffLeft || z.kind == ZoneKind::RunoffRight) {
                        const auto id = U32At(zoneMaterials, k, 0);
                        if (!id || id > MaterialTable(map).size()) {
                            std::fprintf(stderr, "map: invalid runoff material index\n");
                            return MapData{};
                        }
                        z.material = static_cast<int>(id) - 1;
                    }
                    z.startFrac = zs[k];
                    z.endFrac = ze[k];
                    c.zones.push_back(z);
                }
            }
            map.corridors.push_back(std::move(c));
        }
    }

    kvrec::KeyValueRecord walls;
    if (parsed->get("walls", walls)) {
        std::string blob;
        std::vector<std::uint32_t> corridor, side, material;
        std::vector<float> u0, u1, offset, offsetEnd, height, thickness;
        if (walls.get("corridor", blob)) corridor = BlobToU32s(blob);
        if (walls.get("u0", blob)) u0 = BlobToFloats(blob);
        if (walls.get("u1", blob)) u1 = BlobToFloats(blob);
        if (walls.get("side", blob)) side = BlobToU32s(blob);
        if (walls.get("offset", blob)) offset = BlobToFloats(blob);
        if (walls.get("offsetEnd", blob)) offsetEnd = BlobToFloats(blob);
        if (walls.get("height", blob)) height = BlobToFloats(blob);
        if (walls.get("thickness", blob)) thickness = BlobToFloats(blob);
        if (walls.get("material", blob)) material = BlobToU32s(blob);
        for (size_t k = 0; k < u0.size(); ++k) {
            WallSegment w;
            w.corridor = static_cast<int>(U32At(corridor, k, 0));
            w.u0 = u0[k];
            w.u1 = k < u1.size() ? u1[k] : u0[k];
            w.side = LegacySides(static_cast<WallSide>(U32At(side, k, 0)));
            w.offset = k < offset.size() ? offset[k] : 0.f;
            // 旧文件没有这一列：offsetEnd = offset（常数护栏），行为不变。
            w.offsetEnd = k < offsetEnd.size() ? offsetEnd[k] : w.offset;
            w.height = k < height.size() ? height[k] : 1.1f;
            w.thickness = k < thickness.size() ? thickness[k] : 0.6f;
            w.material = static_cast<int>(U32At(material, k, 0));
            map.walls.push_back(w);
        }
    }

    kvrec::KeyValueRecord markings;
    if (parsed->get("markings", markings)) {
        std::string blob;
        std::vector<std::uint32_t> corridor, kind, material, material2;
        std::vector<float> u0, u1, lateral0, lateral1;
        if (markings.get("corridor", blob)) corridor = BlobToU32s(blob);
        if (markings.get("u0", blob)) u0 = BlobToFloats(blob);
        if (markings.get("u1", blob)) u1 = BlobToFloats(blob);
        if (markings.get("kind", blob)) kind = BlobToU32s(blob);
        if (markings.get("lateral0", blob)) lateral0 = BlobToFloats(blob);
        if (markings.get("lateral1", blob)) lateral1 = BlobToFloats(blob);
        if (markings.get("material", blob)) material = BlobToU32s(blob);
        if (markings.get("material2", blob)) material2 = BlobToU32s(blob);
        for (size_t k = 0; k < u0.size(); ++k) {
            MarkingSegment m;
            m.corridor = static_cast<int>(U32At(corridor, k, 0));
            m.u0 = u0[k];
            m.u1 = k < u1.size() ? u1[k] : u0[k];
            m.kind = static_cast<MarkingKind>(U32At(kind, k, 0));
            m.lateral0 = k < lateral0.size() ? lateral0[k] : 0.f;
            m.lateral1 = k < lateral1.size() ? lateral1[k] : 0.f;
            m.material = static_cast<int>(U32At(material, k, 0));
            const std::uint32_t m2 = U32At(material2, k, 0xFFFFFFFFu);
            m.material2 = m2 == 0xFFFFFFFFu ? -1 : static_cast<int>(m2);
            map.markings.push_back(m);
        }
    }

    kvrec::KeyValueRecord propProtos;
    if (parsed->get("prop_protos", propProtos)) {
        for (size_t i = 0;; ++i) {
            kvrec::KeyValueRecord rec;
            if (!propProtos.get(std::to_string(i), rec)) break;
            PropProto p;
            (void)rec.get("name", p.name);
            std::uint64_t builtin = 0;
            (void)rec.get("builtin", builtin);
            p.builtin = builtin == 0 ? -1 : static_cast<int>(builtin) - 1;
            std::string blob;
            if (rec.get("pos", blob)) p.positions = BlobToFloats(blob);
            if (rec.get("nrm", blob)) p.normals = BlobToFloats(blob);
            if (rec.get("uv", blob)) p.uvs = BlobToFloats(blob);
            if (rec.get("col", blob)) p.colors.assign(blob.begin(), blob.end());
            if (rec.get("idx", blob)) p.indices = BlobToU32s(blob);
            if (rec.get("tex", blob)) p.textureBytes.assign(blob.begin(), blob.end());
            if (rec.get("nor", blob)) p.normalBytes.assign(blob.begin(),blob.end());
            if (rec.get("arm", blob)) p.armBytes.assign(blob.begin(),blob.end());
            if (rec.get("box", blob)) {
                const std::vector<float> box = BlobToFloats(blob);
                for (size_t k = 0; k + 5 < box.size(); k += 6) {
                    BoxCollider c;
                    c.center = {box[k + 0], box[k + 1], box[k + 2]};
                    c.halfExtents = {box[k + 3], box[k + 4], box[k + 5]};
                    p.colliders.push_back(c);
                }
            }
            map.propProtos.push_back(std::move(p));
        }
    }

    kvrec::KeyValueRecord props;
    if (parsed->get("props", props)) {
        std::string blob;
        std::vector<std::uint32_t> proto;
        std::vector<float> px, py, pz, yaw, scl;
        if (props.get("proto", blob)) proto = BlobToU32s(blob);
        if (props.get("x", blob)) px = BlobToFloats(blob);
        if (props.get("y", blob)) py = BlobToFloats(blob);
        if (props.get("z", blob)) pz = BlobToFloats(blob);
        if (props.get("yaw", blob)) yaw = BlobToFloats(blob);
        if (props.get("scale", blob)) scl = BlobToFloats(blob);
        for (size_t k = 0; k < px.size(); ++k) {
            PropInstance p;
            p.proto = static_cast<int>(U32At(proto, k, 0));
            p.position = {px[k], k < py.size() ? py[k] : 0.f, k < pz.size() ? pz[k] : 0.f};
            p.yawDeg = k < yaw.size() ? yaw[k] : 0.f;
            p.scale = k < scl.size() ? scl[k] : 1.f;
            map.props.push_back(p);
        }
    }

    kvrec::KeyValueRecord envRec;
    if (parsed->get("environment", envRec)) {
        Environment e;
        std::string blob;
        std::uint64_t fogDensity = 0, sunIntensity = 0;
        (void)envRec.get("fog_density", fogDensity);
        (void)envRec.get("sun_intensity", sunIntensity);
        e.fogDensity = BitsFloat(fogDensity);
        e.sunIntensity = BitsFloat(sunIntensity);
        auto read3 = [&](const char* key, float out[3]) {
            std::string b;
            if (!envRec.get(key, b)) return;
            const std::vector<float> v = BlobToFloats(b);
            for (size_t k = 0; k < 3 && k < v.size(); ++k) out[k] = v[k];
        };
        read3("sky_top", e.skyTop);
        read3("sky_bottom", e.skyBottom);
        read3("fog", e.fogColor);
        read3("sun_dir", e.sunDir);
        read3("ambient", e.ambient);
        map.environment = e;
        map.hasEnvironment = true;
    }

    map.ok = !map.corridors.empty() && map.corridors.front().points.size() >= 3;
    return map;
}

bool SaveMapData(const std::string& mapsRoot, const std::string& name, const MapData& map) {
    return SaveMapToFile(MapFilePath(mapsRoot, name), map);
}

MapData LoadMapData(const std::string& mapsRoot, const std::string& name) {
    return LoadMapFromFile(MapFilePath(mapsRoot, name));
}

std::vector<std::string> ListMaps(const std::string& mapsRoot) {
    std::vector<std::string> out;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(mapsRoot, ec)) {
        if (!entry.is_regular_file()) continue;
        if (entry.path().extension() != ".rushmap") continue;
        out.push_back(entry.path().stem().string());
    }
    std::sort(out.begin(), out.end());
    return out;
}

}  // namespace apex
