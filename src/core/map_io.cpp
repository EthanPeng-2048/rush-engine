module;
#include <algorithm>
#include <cmath>
#include <cstdint>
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

constexpr std::uint64_t kMapFormatVersion = 3;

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
    // v3 地图以 corridors[0] 为准；v2 中线镜像在迁移期仍需可写（§10）。
    if (map.centerline.size() < 3 &&
        (map.corridors.empty() || map.corridors[0].samples.size() < 3)) {
        return false;
    }

    kvrec::KeyValueRecord root;
    root.set("format_version", kMapFormatVersion);
    root.set("schema", std::string("apex.map"));
    root.set("name", map.name);

    {
        kvrec::KeyValueRecord cl;
        const size_t n = map.centerline.size();
        cl.set("count", static_cast<std::uint64_t>(n));
        std::vector<std::uint64_t> xs, ys, zs, widths, gl, vl, gr, vr;
        xs.reserve(n);
        ys.reserve(n);
        zs.reserve(n);
        widths.reserve(n);
        gl.reserve(n);
        vl.reserve(n);
        gr.reserve(n);
        vr.reserve(n);
        for (const MapData::WayPoint& w : map.centerline) {
            xs.push_back(FloatBits(w.position.x));
            ys.push_back(FloatBits(w.position.y));
            zs.push_back(FloatBits(w.position.z));
            widths.push_back(FloatBits(w.width));
            gl.push_back(FloatBits(w.grassLeft));
            vl.push_back(FloatBits(w.gravelLeft));
            gr.push_back(FloatBits(w.grassRight));
            vr.push_back(FloatBits(w.gravelRight));
        }
        cl.set("x", xs);
        cl.set("y", ys);
        cl.set("z", zs);
        cl.set("width", widths);
        cl.set("grass_left", gl);
        cl.set("gravel_left", vl);
        cl.set("grass_right", gr);
        cl.set("gravel_right", vr);
        root.set("centerline", cl);
    }

    if (!map.gridX.empty() && !map.gridZ.empty() && !map.gridY.empty()) {
        kvrec::KeyValueRecord terrain;
        terrain.set("grid_x", PackFloats(map.gridX));
        terrain.set("grid_z", PackFloats(map.gridZ));
        terrain.set("grid_y", PackFloats(map.gridY));
        root.set("terrain", terrain);
    }

    if (!map.decor.empty()) {
        kvrec::KeyValueRecord decor;
        const size_t n = map.decor.size();
        std::vector<std::uint64_t> types, xs, ys, zs, scales;
        types.reserve(n);
        xs.reserve(n);
        ys.reserve(n);
        zs.reserve(n);
        scales.reserve(n);
        for (const MapData::Decor& d : map.decor) {
            types.push_back(static_cast<std::uint64_t>(d.type));
            xs.push_back(FloatBits(d.position.x));
            ys.push_back(FloatBits(d.position.y));
            zs.push_back(FloatBits(d.position.z));
            scales.push_back(FloatBits(d.scale));
        }
        decor.set("type", types);
        decor.set("x", xs);
        decor.set("y", ys);
        decor.set("z", zs);
        decor.set("scale", scales);
        root.set("decor", decor);
    }

    if (!map.buildingProtos.empty()) {
        kvrec::KeyValueRecord protos;
        for (size_t i = 0; i < map.buildingProtos.size(); ++i) {
            const MapData::BuildingProto& p = map.buildingProtos[i];
            kvrec::KeyValueRecord proto;
            proto.set("name", p.name);
            proto.set("pos", BlobFromFloats(p.positions));
            proto.set("nrm", BlobFromFloats(p.normals));
            if (!p.uvs.empty()) proto.set("uv", BlobFromFloats(p.uvs));
            if (!p.colors.empty()) {
                proto.set("col", std::string(p.colors.begin(), p.colors.end()));
            }
            proto.set("idx", BlobFromU32s(p.indices));
            if (!p.textureBytes.empty()) {
                proto.set("tex", std::string(p.textureBytes.begin(), p.textureBytes.end()));
            }
            if (!p.colliders.empty()) {
                std::vector<std::uint64_t> cx, cy, cz, hx, hy, hz;
                cx.reserve(p.colliders.size());
                cy.reserve(p.colliders.size());
                cz.reserve(p.colliders.size());
                hx.reserve(p.colliders.size());
                hy.reserve(p.colliders.size());
                hz.reserve(p.colliders.size());
                for (const MapData::BuildingProto::Collider& c : p.colliders) {
                    cx.push_back(FloatBits(c.center.x));
                    cy.push_back(FloatBits(c.center.y));
                    cz.push_back(FloatBits(c.center.z));
                    hx.push_back(FloatBits(c.halfExtents.x));
                    hy.push_back(FloatBits(c.halfExtents.y));
                    hz.push_back(FloatBits(c.halfExtents.z));
                }
                proto.set("col_cx", cx);
                proto.set("col_cy", cy);
                proto.set("col_cz", cz);
                proto.set("col_hx", hx);
                proto.set("col_hy", hy);
                proto.set("col_hz", hz);
            }
            protos.set(std::to_string(i), proto);
        }
        root.set("building_protos", protos);
    }

    if (!map.buildings.empty()) {
        kvrec::KeyValueRecord buildings;
        const size_t n = map.buildings.size();
        std::vector<std::uint64_t> protos, xs, ys, zs, yaws, scales;
        protos.reserve(n);
        xs.reserve(n);
        ys.reserve(n);
        zs.reserve(n);
        yaws.reserve(n);
        scales.reserve(n);
        for (const MapData::BuildingInstance& b : map.buildings) {
            protos.push_back(static_cast<std::uint64_t>(b.proto));
            xs.push_back(FloatBits(b.position.x));
            ys.push_back(FloatBits(b.position.y));
            zs.push_back(FloatBits(b.position.z));
            yaws.push_back(FloatBits(b.yawDeg));
            scales.push_back(FloatBits(b.scale));
        }
        buildings.set("proto", protos);
        buildings.set("x", xs);
        buildings.set("y", ys);
        buildings.set("z", zs);
        buildings.set("yaw", yaws);
        buildings.set("scale", scales);
        root.set("buildings", buildings);
    }

    if (!map.drsZones.empty()) {
        kvrec::KeyValueRecord zones;
        std::vector<std::uint64_t> starts, ends;
        starts.reserve(map.drsZones.size());
        ends.reserve(map.drsZones.size());
        for (const MapData::DrsZone& z : map.drsZones) {
            starts.push_back(FloatBits(z.start));
            ends.push_back(FloatBits(z.end));
        }
        zones.set("drs_start", starts);
        zones.set("drs_end", ends);
        root.set("zones", zones);
    }

    // ---- v3：材质 / 剖面 / 走廊 / 标线 / props / 环境（docs/track-v3.md §3）----
    // 数字列一律走 4 字节 blob（Str 字段），与建筑网格 payload 同一套约定：
    // UIntArray 每个元素 8 字节，对整表浮点是纯浪费。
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

    if (!map.sections.empty()) {
        kvrec::KeyValueRecord sections;
        sections.set("count", static_cast<std::uint64_t>(map.sections.size()));
        for (size_t i = 0; i < map.sections.size(); ++i) {
            const CrossSection& s = map.sections[i];
            std::vector<float> lat, dh;
            std::vector<std::uint32_t> mat;
            lat.reserve(s.points.size());
            dh.reserve(s.points.size());
            mat.reserve(s.points.size());
            for (const ProfilePoint& p : s.points) {
                lat.push_back(p.lateral);
                dh.push_back(p.dh);
                mat.push_back(static_cast<std::uint32_t>(p.material));
            }
            kvrec::KeyValueRecord rec;
            rec.set("name", s.name);
            rec.set("n", static_cast<std::uint64_t>(s.points.size()));
            rec.set("lat", BlobFromFloats(lat));
            rec.set("dh", BlobFromFloats(dh));
            rec.set("mat", BlobFromU32s(mat));
            sections.set(std::to_string(i), rec);
        }
        root.set("sections", sections);
    }

    if (!map.corridors.empty()) {
        kvrec::KeyValueRecord corridors;
        corridors.set("count", static_cast<std::uint64_t>(map.corridors.size()));
        for (size_t i = 0; i < map.corridors.size(); ++i) {
            const Corridor& c = map.corridors[i];
            std::vector<float> sx, sy, sz;
            std::vector<std::uint32_t> sect;
            sx.reserve(c.samples.size());
            sy.reserve(c.samples.size());
            sz.reserve(c.samples.size());
            sect.reserve(c.samples.size());
            for (const CorridorSample& s : c.samples) {
                sx.push_back(s.position.x);
                sy.push_back(s.position.y);
                sz.push_back(s.position.z);
                sect.push_back(static_cast<std::uint32_t>(s.section));
            }
            kvrec::KeyValueRecord rec;
            rec.set("name", c.name);
            rec.set("closed", static_cast<std::uint64_t>(c.closed ? 1 : 0));
            rec.set("blend", static_cast<std::uint64_t>(c.terrainBlend ? 1 : 0));
            rec.set("n", static_cast<std::uint64_t>(c.samples.size()));
            rec.set("sx", BlobFromFloats(sx));
            rec.set("sy", BlobFromFloats(sy));
            rec.set("sz", BlobFromFloats(sz));
            rec.set("sect", BlobFromU32s(sect));
            if (!c.zones.empty()) {
                std::vector<std::uint32_t> kind;
                std::vector<float> zs, ze;
                kind.reserve(c.zones.size());
                zs.reserve(c.zones.size());
                ze.reserve(c.zones.size());
                for (const Zone& z : c.zones) {
                    kind.push_back(static_cast<std::uint32_t>(z.kind));
                    zs.push_back(z.startFrac);
                    ze.push_back(z.endFrac);
                }
                kvrec::KeyValueRecord zones;
                zones.set("kind", BlobFromU32s(kind));
                zones.set("start", BlobFromFloats(zs));
                zones.set("end", BlobFromFloats(ze));
                rec.set("zones", zones);
            }
            corridors.set(std::to_string(i), rec);
        }
        root.set("corridors", corridors);
    }

    if (!map.markings.empty()) {
        std::vector<std::uint32_t> kind;
        std::vector<float> start, end, p0, p1;
        kind.reserve(map.markings.size());
        for (const Marking& m : map.markings) {
            kind.push_back(static_cast<std::uint32_t>(m.kind));
            start.push_back(m.startFrac);
            end.push_back(m.endFrac);
            p0.push_back(m.param0);
            p1.push_back(m.param1);
        }
        kvrec::KeyValueRecord markings;
        markings.set("kind", BlobFromU32s(kind));
        markings.set("start", BlobFromFloats(start));
        markings.set("end", BlobFromFloats(end));
        markings.set("p0", BlobFromFloats(p0));
        markings.set("p1", BlobFromFloats(p1));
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

    // A newer writer may have rearranged sections; loading it half-way would
    // produce a silently wrong track, so refuse instead.
    std::uint64_t version = 0;
    if (parsed->get("format_version", version) && version > kMapFormatVersion) return map;

    std::string name;
    if (parsed->get("name", name)) map.name = name;

    auto at = [](const std::vector<std::uint64_t>& a, size_t i, float fallback) {
        return i < a.size() ? BitsFloat(a[i]) : fallback;
    };

    // v2 中线镜像：v3 地图没有这一段，缺段不能当损坏（§10 迁移期保留读路径）。
    kvrec::KeyValueRecord cl;
    std::vector<std::uint64_t> xs, ys, zs, widths, gl, vl, gr, vr;
    if (parsed->get("centerline", cl) && cl.get("x", xs) && cl.get("y", ys) &&
        cl.get("z", zs)) {
        (void)cl.get("width", widths);
        (void)cl.get("grass_left", gl);
        (void)cl.get("gravel_left", vl);
        (void)cl.get("grass_right", gr);
        (void)cl.get("gravel_right", vr);

        const size_t n = xs.size();
        if (n >= 3 && ys.size() == n && zs.size() == n) {
            map.centerline.reserve(n);
            for (size_t i = 0; i < n; ++i) {
                MapData::WayPoint w;
                w.position = {BitsFloat(xs[i]), BitsFloat(ys[i]), BitsFloat(zs[i])};
                w.width = at(widths, i, 12.f);
                w.grassLeft = at(gl, i, 0.f);
                w.gravelLeft = at(vl, i, 0.f);
                w.grassRight = at(gr, i, 0.f);
                w.gravelRight = at(vr, i, 0.f);
                map.centerline.push_back(w);
            }
        }
    }

    kvrec::KeyValueRecord terrain;
    if (parsed->get("terrain", terrain)) {
        std::vector<std::uint64_t> gx, gy, gz;
        if (terrain.get("grid_x", gx) && terrain.get("grid_z", gz) && terrain.get("grid_y", gy)) {
            map.gridX = UnpackFloats(gx);
            map.gridZ = UnpackFloats(gz);
            map.gridY = UnpackFloats(gy);
        }
    }

    kvrec::KeyValueRecord decor;
    if (parsed->get("decor", decor)) {
        std::vector<std::uint64_t> types, dx, dy, dz, scales;
        if (decor.get("type", types) && decor.get("x", dx) && decor.get("y", dy) &&
            decor.get("z", dz)) {
            (void)decor.get("scale", scales);
            const size_t dn = dx.size();
            map.decor.reserve(dn);
            for (size_t i = 0; i < dn; ++i) {
                MapData::Decor d;
                d.type = i < types.size() ? static_cast<int>(types[i]) : 0;
                d.position = {BitsFloat(dx[i]), BitsFloat(dy[i]), BitsFloat(dz[i])};
                d.scale = at(scales, i, 1.f);
                map.decor.push_back(d);
            }
        }
    }

    kvrec::KeyValueRecord protos;
    if (parsed->get("building_protos", protos)) {
        for (size_t i = 0;; ++i) {
            kvrec::KeyValueRecord proto;
            if (!protos.get(std::to_string(i), proto)) break;
            MapData::BuildingProto p;
            (void)proto.get("name", p.name);
            std::string blob;
            if (proto.get("pos", blob)) p.positions = BlobToFloats(blob);
            if (proto.get("nrm", blob)) p.normals = BlobToFloats(blob);
            if (proto.get("uv", blob)) p.uvs = BlobToFloats(blob);
            if (proto.get("col", blob)) p.colors.assign(blob.begin(), blob.end());
            if (proto.get("idx", blob)) p.indices = BlobToU32s(blob);
            if (proto.get("tex", blob)) p.textureBytes.assign(blob.begin(), blob.end());
            std::vector<std::uint64_t> cx, cy, cz, hx, hy, hz;
            if (proto.get("col_cx", cx)) {
                (void)proto.get("col_cy", cy);
                (void)proto.get("col_cz", cz);
                (void)proto.get("col_hx", hx);
                (void)proto.get("col_hy", hy);
                (void)proto.get("col_hz", hz);
                const size_t cn =
                    std::min({cx.size(), cy.size(), cz.size(), hx.size(), hy.size(), hz.size()});
                p.colliders.reserve(cn);
                for (size_t k = 0; k < cn; ++k) {
                    MapData::BuildingProto::Collider c;
                    c.center = {BitsFloat(cx[k]), BitsFloat(cy[k]), BitsFloat(cz[k])};
                    c.halfExtents = {BitsFloat(hx[k]), BitsFloat(hy[k]), BitsFloat(hz[k])};
                    p.colliders.push_back(c);
                }
            }
            map.buildingProtos.push_back(std::move(p));
        }
    }

    kvrec::KeyValueRecord buildings;
    if (parsed->get("buildings", buildings)) {
        std::vector<std::uint64_t> bprotos, bx, by, bz, yaws, scales;
        if (buildings.get("proto", bprotos) && buildings.get("x", bx) && buildings.get("y", by) &&
            buildings.get("z", bz)) {
            (void)buildings.get("yaw", yaws);
            (void)buildings.get("scale", scales);
            const size_t bn = std::min({bprotos.size(), bx.size(), by.size(), bz.size()});
            map.buildings.reserve(bn);
            for (size_t i = 0; i < bn; ++i) {
                MapData::BuildingInstance b;
                b.proto = static_cast<int>(bprotos[i]);
                b.position = {BitsFloat(bx[i]), BitsFloat(by[i]), BitsFloat(bz[i])};
                b.yawDeg = at(yaws, i, 0.f);
                b.scale = at(scales, i, 1.f);
                map.buildings.push_back(b);
            }
        }
    }

    kvrec::KeyValueRecord zones;
    if (parsed->get("zones", zones)) {
        std::vector<std::uint64_t> starts, ends;
        if (zones.get("drs_start", starts) && zones.get("drs_end", ends)) {
            const size_t zn = std::min(starts.size(), ends.size());
            map.drsZones.reserve(zn);
            for (size_t i = 0; i < zn; ++i) {
                MapData::DrsZone z;
                z.start = BitsFloat(starts[i]);
                z.end = BitsFloat(ends[i]);
                if (z.end > z.start) map.drsZones.push_back(z);
            }
        }
    }

    // ---- v3 段（缺段即空，v2 文件照旧可读）----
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

    kvrec::KeyValueRecord sections;
    if (parsed->get("sections", sections)) {
        std::uint64_t count = 0;
        (void)sections.get("count", count);
        for (std::uint64_t i = 0; i < count; ++i) {
            kvrec::KeyValueRecord rec;
            if (!sections.get(std::to_string(i), rec)) break;
            CrossSection s;
            (void)rec.get("name", s.name);
            std::string blob;
            std::vector<float> lat, dh;
            std::vector<std::uint32_t> mat;
            if (rec.get("lat", blob)) lat = BlobToFloats(blob);
            if (rec.get("dh", blob)) dh = BlobToFloats(blob);
            if (rec.get("mat", blob)) mat = BlobToU32s(blob);
            s.points.reserve(lat.size());
            for (size_t k = 0; k < lat.size(); ++k) {
                ProfilePoint p;
                p.lateral = lat[k];
                p.dh = k < dh.size() ? dh[k] : 0.f;
                p.material = static_cast<int>(U32At(mat, k, 0));
                s.points.push_back(p);
            }
            map.sections.push_back(std::move(s));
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
            std::uint64_t closed = 1, blend = 1;
            (void)rec.get("closed", closed);
            (void)rec.get("blend", blend);
            c.closed = closed != 0;
            c.terrainBlend = blend != 0;
            std::string blob;
            std::vector<float> sx, sy, sz;
            std::vector<std::uint32_t> sect;
            if (rec.get("sx", blob)) sx = BlobToFloats(blob);
            if (rec.get("sy", blob)) sy = BlobToFloats(blob);
            if (rec.get("sz", blob)) sz = BlobToFloats(blob);
            if (rec.get("sect", blob)) sect = BlobToU32s(blob);
            c.samples.reserve(sx.size());
            for (size_t k = 0; k < sx.size(); ++k) {
                CorridorSample s;
                s.position = {sx[k], k < sy.size() ? sy[k] : 0.f, k < sz.size() ? sz[k] : 0.f};
                s.section = static_cast<int>(U32At(sect, k, 0));
                c.samples.push_back(s);
            }
            kvrec::KeyValueRecord zones;
            if (rec.get("zones", zones)) {
                std::vector<std::uint32_t> kind;
                std::vector<float> zs, ze;
                std::string zb;
                if (zones.get("kind", zb)) kind = BlobToU32s(zb);
                if (zones.get("start", zb)) zs = BlobToFloats(zb);
                if (zones.get("end", zb)) ze = BlobToFloats(zb);
                for (size_t k = 0; k < zs.size(); ++k) {
                    Zone z;
                    z.kind = static_cast<ZoneKind>(U32At(kind, k, 0));
                    z.startFrac = zs[k];
                    z.endFrac = k < ze.size() ? ze[k] : zs[k];
                    c.zones.push_back(z);
                }
            }
            map.corridors.push_back(std::move(c));
        }
    }

    kvrec::KeyValueRecord markings;
    if (parsed->get("markings", markings)) {
        std::string blob;
        std::vector<std::uint32_t> kind;
        std::vector<float> start, end, p0, p1;
        if (markings.get("kind", blob)) kind = BlobToU32s(blob);
        if (markings.get("start", blob)) start = BlobToFloats(blob);
        if (markings.get("end", blob)) end = BlobToFloats(blob);
        if (markings.get("p0", blob)) p0 = BlobToFloats(blob);
        if (markings.get("p1", blob)) p1 = BlobToFloats(blob);
        for (size_t k = 0; k < start.size(); ++k) {
            Marking m;
            m.kind = static_cast<MarkingKind>(U32At(kind, k, 0));
            m.startFrac = start[k];
            m.endFrac = k < end.size() ? end[k] : start[k];
            m.param0 = k < p0.size() ? p0[k] : 0.f;
            m.param1 = k < p1.size() ? p1[k] : 0.f;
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

    map.ok = map.centerline.size() >= 3 ||
             (!map.corridors.empty() && map.corridors[0].samples.size() >= 3);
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
