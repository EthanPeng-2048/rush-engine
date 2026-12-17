module;
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

module rush.engine.core;

// CSV authoring import for tools/mapconv. Runtime game path uses LoadMapData
// (.rushmap) only — this file exists so the converter can share MapData.
//
// Two author layouts are accepted:
//   v3 (docs/track-v3.md §9.1)  track.csv rows `x, z, y, profile[, corridor]`
//                               + sections/materials/markings/props/zones/
//                                 environment
//   v2 (legacy, read-only)      track.csv rows `x, z, y, width, grass_l,
//                               gravel_l, grass_r, gravel_r` + decor/buildings
// v2 stays readable so `mapconv --upgrade` can migrate an existing source tree
// and so the v2 runtime mirror keeps working until the L2 switch.

namespace apex {

namespace {

std::vector<std::string> SplitCsv(const std::string& line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) {
        const size_t b = field.find_first_not_of(" \t\r\n");
        const size_t e = field.find_last_not_of(" \t\r\n");
        out.push_back(b == std::string::npos ? "" : field.substr(b, e - b + 1));
    }
    return out;
}

bool IsCommentOrEmpty(const std::string& line) {
    for (char c : line) {
        if (c == '#') return true;
        if (c != ' ' && c != '\t' && c != '\r' && c != '\n') return false;
    }
    return true;
}

std::string Lower(const std::string& s) {
    std::string out = s;
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

// Author columns are numbers; a profile name in that slot is the v3 marker.
bool IsNumber(const std::string& s) {
    if (s.empty()) return false;
    char* end = nullptr;
    std::strtof(s.c_str(), &end);
    return end != nullptr && *end == '\0';
}

bool Fail(const std::string& msg) {
    std::fprintf(stderr, "map_csv: %s\n", msg.c_str());
    return false;
}

SurfaceClass ParseSurface(const std::string& name) {
    const std::string n = Lower(name);
    if (n == "grass") return SurfaceClass::Grass;
    if (n == "gravel") return SurfaceClass::Gravel;
    if (n == "wall") return SurfaceClass::Wall;
    if (n == "none") return SurfaceClass::None;
    return SurfaceClass::Road;
}

// 材质表落地：内置缺省表打底，materials.csv 按 id 覆盖/追加。返回的索引即
// 剖面里写的 material 值（id 解析成下标只发生在这里）。
struct MaterialTableBuilder {
    std::vector<Material> table = DefaultMaterials();
    bool materialized = false;

    int IndexOf(const std::string& id) const {
        for (size_t i = 0; i < table.size(); ++i) {
            if (table[i].id == id) return static_cast<int>(i);
        }
        return -1;
    }

    bool Load(const std::filesystem::path& path) {
        std::ifstream in(path);
        if (!in) return true;  // 可选文件
        materialized = true;
        std::string line;
        while (std::getline(in, line)) {
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 7) continue;
            Material m;
            m.id = f[0];
            m.friction = std::stof(f[1]);
            m.restitution = std::stof(f[2]);
            m.color[0] = std::stof(f[3]);
            m.color[1] = std::stof(f[4]);
            m.color[2] = std::stof(f[5]);
            m.color[3] = std::stof(f[6]);
            for (int k = 0; k < 4; ++k) m.altColor[k] = m.color[k];
            if (f.size() >= 12) {
                m.altPeriod = std::stof(f[7]);
                for (int k = 0; k < 4; ++k) m.altColor[k] = std::stof(f[8 + k]);
            }
            if (f.size() >= 13) m.surface = ParseSurface(f[12]);
            const int existing = IndexOf(m.id);
            if (existing >= 0) {
                table[static_cast<size_t>(existing)] = std::move(m);
            } else {
                table.push_back(std::move(m));
            }
        }
        return true;
    }
};

// 主赛道折线（v3 corridor 优先，v2 中线兜底）：只用于放置物的距离提示。
std::vector<Vec3> CenterlinePoints(const MapData& map) {
    std::vector<Vec3> out;
    if (!map.corridors.empty()) {
        out.reserve(map.corridors.front().samples.size());
        for (const CorridorSample& s : map.corridors.front().samples) out.push_back(s.position);
    } else {
        out.reserve(map.centerline.size());
        for (const MapData::WayPoint& w : map.centerline) out.push_back(w.position);
    }
    return out;
}

}  // namespace

MapData LoadMapFromCsvDir(const std::string& dir) {
    MapData map;
    const std::filesystem::path root(dir);
    map.name = root.filename().string();

    // ---- materials.csv（v3，可选）----
    MaterialTableBuilder matBuilder;
    if (!matBuilder.Load(root / "materials.csv")) return MapData{};

    // ---- sections.csv（v3，可选但 v3 地图必需）----
    std::map<std::string, int> sectionIndex;
    {
        std::ifstream in(root / "sections.csv");
        if (in) {
            std::string current;
            std::string line;
            while (std::getline(in, line)) {
                if (IsCommentOrEmpty(line)) continue;
                const std::vector<std::string> f = SplitCsv(line);
                if (f.size() < 4) continue;
                if (f[0] != current) {
                    // 同名剖面必须连续出现，否则重名会被静默拆成两个剖面。
                    if (sectionIndex.count(f[0])) {
                        Fail("sections.csv: 剖面 '" + f[0] + "' 的行不连续");
                        return MapData{};
                    }
                    CrossSection s;
                    s.name = f[0];
                    sectionIndex[f[0]] = static_cast<int>(map.sections.size());
                    map.sections.push_back(std::move(s));
                    current = f[0];
                }
                ProfilePoint p;
                p.lateral = std::stof(f[1]);
                p.dh = std::stof(f[2]);
                p.material = matBuilder.IndexOf(f[3]);
                if (p.material < 0) {
                    Fail("sections.csv: 未知材质 id '" + f[3] + "'");
                    return MapData{};
                }
                map.sections[static_cast<size_t>(sectionIndex[current])].points.push_back(p);
            }
        }
    }
    if (matBuilder.materialized) map.materials = matBuilder.table;

    // ---- track.csv（必需；v2 行 or v3 行）----
    bool hasV3Track = false;
    {
        std::ifstream in(root / "track.csv");
        if (!in) return MapData{};
        std::map<std::string, int> corridorIndex;
        std::string line;
        while (std::getline(in, line)) {
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 4) continue;

            if (f.size() >= 8 && IsNumber(f[3])) {
                // v2 row: width + 两侧 grass/gravel 缓冲
                MapData::WayPoint w;
                w.position = {std::stof(f[0]), std::stof(f[2]), std::stof(f[1])};
                w.width = std::stof(f[3]);
                w.grassLeft = std::stof(f[4]);
                w.gravelLeft = std::stof(f[5]);
                w.grassRight = std::stof(f[6]);
                w.gravelRight = std::stof(f[7]);
                map.centerline.push_back(w);
                continue;
            }

            // v3 row: x, z, y, profile[, corridor[, closed]]
            hasV3Track = true;
            if (map.sections.empty()) {
                Fail("track.csv: v3 行引用了剖面但目录里没有 sections.csv");
                return MapData{};
            }
            const std::string& profile = f[3];
            const auto secIt = sectionIndex.find(profile);
            if (secIt == sectionIndex.end()) {
                Fail("track.csv: 剖面 '" + profile + "' 未在 sections.csv 中定义");
                return MapData{};
            }
            const std::string corridorName = f.size() >= 5 && !f[4].empty() ? f[4] : "main";
            int ci = 0;
            const auto found = corridorIndex.find(corridorName);
            if (found == corridorIndex.end()) {
                Corridor c;
                c.name = corridorName;
                if (f.size() >= 6 && !f[5].empty()) c.closed = std::stof(f[5]) != 0.f;
                ci = static_cast<int>(map.corridors.size());
                corridorIndex[corridorName] = ci;
                map.corridors.push_back(std::move(c));
            } else {
                ci = found->second;
                // 行必须按走廊连续，否则样品顺序会乱掉。
                if (static_cast<size_t>(ci) != map.corridors.size() - 1) {
                    Fail("track.csv: 走廊 '" + corridorName + "' 的行不连续");
                    return MapData{};
                }
            }
            CorridorSample s;
            s.position = {std::stof(f[0]), std::stof(f[2]), std::stof(f[1])};
            s.section = secIt->second;
            map.corridors[static_cast<size_t>(ci)].samples.push_back(s);
        }
    }
    if (!hasV3Track && map.centerline.size() < 3) return MapData{};
    if (hasV3Track && !map.corridors.empty() && map.corridors.front().name != "main") {
        Fail("track.csv: corridors[0] 必须是主赛道（corridor 列留空或写 main）");
        return MapData{};
    }

    // ---- terrain.csv — optional height posts. ----
    {
        std::ifstream in(root / "terrain.csv");
        std::string line;
        std::vector<float> xs, zs, ys;
        while (std::getline(in, line)) {
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 3) continue;
            xs.push_back(std::stof(f[0]));
            zs.push_back(std::stof(f[1]));
            ys.push_back(std::stof(f[2]));
        }
        if (xs.size() >= 4) {
            map.gridX = xs;
            map.gridZ = zs;
            std::sort(map.gridX.begin(), map.gridX.end());
            map.gridX.erase(std::unique(map.gridX.begin(), map.gridX.end()), map.gridX.end());
            std::sort(map.gridZ.begin(), map.gridZ.end());
            map.gridZ.erase(std::unique(map.gridZ.begin(), map.gridZ.end()), map.gridZ.end());
            const size_t cols = map.gridX.size();
            map.gridY.assign(cols * map.gridZ.size(), 0.f);
            for (size_t r = 0; r < map.gridZ.size(); ++r) {
                for (size_t c = 0; c < cols; ++c) {
                    float best = 1e30f, bestY = 0.f;
                    for (size_t k = 0; k < xs.size(); ++k) {
                        const float d = std::fabs(xs[k] - map.gridX[c]) +
                                        std::fabs(zs[k] - map.gridZ[r]);
                        if (d < best) {
                            best = d;
                            bestY = ys[k];
                        }
                    }
                    map.gridY[r * cols + c] = bestY;
                }
            }
        }
    }

    // ---- decor.csv（v2，可选）----
    {
        std::ifstream in(root / "decor.csv");
        std::string line;
        while (std::getline(in, line)) {
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 5) continue;
            MapData::Decor d;
            d.type = (f[0] == "tree") ? 0 : 1;
            d.position = {std::stof(f[1]), std::stof(f[3]), std::stof(f[2])};
            d.scale = std::stof(f[4]);
            map.decor.push_back(d);
        }
    }

    // ---- buildings.csv（v2，可选）----
    // Columns: proto, x, z, y, yaw_deg, scale   (y = terrain-relative offset)
    // Prototypes live at buildings/<proto>.obj (+ optional .mtl/.png/
    // .colliders.csv) and are embedded into the map as mesh payloads.
    {
        std::ifstream in(root / "buildings.csv");
        if (in) {
            std::map<std::string, int> protoIndex;
            std::string line;
            while (std::getline(in, line)) {
                if (IsCommentOrEmpty(line)) continue;
                const std::vector<std::string> f = SplitCsv(line);
                if (f.size() < 6) continue;
                const std::string& protoName = f[0];
                auto found = protoIndex.find(protoName);
                if (found == protoIndex.end()) {
                    MapData::BuildingProto proto;
                    const std::filesystem::path objPath =
                        root / "buildings" / (protoName + ".obj");
                    if (!LoadBuildingProtoFromObj(objPath.string(), proto)) {
                        std::fprintf(stderr, "map_csv: missing/invalid building obj '%s'\n",
                                     objPath.string().c_str());
                        return MapData{};
                    }
                    found = protoIndex.emplace(protoName,
                                               static_cast<int>(map.buildingProtos.size()))
                                .first;
                    map.buildingProtos.push_back(std::move(proto));
                }
                MapData::BuildingInstance b;
                b.proto = found->second;
                b.position = {std::stof(f[1]), std::stof(f[3]), std::stof(f[2])};
                b.yawDeg = std::stof(f[4]);
                b.scale = std::stof(f[5]);
                map.buildings.push_back(b);
            }
        }
    }

    // ---- props.csv（v3，可选）----
    // Columns: proto, x, z, y, yaw_deg, scale. `tree` is the procedural
    // builtin; any other name loads props/<name>.obj as an embedded mesh.
    {
        std::ifstream in(root / "props.csv");
        if (in) {
            std::map<std::string, int> protoIndex;
            const std::vector<Vec3> polyline = CenterlinePoints(map);
            std::string line;
            while (std::getline(in, line)) {
                if (IsCommentOrEmpty(line)) continue;
                const std::vector<std::string> f = SplitCsv(line);
                if (f.size() < 6) continue;
                const std::string& protoName = f[0];
                auto found = protoIndex.find(protoName);
                if (found == protoIndex.end()) {
                    PropProto proto;
                    if (Lower(protoName) == "tree") {
                        proto.name = "tree";
                        proto.builtin = 0;
                    } else {
                        const std::filesystem::path objPath =
                            root / "props" / (protoName + ".obj");
                        if (!LoadPropProtoFromObj(objPath.string(), proto)) {
                            std::fprintf(stderr, "map_csv: missing/invalid prop obj '%s'\n",
                                         objPath.string().c_str());
                            return MapData{};
                        }
                    }
                    found = protoIndex.emplace(protoName,
                                               static_cast<int>(map.propProtos.size()))
                                .first;
                    map.propProtos.push_back(std::move(proto));
                }
                PropInstance p;
                p.proto = found->second;
                p.position = {std::stof(f[1]), std::stof(f[3]), std::stof(f[2])};
                p.yawDeg = std::stof(f[4]);
                p.scale = std::stof(f[5]);

                // 与中线的距离只做提示：spline 比作者折线更宽，压线是有意为之
                // 也说不定（pit 建筑就在走廊边上）。
                float bestD2 = 1e30f;
                for (size_t i = 0; i + 1 < polyline.size(); ++i) {
                    const Vec3 a = polyline[i];
                    const Vec3 c = polyline[i + 1];
                    const Vec3 ab = c - a;
                    const float len2 = LengthSq(ab);
                    const float t = len2 > 1e-6f
                                        ? Clampf(Dot(p.position - a, ab) / len2, 0.f, 1.f)
                                        : 0.f;
                    const Vec3 closest = a + ab * t;
                    const float dx = p.position.x - closest.x;
                    const float dz = p.position.z - closest.z;
                    bestD2 = std::min(bestD2, dx * dx + dz * dz);
                }
                if (bestD2 < 30.f * 30.f) {
                    std::fprintf(stderr,
                                 "map_csv: prop '%s' is close to the centerline "
                                 "(%.1f m) — check corridor clearance\n",
                                 protoName.c_str(), std::sqrt(bestD2));
                }
                map.props.push_back(p);
            }
        }
    }

    // ---- markings.csv（v3，可选）----
    {
        std::ifstream in(root / "markings.csv");
        std::string line;
        while (std::getline(in, line)) {
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 3) continue;
            Marking m;
            const std::string kind = Lower(f[0]);
            if (kind == "start_finish") {
                m.kind = MarkingKind::StartFinish;
            } else if (kind == "drs_line") {
                m.kind = MarkingKind::DrsLine;
            } else if (kind == "sector_line") {
                m.kind = MarkingKind::SectorLine;
            } else {
                Fail("markings.csv: 未知 kind '" + f[0] + "'");
                return MapData{};
            }
            m.startFrac = std::stof(f[1]);
            m.endFrac = std::stof(f[2]);
            if (f.size() >= 4) m.param0 = std::stof(f[3]);
            if (f.size() >= 5) m.param1 = std::stof(f[4]);
            map.markings.push_back(m);
        }
    }

    // ---- zones.csv（可选）----
    // v2 只写 drs 行且没有走廊列；v3 加了 pit_speed / sector 与走廊名。
    {
        std::ifstream in(root / "zones.csv");
        std::string line;
        while (std::getline(in, line)) {
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 3) continue;
            const std::string kind = Lower(f[0]);
            ZoneKind zk = ZoneKind::Drs;
            if (kind == "drs") {
                zk = ZoneKind::Drs;
            } else if (kind == "pit_speed") {
                zk = ZoneKind::PitSpeed;
            } else if (kind == "sector") {
                zk = ZoneKind::Sector;
            } else {
                continue;
            }
            Zone zone;
            zone.kind = zk;
            zone.startFrac = Clampf(std::stof(f[1]), 0.f, 1.f);
            zone.endFrac = Clampf(std::stof(f[2]), 0.f, 1.f);
            if (zone.endFrac <= zone.startFrac) continue;

            if (map.corridors.empty()) {
                // v2 地图：主赛道只有中线镜像，DRS 区留在 v2 字段上。
                if (zk == ZoneKind::Drs) {
                    MapData::DrsZone legacy;
                    legacy.start = zone.startFrac;
                    legacy.end = zone.endFrac;
                    map.drsZones.push_back(legacy);
                }
                continue;
            }
            const std::string corridorName = f.size() >= 4 && !f[3].empty() ? f[3] : "main";
            int target = -1;
            for (size_t ci = 0; ci < map.corridors.size(); ++ci) {
                if (map.corridors[ci].name == corridorName) target = static_cast<int>(ci);
            }
            if (target < 0) {
                Fail("zones.csv: 未知走廊 '" + corridorName + "'");
                return MapData{};
            }
            map.corridors[static_cast<size_t>(target)].zones.push_back(zone);
        }
    }

    // ---- environment.csv（v3，可选）---- key, value[, value, value]
    {
        std::ifstream in(root / "environment.csv");
        if (in) {
            Environment e;
            std::string line;
            while (std::getline(in, line)) {
                if (IsCommentOrEmpty(line)) continue;
                const std::vector<std::string> f = SplitCsv(line);
                if (f.size() < 2) continue;
                const std::string key = Lower(f[0]);
                auto vec3 = [&](float out[3]) {
                    if (f.size() >= 4) {
                        out[0] = std::stof(f[1]);
                        out[1] = std::stof(f[2]);
                        out[2] = std::stof(f[3]);
                    }
                };
                if (key == "sky_top") {
                    vec3(e.skyTop);
                } else if (key == "sky_bottom") {
                    vec3(e.skyBottom);
                } else if (key == "fog") {
                    vec3(e.fogColor);
                } else if (key == "fog_density") {
                    e.fogDensity = std::stof(f[1]);
                } else if (key == "sun_dir") {
                    vec3(e.sunDir);
                } else if (key == "sun_intensity") {
                    e.sunIntensity = std::stof(f[1]);
                } else if (key == "ambient") {
                    vec3(e.ambient);
                } else {
                    Fail("environment.csv: 未知键 '" + f[0] + "'");
                    return MapData{};
                }
            }
            map.environment = e;
            map.hasEnvironment = true;
        }
    }

    map.ok = map.centerline.size() >= 3 ||
             (!map.corridors.empty() && map.corridors.front().samples.size() >= 3);
    return map;
}

}  // namespace apex
