module;
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

module rush.engine.core;

// CSV authoring import for tools/mapconv（docs/track-v4.md §4.5）。Runtime game
// path uses LoadMapData (.rushmap) only — this file exists so the converter can
// share MapData.
//
//   centerline.csv   x, z, y[, corridor[, closed[, terrain_blend[, lap_line_m]]]]
//                    lap_line_m 只在走廊的第一行生效（与 closed / terrain_blend
//                    同一套约定）：计时线在该走廊弧长上的位置，见 core.cppm
//                    Corridor::lapLine 与 docs/lap-sim-trace.md §2.4。
//   profile.csv      corridor, u, key=value ...          （关键帧，逐参数继承）
//   bands.csv        role, material                      （9 条，顺序即契约）
//   walls.csv        corridor, u0, u1, side, offset, height, thickness, material
//   materials/markings/zones/props/terrain/environment.csv  与 v3 同格式
//
// v3 源（track.csv + sections.csv）在这里明确报错：断面折线不是 v4 的输入，
// 先跑 `mapconv --upgrade`。

namespace apex {

namespace {
#include "LegacySides.h"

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
// 带表里写的 material 值（id 解析成下标只发生在这里）。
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

// 带表角色的规范名（顺序即契约，错一个就报错——这类错只有靠名字才能早发现）。
const char* const kBandRoleNames[kBandCount] = {
    "runoff_l_outer", "runoff_l_inner", "kerb_l",   "line_l",  "asphalt",
    "line_r",         "kerb_r",         "runoff_r_inner", "runoff_r_outer",
};

// 剖面参数的名字表（profile.csv 的 key=value）。下标即 ProfileParams 的字段序。
struct ParamField {
    const char* name;
    int offsetFloats;
};
const ParamField kParamFields[kProfileParamCount] = {
    {"half_width_l", 0},   {"half_width_r", 1},  {"line_w", 2},         {"camber", 3},
    {"bank_deg", 4},       {"kerb_w", 5},        {"kerb_h", 6},         {"runoff_in_l", 7},
    {"runoff_in_r", 8},      {"runoff_out_l", 9},      {"runoff_out_r", 10},
    {"runoff_drop_in_l", 11}, {"runoff_drop_in_r", 12}, {"runoff_drop_out_l", 13},
    {"runoff_drop_out_r", 14}, {"blend", 15},
};

}  // namespace

MapData LoadMapFromCsvDir(const std::string& dir) {
    MapData map;
    const std::filesystem::path root(dir);
    map.name = root.filename().string();

    // v3 作者源在这里明确拒绝：v4 不读断面折线（docs/track-v4.md §5）。
    {
        std::error_code ec;
        const bool hasCenterline = std::filesystem::exists(root / "centerline.csv", ec);
        if (!hasCenterline) {
            if (std::filesystem::exists(root / "track.csv", ec)) {
                Fail(dir + " 是 v3 作者源（track.csv/sections.csv）。先升级："
                     "mapconv --upgrade <v3_dir> <v4_dir>");
            } else {
                Fail(dir + " 缺少 centerline.csv");
            }
            return MapData{};
        }
    }

    // ---- materials.csv（可选）----
    MaterialTableBuilder matBuilder;
    if (!matBuilder.Load(root / "materials.csv")) return MapData{};

    // ---- bands.csv（可选，缺省用 DefaultBands）----
    {
        std::ifstream in(root / "bands.csv");
        if (in) {
            std::string line;
            size_t lineNo = 0;
            int index = 0;
            while (std::getline(in, line)) {
                ++lineNo;
                if (IsCommentOrEmpty(line)) continue;
                const std::vector<std::string> f = SplitCsv(line);
                if (f.size() < 2) continue;
                if (index >= kBandCount) {
                    Fail("bands.csv: 多于 " + std::to_string(kBandCount) + " 条带");
                    return MapData{};
                }
                if (Lower(f[0]) != kBandRoleNames[index]) {
                    Fail("bands.csv 第 " + std::to_string(lineNo) + " 行: 期望角色 '" +
                         kBandRoleNames[index] + "'，实际 '" + f[0] + "'（顺序即契约）");
                    return MapData{};
                }
                BandDef band;
                band.kind = (index == 2 || index == 6)   ? BandKind::Kerb
                            : (index == 3 || index == 5) ? BandKind::Line
                                                         : (index == 4 ? BandKind::Asphalt
                                                                       : BandKind::Runoff);
                band.material = matBuilder.IndexOf(f[1]);
                if (band.material < 0) {
                    Fail("bands.csv: 未知材质 id '" + f[1] + "'");
                    return MapData{};
                }
                map.bands.push_back(band);
                ++index;
            }
            if (!map.bands.empty() && index != kBandCount) {
                Fail("bands.csv: 只有 " + std::to_string(index) + " 条带，必须是 " +
                     std::to_string(kBandCount));
                return MapData{};
            }
        }
    }
    if (matBuilder.materialized) map.materials = matBuilder.table;

    // ---- centerline.csv（必需；行必须按走廊连续）----
    {
        std::ifstream in(root / "centerline.csv");
        if (!in) return MapData{};
        std::map<std::string, int> corridorIndex;
        std::string line;
        while (std::getline(in, line)) {
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 3) continue;
            const std::string corridorName = f.size() >= 4 && !f[3].empty() ? f[3] : "main";
            int ci = 0;
            const auto found = corridorIndex.find(corridorName);
            if (found == corridorIndex.end()) {
                Corridor c;
                c.name = corridorName;
                if (f.size() >= 5 && !f[4].empty()) c.closed = std::stof(f[4]) != 0.f;
                // 第 6 列 terrain_blend=0：这条走廊不参与地形混合（上跨桥 / 隧道）。
                if (f.size() >= 6 && !f[5].empty()) c.terrainBlend = std::stof(f[5]) != 0.f;
                // 第 7 列 lap_line_m：计时线弧长（米）。写的不是 0 就等于声明
                // "u=0 不是起终点线"，越线/圈时/进度/发车格都按这个数走。
                if (f.size() >= 7 && !f[6].empty()) c.lapLine = std::stof(f[6]);
                if (c.lapLine < 0.f) {
                    Fail("centerline.csv: 走廊 '" + corridorName + "' 的 lap_line_m 不能为负");
                    return MapData{};
                }
                ci = static_cast<int>(map.corridors.size());
                corridorIndex[corridorName] = ci;
                map.corridors.push_back(std::move(c));
            } else {
                ci = found->second;
                if (static_cast<size_t>(ci) != map.corridors.size() - 1) {
                    Fail("centerline.csv: 走廊 '" + corridorName + "' 的行不连续");
                    return MapData{};
                }
            }
            CorridorPoint p;
            p.position = {std::stof(f[0]), std::stof(f[2]), std::stof(f[1])};
            map.corridors[static_cast<size_t>(ci)].points.push_back(p);
        }
    }
    if (map.corridors.empty()) return MapData{};
    if (map.corridors.front().name != "main") {
        Fail("centerline.csv: corridors[0] 必须是主赛道（corridor 列留空或写 main）");
        return MapData{};
    }

    // ---- profile.csv（必需）：关键帧，未写的字段继承上一帧 ----
    {
        std::ifstream in(root / "profile.csv");
        if (!in) {
            Fail("缺少 profile.csv（v4 的剖面是参数场关键帧）");
            return MapData{};
        }
        std::map<std::string, ProfileParams> inherited;
        std::string line;
        size_t lineNo = 0;
        while (std::getline(in, line)) {
            ++lineNo;
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 2) continue;
            const std::string corridorName = f[0].empty() ? "main" : f[0];
            int ci = -1;
            for (size_t k = 0; k < map.corridors.size(); ++k) {
                if (map.corridors[k].name == corridorName) ci = static_cast<int>(k);
            }
            if (ci < 0) {
                Fail("profile.csv 第 " + std::to_string(lineNo) + " 行: 未知走廊 '" +
                     corridorName + "'");
                return MapData{};
            }
            ProfileKey key;
            key.u = std::stof(f[1]);
            ProfileParams& params = key.params;
            auto it = inherited.find(corridorName);
            if (it != inherited.end()) params = it->second;

            float* raw = nullptr;
            float scratch[kProfileParamCount];
            std::memcpy(scratch, &params, sizeof(scratch));
            raw = scratch;
            for (size_t k = 2; k < f.size(); ++k) {
                if (f[k].empty()) continue;
                const size_t eq = f[k].find('=');
                if (eq == std::string::npos) {
                    Fail("profile.csv 第 " + std::to_string(lineNo) + " 行: '" + f[k] +
                         "' 不是 key=value");
                    return MapData{};
                }
                const std::string name = Lower(f[k].substr(0, eq));
                const float value = std::stof(f[k].substr(eq + 1));
                int slot = -1;
                for (int pi = 0; pi < kProfileParamCount; ++pi) {
                    if (name == kParamFields[pi].name) slot = kParamFields[pi].offsetFloats;
                }
                if (slot < 0) {
                    Fail("profile.csv 第 " + std::to_string(lineNo) + " 行: 未知参数 '" + name +
                         "'");
                    return MapData{};
                }
                raw[slot] = value;
            }
            std::memcpy(&params, raw, sizeof(params));
            inherited[corridorName] = params;
            params = LegacySides(params);
            map.corridors[static_cast<size_t>(ci)].profile.push_back(key);
        }
        for (const Corridor& c : map.corridors) {
            if (c.profile.empty()) {
                Fail("profile.csv: 走廊 '" + c.name + "' 没有关键帧");
                return MapData{};
            }
        }
    }

    // ---- walls.csv（可选）：墙/护栏要素表 ----
    {
        std::ifstream in(root / "walls.csv");
        std::string line;
        size_t lineNo = 0;
        while (std::getline(in, line)) {
            ++lineNo;
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 8) {
                Fail("walls.csv 第 " + std::to_string(lineNo) + " 行: 需要 8 列");
                return MapData{};
            }
            WallSegment w;
            const std::string corridorName = f[0].empty() ? "main" : f[0];
            w.corridor = -1;
            for (size_t k = 0; k < map.corridors.size(); ++k) {
                if (map.corridors[k].name == corridorName) w.corridor = static_cast<int>(k);
            }
            if (w.corridor < 0) {
                Fail("walls.csv 第 " + std::to_string(lineNo) + " 行: 未知走廊 '" + corridorName +
                     "'");
                return MapData{};
            }
            w.u0 = std::stof(f[1]);
            w.u1 = std::stof(f[2]);
            const std::string side = Lower(f[3]);
            if (side == "left") {
                w.side = WallSide::Left;
            } else if (side == "right") {
                w.side = WallSide::Right;
            } else if (side == "both") {
                w.side = WallSide::Both;
            } else {
                Fail("walls.csv 第 " + std::to_string(lineNo) + " 行: 侧别必须是 left/right/both");
                return MapData{};
            }
            w.offset = std::stof(f[4]);
            w.height = std::stof(f[5]);
            w.thickness = std::stof(f[6]);
            w.material = matBuilder.IndexOf(f[7]);
            if (w.material < 0) {
                Fail("walls.csv: 未知材质 id '" + f[7] + "'");
                return MapData{};
            }
            // 第 9 列可选：u1 处的偏移。护栏沿 u 从 offset 线性过渡到它——主直道
            // 的墙贴着赛道边、缓冲带却在墙外，靠这一列解耦。缺省 = offset（常数）。
            w.offsetEnd = f.size() > 8 ? std::stof(f[8]) : w.offset;
            w.side = LegacySides(w.side);
            map.walls.push_back(w);
        }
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

    // ---- props.csv（可选）----
    // Columns: proto, x, z, y, yaw_deg, scale. `tree` is the procedural
    // builtin; any other name loads props/<name>.obj as an embedded mesh.
    {
        std::ifstream in(root / "props.csv");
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

                map.props.push_back(p);
            }
        }
    }

    // ---- markings.csv（可选）：标线要素表（v4 P2）----
    // corridor, u0, u1, kind, lateral0, lateral1, material[, material2]
    {
        std::ifstream in(root / "markings.csv");
        std::string line;
        size_t lineNo = 0;
        while (std::getline(in, line)) {
            ++lineNo;
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 7) {
                Fail("markings.csv 第 " + std::to_string(lineNo) +
                     " 行: 需要 corridor,u0,u1,kind,lateral0,lateral1,material");
                return MapData{};
            }
            MarkingSegment m;
            const std::string corridorName = f[0].empty() ? "main" : f[0];
            m.corridor = -1;
            for (size_t k = 0; k < map.corridors.size(); ++k) {
                if (map.corridors[k].name == corridorName) m.corridor = static_cast<int>(k);
            }
            if (m.corridor < 0) {
                Fail("markings.csv 第 " + std::to_string(lineNo) + " 行: 未知走廊 '" +
                     corridorName + "'");
                return MapData{};
            }
            m.u0 = std::stof(f[1]);
            m.u1 = std::stof(f[2]);
            const std::string kind = Lower(f[3]);
            if (kind == "solid") {
                m.kind = MarkingKind::Solid;
            } else if (kind == "checker") {
                m.kind = MarkingKind::Checker;
            } else {
                Fail("markings.csv 第 " + std::to_string(lineNo) +
                     " 行: kind 必须是 solid/checker");
                return MapData{};
            }
            m.lateral0 = std::stof(f[4]);
            m.lateral1 = std::stof(f[5]);
            m.material = matBuilder.IndexOf(f[6]);
            if (m.material < 0) {
                Fail("markings.csv: 未知材质 id '" + f[6] + "'");
                return MapData{};
            }
            if (f.size() >= 8 && !f[7].empty()) {
                m.material2 = matBuilder.IndexOf(f[7]);
                if (m.material2 < 0) {
                    Fail("markings.csv: 未知材质 id '" + f[7] + "'");
                    return MapData{};
                }
            }
            map.markings.push_back(m);
        }
    }

    // ---- zones.csv（可选）----
    {
        std::ifstream in(root / "zones.csv");
        std::string line;
        while (std::getline(in, line)) {
            if (IsCommentOrEmpty(line)) continue;
            const std::vector<std::string> f = SplitCsv(line);
            if (f.size() < 3) {
                Fail("zones.csv: incomplete zone " + line);
                return MapData{};
            }
            const std::string kind = Lower(f[0]);
            ZoneKind zk = ZoneKind::Drs;
            if (kind == "drs") {
                zk = ZoneKind::Drs;
            } else if (kind == "pit_speed") {
                zk = ZoneKind::PitSpeed;
            } else if (kind == "sector") {
                zk = ZoneKind::Sector;
            } else if (kind == "runoff_left" || kind == "runoff_right") {
                zk = kind == "runoff_left" ? ZoneKind::RunoffLeft : ZoneKind::RunoffRight;
            } else {
                Fail("zones.csv: unknown kind " + kind);
                return MapData{};
            }
            Zone zone;
            zone.kind = LegacySides(zk);
            if (zk == ZoneKind::RunoffLeft || zk == ZoneKind::RunoffRight) {
                if (f.size() != 5 || (zone.material = matBuilder.IndexOf(f[4])) < 0) {
                    Fail("zones.csv: missing or unknown runoff material in " + line);
                    return MapData{};
                }
            }
            auto fraction = [](const std::string& field, float& out) {
                char* end = nullptr;
                out = std::strtof(field.c_str(), &end);
                return end != field.c_str() && *end == 0 && out >= 0.f && out <= 1.f;
            };
            if (!fraction(f[1], zone.startFrac) || !fraction(f[2], zone.endFrac) ||
                zone.endFrac <= zone.startFrac || (zone.material < 0 && f.size() > 4)) {
                Fail("zones.csv: invalid interval or columns in " + line);
                return MapData{};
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

    // ---- environment.csv（可选）---- key, value[, value, value]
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

    map.ok = !map.corridors.empty() && map.corridors.front().points.size() >= 3;
    return map;
}

}  // namespace apex
