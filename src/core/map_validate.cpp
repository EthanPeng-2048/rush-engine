module;
#include <cmath>
#include <string>
#include <vector>

module rush.engine.core;

// 材质缺省表与地图结构校验。两者都放在 core：mapconv（作者源门禁）、
// map_io（写盘前）与 L2 track（构建前）读同一份，材质索引才能是稳定契约。

namespace apex {

namespace {

constexpr float kLateralEpsilon = 1e-4f;

}  // namespace

std::vector<Material> DefaultMaterials() {
    // 索引顺序是契约（sections.csv 里没写 materials.csv 时剖面按下标引用）。
    // 数值来源：v2 各构建器里散落的硬编码摩擦与颜色，收拢到这里一处。
    return {
        // 0 asphalt
        {"asphalt", 0.95f, 0.f, {0.23f, 0.24f, 0.27f, 1.f}, {0.23f, 0.24f, 0.27f, 1.f}, 0.f,
         SurfaceClass::Road},
        // 1 line
        {"line", 0.95f, 0.f, {0.88f, 0.88f, 0.90f, 1.f}, {0.88f, 0.88f, 0.90f, 1.f}, 0.f,
         SurfaceClass::Road},
        // 2 kerb：红白交替，2 m 一个周期
        {"kerb", 0.85f, 0.f, {0.82f, 0.22f, 0.18f, 1.f}, {0.92f, 0.92f, 0.92f, 1.f}, 2.f,
         SurfaceClass::Road},
        // 3 asphalt_runoff：沥青缓冲（上海那种蓝白相间的大片缓冲）
        {"asphalt_runoff", 0.72f, 0.f, {0.30f, 0.36f, 0.52f, 1.f}, {0.86f, 0.88f, 0.92f, 1.f},
         12.f, SurfaceClass::Road},
        // 4 grass
        {"grass", 0.70f, 0.f, {0.24f, 0.48f, 0.22f, 1.f}, {0.24f, 0.48f, 0.22f, 1.f}, 0.f,
         SurfaceClass::Grass},
        // 5 gravel
        {"gravel", 0.50f, 0.f, {0.58f, 0.50f, 0.36f, 1.f}, {0.58f, 0.50f, 0.36f, 1.f}, 0.f,
         SurfaceClass::Gravel},
        // 6 wall
        {"wall", 0.55f, 0.12f, {0.75f, 0.76f, 0.78f, 1.f}, {0.75f, 0.76f, 0.78f, 1.f}, 0.f,
         SurfaceClass::Wall},
    };
}

const std::vector<Material>& MaterialTable(const MapData& map) {
    static const std::vector<Material> kDefaults = DefaultMaterials();
    return map.materials.empty() ? kDefaults : map.materials;
}

bool ValidateMap(const MapData& map, std::string& why) {
    const std::vector<Material>& mats = MaterialTable(map);
    for (size_t i = 0; i < mats.size(); ++i) {
        if (mats[i].id.empty()) {
            why = "materials[" + std::to_string(i) + "]: 材质 id 为空";
            return false;
        }
        for (size_t k = 0; k < i; ++k) {
            if (mats[k].id == mats[i].id) {
                why = "materials: 材质 id 重复 '" + mats[i].id + "'";
                return false;
            }
        }
        if (mats[i].friction < 0.f) {
            why = "materials['" + mats[i].id + "']: friction 为负";
            return false;
        }
        if (mats[i].altPeriod < 0.f) {
            why = "materials['" + mats[i].id + "']: altPeriod 为负";
            return false;
        }
    }

    if (map.sections.empty()) {
        why = "sections: 没有任何剖面";
        return false;
    }
    for (size_t si = 0; si < map.sections.size(); ++si) {
        const CrossSection& s = map.sections[si];
        const std::string tag = "sections['" + s.name + "']";
        if (s.points.size() < 2) {
            why = tag + ": 折点少于 2";
            return false;
        }
        for (size_t k = 0; k < s.points.size(); ++k) {
            if (k > 0 && s.points[k].lateral <= s.points[k - 1].lateral + kLateralEpsilon) {
                why = tag + ": 折点 lateral 未按升序（第 " + std::to_string(k) + " 个）";
                return false;
            }
            const int m = s.points[k].material;
            if (m < 0 || static_cast<size_t>(m) >= mats.size()) {
                why = tag + ": 材质索引 " + std::to_string(m) + " 越界";
                return false;
            }
        }
    }

    if (map.corridors.empty()) {
        why = "corridors: 没有走廊（corridors[0] 必须是主赛道）";
        return false;
    }
    for (size_t ci = 0; ci < map.corridors.size(); ++ci) {
        const Corridor& c = map.corridors[ci];
        const std::string tag = "corridors[" + std::to_string(ci) + "]('" + c.name + "')";
        if (c.samples.size() < 3) {
            why = tag + ": 样品少于 3";
            return false;
        }
        for (const CorridorSample& s : c.samples) {
            if (s.section < 0 || static_cast<size_t>(s.section) >= map.sections.size()) {
                why = tag + ": 引用了不存在的剖面 " + std::to_string(s.section);
                return false;
            }
        }
        for (const Zone& z : c.zones) {
            if (z.startFrac < 0.f || z.endFrac > 1.f || z.endFrac <= z.startFrac) {
                why = tag + ": 语义区比例越界或倒置";
                return false;
            }
        }
    }

    for (size_t mi = 0; mi < map.markings.size(); ++mi) {
        const Marking& m = map.markings[mi];
        const std::string tag = "markings[" + std::to_string(mi) + "]";
        if (m.startFrac < 0.f || m.endFrac > 1.f || m.endFrac < m.startFrac) {
            why = tag + ": 比例越界或倒置";
            return false;
        }
        const int kind = static_cast<int>(m.kind);
        if (kind < 0 || kind > static_cast<int>(MarkingKind::SectorLine)) {
            why = tag + ": 未知 kind " + std::to_string(kind);
            return false;
        }
    }

    for (size_t pi = 0; pi < map.propProtos.size(); ++pi) {
        const PropProto& p = map.propProtos[pi];
        const std::string tag = "propProtos[" + std::to_string(pi) + "]('" + p.name + "')";
        if (p.builtin > 0) {
            why = tag + ": 未知 builtin " + std::to_string(p.builtin);
            return false;
        }
        if (p.builtin < 0) {
            if (p.positions.empty() || p.positions.size() % 3 != 0) {
                why = tag + ": 内嵌网格 positions 不是 3 的倍数";
                return false;
            }
            if (p.indices.empty()) {
                why = tag + ": 内嵌网格没有索引";
                return false;
            }
            const size_t vertCount = p.positions.size() / 3;
            for (uint32_t idx : p.indices) {
                if (idx >= vertCount) {
                    why = tag + ": 索引越界";
                    return false;
                }
            }
        }
    }
    for (size_t i = 0; i < map.props.size(); ++i) {
        const PropInstance& p = map.props[i];
        if (p.proto < 0 || static_cast<size_t>(p.proto) >= map.propProtos.size()) {
            why = "props[" + std::to_string(i) + "]: 原型索引越界";
            return false;
        }
        if (!(p.scale > 0.f)) {
            why = "props[" + std::to_string(i) + "]: scale 必须为正";
            return false;
        }
    }

    if (!map.gridY.empty() && map.gridY.size() != map.gridX.size() * map.gridZ.size()) {
        why = "terrain: 高度柱数量与网格尺寸不符";
        return false;
    }

    if (map.hasEnvironment) {
        if (map.environment.fogDensity < 0.f) {
            why = "environment: fogDensity 为负";
            return false;
        }
        if (map.environment.sunIntensity < 0.f) {
            why = "environment: sunIntensity 为负";
            return false;
        }
    }

    return true;
}

}  // namespace apex
