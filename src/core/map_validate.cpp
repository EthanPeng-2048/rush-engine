module;
#include <cstdint>
#include <cmath>
#include <string>
#include <vector>

module rush.engine.core;

// 材质缺省表与地图结构校验。两者都放在 core：mapconv（作者源门禁）、
// map_io（写盘前）与 L2 track（构建前）读同一份，材质索引才能是稳定契约。

namespace apex {

std::vector<Material> DefaultMaterials() {
    // 索引顺序是契约（作者源没写 materials.csv 时带表按下标引用）。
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
        // 6 wall：8 m 一块的板块色差（与路肩同一个交替机制），近看能读出分块
        {"wall", 0.55f, 0.12f, {0.75f, 0.76f, 0.78f, 1.f}, {0.63f, 0.64f, 0.67f, 1.f}, 8.f,
         SurfaceClass::Wall},
        // 7 marking：起跑格 / DRS 线 / 分区线的白（标线是要素，不是带）
        {"marking", 0.95f, 0.f, {0.93f, 0.93f, 0.93f, 1.f}, {0.93f, 0.93f, 0.93f, 1.f}, 0.f,
         SurfaceClass::Road},
        // 8 marking_dark：格子棋盘格的另一色
        {"marking_dark", 0.95f, 0.f, {0.10f, 0.10f, 0.11f, 1.f}, {0.10f, 0.10f, 0.11f, 1.f},
         0.f, SurfaceClass::Road},
    };
}

Environment DefaultEnvironment() {
    // 数值就是 P4 之前写死在 raylib_impl 里的那套"午后晴":清屏色 132,186,230。
    // 现在是数据，所以地图能改天光，渲染端不再有第二个真源。
    Environment e;
    e.skyTop[0] = 0.30f;
    e.skyTop[1] = 0.52f;
    e.skyTop[2] = 0.84f;
    e.skyBottom[0] = 0.52f;
    e.skyBottom[1] = 0.73f;
    e.skyBottom[2] = 0.90f;
    e.fogColor[0] = 0.62f;
    e.fogColor[1] = 0.74f;
    e.fogColor[2] = 0.86f;
    e.fogDensity = 0.0009f;
    e.sunDir[0] = 0.45f;
    e.sunDir[1] = 0.80f;
    e.sunDir[2] = 0.35f;
    e.sunIntensity = 0.95f;
    return e;
}

const std::vector<Material>& MaterialTable(const MapData& map) {
    static const std::vector<Material> kDefaults = DefaultMaterials();
    return map.materials.empty() ? kDefaults : map.materials;
}

const std::vector<BandDef>& BandTable(const MapData& map) {
    static const std::vector<BandDef> kDefaults = DefaultBands();
    return map.bands.empty() ? kDefaults : map.bands;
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

    // ---- 带表：拓扑是本契约的骨架（docs/track-v4.md §4.1）----
    // 顺序/数量写死在代码里，作者源只能改材质。这里就是"带被拖到别处"的终审。
    const std::vector<BandDef>& bands = BandTable(map);
    static const BandKind kBandOrder[kBandCount] = {
        BandKind::Runoff, BandKind::Runoff, BandKind::Kerb,   BandKind::Line, BandKind::Asphalt,
        BandKind::Line,   BandKind::Kerb,   BandKind::Runoff, BandKind::Runoff,
    };
    if (static_cast<int>(bands.size()) != kBandCount) {
        why = "bands: 带数必须是 " + std::to_string(kBandCount) + "，实际 " +
              std::to_string(bands.size());
        return false;
    }
    for (int k = 0; k < kBandCount; ++k) {
        if (bands[static_cast<size_t>(k)].kind != kBandOrder[k]) {
            why = "bands[" + std::to_string(k) + "]: 角色顺序错（必须是 "
                  "runoff|runoff|kerb|line|asphalt|line|kerb|runoff|runoff）";
            return false;
        }
        const int m = bands[static_cast<size_t>(k)].material;
        if (m < 0 || static_cast<size_t>(m) >= mats.size()) {
            why = "bands[" + std::to_string(k) + "]: 材质索引 " + std::to_string(m) + " 越界";
            return false;
        }
    }

    if (map.corridors.empty()) {
        why = "corridors: 没有走廊（corridors[0] 必须是主赛道）";
        return false;
    }
    for (size_t ci = 0; ci < map.corridors.size(); ++ci) {
        const Corridor& c = map.corridors[ci];
        const std::string tag = "corridors[" + std::to_string(ci) + "]('" + c.name + "')";
        if (c.points.size() < 3) {
            why = tag + ": 控制点少于 3";
            return false;
        }
        if (c.profile.empty()) {
            why = tag + ": 没有剖面关键帧";
            return false;
        }
        for (size_t k = 0; k < c.profile.size(); ++k) {
            const ProfileKey& key = c.profile[k];
            const std::string ktag = tag + " 关键帧[" + std::to_string(k) + "]";
            if (!(key.u >= 0.f) || !(key.u <= 1.f)) {
                why = ktag + ": u 不在 [0,1]";
                return false;
            }
            if (k > 0 && !(key.u > c.profile[k - 1].u)) {
                why = ktag + ": u 未严格递增";
                return false;
            }
            const ProfileParams& p = key.params;
            if (!(p.halfWidthL > 0.5f) || !(p.halfWidthR > 0.5f) || p.halfWidthL > 60.f ||
                p.halfWidthR > 60.f) {
                why = ktag + ": half_width 越界（0.5..60 m）";
                return false;
            }
            if (p.lineWidth < 0.f || p.lineWidth > 2.f) {
                why = ktag + ": line_width 越界（0..2 m）";
                return false;
            }
            if (p.camber < 0.f || p.camber > 2.f) {
                why = ktag + ": camber 越界（0..2 m）";
                return false;
            }
            if (std::fabs(p.bankDeg) > 30.f) {
                why = ktag + ": bank_deg 超过 30°";
                return false;
            }
            if (p.kerbWidth < 0.f || p.kerbWidth > 5.f) {
                why = ktag + ": kerb_w 越界（0..5 m）";
                return false;
            }
            if (p.kerbRise < -0.5f || p.kerbRise > 1.f) {
                why = ktag + ": kerb_h 越界（-0.5..1 m）";
                return false;
            }
            const float runoffWidths[4] = {p.runoffInnerL, p.runoffInnerR, p.runoffOuterL,
                                           p.runoffOuterR};
            for (float w : runoffWidths) {
                if (w < 0.f || w > 100.f) {
                    why = ktag + ": runoff 宽度越界（0..100 m）";
                    return false;
                }
            }
            const float drops[4] = {p.runoffDropInL, p.runoffDropInR, p.runoffDropOutL,
                                    p.runoffDropOutR};
            for (float d : drops) {
                if (d < -3.f || d > 5.f) {
                    why = ktag + ": runoff_drop 越界（-3..5 m）";
                    return false;
                }
            }
            if (p.blend < 1.f || p.blend > 500.f) {
                why = ktag + ": blend 越界（1..500 m）";
                return false;
            }
            const CrossProfile cp = EvaluateProfile(p, bands);
            if (!cp.valid) {
                why = ktag + ": 参数生成的横断面不自洽（带边界横向倒退或非有限值）";
                return false;
            }
        }
        for (const Zone& z : c.zones) {
            if ((z.kind == ZoneKind::RunoffLeft || z.kind == ZoneKind::RunoffRight) &&
                (z.material < 0 || static_cast<size_t>(z.material) >= mats.size())) {
                why = tag + ": invalid runoff material";
                return false;
            }
            if (z.startFrac < 0.f || z.endFrac > 1.f || z.endFrac <= z.startFrac) {
                why = tag + ": 语义区比例越界或倒置";
                return false;
            }
        }
        // 计时线：只在闭环走廊上有"越线"语义，数值合法性（非负、有限）在这里挡。
        // "是否落在周长之内"要重采样后才知道，由 Track::Resample 取模收下。
        if (!(c.lapLine >= 0.f)) {
            why = tag + ": lap_line_m 不是有限非负数";
            return false;
        }
        if (!c.closed && c.lapLine != 0.f) {
            why = tag + ": 开走廊（pit）不该声明计时线";
            return false;
        }
    }

    // ---- 墙/护栏：要素表（docs/track-v4.md §4.3）----
    for (size_t wi = 0; wi < map.walls.size(); ++wi) {
        const WallSegment& w = map.walls[wi];
        const std::string tag = "walls[" + std::to_string(wi) + "]";
        if (w.corridor < 0 || static_cast<size_t>(w.corridor) >= map.corridors.size()) {
            why = tag + ": 走廊索引越界";
            return false;
        }
        const int side = static_cast<int>(w.side);
        if (side < 0 || side > 2) {
            why = tag + ": 未知侧别";
            return false;
        }
        if (!(w.u0 >= 0.f) || !(w.u1 <= 1.f) || !(w.u1 > w.u0)) {
            why = tag + ": u 区间越界或倒置";
            return false;
        }
        if (w.offset < -60.f || w.offset > 60.f) {
            why = tag + ": offset 越界（-60..60 m，墙相对平台外沿的横向偏移）";
            return false;
        }
        if (w.offsetEnd < -60.f || w.offsetEnd > 60.f) {
            why = tag + ": offsetEnd 越界（-60..60 m）";
            return false;
        }
        if (!(w.height > 0.f) || w.height > 6.f) {
            why = tag + ": height 越界（0..6 m）";
            return false;
        }
        if (!(w.thickness > 0.f) || w.thickness > 5.f) {
            why = tag + ": thickness 越界（0..5 m）";
            return false;
        }
        if (w.material < 0 || static_cast<size_t>(w.material) >= mats.size()) {
            why = tag + ": 材质索引越界";
            return false;
        }
    }

    // ---- 标线要素表（v4 P2：与墙同一套区间语义）----
    for (size_t mi = 0; mi < map.markings.size(); ++mi) {
        const MarkingSegment& m = map.markings[mi];
        const std::string tag = "markings[" + std::to_string(mi) + "]";
        if (m.corridor < 0 || static_cast<size_t>(m.corridor) >= map.corridors.size()) {
            why = tag + ": 走廊索引越界";
            return false;
        }
        // 不跨收尾段：跨起点的标线要写成 [0,u1] 与 [u0,1] 两行（与墙同一条规则）。
        if (!(m.u0 >= 0.f) || !(m.u1 <= 1.f) || !(m.u1 > m.u0)) {
            why = tag + ": u 区间越界或倒置（不跨收尾段）";
            return false;
        }
        if (!(m.lateral1 > m.lateral0)) {
            why = tag + ": 横向范围倒置或为空";
            return false;
        }
        if (std::fabs(m.lateral0) > 200.f || std::fabs(m.lateral1) > 200.f) {
            why = tag + ": 横向范围越界（|lateral| ≤ 200 m）";
            return false;
        }
        const int kind = static_cast<int>(m.kind);
        if (kind < 0 || kind > static_cast<int>(MarkingKind::Checker)) {
            why = tag + ": 未知 kind " + std::to_string(kind);
            return false;
        }
        if (m.material < 0 || static_cast<size_t>(m.material) >= mats.size()) {
            why = tag + ": 材质索引越界";
            return false;
        }
        if (m.material2 >= 0 && static_cast<size_t>(m.material2) >= mats.size()) {
            why = tag + ": material2 索引越界";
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
