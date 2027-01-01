module;
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

module rush.engine.core;

// OBJ/MTL authoring import for building prototypes (tools/mapconv). Runtime
// game path reads the baked .rushmap only. Conventions: Y-up, meters; OBJ vt
// origin is bottom-left while the engine texture origin is top-left, so V is
// flipped here. Single texture per prototype (first map_Kd wins).

namespace apex {

namespace {

std::vector<std::string> SplitTokens(const std::string& line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string tok;
    while (ss >> tok) out.push_back(tok);
    return out;
}

bool IsCommentOrEmpty(const std::string& line) {
    for (char c : line) {
        if (c == '#') return true;
        if (c != ' ' && c != '\t' && c != '\r' && c != '\n') return false;
    }
    return true;
}

std::string Trim(const std::string& s) {
    const size_t b = s.find_first_not_of(" \t\r\n");
    const size_t e = s.find_last_not_of(" \t\r\n");
    return b == std::string::npos ? "" : s.substr(b, e - b + 1);
}

bool ReadWholeFile(const std::string& path, std::string& out) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) return false;
    out.assign((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    return true;
}

struct MtlColor {
    float kd[3] = {1.f, 1.f, 1.f};
    std::string mapKd;
};

// Parse `v`, `v/vt`, `v//vn`, `v/vt/vn` face corners. Negative indices are
// relative to the attribute count so far (OBJ spec).
bool ParseFaceCorner(const std::string& tok, int& v, int& vt, int& vn) {
    v = vt = vn = 0;
    int vals[3] = {0, 0, 0};
    int slot = 0;
    std::string num;
    bool sawDigit = false;
    for (char c : tok) {
        if (c == '/') {
            if (sawDigit) {
                if (slot >= 3) return false;
                vals[slot++] = std::stoi(num);
                num.clear();
                sawDigit = false;
            } else {
                // Empty slot ("v//vn"): keep 0 and advance.
                if (slot >= 3) return false;
                ++slot;
            }
        } else if (c == '-' || (c >= '0' && c <= '9')) {
            num.push_back(c);
            sawDigit = true;
        } else {
            return false;
        }
    }
    if (sawDigit) {
        if (slot >= 3) return false;
        vals[slot++] = std::stoi(num);
    }
    if (slot < 1) return false;
    v = vals[0];
    vt = vals[1];
    vn = vals[2];
    return v != 0;
}

int ResolveIndex(int idx, size_t count) {
    if (idx > 0) return idx - 1;
    if (idx < 0) return static_cast<int>(count) + idx;
    return -1;
}

// Parser output before PropProto: one OBJ implementation, one output shape.
struct ParsedMesh {
    std::string name;
    std::vector<float> positions;
    std::vector<float> normals;
    std::vector<float> uvs;
    std::vector<uint8_t> colors;
    std::vector<uint32_t> indices;
    std::vector<uint8_t> textureBytes;
    std::vector<uint8_t> normalBytes, armBytes;
    std::vector<BoxCollider> colliders;
};

}  // namespace

bool ParseObj(const std::string& objPath, ParsedMesh& out) {
    std::ifstream in(objPath);
    if (!in) return false;

    std::vector<float> rawPos, rawNrm, rawUv;
    std::map<std::array<int, 3>, uint32_t> cornerMap;
    int faceIndex = 0;
    std::vector<std::array<int, 3>> faceCorners;
    std::map<std::string, MtlColor> materials;
    std::string currentMtl;
    bool haveTexture = false;

    auto materialColor = [&](const std::string& name, float rgb[3]) {
        const auto it = materials.find(name);
        if (it == materials.end()) {
            rgb[0] = rgb[1] = rgb[2] = 1.f;
            return;
        }
        rgb[0] = it->second.kd[0];
        rgb[1] = it->second.kd[1];
        rgb[2] = it->second.kd[2];
        if (!haveTexture && !it->second.mapKd.empty()) {
            out.textureBytes.clear();
            std::string texBytes;
            const std::filesystem::path texPath =
                std::filesystem::path(objPath).parent_path() / it->second.mapKd;
            if (ReadWholeFile(texPath.string(), texBytes)) {
                out.textureBytes.assign(texBytes.begin(), texBytes.end());
                // Optional companions alongside the diffuse atlas. Keep
                // legacy OBJ/MTL files and single-colour props valid.
                auto companion = [&](const char* suffix, std::vector<uint8_t>& bytes) {
                    const auto path = texPath.parent_path()/(texPath.stem().string()+suffix);
                    std::string data;
                    if (ReadWholeFile(path.string(),data)) bytes.assign(data.begin(),data.end());
                };
                companion("_normal.png",out.normalBytes);
                companion("_arm.png",out.armBytes);
                haveTexture = true;
            }
        }
    };

    std::string line;
    while (std::getline(in, line)) {
        if (IsCommentOrEmpty(line)) continue;
        const std::vector<std::string> tok = SplitTokens(line);
        if (tok.empty()) continue;
        const std::string& tag = tok[0];

        if (tag == "v" && tok.size() >= 4) {
            rawPos.push_back(std::stof(tok[1]));
            rawPos.push_back(std::stof(tok[2]));
            rawPos.push_back(std::stof(tok[3]));
        } else if (tag == "vn" && tok.size() >= 4) {
            rawNrm.push_back(std::stof(tok[1]));
            rawNrm.push_back(std::stof(tok[2]));
            rawNrm.push_back(std::stof(tok[3]));
        } else if (tag == "vt" && tok.size() >= 3) {
            rawUv.push_back(std::stof(tok[1]));
            rawUv.push_back(std::stof(tok[2]));
        } else if (tag == "mtllib" && tok.size() >= 2) {
            const std::filesystem::path mtlPath =
                std::filesystem::path(objPath).parent_path() / Trim(line.substr(7));
            std::ifstream mtl(mtlPath);
            std::string mline;
            std::string mtlName;
            while (std::getline(mtl, mline)) {
                if (IsCommentOrEmpty(mline)) continue;
                const std::vector<std::string> mt = SplitTokens(mline);
                if (mt.empty()) continue;
                if (mt[0] == "newmtl" && mt.size() >= 2) {
                    mtlName = mt[1];
                    materials[mtlName];  // ensure default
                } else if (mt[0] == "Kd" && mt.size() >= 4 && !mtlName.empty()) {
                    MtlColor& m = materials[mtlName];
                    m.kd[0] = std::stof(mt[1]);
                    m.kd[1] = std::stof(mt[2]);
                    m.kd[2] = std::stof(mt[3]);
                } else if (mt[0] == "map_Kd" && mt.size() >= 2 && !mtlName.empty()) {
                    // Path may contain spaces: take the trimmed remainder.
                    const std::string rest = Trim(mline.substr(mline.find("map_Kd") + 6));
                    if (!rest.empty()) materials[mtlName].mapKd = rest;
                }
            }
        } else if (tag == "usemtl" && tok.size() >= 2) {
            currentMtl = tok[1];
        } else if (tag == "f") {
            faceCorners.clear();
            for (size_t i = 1; i < tok.size(); ++i) {
                int v = 0, vt = 0, vn = 0;
                if (!ParseFaceCorner(tok[i], v, vt, vn)) return false;
                const int vi = ResolveIndex(v, rawPos.size() / 3);
                if (vi < 0 || vi * 3 + 2 >= static_cast<int>(rawPos.size())) return false;
                faceCorners.push_back(
                    {vi, vt != 0 ? ResolveIndex(vt, rawUv.size() / 2) : -1,
                     vn != 0 ? ResolveIndex(vn, rawNrm.size() / 3) : -1});
            }
            if (faceCorners.size() < 3) return false;

            // 没有 vn 的面按 Newell 法算这个面的法线。原来缺省塞 (0,1,0)，于是
            // 屋顶斜面、侧墙全都按"朝上"着色：坡屋顶看起来像一块平的灰板，
            // 真机上是"顶棚只有一侧看得出形状"。同一个顶点在不同面上法线不同，
            // 所以缺 vn 时按**面**去重（角点键里带上虚拟法线号），得到平面着色。
            float faceNrm[3] = {0.f, 1.f, 0.f};
            {
                double nx = 0.0, ny = 0.0, nz = 0.0;
                for (size_t i = 0; i < faceCorners.size(); ++i) {
                    const int ia = faceCorners[i][0] * 3;
                    const int ib = faceCorners[(i + 1) % faceCorners.size()][0] * 3;
                    if (ia + 2 >= static_cast<int>(rawPos.size()) ||
                        ib + 2 >= static_cast<int>(rawPos.size())) {
                        continue;
                    }
                    const double ax = rawPos[static_cast<size_t>(ia) + 0];
                    const double ay = rawPos[static_cast<size_t>(ia) + 1];
                    const double az = rawPos[static_cast<size_t>(ia) + 2];
                    const double bx = rawPos[static_cast<size_t>(ib) + 0];
                    const double by = rawPos[static_cast<size_t>(ib) + 1];
                    const double bz = rawPos[static_cast<size_t>(ib) + 2];
                    nx += (ay - by) * (az + bz);
                    ny += (az - bz) * (ax + bx);
                    nz += (ax - bx) * (ay + by);
                }
                const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (len > 1e-12) {
                    faceNrm[0] = static_cast<float>(nx / len);
                    faceNrm[1] = static_cast<float>(ny / len);
                    faceNrm[2] = static_cast<float>(nz / len);
                }
            }
            const int faceSlot = -2 - faceIndex;
            ++faceIndex;

            // De-index and triangulate the fan against one shared vertex pool
            // so MeshData's single index stream stays valid.
            float rgb[3] = {1.f, 1.f, 1.f};
            materialColor(currentMtl, rgb);
            auto emit = [&](const std::array<int, 3>& c) -> uint32_t {
                const std::array<int, 3> key{c[0], c[1], c[2] >= 0 ? c[2] : faceSlot};
                const auto found = cornerMap.find(key);
                if (found != cornerMap.end()) return found->second;
                const uint32_t idx = static_cast<uint32_t>(out.positions.size() / 3);
                const int vi = c[0] * 3;
                out.positions.push_back(rawPos[vi + 0]);
                out.positions.push_back(rawPos[vi + 1]);
                out.positions.push_back(rawPos[vi + 2]);
                const int ni = c[2] * 3;
                if (c[2] >= 0 && ni + 2 < static_cast<int>(rawNrm.size())) {
                    out.normals.push_back(rawNrm[ni + 0]);
                    out.normals.push_back(rawNrm[ni + 1]);
                    out.normals.push_back(rawNrm[ni + 2]);
                } else {
                    out.normals.push_back(faceNrm[0]);
                    out.normals.push_back(faceNrm[1]);
                    out.normals.push_back(faceNrm[2]);
                }
                const int ti = c[1] * 2;
                if (c[1] >= 0 && ti + 1 < static_cast<int>(rawUv.size())) {
                    out.uvs.push_back(rawUv[ti + 0]);
                    out.uvs.push_back(1.f - rawUv[ti + 1]);  // OBJ v is bottom-left
                } else {
                    out.uvs.push_back(0.f);
                    out.uvs.push_back(0.f);
                }
                out.colors.push_back(static_cast<uint8_t>(rgb[0] * 255.f + 0.5f));
                out.colors.push_back(static_cast<uint8_t>(rgb[1] * 255.f + 0.5f));
                out.colors.push_back(static_cast<uint8_t>(rgb[2] * 255.f + 0.5f));
                out.colors.push_back(255);
                cornerMap.emplace(key, idx);
                return idx;
            };

            const uint32_t i0 = emit(faceCorners[0]);
            for (size_t i = 1; i + 1 < faceCorners.size(); ++i) {
                out.indices.push_back(i0);
                out.indices.push_back(emit(faceCorners[i]));
                out.indices.push_back(emit(faceCorners[i + 1]));
            }
        }
    }

    if (out.indices.empty()) return false;
    if (!haveTexture) out.uvs.clear();
    out.name = std::filesystem::path(objPath).stem().string();

    // Optional authored colliders, proto-local space: cx,cy,cz,hx,hy,hz.
    // Persisted by the map format; the runtime ignores them until the
    // collision pass lands. Absent file = permanent scenery.
    const std::filesystem::path colPath =
        std::filesystem::path(objPath).replace_extension(".colliders.csv");
    std::ifstream col(colPath);
    if (col) {
        std::string cline;
        while (std::getline(col, cline)) {
            if (IsCommentOrEmpty(cline)) continue;
            std::stringstream ss(cline);
            std::string field;
            std::vector<std::string> f;
            while (std::getline(ss, field, ',')) f.push_back(Trim(field));
            if (f.size() < 6) continue;
            BoxCollider c;
            c.center = {std::stof(f[0]), std::stof(f[1]), std::stof(f[2])};
            c.halfExtents = {std::stof(f[3]), std::stof(f[4]), std::stof(f[5])};
            if (c.halfExtents.x <= 0.f || c.halfExtents.y <= 0.f || c.halfExtents.z <= 0.f) {
                continue;
            }
            out.colliders.push_back(c);
        }
    }
    return true;
}

bool LoadPropProtoFromObj(const std::string& objPath, PropProto& out) {
    ParsedMesh m;
    if (!ParseObj(objPath, m)) return false;
    out.name = std::move(m.name);
    out.builtin = -1;
    out.positions = std::move(m.positions);
    out.normals = std::move(m.normals);
    out.uvs = std::move(m.uvs);
    out.colors = std::move(m.colors);
    out.indices = std::move(m.indices);
    out.textureBytes = std::move(m.textureBytes);
    out.normalBytes = std::move(m.normalBytes);
    out.armBytes = std::move(m.armBytes);
    out.colliders = std::move(m.colliders);
    return true;
}

}  // namespace apex
