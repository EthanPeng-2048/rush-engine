// 车模外观：把 tools/make_car_visuals.py 烘出来的两份资产变成引擎里的 draw。
//
// 三件在这里发生的事，每件都有它必须这样而不更简单的理由：
//
// 1. **资产是二进制文件，不是头文件**。2026 那台是 205,876 三角面 /
//    126,453 顶点；写成 C++ 数组会是一个 ~20 MB 的 TU，编译期代价比读一次文件
//    大三个数量级。路径走 core 的 DataPath（构建时定根目录）。
//
// 2. **顶点色 + 1×1 白贴图**。IRenderer 只有两条路：「带贴图 → 走 lit 着色器」
//    和「不带贴图 → 走纯顶点色的 color 着色器」。车身颜色已经烘进顶点色，但
//    color 着色器不打光，车会是塑料平涂。这里挂一张 1×1 纯白贴图，让
//    `texture(白) × 顶点色 × tint` 走 lit 分支，白贴图不改变颜色却拿到方向光与
//    高光。（直接塞源模型的贴图还有第二个问题：默认通路再乘一次顶点色 = 暗两次，
//    0.23 × 0.26 ≈ 0.06。）
//
// 3. **四个轮子各自绕自己的轴心转**。资产把每个轮的顶点都相对它自己的轮心存，
//    所以这里只要把轮心放到正确的世界位置、再叠上转向与滚动旋转即可；接地面被
//    放回物理轮半径那条线上，所以前后轮半径不一样的车（2026 前 0.340 / 后
//    0.377）也能同时贴地。

module;

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

module rush.engine.render;

import rush.engine.core;

namespace apex {

namespace {

constexpr std::uint32_t kCvbMagic = 0x31425643u;  // 'CVB1' little endian
constexpr std::uint32_t kCvbVersion = 1;
constexpr int kWheelCount = 4;

struct Asset {
    bool attempted = false;
    bool ok = false;
    std::vector<MeshHandle> body;
    std::array<std::vector<MeshHandle>, kWheelCount> wheels;
    std::array<Vec3, kWheelCount> hub{};
    std::array<float, kWheelCount> radius{};
    float length = 0.f;
    float width = 0.f;
    float height = 0.f;
    TextureHandle paint = kInvalidTexture;
    TextureHandle rubber = kInvalidTexture;
};

Asset& StateFor(CarAppearance appearance) {
    static Asset assets[2];
    return assets[static_cast<int>(appearance)];
}

const char* FileName(CarAppearance appearance) {
    return appearance == CarAppearance::F1_2026 ? "assets/models/cars/f1_2026.cvb"
                                                : "assets/models/cars/f1_2025.cvb";
}

// 小端标量读取。魔数校验同时充当端序守卫：大端机器会在魔数处失败并报出原因，
// 而不是把字节顺序错的数据画成一团。
class Reader {
public:
    explicit Reader(std::vector<std::uint8_t> bytes) : bytes_(std::move(bytes)) {}

    bool U16(std::uint16_t& out) {
        if (offset_ + 2 > bytes_.size()) return false;
        out = static_cast<std::uint16_t>(bytes_[offset_]) |
              static_cast<std::uint16_t>(bytes_[offset_ + 1] << 8);
        offset_ += 2;
        return true;
    }

    bool U32(std::uint32_t& out) {
        if (offset_ + 4 > bytes_.size()) return false;
        out = static_cast<std::uint32_t>(bytes_[offset_]) |
              static_cast<std::uint32_t>(bytes_[offset_ + 1] << 8) |
              static_cast<std::uint32_t>(bytes_[offset_ + 2] << 16) |
              static_cast<std::uint32_t>(bytes_[offset_ + 3] << 24);
        offset_ += 4;
        return true;
    }

    bool F32(float& out) {
        std::uint32_t raw = 0;
        if (!U32(raw)) return false;
        std::memcpy(&out, &raw, sizeof(out));
        return true;
    }

    bool Floats(float* out, std::size_t count) {
        for (std::size_t i = 0; i < count; ++i) {
            if (!F32(out[i])) return false;
        }
        return true;
    }

    bool Bytes(std::uint8_t* out, std::size_t count) {
        if (offset_ + count > bytes_.size()) return false;
        std::memcpy(out, bytes_.data() + offset_, count);
        offset_ += count;
        return true;
    }

private:
    std::vector<std::uint8_t> bytes_;
    std::size_t offset_ = 0;
};

bool ReadWholeFile(const std::string& path, std::vector<std::uint8_t>& out) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) return false;
    file.seekg(0, std::ios::end);
    const std::streamoff size = file.tellg();
    if (size <= 0) return false;
    file.seekg(0, std::ios::beg);
    out.resize(static_cast<std::size_t>(size));
    file.read(reinterpret_cast<char*>(out.data()), size);
    return static_cast<bool>(file);
}

// 一个 slab → 一个 GPU mesh。索引在烘的时候已经保证 ≤ 65535 个顶点（后端只有
// unsigned short 索引，超了会静默回卷）。
bool ReadPart(Reader& reader, std::uint32_t vertexCount, std::uint32_t indexCount,
              IRenderer& renderer, std::vector<MeshHandle>& out) {
    MeshData data;
    data.positions.resize(vertexCount);
    data.normals.resize(vertexCount);
    data.colors.resize(static_cast<std::size_t>(vertexCount) * 4);
    data.indices.resize(indexCount);

    std::array<float, 3> xyz{};
    for (std::uint32_t i = 0; i < vertexCount; ++i) {
        if (!reader.Floats(xyz.data(), 3)) return false;
        data.positions[i] = {xyz[0], xyz[1], xyz[2]};
    }
    for (std::uint32_t i = 0; i < vertexCount; ++i) {
        if (!reader.Floats(xyz.data(), 3)) return false;
        data.normals[i] = {xyz[0], xyz[1], xyz[2]};
    }
    if (!reader.Bytes(data.colors.data(), data.colors.size())) return false;
    for (std::uint32_t i = 0; i < indexCount; ++i) {
        std::uint16_t index = 0;
        if (!reader.U16(index)) return false;
        if (index >= vertexCount) return false;   // 越界索引 = 资产坏了，别上传
        data.indices[i] = index;
    }
    out.push_back(renderer.CreateMesh(data));
    return out.back() != kInvalidMesh;
}

bool Load(IRenderer& renderer, Asset& asset, CarAppearance appearance) {
    asset.attempted = true;
    const std::string path = DataPath(FileName(appearance));
    std::vector<std::uint8_t> bytes;
    if (!ReadWholeFile(path, bytes)) {
        std::fprintf(stderr, "render: 车模资产打不开 %s（先跑 python tools/make_car_visuals.py）\n",
                     path.c_str());
        return false;
    }
    Reader reader(std::move(bytes));
    std::uint32_t magic = 0, version = 0, partCount = 0, wheelCount = 0;
    float bodyRadius = 0.f;
    if (!reader.U32(magic) || magic != kCvbMagic) {
        std::fprintf(stderr, "render: %s 魔数不匹配（期望 CVB1）\n", path.c_str());
        return false;
    }
    if (!reader.U32(version) || version != kCvbVersion) {
        std::fprintf(stderr, "render: %s 版本 %u 不认识（期望 %u）\n", path.c_str(), version,
                     kCvbVersion);
        return false;
    }
    if (!reader.U32(partCount) || !reader.U32(wheelCount) || wheelCount != kWheelCount) {
        std::fprintf(stderr, "render: %s 部件表头坏了（parts=%u wheels=%u）\n", path.c_str(),
                     partCount, wheelCount);
        return false;
    }
    if (!reader.F32(bodyRadius) || !reader.F32(asset.length) || !reader.F32(asset.width) ||
        !reader.F32(asset.height)) {
        std::fprintf(stderr, "render: %s 尺寸表头被截断\n", path.c_str());
        return false;
    }
    (void)bodyRadius;   // 车身下沉量由调用方按物理轮半径算，这里只做校验打印
    for (int i = 0; i < kWheelCount; ++i) {
        if (!reader.F32(asset.hub[i].x) || !reader.F32(asset.hub[i].y) ||
            !reader.F32(asset.hub[i].z) || !reader.F32(asset.radius[i])) {
            std::fprintf(stderr, "render: %s 轮位表被截断\n", path.c_str());
            return false;
        }
    }
    for (std::uint32_t part = 0; part < partCount; ++part) {
        std::uint32_t role = 0, vertexCount = 0, indexCount = 0;
        if (!reader.U32(role) || !reader.U32(vertexCount) || !reader.U32(indexCount)) {
            std::fprintf(stderr, "render: %s 第 %u 个部件的表头被截断\n", path.c_str(), part);
            return false;
        }
        if (role > static_cast<std::uint32_t>(kWheelCount) || indexCount % 3 != 0) {
            std::fprintf(stderr, "render: %s 第 %u 个部件字段非法（role=%u indices=%u）\n",
                         path.c_str(), part, role, indexCount);
            return false;
        }
        std::vector<MeshHandle>& target =
            role == 0 ? asset.body : asset.wheels[role - 1];
        if (!ReadPart(reader, vertexCount, indexCount, renderer, target)) {
            std::fprintf(stderr, "render: %s 第 %u 个部件几何被截断\n", path.c_str(), part);
            return false;
        }
    }
    // 车身颜色是烘好的，白贴图只是为了让 lit 分支生效（见文件头 §2）。
    const std::uint8_t white[4] = {255, 255, 255, 255};
    TextureData texture;
    texture.width = 1;
    texture.height = 1;
    texture.pixels = white;
    // CVB1 carries vertex colours, no material UVs. Supply uniform
    // dielectric surfaces rather than inventing a UV layout. Roughness is
    // an art direction choice, not measured tyre or paint data.
    const std::uint8_t paint[4] = {255, 90, 0, 255};
    const std::uint8_t rubber[4] = {255, 210, 0, 255};
    texture.arm = paint;
    asset.paint = renderer.CreateTexture(texture);
    texture.arm = rubber;
    asset.rubber = renderer.CreateTexture(texture);
    if (!asset.paint || !asset.rubber) {
        std::fprintf(stderr, "car: material upload failed; using vertex colour fallback\n");
    }
    asset.ok = true;
    return true;
}

Asset& Ensure(IRenderer& renderer, CarAppearance appearance) {
    Asset& asset = StateFor(appearance);
    if (!asset.attempted) Load(renderer, asset, appearance);
    return asset;
}

// QA 覆盖：`APEX_CAR_APPEARANCE=2025|2026` 强制外观，只给截图/对比用。
// 玩家侧的正经开关是设置页的 SEASON 预设——那条路走 VehicleParams 的能力位
// （2026 车装主动空力），物理与车壳一起换，不需要这个变量。
std::optional<CarAppearance> ForcedAppearance() {
    static const std::optional<CarAppearance> forced = [] {
        const char* raw = std::getenv("APEX_CAR_APPEARANCE");
        if (raw == nullptr) return std::optional<CarAppearance>{};
        if (std::strcmp(raw, "2026") == 0) return std::optional<CarAppearance>{CarAppearance::F1_2026};
        if (std::strcmp(raw, "2025") == 0) return std::optional<CarAppearance>{CarAppearance::F1_2025};
        std::fprintf(stderr, "render: APEX_CAR_APPEARANCE=%s 不认识（只认 2025 / 2026），按车辆自身赛季画\n",
                     raw);
        return std::optional<CarAppearance>{};
    }();
    return forced;
}

}  // namespace

bool DrawCarVisual(IRenderer& renderer, CarAppearance appearance, const CarDrawInput& input,
                   const Color& tint) {
    if (const auto forced = ForcedAppearance()) appearance = *forced;
    Asset& asset = Ensure(renderer, appearance);
    if (!asset.ok) return false;

    // 车身：刚体挂在底盘上，「地面平面」沉到轮胎接地面。
    Transform body = input.chassis;
    body.position += TransformDirection(input.chassis, Vec3{0.f, -input.bodyDrop, 0.f});

    if (input.shadowGrounded && renderer.ShadowsEnabled()) {
        for (MeshHandle mesh : asset.body) {
            renderer.DrawMeshShadow(mesh, body, input.shadowGroundY,
                                    Color{0.f, 0.f, 0.f, 0.32f});
        }
    }
    for (MeshHandle mesh : asset.body) {
        renderer.DrawMesh(mesh, body, tint, asset.paint, false, true);
    }

    for (int i = 0; i < kWheelCount; ++i) {
        Quat rotation = input.chassis.rotation;
        if (i < 2) rotation = rotation * Quat::FromAxisAngle(Vec3{0.f, 1.f, 0.f}, input.steerRad);
        rotation = rotation * Quat::FromAxisAngle(Vec3{1.f, 0.f, 0.f}, input.spinRad);

        // 轮心离地 = 该轮自己的半径，接地面统一落在物理轮半径那条线上：
        // bottom = hubY - r = -suspLen - wheelRadius，与车身的 bodyDrop 对齐。
        const float hubY = -input.suspensionLength[static_cast<std::size_t>(i)] +
                           (asset.radius[static_cast<std::size_t>(i)] - input.wheelRadius);
        Transform wheel;
        wheel.position = TransformPoint(
            input.chassis, Vec3{asset.hub[static_cast<std::size_t>(i)].x, hubY,
                                asset.hub[static_cast<std::size_t>(i)].z});
        wheel.rotation = rotation;
        for (MeshHandle mesh : asset.wheels[static_cast<std::size_t>(i)]) {
            renderer.DrawMesh(mesh, wheel, tint, asset.rubber, false, true);
        }
    }
    return true;
}

bool CarVisualLoaded(CarAppearance appearance) { return StateFor(appearance).ok; }

void CarVisualExtent(CarAppearance appearance, float& length, float& width, float& height) {
    const Asset& asset = StateFor(appearance);
    length = asset.length;
    width = asset.width;
    height = asset.height;
}

const char* CarAppearanceName(CarAppearance appearance) {
    return appearance == CarAppearance::F1_2026 ? "F1 2026" : "F1 2025";
}

}  // namespace apex
