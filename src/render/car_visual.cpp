// 车模外观：把 tools/make_car_visuals.py 烘出来的两份资产变成引擎里的 draw。
//
// 三件在这里发生的事，每件都有它必须这样而不更简单的理由：
//
// 1. **资产是二进制文件，不是头文件**。2026 那台是 209,128 三角面 /
//    126,453 顶点；写成 C++ 数组会是一个 ~20 MB 的 TU，编译期代价比读一次文件
//    大三个数量级。路径走 core 的 DataPath（构建时定根目录）。
//
// 2. CVB v3 按材质与运动分块，含 UV、颜色、ARM 和切线空间法线。旧版使用顶点色和常量材质。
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
constexpr std::uint32_t kCvbVersion = 3;
constexpr int kWheelCount = 4;

struct Part { MeshHandle mesh; TextureHandle texture; };

struct Asset {
    bool attempted = false;
    bool ok = false;
    std::vector<TextureHandle> materials;
    std::vector<Part> body;
    // CVB3 roles 5..8 wishbones, 9..12 uprights, 13/14 aero,
    // 15 steering, 16 helmet, 17/18 sleeves. Indexed by on-disk role.
    std::array<std::vector<Part>, 19> rig;
    std::array<std::vector<Part>, kWheelCount> wheels;
    std::array<Vec3, kWheelCount> hub{};
    std::array<float, kWheelCount> radius{};
    float length = 0.f;
    float width = 0.f;
    float height = 0.f;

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

    bool Finished() const { return offset_ == bytes_.size(); }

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

TextureHandle ReadMaterial(Reader& reader, IRenderResources& renderer, bool hasNormal) {
    auto image = [&]() -> TextureData {
        std::uint32_t size = 0;
        if (!reader.U32(size) || size == 0 || size > 32u*1024*1024) return {};
        std::vector<std::uint8_t> bytes(size);
        if (!reader.Bytes(bytes.data(), size)) return {};
        return DecodeTexture(bytes);
    };
    auto base = image();
    auto arm = image();
    auto normal = hasNormal ? image() : TextureData{};
    const bool valid = !hasNormal || (normal.pixels && normal.width==base.width &&
                                      normal.height==base.height);
    TextureHandle result = kInvalidTexture;
    if (valid && base.pixels && arm.pixels && base.width == arm.width && base.height == arm.height) {
        base.arm = arm.pixels;
        base.normalGL = normal.pixels;
        result = renderer.CreateTexture(base);
    }
    if (base.pixels) FreeTexturePixels(base.pixels);
    if (arm.pixels) FreeTexturePixels(arm.pixels);
    if (normal.pixels) FreeTexturePixels(normal.pixels);
    return result;
}

// 一个 slab → 一个 GPU mesh。索引在烘的时候已经保证 ≤ 65535 个顶点（后端只有
// unsigned short 索引，超了会静默回卷）。
bool ReadPart(Reader& reader, std::uint32_t vertexCount, std::uint32_t indexCount,
              IRenderResources& renderer, std::vector<Part>& out, TextureHandle texture, bool hasUV) {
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
    if (hasUV) {
        data.uvs.resize(vertexCount * 2);
        if (!reader.Floats(data.uvs.data(), data.uvs.size())) return false;
    }
    if (!reader.Bytes(data.colors.data(), data.colors.size())) return false;
    for (std::uint32_t i = 0; i < indexCount; ++i) {
        std::uint16_t index = 0;
        if (!reader.U16(index)) return false;
        if (index >= vertexCount) return false;   // 越界索引 = 资产坏了，别上传
        data.indices[i] = index;
    }
    out.push_back({renderer.CreateMesh(data), texture});
    return out.back().mesh != kInvalidMesh;
}

bool Load(IRenderResources& renderer, Asset& asset, CarAppearance appearance) {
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
    if (!reader.U32(version) || (version < 1 || version > kCvbVersion)) {
        std::fprintf(stderr, "render: %s 版本 %u 不认识（期望 %u）\n", path.c_str(), version,
                     kCvbVersion);
        return false;
    }
    if (!reader.U32(partCount) || !reader.U32(wheelCount) || !partCount || partCount > 1024 || wheelCount != kWheelCount) {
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
    auto& materials = asset.materials;
    if (version >= 2) {
        std::uint32_t count = 0;
        if (!reader.U32(count) || !count || count > 128) return false;
        for (std::uint32_t i = 0; i < count; ++i) {
            auto tex = ReadMaterial(reader, renderer, version >= 3);
            if (!tex) return false;
            materials.push_back(tex);
        }
    } else {
        const std::uint8_t white[4] = {255,255,255,255};
        for (auto roughness : {90,210}) {
            const std::uint8_t arm[4] = {255,static_cast<std::uint8_t>(roughness),0,255};
            auto texture = renderer.CreateTexture({1,1,white,nullptr,arm});
            if (texture == kInvalidTexture) return false;
            materials.push_back(texture);
        }
    }
    for (std::uint32_t part = 0; part < partCount; ++part) {
        std::uint32_t role = 0, vertexCount = 0, indexCount = 0;
        if (!reader.U32(role) || !reader.U32(vertexCount) || !reader.U32(indexCount)) {
            std::fprintf(stderr, "render: %s 第 %u 个部件的表头被截断\n", path.c_str(), part);
            return false;
        }
        if (role >= (version == 3 ? asset.rig.size() : kWheelCount + 1U) || !vertexCount || vertexCount > 65535 ||
            !indexCount || indexCount > 3000000 || indexCount % 3 != 0) {
            std::fprintf(stderr, "render: %s 第 %u 个部件字段非法（role=%u indices=%u）\n",
                         path.c_str(), part, role, indexCount);
            return false;
        }
        std::vector<Part>& target =
            role == 0 ? asset.body : role <= 4 ? asset.wheels[role - 1] : asset.rig[role];
        std::uint32_t material = role == 0 ? 0 : 1;
        if ((version >= 2 && !reader.U32(material)) || material >= materials.size() ||
            !ReadPart(reader, vertexCount, indexCount, renderer, target, materials[material], version >= 2)) {
            std::fprintf(stderr, "render: %s 第 %u 个部件几何被截断\n", path.c_str(), part);
            return false;
        }
    }
    if (!reader.Finished() || asset.body.empty()) return false;
    for (const auto& wheel : asset.wheels) {
        if (wheel.empty()) return false;
    }
    asset.ok = true;
    return true;
}

Asset& Ensure(IRenderResources& renderer, CarAppearance appearance) {
    Asset& asset = StateFor(appearance);
    if (!asset.attempted && !Load(renderer, asset, appearance)) {
        auto release = [&](const auto& parts) {
            for (const auto& part : parts) {
                if (part.mesh != kInvalidMesh) renderer.DestroyMesh(part.mesh);
            }
        };
        release(asset.body);
        for (const auto& group : asset.rig) release(group);
        for (const auto& wheel : asset.wheels) release(wheel);
        for (const auto texture : asset.materials) renderer.DestroyTexture(texture);
        asset = Asset{};
        asset.attempted = true;
        std::fprintf(stderr, "render: failed to load %s; using fallback\n", FileName(appearance));
    }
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

#include "wheel_display.inc"

CameraDesc MountedCamera(const Transform& chassis, CarAppearance appearance, bool cockpit) {
    if (const auto forced = ForcedAppearance()) appearance = *forced;
    const bool modern = appearance == CarAppearance::F1_2026;
    CameraDesc cam;
    cam.position = TransformPoint(chassis,cockpit ? Vec3{0,modern ? .409f : .341f,.271f}
                                                 : Vec3{0,.895f,-.24f});
    cam.up = TransformDirection(chassis,{0,1,0});
    cam.target = cam.position + TransformDirection(chassis,{0,cockpit ? -.16f : -.34f,1});
    cam.fovYDeg = cockpit ? 71.f : 67.f;
    return cam;
}

void PrepareCarVisual(IRenderResources& resources, CarAppearance appearance) {
    Ensure(resources, ForcedAppearance().value_or(appearance));
}

bool DrawCarVisual(IRenderer& renderer, CarAppearance appearance, const CarDrawInput& input,
                   const Color& tint) {
    if (const auto forced = ForcedAppearance()) appearance = *forced;
    Asset& asset = Ensure(renderer, appearance);
    if (!asset.ok) return false;

    // 车身：刚体挂在底盘上，「地面平面」沉到轮胎接地面。
    Transform body = input.chassis;
    body.position += TransformDirection(input.chassis, Vec3{0.f, -input.bodyDrop, 0.f});

    if (input.shadowGrounded && renderer.ShadowsEnabled()) {
        for (const auto& part : asset.body) {
            renderer.DrawMeshShadow(part.mesh, body, input.shadowGroundY,
                                    Color{0.f, 0.f, 0.f, 0.32f});
        }
    }
    for (const auto& part : asset.body) {
        renderer.DrawMesh(part.mesh, body, tint, part.texture, false, true);
    }

    auto drawGroup = [&](int role, const Transform& pose) {
        for (const auto& p : asset.rig[role])
            renderer.DrawMesh(p.mesh, pose, tint, p.texture, false, true);
    };
    // A hinge is fixed in local car space even when the chassis rolls.
    auto hinge = [&](Vec3 pivot, Vec3 axis, float angle) {
        Transform pose = body;
        pose.rotation = body.rotation * Quat::FromAxisAngle(axis,angle);
        pose.position = TransformPoint(body,pivot) - TransformDirection(pose,pivot);
        return pose;
    };
    if (!asset.rig[15].empty()) {
        const bool modern = appearance == CarAppearance::F1_2026;
        const Vec3 pivot = modern ? Vec3{0,.84f,-2.38f} : Vec3{0,.88f,-2.234f};
        drawGroup(13,hinge(pivot,{1,0,0},input.view.flap*(modern ? -.78f : -.64f)));
        drawGroup(14,hinge({0,.30f,2.36f},{1,0,0},-.35f*input.view.flap));
        const Vec3 column{0,modern ? .687f : .612f,.596f};
        const float angle = Clampf(-input.steerRad*8.f,-2.2f,2.2f);
        const Transform rim = hinge(column,{0,0,1},angle);
        drawGroup(15,rim);
        if (!input.view.cockpit) drawGroup(16,body);
        if (input.view.instruments) DrawWheelDisplay(renderer,rim,column,input.gear,input.rpm);
        // Two equal links give a closed-form elbow on the perpendicular
        // bisector. Bend down toward the footwell, keeping wrists on grips.
        auto sleeve = [&](int role, Vec3 start, Vec3 end) {
            const Vec3 aim = Normalize(end-start);
            const Vec3 axis = Cross({0,0,1},aim);
            const auto q = LengthSq(axis)<1.e-9f ? Quat::Identity() :
                Quat::FromAxisAngle(axis,std::acos(Clampf(aim.z,-1.f,1.f)));
            drawGroup(role,{TransformPoint(body,start),body.rotation*q});
        };
        for (int i=0;i<2;++i) {
            const float x = i ? .134f : -.134f;
            const Vec3 shoulder = column+Vec3{x,-.055f,-.375f};
            const Vec3 wrist = column+Rotate(Quat::FromAxisAngle({0,0,1},angle),{x,0,-.043f});
            const Vec3 chord = wrist-shoulder;
            const Vec3 dir = Normalize(chord);
            const Vec3 bend = Normalize(Vec3{0,-1,0}+dir*dir.y);
            const float depth = std::sqrt(Clampf(.235f*.235f-.25f*LengthSq(chord),0.f,1.f));
            const Vec3 elbow = shoulder+chord*.5f+bend*depth;
            sleeve(18,shoulder,elbow);
            sleeve(17,elbow,wrist);
        }
    }
    for (int i = 0; i < kWheelCount; ++i) {
        Quat rotation = input.chassis.rotation;
        if (i < 2) rotation = rotation * Quat::FromAxisAngle(Vec3{0.f, 1.f, 0.f}, input.steerRad);
        const Quat uprightRotation = rotation;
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
        const Vec3 hub = asset.hub[i];
        drawGroup(9+i,{wheel.position-Rotate(uprightRotation,hub),uprightRotation});
        const float travel = input.bodyDrop + hubY - hub.y;
        const float root = i%2 ? .15f : -.15f;
        drawGroup(5+i,hinge({root,hub.y,hub.z},{0,0,1},
                           std::atan(travel/((i%2 ? .585f : -.585f)-root))));
        // Use the visual hub after interpolation and the physics contact plane.
        // Reusing the previous physics position here makes the patch trail at speed.
        if (renderer.ShadowsEnabled() && LengthSq(input.contactNormal[i]) > 0.5f) {
            const Vec3 normal = Normalize(input.contactNormal[i]);
            const Vec3 side = Normalize(Cross(normal, TransformDirection(input.chassis, {0,0,1})));
            const Vec3 along = Cross(side, normal);
            const Vec3 ground = wheel.position - normal * asset.radius[i];
            renderer.DrawContact(ground, side * 0.33f, along * 0.49f, 0.72f);
            const float inward = i % 2 == 0 ? 1.f : -1.f;
            const float behind = i < 2 ? -1.f : 1.f;
            renderer.DrawContact(ground + side * (inward * 0.67f) + along * (behind * 0.93f),
                                 side * 1.04f, along * 1.65f, 0.32f);
        }
        for (const auto& part : asset.wheels[static_cast<std::size_t>(i)]) {
            renderer.DrawMesh(part.mesh, wheel, tint, part.texture, false, true);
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
