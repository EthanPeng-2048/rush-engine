module;
#include <cstddef>
#include <cstdint>
#include <vector>

module rush.engine.track;

// 合并分块。raylib 后端把索引强转 unsigned short，单 mesh 超过 65535 顶点就会
// 静默截断——v2 的树"只按尺寸分两个桶、>4.5k 棵静默丢"就是这个坑。这里把分块
// 变成机制：任何大网格（条带、树、props）都走同一个上限。

namespace apex {

namespace {

void AppendVertex(MeshData& mesh, const Vec3& p, const Vec3& n, float u, float v,
                  const Color& color) {
    mesh.positions.push_back(p);
    mesh.normals.push_back(n);
    mesh.uvs.push_back(u);
    mesh.uvs.push_back(v);
    mesh.colors.push_back(static_cast<uint8_t>(Clampf(color.r, 0.f, 1.f) * 255.f + 0.5f));
    mesh.colors.push_back(static_cast<uint8_t>(Clampf(color.g, 0.f, 1.f) * 255.f + 0.5f));
    mesh.colors.push_back(static_cast<uint8_t>(Clampf(color.b, 0.f, 1.f) * 255.f + 0.5f));
    mesh.colors.push_back(static_cast<uint8_t>(Clampf(color.a, 0.f, 1.f) * 255.f + 0.5f));
}

}  // namespace

MeshChunker::MeshChunker(size_t maxVertices) : maxVertices_(maxVertices ? maxVertices : 60000) {}

uint32_t MeshChunker::Push(const Vec3& position, const Vec3& normal, float u, float v,
                           const Color& color) {
    if (WouldOverflow(1)) {
        chunks_.push_back(std::move(current_));
        current_ = MeshData{};
    }
    const uint32_t index = static_cast<uint32_t>(current_.positions.size());
    AppendVertex(current_, position, normal, u, v, color);
    return index;
}

void MeshChunker::PushTriangle(uint32_t a, uint32_t b, uint32_t c) {
    current_.indices.push_back(a);
    current_.indices.push_back(b);
    current_.indices.push_back(c);
}

bool MeshChunker::WouldOverflow(size_t extra) const {
    return current_.positions.size() + extra > maxVertices_;
}

void MeshChunker::Reserve(size_t vertices) {
    if (vertices == 0 || !WouldOverflow(vertices)) return;
    if (!current_.positions.empty()) {
        chunks_.push_back(std::move(current_));
        current_ = MeshData{};
    }
}

std::vector<MeshData> MeshChunker::Flush() {
    if (!current_.positions.empty()) {
        chunks_.push_back(std::move(current_));
        current_ = MeshData{};
    }
    std::vector<MeshData> out = std::move(chunks_);
    chunks_.clear();
    return out;
}

}  // namespace apex
