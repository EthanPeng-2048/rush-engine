module;
#include <algorithm>
#include <cstdint>
#include <vector>

// STB_IMAGE_STATIC keeps this copy internal: raylib ships its own stb_image
// implementation and would otherwise collide at link time.
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

module rush.engine.render;
import rush.engine.core;

namespace apex {

TextureData TexturePyramid::Prepare(TextureData source) {
    const int w = source.width, h = source.height;
    if (w <= 1 || h <= 1 || (w & (w - 1)) || (h & (h - 1)) || source.mipLevels != 1)
        return source;
    std::size_t bytes = 0;
    for (int x = w, y = h;; x = std::max(1, x / 2), y = std::max(1, y / 2)) {
        bytes += static_cast<std::size_t>(x) * y * 4;
        if (x == 1 && y == 1) break;
        ++source.mipLevels;
    }
    auto build = [&](const uint8_t*& pixels, std::vector<uint8_t>& buffer) {
        if (!pixels) return;
        buffer.resize(bytes);
        std::copy_n(pixels, static_cast<std::size_t>(w) * h * 4, buffer.data());
        pixels = buffer.data();
        auto* src = buffer.data();
        for (int x = w, y = h; x > 1 || y > 1;) {
            const int nx = std::max(1, x / 2), ny = std::max(1, y / 2);
            auto* dst = src + static_cast<std::size_t>(x) * y * 4;
            const int dx = x > 1 ? 4 : 0, dy = y > 1 ? x * 4 : 0;
            for (int row = 0; row < ny; ++row) {
                for (int col = 0; col < nx; ++col) {
                    const auto* a = src + (static_cast<std::size_t>(row) * x + col) * 8;
                    for (int c = 0; c < 4; ++c) {
                        dst[(row * nx + col) * 4 + c] = static_cast<uint8_t>(
                            (a[c] + a[dx+c] + a[dy+c] + a[dx+dy+c] + 2) / 4);
                    }
                }
            }
            src = dst;
            x = nx;
            y = ny;
        }
    };
    build(source.pixels, maps_[0]);
    build(source.normalGL, maps_[1]);
    build(source.arm, maps_[2]);
    return source;
}

TextureData DecodeTexture(const std::vector<uint8_t>& compressed) {
    TextureData out;
    if (compressed.empty()) return out;
    int width = 0, height = 0, comp = 0;
    // Force RGBA8 so CreateTexture's PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 path
    // never needs a format conversion.
    unsigned char* pixels = stbi_load_from_memory(
        compressed.data(), static_cast<int>(compressed.size()), &width, &height, &comp, 4);
    if (!pixels || width <= 0 || height <= 0) {
        if (pixels) stbi_image_free(pixels);
        return out;
    }
    out.width = width;
    out.height = height;
    out.pixels = pixels;
    return out;
}

void FreeTexturePixels(const uint8_t* pixels) {
    stbi_image_free(const_cast<uint8_t*>(pixels));
}

}  // namespace apex
