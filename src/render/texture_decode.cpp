module;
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
