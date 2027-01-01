// A four-metre catch fence bay. Alpha stores coverage, including in the mip
// chain, so the grille gradually disappears before the posts do.
TextureHandle FenceTexture(IRenderResources& renderer) {
    constexpr int w = 512, h = 384;
    std::vector<uint8_t> rgba(w * h * 4), arm(w*h*4,255), normal(w*h*4,255);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const bool post = x < 12;
            const bool cable = y % 96 < 3 || y > h - 5;
            const bool steel = post || cable;
            const int shade = post ? (x < 3 ? 148 : x < 9 ? 75 : 42) : cable ? 78 : 68;
            const int i = 4 * (y * w + x);
            arm[i+1] = post ? 144 : 162;
            arm[i+2] = 175;
            normal[i] = post ? (x<3 ? 68 : x<9 ? 128 : 188) : 128;
            normal[i+1] = cable ? 98 : 128;
            rgba[i] = static_cast<uint8_t>(shade);
            rgba[i+1] = static_cast<uint8_t>(shade+4);
            rgba[i+2] = static_cast<uint8_t>(shade+7);
            rgba[i+3] = steel || (x+y)%16 == 0 || (x+w-y)%16 == 0 ? 255 : 0;
        }
    }
    TextureData data{w, h, rgba.data(),normal.data(),arm.data()};
    data.finish = SurfaceFinish::Wire;
    return renderer.CreateTexture(data);
}

// Three strapped columns under a coloured retaining belt. The panel replaces
// the concrete face, leaving the wall collision line and its offset intact.
TextureHandle TyreTexture(IRenderResources& renderer) {
    constexpr int w = 384, h = 192;
    std::vector<uint8_t> rgba(w*h*4, 255), arm(w*h*4,255), normal(w*h*4, 255);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const int i = 4*(y*w+x);
            const float u = (static_cast<float>(x%128)-63.5f)/64.f;
            const float v = (static_cast<float>(y%64)-31.5f)/32.f;
            const float rim = std::max(0.f, (std::fabs(v)-.72f)*3.5f);
            const bool strap = x%128 < 7;
            const bool belt = y > 35 && y < 152;
            const bool bolt = (x%128-63)*(x%128-63) + (y%64-32)*(y%64-32) < 12;
            const float relief = belt ? .23f : .85f;
            const float nx = u*relief, ny = v*rim*relief;
            const float inv = 1.f/std::sqrt(1.f+nx*nx+ny*ny);
            normal[i] = static_cast<uint8_t>(128.f+127.f*nx*inv);
            normal[i+1] = static_cast<uint8_t>(128.f+127.f*ny*inv);
            normal[i+2] = static_cast<uint8_t>(128.f+127.f*inv);
            arm[i+1] = bolt ? 103 : belt ? 145 : 209;
            arm[i+2] = bolt && belt ? 190 : 0;
            const float rubber = (y%9 < 2 ? 48.f : 65.f)*(1.f-.58f*u*u-.35f*rim);
            const float face = 223.f - 45.f*u*u - (y==36 || y==151 ? 90.f : 0.f);
            for (int c=0; c<3; ++c) {
                const float channel = c==0 ? .25f : c==1 ? .89f : .76f;
                rgba[i+c] = static_cast<uint8_t>(strap ? 27.f : belt ?
                    (bolt ? 176.f : face*channel) : rubber);
            }
        }
    }
    return renderer.CreateTexture({w,h,rgba.data(),normal.data(),arm.data()});
}
