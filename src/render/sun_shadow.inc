::Matrix ModelMatrix(const Transform& transform) {
    float m[16];
    TransformToMatrix(transform, m);
    return {m[0],m[1],m[2],m[3],m[4],m[5],m[6],m[7],
            m[8],m[9],m[10],m[11],m[12],m[13],m[14],m[15]};
}

// Reject only if the entire local box is outside one homogeneous clip plane.
// Includes rotated, reflected and non-uniformly scaled instances.
bool OutsideClip(const ::BoundingBox& box, ::Matrix clip) {
    const auto centre = Vector3Scale(Vector3Add(box.min, box.max), .5f);
    const auto extent = Vector3Scale(Vector3Subtract(box.max, box.min), .5f);
    auto outside = [&](float a, float b, float c, float d) {
        return a*centre.x + b*centre.y + c*centre.z + d +
            std::fabs(a)*extent.x + std::fabs(b)*extent.y + std::fabs(c)*extent.z < 0.f;
    };
    for (float sign : {-1.f, 1.f}) {
        if (outside(clip.m3+sign*clip.m0, clip.m7+sign*clip.m4,
                    clip.m11+sign*clip.m8, clip.m15+sign*clip.m12) ||
            outside(clip.m3+sign*clip.m1, clip.m7+sign*clip.m5,
                    clip.m11+sign*clip.m9, clip.m15+sign*clip.m13) ||
            outside(clip.m3+sign*clip.m2, clip.m7+sign*clip.m6,
                    clip.m11+sign*clip.m10, clip.m15+sign*clip.m14)) return true;
    }
    return false;
}

struct MeshDraw {
    MeshHandle mesh;
    Transform transform;
    Color tint;
    TextureHandle texture;
    bool baked, twoSided;
};

// Frame-local geometry is replayed from the same transforms as the colour
// pass. rlUnloadFramebuffer owns the attached depth texture.
struct SunShadow {
    ::RenderTexture target{};
    ::Shader mask{};
    ::Matrix vp{};
    std::unordered_map<MeshHandle, ::BoundingBox> bounds;
    std::vector<MeshDraw> draws;

    void init() {
        const auto fs=std::string(kVersion)+R"GLSL(
in vec2 uv;
uniform sampler2D texture0;
out vec4 finalColor;
void main(){
    if(texture(texture0,uv).a<.36) discard;
    finalColor=vec4(1.);
}
)GLSL";
        mask=LoadShaderFromMemory((std::string(kVersion)+kSurfaceVertex).c_str(),fs.c_str());
        if (!mask.id || mask.id==rlGetShaderIdDefault()) {
            std::fprintf(stderr,"render: depth shader failed; using contact shadows\n");
            mask={};
            return;
        }
        int size = 1536;
        if (const char* preset = std::getenv("RUSH_SHADOW_SIZE")) {
            const std::string value(preset);
            if (value == "1024") size = 1024;
            else if (value == "2048") size = 2048;
            else if (value != "1536") std::fprintf(stderr, "render: invalid shadow size; using 1536\n");
        }
        target.id = rlLoadFramebuffer();
        if (!target.id) {
            std::fprintf(stderr, "render: sun FBO allocation failed; using contact shadows\n");
            return;
        }
        target.texture = {0,size,size,1,0};
        target.depth = {rlLoadTextureDepth(size,size,false),size,size,1,19};
        rlFramebufferAttach(target.id,target.depth.id,RL_ATTACHMENT_DEPTH,RL_ATTACHMENT_TEXTURE2D,0);
        if (!target.depth.id || !rlFramebufferComplete(target.id)) {
            std::fprintf(stderr,"render: sun depth buffer unavailable; using contact shadows\n");
            rlUnloadFramebuffer(target.id);
            target = {};
        }
    }

    void render(const ::Camera3D& camera, const float* sun,
                const std::unordered_map<MeshHandle,::Model>& models,
                const std::unordered_map<TextureHandle,::Texture2D>& textures) {
        const auto dir = Vector3Normalize({sun[0],sun[1],sun[2]});
        const auto forward = Vector3Normalize(Vector3Subtract(camera.target,camera.position));
        auto centre = Vector3Add(camera.position, Vector3Scale(forward, 12.f));
        const ::Vector3 up = std::fabs(dir.y)>.99f ? ::Vector3{0,0,1} : ::Vector3{0,1,0};
        // Snap in the sun plane to keep static silhouettes stable as the
        // camera translates. Keep depth continuous along the light axis.
        constexpr float span = 64.f;
        const float texel = span / target.depth.width;
        const auto right = Vector3Normalize(Vector3CrossProduct(up, dir));
        for (auto axis : {right, Vector3CrossProduct(dir, right)}) {
            const float offset = Vector3DotProduct(centre, axis);
            centre = Vector3Add(centre, Vector3Scale(axis, std::round(offset / texel) * texel - offset));
        }
        const auto eye = Vector3Add(centre, Vector3Scale(dir, 80.f));
        BeginTextureMode(target);
        ClearBackground(::Color{255,255,255,255});
        BeginMode3D({eye,centre,up,span,CAMERA_ORTHOGRAPHIC});
        const auto projection = MatrixOrtho(-span/2,span/2,-span/2,span/2,0.1,160);
        rlSetMatrixProjection(projection);
        vp = MatrixMultiply(rlGetMatrixModelview(),projection);
        rlDisableBackfaceCulling();
        for (const auto& draw : draws) {
            auto it = models.find(draw.mesh);
            if (it==models.end()) continue;
            const auto world = ModelMatrix(draw.transform);
            if (OutsideClip(bounds.at(draw.mesh), MatrixMultiply(world, vp))) continue;
            auto material=it->second.materials[0];
            auto& base=material.maps[MATERIAL_MAP_ALBEDO].texture;
            const auto previous=base;
            if (const auto tex=textures.find(draw.texture); tex!=textures.end() && !draw.baked) {
                material.shader=mask;
                base=tex->second;
            }
            ::DrawMesh(it->second.meshes[0],material,world);
            base=previous;
        }
        rlEnableBackfaceCulling();
        EndMode3D();
        EndTextureMode();
    }
};
