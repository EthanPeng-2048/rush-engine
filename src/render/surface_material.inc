// Companion maps are linear data. Keep them separate from sRGB albedo.
struct SurfaceMaps {
    ::Texture2D normal{}, arm{};
    SurfaceFinish finish{};
    void unload() const {
        if (normal.id) UnloadTexture(normal);
        if (arm.id) UnloadTexture(arm);
    }
};

SurfaceMaps SurfaceDetail(const TextureData& src) {
    const int w = src.width, h = src.height;
    auto upload = [](const unsigned char* pixels, int width, int height, int levels = 1) {
        ::Image img{const_cast<unsigned char*>(pixels), width, height, levels,
                    PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
        auto tex = LoadTextureFromImage(img);
        if (tex.id && width > 1 && height > 1) {
            if (levels == 1) GenTextureMipmaps(&tex);
            SetTextureFilter(tex, TEXTURE_FILTER_TRILINEAR);
#ifndef __EMSCRIPTEN__
            SetTextureFilter(tex, TEXTURE_FILTER_ANISOTROPIC_4X);
#endif
        }
        return tex;
    };
    // Untagged props and paint have no trustworthy height information.
    // Flat tangent normal, dielectric, unoccluded.
    const unsigned char flat[] = {128, 128, 255, 255};
    const unsigned char matte[] = {255, 185, 0, 255};
    return {src.normalGL ? upload(src.normalGL,w,h,src.mipLevels) : upload(flat,1,1),
            src.arm ? upload(src.arm,w,h,src.mipLevels) : upload(matte,1,1), src.finish};
}

#if defined(__EMSCRIPTEN__)
constexpr auto kVersion = "#version 300 es\nprecision highp float;\nprecision highp sampler2D;\n";
#else
constexpr auto kVersion = "#version 330\n";
#endif

constexpr auto kSurfaceVertex = R"GLSL(
in vec3 vertexPosition;
in vec3 vertexNormal;
in vec2 vertexTexCoord;
in vec4 vertexColor;
uniform mat4 mvp, matModel, matNormal;
out vec3 fragPos, fragNormal;
out vec2 uv;
out vec4 tint;
void main(){
    fragPos=(matModel*vec4(vertexPosition,1)).xyz;
    fragNormal=mat3(matNormal)*vertexNormal;
    uv=vertexTexCoord;
    tint=vertexColor;
    gl_Position=mvp*vec4(vertexPosition,1);
}
)GLSL";

constexpr auto kSurfaceFragment = R"GLSL(
in vec3 fragPos, fragNormal;
in vec2 uv;
in vec4 tint;
uniform sampler2D texture0, detailMap, armMap, sunDepth;
uniform mat4 sunVP;
uniform int shadows, finish;
// Matches SurfaceFinish in render.cppm.
const int turf=1, pavement=2, kerb=3, wire=4;
float fieldHash(vec2 p) {
    vec3 q=fract(p.xyx*vec3(.1031,.103,.0973));
    q+=dot(q,q.yzx+33.33);
    return fract((q.x+q.y)*q.z);
}
float field(vec2 p) {
    vec2 i=floor(p), f=fract(p);
    f=f*f*(3.-2.*f);
    return mix(mix(fieldHash(i),fieldHash(i+vec2(1,0)),f.x),
               mix(fieldHash(i+vec2(0,1)),fieldHash(i+1.),f.x),f.y);
}
uniform vec4 colDiffuse;
uniform vec3 viewPos, fogColor, lightDir, lightColor, ambientColor, skyTop, skyBottom;
uniform float fogDensity, lightIntensity;
out vec4 finalColor;

float visibility(){
    if(shadows==0) return 1.;
    vec3 p=(sunVP*vec4(fragPos,1)).xyz*.5+.5;
    vec2 texel=1./vec2(textureSize(sunDepth,0));
    vec2 dx=dFdx(p.xy), dy=dFdy(p.xy);
    float det=dx.x*dy.y-dx.y*dy.x;
    vec2 dz=vec2(dFdx(p.z),dFdy(p.z));
    vec2 slope=vec2(0);
    if(abs(det)>1e-12)
        slope=(dz.x*vec2(dy.y,-dy.x)+dz.y*vec2(-dx.y,dx.x))/det;
    float fade=smoothstep(.43,.495,max(abs(p.x-.5),abs(p.y-.5)));
    if(fade>=1. || p.z<=0. || p.z>=1.) return 1.;
    float hits=0.;
    for(int y=-1;y<=1;y++) for(int x=-1;x<=1;x++){
        vec2 q=(floor(p.xy/texel)+vec2(x,y)+.5)*texel;
        float z=p.z+dot(slope,q-p.xy);
        hits+=step(textureLod(sunDepth,q,0.).r+.000004,z);
    }
    return 1.-.55*min(lightIntensity,1.)*(1.-fade)*hits/9.;
}

vec3 unitVector(vec3 a){return a*inversesqrt(max(dot(a,a),1e-16));}
void main(){
    vec4 base=tint*colDiffuse;
    vec3 color=base.rgb;
    float sun=visibility();
#ifndef VERTEX_ONLY
    vec4 albedo=texture(texture0,uv);
    vec3 detail=texture(detailMap,uv).rgb;
    vec3 arm=texture(armMap,uv).rgb;
#ifdef BAKED
    if (finish==turf) {
        // Blend two incommensurate footprints. Rotate the second tangent
        // normal back too, so the highlight follows the visible leaves.
        mat2 rot=mat2(.8,.6,-.6,.8);
        vec2 alt=rot*uv*1.417+vec2(.31,.73);
        float blend=smoothstep(.16,.84,field(fragPos.xz*.24));
        float growth=field(fragPos.xz*.046)-.5;
        vec3 other=texture(detailMap,alt).rgb;
        other.xy=transpose(rot)*(other.xy-.5)+.5;
        albedo.rgb=mix(albedo.rgb,texture(texture0,alt).rgb,blend);
        albedo.rgb*=1.+growth*vec3(.5,.24,.13);
        detail=mix(detail,other,blend);
        arm=mix(arm,texture(armMap,alt).rgb,blend);
    } else if (finish==pavement || finish==kerb) {
        // Fine aggregate fades naturally through mip levels at grazing angles.
        vec2 fine=uv*3.73+vec2(.21,.49);
        detail.xy+=(texture(detailMap,fine).xy-.502)*.58;
        if (finish==kerb) {
            float phase=uv.y*2.5;
            float fade=1.-smoothstep(.06,.4,fwidth(phase));
            float groove=pow(max(0.,cos(phase*6.283185)),18.)*fade;
            detail.y-=sin(phase*6.283185)*.10*fade;
            albedo.rgb*=1.-.31*groove;
        } else {
            albedo.rgb*=.93+.14*field(fragPos.xz*.26);
        }
    }
#endif
    base.rgb*=albedo.rgb;
    vec3 px=dFdx(fragPos), py=dFdy(fragPos);
    vec2 tx=dFdx(uv), ty=dFdy(uv);
    vec3 N=unitVector(fragNormal);
    if(dot(N,N)<.5) N=unitVector(cross(px,py));
    vec3 a=cross(py,N), b=cross(N,px);
    vec3 T=a*tx.x+b*ty.x, B=a*tx.y+b*ty.y;
    float inv=inversesqrt(max(max(dot(T,T),dot(B,B)),1e-16));
    vec2 xy=(detail.rg*255.-128.)/127.;
    vec3 n=unitVector(N*(2.*detail.b-1.)+inv*(T*xy.x+B*xy.y));
    vec3 L=unitVector(lightDir), V=unitVector(viewPos-fragPos), H=unitVector(L+V);
    float nl=max(dot(n,L),0.), nv=max(dot(n,V),0.), nh=max(dot(n,H),0.);
    float rough=max(.18,arm.g), a2=pow(rough,4.);
    float denom=nh*nh*(a2-1.)+1.;
    float D=a2/(3.141593*denom*denom);
    float k=(rough+1.)*(rough+1.)/8.;
    vec3 linear=pow(base.rgb,vec3(2.2));
    vec3 f0=mix(vec3(.04),linear,arm.b);
    vec3 F=f0+(1.-f0)*pow(clamp(1.-dot(V,H),0.,1.),5.);
    vec3 gloss=D*F*nl/(4.*mix(nl,1.,k)*mix(nv,1.,k));
    vec3 direct=lightColor*lightIntensity*sun;
#ifdef BAKED
    // Keep baked diffuse, modulate only by the change from the base normal.
    color=base.rgb*(1.-arm.b)*arm.r*sun*max(0.,1.+lightIntensity*(nl-max(dot(N,L),0.)))+direct*gloss;
#else
    if (finish==wire) {
        // Wire bays are replayed after opaque geometry. Mip alpha gives
        // continuous coverage even when individual strands are subpixel.
        base.a *= albedo.a;
    } else if(albedo.a<.36) discard;
    float hemisphere=.68+.32*clamp(n.y*.75+.4,0.,1.);
    vec3 radiance=linear*(1.-arm.b)*(ambientColor*hemisphere*arm.r+direct*nl*(1.-F))+direct*gloss;
    // Analytical sky reflection. The same map colours drive the sky
    // gradient and specular environment. Rough surfaces blur the horizon.
    float elevation=reflect(-V,n).y;
    vec3 sky=mix(skyBottom,skyTop,smoothstep(0.,1.,elevation));
    vec3 reflected=mix(ambientColor*.25,pow(sky,vec3(2.2)),
                       smoothstep(-rough,rough,elevation));
    vec3 fresnel=f0+(max(vec3(1.-rough),f0)-f0)*pow(clamp(1.-nv,0.,1.),5.);
    radiance+=reflected*fresnel*arm.r*(1.-rough)*.62;
    // Smooth shoulder above diffuse white; preserve colour ratios.
    float peak=max(max(radiance.r,radiance.g),radiance.b);
    if(peak>.8) radiance*=(1.-.2*exp(-5.*(peak-.8)))/peak;
    color=pow(max(radiance,vec3(0)),vec3(1./2.2));
#endif
#else
    color*=sun;
#endif
    float dist=length(viewPos-fragPos)*fogDensity;
    finalColor=vec4(mix(fogColor,color,exp(-dist*dist)),base.a);
}
)GLSL";

::Shader SurfaceShader(const char* variant) {
    auto shader=LoadShaderFromMemory((std::string(kVersion)+kSurfaceVertex).c_str(),
                                    (std::string(kVersion)+variant+kSurfaceFragment).c_str());
    if (shader.id && shader.id!=rlGetShaderIdDefault()) {
        shader.locs[SHADER_LOC_MAP_METALNESS]=GetShaderLocation(shader,"armMap");
        shader.locs[SHADER_LOC_MAP_NORMAL]=GetShaderLocation(shader,"detailMap");
        shader.locs[SHADER_LOC_MAP_OCCLUSION]=GetShaderLocation(shader,"sunDepth");
    }
    return shader;
}

// Lookup once after link. Optimized-out uniforms have location -1.
struct SurfaceUniforms {
    ::Shader shader;
    int view, fog, density, light, color, intensity, ambient, shadows, sunVP, skyTop, skyBottom;
    explicit SurfaceUniforms(::Shader s)
        : shader(s), view(GetShaderLocation(s, "viewPos")), fog(GetShaderLocation(s, "fogColor")),
          density(GetShaderLocation(s, "fogDensity")), light(GetShaderLocation(s, "lightDir")),
          color(GetShaderLocation(s, "lightColor")), intensity(GetShaderLocation(s, "lightIntensity")),
          ambient(GetShaderLocation(s, "ambientColor")), shadows(GetShaderLocation(s, "shadows")),
          sunVP(GetShaderLocation(s, "sunVP")), skyTop(GetShaderLocation(s, "skyTop")),
          skyBottom(GetShaderLocation(s, "skyBottom")) {}
};
