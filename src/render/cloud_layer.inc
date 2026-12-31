// World-direction sky. A dim directional key under a cool grey zenith
// denotes diffuse overcast light. Maps with strong sun keep the clear sky.
struct CloudLayer {
    ::Shader shader{};
    int forward{}, right{}, up{}, horizon{}, zenith{}, sun{}, resolution{};

    void init() {
        constexpr auto fragment = R"GLSL(
uniform vec3 forwardRay, horizontal, vertical, horizon, zenith, sunDir;
uniform vec2 resolution;
out vec4 finalColor;
float hash2(vec2 p) {
    vec3 q=fract(p.xyx*vec3(.1031,.1030,.0973));
    q+=dot(q,q.yzx+33.33);
    return fract((q.x+q.y)*q.z);
}
float noise2(vec2 p) {
    vec2 i=floor(p), f=fract(p);
    f=f*f*(3.-2.*f);
    return mix(mix(hash2(i),hash2(i+vec2(1,0)),f.x),
               mix(hash2(i+vec2(0,1)),hash2(i+1.),f.x),f.y);
}
void main(){
    vec2 uv=gl_FragCoord.xy/resolution*2.-1.;
    vec3 ray=normalize(forwardRay+horizontal*uv.x+vertical*uv.y);
    float h=max(0.,ray.y);
    vec2 p=ray.xz/(h+.12)*1.65;
    float n=0., weight=.52;
    for(int i=0;i<5;i++){
        n+=weight*noise2(p);
        p=mat2(1.64,1.21,-1.21,1.64)*p+vec2(13.5,2.7);
        weight*=.5;
    }
    vec3 sky=mix(horizon,zenith,smoothstep(0.,.68,h));
    float glow=pow(max(0.,dot(ray,sunDir)),10.);
    sky+=smoothstep(.01,.24,h)*(.34*(n-.5)+.13*glow);
    finalColor=vec4(sky,1.);
}
)GLSL";
        shader=LoadShaderFromMemory(nullptr,(std::string(kVersion)+fragment).c_str());
        if (!shader.id || shader.id == rlGetShaderIdDefault()) {
            std::fprintf(stderr,"render: cloud shader unavailable, using gradient sky\n");
            shader={};
            return;
        }
        forward=GetShaderLocation(shader,"forwardRay");
        right=GetShaderLocation(shader,"horizontal");
        up=GetShaderLocation(shader,"vertical");
        horizon=GetShaderLocation(shader,"horizon");
        zenith=GetShaderLocation(shader,"zenith");
        sun=GetShaderLocation(shader,"sunDir");
        resolution=GetShaderLocation(shader,"resolution");
    }

    bool draw(const ::Camera3D& cam, const Environment& e, int w, int h, float tangent) const {
        if (!shader.id || h<=0 || w<=0 || e.sunIntensity>.65f ||
            std::fabs(e.skyTop[2]-e.skyTop[0])>.2f) return false;
        const auto f=Vector3Normalize(Vector3Subtract(cam.target,cam.position));
        const auto r=Vector3Normalize(Vector3CrossProduct(f,cam.up));
        const auto v=Vector3Scale(Vector3CrossProduct(r,f),tangent);
        const auto u=Vector3Scale(r,tangent*w/h);
        const auto light=Vector3Normalize({e.sunDir[0],e.sunDir[1],e.sunDir[2]});
        const float dims[]={static_cast<float>(GetRenderWidth()),static_cast<float>(GetRenderHeight())};
        BeginShaderMode(shader);
        SetShaderValue(shader,forward,&f,SHADER_UNIFORM_VEC3);
        SetShaderValue(shader,right,&u,SHADER_UNIFORM_VEC3);
        SetShaderValue(shader,up,&v,SHADER_UNIFORM_VEC3);
        SetShaderValue(shader,horizon,e.skyBottom,SHADER_UNIFORM_VEC3);
        SetShaderValue(shader,zenith,e.skyTop,SHADER_UNIFORM_VEC3);
        SetShaderValue(shader,sun,&light,SHADER_UNIFORM_VEC3);
        SetShaderValue(shader,resolution,dims,SHADER_UNIFORM_VEC2);
        DrawRectangle(0,0,w,h,::Color{255,255,255,255});
        EndShaderMode();
        return true;
    }
};
