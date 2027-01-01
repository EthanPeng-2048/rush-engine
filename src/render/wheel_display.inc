// A compact seven-segment gear indicator and shift lights on the rim plane.
// Draw only on the selected onboard car. The display follows steering lock.
static void DrawWheelDisplay(IRenderer& renderer, const Transform& rim, const Vec3& column,
                             int gear, float rpm) {
    const auto line = [&](float x,float y,float u,float v,Color color) {
        renderer.DrawLine3D(TransformPoint(rim,column+Vec3{-x,y,-.030f}),
                            TransformPoint(rim,column+Vec3{-u,v,-.030f}),color);
    };
    constexpr int digits[]{63,6,91,79,102,109,125,7,127,111};
    constexpr float segments[][4]{{-1,2,1,2},{1,2,1,0},{1,0,1,-2},{1,-2,-1,-2},
                                   {-1,-2,-1,0},{-1,0,-1,2},{-1,0,1,0}};
    const int bits = gear>0 && gear<=9 ? digits[gear] : 80;
    for (int i=0;i<7;++i) if (bits & (1<<i)) {
        const auto& s = segments[i];
        for (int k=-1;k<=1;++k) {
            float x = s[0]==s[2] ? k*.001f : 0.f;
            float y = .009f+(s[1]==s[3] ? k*.001f : 0.f);
            line(x+s[0]*.011f,y+s[1]*.011f,x+s[2]*.011f,y+s[3]*.011f,Color::White());
        }
    }
    for (int i=0;i<15;++i) {
        const float x = (i-7)*.008f;
        const Color lamp = rpm<6500+400*i ? Color{.18f,.19f,.2f,1} :
                           i<5 ? Color::Green() : i<10 ? Color::Red() : Color{.5f,.7f,1,1};
        for(int j=0;j<3;++j) line(x-.003f,.043f+j*.001f,x+.003f,.043f+j*.001f,lamp);
    }
}
