// Short, decorrelated early returns from grandstands. All storage is
// prepared off the audio thread. The two noise bands represent a distant
// crowd; a shared slow envelope prevents independent stereo hiss.
struct Trackside {
    OnePoleLag proximity, swell;
    Biquad returnFilter, low[2], high[2];
    std::unique_ptr<INoiseSource> noise;
    std::vector<float> line;
    size_t cursor = 0, delayL = 0, delayR = 0;
    float crowdGain = 0.f, reflectionGain = 0.f;

    void Prepare(float sr, const AudioTables& tables) {
        ParamSet params(tables);
        crowdGain = params.Opt("trackside.crowd", .045f);
        reflectionGain = params.Opt("trackside.reflection", .13f);
        delayL = static_cast<size_t>(.071f * sr);
        delayR = static_cast<size_t>(.103f * sr);
        line.resize(delayR+1);
        proximity.Configure(sr,.16,.36);
        swell.Configure(sr,.045,.27);
        returnFilter.Configure(FilterType::LowPass, sr, 2850.f, .72f);
        for (int side=0; side<2; ++side) {
            low[side].Configure(FilterType::BandPass,sr,510.f+side*58.f,1.45f);
            high[side].Configure(FilterType::BandPass,sr,1260.f+side*98.f,1.8f);
        }
        noise = MakeWhiteNoise(0x914be74u);
        Reset();
    }
    void Reset() {
        cursor = 0;
        std::fill(line.begin(),line.end(),0.f);
        proximity.Reset(0.f);
        swell.Reset(0.f);
        returnFilter.Reset();
        for (int side=0; side<2; ++side) {
            low[side].Reset();
            high[side].Reset();
        }
        noise->Reset(0x914be74u);
    }
    void Mix(float target, float engine, float windGain, float& l, float& r) {
        const float amount = proximity.Process(std::clamp(target,0.f,1.f));
        line[cursor] = returnFilter.Process(engine);
        const float level = crowdGain*windGain*amount*(.6f+.4f*swell.Process(noise->Next()*18.f));
        auto channel = [&](int side, size_t delay) {
            const float n = noise->Next();
            const float crowd = low[side].Process(n)+.54f*high[side].Process(n);
            const auto tap = cursor >= delay ? cursor-delay : cursor+line.size()-delay;
            return level*crowd + amount*reflectionGain*line[tap];
        };
        l += channel(0,delayL);
        r += channel(1,delayR);
        if (++cursor == line.size()) cursor = 0;
    }
};
