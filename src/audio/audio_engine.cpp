module;
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <expected>
#include <exstl/errors.hpp>
#include <memory>
#include <string>
#include <vector>

module rush.engine.audio;

// 混音核心：把 8 个声源、5 条总线、可替换的限幅器与混响、事件队列、表计装在一起。
//
// 线程模型（设备层只需守两条）：
//   * SetInput / SetNeighbor / PushEvent 可以在游戏线程调用；
//   * RenderInterleaved 只在音频线程（或离线抓取）调用。
// 控制量走双缓冲 + 原子发布索引，事件走单生产者/单消费者环形队列，所以渲染
// 线程从不等锁。
namespace apex {
namespace {

constexpr int kBusCount = static_cast<int>(AudioBus::Count);
constexpr int kEventRing = 64;

float DbFromLinear(float v) { return v <= 1e-7f ? -160.f : 20.f * std::log10(v); }

struct PanGains {
    float left = 0.70710678f;
    float right = 0.70710678f;
};

PanGains EqualPower(float pan) {
    if (pan < -1.f) pan = -1.f;
    if (pan > 1.f) pan = 1.f;
    const float angle = (pan + 1.f) * 0.25f * 3.14159265f;
    PanGains out;
    out.left = std::cos(angle);
    out.right = std::sin(angle);
    return out;
}

#include "trackside.inc"

// Single producer, single mixer. Exchange the spare slot with a dirty bit.
// Neither thread ever writes the other thread's private slot.
template<class T> struct AudioMailbox {
    T slots[3]{};
    int reader = 0, writer = 1;
    std::atomic<int> spare{2};
    void Publish(const T& value) {
        slots[writer] = value;
        writer = spare.exchange(writer | 4, std::memory_order_acq_rel) & 3;
    }
    const T& Read() {
        if (spare.load(std::memory_order_acquire) & 4)
            reader = spare.exchange(reader, std::memory_order_acq_rel) & 3;
        return slots[reader];
    }
    const T& Current() const { return slots[reader]; }
    void Reset() { // Only while stopped.
        for (auto& slot : slots) slot = T{};
        reader = 0;
        writer = 1;
        spare.store(2, std::memory_order_relaxed);
    }
};

}  // namespace

struct AudioEngine::Impl {
    Config config;
    AudioTables tables;
    std::vector<std::unique_ptr<ISoundSource>> sources;
    IEventSink* eventSink = nullptr;
    INeighborSink* neighborSink = nullptr;
    std::unique_ptr<IBusProcessor> limiter;
    std::unique_ptr<IBusProcessor> bypass;
    std::unique_ptr<IReverb> reverb;

    bool limiterEnabled = true;
    float reverbWet = 0.f;
    Trackside trackside;
    float master = 1.f;
    float busGain[kBusCount]{};
    float busPan[kBusCount]{};

    std::vector<float> busBuf;   // kBusCount × blockFrames
    std::vector<float> scratch;  // blockFrames
    std::vector<float> stereo;   // 2 × blockFrames

    AudioMailbox<AudioSourceInput> inputs;
    AudioMailbox<AudioNeighborInput> neighbors[kAudioMaxNeighbors];

    AudioEvent eventRing[kEventRing];
    std::atomic<unsigned> eventHead{0};
    std::atomic<unsigned> eventTail{0};
    std::atomic<unsigned> eventsDropped{0};

    int turboIndex = -1;
    int ersIndex = -1;
    std::vector<float> side;
    int previousGear = 0;
    float windHistory[128]{};
    unsigned windCursor = 0;
    int neighborIndex = -1;
    bool sourceMuted[16]{};

    Meters meters;
    TruePeakInterpolator tpL, tpR;

    void DrainEvents() {
        if (eventSink == nullptr) return;
        unsigned tail = eventTail.load(std::memory_order_relaxed);
        const unsigned head = eventHead.load(std::memory_order_acquire);
        while (tail != head) {
            eventSink->Trigger(eventRing[tail % kEventRing]);
            tail = (tail + 1) % kEventRing;
            ++meters.eventsRendered;
        }
        eventTail.store(tail, std::memory_order_release);
    }

    void RenderBlock(float* out, int frames) {
        const auto& input = inputs.Read();
        for (int i = 0; i < kAudioMaxNeighbors; ++i) {
            if (neighborSink) neighborSink->Set(i, neighbors[i].Read());
        }
        DrainEvents();
        if (previousGear > 0 && input.gear > 0 && previousGear != input.gear && input.rpm > 2000.f) {
            eventSink->Trigger({AudioEventKind::GearShift, .55f + .45f * input.throttle,
                                static_cast<std::uint32_t>(input.gear)});
        }
        previousGear = input.gear;
        std::fill_n(side.begin(), frames, 0.f);
        neighborSink->SetSide(side.data());

        for (float& v : busBuf) v = 0.f;

        // --- 各声源渲染进自己的总线 ------------------------------------------
        for (std::size_t index = 0; index < sources.size() && index < 16U; ++index) {
            std::unique_ptr<ISoundSource>& source = sources[index];
            std::fill_n(scratch.begin(), frames, 0.f);
            source->SetInput(input);
            source->Render(scratch.data(), frames);  // 静音也照常推进内部状态，A/B 才可比
            if (sourceMuted[index]) continue;
            const int bus = static_cast<int>(source->Bus());
            if (bus < 0 || bus >= kBusCount) continue;
            float* dst = busBuf.data() + static_cast<std::size_t>(bus) * static_cast<std::size_t>(config.blockFrames);
            for (int i = 0; i < frames; ++i) dst[i] += scratch[static_cast<std::size_t>(i)];
        }

        // --- 总线声像/增益 -> 立体声 ----------------------------------------
        PanGains pan[kBusCount];
        for (int bus = 0; bus < kBusCount; ++bus) pan[bus] = EqualPower(busPan[bus]);
        // Each neighbour supplies its own binaural mid/side pair.
        const int neighborBus = static_cast<int>(AudioBus::Neighbor);
        pan[neighborBus] = {1.f, 1.f};

        float busPeak[kBusCount] = {};
        for (int i = 0; i < frames; ++i) {
            float l = 0.f;
            float r = 0.f;
            for (int bus = 0; bus < kBusCount; ++bus) {
                const float sample =
                    busBuf[static_cast<std::size_t>(bus) * static_cast<std::size_t>(config.blockFrames) +
                           static_cast<std::size_t>(i)];
                const float magnitude = std::fabs(sample);
                if (magnitude > busPeak[bus]) busPeak[bus] = magnitude;
                const float mono = sample * busGain[bus];
                l += mono * pan[bus].left;
                r += mono * pan[bus].right;
            }
            if (neighborIndex >= 0 && !sourceMuted[neighborIndex]) {
                l += side[i] * busGain[neighborBus];
                r -= side[i] * busGain[neighborBus];
            }
            // Short decorrelated wind reflections, with exact mono fold-down.
            const int windBus = static_cast<int>(AudioBus::Wind);
            const float windSide = .24f * (windHistory[(windCursor+31)%128] -
                                           windHistory[(windCursor+83)%128]);
            windHistory[windCursor] = busBuf[windBus*config.blockFrames+i]*busGain[windBus];
            windCursor = (windCursor+1)%128;
            l += windSide;
            r -= windSide;
            const int e = static_cast<int>(AudioBus::Engine);
            trackside.Mix(input.trackside, busBuf[e*config.blockFrames+i]*busGain[e],
                          busGain[static_cast<int>(AudioBus::Wind)], l, r);
            stereo[static_cast<std::size_t>(i) * 2 + 0] = l * master;
            stereo[static_cast<std::size_t>(i) * 2 + 1] = r * master;
        }
        for (int bus = 0; bus < kBusCount; ++bus) {
            const float db = DbFromLinear(busPeak[bus]);
            if (db > meters.busPeakDb[bus]) meters.busPeakDb[bus] = db;
        }

        // --- 可选轻混响 + 限幅器 ---------------------------------------------
        reverb->Process(stereo.data(), frames, reverbWet);
        IBusProcessor* endProcessor = (limiterEnabled && limiter) ? limiter.get() : bypass.get();
        endProcessor->Process(stereo.data(), frames);

        // --- 表计 ------------------------------------------------------------
        for (int i = 0; i < frames; ++i) {
            const float peak = std::max(tpL.Push(stereo[static_cast<std::size_t>(i) * 2 + 0]),
                                        tpR.Push(stereo[static_cast<std::size_t>(i) * 2 + 1]));
            const float db = DbFromLinear(peak);
            if (db > meters.truePeakDb) meters.truePeakDb = db;
        }
        meters.limiterGrDb = endProcessor->GainReductionDb();
        if (turboIndex >= 0) meters.turboSpeed = sources[static_cast<std::size_t>(turboIndex)]->MeterValue();
        if (ersIndex >= 0) meters.ersPowerFrac = sources[static_cast<std::size_t>(ersIndex)]->MeterValue();
        if (neighborIndex >= 0) {
            meters.dopplerRatio = sources[static_cast<std::size_t>(neighborIndex)]->MeterValue();
        }
        int active = 0;
        for (int i = 0; i < kAudioMaxNeighbors; ++i) {
            active += neighbors[i].Current().active ? 1 : 0;
        }
        meters.activeNeighbors = active;
        meters.eventsDropped = eventsDropped.load(std::memory_order_relaxed);

        std::memcpy(out, stereo.data(), sizeof(float) * 2U * static_cast<std::size_t>(frames));
    }
};

AudioEngine::AudioEngine() = default;
AudioEngine::~AudioEngine() = default;

rush::Result<std::unique_ptr<AudioEngine>> AudioEngine::Create(const Config& config) {
    if (config.sampleRate < 8000 || config.blockFrames < 8 || config.blockFrames > 4096) {
        return std::unexpected(rush::Error{"audio: sample rate / block frames out of range"});
    }
    auto result = AudioTables::Load(config.scalarCsv, config.harmonicsCsv, config.eventsCsv,
                                    config.levelCsv);
    if (!result) return std::unexpected(rush::Error{result.error().message});

    auto engine = std::unique_ptr<AudioEngine>(new AudioEngine());
    engine->impl_ = std::make_unique<Impl>();
    Impl& impl = *engine->impl_;
    impl.config = config;
    impl.tables = std::move(*result);

    const float sr = static_cast<float>(config.sampleRate);
    impl.trackside.Prepare(sr,impl.tables);
    IEventSink* eventSink = nullptr;
    INeighborSink* neighborSink = nullptr;
    impl.sources.push_back(MakeEngineVoice());
    impl.sources.push_back(MakeTurboVoice());
    impl.sources.push_back(MakeErsVoice());
    impl.sources.push_back(MakeTyreVoice());
    impl.sources.push_back(MakeWindVoice());
    impl.sources.push_back(MakeGearboxVoice());
    impl.sources.push_back(MakeEventVoice(&eventSink));
    impl.sources.push_back(MakeNeighborVoice(&neighborSink));
    impl.eventSink = eventSink;
    impl.neighborSink = neighborSink;

    for (std::size_t i = 0; i < impl.sources.size(); ++i) {
        ISoundSource& source = *impl.sources[i];
        std::string why;
        if (!source.Prepare(impl.tables, sr, why)) {
            return std::unexpected(rush::Error{std::string("audio source '") + source.Name() +
                                               "': " + why});
        }
        const std::string name = source.Name();
        if (name == "turbo") impl.turboIndex = static_cast<int>(i);
        if (name == "ers") impl.ersIndex = static_cast<int>(i);
        if (name == "neighbor") impl.neighborIndex = static_cast<int>(i);
    }
    if (impl.ersIndex >= 0) {
        impl.sources[static_cast<std::size_t>(impl.ersIndex)]->SetVariant(config.ersSeason.c_str());
    }

    std::string why;
    impl.limiter = MakeTruePeakLimiter(impl.tables, sr, why);
    if (!impl.limiter) return std::unexpected(rush::Error{why});
    impl.bypass = MakeBypassProcessor();
    impl.reverb = MakeSchroederReverb();
    if (!impl.reverb->Prepare(impl.tables, sr, why)) return std::unexpected(rush::Error{why});

    ParamSet params(impl.tables);
    impl.busGain[static_cast<int>(AudioBus::Engine)] = params.Req("mix.bus.engine");
    impl.busGain[static_cast<int>(AudioBus::Tyre)] = params.Req("mix.bus.tyre");
    impl.busGain[static_cast<int>(AudioBus::Wind)] = params.Req("mix.bus.wind");
    impl.busGain[static_cast<int>(AudioBus::Events)] = params.Req("mix.bus.events");
    impl.busGain[static_cast<int>(AudioBus::Neighbor)] = params.Req("mix.bus.neighbor");
    impl.busPan[static_cast<int>(AudioBus::Engine)] = params.Req("mix.pan.engine");
    impl.busPan[static_cast<int>(AudioBus::Tyre)] = params.Req("mix.pan.tyre");
    impl.busPan[static_cast<int>(AudioBus::Wind)] = params.Req("mix.pan.wind");
    impl.busPan[static_cast<int>(AudioBus::Events)] = params.Req("mix.pan.events");
    const float master = params.Req("mix.master");
    // 轻混响是**可选**的：没有 mix.reverb.wet 时默认关（走 NullReverb 路径），
    // 所以这里用 Opt 而不是 Req。
    const float reverbWet = params.Opt("mix.reverb.wet", 0.f);
    if (params.Failed()) return std::unexpected(rush::Error{params.Why()});
    impl.master = master;
    impl.reverbWet = reverbWet;
    impl.limiterEnabled = impl.tables.GetOr("mix.limiter.enabled", 1.f) > 0.5f;

    const auto blockFrames = static_cast<std::size_t>(config.blockFrames);
    impl.busBuf.assign(blockFrames * static_cast<std::size_t>(kBusCount), 0.f);
    impl.side.assign(blockFrames, 0.f);
    impl.scratch.assign(blockFrames, 0.f);
    impl.stereo.assign(blockFrames * 2U, 0.f);
    impl.meters.limiterGrDb = 0.f;
    for (int bus = 0; bus < kBusCount; ++bus) impl.meters.busPeakDb[bus] = -160.f;
    impl.tpL.Reset();
    impl.tpR.Reset();
    return engine;
}

int AudioEngine::SampleRate() const { return impl_->config.sampleRate; }
int AudioEngine::BlockFrames() const { return impl_->config.blockFrames; }

void AudioEngine::SetInput(const AudioSourceInput& input) {
    Impl& impl = *impl_;
    impl.inputs.Publish(input);
}

void AudioEngine::SetErsSeason(const char* season) {
    if (season == nullptr || season[0] == '\0') return;
    Impl& impl = *impl_;
    impl.config.ersSeason = season;
    for (std::unique_ptr<ISoundSource>& source : impl.sources) {
        source->SetVariant(season);
        source->Reload(impl.tables);
    }
}

void AudioEngine::SetMasterVolume(float volume) {
    if (volume < 0.f) volume = 0.f;
    if (volume > 1.f) volume = 1.f;
    impl_->master = volume;
}

void AudioEngine::SetSourceMute(const char* name, bool muted) {
    if (name == nullptr) return;
    Impl& impl = *impl_;
    for (std::size_t index = 0; index < impl.sources.size() && index < 16U; ++index) {
        if (std::string(impl.sources[index]->Name()) == name) impl.sourceMuted[index] = muted;
    }
}

void AudioEngine::SetLimiterEnabled(bool on) { impl_->limiterEnabled = on; }void AudioEngine::SetReverbWet(float wet) {
    impl_->reverbWet = wet < 0.f ? 0.f : (wet > 1.f ? 1.f : wet);
}

void AudioEngine::PushEvent(const AudioEvent& event) {
    Impl& impl = *impl_;
    const unsigned head = impl.eventHead.load(std::memory_order_relaxed);
    const unsigned tail = impl.eventTail.load(std::memory_order_acquire);
    if (head - tail >= static_cast<unsigned>(kEventRing)) {
        impl.eventsDropped.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    impl.eventRing[head % kEventRing] = event;
    impl.eventHead.store((head + 1) % kEventRing, std::memory_order_release);
}

void AudioEngine::SetNeighbor(int index, const AudioNeighborInput& input) {
    if (index < 0 || index >= kAudioMaxNeighbors) return;
    Impl& impl = *impl_;
    impl.neighbors[index].Publish(input);
}

void AudioEngine::RenderInterleaved(float* stereo, int frames) {
    if (stereo == nullptr || frames <= 0) return;
    Impl& impl = *impl_;
    const int block = impl.config.blockFrames;
    int offset = 0;
    while (offset < frames) {
        const int n = (frames - offset) < block ? (frames - offset) : block;
        impl.RenderBlock(stereo + static_cast<std::size_t>(offset) * 2U, n);
        offset += n;
    }
}

const AudioEngine::Meters& AudioEngine::GetMeters() const { return impl_->meters; }

void AudioEngine::ResetMeters() {
    Impl& impl = *impl_;
    impl.meters.truePeakDb = -160.f;
    impl.meters.limiterGrDb = 0.f;
    for (int bus = 0; bus < kBusCount; ++bus) impl.meters.busPeakDb[bus] = -160.f;
    impl.tpL.Reset();
    impl.tpR.Reset();
}

void AudioEngine::ResetState() {
    Impl& impl = *impl_;
    for (std::unique_ptr<ISoundSource>& source : impl.sources) source->Reset();
    impl.limiter->Reset();
    impl.bypass->Reset();
    impl.reverb->Reset();
    impl.trackside.Reset();
    impl.tpL.Reset();
    impl.tpR.Reset();
    // 回到"刚构造"的状态：事件队列、输入、邻车输入、表计都不能留上一场的残渣，
    // 否则"同输入逐位相同"这条判据会在第二次运行时被残留事件打破（实测如此）。
    impl.eventHead.store(0, std::memory_order_relaxed);
    impl.eventTail.store(0, std::memory_order_relaxed);
    impl.eventsDropped.store(0, std::memory_order_relaxed);
    impl.previousGear = 0;
    impl.windCursor = 0;
    std::fill_n(impl.windHistory, 128, 0.f);
    impl.inputs.Reset();
    for (auto& neighbor : impl.neighbors) neighbor.Reset();
    ResetMeters();
}

}  // namespace apex
