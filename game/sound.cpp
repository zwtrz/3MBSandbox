#include "sound.hpp"

#include <windows.h>
#include <mmsystem.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string_view>
#include <thread>
#include <vector>

#if __has_include("rev11_audio.hpp")
#include "rev11_audio.hpp"
#else
// The public checkout uses the existing procedural recipes without a sample bank.
namespace cg::rev11_audio {
struct Clip { const char* event; std::uint32_t offset,bytes,frames; std::int16_t predictor; };
inline constexpr std::array<std::uint8_t,0> data{};
inline constexpr std::array<Clip,0> clips{};
}
#endif

namespace cg {
namespace {
constexpr unsigned sampleRate = 48000;
constexpr unsigned framesPerVoice = 9600; // 200 ms, fixed storage per voice.
constexpr unsigned voiceCount = 8;
constexpr unsigned queueCapacity = 32;
constexpr unsigned blockFrames = 480;
constexpr float pi = 3.14159265358979323846f;
constexpr float footstepMixGain = 0.562341325f; // -5 dB

enum class Recipe : std::uint8_t { Soft, Grit, Hard, Hollow, Timber, Knock, Bop, Door, HingeStart, Marker, Grip, Brush, Slide, Seat, Dry, Ui };
struct Event {
    Recipe recipe{}; float distance{},pan{},gain{}; std::uint32_t seed{};
    std::int8_t clip{-1}; bool footstep{};
};
constexpr unsigned maxReferenceFrames=96000;
constexpr int imaSteps[89]={7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767};
constexpr int imaIndex[16]={-1,-1,-1,-1,2,4,6,8,-1,-1,-1,-1,2,4,6,8};

Recipe surfaceRecipe(Material material) {
    switch (material) {
    case Material::Grass: case Material::Foliage: case Material::Fabric: return Recipe::Soft;
    case Material::Earth: case Material::Asphalt: case Material::Rubber: return Recipe::Grit;
    case Material::Stone: case Material::Metal: case Material::Glass: return Recipe::Hard;
    case Material::Plaster: case Material::Roof: return Recipe::Hollow;
    case Material::Wood: return Recipe::Timber;
    }
    return Recipe::Grit;
}
Recipe impactRecipe(Material material,Shape shape){
    if(material==Material::Rubber&&shape==Shape::Sphere)return Recipe::Bop;
    if(material==Material::Stone&&shape==Shape::Sphere)return Recipe::Knock;
    if(material==Material::Wood&&shape==Shape::Cylinder)return Recipe::Hollow;
    return surfaceRecipe(material);
}
float clamp01(float x) { return std::clamp(x, 0.0f, 1.0f); }
} // namespace

struct Sound::Impl {
    struct Voice {
        std::array<std::int16_t, framesPerVoice*2> samples{};
        const std::int16_t* reference{};
        float left{},right{},phase{},rate{1.f};
        int clip{-1};
        bool footstep{},counted{},marker{};
        unsigned cursor{}, count{};
    };

    mutable std::mutex mutex;
    std::array<Event, queueCapacity> queue{};
    unsigned read{}, write{}, queued{};
    std::array<Voice, voiceCount> voices{};
    std::array<std::vector<std::int16_t>,rev11_audio::clips.size()> decoded;
    std::array<std::atomic<unsigned>,rev11_audio::clips.size()> mixed{};
    double decodeMs{};
    std::atomic<bool> run{true};
    std::atomic<bool> active{true};
    std::atomic<float> master{0.65f}, engineSpeed{-1.f}, engineLoad{}, tireSlip{};
    std::atomic<std::uint32_t> hingeControl{};
    std::atomic<float> mixedHinge{};
    std::atomic<unsigned> waterControl{};
    std::atomic<unsigned> submittedBlocks{},proceduralMarkersMixed{};
    std::thread worker;

    explicit Impl(bool playback=true) {
        const auto start=std::chrono::steady_clock::now();
        decodeReferences();
        decodeMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        if(playback)worker=std::thread([this] { runAudio(); });
    }
    ~Impl() {
        run.store(false, std::memory_order_release);
        if (worker.joinable()) worker.join();
    }

    void decodeReferences() {
        for(unsigned c=0;c<rev11_audio::clips.size();++c){
            const auto& clip=rev11_audio::clips[c];
            if(clip.frames==0||clip.frames>maxReferenceFrames||clip.bytes!=clip.frames/2||
               clip.offset>rev11_audio::data.size()||clip.bytes>rev11_audio::data.size()-clip.offset)continue;
            decoded[c].resize(clip.frames);
            int predictor=clip.predictor,index=0; decoded[c][0]=static_cast<std::int16_t>(predictor); unsigned frame=1;
            for(unsigned b=0;b<clip.bytes&&frame<clip.frames;++b)for(unsigned half=0;half<2&&frame<clip.frames;++half){
                const int code=(rev11_audio::data[clip.offset+b]>>(half*4))&15,step=imaSteps[index];
                int diff=step>>3; if(code&4)diff+=step; if(code&2)diff+=step>>1; if(code&1)diff+=step>>2;
                predictor=std::clamp(predictor+((code&8)?-diff:diff),-32768,32767); index=std::clamp(index+imaIndex[code],0,88);
                decoded[c][frame++]=static_cast<std::int16_t>(predictor);
            }
        }
    }

    void enqueue(Recipe recipe,Vec3 source,Vec3 listener,Vec3 right,float gain,std::string_view wanted={},bool footstep=false) {
        std::unique_lock lock(mutex,std::try_to_lock);
        if(!lock&&recipe==Recipe::Marker)lock.lock();
        if(!lock||!active)return;
        const Vec3 delta = source - listener;
        const float distance = length(delta);
        const float rightLength = std::sqrt(right.x * right.x + right.z * right.z);
        const float pan = rightLength > 1.0e-4f
            ? std::clamp((delta.x * right.x + delta.z * right.z) / (std::max(distance, 1.0e-4f) * rightLength), -1.0f, 1.0f)
            : 0.0f;
        int clip=-1;
        if(!wanted.empty())for(unsigned i=0;i<decoded.size();++i)
            if(!decoded[i].empty()&&wanted==rev11_audio::clips[i].event){clip=static_cast<int>(i);break;}
        const Event event{recipe,distance,pan,clamp01(gain)*(footstep?footstepMixGain:1.f),
            std::bit_cast<std::uint32_t>(source.x)^std::rotl(std::bit_cast<std::uint32_t>(source.z),13)^write*7919u,
            static_cast<std::int8_t>(clip),footstep};
        if(queued==queueCapacity){
            if(recipe==Recipe::Marker){
                const auto other=std::ranges::find_if(queue,[](const Event& pending){return pending.recipe!=Recipe::Marker;});
                if(other!=queue.end())*other=event;
            }
            return;
        }
        queue[write]=event;
        write = (write + 1) % queueCapacity;
        ++queued;
    }

    static void render(Voice& voice,const Event& event) {
        const float attenuation = 1.0f / (1.0f + (event.distance / 8.0f) * (event.distance / 8.0f));
        const float left = std::sqrt((1.0f - event.pan) * 0.5f);
        const float right = std::sqrt((1.0f + event.pan) * 0.5f);
        float noiseLow = 0.0f, noiseMid = 0.0f;
        std::uint32_t rng = event.seed ? event.seed : 1u;
        const float base = event.recipe==Recipe::Brush?.14f:event.recipe==Recipe::Grip?.12f:
            event.recipe==Recipe::HingeStart?.044f:event.recipe==Recipe::Door?.13f:event.recipe==Recipe::Marker||event.recipe==Recipe::Ui?.045f:.105f;
        const unsigned count = static_cast<unsigned>(base * sampleRate);
        voice.cursor=0;voice.count=count;
        voice.reference=nullptr;
        const float scale = event.gain * std::sqrt(attenuation) * 21500.f;
        for (unsigned i = 0; i < count; ++i) {
            float mono = 0.0f;
            {
                rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
                const float noise = (static_cast<float>(rng & 0xffffu) / 32767.5f) - 1.0f;
                const float t = static_cast<float>(i) / sampleRate;
                float decay = 0.0f;
                if(event.recipe==Recipe::Ui){
                    mono=.37f*std::sin(2.f*pi*460.f*t)*std::exp(-142.f*t)*std::min(1.f,t*900.f);
                }else if(event.recipe==Recipe::Knock||event.recipe==Recipe::Bop){
                    const float hz=event.recipe==Recipe::Bop?235.f:510.f;
                    const float damping=event.recipe==Recipe::Bop?31.f:54.f;
                    const float overtone=event.recipe==Recipe::Bop?1.7f:2.35f;
                    mono=.58f*std::sin(2.f*pi*hz*t)*std::exp(-damping*t)
                        +.19f*std::sin(2.f*pi*hz*overtone*t)*std::exp(-damping*1.7f*t);
                }else if(event.recipe>=Recipe::Grip && event.recipe<=Recipe::Dry){
                    noiseLow+=(noise-noiseLow)*.12f;
                    const float scrape=noiseLow*std::exp(-t*44.f)*std::min(1.f,t*380.f);
                    const float tap=(noise-noiseLow)*std::exp(-t*320.f);
                    const float knock=std::sin(2*pi*148.f*t)*std::exp(-t*76.f);
                    switch(event.recipe){
                    case Recipe::Grip: mono=.37f*scrape+.43f*std::sin(2*pi*392.f*t)*std::exp(-t*30.f)+.19f*std::sin(2*pi*587.f*t)*std::exp(-t*38.f);break;
                    case Recipe::Brush: mono=.27f*scrape+.29f*std::sin(2*pi*(368.f*t-850.f*t*t))*std::exp(-t*38.f);break;
                    case Recipe::Slide: mono=(noise-noiseLow)*.31f*std::min(1.f,t*140.f)*std::exp(-t*44.f);break;
                    case Recipe::Seat: mono=.53f*tap+.46f*knock;break;
                    default: mono=.48f*tap;break;
                    }
                }else if (event.recipe == Recipe::Marker) {
                    noiseLow+=(noise-noiseLow)*.22f;
                    mono=(noise-noiseLow)*.45f*std::exp(-145.f*t)+std::sin(2.f*pi*290.f*t)*.32f*std::exp(-90.f*t);
                } else if (event.recipe == Recipe::HingeStart) {
                    noiseLow+=(noise-noiseLow)*.15f;
                    mono=(noise-noiseLow)*.30f*std::exp(-t*155.f)
                        +.20f*std::sin(2.f*pi*255.f*t)*std::exp(-t*118.f);
                } else if (event.recipe == Recipe::Door) {
                    decay = std::exp(-t * 35.0f) * std::sin(2.0f * pi * 145.0f * t);
                    decay += 0.42f * std::exp(-t * 60.0f) * std::sin(2.0f * pi * 710.0f * t);
                    noiseLow += (noise - noiseLow) * 0.22f;
                    mono = decay * 0.56f + noiseLow * std::exp(-t * 42.0f) * 0.34f;
                } else {
                    float lowCut = 0.12f, modalHz = 210.0f, modalLevel = 0.24f, noiseLevel = 0.22f;
                    switch (event.recipe) {
                    case Recipe::Soft: lowCut = .035f; modalHz = 115; modalLevel = .10f; noiseLevel = .17f; break;
                    case Recipe::Grit: lowCut = .11f; modalHz = 185; modalLevel = .17f; noiseLevel = .31f; break;
                    case Recipe::Hard: lowCut = .18f; modalHz = 420; modalLevel = .31f; noiseLevel = .23f; break;
                    case Recipe::Hollow: lowCut = .09f; modalHz = 260; modalLevel = .30f; noiseLevel = .15f; break;
                    case Recipe::Timber: lowCut = .10f; modalHz = 170; modalLevel = .36f; noiseLevel = .16f; break;
                    case Recipe::Knock: case Recipe::Bop: case Recipe::Door: case Recipe::HingeStart: case Recipe::Marker: case Recipe::Ui: break;
                    }
                    noiseLow += (noise - noiseLow) * lowCut;
                    noiseMid += (noise - noiseMid) * .58f;
                    const float filtered = event.recipe == Recipe::Soft ? noiseLow : (noiseMid - noiseLow * .55f);
                    const float envelope = std::exp(-t * (event.recipe == Recipe::Soft ? 48.0f : 32.0f));
                    const float modal = std::sin(2.0f * pi * modalHz * t) * std::exp(-t * 24.0f);
                    mono = envelope * (filtered * noiseLevel + modal * modalLevel);
                }
            }
            voice.samples[i * 2] = static_cast<std::int16_t>(std::clamp(mono * scale * left, -32760.0f, 32760.0f));
            voice.samples[i * 2 + 1] = static_cast<std::int16_t>(std::clamp(mono * scale * right, -32760.0f, 32760.0f));
        }
    }
    void startVoice(Voice& voice,const Event& event){
        voice.footstep=event.footstep;
        voice.phase=0.f;
        voice.rate=1.f;
        voice.counted=false;
        voice.marker=event.recipe==Recipe::Marker;
        if(event.clip<0){render(voice,event);return;}
        const auto& pcm=decoded[event.clip];
        float gain=event.gain/std::sqrt(1.f+(event.distance/8.f)*(event.distance/8.f));
        if(event.footstep){
            std::uint32_t h=event.seed?event.seed:1u;
            h^=h<<13;h^=h>>17;h^=h<<5;
            voice.rate=0.94f+0.12f*(static_cast<float>(h&0xffu)/255.f);
            gain*=0.90f+0.14f*(static_cast<float>((h>>8)&0xffu)/255.f);
        }
        voice.reference=pcm.data();
        voice.left=gain*std::sqrt((1.f-event.pan)*.5f);
        voice.right=gain*std::sqrt((1.f+event.pan)*.5f);
        voice.clip=event.clip;
        voice.cursor=0;
        voice.count=static_cast<unsigned>(pcm.size());
    }

    void runAudio() {
        WAVEFORMATEX format{};
        format.wFormatTag = WAVE_FORMAT_PCM;
        format.nChannels = 2;
        format.nSamplesPerSec = sampleRate;
        format.wBitsPerSample = 16;
        format.nBlockAlign = 4;
        format.nAvgBytesPerSec = sampleRate * format.nBlockAlign;
        HWAVEOUT output{};
        const HANDLE wake=CreateEventW(nullptr,FALSE,FALSE,nullptr);
        if (!wake)return;
        if(waveOutOpen(&output,WAVE_MAPPER,&format,reinterpret_cast<DWORD_PTR>(wake),0,CALLBACK_EVENT)!=MMSYSERR_NOERROR){
            CloseHandle(wake);return;
        }
        struct Block {
            std::array<std::int16_t,blockFrames*2> samples{};
            WAVEHDR hdr{};
            bool prepared{},pending{};
        };
        std::array<Block,2> blocks{};
        for(auto& block:blocks){
            block.hdr.lpData=reinterpret_cast<LPSTR>(block.samples.data());
            block.hdr.dwBufferLength=static_cast<DWORD>(block.samples.size()*sizeof(std::int16_t));
            block.prepared=waveOutPrepareHeader(output,&block.hdr,sizeof(WAVEHDR))==MMSYSERR_NOERROR;
        }
        std::uint32_t noiseState=321u;
        const bool muteTestOutput=GetEnvironmentVariableW(L"COMPRESSEDGAME_MUTE_OUTPUT",nullptr,0)>0;
        float phase=0.f, filtered=0.f, level=0.f, rpm=0.f, skid=0.f;
        float waterLevel=0,waterSide=0,rush=0,drip=0;
        float hingeLevel=0.f,hingePan=0.f,hingePhase=0.f,hingeNoise=0.f;
        while (run.load(std::memory_order_acquire)) {
            std::array<Event,queueCapacity> events{};
            unsigned count=0;
            const bool audible=active.load(std::memory_order_relaxed);
            {
                std::lock_guard lock(mutex);
                while (queued) {
                    if(audible)events[count++]=queue[read];
                    read=(read+1)%queueCapacity;
                    --queued;
                }
            }
            if(!audible)for(auto& voice:voices)voice.cursor=voice.count;
            for(unsigned i=0;i<count;++i){
                const auto activeStep=[](const Voice& v){return v.footstep&&v.cursor<v.count;};
                if(events[i].footstep&&std::count_if(voices.begin(),voices.end(),activeStep)>=2)continue;
                auto voice=std::find_if(voices.begin(),voices.end(),[](const Voice& v){return v.cursor==v.count;});
                if(voice==voices.end()&&!events[i].footstep)voice=std::find_if(voices.begin(),voices.end(),activeStep);
                if(voice==voices.end()&&events[i].recipe==Recipe::Marker)
                    voice=std::ranges::min_element(voices,{},[](const Voice& v){return v.count-v.cursor;});
                if(voice!=voices.end())startVoice(*voice,events[i]);
            }
            const float gain=audible&&!muteTestOutput?master.load(std::memory_order_relaxed):0.f;
            const float speed=engineSpeed.load(std::memory_order_relaxed),load=engineLoad.load(std::memory_order_relaxed);
            const float targetRpm=speed>=0.f?30.f+speed*2.4f+10.f*load:0.f;
            const float targetLevel=speed>=0.f?130.f+300.f*load:0.f;
            const float targetSkid=tireSlip.load(std::memory_order_relaxed)*680.f;
            const auto water=waterControl.load(std::memory_order_relaxed);
            const float waterTarget=audible?float(water&255u)*4.f:0.f;
            const float waterPan=float(water>>8)/127.5f-1.f;
            const auto hinge=hingeControl.load(std::memory_order_relaxed);
            const float hingeTarget=audible?float(hinge&255u)*2.7f:0.f;
            const float hingeSide=float((hinge>>8)&255u)/127.5f-1.f;
            const float hingeHz=135.f+float((hinge>>16)&255u)*.78f;
            for(auto& block:blocks){
                if(!block.prepared||(block.pending&&!(block.hdr.dwFlags&WHDR_DONE)))continue;
                for(unsigned i=0;i<blockFrames;++i){
                    rpm+=(targetRpm-rpm)*.001f;level+=(targetLevel-level)*.001f;skid+=(targetSkid-skid)*.001f;
                    phase+=2.f*pi*rpm/sampleRate;
                    if(phase>=2.f*pi)phase-=2.f*pi;
                    noiseState^=noiseState<<13;noiseState^=noiseState>>17;noiseState^=noiseState<<5;
                    const float noise=float(noiseState&0xffffu)/32767.5f-1.f;
                    filtered+=(noise-filtered)*.16f;
                    const float car=level*(std::sin(phase)+.38f*std::sin(phase*2.f))+(noise-filtered)*skid;
                    // 3 ms smoothing time constant. The last two device buffers
                    // account for up to another 20 ms of already queued motion.
                    hingeLevel+=(hingeTarget-hingeLevel)*.007f;
                    hingePan+=(hingeSide-hingePan)*.007f;
                    hingeNoise+=(noise-hingeNoise)*.044f;
                    hingePhase+=2.f*pi*hingeHz/sampleRate;
                    if(hingePhase>=2.f*pi)hingePhase-=2.f*pi;
                    const float hingeSample=hingeLevel*(3.5f*hingeNoise+.29f*std::sin(hingePhase+hingeNoise*5.f));
                    float left=car+hingeSample*(1.f-hingePan)*.5f;
                    float right=car+hingeSample*(1.f+hingePan)*.5f;
                    if(waterTarget>0||waterLevel>.01f){
                        waterLevel+=(waterTarget-waterLevel)*.0025f;
                        waterSide+=(waterPan-waterSide)*.0025f;
                        rush+=(noise-rush)*.34f;
                        drip+=(noise-drip)*.012f;
                        const float flow=(rush-drip)*waterLevel*(.72f+std::abs(drip)*4.f);
                        left+=flow*(1.f-waterSide);
                        right+=flow*(1.f+waterSide);
                    }
                    for(auto& voice:voices)if(voice.cursor<voice.count){
                        if(voice.reference){
                            if(!voice.counted){mixed[voice.clip].fetch_add(1,std::memory_order_relaxed);voice.counted=true;}
                            const unsigned idx=static_cast<unsigned>(voice.phase);
                            const float frac=voice.phase-static_cast<float>(idx);
                            const float s0=static_cast<float>(voice.reference[idx]);
                            const float s1=idx+1<voice.count?static_cast<float>(voice.reference[idx+1]):s0;
                            const float sample=s0+(s1-s0)*frac;
                            left+=sample*voice.left;right+=sample*voice.right;
                            voice.phase+=voice.rate;
                            voice.cursor=voice.phase<static_cast<float>(voice.count)?static_cast<unsigned>(voice.phase):voice.count;
                        }else{
                            if(voice.marker&&voice.cursor==0)
                                proceduralMarkersMixed.fetch_add(1,std::memory_order_relaxed);
                            left+=voice.samples[voice.cursor*2];right+=voice.samples[voice.cursor*2+1];
                            ++voice.cursor;
                        }
                    }
                    block.samples[i*2]=static_cast<std::int16_t>(std::clamp(left*gain,-32760.f,32760.f));
                    block.samples[i*2+1]=static_cast<std::int16_t>(std::clamp(right*gain,-32760.f,32760.f));
                }
                block.pending=waveOutWrite(output,&block.hdr,sizeof(WAVEHDR))==MMSYSERR_NOERROR;
                if(block.pending){mixedHinge=hingeLevel/(255.f*2.7f);++submittedBlocks;}
            }
            WaitForSingleObject(wake,15);
        }
        waveOutReset(output);
        for (auto& block : blocks) if (block.prepared) waveOutUnprepareHeader(output,&block.hdr,sizeof(WAVEHDR));
        waveOutClose(output);
        CloseHandle(wake);
    }
};

Sound::Sound() : impl(std::make_unique<Impl>()) {}
Sound::~Sound() = default;
void Sound::footstep(Material surface, Vec3 position, Vec3 listenerPosition, Vec3 listenerRight, float gain) {
    const char* event = "hard_step";
    float adjusted = gain;
    if (surface == Material::Wood) {
        event = "wood_step";
        ++inputEvents.woodSteps;
    } else if (surface == Material::Earth) {
        event = "earth_step";
        adjusted = gain * 0.86f;
        ++inputEvents.earthSteps;
    } else if (surface == Material::Grass || surface == Material::Foliage || surface == Material::Fabric) {
        event = "grass_step";
        adjusted = gain * 0.74f;
        ++inputEvents.grassSteps;
    } else {
        ++inputEvents.hardSteps;
    }
    impl->enqueue(surfaceRecipe(surface),position,listenerPosition,listenerRight,adjusted,event,true);
}
void Sound::doorClack(Vec3 position,Vec3 listenerPosition,Vec3 listenerRight,float gain) {
    impl->enqueue(Recipe::Door,position,listenerPosition,listenerRight,gain);
}
void Sound::hingeStart(Vec3 position,Vec3 listener,Vec3 right){
    ++hingeStarts;
    impl->enqueue(Recipe::HingeStart,position,listener,right,.50f);
}
void Sound::hingeMotion(float speed,float angle,Vec3 position,Vec3 listener,Vec3 right){
    const auto offset=position-listener;
    const float distance=length(offset);
    const float gain=clamp01((speed-.10f)/2.4f)/std::sqrt(1.f+(distance/5.f)*(distance/5.f));
    const float pan=std::clamp(dot(offset,right)/std::max(distance,.001f),-1.f,1.f);
    const auto amplitude=std::uint32_t(std::lround(gain*255.f));
    const auto side=std::uint32_t(std::lround((pan+1.f)*127.5f));
    const auto pitch=std::uint32_t(std::lround(clamp01(std::abs(angle)/1.5f)*255.f));
    impl->hingeControl.store(amplitude|(side<<8)|(pitch<<16),std::memory_order_relaxed);
}
void Sound::glassBreak(Vec3 position,Vec3 listenerPosition,Vec3 listenerRight,float gain){
    ++inputEvents.glassBreaks;
    impl->enqueue(Recipe::Hard,position,listenerPosition,listenerRight,gain,"glass");
}
void Sound::latch(Vec3 position,Vec3 listenerPosition,Vec3 listenerRight,float gain){
    ++hingeLatches;
    impl->enqueue(Recipe::Door,position,listenerPosition,listenerRight,gain,"latch");
}
void Sound::impact(Material material,Shape shape,Material surface,Vec3 position,Vec3 listener,Vec3 right,float gain){
    const bool soft=surface==Material::Grass||surface==Material::Earth||surface==Material::Fabric;
    const auto event=material==Material::Wood?"wood_hit":material==Material::Stone?"stone_hit":
                     material==Material::Rubber&&shape==Shape::Sphere?"rubber_hit":"";
    if (material == Material::Wood) ++inputEvents.woodHits;
    else if (material == Material::Stone) ++inputEvents.stoneHits;
    else if (material == Material::Rubber && shape == Shape::Sphere) ++inputEvents.rubberHits;
    impl->enqueue(impactRecipe(material,shape),position,listener,right,gain*(soft?.65f:1.f),event);
}
void Sound::barrelRoll(Vec3 position,Vec3 listener,Vec3 right,float gain){
    ++inputEvents.barrelRolls;
    impl->enqueue(Recipe::Hollow,position,listener,right,gain,"barrel_roll");
}
void Sound::marker(Vec3 position,Vec3 listener,Vec3 right){
    impl->enqueue(Recipe::Marker,position,listener,right,.70f,"marker");
}
void Sound::pickup(bool acquired){
    if(acquired)++inputEvents.pickups;
    else ++inputEvents.pickupMisses;
    impl->enqueue(acquired?Recipe::Grip:Recipe::Brush,{},{},{1,0,0},.65f);
}
void Sound::reload(){
    ++inputEvents.reloads;
    impl->enqueue(Recipe::Seat,{},{},{1,0,0},.61f,"reload");
}
void Sound::dryClick(){impl->enqueue(Recipe::Dry,{},{},{1,0,0},.44f);}
void Sound::ui(){impl->enqueue(Recipe::Ui,{},{},{1,0,0},.40f);}
void Sound::water(float gain,float pan){
    const auto side=unsigned(std::lround(clamp01(.5f+.5f*pan)*255.f));
    impl->waterControl.store(unsigned(std::lround(clamp01(gain)*255.f))|(side<<8),std::memory_order_relaxed);
}
float Sound::waterGain() const{return float(impl->waterControl.load()&255u)/255.f;}
void Sound::vehicle(float speed,float throttle,float slip){
    impl->engineSpeed=speed;impl->engineLoad=clamp01(throttle);impl->tireSlip=clamp01(slip);
}
void Sound::setEnabled(bool enabled) {
    std::lock_guard lock(impl->mutex);
    impl->active = enabled;
    if (!enabled) { impl->queued = 0; impl->read = impl->write; }
}
bool Sound::enabled() const {return impl->active;}
void Sound::setVolume(float volume) {impl->master=clamp01(volume);}
float Sound::volume() const {return impl->master;}
double Sound::threadMilliseconds() const {
    FILETIME created{},exited{},kernel{},user{};
    if(!GetThreadTimes(impl->worker.native_handle(),&created,&exited,&kernel,&user))return -1.;
    const auto ticks=[](FILETIME time){return (std::uint64_t(time.dwHighDateTime)<<32)|time.dwLowDateTime;};
    return (ticks(kernel)+ticks(user))/10000.;
}
HingeAudioStats Sound::hingeStats() const{
    return {float(impl->hingeControl.load()&255u)/255.f,impl->mixedHinge.load(),
            impl->submittedBlocks.load(),hingeStarts,hingeLatches};
}
unsigned Sound::referencesMixed(std::string_view event) const{
    unsigned count=0;
    for(unsigned i=0;i<impl->mixed.size();++i)
        if(event.empty()||event==rev11_audio::clips[i].event)count+=impl->mixed[i].load(std::memory_order_relaxed);
    return count;
}
unsigned Sound::markersMixed() const{
    if constexpr(rev11_audio::clips.empty())
        return impl->proceduralMarkersMixed.load(std::memory_order_relaxed);
    return referencesMixed("marker");
}
bool Sound::writeReferenceTrace(const std::filesystem::path& path) const{
    std::ofstream out(path);
    out<<"event,mixed_voices\n";
    for(unsigned i=0;i<impl->mixed.size();++i)
        out<<rev11_audio::clips[i].event<<','<<impl->mixed[i].load(std::memory_order_relaxed)<<'\n';
    return bool(out);
}
int Sound::exportProof(const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    constexpr unsigned frames=sampleRate*6,bytes=frames*4;
    constexpr std::array<std::uint32_t,11> header{
        0x46464952,36+bytes,0x45564157,0x20746d66,16,0x00020001,sampleRate,sampleRate*4,0x00100004,0x61746164,bytes};
    constexpr std::array examples{
        Event{Recipe::Soft,1.f,-.7f,.80f,61},Event{Recipe::Grit,1.f,-.3f,.80f,37},
        Event{Recipe::Hard,1.f,.1f,.80f,11},Event{Recipe::Knock,1.f,.28f,.80f,17},
        Event{Recipe::Timber,1.f,.5f,.80f,47},Event{Recipe::Hollow,1.f,.68f,.80f,27},
        Event{Recipe::Bop,1.f,.82f,.80f,31},
        Event{Recipe::Door,2.f,.8f,.95f,83},Event{Recipe::Marker,1.f,0.f,.70f,19},
        Event{Recipe::Door,18.f,-.8f,.95f,83},Event{Recipe::Ui,0.f,0.f,.40f,1},
        Event{Recipe::Grip,0,0,.65f,19},Event{Recipe::Brush,0,0,.65f,19},Event{Recipe::Slide,0,0,.61f,5},
        Event{Recipe::Seat,0,0,.61f,5},Event{Recipe::Dry,0,0,.44f,9}};
    constexpr std::array names{"soft","grit","hard","stone ball","wood","wood barrel","rubber ball",
        "door","marker","distant door","menu","pickup","pickup miss","reload slide candidate","reload","empty marker"};
    static_assert(names.size()==examples.size());
    static_assert(framesPerVoice+(examples.size()-1)*sampleRate/3<=frames);
    std::vector<std::int16_t> pcm(frames*2);
    Impl::Voice voice;
    const auto start=std::chrono::steady_clock::now();
    for(unsigned i=0;i<examples.size();++i){
        Impl::render(voice,examples[i]);
        std::copy_n(voice.samples.begin(),voice.count*2,pcm.begin()+i*(sampleRate*2/3));
    }
    const double renderMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    std::ofstream out(folder/L"gameplay-effects.wav",std::ios::binary);
    out.write(reinterpret_cast<const char*>(header.data()),sizeof(header));
    out.write(reinterpret_cast<const char*>(pcm.data()),bytes);
    std::ofstream log(folder/L"sound.txt");
    log<<"synthesis_ms="<<renderMs<<" examples="<<examples.size()<<" max_voices="<<voiceCount
       <<" max_queue="<<queueCapacity<<" sample_rate="<<sampleRate<<" block_ms=10"
       <<" voice_buffer_bytes="<<sizeof(Impl::Voice)*voiceCount<<'\n';
    for(unsigned i=0;i<names.size();++i)log<<double(i)/3.<<" s  "<<names[i]<<'\n';
    const auto bank=std::make_unique<Impl>(false);
    size_t pcmBytes=0;
    for(unsigned i=0;i<bank->decoded.size();++i){
        const auto& clip=bank->decoded[i];
        if(clip.empty())return 1;
        const auto size=static_cast<std::uint32_t>(clip.size()*sizeof(std::int16_t));
        const std::array<std::uint32_t,11> referenceHeader{
            0x46464952,36+size,0x45564157,0x20746d66,16,0x00010001,sampleRate,sampleRate*2,0x00100002,0x61746164,size};
        std::ofstream decoded(folder/(std::string(rev11_audio::clips[i].event)+".wav"),std::ios::binary);
        decoded.write(reinterpret_cast<const char*>(referenceHeader.data()),sizeof(referenceHeader));
        decoded.write(reinterpret_cast<const char*>(clip.data()),size);
        if(!decoded)return 1;
        pcmBytes+=size;
        log<<"reference "<<rev11_audio::clips[i].event<<" frames="<<clip.size()<<"\n";
    }
    log<<"audio_mode="<<(rev11_audio::clips.empty()?"procedural":"sample-bank")<<'\n';
    log<<"reference_codec="<<(rev11_audio::clips.empty()?"none":"ima-adpcm-4bit")
       <<" reference_clips="<<bank->decoded.size()
       <<" packed_bytes="<<rev11_audio::data.size()<<" decoded_pcm_bytes="<<pcmBytes
       <<" decode_ms="<<bank->decodeMs<<'\n';
    return out&&log?0:1;
}

} // namespace cg
