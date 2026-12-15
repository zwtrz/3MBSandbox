#include "music.hpp"
#include <windows.h>
#include <mmsystem.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>

namespace cg {
namespace {
struct Note { std::uint8_t key, steps; };
// assets/reference/yard-study.abc, in score order. Each step is an eighth note.
constexpr Note melody[]{
    {62,2},{65,1},{69,1},{72,2},{69,1},{67,1}, {65,2},{64,1},{62,1},{57,2},{62,1},{64,1},
    {65,1},{69,1},{72,2},{74,2},{72,1},{69,1}, {67,2},{64,1},{60,1},{62,4}
};
constexpr std::uint8_t chords[][3]{
    {62,65,69},{60,64,67},{60,65,69},{60,64,67},
    {62,65,69},{64,69,72},{60,64,67},{62,65,69}
};
constexpr std::uint8_t bass[]{50,45,53,48,50,45,48,50};
struct Voice { float gain, decay, upper, brightness, pan; };
constexpr Voice pluck{.19f,5.8f,.35f,.19f,.28f};
constexpr Voice felt{.067f,3.6f,.28f,.075f,.64f};
constexpr Voice low{.15f,2.8f,.17f,.055f,.52f};
constexpr int bpm=132, rate=22050;
constexpr float eighth=30.f/bpm, duration=32*eighth+.45f;
constexpr int frames=static_cast<int>(duration*rate);

struct WaveHeader {
    char riff[4]{'R','I','F','F'};
    std::uint32_t riffBytes{36+frames*4};
    char wave[4]{'W','A','V','E'}, format[4]{'f','m','t',' '};
    std::uint32_t formatBytes{16};
    std::uint16_t pcm{1}, channels{2};
    std::uint32_t sampleRate{rate}, bytesPerSecond{rate*4};
    std::uint16_t alignment{4}, bits{16};
    char data[4]{'d','a','t','a'};
    std::uint32_t dataBytes{frames*4};
};
static_assert(sizeof(WaveHeader)==44);

std::vector<unsigned char> renderScore(){
    std::vector<std::array<float,2>> mix(frames);
    const auto add=[&](int key,int start,int steps,const Voice& voice,float accent){
        const int first=static_cast<int>(float(start)*eighth*rate);
        const float gate=eighth*float(steps);
        const int count=std::min(frames-first,static_cast<int>((gate+.14f)*rate));
        const float angular=6.283185307f*440.f*std::exp2(float(key-69)/12.f);
        const float left=std::sqrt(1.f-voice.pan),right=std::sqrt(voice.pan);
        for(int i=0;i<count;++i){
            const float t=float(i)/rate;
            const float attack=std::min(t*190.f,1.f);
            const float gateRelease=std::clamp((gate+.14f-t)/.14f,0.f,1.f);
            const float body=std::exp(-voice.decay*t);
            const float phase=angular*t;
            const float bodyHarmonics=std::sin(phase)+voice.upper*std::sin(2.001f*phase);
            const float string=voice.brightness*std::exp(-16.f*t)
                *(std::sin(3.006f*phase)+.35f*std::sin(5.014f*phase));
            const float sample=accent*voice.gain*attack*gateRelease*(body*bodyHarmonics+string);
            mix[first+i][0]+=sample*left;
            mix[first+i][1]+=sample*right;
        }
    };
    int position=0;
    for(auto note:melody){
        add(note.key,position,note.steps,pluck,position%4==0?1.f:.82f);
        position+=note.steps;
    }
    for(int step=0;step<8;++step){
        add(bass[step],step*4,4,low,1);
        for(auto key:chords[step])add(key,step*4,step==7?3:2,felt,1);
    }
    const WaveHeader header;
    std::vector<unsigned char> result(sizeof(header)+header.dataBytes);
    std::memcpy(result.data(),&header,sizeof(header));
    for(int i=0;i<frames;++i)for(int channel=0;channel<2;++channel){
        constexpr int early=1499,late=2791;
        float sample=mix[i][channel];
        if(i>=early)sample+=.13f*mix[i-early][1-channel];
        if(i>=late)sample+=.08f*mix[i-late][channel];
        const auto pcm=static_cast<std::int16_t>(std::clamp(sample,-1.f,1.f)*32767.f);
        std::memcpy(result.data()+sizeof(header)+(i*2+channel)*sizeof(pcm),&pcm,sizeof(pcm));
    }
    return result;
}
}

MusicPreview::~MusicPreview(){if(started)PlaySoundW(nullptr,nullptr,0);}
void MusicPreview::play(){
    if(!enabled||GetEnvironmentVariableW(L"COMPRESSEDGAME_MUTE_OUTPUT",nullptr,0)>0)return;
    if(started)PlaySoundW(nullptr,nullptr,0);
    preview=wave;
    for(size_t i=sizeof(WaveHeader);i+sizeof(std::int16_t)<=preview.size();i+=sizeof(std::int16_t)){
        std::int16_t sample{};
        std::memcpy(&sample,preview.data()+i,sizeof(sample));
        sample=static_cast<std::int16_t>(sample*volume);
        std::memcpy(preview.data()+i,&sample,sizeof(sample));
    }
    started=PlaySoundW(reinterpret_cast<LPCWSTR>(preview.data()),nullptr,SND_MEMORY|SND_ASYNC|SND_NODEFAULT)!=FALSE;
}
void MusicPreview::request(){
    if(!enabled||worker.joinable())return;
    if(!wave.empty()){play();return;}
    ready.store(false,std::memory_order_relaxed);
    worker=std::jthread([this]{
        try{wave=renderScore();}catch(const std::bad_alloc&){}
        ready.store(true,std::memory_order_release);
    });
}
void MusicPreview::setEnabled(bool value){
    enabled=value;
    if(!enabled&&started){PlaySoundW(nullptr,nullptr,0);started=false;}
}
void MusicPreview::setVolume(float value){volume=std::clamp(value,0.f,1.f);}
void MusicPreview::update(){
    if(!worker.joinable()||!ready.load(std::memory_order_acquire))return;
    worker.join();
    if(!wave.empty())play();
}
int MusicPreview::exportProof(const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    const auto start=std::chrono::steady_clock::now();
    const auto wave=renderScore();
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    std::ofstream file(folder/L"yard-study-runtime.wav",std::ios::binary);
    file.write(reinterpret_cast<const char*>(wave.data()),static_cast<std::streamsize>(wave.size()));
    std::ofstream log(folder/L"music.txt");
    log<<"recipe_bytes="<<sizeof(melody)+sizeof(bass)+sizeof(chords)+sizeof(Voice)*3+sizeof(bpm)
        <<" render_ms="<<ms<<" pcm_buffer_bytes="<<wave.size()<<" synthesis_mix_bytes="<<frames*sizeof(std::array<float,2>)
        <<" seconds="<<duration<<" sample_rate="<<rate<<" channels=2\n";
    return file&&log?0:1;
}
}
