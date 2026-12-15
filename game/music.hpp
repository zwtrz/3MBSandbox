#pragma once
#include <atomic>
#include <filesystem>
#include <thread>
#include <vector>

namespace cg {
class MusicPreview {
public:
    ~MusicPreview();
    void request();
    void update();
    void setEnabled(bool enabled);
    void setVolume(float volume);
    static int exportProof(const std::filesystem::path&);
private:
    std::vector<unsigned char> wave, preview;
    std::atomic<bool> ready{};
    std::jthread worker;
    bool started{},enabled{true};
    float volume{.65f};
    void play();
};
}
