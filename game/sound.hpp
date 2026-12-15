#pragma once

#include "scene.hpp"

#include <filesystem>
#include <memory>
#include <string_view>

namespace cg {
struct HingeAudioStats { float requested{}, mixed{}; unsigned blocks{}, starts{}, latches{}; };
struct SoundInputStats {
    unsigned pickups{}, pickupMisses{}, reloads{};
    unsigned grassSteps{}, earthSteps{}, woodSteps{}, hardSteps{};
    unsigned woodHits{}, stoneHits{}, rubberHits{}, barrelRolls{}, glassBreaks{};
};

// Provisional procedural effects. Replace or A/B these recipes against real
// recordings during lead audio review; this module ships no recordings.
class Sound {
public:
    Sound();
    ~Sound();
    Sound(const Sound&) = delete;
    Sound& operator=(const Sound&) = delete;

    // Positions are world-space metres. listenerRight is a unit (or near-unit)
    // horizontal axis pointing to the listener's right. gain is clamped to 0..1.
    void footstep(Material surface, Vec3 position, Vec3 listenerPosition,
                  Vec3 listenerRight, float gain = 1.0f);
    void doorClack(Vec3 position, Vec3 listenerPosition,
                   Vec3 listenerRight,float gain=1.0f);
    void hingeMotion(float speed,float angle,Vec3 position,Vec3 listener,Vec3 right);
    void hingeStart(Vec3 position,Vec3 listener,Vec3 right);
    void glassBreak(Vec3 position, Vec3 listenerPosition, Vec3 listenerRight, float gain = 1.0f);
    void latch(Vec3 position, Vec3 listenerPosition, Vec3 listenerRight, float gain = 1.0f);
    void impact(Material material,Shape shape,Material surface,Vec3 position,Vec3 listener,Vec3 right,float gain);
    void barrelRoll(Vec3 position,Vec3 listener,Vec3 right,float gain);
    void marker(Vec3 position,Vec3 listener,Vec3 right);
    void pickup(bool acquired);
    void reload();
    void dryClick();
    void ui();
    void water(float gain,float pan);
    float waterGain() const;
    void vehicle(float speed,float throttle,float slip);

    void setEnabled(bool enabled);
    bool enabled() const;
    void setVolume(float volume); // Master scalar, clamped to 0..1.
    float volume() const;
    double threadMilliseconds() const;
    SoundInputStats inputStats() const{return inputEvents;}
    unsigned referencesMixed(std::string_view event={}) const;
    HingeAudioStats hingeStats() const;
    bool writeReferenceTrace(const std::filesystem::path&) const;
    static int exportProof(const std::filesystem::path&);

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
    SoundInputStats inputEvents;
    unsigned hingeStarts{}, hingeLatches{};
};

} // namespace cg
