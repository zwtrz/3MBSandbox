#pragma once
#include "scene.hpp"
#include <memory>
#include <optional>
#include <span>
namespace cg {
struct PhysicsImpact { Id body{}, other{}; Vec3 position{}; float impulse{}; };
enum class DoorState { Driving, Open, Latched, PlayerBlocked, Stalled };
struct DoorStatus {
    float angle{}, target{}, speed{};
    DoorState state{DoorState::Driving};
    bool powered{};
    Id contact{};
};
inline bool isCottagePane(const Entity& e){return e.role==Role::Static&&e.material==Material::Glass;}
class Physics {
public:
    Physics(); ~Physics();
    Physics(const Physics&)=delete; Physics& operator=(const Physics&)=delete;
    unsigned bodyCount() const;
    void addTerrain(Id id,const Mesh& mesh);
    void add(const Entity& entity);
    void remove(Id id); // also releases an active grab/hinge
    Motion motion(Id id) const;
    bool hasBody(Id id) const;
    Material material(Id id) const;
    void restore(Id id,const Motion& state);
    RayHit ray(Vec3 origin,Vec3 direction,float metres,Id ignore=0) const;
    // Terrain has no per-triangle material. Its caller supplies the surface classification.
    Vec3 movePlayer(Vec3 feet,Vec3 displacement,Id ignore=0,bool crouched=false,float pushDt=0,
                    bool* supported=nullptr,std::optional<Material>* supportMaterial=nullptr);
    bool canStand(Vec3 feet,Id ignore=0) const;
    bool clearBox(Pose pose,Vec3 half,Id ignore=0) const;
    void forceAt(Id id,Vec3 force,Vec3 worldPoint);
    void impulse(Id id,Vec3 impulse);
    bool toggleDoor(Id id,Vec3 playerFeet);
    DoorStatus doorStatus(Id id) const;
    std::span<const PhysicsImpact> impacts() const;
    std::span<const Id> paneImpacts() const;
    bool grab(Id id,Vec3 eye,Vec3 forward);
    void release(Vec3 throwVelocity={});
    Id held() const;
    void step(float dt,Vec3 eye,Vec3 forward,std::optional<Vec3> playerFeet={},bool crouched=false);
private:
    struct Impl; std::unique_ptr<Impl> impl;
};
}
