#pragma once
#include "physics.hpp"
#include "vehicle_recipe.hpp"
#include <map>
#include <functional>
#include <optional>
#include <span>
namespace cg {
struct DriveInput { float throttle{}, steer{}; bool brake{}, handbrake{}; };
struct TireStats { float slip{}, load{}, lateral{}, longitudinal{}; Material surface{Material::Grass}; };
struct VehicleStats {
    unsigned wheelContacts{};
    float speed{}, yawRate{}, steering{};
    Vec3 centerOfMass{};
    TireStats tires[4]{};
    float wheelAngle[4]{},wheelStep[4]{};
};
struct TrafficStats : VehicleStats {
    unsigned traffic{}, pedestrians{}, waiting{}, reacted{}, nearUpdates{}, farUpdates{}, physicalTraffic{};
};
struct TrafficVehicle {
    Id id{};
    Motion motion;
    DriveInput controls;
    VehicleStats wheels;
    Vec3 from{},to{};
    bool physical{};
    Vec3 half{};
    VehicleClass kind{};
    float mass{};
    float stopTime{},limit{}; bool released{}; Id blocker{}; Vec3 next{};
};
class Mobility {
public:
    const VehicleRecipe& starter() const {return player.spec;}
    void setWorldSeed(unsigned value){worldSeed=value;}
    void add(const Chunk&);
    void remove(ChunkKey);
    void clearTraffic(Physics&);
    void start(Physics&,Vec3 position);
    void start(Physics&,Vec3 position,const VehicleRecipe&);
    void beforeStep(Physics&,Vec3 focus,DriveInput drive,float dt);
    void afterStep(const Physics&);
    void append(std::vector<Entity>& out,const Pose* car,float alpha,bool cabin=false) const;
    void trafficVehicles(std::vector<TrafficVehicle>&) const;
    void alert(Vec3);
    std::function<Material(float,float)> terrainSurface;
    void setPhysicalTraffic(bool enabled){physicalTrafficEnabled=enabled;}
    void setOriginalHandling(bool value){originalHandling=value;}
    // Original handling takes precedence if both profiles are selected.
    void setBalancedHandling(bool value){balancedHandling=value;}
    void setYawAssist(float value){yawAssist=std::clamp(value,0.f,1.f);}
    TrafficStats stats() const { return counters; }
private:
    struct VehicleState {
        VehicleStats stats;
        VehicleRecipe spec;
        float wheelTravel[4]{.53f,.53f,.53f,.53f};
        float lastTravel[4]{.53f,.53f,.53f,.53f},lastSteering{};
        void beginFrame(){
            lastSteering=stats.steering;
            for(unsigned i=0;i<4;++i){
                lastTravel[i]=wheelTravel[i];
                stats.wheelStep[i]=0.f;
            }
        }
        void roll(unsigned i,float longitudinal,float dt){
            const float delta=std::abs(longitudinal)<.035f?0.f:longitudinal*dt/spec.wheelRadius;
            stats.wheelStep[i]=delta;
            stats.wheelAngle[i]=std::remainder(stats.wheelAngle[i]+delta,6.283185307f);
        }
        void draw(std::vector<Entity>& out,Pose pose,float fraction,bool braking,bool interior,bool distant) const;
    };
    struct Agent {
        Id id{};
        bool traffic{};
        Vec3 p{},previous{},from{},to{};
        float yaw{},progress{},wait{},accrued{},alarm{},age{},blocked{};
        float walkDistance{},walkSpeed{};
        float sidewalkSide{1.f}, bypassSide{}, bypassUntil{};
        float laneOffset{1.17f}, sidewalkOffset{3.65f};
        float poseStep{},reverseTime{},reverseSteer{},stopTime{},stopDistance{};
        unsigned choices{};
        float limit{},court{},turnElapsed{},rerouteWait{};
        unsigned turnPhase{};
        std::optional<Vec3> avoidExit; Id blocker{};
        bool physical{},released{};
        Motion motion;
        Pose previousBody{};
        std::optional<RoadSegment> next;
        DriveInput controls;
        VehicleState vehicle;
    };
    std::map<ChunkKey,std::vector<RoadSegment>> graph;
    std::vector<Agent> agents;
    unsigned tick{}; bool started{},originalHandling{},balancedHandling{};
    bool physicalTrafficEnabled{true};
    unsigned worldSeed{};
    Vec3 focusPoint{};
    float fixedDt{1.f/60.f};
    float yawAssist{1.f};
    TrafficStats counters;
    VehicleState player;
    void population(Physics&,Vec3);
    void advance(Agent&,Physics&,float);
    RoadSegment followingRoad(Agent&) const;
    DriveInput driver(Agent&,const Physics&,Vec3,float);
    void driveTraffic(Agent&,Physics&,Vec3 prediction,float dt);
    void driveVehicle(Physics&,Id,const Motion&,DriveInput,VehicleState&,float dt);
};
}
