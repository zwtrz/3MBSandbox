#pragma once
#include "scene.hpp"
#include <memory>
#include <string>
namespace cg {
enum class District { Country, Roadside, Hamlet, Town, Center };
struct DistrictCell { District kind{}; bool northRoad{}, eastRoad{}; };
DistrictCell districtAt(std::uint32_t seed, ChunkKey key);
enum class SettlementType : unsigned { Starter, CityDistrict, Town, HillsideVillage, Industrial, Hamlet, FarmRoadside };
struct SettlementInfo {
    std::string name;
    SettlementType type{};
    Vec3 center{};
    float radius{};
    ChunkKey minChunk{}, maxChunk{};
};
struct NetworkPoiInfo {
    enum class Kind : unsigned { Shopkeeper, BuildingOwner };
    Kind kind{};
    Id npcId{};
    Vec3 npcPos{};
    ChunkKey homeChunk{};
    unsigned buildingSlotBegin{}, buildingSlotEnd{};
    std::string label;
};
inline constexpr ChunkKey regionalPoiChunk{0, 4};
inline constexpr unsigned regionalPoiCoilSlot = 3264;
inline constexpr unsigned blueCottageSlot = 640, cottageSlotCount = 128;
inline constexpr Vec3 regionalPoiMarker{12.f, 0.f, 144.f};
inline constexpr Vec3 ridgeSouthJunction{121.5f,0,53.f}, ridgeNorthJunction{121.5f,0,109.f};
inline constexpr int ridgeRoadSteps=40;
struct RidgeLot { Vec3 center, access; Vec3 half; bool workshop{}; };
Vec3 ridgeRoadPoint(unsigned seed,unsigned step);
RidgeLot ridgeLot(unsigned seed,bool workshop);
inline constexpr unsigned upperRidgeSeed(unsigned seed){return seed^0x71813DA9u;}
inline constexpr Vec3 upperRidgeOffset{0,0,96.f};
Vec3 upperRidgeRoadPoint(unsigned seed,unsigned step);
RidgeLot upperRidgeLot(unsigned seed,bool depot);
struct TimberSite { Entity component; Vec3 owner; Id ownerId, weightId; ChunkKey home; };
TimberSite timberSite(unsigned seed,unsigned index);
Id workshopForeman(unsigned seed);
Vec3 workshopForemanPoint(unsigned seed);
Id workshopBundle(unsigned seed,unsigned index);
inline bool isTimberComponent(const Entity& entity){
    return entity.role==Role::Static&&entity.material==Material::Wood&&(entity.id&4095)==3776;
}
Entity starterBox(std::uint32_t seed);
Chunk distantScenery(unsigned seed,ChunkKey key,WorldGeneration generation=WorldGeneration::Legacy);
struct MapPatch { Vec3 center, half, color; };
std::vector<MapPatch> surveyTile(unsigned seed,ChunkKey key,WorldGeneration generation=WorldGeneration::Legacy);
struct GenerationStats { unsigned count{}; std::uint64_t totalUs{},maxUs{}; };
struct StreamChanges { std::vector<ChunkKey> removed; std::vector<Chunk> added; };
// Background generation. The caller owns resident Chunk payloads and registers both renderer and physics.
class World {
public:
    explicit World(std::uint32_t seed,WorldGeneration generation=WorldGeneration::Legacy); ~World();
    World(const World&)=delete; World& operator=(const World&)=delete;
    StreamChanges update(Vec3 focus); // nonblocking, bounded installs per call
    Vec3 spawn() const;               // safe player feet outside a furnished building in chunk (0,0)
    WorldGeneration generation() const;
    void setGeneration(WorldGeneration);
    float height(float x,float z) const;
    Material surfaceMaterial(float x,float z) const;
    std::vector<SettlementInfo> settlementsInBounds(Vec3 min,Vec3 max) const;
    std::vector<NetworkPoiInfo> networkPois(Vec3 focus) const;
    unsigned pending() const;
    GenerationStats generationStats() const;
private:
    struct Impl; std::unique_ptr<Impl> impl;
};
}
