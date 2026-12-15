#pragma once
#include "world.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace cg::net {

inline constexpr int regionChunks = 16;
inline constexpr float regionSize = regionChunks * chunkSize; // 512 m
inline constexpr int regionOriginChunkOffset = -4;          // Region (0,0) spans [-4, 11] = [-128, 384) m

enum class RoadClass : unsigned { Arterial, UrbanStreet, RidgeLane, CountryGravel, Driveway };
enum class StreetStyle : unsigned { Grid, Radial, Mixed, OrganicHillside, IndustrialLoop, Spur };
enum class BuildingArchetype : unsigned {
    HillsideDwelling,
    DetachedHouse,
    TwoStoryHouse,
    ShopCafe,
    ApartmentOffice,
    WorkshopGarage,
    WarehouseDepot,
    FarmRoadside
};

enum class RoadEnd : unsigned char { Through, Boundary, Access, Parking, TurningHead };
struct RoadNode {
    Vec3 p{};
    bool pinned{};
    std::vector<unsigned> edges;
    RoadEnd end{RoadEnd::Through};
    float courtRadius{};
};

struct RoadEdge {
    unsigned from{}, to{};
    float halfWidth{};
    RoadClass kind{};
    bool sidewalk{};
    float flareFrom{}, flareTo{}, length{};
    float riseFrom{}, riseTo{}; // endpoint grade times horizontal length
    bool propertyAccess{},parkFrom{},parkTo{};
    bool through() const {return !propertyAccess && kind!=RoadClass::Driveway;}
};

struct NetworkLot {
    unsigned lotIndex{};
    unsigned localSlotIdx{}; // 0..3 inside ownerChunk -> slots [512 + idx*512, 1024 + idx*512)
    ChunkKey ownerChunk{};
    std::uint64_t seed{};
    Vec3 center{};
    Vec3 access{};
    float yaw{};
    Vec3 half{};
    BuildingArchetype archetype{};
    unsigned floors{1};
    float minCornerY{};
    bool isPark{};
    bool hasPoi{};
    NetworkPoiInfo poi{};
    float maxCornerY{};
    std::array<float, 4> sideGroundY{}; // max natural terrain Y outside walls: 0=-x(left), 1=+x(right), 2=+z(back), 3=-z(front/entry); populated in LotPlanner::tryAddLot
};

struct MacroRegion {
    std::uint32_t seed{};
    int rx{}, rz{};
    Vec3 origin{};
    std::vector<RoadNode> nodes;
    std::vector<RoadEdge> edges;
    std::vector<SettlementInfo> settlements;
    std::vector<NetworkLot> lots;
    std::vector<NetworkPoiInfo> pois;
    std::array<std::vector<unsigned>, regionChunks * regionChunks> edgeBuckets;
    std::array<std::vector<unsigned>, regionChunks * regionChunks> lotBuckets;
    std::array<std::vector<unsigned>, regionChunks * regionChunks> ownedLotBuckets;
};

inline int floorDiv(int a, int b) {
    const int d = a / b;
    const int r = a % b;
    return (r != 0 && ((r < 0) != (b < 0))) ? d - 1 : d;
}

inline std::pair<int, int> regionOfChunk(ChunkKey key) {
    return {floorDiv(key.x - regionOriginChunkOffset, regionChunks),
            floorDiv(key.z - regionOriginChunkOffset, regionChunks)};
}

inline std::pair<int, int> regionOfPoint(float x, float z) {
    return regionOfChunk(chunkAt({x, 0, z}));
}

inline unsigned bucketIndex(int rx, int rz, ChunkKey key) {
    const int lx = key.x - (rx * regionChunks + regionOriginChunkOffset);
    const int lz = key.z - (rz * regionChunks + regionOriginChunkOffset);
    return static_cast<unsigned>(lz * regionChunks + lx);
}

float preservedRidgeHeight(std::uint32_t seed,float x,float z,bool upper,float base);
Id makeId(std::uint32_t seed, ChunkKey key, unsigned slot);
std::uint64_t hash2(std::uint64_t seed, std::uint64_t stream, int x, int z);
std::shared_ptr<const MacroRegion> getRegion(std::uint32_t seed, int rx, int rz);
float elevationField(std::uint32_t seed, float x, float z);
float terrainHeight(std::uint32_t seed, float x, float z);
float groundHeight(std::uint32_t seed, float x, float z);
Material surfaceMaterial(std::uint32_t seed, float x, float z);
void generateChunkTerrain(std::uint32_t seed, Chunk& chunk);
void generateChunkSurfaces(std::uint32_t seed, Chunk& chunk, std::vector<MapPatch>* survey);
void generateChunkDetails(std::uint32_t seed, Chunk& chunk, std::vector<MapPatch>* survey, bool lodOnly, bool plans = false, bool living = false);
std::vector<SettlementInfo> settlementsInBounds(std::uint32_t seed, Vec3 min, Vec3 max);
std::vector<NetworkPoiInfo> poisNear(std::uint32_t seed, Vec3 focus);

} // namespace cg::net
