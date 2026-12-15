#pragma once

#include "world_network.hpp"

namespace cg::net {

inline constexpr unsigned buildingSlotsPerLot = 512;
inline constexpr unsigned buildingLotsPerChunk = 4;
inline constexpr unsigned stockedCabinetOffset = 456;
inline constexpr unsigned stockedCabinetDoorOffset = stockedCabinetOffset + 6;
inline constexpr unsigned stockedCabinetStockOffset = stockedCabinetOffset + 7;
inline constexpr unsigned legacyCabinetDoorOffset = 479;
// Two fixed semantic slots on each of three floors, kitchen then washroom.
inline constexpr unsigned tapOffset=stockedCabinetStockOffset+1;
static_assert(tapOffset+6<=legacyCabinetDoorOffset-7);
constexpr bool isTapId(Id id){
    const unsigned slot=id&4095u, offset=slot%buildingSlotsPerLot;
    return (id>>56)>=1&&(id>>56)<=239&&slot>=buildingSlotsPerLot&&
        slot<(buildingLotsPerChunk+1)*buildingSlotsPerLot&&offset>=tapOffset&&offset<tapOffset+6;
}
constexpr unsigned buildingSlotBegin(unsigned localSlot) {
    return buildingSlotsPerLot * (localSlot + 1);
}

enum class FootprintShape : unsigned {
    Rectangular,
    LWingLeft,
    LWingRight,
    RecessedPorch,
    SideExtension,
    CourtyardNotch
};

enum class RoofStyle : unsigned {
    ShedAcross,
    GableAcross,
    GableAlong,
    Parapet,
    Monitor,
    ShedAlong,
    Sawtooth
};

enum class RoomPurpose : unsigned {
    Foyer,
    Corridor,
    Living,
    Kitchen,
    Dining,
    Bedroom,
    Bathroom,
    Storage,
    ShopFloor,
    Backroom,
    Office,
    WorkshopBay,
    Garage,
    WarehouseBay
};

// Use the interpolated leaf pose so the pull follows the existing hinge and save motion.
Entity cabinetHandle(const Entity& leaf);

// Emit the complete lot payload only in its owner chunk. The LOD uses a subset
// of the same exterior entities and IDs. Use separate chunks for full and LOD
// payloads. Parks are emitted by the network.
void emitBuilding(Chunk& chunk, const NetworkLot& lot, bool lodOnly, bool plans=false, bool living=false);

// Inclusive chunk bounds of the building, including the entrance apron,
// porch awning, retaining walls, and roof. A streamer can retain the owner
// while any of this coverage is needed.
std::pair<ChunkKey, ChunkKey> buildingCoverage(const NetworkLot& lot);

} // namespace cg::net
