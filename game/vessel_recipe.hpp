#pragma once
#include <array>
#include <cstdint>

namespace cg {
// Radial section transcribed from assets/reference/turned-vessel.svg.
// Height is relative to the centre of the bounding box, radius to the shoulder.
struct VesselPoint { std::int8_t radius, height; };
inline constexpr std::array<VesselPoint,29> vesselSection{{
    {0,-127},{66,-127},{70,-116},{77,-100},{96,-82},{112,-57},
    {125,-19},{127,11},{117,41},{90,69},{67,85},{66,104},
    {76,112},{77,121},{71,127},{58,127},{55,120},{53,111},
    {48,98},{50,80},{73,64},{91,41},{102,11},{98,-15},
    {83,-45},{64,-76},{44,-90},{9,-90},{0,-90}
}};
static_assert(sizeof(vesselSection)==58);
}
