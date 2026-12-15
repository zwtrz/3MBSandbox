#pragma once
#include "scene.hpp"

namespace cg::recipe {
// Named streams and explicit field numbers keep later additions independent.
enum Stream : Id {
    Wardrobe = 0x57415244,
    Build = 0x424f4459,
    Demand = 0x4e454544,
    Paint = 0x5041494e,
    Architecture = 0x41524348,
    Vehicle = 0x56454849,
    Character = 0x43484152,
    Equipment = 0x45515549,
    Quest = 0x51554553,
    Goods = 0x474f4f44
};
constexpr unsigned draw(unsigned seed, Id object, Stream stream, unsigned field=0){
    Id h=object^(Id(seed)*0x9e3779b97f4a7c15ull)^(Id(stream)<<16)^field;
    h=(h^(h>>30))*0xbf58476d1ce4e5b9ull;
    h=(h^(h>>27))*0x94d049bb133111ebull;
    return unsigned(h^(h>>31));
}
}
