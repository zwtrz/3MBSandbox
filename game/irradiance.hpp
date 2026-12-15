#pragma once
#include "physics.hpp"
#include <array>
#include <map>

namespace cg {
// All samples use Jolt's existing acceleration over the collision scene.
// A staggered spherical sequence accumulates an RGB constant and linear lobe.
class Irradiance {
public:
    static constexpr unsigned width=9,height=5,depth=9;
    static constexpr Vec3 spacing{2.25f,1.25f,2.25f};
    static constexpr unsigned cells=width*height*depth;
    using Coefficient=std::array<float,4>;
    std::array<std::array<Coefficient,cells>,4> data{};
    struct Key { int x,y,z; auto operator<=>(const Key&) const = default; };
    Key origin{};
    unsigned rays{},valid{};
    void update(const Physics&, Vec3 eye, Vec3 sun, const std::array<Vec3,12>& palette);
    void invalidate(Vec3 point,float radius);
    void invalidateChunk(ChunkKey key);
private:
    struct Sample { std::array<Vec3,4> sum{}; unsigned count{}; };
    std::map<Key,Sample> cache;
    unsigned cursor{};
    static Vec3 position(Key k){return {k.x*spacing.x,k.y*spacing.y,k.z*spacing.z};}
};
}
