#pragma once
#include <algorithm>
#include <cmath>
#include <compare>
#include <cstdint>
#include <vector>

namespace cg {
using Id = std::uint64_t; // Zero is a miss. Generated IDs are stable within a seed.
struct Vec3 { float x{}, y{}, z{}; };
struct Quat { float x{}, y{}, z{}, w{1}; };
struct Pose { Vec3 p{}; Quat q{}; };
struct Motion { Pose pose{}; Vec3 linear{}, angular{}; bool sleeping{}; };
constexpr Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
constexpr Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
constexpr Vec3 operator*(Vec3 a, float k) { return {a.x*k,a.y*k,a.z*k}; }
constexpr float dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
constexpr Vec3 cross(Vec3 a, Vec3 b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
inline float length(Vec3 a) { return std::sqrt(dot(a,a)); }
inline Vec3 unit(Vec3 a) { const float n=length(a); return n>1e-6f ? a*(1.f/n) : Vec3{}; }
inline Vec3 rotate(Quat q,Vec3 v) { Vec3 u{q.x,q.y,q.z}; return v+cross(u,cross(u,v)+v*q.w)*2.f; }
inline Quat yawRotation(float a) { return {0,std::sin(a*.5f),0,std::cos(a*.5f)}; }
inline Pose blend(Pose a,Pose b,float t) {
    const auto u=a.q,v=b.q;
    const float s=(u.x*v.x+u.y*v.y+u.z*v.z+u.w*v.w<0 ? -t:t);
    Quat r{(1-t)*u.x+s*v.x,(1-t)*u.y+s*v.y,(1-t)*u.z+s*v.z,(1-t)*u.w+s*v.w};
    const float n=1.f/std::sqrt(r.x*r.x+r.y*r.y+r.z*r.z+r.w*r.w);
    return {a.p+(b.p-a.p)*t,{r.x*n,r.y*n,r.z*n,r.w*n}};
}
struct ChunkKey { int x{}, z{}; auto operator<=>(const ChunkKey&) const = default; };
inline constexpr float playerRadius=.30f,standingHalfSegment=.56f,crouchHalfSegment=.27f;
enum class WorldGeneration : unsigned { Legacy=2, Ridge=3, Regional=4, Network=5, Neighborhood=6, Living=7 };
constexpr bool networkWorld(WorldGeneration v){return v==WorldGeneration::Network||v==WorldGeneration::Neighborhood||v==WorldGeneration::Living;}
constexpr bool regionalWorld(WorldGeneration v){return v==WorldGeneration::Regional||networkWorld(v);}
inline constexpr float chunkSize=32.f;
inline ChunkKey chunkAt(Vec3 p) { return {int(std::floor(p.x/chunkSize)),int(std::floor(p.z/chunkSize))}; }
enum class Shape { Box, Sphere, Cylinder, Cone, Vessel };
enum class Role { Static, Decor, Prop, Door, Vehicle, CabinetDoor };
constexpr bool hinged(Role role){return role==Role::Door||role==Role::CabinetDoor;}
enum class Material { Grass, Earth, Asphalt, Stone, Plaster, Wood, Roof, Metal, Foliage, Glass, Fabric, Rubber };
struct Entity {
    Id id{};
    Role role{Role::Static};
    Shape shape{Shape::Box};
    Material material{Material::Wood};
    Pose pose{};                  // metres, Y up, local +Z forward
    Vec3 half{.5f,.5f,.5f};       // half extents, cylinders along local Y
    Vec3 tint{1,1,1};            // linear RGB multiplier on the material palette
    float mass{};                 // kg, for movable roles
};
struct Mesh { std::vector<Vec3> vertices; std::vector<std::uint32_t> indices; }; // world space, cross(b-a,c-a) points up on terrain
struct RoadSegment { Vec3 a{}, b{}; float halfWidth{2.6f}; float courtA{},courtB{}; }; // centreline at road surface
struct Tap { Id id{}; Vec3 spout{},stance{},target{}; };
struct Chunk { ChunkKey key{}; Id groundId{}; Mesh ground, pavement, gravel, sidewalk; std::vector<Entity> entities; std::vector<RoadSegment> roads; std::vector<Tap> taps; };
struct Camera { Vec3 eye{}, forward{0,0,1}; float verticalFov{1.12f}; };
struct RayHit { Id id{}; Vec3 point{}, normal{}; float distance{}; Material material{Material::Grass}; Vec3 tint{1,1,1}; };
}
