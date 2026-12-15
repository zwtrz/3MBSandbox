#pragma once

#include "scene.hpp"
#include "vessel_recipe.hpp"

#include <array>
#include <limits>
#include <numbers>
#include <utility>

namespace cg::render {

inline constexpr unsigned shapeCount = 5;
inline constexpr unsigned materialCount = 12;
inline constexpr float pi = std::numbers::pi_v<float>;
static_assert(static_cast<unsigned>(Shape::Vessel) + 1 == shapeCount);
static_assert(static_cast<unsigned>(Material::Rubber) + 1 == materialCount);

struct Color { float r, g, b, gloss; };
// Base reflectance in linear RGB, shared by GPU surface shading and diffuse bounces.
inline constexpr std::array<Color, materialCount> palette {{
    {.135f, .235f, .069f, .04f},  // grass
    {.240f, .149f, .081f, .02f},  // earth
    {.088f, .100f, .105f, .08f},  // asphalt
    {.415f, .387f, .329f, .05f},  // stone
    {.660f, .606f, .491f, .08f},  // plaster
    {.385f, .195f, .081f, .13f},  // wood
    {.222f, .106f, .074f, .12f},  // roof
    {.430f, .460f, .490f, .81f},  // metal
    {.107f, .237f, .060f, .06f},  // foliage
    {.144f, .289f, .350f, .94f},  // glass
    {.291f, .262f, .223f, .05f},  // fabric
    {.035f, .039f, .042f, .25f},  // rubber
}};
inline const Vec3 sun = unit({-.49f, .76f, -.42f});

constexpr Vec3 multiply(Vec3 a, Vec3 b) { return {a.x*b.x, a.y*b.y, a.z*b.z}; }
constexpr Vec3 minimum(Vec3 a, Vec3 b) {
    return {std::min(a.x,b.x), std::min(a.y,b.y), std::min(a.z,b.z)};
}
constexpr Vec3 maximum(Vec3 a, Vec3 b) {
    return {std::max(a.x,b.x), std::max(a.y,b.y), std::max(a.z,b.z)};
}
inline Vec3 absolute(Vec3 v) { return {std::abs(v.x), std::abs(v.y), std::abs(v.z)}; }
constexpr float component(Vec3 v, unsigned i) { return i == 0 ? v.x : i == 1 ? v.y : v.z; }
constexpr Quat inverse(Quat v) { return {-v.x,-v.y,-v.z,v.w}; }

struct Bounds {
    static constexpr float inf = std::numeric_limits<float>::infinity();
    Vec3 lo{inf, inf, inf};
    Vec3 hi{-inf, -inf, -inf};
    bool empty() const { return lo.x > hi.x; }
    Vec3 center() const { return (lo + hi) * .5f; }
    Vec3 half() const { return (hi - lo) * .5f; }
    void add(Vec3 p) { lo = minimum(lo, p); hi = maximum(hi, p); }
    void add(const Bounds& b) { lo = minimum(lo, b.lo); hi = maximum(hi, b.hi); }
    float distanceSquared(Vec3 p) const {
        const Vec3 d = maximum(maximum(lo - p, p - hi), {});
        return dot(d,d);
    }
    bool encloses(Vec3 p) const {
        return p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y && p.z >= lo.z && p.z <= hi.z;
    }
};

inline Vec3 validHalf(Vec3 half) { return maximum(half, {.001f,.001f,.001f}); }
inline Bounds entityBounds(const Entity& e) {
    const Vec3 half = validHalf(e.half);
    const Vec3 extents = absolute(rotate(e.pose.q, {half.x,0,0})) + absolute(rotate(e.pose.q, {0,half.y,0}))
                       + absolute(rotate(e.pose.q, {0,0,half.z}));
    return {e.pose.p - extents, e.pose.p + extents};
}
inline Vec3 reflectance(Material m, Vec3 tint) {
    const auto rgb = palette[static_cast<unsigned>(m)];
    return minimum(maximum(multiply({rgb.r, rgb.g, rgb.b}, tint), {}), {.96f,.96f,.96f});
}

struct Vertex { Vec3 position, normal; };
struct Geometry {
    std::vector<Vertex> vertices;
    std::vector<std::uint32_t> indices;
    Bounds bounds;
};
struct Instance {
    Vec3 x, y, z;
    Vec3 position;
    float material;
    Vec3 tint;
    float padding{};
    Vec3 half;
};
static_assert(sizeof(Vec3) == 12 && sizeof(Vertex) == 24 && sizeof(Instance) == 80);

inline Instance makeInstance(const Entity& e) {
    const Vec3 s = validHalf(e.half);
    return {rotate(e.pose.q, {s.x,0,0}), rotate(e.pose.q, {0,s.y,0}), rotate(e.pose.q, {0,0,s.z}),
            e.pose.p, static_cast<float>(e.material), e.tint, 0, s};
}

inline Geometry terrainGeometry(const Mesh& source) {
    Geometry result;
    result.vertices.reserve(source.vertices.size());
    for (Vec3 p : source.vertices) {
        result.vertices.push_back({p, {}});
        result.bounds.add(p);
    }
    result.indices.reserve(source.indices.size());
    for (size_t i = 0; i + 2 < source.indices.size(); i += 3) {
        const auto a = source.indices[i], b = source.indices[i + 1], c = source.indices[i + 2];
        if (std::max({a, b, c}) >= result.vertices.size()) continue;
        const Vec3 n = cross(source.vertices[b] - source.vertices[a], source.vertices[c] - source.vertices[a]);
        if (dot(n,n) < 1.0e-10f) continue;
        for (auto index : {a, b, c}) {
            auto& v = result.vertices[index];
            v.normal = v.normal + n;
            result.indices.push_back(index);
        }
    }
    for (auto& v : result.vertices) {
        v.normal = dot(v.normal, v.normal) > 1.0e-10f ? unit(v.normal) : Vec3{0,1,0};
    }
    return result;
}
inline unsigned addVertex(Geometry& g, Vec3 p, Vec3 n) {
    g.vertices.push_back({p,n});
    return static_cast<unsigned>(g.vertices.size() - 1);
}
inline void triangle(Geometry& g, unsigned a, unsigned b, unsigned c) {
    const auto& v = g.vertices;
    const Vec3 normal = cross(v[b].position - v[a].position, v[c].position - v[a].position);
    if (dot(normal,normal) < 1.0e-10f) return;
    if (dot(normal, v[a].normal + v[b].normal + v[c].normal) < 0) std::swap(b,c);
    g.indices.insert(g.indices.end(), {a,b,c});
}

inline Geometry boxGeometry() {
    Geometry g;
    constexpr Vec3 normals[] {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    for (Vec3 n : normals) {
        const Vec3 u = cross(std::abs(n.y) > .5f ? Vec3{1,0,0} : Vec3{0,1,0}, n);
        const Vec3 v = cross(n,u);
        const auto a = addVertex(g, n - u - v, n);
        const auto b = addVertex(g, n + u - v, n);
        const auto c = addVertex(g, n + u + v, n);
        const auto d = addVertex(g, n - u + v, n);
        triangle(g,a,b,c);
        triangle(g,a,c,d);
    }
    return g;
}
inline Geometry vesselGeometry() {
    Geometry g;
    constexpr unsigned sides=24;
    for(unsigned band=1;band<vesselSection.size();++band){
        const auto a=vesselSection[band-1],b=vesselSection[band];
        const float dr=float(b.radius-a.radius),dy=float(b.height-a.height);
        auto point=[&](VesselPoint p,float theta){
            const Vec3 radial{std::cos(theta),0,std::sin(theta)};
            return addVertex(g,radial*(p.radius/127.f)+Vec3{0,p.height/127.f,0},
                             unit(radial*dy+Vec3{0,-dr,0}));
        };
        for(unsigned i=0;i<sides;++i){
            const float left=2*pi*float(i)/sides,right=2*pi*float(i+1)/sides;
            auto v0=point(a,left),v1=point(b,left),v2=point(b,right),v3=point(a,right);
            triangle(g,v0,v1,v2);
            triangle(g,v0,v2,v3);
        }
    }
    return g;
}
inline Geometry sphereGeometry() {
    Geometry g;
    constexpr unsigned rings = 8, sides = 16;
    const unsigned top = addVertex(g,{0,1,0},{0,1,0});
    for (unsigned ring = 1; ring < rings; ++ring) {
        const float altitude = pi * static_cast<float>(ring) / rings;
        for (unsigned side = 0; side < sides; ++side) {
            const float azimuth = 2 * pi * static_cast<float>(side) / sides;
            const Vec3 p{std::cos(azimuth) * std::sin(altitude), std::cos(altitude),
                         std::sin(azimuth) * std::sin(altitude)};
            addVertex(g,p,p);
        }
    }
    const unsigned bottom = addVertex(g,{0,-1,0},{0,-1,0});
    for (unsigned side = 0; side < sides; ++side) {
        const unsigned a = 1 + side, b = 1 + (side + 1) % sides;
        triangle(g,top,a,b);
        for (unsigned ring = 0; ring < rings - 2; ++ring) {
            const unsigned shift = ring * sides;
            triangle(g, shift + a, shift + b, shift + a + sides);
            triangle(g, shift + b, shift + b + sides, shift + a + sides);
        }
        triangle(g,bottom,a + (rings - 2) * sides,b + (rings - 2) * sides);
    }
    return g;
}
inline Geometry roundGeometry(bool cone) {
    Geometry g;
    constexpr unsigned sides = 12;
    for (unsigned side = 0; side < sides; ++side) {
        const float angle = 2 * pi * static_cast<float>(side) / sides;
        const Vec3 p{std::cos(angle), 0, std::sin(angle)};
        const Vec3 n = unit(p + Vec3{0,cone ? .5f : 0.f,0});
        addVertex(g,{p.x,-1,p.z},n);
        addVertex(g,cone ? Vec3{0,1,0} : Vec3{p.x,1,p.z},n);
    }
    for (unsigned i = 0; i < sides; ++i) {
        const unsigned a = 2*i, b = 2*((i + 1) % sides);
        triangle(g,a,b,a + 1);
        if (!cone) triangle(g,b,b + 1,a + 1);
    }
    for (float y : {-1.f, 1.f}) {
        if (cone && y > 0) break;
        const Vec3 n{0,y,0};
        const auto center = addVertex(g,n,n);
        for (unsigned side = 0; side < sides; ++side) {
            Vec3 edge = g.vertices[2*side].position;
            edge.y = y;
            addVertex(g,edge,n);
        }
        for (unsigned i = 0; i < sides; ++i) {
            triangle(g,center,center + 1 + i,center + 1 + (i + 1) % sides);
        }
    }
    return g;
}

} // namespace cg::render
