#include "world.hpp"
#include "world_network.hpp"
#include "building_grammar.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <numbers>
#include <optional>
#include <set>
#include <thread>
#include <utility>

namespace cg {
namespace {

constexpr int samples = 16;
constexpr int spacing = 2;
static_assert(samples * spacing == chunkSize);
constexpr float roadCenter = 25.5f;
constexpr float roadHalfWidth = 3.15f;
constexpr float roadSurface = .022f;
constexpr float floorSurface = .085f;
constexpr float pi = std::numbers::pi_v<float>;
constexpr int coordinateBias = 1 << 21;
constexpr Vec3 spawnFeet{11.f, 0.f, 3.5f};

constexpr std::uint64_t terrainStream = 0x5445525241494E31ULL;
constexpr std::uint64_t parcelStream = 0x50415243454C3031ULL;
constexpr std::uint64_t plantStream = 0x504C414E54533031ULL;
constexpr std::uint64_t yardStream = 0x535041574E593031ULL;
constexpr std::uint64_t districtStream = 0x524547494f4e3031ULL;

// E04's seeded lattice hash and two scales of smooth noise. Global integer
// samples and the same triangle split on both sides of a seam follow E08.
std::uint64_t mix(std::uint64_t value) {
    value += 0x9E3779B97F4A7C15ULL;
    value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ULL;
    value = (value ^ (value >> 27)) * 0x94D049BB133111EBULL;
    return value ^ (value >> 31);
}

std::uint64_t hashAt(std::uint64_t seed, std::uint64_t stream, int x, int z) {
    const auto h = mix(seed ^ stream);
    return mix(mix(h ^ static_cast<std::uint64_t>(x)) ^ static_cast<std::uint64_t>(z));
}

int regionIndex(int coordinate) {
    const int shifted = coordinate + 3;
    return (shifted - ((shifted % 6 + 6) % 6)) / 6;
}

DistrictCell classify(std::uint32_t seed, ChunkKey key) {
    const int rx = regionIndex(key.x), rz = regionIndex(key.z);
    const auto region = hashAt(seed,districtStream,rx,rz);
    DistrictCell cell{District::Country,key.x%3==0,key.z%3==0};
    const int dx = std::abs(key.x-rx*6), dz = std::abs(key.z-rz*6);
    const int distance = std::max(dx,dz);
    // Keep the starter neighborhood and connected road spine stable for existing saves.
    const unsigned scale = (rx==0 && rz==0) ? 2 : unsigned(region%5);
    if (distance==0 && scale>=3) cell.kind=District::Center;
    else if (distance<=1 && scale>=2) cell.kind=District::Town;
    else if (distance==0 && scale==1)
        cell.kind=District::Hamlet;
    else if ((cell.northRoad || cell.eastRoad) && hashAt(seed,districtStream^1,key.x,key.z)%17==0)
        cell.kind=District::Roadside;
    return cell;
}

float smooth(float x) {
    x = std::clamp(x, 0.f, 1.f);
    return x * x * (3.f - 2.f * x);
}

float noise(std::uint64_t seed, float x, float z) {
    const auto ix = static_cast<int>(std::floor(x));
    const auto iz = static_cast<int>(std::floor(z));
    const float u = smooth(x - static_cast<float>(ix));
    const float v = smooth(z - static_cast<float>(iz));
    const auto sample = [&](int sx, int sz) {
        return static_cast<float>(hashAt(seed, terrainStream, sx, sz) >> 40) / 8388608.f - 1.f;
    };
    return std::lerp(std::lerp(sample(ix, iz), sample(ix + 1, iz), u),
                     std::lerp(sample(ix, iz + 1), sample(ix + 1, iz + 1), u), v);
}

enum class RoadClass { Arterial, RidgeLane, Access };
struct PlanEdge {
    unsigned from, to;
    float width;
    RoadClass kind;
};
struct RoadPlan {
    // Node and edge indices are deterministic within the seeded regional recipe.
    std::vector<Vec3> nodes;
    std::vector<PlanEdge> edges;
    unsigned node(Vec3 point){
        for(unsigned i=0;i<nodes.size();++i)
            if(length(nodes[i]-point)<.001f)return i;
        nodes.push_back(point);
        return unsigned(nodes.size()-1);
    }
    void connect(Vec3 a,Vec3 b,float width,RoadClass kind){
        edges.push_back({node(a),node(b),width,kind});
    }
};
constexpr float ridgeHalfWidth=3.25f;
struct RidgeRegion {
    std::array<Vec3,ridgeRoadSteps+1> road;
    std::array<RidgeLot,2> lots;
    RoadPlan plan;
    float northOffset{}, halfWidth{ridgeHalfWidth};
    unsigned terrainSeed{};
    bool regional{},network{};
    explicit RidgeRegion(unsigned seed,float offset=0,bool expanded=false,bool shared=false) :
        lots{offset?upperRidgeLot(seed,false):ridgeLot(seed,false),
             offset?upperRidgeLot(seed,true):ridgeLot(seed,true)},northOffset(offset),
        halfWidth(offset?2.85f:ridgeHalfWidth),terrainSeed(offset?upperRidgeSeed(seed):seed),regional(expanded),network(shared) {
        for(unsigned i=0;i<road.size();++i)
            road[i]=offset?upperRidgeRoadPoint(seed,i):ridgeRoadPoint(seed,i);
        if(!network)return;
        for(unsigned i=1;i<road.size();++i)
            plan.connect(road[i-1],road[i],halfWidth,RoadClass::RidgeLane);
        for(const auto& lot:lots){
            const Vec3 front=lot.center+Vec3{0,0,(lot.workshop?1.f:-1.f)*(lot.half.z+1.2f)};
            plan.connect(lot.access,front,lot.workshop?2.2f:1.15f,RoadClass::Access);
        }
        const int first=chunkAt(road.front()).z;
        for(int z=first;z<first+3;++z)for(int x=3;x<=6;++x){
            const float ox=x*chunkSize,oz=z*chunkSize;
            for(bool vertical:{true,false}){
                if((vertical?x:z)%3)continue;
                std::vector<float> cuts{0,chunkSize};
                if(x%3==0&&z%3==0)cuts.push_back(roadCenter);
                if(vertical&&x==3)for(auto anchor:{road.front(),road.back()})
                    if(chunkAt(anchor).z==z)cuts.push_back(anchor.z-oz);
                std::sort(cuts.begin(),cuts.end());
                auto point=[&](float t){return Vec3{ox+(vertical?roadCenter:t),0,oz+(vertical?t:roadCenter)};};
                for(size_t i=1;i<cuts.size();++i)
                    plan.connect(point(cuts[i-1]),point(cuts[i]),roadHalfWidth,RoadClass::Arterial);
            }
        }
    }
};
struct RidgeProjection {float distance{}, grade{};};
RidgeProjection project(Vec3 point,Vec3 a,Vec3 b){
    const Vec3 segment{b.x-a.x,0,b.z-a.z};
    const Vec3 relative{point.x-a.x,0,point.z-a.z};
    const float t=std::clamp(dot(relative,segment)/dot(segment,segment),0.f,1.f);
    const auto offset=relative-segment*t;
    return {dot(offset,offset),std::lerp(a.y,b.y,t)};
}
RidgeProjection projectRoad(const RidgeRegion& ridge,Vec3 point){
    RidgeProjection nearest{1.e9f,0};
    for(unsigned i=1;i<ridge.road.size();++i){
        const auto item=project(point,ridge.road[i-1],ridge.road[i]);
        if(item.distance<nearest.distance)nearest=item;
    }
    nearest.distance=std::sqrt(nearest.distance);
    return nearest;
}
Vec3 frontOf(const RidgeLot& lot){
    return lot.center+Vec3{0,0,(lot.workshop?1.f:-1.f)*(lot.half.z+1.2f)};
}
bool ridgeParcels(ChunkKey key,const RidgeRegion& ridge){
    const int first=chunkAt(ridge.road.front()).z;
    return key.x>=4&&key.x<=6&&key.z>=first&&key.z<=first+2;
}
bool ridgeCorridor(ChunkKey key,const RidgeRegion& ridge){
    const int first=chunkAt(ridge.road.front()).z;
    return key.x==3&&key.z>=first&&key.z<=first+2;
}
const RidgeRegion* ridgeFor(ChunkKey key,const std::optional<RidgeRegion>& south,
                            const std::optional<RidgeRegion>& north){
    if(south&&(ridgeParcels(key,*south)||ridgeCorridor(key,*south)))return &*south;
    if(north&&(ridgeParcels(key,*north)||ridgeCorridor(key,*north)))return &*north;
    return nullptr;
}
float ridgeTerrain(Vec3 point,float legacy,const RidgeRegion& ridge){
    const unsigned seed=ridge.terrainSeed;
    const float x=point.x,z=point.z-ridge.northOffset;
    if(x<116.f||x>211.f||z<37.f||z>118.f)return legacy;
    const float edge=smooth((x-124.f)/12.f)*smooth((209.f-x)/12.f)*
                     smooth((z-38.f)/12.f)*smooth((117.f-z)/10.f);
    const float hill=6.f+3.6f*noise(seed^0xDCC487EFu,x/31.f,z/31.f)+
                     1.4f*noise(seed^0x453733C7u,x/13.f,z/13.f);
    float grade=std::lerp(legacy,hill,edge);
    for(const auto& lot:ridge.lots){
        const float fromPad=std::max(std::abs(x-lot.center.x)-lot.half.x,std::abs(point.z-lot.center.z)-lot.half.z);
        if(fromPad<=0)return lot.center.y+(lot.workshop?0.f:.047f);
        grade=std::lerp(grade,lot.center.y,1.f-smooth(fromPad/5.f));
        const auto drive=project(point,lot.access,frontOf(lot));
        grade=std::lerp(grade,drive.grade,1.f-smooth((std::sqrt(drive.distance)-1.8f)/4.5f));
    }
    const auto road=projectRoad(ridge,point);
    const float crown=.04f*(1.f-std::min(1.f,road.distance/ridge.halfWidth))*
                      smooth((x-ridgeSouthJunction.x)/8.f);
    return std::lerp(grade,road.grade+crown,1.f-smooth((road.distance-5.3f)/7.5f));
}

float terrainSample(std::uint32_t seed,int x,int z,const RidgeRegion* ridge=nullptr) {
    const auto wx = static_cast<float>(x), wz = static_cast<float>(z);
    // Roads share a grade with the town plaza and shoulders. A smooth transition
    // lets the terrain rise between corridors without a berm across the road.
    const float roadDistance = std::min(std::abs(std::remainder(wx - roadCenter, 96.f)),
                                        std::abs(std::remainder(wz - roadCenter, 96.f)));
    const float roadBlend = smooth((roadDistance - 5.f) / 12.f);
    const float townDistance = std::max(std::abs(std::remainder(wx - 16.f, 192.f)),
                                        std::abs(std::remainder(wz - 16.f, 192.f)));
    const float townBlend = smooth((townDistance - 48.f) / 16.f);
    const float poiDistance = std::max(std::abs(wx - regionalPoiMarker.x),
                                       std::abs(wz - regionalPoiMarker.z));
    const float poiBlend = smooth((poiDistance - 11.f) / 10.f);
    const float hills = 5.2f * noise(seed, wx / 43.f, wz / 43.f)
        + 1.25f * noise(seed ^ 0xA0761D6478BD642FULL, wx / 13.f, wz / 13.f);
    const float legacy=hills*roadBlend*townBlend*poiBlend;
    return ridge?ridgeTerrain({wx,0,wz},legacy,*ridge):legacy;
}

float groundHeight(std::uint32_t seed,float x,float z,const RidgeRegion* ridge=nullptr) {
    const auto sx = static_cast<int>(std::floor(x / spacing)) * spacing;
    const auto sz = static_cast<int>(std::floor(z / spacing)) * spacing;
    const float u = (x - static_cast<float>(sx)) / spacing;
    const float v = (z - static_cast<float>(sz)) / spacing;
    const auto b = terrainSample(seed, sx + spacing, sz, ridge);
    const auto c = terrainSample(seed, sx, sz + spacing, ridge);
    if (u + v <= 1.f) {
        const auto a = terrainSample(seed, sx, sz, ridge);
        return a + (b - a) * u + (c - a) * v;
    }
    const auto d = terrainSample(seed, sx + spacing, sz + spacing, ridge);
    return d + (b - d) * (1.f - v) + (c - d) * (1.f - u);
}

Mesh terrain(std::uint32_t seed,ChunkKey key,const RidgeRegion* ridge) {
    Mesh mesh;
    constexpr unsigned side = samples + 1;
    mesh.vertices.reserve(side * side);
    mesh.indices.reserve(samples * samples * 6);
    for (int z = 0; z <= samples; ++z) {
        for (int x = 0; x <= samples; ++x) {
            const int wx = (key.x * samples + x) * spacing;
            const int wz = (key.z * samples + z) * spacing;
            mesh.vertices.push_back({static_cast<float>(wx),terrainSample(seed,wx,wz,ridge),static_cast<float>(wz)});
        }
    }
    for (unsigned z = 0; z < samples; ++z) {
        for (unsigned x = 0; x < samples; ++x) {
            const auto a = z * side + x, b = a + 1, c = a + side, d = c + 1;
            mesh.indices.insert(mesh.indices.end(), {a, c, b, b, c, d});
        }
    }
    return mesh;
}

Id generatedId(std::uint32_t seed, ChunkKey key, unsigned slot) {
    assert(slot < 4096);
    // 8-bit seed namespace, 22 bits per signed chunk coordinate, 12-bit slot.
    // Keeping the key/slot packing injective avoids picking and save aliasing.
    const auto prefix = 1 + mix(seed) % 239;
    const auto x = static_cast<Id>(key.x + coordinateBias);
    const auto z = static_cast<Id>(key.z + coordinateBias);
    return (prefix << 56) | (x << 34) | (z << 12) | slot;
}

struct Recipe {
    std::uint64_t seed;

    float between(unsigned index, float low, float high) const {
        const auto bits = mix(seed ^ index) >> 40;
        return std::lerp(low, high, static_cast<float>(bits) / 16777216.f);
    }
};

Quat axisRotation(Vec3 axis, float angle) {
    const float s = std::sin(angle * .5f);
    return {axis.x * s, axis.y * s, axis.z * s, std::cos(angle * .5f)};
}

struct Placement {
    Chunk& chunk;
    std::uint32_t seed;
    Vec3 origin{};
    unsigned slot{};
    std::vector<MapPatch>* survey{};

    void entity(Role role, Material material, Vec3 p, Vec3 half, Vec3 tint = {1, 1, 1},
                Shape shape = Shape::Box, Quat angle = {}, float mass = 0.f) {
        if (survey) {
            if (material == Material::Asphalt)
                survey->push_back({origin + p, half, {.54f,.58f,.59f}});
            else if (material == Material::Roof) {
                const Vec3 u=rotate(angle,{half.x,0,0}), v=rotate(angle,{0,0,half.z});
                Vec3 color{.79f,.67f,.52f};
                if (chunk.key==regionalPoiChunk && slot>=3200) color={.33f,.76f,.78f};
                if (chunk.key==ChunkKey{} && slot>=896 && slot<920) color={.50f,.70f,.94f};
                if(slot>=3660&&slot<3690)color={.82f,.49f,.30f};
                survey->push_back({origin+p,{std::abs(u.x)+std::abs(v.x),0,std::abs(u.z)+std::abs(v.z)},color});
            } else if (material==Material::Wood && role==Role::Static && shape==Shape::Cylinder && half.y>1.f) {
                survey->push_back({origin+p,{1.1f,0,1.1f},{.16f,.43f,.22f}});
            }
            ++slot;
            return;
        }
        chunk.entities.push_back({
            generatedId(seed, chunk.key, slot++), role, shape, material, {origin + p, angle}, half, tint, mass
        });
    }

    void box(Material material, Vec3 p, Vec3 half, Vec3 tint = {1, 1, 1}) {
        entity(Role::Static, material, p, half, tint);
    }

    void prop(Material material, Vec3 p, Vec3 half, Vec3 tint, float mass,
              Shape shape = Shape::Box, float yaw = 0.f) {
        entity(Role::Prop, material, p, half, tint, shape, yawRotation(yaw), mass);
    }

    void paving(Material material, float x0, float x1, float z0, float z1, float surface,
                Vec3 tint = {1, 1, 1}, Role role = Role::Decor) {
        entity(role, material,
               {(x0 + x1) * .5f, surface - .028f, (z0 + z1) * .5f},
               {(x1 - x0) * .5f, .028f, (z1 - z0) * .5f}, tint);
    }
};

void roads(Placement p,const RidgeRegion* ridge=nullptr) {
    if(ridge&&ridge->network)return;
    p.slot = 32;
    const bool northbound = p.chunk.key.x % 3 == 0;
    const bool eastbound = p.chunk.key.z % 3 == 0;
    const bool junction = northbound && eastbound;
    const float left = roadCenter - roadHalfWidth, right = roadCenter + roadHalfWidth;
    const Vec3 center = p.origin + Vec3{roadCenter, roadSurface, roadCenter};

    const auto branch = [&](Vec3 a, Vec3 b) {
        if(ridge&&a.x==b.x&&p.chunk.key.x==3&&(p.chunk.key==chunkAt(ridge->road.front())||p.chunk.key==chunkAt(ridge->road.back()))){
            const Vec3 entrance=p.chunk.key==chunkAt(ridge->road.front())?ridge->road.front():ridge->road.back();
            p.chunk.roads.push_back({a,entrance,roadHalfWidth});
            p.chunk.roads.push_back({entrance,b,roadHalfWidth});
        }else if (junction) {
            p.chunk.roads.push_back({a, center, roadHalfWidth});
            p.chunk.roads.push_back({center, b, roadHalfWidth});
        } else {
            p.chunk.roads.push_back({a, b, roadHalfWidth});
        }
    };
    if (northbound) {
        if (p.chunk.key == regionalPoiChunk) {
            const Vec3 turnout = p.origin + Vec3{roadCenter, roadSurface, 16.f};
            p.chunk.roads.push_back({p.origin + Vec3{roadCenter, roadSurface, 0}, turnout, roadHalfWidth});
            p.chunk.roads.push_back({turnout, p.origin + Vec3{roadCenter, roadSurface, chunkSize}, roadHalfWidth});
            p.chunk.roads.push_back({turnout, p.origin + Vec3{16.f, roadSurface, 16.f}, 2.55f});
        } else {
            branch(p.origin + Vec3{roadCenter, roadSurface, 0}, p.origin + Vec3{roadCenter, roadSurface, chunkSize});
        }
        p.paving(Material::Asphalt, left, right, 0, chunkSize, roadSurface);
    }
    if (eastbound) {
        branch(p.origin + Vec3{0, roadSurface, roadCenter}, p.origin + Vec3{chunkSize, roadSurface, roadCenter});
        p.paving(Material::Asphalt, 0, junction ? left : chunkSize, left, right, roadSurface);
        if (junction) p.paving(Material::Asphalt, right, chunkSize, left, right, roadSurface);
    }

    const auto stripe = [&](bool alongZ, float crossAxis, float from, float to, Vec3 tint) {
        constexpr float hw = .037f;
        if (alongZ) p.paving(Material::Stone, crossAxis - hw, crossAxis + hw, from, to, roadSurface + .012f, tint);
        else p.paving(Material::Stone, from, to, crossAxis - hw, crossAxis + hw, roadSurface + .012f, tint);
    };
    for (bool alongZ : {true, false}) {
        if (!(alongZ ? northbound : eastbound)) continue;
        const Vec3 edgeTint{.9f, .93f, .83f};
        for (float side : {-1.f, 1.f}) {
            const float edge = roadCenter + side * (roadHalfWidth - .17f);
            stripe(alongZ, edge, 0, junction ? left - .1f : chunkSize, edgeTint);
            if (junction) stripe(alongZ, edge, right + .1f, chunkSize, edgeTint);
        }
        for (float mark = 2.f; mark < chunkSize; mark += 4.f) {
            if (junction && std::abs(mark - roadCenter) < roadHalfWidth + 1.f) continue;
            stripe(alongZ, roadCenter, mark - .72f, mark + .72f, {1.4f, 1.14f, .54f});
        }
    }

}

struct Footprint {
    float x, z, hx, hz;
    bool overlaps(Footprint other, float gap=.18f) const {
        return std::abs(x-other.x)<hx+other.hx+gap && std::abs(z-other.z)<hz+other.hz+gap;
    }
};

void roadFurniture(Placement p, DistrictCell cell) {
    if (!cell.northRoad || cell.kind==District::Country) return;
    std::vector<Footprint> occupied;
    for (const auto& e:p.chunk.entities) {
        if (e.role==Role::Decor) continue;
        const Vec3 u=rotate(e.pose.q,{e.half.x,0,0}), v=rotate(e.pose.q,{0,e.half.y,0}),
                   w=rotate(e.pose.q,{0,0,e.half.z});
        const auto local=e.pose.p-p.origin;
        const float doorClearance=e.role==Role::Door?1.1f:0.f;
        occupied.push_back({local.x,local.z,std::abs(u.x)+std::abs(v.x)+std::abs(w.x)+doorClearance,
                            std::abs(u.z)+std::abs(v.z)+std::abs(w.z)+doorClearance});
    }
    const auto reserve=[&](Footprint area) {
        // Entire reservation belongs to this chunk, with half the seam clearance on each side.
        if (area.x-area.hx<.18f || area.z-area.hz<.18f ||
            area.x+area.hx>chunkSize-.18f || area.z+area.hz>chunkSize-.18f) return false;
        constexpr float roadAndWalkway=4.35f;
        if (std::abs(area.x-roadCenter)<area.hx+roadAndWalkway ||
            (cell.eastRoad && std::abs(area.z-roadCenter)<area.hz+roadAndWalkway)) return false;
        if (p.chunk.key==regionalPoiChunk && area.x<roadCenter && std::abs(area.z-16.f)<area.hz+4.6f)
            return false;
        if (std::any_of(occupied.begin(),occupied.end(),[&](Footprint other){return area.overlaps(other);}))
            return false;
        occupied.push_back(area);
        return true;
    };
    const auto position=[&](float x,float z,float hx,float hz) -> std::optional<Vec3> {
        for (float offset:{0.f,2.5f,-2.5f,5.f,-5.f,7.5f,-7.5f}) {
            if (reserve({x,z+offset,hx,hz})) {
                const float y=groundHeight(p.seed,p.origin.x+x,p.origin.z+z+offset);
                return Vec3{x,y,z+offset};
            }
        }
        return {};
    };
    // The stop and lamp deliberately request the same verge point. The larger footprint wins.
    if (p.chunk.key==ChunkKey{} || cell.kind==District::Center || cell.kind==District::Roadside) {
        if (const auto base=position(30.85f,10.2f,.55f,1.50f)) {
            p.slot=2560;
            for (float side:{-1.f,1.f})
                p.box(Material::Metal,*base+Vec3{.45f,1.07f,side*1.24f},{.045f,1.07f,.045f});
            p.box(Material::Roof,*base+Vec3{0,2.18f,0},{.55f,.07f,1.50f},{.63f,.83f,1.03f});
            p.box(Material::Wood,*base+Vec3{.20f,.44f,0},{.26f,.08f,1.04f});
            p.box(Material::Metal,*base+Vec3{.47f,1.33f,0},{.04f,.74f,1.25f},{.58f,.75f,.71f});
        }
    }
    for (unsigned i=0;i<2;++i) {
        const float x=i==0?30.85f:20.54f;
        if (const auto base=position(x,10.2f,.27f,.42f)) {
            p.slot=2576+i*8;
            p.entity(Role::Static,Material::Metal,*base+Vec3{0,1.64f,0},{.10f,1.64f,.10f},
                     {.55f,.61f,.65f},Shape::Cylinder);
            p.box(Material::Metal,*base+Vec3{0,3.27f,-.17f},{.22f,.078f,.24f},{.77f,.74f,.64f});
        }
    }
}


struct Cottage {
    float halfWidth, halfDepth, rise;
    Vec3 wallTint, roofTint;
    bool divided, hookedPorch;
};

void furnishedCottage(Placement p, Cottage plan, Recipe recipe) {
    const unsigned partitionSlot=3000+(p.slot/128)*4;
    const float w = plan.halfWidth, d = plan.halfDepth;
    constexpr float eaves = 2.86f;
    constexpr float wallHalf = .095f;
    constexpr float opening = .775f;
    constexpr float doorTop = 2.34f;
    const Vec3 trim{.68f, .72f, .71f};
    const Vec3 timber{.78f, .68f, .56f};

    p.box(Material::Stone, {0, .023f, 0}, {w + .1f, .062f, d + .1f}, {.95f, 1.02f, 1.07f});
    // Continuous low sill and trim on the three blank faces.
    for (float side : {-1.f, 1.f}) {
        const float x = side * w;
        p.box(Material::Plaster, {x, (eaves + floorSurface) * .5f, 0},
              {wallHalf, (eaves - floorSurface) * .5f, d - wallHalf}, plan.wallTint);
        p.box(Material::Stone, {x + side * .028f, .24f, 0}, {.105f, .16f, d}, trim);
    }
    p.box(Material::Plaster, {0, (eaves + floorSurface) * .5f, d},
          {w + wallHalf, (eaves - floorSurface) * .5f, wallHalf}, plan.wallTint);
    p.box(Material::Stone, {0, .24f, d + .028f}, {w, .16f, .105f}, trim);

    // Façade openings are gaps in the wall collider. Glass has its own thin
    // body so props read the same surface that the player sees.
    const auto front = [&](float x0, float x1, float y0, float y1, Material material, Vec3 tint) {
        p.box(material, {(x0 + x1) * .5f, (y0 + y1) * .5f, -d},
              {(x1 - x0) * .5f, (y1 - y0) * .5f, wallHalf}, tint);
    };
    front(-opening, opening, doorTop, eaves, Material::Plaster, plan.wallTint);
    for (float side : {-1.f, 1.f}) {
        const float wc = side * (w + opening) * .5f;
        const float windowHalf = std::min(.79f, (w - opening) * .29f);
        const float x0 = wc - windowHalf, x1 = wc + windowHalf;
        const float edge0 = side < 0 ? -w - wallHalf : opening;
        const float edge1 = side < 0 ? -opening : w + wallHalf;
        front(edge0, x0, floorSurface, eaves, Material::Plaster, plan.wallTint);
        front(x1, edge1, floorSurface, eaves, Material::Plaster, plan.wallTint);
        front(x0, x1, floorSurface, 1.10f, Material::Plaster, plan.wallTint);
        front(x0, x1, 2.15f, eaves, Material::Plaster, plan.wallTint);
        p.box(Material::Glass, {wc, 1.625f, -d}, {windowHalf, .525f, .035f}, {.82f, .99f, 1.32f});
        for (float offset : {-windowHalf, 0.f, windowHalf})
            p.entity(Role::Decor, Material::Wood, {wc + offset, 1.625f, -d - .12f},
                     {.047f, .56f, .048f}, timber);
        for (float height : {1.10f, 1.625f, 2.15f})
            p.entity(Role::Decor, Material::Wood, {wc, height, -d - .12f}, {windowHalf + .075f, .047f, .05f}, timber);
        p.box(Material::Stone, {wc, 1.06f, -d - .07f}, {windowHalf + .14f, .052f, .19f}, trim);
    }
    p.box(Material::Stone, {0, .024f, -d - .18f}, {opening + .08f, .027f, .20f}, trim);
    p.entity(Role::Door, Material::Wood, {0, 1.19f, -d}, {.70f, 1.10f, .055f},
             {1.10f, .72f, .48f}, Shape::Box, {}, 24.f);
    for (float side : {-1.f, 1.f})
        p.entity(Role::Decor, Material::Wood, {side * (opening + .037f), 1.18f, -d - .13f},
                 {.038f, 1.12f, .06f}, timber);
    p.entity(Role::Decor, Material::Wood, {0, doorTop + .02f, -d - .13f}, {.82f, .058f, .06f}, timber);

    const float slope = std::atan2(plan.rise, w);
    const float roofHalf = (w + .55f) / (2.f * std::cos(slope));
    for (float side : {-1.f, 1.f}) {
        const auto angle = axisRotation({0, 0, 1}, -side * slope);
        const float x = side * (w + .55f) * .5f;
        const float cy = eaves + plan.rise * (1.f - std::abs(x) / w);
        p.entity(Role::Static, Material::Roof, {x, cy, 0}, {roofHalf, .105f, d + .43f}, plan.roofTint,
                 Shape::Box, angle);
        for (float end : {-1.f, 1.f})
            p.entity(Role::Decor, Material::Wood, {x, cy - .095f, end * (d + .40f)},
                     {roofHalf, .072f, .059f}, timber, Shape::Box, angle);
    }
    // Overlapping horizontal courses fill the pitched gable; the raking trim
    // covers their small steps on the exterior.
    constexpr int courses = 9;
    for (float side : {-1.f, 1.f}) {
        for (int i = 0; i < courses; ++i) {
            const float progress = static_cast<float>(i) / courses;
            const float cy = eaves + plan.rise * (progress + .5f / courses);
            p.entity(Role::Decor, Material::Wood, {0, cy, side * d},
                     {w * (1.f - progress), plan.rise * (.5f / courses + .002f), wallHalf}, timber);
        }
    }
    if (plan.hookedPorch) {
        for (float side : {-1.f, 1.f})
            p.box(Material::Wood, {side * 1.48f, 1.20f, -d - 1.06f}, {.083f, 1.20f, .083f}, timber);
        // Keep the low outer edge of the sloped porch roof above the swept leaf.
        p.entity(Role::Static, Material::Roof, {0, 2.51f, -d - .61f}, {1.7f, .075f, .83f}, plan.roofTint,
                 Shape::Box, axisRotation({1, 0, 0}, -.11f));
    }

    if (plan.divided) {
        auto additions=p;
        additions.slot=partitionSlot;
        // The original porch cottage keeps its historical slots, including the partition.
        auto& partition=plan.hookedPorch?p:additions;
        const float width = w - .94f;
        for (float side : {-1.f, 1.f})
            partition.box(Material::Plaster, {side * (.94f + width * .5f), 1.44f, .82f},
                  {width * .5f, 1.36f, .08f}, plan.wallTint);
        partition.box(Material::Wood, {0, 2.52f, .82f}, {.94f, .28f, .085f}, timber);
    }

    const Vec3 furniture{.88f, .72f, .58f};
    // The central aisle is always clear to the rear room.
    const float tableX = w - .86f;
    p.box(Material::Wood, {tableX, .84f, -1.32f}, {.63f, .075f, .68f}, furniture);
    for (float a : {-.49f, .49f}) {
        for (float b : {-.54f, .54f})
            p.box(Material::Wood, {tableX + a, .445f, -1.32f + b}, {.061f, .36f, .061f}, furniture);
    }
    p.box(Material::Wood, {-.71f - w * .47f, .32f, d - 1.31f}, {.62f, .24f, 1.12f}, timber);
    p.box(Material::Fabric, {-.71f - w * .47f, .615f, d - 1.31f},
          {.59f, .064f, 1.06f}, {1.14f, .79f, .63f});
    p.entity(Role::Decor, Material::Fabric, {-.71f - w * .47f, .729f, d - .65f},
             {.42f, .057f, .29f}, {1.15f, 1.03f, .90f});
    for (float y : {.18f, .79f, 1.40f})
        p.box(Material::Wood, {w - .47f, y, d - .73f}, {.37f, .069f, .58f}, furniture);

    p.prop(Material::Wood, {-w + .58f, .39f, -d + .86f}, {.33f, .303f, .30f}, furniture, 7.f,
           Shape::Box, recipe.between(4, -.25f, .25f));
    p.prop(Material::Wood, {tableX - .31f, 1.045f, -1.43f}, {.125f, .13f, .14f},
           {.91f, .69f, .51f}, 1.6f);
    p.prop(Material::Stone, {tableX + .32f, 1.086f, -1.62f}, {.125f, .17f, .125f},
           {.44f, .83f, .76f}, 1.4f, Shape::Vessel);
    p.prop(Material::Wood, {w - .49f, 1.603f, d - .72f}, {.26f, .134f, .27f},
           {.88f, .69f, .49f}, 2.7f, Shape::Box, recipe.between(7, -.1f, .1f));
}

struct Tree {
    float height, radius;
    bool conifer;
    Vec3 leafTint;
};

void tree(Placement& p, Vec3 base, Tree plant) {
    const float h = plant.height;
    p.entity(Role::Static, Material::Wood, base + Vec3{0, h * .32f - .12f, 0},
             {plant.radius, h * .32f + .12f, plant.radius}, {.59f, .48f, .39f}, Shape::Cylinder);
    if (plant.conifer) {
        for (int layer = 0; layer < 3; ++layer) {
            const auto i = static_cast<float>(layer);
            const float radius = h * (.222f - i * .039f);
            p.entity(Role::Decor, Material::Foliage, base + Vec3{0, h * (.48f + .14f * i), 0},
                     {radius, h * (.29f - .022f * i), radius}, plant.leafTint * (1.f + i * .075f), Shape::Cone);
        }
    } else {
        const unsigned trunkSlot=p.slot-1;
        const Recipe crown{hashAt(p.seed,plantStream ^ trunkSlot,p.chunk.key.x,p.chunk.key.z)};
        auto limbs=p;
        // Independent slots keep the trunk, foliage and adjacent prop IDs stable.
        limbs.slot=3350+(trunkSlot%256)*2;
        for (int branch = 0; branch < 4; ++branch) {
            const float angle = crown.between(0,0,2*pi)+static_cast<float>(branch)*2.0944f+crown.between(branch+1,-.22f,.22f);
            const float radius = h * (branch == 3 ? .237f : .206f);
            const float spread = branch == 3 ? 0.f : h * .153f;
            const Vec3 position{spread * std::cos(angle), h * (branch == 3 ? .87f : crown.between(branch+5,.64f,.76f)),
                                spread * std::sin(angle)};
            if(branch<2){
                const Vec3 start{0,.40f*h,0}, axis=position-start;
                const Vec3 dir=unit(axis);
                const float tilt=std::acos(std::clamp(dir.y,-1.f,1.f));
                limbs.entity(Role::Decor,Material::Wood,base+(position+start)*.5f,
                    {plant.radius*.52f,length(axis)*.5f,plant.radius*.52f},{.60f,.51f,.43f},
                    Shape::Cylinder,axisRotation(unit(cross({0,1,0},dir)),tilt));
            }
            p.entity(Role::Decor, Material::Foliage, base + position, {radius*1.12f, radius*.83f, radius},
                     plant.leafTint * (1.f + static_cast<float>(branch) * .08f), Shape::Sphere);
        }
    }
}

void fenceRail(Placement& p, float x, float z0, float z1) {
    const Vec3 stain{.8f,.72f,.60f};
    for (float z : {z0, z1})
        p.box(Material::Wood, {x, .52f, z}, {.078f, .52f, .078f}, stain);
    for (float y : {.43f, .77f})
        p.box(Material::Wood, {x, y, (z0 + z1) * .5f}, {.048f, .073f, (z1 - z0) * .5f}, stain);
}

void starterYard(Placement p) {
    p.slot = 128;
    const Recipe recipe{hashAt(p.seed, yardStream, p.chunk.key.x, p.chunk.key.z)};
    constexpr float apron = .012f;
    p.paving(Material::Stone, 10.36f, 11.64f, 2.25f, 13.37f, .016f, {.84f, .87f, .88f}, Role::Static);
    p.paving(Material::Earth, 12.45f, 21.35f, 3.9f, 11.85f, apron, {1.05f, .86f, .63f}, Role::Static);
    p.paving(Material::Earth, 3.1f, 8.5f, 5.2f, 12.9f, apron, {1.04f, .90f, .73f}, Role::Static);
    p.paving(Material::Stone, 18.85f, 20.35f, 11.85f, 15.05f, .015f, {1, 1, 1}, Role::Static);
    p.paving(Material::Stone, 11.66f, 22.35f, 2.0f, 2.76f, .016f, {.78f, .83f, .83f}, Role::Static);

    p.box(Material::Wood, {11.85f, .403f, 5.15f}, {.245f, .403f, .265f}, {.72f, .68f, .61f});
    p.box(Material::Wood, {11.85f, .805f, 5.15f}, {.36f, .045f, .34f}, {.84f, .75f, .62f});
    const auto box=starterBox(p.seed);
    assert((box.id&4095)==p.slot);
    p.prop(box.material,box.pose.p,box.half,box.tint,box.mass);

    // A walk-up ramp with a flat landing and unobstructed front/rear approaches.
    constexpr float landing = .992f, landingFront = 10.25f, rampFront = 6.85f, rampHalfThickness = .079f;
    const float rise = landing - apron, run = landingFront - rampFront;
    const auto rampAngle = axisRotation({1, 0, 0}, -std::atan2(rise, run));
    const Vec3 rampTop{5.36f, (apron + landing) * .5f, (rampFront + landingFront) * .5f};
    p.entity(Role::Static, Material::Wood, rampTop - rotate(rampAngle, {0, rampHalfThickness, 0}),
             {1.28f, rampHalfThickness, std::hypot(rise, run) * .5f},
             {.88f, .74f, .55f}, Shape::Box, rampAngle);
    p.box(Material::Wood, {5.36f, landing * .5f, 11.03f}, {1.28f, landing * .5f, .78f}, {.76f, .68f, .59f});
    p.box(Material::Wood, {7.10f, .26f, 11.03f}, {.46f, .26f, .78f}, {.83f, .76f, .69f});
    p.prop(Material::Rubber, {5.37f, landing + .265f, 11.20f}, {.265f, .265f, .265f}, {1.13f, .84f, .54f},
           1.35f, Shape::Sphere);

    for (int i = 0; i < 3; ++i) {
        const float x = 13.5f + static_cast<float>(i) * 1.43f;
        const float z = 9.64f + static_cast<float>(i % 2) * .33f;
        p.box(Material::Wood, {x, .07f, z}, {.58f, .07f, .56f}, {.62f, .56f, .52f});
        for (int level = 0; level < 2 + i; ++level) {
            const float y = .415f + static_cast<float>(level) * .55f;
            p.prop(Material::Wood, {x, y, z}, {.33f, .275f, .31f},
                   {1.00f, .78f + .05f * static_cast<float>(level), .56f}, 4.9f + static_cast<float>(i));
        }
    }

    for (unsigned i = 0; i < 15; ++i) {
        const float x = 13.18f + static_cast<float>(i % 5) * 1.66f + recipe.between(i, -.15f, .15f);
        const float z = 4.66f + static_cast<float>(i / 5) * 1.34f + recipe.between(i + 100, -.12f, .13f);
        const float dim = recipe.between(i + 40, .23f, .39f);
        const float yaw = recipe.between(i + 120, -.46f, .46f);
        if (i % 3 == 0) {
            p.prop(Material::Rubber, {x, apron + dim, z}, {dim, dim, dim}, {1.29f, .98f, .71f},
                   1.7f + dim * 4.f, Shape::Sphere);
        } else if (i % 3 == 1) {
            p.prop(Material::Metal, {x, apron + dim * 1.39f, z}, {dim, dim * 1.39f, dim},
                   {.53f, .88f, .81f}, 7.5f + dim * 19.f, Shape::Cylinder);
        } else {
            p.prop(Material::Wood, {x, apron + dim * .80f, z}, {dim * 1.15f, dim * .80f, dim},
                   {.93f, .71f, .60f}, 3.8f + dim * 10.f, Shape::Box, yaw);
        }
    }

    for (int i = 0; i < 4; ++i) {
        const float z = 8.18f + static_cast<float>(i) * .97f;
        const Vec3 tint = i % 2 ? Vec3{.54f, .84f, .80f} : Vec3{1.27f, .72f, .47f};
        p.prop(Material::Metal, {20.48f, apron + .52f, z}, {.35f, .52f, .35f}, tint, 15.f + 6.f * static_cast<float>(i),
               Shape::Cylinder);
    }
    auto soundDemo=p;
    soundDemo.slot=2450;
    soundDemo.prop(Material::Wood,{19.20f,apron+.42f,9.0f},{.32f,.42f,.32f},
                   {1.25f,.87f,.52f},9.f,Shape::Cylinder);

    p.box(Material::Stone, {17.91f, .27f, 10.61f}, {.83f, .27f, .40f}, {.77f, .80f, .83f});
    p.prop(Material::Metal, {17.85f, .69f, 10.60f}, {.38f, .15f, .29f},
           {.65f, .62f, .58f}, 27.f, Shape::Box, .16f);
    for (float x : {3.68f, 4.57f, 5.46f, 6.35f, 7.24f}) {
        const float dim = recipe.between(static_cast<unsigned>(x * 10), .17f, .29f);
        p.prop(Material::Stone, {x, apron + dim, 5.87f}, {dim, dim, dim}, {.83f, .88f, .94f}, 5.f + dim * 31.f,
               Shape::Sphere);
    }
    p.prop(Material::Wood, {7.78f, apron + .32f, 8.53f}, {.41f, .32f, .37f}, {.78f, .67f, .51f}, 14.f);
    p.prop(Material::Fabric, {8.83f, .275f, 9.68f}, {.38f, .275f, .37f}, {.89f, .74f, .58f}, 2.5f,
           Shape::Box, -.42f);
    fenceRail(p, 2.94f, 5.47f, 8.9f);
    fenceRail(p, 2.94f, 9.22f, 12.43f);
    tree(p, {2.26f, 0, 2.15f}, {5.95f, .24f, false, {.9f, 1.12f, .70f}});
    tree(p, {3.29f, 0, 18.67f}, {6.4f, .23f, true, {.86f, 1.03f, .83f}});
    tree(p, {30.64f, 0, 16.83f}, {5.8f, .21f, true, {.91f, 1.02f, .81f}});
}


void regionalRelayPoi(Placement p) {
    // Dedicated slot range 3200..3300 leaves road, tree and furniture slots untouched.
    p.slot = 3200;
    const float left = roadCenter - roadHalfWidth;
    p.paving(Material::Asphalt, 15.6f, left, 13.45f, 18.55f, roadSurface);
    for (float edge : {13.62f, 18.38f})
        p.paving(Material::Stone, 15.6f, left - .1f, edge - .037f, edge + .037f, roadSurface + .012f, {.9f, .93f, .83f});
    p.paving(Material::Stone, 5.5f, 15.6f, 9.8f, 22.4f, .018f, {.83f, .87f, .89f}, Role::Static);
    p.paving(Material::Earth, 5.2f, 15.8f, 22.4f, 24.0f, .012f, {.95f, .85f, .70f}, Role::Static);

    // Open-front relay shelter facing east toward the turnout.
    const Vec3 wall{.90f, .94f, .97f};
    const Vec3 trim{.66f, .71f, .73f};
    const Vec3 tealRoof{.36f, .77f, .79f};
    const Vec3 steel{.52f, .59f, .64f};
    p.box(Material::Stone, {8.6f, .04f, 16.0f}, {2.2f, .04f, 4.2f}, trim);
    p.box(Material::Plaster, {6.65f, 1.44f, 16.0f}, {.10f, 1.40f, 4.1f}, wall);
    for (float z : {12.0f, 20.0f})
        p.box(Material::Plaster, {8.15f, 1.44f, z}, {1.60f, 1.40f, .10f}, wall);
    for (float z : {12.2f, 19.8f})
        p.box(Material::Metal, {10.55f, 1.44f, z}, {.075f, 1.40f, .075f}, steel);
    p.box(Material::Roof, {8.75f, 2.94f, 16.0f}, {2.35f, .11f, 4.45f}, tealRoof);
    p.entity(Role::Decor, Material::Wood, {11.02f, 2.93f, 16.0f}, {.06f, .19f, 3.6f}, {.32f, .68f, .72f});

    // Signal mast north of the shelter; its live status beacon is rendered by Gameplay.
    p.box(Material::Stone, {8.5f, .24f, 21.3f}, {.62f, .24f, .62f}, trim);
    p.entity(Role::Static, Material::Metal, {8.5f, 4.48f, 21.3f}, {.13f, 4.0f, .13f}, steel, Shape::Cylinder);
    p.box(Material::Metal, {8.5f, 7.35f, 21.3f}, {.12f, .08f, 1.15f}, {.72f, .76f, .78f});
    p.box(Material::Metal, {8.5f, 6.45f, 21.3f}, {.95f, .07f, .10f}, {.72f, .76f, .78f});

    // Turnout marker post well clear of the northbound road corridor.
    p.entity(Role::Static, Material::Metal, {19.4f, 1.05f, 12.2f}, {.07f, 1.05f, .07f}, steel, Shape::Cylinder);
    p.box(Material::Metal, {19.4f, 1.78f, 12.2f}, {.48f, .26f, .05f}, tealRoof);

    // Keeper workbench supporting the owned spare relay coil.
    p.box(Material::Wood, {8.2f, .83f, 16.0f}, {.56f, .065f, .78f}, {.86f, .71f, .54f});
    for (float dx : {-.44f, .44f})
        for (float dz : {-.64f, .64f})
            p.box(Material::Wood, {8.2f + dx, .41f, 16.0f + dz}, {.06f, .38f, .06f}, {.74f, .62f, .48f});

    p.slot = regionalPoiCoilSlot;
    p.prop(Material::Metal, {8.2f, 1.085f, 16.0f}, {.17f, .19f, .17f}, {1.32f, .86f, .34f}, 4.2f, Shape::Cylinder);
}

void populate(Placement p, DistrictCell district) {
    const ChunkKey key = p.chunk.key;
    if (key == ChunkKey{}) {
        starterYard(p);
        const Recipe recipe{hashAt(p.seed, parcelStream, 0, 0)};
        auto main = p;
        const float depth = recipe.between(3, 3.9f, 4.35f);
        main.origin = {11, 0, 13.5f + depth};
        main.slot = 512;
        furnishedCottage(main, {recipe.between(0, 4.65f, 5.10f), depth, recipe.between(1, 1.26f, 1.63f),
                                {1.10f, 1.03f, .84f}, {1.13f, .86f, .68f}, true, true}, recipe);
        p.origin = {19.6f, 0, 18.2f};
        p.slot = blueCottageSlot;
        furnishedCottage(p, {recipe.between(10, 2.38f, 2.56f), recipe.between(11, 3.10f, 3.33f), .97f,
                             {.81f, 1.03f, 1.08f}, {.72f, .90f, 1.10f}, false, false}, recipe);
        // The clerk's open-front shop leaves the existing yard approach and box route clear.
        p.origin = {}; // Shop coordinates are relative to the yard, not the blue cottage.
        p.slot = 896;
        p.paving(Material::Stone, 7.92f, 10.28f, 2.82f, 4.85f, .018f, {.85f,.91f,.95f}, Role::Static);
        for(float x : {7.98f,10.22f})
            p.box(Material::Wood, {x,1.18f,4.73f}, {.08f,1.18f,.08f}, {.69f,.77f,.87f});
        p.box(Material::Roof, {9.10f,2.43f,3.97f}, {1.26f,.075f,.94f}, {.61f,.92f,1.30f});
        p.entity(Role::Decor,Material::Wood,{9.10f,2.42f,3.02f},{1.03f,.19f,.055f},{.54f,.80f,1.15f});
        return;
    }
    if (key == regionalPoiChunk) {
        regionalRelayPoi(p);
    }
    const bool town = district.kind>=District::Hamlet;
    const bool northbound=district.northRoad,eastbound=district.eastRoad;
    if (town) {
        p.slot = 128;
        const float pathEnd = northbound ? roadCenter - roadHalfWidth : chunkSize;
        p.paving(Material::Earth, 1.52f, 2.48f, 0.f, eastbound ? roadCenter - roadHalfWidth : chunkSize,
                 .012f, {.9f, .84f, .74f}, Role::Static);
        for (float z : {1.8f, 12.5f})
            p.paving(Material::Stone, 2.48f, pathEnd, z - .45f, z + .45f, .012f, {.73f, .78f, .71f}, Role::Static);

        constexpr std::array<Vec3, 4> lots{{{7.25f, 0, 7.7f}, {16.35f, 0, 7.7f},
                                            {7.25f, 0, 18.4f}, {16.35f, 0, 18.4f}}};
        for (unsigned i = 0; i < lots.size(); ++i) {
            const Recipe recipe{hashAt(p.seed, parcelStream ^ i, key.x, key.z)};
            if (district.kind==District::Hamlet && i!=2) continue;
            if (district.kind==District::Town && recipe.between(1, 0, 1) < .43f && i != 2) continue;
            const auto center = lots[i] + Vec3{recipe.between(2, -.82f, .80f), 0, recipe.between(3, -.45f, .62f)};
            const float depth = recipe.between(4, 2.64f, 3.19f);
            p.paving(Material::Stone, center.x - .65f, center.x + .65f, i < 2 ? 2.25f : 12.95f,
                     center.z - depth - .35f, .012f, {1, 1, 1}, Role::Static);
            const Vec3 walls{recipe.between(5, .77f, 1.12f), recipe.between(6, .85f, 1.10f),
                             recipe.between(7, .73f, 1.12f)};
            const Vec3 roof{recipe.between(8, .64f, 1.18f), recipe.between(9, .70f, 1.05f),
                            recipe.between(10, .64f, 1.04f)};
            auto house = p;
            house.origin = p.origin + center;
            house.slot = 512 + i * 128;
            const bool divided = district.kind==District::Center && i==2;
            furnishedCottage(house, {recipe.between(11, 2.4f, 3.15f), depth, recipe.between(12, .89f, 1.39f),
                                     walls, roof, divided, false}, recipe);
        }
    }

    for (unsigned i = 0; i < 16; ++i) {
        const Recipe recipe{hashAt(p.seed, plantStream ^ i, key.x, key.z)};
        const float x = 3.9f + static_cast<float>(i % 4) * 8.f + recipe.between(1, -2.5f, 2.5f);
        const float z = 3.9f + static_cast<float>(i / 4) * 8.f + recipe.between(2, -2.5f, 2.5f);
        if (town && x < 20.5f && z < 21.8f) continue;
        if (key == regionalPoiChunk && x < 22.0f && z > 6.0f && z < 26.5f) continue;
        if ((northbound && std::abs(x - roadCenter) < 3.8f)
            || (eastbound && std::abs(z - roadCenter) < 3.8f)) continue;
        const float y = groundHeight(p.seed, p.origin.x + x, p.origin.z + z);
        const Vec3 leaves{recipe.between(3, .76f, 1.13f), recipe.between(4, .84f, 1.10f),
                          recipe.between(5, .66f, 1.09f)};
        p.slot = 2048 + i * 8;
        tree(p, {x, y, z}, {recipe.between(6, 4.2f, 8.9f), recipe.between(7, .19f, .36f),
                            recipe.between(8, 0, 1) > .32f, leaves});
        const float radius = recipe.between(9, .16f, .39f);
        p.entity(Role::Decor, Material::Foliage, {x + .73f, y + .21f, z - .4f},
                 {radius, radius, radius}, leaves * 1.05f, Shape::Sphere);
    }
}

void placeRidgeResident(Placement& site,Vec3 local,Vec3 coat,unsigned slot){
    site.slot=slot;
    site.box(Material::Fabric,local+Vec3{0,.83f,0},{.25f,.46f,.17f},coat);
    site.entity(Role::Decor,Material::Plaster,local+Vec3{0,1.50f,0},{.16f,.21f,.16f},{1.09f,.84f,.66f},Shape::Sphere);
    for(float side:{-1.f,1.f})
        site.box(Material::Fabric,local+Vec3{side*.12f,.24f,0},{.08f,.24f,.12f},{.50f,.63f,.76f});
}

void ridgeSettlements(Placement p,const RidgeRegion& ridge,bool plants=true){
    for(const auto& lot:ridge.lots){
        if(chunkAt(lot.center)!=p.chunk.key)continue;
        Placement site=p;site.origin=lot.center;
        site.slot=lot.workshop?3660:3520;
        if(!lot.workshop){
            const bool upper=ridge.northOffset!=0;
            furnishedCottage(site,{upper?3.55f:3.35f,3.25f,1.22f,{1.04f,.99f,.82f},
                                    upper?Vec3{1.02f,.70f,.54f}:Vec3{.89f,1.04f,.98f},upper,false},
                             {hashAt(p.seed,parcelStream,p.chunk.key.x,p.chunk.key.z)});
            if(ridge.regional){
                const auto property=timberSite(p.seed,unsigned(upper));
                site.slot=3776;
                const auto& part=property.component;
                site.box(part.material,part.pose.p-site.origin,part.half,part.tint);
                const auto local=part.pose.p-site.origin;
                for(float side:{-1.f,1.f})
                    site.box(Material::Wood,local+Vec3{side*(part.half.x+.09f),-.06f,0},{.08f,.61f,.105f},{.59f,.62f,.51f});
                const Vec3 weight{part.pose.p.x,0,part.pose.p.z-1.9f};
                site.prop(Material::Stone,{weight.x-site.origin.x,
                    groundHeight(p.seed,weight.x,weight.z,&ridge)-site.origin.y+.29f,weight.z-site.origin.z},
                    {.26f,.26f,.26f},{.63f,.73f,.75f},9.f,Shape::Sphere);
                placeRidgeResident(site,property.owner-site.origin,upper?Vec3{.63f,.97f,.69f}:Vec3{.95f,.64f,.37f},3784);
            }
            continue;
        }
        const Vec3 walls{.85f,.77f,.60f};
        site.box(Material::Stone,{0,-.035f,0},{5.05f,.075f,3.85f},{.94f,.91f,.84f});
        site.box(Material::Wood,{0,1.5f,-3.7f},{5.f,1.46f,.12f},walls);
        for(float side:{-1.f,1.f}){
            site.box(Material::Wood,{side*4.9f,1.5f,0},{.12f,1.46f,3.7f},walls);
            site.box(Material::Wood,{side*3.46f,1.5f,3.7f},{1.55f,1.46f,.12f},walls);
        }
        site.box(Material::Roof,{0,3.05f,0},{5.3f,.15f,4.2f},{1.10f,.76f,.49f});
        site.box(Material::Wood,{-3.45f,.85f,-2.4f},{1.02f,.09f,.55f},{1.f,.88f,.64f});
        site.box(Material::Metal,{-3.85f,.39f,-2.4f},{.08f,.37f,.47f},{.71f,.82f,.88f});
        site.box(Material::Metal,{-2.99f,.39f,-2.4f},{.08f,.37f,.47f},{.71f,.82f,.88f});
        site.box(Material::Wood,{2.9f,.19f,-1.72f},{1.25f,.09f,.69f},{.72f,.81f,.77f});
        for(float side:{-1.f,1.f})
            site.prop(Material::Wood,{2.9f+side*.57f,.48f,-1.72f},{.41f,.20f,.43f},{1.20f,.87f,.58f},6.6f);
        if(ridge.regional&&!ridge.northOffset)
            placeRidgeResident(site,workshopForemanPoint(p.seed)-site.origin,{.34f,.84f,.99f},3790);
        if(ridge.northOffset){
            site.box(Material::Wood,{-2.4f,.87f,1.55f},{1.65f,.82f,.50f},{.62f,.77f,.72f});
            site.box(Material::Metal,{-2.4f,1.72f,1.55f},{1.70f,.065f,.54f},{.68f,.88f,.85f});
            site.box(Material::Fabric,{2.85f,2.82f,3.77f},{1.54f,.16f,.095f},{.68f,.93f,.78f});
        }
    }
    if(!plants)return;
    p.slot=2304;
    const Recipe recipe{hashAt(p.seed,plantStream^0x9876u,p.chunk.key.x,p.chunk.key.z)};
    for(unsigned i=0;i<12;++i){
        const Vec3 local{recipe.between(i,.8f,31.2f),0,recipe.between(i+16,.8f,31.2f)};
        const auto point=p.origin+local;
        if(point.x>211.f||point.z>116.5f+ridge.northOffset||projectRoad(ridge,point).distance<7.4f)continue;
        const bool occupied=std::any_of(ridge.lots.begin(),ridge.lots.end(),[&](const RidgeLot& lot){
            return (std::abs(point.x-lot.center.x)<lot.half.x+2.5f&&
                    std::abs(point.z-lot.center.z)<lot.half.z+2.5f)||
                   project(point,lot.access,frontOf(lot)).distance<16.f;
        });
        if(occupied)continue;
        Vec3 base=local;base.y=groundHeight(p.seed,point.x,point.z,&ridge);
        tree(p,base,{recipe.between(i+32,4.2f,7.4f),recipe.between(i+48,.17f,.28f),i%4==0,{.84f,1.03f,.71f}});
    }
}

// Clip the union of road footprints once on the same diagonals as the Jolt
// terrain. Interpolated crossing vertices therefore lie on the collision plane.
void plannedRoads(Placement p,const RidgeRegion& ridge){
    constexpr int cells=32;
    constexpr float step=chunkSize/cells;
    const auto& plan=ridge.plan;
    const auto origin=p.origin;
    float field[cells+1][cells+1];
    for(auto& row:field)std::fill(std::begin(row),std::end(row),100.f);
    for(const auto& edge:plan.edges){
        const auto a=plan.nodes[edge.from],b=plan.nodes[edge.to];
        if(!p.survey&&edge.kind!=RoadClass::Access&&chunkAt((a+b)*.5f)==p.chunk.key)
            p.chunk.roads.push_back({a,b,edge.width});
        const float pad=edge.width+2*step;
        const int x0=std::max(0,int(std::floor((std::min(a.x,b.x)-pad-origin.x)/step)));
        const int z0=std::max(0,int(std::floor((std::min(a.z,b.z)-pad-origin.z)/step)));
        const int x1=std::min(cells,int(std::ceil((std::max(a.x,b.x)+pad-origin.x)/step)));
        const int z1=std::min(cells,int(std::ceil((std::max(a.z,b.z)+pad-origin.z)/step)));
        for(int z=z0;z<=z1;++z)for(int x=x0;x<=x1;++x){
            const auto distance=project(origin+Vec3{x*step,0,z*step},a,b).distance;
            field[z][x]=std::min(field[z][x],std::sqrt(distance)-edge.width);
        }
    }
    auto& mesh=p.chunk.pavement;
    struct Sample {Vec3 point;float distance;};
    const auto sample=[&](int x,int z){return Sample{origin+Vec3{x*step,0,z*step},field[z][x]};};
    const auto face=[&](std::array<Sample,3> input){
        std::array<Vec3,4> polygon;unsigned count=0;
        for(unsigned i=0;i<3;++i){
            const auto a=input[i],b=input[(i+1)%3];
            if(a.distance<=0)polygon[count++]=a.point;
            if((a.distance<0&&b.distance>0)||(a.distance>0&&b.distance<0))
                polygon[count++]=a.point+(b.point-a.point)*(a.distance/(a.distance-b.distance));
        }
        if(count<3)return;
        const unsigned base=unsigned(mesh.vertices.size());
        for(unsigned i=0;i<count;++i){
            auto q=polygon[i];
            // Interpolate the already-generated terrain triangle under this vertex.
            const float u=(q.x-origin.x)/spacing,v=(q.z-origin.z)/spacing;
            const int x=std::clamp(int(u),0,samples-1),z=std::clamp(int(v),0,samples-1);
            const auto at=[&](int dx,int dz){return p.chunk.ground.vertices[(z+dz)*(samples+1)+x+dx].y;};
            const float fx=u-x,fz=v-z;
            q.y=roadSurface+(fx+fz<=1?at(0,0)*(1-fx-fz)+at(1,0)*fx+at(0,1)*fz:
                at(1,1)*(fx+fz-1)+at(1,0)*(1-fz)+at(0,1)*(1-fx));
            mesh.vertices.push_back(q);
        }
        for(unsigned i=2;i<count;++i)mesh.indices.insert(mesh.indices.end(),{base,base+i-1,base+i});
    };
    for(int z=0;z<cells;++z){
        int run=-1;
        for(int x=0;x<=cells;++x){
            if(p.survey){
                const bool paved=x<cells&&(field[z][x]+field[z+1][x+1]+field[z][x+1]+field[z+1][x])<=0;
                if(paved&&run<0)run=x;
                if(!paved&&run>=0){
                    p.survey->push_back({origin+Vec3{(x+run)*step*.5f,0,(z+.5f)*step},
                                         {(x-run)*step*.5f,0,step*.5f},{.54f,.58f,.59f}});
                    run=-1;
                }
            }else if(x<cells){
                face({sample(x,z),sample(x,z+1),sample(x+1,z)});
                face({sample(x+1,z),sample(x,z+1),sample(x+1,z+1)});
            }
        }
    }
}

void ridgeRoads(Placement p,const RidgeRegion& ridge){
    if(ridge.network){plannedRoads(p,ridge);return;}
    auto& chunk=p.chunk;
    auto& mesh=chunk.pavement;
    const auto addStrip=[&](Vec3 a,Vec3 b,Vec3 startSide,Vec3 endSide,float width,bool route){
        const Vec3 midpoint=(a+b)*.5f;
        if(p.survey){
            const unsigned marks=unsigned(std::ceil(length(b-a)/1.4f));
            for(unsigned i=0;i<=marks;++i){
                const auto point=a+(b-a)*(float(i)/marks);
                if(chunkAt(point-Vec3{width,0,width}).x>chunk.key.x||
                   chunkAt(point+Vec3{width,0,width}).x<chunk.key.x||
                   chunkAt(point-Vec3{width,0,width}).z>chunk.key.z||
                   chunkAt(point+Vec3{width,0,width}).z<chunk.key.z)continue;
                p.survey->push_back({point,{width,0,width},{.54f,.58f,.59f}});
            }
            return;
        }
        if(chunkAt(midpoint)!=chunk.key)return;
        if(route)chunk.roads.push_back({a,b,width});
        constexpr unsigned across=8,along=8;
        const auto base=unsigned(mesh.vertices.size());
        for(unsigned v=0;v<=along;++v){
            const float t=float(v)/along;
            const auto center=a+(b-a)*t,side=startSide+(endSide-startSide)*t;
            for(unsigned u=0;u<=across;++u){
                auto point=center+side*(width*(2.f*float(u)/across-1.f));
                point.y=groundHeight(p.seed,point.x,point.z,&ridge)+.052f;
                mesh.vertices.push_back(point);
            }
        }
        for(unsigned v=0;v<along;++v)for(unsigned u=0;u<across;++u){
            const unsigned i=base+v*(across+1)+u;
            mesh.indices.insert(mesh.indices.end(),{i,i+across+1,i+1,i+1,i+across+1,i+across+2});
        }
    };
    const auto lateral=[](Vec3 delta){return unit(Vec3{delta.z,0,-delta.x});};
    for(unsigned i=1;i<ridge.road.size();++i){
        const Vec3 a=ridge.road[i-1],b=ridge.road[i];
        const Vec3 left=ridge.road[i>1?i-2:0],right=ridge.road[std::min(i+1,unsigned(ridge.road.size()-1))];
        addStrip(a,b,lateral(b-left),lateral(right-a),ridge.halfWidth,true);
    }
    for(const auto& lot:ridge.lots){
        const auto front=frontOf(lot),side=lateral(front-lot.access);
        addStrip(lot.access,front,side,side,lot.workshop?2.2f:1.15f,false);
    }
}

Chunk generateNetwork(std::uint32_t seed,ChunkKey key,const RidgeRegion* ridge,WorldGeneration generation,
                      bool lodOnly=false,std::vector<MapPatch>* survey=nullptr) {
    Chunk chunk;
    chunk.key=key;
    chunk.groundId=generatedId(seed,key,1);
    if(!survey)net::generateChunkTerrain(seed,chunk);
    net::generateChunkSurfaces(seed,chunk,survey);
    const Placement site{chunk,seed,{key.x*chunkSize,0,key.z*chunkSize},0,survey};
    if(key==ChunkKey{})populate(site,classify(seed,key));
    if(key==regionalPoiChunk)regionalRelayPoi(site);
    if(ridge&&ridgeParcels(key,*ridge))ridgeSettlements(site,*ridge,false);
    net::generateChunkDetails(seed,chunk,survey,lodOnly,generation==WorldGeneration::Neighborhood||generation==WorldGeneration::Living,generation==WorldGeneration::Living);
    return chunk;
}

Chunk generate(std::uint32_t seed,ChunkKey key,const RidgeRegion* ridge) {
    Chunk chunk;
    chunk.key = key;
    chunk.groundId = generatedId(seed, key, 1);
    chunk.ground = terrain(seed,key,ridge);
    const Placement p{chunk, seed, {static_cast<float>(key.x) * chunkSize, 0,
                                    static_cast<float>(key.z) * chunkSize}};
    const auto district=classify(seed,key);
    roads(p,ridge);
    if(ridge&&ridgeParcels(key,*ridge))ridgeSettlements(p,*ridge);
    else {populate(p,district);roadFurniture(p,district);}
    if(ridge&&key.x==3&&(key==chunkAt(ridge->road.front())||key==chunkAt(ridge->road.back()))){
        const auto junction=key==chunkAt(ridge->road.front())?ridge->road.front():ridge->road.back();
        std::erase_if(chunk.entities,[&](const Entity& e){
            const auto offset=e.pose.p-junction;
            return (e.role==Role::Static||e.role==Role::Prop)&&std::abs(offset.x)<5.8f&&std::abs(offset.z)<7.2f;
        });
    }
    if(ridge)ridgeRoads(p,*ridge);
    return chunk;
}

constexpr int loadRadius = 2;
constexpr int unloadRadius = 3;
constexpr unsigned installLimit = 2;

int distance(ChunkKey a, ChunkKey b) {
    return std::max(std::abs(a.x - b.x), std::abs(a.z - b.z));
}

} // namespace

Entity starterBox(std::uint32_t seed) {
    return {generatedId(seed,ChunkKey{},135),Role::Prop,Shape::Box,Material::Wood,
            {{11.85f,1.055f,5.15f}},{.23f,.205f,.23f},{1.28f,.88f,.51f},3.4f};
}

Vec3 ridgeRoadPoint(unsigned seed,unsigned step){
    if(step==0)return ridgeSouthJunction;
    if(step>=ridgeRoadSteps)return ridgeNorthJunction;
    const float t=float(step)/ridgeRoadSteps;
    const Recipe recipe{hashAt(seed,terrainStream^0x9152u,4,2)};
    const float bend=std::sin(pi*t);
    return {ridgeSouthJunction.x+recipe.between(0,58.f,71.f)*bend,
            recipe.between(1,5.3f,7.2f)*bend*bend,
            std::lerp(ridgeSouthJunction.z,ridgeNorthJunction.z,t)-7.6f*std::sin(2.f*pi*t)};
}

RidgeLot ridgeLot(unsigned seed,bool workshop){
    const Vec3 access=ridgeRoadPoint(seed,workshop?31u:10u);
    const Recipe recipe{hashAt(seed,parcelStream^0x9152u,4,2)};
    const float grade=access.y+recipe.between(workshop?1:0,.42f,.82f);
    return {{access.x,grade,access.z+(workshop?-14.2f:13.7f)},access,
            workshop?Vec3{6.3f,0,5.2f}:Vec3{4.75f,0,5.55f},workshop};
}

Vec3 upperRidgeRoadPoint(unsigned seed,unsigned step){
    const auto inherited=ridgeRoadPoint(upperRidgeSeed(seed),step)+upperRidgeOffset;
    if(step==0||step>=ridgeRoadSteps)return inherited;
    const float t=float(step)/ridgeRoadSteps;
    const float window=std::sin(pi*t)*std::sin(pi*t);
    const Recipe recipe{hashAt(seed,terrainStream^0x24cd31u,4,5)};
    return inherited+Vec3{-recipe.between(0,5.f,9.f)*window*std::sin(2.f*pi*t),
                          -.65f*window*std::cos(2.f*pi*t),
                          recipe.between(1,2.f,5.f)*window*std::sin(2.f*pi*t)};
}
RidgeLot upperRidgeLot(unsigned seed,bool depot){
    auto lot=ridgeLot(upperRidgeSeed(seed),depot);
    const auto access=upperRidgeRoadPoint(seed,depot?31u:10u);
    lot.center=lot.center+access-lot.access;
    lot.access=access;
    return lot;
}
TimberSite timberSite(unsigned seed,unsigned index){
    const auto lot=index?upperRidgeLot(seed,false):ridgeLot(seed,false);
    const ChunkKey home=chunkAt(lot.center);
    const Entity part{generatedId(seed,home,3776),Role::Static,Shape::Box,Material::Wood,
        {lot.center+Vec3{2.25f,.69f,-4.30f}},{.97f,.43f,.07f},{.90f,.74f,.53f}};
    return {part,lot.center+Vec3{-2.35f,.05f,-4.65f},generatedId(seed,home,3784),generatedId(seed,home,3779),home};
}
Id workshopForeman(unsigned seed){return generatedId(seed,chunkAt(ridgeLot(seed,true).center),3790);}
Vec3 workshopForemanPoint(unsigned seed){return ridgeLot(seed,true).center+Vec3{-2.38f,.05f,2.08f};}
Id workshopBundle(unsigned seed,unsigned index){
    return generatedId(seed,chunkAt(ridgeLot(seed,true).center),3671+index);
}

static const RidgeRegion* cachedRegion(unsigned seed,ChunkKey key,WorldGeneration generation){
    struct Cache {
        unsigned seed{};
        WorldGeneration version{WorldGeneration::Legacy};
        std::optional<RidgeRegion> south,north;
    };
    constexpr unsigned count=unsigned(WorldGeneration::Living)-unsigned(WorldGeneration::Legacy)+1;
    thread_local std::array<Cache,count> caches;
    auto& cache=caches.at(unsigned(generation)-unsigned(WorldGeneration::Legacy));
    if(seed!=cache.seed||generation!=cache.version){
        cache={seed,generation};
        if(generation!=WorldGeneration::Legacy)
            cache.south.emplace(seed,0.f,regionalWorld(generation),networkWorld(generation));
        if(regionalWorld(generation))
            cache.north.emplace(seed,upperRidgeOffset.z,true,networkWorld(generation));
    }
    return ridgeFor(key,cache.south,cache.north);
}

float net::preservedRidgeHeight(std::uint32_t seed,float x,float z,bool upper,float base){
    const auto* ridge=cachedRegion(seed,upper?ChunkKey{4,4}:ChunkKey{4,1},WorldGeneration::Regional);
    return ridgeTerrain({x,0,z},base,*ridge);
}

Chunk distantScenery(unsigned seed,ChunkKey key,WorldGeneration generation) {
    const auto* ridge=cachedRegion(seed,key,generation);
    auto chunk=networkWorld(generation)?generateNetwork(seed,key,ridge,generation,true):generate(seed,key,ridge);
    // Retain identical terrain boundaries and large silhouettes. Never feed
    // these descriptors into simulation, navigation or save registration.
    std::erase_if(chunk.entities,[](const Entity& e){
        if(e.role!=Role::Static && e.role!=Role::Decor)return true;
        if(e.material==Material::Glass || e.material==Material::Fabric || isTimberComponent(e))return true;
        const float extent=std::max({e.half.x,e.half.y,e.half.z});
        return extent<1.0f;
    });
    chunk.roads.clear();
    return chunk;
}

std::vector<MapPatch> surveyTile(unsigned seed,ChunkKey key,WorldGeneration generation) {
    Chunk scratch;
    scratch.key=key;
    std::vector<MapPatch> patches;
    if(networkWorld(generation)){
        generateNetwork(seed,key,cachedRegion(seed,key,generation),generation,true,&patches);
        return patches;
    }
    Placement p{scratch,seed,{key.x*chunkSize,0,key.z*chunkSize},0,&patches};
    const auto* ridge=cachedRegion(seed,key,generation);
    roads(p,ridge);
    if(ridge&&ridgeParcels(key,*ridge))ridgeSettlements(p,*ridge);
    else populate(p,classify(seed,key));
    if(ridge)ridgeRoads(p,*ridge);
    return patches;
}

DistrictCell districtAt(std::uint32_t seed,ChunkKey key) { return classify(seed,key); }

struct World::Impl {
    std::uint32_t seed;
    WorldGeneration generation;
    std::optional<RidgeRegion> south,north;
    mutable std::mutex mutex;
    std::condition_variable wake;
    bool stop{};
    std::optional<ChunkKey> center, active;
    std::deque<ChunkKey> queue;
    std::map<ChunkKey, Chunk> ready;
    std::set<ChunkKey> resident,requested;
    GenerationStats stats;
    std::thread worker;

    explicit Impl(std::uint32_t value,WorldGeneration version) :
        seed(value),generation(version),south(version!=WorldGeneration::Legacy?std::optional<RidgeRegion>{std::in_place,value,0.f,regionalWorld(version),networkWorld(version)}:std::nullopt),
        north(regionalWorld(version)?std::optional<RidgeRegion>{std::in_place,value,upperRidgeOffset.z,true,networkWorld(version)}:std::nullopt),
        worker([this] { work(); }) {}
    ~Impl() {
        {
            std::lock_guard lock(mutex);
            stop = true;
        }
        wake.notify_one();
        worker.join();
    }

    void work() {
        for (;;) {
            ChunkKey key;
            {
                std::unique_lock lock(mutex);
                wake.wait(lock, [this] { return stop || !queue.empty(); });
                if (stop) return;
                key = queue.front();
                queue.pop_front();
                active = key;
            }
            const auto start=std::chrono::steady_clock::now();
            const auto* ridge=ridgeFor(key,south,north);
            auto chunk=networkWorld(generation)?generateNetwork(seed,key,ridge,generation):generate(seed,key,ridge);
            const auto elapsed=static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now()-start).count());
            {
                std::lock_guard lock(mutex);
                active.reset();
                ++stats.count;stats.totalUs+=elapsed;stats.maxUs=std::max(stats.maxUs,elapsed);
                if (!stop && requested.contains(key)) ready.emplace(key, std::move(chunk));
            }
        }
    }

    void moveInterest(ChunkKey focus, StreamChanges& changes) {
        center = focus;
        requested.clear();
        for(int z=-loadRadius;z<=loadRadius;++z)for(int x=-loadRadius;x<=loadRadius;++x)
            requested.insert({focus.x+x,focus.z+z});
        if(networkWorld(generation)){
            const auto activeWindow=requested;
            for(auto key:activeWindow){
                const auto [rx,rz]=net::regionOfChunk(key);
                const auto region=net::getRegion(seed,rx,rz);
                for(unsigned index:region->lotBuckets[net::bucketIndex(rx,rz,key)]){
                    const auto& lot=region->lots[index];
                    if(requested.contains(lot.ownerChunk))continue;
                    const auto [lo,hi]=net::buildingCoverage(lot);
                    if(key.x>=lo.x&&key.x<=hi.x&&key.z>=lo.z&&key.z<=hi.z)requested.insert(lot.ownerChunk);
                }
            }
        }
        std::erase_if(ready,[&](const auto& item){return !requested.contains(item.first);});
        std::erase_if(resident, [&](ChunkKey key) {
            if (distance(key, focus) <= unloadRadius || requested.contains(key)) return false;
            changes.removed.push_back(key);
            return true;
        });
        // E08's deduplicated request/active/ready pipeline, reprioritized
        // against the current interest window. Stale queued jobs are discarded.
        queue.clear();
        for(auto key:requested)
            if(key!=active&&!ready.contains(key)&&!resident.contains(key))queue.push_back(key);
        std::sort(queue.begin(), queue.end(), [focus](ChunkKey a, ChunkKey b) {
            const auto score = [focus](ChunkKey k) {
                const int dx = k.x - focus.x, dz = k.z - focus.z;
                return dx * dx + dz * dz;
            };
            const auto left = score(a), right = score(b);
            return left == right ? a < b : left < right;
        });
        wake.notify_one();
    }
};

World::World(std::uint32_t seed,WorldGeneration generation) : impl(std::make_unique<Impl>(seed,generation)) {}
World::~World() = default;
Vec3 World::spawn() const { return spawnFeet; }
WorldGeneration World::generation() const{return impl->generation;}
void World::setGeneration(WorldGeneration generation){
    if(generation!=impl->generation)impl=std::make_unique<Impl>(impl->seed,generation);
}

float World::height(float x, float z) const {
    constexpr float limit = static_cast<float>(coordinateBias - 8) * chunkSize;
    if (!(std::abs(x) < limit && std::abs(z) < limit)) return 0.f;
    if(networkWorld(impl->generation))return net::groundHeight(impl->seed,x,z);
    return groundHeight(impl->seed,x,z,ridgeFor(chunkAt({x,0,z}),impl->south,impl->north));
}

Material World::surfaceMaterial(float x, float z) const {
    constexpr float limit = static_cast<float>(coordinateBias - 8) * chunkSize;
    if (!(std::abs(x) < limit && std::abs(z) < limit)) return Material::Grass;
    const ChunkKey key = chunkAt({x, 0, z});
    const bool network=networkWorld(impl->generation);
    if(network){
        const auto surface=net::surfaceMaterial(impl->seed,x,z);
        if(surface!=Material::Grass||(key!=ChunkKey{}&&key!=regionalPoiChunk))return surface;
    }
    const float ox = static_cast<float>(key.x) * chunkSize;
    const float oz = static_cast<float>(key.z) * chunkSize;
    const float lx = x - ox, lz = z - oz;
    const auto inRect = [](float px, float pz, float x0, float x1, float z0, float z1) {
        return px >= x0 && px <= x1 && pz >= z0 && pz <= z1;
    };
    const auto* ridge = ridgeFor(key, impl->south, impl->north);
    if (ridge) {
        if (ridge->network) {
            for (const auto& edge : ridge->plan.edges) {
                const auto a = ridge->plan.nodes[edge.from];
                const auto b = ridge->plan.nodes[edge.to];
                if (project({x, 0, z}, a, b).distance <= edge.width * edge.width) return Material::Asphalt;
            }
        } else {
            if (projectRoad(*ridge, {x, 0, z}).distance <= ridge->halfWidth) return Material::Asphalt;
            for (const auto& lot : ridge->lots) {
                const float driveWidth = lot.workshop ? 2.2f : 1.15f;
                if (project({x, 0, z}, lot.access, frontOf(lot)).distance <= driveWidth * driveWidth)
                    return Material::Asphalt;
            }
        }
    }
    if (!network&&(!ridge || !ridge->network)) {
        if ((key.x % 3 == 0 && std::abs(lx - roadCenter) <= roadHalfWidth) ||
            (key.z % 3 == 0 && std::abs(lz - roadCenter) <= roadHalfWidth))
            return Material::Asphalt;
    }
    if (key == ChunkKey{}) {
        if (inRect(lx, lz, 10.36f, 11.64f, 2.25f, 13.37f) ||
            inRect(lx, lz, 18.85f, 20.35f, 11.85f, 15.05f) ||
            inRect(lx, lz, 11.66f, 22.35f, 2.0f, 2.76f) ||
            inRect(lx, lz, 7.92f, 10.28f, 2.82f, 4.85f))
            return Material::Stone;
        if (inRect(lx, lz, 12.45f, 21.35f, 3.9f, 11.85f) ||
            inRect(lx, lz, 3.1f, 8.5f, 5.2f, 12.9f))
            return Material::Earth;
        return Material::Grass;
    }
    if (key == regionalPoiChunk) {
        if (inRect(lx, lz, 15.6f, roadCenter - roadHalfWidth, 13.45f, 18.55f)) return Material::Asphalt;
        if (inRect(lx, lz, 5.5f, 15.6f, 9.8f, 22.4f)) return Material::Stone;
        if (inRect(lx, lz, 5.2f, 15.8f, 22.4f, 24.0f)) return Material::Earth;
    }
    if (!network&&(!ridge || !ridgeParcels(key, *ridge))) {
        const auto cell = classify(impl->seed, key);
        if (cell.kind >= District::Hamlet) {
            const float pathEnd = cell.northRoad ? roadCenter - roadHalfWidth : chunkSize;
            const float northEnd = cell.eastRoad ? roadCenter - roadHalfWidth : chunkSize;
            if (inRect(lx, lz, 2.48f, pathEnd, 1.35f, 2.25f) ||
                inRect(lx, lz, 2.48f, pathEnd, 12.05f, 12.95f))
                return Material::Stone;
            constexpr std::array<Vec3, 4> lots{{{7.25f, 0, 7.7f}, {16.35f, 0, 7.7f},
                                                {7.25f, 0, 18.4f}, {16.35f, 0, 18.4f}}};
            for (unsigned i = 0; i < lots.size(); ++i) {
                const Recipe recipe{hashAt(impl->seed, parcelStream ^ i, key.x, key.z)};
                if (cell.kind==District::Hamlet && i!=2) continue;
                if (cell.kind==District::Town && recipe.between(1, 0, 1) < .43f && i != 2) continue;
                const auto center = lots[i] + Vec3{recipe.between(2, -.82f, .80f), 0, recipe.between(3, -.45f, .62f)};
                const float depth = recipe.between(4, 2.64f, 3.19f);
                if (inRect(lx, lz, center.x - .65f, center.x + .65f, i < 2 ? 2.25f : 12.95f, center.z - depth - .35f))
                    return Material::Stone;
            }
            if (inRect(lx, lz, 1.52f, 2.48f, 0.f, northEnd))
                return Material::Earth;
        }
    }
    return Material::Grass;
}

std::vector<SettlementInfo> World::settlementsInBounds(Vec3 min, Vec3 max) const {
    if (!networkWorld(impl->generation)) return {};
    return net::settlementsInBounds(impl->seed, min, max);
}
std::vector<NetworkPoiInfo> World::networkPois(Vec3 focus) const {
    if (!networkWorld(impl->generation)) return {};
    return net::poisNear(impl->seed, focus);
}

unsigned World::pending() const {
    std::lock_guard lock(impl->mutex);
    return static_cast<unsigned>(impl->queue.size() + impl->ready.size() + impl->active.has_value());
}
GenerationStats World::generationStats() const {
    std::lock_guard lock(impl->mutex);
    return impl->stats;
}

StreamChanges World::update(Vec3 focus) {
    StreamChanges changes;
    constexpr float limit = static_cast<float>(coordinateBias - 8) * chunkSize;
    if (!(std::abs(focus.x) < limit && std::abs(focus.z) < limit)) return changes;
    const auto center = chunkAt(focus);
    std::lock_guard lock(impl->mutex);
    if (impl->center != center) impl->moveInterest(center, changes);
    while (!impl->ready.empty() && changes.added.size() < installLimit) {
        const auto nearest = std::min_element(impl->ready.begin(), impl->ready.end(), [center](const auto& a, const auto& b) {
            const auto distanceSquared = [center](ChunkKey key) {
                const int dx = key.x - center.x, dz = key.z - center.z;
                return dx * dx + dz * dz;
            };
            return distanceSquared(a.first) < distanceSquared(b.first);
        });
        impl->resident.insert(nearest->first);
        changes.added.push_back(std::move(nearest->second));
        impl->ready.erase(nearest);
    }
    return changes;
}

} // namespace cg
