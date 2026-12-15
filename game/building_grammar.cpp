#include "building_grammar.hpp"
#include "building_plan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace cg::net {
namespace {

constexpr float floorStep = 2.80f;
constexpr float floorBase = .08f;
constexpr float slab = .14f;
constexpr float wall = .16f;
constexpr float stairHalfRun = 2.45f;
constexpr float stairWidth = 1.30f;
constexpr float doorOpening = 1.62f;
constexpr float doorHead = 2.38f;
constexpr float apronFront = 1.45f;
constexpr float terraceDepth = .68f;
constexpr float retClearance = 1.00f; // 0.95..1.15 m dry perimeter trench
constexpr float retThick = .28f;
constexpr float retCopingOverhang = .04f;
constexpr float retThreshold = .30f;
constexpr float retTopMargin = .22f;
constexpr unsigned addedFurnitureSlots = 32;
static_assert(stockedCabinetStockOffset + 1 < legacyCabinetDoorOffset - 7);
static_assert(legacyCabinetDoorOffset + 1 == buildingSlotsPerLot - addedFurnitureSlots);

enum class Roof { ShedAcross, GableAcross, GableAlong, Parapet, Monitor, ShedAlong, Sawtooth };

struct Plan {
    float width, back, apronWidth;
    Roof roof;
    float rise;
    Vec3 wallTint, roofTint;
};

constexpr Plan plans[] = {
    {.95f, .98f, 1.65f, Roof::ShedAcross, 1.00f, {.72f,.85f,.73f}, {.78f,.90f,.75f}}, // Hillside
    {.88f, .87f, 1.42f, Roof::GableAcross, 1.34f, {1.06f,.92f,.72f}, {1.18f,.82f,.68f}},
    {.88f, .99f, 1.16f, Roof::GableAlong, 1.42f, {.79f,.95f,1.12f}, {.73f,.83f,1.03f}},
    {.98f, .91f, 2.25f, Roof::Parapet, .43f, {1.12f,.85f,.73f}, {.76f,.83f,.86f}}, // Cafe
    {.99f, .99f, 1.80f, Roof::Monitor, .66f, {.88f,.93f,.99f}, {.70f,.77f,.84f}},
    {.96f, .84f, 2.00f, Roof::ShedAlong, .88f, {.82f,.91f,.96f}, {.77f,.98f,1.05f}},
    {.99f, .95f, 2.62f, Roof::Sawtooth, 1.05f, {.97f,.80f,.69f}, {.96f,.79f,.69f}},
    {.87f, .96f, 1.56f, Roof::GableAcross, 1.76f, {1.13f,.81f,.69f}, {.96f,.68f,.62f}}
};

struct Rect { float x0, x1, z0, z1; };

Rect walls(const NetworkLot& lot, const Plan& plan) {
    const float w = lot.half.x * plan.width - wall;
    return {-w, w, -lot.half.z + wall, lot.half.z * plan.back - wall};
}

Rect apron(const NetworkLot& lot, const Plan& plan) {
    return {-plan.apronWidth, plan.apronWidth, -lot.half.z - apronFront, -lot.half.z + wall};
}

bool hasPopulatedSideGround(const NetworkLot& lot) {
    return lot.maxCornerY != 0.f ||
           lot.sideGroundY[0] != 0.f || lot.sideGroundY[1] != 0.f ||
           lot.sideGroundY[2] != 0.f || lot.sideGroundY[3] != 0.f;
}

float sideGroundElevation(const NetworkLot& lot, unsigned side) {
    return hasPopulatedSideGround(lot) ? lot.sideGroundY[side] : lot.center.y;
}

bool hasRetainingWall(const NetworkLot& lot, unsigned side) {
    return side < 3 && sideGroundElevation(lot, side) > lot.center.y + retThreshold;
}

bool hasWoodGroundFloor(BuildingArchetype arch) {
    return arch != BuildingArchetype::WorkshopGarage && arch != BuildingArchetype::WarehouseDepot;
}

Quat compose(Quat a, Quat b) {
    const Vec3 v{a.x,a.y,a.z}, u{b.x,b.y,b.z};
    const Vec3 p = u*a.w + v*b.w + cross(v,u);
    return {p.x,p.y,p.z,a.w*b.w-dot(v,u)};
}

struct FurnitureCandidate {
    Entity prop;
    std::optional<size_t> seat;
};

struct Bounds { Vec3 center, half; };

bool overlaps(Bounds a, Bounds b) {
    const Vec3 d = a.center - b.center, h = a.half + b.half;
    return std::abs(d.x) < h.x - .002f && std::abs(d.y) < h.y - .002f &&
           std::abs(d.z) < h.z - .002f;
}

Bounds orientedBounds(Vec3 center, Vec3 half, Quat rotation) {
    const Vec3 x = rotate(rotation, {half.x, 0, 0});
    const Vec3 y = rotate(rotation, {0, half.y, 0});
    const Vec3 z = rotate(rotation, {0, 0, half.z});
    return {center, {std::abs(x.x) + std::abs(y.x) + std::abs(z.x),
                     std::abs(x.y) + std::abs(y.y) + std::abs(z.y),
                     std::abs(x.z) + std::abs(y.z) + std::abs(z.z)}};
}

struct Builder {
    Chunk& chunk;
    const NetworkLot& lot;
    const Plan& plan;
    Rect room;
    Quat yaw;
    unsigned floors;
    unsigned slot;
    bool lod;
    std::vector<FurnitureCandidate> movable;
    unsigned furnitureSlot{};
    std::optional<size_t> cabinet;
    const detail::BuildingPlan* housePlan{};
    static Rect asRect(detail::PlanRect r){return {r.x0,r.x1,r.z0,r.z1};}

    unsigned seedPick(unsigned shift, unsigned mod) const {
        return static_cast<unsigned>((lot.seed >> shift) % mod);
    }

    Vec3 wallPalette() const {
        const unsigned p = seedPick(2, 4);
        switch (lot.archetype) {
        case BuildingArchetype::HillsideDwelling:
        case BuildingArchetype::DetachedHouse:
        case BuildingArchetype::TwoStoryHouse:
        case BuildingArchetype::FarmRoadside: {
            static constexpr std::array<Vec3, 4> homeTints{{
                {1.05f, .96f, .80f}, // warm cream stucco
                {.76f, .89f, .78f},  // sage plaster
                {1.08f, .74f, .60f}, // warm terracotta brick
                {.78f, .91f, 1.07f}  // coastal slate blue
            }};
            if (p == 0) return plan.wallTint;
            return homeTints[(p + static_cast<unsigned>(lot.archetype)) % 4];
        }
        case BuildingArchetype::ShopCafe: {
            static constexpr std::array<Vec3, 4> cafeTints{{
                {1.12f, .85f, .73f}, {1.08f, .96f, .78f}, {.78f, .94f, .86f}, {1.06f, .72f, .62f}
            }};
            return cafeTints[p];
        }
        case BuildingArchetype::ApartmentOffice: {
            static constexpr std::array<Vec3, 4> officeTints{{
                {.88f, .93f, .99f}, {.98f, .93f, .84f}, {.82f, .86f, .90f}, {1.00f, .79f, .70f}
            }};
            return officeTints[p];
        }
        case BuildingArchetype::WorkshopGarage:
        case BuildingArchetype::WarehouseDepot: {
            static constexpr std::array<Vec3, 4> indTints{{
                {.84f, .90f, .95f}, {.97f, .80f, .69f}, {.88f, .86f, .76f}, {.76f, .80f, .74f}
            }};
            return indTints[p];
        }
        }
        return plan.wallTint;
    }

    Vec3 roofPalette() const {
        const unsigned p = seedPick(32, 4);
        static constexpr std::array<Vec3, 4> roofs{{
            {1.00f, 1.00f, 1.00f}, {.88f, .78f, .70f}, {.72f, .78f, .86f}, {.80f, .86f, .75f}
        }};
        const Vec3 m = roofs[p];
        return {plan.roofTint.x * m.x, plan.roofTint.y * m.y, plan.roofTint.z * m.z};
    }

    Roof effectiveRoof() const {
        const unsigned r = seedPick(6, 3);
        switch (lot.archetype) {
        case BuildingArchetype::HillsideDwelling:
            return r == 0 ? Roof::ShedAcross : (r == 1 ? Roof::ShedAlong : Roof::GableAcross);
        case BuildingArchetype::DetachedHouse:
            return (r & 1) ? Roof::GableAlong : Roof::GableAcross;
        case BuildingArchetype::TwoStoryHouse:
            return (r & 1) ? Roof::GableAcross : Roof::GableAlong;
        case BuildingArchetype::ShopCafe:
            return r == 0 ? Roof::Parapet : (r == 1 ? Roof::ShedAlong : Roof::Parapet);
        case BuildingArchetype::ApartmentOffice:
            return (r & 1) ? Roof::Parapet : Roof::Monitor;
        case BuildingArchetype::WorkshopGarage:
            return (r & 1) ? Roof::GableAcross : Roof::ShedAlong;
        case BuildingArchetype::WarehouseDepot:
            return (r & 1) ? Roof::Monitor : Roof::Sawtooth;
        case BuildingArchetype::FarmRoadside:
            return (r & 1) ? Roof::GableAlong : Roof::GableAcross;
        }
        return plan.roof;
    }

    Vec3 doorTint() const {
        if (lot.archetype == BuildingArchetype::FarmRoadside) return {.86f, .34f, .28f};
        static constexpr std::array<Vec3, 4> palette{{
            {1.02f, .83f, .65f}, {.78f, .62f, .48f}, {.62f, .76f, .84f}, {.82f, .84f, .72f}
        }};
        return palette[seedPick(28, 4)];
    }

    Vec3 trimTint() const {
        static constexpr std::array<Vec3, 4> palette{{
            {.86f, .85f, .81f}, {.76f, .77f, .74f}, {.90f, .86f, .78f}, {.74f, .78f, .80f}
        }};
        return palette[seedPick(20, 4)];
    }

    Vec3 shutterTint() const {
        static constexpr std::array<Vec3, 4> palette{{
            {.38f, .52f, .62f}, {.42f, .56f, .44f}, {.66f, .38f, .32f}, {.44f, .44f, .46f}
        }};
        return palette[seedPick(24, 4)];
    }

    Vec3 awningTint() const {
        static constexpr std::array<Vec3, 4> palette{{
            {.84f, .28f, .26f}, {.26f, .56f, .38f}, {.28f, .44f, .68f}, {.86f, .64f, .26f}
        }};
        return palette[seedPick(26, 4)];
    }

    Vec3 accentClothTint() const {
        static constexpr std::array<Vec3, 4> palette{{
            {.67f, .86f, 1.07f}, {.98f, .68f, .58f}, {.66f, .88f, .73f}, {.92f, .84f, .62f}
        }};
        return palette[seedPick(16, 4)];
    }

    void box(Material mat, Vec3 p, Vec3 half, Vec3 tint = {1,1,1},
             Role role = Role::Static, Quat tilt = {}, float mass = 0, bool exterior = false) {
        // lot.seed is the immutable per-lot recipe seed. The owner and reserved
        // slot encode identity independently of the ID's seed prefix.
        const Id id = makeId(static_cast<std::uint32_t>(lot.seed), lot.ownerChunk, slot++);
        if (lod && !exterior) return;
        if (lod) role = Role::Decor;
        if (exterior && (mat == Material::Plaster || mat == Material::Roof)) {
            const float shade = .91f + .18f * static_cast<float>(lot.seed >> 56) / 255.f;
            const Vec3 subtle{
                1.f + (static_cast<float>(seedPick(40, 5)) - 2.f) * .025f,
                1.f + (static_cast<float>(seedPick(44, 5)) - 2.f) * .020f,
                1.f + (static_cast<float>(seedPick(48, 5)) - 2.f) * .025f
            };
            tint = {tint.x * shade * subtle.x, tint.y * shade * subtle.y, tint.z * shade * subtle.z};
        }
        chunk.entities.push_back({id,role,Shape::Box,mat,{lot.center+rotate(yaw,p),compose(yaw,tilt)},half,tint,mass});
    }

    void block(Rect r, float low, float high, Material mat, Vec3 tint = {1,1,1},
               bool exterior = false, Role role = Role::Static) {
        box(mat,{(r.x0+r.x1)*.5f,(low+high)*.5f,(r.z0+r.z1)*.5f},
            {(r.x1-r.x0)*.5f,(high-low)*.5f,(r.z1-r.z0)*.5f},tint,role,{},0,exterior);
    }

    void looseFurniture(Material mat, Vec3 p, Vec3 half, Vec3 tint, float mass, Shape shape=Shape::Box) {
        if (lod) return;
        const unsigned next = furnitureSlot++;
        if (next >= addedFurnitureSlots) return;
        const unsigned furnitureIdSlot = buildingSlotBegin(lot.localSlotIdx + 1) - addedFurnitureSlots + next;
        const Id id = makeId(static_cast<std::uint32_t>(lot.seed), lot.ownerChunk, furnitureIdSlot);
        movable.push_back({{id, Role::Prop, shape, mat, {lot.center + rotate(yaw, p), yaw}, half, tint, mass}, {}});
    }

    void finishLegacyCabinet(){
        if(!cabinet)return;
        unsigned partSlot=buildingSlotBegin(lot.localSlotIdx)+legacyCabinetDoorOffset-7;
        if(slot>partSlot)return;
        const Entity casework=chunk.entities[*cabinet];
        const auto h=casework.half;
        const auto center=rotate(yawRotation(-lot.yaw),casework.pose.p-lot.center);
        if(chunkAt(casework.pose.p)!=lot.ownerChunk||h.x<.43f||h.z<.18f)return;

        constexpr float wallHalf=.035f;
        const auto part=[&](Vec3 offset,Vec3 half){
            auto entity=casework;
            entity.pose.p=casework.pose.p+rotate(yaw,offset);
            entity.half=half;
            return entity;
        };
        const auto emit=[&](Entity entity){
            entity.id=makeId(static_cast<std::uint32_t>(lot.seed),lot.ownerChunk,partSlot++);
            chunk.entities.push_back(entity);
        };
        chunk.entities[*cabinet]=part({0,-h.y+wallHalf,0},{h.x,wallHalf,h.z});
        emit(part({0,h.y-wallHalf,0},{h.x,wallHalf,h.z}));
        for(float sign:{-1.f,1.f})
            emit(part({sign*(h.x-wallHalf),0,0},{wallHalf,h.y-2*wallHalf,h.z}));
        emit(part({0,0,h.z-wallHalf},{h.x-2*wallHalf,h.y-2*wallHalf,wallHalf}));
        const float sill=h.y*.42f;
        emit(part({0,sill-wallHalf,0},{h.x-2*wallHalf,wallHalf,h.z-2*wallHalf}));
        const float bay=(h.x-.105f)*.5f;
        const float frontZ=-h.z+.028f;
        const float lowerHalf=(sill+h.y-.082f)*.5f;
        emit(part({0,sill-lowerHalf,frontZ},{h.x-.105f,lowerHalf,.024f}));
        const float upperHalf=(h.y-.082f-sill-.018f)*.5f;
        const float upperY=h.y-.082f-upperHalf;
        const Vec3 faceHalf{bay-.012f,upperHalf,.024f};
        emit(part({-bay,upperY,frontZ},faceHalf));
        auto front=part({bay,upperY,frontZ},faceHalf);
        front.role=Role::CabinetDoor;
        front.mass=5.f;
        front.tint=casework.tint*1.12f;
        emit(front);
        const bool round=seedPick(38,2)==1;
        const Vec3 stockHalf=round?Vec3{.085f,.14f,.085f}:Vec3{.105f,.08f,.075f};
        looseFurniture(round?Material::Metal:Material::Wood,center+Vec3{bay,sill+stockHalf.y+.011f,0},stockHalf,
                       round?Vec3{.77f,.88f,.92f}:Vec3{.89f,.70f,.48f},1.f,round?Shape::Cylinder:Shape::Box);
    }

    Bounds localBounds(const Entity& e) const {
        const Quat inverse = yawRotation(-lot.yaw);
        return orientedBounds(rotate(inverse, e.pose.p - lot.center), e.half, compose(inverse, e.pose.q));
    }

    void finishFurniture(size_t first) {
        if (movable.empty()) return;
        std::vector<Bounds> occupied;
        occupied.reserve(chunk.entities.size() - first + movable.size());
        for (size_t i = first; i < chunk.entities.size(); ++i) occupied.push_back(localBounds(chunk.entities[i]));

        for (const auto& candidate : movable) {
            const Entity& prop = candidate.prop;
            // The session mounts generated props with the lot and unloads them by physical chunk.
            // An unmodified prop must start in the owner even when the room spans a seam.
            if (chunkAt(prop.pose.p) != lot.ownerChunk) continue;
            // Keep the original recipe slots available if a building uses more of its range.
            if (!candidate.seat && (prop.id & 4095) < slot) continue;
            const Bounds b = localBounds(prop);
            bool blocked = false, supported = false;
            for (size_t j = 0; j < occupied.size(); ++j) {
                const size_t i = first + j;
                const Entity& other = chunk.entities[i];
                if (!other.id || other.role == Role::Decor ||
                    (candidate.seat && (i == *candidate.seat || i == *candidate.seat + 1))) continue;
                const Vec3 d = b.center - occupied[j].center;
                const Vec3 h = b.half + occupied[j].half;
                const Vec3 margin = occupied[j].half - b.half;
                if (other.role == Role::Static && rotate(other.pose.q, {0, 1, 0}).y > .999f &&
                    std::abs(d.y - h.y) < .025f && std::abs(d.x) <= margin.x && std::abs(d.z) <= margin.z) {
                    supported = true;
                }
                if (overlaps(b, occupied[j])) {
                    blocked = true;
                    break;
                }
            }
            if (blocked || !supported) continue;
            if (candidate.seat) {
                const size_t seat = *candidate.seat;
                chunk.entities[seat] = prop;
                chunk.entities[seat + 1].id = 0;
            } else {
                chunk.entities.push_back(prop);
                occupied.push_back(b);
            }
        }
        auto begin = chunk.entities.begin() + first;
        chunk.entities.erase(std::remove_if(begin, chunk.entities.end(), [](const Entity& e) { return !e.id; }),
                             chunk.entities.end());
    }

    void addStockedCabinet(size_t first) {
        const unsigned begin = buildingSlotBegin(lot.localSlotIdx);
        if (lod || slot > begin + stockedCabinetOffset ||
            lot.archetype == BuildingArchetype::WarehouseDepot) return;

        std::vector<Bounds> obstacles;
        for (size_t i = first; i < chunk.entities.size(); ++i) {
            const Entity& e = chunk.entities[i];
            if (e.role != Role::Decor || e.material == Material::Foliage) obstacles.push_back(localBounds(e));
        }
        const auto clear = [&](Bounds test) {
            return std::none_of(obstacles.begin(), obstacles.end(), [&](Bounds b) { return overlaps(test, b); });
        };
        const auto walkClear = [&](Vec3 start, Vec3 end) {
            const Vec3 delta = end - start;
            const Vec3 p = (start + end) * .5f;
            return clear({{p.x, floorBase + .90f, p.z},
                          {.39f + std::abs(delta.x) * .5f, .86f, .39f + std::abs(delta.z) * .5f}});
        };
        const auto access = [&](Vec3 stance) {
            const Vec3 entry{0, 0, room.z0 + .95f};
            // Pass the full reach of the open entry leaf before stepping across the hall.
            const float turnZ = std::max(stance.z, room.z0 + 1.95f);
            return walkClear(entry, {0, 0, turnZ}) && walkClear({0, 0, turnZ}, {stance.x, 0, turnZ}) &&
                   walkClear({stance.x, 0, turnZ}, stance);
        };
        constexpr float halfWidth = .36f, halfDepth = .27f, top = 1.64f;
        constexpr float shelf = 1.06f, thickness = .032f;
        constexpr float leafHalf = halfWidth - 2.f * thickness;
        const bool workshop = lot.archetype == BuildingArchetype::WorkshopGarage;
        const bool office = lot.archetype == BuildingArchetype::ApartmentOffice;
        const Material material = workshop || office ? Material::Metal : Material::Wood;
        const Vec3 tint = workshop ? Vec3{.58f,.79f,.83f} :
                          office ? Vec3{.69f,.74f,.65f} : Vec3{.98f,.76f,.52f};
        const bool round = seedPick(38, 2) != 0;
        const Vec3 stockHalf = round ? Vec3{.082f,.13f,.082f} : Vec3{.12f,.075f,.087f};
        const Rect stairs = stairwell(0);
        const float stairX = (stairs.x0 + stairs.x1) * .5f;
        const float landingZ = stairs.z0 - .52f;
        const float entryZ = room.z0 + .87f;
        const Bounds stairAccess{{stairX * .5f, floorBase + .90f, (landingZ + entryZ) * .5f},
                                 {std::abs(stairX) * .5f + .39f, .86f, std::abs(landingZ - entryZ) * .5f + .40f}};

        // Try wall bays at ground level. The whole service area stays indoors, away from
        // the lot edge and the outdoor foliage. Finish after loose furniture placement.
        for (unsigned side : {1u, 0u, 2u, 3u}) {
            constexpr float quarterTurn = 1.570796327f;
            const Quat facing = yawRotation(side == 0 ? -quarterTurn : side == 1 ? quarterTurn :
                                            side == 2 ? 0.f : 2.f * quarterTurn);
            for (float along : {0.f, -1.2f, 1.2f, -2.2f, 2.2f, -3.2f, 3.2f}) {
                constexpr float inset = .14f;
                const Vec3 base = side == 0 ? Vec3{room.x0 + halfDepth + inset, floorBase, along} :
                                  side == 1 ? Vec3{room.x1 - halfDepth - inset, floorBase, along} :
                                  side == 2 ? Vec3{along, floorBase, room.z1 - halfDepth - inset} :
                                              Vec3{along, floorBase, room.z0 + halfDepth + inset};
                const auto at = [&](Vec3 offset) { return base + rotate(facing, offset); };
                const auto area = [&](Vec3 offset, Vec3 half) { return orientedBounds(at(offset), half, facing); };
                // Cover the furthest outward excursion of the leaf and its pull.
                const Bounds service = area({0, top * .5f, -.31f}, {halfWidth + .045f, top * .5f, .59f});
                const Bounds entrance{{0, floorBase + 1.1f, room.z0 + .67f}, {.94f, 1.1f, .83f}};
                if(housePlan&&housePlan->living){
                    const Vec3 low=service.center-service.half,high=service.center+service.half;
                    if(housePlan->reserved(0,{low.x,high.x,low.z,high.z}))continue;
                    if(std::ranges::any_of(chunk.taps,[&](const Tap& tap){
                        const auto local=rotate(yawRotation(-lot.yaw),tap.stance-lot.center);
                        constexpr float r=playerRadius+.10f;
                        return overlaps(service,{local+Vec3{0,.86f,0},{r,.86f,r}});
                    }))continue;
                }
                if (overlaps(service, entrance) || (floors > 1 && overlaps(service, stairAccess)) || !clear(service) ||
                    !clear(area({0, 1.40f, -.95f}, {.22f, .28f, .61f}))) continue;
                const Vec3 stock = at({.07f, shelf + stockHalf.y + .011f, 0});
                const Vec3 stance = at({.07f, 0, -1.55f});
                if (chunkAt(lot.center + rotate(yaw, stock)) != lot.ownerChunk || !access(stance)) continue;

                const auto emit = [&](unsigned offset, Vec3 p, Vec3 half, Material mat, Vec3 color,
                                      Role role = Role::Static, float mass = 0.f, Shape shape = Shape::Box) {
                    const Id id = makeId(static_cast<std::uint32_t>(lot.seed), lot.ownerChunk, begin + offset);
                    chunk.entities.push_back({id, role, shape, mat,
                        {lot.center + rotate(yaw, p), compose(yaw, facing)}, half, color, mass});
                };
                const auto part = [&](unsigned offset, Vec3 p, Vec3 half) {
                    emit(stockedCabinetOffset + offset, at(p), half, material, tint);
                };
                // The lower carcass, sides, back, shelf and top share one reserved slot block.
                part(0, {0, (shelf - 2 * thickness) * .5f, 0},
                     {halfWidth, (shelf - 2 * thickness) * .5f, halfDepth});
                part(1, {-halfWidth + thickness, (top + shelf) * .5f, 0},
                     {thickness, (top - shelf) * .5f, halfDepth});
                part(2, {halfWidth - thickness, (top + shelf) * .5f, 0},
                     {thickness, (top - shelf) * .5f, halfDepth});
                part(3, {0, (top + shelf) * .5f, halfDepth - thickness},
                     {leafHalf, (top - shelf) * .5f, thickness});
                part(4, {0, shelf - thickness, 0}, {halfWidth, thickness, halfDepth});
                part(5, {0, top - thickness, 0}, {halfWidth, thickness, halfDepth});
                const float leafTop = top - 2.f * thickness - .015f;
                const float leafBottom = shelf + .015f;
                emit(stockedCabinetDoorOffset, at({0, (leafTop + leafBottom) * .5f, -halfDepth + .024f}),
                     {leafHalf - .032f, (leafTop - leafBottom) * .5f, .024f}, material, tint * 1.15f,
                     Role::CabinetDoor, 5.f);
                emit(stockedCabinetStockOffset, stock, stockHalf, round ? Material::Metal : Material::Wood,
                     round ? Vec3{.75f,.88f,.95f} : Vec3{.92f,.71f,.48f},
                     Role::Prop, 1.f, round ? Shape::Cylinder : Shape::Box);
                return;
            }
        }
    }

    void facade(float x0, float x1, float low, float high, Material mat, Vec3 tint) {
        block({x0,x1,room.z0-wall,room.z0},low,high,mat,tint,true);
    }

    void windowBay(float x0, float x1, float y, float top, float wallBottom, bool groundCafe, Vec3 wTint) {
        const float mid = (x0+x1)*.5f;
        const float half = (x1-x0)*(lot.archetype == BuildingArchetype::ShopCafe ? .39f : .25f);
        const float sill = y+(lot.archetype == BuildingArchetype::ShopCafe ? .65f : 1.02f);
        facade(x0,mid-half,wallBottom,top,Material::Plaster,wTint);
        facade(mid+half,x1,wallBottom,top,Material::Plaster,wTint);
        facade(mid-half,mid+half,wallBottom,sill,Material::Plaster,wTint);
        facade(mid-half,mid+half,y+2.12f,top,Material::Plaster,wTint);
        box(Material::Glass,{mid,(sill+y+2.12f)*.5f,room.z0-wall*.5f},
            {half,(y+2.12f-sill)*.5f,.036f},{.84f,.98f,1.07f},Role::Static,{},0,true);
        const Vec3 trim = trimTint();
        // Window sill and lintel trim (kept off LOD to preserve LOD discipline).
        block({mid-half-.07f, mid+half+.07f, room.z0-wall-.055f, room.z0-wall},
              sill-.055f, sill+.005f, Material::Stone, trim, false, Role::Decor);
        block({mid-half-.07f, mid+half+.07f, room.z0-wall-.045f, room.z0-wall},
              y+2.12f, y+2.21f, Material::Stone, trim, false, Role::Decor);
        if (groundCafe || seedPick(18, 2) == 1) {
            block({mid-.022f, mid+.022f, room.z0-wall-.025f, room.z0-wall},
                  sill, y+2.12f, Material::Metal, {.38f,.42f,.45f}, false, Role::Decor);
        }
        const bool residential =
            lot.archetype == BuildingArchetype::HillsideDwelling ||
            lot.archetype == BuildingArchetype::DetachedHouse ||
            lot.archetype == BuildingArchetype::TwoStoryHouse ||
            lot.archetype == BuildingArchetype::FarmRoadside;
        if (residential && seedPick(14, 2) == 1) {
            const Vec3 sh = shutterTint();
            block({mid-half-.24f, mid-half-.03f, room.z0-wall-.035f, room.z0-wall},
                  sill+.02f, y+2.10f, Material::Plaster, sh, false, Role::Decor);
            block({mid+half+.03f, mid+half+.24f, room.z0-wall-.035f, room.z0-wall},
                  sill+.02f, y+2.10f, Material::Plaster, sh, false, Role::Decor);
        }
    }

    void shell(unsigned floor) {
        const float y = floorBase+floor*floorStep, top = y+floorStep;
        const float wallBottom = (floor == 0 && hasWoodGroundFloor(lot.archetype)) ? (floorBase - .03f) : y;
        const Vec3 wTint = wallPalette();
        const Vec3 rTint = roofPalette();
        const Vec3 trim = trimTint();
        block({room.x0-wall,room.x0,room.z0-wall,room.z1+wall},wallBottom,top,Material::Plaster,wTint,true);
        block({room.x1,room.x1+wall,room.z0-wall,room.z1+wall},wallBottom,top,Material::Plaster,wTint,true);
        block({room.x0,room.x1,room.z1,room.z1+wall},wallBottom,top,Material::Plaster,wTint,true);
        if (floor == 0) {
            const bool groundCafe = lot.archetype == BuildingArchetype::ShopCafe;
            windowBay(room.x0,-doorOpening*.5f,y,top,wallBottom,groundCafe,wTint);
            windowBay(doorOpening*.5f,room.x1,y,top,wallBottom,groundCafe,wTint);
            facade(-doorOpening*.5f,doorOpening*.5f,y+doorHead,top,Material::Plaster,wTint);

            // Door casing strictly outside opening & above doorHead so swing is unobstructed.
            block({-doorOpening*.5f-.11f, -doorOpening*.5f, room.z0-wall-.045f, room.z0-wall},
                  floorBase, floorBase+doorHead+.11f, Material::Stone, trim, false, Role::Decor);
            block({doorOpening*.5f, doorOpening*.5f+.11f, room.z0-wall-.045f, room.z0-wall},
                  floorBase, floorBase+doorHead+.11f, Material::Stone, trim, false, Role::Decor);
            block({-doorOpening*.5f-.13f, doorOpening*.5f+.13f, room.z0-wall-.06f, room.z0-wall},
                  floorBase+doorHead, floorBase+doorHead+.13f, Material::Stone, trim, false, Role::Decor);

            const float zWall = room.z0 - wall;
            const bool residential =
                lot.archetype == BuildingArchetype::HillsideDwelling ||
                lot.archetype == BuildingArchetype::DetachedHouse ||
                lot.archetype == BuildingArchetype::TwoStoryHouse ||
                lot.archetype == BuildingArchetype::FarmRoadside;
            if (groundCafe) {
                const float canopyW = std::min(plan.apronWidth + .12f, 1.95f);
                const float zEdge = zWall - 1.12f;
                ramp(0.f, canopyW * 2.f, zEdge, floorBase + 2.46f, zWall, floorBase + 2.74f,
                     Material::Fabric, .08f, true, awningTint());
                // Signboard fascia above cafe awning.
                block({-canopyW + .12f, canopyW - .12f, zWall - .07f, zWall},
                      floorBase + 2.74f, floorBase + 2.94f, Material::Metal, {.24f,.27f,.30f}, false, Role::Decor);
            } else if (residential) {
                const float canopyW = std::min(plan.apronWidth, 1.30f);
                const float zEdge = zWall - .94f;
                ramp(0.f, canopyW * 2.f, zEdge, floorBase + 2.48f, zWall, floorBase + 2.72f,
                     Material::Roof, .075f, true, rTint);
                // Timber porch posts grounded cleanly at the terrace edge outside door swing.
                const float postX = std::min(plan.apronWidth - .08f, canopyW - .10f);
                const float postZ = -lot.half.z - .60f;
                for (float side : {-1.f, 1.f}) {
                    const float px = side * postX;
                    box(Material::Wood, {px, floorBase + 1.26f, postZ}, {.055f, 1.26f, .055f},
                        {.82f, .64f, .46f}, Role::Static, {}, 0, false);
                    if (seedPick(22, 2) == 1) {
                        block({px - .04f, px + .04f, postZ, zWall},
                              floorBase + .82f, floorBase + .90f, Material::Wood, {.82f,.64f,.46f});
                    }
                }
            } else {
                block({-1.22f, 1.22f, zWall - .82f, zWall},
                      floorBase + 2.54f, floorBase + 2.66f, Material::Roof, rTint, true);
            }

            // Seeded stone wainscoting / plinth band along side walls & front flanks.
            if (seedPick(36, 3) != 0 && lot.archetype != BuildingArchetype::WarehouseDepot &&
                lot.archetype != BuildingArchetype::WorkshopGarage) {
                const float wainTop = floorBase + .78f;
                block({room.x0-wall-.025f, room.x0-wall, room.z0-wall, room.z1+wall},
                      wallBottom, wainTop, Material::Stone, trim, false, Role::Decor);
                block({room.x1+wall, room.x1+wall+.025f, room.z0-wall, room.z1+wall},
                      wallBottom, wainTop, Material::Stone, trim, false, Role::Decor);
                block({room.x0-wall, room.x1+wall, room.z1+wall, room.z1+wall+.025f},
                      wallBottom, wainTop, Material::Stone, trim, false, Role::Decor);
            }

            // Industrial metal ribs & framed side bay trim for Workshop/Warehouse.
            if (lot.archetype == BuildingArchetype::WorkshopGarage ||
                lot.archetype == BuildingArchetype::WarehouseDepot) {
                const Vec3 bayColor{.42f, .46f, .50f};
                for (float sx : {room.x0 - wall - .03f, room.x1 + wall}) {
                    block({sx, sx + .03f, -1.55f, 1.55f}, floorBase, floorBase + 2.42f,
                          Material::Metal, bayColor, false, Role::Decor);
                    for (float ribZ : {-2.6f, 2.6f})
                        block({sx, sx + .03f, ribZ - .06f, ribZ + .06f}, floorBase, top,
                              Material::Metal, {.56f, .60f, .64f}, false, Role::Decor);
                }
            }
        } else {
            windowBay(room.x0,0,y,top,wallBottom,false,wTint);
            windowBay(0,room.x1,y,top,wallBottom,false,wTint);
            if (lot.archetype == BuildingArchetype::ApartmentOffice) {
                // String-course floor band & upper Juliet balcony accent.
                block({room.x0-wall-.04f, room.x1+wall+.04f, room.z0-wall-.04f, room.z0-wall},
                      y - .06f, y + .05f, Material::Stone, trim, false, Role::Decor);
                block({-.92f, .92f, room.z0-wall-.16f, room.z0-wall-.11f},
                      y + .84f, y + .92f, Material::Metal, {.34f,.38f,.42f}, false, Role::Decor);
                for (float bx : {-.88f, 0.f, .88f})
                    block({bx-.03f, bx+.03f, room.z0-wall-.16f, room.z0-wall-.11f},
                          y, y + .84f, Material::Metal, {.34f,.38f,.42f}, false, Role::Decor);
            }
        }
    }

    // Endpoints are on the upper face so the ramp meets adjacent surfaces flush.
    void ramp(float x, float width, float z0, float y0, float z1, float y1,
              Material mat, float thickness, bool exterior = false, Vec3 tint = {.87f,.80f,.69f}) {
        const float dz = z1-z0, dy = y1-y0;
        const float angle = std::atan2(-dy,dz);
        const Quat tilt{std::sin(angle*.5f),0,0,std::cos(angle*.5f)};
        const Vec3 normal = rotate(tilt,{0,1,0});
        box(mat,Vec3{x,(y0+y1)*.5f,(z0+z1)*.5f}-normal*(thickness*.5f),
            {width*.5f,thickness*.5f,std::hypot(dz,dy)*.5f},tint,Role::Static,tilt,0,exterior);
    }

    void foundation() {
        const float bottom = std::min(-.58f, lot.minCornerY - lot.center.y - .65f);
        const bool woodFloor = hasWoodGroundFloor(lot.archetype);
        const float stoneTop = woodFloor ? (floorBase - .03f) : floorBase;
        const float wx0 = room.x0 - wall, wx1 = room.x1 + wall;
        const float wz0 = room.z0 - wall, wz1 = room.z1 + wall;

        block({wx0, wx1, wz0, wz1}, bottom, stoneTop, Material::Stone, {.83f,.85f,.83f}, true);
        if (woodFloor) {
            // Stone threshold sill bridges exterior stone terrace to interior wood floor.
            block({-doorOpening*.5f, doorOpening*.5f, wz0, room.z0},
                  stoneTop, floorBase, Material::Stone, {.79f,.80f,.76f}, true);
            // Warm interior wood ground floor slab at floorBase.
            block(room, stoneTop, floorBase, Material::Wood, {1.02f,.86f,.68f}, false);
        }

        // Steep hillside corner piers and subtle plinth trim.
        if (lot.center.y - lot.minCornerY > .65f) {
            const Vec3 pierTint{.73f, .75f, .72f};
            block({wx0 - .06f, wx0 + .34f, wz0 - .06f, wz0 + .34f}, bottom, floorBase + .04f, Material::Stone, pierTint, true);
            block({wx1 - .34f, wx1 + .06f, wz0 - .06f, wz0 + .34f}, bottom, floorBase + .04f, Material::Stone, pierTint, true);
            block({wx0 - .06f, wx0 + .34f, wz1 - .34f, wz1 + .06f}, bottom, floorBase + .04f, Material::Stone, pierTint, true);
            block({wx1 - .34f, wx1 + .06f, wz1 - .34f, wz1 + .06f}, bottom, floorBase + .04f, Material::Stone, pierTint, true);
            block({wx0 - .04f, wx0, wz0 + .34f, wz1 - .34f}, floorBase - .16f, floorBase + .02f, Material::Stone, pierTint, false);
            block({wx1, wx1 + .04f, wz0 + .34f, wz1 - .34f}, floorBase - .16f, floorBase + .02f, Material::Stone, pierTint, false);
            block({wx0 + .34f, wx1 - .34f, wz1, wz1 + .04f}, floorBase - .16f, floorBase + .02f, Material::Stone, pierTint, false);
        }

        // Graded entrance: level stone terrace + walkable stone ramp (<= 25 deg) + cheek curbs.
        const Rect entry = apron(lot, plan);
        const float terraceZ0 = -lot.half.z - terraceDepth;
        const Vec3 apronTint{.79f, .80f, .76f};
        const Vec3 curbTint{.71f, .72f, .69f};
        // Level stone threshold terrace outside the doorway (5 cm below door leaf bottom).
        block({entry.x0, entry.x1, terraceZ0, entry.z1}, bottom, floorBase, Material::Stone, apronTint, true);
        // Sub-ramp grounded skirt + gentle walkable stone ramp meeting graded driveway at z0.
        block({entry.x0, entry.x1, entry.z0, terraceZ0}, bottom, -.02f, Material::Stone, apronTint, true);
        ramp(0.f, entry.x1 - entry.x0, entry.z0, .014f, terraceZ0, floorBase, Material::Stone, .16f, true, apronTint);

        const float curbW = .16f;
        const bool elevated = (lot.center.y - lot.minCornerY) > .45f;
        const float curbTop = floorBase + (elevated ? .16f : .07f);
        const float curbLow = elevated ? bottom : (floorBase - .04f);
        const float rampCurbLowY = elevated ? .11f : .06f;
        for (float cx : {entry.x0 + curbW * .5f, entry.x1 - curbW * .5f}) {
            block({cx - curbW * .5f, cx + curbW * .5f, terraceZ0, entry.z1},
                  curbLow, curbTop, Material::Stone, curbTint, true);
            ramp(cx, curbW, entry.z0, rampCurbLowY, terraceZ0, curbTop,
                 Material::Stone, elevated ? .18f : .10f, true, curbTint);
            if (elevated) {
                block({cx - curbW * .5f, cx + curbW * .5f, entry.z0, terraceZ0},
                      bottom, .03f, Material::Stone, curbTint, true);
            }
        }

        // Uphill retaining walls with dry perimeter trench (~1.00 m) and stone coping cap.
        const bool retLeft = hasRetainingWall(lot, 0);
        const bool retRight = hasRetainingWall(lot, 1);
        const bool retBack = hasRetainingWall(lot, 2);
        const float retBottom = std::min(bottom, -.45f);
        const auto emitRetaining = [&](Rect r, float topY, bool trimZ1, bool trimX) {
            block(r, retBottom, topY - .08f, Material::Stone, {.76f, .77f, .74f}, true);
            Rect cap{
                r.x0 - (trimX ? 0.f : retCopingOverhang),
                r.x1 + (trimX ? 0.f : retCopingOverhang),
                r.z0 - retCopingOverhang,
                r.z1 + (trimZ1 ? -retCopingOverhang : retCopingOverhang)
            };
            block(cap, topY - .08f, topY, Material::Stone, {.89f, .88f, .84f}, true);
        };
        if (retLeft) {
            const float topY = sideGroundElevation(lot, 0) - lot.center.y + retTopMargin;
            const float zEnd = retBack ? (wz1 + retClearance) : (wz1 + .30f);
            emitRetaining({wx0 - retClearance - retThick, wx0 - retClearance, wz0 - .20f, zEnd}, topY, retBack, false);
        }
        if (retRight) {
            const float topY = sideGroundElevation(lot, 1) - lot.center.y + retTopMargin;
            const float zEnd = retBack ? (wz1 + retClearance) : (wz1 + .30f);
            emitRetaining({wx1 + retClearance, wx1 + retClearance + retThick, wz0 - .20f, zEnd}, topY, retBack, false);
        }
        if (retBack) {
            const float topY = sideGroundElevation(lot, 2) - lot.center.y + retTopMargin;
            const float xStart = retLeft ? (wx0 - retClearance - retThick) : (wx0 - .30f);
            const float xEnd = retRight ? (wx1 + retClearance + retThick) : (wx1 + .30f);
            emitRetaining({xStart, xEnd, wz1 + retClearance, wz1 + retClearance + retThick}, topY, false, false);
        }
    }

    Rect stairwell(unsigned flight) const {
        if(housePlan)return asRect(housePlan->stairwell(flight));
        const float right = room.x1-.10f-(flight%2)*stairWidth;
        return {right-stairWidth,right,-stairHalfRun,stairHalfRun};
    }

    void upperSlab(unsigned floor) {
        const Rect hole = stairwell(floor-1);
        const float y = floorBase+floor*floorStep;
        const auto piece = [&](Rect r) { block(r,y-slab,y,Material::Wood); };
        piece({room.x0,hole.x0,room.z0,room.z1});
        piece({hole.x1,room.x1,room.z0,room.z1});
        piece({hole.x0,hole.x1,room.z0,hole.z0});
        piece({hole.x0,hole.x1,hole.z1,room.z1});

        // Guard the perimeter of the opening, leaving the high landing open.
        const float lowEnd = (floor%2 ? hole.z0 : hole.z1);
        for (float x : {hole.x0+.035f,hole.x1-.035f})
            block({x-.035f,x+.035f,hole.z0,hole.z1},y+.85f,y+.94f,Material::Metal);
        block({hole.x0,hole.x1,lowEnd-.035f,lowEnd+.035f},y+.85f,y+.94f,Material::Metal);
        for (float x : {hole.x0+.035f,hole.x1-.035f})
            for (float z : {hole.z0+.045f,(hole.z0+hole.z1)*.5f,hole.z1-.045f})
                box(Material::Metal,{x,y+.44f,z},{.035f,.44f,.035f});
    }

    void stairs(unsigned flight) {
        const Rect hole = stairwell(flight);
        const float y = floorBase+flight*floorStep;
        const float dir = flight%2 ? -1.f : 1.f;
        const float x = (hole.x0+hole.x1)*.5f;
        const float width=housePlan&&housePlan->living?hole.x1-hole.x0:stairWidth;
        ramp(x,width,hole.z0,y+(dir<0 ? floorStep : 0),
             hole.z1,y+(dir>0 ? floorStep : 0),Material::Wood,.12f);
        for (float rail : {hole.x0+.04f,hole.x1-.04f}) {
            ramp(rail,.075f,hole.z0,y+1.f+(dir<0 ? floorStep : 0),
                 hole.z1,y+1.f+(dir>0 ? floorStep : 0),Material::Metal,.075f);
            for (float t : {.045f,.33f,.67f,.955f})
                box(Material::Metal,{rail,y+t*floorStep+.47f,std::lerp(hole.z0,hole.z1,dir>0?t:1.f-t)},
                    {.0375f,.47f,.0375f});
        }
        for (int step = 0; step < 16; ++step) {
            const float t = (step+.5f)/16.f;
            box(Material::Wood,{x,y+floorStep*t+.01f,std::lerp(hole.z0,hole.z1,dir>0?t:1.f-t)},
                {width*.44f,.048f,.09f},{1.08f,.90f,.72f},Role::Decor);
        }
    }

    void roofPanel(bool across, float lo, float hi, float y0, float y1, Vec3 rTint) {
        const float pitch = std::atan2(y1-y0,hi-lo);
        const float s = std::sin(pitch*.5f), c = std::cos(pitch*.5f);
        const float run = std::hypot(hi-lo,y1-y0)*.5f;
        const float mid = (lo+hi)*.5f, y = (y0+y1)*.5f;
        const float z = (room.z0+room.z1)*.5f;
        const float d = (room.z1-room.z0)*.5f+.28f;
        const float w = (room.x1-room.x0)*.5f+.28f;
        box(Material::Roof,across ? Vec3{mid,y,z} : Vec3{(room.x0+room.x1)*.5f,y,mid},
            across ? Vec3{run,.075f,d} : Vec3{w,.075f,run},
            rTint,Role::Static,across ? Quat{0,0,s,c} : Quat{-s,0,0,c},0,true);
    }

    // Counter body is the interaction hull. Its top supports a recessed
    // basin and a tap whose outlet also locates the animated stream.
    void sink(unsigned floor,float x,float y,float z,float face,bool bath){
        if(lod)return;
        const unsigned offset=tapOffset+floor*2u+unsigned(bath);
        const Id id=makeId(static_cast<std::uint32_t>(lot.seed),lot.ownerChunk,
                           buildingSlotBegin(lot.localSlotIdx)+offset);
        if(std::ranges::any_of(chunk.taps,[&](const Tap& tap){return tap.id==id;}))return;
        auto& body=chunk.entities.back();
        body.id=id;
        const auto at=[&](float dx,float dy,float dz){return Vec3{x+dx,y+dy,z+face*dz};};
        const auto world=[&](Vec3 p){return lot.center+rotate(yaw,p);};
        chunk.taps.push_back({id,world(at(0,.272f,0)),world(at(0,-.86f,1.16f)),world(at(0,-.07f,.3f))});
        const Vec3 porcelain{1.20f,1.30f,1.33f},steel{1.18f,1.25f,1.31f};
        auto part=[&](Vec3 pos,Vec3 half,Vec3 tint,Material mat=Material::Metal){
            box(mat,pos,half,tint,Role::Decor);
        };
        part(at(0,.006f,0),{.241f,.006f,.165f},{.44f,.51f,.56f});
        part(at(0,.014f,0),{.037f,.003f,.037f},{.15f,.17f,.21f});
        for(float s:{-1.f,1.f}){
            part(at(.42f*s,.034f,0),{.18f,.034f,.33f},porcelain,Material::Plaster);
            part(at(0,.034f,.247f*s),{.24f,.034f,.083f},porcelain,Material::Plaster);
            part(at(.285f*s,-.43f,.322f),{.27f,.35f,.017f},housePlan->trimTint,Material::Wood);
            part(at(.09f*s,-.19f,.352f),{.024f,.054f,.016f},steel);
        }
        part(at(0,.189f,-.23f),{.024f,.121f,.024f},steel);
        part(at(0,.297f,-.107f),{.023f,.025f,.13f},steel);
        part(at(.055f,.225f,-.23f),{.055f,.012f,.019f},housePlan->shutterTint);
        if(bath){
            part(at(0,.6f,-.33f),{.35f,.39f,.023f},housePlan->trimTint,Material::Wood);
            part(at(0,.6f,-.30f),{.315f,.355f,.012f},{.65f,.90f,1.1f},Material::Glass);
        }
    }

    void plannedFloor(unsigned f) {
        const auto& bp=*housePlan;
        const float y=floorBase+f*floorStep,top=y+floorStep;
        // Build solids and openings from the same faces as the adjacency graph.
        for (const auto& w:bp.exteriorWalls(f)) {
            const float at=w.coord+w.outward*wall*.5f;
            auto span=[&](float lo,float hi,float bottom,float cap,Material m=Material::Plaster) {
                if(hi-lo<.001f)return;
                const float half=m==Material::Glass?.036f:wall*.5f;
                block(w.alongX?Rect{lo,hi,at-half,at+half}:Rect{at-half,at+half,lo,hi},
                      bottom,cap,m,m==Material::Glass?Vec3{.84f,.98f,1.07f}:bp.wallTint,true);
            };
            float start=w.s0-wall,end=w.s1+wall;
            if(!f&&w.isFrontEntranceWall){
                span(start,-doorOpening*.5f,y,top);
                span(-doorOpening*.5f,doorOpening*.5f,y+doorHead,top);
                start=doorOpening*.5f;
            }
            // A window must fit within a single room clear of return walls.
            float width=0,mid=0;
            for(const auto& r:bp.rooms)if(r.floor==f){
                const auto& q=r.rect;
                const float face=w.alongX?(w.outward>0?q.z1:q.z0):(w.outward>0?q.x1:q.x0);
                if(std::abs(face-w.coord)>.18f)continue;
                const float left=std::max(start,w.alongX?q.x0:q.z0);
                const float right=std::min(end,w.alongX?q.x1:q.z1);
                if(right-left>width){width=right-left;mid=(left+right)*.5f;}
            }
            if(width<1.55f){span(start,end,y,top);continue;}
            const float a=mid-std::min(.85f,width*.30f),b=mid+std::min(.85f,width*.30f);
            span(start,a,y,top);span(b,end,y,top);
            span(a,b,y,y+.99f);span(a,b,y+2.15f,top);
            span(a,b,y+.99f,y+2.15f,Material::Glass);
            const float lip=at+w.outward*.05f;
            block(w.alongX?Rect{a-.06f,b+.06f,lip-.135f,lip+.135f}:
                           Rect{lip-.135f,lip+.135f,a-.06f,b+.06f},y+.93f,y+.99f,
                  Material::Stone,bp.trimTint,false,Role::Decor);
        }
        for(const auto& p:bp.partitions)if(p.floor==f){
            auto part=[&](float lo,float hi,float bottom){
                constexpr float h=detail::kPartHalf;
                if(hi-lo>.005f)block(p.alongX?Rect{lo,hi,p.coord-h,p.coord+h}:Rect{p.coord-h,p.coord+h,lo,hi},
                                    bottom,top,Material::Plaster,bp.trimTint);
            };
            if(!p.hasDoorway){part(p.s0,p.s1,y);continue;}
            const float a=p.doorMid-p.doorWidth*.5f,b=p.doorMid+p.doorWidth*.5f;
            part(p.s0,a,y);part(a,b,y+p.doorHead);part(b,p.s1,y);
        }
        if(f){
            upperSlab(f);
            if(bp.wingActiveOnFloor(f))block(asRect(bp.wing),y-slab,y,Material::Wood);
        }
        if(f+1<floors)stairs(f);
        for(const auto& r:bp.rooms)if(r.floor==f){
            if(r.purpose==RoomPurpose::Corridor||r.purpose==RoomPurpose::Foyer)continue;
            if(bp.living&&!lod){
                const auto q=r.rect;
                const bool wet=r.purpose==RoomPurpose::Kitchen||r.purpose==RoomPurpose::Bathroom;
                if(!r.hasStair){
                    const auto color=wet?Vec3{.92f,1.06f,1.09f}:r.purpose==RoomPurpose::Office?
                        Vec3{.64f,.77f,.81f}:bp.doorTint;
                    block({q.x0+.03f,q.x1-.03f,q.z0+.03f,q.z1-.03f},y+.002f,y+.008f,
                          wet?Material::Stone:r.purpose==RoomPurpose::Office?Material::Fabric:Material::Wood,
                          color,false,Role::Decor);
                    box(Material::Plaster,{q.midX(),top-slab-.032f,q.midZ()},{.30f,.031f,.18f},
                        {2.35f,2.12f,1.84f},Role::Decor);
                }
            }
            const bool bed=r.purpose==RoomPurpose::Bedroom;
            const bool bathroom=r.purpose==RoomPurpose::Bathroom;
            const bool basin=bp.living&&(bathroom||r.purpose==RoomPurpose::Kitchen);
            const bool counter=basin||r.purpose==RoomPurpose::Kitchen||r.purpose==RoomPurpose::Storage;
            const auto q=r.rect;
            const float dx=bed?.94f:.59f,dz=bed?.52f:.32f,h=bed?.24f:counter?.43f:.34f;
            if(q.width()<dx*2+(basin?.55f:1.25f)||q.depth()<dz*2+1.25f)continue;
            for(int i=0;i<4;++i){
                const float x=i%2?q.x0+dx+.18f:q.x1-dx-.18f;
                const float z=i<2?q.z1-dz-.18f:q.z0+dz+.18f;
                const auto clear=bp.stairClearZone(f);
                if(floors>1&&x+dx>clear.x0&&x-dx<clear.x1&&z+dz>clear.z0&&z-dz<clear.z1)continue;
                if(r.isEntry&&std::abs(x)<dx+1.1f)continue;
                bool free=true;
                for(const auto& p:bp.partitions)if(p.floor==f&&p.hasDoorway){
                    if(std::abs((p.alongX?z:x)-p.coord)<1.1f+(p.alongX?dz:dx)&&
                       std::abs((p.alongX?x:z)-p.doorMid)<.95f+(p.alongX?dx:dz))free=false;
                }
                if((!free&&!basin)||(bp.living&&bp.reserved(f,{x-dx-.04f,x+dx+.04f,z-dz-.04f,z+dz+.04f})))continue;
                block({x-dx,x+dx,z-dz,z+dz},y,y+2*h,bed?Material::Fabric:Material::Wood,
                      bed?bp.clothTint:bp.doorTint);
                const float face=i<2?-1.f:1.f;
                if(basin){
                    sink(f,x,y+2*h,z,face,bathroom);
                    break;
                }
                if(bed){
                    box(Material::Fabric,{x+(i%2?-.63f:.63f),y+2*h+.065f,z},
                        {.19f,.066f,.36f},{1.07f,1.f,.95f},Role::Decor);
                    box(Material::Wood,{x,y+.07f,z},{dx+.018f,.069f,dz+.016f},bp.doorTint,Role::Decor);
                }else if(bp.living&&r.purpose==RoomPurpose::Office){
                    const float back=z-face*.12f;
                    box(Material::Metal,{x,y+.83f,back},{.05f,.16f,.05f},bp.trimTint,Role::Decor);
                    box(Material::Rubber,{x,y+1.04f,back},{.32f,.20f,.021f},bp.shutterTint,Role::Decor);
                    box(Material::Fabric,{x,y+1.04f,back+face*.024f},{.29f,.174f,.005f},{.12f,.24f,.36f},Role::Decor);
                    box(Material::Metal,{x,y+.697f,z+face*.17f},{.21f,.019f,.067f},bp.trimTint,Role::Decor);
                    looseFurniture(Material::Metal,{x+.44f,y+.8f,z},{.064f,.11f,.064f},bp.shutterTint,.4f,Shape::Cylinder);
                    break;
                }else if(counter){
                    for(float side:{-1.f,1.f}){
                        box(Material::Wood,{x+side*.285f,y+h,z+face*dz},{.27f,h-.07f,.018f},bp.trimTint,Role::Decor);
                        box(Material::Metal,{x+side*.09f,y+h+.16f,z+face*(dz+.03f)},{.025f,.064f,.018f},bp.shutterTint,Role::Decor);
                    }
                }else{
                    box(Material::Wood,{x,y+2*h-.05f,z},{dx+.035f,.049f,dz+.035f},bp.trimTint,Role::Decor);
                    for(float level:{.20f,.48f})box(Material::Metal,{x,y+level,z+face*(dz+.02f)},
                        {.17f,.018f,.03f},bp.shutterTint,Role::Decor);
                }
                looseFurniture(counter?Material::Metal:Material::Wood,{x,y+2*h+.115f,z},
                               {.15f,.105f,.12f},bp.shutterTint,1.4f);
                break;
            }
        }
    }

    void plannedRoof(detail::PlanRect r,unsigned count,RoofStyle style,float rise){
        room=asRect(r);
        const float y=floorBase+floorStep*count;
        block({r.x0-.19f,r.x1+.19f,r.z0-.19f,r.z1+.19f},y-.08f,y+.06f,Material::Roof,housePlan->roofTint,true);
        if(style==RoofStyle::Parapet)return;
        const bool across=style!=RoofStyle::ShedAlong&&style!=RoofStyle::GableAlong;
        const float lo=(across?r.x0:r.z0)-.28f,hi=(across?r.x1:r.z1)+.28f;
        const float mid=(lo+hi)*.5f;
        if(style==RoofStyle::ShedAcross||style==RoofStyle::ShedAlong)
            roofPanel(across,lo,hi,y+.08f,y+rise,housePlan->roofTint);
        else{
            roofPanel(across,lo,mid,y+.08f,y+rise,housePlan->roofTint);
            roofPanel(across,mid,hi,y+rise,y+.08f,housePlan->roofTint);
        }
    }

    void roof(unsigned floorCount) {
        const float y = floorBase+floorCount*floorStep+.08f;
        const float w = room.x1+.28f, z0 = room.z0-.28f, z1 = room.z1+.28f;
        const float rise = plan.rise;
        const Vec3 rTint = roofPalette();
        const Vec3 wTint = wallPalette();
        const Roof profile = effectiveRoof();

        // A continuous ceiling closes the envelope below the pitched profiles.
        block({-w,w,z0,z1},y-.15f,y,Material::Roof,rTint,true);
        // Subtle front fascia accent (kept off LOD).
        block({-w,w,z0-.03f,z0},y-.18f,y-.02f,Material::Roof,{.58f,.58f,.56f},false,Role::Decor);
        switch (profile) {
        case Roof::ShedAcross: roofPanel(true,-w,w,y,y+rise,rTint); break;
        case Roof::GableAcross:
            roofPanel(true,-w,0,y,y+rise,rTint);
            roofPanel(true,0,w,y+rise,y,rTint);
            break;
        case Roof::GableAlong:
            roofPanel(false,z0,0,y,y+rise,rTint);
            roofPanel(false,0,z1,y+rise,y,rTint);
            break;
        case Roof::ShedAlong: roofPanel(false,z0,z1,y,y+rise,rTint); break;
        case Roof::Parapet:
            for (float side : {-1.f,1.f}) {
                const float x = side*(w-.12f);
                block({x-.12f,x+.12f,z0,z1},y,y+rise,Material::Roof,rTint,true);
                const float z = side<0 ? z0+.12f : z1-.12f;
                block({-w+.24f,w-.24f,z-.12f,z+.12f},y,y+rise,Material::Roof,rTint,true);
            }
            break;
        case Roof::Monitor:
            block({-w*.48f,w*.48f,z0+.42f,z1-.42f},y,y+rise,Material::Plaster,wTint,true);
            block({-w*.53f,w*.53f,z0+.32f,z1-.32f},y+rise,y+rise+.15f,Material::Roof,rTint,true);
            break;
        case Roof::Sawtooth:
            for (int bay = 0; bay < 3; ++bay) {
                const float a = std::lerp(-w,w,bay/3.f), b = std::lerp(-w,w,(bay+1)/3.f);
                roofPanel(true,a,b,y,y+rise,rTint);
                block({b-.075f,b,z0,z1},y,y+rise,Material::Roof,rTint,true);
            }
            break;
        }
        const bool residential =
            lot.archetype == BuildingArchetype::HillsideDwelling ||
            lot.archetype == BuildingArchetype::DetachedHouse ||
            lot.archetype == BuildingArchetype::TwoStoryHouse ||
            lot.archetype == BuildingArchetype::FarmRoadside;
        if (residential && seedPick(8, 4) != 0) {
            const unsigned cPos = seedPick(4, 3);
            const float cx = cPos == 0 ? (room.x0 + .62f) : (cPos == 1 ? (room.x1 - .62f) : 0.f);
            const float cz = cPos == 2 ? (room.z1 - .75f) : (room.z1 - .58f);
            const float chTop = y + rise + .68f + static_cast<float>(seedPick(10, 3)) * .12f;
            block({cx - .26f, cx + .26f, cz - .26f, cz + .26f}, y, chTop, Material::Stone, {.68f,.66f,.63f}, true);
            block({cx - .32f, cx + .32f, cz - .32f, cz + .32f}, chTop, chTop + .08f, Material::Stone, {.82f,.81f,.78f}, true);
        }
        if (residential && (profile == Roof::GableAcross || profile == Roof::GableAlong) && seedPick(10, 2) == 1) {
            // Seeded dormer accent on front roof slope (kept off LOD).
            const float dx = seedPick(12, 2) ? -1.35f : 1.35f;
            const float dz = room.z0 + 1.05f;
            block({dx - .52f, dx + .52f, dz - .42f, dz + .42f}, y + .20f, y + 1.15f, Material::Plaster, wTint, false, Role::Decor);
            block({dx - .60f, dx + .60f, dz - .50f, dz + .50f}, y + 1.15f, y + 1.28f, Material::Roof, rTint, false, Role::Decor);
            block({dx - .30f, dx + .30f, dz - .44f, dz - .40f}, y + .38f, y + .98f, Material::Metal, {.28f,.35f,.42f}, false, Role::Decor);
        }
        if (!residential && seedPick(10, 2) == 1) {
            // Rooftop HVAC / skylight vent box on non-residential roofs.
            const float vx = seedPick(12, 2) ? -1.1f : 1.1f;
            block({vx - .48f, vx + .48f, -.45f, .45f}, y + rise, y + rise + .42f,
                  Material::Metal, {.62f,.66f,.70f}, false, Role::Decor);
        }
    }

    void furniture(unsigned floor) {
        const float y = floorBase+floor*floorStep;
        const float xLeft = room.x0+.75f;
        const float rightLimit = (floor == 0)
            ? (floors >= 2 ? room.x1 - 1.68f : room.x1 - .15f)
            : (floor == 1 && floors >= 3 ? room.x1 - 2.98f : room.x1 - 1.68f);
        const bool singleFloorGround = (floor == 0 && floors == 1);
        const Vec3 oak{1.03f,.79f,.54f}, walnut{.76f,.58f,.40f}, steel{.68f,.83f,.89f};
        const Vec3 cloth = accentClothTint();
        const unsigned layout = seedPick(12 + floor * 2, 3);

        const auto item = [&](Material mat, float px, float z, float width, float depth, float height, Vec3 tint, Role role = Role::Static) {
            box(mat,{px,y+height*.5f,z},{width*.5f,height*.5f,depth*.5f},tint,role);
        };
        const auto rug = [&](float px, float z, float w, float d, Vec3 tint) {
            // Fabric Decor rug: zero physics collision and avoids Wood+Decor stair-tread tag.
            item(Material::Fabric, px, z, w, d, .014f, tint, Role::Decor);
        };
        const auto table = [&](float px, float z, float w, float d, Vec3 tint = {1.03f,.79f,.54f}) {
            box(Material::Wood,{px,y+.74f,z},{w*.5f,.06f,d*.5f},tint);
            for (float dx : {-1.f,1.f}) for (float dz : {-1.f,1.f})
                item(Material::Wood,px+dx*(w*.5f-.10f),z+dz*(d*.5f-.10f),.11f,.11f,.68f,tint);
        };
        const auto chair = [&](float px, float z, float faceX, float faceZ) {
            const size_t seat = chunk.entities.size();
            item(Material::Wood, px, z, .44f, .44f, .45f, walnut);
            item(Material::Wood, px - faceX * .18f, z - faceZ * .18f,
                 faceZ != 0.f ? .44f : .08f, faceX != 0.f ? .44f : .08f, .86f, walnut);
            if (!lod) {
                Entity stool = chunk.entities[seat];
                stool.role = Role::Prop;
                stool.mass = 6.f;
                movable.push_back({stool, seat});
            }
        };
        const auto diningSet = [&](float px, float z, float w, float d) {
            table(px, z, w, d);
            chair(px, z - d * .5f - .24f, 0.f, 1.f);
            chair(px, z + d * .5f + .24f, 0.f, -1.f);
        };
        const auto armchair = [&](float px, float z, float faceZ) {
            item(Material::Fabric, px, z, .78f, .76f, .44f, cloth);
            item(Material::Fabric, px, z - faceZ * .28f, .78f, .20f, .78f, cloth);
        };
        const auto sofa = [&](float px, float z, float w, float d, float faceZ) {
            item(Material::Fabric, px, z, w, d, .44f, cloth);
            item(Material::Fabric, px, z - faceZ * (d * .5f - .12f), w, .24f, .80f, cloth);
            for (float dx : {-1.f, 1.f})
                item(Material::Fabric, px + dx * (w * .5f - .10f), z, .20f, d, .62f, cloth);
        };
        const auto bookshelf = [&](float px, float z, float w, float d, float h = 1.65f) {
            if(!lod&&!floor&&lot.archetype==BuildingArchetype::ShopCafe&&!cabinet)cabinet=chunk.entities.size();
            item(Material::Wood, px, z, w, d, h, walnut);
            looseFurniture(Material::Wood, {px, y + h + .141f, z}, {.13f, .13f, .10f}, {.92f,.70f,.50f}, 2.f);
        };
        const auto kitchenCounter = [&](float px, float z, float w, float d) {
            item(Material::Wood, px, z, w, d, .88f, oak);
            box(Material::Stone, {px, y + .91f, z}, {w * .5f + .02f, .03f, d * .5f + .02f}, {.86f,.85f,.82f});
            looseFurniture(Material::Metal, {px, y + 1.031f, z}, {.12f, .08f, .10f}, steel, 1.5f);
        };
        const auto officeDesk = [&](float px, float z, float w, float d, float chairSideZ) {
            table(px, z, w, d, walnut);
            chair(px, z + chairSideZ * (d * .5f + .26f), 0.f, -chairSideZ);
            box(Material::Metal, {px, y + .98f, z - chairSideZ * (d * .22f)}, {.26f, .18f, .04f}, {.24f,.26f,.29f}, Role::Decor);
        };
        const auto partition = [&](float z, float endX) {
            block({room.x0,endX,z-.075f,z+.075f},y,y+floorStep-slab,Material::Plaster,plan.wallTint);
        };
        const auto rearRoom = [&](float z, float endX) {
            partition(z,endX);
            // Return along the hall and leave a 1.05 m cased side opening.
            const float jamb = z+.25f;
            block({endX-.075f,endX+.075f,z,jamb},y,y+floorStep-slab,Material::Plaster,plan.wallTint);
            block({endX-.075f,endX+.075f,jamb+1.05f,room.z1},y,y+floorStep-slab,Material::Plaster,plan.wallTint);
            block({endX-.075f,endX+.075f,jamb,jamb+1.05f},y+2.28f,y+floorStep-slab,Material::Plaster,plan.wallTint);
        };
        const auto bed = [&](float z) {
            item(Material::Wood,xLeft,z,1.30f,2.f,.30f,oak);
            item(Material::Wood,xLeft,z+.95f,1.34f,.10f,.92f,walnut); // headboard
            box(Material::Fabric,{xLeft,y+.40f,z},{.65f,.10f,1.f},cloth);
            box(Material::Fabric,{xLeft,y+.55f,z+.68f},{.43f,.05f,.22f},{1.1f,1.1f,1.1f});
            item(Material::Wood,xLeft+.90f,z+.70f,.42f,.42f,.52f,walnut); // nightstand
        };

        const float backWallZ = room.z1 - .42f;
        const float centerBackX = std::clamp(.65f, -0.40f, rightLimit - .75f);
        const float rightWallX = rightLimit - .45f;

        switch (lot.archetype) {
        case BuildingArchetype::HillsideDwelling:
            if (floor == 0 && floors >= 2) {
                if (layout == 0) {
                    partition(.35f, -1.35f);
                    kitchenCounter(xLeft, 1.95f, 1.25f, 1.40f);
                    diningSet(xLeft + .10f, -1.45f, 1.15f, .92f);
                    rug(centerBackX, 1.75f, 1.85f, 1.45f, {.82f,.68f,.54f});
                    sofa(centerBackX, backWallZ - .15f, 1.75f, .82f, -1.f);
                    item(Material::Wood, centerBackX, backWallZ - 1.25f, .95f, .55f, .42f, oak);
                } else if (layout == 1) {
                    kitchenCounter(xLeft, 2.05f, 1.25f, 1.35f);
                    sofa(xLeft, -1.60f, 1.05f, 1.55f, 1.f);
                    item(Material::Wood, xLeft + .95f, -1.60f, .50f, .85f, .42f, oak);
                    rug(centerBackX, 1.70f, 1.85f, 1.50f, {.74f,.66f,.58f});
                    diningSet(centerBackX, 1.85f, 1.20f, .94f);
                    bookshelf(centerBackX, backWallZ, 1.40f, .42f);
                } else {
                    rearRoom(.40f, -1.35f);
                    officeDesk(xLeft, 1.85f, 1.20f, .78f, -1.f);
                    diningSet(xLeft + .10f, -1.45f, 1.15f, .90f);
                    rug(centerBackX, 1.75f, 1.75f, 1.45f, {.78f,.62f,.52f});
                    sofa(centerBackX, backWallZ - .15f, 1.70f, .80f, -1.f);
                    bookshelf(centerBackX - 1.15f, backWallZ, .95f, .42f);
                }
            } else if (floor == 0) {
                if (layout == 0) {
                    partition(.22f, -1.35f);
                    bed(1.75f);
                    diningSet(xLeft + .05f, -1.50f, 1.10f, .88f);
                    rug(1.25f, 1.20f, 2.00f, 1.60f, {.84f,.70f,.56f});
                    sofa(rightWallX - .20f, 1.55f, 1.70f, .82f, -1.f);
                    bookshelf(rightWallX, -0.45f, .48f, 1.30f);
                } else if (layout == 1) {
                    partition(.22f, -1.35f);
                    bed(1.75f);
                    sofa(xLeft, -1.65f, 1.05f, 1.50f, 1.f);
                    rug(1.40f, .60f, 1.90f, 1.65f, {.76f,.72f,.62f});
                    diningSet(rightWallX - .65f, .25f, 1.18f, .92f);
                    kitchenCounter(rightWallX, backWallZ - .30f, .64f, 1.45f);
                } else {
                    kitchenCounter(xLeft, 2.05f, 1.25f, 1.40f);
                    officeDesk(xLeft, -1.55f, 1.18f, .76f, 1.f);
                    rug(1.25f, .90f, 1.95f, 1.65f, {.82f,.68f,.54f});
                    bookshelf(xLeft + 1.00f, backWallZ, 1.15f, .42f);
                    item(Material::Wood, rightWallX - .35f, 1.40f, 1.25f, 1.95f, .30f, oak);
                    box(Material::Fabric, {rightWallX - .35f, y + .40f, 1.40f}, {.62f, .10f, .97f}, cloth);
                }
            } else {
                if (layout == 0) {
                    rearRoom(-.35f, -1.40f);
                    bed(1.55f);
                    officeDesk(xLeft, -1.85f, 1.15f, .72f, 1.f);
                    rug(.45f, -.65f, 1.50f, 1.40f, {.76f,.72f,.66f});
                    bookshelf(.45f, -.85f, 1.10f, .44f, 1.35f);
                } else if (layout == 1) {
                    rearRoom(-.35f, -1.40f);
                    bed(1.55f);
                    bookshelf(xLeft, -2.05f, 1.20f, .48f, 1.65f);
                    rug(.40f, -.95f, 1.45f, 1.45f, {.82f,.70f,.58f});
                    armchair(.40f, -1.15f, 1.f);
                    table(.40f, -.25f, .72f, .52f);
                } else {
                    bed(1.50f);
                    bookshelf(xLeft, -1.95f, 1.22f, .48f, 1.68f);
                    officeDesk(.35f, -1.10f, 1.12f, .70f, 1.f);
                }
            }
            break;

        case BuildingArchetype::DetachedHouse:
            if (floor == 0) {
                if (layout == 0) {
                    rearRoom(.48f, -1.25f);
                    bed(1.78f);
                    sofa(xLeft, -1.65f, 1.05f, 1.60f, 1.f);
                    item(Material::Wood, xLeft + .95f, -1.65f, .52f, .88f, .42f, oak);
                    if (singleFloorGround) {
                        rug(centerBackX + .35f, 1.05f, 1.90f, 1.60f, {.86f,.68f,.54f});
                        diningSet(rightWallX - .55f, .25f, 1.15f, .92f);
                        kitchenCounter(rightWallX, backWallZ - .35f, .62f, 1.40f);
                    } else {
                        rug(centerBackX, 1.65f, 1.65f, 1.40f, {.84f,.68f,.56f});
                        bookshelf(centerBackX, backWallZ, 1.45f, .44f, 1.65f);
                    }
                } else if (layout == 1) {
                    partition(.55f, -1.35f);
                    kitchenCounter(xLeft, 1.90f, 1.22f, 1.35f);
                    diningSet(xLeft + .05f, -1.55f, 1.12f, .90f);
                    rug(centerBackX, 1.55f, 1.80f, 1.45f, {.74f,.68f,.60f});
                    sofa(centerBackX, backWallZ - .15f, 1.65f, .80f, -1.f);
                    if (singleFloorGround) armchair(rightWallX - .20f, -.45f, 1.f);
                } else {
                    bed(1.72f);
                    diningSet(xLeft + .05f, -1.55f, 1.12f, .88f);
                    rug(centerBackX, 1.50f, 1.75f, 1.45f, {.80f,.64f,.54f});
                    sofa(centerBackX, backWallZ - .15f, 1.65f, .80f, -1.f);
                    bookshelf(centerBackX - 1.10f, backWallZ, .95f, .42f);
                }
            } else {
                if (layout == 0) {
                    rearRoom(-.40f, -1.35f);
                    bed(1.45f);
                    officeDesk(xLeft, -1.75f, 1.10f, .68f, 1.f);
                    bookshelf(.35f, -.40f, 1.15f, .42f, 1.50f);
                } else {
                    bed(1.45f);
                    bookshelf(xLeft, -1.85f, 1.15f, .48f, 1.65f);
                    armchair(.35f, -1.10f, 1.f);
                    table(.35f, -.30f, .75f, .52f);
                }
            }
            break;

        case BuildingArchetype::TwoStoryHouse:
            if (floor == 0) {
                if (layout == 0) {
                    partition(.85f, -1.50f);
                    diningSet(xLeft + .10f, -1.05f, 1.24f, 1.40f);
                    kitchenCounter(xLeft, 2.05f, 1.25f, .85f);
                    rug(centerBackX, 1.85f, 1.95f, 1.65f, {.78f,.66f,.58f});
                    sofa(centerBackX, backWallZ - .15f, 1.85f, .82f, -1.f);
                    item(Material::Wood, centerBackX, backWallZ - 1.25f, 1.00f, .55f, .42f, oak);
                    bookshelf(-0.85f, backWallZ, 1.15f, .44f, 1.65f);
                } else if (layout == 1) {
                    sofa(xLeft, -1.35f, 1.05f, 1.65f, 1.f);
                    armchair(xLeft + .95f, -1.90f, -1.f);
                    kitchenCounter(xLeft, 2.10f, 1.25f, 1.20f);
                    rug(centerBackX, 1.75f, 1.90f, 1.60f, {.82f,.68f,.54f});
                    diningSet(centerBackX, 2.10f, 1.20f, .96f);
                    bookshelf(centerBackX, backWallZ, 1.40f, .44f);
                } else {
                    rearRoom(.65f, -1.45f);
                    officeDesk(xLeft, 2.00f, 1.20f, .76f, -1.f);
                    diningSet(xLeft + .10f, -1.10f, 1.20f, 1.25f);
                    rug(centerBackX, 1.85f, 1.85f, 1.55f, {.72f,.66f,.60f});
                    sofa(centerBackX, backWallZ - .15f, 1.80f, .82f, -1.f);
                    item(Material::Wood, centerBackX, backWallZ - 1.25f, .95f, .55f, .42f, oak);
                }
            } else {
                if (layout == 0) {
                    rearRoom(-.70f, -1.50f);
                    bed(1.40f);
                    bookshelf(xLeft, -2.05f, 1.25f, .52f, 1.70f);
                    rug(.40f, -.85f, 1.45f, 1.50f, {.82f,.74f,.64f});
                    officeDesk(.35f, -1.15f, 1.10f, .65f, 1.f);
                } else if (layout == 1) {
                    bed(1.40f);
                    bookshelf(xLeft, -2.00f, 1.22f, .50f, 1.72f);
                    rug(.40f, -.85f, 1.45f, 1.45f, {.76f,.72f,.68f});
                    armchair(.35f, -1.10f, 1.f);
                    table(.35f, -.30f, .72f, .54f);
                } else {
                    rearRoom(-.70f, -1.50f);
                    bed(1.40f);
                    officeDesk(xLeft, -2.05f, 1.15f, .70f, 1.f);
                    bookshelf(.35f, -.80f, 1.20f, .44f, 1.65f);
                }
            }
            break;

        case BuildingArchetype::ShopCafe:
            if (floor == 0) {
                if (layout == 0) {
                    kitchenCounter(xLeft + .15f, 1.65f, 1.35f, 1.90f);
                    bookshelf(xLeft, backWallZ, 1.45f, .44f, 1.75f);
                    diningSet(xLeft + .05f, -1.60f, 1.08f, .88f);
                    rug(centerBackX, .95f, 1.80f, 1.80f, {.72f,.52f,.44f});
                    if (singleFloorGround) {
                        diningSet(rightWallX - .55f, -1.15f, 1.05f, .86f);
                        diningSet(rightWallX - .55f, 1.35f, 1.05f, .86f);
                        item(Material::Wood, rightWallX, backWallZ - .15f, .64f, 1.35f, 1.02f, walnut);
                    } else {
                        diningSet(centerBackX, backWallZ - 1.05f, 1.10f, .88f);
                        bookshelf(centerBackX - 1.25f, backWallZ, 1.15f, .42f, 1.60f);
                    }
                } else if (layout == 1) {
                    kitchenCounter(centerBackX, backWallZ - .85f, 1.90f, .75f);
                    bookshelf(centerBackX, backWallZ, 1.85f, .40f, 1.75f);
                    diningSet(xLeft + .10f, 1.45f, 1.08f, .88f);
                    diningSet(xLeft + .10f, -1.45f, 1.08f, .88f);
                    rug(centerBackX, .85f, 1.85f, 1.50f, {.68f,.54f,.46f});
                    if (singleFloorGround) {
                        sofa(rightWallX - .20f, .65f, .95f, 1.85f, 1.f);
                        item(Material::Wood, rightWallX - .95f, .65f, .52f, .95f, .44f, oak);
                    }
                } else {
                    partition(.70f, -1.35f);
                    kitchenCounter(xLeft + .15f, 1.85f, 1.30f, 1.45f);
                    sofa(xLeft, -1.55f, 1.05f, 1.55f, 1.f);
                    rug(centerBackX, 1.20f, 1.80f, 1.70f, {.74f,.58f,.48f});
                    diningSet(centerBackX, backWallZ - 1.05f, 1.10f, .88f);
                    if (singleFloorGround) diningSet(rightWallX - .55f, -.65f, 1.08f, .88f);
                }
            } else {
                if (layout == 0) {
                    partition(.65f, -1.40f);
                    item(Material::Wood, xLeft, 1.85f, 1.25f, 1.35f, .96f, oak);
                    officeDesk(xLeft, -1.65f, 1.15f, .80f, -1.f);
                    sofa(.45f, .60f, 1.55f, .80f, -1.f);
                } else {
                    bookshelf(xLeft, 1.85f, 1.25f, .55f, 1.75f);
                    diningSet(xLeft + .10f, -1.55f, 1.10f, .88f);
                    officeDesk(.40f, -.40f, 1.20f, .76f, 1.f);
                }
            }
            break;

        case BuildingArchetype::ApartmentOffice:
            if (floor == 0) {
                if (layout == 0) {
                    rearRoom(-.15f, -1.30f);
                    officeDesk(xLeft, -1.65f, 1.35f, .95f, -1.f);
                    officeDesk(xLeft, 1.75f, 1.30f, .95f, -1.f);
                    rug(centerBackX + .25f, 1.85f, 2.10f, 1.70f, {.58f,.66f,.74f});
                    sofa(centerBackX + .25f, backWallZ - .15f, 1.95f, .84f, -1.f);
                    item(Material::Wood, centerBackX + .25f, backWallZ - 1.30f, 1.05f, .58f, .42f, walnut);
                    bookshelf(-.45f, backWallZ, 1.20f, .44f, 1.80f);
                } else if (layout == 1) {
                    rearRoom(-.15f, -1.30f);
                    sofa(xLeft, -1.65f, 1.05f, 1.65f, 1.f);
                    officeDesk(xLeft, 1.75f, 1.35f, .95f, -1.f);
                    rug(centerBackX + .25f, 1.85f, 2.00f, 1.65f, {.62f,.68f,.74f});
                    officeDesk(centerBackX + .25f, backWallZ - .95f, 1.55f, .88f, 1.f);
                    item(Material::Metal, centerBackX - .95f, backWallZ, .55f, .55f, 1.35f, steel);
                } else {
                    officeDesk(xLeft, -1.65f, 1.35f, .95f, -1.f);
                    officeDesk(xLeft, 1.75f, 1.35f, .95f, 1.f);
                    rug(centerBackX + .25f, 1.85f, 2.05f, 1.65f, {.64f,.64f,.68f});
                    sofa(centerBackX + .25f, backWallZ - .15f, 1.90f, .82f, -1.f);
                    bookshelf(centerBackX + .25f, backWallZ - 1.50f, 1.10f, .42f, 1.15f);
                }
            } else if (floor == 1) {
                if (layout == 0) {
                    rearRoom(-.15f, -1.30f);
                    officeDesk(xLeft, -1.65f, 1.30f, .92f, -1.f);
                    officeDesk(xLeft, 1.65f, 1.30f, .92f, 1.f);
                } else {
                    officeDesk(xLeft, -1.55f, 1.30f, .92f, -1.f);
                    bookshelf(xLeft, 1.85f, 1.25f, .48f, 1.75f);
                    item(Material::Metal, xLeft + 1.05f, 1.85f, .55f, .55f, 1.35f, steel);
                }
                if (rightLimit > .8f) {
                    rug(.45f, -.35f, 1.65f, 1.60f, {.62f,.68f,.74f});
                    table(.45f, -.35f, 1.25f, 1.10f, walnut);
                    chair(.45f, -1.18f, 0.f, 1.f);
                    chair(.45f, .48f, 0.f, -1.f);
                }
            } else {
                if (layout == 0) rearRoom(-.15f, -1.30f);
                bed(1.75f);
                officeDesk(xLeft, -1.45f, 1.25f, .76f, -1.f);
                rug(.25f, 1.55f, 1.75f, 1.60f, {.78f,.72f,.66f});
                sofa(.25f, backWallZ - .15f, 1.65f, .82f, -1.f);
                bookshelf(room.x1 - .42f, .80f, .46f, 1.55f, 1.75f);
            }
            break;

        case BuildingArchetype::WorkshopGarage:
            if (layout == 0) {
                block({room.x0+2.35f,room.x0+2.50f,.95f,room.z1},y,y+floorStep-slab,Material::Plaster,plan.wallTint);
                item(Material::Metal, xLeft, 1.85f, 1.30f, 1.60f, .94f, steel);
                item(Material::Wood, xLeft, -1.60f, 1.05f, 2.30f, .90f, oak);
            } else {
                item(Material::Wood, xLeft, 1.85f, 1.20f, 1.85f, .92f, oak);
                item(Material::Metal, xLeft, -1.55f, 1.10f, 2.10f, .94f, steel);
                box(Material::Wood, {xLeft, y + 1.24f, 1.85f}, {.34f, .30f, .34f}, oak, Role::Prop, {}, 10.f);
            }
            if (singleFloorGround) {
                rug(.20f, .40f, 1.90f, 2.20f, {.38f,.40f,.42f});
                item(Material::Metal, rightWallX, 1.45f, .62f, 1.80f, 1.70f, steel);
                item(Material::Wood, rightWallX - .35f, -1.25f, 1.05f, 1.35f, .84f, oak);
                box(Material::Wood, {rightWallX - .35f, y + 1.14f, -1.25f}, {.34f, .30f, .34f}, oak, Role::Prop, {}, 10.f);
                looseFurniture(Material::Metal, {xLeft + .15f, y + .251f, backWallZ}, {.58f, .24f, .31f}, steel, 16.f);
            } else {
                item(Material::Metal, centerBackX, backWallZ, 1.65f, .58f, 1.65f, steel);
            }
            break;

        case BuildingArchetype::WarehouseDepot:
            if (floor) partition(.65f, -1.75f);
            for (float z : {-2.0f, .05f, 2.05f}) {
                item(Material::Metal, xLeft, z, 1.20f, 1.20f, .38f, steel);
                box(Material::Wood, {xLeft, y + .74f, z}, {.54f, .36f, .54f}, oak, Role::Prop, {}, 12.f);
            }
            if (floor == 0) {
                if (layout != 2) {
                    item(Material::Metal, centerBackX + .65f, backWallZ - .15f, 1.60f, 1.05f, .38f, steel);
                    box(Material::Wood, {centerBackX + .65f, y + .74f, backWallZ - .15f}, {.52f, .36f, .46f}, oak, Role::Prop, {}, 12.f);
                    officeDesk(centerBackX - 1.15f, backWallZ - .35f, 1.25f, .78f, 1.f);
                } else {
                    item(Material::Metal, centerBackX, backWallZ, 2.20f, .65f, 1.85f, steel);
                    officeDesk(centerBackX, backWallZ - 1.35f, 1.25f, .78f, 1.f);
                }
            } else {
                officeDesk(.35f, -.65f, 1.30f, .85f, -1.f);
                item(Material::Metal, .35f, -1.95f, 1.40f, .55f, 1.65f, steel);
            }
            break;

        case BuildingArchetype::FarmRoadside:
            if (floor) {
                partition(.40f, -1.45f);
                bed(1.68f);
                diningSet(xLeft, -1.65f, 1.15f, .90f);
                bookshelf(.35f, -.65f, 1.15f, .44f, 1.50f);
            } else if (layout == 0) {
                partition(.40f, -1.45f);
                kitchenCounter(xLeft, 1.80f, 1.35f, 1.40f);
                diningSet(xLeft + .05f, -1.65f, 1.15f, 1.25f);
                rug(centerBackX, 1.55f, 1.80f, 1.50f, {.82f,.64f,.48f});
                bookshelf(centerBackX, backWallZ, 1.50f, .48f, 1.65f);
                if (singleFloorGround) sofa(rightWallX - .25f, .85f, 1.65f, .82f, -1.f);
            } else {
                rearRoom(.40f, -1.45f);
                bookshelf(xLeft, 1.95f, 1.30f, .55f, 1.70f);
                diningSet(xLeft + .05f, -1.65f, 1.15f, 1.20f);
                rug(centerBackX, 1.55f, 1.85f, 1.55f, {.76f,.62f,.48f});
                sofa(centerBackX, backWallZ - .15f, 1.70f, .82f, -1.f);
                if (singleFloorGround) armchair(rightWallX - .20f, -.45f, 1.f);
            }
            break;
        }
    }
};

} // namespace

Entity cabinetHandle(const Entity& leaf) {
    const Vec3 offset{leaf.half.x - .055f, 0, -leaf.half.z - .015f};
    return {0, Role::Decor, Shape::Box, Material::Metal,
            {leaf.pose.p + rotate(leaf.pose.q, offset), leaf.pose.q},
            {.022f, .067f, .024f}, {.34f,.37f,.39f}};
}

void emitBuilding(Chunk& chunk, const NetworkLot& lot, bool lodOnly, bool usePlan, bool living) {
    if (lot.isPark || chunk.key != lot.ownerChunk || lot.localSlotIdx >= buildingLotsPerChunk) return;
    const unsigned slotBegin = buildingSlotBegin(lot.localSlotIdx);
    const Id idBlock = makeId(static_cast<std::uint32_t>(lot.seed), lot.ownerChunk, slotBegin);
    constexpr Id slotMask = buildingSlotsPerLot - 1;
    if (std::any_of(chunk.entities.begin(), chunk.entities.end(), [=](const Entity& e) {
            return (e.id & ~slotMask) == idBlock;
        })) return;
    const size_t first = chunk.entities.size();
    const Plan& plan = plans[static_cast<unsigned>(lot.archetype)];
    const unsigned floors = std::clamp(lot.floors,1u,3u);
    Builder b{chunk,lot,plan,walls(lot,plan),yawRotation(lot.yaw),floors,slotBegin,lodOnly,{},0,{}};
    if(usePlan&&(detail::isResidentialArchetype(lot.archetype)||
                 (living&&lot.archetype==BuildingArchetype::ApartmentOffice))){
        const auto bp=detail::buildPlan(lot,living);
        b.housePlan=&bp;
        b.room=Builder::asRect(bp.envelope);
        b.box(Material::Wood,{0,floorBase+1.17f,bp.core.z0-wall*.5f},{.72f,1.12f,.049f},
              bp.doorTint,Role::Door,{},24.f);
        b.foundation();
        b.room=Builder::asRect(bp.core);
        for(unsigned f=0;f<bp.floors;++f)b.plannedFloor(f);
        if(bp.hasWing)b.plannedRoof(bp.wing,bp.wingFloors,bp.wingRoof,bp.wingRoofRise);
        b.plannedRoof(bp.core,bp.floors,bp.roof,bp.roofRise);
        b.finishFurniture(first);
        b.addStockedCabinet(first);
        return;
    }
    // Reserve the first lot slot for the persistent hinged leaf.
    b.box(Material::Wood,{0,floorBase+1.17f,b.room.z0-wall*.5f},{.72f,1.12f,.049f},
          b.doorTint(),Role::Door,{},24.f);
    b.foundation();
    for (unsigned floor = 0; floor < floors; ++floor) {
        b.shell(floor);
        if (floor) b.upperSlab(floor);
        if (floor+1 < floors) b.stairs(floor);
        b.furniture(floor);
    }
    b.roof(floors);
    b.finishLegacyCabinet();
    b.finishFurniture(first);
    b.addStockedCabinet(first);
}

std::pair<ChunkKey,ChunkKey> buildingCoverage(const NetworkLot& lot) {
    if (lot.isPark) return {lot.ownerChunk,lot.ownerChunk};
    const Plan& plan = plans[static_cast<unsigned>(lot.archetype)];
    const Rect room = walls(lot,plan), entry = apron(lot,plan);
    const float wx0 = room.x0 - wall, wx1 = room.x1 + wall;
    const float wz0 = room.z0 - wall, wz1 = room.z1 + wall;
    // Allow for the thickness of tilted roof panels, corner piers, curbs, and retaining walls.
    float xMin = std::min(room.x0 - .36f, entry.x0);
    float xMax = std::max(room.x1 + .36f, entry.x1);
    float zMin = std::min(room.z0 - .36f, entry.z0 - .05f);
    float zMax = room.z1 + .36f;

    if (lot.center.y - lot.minCornerY > .65f) {
        xMin = std::min(xMin, wx0 - .06f);
        xMax = std::max(xMax, wx1 + .06f);
        zMin = std::min(zMin, wz0 - .06f);
        zMax = std::max(zMax, wz1 + .06f);
    }
    if (hasRetainingWall(lot, 0)) {
        xMin = std::min(xMin, wx0 - retClearance - retThick - retCopingOverhang);
        if (!hasRetainingWall(lot, 2)) zMax = std::max(zMax, wz1 + .30f + retCopingOverhang);
    }
    if (hasRetainingWall(lot, 1)) {
        xMax = std::max(xMax, wx1 + retClearance + retThick + retCopingOverhang);
        if (!hasRetainingWall(lot, 2)) zMax = std::max(zMax, wz1 + .30f + retCopingOverhang);
    }
    if (hasRetainingWall(lot, 2)) {
        zMax = std::max(zMax, wz1 + retClearance + retThick + retCopingOverhang);
        if (!hasRetainingWall(lot, 0)) xMin = std::min(xMin, wx0 - .30f - retCopingOverhang);
        if (!hasRetainingWall(lot, 1)) xMax = std::max(xMax, wx1 + .30f + retCopingOverhang);
    }

    Vec3 low = lot.center, high = lot.center;
    const Quat yaw = yawRotation(lot.yaw);
    for (float x : {xMin, xMax}) for (float z : {zMin, zMax}) {
        const Vec3 p = lot.center + rotate(yaw, {x, 0, z});
        low.x = std::min(low.x, p.x);
        low.z = std::min(low.z, p.z);
        high.x = std::max(high.x, p.x);
        high.z = std::max(high.z, p.z);
    }
    return {chunkAt(low), chunkAt(high)};
}

} // namespace cg::net
