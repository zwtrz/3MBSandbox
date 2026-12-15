#include "building_grammar.hpp"
#include "circulation.hpp"
#include "physics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

namespace {
using namespace cg;
using namespace cg::net;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

std::pair<float, float> archExtents(BuildingArchetype arch) {
    static constexpr std::array<std::pair<float, float>, 8> kTable{{
        {.95f, .98f}, {.88f, .87f}, {.88f, .99f}, {.98f, .91f},
        {.99f, .99f}, {.96f, .84f}, {.99f, .95f}, {.87f, .96f}
    }};
    return kTable[static_cast<unsigned>(arch)];
}

Vec3 point(const NetworkLot& lot, Vec3 local) {
    return lot.center+rotate(yawRotation(lot.yaw),local);
}

unsigned cabinetCategory(BuildingArchetype arch) {
    switch (arch) {
    case BuildingArchetype::ShopCafe: return 1;
    case BuildingArchetype::ApartmentOffice: return 2;
    case BuildingArchetype::WorkshopGarage: return 3;
    case BuildingArchetype::WarehouseDepot: return 4;
    default: return 0;
    }
}

Vec3 walk(Physics& physics, Vec3 feet, Vec3 target) {
    Vec3 direction = target-feet;
    direction.y = 0;
    const int steps = 10+static_cast<int>(std::ceil(length(direction)/.018f));
    for (int i = 0; i < steps; ++i) {
        direction = target-feet;
        direction.y = 0;
        const float distance = length(direction);
        if (distance<.018f) break;
        const Vec3 step = direction*(std::min(.036f,distance)/distance);
        feet = physics.movePlayer(feet,step);
        bool supported = false;
        feet = physics.movePlayer(feet,{0,-.095f,0},0,false,0,&supported);
        require(supported,"walking route lost support");
        require(physics.canStand(feet),"walking route lost standing clearance");
    }
    if (std::hypot(feet.x-target.x,feet.z-target.z)>=.12f) {
        std::cerr << "stopped at " << feet.x << ',' << feet.y << ',' << feet.z
                  << " toward " << target.x << ',' << target.y << ',' << target.z << '\n';
        require(false,"standing capsule could not reach waypoint");
    }
    require(std::abs(feet.y-target.y)<.10f,"standing capsule reached the wrong level");
    return feet;
}

Vec3 checkStairs(Physics& physics, const NetworkLot& lot, std::vector<const Entity*> flights, Vec3 feet) {
    std::sort(flights.begin(),flights.end(),[](const Entity* a, const Entity* b) {
        return a->pose.p.y < b->pose.p.y;
    });
    require(flights.size()+1 == lot.floors,"planned floor count");
    std::vector<std::pair<Vec3,Vec3>> landings;
    for (const Entity* flight : flights) {
        const Vec3 n = rotate(flight->pose.q,{0,1,0});
        require(n.y>=std::max(.84f,std::cos(32.f*3.14159265f/180.f)),"stair slope");
        const Vec3 top = flight->pose.p+n*flight->half.y;
        Vec3 along = rotate(flight->pose.q,{0,0,1});
        if (along.y<0) along = along*-1.f;
        const Vec3 axis = unit({along.x,0,along.z});
        const Vec3 lateral = rotate(flight->pose.q,{1,0,0});
        const Vec3 rise = along*flight->half.z;
        const Vec3 low = top-rise-axis*.52f, high = top+rise+axis*.52f;
        landings.emplace_back(low,high);
        for (int t=0; t<=20; ++t) {
            for (float x : {-.30f,0.f,.30f}) {
                const Vec3 p = top+rise*(t*.1f-1.f)+lateral*x;
                const RayHit ceiling = physics.ray(p+Vec3{0,.02f,0},{0,1,0},2.23f);
                require(!ceiling.id,"stair headroom below 2.25 m");
            }
        }
        const Vec3 slabLevel{top.x,high.y-.07f,top.z};
        for (float sign : {-1.f,1.f}) {
            const Pose inside{slabLevel+lateral*(sign*(flight->half.x-.025f)),yawRotation(lot.yaw)};
            const Pose outside{slabLevel+lateral*(sign*(flight->half.x+.025f)),yawRotation(lot.yaw)};
            require(physics.clearBox(inside,{.01f,.015f,.02f}),"slab intrudes on the flight opening");
            require(!physics.clearBox(outside,{.01f,.015f,.02f}),"slab leaves a gap beside the flight opening");
        }
        feet = walk(physics,feet,low);
        feet = walk(physics,feet,high);
        // Leave the stair landing and enter the floor's circulation space.
        const Vec3 hallway = high-lateral*(dot(high-lot.center,lateral)+.20f);
        feet = walk(physics,feet,hallway);
        feet = walk(physics,feet,high);
    }
    for (auto it=landings.rbegin(); it!=landings.rend(); ++it) {
        feet = walk(physics,feet,it->second);
        feet = walk(physics,feet,it->first);
    }
    return feet;
}

struct LotAuditInfo {
    const Entity* door{};
    std::vector<const Entity*> flights;
    float foundationBottom{1e9f};
};

LotAuditInfo auditLotEmission(const NetworkLot& lot, Chunk& chunk, Physics* physicsOut = nullptr) {
    Chunk lod{}, neighbor{};
    chunk.key = lod.key = lot.ownerChunk;
    neighbor.key = {lot.ownerChunk.x + 1, lot.ownerChunk.z};
    emitBuilding(chunk, lot, false);
    emitBuilding(lod, lot, true);
    emitBuilding(neighbor, lot, false);
    require(neighbor.entities.empty(), "shared footprint duplicated into neighbor");
    const size_t fullCount = chunk.entities.size(), lodCount = lod.entities.size();
    emitBuilding(chunk, lot, false);
    emitBuilding(lod, lot, true);
    require(chunk.entities.size() == fullCount && lod.entities.size() == lodCount, "repeat emission duplicated lot IDs");

    const unsigned begin = 512 + lot.localSlotIdx * 512;
    const auto [first, last] = buildingCoverage(lot);
    std::set<Id> ids;
    LotAuditInfo info{};
    unsigned treads = 0, rails = 0, furniture[3]{};
    bool hasWoodGround = false;
    const bool expectWoodGround =
        lot.archetype != BuildingArchetype::WorkshopGarage &&
        lot.archetype != BuildingArchetype::WarehouseDepot;
    const Quat invYaw = yawRotation(-lot.yaw);
    const auto [wScale, bScale] = archExtents(lot.archetype);
    const float wx0 = -lot.half.x * wScale;
    const float wx1 = lot.half.x * wScale;
    const float wz0 = -lot.half.z;
    const float wz1 = lot.half.z * bScale;

    for (const Entity& e : chunk.entities) {
        const unsigned slot = static_cast<unsigned>(e.id & 4095);
        require(slot >= begin && slot < begin + 512, "lot slot range");
        require(e.id == makeId(static_cast<std::uint32_t>(lot.seed), lot.ownerChunk, slot), "encoded owner");
        require(ids.insert(e.id).second, "duplicate ID within lot");
        require(e.half.x > 0 && e.half.y > 0 && e.half.z > 0, "invalid box extent");
        if (e.role == Role::Prop && e.mass != 10.f && e.mass != 12.f)
            require(chunkAt(e.pose.p) == lot.ownerChunk, "new furniture starts outside its owner chunk");
        for (float x : {-e.half.x, e.half.x})
            for (float y : {-e.half.y, e.half.y})
                for (float z : {-e.half.z, e.half.z}) {
                    const ChunkKey k = chunkAt(e.pose.p + rotate(e.pose.q, {x, y, z}));
                    require(k.x >= first.x && k.x <= last.x && k.z >= first.z && k.z <= last.z,
                            "coverage omits geometry");
                }
        if (e.role == Role::Door) {
            require(!info.door && slot == begin, "door slot changed");
            info.door = &e;
        }
        const Vec3 up = rotate(e.pose.q, {0, 1, 0});
        if (e.role == Role::Static && e.material == Material::Wood && up.y < .99f) info.flights.push_back(&e);
        if (e.role == Role::Decor && e.material == Material::Wood) ++treads;
        if (e.role == Role::Static && e.material == Material::Metal && up.y < .99f) ++rails;

        const Vec3 localPos = rotate(invYaw, e.pose.p - lot.center);
        if (e.role == Role::Static && e.material == Material::Stone && up.y > .999f &&
            e.half.x >= lot.half.x * wScale * .85f && e.half.z >= lot.half.z * bScale * .35f &&
            std::abs(localPos.x) < .2f) {
            info.foundationBottom = std::min(info.foundationBottom, e.pose.p.y - e.half.y);
        }
        if (e.role == Role::Static && e.material == Material::Wood && up.y > .999f &&
            std::abs((e.pose.p.y + e.half.y) - (lot.center.y + .08f)) < .006f &&
            e.half.x > 2.f && e.half.z > 2.f) {
            hasWoodGround = true;
        }

        const float y = e.pose.p.y - lot.center.y;
        const unsigned floor = static_cast<unsigned>(std::max(0.f, y) / 2.8f);
        if (floor < lot.floors && y - floor * 2.8f > .24f && y - floor * 2.8f < 1.1f && up.y > .999f &&
            (e.material == Material::Fabric || e.material == Material::Metal || e.material == Material::Wood) &&
            e.role == Role::Static && e.half.x > .2f && e.half.z > .2f) ++furniture[floor];

        if (physicsOut) physicsOut->add(e);
    }

    require(info.door && !lod.entities.empty() && lod.entities.size() < chunk.entities.size(), "missing door or LOD");
    for (const Entity& e : lod.entities) {
        require(e.role == Role::Decor && ids.contains(e.id), "LOD identity");
    }
    require(treads == 16 * (lot.floors - 1) && rails == 2 * (lot.floors - 1), "stair treads or rails");
    for (unsigned i = 0; i < lot.floors; ++i) require(furniture[i] > 0, "unfurnished floor");
    require(hasWoodGround == expectWoodGround, "ground floor wood/stone material mismatch");

    // Verify uphill retaining wall presence & non-obstruction whenever sideGroundY exceeds floor + 0.30 m.
    const bool populated = lot.maxCornerY != 0.f ||
                           lot.sideGroundY[0] != 0.f || lot.sideGroundY[1] != 0.f ||
                           lot.sideGroundY[2] != 0.f || lot.sideGroundY[3] != 0.f;
    if (populated) {
        for (unsigned side = 0; side < 3; ++side) {
            if (lot.sideGroundY[side] <= lot.center.y + .30f) continue;
            bool foundWall = false;
            const float expectedTop = lot.sideGroundY[side] + .22f;
            for (const Entity& e : chunk.entities) {
                if (e.role != Role::Static || e.material != Material::Stone) continue;
                const Vec3 lp = rotate(invYaw, e.pose.p - lot.center);
                const float bottom = e.pose.p.y - e.half.y;
                const float top = e.pose.p.y + e.half.y;
                if (top >= expectedTop - .02f) {
                    if (side == 0 && lp.x < wx0 - .85f && lp.x > wx0 - 1.45f) foundWall = true;
                    if (side == 1 && lp.x > wx1 + .85f && lp.x < wx1 + 1.45f) foundWall = true;
                    if (side == 2 && lp.z > wz1 + .85f && lp.z < wz1 + 1.45f) foundWall = true;
                }
                // Ground-anchored stone walls (below ceiling/roof) must never obstruct front entry or room interior.
                if (bottom < lot.center.y + .20f && top > lot.center.y + .35f) {
                    require(!(lp.x > wx0 + .2f && lp.x < wx1 - .2f && lp.z > wz0 + .2f && lp.z < wz1 - .2f),
                            "retaining wall intrudes into interior");
                    require(!(lp.z < wz0 - .35f && std::abs(lp.x) < 1.8f),
                            "retaining wall obstructs front entrance");
                }
            }
            require(foundWall, "missing uphill retaining wall on steep lot side");
        }
    }

    return info;
}

void checkMovableFurniture() {
    NetworkLot lot{};
    lot.center = {-48.f, 14.f, 48.f};
    lot.ownerChunk = chunkAt(lot.center);
    lot.half = {4.7f, 0.f, 4.2f};
    lot.yaw = .41f;
    lot.archetype = BuildingArchetype::ShopCafe;
    lot.floors = 1;
    Chunk chunk{};
    Physics physics;
    const auto info = auditLotEmission(lot, chunk, &physics);
    const Entity* stool = nullptr;
    const Entity* stock = nullptr;
    unsigned shelfItems = 0, counterItems = 0;
    const auto settle = [&](unsigned ticks) {
        for (unsigned i = 0; i < ticks; ++i) physics.step(1.f / 60.f, {}, {});
    };
    settle(120);
    for (const Entity& e : chunk.entities) {
        if (e.role != Role::Prop) continue;
        const Motion rest = physics.motion(e.id);
        require(length(rest.pose.p - e.pose.p) < .035f && length(rest.linear) < .03f, "furniture did not settle in place");
        const RayHit support = physics.ray(rest.pose.p, {0, -1, 0}, e.half.y + .04f, e.id);
        require(support.id, "movable furniture is missing physical support");
        if (e.mass == 6.f) stool = &e;
        if ((e.id & 4095) == buildingSlotBegin(lot.localSlotIdx) + 482) stock = &e;
        if (e.mass == 2.f && support.material == Material::Wood) ++shelfItems;
        if (e.mass == 1.5f && support.material == Material::Stone) ++counterItems;
    }
    require(stool && shelfItems && counterItems, "cafe is missing a stool or supported clutter");
    const auto cabinet=std::find_if(chunk.entities.begin(),chunk.entities.end(),[](const Entity& entity){
        return entity.role==Role::CabinetDoor && (entity.id & 511) == legacyCabinetDoorOffset;
    });
    require(cabinet!=chunk.entities.end()&&stock,"cafe cabinet or its stock was not generated");
    const auto stockPose=physics.motion(stock->id).pose;
    const auto reach=rotate(cabinet->pose.q,{0,0,1});
    const auto stockEye=stockPose.p-reach*.62f;
    require(physics.ray(stockEye,reach,.70f).id==cabinet->id,"closed cabinet did not enclose its stock");
    require(physics.toggleDoor(cabinet->id,stockEye-Vec3{0,1.f,0}),"cabinet did not accept interaction");
    settle(160);
    require(physics.doorStatus(cabinet->id).angle>1.2f,"cabinet did not open outward");
    const auto pickupEye=stockPose.p-reach*1.55f;
    require(physics.ray(pickupEye,reach,1.7f).id==stock->id&&physics.grab(stock->id,pickupEye,reach),
            "stock could not be retrieved through the open cabinet");
    for(int i=0;i<60;++i)physics.step(1.f/60.f,pickupEye-reach*(float(i)*.016f),reach);
    require(physics.held()==stock->id&&dot(stockPose.p-physics.motion(stock->id).pose.p,reach)>.45f,
            "held stock did not clear the cabinet opening");
    physics.release(reach*-1.f);
    const Motion openCabinet=physics.motion(cabinet->id);
    physics.remove(cabinet->id);
    physics.add(*cabinet);
    physics.restore(cabinet->id,openCabinet);
    require(physics.doorStatus(cabinet->id).angle>1.2f,"cabinet did not restore its open position");
    const Vec3 eye = stool->pose.p + Vec3{0, 1, 1};
    require(physics.grab(stool->id, eye, unit(stool->pose.p - eye)), "generated stool is not grabbable");
    physics.release({0, 2.f, 0});
    settle(6);
    const Motion moved = physics.motion(stool->id);
    require(length(moved.pose.p - stool->pose.p) > .07f, "stool did not move after release");
    const unsigned bodyCount = physics.bodyCount();
    Chunk rebuilt{};
    rebuilt.key = lot.ownerChunk;
    emitBuilding(rebuilt, lot, false);
    const auto respawn = std::find_if(rebuilt.entities.begin(), rebuilt.entities.end(), [&](const Entity& e) { return e.id == stool->id; });
    require(respawn != rebuilt.entities.end() && respawn->role == Role::Prop &&
            length(respawn->pose.p - stool->pose.p) < .001f, "regenerated furniture changed identity or spawn");
    physics.remove(stool->id);
    physics.add(*respawn);
    physics.add(*respawn);
    physics.restore(respawn->id, moved);
    require(physics.bodyCount() == bodyCount && length(physics.motion(respawn->id).pose.p - moved.pose.p) < .001f,
            "furniture remount duplicated a body or lost its saved motion");

    const Vec3 outside = point(lot, {0, .081f, -lot.half.z - 1.f});
    require(physics.toggleDoor(info.door->id, outside), "furnished cafe door could not open");
    settle(180);
    const Vec3 aisle = point(lot, {0, .081f, 1.f});
    walk(physics, walk(physics, outside, aisle), outside);

    lot.center.x = -31.9f;
    lot.ownerChunk = chunkAt(lot.center);
    lot.yaw = 0.f;
    Chunk seam{}, adjoining{};
    auditLotEmission(lot, seam);
    adjoining.key = {lot.ownerChunk.x - 1, lot.ownerChunk.z};
    emitBuilding(adjoining, lot, false);
    require(adjoining.entities.empty(), "seam furniture duplicated into its physical neighbor");
    require(std::any_of(seam.entities.begin(), seam.entities.end(), [&](const Entity& e) {
        return e.role == Role::Static && e.material == Material::Wood && chunkAt(e.pose.p) == adjoining.key;
    }), "seam fixture did not place static furniture across the chunk boundary");
    require(std::any_of(seam.entities.begin(), seam.entities.end(), [](const Entity& e) { return e.role == Role::Prop; }),
            "seam fixture lost all movable furniture");

    lot.center.x = -48.f;
    lot.ownerChunk = chunkAt(lot.center);
    lot.half = {4.9f, 0.f, 4.3f};
    lot.archetype = BuildingArchetype::WorkshopGarage;
    Chunk workshop{};
    Physics workshopPhysics;
    auditLotEmission(lot, workshop, &workshopPhysics);
    const auto chest = std::find_if(workshop.entities.begin(), workshop.entities.end(), [](const Entity& e) {
        return e.role == Role::Prop && e.material == Material::Metal && e.mass > 12.f;
    });
    require(chest != workshop.entities.end(), "workshop tool chest is missing");
    constexpr float dt = 1.f / 60.f;
    for (int i = 0; i < 60; ++i) workshopPhysics.step(dt, {}, {});
    const Vec3 rest = workshopPhysics.motion(chest->id).pose.p;
    Vec3 feet{rest.x + chest->half.x + .44f, lot.center.y + .081f, rest.z};
    for (int i = 0; i < 60; ++i) {
        feet = workshopPhysics.movePlayer(feet, {-.06f, 0, 0}, 0, false, dt);
        workshopPhysics.step(dt, {}, {});
    }
    require(workshopPhysics.motion(chest->id).pose.p.x < rest.x - .035f, "capsule could not push the tool chest");
}

void checkLot(const NetworkLot& lot, std::optional<std::uint32_t> terrainSeed = {}) {
    Chunk chunk{};
    Physics physics;
    const LotAuditInfo info = auditLotEmission(lot, chunk, &physics);
    const auto [first, last] = buildingCoverage(lot);

    Vec3 outside = point(lot,{0,.06f,-lot.half.z-1.f});
    if (terrainSeed) {
        for (int x = first.x; x<=last.x; ++x) for (int z = first.z; z<=last.z; ++z) {
            Chunk terrain{};
            terrain.key = {x,z};
            generateChunkTerrain(*terrainSeed,terrain);
            physics.addTerrain(makeId(*terrainSeed,terrain.key,1),terrain.ground);
        }
        Vec3 origin = point(lot,{0,2.f,-lot.half.z-1.58f});
        const RayHit ground = physics.ray(origin,{0,-1,0},5);
        require(ground.id!=0,"missing terrain at the planned entrance");
        outside = ground.point+Vec3{0,.001f,0};
    } else {
        physics.add({1,Role::Static,Shape::Box,Material::Earth,{point(lot,{0,-.56f,0})},{12,.50f,12}});
    }
    const Vec3 inside = point(lot,{0,.081f,-lot.half.z+1.03f});
    const Vec3 direction = unit(inside-outside);
    const Vec3 blocked = physics.movePlayer(outside,direction*length(inside-outside));
    require(length(inside-blocked)>.65f,"closed leaf failed to block entry");
    require(physics.toggleDoor(info.door->id,outside),"door leaf is not hinged");
    for (int i=0;i<180;++i) physics.step(1.f/60.f,{}, {},outside);
    const Motion open = physics.motion(info.door->id);
    const Vec3 edge{-info.door->half.x,0,0};
    require(std::abs(physics.doorStatus(info.door->id).angle)>1.3f,"door failed to open");
    require(length(open.pose.p+rotate(open.pose.q,edge)-info.door->pose.p-rotate(info.door->pose.q,edge))<.025f,
            "door rotated about the wrong hinge");
    const Vec3 entered = walk(physics,outside,inside);
    const Vec3 returned = checkStairs(physics,lot,info.flights,entered);
    const Vec3 atEntry = walk(physics,returned,inside);
    walk(physics,atEntry,outside);
    require(physics.toggleDoor(info.door->id,outside),"open door failed to accept close");
    for (int i=0;i<180;++i) physics.step(1.f/60.f,{}, {},outside);
    require(physics.doorStatus(info.door->id).state==DoorState::Latched,"door failed to latch");
}

struct CabinetSite {
    NetworkLot lot;
    Entity door, stock;
};

void checkCabinetFoliage(std::uint32_t seed, const Entity& door, const Entity& stock) {
    const Vec3 forward = rotate(door.pose.q, {0,0,1});
    const Quat inverse{-door.pose.q.x, -door.pose.q.y, -door.pose.q.z, door.pose.q.w};
    const auto clear = [&](const Entity& foliage, Vec3 center, Vec3 half) {
        const Vec3 d = rotate(inverse, foliage.pose.p - center);
        const Vec3 x = rotate(inverse, rotate(foliage.pose.q, {foliage.half.x,0,0}));
        const Vec3 y = rotate(inverse, rotate(foliage.pose.q, {0,foliage.half.y,0}));
        const Vec3 z = rotate(inverse, rotate(foliage.pose.q, {0,0,foliage.half.z}));
        return std::abs(d.x) >= half.x + std::abs(x.x) + std::abs(y.x) + std::abs(z.x) ||
               std::abs(d.y) >= half.y + std::abs(x.y) + std::abs(y.y) + std::abs(z.y) ||
               std::abs(d.z) >= half.z + std::abs(x.z) + std::abs(y.z) + std::abs(z.z);
    };
    const ChunkKey key = chunkAt(door.pose.p);
    for (int x = key.x - 1; x <= key.x + 1; ++x) for (int z = key.z - 1; z <= key.z + 1; ++z) {
        Chunk chunk{};
        chunk.key = {x,z};
        generateChunkDetails(seed, chunk, nullptr, false);
        for (const Entity& entity : chunk.entities) {
            if (entity.material != Material::Foliage) continue;
            require(clear(entity, door.pose.p - forward * .40f, {.42f,.34f,.48f}),
                    "foliage intrudes into cabinet leaf service area");
            require(clear(entity, stock.pose.p - forward * .775f + Vec3{0,.21f,0}, {.37f,.37f,.80f}),
                    "foliage intrudes into cabinet pickup path");
        }
    }
}

void checkCabinetSite(std::uint32_t seed, const char* category, const CabinetSite& site) {
    const auto& [lot, door, stock] = site;
    const Vec3 forward = rotate(door.pose.q, {0,0,1});
    const Vec3 stance = stock.pose.p - forward * 1.55f;
    const Vec3 feet{stance.x, lot.center.y + .081f, stance.z};
    const Vec3 eye = feet + Vec3{0,1.62f,0};
    const Vec3 aim = unit(stock.pose.p - eye);
    const Vec3 localFeet = rotate(yawRotation(-lot.yaw), feet - lot.center);
    const Vec3 apron = point(lot, {0,.081f,-lot.half.z-1.25f});
    const Vec3 entry = point(lot, {0,.081f,-lot.half.z+1.11f});
    const float turnZ = std::max(localFeet.z, -lot.half.z + 2.11f);
    const Vec3 turn = point(lot, {0,.081f,turnZ});
    const Vec3 crossHall = point(lot, {localFeet.x,.081f,turnZ});
    const auto print = [](const char* label, Vec3 p) {
        std::cout << ' ' << label << "=(" << p.x << ',' << p.y << ',' << p.z << ')';
    };
    std::cout << std::fixed << std::setprecision(3) << "cabinet site " << seed << ' ' << category
              << " lot=" << lot.lotIndex << " chunk=(" << lot.ownerChunk.x << ',' << lot.ownerChunk.z
              << ") leaf=" << door.id << " stock=" << stock.id;
    print("center", lot.center);
    print("road", lot.access);
    print("apron", apron);
    print("entry", entry);
    print("turn", turn);
    if (length(crossHall - feet) > .01f) print("crossHall", crossHall);
    print("feet", feet);
    print("eye", eye);
    print("leaf", door.pose.p);
    print("stock", stock.pose.p);
    std::cout << std::endl;

    Physics physics;
    const auto [first, last] = buildingCoverage(lot);
    const auto lo = chunkAt({std::min(apron.x, lot.access.x), 0, std::min(apron.z, lot.access.z)});
    const auto hi = chunkAt({std::max(apron.x, lot.access.x), 0, std::max(apron.z, lot.access.z)});
    for (int x = std::min(first.x, lo.x); x <= std::max(last.x, hi.x); ++x)
        for (int z = std::min(first.z, lo.z); z <= std::max(last.z, hi.z); ++z) {
            Chunk chunk{};
            chunk.key = {x,z};
            generateChunkTerrain(seed, chunk);
            generateChunkDetails(seed, chunk, nullptr, false);
            physics.addTerrain(makeId(seed, chunk.key, 1), chunk.ground);
            for (const Entity& entity : chunk.entities) physics.add(entity);
        }
    const auto settle = [&](int ticks) {
        for (int i = 0; i < ticks; ++i) physics.step(1.f / 60.f, {}, {});
    };
    const Id entryDoor = makeId(static_cast<std::uint32_t>(lot.seed), lot.ownerChunk, buildingSlotBegin(lot.localSlotIdx));
    require(physics.toggleDoor(entryDoor, apron), "cabinet site entrance door did not accept interaction");
    settle(150);
    const RayHit road = physics.ray(lot.access + Vec3{0,2.f,0}, {0,-1,0}, 4.f);
    require(road.id, "cabinet access road has no support");
    Vec3 atCabinet = road.point + Vec3{0,.001f,0};
    for (Vec3 waypoint : {apron, entry, turn, crossHall, feet}) atCabinet = walk(physics, atCabinet, waypoint);
    require(physics.ray(eye, aim, 1.7f).id == door.id, "closed leaf did not cover stock from pickup stance");
    const auto handle = cabinetHandle(door);
    require(handle.role == Role::Decor && dot(handle.pose.p - door.pose.p, forward) < -door.half.z,
            "cabinet pull is missing from leaf front");
    require(physics.toggleDoor(door.id, atCabinet), "site cabinet did not accept interaction");
    settle(150);
    require(physics.doorStatus(door.id).angle > 1.2f, "site cabinet leaf swing was blocked");
    Entity open = door;
    open.pose = physics.motion(door.id).pose;
    require(length(cabinetHandle(open).pose.p - handle.pose.p) > .15f, "cabinet pull did not follow leaf");
    require(physics.ray(eye, aim, 1.7f).id == stock.id && physics.grab(stock.id, eye, aim),
            "open site cabinet stock could not be grabbed");
    for (int i = 0; i < 70; ++i) physics.step(1.f / 60.f, eye - forward * (i * .012f), aim);
    require(dot(stock.pose.p - physics.motion(stock.id).pose.p, forward) > .43f,
            "grabbed stock did not clear the site cabinet");
    physics.release();
    require(physics.toggleDoor(door.id, atCabinet), "site cabinet did not accept close");
    settle(150);
    require(physics.doorStatus(door.id).state == DoorState::Latched, "site cabinet did not close");
}

void auditStockedCabinets(std::uint32_t seed) {
    constexpr std::array names{"house", "shop", "office", "workshop"};
    std::array<unsigned, 4> total{}, newCabinet{}, legacyCabinet{};
    std::array<std::optional<CabinetSite>, 4> nearest{};
    for (auto [rx, rz] : std::array<std::pair<int, int>, 4>{{{0,0}, {1,0}, {-1,0}, {0,-1}}}) {
        const auto region = getRegion(seed, rx, rz);
        for (const auto& lot : region->lots) {
            const unsigned category = cabinetCategory(lot.archetype);
            if (lot.isPark || category >= names.size()) continue;
            ++total[category];
            Chunk chunk{};
            chunk.key = lot.ownerChunk;
            emitBuilding(chunk, lot, false);
            const auto atSlot = [&](unsigned offset) -> const Entity* {
                const auto id = makeId(static_cast<std::uint32_t>(lot.seed), lot.ownerChunk,
                                       buildingSlotBegin(lot.localSlotIdx) + offset);
                const auto it = std::find_if(chunk.entities.begin(), chunk.entities.end(),
                                             [=](const Entity& e) { return e.id == id; });
                return it == chunk.entities.end() ? nullptr : &*it;
            };
            const Entity* door = atSlot(stockedCabinetDoorOffset);
            const Entity* stock = atSlot(stockedCabinetStockOffset);
            require(bool(door) == bool(stock), "new cabinet and stock must be emitted together");
            if (!door) {
                if (atSlot(legacyCabinetDoorOffset) &&
                    std::any_of(chunk.entities.begin(), chunk.entities.end(), [](const Entity& e) {
                        return e.role == Role::Prop && e.mass == 1.f;
                    })) ++legacyCabinet[category];
                continue;
            }
            ++newCabinet[category];
            require(door->role == Role::CabinetDoor && stock->role == Role::Prop && chunkAt(stock->pose.p) == lot.ownerChunk,
                    "new leaf or stock has the wrong role or owner");
            checkCabinetFoliage(seed, *door, *stock);
            auto& candidate = nearest[category];
            const auto distance = [](Vec3 p) { return std::hypot(p.x - 11.f, p.z - 3.5f); };
            if (!candidate || distance(lot.access) < distance(candidate->lot.access))
                candidate = CabinetSite{lot, *door, *stock};
        }
    }
    for (unsigned i = 0; i < names.size(); ++i) {
        std::cout << "cabinet frequency " << seed << ' ' << names[i] << " new=" << newCabinet[i]
                  << " legacy-only=" << legacyCabinet[i] << " total=" << total[i] << std::endl;
        require(total[i] && (newCabinet[i] + legacyCabinet[i]) * 2 >= total[i] && nearest[i],
                "stocked cabinets must be common in each target category");
        checkCabinetSite(seed, names[i], *nearest[i]);
    }
}

void auditRegionLots(std::uint32_t seed, int rx, int rz) {
    const auto region = getRegion(seed, rx, rz);
    unsigned checkedCount = 0;
    const NetworkLot* steepestDownhill = nullptr;
    const NetworkLot* steepestUphill = nullptr;
    const NetworkLot* tallestLot = nullptr;
    std::vector<const NetworkLot*> variedWalkthroughs;

    for (const NetworkLot& lot : region->lots) {
        if (lot.isPark) continue;
        ++checkedCount;

        Chunk chunk{};
        const LotAuditInfo info = auditLotEmission(lot, chunk);

        // 1. Zero terrain protrusion across the full interior room footprint.
        const auto [wScale, bScale] = archExtents(lot.archetype);
        const float ixMax = lot.half.x * wScale - .17f;
        const float izMin = -lot.half.z + .17f;
        const float izMax = lot.half.z * bScale - .17f;
        for (int iz = 0; iz <= 8; ++iz) {
            const float lz = std::lerp(izMin, izMax, iz / 8.f);
            for (int ix = 0; ix <= 8; ++ix) {
                const float lx = std::lerp(-ixMax, ixMax, ix / 8.f);
                const Vec3 wp = point(lot, {lx, 0.f, lz});
                const float gh = groundHeight(seed, wp.x, wp.z);
                require(gh <= lot.center.y + .08f - .005f, "terrain protrudes into interior floor");
            }
        }

        // 2. Grounded foundation: bottom below terrain at all 4 exterior corners.
        for (float cx : {-lot.half.x * wScale, lot.half.x * wScale}) {
            for (float cz : {-lot.half.z, lot.half.z * bScale}) {
                const Vec3 corner = point(lot, {cx, 0.f, cz});
                const float gh = groundHeight(seed, corner.x, corner.z);
                require(info.foundationBottom <= gh - .04f, "foundation floats above exterior corner terrain");
            }
        }

        if (!steepestDownhill || (lot.center.y - lot.minCornerY) > (steepestDownhill->center.y - steepestDownhill->minCornerY))
            steepestDownhill = &lot;
        const float maxUp = std::max({lot.sideGroundY[0], lot.sideGroundY[1], lot.sideGroundY[2]}) - lot.center.y;
        const float prevUp = steepestUphill
            ? std::max({steepestUphill->sideGroundY[0], steepestUphill->sideGroundY[1], steepestUphill->sideGroundY[2]}) - steepestUphill->center.y
            : -1e9f;
        if (!steepestUphill || maxUp > prevUp) steepestUphill = &lot;
        if (!tallestLot || lot.floors > tallestLot->floors) tallestLot = &lot;
        if (variedWalkthroughs.size() < 4 && (checkedCount % 7 == 1)) variedWalkthroughs.push_back(&lot);
    }

    require(checkedCount > 0, "region contained no non-park lots");
    std::vector<const NetworkLot*> walkthroughSet;
    auto pushUnique = [&](const NetworkLot* candidate) {
        if (!candidate) return;
        if (std::find(walkthroughSet.begin(), walkthroughSet.end(), candidate) == walkthroughSet.end())
            walkthroughSet.push_back(candidate);
    };
    pushUnique(steepestDownhill);
    pushUnique(steepestUphill);
    pushUnique(tallestLot);
    for (const NetworkLot* l : variedWalkthroughs) pushUnique(l);

    for (const NetworkLot* l : walkthroughSet) {
        checkLot(*l, seed);
    }
    std::cout << "seed " << seed << " region (" << rx << "," << rz << "): audited "
              << checkedCount << " lots (" << walkthroughSet.size() << " full walkthroughs)\n";
}

} // namespace

// Structural signature independent of world rotation, mirroring and room
// enumeration. Include door adjacency and implicit hall/stair connections.
// Colour refinement is a diversity measure, not an isomorphism proof.
std::vector<uint64_t> signature(const cg::net::detail::BuildingPlan& p){
    std::vector<uint64_t> color;
    std::vector<std::vector<int>> links(p.rooms.size());
    auto link=[&](int a,int b){
        if(a>=0&&b>=0){links[a].push_back(b);links[b].push_back(a);}
    };
    for(const auto& part:p.partitions)if(part.hasDoorway)link(part.roomNeg,part.roomPos);
    for(auto& r:p.rooms){
        const int area=int(std::round(20*r.rect.area()/p.envelope.area()));
        color.push_back(area+32u*(unsigned(r.purpose)+16u*(r.floor+4*(r.hasStair+2*r.isEntry+4*r.inWing))));
        for(auto& other:p.rooms){
            if(r.hasStair&&other.hasStair&&r.floor+1==other.floor)link(r.index,other.index);
            if(!r.floor&&r.isEntry&&other.hasStair&&!other.floor&&r.index!=other.index)
                link(r.index,other.index);
        }
    }
    for(int pass=0;pass<4;++pass){
        auto next=color;
        for(size_t i=0;i<links.size();++i){
            auto& adjacent=links[i];
            std::sort(adjacent.begin(),adjacent.end(),[&](int a,int b){return color[a]<color[b];});
            next[i]=next[i]*1099511628211ull+adjacent.size();
            for(auto j:adjacent)next[i]=(next[i]^color[j])*1099511628211ull;
        }
        color.swap(next);
    }
    std::sort(color.begin(),color.end());
    color.push_back(p.footprint==FootprintShape::LWingRight?unsigned(FootprintShape::LWingLeft):unsigned(p.footprint));
    return color;
}
void circulationAudit(){
    std::set<std::vector<uint64_t>> layouts;
    float smallest=1e4f,largest=0.f;
    unsigned taps=0,badTap=0,levels[3]{},maxSlots=0;
    unsigned failed[2]{},plans[2]{},faultFloor[2][3]{},badCab[2]{};
    for(unsigned seed:{42u,137u,999u,0u,1u,7u,17u,99u,512u,1979u,77419u,314159u})
    for(auto [rx,rz]:std::array<std::pair<int,int>,4>{{{0,0},{1,0},{-1,0},{0,-1}}}){
        const auto area=getRegion(seed,rx,rz);
        for(const auto& lot:area->lots){
            if(lot.isPark)continue;
            const bool office=lot.archetype==BuildingArchetype::ApartmentOffice;
            if(!office&&!cg::net::detail::isResidentialArchetype(lot.archetype))continue;
            for(unsigned v=office?1:0;v<2;++v){
                const auto p=cg::net::detail::buildPlan(lot,v!=0);
                Chunk c;c.key=lot.ownerChunk;emitBuilding(c,lot,false,true,v!=0);
                ++plans[v];
                if(v){
                    ++levels[p.floors-1];
                    layouts.insert(signature(p));
                    smallest=std::min(smallest,p.envelope.area());
                    largest=std::max(largest,p.envelope.area());
                    std::set<Id> slots;
                    for(const auto& e:c.entities){
                        require((e.id&4095u)/buildingSlotsPerLot==lot.localSlotIdx+1&&slots.insert(e.id).second,"invalid lot ID");
                    }
                    maxSlots=std::max(maxSlots,unsigned(slots.size()));
                }
                bool blocked=false;
                for(unsigned f=0;f<p.floors;++f){
                    const WalkFloor map(lot,p,f,c.entities);
                    for(auto& tap:c.taps){
                        const auto stance=rotate(yawRotation(-lot.yaw),tap.stance-lot.center);
                        if(std::abs(stance.y-map.y)>.1f)continue;
                        ++taps;
                        if(map.reachable(stance,.26f)<0||!isTapId(tap.id)){
                            ++badTap;
                            std::cout<<"blocked tap "<<seed<<" region "<<rx<<","<<rz<<" lot "<<lot.lotIndex
                                     <<" stance "<<stance.x<<","<<stance.z<<" level "<<f
                                     <<" obstacle slot "<<(map.obstacle.at(map.index(stance))&511u)<<"\n";
                        }
                    }
                    if(map.missing.empty())continue;
                    blocked=true;++faultFloor[v][f];
                    if(faultFloor[v][f]<=4){
                        const auto t=map.missing.front();
                        std::cout<<"v"<<6+v<<" seed="<<seed<<" region="<<rx<<","<<rz<<" lot="<<lot.lotIndex
                          <<" floor="<<f<<" core="<<p.core.width()<<","<<p.core.depth()
                          <<" origin="<<map.origin.x<<","<<map.origin.z<<" blocked="<<t.x<<","<<t.z
                          <<" source="<<(map.index(t)<0?0:map.obstacle[map.index(t)])<<" errors="<<map.missing.size()<<"\n";
                    }
                }
                failed[v]+=blocked;
                for(const auto& e:c.entities)if(e.role==Role::CabinetDoor){
                    const auto at=rotate(yawRotation(-lot.yaw),e.pose.p-lot.center);
                    badCab[v]+=p.reserved(0,{at.x-.18f,at.x+.18f,at.z-.18f,at.z+.18f});
                }
            }
        }
    }
    for(unsigned v=0;v<2;++v)std::cout<<"v"<<6+v<<" plans="<<plans[v]<<" failed="<<failed[v]
       <<" floors="<<faultFloor[v][0]<<","<<faultFloor[v][1]<<","<<faultFloor[v][2]<<" cabinet="<<badCab[v]<<std::endl;
    std::cout<<"v7 buildings by levels="<<levels[0]<<","<<levels[1]<<","<<levels[2]<<" max entities="<<maxSlots
             <<" taps="<<taps<<" blocked="<<badTap<<std::endl;
    std::cout<<"layouts="<<layouts.size()<<" envelope m2="<<smallest<<".."<<largest<<std::endl;
    require(taps>200&&!badTap&&levels[2],"tap access and three-story coverage");
    require(failed[0]>0&&plans[1]>500&&!failed[1]&&!badCab[1],"Furnished circulation failed");
}

int main() {
    constexpr std::array<Vec3,8> extents{{
        {4.8f,0,4.4f}, {4.3f,0,3.9f}, {4.6f,0,4.1f}, {4.7f,0,4.2f},
        {5.2f,0,4.6f}, {4.9f,0,4.3f}, {6.8f,0,5.2f}, {5.f,0,4.2f}
    }};
    constexpr std::array<unsigned,8> floors{2,1,2,2,3,1,2,2};
    unsigned arch = 0;
    try {
        checkMovableFurniture();
        for (; arch<extents.size(); ++arch) {
            NetworkLot lot{};
            lot.center = {-31.9f,14.f,31.8f};
            lot.ownerChunk = chunkAt(lot.center);
            lot.localSlotIdx = arch%4;
            lot.seed = hash2(42,arch,lot.ownerChunk.x,lot.ownerChunk.z);
            lot.yaw = -.73f+arch*.49f;
            lot.half = extents[arch];
            lot.access = point(lot,{0,-1,-lot.half.z-6});
            lot.minCornerY = lot.center.y-2.2f;
            lot.maxCornerY = lot.center.y+1.8f;
            if (arch % 2 == 0) {
                lot.sideGroundY = {lot.center.y + 1.4f, lot.center.y - 1.1f, lot.center.y + 2.1f, lot.center.y};
            }
            lot.archetype = static_cast<BuildingArchetype>(arch);
            lot.floors = floors[arch];
            checkLot(lot);

            // Verify Wave 2 architectural & furniture diversity across distinct lot seeds.
            NetworkLot altLot = lot;
            altLot.seed = hash2(999, arch + 17, lot.ownerChunk.x + 1, lot.ownerChunk.z - 1) ^ 0x13572468ACE01357ULL;
            checkLot(altLot);
            Chunk chunkA{}, chunkB{};
            chunkA.key = chunkB.key = lot.ownerChunk;
            emitBuilding(chunkA, lot, false);
            emitBuilding(chunkB, altLot, false);
            bool differs = chunkA.entities.size() != chunkB.entities.size();
            if (!differs) {
                for (size_t i = 0; i < chunkA.entities.size(); ++i) {
                    const auto& a = chunkA.entities[i];
                    const auto& b = chunkB.entities[i];
                    if (a.material != b.material || length(a.pose.p - b.pose.p) > .01f ||
                        length(a.half - b.half) > .01f || length(a.tint - b.tint) > .01f) {
                        differs = true;
                        break;
                    }
                }
            }
            require(differs, "different lot seeds produced identical building layout");
        }

        NetworkLot lot{};
        lot.ownerChunk = {-3,4};
        lot.center = {-91.f,1.f,133.f};
        lot.half = {4.6f,0,4.1f};
        lot.minCornerY = -1.f;
        lot.archetype = BuildingArchetype::TwoStoryHouse;
        lot.floors = 2;
        Chunk combined{};
        combined.key = lot.ownerChunk;
        for (unsigned slot : {3u,1u,0u,2u}) {
            lot.localSlotIdx = slot;
            emitBuilding(combined,lot,false);
        }
        std::set<Id> ids;
        for (const Entity& e : combined.entities) require(ids.insert(e.id).second,"ID shared across lot slots");
        lot.isPark = true;
        const auto count = combined.entities.size();
        emitBuilding(combined,lot,false);
        require(combined.entities.size()==count,"park emitted as building");

        for (std::uint32_t seed : {42u,137u,999u}) {
            const NetworkLot* hillside = nullptr;
            const auto region = getRegion(seed,0,0);
            for (const NetworkLot& candidate : region->lots) {
                if (candidate.archetype != BuildingArchetype::HillsideDwelling || candidate.isPark) continue;
                if (!hillside || candidate.center.y-candidate.minCornerY > hillside->center.y-hillside->minCornerY)
                    hillside = &candidate;
            }
            require(hillside!=nullptr,"missing generated hillside fixture");
            std::cout << "checking generated hillside entrance for seed " << seed << '\n';
            checkLot(*hillside,seed);
        }

        circulationAudit();
        for (std::uint32_t seed : {42u, 137u}) auditStockedCabinets(seed);

        for (std::uint32_t seed : {42u, 137u, 999u}) {
            for (auto [rx, rz] : std::array<std::pair<int, int>, 4>{{{0, 0}, {1, 0}, {-1, 0}, {0, -1}}}) {
                auditRegionLots(seed, rx, rz);
            }
        }
    } catch (const std::exception& error) {
        std::cerr << "network_buildings archetype " << arch << ": " << error.what() << '\n';
        return 1;
    }
    std::cout << "network_buildings: eight archetypes and multi-region audits passed\n";
}
