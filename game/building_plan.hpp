#pragma once

#include "building_grammar.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <queue>
#include <vector>

namespace cg::net::detail {

inline constexpr float kFloorStep = 2.80f;
inline constexpr float kFloorBase = .08f;
inline constexpr float kSlab = .14f;
inline constexpr float kWall = .16f;
inline constexpr float kPartHalf = .06f;
inline constexpr float kStairWidth = 1.28f;
inline constexpr float kStairHalfRun = 2.42f;
inline constexpr float kFrontDoorOpening = 1.62f;
inline constexpr float kFrontDoorHead = 2.38f;
inline constexpr float kIntDoorOpening = 1.26f;
inline constexpr float kIntDoorHead = 2.28f;
inline constexpr float kApronFront = 1.45f;
inline constexpr float kTerraceDepth = .68f;
inline constexpr float kRetClearance = 1.00f;
inline constexpr float kRetThick = .28f;
inline constexpr float kRetCopingOverhang = .04f;
inline constexpr float kRetThreshold = .30f;
inline constexpr float kRetTopMargin = .22f;

constexpr unsigned archDraw(std::uint64_t lotSeed, unsigned field) {
    std::uint64_t h = lotSeed ^ (0x4152434852455631ULL + static_cast<std::uint64_t>(field) * 0x9e3779b97f4a7c15ULL);
    h = (h ^ (h >> 30)) * 0xbf58476d1ce4e5b9ULL;
    h = (h ^ (h >> 27)) * 0x94d049bb133111ebULL;
    return static_cast<unsigned>(h ^ (h >> 31));
}

inline float archRange(std::uint64_t lotSeed, unsigned field, float lo, float hi) {
    const float u = static_cast<float>(archDraw(lotSeed, field) & 0xFFFFu) / 65535.f;
    return lo + (hi - lo) * u;
}

struct PlanRect {
    float x0{}, x1{}, z0{}, z1{};
    constexpr float width() const { return x1 - x0; }
    constexpr float depth() const { return z1 - z0; }
    constexpr float midX() const { return (x0 + x1) * .5f; }
    constexpr float midZ() const { return (z0 + z1) * .5f; }
    constexpr float area() const {
        return (x1 > x0 ? x1 - x0 : 0.f) * (z1 > z0 ? z1 - z0 : 0.f);
    }
    constexpr bool containsXZ(float x, float z, float margin = 0.f) const {
        return x >= x0 + margin && x <= x1 - margin && z >= z0 + margin && z <= z1 - margin;
    }
};

struct PlanRoom {
    int index{};
    unsigned floor{};
    PlanRect rect{};
    RoomPurpose purpose{RoomPurpose::Living};
    bool inWing{};
    bool isEntry{};
    bool hasStair{};
};

struct PlanPartition {
    bool alongX{}; // true: wall at z = coord spanning x in [s0, s1]; false: wall at x = coord spanning z in [s0, s1]
    float coord{};
    float s0{}, s1{};
    unsigned floor{};
    int roomNeg{-1}; // -Z (if alongX) or -X (if !alongX)
    int roomPos{-1}; // +Z (if alongX) or +X (if !alongX)
    bool hasDoorway{};
    float doorMid{};
    float doorWidth{kIntDoorOpening};
    float doorHead{kIntDoorHead};
    bool hasDoorLeaf{};
    bool hasInteriorWindow{};
};

struct ExteriorSegment {
    bool alongX{};   // true: constant z = coord, x in [s0, s1]; false: constant x = coord, z in [s0, s1]
    float coord{};   // interior face coordinate (outer face is coord + outwardSign * kWall)
    float outward{}; // -1 or +1 outward normal direction
    float s0{}, s1{};
    bool isFrontEntranceWall{};
};

struct HouseholdProgram {
    unsigned residents{},bedrooms{};
    bool worksAtHome{},separateDining{};
};

struct BuildingPlan {
    HouseholdProgram household{};
    FootprintShape footprint{FootprintShape::Rectangular};
    RoofStyle roof{RoofStyle::GableAcross};
    RoofStyle wingRoof{RoofStyle::ShedAcross};
    unsigned floors{1};
    unsigned wingFloors{0};
    bool hasWing{};
    bool wingOnLeft{true};
    bool stairOnRight{true};

    PlanRect envelope{}; // Full lot-local interior bounding envelope [minX..maxX] x [minZ..maxZ]
    PlanRect core{};     // Main multi-story core interior rectangle
    PlanRect wing{};     // Attached wing interior rectangle (valid when hasWing && floor < wingFloors)
    PlanRect porch{};    // Covered recessed front porch slab (valid when footprint == RecessedPorch)
    PlanRect apron{};    // Graded front entrance apron
    float roofRise{1.2f};
    float wingRoofRise{.58f};
    float stairCenterZ{};
    bool living{};
    // Interior passage between wall face and outermost stair guard.
    float stairAisle() const {return living?2.f*playerRadius+.46f:.34f;}

    Vec3 wallTint{1.f, 1.f, 1.f};
    Vec3 roofTint{.85f, .82f, .78f};
    Vec3 trimTint{.84f, .83f, .79f};
    Vec3 doorTint{.88f, .70f, .52f};
    Vec3 shutterTint{.40f, .52f, .58f};
    Vec3 awningTint{.82f, .30f, .28f};
    Vec3 clothTint{.72f, .84f, .96f};

    std::vector<PlanRoom> rooms;
    std::vector<PlanPartition> partitions;

    bool wingActiveOnFloor(unsigned f) const {
        return hasWing && f < wingFloors;
    }

    PlanRect stairwell(unsigned flight) const {
        const float z0 = stairCenterZ - kStairHalfRun;
        const float z1 = stairCenterZ + kStairHalfRun;
        if (stairOnRight) {
            const float right = core.x1 - .10f - static_cast<float>(flight % 2) * kStairWidth;
            return {right - kStairWidth, right, z0, z1};
        }
        const float left = core.x0 + .10f + static_cast<float>(flight % 2) * kStairWidth;
        return {left, left + kStairWidth, z0, z1};
    }

    // Reserve zone on floor f where stairs + landings must remain completely unobstructed.
    PlanRect stairClearZone(unsigned floor) const {
        if (floors < 2) return {};
        const unsigned cols = (floors >= 3 && floor >= 1) ? 2u : 1u;
        const float bandW = .10f + static_cast<float>(cols) * kStairWidth + stairAisle();
        if (stairOnRight) {
            return {core.x1 - bandW, core.x1, core.z0, core.z1};
        }
        return {core.x0, core.x0 + bandW, core.z0, core.z1};
    }

    // Candidate includes the complete fixture sweep in plan coordinates.
    bool reserved(unsigned f,PlanRect q) const {
        return anyReservation(f,[&](PlanRect b){
            return q.x1>b.x0&&q.x0<b.x1&&q.z1>b.z0&&q.z0<b.z1;
        });
    }
    template<class Visitor> bool anyReservation(unsigned f,Visitor intersects) const {
        constexpr float margin=playerRadius+.10f;
        if(!f){
            constexpr float reach=.72f*2+.05f+margin;
            if(intersects({-.81f-margin,.81f+margin,core.z0-kWall,core.z0+reach}))return true;
        }
        if(floors>1&&intersects(stairClearZone(f)))return true;
        for(const auto& p:partitions)if(p.floor==f&&p.hasDoorway){
            const float h=p.doorWidth*.5f+margin,d=kPartHalf+2*margin;
            if(intersects(p.alongX?PlanRect{p.doorMid-h,p.doorMid+h,p.coord-d,p.coord+d}:
                       PlanRect{p.coord-d,p.coord+d,p.doorMid-h,p.doorMid+h}))return true;
        }
        return false;
    }

    bool pointIndoors(unsigned floor, float x, float z) const {
        if (core.containsXZ(x, z)) return true;
        if (wingActiveOnFloor(floor) && wing.containsXZ(x, z)) return true;
        return false;
    }

    int roomAt(unsigned floor, float x, float z) const {
        for (const auto& r : rooms) {
            if (r.floor == floor && r.rect.containsXZ(x, z, -0.02f)) return r.index;
        }
        return -1;
    }

    std::vector<ExteriorSegment> exteriorWalls(unsigned floor) const {
        std::vector<ExteriorSegment> segs;
        const bool wAct = wingActiveOnFloor(floor);
        if (!wAct) {
            segs.push_back({true, core.z0, -1.f, core.x0, core.x1, floor == 0});
            segs.push_back({true, core.z1, 1.f, core.x0, core.x1, false});
            segs.push_back({false, core.x0, -1.f, core.z0, core.z1, false});
            segs.push_back({false, core.x1, 1.f, core.z0, core.z1, false});
            return segs;
        }
        if (wingOnLeft) {
            // Front segments
            segs.push_back({true, core.z0, -1.f, core.x0, core.x1, floor == 0});
            segs.push_back({true, wing.z0, -1.f, wing.x0, wing.x1, false});
            // Back segments
            segs.push_back({true, core.z1, 1.f, core.x0, core.x1, false});
            segs.push_back({true, wing.z1, 1.f, wing.x0, wing.x1, false});
            // Right wall (full core)
            segs.push_back({false, core.x1, 1.f, core.z0, core.z1, false});
            // Left outer wing wall + exposed core left flanks
            segs.push_back({false, wing.x0, -1.f, wing.z0, wing.z1, false});
            if (wing.z0 > core.z0 + .02f)
                segs.push_back({false, core.x0, -1.f, core.z0, wing.z0, false});
            if (wing.z1 < core.z1 - .02f)
                segs.push_back({false, core.x0, -1.f, wing.z1, core.z1, false});
        } else {
            // Front segments
            segs.push_back({true, core.z0, -1.f, core.x0, core.x1, floor == 0});
            segs.push_back({true, wing.z0, -1.f, wing.x0, wing.x1, false});
            // Back segments
            segs.push_back({true, core.z1, 1.f, core.x0, core.x1, false});
            segs.push_back({true, wing.z1, 1.f, wing.x0, wing.x1, false});
            // Left wall (full core)
            segs.push_back({false, core.x0, -1.f, core.z0, core.z1, false});
            // Right outer wing wall + exposed core right flanks
            segs.push_back({false, wing.x1, 1.f, wing.z0, wing.z1, false});
            if (wing.z0 > core.z0 + .02f)
                segs.push_back({false, core.x1, 1.f, core.z0, wing.z0, false});
            if (wing.z1 < core.z1 - .02f)
                segs.push_back({false, core.x1, 1.f, wing.z1, core.z1, false});
        }
        return segs;
    }
};

inline bool hasPopulatedSideGround(const NetworkLot& lot) {
    return lot.maxCornerY != 0.f ||
           lot.sideGroundY[0] != 0.f || lot.sideGroundY[1] != 0.f ||
           lot.sideGroundY[2] != 0.f || lot.sideGroundY[3] != 0.f;
}

inline float sideGroundElevation(const NetworkLot& lot, unsigned side) {
    return hasPopulatedSideGround(lot) ? lot.sideGroundY[side] : lot.center.y;
}

inline bool hasRetainingWall(const NetworkLot& lot, unsigned side) {
    return side < 3 && sideGroundElevation(lot, side) > lot.center.y + kRetThreshold;
}

inline bool hasWoodGroundFloor(BuildingArchetype arch) {
    return arch != BuildingArchetype::WorkshopGarage && arch != BuildingArchetype::WarehouseDepot;
}

inline bool isResidentialArchetype(BuildingArchetype arch) {
    return arch == BuildingArchetype::HillsideDwelling ||
           arch == BuildingArchetype::DetachedHouse ||
           arch == BuildingArchetype::TwoStoryHouse ||
           arch == BuildingArchetype::FarmRoadside;
}

inline bool isPrivateRoomPurpose(RoomPurpose p) {
    return p == RoomPurpose::Bedroom || p == RoomPurpose::Bathroom ||
           p == RoomPurpose::Backroom || p == RoomPurpose::Storage ||
           p == RoomPurpose::Office;
}

inline void choosePalettes(const NetworkLot& lot, BuildingPlan& plan) {
    const unsigned wp = archDraw(lot.seed, 20) % 5;
    switch (lot.archetype) {
    case BuildingArchetype::HillsideDwelling:
    case BuildingArchetype::DetachedHouse:
    case BuildingArchetype::TwoStoryHouse:
    case BuildingArchetype::FarmRoadside: {
        static constexpr std::array<Vec3, 5> kWalls{{
            {1.05f, .96f, .80f}, {.75f, .89f, .77f}, {1.07f, .75f, .61f},
            {.78f, .91f, 1.06f}, {.96f, .88f, .76f}
        }};
        plan.wallTint = kWalls[(wp + static_cast<unsigned>(lot.archetype)) % 5];
        break;
    }
    case BuildingArchetype::ShopCafe: {
        static constexpr std::array<Vec3, 5> kWalls{{
            {1.12f, .85f, .73f}, {1.08f, .96f, .78f}, {.78f, .94f, .86f},
            {1.05f, .73f, .63f}, {.88f, .91f, .98f}
        }};
        plan.wallTint = kWalls[wp];
        break;
    }
    case BuildingArchetype::ApartmentOffice: {
        static constexpr std::array<Vec3, 5> kWalls{{
            {.88f, .93f, .99f}, {.98f, .93f, .84f}, {.82f, .86f, .90f},
            {1.00f, .80f, .71f}, {.91f, .89f, .84f}
        }};
        plan.wallTint = kWalls[wp];
        break;
    }
    case BuildingArchetype::WorkshopGarage:
    case BuildingArchetype::WarehouseDepot: {
        static constexpr std::array<Vec3, 5> kWalls{{
            {.84f, .90f, .95f}, {.97f, .80f, .69f}, {.88f, .86f, .76f},
            {.76f, .80f, .74f}, {.82f, .83f, .85f}
        }};
        plan.wallTint = kWalls[wp];
        break;
    }
    }

    static constexpr std::array<Vec3, 5> kRoofs{{
        {.84f, .76f, .69f}, {.72f, .78f, .86f}, {.78f, .86f, .74f},
        {.94f, .70f, .62f}, {.68f, .71f, .74f}
    }};
    plan.roofTint = kRoofs[archDraw(lot.seed, 21) % 5];

    static constexpr std::array<Vec3, 4> kTrims{{
        {.86f, .85f, .81f}, {.76f, .77f, .74f}, {.90f, .86f, .78f}, {.74f, .78f, .80f}
    }};
    plan.trimTint = kTrims[archDraw(lot.seed, 22) % 4];

    if (lot.archetype == BuildingArchetype::FarmRoadside && (archDraw(lot.seed, 23) % 3 != 0)) {
        plan.doorTint = {.86f, .34f, .28f};
    } else {
        static constexpr std::array<Vec3, 4> kDoors{{
            {1.02f, .83f, .65f}, {.78f, .62f, .48f}, {.58f, .74f, .84f}, {.78f, .82f, .70f}
        }};
        plan.doorTint = kDoors[archDraw(lot.seed, 23) % 4];
    }

    static constexpr std::array<Vec3, 4> kShutters{{
        {.38f, .52f, .62f}, {.42f, .56f, .44f}, {.66f, .38f, .32f}, {.44f, .44f, .46f}
    }};
    plan.shutterTint = kShutters[archDraw(lot.seed, 24) % 4];

    static constexpr std::array<Vec3, 4> kAwnings{{
        {.84f, .28f, .26f}, {.26f, .56f, .38f}, {.28f, .44f, .68f}, {.86f, .64f, .26f}
    }};
    plan.awningTint = kAwnings[archDraw(lot.seed, 25) % 4];

    static constexpr std::array<Vec3, 4> kCloths{{
        {.67f, .86f, 1.07f}, {.98f, .68f, .58f}, {.66f, .88f, .73f}, {.92f, .84f, .62f}
    }};
    plan.clothTint = kCloths[archDraw(lot.seed, 26) % 4];
}

inline void chooseRoof(const NetworkLot& lot, BuildingPlan& plan) {
    const unsigned r = archDraw(lot.seed, 27) % 4;
    switch (lot.archetype) {
    case BuildingArchetype::HillsideDwelling:
        plan.roof = r == 0 ? RoofStyle::ShedAcross : (r == 1 ? RoofStyle::ShedAlong :
                    r == 2 ? RoofStyle::GableAcross : RoofStyle::GableAlong);
        plan.roofRise = archRange(lot.seed, 28, .85f, 1.35f);
        break;
    case BuildingArchetype::DetachedHouse:
        plan.roof = r == 0 ? RoofStyle::GableAcross : (r == 1 ? RoofStyle::GableAlong :
                    r == 2 ? RoofStyle::ShedAlong : RoofStyle::GableAcross);
        plan.roofRise = archRange(lot.seed, 28, 1.05f, 1.55f);
        break;
    case BuildingArchetype::TwoStoryHouse:
        plan.roof = (r & 1) ? RoofStyle::GableAcross : RoofStyle::GableAlong;
        plan.roofRise = archRange(lot.seed, 28, 1.15f, 1.62f);
        break;
    case BuildingArchetype::ShopCafe:
        plan.roof = r < 2 ? RoofStyle::Parapet : (r == 2 ? RoofStyle::ShedAlong : RoofStyle::Monitor);
        plan.roofRise = plan.roof == RoofStyle::Parapet ? archRange(lot.seed, 28, .38f, .56f)
                                                        : archRange(lot.seed, 28, .62f, .92f);
        break;
    case BuildingArchetype::ApartmentOffice:
        plan.roof = r < 2 ? RoofStyle::Parapet : (r == 2 ? RoofStyle::Monitor : RoofStyle::GableAcross);
        plan.roofRise = plan.roof == RoofStyle::Parapet ? archRange(lot.seed, 28, .42f, .62f)
                                                        : archRange(lot.seed, 28, .65f, 1.05f);
        break;
    case BuildingArchetype::WorkshopGarage:
        plan.roof = r == 0 ? RoofStyle::ShedAlong : (r == 1 ? RoofStyle::GableAcross :
                    r == 2 ? RoofStyle::Sawtooth : RoofStyle::Parapet);
        plan.roofRise = archRange(lot.seed, 28, .55f, 1.08f);
        break;
    case BuildingArchetype::WarehouseDepot:
        plan.roof = r < 2 ? RoofStyle::Sawtooth : (r == 2 ? RoofStyle::Monitor : RoofStyle::GableAlong);
        plan.roofRise = archRange(lot.seed, 28, .82f, 1.28f);
        break;
    case BuildingArchetype::FarmRoadside:
        plan.roof = r == 0 ? RoofStyle::GableAcross : (r == 1 ? RoofStyle::GableAlong :
                    r == 2 ? RoofStyle::Monitor : RoofStyle::GableAcross);
        plan.roofRise = archRange(lot.seed, 28, 1.25f, 1.82f);
        break;
    }
    plan.wingRoof = (plan.roof == RoofStyle::Parapet) ? RoofStyle::Parapet : RoofStyle::ShedAcross;
    plan.wingRoofRise = (plan.wingRoof == RoofStyle::Parapet) ? .36f : archRange(lot.seed, 29, .46f, .76f);
}

inline void assignFloorPurposes(const NetworkLot& lot, BuildingPlan& plan, unsigned floor,
                                const std::vector<int>& floorRooms) {
    if (floorRooms.empty()) return;
    auto& rooms = plan.rooms;

    // Identify entry room (on floor 0), stair/corridor rooms, wing rooms, and general assignable rooms.
    std::vector<int> freeCore, wingList;
    int entryIdx = -1;
    for (int idx : floorRooms) {
        if (rooms[idx].isEntry) {
            entryIdx = idx;
        } else if (rooms[idx].hasStair && (floor > 0 || plan.living)) {
            rooms[idx].purpose = RoomPurpose::Corridor;
        } else if (rooms[idx].inWing) {
            wingList.push_back(idx);
        } else {
            freeCore.push_back(idx);
        }
    }

    // Sort freeCore by descending area so larger rooms get primary functions (Living/Bedroom/Kitchen/Office)
    // and compact rooms get Bathroom/Storage/Backroom.
    std::sort(freeCore.begin(), freeCore.end(), [&](int a, int b) {
        return rooms[a].rect.area() > rooms[b].rect.area();
    });

    const unsigned variant = archDraw(lot.seed, 40 + floor * 3);

    if(plan.living&&isResidentialArchetype(lot.archetype)){
        auto all=freeCore;
        all.insert(all.end(),wingList.begin(),wingList.end());
        if(entryIdx>=0)rooms[entryIdx].purpose=RoomPurpose::Living;
        const auto& home=plan.household;
        std::vector<RoomPurpose> program;
        if(!floor){
            if(plan.floors==1)program={RoomPurpose::Bedroom,RoomPurpose::Bathroom,RoomPurpose::Kitchen};
            else program={RoomPurpose::Kitchen,home.separateDining?RoomPurpose::Dining:RoomPurpose::Storage};
        }else{
            program={RoomPurpose::Bedroom,RoomPurpose::Bathroom};
            if(home.bedrooms>1&&all.size()>2)program.insert(program.begin()+1,RoomPurpose::Bedroom);
        }
        if(home.worksAtHome)program.push_back(RoomPurpose::Office);
        for(size_t i=0;i<all.size();++i)
            rooms[all[i]].purpose=i<program.size()?program[i]:RoomPurpose::Storage;
        return;
    }

    switch (lot.archetype) {
    case BuildingArchetype::HillsideDwelling:
    case BuildingArchetype::DetachedHouse:
    case BuildingArchetype::TwoStoryHouse: {
        if (floor == 0) {
            if (entryIdx >= 0) {
                rooms[entryIdx].purpose = (freeCore.size() + wingList.size() >= 3 && rooms[entryIdx].rect.area() < 16.f)
                    ? RoomPurpose::Foyer : RoomPurpose::Living;
            }
            bool hasLiving = (entryIdx >= 0 && rooms[entryIdx].purpose == RoomPurpose::Living);
            bool hasKitchen = false;
            bool needGroundBedroom = (plan.floors == 1);

            for (size_t wi = 0; wi < wingList.size(); ++wi) {
                int wIdx = wingList[wi];
                if (plan.footprint == FootprintShape::SideExtension && wi == 0 && (variant % 3 == 0)) {
                    rooms[wIdx].purpose = RoomPurpose::Garage;
                } else if (!hasLiving) {
                    rooms[wIdx].purpose = RoomPurpose::Living;
                    hasLiving = true;
                } else if (needGroundBedroom) {
                    rooms[wIdx].purpose = RoomPurpose::Bedroom;
                    needGroundBedroom = false;
                } else if (!hasKitchen) {
                    rooms[wIdx].purpose = RoomPurpose::Kitchen;
                    hasKitchen = true;
                } else {
                    rooms[wIdx].purpose = (variant & 1) ? RoomPurpose::Dining : RoomPurpose::Bathroom;
                }
            }
            for (int cIdx : freeCore) {
                if (!hasLiving) {
                    rooms[cIdx].purpose = RoomPurpose::Living;
                    hasLiving = true;
                } else if (needGroundBedroom) {
                    rooms[cIdx].purpose = RoomPurpose::Bedroom;
                    needGroundBedroom = false;
                } else if (!hasKitchen) {
                    rooms[cIdx].purpose = RoomPurpose::Kitchen;
                    hasKitchen = true;
                } else if (rooms[cIdx].rect.area() < 9.5f) {
                    rooms[cIdx].purpose = RoomPurpose::Bathroom;
                } else {
                    rooms[cIdx].purpose = (variant & 2) ? RoomPurpose::Dining : RoomPurpose::Storage;
                }
            }
        } else {
            bool hasBed = false;
            bool hasBath = false;
            std::vector<int> allUp = freeCore;
            allUp.insert(allUp.end(), wingList.begin(), wingList.end());
            std::sort(allUp.begin(), allUp.end(), [&](int a, int b) {
                return rooms[a].rect.area() > rooms[b].rect.area();
            });
            for (size_t i = 0; i < allUp.size(); ++i) {
                int rIdx = allUp[i];
                if (!hasBed || (i == 1 && allUp.size() >= 3 && rooms[rIdx].rect.area() >= 9.0f)) {
                    rooms[rIdx].purpose = RoomPurpose::Bedroom;
                    hasBed = true;
                } else if (!hasBath) {
                    rooms[rIdx].purpose = RoomPurpose::Bathroom;
                    hasBath = true;
                } else {
                    rooms[rIdx].purpose = (variant & 1) ? RoomPurpose::Office : RoomPurpose::Storage;
                }
            }
        }
        break;
    }

    case BuildingArchetype::FarmRoadside: {
        if (floor == 0) {
            if (entryIdx >= 0) {
                rooms[entryIdx].purpose = (variant & 1) ? RoomPurpose::Kitchen : RoomPurpose::Living;
            }
            bool hasKitchen = (entryIdx >= 0 && rooms[entryIdx].purpose == RoomPurpose::Kitchen);
            bool hasBed = (plan.floors > 1);
            std::vector<int> rest = wingList;
            rest.insert(rest.end(), freeCore.begin(), freeCore.end());
            for (size_t i = 0; i < rest.size(); ++i) {
                int rIdx = rest[i];
                if (!hasKitchen) {
                    rooms[rIdx].purpose = RoomPurpose::Kitchen;
                    hasKitchen = true;
                } else if (!hasBed) {
                    rooms[rIdx].purpose = RoomPurpose::Bedroom;
                    hasBed = true;
                } else if (rooms[rIdx].inWing && plan.footprint == FootprintShape::SideExtension) {
                    rooms[rIdx].purpose = RoomPurpose::WorkshopBay;
                } else {
                    rooms[rIdx].purpose = (i % 2 == 0) ? RoomPurpose::Storage : RoomPurpose::Dining;
                }
            }
        } else {
            std::vector<int> allUp = freeCore;
            allUp.insert(allUp.end(), wingList.begin(), wingList.end());
            for (size_t i = 0; i < allUp.size(); ++i) {
                rooms[allUp[i]].purpose = (i == 0) ? RoomPurpose::Bedroom :
                                          (i == 1 ? RoomPurpose::Storage : RoomPurpose::Bathroom);
            }
        }
        break;
    }

    case BuildingArchetype::ShopCafe: {
        if (floor == 0) {
            if (entryIdx >= 0) rooms[entryIdx].purpose = RoomPurpose::ShopFloor;
            bool hasKitchen = false;
            bool hasBack = false;
            std::vector<int> rest = freeCore;
            rest.insert(rest.end(), wingList.begin(), wingList.end());
            for (int rIdx : rest) {
                if (rooms[rIdx].inWing && plan.footprint == FootprintShape::RecessedPorch) {
                    rooms[rIdx].purpose = RoomPurpose::Dining;
                } else if (!hasKitchen) {
                    rooms[rIdx].purpose = RoomPurpose::Kitchen;
                    hasKitchen = true;
                } else if (!hasBack) {
                    rooms[rIdx].purpose = RoomPurpose::Backroom;
                    hasBack = true;
                } else {
                    rooms[rIdx].purpose = (variant & 1) ? RoomPurpose::Storage : RoomPurpose::Bathroom;
                }
            }
        } else {
            std::vector<int> allUp = freeCore;
            allUp.insert(allUp.end(), wingList.begin(), wingList.end());
            for (size_t i = 0; i < allUp.size(); ++i) {
                rooms[allUp[i]].purpose = (i == 0) ? ((variant & 1) ? RoomPurpose::Bedroom : RoomPurpose::Office)
                                                   : ((i == 1) ? RoomPurpose::Living : RoomPurpose::Bathroom);
            }
        }
        break;
    }

    case BuildingArchetype::ApartmentOffice: {
        if (floor == 0) {
            if (entryIdx >= 0) {
                rooms[entryIdx].purpose = (freeCore.size() + wingList.size() >= 2) ? RoomPurpose::Foyer : RoomPurpose::Office;
            }
            std::vector<int> rest = freeCore;
            rest.insert(rest.end(), wingList.begin(), wingList.end());
            for (size_t i = 0; i < rest.size(); ++i) {
                rooms[rest[i]].purpose = (i == 0) ? RoomPurpose::Office :
                                         (i == 1 ? ((variant & 1) ? RoomPurpose::Backroom : RoomPurpose::Office)
                                                 : RoomPurpose::Storage);
            }
        } else if (floor + 1 < plan.floors) {
            std::vector<int> allMid = freeCore;
            allMid.insert(allMid.end(), wingList.begin(), wingList.end());
            for (size_t i = 0; i < allMid.size(); ++i) {
                rooms[allMid[i]].purpose = (i + 1 == allMid.size() && allMid.size() >= 3)
                    ? RoomPurpose::Bathroom : RoomPurpose::Office;
            }
        } else {
            // Top floor apartment unit
            std::vector<int> allTop = freeCore;
            allTop.insert(allTop.end(), wingList.begin(), wingList.end());
            std::sort(allTop.begin(), allTop.end(), [&](int a, int b) {
                return rooms[a].rect.area() > rooms[b].rect.area();
            });
            for (size_t i = 0; i < allTop.size(); ++i) {
                rooms[allTop[i]].purpose = (i == 0) ? RoomPurpose::Bedroom :
                                           (i == 1 ? RoomPurpose::Living :
                                           (i == 2 ? RoomPurpose::Kitchen : RoomPurpose::Bathroom));
            }
        }
        break;
    }

    case BuildingArchetype::WorkshopGarage: {
        if (floor == 0) {
            if (entryIdx >= 0) rooms[entryIdx].purpose = RoomPurpose::WorkshopBay;
            std::vector<int> rest = wingList;
            rest.insert(rest.end(), freeCore.begin(), freeCore.end());
            for (size_t i = 0; i < rest.size(); ++i) {
                int rIdx = rest[i];
                if (rooms[rIdx].inWing && rooms[rIdx].rect.area() >= 11.f) {
                    rooms[rIdx].purpose = RoomPurpose::Garage;
                } else if (i == 0) {
                    rooms[rIdx].purpose = (variant & 1) ? RoomPurpose::Office : RoomPurpose::Storage;
                } else {
                    rooms[rIdx].purpose = RoomPurpose::Backroom;
                }
            }
        } else {
            std::vector<int> allUp = freeCore;
            allUp.insert(allUp.end(), wingList.begin(), wingList.end());
            for (size_t i = 0; i < allUp.size(); ++i) {
                rooms[allUp[i]].purpose = (i == 0) ? RoomPurpose::Office : RoomPurpose::Storage;
            }
        }
        break;
    }

    case BuildingArchetype::WarehouseDepot: {
        if (floor == 0) {
            if (entryIdx >= 0) rooms[entryIdx].purpose = RoomPurpose::WarehouseBay;
            std::vector<int> rest = freeCore;
            rest.insert(rest.end(), wingList.begin(), wingList.end());
            for (size_t i = 0; i < rest.size(); ++i) {
                rooms[rest[i]].purpose = (i == 0) ? RoomPurpose::Office :
                                         (i == 1 ? RoomPurpose::Storage : RoomPurpose::Backroom);
            }
        } else {
            std::vector<int> allUp = freeCore;
            allUp.insert(allUp.end(), wingList.begin(), wingList.end());
            for (size_t i = 0; i < allUp.size(); ++i) {
                rooms[allUp[i]].purpose = (i == 0) ? ((variant & 1) ? RoomPurpose::Storage : RoomPurpose::WarehouseBay)
                                                   : RoomPurpose::Office;
            }
        }
        break;
    }
    }
}

inline BuildingPlan buildPlan(const NetworkLot& lot, bool living=false) {
    BuildingPlan plan{};
    plan.living=living;
    plan.floors = std::clamp(lot.floors, 1u, 3u);
    if(living&&isResidentialArchetype(lot.archetype)){
        auto& h=plan.household;
        h.residents=1+archDraw(lot.seed,140)%(plan.floors>1?4u:2u);
        h.bedrooms=(h.residents+1)/2;
        h.worksAtHome=(archDraw(lot.seed,141)%3)==0;
        h.separateDining=lot.half.x>4.4f&&h.residents>2;
    }
    choosePalettes(lot, plan);
    chooseRoof(lot, plan);

    // 1. Seeded outer proportions by archetype
    float wLo = .84f, wHi = .96f, dLo = .84f, dHi = .97f, apronW = 1.60f;
    switch (lot.archetype) {
    case BuildingArchetype::HillsideDwelling: wLo = .85f; wHi = .96f; dLo = .88f; dHi = .98f; apronW = 1.65f; break;
    case BuildingArchetype::DetachedHouse:    wLo = .80f; wHi = .94f; dLo = .82f; dHi = .96f; apronW = 1.44f; break;
    case BuildingArchetype::TwoStoryHouse:    wLo = .83f; wHi = .96f; dLo = .88f; dHi = .99f; apronW = 1.32f; break;
    case BuildingArchetype::ShopCafe:         wLo = .88f; wHi = .98f; dLo = .85f; dHi = .96f; apronW = 2.15f; break;
    case BuildingArchetype::ApartmentOffice:  wLo = .90f; wHi = .99f; dLo = .90f; dHi = .99f; apronW = 1.80f; break;
    case BuildingArchetype::WorkshopGarage:   wLo = .86f; wHi = .98f; dLo = .80f; dHi = .94f; apronW = 1.98f; break;
    case BuildingArchetype::WarehouseDepot:   wLo = .91f; wHi = .99f; dLo = .88f; dHi = .98f; apronW = 2.45f; break;
    case BuildingArchetype::FarmRoadside:     wLo = .81f; wHi = .95f; dLo = .86f; dHi = .98f; apronW = 1.56f; break;
    }
    apronW = std::min(apronW, std::max(1.22f, lot.half.x - .60f));

    const float wScale = archRange(lot.seed, 0, wLo, wHi);
    const float dScale = archRange(lot.seed, 1, dLo, dHi);
    const float halfW = std::max(2.60f, lot.half.x * wScale - kWall);
    const float maxShift = std::max(0.f, std::min(.38f, (lot.half.x - kWall) - halfW));
    float shiftX = maxShift > .02f ? archRange(lot.seed, 2, -maxShift, maxShift) : 0.f;

    float envX0 = -halfW + shiftX;
    float envX1 = halfW + shiftX;
    if (envX0 > -2.20f) { const float d = envX0 + 2.20f; envX0 -= d; envX1 -= d; }
    if (envX1 < 2.20f)  { const float d = 2.20f - envX1; envX0 += d; envX1 += d; }
    envX0 = std::max(envX0, -lot.half.x + kWall);
    envX1 = std::min(envX1, lot.half.x - kWall);

    const float envZ0 = -lot.half.z + kWall;
    const float minDepth = plan.floors >= 2 ? (living?7.04f:6.26f) : 5.10f;
    const float rawZ1 = lot.half.z * dScale - kWall;
    const float envZ1 = std::min(lot.half.z - kWall, std::max(envZ0 + minDepth, rawZ1));

    plan.envelope = {envX0, envX1, envZ0, envZ1};
    plan.apron = {-apronW, apronW, -lot.half.z - kApronFront, envZ0};

    // 2. Stairwell side & Z position
    plan.stairOnRight = (archDraw(lot.seed, 3) & 1u) != 0;
    plan.wingOnLeft = plan.stairOnRight;
    if (plan.floors == 1) {
        plan.wingOnLeft = (archDraw(lot.seed, 4) & 1u) != 0;
    }

    const float totalW = envX1 - envX0;
    const float totalD = envZ1 - envZ0;
    const float minCoreW = (plan.floors >= 3) ? (living?6.15f:5.25f) : (plan.floors == 2 ? (living?4.92f:4.35f) : 3.95f);
    const float minWingW = 2.25f;
    const bool canHaveWing = (totalW >= minCoreW + minWingW + .10f) && (totalD >= 5.60f);

    // 3. Footprint shape selection weighted by archetype
    FootprintShape desired = FootprintShape::Rectangular;
    if (canHaveWing) {
        const unsigned pick = archDraw(lot.seed, 5) % 10;
        switch (lot.archetype) {
        case BuildingArchetype::HillsideDwelling:
        case BuildingArchetype::DetachedHouse:
        case BuildingArchetype::TwoStoryHouse:
        case BuildingArchetype::FarmRoadside:
            if (pick < 2) desired = FootprintShape::Rectangular;
            else if (pick < 5) desired = plan.wingOnLeft ? FootprintShape::LWingLeft : FootprintShape::LWingRight;
            else if (pick < 7) desired = FootprintShape::RecessedPorch;
            else if (pick < 9) desired = FootprintShape::SideExtension;
            else desired = FootprintShape::CourtyardNotch;
            break;
        case BuildingArchetype::ShopCafe:
            if (pick < 3) desired = FootprintShape::Rectangular;
            else if (pick < 6) desired = FootprintShape::RecessedPorch;
            else if (pick < 8) desired = plan.wingOnLeft ? FootprintShape::LWingLeft : FootprintShape::LWingRight;
            else if (pick == 8) desired = FootprintShape::SideExtension;
            else desired = FootprintShape::CourtyardNotch;
            break;
        case BuildingArchetype::ApartmentOffice:
            if (pick < 3) desired = FootprintShape::Rectangular;
            else if (pick < 6) desired = FootprintShape::CourtyardNotch;
            else if (pick < 9) desired = plan.wingOnLeft ? FootprintShape::LWingLeft : FootprintShape::LWingRight;
            else desired = FootprintShape::SideExtension;
            break;
        case BuildingArchetype::WorkshopGarage:
        case BuildingArchetype::WarehouseDepot:
            if (pick < 3) desired = FootprintShape::Rectangular;
            else if (pick < 6) desired = FootprintShape::SideExtension;
            else if (pick < 9) desired = plan.wingOnLeft ? FootprintShape::LWingLeft : FootprintShape::LWingRight;
            else desired = FootprintShape::CourtyardNotch;
            break;
        }
    }

    plan.footprint = desired;
    if (desired == FootprintShape::Rectangular) {
        plan.hasWing = false;
        plan.wingFloors = 0;
        plan.core = plan.envelope;
    } else {
        plan.hasWing = true;
        const float maxWingW = std::min(totalW * .42f, totalW - minCoreW);
        float wingW = archRange(lot.seed, 6, minWingW, std::max(minWingW, maxWingW));
        if (plan.wingOnLeft) {
            float seamX = envX0 + wingW;
            if (seamX > -1.32f) {
                seamX = -1.32f;
                wingW = seamX - envX0;
            }
            if (wingW < minWingW - .05f || envX1 - seamX < minCoreW - .05f) {
                plan.footprint = FootprintShape::Rectangular;
                plan.hasWing = false;
                plan.core = plan.envelope;
            } else {
                plan.core = {seamX, envX1, envZ0, envZ1};
                plan.wing.x0 = envX0;
                plan.wing.x1 = seamX;
            }
        } else {
            float seamX = envX1 - wingW;
            if (seamX < 1.32f) {
                seamX = 1.32f;
                wingW = envX1 - seamX;
            }
            if (wingW < minWingW - .05f || seamX - envX0 < minCoreW - .05f) {
                plan.footprint = FootprintShape::Rectangular;
                plan.hasWing = false;
                plan.core = plan.envelope;
            } else {
                plan.core = {envX0, seamX, envZ0, envZ1};
                plan.wing.x0 = seamX;
                plan.wing.x1 = envX1;
            }
        }
    }

    if (plan.hasWing) {
        plan.wingFloors = (plan.footprint == FootprintShape::SideExtension) ? 1u : plan.floors;
        switch (plan.footprint) {
        case FootprintShape::LWingLeft:
        case FootprintShape::LWingRight: {
            const bool frontWing = (archDraw(lot.seed, 7) & 1u) == 0;
            const float wingD = std::max(3.45f, totalD * archRange(lot.seed, 8, .55f, .68f));
            if (frontWing) {
                plan.wing.z0 = envZ0;
                plan.wing.z1 = std::min(envZ1 - 1.35f, envZ0 + wingD);
            } else {
                plan.wing.z1 = envZ1;
                plan.wing.z0 = std::max(envZ0 + 1.35f, envZ1 - wingD);
            }
            break;
        }
        case FootprintShape::RecessedPorch: {
            const float porchD = std::clamp(totalD * archRange(lot.seed, 8, .24f, .32f), 1.60f,
                                            std::max(1.60f, totalD - 3.60f));
            plan.wing.z0 = envZ0 + porchD;
            plan.wing.z1 = envZ1;
            plan.porch = {plan.wing.x0, plan.wing.x1, envZ0, plan.wing.z0};
            break;
        }
        case FootprintShape::SideExtension: {
            const float fInset = archRange(lot.seed, 8, .45f, 1.30f);
            const float bInset = archRange(lot.seed, 9, .0f, .85f);
            plan.wing.z0 = envZ0 + fInset;
            plan.wing.z1 = envZ1 - bInset;
            if (plan.wing.depth() < 3.55f) {
                plan.wing.z0 = envZ0 + .55f;
                plan.wing.z1 = std::min(envZ1, plan.wing.z0 + 3.85f);
            }
            break;
        }
        case FootprintShape::CourtyardNotch: {
            const float fInset = archRange(lot.seed, 8, .90f, 1.35f);
            const float bInset = archRange(lot.seed, 9, .90f, 1.35f);
            plan.wing.z0 = envZ0 + fInset;
            plan.wing.z1 = envZ1 - bInset;
            if (plan.wing.depth() < 3.45f) {
                const float mid = (envZ0 + envZ1) * .5f;
                plan.wing.z0 = mid - 1.75f;
                plan.wing.z1 = mid + 1.75f;
            }
            break;
        }
        case FootprintShape::Rectangular:
            break;
        }
    }

    // 4. Stairwell center Z
    if (plan.floors >= 2) {
        const float landing = living?1.10f:.88f;
        const float loZ = plan.core.z0 + landing + kStairHalfRun;
        const float hiZ = plan.core.z1 - landing - kStairHalfRun;
        plan.stairCenterZ = (hiZ > loZ) ? archRange(lot.seed, 10, loZ, hiZ)
                                        : (plan.core.z0 + plan.core.z1) * .5f;
    }

    // 5. Spatial room subdivision per floor
    const auto addRoom = [&](unsigned f, PlanRect r, bool inWing, bool isEntry, bool hasStair) -> int {
        const int idx = static_cast<int>(plan.rooms.size());
        plan.rooms.push_back({idx, f, r, RoomPurpose::Living, inWing, isEntry, hasStair});
        return idx;
    };

    for (unsigned f = 0; f < plan.floors; ++f) {
        std::vector<int> floorRooms;
        const PlanRect c = plan.core;
        const PlanRect stairBand = plan.stairClearZone(f);
        const bool hasStair = (plan.floors >= 2);
        unsigned topoPick = archDraw(lot.seed, 30 + f * 5);
        if(plan.household.residents){
            if(f&&plan.household.bedrooms>1)topoPick=0; // individual doors off the landing
            if(!f&&plan.household.worksAtHome)topoPick=3; // side suite
            if(!f&&plan.floors==1)topoPick=1; // preserve two rear rooms when possible
        }

        if (f == 0) {
            // Ground floor: preserve unobstructed entry hall around x=0, front door swing,
            // center aisle (0.10, 0), and direct walk from threshold to flight 0 base.
            float freeX0 = c.x0;
            float freeX1 = c.x1;
            if (hasStair) {
                if (plan.stairOnRight) freeX1 = stairBand.x0;
                else freeX0 = stairBand.x1;
            }

            // Can we carve a side suite on the non-stair side of x=0?
            const float sideAvail = plan.stairOnRight ? (-1.22f - c.x0) : (c.x1 - 1.22f);
            const bool industrial = (lot.archetype == BuildingArchetype::WorkshopGarage ||
                                     lot.archetype == BuildingArchetype::WarehouseDepot);

            if (industrial) {
                // Industrial floor: generous working bay + corner office / tool crib (if wide/deep enough)
                const float cribW = std::clamp((freeX1 - freeX0) * .38f, 2.25f, 3.10f);
                const float cribD = std::clamp(c.depth() * .38f, 2.25f, 3.10f);
                const bool canCrib = (freeX1 - freeX0 >= cribW + 2.35f) && (c.z1 - .85f >= cribD);
                if (canCrib && (topoPick % 4 != 0)) {
                    const float zSplit = c.z1 - cribD;
                    if (plan.stairOnRight) {
                        // Crib in rear-left corner [c.x0, c.x0 + cribW] x [zSplit, c.z1]
                        // Split remaining into front-left bay extension or unified L? To keep rooms convex rectangles:
                        // Front Hall/Bay: [c.x0, c.x1] x [c.z0, zSplit]
                        // Rear Main Bay: [c.x0 + cribW, c.x1] x [zSplit, c.z1] (openly merged or wide portal!)
                        // Wait: keeping the main bay full depth on the right and side strip split on the left is 2 clean rectangles!
                        const float xSplit = std::min(-1.22f, c.x0 + cribW);
                        if (xSplit - c.x0 >= 2.15f) {
                            const int mainBay = addRoom(0, {xSplit, c.x1, c.z0, c.z1}, false, true, hasStair);
                            floorRooms.push_back(mainBay);
                            if (zSplit - c.z0 >= 2.25f && (topoPick & 1u)) {
                                const int frontSide = addRoom(0, {c.x0, xSplit, c.z0, zSplit}, false, false, false);
                                const int rearCrib = addRoom(0, {c.x0, xSplit, zSplit, c.z1}, false, false, false);
                                floorRooms.push_back(frontSide);
                                floorRooms.push_back(rearCrib);
                                plan.partitions.push_back({false, xSplit, c.z0, zSplit, 0, frontSide, mainBay,
                                                           true, (c.z0 + zSplit) * .5f, 1.32f, kIntDoorHead, false, false});
                                plan.partitions.push_back({false, xSplit, zSplit, c.z1, 0, rearCrib, mainBay,
                                                           true, (zSplit + c.z1) * .5f, kIntDoorOpening, kIntDoorHead, false, true});
                                plan.partitions.push_back({true, zSplit, c.x0, xSplit, 0, frontSide, rearCrib,
                                                           false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                            } else {
                                const int sideCrib = addRoom(0, {c.x0, xSplit, c.z0, c.z1}, false, false, false);
                                floorRooms.push_back(sideCrib);
                                plan.partitions.push_back({false, xSplit, c.z0, c.z1, 0, sideCrib, mainBay,
                                                           true, (c.z0 + c.z1) * .5f, 1.34f, kIntDoorHead, false, true});
                            }
                        } else {
                            floorRooms.push_back(addRoom(0, c, false, true, hasStair));
                        }
                    } else {
                        const float xSplit = std::max(1.22f, c.x1 - cribW);
                        if (c.x1 - xSplit >= 2.15f) {
                            const int mainBay = addRoom(0, {c.x0, xSplit, c.z0, c.z1}, false, true, hasStair);
                            floorRooms.push_back(mainBay);
                            if (zSplit - c.z0 >= 2.25f && (topoPick & 1u)) {
                                const int frontSide = addRoom(0, {xSplit, c.x1, c.z0, zSplit}, false, false, false);
                                const int rearCrib = addRoom(0, {xSplit, c.x1, zSplit, c.z1}, false, false, false);
                                floorRooms.push_back(frontSide);
                                floorRooms.push_back(rearCrib);
                                plan.partitions.push_back({false, xSplit, c.z0, zSplit, 0, mainBay, frontSide,
                                                           true, (c.z0 + zSplit) * .5f, 1.32f, kIntDoorHead, false, false});
                                plan.partitions.push_back({false, xSplit, zSplit, c.z1, 0, mainBay, rearCrib,
                                                           true, (zSplit + c.z1) * .5f, kIntDoorOpening, kIntDoorHead, false, true});
                                plan.partitions.push_back({true, zSplit, xSplit, c.x1, 0, frontSide, rearCrib,
                                                           false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                            } else {
                                const int sideCrib = addRoom(0, {xSplit, c.x1, c.z0, c.z1}, false, false, false);
                                floorRooms.push_back(sideCrib);
                                plan.partitions.push_back({false, xSplit, c.z0, c.z1, 0, mainBay, sideCrib,
                                                           true, (c.z0 + c.z1) * .5f, 1.34f, kIntDoorHead, false, true});
                            }
                        } else {
                            floorRooms.push_back(addRoom(0, c, false, true, hasStair));
                        }
                    }
                } else {
                    floorRooms.push_back(addRoom(0, c, false, true, hasStair));
                }
            } else if (sideAvail >= 2.22f && (topoPick % 3 == 0)) {
                // Mode A: Side suite (1 or 2 rooms) + Main Hall (with optional rear room behind z >= 0.85)
                const float sThick = std::clamp(sideAvail, 2.20f, std::min(sideAvail, 3.05f));
                const float xSplit = plan.stairOnRight ? (c.x0 + sThick) : (c.x1 - sThick);
                const PlanRect sideRect = plan.stairOnRight ? PlanRect{c.x0, xSplit, c.z0, c.z1}
                                                            : PlanRect{xSplit, c.x1, c.z0, c.z1};
                const PlanRect hallRect = plan.stairOnRight ? PlanRect{xSplit, c.x1, c.z0, c.z1}
                                                            : PlanRect{c.x0, xSplit, c.z0, c.z1};
                const int hallIdx = addRoom(0, hallRect, false, true, hasStair);
                floorRooms.push_back(hallIdx);

                if (c.depth() >= 5.20f) {
                    const float zMid = archRange(lot.seed, 31, c.z0 + 2.35f, c.z1 - 2.35f);
                    const int sideFront = addRoom(0, {sideRect.x0, sideRect.x1, c.z0, zMid}, false, false, false);
                    const int sideRear  = addRoom(0, {sideRect.x0, sideRect.x1, zMid, c.z1}, false, false, false);
                    floorRooms.push_back(sideFront);
                    floorRooms.push_back(sideRear);

                    const int negF = plan.stairOnRight ? sideFront : hallIdx;
                    const int posF = plan.stairOnRight ? hallIdx : sideFront;
                    const int negR = plan.stairOnRight ? sideRear : hallIdx;
                    const int posR = plan.stairOnRight ? hallIdx : sideRear;
                    plan.partitions.push_back({false, xSplit, c.z0, zMid, 0, negF, posF,
                                               true, (c.z0 + zMid) * .5f, kIntDoorOpening, kIntDoorHead, false, false});
                    plan.partitions.push_back({false, xSplit, zMid, c.z1, 0, negR, posR,
                                               true, (zMid + c.z1) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                    plan.partitions.push_back({true, zMid, sideRect.x0, sideRect.x1, 0, sideFront, sideRear,
                                               false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                } else {
                    const int sideOnly = addRoom(0, sideRect, false, false, false);
                    floorRooms.push_back(sideOnly);
                    const int neg = plan.stairOnRight ? sideOnly : hallIdx;
                    const int pos = plan.stairOnRight ? hallIdx : sideOnly;
                    plan.partitions.push_back({false, xSplit, c.z0, c.z1, 0, neg, pos,
                                               true, (c.z0 + c.z1) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                }
            } else {
                // Mode B: Front Entry/Shop/Living Hall + 1 or 2 Rear Rooms (keeping stair band open when hasStair)
                const float minZSplit = std::max(.68f, c.z0 + 2.55f);
                const float maxZSplit = c.z1 - 2.25f;
                if (maxZSplit > minZSplit && (freeX1 - freeX0) >= 2.30f) {
                    const float zSplit = archRange(lot.seed, 31, minZSplit, maxZSplit);
                    int stairHallIdx = -1;
                    PlanRect frontRect{c.x0, c.x1, c.z0, zSplit};
                    if (hasStair) {
                        // Keep full-depth Stair Corridor open on stair side, and front room adjacent or unified
                        frontRect = {freeX0, freeX1, c.z0, zSplit};
                        stairHallIdx = addRoom(0, stairBand, false, false, true);
                        floorRooms.push_back(stairHallIdx);
                    }
                    const int frontIdx = addRoom(0, frontRect, false, true, !hasStair);
                    floorRooms.push_back(frontIdx);

                    // Notice between frontRect and stairBand [c.z0..zSplit], leave completely open (no partition)
                    // so threshold -> flight 0 base is a wide open foyer!
                    if (hasStair) {
                        // Connect frontIdx <-> stairHallIdx conceptually via wide open portal (no wall emitted on [c.z0..zSplit])
                    }

                    const float rearW = freeX1 - freeX0;
                    if (rearW >= 4.65f && (topoPick & 1u)) {
                        const float xMid = archRange(lot.seed, 32, freeX0 + 2.20f, freeX1 - 2.20f);
                        const int rearL = addRoom(0, {freeX0, xMid, zSplit, c.z1}, false, false, false);
                        const int rearR = addRoom(0, {xMid, freeX1, zSplit, c.z1}, false, false, false);
                        floorRooms.push_back(rearL);
                        floorRooms.push_back(rearR);

                        plan.partitions.push_back({true, zSplit, freeX0, xMid, 0, frontIdx, rearL,
                                                   true, (freeX0 + xMid) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                        plan.partitions.push_back({true, zSplit, xMid, freeX1, 0, frontIdx, rearR,
                                                   true, (xMid + freeX1) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                        plan.partitions.push_back({false, xMid, zSplit, c.z1, 0, rearL, rearR,
                                                   false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                        if (hasStair) {
                            if (plan.stairOnRight) {
                                plan.partitions.push_back({false, freeX1, zSplit, c.z1, 0, rearR, stairHallIdx,
                                                           false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                            } else {
                                plan.partitions.push_back({false, freeX0, zSplit, c.z1, 0, stairHallIdx, rearL,
                                                           false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                            }
                        }
                    } else {
                        const int rearOnly = addRoom(0, {freeX0, freeX1, zSplit, c.z1}, false, false, false);
                        floorRooms.push_back(rearOnly);
                        plan.partitions.push_back({true, zSplit, freeX0, freeX1, 0, frontIdx, rearOnly,
                                                   true, (freeX0 + freeX1) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                        if (hasStair) {
                            if (plan.stairOnRight) {
                                plan.partitions.push_back({false, freeX1, zSplit, c.z1, 0, rearOnly, stairHallIdx,
                                                           false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                            } else {
                                plan.partitions.push_back({false, freeX0, zSplit, c.z1, 0, stairHallIdx, rearOnly,
                                                           false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                            }
                        }
                    }
                } else {
                    floorRooms.push_back(addRoom(0, c, false, true, hasStair));
                }
            }
        } else {
            // Upper floor (f >= 1): Stair Landing Corridor + 2..3 subdivided Core Rooms
            const int corrIdx = addRoom(f, stairBand, false, false, true);
            floorRooms.push_back(corrIdx);

            const float freeX0 = plan.stairOnRight ? c.x0 : stairBand.x1;
            const float freeX1 = plan.stairOnRight ? stairBand.x0 : c.x1;
            const float freeW = freeX1 - freeX0;
            const float corrWallX = plan.stairOnRight ? freeX1 : freeX0;

            if (freeW >= 2.15f) {
                if (c.depth() >= 7.15f && (topoPick % 3 == 0)) {
                    // 3 rooms along Z opening onto the upstairs corridor
                    const float z1 = archRange(lot.seed, 33 + f, c.z0 + 2.25f, c.z0 + 2.75f);
                    const float z2 = archRange(lot.seed, 34 + f, c.z1 - 2.75f, c.z1 - 2.25f);
                    if (z2 - z1 >= 2.15f) {
                        const int r0 = addRoom(f, {freeX0, freeX1, c.z0, z1}, false, false, false);
                        const int r1 = addRoom(f, {freeX0, freeX1, z1, z2}, false, false, false);
                        const int r2 = addRoom(f, {freeX0, freeX1, z2, c.z1}, false, false, false);
                        floorRooms.insert(floorRooms.end(), {r0, r1, r2});

                        auto emitCorrWall = [&](float za, float zb, int rm) {
                            const int neg = plan.stairOnRight ? rm : corrIdx;
                            const int pos = plan.stairOnRight ? corrIdx : rm;
                            plan.partitions.push_back({false, corrWallX, za, zb, f, neg, pos,
                                                       true, (za + zb) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                        };
                        emitCorrWall(c.z0, z1, r0);
                        emitCorrWall(z1, z2, r1);
                        emitCorrWall(z2, c.z1, r2);
                        plan.partitions.push_back({true, z1, freeX0, freeX1, f, r0, r1, false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                        plan.partitions.push_back({true, z2, freeX0, freeX1, f, r1, r2, false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                    } else {
                        const float zMid = (c.z0 + c.z1) * .5f;
                        const int r0 = addRoom(f, {freeX0, freeX1, c.z0, zMid}, false, false, false);
                        const int r1 = addRoom(f, {freeX0, freeX1, zMid, c.z1}, false, false, false);
                        floorRooms.insert(floorRooms.end(), {r0, r1});
                        const int neg0 = plan.stairOnRight ? r0 : corrIdx, pos0 = plan.stairOnRight ? corrIdx : r0;
                        const int neg1 = plan.stairOnRight ? r1 : corrIdx, pos1 = plan.stairOnRight ? corrIdx : r1;
                        plan.partitions.push_back({false, corrWallX, c.z0, zMid, f, neg0, pos0, true, (c.z0 + zMid) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                        plan.partitions.push_back({false, corrWallX, zMid, c.z1, f, neg1, pos1, true, (zMid + c.z1) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                        plan.partitions.push_back({true, zMid, freeX0, freeX1, f, r0, r1, false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                    }
                } else if (freeW >= 4.65f && c.depth() >= 5.20f && (topoPick % 3 == 1)) {
                    // T-split: 1 wide front room + 2 side-by-side rear rooms
                    const float zMid = archRange(lot.seed, 33 + f, c.z0 + 2.35f, c.z1 - 2.35f);
                    const float xMid = archRange(lot.seed, 34 + f, freeX0 + 2.20f, freeX1 - 2.20f);
                    const int rFront = addRoom(f, {freeX0, freeX1, c.z0, zMid}, false, false, false);
                    const int rRearL = addRoom(f, {freeX0, xMid, zMid, c.z1}, false, false, false);
                    const int rRearR = addRoom(f, {xMid, freeX1, zMid, c.z1}, false, false, false);
                    floorRooms.insert(floorRooms.end(), {rFront, rRearL, rRearR});

                    const int innerRear = plan.stairOnRight ? rRearR : rRearL;
                    const int outerRear = plan.stairOnRight ? rRearL : rRearR;
                    const float outerX0 = plan.stairOnRight ? freeX0 : xMid;
                    const float outerX1 = plan.stairOnRight ? xMid : freeX1;
                    const float innerX0 = plan.stairOnRight ? xMid : freeX0;
                    const float innerX1 = plan.stairOnRight ? freeX1 : xMid;

                    const int negF = plan.stairOnRight ? rFront : corrIdx, posF = plan.stairOnRight ? corrIdx : rFront;
                    const int negR = plan.stairOnRight ? innerRear : corrIdx, posR = plan.stairOnRight ? corrIdx : innerRear;
                    plan.partitions.push_back({false, corrWallX, c.z0, zMid, f, negF, posF,
                                               true, (c.z0 + zMid) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                    plan.partitions.push_back({false, corrWallX, zMid, c.z1, f, negR, posR,
                                               true, (zMid + c.z1) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                    // Outer rear room connects through front wide room
                    plan.partitions.push_back({true, zMid, outerX0, outerX1, f, rFront, outerRear,
                                               true, (outerX0 + outerX1) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                    plan.partitions.push_back({true, zMid, innerX0, innerX1, f, rFront, innerRear,
                                               false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                    plan.partitions.push_back({false, xMid, zMid, c.z1, f, rRearL, rRearR,
                                               false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                } else {
                    // 2 balanced rooms split along Z
                    const float zMid = archRange(lot.seed, 33 + f, c.z0 + 2.30f, c.z1 - 2.30f);
                    const int r0 = addRoom(f, {freeX0, freeX1, c.z0, zMid}, false, false, false);
                    const int r1 = addRoom(f, {freeX0, freeX1, zMid, c.z1}, false, false, false);
                    floorRooms.insert(floorRooms.end(), {r0, r1});

                    const int neg0 = plan.stairOnRight ? r0 : corrIdx, pos0 = plan.stairOnRight ? corrIdx : r0;
                    const int neg1 = plan.stairOnRight ? r1 : corrIdx, pos1 = plan.stairOnRight ? corrIdx : r1;
                    plan.partitions.push_back({false, corrWallX, c.z0, zMid, f, neg0, pos0,
                                               true, (c.z0 + zMid) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                    plan.partitions.push_back({false, corrWallX, zMid, c.z1, f, neg1, pos1,
                                               true, (zMid + c.z1) * .5f, kIntDoorOpening, kIntDoorHead, true, false});
                    plan.partitions.push_back({true, zMid, freeX0, freeX1, f, r0, r1,
                                               false, 0.f, kIntDoorOpening, kIntDoorHead, false, false});
                }
            }
        }

        // 6. Subdivide Wing on floor f (if active) and connect seamlessly across seamX
        if (plan.wingActiveOnFloor(f)) {
            const PlanRect w = plan.wing;
            const float seamX = plan.wingOnLeft ? w.x1 : w.x0;
            std::vector<int> wingRooms;
            if (w.depth() >= 5.20f && (archDraw(lot.seed, 36 + f) & 1u)) {
                const float wzMid = archRange(lot.seed, 37 + f, w.z0 + 2.35f, w.z1 - 2.35f);
                const int w0 = addRoom(f, {w.x0, w.x1, w.z0, wzMid}, true, false, false);
                const int w1 = addRoom(f, {w.x0, w.x1, wzMid, w.z1}, true, false, false);
                wingRooms = {w0, w1};
                floorRooms.insert(floorRooms.end(), {w0, w1});
                // Always connect the two wing rooms along wzMid so both remain reachable even if cSplitZ bisects one
                plan.partitions.push_back({true, wzMid, w.x0, w.x1, f, w0, w1,
                                           true, (w.x0 + w.x1) * .5f, kIntDoorOpening, kIntDoorHead, false, false});
            } else {
                const int wOnly = addRoom(f, w, true, false, false);
                wingRooms = {wOnly};
                floorRooms.push_back(wOnly);
            }

            // Build seam partitions along seamX against every touching Core room on floor f
            for (int wIdx : wingRooms) {
                const PlanRect& wr = plan.rooms[wIdx].rect;
                int bestOverlapIdx = -1;
                float bestLen = 0.f;
                struct SeamSeg { int coreRoom; float z0, z1; };
                std::vector<SeamSeg> touches;
                for (int rIdx : floorRooms) {
                    if (plan.rooms[rIdx].inWing) continue;
                    const PlanRect& cr = plan.rooms[rIdx].rect;
                    const bool touchesSeam = plan.wingOnLeft ? (std::abs(cr.x0 - seamX) < .03f)
                                                             : (std::abs(cr.x1 - seamX) < .03f);
                    if (!touchesSeam) continue;
                    const float oz0 = std::max(wr.z0, cr.z0);
                    const float oz1 = std::min(wr.z1, cr.z1);
                    if (oz1 - oz0 > .02f) {
                        if (oz1 - oz0 > bestLen) {
                            bestLen = oz1 - oz0;
                            bestOverlapIdx = static_cast<int>(touches.size());
                        }
                        touches.push_back({rIdx, oz0, oz1});
                    }
                }
                for (int ti = 0; ti < static_cast<int>(touches.size()); ++ti) {
                    const auto& seg = touches[ti];
                    const bool openHere = (ti == bestOverlapIdx) && (seg.z1 - seg.z0 >= 1.56f);
                    const int neg = plan.wingOnLeft ? wIdx : seg.coreRoom;
                    const int pos = plan.wingOnLeft ? seg.coreRoom : wIdx;
                    plan.partitions.push_back({false, seamX, seg.z0, seg.z1, f, neg, pos,
                                               openHere, (seg.z0 + seg.z1) * .5f, kIntDoorOpening, kIntDoorHead,
                                               openHere && (f > 0), false});
                }
            }
        }

        assignFloorPurposes(lot, plan, f, floorRooms);
    }

    // 7. Refine interior door leaves: only keep physical Role::Door where room is private
    // AND both swing sides have >= 1.24 m perpendicular clearance and zero conflict with front door/stairs.
    for (auto& part : plan.partitions) {
        if (!part.hasDoorway) {
            part.hasDoorLeaf = false;
            continue;
        }
        const RoomPurpose pA = (part.roomNeg >= 0) ? plan.rooms[part.roomNeg].purpose : RoomPurpose::Foyer;
        const RoomPurpose pB = (part.roomPos >= 0) ? plan.rooms[part.roomPos].purpose : RoomPurpose::Foyer;
        if (!isPrivateRoomPurpose(pA) && !isPrivateRoomPurpose(pB)) {
            part.hasDoorLeaf = false;
            continue;
        }
        if (part.s1 - part.s0 < 1.66f) {
            part.hasDoorLeaf = false;
            continue;
        }
        // Check perpendicular room depths on both sides of the doorway
        const PlanRect& rNeg = plan.rooms[part.roomNeg].rect;
        const PlanRect& rPos = plan.rooms[part.roomPos].rect;
        const float clearNeg = part.alongX ? (part.coord - rNeg.z0) : (part.coord - rNeg.x0);
        const float clearPos = part.alongX ? (rPos.z1 - part.coord) : (rPos.x1 - part.coord);
        if (clearNeg < 1.32f || clearPos < 1.32f) {
            part.hasDoorLeaf = false;
            continue;
        }
        // Keep ground-floor entry door swing and stair landings 100% clear of interior door leaves
        if (part.floor == 0) {
            const float dx = part.alongX ? part.doorMid : part.coord;
            const float dz = part.alongX ? part.coord : part.doorMid;
            if (std::abs(dx) < 1.55f && dz < plan.core.z0 + 2.45f) {
                part.hasDoorLeaf = false;
                continue;
            }
        }
        if (plan.floors >= 2) {
            const PlanRect sb = plan.stairClearZone(part.floor);
            const float dx = part.alongX ? part.doorMid : part.coord;
            const float dz = part.alongX ? part.coord : part.doorMid;
            if (dx >= sb.x0 - 1.15f && dx <= sb.x1 + 1.15f && dz >= sb.z0 - .50f && dz <= sb.z1 + .50f) {
                part.hasDoorLeaf = false;
                continue;
            }
        }
    }

    // 8. Verify 100% BFS room connectivity across all floors; if any partition accidentally isolated a room,
    // open a doorway on its largest shared partition immediately so sealed rooms are structurally impossible.
    const int totalRooms = static_cast<int>(plan.rooms.size());
    if (totalRooms > 1) {
        auto computeReachable = [&]() {
            std::vector<bool> vis(totalRooms, false);
            std::queue<int> q;
            for (const auto& r : plan.rooms) {
                if (r.floor == 0 && r.isEntry) {
                    vis[r.index] = true;
                    q.push(r.index);
                }
            }
            while (!q.empty()) {
                const int u = q.front();
                q.pop();
                // Doorway edges
                for (const auto& pt : plan.partitions) {
                    if (!pt.hasDoorway) continue;
                    if (pt.roomNeg == u && pt.roomPos >= 0 && !vis[pt.roomPos]) {
                        vis[pt.roomPos] = true;
                        q.push(pt.roomPos);
                    } else if (pt.roomPos == u && pt.roomNeg >= 0 && !vis[pt.roomNeg]) {
                        vis[pt.roomNeg] = true;
                        q.push(pt.roomNeg);
                    }
                }
                // Open boundary (no partition emitted between touching same-floor rooms, e.g. front hall & ground stair band)
                for (const auto& other : plan.rooms) {
                    if (vis[other.index] || other.floor != plan.rooms[u].floor) continue;
                    const PlanRect& a = plan.rooms[u].rect;
                    const PlanRect& b = other.rect;
                    const bool shareX = (std::abs(a.x1 - b.x0) < .03f || std::abs(b.x1 - a.x0) < .03f);
                    const bool shareZ = (std::abs(a.z1 - b.z0) < .03f || std::abs(b.z1 - a.z0) < .03f);
                    const float ov = shareX ? (std::min(a.z1, b.z1) - std::max(a.z0, b.z0))
                                   : shareZ ? (std::min(a.x1, b.x1) - std::max(a.x0, b.x0)) : 0.f;
                    if (ov >= 1.15f) {
                        bool blockedBySolidPart = false;
                        for (const auto& pt : plan.partitions) {
                            if (pt.floor != other.floor) continue;
                            if ((pt.roomNeg == u && pt.roomPos == other.index) ||
                                (pt.roomPos == u && pt.roomNeg == other.index)) {
                                if (!pt.hasDoorway) blockedBySolidPart = true;
                            }
                        }
                        if (!blockedBySolidPart) {
                            vis[other.index] = true;
                            q.push(other.index);
                        }
                    }
                }
                // Stair transitions between consecutive floors
                if (plan.rooms[u].hasStair) {
                    for (const auto& other : plan.rooms) {
                        if (!vis[other.index] && other.hasStair &&
                            std::abs(static_cast<int>(other.floor) - static_cast<int>(plan.rooms[u].floor)) == 1) {
                            vis[other.index] = true;
                            q.push(other.index);
                        }
                    }
                }
            }
            return vis;
        };

        for (int guard = 0; guard < totalRooms; ++guard) {
            const auto vis = computeReachable();
            if (std::all_of(vis.begin(), vis.end(), [](bool v) { return v; })) break;
            int bestPart = -1;
            float bestSpan = 0.f;
            for (int pi = 0; pi < static_cast<int>(plan.partitions.size()); ++pi) {
                const auto& pt = plan.partitions[pi];
                if (pt.hasDoorway || pt.roomNeg < 0 || pt.roomPos < 0) continue;
                if (vis[pt.roomNeg] != vis[pt.roomPos] && (pt.s1 - pt.s0) > bestSpan) {
                    bestSpan = pt.s1 - pt.s0;
                    bestPart = pi;
                }
            }
            if (bestPart < 0) break;
            auto& pt = plan.partitions[bestPart];
            pt.hasDoorway = true;
            pt.doorMid = (pt.s0 + pt.s1) * .5f;
            pt.doorWidth = std::min(kIntDoorOpening, std::max(1.12f, (pt.s1 - pt.s0) - .24f));
            pt.hasDoorLeaf = false;
        }
    }

    return plan;
}

} // namespace cg::net::detail
