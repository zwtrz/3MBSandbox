#pragma once
#include "recipes.hpp"
#include <array>
#include <optional>

namespace cg {
inline constexpr Id carId=0xff00000000000001ull;

inline constexpr Id parkedVehiclePrefix = 0xfdull;
inline constexpr Id trafficVehiclePrefix = 0xfeull;

enum class VehicleClass : unsigned {
    Hatchback = 0,
    Sedan = 1,
    Wagon = 2,
    Coupe = 3,
    SUV = 4,
    Pickup = 5,
    Van = 6
};

enum class Drivetrain : unsigned {
    FWD = 0,
    RWD = 1,
    AWD = 2
};

constexpr const char* vehicleClassName(VehicleClass kind) noexcept {
    switch (kind) {
        case VehicleClass::Hatchback: return "Hatchback";
        case VehicleClass::Sedan:     return "Sedan";
        case VehicleClass::Wagon:     return "Wagon";
        case VehicleClass::Coupe:     return "Coupe";
        case VehicleClass::SUV:       return "SUV";
        case VehicleClass::Pickup:    return "Pickup";
        case VehicleClass::Van:       return "Van";
    }
    return "Sedan";
}

constexpr const char* drivetrainName(Drivetrain drive) noexcept {
    switch (drive) {
        case Drivetrain::FWD: return "FWD";
        case Drivetrain::RWD: return "RWD";
        case Drivetrain::AWD: return "AWD";
    }
    return "RWD";
}

struct VehicleRecipe {
    VehicleClass kind{VehicleClass::Sedan};
    Drivetrain drivetrain{Drivetrain::AWD};
    bool starterBaseline{};

    // Parametric morphology (shared body-construction grammar)
    float wheelbase{2.08f};
    float trackWidth{1.54f};
    float groundClearance{0.20f};
    float frontOverhang{0.53f};
    float rearOverhang{0.53f};
    Vec3 chassisHalf{0.88f, 0.235f, 1.57f};

    float hoodLength{0.82f};
    float hoodHeight{0.235f};
    float hoodSlope{0.085f};
    float cabinLength{1.26f};
    float cabinHeight{0.44f};
    float cabinCenterZ{-0.08f};
    float cabinTaper{0.82f};
    float windshieldAngle{0.58f};
    float rearWindowAngle{0.56f};
    float rearSectionLength{0.52f};
    float rearSectionHeight{0.22f};
    bool openCargoBed{};
    bool fullHeightRear{};
    float archFlare{0.038f};
    float bumperDepth{0.075f};
    unsigned grilleStyle{};
    unsigned rimStyle{};
    float roofCrown{.035f};
    bool hasRoofRack{};
    bool hasBedRails{};
    bool hasSideTrim{true};
    bool hasSpoilerOrVisor{};

    // Finish & condition
    Vec3 paint{0.38f, 0.72f, 0.85f};
    Vec3 secondaryPaint{0.22f, 0.25f, 0.29f};
    Vec3 trimTint{0.17f, 0.19f, 0.22f};
    Vec3 rimTint{0.76f, 0.80f, 0.84f};
    Vec3 interiorTint{0.24f, 0.25f, 0.28f};
    float factoryWear{};

    // Morphology-derived mechanical specification
    float mass{880.f};
    Vec3 comOffset{};
    std::array<Vec3, 4> wheelMounts{{
        {-0.77f, -0.02f,  1.04f},
        { 0.77f, -0.02f,  1.04f},
        {-0.77f, -0.02f, -1.04f},
        { 0.77f, -0.02f, -1.04f}
    }};
    float wheelRadius{0.31f};
    float wheelWidth{0.14f};
    float suspensionRest{0.53f};
    float springStiffness{21300.f};
    float springDamping{2350.f};
    float maxSuspensionLoad{11000.f};
    float engineForce{7000.f};
    float frontDriveShare{0.50f};
    float maxSpeed{27.f};
    float brakeDamping{2200.f};
    float rollingDrag{19.f};
    float steerLimitLow{0.49f};
    float steerLimitHigh{0.20f};
    float steerRate{2.3f};
    float corneringStiffness{2100.f};
    float tunedCorneringStiffness{2200.f};
    float tireGripScale{0.96f};
    float yawStabilityGain{850.f};
    float yawStabilityMax{450.f};

    // Cabin, exit & physical cargo anchors (vehicle-local space)
    unsigned cargoCapacity{1};
    std::array<Vec3, 4> cargoSlots{{
        {0.f, 0.43f, -1.04f},
        {0.f, 0.43f, -1.04f},
        {0.f, 0.43f, -1.04f},
        {0.f, 0.43f, -1.04f}
    }};
    Vec3 driverEyeOffset{-0.31f, 0.52f, 0.16f};
    Vec3 steeringWheelOffset{-0.31f, 0.37f, 0.53f};
    Vec3 leftExitOffset{-1.60f, 0.f, 0.08f};
    Vec3 rightExitOffset{1.60f, 0.f, 0.08f};
};

namespace veh_detail {

constexpr float kPi = 3.14159265f;
constexpr unsigned kFieldBase = 0x5600u;

inline float drawUnit(unsigned seed, Id id, recipe::Stream stream, unsigned field) noexcept {
    return static_cast<float>(recipe::draw(seed, id, stream, kFieldBase + field) & 0xffffffu) / 16777215.f;
}

inline float drawRange(unsigned seed, Id id, recipe::Stream stream, unsigned field, float lo, float hi) noexcept {
    return lo + (hi - lo) * drawUnit(seed, id, stream, field);
}

inline Quat quatMul(Quat a, Quat b) noexcept {
    const Vec3 av{a.x, a.y, a.z}, bv{b.x, b.y, b.z};
    const Vec3 v = av * b.w + bv * a.w + cross(av, bv);
    return {v.x, v.y, v.z, a.w * b.w - dot(av, bv)};
}

inline Quat pitchQuat(float radians) noexcept {
    return {std::sin(radians * 0.5f), 0.f, 0.f, std::cos(radians * 0.5f)};
}

inline Quat rollQuat(float radians) noexcept {
    return {0.f, 0.f, std::sin(radians * 0.5f), std::cos(radians * 0.5f)};
}

inline Quat quatFromYTo(Vec3 dir) noexcept {
    const Vec3 d = unit(dir);
    if (d.y > 0.9999f) return {0.f, 0.f, 0.f, 1.f};
    if (d.y < -0.9999f) return {1.f, 0.f, 0.f, 0.f};
    const Vec3 axis = cross({0.f, 1.f, 0.f}, d);
    const float w = 1.f + d.y;
    const float inv = 1.f / std::sqrt(dot(axis, axis) + w * w);
    return {axis.x * inv, axis.y * inv, axis.z * inv, w * inv};
}

inline Entity makePart(Pose parent, Vec3 offset, Vec3 half, Material mat, Vec3 tint,
                       Shape shape = Shape::Box, Quat local = {}) noexcept {
    Entity e{};
    e.role = Role::Decor;
    e.shape = shape;
    e.material = mat;
    e.pose = {parent.p + rotate(parent.q, offset), quatMul(parent.q, local)};
    e.half = {std::max(0.004f, half.x), std::max(0.004f, half.y), std::max(0.004f, half.z)};
    e.tint = tint;
    return e;
}

inline Entity makeStrut(Pose parent, Vec3 a, Vec3 b, float halfX, float halfZ,
                        Material mat, Vec3 tint, Shape shape = Shape::Box) noexcept {
    const Vec3 seg = b - a;
    const float len = length(seg);
    return makePart(parent, (a + b) * 0.5f, {halfX, std::max(0.006f, len * 0.5f), halfZ},
                    mat, tint, shape, quatFromYTo(seg));
}

inline Vec3 pickAutomotivePaint(unsigned seed, Id id, VehicleClass kind) noexcept {
    constexpr std::array<Vec3, 14> civilianPalette{{
        {0.38f, 0.72f, 0.85f}, // glacier blue
        {1.42f, 0.34f, 0.26f}, // carmine red
        {1.36f, 1.34f, 1.28f}, // pearl white
        {0.92f, 0.96f, 1.02f}, // metallic silver
        {0.34f, 0.38f, 0.43f}, // slate graphite
        {0.44f, 0.74f, 0.46f}, // sage green
        {1.38f, 0.86f, 0.28f}, // ochre amber
        {0.26f, 0.46f, 0.84f}, // cobalt blue
        {0.88f, 0.44f, 0.26f}, // terracotta rust
        {1.16f, 1.08f, 0.86f}, // sand beige
        {0.24f, 0.52f, 0.48f}, // deep teal
        {0.68f, 0.26f, 0.34f}, // burgundy
        {1.45f, 1.16f, 0.30f}, // utility yellow
        {0.22f, 0.24f, 0.27f}  // charcoal black
    }};
    unsigned idx = recipe::draw(seed, id, recipe::Paint, kFieldBase + 0u) % static_cast<unsigned>(civilianPalette.size());
    if (kind == VehicleClass::Van && (recipe::draw(seed, id, recipe::Paint, kFieldBase + 1u) % 3u) == 0u) {
        constexpr std::array<unsigned, 4> utilityIdx{{2u, 3u, 9u, 12u}};
        idx = utilityIdx[recipe::draw(seed, id, recipe::Paint, kFieldBase + 2u) & 3u];
    }
    const Vec3 base = civilianPalette[idx];
    const float shade = drawRange(seed, id, recipe::Paint, 3u, 0.90f, 1.10f);
    return {
        base.x * shade + drawRange(seed, id, recipe::Paint, 4u, -0.04f, 0.04f),
        base.y * shade + drawRange(seed, id, recipe::Paint, 5u, -0.04f, 0.04f),
        base.z * shade + drawRange(seed, id, recipe::Paint, 6u, -0.04f, 0.04f)
    };
}

inline void computeCabinAnchors(VehicleRecipe& r) noexcept {
    const float halfZ = r.chassisHalf.z;
    const float beltTopY = r.chassisHalf.y;
    const float cowlZ = halfZ - r.hoodLength;
    const float roofFrontZ = cowlZ - r.cabinHeight * std::tan(r.windshieldAngle);
    const float rearLedge = r.openCargoBed ? r.rearSectionLength : (r.fullHeightRear ? 0.10f : r.rearSectionLength);
    const float cabBaseRearZ = -halfZ + rearLedge;
    float roofRearZ = cabBaseRearZ + r.cabinHeight * std::tan(r.rearWindowAngle);
    if (roofFrontZ - roofRearZ < 0.56f) roofRearZ = roofFrontZ - 0.56f;

    r.cabinLength = (cowlZ - cabBaseRearZ);
    r.cabinCenterZ = 0.5f * (roofFrontZ + roofRearZ);

    const float driverX = -std::clamp(r.chassisHalf.x * 0.37f, 0.28f, 0.36f);
    const float seatZ = std::clamp(roofFrontZ - 0.27f, roofRearZ + 0.18f, cowlZ - 0.42f);
    const float eyeY = beltTopY + r.cabinHeight * 0.64f;
    r.driverEyeOffset = {driverX, eyeY, seatZ};
    r.steeringWheelOffset = {driverX, eyeY - 0.145f, seatZ + 0.37f};

    const float exitX = r.chassisHalf.x + 0.72f;
    r.leftExitOffset = {-exitX, 0.f, seatZ};
    r.rightExitOffset = {exitX, 0.f, seatZ};

    // Derive physical cargo slots directly from rear section morphology
    if (r.starterBaseline) {
        r.cargoCapacity = 1u;
        r.cargoSlots = {{{0.f, 0.43f, -1.04f}, {0.f, 0.43f, -1.04f}, {0.f, 0.43f, -1.04f}, {0.f, 0.43f, -1.04f}}};
        return;
    }
    if (r.openCargoBed) {
        const float bedFloorY = beltTopY - 0.13f;
        const float bedFrontZ = cabBaseRearZ - 0.24f;
        const float bedRearZ = -halfZ + 0.30f;
        const float midZ = 0.5f * (bedFrontZ + bedRearZ);
        const float spreadX = std::min(0.28f, r.chassisHalf.x * 0.32f);
        if (r.cargoCapacity >= 4u) {
            r.cargoSlots[0] = {-spreadX, bedFloorY, bedFrontZ};
            r.cargoSlots[1] = { spreadX, bedFloorY, bedFrontZ};
            r.cargoSlots[2] = {-spreadX, bedFloorY, bedRearZ};
            r.cargoSlots[3] = { spreadX, bedFloorY, bedRearZ};
        } else {
            r.cargoSlots[0] = {0.f,      bedFloorY, bedFrontZ};
            r.cargoSlots[1] = {-spreadX, bedFloorY, std::min(midZ, bedRearZ + 0.12f)};
            r.cargoSlots[2] = { spreadX, bedFloorY, std::min(midZ, bedRearZ + 0.12f)};
            r.cargoSlots[3] = r.cargoSlots[2];
        }
    } else if (r.kind == VehicleClass::Van) {
        const float bayFloorY = -r.chassisHalf.y + 0.10f;
        const float z0 = cabBaseRearZ + 0.78f;
        const float z1 = cabBaseRearZ + 0.26f;
        const float sx = std::min(0.27f, r.chassisHalf.x * 0.31f);
        r.cargoSlots[0] = {-sx, bayFloorY, z0};
        r.cargoSlots[1] = { sx, bayFloorY, z0};
        r.cargoSlots[2] = {-sx, bayFloorY, z1};
        r.cargoSlots[3] = { sx, bayFloorY, z1};
    } else if (r.cargoCapacity == 2u) {
        const float floorY = r.fullHeightRear ? (-r.chassisHalf.y + 0.14f) : (beltTopY + 0.04f);
        const float slotZ = -halfZ + std::max(0.36f, r.rearOverhang * 0.72f);
        const float sx = std::min(0.24f, r.chassisHalf.x * 0.28f);
        r.cargoSlots[0] = {-sx, floorY, slotZ};
        r.cargoSlots[1] = { sx, floorY, slotZ};
        r.cargoSlots[2] = r.cargoSlots[1];
        r.cargoSlots[3] = r.cargoSlots[1];
    } else {
        const float trunkY = beltTopY + 0.02f;
        const float slotZ = -halfZ + std::max(0.32f, r.rearSectionLength * 0.55f);
        r.cargoSlots = {{{0.f, trunkY, slotZ}, {0.f, trunkY, slotZ}, {0.f, trunkY, slotZ}, {0.f, trunkY, slotZ}}};
    }
}

} // namespace veh_detail

inline VehicleRecipe starterVehicleRecipe(unsigned seed) noexcept {
    using namespace veh_detail;
    VehicleRecipe r{};
    r.kind = VehicleClass::Sedan;
    r.drivetrain = Drivetrain::AWD;
    r.starterBaseline = true;

    // Exact E11 mechanical & collision invariants for carId
    r.wheelbase = 2.08f;
    r.trackWidth = 1.54f;
    r.groundClearance = 0.20f;
    r.frontOverhang = 0.53f;
    r.rearOverhang = 0.53f;
    r.chassisHalf = {0.88f, 0.235f, 1.57f};
    r.mass = 880.f;
    r.comOffset = {};
    r.wheelMounts = {{
        {-0.77f, -0.02f,  1.04f},
        { 0.77f, -0.02f,  1.04f},
        {-0.77f, -0.02f, -1.04f},
        { 0.77f, -0.02f, -1.04f}
    }};
    r.wheelRadius = 0.31f;
    r.wheelWidth = 0.14f;
    r.suspensionRest = 0.53f;
    r.springStiffness = 21300.f;
    r.springDamping = 2350.f;
    r.maxSuspensionLoad = 11000.f;
    r.engineForce = 7000.f;
    r.frontDriveShare = 0.50f;
    r.maxSpeed = 27.f;
    r.brakeDamping = 2200.f;
    r.rollingDrag = 19.f;
    r.steerLimitLow = 0.49f;
    r.steerLimitHigh = 0.20f;
    r.steerRate = 2.3f;
    r.corneringStiffness = 2100.f;
    r.tunedCorneringStiffness = 2200.f;
    r.tireGripScale = 0.96f;
    r.yawStabilityGain = 850.f;
    r.yawStabilityMax = 450.f;

    // Rich parametric bodywork & interior cabin geometry matching carId envelope
    r.hoodLength = 0.80f;
    r.hoodHeight = 0.235f;
    r.hoodSlope = 0.085f;
    r.cabinHeight = 0.43f;
    r.cabinTaper = 0.82f;
    r.windshieldAngle = 0.59f;
    r.rearWindowAngle = 0.57f;
    r.rearSectionLength = 0.48f;
    r.rearSectionHeight = 0.22f;
    r.openCargoBed = false;
    r.fullHeightRear = false;
    r.archFlare = 0.036f;
    r.bumperDepth = 0.070f;
    r.grilleStyle = recipe::draw(seed, carId, recipe::Build, kFieldBase + 1u) % 3u;
    r.rimStyle = recipe::draw(seed, carId, recipe::Build, kFieldBase + 2u) % 3u;
    r.hasRoofRack = false;
    r.hasBedRails = false;
    r.hasSideTrim = true;
    r.hasSpoilerOrVisor = (recipe::draw(seed, carId, recipe::Build, kFieldBase + 3u) & 1u) != 0u;
    r.paint = {0.38f, 0.72f, 0.85f};
    r.secondaryPaint = {0.22f, 0.26f, 0.30f};
    r.trimTint = {0.17f, 0.19f, 0.22f};
    r.rimTint = {0.78f, 0.82f, 0.86f};
    r.interiorTint = {0.23f, 0.25f, 0.28f};
    r.factoryWear = 0.04f;

    computeCabinAnchors(r);
    r.leftExitOffset = {-1.60f, 0.f, 0.f};
    r.rightExitOffset = {1.60f, 0.f, 0.f};
    return r;
}

inline VehicleRecipe generateVehicleRecipe(unsigned seed, Id vehicleId,
                                           std::optional<VehicleClass> forcedClass = std::nullopt) noexcept {
    if (vehicleId == carId && !forcedClass.has_value()) {
        return starterVehicleRecipe(seed);
    }
    using namespace veh_detail;
    VehicleRecipe r{};
    r.starterBaseline = false;

    if (forcedClass.has_value()) {
        r.kind = *forcedClass;
    } else {
        constexpr std::array<VehicleClass, 16> weightedClasses{{
            VehicleClass::Hatchback, VehicleClass::Hatchback,
            VehicleClass::Sedan,     VehicleClass::Sedan,     VehicleClass::Sedan,
            VehicleClass::Wagon,     VehicleClass::Wagon,
            VehicleClass::Coupe,     VehicleClass::Coupe,
            VehicleClass::SUV,       VehicleClass::SUV,       VehicleClass::SUV,
            VehicleClass::Pickup,    VehicleClass::Pickup,
            VehicleClass::Van,       VehicleClass::Van
        }};
        r.kind = weightedClasses[recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 0u) & 15u];
    }

    const unsigned driveRoll = recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 1u) % 10u;
    float beltHalfY = 0.235f;
    float densityFactor = 71.f;
    float powerPerKg = 8.0f;
    float brakeRatio = 2.45f;

    switch (r.kind) {
        case VehicleClass::Hatchback:
            r.drivetrain = driveRoll < 8u ? Drivetrain::FWD : Drivetrain::AWD;
            r.chassisHalf.x = drawRange(seed, vehicleId, recipe::Build, 2u, 0.81f, 0.85f);
            beltHalfY       = drawRange(seed, vehicleId, recipe::Build, 3u, 0.220f, 0.236f);
            r.wheelbase     = drawRange(seed, vehicleId, recipe::Build, 4u, 1.84f, 1.96f);
            r.frontOverhang = drawRange(seed, vehicleId, recipe::Build, 5u, 0.43f, 0.48f);
            r.rearOverhang  = drawRange(seed, vehicleId, recipe::Build, 6u, 0.39f, 0.45f);
            r.wheelRadius   = drawRange(seed, vehicleId, recipe::Build, 7u, 0.280f, 0.300f);
            r.wheelWidth    = drawRange(seed, vehicleId, recipe::Build, 8u, 0.125f, 0.138f);
            r.groundClearance = 0.17f;
            r.hoodLength    = drawRange(seed, vehicleId, recipe::Build, 9u, 0.64f, 0.72f);
            r.hoodSlope     = drawRange(seed, vehicleId, recipe::Build, 10u, 0.11f, 0.15f);
            r.cabinHeight   = drawRange(seed, vehicleId, recipe::Build, 11u, 0.43f, 0.47f);
            r.cabinTaper    = drawRange(seed, vehicleId, recipe::Build, 12u, 0.81f, 0.85f);
            r.windshieldAngle = drawRange(seed, vehicleId, recipe::Build, 13u, 0.54f, 0.62f);
            r.rearWindowAngle = drawRange(seed, vehicleId, recipe::Build, 14u, 0.36f, 0.46f);
            r.rearSectionLength = drawRange(seed, vehicleId, recipe::Build, 15u, 0.11f, 0.17f);
            r.archFlare     = 0.032f;
            r.suspensionRest = 0.49f;
            r.maxSpeed      = drawRange(seed, vehicleId, recipe::Build, 16u, 25.0f, 26.8f);
            r.steerLimitLow = 0.52f;
            r.steerLimitHigh = 0.22f;
            r.tireGripScale = 0.97f;
            r.cargoCapacity = 2u;
            r.comOffset     = {0.f, -0.02f, 0.05f};
            densityFactor   = 74.f;
            powerPerKg      = 8.3f;
            brakeRatio      = 2.68f;
            break;

        case VehicleClass::Coupe:
            r.drivetrain = driveRoll < 8u ? Drivetrain::RWD : Drivetrain::AWD;
            r.chassisHalf.x = drawRange(seed, vehicleId, recipe::Build, 2u, 0.86f, 0.90f);
            beltHalfY       = drawRange(seed, vehicleId, recipe::Build, 3u, 0.205f, 0.222f);
            r.wheelbase     = drawRange(seed, vehicleId, recipe::Build, 4u, 1.98f, 2.08f);
            r.frontOverhang = drawRange(seed, vehicleId, recipe::Build, 5u, 0.50f, 0.56f);
            r.rearOverhang  = drawRange(seed, vehicleId, recipe::Build, 6u, 0.46f, 0.52f);
            r.wheelRadius   = drawRange(seed, vehicleId, recipe::Build, 7u, 0.300f, 0.320f);
            r.wheelWidth    = drawRange(seed, vehicleId, recipe::Build, 8u, 0.148f, 0.165f);
            r.groundClearance = 0.14f;
            r.hoodLength    = drawRange(seed, vehicleId, recipe::Build, 9u, 0.88f, 0.98f);
            r.hoodSlope     = drawRange(seed, vehicleId, recipe::Build, 10u, 0.10f, 0.14f);
            r.cabinHeight   = drawRange(seed, vehicleId, recipe::Build, 11u, 0.36f, 0.40f);
            r.cabinTaper    = drawRange(seed, vehicleId, recipe::Build, 12u, 0.76f, 0.80f);
            r.windshieldAngle = drawRange(seed, vehicleId, recipe::Build, 13u, 0.65f, 0.73f);
            r.rearWindowAngle = drawRange(seed, vehicleId, recipe::Build, 14u, 0.70f, 0.80f);
            r.rearSectionLength = drawRange(seed, vehicleId, recipe::Build, 15u, 0.30f, 0.40f);
            r.archFlare     = 0.044f;
            r.suspensionRest = 0.47f;
            r.maxSpeed      = drawRange(seed, vehicleId, recipe::Build, 16u, 29.5f, 31.8f);
            r.steerLimitLow = 0.51f;
            r.steerLimitHigh = 0.23f;
            r.tireGripScale = 1.03f;
            r.cargoCapacity = 1u;
            r.comOffset     = {0.f, -0.04f, -0.01f};
            densityFactor   = 76.f;
            powerPerKg      = 10.6f;
            brakeRatio      = 2.92f;
            break;

        case VehicleClass::Sedan:
            r.drivetrain = driveRoll < 4u ? Drivetrain::FWD : (driveRoll < 8u ? Drivetrain::RWD : Drivetrain::AWD);
            r.chassisHalf.x = drawRange(seed, vehicleId, recipe::Build, 2u, 0.86f, 0.90f);
            beltHalfY       = drawRange(seed, vehicleId, recipe::Build, 3u, 0.228f, 0.245f);
            r.wheelbase     = drawRange(seed, vehicleId, recipe::Build, 4u, 2.04f, 2.16f);
            r.frontOverhang = drawRange(seed, vehicleId, recipe::Build, 5u, 0.50f, 0.55f);
            r.rearOverhang  = drawRange(seed, vehicleId, recipe::Build, 6u, 0.52f, 0.58f);
            r.wheelRadius   = drawRange(seed, vehicleId, recipe::Build, 7u, 0.302f, 0.320f);
            r.wheelWidth    = drawRange(seed, vehicleId, recipe::Build, 8u, 0.136f, 0.150f);
            r.groundClearance = 0.19f;
            r.hoodLength    = drawRange(seed, vehicleId, recipe::Build, 9u, 0.78f, 0.88f);
            r.hoodSlope     = drawRange(seed, vehicleId, recipe::Build, 10u, 0.08f, 0.11f);
            r.cabinHeight   = drawRange(seed, vehicleId, recipe::Build, 11u, 0.42f, 0.46f);
            r.cabinTaper    = drawRange(seed, vehicleId, recipe::Build, 12u, 0.80f, 0.84f);
            r.windshieldAngle = drawRange(seed, vehicleId, recipe::Build, 13u, 0.56f, 0.64f);
            r.rearWindowAngle = drawRange(seed, vehicleId, recipe::Build, 14u, 0.54f, 0.64f);
            r.rearSectionLength = drawRange(seed, vehicleId, recipe::Build, 15u, 0.48f, 0.58f);
            r.archFlare     = 0.036f;
            r.suspensionRest = 0.52f;
            r.maxSpeed      = drawRange(seed, vehicleId, recipe::Build, 16u, 26.5f, 28.2f);
            r.steerLimitLow = 0.49f;
            r.steerLimitHigh = 0.20f;
            r.tireGripScale = 0.96f;
            r.cargoCapacity = 1u;
            r.comOffset     = {0.f, -0.01f, 0.02f};
            densityFactor   = 75.f;
            powerPerKg      = 8.1f;
            brakeRatio      = 2.50f;
            break;

        case VehicleClass::Wagon:
            r.drivetrain = driveRoll < 5u ? Drivetrain::AWD : (driveRoll < 8u ? Drivetrain::FWD : Drivetrain::RWD);
            r.chassisHalf.x = drawRange(seed, vehicleId, recipe::Build, 2u, 0.87f, 0.91f);
            beltHalfY       = drawRange(seed, vehicleId, recipe::Build, 3u, 0.232f, 0.248f);
            r.wheelbase     = drawRange(seed, vehicleId, recipe::Build, 4u, 2.12f, 2.24f);
            r.frontOverhang = drawRange(seed, vehicleId, recipe::Build, 5u, 0.50f, 0.55f);
            r.rearOverhang  = drawRange(seed, vehicleId, recipe::Build, 6u, 0.58f, 0.66f);
            r.wheelRadius   = drawRange(seed, vehicleId, recipe::Build, 7u, 0.305f, 0.322f);
            r.wheelWidth    = drawRange(seed, vehicleId, recipe::Build, 8u, 0.138f, 0.152f);
            r.groundClearance = 0.20f;
            r.hoodLength    = drawRange(seed, vehicleId, recipe::Build, 9u, 0.80f, 0.88f);
            r.hoodSlope     = drawRange(seed, vehicleId, recipe::Build, 10u, 0.08f, 0.11f);
            r.cabinHeight   = drawRange(seed, vehicleId, recipe::Build, 11u, 0.43f, 0.47f);
            r.cabinTaper    = drawRange(seed, vehicleId, recipe::Build, 12u, 0.82f, 0.86f);
            r.windshieldAngle = drawRange(seed, vehicleId, recipe::Build, 13u, 0.54f, 0.61f);
            r.rearWindowAngle = drawRange(seed, vehicleId, recipe::Build, 14u, 0.30f, 0.40f);
            r.rearSectionLength = drawRange(seed, vehicleId, recipe::Build, 15u, 0.62f, 0.74f);
            r.fullHeightRear = true;
            r.archFlare     = 0.038f;
            r.suspensionRest = 0.53f;
            r.maxSpeed      = drawRange(seed, vehicleId, recipe::Build, 16u, 25.0f, 26.8f);
            r.steerLimitLow = 0.47f;
            r.steerLimitHigh = 0.19f;
            r.tireGripScale = 0.95f;
            r.cargoCapacity = 2u;
            r.comOffset     = {0.f, 0.f, -0.03f};
            densityFactor   = 75.f;
            powerPerKg      = 7.5f;
            brakeRatio      = 2.35f;
            break;

        case VehicleClass::SUV:
            r.drivetrain = driveRoll < 8u ? Drivetrain::AWD : Drivetrain::RWD;
            r.chassisHalf.x = drawRange(seed, vehicleId, recipe::Build, 2u, 0.90f, 0.94f);
            beltHalfY       = drawRange(seed, vehicleId, recipe::Build, 3u, 0.262f, 0.282f);
            r.wheelbase     = drawRange(seed, vehicleId, recipe::Build, 4u, 2.14f, 2.26f);
            r.frontOverhang = drawRange(seed, vehicleId, recipe::Build, 5u, 0.48f, 0.54f);
            r.rearOverhang  = drawRange(seed, vehicleId, recipe::Build, 6u, 0.54f, 0.62f);
            r.wheelRadius   = drawRange(seed, vehicleId, recipe::Build, 7u, 0.338f, 0.358f);
            r.wheelWidth    = drawRange(seed, vehicleId, recipe::Build, 8u, 0.152f, 0.168f);
            r.groundClearance = 0.26f;
            r.hoodLength    = drawRange(seed, vehicleId, recipe::Build, 9u, 0.80f, 0.90f);
            r.hoodSlope     = drawRange(seed, vehicleId, recipe::Build, 10u, 0.05f, 0.09f);
            r.cabinHeight   = drawRange(seed, vehicleId, recipe::Build, 11u, 0.49f, 0.54f);
            r.cabinTaper    = drawRange(seed, vehicleId, recipe::Build, 12u, 0.84f, 0.88f);
            r.windshieldAngle = drawRange(seed, vehicleId, recipe::Build, 13u, 0.45f, 0.53f);
            r.rearWindowAngle = drawRange(seed, vehicleId, recipe::Build, 14u, 0.25f, 0.34f);
            r.rearSectionLength = drawRange(seed, vehicleId, recipe::Build, 15u, 0.64f, 0.76f);
            r.fullHeightRear = true;
            r.archFlare     = 0.052f;
            r.suspensionRest = 0.58f;
            r.maxSpeed      = drawRange(seed, vehicleId, recipe::Build, 16u, 23.2f, 25.0f);
            r.steerLimitLow = 0.46f;
            r.steerLimitHigh = 0.185f;
            r.tireGripScale = 0.93f;
            r.cargoCapacity = 2u;
            r.comOffset     = {0.f, 0.04f, 0.f};
            densityFactor   = 78.f;
            powerPerKg      = 6.7f;
            brakeRatio      = 2.15f;
            break;

        case VehicleClass::Pickup:
            r.drivetrain = driveRoll < 5u ? Drivetrain::RWD : Drivetrain::AWD;
            r.chassisHalf.x = drawRange(seed, vehicleId, recipe::Build, 2u, 0.91f, 0.95f);
            beltHalfY       = drawRange(seed, vehicleId, recipe::Build, 3u, 0.265f, 0.286f);
            r.wheelbase     = drawRange(seed, vehicleId, recipe::Build, 4u, 2.28f, 2.42f);
            r.frontOverhang = drawRange(seed, vehicleId, recipe::Build, 5u, 0.46f, 0.52f);
            r.rearOverhang  = drawRange(seed, vehicleId, recipe::Build, 6u, 0.60f, 0.68f);
            r.wheelRadius   = drawRange(seed, vehicleId, recipe::Build, 7u, 0.342f, 0.365f);
            r.wheelWidth    = drawRange(seed, vehicleId, recipe::Build, 8u, 0.155f, 0.172f);
            r.groundClearance = 0.28f;
            r.hoodLength    = drawRange(seed, vehicleId, recipe::Build, 9u, 0.86f, 0.96f);
            r.hoodSlope     = drawRange(seed, vehicleId, recipe::Build, 10u, 0.04f, 0.08f);
            r.cabinHeight   = drawRange(seed, vehicleId, recipe::Build, 11u, 0.48f, 0.53f);
            r.cabinTaper    = drawRange(seed, vehicleId, recipe::Build, 12u, 0.85f, 0.89f);
            r.windshieldAngle = drawRange(seed, vehicleId, recipe::Build, 13u, 0.42f, 0.50f);
            r.rearWindowAngle = drawRange(seed, vehicleId, recipe::Build, 14u, 0.07f, 0.14f);
            r.rearSectionLength = drawRange(seed, vehicleId, recipe::Build, 15u, 1.12f, 1.28f);
            r.openCargoBed  = true;
            r.archFlare     = 0.055f;
            r.suspensionRest = 0.59f;
            r.maxSpeed      = drawRange(seed, vehicleId, recipe::Build, 16u, 21.0f, 22.8f);
            r.steerLimitLow = 0.44f;
            r.steerLimitHigh = 0.175f;
            r.tireGripScale = 0.91f;
            r.cargoCapacity = (recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 17u) & 1u) ? 4u : 3u;
            r.comOffset     = {0.f, 0.03f, 0.08f};
            densityFactor   = 84.f;
            powerPerKg      = 6.0f;
            brakeRatio      = 1.98f;
            break;

        case VehicleClass::Van:
            r.drivetrain = driveRoll < 6u ? Drivetrain::RWD : (driveRoll < 9u ? Drivetrain::FWD : Drivetrain::AWD);
            r.chassisHalf.x = drawRange(seed, vehicleId, recipe::Build, 2u, 0.90f, 0.95f);
            beltHalfY       = drawRange(seed, vehicleId, recipe::Build, 3u, 0.280f, 0.305f);
            r.wheelbase     = drawRange(seed, vehicleId, recipe::Build, 4u, 2.24f, 2.38f);
            r.frontOverhang = drawRange(seed, vehicleId, recipe::Build, 5u, 0.38f, 0.44f);
            r.rearOverhang  = drawRange(seed, vehicleId, recipe::Build, 6u, 0.56f, 0.64f);
            r.wheelRadius   = drawRange(seed, vehicleId, recipe::Build, 7u, 0.318f, 0.338f);
            r.wheelWidth    = drawRange(seed, vehicleId, recipe::Build, 8u, 0.145f, 0.160f);
            r.groundClearance = 0.22f;
            r.hoodLength    = drawRange(seed, vehicleId, recipe::Build, 9u, 0.46f, 0.56f);
            r.hoodSlope     = drawRange(seed, vehicleId, recipe::Build, 10u, 0.18f, 0.25f);
            r.cabinHeight   = drawRange(seed, vehicleId, recipe::Build, 11u, 0.58f, 0.66f);
            r.cabinTaper    = drawRange(seed, vehicleId, recipe::Build, 12u, 0.90f, 0.94f);
            r.windshieldAngle = drawRange(seed, vehicleId, recipe::Build, 13u, 0.32f, 0.40f);
            r.rearWindowAngle = drawRange(seed, vehicleId, recipe::Build, 14u, 0.08f, 0.15f);
            r.rearSectionLength = drawRange(seed, vehicleId, recipe::Build, 15u, 1.35f, 1.55f);
            r.fullHeightRear = true;
            r.archFlare     = 0.036f;
            r.suspensionRest = 0.55f;
            r.maxSpeed      = drawRange(seed, vehicleId, recipe::Build, 16u, 19.6f, 21.4f);
            r.steerLimitLow = 0.43f;
            r.steerLimitHigh = 0.17f;
            r.tireGripScale = 0.89f;
            r.cargoCapacity = 4u;
            r.comOffset     = {0.f, 0.06f, 0.02f};
            densityFactor   = 77.f;
            powerPerKg      = 5.5f;
            brakeRatio      = 1.90f;
            break;
    }

    const float totalLength = r.frontOverhang + r.wheelbase + r.rearOverhang;
    r.chassisHalf.y = beltHalfY;
    r.chassisHalf.z = 0.5f * totalLength;
    r.hoodHeight = beltHalfY;
    r.rearSectionHeight = r.openCargoBed ? (beltHalfY + 0.05f) : (beltHalfY * 0.94f);
    r.bumperDepth = drawRange(seed, vehicleId, recipe::Build, 18u, 0.065f, 0.095f);

    // Track width & exact 4-wheel mounts derived from chassis width, overhangs & wheelbase
    const float mountX = std::max(0.66f, r.chassisHalf.x - r.wheelWidth + 0.035f);
    r.trackWidth = 2.f * mountX;
    const float frontZ = r.chassisHalf.z - r.frontOverhang;
    const float rearZ  = -r.chassisHalf.z + r.rearOverhang;
    const float mountY = -0.02f;
    r.wheelMounts = {{
        {-mountX, mountY, frontZ},
        { mountX, mountY, frontZ},
        {-mountX, mountY, rearZ},
        { mountX, mountY, rearZ}
    }};

    // Mass derived directly from lower chassis + upper greenhouse/cargo volume
    const float lowerVol = (2.f * r.chassisHalf.x) * (2.f * r.chassisHalf.y) * (2.f * r.chassisHalf.z);
    const float upperSpanZ = r.fullHeightRear ? (totalLength - r.hoodLength - 0.12f)
                           : (r.openCargoBed ? (totalLength - r.hoodLength - r.rearSectionLength)
                                             : (totalLength - r.hoodLength - r.rearSectionLength * 0.85f));
    const float upperVol = (2.f * r.chassisHalf.x * r.cabinTaper) * r.cabinHeight * std::max(0.8f, upperSpanZ);
    const float rawMass = (lowerVol + 0.68f * upperVol) * (densityFactor * 1.8f) + 400.f;
    r.mass = std::clamp(rawMass, 755.f, 1495.f);

    // Suspension stiffness & damping matched to corner sprung mass and desired static sag
    const float targetSag = (r.kind == VehicleClass::Coupe) ? 0.082f
                          : (r.kind == VehicleClass::SUV || r.kind == VehicleClass::Pickup) ? 0.118f : 0.102f;
    const float cornerWeight = r.mass * 9.81f * 0.25f;
    r.springStiffness = std::clamp(cornerWeight / targetSag, 18500.f, 34500.f);
    const float criticalCorner = 2.f * std::sqrt(r.springStiffness * (r.mass * 0.25f));
    r.springDamping = std::clamp(criticalCorner * 0.54f, 1950.f, 3800.f);
    r.maxSuspensionLoad = std::max(11000.f, r.mass * 9.81f * 1.32f);

    // Drivetrain, engine output, braking, tire cornering stiffness & stability gains
    r.engineForce = r.mass * powerPerKg;
    r.frontDriveShare = (r.drivetrain == Drivetrain::FWD) ? 1.0f
                      : (r.drivetrain == Drivetrain::RWD) ? 0.0f : 0.46f;
    r.brakeDamping = r.mass * brakeRatio;
    r.rollingDrag = 15.f + r.mass * 0.005f;
    r.steerRate = (r.kind == VehicleClass::Coupe || r.kind == VehicleClass::Hatchback) ? 2.55f
                : (r.kind == VehicleClass::Van || r.kind == VehicleClass::Pickup) ? 2.05f : 2.30f;
    const float massRatio = r.mass / 880.f;
    r.corneringStiffness = 2100.f * massRatio * r.tireGripScale / 0.96f;
    r.tunedCorneringStiffness = 2200.f * massRatio * r.tireGripScale / 0.96f;
    r.yawStabilityGain = 850.f * massRatio;
    r.yawStabilityMax = 450.f * massRatio;

    // Trim, accessories & finish
    r.grilleStyle = recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 19u) % 3u;
    r.rimStyle = (r.kind == VehicleClass::Van || r.kind == VehicleClass::Pickup)
        ? ((recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 20u) % 3u == 0u) ? 0u : 1u)
        : (recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 20u) % 3u);
    r.roofCrown=drawRange(seed,vehicleId,recipe::Build,37u,.022f,
                          r.kind==VehicleClass::Coupe?.075f:r.kind==VehicleClass::Van?.034f:.054f);
    r.hasRoofRack = (r.kind == VehicleClass::Wagon || r.kind == VehicleClass::SUV || r.kind == VehicleClass::Van) &&
                    ((recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 21u) % 10u) < 6u);
    r.hasBedRails = r.openCargoBed && ((recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 22u) % 10u) < 7u);
    r.hasSideTrim = (recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 23u) % 10u) < 8u;
    r.hasSpoilerOrVisor = (r.kind == VehicleClass::Coupe || r.kind == VehicleClass::Hatchback ||
                           r.kind == VehicleClass::Van || r.kind == VehicleClass::Pickup) &&
                          ((recipe::draw(seed, vehicleId, recipe::Build, kFieldBase + 24u) % 10u) < 5u);

    r.paint = pickAutomotivePaint(seed, vehicleId, r.kind);
    const bool ruggedCladding = (r.kind == VehicleClass::SUV || r.kind == VehicleClass::Pickup || r.kind == VehicleClass::Van);
    r.secondaryPaint = ruggedCladding ? Vec3{0.19f, 0.21f, 0.24f}
                                      : Vec3{r.paint.x * 0.82f, r.paint.y * 0.82f, r.paint.z * 0.84f};
    r.trimTint = {0.16f, 0.18f, 0.21f};
    r.rimTint = (r.rimStyle == 1u) ? Vec3{0.54f, 0.57f, 0.61f}
              : (r.rimStyle == 2u) ? Vec3{0.86f, 0.88f, 0.92f}
                                   : Vec3{0.74f, 0.78f, 0.83f};
    const float intTone = drawRange(seed, vehicleId, recipe::Paint, 8u, 0.19f, 0.34f);
    r.interiorTint = {intTone * 1.04f, intTone, intTone * 0.96f};
    r.factoryWear = drawRange(seed, vehicleId, recipe::Paint, 9u, 0.f,
                              (r.kind == VehicleClass::Pickup || r.kind == VehicleClass::Van) ? 0.28f : 0.14f);

    computeCabinAnchors(r);
    return r;
}

inline void emitVehicleBody(std::vector<Entity>& out, Pose pose, const VehicleRecipe& r,
                            const float* travel, float steering, bool braking = false,
                            float damage = 0.f, bool firstPersonCabin = false,
                            const float* wheelAngle=nullptr,float speed=0.f) {
    using namespace veh_detail;
    const float dmg = std::clamp(damage, 0.f, 1.f);
    const float wear = std::clamp(r.factoryWear * 0.45f + dmg * 0.55f, 0.f, 0.85f);
    const Vec3 bodyPaint{
        r.paint.x * (1.f - 0.30f * wear),
        r.paint.y * (1.f - 0.32f * wear),
        r.paint.z * (1.f - 0.34f * wear)
    };
    const Vec3 cladTint{
        r.secondaryPaint.x * (1.f - 0.20f * wear),
        r.secondaryPaint.y * (1.f - 0.20f * wear),
        r.secondaryPaint.z * (1.f - 0.20f * wear)
    };
    const Vec3 glassTint{0.52f, 0.77f, 0.94f};

    const float hx = r.chassisHalf.x;
    const float hy = r.chassisHalf.y;
    const float hz = r.chassisHalf.z;
    const float zF = r.wheelMounts[0].z;
    const float zR = r.wheelMounts[2].z;
    const float archClearZ = r.wheelRadius + 0.055f;
    const float sillBottomY = -hy - 0.08f;

    // 1. Central structural floorpan spine (continuous front-to-rear, clear of wheel wells)
    const float spineHalfX = std::max(0.36f, hx - r.wheelWidth * 2.f - 0.03f);
    if(firstPersonCabin)
        out.push_back(makePart(pose,{0.f,sillBottomY+.055f,0.f},{hx,.054f,hz-.18f},Material::Rubber,r.interiorTint));
    else out.push_back(makePart(pose, {0.f, -0.04f, 0.f}, {spineHalfX, hy, hz - 0.03f}, Material::Metal, cladTint));

    // 2. Sculpted lower side panels with real wheel-well cutouts around front & rear tires
    const float midSpanStart = zR + archClearZ;
    const float midSpanEnd   = zF - archClearZ;
    if (!firstPersonCabin && midSpanEnd > midSpanStart + 0.08f) {
        const float midCenterZ = 0.5f * (midSpanStart + midSpanEnd);
        const float midHalfZ   = 0.5f * (midSpanEnd - midSpanStart);
        const float bodyHalfY  = 0.5f * (hy - sillBottomY);
        const float bodyMidY   = 0.5f * (hy + sillBottomY);
        out.push_back(makePart(pose, {0.f, bodyMidY, midCenterZ}, {hx, bodyHalfY, midHalfZ}, Material::Metal, bodyPaint));
        if (r.hasSideTrim) {
            out.push_back(makePart(pose, {0.f, sillBottomY + 0.045f, midCenterZ},
                                   {hx + 0.010f, 0.038f, midHalfZ * 0.96f}, Material::Rubber, r.trimTint));
        }
    }

    // Upper fender beltline rails above wheel arches + flared wheel-arch eyebrows
    const float archTopSpanY = std::max(0.055f, 0.36f * hy);
    const float archBandY = hy - archTopSpanY;
    for (float side : {-1.f, 1.f}) {
        const float sideW = 0.25f * (hx - spineHalfX) + 0.04f;
        const float sideX = side * (hx - sideW);
        out.push_back(makePart(pose, {sideX, archBandY, 0.f}, {sideW, archTopSpanY, hz - 0.04f}, Material::Metal, bodyPaint));
        for (float axleZ : {zF, zR}) {
            out.push_back(makePart(pose, {side * (hx - 0.02f + r.archFlare * 0.5f), archBandY - 0.02f, axleZ},
                                   {0.035f + r.archFlare * 0.5f, 0.045f, archClearZ * 0.88f},
                                   Material::Metal, (r.archFlare > 0.046f) ? cladTint : bodyPaint));
        }
    }

    // Front & rear lower corner valences ahead of front wheels and behind rear wheels
    const float frontValStart = zF + archClearZ;
    if (hz - frontValStart > 0.05f) {
        const float fz = 0.5f * (frontValStart + hz);
        const float fhz = 0.5f * (hz - frontValStart);
        out.push_back(makePart(pose, {0.f, -0.04f, fz}, {hx - 0.02f, hy * 0.84f, fhz}, Material::Metal, bodyPaint));
    }
    const float rearValEnd = zR - archClearZ;
    if (rearValEnd - (-hz) > 0.05f) {
        const float rz = 0.5f * (-hz + rearValEnd);
        const float rhz = 0.5f * (rearValEnd + hz);
        out.push_back(makePart(pose, {0.f, -0.04f, rz}, {hx - 0.02f, hy * 0.84f, rhz}, Material::Metal, bodyPaint));
    }

    // 3. Sloped front hood, grille, front bumper & headlamps
    const float cowlZ = hz - r.hoodLength;
    const float hoodMidZ = 0.5f * (cowlZ + hz - 0.03f);
    const float hoodHalfZ = std::max(0.16f, 0.5f * (hz - 0.03f - cowlZ));
    const float hoodDrop = hoodHalfZ * std::sin(r.hoodSlope);
    const Quat hoodQuat = quatMul(pitchQuat(r.hoodSlope + dmg * 0.06f), rollQuat(dmg * 0.04f));
    out.push_back(makePart(pose, {0.f, hy + 0.025f - hoodDrop * 0.65f + dmg * 0.025f, hoodMidZ},
                           {hx - 0.035f, 0.042f, hoodHalfZ}, Material::Metal, bodyPaint, Shape::Box, hoodQuat));
    if (r.kind == VehicleClass::Coupe || r.kind == VehicleClass::Pickup || r.kind == VehicleClass::SUV) {
        out.push_back(makePart(pose, {0.f, hy + 0.055f - hoodDrop * 0.65f + dmg * 0.025f, hoodMidZ - 0.03f},
                               {hx * 0.42f, 0.022f, hoodHalfZ * 0.78f}, Material::Metal, bodyPaint, Shape::Box, hoodQuat));
    }

    // Front bumper, grille & headlights
    const Quat frontBumpQ = rollQuat(-dmg * 0.075f);
    out.push_back(makePart(pose, {0.f, -hy * 0.52f - dmg * 0.02f, hz + r.bumperDepth * 0.45f},
                           {hx + 0.015f, 0.085f, r.bumperDepth * 0.65f}, Material::Rubber, cladTint, Shape::Box, frontBumpQ));
    const float grilleW = hx * 0.46f;
    const float grilleY = 0.03f;
    out.push_back(makePart(pose, {0.f, grilleY, hz + 0.008f}, {grilleW, 0.085f, 0.022f}, Material::Rubber, r.trimTint));
    if (r.grilleStyle == 0u) {
        for (float gy : {-0.03f, 0.03f})
            out.push_back(makePart(pose, {0.f, grilleY + gy, hz + 0.018f}, {grilleW * 0.92f, 0.012f, 0.014f}, Material::Metal, r.rimTint));
    } else if (r.grilleStyle == 1u) {
        out.push_back(makePart(pose, {0.f, grilleY, hz + 0.018f}, {0.032f, 0.080f, 0.016f}, Material::Metal, bodyPaint));
    } else {
        out.push_back(makePart(pose, {0.f, grilleY + 0.045f, hz + 0.022f}, {grilleW * 1.05f, 0.018f, 0.020f}, Material::Metal, r.rimTint));
    }
    const float lampX = hx * 0.72f;
    for (int li = 0; li < 2; ++li) {
        const float sx = li == 0 ? -1.f : 1.f;
        const bool brokenLamp = (dmg > 0.55f && li == 1);
        const Vec3 headTint = brokenLamp ? Vec3{0.35f, 0.34f, 0.30f} : Vec3{1.28f, 1.18f, 0.80f};
        out.push_back(makePart(pose, {sx * lampX, 0.055f, hz + 0.008f}, {0.145f, 0.068f, 0.024f}, Material::Plaster, headTint));
        out.push_back(makePart(pose, {sx * (hx - 0.055f), 0.055f, hz - 0.005f}, {0.042f, 0.062f, 0.028f}, Material::Plaster, {1.25f, 0.68f, 0.14f}));
    }

    // 4. Shared Greenhouse / Cabin Geometry (pillars, roof, mirrors, exterior glass OR first-person interior)
    const float roofTopY = hy + r.cabinHeight;
    const float roofFrontZ = cowlZ - r.cabinHeight * std::tan(r.windshieldAngle);
    const float rearLedge = r.openCargoBed ? r.rearSectionLength : (r.fullHeightRear ? 0.10f : r.rearSectionLength);
    const float cabBaseRearZ = -hz + rearLedge;
    float roofRearZ = cabBaseRearZ + r.cabinHeight * std::tan(r.rearWindowAngle);
    if (roofFrontZ - roofRearZ < 0.56f) roofRearZ = roofFrontZ - 0.56f;

    const float beltW = hx - 0.045f;
    const float roofW = hx * r.cabinTaper;
    const float roofMidZ = 0.5f * (roofFrontZ + roofRearZ);
    const float roofHalfZ = 0.5f * (roofFrontZ - roofRearZ);

    // Roll the roof down into both pillars. Keep the outer edges seated
    // at glass height and the rack attached to the shoulders.
    const float inset=roofW*.32f;
    out.push_back(makePart(pose,{0.f,roofTopY+r.roofCrown,roofMidZ},
                           {roofW-inset+.008f,.034f,roofHalfZ+.02f},Material::Metal,bodyPaint));
    for(float side:{-1.f,1.f}){
        const float slope=-side*std::atan2(r.roofCrown,inset);
        out.push_back(makePart(pose,{side*(roofW-.5f*inset),roofTopY+.5f*r.roofCrown,roofMidZ},
                               {.5f*std::hypot(inset,r.roofCrown)+.006f,.034f,roofHalfZ+.02f},
                               Material::Metal,bodyPaint,Shape::Box,rollQuat(slope)));
    }
    if (r.hasSpoilerOrVisor && (r.kind == VehicleClass::Van || r.kind == VehicleClass::Pickup)) {
        out.push_back(makePart(pose, {0.f, roofTopY - 0.035f, roofFrontZ + 0.07f},
                               {roofW * 0.96f, 0.018f, 0.075f}, Material::Metal, cladTint, Shape::Box, pitchQuat(0.28f)));
    }
    if (r.hasRoofRack) {
        for (float sx : {-1.f, 1.f}) {
            out.push_back(makePart(pose, {sx * (roofW - 0.06f), roofTopY + 0.055f, roofMidZ},
                                   {0.022f, 0.022f, roofHalfZ * 0.86f}, Material::Metal, r.trimTint));
        }
        for (float f : {-0.62f, 0.0f, 0.62f}) {
            out.push_back(makePart(pose, {0.f, roofTopY + 0.065f, roofMidZ + f * roofHalfZ},
                                   {roofW - 0.05f, 0.014f, 0.026f}, Material::Metal, r.rimTint));
        }
    }

    // Structural A-pillars, B-pillars & rear C/D-pillars + side mirrors
    const float bPillarZ = r.openCargoBed ? (0.5f * (cowlZ + cabBaseRearZ) - 0.14f)
                                          : std::clamp(roofFrontZ - 0.58f, roofRearZ + 0.22f, cowlZ - 0.45f);
    for (float sx : {-1.f, 1.f}) {
        const Vec3 aBot{sx * beltW, hy, cowlZ - 0.03f};
        const Vec3 aTop{sx * roofW, roofTopY, roofFrontZ};
        out.push_back(makeStrut(pose, aBot, aTop, 0.034f, 0.036f, Material::Metal, firstPersonCabin ? r.interiorTint : bodyPaint));

        const Vec3 bBot{sx * beltW, hy, bPillarZ};
        const Vec3 bTop{sx * roofW, roofTopY, bPillarZ};
        out.push_back(makeStrut(pose, bBot, bTop, 0.028f, 0.042f, Material::Metal, r.trimTint));

        const Vec3 cBot{sx * beltW, hy, cabBaseRearZ + 0.03f};
        const Vec3 cTop{sx * roofW, roofTopY, roofRearZ};
        out.push_back(makeStrut(pose, cBot, cTop, 0.042f, 0.048f, Material::Metal, bodyPaint));

        if (r.fullHeightRear && roofFrontZ - roofRearZ > 1.50f) {
            const float midRearZ = 0.5f * (bPillarZ + roofRearZ);
            out.push_back(makeStrut(pose, {sx * beltW, hy, midRearZ}, {sx * roofW, roofTopY, midRearZ},
                                    0.028f, 0.040f, Material::Metal, bodyPaint));
        }

        // Exterior side mirrors at front door corner
        const Vec3 mirrorPos{sx * (hx + 0.075f), hy + 0.085f, cowlZ - 0.14f};
        out.push_back(makePart(pose, {sx * (hx + 0.02f), hy + 0.065f, cowlZ - 0.14f},
                               {0.045f, 0.016f, 0.022f}, Material::Rubber, r.trimTint));
        out.push_back(makePart(pose, mirrorPos, {0.055f, 0.042f, 0.032f}, Material::Metal, bodyPaint));
    }

    if (!firstPersonCabin) {
        // Exterior opaque glossy glass panes (windshield, rear window, side greenhouse)
        const Vec3 wsBot{0.f, hy + 0.01f, cowlZ - 0.035f};
        const Vec3 wsTop{0.f, roofTopY - 0.015f, roofFrontZ + 0.01f};
        const float wsLen = length(wsTop - wsBot);
        out.push_back(makePart(pose, (wsBot + wsTop) * 0.5f,
                               {0.5f * (beltW + roofW) - 0.035f, wsLen * 0.5f, 0.022f},
                               Material::Glass, glassTint, Shape::Box, pitchQuat(-r.windshieldAngle)));

        const Vec3 rwBot{0.f, hy + 0.015f, cabBaseRearZ + 0.035f};
        const Vec3 rwTop{0.f, roofTopY - 0.015f, roofRearZ - 0.01f};
        const float rwLen = length(rwTop - rwBot);
        out.push_back(makePart(pose, (rwBot + rwTop) * 0.5f,
                               {0.5f * (beltW + roofW) - 0.040f, rwLen * 0.5f, 0.022f},
                               Material::Glass, glassTint, Shape::Box, pitchQuat(r.rearWindowAngle)));

        if (r.kind == VehicleClass::Van) {
            // Van: front cab side windows + solid painted rear panel cargo sides with pressed ribs
            const float cabGlassFront = roofFrontZ - 0.02f;
            const float cabGlassRear  = bPillarZ + 0.02f;
            if (cabGlassFront > cabGlassRear + 0.06f) {
                out.push_back(makePart(pose, {0.f, hy + r.cabinHeight * 0.50f, 0.5f * (cabGlassFront + cabGlassRear)},
                                       {0.5f * (beltW + roofW) - 0.02f, r.cabinHeight * 0.45f, 0.5f * (cabGlassFront - cabGlassRear)},
                                       Material::Glass, glassTint));
            }
            const float panelFront = bPillarZ - 0.02f;
            const float panelRear  = cabBaseRearZ + 0.04f;
            if (panelFront > panelRear + 0.10f) {
                const float pmZ = 0.5f * (panelFront + panelRear);
                const float phZ = 0.5f * (panelFront - panelRear);
                out.push_back(makePart(pose, {0.f, hy + r.cabinHeight * 0.49f, pmZ},
                                       {0.5f * (beltW + roofW), r.cabinHeight * 0.47f, phZ}, Material::Metal, bodyPaint));
                out.push_back(makePart(pose, {0.f, hy + r.cabinHeight * 0.46f, pmZ},
                                       {0.5f * (beltW + roofW) + 0.010f, 0.032f, phZ * 0.88f}, Material::Metal, cladTint));
            }
        } else {
            const float sideFrontZ = roofFrontZ - 0.03f;
            const float sideRearZ  = roofRearZ + 0.03f;
            if (sideFrontZ > sideRearZ + 0.08f) {
                out.push_back(makePart(pose, {0.f, hy + r.cabinHeight * 0.49f, 0.5f * (sideFrontZ + sideRearZ)},
                                       {0.5f * (beltW + roofW) - 0.02f, r.cabinHeight * 0.45f, 0.5f * (sideFrontZ - sideRearZ)},
                                       Material::Glass, glassTint));
            }
        }
    } else {
        // First-Person Visible Cabin Interior: open unobstructed windows + proportioned dashboard,
        // live-rotating steering wheel, gauge cluster, door sills, seats & overhead rearview mirror!
        const float dashFrontZ = cowlZ - 0.04f;
        const float dashRearZ  = r.steeringWheelOffset.z + 0.078f;
        const float dashMidZ   = 0.5f * (dashFrontZ + dashRearZ);
        const float dashHalfZ  = std::max(0.015f, 0.5f * (dashFrontZ - dashRearZ));
        const float dashTopY   = std::min(hy + 0.095f, r.driverEyeOffset.y - 0.18f);

        // Dashboard deck & center console stack
        out.push_back(makePart(pose, {0.f, dashTopY - 0.075f, dashMidZ},
                               {beltW - 0.04f, 0.075f, dashHalfZ}, Material::Rubber, r.trimTint));
        out.push_back(makePart(pose, {0.f, dashTopY - 0.16f, dashRearZ - 0.05f},
                               {0.15f, 0.11f, 0.14f}, Material::Rubber, r.interiorTint));
        out.push_back(makePart(pose, {0.f, dashTopY - 0.11f, dashRearZ + 0.01f},
                               {0.10f, 0.045f, 0.015f}, Material::Glass, {0.65f, 0.95f, 0.85f}));

        // Raised binnacle. Bright segments and a sweeping pointer share the
        // signed solver speed. The amber reverse flag is separate from speed.
        const float drvX = r.driverEyeOffset.x;
        const Vec3 face{drvX,r.driverEyeOffset.y-.174f,r.driverEyeOffset.z+.48f};
        const Vec3 glow{2.8f,4.8f,4.2f},orange{5.4f,1.85f,.23f};
        const auto trim=[&](Vec3 p,Vec3 half,Vec3 color,Quat q=Quat{}){
            out.push_back(makePart(pose,p,half,Material::Fabric,color,Shape::Box,q));
        };
        const auto light=[&](Vec3 p,Vec3 half,Vec3 color,Quat q=Quat{}){
            out.push_back(makePart(pose,p,half,Material::Plaster,color,Shape::Box,q));
        };
        trim(face+Vec3{0,-.046f,.055f},{.174f,.117f,.054f},{.16f,.21f,.24f});
        trim(face+Vec3{0,.080f,.052f},{.185f,.009f,.065f},r.interiorTint);
        trim(face+Vec3{0,-.06f,-.003f},{.181f,.009f,.014f},r.interiorTint);
        const Vec3 dial=face+Vec3{-.084f,-.004f,-.004f};
        for(int n=0;n<=12;++n){
            const auto q=rollQuat(1.86f-n*.31f);
            light(dial+rotate(q,{0,.065f,0}),{.0017f,n%3?.004f:.008f,.002f},n>9?orange:glow,q);
        }
        const auto pointer=rollQuat(1.86f-3.72f*std::min(1.f,std::abs(speed)*3.6f/120.f));
        light(dial+rotate(pointer,{0,.026f,-.005f}),{.0026f,.029f,.002f},orange,pointer);
        constexpr int digits[]{63,6,91,79,102,109,125,7,127,111};
        constexpr int dx[]{0,1,1,0,-1,-1,0},dy[]{2,1,-1,-2,-1,1,0};
        int value=std::min(999,int(std::abs(speed)*3.6f+.5f));
        for(int i=0;i<3;++i){
            for(int j=0;j<7;++j)if(digits[value%10]&(1<<j)){
                const bool vertical=dx[j]!=0;
                light(face+Vec3{.114f-.044f*i+.015f*dx[j],.008f+.015f*dy[j],-.005f},
                      vertical?Vec3{.0028f,.012f,.002f}:Vec3{.013f,.0028f,.002f},glow);
            }
            if((value/=10)==0)break;
        }
        if(speed<-.15f)light(face+Vec3{.037f,-.036f,-.004f},{.018f,.004f,.002f},orange);
        // Louvered vents, padded door cards, grab handles and console.
        for(float s:{-1.f,1.f}){
            const Vec3 vent{s*.108f,dashTopY-.036f,dashRearZ-.024f};
            trim(vent,{.087f,.044f,.016f},r.interiorTint);
            for(int j=-2;j<=2;++j)trim(vent+Vec3{0,j*.013f,-.018f},{.076f,.003f,.004f},{.5f,.55f,.57f});
            trim({s*(beltW-.026f),hy-.107f,roofMidZ},{.032f,.142f,roofHalfZ},r.interiorTint);
            trim({s*(beltW-.079f),hy-.078f,r.driverEyeOffset.z+.12f},{.039f,.025f,.123f},r.trimTint);
            trim({s*(beltW-.067f),hy+.012f,r.driverEyeOffset.z+.22f},{.018f,.011f,.072f},r.rimTint);
        }
        trim({0,hy-.049f,r.driverEyeOffset.z+.26f},{.106f,.07f,.245f},r.trimTint);
        trim({0,hy+.07f,r.driverEyeOffset.z+.38f},{.024f,.076f,.025f},r.interiorTint,pitchQuat(.23f));
        for(float x:{-.064f,.072f})
            trim({drvX+x,hy-.18f,dashRearZ-.025f},{x<0?.045f:.028f,.052f,.015f},r.trimTint,pitchQuat(-.26f));

        // Tilted steering column + live-rotating multi-part steering wheel
        const Vec3 swCenter = r.steeringWheelOffset+Vec3{0,-.16f,-.037f};
        const Vec3 colBase{drvX, dashTopY - 0.05f, dashRearZ + 0.04f};
        out.push_back(makeStrut(pose, colBase, swCenter, 0.028f, 0.028f, Material::Rubber, r.trimTint, Shape::Cylinder));

        const float wheelTilt = 0.38f;
        const float wheelSpin = -steering * 2.45f;
        const Quat wheelPlaneQ = quatMul(pitchQuat(wheelTilt), rollQuat(wheelSpin));
        // Center horn pad
        out.push_back(makePart(pose, swCenter, {0.048f, 0.048f, 0.022f},
                               Material::Rubber, r.trimTint, Shape::Box, wheelPlaneQ));
        // 3 rotating spokes (left, right, bottom)
        out.push_back(makePart(pose, swCenter + rotate(wheelPlaneQ, {-0.075f, 0.f, 0.f}),
                               {0.055f, 0.014f, 0.012f}, Material::Metal, r.rimTint, Shape::Box, wheelPlaneQ));
        out.push_back(makePart(pose, swCenter + rotate(wheelPlaneQ, { 0.075f, 0.f, 0.f}),
                               {0.055f, 0.014f, 0.012f}, Material::Metal, r.rimTint, Shape::Box, wheelPlaneQ));
        out.push_back(makePart(pose, swCenter + rotate(wheelPlaneQ, {0.f, -0.075f, 0.f}),
                               {0.015f, 0.055f, 0.012f}, Material::Metal, r.rimTint, Shape::Box, wheelPlaneQ));
        // 16-segment open steering wheel ring so gauges remain visible through the upper opening
        constexpr float rimR = 0.145f;
        for (int seg = 0; seg < 16; ++seg) {
            const float a = (static_cast<float>(seg) + 0.5f) * (2.f * kPi / 16.f);
            const Vec3 localPt{rimR * std::cos(a), rimR * std::sin(a), 0.f};
            const Quat tangentQ = quatMul(wheelPlaneQ, rollQuat(a));
            out.push_back(makePart(pose, swCenter + rotate(wheelPlaneQ, localPt),
                                   {0.013f, 0.030f, 0.014f}, Material::Rubber, {0.58f, 0.60f, 0.63f}, Shape::Box, tangentQ));
        }

        // Overhead rearview mirror near top center of windshield (above forward sightline)
        const float mirrorY = std::max(r.driverEyeOffset.y + 0.11f, roofTopY - 0.072f);
        const float mirrorZ = roofFrontZ + 0.03f;
        out.push_back(makePart(pose, {0.f, mirrorY + 0.03f, mirrorZ + 0.015f},
                               {0.012f, 0.025f, 0.012f}, Material::Rubber, r.trimTint));
        out.push_back(makePart(pose, {0.f, mirrorY, mirrorZ},
                               {0.095f, 0.024f, 0.014f}, Material::Glass, {0.72f, 0.86f, 0.96f}));

        // Interior left/right door sills & driver/passenger seats behind eye point
        const float sillFrontZ = cowlZ - 0.06f;
        const float sillRearZ  = bPillarZ;
        if (sillFrontZ > sillRearZ + 0.10f) {
            for (float sx : {-1.f, 1.f}) {
                out.push_back(makePart(pose, {sx * (beltW - 0.025f), hy - 0.08f, 0.5f * (sillFrontZ + sillRearZ)},
                                       {0.035f, 0.10f, 0.5f * (sillFrontZ - sillRearZ)}, Material::Fabric, r.interiorTint));
            }
        }
        const float seatBackZ = r.driverEyeOffset.z - 0.17f;
        for (float sx : {-1.f, 1.f}) {
            const float seatX = sx * std::abs(drvX);
            out.push_back(makePart(pose, {seatX, hy - 0.12f, seatBackZ + 0.14f},
                                   {0.20f, 0.055f, 0.20f}, Material::Fabric, r.interiorTint));
            out.push_back(makePart(pose, {seatX, hy + 0.12f, seatBackZ},
                                   {0.19f, 0.22f, 0.045f}, Material::Fabric, r.interiorTint, Shape::Box, pitchQuat(0.14f)));
            out.push_back(makePart(pose, {seatX, roofTopY - 0.16f, seatBackZ - 0.03f},
                                   {0.10f, 0.065f, 0.038f}, Material::Fabric, r.interiorTint));
        }
        // Van rear cargo wall / bulkheads kept open in center window so backward view stays clear
        if (r.kind == VehicleClass::Van && cabBaseRearZ < bPillarZ - 0.20f) {
            const float pmZ = 0.5f * (bPillarZ + cabBaseRearZ);
            const float phZ = 0.5f * (bPillarZ - cabBaseRearZ);
            for (float sx : {-1.f, 1.f}) {
                out.push_back(makePart(pose, {sx * (0.5f * (beltW + roofW)), hy + r.cabinHeight * 0.48f, pmZ},
                                       {0.032f, r.cabinHeight * 0.46f, phZ}, Material::Metal, bodyPaint));
            }
        }
    }

    // 5. Rear Section Grammar: Open Pickup Cargo Bed OR Full-Height Tailgate/Van Doors OR Trunk/Fastback Deck
    if (r.openCargoBed) {
        const float bedFrontZ = cabBaseRearZ;
        const float bedRearZ  = -hz + 0.05f;
        const float bedMidZ   = 0.5f * (bedFrontZ + bedRearZ);
        const float bedHalfZ  = std::max(0.20f, 0.5f * (bedFrontZ - bedRearZ));
        // Recessed bedliner floor + cab bulkhead
        out.push_back(makePart(pose, {0.f, hy - 0.15f, bedMidZ},
                               {hx - 0.08f, 0.032f, bedHalfZ}, Material::Rubber, {0.22f, 0.24f, 0.27f}));
        out.push_back(makePart(pose, {0.f, hy - 0.01f, bedFrontZ - 0.03f},
                               {hx - 0.05f, 0.14f, 0.032f}, Material::Metal, bodyPaint));
        // Left & right pickup bed sidewalls + top rail caps
        for (float sx : {-1.f, 1.f}) {
            out.push_back(makePart(pose, {sx * (hx - 0.055f), hy - 0.01f, bedMidZ},
                                   {0.052f, 0.14f, bedHalfZ}, Material::Metal, bodyPaint));
            out.push_back(makePart(pose, {sx * (hx - 0.055f), hy + 0.135f, bedMidZ},
                                   {0.056f, 0.014f, bedHalfZ}, Material::Rubber, r.trimTint));
            if (r.hasBedRails) {
                out.push_back(makePart(pose, {sx * (hx - 0.06f), hy + 0.21f, bedMidZ},
                                       {0.018f, 0.018f, bedHalfZ * 0.90f}, Material::Metal, r.rimTint));
            }
        }
        // Tailgate
        out.push_back(makePart(pose, {0.f, hy - 0.01f, bedRearZ},
                               {hx - 0.05f, 0.14f, 0.038f}, Material::Metal, bodyPaint));
    } else if (!r.fullHeightRear) {
        // Stepped trunk deck (Sedan), tapered fastback deck + spoiler (Coupe), or compact hatch shelf (Hatchback)
        const float deckFrontZ = cabBaseRearZ + 0.04f;
        const float deckRearZ  = -hz + 0.03f;
        if (deckFrontZ > deckRearZ + 0.06f) {
            const float dmZ = 0.5f * (deckFrontZ + deckRearZ);
            const float dhZ = 0.5f * (deckFrontZ - deckRearZ);
            const float deckSlope = (r.kind == VehicleClass::Coupe) ? -0.08f : -0.03f;
            out.push_back(makePart(pose, {0.f, hy + 0.015f, dmZ},
                                   {hx - 0.045f, 0.038f, dhZ}, Material::Metal, bodyPaint, Shape::Box, pitchQuat(deckSlope)));
            if (r.hasSpoilerOrVisor && (r.kind == VehicleClass::Coupe || r.kind == VehicleClass::Hatchback)) {
                out.push_back(makePart(pose, {0.f, hy + 0.085f, deckRearZ + 0.06f},
                                       {hx * 0.84f, 0.018f, 0.055f}, Material::Metal, cladTint, Shape::Box, pitchQuat(0.14f)));
            }
        }
    } else if (r.kind == VehicleClass::Van) {
        // Van twin rear barn-door center seam & hinges
        out.push_back(makePart(pose, {0.f, hy + r.cabinHeight * 0.45f, -hz - 0.005f},
                               {0.014f, r.cabinHeight * 0.45f, 0.012f}, Material::Rubber, r.trimTint));
    }

    // Rear bumper, license plate recess & brake/taillight clusters
    const Quat rearBumpQ = rollQuat(dmg * 0.065f);
    out.push_back(makePart(pose, {0.f, -hy * 0.50f - dmg * 0.015f, -hz - r.bumperDepth * 0.45f},
                           {hx + 0.012f, 0.085f, r.bumperDepth * 0.65f}, Material::Rubber, cladTint, Shape::Box, rearBumpQ));
    out.push_back(makePart(pose, {0.f, 0.01f, -hz - 0.008f},
                           {0.19f, 0.052f, 0.012f}, Material::Plaster, {0.92f, 0.94f, 0.90f}));
    const Vec3 tailTint = braking ? Vec3{3.5f, 0.16f, 0.08f} : Vec3{0.78f, 0.12f, 0.08f};
    const float tailX = hx * 0.74f;
    const float tailH = (r.kind == VehicleClass::Van || r.kind == VehicleClass::SUV || r.kind == VehicleClass::Pickup) ? 0.105f : 0.065f;
    for (float sx : {-1.f, 1.f}) {
        out.push_back(makePart(pose, {sx * tailX, 0.055f, -hz - 0.010f},
                               {0.145f, tailH, 0.024f}, Material::Plaster, tailTint));
    }

    // 6. Four Suspended Wheels, Tires & Parametric Rims
    const float defaultTravel = r.suspensionRest * 0.64f;
    const float rimRatio = (r.kind == VehicleClass::Coupe) ? 0.65f
                         : (r.kind == VehicleClass::SUV || r.kind == VehicleClass::Pickup) ? 0.50f : 0.58f;
    for (int i = 0; i < 4; ++i) {
        Vec3 mount = r.wheelMounts[i];
        mount.y -= travel ? travel[i] : defaultTravel;
        const Quat steerQ = yawRotation(i < 2 ? steering : 0.f);
        const Quat rolling=quatMul(steerQ,pitchQuat(wheelAngle?wheelAngle[i]:0.f));
        const Quat axle = quatMul(rolling, {0.f, 0.f, 0.70710678f, 0.70710678f});
        // Tire carcass
        out.push_back(makePart(pose, mount, {r.wheelRadius, r.wheelWidth, r.wheelRadius},
                               Material::Rubber, {0.72f, 0.76f, 0.80f}, Shape::Cylinder, axle));
        // Alloy or steel rim cylinder
        const float rimR = r.wheelRadius * rimRatio;
        out.push_back(makePart(pose, mount, {rimR, r.wheelWidth + 0.008f, rimR},
                               Material::Metal, r.rimTint, Shape::Cylinder, axle));
        // Center hubcap / spoke bar detail on outer wheel face
        const float outerSign = (i & 1) ? 1.f : -1.f;
        const Vec3 outerFace = mount + rotate(steerQ, {outerSign * (r.wheelWidth + 0.006f), 0.f, 0.f});
        // One enamel index and three contrasting spokes make signed roll visible.
        const auto cap=mount+rotate(steerQ,{outerSign*(r.wheelWidth+.023f),0,0});
        for(int spoke=0;spoke<3;++spoke){
            const auto q=quatMul(rolling,pitchQuat(spoke*2.f*kPi/3.f));
            out.push_back(makePart(pose,cap+rotate(q,{0,rimR*.51f,0}),
                {.012f,rimR*.46f,.018f},Material::Metal,{1.22f,1.25f,1.27f},Shape::Box,q));
        }
        out.push_back(makePart(pose,cap+rotate(rolling,{0,r.wheelRadius*.79f,0}),
            {.013f,.021f,.048f},Material::Plaster,{1.48f,.97f,.32f},Shape::Box,rolling));
        if (r.rimStyle == 1u) {
            out.push_back(makePart(pose, outerFace, {rimR * 0.48f, 0.010f, rimR * 0.48f},
                                   Material::Metal, {0.92f, 0.95f, 0.98f}, Shape::Cylinder, axle));
        } else {
            out.push_back(makePart(pose, outerFace, {0.010f, rimR * 0.86f, 0.026f},
                                   Material::Metal, {0.92f, 0.95f, 0.98f}, Shape::Box, rolling));
            out.push_back(makePart(pose, outerFace, {0.010f, 0.026f, rimR * 0.86f},
                                   Material::Metal, {0.92f, 0.95f, 0.98f}, Shape::Box, rolling));
        }
    }
}

} // namespace cg
