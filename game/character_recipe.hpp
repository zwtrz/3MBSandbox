#pragma once
#include "recipes.hpp"
#include "scene.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

namespace cg {

enum class Occupation : unsigned {
    Clerk = 0,
    Keeper,
    Shopkeeper,
    Mechanic,
    Chef,
    Courier,
    WarehouseWorker,
    Resident
};

enum class BodyBuild : unsigned {
    Slim = 0,
    Average,
    Broad,
    Stocky
};

enum class HairStyle : unsigned {
    Bald = 0,
    ShortCrop,
    SidePart,
    SweptBack,
    Bun,
    CurlyCap,
    Bob,
    Ponytail
};

enum class GarmentStyle : unsigned {
    ShirtTrousers = 0,
    JacketTrousers,
    LongCoat,
    VestShirt,
    ShopApron,
    Coveralls,
    TunicSkirt,
    WorkVest
};

enum class Accessory : unsigned {
    None = 0,
    Cap,
    BrimHat,
    Beanie,
    ChefToque,
    HardHat,
    Satchel,
    ToolBelt
};

enum class CharAnim : unsigned {
    Idle = 0,
    Walk,
    Run,
    Sit,
    Carry,
    Interact,
    VehicleSeated,
    ReactFlinch,
    ToolWork
};

struct CharacterRecipe {
    Occupation occupation{Occupation::Resident};
    BodyBuild build{BodyBuild::Average};
    HairStyle hairStyle{HairStyle::ShortCrop};
    GarmentStyle garment{GarmentStyle::ShirtTrousers};
    Accessory headwear{Accessory::None};
    Accessory gear{Accessory::None};
    bool hasGlasses{};
    bool hasBeard{};

    // Adult anthropometric dimensions (metres); standing sole-to-crown equals height.
    float height{1.74f};          // [1.58, 1.92]
    float maturity{0.30f};        // [0, 1] adult age presentation (graying, subtle posture)
    float postureStoop{0.015f};   // subtle resting spine forward lean (radians)

    float ankleHeight{0.070f};
    float shinLength{0.415f};
    float thighLength{0.425f};
    float pelvisHeight{0.135f};
    float torsoLength{0.430f};
    float neckLength{0.045f};

    Vec3 pelvisHalf{0.155f, 0.085f, 0.105f};
    Vec3 torsoHalf{0.175f, 0.215f, 0.112f};
    Vec3 headHalf{0.096f, 0.110f, 0.102f};
    Vec3 footHalf{0.052f, 0.035f, 0.118f};

    float hipOffset{0.095f};
    float shoulderOffset{0.215f};
    float shoulderDrop{0.038f};
    float upperArmLength{0.305f};
    float forearmLength{0.260f};
    float upperArmRadius{0.048f};
    float forearmRadius{0.040f};
    float thighRadius{0.068f};
    float shinRadius{0.052f};

    float noseLength{0.030f};
    float browTilt{0.0f};

    // Linear RGB multipliers tuned for cg::render::palette materials.
    Vec3 skinTint{0.92f, 0.76f, 0.66f};
    Vec3 hairTint{0.22f, 0.16f, 0.12f};
    Vec3 primaryTint{0.52f, 0.68f, 0.84f};
    Vec3 secondaryTint{0.95f, 0.94f, 0.90f};
    Vec3 trouserTint{0.36f, 0.40f, 0.48f};
    Vec3 shoeTint{1.25f, 1.05f, 0.88f};
    Vec3 accentTint{0.88f, 0.72f, 0.36f};

    constexpr float standingHipHeight() const {
        return ankleHeight + shinLength + thighLength;
    }
    constexpr float strideReferenceLength() const {
        return (thighLength + shinLength) * 1.58f;
    }
};

// Hierarchical articulated joint state (rotations are local to each parent bone).
struct CharacterPose {
    Vec3 pelvisOffset{0.f, 0.91f, 0.f}; // character-local offset above feetPos
    Quat pelvisRot{0.f, 0.f, 0.f, 1.f};
    Quat torsoRot{0.f, 0.f, 0.f, 1.f};
    Quat headRot{0.f, 0.f, 0.f, 1.f};
    std::array<Quat, 2> upperArmRot{{{0.f, 0.f, 0.f, 1.f}, {0.f, 0.f, 0.f, 1.f}}}; // 0=Left(-X), 1=Right(+X)
    std::array<Quat, 2> forearmRot{{{0.f, 0.f, 0.f, 1.f}, {0.f, 0.f, 0.f, 1.f}}};
    std::array<Quat, 2> thighRot{{{0.f, 0.f, 0.f, 1.f}, {0.f, 0.f, 0.f, 1.f}}};
    std::array<Quat, 2> shinRot{{{0.f, 0.f, 0.f, 1.f}, {0.f, 0.f, 0.f, 1.f}}};
    std::array<Quat, 2> footRot{{{0.f, 0.f, 0.f, 1.f}, {0.f, 0.f, 0.f, 1.f}}};
    CharAnim activeAnim{CharAnim::Idle};
    float expressionTension{0.f}; // [0, 1] subtle brow/posture tension for flinch/work
};

// World-space forward-kinematics solution of all joints for rendering and connectivity verification.
struct CharacterSkeleton {
    Pose root{};
    Pose pelvis{};
    Vec3 waistJoint{};
    Pose torso{};
    Vec3 neckJoint{};
    Pose headFrame{};
    Vec3 headCenter{};
    Vec3 crownPoint{};

    std::array<Vec3, 2> shoulderJoint{};
    std::array<Quat, 2> upperArmWorldRot{};
    std::array<Vec3, 2> elbowJoint{};
    std::array<Quat, 2> forearmWorldRot{};
    std::array<Vec3, 2> wristJoint{};

    std::array<Vec3, 2> hipJoint{};
    std::array<Quat, 2> thighWorldRot{};
    std::array<Vec3, 2> kneeJoint{};
    std::array<Quat, 2> shinWorldRot{};
    std::array<Vec3, 2> ankleJoint{};
    std::array<Quat, 2> footWorldRot{};
    std::array<Vec3, 2> solePoint{};

    Pose carrySocket{};
};

struct AnimInput {
    CharAnim state{CharAnim::Idle};
    float speed{0.f};       // horizontal ground speed (m/s)
    float turnRate{0.f};    // yaw angular velocity (rad/s)
    float phase{0.f};       // continuous locomotion / work cycle phase (radians)
    float stateTime{0.f};   // time spent in current state (seconds)
    float lookYaw{0.f};     // target relative yaw (radians, +right / -left)
    float lookPitch{0.f};   // target relative pitch (radians, +up / -down)
    float sitHeight{0.46f}; // seat top height above feetPos.y (metres)
    bool carrying{false};
};

namespace detail {

inline Quat quatNormalize(Quat q) {
    const float n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (n2 <= 1e-12f) return {0.f, 0.f, 0.f, 1.f};
    const float inv = 1.f / std::sqrt(n2);
    return {q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

inline Quat quatMul(Quat a, Quat b) {
    const Vec3 av{a.x, a.y, a.z}, bv{b.x, b.y, b.z};
    const Vec3 v = av * b.w + bv * a.w + cross(av, bv);
    return quatNormalize({v.x, v.y, v.z, a.w * b.w - dot(av, bv)});
}

inline Quat quatAxisAngle(Vec3 axis, float radians) {
    const float half = radians * 0.5f;
    const float s = std::sin(half);
    return {axis.x * s, axis.y * s, axis.z * s, std::cos(half)};
}

inline float unitFloat(unsigned bits) {
    return static_cast<float>(bits & 0x00ffffffu) / static_cast<float>(0x00ffffffu);
}

struct CharacterAppearance {
    float jawWidth{1.f};
    float hairVolume{1.f};
    float hairLength{1.f};
    float garmentFit{1.f};
    float hemLength{1.f};
};

inline CharacterAppearance characterAppearance(unsigned seed, Id id) {
    return {
        0.88f + 0.24f * unitFloat(recipe::draw(seed, id, recipe::Build, 9)),
        0.93f + 0.17f * unitFloat(recipe::draw(seed, id, recipe::Build, 10)),
        0.83f + 0.34f * unitFloat(recipe::draw(seed, id, recipe::Build, 11)),
        0.92f + 0.16f * unitFloat(recipe::draw(seed, id, recipe::Wardrobe, 3)),
        0.82f + 0.36f * unitFloat(recipe::draw(seed, id, recipe::Wardrobe, 4)),
    };
}

inline Vec3 lerpVec3(Vec3 a, Vec3 b, float t) {
    return a + (b - a) * std::clamp(t, 0.f, 1.f);
}

} // namespace detail

inline CharacterRecipe makeCharacterRecipe(unsigned seed, Id npcId, Occupation occ) {
    using detail::lerpVec3;
    using detail::unitFloat;

    CharacterRecipe r{};
    r.occupation = occ;

    // 1. Build stream: anthropometry, body build, facial proportions, age, hair structure.
    const unsigned b0 = recipe::draw(seed, npcId, recipe::Build, 0);
    const unsigned b1 = recipe::draw(seed, npcId, recipe::Build, 1);
    const unsigned b2 = recipe::draw(seed, npcId, recipe::Build, 2);
    const unsigned b3 = recipe::draw(seed, npcId, recipe::Build, 3);
    const unsigned b4 = recipe::draw(seed, npcId, recipe::Build, 4);
    const unsigned b5 = recipe::draw(seed, npcId, recipe::Build, 5);
    const unsigned b6 = recipe::draw(seed, npcId, recipe::Build, 6);

    // Triangular-blended distribution across [1.58, 1.92] m with rich per-ID spread.
    const float hA = unitFloat(b0);
    const float hB = unitFloat(b1);
    const float hMix = 0.65f * hA + 0.35f * hB;
    r.height = std::clamp(1.58f + 0.34f * hMix, 1.58f, 1.92f);

    // Occupation-weighted build tendencies while allowing every occupation varied builds.
    unsigned buildPick = (b1 >> 24) % 4u;
    if ((occ == Occupation::WarehouseWorker || occ == Occupation::Mechanic) && ((b2 & 3u) == 0u)) {
        buildPick = 2u + ((b2 >> 2) & 1u); // Broad or Stocky
    } else if (occ == Occupation::Courier && ((b2 & 3u) == 0u)) {
        buildPick = (b2 >> 2) & 1u; // Slim or Average
    }
    r.build = static_cast<BodyBuild>(buildPick);

    r.maturity = unitFloat(b2);
    r.postureStoop = 0.008f + 0.055f * std::max(0.f, r.maturity - 0.35f);

    constexpr HairStyle kHairPool[] = {
        HairStyle::ShortCrop, HairStyle::SidePart, HairStyle::SweptBack, HairStyle::Bun,
        HairStyle::CurlyCap,  HairStyle::Bob,      HairStyle::Ponytail,  HairStyle::Bald
    };
    r.hairStyle = kHairPool[b3 % 8u];
    r.hasGlasses = ((b4 & 7u) == 0u) || (occ == Occupation::Clerk && ((b4 & 3u) == 0u));
    r.hasBeard = (r.hairStyle != HairStyle::Bun && r.hairStyle != HairStyle::Bob &&
                  r.hairStyle != HairStyle::Ponytail) && ((b4 >> 4) % 4u == 0u);

    // Exact vertical chain summing to r.height:
    // ankleHeight + shinLength + thighLength + pelvisHeight + torsoLength + neckLength + 2*headHalf.y == height
    const float H = r.height;
    const float legBias = (unitFloat(b5) - 0.5f) * 0.022f; // subtle long-legged vs long-torso variation
    const float headDiameter = H * (0.128f + 0.008f * (unitFloat(b6) - 0.5f));
    r.headHalf = {
        headDiameter * (0.40f + 0.08f * unitFloat(recipe::draw(seed, npcId, recipe::Build, 7))),
        headDiameter * 0.50f,
        headDiameter * (0.43f + 0.06f * unitFloat(recipe::draw(seed, npcId, recipe::Build, 8)))
    };
    r.ankleHeight = H * 0.040f;
    r.shinLength = H * (0.238f + legBias * 0.5f);
    r.thighLength = H * (0.244f + legBias * 0.5f);
    r.pelvisHeight = H * 0.078f;
    r.neckLength = H * 0.026f;
    r.torsoLength = std::max(0.32f, H - (r.ankleHeight + r.shinLength + r.thighLength +
                                         r.pelvisHeight + r.neckLength + 2.f * r.headHalf.y));

    float widthScale = 1.0f;
    float hipWidthScale = 1.0f;
    float limbScale = 1.0f;
    float depthScale = 1.0f;
    switch (r.build) {
        case BodyBuild::Slim:
            widthScale = 0.87f; hipWidthScale = 0.89f; limbScale = 0.86f; depthScale = 0.88f;
            break;
        case BodyBuild::Average:
            widthScale = 1.00f; hipWidthScale = 1.00f; limbScale = 1.00f; depthScale = 1.00f;
            break;
        case BodyBuild::Broad:
            widthScale = 1.17f; hipWidthScale = 1.03f; limbScale = 1.12f; depthScale = 1.08f;
            break;
        case BodyBuild::Stocky:
            widthScale = 1.13f; hipWidthScale = 1.16f; limbScale = 1.16f; depthScale = 1.18f;
            break;
    }
    const float microBuild = 0.96f + 0.08f * unitFloat(b5 >> 4);
    widthScale *= microBuild;
    limbScale *= microBuild;

    const float hScale = H / 1.74f;
    r.torsoHalf = {0.168f * hScale * widthScale, r.torsoLength * 0.50f, 0.106f * hScale * depthScale};
    r.pelvisHalf = {0.148f * hScale * hipWidthScale, r.pelvisHeight * 0.62f, 0.100f * hScale * depthScale};
    r.upperArmRadius = 0.046f * hScale * limbScale;
    r.forearmRadius = 0.038f * hScale * limbScale;
    r.thighRadius = 0.065f * hScale * limbScale;
    r.shinRadius = 0.050f * hScale * limbScale;

    r.hipOffset = r.pelvisHalf.x * 0.60f;
    r.shoulderOffset = r.torsoHalf.x + r.upperArmRadius * 0.68f;
    r.shoulderDrop = r.torsoLength * 0.10f;
    r.upperArmLength = H * 0.176f;
    r.forearmLength = H * 0.150f;
    r.footHalf = {0.048f * hScale * std::sqrt(limbScale), r.ankleHeight * 0.50f, 0.118f * hScale};
    r.noseLength = 0.024f + 0.012f * unitFloat(b6 >> 3);
    r.browTilt = (unitFloat(b6 >> 8) - 0.5f) * 0.08f;

    // 2. Wardrobe stream: occupational clothing layers, headwear, and functional accessories.
    const unsigned w0 = recipe::draw(seed, npcId, recipe::Wardrobe, 0);
    const unsigned w1 = recipe::draw(seed, npcId, recipe::Wardrobe, 1);
    const unsigned w2 = recipe::draw(seed, npcId, recipe::Wardrobe, 2);

    switch (occ) {
        case Occupation::Clerk: {
            constexpr GarmentStyle opts[] = {GarmentStyle::VestShirt, GarmentStyle::JacketTrousers, GarmentStyle::LongCoat};
            r.garment = opts[w0 % 3u];
            r.headwear = (w1 % 4u == 0u) ? Accessory::Cap : Accessory::None;
            r.gear = (w2 % 2u == 0u) ? Accessory::Satchel : Accessory::None;
            break;
        }
        case Occupation::Keeper: {
            constexpr GarmentStyle opts[] = {GarmentStyle::WorkVest, GarmentStyle::LongCoat, GarmentStyle::JacketTrousers};
            r.garment = opts[w0 % 3u];
            constexpr Accessory hats[] = {Accessory::Cap, Accessory::BrimHat, Accessory::Beanie, Accessory::None};
            r.headwear = hats[w1 % 4u];
            r.gear = (w2 % 2u == 0u) ? Accessory::ToolBelt : Accessory::Satchel;
            break;
        }
        case Occupation::Shopkeeper: {
            constexpr GarmentStyle opts[] = {GarmentStyle::ShopApron, GarmentStyle::VestShirt, GarmentStyle::JacketTrousers, GarmentStyle::TunicSkirt};
            r.garment = opts[w0 % 4u];
            r.headwear = (w1 % 5u == 0u) ? Accessory::Cap : Accessory::None;
            r.gear = Accessory::None;
            break;
        }
        case Occupation::Mechanic: {
            constexpr GarmentStyle opts[] = {GarmentStyle::Coveralls, GarmentStyle::WorkVest, GarmentStyle::ShopApron};
            r.garment = opts[w0 % 3u];
            constexpr Accessory hats[] = {Accessory::Cap, Accessory::Beanie, Accessory::None};
            r.headwear = hats[w1 % 3u];
            r.gear = Accessory::ToolBelt;
            break;
        }
        case Occupation::Chef: {
            constexpr GarmentStyle opts[] = {GarmentStyle::ShopApron, GarmentStyle::VestShirt};
            r.garment = opts[w0 % 2u];
            r.headwear = (w1 % 3u != 0u) ? Accessory::ChefToque : Accessory::Cap;
            r.gear = Accessory::None;
            break;
        }
        case Occupation::Courier: {
            constexpr GarmentStyle opts[] = {GarmentStyle::JacketTrousers, GarmentStyle::WorkVest, GarmentStyle::ShirtTrousers};
            r.garment = opts[w0 % 3u];
            constexpr Accessory hats[] = {Accessory::Cap, Accessory::Beanie, Accessory::None};
            r.headwear = hats[w1 % 3u];
            r.gear = Accessory::Satchel;
            break;
        }
        case Occupation::WarehouseWorker: {
            constexpr GarmentStyle opts[] = {GarmentStyle::WorkVest, GarmentStyle::Coveralls, GarmentStyle::ShirtTrousers};
            r.garment = opts[w0 % 3u];
            r.headwear = (w1 % 3u != 0u) ? Accessory::HardHat : Accessory::Cap;
            r.gear = (w2 % 2u == 0u) ? Accessory::ToolBelt : Accessory::None;
            break;
        }
        case Occupation::Resident:
        default: {
            constexpr GarmentStyle opts[] = {
                GarmentStyle::ShirtTrousers, GarmentStyle::JacketTrousers, GarmentStyle::LongCoat,
                GarmentStyle::VestShirt,     GarmentStyle::TunicSkirt
            };
            r.garment = opts[w0 % 5u];
            constexpr Accessory hats[] = {
                Accessory::None, Accessory::None, Accessory::Cap, Accessory::BrimHat, Accessory::Beanie
            };
            r.headwear = hats[w1 % 5u];
            r.gear = (w2 % 4u == 0u) ? Accessory::Satchel : Accessory::None;
            break;
        }
    }

    // 3. Paint stream: skin, hair (with age graying), and multi-layer fabric palettes.
    const unsigned p0 = recipe::draw(seed, npcId, recipe::Paint, 0);
    const unsigned p1 = recipe::draw(seed, npcId, recipe::Paint, 1);
    const unsigned p2 = recipe::draw(seed, npcId, recipe::Paint, 2);
    const unsigned p3 = recipe::draw(seed, npcId, recipe::Paint, 3);
    const unsigned p4 = recipe::draw(seed, npcId, recipe::Paint, 4);
    const unsigned p5 = recipe::draw(seed, npcId, recipe::Paint, 5);

    // Multipliers against Material::Plaster {0.660, 0.606, 0.491} for diverse natural human skin tones.
    constexpr Vec3 kSkinTones[] = {
        {1.18f, 1.00f, 0.96f}, // fair warm
        {1.08f, 0.92f, 0.85f}, // light peach
        {0.96f, 0.81f, 0.72f}, // medium olive
        {0.84f, 0.69f, 0.58f}, // warm tan
        {0.68f, 0.53f, 0.44f}, // bronze brown
        {0.50f, 0.38f, 0.32f}, // rich umber
        {0.36f, 0.27f, 0.23f}  // deep espresso
    };
    const Vec3 baseSkin = kSkinTones[p0 % 7u];
    const float skinVar = 0.95f + 0.10f * unitFloat(p0 >> 4);
    r.skinTint = baseSkin * skinVar;

    // Hair multipliers against Material::Fabric {0.291, 0.262, 0.223}.
    constexpr Vec3 kHairTones[] = {
        {0.18f, 0.16f, 0.16f}, // jet black
        {0.34f, 0.25f, 0.19f}, // dark espresso brown
        {0.58f, 0.40f, 0.26f}, // chestnut brown
        {0.88f, 0.50f, 0.26f}, // auburn copper
        {1.32f, 1.08f, 0.68f}, // sandy blonde
        {0.72f, 0.56f, 0.38f}  // ash brown
    };
    const Vec3 baseHair = kHairTones[p1 % 6u];
    const float grayFactor = std::clamp((r.maturity - 0.52f) * 1.85f, 0.f, 0.88f);
    r.hairTint = lerpVec3(baseHair, Vec3{1.42f, 1.44f, 1.50f}, grayFactor);

    // Clothing palettes against Material::Fabric {0.291, 0.262, 0.223}.
    constexpr Vec3 kOuterPalette[] = {
        {0.46f, 0.78f, 0.94f}, // coastal cerulean
        {0.38f, 0.60f, 0.92f}, // slate cobalt
        {0.94f, 0.56f, 0.38f}, // terracotta rust
        {0.54f, 0.76f, 0.50f}, // sage olive
        {0.96f, 0.74f, 0.34f}, // ochre mustard
        {0.72f, 0.44f, 0.48f}, // burgundy wine
        {0.44f, 0.48f, 0.54f}, // charcoal wool
        {0.86f, 0.78f, 0.64f}, // tan canvas
        {0.34f, 0.68f, 0.64f}, // teal spruce
        {0.62f, 0.54f, 0.78f}  // muted plum
    };
    constexpr Vec3 kShirtPalette[] = {
        {1.36f, 1.34f, 1.30f}, // crisp off-white
        {1.12f, 1.22f, 1.34f}, // palechambray blue
        {1.26f, 1.18f, 1.02f}, // warm linen cream
        {0.88f, 0.96f, 0.86f}, // soft mint flannel
        {1.18f, 0.92f, 0.86f}, // faded rose oxford
        {0.72f, 0.76f, 0.82f}  // heather gray
    };
    constexpr Vec3 kTrouserPalette[] = {
        {0.32f, 0.38f, 0.52f}, // indigo denim
        {0.34f, 0.35f, 0.38f}, // charcoal slacks
        {0.64f, 0.54f, 0.42f}, // khaki chinos
        {0.42f, 0.34f, 0.28f}, // espresso corduroys
        {0.36f, 0.44f, 0.38f}, // olive work pants
        {0.48f, 0.52f, 0.60f}  // faded slate
    };
    constexpr Vec3 kShoePalette[] = {
        {1.10f, 0.95f, 0.82f}, // dark brown leather (against Rubber/Wood)
        {0.85f, 0.88f, 0.92f}, // black rubber boot
        {1.65f, 1.15f, 0.78f}, // tan work boot
        {1.30f, 0.78f, 0.68f}  // oxblood shoe
    };

    r.primaryTint = kOuterPalette[p2 % 10u];
    r.secondaryTint = kShirtPalette[p3 % 6u];
    r.trouserTint = kTrouserPalette[p4 % 6u];
    r.shoeTint = kShoePalette[p5 % 4u];
    r.accentTint = kOuterPalette[(p2 + 3u + (p5 & 3u)) % 10u];

    // Occupational signature overrides where appropriate.
    if (occ == Occupation::Chef) {
        r.secondaryTint = {1.48f, 1.48f, 1.46f}; // chef jacket white
        r.accentTint = {1.50f, 1.50f, 1.48f};    // white toque / apron
    } else if (occ == Occupation::WarehouseWorker) {
        r.accentTint = {1.52f, 1.08f, 0.28f};    // high-vis amber/yellow safety hat & vest trim
    } else if (occ == Occupation::Mechanic && r.garment == GarmentStyle::Coveralls) {
        constexpr Vec3 kCoverallTones[] = {
            {0.34f, 0.48f, 0.68f}, {0.38f, 0.52f, 0.44f}, {0.56f, 0.46f, 0.38f}
        };
        r.primaryTint = kCoverallTones[p2 % 3u];
        r.trouserTint = r.primaryTint;
    }

    // Preserve iconic recognizable palettes for the three canonical starter/regional NPC IDs.
    if (npcId == 0xff00000000000010ull) { // Gameplay::clerkId
        r.primaryTint = {0.48f, 0.86f, 0.98f};
    } else if (npcId == 0xff00000000000012ull) { // Gameplay::relayKeeperId
        r.primaryTint = {1.06f, 0.76f, 0.34f};
    } else if (npcId == 0xff00000000000015ull) { // Gameplay::blueCottageOwnerId (Mara)
        r.primaryTint = {0.38f, 0.66f, 0.98f};
    }

    return r;
}

inline CharacterSkeleton solveSkeleton(Vec3 feetPos, float yaw, const CharacterRecipe& recipe,
                                       const CharacterPose& pose) {
    using detail::quatMul;

    CharacterSkeleton s{};
    s.root = {feetPos, yawRotation(yaw)};
    s.pelvis = {
        s.root.p + rotate(s.root.q, pose.pelvisOffset),
        quatMul(s.root.q, pose.pelvisRot)
    };
    s.waistJoint = s.pelvis.p + rotate(s.pelvis.q, {0.f, recipe.pelvisHeight, 0.f});
    s.torso = {
        s.waistJoint,
        quatMul(s.pelvis.q, pose.torsoRot)
    };
    s.neckJoint = s.torso.p + rotate(s.torso.q, {0.f, recipe.torsoLength, 0.f});
    s.headFrame = {
        s.neckJoint,
        quatMul(s.torso.q, pose.headRot)
    };
    s.headCenter = s.headFrame.p + rotate(s.headFrame.q, {0.f, recipe.neckLength + recipe.headHalf.y, 0.f});
    s.crownPoint = s.headCenter + rotate(s.headFrame.q, {0.f, recipe.headHalf.y, 0.f});

    for (unsigned side = 0; side < 2; ++side) {
        const float sign = (side == 0) ? -1.f : 1.f; // 0 = Left (-X), 1 = Right (+X)

        s.shoulderJoint[side] = s.torso.p + rotate(s.torso.q, {
            sign * recipe.shoulderOffset,
            recipe.torsoLength - recipe.shoulderDrop,
            0.f
        });
        s.upperArmWorldRot[side] = quatMul(s.torso.q, pose.upperArmRot[side]);
        s.elbowJoint[side] = s.shoulderJoint[side] +
                             rotate(s.upperArmWorldRot[side], {0.f, -recipe.upperArmLength, 0.f});
        s.forearmWorldRot[side] = quatMul(s.upperArmWorldRot[side], pose.forearmRot[side]);
        s.wristJoint[side] = s.elbowJoint[side] +
                             rotate(s.forearmWorldRot[side], {0.f, -recipe.forearmLength, 0.f});

        s.hipJoint[side] = s.pelvis.p + rotate(s.pelvis.q, {sign * recipe.hipOffset, 0.f, 0.f});
        s.thighWorldRot[side] = quatMul(s.pelvis.q, pose.thighRot[side]);
        s.kneeJoint[side] = s.hipJoint[side] +
                            rotate(s.thighWorldRot[side], {0.f, -recipe.thighLength, 0.f});
        s.shinWorldRot[side] = quatMul(s.thighWorldRot[side], pose.shinRot[side]);
        s.ankleJoint[side] = s.kneeJoint[side] +
                             rotate(s.shinWorldRot[side], {0.f, -recipe.shinLength, 0.f});
        s.footWorldRot[side] = quatMul(s.shinWorldRot[side], pose.footRot[side]);
        s.solePoint[side] = s.ankleJoint[side] +
                            rotate(s.footWorldRot[side], {0.f, -recipe.ankleHeight, 0.f});
    }

    const Vec3 midHands = (s.wristJoint[0] + s.wristJoint[1]) * 0.5f;
    s.carrySocket = {
        midHands + rotate(s.torso.q, {0.f, 0.02f, 0.08f}),
        s.torso.q
    };
    return s;
}

CharacterPose evaluateCharacterPose(const CharacterRecipe& recipe, const AnimInput& input);

void emitCharacter(std::vector<Entity>& out, Vec3 feetPos, float yaw,
                   const CharacterRecipe& recipe, const CharacterPose& pose,
                   std::optional<Entity> carriedProp = std::nullopt);

void emitCharacterLod(std::vector<Entity>& out, Vec3 feetPos, float yaw,
                      const CharacterRecipe& recipe, const CharacterPose& pose);

void drawCitizen(std::vector<Entity>& out,unsigned seed,Id id,Occupation job,Vec3 origin,
                 Vec3 viewer,float yaw,AnimInput anim);

} // namespace cg
