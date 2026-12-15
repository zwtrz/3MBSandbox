#include "viewmodel.hpp"
#include "recipes.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace cg {
namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kHalfPi = kPi * 0.5f;

enum class EquipmentKind : unsigned { Marker=1, Mallet=3, GlazingTool=5 };
struct EquipmentSpec { Vec3 gripOffset; };
struct EquipmentPoseParams { float primaryPhase{},reloadPhase{}; };
constexpr auto kEquipmentStream=recipe::Equipment;
constexpr Quat quatMul(Quat a, Quat b) noexcept {
    return {
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

inline Quat quatNormalize(Quat q) noexcept {
    const float n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (n2 <= 1e-12f) return {0.f, 0.f, 0.f, 1.f};
    const float inv = 1.f / std::sqrt(n2);
    return {q.x * inv, q.y * inv, q.z * inv, q.w * inv};
}

inline Quat quatAxisAngle(Vec3 axis, float radians) noexcept {
    const Vec3 u = unit(axis);
    const float halfAngle = radians * 0.5f;
    const float s = std::sin(halfAngle);
    return quatNormalize({u.x * s, u.y * s, u.z * s, std::cos(halfAngle)});
}

inline Quat quatEulerXYZ(float pitchX, float yawY, float rollZ) noexcept {
    const Quat qx{std::sin(pitchX * 0.5f), 0.f, 0.f, std::cos(pitchX * 0.5f)};
    const Quat qy{0.f, std::sin(yawY * 0.5f), 0.f, std::cos(yawY * 0.5f)};
    const Quat qz{0.f, 0.f, std::sin(rollZ * 0.5f), std::cos(rollZ * 0.5f)};
    return quatNormalize(quatMul(qy, quatMul(qx, qz)));
}

inline ViewModelPart transformViewModelPart(const ViewModelPart& local, Vec3 rigOrigin, Quat rigRot) noexcept {
    return {
        local.shape,
        local.material,
        rigOrigin + rotate(rigRot, local.offset),
        local.half,
        local.tint,
        quatNormalize(quatMul(rigRot, local.rotation))
    };
}

constexpr float clamp01(float v) noexcept {
    return v < 0.f ? 0.f : (v > 1.f ? 1.f : v);
}

constexpr float lerp(float a, float b, float t) noexcept {
    return a + (b - a) * t;
}

constexpr Vec3 lerpVec3(Vec3 a, Vec3 b, float t) noexcept {
    return {lerp(a.x, b.x, t), lerp(a.y, b.y, t), lerp(a.z, b.z, t)};
}
float recipeUnit(unsigned seed, EquipmentKind kind, recipe::Stream stream, unsigned field) noexcept {
    const unsigned raw = recipe::draw(seed, static_cast<Id>(kind) + 0x7100ull, stream, field);
    return static_cast<float>(raw & 0xffffu) / 65535.f;
}

float recipeSigned(unsigned seed, EquipmentKind kind, unsigned field) noexcept {
    return recipeUnit(seed, kind, kEquipmentStream, field) * 2.f - 1.f;
}

// Rotates local +Y (0, 1, 0) onto unit vector dir.
Quat quatFromUnitYTo(Vec3 dir) noexcept {
    const Vec3 d = unit(dir);
    if (d.y > 0.9999f) return {0.f, 0.f, 0.f, 1.f};
    if (d.y < -0.9999f) return {0.f, 0.f, 1.f, 0.f};
    // cross((0,1,0), d) = (d.z, 0, -d.x), dot = d.y
    const float w = std::sqrt((1.f + d.y) * 0.5f);
    const float inv2w = 0.5f / w;
    return quatNormalize({d.z * inv2w, 0.f, -d.x * inv2w, w});
}

ViewModelPart makeSegmentPart(
    Shape shape,
    Material mat,
    Vec3 a,
    Vec3 b,
    float radiusX,
    float radiusZ,
    Vec3 tint) noexcept {
    const Vec3 delta = b - a;
    const float len = std::max(0.004f, length(delta));
    return {
        shape,
        mat,
        (a + b) * 0.5f,
        {std::max(0.002f, radiusX), len * 0.5f, std::max(0.002f, radiusZ)},
        tint,
        quatFromUnitYTo(delta * (1.f / len))
    };
}
struct HandPalette {
    Vec3 sleeveTint{0.46f, 0.54f, 0.62f};
    Vec3 cuffTint{0.78f, 0.80f, 0.84f};
    Vec3 skinTint{1.14f, 0.96f, 0.84f};
};

HandPalette makeHandPalette(unsigned seed) noexcept {
    const float u0 = static_cast<float>(recipe::draw(seed, 0x48414e44ull, recipe::Wardrobe, 0) & 0xffffu) / 65535.f;
    const float u1 = static_cast<float>(recipe::draw(seed, 0x48414e44ull, recipe::Wardrobe, 1) & 0xffffu) / 65535.f;
    const Vec3 jacketA{0.42f, 0.53f, 0.63f};
    const Vec3 jacketB{0.56f, 0.54f, 0.44f};
    const Vec3 skinA{1.05f, 0.88f, 0.76f};
    const Vec3 skinB{1.22f, 1.03f, 0.90f};
    return {
        lerpVec3(jacketA, jacketB, u0),
        {0.72f + 0.12f * u0, 0.74f + 0.10f * u0, 0.76f + 0.10f * u0},
        lerpVec3(skinA, skinB, u1)
    };
}

// Appends stylized right gripping hand + forearm anchored directly to gripLocal.
// Returns the local palm center so metrics can verify hand-to-grip alignment.
Vec3 appendRightGripHand(
    std::vector<ViewModelPart>& localParts,
    Vec3 gripLocal,
    float gripPitchX,
    bool triggerFinger,
    const HandPalette& pal) {
    const Quat gripQ = quatEulerXYZ(gripPitchX, -0.06f, 0.05f);
    const Vec3 palmLocal = gripLocal + rotate(gripQ, {0.012f, 0.002f, -0.010f});
    const Vec3 wristLocal = palmLocal + Vec3{0.022f, -0.032f, -0.044f};
    const Vec3 elbowLocal = wristLocal + Vec3{0.115f, -0.105f, -0.165f};

    // 1. Jacket forearm sleeve
    localParts.push_back(makeSegmentPart(Shape::Cylinder, Material::Fabric, elbowLocal, wristLocal, 0.030f, 0.028f, pal.sleeveTint));
    // 2. Utility wrist cuff
    localParts.push_back(makeSegmentPart(
        Shape::Cylinder, Material::Rubber,
        wristLocal - Vec3{0.008f, -0.007f, -0.012f},
        palmLocal + Vec3{0.006f, -0.012f, -0.018f},
        0.025f, 0.023f, pal.cuffTint));
    // 3. Palm block seated against grip
    localParts.push_back({
        Shape::Box, Material::Plaster,
        palmLocal,
        {0.019f, 0.032f, 0.024f},
        pal.skinTint,
        gripQ
    });
    // 4. Wrapped fingers (+ forward trigger reach on ranged tools)
    const Vec3 fingerOffset = triggerFinger ? Vec3{0.003f, 0.010f, 0.027f} : Vec3{0.001f, 0.002f, 0.022f};
    localParts.push_back({
        Shape::Box, Material::Plaster,
        gripLocal + rotate(gripQ, fingerOffset),
        {0.018f, 0.025f, 0.015f},
        pal.skinTint * 0.96f,
        quatMul(gripQ, quatEulerXYZ(triggerFinger ? 0.18f : 0.05f, 0.12f, 0.f))
    });
    // 5. Opposing thumb wrapping left-top of grip
    localParts.push_back({
        Shape::Cylinder, Material::Plaster,
        gripLocal + rotate(gripQ, {-0.017f, 0.019f, 0.005f}),
        {0.009f, 0.020f, 0.009f},
        pal.skinTint * 0.98f,
        quatMul(gripQ, quatEulerXYZ(0.55f, 0.25f, -0.35f))
    });
    return palmLocal;
}
void buildLocalMarker(
    unsigned seed,
    const EquipmentPoseParams& pose,
    const EquipmentSpec& spec,
    std::vector<ViewModelPart>& parts) {
    const float barrelDelta = 0.010f * recipeSigned(seed, EquipmentKind::Marker, 0);
    const float canisterHue = recipeUnit(seed, EquipmentKind::Marker, recipe::Paint, 1);
    const float alloyTone = 0.80f + 0.18f * recipeUnit(seed, EquipmentKind::Marker, kEquipmentStream, 2);

    const Quat forwardCyl = quatAxisAngle({1.f, 0.f, 0.f}, kHalfPi);
    const Vec3 frameTint{alloyTone * 0.88f, alloyTone * 0.95f, alloyTone * 1.02f};
    const Vec3 gripTint{0.48f, 0.98f + 0.18f * canisterHue, 1.15f};
    const Vec3 canisterTint = lerpVec3({0.42f, 1.38f, 1.52f}, {1.45f, 1.12f, 0.42f}, canisterHue);

    // Canister slide-out cycle during reload
    float canisterDrop = 0.f;
    if (pose.reloadPhase > 0.10f && pose.reloadPhase < 0.82f) {
        const float u = (pose.reloadPhase - 0.10f) / 0.72f;
        canisterDrop = std::sin(u * kPi) * 0.075f;
    }

    // 1. Ergonomic angled grip
    parts.push_back({Shape::Box, Material::Rubber, spec.gripOffset, {0.017f, 0.056f, 0.025f}, gripTint, quatAxisAngle({1.f, 0.f, 0.f}, -0.28f)});
    // 2. Milled upper receiver frame
    parts.push_back({Shape::Box, Material::Metal, {0.f, 0.008f, -0.008f}, {0.022f, 0.028f, 0.088f}, frameTint});
    // 3. Trigger guard loop
    parts.push_back({Shape::Box, Material::Metal, {0.f, -0.032f, 0.004f}, {0.008f, 0.015f, 0.024f}, frameTint * 0.82f});
    // 4. Ventilated barrel shroud
    parts.push_back({Shape::Cylinder, Material::Metal, {0.f, 0.014f, 0.105f + barrelDelta * 0.5f}, {0.018f, 0.048f + barrelDelta * 0.5f, 0.018f}, frameTint * 0.92f, forwardCyl});
    // 5. Inner precision barrel
    parts.push_back({Shape::Cylinder, Material::Metal, {0.f, 0.014f, 0.165f + barrelDelta}, {0.010f, 0.036f, 0.010f}, {1.05f, 1.08f, 1.12f}, forwardCyl});
    // 6. Muzzle crown / paint nozzle cone
    parts.push_back({Shape::Cone, Material::Metal, {0.f, 0.014f, 0.208f + barrelDelta}, {0.013f, 0.014f, 0.013f}, canisterTint, forwardCyl});
    // 7. Top sight rail (centered at x = 0 for ADS alignment)
    parts.push_back({Shape::Box, Material::Metal, {0.f, 0.042f, 0.015f}, {0.009f, 0.007f, 0.078f}, frameTint * 0.76f});
    // 8. Front sight blade (top at y = +0.066 -> sits right below ADS crosshair)
    parts.push_back({Shape::Box, Material::Metal, {0.f, 0.056f, 0.135f + barrelDelta}, {0.003f, 0.010f, 0.007f}, {1.35f, 1.45f, 0.75f}});
    // 9. Pressurized paint canister (underslung angled cell)
    parts.push_back({
        Shape::Cylinder, Material::Glass,
        {-0.018f, -0.022f - canisterDrop, 0.068f},
        {0.018f, 0.044f, 0.018f},
        canisterTint,
        quatEulerXYZ(0.95f, -0.18f, 0.22f)
    });
    // 10. Brass canister regulator neck
    parts.push_back({
        Shape::Cylinder, Material::Metal,
        {-0.011f, -0.004f - canisterDrop * 0.4f, 0.038f},
        {0.011f, 0.012f, 0.011f},
        {1.26f, 1.02f, 0.54f},
        quatEulerXYZ(0.95f, -0.18f, 0.22f)
    });

    appendRightGripHand(parts, spec.gripOffset, -0.28f, true, makeHandPalette(seed));
}
void buildLocalMallet(
    unsigned seed,
    const EquipmentSpec& spec,
    std::vector<ViewModelPart>& parts) {
    const float woodWarmth = recipeUnit(seed, EquipmentKind::Mallet, kEquipmentStream, 0);
    const float headScale = 1.f + 0.08f * recipeSigned(seed, EquipmentKind::Mallet, 1);
    const Vec3 shaftTint = lerpVec3({0.82f, 0.62f, 0.40f}, {1.06f, 0.78f, 0.48f}, woodWarmth);
    const Vec3 headTint = lerpVec3({0.74f, 0.56f, 0.38f}, {0.94f, 0.72f, 0.50f}, 1.f - woodWarmth);
    const Vec3 bandTint{0.82f, 0.85f, 0.90f};
    const Quat shaftQ = quatAxisAngle({1.f, 0.f, 0.f}, 0.14f);
    const Quat headFaceQ = quatMul(shaftQ, quatAxisAngle({1.f, 0.f, 0.f}, kHalfPi));

    // 1. Turned wooden handle shaft
    parts.push_back({Shape::Cylinder, Material::Wood, {0.f, -0.005f, 0.002f}, {0.017f, 0.168f, 0.017f}, shaftTint, shaftQ});
    // 2. Flared pommel swell
    parts.push_back({Shape::Sphere, Material::Wood, rotate(shaftQ, {0.f, -0.172f, 0.f}), {0.023f, 0.019f, 0.023f}, shaftTint * 0.90f, shaftQ});
    // 3. Textured grip wrap at gripOffset
    parts.push_back({Shape::Cylinder, Material::Rubber, spec.gripOffset, {0.019f, 0.052f, 0.019f}, {0.72f, 0.66f, 0.58f}, shaftQ});
    // 4. Brass/steel ferrule collar under head
    parts.push_back({Shape::Cylinder, Material::Metal, rotate(shaftQ, {0.f, 0.096f, 0.f}), {0.022f, 0.016f, 0.022f}, {1.18f, 0.98f, 0.56f}, shaftQ});
    // 5. Heavy chamfered mallet head block
    const Vec3 headCenter = rotate(shaftQ, {0.f, 0.148f, 0.f});
    parts.push_back({Shape::Box, Material::Wood, headCenter, {0.044f * headScale, 0.044f, 0.078f * headScale}, headTint, shaftQ});
    // 6. Top iron wedge tenon
    parts.push_back({Shape::Box, Material::Metal, rotate(shaftQ, {0.f, 0.193f, 0.f}), {0.014f, 0.005f, 0.020f}, bandTint * 0.78f, shaftQ});
    // 7. Front heavy steel strike band & crown
    parts.push_back({Shape::Cylinder, Material::Metal, headCenter + rotate(shaftQ, {0.f, 0.f, 0.082f * headScale}), {0.042f * headScale, 0.012f, 0.042f * headScale}, bandTint, headFaceQ});
    // 8. Rear heavy steel strike band & crown
    parts.push_back({Shape::Cylinder, Material::Metal, headCenter + rotate(shaftQ, {0.f, 0.f, -0.082f * headScale}), {0.042f * headScale, 0.012f, 0.042f * headScale}, bandTint, headFaceQ});

    appendRightGripHand(parts, spec.gripOffset, 0.14f, false, makeHandPalette(seed));
}
void buildLocalGlazingTool(
    unsigned seed,
    const EquipmentPoseParams& pose,
    const EquipmentSpec& spec,
    std::vector<ViewModelPart>& parts) {
    const float hue = recipeUnit(seed, EquipmentKind::GlazingTool, recipe::Paint, 0);
    const Vec3 housingTint = lerpVec3({0.58f, 0.86f, 0.94f}, {0.72f, 0.92f, 0.78f}, hue);
    const Vec3 brassTint{1.28f, 1.00f, 0.48f};
    const Quat forwardCyl = quatAxisAngle({1.f, 0.f, 0.f}, kHalfPi);

    const float dialSpin = std::sin(clamp01(pose.primaryPhase) * kPi) * 1.85f;

    // 1. Ergonomic rubberized tool handle
    parts.push_back({Shape::Box, Material::Rubber, spec.gripOffset, {0.017f, 0.054f, 0.024f}, {0.55f, 0.95f, 1.05f}, quatAxisAngle({1.f, 0.f, 0.f}, -0.22f)});
    // 2. Central caliper frame housing
    parts.push_back({Shape::Box, Material::Metal, {0.f, 0.008f, 0.010f}, {0.028f, 0.026f, 0.068f}, housingTint});
    // 3. Left caliper suction arm
    parts.push_back({
        Shape::Box, Material::Metal,
        {-0.046f, 0.006f, 0.072f},
        {0.010f, 0.012f, 0.048f},
        housingTint * 0.92f,
        quatAxisAngle({0.f, 1.f, 0.f}, -0.34f)
    });
    // 4. Right caliper suction arm
    parts.push_back({
        Shape::Box, Material::Metal,
        {0.046f, 0.006f, 0.072f},
        {0.010f, 0.012f, 0.048f},
        housingTint * 0.92f,
        quatAxisAngle({0.f, 1.f, 0.f}, 0.34f)
    });
    // 5. Left vacuum glass-suction pad
    parts.push_back({Shape::Cylinder, Material::Rubber, {-0.058f, 0.006f, 0.118f}, {0.026f, 0.008f, 0.026f}, {0.82f, 1.15f, 1.25f}, forwardCyl});
    // 6. Right vacuum glass-suction pad
    parts.push_back({Shape::Cylinder, Material::Rubber, {0.058f, 0.006f, 0.118f}, {0.026f, 0.008f, 0.026f}, {0.82f, 1.15f, 1.25f}, forwardCyl});
    // 7. Translucent glazing sealant cartridge tube
    parts.push_back({Shape::Cylinder, Material::Glass, {0.f, 0.024f, 0.048f}, {0.016f, 0.058f, 0.016f}, {0.72f, 1.32f, 1.48f}, forwardCyl});
    // 8. Knurled brass tension dial on top housing (rotates during push-twist)
    parts.push_back({
        Shape::Cylinder, Material::Metal,
        {0.f, 0.046f, -0.012f},
        {0.018f, 0.009f, 0.018f},
        brassTint,
        quatAxisAngle({0.f, 1.f, 0.f}, dialSpin)
    });
    // 9. Precision brass sealant applicator nozzle
    parts.push_back({Shape::Cone, Material::Metal, {0.f, 0.022f, 0.128f}, {0.011f, 0.024f, 0.011f}, brassTint, forwardCyl});

    appendRightGripHand(parts, spec.gripOffset, -0.22f, false, makeHandPalette(seed));
}
} // namespace

std::vector<ViewModelPart> makeViewModel(unsigned seed,bool marker,bool mallet,bool aiming,float action,float reload){
    std::vector<ViewModelPart> parts;
    parts.reserve(16);
    const EquipmentPoseParams pose{action,reload};
    const float pulse=std::sin(kPi*clamp01(action));
    Vec3 origin;
    Quat rotation;
    if(marker){
        buildLocalMarker(seed,pose,{{0.f,-.066f,-.052f}},parts);
        origin=aiming?Vec3{0,-.078f,.42f}:Vec3{.235f,-.195f,.47f};
        origin.z-=pulse*.035f;
        rotation=quatEulerXYZ(-pulse*.09f,0,reload>0.f?.45f*std::sin(kPi*reload):0.f);
    }else if(mallet){
        buildLocalMallet(seed,{{0.f,-.082f,-.01f}},parts);
        origin={.255f-.145f*pulse,-.215f+.09f*pulse,.485f+.13f*pulse};
        rotation=quatEulerXYZ(.92f*pulse,-.16f*pulse,.16f+.36f*pulse);
    }else{
        buildLocalGlazingTool(seed,pose,{{0.f,-.066f,-.034f}},parts);
        origin={.235f-.10f*pulse,-.205f+.08f*pulse,.465f+.16f*pulse};
        rotation=quatEulerXYZ(0,-.12f,.32f*pulse);
    }
    for(auto& part:parts)part=transformViewModelPart(part,origin,rotation);
    return parts;
}
} // namespace cg
