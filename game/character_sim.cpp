#include "character_recipe.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace cg {
namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kTwoPi = 2.f * kPi;

// Spine/head local rotation: +pitchForward leans +Y toward +Z (nods down),
// +yawRight turns +Z toward +X (right), +rollRight leans +Y toward +X.
Quat quatSpine(float pitchForward, float yawRight, float rollRight = 0.f) {
    using detail::quatAxisAngle;
    using detail::quatMul;
    const Quat qYaw = quatAxisAngle({0.f, 1.f, 0.f}, yawRight);
    const Quat qPitch = quatAxisAngle({1.f, 0.f, 0.f}, pitchForward);
    const Quat qRoll = quatAxisAngle({0.f, 0.f, 1.f}, -rollRight);
    return quatMul(qYaw, quatMul(qPitch, qRoll));
}

// Hanging limb ({0, -L, 0}) local rotation:
// +forwardFlex swings limb tip toward +Z (forward);
// +rightAbduct swings limb tip toward +X (character's right);
// +yawTwist twists around bone axis.
Quat quatLimb(float forwardFlex, float rightAbduct = 0.f, float yawTwist = 0.f) {
    using detail::quatAxisAngle;
    using detail::quatMul;
    const Quat qYaw = quatAxisAngle({0.f, 1.f, 0.f}, yawTwist);
    const Quat qAbduct = quatAxisAngle({0.f, 0.f, 1.f}, rightAbduct);
    const Quat qFlex = quatAxisAngle({1.f, 0.f, 0.f}, -forwardFlex);
    return quatMul(qYaw, quatMul(qAbduct, qFlex));
}

Entity makeDecorPart(Pose parent, Vec3 localOffset, Vec3 half, Material mat, Vec3 tint,
                     Shape shape = Shape::Box, Quat localRot = {0.f, 0.f, 0.f, 1.f}) {
    Entity e{};
    e.id = 0;
    e.role = Role::Decor;
    e.shape = shape;
    e.material = mat;
    e.pose = {parent.p + rotate(parent.q, localOffset), detail::quatMul(parent.q, localRot)};
    e.half = {
        std::max(0.004f, half.x),
        std::max(0.004f, half.y),
        std::max(0.004f, half.z)
    };
    e.tint = tint;
    return e;
}

Entity makeSegmentPart(Vec3 jointA, Vec3 jointB, Quat worldRot, Vec3 halfXZ,
                       Material mat, Vec3 tint, Shape shape = Shape::Cylinder) {
    const float segLen = length(jointB - jointA);
    Entity e{};
    e.id = 0;
    e.role = Role::Decor;
    e.shape = shape;
    e.material = mat;
    e.pose = {(jointA + jointB) * 0.5f, worldRot};
    e.half = {
        std::max(0.004f, halfXZ.x),
        std::max(0.004f, segLen * 0.5f),
        std::max(0.004f, halfXZ.z)
    };
    e.tint = tint;
    return e;
}

void alignLowestSoleToGround(const CharacterRecipe& recipe, CharacterPose& pose, float flightLift = 0.f) {
    pose.pelvisOffset.y = recipe.standingHipHeight();
    const CharacterSkeleton skel = solveSkeleton({0.f, 0.f, 0.f}, 0.f, recipe, pose);
    const float minSoleY = std::min(skel.solePoint[0].y, skel.solePoint[1].y);
    pose.pelvisOffset.y += (-minSoleY) + std::max(0.f, flightLift);
}

void applyTwoHandedCarryArms(CharacterPose& pose, float breath, float walkBob) {
    for (unsigned side = 0; side < 2; ++side) {
        const float sign = (side == 0) ? -1.f : 1.f;
        pose.upperArmRot[side] = quatLimb(
            0.70f + breath * 0.03f + walkBob * 0.04f,
            -sign * 0.12f,
            -sign * 0.28f
        );
        pose.forearmRot[side] = quatLimb(0.88f, -sign * 0.08f, 0.f);
    }
}

} // namespace

CharacterPose evaluateCharacterPose(const CharacterRecipe& recipe, const AnimInput& input) {
    CharacterPose pose{};
    pose.activeAnim = input.state;
    pose.pelvisOffset = {0.f, recipe.standingHipHeight(), 0.f};

    const float clampedLookYaw = std::clamp(input.lookYaw, -1.05f, 1.05f);
    const float clampedLookPitch = std::clamp(input.lookPitch, -0.58f, 0.58f);
    const float clampedTurn = std::clamp(input.turnRate, -3.5f, 3.5f);
    const float breath = std::sin(input.phase * 1.3f + input.stateTime * 1.9f);
    const float naturalOut = 0.075f + (recipe.build == BodyBuild::Broad || recipe.build == BodyBuild::Stocky ? 0.035f : 0.f);

    // Distribute gaze naturally: 25% upper spine twist, 75% cervical neck rotation.
    const float spineGazeYaw = clampedLookYaw * 0.25f;
    const float headGazeYaw = clampedLookYaw * 0.75f;
    const float headGazePitch = -clampedLookPitch; // +lookPitch looks up -> negative X rotation

    switch (input.state) {
        case CharAnim::Idle: {
            const float shift = std::sin(input.stateTime * 0.85f + input.phase * 0.5f);
            pose.pelvisOffset.x = shift * 0.012f;
            pose.pelvisRot = quatSpine(0.f, shift * 0.025f, shift * 0.018f);
            pose.torsoRot = quatSpine(recipe.postureStoop + breath * 0.014f,
                                      spineGazeYaw - shift * 0.020f,
                                      -shift * 0.015f);
            pose.headRot = quatSpine(headGazePitch - recipe.postureStoop * 0.45f, headGazeYaw, 0.f);

            for (unsigned side = 0; side < 2; ++side) {
                const float sign = (side == 0) ? -1.f : 1.f;
                pose.upperArmRot[side] = quatLimb(0.03f + breath * 0.015f, sign * naturalOut, 0.f);
                pose.forearmRot[side] = quatLimb(0.14f + breath * 0.02f, 0.f, 0.f);
                const float legRelax = (side == 0 ? 1.f : -1.f) * shift * 0.035f;
                const float kneeRelax = std::max(0.f, legRelax) * 0.85f;
                pose.thighRot[side] = quatLimb(legRelax, sign * 0.018f, 0.f);
                pose.shinRot[side] = quatLimb(-kneeRelax, 0.f, 0.f);
                pose.footRot[side] = quatLimb(-(legRelax - kneeRelax), 0.f, 0.f);
            }
            if (input.carrying) {
                applyTwoHandedCarryArms(pose, breath, 0.f);
            }
            alignLowestSoleToGround(recipe, pose);
            break;
        }

        case CharAnim::Walk: {
            const float refWalkSpeed = std::max(0.95f, recipe.strideReferenceLength() * 0.98f);
            const float strideScale = std::clamp(input.speed / refWalkSpeed, 0.f, 1.30f);
            const float maxThighSwing = 0.54f * strideScale;
            const float s = std::sin(input.phase);
            const float c = std::cos(input.phase);

            pose.pelvisOffset.x = c * 0.018f * strideScale;
            pose.pelvisRot = quatSpine(0.02f * strideScale,
                                       -s * 0.075f * strideScale,
                                       c * 0.032f * strideScale + clampedTurn * 0.03f);
            pose.torsoRot = quatSpine(recipe.postureStoop + 0.045f * strideScale,
                                      spineGazeYaw + s * 0.095f * strideScale,
                                      clampedTurn * 0.045f);
            pose.headRot = quatSpine(headGazePitch - 0.03f * strideScale, headGazeYaw, 0.f);

            for (unsigned side = 0; side < 2; ++side) {
                const float sign = (side == 0) ? -1.f : 1.f;
                const float legWave = (side == 0) ? s : -s;
                const float legDeriv = (side == 0) ? c : -c;

                // Swing phase lifts knee; stance phase keeps supportive slight flexion.
                const float swingLift = std::max(0.f, legDeriv);
                const float thighFlex = legWave * maxThighSwing + 0.14f * swingLift * strideScale;
                const float kneeBend = (0.06f + 0.62f * swingLift + 0.14f * std::max(0.f, -legWave)) * strideScale;

                pose.thighRot[side] = quatLimb(thighFlex, sign * 0.018f, 0.f);
                pose.shinRot[side] = quatLimb(-kneeBend, 0.f, 0.f);
                const float ankleComp = -(thighFlex - kneeBend) * (1.f - 0.55f * swingLift);
                pose.footRot[side] = quatLimb(std::clamp(ankleComp, -0.45f, 0.45f), 0.f, 0.f);

                // Opposite-phase natural arm swing.
                const float armWave = -legWave;
                const float armFlex = armWave * 0.44f * strideScale + 0.04f;
                const float elbowBend = 0.18f + (0.28f * std::max(0.f, armWave) + 0.08f) * strideScale;
                pose.upperArmRot[side] = quatLimb(armFlex, sign * naturalOut, 0.f);
                pose.forearmRot[side] = quatLimb(elbowBend, 0.f, 0.f);
            }
            if (input.carrying) {
                applyTwoHandedCarryArms(pose, breath, std::sin(input.phase * 2.f));
            }
            alignLowestSoleToGround(recipe, pose);
            break;
        }

        case CharAnim::Run: {
            const float refRunSpeed = std::max(2.4f, recipe.strideReferenceLength() * 2.35f);
            const float strideScale = std::clamp(std::max(0.35f, input.speed / refRunSpeed), 0.35f, 1.35f);
            const float s = std::sin(input.phase);
            const float c = std::cos(input.phase);

            pose.expressionTension = 0.35f;
            pose.pelvisOffset.x = c * 0.022f * strideScale;
            pose.pelvisRot = quatSpine(0.06f * strideScale,
                                       -s * 0.11f * strideScale,
                                       c * 0.045f * strideScale + clampedTurn * 0.055f);
            pose.torsoRot = quatSpine(recipe.postureStoop + 0.165f * strideScale,
                                      spineGazeYaw + s * 0.14f * strideScale,
                                      clampedTurn * 0.075f);
            pose.headRot = quatSpine(headGazePitch - 0.12f * strideScale, headGazeYaw, 0.f);

            for (unsigned side = 0; side < 2; ++side) {
                const float sign = (side == 0) ? -1.f : 1.f;
                const float legWave = (side == 0) ? s : -s;
                const float legDeriv = (side == 0) ? c : -c;
                const float recovery = std::max(0.f, legDeriv);

                const float thighFlex = legWave * 0.86f * strideScale + 0.26f * recovery * strideScale;
                const float kneeBend = (0.14f + 1.12f * recovery + 0.22f * std::max(0.f, -legWave)) * strideScale;
                pose.thighRot[side] = quatLimb(thighFlex, sign * 0.022f, 0.f);
                pose.shinRot[side] = quatLimb(-kneeBend, 0.f, 0.f);
                pose.footRot[side] = quatLimb(std::clamp(-(thighFlex - kneeBend) * 0.55f, -0.55f, 0.55f), 0.f, 0.f);

                const float armWave = -legWave;
                pose.upperArmRot[side] = quatLimb(armWave * 0.78f * strideScale + 0.12f,
                                                  sign * (naturalOut + 0.03f),
                                                  -sign * 0.08f);
                pose.forearmRot[side] = quatLimb(1.18f + 0.26f * std::max(0.f, armWave), 0.f, 0.f);
            }
            if (input.carrying) {
                applyTwoHandedCarryArms(pose, breath, std::sin(input.phase * 2.f) * 1.4f);
            }
            const float flightLift = 0.026f * strideScale * std::max(0.f, std::abs(s) - 0.52f);
            alignLowestSoleToGround(recipe, pose, flightLift);
            break;
        }

        case CharAnim::Sit: {
            const float seatH = (input.sitHeight > 0.08f) ? input.sitHeight : 0.46f;
            const float hipY = seatH + recipe.thighRadius * 0.58f;
            pose.pelvisOffset = {0.f, hipY, -0.04f};
            pose.pelvisRot = quatSpine(-0.04f, 0.f, 0.f);
            pose.torsoRot = quatSpine(0.03f + breath * 0.012f, spineGazeYaw, 0.f);
            pose.headRot = quatSpine(headGazePitch, headGazeYaw, 0.f);

            // Closed-form 2-bone seated leg solver aligning hip at hipY to flat soles on y = 0.
            constexpr float shinTuck = 0.06f;
            const float kneeTargetY = recipe.ankleHeight + recipe.shinLength * std::cos(shinTuck);
            const float dy = hipY - kneeTargetY;
            const float cosThigh = std::clamp(dy / std::max(0.12f, recipe.thighLength), -0.82f, 0.96f);
            const float thighFlex = std::acos(cosThigh);
            const float kneeBend = thighFlex + shinTuck - 0.04f; // compensates pelvis -0.04 pitch

            for (unsigned side = 0; side < 2; ++side) {
                const float sign = (side == 0) ? -1.f : 1.f;
                pose.thighRot[side] = quatLimb(thighFlex, sign * 0.055f, sign * 0.04f);
                pose.shinRot[side] = quatLimb(-kneeBend, 0.f, 0.f);
                pose.footRot[side] = quatLimb(shinTuck, 0.f, 0.f);

                pose.upperArmRot[side] = quatLimb(0.32f + breath * 0.01f, sign * 0.07f, -sign * 0.14f);
                pose.forearmRot[side] = quatLimb(0.76f, -sign * 0.06f, 0.f);
            }
            if (input.carrying) {
                applyTwoHandedCarryArms(pose, breath, 0.f);
            }
            break;
        }

        case CharAnim::Carry: {
            const float refWalkSpeed = std::max(0.95f, recipe.strideReferenceLength() * 0.95f);
            const float strideScale = std::clamp(input.speed / refWalkSpeed, 0.f, 1.15f);
            const float s = std::sin(input.phase);
            const float c = std::cos(input.phase);

            pose.pelvisOffset.x = c * 0.014f * strideScale;
            // Slight torso counterbalance lean when holding weight in front.
            pose.pelvisRot = quatSpine(-0.02f, -s * 0.045f * strideScale, c * 0.022f * strideScale);
            pose.torsoRot = quatSpine(recipe.postureStoop - 0.045f + breath * 0.01f,
                                      spineGazeYaw * 0.65f,
                                      clampedTurn * 0.03f);
            pose.headRot = quatSpine(headGazePitch + 0.05f, headGazeYaw, 0.f);

            for (unsigned side = 0; side < 2; ++side) {
                const float sign = (side == 0) ? -1.f : 1.f;
                const float legWave = (side == 0) ? s : -s;
                const float swingLift = std::max(0.f, (side == 0) ? c : -c);
                const float thighFlex = legWave * 0.44f * strideScale + 0.12f * swingLift * strideScale;
                const float kneeBend = 0.07f + (0.54f * swingLift + 0.12f * std::max(0.f, -legWave)) * strideScale;
                pose.thighRot[side] = quatLimb(thighFlex, sign * 0.025f, 0.f);
                pose.shinRot[side] = quatLimb(-kneeBend, 0.f, 0.f);
                pose.footRot[side] = quatLimb(std::clamp(-(thighFlex - kneeBend) * 0.7f, -0.4f, 0.4f), 0.f, 0.f);
            }
            applyTwoHandedCarryArms(pose, breath, std::sin(input.phase * 2.f) * strideScale);
            alignLowestSoleToGround(recipe, pose);
            break;
        }

        case CharAnim::Interact: {
            // Smooth reach envelope over stateTime (extends hand toward door handle / cabinet / counter).
            const float reachCycle = 0.5f - 0.5f * std::cos(std::min(input.stateTime * 3.4f, kTwoPi));
            const float reach = 0.35f + 0.65f * reachCycle;

            pose.pelvisRot = quatSpine(0.02f, -0.10f * reach, 0.f);
            pose.torsoRot = quatSpine(recipe.postureStoop + 0.11f * reach,
                                      spineGazeYaw - 0.18f * reach,
                                      0.f);
            pose.headRot = quatSpine(headGazePitch + 0.06f * reach, headGazeYaw + 0.12f * reach, 0.f);

            // Left arm balances naturally; Right arm reaches forward toward handle/object.
            pose.upperArmRot[0] = quatLimb(-0.08f * reach, -naturalOut, 0.f);
            pose.forearmRot[0] = quatLimb(0.22f, 0.f, 0.f);

            pose.upperArmRot[1] = quatLimb(1.02f * reach, 0.05f, -0.14f * reach);
            pose.forearmRot[1] = quatLimb(0.42f + 0.18f * (1.f - reach), -0.05f, 0.f);

            for (unsigned side = 0; side < 2; ++side) {
                const float sign = (side == 0) ? -1.f : 1.f;
                const float stepFwd = (side == 1) ? 0.10f * reach : -0.06f * reach;
                const float knee = std::max(0.04f, stepFwd * 0.8f);
                pose.thighRot[side] = quatLimb(stepFwd, sign * 0.02f, 0.f);
                pose.shinRot[side] = quatLimb(-knee, 0.f, 0.f);
                pose.footRot[side] = quatLimb(-(stepFwd - knee), 0.f, 0.f);
            }
            alignLowestSoleToGround(recipe, pose);
            break;
        }

        case CharAnim::VehicleSeated: {
            const float seatH = (input.sitHeight > 0.08f) ? input.sitHeight : 0.38f;
            const float steerTilt = std::clamp(input.turnRate * 0.30f, -0.45f, 0.45f);

            pose.pelvisOffset = {0.f, seatH + recipe.thighRadius * 0.55f, -0.06f};
            pose.pelvisRot = quatSpine(-0.08f, 0.f, 0.f);
            pose.torsoRot = quatSpine(-0.06f, spineGazeYaw * 0.5f, steerTilt * 0.08f);
            pose.headRot = quatSpine(headGazePitch + 0.10f, headGazeYaw, 0.f);

            for (unsigned side = 0; side < 2; ++side) {
                const float sign = (side == 0) ? -1.f : 1.f;
                pose.thighRot[side] = quatLimb(1.24f, sign * 0.06f, 0.f);
                pose.shinRot[side] = quatLimb(-0.84f, 0.f, 0.f);
                pose.footRot[side] = quatLimb(-0.18f + (side == 1 ? 0.08f : 0.f), 0.f, 0.f);

                // Hands on steering wheel; turning raises one hand and lowers the other.
                const float wheelLift = -sign * steerTilt * 0.24f;
                pose.upperArmRot[side] = quatLimb(0.84f + wheelLift, -sign * 0.06f, -sign * 0.18f);
                pose.forearmRot[side] = quatLimb(0.62f - wheelLift * 0.5f, -sign * 0.05f, 0.f);
            }
            break;
        }

        case CharAnim::ReactFlinch: {
            const float decay = std::exp(-std::max(0.f, input.stateTime) * 2.4f);
            const float flinch = std::clamp(0.30f + 0.70f * decay, 0.25f, 1.f);
            pose.expressionTension = 1.0f;

            pose.pelvisRot = quatSpine(0.08f * flinch, 0.16f * flinch, -0.05f * flinch);
            pose.torsoRot = quatSpine(-0.14f * flinch + 0.10f,
                                      spineGazeYaw + 0.18f * flinch,
                                      -0.06f * flinch);
            pose.headRot = quatSpine(headGazePitch + 0.12f * flinch, headGazeYaw - 0.14f * flinch, 0.f);

            for (unsigned side = 0; side < 2; ++side) {
                const float sign = (side == 0) ? -1.f : 1.f;
                // Defensive two-arm guard shielding upper chest and head.
                pose.upperArmRot[side] = quatLimb(1.18f * flinch + 0.20f,
                                                  sign * 0.14f,
                                                  -sign * 0.32f * flinch);
                pose.forearmRot[side] = quatLimb(1.42f * flinch + 0.25f, -sign * 0.10f, 0.f);

                const float crouchThigh = (0.34f + (side == 0 ? 0.08f : -0.06f)) * flinch;
                const float crouchKnee = 0.62f * flinch;
                pose.thighRot[side] = quatLimb(crouchThigh, sign * 0.05f, 0.f);
                pose.shinRot[side] = quatLimb(-crouchKnee, 0.f, 0.f);
                pose.footRot[side] = quatLimb(-(crouchThigh - crouchKnee) - 0.08f * flinch, 0.f, 0.f);
            }
            alignLowestSoleToGround(recipe, pose);
            break;
        }

        case CharAnim::ToolWork: {
            // Rhythmic asymmetric work stroke (raise -> strike/turn -> follow-through).
            const float cycle = input.phase + input.stateTime * 4.6f;
            const float s = std::sin(cycle);
            const float strike = 0.5f - 0.5f * std::cos(cycle); // [0, 1]
            pose.expressionTension = 0.45f;

            pose.pelvisRot = quatSpine(0.05f, -0.06f * s, 0.f);
            pose.torsoRot = quatSpine(recipe.postureStoop + 0.16f + 0.07f * strike,
                                      spineGazeYaw - 0.12f * s,
                                      0.f);
            pose.headRot = quatSpine(0.32f + 0.05f * strike, headGazeYaw * 0.5f, 0.f);

            // Left hand steadies workpiece; Right hand performs active tool swing.
            pose.upperArmRot[0] = quatLimb(0.68f, -0.05f, 0.20f);
            pose.forearmRot[0] = quatLimb(0.74f, 0.06f, 0.f);

            pose.upperArmRot[1] = quatLimb(1.16f - 0.48f * strike, 0.08f, -0.14f);
            pose.forearmRot[1] = quatLimb(1.15f - 0.52f * (1.f - strike), -0.06f, 0.f);

            for (unsigned side = 0; side < 2; ++side) {
                const float sign = (side == 0) ? -1.f : 1.f;
                const float stanceFlex = (side == 0) ? 0.12f : 0.04f;
                const float stanceKnee = (side == 0) ? 0.20f : 0.12f;
                pose.thighRot[side] = quatLimb(stanceFlex, sign * 0.04f, 0.f);
                pose.shinRot[side] = quatLimb(-stanceKnee, 0.f, 0.f);
                pose.footRot[side] = quatLimb(-(stanceFlex - stanceKnee) - 0.05f, 0.f, 0.f);
            }
            alignLowestSoleToGround(recipe, pose);
            break;
        }
    }

    return pose;
}

static void emitCharacterAppearance(std::vector<Entity>& out, Vec3 feetPos, float yaw,
                                    const CharacterRecipe& recipe, const CharacterPose& pose,
                                    const detail::CharacterAppearance& appearance,
                                    std::optional<Entity> carriedProp) {
    const CharacterSkeleton skel = solveSkeleton(feetPos, yaw, recipe, pose);

    const bool openOuter = (recipe.garment == GarmentStyle::JacketTrousers ||
                            recipe.garment == GarmentStyle::LongCoat ||
                            recipe.garment == GarmentStyle::VestShirt ||
                            recipe.garment == GarmentStyle::WorkVest);
    const bool outerSleeves = (recipe.garment == GarmentStyle::JacketTrousers ||
                               recipe.garment == GarmentStyle::LongCoat ||
                               recipe.garment == GarmentStyle::Coveralls ||
                               recipe.garment == GarmentStyle::TunicSkirt);
    const bool rolledSleeves = (recipe.garment == GarmentStyle::ShopApron ||
                                recipe.garment == GarmentStyle::WorkVest ||
                                recipe.occupation == Occupation::Mechanic ||
                                recipe.occupation == Occupation::Chef);
    const bool tallBoots = (recipe.occupation == Occupation::Mechanic ||
                            recipe.occupation == Occupation::WarehouseWorker ||
                            recipe.occupation == Occupation::Keeper);
    const bool workGloves = (recipe.occupation == Occupation::Mechanic ||
                             recipe.occupation == Occupation::WarehouseWorker);

    const Vec3 sleeveTint = outerSleeves ? recipe.primaryTint : recipe.secondaryTint;
    const Vec3 pelvisTint = (recipe.garment == GarmentStyle::Coveralls ||
                             recipe.garment == GarmentStyle::TunicSkirt)
                                ? recipe.primaryTint
                                : recipe.trouserTint;

    // 1. Pelvis, belt, and lower garment layers.
    out.push_back(makeDecorPart(skel.pelvis, {0.f, recipe.pelvisHeight * 0.45f, 0.f},
                                recipe.pelvisHalf, Material::Fabric, pelvisTint, Shape::Box));
    out.push_back(makeDecorPart(skel.pelvis, {0.f, recipe.pelvisHeight * 0.92f, 0.f},
                                {recipe.pelvisHalf.x * 1.03f, 0.022f, recipe.pelvisHalf.z * 1.04f},
                                Material::Rubber, {1.15f, 0.95f, 0.80f}, Shape::Box));
    if (recipe.garment == GarmentStyle::TunicSkirt) {
        const float hemHalf = recipe.thighLength * 0.46f * appearance.hemLength;
        out.push_back(makeDecorPart(skel.pelvis, {0.f, recipe.thighLength * 0.12f - hemHalf, 0.f},
                                    {recipe.pelvisHalf.x * 1.18f * appearance.garmentFit,
                                     hemHalf, recipe.pelvisHalf.z * 1.20f},
                                    Material::Fabric, recipe.primaryTint, Shape::Box));
    } else if (recipe.garment == GarmentStyle::LongCoat) {
        const float hemHalf = recipe.thighLength * 0.38f * appearance.hemLength;
        for (float side : {-1.f, 1.f}) {
            out.push_back(makeDecorPart(skel.pelvis,
                                        {side * recipe.pelvisHalf.x * 0.58f,
                                         recipe.thighLength * 0.12f - hemHalf, -0.01f},
                                        {recipe.pelvisHalf.x * 0.50f * appearance.garmentFit,
                                         hemHalf, recipe.pelvisHalf.z * 1.08f},
                                        Material::Fabric, recipe.primaryTint, Shape::Box));
        }
    } else if (recipe.garment == GarmentStyle::ShopApron) {
        const float hemHalf = recipe.thighLength * 0.36f * appearance.hemLength;
        out.push_back(makeDecorPart(skel.pelvis,
                                    {0.f, recipe.thighLength * 0.12f - hemHalf, recipe.pelvisHalf.z + 0.012f},
                                    {recipe.pelvisHalf.x * 0.84f * appearance.garmentFit, hemHalf, 0.014f},
                                    Material::Fabric, recipe.accentTint, Shape::Box));
    }

    // 2. Torso and layered upper clothing.
    const Vec3 torsoBaseTint = openOuter || recipe.garment == GarmentStyle::ShopApron
                                   ? recipe.secondaryTint
                                   : recipe.primaryTint;
    out.push_back(makeDecorPart(skel.torso, {0.f, recipe.torsoLength * 0.50f, 0.f},
                                recipe.torsoHalf, Material::Fabric, torsoBaseTint, Shape::Box));

    if (openOuter) {
        // Left & right jacket/vest front panels + tailored back panel exposing center shirt placket.
        for (float side : {-1.f, 1.f}) {
            out.push_back(makeDecorPart(skel.torso,
                                        {side * recipe.torsoHalf.x * 0.60f, recipe.torsoLength * 0.49f, 0.008f},
                                        {recipe.torsoHalf.x * 0.44f * appearance.garmentFit,
                                         recipe.torsoHalf.y * 0.98f, recipe.torsoHalf.z * 1.06f},
                                        Material::Fabric, recipe.primaryTint, Shape::Box));
        }
        out.push_back(makeDecorPart(skel.torso,
                                    {0.f, recipe.torsoLength * 0.50f, -recipe.torsoHalf.z * 0.55f},
                                    {recipe.torsoHalf.x * 1.03f, recipe.torsoHalf.y * 0.99f, recipe.torsoHalf.z * 0.52f},
                                    Material::Fabric, recipe.primaryTint, Shape::Box));
        if (recipe.garment == GarmentStyle::WorkVest) {
            out.push_back(makeDecorPart(skel.torso,
                                        {0.f, recipe.torsoLength * 0.34f, 0.f},
                                        {recipe.torsoHalf.x * 1.06f, 0.024f, recipe.torsoHalf.z * 1.09f},
                                        Material::Fabric, recipe.accentTint, Shape::Box));
        }
    } else if (recipe.garment == GarmentStyle::ShopApron) {
        out.push_back(makeDecorPart(skel.torso,
                                    {0.f, recipe.torsoLength * 0.44f, recipe.torsoHalf.z + 0.012f},
                                    {recipe.torsoHalf.x * 0.72f * appearance.garmentFit, recipe.torsoHalf.y * 0.76f, 0.014f},
                                    Material::Fabric, recipe.accentTint, Shape::Box));
    } else if (recipe.garment == GarmentStyle::Coveralls) {
        for (float side : {-1.f, 1.f}) {
            out.push_back(makeDecorPart(skel.torso,
                                        {side * recipe.torsoHalf.x * 0.48f, recipe.torsoLength * 0.62f, recipe.torsoHalf.z + 0.010f},
                                        {0.036f, 0.042f, 0.012f},
                                        Material::Fabric, recipe.accentTint, Shape::Box));
        }
    }

    // Functional gear: cross-body satchel or waist tool belt.
    if (recipe.gear == Accessory::Satchel) {
        out.push_back(makeDecorPart(skel.torso,
                                    {0.f, recipe.torsoLength * 0.50f, 0.f},
                                    {0.022f, recipe.torsoHalf.y * 1.04f, recipe.torsoHalf.z * 1.10f},
                                    Material::Rubber, {2.1f, 1.45f, 0.95f}, Shape::Box,
                                    detail::quatAxisAngle({0.f, 0.f, 1.f}, 0.56f)));
        out.push_back(makeDecorPart(skel.pelvis,
                                    {-recipe.pelvisHalf.x - 0.038f, recipe.pelvisHeight * 0.25f, -0.02f},
                                    {0.042f, 0.095f, 0.115f},
                                    Material::Fabric, {0.72f, 0.52f, 0.36f}, Shape::Box));
    } else if (recipe.gear == Accessory::ToolBelt) {
        out.push_back(makeDecorPart(skel.pelvis, {0.f, recipe.pelvisHeight * 0.90f, recipe.pelvisHalf.z + 0.014f},
                                    {0.026f, 0.024f, 0.010f}, Material::Metal, {1.15f, 1.05f, 0.72f}, Shape::Box));
        for (float side : {-1.f, 1.f}) {
            out.push_back(makeDecorPart(skel.pelvis,
                                        {side * (recipe.pelvisHalf.x + 0.024f), recipe.pelvisHeight * 0.58f, 0.01f},
                                        {0.026f, 0.056f, 0.052f},
                                        Material::Rubber, {1.85f, 1.32f, 0.88f}, Shape::Box));
        }
    }

    // 3. Neck, head, facial features, hair, and occupational headwear.
    out.push_back(makeDecorPart(skel.headFrame,
                                {0.f, recipe.neckLength * 0.55f, -0.008f},
                                {recipe.headHalf.x * 0.44f, recipe.neckLength * 0.75f, recipe.headHalf.z * 0.44f},
                                Material::Plaster, recipe.skinTint, Shape::Cylinder));

    const Pose headCenterPose{skel.headCenter, skel.headFrame.q};
    out.push_back(makeDecorPart(headCenterPose, {0.f, 0.f, 0.f},
                                recipe.headHalf, Material::Plaster, recipe.skinTint, Shape::Sphere));
    out.push_back(makeDecorPart(headCenterPose,
                                {0.f, -recipe.headHalf.y * 0.38f, recipe.headHalf.z * 0.14f},
                                {recipe.headHalf.x * 0.76f * appearance.jawWidth,
                                 recipe.headHalf.y * 0.52f, recipe.headHalf.z * 0.72f},
                                Material::Plaster, recipe.skinTint, Shape::Sphere));
    // Nose bridge.
    out.push_back(makeDecorPart(headCenterPose,
                                {0.f, -recipe.headHalf.y * 0.05f, recipe.headHalf.z * 0.94f},
                                {0.013f, 0.020f, recipe.noseLength * 0.55f},
                                Material::Plaster, recipe.skinTint * 0.96f, Shape::Box));
    // Eyes and expressive brows.
    const float browAngle = recipe.browTilt + pose.expressionTension * 0.16f;
    for (float side : {-1.f, 1.f}) {
        out.push_back(makeDecorPart(headCenterPose,
                                    {side * recipe.headHalf.x * 0.37f, recipe.headHalf.y * 0.06f, recipe.headHalf.z * 0.88f},
                                    {0.013f, 0.013f, 0.010f},
                                    Material::Rubber, {0.65f, 0.70f, 0.80f}, Shape::Sphere));
        out.push_back(makeDecorPart(headCenterPose,
                                    {side * recipe.headHalf.x * 0.38f, recipe.headHalf.y * 0.24f, recipe.headHalf.z * 0.87f},
                                    {0.022f, 0.006f, 0.010f},
                                    Material::Fabric, recipe.hairTint, Shape::Box,
                                    detail::quatAxisAngle({0.f, 0.f, 1.f}, -side * browAngle)));
    }
    if (recipe.hasGlasses) {
        for (float side : {-1.f, 1.f}) {
            out.push_back(makeDecorPart(headCenterPose,
                                        {side * recipe.headHalf.x * 0.38f, recipe.headHalf.y * 0.06f, recipe.headHalf.z * 0.96f},
                                        {0.024f, 0.018f, 0.007f},
                                        Material::Glass, {0.90f, 1.05f, 1.15f}, Shape::Box));
        }
        out.push_back(makeDecorPart(headCenterPose,
                                    {0.f, recipe.headHalf.y * 0.08f, recipe.headHalf.z * 0.97f},
                                    {0.016f, 0.005f, 0.006f},
                                    Material::Metal, {0.95f, 0.95f, 1.0f}, Shape::Box));
    }
    if (recipe.hasBeard) {
        out.push_back(makeDecorPart(headCenterPose,
                                    {0.f, -recipe.headHalf.y * 0.48f, recipe.headHalf.z * 0.34f},
                                    {recipe.headHalf.x * 0.78f * appearance.jawWidth,
                                     recipe.headHalf.y * 0.44f, recipe.headHalf.z * 0.64f},
                                    Material::Fabric, recipe.hairTint, Shape::Sphere));
    }

    // Hair styles.
    if (recipe.hairStyle != HairStyle::Bald) {
        out.push_back(makeDecorPart(headCenterPose,
                                    {0.f, recipe.headHalf.y * 0.24f, -recipe.headHalf.z * 0.12f},
                                    {recipe.headHalf.x * 1.05f * appearance.hairVolume,
                                     recipe.headHalf.y * 0.82f, recipe.headHalf.z * 0.98f * appearance.hairVolume},
                                    Material::Fabric, recipe.hairTint, Shape::Sphere));
        switch (recipe.hairStyle) {
            case HairStyle::SidePart:
                out.push_back(makeDecorPart(headCenterPose,
                                            {recipe.headHalf.x * 0.24f, recipe.headHalf.y * 0.72f, recipe.headHalf.z * 0.42f},
                                            {recipe.headHalf.x * 0.68f * appearance.hairVolume,
                                             0.024f, recipe.headHalf.z * 0.48f * appearance.hairLength},
                                            Material::Fabric, recipe.hairTint, Shape::Box));
                break;
            case HairStyle::SweptBack:
                out.push_back(makeDecorPart(headCenterPose,
                                            {0.f, -recipe.headHalf.y * 0.10f, -recipe.headHalf.z * 0.72f},
                                            {recipe.headHalf.x * 0.88f * appearance.hairVolume,
                                             recipe.headHalf.y * 0.62f, 0.038f * appearance.hairLength},
                                            Material::Fabric, recipe.hairTint, Shape::Box));
                break;
            case HairStyle::Bun:
                out.push_back(makeDecorPart(headCenterPose,
                                            {0.f, recipe.headHalf.y * 0.46f, -recipe.headHalf.z * 1.04f},
                                            {0.044f * appearance.hairVolume, 0.044f, 0.044f * appearance.hairLength},
                                            Material::Fabric, recipe.hairTint, Shape::Sphere));
                break;
            case HairStyle::CurlyCap:
                out.push_back(makeDecorPart(headCenterPose,
                                            {0.f, recipe.headHalf.y * 0.42f, -0.01f},
                                            {recipe.headHalf.x * 1.15f * appearance.hairVolume,
                                             recipe.headHalf.y * 0.74f, recipe.headHalf.z * 1.10f * appearance.hairVolume},
                                            Material::Fabric, recipe.hairTint, Shape::Sphere));
                break;
            case HairStyle::Bob:
                for (float side : {-1.f, 1.f}) {
                    out.push_back(makeDecorPart(headCenterPose,
                                                {side * recipe.headHalf.x * 0.88f, -recipe.headHalf.y * 0.12f, -0.01f},
                                                {0.024f * appearance.hairVolume, recipe.headHalf.y * 0.76f,
                                                 recipe.headHalf.z * 0.74f * appearance.hairLength},
                                                Material::Fabric, recipe.hairTint, Shape::Box));
                }
                break;
            case HairStyle::Ponytail: {
                const float tailHalf = 0.088f * appearance.hairLength;
                // Keep the top of the tilted tail at its attachment as the length varies.
                const float tailAngle = 0.25f;
                const Vec3 tailAxis{0.f, std::cos(tailAngle), std::sin(tailAngle)};
                const Vec3 tailCenter{0.f, -recipe.headHalf.y * 0.18f, -recipe.headHalf.z * 1.10f};
                out.push_back(makeDecorPart(headCenterPose,
                                            tailCenter + tailAxis * (0.088f - tailHalf),
                                            {0.032f * appearance.hairVolume, tailHalf, 0.034f * appearance.hairVolume},
                                            Material::Fabric, recipe.hairTint, Shape::Cylinder,
                                            detail::quatAxisAngle({1.f, 0.f, 0.f}, tailAngle)));
                break;
            }
            case HairStyle::ShortCrop:
            case HairStyle::Bald:
            default:
                break;
        }
    }

    // Headwear.
    switch (recipe.headwear) {
        case Accessory::Cap:
            out.push_back(makeDecorPart(headCenterPose,
                                        {0.f, recipe.headHalf.y * 0.56f, 0.f},
                                        {recipe.headHalf.x * 1.08f, recipe.headHalf.y * 0.56f, recipe.headHalf.z * 1.08f},
                                        Material::Fabric, recipe.accentTint, Shape::Sphere));
            out.push_back(makeDecorPart(headCenterPose,
                                        {0.f, recipe.headHalf.y * 0.44f, recipe.headHalf.z * 1.04f},
                                        {recipe.headHalf.x * 0.82f, 0.012f, 0.056f},
                                        Material::Fabric, recipe.accentTint * 0.88f, Shape::Box));
            break;
        case Accessory::BrimHat:
            out.push_back(makeDecorPart(headCenterPose,
                                        {0.f, recipe.headHalf.y * 0.62f, 0.f},
                                        {recipe.headHalf.x * 1.56f, 0.012f, recipe.headHalf.z * 1.56f},
                                        Material::Fabric, recipe.accentTint, Shape::Cylinder));
            out.push_back(makeDecorPart(headCenterPose,
                                        {0.f, recipe.headHalf.y * 0.96f, 0.f},
                                        {recipe.headHalf.x * 0.98f, 0.048f, recipe.headHalf.z * 1.02f},
                                        Material::Fabric, recipe.accentTint * 0.92f, Shape::Cylinder));
            break;
        case Accessory::Beanie:
            out.push_back(makeDecorPart(headCenterPose,
                                        {0.f, recipe.headHalf.y * 0.58f, -0.01f},
                                        {recipe.headHalf.x * 1.10f, recipe.headHalf.y * 0.62f, recipe.headHalf.z * 1.10f},
                                        Material::Fabric, recipe.accentTint, Shape::Sphere));
            break;
        case Accessory::ChefToque:
            out.push_back(makeDecorPart(headCenterPose,
                                        {0.f, recipe.headHalf.y * 1.12f, -0.01f},
                                        {recipe.headHalf.x * 1.04f, 0.095f, recipe.headHalf.z * 1.04f},
                                        Material::Fabric, recipe.accentTint, Shape::Cylinder));
            break;
        case Accessory::HardHat:
            out.push_back(makeDecorPart(headCenterPose,
                                        {0.f, recipe.headHalf.y * 0.60f, 0.f},
                                        {recipe.headHalf.x * 1.14f, recipe.headHalf.y * 0.62f, recipe.headHalf.z * 1.16f},
                                        Material::Plaster, recipe.accentTint, Shape::Sphere));
            out.push_back(makeDecorPart(headCenterPose,
                                        {0.f, recipe.headHalf.y * 0.46f, recipe.headHalf.z * 1.06f},
                                        {recipe.headHalf.x * 0.86f, 0.012f, 0.042f},
                                        Material::Plaster, recipe.accentTint, Shape::Box));
            break;
        default:
            break;
    }

    // 4. Connected articulated arms (shoulder cap -> upperArm -> elbow cap -> forearm -> hand).
    const Material forearmMat = rolledSleeves ? Material::Plaster : Material::Fabric;
    const Vec3 forearmTint = rolledSleeves ? recipe.skinTint : sleeveTint;
    const Material handMat = workGloves ? Material::Fabric : Material::Plaster;
    const Vec3 handTint = workGloves ? Vec3{0.58f, 0.50f, 0.40f} : recipe.skinTint;

    for (unsigned side = 0; side < 2; ++side) {
        const float shR = recipe.upperArmRadius * 1.06f;
        const float elR = recipe.forearmRadius * 1.05f;
        out.push_back(makeDecorPart({skel.shoulderJoint[side], skel.upperArmWorldRot[side]},
                                    {0.f, 0.f, 0.f}, {shR, shR, shR},
                                    Material::Fabric, sleeveTint, Shape::Sphere));
        out.push_back(makeSegmentPart(skel.shoulderJoint[side], skel.elbowJoint[side],
                                      skel.upperArmWorldRot[side],
                                      {recipe.upperArmRadius, 0.f, recipe.upperArmRadius},
                                      Material::Fabric, sleeveTint, Shape::Cylinder));
        out.push_back(makeDecorPart({skel.elbowJoint[side], skel.forearmWorldRot[side]},
                                    {0.f, 0.f, 0.f}, {elR, elR, elR},
                                    forearmMat, forearmTint, Shape::Sphere));
        out.push_back(makeSegmentPart(skel.elbowJoint[side], skel.wristJoint[side],
                                      skel.forearmWorldRot[side],
                                      {recipe.forearmRadius, 0.f, recipe.forearmRadius},
                                      forearmMat, forearmTint, Shape::Cylinder));
        out.push_back(makeDecorPart({skel.wristJoint[side], skel.forearmWorldRot[side]},
                                    {0.f, -0.030f, 0.008f},
                                    {recipe.forearmRadius * 0.88f, 0.042f, recipe.forearmRadius * 0.98f},
                                    handMat, handTint, Shape::Sphere));
    }

    // 5. Connected articulated legs (hip cap -> thigh -> knee cap -> shin -> anchored boot/shoe).
    for (unsigned side = 0; side < 2; ++side) {
        const float thighRadius = recipe.thighRadius * appearance.garmentFit;
        const float shinRadius = recipe.shinRadius * appearance.garmentFit;
        const float hipR = thighRadius * 1.03f;
        const float kneeR = shinRadius * 1.06f;
        out.push_back(makeDecorPart({skel.hipJoint[side], skel.thighWorldRot[side]},
                                    {0.f, 0.f, 0.f}, {hipR, hipR, hipR},
                                    Material::Fabric, recipe.trouserTint, Shape::Sphere));
        out.push_back(makeSegmentPart(skel.hipJoint[side], skel.kneeJoint[side],
                                      skel.thighWorldRot[side],
                                      {thighRadius, 0.f, thighRadius},
                                      Material::Fabric, recipe.trouserTint, Shape::Cylinder));
        out.push_back(makeDecorPart({skel.kneeJoint[side], skel.shinWorldRot[side]},
                                    {0.f, 0.f, 0.f}, {kneeR, kneeR, kneeR},
                                    Material::Fabric, recipe.trouserTint, Shape::Sphere));
        out.push_back(makeSegmentPart(skel.kneeJoint[side], skel.ankleJoint[side],
                                      skel.shinWorldRot[side],
                                      {shinRadius, 0.f, shinRadius},
                                      Material::Fabric, recipe.trouserTint, Shape::Cylinder));

        if (tallBoots) {
            out.push_back(makeDecorPart({skel.ankleJoint[side], skel.shinWorldRot[side]},
                                        {0.f, 0.055f, 0.f},
                                        {shinRadius * 1.08f, 0.055f, shinRadius * 1.08f},
                                        Material::Rubber, recipe.shoeTint, Shape::Cylinder));
        }
        out.push_back(makeDecorPart({skel.ankleJoint[side], skel.footWorldRot[side]},
                                    {0.f, -recipe.ankleHeight * 0.50f, recipe.footHalf.z * 0.28f},
                                    recipe.footHalf,
                                    Material::Rubber, recipe.shoeTint, Shape::Box));
    }

    // 6. Carried world possession or active occupational hand implement.
    if (carriedProp.has_value()) {
        Entity held = *carriedProp;
        held.id = 0;
        held.role = Role::Decor;
        held.pose = skel.carrySocket;
        out.push_back(held);
    } else if (pose.activeAnim == CharAnim::ToolWork) {
        const Pose rightHand{skel.wristJoint[1], skel.forearmWorldRot[1]};
        if (recipe.occupation == Occupation::Chef) {
            out.push_back(makeDecorPart(rightHand, {0.f, -0.04f, 0.11f},
                                        {0.012f, 0.018f, 0.11f},
                                        Material::Metal, {1.15f, 1.18f, 1.22f}, Shape::Box));
        } else if (recipe.occupation == Occupation::Clerk || recipe.occupation == Occupation::Shopkeeper) {
            out.push_back(makeDecorPart(rightHand, {0.f, -0.03f, 0.09f},
                                        {0.085f, 0.008f, 0.115f},
                                        Material::Wood, {1.05f, 0.85f, 0.62f}, Shape::Box));
        } else {
            // Wrench / mallet implement for Mechanic, Keeper, WarehouseWorker, Resident.
            out.push_back(makeDecorPart(rightHand, {0.f, -0.035f, 0.12f},
                                        {0.016f, 0.016f, 0.13f},
                                        Material::Metal, {0.92f, 0.96f, 1.04f}, Shape::Box));
            out.push_back(makeDecorPart(rightHand, {0.f, -0.035f, 0.23f},
                                        {0.042f, 0.024f, 0.028f},
                                        Material::Metal, {0.82f, 0.86f, 0.92f}, Shape::Box));
        }
    }
}

void emitCharacter(std::vector<Entity>& out, Vec3 feetPos, float yaw,
                   const CharacterRecipe& recipe, const CharacterPose& pose,
                   std::optional<Entity> carriedProp) {
    emitCharacterAppearance(out, feetPos, yaw, recipe, pose, {}, carriedProp);
}

void emitCharacterLod(std::vector<Entity>& out, Vec3 feetPos, float yaw,
                      const CharacterRecipe& recipe, const CharacterPose& pose) {
    const CharacterSkeleton skel = solveSkeleton(feetPos, yaw, recipe, pose);
    out.push_back(makeDecorPart(skel.pelvis, {0.f, recipe.pelvisHeight * 0.45f, 0.f},
                                recipe.pelvisHalf, Material::Fabric, recipe.trouserTint, Shape::Box));
    out.push_back(makeDecorPart(skel.torso, {0.f, recipe.torsoLength * 0.50f, 0.f},
                                recipe.torsoHalf, Material::Fabric, recipe.primaryTint, Shape::Box));
    out.push_back(makeDecorPart({skel.headCenter, skel.headFrame.q}, {0.f, 0.f, 0.f},
                                recipe.headHalf, Material::Plaster, recipe.skinTint, Shape::Sphere));
    for (unsigned side = 0; side < 2; ++side) {
        out.push_back(makeSegmentPart(skel.shoulderJoint[side], skel.wristJoint[side],
                                      skel.upperArmWorldRot[side],
                                      {recipe.upperArmRadius, 0.f, recipe.upperArmRadius},
                                      Material::Fabric, recipe.primaryTint, Shape::Cylinder));
        out.push_back(makeSegmentPart(skel.hipJoint[side], skel.ankleJoint[side],
                                      skel.thighWorldRot[side],
                                      {recipe.thighRadius, 0.f, recipe.thighRadius},
                                      Material::Fabric, recipe.trouserTint, Shape::Cylinder));
    }
}

void drawCitizen(std::vector<Entity>& out,unsigned seed,Id id,Occupation job,Vec3 origin,
                 Vec3 viewer,float yaw,AnimInput anim){
    const float distance=length(viewer-origin);
    if(distance>96.f)return;
    const auto recipe=makeCharacterRecipe(seed,id,job);
    if(distance<5.f&&anim.state==CharAnim::Idle){
        auto delta=viewer-origin;
        anim.lookYaw=std::clamp(std::remainder(std::atan2(delta.x,delta.z)-yaw,kTwoPi),-.7f,.7f);
    }
    const auto pose=evaluateCharacterPose(recipe,anim);
    const auto root=out.size();
    if (distance < 19.f) {
        const auto appearance = detail::characterAppearance(seed, id);
        emitCharacterAppearance(out, origin, yaw, recipe, pose, appearance, std::nullopt);
    } else {
        emitCharacterLod(out, origin, yaw, recipe, pose);
    }
    // The animated pelvis is the visual root at both levels of detail.
    out[root].id=id;
}
} // namespace cg
