#pragma once
#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/MotionProperties.h>
#include <algorithm>

namespace cg::detail {

// A translational servo at the center of mass. Impulses go through Jolt's normal
// contact solver. No proxy body, locked angular axis, or direct pose changes.
class GrabServo {
public:
    bool active() const { return !body.IsInvalid(); }

    void attach(JPH::PhysicsSystem& world, JPH::BodyID id, JPH::RVec3 target) {
        body = id;
        previousTarget = target;
        world.GetBodyInterface().ActivateBody(body);
    }

    void detach() { body = {}; }

    void update(JPH::PhysicsSystem& world, JPH::RVec3 target, float dt) {
        auto& bodies = world.GetBodyInterface();
        const auto* held = world.GetBodyLockInterfaceNoLock().TryGetBody(body);
        if (!held) { detach(); return; }
        const float mass = 1.f / held->GetMotionProperties()->GetInverseMass();
        const JPH::Vec3 velocity = bodies.GetLinearVelocity(body);
        const JPH::Vec3 targetVelocity = limit(JPH::Vec3(target - previousTarget) / dt, 9.f);
        previousTarget = target;

        // Backward-Euler critically damped PD. Evaluate the error at the
        // end-of-step target, avoiding a full frame of lead while walking.
        constexpr float omega = 30.f;
        const float decay = 1.f + omega * dt;
        const JPH::Vec3 error(target - bodies.GetCenterOfMassPosition(body));
        const JPH::Vec3 acceleration = (omega * omega * (error - velocity * dt)
            + 2.f * omega * (targetVelocity - velocity)) / (decay * decay);
        // Bound pressure on obstructions independently of body mass.
        const auto support = world.GetGravity() * held->GetMotionProperties()->GetGravityFactor();
        const auto change = limit(acceleration - support, 80.f) * dt;
        // A snapped target can otherwise accelerate a nearby prop well past running speed.
        const auto next = velocity + change;
        const float carrySpeed = std::max(9.f,velocity.Length());
        bodies.AddImpulse(body,(limit(next,carrySpeed)-velocity)*mass);
    }

private:
    static JPH::Vec3 limit(JPH::Vec3 value, float maximum) {
        const float squared = value.LengthSq();
        return squared > maximum * maximum ? value * (maximum / std::sqrt(squared)) : value;
    }
    JPH::BodyID body;
    JPH::RVec3 previousTarget{JPH::RVec3::sZero()};
};
}

