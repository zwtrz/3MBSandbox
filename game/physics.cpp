#include "physics.hpp"
#include "vessel_recipe.hpp"
#include "physics_grab.hpp"

#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/EstimateCollisionResponse.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>

#include <cstdlib>
#include <array>
#include <fstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace cg {
namespace {
namespace j = JPH;
constexpr float capsuleRadius = playerRadius, capsuleHalfSegment = standingHalfSegment;
constexpr float doorOpenAngle = 1.48f, doorLatchTolerance = .035f;
constexpr float doorSpeedLimit = 3.6f, doorStallSeconds = .32f;
constexpr unsigned thrownImpactTicks = 60;
constexpr unsigned impactCooldownTicks = 10;
bool softSurface(Material material){
    return material==Material::Grass||material==Material::Earth||material==Material::Fabric;
}
constexpr float paneImpactSpeed = 3.f, paneImpactMomentum = 4.f;
constexpr j::ObjectLayer fixed = 0, moving = 1;

j::Vec3 vec(Vec3 a) { return {a.x, a.y, a.z}; }
Vec3 from(j::Vec3 a) { return {a.GetX(), a.GetY(), a.GetZ()}; }
j::Quat quat(Quat q) { return {q.x, q.y, q.z, q.w}; }
Quat from(j::Quat q) { return {q.GetX(), q.GetY(), q.GetZ(), q.GetW()}; }

struct Runtime {
    Runtime() {
        j::RegisterDefaultAllocator();
        j::Factory::sInstance = new j::Factory();
        j::RegisterTypes();
    }
    ~Runtime() { j::UnregisterTypes(); delete j::Factory::sInstance; j::Factory::sInstance = nullptr; }
};

struct Layers final : j::BroadPhaseLayerInterface, j::ObjectVsBroadPhaseLayerFilter, j::ObjectLayerPairFilter {
    j::uint GetNumBroadPhaseLayers() const override { return 2; }
    j::BroadPhaseLayer GetBroadPhaseLayer(j::ObjectLayer layer) const override {
        return j::BroadPhaseLayer(static_cast<j::BroadPhaseLayer::Type>(layer));
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(j::BroadPhaseLayer l) const override {
        return l.GetValue() == fixed ? "static" : "moving";
    }
#endif
    bool ShouldCollide(j::ObjectLayer a, j::BroadPhaseLayer b) const override { return a == moving || b.GetValue() == moving; }
    bool ShouldCollide(j::ObjectLayer a, j::ObjectLayer b) const override { return a == moving || b == moving; }
};

j::RefConst<j::Shape> checked(j::Shape::ShapeResult result) {
    if (result.HasError()) throw std::runtime_error(result.GetError().c_str());
    return result.Get();
}
j::RefConst<j::Shape> makeShape(const Entity& e) {
    const Vec3 h = e.half;
    const float smallest = std::min({h.x,h.y,h.z});
    if (!(smallest > .0001f)) throw std::runtime_error("Invalid entity half extents");
    const float bevel = std::min(.025f, smallest * .2f);
    if (e.shape == Shape::Vessel) {
        j::Array<j::Vec3> vertices;
        // A solid convex proxy uses the same exterior section as the visible vessel.
        for (unsigned i=0;i<15;++i) {
            const auto point=vesselSection[i];
            for (int side=0;side<12;++side) {
                const float angle=6.2831853f*float(side)/12;
                const float r=point.radius/127.f;
                vertices.emplace_back(h.x*r*std::cos(angle),h.y*point.height/127.f,h.z*r*std::sin(angle));
            }
        }
        return checked(j::ConvexHullShapeSettings(vertices,bevel).Create());
    }
    if (e.shape == Shape::Box) return new j::BoxShape(vec(h), std::min(.025f, smallest * .45f));
    if (e.shape == Shape::Sphere) {
        j::RefConst<j::Shape> sphere = new j::SphereShape(h.x);
        if (h.x == h.y && h.x == h.z) return sphere;
        return checked(sphere->ScaleShape({1.f, h.y / h.x, h.z / h.x}));
    }
    if (e.shape == Shape::Cylinder && h.x == h.z) return new j::CylinderShape(h.y, h.x, bevel);
    j::Array<j::Vec3> points;
    for (int i = 0; i < 12; ++i) {
        const float a = float(i) * (2 * j::JPH_PI / 12);
        const float x = h.x * std::cos(a), z = h.z * std::sin(a);
        points.emplace_back(x, -h.y, z);
        if (e.shape == Shape::Cylinder) points.emplace_back(x, h.y, z);
    }
    if (e.shape == Shape::Cone) points.emplace_back(0, h.y, 0);
    return checked(j::ConvexHullShapeSettings(points, bevel).Create());
}

struct Contacts final : j::ContactListener {
    j::BodyID tracked;
    float peakEstimatedImpulse{};
    std::array<PhysicsImpact,12> events{};
    unsigned count{};
    std::uint64_t tick{};
    std::unordered_set<Id> panes;
    std::unordered_map<Id,std::uint64_t> thrownUntil;
    struct RecentImpact { Id first{},second{}; std::uint64_t until{}; };
    std::array<RecentImpact,64> recentImpacts{};
    unsigned impactCursor{};
    std::unordered_map<Id,Material> elasticMaterials;
    std::vector<Id> paneEvents;
    std::unordered_map<Id,Id> doorContact;
    float stepSeconds{};
    void tuneRubberContact(const j::Body& a,const j::Body& b,j::ContactSettings& settings){
        const auto materialA=elasticMaterials.find(a.GetUserData());
        const auto materialB=elasticMaterials.find(b.GetUserData());
        if(materialA==elasticMaterials.end()||materialB==elasticMaterials.end())return;
        if((materialA->second==Material::Rubber&&softSurface(materialB->second))||
           (materialB->second==Material::Rubber&&softSurface(materialA->second)))
            settings.mCombinedRestitution*=.55f;
    }
    void trackDoor(const j::Body& a,const j::Body& b){
        if(auto it=doorContact.find(a.GetUserData());it!=doorContact.end())it->second=b.GetUserData();
        if(auto it=doorContact.find(b.GetUserData());it!=doorContact.end())it->second=a.GetUserData();
    }
    void trackPane(const j::Body& a,const j::Body& b,const j::ContactManifold& contact){
        if(thrownUntil.empty()||a.IsStatic()==b.IsStatic())return;
        const auto& pane=a.IsStatic()?a:b;
        const auto& prop=a.IsStatic()?b:a;
        if(!panes.contains(pane.GetUserData())||!thrownUntil.contains(prop.GetUserData()))return;
        const float approach=(a.GetLinearVelocity()-b.GetLinearVelocity()).Dot(contact.mWorldSpaceNormal);
        if(approach<paneImpactSpeed||approach*stepSeconds<-contact.mPenetrationDepth||
           approach<paneImpactMomentum*prop.GetMotionProperties()->GetInverseMass())return;
        paneEvents.push_back(pane.GetUserData());
    }
    void track(const j::Body& a,const j::Body& b,const j::ContactManifold& contact,j::ContactSettings& settings){
        if (a.GetID() != tracked && b.GetID() != tracked) return;
        j::CollisionEstimationResult estimate;
        j::EstimateCollisionResponse(a,b,contact,estimate,settings);
        float impulse = 0;
        for (float pointImpulse : estimate.mContactImpulse) impulse += pointImpulse;
        peakEstimatedImpulse = std::max(peakEstimatedImpulse, impulse);
    }
    void OnContactAdded(const j::Body& a,const j::Body& b,const j::ContactManifold& contact,j::ContactSettings& settings) override {
        tuneRubberContact(a,b,settings);
        track(a,b,contact,settings);
        trackPane(a,b,contact);
        trackDoor(a,b);
        if(count==events.size())return;
        const auto point=contact.GetWorldSpaceContactPointOn1(0);
        const float approach=(a.GetPointVelocity(point)-b.GetPointVelocity(point)).Dot(contact.mWorldSpaceNormal);
        if(approach<1.65f)return;
        const float inverseA=a.IsDynamic()?a.GetMotionProperties()->GetInverseMass():0.f;
        const float inverseB=b.IsDynamic()?b.GetMotionProperties()->GetInverseMass():0.f;
        if(inverseA+inverseB<=0.f)return;
        const Id idA=a.GetUserData(),idB=b.GetUserData();
        const Id first=std::min(idA,idB),second=std::max(idA,idB);
        for(const auto& recent:recentImpacts)
            if(recent.until>tick&&recent.first==first&&recent.second==second)return;
        recentImpacts[impactCursor++%recentImpacts.size()]={first,second,tick+impactCooldownTicks};
        events[count++]={inverseA>=inverseB?idA:idB,inverseA>=inverseB?idB:idA,from(point),approach/(inverseA+inverseB)};
    }
    void OnContactPersisted(const j::Body& a, const j::Body& b, const j::ContactManifold& contact, j::ContactSettings& settings) override {
        tuneRubberContact(a,b,settings);
        track(a,b,contact,settings);
        trackPane(a,b,contact);
        trackDoor(a,b);
    }
};

struct Sweep final : j::CastShapeCollector {
    j::Vec3 delta, normal{j::Vec3::sZero()};
    j::Vec3 point{j::Vec3::sZero()};
    j::BodyID body;
    float fraction = 1, depth = 0;
    explicit Sweep(j::Vec3 displacement) : delta(displacement) {}
    void AddHit(const j::ShapeCastResult& hit) override {
        const auto n = -hit.mPenetrationAxis.NormalizedOr(j::Vec3::sAxisY());
        if (delta.Dot(n) >= -1.e-6f || hit.mFraction > fraction) return;
        fraction = hit.mFraction;
        depth = fraction <= 0 ? hit.mPenetrationDepth : 0;
        normal = n;
        body = hit.mBodyID2;
        point = hit.mContactPointOn2;
        UpdateEarlyOutFraction(hit.GetEarlyOutFraction());
    }
};
}

struct Physics::Impl {
    struct Entry {
        j::BodyID body;
        Role role{Role::Static};
        std::uint64_t nextDoorTick{};
        j::Ref<j::HingeConstraint> hinge;
        Vec3 closedFacing{}, pivot{}, doorHalf{};
        float stalledFor{};
        DoorState doorState{DoorState::Latched};
        float holdDistance{};
        float holdRadius{};
        Material material{Material::Grass};
        bool terrain{};
        Vec3 tint{1,1,1};
    };
    Layers layers;
    Contacts contacts;
    j::TempAllocatorImpl scratch{16 * 1024 * 1024};
    j::JobSystemSingleThreaded jobs{j::cMaxPhysicsJobs};
    j::PhysicsSystem world;
    j::RefConst<j::Shape> capsule = new j::CapsuleShape(capsuleHalfSegment, capsuleRadius);
    j::RefConst<j::Shape> crouchCapsule = new j::CapsuleShape(crouchHalfSegment, capsuleRadius);
    std::unordered_map<Id,Entry> entries;
    detail::GrabServo servo;
    Id grabbed{};
    float trackingTime{};
    float turnGrace{}, cameraRate{}, distanceToCenter{}, distanceToBounds{}, sweepFraction{1.f};
    bool occluded{};
    Vec3 previousForward{};
    float preCarryDamping{};
    std::ofstream trace;
    std::uint64_t tick{};
    Quat pickupOrientation{};

    Impl() {
        world.Init(24576, 0, 32768, 12288, layers, layers, layers);
        world.SetContactListener(&contacts);
        if (const char* path = std::getenv("CG_GRAB_TRACE")) {
            trace.open(path);
            if (trace) {
                trace << "tick,event,id,active,eye_x,eye_y,eye_z,forward_x,forward_y,forward_z,target_x,target_y,target_z,body_x,body_y,body_z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,error_m,rotation_from_pickup_rad,peak_estimated_contact_Ns,eye_to_com_m,eye_to_proxy_bounds_m,turn_rad_s,obstruction_s,sweep_fraction,occluded,turn_grace_s\n";
            }
        }
    }
    j::BodyInterface& bodies() { return world.GetBodyInterface(); }
    j::BodyID body(Id id) const {
        const auto it = entries.find(id);
        return it != entries.end() ? it->second.body : j::BodyID{};
    }
    Vec3 target(Vec3 eye, Vec3 forward) const { return eye + unit(forward) * entries.at(grabbed).holdDistance; }
    void event(const char* name, Id id, Vec3 eye = {}, Vec3 forward = {}, Vec3 goal = {}) {
        if (!trace.is_open()) return;
        auto* b = world.GetBodyLockInterfaceNoLock().TryGetBody(body(id));
        if (!b) return;
        auto q = b->GetRotation();
        const float angle = 2 * std::acos(std::clamp(std::abs(q.Dot(quat(pickupOrientation))),0.f,1.f));
        auto values = [&](Vec3 v) { trace << ',' << v.x << ',' << v.y << ',' << v.z; };
        trace << tick << ',' << name << ',' << id << ',' << b->IsActive();
        values(eye); values(forward); values(goal); values(from(b->GetCenterOfMassPosition()));
        trace << ',' << q.GetX() << ',' << q.GetY() << ',' << q.GetZ() << ',' << q.GetW();
        values(from(b->GetLinearVelocity())); values(from(b->GetAngularVelocity()));
        trace << ',' << length(goal - from(b->GetCenterOfMassPosition())) << ',' << angle << ',' << contacts.peakEstimatedImpulse
              << ',' << distanceToCenter << ',' << distanceToBounds << ',' << cameraRate << ',' << trackingTime
              << ',' << sweepFraction << ',' << occluded << ',' << turnGrace << '\n';
    }
    Entry& insert(Id id, Role role, const j::BodyCreationSettings& settings, bool activate) {
        const auto bid = bodies().CreateAndAddBody(settings, activate ? j::EActivation::Activate : j::EActivation::DontActivate);
        if (bid.IsInvalid()) throw std::runtime_error("Physics body capacity reached");
        auto [it, inserted] = entries.emplace(id,Entry{bid,role});
        return it->second;
    }
};

Physics::Physics() {
    static Runtime runtime;
    impl = std::make_unique<Impl>();
}
Physics::~Physics() {
    while (!impl->entries.empty()) remove(impl->entries.begin()->first);
}
unsigned Physics::bodyCount() const { return impl->world.GetNumBodies(); }
void Physics::addTerrain(Id id, const Mesh& mesh) {
    if (!id || impl->entries.contains(id) || mesh.indices.empty()) return;
    if (mesh.indices.size() % 3) throw std::runtime_error("Incomplete terrain triangle");
    j::VertexList vertices;
    j::IndexedTriangleList faces;
    vertices.reserve(mesh.vertices.size());
    faces.reserve(mesh.indices.size() / 3);
    for (auto v : mesh.vertices) vertices.emplace_back(v.x,v.y,v.z);
    for (size_t i=0; i<mesh.indices.size(); i+=3) {
        const auto a=mesh.indices[i], b=mesh.indices[i+1], c=mesh.indices[i+2];
        if (std::max({a,b,c}) >= vertices.size()) throw std::runtime_error("Invalid terrain index");
        faces.emplace_back(a,b,c,0);
    }
    auto shape = checked(j::MeshShapeSettings(std::move(vertices),std::move(faces)).Create());
    j::BodyCreationSettings settings(shape, j::RVec3::sZero(), j::Quat::sIdentity(), j::EMotionType::Static, fixed);
    settings.mUserData = id;
    settings.mFriction = .85f;
    impl->insert(id, Role::Static, settings, false).terrain=true;
    impl->contacts.elasticMaterials.emplace(id,Material::Grass);
}
void Physics::add(const Entity& e) {
    if (!e.id || e.role == Role::Decor || impl->entries.contains(e.id)) return;
    const bool dynamic = e.role != Role::Static;
    auto shape = makeShape(e);
    j::BodyCreationSettings settings(shape,vec(e.pose.p),quat(e.pose.q),
        dynamic ? j::EMotionType::Dynamic : j::EMotionType::Static, dynamic ? moving : fixed);
    settings.mUserData = e.id;
    settings.mFriction = e.role == Role::Vehicle ? .45f : .70f;
    settings.mRestitution=e.shape==Shape::Sphere?.15f:.035f;
    if(e.material==Material::Stone)settings.mRestitution=.035f;
    if(e.role==Role::Prop&&e.material==Material::Rubber&&e.shape==Shape::Sphere){
        settings.mRestitution=.79f;
        settings.mFriction=.78f;
        settings.mLinearDamping=.07f;
        settings.mAngularDamping=.12f;
    }
    if (dynamic) {
        settings.mOverrideMassProperties = j::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = std::max(e.mass,.05f);
        settings.mMotionQuality = j::EMotionQuality::LinearCast;
    }
    if(hinged(e.role))settings.mMaxAngularVelocity=doorSpeedLimit;
    auto& entry = impl->insert(e.id, e.role, settings, dynamic);
    if(isCottagePane(e))impl->contacts.panes.insert(e.id);
    entry.material=e.material; entry.tint=e.tint;
    if(e.material==Material::Rubber||softSurface(e.material))impl->contacts.elasticMaterials.emplace(e.id,e.material);
    entry.holdDistance = std::max(1.55f, .75f + length(e.half));
    entry.holdRadius = length(e.half);
    if (hinged(e.role)) {
        j::HingeConstraintSettings hinge;
        hinge.mPoint1 = hinge.mPoint2 = vec(e.pose.p + rotate(e.pose.q,{-e.half.x,0,0}));
        hinge.mLimitsMin = e.role==Role::CabinetDoor?0.f:-1.58f;
        hinge.mLimitsMax = 1.58f;
        hinge.mMotorSettings.mSpringSettings.mFrequency = 2.f;
        // Keep the position drive strong enough to move the leaf, but bounded
        // so a stalled/reversed door cannot deliver an effectively rigid hit.
        hinge.mMotorSettings.SetTorqueLimit(std::clamp(e.mass * 10.f, 12.f, 160.f));
        auto* leaf = impl->world.GetBodyLockInterfaceNoLock().TryGetBody(entry.body);
        entry.hinge = static_cast<j::HingeConstraint*>(hinge.Create(j::Body::sFixedToWorld,*leaf));
        entry.pivot=from(hinge.mPoint1);
        entry.doorHalf=e.half;
        entry.closedFacing = rotate(e.pose.q,{0,0,1});
        impl->world.AddConstraint(entry.hinge);
        entry.hinge->SetMotorState(j::EMotorState::Position);
        impl->contacts.doorContact.emplace(e.id,0);
    }
}
void Physics::remove(Id id) {
    auto it = impl->entries.find(id);
    if (it == impl->entries.end()) return;
    if (id == held()) release();
    if (it->second.hinge) {
        impl->world.RemoveConstraint(it->second.hinge);
        impl->contacts.doorContact.erase(id);
    }
    const auto bid = it->second.body;
    impl->contacts.elasticMaterials.erase(id);
    if(it->second.role==Role::Static&&it->second.material==Material::Glass)impl->contacts.panes.erase(id);
    if(it->second.role==Role::Prop)impl->contacts.thrownUntil.erase(id);
    impl->entries.erase(it);
    impl->bodies().RemoveBody(bid);
    impl->bodies().DestroyBody(bid);
}
bool Physics::hasBody(Id id) const { return impl->entries.contains(id); }
Motion Physics::motion(Id id) const {
    const auto* body = impl->world.GetBodyLockInterfaceNoLock().TryGetBody(impl->body(id));
    if (!body) return {};
    return {{from(body->GetPosition()),from(body->GetRotation())},
        from(body->GetLinearVelocity()),from(body->GetAngularVelocity()),!body->IsActive()};
}
Material Physics::material(Id id) const{
    const auto it=impl->entries.find(id);
    return it==impl->entries.end()?Material::Grass:it->second.material;
}
void Physics::restore(Id id, const Motion& state) {
    const auto it = impl->entries.find(id);
    if (it == impl->entries.end() || it->second.role == Role::Static) return;
    if (held() == id) release();
    auto& entry = it->second;
    impl->bodies().SetPositionRotationAndVelocity(entry.body,vec(state.pose.p),quat(state.pose.q),vec(state.linear),vec(state.angular));
    if (entry.hinge) {
        const float a = entry.hinge->GetCurrentAngle();
        // Legacy saves store only measured motion. Resume toward a stable endpoint.
        const float target=std::abs(a)>doorOpenAngle*.5f?std::copysign(doorOpenAngle,a):0.f;
        entry.hinge->SetTargetAngle(target);
        entry.doorState=DoorState::Driving;
        entry.stalledFor=0;
        entry.nextDoorTick=0;
        entry.hinge->SetMotorState(j::EMotorState::Position);
        if(std::abs(a-target)>doorLatchTolerance){
            impl->bodies().ActivateBody(entry.body);
            return;
        }
    }
    if (state.sleeping) impl->bodies().DeactivateBody(entry.body);
    else impl->bodies().ActivateBody(entry.body);
}
RayHit Physics::ray(Vec3 origin, Vec3 direction, float metres, Id ignore) const {
    const auto delta = unit(direction) * metres;
    if (metres <= 0 || dot(delta,delta) == 0) return {};
    const j::RRayCast ray{vec(origin),vec(delta)};
    j::RayCastResult hit;
    const j::IgnoreSingleBodyFilter filter(impl->body(ignore));
    if (!impl->world.GetNarrowPhaseQuery().CastRay(ray,hit,{},{},filter)) return {};
    const auto* body = impl->world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID);
    const auto point = ray.GetPointOnRay(hit.mFraction);
    const auto& entry=impl->entries.at(body->GetUserData());
    return {body->GetUserData(),from(point),from(body->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2,point)),metres * hit.mFraction,entry.material,entry.tint};
}
bool Physics::canStand(Vec3 feet, Id ignore) const {
    const auto middle = vec(feet) + j::Vec3(0,capsuleRadius + crouchHalfSegment,0);
    const j::Vec3 up(0,2.f * (capsuleHalfSegment - crouchHalfSegment),0);
    const j::RShapeCast cast{impl->crouchCapsule,j::Vec3::sReplicate(1.f),j::RMat44::sTranslation(middle),up};
    j::ShapeCastSettings settings;
    settings.mUseShrunkenShapeAndConvexRadius = true;
    j::IgnoreSingleBodyFilter filter(impl->body(ignore));
    Sweep hit(up);
    impl->world.GetNarrowPhaseQuery().CastShape(cast,settings,middle,hit,{},{},filter);
    return hit.fraction == 1;
}
bool Physics::clearBox(Pose pose,Vec3 half,Id ignore) const{
    const j::BoxShape box(vec(half),0.f);
    j::AnyHitCollisionCollector<j::CollideShapeCollector> hit;
    const j::IgnoreSingleBodyFilter filter(impl->body(ignore));
    impl->world.GetNarrowPhaseQuery().CollideShape(&box,j::Vec3::sReplicate(1.f),
        j::RMat44::sRotationTranslation(quat(pose.q),vec(pose.p)),{},vec(pose.p),hit,{},{},filter);
    return !hit.HadHit();
}
Vec3 Physics::movePlayer(Vec3 feet, Vec3 displacement, Id ignore, bool crouched, float pushDt,
                         bool* supported, std::optional<Material>* supportMaterial) {
    if(supported)*supported=false;
    if(supportMaterial)supportMaterial->reset();
    const float midHeight = capsuleRadius + (crouched ? crouchHalfSegment : capsuleHalfSegment);
    const auto& shape = crouched ? impl->crouchCapsule : impl->capsule;
    auto position = vec(feet) + j::Vec3(0,midHeight,0);
    auto delta = vec(displacement);
    j::IgnoreSingleBodyFilter filter(impl->body(ignore));
    j::ShapeCastSettings settings;
    settings.mUseShrunkenShapeAndConvexRadius = true;
    settings.mReturnDeepestPoint = true;
    for (int i=0; i<5 && delta.LengthSq() > 1.e-10f; ++i) {
        Sweep hit(delta);
        const j::RShapeCast cast{shape,j::Vec3::sReplicate(1.f),j::RMat44::sTranslation(position),delta};
        impl->world.GetNarrowPhaseQuery().CastShape(cast,settings,position,hit,{},{},filter);
        if (hit.fraction == 1) { position += delta; break; }
        if (pushDt > 0 && std::abs(hit.normal.GetY()) < .55f) {
            const auto* body = impl->world.GetBodyLockInterfaceNoLock().TryGetBody(hit.body);
            if (body && impl->entries.at(body->GetUserData()).role == Role::Prop) {
                const auto direction = -hit.normal;
                const float approach = vec(displacement).Dot(direction) / pushDt;
                const float relative = approach - body->GetLinearVelocity().Dot(direction);
                const float mass = 1.f / body->GetMotionProperties()->GetInverseMass();
                const float impulse = std::clamp(relative * mass * .24f,0.f,125.f * pushDt);
                if (impulse > 0)
                    impl->bodies().AddImpulse(hit.body,direction * impulse,position + hit.point);
                pushDt = 0;
            }
        }
        constexpr float skin = .001f;
        const float advance = std::max(0.f, hit.fraction - skin / delta.Length());
        position += delta * advance + hit.normal * std::min(hit.depth,.12f);
        delta *= 1.f - advance;
        // Session sweeps intent and gravity separately. Stop the downward
        // sweep at walkable support before projecting any residual gravity.
        constexpr float walkableY=.65f;
        if(displacement.x==0 && displacement.z==0 && displacement.y<0 && hit.normal.GetY()>=walkableY){
            if(supported)*supported=true;
            if(supportMaterial){
                if(const auto* body=impl->world.GetBodyLockInterfaceNoLock().TryGetBody(hit.body)){
                    if(const auto it=impl->entries.find(body->GetUserData());it!=impl->entries.end()&&!it->second.terrain)
                        *supportMaterial=it->second.material;
                }
            }
            break;
        }
        if(displacement.y==0 && hit.normal.GetY()>0 && hit.normal.GetY()<walkableY){
            auto horizontalNormal=j::Vec3(hit.normal.GetX(),0,hit.normal.GetZ()).Normalized();
            delta-=horizontalNormal*std::min(0.f,delta.Dot(horizontalNormal));
        }else delta-=hit.normal*delta.Dot(hit.normal);
    }
    return from(position - j::Vec3(0,midHeight,0));
}
void Physics::forceAt(Id id, Vec3 force, Vec3 point) {
    const auto it = impl->entries.find(id);
    if (it != impl->entries.end() && it->second.role != Role::Static)
        impl->bodies().AddForce(it->second.body,vec(force),vec(point));
}
void Physics::impulse(Id id, Vec3 impulse) {
    const auto it = impl->entries.find(id);
    if (it != impl->entries.end() && it->second.role != Role::Static)
        impl->bodies().AddImpulse(it->second.body,vec(impulse));
}
bool Physics::toggleDoor(Id id, Vec3 feet) {
    const auto it = impl->entries.find(id);
    if (it == impl->entries.end() || !it->second.hinge) return false;
    auto& e = it->second;
    if(impl->tick<e.nextDoorTick)return false;
    const Vec3 offset=feet-e.pivot;
    // Every pose occupies the hinge itself.
    if(offset.y<e.doorHalf.y&&offset.y>-e.doorHalf.y-1.72f&&std::hypot(offset.x,offset.z)<capsuleRadius)
        return false;
    const float angle=e.hinge->GetCurrentAngle();
    const bool wasOpening=std::abs(e.hinge->GetTargetAngle())>.5f;
    const float side=dot(offset,e.closedFacing);
    const bool withinSwing=std::hypot(offset.x,offset.z)<2*e.doorHalf.x+capsuleRadius;
    const float open=e.role==Role::CabinetDoor?doorOpenAngle:
        std::copysign(doorOpenAngle,std::abs(angle)>.10f?angle:withinSwing?side:-side);
    e.nextDoorTick=impl->tick+5;
    e.hinge->SetTargetAngle(wasOpening?0.f:open);
    e.doorState=DoorState::Driving;
    e.stalledFor=0;
    e.hinge->SetMotorState(j::EMotorState::Position);
    impl->bodies().ActivateBody(e.body);
    return true;
}
DoorStatus Physics::doorStatus(Id id) const {
    const auto it=impl->entries.find(id);
    if(it==impl->entries.end()||!it->second.hinge)return {};
    const auto& e=it->second;
    return {e.hinge->GetCurrentAngle(),e.hinge->GetTargetAngle(),motion(id).angular.y,
            e.doorState,e.hinge->GetMotorState()==j::EMotorState::Position,impl->contacts.doorContact.at(id)};
}
std::span<const PhysicsImpact> Physics::impacts() const { return {impl->contacts.events.data(),impl->contacts.count}; }
std::span<const Id> Physics::paneImpacts() const { return impl->contacts.paneEvents; }
bool Physics::grab(Id id, Vec3 eye, Vec3 forward) {
    auto it = impl->entries.find(id);
    if (it == impl->entries.end() || it->second.role != Role::Prop || dot(forward,forward) < .001f) return false;
    release();
    impl->grabbed = id;
    impl->trackingTime = 0;
    impl->turnGrace = 0;
    impl->cameraRate = 0;
    impl->sweepFraction = 1;
    impl->occluded = false;
    impl->previousForward = unit(forward);
    impl->pickupOrientation = from(impl->bodies().GetRotation(it->second.body));
    const auto goal = impl->target(eye,forward);
    impl->event("selected",id,eye,forward,goal);
    impl->servo.attach(impl->world,it->second.body,vec(goal));
    impl->contacts.thrownUntil.erase(id);
    auto* motion = impl->world.GetBodyLockInterfaceNoLock().TryGetBody(it->second.body)->GetMotionProperties();
    impl->preCarryDamping = motion->GetAngularDamping();
    motion->SetAngularDamping(5.f);
    if(impl->trace.is_open())impl->contacts.tracked = it->second.body;
    impl->event("attached",id,eye,forward,goal);
    return true;
}
void Physics::release(Vec3 throwVelocity) {
    if (!held()) return;
    const auto id = held();
    if (auto* body = impl->world.GetBodyLockInterfaceNoLock().TryGetBody(impl->body(id)))
        body->GetMotionProperties()->SetAngularDamping(impl->preCarryDamping);
    impl->servo.detach();
    impl->grabbed = 0;
    impl->contacts.tracked = {};
    if (dot(throwVelocity,throwVelocity) > 0) {
        impl->contacts.thrownUntil.insert_or_assign(id,impl->tick+thrownImpactTicks);
        impl->bodies().SetLinearVelocity(impl->body(id),vec(throwVelocity));
        impl->event("thrown",id);
    } else impl->event("released",id);
}
Id Physics::held() const { return impl->grabbed; }
void Physics::step(float dt, Vec3 eye, Vec3 forward,std::optional<Vec3> playerFeet,bool crouched) {
    if (!(dt > 0)) return;
    impl->contacts.count=0;
    impl->contacts.paneEvents.clear();
    impl->contacts.stepSeconds=dt;
    ++impl->tick;
    impl->contacts.tick=impl->tick;
    for(auto& [id,contact]:impl->contacts.doorContact){
        auto& e=impl->entries.at(id);
        contact=0;
        if(e.doorState==DoorState::Stalled)continue;
        const float angle=e.hinge->GetCurrentAngle(), target=e.hinge->GetTargetAngle();
        const float speed=impl->bodies().GetAngularVelocity(e.body).GetY();
        const float error=target-angle;
        if(playerFeet){
            const Vec3 offset=*playerFeet-e.pivot;
            const float height=2*(capsuleRadius+(crouched?crouchHalfSegment:capsuleHalfSegment));
            if(offset.y<e.doorHalf.y&&offset.y+height>-e.doorHalf.y&&
               std::hypot(offset.x,offset.z)<2*e.doorHalf.x+e.doorHalf.z+capsuleRadius+.10f){
                const Vec3 closedWidth=cross({0,1,0},e.closedFacing);
                const auto gap=[&](float a){
                    const Quat rotation{0,std::sin(a*.5f),0,std::cos(a*.5f)};
                    const float x=dot(offset,rotate(rotation,closedWidth));
                    const float z=dot(offset,rotate(rotation,e.closedFacing));
                    return std::hypot(x-std::clamp(x,0.f,2*e.doorHalf.x),
                                      std::max(0.f,std::abs(z)-e.doorHalf.z));
                };
                // Guard the next tick of both intended rotation and current momentum.
                const float swing=std::clamp(error,-doorSpeedLimit*dt,doorSpeedLimit*dt);
                const float gapNow=gap(angle);
                const auto clips=[&](float delta){
                    const float next=std::min(gap(angle+delta*.5f),gap(angle+delta));
                    return next<capsuleRadius+.01f&&next<gapNow-.0001f;
                };
                if(clips(swing)||clips(speed*dt)){
                    e.hinge->SetMotorState(j::EMotorState::Off);
                    impl->bodies().SetAngularVelocity(e.body,j::Vec3::sZero());
                    e.doorState=DoorState::PlayerBlocked;
                    e.stalledFor=0;
                    continue;
                }
            }
        }
        if(e.doorState==DoorState::PlayerBlocked){
            e.hinge->SetMotorState(j::EMotorState::Position);
            impl->bodies().ActivateBody(e.body);
        }
        if(std::abs(error)<doorLatchTolerance&&std::abs(speed)<.12f){
            e.doorState=target==0.f?DoorState::Latched:DoorState::Open;
            e.stalledFor=0;
        }else{
            e.doorState=DoorState::Driving;
            e.stalledFor=std::abs(speed)<.08f?e.stalledFor+dt:0.f;
            if(e.stalledFor>=doorStallSeconds){
                e.doorState=DoorState::Stalled;
                e.hinge->SetMotorState(j::EMotorState::Off);
            }
        }
    }
    std::erase_if(impl->contacts.thrownUntil,[&](const auto& thrown){return thrown.second<impl->tick;});
    Vec3 goal{};
    if (held()) {
        goal = impl->target(eye,forward);
        const auto& entry = impl->entries.at(held());
        const auto* body = impl->world.GetBodyLockInterfaceNoLock().TryGetBody(entry.body);
        const auto transform = body->GetCenterOfMassTransform();
        const auto center = from(transform.GetTranslation());
        const float error = length(goal - center);
        const auto direction = unit(forward);
        impl->cameraRate = std::acos(std::clamp(dot(direction,impl->previousForward),-1.f,1.f))/dt;
        impl->previousForward = direction;
        // A turn can move the desired point several metres while the prop is still beside the player.
        impl->turnGrace = impl->cameraRate > 9.f ? .12f : std::max(0.f,impl->turnGrace-dt);
        impl->distanceToCenter = length(center-eye);
        const auto localEye = transform.InversedRotationTranslation()*vec(eye);
        impl->distanceToBounds = std::sqrt(body->GetShape()->GetLocalBounds().GetSqDistanceTo(localEye));
        impl->sweepFraction = 1.f;
        impl->occluded = false;
        const float startError = std::max(.78f,.5f*entry.holdRadius);
        const float errorThreshold = impl->trackingTime > 0 ? startError*.75f : startError;
        if (error > errorThreshold) {
            const auto delta = vec(goal-center);
            Sweep sweep(delta);
            const j::RShapeCast cast{body->GetShape(),j::Vec3::sReplicate(1.f),transform,delta};
            j::ShapeCastSettings settings;
            settings.mUseShrunkenShapeAndConvexRadius = true;
            const j::IgnoreSingleBodyFilter filter(entry.body);
            impl->world.GetNarrowPhaseQuery().CastShape(cast,settings,transform.GetTranslation(),sweep,{},{},filter);
            impl->sweepFraction = sweep.fraction;
            if (impl->distanceToCenter > .35f)
                impl->occluded = ray(eye,center-eye,impl->distanceToCenter-.12f,held()).id != 0;
        }
        const bool blocked = impl->sweepFraction < .82f || impl->occluded;
        if (blocked && impl->turnGrace <= 0) impl->trackingTime += dt;
        else impl->trackingTime = std::max(0.f,impl->trackingTime-2.f*dt);
        const bool tooFar = impl->distanceToBounds > 3.25f || impl->distanceToCenter > 4.8f;
        if (tooFar || impl->trackingTime >= .30f) {
            impl->event(tooFar?"reach_release":"obstruction_release",held(),eye,forward,goal);
            release();
        } else {
            impl->contacts.peakEstimatedImpulse = 0;
            impl->servo.update(impl->world,vec(goal),dt);
            impl->event("pre_solve",held(),eye,forward,goal);
        }
    }
    if (impl->world.Update(dt,1,&impl->scratch,&impl->jobs) != j::EPhysicsUpdateError::None)
        throw std::runtime_error("Jolt simulation capacity reached");
    if (held()) impl->event("post_solve",held(),eye,forward,goal);
}
}

