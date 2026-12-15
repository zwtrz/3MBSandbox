#include <windows.h>
#include <d3d11.h>
#include <d3dcompiler.h>
#include <DirectXMath.h>
#include <wrl/client.h>
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include "../../game/physics_grab.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using Microsoft::WRL::ComPtr;
using namespace DirectX;
namespace {
namespace j=JPH;
constexpr UINT kWidth=1280,kHeight=720;
constexpr float kPi=3.14159265358979323846f,kEyeHeight=1.65f,kPlayerRadius=.3f;
constexpr float kObjectHalf=.19f,kMouseRadiansPerPixel=.0025f;
constexpr float kObjectTargetRange=2.0f,kDoorTargetRange=2.5f;

struct Instance{XMFLOAT3 position,scale;XMFLOAT4 color;XMFLOAT4 rotation{0,0,0,1};};
struct Vertex{XMFLOAT3 position;};
struct Constants{XMFLOAT4X4 viewProjection;};
struct HudConstants{XMFLOAT2 viewport;XMFLOAT2 padding{};XMFLOAT4 color;};
struct State{
    XMFLOAT3 player{0,kEyeHeight,-6},object{1,.35f,-.5f},velocity{};XMFLOAT4 rotation{0,0,0,1};
    float yaw{},pitch{};bool doorOpen{},grabbed{};
};
constexpr std::array<XMFLOAT3,3> furniture{{{0,.55f,.4f},{-2.75f,1,.9f},{2.65f,.55f,.5f}}};
constexpr std::array<XMFLOAT3,3> furnitureHalf{{{.8f,.55f,.55f},{.55f,1,.4f},{.9f,.55f,.9f}}};
struct Broad final:j::BroadPhaseLayerInterface{j::uint GetNumBroadPhaseLayers()const override{return 2;}j::BroadPhaseLayer GetBroadPhaseLayer(j::ObjectLayer l)const override{return j::BroadPhaseLayer(static_cast<j::BroadPhaseLayer::Type>(l));}
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
const char*GetBroadPhaseLayerName(j::BroadPhaseLayer l)const override{return static_cast<j::BroadPhaseLayer::Type>(l)?"moving":"static";}
#endif
};
struct ObjectBroad final:j::ObjectVsBroadPhaseLayerFilter{bool ShouldCollide(j::ObjectLayer a,j::BroadPhaseLayer b)const override{return a==1||static_cast<j::BroadPhaseLayer::Type>(b)==1;}};
struct Pair final:j::ObjectLayerPairFilter{bool ShouldCollide(j::ObjectLayer a,j::ObjectLayer b)const override{return a==1||b==1;}};
struct PhysicsWorld{
    Broad broad;ObjectBroad objectBroad;Pair pair;j::TempAllocatorImpl temp{4*1024*1024};j::JobSystemSingleThreaded jobs{j::cMaxPhysicsJobs};j::PhysicsSystem physics;j::BodyID object,receiver,door;cg::detail::GrabServo servo;
    PhysicsWorld(){physics.Init(128,0,1024,256,broad,objectBroad,pair);physics.SetGravity(j::Vec3(0,-9.81f,0));auto&bi=physics.GetBodyInterface();
        auto box=[&](float x,float y,float z,float hx,float hy,float hz){j::BodyCreationSettings s(new j::BoxShape(j::Vec3(hx,hy,hz)),j::RVec3(x,y,z),j::Quat::sIdentity(),j::EMotionType::Static,0);s.mFriction=.8f;s.mRestitution=.05f;auto id=bi.CreateAndAddBody(s,j::EActivation::DontActivate);if(id.IsInvalid())throw std::runtime_error("Jolt static body creation failed");};
        box(0,-.12f,0,4,.12f,4);box(0,3.12f,0,4,.12f,4);box(-4,1.5f,0,.1f,1.5f,4);box(4,1.5f,0,.1f,1.5f,4);box(0,1.5f,4,4,1.5f,.1f);
        box(-2.4f,1.5f,-4,1.6f,1.5f,.1f);box(2.4f,1.5f,-4,1.6f,1.5f,.1f);box(0,2.7f,-4,.8f,.3f,.1f);
        for(size_t i=0;i<furniture.size();++i)box(furniture[i].x,furniture[i].y,furniture[i].z,furnitureHalf[i].x,furnitureHalf[i].y,furnitureHalf[i].z);
        setDoor(false);
        j::BodyCreationSettings s(new j::BoxShape(j::Vec3(kObjectHalf,kObjectHalf,kObjectHalf)),j::RVec3(1,.35f,-.5f),j::Quat::sIdentity(),j::EMotionType::Dynamic,1);s.mFriction=.65f;s.mRestitution=.18f;s.mMotionQuality=j::EMotionQuality::LinearCast;s.mLinearDamping=.03f;s.mAngularDamping=.08f;s.mOverrideMassProperties=j::EOverrideMassProperties::CalculateInertia;s.mMassPropertiesOverride.mMass=1;object=bi.CreateAndAddBody(s,j::EActivation::Activate);if(object.IsInvalid())throw std::runtime_error("Jolt object creation failed");
        j::BodyCreationSettings r(new j::BoxShape(j::Vec3(.58f,.16f,.22f)),j::RVec3(0,.30f,1.25f),j::Quat::sIdentity(),j::EMotionType::Dynamic,1);r.mFriction=.92f;r.mRestitution=.04f;r.mLinearDamping=.08f;r.mAngularDamping=.15f;r.mOverrideMassProperties=j::EOverrideMassProperties::CalculateInertia;r.mMassPropertiesOverride.mMass=3;receiver=bi.CreateAndAddBody(r,j::EActivation::Activate);if(receiver.IsInvalid())throw std::runtime_error("Jolt receiver creation failed");physics.OptimizeBroadPhase();
    }
    void releaseGrab(){servo.detach();}
    void setDoor(bool open){auto&bi=physics.GetBodyInterface();if(open){if(!door.IsInvalid()){bi.RemoveBody(door);bi.DestroyBody(door);door=j::BodyID();}}else if(door.IsInvalid()){j::BodyCreationSettings s(new j::BoxShape(j::Vec3(.775f,1.175f,.06f)),j::RVec3(0,1.2f,-4),j::Quat::sIdentity(),j::EMotionType::Static,0);door=bi.CreateAndAddBody(s,j::EActivation::DontActivate);}}
    void sync(State&s){releaseGrab();auto&bi=physics.GetBodyInterface();bi.SetPosition(object,j::RVec3(s.object.x,s.object.y,s.object.z),j::EActivation::Activate);bi.SetRotation(object,j::Quat(s.rotation.x,s.rotation.y,s.rotation.z,s.rotation.w),j::EActivation::Activate);bi.SetLinearVelocity(object,j::Vec3(s.velocity.x,s.velocity.y,s.velocity.z));bi.SetAngularVelocity(object,j::Vec3::sZero());}
    void reset(){releaseGrab();auto&bi=physics.GetBodyInterface();bi.SetPosition(object,j::RVec3(1,.35f,-.5f),j::EActivation::Activate);bi.SetRotation(object,j::Quat::sIdentity(),j::EActivation::Activate);bi.SetLinearVelocity(object,j::Vec3::sZero());bi.SetAngularVelocity(object,j::Vec3::sZero());bi.SetPosition(receiver,j::RVec3(0,.30f,1.25f),j::EActivation::Activate);bi.SetRotation(receiver,j::Quat::sIdentity(),j::EActivation::Activate);bi.SetLinearVelocity(receiver,j::Vec3::sZero());bi.SetAngularVelocity(receiver,j::Vec3::sZero());}
    void step(State&s,float dt){auto&bi=physics.GetBodyInterface();if(s.grabbed){
            const float cp=std::cos(s.pitch);
            const j::RVec3 target(s.player.x+std::sin(s.yaw)*cp*1.35f,s.player.y+std::sin(s.pitch)*1.35f,s.player.z+std::cos(s.yaw)*cp*1.35f);
            if(!servo.active())servo.attach(physics,object,target);
            servo.update(physics,target,dt);
        }else releaseGrab();
        if(physics.Update(dt,1,&temp,&jobs)!=j::EPhysicsUpdateError::None)throw std::runtime_error("Jolt update failed");auto p=bi.GetPosition(object),v=bi.GetLinearVelocity(object);auto q=bi.GetRotation(object);s.object={float(p.GetX()),float(p.GetY()),float(p.GetZ())};s.velocity={v.GetX(),v.GetY(),v.GetZ()};s.rotation={q.GetX(),q.GetY(),q.GetZ(),q.GetW()};}
};
Instance ReceiverInstance(PhysicsWorld&world){auto&bi=world.physics.GetBodyInterface();const auto p=bi.GetPosition(world.receiver);const auto q=bi.GetRotation(world.receiver);return {{float(p.GetX()),float(p.GetY()),float(p.GetZ())},{1.16f,.32f,.44f},{.16f,.72f,.82f,1},{q.GetX(),q.GetY(),q.GetZ(),q.GetW()}};}
std::unique_ptr<PhysicsWorld> gPhysics;
struct Aabb{XMFLOAT3 min,max;};
enum class Target{None,Door,Object};
struct Hit{Target target{Target::None};float distance{std::numeric_limits<float>::infinity()};};
bool RayAabb(XMFLOAT3 origin,XMFLOAT3 dir,const Aabb&box,float maxRange,float&distance){
    float lo=0,hi=maxRange;
    const float o[]={origin.x,origin.y,origin.z},d[]={dir.x,dir.y,dir.z};
    const float mn[]={box.min.x,box.min.y,box.min.z},mx[]={box.max.x,box.max.y,box.max.z};
    for(int axis=0;axis<3;++axis){if(std::abs(d[axis])<1e-7f){if(o[axis]<mn[axis]||o[axis]>mx[axis])return false;continue;}
        float a=(mn[axis]-o[axis])/d[axis],b=(mx[axis]-o[axis])/d[axis];if(a>b)std::swap(a,b);lo=std::max(lo,a);hi=std::min(hi,b);if(lo>hi)return false;}
    distance=lo;return hi>=0&&lo<=maxRange;
}
Aabb Box(XMFLOAT3 c,XMFLOAT3 h){return {{c.x-h.x,c.y-h.y,c.z-h.z},{c.x+h.x,c.y+h.y,c.z+h.z}};}
Aabb ReceiverBounds(){const auto i=ReceiverInstance(*gPhysics);const auto q=i.rotation;const float x=q.x,y=q.y,z=q.z,w=q.w;const XMFLOAT3 h{i.scale.x*.5f,i.scale.y*.5f,i.scale.z*.5f};const XMFLOAT3 e{std::abs(1-2*(y*y+z*z))*h.x+std::abs(2*(x*y-w*z))*h.y+std::abs(2*(x*z+w*y))*h.z,std::abs(2*(x*y+w*z))*h.x+std::abs(1-2*(x*x+z*z))*h.y+std::abs(2*(y*z-w*x))*h.z,std::abs(2*(x*z-w*y))*h.x+std::abs(2*(y*z+w*x))*h.y+std::abs(1-2*(x*x+y*y))*h.z};return Box(i.position,e);}
Hit CenterRayTarget(const State&s){
    const float cp=std::cos(s.pitch);const XMFLOAT3 dir{std::sin(s.yaw)*cp,std::sin(s.pitch),std::cos(s.yaw)*cp};
    Hit nearest;auto add=[&](const Aabb&b,Target target,float range){float d;if(RayAabb(s.player,dir,b,range,d)&&d<nearest.distance)nearest={target,d};};
    auto blocker=[&](const Aabb&b){add(b,Target::None,kDoorTargetRange);};
    // Room surfaces follow the rendered 8-unit-wide, 3-unit-tall room. Split front wall surrounds the doorway.
    blocker(Box({0,-.12f,0},{4,.12f,4}));blocker(Box({0,3.12f,0},{4,.12f,4}));
    blocker(Box({-4,1.5f,0},{.1f,1.5f,4}));blocker(Box({4,1.5f,0},{.1f,1.5f,4}));blocker(Box({0,1.5f,4},{4,1.5f,.1f}));
    blocker(Box({-2.4f,1.5f,-4},{1.6f,1.5f,.1f}));blocker(Box({2.4f,1.5f,-4},{1.6f,1.5f,.1f}));blocker(Box({0,2.7f,-4},{.8f,.3f,.1f}));
    if(!s.doorOpen)add(Box({0,1.2f,-4},{.775f,1.175f,.06f}),Target::Door,kDoorTargetRange);
    for(std::size_t i=0;i<furniture.size();++i)blocker(Box(furniture[i],furnitureHalf[i]));
    if(s.doorOpen)add(Box({0,1.2f,-4},{.72f,1.1f,.10f}),Target::Door,kDoorTargetRange);
    if(gPhysics)blocker(ReceiverBounds());
    add(Box(s.object,{kObjectHalf,kObjectHalf,kObjectHalf}),Target::Object,kObjectTargetRange);
    return nearest;
}

HWND gWindow{};UINT gClientWidth=kWidth,gClientHeight=kHeight;bool gRunning=true;
State gState{};std::wstring gNotice=L"Walk through the door and explore the room.";
struct InputState {
    std::array<bool,256> down{},pressed{};
    LONG mouseDx{},mouseDy{};
    bool focused{},minimized{};
};
InputState gInput{};bool gMouseCaptured{};int gCursorHideCalls{};
ComPtr<ID3D11Device> gDevice;ComPtr<ID3D11DeviceContext> gContext;ComPtr<IDXGISwapChain> gSwapChain;
ComPtr<ID3D11RenderTargetView> gTarget;ComPtr<ID3D11DepthStencilView> gDepthView;
ComPtr<ID3D11Buffer> gVertexBuffer,gIndexBuffer,gInstanceBuffer,gConstantBuffer,gHudBuffer;
ComPtr<ID3D11VertexShader> gVS,gHudVS;ComPtr<ID3D11PixelShader> gPS;ComPtr<ID3D11InputLayout> gLayout;
ComPtr<ID3D11RasterizerState> gRaster;ComPtr<ID3D11DepthStencilState> gDepth,gHudDepth;
std::vector<Instance> gWorld;

float Dist2(float ax,float az,float bx,float bz){const float x=ax-bx,z=az-bz;return x*x+z*z;}
void ClearInput(InputState&input){input.down.fill(false);input.pressed.fill(false);input.mouseDx=0;input.mouseDy=0;}
void ResetInputOnFocusLoss(InputState&input){input.focused=false;ClearInput(input);}
void KeyDown(InputState&input,unsigned key,bool wasDown){if(key>=input.down.size())return;if(!wasDown){input.down[key]=true;input.pressed[key]=true;}}
void KeyUp(InputState&input,unsigned key){if(key<input.down.size())input.down[key]=false;}
bool KeyPressed(int key){if(key<0||static_cast<std::size_t>(key)>=gInput.pressed.size())return false;const bool result=gInput.focused&&!gInput.minimized&&gInput.pressed[static_cast<std::size_t>(key)];gInput.pressed[static_cast<std::size_t>(key)]=false;return result;}
XMFLOAT3 Forward(){const float cp=std::cos(gState.pitch);return {std::sin(gState.yaw)*cp,std::sin(gState.pitch),std::cos(gState.yaw)*cp};}
constexpr float kPitchLimit=1.5f;
void ApplyMouseDelta(State&s,LONG dx,LONG dy){s.yaw+=static_cast<float>(dx)*kMouseRadiansPerPixel;s.pitch=std::clamp(s.pitch-static_cast<float>(dy)*kMouseRadiansPerPixel,-kPitchLimit,kPitchLimit);}
bool DoorOverlapsPlayer(const State&s){return std::abs(s.player.x)<=.775f+kPlayerRadius&&std::abs(s.player.z+4.0f)<=.06f+kPlayerRadius;}
bool ToggleDoor(State&s){
    if(Dist2(s.player.x,s.player.z,0,-4)>=5.0f)return false;
    if(s.doorOpen&&DoorOverlapsPlayer(s))return false;
    s.doorOpen=!s.doorOpen;return true;
}
bool CanOccupy(float x,float z,bool doorOpen){
    if(std::abs(x)>=3.65f&&z>=-4.1f&&z<=4.1f)return false;
    if(z>=3.65f&&z<=4.35f&&std::abs(x)<=4.1f)return false;
    if(z>=-4.35f&&z<=-3.65f){if(std::abs(x)>.85f||!doorOpen)return false;}
    for(std::size_t i=0;i<furniture.size();++i){
        const float hx=furnitureHalf[i].x+kPlayerRadius,hz=furnitureHalf[i].z+kPlayerRadius;
        if(std::abs(x-furniture[i].x)<hx&&std::abs(z-furniture[i].z)<hz)return false;
    }
    return true;
}
void Move(float dx,float dz){
    float x=gState.player.x+dx,z=gState.player.z;
    if(CanOccupy(x,z,gState.doorOpen))gState.player.x=x;
    x=gState.player.x;z=gState.player.z+dz;
    if(CanOccupy(x,z,gState.doorOpen))gState.player.z=z;
}
void PhysicsStep(State&s,float dt){
    if(gPhysics)gPhysics->step(s,dt);
}
std::string Serialize(const State&s){std::ostringstream o;o.precision(std::numeric_limits<float>::max_digits10);o<<"E11 2\n"<<s.player.x<<' '<<s.player.y<<' '<<s.player.z<<' '<<s.yaw<<' '<<s.pitch<<' '<<s.doorOpen<<' '<<s.object.x<<' '<<s.object.y<<' '<<s.object.z<<' '<<s.velocity.x<<' '<<s.velocity.y<<' '<<s.velocity.z<<' '<<s.rotation.x<<' '<<s.rotation.y<<' '<<s.rotation.z<<' '<<s.rotation.w<<' '<<s.grabbed<<'\n';return o.str();}
bool Deserialize(const std::string&text,State&out){
    std::istringstream i(text);std::string magic;int version;State s;int door,grab;
    if(!(i>>magic>>version)||magic!="E11"||(version!=1&&version!=2)||!(i>>s.player.x>>s.player.y>>s.player.z>>s.yaw>>s.pitch>>door>>s.object.x>>s.object.y>>s.object.z>>s.velocity.x>>s.velocity.y>>s.velocity.z))return false;
    if(version==2&&!(i>>s.rotation.x>>s.rotation.y>>s.rotation.z>>s.rotation.w))return false;
    if(!(i>>grab))return false;
    std::string extra;if(i>>extra)return false;
    if((door!=0&&door!=1)||(grab!=0&&grab!=1))return false;
    const float values[]={s.player.x,s.player.y,s.player.z,s.yaw,s.pitch,s.object.x,s.object.y,s.object.z,s.velocity.x,s.velocity.y,s.velocity.z,s.rotation.x,s.rotation.y,s.rotation.z,s.rotation.w};
    for(float v:values)if(!std::isfinite(v)||std::abs(v)>100.0f)return false;
    if(s.player.y<1.0f||s.player.y>2.2f||s.object.y<0.0f)return false;
    s.doorOpen=door!=0;s.grabbed=grab!=0;out=s;return true;
}
bool SaveFile(const std::filesystem::path&path,const State&s){
    auto temp=path;temp+=L".tmp";const auto data=Serialize(s);
    {std::ofstream f(temp,std::ios::binary|std::ios::trunc);if(!f)return false;f.write(data.data(),static_cast<std::streamsize>(data.size()));f.flush();if(!f)return false;}
    return MoveFileExW(temp.c_str(),path.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH)!=FALSE;
}
bool LoadFile(const std::filesystem::path&path,State&out){
    std::ifstream f(path,std::ios::binary);if(!f)return false;
    f.seekg(0,std::ios::end);const auto size=f.tellg();if(size<0||size>4096)return false;f.seekg(0,std::ios::beg);
    std::string data(static_cast<std::size_t>(size),'\0');f.read(data.data(),static_cast<std::streamsize>(data.size()));return f.good()||f.eof()?Deserialize(data,out):false;
}
bool LogicTests(){
    j::RegisterDefaultAllocator();j::Factory::sInstance=new j::Factory();j::RegisterTypes();gPhysics=std::make_unique<PhysicsWorld>();
    State s{};
    InputState input{};input.focused=true;KeyDown(input,'W',false);KeyDown(input,'E',false);KeyDown(input,'F',false);input.mouseDx=13;input.mouseDy=-9;ResetInputOnFocusLoss(input);if(input.down['W']||input.down['E']||input.down['F']||input.pressed['E']||input.pressed['F']||input.mouseDx||input.mouseDy)return false;input.focused=true;KeyDown(input,'W',true);KeyDown(input,'E',true);if(input.down['W']||input.pressed['W']||input.down['E']||input.pressed['E'])return false;KeyDown(input,'W',false);KeyDown(input,'E',false);if(!input.down['W']||!input.pressed['W']||!input.down['E']||!input.pressed['E'])return false;
    State view{};ApplyMouseDelta(view,20,-8);if(std::abs(view.yaw-.05f)>1e-6f||std::abs(view.pitch-.02f)>1e-6f)return false;ApplyMouseDelta(view,0,1000);if(view.pitch!=-kPitchLimit)return false;ApplyMouseDelta(view,0,-2000);if(view.pitch!=kPitchLimit)return false;
    if(CanOccupy(0,-4.0f,false)||!CanOccupy(0,-4.0f,true)||CanOccupy(1.2f,-4.0f,true))return false;
    if(CanOccupy(0,.4f,true)||CanOccupy(-2.75f,.9f,true))return false;
    State door{};door.doorOpen=true;door.player.z=-4.0f;if(ToggleDoor(door)||!door.doorOpen)return false;door.player.z=-3.5f;if(!ToggleDoor(door)||door.doorOpen)return false;
    s.doorOpen=true;gPhysics->sync(s);for(int i=0;i<120;++i)PhysicsStep(s,1.0f/60.0f);if(s.object.y<kObjectHalf-.03f||s.object.y>.5f)return false;
    State prop{};prop.doorOpen=true;prop.object={0,2,.4f};gPhysics->sync(prop);for(int i=0;i<120;++i)PhysicsStep(prop,1.0f/60.0f);if(prop.object.y<1.20f||prop.object.y>1.55f)return false;
    State replayA{};replayA.object={-1,2,-1};gPhysics->sync(replayA);gPhysics->physics.GetBodyInterface().SetAngularVelocity(gPhysics->object,j::Vec3(0,3,0));for(int i=0;i<30;++i)PhysicsStep(replayA,1.0f/60.0f);if(std::abs(replayA.rotation.y)<.1f)return false;const XMFLOAT4 replayQuat=replayA.rotation;const XMFLOAT3 replayPos=replayA.object;State replayB{};replayB.object={-1,2,-1};gPhysics->sync(replayB);gPhysics->physics.GetBodyInterface().SetAngularVelocity(gPhysics->object,j::Vec3(0,3,0));for(int i=0;i<30;++i)PhysicsStep(replayB,1.0f/60.0f);if(std::abs(replayPos.y-replayB.object.y)>1e-5f||std::abs(replayPos.x-replayB.object.x)>1e-5f||std::abs(replayQuat.x-replayB.rotation.x)>1e-5f||std::abs(replayQuat.y-replayB.rotation.y)>1e-5f||std::abs(replayQuat.z-replayB.rotation.z)>1e-5f||std::abs(replayQuat.w-replayB.rotation.w)>1e-5f)return false;
    auto&bodyInterface=gPhysics->physics.GetBodyInterface();bodyInterface.SetRotation(gPhysics->receiver,j::Quat::sRotation(j::Vec3::sAxisY(),.55f),j::EActivation::Activate);const auto renderedReceiver=ReceiverInstance(*gPhysics);const auto receiverQuat=bodyInterface.GetRotation(gPhysics->receiver);if(std::abs(renderedReceiver.rotation.y)<.1f||renderedReceiver.rotation.x!=receiverQuat.GetX()||renderedReceiver.rotation.y!=receiverQuat.GetY()||renderedReceiver.rotation.z!=receiverQuat.GetZ()||renderedReceiver.rotation.w!=receiverQuat.GetW())return false;
    gPhysics->reset();bodyInterface.SetPosition(gPhysics->object,j::RVec3(0,.38f,-2),j::EActivation::Activate);bodyInterface.SetPosition(gPhysics->receiver,j::RVec3(0,.30f,-.85f),j::EActivation::Activate);bodyInterface.SetLinearVelocity(gPhysics->object,j::Vec3(0,0,8));State collision{};collision.object={0,.38f,-2};float receiverPeak=0;for(int i=0;i<18;++i){PhysicsStep(collision,1.0f/60.0f);receiverPeak=(std::max)(receiverPeak,bodyInterface.GetLinearVelocity(gPhysics->receiver).GetZ());}if(receiverPeak<.05f){std::cerr<<"dynamic momentum transfer test failed: peak_receiver_z="<<receiverPeak<<" receiver_z="<<bodyInterface.GetLinearVelocity(gPhysics->receiver).GetZ()<<" object_z="<<bodyInterface.GetPosition(gPhysics->object).GetZ()<<" object_vz="<<bodyInterface.GetLinearVelocity(gPhysics->object).GetZ()<<" receiver_y="<<bodyInterface.GetPosition(gPhysics->receiver).GetY()<<"\n";return false;}gPhysics->reset();
    bodyInterface.SetPosition(gPhysics->receiver,j::RVec3(0,1.65f,1),j::EActivation::Activate);State occlusion{};occlusion.player={0,1.65f,0};occlusion.object={0,1.65f,1.9f};if(CenterRayTarget(occlusion).target==Target::Object){std::cerr<<"receiver ray occlusion test failed\n";return false;}gPhysics->reset();
    bodyInterface.SetPosition(gPhysics->receiver,j::RVec3(0,1.65f,1.35f),j::EActivation::Activate);State held{};held.player={0,1.65f,0};held.object={0,1.65f,1.35f};held.grabbed=true;gPhysics->sync(held);for(int i=0;i<60;++i)PhysicsStep(held,1.0f/60.0f);const auto heldPos=bodyInterface.GetPosition(gPhysics->object);const auto receiverHeld=bodyInterface.GetPosition(gPhysics->receiver);if(!gPhysics->servo.active()||bodyInterface.GetMotionType(gPhysics->object)!=j::EMotionType::Dynamic||std::abs(float(heldPos.GetZ())-1.35f)>.35f){std::cerr<<"bounded dynamic tether test failed\n";return false;}if(std::abs(float(receiverHeld.GetY())-1.65f)<.08f&&std::abs(float(receiverHeld.GetX()))<.08f&&std::abs(float(receiverHeld.GetZ())-1.35f)<.08f){std::cerr<<"collision while held failed to move receiver\n";return false;}
    held.grabbed=false;PhysicsStep(held,1.0f/60.0f);if(gPhysics->servo.active()){std::cerr<<"release left stale constraint\n";return false;}held.grabbed=true;PhysicsStep(held,1.0f/60.0f);if(!gPhysics->servo.active())return false;gPhysics->reset();if(gPhysics->servo.active()){std::cerr<<"reset left stale constraint\n";return false;}
    bodyInterface.SetPosition(gPhysics->receiver,j::RVec3(3.30f,.30f,3.5f),j::EActivation::Activate);State corner{};corner.player={1.15f,.35f,3.5f};corner.yaw=kPi*.5f;corner.object={2.5f,.35f,3.5f};corner.grabbed=true;gPhysics->sync(corner);float peakCornerSpeed=0;for(int i=0;i<180;++i){corner.player.x=i<48?1.15f+float(i)*.008f:1.534f;PhysicsStep(corner,1.0f/60.0f);const auto p=bodyInterface.GetPosition(gPhysics->receiver),v=bodyInterface.GetLinearVelocity(gPhysics->receiver);const float speed=v.Length();peakCornerSpeed=(std::max)(peakCornerSpeed,speed);if(!std::isfinite(speed)||!std::isfinite(float(p.GetX()))||!std::isfinite(float(p.GetY()))||!std::isfinite(float(p.GetZ()))||float(p.GetX())>3.34f||float(p.GetY())<.14f||float(p.GetZ())>3.72f){std::cerr<<"held-object wall-corner stability test failed\n";return false;}}const auto cornerVelocity=bodyInterface.GetLinearVelocity(gPhysics->receiver);if(peakCornerSpeed>10.0f||cornerVelocity.Length()>.8f){std::cerr<<"held-object wall-corner jitter exceeded bounds: peak="<<peakCornerSpeed<<" final="<<cornerVelocity.Length()<<"\n";return false;}gPhysics->reset();
    State fast{};fast.object={-3,1,.9f};gPhysics->sync(fast);gPhysics->physics.GetBodyInterface().SetLinearVelocity(gPhysics->object,j::Vec3(300,0,0));PhysicsStep(fast,1.0f/60.0f);if(fast.object.x>-2.0f)return false;
    State wallThrow{};wallThrow.object={3.5f,.35f,0};gPhysics->sync(wallThrow);bodyInterface.SetLinearVelocity(gPhysics->object,j::Vec3(7,0,0));for(int i=0;i<60;++i){PhysicsStep(wallThrow,1.0f/60.0f);if(!std::isfinite(wallThrow.object.x)||!std::isfinite(wallThrow.velocity.x)){std::cerr<<"thrown box wall collision became non-finite\n";return false;}}if(wallThrow.object.x>3.75f||std::abs(wallThrow.velocity.x)>1.0f){std::cerr<<"thrown box wall collision test failed: x="<<wallThrow.object.x<<" vx="<<wallThrow.velocity.x<<"\n";return false;}gPhysics->reset();
    State restored{};const auto serialized=Serialize(s);if(!Deserialize(serialized,restored)||restored.doorOpen!=s.doorOpen||restored.object.y!=s.object.y)return false;
    if(Deserialize("E11 2\n",restored)||Deserialize("garbage",restored))return false;
    State aim{};aim.player={0,1.65f,0};aim.object={0,1.65f,2};if(CenterRayTarget(aim).target!=Target::Object)return false;
    aim.object={0,1.65f,2.17f};if(CenterRayTarget(aim).target!=Target::Object)return false; // just inside 2 units
    aim.object={0,1.65f,2.21f};if(CenterRayTarget(aim).target==Target::Object)return false; // just outside 2 units
    aim.object={1,1.65f,2};if(CenterRayTarget(aim).target==Target::Object)return false; // off-axis
    aim.player={0,1.65f,-3.5f};aim.object={0,1.65f,2.1f};if(CenterRayTarget(aim).target==Target::Object)return false;
    aim.player={-2.75f,1.65f,-1};aim.object={-2.75f,1.65f,2};if(CenterRayTarget(aim).target==Target::Object)return false; // tall furniture occludes
    aim.player={1.5f,1.65f,-6};aim.doorOpen=true;aim.object={1.5f,1.65f,-.5f};if(CenterRayTarget(aim).target==Target::Object)return false; // front wall occludes
    aim.player={0,1.65f,-1.54f};aim.yaw=kPi;aim.doorOpen=false;aim.object={2,1.65f,-3};if(CenterRayTarget(aim).target!=Target::Door)return false; // closed door at 2.4 units is selectable
    aim.player.z=-1.3f;if(CenterRayTarget(aim).target==Target::Door)return false; // beyond 2.5 units
    aim.player.z=0;
    aim.player.z=-2.0f;aim.doorOpen=true;aim.object={2,1.65f,1};if(CenterRayTarget(aim).target!=Target::Door)return false; // doorway interaction volume in range
    aim.player={0,1.65f,-6};aim.yaw=0;aim.object={0,1.65f,-5};if(CenterRayTarget(aim).target!=Target::Object)return false; // nearer object beats doorway
    aim.grabbed=true;gPhysics->sync(aim);PhysicsStep(aim,1.0f/60.0f);if(CenterRayTarget(aim).target!=Target::Object)return false;
    auto path=std::filesystem::temp_directory_path()/(L"compressedgame-e11-"+std::to_wstring(GetCurrentProcessId())+L".sav");
    const bool stored=SaveFile(path,s)&&LoadFile(path,restored)&&restored.doorOpen==s.doorOpen&&restored.object.y==s.object.y;
    std::error_code ec;std::filesystem::remove(path,ec);auto temp=path;temp+=L".tmp";std::filesystem::remove(temp,ec);if(!stored)return false;
    std::cout<<"Jolt init, quaternion replay/render sync, collision while held, bounded dynamic tether, release/reset cleanup, floor/furniture contact, input, targeting, and room logic checks passed\n";gPhysics.reset();j::UnregisterTypes();delete j::Factory::sInstance;j::Factory::sInstance=nullptr;return true;
}
void Add(float x,float y,float z,float sx,float sy,float sz,XMFLOAT4 c){gWorld.push_back({{x,y,z},{sx,sy,sz},c});}
void BuildWorld(){
    gWorld.clear();
    Add(0,-.12f,0,8,.24f,8,{.23f,.25f,.27f,1});Add(0,3.12f,0,8,.24f,8,{.28f,.31f,.36f,1});
    Add(-4,1.5f,0,.2f,3,8,{.63f,.65f,.66f,1});Add(4,1.5f,0,.2f,3,8,{.63f,.65f,.66f,1});Add(0,1.5f,4,8,3,.2f,{.66f,.67f,.65f,1});
    Add(-2.4f,1.5f,-4,3.2f,3,.2f,{.67f,.68f,.68f,1});Add(2.4f,1.5f,-4,3.2f,3,.2f,{.67f,.68f,.68f,1});Add(0,2.7f,-4,1.6f,.6f,.2f,{.67f,.68f,.68f,1});
    Add(0,.55f,.4f,1.6f,1.1f,1.1f,{.26f,.34f,.42f,1});Add(-2.75f,1,.9f,1.1f,2,.8f,{.42f,.27f,.16f,1});Add(2.65f,.55f,.5f,1.8f,1.1f,1.8f,{.27f,.42f,.34f,1});
}
void SetTitle(){const auto target=CenterRayTarget(gState).target;const wchar_t*hint=target==Target::Door?L"E: door":target==Target::Object?(gState.grabbed?L"F: drop object":L"F: grab object"):L"";std::wstring s=L"E11 physics playground | Door: "+std::wstring(gState.doorOpen?L"OPEN":L"CLOSED")+L" | WASD move / mouse or arrows look / click capture / Esc release / E door / F grab-drop / G throw / F5 save / F9 load | "+hint+L" | "+gNotice;SetWindowTextW(gWindow,s.c_str());}
void HandleInput(){
    if(KeyPressed('R')){gState=State{};if(gPhysics)gPhysics->reset();if(gPhysics)gPhysics->sync(gState);if(gPhysics)gPhysics->setDoor(false);gNotice=L"Prototype reset";}
    if(KeyPressed(VK_F5)){gNotice=SaveFile(L"e11_save.txt",gState)?L"Saved e11_save.txt":L"Save failed";}
    if(KeyPressed(VK_F9)){State loaded;if(LoadFile(L"e11_save.txt",loaded)){gState=loaded;if(gPhysics){gPhysics->sync(gState);gPhysics->setDoor(gState.doorOpen);}gNotice=L"Loaded e11_save.txt";}else gNotice=L"No valid save found";}
    const Target selected=CenterRayTarget(gState).target;
    if(KeyPressed('E')&&selected==Target::Door){if(!ToggleDoor(gState)&&gState.doorOpen)gNotice=L"Move clear of doorway before closing";else{if(gPhysics)gPhysics->setDoor(gState.doorOpen);gNotice=gState.doorOpen?L"Door opened":L"Door closed";}}
    if(KeyPressed('F')&&(gState.grabbed||selected==Target::Object)){if(gState.grabbed){gState.grabbed=false;gNotice=L"Object dropped";}else{gState.grabbed=true;gNotice=L"Object held; press G to throw";}}
    if(KeyPressed('G')&&gState.grabbed){const auto f=Forward();gState.grabbed=false;gState.velocity={f.x*7.0f,f.y*7.0f+2.5f,f.z*7.0f};if(gPhysics){gPhysics->releaseGrab();gPhysics->physics.GetBodyInterface().SetLinearVelocity(gPhysics->object,j::Vec3(gState.velocity.x,gState.velocity.y,gState.velocity.z));}gNotice=L"Object thrown";}
    if(!gInput.focused||gInput.minimized)return;
    const float dt=1.0f/60.0f;const float turn=1.3f*dt;if(gInput.down[VK_LEFT])gState.yaw-=turn;if(gInput.down[VK_RIGHT])gState.yaw+=turn;if(gInput.down[VK_UP])gState.pitch=std::min(kPitchLimit,gState.pitch+turn);if(gInput.down[VK_DOWN])gState.pitch=std::max(-kPitchLimit,gState.pitch-turn);
    const float fx=std::sin(gState.yaw),fz=std::cos(gState.yaw),rx=std::cos(gState.yaw),rz=-std::sin(gState.yaw);float mx=0,mz=0;
    if(gInput.down['W']){mx+=fx;mz+=fz;}if(gInput.down['S']){mx-=fx;mz-=fz;}if(gInput.down['D']){mx+=rx;mz+=rz;}if(gInput.down['A']){mx-=rx;mz-=rz;}
    const float len=std::sqrt(mx*mx+mz*mz);if(len>0)Move(mx/len*2.8f*dt,mz/len*2.8f*dt);
}
void CreateTargets(){
    gTarget.Reset();gDepthView.Reset();ComPtr<ID3D11Texture2D> back;if(SUCCEEDED(gSwapChain->GetBuffer(0,IID_PPV_ARGS(&back))))gDevice->CreateRenderTargetView(back.Get(),nullptr,&gTarget);
    D3D11_TEXTURE2D_DESC d{};d.Width=gClientWidth;d.Height=gClientHeight;d.MipLevels=1;d.ArraySize=1;d.Format=DXGI_FORMAT_D24_UNORM_S8_UINT;d.SampleDesc.Count=1;d.Usage=D3D11_USAGE_DEFAULT;d.BindFlags=D3D11_BIND_DEPTH_STENCIL;
    ComPtr<ID3D11Texture2D> tex;if(SUCCEEDED(gDevice->CreateTexture2D(&d,nullptr,&tex)))gDevice->CreateDepthStencilView(tex.Get(),nullptr,&gDepthView);
}
bool InitGraphics(){
    DXGI_SWAP_CHAIN_DESC sd{};sd.BufferDesc.Width=gClientWidth;sd.BufferDesc.Height=gClientHeight;sd.BufferDesc.Format=DXGI_FORMAT_R8G8B8A8_UNORM;sd.SampleDesc.Count=1;sd.BufferUsage=DXGI_USAGE_RENDER_TARGET_OUTPUT;sd.BufferCount=2;sd.OutputWindow=gWindow;sd.Windowed=TRUE;sd.SwapEffect=DXGI_SWAP_EFFECT_DISCARD;
    const D3D_FEATURE_LEVEL levels[]={D3D_FEATURE_LEVEL_11_0,D3D_FEATURE_LEVEL_10_0};D3D_FEATURE_LEVEL selected{};
    HRESULT hr=D3D11CreateDeviceAndSwapChain(nullptr,D3D_DRIVER_TYPE_HARDWARE,nullptr,0,levels,2,D3D11_SDK_VERSION,&sd,&gSwapChain,&gDevice,&selected,&gContext);if(FAILED(hr))return false;CreateTargets();if(!gTarget||!gDepthView)return false;
    const char* src=R"(
cbuffer Frame:register(b0){row_major float4x4 vp;}
struct In{float3 p:POSITION;float3 t:INSTANCEPOS;float3 s:INSTANCESCALE;float4 c:INSTANCECOLOR;float4 q:INSTANCEROT;};
struct Out{float4 p:SV_POSITION;float4 c:COLOR0;};
Out VSMain(In i){Out o;float3 v=i.p*i.s;float3 qv=i.q.xyz;v+=2.0*cross(qv,cross(qv,v)+i.q.w*v);o.p=mul(float4(v+i.t,1),vp);o.c=i.c;return o;}
cbuffer HUD:register(b1){float2 viewportSize;float2 hudPadding;float4 hudColor;}
Out HudVS(uint id:SV_VertexID){float2 p=float2(0,0);switch(id){case 0:p=float2(-5,-1);break;case 1:p=float2(5,-1);break;case 2:p=float2(5,1);break;case 3:p=float2(-5,-1);break;case 4:p=float2(5,1);break;case 5:p=float2(-5,1);break;case 6:p=float2(-1,-5);break;case 7:p=float2(1,-5);break;case 8:p=float2(1,5);break;case 9:p=float2(-1,-5);break;case 10:p=float2(1,5);break;default:p=float2(-1,5);break;}Out o;o.p=float4(p*float2(2.0/viewportSize.x,-2.0/viewportSize.y),0,1);o.c=hudColor;return o;}
float4 PSMain(Out i):SV_TARGET{return i.c;}
)";ComPtr<ID3DBlob> vs,ps,errors;
    hr=D3DCompile(src,std::strlen(src),"e11",nullptr,nullptr,"VSMain","vs_4_0",D3DCOMPILE_ENABLE_STRICTNESS,0,&vs,&errors);if(FAILED(hr)){if(errors)OutputDebugStringA(static_cast<const char*>(errors->GetBufferPointer()));return false;}
    hr=D3DCompile(src,std::strlen(src),"e11",nullptr,nullptr,"PSMain","ps_4_0",D3DCOMPILE_ENABLE_STRICTNESS,0,&ps,&errors);if(FAILED(hr)){if(errors)OutputDebugStringA(static_cast<const char*>(errors->GetBufferPointer()));return false;}
    ComPtr<ID3DBlob> hudVs;hr=D3DCompile(src,std::strlen(src),"e11",nullptr,nullptr,"HudVS","vs_4_0",D3DCOMPILE_ENABLE_STRICTNESS,0,&hudVs,&errors);if(FAILED(hr)){if(errors)OutputDebugStringA(static_cast<const char*>(errors->GetBufferPointer()));return false;}
    if(FAILED(gDevice->CreateVertexShader(vs->GetBufferPointer(),vs->GetBufferSize(),nullptr,&gVS))||FAILED(gDevice->CreateVertexShader(hudVs->GetBufferPointer(),hudVs->GetBufferSize(),nullptr,&gHudVS))||FAILED(gDevice->CreatePixelShader(ps->GetBufferPointer(),ps->GetBufferSize(),nullptr,&gPS)))return false;
    const D3D11_INPUT_ELEMENT_DESC il[]={{"POSITION",0,DXGI_FORMAT_R32G32B32_FLOAT,0,0,D3D11_INPUT_PER_VERTEX_DATA,0},{"INSTANCEPOS",0,DXGI_FORMAT_R32G32B32_FLOAT,1,0,D3D11_INPUT_PER_INSTANCE_DATA,1},{"INSTANCESCALE",0,DXGI_FORMAT_R32G32B32_FLOAT,1,12,D3D11_INPUT_PER_INSTANCE_DATA,1},{"INSTANCECOLOR",0,DXGI_FORMAT_R32G32B32A32_FLOAT,1,24,D3D11_INPUT_PER_INSTANCE_DATA,1},{"INSTANCEROT",0,DXGI_FORMAT_R32G32B32A32_FLOAT,1,40,D3D11_INPUT_PER_INSTANCE_DATA,1}};
    if(FAILED(gDevice->CreateInputLayout(il,5,vs->GetBufferPointer(),vs->GetBufferSize(),&gLayout)))return false;
    const Vertex vertices[]={{{-.5f,-.5f,-.5f}},{{-.5f,.5f,-.5f}},{{.5f,.5f,-.5f}},{{.5f,-.5f,-.5f}},{{-.5f,-.5f,.5f}},{{-.5f,.5f,.5f}},{{.5f,.5f,.5f}},{{.5f,-.5f,.5f}}};
    const std::uint16_t indices[]={0,1,2,0,2,3,4,6,5,4,7,6,0,5,1,0,4,5,3,2,6,3,6,7,1,5,6,1,6,2,0,3,7,0,7,4};
    auto immutable=[&](UINT bind,const void* data,UINT bytes,ComPtr<ID3D11Buffer>& b){D3D11_BUFFER_DESC d{};d.ByteWidth=bytes;d.Usage=D3D11_USAGE_IMMUTABLE;d.BindFlags=bind;D3D11_SUBRESOURCE_DATA init{};init.pSysMem=data;return SUCCEEDED(gDevice->CreateBuffer(&d,&init,&b));};
    if(!immutable(D3D11_BIND_VERTEX_BUFFER,vertices,sizeof(vertices),gVertexBuffer)||!immutable(D3D11_BIND_INDEX_BUFFER,indices,sizeof(indices),gIndexBuffer))return false;
    D3D11_BUFFER_DESC id{};id.ByteWidth=sizeof(Instance)*32;id.Usage=D3D11_USAGE_DEFAULT;id.BindFlags=D3D11_BIND_VERTEX_BUFFER;if(FAILED(gDevice->CreateBuffer(&id,nullptr,&gInstanceBuffer)))return false;
    D3D11_BUFFER_DESC cd{};cd.ByteWidth=sizeof(Constants);cd.Usage=D3D11_USAGE_DEFAULT;cd.BindFlags=D3D11_BIND_CONSTANT_BUFFER;if(FAILED(gDevice->CreateBuffer(&cd,nullptr,&gConstantBuffer)))return false;
    D3D11_BUFFER_DESC hd{};hd.ByteWidth=sizeof(HudConstants);hd.Usage=D3D11_USAGE_DEFAULT;hd.BindFlags=D3D11_BIND_CONSTANT_BUFFER;if(FAILED(gDevice->CreateBuffer(&hd,nullptr,&gHudBuffer)))return false;
    D3D11_RASTERIZER_DESC rd{};rd.FillMode=D3D11_FILL_SOLID;rd.CullMode=D3D11_CULL_NONE;rd.DepthClipEnable=TRUE;if(FAILED(gDevice->CreateRasterizerState(&rd,&gRaster)))return false;
    D3D11_DEPTH_STENCIL_DESC dd{};dd.DepthEnable=TRUE;dd.DepthWriteMask=D3D11_DEPTH_WRITE_MASK_ALL;dd.DepthFunc=D3D11_COMPARISON_LESS;if(FAILED(gDevice->CreateDepthStencilState(&dd,&gDepth)))return false;
    D3D11_DEPTH_STENCIL_DESC hud{};hud.DepthEnable=FALSE;hud.DepthWriteMask=D3D11_DEPTH_WRITE_MASK_ZERO;if(FAILED(gDevice->CreateDepthStencilState(&hud,&gHudDepth)))return false;
    return true;
}
void Render(){
    const Hit aim=CenterRayTarget(gState);const auto f=Forward();std::vector<Instance> instances=gWorld;
    if(!gState.doorOpen)instances.push_back({{0,1.2f,-4},{1.55f,2.35f,.12f},{.42f,.23f,.12f,1}});
    instances.push_back({gState.object,{.38f,.38f,.38f},{.92f,.62f,.12f,1},gState.rotation});if(gPhysics)instances.push_back(ReceiverInstance(*gPhysics));
    gContext->UpdateSubresource(gInstanceBuffer.Get(),0,nullptr,instances.data(),0,0);
    const XMVECTOR pos=XMVectorSet(gState.player.x,gState.player.y,gState.player.z,0),dir=XMVectorSet(f.x,f.y,f.z,0);
    const XMMATRIX view=XMMatrixLookToLH(pos,dir,XMVectorSet(0,1,0,0));const XMMATRIX proj=XMMatrixPerspectiveFovLH(65*kPi/180.0f,static_cast<float>(gClientWidth)/(std::max)(1u,gClientHeight),.05f,80);
    Constants c{};XMStoreFloat4x4(&c.viewProjection,view*proj);gContext->UpdateSubresource(gConstantBuffer.Get(),0,nullptr,&c,0,0);
    const float clear[]={.035f,.055f,.08f,1};gContext->OMSetRenderTargets(1,gTarget.GetAddressOf(),gDepthView.Get());gContext->ClearRenderTargetView(gTarget.Get(),clear);gContext->ClearDepthStencilView(gDepthView.Get(),D3D11_CLEAR_DEPTH|D3D11_CLEAR_STENCIL,1,0);
    D3D11_VIEWPORT vp{0,0,static_cast<float>(gClientWidth),static_cast<float>(gClientHeight),0,1};gContext->RSSetViewports(1,&vp);gContext->RSSetState(gRaster.Get());gContext->OMSetDepthStencilState(gDepth.Get(),0);
    UINT strides[]={sizeof(Vertex),sizeof(Instance)},offsets[]={0,0};ID3D11Buffer* vb[]={gVertexBuffer.Get(),gInstanceBuffer.Get()};gContext->IASetInputLayout(gLayout.Get());gContext->IASetVertexBuffers(0,2,vb,strides,offsets);gContext->IASetIndexBuffer(gIndexBuffer.Get(),DXGI_FORMAT_R16_UINT,0);gContext->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);gContext->VSSetShader(gVS.Get(),nullptr,0);gContext->VSSetConstantBuffers(0,1,gConstantBuffer.GetAddressOf());gContext->PSSetShader(gPS.Get(),nullptr,0);gContext->DrawIndexedInstanced(36,static_cast<UINT>(instances.size()),0,0,0);
    HudConstants hud{XMFLOAT2(static_cast<float>(gClientWidth),static_cast<float>(gClientHeight)),{},aim.target==Target::None?XMFLOAT4{.62f,.68f,.7f,1}:XMFLOAT4{1,.8f,.38f,1}};gContext->UpdateSubresource(gHudBuffer.Get(),0,nullptr,&hud,0,0);gContext->OMSetDepthStencilState(gHudDepth.Get(),0);gContext->IASetInputLayout(nullptr);gContext->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);gContext->VSSetShader(gHudVS.Get(),nullptr,0);gContext->VSSetConstantBuffers(1,1,gHudBuffer.GetAddressOf());gContext->Draw(12,0);gContext->OMSetDepthStencilState(gDepth.Get(),0);gSwapChain->Present(1,0);
}
void UpdateCursorClip(){
    if(!gMouseCaptured||!gWindow)return;RECT r{};if(!GetClientRect(gWindow,&r))return;
    POINT a{r.left,r.top},b{r.right,r.bottom};ClientToScreen(gWindow,&a);ClientToScreen(gWindow,&b);
    RECT screen{a.x,a.y,b.x,b.y};ClipCursor(&screen);
}
void CaptureMouse(HWND h){if(gMouseCaptured||!gInput.focused||gInput.minimized)return;gMouseCaptured=true;SetCapture(h);ShowCursor(FALSE);++gCursorHideCalls;UpdateCursorClip();}
void ReleaseMouse(){if(gMouseCaptured){gMouseCaptured=false;if(GetCapture()==gWindow)ReleaseCapture();while(gCursorHideCalls>0){ShowCursor(TRUE);--gCursorHideCalls;}}ClipCursor(nullptr);}
void LoseFocus(){ResetInputOnFocusLoss(gInput);ReleaseMouse();}
void GainFocus(){ClearInput(gInput);gInput.focused=!gInput.minimized;}
LRESULT CALLBACK WndProc(HWND h,UINT m,WPARAM w,LPARAM l){
    switch(m){
    case WM_SIZE:
        if(w==SIZE_MINIMIZED){gInput.minimized=true;LoseFocus();return 0;}
        if(gInput.minimized){gInput.minimized=false;if(GetForegroundWindow()==h&&GetFocus()==h)GainFocus();}
        if(gSwapChain){gClientWidth=LOWORD(l);gClientHeight=HIWORD(l);if(gClientWidth&&gClientHeight&&SUCCEEDED(gSwapChain->ResizeBuffers(0,gClientWidth,gClientHeight,DXGI_FORMAT_UNKNOWN,0)))CreateTargets();UpdateCursorClip();}return 0;
    case WM_LBUTTONDOWN:SetFocus(h);if(gInput.focused)CaptureMouse(h);return 0;
    case WM_KEYDOWN:if(w==VK_ESCAPE){ReleaseMouse();return 0;}KeyDown(gInput,static_cast<unsigned>(w),(l&(1LL<<30))!=0);return 0;
    case WM_KEYUP:KeyUp(gInput,static_cast<unsigned>(w));return 0;
    case WM_KILLFOCUS:LoseFocus();return 0;
    case WM_SETFOCUS:if(GetForegroundWindow()==h&&!gInput.minimized)GainFocus();return 0;
    case WM_ACTIVATEAPP:if(w)GainFocus();else LoseFocus();return 0;
    case WM_CAPTURECHANGED:if(gMouseCaptured&&reinterpret_cast<HWND>(l)!=h)ReleaseMouse();return 0;
    case WM_INPUT:
        if(gInput.focused&&GetForegroundWindow()==h&&gMouseCaptured){RAWINPUT raw{};UINT size=sizeof(raw);if(GetRawInputData(reinterpret_cast<HRAWINPUT>(l),RID_INPUT,&raw,&size,sizeof(RAWINPUTHEADER))!=static_cast<UINT>(-1)&&raw.header.dwType==RIM_TYPEMOUSE&&!(raw.data.mouse.usFlags&MOUSE_MOVE_ABSOLUTE)){gInput.mouseDx+=raw.data.mouse.lLastX;gInput.mouseDy+=raw.data.mouse.lLastY;return 0;}}
        break;
    case WM_DESTROY:ReleaseMouse();gRunning=false;PostQuitMessage(0);return 0;
    default:break;
    }
    return DefWindowProcW(h,m,w,l);
}
}

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR command,int show){
    if(command&&std::wstring(command).find(L"--test")!=std::wstring::npos)return LogicTests()?0:1;
    j::RegisterDefaultAllocator();j::Factory::sInstance=new j::Factory();j::RegisterTypes();gPhysics=std::make_unique<PhysicsWorld>();
    WNDCLASSW wc{};wc.lpfnWndProc=WndProc;wc.hInstance=instance;wc.lpszClassName=L"E11BuildingSlice";wc.hCursor=LoadCursor(nullptr,IDC_ARROW);RegisterClassW(&wc);
    RECT r{0,0,static_cast<LONG>(kWidth),static_cast<LONG>(kHeight)};AdjustWindowRect(&r,WS_OVERLAPPEDWINDOW,FALSE);gWindow=CreateWindowW(wc.lpszClassName,L"E11 furnished building graybox",WS_OVERLAPPEDWINDOW,CW_USEDEFAULT,CW_USEDEFAULT,r.right-r.left,r.bottom-r.top,nullptr,nullptr,instance,nullptr);if(!gWindow)return 1;
    RAWINPUTDEVICE mouse{};mouse.usUsagePage=0x01;mouse.usUsage=0x02;mouse.hwndTarget=gWindow;if(!RegisterRawInputDevices(&mouse,1,sizeof(mouse))){MessageBoxW(gWindow,L"Raw mouse input registration failed",L"E11",MB_ICONERROR);return 2;}
    ShowWindow(gWindow,show);BuildWorld();if(!InitGraphics()){MessageBoxW(gWindow,L"DX11 graphics initialization failed",L"E11",MB_ICONERROR);return 2;}SetTitle();
    auto previous=std::chrono::steady_clock::now();double accumulator=0;MSG msg{};
    while(gRunning){while(PeekMessageW(&msg,nullptr,0,0,PM_REMOVE)){if(msg.message==WM_QUIT)gRunning=false;TranslateMessage(&msg);DispatchMessageW(&msg);}const auto now=std::chrono::steady_clock::now();const double dt=std::min(.05,std::chrono::duration<double>(now-previous).count());previous=now;gInput.focused=gInput.focused&&GetForegroundWindow()==gWindow&&!gInput.minimized; if(gInput.focused){ApplyMouseDelta(gState,gInput.mouseDx,gInput.mouseDy);}gInput.mouseDx=gInput.mouseDy=0;accumulator+=dt;while(accumulator>=1.0/60.0){if(gInput.focused)HandleInput();PhysicsStep(gState,1.0f/60.0f);accumulator-=1.0/60.0;}SetTitle();Render();}
    gPhysics.reset();j::UnregisterTypes();delete j::Factory::sInstance;j::Factory::sInstance=nullptr;return 0;
}
