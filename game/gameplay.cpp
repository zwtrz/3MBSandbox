#include "gameplay.hpp"
#include "character_recipe.hpp"
#include "recipes.hpp"

namespace cg {
Supply demand(unsigned seed,unsigned buyer){
    const unsigned local=recipe::draw(seed,1,recipe::Demand)&1;
    return (buyer==2?recipe::draw(seed,2,recipe::Demand)&1:buyer^local)?Supply::Metal:Supply::Wood;
}
Supply supplyKind(const Entity& e){
    if(e.role!=Role::Prop||e.mass>30.f||e.mass<=0.f||!e.id||(e.id>>56)>239)return Supply::None;
    // Restrict offers to ordinary freight and generated lot goods. Never
    // trade a story item, workshop bundle, loose debris or delivery sample.
    const unsigned slot=e.id&4095;
    if(!((slot>=140&&slot<200)||(slot>=512&&slot<2560)))return Supply::None;
    if(e.material==Material::Wood)return Supply::Wood;
    if(e.material==Material::Metal)return Supply::Metal;
    return Supply::None;
}
namespace {
const Vec3 clerk{9.10f,0,3.75f}, dummy{6.9f,0,3.75f};
const Vec3 relayKeeper{9.20f,.08f,142.0f}, relayCabinet{8.20f,.08f,146.2f}, relayMastBeacon{8.50f,8.70f,149.3f};
// Clear paved approach beside the blue cottage's front path.
const Vec3 blueCottageOwner{17.7f,0,12.5f};
Entity part(Id id,Vec3 floor,Vec3 offset,Vec3 half,Material material,Vec3 tint,Shape shape=Shape::Box){
    Entity e{};
    e.id=id;
    e.pose.p=floor+offset;
    e.half=half;
    e.material=material;
    e.tint=tint;
    e.shape=shape;
    return e;
}
}
ClaimAction planPropertyClaim(const PropertyClaim* claim,bool missing,bool holding,bool restored){
    if(!claim)return missing?ClaimAction::Offer:ClaimAction::None;
    if(claim->state!=ClaimState::Requested)return ClaimAction::None;
    if(holding)return ClaimAction::ReturnHeld;
    if(restored)return ClaimAction::ConfirmReturn;
    return ClaimAction::CarryBack;
}
std::string keeperName(Id id){
    constexpr const char* given[]{"Nico","Inez","Beto","Lia","Tito","Mina","Rosa","Rui"};
    constexpr const char* family[]{"Reis","Luz","Castro","Rego","Mota","Neves","Vale","Pinto"};
    id^=id>>33;id*=0xff51afd7ed558ccdULL;id^=id>>33;
    return std::string(given[id&7])+" "+family[(id>>8)&7];
}
WorkOrder planOrder(unsigned seed,unsigned completed){
    if(completed>=2)return {OrderAction::RelayRepair,false};
    unsigned facts=seed;
    facts^=facts>>16; facts*=0x7feb352du;
    facts^=facts>>15; facts*=0x846ca68bu;
    facts^=facts>>16;
    const bool rangeFirst=(facts&1)!=0;
    return {(rangeFirst!=(completed!=0))?OrderAction::RangeCalibration:OrderAction::DoorCycle,
            (facts&2)!=0};
}
void Gameplay::start(Physics& physics){
    if(active)return;
    physics.add(part(clerkId,clerk,{0,.88f,0},{.27f,.88f,.22f},Material::Fabric,{.42f,.79f,.88f}));
    physics.add(part(dummyId,dummy,{0,.89f,0},{.30f,.89f,.24f},Material::Wood,{.96f,.61f,.34f}));
    physics.add(part(blueCottageOwnerId,blueCottageOwner,{0,.88f,0},{.27f,.88f,.22f},Material::Fabric,{.35f,.62f,.91f}));
    active=true;
}
void Gameplay::stop(Physics& physics){
    if(!active)return;
    physics.remove(clerkId);
    physics.remove(dummyId);
    physics.remove(blueCottageOwnerId);
    active=false;
}
void Gameplay::startPoi(Physics& physics){
    if(poiActive)return;
    physics.add(part(relayKeeperId,relayKeeper,{0,.88f,0},{.27f,.88f,.22f},Material::Fabric,{.86f,.68f,.34f}));
    physics.add(part(relayCabinetId,relayCabinet,{0,1.00f,0},{.48f,1.00f,.62f},Material::Metal,{.48f,.54f,.60f}));
    poiActive=true;
}
void Gameplay::stopPoi(Physics& physics){
    if(!poiActive)return;
    physics.remove(relayKeeperId);
    physics.remove(relayCabinetId);
    poiActive=false;
}
void Gameplay::append(std::vector<Entity>& draw,unsigned seed,Vec3 viewer,float time,Id interacting) const{
    const auto resident=[&](Id id,Vec3 pos,Occupation job,float heading){
        const auto d=viewer-pos;
        const float yaw=interacting==id?std::atan2(d.x,d.z):heading;
        AnimInput a{};
        a.phase=float(id%113)*.27f;
        a.stateTime=time;
        if(interacting==id)a.state=CharAnim::Interact;
        drawCitizen(draw,seed,id,job,pos,viewer,yaw,a);
    };
    if(active){
        resident(clerkId,clerk,Occupation::Clerk,1.57f);
        resident(blueCottageOwnerId,blueCottageOwner,Occupation::Resident,-1.57f);
        draw.push_back(part(0,dummy,{0,.69f,0},{.075f,.69f,.075f},Material::Wood,{.82f,.71f,.56f}));
        const auto tint=resetTicks?Vec3{.42f,.55f,.42f}:Vec3{1.17f,.64f,.32f};
        draw.push_back(part(0,dummy,{0,1.26f,0},{.32f,.29f,.15f},Material::Fabric,tint));
    }
    if(poiActive){
        resident(relayKeeperId,relayKeeper,Occupation::Keeper,1.57f);
        draw.push_back(part(0,relayCabinet,{0,1.00f,0},{.46f,1.00f,.60f},Material::Metal,{.47f,.53f,.59f}));
        draw.push_back(part(0,relayCabinet,{.45f,1.02f,0},{.05f,.30f,.26f},Material::Rubber,{.24f,.27f,.30f}));
        const Vec3 status=progress.facts.relayRepaired?Vec3{.26f,1.35f,1.02f}:Vec3{1.35f,.28f,.22f};
        draw.push_back(part(0,relayCabinet,{.48f,1.62f,0},{.04f,.09f,.38f},Material::Fabric,status));
        if(progress.facts.relayRepaired)
            draw.push_back(part(0,relayCabinet,{.49f,1.02f,0},{.15f,.18f,.15f},Material::Metal,{1.32f,.86f,.34f},Shape::Cylinder));
        draw.push_back(part(0,relayMastBeacon,{0,0,0},{.22f,.22f,.22f},Material::Fabric,status,Shape::Sphere));
    }
}
void Gameplay::step(){
    if(resetTicks>0&&--resetTicks==0)practiceHealth=3;
}
std::wstring Gameplay::useDelivery(bool sample){
    if(progress.quest==0){
        progress.quest=1;
        return L"Clerk: Bring me the box on the stand. It hasn't filed its paperwork.";
    }
    if(progress.quest==1){
        if(!sample)return L"Clerk: Hold the box from the stand and speak to me again.";
        progress.quest=2;
        progress.credits+=3;
        return L"Delivery complete. Earned 3 credits.";
    }
    return {};
}
std::wstring Gameplay::buyProvision(){
    if(progress.quest!=2)return {};
    if(progress.credits<2)return L"Insufficient credits for a provision.";
    progress.credits-=2;
    ++progress.provisions;
    return L"Bought a provision. Press I to check your inventory.";
}
std::wstring Gameplay::practice(Id target){
    if(target!=dummyId)return {};
    if(resetTicks>0)return L"Practice target resetting";
    ++progress.practiceHits;
    if(--practiceHealth==0){
        resetTicks=150;
        return L"Practice target cleared";
    }
    return L"Practice hit. "+std::to_wstring(practiceHealth)+L" remaining";
}
std::wstring Gameplay::useOrder(WorkOrder order,bool targetsAvailable,bool substitute){
    auto& p=progress;
    if(p.quest!=2 || p.orderCount>=maxOrders)return {};
    if(!p.orderStage){
        if(!targetsAvailable)return L"I'll post the order when the site is accessible.";
        if(order.action==OrderAction::RelayRepair){
            if(p.facts.relayRepaired && p.facts.coilOwner==ItemOwner::RelayStation){
                p.orderStage=3;
                return L"North Relay is already back online. File the completed work.";
            }
            if(!p.facts.keeperNeedsProvision && p.facts.coilOwner==ItemOwner::Player){
                p.orderStage=2;
                return L"Work order accepted. Seat the spare coil at the North Relay Post.";
            }
            p.orderStage=1;
            return L"Work order accepted. Follow the north road to the Relay Post.";
        }
        p.orderStage=1;
        return L"Work order accepted. Open the map to find the site.";
    }
    if(substitute && p.orderStage<3 && order.action==OrderAction::RangeCalibration && p.provisions){
        --p.provisions;
        ++p.orderCount;
        ++p.credits;
        p.orderStage=0;
        return L"I'll trade the provision to have the range checked. Earned 1 credit.";
    }
    if(p.orderStage!=3)return L"The order is still open.";
    if(order.action==OrderAction::RelayRepair){
        if(!p.facts.relayRepaired || p.facts.coilOwner!=ItemOwner::RelayStation)
            return L"The North Relay still needs the spare coil installed.";
        ++p.orderCount;
        p.credits+=3;
        p.orderStage=0;
        return L"Regional relay order filed. Earned 3 credits.";
    }
    ++p.orderCount;
    p.credits+=2;
    p.orderStage=0;
    return L"Work order filed. Earned 2 credits.";
}
std::wstring Gameplay::fulfillKeeperNeed(){
    auto& p=progress;
    if(!p.facts.keeperNeedsProvision)return L"The spare coil is already released to you.";
    if(p.facts.coilOwner!=ItemOwner::Keeper)return L"The spare coil is no longer in the keeper's custody.";
    if(p.provisions==0)return L"You need 1 provision from the clerk's shop first.";
    --p.provisions;
    p.facts.keeperNeedsProvision=false;
    p.facts.coilOwner=ItemOwner::Player;
    if(p.orderCount==2 && p.orderStage==1)p.orderStage=2;
    return L"Handed over 1 provision. Take the spare coil on the bench [E].";
}
std::wstring Gameplay::repairRelay(bool holdingCoil){
    auto& p=progress;
    if(p.facts.relayRepaired)return L"The North Relay is already online.";
    if(p.facts.coilOwner!=ItemOwner::Player)return L"Speak to the relay keeper [E] to obtain the spare coil first.";
    if(!holdingCoil)return L"Pick up the spare coil [E] and press E at the relay cabinet.";
    p.facts.relayRepaired=true;
    p.facts.coilOwner=ItemOwner::RelayStation;
    if(p.orderCount==2 && p.orderStage>0 && p.orderStage<3)p.orderStage=3;
    return L"Spare coil installed. North Relay online. Return to the clerk [J].";
}
}
