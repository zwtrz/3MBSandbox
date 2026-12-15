#include "session.hpp"
#include "world_network.hpp"
#include "building_grammar.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {
cg::Overlay overlay;
std::vector<cg::Entity> instances;
std::vector<cg::ViewModelPart> submittedViewmodel;
void check(bool condition,const char* message){
    if(!condition)throw std::runtime_error(message);
}
bool hasLine(const std::string& text){
    return std::ranges::any_of(overlay.lines,[&](const auto& line){return line.text==text;});
}
}

// Capture the real Session's draw submissions without creating a window or GPU device.
namespace cg {
struct Renderer::Impl {};
Renderer::Renderer(void*){}
Renderer::~Renderer()=default;
void Renderer::upload(const Chunk&){}
void Renderer::unload(ChunkKey){}
void Renderer::invalidate(Vec3,float){}
void Renderer::invalidateChunk(ChunkKey){}
void Renderer::updateLight(const Physics&,Vec3){}
void Renderer::draw(const Camera&,std::span<const Entity> draws,bool,bool,const Overlay& hud,
                    std::span<const ViewModelPart> viewmodel){
    overlay=hud;
    instances.assign(draws.begin(),draws.end());
    submittedViewmodel.assign(viewmodel.begin(),viewmodel.end());
}
}

int main(int argc,char** argv) try{
    using namespace cg;
    if(argc<2||argc>3){
        std::cerr<<"usage: network_map_test <disposable-save-path> [seed]\n";
        return 2;
    }
    const auto path=std::filesystem::absolute(argv[1]);
    const unsigned seed=argc==3?std::stoul(argv[2]):42u;
    check(!std::filesystem::exists(path),"save path already exists");
    Renderer renderer(nullptr);
    World world(seed,WorldGeneration::Network);
    Session game(seed,renderer,path,WorldGeneration::Network);
    game.setExtendedView(false);
    constexpr float dt=1.f/60.f;
    auto streamUntil=[&](auto ready){
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(15);
        while(!ready()&&std::chrono::steady_clock::now()<deadline){
            game.stream();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        check(ready(),"chunk streaming timed out");
    };
    auto draw=[&]{game.draw(1.f,false);};
    streamUntil([&]{return game.ready();});
    game.step(Input{.equip=true},dt);
    draw();
    check(game.progress().markerRounds==3&&game.progress().markerReserve==12,
          "initial marker ammunition changed before the optional starter quest");
    check(submittedViewmodel.size()==makeViewModel(seed,true,false,false).size()&&std::ranges::none_of(instances,[](const Entity& e){
        return e.material==Material::Rubber&&e.half.x==.046f&&e.half.z==.18f;
    }),
          "starter equipment did not use the camera-local submission");
    const auto verifyViewmodel=[&](bool marker,bool mallet){
        draw();
        const auto expected=makeViewModel(seed,marker,mallet,false);
        check(expected.size()>5&&submittedViewmodel.size()==expected.size(),"missing multipart item or hands");
        for(size_t j=0;j<expected.size();++j){
            const auto& part=submittedViewmodel[j];
            const auto& spec=expected[j];
            check(part.material==spec.material&&part.shape==spec.shape&&
                  length(part.tint-spec.tint)<.00001f&&length(part.offset-spec.offset)<.00001f&&
                  length(part.half-spec.half)<.00001f,"wrong recipe in local pass");
        }
        for(const unsigned hz:{60u,120u,165u,240u}){
            float accumulated=0.f;
            for(unsigned frame=0;frame<hz/3;++frame){
                accumulated+=1.f/float(hz);
                while(accumulated>=dt){
                    const auto phase=game.stats().ticks%13;
                    game.step({.forward=.16f,.jump=phase==5,.crouch=phase<4},dt);
                    accumulated-=dt;
                }
                game.look(13.f/float(hz),std::sin(float(frame)*.42f)*.31f);
                game.draw(std::clamp(accumulated/dt,0.f,1.f),false);
                check(submittedViewmodel.size()==expected.size(),"equipped item vanished while moving");
                for(size_t j=0;j<expected.size();++j)
                    check(length(submittedViewmodel[j].offset-expected[j].offset)<.00001f&&
                          length(submittedViewmodel[j].half-expected[j].half)<.00001f,
                          "viewmodel geometry changed with pitch, movement or sampling rate");
            }
        }
    };
    verifyViewmodel(true,false);
    game.look(0.f,3.f);
    game.step({.fire=true},dt);
    check(game.progress().quest==0&&game.progress().markerRounds==2,"marker could not fire before the delivery");
    game.step({.tool=true},dt);
    verifyViewmodel(false,true);
    game.step({.tool=true},dt);
    verifyViewmodel(false,false);
    game.step({.tool=true},dt);
    draw();
    check(submittedViewmodel.empty(),"G did not return to empty hands");
    game.debugSpawn(world.spawn().x,world.spawn().z);
    game.step(Input{.map=true},dt);
    draw();
    check(game.mapOpen()&&hasLine("Starter Yard")&&hasLine("Meet the clerk"),"starter map labels");
    constexpr float x=.58f,y=.64f;
    const auto anchor=game.mapPointAt(x,y);
    game.step(Input{.mapWheel=1.f,.mapPointerX=x,.mapPointerY=y},dt);
    check(length(game.mapPointAt(x,y)-anchor)<.001f,"cursor-anchored zoom");
    const auto beforeDrag=game.mapPointAt(x,y);
    game.step(Input{.mapDragX=.025f,.mapDragY=.035f},dt);
    const auto afterDrag=game.mapPointAt(x,y);
    check(afterDrag.x<beforeDrag.x&&afterDrag.z>beforeDrag.z,"mouse drag");
    game.step(Input{.mapPanX=40},dt);
    draw();
    check(!hasLine("Starter Yard")&&hasLine("Meet the clerk"),"fog and objective labels after panning");
    check(std::ranges::any_of(overlay.rectangles,[](const auto& rect){
        return rect.color.x==1.f&&rect.color.y==.72f&&rect.x<mapX+.02f;
    }),"offscreen objective edge pin");
    game.step(Input{.click=true,.pointerX=.20f,.pointerY=.24f},dt);
    const auto focused=game.mapPointAt(mapX+mapW*.5f,mapY+mapH*.5f);
    check(std::hypot(focused.x-9.10f,focused.z-3.75f)<.001f,"objective focus");

    std::optional<NetworkPoiInfo> shop;
    for(float z:{16.f,528.f,-496.f})for(float regionX:{16.f,528.f,-496.f}){
        if(shop)break;
        for(const auto& poi:world.networkPois({regionX,0,z}))
            if(poi.kind==NetworkPoiInfo::Kind::Shopkeeper){shop=poi;break;}
    }
    check(shop.has_value(),"seed has no generated shop");
    const auto p=shop->npcPos;
    NetworkMapSurvey survey;
    auto hasShopMarker=[]{
        return std::ranges::any_of(overlay.rectangles,[](const auto& r){return r.color.x==.47f&&r.color.z==1.f;});
    };
    overlay={};
    survey.append(overlay,world,{},p,120.f);
    check(!hasShopMarker(),"unexplored POI leaked through fog");
    const std::set<ChunkKey> visited{chunkAt(p)};
    survey.append(overlay,world,visited,p,500.f);
    check(hasShopMarker()&&!hasLine(shop->label),"wide zoom POI marker");
    overlay={};
    survey.append(overlay,world,visited,p,120.f);
    check(hasShopMarker()&&hasLine(shop->label),"close zoom POI label");

    SaveState start{};
    start.generation=WorldGeneration::Network;
    start.feet={p.x,world.height(p.x,p.z),p.z-2.f};
    start.progress.quest=2;
    start.progress.credits=3;
    check(writeSave(path,seed,start)&&game.load(),"load completed starter delivery fixture");
    auto waitForShop=[&]{
        streamUntil([&]{return game.ready()&&game.chunkResident(shop->homeChunk)&&game.chunkResident(chunkAt(p));});
    };
    auto aimAtShop=[&](Vec3 from){
        game.debugSpawn(from.x,from.z);
        waitForShop();
        const auto target=Vec3{p.x,world.height(p.x,p.z)+1.15f,p.z}-game.camera(1.f).eye;
        game.look(std::atan2(target.x,target.z),std::atan2(target.y,std::hypot(target.x,target.z)));
        draw();
    };
    aimAtShop(p-Vec3{0,0,4.f});
    game.step(Input{.use=true},dt);
    check(!game.panelOpen(),"shop opened outside interaction range");
    std::optional<Vec3> approach;
    for(const auto offset:{Vec3{0,0,-2.f},Vec3{2.f,0,0},Vec3{0,0,2.f},Vec3{-2.f,0,0}}){
        aimAtShop(p+offset);
        if(game.hit().id==shop->npcId){approach=p+offset;break;}
    }
    check(approach.has_value(),"no visible ray to generated shopkeeper");
    check(std::ranges::any_of(instances,[&](const auto& e){
        return e.id==shop->npcId&&e.role==Role::Decor&&e.material==Material::Fabric&&
               std::hypot(e.pose.p.x-p.x,e.pose.p.z-p.z)<.18f;
    }),"visible shopkeeper instance missing");
    game.step(Input{.use=true},dt);
    draw();
    check(game.panelOpen()&&hasLine(shop->label),"generated shop did not open");
    game.step(Input{.confirm=true},dt);
    check(game.progress().credits==1&&game.progress().provisions==1,"provision transaction");
    game.step(Input{.click=true,.pointerX=.18f,.pointerY=.85f},dt);
    draw();
    check(game.progress().credits==1&&game.progress().provisions==1&&hasLine("Insufficient credits for a provision."),
          "insufficient credit feedback");
    game.step(Input{.back=true},dt);
    game.step(Input{.save=true},dt);
    SaveState purchased;
    check(readSave(path,seed,purchased)&&purchased.progress==game.progress()&&
          !purchased.bodies.contains(shop->npcId),"saved purchase and transient NPC");
    game.debugSpawn(p.x+320.f,p.z+320.f);
    streamUntil([&]{return game.ready()&&!game.chunkResident(shop->homeChunk);});
    draw();
    check(std::ranges::none_of(instances,[&](const auto& e){
        return e.id==shop->npcId;
    }),"shopkeeper rendered after home eviction");
    check(game.load()&&game.progress()==purchased.progress,"reload purchase");
    aimAtShop(*approach);
    check(game.hit().id==shop->npcId,"shopkeeper did not return after streaming");
    game.step(Input{.use=true},dt);
    draw();
    check(!hasLine("Discuss missing property [E]"),"pristine shop offered a recovery claim");
    game.step(Input{.back=true},dt);

    Chunk home{};
    home.key=shop->homeChunk;
    net::generateChunkDetails(seed,home,nullptr,false);
    const auto property=std::find_if(home.entities.begin(),home.entities.end(),[&](const Entity& entity){
        const auto slot=entity.id&4095;
        return entity.role==Role::Prop&&entity.mass<=30.f&&slot>=shop->buildingSlotBegin&&slot<shop->buildingSlotEnd;
    });
    check(property!=home.entities.end(),"generated shop has no recoverable property");
    const auto [regionX,regionZ]=net::regionOfChunk(shop->homeChunk);
    const auto region=net::getRegion(seed,regionX,regionZ);
    const auto lot=std::find_if(region->lots.begin(),region->lots.end(),[&](const net::NetworkLot& candidate){
        return candidate.ownerChunk==shop->homeChunk&&512u*(candidate.localSlotIdx+1)==shop->buildingSlotBegin;
    });
    check(lot!=region->lots.end(),"shop lot was not found for recovery route");
    const auto aim=[&](Vec3 point){
        const auto camera=game.camera(1.f);
        const auto forward=camera.forward;
        const auto delta=unit(point-camera.eye);
        game.look(std::remainder(std::atan2(delta.x,delta.z)-std::atan2(forward.x,forward.z),6.2831853f),
                  std::asin(delta.y)-std::asin(forward.y));
    };
    const auto walk=[&](Vec3 point){
        for(int i=0;i<240;++i){
            auto delta=point-game.position();delta.y=0.f;
            if(length(delta)<.15f)return true;
            const auto view=game.camera(1.f).forward;
            const auto forward=unit(Vec3{view.x,0,view.z});
            const auto direction=unit(delta);
            game.step({.forward=dot(direction,forward)*.65f,.side=dot(direction,{forward.z,0,-forward.x})*.65f},dt);
        }
        return false;
    };
    const auto away=rotate(yawRotation(lot->yaw),{0,0,-1});
    const Vec3 claimApproach=p+away*1.6f;
    const auto door=std::find_if(home.entities.begin(),home.entities.end(),[&](const Entity& entity){
        return entity.role==Role::Door&&(entity.id&4095)==shop->buildingSlotBegin;
    });
    check(door!=home.entities.end(),"shop entrance was not generated");
    const auto outside=door->pose.p+away*2.1f;
    const auto inside=door->pose.p-away*1.5f;
    game.debugSpawn(outside.x,outside.z);
    waitForShop();
    for(int i=0;i<24;++i)game.step({},dt);
    aim(door->pose.p);
    game.step({.use=true},dt);
    for(int i=0;i<150;++i)game.step({},dt);
    check(std::abs(game.inspectDoor(door->id).angle)>1.1f&&walk(inside),"could not enter the furnished shop");
    const auto right=rotate(yawRotation(lot->yaw),{1,0,0});
    check(walk(lot->center+right*.10f),"shop aisle was blocked");
    Id handled{};
    for(const auto& entity:home.entities){
        const auto slot=entity.id&4095;
        if(entity.role!=Role::Prop||entity.mass>30.f||slot<shop->buildingSlotBegin||slot>=shop->buildingSlotEnd)continue;
        aim(game.inspect(entity.id).pose.p);
        draw();
        if(game.hit().id!=entity.id)continue;
        game.step({.use=true},dt);
        if(game.held()==entity.id){handled=entity.id;break;}
    }
    check(handled!=0,"no generated prop could be picked up from the shop aisle");
    const auto faceTravel=[&](Vec3 point){point.y=game.camera(1.f).eye.y;aim(point);};
    faceTravel(inside);
    check(walk(inside)&&game.held()==handled,"could not carry generated property to the door");
    faceTravel(outside);
    check(walk(outside)&&game.held()==handled,"could not carry generated property through the door");
    faceTravel(claimApproach);
    check(walk(claimApproach)&&game.held()==handled,"could not reach the shopkeeper while carrying generated property");
    aim({p.x,world.height(p.x,p.z)+1.15f,p.z});
    game.step({.use=true},dt);
    check(game.panelOpen(),"shopkeeper did not engage with generated property in hand");
    game.step({.use=true},dt);
    check(!game.held()&&game.progress().propertyClaims.at(shop->npcId)==PropertyClaim{handled,ClaimState::Returned},
          "carrying original furniture did not skip acquisition and close the claim");
    game.step({.back=true},dt);

    auto displaced=purchased;
    auto spot=claimApproach+away*1.25f;
    spot.y=world.height(spot.x,spot.z)+property->half.y+.12f;
    displaced.bodies[property->id]={*property,shop->homeChunk,Motion{{spot,property->pose.q}}};
    check(writeSave(path,seed,displaced)&&game.load(),"load displaced property fixture");
    aimAtShop(claimApproach);
    game.step(Input{.use=true},dt);
    game.step(Input{.use=true},dt);
    const auto requested=game.progress();
    check(requested.propertyClaims.contains(shop->npcId)&&
          requested.propertyClaims.at(shop->npcId)==PropertyClaim{property->id,ClaimState::Requested},"missing property did not generate a claim");
    check(requested.credits==purchased.progress.credits,"claim offer awarded a credit");
    game.step(Input{.back=true},dt);
    check(game.save(),"save open property claim");
    game.debugSpawn(p.x+320.f,p.z+320.f);
    streamUntil([&]{return game.ready()&&!game.chunkResident(shop->homeChunk);});
    check(game.load(),"load open property claim after eviction");
    SaveState requestedSave;
    check(readSave(path,seed,requestedSave)&&requestedSave.progress==requested,"save version 9 retained open claim");
    aimAtShop(claimApproach);
    aim(game.inspect(property->id).pose.p);
    draw();
    check(game.hit().id==property->id,"displaced property was occluded on the recovery route");
    game.step(Input{.use=true},dt);
    check(game.held()==property->id,"displaced property could not be picked up with E");
    aim({p.x,world.height(p.x,p.z)+1.15f,p.z});
    game.step(Input{.use=true},dt);
    check(game.panelOpen(),"owner conversation did not open while carrying property");
    game.step(Input{.use=true},dt);
    const auto returned=game.progress();
    check(!game.held()&&returned.credits==requested.credits+1&&
          returned.propertyClaims.at(shop->npcId).state==ClaimState::Returned,"handover did not restore parcel and pay once");
    check(length(game.inspect(property->id).pose.p-property->pose.p)<.2f,"property did not return to its generated position");
    game.step(Input{.back=true},dt);
    check(game.save()&&game.load(),"returned property save/load");
    aimAtShop(claimApproach);
    game.step(Input{.use=true},dt);
    game.step(Input{.use=true},dt);
    check(game.progress()==returned,"reloaded claim awarded another reward");

    check(writeSave(path,seed,requestedSave)&&game.load(),"restore open claim for alternate settlement");
    aimAtShop(claimApproach);
    game.step(Input{.use=true},dt);
    game.step(Input{.click=true,.pointerX=.46f,.pointerY=.81f},dt);
    const auto settled=game.progress();
    check(settled.credits==requested.credits&&settled.provisions+1==requested.provisions&&
          settled.propertyClaims.at(shop->npcId).state==ClaimState::Settled,"provision settlement did not close the claim");
    game.step(Input{.click=true,.pointerX=.46f,.pointerY=.81f},dt);
    check(game.progress()==settled,"settled claim consumed more provisions");
    check(writeSave(path,seed,requestedSave)&&game.load(),"restore open claim for refusal");
    aimAtShop(claimApproach);
    game.step(Input{.use=true},dt);
    game.step(Input{.click=true,.pointerX=.56f,.pointerY=.81f},dt);
    const auto declined=game.progress();
    check(declined.credits==requested.credits&&declined.provisions==requested.provisions&&
          declined.propertyClaims.at(shop->npcId).state==ClaimState::Declined,"refusal changed payment or left a claim open");
    SaveState storedCabinet=start;
    Id cabinetId{};
    for(const auto& candidate:region->lots){
        if(candidate.archetype!=net::BuildingArchetype::ShopCafe)continue;
        Chunk recipe;
        recipe.key=candidate.ownerChunk;
        net::emitBuilding(recipe,candidate,false);
        const auto cabinet=std::find_if(recipe.entities.begin(),recipe.entities.end(),[](const Entity& entity){
            return entity.role==Role::CabinetDoor;
        });
        if(cabinet==recipe.entities.end())continue;
        cabinetId=cabinet->id;
        storedCabinet.bodies.emplace(cabinetId,SavedBody{*cabinet,recipe.key,Motion{cabinet->pose}});
        break;
    }
    check(cabinetId!=0,"region did not generate a cabinet for the save fixture");
    SaveState decodedCabinet;
    check(writeSave(path,seed,storedCabinet)&&readSave(path,seed,decodedCabinet)&&
          decodedCabinet.bodies.at(cabinetId).entity.role==Role::CabinetDoor&&
          decodedCabinet.progress.propertyClaims.empty(),"cabinet motion alone must round-trip in save version 9");

    // Verify WorldFactGraph systemic claims, substitute solution, failure fallback, and CGWORLD 11 round-trip.
    {
        WorldFactGraph wf;
        const Id itemA=0x1000000000000201ull, itemSub=0x1000000000000202ull;
        const Id ownerNpc=shop->npcId, altBuyer=Gameplay::clerkId;
        wf.recordTakenPossession(seed,itemA,ownerNpc,1u,GoodCategory::Metal);
        check(wf.hasOpenClaim(itemA)&&wf.activeClaimant(itemA,altBuyer)==ownerNpc&&wf.quests.size()==1,
              "taken possession did not compose open claim and dispute quest");

        SystemicActionContext offerCtx{};
        offerCtx.counterpartyId=altBuyer;offerCtx.entityId=itemA;offerCtx.entityCategory=GoodCategory::Metal;
        offerCtx.playerHolding=true;offerCtx.nearCounterparty=true;offerCtx.saleCreditValue=2;
        const auto refused=wf.evaluateAction(SystemicActionKind::Sell,offerCtx);
        check(!refused.allowed&&refused.refusedByClaim&&refused.blockingClaimant==ownerNpc,
              "WorldFactGraph did not refuse sale under open claim");

        // Substitute owned item satisfies business need without mandatory re-acquisition.
        wf.seedBusinessNeed(altBuyer,GoodCategory::Metal,2u,1u,true,itemA);
        wf.composeQuestForNeed(seed,altBuyer,GoodCategory::Metal,itemA,true,2u,0u);
        wf.registerOwnership(itemSub,playerActorId,playerActorId,0,AcquireMethod::Purchased);
        SystemicActionContext subCtx{};
        subCtx.entityCategory=GoodCategory::Metal;subCtx.counterpartyId=altBuyer;subCtx.ownedSubstituteId=itemSub;subCtx.nearCounterparty=true;
        const auto subRes=wf.executeAction(SystemicActionKind::SubstituteOwned,subCtx,seed);
        check(subRes.allowed&&wf.needs.at(altBuyer).fulfilled&&wf.needs.at(altBuyer).fulfilledByEntity==itemSub,
              "owned substitute did not satisfy business need");

        check(!wf.executeAction(SystemicActionKind::SubstituteOwned,subCtx,seed).allowed,
              "substitute paid twice");

        // Failure/impossible-target fallback when target item is destroyed/unavailable.
        wf.refreshQuests({itemA});
        const bool hasFallback=std::ranges::any_of(wf.quests,[&](const auto& entry){
            return entry.second.targetEntityId==itemA&&entry.second.targetUnavailableFallback;
        });
        check(hasFallback,"unavailable target did not activate quest fallback");

        // Settle claim -> resale allowed.
        SystemicActionContext settleCtx{};
        settleCtx.counterpartyId=ownerNpc;settleCtx.entityId=itemA;settleCtx.playerProvisions=1;
        const auto settledOut=wf.executeAction(SystemicActionKind::SettleClaim,settleCtx,seed);
        check(settledOut.allowed&&settledOut.provisionsDelta==-1&&!wf.hasOpenClaim(itemA),
              "claim settlement failed in WorldFactGraph");
        const auto sellAfter=wf.executeAction(SystemicActionKind::Sell,offerCtx,seed);
        check(sellAfter.allowed&&wf.findOwnership(itemA)->currentOwner==altBuyer,
              "sale after claim settlement failed in WorldFactGraph");

        // CGWORLD 11 persistence round-trip.
        SaveState fresh{},resumed{};
        fresh.generation=WorldGeneration::Living;
        check(writeSave(path,seed,fresh)&&readSaveSlot(path,seed,fresh.generation,resumed)&&
              resumed.generation==fresh.generation&&resumed.runningTaps.empty(),"fresh Living slot rejected");
        fresh.runningTaps.insert(42);
        check(!writeSave(path,seed,fresh),"invalid running tap slot written");
        SaveState v11=start;
        v11.progress.worldFacts=wf;
        SaveState v11Read;
        check(writeSave(path,seed,v11)&&readSave(path,seed,v11Read)&&v11Read.progress.worldFacts==wf,
              "CGWORLD 11 WorldFactGraph save/load round-trip failed");
        for(auto version:{WorldGeneration::Network,WorldGeneration::Neighborhood,WorldGeneration::Living}){
            v11.generation=version;
            const auto copy=path.parent_path()/("slot-test-"+std::to_string(unsigned(version))+".sav");
            check(writeSave(copy,seed,v11)&&readSaveSlot(copy,seed,version,v11Read)&&
                  v11Read.generation==version&&v11Read.progress==v11.progress&&v11Read.explored==v11.explored,
                  "versioned world failed a save slot round trip");
            check(!readSaveSlot(copy,seed,version==WorldGeneration::Living?WorldGeneration::Neighborhood:
                                WorldGeneration::Living,v11Read),"wrong generator accepted a save");
            std::filesystem::remove(copy);
        }
    }

    std::filesystem::remove(path);
    std::cout<<"Network map and shop passed for seed "<<seed<<'\n';
    return 0;
}catch(const std::exception& e){
    std::cerr<<e.what()<<'\n';
    return 1;
}
