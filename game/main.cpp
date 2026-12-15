#include "platform.hpp"
#include "route_replay.hpp"
#include "menu.hpp"
#include "music.hpp"
#include "world_network.hpp"
#include <shellapi.h>
#include <psapi.h>
#include <chrono>
#include <fstream>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <thread>

namespace cg {
int networkProof(Renderer&,unsigned,const std::filesystem::path&,bool);
int tradeProof(Renderer&,unsigned,const std::filesystem::path&);
int sandboxProof(Renderer&,unsigned,const std::filesystem::path&,WorldGeneration);
int queueProof(Renderer&,unsigned,const std::filesystem::path&);
int trafficProof(Renderer&,unsigned,const std::filesystem::path&);
int wheelProof(Renderer&,unsigned,const std::filesystem::path&);
int circulationProof(Renderer&,unsigned,const std::filesystem::path&,WorldGeneration,bool);
int cabinetProof(Renderer&,unsigned,const std::filesystem::path&,WorldGeneration);
int viewmodelProof(Renderer&,unsigned,const std::filesystem::path&);
}

namespace {
using namespace cg;
using Clock=std::chrono::steady_clock;
constexpr float dt=1.f/60.f;
bool verifyLook(Session& game,std::ostream& log,const char* mode){
    bool passed=true;
    for(int rate:{60,120,165,240}){
        const auto initial=game.camera(1).forward;
        auto last=initial;
        int changed=0;
        float worst=0;
        for(int frame=0;frame<rate;++frame){
            game.look(.6f/float(rate),0);
            auto camera=game.camera(1);
            const float yaw=std::atan2(camera.forward.x,camera.forward.z);
            const float previous=std::atan2(last.x,last.z);
            const float movement=std::remainder(yaw-previous,6.2831853f);
            if(movement>.0001f)++changed;
            worst=std::max(worst,std::abs(movement-.6f/float(rate)));
            last=camera.forward;
        }
        game.look(-.6f,0);
        const float restore=length(game.camera(1).forward-initial);
        passed&=changed==rate&&worst<.00001f&&restore<.00001f;
        log<<mode<<','<<rate<<','<<changed<<','<<worst<<','<<restore<<'\n';
    }
    return passed;
}
Vec3 ridgeSpawnPoint(unsigned seed){
    const auto house=ridgeLot(seed,false);
    return {house.center.x,house.center.y,house.center.z-7.0f};
}
int ridgeProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    std::ofstream log(folder/L"ridge.txt"),trace(folder/L"drive.csv");
    trace<<"tick,waypoint,x,y,z,speed,wheels\n";
    World ridge(seed,WorldGeneration::Ridge);
    std::map<ChunkKey,Chunk> region;
    for(int i=0;i<450&&region.size()<25;++i){
        for(auto& chunk:ridge.update({144,0,80}).added)region.emplace(chunk.key,std::move(chunk));
        if(region.size()<25)Sleep(1);
    }
    std::set<Id> ids;
    unsigned segments=0,seams=0,duplicates=0,paved=0;
    bool south=false,north=false;
    for(const auto& [key,ch]:region){
        for(const auto& e:ch.entities)duplicates+=!ids.insert(e.id).second;
        paved+=!ch.pavement.indices.empty();
        for(const auto& r:ch.roads){
            segments+=r.halfWidth==3.25f;
            south|=r.halfWidth!=3.25f&&length(r.b-ridgeSouthJunction)<.01f;
            north|=r.halfWidth!=3.25f&&length(r.a-ridgeNorthJunction)<.01f;
        }
        if(auto n=region.find({key.x+1,key.z});n!=region.end())for(int i=0;i<17;++i)
            seams+=length(ch.ground.vertices[i*17+16]-n->second.ground.vertices[i*17])>.0001f;
        if(auto n=region.find({key.x,key.z+1});n!=region.end())for(int i=0;i<17;++i)
            seams+=length(ch.ground.vertices[272+i]-n->second.ground.vertices[i])>.0001f;
    }
    float grade=0,climb=0,arc=0;
    std::vector<Vec3> route;
    for(unsigned i=0;i<=ridgeRoadSteps;++i){
        auto p=ridgeRoadPoint(seed,i);p.y=ridge.height(p.x,p.z);
        if(i){const auto d=p-route.back();grade=std::max(grade,std::abs(d.y)/std::hypot(d.x,d.z));arc+=length(d);}
        climb=std::max(climb,p.y);route.push_back(p);
    }
    route.back()={125.8f,0,108.45f}; // The drivable inside line through the junction.
    route.push_back({123.25f,0,107.3f});
    route.push_back({121.8f,0,104.f});
    for(float z=100.f;z>=55.f;z-=5.f)route.push_back({121.5f,0,z});
    log<<"chunks="<<region.size()<<" segments="<<segments<<" paved_chunks="<<paved<<" seams="<<seams
       <<" duplicate_ids="<<duplicates<<" joins="<<(south&&north)<<" branch_m="<<arc<<" climb_m="<<climb<<" grade="<<grade<<'\n';
    const auto path=folder/L"ridge.sav";
    SaveState state;
    state.generation=WorldGeneration::Ridge;
    state.feet={121.45f,.03f,51.5f};state.yaw=1.57f;
    Entity car{carId,Role::Vehicle,Shape::Box,Material::Metal,
        {{123.35f,.85f,53.f},yawRotation(1.57f)},{.88f,.235f,1.57f},{1,1,1},880.f};
    state.bodies.emplace(carId,SavedBody{car,{},Motion{car.pose}});
    if(!writeSave(path,seed,state))return 1;
    Session game(seed,renderer,path);
    const bool loaded=game.load()&&game.generation()==WorldGeneration::Ridge;
    const auto step=[&](Input in={}){game.step(in,dt);};
    const auto settle=[&]{
        for(int i=0;i<450&&!game.ready();++i){step();Sleep(1);}
        for(int i=0;i<36;++i){step();if(i%8==0)Sleep(1);}
    };
    settle();step({.use=true});
    const bool entered=game.inCar();
    unsigned target=1,wheels=0;
    bool savedMoving=false;
    float maxError=0;
    for(int i=0;i<6300&&game.inCar()&&target<route.size();++i){
        const auto pose=game.inspect(carId).pose;
        auto nearTarget=route[target]-pose.p;nearTarget.y=0;
        const bool junction=target>=ridgeRoadSteps-1&&target<ridgeRoadSteps+4;
        if(length(nearTarget)<(junction?1.75f:2.6f)&&++target==route.size())break;
        const auto delta=route[std::min(target+(junction?0u:1u),unsigned(route.size()-1))]-pose.p;
        const auto f=rotate(pose.q,{0,0,1});
        const auto stats=game.traffic();
        const float turn=std::remainder(std::atan2(delta.x,delta.z)-std::atan2(f.x,f.z),6.2831853f);
        const float speed=(target>=ridgeRoadSteps-2&&target<ridgeRoadSteps+3)?3.4f:6.2f;
        step({.forward=std::clamp((speed-stats.speed)*.37f,-.50f,.82f),.side=std::clamp(turn*2.8f,-1.f,1.f)});
        wheels+=stats.wheelContacts>=3;
        float error=1.e9f;
        for(unsigned n=1;n<route.size();++n){
            auto d=route[n]-route[n-1],offset=pose.p-route[n-1];d.y=offset.y=0;
            error=std::min(error,length(offset-d*std::clamp(dot(offset,d)/dot(d,d),0.f,1.f)));
        }
        maxError=std::max(error,maxError);
        if(i%15==0)trace<<i<<','<<target<<','<<pose.p.x<<','<<pose.p.y<<','<<pose.p.z<<','<<stats.speed<<','<<stats.wheelContacts<<'\n';
        if(i%12==0)Sleep(1);
        if(i%96==0)game.draw(1,false);
        if(target==ridgeRoadSteps/2&&!savedMoving){
            game.draw(1,false);renderer.capture(folder/L"ridge-drive.bmp");
            const auto point=game.inspect(carId).pose.p;
            savedMoving=game.save()&&game.load()&&game.inCar()&&length(game.inspect(carId).pose.p-point)<.02f;
        }
    }
    const auto house=ridgeLot(seed,false),shop=ridgeLot(seed,true);
    game.draw(1,false);renderer.capture(folder/L"junction.bmp");
    game.debugSpawn(house.center.x,house.center.z-5.65f);
    settle();
    const Id door=game.focusedDoor();
    step({.use=true});for(int i=0;i<100;++i)step();
    log<<"hillside_door_id="<<door<<" angle="<<game.inspectDoor(door).angle<<'\n';
    for(int i=0;i<112;++i)step({.forward=1});
    const bool houseAccess=game.position().z>house.center.z-1.3f;
    log<<"cottage_z="<<game.position().z<<" cottage_center_z="<<house.center.z<<'\n';
    game.draw(1,false);renderer.capture(folder/L"ridge-cottage.bmp");
    game.debugSpawn(shop.center.x,shop.center.z+7.f);
    settle();step({.lookX=3.14159265f});
    for(int i=0;i<112;++i)step({.forward=1});
    const bool shopAccess=game.position().z<shop.center.z+2.4f;
    log<<"workshop_z="<<game.position().z<<" workshop_center_z="<<shop.center.z<<'\n';
    game.draw(1,false);renderer.capture(folder/L"ridge-workshop.bmp");
    step({.map=true});game.draw(1,false);renderer.capture(folder/L"ridge-map.bmp");step({.back=true});
    SaveState record;
    const bool persisted=game.save()&&readSave(path,seed,record)&&record.generation==WorldGeneration::Ridge;
    state=SaveState{};state.feet={11.f,0,3.5f};
    const auto legacyPath=folder/L"legacy-copy.sav";
    const bool legacy=writeSave(legacyPath,seed,state)&&readSave(legacyPath,seed,record)&&record.generation==WorldGeneration::Legacy;
    const auto aim=[&](Vec3 point,Input in={}){
        const auto cam=game.camera(1);
        const Vec3 dir=unit(point-cam.eye);
        in.lookX=std::remainder(std::atan2(dir.x,dir.z)-std::atan2(cam.forward.x,cam.forward.z),6.2831853f);
        in.lookY=std::asin(dir.y)-std::asin(cam.forward.y);
        step(in);
    };
    state=SaveState{};
    state.generation=WorldGeneration::Ridge;
    state.feet=shop.center+Vec3{1.1f,.05f,.28f};
    const float apronZ=shop.center.z+7.65f;
    car.pose={{shop.center.x+.65f,ridge.height(shop.center.x+.65f,apronZ)+.83f,apronZ},{}};
    state.bodies.emplace(carId,SavedBody{car,{},Motion{car.pose}});
    const bool cargoFixture=writeSave(path,seed,state)&&game.load();
    settle();
    aim(shop.center+Vec3{2.33f,.48f,-1.72f},{.grab=true});
    const Id bundle=game.held();
    const auto cam=game.camera(1);
    step({.lookX=-std::atan2(cam.forward.x,cam.forward.z),.lookY=-std::asin(cam.forward.y)});
    for(int i=0;i<112&&game.position().z<shop.center.z+5.65f;++i)step({.forward=1});
    log<<"cargo_before_stow_held="<<game.held()<<" car_distance="<<length(game.position()-game.carPoint())
       <<" parked_speed="<<length(game.inspect(carId).linear)<<'\n';
    aim(game.carPoint(),{.use=true});
    const bool secured=bundle&&game.storedCargo()==bundle&&!game.held()&&length(game.inspect(bundle).pose.p)<.01f;
    const bool cargoSaved=game.save()&&readSave(path,seed,record)&&record.cargo==bundle&&record.bodies.contains(bundle)&&
        game.load()&&game.storedCargo()==bundle&&length(game.inspect(bundle).pose.p)<.01f;
    const auto parked=game.carPoint();
    step({.use=true});
    for(int i=0;i<76;++i)step({.forward=.60f});
    for(int i=0;i<45;++i)step({.jump=true});
    const bool transported=game.inCar()&&game.storedCargo()==bundle&&length(game.carPoint()-parked)>3.f;
    step({.use=true});
    for(int i=0;i<12;++i)step();
    aim(game.carPoint(),{.run=true,.use=true});
    log<<"cargo_after_unload_distance="<<length(game.inspect(bundle).pose.p-game.carPoint())
       <<" in_car="<<game.inCar()<<" cargo="<<game.storedCargo()<<" on_foot_distance="<<length(game.position()-game.carPoint())<<'\n';
    const bool unloaded=!game.inCar()&&!game.storedCargo()&&length(game.inspect(bundle).pose.p-game.carPoint())<3.3f;
    game.draw(1,false);renderer.capture(folder/L"workshop-cargo.bmp");
    const bool cargoPassed=cargoFixture&&secured&&cargoSaved&&transported&&unloaded;
    bool spawnPassed=false;
    Vec3 landedSpawn{};
    {
        Session spawnGame(seed,renderer,folder/L"ridge-spawn.sav",WorldGeneration::Ridge);
        const auto sp=ridgeSpawnPoint(seed);
        spawnGame.debugSpawn(sp.x,sp.z);
        for(int i=0;i<450&&!spawnGame.ready();++i){spawnGame.step({},dt);Sleep(1);}
        for(int i=0;i<36;++i){spawnGame.step({},dt);if(i%8==0)Sleep(1);}
        spawnGame.draw(1,false);renderer.capture(folder/L"ridge-spawn.bmp");
        landedSpawn=spawnGame.position();
        const float horizDrift=std::hypot(landedSpawn.x-sp.x,landedSpawn.z-sp.z);
        const float heightError=std::abs(landedSpawn.y-ridge.height(sp.x,sp.z));
        for(int i=0;i<120&&!spawnGame.focusedDoor();++i)spawnGame.step({.forward=1},dt);
        spawnPassed=spawnGame.ready()&&spawnGame.generation()==WorldGeneration::Ridge&&
            horizDrift<.15f&&heightError<.15f&&spawnGame.focusedDoor()!=0;
    }
    const bool ok=region.size()==25&&segments==ridgeRoadSteps&&paved>=5&&!duplicates&&!seams&&south&&north&&
        grade<.19f&&climb>4.f&&loaded&&entered&&target==route.size()&&maxError<3.6f&&wheels>500&&savedMoving&&
        houseAccess&&shopAccess&&persisted&&legacy&&cargoPassed&&spawnPassed;
    log<<"entered_car="<<entered<<" route_nodes="<<target<<'/'<<route.size()<<" max_road_error="<<maxError
       <<" grounded_wheel_frames="<<wheels<<" save_on_curve="<<savedMoving<<" hillside_door="<<houseAccess
       <<" workshop_access="<<shopAccess<<" generation_persisted="<<persisted<<" legacy="<<legacy
       <<" ridge_spawn_passed="<<spawnPassed<<" ridge_spawn_xyz="<<landedSpawn.x<<','<<landedSpawn.y<<','<<landedSpawn.z
       <<" passed="<<ok<<'\n';
    log<<"workshop_bundle="<<bundle<<" cargo_secured="<<secured<<" cargo_saved="<<cargoSaved
       <<" transported="<<transported<<" unloaded="<<unloaded<<" cargo_passed="<<cargoPassed<<'\n';
    return ok?0:1;
}
int regionalProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder,WorldGeneration version){
    std::filesystem::create_directories(folder);
    std::ofstream log(folder/L"regional.txt"),trace(folder/L"route.csv");
    trace<<"tick,section,x,y,z,waypoint,speed,wheel_contacts\n";
    Session game(seed,renderer,folder/L"regional.sav",version);
    const auto step=[&](Input input={}){
        game.step(input,dt);
        if(game.stats().ticks%12==0)Sleep(1);
    };
    for(int i=0;i<450&&!game.ready();++i){step();Sleep(1);}
    for(int i=0;i<75;++i)step();
    const auto walk=[&](Vec3 point){
        for(int i=0;i<650;++i){
            const auto delta=point-game.position();
            if(std::hypot(delta.x,delta.z)<.22f)return true;
            const auto camera=game.camera(1);
            const auto forward=unit(Vec3{camera.forward.x,0,camera.forward.z});
            const auto desired=unit(Vec3{delta.x,0,delta.z});
            step({.forward=dot(desired,forward),.side=dot(desired,{forward.z,0,-forward.x})});
        }
        const auto stopped=game.position();
        log<<"walk_blocked "<<stopped.x<<','<<stopped.z<<" -> "<<point.x<<','<<point.z<<'\n';
        return false;
    };
    const auto aim=[&](Vec3 point,Input input={}){
        const auto camera=game.camera(1);
        const auto dir=unit(point-camera.eye);
        input.lookX=std::remainder(std::atan2(dir.x,dir.z)-std::atan2(camera.forward.x,camera.forward.z),6.2831853f);
        input.lookY=std::asin(dir.y)-std::asin(camera.forward.y);
        step(input);
    };
    const auto capture=[&](const wchar_t* name){game.draw(1,false);renderer.capture(folder/name);};
    capture(L"fresh-yard.bmp");
    const bool started=length(game.position()-Vec3{11.f,0,3.5f})<.15f&&game.generation()==version;
    const auto beforeMap=game.position();
    step({.map=true});
    capture(L"map-near.bmp");
    const auto anchor=game.mapPointAt(.59f,.28f);
    step({.forward=1,.lookX=1,.use=true,.fire=true,.mapWheel=2,.mapPointerX=.59f,.mapPointerY=.28f});
    const float anchorError=length(game.mapPointAt(.59f,.28f)-anchor);
    const auto center=game.mapPointAt(.5f,.465f);
    step({.mapDragX=.08f,.mapDragY=.09f});
    const auto moved=game.mapPointAt(.5f,.465f);
    step({.mapDragX=-.08f,.mapDragY=-.09f});
    const float dragReturn=length(game.mapPointAt(.5f,.465f)-center);
    step({.mapPanX=9,.mapZoom=3});
    capture(L"map-edge-objective.bmp");
    step({.mapZoom=-4,.mapRecenter=true});
    capture(L"map-far.bmp");
    step({.forward=1,.use=true,.back=true,.fire=true});
    const bool mapWorks=anchorError<.001f&&moved.x<center.x&&moved.z>center.z&&dragReturn<.001f&&
        length(game.position()-beforeMap)<.02f&&!game.panelOpen()&&game.progress().quest==0;
    bool ok=started&&mapWorks&&walk({11.f,0,2.f})&&walk({24.f,0,2.f})&&walk({24.f,0,8.f});
    step({.use=true});
    ok &= game.inCar();
    const auto drive=[&](const char* section,const std::vector<Vec3>& points,float maxSpeed){
        unsigned waypoint=0;
        RouteReplayDriver driver;
        const float passRadius=networkWorld(game.generation())?2.45f:1.85f;
        for(unsigned i=0;i<8500&&game.inCar()&&waypoint<points.size();++i){
            const auto car=game.inspect(carId).pose;
            const auto stats=game.traffic();
            const auto target=points[waypoint]-car.p;
            const float distance=std::hypot(target.x,target.z);
            // An intermediate waypoint marks the road center. There is
            // room to pass it in either lane when traffic occupies that point.
            const float threshold=waypoint+1==points.size()?1.10f:passRadius;
            if(distance<threshold){
                if(++waypoint==points.size())break;
            }
            step(driver.drive(game,points[waypoint],maxSpeed,2.5f,2.9f,.39f));
            if(i%24==0)trace<<game.stats().ticks<<','<<section<<','<<car.p.x<<','<<car.p.y<<','<<car.p.z
                <<','<<waypoint<<','<<stats.speed<<','<<stats.wheelContacts<<'\n';
            if(i%180==0)game.draw(1,false);
        }
        const auto pos=game.carPoint();
        log<<section<<" route="<<waypoint<<'/'<<points.size()<<" pos="<<pos.x<<','<<pos.z<<'\n';
        if(waypoint<points.size()){
            std::vector<TrafficVehicle> actors;
            game.trafficVehicles(actors);
            for(const auto& actor:actors)if(actor.physical&&length(actor.motion.pose.p-pos)<12.f)
                log<<"nearby car "<<actor.id<<" x="<<actor.motion.pose.p.x<<" z="<<actor.motion.pose.p.z
                   <<" speed="<<actor.wheels.speed<<" brake="<<actor.controls.brake<<" steer="<<actor.controls.steer<<'\n';
        }
        return waypoint==points.size();
    };
    const auto stop=[&]{
        for(int i=0;i<50;++i)step({.jump=true});
    };
    const auto curve=[&](std::vector<Vec3>& points,bool upper,unsigned first,unsigned last){
        for(unsigned i=first;i<=last;++i)
            points.push_back(upper?upperRidgeRoadPoint(seed,i):ridgeRoadPoint(seed,i));
    };
    std::vector<Vec3> toRidge{{25.5f,0,22.6f},{26.2f,0,24.7f},{28.9f,0,25.5f},
        {65.f,0,25.5f},{118.8f,0,25.5f},{120.8f,0,26.9f},{121.5f,0,31.3f},
        {121.5f,0,50.1f},{122.65f,0,52.15f}};
    curve(toRidge,false,1,10);
    ok &= drive("yard_to_lower_cottage",toRidge,6.1f);
    stop();
    capture(L"lower-road.bmp");
    const auto lower=ridgeLot(seed,false);
    step({.use=true});
    const auto approach=lower.center+Vec3{0,0,-5.35f};
    bool lowerAccess=!game.inCar()&&walk(approach);
    aim(lower.center+Vec3{0,1.24f,-3.25f},{.use=true});
    for(int i=0;i<95;++i)step();
    lowerAccess &= walk(lower.center+Vec3{0,0,-1.55f});
    aim(lower.center+Vec3{1.6f,1.28f,1.35f});
    capture(L"lower-interior.bmp");
    lowerAccess &= walk(approach);
    // Return to the same passenger-side position without stepping on the chassis.
    const auto parkedLower=game.inspect(carId).pose;
    lowerAccess &= walk(parkedLower.p+rotate(parkedLower.q,{-1.85f,0,0}));
    aim(game.carPoint(),{.use=true});
    ok &= lowerAccess&&game.inCar();
    std::vector<Vec3> toShop;
    curve(toShop,false,11,31);
    ok &= drive("lower_cottage_to_workshop",toShop,5.4f);
    stop();step({.use=true});
    const auto shop=ridgeLot(seed,true);
    bool shopAccess=!game.inCar()&&walk(shop.center+Vec3{0,0,5.2f})&&walk(shop.center+Vec3{0,0,2.55f});
    aim(shop.center+Vec3{2.9f,.68f,-1.7f});
    capture(L"workshop.bmp");
    shopAccess &= walk(shop.center+Vec3{0,0,5.2f});
    const auto parkedShop=game.inspect(carId).pose;
    shopAccess &= walk(parkedShop.p+rotate(parkedShop.q,{-1.85f,0,0}));
    aim(game.carPoint(),{.use=true});
    ok &= shopAccess&&game.inCar();
    std::vector<Vec3> toUpper;
    curve(toUpper,false,32,38);
    toUpper.insert(toUpper.end(),{{126.f,0,108.1f},{123.4f,0,109.65f},{121.7f,0,111.9f},
        {121.5f,0,146.1f},{122.65f,0,148.15f}});
    curve(toUpper,true,1,31);
    ok &= drive("workshop_to_upper_depot",toUpper,6.f);
    stop();step({.use=true});
    const auto depot=upperRidgeLot(seed,true);
    bool depotAccess=!game.inCar()&&walk(depot.center+Vec3{0,0,5.2f})&&walk(depot.center+Vec3{0,0,2.55f});
    aim(depot.center+Vec3{-2.4f,1.62f,1.55f});
    capture(L"upper-depot.bmp");
    depotAccess &= walk(depot.center+Vec3{0,0,5.2f});
    const auto parkedDepot=game.inspect(carId).pose;
    depotAccess &= walk(parkedDepot.p+rotate(parkedDepot.q,{-1.85f,0,0}));
    aim(game.carPoint(),{.use=true});
    ok &= depotAccess&&game.inCar();
    std::vector<Vec3> returnRoute;
    curve(returnRoute,true,32,38);
    returnRoute.insert(returnRoute.end(),{{125.8f,0,204.45f},{123.25f,0,203.3f},{121.8f,0,200.f},
        {121.5f,0,85.f},{121.5f,0,29.f},{120.8f,0,26.3f},{118.0f,0,25.5f},{35.f,0,25.5f},
        {28.2f,0,25.5f},{25.9f,0,24.5f},{25.5f,0,21.8f},{25.5f,0,8.f}});
    ok &= drive("upper_depot_to_yard",returnRoute,7.3f);
    stop();
    step({.map=true});
    step({.mapZoom=1,.mapRecenter=true});
    capture(L"map-surveyed.bmp");
    step({.mapZoom=-2});
    capture(L"map-region.bmp");
    step({.back=true});
    SaveState record;
    unsigned seamErrors=0,gradeErrors=0,placementErrors=0;
    for(const unsigned auditSeed:{seed,0u,17u,1979u,77419u}){
        std::map<ChunkKey,Chunk> audit;
        for(int z=1;z<=6;++z)for(int x=3;x<=6;++x)
            audit.emplace(ChunkKey{x,z},distantScenery(auditSeed,{x,z},version));
        std::set<Id> renderedIds;
        for(const auto& [key,chunk]:audit){
            for(const auto& entity:chunk.entities)placementErrors+=!renderedIds.insert(entity.id).second;
            if(const auto east=audit.find({key.x+1,key.z});east!=audit.end())
                for(unsigned i=0;i<17;++i)seamErrors+=length(chunk.ground.vertices[i*17+16]-east->second.ground.vertices[i*17])>.0001f;
            if(const auto north=audit.find({key.x,key.z+1});north!=audit.end())
                for(unsigned i=0;i<17;++i)seamErrors+=length(chunk.ground.vertices[272+i]-north->second.ground.vertices[i])>.0001f;
        }
        World height(auditSeed,version);
        for(const bool upper:{false,true}){
            Vec3 previous{};
            for(unsigned i=0;i<=ridgeRoadSteps;++i){
                Vec3 point=upper?upperRidgeRoadPoint(auditSeed,i):ridgeRoadPoint(auditSeed,i);
                point.y=height.height(point.x,point.z);
                const auto delta=point-previous;
                if(i)gradeErrors+=std::abs(delta.y)>.21f*std::hypot(delta.x,delta.z);
                previous=point;
            }
            const auto house=upper?upperRidgeLot(auditSeed,false):ridgeLot(auditSeed,false);
            const auto workshop=upper?upperRidgeLot(auditSeed,true):ridgeLot(auditSeed,true);
            placementErrors+=std::abs(height.height(house.center.x,house.center.z)-house.center.y)>.12f||
                std::abs(height.height(workshop.center.x,workshop.center.z)-workshop.center.y)>.12f;
        }
    }
    log<<"five_seed_terrain_audit seam_errors="<<seamErrors<<" grade_errors="<<gradeErrors
       <<" lot_or_id_errors="<<placementErrors<<'\n';
    ok &= seamErrors==0&&gradeErrors==0&&placementErrors==0;
    const bool saved=game.save()&&readSave(folder/L"regional.sav",seed,record)&&record.generation==version
        &&record.explored.size()>8&&game.load()&&game.exploredCount()==record.explored.size();
    log<<"starter="<<started<<" cursor_anchor_error="<<anchorError<<" drag_return_error="<<dragReturn
       <<" map_input_consumed="<<mapWorks<<" lower_interior="<<lowerAccess<<" workshop="<<shopAccess
       <<" upper_depot="<<depotAccess<<" persisted="<<saved<<" explored="<<record.explored.size()
       <<" passed="<<(ok&&saved)<<'\n';
    return ok&&saved?0:1;
}
int timberProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    const auto path=folder/L"timber.sav";
    Session game(seed,renderer,path,WorldGeneration::Regional);
    std::ofstream log(folder/L"timber.txt");
    World terrain(seed,WorldGeneration::Regional);
    const auto step=[&](Input input={}){game.step(input,dt);};
    const auto settle=[&]{
        for(int i=0;i<450&&!game.ready();++i){step();Sleep(1);}
        for(int i=0;i<40;++i){step();if(i%8==0)Sleep(1);}
    };
    const auto aim=[&](Vec3 point,Input input={}){
        const auto camera=game.camera(1);
        const auto dir=unit(point-camera.eye);
        input.lookX=std::remainder(std::atan2(dir.x,dir.z)-std::atan2(camera.forward.x,camera.forward.z),6.2831853f);
        input.lookY=std::asin(dir.y)-std::asin(camera.forward.y);
        step(input);
    };
    const auto capture=[&](const wchar_t* name){game.draw(1,false);renderer.capture(folder/name);};
    const auto ground=[&](Vec3 xz){
        xz.y=terrain.height(xz.x,xz.z)+.04f;
        return xz;
    };
    const auto walk=[&](Vec3 point){
        for(int i=0;i<450;++i){
            auto delta=point-game.position();delta.y=0.f;
            if(length(delta)<.16f)return true;
            const auto camera=game.camera(1);
            const auto forward=unit(Vec3{camera.forward.x,0,camera.forward.z});
            delta=unit(delta);
            step({.forward=dot(delta,forward),.side=dot(delta,{forward.z,0,-forward.x})});
        }
        return false;
    };
    SaveState state;
    state.generation=WorldGeneration::Regional;
    state.progress.quest=2;
    state.progress.credits=3;
    state.progress.provisions=1;
    const auto place=[&](Vec3 feet){
        state.feet=ground(feet);
        state.yaw=state.pitch=0;
        state.driving=false;
        if(!writeSave(path,seed,state)||!game.load())return false;
        settle();
        return game.ready();
    };
    const auto snapshot=[&]{return game.save()&&readSave(path,seed,state);};
    const auto owner=[&](const TimberSite& property){
        aim(property.owner+Vec3{0,.9f,0},{.use=true});
        if(!game.panelOpen())return false;
        step({.confirm=true});
        return true;
    };
    const auto breakPanel=[&](unsigned index){
        const auto property=timberSite(seed,index);
        if(!place(property.component.pose.p+Vec3{0,0,-3.80f}))return false;
        aim(game.inspect(property.weightId).pose.p,{.grab=true});
        if(game.held()!=property.weightId)return false;
        aim(property.component.pose.p+Vec3{0,.04f,0});
        for(int i=0;i<25;++i)step();
        step({.fire=true});
        for(int i=0;i<75;++i)step();
        return !game.held()&&(game.progress().timber.damaged&(1u<<index))&&
            length(game.inspect(property.component.id).pose.p)<.01f;
    };
    const auto lower=timberSite(seed,0), upper=timberSite(seed,1);
    const bool brokeLower=breakPanel(0);
    log<<"heavy_throw_lower="<<brokeLower<<" position="<<game.position().x<<','<<game.position().z
        <<" wood_mask="<<game.progress().timber.damaged<<" weight="<<game.inspect(lower.weightId).pose.p.z<<'\n';
    capture(L"lower-broken.bmp");
    const bool toldLower=snapshot()&&place(lower.owner+Vec3{0,0,-1.4f})&&owner(lower)&&
        game.progress().timber.reported==1;
    step({.back=true});
    const bool bothBroken=snapshot()&&breakPanel(1)&&game.progress().timber.damaged==3;
    const bool toldUpper=snapshot()&&place(upper.owner+Vec3{0,0,-1.4f})&&owner(upper)&&
        game.progress().timber.reported==3;
    capture(L"upper-outcomes.bmp");
    step({.click=true,.pointerX=.17f,.pointerY=.81f});
    step({.click=true,.pointerX=.17f,.pointerY=.81f});
    const bool easement=game.progress().timber.easement==2&&game.progress().timber.reported==1&&
        game.progress().provisions==0&&game.progress().timber.consumed==0;
    step({.back=true});
    log<<"reported_lower="<<toldLower<<" heavy_throw_upper="<<bothBroken<<" reported_upper="<<toldUpper
       <<" alternate_paid_once="<<easement<<'\n';
    const auto shop=ridgeLot(seed,true);
    const auto bundle=workshopBundle(seed,0);
    const float apronZ=shop.center.z+7.65f;
    Entity car{carId,Role::Vehicle,Shape::Box,Material::Metal,
        {{shop.center.x+.65f,terrain.height(shop.center.x+.65f,apronZ)+.83f,apronZ},{}},
        {.88f,.235f,1.57f},{1,1,1},880.f};
    if(!snapshot())return 1;
    state.bodies[carId]={car,{},Motion{car.pose}};
    const bool workshopReady=place(shop.center+Vec3{1.1f,0,.28f});
    aim(game.inspect(bundle).pose.p,{.grab=true});
    const bool stockOwned=!game.held();
    const bool walkedToSteward=walk(shop.center+Vec3{-1.2f,0,.8f});
    aim(workshopForemanPoint(seed)+Vec3{0,.88f,0},{.use=true});
    const bool openedSteward=game.panelOpen();
    step({.confirm=true});
    const bool authorized=game.progress().timber.stockReleased;
    step({.back=true});
    const bool backToStock=walk(shop.center+Vec3{1.1f,0,.28f});
    aim(game.inspect(bundle).pose.p,{.grab=true});
    const bool held=game.held()==bundle;
    aim(shop.center+Vec3{1.1f,1.60f,7.0f});
    const bool walkedToCar=walk(shop.center+Vec3{1.10f,0,5.65f});
    aim(game.carPoint(),{.use=true});
    const bool secured=game.storedCargo()==bundle&&!game.held();
    const bool movingSave=snapshot()&&state.cargo==bundle&&game.load()&&game.storedCargo()==bundle;
    settle();aim(game.carPoint(),{.use=true});
    const auto origin=game.carPoint();
    for(int i=0;i<86;++i)step({.forward=.60f});
    for(int i=0;i<50;++i)step({.jump=true});
    const bool droveCargo=game.inCar()&&game.storedCargo()==bundle&&length(game.carPoint()-origin)>3.f;
    capture(L"timber-cargo.bmp");
    log<<"stock_owned="<<stockOwned<<" walked_to_steward="<<walkedToSteward<<" steward_open="<<openedSteward
       <<" authorized="<<authorized<<" back_to_stock="<<backToStock<<" held_bundle="<<held
       <<" walked_to_car="<<walkedToCar<<" secured="<<secured<<" rack_reloaded="<<movingSave
       <<" drove_cargo="<<droveCargo<<'\n';
    if(!snapshot()||!state.cargo)return 1;
    const Vec3 parked=lower.owner+Vec3{-1.7f,0,-5.75f};
    car.pose={ground(parked)+Vec3{0,.86f,0},{}};
    state.bodies[carId]={car,{},Motion{car.pose}};
    const bool arrived=place(parked+Vec3{1.92f,0,.40f});
    aim(game.carPoint(),{.run=true,.use=true});
    const bool unloaded=!game.storedCargo()&&length(game.inspect(bundle).pose.p-game.carPoint())<3.5f;
    for(int i=0;i<30;++i)step();
    auto bundlePosition=game.inspect(bundle).pose.p;
    const auto delta=unit(bundlePosition-game.position());
    const bool reachedBundle=walk(bundlePosition-Vec3{delta.x,0,delta.z}*1.38f);
    aim(game.inspect(bundle).pose.p,{.grab=true});
    const bool reacquired=game.held()==bundle;
    const Vec3 flank=parked+Vec3{2.7f,0,-1.f};
    aim(Vec3{flank.x,game.camera(1).eye.y,flank.z});
    const bool aroundCar=walk(flank);
    aim(lower.owner+Vec3{0,game.camera(1).eye.y-lower.owner.y,0});
    const bool reachedOwner=aroundCar&&walk(lower.owner+Vec3{.20f,0,-1.65f});
    const bool heldAtOwner=game.held()==bundle;
    const bool paid=owner(lower)&&game.progress().timber.restored==1&&game.progress().credits==5;
    step({.confirm=true});
    const bool repairedOnlyTarget=game.progress().timber.damaged==2&&game.progress().timber.consumed==1&&
        game.progress().credits==5&&length(game.inspect(lower.component.id).pose.p-lower.component.pose.p)<.01f;
    capture(L"lower-repaired.bmp");
    step({.back=true});
    const bool persisted=snapshot()&&!state.bodies.contains(bundle)&&!state.cargo&&game.load()&&
        game.progress().timber==state.progress.timber&&game.progress().credits==5;
    const bool consumedAfterEviction=persisted&&place(shop.center+Vec3{1.f,0,.55f})&&
        length(game.inspect(bundle).pose.p)<.01f&&length(game.inspect(workshopBundle(seed,1)).pose.p)>1.f;
    const Entity otherBundle{workshopBundle(seed,1),Role::Prop,Shape::Box,Material::Wood,
        {shop.center+Vec3{3.47f,.48f,-1.72f}},{.41f,.20f,.43f},{1.20f,.87f,.58f},6.6f};
    const ChunkKey shopChunk=chunkAt(shop.center);
    state.bodies[otherBundle.id]={otherBundle,shopChunk,Motion{{otherBundle.pose.p+Vec3{160.f,0,0}}}};
    const bool recallSetup=consumedAfterEviction&&place(workshopForemanPoint(seed)+Vec3{1.4f,0,0});
    aim(workshopForemanPoint(seed)+Vec3{0,.9f,0},{.use=true});
    step({.click=true,.pointerX=.17f,.pointerY=.81f});
    const bool recalled=recallSetup&&game.panelOpen()&&
        length(game.inspect(otherBundle.id).pose.p-otherBundle.pose.p)<.10f&&
        length(game.inspect(bundle).pose.p)<.01f&&game.progress().timber.consumed==1;
    step({.back=true});
    auto earlyRepair=state;
    earlyRepair.progress.quest=0;
    earlyRepair.progress.credits=2;
    earlyRepair.progress.timber.easement=earlyRepair.progress.timber.damaged=0;
    const auto earlyPath=folder/L"pre-delivery-repair.sav";
    SaveState earlyRestore;
    const bool starterStillAvailable=writeSave(earlyPath,seed,earlyRepair)&&readSave(earlyPath,seed,earlyRestore)&&
        earlyRestore.progress.quest==0&&earlyRestore.progress.credits==2;
    const bool passed=starterStillAvailable&&recalled&&brokeLower&&toldLower&&bothBroken&&toldUpper&&easement&&workshopReady&&stockOwned&&
        walkedToSteward&&openedSteward&&authorized&&backToStock&&held&&walkedToCar&&secured&&movingSave&&
        droveCargo&&arrived&&unloaded&&reachedBundle&&reacquired&&reachedOwner&&paid&&repairedOnlyTarget&&consumedAfterEviction;
    log<<"arrived="<<arrived<<" unloaded="<<unloaded<<" reached_bundle="<<reachedBundle
       <<" reacquired="<<reacquired<<" reached_owner="<<reachedOwner<<" held_at_owner="<<heldAtOwner<<" paid="<<paid
       <<" rebuilt_only_target="<<repairedOnlyTarget<<" persisted="<<persisted
       <<" consumed_after_eviction="<<consumedAfterEviction<<" recalled_displaced_stock="<<recalled<<" starter_still_available="<<starterStillAvailable<<" passed="<<passed<<'\n';
    return passed?0:1;
}
int doorProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    std::ofstream log(folder/L"door.csv");
    log<<"cottage,phase,tick,x,y,z,ray_on_leaf,focused,angle_rad,target_rad,angular_rad_s,state,powered,contact,commands\n";
    Sound sound;
    std::ofstream audio(folder/L"door-audio.csv");
    audio<<"cottage,tick,elapsed_ms,angle_rad,speed_rad_s,state,target_gain,mixed_gain,submitted_blocks,start_requests,latch_requests"<<'\n';
    const auto start=Clock::now();
    bool passed=true;
    std::vector<std::pair<float,float>> approaches{{11.f,13.5f},{19.6f,15.f}};
    for(const auto district:{District::Hamlet,District::Center}){
        std::optional<ChunkKey> site;
        for(int z=-30;z<=30;++z)for(int x=-30;x<=30;++x){
            if((x==0&&z==0)||ChunkKey{x,z}==regionalPoiChunk||districtAt(seed,{x,z}).kind!=district)continue;
            if(!site||std::abs(x)+std::abs(z)<std::abs(site->x)+std::abs(site->z))site=ChunkKey{x,z};
        }
        if(!site){log<<"# district fixture missing: "<<int(district)<<'\n';passed=false;continue;}
        World world(seed);
        const Vec3 focus{site->x*chunkSize+16,0,site->z*chunkSize+16};
        bool found=false;
        for(int i=0;i<400&&!found;++i){
            for(const auto& chunk:world.update(focus).added){
                if(chunk.key!=*site)continue;
                for(const auto& e:chunk.entities){
                    const auto slot=e.id&4095;
                    if(e.role!=Role::Door||slot<768||slot>=896)continue;
                    approaches.emplace_back(e.pose.p.x,e.pose.p.z);
                    found=true;
                }
            }
            if(!found)Sleep(1);
        }
        if(!found)log<<"# lot fixture missing in "<<site->x<<','<<site->z<<'\n';
        passed &= found;
    }
    for(const auto [x,z]:approaches){
        const ChunkKey home=chunkAt({x,0,z});
        const auto fixtureName=std::to_wstring(int(x))+L"-"+std::to_wstring(int(z));
        // Start on the exterior walkway. All crossings use the gameplay capsule.
        Session game(seed,renderer,folder/(L"door-"+fixtureName+L".sav"));
        game.setSound(sound);
        game.debugSpawn(x,z-1.75f);
        auto step=[&](Input input={}){game.step(input,dt);};
        for(int i=0;i<400&&!game.ready();++i){step();Sleep(1);}
        for(int i=0;i<25;++i)step();
        auto aim=[&](Vec3 point,bool crouch){
            const auto camera=game.camera(1);
            const auto direction=unit(point-camera.eye);
            step({.lookX=std::remainder(std::atan2(direction.x,direction.z)-std::atan2(camera.forward.x,camera.forward.z),6.2831853f),
                  .lookY=std::asin(direction.y)-std::asin(camera.forward.y),.crouch=crouch});
        };
        aim({x,1.28f,z},false);
        const Id door=game.hit().id;
        if(!door||game.focusedDoor()!=door){log<<"# no door focused at "<<x<<','<<z<<'\n';passed=false;continue;}
        const auto angle=[&]{return 2.f*std::asin(std::clamp(game.inspect(door).pose.q.y,-1.f,1.f));};
        const auto trace=[&](const char* phase){
            const auto feet=game.position();
            const auto status=game.inspectDoor(door);
            log<<x<<','<<phase<<','<<game.stats().ticks<<','<<feet.x<<','<<feet.y<<','<<feet.z<<','
               <<(door&&game.hit().id==door)<<','<<(door&&game.focusedDoor()==door)<<','
               <<status.angle<<','<<status.target<<','<<status.speed<<','<<int(status.state)<<','
               <<status.powered<<','<<status.contact<<','<<game.stats().doors<<'\n';
        };
        auto traceAudio=[&]{
            const auto hinge=game.inspectDoor(door);
            const auto mix=sound.hingeStats();
            audio<<x<<','<<game.stats().ticks<<','<<std::chrono::duration<double,std::milli>(Clock::now()-start).count()
                 <<','<<hinge.angle<<','<<hinge.speed<<','<<int(hinge.state)<<','<<mix.requested<<','<<mix.mixed
                 <<','<<mix.blocks<<','<<mix.starts<<','<<mix.latches<<'\n';
        };
        bool synchronized=true;
        auto use=[&](const char* phase,bool crouch=false){
            aim(game.inspect(door).pose.p,crouch);trace(phase);
            const unsigned before=game.stats().doors;
            const auto previous=sound.hingeStats();
            step({.use=true,.crouch=crouch});
            traceAudio();
            for(int i=0;i<100;++i){
                step({.crouch=crouch});
                traceAudio();
                if(i%10==0)trace(phase);
                if(i<52&&i%8==0)Sleep(1);
            }
            const auto hinge=game.inspectDoor(door);
            const auto current=sound.hingeStats();
            const unsigned expectedLatch=hinge.state==DoorState::Latched?1u:0u;
            synchronized &= current.requested==0.f&&current.latches==previous.latches+expectedLatch;
            return game.stats().doors==before+1;
        };
        auto walk=[&](float toZ,bool crouch=false){
            for(int i=0;i<150;++i){
                const auto feet=game.position();
                const auto dir=Vec3{x-feet.x,0,toZ-feet.z};
                if(length(dir)<.07f)break;
                const auto f=unit(Vec3{game.camera(1).forward.x,0,game.camera(1).forward.z});
                step({.forward=dot(unit(dir),f),.side=dot(unit(dir),{f.z,0,-f.x}),.crouch=crouch});
            }
            return std::abs(game.position().z-toZ)<.13f;
        };
        bool ok=door!=0;
        for(bool crouch:{false,true}){
            ok &= use("open_outside",crouch)&&std::abs(angle())>1.1f;
            ok &= walk(z+.90f,crouch);
            ok &= use("close_inside",crouch)&&std::abs(angle())<.06f;
            if(!crouch){game.draw(1,false);renderer.capture(folder/(L"inside-"+fixtureName+L".bmp"));}
            ok &= use("open_inside",crouch)&&std::abs(angle())>1.1f;
            ok &= walk(z-.90f,crouch);
            ok &= use("blocked_close",crouch)&&game.inspectDoor(door).state==DoorState::PlayerBlocked;
            ok &= use("reopen_after_block",crouch)&&std::abs(angle())>1.1f;
            ok &= walk(z-1.75f,crouch);
            ok &= use("close_outside",crouch)&&std::abs(angle())<.06f;
        }
        aim(game.inspect(door).pose.p,false);
        const auto commands=game.stats().doors;
        for(int i=0;i<5;++i)step({.use=true});
        ok &= game.stats().doors==commands+1;
        for(int i=0;i<12;++i)step();
        const float mid=angle();
        trace("save_moving");
        step({.save=true});
        for(int i=0;i<100;++i)step();
        step({.load=true});
        ok &= std::abs(mid)>.10f&&std::abs(mid)<1.35f&&std::abs(angle())<1.35f;
        trace("load_moving");
        for(int i=0;i<110;++i)step();
        const auto restored=game.inspectDoor(door).state;
        ok &= (restored==DoorState::Open||restored==DoorState::Latched);
        ok &= use("operate_after_load")&&
              game.inspectDoor(door).state==(restored==DoorState::Open?DoorState::Latched:DoorState::Open);
        game.debugSpawn(x,z+170.f);
        for(int i=0;i<400&&game.chunkResident(home);++i){step();Sleep(1);}
        ok &= !game.chunkResident(home);
        game.debugSpawn(x,z-1.75f);
        for(int i=0;i<400&&!game.ready();++i){step();Sleep(1);}
        for(int i=0;i<110;++i)step();
        const auto streamed=game.inspectDoor(door).state;
        ok &= (streamed==DoorState::Open||streamed==DoorState::Latched);
        ok &= use("operate_after_stream")&&
              game.inspectDoor(door).state==(streamed==DoorState::Open?DoorState::Latched:DoorState::Open);
        log<<"# cottage "<<x<<','<<z<<" passed="<<ok<<'\n';
        log<<"# door_audio_synced="<<synchronized<<'\n';
        passed &= ok&&synchronized;
    }
    return passed?0:1;
}
int deliveryProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    std::ofstream log(folder/L"delivery.txt");
    const auto path=folder/L"delivery.sav";
    constexpr float clerkYaw=-1.44f;
    Id box{};
    bool passed=true;
    const auto settle=[](Session& game){
        for(int i=0;i<500&&!game.ready();++i){game.step({},dt);Sleep(1);}
        for(int i=0;i<110;++i)game.step({},dt);
        return game.ready();
    };
    {
        Session game(seed,renderer,path);
        passed &= settle(game);
        box=game.liveProp();
        game.step({.lookX=.476f,.lookY=-.296f,.grab=true},dt);
        const bool heldBefore=box&&game.held()==box;
        game.step({.lookX=clerkYaw-.476f,.lookY=.296f,.use=true},dt);
        game.step({.confirm=true},dt);
        const bool retained=game.progress().quest==1&&game.held()==box&&game.progress().credits==0;
        game.step({.use=true},dt);
        game.step({.confirm=true},dt);
        const bool delivered=game.progress().quest==2&&game.progress().credits==3&&game.held()==0;
        game.step({.confirm=true},dt);
        game.step({.back=true},dt);
        game.step({.use=true},dt);
        game.step({.use=true},dt);
        const bool repeated=game.progress().credits==3&&game.progress().provisions==0;
        game.step({.back=true},dt);
        game.step({.orders=true},dt);
        game.step({.confirm=true},dt);
        game.step({.back=true},dt);
        const bool order=game.progress().orderStage==1;
        game.step({.save=true},dt);
        game.step({.load=true},dt);
        const bool stable=game.progress().quest==2&&game.progress().credits==3&&game.liveProp()==0;
        game.enableAutosave();
        while(game.stats().ticks<=1800)game.step({},dt);
        log<<"held_before_accept="<<heldBefore<<" retained="<<retained<<" delivered="<<delivered
           <<" repeated_input="<<repeated<<" order_unlocked="<<order<<" save_roundtrip="<<stable<<'\n';
        passed &= heldBefore&&retained&&delivered&&repeated&&order&&stable;
    }
    {
        Session resumed(seed,renderer,path);
        const bool loaded=resumed.load()&&settle(resumed);
        const bool completed=loaded&&resumed.progress().quest==2&&resumed.progress().credits==3&&resumed.liveProp()==0;
        log<<"completed_after_restart="<<completed<<'\n';
        passed &= completed;
    }
    {
        auto source=path;source+=L".auto";
        const auto fallback=folder/L"fallback.sav";
        auto destination=fallback;destination+=L".auto";
        std::error_code error;
        std::filesystem::copy_file(source,destination,std::filesystem::copy_options::overwrite_existing,error);
        Session recovered(seed,renderer,fallback);
        const bool autoRecovered=!error&&recovered.load()&&settle(recovered)&&
            recovered.progress().quest==2&&recovered.progress().credits==3&&recovered.liveProp()==0;
        log<<"fallback_autosave="<<autoRecovered<<'\n';
        passed &= autoRecovered;
    }
    const auto fixture=folder/L"delivery-fixture.sav";
    const auto canonical=starterBox(seed);
    SaveState state;
    state.feet=World(seed).spawn();
    state.yaw=clerkYaw;
    state.progress.quest=1;
    Session game(seed,renderer,fixture);
    passed &= settle(game);
    const auto loadFixture=[&]{
        if(!writeSave(fixture,seed,state))return false;
        game.step({.load=true},dt);
        return true;
    };
    const auto recover=[&]{
        game.step({.use=true},dt);
        game.step({.click=true,.pointerX=.15f,.pointerY=.80f},dt);
        game.step({.back=true},dt);
    };
    const bool missingEditRestored=loadFixture()&&game.progress().quest==1&&game.liveProp()==box;
    const Vec3 distantBox{11.85f,5.f,165.15f};
    state.bodies[box]={canonical,{},{{distantBox},{},{},true}};
    const bool farLoaded=loadFixture();
    recover();
    game.step({.map=true},dt);
    game.draw(1,false);renderer.capture(folder/L"delivery-map.bmp");
    game.step({.mapZoom=1},dt);
    game.draw(1,false);renderer.capture(folder/L"delivery-map-edge.bmp");
    for(int i=0;i<4;++i)game.step({.mapPanZ=1},dt);
    game.draw(1,false);renderer.capture(folder/L"delivery-map-panned.bmp");
    game.step({.mapRecenter=true},dt);
    game.draw(1,false);renderer.capture(folder/L"delivery-map-recentered.bmp");
    game.step({.back=true},dt);
    const bool reachablePreserved=farLoaded&&game.liveProp()==0&&game.save()&&readSave(fixture,seed,state)&&
        state.bodies.contains(box)&&length(state.bodies.at(box).motion.pose.p-distantBox)<.01f;
    state.bodies[box]={canonical,{},{{{distantBox.x,-40.f,distantBox.z}},{},{},true}};
    const bool buriedLoaded=loadFixture();
    recover();
    const bool stableRecovery=buriedLoaded&&game.liveProp()==box;
    recover();
    const bool duplicateRecovery=game.liveProp()==box&&game.progress().credits==0&&game.progress().quest==1;
    if(stableRecovery){game.draw(1,false);renderer.capture(folder/L"recovered-box.bmp");}
    state.progress.credits=1;
    state.progress.provisions=1;
    const bool inconsistentLoaded=loadFixture();
    recover();
    const bool migrated=inconsistentLoaded&&game.progress().quest==2&&game.progress().credits==1&&game.liveProp()==0&&
        game.save()&&readSave(fixture,seed,state)&&!state.bodies.contains(box);
    log<<"pending_without_edit="<<missingEditRestored<<" reachable_unloaded_preserved="<<reachablePreserved
       <<" buried_same_id_recovered="<<stableRecovery<<" repeat_recovery_safe="<<duplicateRecovery
       <<" stale_completed_fixture_migrated="<<migrated<<'\n';
    passed &= missingEditRestored&&reachablePreserved&&stableRecovery&&duplicateRecovery&&migrated;
    return passed?0:1;
}
int slopeProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    Session game(seed,renderer,folder/L"slope.sav");
    std::ofstream log(folder/L"slope.csv");
    log<<"phase,tick,x,y,z\n";
    game.debugSpawn(5.36f,6.6f);
    for(int i=0;i<500&&!game.ready();++i){game.step({},dt);Sleep(1);}
    const auto run=[&](const char* phase,int ticks,Input input={}){
        const auto start=game.position();
        float peak=start.y;
        for(int i=0;i<ticks;++i){
            game.step(input,dt);
            input.jump=false;
            const auto pos=game.position();
            peak=std::max(peak,pos.y);
            log<<phase<<','<<game.stats().ticks<<','<<pos.x<<','<<pos.y<<','<<pos.z<<'\n';
        }
        return peak-start.y;
    };
    run("settle",30);
    const Vec3 base=game.position();
    run("up",37,{.forward=1});
    const Vec3 uphill=game.position();
    run("idle",120);
    const Vec3 idle=game.position();
    run("across",12,{.side=1});
    const Vec3 lateral=game.position();
    run("crouch_down",17,{.forward=-1,.crouch=true});
    const Vec3 lower=game.position();
    run("crouch_idle",90,{.crouch=true});
    const Vec3 crouchIdle=game.position();
    run("stand",18);
    const float jump=run("jump",110,{.jump=true});
    const Vec3 landed=game.position();
    run("return_to_flat",41,{.forward=-1});
    const Vec3 flat=game.position();
    run("flat_idle",100);
    bool ok=game.ready()&&uphill.z-base.z>1.8f&&uphill.y-base.y>.27f&&
                  length(idle-uphill)<.045f&&lateral.x-idle.x>.7f&&std::abs(lateral.y-idle.y)<.035f&&
                  lateral.z-lower.z>.49f&&lateral.y-lower.y>.10f&&length(crouchIdle-lower)<.045f&&
                  jump>.55f&&length(landed-crouchIdle)<.075f&&flat.y<.08f&&length(game.position()-flat)<.03f;
    for(const auto [degrees,gradient]:{std::pair{48,1.110613f},std::pair{51,1.234897f}}){
        Physics incline;
        const float y=gradient*8.f;
        incline.addTerrain(1,{{{-8,-y,-8},{-8,y,8},{8,y,8},{8,-y,-8}},{0,1,2,0,2,3}});
        Vec3 onSlope{0,.3f*(std::sqrt(1.f+gradient*gradient)-1.f)+.006f,0};
        bool supported=false;
        for(int i=0;i<90;++i)onSlope=incline.movePlayer(onSlope,{0,-.016f,0},0,false,0,&supported);
        const auto idleSlope=onSlope;
        const bool idleSupported=supported;
        for(int i=0;i<110;++i){
            onSlope=incline.movePlayer(onSlope,{0,0,.05f});
            onSlope=incline.movePlayer(onSlope,{0,-.016f,0});
        }
        const float uphillDistance=onSlope.z-idleSlope.z;
        log<<"# limit_deg="<<degrees<<" supported="<<idleSupported<<" idle_z="<<idleSlope.z
           <<" uphill_z="<<uphillDistance<<'\n';
        if(degrees==48)ok &= idleSupported&&std::abs(idleSlope.z)<.035f&&uphillDistance>1.f;
        else ok &= !idleSupported&&idleSlope.z<-.30f&&uphillDistance<.06f;
    }
    log<<"# passed="<<ok<<" jump_m="<<jump<<" drift_m="<<length(idle-uphill)
       <<" crouch_drift_m="<<length(crouchIdle-lower)<<'\n';
    return ok?0:1;
}
int householdProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    const auto path=folder/L"household.sav";
    Session game(seed,renderer,path);
    const auto step=[&](Input input={}){game.step(input,dt);};
    const auto settle=[&]{
        for(int i=0;i<400&&!game.ready();++i){step();Sleep(1);}
        for(int i=0;i<25;++i)step();
    };
    const auto aim=[&](Vec3 point,Input input={}){
        const auto cam=game.camera(1);
        const auto direction=unit(point-cam.eye);
        input.lookX=std::remainder(std::atan2(direction.x,direction.z)-std::atan2(cam.forward.x,cam.forward.z),6.2831853f);
        input.lookY=std::asin(direction.y)-std::asin(cam.forward.y);
        step(input);
    };
    game.debugSpawn(21.25f,12.75f);
    settle();
    aim({21.16f,1.63f,15.0f});
    const Id ownedPane=game.hit().material==Material::Glass?game.hit().id:0;
    game.debugSpawn(8.43f,11.35f);
    settle();
    aim({8.43f,1.70f,13.5f});
    const Id neighborPane=game.hit().material==Material::Glass?game.hit().id:0;
    if(!ownedPane||!neighborPane||ownedPane==neighborPane)return 1;
    SaveState fixture;
    fixture.feet={17.7f,.01f,10.5f};
    fixture.progress.quest=2;
    fixture.progress.credits=3;
    fixture.brokenPanes={neighborPane};
    const auto loadFixture=[&]{
        if(!writeSave(path,seed,fixture)||!game.load())return false;
        settle();
        return game.ready();
    };
    constexpr Vec3 owner{17.7f,1.23f,12.5f}, clerk{9.10f,1.24f,3.75f};
    constexpr Input report{.click=true,.pointerX=.18f,.pointerY=.81f};
    constexpr Input deliver{.click=true,.pointerX=.18f,.pointerY=.855f};
    const auto reportToOwner=[&]{
        aim(owner,{.use=true});
        const bool opened=game.panelOpen();
        step(report);
        step({.back=true});
        return opened;
    };
    const bool privateKnowledge=loadFixture()&&reportToOwner()&&game.progress().steward.request==0;
    fixture.brokenPanes.insert(ownedPane);
    fixture.progress.steward.request=neighborPane;
    const bool existingNeedPreserved=loadFixture()&&reportToOwner()&&game.progress().steward.request==neighborPane;
    fixture.progress.steward.request=0;
    const bool ownerReported=loadFixture()&&reportToOwner()&&game.progress().steward.request==ownedPane;
    step({.save=true});
    step({.load=true});
    const bool ownerNeedSaved=game.progress().steward.request==ownedPane;
    game.debugSpawn(11.f,3.5f);
    settle();
    aim(clerk,{.use=true});
    step(report);
    step(report);
    const bool paidOnce=game.progress().credits==1&&game.progress().glassPackIssued;
    step({.back=true});
    aim(game.inspect(Gameplay::glassPackId).pose.p,{.grab=true});
    const bool physicalPack=game.held()==Gameplay::glassPackId;
    const auto cam=game.camera(1);
    step({.lookX=-std::atan2(cam.forward.x,cam.forward.z),.lookY=-std::asin(cam.forward.y)});
    const auto walk=[&](float x,float z){
        for(int i=0;i<460;++i){
            const auto delta=Vec3{x-game.position().x,0,z-game.position().z};
            if(length(delta)<.12f)break;
            const auto direction=unit(delta);
            step({.forward=direction.z,.side=direction.x});
        }
    };
    walk(11.f,2.05f);
    walk(24.f,2.05f);
    walk(24.f,12.1f);
    walk(19.78f,12.1f);
    const bool stillHeld=game.held()==Gameplay::glassPackId;
    aim(owner,{.use=true});
    game.draw(1,false);
    renderer.capture(folder/L"owner-pack.bmp");
    step(deliver);
    step(deliver);
    const auto progress=game.progress();
    const bool repaired=stillHeld&&!game.held()&&!progress.glassPackIssued&&progress.credits==1&&
        !progress.steward.request&&progress.steward.repairs==1&&length(game.inspect(ownedPane).pose.p)>1.f&&
        length(game.inspect(neighborPane).pose.p)<.01f;
    step({.back=true});
    step({.save=true});
    SaveState final;
    const bool persisted=readSave(path,seed,final)&&final.progress==progress&&
        final.brokenPanes==std::set<Id>{neighborPane}&&!final.bodies.contains(Gameplay::glassPackId);
    fixture.feet={21.25f,.01f,12.75f};
    fixture.progress={};
    fixture.progress.steward.request=ownedPane;
    fixture.progress.glassPackIssued=true;
    const Entity pack{Gameplay::glassPackId,Role::Prop,Shape::Box,Material::Glass,
                      {{11.85f,.95f,5.15f}},{.20f,.10f,.19f},{.68f,1.04f,1.24f},3.f};
    fixture.bodies[pack.id]={pack,{},Motion{{{20.32f,.24f,12.52f}}}};
    const bool toolReady=loadFixture();
    step({.tool=true});
    step({.tool=true});
    aim({21.16f,1.63f,15.f},{.fire=true});
    const auto fitted=game.progress();
    const bool fittedWithTool=toolReady&&fitted.quest==0&&fitted.steward.repairs==1&&
        !fitted.steward.request&&!fitted.glassPackIssued&&fitted.markerRounds==3&&
        length(game.inspect(ownedPane).pose.p)>1.f&&length(game.inspect(neighborPane).pose.p)<.01f;
    step({.tool=true});
    step({.tool=true});
    const auto brokenAgainFixture=game.save()&&readSave(path,seed,final)&&final.brokenPanes==std::set<Id>{neighborPane};
    for(int i=0;i<15;++i)step({.forward=.30f});
    aim({21.16f,1.63f,15.f},{.fire=true});
    const bool malletBrokePane=brokenAgainFixture&&length(game.inspect(ownedPane).pose.p)<.01f&&
        game.progress().quest==0&&game.progress().markerRounds==3;
    const bool passed=privateKnowledge&&existingNeedPreserved&&ownerReported&&ownerNeedSaved&&paidOnce&&physicalPack&&repaired&&persisted&&
        fittedWithTool&&malletBrokePane;
    std::ofstream(folder/L"household.txt")<<"owner_isolated_knowledge="<<privateKnowledge
        <<" existing_request_preserved="<<existingNeedPreserved<<" reported_own_pane="<<ownerReported
        <<" owner_request_saved="<<ownerNeedSaved<<" paid_once="<<paidOnce<<" physical_pickup="<<physicalPack
        <<" carried_to_owner="<<stillHeld<<" repaired_only_owned_pane_once="<<repaired<<" persisted="<<persisted
        <<" glazing_tool="<<fittedWithTool<<" mallet_impact="<<malletBrokePane
        <<" passed="<<passed<<" position="<<game.position().x<<','<<game.position().z<<'\n';
    return passed?0:1;
}
int lesson(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    Sound sound;
    Session game(seed,renderer,folder/L"lesson.sav");
    game.setSound(sound);
    auto step=[&](Input input={}){game.step(input,dt);};
    for(int i=0;i<400&&!game.ready();++i){step();Sleep(1);}
    if(!game.ready())return 1;
    for(int i=0;i<140;++i)step();
    constexpr float clerkYaw=-1.44f;
    step({.lookX=clerkYaw,.use=true});
    game.draw(1,false);renderer.capture(folder/L"dialogue.bmp");
    step({.confirm=true});
    const bool accepted=game.progress().quest==1;
    step({.lookX=.476f-clerkYaw,.lookY=-.296f,.grab=true});
    const bool carrying=game.held()!=0;
    step({.lookX=clerkYaw-.476f,.lookY=.296f,.use=true});
    step({.confirm=true});
    const bool delivered=game.progress().quest==2&&game.progress().credits==3&&game.held()==0;
    step({.use=true});
    game.draw(1,false);renderer.capture(folder/L"shop.bmp");
    step({.confirm=true});
    const bool purchased=game.progress().credits==1&&game.progress().provisions==1;
    step({.click=true,.pointerX=.15f,.pointerY=.86f});
    const bool insufficient=game.progress().credits==1&&game.progress().provisions==1;
    game.draw(1,false);renderer.capture(folder/L"insufficient.bmp");
    step({.click=true,.pointerX=.15f,.pointerY=.91f});
    step({.inventory=true});
    game.draw(1,false);renderer.capture(folder/L"inventory.bmp");
    step({.back=true});
    step({.lookX=-clerkYaw});
    step({.orders=true});
    step({.confirm=true});
    const bool ordered=game.progress().orderStage==1;
    step({.back=true});
    step({.map=true});
    game.draw(1,false);renderer.capture(folder/L"map.bmp");
    step({.back=true});
    const auto order=planOrder(seed,0);
    const auto walk=[&](float x,float z,bool run=false){
        for(int tick=0;tick<420;++tick){
            const auto p=game.position();
            const auto delta=Vec3{x-p.x,0,z-p.z};
            if(length(delta)<.14f)break;
            const auto direction=unit(delta);
            step({.forward=direction.z,.side=direction.x,.run=run});
        }
    };
    const auto aimAt=[&](Vec3 position){
        const auto cam=game.camera(1);
        const auto direction=unit(position-cam.eye);
        step({.lookX=std::remainder(std::atan2(direction.x,direction.z)-std::atan2(cam.forward.x,cam.forward.z),6.2831853f),
              .lookY=std::asin(direction.y)-std::asin(cam.forward.y)});
    };
    const auto faceNorth=[&]{
        const auto cam=game.camera(1);
        step({.lookX=-std::atan2(cam.forward.x,cam.forward.z),.lookY=-std::asin(cam.forward.y)});
    };
    const auto completeDoorOrder=[&](WorkOrder doorOrder){
        const float doorX=doorOrder.blueCottage?19.6f:11.f;
        const float approach=doorOrder.blueCottage?13.45f:11.65f;
        if(doorOrder.blueCottage){walk(11.f,2.f);walk(24.f,2.f);walk(24.f,approach);}
        walk(doorX,approach);
        aimAt({doorX,1.30f,doorOrder.blueCottage?15.0f:13.5f});
        const auto door=game.hit().id;
        step({.use=true});
        for(int i=0;i<90;++i)step();
        for(int i=0;i<11;++i)step({.forward=-1});
        if(door)aimAt(game.inspect(door).pose.p);
        step({.use=true});
        for(int i=0;i<90;++i)step();
        faceNorth();
        if(doorOrder.blueCottage){walk(24.f,approach);walk(24.f,2.f);walk(11.f,2.f);}
        walk(11.f,3.5f);
    };
    if(order.action==OrderAction::DoorCycle)completeDoorOrder(order);
    for(int i=0;i<11;++i)step({.forward=-1,.run=true});
    for(int i=0;i<34;++i)step({.side=-1,.run=true});
    aimAt({6.9f,1.32f,3.75f});
    step({.equip=true});
    step({.reload=true}); // Full magazine before the first shot.
    for(int i=0;i<3;++i){
        step({.fire=true,.aim=true});
        for(int t=0;t<8;++t)step({.aim=true});
    }
    const bool practiced=game.progress().practiceHits==3;
    const bool consumed=game.progress().markerRounds==0;
    step({.reload=true});
    for(int i=0;i<25;++i)step();
    const bool reloaded=game.progress().markerRounds==3&&game.progress().markerReserve==9;
    step({.reload=true});
    const bool reloadAudio=sound.inputStats().reloads==1;
    step({.equip=true});
    faceNorth();
    walk(11.f,2.f);
    step({.orders=true});
    step({.confirm=true});
    const bool filed=game.progress().orderCount==1&&game.progress().credits==3;
    // Complete the second local order so the third regional order unlocks through normal play.
    step({.confirm=true});
    step({.back=true});
    const auto secondOrder=planOrder(seed,1);
    if(secondOrder.action==OrderAction::DoorCycle){
        completeDoorOrder(secondOrder);
    }else{
        walk(6.9f,1.8f);
        aimAt({6.9f,1.32f,3.75f});
        step({.equip=true});
        for(int i=0;i<2;++i){
            step({.fire=true,.aim=true});
            for(int t=0;t<8;++t)step({.aim=true});
        }
        step({.equip=true});
        faceNorth();
    }
    walk(11.f,2.f);
    step({.orders=true});
    step({.confirm=true});
    const bool secondFiled=game.progress().orderCount==2&&game.progress().credits==5;
    // Accept the third regional order at the North Relay Post across streamed seams.
    const auto thirdOrder=planOrder(seed,2);
    step({.confirm=true});
    const bool regionalAccepted=thirdOrder.action==OrderAction::RelayRepair&&game.progress().orderStage==1;
    step({.back=true});
    step({.map=true});
    game.draw(1,false);renderer.capture(folder/L"map-regional.bmp");
    step({.back=true});
    walk(23.8f,2.f,true);
    walk(23.8f,8.f,true);
    step({.use=true});
    const bool droveToPoiCar=game.inCar();
    for(int i=0;i<900&&game.position().z<134.f;++i){
        step({.forward=1});
        if(i%6==0)Sleep(1);
    }
    for(int i=0;i<160;++i){
        step({.jump=true});
        if(i%8==0)Sleep(1);
        if(std::abs(game.traffic().speed)<.20f&&game.poiLoaded())break;
    }
    for(int i=0;i<300&&!game.poiLoaded();++i){step();Sleep(1);}
    const bool reachedPoi=game.poiLoaded()&&game.chunkResident(regionalPoiChunk)&&!game.chunkResident(ChunkKey{});
    step({.use=true});
    faceNorth();
    const auto parkedCar=game.carPoint();
    if(game.position().x>parkedCar.x){
        walk(parkedCar.x+2.1f,parkedCar.z-2.6f,true);
        walk(parkedCar.x-2.1f,parkedCar.z-2.6f,true);
    }
    walk(15.5f,144.f,true);
    walk(10.2f,144.f,true);
    // Verify ownership blocks picking up the spare coil before fulfilling the keeper's need.
    aimAt({8.2f,1.085f,144.f});
    step({.grab=true});
    const bool ownershipBlocked=game.held()==0&&game.progress().facts.coilOwner==ItemOwner::Keeper;
    faceNorth();
    walk(10.6f,142.f);
    aimAt({9.2f,1.25f,142.f});
    step({.use=true});
    game.draw(1,false);renderer.capture(folder/L"keeper.bmp");
    step({.confirm=true});
    const bool needFulfilled=game.progress().provisions==0&&!game.progress().facts.keeperNeedsProvision&&
        game.progress().facts.coilOwner==ItemOwner::Player&&game.progress().orderStage==2;
    faceNorth();
    walk(9.9f,144.f);
    aimAt({8.2f,1.085f,144.f});
    step({.grab=true});
    const bool tookCoil=game.held()!=0;
    faceNorth();
    walk(9.9f,146.2f);
    aimAt({8.2f,1.10f,146.2f});
    step({.use=true});
    const bool repaired=game.held()==0&&game.progress().facts.relayRepaired&&
        game.progress().facts.coilOwner==ItemOwner::RelayStation&&game.progress().orderStage==3&&!game.hasLiveCoil();
    game.draw(1,false);renderer.capture(folder/L"relay-repaired.bmp");
    faceNorth();
    walk(15.5f,144.f,true);
    walk(parkedCar.x-2.1f,parkedCar.z,true);
    step({.use=true});
    const bool returnedCar=game.inCar();
    for(int i=0;i<900&&game.position().z>20.f;++i){
        step({.forward=-1});
        if(i%6==0)Sleep(1);
    }
    for(int i=0;i<180;++i){
        step({.jump=true});
        if(i%8==0)Sleep(1);
        if(std::abs(game.traffic().speed)<.20f&&game.chunkResident(ChunkKey{}))break;
    }
    for(int i=0;i<300&&!game.chunkResident(ChunkKey{});++i){step();Sleep(1);}
    const bool poiEvicted=game.chunkResident(ChunkKey{})&&!game.chunkResident(regionalPoiChunk)&&!game.poiLoaded();
    step({.use=true});
    faceNorth();
    const auto homeCar=game.carPoint();
    if(game.position().x>homeCar.x){
        walk(homeCar.x+2.1f,homeCar.z-2.6f,true);
        walk(homeCar.x-2.1f,homeCar.z-2.6f,true);
    }
    walk(23.5f,2.f,true);
    walk(11.f,2.f,true);
    step({.orders=true});
    step({.confirm=true});
    const bool regionalFiled=game.progress().orderCount==3&&game.progress().orderStage==0&&game.progress().credits==8;
    step({.back=true});
    step({.save=true});
    step({.load=true});
    const auto progress=game.progress();
    const bool saved=progress.quest==2&&progress.credits==8&&progress.provisions==0&&progress.practiceHits>=3&&
        progress.orderCount==3&&progress.orderStage==0&&progress.markerReserve==9&&
        progress.facts.relayRepaired&&!progress.facts.keeperNeedsProvision&&
        progress.facts.coilOwner==ItemOwner::RelayStation&&game.exploredCount()>=5;
    // Reload from disk in a fresh session and stream the regional POI back in to verify persistence across eviction.
    bool poiReloadedClean=false;
    {
        Session verify(seed,renderer,folder/L"lesson.sav");
        const bool loaded=verify.load();
        verify.debugSpawn(12.f,144.f);
        for(int i=0;i<400&&!verify.poiLoaded();++i){verify.stream();Sleep(1);}
        for(int i=0;i<15;++i)verify.step({},dt);
        poiReloadedClean=loaded&&verify.poiLoaded()&&verify.progress()==progress&&!verify.hasLiveCoil();
    }
    game.draw(1,false);
    renderer.capture(folder/L"lesson.bmp");
    const auto point=game.position();
    // Keep the original lesson checks above. The glass follow-up uses the same input paths as play.
    const Vec3 rightWindow{14.06f,1.8f,13.5f},leftWindow{8.43f,1.8f,13.5f};
    faceNorth();
    game.debugSpawn(rightWindow.x,11.35f);
    for(int i=0;i<12;++i)step();
    aimAt(rightWindow);
    const Id rightPane=game.hit().material==Material::Glass?game.hit().id:0;
    step({.equip=true,.reload=true});
    for(int i=0;i<25;++i)step();
    step({.fire=true});
    step({.equip=true});
    std::ofstream(folder/L"pane-ray.txt")<<"focus="<<rightPane<<" after="<<game.hit().id<<" material="<<int(game.hit().material)
        <<" feet="<<game.position().x<<","<<game.position().z<<" rounds="<<game.progress().markerRounds<<'\n';
    const bool markerBrokePane=rightPane&&game.hit().id!=rightPane&&length(game.inspect(rightPane).pose.p)<.01f;

    faceNorth();
    walk(11.f,8.45f);
    walk(9.65f,8.45f);
    aimAt({8.83f,.275f,9.68f});
    step({.grab=true});
    const Id thrownProp=game.held();
    for(int i=0;i<22;++i)step();
    faceNorth();
    walk(9.65f,10.58f);
    walk(8.2f,10.58f);
    aimAt(leftWindow);
    for(int i=0;i<30;++i)step();
    game.draw(1,false); // The rendered reticle rays past the carried prop.
    const Id leftPane=game.hit().material==Material::Glass?game.hit().id:0;
    const auto leftPanePosition=game.inspect(leftPane).pose.p;
    const bool heldUntilThrow=thrownProp&&game.held()==thrownProp;
    step({.fire=true});
    for(int i=0;i<50;++i)step();
    const bool throwBrokePane=heldUntilThrow&&game.held()==0&&leftPane&&leftPane!=rightPane&&
        length(game.inspect(leftPane).pose.p)<.01f&&game.hit().id!=leftPane;
    game.draw(1,false);
    renderer.capture(folder/L"pane-open.bmp");

    const Input buyPack{.click=true,.pointerX=.16f,.pointerY=.807f};
    const Input handOverPack{.click=true,.pointerX=.44f,.pointerY=.807f};
    const Vec3 clerk{9.10f,1.25f,3.75f};
    faceNorth();
    walk(10.9f,8.45f);
    walk(11.f,3.5f);
    aimAt(clerk);
    step({.use=true});
    if(!game.progress().steward.request)step(buyPack); // report an unwitnessed break
    step(buyPack);
    step(buyPack);
    const bool packBoughtOnce=game.progress().glassPackIssued&&
        game.progress().credits==progress.credits-Gameplay::glassPackPrice;
    step(handOverPack);
    const Id acceptedPane=game.progress().steward.request;
    const Id otherPane=acceptedPane==leftPane?rightPane:leftPane;
    const bool unheldRepairBlocked=game.progress().glassPackIssued&&length(game.inspect(leftPane).pose.p)<.01f;
    step({.back=true});
    step({.save=true});
    SaveState glassSave;
    const std::set<Id> bothBroken{leftPane,rightPane};
    const bool brokenSaved=readSave(folder/L"lesson.sav",seed,glassSave)&&glassSave.brokenPanes==bothBroken&&
        glassSave.progress.glassPackIssued;

    const auto streamAt=[&](float x,float z){
        game.debugSpawn(x,z);
        for(int i=0;i<400&&!game.ready();++i){game.stream();Sleep(1);}
    };
    streamAt(25.5f,-144.f);
    const bool cottageEvicted=!game.chunkResident(ChunkKey{});
    streamAt(11.f,3.5f);
    const auto missing=[&](const Session& session,Id id){return id&&length(session.inspect(id).pose.p)<.01f;};
    const bool panesRestreamed=cottageEvicted&&game.ready()&&missing(game,leftPane)&&missing(game,rightPane)&&
        length(game.inspect(Gameplay::glassPackId).pose.p)>1.f;
    streamAt(25.5f,-144.f);

    bool brokenRestarted=false,repairedOnce=false,repairedSaved=false;
    {
        Session verify(seed,renderer,folder/L"lesson.sav");
        const bool loaded=verify.load();
        const auto tick=[&](Input input={}){verify.step(input,dt);};
        for(int i=0;i<400&&!verify.ready();++i){tick();Sleep(1);}
        brokenRestarted=loaded&&verify.ready()&&missing(verify,leftPane)&&missing(verify,rightPane)&&
            verify.progress().glassPackIssued&&length(verify.inspect(Gameplay::glassPackId).pose.p)>1.f;
        const auto aim=[&](Vec3 target,Input input){
            const auto cam=verify.camera(1);
            const auto direction=unit(target-cam.eye);
            input.lookX=std::remainder(std::atan2(direction.x,direction.z)-std::atan2(cam.forward.x,cam.forward.z),6.2831853f);
            input.lookY=std::asin(direction.y)-std::asin(cam.forward.y);
            tick(input);
        };
        aim(verify.inspect(Gameplay::glassPackId).pose.p,{.grab=true});
        const bool heldPack=verify.held()==Gameplay::glassPackId;
        aim(clerk,{.use=true});
        tick(handOverPack);
        tick(handOverPack);
        repairedOnce=heldPack&&verify.held()==0&&!verify.progress().glassPackIssued&&
            verify.progress().credits==glassSave.progress.credits&&missing(verify,Gameplay::glassPackId)&&
            acceptedPane&&length(verify.inspect(acceptedPane).pose.p)>1.f&&missing(verify,otherPane)&&verify.progress().steward.repairs==1;
        tick({.back=true});
        tick({.save=true});
        SaveState repairedState;
        repairedSaved=readSave(folder/L"lesson.sav",seed,repairedState)&&
            repairedState.brokenPanes==std::set<Id>{otherPane}&&!repairedState.progress.glassPackIssued&&
            !repairedState.bodies.contains(Gameplay::glassPackId);
    }
    bool repairRestarted=false;
    {
        Session verify(seed,renderer,folder/L"lesson.sav");
        const bool loaded=verify.load();
        for(int i=0;i<400&&!verify.ready();++i){verify.stream();Sleep(1);}
        repairRestarted=loaded&&verify.ready()&&leftPane&&
            length(verify.inspect(acceptedPane).pose.p)>1.f&&missing(verify,otherPane)&&
            !verify.progress().glassPackIssued&&missing(verify,Gameplay::glassPackId);
    }
    std::ofstream(folder/L"lesson.txt")<<"accepted="<<accepted<<" picked_up="<<carrying<<" delivered="<<delivered
        <<" purchased="<<purchased<<" insufficient_preserved="<<insufficient<<" order_accepted="<<ordered
        <<" order_filed="<<filed<<" second_filed="<<secondFiled<<" regional_accepted="<<regionalAccepted
        <<" drove_to_poi="<<droveToPoiCar<<" reached_poi="<<reachedPoi<<" ownership_blocked="<<ownershipBlocked
        <<" need_fulfilled="<<needFulfilled<<" took_coil="<<tookCoil<<" repaired="<<repaired
        <<" returned_car="<<returnedCar<<" poi_evicted="<<poiEvicted<<" regional_filed="<<regionalFiled
        <<" poi_reloaded_clean="<<poiReloadedClean<<" practiced="<<practiced<<" consumed="<<consumed
        <<" reloaded="<<reloaded<<" reload_audio_once="<<reloadAudio<<" stage="<<progress.orderStage<<" saved="<<saved<<" explored="<<game.exploredCount()
        <<" marker_broke_pane="<<markerBrokePane<<" throw_broke_pane="<<throwBrokePane
        <<" pack_bought_once="<<packBoughtOnce<<" unheld_repair_blocked="<<unheldRepairBlocked
        <<" broken_saved="<<brokenSaved<<" panes_restreamed="<<panesRestreamed<<" broken_restarted="<<brokenRestarted
        <<" repaired_once="<<repairedOnce<<" repaired_saved="<<repairedSaved<<" repair_restarted="<<repairRestarted
        <<" x="<<point.x<<" z="<<point.z<<'\n';
    Sleep(40);
    sound.writeReferenceTrace(folder/L"mixed-events.csv");
    return accepted&&carrying&&delivered&&purchased&&insufficient&&ordered&&filed&&secondFiled&&
        regionalAccepted&&droveToPoiCar&&reachedPoi&&ownershipBlocked&&needFulfilled&&tookCoil&&
        repaired&&returnedCar&&poiEvicted&&regionalFiled&&poiReloadedClean&&practiced&&consumed&&reloaded&&reloadAudio&&saved&&
        markerBrokePane&&throwBrokePane&&packBoughtOnce&&unheldRepairBlocked&&brokenSaved&&panesRestreamed&&
        brokenRestarted&&repairedOnce&&repairedSaved&&repairRestarted?0:2;
}

int scenario(Window& window,Renderer& renderer,unsigned seed,const std::filesystem::path& folder,bool originalHandling,bool balancedHandling,float yawAssist){
    std::filesystem::create_directories(folder);
    Sound sound;
    Session game(seed,renderer,folder/L"replay.sav");
    game.setSound(sound);
    game.setOriginalHandling(originalHandling);
    game.setBalancedHandling(balancedHandling);
    game.setYawAssist(yawAssist);
    auto command=[&](Input in={}){game.step(in,dt);};
    for(int i=0;i<400&&!game.ready();++i){command();Sleep(2);}
    if(!game.ready())throw std::runtime_error("Starter chunk failed to load");
    for(int i=0;i<180;++i){command();if(i%6==0)Sleep(1);}
    std::ofstream directions(folder/L"camera-cadence.csv");
    directions<<"mode,synthetic_hz,changed_frames,max_yaw_error_rad,restore_error\n";
    bool cameraPassed=verifyLook(game,directions,"walking_camera");
    const Id prop=game.liveProp();
    auto original=game.inspect(prop);
    command({.lookY=1.1f,.grab=true}); // Empty sky gives one failed pickup.
    command({.lookY=-1.1f});
    command({.lookX=.476f,.lookY=-.296f,.grab=true});
    bool first=prop&&game.held()==prop;
    for(int i=0;i<24;++i)command();
    const float moved=length(game.inspect(prop).pose.p-original.pose.p);
    command({.grab=true});
    command({.forward=.35f,.grab=true});
    bool reacquire=game.held()==prop;
    command({.fire=true});
    const auto saved=game.inspect(prop).pose.p;
    command({.save=true});
    for(int i=0;i<30;++i)command();
    command({.load=true});
    const float restoreError=length(game.inspect(prop).pose.p-saved);
    command({.lookX=-.476f,.lookY=.296f});
    auto walk=[&](Vec3 goal){
        for(int i=0;i<420;++i){
            auto delta=goal-game.position();delta.y=0;
            if(length(delta)<.30f)break;
            delta=unit(delta);
            command({.forward=delta.z,.side=delta.x,.run=true});
            if(i%10==0){game.draw(1,false);Sleep(1);}
        }
    };
    walk({11,0,11.9f});command({.use=true});
    for(int i=0;i<100;++i)command();
    walk({11,0,15.5f});
    const bool inside=game.position().z>14.1f;
    command({.lookX=1.15f,.lookY=-.10f});
    for(int i=0;i<110;++i)game.draw(1,false);
    const auto insideProbes=renderer.stats().probes;
    renderer.capture(folder/L"interior.bmp");
    command({.lookX=-1.15f,.lookY=.10f});
    walk({13.58f,0,15.9f});
    command({.lookX=1.47f,.lookY=-.25f});
    game.draw(1,false);
    renderer.capture(folder/L"vessel.bmp");
    command({.lookX=-1.47f,.lookY=.25f});
    walk({11,0,15.9f});
    walk({11,0,2.0f});walk({24.0f,0,2.0f});walk({24.0f,0,13.45f});walk({19.6f,0,13.45f});
    command({.use=true});
    for(int i=0;i<100;++i)command();
    walk({19.6f,0,16.45f});
    const bool insideSmall=game.position().z>16.f;
    game.draw(1,false);renderer.capture(folder/L"small-cottage.bmp");
    walk({19.6f,0,13.45f});walk({24.0f,0,13.45f});walk({24.0f,0,7.0f});
    command({.use=true});
    const bool entered=game.inCar();
    cameraPassed=verifyLook(game,directions,"vehicle_camera")&&cameraPassed;
    std::ofstream handling(folder/L"handling.csv");
    handling<<"phase,tick,speed_mps,yaw_rad_s,steer_rad,com_x,com_y,com_z";
    for(int wheel=0;wheel<4;++wheel)
        handling<<",slip_"<<wheel<<",load_"<<wheel<<",lateral_"<<wheel<<",longitudinal_"<<wheel;
    handling<<'\n';
    auto traceHandling=[&](const char* phase,int frame){
        const auto s=game.traffic();
        handling<<phase<<','<<frame<<','<<s.speed<<','<<s.yawRate<<','<<s.steering
            <<','<<s.centerOfMass.x<<','<<s.centerOfMass.y<<','<<s.centerOfMass.z;
        for(const auto& t:s.tires)handling<<','<<t.slip<<','<<t.load<<','<<t.lateral<<','<<t.longitudinal;
        handling<<'\n';
    };
    std::vector<double> frames;
    std::vector<unsigned> streamed;
    bool wheels=false;
    float maxSpeed=0;
    auto start=game.position();
    for(int i=0;i<720&&window.pump();++i){
        if(i==120)renderer.measureGpu();
        auto then=Clock::now();
        const unsigned before=game.stats().loads+game.stats().unloads;
        command({.forward=1,.honk=i==50});
        wheels|=game.traffic().wheelContacts>=3;
        maxSpeed=std::max(maxSpeed,game.traffic().speed);
        game.draw(1,false);
        if(i>=120){
            frames.push_back(std::chrono::duration<double,std::milli>(Clock::now()-then).count());
            streamed.push_back(game.stats().loads+game.stats().unloads-before);
        }
        if(i%10==0)traceHandling("straight",i);
    }
    float travelled=length(game.position()-start);
    const float brakingStart=std::abs(game.traffic().speed);
    const auto startTurn=game.inspect(carId).pose.q;
    for(int i=0;i<26;++i){
        command({.forward=.30f,.side=.65f,.jump=!balancedHandling,.handbrake=balancedHandling});
        traceHandling(balancedHandling?"handbrake_turn":"turn_and_brake",i);
    }
    const auto endTurn=game.inspect(carId).pose.q;
    const float steeringDelta=1-std::abs(startTurn.x*endTurn.x+startTurn.y*endTurn.y+startTurn.z*endTurn.z+startTurn.w*endTurn.w);
    for(int i=0;i<94;++i){command({.jump=true});traceHandling("brake",i);}
    const float brakingEnd=std::abs(game.traffic().speed);
    game.draw(1,false);renderer.capture(folder/L"street.bmp");
    auto r=renderer.stats();auto m=game.stats();auto traffic=game.traffic();
    command({.use=true});
    bool exited=!game.inCar();
    auto p=game.position();
    command({.load=true});
    for(int i=0;i<300&&!game.ready();++i){game.stream();Sleep(1);}
    float returnedError=length(game.inspect(prop).pose.p-saved);
    command({.lookX=-.476f,.lookY=.296f});
    walk({11,0,-8});
    const bool crossedOnFoot=game.position().z < -7.5f;
    std::ofstream cpuSamples(folder/L"cpu-frames.csv");
    cpuSamples<<"frame,cpu_submission_ms,chunk_changes\n";
    double worstStreamFrame=0;
    for(size_t i=0;i<frames.size();++i){
        cpuSamples<<i<<','<<frames[i]<<','<<streamed[i]<<'\n';
        if(streamed[i])worstStreamFrame=std::max(worstStreamFrame,frames[i]);
    }
    std::sort(frames.begin(),frames.end());
    auto percentile=[&](double q){return frames.empty()?0.:frames[size_t(q*double(frames.size()-1))];};
    const auto tail=frames.empty()?0:std::max<size_t>(1,frames.size()/100);
    const double low=tail?1000.*tail/std::accumulate(frames.end()-tail,frames.end(),0.):0;
    auto data=renderer.gpuMilliseconds();
    std::ofstream gpuSamples(folder/L"gpu-frames.csv");
    gpuSamples<<"sample,gpu_ms\n";
    for(size_t i=0;i<data.size();++i)gpuSamples<<i<<','<<data[i]<<'\n';
    std::vector<double> gpu(data.begin(),data.end());
    std::sort(gpu.begin(),gpu.end());
    auto gpuPct=[&](double q){return gpu.empty()?0.:gpu[size_t(q*(gpu.size()-1))];};
    PROCESS_MEMORY_COUNTERS memory{};GetProcessMemoryInfo(GetCurrentProcess(),&memory,sizeof(memory));
    const auto events=sound.inputStats();
    const bool pickupAudio=events.pickups==2&&events.pickupMisses==1&&events.reloads==0;
    bool passed=pickupAudio&&cameraPassed&&crossedOnFoot&&insideProbes>0&&first&&moved>.15f&&reacquire&&inside&&insideSmall&&entered&&wheels&&travelled>40&&m.loads>25&&m.unloads>0&&m.restores==1&&restoreError<.001f&&exited&&returnedError<.001f&&brakingEnd<brakingStart&&steeringDelta>1.e-5f;
    std::wofstream(folder/L"adapter.txt")<<renderer.adapter();
    std::ofstream out(folder/L"scenario.txt");
    out<<"seed="<<seed<<" passed="<<passed<<" camera_cadence="<<cameraPassed<<" first_pick="<<first<<" reacquire="<<reacquire<<" prop_travel_m="<<moved
       <<" pickup_audio="<<events.pickups<<" missed_pickup_audio="<<events.pickupMisses<<" reload_audio="<<events.reloads
       <<" throws="<<m.throws<<" restore_error_m="<<restoreError<<" doors="<<m.doors<<" inside="<<inside<<" small_cottage="<<insideSmall
       <<" crossed_on_foot="<<crossedOnFoot<<" return_error_m="<<returnedError<<" car_entry="<<entered<<" car_exit="<<exited<<" wheel_contact="<<wheels<<" travel_m="<<travelled<<" peak_speed_mps="<<maxSpeed
       <<" loaded="<<m.loads<<" unloaded="<<m.unloads<<" peak_chunks="<<m.peakChunks<<" gpu_uploads="<<r.uploads<<" instances="<<r.instances
       <<" traffic="<<traffic.traffic<<" pedestrians="<<traffic.pedestrians<<" far_updates="<<traffic.farUpdates
       <<" interior_probes="<<insideProbes<<" probes="<<r.probes<<" light_rays="<<r.rays<<" frames="<<frames.size()<<" p50_ms="<<percentile(.50)<<" p95_ms="<<percentile(.95)<<" p99_ms="<<percentile(.99)
       <<" cpu_submission_1pct_low="<<low<<" gpu_samples="<<gpu.size()<<" gpu_p50_ms="<<gpuPct(.50)<<" gpu_p95_ms="<<gpuPct(.95)<<" gpu_p99_ms="<<gpuPct(.99)
       <<" brake_mps="<<brakingStart<<"->"<<brakingEnd<<" steering_delta="<<steeringDelta<<" worst_stream_frame_ms="<<worstStreamFrame<<" peak_working_set="<<memory.PeakWorkingSetSize<<" x="<<p.x<<" z="<<p.z<<'\n';
    return passed?0:2;
}

int worldProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    const auto save=folder/L"distance.sav";
    std::ofstream log(folder/L"world.csv");
    log<<"nominal_m,x,z,steps_m,backtrack_error_m,reload_error_m,explored,loads,unloads,resident,ok\n";
    bool passed=true;
    bool restartedOk=false;
    bool legacyChecked=false,legacyOk=false,legacyV3Checked=false,legacyV3Ok=false;
    Vec3 last{};
    unsigned explored=0;
    {
        Session game(seed,renderer,save);
        for(int distance:{1000,-1000,10000,-10000,50000,-50000}){
            const float x=std::floor(distance/32.f)*32.f-1.20f;
            const float z=std::floor(distance/96.f)*96.f+25.5f;
            game.debugSpawn(x,z);
            for(int i=0;i<500&&!game.ready();++i){game.stream();Sleep(1);}
            for(int i=0;i<80;++i){game.step({},dt);if(i<25)Sleep(1);}
            const auto start=game.position();
            for(int i=0;i<55;++i)game.step({.side=1},dt);
            const auto cross=game.position();
            for(int i=0;i<55;++i)game.step({.side=-1},dt);
            const auto back=game.position();
            const bool saved=game.save();
            for(int i=0;i<8;++i)game.step({.forward=1},dt);
            const bool loaded=game.load();
            const auto stats=game.stats();
            const float forward=length(cross-start),backError=length(back-start),loadError=length(game.position()-back);
            const bool ok=game.ready()&&saved&&loaded&&forward>3.2f&&
                chunkAt(cross)!=chunkAt(start)&&backError<.18f&&loadError<.015f;
            passed&=ok;
            last=game.position();
            explored=game.exploredCount();
            log<<distance<<','<<start.x<<','<<start.z<<','<<forward<<','<<backError<<','<<loadError
               <<','<<explored<<','<<stats.loads<<','<<stats.unloads<<','<<game.chunkCount()<<','<<ok<<'\n';
        }
        game.step({.map=true},dt);game.draw(1,false);renderer.capture(folder/L"distance-map.bmp");
    }
    {
        Session restarted(seed,renderer,save);
        const bool loaded=restarted.load();
        for(int i=0;i<500&&!restarted.ready();++i){restarted.stream();Sleep(1);}
        restartedOk=loaded&&restarted.ready()&&length(restarted.position()-last)<.015f&&restarted.exploredCount()==explored;
        passed&=restartedOk;
    }
    const auto checkLegacy=[&](const std::filesystem::path& source,const std::filesystem::path& migrated,bool& checked,bool& ok){
        if(!std::filesystem::exists(source))return;
        checked=true;
        SaveState old;
        const bool read=readSave(source,seed,old);
        if(read&&writeSave(migrated,seed,old)){
            Session game(seed,renderer,migrated);
            const bool loaded=game.load();
            for(int i=0;i<500&&!game.ready();++i){game.stream();Sleep(1);}
            ok=loaded&&game.ready()&&game.progress()==old.progress&&game.exploredCount()==old.explored.size()&&
                length(game.position()-old.feet)<.002f;
            for(const auto& [id,body]:old.bodies){
                if(chunkAt(body.motion.pose.p)==chunkAt(old.feet))
                    ok&=length(game.inspect(id).pose.p-body.motion.pose.p)<.002f;
            }
        }
        passed&=ok;
    };
    checkLegacy(folder/L"legacy.sav",folder/L"legacy-migrated.sav",legacyChecked,legacyOk);
    checkLegacy(folder/L"legacy-v3.sav",folder/L"legacy-v3-migrated.sav",legacyV3Checked,legacyV3Ok);
    std::ofstream placement(folder/L"placement.csv");
    placement<<"seed,chunk_x,chunk_z,feature,id,x,z,disposition\n";
    unsigned counts[5]{};
    unsigned orders[3]{};
    for(unsigned candidate=0;candidate<2048;++candidate){
        const auto first=planOrder(candidate,0),second=planOrder(candidate,1),third=planOrder(candidate,2);
        passed&=first.action!=second.action&&third.action==OrderAction::RelayRepair;
        ++orders[first.action==OrderAction::RangeCalibration?2:unsigned(first.blueCottage)];
        for(int z=-18;z<=18;++z)for(int x=-18;x<=18;++x)
            ++counts[static_cast<unsigned>(districtAt(candidate,{x,z}).kind)];
    }
    unsigned duplicates=0,seamErrors=0,placementErrors=0,windowsMissed=0,poiErrors=0;
    for(unsigned candidate=0;candidate<34;++candidate){
        const unsigned worldSeed=candidate<32?candidate:candidate==32?42:137;
        World world(worldSeed);
        std::map<ChunkKey,Chunk> generated;
        for(int i=0;i<350&&generated.size()<25;++i){
            auto changes=world.update({11,0,3.5f});
            for(auto& chunk:changes.added)generated.emplace(chunk.key,std::move(chunk));
            if(generated.size()!=25)Sleep(1);
        }
        if(generated.size()!=25){++windowsMissed;continue;}
        // Also stream the regional POI window around (0,4) and verify seams, IDs and spare coil placement.
        // [-2..2] x [-2..2] (25 chunks) + [-2..2] x [3..6] (20 new chunks) = 45 chunks total.
        for(int i=0;i<350&&generated.size()<45;++i){
            auto changes=world.update(regionalPoiMarker);
            for(auto& chunk:changes.added)generated.try_emplace(chunk.key,std::move(chunk));
            if(generated.size()!=45)Sleep(1);
        }
        if(generated.size()!=45||!generated.contains(regionalPoiChunk)){++windowsMissed;continue;}
        std::set<Id> ids;
        for(const auto& [key,chunk]:generated){
            if(!ids.insert(chunk.groundId).second)++duplicates;
            for(const auto& e:chunk.entities)
                if(!ids.insert(e.id).second)++duplicates;
            for(auto offset:{ChunkKey{1,0},ChunkKey{0,1}}){
                const auto adjacent=generated.find({key.x+offset.x,key.z+offset.z});
                if(adjacent==generated.end())continue;
                for(int i=0;i<=16;++i){
                    const auto a=chunk.ground.vertices[offset.x?i*17+16:272+i];
                    const auto b=adjacent->second.ground.vertices[offset.x?i*17:i];
                    if(a.x!=b.x||a.y!=b.y||a.z!=b.z)++seamErrors;
                }
            }
        }
        const auto& spawn=generated.at({});
        const Entity* shelter=nullptr;
        const Entity* lamp=nullptr;
        for(const auto& e:spawn.entities){
            if((e.id&4095)==2562)shelter=&e;
            if((e.id&4095)==2576)lamp=&e;
        }
        const bool clear=shelter&&lamp&&shelter->pose.p.x-shelter->half.x>29.85f&&
            std::abs(shelter->pose.p.z-lamp->pose.p.z)>1.50f+.42f+.18f;
        if(!clear)++placementErrors;
        if(shelter)placement<<worldSeed<<",0,0,shelter,"<<shelter->id<<','<<shelter->pose.p.x<<','<<shelter->pose.p.z<<",preferred\n";
        if(lamp)placement<<worldSeed<<",0,0,lamp,"<<lamp->id<<','<<lamp->pose.p.x<<','<<lamp->pose.p.z<<",relocated_from_shelter\n";
        const auto& poi=generated.at(regionalPoiChunk);
        const Entity* coil=nullptr;
        for(const auto& e:poi.entities)if((e.id&4095)==regionalPoiCoilSlot)coil=&e;
        const bool poiOk=coil&&coil->role==Role::Prop&&poi.roads.size()>=3;
        if(!poiOk)++poiErrors;
        if(coil)placement<<worldSeed<<",0,4,relay_coil,"<<coil->id<<','<<coil->pose.p.x<<','<<coil->pose.p.z<<",workbench\n";
    }
    passed&=duplicates==0&&seamErrors==0&&placementErrors==0&&windowsMissed==0&&poiErrors==0;
    std::ofstream summary(folder/L"world.txt");
    summary<<"passed="<<passed<<" restart_ok="<<restartedOk<<" restart_explored="<<explored<<" generated_window_seeds=34"
           <<" duplicate_ids="<<duplicates<<" seam_errors="<<seamErrors<<" placement_errors="<<placementErrors
           <<" poi_errors="<<poiErrors<<" incomplete_windows="<<windowsMissed
           <<" legacy_checked="<<legacyChecked<<" legacy_ok="<<legacyOk
           <<" legacy_v3_checked="<<legacyV3Checked<<" legacy_v3_ok="<<legacyV3Ok
           <<" first_door_porch="<<orders[0]<<" first_door_blue="<<orders[1]<<" first_range="<<orders[2]<<" district_counts=";
    for(auto count:counts)summary<<count<<' ';
    summary<<'\n';
    return passed?0:2;
}

int inputAudioProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    Sound sound;
    Session game(seed,renderer,folder/L"input-audio.sav",WorldGeneration::Regional);
    game.setSound(sound);
    const auto step=[&](Input in={}){game.step(in,dt);};
    const auto settle=[&]{
        for(int i=0;i<450&&!game.ready();++i){step();Sleep(1);}
        for(int i=0;i<60;++i)step();
    };
    const auto aim=[&](Vec3 point,Input in={}){
        const auto cam=game.camera(1);
        const auto dir=unit(point-cam.eye);
        in.lookX=std::remainder(std::atan2(dir.x,dir.z)-std::atan2(cam.forward.x,cam.forward.z),6.2831853f);
        in.lookY=std::asin(std::clamp(dir.y,-1.f,1.f))-std::asin(std::clamp(cam.forward.y,-1.f,1.f));
        step(in);
    };
    const auto walk=[&](Vec3 goal){
        for(int i=0;i<420;++i){
            const auto d=Vec3{goal.x-game.position().x,0,goal.z-game.position().z};
            if(length(d)<.14f)return true;
            const auto cam=game.camera(1);
            const auto f=unit(Vec3{cam.forward.x,0,cam.forward.z});
            const auto u=unit(d);
            step({.forward=dot(u,f),.side=dot(u,{f.z,0,-f.x})});
        }
        return false;
    };
    settle();
    const Id box=game.liveProp();
    // 1) Empty E press must NOT emit pickupMiss or pick up anything.
    aim({11.f,8.f,20.f},{.use=true});
    const auto s0=sound.inputStats();
    const bool emptyESafe=game.held()==0&&s0.pickups==0&&s0.pickupMisses==0;

    // 2) E picks up targeted prop and drops it when not targeting an interaction. Verify the direct grab path too.
    aim(game.inspect(box).pose.p,{.use=true});
    const auto s1=sound.inputStats();
    const bool ePicked=box&&game.held()==box&&s1.pickups==1&&s1.pickupMisses==0;
    aim({11.f,8.f,20.f},{.use=true});
    const bool eDropped=game.held()==0&&sound.inputStats().pickups==1&&sound.inputStats().pickupMisses==0;
    aim(game.inspect(box).pose.p,{.use=true});
    const bool againPicked=game.held()==box&&sound.inputStats().pickups==2&&sound.inputStats().pickupMisses==0;
    step({.run=true,.use=true});
    const bool shiftDropped=game.held()==0&&sound.inputStats().pickups==2&&sound.inputStats().pickupMisses==0;

    // 3) Clerk E priority + map focus suppression (zero movement or pickupMisses while map open).
    aim({9.10f,1.25f,3.75f},{.use=true});
    const bool clerkOpened=game.panelOpen();
    step({.confirm=true}); // Accept delivery task (quest=1).
    step({.back=true});
    const auto beforeMap=game.position();
    const auto missBeforeMap=sound.inputStats().pickupMisses;
    step({.map=true});
    step({.forward=1.f,.use=true,.grab=true,.fire=true});
    const bool mapSuppressed=game.panelOpen()&&length(game.position()-beforeMap)<.01f&&sound.inputStats().pickupMisses==missBeforeMap;
    step({.back=true});

    // 4) E reacquire, car cargo stow (E), cargo unload (Shift+E), E pickup beside car over car entry, LMB throw, and E enter/exit car.
    aim(game.inspect(box).pose.p,{.use=true});
    const bool eReacquired=game.held()==box&&sound.inputStats().pickups==3;
    const bool walkedToCar=walk({23.3f,0,8.0f});
    aim(game.carPoint(),{.use=true});
    const bool stowedByE=game.storedCargo()==box&&!game.held()&&!game.inCar();
    aim(game.carPoint(),{.run=true,.use=true});
    const bool unloadedByShiftE=game.storedCargo()==0&&!game.inCar();
    const auto unloadedPos=game.inspect(box).pose.p;
    // Step beside the unloaded prop while staying within carNearby (<3.2m) so E must prioritize prop over car entry.
    const bool walkedToUnloaded=walk({std::clamp(unloadedPos.x-1.2f,22.8f,24.2f),0,unloadedPos.z});
    aim(unloadedPos,{.use=true});
    const bool ePickedBesideCar=walkedToUnloaded&&game.held()==box&&!game.inCar();
    const unsigned throwsBefore=game.stats().throws;
    step({.fire=true});
    const bool lmbThrew=game.held()==0&&game.stats().throws==throwsBefore+1;
    for(int i=0;i<60;++i)step();
    const bool thrownWoodImpact=sound.inputStats().woodHits>=1;
    aim(game.carPoint(),{.use=true});
    const bool eEnteredCar=game.inCar();
    step({.use=true});
    const bool eExitedCar=!game.inCar();

    // 5) With starter box held: walk stone walkway, toggle cottage door with E while holding prop,
    //    walk back to clerk and complete delivery to unlock Marker (quest=2), then walk cottage stone floor.
    const auto boxPos=game.inspect(box).pose.p;
    game.debugSpawn(std::clamp(boxPos.x-1.2f,1.5f,24.f),std::clamp(boxPos.z,2.5f,12.f));settle();
    aim(game.inspect(box).pose.p,{.use=true});
    const bool reheldForDelivery=game.held()==box;
    walk({11.f,0,6.0f});
    const auto stoneWalkBefore=sound.inputStats().hardSteps;
    const bool walkedStone=walk({11.f,0,10.8f});
    const unsigned stoneHard=sound.inputStats().hardSteps-stoneWalkBefore;
    aim({11.f,1.30f,13.5f});
    const Id cottageDoor=game.focusedDoor();
    step({.use=true});
    for(int i=0;i<90;++i)step();
    const bool doorToggledHolding=reheldForDelivery&&cottageDoor!=0&&std::abs(game.inspectDoor(cottageDoor).angle)>.6f&&game.held()==box;
    const bool walkedDelivery=walk({11.f,0,6.0f})&&walk({9.10f,0,5.2f});
    aim({9.10f,1.25f,3.75f},{.use=true});
    if(game.panelOpen()){step({.confirm=true});step({.back=true});}
    const bool questUnlocked=reheldForDelivery&&walkedDelivery&&game.progress().quest==2;

    game.debugSpawn(11.f,12.2f);settle();
    const auto cottageFloorBefore=sound.inputStats().hardSteps;
    const bool walkedCottageFloor=walk({11.f,0,15.1f})&&walk({11.f,0,17.0f})&&walk({11.f,0,15.1f});
    const unsigned cottageFloorHard=sound.inputStats().hardSteps-cottageFloorBefore;

    // 6) Verify LMB throw does NOT fire marker or consume rounds even with marker unlocked/equipped,
    //    whereas LMB with empty hands & equipped marker DOES fire + glass break.
    game.debugSpawn(13.5f,8.1f);settle();
    step({.equip=true}); // Equip marker before picking up pallet crate.
    aim({13.5f,.965f,9.64f},{.use=true});
    const Id crate=game.held();
    const unsigned roundsBeforeThrow=game.progress().markerRounds;
    const unsigned throwsBeforeMarkerCheck=game.stats().throws;
    step({.fire=true}); // LMB throw while holding crate must not fire marker or consume rounds.
    const bool lmbThrowSafeNoMarker=crate!=0&&game.held()==0&&game.stats().throws==throwsBeforeMarkerCheck+1&&
                                    game.progress().markerRounds==roundsBeforeThrow;
    for(int i=0;i<30;++i)step();

    game.debugSpawn(6.9f,5.4f);settle();
    step({.equip=true}); // Empty hands: equip marker.
    aim({6.9f,1.32f,3.75f});
    step({.fire=true});
    const bool markerFired=game.progress().markerRounds+1==roundsBeforeThrow;
    for(int i=0;i<12;++i)step(); // Clear marker cooldown (8 ticks).
    game.debugSpawn(8.43f,11.35f);settle();
    aim({8.43f,1.70f,13.5f});
    step({.fire=true});
    for(int i=0;i<12;++i)step();
    const bool glassBroke=sound.inputStats().glassBreaks>=1;

    // 7) Actual supporting-surface footsteps & rubber sphere on wooden ramp landing (y=0.992).
    const auto pathBefore=sound.inputStats().hardSteps;
    game.debugSpawn(4.5f,44.5f);settle();
    const bool walkedPathway=walk({7.25f,0,44.5f})&&walk({7.25f,0,46.3f});
    const unsigned pathwayHard=sound.inputStats().hardSteps-pathBefore;

    const auto earthBefore=sound.inputStats().earthSteps;
    game.debugSpawn(13.0f,8.2f);settle();
    const bool walkedEarth=walk({18.5f,0,8.2f});
    const unsigned earthSteps=sound.inputStats().earthSteps-earthBefore;

    const auto woodBefore=sound.inputStats().woodSteps;
    game.debugSpawn(5.36f,6.6f);settle();
    const bool walkedWood=walk({5.36f,0,10.6f});
    const unsigned woodSteps=sound.inputStats().woodSteps-woodBefore;

    aim({5.37f,1.257f,11.20f});
    const Id rubberSphere=game.hit().id;
    const bool rubberRestOnLanding=rubberSphere!=0&&(game.inspect(rubberSphere).pose.p.y-.265f)>=.992f-.015f;
    float minRubberY=1e9f;
    if(rubberSphere){
        aim({5.37f,1.257f,11.20f},{.use=true});
        if(game.held()==rubberSphere){
            aim({5.36f,1.00f,11.03f},{.fire=true});
            for(int i=0;i<60;++i){
                step();
                const auto p=game.inspect(rubberSphere).pose.p;
                const float surf=(p.x>=4.08f&&p.x<=6.64f&&p.z>=10.25f&&p.z<=11.81f)?.992f
                    :(p.x>=3.1f&&p.x<=8.5f&&p.z>=5.2f&&p.z<=12.9f)?.012f:0.f;
                minRubberY=std::min(minRubberY,p.y-.265f-surf);
            }
        }
    }
    const bool rubberSupported=rubberRestOnLanding&&minRubberY>=-.015f;

    const auto grassBefore=sound.inputStats().grassSteps;
    game.debugSpawn(1.5f,22.0f);settle();
    const bool walkedGrass=walk({1.5f,0,15.0f});
    const unsigned grassSteps=sound.inputStats().grassSteps-grassBefore;

    const auto asphaltBefore=sound.inputStats().hardSteps;
    game.debugSpawn(25.5f,12.5f);settle();
    const bool walkedAsphalt=walk({25.5f,0,22.5f});
    const unsigned asphaltHard=sound.inputStats().hardSteps-asphaltBefore;

    // 8) Starter test-object platform collision on earth platform (y=0.012): barrel & stone sphere.
    game.debugSpawn(19.20f,7.5f);settle();
    aim({19.20f,.432f,9.0f});
    const Id barrelId=game.hit().id;
    const bool barrelRestOnEarth=barrelId!=0&&(game.inspect(barrelId).pose.p.y-.42f)>=.012f-.015f;
    const auto rollBefore=sound.inputStats().barrelRolls;
    aim({19.20f,.432f,9.0f},{.use=true});
    float minBarrelBottom=1e9f;
    if(game.held()==barrelId){
        aim({17.2f,.05f,9.0f},{.fire=true});
        for(int i=0;i<75;++i){
            step();
            const auto p=game.inspect(barrelId).pose.p;
            minBarrelBottom=std::min(minBarrelBottom,p.y-.32f);
        }
    }
    const bool barrelSupported=barrelRestOnEarth&&minBarrelBottom>=.012f-.015f;
    const unsigned barrelRolls=sound.inputStats().barrelRolls-rollBefore;

    game.debugSpawn(5.46f,4.5f);settle();
    aim({5.46f,.22f,5.87f});
    const Id stoneSphere=game.hit().id;
    const float stoneRestY=stoneSphere?game.inspect(stoneSphere).pose.p.y:0.f;
    const bool stoneRestOnEarth=stoneSphere!=0&&stoneRestY>=.012f+.15f;
    float minStoneY=1e9f;
    if(stoneSphere){
        aim({5.46f,.22f,5.87f},{.use=true});
        if(game.held()==stoneSphere){
            aim({5.46f,.15f,7.2f},{.fire=true});
            for(int i=0;i<60;++i){
                step();
                minStoneY=std::min(minStoneY,game.inspect(stoneSphere).pose.p.y);
            }
        }
    }
    const bool stoneSupported=stoneRestOnEarth&&minStoneY>=.012f+.15f;

    // 9) Denied ownership via E at North Relay coil emits pickupMiss.
    game.debugSpawn(10.0f,144.0f);settle();
    const auto missBefore=sound.inputStats().pickupMisses;
    aim({8.2f,1.085f,144.f},{.use=true});
    const bool ownershipDeniedByE=game.held()==0&&sound.inputStats().pickupMisses==missBefore+1;

    Sleep(60);
    sound.writeReferenceTrace(folder/L"mixed-events.csv");
    const auto finalStats=sound.inputStats();
    const auto mixedShots=sound.referencesMixed("marker");
    const bool passed=emptyESafe&&ePicked&&eDropped&&againPicked&&shiftDropped&&clerkOpened&&mapSuppressed&&
        eReacquired&&walkedStone&&stoneHard>=2&&doorToggledHolding&&walkedCottageFloor&&cottageFloorHard>=2&&
        walkedToCar&&stowedByE&&unloadedByShiftE&&ePickedBesideCar&&lmbThrew&&thrownWoodImpact&&
        eEnteredCar&&eExitedCar&&questUnlocked&&lmbThrowSafeNoMarker&&markerFired&&glassBroke&&
        walkedPathway&&pathwayHard>=2&&walkedEarth&&earthSteps>=2&&
        walkedWood&&woodSteps>=1&&walkedGrass&&grassSteps>=2&&walkedAsphalt&&asphaltHard>=3&&
        barrelSupported&&stoneSupported&&rubberSupported&&
        finalStats.stoneHits>=1&&finalStats.rubberHits>=1&&ownershipDeniedByE&&
        mixedShots>0;
    std::ofstream(folder/L"input-audio.txt")<<"empty_e_safe="<<emptyESafe<<" e_picked="<<ePicked
        <<" e_dropped="<<eDropped<<" e_picked_again="<<againPicked<<" shift_e_dropped="<<shiftDropped
        <<" clerk_opened="<<clerkOpened<<" map_suppressed="<<mapSuppressed
        <<" e_reacquired="<<eReacquired<<" door_toggled_holding="<<doorToggledHolding
        <<" cottage_floor_hard="<<cottageFloorHard<<" stowed_by_e="<<stowedByE
        <<" unloaded_by_shift_e="<<unloadedByShiftE<<" e_picked_beside_car="<<ePickedBesideCar
        <<" lmb_threw="<<lmbThrew<<" e_entered_car="<<eEnteredCar<<" e_exited_car="<<eExitedCar
        <<" quest_unlocked="<<questUnlocked<<" lmb_throw_no_marker="<<lmbThrowSafeNoMarker
        <<" marker_fired="<<markerFired<<" marker_mixed="<<mixedShots<<" glass_breaks="<<finalStats.glassBreaks
        <<" stone_hard="<<stoneHard<<" pathway_hard="<<pathwayHard<<" earth_steps="<<earthSteps
        <<" wood_steps="<<woodSteps<<" grass_steps="<<grassSteps<<" asphalt_hard="<<asphaltHard
        <<" barrel_supported="<<barrelSupported<<" stone_supported="<<stoneSupported
        <<" rubber_supported="<<rubberSupported
        <<" wood_hits="<<finalStats.woodHits<<" stone_hits="<<finalStats.stoneHits
        <<" rubber_hits="<<finalStats.rubberHits<<" barrel_rolls="<<barrelRolls
        <<" ownership_denied_e="<<ownershipDeniedByE<<" refs_mixed="<<sound.referencesMixed()
        <<" passed="<<passed<<'\n';
    return passed?0:1;
}
}

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR,int){
    std::filesystem::path output;
    try{
        int argc=0;
        auto raw=CommandLineToArgvW(GetCommandLineW(),&argc);
        if(!raw)throw std::runtime_error("Command line unavailable");
        std::vector<std::wstring> args(raw,raw+argc);LocalFree(raw);
        unsigned seed=42;bool extendedView=true,vsync=true,isLesson=false,originalHandling=false,balancedHandling=false,pacing=false,
            drivePacing=false,walkPacing=false,letterCrouch=false,musicProof=false,soundProof=false,worldAudit=false,
            doors=false,delivery=false,slopes=false,household=false,ridge=false,ridgeSpawn=false,regional=false,timber=false,inputAudio=false,junction=false,expansion=false,cityPacing=false,
            tradeEvidence=false,sandboxEvidence=false,queueEvidence=false,trafficEvidence=false,tourEvidence=false,officeEvidence=false,wheelEvidence=false,cabinetEvidence=false,viewmodelEvidence=false;
        float yawAssist=1.f;
        std::optional<WorldGeneration> requestedGeneration;
        for(int i=1;i<argc;++i){
            if(args[i]==L"--seed"&&i+1<argc)seed=static_cast<unsigned>(std::stoul(args[++i]));
            else if(args[i]==L"--scenario"&&i+1<argc)output=args[++i];
            else if(args[i]==L"--lesson"&&i+1<argc){isLesson=true;output=args[++i];}
            else if(args[i]==L"--door-proof"&&i+1<argc){doors=true;output=args[++i];}
            else if(args[i]==L"--delivery-proof"&&i+1<argc){delivery=true;output=args[++i];}
            else if(args[i]==L"--slope-proof"&&i+1<argc){slopes=true;output=args[++i];}
            else if(args[i]==L"--household-proof"&&i+1<argc){household=true;output=args[++i];}
            else if(args[i]==L"--timber-proof"&&i+1<argc){timber=true;output=args[++i];}
            else if(args[i]==L"--junction-proof"&&i+1<argc){junction=true;output=args[++i];}
            else if(args[i]==L"--expansion-proof"&&i+1<argc){expansion=true;output=args[++i];}
            else if(args[i]==L"--trade-proof"&&i+1<argc){tradeEvidence=true;output=args[++i];}
            else if(args[i]==L"--sandbox-proof"&&i+1<argc){sandboxEvidence=true;output=args[++i];}
            else if(args[i]==L"--queue-proof"&&i+1<argc){queueEvidence=true;output=args[++i];}
            else if(args[i]==L"--traffic-proof"&&i+1<argc){trafficEvidence=true;output=args[++i];}
            else if(args[i]==L"--wheel-proof"&&i+1<argc){wheelEvidence=true;output=args[++i];}
            else if(args[i]==L"--office-proof"&&i+1<argc){officeEvidence=true;output=args[++i];}
            else if(args[i]==L"--tour-proof"&&i+1<argc){tourEvidence=true;output=args[++i];}
            else if(args[i]==L"--cabinet-proof"&&i+1<argc){cabinetEvidence=true;output=args[++i];}
            else if(args[i]==L"--viewmodel-proof"&&i+1<argc){viewmodelEvidence=true;output=args[++i];}
            else if(args[i]==L"--city-pacing"&&i+1<argc){cityPacing=pacing=true;requestedGeneration=WorldGeneration::Network;output=args[++i];}
            else if(args[i]==L"--regional-proof"&&i+1<argc){regional=true;output=args[++i];}
            else if(args[i]==L"--ridge-proof"&&i+1<argc){ridge=true;output=args[++i];}
            else if(args[i]==L"--pacing"&&i+1<argc){pacing=true;output=args[++i];}
            else if(args[i]==L"--drive-pacing"&&i+1<argc){drivePacing=pacing=true;output=args[++i];}
            else if(args[i]==L"--walk-pacing"&&i+1<argc){walkPacing=pacing=true;output=args[++i];}
            else if(args[i]==L"--world-proof"&&i+1<argc){worldAudit=true;output=args[++i];}
            else if(args[i]==L"--music-proof"&&i+1<argc){musicProof=true;output=args[++i];}
            else if(args[i]==L"--sound-proof"&&i+1<argc){soundProof=true;output=args[++i];}
            else if(args[i]==L"--input-audio-proof"&&i+1<argc){inputAudio=true;output=args[++i];}
            else if(args[i]==L"--near-view")extendedView=false;
            else if(args[i]==L"--living")requestedGeneration=WorldGeneration::Living;
            else if(args[i]==L"--neighborhood")requestedGeneration=WorldGeneration::Neighborhood;
            else if(args[i]==L"--network-world")requestedGeneration=WorldGeneration::Network;
            else if(args[i]==L"--regional-world")requestedGeneration=WorldGeneration::Regional;
            else if(args[i]==L"--ridge-world")requestedGeneration=WorldGeneration::Ridge;
            else if(args[i]==L"--ridge-spawn")ridgeSpawn=true;
            else if(args[i]==L"--legacy-world")requestedGeneration=WorldGeneration::Legacy;
            else if(args[i]==L"--uncapped")vsync=false;
            else if(args[i]==L"--original-handling")originalHandling=true;
            else if(args[i]==L"--balanced-handling")balancedHandling=true;
            else if(args[i]==L"--yaw-assist"&&i+1<argc){
                yawAssist=std::stof(args[++i]);
                if(!std::isfinite(yawAssist)||yawAssist<0.f||yawAssist>1.f)throw std::runtime_error("--yaw-assist accepts 0 through 1");
            }
            else if(args[i]==L"--crouch-key"&&i+1<argc){
                const auto& key=args[++i];
                if(key!=L"Ctrl"&&key!=L"C")throw std::runtime_error("--crouch-key accepts Ctrl or C");
                letterCrouch=key==L"C";
            }
            else throw std::runtime_error("Unknown argument. See README.md for game and proof flags.");
        }
        if(originalHandling&&balancedHandling)throw std::runtime_error("Choose one handling profile");
        if(ridgeSpawn&&requestedGeneration&&requestedGeneration!=WorldGeneration::Ridge)
            throw std::runtime_error("--ridge-spawn requires the ridge world");
        if(ridgeSpawn&&(drivePacing||walkPacing))
            throw std::runtime_error("--ridge-spawn cannot be combined with pacing routes");
        if(musicProof)return MusicPreview::exportProof(output);
        if(soundProof)return Sound::exportProof(output);
        Window window(instance,output.empty()||pacing,output.empty()?1280:1920,output.empty()?720:1080,pacing);
        if(letterCrouch)window.setCrouchKey('C');
        Renderer renderer(window.handle());
        if(junction||expansion)return networkProof(renderer,seed,output,junction);
        if(tradeEvidence)return tradeProof(renderer,seed,output);
        if(sandboxEvidence)return sandboxProof(renderer,seed,output,requestedGeneration.value_or(WorldGeneration::Network));
        if(queueEvidence)return queueProof(renderer,seed,output);
        if(trafficEvidence)return trafficProof(renderer,seed,output);
        if(wheelEvidence)return wheelProof(renderer,seed,output);
        if(tourEvidence||officeEvidence)return circulationProof(renderer,seed,output,requestedGeneration.value_or(WorldGeneration::Living),officeEvidence);
        if(cabinetEvidence)return cabinetProof(renderer,seed,output,requestedGeneration.value_or(WorldGeneration::Network));
        if(viewmodelEvidence)return viewmodelProof(renderer,seed,output);
        if(timber)return timberProof(renderer,seed,output);
        if(regional)return regionalProof(renderer,seed,output,requestedGeneration.value_or(WorldGeneration::Regional));
        if(ridge)return ridgeProof(renderer,seed,output);
        if(doors)return doorProof(renderer,seed,output);
        if(delivery)return deliveryProof(renderer,seed,output);
        if(slopes)return slopeProof(renderer,seed,output);
        if(household)return householdProof(renderer,seed,output);
        if(worldAudit)return worldProof(renderer,seed,output);
        if(inputAudio)return inputAudioProof(renderer,seed,output);
        if(!output.empty()&&!pacing)return isLesson?lesson(renderer,seed,output):scenario(window,renderer,seed,output,originalHandling,balancedHandling,yawAssist);
        wchar_t local[32768]{};
        const auto len=GetEnvironmentVariableW(L"LOCALAPPDATA",local,32768);
        if(!len||len>=32768)throw std::runtime_error("LOCALAPPDATA unavailable");
        const auto base=std::filesystem::path(local)/L"Compressedgame";
        const auto optionsPath=base/L"options.cfg";
        auto settings=pacing?Settings{}:readSettings(optionsPath);
        if(!vsync)settings.vsync=false;
        if(!extendedView)settings.extendedView=false;
        if(originalHandling)settings.handling=HandlingProfile::Original;
        if(balancedHandling)settings.handling=HandlingProfile::Balanced;
        Sound sound;
        MusicPreview music;
        Menu menu(base);
        const unsigned firstSeed=seed;
        std::unique_ptr<Session> game;
        const auto applyGameSettings=[&](Session& session){
            session.setExtendedView(settings.extendedView);
            session.setOriginalHandling(settings.handling==HandlingProfile::Original);
            session.setBalancedHandling(settings.handling==HandlingProfile::Balanced);
        };
        const auto applySettings=[&]{
            vsync=settings.vsync;
            if(game)applyGameSettings(*game);
            window.setMouseSensitivity(settings.mouseSensitivity*.01f);
            sound.setVolume(settings.volume*.01f);
            music.setVolume(settings.volume*.01f);
        };
        applySettings();
        auto generation=requestedGeneration.value_or(ridgeSpawn?WorldGeneration::Ridge:
            pacing?WorldGeneration::Legacy:WorldGeneration::Network);
        auto makeSession=[&](bool developerSpawn=true){
            auto game=std::make_unique<Session>(seed,renderer,pacing?output/L"pacing.sav":worldSavePath(base,seed,generation),generation);
            applyGameSettings(*game);
            game->setYawAssist(yawAssist);
            game->setLetterCrouch(letterCrouch);
            game->setSound(sound);
            if(cityPacing){
                const auto region=net::getRegion(seed,0,0);
                const auto city=region->settlements[1].center;
                const auto best=std::min_element(region->edges.begin(),region->edges.end(),[&](auto a,auto b){
                    const auto rank=[&](auto e){return length((region->nodes[e.from].p+region->nodes[e.to].p)*.5f-city)
                        +(e.kind==net::RoadClass::UrbanStreet?0.f:1000.f);};
                    return rank(a)<rank(b);
                });
                const auto a=region->nodes[best->from].p,b=region->nodes[best->to].p;
                const auto dir=unit(b-a);
                game->debugSpawn(a.x,a.z);
                game->look(std::atan2(dir.x,dir.z),0);
            }
            if(ridgeSpawn&&developerSpawn){
                const auto spawn=ridgeSpawnPoint(seed);
                game->debugSpawn(spawn.x,spawn.z);
            }
            if(!pacing){game->enableAutosave();game->lockSaveGeneration();}
            return game;
        };
        bool developerSession=requestedGeneration.has_value()||ridgeSpawn;
        if(developerSession||pacing)game=makeSession();
        else window.setPanel(true);
        if(drivePacing)game->debugSpawn(24.f,7.f);
        if(walkPacing)game->debugSpawn(29.15f,4.f);
        auto then=Clock::now();
        const auto start=then;
        std::ofstream pacingLog;
        bool timing=false;
        if(pacing){
            std::filesystem::create_directories(output);
            pacingLog.open(output/L"frames.csv");
            pacingLog<<"seconds,frame_ms,present_ms,focused,stats_valid,present_id,present_refresh,sync_refresh,sync_qpc,video_bytes,chunk_changes,tick,yaw_rad,x,z,terrain_depth_m,roof_depth_m,canopy_depth_m,physical_traffic,scene_instances,shadow_instances,dynamic_instances,scene_draws,shadow_draws,chunk_install_us\n";
        }
        double accum=0;unsigned frames=0;
        bool paused=false;
        float pauseAlpha=1.f;
        UINT width=0,height=0;
        while(window.pump()){
            RECT rect{};GetClientRect(window.handle(),&rect);
            if(rect.right<=0||rect.bottom<=0){Sleep(30);then=Clock::now();continue;}
            if(width!=UINT(rect.right)||height!=UINT(rect.bottom)){
                width=UINT(rect.right);height=UINT(rect.bottom);renderer.resize(width,height);
            }
            auto now=Clock::now();
            const double interval=std::chrono::duration<double>(now-then).count();
            const double elapsed=std::chrono::duration<double>(now-start).count();then=now;
            if(game&&!paused&&!pacing&&!game->panelOpen()&&window.takeEscape()){
                paused=true;
                pauseAlpha=float(accum/dt);
                game->quietMotion();
                menu.reset();
                window.setPanel(true);
                SetWindowTextW(window.handle(),L"Compressedgame  |  Paused");
            }
            if(!game||paused){
                const auto action=menu.update(window.sample(),bool(game),settings);
                if(action==Menu::Action::Quit)return 0;
                if(action==Menu::Action::NewGame){
                    generation=WorldGeneration::Living;
                    seed=firstSeed;
                    while(worldSaveExists(worldSavePath(base,seed,generation)))++seed;
                    game=makeSession(false);
                    developerSession=false;
                    accum=0;
                }
                if(action==Menu::Action::Load){
                    const auto& slot=menu.slot();
                    SaveState state;
                    if(readSaveSlot(worldSavePath(base,slot.seed,slot.generation),slot.seed,slot.generation,state)){
                        seed=slot.seed;
                        generation=slot.generation;
                        game.reset();
                        game=makeSession(false);
                        game->restore(std::move(state));
                        developerSession=false;
                        accum=0;
                        paused=false;
                    }else menu.status("This save could not be opened.");
                }
                if(action==Menu::Action::Resume)paused=false;
                if(action==Menu::Action::Save)menu.status(game->save(false)?"World saved":"Save failed");
                if(action==Menu::Action::MainMenu){
                    game.reset();
                    paused=false;
                    menu.reset();
                    SetWindowTextW(window.handle(),L"Compressedgame");
                }
                if(action==Menu::Action::SettingsChanged){
                    applySettings();
                    menu.status(writeSettings(optionsPath,settings)?"":"Settings could not be saved.");
                }
                music.update();
                if(game&&!paused){
                    window.setPanel(false);
                    menu.reset();
                    frames=0;
                    then=Clock::now();
                }else{
                    const auto overlay=menu.overlay(bool(game),settings);
                    if(game)game->draw(pauseAlpha,vsync,&overlay);
                    else renderer.draw({}, {},false,vsync,overlay);
                }
                continue;
            }
            accum+=std::min(.10,interval);
            if(pacing&&elapsed>=30.)break;
            if(!pacing&&window.takeSeedChange()&&developerSession){
                game.reset();
                seed=seed==42?137:42;game=makeSession();
                window.takeMouseLook();
            }
            if(!pacing&&window.takeMusicPreview())music.request();
            if(window.takeAudioMute()){sound.setEnabled(!sound.enabled());music.setEnabled(sound.enabled());}
            if(const int volume=window.takeAudioVolume()){
                settings.volume=std::clamp(settings.volume+10*volume,0,100);
                sound.setVolume(settings.volume*.01f);music.setVolume(settings.volume*.01f);
                writeSettings(optionsPath,settings);
            }
            music.update();
            const auto [lookX,lookY]=window.takeMouseLook();
            game->look(pacing?(drivePacing||walkPacing||cityPacing?0.f:float(interval)*.29f):lookX,pacing?0.f:lookY);
            const auto chunkChanges=game->stats().loads+game->stats().unloads;
            while(accum>=dt){
                const Input in=cityPacing?Input{.forward=std::fmod(elapsed,12.)<6.?1.f:-1.f,.run=true}:
                    drivePacing?Input{.forward=game->inCar()?1.f:0.f,.use=!game->inCar()&&elapsed>1.}:
                    pacing?Input{.forward=elapsed>(walkPacing?2.:7.)?1.f:0.f,.run=true}:window.sample();
                game->step(in,dt);
                window.setPanel(game->panelOpen(),game->mapOpen());
                accum-=dt;
            }
            game->draw(float(accum/dt),vsync);
            if(pacing&&elapsed>=3.){
                if(!timing){renderer.measureGpu();timing=true;}
                const auto d=renderer.displaySample();
                const auto cam=game->camera(float(accum/dt));
                const auto position=game->position();
                const auto extent=renderer.stats();
                pacingLog<<elapsed<<','<<1000.*interval<<','<<renderer.presentMilliseconds()<<','
                    <<(GetForegroundWindow()==window.handle())<<','<<d.valid<<','<<d.present<<','<<d.refresh<<','
                    <<d.syncRefresh<<','<<d.syncQpc<<','<<d.localVideoBytes<<','
                    <<game->stats().loads+game->stats().unloads-chunkChanges<<','<<game->stats().ticks<<','
                    <<std::atan2(cam.forward.x,cam.forward.z)<<','<<position.x<<','<<position.z<<','
                    <<extent.terrainDepth<<','<<extent.roofDepth<<','<<extent.canopyDepth<<','<<game->traffic().physicalTraffic<<','
                    <<extent.instances<<','<<extent.shadowInstances<<','<<extent.dynamicInstances<<','
                    <<extent.sceneDraws<<','<<extent.shadowDraws<<','<<game->stats().chunkInstallUs<<'\n';
            }
            if(frames++%30==0){
                auto title=L"Compressedgame  |  Seed "+std::to_wstring(seed)+L"  |  "+std::wstring(networkWorld(generation)?L"Network":generation==WorldGeneration::Regional?L"Regional":generation==WorldGeneration::Ridge?L"Ridge":L"Legacy")+L"  |  Click to capture  |  "+game->hint();
                SetWindowTextW(window.handle(),title.c_str());
            }
        }
        if(pacing){
            LARGE_INTEGER qpcFrequency{};QueryPerformanceFrequency(&qpcFrequency);
            PROCESS_MEMORY_COUNTERS memory{};GetProcessMemoryInfo(GetCurrentProcess(),&memory,sizeof(memory));
            const auto generationStats=game->generationStats();
            std::wofstream(output/L"adapter.txt")<<renderer.adapter();
            std::ofstream(output/L"config.txt")<<"width="<<width<<" height="<<height<<" vsync="<<vsync
                <<" qpc_hz="<<qpcFrequency.QuadPart<<" peak_working_set="<<memory.PeakWorkingSetSize
                <<" driving="<<game->inCar()<<" speed_mps="<<game->traffic().speed<<" peak_chunks="<<game->stats().peakChunks
                <<" peak_bodies="<<game->stats().peakBodies
                <<" audio_thread_cpu_ms="<<sound.threadMilliseconds()<<" generated_chunks="<<generationStats.count
                <<" generated_total_us="<<generationStats.totalUs<<" generated_max_us="<<generationStats.maxUs<<'\n';
            std::ofstream gpu(output/L"gpu.csv");gpu<<"gpu_ms,shadow_ms,scene_ms\n";
            for(const auto& sample:renderer.gpuPhases())gpu<<sample.total<<','<<sample.shadow<<','<<sample.scene<<'\n';
        }
        return 0;
    }catch(const std::exception& e){
        if(output.empty())MessageBoxA(nullptr,e.what(),"Compressedgame",MB_OK|MB_ICONERROR);
        else{std::filesystem::create_directories(output);std::ofstream(output/L"error.txt")<<e.what()<<'\n';}
        return 1;
    }
}
