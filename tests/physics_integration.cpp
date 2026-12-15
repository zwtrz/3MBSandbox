#include "../game/mobility.hpp"
#include <iostream>
#include <stdexcept>

namespace {
using namespace cg;
constexpr float dt = 1.f/60.f;
void require(bool ok, const char* text) { if (!ok) throw std::runtime_error(text); }
Entity box(Id id, Role role, Vec3 pos, Vec3 half, float mass=0) {
    Entity e;
    e.id=id; e.role=role; e.pose.p=pos; e.half=half; e.mass=mass;
    return e;
}
void testPedestrian(){
    Physics physics;
    Mobility mobility;
    Chunk chunk;
    chunk.roads.push_back({{1,0,12},{30,0,12}});
    mobility.add(chunk);
    const auto torso=[&]{
        std::vector<Entity> rendered;
        mobility.append(rendered,nullptr,1.f);
        for(const auto& e:rendered)if((e.id>>56)==0xfe&&(e.id&255)==1&&e.material==Material::Fabric)
            return e.pose.p;
        require(false,"Pedestrian visual root missing");
        return Vec3{};
    };
    mobility.beforeStep(physics,{16,0,12},{},dt);
    const auto start=torso();
    const float direction=start.z>12?-1.f:1.f;
    const float poleX=start.x+2.5f*direction;
    auto pole=box(1,Role::Static,{poleX,1.4f,start.z},{.12f,1.4f,.12f});
    pole.shape=Shape::Cylinder;
    physics.add(pole);
    float offset=0;
    auto previous=start;
    for(int i=0;i<270;++i){
        mobility.beforeStep(physics,{16,0,12},{},dt);
        const auto position=torso();
        require(length(position-previous)<.35f,"Pedestrian position jumped");
        require(std::hypot(position.x-poleX,position.z-start.z)>.39f,"Pedestrian intersects a sidewalk pole");
        offset=std::max(offset,std::abs(position.z-start.z));
        previous=position;
    }
    require((previous.x-poleX)*direction>1.f&&offset>.36f,"Pedestrian failed to bypass sidewalk pole");
    std::cout<<"sidewalk_pole_bypass_m="<<offset<<'\n';
}
void testHandling(){
    for(float speed:{9.f,18.f,25.f}){
        float peak[2]{},release[2]{},brakes[2]{};
        for(int original=0;original<2;++original){
            Physics physics;
            Mobility mobility;
            physics.addTerrain(1,{{{-220,0,-220},{-220,0,220},{220,0,220},{220,0,-220}},{0,1,2,0,2,3}});
            mobility.setOriginalHandling(original!=0);
            mobility.start(physics,{0,.76f,0});
            auto simulate=[&](DriveInput drive){
                mobility.beforeStep(physics,{},drive,dt);
                physics.step(dt,{},{});
                return mobility.stats();
            };
            for(int i=0;i<120;++i)simulate({});
            auto state=physics.motion(carId);
            state.sleeping=false;state.linear={0,0,speed};physics.restore(carId,state);
            for(int i=0;i<162;++i){
                const auto s=simulate({1.f,(i/9)%2?1.f:-1.f,false});
                peak[original]=std::max(peak[original],std::abs(s.yawRate));
            }
            for(int i=0;i<60;++i)release[original]=std::abs(simulate({}).yawRate);
            const float before=length(physics.motion(carId).linear);
            for(int i=0;i<150;++i)simulate({0,0,true});
            brakes[original]=length(physics.motion(carId).linear)/std::max(.1f,before);
        }
        std::cout<<"slalom_start_mps="<<speed<<" tuned_peak_yaw_rad_s="<<peak[0]<<" original_peak_yaw_rad_s="<<peak[1]
            <<" tuned_release_yaw_rad_s="<<release[0]<<" original_release_yaw_rad_s="<<release[1]
            <<" tuned_brake_speed_ratio="<<brakes[0]<<" original_brake_speed_ratio="<<brakes[1]<<'\n';
        require(peak[0]<peak[1]&&release[0]<.1f&&brakes[0]<.45f,"Stability or braking regressed at test speed");
    }
}
void testCarryTurns() {
    for (int degrees : {90,180}) for(bool walking:{false,true}) for (int cadence : {60,120,165,240}) {
        Physics physics;
        const auto prop = box(41,Role::Prop,{0,1.62f,1.55f},
                              walking ? Vec3{.13f,.13f,.60f} : Vec3{.2f,.2f,.2f},14.f);
        physics.add(prop);
        Vec3 eye{0,1.62f,0},forward{0,0,1};
        require(physics.grab(prop.id,eye,forward),"Fast-turn fixture pickup");
        for(int i=0;i<60;++i) physics.step(dt,eye,forward);
        float maximumError=0,maximumSpeed=0;
        int droppedAt=0;
        for(int i=1;i<=90;++i){
            const float frameTime=std::floor(float(i)*cadence/60.f)/cadence;
            const float turn=degrees*.01745329252f*std::min(frameTime/.075f,1.f);
            forward={std::sin(turn),0,std::cos(turn)};
            if(walking)eye=eye+forward*(4.15f*dt);
            physics.step(dt,eye,forward);
            const auto motion=physics.motion(prop.id);
            maximumError=std::max(maximumError,length(motion.pose.p-(eye+forward*1.55f)));
            maximumSpeed=std::max(maximumSpeed,length(motion.linear));
            if(!physics.held()){droppedAt=i;break;}
        }
        std::cout<<"carry_turn_deg="<<degrees<<" cadence_hz="<<cadence
                 <<" walking="<<walking<<" max_target_error_m="<<maximumError
                 <<" max_speed_mps="<<maximumSpeed<<" drop_tick="<<droppedAt<<std::endl;
        require(!droppedAt,"Close unobstructed prop released after fast turn");
        require(maximumSpeed<9.25f,"Carry servo accelerated a prop beyond its speed cap");
    }
    Physics physics;
    const Vec3 forward{0,0,1};
    Vec3 eye{0,1.62f,0};
    physics.add(box(41,Role::Prop,{0,1.62f,1.55f},{.2f,.2f,.2f},4.f));
    physics.add(box(42,Role::Static,{0,1.60f,2.06f},{.70f,.72f,.05f}));
    require(physics.grab(41,eye,forward),"Interrupted carry pickup");
    for(int i=0;i<20;++i)physics.step(dt,eye,forward);
    eye.z=1.25f;
    for(int i=0;i<10;++i)physics.step(dt,eye,forward);
    require(physics.held()==41,"Brief obstruction released the prop");
    physics.remove(42);
    for(int i=0;i<50;++i)physics.step(dt,eye,forward);
    require(physics.held()==41&&length(physics.motion(41).pose.p-(eye+forward*1.55f))<.06f,
            "Carry did not recover after obstruction cleared");
    eye.x=-6.f;
    physics.step(dt,eye,forward);
    require(!physics.held(),"Genuine separation must release immediately");
}
void testHandbrake() {
    for(float speed:{9.f,18.f,25.f,-6.f}){
        for(bool balanced:{false,true}){
            Physics physics;
            Mobility mobility;
            physics.addTerrain(1,{{{-220,0,-220},{-220,0,220},{220,0,220},{220,0,-220}},{0,1,2,0,2,3}});
            mobility.setBalancedHandling(balanced);
            mobility.start(physics,{0,.76f,0});
            auto simulate=[&](DriveInput drive){
                mobility.beforeStep(physics,{},drive,dt);
                physics.step(dt,{},{});return mobility.stats();
            };
            for(int i=0;i<120;++i)simulate({});
            auto state=physics.motion(carId);
            state.sleeping=false;state.linear={0,0,speed};physics.restore(carId,state);
            float yaw=0,slip[4]{};
            TrafficStats last;
            for(int i=0;i<24;++i){
                last=simulate({std::copysign(.4f,speed),1.f,false,true});
                yaw=std::max(yaw,std::abs(last.yawRate));
                for(int wheel=0;wheel<4;++wheel)slip[wheel]=std::max(slip[wheel],std::abs(last.tires[wheel].slip));
            }
            const float slowed=length(physics.motion(carId).linear);
            for(int i=0;i<12;++i)simulate({0,-.6f});
            for(int i=0;i<96;++i)last=simulate({});
            const float recovery=std::abs(last.yawRate);
            const auto brakeStart=physics.motion(carId).pose.p;
            for(int i=0;i<120;++i)last=simulate({0,0,true});
            std::cout<<"handbrake_balanced="<<balanced<<" start_mps="<<speed<<" end_slide_mps="<<slowed
                     <<" yaw_peak_rad_s="<<yaw<<" recovered_yaw_rad_s="<<recovery<<" brakes_distance_m="
                     <<length(physics.motion(carId).pose.p-brakeStart)<<" final_mps="<<last.speed
                     <<" slip_wheels_rad="<<slip[0]<<','<<slip[1]<<','<<slip[2]<<','<<slip[3]<<'\n';
            if(balanced)require(slowed<std::abs(speed)&&yaw>.15f&&recovery<.15f&&std::abs(last.speed)<.35f,
                                "Balanced handbrake, recovery or service brake regressed");
        }
    }
}
void testNearbyTrafficCollision(){
    Physics physics;
    Mobility mobility;
    mobility.terrainSurface=[](float,float){return Material::Asphalt;};
    physics.addTerrain(1,{{{-90,0,-90},{-90,0,90},{90,0,90},{90,0,-90}},{0,1,2,0,2,3}});
    Chunk street;
    street.roads.push_back({{8,0,1},{8,0,27},2.6f});
    mobility.add(street);
    Vec3 focus{9.04f,.70f,17.f};
    mobility.start(physics,focus);
    physics.restore(carId,{{focus,yawRotation(3.14159265f)},{0,0,-9.f}});
    bool contact=false;
    constexpr Id trafficPrefix=0xfeull;
    for(int i=0;i<120&&!contact;++i){
        mobility.beforeStep(physics,focus,{1.f},dt);
        physics.step(dt,{},{});
        mobility.afterStep(physics);
        const auto car=physics.motion(carId);
        focus=car.pose.p;
        for(const auto& hit:physics.impacts()){
            if(hit.body==carId&&(hit.other>>56)==trafficPrefix)contact=true;
            if(hit.other==carId&&(hit.body>>56)==trafficPrefix)contact=true;
        }
    }
    require(contact&&mobility.stats().physicalTraffic==1,"Nearby traffic did not participate in a chassis collision");
    const auto bodies=physics.bodyCount();
    mobility.beforeStep(physics,{62,0,62},{},dt);
    require(!mobility.stats().physicalTraffic&&physics.bodyCount()+1==bodies,"Distant traffic retained its physics body");
}
void testSharedVehicleControls(){
    Physics trafficPhysics,playerPhysics;
    Mobility traffic,player;
    const auto surface=[](float,float){return Material::Asphalt;};
    traffic.terrainSurface=surface;player.terrainSurface=surface;
    const Mesh track{{{-90,0,-90},{-90,0,90},{90,0,90},{90,0,-90}},{0,1,2,0,2,3}};
    trafficPhysics.addTerrain(1,track);playerPhysics.addTerrain(1,track);
    Chunk street;
    street.roads.push_back({{8,0,1},{8,0,30},2.6f});
    traffic.add(street);
    const Vec3 focus{14.f,.7f,8.f};
    std::vector<TrafficVehicle> cars;
    float maxPositionDelta=0.f,maxSpeedDelta=0.f,maxTireDelta=0.f;
    for(int i=0;i<100;++i){
        traffic.beforeStep(trafficPhysics,focus,{},dt);
        traffic.trafficVehicles(cars);
        require(cars.size()==1&&cars[0].physical,"Shared-chassis test did not activate an autonomous car");
        const auto reference=cars.front();
        if(i==0){const auto matching=generateVehicleRecipe(0,reference.id);
            require(matching.mass==reference.mass&&length(matching.chassisHalf-reference.half)<.0001f,"Traffic spec mismatch");
            player.start(playerPhysics,reference.motion.pose.p,matching);playerPhysics.restore(carId,reference.motion);}
        player.beforeStep(playerPhysics,{},reference.controls,dt);
        trafficPhysics.step(dt,{},{});playerPhysics.step(dt,{},{});
        traffic.afterStep(trafficPhysics);
        const auto autonomous=trafficPhysics.motion(reference.id),manual=playerPhysics.motion(carId);
        maxPositionDelta=std::max(maxPositionDelta,length(autonomous.pose.p-manual.pose.p));
        maxSpeedDelta=std::max(maxSpeedDelta,length(autonomous.linear-manual.linear));
        for(int w=0;w<4;++w)maxTireDelta=std::max(maxTireDelta,std::abs(reference.wheels.tires[w].slip-player.stats().tires[w].slip));
    }
    std::cout<<"shared_chassis_position_delta_m="<<maxPositionDelta<<" speed_delta_mps="<<maxSpeedDelta<<" tire_slip_delta_rad="<<maxTireDelta<<'\n';
    require(maxPositionDelta<.001f&&maxSpeedDelta<.001f&&maxTireDelta<.001f,"Identical inputs produced different physics for traffic and player");
}
void testTrafficTurningHeads(){
    bool covered[7]{};
    unsigned classes=0;
    for(unsigned seed=0;seed<512&&classes<7;++seed){
        const auto kind=unsigned(generateVehicleRecipe(seed,0xfeull<<56).kind);
        if(covered[kind])continue;
        covered[kind]=true;++classes;
        Physics physics;
        Mobility traffic;
        traffic.setWorldSeed(seed);
        traffic.terrainSurface=[](float,float){return Material::Asphalt;};
        physics.addTerrain(1,{{{-50,0,-50},{-50,0,80},{70,0,80},{70,0,-50}},{0,1,2,0,2,3}});
        Chunk street;
        street.roads.push_back({{8,0,1},{8,0,30},2.6f,0.f,6.2f});
        traffic.add(street);
        std::vector<TrafficVehicle> cars;
        bool reversed=false,returned=false,negativeSpin=false,splitSpin=false;
        float maxOverrun=0;
        for(int i=0;i<1500&&!returned;++i){
            traffic.beforeStep(physics,{20.f,.7f,22.f},{},dt);
            physics.step(dt,{},{});traffic.afterStep(physics);
            traffic.trafficVehicles(cars);
            require(cars.size()==1&&cars.front().physical,"Turning driver disappeared");
            const auto& a=cars.front();
            const auto front=rotate(a.motion.pose.q,{0,0,1});
            const auto p=a.motion.pose.p;
            reversed|=dot(a.motion.linear,front)<-.35f;
            if(dot(a.motion.linear,front)<-.35f&&a.wheels.wheelContacts==4)
                negativeSpin|=a.wheels.wheelStep[2]+a.wheels.wheelStep[3]<-.01f;
            splitSpin|=std::abs(a.wheels.wheelStep[2]-a.wheels.wheelStep[3])>.003f;
            returned=a.to.z<2.f&&front.z<-.85f&&p.z<19.f&&p.x<8.f;
            const float edge=std::min(std::hypot(p.x-8.f,p.z-30.f)-6.2f,
                                      std::hypot(p.x-8.f,std::max(0.f,p.z-30.f))-2.6f);
            maxOverrun=std::max(maxOverrun,edge);
        }
        std::cout<<"head class="<<kind<<" reversed="<<reversed<<" returned="<<returned
                 <<" center_overrun="<<maxOverrun<<" end="<<cars[0].motion.pose.p.x<<","<<cars[0].motion.pose.p.z<<std::endl;
        require(negativeSpin&&splitSpin,"Missing reverse or independent wheel travel in turn");
        require(reversed&&returned&&maxOverrun<.25f,"Driver failed three-point turn");
    }
    require(classes==7,"Missing vehicle class");
}
void testTrafficRecoveryAndPromotion(){
    Physics physics;
    Mobility traffic;
    traffic.terrainSurface=[](float,float){return Material::Asphalt;};
    physics.addTerrain(1,{{{-150,0,-150},{-150,0,150},{150,0,150},{150,0,-150}},{0,1,2,0,2,3}});
    Chunk street;
    street.roads.push_back({{8,0,0},{8,0,165},2.6f});
    traffic.add(street);
    std::vector<TrafficVehicle> cars;
    Vec3 focus{18.f,.7f,25.f};
    const auto tick=[&]{
        traffic.beforeStep(physics,focus,{},dt);
        physics.step(dt,{},{});
        traffic.afterStep(physics);
        traffic.trafficVehicles(cars);
        require(cars.size()==1,"Traffic fixture lost its stable identity");
        focus=cars.front().motion.pose.p+Vec3{9.f,0,0};
    };
    for(int i=0;i<390;++i)tick();
    const Id id=cars[0].id;
    const auto route=cars[0].motion.pose.p;
    const float laneX=9.04f;
    require(std::abs(route.x-laneX)<.24f,"Traffic did not settle into its lane before the impact");
    physics.impulse(id,{3400.f,0,0});
    float offset=0.f;
    for(int i=0;i<420;++i){
        tick();
        offset=std::max(offset,std::abs(cars[0].motion.pose.p.x-laneX));
    }
    const auto recovered=cars[0].motion;
    std::cout<<"autonomous_shove_offset_m="<<offset<<" recovered_offset_m="<<std::abs(recovered.pose.p.x-laneX)
             <<" forward_m="<<recovered.pose.p.z-route.z<<'\n';
    require(offset>.25f&&std::abs(recovered.pose.p.x-laneX)<.24f&&recovered.pose.p.z>route.z+8.f,
            "Steering did not recover the moving chassis after a lateral shove");
    const auto rolling=cars[0].wheels;
    traffic.beforeStep(physics,recovered.pose.p+Vec3{65.f,0,0},{},dt);
    traffic.trafficVehicles(cars);
    require(cars[0].id==id&&!cars[0].physical&&!physics.hasBody(id)&&length(cars[0].motion.pose.p-recovered.pose.p)<.001f,
            "Demotion changed identity or chassis position");
    traffic.beforeStep(physics,recovered.pose.p+Vec3{9.f,0,0},{},dt);
    traffic.trafficVehicles(cars);
    const auto promoted=physics.motion(id);
    require(cars[0].id==id&&cars[0].physical&&length(promoted.pose.p-recovered.pose.p)<.001f&&
            length(promoted.linear-recovered.linear)<.001f&&length(promoted.angular-recovered.angular)<.001f&&
            length(rotate(promoted.pose.q,{0,0,1})-rotate(recovered.pose.q,{0,0,1}))<.001f,
            "Promotion changed chassis pose or velocity");
    for(int i=0;i<4;++i){
        const auto& wheel=cars[0].wheels;
        const float change=wheel.wheelAngle[i]-wheel.wheelStep[i]-rolling.wheelAngle[i];
        require(std::abs(std::remainder(change,6.283185307f))<.0001f,"Wheel phase reset on promotion");
    }
    constexpr Id crate=802;
    const Vec3 obstacle{laneX,.36f,promoted.pose.p.z+2.6f};
    physics.add(box(crate,Role::Prop,obstacle,{.36f,.36f,.36f},12.f));
    bool crateContact=false;
    for(int i=0;i<120;++i){
        tick();
        crateContact|=std::ranges::any_of(physics.impacts(),[&](const auto& event){
            return (event.body==id&&event.other==crate)||(event.body==crate&&event.other==id);
        });
    }
    const float moved=length(physics.motion(crate).pose.p-obstacle);
    std::cout<<"traffic_crate_contact="<<crateContact<<" traffic_crate_displacement_m="<<moved<<'\n';
    require(crateContact&&moved>.35f,"Nearby traffic passed through a movable crate");
}
void testMaterialRebound(){
    struct Drop {float first{},second{}; unsigned impacts{}, lateImpacts{};};
    const auto drop=[](float height,Material surface,Material object){
        constexpr float radius=.22f;
        Physics physics;
        auto floor=box(800,Role::Static,{0,-.1f,0},{5,.1f,5});
        floor.material=surface;
        physics.add(floor);
        auto ball=box(801,Role::Prop,{0,height+radius,0},{radius,radius,radius},2.f);
        ball.shape=Shape::Sphere;
        ball.material=object;
        physics.add(ball);
        Drop result;
        float peak=0;
        unsigned bounces=0;
        for(int i=0;i<420;++i){
            physics.step(dt,{},{});
            const auto body=physics.motion(ball.id);
            if(body.linear.y>.04f)peak=std::max(peak,body.pose.p.y-radius);
            else if(peak>0){
                if(bounces==0)result.first=peak;
                if(bounces==1)result.second=peak;
                ++bounces;
                peak=0;
            }
            for(const auto& event:physics.impacts()){
                if(event.body==ball.id&&event.other==floor.id){
                    ++result.impacts;
                    if(i>330)++result.lateImpacts;
                }
            }
        }
        return result;
    };
    for(float height:{.65f,1.5f,2.7f}){
        const auto hard=drop(height,Material::Stone,Material::Rubber);
        const auto soft=drop(height,Material::Earth,Material::Rubber);
        const auto stone=drop(height,Material::Stone,Material::Stone);
        std::cout<<"drop_m="<<height<<" rubber_hard_ratio="<<hard.first/height
                 <<" rubber_hard_second_ratio="<<hard.second/height<<" rubber_soft_ratio="<<soft.first/height
                 <<" stone_ratio="<<stone.first/height<<" impact_events="<<hard.impacts<<','<<soft.impacts<<','<<stone.impacts<<'\n';
        require(hard.first>height*.30f&&hard.first<height&&hard.second<hard.first&&
                soft.first<hard.first*.60f&&stone.first<soft.first*.75f&&
                hard.impacts&&soft.impacts&&stone.impacts&&!(hard.lateImpacts||soft.lateImpacts||stone.lateImpacts),
                "Material rebound or impact lifecycle regression");
    }
}
void testThinPavingAndSurfaces() {
    Physics physics;
    physics.addTerrain(1, {{{-30,0,-30},{-30,0,30},{30,0,30},{30,0,-30}}, {0,1,2,0,2,3}});

    constexpr float apron = .012f, stoneTop = .016f, slabHalfY = .028f;
    auto earthPad = box(900, Role::Static, {0, apron - slabHalfY, 0}, {4.5f, slabHalfY, 4.f});
    earthPad.material = Material::Earth;
    physics.add(earthPad);

    auto stonePath = box(901, Role::Static, {8.f, stoneTop - slabHalfY, 0}, {1.f, slabHalfY, 5.f});
    stonePath.material = Material::Stone;
    physics.add(stonePath);

    constexpr float landing = .992f, run = 3.40f, rampHalfThickness = .079f;
    const float rise = landing - apron;
    const float rampAngle = -std::atan2(rise, run);
    const Quat rampQuat{std::sin(rampAngle * .5f), 0, 0, std::cos(rampAngle * .5f)};
    const Vec3 rampTop{-8.f, (apron + landing) * .5f, run * .5f};
    Entity ramp{902, Role::Static, Shape::Box, Material::Wood,
                {rampTop - rotate(rampQuat, {0, rampHalfThickness, 0}), rampQuat},
                {1.28f, rampHalfThickness, std::hypot(rise, run) * .5f}};
    physics.add(ramp);

    const auto earthHit = physics.ray({0, 2.f, 0}, {0, -1, 0}, 4.f);
    const auto stoneHit = physics.ray({8.f, 2.f, 0}, {0, -1, 0}, 4.f);
    require(earthHit.id == earthPad.id && earthHit.material == Material::Earth && std::abs(earthHit.point.y - apron) < 1.e-4f,
            "Thin static earth paving slab ray mismatch");
    require(stoneHit.id == stonePath.id && stoneHit.material == Material::Stone && std::abs(stoneHit.point.y - stoneTop) < 1.e-4f,
            "Thin static stone paving slab ray mismatch");

    auto crate = box(910, Role::Prop, {-2.f, apron + .205f + .05f, 0}, {.23f, .205f, .23f}, 3.4f);
    crate.material = Material::Wood;
    physics.add(crate);

    Entity rubber{911, Role::Prop, Shape::Sphere, Material::Rubber, {{0, 1.2f + .265f, 0}}, {.265f, .265f, .265f}, {}, 1.35f};
    physics.add(rubber);

    Entity stoneBall{912, Role::Prop, Shape::Sphere, Material::Stone, {{-3.f, apron + .22f, -2.f}}, {.22f, .22f, .22f}, {}, 12.f};
    physics.add(stoneBall);
    physics.restore(stoneBall.id, {stoneBall.pose, {2.5f, 0, 0}, {0, 0, -2.5f / .22f}, false});

    const Quat barrelTipped{0, 0, std::sin(3.14159265f * .25f), std::cos(3.14159265f * .25f)};
    Entity barrel{913, Role::Prop, Shape::Cylinder, Material::Wood, {{2.5f, apron + .32f, 0.f}, barrelTipped}, {.32f, .42f, .32f}, {}, 9.f};
    physics.add(barrel);
    physics.restore(barrel.id, {barrel.pose, {0, 0, 2.2f}, {2.2f / .32f, 0, 0}, false});

    float minBallBottom = 10.f, peakBallBottom = 0.f;
    float minStoneBottom = 10.f, maxStoneBottom = -10.f;
    float minBarrelBottom = 10.f, maxBarrelBottom = -10.f;
    float barrelZ60 = 0.f;
    for (int i = 0; i < 360; ++i) {
        physics.step(dt, {}, {});
        const float ballBottom = physics.motion(rubber.id).pose.p.y - .265f;
        minBallBottom = std::min(minBallBottom, ballBottom);
        if (i > 15 && i < 180) peakBallBottom = std::max(peakBallBottom, ballBottom);
        if (i < 90) {
            const float stoneBottom = physics.motion(stoneBall.id).pose.p.y - .22f;
            minStoneBottom = std::min(minStoneBottom, stoneBottom);
            maxStoneBottom = std::max(maxStoneBottom, stoneBottom);
        }
        if (i < 60) {
            const auto bm = physics.motion(barrel.id);
            const float barrelBottom = bm.pose.p.y - .32f;
            minBarrelBottom = std::min(minBarrelBottom, barrelBottom);
            maxBarrelBottom = std::max(maxBarrelBottom, barrelBottom);
            barrelZ60 = bm.pose.p.z;
        }
    }
    const float crateBottom = physics.motion(crate.id).pose.p.y - .205f;
    const float settledBallBottom = physics.motion(rubber.id).pose.p.y - .265f;
    std::cout << "thin_paving crate_bottom=" << crateBottom << " ball_min=" << minBallBottom
              << " ball_peak=" << peakBallBottom << " ball_rest=" << settledBallBottom
              << " stone_roll_y=" << minStoneBottom << ".." << maxStoneBottom
              << " barrel_roll_y=" << minBarrelBottom << ".." << maxBarrelBottom << '\n';
    require(std::abs(crateBottom - apron) < .004f, "Wood crate sank or floated on thin paving slab");
    require(minBallBottom >= apron - .008f && peakBallBottom > apron + .15f && std::abs(settledBallBottom - apron) < .004f,
            "Rubber sphere bounce or rest mismatch on thin paving slab");
    require(minStoneBottom >= apron - .006f && maxStoneBottom <= apron + .012f && physics.motion(stoneBall.id).pose.p.x > -1.0f,
            "Stone sphere failed to roll cleanly on thin paving slab");
    require(minBarrelBottom >= apron - .007f && maxBarrelBottom <= apron + .012f && barrelZ60 > 1.2f,
            "Tipped wooden barrel failed to roll cleanly on thin paving slab");

    bool supported = false;
    std::optional<Material> mat;
    Vec3 feet = physics.movePlayer({15.f, .5f, 0}, {0, -2.f, 0}, 0, false, 0, &supported, &mat);
    require(supported && !mat.has_value() && std::abs(feet.y) < .005f, "Terrain supportMaterial must be nullopt");

    feet = {6.5f, .001f, 0};
    for (int i = 0; i < 30; ++i) {
        feet = physics.movePlayer(feet, {4.15f * dt, 0, 0}, 0, false, dt);
        feet = physics.movePlayer(feet, {0, -.05f, 0}, 0, false, 0, &supported, &mat);
    }
    require(supported && mat == Material::Stone && std::abs(feet.y - stoneTop) < .004f,
            "Stepping onto thin static stone pathway did not report Material::Stone");

    feet = physics.movePlayer({2.f, .2f, 2.f}, {0, -1.f, 0}, 0, false, 0, &supported, &mat);
    require(supported && mat == Material::Earth && std::abs(feet.y - apron) < .004f,
            "Standing on thin static earth pad did not report Material::Earth");

    feet = {-8.f, .10f, .2f};
    float fall = 0.f;
    bool grounded = false;
    const auto stepWalk = [&](Vec3 travel) {
        const bool wasGrounded = grounded;
        fall = std::max(-24.f, fall - 15.5f * dt);
        const Vec3 flat = physics.movePlayer(feet, travel, 0, false, dt);
        Vec3 next = physics.movePlayer(flat, {0, fall * dt, 0}, 0, false, 0, &grounded, &mat);
        if (!grounded && wasGrounded && fall <= 0.f && (travel.x != 0.f || travel.z != 0.f)) {
            const float snap = std::min(.14f, std::hypot(travel.x, travel.z) * 1.15f + .01f);
            bool snappedGround = false;
            std::optional<Material> snappedMat;
            const Vec3 snapped = physics.movePlayer(flat, {0, -snap, 0}, 0, false, 0, &snappedGround, &snappedMat);
            if (snappedGround) {
                next = snapped;
                grounded = true;
                mat = snappedMat;
            }
        }
        if (grounded) fall = 0.f;
        feet = next;
    };
    for (int i = 0; i < 15 && !grounded; ++i) stepWalk({0, 0, 0});
    require(grounded && mat == Material::Wood, "Initial ramp support must be Material::Wood");
    for (int i = 0; i < 40; ++i) {
        stepWalk({0, 0, 4.15f * dt});
        require(grounded && mat == Material::Wood, "Ascending wood ramp lost grounded or Material::Wood");
    }
    const float peakRampY = feet.y;
    for (int i = 0; i < 36; ++i) {
        stepWalk({0, 0, -4.15f * dt});
        require(grounded && mat == Material::Wood, "Descending wood ramp lost grounded or Material::Wood");
    }
    require(peakRampY > .75f && feet.y < peakRampY - .5f, "Ramp ascent/descent height check failed");
}
void run() {
    testThinPavingAndSurfaces();
    testMaterialRebound();
    testCarryTurns();
    Physics physics;
    physics.addTerrain(1,{{{-20,0,-20},{-20,0,20},{20,0,20},{20,0,-20}},{0,1,2,0,2,3}});
    physics.add(box(2,Role::Static,{0,1.3f,3},{5,1.3f,.07f}));
    auto crate=box(3,Role::Prop,{0,.41f,0},{.2f,.2f,.2f},1.f);
    physics.add(crate);
    Vec3 eye{0,1.65f,-1.1f}, forward{0,0,1};
    auto tick=[&] { physics.step(dt,eye,forward); };
    for (int i=0;i<180;++i) tick();
    require(physics.motion(3).sleeping,"Resting crate did not sleep");
    auto floor=physics.ray({6,2,0},{0,-1,0},4);
    require(floor.id==1 && floor.normal.y>.999f && std::abs(floor.distance-2)<.001f,"Terrain ray");
    auto grounded=physics.movePlayer({5,2,0},{0,-5,0});
    require(std::abs(grounded.y)<.005f,"Standing capsule/mesh");
    auto slide=physics.movePlayer({0,0,1},{2,-.08f,5});
    require(slide.z<2.64f && slide.z>2.58f && slide.x>1.95f && std::abs(slide.y)<.01f,"Wall slide and floor contact");
    auto aimed=unit(physics.motion(3).pose.p-eye);
    auto hit=physics.ray(eye,aimed,2.1f);
    require(hit.id==3 && physics.grab(hit.id,eye,aimed),"Stationary first pick");
    require(!physics.motion(3).sleeping,"First pick did not activate");
    int settle=0;
    for (int i=1;i<=120;++i) {
        tick();
        if (length(physics.motion(3).pose.p - (eye+forward*1.55f))>.04f) settle=i;
    }
    require(settle<36,"Free-space recenter took over 600ms");
    for (int i=0;i<60;++i) { eye.x+=2.8f*dt; tick(); }
    float walkError=length(physics.motion(3).pose.p-(eye+forward*1.55f));
    require(walkError<.035f,"Walking tracking error");
    auto moving=physics.motion(3);
    physics.release();
    require(!physics.held() && length(physics.motion(3).linear-moving.linear)<1.e-5f,"Drop lost momentum");
    hit=physics.ray(eye,forward,2);
    require(hit.id==3 && physics.grab(hit.id,eye,forward),"Walking reacquisition");
    physics.release({0,0,8});
    tick();
    require(physics.motion(3).linear.z>7.5f,"Throw velocity");
    hit=physics.ray(eye,forward,2.1f);
    require(hit.id==3 && physics.grab(hit.id,eye,forward),"Thrown crate reacquisition");
    for (int i=0;i<120;++i) {
        eye.z=std::min(2.7f,eye.z+.08f);
        tick();
        require(physics.motion(3).pose.p.z<2.77f,"Held object tunneled through wall");
    }
    auto pinned=physics.motion(3);
    require(length(pinned.linear)<.12f && pinned.pose.p.z>2.65f,"Wall hold unsettled");
    require(!physics.held(),"Persistent obstruction should release the carry");
    const auto blockedPosition=pinned.pose.p;
    for(int i=0;i<90;++i){eye.z-=.05f;tick();}
    for(int i=0;i<90;++i){eye.x+=.07f;tick();}
    auto abandoned=physics.motion(3);
    require(!physics.held()&&length(abandoned.pose.p-blockedPosition)<2.f
        &&length(abandoned.linear)<.1f,"Back away and sidestep must not pull the released crate");
    eye={blockedPosition.x,1.65f,blockedPosition.z-1.55f};
    require(physics.grab(3,eye,forward),"Local pickup after automatic release");
    physics.remove(3);
    require(!physics.held(),"Unloading held body leaked state");
    Entity door=box(4,Role::Door,{0,1.13f,-4},{.70f,1.1f,.055f},8);
    physics.add(door); physics.toggleDoor(4,{0,0,-2});
    for (int i=0;i<120;++i) tick();
    auto open=physics.motion(4);
    Vec3 hinge=open.pose.p + rotate(open.pose.q,{-.70f,0,0});
    require(std::abs(open.pose.q.y)>.45f && length(hinge-Vec3{-.7f,1.13f,-4})<.02f,"Door hinge pivot");
    physics.remove(4); physics.add(door); physics.restore(4,open);
    for (int i=0;i<120;++i) tick();
    require(std::abs(physics.motion(4).pose.q.y)>.45f,"Saved door closed on restore");
    physics.toggleDoor(4,{0,0,-2});
    for (int i=0;i<120;++i) tick();
    require(std::abs(physics.motion(4).pose.q.y)<.02f,"Door failed to close");
    // A reversal follows the leaf's current angle, not a stale destination.
    physics.toggleDoor(4,{0,0,-2});
    for(int i=0;i<12;++i)tick();
    const auto beforeReverse=physics.motion(4).pose.q.y;
    require(physics.toggleDoor(4,{0,0,-2}),"Door reversal request rejected");
    for(int i=0;i<120;++i)tick();
    require(std::abs(physics.motion(4).pose.q.y)<.03f && std::abs(beforeReverse)>.01f,
            "Rapid door reversal failed to return safely");
    require(!physics.toggleDoor(4,{-.7f,0,-4}),"Door accepted an obstructed swing");
    physics.toggleDoor(4,{0,0,-6});
    for(int i=0;i<120;++i)tick();
    require(physics.doorStatus(4).state==DoorState::Open,"Door fixture did not open");
    physics.add(box(15,Role::Prop,{.37f,.38f,-4.12f},{.25f,.38f,.25f},140.f));
    for(int i=0;i<25;++i)tick();
    physics.toggleDoor(4,{0,0,-2});
    for(int i=0;i<120;++i)tick();
    const auto jam=physics.doorStatus(4);
    require(jam.state==DoorState::Stalled&&!jam.powered&&std::abs(jam.angle)>.06f,
            "Door applied continuous torque or latched through its obstructing prop");
    physics.remove(15);
    physics.toggleDoor(4,{0,0,-2});
    for(int i=0;i<120;++i)tick();
    require(physics.doorStatus(4).state==DoorState::Open,"Door failed to reopen after prop obstruction");
    std::cout<<"door_prop_obstruction_angle="<<jam.angle<<" recovered=1\n";
    auto vehicle=box(5,Role::Vehicle,{7,2,0},{.8f,.24f,1.55f},700);
    physics.add(vehicle);
    auto wheel=physics.ray(vehicle.pose.p,{0,-1,0},4,5);
    require(wheel.id==1 && wheel.distance>1.99f,"Suspension ray did not ignore chassis");
    physics.forceAt(5,{0,20000,0},{7.7f,2,0}); physics.impulse(5,{0,0,700}); tick();
    auto v=physics.motion(5);
    require(v.linear.z>.95f && v.linear.y>.1f && std::abs(v.angular.z)>.1f,"Vehicle force or impulse");
    for (int i=0;i<3;++i) {
        auto e=box(10+i,Role::Prop,{-6.f+2*i,1.5f,1.f},{.35f,.40f,.32f},2.f);
        e.shape=i==0 ? Shape::Sphere : i==1 ? Shape::Cylinder : Shape::Cone;
        physics.add(e);
        require(physics.ray(e.pose.p+Vec3{0,2,0},{0,-1,0},3).id==e.id,"Shape ray missed");
    }
    Physics walking;
    walking.addTerrain(1,{{{-20,0,-20},{-20,0,20},{20,0,20},{20,0,-20}},{0,1,2,0,2,3}});
    walking.add(box(2,Role::Static,{-8,1.43f,0},{.70f,.11f,1.3f}));
    require(!walking.canStand({-8,0,0})&&walking.canStand({-8,0,-2}),"Overhead standing clearance");
    auto squat=walking.movePlayer({-8,0,-2},{0,0,3},0,true);
    auto standing=walking.movePlayer({-8,0,-2},{0,0,3});
    require(squat.z>.95f&&standing.z<-1.3f&&std::abs(squat.y)<.01f,"Crouch threshold and feet height");
    float pushed[3]{};
    for(int i=0;i<3;++i){
        auto prop=box(20+i,Role::Prop,{float(i*3),.40f,0},{.32f,.40f,.32f},i==2?100.f:4.f);
        if(i==1)prop.shape=Shape::Cylinder;
        walking.add(prop);
        Vec3 feet{prop.pose.p.x,0,-1.5f};
        for(int t=0;t<48;++t){
            feet=walking.movePlayer(feet,{0,0,(i==0?4.15f:7.2f)*dt},0,false,dt);
            walking.step(dt,feet,{0,0,1});
        }
        pushed[i]=walking.motion(prop.id).pose.p.z;
    }
    require(pushed[0]>.25f&&pushed[1]>.25f&&pushed[2]<.15f,"Mass-aware crate, barrel, and heavy-prop contact push");
    // Gravity sweep on a walkable incline must not convert downward motion
    // into accumulating downhill drift; horizontal walking remains supported.
    Physics slope;
    slope.addTerrain(1,{{{-10,-2,-10},{-10,2,10},{10,2,10},{10,-2,-10}},{0,1,2,0,2,3}});
    Vec3 slopeFeet{0,0,0};
    for(int i=0;i<120;++i) slopeFeet=slope.movePlayer(slopeFeet,{0,-.012f,0});
    require(std::abs(slopeFeet.x)<.03f && std::abs(slopeFeet.z)<.03f,
            "Downward gravity sweep drifted on a walkable slope");
    for(int i=0;i<3;++i){
        auto spinning=box(30+i,Role::Prop,{0,1.4f,-3.f},{.22f,.24f,.22f},2.f);
        if(i==1){spinning.shape=Shape::Vessel;spinning.half={.13f,.20f,.13f};}
        if(i==2)spinning.half={.13f,.13f,.60f};
        walking.add(spinning);
        auto pose=walking.motion(spinning.id);
        pose.angular={4,5,2};
        walking.restore(spinning.id,pose);
        const Vec3 carryEye{0,1.4f,-4.55f};
        require(walking.grab(spinning.id,carryEye,forward),"Spinning prop pickup");
        for(int t=0;t<18;++t)walking.step(dt,carryEye,forward);
        const auto carried=walking.motion(spinning.id);
        const float spin=length(carried.angular);
        require(walking.held()==spinning.id&&spin>.25f&&spin<2.4f,"Held spin should settle gradually");
        walking.release();
        require(length(walking.motion(spinning.id).angular-carried.angular)<1.e-5f,"Release should preserve spin");
        walking.remove(spinning.id);
        std::cout<<"carry_shape="<<i<<" angular_magnitude_at_300ms="<<spin<<'\n';
    }
    testPedestrian();
    testHandling();
    testHandbrake();
    testNearbyTrafficCollision();
    testSharedVehicleControls();
    testTrafficTurningHeads();
    testTrafficRecoveryAndPromotion();
    std::cout<<"settle_4cm_s="<<(settle+1)*dt<<" walk_error_m="<<walkError
        <<" wall_body_z="<<pinned.pose.p.z<<" wall_speed_m_s="<<length(pinned.linear)
        <<" push_crate_m="<<pushed[0]<<" push_barrel_m="<<pushed[1]<<" push_heavy_m="<<pushed[2]<<'\n';
}
}
int main() {
    try { run(); }
    catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}

