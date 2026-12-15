#include "mobility.hpp"
#include "character_recipe.hpp"
#include <array>
#include <limits>
namespace cg {
namespace {
constexpr float pi=3.14159265f;
float rideHeight(const VehicleRecipe& r){
    return r.suspensionRest+r.wheelRadius-r.wheelMounts[0].y-r.mass*9.81f/(4.f*r.springStiffness);
}
Quat product(Quat a,Quat b) {
    Vec3 av{a.x,a.y,a.z},bv{b.x,b.y,b.z};
    Vec3 v=av*b.w+bv*a.w+cross(av,bv);
    return {v.x,v.y,v.z,a.w*b.w-dot(av,bv)};
}
Entity piece(Pose parent,Vec3 offset,Vec3 half,Material mat,Vec3 tint,Shape shape=Shape::Box,Quat local={}) {
    Entity e{}; e.pose={parent.p+rotate(parent.q,offset),product(parent.q,local)}; e.half=half; e.material=mat; e.tint=tint; e.shape=shape; return e;
}
// Distant vehicles share their silhouette and paint with the detailed mesh.
void distantBody(std::vector<Entity>& out,Pose p,const VehicleRecipe& r,bool brake,float steering,const float* angle){
    const auto h=r.chassisHalf;
    const float front=h.z-r.hoodLength,back=-h.z+r.rearSectionLength;
    const float middle=(front+back)*.5f, depth=std::max(.24f,(front-back)*.5f);
    out.push_back(piece(p,{},h,Material::Metal,r.paint));
    out.push_back(piece(p,{0,h.y+r.cabinHeight*.5f,middle},{h.x*.86f,r.cabinHeight*.5f,depth},
                        Material::Glass,{.47f,.58f,.64f}));
    out.push_back(piece(p,{0,h.y+r.cabinHeight,middle},{h.x*r.cabinTaper,.045f,depth*.82f},Material::Metal,r.paint));
    unsigned i=0;
    for(auto hub:r.wheelMounts){
        hub.y-=rideHeight(r)+hub.y-r.wheelRadius;
        const Quat roll=product(yawRotation(i<2?steering:0.f),veh_detail::pitchQuat(angle[i]));
        out.push_back(piece(p,hub,{r.wheelRadius,r.wheelWidth,r.wheelRadius},Material::Rubber,
                            {.6f,.6f,.6f},Shape::Cylinder,product(roll,{0,0,.70710678f,.70710678f})));
        const auto spoke=rotate(roll,{std::copysign(r.wheelWidth+.01f,hub.x),r.wheelRadius*.24f,0});
        out.push_back(piece(p,hub+spoke,{.014f,.40f*r.wheelRadius,.033f},Material::Metal,r.rimTint,Shape::Box,roll));
        ++i;
    }
    if(brake)for(float sign:{-1.f,1.f})out.push_back(piece(p,{sign*h.x*.74f,.06f,-h.z},
        {.15f,.065f,.025f},Material::Plaster,{3.5f,.16f,.08f}));
}
float horizontal(Vec3 a,Vec3 b){ return std::hypot(a.x-b.x,a.z-b.z); }
Vec3 flat(Vec3 v){v.y=0;return v;}
float steerLimit(float speed,bool original){
    return original?.49f:std::lerp(.49f,.20f,std::clamp(std::abs(speed)/27.f,0.f,1.f));
}
Vec3 lateral(Vec3 dir){return {dir.z,0,-dir.x};}
unsigned mix(unsigned x){x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;return x^(x>>16);}
float roadSidewalkOffset(float halfWidth){return std::max(3.65f,halfWidth+.75f);}
float roadLaneOffset(float halfWidth){return std::min(1.17f,std::max(.55f,halfWidth*.40f));}
float tireGrip(Material surface,bool balanced){
    if(surface==Material::Earth)return balanced?.81f:.85f;
    if(!balanced)return 1.f;
    if(surface==Material::Grass)return .89f;
    if(surface==Material::Wood)return .92f;
    if(surface==Material::Stone)return .97f;
    return 1.f;
}
struct WheelContact {
    RayHit ground;
    Vec3 origin,velocity;
    float travel{},load{};
};
WheelContact sampleWheel(Physics& physics,Id vehicle,const Motion& motion,Vec3 local,Vec3 up,const VehicleRecipe& spec){
    const float rest=spec.suspensionRest,radius=spec.wheelRadius;
    const auto arm=rotate(motion.pose.q,local);
    const auto origin=motion.pose.p+arm;
    const auto ground=physics.ray(origin,up*-1.f,rest+radius,vehicle);
    if(!ground.id||dot(up,ground.normal)<.25f)return {{},origin,{},rest,0.f};
    const auto velocity=motion.linear+cross(motion.angular,arm);
    const float travel=std::clamp(ground.distance-radius,.03f,rest);
    const float load=std::clamp((rest-travel)*spec.springStiffness-dot(velocity,up)*spec.springDamping,0.f,spec.maxSuspensionLoad);
    return {ground,origin,velocity,travel,load};
}
}
void Mobility::add(const Chunk& ch){graph[ch.key]=ch.roads;}
void Mobility::remove(ChunkKey key){graph.erase(key);}
void Mobility::clearTraffic(Physics& physics){
    for(const auto& agent:agents)if(agent.physical)physics.remove(agent.id);
    agents.clear();
}
void Mobility::start(Physics& physics,Vec3 pos) {
    start(physics,pos,starterVehicleRecipe(worldSeed));
}
void Mobility::start(Physics& physics,Vec3 pos,const VehicleRecipe& recipe){
    player={};
    player.spec=recipe;
    Entity e{}; e.id=carId; e.role=Role::Vehicle; e.half=player.spec.chassisHalf;
    e.mass=player.spec.mass; e.material=Material::Metal; e.pose.p=pos; physics.add(e); started=true;

}
void Mobility::alert(Vec3 event) {
    for(auto& a:agents) if(!a.traffic && horizontal(a.p,event)<12.f){a.alarm=2.0f;a.wait=.35f;++counters.reacted;}
}
void Mobility::population(Physics& physics,Vec3 focus) {
    std::erase_if(agents,[&](const Agent& a){
        const Vec3 position=a.traffic?a.motion.pose.p:a.p;
        const float distance=horizontal(position,focus);
        if(distance<=92.f&&(a.traffic||graph.contains(chunkAt(position))))return false;
        if(a.physical)physics.remove(a.id);
        return true;
    });
    for(const auto& [key,roads]:graph) {
        if(roads.empty())continue;
        Vec3 c{(key.x+.5f)*chunkSize,0,(key.z+.5f)*chunkSize};if(horizontal(c,focus)>56.f)continue;
        const unsigned h=mix(unsigned(key.x)*73856093u ^ unsigned(key.z)*19349663u);
        for(unsigned kind=0;kind<2;++kind){
            const Id id=(0xfeull<<56)|(Id(h)<<8)|kind;
            if(std::any_of(agents.begin(),agents.end(),[&](auto& a){return a.id==id;}))continue;
            auto road=roads[(h+kind)%roads.size()];if(horizontal(road.a,road.b)<2)continue;
            Agent a{};a.id=id;a.traffic=kind==0;a.from=road.a;a.to=road.b;
            if((h+kind)&1){std::swap(a.from,a.to);std::swap(road.courtA,road.courtB);}
            if(a.traffic&&road.courtB<0.f){std::swap(a.from,a.to);std::swap(road.courtA,road.courtB);}
            if(a.traffic&&road.courtB<0.f)continue;
            a.court=road.courtB;
            a.progress=.23f+.48f*float((h>>8)%100)/100.f;
            a.laneOffset=roadLaneOffset(road.halfWidth);
            a.sidewalkOffset=roadSidewalkOffset(road.halfWidth);
            auto dir=unit(flat(a.to-a.from));a.yaw=std::atan2(dir.x,dir.z);
            a.p=a.from+(a.to-a.from)*a.progress+lateral(dir)*(a.traffic?a.laneOffset:a.sidewalkOffset);
            if(a.traffic){
                if(horizontal(a.p,focus)<3.3f||std::ranges::any_of(agents,[&](const Agent& b){
                    return b.traffic&&horizontal(a.p,b.motion.pose.p)<13.f;
                }))continue;
                a.vehicle.spec=generateVehicleRecipe(worldSeed,id);
                a.motion={{a.p+Vec3{0,rideHeight(a.vehicle.spec),0},yawRotation(a.yaw)}};
                a.previousBody=a.motion.pose;
            }
            a.previous=a.p;agents.push_back(a);
        }
    }
}
void Mobility::advance(Agent& a,Physics& physics,float dt) {
    a.age+=dt; a.alarm=std::max(0.f,a.alarm-dt);
    a.walkSpeed=0.f;
    if(a.wait>0){a.wait-=dt;return;}
    auto delta=a.to-a.from;float len=length(delta);if(len<.1f)return;
    if(!a.traffic){
        // Route points can be far away at junctions: sweep every movement.
        auto dir=unit(delta);auto side=lateral(dir);
        const float speed=a.alarm>0?2.7f:1.25f;
        const float step=speed*dt;
        const float along=std::clamp(dot(a.p-a.from,dir),0.f,len);
        if(along>=a.bypassUntil)a.bypassSide=0;
        if(a.bypassSide==0&&len-along>.30f){
            const float probe=std::min(.70f,len-along);
            if(dot(physics.movePlayer(a.p,dir*probe)-a.p,dir)<probe-.12f){
                float best=.05f;
                for(float sign:{a.sidewalkSide,-a.sidewalkSide}){
                    auto offset=side*(sign*.66f);
                    auto start=physics.movePlayer(a.p,offset);
                    if(dot(start-a.p,offset)<.25f)continue;
                    const float clear=dot(physics.movePlayer(start,dir*probe)-start,dir);
                    if(clear>best+.05f){best=clear;a.bypassSide=sign;}
                }
                if(a.bypassSide!=0)a.bypassUntil=along+probe+1.f;
            }
        }
        const auto target=a.from+dir*std::min(len,along+.55f)+side*(a.sidewalkSide*a.sidewalkOffset+a.bypassSide*.70f);
        auto wish=target-a.p;wish.y=0;
        // Check both directions before stepping off the kerb. Once committed
        // keep crossing instead of freezing in the centre of the junction.
        if(std::abs(dot(a.p-a.from,side))>=a.sidewalkOffset-.35f&&
           std::abs(dot(wish,side))>.32f){
            const auto conflict=[&](const Motion& car){
                if(std::abs(car.pose.p.y-a.p.y)>2.f)return false;
                const auto v=flat(car.linear),toWalk=flat(a.p+unit(wish)*1.45f-car.pose.p);
                const float t=std::clamp(dot(v,toWalk)/std::max(.01f,dot(v,v)),0.f,1.7f);
                return length(toWalk-v*t)<2.4f&&length(v)>.8f;
            };
            if((started&&physics.hasBody(carId)&&conflict(physics.motion(carId)))||
                std::ranges::any_of(agents,[&](const Agent& b){return b.physical&&conflict(b.motion);})){
                a.wait=.25f;return;
            }
        }
        if(length(wish)>step)wish=unit(wish)*step;
        Vec3 moved=physics.movePlayer(a.p,wish);
        auto actual=moved-a.p;actual.y=0;
        // Probe alternatives only on obstruction, in a stable per-agent order.
        if(length(wish)>.001f && dot(actual,unit(wish))<length(wish)*.7f){
            const float sign=(mix(unsigned(a.id>>8)+a.choices)&1)?1.f:-1.f;
            for(float s:{sign,-sign}){
                auto attempt=unit(dir*.65f+side*s)*step;
                auto candidate=physics.movePlayer(a.p,attempt);
                auto travel=candidate-a.p;travel.y=0;
                if(dot(travel,dir)>dot(actual,dir)+.001f){moved=candidate;actual=travel;}
            }
        }
        a.p=std::abs(delta.y)>.01f?physics.movePlayer(moved,{0,-.21f,0}):moved;
        a.walkDistance+=length(actual);
        a.walkSpeed=length(actual)/std::max(dt,.001f);
        const float forward=dot(actual,dir);
        a.progress=std::clamp(dot(a.p-a.from,dir)/len,0.f,1.f);
        if(forward<step*.25f)a.blocked+=dt;else a.blocked=std::max(0.f,a.blocked-dt);
        if(length(actual)>.001f)a.yaw=std::atan2(actual.x,actual.z);
        if(a.blocked>=2.f){
            std::swap(a.from,a.to);a.progress=1.f-a.progress;
            a.sidewalkSide=-a.sidewalkSide;a.bypassSide=0;a.bypassUntil=0;
            a.blocked=0;a.wait=.45f;++a.choices;
            return;
        }
        if(a.progress>=.999f){
            std::array<std::pair<Vec3,float>,12> options{};unsigned count=0;
            for(const auto& [key,roads]:graph)for(const auto& r:roads){
                Vec3 next{};
                if(horizontal(r.a,a.to)<.12f)next=r.b;
                else if(horizontal(r.b,a.to)<.12f)next=r.a;
                else continue;
                if(horizontal(next,a.from)>.2f && count<options.size())options[count++]={next,r.halfWidth};
            }
            const auto chosen=count?options[mix(unsigned(a.id>>8)+a.choices)%count]:std::pair{a.from,2.6f};
            a.from=a.to;a.to=chosen.first;a.sidewalkOffset=roadSidewalkOffset(chosen.second);a.progress=0;++a.choices;
            const auto nextSide=lateral(unit(a.to-a.from));
            a.sidewalkSide=dot(a.p-a.from,nextSide)<0?-1.f:1.f;
            a.bypassSide=0;a.bypassUntil=0;
            // Pause only on the pavement, never while crossing another lane.
            bool pavement=true;
            for(const auto& [key,roads]:graph)for(const auto& r:roads){
                const auto line=flat(r.b-r.a);
                const float t=std::clamp(dot(a.p-r.a,line)/std::max(.01f,dot(line,line)),0.f,1.f);
                if(horizontal(a.p,r.a+line*t)<r.halfWidth+.25f)pavement=false;
            }
            a.wait=pavement?1.4f+float(a.choices%3):0.f;a.blocked=0;
        }
        return;
    }
}

RoadSegment Mobility::followingRoad(Agent& a) const{
    unsigned exits=0;
    float straightest=-1.f;
    std::optional<RoadSegment> best;
    float score=-10.f;
    const auto incoming=unit(flat(a.to-a.from));
    const auto key=chunkAt(a.to);
    for(int z=-1;z<=1;++z)for(int x=-1;x<=1;++x){
        const auto nearby=graph.find({key.x+x,key.z+z});
        if(nearby==graph.end())continue;
        for(const auto& road:nearby->second){
            Vec3 end;
            if(horizontal(road.a,a.to)<.12f)end=road.b;
            else if(horizontal(road.b,a.to)<.12f)end=road.a;
            else continue;
            const float court=horizontal(road.a,a.to)<.12f?road.courtB:road.courtA;
            if(horizontal(end,a.from)<.12f||horizontal(end,a.to)<.1f)continue;
            ++exits; // A parking approach still has crossing traffic.
            if(court<0.f)continue;
            const auto direction=unit(flat(end-a.to));
            straightest=std::max(straightest,dot(incoming,direction));
            const auto bearing=static_cast<unsigned>((std::atan2(direction.x,direction.z)+pi)*1024.f);
            // A tight hairpin must fit both the steering circle and body.
            const float cosine=std::clamp(dot(incoming,direction),-1.f,1.f);
            const float radius=a.vehicle.spec.wheelbase/std::tan(steerLimit(0.f,originalHandling));
            const float cut=radius*(std::sqrt(2.f/std::max(.01f,1.f+cosine))-1.f);
            if(cosine<-.35f&&cut+a.vehicle.spec.chassisHalf.x>road.halfWidth+a.laneOffset/.4f)continue;
            if(a.avoidExit&&horizontal(*a.avoidExit,end)<.2f)continue;
            const float preference=dot(incoming,direction)*.8f+float(mix(unsigned(a.id>>8)^a.choices^bearing)&255u)/640.f;
            if(preference>score){score=preference;best=RoadSegment{a.to,end,road.halfWidth,0.f,court};}
        }
    }
    // An oblique approach needs more setback to clear the through lane.
    a.stopDistance=exits>1?(straightest>.35f&&straightest<.93f?8.f:5.6f):0.f;
    return best.value_or(RoadSegment{a.to,a.from,a.laneOffset/.4f});
}

DriveInput Mobility::driver(Agent& a,const Physics& physics,Vec3 playerPosition,float dt){
    const auto& motion=a.motion;
    const auto heading=unit(flat(rotate(motion.pose.q,{0,0,1})));
    const auto right=lateral(heading);
    const auto position=motion.pose.p;
    const float speed=dot(motion.linear,heading);
    if(rotate(motion.pose.q,{0,1,0}).y<.46f)return {0,0,true};

    auto roadDirection=unit(flat(a.to-a.from));
    float roadLength=horizontal(a.to,a.from);
    float along=dot(position-a.from,roadDirection);
    // A missing continuation often means the next chunk is still streaming.
    if(!a.next||(physicalTrafficEnabled&&horizontal(a.next->b,a.from)<.25f))
        a.next=followingRoad(a);
    auto outgoing=unit(flat(a.next->b-a.next->a));
    // The inside lane meets the exit before the centreline node.
    const float turnIn=physicalTrafficEnabled?std::max(0.f,dot(outgoing,lateral(roadDirection)))*a.laneOffset:0.f;
    if(along>roadLength-.65f-turnIn&&speed>.35f&&
       (physicalTrafficEnabled?dot(outgoing,roadDirection)>-.95f:horizontal(position,a.to)<3.5f)){
        // A segment advances from the chassis position. An impact can delay progress.
        a.court=a.next->courtB;a.from=a.next->a;a.to=a.next->b;a.laneOffset=roadLaneOffset(a.next->halfWidth);
        a.avoidExit.reset();a.rerouteWait=0.f;
        a.stopTime=0;a.released=false;++a.choices;
        roadDirection=unit(flat(a.to-a.from));roadLength=horizontal(a.to,a.from);
        along=dot(position-a.from,roadDirection);
        a.next=followingRoad(a);outgoing=unit(flat(a.next->b-a.next->a));
    }
    a.progress=std::clamp(along/std::max(.1f,roadLength),0.f,1.f);
    const float remaining=std::max(0.f,roadLength-along);

    float limit=100.f;a.blocker=0;
    bool yielding=false;
    float obstacle=100.f;
    bool noseBlocked=false,displaced=false;
    float meetingOffset=0.f;
    // Stop at the end of the resident graph instead of committing to a U-turn.
    if(physicalTrafficEnabled&&dot(outgoing,roadDirection)<-.95f){
        limit=a.court>0.f?std::sqrt(3.f+3.8f*std::max(0.f,remaining-4.f)):
                           std::sqrt(4.f*std::max(0.f,remaining-2.f));
        outgoing=roadDirection;
    }
    if(a.physical){
        // Keep a bumper gap plus time headway. A clear ray has no speed limit.
        auto follow=[&](float gap,float leader){
            leader=std::max(0.f,leader);
            float room=std::max(0.f,gap-1.65f);
            float safe=std::min(std::sqrt(leader*leader+4.6f*room),
                                std::max(0.f,leader+1.25f*(room-.85f*leader)));
            if(safe<limit){limit=safe;yielding=true;}
        };
        const auto sight=rotate(motion.pose.q,{0,0,1});
        const auto half=a.vehicle.spec.chassisHalf;
        // A ray following the current nose can point into a stopped car
        // in the other lane partway through a bend. Only creep past if both
        // oriented bodies fit side by side on the exit, including overhangs.
        const auto clearOpposite=[&](const Motion& body,Vec3 other){
            if(a.stopDistance>0.f||along<0.f||a.turnPhase||length(body.linear)>.35f)return false;
            const auto otherFront=rotate(body.pose.q,{0,0,1});
            const auto side=lateral(roadDirection);
            if(dot(otherFront,roadDirection)>-.91f||dot(heading,roadDirection)<.90f||
               dot(heading,side)>-.04f)return false;
            const float separation=dot(position-body.pose.p,side);
            return separation>half.x+other.x+std::abs(dot(side,otherFront))*other.z+
                   std::abs(dot(side,heading))*half.z+.12f;
        };
        const float edge=half.x-.12f;
        for(float offset:{-edge,0.f,edge}){
            const auto hit=physics.ray(position+right*offset+sight*.75f,sight,14.f,a.id);
            if(!hit.id||hit.normal.y>.70f)continue;
            a.blocker=hit.id;
            if(hit.id==carId||(hit.id>>56)==0xfe){
                const float gap=hit.distance-(half.z-.75f);
                const auto body=physics.motion(hit.id);
                const auto other=std::ranges::find_if(agents,[&](const Agent& b){return b.physical&&b.id==hit.id;});
                if(gap>.35f&&other!=agents.end()&&clearOpposite(body,other->vehicle.spec.chassisHalf))
                    limit=std::min(limit,1.45f);
                else follow(gap,dot(body.linear,heading));
            }
            else obstacle=std::min(obstacle,hit.distance-(half.z-.75f));
        }
        // Use the full chassis envelope even when a crest hides the other car.
        auto vehicle=[&](const Motion& body,Id id,Vec3 other){
            const auto d=body.pose.p-position;
            const float ahead=dot(d,heading);
            // Two stopped cars can interlock after a side impact. Only one
            // backs out. A stopped leader travelling our way is a queue.
            const auto otherFront=rotate(body.pose.q,{0,0,1});
            // Give a stopped opposing nose room before the inside corner
            // overlaps it. Keep both the ray brake and the body checks active.
            const auto side=lateral(roadDirection);
            const float separation=-dot(d,side);
            // Keep the stop position fixed when approaching an all-way stop.
            if(a.stopDistance==0.f&&along>=0.f&&ahead>0.f&&ahead<11.f&&std::abs(d.y)<1.4f&&
               dot(heading,roadDirection)>.88f&&dot(otherFront,roadDirection)<-.75f&&
               separation>half.x&&separation<half.x+other.x+.95f&&
               length(body.linear)<1.2f&&a.laneOffset>1.f){
                const float reach=other.x+std::abs(dot(side,otherFront))*other.z;
                meetingOffset=std::max(meetingOffset,std::clamp(
                    dot(body.pose.p-a.from,side)+reach+half.x+.35f-a.laneOffset,0.f,.62f));
            }
            // The stopping gap can exceed the old 4.35 m contact threshold.
            // A shove can also rotate a car onto the perpendicular approach
            // beyond its own lane. Yield to the driver still on course.
            const float lane=dot(position-a.from,lateral(roadDirection));
            const bool offRoute=lane<-.2f||
                (lane>a.laneOffset+2.f*half.x&&dot(heading,roadDirection)<.55f);
            if(ahead>0.f&&ahead<half.z+other.z+2.f&&std::abs(d.y)<1.4f&&
               std::abs(dot(d,right))<half.x+other.x+.1f&&dot(otherFront,heading)<-.65f&&
               length(body.linear)<.5f&&offRoute)
                displaced=noseBlocked=true;
            if(ahead>0.f&&length(d)<4.35f&&std::abs(dot(d,right))<1.85f&&
               dot(otherFront,heading)<.3f&&length(body.linear)<.45f&&
               (id==carId||a.id>id||dot(d,otherFront)>-.5f))noseBlocked=true;
            if(ahead>.5f&&ahead<16.f&&std::abs(d.y)<1.6f&&std::abs(dot(d,right))<half.x+other.x+.12f){
                if(id!=carId&&clearOpposite(body,other))limit=std::min(limit,1.45f);
                else follow(ahead-half.z-other.z,dot(body.linear,heading));
            }
        };
        for(const auto& b:agents)if(b.physical&&b.id!=a.id)vehicle(b.motion,b.id,b.vehicle.spec.chassisHalf);
        bool onFoot=true;
        if(started&&physics.hasBody(carId)){
            const auto car=physics.motion(carId);
            vehicle(car,carId,player.spec.chassisHalf);
            onFoot=horizontal(playerPosition,car.pose.p)>1.f;
        }
        auto d=playerPosition-position;
        if(onFoot&&
           std::abs(d.y)<1.2f&&std::abs(dot(d,right))<1.18f&&dot(d,heading)>.25f)
            follow(dot(d,heading)-1.7f,0.f);

        // All-way stop. The oldest stopped approach goes first. Keep the
        // crossing occupied until the rear of the departing car is clear.
        if(a.stopDistance>0.f&&!a.released&&remaining<15.f){
            const float line=remaining-a.stopDistance;
            if(line<.55f&&std::abs(speed)<.28f)a.stopTime+=dt;
            bool busy=horizontal(playerPosition,a.to)<4.35f;
            // Do not pull across a moving player who will be in the box
            // before we can clear it. A stopped approach cannot reserve it.
            if(!onFoot){
                const auto car=physics.motion(carId);
                const auto v=flat(car.linear);
                const float t=dot(flat(a.to-car.pose.p),v)/std::max(.01f,dot(v,v));
                const auto crossing=unit(v);
                if(t>0.f&&t<1.8f&&dot(v,v)>4.f&&std::abs(dot(crossing,roadDirection))<.85f&&
                   horizontal(car.pose.p+v*t,a.to)<3.2f)busy=true;
            }
            for(const auto& b:agents)if(b.physical&&b.id!=a.id){
                const float distance=horizontal(b.motion.pose.p,a.to);
                if(distance<4.4f){busy=true;break;}
                if(horizontal(b.to,a.to)<.25f&&distance<9.f&&
                   ((b.released&&distance<6.f)||(!b.released&&(b.stopTime>a.stopTime||(b.stopTime==a.stopTime&&b.id<a.id)))))busy=true;
            }
            if(remaining<4.4f||(a.stopTime>=1.65f&&!busy))a.released=true;
            else{
                const float room=std::max(0.f,line);
                limit=std::min(limit,std::min(std::sqrt(4.8f*room),1.65f*room));
                yielding=true;
            }
        }
        limit=std::min(limit,std::sqrt(4.6f*std::max(0.f,obstacle-1.1f)));
    }
    // Three-point turn on a surveyed head only. The heading, not a timer,
    // decides when to take the return lane. Probe the swept end in reverse.
    if(a.court>0.f&&physicalTrafficEnabled&&(remaining<3.65f||a.turnPhase)){
        const float alignment=dot(heading,roadDirection);
        if(!a.turnPhase)a.turnPhase=1;
        a.turnElapsed+=dt;
        if(a.turnPhase==1&&(alignment<.53f||a.turnElapsed>4.f)){
            a.turnPhase=2;a.turnElapsed=0.f;
        }
        const auto half=a.vehicle.spec.chassisHalf;
        if(a.turnPhase==2){
            bool clear=true;
            if(a.physical)for(float x:{.1f-half.x,0.f,half.x-.1f}){
                const auto rear=physics.ray(position-heading*.7f+right*x,heading*-1.f,half.z+.65f,a.id);
                if(rear.id&&rear.normal.y<.7f)clear=false;
            }
            if(alignment<-.54f||a.turnElapsed>3.6f||!clear){
                a.turnPhase=3;a.turnElapsed=0.f;
            }else if(speed>.18f)return {0.f,1.f,true};
            else return {speed>-1.65f?-.36f:0.f,1.f,speed<-2.f};
        }
        if(alignment<-.88f){
            std::swap(a.from,a.to);a.court=0.f;a.turnPhase=0;a.turnElapsed=0.f;
            a.next.reset();a.avoidExit.reset();a.stopTime=0;a.released=false;++a.choices;
            return {0.f,0.f,true};
        }
        if(a.turnPhase==3&&a.turnElapsed>3.5f){a.turnPhase=1;a.turnElapsed=0.f;}
        const float target=std::min(1.95f,limit);
        return {std::clamp((target-speed)*.38f,0.f,.5f),-1.f,target<.2f||speed>target+.2f||speed<-.25f};
    }
    if(!yielding&&obstacle<5.f&&remaining<9.f&&std::abs(speed)<.35f&&a.physical){
        a.rerouteWait+=dt;
        if(a.rerouteWait>4.f){
            a.avoidExit=a.next->b;
            const auto detour=followingRoad(a);
            if(horizontal(detour.b,a.from)>.25f)a.next=detour;
            else a.avoidExit.reset();
            a.rerouteWait=0.f;
        }
    }else a.rerouteWait=0.f;
    const float preview=std::clamp(2.9f+std::abs(speed)*.65f,3.1f,9.f);
    const auto lanePoint=a.from+roadDirection*std::clamp(along,0.f,roadLength)+lateral(roadDirection)*a.laneOffset;
    const auto nextLane=lateral(outgoing)*roadLaneOffset(a.next->halfWidth);
    auto target=lanePoint+roadDirection*std::min(preview,remaining);
    const float toCorner=std::max(0.f,remaining-turnIn);
    if(toCorner<preview){
        const auto exit=a.to+outgoing*std::min(preview-toCorner,horizontal(a.next->a,a.next->b)*.8f)+nextLane;
        const float blend=std::clamp((preview-toCorner)/2.5f,0.f,1.f);
        target=target+(exit-target)*blend;
    }
    target=target+lateral(roadDirection)*meetingOffset;
    auto aim=flat(target-position);
    if(length(aim)<.6f)aim=roadDirection;
    const float localX=dot(aim,right);
    const float localZ=dot(aim,heading);
    const float steeringAngle=localZ>0.f?std::atan2(2.f*a.vehicle.spec.wheelbase*localX,dot(aim,aim)):std::copysign(.49f,localX);
    const float steer=std::clamp(steeringAngle/steerLimit(speed,originalHandling),-1.f,1.f);
    const float bend=std::clamp(1.f-dot(roadDirection,outgoing),0.f,2.f);
    float targetSpeed=std::min(7.2f, std::sqrt(2.8f/std::max(.045f,std::abs(std::tan(steeringAngle))/a.vehicle.spec.wheelbase)));
    targetSpeed=std::min(targetSpeed,std::sqrt(std::max(2.5f,28.f-13.f*bend)+2.1f*remaining));
    if(localZ<0.f)targetSpeed=std::min(targetSpeed,2.1f);
    if(a.physical&&terrainSurface&&terrainSurface(position.x,position.z)==Material::Earth)
        targetSpeed=std::min(targetSpeed,5.5f);

    a.limit=limit;
    targetSpeed=std::min(targetSpeed,limit);
    if(a.physical&&a.reverseTime>0.f){
        a.reverseTime-=dt;
        const auto half=a.vehicle.spec.chassisHalf;
        for(float offset:{.1f-half.x,0.f,half.x-.1f}){
            const auto rear=physics.ray(position-heading*.85f+right*offset,heading*-1.f,half.z+1.f,a.id);
            if(rear.id&&rear.normal.y<.7f){a.reverseTime=0.f;return {0.f,0.f,true};}
        }
        return {speed>-2.4f?-.38f:0.f,a.reverseSteer,speed<-2.8f};
    }
    if(a.physical&&std::abs(speed)<.55f&&((!yielding&&obstacle<1.7f)||noseBlocked)){
        a.blocked+=dt;
        if(a.blocked>1.25f){
            a.reverseTime=displaced?1.7f:noseBlocked?1.15f:1.7f;a.blocked=0.f;
            const auto sideClear=[&](float sign){
                const auto hit=physics.ray(position+right*(sign*.45f),unit(heading+right*(sign*.65f)),4.f,a.id);
                return hit.id?hit.distance:4.f;
            };
            a.reverseSteer=displaced?std::clamp(-steer,-.85f,.85f):sideClear(1.f)>sideClear(-1.f)?-.7f:.7f;
        }
    }else a.blocked=std::max(0.f,a.blocked-dt*2.f);
    if(a.physical&&(speed>targetSpeed+.32f||targetSpeed<.22f)){
        // Match the grade force to the available drive force at rest.
        const float grade=rotate(motion.pose.q,{0,0,1}).y;
        // Let the grade hold act along the chassis on a hill. A steered
        // wheel under sustained drive torque can rotate a stationary queue.
        const bool holdHill=std::abs(grade)>.025f&&std::abs(speed)<.1f&&targetSpeed<.22f;
        const float hold=grade*a.vehicle.spec.mass*9.81f/a.vehicle.spec.engineForce;
        return {targetSpeed<.22f?std::clamp(hold,-.22f,.22f):0.f,holdHill?0.f:steer,true};
    }
    return {std::clamp((targetSpeed-speed)*.29f,0.f,.72f),steer,speed>targetSpeed+.6f||targetSpeed<.15f};
}

void Mobility::driveTraffic(Agent& a,Physics& physics,Vec3 prediction,float dt){
    const float distance=horizontal(a.motion.pose.p,focusPoint);
    const float predictedDistance=horizontal(a.motion.pose.p,prediction);
    const bool near=distance<37.f||predictedDistance<33.f;
    if(a.physical&&distance>58.f&&predictedDistance>54.f&&std::abs(a.motion.linear.y)<.6f){
        physics.remove(a.id);
        a.physical=false;a.accrued=0.f;a.poseStep=0.f;a.reverseTime=0.f;
        a.previousBody=a.motion.pose;
    }
    if(!a.physical&&physicalTrafficEnabled&&near&&(distance<22.f||tick%3==1)&&distance>2.5f){
        const auto ground=physics.ray(a.motion.pose.p,{0,-1,0},1.35f);
        const auto chassisHalf=a.vehicle.spec.chassisHalf;
        if(ground.id&&ground.normal.y>.62f&&ground.distance>.32f&&
           physics.clearBox(a.motion.pose,chassisHalf+Vec3{.14f,.02f,.18f})){
            physics.add({a.id,Role::Vehicle,Shape::Box,Material::Metal,a.motion.pose,chassisHalf,{1,1,1},a.vehicle.spec.mass});
            physics.restore(a.id,a.motion);
            if(a.poseStep>0){
                const float left=1.f-std::clamp(a.accrued/a.poseStep,0.f,1.f);
                for(int i=0;i<4;++i)a.vehicle.stats.wheelAngle[i]-=left*a.vehicle.stats.wheelStep[i];
            }
            a.physical=true;a.previousBody=a.motion.pose;
        }
    }
    if(a.physical){
        ++counters.physicalTraffic;++counters.nearUpdates;
        // The same tire forces run after either a driver command or player input.
        a.controls=driver(a,physics,focusPoint,dt);
        driveVehicle(physics,a.id,a.motion,a.controls,a.vehicle,dt);
        if(a.controls.brake)++counters.waiting;
        return;
    }

    // A distant snapshot carries the full pose and linear/angular velocity.
    // It advances at a low rate and is reused verbatim when the body enters Jolt.
    a.accrued+=dt;
    if(a.accrued<.125f)return;
    const float elapsed=a.accrued;a.accrued=0.f;a.poseStep=elapsed;
    a.previousBody=a.motion.pose;
    a.controls=driver(a,physics,focusPoint,elapsed);
    const auto front=rotate(a.motion.pose.q,{0,0,1});
    float speed=dot(a.motion.linear,front);
    if(a.turnPhase||speed<0.f){
        const float change=a.controls.brake?-std::clamp(speed/elapsed,-5.f,5.f):
            a.controls.throttle*3.5f-.2f*speed;
        speed=std::clamp(speed+change*elapsed,-2.f,7.4f);
    }else speed=std::clamp(speed+(a.controls.brake?-5.f:a.controls.throttle*3.5f-.24f)*elapsed,0.f,7.4f);
    const float angle=a.controls.steer*steerLimit(speed,originalHandling);
    const float yawRate=speed*std::tan(angle)/a.vehicle.spec.wheelbase;
    a.vehicle.beginFrame();
    a.vehicle.stats.steering=angle;
    for(unsigned i=0;i<4;++i){
        const auto mount=a.vehicle.spec.wheelMounts[i];
        const float steer=i<2?angle:0.f;
        a.vehicle.roll(i,(speed-yawRate*mount.x)*std::cos(steer)+yawRate*mount.z*std::sin(steer),elapsed);
    }
    const float yaw=std::atan2(front.x,front.z)+yawRate*elapsed;
    const float grade=std::clamp((a.to.y-a.from.y)/std::max(.1f,horizontal(a.from,a.to)),-.24f,.24f);
    const auto direction=rotate(yawRotation(yaw),{0,0,1});
    const float roadway=std::lerp(a.from.y,a.to.y,a.progress)+rideHeight(a.vehicle.spec);
    const float climb=grade*speed+std::clamp((roadway-a.motion.pose.p.y)*.95f,-1.2f,1.2f);
    const Vec3 delta{direction.x*speed,climb,direction.z*speed};
    const float pitch=-std::atan(grade)*.5f;
    const auto orientation=product(yawRotation(yaw),{std::sin(pitch),0,0,std::cos(pitch)});
    const auto pose=blend(a.motion.pose,{a.motion.pose.p+delta*elapsed,orientation},.65f);
    a.motion.pose={a.motion.pose.p+delta*elapsed,pose.q};
    a.motion.linear=delta;a.motion.angular={0,yawRate,0};
    ++counters.farUpdates;
}

void Mobility::beforeStep(Physics& physics,Vec3 focus,DriveInput drive,float dt){
    fixedDt=dt;focusPoint=focus;
    ++tick;if(tick%15==1)population(physics,focus);
    counters.traffic=counters.pedestrians=counters.waiting=counters.physicalTraffic=0;
    const bool carPresent=started&&physics.hasBody(carId);
    const auto motion=carPresent?physics.motion(carId):Motion{};
    auto prediction=focus;
    const bool driving=carPresent&&horizontal(focus,motion.pose.p)<1.f;
    if(driving)prediction=focus+flat(motion.linear)*1.05f;
    for(auto& a:agents){
        if(a.traffic){++counters.traffic;driveTraffic(a,physics,prediction,dt);continue;}
        ++counters.pedestrians;
        const bool near=horizontal(a.p,focus)<27.f;
        a.accrued+=dt;
        if(a.accrued+1e-6f>=(near?1.f/20:.25f)){
            a.previous=a.previous+(a.p-a.previous)*(a.poseStep>0?std::min(1.f,a.accrued/a.poseStep):1.f);
            a.poseStep=a.accrued;
            advance(a,physics,a.accrued);a.accrued=0;near?++counters.nearUpdates:++counters.farUpdates;
        }
        if(a.wait>0)++counters.waiting;
    }
    if(carPresent)driveVehicle(physics,carId,motion,drive,player,dt);
    static_cast<VehicleStats&>(counters)=player.stats;
}

void Mobility::driveVehicle(Physics& physics,Id id,const Motion& m,DriveInput drive,VehicleState& state,float dt){
    const auto& spec=state.spec;
    auto& stats=state.stats;
    auto& steering=stats.steering;
    state.beginFrame();
    auto& wheelTravel=state.wheelTravel;
    stats.wheelContacts=0;
    auto up=rotate(m.pose.q,{0,1,0});auto front=rotate(m.pose.q,{0,0,1});
    stats.speed=dot(m.linear,front);
    stats.yawRate=dot(m.angular,up);
    stats.centerOfMass=m.pose.p; // Symmetric box chassis has its COM at its shape origin.
    std::fill_n(stats.tires,4,TireStats{});
    const bool balanced=balancedHandling&&!originalHandling;
    const bool handbrake=balanced&&drive.handbrake;
    if(m.sleeping && std::abs(drive.throttle)<.001f)return;
    const float limit=steerLimit(stats.speed,originalHandling);
    steering+=std::clamp(drive.steer*limit-steering,-spec.steerRate*dt,spec.steerRate*dt);
    for(int i=0;i<4;++i){
        const auto wheel=sampleWheel(physics,id,m,spec.wheelMounts[i],up,spec);
        const auto& hit=wheel.ground;
        wheelTravel[i]=wheel.travel;
        if(!hit.id)continue;
        ++stats.wheelContacts;
        const float load=wheel.load;
        auto aim=rotate(m.pose.q,rotate(yawRotation(i<2?steering:0),{0,0,1}));
        auto side=unit(cross(hit.normal,aim));auto along=unit(cross(side,hit.normal));
        const float forwardSpeed=dot(wheel.velocity,along), sideSpeed=dot(wheel.velocity,side);
        const auto surface=terrainSurface && (hit.id&4095)==1 ? terrainSurface(hit.point.x,hit.point.z) : hit.material;
        // The solver supplies wheel-centre velocity rather than axle RPM.
        // Integrate the signed rolling component only. Lateral slip does not roll a tire.
        const bool wheelBrake=drive.brake||(handbrake&&i>=2);
        // Locked tires may slide slightly under the damped brake on grades.
        state.roll(i,wheelBrake&&std::abs(forwardSpeed)<.12f?0.f:forwardSpeed,dt);
        const float surfaceGrip=terrainSurface?tireGrip(surface,balanced):1.f;
        const float slip=std::atan2(sideSpeed,std::max(2.f,std::abs(forwardSpeed)));
        float lateralForce=std::clamp(-sideSpeed*spec.corneringStiffness,-load*.96f,load*.96f);
        const float rolling=forwardSpeed*(wheelBrake?spec.brakeDamping:spec.rollingDrag);
        const float share=i<2?spec.frontDriveShare:1.f-spec.frontDriveShare;
        float traction=drive.throttle*(spec.engineForce*share*.5f)-rolling;
        if(std::abs(stats.speed)>spec.maxSpeed && traction*stats.speed>0)traction=0;
        traction=std::clamp(traction,-load,load);
        if(!originalHandling&&load>0){
            const float excess=std::max(0.f,std::abs(slip)-.15f);
            const float grip=surfaceGrip*(1.f-.12f*excess/(excess+.30f))*(handbrake&&i>=2?.55f:1.f);
            lateralForce=std::clamp(-sideSpeed*spec.tunedCorneringStiffness,-load*.96f*grip,load*.96f*grip);
            const float lateralDemand=lateralForce/(load*.96f);
            const float insideEllipse=std::sqrt(std::max(0.f,grip*grip-lateralDemand*lateralDemand));
            const float driveLimit=load*std::max(insideEllipse,wheelBrake?.72f*grip:0.f);
            traction=std::clamp(traction,-driveLimit,driveLimit);
            if(wheelBrake){
                const float brakeDemand=traction/load;
                const float lateralLimit=load*.96f*std::sqrt(std::max(0.f,grip*grip-brakeDemand*brakeDemand));
                lateralForce=std::clamp(lateralForce,-lateralLimit,lateralLimit);
            }
        }
        stats.tires[i]={slip,load,lateralForce,traction,surface};
        physics.forceAt(id,hit.normal*load+side*lateralForce+along*traction,wheel.origin);
    }
    if(!originalHandling&&stats.wheelContacts>=3){
        const float intendedYaw=std::clamp(stats.speed*std::tan(steering)/spec.wheelbase,-.76f,.76f);
        const float error=stats.yawRate-std::clamp(stats.yawRate,std::min(0.f,intendedYaw),std::max(0.f,intendedYaw));
        const bool countersteer=balanced&&std::abs(steering)>.02f&&intendedYaw*stats.yawRate<0.f;
        const float correctionScale=balanced?yawAssist*(handbrake?.25f:countersteer?.45f:1.f):1.f;
        const float correction=std::clamp(error*spec.yawStabilityGain,-spec.yawStabilityMax,spec.yawStabilityMax)*correctionScale;
        const Vec3 side=rotate(m.pose.q,{1,0,0});
        physics.forceAt(id,side*(-correction),m.pose.p+front);
        physics.forceAt(id,side*correction,m.pose.p-front);
    }
}
void Mobility::afterStep(const Physics& physics){
    for(auto& a:agents)if(a.physical){
        a.previousBody=a.motion.pose;
        a.motion=physics.motion(a.id);
    }
}
void Mobility::trafficVehicles(std::vector<TrafficVehicle>& out) const{
    out.clear();
    for(const auto& a:agents)if(a.traffic)
        out.push_back({a.id,a.motion,a.controls,a.vehicle.stats,a.from,a.to,a.physical,a.vehicle.spec.chassisHalf,a.vehicle.spec.kind,a.vehicle.spec.mass,
                       a.stopTime,a.limit,a.released,a.blocker,a.next?a.next->b:Vec3{}});
}
void Mobility::VehicleState::draw(std::vector<Entity>& out,Pose pose,float fraction,bool braking,bool interior,bool distant) const{
    float angle[4],travel[4];
    for(int i=0;i<4;++i){
        // Store the signed step separately so wrapping at pi never reverses interpolation.
        angle[i]=stats.wheelAngle[i]-(1.f-fraction)*stats.wheelStep[i];
        travel[i]=std::lerp(lastTravel[i],wheelTravel[i],fraction);
    }
    const float steering=std::lerp(lastSteering,stats.steering,fraction);
    if(distant)distantBody(out,pose,spec,braking,steering,angle);
    else emitVehicleBody(out,pose,spec,travel,steering,braking,0.f,interior,angle,stats.speed);
}
void Mobility::append(std::vector<Entity>& out,const Pose* car,float alpha,bool cabin) const{
    if(car)player.draw(out,*car,alpha,false,cabin,false);
    for(const auto& a:agents){
        const float fraction=a.poseStep>0?std::min(1.f,(a.accrued+alpha*fixedDt)/a.poseStep):1.f;
        Pose p{a.previous+(a.p-a.previous)*fraction,yawRotation(a.yaw)};
        if(a.traffic){
            // A failed safe promotion cannot leave a pass-through car next to the player.
            if(!a.physical&&physicalTrafficEnabled&&horizontal(a.motion.pose.p,focusPoint)<24.f)continue;
            p=blend(a.previousBody,a.motion.pose,a.physical?alpha:fraction);
            a.vehicle.draw(out,p,a.physical?alpha:fraction,a.controls.brake,false,horizontal(p.p,focusPoint)>=29.f);
            continue;
        }
        AnimInput anim{};
        anim.stateTime=a.age+alpha*fixedDt;
        anim.speed=a.wait>0?0.f:a.walkSpeed;
        const float travelled=a.walkDistance-(1.f-fraction)*a.walkSpeed*a.poseStep;
        anim.phase=travelled*(a.alarm>0?3.7f:5.92f)+float(a.id%101);
        anim.state=anim.speed<.1f?(a.alarm>0?CharAnim::ReactFlinch:CharAnim::Idle):
                   a.alarm>0?CharAnim::Run:CharAnim::Walk;
        if(anim.state==CharAnim::ReactFlinch)anim.stateTime=2.f-a.alarm;
        constexpr Occupation jobs[]{Occupation::Resident,Occupation::Courier,Occupation::Mechanic,
                                    Occupation::WarehouseWorker,Occupation::Chef,Occupation::Resident};
        const auto role=jobs[mix(unsigned(a.id>>8)^worldSeed)%std::size(jobs)];
        drawCitizen(out,worldSeed,a.id,role,p.p,focusPoint,a.yaw,anim);
    }
}
}
