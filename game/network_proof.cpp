#include "session.hpp"
#include "sound.hpp"
#include "world_network.hpp"
#include "building_grammar.hpp"
#include "building_plan.hpp"
#include "circulation.hpp"
#include "route_replay.hpp"
#include <chrono>
#include <fstream>
#include <queue>
#include <thread>

namespace cg {
namespace {
using namespace net;
constexpr float tick=1.f/60.f;
float planar(Vec3 a,Vec3 b){return std::hypot(a.x-b.x,a.z-b.z);}
unsigned nearest(const MacroRegion& r,Vec3 p){
    unsigned best=0; float d=1e20f;
    for(unsigned i=0;i<r.nodes.size();++i){
        const auto& n=r.nodes[i];
        if(std::none_of(n.edges.begin(),n.edges.end(),[&](auto ei){return r.edges[ei].kind!=RoadClass::Driveway;}))continue;
        if(auto h=planar(n.p,p);h<d){d=h;best=i;}
    }
    return best;
}
std::vector<Vec3> route(const MacroRegion& r,unsigned start,unsigned goal){
    std::priority_queue<std::pair<float,unsigned>> q;
    std::vector<float> cost(r.nodes.size(),1e20f);
    std::vector<unsigned> prev(r.nodes.size(),unsigned(-1));
    cost[start]=0;q.emplace(0.f,start);
    while(!q.empty()){
        const auto [negative,here]=q.top();q.pop();
        if(-negative>cost[here])continue;
        if(here==goal)break;
        for(auto ei:r.nodes[here].edges){
            const auto& e=r.edges[ei];
            if(e.kind==RoadClass::Driveway)continue;
            auto n=e.from==here?e.to:e.from;
            float d=cost[here]+planar(r.nodes[here].p,r.nodes[n].p);
            if(d>=cost[n])continue;
            cost[n]=d;prev[n]=here;q.emplace(-d,n);
        }
    }
    std::vector<Vec3> pts;
    if(cost[goal]>=1e20f)return pts;
    for(auto i=goal;i!=start;i=prev[i])pts.push_back(r.nodes[i].p);
    std::reverse(pts.begin(),pts.end());return pts;
}
void settle(Session& g){
    for(int i=0;i<2000&&g.chunkCount()<25;++i){
        g.stream();std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    for(int i=0;i<60;++i)g.step({},tick);
}
bool walk(Session& g,Vec3 target){
    for(int i=0;i<600;++i){
        const auto p=g.position(),look=g.camera(1).forward;
        if(planar(p,target)<.19f)return true;
        auto d=unit(Vec3{target.x-p.x,0,target.z-p.z});
        auto f=unit(Vec3{look.x,0,look.z});
        g.step({.forward=dot(d,f),.side=dot(d,{f.z,0,-f.x})},tick);
    }
    return false;
}
bool drive(Session& g,const std::vector<Vec3>& path,std::ostream& log,unsigned& wheels,float& maxVertSpike,float& minUpY,
           std::optional<Vec3> origin=std::nullopt){
    if(path.empty()||!g.inCar())return false;
    size_t i=0;unsigned idle=0;
    RouteReplayDriver driver;
    driver.legOrigin=origin;
    float prevY=g.inspect(carId).pose.p.y;
    for(int n=0;n<18000&&i<path.size();++n){
        auto motion=g.inspect(carId);
        auto pose=motion.pose;
        maxVertSpike=std::max(maxVertSpike,std::abs(pose.p.y-prevY)/tick);
        maxVertSpike=std::max(maxVertSpike,std::abs(motion.linear.y));
        prevY=pose.p.y;
        minUpY=std::min(minUpY,rotate(pose.q,{0,1,0}).y);
        if(planar(pose.p,path[i])<(i+1==path.size()?2.6f:3.4f)){++i;idle=0;continue;}
        if(++idle>3600)break;
        const auto stats=g.traffic();
        const auto input=driver.drive(g,path[i],6.8f,2.8f,3.f,.45f);
        if(idle%180==0){
            std::vector<TrafficVehicle> neighbors;
            g.trafficVehicles(neighbors);
            for(const auto& v:neighbors)if(v.physical&&planar(v.motion.pose.p,pose.p)<24.f){
                auto h=rotate(v.motion.pose.q,{0,0,1});
                log<<"traffic "<<v.id<<" at "<<v.motion.pose.p.x<<','<<v.motion.pose.p.z
                   <<" route "<<v.from.x<<','<<v.from.z<<" -> "<<v.to.x<<','<<v.to.z
                   <<" heading "<<h.x<<','<<h.z<<" half "<<v.half.x<<','<<v.half.z
                   <<" speed "<<v.wheels.speed<<" control "<<v.controls.throttle<<','<<v.controls.steer<<','<<v.controls.brake<<" stop "<<v.stopTime<<" release "<<v.released<<" limit "<<v.limit<<" hit "<<v.blocker<<" next "<<v.next.x<<','<<v.next.z<<'\n';
            }
            const auto dir=rotate(pose.q,{0,0,1});
            log<<"step "<<i<<" age "<<idle<<" pos "<<pose.p.x<<','<<pose.p.z<<" heading "<<dir.x<<','<<dir.z
               <<" speed "<<stats.speed<<" input "<<input.forward<<','<<input.side<<','<<input.jump<<'\n';
        }
        g.step(input,tick);
        for(auto tire:stats.tires)if(tire.load>0 && tire.surface==Material::Asphalt)++wheels;
        if(n%24==0)std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if(n%180==0)g.draw(1,false);
    }
    log<<"waypoints "<<i<<'/'<<path.size()<<" car "<<g.carPoint().x<<','<<g.carPoint().z
       <<" max_vy "<<maxVertSpike<<" min_up_y "<<minUpY;
    if(i<path.size()){
        log<<" target "<<path[i].x<<','<<path[i].z;
        std::vector<TrafficVehicle> actors;
        g.trafficVehicles(actors);
        for(const auto& actor:actors)if(actor.physical&&length(actor.motion.pose.p-g.carPoint())<12.f)
            log<<"\nnearby car "<<actor.id<<" x="<<actor.motion.pose.p.x<<" z="<<actor.motion.pose.p.z
               <<" speed="<<actor.wheels.speed<<" brake="<<actor.controls.brake<<" steer="<<actor.controls.steer;
    }
    log<<std::endl;
    return i==path.size()&&minUpY>.6f;
}

bool visitInterior(Session& game,Renderer& renderer,const MacroRegion& region,const std::filesystem::path& folder,std::ostream& log,bool hillside=false){
    const NetworkLot* chosen=nullptr;
    for(const auto& lot:region.lots){
        if(lot.isPark)continue;
        if(hillside){
            if(lot.archetype==BuildingArchetype::HillsideDwelling){
                const float relief=std::max(lot.maxCornerY-lot.minCornerY,lot.center.y-lot.minCornerY);
                const float bestRelief=chosen?std::max(chosen->maxCornerY-chosen->minCornerY,chosen->center.y-chosen->minCornerY):-1.f;
                if(!chosen||relief>bestRelief)chosen=&lot;
            }
            continue;
        }
        if(lot.floors<2||lot.archetype==BuildingArchetype::HillsideDwelling)continue;
        auto [low,high]=buildingCoverage(lot);
        if(low!=high && (!chosen||lot.floors>chosen->floors))chosen=&lot;
    }
    if(!chosen)return false;
    const auto& lot=*chosen;
    Chunk recipe;recipe.key=lot.ownerChunk;emitBuilding(recipe,lot,false);
    const auto& door=recipe.entities.front();
    const auto facing=rotate(door.pose.q,{0,0,1});
    const auto right=rotate(door.pose.q,{1,0,0});
    auto outside=door.pose.p-facing*2.1f;
    const auto exteriorSpot=door.pose.p-facing*4.6f+right*2.0f;
    const auto streamAndSettle=[&](Vec3 spawnAt){
        game.debugSpawn(spawnAt.x,spawnAt.z);
        for(int i=0;i<1200&&!game.chunkResident(lot.ownerChunk);++i){
            game.stream();std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        settle(game);
    };
    const auto lookAt=[&](Vec3 point){
        const auto camera=game.camera(1);auto d=unit(point-camera.eye);
        game.look(std::remainder(std::atan2(d.x,d.z)-std::atan2(camera.forward.x,camera.forward.z),6.2831853f),
                  std::asin(std::clamp(d.y,-1.f,1.f))-std::asin(std::clamp(camera.forward.y,-1.f,1.f)));
    };
    streamAndSettle(exteriorSpot);
    lookAt(lot.center+Vec3{0,1.35f,0});
    game.draw(1,false);renderer.capture(folder/(hillside?"hillside-exterior.bmp":"multistory-exterior.bmp"));

    streamAndSettle(outside);
    lookAt(door.pose.p);
    if(hillside){game.draw(1,false);renderer.capture(folder/"hillside-entry.bmp");}
    game.step({.use=true},tick);
    for(int i=0;i<150;++i)game.step({},tick);
    const auto angle=game.inspectDoor(door.id).angle;
    if(std::abs(angle)<1.25f){log<<"door failed "<<angle<<std::endl;return false;}
    const auto threshold=door.pose.p+facing*1.05f;
    if(!walk(game,threshold)){log<<"threshold blocked"<<std::endl;return false;}
    lookAt(lot.center+Vec3{0,.65f,0});
    game.draw(1,false);renderer.capture(folder/(hillside?"hillside-interior.bmp":"entrance-interior.bmp"));
    std::vector<std::pair<Vec3,Vec3>> flights;
    for(const auto& e:recipe.entities){
        const auto n=rotate(e.pose.q,{0,1,0});
        if(e.role!=Role::Static||e.material!=Material::Wood||n.y>.99f)continue;
        auto along=rotate(e.pose.q,{0,0,1});
        if(along.y<0)along=along*-1.f;
        const auto offset=along*e.half.z+unit(Vec3{along.x,0,along.z})*.54f;
        const auto top=e.pose.p+n*e.half.y;
        flights.emplace_back(top-offset,top+offset);
    }
    for(auto [low,high]:flights){
        if(!walk(game,low)||!walk(game,high)||std::abs(game.position().y-high.y)>.18f){
            log<<"stair blocked at "<<game.position().x<<','<<game.position().y<<','<<game.position().z<<std::endl;return false;
        }
    }
    lookAt(lot.center+Vec3{0,game.position().y-lot.center.y+.9f,0});
    game.draw(1,false);renderer.capture(folder/(hillside?"hillside-room.bmp":"upstairs.bmp"));
    for(auto it=flights.rbegin();it!=flights.rend();++it)
        if(!walk(game,it->second)||!walk(game,it->first))return false;
    if(!walk(game,threshold)||!walk(game,outside)||!game.save())return false;
    game.debugSpawn(600,600);
    for(int i=0;i<3;++i)game.stream();
    if(game.chunkResident(lot.ownerChunk)||!game.load())return false;
    for(int i=0;i<1500&&!game.chunkResident(lot.ownerChunk);++i){
        game.stream();std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const auto restored=game.inspectDoor(door.id).angle;
    log<<"generated interior "<<lot.floors<<" floors, open door "<<angle<<" restored "<<restored<<std::endl;
    return (lot.floors==1 || !flights.empty())&&std::abs(restored-angle)<.12f;
}

void planEvidence(const std::filesystem::path& folder,const NetworkLot& lot,std::ostream& log,WorldGeneration generation,const std::vector<WalkFloor>* maps=nullptr){
    const auto p=net::detail::buildPlan(lot,generation==WorldGeneration::Living);
    log<<"plan lot="<<lot.lotIndex<<" footprint="<<unsigned(p.footprint)<<" roof="<<unsigned(p.roof)
       <<" floors="<<p.floors<<" rooms="<<p.rooms.size()<<" walls="<<p.partitions.size()<<'\n';
    std::ofstream out(folder/(maps?"furnished.svg":"plan.svg"));
    const float stride=p.envelope.width()+2.f;
    out<<"<svg xmlns='http://www.w3.org/2000/svg' width='1000' viewBox='0 0 "<<stride*p.floors<<' '
       <<p.envelope.depth()+3.f<<"'><rect width='100%' height='100%' fill='#faf6ef'/>";
    constexpr const char* labels[]{"Entry","Hall","Living","Kitchen","Dining","Bedroom","Bath","Storage",
                                   "Shop","Rear","Office","Workshop","Garage","Depot"};
    for(unsigned f=0;f<p.floors;++f){
        out<<"<g transform='translate("<<1.f+f*stride-p.envelope.x0<<' '<<2.f-p.envelope.z0<<")'>";
        auto rect=[&](net::detail::PlanRect q,const char* fill){
            out<<"<rect x='"<<q.x0<<"' y='"<<q.z0<<"' width='"<<q.width()<<"' height='"<<q.depth()<<"' fill='"<<fill<<"'/>";
        };
        auto line=[&](bool x,float at,float lo,float hi){
            out<<"<path stroke='#183f48' stroke-width='.13' d='M "<<(x?lo:at)<<' '<<(x?at:lo)
               <<" L "<<(x?hi:at)<<' '<<(x?at:hi)<<"'/>";
        };
        out<<"<text x='"<<p.envelope.x0<<"' y='"<<p.envelope.z0-.68f<<"' font-family='sans-serif' font-size='.48'>Floor "<<f+1<<"</text>";
        for(auto& r:p.rooms)if(r.floor==f){
            rect(r.rect,r.isEntry?"#f8dba2":r.inWing?"#d4e7ef":"#dbe7dc");
            out<<"<text text-anchor='middle' font-family='sans-serif' font-size='.34' x='"<<r.rect.midX()<<"' y='"
               <<r.rect.midZ()<<"'>"<<labels[unsigned(r.purpose)]<<"</text>";
        }
        if(f)rect(p.stairwell(f-1),"#bf9b6a");
        if(f+1<p.floors)rect(p.stairwell(f),"#d6b889");
        for(auto w:p.exteriorWalls(f)){
            if(w.isFrontEntranceWall){line(true,w.coord,w.s0,-.81f);line(true,w.coord,.81f,w.s1);}
            else line(w.alongX,w.coord,w.s0,w.s1);
        }
        for(auto w:p.partitions)if(w.floor==f){
            if(w.hasDoorway){
                line(w.alongX,w.coord,w.s0,w.doorMid-w.doorWidth*.5f);
                line(w.alongX,w.coord,w.doorMid+w.doorWidth*.5f,w.s1);
            }else line(w.alongX,w.coord,w.s0,w.s1);
        }
        if(maps){
            const auto& m=maps->at(f);
            out<<"<g opacity='.26'>";
            p.anyReservation(f,[&](net::detail::PlanRect q){rect(q,"#e9a126");return false;});
            out<<"</g>";
            for(auto [id,b]:m.boxes){
                out<<"<g opacity='.72'><title>"<<id<<"</title>";
                rect(b,"#493a4c");out<<"</g>";
            }
            auto path=[&](int cell){
                if(cell<0)return;
                out<<"<polyline fill='none' stroke='#007e83' stroke-width='.052' points='";
                for(auto v:m.path(cell))out<<v.x<<','<<v.z<<' ';
                out<<"'/>";
            };
            path(m.reachable(m.exit));
            for(auto& r:p.rooms)if(r.floor==f)path(m.roomPoint(r.rect));
            for(auto v:m.missing)out<<"<circle fill='#cb2345' cx='"<<v.x<<"' cy='"<<v.z<<"' r='.22'/>";
        }
        out<<"</g>";
    }
    out<<"</svg>";
}

bool audit(unsigned seed,std::ostream& log){
    World world(seed,WorldGeneration::Network);
    unsigned faults=0,heads=0,parking=0,access=0,homes=0,wings=0,roomCount=0;
    for(ChunkKey k: {ChunkKey{-5,-5},{-4,-4},{-1,0},{0,-1},{11,11},{12,11},{11,12},{-2,3},{15,-4},{-4,15},{-5,0},{0,-5}}){
        const auto a=distantScenery(seed,k,world.generation());
        const auto b=distantScenery(seed,{k.x+1,k.z},world.generation());
        const auto c=distantScenery(seed,{k.x,k.z+1},world.generation());
        for(int i=0;i<17;++i){
            faults+=length(a.ground.vertices[i*17+16]-b.ground.vertices[i*17])>.0001f;
            faults+=length(a.ground.vertices[272+i]-c.ground.vertices[i])>.0001f;
        }
        for(const auto p:a.pavement.vertices)faults+=std::abs(p.y-world.height(p.x,p.z)-.022f)>.001f;
    }
    float maxIntrusion=-100.f, maxEdgeGrade=0.f;
    unsigned footprintSamples=0, totalLots=0, gradeFaults=0, kinkFaults=0;
    for(auto [rx,rz]: {std::pair{0,0},{1,0},{-1,0},{0,-1}}){
        const auto r=getRegion(seed,rx,rz);
        totalLots+=unsigned(r->lots.size());
        for(const auto& n:r->nodes){
            const auto degree=std::count_if(n.edges.begin(),n.edges.end(),[&](unsigned i){return r->edges[i].through();});
            if(n.end==RoadEnd::Boundary)continue;
            if(n.end==RoadEnd::Access){++access;faults+=degree!=0;continue;}
            if(n.end==RoadEnd::Parking){++parking;faults+=degree!=1;continue;}
            if(n.end==RoadEnd::Through){faults+=degree<2;continue;}
            ++heads;
            faults+=degree!=1||n.courtRadius<5.f;
            for(Vec3 side:{Vec3{1,0,0},{-1,0,0},{0,0,1},{0,0,-1}}){
                auto point=n.p+side*(n.courtRadius-.45f);
                auto surface=surfaceMaterial(seed,point.x,point.z);
                faults+=surface!=Material::Asphalt&&surface!=Material::Earth;
            }
        }
        for(const auto& lot:r->lots){
            if(lot.isPark)continue;
            if(net::detail::isResidentialArchetype(lot.archetype)){
                const auto p=net::detail::buildPlan(lot);
                ++homes;wings+=p.hasWing;roomCount+=unsigned(p.rooms.size());
                faults+=p.roomAt(0,0.f,p.core.z0+.25f)<0;
                Chunk c;c.key=lot.ownerChunk;emitBuilding(c,lot,false,true);
                std::array<bool,buildingSlotsPerLot> seen{};
                for(const auto& e:c.entities){
                    const auto offset=(e.id&4095u)-buildingSlotBegin(lot.localSlotIdx);
                    if(offset>=seen.size()){++faults;continue;}
                    faults+=seen[offset]||!(e.half.x>0.f&&e.half.y>0.f&&e.half.z>0.f);
                    seen[offset]=true;
                }
                faults+=!seen[0];
            }
            for(int iz=-5;iz<=5;++iz)for(int ix=-5;ix<=5;++ix){
                const Vec3 p=lot.center+rotate(yawRotation(lot.yaw),{lot.half.x*ix/5.f,0,lot.half.z*iz/5.f});
                maxIntrusion=std::max(maxIntrusion,world.height(p.x,p.z)-(lot.center.y+.08f));
                ++footprintSamples;
            }
        }
        for(const auto& e:r->edges){
            const Vec3 a=r->nodes[e.from].p,b=r->nodes[e.to].p;
            const float len=std::hypot(b.x-a.x,b.z-a.z);
            if(len<=0.25f)continue;
            const float grade=std::abs(b.y-a.y)/len;
            maxEdgeGrade=std::max(maxEdgeGrade,grade);
            const float limit=(e.kind==RoadClass::Arterial||e.kind==RoadClass::UrbanStreet)?0.135f
                :(e.kind==RoadClass::RidgeLane?0.205f:(e.kind==RoadClass::Driveway?0.22f:0.165f));
            if(grade>limit){
                ++gradeFaults;
                log<<"steep edge region ("<<rx<<','<<rz<<") kind "<<unsigned(e.kind)<<" grade "<<grade<<" len "<<len<<'\n';
            }
        }
        for(unsigned ni=0;ni<r->nodes.size();++ni){
            const auto& node=r->nodes[ni];
            if(node.pinned)continue;
            std::vector<unsigned> roadEdges;
            bool hasDriveway=false;
            for(unsigned ei:node.edges){
                if(r->edges[ei].kind==RoadClass::Driveway)hasDriveway=true;
                else roadEdges.push_back(ei);
            }
            if(!hasDriveway||roadEdges.size()!=2)continue;
            const auto& e0=r->edges[roadEdges[0]];
            const auto& e1=r->edges[roadEdges[1]];
            if(e0.length<0.5f||e1.length<0.5f)continue;
            const unsigned o0=e0.from==ni?e0.to:e0.from;
            const unsigned o1=e1.from==ni?e1.to:e1.from;
            const Vec3 p0=r->nodes[o0].p, p1=r->nodes[o1].p;
            const Vec3 d0=unit(Vec3{node.p.x-p0.x,0,node.p.z-p0.z});
            const Vec3 d1=unit(Vec3{p1.x-node.p.x,0,p1.z-node.p.z});
            if(dot(d0,d1)<=0.65f)continue;
            const float s0=(node.p.y-p0.y)/e0.length, s1=(p1.y-node.p.y)/e1.length;
            if(s0*s1<=0.f||std::min(std::abs(s0),std::abs(s1))<=0.015f)continue;
            const float gIn=(e0.to==ni?e0.riseTo:-e0.riseFrom)/e0.length;
            const float gOut=(e1.from==ni?e1.riseFrom:-e1.riseTo)/e1.length;
            if(std::abs(gIn)<0.002f||std::abs(gOut)<0.002f||std::abs(gIn-gOut)>0.045f){
                ++kinkFaults;
                log<<"driveway-split kink region ("<<rx<<','<<rz<<") node "<<ni<<" gIn "<<gIn<<" gOut "<<gOut<<'\n';
            }
        }
        if(rx==0&&rz==0){
            const auto start=nearest(*r,{25.5f,0,25.5f});
            for(const auto& settlement:r->settlements){
                if(settlement.type==SettlementType::Starter)continue;
                const auto goal=nearest(*r,settlement.center);
                if(route(*r,start,goal).empty()){
                    ++faults; log<<"unreachable "<<settlement.name<<" node "<<goal<<'\n';
                }
            }
        }else if(!r->settlements.empty()){
            const auto anchor=nearest(*r,r->settlements.front().center);
            for(size_t si=1;si<r->settlements.size();++si){
                const auto goal=nearest(*r,r->settlements[si].center);
                if(route(*r,anchor,goal).empty()){
                    ++faults; log<<"unreachable region ("<<rx<<','<<rz<<") "<<r->settlements[si].name<<'\n';
                }
            }
        }
    }
    faults+=(maxIntrusion>.001f)+gradeFaults+kinkFaults;
    const auto r=getRegion(seed,0,0);
    log<<"neighborhood homes "<<homes<<" with wing "<<wings<<" rooms "<<roomCount<<'\n';
    log<<"turning heads "<<heads<<" parking "<<parking<<" private access "<<access<<'\n';
    log<<"footprint samples "<<footprintSamples<<" highest terrain relative to floor "<<maxIntrusion
       <<" maxGrade "<<maxEdgeGrade<<" gradeFaults "<<gradeFaults<<" kinkFaults "<<kinkFaults<<'\n';
    log<<"seed "<<seed<<" lots "<<totalLots<<" pois "<<r->pois.size()<<" errors "<<faults<<std::endl;
    return faults==0&&!r->pois.empty();
}
}
int networkProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder,bool junction){
    std::filesystem::create_directories(folder);
    std::ofstream log(folder/"network.txt");
    auto r=net::getRegion(seed,0,0);
    bool ok=true;
    if(junction){
        for(unsigned s:{0u,1u,7u,17u,42u,99u,137u,512u,999u,1979u,77419u,314159u})ok=audit(s,log)&&ok;
        std::vector<std::pair<std::string,Vec3>> sites{{"ridge-T",ridgeNorthJunction},{"spine-X",{121.5f,0,121.5f}}};
        for(auto [type,label]:{std::pair{SettlementType::CityDistrict,"city-junction"},
                                std::pair{SettlementType::Town,"town-junction"}}){
            const auto it=std::find_if(r->settlements.begin(),r->settlements.end(),[&](auto& s){return s.type==type;});
            if(it!=r->settlements.end()){
                for(auto& node:r->nodes){
                    if(node.edges.size()>=3&&planar(node.p,it->center)<45.f){
                        sites.emplace_back(label,node.p);break;
                    }
                }
            }
        }
        bool foundGravelJunc=false;
        for(const auto& node:r->nodes){
            bool hasGravel=false, hasAsphalt=false;
            for(unsigned ei:node.edges){
                const auto k=r->edges[ei].kind;
                if(k==RoadClass::CountryGravel)hasGravel=true;
                else if(k!=RoadClass::Driveway)hasAsphalt=true;
            }
            if(hasGravel&&hasAsphalt){
                sites.emplace_back("gravel-junction",node.p);
                foundGravelJunc=true;
                break;
            }
        }
        if(!foundGravelJunc){
            auto gravel=std::find_if(r->edges.begin(),r->edges.end(),[](auto e){return e.kind==net::RoadClass::CountryGravel;});
            if(gravel!=r->edges.end())sites.emplace_back("gravel-junction",r->nodes[gravel->to].p);
        }
        sites.emplace_back("ridge-curve",ridgeRoadPoint(seed,17));
        for(const auto& lot:r->lots)if(lot.archetype==BuildingArchetype::HillsideDwelling&&!lot.isPark){
            sites.emplace_back("hillside-driveway",lot.access);
            break;
        }
        sites.emplace_back("east-port",Vec3{384,0,25.5f});
        for(auto& [name,p]:sites){
            const auto ck=chunkAt(p);
            std::vector<ChunkKey> installed;
            for(int dz=1;dz>=-1;--dz)for(int dx:{0,-1,1}){
                ChunkKey k{ck.x+dx,ck.z+dz};
                auto c=distantScenery(seed,k,WorldGeneration::Network);renderer.upload(c);installed.push_back(k);
            }
            const auto material=net::surfaceMaterial(seed,p.x,p.z);
            const auto patches=surveyTile(seed,ck,WorldGeneration::Network);
            const Vec3 color=material==Material::Earth?Vec3{.64f,.55f,.43f}:Vec3{.52f,.56f,.58f};
            bool mapped=std::any_of(patches.begin(),patches.end(),[&](auto& a){
                return length(a.color-color)<.001f&&std::abs(p.x-a.center.x)<=a.half.x+.001f&&std::abs(p.z-a.center.z)<=a.half.z+.001f;
            });
            auto node=nearest(*r,p);auto degree=r->nodes[node].edges.size();
            if(name=="ridge-T"||name=="spine-X")ok &= planar(r->nodes[node].p,p)<.1f&&degree>=(name=="ridge-T"?3u:4u);
            log<<name<<" degree "<<degree<<" mapped "<<mapped<<std::endl;ok &= mapped;
            p.y=net::groundHeight(seed,p.x,p.z);
            for(float side:{-1.f,1.f}){
                const auto eye=p+Vec3{5.5f*side,9.5f,8.0f*side};
                renderer.draw({eye,unit(p-eye)}, {},false,false);
                renderer.capture(folder/(name+(side>0?"-forward.bmp":"-reverse.bmp")));
            }
            for(auto k:installed)renderer.unload(k);
        }
        return ok?0:1;
    }
    Session g(seed,renderer,folder/"journey.sav",WorldGeneration::Network);settle(g);
    ok=walk(g,{11,0,2})&&walk(g,{24,0,2})&&walk(g,{24,0,8});
    g.step({.use=true},tick);
    unsigned wheels=0;
    float maxVertSpike=0.f, minUpY=1.f;
    unsigned from=nearest(*r,{25.5f,0,25.5f});
    for(auto type:{SettlementType::CityDistrict,SettlementType::Town,SettlementType::HillsideVillage}){
        const auto it=std::find_if(r->settlements.begin(),r->settlements.end(),[&](auto& s){return s.type==type;});
        if(it==r->settlements.end())return 1;
        unsigned to=nearest(*r,it->center);
        auto path=route(*r,from,to);
        if(path.empty()){log<<"no road to "<<it->name<<std::endl;return 1;}
        if(type==SettlementType::CityDistrict)path.insert(path.begin(),r->nodes[from].p);
        log<<it->name<<' ';
        if(!drive(g,path,log,wheels,maxVertSpike,minUpY,r->nodes[from].p))return 1;
        g.draw(1,false);renderer.capture(folder/(it->name+".bmp"));from=to;
    }
    ok &= wheels>100&&minUpY>.6f&&g.save()&&g.load();
    ok &= visitInterior(g,renderer,*r,folder,log);
    ok &= visitInterior(g,renderer,*r,folder,log,true);
    {
        Session border(seed,renderer,folder/"border.sav",WorldGeneration::Network);
        settle(border);
        ok &= walk(border,{11,0,2}) && walk(border,{24,0,2}) && walk(border,{24,0,8});
        border.step({.use=true},tick);
        const unsigned start=nearest(*r,{25.5f,0,25.5f});
        const unsigned port=nearest(*r,{384,0,25.5f});
        auto crossing=route(*r,start,port);
        crossing.insert(crossing.begin(),r->nodes[start].p);
        crossing.push_back(r->nodes[port].p+Vec3{12.f,0,0});
        log<<"east regional crossing ";
        ok &= drive(border,crossing,log,wheels,maxVertSpike,minUpY) && border.carPoint().x>384.f;
        border.draw(1,false);renderer.capture(folder/"east-port.bmp");
    }
    log<<"asphalt loaded-wheel observations "<<wheels<<" max_vert_spike "<<maxVertSpike<<" min_up_y "<<minUpY
       <<" peak bodies "<<g.stats().peakBodies<<" explored "<<g.exploredCount()<<" passed "<<ok<<std::endl;
    return ok?0:1;
}

namespace {
void lookAt(Session& game,Vec3 point){
    const auto camera=game.camera(1.f);
    const auto dir=unit(point-camera.eye);
    game.look(std::remainder(std::atan2(dir.x,dir.z)-std::atan2(camera.forward.x,camera.forward.z),6.2831853f),
              std::asin(dir.y)-std::asin(camera.forward.y));
}
void walkFrames(Session& game,unsigned frames){
    for(unsigned i=0;i<frames;++i)game.step({},tick);
}
}

int wheelProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    Session g(seed,renderer,folder/"drive.sav",WorldGeneration::Living);
    settle(g);
    std::ofstream log(folder/"wheels.txt");
    if(!walk(g,{11,0,2})||!walk(g,{24,0,2})||!walk(g,{24,0,8}))return 1;
    g.step({.use=true},tick);
    if(!g.inCar())return 1;
    auto record=[&](const char* event){
        const auto v=g.traffic();
        log<<event<<" speed="<<v.speed<<" steer="<<v.steering<<" steps=";
        for(auto s:v.wheelStep)log<<s<<',';
        log<<std::endl;
        g.draw(1,false);renderer.capture(folder/(std::string(event)+".bmp"));
    };
    auto stopped=[&]{
        for(int n=0;n<150;++n)g.step({.jump=true},tick);
        for(auto delta:g.traffic().wheelStep)if(delta!=0.f)return false;
        return std::abs(g.traffic().speed)<.12f;
    };
    g.step({.changeView=true},tick);
    const bool rest=stopped();record("parked");
    for(int n=0;n<65;++n)g.step({.forward=-.55f},tick);
    const auto reverse=g.traffic();record("reverse");
    const bool braked=stopped();record("braked");
    for(int n=0;n<75;++n)g.step({.forward=.7f,.side=n>50?.5f:0.f},tick);
    const auto turn=g.traffic();
    g.look(0,-.46f);record("turn");g.look(0,.46f);
    const bool returned=stopped();
    g.step({.changeView=true},tick);
    g.step({.use=true},tick);walkFrames(g,12);
    bool ok=rest&&braked&&returned&&!g.inCar()&&std::abs(turn.steering)>.05f;
    for(int i=0;i<4;++i)ok&=reverse.wheelStep[i]<0&&turn.wheelStep[i]>0;
    log<<"parked="<<rest<<" braked="<<braked<<" returned="<<returned<<" exited="<<!g.inCar()<<" passed="<<ok<<'\n';
    return ok?0:1;
}
int circulationProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder,WorldGeneration generation,bool office){
    std::filesystem::create_directories(folder);
    std::ofstream log(folder/"circulation.txt");
    const bool living=generation==WorldGeneration::Living;
    const auto area=getRegion(seed,0,0);
    const NetworkLot* home=nullptr;
    if(office&&!living)return 1;
    for(const auto& l:area->lots){
        if(l.isPark||l.floors<2)continue;
        if(office?l.floors!=3||l.archetype!=BuildingArchetype::ApartmentOffice:
                  !net::detail::isResidentialArchetype(l.archetype))continue;
        if(!home||planar(l.center,{11,0,3.5f})<planar(home->center,{11,0,3.5f}))home=&l;
    }
    if(!home){log<<"No matching building in starting region for seed "<<seed<<'\n';return 1;}
    const auto& lot=*home;
    const auto bp=net::detail::buildPlan(lot,living);
    Chunk recipe;recipe.key=lot.ownerChunk;
    emitBuilding(recipe,lot,false,true,living);
    const auto door=recipe.entities.front();
    const auto yaw=yawRotation(lot.yaw);
    const auto world=[&](Vec3 p){return lot.center+rotate(yaw,p);};
    Sound audio;
    Session game(seed,renderer,folder/"tour.sav",generation);
    game.setSound(audio);
    settle(game);
    auto capture=[&](std::string name){game.draw(1,false);renderer.capture(folder/(name+".bmp"));};
    auto info=[&](const char* event,Vec3 goal){
        const auto p=game.position(),l=rotate(yawRotation(-lot.yaw),p-lot.center);
        log<<event<<" world="<<p.x<<','<<p.y<<','<<p.z<<" local="<<l.x<<','<<l.y<<','<<l.z
           <<" target="<<goal.x<<','<<goal.y<<','<<goal.z<<" ticks="<<game.stats().ticks<<std::endl;
    };
    auto fail=[&](const char* why,Vec3 target){
        info(why,target);capture("blocked");return 1;
    };
    log<<"seed="<<seed<<" version="<<unsigned(generation)<<" lot="<<lot.lotIndex<<" floors="<<lot.floors
       <<" door="<<door.id<<" center="<<lot.center.x<<','<<lot.center.y<<','<<lot.center.z<<std::endl;
    const auto forward=rotate(yaw,{0,0,1});
    const auto outside=door.pose.p-forward*2.35f;
    info("spawn",outside);
    planEvidence(folder,lot,log,generation);
    auto street=route(*area,nearest(*area,{25.5f,0,25.5f}),nearest(*area,lot.access));
    for(auto p:{Vec3{11,0,2},Vec3{24,0,2},Vec3{24,0,8},Vec3{25.5f,0,25.5f}})
        if(!walk(game,p))return fail("yard",p);
    Vec3 last{25.5f,0,25.5f};
    street.push_back(lot.access);
    for(auto p:street){
        const auto delta=p-last;
        if(planar(p,last)<.25f)continue;
        const auto side=unit(Vec3{delta.z,0,-delta.x})*3.35f;
        lookAt(game,p+Vec3{0,1.55f,0});
        const auto count=1+int(planar(p,last)/22.f);
        for(int i=0;i<=count;++i){
            const auto waypoint=last+delta*(float(i)/count)+side;
            if(!walk(game,waypoint))return fail("street",waypoint);
        }
        last=p;
    }
    lookAt(game,lot.center+Vec3{0,2.55f,0});capture("street");
    if(!walk(game,lot.access))return fail("access",lot.access);
    if(!walk(game,outside))return fail("approach",outside);
    lookAt(game,door.pose.p);capture("entrance");
    game.step({.use=true},tick);walkFrames(game,125);
    if(std::abs(game.inspectDoor(door.id).angle)<1.2f)return fail("open",outside);
    recipe.entities.front().pose=game.inspect(door.id).pose;
    recipe.entities.front().role=Role::Static;
    const auto follow=[&](Vec3 local){
        const auto target=world(local);
        for(int i=0;i<210;++i){
            const auto p=game.position();
            const Vec3 d{target.x-p.x,0,target.z-p.z};
            if(length(d)<.035f)return std::abs(target.y-p.y)<.17f;
            if(!i)lookAt(game,target+Vec3{0,1.45f,0});
            const auto view=game.camera(1).forward;
            const auto dir=unit(Vec3{view.x,0,view.z});
            const auto step=unit(d)*std::min(.86f,length(d)*10.f);
            game.step({.forward=dot(step,dir),.side=dot(step,{dir.z,0,-dir.x})},tick);
        }
        return false;
    };
    std::vector<WalkFloor> maps;
    for(unsigned f=0;f<bp.floors;++f)maps.emplace_back(lot,bp,f,recipe.entities);
    planEvidence(folder,lot,log,generation,&maps);
    std::ofstream boxes(folder/"collision.csv");
    boxes<<"floor,id,x0,x1,z0,z1\n";
    for(auto& map:maps)for(auto& [id,b]:map.boxes)
        boxes<<map.level<<','<<id<<','<<b.x0<<','<<b.x1<<','<<b.z0<<','<<b.z1<<'\n';
    unsigned visited=0;
    for(auto& map:maps){
        if(!follow(map.origin))return fail("landing",world(map.origin));
        lookAt(game,world({bp.core.midX(),map.y+1.3f,bp.core.midZ()}));
        capture("floor-"+std::to_string(map.level));
        info("floor",world(map.origin));
        for(auto& room:bp.rooms)if(room.floor==map.level){
            const auto cell=map.roomPoint(room.rect);
            if(cell<0){
                const auto goal=world({room.rect.midX(),map.y,room.rect.midZ()});
                lookAt(game,goal+Vec3{0,1.f,0});
                return fail("unreachable room",goal);
            }
            auto path=map.path(cell);
            for(auto p:path)if(!follow(p))return fail("room",world(p));
            ++visited;info("room",world(path.back()));
            std::reverse(path.begin(),path.end());
            for(auto p:path)if(!follow(p))return fail("return",world(p));
        }
        for(auto& tap:recipe.taps){
            const auto stance=rotate(yawRotation(-lot.yaw),tap.stance-lot.center);
            if(std::abs(stance.y-map.y)>.1f)continue;
            auto path=map.path(map.reachable(stance,.26f));
            log<<"tap="<<tap.id<<" stance="<<stance.x<<','<<stance.z<<std::endl;
            if(path.empty())return fail("tap access",tap.stance);
            for(auto p:path)if(!follow(p))return fail("walk to tap",world(p));
            lookAt(game,tap.target);walkFrames(game,2);
            if(game.hit().id!=tap.id)return fail("target tap",tap.target);
            const auto name="tap-"+std::to_string(map.level)+"-"+std::to_string(tap.id%2);
            game.step({.use=true},tick);walkFrames(game,20);capture(name+"-running");
            log<<"water gain="<<audio.waterGain()<<std::endl;
            if(audio.waterGain()<=0||game.hint().find(L"turn off tap")==std::wstring::npos)return fail("start tap",tap.target);
            if(office){
                if(!game.save())return fail("save tap",tap.target);
                game.step({.use=true},tick);walkFrames(game,185);
                if(game.hint().find(L"turn on tap")==std::wstring::npos||!game.load())return fail("stop or load",tap.target);
                walkFrames(game,185);
                if(game.hint().find(L"turn off tap")==std::wstring::npos)return fail("restore tap",tap.target);
            }
            game.step({.use=true},tick);walkFrames(game,2);capture(name+"-off");
            if(audio.waterGain()!=0||game.hint().find(L"turn on tap")==std::wstring::npos)return fail("stop tap",tap.target);
            info(office?"tap restored and closed":"tap closed",tap.target);
            std::reverse(path.begin(),path.end());
            for(auto p:path)if(!follow(p))return fail("return from tap",world(p));
        }
        if(!map.missing.empty())return fail("unreachable portal",world(map.missing.front()));
        if(map.level+1<bp.floors)
            for(auto p:map.path(map.reachable(map.exit)))if(!follow(p))return fail("flight",world(p));
    }
    for(int f=int(bp.floors)-2;f>=0;--f){
        auto& map=maps[f];
        if(!follow(map.exit))return fail("descent",world(map.exit));
        auto path=map.path(map.reachable(map.exit));
        std::reverse(path.begin(),path.end());
        for(auto p:path)if(!follow(p))return fail("exit",world(p));
    }
    if(!walk(game,outside))return fail("outdoors",outside);
    lookAt(game,door.pose.p);capture("returned");
    info("outside",outside);
    if(living&&recipe.taps.empty())return fail("no working sink",outside);
    log<<"taps="<<recipe.taps.size()<<" visited="<<visited<<"/"<<bp.rooms.size()<<" passed=1\n";
    return visited==bp.rooms.size()?0:1;
}

int cabinetProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder,WorldGeneration generation){
    std::filesystem::create_directories(folder);
    std::ofstream log(folder/"cabinet.txt");
    const auto region=getRegion(seed,0,0);
    std::vector<const NetworkLot*> homes;
    for(const auto& lot:region->lots)
        if(!lot.isPark&&(lot.archetype==BuildingArchetype::DetachedHouse||lot.archetype==BuildingArchetype::TwoStoryHouse||
                        lot.archetype==BuildingArchetype::HillsideDwelling))homes.push_back(&lot);
    std::sort(homes.begin(),homes.end(),[](const auto* a,const auto* b){
        return planar(a->center,{11,0,3.5f})<planar(b->center,{11,0,3.5f});
    });
    for(const auto* lot:homes){
        Chunk recipe;recipe.key=lot->ownerChunk;emitBuilding(recipe,*lot,false,generation>=WorldGeneration::Neighborhood,generation==WorldGeneration::Living);
        const auto opening=std::ranges::find_if(recipe.entities,[](const Entity& e){return e.role==Role::Door;});
        if(opening==recipe.entities.end())continue;
        for(const auto& cabinet:recipe.entities){
            if(cabinet.role!=Role::CabinetDoor)continue;
            const auto stock=std::ranges::find_if(recipe.entities,[&](const Entity& e){
                return e.role==Role::Prop&&e.mass<=1.1f&&length(e.pose.p-cabinet.pose.p)<.50f;
            });
            if(stock==recipe.entities.end())continue;
            Session game(seed,renderer,folder/"cabinet.sav",generation);
            game.setExtendedView(false);
            const auto forward=rotate(opening->pose.q,{0,0,1});
            const auto outside=opening->pose.p-forward*2.7f;
            const auto threshold=opening->pose.p+forward*1.1f;
            if(generation>=WorldGeneration::Neighborhood){
                const auto street=opening->pose.p-forward*9.f+rotate(opening->pose.q,{3,0,0});
                game.debugSpawn(street.x,street.z);settle(game);
                lookAt(game,lot->center+Vec3{0,1.35f*lot->floors,0});game.draw(1.f,false);renderer.capture(folder/"exterior.bmp");
            }
            game.debugSpawn(outside.x,outside.z);settle(game);
            if(generation>=WorldGeneration::Neighborhood){
                lookAt(game,opening->pose.p+Vec3{0,.9f,0});game.draw(1.f,false);renderer.capture(folder/"entry.bmp");
            }
            lookAt(game,opening->pose.p);game.step({.use=true},tick);walkFrames(game,145);
            if(std::abs(game.inspectDoor(opening->id).angle)<1.15f||!walk(game,threshold))continue;
            const auto normal=rotate(cabinet.pose.q,{0,0,1});
            const auto right=rotate(cabinet.pose.q,{1,0,0});
            const auto front=cabinet.pose.p-normal*1.55f;
            bool visible=false;
            for(const auto stance:{front,front+right*.55f,front-right*.55f,threshold+forward*1.5f}){
                walk(game,stance);
                lookAt(game,cabinet.pose.p);game.draw(1.f,false);
                if(game.hit().id==cabinet.id){visible=true;break;}
            }
            if(!visible){log<<"occluded cabinet lot "<<lot->lotIndex<<'\n';continue;}
            game.step({},tick);
            if(game.hint().find(L"cabinet")==std::wstring::npos){log<<"missing cabinet hint\n";continue;}
            game.draw(1.f,false);renderer.capture(folder/"cabinet-closed.bmp");
            game.step({.use=true},tick);walkFrames(game,150);
            if(std::abs(game.inspectDoor(cabinet.id).angle)<1.1f){log<<"cabinet swing obstructed\n";continue;}
            lookAt(game,game.inspect(stock->id).pose.p);game.draw(1.f,false);
            if(game.hit().id!=stock->id)continue;
            renderer.capture(folder/"cabinet-open.bmp");
            game.step({.use=true},tick);
            if(game.held()!=stock->id)continue;
            for(int i=0;i<21;++i)game.step({.forward=-.55f},tick);
            const auto moved=game.inspect(stock->id).pose.p;
            if(length(moved-stock->pose.p)<.25f)continue;
            if(!game.save())continue;
            game.debugSpawn(outside.x+270.f,outside.z+270.f);settle(game);
            if(game.chunkResident(lot->ownerChunk)||!game.load())continue;
            for(int i=0;i<1200&&!game.chunkResident(lot->ownerChunk);++i){game.stream();std::this_thread::sleep_for(std::chrono::milliseconds(1));}
            const auto restored=game.inspectDoor(cabinet.id);
            if(std::abs(restored.angle)<1.1f||length(game.inspect(stock->id).pose.p-moved)>.15f)continue;
            lookAt(game,game.inspect(cabinet.id).pose.p);game.draw(1.f,false);
            if(game.hit().id!=cabinet.id)continue;
            game.step({.use=true},tick);walkFrames(game,150);
            if(std::abs(game.inspectDoor(cabinet.id).angle)>.12f)continue;
            if(generation>=WorldGeneration::Neighborhood)planEvidence(folder,*lot,log,generation);
            log<<"seed="<<seed<<" lot="<<lot->lotIndex<<" archetype="<<unsigned(lot->archetype)
               <<" entrance="<<opening->pose.p.x<<','<<opening->pose.p.y<<','<<opening->pose.p.z
               <<" cabinet="<<cabinet.pose.p.x<<','<<cabinet.pose.p.y<<','<<cabinet.pose.p.z
               <<" id="<<cabinet.id<<" stock="<<stock->id<<" restored_angle="<<restored.angle<<" passed=1\n";
            return 0;
        }
    }
    log<<"No generated house cleared the complete cabinet route\n";
    return 1;
}

int viewmodelProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    // Compare each render with its own empty-hands frame to isolate the DX11 viewmodel pixels.
    constexpr Camera cameras[]{
        {{0,1.7f,0},{0,0,1},1.12f},{{28,13,-20},{-.27f,.85f,-.45f},.82f}
    };
    for(unsigned i=0;i<std::size(cameras);++i){
        const auto capture=[&](const char* name,std::span<const ViewModelPart> parts){
            renderer.draw(cameras[i],{},false,false,{},parts);
            renderer.capture(folder/(std::string(name)+"-"+std::to_string(i)+".bmp"));
        };
        capture("empty",{});
        capture("marker",makeViewModel(seed,true,false,false));
        capture("mallet",makeViewModel(seed,false,true,false));
        capture("glazer",makeViewModel(seed,false,false,false));
    }
    Session game(seed,renderer,folder/"viewmodel.sav",WorldGeneration::Network);
    settle(game);
    for(const auto hz:{60,120,165,240}){
        float accumulator=0.f;
        for(int frame=0;frame<hz;++frame){
            game.look(std::sin(frame*.89f)*.061f,std::cos(frame*.47f)*.063f);
            accumulator+=1.f/float(hz);
            while(accumulator>=tick){
                const int phase=int(game.stats().ticks%60);
                game.step({.forward=.65f,.jump=phase==29,.crouch=phase<18,
                           .equip=phase==0,.fire=phase==9,.tool=phase==18||phase==30||phase==45},tick);
                accumulator-=tick;
            }
            game.draw(accumulator/tick,false);
            if(frame==hz/3||frame==hz*2/3)
                renderer.capture(folder/("play-"+std::to_string(hz)+"-"+std::to_string(frame)+".bmp"));
        }
    }
    std::ofstream log(folder/"viewmodels.txt");
    const auto progress=game.progress();
    log<<"seed="<<seed<<" rates=60,120,165,240 quest="<<progress.quest<<" rounds="<<progress.markerRounds<<'\n';
    return progress.quest==0?0:1;
}

int tradeProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    std::ofstream log(folder/"trade.txt");
    Session g(seed,renderer,folder/"trade.sav",WorldGeneration::Network);
    settle(g);
    auto fail=[&](const char* why){
        log<<why<<" at "<<g.position().x<<','<<g.position().z<<" held="<<g.held()<<" target="<<g.hit().id<<'\n';
        return 1;
    };
    auto capture=[&](const char* name){g.draw(1,false);renderer.capture(folder/name);};
    if(!walk(g,{11,0,2})||!walk(g,{14.84f,0,3.1f}))return fail("walk");
    lookAt(g,{14.84f,.39f,4.66f});capture("yard.bmp");
    g.step({.use=true},tick);
    const Id item=g.held();
    if(!item||item==starterBox(seed).id)return fail("pickup");
    const auto faceClerk=[&]{lookAt(g,{9.1f,1.f,3.75f});};
    faceClerk();
    if(!walk(g,{11.45f,0,3.5f})||g.held()!=item)return fail("carry");
    faceClerk();g.step({.use=true},tick);capture("offer.bmp");
    if(!g.panelOpen())return fail("talk");
    const bool barter=(seed&1)!=0;
    g.step({.confirm=barter,.click=!barter,.pointerX=.17f,.pointerY=.81f},tick);
    const auto paid=g.progress();
    log<<"item="<<item<<" credits="<<paid.credits<<" provisions="<<paid.provisions<<'\n';
    if(g.held()||paid.purchases[0]!=item||paid.quest||paid.provisions!=unsigned(barter)||
       paid.credits!=(barter?0u:demand(seed,0)==Supply::Metal?2u:1u))return fail("settlement");
    walkFrames(g,90);
    const auto position=g.inspect(item).pose.p;
    if(!g.save())return fail("save");
    if(!walk(g,{11.5f,0,2})||!walk(g,{22.55f,0,2}))return fail("leave");
    for(float z=10;z<=154;z+=8)if(!walk(g,{22.55f,0,z}))return fail("road");
    if(g.chunkResident({}))return fail("evict");
    if(!g.load())return fail("load");
    for(unsigned i=0;i<2000&&!g.chunkResident({});++i){
        g.stream();std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if(!g.chunkResident({}))return fail("reload yard");
    settle(g);
    log<<"restored distance="<<length(g.inspect(item).pose.p-position)<<" same progress="<<(g.progress()==paid)<<std::endl;
    if(g.progress()!=paid||length(g.inspect(item).pose.p-position)>.25f)return fail("restore");
    lookAt(g,g.inspect(item).pose.p);capture("restored.bmp");
    g.step({.use=true},tick);
    if(g.held()!=item)return fail("reacquire");
    faceClerk();g.step({.use=true},tick);capture("receipt.bmp");
    if(!g.panelOpen())return fail("return panel");
    g.step({.confirm=true},tick);
    if(g.held()||g.progress()!=paid)return fail("duplicate payment");
    log<<"evicted=1 recovered=1 returned=1 duplicate=0 passed=1\n";
    return 0;
}

int sandboxProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder,WorldGeneration generation){
    std::filesystem::create_directories(folder);
    std::ofstream log(folder/"sandbox.txt");
    const auto region=getRegion(seed,0,0);
    // Find a generated POI building (Shopkeeper or BuildingOwner) with an accessible stocked cabinet.
    struct TargetSite {
        NetworkPoiInfo poi{};
        const NetworkLot* lot{};
        Entity door{};
        Entity cabinet{};
        Entity stock{};
    };
    std::optional<TargetSite> site;
    for(const auto& poi:region->pois){
        const auto lotIt=std::find_if(region->lots.begin(),region->lots.end(),[&](const NetworkLot& l){
            return !l.isPark&&l.ownerChunk==poi.homeChunk&&buildingSlotBegin(l.localSlotIdx)==poi.buildingSlotBegin;
        });
        if(lotIt==region->lots.end())continue;
        Chunk recipe;recipe.key=lotIt->ownerChunk;emitBuilding(recipe,*lotIt,false,generation>=WorldGeneration::Neighborhood,generation==WorldGeneration::Living);
        const auto doorIt=std::ranges::find_if(recipe.entities,[](const Entity& e){return e.role==Role::Door;});
        const auto cabIt=std::ranges::find_if(recipe.entities,[](const Entity& e){return e.role==Role::CabinetDoor;});
        if(doorIt==recipe.entities.end()||cabIt==recipe.entities.end())continue;
        const auto stockIt=std::ranges::find_if(recipe.entities,[&](const Entity& e){
            const unsigned offset=(e.id&4095u)>=512u?((e.id&4095u)-512u)%512u:0u;
            return e.role==Role::Prop&&offset==stockedCabinetStockOffset&&supplyKind(e)!=Supply::None;
        });
        if(stockIt==recipe.entities.end())continue;
        site=TargetSite{poi,&(*lotIt),*doorIt,*cabIt,*stockIt};
        break;
    }
    if(!site){
        log<<"No generated POI lot with stocked cabinet found for seed "<<seed<<'\n';
        return 1;
    }

    const auto savePath=folder/"sandbox.sav";
    Session g(seed,renderer,savePath,generation);
    auto fail=[&](const char* why){
        log<<"FAIL: "<<why<<" pos="<<g.position().x<<','<<g.position().z
           <<" y="<<g.position().y<<" held="<<g.held()<<" cargo="<<g.storedCargo()<<" target="<<g.hit().id
           <<" credits="<<g.progress().credits<<" provisions="<<g.progress().provisions<<'\n';
        return 1;
    };
    auto capture=[&](const char* name){g.draw(1.f,false);renderer.capture(folder/name);};
    auto waitChunk=[&](ChunkKey key){
        for(int i=0;i<2000&&!g.chunkResident(key);++i){
            g.stream();std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        settle(g);
        return g.chunkResident(key);
    };

    // Start at the yard with empty pockets. Earn the settlement before travelling.
    settle(g);
    g.step({.lookX=.476f,.lookY=-.296f,.use=true},tick);
    g.step({.lookX=-1.44f-.476f,.lookY=.296f,.use=true},tick);
    g.step({.confirm=true},tick);
    g.step({.use=true},tick);
    g.step({.confirm=true},tick);
    if(g.progress().quest!=2||g.progress().credits!=3||g.held())return fail("yard delivery");
    if(seed&1){
        g.step({.use=true},tick);
        g.step({.confirm=true},tick);
        g.step({.back=true},tick);
        if(g.progress().provisions!=1)return fail("buy provision");
    }
    const unsigned poiRoadNode=nearest(*region,site->lot->access);
    const unsigned yardRoadNode=nearest(*region,{25.5f,0,25.5f});
    auto roadBack=route(*region,poiRoadNode,yardRoadNode);
    if(roadBack.empty())return fail("no road route from POI to starter yard");
    roadBack.push_back({25.5f,0,10.5f});

    auto roadOut=route(*region,yardRoadNode,poiRoadNode);
    roadOut.insert(roadOut.begin(),region->nodes[yardRoadNode].p);
    unsigned wheels=0;float maxVy=0.f,minUpY=1.f;
    const auto outbound=[&]{
        if(!drive(g,roadOut,log,wheels,maxVy,minUpY))return false;
        for(int j=0;j<60;++j)g.step({.jump=true},tick);
        g.step({.use=true},tick);
        walkFrames(g,12);
        return !g.inCar()&&waitChunk(site->lot->ownerChunk);
    };
    if(!walk(g,{11,0,2})||!walk(g,{24,0,2})||!walk(g,{24,0,8}))return fail("yard walk");
    lookAt(g,g.carPoint());
    g.step({.use=true},tick);
    if(!g.inCar()||!outbound())return fail("drive to property");
    const auto doorForward=rotate(site->door.pose.q,{0,0,1});
    if(generation>=WorldGeneration::Neighborhood){
        lookAt(g,site->lot->center+Vec3{0,1.5f*site->lot->floors,0});capture("house-street.bmp");
    }
    const auto doorOutside=site->door.pose.p-doorForward*2.4f;
    const auto doorInside=site->door.pose.p+doorForward*1.15f;

    const auto walkPastCar=[&](Vec3 goal){
        const auto car=g.inspect(carId).pose;
        const auto side=rotate(car.q,{1,0,0}),front=rotate(car.q,{0,0,1});
        const float sign=dot(g.position()-car.p,side)>0?1.f:-1.f;
        if(dot(goal-car.p,side)*sign<0.f){
            const float nearEnd=dot(goal-car.p,front)>0?2.7f:-2.7f;
            for(float offset:{nearEnd,-nearEnd}){
                const auto end=car.p+front*offset;
                if(walk(g,end+side*(sign*1.9f))&&walk(g,end-side*(sign*1.9f)))return walk(g,goal);
                if(dot(g.position()-car.p,side)*sign<0.f)return walk(g,goal);
            }
            return false;
        }
        return walk(g,goal);
    };
    const auto approachLot=[&](Vec3 goal){
        if(walkPastCar(goal))return true;
        // Another car can have stopped behind the one we just left. Walk
        // along its near side to a bumper, cross, then approach the door.
        log<<"detour at "<<g.position().x<<','<<g.position().z<<" goal "<<goal.x<<','<<goal.z<<'\n';
        std::vector<TrafficVehicle> cars;
        g.trafficVehicles(cars);
        const auto start=g.position();
        std::ranges::sort(cars,[&](const auto& a,const auto& b){
            return planar(a.motion.pose.p,start)<planar(b.motion.pose.p,start);
        });
        for(const auto& parked:cars){
            if(!parked.physical||length(parked.motion.linear)>.6f||planar(parked.motion.pose.p,start)>4.f)continue;
            const auto pose=parked.motion.pose;
            auto side=rotate(pose.q,{1,0,0}),front=rotate(pose.q,{0,0,1});
            if(dot(start-pose.p,side)<0)side=side*-1.f;
            if(dot(start-pose.p,front)<0)front=front*-1.f;
            const auto across=side*(parked.half.x+.72f);
            const auto end=pose.p+front*(parked.half.z+.88f);
            if(!walk(g,end+across))continue;
            if(dot(goal-pose.p,side)<0&&!walk(g,end-across))continue;
            if(walk(g,goal))return true;
        }
        return false;
    };
    // A changing queue can block both bumper routes. Back off along the
    // current side, circle the tail with clearance and try the driveway.
    const auto retreat=[&]{
        const auto pose=g.inspect(carId).pose;
        auto side=rotate(pose.q,{1,0,0}),front=rotate(pose.q,{0,0,1});
        if(dot(g.position()-pose.p,side)<0)side=side*-1.f;
        if(dot(g.position()-pose.p,front)<0)front=front*-1.f;
        const auto end=pose.p+front*4.7f;
        return walk(g,end+side*2.6f)&&walk(g,end-side*3.1f)&&walk(g,doorOutside);
    };
    if(!approachLot(doorOutside)&&!retreat()){
        capture("parking-blocked.bmp");
        std::vector<TrafficVehicle> cars;
        g.trafficVehicles(cars);
        for(const auto& car:cars)if(planar(car.motion.pose.p,g.position())<9.f)
            log<<"parking obstacle "<<car.motion.pose.p.x<<','<<car.motion.pose.p.z<<" speed="<<car.wheels.speed<<'\n';
        return fail("walk to property");
    }
    lookAt(g,site->door.pose.p+Vec3{0,.65f,0});capture("house-entry.bmp");
    log<<"site_poi="<<site->poi.npcId<<" ("<<site->poi.label<<") lot="<<site->lot->lotIndex
       <<" stock="<<site->stock.id<<" material="<<int(site->stock.material)<<'\n';

    if(generation>=WorldGeneration::Neighborhood&&net::detail::isResidentialArchetype(site->lot->archetype))
        planEvidence(folder,*site->lot,log,generation);
    // Step 1: Enter building, open cabinet, pick up household/shop cabinet stock.
    lookAt(g,site->door.pose.p);
    g.step({.use=true},tick);
    walkFrames(g,150);
    if(std::abs(g.inspectDoor(site->door.id).angle)<1.1f||!walk(g,doorInside))return fail("enter building");
    if(generation>=WorldGeneration::Neighborhood){
        lookAt(g,doorInside+doorForward*3.f+Vec3{0,.24f,0});capture("house-interior.bmp");
    }
    const auto cabNormal=rotate(site->cabinet.pose.q,{0,0,1});
    const auto cabRight=rotate(site->cabinet.pose.q,{1,0,0});
    const auto cabFront=site->cabinet.pose.p-cabNormal*1.55f;
    bool cabVisible=false;
    for(const auto stance:{cabFront,cabFront+cabRight*.55f,cabFront-cabRight*.55f,doorInside+doorForward*1.4f}){
        walk(g,stance);
        lookAt(g,site->cabinet.pose.p);
        g.draw(1.f,false);
        if(g.hit().id==site->cabinet.id){cabVisible=true;break;}
    }
    if(!cabVisible)return fail("cabinet not visible");
    g.step({.use=true},tick);
    walkFrames(g,150);
    if(std::abs(g.inspectDoor(site->cabinet.id).angle)<1.1f)return fail("open cabinet");
    lookAt(g,g.inspect(site->stock.id).pose.p);
    g.draw(1.f,false);
    if(g.hit().id!=site->stock.id)return fail("cabinet stock not visible");
    capture("sandbox-cabinet-open.bmp");
    g.step({.use=true},tick);
    if(g.held()!=site->stock.id)return fail("pickup cabinet stock");
    log<<"claim_at_pickup="<<g.progress().worldFacts.hasOpenClaim(site->stock.id)<<"\n";

    // Step 2: Carry cabinet stock out to the vehicle, secure it in cargo, and drive to the second buyer.
    auto facePoint=[&](Vec3 pt){pt.y=g.camera(1.f).eye.y;lookAt(g,pt);};
    // Back away until the stock is free of the cabinet before turning.
    if(!walk(g,doorInside)||g.held()!=site->stock.id)return fail("back away from cabinet");
    walkFrames(g,24);
    facePoint(doorOutside);
    walkFrames(g,26);
    if(!walk(g,doorOutside)||g.held()!=site->stock.id)return fail("carry outside");
    const Vec3 carApproach=g.carPoint()+unit(Vec3{doorOutside.x-g.carPoint().x,0,doorOutside.z-g.carPoint().z})*2.1f;
    facePoint(carApproach);
    if(!walk(g,carApproach)||g.held()!=site->stock.id){
        // If roadside terrain slopes between door and node, approach via lot access point first.
        facePoint(site->lot->access);
        walk(g,site->lot->access);
        facePoint(carApproach);
        if(!walk(g,carApproach)||g.held()!=site->stock.id)return fail("carry to car");
    }
    if(!g.progress().worldFacts.hasOpenClaim(site->stock.id)||
       !g.progress().propertyClaims.contains(site->poi.npcId))return fail("open claim not recorded when visible to owner");
    lookAt(g,g.carPoint());
    g.step({.use=true},tick);
    if(g.storedCargo()!=site->stock.id||g.held()!=0)return fail("secure cargo");
    capture("sandbox-cargo-loaded.bmp");
    g.step({.use=true},tick);
    if(!g.inCar())return fail("enter car");

    if(!drive(g,roadBack,log,wheels,maxVy,minUpY))return fail("drive cargo to second buyer");
    for(int i=0;i<60;++i)g.step({.jump=true},tick);
    if(g.storedCargo()!=site->stock.id)return fail("cargo lost in transit");

    // Step 3: Exit car, unload cargo, carry to second buyer (Yard Clerk), offer -> verify REFUSAL under open claim.
    g.step({.use=true},tick);
    walkFrames(g,12);
    if(g.inCar())return fail("exit car");
    lookAt(g,g.carPoint());
    g.step({.run=true,.use=true},tick);
    if(g.storedCargo()!=0)return fail("unload cargo");
    walkFrames(g,30);
    const Vec3 unloadedPos=g.inspect(site->stock.id).pose.p;
    const Vec3 toItem=unit(Vec3{unloadedPos.x-g.position().x,0,unloadedPos.z-g.position().z});
    walk(g,unloadedPos-toItem*1.25f);
    lookAt(g,g.inspect(site->stock.id).pose.p);
    g.step({.use=true},tick);
    if(g.held()!=site->stock.id)return fail("reacquire unloaded cargo");

    const auto faceClerk=[&]{lookAt(g,{9.10f,1.05f,3.75f});};
    // Raise the item beside the bumper and walk around the parked chassis.
    facePoint(unloadedPos);
    walkFrames(g,36);
    const auto rear=g.carPoint()+Vec3{0,0,3.3f};
    if(g.position().z<rear.z-.6f&&!walk(g,{g.position().x,0,rear.z-.5f}))return fail("clear rear");
    facePoint({22.55f,0,rear.z});
    if(!walk(g,{22.55f,0,rear.z})||!g.held())return fail("cross behind car");
    facePoint({22.55f,0,6.f});
    if(!walk(g,{22.55f,0,6.f})||!walk(g,{21.f,0,6.f})||!walk(g,{20.f,0,2.f}))return fail("walk along verge");
    facePoint({11.5f,0,2.f});
    if(!walk(g,{11.5f,0,2.f}))return fail("walk across yard");
    facePoint({11.45f,0,3.5f});
    if(!walk(g,{11.45f,0,3.5f})||g.held()!=site->stock.id)return fail("carry to second buyer");
    faceClerk();
    walkFrames(g,45);
    g.step({.use=true},tick);
    if(!g.panelOpen())return fail("open second buyer exchange panel");
    capture("sandbox-refused.bmp");

    const auto beforeRefusal=g.progress();
    // Attempt cash sale -> MUST BE REFUSED.
    g.step({.click=true,.pointerX=.17f,.pointerY=.81f},tick);
    const bool cashRefused=g.held()==site->stock.id&&g.panelOpen()&&
        g.progress().credits==beforeRefusal.credits&&g.progress().provisions==beforeRefusal.provisions&&
        g.progress().purchases[0]==0&&g.lastPanelFeedback().find(L"Refused")!=std::wstring::npos;
    // Attempt barter -> MUST ALSO BE REFUSED.
    g.step({.confirm=true},tick);
    const bool barterRefused=g.held()==site->stock.id&&g.panelOpen()&&
        g.progress().credits==beforeRefusal.credits&&g.progress().provisions==beforeRefusal.provisions&&
        g.progress().purchases[0]==0&&g.lastPanelFeedback().find(L"Refused")!=std::wstring::npos;
    if(!cashRefused||!barterRefused)return fail("second buyer did not refuse claimed possession");
    log<<"refused_cash="<<cashRefused<<" refused_barter="<<barterRefused<<'\n';

    // Use earned credits or a purchased provision to clear title before selling.
    g.step({.use=true},tick);
    const bool settled=g.progress().provisions==0&&
        g.progress().credits+(beforeRefusal.provisions?0u:2u)==beforeRefusal.credits&&
        !g.progress().worldFacts.hasOpenClaim(site->stock.id)&&
        g.progress().propertyClaims.at(site->poi.npcId).state==ClaimState::Settled;
    if(!settled)return fail("claim settlement failed");
    const auto afterSettlement=g.progress();
    const unsigned expectedValue=supplyKind(site->stock)==demand(seed,0)?2u:1u;
    g.step({.click=true,.pointerX=.17f,.pointerY=.81f},tick);
    const auto soldProgress=g.progress();
    const auto* soldRec=soldProgress.worldFacts.findOwnership(site->stock.id);
    if(g.held()!=0||soldProgress.credits!=afterSettlement.credits+expectedValue||
       soldProgress.purchases[0]!=site->stock.id||!soldRec||
       soldRec->currentOwner!=Gameplay::clerkId||soldRec->dispute!=DisputeState::None){
        return fail("sale after settlement did not transfer ownership/credits");
    }
    capture("sandbox-sold.bmp");
    walkFrames(g,75);
    const auto soldBody=g.inspect(site->stock.id);
    const Vec3 soldPos=soldBody.pose.p;
    log<<"saved_speed="<<length(soldBody.linear)<<" saved_spin="<<length(soldBody.angular)<<std::endl;
    log<<"settled=1 sold_credits="<<soldProgress.credits<<" sold_provisions="<<soldProgress.provisions
       <<" owner="<<soldRec->currentOwner<<'\n';

    // Step 5: Save the fact graph, evict chunks, reload save, revisit BOTH owners.
    if(!g.save())return fail("save world facts");
    SaveState diskCheck{};
    if(!readSave(savePath,seed,diskCheck)||diskCheck.progress!=soldProgress)return fail("world facts readback mismatch");

    // Walk away to evict starter yard chunk.
    if(!walk(g,{11.5f,0,2.f})||!walk(g,{22.55f,0,2.f}))return fail("leave yard for eviction");
    // Cross at a gap. The original waypoint at z=26 was in the middle
    // of live cross traffic, so a stopped car could occupy it indefinitely.
    for(float z=10.f;z<=154.f;z+=8.f){
        if(z==26.f){
            const Vec3 curb{22.55f,0,20.f};
            if(!walk(g,curb))return fail("reach crossing");
            std::vector<TrafficVehicle> cars;
            for(int wait=0;wait<360;++wait){
                g.trafficVehicles(cars);
                const bool busy=std::ranges::any_of(cars,[](const auto& car){
                    const auto p=car.motion.pose.p,v=car.motion.linear;
                    if(!car.physical||std::abs(p.z-25.5f)>4.5f)return false;
                    const auto end=p+v*1.8f;
                    return std::min(p.x,end.x)<25.f&&std::max(p.x,end.x)>20.f;
                });
                if(!busy)break;
                g.step({},tick);
            }
            continue;
        }
        if(walk(g,{22.55f,0,z}))continue;
        const auto p=g.position();
        log<<"verge detour from "<<p.x<<','<<p.z<<" goal z="<<z<<'\n';
        lookAt(g,{22.55f,p.y+1.f,z});capture("verge-obstacle.bmp");
        std::vector<TrafficVehicle> cars;
        g.trafficVehicles(cars);
        for(auto& car:cars)if(planar(p,car.motion.pose.p)<7.f)
            log<<"nearby "<<car.id<<" at "<<car.motion.pose.p.x<<','<<car.motion.pose.p.z<<'\n';
        // A second driver may have queued during the crossing. Take a
        // wider path past the bumper, then regain the same roadside.
        bool passed=false;
        for(float x:{19.1f,16.2f,28.8f}){
            if(!walk(g,{x,0,p.z-1.3f})||!walk(g,{x,0,z+2.4f}))continue;
            if(walk(g,{22.55f,0,z+2.4f})){passed=true;break;}
        }
        if(!passed)return fail("eviction walk");
    }
    if(g.chunkResident({}))return fail("yard chunk did not evict");

    if(!g.load())return fail("reload world facts");
    for(int j=0;j<2000&&!g.chunkResident({});++j){
        g.stream();std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if(!g.chunkResident({}))return fail("stream yard after reload");
    const auto restored=g.inspect(site->stock.id);
    if(length(restored.linear-soldBody.linear)>.001f||length(restored.angular-soldBody.angular)>.001f)
        return fail("restored momentum");
    const float posDrift=length(g.inspect(site->stock.id).pose.p-soldPos);
    if(g.progress()!=soldProgress||posDrift>.001f)return fail("restored state or transform drifted");

    // Compare the restored moving body before advancing the physics clock.
    walkFrames(g,6);
    if(planar(g.position(),soldPos)>2.f){
        const auto dir=unit(Vec3{g.position().x-soldPos.x,0,g.position().z-soldPos.z});
        if(!walk(g,soldPos+dir*1.4f))return fail("approach sold item");
    }
    lookAt(g,g.inspect(site->stock.id).pose.p);
    g.step({.use=true},tick);
    if(g.held()!=site->stock.id)return fail("reacquire sold item after reload");
    faceClerk();
    g.step({.use=true},tick);
    if(!g.panelOpen())return fail("reopen second buyer panel");
    g.step({.confirm=true},tick);
    if(g.held()!=0||g.progress()!=soldProgress)return fail("duplicate payment on revisit to second buyer");

    // Revisit original household/shop owner: verify claim stays Settled, no duplicate reward, ownership intact.
    const Vec3 ownerAway=rotate(yawRotation(site->lot->yaw),{0,0,-1});
    const Vec3 ownerApproach=site->poi.npcPos+ownerAway*1.7f;
    g.step({.back=true},tick);
    if(!walk(g,{11.5f,0,2.f})||!walk(g,{22.55f,0,2.f}))return fail("leave yard");
    if(!walk(g,g.carPoint()+Vec3{-2.f,0,0}))return fail("approach parked car");
    lookAt(g,g.carPoint());
    g.step({.use=true},tick);
    if(!g.inCar())return fail("enter parked car");
    // Three-point turn before merging. Stop reversing at the edge of the road.
    for(int j=0;j<165;++j){
        const auto car=g.inspect(carId).pose;
        if(car.p.x<22.95f||rotate(car.q,{0,0,1}).z>-.18f)break;
        g.step({.forward=std::clamp((-2.6f-g.traffic().speed)*.36f,-.5f,.4f),.side=1.f},tick);
    }
    for(int j=0;j<35;++j)g.step({.jump=true},tick);
    for(int j=0;j<165;++j){
        const auto car=g.inspect(carId).pose;
        if(rotate(car.q,{0,0,1}).z>.94f||car.p.x>27.8f)break;
        g.step({.forward=std::clamp((3.f-g.traffic().speed)*.36f,-.5f,.65f),.side=-1.f},tick);
    }
    if(!outbound())return fail("return drive");
    if(!approachLot(ownerApproach))return fail("walk to original owner");
    if(!waitChunk(site->lot->ownerChunk))return fail("stream original owner chunk on revisit");
    const Vec3 ownerPos{site->poi.npcPos.x,net::groundHeight(seed,site->poi.npcPos.x,site->poi.npcPos.z)+1.1f,site->poi.npcPos.z};
    lookAt(g,ownerPos);
    g.draw(1.f,false);
    g.step({.use=true},tick);
    if(!g.panelOpen())return fail("reopen original owner panel");
    g.step({.use=true},tick);
    g.step({.click=true,.pointerX=.46f,.pointerY=.81f},tick);
    g.step({.back=true},tick);
    const auto finalProgress=g.progress();
    const auto* finalRec=finalProgress.worldFacts.findOwnership(site->stock.id);
    if(finalProgress!=soldProgress||!finalRec||finalRec->currentOwner!=Gameplay::clerkId||
       finalProgress.propertyClaims.at(site->poi.npcId).state!=ClaimState::Settled){
        return fail("original owner revisit altered balances or ownership");
    }
    log<<"evicted=1 reloaded=1 pos_drift="<<posDrift<<" second_buyer_dupes=0 original_owner_dupes=0 passed=1\n";
    return 0;
}

int queueProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    std::ofstream trace(folder/"queue.csv"),log(folder/"queue.txt"),roll(folder/"wheel-motion.csv");
    roll<<"tick,speed,steer,FL,FR,RL,RR,stepFL,stepFR,stepRL,stepRR\n";
    Session game(seed,renderer,folder/"queue.sav",WorldGeneration::Network);
    settle(game);
    if(!walk(game,{11,0,2})||!walk(game,{24,0,2})||!walk(game,{24,0,8}))return 1;
    game.step({.use=true},tick);
    if(!game.inCar())return 1;
    const auto region=getRegion(seed,0,0);
    std::vector<TrafficVehicle> cars;
    trace<<"tick,id,x,z,vx,vz,speed,steer,gas,brake,ax,az,bx,bz,physical,y,up,qx,qy,qz,qw,vy\n";
    // Remain in one session, using only the same controls as a player.
    Id first=0,second=0,leader=0;
    // Wait an extra second for the slower freight classes to finish braking.
    constexpr int releaseTick=700;
    int stopped=0,held=0,together=0,followed=0;
    bool firstGone=false,secondGone=false,turned=false,passing=false,passed=false;
    float minGap=100.f,minSide=100.f,maxOutside=-100.f;
    unsigned impacts=0;
    std::map<Id,Vec3> previous;
    auto capture=[&](const char* name){game.draw(1,false);renderer.capture(folder/name);};
    for(int n=0;n<4200;++n){
        const auto m=game.inspect(carId);
        const auto p=m.pose.p;
        const auto f=rotate(m.pose.q,{0,0,1});
        const float speed=game.traffic().speed;
        game.trafficVehicles(cars);
        auto findCar=[&](Id id)->const TrafficVehicle*{
            for(const auto& c:cars)if(c.physical&&c.id==id)return &c;
            return nullptr;
        };
        std::map<Id,Vec3> current;
        for(const auto& c:cars)if(c.physical){
            const auto q=c.motion.pose.p;
            if(previous.contains(c.id)&&length(q-previous.at(c.id))>.45f){
                log<<"discontinuous body "<<n<<' '<<c.id<<'\n';return 1;
            }
            if(!previous.contains(c.id))log<<"traffic "<<c.id<<" "<<vehicleClassName(c.kind)
                <<" size="<<c.half.x*2<<","<<c.half.z*2<<" mass="<<c.mass<<'\n';
            current.emplace(c.id,q);
            if(n<releaseTick&&std::abs(q.x-26.67f)<.8f&&std::abs(p.z-18.f)<.6f){
                if(!first&&p.z-q.z>4&&p.z-q.z<6)first=c.id;
                if(!second&&p.z-q.z>9&&p.z-q.z<11&&c.id!=first)second=c.id;
            }
            if(!leader&&p.z>80&&q.x>29&&std::abs(q.z-122.67f)<1&&c.motion.linear.x<-.1f)leader=c.id;
            if(c.id!=first&&c.id!=second&&c.id!=leader)continue;
            // Distance to the actual generated road union, including the turn.
            float outside=1.e6f;
            for(const auto& e:region->edges){
                if(e.kind==RoadClass::Driveway)continue;
                auto a=region->nodes[e.from].p,v=region->nodes[e.to].p-a;
                v.y=0;
                outside=std::min(outside,planar(q,a+v*std::clamp(dot(q-a,v)/std::max(.01f,dot(v,v)),0.f,1.f))-e.halfWidth);
            }
            maxOutside=std::max(maxOutside,outside);
        }
        previous.swap(current);
        const auto one=findCar(first),two=findCar(second),ahead=findCar(leader);
        if(!game.inCar()||std::abs(p.x-25.5f)>2.27f){log<<"player left road "<<n;return 1;}
        if(first&&!one&&!firstGone){log<<"lost front "<<n;return 1;}
        if(second&&!two&&!secondGone){log<<"lost rear "<<n;return 1;}
        if(leader&&!ahead&&!passed){log<<"lost turning car "<<n;return 1;}
        if(one&&one->motion.pose.p.z>26.f)firstGone=true;
        if(two&&two->motion.pose.p.z>25.5f)secondGone=true;
        if(one&&two&&!secondGone){
            const float gap=one->motion.pose.p.z-two->motion.pose.p.z-one->half.z-two->half.z;
            if(!firstGone)minGap=std::min(minGap,gap);
            if(n<releaseTick&&one->controls.brake&&two->controls.brake&&std::abs(speed)<.2f&&
               length(one->motion.linear)<.2f&&length(two->motion.linear)<.2f)++stopped;
            else stopped=0;
            held=std::max(held,stopped);
            if(stopped==65){
                game.look(3.14159265f,0);capture("queue.bmp");game.look(-3.14159265f,0);
            }

        }
        if(ahead){
            const auto q=ahead->motion.pose.p;
            if(q.z>130&&std::abs(q.x-26.67f)<1.f)turned=true;
            if(turned&&ahead->controls.brake&&q.z-p.z>4&&q.z-p.z<7&&
                std::abs(speed)<.35f&&length(ahead->motion.linear)<.25f)++together;
            else together=0;
            followed=std::max(followed,together);
            if(together==20)capture("following.bmp");
            if(!passing&&!passed&&p.z>155&&q.z>p.z&&
               std::ranges::none_of(cars,[&](const auto& c){
                   auto d=c.motion.pose.p-p;
                   return c.id!=leader&&d.z>-6&&d.z<54&&c.motion.pose.p.x<25.7f&&c.motion.pose.p.x>21;
               }))passing=true;
            if(passing&&std::abs(q.z-p.z)<3.3f){
                if(minSide==100.f)capture("pass.bmp");
                minSide=std::min(minSide,q.x-p.x-.88f-ahead->half.x);
            }
            if(passing&&p.z>q.z+6){passed=true;passing=false;}
        }
        float cruise=passing?12.f:passed?8.f:6.f;
        if(p.z>143&&!passing&&!passed)cruise=8.f;
        if(p.z>24&&p.z<65)cruise=4.f;
        if(n<releaseTick)cruise=std::min(cruise,std::max(0.f,18.f-p.z));
        for(const auto& c:cars){
            const auto d=c.motion.pose.p-p;
            if(c.physical&&d.z>0&&std::abs(c.motion.pose.p.x-26.67f)<2.1f&&!(passing&&c.id==leader))
                cruise=std::min(cruise,std::max(0.f,(d.z-5.f)*1.6f));
        }
        const float angle=std::atan2((passing?24.12f:26.67f)-p.x,std::max(5.f,speed*.72f))-std::atan2(f.x,f.z);
        Input input{.forward=std::clamp((cruise-speed)*.4f,0.f,.9f),.side=std::clamp(angle*3.f,-1.f,1.f),.jump=speed>cruise+.3f||cruise<.15f};
        auto record=[&](Id id,const Motion& body,float v,DriveInput in,Vec3 a,Vec3 b,bool physical){
            const auto pos=body.pose.p;
            trace<<n<<','<<id<<','<<pos.x<<','<<pos.z<<','<<body.linear.x<<','<<body.linear.z<<','<<v<<','<<in.steer<<','<<in.throttle<<','<<in.brake<<','<<a.x<<','<<a.z<<','<<b.x<<','<<b.z<<','<<physical<<','<<pos.y<<','<<rotate(body.pose.q,{0,1,0}).y<<','<<body.pose.q.x<<','<<body.pose.q.y<<','<<body.pose.q.z<<','<<body.pose.q.w<<','<<body.linear.y<<'\n';
        };
        if(n%6==0){
            record(0,m,speed,{input.forward,input.side,input.jump},{},{},true);
            for(const auto& c:cars)record(c.id,c.motion,c.wheels.speed,c.controls,c.from,c.to,c.physical);
        }
        input.changeView=n==490||n==540||n==900||n==1100;
        game.step(input,tick);
        if(n==1000)capture("driver-seat.bmp");
        if(n==525)capture("cockpit-rest.bmp");
        if(n==1005){
            game.look(0,-.42f);capture("steering.bmp");game.look(0,.42f);
            game.look(.40f,-.22f);capture("cockpit-console.bmp");game.look(-.40f,.22f);
        }
        const auto tire=game.traffic();
        roll<<n<<','<<tire.speed<<','<<tire.steering;
        for(auto v:tire.wheelAngle)roll<<','<<v;
        for(auto v:tire.wheelStep)roll<<','<<v;
        roll<<'\n';
        if(n>=132&&n<=150&&n%3==0){
            game.look(1.5707963f,.095f);
            capture(("wheels-"+std::to_string(n)+".bmp").c_str());
            game.look(-1.5707963f,-.095f);
        }
        for(auto hit:game.impacts())if((hit.body>>56)==0xfe||(hit.other>>56)==0xfe){
            log<<"impact "<<n<<' '<<hit.body<<' '<<hit.other<<'\n';++impacts;
        }
        if(n%60==0)game.draw(1,false);
        if(p.z>219.f)break;
    }
    log<<"end "<<game.carPoint().x<<' '<<game.carPoint().z<<" impacts "<<impacts<<'\n';
    log<<"first="<<first<<" second="<<second<<" held_ticks="<<held<<" gap_m="<<minGap
       <<" cleared="<<firstGone<<secondGone<<" leader="<<leader<<" turned="<<turned
       <<" follow_ticks="<<followed<<" passed="<<passed<<" side_m="<<minSide<<" outside_m="<<maxOutside<<'\n';
    return game.inCar()&&game.carPoint().z>219&&std::abs(game.carPoint().x-26.67f)<.45f&&impacts==0&&held>=90&&minGap>.7f&&firstGone&&secondGone&&
           turned&&followed>=30&&passed&&minSide>.3f&&minSide<10&&maxOutside<=0?0:1;
}

int trafficProof(Renderer& renderer,unsigned seed,const std::filesystem::path& folder){
    std::filesystem::create_directories(folder);
    std::ofstream trace(folder/"traffic.csv"),log(folder/"traffic.txt");
    trace<<"tick,id,physical,x,y,z,qx,qy,qz,qw,vx,vy,vz,steer,throttle,brake,handbrake,contacts,speed,yaw_rate,from_x,from_z,to_x,to_z,slip_0,slip_1,slip_2,slip_3,surface_0,surface_1,surface_2,surface_3\n";
    const auto region=getRegion(seed,0,0);
    Session game(seed,renderer,folder/"traffic.sav",WorldGeneration::Network);
    std::vector<TrafficVehicle> cars;
    std::map<Id,bool> last;
    unsigned peak=0,promotions=0,demotions=0,contacts=0;
    struct Sample { SettlementType settlement; std::optional<RoadClass> road; const char* label; };
    constexpr Sample samples[]{
        {SettlementType::CityDistrict,std::nullopt,"city"},{SettlementType::Town,std::nullopt,"town"},
        {SettlementType::HillsideVillage,std::nullopt,"ridge"},{SettlementType::HillsideVillage,RoadClass::CountryGravel,"gravel"}};
    for(const auto& sample:samples){
        const auto settlement=std::ranges::find_if(region->settlements,[&](const auto& s){return s.type==sample.settlement;});
        if(settlement==region->settlements.end())continue;
        const RoadEdge* closest=nullptr;
        float distance=10000.f;
        for(const auto& e:region->edges){
            if(e.kind==RoadClass::Driveway||e.length<9.f||(sample.road&&e.kind!=*sample.road))continue;
            auto midpoint=(region->nodes[e.from].p+region->nodes[e.to].p)*.5f;
            if(const float d=planar(midpoint,settlement->center);d<distance){distance=d;closest=&e;}
        }
        if(!closest)continue;
        const auto a=region->nodes[closest->from].p,b=region->nodes[closest->to].p;
        const auto forward=unit(Vec3{b.x-a.x,0,b.z-a.z}),right=Vec3{forward.z,0,-forward.x};
        const auto from=a+right*(closest->halfWidth+.58f),end=b+right*(closest->halfWidth+.58f);
        game.debugSpawn(from.x,from.z);settle(game);
        for(int frame=0;frame<660;++frame){
            if(frame%160==0)lookAt(game,game.position()+forward*8.f-right*2.f+Vec3{0,1.35f,0});
            const auto pos=game.position();const auto view=game.camera(1.f).forward;
            const auto heading=unit(Vec3{view.x,0,view.z});
            const auto destination=frame<360?end:from;
            auto wish=destination-pos;wish.y=0;
            if(length(wish)>.45f)wish=unit(wish)*.65f;else wish={};
            game.step({.forward=dot(wish,heading),.side=dot(wish,{heading.z,0,-heading.x})},tick);
            peak=std::max(peak,game.traffic().physicalTraffic);
            contacts+=static_cast<unsigned>(std::ranges::count_if(game.impacts(),[](const auto& impact){return (impact.body>>56)==0xfe||(impact.other>>56)==0xfe;}));
            if(frame%6)continue;
            game.trafficVehicles(cars);
            for(const auto& car:cars){
                if(auto it=last.find(car.id);it!=last.end()&&it->second!=car.physical){if(car.physical)++promotions;else ++demotions;}
                last[car.id]=car.physical;
                const auto& p=car.motion.pose.p;const auto& q=car.motion.pose.q;const auto& v=car.motion.linear;
                trace<<game.stats().ticks<<','<<car.id<<','<<car.physical<<','<<p.x<<','<<p.y<<','<<p.z<<','<<q.x<<','<<q.y<<','<<q.z<<','<<q.w<<','
                     <<v.x<<','<<v.y<<','<<v.z<<','<<car.controls.steer<<','<<car.controls.throttle<<','<<car.controls.brake<<','<<car.controls.handbrake<<','
                     <<car.wheels.wheelContacts<<','<<car.wheels.speed<<','<<car.wheels.yawRate<<','<<car.from.x<<','<<car.from.z<<','<<car.to.x<<','<<car.to.z;
                for(const auto& tire:car.wheels.tires)trace<<','<<tire.slip;
                for(const auto& tire:car.wheels.tires)trace<<','<<unsigned(tire.surface);
                trace<<'\n';
            }
            if(frame==96||frame==240){game.draw(1.f,false);renderer.capture(folder/(std::string(sample.label)+"-"+std::to_string(frame)+".bmp"));}
        }
        log<<sample.label<<' '<<settlement->name<<" road_class="<<unsigned(closest->kind)<<" x="<<from.x<<" z="<<from.z<<'\n';
    }
    log<<"peak_physical="<<peak<<" promotions="<<promotions<<" demotions="<<demotions<<" traffic_contacts="<<contacts<<'\n';
    return peak>4&&promotions>0?0:1;
}
}
