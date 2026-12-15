#include "persistence.hpp"
#include "building_grammar.hpp"
#include "mobility.hpp"
#include "world.hpp"
#include <windows.h>
#include <bit>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
namespace cg {
namespace {
std::ostream& operator<<(std::ostream& s,Vec3 v){return s<<v.x<<' '<<v.y<<' '<<v.z;}
std::istream& operator>>(std::istream& s,Vec3& v){return s>>v.x>>v.y>>v.z;}
std::ostream& operator<<(std::ostream& s,Pose p){return s<<p.p<<' '<<p.q.x<<' '<<p.q.y<<' '<<p.q.z<<' '<<p.q.w;}
std::istream& operator>>(std::istream& s,Pose& p){return s>>p.p>>p.q.x>>p.q.y>>p.q.z>>p.q.w;}
bool valid(Vec3 p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&length(p)<1000000.f;}
bool valid(Pose p){const auto q=p.q;float n=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;return valid(p.p)&&n>.99f&&n<1.01f;}
bool validTimber(const SaveState& state,unsigned seed){
    const auto& work=state.progress.timber;
    if(!regionalWorld(state.generation))return work==TimberWork{};
    if((work.damaged|work.reported|work.restored|work.easement|work.consumed)>3 ||
       (work.reported&~work.damaged) || (work.easement&~work.damaged) || (work.easement&1u) ||
       (work.easement&work.reported) ||
       std::popcount(work.restored)>std::popcount(work.consumed) ||
       (work.consumed&&!work.stockReleased))return false;
    for(unsigned index=0;index<2;++index)
        if((work.consumed&(1u<<index))&&state.bodies.contains(workshopBundle(seed,index)))return false;
    return true;
}
bool validPurchases(const SaveState& s){
    const auto& items=s.progress.purchases;
    for(Id id:items)if(id){
        auto body=s.bodies.find(id);
        if(!networkWorld(s.generation)||body==s.bodies.end()||
           supplyKind(body->second.entity)==Supply::None||std::ranges::count(items,id)!=1)return false;
    }
    return true;
}
bool validClaim(Id owner,PropertyClaim claim){
    const auto ownerSlot=owner&4095;
    if(ownerSlot<3900||ownerSlot>3907||(owner>>56)<1||(owner>>56)>239)return false;
    const auto lotStart=512u+512u*((ownerSlot-3900)/2);
    const auto objectSlot=claim.object&4095;
    constexpr Id chunkBits=0x00fffffffffff000ull;
    return (owner&chunkBits)==(claim.object&chunkBits)&&(claim.object>>56)>=1&&(claim.object>>56)<=239&&
        objectSlot>=lotStart&&objectSlot<lotStart+512&&
        claim.state>=ClaimState::Requested&&claim.state<=ClaimState::Declined;
}
bool validWorldFacts(const WorldFactGraph& wf){
    if(wf.ownership.size()>worldFactOwnershipLimit||wf.relationships.size()>worldFactRelationshipLimit||
       wf.needs.size()>worldFactNeedLimit||wf.quests.size()>worldFactQuestLimit)return false;
    for(const auto& [id,rec]:wf.ownership){
        if(!id||id!=rec.entityId||unsigned(rec.dispute)>unsigned(DisputeState::Declined)||
           unsigned(rec.acquired)>unsigned(AcquireMethod::Recovered))return false;
    }
    for(const auto& [id,rel]:wf.relationships){
        if(!id||id!=rel.npcId||rel.trust<-100||rel.trust>100||rel.obligations<-100||rel.obligations>100)return false;
    }
    for(const auto& [id,need]:wf.needs){
        if(!id||id!=need.requesterId||unsigned(need.category)>unsigned(GoodCategory::VehiclePart))return false;
    }
    for(const auto& [id,q]:wf.quests){
        if(!id||id!=q.questId||unsigned(q.category)>unsigned(QuestCategory::Delivery)||
           unsigned(q.status)>unsigned(QuestStatus::Cancelled)||
           unsigned(q.requiredCategory)>unsigned(GoodCategory::VehiclePart))return false;
    }
    return true;
}
}
bool writeSave(const std::filesystem::path& path,unsigned seed,const SaveState& s){
    if(!validTimber(s,seed))return false;
    if(s.bodies.size()>20000||s.explored.size()>explorationLimit||s.brokenPanes.size()>brokenPaneLimit)return false;
    if(s.cargo&&(!s.bodies.contains(s.cargo)||s.bodies.at(s.cargo).entity.role!=Role::Prop||
                 !s.bodies.contains(carId)||s.bodies.at(carId).entity.role!=Role::Vehicle))return false;
    const auto& claims=s.progress.propertyClaims;
    const bool cabinet=std::ranges::any_of(s.bodies,[](const auto& entry){return entry.second.entity.role==Role::CabinetDoor;});
    const bool networkState=cabinet||!claims.empty();
    const bool independentGlazing=s.progress.quest!=2&&(s.progress.glassPackIssued||s.progress.steward.repairs);
    if(!validPurchases(s)||!validWorldFacts(s.progress.worldFacts))return false;
    const bool trades=s.progress.purchases!=std::array<Id,3>{};
    const bool living=s.generation==WorldGeneration::Living;
    if(!s.runningTaps.empty()&&(!living||s.runningTaps.size()>runningTapLimit||
        !std::ranges::all_of(s.runningTaps,[&](Id id){return net::isTapId(id)&&!s.bodies.contains(id);})))return false;
    // Even a fresh v7 slot needs a version able to identify its generator.
    const bool hasWorldFacts=living||!s.progress.worldFacts.empty();
    const bool extended=hasWorldFacts||trades||networkState||independentGlazing;
    if(claims.size()>propertyClaimLimit||(networkState&&!networkWorld(s.generation)))return false;
    for(const auto& [owner,claim]:claims)if(!validClaim(owner,claim))return false;
    std::error_code ec;std::filesystem::create_directories(path.parent_path(),ec);if(ec)return false;
    auto tmp=path;tmp+=L".tmp."+std::to_wstring(GetCurrentProcessId());
    std::ofstream out(tmp,std::ios::trunc);out<<std::setprecision(std::numeric_limits<float>::max_digits10);
    const bool regional=regionalWorld(s.generation);
    out<<"CGWORLD "<<(living?12:hasWorldFacts?11:trades?10:extended?9:regional?8:s.cargo?7:6)<<' '<<seed<<' '<<s.feet<<' '<<s.yaw<<' '<<s.pitch<<' '<<s.driving<<' '<<s.bodies.size()<<' '<<s.progress.quest<<' '<<s.progress.credits<<' '<<s.progress.provisions<<' '<<s.progress.practiceHits<<' '
       <<unsigned(s.generation)<<' '<<s.explored.size()<<' '<<s.progress.orderCount<<' '<<s.progress.orderStage
       <<' '<<s.progress.markerRounds<<' '<<s.progress.markerReserve
       <<' '<<unsigned(s.progress.facts.coilOwner)<<' '<<unsigned(s.progress.facts.keeperNeedsProvision)
       <<' '<<unsigned(s.progress.facts.relayRepaired)
       <<' '<<unsigned(s.progress.glassPackIssued)<<' '<<s.brokenPanes.size()<<' '<<s.progress.steward.request<<' '<<s.progress.steward.repairs;
    if(s.cargo||regional||extended)out<<' '<<s.cargo;
    if(regional||extended){
        const auto& work=s.progress.timber;
        out<<' '<<work.damaged<<' '<<work.reported<<' '<<work.restored<<' '<<work.easement<<' '
           <<work.consumed<<' '<<work.stockReleased;
    }
    out<<'\n';
    for(auto& [id,b]:s.bodies){const auto& e=b.entity;const auto& m=b.motion;
        out<<id<<' '<<int(e.role)<<' '<<int(e.shape)<<' '<<int(e.material)<<' '<<e.pose<<' '<<e.half<<' '<<e.tint<<' '<<e.mass<<' '<<b.home.x<<' '<<b.home.z<<' '<<m.pose<<' '<<m.linear<<' '<<m.angular<<' '<<m.sleeping<<'\n';}
    for(const auto key:s.explored)out<<key.x<<' '<<key.z<<'\n';
    for(const auto id:s.brokenPanes)out<<id<<'\n';
    if(extended){
        out<<claims.size()<<'\n';
        for(const auto& [owner,claim]:claims)out<<owner<<' '<<claim.object<<' '<<unsigned(claim.state)<<'\n';
    }
    if(trades||hasWorldFacts)for(Id id:s.progress.purchases)out<<id<<'\n';
    if(hasWorldFacts){
        const auto& wf=s.progress.worldFacts;
        out<<wf.ownership.size()<<'\n';
        for(const auto& [id,rec]:wf.ownership)
            out<<rec.entityId<<' '<<rec.currentOwner<<' '<<rec.originalOwner<<' '<<rec.homeLotAnchor<<' '
               <<unsigned(rec.dispute)<<' '<<unsigned(rec.acquired)<<'\n';
        out<<wf.relationships.size()<<'\n';
        for(const auto& [id,rel]:wf.relationships)
            out<<rel.npcId<<' '<<rel.trust<<' '<<rel.obligations<<' '<<rel.witnessedGrievances<<' '
               <<rel.completedDeals<<'\n';
        out<<wf.needs.size()<<'\n';
        for(const auto& [id,need]:wf.needs)
            out<<need.requesterId<<' '<<unsigned(need.category)<<' '<<need.preferredEntityId<<' '
               <<unsigned(need.substituteAllowed)<<' '<<need.creditReward<<' '<<need.provisionReward<<' '
               <<unsigned(need.fulfilled)<<' '<<need.fulfilledByEntity<<'\n';
        out<<wf.quests.size()<<'\n';
        for(const auto& [id,q]:wf.quests)
            out<<q.questId<<' '<<unsigned(q.category)<<' '<<unsigned(q.status)<<' '<<q.requesterId<<' '
               <<q.targetEntityId<<' '<<q.counterPartyId<<' '<<unsigned(q.requiredCategory)<<' '
               <<unsigned(q.substituteAllowed)<<' '<<unsigned(q.targetUnavailableFallback)<<' '
               <<q.creditReward<<' '<<q.provisionReward<<'\n';
    }
    if(living){
        out<<s.runningTaps.size()<<'\n';
        for(Id id:s.runningTaps)out<<id<<'\n';
    }
    out.close();if(!out || !MoveFileExW(tmp.c_str(),path.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH)){std::filesystem::remove(tmp,ec);return false;}return true;
}
bool readSave(const std::filesystem::path& path,unsigned seed,SaveState& result){
    std::ifstream in(path);SaveState s;std::string magic;unsigned version=0,fileSeed=0;size_t count=0;
    if(!(in>>magic>>version>>fileSeed>>s.feet>>s.yaw>>s.pitch>>s.driving>>count)||magic!="CGWORLD"||version<1||version>12||fileSeed!=seed||count>20000||!valid(s.feet)||!std::isfinite(s.yaw)||std::abs(s.pitch)>1.51f)return false;
    if(version>=2 && (!(in>>s.progress.quest>>s.progress.credits>>s.progress.provisions>>s.progress.practiceHits)||s.progress.quest>2))return false;
    unsigned exploredCount=0;
    if(version>=3){
        unsigned generator=0;
        auto& p=s.progress;
        const unsigned maxCount=version==3?2u:maxOrders;
        if(!(in>>generator>>exploredCount>>p.orderCount>>p.orderStage>>p.markerRounds>>p.markerReserve))return false;
        const bool validGeneration=generator==unsigned(WorldGeneration::Legacy)||
            (version>=6&&generator==unsigned(WorldGeneration::Ridge))||
            (version>=8&&(generator==unsigned(WorldGeneration::Regional)||generator==unsigned(WorldGeneration::Network)||generator==unsigned(WorldGeneration::Neighborhood)||(version>=11&&generator==unsigned(WorldGeneration::Living))));
        if(!validGeneration||exploredCount>explorationLimit||p.orderCount>maxCount||
           p.orderStage>3||p.markerRounds>3||p.markerReserve>12)return false;
        s.generation=WorldGeneration(generator);
    }
    if(version>=4){
        unsigned owner=0,needs=0,repaired=0;
        if(!(in>>owner>>needs>>repaired)||owner>unsigned(ItemOwner::RelayStation)||needs>1||repaired>1)return false;
        auto& f=s.progress.facts;
        f.coilOwner=ItemOwner(owner);
        f.keeperNeedsProvision=needs!=0;
        f.relayRepaired=repaired!=0;
        if(f.relayRepaired && (f.coilOwner!=ItemOwner::RelayStation || f.keeperNeedsProvision))return false;
        if(f.coilOwner!=ItemOwner::Keeper && f.keeperNeedsProvision)return false;
    }
    unsigned brokenCount=0;
    if(version>=5){
        unsigned issued=0;
        if(!(in>>issued>>brokenCount)||issued>1||brokenCount>brokenPaneLimit)return false;
        s.progress.glassPackIssued=issued!=0;
    }
    if(version>=6 && (!(in>>s.progress.steward.request>>s.progress.steward.repairs)
       ||s.progress.steward.repairs>1000))return false;
    if(version>=7&&!(in>>s.cargo))return false;
    if(version>=8){
        auto& work=s.progress.timber;
        if((version==8&&!regionalWorld(s.generation)) ||
           !(in>>work.damaged>>work.reported>>work.restored>>work.easement>>work.consumed>>work.stockReleased))return false;
    }
    // These effects can only follow the starter handover. Restore its flag without
    // awarding anything, including when an older save contains a stale box edit.
    auto& p=s.progress;
    const unsigned timberCredits=2u*std::popcount(p.timber.restored);
    if(version<10&&p.quest!=2&&(p.credits>timberCredits||p.provisions||p.orderCount||p.orderStage||
                  p.facts.coilOwner!=ItemOwner::Keeper||(version<9&&(p.glassPackIssued||p.steward.repairs))))
        p.quest=2;
    for(size_t i=0;i<count;++i){SavedBody b{};auto& e=b.entity;auto& m=b.motion;int role,shape,mat;
        if(!(in>>e.id>>role>>shape>>mat>>e.pose>>e.half>>e.tint>>e.mass>>b.home.x>>b.home.z>>m.pose>>m.linear>>m.angular>>m.sleeping))return false;
        const int lastRole=version>=9&&networkWorld(s.generation)?int(Role::CabinetDoor):int(Role::Vehicle);
        if(!e.id||role<int(Role::Prop)||role>lastRole||shape<0||shape>int(Shape::Vessel)||mat<0||mat>int(Material::Rubber)||!valid(e.pose)||!valid(m.pose)||!valid(m.linear)||!valid(m.angular)||!valid(e.half)||!valid(e.tint)||!(e.half.x>0&&e.half.y>0&&e.half.z>0&&e.mass>0&&e.mass<1e6f))return false;
        e.role=Role(role);e.shape=Shape(shape);e.material=Material(mat);
        if(version>=5&&e.id==Gameplay::glassPackId&&
           (!s.progress.glassPackIssued||e.role!=Role::Prop||e.material!=Material::Glass||b.home!=ChunkKey{}))return false;
        if(!s.bodies.emplace(e.id,b).second)return false;}
    for(unsigned i=0;i<exploredCount;++i){
        ChunkKey key;
        constexpr int limit=1<<21;
        if(!(in>>key.x>>key.z)||key.x<=-limit||key.x>=limit||key.z<=-limit||key.z>=limit
           ||!s.explored.insert(key).second)return false;
    }
    if(version<3)s.explored.insert(chunkAt(s.feet));
    for(unsigned i=0;i<brokenCount;++i){
        Id id{};
        if(!(in>>id)||(id>>56)<1||(id>>56)>239||s.bodies.contains(id)||!s.brokenPanes.insert(id).second)return false;
    }
    if(version>=9){
        unsigned claimCount{};
        if(!(in>>claimCount)||claimCount>propertyClaimLimit||(claimCount&&!networkWorld(s.generation)))return false;
        for(unsigned i=0;i<claimCount;++i){
            Id owner{},object{};unsigned status{};
            if(!(in>>owner>>object>>status))return false;
            const PropertyClaim claim{object,ClaimState(status)};
            if(!validClaim(owner,claim)||!p.propertyClaims.emplace(owner,claim).second)return false;
        }
    }
    if(version>=10){
        for(auto& id:p.purchases)if(!(in>>id))return false;
        if(!validPurchases(s))return false;
        if(version==10&&p.purchases==std::array<Id,3>{})return false;
    }
    if(version>=11){
        auto& wf=p.worldFacts;
        unsigned ownCount=0,relCount=0,needCount=0,questCount=0;
        if(!(in>>ownCount)||ownCount>worldFactOwnershipLimit)return false;
        for(unsigned i=0;i<ownCount;++i){
            OwnershipRecord rec{};unsigned disp=0,acq=0;
            if(!(in>>rec.entityId>>rec.currentOwner>>rec.originalOwner>>rec.homeLotAnchor>>disp>>acq))return false;
            rec.dispute=DisputeState(disp);rec.acquired=AcquireMethod(acq);
            if(!wf.ownership.emplace(rec.entityId,rec).second)return false;
        }
        if(!(in>>relCount)||relCount>worldFactRelationshipLimit)return false;
        for(unsigned i=0;i<relCount;++i){
            NpcRelationship rel{};
            if(!(in>>rel.npcId>>rel.trust>>rel.obligations>>rel.witnessedGrievances>>rel.completedDeals))return false;
            if(!wf.relationships.emplace(rel.npcId,rel).second)return false;
        }
        if(!(in>>needCount)||needCount>worldFactNeedLimit)return false;
        for(unsigned i=0;i<needCount;++i){
            BusinessNeed need{};unsigned cat=0,sub=0,ful=0;
            if(!(in>>need.requesterId>>cat>>need.preferredEntityId>>sub>>need.creditReward>>need.provisionReward>>ful>>need.fulfilledByEntity))return false;
            if(sub>1||ful>1)return false;
            need.category=GoodCategory(cat);need.substituteAllowed=sub!=0;need.fulfilled=ful!=0;
            if(!wf.needs.emplace(need.requesterId,need).second)return false;
        }
        if(!(in>>questCount)||questCount>worldFactQuestLimit)return false;
        for(unsigned i=0;i<questCount;++i){
            SystemicQuest q{};unsigned cat=0,st=0,reqCat=0,sub=0,fb=0;
            if(!(in>>q.questId>>cat>>st>>q.requesterId>>q.targetEntityId>>q.counterPartyId>>reqCat>>sub>>fb>>q.creditReward>>q.provisionReward))return false;
            if(sub>1||fb>1)return false;
            q.category=QuestCategory(cat);q.status=QuestStatus(st);q.requiredCategory=GoodCategory(reqCat);
            q.substituteAllowed=sub!=0;q.targetUnavailableFallback=fb!=0;
            if(!wf.quests.emplace(q.questId,q).second)return false;
        }
        if((version==11&&wf.empty())||!validWorldFacts(wf))return false;
    }
    if(version>=12){
        unsigned n{};
        if(s.generation!=WorldGeneration::Living||!(in>>n)||n>runningTapLimit)return false;
        for(unsigned i=0;i<n;++i){
            Id id{};
            if(!(in>>id)||!net::isTapId(id)||s.bodies.contains(id)||!s.runningTaps.insert(id).second)return false;
        }
    }
    if(s.progress.steward.request&&!s.brokenPanes.contains(s.progress.steward.request))return false;
    if(s.cargo&&(!s.bodies.contains(s.cargo)||s.bodies.at(s.cargo).entity.role!=Role::Prop||
                 !s.bodies.contains(carId)||s.bodies.at(carId).entity.role!=Role::Vehicle))return false;
    if(!validTimber(s,seed))return false;
    in>>std::ws;if(!in.eof())return false;result=std::move(s);return true;
}
std::optional<std::filesystem::path> readSaveSlot(const std::filesystem::path& path,unsigned seed,
                                                 std::optional<WorldGeneration> generation,SaveState& state){
    const auto matches=[&](const auto& file){
        return readSave(file,seed,state)&&(!generation||state.generation==*generation);
    };
    if(matches(path))return path;
    auto recovery=path;recovery+=L".auto";
    if(matches(recovery))return recovery;
    return std::nullopt;
}
}
