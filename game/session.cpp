#include "session.hpp"
#include "character_recipe.hpp"
#include "building_grammar.hpp"
#include "world_network.hpp"
#include <cmath>
namespace cg {
namespace {
Vec3 facing(float yaw,float pitch){return {std::sin(yaw)*std::cos(pitch),std::sin(pitch),std::cos(yaw)*std::cos(pitch)};}
bool changed(Pose a,Pose b){auto p=a.q,q=b.q;return length(a.p-b.p)>.045f || std::abs(p.x*q.x+p.y*q.y+p.z*q.z+p.w*q.w)<.997f;}
const Entity glassPack{Gameplay::glassPackId,Role::Prop,Shape::Box,Material::Glass,
                       {{11.85f,.95f,5.15f}},{.20f,.10f,.19f},{.68f,1.04f,1.24f},3.f};
const char* propertyName(const Entity& object){
    if(object.shape==Shape::Vessel)return "vessel";
    if(object.shape==Shape::Cylinder)return "tin";
    if(object.mass==6.f)return "stool";
    if(object.half.x<.23f&&object.half.z<.23f)return "counter stock";
    return "wooden fixture";
}
}
Session::Session(unsigned s,Renderer& r,std::filesystem::path p,WorldGeneration generation):
    seed(s),renderer(r),path(std::move(p)),world(s,generation),sampleId(starterBox(s).id),feet(world.spawn()),previousFeet(feet){
    mob.setWorldSeed(seed);
    mob.setPhysicalTraffic(networkWorld(generation));
    if(networkWorld(generation))mob.terrainSurface=[this](float x,float z){return world.surfaceMaterial(x,z);};
}
Session::~Session(){for(auto key:scenery)renderer.unload(key);for(const auto& [key,chunk]:chunks)renderer.unload(key);}
void Session::notify(std::wstring s){message=std::move(s);messageUntil=metrics.ticks+180;}
void Session::mount(const Entity& e,ChunkKey home,const Motion* m){
    if(e.id==cargo)return;
    unsigned stock=0;
    if(timberStock(e.id,stock)&&(play.progress.timber.consumed&(1u<<stock)))return;
    if(e.id==Gameplay::glassPackId&&!play.progress.glassPackIssued)return;
    if(e.id==sampleId&&play.progress.quest==2)return;
    if(e.role==Role::Prop&&home==regionalPoiChunk&&(e.id&4095)==regionalPoiCoilSlot){
        coilId=e.id;
        if(play.progress.facts.coilOwner==ItemOwner::RelayStation)return;
    }
    if(live.contains(e.id))return;
    phy.add(e);
    if(m)phy.restore(e.id,*m);
    const auto p=m?m->pose:e.pose;
    auto& body=live[e.id]={e,home,p,p};
    if(hinged(e.role)){
        const auto hinge=phy.doorStatus(e.id);
        if(std::abs(hinge.angle)>.035f)body.doorState=hinge.state;
    }
}
void Session::mountGlassPack(){
    if(play.progress.glassPackIssued&&!edits.contains(glassPack.id))mount(glassPack,ChunkKey{},nullptr);
}
void Session::setPaneSolid(const Entity& pane,bool solid){
    if(solid)phy.add(pane);
    else phy.remove(pane.id);
    renderer.invalidate(pane.pose.p,21.f); // Cover the probe's secondary sun ray and the pane extent.
}
bool Session::isBlueCottagePane(Id id) const{
    const auto it=panes.find(id);
    if(it==panes.end()||it->second.home!=ChunkKey{})return false;
    const auto slot=id&4095;
    return slot>=blueCottageSlot&&slot<blueCottageSlot+cottageSlotCount;
}
Id Session::brokenBlueCottagePane() const{
    const auto pane=std::find_if(brokenPanes.begin(),brokenPanes.end(),[this](Id id){return isBlueCottagePane(id);});
    return pane==brokenPanes.end()?0:*pane;
}
void Session::damagePane(Id id){
    const auto pane=panes.find(id);
    if(pane==panes.end()||brokenPanes.size()>=brokenPaneLimit||!brokenPanes.insert(id).second)return;
    auto& steward=play.progress.steward;
    const Vec3 witness{9.10f,1.55f,3.75f};
    const Vec3 toPane=pane->second.entity.pose.p-witness;
    if(play.active && !steward.request && length(toPane)<16.f &&
       phy.ray(witness,unit(toPane),length(toPane)+.12f,Gameplay::clerkId).id==id)
        steward.request=id;
    setPaneSolid(pane->second.entity,false);
    if(sound){
        const auto listener=camera(1);
        sound->glassBreak(pane->second.entity.pose.p,listener.eye,unit(cross({0,1,0},listener.forward)),.78f);
    }
    ++paneChanges;
}
void Session::remember(Id id,const Body& b){
    if(timberDebris.contains(id))return;
    auto m=phy.motion(id);if(std::ranges::find(play.progress.purchases,id)!=play.progress.purchases.end()||play.progress.worldFacts.ownership.contains(id)||changed(m.pose,b.entity.pose)||length(m.linear)>.08f||length(m.angular)>.08f)edits[id]={b.entity,b.home,m};else edits.erase(id);
}
void Session::registerSavedCar(){
    if(carActive)return;
    Vec3 pos{25.5f,world.height(25.5f,8)+.78f,8};auto saved=edits.find(carId);
    if(saved!=edits.end())pos=saved->second.motion.pose.p;
    if(!chunks.contains(chunkAt(pos)))return;
    mob.start(phy,pos);if(saved!=edits.end())phy.restore(carId,saved->second.motion);
    prevCar=curCar=phy.motion(carId).pose;carActive=true;
}
void Session::transferCargo(bool load){
    if(!carActive||length(feet-curCar.p)>3.3f||length(phy.motion(carId).linear)>.5f){
        notify(L"Park the car before handling cargo.");
        return;
    }
    if(load){
        if(cargo){notify(L"The cargo rack is full.");return;}
        const Id id=phy.held();
        const auto prop=live.find(id);
        if(prop==live.end())return;
        const auto& e=prop->second.entity;
        if(e.mass>30.f||std::max({e.half.x,e.half.y,e.half.z})>.55f){
            notify(L"That prop is too large for the rack.");
            return;
        }
        edits[id]={e,prop->second.home,phy.motion(id)};
        cargo=id;
        phy.remove(id);
        live.erase(prop);
        notify(L"Cargo secured. Look at the parked car and press Shift+E to unload.");
        return;
    }
    const auto body=edits.at(cargo);
    for(const auto offset:{Vec3{0,0,-2.45f},Vec3{2.f,0,-.62f},Vec3{-2.f,0,-.62f},
                          Vec3{1.4f,0,-2.35f},Vec3{-1.4f,0,-2.35f}}){
        const auto start=curCar.p+Vec3{0,.25f,0}, towards=rotate(curCar.q,offset);
        if(phy.ray(start,towards,length(towards),carId).id)continue;
        const auto floor=phy.ray(start+towards,{0,-1,0},2.7f,carId);
        if(!floor.id||floor.normal.y<.66f||!chunks.contains(chunkAt(floor.point)))continue;
        const auto delta=feet-floor.point;
        if(std::hypot(delta.x,delta.z)<.32f+std::max(body.entity.half.x,body.entity.half.z))continue;
        const auto half=body.entity.half;
        const float rise=(std::abs(floor.normal.x)*half.x+std::abs(floor.normal.z)*half.z)/floor.normal.y;
        const Motion dropped{{floor.point+Vec3{0,half.y+rise+.075f,0}}};
        if(!phy.clearBox(dropped.pose,body.entity.half))continue;
        cargo=0;
        mount(body.entity,body.home,&dropped);
        edits[body.entity.id]={body.entity,body.home,dropped};
        notify(L"Cargo unloaded.");
        return;
    }
    notify(L"Clear space around the car to unload.");
}
bool Session::timberStock(Id id,unsigned& index) const{
    if(!regionalWorld(world.generation()))return false;
    for(index=0;index<2;++index)if(workshopBundle(seed,index)==id)return true;
    return false;
}
void Session::damageTimber(const PhysicsImpact& impact){
    if(!regionalWorld(world.generation())||impact.impulse<21.f||(impact.other&4095)!=3776)return;
    for(unsigned site=0;site<2;++site){
        const auto property=timberSite(seed,site);
        const unsigned bit=1u<<site;
        auto& work=play.progress.timber;
        if(impact.other!=property.component.id||!chunks.contains(property.home)||(work.damaged&bit))continue;
        work.damaged|=bit;
        phy.remove(property.component.id);
        renderer.invalidate(property.component.pose.p,12.f);
        for(unsigned row=0;row<3;++row){
            Entity board=property.component;
            board.id+=24+row;
            board.role=Role::Prop;
            board.mass=2.f;
            board.pose.p.y+=(float(row)-1.f)*.26f;
            board.half.y=.115f;
            board.pose.p.z+=impact.position.z>board.pose.p.z?-.15f:.15f;
            mount(board,property.home,nullptr);
            timberDebris.emplace(board.id,metrics.ticks+240);
            const float push=impact.position.z>property.component.pose.p.z?-1.f:1.f;
            phy.forceAt(board.id,{float(row)*2.f-2.f,3.f,push*7.f},board.pose.p+Vec3{.4f,0,0});
        }
        if(sound){
            const auto listener=camera(1);
            sound->impact(Material::Wood,Shape::Box,Material::Wood,property.component.pose.p,listener.eye,
                          unit(cross({0,1,0},listener.forward)),.92f);
        }
        notify(L"Panel broken. Tell the owner by the cottage [E].");
        return;
    }
}
void Session::recoverWorkshopStock(){
    const auto& work=play.progress.timber;
    if(!work.stockReleased){panelFeedback=L"Request timber before recalling a displaced bundle.";return;}
    unsigned recovered=0;
    for(unsigned stock=0;stock<2;++stock){
        const Id id=workshopBundle(seed,stock);
        if((work.consumed&(1u<<stock))||id==cargo||id==phy.held())continue;
        const auto resident=live.find(id);
        const auto saved=edits.find(id);
        if(resident==live.end()&&saved==edits.end())continue;
        const Entity prop=resident!=live.end()?resident->second.entity:saved->second.entity;
        const ChunkKey home=resident!=live.end()?resident->second.home:saved->second.home;
        const Vec3 position=resident!=live.end()?phy.motion(id).pose.p:saved->second.motion.pose.p;
        if(length(position-prop.pose.p)<12.f&&position.y>=world.height(position.x,position.z)-1.f)continue;
        Motion returned{prop.pose};
        returned.pose.p.y+=.08f;
        if(!chunks.contains(home)||!phy.clearBox(returned.pose,prop.half,id))continue;
        if(resident!=live.end()){phy.remove(id);live.erase(resident);}
        mount(prop,home,&returned);
        edits[id]={prop,home,returned};
        ++recovered;
    }
    panelFeedback=recovered?L"Displaced stock returned to its original shelf.":
        L"No loose displaced bundle can be returned. Check the rack and shelf.";
}
void Session::useTimber(bool alternate){
    auto& p=play.progress;
    auto& work=p.timber;
    if(timberPanel==2){
        if(alternate){recoverWorkshopStock();return;}
        if(work.stockReleased){panelFeedback=L"Two bundles were set aside. Used bundles stay used.";return;}
        if(!work.reported){panelFeedback=L"Get a repair request from a cottage owner first.";return;}
        work.stockReleased=true;
        panelFeedback=L"Take a bundle [E]. Aim at the parked car and secure it [E].";
        return;
    }
    const unsigned bit=1u<<timberPanel;
    const auto property=timberSite(seed,timberPanel);
    if(!(work.damaged&bit)){panelFeedback=L"The panel is intact.";return;}
    if(work.easement&bit){panelFeedback=L"The shortcut is open by agreement.";return;}
    if(alternate){
        if(timberPanel!=1||!(work.reported&bit)){panelFeedback=L"Talk about the damage first.";return;}
        if(!p.provisions){panelFeedback=L"Bring one provision to settle the claim.";return;}
        --p.provisions;
        work.reported&=~bit;
        work.easement|=bit;
        panelFeedback=L"Agreed. The shortcut stays open. Keep the timber.";
        return;
    }
    if(!(work.reported&bit)){
        work.reported|=bit;
        panelFeedback=timberPanel?L"Choose timber, or a provision to keep the shortcut open.":L"Bring one bundle from the lower timber workshop.";
        return;
    }
    unsigned stock=0;
    const Id carried=phy.held();
    if(!timberStock(carried,stock)){panelFeedback=L"Put the timber in your hands before handing it over.";return;}
    if(!phy.clearBox(property.component.pose,property.component.half,carried)||
       std::hypot(feet.x-property.component.pose.p.x,feet.z-property.component.pose.p.z)<1.20f){
        panelFeedback=L"Clear the opening before the panel goes back.";
        return;
    }
    phy.remove(carried);
    live.erase(carried);
    edits.erase(carried);
    work.consumed|=1u<<stock;
    work.damaged&=~bit;
    work.reported&=~bit;
    const bool first=(work.restored&bit)==0;
    if(first)p.credits+=2;
    work.restored|=bit;
    phy.add(property.component);
    renderer.invalidate(property.component.pose.p,12.f);
    panelFeedback=first?L"Panel rebuilt. Two credits for the first repair.":L"Panel rebuilt. The first repair was already paid.";
}
void Session::stream(){
    auto changes=world.update(feet);
    const bool changedChunks=!changes.added.empty()||!changes.removed.empty();
    const auto installStart=changedChunks?std::chrono::steady_clock::now():std::chrono::steady_clock::time_point{};
    for(auto k:changes.removed){auto it=chunks.find(k);if(it==chunks.end())continue;
        for(const auto& e:it->second.entities)if(e.role==Role::Static)phy.remove(e.id);
        if(regionalWorld(world.generation()))for(unsigned site=0;site<2;++site){
            const auto property=timberSite(seed,site);
            if(property.home==k)phy.remove(property.component.id);
        }
        std::erase_if(panes,[&](const auto& entry){
            if(entry.second.home!=k)return false;
            phy.remove(entry.first);
            return true;
        });
        phy.remove(it->second.groundId);
        if(k==ChunkKey{})play.stop(phy);
        if(k==regionalPoiChunk)play.stopPoi(phy);
        for(auto& mark:paint)if(mark.home==k)mark.expires=0;
        mob.remove(k);renderer.invalidateChunk(k);if(extendedView && std::abs(k.x-chunkAt(feet).x)<=4 && std::abs(k.z-chunkAt(feet).z)<=4)scenery.insert(k);
        else renderer.unload(k);
        for(auto& tap:it->second.taps)taps.erase(tap.id);
        chunks.erase(it);++metrics.unloads;
    }
    for(auto& c:changes.added){auto key=c.key;phy.addTerrain(c.groundId,c.ground);
        if(key==ChunkKey{}){play.start(phy);mountGlassPack();}
        if(key==regionalPoiChunk)play.startPoi(phy);
        // Panes draw through the instance list so state changes keep the resident terrain buffers.
        std::erase_if(c.entities,[&](const Entity& e){
            if(regionalWorld(world.generation())&&isTimberComponent(e)){
                const unsigned site=e.id==timberSite(seed,0).component.id?0u:1u;
                if(!(play.progress.timber.damaged&(1u<<site)))phy.add(e);
                return true;
            }
            if(!isCottagePane(e))return false;
            panes.emplace(e.id,Pane{e,key});
            if(!brokenPanes.contains(e.id))phy.add(e);
            return true;
        });
        for(const auto& e:c.entities){if(e.role==Role::Static){phy.add(e);continue;}if(e.role==Role::Decor)continue;
            if(!edits.contains(e.id))mount(e,key,nullptr);}
        for(auto& tap:c.taps)taps.emplace(tap.id,tap);
        renderer.invalidateChunk(key);
        scenery.erase(key);renderer.upload(c);mob.add(c);chunks.emplace(key,std::move(c));++metrics.loads;
    }
    if(changedChunks){
        if(networkWorld(world.generation()))streamNetworkShops();
        for(auto it=live.begin();it!=live.end();){
            const auto& body=it->second;
            const auto key=hinged(body.entity.role)?body.home:chunkAt(body.current.p);
            if(chunks.contains(key) || phy.held()==it->first){++it;continue;}
            remember(it->first,it->second);timberDebris.erase(it->first);
            phy.remove(it->first);it=live.erase(it);}
        for(const auto& [id,b]:edits)if(id!=carId&&!live.contains(id)&&chunks.contains(hinged(b.entity.role)?b.home:chunkAt(b.motion.pose.p)))mount(b.entity,b.home,&b.motion);
        if(carActive&&!driving&&!chunks.contains(chunkAt(curCar.p))){
            Entity e{};e.id=carId;e.role=Role::Vehicle;e.pose=curCar;e.half={.88f,.235f,1.57f};e.mass=880;
            edits[carId]={e,{0,0},phy.motion(carId)};phy.remove(carId);carActive=false;
        }
        registerSavedCar();
        metrics.chunkInstallUs+=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-installStart).count();
    }
    if(extendedView)streamScenery();
    metrics.peakBodies=std::max(metrics.peakBodies,phy.bodyCount());
    metrics.peakChunks=std::max(metrics.peakChunks,unsigned(chunks.size()));
}
void Session::streamNetworkShops(){
    std::erase_if(networkShops,[&](const auto& entry){
        const auto& poi=entry.second;
        if(chunks.contains(poi.homeChunk)&&chunks.contains(chunkAt(poi.npcPos)))return false;
        phy.remove(entry.first);
        return true;
    });
    std::set<std::pair<int,int>> regions;
    for(const auto& [key,chunk]:chunks){
        const Vec3 point{(key.x+.5f)*chunkSize,0,(key.z+.5f)*chunkSize};
        if(!regions.insert(net::regionOfPoint(point.x,point.z)).second)continue;
        for(auto poi:world.networkPois(point)){
            if(!chunks.contains(poi.homeChunk)||
               !chunks.contains(chunkAt(poi.npcPos))||networkShops.contains(poi.npcId))continue;
            // The POI fixes the horizontal position. Follow the walkable ground at that point.
            poi.npcPos.y=world.height(poi.npcPos.x,poi.npcPos.z);
            phy.add({poi.npcId,Role::Static,Shape::Box,Material::Fabric,
                     {poi.npcPos+Vec3{0,.85f,0}},{.26f,.85f,.24f}});
            networkShops.emplace(poi.npcId,std::move(poi));
        }
    }
}
std::vector<NetworkPoiInfo> Session::residentPois() const{
    std::vector<NetworkPoiInfo> out;
    out.reserve(networkShops.size());
    for(const auto& [id,poi]:networkShops)out.push_back(poi);
    return out;
}
bool Session::canUseNetworkShop(Id id) const{
    const auto shop=networkShops.find(id);
    return !driving&&shop!=networkShops.end()&&length(feet-shop->second.npcPos)<=3.2f;
}
float Session::propertyDisplacement(const Entity& object) const{
    if(object.id==cargo)return 1000.f;
    if(live.contains(object.id))return length(phy.motion(object.id).pose.p-object.pose.p);
    if(const auto saved=edits.find(object.id);saved!=edits.end())return length(saved->second.motion.pose.p-object.pose.p);
    return 0.f;
}
const Entity* Session::shopProperty(const NetworkPoiInfo& shop,Id object) const{
    const auto chunk=chunks.find(shop.homeChunk);
    if(chunk==chunks.end())return nullptr;
    const Entity* candidate=nullptr;
    for(const auto& entity:chunk->second.entities){
        const auto slot=entity.id&4095;
        if(entity.role!=Role::Prop||entity.mass>30.f||slot<shop.buildingSlotBegin||slot>=shop.buildingSlotEnd)continue;
        if(object){if(entity.id==object)return &entity;continue;}
        if(propertyDisplacement(entity)<2.5f)continue;
        if(entity.id==phy.held())return &entity;
        if(!candidate||entity.id<candidate->id)candidate=&entity;
    }
    return candidate;
}
namespace {
constexpr Id buyers[]={Gameplay::clerkId,Gameplay::blueCottageOwnerId,Gameplay::relayKeeperId};
constexpr const char* buyerNames[]={"Yard clerk","Mara","Relay keeper"};
const char* goods(Supply kind){return kind==Supply::Wood?"wood":"metal";}
std::wstring widenAsciiText(const std::string& s){
    std::wstring out;out.reserve(s.size());
    for(char c:s)out.push_back(static_cast<wchar_t>(static_cast<unsigned char>(c)));
    return out;
}
}
Supply Session::offered(Id id) const{
    unsigned stock=0;
    if(!networkWorld(world.generation())||!live.contains(id)||id==sampleId||id==coilId||
       timberDebris.contains(id)||timberStock(id,stock))return Supply::None;
    return supplyKind(live.at(id).entity);
}
Id Session::possessionOwner(Id itemId,ChunkKey home) const{
    if(home==ChunkKey{}||!networkWorld(world.generation())||!itemId||(itemId>>56)==0||(itemId>>56)>239)return 0;
    const unsigned slot=unsigned(itemId&4095u);
    if(slot<512u||slot>=2560u)return 0;
    for(const auto& [npcId,poi]:networkShops){
        if(poi.homeChunk==home&&slot>=poi.buildingSlotBegin&&slot<poi.buildingSlotEnd)return npcId;
    }
    const Vec3 center{(home.x+.5f)*chunkSize,0,(home.z+.5f)*chunkSize};
    for(const auto& poi:world.networkPois(center)){
        if(poi.homeChunk==home&&slot>=poi.buildingSlotBegin&&slot<poi.buildingSlotEnd)return poi.npcId;
    }
    const unsigned localSlotIdx=(slot-512u)/512u;
    const unsigned offset=(slot-512u)%512u;
    if(offset==net::stockedCabinetStockOffset)
        return net::makeId(seed,home,3901u+localSlotIdx*2u);
    return 0;
}
Id Session::openClaimantFor(Id itemId,Id prospectiveBuyer) const{
    if(!itemId)return 0;
    if(const Id wfClaimant=play.progress.worldFacts.activeClaimant(itemId,prospectiveBuyer))return wfClaimant;
    for(const auto& [keeper,claim]:play.progress.propertyClaims){
        if(claim.object==itemId&&claim.state!=ClaimState::Settled&&keeper!=prospectiveBuyer)return keeper;
    }
    return 0;
}
Supply Session::buyerDemand(Id npcId,unsigned fixedIndex) const{
    if(fixedIndex<3u)return demand(seed,fixedIndex);
    return (recipe::draw(seed,npcId,recipe::Demand)&1u)?Supply::Metal:Supply::Wood;
}
bool Session::buyerBudgetSpent(Id npcId,unsigned fixedIndex) const{
    if(fixedIndex<3u)return play.progress.purchases[fixedIndex]!=0;
    const auto need=play.progress.worldFacts.needs.find(npcId);
    return need!=play.progress.worldFacts.needs.end()&&need->second.fulfilled;
}
bool Session::buyerOwnsItem(Id npcId,unsigned fixedIndex,Id itemId) const{
    if(!itemId)return false;
    if(fixedIndex<3u)return play.progress.purchases[fixedIndex]==itemId;
    const auto* rec=play.progress.worldFacts.findOwnership(itemId);
    return rec&&rec->currentOwner==npcId&&rec->dispute==DisputeState::None;
}
void Session::settleExchangeClaim(){
    auto& p=play.progress;
    const Id item=phy.held();
    const Id claimant=openClaimantFor(item,exchangeBuyerId);
    if(!item||!claimant){panelFeedback=L"No open ownership claim to settle.";return;}
    if(!p.worldFacts.findOwnership(item)){
        p.worldFacts.recordTakenPossession(seed,item,claimant,0,
            live.contains(item)?goodCategoryOf(live.at(item).entity):GoodCategory::ContainerStock);
    }
    SystemicActionContext ctx{};
    ctx.counterpartyId=claimant;
    ctx.entityId=item;
    ctx.playerHolding=true;
    ctx.nearCounterparty=true;
    ctx.playerCredits=p.credits;
    ctx.playerProvisions=p.provisions;
    ctx.settlementCreditCost=2u;
    ctx.claimantName=actorDisplayName(claimant);
    const auto outcome=p.worldFacts.executeAction(SystemicActionKind::SettleClaim,ctx,seed);
    if(!outcome.allowed){
        panelFeedback=outcome.hudFeedback;
        notify(panelFeedback);
        return;
    }
    if(outcome.creditsDelta<0)p.credits-=unsigned(-outcome.creditsDelta);
    if(outcome.provisionsDelta<0)p.provisions-=unsigned(-outcome.provisionsDelta);
    if(auto it=p.propertyClaims.find(claimant);it!=p.propertyClaims.end()&&it->second.object==item){
        it->second.state=ClaimState::Settled;
    }
    panelFeedback=outcome.hudFeedback;
    notify(panelFeedback);
}
void Session::exchange(bool cash){
    auto& p=play.progress;
    const Id item=phy.held();
    const Id npc=buyer<3u?buyers[buyer]:exchangeBuyerId;
    const Supply kind=offered(item);
    if(kind==Supply::None||!npc||!phy.hasBody(npc)||length(feet-phy.motion(npc).pose.p)>3.6f||
       length(phy.motion(item).pose.p-phy.motion(npc).pose.p)>3.6f){
        panelFeedback=L"Bring it closer in your hands.";return;
    }
    const auto owner=std::ranges::find(p.purchases,item);
    if(owner!=p.purchases.end()){
        if(buyer<3u&&p.purchases[buyer]==item){
            phy.release();
            panelFeedback=L"Thanks for bringing it back.";return;
        }
        panelFeedback=L"Refused: already bought by "+widenAsciiText(buyerNames[owner-p.purchases.begin()])+L".";
        notify(panelFeedback);
        return;
    }
    if(buyerOwnsItem(npc,buyer,item)){
        phy.release();
        panelFeedback=L"Thanks for bringing it back.";return;
    }
    if(buyer>=3u&&!p.worldFacts.needs.contains(npc)&&p.worldFacts.needs.size()>=worldFactNeedLimit){panelFeedback=L"No room for another buyer.";return;}
    if(buyerBudgetSpent(npc,buyer)){panelFeedback=L"I have already spent my budget.";return;}
    for(const auto& [keeper,claim]:p.propertyClaims)if(claim.object==item&&claim.state!=ClaimState::Settled&&keeper!=npc){
        panelFeedback=L"Refused: open claim by "+widenAsciiText(actorDisplayName(keeper))+L". Settle it first.";
        notify(panelFeedback);
        return;
    }
    const unsigned value=kind==buyerDemand(npc,buyer)?2u:1u;
    SystemicActionContext ctx{};
    ctx.counterpartyId=npc;
    ctx.entityId=item;
    ctx.entityCategory=goodCategoryOf(live.at(item).entity);
    ctx.playerHolding=true;
    ctx.nearCounterparty=true;
    ctx.playerCredits=p.credits;
    ctx.playerProvisions=p.provisions;
    ctx.saleCreditValue=value;
    if(const Id claimant=p.worldFacts.activeClaimant(item,npc))ctx.claimantName=actorDisplayName(claimant);
    const auto action=cash?SystemicActionKind::Sell:SystemicActionKind::Barter;
    const auto eval=p.worldFacts.evaluateAction(action,ctx);
    if(!eval.allowed){
        panelFeedback=eval.hudFeedback;
        notify(panelFeedback);
        return;
    }
    const auto preferred=buyerDemand(npc,buyer);
    p.worldFacts.seedBusinessNeed(npc,preferred==Supply::Wood?GoodCategory::Wood:GoodCategory::Metal,2u,1u,true);
    const auto outcome=p.worldFacts.executeAction(action,ctx,seed);
    if(!outcome.allowed){panelFeedback=outcome.hudFeedback;return;}
    if(outcome.creditsDelta>0)p.credits+=unsigned(outcome.creditsDelta);
    if(outcome.provisionsDelta>0)p.provisions+=unsigned(outcome.provisionsDelta);
    if(buyer<3u)p.purchases[buyer]=item;
    phy.release();
    remember(item,live.at(item));
    notify(cash?L"Sold for "+std::to_wstring(value)+L" credits.":L"Traded for a provision. The relay keeper needs one.");
    panel=Panel::None;
}
void Session::usePropertyClaim(bool settle,bool decline){
    auto& progress=play.progress;
    if(!canUseNetworkShop(shopkeeper))return;
    const auto& shop=networkShops.at(shopkeeper);
    auto& claims=progress.propertyClaims;
    const auto found=claims.find(shopkeeper);
    auto* claim=found==claims.end()?nullptr:&found->second;
    const auto* object=shopProperty(shop,claim?claim->object:0);
    if(!object){panelFeedback=L"My stock is accounted for.";return;}
    const bool holding=phy.held()==object->id;
    const auto action=planPropertyClaim(claim,true,holding,propertyDisplacement(*object)<.65f);
    if(action==ClaimAction::None){panelFeedback=L"We closed that claim.";return;}
    auto ensureWorldFact=[&]{
        if(!progress.worldFacts.findOwnership(object->id)){
            progress.worldFacts.recordTakenPossession(seed,object->id,shopkeeper,0,goodCategoryOf(*object));
        }
    };
    if(decline){
        if(claim){
            claim->state=ClaimState::Declined;
            ensureWorldFact();
            SystemicActionContext ctx{};
            ctx.counterpartyId=shopkeeper;ctx.entityId=object->id;ctx.nearCounterparty=true;
            progress.worldFacts.executeAction(SystemicActionKind::RefuseClaim,ctx,seed);
        }
        panelFeedback=L"Fine. I'll take it off the board.";
        return;
    }
    if(settle){
        if(!claim){panelFeedback=L"Discuss the missing property first.";return;}
        if(!progress.provisions&&progress.credits<2u){
            panelFeedback=L"Bring one provision or 2 credits to settle the claim.";return;
        }
        const bool useProvision=progress.provisions>0;
        if(useProvision)--progress.provisions;
        else progress.credits-=2u;
        claim->state=ClaimState::Settled;
        ensureWorldFact();
        SystemicActionContext ctx{};
        ctx.counterpartyId=shopkeeper;ctx.entityId=object->id;ctx.nearCounterparty=true;
        ctx.playerProvisions=useProvision?1u:0u;ctx.playerCredits=useProvision?0u:2u;ctx.settlementCreditCost=2u;
        progress.worldFacts.executeAction(SystemicActionKind::SettleClaim,ctx,seed);
        panelFeedback=useProvision?L"I'll barter for a replacement. The claim is closed.":
            L"Settled for 2 credits. The claim is closed and ownership is yours.";
        return;
    }
    if(action==ClaimAction::Offer){
        if(claims.size()>=propertyClaimLimit){panelFeedback=L"The records are full.";return;}
        claim=&claims.emplace(shopkeeper,PropertyClaim{object->id}).first->second;
        ensureWorldFact();
        if(!holding){panelFeedback=L"Bring the original back. I'll recognize it.";return;}
    }
    if(action==ClaimAction::CarryBack){
        panelFeedback=object->id==cargo?L"Unload it from the rack and bring it here.":L"Bring the original back in your hands.";
        return;
    }
    if(holding){
        Pose returned=object->pose;
        returned.p.y+=.04f;
        if(!phy.clearBox(returned,object->half,object->id)||
           (std::hypot(feet.x-returned.p.x,feet.z-returned.p.z)<.85f&&std::abs(feet.y-returned.p.y)<1.75f)){
            panelFeedback=L"Clear its spot inside before I put it back.";
            return;
        }
        phy.release();
        phy.restore(object->id,Motion{returned});
        auto& body=live.at(object->id);
        body.previous=body.current=returned;
        remember(object->id,body);
    }
    claim->state=ClaimState::Returned;
    ++progress.credits;
    ensureWorldFact();
    SystemicActionContext ctx{};
    ctx.counterpartyId=shopkeeper;ctx.entityId=object->id;ctx.playerHolding=holding;ctx.nearCounterparty=true;
    progress.worldFacts.executeAction(SystemicActionKind::ReturnProperty,ctx,seed);
    panelFeedback=L"That's mine. One credit for the return.";
}
void Session::setExtendedView(bool enabled){
    if(extendedView==enabled)return;
    extendedView=enabled;
    if(enabled)return;
    for(const auto key:scenery)renderer.unload(key);
    scenery.clear();sceneryQueue.clear();sceneryCenter.reset();
}
void Session::streamScenery(){
    const auto center=chunkAt(feet);
    auto radius=[center](ChunkKey k){return std::max(std::abs(k.x-center.x),std::abs(k.z-center.z));};
    if(center!=sceneryCenter){
        sceneryCenter=center;
        std::erase_if(scenery,[&](ChunkKey key){
            if(radius(key)<=4)return false;
            renderer.unload(key);
            return true;
        });
        sceneryQueue.clear();
        for(int r=4;r>=3;--r)for(int z=-r;z<=r;++z)for(int x=-r;x<=r;++x){
            if(std::max(std::abs(x),std::abs(z))!=r)continue;
            ChunkKey key{center.x+x,center.z+z};
            if(!chunks.contains(key)&&!scenery.contains(key))sceneryQueue.push_back(key);
        }
    }
    if(sceneryJob.valid()){
        if(sceneryJob.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return;
        auto chunk=sceneryJob.get();
        if(radius(chunk.key)<=4 && !chunks.contains(chunk.key)){
            renderer.upload(chunk);
            scenery.insert(chunk.key);
        }
    }
    if(sceneryQueue.empty() || world.pending())return;
    const auto key=sceneryQueue.back();
    sceneryQueue.pop_back();
    sceneryJob=std::async(std::launch::async,distantScenery,seed,key,world.generation());
}
void Session::clearWorldGeometry(){
    mob.clearTraffic(phy);
    if(sceneryJob.valid())sceneryJob.get();
    for(const auto key:scenery)renderer.unload(key);
    scenery.clear();sceneryQueue.clear();sceneryCenter.reset();
    for(const auto& [key,chunk]:chunks){
        for(const auto& e:chunk.entities)if(e.role==Role::Static)phy.remove(e.id);
        phy.remove(chunk.groundId);
        mob.remove(key);
        renderer.invalidateChunk(key);
        renderer.unload(key);
    }
    for(const auto& [id,pane]:panes)phy.remove(id);
    if(regionalWorld(world.generation()))
        for(unsigned site=0;site<2;++site)phy.remove(timberSite(seed,site).component.id);
    for(const auto& [id,poi]:networkShops)phy.remove(id);
    networkShops.clear();
    shopkeeper=0;
    taps.clear();panes.clear();chunks.clear();mapTiles.clear();networkMap.clear();
    play.stop(phy);play.stopPoi(phy);
}
bool Session::ready() const{return chunks.contains(chunkAt(feet));}
void Session::debugSpawn(float x,float z){
    phy.release();
    feet=previousFeet={x,world.height(x,z)+.20f,z};
    autosavePosition=feet;
    fall=pitch=yaw=0;
    driving=grounded=false;
    clearanceOnArrival=true;
}
Vec3 Session::carPoint() const{return curCar.p;}
Id Session::liveProp() const{auto h=phy.ray({11.85f,2.1f,5.15f},{0,-1,0},2);return live.contains(h.id)?h.id:0;}
Camera Session::camera(float alpha) const{
    if(driving&&carActive){
        auto c=blend(prevCar,curCar,alpha);Vec3 nose=rotate(c.q,{0,0,1});auto dir=facing(std::atan2(nose.x,nose.z)+yaw,pitch-.16f);
        if(cabin)return {c.p+rotate(c.q,mob.starter().driverEyeOffset),rotate(c.q,facing(yaw,pitch-.12f)),1.12f};
        Vec3 pivot=c.p+Vec3{0,1.26f,0};auto back=dir*-4.4f;auto hit=phy.ray(pivot,back,4.4f,carId);
        return {pivot+unit(back)*(hit.id?std::max(.15f,hit.distance-.12f):4.4f),dir,1.12f};
    }
    const float height=previousEyeHeight+(eyeHeight-previousEyeHeight)*alpha;
    return {previousFeet+(feet-previousFeet)*alpha+Vec3{0,height,0},facing(yaw,pitch),markerAiming?.82f:1.12f};
}
void Session::look(float x,float y){
    yaw=std::remainder(yaw+x,6.2831853f);
    pitch=std::clamp(pitch+y,-1.501f,1.501f);
}
Id Session::focusDoor(const Camera& cam,const RayHit& hit) const{
    if(auto it=live.find(hit.id);it!=live.end()&&hinged(it->second.entity.role))return hit.id;
    // A visible open doorway is usable from its closed plane if the leaf is out of view.
    // The first physical hit still occludes the opening.
    float nearest=hit.id?hit.distance:3.4f;
    Id focus{};
    for(const auto& [id,body]:live){
        const auto& e=body.entity;
        if(e.role!=Role::Door||length(e.pose.p-cam.eye)>4.5f)continue;
        const auto normal=rotate(e.pose.q,{0,0,1});
        const float denominator=dot(normal,cam.forward);
        if(std::abs(denominator)<.12f)continue;
        const float distance=dot(e.pose.p-cam.eye,normal)/denominator;
        if(distance<=.03f||distance>=nearest)continue;
        const auto at=cam.eye+cam.forward*distance-e.pose.p;
        if(std::abs(at.y)>e.half.y||std::abs(dot(at,rotate(e.pose.q,{1,0,0})))>e.half.x)continue;
        nearest=distance;
        focus=id;
    }
    return focus;
}
void Session::useClerk(){
    if(!play.active){panel=Panel::None;return;}
    const bool sample=phy.held()==sampleId&&live.contains(sampleId);
    const auto prior=play.progress.quest;
    panelFeedback=play.useDelivery(sample);
    if(sample&&prior==1&&play.progress.quest==2){
        phy.remove(sampleId);
        live.erase(sampleId);
        edits.erase(sampleId);
        notify(panelFeedback);
        panel=Panel::None;
    }
    if(prior==0)panel=Panel::None;
}
Vec3 Session::starterBoxLocation() const{
    if(cargo==sampleId){
        if(carActive)return curCar.p;
        if(const auto car=edits.find(carId);car!=edits.end())return car->second.motion.pose.p;
    }
    if(live.contains(sampleId))return phy.motion(sampleId).pose.p;
    if(const auto it=edits.find(sampleId);it!=edits.end())return it->second.motion.pose.p;
    return starterBox(seed).pose.p;
}
std::wstring Session::recoverStarterBox(){
    if(play.progress.quest!=1||!chunks.contains(ChunkKey{}))return {};
    if(cargo==sampleId)return L"The delivery box is secured in the car.";
    const auto box=starterBox(seed);
    const bool registered=live.contains(sampleId)||edits.contains(sampleId);
    const auto point=starterBoxLocation();
    // Distance alone never makes a persisted box ineligible for retrieval.
    const bool buried=point.y+length(box.half)<world.height(point.x,point.z)-.10f;
    const bool outsideSaveRange=length(point)>=1000000.f;
    if(phy.held()==sampleId||(registered&&!buried&&!outsideSaveRange))
        return L"The original box is marked on the map.";
    auto spawn=box;
    spawn.pose.p.y+=.03f;
    const Vec3 playerOffset=feet-spawn.pose.p;
    if(!phy.clearBox(spawn.pose,spawn.half,sampleId)||
       (std::hypot(playerOffset.x,playerOffset.z)<.63f&&playerOffset.y<spawn.half.y&&playerOffset.y> -2.f))
        return L"Clear the yard stand and try again.";
    phy.remove(sampleId);
    live.erase(sampleId);
    edits.erase(sampleId);
    const Motion motion{spawn.pose};
    mount(box,{},&motion);
    return L"The box is back on the yard stand.";
}
bool Session::repairRequestedPane(bool requireHeld){
    auto& p=play.progress;
    const auto id=p.steward.request;
    if(!id||!brokenPanes.contains(id)||!p.glassPackIssued||(requireHeld&&phy.held()!=glassPack.id))return false;
    if(const auto pane=panes.find(id);pane!=panes.end())setPaneSolid(pane->second.entity,true);
    brokenPanes.erase(id);
    p.steward.request=0;
    p.steward.repairs=std::min(1000u,p.steward.repairs+1);
    p.glassPackIssued=false;
    phy.remove(glassPack.id);
    live.erase(glassPack.id);
    edits.erase(glassPack.id);
    ++paneChanges;
    return true;
}
void Session::useGlazing(bool repair){
    if(!play.active)return;
    auto& p=play.progress;
    const auto action=nextRepairAction(p.steward,!brokenPanes.empty(),p.glassPackIssued,phy.held()==glassPack.id);
    const unsigned price=p.steward.repairs?1u:Gameplay::glassPackPrice;
    if(action==RepairAction::Report){
        p.steward.request=*brokenPanes.begin();
        panelFeedback=L"I look after these homes. Bring me a pack for that window.";
        return;
    }
    if(action==RepairAction::None){
        panelFeedback=L"There are no broken panes to repair.";
    }else if(repair){
        panelFeedback=repairRequestedPane()?L"Repaired one cottage pane. Used one glass pack.":
                                            L"Hold a glass pack when you hand it over.";
    }else if(p.glassPackIssued){
        panelFeedback=L"You already have a glass pack. The pickup stand is by the yard.";
    }else if(p.quest==2&&p.credits<price){
        panelFeedback=L"Insufficient credits for a glass pack.";
    }else{
        if(p.quest==2)p.credits-=price;
        p.glassPackIssued=true;
        mountGlassPack();
        panelFeedback=L"Pick up your glass pack from the yard stand.";
    }
}
void Session::reportBlueCottagePane(){
    if(!play.active)return;
    const Id pane=brokenBlueCottagePane();
    if(!pane){
        panelFeedback=L"My windows are fine. The one that whistles is supposed to.";
        return;
    }
    auto& request=play.progress.steward.request;
    if(request){
        panelFeedback=isBlueCottagePane(request)?L"The co-op already has my request.":
                                               L"The co-op has another repair ahead of mine.";
        return;
    }
    request=pane;
    panelFeedback=L"I've asked the co-op to order glass for my window.";
}
void Session::deliverBlueCottagePack(){
    if(!play.active)return;
    panelFeedback=isBlueCottagePane(play.progress.steward.request)&&repairRequestedPane()?
        L"That fits. The good curtains can come back out.":
        L"Bring me the co-op's glass pack for my window.";
}
void Session::useKeeper(){
    if(!play.poiActive){panel=Panel::None;return;}
    const bool needed=play.progress.facts.keeperNeedsProvision;
    panelFeedback=play.fulfillKeeperNeed();
    if(needed && !play.progress.facts.keeperNeedsProvision){
        notify(panelFeedback);
        panel=Panel::None;
    }
}
Id Session::orderDoor(WorkOrder order) const {
    if(order.action!=OrderAction::DoorCycle)return 0;
    for(const auto& [id,body]:live)
        if(body.home==ChunkKey{}&&body.entity.role==Role::Door&&((body.entity.pose.p.x>15.f)==order.blueCottage))
            return id;
    return 0;
}
void Session::useMallet(const Camera& cam){
    const auto strike=phy.ray(cam.eye,cam.forward,2.05f);
    if(!strike.id)return;
    if(sound)sound->impact(Material::Wood,Shape::Box,strike.material,strike.point,cam.eye,
                           unit(cross({0,1,0},cam.forward)),.70f);
    if(panes.contains(strike.id)){damagePane(strike.id);return;}
    if((strike.id&4095)==3776){damageTimber({0,strike.id,strike.point,24.f});return;}
    if(strike.id==carId||live.contains(strike.id))phy.impulse(strike.id,cam.forward*15.f);
    mob.alert(strike.point);
}
void Session::useGlazingTool(const Camera& cam){
    const Id requested=play.progress.steward.request;
    const auto pane=panes.find(requested);
    if(pane==panes.end()||!brokenPanes.contains(requested)){
        notify(L"Get a glazing request before fitting glass.");return;
    }
    const auto& glass=pane->second.entity;
    const auto q=glass.pose.q;
    const Quat inverse{-q.x,-q.y,-q.z,q.w};
    const auto origin=rotate(inverse,cam.eye-glass.pose.p);
    const auto ray=rotate(inverse,cam.forward);
    const float distance=std::abs(ray.z)>.001f?-origin.z/ray.z:-1.f;
    const Vec3 crossing=origin+ray*distance;
    if(distance<=0.f||distance>2.5f||std::abs(crossing.x)>glass.half.x||std::abs(crossing.y)>glass.half.y||
       phy.ray(cam.eye,cam.forward,std::max(0.f,distance-.04f)).id){
        notify(L"Aim at the requested opening within reach.");return;
    }
    const auto pack=live.find(glassPack.id);
    if(pack==live.end()||length(phy.motion(glassPack.id).pose.p-feet)>2.5f){
        notify(L"Set the issued glass pack down beside you.");return;
    }
    const auto player=rotate(inverse,feet-glass.pose.p);
    if((std::abs(player.x)<glass.half.x+.35f&&std::abs(player.z)<.40f&&player.y<glass.half.y&&player.y>-2.2f)||
       !phy.clearBox(glass.pose,glass.half*.96f,glassPack.id)){
        notify(L"Clear the opening before fitting glass.");return;
    }
    if(repairRequestedPane(false)){
        if(sound)sound->ui();
        notify(L"Pane fitted. Used one glass pack.");
    }
}
void Session::stepEquipment(Input in,const Camera& cam){
    auto& p=play.progress;
    if(markerCooldown)--markerCooldown;
    if(toolCooldown)--toolCooldown;
    if(reloadTicks && --reloadTicks==0){
        const auto transfer=std::min(3u-p.markerRounds,p.markerReserve);
        p.markerRounds+=transfer;
        p.markerReserve-=transfer;
        if(sound && transfer)sound->reload();
    }
    if(driving||phy.held()){markerAiming=false;equipment=Equipment::Empty;return;}
    if(in.equip)equipment=equipment==Equipment::Marker?Equipment::Empty:Equipment::Marker;
    if(in.tool)equipment=equipment==Equipment::Mallet?Equipment::GlazingTool:
        equipment==Equipment::GlazingTool?Equipment::Empty:Equipment::Mallet;
    markerAiming=equipment==Equipment::Marker&&in.aim;
    if(equipment!=Equipment::Marker){
        if(in.fire&&!toolCooldown){
            if(equipment==Equipment::Mallet){toolCooldown=22;useMallet(cam);}
            if(equipment==Equipment::GlazingTool){toolCooldown=12;useGlazingTool(cam);}
        }
        return;
    }
    if(in.reload&&p.markerRounds<3&&p.markerReserve&&!reloadTicks)reloadTicks=24;
    if(!in.fire||markerCooldown||reloadTicks)return;
    if(!p.markerRounds){markerCooldown=8;if(sound)sound->dryClick();notify(L"Marker empty. Press R to reload.");return;}
    --p.markerRounds;
    markerCooldown=8;
    if(sound)sound->marker(cam.eye+cam.forward*.55f,cam.eye,unit(cross({0,1,0},cam.forward)));
    const auto strike=phy.ray(cam.eye,cam.forward,18.f);
    tracerStart=cam.eye+cam.forward*.55f+unit(cross({0,1,0},cam.forward))*.10f+Vec3{0,-.09f,0};
    tracerEnd=strike.id?strike.point:cam.eye+cam.forward*18.f;
    tracerUntil=metrics.ticks+4;
    if(!strike.id)return;
    auto& mark=paint[paintCursor++%paint.size()];
    mark={strike.id,chunkAt(strike.point),strike.point+strike.normal*.018f,
          {.42f+.20f*strike.tint.x,1.45f+.28f*strike.tint.y,1.15f+.25f*strike.tint.z},metrics.ticks+240,false};
    auto moving=live.find(strike.id);
    if(moving!=live.end()||strike.id==carId){
        const auto pose=phy.motion(strike.id).pose;
        mark.point=rotate({-pose.q.x,-pose.q.y,-pose.q.z,pose.q.w},mark.point-pose.p);
        mark.attached=true;
    }
    if(sound)sound->impact(strike.material,Shape::Box,strike.material,strike.point,cam.eye,unit(cross({0,1,0},cam.forward)),.42f);
    if(panes.contains(strike.id)){damagePane(strike.id);mark.expires=0;}
    mob.alert(strike.point);
    if(const auto it=live.find(strike.id);it!=live.end()&&it->second.entity.role==Role::Prop)
        phy.forceAt(strike.id,cam.forward*(60.f*std::min(.85f,it->second.entity.mass*.35f)),strike.point);
    if(strike.id!=Gameplay::dummyId)return;
    const auto previous=p.practiceHits;
    notify(play.practice(strike.id));
    if(previous!=p.practiceHits && p.orderStage>0 && p.orderStage<3 &&
       planOrder(seed,p.orderCount).action==OrderAction::RangeCalibration)++p.orderStage;
}
Vec3 Session::mapPointAt(float x,float y) const{
    const float span=mapSpan(mapScale);
    return mapCenter+Vec3{span*((x-mapX)/mapW-.5f),0,span*(.5f-(y-mapY)/mapH)};
}
void Session::step(Input in,float dt){
    ++metrics.ticks;stream();
    if(!ready()){quietMotion();return;}
    if(clearanceOnArrival){
        clearanceOnArrival=false;
        crouched=!driving&&!phy.canStand(feet);
        eyeHeight=previousEyeHeight=crouched?1.04f:1.62f;
    }
    const auto priorPanel=panel;
    const bool panelAction=panelOpen()&&(in.confirm||in.click);
    if(panelOpen()){
        const bool clickedInside=in.click&&in.pointerX>=.06f&&in.pointerX<=.62f;
        const bool mapClose=panel==Panel::Map&&in.click&&in.pointerY>=.843f&&in.pointerX>=.69f&&in.pointerX<=.83f;
        if(in.back||in.inventory||in.map||in.orders||mapClose||(clickedInside&&in.pointerY>=.89f&&in.pointerY<.94f)||
           (panel==Panel::Shop&&shopkeeper&&!canUseNetworkShop(shopkeeper)))
            panel=Panel::None;
        else if(panel==Panel::Map){
            const bool mouseZoom=inMap(in.mapPointerX,in.mapPointerY)&&in.mapWheel!=0.f;
            const float oldSpan=mapSpan(mapScale);
            const auto anchor=mapPointAt(in.mapPointerX,in.mapPointerY);
            mapScale=std::clamp(mapScale+float(in.mapZoom)+(mouseZoom?.35f*in.mapWheel:0.f),0.f,4.2f);
            if(mouseZoom)mapCenter=mapCenter+anchor-mapPointAt(in.mapPointerX,in.mapPointerY);
            mapCenter.x=std::clamp(mapCenter.x+in.mapPanX*chunkSize-in.mapDragX*oldSpan/mapW,-1.e6f,1.e6f);
            mapCenter.z=std::clamp(mapCenter.z+in.mapPanZ*chunkSize+in.mapDragY*oldSpan/mapH,-1.e6f,1.e6f);
            if(in.mapRecenter||(in.click&&in.pointerY>=.843f&&in.pointerX>=.16f&&in.pointerX<=.34f))mapCenter=feet;
            if(networkWorld(world.generation())&&in.click&&
               in.pointerX>=.16f&&in.pointerX<mapX&&in.pointerY>=.23f&&in.pointerY<.33f){
                if(const auto objective=mapObjective())mapCenter=objective->first;
            }
            if(world.generation()!=WorldGeneration::Legacy&&in.click&&in.pointerX>=.68f&&in.pointerX<=.85f){
                if(in.pointerY>=.38f&&in.pointerY<.43f)mapCenter=ridgeLot(seed,true).center;
                if(regionalWorld(world.generation())&&in.pointerY>=.43f&&in.pointerY<.48f)
                    mapCenter=upperRidgeLot(seed,true).center;
            }
        }
        else if(panel==Panel::Exchange){
            if(in.use)settleExchangeClaim();
            else if(in.confirm||(clickedInside&&in.pointerY>=.837f&&in.pointerY<.888f))exchange(false);
            else if(clickedInside&&in.pointerY>=.793f&&in.pointerY<.831f)exchange(true);
        }
        else if(panel==Panel::Timber){
            if(clickedInside&&in.pointerY>=.793f&&in.pointerY<.831f)useTimber(true);
            if(in.confirm||in.use||(clickedInside&&in.pointerY>=.837f&&in.pointerY<.888f))useTimber(false);
        }
        else if(panel==Panel::Orders){
            auto& p=play.progress;
            const auto order=planOrder(seed,p.orderCount);
            if(in.confirm||in.use||(clickedInside&&in.pointerY>=.837f&&in.pointerY<.888f)){
                const bool available=play.active&&(order.action==OrderAction::RangeCalibration||
                    order.action==OrderAction::RelayRepair||orderDoor(order));
                panelFeedback=play.useOrder(order,available,false);
            }else if(clickedInside&&in.pointerY>=.793f&&in.pointerY<.831f&&p.orderStage){
                if(order.action==OrderAction::RangeCalibration&&p.provisions&&p.orderStage<3)
                    panelFeedback=play.useOrder(order,true,true);
                else{p.orderStage=0;panelFeedback=L"Work order abandoned.";}
            }
        }else if(panel==Panel::Keeper){
            if(in.confirm||in.use||(clickedInside&&in.pointerY>=.837f&&in.pointerY<.888f))useKeeper();
        }else if(panel==Panel::Household&&clickedInside&&in.pointerY>=.793f&&in.pointerY<.831f){
            reportBlueCottagePane();
        }else if(panel==Panel::Household&&clickedInside&&in.pointerY>=.837f&&in.pointerY<.888f){
            deliverBlueCottagePack();
        }else if(panel==Panel::Shop&&!shopkeeper&&clickedInside&&in.pointerY>=.793f&&in.pointerY<.831f){
            useGlazing(in.pointerX>=.33f);
        }else if(panel==Panel::Shop&&shopkeeper&&
                 (in.use||(clickedInside&&in.pointerY>=.793f&&in.pointerY<.831f))){
            usePropertyClaim(!in.use&&in.pointerX>=.40f&&in.pointerX<.53f,!in.use&&in.pointerX>=.53f);
        }else if(panel==Panel::Shop&&(in.confirm||(clickedInside&&in.pointerY>=.837f&&in.pointerY<.888f))){
            const bool isResident=shopkeeper&&networkShops.contains(shopkeeper)&&
                networkShops.at(shopkeeper).kind==NetworkPoiInfo::Kind::BuildingOwner;
            if(isResident)usePropertyClaim(true,false);
            else panelFeedback=play.progress.quest==2?play.buyProvision():L"Complete the yard delivery to unlock provisions.";
        }else if(panel==Panel::Dialogue&&
                 (in.confirm||in.use||(clickedInside&&in.pointerY>=.837f&&in.pointerY<.888f)))useClerk();
        else if(panel==Panel::Dialogue&&clickedInside&&in.pointerY>=.793f&&in.pointerY<.831f){
            if((play.progress.quest==0||in.pointerX>=.35f)&&(!brokenPanes.empty()||play.progress.steward.request))useGlazing(false);
            else panelFeedback=recoverStarterBox();
        }
        in={};
    }else if(in.map){
        panel=Panel::Map;
        mapCenter=feet;
        in={};
    }else if(in.orders && !driving && play.active && play.progress.quest==2 &&
             length(feet-Vec3{9.10f,0,3.75f})<3.2f){
        panel=Panel::Orders;
        panelFeedback.clear();
        in={};
    }else if(in.inventory){
        panel=Panel::Inventory;
        panelFeedback.clear();
        in={};
    }
    if(in.changeView&&driving)cabin=!cabin;
    look(in.lookX,in.lookY);
    if(in.load){load();return;}if(in.save)save();
    previousEyeHeight=eyeHeight;
    if(!driving){
        crouched=in.crouch||(crouched&&!phy.canStand(feet,phy.held()));
        const float height=crouched?1.04f:1.62f;
        eyeHeight+=(height-eyeHeight)*std::min(1.f,21.f*dt);
    }
    previousFeet=feet;auto cam=camera(1);target=phy.ray(cam.eye,cam.forward,3.4f,driving?carId:0);
    play.step();
    const auto facingTarget=phy.held()?phy.ray(cam.eye,cam.forward,3.4f,phy.held()):target;
    const Vec3 toCar=curCar.p+Vec3{0,.22f,0}-cam.eye;
    const bool carNearby=carActive&&length(feet-curCar.p)<3.2f;
    const bool cargoFocus=carNearby&&(facingTarget.id==carId||
        (dot(unit(toCar),cam.forward)>.94f&&(!facingTarget.id||facingTarget.distance>length(toCar)-.65f)));
    doorTarget=driving?0:focusDoor(cam,facingTarget);
    if(!driving&&in.practice){
        auto response=play.practice(phy.ray(cam.eye,cam.forward,1.85f,phy.held()).id);
        if(!response.empty())notify(std::move(response));
    }
    // Shift+E overrides contextual interaction only for dropping or unloading.
    if(in.use&&in.run&&!driving&&(phy.held()||(cargoFocus&&cargo))){
        in.use=false;
        in.grab=true;
    }
    const Id heldBeforeInput=phy.held();
    bool usePickup=false;
    if(in.use){
        if(driving){
            for(float sign:{-1.f,1.f}){auto delta=rotate(curCar.q,{1.6f*sign,0,0});auto origin=curCar.p+Vec3{0,.55f,0};
                if(phy.ray(origin,delta,length(delta)+.32f,carId).id)continue;
                auto drop=phy.ray(origin+delta,{0,-1,0},2.8f,carId);if(!drop.id||drop.normal.y<.6f)continue;
                feet=previousFeet=drop.point+Vec3{0,.02f,0};driving=false;fall=0;
                crouched=!phy.canStand(feet);eyeHeight=previousEyeHeight=crouched?1.04f:1.62f;
                auto front=rotate(curCar.q,{0,0,1});yaw=std::atan2(front.x,front.z);pitch=0;++metrics.exits;break;
            }
        }else if(!phy.held()&&taps.contains(facingTarget.id)){
            if(!runningTaps.erase(facingTarget.id)&&runningTaps.size()<runningTapLimit)
                runningTaps.insert(facingTarget.id);
            if(sound)sound->latch(facingTarget.point,cam.eye,unit(cross({0,1,0},cam.forward)),.55f);
        }else if(regionalWorld(world.generation())&&
                 (facingTarget.id==timberSite(seed,0).ownerId||facingTarget.id==timberSite(seed,1).ownerId||
                  facingTarget.id==workshopForeman(seed))){
            timberPanel=facingTarget.id==workshopForeman(seed)?2u:facingTarget.id==timberSite(seed,1).ownerId?1u:0u;
            panel=Panel::Timber;
            panelFeedback.clear();
            in={};
        }else if(offered(phy.held())!=Supply::None&&std::ranges::find(buyers,facingTarget.id)!=std::end(buyers)){
            buyer=unsigned(std::ranges::find(buyers,facingTarget.id)-std::begin(buyers));
            exchangeBuyerId=facingTarget.id;
            panel=Panel::Exchange;
            panelFeedback.clear();
            in={};
        }else if(offered(phy.held())!=Supply::None&&canUseNetworkShop(facingTarget.id)&&
                 networkShops.at(facingTarget.id).kind==NetworkPoiInfo::Kind::Shopkeeper&&
                 live.contains(phy.held())&&possessionOwner(phy.held(),live.at(phy.held()).home)!=facingTarget.id){
            buyer=3u;
            exchangeBuyerId=facingTarget.id;
            panel=Panel::Exchange;
            panelFeedback.clear();
            in={};
        }else if(facingTarget.id==Gameplay::clerkId){
            shopkeeper=0;
            panel=play.progress.quest==2?Panel::Shop:Panel::Dialogue;
            panelFeedback.clear();
            in={};
        }else if(canUseNetworkShop(facingTarget.id)){
            shopkeeper=facingTarget.id;
            panel=Panel::Shop;
            panelFeedback.clear();
            in={};
        }else if(facingTarget.id==Gameplay::relayKeeperId){
            panel=Panel::Keeper;
            panelFeedback.clear();
            in={};
        }else if(facingTarget.id==Gameplay::blueCottageOwnerId){
            panel=Panel::Household;
            panelFeedback.clear();
            in={};
        }else if(facingTarget.id==Gameplay::relayCabinetId){
            const bool holdingCoil=coilId&&phy.held()==coilId;
            const bool wasRepaired=play.progress.facts.relayRepaired;
            auto response=play.repairRelay(holdingCoil);
            if(!wasRepaired&&play.progress.facts.relayRepaired&&coilId){
                phy.remove(coilId);
                live.erase(coilId);
                edits.erase(coilId);
                if(sound)sound->doorClack(facingTarget.point,cam.eye,unit(cross({0,1,0},cam.forward)));
                renderer.invalidate(facingTarget.point,5);
            }
            notify(std::move(response));
        }else if(doorTarget){
            if(phy.toggleDoor(doorTarget,feet)){
                const auto point=phy.motion(doorTarget).pose.p;
                renderer.invalidate(point,5);++metrics.doors;
            }
        }else if(cargoFocus&&phy.held()){
            transferCargo(true);
        }else if(phy.held()){
            phy.release();
        }else{
            const auto focused=live.find(target.id);
            if(focused!=live.end()&&focused->second.entity.role==Role::Prop)
                usePickup=true;
            else if(carNearby){
                driving=true;prevCar=curCar;yaw=pitch=0;++metrics.entries;
            }
        }
    }
    if(in.use||in.grab)in.fire=false;
    if(in.honk)mob.alert(feet);
    std::optional<Material> supportMaterial;
    if(!driving){
        if(usePickup||(in.grab&&!in.use)){
            if(phy.held())phy.release();
            else if(cargoFocus&&cargo)transferCargo(false);
            else {
                bool acquired=false;
                unsigned stock=0;
                if(timberDebris.contains(target.id))notify(L"Loose scraps are no good for repair.");
                else if(timberStock(target.id,stock)&&!play.progress.timber.stockReleased)
                    notify(L"Speak to the timber steward before taking a bundle [E].");
                else if(coilId&&target.id==coilId&&!play.canTakeCoil())
                    notify(L"The relay keeper owns this coil. Speak to the keeper [E] first.");
                else acquired=phy.grab(target.id,cam.eye,cam.forward);
                if(acquired){
                    ++metrics.grabs;
                }
                if(sound)sound->pickup(acquired);
            }
        }
        if(in.fire&&heldBeforeInput){
            if(phy.held()==heldBeforeInput&&!in.use&&!in.grab){
                phy.release(cam.forward*9.f);
                ++metrics.throws;
                mob.alert(feet);
            }
            in.fire=false;
        }
        auto f=facing(yaw,0);Vec3 wish=f*in.forward+Vec3{f.z,0,-f.x}*in.side;
        if(length(wish)>1)wish=unit(wish);
        const bool wasGrounded=grounded;
        if(in.jump&&grounded&&!crouched)fall=5.1f;fall=std::max(-24.f,fall-15.5f*dt);
        Vec3 travel=wish*((crouched?2.05f:in.run?7.2f:4.15f)*dt);
        Vec3 flat=phy.movePlayer(feet,travel,phy.held(),crouched,dt);
        auto next=phy.movePlayer(flat,{0,fall*dt,0},phy.held(),crouched,0,&grounded,sound?&supportMaterial:nullptr);
        if(!grounded&&wasGrounded&&fall<=0.f&&(travel.x!=0.f||travel.z!=0.f)){
            const float snap=std::min(.14f,std::hypot(travel.x,travel.z)*1.15f+.01f);
            bool snappedGround=false;
            std::optional<Material> snappedMaterial;
            const Vec3 snapped=phy.movePlayer(flat,{0,-snap,0},phy.held(),crouched,0,&snappedGround,
                                              sound?&snappedMaterial:nullptr);
            if(snappedGround){
                next=snapped;
                grounded=true;
                supportMaterial=snappedMaterial;
            }
        }
        if(grounded)fall=0;
        if(chunks.contains(chunkAt(next)))feet=next;
    }
    stepEquipment(in,cam);
    if(carActive)mob.beforeStep(phy,feet,{driving?in.forward:0,driving?in.side:0,!driving||in.jump,driving&&in.handbrake},dt);
    else mob.beforeStep(phy,feet,{},dt);
    cam=camera(1);const auto carried=phy.held();
    phy.step(dt,cam.eye,cam.forward,driving?std::nullopt:std::optional{feet},crouched);
    mob.afterStep(phy);
    for(const Id pane:phy.paneImpacts())damagePane(pane);
    // Contacts are valid until the next physics step. Remove expired debris after reading them.
    for(const auto& impact:phy.impacts())damageTimber(impact);
    std::erase_if(timberDebris,[&](const auto& entry){
        if(metrics.ticks<entry.second)return false;
        phy.remove(entry.first);
        live.erase(entry.first);
        return true;
    });
    if(sound){
        const auto right=unit(cross({0,1,0},cam.forward));
        if(!driving&&grounded){
            const Vec3 delta=feet-previousFeet;
            stepDistance+=std::hypot(delta.x,delta.z);
            const float stride=crouched?.78f:in.run?1.62f:1.30f;
            if(stepDistance>=stride){
                stepDistance=0;
                const auto material=supportMaterial?*supportMaterial:world.surfaceMaterial(feet.x,feet.z);
                sound->footstep(material,feet,cam.eye,right,crouched?.33f:in.run?.88f:.61f);
            }
        }
        for(const auto& event:phy.impacts()){
            const auto it=live.find(event.body);
            if(it==live.end()||it->second.entity.role!=Role::Prop||length(event.position-cam.eye)>24.f)continue;
            sound->impact(it->second.entity.material,it->second.entity.shape,phy.material(event.other),event.position,cam.eye,right,
                          std::min(1.f,std::sqrt(event.impulse)*.105f));
        }
        const auto stats=mob.stats();
        float slip=0;
        for(const auto& tire:stats.tires)if(tire.load>100.f)slip=std::max(slip,std::abs(tire.slip));
        float flow=0,pan=0;
        if(!runningTaps.empty())for(const auto& [id,tap]:taps)if(runningTaps.contains(id)){
            const auto delta=tap.spout-cam.eye;
            const auto distance=length(delta);
            const auto volume=(1.f-distance/8.f)/(1.f+dot(delta,delta)*.22f);
            if(volume>flow){
                flow=volume;
                pan=dot(delta,right)/std::max(distance,.01f);
            }
        }
        sound->water(flow,pan);
        sound->vehicle(driving?std::abs(stats.speed):-1.f,std::abs(in.forward),driving?slip*1.5f:0.f);
    }
    if(carried&&!phy.held())notify(L"Prop slipped out of reach");
    const auto listenerRight=unit(cross({0,1,0},cam.forward));
    float hingeScore=0.f,hingeSpeed=0.f,hingeAngle=0.f;
    Vec3 hingePosition{};
    for(auto& [id,b]:live){
        const auto motion=phy.motion(id);
        b.previous=b.current;b.current=motion.pose;
        if(sound&&b.entity.role==Role::Prop&&b.entity.material==Material::Wood&&
           b.entity.shape==Shape::Cylinder&&id!=phy.held()&&metrics.ticks>=b.nextRollTick&&
           std::abs(rotate(b.current.q,{0,1,0}).y)<.55f&&length(motion.angular)>1.2f&&
           std::abs(motion.linear.y)<.24f&&length(b.current.p-cam.eye)<18.f){
            const float speed=std::hypot(motion.linear.x,motion.linear.z);
            if(speed>.45f&&phy.ray(b.current.p,{0,-1,0},b.entity.half.x+.08f,id).id){
                sound->barrelRoll(b.current.p,cam.eye,unit(cross({0,1,0},cam.forward)),std::min(.56f,speed*.22f));
                b.nextRollTick=metrics.ticks+59;
            }
        }
        if(!hinged(b.entity.role))continue;
        if(changed(b.current,b.previous))renderer.invalidate(b.current.p,3);
        const auto hinge=phy.doorStatus(id);
        const float distance=length(b.current.p-cam.eye),speed=std::abs(hinge.speed);
        const bool moving=speed>.12f&&hinge.state==DoorState::Driving;
        if(sound&&distance<20.f){
            if(moving&&!b.hingeMoving)sound->hingeStart(b.current.p,cam.eye,listenerRight);
            if(hinge.state==DoorState::Latched&&b.doorState!=DoorState::Latched)
                sound->latch(b.current.p,cam.eye,listenerRight,.75f);
            const float score=moving?speed/(1.f+distance*.4f):0.f;
            if(score>hingeScore){
                hingeScore=score;
                hingeSpeed=speed;
                hingeAngle=hinge.angle;
                hingePosition=b.current.p;
            }
        }
        b.hingeMoving=moving;
        b.doorState=hinge.state;
    }
    if(sound)sound->hingeMotion(hingeSpeed,hingeAngle,hingePosition,cam.eye,listenerRight);
    auto& p=play.progress;
    if(p.orderStage==1||p.orderStage==2){
        const auto id=orderDoor(planOrder(seed,p.orderCount));
        if(id){
            const auto state=phy.doorStatus(id).state;
            if(p.orderStage==1&&state==DoorState::Open){p.orderStage=2;notify(L"Door holds open. Now close it fully.");}
            else if(p.orderStage==2&&state==DoorState::Latched){p.orderStage=3;notify(L"Latch checked. Return to the clerk.");}
        }
    }
    if(carActive){prevCar=curCar;curCar=phy.motion(carId).pose;if(driving)feet=curCar.p;}
    if(feet.y<world.height(feet.x,feet.z)-8){
        phy.release();feet=previousFeet=world.spawn();fall=0;driving=crouched=grounded=false;
        eyeHeight=previousEyeHeight=1.62f;notify(L"Returned to the street");
    }
    const auto visited=chunkAt(feet);
    if(explored.size()<explorationLimit)
        explored.insert(visited);
    // Re-evaluate on the way out. Ownership alone is not evidence of a theft.
    if(const Id item=phy.held();item&&metrics.ticks%6==0&&!play.progress.worldFacts.hasOpenClaim(item)){
        const auto it=live.find(item);
        if(it!=live.end()){
            const Id owner=possessionOwner(item,it->second.home);
            const auto actor=networkShops.find(owner);
            const auto* previous=play.progress.worldFacts.findOwnership(item);
            if(actor!=networkShops.end()&&(!previous||(previous->dispute!=DisputeState::Settled&&
               previous->acquired!=AcquireMethod::Purchased&&previous->acquired!=AcquireMethod::Bartered))){
                const Vec3 eyes=actor->second.npcPos+Vec3{0,1.55f,0};
                const Vec3 toItem=phy.motion(item).pose.p-eyes;
                const float range=length(toItem);
                if(range>.01f&&range<=12.f&&phy.ray(eyes,unit(toItem),range+.12f,owner).id==item){
                    const Id home=(Id(it->second.home.x&0xffff)<<16)|Id(it->second.home.z&0xffff);
                    play.progress.worldFacts.recordTakenPossession(seed,item,owner,home,goodCategoryOf(it->second.entity));
                    auto& claims=play.progress.propertyClaims;
                    if(!claims.contains(owner)&&claims.size()<propertyClaimLimit)
                        claims.emplace(owner,PropertyClaim{item,ClaimState::Requested});
                    notify(widenAsciiText(actorDisplayName(owner))+L" saw you carrying their property.");
                }
            }
        }
    }
    if(autosaveEnabled&&metrics.ticks%1800==0)backgroundSave();
    if(sound&&(priorPanel!=panel||panelAction))sound->ui();
}
void Session::draw(float alpha,bool vsync,const Overlay* pauseMenu){
    draws.clear();
    for(const auto& [id,body]:live){
        // Keep the buyer visible during the modal offer without disturbing the grip.
        if(panel==Panel::Exchange&&id==phy.held())continue;
        auto entity=body.entity;
        entity.pose=blend(body.previous,body.current,alpha);
        draws.push_back(entity);
        if(entity.role==Role::CabinetDoor)draws.push_back(net::cabinetHandle(entity));
    }
    for(const auto& [id,pane]:panes)if(!brokenPanes.contains(id))draws.push_back(pane.entity);
    if(!runningTaps.empty())for(auto& [id,tap]:taps)if(runningTaps.contains(id)){
        const float width=.012f+.002f*std::sin((metrics.ticks+alpha)*.74f);
        draws.push_back({0,Role::Decor,Shape::Cylinder,Material::Plaster,
                         {tap.spout-Vec3{0,.136f,0},{}},{width,.136f,width},{.49f,1.48f,2.3f}});
        if(dot(tap.spout-feet,tap.spout-feet)>25.f)continue;
        // Short ballistic droplets bounce from the drain inside the bowl.
        for(int i=0;i<6;++i){
            const float t=(float((metrics.ticks+2*i)%12)+alpha)/60.f;
            const float a=2.4f*i;
            const auto point=tap.spout+Vec3{.43f*t*std::cos(a),-.254f+t*(.98f-4.9f*t),.43f*t*std::sin(a)};
            draws.push_back({0,Role::Decor,Shape::Box,Material::Plaster,{point,{}},
                             {.004f,.006f,.004f},{1.2f,1.9f,2.4f}});
        }
    }
    if(regionalWorld(world.generation()))for(unsigned site=0;site<2;++site){
        const auto property=timberSite(seed,site);
        if(chunks.contains(property.home)&&!(play.progress.timber.damaged&(1u<<site)))draws.push_back(property.component);
    }
    const float time=(float(metrics.ticks)+alpha)/60.f;
    const Id interacting=panel==Panel::Exchange?exchangeBuyerId:panel==Panel::Shop&&shopkeeper?shopkeeper:
        panel==Panel::Shop||panel==Panel::Dialogue?Gameplay::clerkId:
        panel==Panel::Household?Gameplay::blueCottageOwnerId:panel==Panel::Keeper?Gameplay::relayKeeperId:0;
    play.append(draws,seed,feet,time,interacting);
    for(const auto& [id,poi]:networkShops){
        const auto delta=feet-poi.npcPos;
        const auto job=poi.kind==NetworkPoiInfo::Kind::Shopkeeper?Occupation::Shopkeeper:Occupation::Resident;
        AnimInput a{};
        a.phase=float(id%113)*.27f;
        a.stateTime=time;
        const auto claim=play.progress.propertyClaims.find(id);
        const bool demanding=claim!=play.progress.propertyClaims.end()&&claim->second.state!=ClaimState::Settled;
        if(interacting==id||(demanding&&length(delta)<7.f))a.state=CharAnim::Interact;
        else if(job==Occupation::Shopkeeper&&std::fmod(time+float(id%17),19.f)<4.f)
            a.state=CharAnim::ToolWork;
        drawCitizen(draws,seed,id,job,poi.npcPos,feet,std::atan2(delta.x,delta.z),a);
    }
    auto car=blend(prevCar,curCar,alpha);mob.append(draws,carActive?&car:nullptr,alpha,driving&&cabin);
    if(carActive&&cargo){
        auto e=edits.at(cargo).entity;
        e.pose={car.p+rotate(car.q,mob.starter().cargoSlots[0]+Vec3{0,e.half.y,0}),car.q};
        draws.push_back(e);
    }
    auto c=camera(alpha);target=phy.ray(c.eye,c.forward,3.4f,driving?carId:phy.held());
    const bool showTool=equipment!=Equipment::Empty&&!driving&&!panelOpen()&&!pauseMenu;
    std::vector<ViewModelPart> viewmodel;
    if(showTool){
        const unsigned recoil=equipment==Equipment::Marker?markerCooldown:toolCooldown;
        const float travel=std::max(0.f,float(recoil)-alpha);
        const float duration=equipment==Equipment::Marker?8.f:equipment==Equipment::Mallet?22.f:12.f;
        const float action=recoil?std::clamp(1.f-travel/duration,0.f,1.f):0.f;
        viewmodel=makeViewModel(seed,equipment==Equipment::Marker,equipment==Equipment::Mallet,markerAiming,
                                action,reloadTicks?1.f-(float(reloadTicks)-alpha)/24.f:0.f);
    }
    if(metrics.ticks<tracerUntil){
        const Vec3 beam=tracerEnd-tracerStart, dir=unit(beam);
        // Rotate the box's local Z axis onto the resolved muzzle-to-hit line.
        const float w=std::sqrt(std::max(0.f,(1.f+dir.z)*.5f));
        const Quat q=w>.0001f?Quat{-dir.y/(2*w),dir.x/(2*w),0,w}:Quat{0,1,0,0};
        draws.push_back({0,Role::Decor,Shape::Box,Material::Fabric,{tracerStart+beam*.5f,q},{.009f,.009f,length(beam)*.5f},{1.3f,2.f,.78f}});
        draws.push_back({0,Role::Decor,Shape::Sphere,Material::Fabric,{tracerStart},{.043f,.043f,.043f},{2.f,1.65f,.7f}});
    }
    for(const auto& mark:paint){
        if(metrics.ticks>=mark.expires)continue;
        Vec3 point=mark.point;
        if(mark.attached){
            auto body=live.find(mark.body);
            if(body==live.end() && !(mark.body==carId&&carActive))continue;
            const Pose pose=body==live.end()?car:blend(body->second.previous,body->second.current,alpha);
            point=pose.p+rotate(pose.q,point);
        }else if(!chunks.contains(mark.home))continue;
        draws.push_back({0,Role::Decor,Shape::Sphere,Material::Fabric,{point},{.043f,.043f,.043f},mark.tint});
    }
    renderer.updateLight(phy,c.eye);
    const bool targeted=target.id==Gameplay::clerkId||target.id==Gameplay::dummyId||
        target.id==Gameplay::relayKeeperId||target.id==Gameplay::relayCabinetId||
        target.id==Gameplay::blueCottageOwnerId||
        canUseNetworkShop(target.id)||live.contains(target.id)||(!driving&&carActive&&length(feet-curCar.p)<3.2f);
    renderer.draw(c,draws,!pauseMenu&&targeted,vsync,pauseMenu?*pauseMenu:overlay(),
                  showTool?std::span<const ViewModelPart>(viewmodel):std::span<const ViewModelPart>{});
}
Overlay Session::overlay() const{
    if(panel==Panel::Map)return mapOverlay();
    const auto& p=play.progress;
    const auto ascii=[](const std::wstring& s){
        std::string text;
        text.reserve(s.size());
        for(wchar_t c:s)text+=c>=32&&c<127?static_cast<char>(c):'?';
        return text;
    };
    Overlay o;
    const auto line=[&](const std::string& text,float y,bool accent=false){
        o.lines.push_back({text,panelOpen()?.084f:.032f,y,accent});
    };
    if(!panelOpen()){
        o.panelX=.02f;o.panelY=.025f;o.panelW=.52f;o.panelH=.092f;
        if(p.quest==0)line("Q marker   G tools   |   Optional delivery at the yard stall",.038f,true);
        else if(p.quest==1){
            const auto box=starterBoxLocation();
            line(phy.held()==sampleId?"Return the box to the clerk":
                 "Delivery box at "+std::to_string(int(box.x))+", "+std::to_string(int(box.z))+"   |   Tab map",.038f,true);
        }
        else if(p.orderStage==3)line("Work order ready. Return to the clerk [J].",.038f,true);
        else if(p.orderStage){
            const auto order=planOrder(seed,p.orderCount);
            if(order.action==OrderAction::RelayRepair)
                line(p.orderStage==1?"North Relay (north road): supply keeper [E]  |  Tab map"
                                    :"North Relay: take coil [E] and install in cabinet [E]",.038f,true);
            else line("Work order active   |   Tab map",.038f,true);
        }
        else line("Shop [E]   Work orders [J] at the clerk   Map [Tab]",.038f,true);
        line(ascii(hint()),.078f);
        return o;
    }
    o.panelX=.06f;o.panelY=.65f;o.panelW=.56f;o.panelH=.29f;
    if(panel==Panel::Exchange){
        const Id id=phy.held();
        const Id npc=buyer<3u?buyers[buyer]:exchangeBuyerId;
        const auto kind=offered(id);
        const auto preferred=buyerDemand(npc,buyer);
        const std::string titleName=buyer<3u?std::string(buyerNames[buyer]):actorDisplayName(npc);
        line(titleName+"  |  LOCAL TRADE",.668f,true);
        line(std::string("Wanted: ")+goods(preferred)+"   |   Other material accepted for less",.713f);
        const auto owner=std::ranges::find(p.purchases,id);
        const Id claimant=openClaimantFor(id,npc);
        if(kind==Supply::None)line(panelFeedback.empty()?"Nothing in hand.":ascii(panelFeedback),.757f);
        else if(owner!=p.purchases.end()){
            line(std::string("Already bought by ")+buyerNames[owner-p.purchases.begin()],.757f);
            if(buyer<3u&&p.purchases[buyer]==id)line("> Give it back [Enter]",.844f,true);
        }else if(buyerOwnsItem(npc,buyer,id)){
            line("Already bought by "+titleName,.757f);
            line("> Give it back [Enter]",.844f,true);
        }else if(buyerBudgetSpent(npc,buyer))line("My budget is spent. Try another buyer.",.757f);
        else if(claimant){
            line(panelFeedback.empty()?("REFUSED: Open claim by "+actorDisplayName(claimant)):ascii(panelFeedback),.757f,true);
            line("> Settle claim (1 provision or 2 credits) [E]",.797f,true);
            line("Offer anyway [Click / Enter] -> refused until settled",.844f);
        }else{
            line(panelFeedback.empty()?std::string("Offered: ")+goods(kind):ascii(panelFeedback),.757f);
            line(kind==preferred?"> Sell for 2 credits [Click]":"> Sell for 1 credit [Click]",.797f,true);
            line("> Trade for one provision [Enter]",.844f,true);
        }
    }else if(panel==Panel::Inventory){
        line("INVENTORY",.668f,true);
        line("Credits: "+std::to_string(p.credits),.713f);
        line("> Provision    x"+std::to_string(p.provisions),.75f,true);
        line("Q Marker   |   G Mallet / Glazing tool",.797f);
    }else if(panel==Panel::Timber){
        const auto& work=p.timber;
        const unsigned bit=1u<<timberPanel;
        const bool damaged=(work.damaged&bit)!=0,reported=(work.reported&bit)!=0;
        line(timberPanel==2?"TIMBER STEWARD":timberPanel==1?"INEZ  |  Upper ridge":"RUI  |  Lower ridge",.668f,true);
        const char* opening=timberPanel==2?"Two repair bundles are reserved for the ridge cottages.":
            (work.easement&bit)?"My shortcut has better papers than my cottage.":!damaged?"The panel is in one piece.":
            timberPanel==1?"The neighbor calls that hole a public footpath.":"My fence had exactly one good panel.";
        line(opening,.713f);
        if(!panelFeedback.empty())line(ascii(panelFeedback),.755f);
        if(timberPanel==1&&reported)line("> Offer a provision to agree on a shortcut [Click]",.797f,true);
        if(timberPanel==2&&work.stockReleased)line("> Recall displaced stock [Click]",.797f,true);
        if(timberPanel==2|| (damaged&&!(work.easement&bit)))
            line(timberPanel==2?"> Request timber [Enter]":reported?"> Hand over a held bundle [Enter]":"> Report damage [Enter]",.844f,true);
    }else if(panel==Panel::Household){
        line("MARA  |  Blue cottage",.668f,true);
        const bool ownBroken=brokenBlueCottagePane()!=0;
        line(!panelFeedback.empty()?ascii(panelFeedback):ownBroken?"My window blew a hole in the curtain budget.":
             "I'm giving the good curtains one more day.",.713f);
        if(ownBroken)line("> Ask Mara to report the pane [Click]",.797f,true);
        if(p.steward.request&&isBlueCottagePane(p.steward.request)&&p.glassPackIssued)
            line("> Deliver pack to me [Click]",.844f,true);
    }else if(panel==Panel::Orders){
        line("WORK ORDERS",.668f,true);
        if(p.orderCount>=maxOrders)line("The maintenance board is clear.",.713f);
        else{
            const auto order=planOrder(seed,p.orderCount);
            if(order.action==OrderAction::DoorCycle)
                line(order.blueCottage?"Open and close the blue cottage door.":"Open and close the porch cottage door.",.713f);
            else if(order.action==OrderAction::RangeCalibration)
                line("Check the yard marker. Hit the practice target twice.",.713f);
            else
                line("North Relay (north road): bring 1 provision and install coil.",.713f);
            if(!panelFeedback.empty())line(ascii(panelFeedback),.753f);
            if(p.orderStage && p.orderStage<3){
                const bool substitute=order.action==OrderAction::RangeCalibration && p.provisions!=0;
                line(substitute?"> Trade a provision to subcontract [Click]":"> Abandon order [Click]",.797f);
            }
            line(p.orderStage==0?"> Accept work [Enter]":p.orderStage==3?"> File work [Enter]":"Order in progress",.844f,true);
        }
    }else if(panel==Panel::Keeper){
        line("RELAY KEEPER",.668f,true);
        if(p.facts.relayRepaired)line("North Relay is back online. File the order with the clerk.",.713f);
        else if(!p.facts.keeperNeedsProvision)line("The spare coil is yours. Seat it in the relay cabinet [E].",.713f);
        else line("Relay coil failed. Trade 1 provision for my spare coil.",.713f);
        line(panelFeedback.empty()?"Provisions carried: "+std::to_string(p.provisions):ascii(panelFeedback),.757f);
        if(p.facts.keeperNeedsProvision)line("> Hand over 1 provision [Enter]",.844f,true);
    }else if(panel==Panel::Dialogue){
        line("CLERK",.668f,true);
        if(p.quest==0){
            line("Bring me the box on the stand.",.713f);
            line(panelFeedback.empty()?"It hasn't filed its paperwork.":ascii(panelFeedback),.75f);
            if(!brokenPanes.empty()||p.steward.request)
                line(p.steward.request?"> Request repair glass [Click]":"> Report broken pane [Click]",.797f,true);
            line("> Accept delivery [Enter]",.844f,true);
        }else{
            line("Bring me the box shown on your map.",.713f);
            if(!panelFeedback.empty())line(ascii(panelFeedback),.757f);
            line("> Recover displaced box [Click]",.797f);
            if(!brokenPanes.empty()||p.steward.request)
                o.lines.push_back({p.steward.request?"> Request repair glass [Click]":"> Report broken pane [Click]",.35f,.797f,true});
            line("> Hand over the box [Enter]",.844f,true);
        }
    }else if(shopkeeper){
        const auto shop=networkShops.find(shopkeeper);
        const bool isResident=shop!=networkShops.end()&&shop->second.kind==NetworkPoiInfo::Kind::BuildingOwner;
        line(shop==networkShops.end()?"SHOP":(isResident?keeperName(shopkeeper)+"  |  RESIDENT":shop->second.label),.668f,true);
        if(isResident){
            line("Household owner   |   Balance: "+std::to_string(p.credits)+" cr  |  Provisions: "+std::to_string(p.provisions),.713f);
        }else{
            line("Provision   In stock   2 credits   |   Balance: "+std::to_string(p.credits),.713f);
        }
        std::string response=isResident?"My household belongings are in order.":
            (p.quest==2?"Provisions available.":"Complete the yard delivery to unlock provisions.");
        if(shop!=networkShops.end()){
            const auto found=p.propertyClaims.find(shopkeeper);
            const auto* claim=found==p.propertyClaims.end()?nullptr:&found->second;
            if(const auto* object=shopProperty(shop->second,claim?claim->object:0)){
                const auto action=planPropertyClaim(claim,true,phy.held()==object->id,propertyDisplacement(*object)<.65f);
                if(action!=ClaimAction::None){
                    response=keeperName(shopkeeper)+" | Missing: "+propertyName(*object);
                    const char* label=action==ClaimAction::Offer?"Discuss missing property [E]":
                        action==ClaimAction::ReturnHeld?"Hand over property [E]":
                        action==ClaimAction::ConfirmReturn?"Confirm return [E]":"Discuss open claim [E]";
                    line(label,.797f,true);
                    if(claim){
                        o.lines.push_back({"Offer provision",.40f,.797f,true});
                        o.lines.push_back({"Decline",.53f,.797f,true});
                    }
                }
            }
        }
        line(panelFeedback.empty()?response:ascii(panelFeedback),.757f);
        if(isResident)line("> Settle open claim (1 provision or 2 credits) [Enter]",.844f,true);
        else if(p.quest==2)line("> Buy 1 provision [Enter]",.844f,true);
    }else{
        line(p.steward.repairs?"YARD CO-OP  |  Trusted repairer":"YARD CO-OP  |  Clerk and housing steward",.668f,true);
        line("Provision   In stock   2 credits   |   Balance: "+std::to_string(p.credits),.713f);
        line(panelFeedback.empty()?"Delivery complete. Provisions available.":ascii(panelFeedback),.757f);
        if(!brokenPanes.empty()&&!p.steward.request){
            line("> Tell the clerk about a damaged window [Click]",.797f,true);
        }else if(p.steward.request){
            line("> Glass pack: "+std::to_string(p.steward.repairs?1u:Gameplay::glassPackPrice)+" credits [Click]",.797f,true);
            o.lines.push_back({"> Hand over pack [Click]",.35f,.797f,true});
        }
        line("> Buy 1 provision [Enter]",.844f,true);
    }
    line("Back [Esc]",.900f);
    return o;
}
Overlay Session::mapOverlay() const{
    Overlay o;
    const bool network=networkWorld(world.generation());
    o.panelX=.14f;o.panelY=.08f;o.panelW=.72f;o.panelH=.83f;
    o.lines.push_back({"FIELD MAP",.17f,.108f,true});
    o.lines.push_back({"N",.497f,.129f,true});
    o.lines.push_back({"Drag / arrows to pan   |   Wheel / +/- to zoom",.17f,.806f,false});
    o.lines.push_back({"> Center [Home]",.17f,.85f,true});
    o.lines.push_back({"> Close [Tab]",.70f,.85f,true});
    o.lines.push_back({"+ You   # Objective",.687f,.235f,true});
    o.lines.push_back({network?"Paved / gravel / path":"Road / building",.687f,.278f,false});
    o.lines.push_back({network?"Shops / residents":"Forest / unknown",.687f,.313f,false});
    if(world.generation()!=WorldGeneration::Legacy)o.lines.push_back({"> Timber workshop",.687f,.39f,true});
    if(regionalWorld(world.generation()))o.lines.push_back({"> Upper depot",.687f,.44f,true});
    const float span=mapSpan(mapScale);
    const Vec3 center=mapCenter;
    const Vec3 low=center-Vec3{span*.5f,0,span*.5f},high=center+Vec3{span*.5f,0,span*.5f};
    const auto begin=chunkAt(low),end=chunkAt(high);
    auto tile=[&](float x,float y,float w,float h,Vec3 color){o.rectangles.push_back({x,y,w,h,color});};
    auto screen=[&](Vec3 point){
        return Vec3{mapX+mapW*(point.x-low.x)/span,mapY+mapH*(high.z-point.z)/span,0};
    };
    auto patch=[&](Vec3 min,Vec3 max,Vec3 color){
        const auto a=screen({std::max(min.x,low.x),0,std::min(max.z,high.z)});
        const auto b=screen({std::min(max.x,high.x),0,std::max(min.z,low.z)});
        if(b.x>a.x&&b.y>a.y)tile(a.x,a.y,b.x-a.x,b.y-a.y,color);
    };
    tile(mapX-.002f,mapY-.004f,mapW+.004f,mapH+.008f,{.36f,.50f,.48f});
    tile(mapX,mapY,mapW,mapH,{.047f,.071f,.083f});
    if(network){
        tile(.687f,.304f,.014f,.004f,{.52f,.56f,.58f});
        tile(.706f,.304f,.014f,.004f,{.64f,.55f,.43f});
        tile(.725f,.304f,.014f,.004f,{.74f,.77f,.76f});
        tile(.687f,.339f,.005f,.009f,{.47f,.82f,1.f});
        tile(.706f,.339f,.005f,.009f,{.74f,.84f,.62f});
    }
    const float scale=span>400.f?100.f:span>190.f?50.f:span>90.f?25.f:10.f;
    tile(.17f,.717f,mapW*scale/span,.0025f,{.75f,.84f,.81f});
    o.lines.push_back({std::to_string(int(scale))+" m",.17f,.725f,false});
    const Vec3 colors[]={{.15f,.28f,.21f},{.23f,.32f,.24f},{.26f,.33f,.25f},{.32f,.34f,.31f},{.36f,.34f,.29f}};
    std::erase_if(mapTiles,[&](const auto& tile){
        const auto key=tile.first;
        return key.x<begin.x||key.x>end.x||key.z<begin.z||key.z>end.z;
    });
    for(int z=begin.z;z<=end.z;++z)for(int x=begin.x;x<=end.x;++x){
        const ChunkKey key{x,z};
        if(!explored.contains(key))continue;
        const Vec3 start{x*chunkSize,0,z*chunkSize},endTile=start+Vec3{chunkSize,0,chunkSize};
        auto [entry,inserted]=mapTiles.try_emplace(key);
        if(inserted)entry->second=surveyTile(seed,key,world.generation());
        const auto cell=districtAt(seed,key);
        const float height=world.height(start.x+16.f,start.z+16.f);
        const Vec3 base=key==regionalPoiChunk?Vec3{.23f,.43f,.45f}:colors[static_cast<unsigned>(cell.kind)];
        patch(start,endTile,base+Vec3{.017f,.021f,.018f}*std::clamp(height,-3.f,8.f));
        for(const auto& feature:entry->second){
            const auto color=feature.color;
            // Thin pedestrian surfaces and trees add detail once they are legible.
            if(network&&span>360.f&&
               ((color.x==.74f&&color.y==.77f&&color.z==.76f)||
                (color.x==.16f&&color.y==.43f&&color.z==.22f)))continue;
            const Vec3 a=feature.center-feature.half,b=feature.center+feature.half;
            patch({std::max(a.x,start.x),0,std::max(a.z,start.z)},
                  {std::min(b.x,endTile.x),0,std::min(b.z,endTile.z)},color);
        }
    }
    if(network)networkMap.append(o,world,explored,center,span);
    auto marker=[&](Vec3 point,Vec3 color,float size,bool pin){
        const Vec3 delta=(point-center)*(2.f/span);
        const float reach=std::max(std::abs(delta.x),std::abs(delta.z));
        if(reach>1.f&&!pin)return;
        const Vec3 pos=screen(center+delta*(span*.5f/std::max(1.f,reach/.945f)));
        const float w=size*9.f/16.f;
        tile(pos.x-w*.68f,pos.y-size*.68f,w*1.36f,size*1.36f,{.018f,.023f,.027f});
        tile(pos.x-w*.5f,pos.y-size*.5f,w,size,color);
        if(pin)tile(pos.x-w*.18f,pos.y-size*.18f,w*.36f,size*.36f,{.13f,.095f,.039f});
    };
    if(world.generation()!=WorldGeneration::Legacy)marker(ridgeLot(seed,true).center,{.61f,.80f,.65f},.012f,false);
    if(regionalWorld(world.generation())){
        marker(upperRidgeLot(seed,true).center,{.61f,.80f,.65f},.012f,false);
        for(unsigned site=0;site<2;++site)if(play.progress.timber.damaged&(1u<<site))
            marker(timberSite(seed,site).owner,{.87f,.47f,.27f},.010f,false);
    }
    const Vec3 heading=driving?rotate(curCar.q,{0,0,1}):facing(yaw,0);
    for(int n=1;n<=4;++n)marker(feet+heading*(span*.010f*float(n)),{.38f,.92f,1.f},.004f,false);
    marker(feet,{.25f,.93f,1.f},.011f,false);

    if(const auto objective=mapObjective()){
        const auto& [destination,label]=*objective;
        marker(destination,{1.f,.72f,.26f},.019f,true);
        const Vec3 delta=destination-feet;
        const float distance=std::hypot(delta.x,delta.z);
        const float angle=std::atan2(delta.x,delta.z);
        constexpr const char* directions[]{"N","NE","E","SE","S","SW","W","NW"};
        const unsigned direction=unsigned(std::lround(angle*4.f/3.14159265f)+8)&7u;
        o.lines.push_back({label,.17f,.235f,true});
        o.lines.push_back({std::to_string(int(distance))+" m "+directions[direction],.17f,.270f,false});
        if(network)o.lines.push_back({"Click to focus",.17f,.305f,false});
    }
    return o;
}
std::optional<std::pair<Vec3,std::string>> Session::mapObjective() const{
    auto objective=[](Vec3 point,const char* label){return std::pair{point,std::string(label)};};
    if(play.progress.quest==1){
        const bool returning=phy.held()==sampleId||cargo==sampleId;
        return objective(returning?Vec3{9.10f,0,3.75f}:starterBoxLocation(),returning?"Delivery clerk":"Delivery box");
    }
    if(play.progress.orderStage){
        const auto order=planOrder(seed,play.progress.orderCount);
        if(play.progress.orderStage==3)return objective({9.10f,0,3.75f},"Report to clerk");
        if(order.action==OrderAction::RelayRepair)return objective(regionalPoiMarker,"North Relay");
        if(order.action==OrderAction::RangeCalibration)return objective({6.9f,0,3.75f},"Marker range");
        if(order.blueCottage)return objective({19.6f,0,15.f},"Blue cottage");
        return objective({11.f,0,13.5f},"Porch cottage");
    }
    if(play.progress.timber.reported){
        const auto& work=play.progress.timber;
        unsigned stock=0;
        if(timberStock(phy.held(),stock)||timberStock(cargo,stock)||work.consumed==3){
            const unsigned site=(work.reported&1u)?0u:1u;
            return objective(timberSite(seed,site).owner,site?"Inez - upper ridge":"Rui - lower ridge");
        }
        return objective(ridgeLot(seed,true).center,"Timber workshop");
    }
    if(play.progress.quest==0)return objective({9.10f,0,3.75f},"Meet the clerk");
    if(world.generation()!=WorldGeneration::Legacy)return objective(ridgeLot(seed,true).center,"Timber workshop");
    return std::nullopt;
}
SaveState Session::snapshot(){
    for(auto& [id,b]:live)remember(id,b);
    if(carActive){Entity e{};e.id=carId;e.role=Role::Vehicle;e.pose=curCar;e.half={.88f,.235f,1.57f};e.mass=880;edits[carId]={e,{0,0},phy.motion(carId)};}
    return {feet,yaw,pitch,driving,edits,play.progress,explored,brokenPanes,world.generation(),cargo,runningTaps};
}
void Session::backgroundSave(){
    if(autosave.valid()&&autosave.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return;
    const bool previousFailed=autosave.valid()&&!autosave.get();
    const auto& p=play.progress;
    const unsigned editsSinceStart=metrics.grabs+metrics.throws+metrics.doors+paneChanges;
    if(!previousFailed&&length(feet-autosavePosition)<3.f&&editsSinceStart==autosaveEdits&&p==autosaveProgress)return;
    autosavePosition=feet;
    autosaveEdits=editsSinceStart;
    autosaveProgress=p;
    auto destination=path;destination+=L".auto";
    autosave=std::async(std::launch::async,[destination=std::move(destination),worldSeed=seed,state=snapshot()]{
        return writeSave(destination,worldSeed,state);
    });
}
bool Session::save(bool releaseHeld){
    if(releaseHeld)phy.release();
    const bool ok=writeSave(path,seed,snapshot());
    if(ok)++metrics.saves;
    notify(ok?L"World saved":L"Save failed");
    return ok;
}
void Session::quietMotion(){
    if(!sound)return;
    sound->hingeMotion(0,0,{},{},{});
    sound->water(0,0);
    sound->vehicle(-1.f,0.f,0.f);
}
bool Session::load(){
    SaveState s;
    if(!readSaveSlot(path,seed,saveGenerationLocked?std::optional(world.generation()):std::nullopt,s)){
        notify(L"No valid save for this seed");return false;
    }
    restore(std::move(s));
    return true;
}
void Session::restore(SaveState s){
    quietMotion();
    const auto previousDamage=play.progress.timber.damaged;
    phy.release();for(const auto& [id,b]:live)phy.remove(id);live.clear();timberDebris.clear();if(carActive){phy.remove(carId);carActive=false;}
    if(s.generation!=world.generation()){
        clearWorldGeometry();
        world.setGeneration(s.generation);
        mob.setPhysicalTraffic(networkWorld(s.generation));
        mob.terrainSurface={};
        if(networkWorld(s.generation))mob.terrainSurface=[this](float x,float z){return world.surfaceMaterial(x,z);};
        // The autosave comparison belongs to the previously loaded world.
        autosavePosition={1.e6f,0,0};
    }
    play.progress=s.progress;
    if(regionalWorld(world.generation()))for(unsigned site=0;site<2;++site){
        const auto property=timberSite(seed,site);
        const unsigned bit=1u<<site;
        if(!chunks.contains(property.home)||!((previousDamage^play.progress.timber.damaged)&bit))continue;
        if(play.progress.timber.damaged&bit)phy.remove(property.component.id);
        else phy.add(property.component);
        renderer.invalidate(property.component.pose.p,12.f);
    }
    explored=std::move(s.explored);
    for(const auto& [id,pane]:panes){
        const bool broken=s.brokenPanes.contains(id);
        if(broken!=brokenPanes.contains(id))setPaneSolid(pane.entity,!broken);
    }
    if(brokenPanes!=s.brokenPanes)++paneChanges;
    brokenPanes=std::move(s.brokenPanes);
    runningTaps=std::move(s.runningTaps);
    equipment=Equipment::Empty;
    markerAiming=false;
    reloadTicks=markerCooldown=toolCooldown=tracerUntil=0;
    paint={};
    panel=Panel::None;
    shopkeeper=0;
    doorTarget=0;
    edits=std::move(s.bodies);feet=previousFeet=s.feet;yaw=s.yaw;pitch=s.pitch;fall=0;driving=s.driving;
    cargo=s.cargo;
    if(play.progress.quest==2){
        if(cargo==sampleId)cargo=0;
        edits.erase(sampleId);
    }
    if(chunks.contains(ChunkKey{}))mountGlassPack();
    for(const auto& [key,c]:chunks)for(const auto& e:c.entities)if((e.role==Role::Prop||hinged(e.role))&&!edits.contains(e.id))mount(e,key,nullptr);
    for(const auto& [id,b]:edits)if(id!=carId&&chunks.contains(hinged(b.entity.role)?b.home:chunkAt(b.motion.pose.p)))mount(b.entity,b.home,&b.motion);
    registerSavedCar();
    clearanceOnArrival=!ready();
    crouched=!driving&&!phy.canStand(feet);grounded=false;
    eyeHeight=previousEyeHeight=crouched?1.04f:1.62f;
    renderer.invalidate(feet,12);++metrics.restores;notify(L"World loaded");
}
std::wstring Session::hint() const{
    if(!driving){
        const auto leaf=live.find(target.id);
        if(leaf!=live.end()&&leaf->second.entity.role==Role::CabinetDoor)
            return std::abs(phy.doorStatus(leaf->first).angle)>.30f?L"E close cabinet":L"E open cabinet";
    }
    if(metrics.ticks<messageUntil)return message;
    if(driving)return balancedDriving?L"WASD drive  Space brake  Ctrl handbrake  V camera  E exit":L"W/S drive   A/D steer   Space brake   H horn   V camera   E exit";
    if(equipment==Equipment::Mallet&&!phy.held())return L"LMB swing mallet   |   G switch to glazing tool";
    if(equipment==Equipment::GlazingTool&&!phy.held())return L"LMB fit glass   |   G stow";
    if(equipment==Equipment::Marker&&!phy.held())return L"LMB mark  RMB aim  R reload  Q stow  |  "+
        std::to_wstring(play.progress.markerRounds)+L" / "+std::to_wstring(play.progress.markerReserve);
    if(const auto kind=offered(phy.held());kind!=Supply::None){
        const Id claimant=openClaimantFor(phy.held(),0);
        const bool aimingShopBuyer=canUseNetworkShop(target.id)&&
            networkShops.at(target.id).kind==NetworkPoiInfo::Kind::Shopkeeper&&
            live.contains(phy.held())&&possessionOwner(phy.held(),live.at(phy.held()).home)!=target.id;
        if(std::ranges::find(buyers,target.id)!=std::end(buyers)||aimingShopBuyer)
            return claimant?L"E offer (open claim)   Shift+E drop":L"E trade   Shift+E drop";
        if(!carActive||length(feet-curCar.p)>3.2f){
            if(claimant)return L"Open claim by "+widenAsciiText(actorDisplayName(claimant))+L"   |   Settle or return [E]   Shift+E drop";
            const auto& sales=play.progress.purchases;
            const auto owner=std::ranges::find(sales,phy.held());
            const wchar_t* names[]={L"yard clerk",L"Mara",L"relay keeper"};
            if(owner!=sales.end())return std::wstring(L"Return to ")+names[owner-sales.begin()]+L" [E]   Shift+E drop";
            for(unsigned i=0;i<sales.size();++i)if(!sales[i]&&kind==demand(seed,i))
                return std::wstring(kind==Supply::Wood?L"Wood":L"Metal")+L"   |   2 credits from "+names[i]+L" [E]   Shift+E drop";
            return L"Trade with clerk, Mara or relay [E]   Shift+E drop   LMB throw";
        }
    }
    if(phy.held()&&target.id==Gameplay::clerkId)return L"E speak   Shift+E drop   LMB throw";
    if(canUseNetworkShop(target.id)){
        const bool isResident=networkShops.at(target.id).kind==NetworkPoiInfo::Kind::BuildingOwner;
        if(isResident)return phy.held()?L"E speak to resident   Shift+E drop   LMB throw":L"E speak to resident";
        return phy.held()?L"E shop   Shift+E drop   LMB throw":L"E shop";
    }
    if(phy.held()&&coilId&&phy.held()==coilId&&target.id==Gameplay::relayCabinetId)return L"E install spare coil   Shift+E drop   LMB throw";
    if(carActive&&length(feet-curCar.p)<3.2f&&(phy.held()||cargo))
        return phy.held()?L"Aim at car: E secure cargo   |   Shift+E drop   LMB throw":
            L"Aim at car: Shift+E unload cargo   |   E drive";
    if(regionalWorld(world.generation())){
        if(target.id==workshopForeman(seed))return phy.held()?L"E speak to timber steward   Shift+E drop   LMB throw":L"E speak to timber steward";
        if(target.id==timberSite(seed,0).ownerId)return phy.held()?L"E speak to Rui   Shift+E drop   LMB throw":L"E speak to Rui";
        if(target.id==timberSite(seed,1).ownerId)return phy.held()?L"E speak to Inez   Shift+E drop   LMB throw":L"E speak to Inez";
        if((target.id&4095)==3776)return L"Timber panel  |  Heavy thrown props can break it";
    }
    if(target.id==Gameplay::blueCottageOwnerId)return phy.held()?L"E speak to blue cottage owner   Shift+E drop   LMB throw":L"E speak to blue cottage owner";
    if(target.id==Gameplay::relayKeeperId)return phy.held()?L"E speak to relay keeper   Shift+E drop   LMB throw":L"E speak to relay keeper";
    if(doorTarget){
        return phy.held()?L"E open / close   Shift+E drop   LMB throw":L"E open / close";
    }
    if(phy.held())return L"E drop   LMB throw";
    if(taps.contains(target.id))return runningTaps.contains(target.id)?L"E turn off tap":L"E turn on tap";
    if(target.id==Gameplay::clerkId)return L"E speak  |  I inventory";
    if(target.id==Gameplay::relayCabinetId)
        return play.progress.facts.relayRepaired?L"North Relay online":
            play.canTakeCoil()?L"Pick up spare coil on bench [E]":L"Relay offline  |  Speak to keeper [E]";
    if(target.id==Gameplay::dummyId)
        return L"Q equip the yard marker";
    if(coilId&&target.id==coilId)
        return play.canTakeCoil()?L"E pick up spare coil":L"Keeper's spare coil  |  Speak to keeper [E]";
    if(auto it=live.find(target.id);it!=live.end())return hinged(it->second.entity.role)?L"E open / close":L"E pick up";
    if(carActive&&length(feet-curCar.p)<3.2f)return L"E drive";
    return letterCrouch?L"WASD move   C crouch   I inventory":L"WASD move   Ctrl crouch   I inventory";
}
}
