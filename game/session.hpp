#pragma once
#include "world.hpp"
#include "renderer.hpp"
#include "mobility.hpp"
#include "persistence.hpp"
#include "sound.hpp"
#include "network_map.hpp"
#include <future>
#include <array>
#include <set>
#include <optional>
#include <string>
namespace cg {
struct Input {
    float forward{},side{},lookX{},lookY{};
    bool run{},jump{},use{},grab{},honk{},save{},load{},inventory{},practice{},crouch{};
    bool confirm{},back{},click{};
    float pointerX{},pointerY{};
    bool handbrake{},map{},orders{},equip{},fire{},aim{},reload{};
    int mapPanX{},mapPanZ{},mapZoom{};
    bool mapRecenter{};
    float mapDragX{},mapDragY{},mapWheel{},mapPointerX{},mapPointerY{};
    bool tool{},changeView{};
};
struct RunStats {
    unsigned ticks{},loads{},unloads{},peakChunks{},peakBodies{},grabs{},throws{},doors{},entries{},exits{},saves{},restores{};
    std::uint64_t chunkInstallUs{};
};
class Session {
public:
    Session(unsigned seed,Renderer&,std::filesystem::path savePath,WorldGeneration generation=WorldGeneration::Legacy);
    ~Session();
    void look(float x,float y);
    void step(Input,float dt);
    void draw(float alpha,bool vsync,const Overlay* pauseMenu=nullptr);
    void stream();
    bool ready() const;
    void debugSpawn(float x,float z);
    Camera camera(float alpha) const;
    bool save(bool releaseHeld=true); bool load();
    void restore(SaveState);
    void quietMotion();
    Progress progress() const{return play.progress;}
    const RunStats& stats() const{return metrics;}
    TrafficStats traffic() const{return mob.stats();}
    void trafficVehicles(std::vector<TrafficVehicle>& out) const{mob.trafficVehicles(out);}
    std::span<const PhysicsImpact> impacts() const{return phy.impacts();}
    Vec3 position() const{return feet;}
    bool inCar() const{return driving;}
    void setOriginalHandling(bool original){mob.setOriginalHandling(original);}
    void setBalancedHandling(bool balanced){mob.setBalancedHandling(balanced);balancedDriving=balanced;}
    void setYawAssist(float value){mob.setYawAssist(value);}
    void setLetterCrouch(bool letter){letterCrouch=letter;}
    void setExtendedView(bool enabled);
    unsigned sceneryCount() const{return unsigned(scenery.size());}
    void setSound(Sound& output){sound=&output;}
    void enableAutosave(){autosaveEnabled=true;}
    void lockSaveGeneration(){saveGenerationLocked=true;}
    Vec3 mapPointAt(float x,float y) const;
    bool mapOpen() const{return panel==Panel::Map;}
    bool panelOpen() const{return panel!=Panel::None;}
    Id held() const{return phy.held();}
    Id storedCargo() const{return cargo;}
    RayHit hit() const{return target;}
    Id focusedDoor() const{return doorTarget;}
    DoorStatus inspectDoor(Id id) const{return phy.doorStatus(id);}
    Vec3 carPoint() const;
    Id liveProp() const;
    Motion inspect(Id id) const{return phy.motion(id);}
    unsigned chunkCount() const{return unsigned(chunks.size());}
    unsigned bodyCount() const{return unsigned(live.size());}
    unsigned exploredCount() const{return unsigned(explored.size());}
    bool chunkResident(ChunkKey key) const{return chunks.contains(key);}
    bool poiLoaded() const{return play.poiActive;}
    bool hasLiveCoil() const{return coilId&&live.contains(coilId);}
    GenerationStats generationStats() const{return world.generationStats();}
    WorldGeneration generation() const{return world.generation();}
    std::wstring hint() const;
    const std::wstring& lastPanelFeedback() const{return panelFeedback;}
    std::vector<NetworkPoiInfo> residentPois() const;
private:
    enum class Panel { None, Dialogue, Shop, Inventory, Map, Orders, Keeper, Household, Timber, Exchange };
    unsigned buyer{};
    Id exchangeBuyerId{};
    void exchange(bool cash);
    void settleExchangeClaim();
    Supply offered(Id) const;
    Id possessionOwner(Id itemId,ChunkKey home) const;
    Id openClaimantFor(Id itemId,Id prospectiveBuyer=0) const;
    Supply buyerDemand(Id npcId,unsigned fixedIndex) const;
    bool buyerBudgetSpent(Id npcId,unsigned fixedIndex) const;
    bool buyerOwnsItem(Id npcId,unsigned fixedIndex,Id itemId) const;
    struct Body {
        Entity entity; ChunkKey home; Pose previous,current;
        DoorState doorState{DoorState::Latched};
        unsigned nextRollTick{};
        bool hingeMoving{};
    };
    struct Pane {Entity entity;ChunkKey home;};
    unsigned seed; Renderer& renderer; std::filesystem::path path; World world; Physics phy; Mobility mob; Gameplay play; Id sampleId{}, coilId{};
    Vec3 starterBoxLocation() const;
    std::wstring recoverStarterBox();
    std::map<ChunkKey,Chunk> chunks;std::map<Id,Body> live;std::map<Id,SavedBody> edits;
    std::set<ChunkKey> explored;
    mutable std::map<ChunkKey,std::vector<MapPatch>> mapTiles;
    NetworkMapSurvey networkMap;
    Vec3 mapCenter{};
    float mapScale{2.5f};
    bool extendedView{true};
    std::set<ChunkKey> scenery;
    std::optional<ChunkKey> sceneryCenter;
    std::vector<ChunkKey> sceneryQueue;
    std::future<Chunk> sceneryJob;
    void streamScenery();
    void clearWorldGeometry();
    void transferCargo(bool load);
    Id cargo{};
    std::map<Id,Pane> panes;
    std::set<Id> brokenPanes;
    std::map<Id,Tap> taps;
    std::set<Id> runningTaps;
    std::map<Id,unsigned> timberDebris;
    unsigned timberPanel{};
    void damageTimber(const PhysicsImpact&);
    void useTimber(bool alternate);
    void recoverWorkshopStock();
    bool timberStock(Id,unsigned&) const;
    unsigned paneChanges{};
    Sound* sound{};
    float stepDistance{};
    std::future<bool> autosave;
    bool autosaveEnabled{},saveGenerationLocked{};
    Vec3 autosavePosition{};
    unsigned autosaveEdits{};
    Progress autosaveProgress{};
    std::vector<Entity> draws; Vec3 feet,previousFeet;float yaw{},pitch{},fall{};bool driving{},grounded{},carActive{},cabin{};
    bool crouched{},clearanceOnArrival{},letterCrouch{};
    enum class Equipment { Empty, Marker, Mallet, GlazingTool };
    Equipment equipment{};
    bool balancedDriving{},markerAiming{};
    unsigned markerCooldown{},toolCooldown{},reloadTicks{},tracerUntil{};
    Vec3 tracerStart{},tracerEnd{};
    struct PaintMark { Id body{}; ChunkKey home{}; Vec3 point{}, tint{}; unsigned expires{}; bool attached{}; };
    std::array<PaintMark,16> paint{};
    unsigned paintCursor{};
    float eyeHeight{1.62f},previousEyeHeight{1.62f};
    Pose prevCar{},curCar{};RayHit target{};Id doorTarget{};RunStats metrics;std::wstring message;unsigned messageUntil{};
    Panel panel{};
    std::wstring panelFeedback;
    std::map<Id,NetworkPoiInfo> networkShops;
    Id shopkeeper{};
    void streamNetworkShops();
    bool canUseNetworkShop(Id) const;
    const Entity* shopProperty(const NetworkPoiInfo&,Id object=0) const;
    float propertyDisplacement(const Entity&) const;
    void usePropertyClaim(bool settle,bool decline);
    std::optional<std::pair<Vec3,std::string>> mapObjective() const;
    void useClerk();
    Id focusDoor(const Camera&,const RayHit&) const;
    void useGlazing(bool repair);
    void mountGlassPack();
    void damagePane(Id);
    void setPaneSolid(const Entity&,bool solid);
    void useKeeper();
    void reportBlueCottagePane();
    void deliverBlueCottagePack();
    bool repairRequestedPane(bool requireHeld=true);
    Id brokenBlueCottagePane() const;
    bool isBlueCottagePane(Id id) const;
    Id orderDoor(WorkOrder) const;
    void stepEquipment(Input,const Camera&);
    void useMallet(const Camera&);
    void useGlazingTool(const Camera&);
    Overlay mapOverlay() const;
    Overlay overlay() const;
    void mount(const Entity&,ChunkKey,const Motion*);
    void registerSavedCar();
    void remember(Id,const Body&);
    SaveState snapshot();
    void backgroundSave();
    void notify(std::wstring s);
};
}
