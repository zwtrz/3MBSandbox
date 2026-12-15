#pragma once
#include "physics.hpp"
#include "world_facts.hpp"
#include <array>
#include <map>
#include <string>

namespace cg {
enum class ItemOwner : unsigned { Keeper = 0, Player = 1, RelayStation = 2 };
struct WorldFacts {
    ItemOwner coilOwner{ItemOwner::Keeper};
    bool keeperNeedsProvision{true};
    bool relayRepaired{false};
    bool operator==(const WorldFacts&) const = default;
};
// The clerk keeps one open request. The component ID identifies both the
// household and its damaged surface without exposing every world edit to NPCs.
struct StewardMemory {
    Id request{};
    unsigned repairs{};
    bool operator==(const StewardMemory&) const = default;
};
enum class RepairAction { None, Report, Supply, Collect, Deliver };
inline RepairAction nextRepairAction(const StewardMemory& steward,bool playerHasNews,bool packIssued,bool held){
    if(!steward.request)return playerHasNews?RepairAction::Report:RepairAction::None;
    if(!packIssued)return RepairAction::Supply;
    return held?RepairAction::Deliver:RepairAction::Collect;
}
struct TimberWork {
    unsigned damaged{}, reported{}, restored{}, easement{}, consumed{};
    bool stockReleased{};
    bool operator==(const TimberWork&) const = default;
};
enum class ClaimState : unsigned { Requested=1, Returned, Settled, Declined };
struct PropertyClaim {
    Id object{};
    ClaimState state{ClaimState::Requested};
    bool operator==(const PropertyClaim&) const = default;
};
inline constexpr unsigned propertyClaimLimit=2048;
enum class ClaimAction { None, Offer, CarryBack, ReturnHeld, ConfirmReturn };
ClaimAction planPropertyClaim(const PropertyClaim*,bool missing,bool holding,bool restored);
std::string keeperName(Id);

struct Progress {
    unsigned quest{}, credits{}, provisions{}, practiceHits{};
    unsigned orderCount{}, orderStage{}, markerRounds{3}, markerReserve{12};
    WorldFacts facts{};
    bool glassPackIssued{};
    StewardMemory steward;
    TimberWork timber;
    std::map<Id,PropertyClaim> propertyClaims;
    // V10. Each local buyer can fund one delivery. The prop remains in Jolt.
    std::array<Id,3> purchases{};
    // V11. Shared systemic ownership, claims, relationships, business needs and quests.
    WorldFactGraph worldFacts;
    bool operator==(const Progress&) const = default;
};
enum class OrderAction { DoorCycle, RangeCalibration, RelayRepair };
inline constexpr unsigned maxOrders = 3;
struct WorkOrder { OrderAction action{}; bool blueCottage{}; };
WorkOrder planOrder(unsigned seed,unsigned completed);
enum class Supply { None, Wood, Metal };
Supply supplyKind(const Entity&);
Supply demand(unsigned seed, unsigned buyer);
class Gameplay {
public:
    static constexpr Id clerkId=0xff00000000000010ull, dummyId=0xff00000000000011ull;
    static constexpr Id relayKeeperId=0xff00000000000012ull, relayCabinetId=0xff00000000000013ull;
    static constexpr Id glassPackId=0xff00000000000014ull;
    static constexpr Id blueCottageOwnerId=0xff00000000000015ull;
    static constexpr unsigned glassPackPrice=2;
    void start(Physics& physics);
    void startPoi(Physics& physics);
    void stopPoi(Physics& physics);
    void stop(Physics& physics);
    void append(std::vector<Entity>&,unsigned seed,Vec3 viewer,float time,Id interacting) const;
    void step();
    std::wstring useDelivery(bool carryingSample);
    std::wstring buyProvision();
    std::wstring practice(Id target);
    std::wstring useOrder(WorkOrder order,bool targetsAvailable,bool substitute);
    bool canTakeCoil() const { return progress.facts.coilOwner==ItemOwner::Player; }
    bool canFulfillKeeperNeed() const {
        return progress.facts.keeperNeedsProvision && progress.facts.coilOwner==ItemOwner::Keeper && progress.provisions>0;
    }
    bool canRepairRelay(bool holdingCoil) const {
        return !progress.facts.relayRepaired && progress.facts.coilOwner==ItemOwner::Player && holdingCoil;
    }
    std::wstring fulfillKeeperNeed();
    std::wstring repairRelay(bool holdingCoil);
    Progress progress;
    bool active{}, poiActive{};
private:
    unsigned resetTicks{};
    unsigned practiceHealth{3};
};
}
