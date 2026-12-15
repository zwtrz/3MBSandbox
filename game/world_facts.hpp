#pragma once
#include "scene.hpp"
#include "recipes.hpp"
#include <map>
#include <set>
#include <string>
#include <vector>

namespace cg {

// Reserved actor ID representing the player in ownership & systemic action facts.
inline constexpr Id playerActorId = 0xff000000000000f0ull;

inline constexpr unsigned worldFactOwnershipLimit = 4096;
inline constexpr unsigned worldFactRelationshipLimit = 2048;
inline constexpr unsigned worldFactNeedLimit = 2048;
inline constexpr unsigned worldFactQuestLimit = 2048;

enum class AcquireMethod : unsigned {
    Generated = 0,
    Purchased = 1,
    Bartered = 2,
    Taken = 3,
    Gifted = 4,
    Crafted = 5,
    Recovered = 6
};

enum class DisputeState : unsigned {
    None = 0,
    OpenClaim = 1,
    Settled = 2,
    Returned = 3,
    Declined = 4
};

enum class GoodCategory : unsigned {
    None = 0,
    Wood = 1,
    Metal = 2,
    Glass = 3,
    ContainerStock = 4,
    Fixture = 5,
    Provision = 6,
    VehiclePart = 7
};

enum class SystemicActionKind : unsigned {
    Obtain = 0,
    Buy = 1,
    Sell = 2,
    Barter = 3,
    TransportCargo = 4,
    ReturnProperty = 5,
    TransferOwnership = 6,
    RepairObject = 7,
    DeliverMaterial = 8,
    SettleClaim = 9,
    RefuseClaim = 10,
    SubstituteOwned = 11
};

enum class QuestCategory : unsigned {
    PropertyDispute = 0,
    BusinessSupply = 1,
    RepairNeed = 2,
    Recovery = 3,
    Delivery = 4
};

enum class QuestStatus : unsigned {
    Active = 0,
    Completed = 1,
    SettledAlternate = 2,
    FailedFallback = 3,
    Cancelled = 4
};

struct OwnershipRecord {
    Id entityId{};
    Id currentOwner{};
    Id originalOwner{};
    Id homeLotAnchor{};
    DisputeState dispute{DisputeState::None};
    AcquireMethod acquired{AcquireMethod::Generated};
    bool operator==(const OwnershipRecord&) const = default;
};

struct NpcRelationship {
    Id npcId{};
    int trust{0};                  // Clamped to [-100, 100]
    int obligations{0};            // Positive = NPC owes player; negative = player owes NPC
    unsigned witnessedGrievances{};
    unsigned completedDeals{};
    bool operator==(const NpcRelationship&) const = default;
};

struct BusinessNeed {
    Id requesterId{};
    GoodCategory category{GoodCategory::None};
    Id preferredEntityId{};
    bool substituteAllowed{true};
    unsigned creditReward{2};
    unsigned provisionReward{1};
    bool fulfilled{false};
    Id fulfilledByEntity{};
    bool operator==(const BusinessNeed&) const = default;
};

struct SystemicQuest {
    Id questId{};
    QuestCategory category{QuestCategory::PropertyDispute};
    QuestStatus status{QuestStatus::Active};
    Id requesterId{};
    Id targetEntityId{};
    Id counterPartyId{};
    GoodCategory requiredCategory{GoodCategory::None};
    bool substituteAllowed{true};
    bool targetUnavailableFallback{false};
    unsigned creditReward{1};
    unsigned provisionReward{0};
    bool operator==(const SystemicQuest&) const = default;
};

struct SystemicActionContext {
    Id actorId{playerActorId};
    Id counterpartyId{};
    Id entityId{};
    GoodCategory entityCategory{GoodCategory::None};
    bool playerHolding{false};
    bool inVehicleCargo{false};
    bool nearCounterparty{false};
    bool entityUnavailable{false};
    unsigned playerCredits{0};
    unsigned playerProvisions{0};
    unsigned settlementCreditCost{2};
    unsigned saleCreditValue{1};
    Id ownedSubstituteId{};
    std::string claimantName;
    std::string counterpartyName;
};

struct SystemicActionOutcome {
    bool allowed{false};
    bool refusedByClaim{false};
    Id blockingClaimant{};
    int creditsDelta{0};
    int provisionsDelta{0};
    Id resolvedQuestId{};
    std::string reason;
    std::wstring hudFeedback;
};

GoodCategory goodCategoryOf(const Entity& e);
const char* goodCategoryName(GoodCategory category);
std::string actorDisplayName(Id actorId);
Id deterministicQuestId(unsigned seed, Id requesterId, Id targetOrCategory, QuestCategory category);

// Compact, deterministic fact graph and procedural quest/situation composer.
// Tracks real entity ownership, competing claims, NPC relationships, business needs,
// and dynamically composed situations without hardcoded completion counters.
class WorldFactGraph {
public:
    std::map<Id, OwnershipRecord> ownership;
    std::map<Id, NpcRelationship> relationships;
    std::map<Id, BusinessNeed> needs;
    std::map<Id, SystemicQuest> quests;

    bool empty() const {
        return ownership.empty() && relationships.empty() && needs.empty() && quests.empty();
    }
    bool operator==(const WorldFactGraph&) const = default;

    OwnershipRecord& registerOwnership(Id entityId, Id originalOwner, Id currentOwner = 0,
                                       Id homeLotAnchor = 0,
                                       AcquireMethod method = AcquireMethod::Generated);
    const OwnershipRecord* findOwnership(Id entityId) const;
    NpcRelationship& relationshipOf(Id npcId);
    const NpcRelationship* findRelationship(Id npcId) const;

    // Returns the claimant NPC ID blocking resale/transfer to prospectiveBuyer, or 0 if uncontested.
    Id activeClaimant(Id entityId, Id prospectiveBuyer = 0) const;
    bool hasOpenClaim(Id entityId) const;

    // Records taking a household/shop possession and composes a PropertyDispute situation.
    void recordTakenPossession(unsigned seed, Id entityId, Id originalOwner, Id homeLotAnchor = 0,
                               GoodCategory category = GoodCategory::ContainerStock);

    // Seeds or updates a procedural business need from world conditions.
    void seedBusinessNeed(Id requesterId, GoodCategory preferred, unsigned creditReward = 2,
                          unsigned provisionReward = 1, bool substituteAllowed = true,
                          Id preferredEntityId = 0);

    // Procedural Quest / Situation Composer driven by live world facts.
    Id composeQuestForDispute(unsigned seed, Id claimantId, Id entityId,
                              GoodCategory category = GoodCategory::ContainerStock);
    Id composeQuestForNeed(unsigned seed, Id requesterId, GoodCategory category,
                           Id preferredEntity = 0, bool substituteAllowed = true,
                           unsigned creditReward = 2, unsigned provisionReward = 0);

    // Re-evaluates active quests against live world state:
    // - Detects player-owned substitutes so acquisition is not mandatory.
    // - Activates fallback when a target entity was sold elsewhere or destroyed.
    void refreshQuests(const std::set<Id>& unavailableEntities = {});

    // Reusable systemic action preconditions and state transitions.
    SystemicActionOutcome evaluateAction(SystemicActionKind action, const SystemicActionContext& ctx) const;
    SystemicActionOutcome executeAction(SystemicActionKind action, const SystemicActionContext& ctx,
                                        unsigned seed = 42u);

    std::vector<SystemicActionKind> availableActions(const SystemicActionContext& ctx) const;
    std::string describeQuest(const SystemicQuest& q) const;
};

} // namespace cg
