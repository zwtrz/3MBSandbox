#include "world_facts.hpp"
#include "gameplay.hpp"
#include <algorithm>
#include <stdexcept>

namespace cg {
namespace {

std::wstring widenAscii(const std::string& s) {
    std::wstring out;
    out.reserve(s.size());
    for (char c : s) out.push_back(static_cast<wchar_t>(static_cast<unsigned char>(c)));
    return out;
}

int clampTrust(int v) {
    return std::clamp(v, -100, 100);
}

bool categoryMatches(GoodCategory required, GoodCategory offered) {
    if (required == GoodCategory::None || offered == GoodCategory::None) return false;
    if (required == offered) return true;
    if (required == GoodCategory::ContainerStock &&
        (offered == GoodCategory::Wood || offered == GoodCategory::Metal)) {
        return true;
    }
    return false;
}

} // namespace

GoodCategory goodCategoryOf(const Entity& e) {
    if (e.role != Role::Prop || e.mass <= 0.f || e.mass > 30.f || !e.id) return GoodCategory::None;
    if (e.material == Material::Wood) return GoodCategory::Wood;
    if (e.material == Material::Metal) return GoodCategory::Metal;
    if (e.material == Material::Glass) return GoodCategory::Glass;
    return GoodCategory::Fixture;
}

const char* goodCategoryName(GoodCategory category) {
    switch (category) {
    case GoodCategory::Wood: return "wood";
    case GoodCategory::Metal: return "metal";
    case GoodCategory::Glass: return "glass";
    case GoodCategory::ContainerStock: return "cabinet stock";
    case GoodCategory::Fixture: return "fixture";
    case GoodCategory::Provision: return "provision";
    case GoodCategory::VehiclePart: return "vehicle part";
    default: return "goods";
    }
}

std::string actorDisplayName(Id actorId) {
    if (!actorId) return "unowned";
    if (actorId == playerActorId) return "Player";
    if (actorId == Gameplay::clerkId) return "Yard clerk";
    if (actorId == Gameplay::blueCottageOwnerId) return "Mara";
    if (actorId == Gameplay::relayKeeperId) return "Relay keeper";
    return keeperName(actorId);
}

Id deterministicQuestId(unsigned seed, Id requesterId, Id targetOrCategory, QuestCategory category) {
    const unsigned a = recipe::draw(seed, requesterId ^ targetOrCategory, recipe::Quest,
                                    static_cast<unsigned>(category) * 2u);
    const unsigned b = recipe::draw(seed, targetOrCategory ^ (requesterId >> 7), recipe::Quest,
                                    static_cast<unsigned>(category) * 2u + 1u);
    Id qid = (static_cast<Id>(a) << 32) | static_cast<Id>(b);
    return qid ? qid : 1ull;
}

OwnershipRecord& WorldFactGraph::registerOwnership(Id entityId, Id originalOwner, Id currentOwner,
                                                   Id homeLotAnchor, AcquireMethod method) {
    auto it = ownership.find(entityId);
    if (it != ownership.end()) {
        if (!it->second.originalOwner && originalOwner) it->second.originalOwner = originalOwner;
        if (!it->second.homeLotAnchor && homeLotAnchor) it->second.homeLotAnchor = homeLotAnchor;
        return it->second;
    }
    if (ownership.size() >= worldFactOwnershipLimit) {
        throw std::length_error("Ownership capacity");
    }
    const Id effectiveOwner = currentOwner ? currentOwner : originalOwner;
    return ownership.emplace(entityId, OwnershipRecord{
        entityId, effectiveOwner, originalOwner, homeLotAnchor, DisputeState::None, method
    }).first->second;
}

const OwnershipRecord* WorldFactGraph::findOwnership(Id entityId) const {
    const auto it = ownership.find(entityId);
    return it == ownership.end() ? nullptr : &it->second;
}

NpcRelationship& WorldFactGraph::relationshipOf(Id npcId) {
    auto it = relationships.find(npcId);
    if (it != relationships.end()) return it->second;
    if (relationships.size() >= worldFactRelationshipLimit) {
        throw std::length_error("Relationship capacity");
    }
    return relationships.emplace(npcId, NpcRelationship{npcId, 0, 0, 0, 0}).first->second;
}

const NpcRelationship* WorldFactGraph::findRelationship(Id npcId) const {
    const auto it = relationships.find(npcId);
    return it == relationships.end() ? nullptr : &it->second;
}

Id WorldFactGraph::activeClaimant(Id entityId, Id prospectiveBuyer) const {
    const auto* rec = findOwnership(entityId);
    if (!rec) return 0;
    if ((rec->dispute == DisputeState::OpenClaim || rec->dispute == DisputeState::Declined) &&
        rec->originalOwner && rec->originalOwner != prospectiveBuyer) {
        return rec->originalOwner;
    }
    if (rec->currentOwner && rec->currentOwner != playerActorId &&
        rec->currentOwner != prospectiveBuyer) {
        return rec->currentOwner;
    }
    return 0;
}

bool WorldFactGraph::hasOpenClaim(Id entityId) const {
    const auto* rec = findOwnership(entityId);
    return rec && (rec->dispute == DisputeState::OpenClaim || rec->dispute == DisputeState::Declined);
}

void WorldFactGraph::recordTakenPossession(unsigned seed, Id entityId, Id originalOwner,
                                           Id homeLotAnchor, GoodCategory category) {
    if (!entityId || !originalOwner) return;
    if ((!ownership.contains(entityId)&&ownership.size()>=worldFactOwnershipLimit)||
        (!relationships.contains(originalOwner)&&relationships.size()>=worldFactRelationshipLimit)) return;
    auto& rec = registerOwnership(entityId, originalOwner, originalOwner, homeLotAnchor, AcquireMethod::Generated);
    // Do not re-open a claim if the player already settled or legitimately bought/bartered the item.
    if (rec.dispute == DisputeState::Settled ||
        (rec.currentOwner == playerActorId &&
         (rec.acquired == AcquireMethod::Purchased || rec.acquired == AcquireMethod::Bartered ||
          rec.acquired == AcquireMethod::Gifted))) {
        return;
    }
    const bool newlyDisputed = rec.dispute != DisputeState::OpenClaim;
    rec.currentOwner = playerActorId;
    rec.acquired = AcquireMethod::Taken;
    rec.dispute = DisputeState::OpenClaim;
    if (newlyDisputed) {
        auto& rel = relationshipOf(originalOwner);
        rel.trust = clampTrust(rel.trust - 5);
        ++rel.witnessedGrievances;
        rel.obligations = std::max(-100, rel.obligations - 1);
    }
    composeQuestForDispute(seed, originalOwner, entityId, category);
}

void WorldFactGraph::seedBusinessNeed(Id requesterId, GoodCategory preferred, unsigned creditReward,
                                      unsigned provisionReward, bool substituteAllowed,
                                      Id preferredEntityId) {
    if (!requesterId || preferred == GoodCategory::None) return;
    if (!needs.contains(requesterId) && needs.size() >= worldFactNeedLimit) return;
    auto& need = needs[requesterId];
    if (need.fulfilled) return;
    need.requesterId = requesterId;
    need.category = preferred;
    need.preferredEntityId = preferredEntityId;
    need.substituteAllowed = substituteAllowed;
    need.creditReward = creditReward;
    need.provisionReward = provisionReward;
}

Id WorldFactGraph::composeQuestForDispute(unsigned seed, Id claimantId, Id entityId, GoodCategory category) {
    if (!claimantId || !entityId) return 0;
    const Id qid = deterministicQuestId(seed, claimantId, entityId, QuestCategory::PropertyDispute);
    auto it = quests.find(qid);
    if (it != quests.end()) {
        if (it->second.status != QuestStatus::Active) it->second.status = QuestStatus::Active;
        return qid;
    }
    if (quests.size() >= worldFactQuestLimit) return 0;
    quests.emplace(qid, SystemicQuest{
        qid, QuestCategory::PropertyDispute, QuestStatus::Active,
        claimantId, entityId, 0, category, true, false, 1u, 0u
    });
    return qid;
}

Id WorldFactGraph::composeQuestForNeed(unsigned seed, Id requesterId, GoodCategory category,
                                       Id preferredEntity, bool substituteAllowed,
                                       unsigned creditReward, unsigned provisionReward) {
    if (!requesterId || category == GoodCategory::None) return 0;
    const Id key = preferredEntity ? preferredEntity : static_cast<Id>(category);
    const Id qid = deterministicQuestId(seed, requesterId, key, QuestCategory::BusinessSupply);
    if (quests.contains(qid) || quests.size() >= worldFactQuestLimit) return qid;
    quests.emplace(qid, SystemicQuest{
        qid, QuestCategory::BusinessSupply, QuestStatus::Active,
        requesterId, preferredEntity, 0, category, substituteAllowed, false,
        creditReward, provisionReward
    });
    return qid;
}

void WorldFactGraph::refreshQuests(const std::set<Id>& unavailableEntities) {
    for (auto& [qid, q] : quests) {
        if (q.status != QuestStatus::Active) continue;
        if (!q.targetEntityId) continue;
        const auto* rec = findOwnership(q.targetEntityId);
        const bool soldElsewhere = rec && rec->currentOwner &&
                                   rec->currentOwner != playerActorId &&
                                   rec->currentOwner != q.requesterId;
        const bool gone = unavailableEntities.contains(q.targetEntityId);
        if (soldElsewhere || gone) {
            q.targetUnavailableFallback = true;
            if (soldElsewhere) q.counterPartyId = rec->currentOwner;
            if (!q.substituteAllowed) {
                q.status = QuestStatus::FailedFallback;
            }
        }
    }
}

SystemicActionOutcome WorldFactGraph::evaluateAction(SystemicActionKind action,
                                                     const SystemicActionContext& ctx) const {
    SystemicActionOutcome out{};
    const Id item=action==SystemicActionKind::SubstituteOwned?ctx.ownedSubstituteId:ctx.entityId;
    const auto* previous=findOwnership(item);
    const bool dispute=action==SystemicActionKind::SettleClaim||action==SystemicActionKind::ReturnProperty||
                       action==SystemicActionKind::RefuseClaim;
    const Id party=dispute&&previous?previous->originalOwner:ctx.counterpartyId;
    if ((item&&!previous&&ownership.size()>=worldFactOwnershipLimit)||
        (party&&!relationships.contains(party)&&relationships.size()>=worldFactRelationshipLimit)) {
        out.reason="records_full";
        out.hudFeedback=L"No room for another property record.";
        return out;
    }
    const auto claimantLabel = [&](Id claimant) -> std::string {
        if (!ctx.claimantName.empty()) return ctx.claimantName;
        return actorDisplayName(claimant);
    };

    switch (action) {
    case SystemicActionKind::Obtain:
        if (!ctx.entityId) {
            out.reason = "no_entity";
            out.hudFeedback = L"No target object to obtain.";
            return out;
        }
        out.allowed = true;
        out.reason = "ok";
        return out;

    case SystemicActionKind::TransportCargo:
        if (!ctx.entityId || (!ctx.playerHolding && !ctx.inVehicleCargo)) {
            out.reason = "not_carried";
            out.hudFeedback = L"Carry or load the item onto a vehicle first.";
            return out;
        }
        out.allowed = true;
        out.reason = "ok";
        return out;

    case SystemicActionKind::Sell:
    case SystemicActionKind::Barter:
    case SystemicActionKind::TransferOwnership: {
        if (!ctx.entityId || !ctx.counterpartyId) {
            out.reason = "missing_party";
            out.hudFeedback = L"Bring a valid item to a buyer.";
            return out;
        }
        if (!ctx.playerHolding || !ctx.nearCounterparty) {
            out.reason = "out_of_reach";
            out.hudFeedback = L"Bring it closer in your hands.";
            return out;
        }
        if (const Id claimant = activeClaimant(ctx.entityId, ctx.counterpartyId)) {
            const auto* rec = findOwnership(ctx.entityId);
            out.allowed = false;
            out.refusedByClaim = true;
            out.blockingClaimant = claimant;
            const std::string who = claimantLabel(claimant);
            if (rec && (rec->dispute == DisputeState::OpenClaim || rec->dispute == DisputeState::Declined)) {
                out.reason = "open_ownership_claim";
                out.hudFeedback = L"Refused: open claim by " + widenAscii(who) +
                                  L". Settle the claim first.";
            } else {
                out.reason = "already_owned_by_other";
                out.hudFeedback = L"Refused: already owned by " + widenAscii(who) + L".";
            }
            return out;
        }
        if (const auto* rec = findOwnership(ctx.entityId);
            rec && rec->currentOwner == ctx.counterpartyId && rec->dispute == DisputeState::None) {
            out.allowed = false;
            out.reason = "already_owned_by_buyer";
            out.hudFeedback = L"Already bought by this buyer.";
            return out;
        }
        out.allowed = true;
        out.reason = "ok";
        if (action == SystemicActionKind::Sell) {
            out.creditsDelta = static_cast<int>(std::max(1u, ctx.saleCreditValue));
            out.hudFeedback = L"Sold for " + std::to_wstring(out.creditsDelta) + L" credits.";
        } else if (action == SystemicActionKind::Barter) {
            out.provisionsDelta = 1;
            out.hudFeedback = L"Traded for one provision.";
        } else {
            out.hudFeedback = L"Ownership transferred.";
        }
        return out;
    }

    case SystemicActionKind::SettleClaim: {
        const auto* rec = findOwnership(ctx.entityId);
        if (!rec || (rec->dispute != DisputeState::OpenClaim && rec->dispute != DisputeState::Declined)) {
            out.reason = "no_open_claim";
            out.hudFeedback = L"No open ownership claim on this item.";
            return out;
        }
        if (ctx.playerProvisions >= 1) {
            out.allowed = true;
            out.provisionsDelta = -1;
            out.reason = "settle_with_provision";
            out.hudFeedback = L"Claim settled for 1 provision. Ownership cleared.";
            return out;
        }
        const unsigned fee = std::max(1u, ctx.settlementCreditCost);
        if (ctx.playerCredits >= fee) {
            out.allowed = true;
            out.creditsDelta = -static_cast<int>(fee);
            out.reason = "settle_with_credits";
            out.hudFeedback = L"Claim settled for " + std::to_wstring(fee) +
                              L" credits. Ownership cleared.";
            return out;
        }
        if (ctx.ownedSubstituteId && ctx.ownedSubstituteId != ctx.entityId &&
            !hasOpenClaim(ctx.ownedSubstituteId)) {
            out.allowed = true;
            out.reason = "settle_with_substitute";
            out.hudFeedback = L"Claim settled with owned substitute. Ownership cleared.";
            return out;
        }
        out.reason = "insufficient_settlement_means";
        out.hudFeedback = L"Need 1 provision or " + std::to_wstring(fee) +
                          L" credits to settle the claim.";
        return out;
    }

    case SystemicActionKind::ReturnProperty: {
        const auto* rec = findOwnership(ctx.entityId);
        if (!rec || !rec->originalOwner || !hasOpenClaim(ctx.entityId)) {
            out.reason = "no_owner";
            out.hudFeedback = L"No original owner recorded.";
            return out;
        }
        if (ctx.counterpartyId && ctx.counterpartyId != rec->originalOwner) {
            out.reason = "wrong_owner";
            out.hudFeedback = L"Return this item to its original owner.";
            return out;
        }
        if (!ctx.nearCounterparty) {
            out.reason = "out_of_reach";
            out.hudFeedback = L"Bring the item to its owner.";
            return out;
        }
        out.allowed = true;
        out.creditsDelta = 1;
        out.reason = "returned_property";
        out.hudFeedback = L"Property returned. Earned 1 credit.";
        return out;
    }

    case SystemicActionKind::RefuseClaim: {
        const auto* rec = findOwnership(ctx.entityId);
        if (!rec || rec->dispute != DisputeState::OpenClaim) {
            out.reason = "no_open_claim";
            out.hudFeedback = L"No open claim to refuse.";
            return out;
        }
        out.allowed = true;
        out.reason = "claim_declined";
        out.hudFeedback = L"Claim refused. Honest buyers will still recognize the dispute.";
        return out;
    }

    case SystemicActionKind::SubstituteOwned: {
        if (!ctx.ownedSubstituteId || !ctx.counterpartyId) {
            out.reason = "no_substitute";
            out.hudFeedback = L"No eligible owned substitute available.";
            return out;
        }
        if (hasOpenClaim(ctx.ownedSubstituteId)) {
            out.reason = "substitute_claimed";
            out.hudFeedback = L"That substitute also has an open claim.";
            return out;
        }
        const auto need = needs.find(ctx.counterpartyId);
        const auto* replacement=findOwnership(ctx.ownedSubstituteId);
        if (!replacement||replacement->currentOwner!=playerActorId||!ctx.nearCounterparty||
            need==needs.end()||need->second.fulfilled||!need->second.substituteAllowed||
            !categoryMatches(need->second.category,ctx.entityCategory)) {
            out.reason = "substitute_disallowed";
            out.hudFeedback = L"This buyer requires the original item.";
            return out;
        }
        out.allowed = true;
        out.creditsDelta = need != needs.end() ? static_cast<int>(need->second.creditReward)
                                               : static_cast<int>(std::max(1u, ctx.saleCreditValue));
        out.reason = "substitute_accepted";
        out.hudFeedback = L"Accepted owned substitute. No extra acquisition needed.";
        return out;
    }

    case SystemicActionKind::Buy: {
        const unsigned cost = std::max(1u, ctx.settlementCreditCost);
        if (ctx.playerCredits < cost) {
            out.reason = "insufficient_credits";
            out.hudFeedback = L"Insufficient credits.";
            return out;
        }
        out.allowed = true;
        out.creditsDelta = -static_cast<int>(cost);
        out.reason = "purchased";
        out.hudFeedback = L"Purchased item cleanly.";
        return out;
    }

    case SystemicActionKind::RepairObject:
    case SystemicActionKind::DeliverMaterial: {
        if (!ctx.entityId) {
            out.reason = "no_target";
            out.hudFeedback = L"No valid target entity.";
            return out;
        }
        if (ctx.entityUnavailable) {
            out.reason = "target_unavailable";
            out.hudFeedback = L"Target unavailable; use fallback settlement.";
            return out;
        }
        out.allowed = true;
        out.creditsDelta = static_cast<int>(ctx.saleCreditValue);
        out.reason = action == SystemicActionKind::RepairObject ? "repaired" : "delivered";
        out.hudFeedback = action == SystemicActionKind::RepairObject ? L"Repair completed." : L"Material delivered.";
        return out;
    }
    }
    return out;
}

SystemicActionOutcome WorldFactGraph::executeAction(SystemicActionKind action,
                                                    const SystemicActionContext& ctx,
                                                    unsigned seed) {
    auto out = evaluateAction(action, ctx);
    if (!out.allowed) return out;

    auto resolveDisputeQuests = [&](Id entityId, QuestStatus status) {
        for (auto& [qid, q] : quests) {
            if (q.status == QuestStatus::Active && q.targetEntityId == entityId) {
                q.status = status;
                out.resolvedQuestId = qid;
            }
        }
    };

    switch (action) {
    case SystemicActionKind::Sell:
    case SystemicActionKind::Barter:
    case SystemicActionKind::TransferOwnership: {
        auto& rec = registerOwnership(ctx.entityId, ctx.counterpartyId, ctx.counterpartyId);
        rec.currentOwner = ctx.counterpartyId;
        rec.dispute = DisputeState::None;
        rec.acquired = action == SystemicActionKind::Sell ? AcquireMethod::Purchased
                     : action == SystemicActionKind::Barter ? AcquireMethod::Bartered
                     : AcquireMethod::Recovered;
        auto& rel = relationshipOf(ctx.counterpartyId);
        rel.trust = clampTrust(rel.trust + 8);
        ++rel.completedDeals;
        if (auto need = needs.find(ctx.counterpartyId); need != needs.end() && !need->second.fulfilled) {
            if (need->second.substituteAllowed || categoryMatches(need->second.category, ctx.entityCategory) ||
                need->second.preferredEntityId == ctx.entityId) {
                need->second.fulfilled = true;
                need->second.fulfilledByEntity = ctx.entityId;
            }
        }
        for (auto& [qid, q] : quests) {
            if (q.status == QuestStatus::Active && q.category == QuestCategory::BusinessSupply &&
                q.requesterId == ctx.counterpartyId &&
                (q.targetEntityId == ctx.entityId ||
                 (q.substituteAllowed && categoryMatches(q.requiredCategory, ctx.entityCategory)))) {
                q.status = QuestStatus::Completed;
                out.resolvedQuestId = qid;
            }
        }
        break;
    }

    case SystemicActionKind::SettleClaim: {
        auto& rec = ownership.at(ctx.entityId);
        const Id orig = rec.originalOwner;
        rec.dispute = DisputeState::Settled;
        rec.currentOwner = playerActorId;
        rec.acquired = out.provisionsDelta < 0 ? AcquireMethod::Bartered : AcquireMethod::Purchased;
        if (orig) {
            auto& rel = relationshipOf(orig);
            rel.trust = clampTrust(rel.trust + 10);
            rel.obligations = std::min(100, rel.obligations + 1);
            ++rel.completedDeals;
        }
        resolveDisputeQuests(ctx.entityId, QuestStatus::SettledAlternate);
        break;
    }

    case SystemicActionKind::ReturnProperty: {
        auto& rec = ownership.at(ctx.entityId);
        const Id orig = rec.originalOwner;
        rec.dispute = DisputeState::Returned;
        rec.currentOwner = orig;
        rec.acquired = AcquireMethod::Recovered;
        if (orig) {
            auto& rel = relationshipOf(orig);
            rel.trust = clampTrust(rel.trust + 15);
            rel.obligations = std::min(100, rel.obligations + 1);
            ++rel.completedDeals;
        }
        resolveDisputeQuests(ctx.entityId, QuestStatus::Completed);
        break;
    }

    case SystemicActionKind::RefuseClaim: {
        auto& rec = ownership.at(ctx.entityId);
        rec.dispute = DisputeState::Declined;
        if (rec.originalOwner) {
            auto& rel = relationshipOf(rec.originalOwner);
            rel.trust = clampTrust(rel.trust - 15);
            ++rel.witnessedGrievances;
        }
        resolveDisputeQuests(ctx.entityId, QuestStatus::Cancelled);
        break;
    }

    case SystemicActionKind::SubstituteOwned: {
        auto& rec = registerOwnership(ctx.ownedSubstituteId, playerActorId, ctx.counterpartyId);
        rec.currentOwner = ctx.counterpartyId;
        rec.dispute = DisputeState::None;
        rec.acquired = AcquireMethod::Bartered;
        auto& rel = relationshipOf(ctx.counterpartyId);
        rel.trust = clampTrust(rel.trust + 6);
        ++rel.completedDeals;
        if (auto need = needs.find(ctx.counterpartyId); need != needs.end() && !need->second.fulfilled) {
            need->second.fulfilled = true;
            need->second.fulfilledByEntity = ctx.ownedSubstituteId;
        }
        for (auto& [qid, q] : quests) {
            if (q.status == QuestStatus::Active && q.requesterId == ctx.counterpartyId && q.substituteAllowed) {
                q.status = QuestStatus::SettledAlternate;
                out.resolvedQuestId = qid;
            }
        }
        break;
    }

    case SystemicActionKind::Buy: {
        auto& rec = registerOwnership(ctx.entityId, ctx.counterpartyId, playerActorId, 0, AcquireMethod::Purchased);
        rec.currentOwner = playerActorId;
        rec.dispute = DisputeState::None;
        rec.acquired = AcquireMethod::Purchased;
        if (ctx.counterpartyId) {
            auto& rel = relationshipOf(ctx.counterpartyId);
            rel.trust = clampTrust(rel.trust + 5);
            ++rel.completedDeals;
        }
        break;
    }

    case SystemicActionKind::Obtain:
        if (ctx.counterpartyId && ctx.counterpartyId != playerActorId) {
            recordTakenPossession(seed, ctx.entityId, ctx.counterpartyId, 0, ctx.entityCategory);
        }
        break;

    case SystemicActionKind::TransportCargo:
    case SystemicActionKind::RepairObject:
    case SystemicActionKind::DeliverMaterial:
        if (ctx.counterpartyId) {
            auto& rel = relationshipOf(ctx.counterpartyId);
            rel.trust = clampTrust(rel.trust + 6);
            ++rel.completedDeals;
        }
        resolveDisputeQuests(ctx.entityId, QuestStatus::Completed);
        break;
    }
    return out;
}

std::vector<SystemicActionKind> WorldFactGraph::availableActions(const SystemicActionContext& ctx) const {
    std::vector<SystemicActionKind> result;
    constexpr SystemicActionKind all[]{
        SystemicActionKind::ReturnProperty,
        SystemicActionKind::SettleClaim,
        SystemicActionKind::Sell,
        SystemicActionKind::Barter,
        SystemicActionKind::SubstituteOwned,
        SystemicActionKind::RefuseClaim,
        SystemicActionKind::DeliverMaterial,
        SystemicActionKind::RepairObject
    };
    for (auto kind : all) {
        if (evaluateAction(kind, ctx).allowed) result.push_back(kind);
    }
    return result;
}

std::string WorldFactGraph::describeQuest(const SystemicQuest& q) const {
    const std::string who = actorDisplayName(q.requesterId);
    if (q.category == QuestCategory::PropertyDispute) {
        if (q.targetUnavailableFallback) {
            return who + ": original item moved/sold - settle with provision or 2 credits";
        }
        return who + ": open claim on " + std::string(goodCategoryName(q.requiredCategory)) +
               " (return or settle)";
    }
    if (q.category == QuestCategory::BusinessSupply) {
        return who + ": needs " + std::string(goodCategoryName(q.requiredCategory)) +
               (q.substituteAllowed ? " (any valid match)" : "");
    }
    return who + ": open situation";
}

} // namespace cg
