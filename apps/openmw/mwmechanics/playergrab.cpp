#include "playergrab.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

#include <components/esm3/loadweap.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwrender/camera.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/inventorystore.hpp"

#include "actors.hpp"
#include "actorutil.hpp"
#include "aicombat.hpp"
#include "character.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "npcstats.hpp"
#include "weapontype.hpp"

namespace MWMechanics
{
    namespace
    {
        using Phase = CreatureStats::GrabPhase;
        using namespace MWPhysics;
        constexpr int surfaces = Layers::WORLD | Layers::HEIGHTMAP | Layers::DOOR;
        constexpr int obstacles = surfaces | Layers::ACTOR;
        constexpr std::string_view grabGroup = "brutal_npc_grab";
        constexpr std::string_view heldGroup = "brutal_player_held";

        osg::Vec3f forward(float yaw)
        {
            return { std::sin(yaw), std::cos(yaw), 0.f };
        }

        float yawOf(const osg::Vec3f& v)
        {
            return std::atan2(v.x(), v.y());
        }

        float angle(float radians)
        {
            return std::remainder(radians, 2.f * osg::PIf);
        }

        osg::Vec3f up(float amount)
        {
            return { 0.f, 0.f, amount };
        }

        bool ready(const MWWorld::Ptr& ptr, const CharacterController& ctrl)
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            return ptr.isInCell() && ptr.getRefData().isEnabled() && ptr.getRefData().getBaseNode()
                && (!ptr.getClass().isNpc() || !ptr.getClass().getNpcStats(ptr).isWerewolf())
                && !stats.isDead() && !stats.isParalyzed()
                && !stats.getKnockedDown() && (stats.isHeldByNpc() || !ctrl.isKnockedDown()) && !ctrl.isKnockedOut()
                && !stats.wasTeleported() && !stats.mWristWound.active() && !stats.mBrutalClinchActive && !ctrl.isScriptedAnimPlaying()
                && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty() && !stats.mBrutalBackstabVictim
                && !stats.mBrutalGroundFinisherVictim && !stats.mBrutalAdrenalineFinisherVictim
                && !stats.mBrutalBackstabPhase && !stats.mBrutalAdrenalineFinisherKind && !stats.mBrutalSlidePhase;
        }

        bool hasGrabRig(const MWWorld::Ptr& actor, const CharacterController& ctrl)
        {
            return actor.getClass().isNpc() || ctrl.canCreatureSpecialGrab();
        }

        bool meleeHandFree(const MWWorld::Ptr& actor)
        {
            if (!actor.getClass().hasInventoryStore(actor))
                return true;
            auto& inv = actor.getClass().getInventoryStore(actor);
            const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            // A two-handed weapon rests in the right hand during the reach.
            // A shield stored behind it in the inventory is not drawn.
            if (right != inv.end())
            {
                if (right->getType() != ESM::Weapon::sRecordId)
                    return false;
                const auto* weapon = getWeaponType(right->get<ESM::Weapon>()->mBase->mData.mType);
                if (weapon->mWeaponClass != ESM::WeaponType::Melee)
                    return false;
                if (weapon->mFlags & ESM::WeaponType::TwoHanded)
                    return true;
            }
            return inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft) == inv.end();
        }

        bool canGrab(const MWWorld::Ptr& attacker, const MWWorld::Ptr& player, const CharacterController& ctrl,
            double now, bool counterGrab = false, bool forced = false)
        {
            const auto& stats = attacker.getClass().getCreatureStats(attacker);
            const auto& ai = stats.getAiSequence();
            MWWorld::Ptr target;
            const bool validDraw = forced || stats.getDrawState() == DrawState::Weapon
                || (counterGrab && stats.getDrawState() == DrawState::Nothing);
            const float strength = stats.getAttribute(ESM::Attribute::Strength).getModified();
            const bool ableGrab = forced ? true
                : counterGrab            ? (strength >= BrutalGrab::MinimumStrength && stats.getFatigue().getCurrent() > 0.f)
                                         : BrutalGrab::able(strength, stats.getFatigue().getCurrent(), stats.getFatigue().getBase());
            if ((!forced && (!ai.getCombatTarget(target) || target != player)) || ai.isFleeing() || ai.isBrutalFleeing()
                || !validDraw || (!forced && (stats.getHitRecovery() || ctrl.isRecovery()))
                || !ready(attacker, ctrl) || stats.mBrutalPickupPhase || (!forced && stats.mBrutalGuardBrokenUntil > now)
                || !ableGrab || !meleeHandFree(attacker))
                return false;
            const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(attacker);
            // Mercy can switch between native and scripted combat mid-grab.
            // Only a cooperating AI in its fighting state may take this path.
            // A counter-grab already owns full-body lock>=3, which pauses Mercy cleanly.
            if (!controls || forced)
                return true;
            if (!counterGrab && (controls->mBrutalExternalAiBlockNative || controls->mBrutalExternalAiSuppress))
                return false;
            return controls->mBrutalExternalAiManaged ? true : !controls->mDisableAI;
        }

        bool canContinueGrab(const MWWorld::Ptr& attacker, const CharacterController& ctrl, bool holding,
            bool counterGrab, bool forced)
        {
            auto world = MWBase::Environment::get().getWorld();
            const auto& stats = attacker.getClass().getCreatureStats(attacker);
            const bool relaxed = counterGrab || forced;
            if (!ready(attacker, ctrl) || stats.mBrutalPickupPhase
                || world->isFlying(attacker) || world->isSwimming(attacker)
                || (!holding && !meleeHandFree(attacker)))
                return false;
            // Once a grab animation has started, minor flinches, fatigue dips,
            // flee thresholds, or external AI ticks must not snap it off mid-motion.
            // Keep explicit hit-recovery cancellation during an unforced lift, and let a
            // real staggering blow interrupt an incoming counter-grab before hand contact.
            if (!forced && !holding && counterGrab && (stats.getHitRecovery() || ctrl.isRecovery()))
                return false;
            if (holding && !relaxed && stats.getHitRecovery())
                return false;
            return true;
        }

        // All tests below use the same Jolt geometry as the living ragdoll.
        // Query full trajectories only when the low-health exhaustion gate opens.
        struct ThrowSpace
        {
            const RayCastingInterface& rays;
            const MWWorld::Ptr& player;
            std::array<MWWorld::ConstPtr, 2> participants;
            osg::Vec3f base;
            float radius;
            float halfHeight;
            float arm;

            bool clear(const osg::Vec3f& from, const osg::Vec3f& to, float size, bool ignoreActors = false) const
            {
                const int mask = ignoreActors ? surfaces : obstacles;
                return !rays.castSphere(from, to, size, mask, 0xff, participants).mHit;
            }

            bool canLift(float yaw, bool ignoreActors = false) const
            {
                const auto start = player.getRefData().getPosition().asVec3();
                const auto hold = base + forward(yaw) * arm;
                return clear(start + up(halfHeight), hold + up(halfHeight * 1.4f), radius, ignoreActors)
                    && clear(start + up(halfHeight * 1.8f), hold + up(halfHeight * 2.35f), radius * .75f, ignoreActors);
            }

            bool canTurn(float yaw, float turn, bool ignoreActors = false) const
            {
                const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(turn) / .4f)));
                auto pos = base + forward(yaw) * arm;
                for (int i = 1; i <= steps; ++i)
                {
                    const auto next = base + forward(yaw + turn * i / steps) * arm;
                    for (float height : { .6f, 1.4f, 2.15f })
                        if (!clear(pos + up(halfHeight * height), next + up(halfHeight * height), radius, ignoreActors))
                            return false;
                    pos = next;
                }
                return true;
            }

            bool flightClear(const osg::Vec3f& start, const osg::Vec3f& direction, float speed) const
            {
                // A hip trajectory alone can just clear a bridge railing,
                // leaving both legs on its other side. Check below-hip clearance
                // on the rising part of the arc without letting gentle hillside
                // slopes reject every throw direction at ankle height.
                for (float offset : { -.25f, 0.f, .65f })
                {
                    auto prev = start + up(offset * halfHeight);
                    const int steps = offset < 0.f ? 2 : 5;
                    for (int i = 1; i <= steps; ++i)
                    {
                        const float time = BrutalGrab::FlightTime * i / 5.f;
                        const auto next = start + direction * (speed * time)
                            + up(offset * halfHeight + BrutalGrab::flightHeight(time));
                        if (!clear(prev, next, radius))
                            return false;
                        prev = next;
                    }
                }
                return true;
            }

            float launchSpeed(const osg::Vec3f& start, const osg::Vec3f& direction, bool planning) const
            {
                for (float speed : { BrutalGrab::Speed, BrutalGrab::ShortSpeed })
                {
                    // The hand releases the pelvis off centre. Leave shoulder
                    // room past bystanders while planning. At release the
                    // actual pelvis and the arc sweeps replace this estimate.
                    if (planning
                        && rays
                            .castSphere(start, start + direction * (speed * BrutalGrab::FlightTime), 1.65f * radius,
                                Layers::ACTOR, 0xff, participants)
                            .mHit)
                        continue;
                    if (flightClear(start, direction, speed))
                        return speed;
                }
                return 0.f;
            }

            float depth(const osg::Vec3f& direction, float reach) const
            {
                float drop = std::numeric_limits<float>::max();
                const osg::Vec3f side(-direction.y(), direction.x(), 0.f);
                for (float width : { 0.f, -.7f, .7f })
                {
                    const auto origin = base + side * (radius * width);
                    const auto floor = [&](float distance, float z) -> std::optional<float> {
                        // Start above the original floor even after a drop so
                        // that a narrow trench with a far bank is not a cliff.
                        const auto p = origin + direction * distance;
                        const auto hit
                            = rays.castRay(p + up(.65f * halfHeight), p - up(4096.f), surfaces | Layers::WATER);
                        if (!hit.mHit)
                            return std::nullopt;
                        // The bevel on the lip is not a new walkable tread.
                        return hit.mHitNormal.z() < .5f ? z : hit.mHitPos.z() - base.z();
                    };
                    drop = std::min(drop, BrutalGrab::dropAlong(arm + reach, halfHeight, floor));
                    if (drop == 0.f)
                        break;
                }
                return drop;
            }

            std::optional<float> chooseTurn(float yaw) const
            {
                if (!canLift(yaw))
                    return std::nullopt;
                float best = -std::numeric_limits<float>::max();
                std::optional<float> result;
                for (int i = -8; i <= 8; ++i)
                {
                    const float turn = i * (osg::PIf / 8.f);
                    const auto dir = forward(yaw + turn);
                    const auto start = base + dir * arm + up(1.25f * halfHeight);
                    if (!canTurn(yaw, turn))
                        continue;
                    const float reach = launchSpeed(start, dir, true) * BrutalGrab::FlightTime;
                    if (reach <= 0.f)
                        continue;
                    const float drop = depth(dir, reach);
                    // Real drops outrank open floor. Prefer a short pivot and
                    // enough space to land, even with no ledge in reach.
                    const float score
                        = (drop > 0.f ? 300.f + std::min(500.f, drop) : 0.f) + reach - 24.f * std::abs(turn);
                    if (score > best)
                    {
                        best = score;
                        result = turn;
                    }
                }
                return result;
            }
        };

        struct GrabPlan
        {
            float turn = 0.f;
            float contact = 0.f;
            float release = 0.f;
        };

        std::optional<GrabPlan> planGrabReach(
            const MWRender::Animation& animation, const ThrowSpace& space, float yaw)
        {
            const float start = animation.getTextKeyTime("brutal_npc_grab: start");
            const float contact = animation.getTextKeyTime("brutal_npc_grab: grab contact") - start;
            const float release = animation.getTextKeyTime("brutal_npc_grab: grab release") - start;
            const auto turn = space.chooseTurn(yaw);
            if (!turn || start < 0.f || contact <= 0.f || release <= contact + .55f)
                return std::nullopt;
            return GrabPlan{ *turn, contact, release };
        }
    }

    bool Actors::validGrabActor(const MWWorld::Ptr& ptr) const
    {
        if (ptr.isEmpty() || ptr.getRefData().getCustomData() == nullptr)
            return false;
        const auto it = mIndex.find(ptr.mRef);
        return it != mIndex.end() && !it->second->isInvalid();
    }

    Actor* Actors::findValidGrabActor(const MWWorld::Ptr& ptr)
    {
        if (ptr.isEmpty() || ptr.getRefData().getCustomData() == nullptr)
            return nullptr;
        const auto it = mIndex.find(ptr.mRef);
        return (it != mIndex.end() && !it->second->isInvalid()) ? &*it->second : nullptr;
    }

    void Actors::beginPlayerGrabReach(const MWWorld::Ptr& player, const MWWorld::Ptr& npc, CharacterController& ctrl,
        const osg::Vec3f& attackerStart, float yaw, float turn, float contact, float release, double now,
        float speed, float stepDistance, float stepSpeed, bool counterGrab, bool forced, float startPoint)
    {
        auto& g = mPlayerGrab.emplace();
        g.player = player;
        g.attacker = npc;
        g.attackerStart = attackerStart;
        g.approachYaw = yaw;
        g.turn = turn;
        g.contact = contact;
        g.release = release;
        g.elapsed = 0.f;
        g.stepDistance = stepDistance;
        g.stepSpeed = stepSpeed;
        g.holding = false;
        g.counterGrab = counterGrab;
        g.forced = forced;

        player.getClass().getCreatureStats(player).mBrutalStamina.mGrabAttempted = true;
        mNextGrabCheck = now + BrutalGrab::Cooldown;
        npc.getClass().getCreatureStats(npc).mBrutalGrab = Phase::Reach;
        ctrl.playPairedAnimation(grabGroup, speed, startPoint);
    }

    void Actors::updatePlayerGrab(float duration)
    {
        const auto& game = Settings::game();
        auto world = MWBase::Environment::get().getWorld();
        const double now = world->getTimeManager()->getSimulationTime();
        if (!mPlayerGrab && (now < mNextGrabCheck || !game.mBrutalEnabled))
            return;

        const auto player = getPlayer();
        Actor* playerActor = findValidGrabActor(player);
        if (!game.mBrutalEnabled || !game.mBrutalRagdoll || !game.mDarkMessiahNpcCombat
            || game.mBrutalClassicNpcAnimations || !game.mUseAdditionalAnimSources || !playerActor
            || mSwordClinch || world->getGodModeState()
            || !MWBase::Environment::get().getMechanicsManager()->isAIActive())
        {
            finishPlayerGrab();
            return;
        }
        auto& stats = player.getClass().getCreatureStats(player);
        auto& pc = playerActor->getCharacterController();
        const auto& health = stats.getHealth();
        const bool held = mPlayerGrab && mPlayerGrab->holding;
        const bool reaching = mPlayerGrab && !held && validGrabActor(mPlayerGrab->attacker)
            && mPlayerGrab->attacker.getClass().getCreatureStats(mPlayerGrab->attacker).mBrutalGrab == Phase::Reach;
        const bool counterGrab = mPlayerGrab && (mPlayerGrab->counterGrab || mPlayerGrab->forced);
        if ((!held && !counterGrab
                && !BrutalGrab::vulnerable(isBrutalMeleeExhausted(player), health.getCurrent(), health.getModified()))
            || (!mPlayerGrab && stats.mBrutalStamina.mGrabAttempted) || !ready(player, pc) || world->isFlying(player)
            || world->isSwimming(player) || (!held && !reaching && !world->isOnGround(player)))
        {
            finishPlayerGrab();
            return;
        }

        auto* body = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(player));
        if (!body || body->isRagdollPose() || body->hasPlayerDeathView() != held)
        {
            finishPlayerGrab();
            return;
        }
        const auto pos = player.getRefData().getPosition().asVec3();
        const auto half = world->getHalfExtents(player, true);
        const auto spaceFor = [&](const MWWorld::Ptr& npc) {
            const auto size = world->getHalfExtents(npc, true);
            return ThrowSpace{ *world->getRayCasting(), player, { player, npc },
                npc.getRefData().getPosition().asVec3(), std::clamp(half.x(), 14.f, 24.f), std::max(40.f, half.z()),
                BrutalGrab::armLength(size.z()) };
        };

        const auto eligible
            = [&](const MWWorld::Ptr& npc, const CharacterController& ctrl, float distance, const osg::Vec3f& delta,
                  bool approaching) {
                  if (distance > BrutalGrab::ApproachRange || distance < 20.f || std::abs(delta.z()) > 48.f
                      || (!approaching && forward(npc.getRefData().getPosition().rot[2]) * delta < distance * .45f)
                      || (!approaching && forward(player.getRefData().getPosition().rot[2]) * delta > distance * .15f)
                      || !canGrab(npc, player, ctrl, now)
                      || (!approaching && ctrl.isBrutalMeleeAttackActive())
                      || ctrl.isBrutalNpcActionActive() || ctrl.isCastingSpell()
                      || (!approaching && ctrl.isAttackingOrSpell())
                      || ctrl.isBrutalBowKicking() || world->isFlying(npc) || world->isSwimming(npc)
                      || !world->isOnGround(npc) || !world->getLOS(npc, player))
                      return false;
                  const auto* animation = world->getAnimation(npc);
                  return animation && !animation->isRagdollPose() && animation->hasAnimation(grabGroup);
              };
        if (!mPlayerGrab)
        {
            // Reserve the approach for one opponent, even in a crowd.
            MWWorld::Ptr best;
            float bestDistance2 = BrutalGrab::ApproachRange * BrutalGrab::ApproachRange;
            for (auto& actor : mActors)
            {
                if (actor.isInvalid())
                    continue;
                const auto& npc = actor.getPtr();
                if (npc == player || !hasGrabRig(npc, actor.getCharacterController()))
                    continue;
                const auto delta = pos - npc.getRefData().getPosition().asVec3();
                const float distance2 = delta.length2();
                if (distance2 > bestDistance2
                    || !eligible(npc, actor.getCharacterController(), std::sqrt(distance2), delta, false))
                    continue;
                best = npc;
                bestDistance2 = distance2;
            }
            // Combat can start on the next frame. A delayed retry here gives
            // an unarmed opponent time to commit to a distant pickup first.
            if (best.isEmpty())
                return;
            auto& g = mPlayerGrab.emplace();
            g.player = player;
            g.attacker = best;
            best.getClass().getCreatureStats(best).mBrutalGrab = Phase::Approach;
            // Do not suppress ordinary attacks indefinitely if the approach
            // fails or the room proves too tight to lift the player.
            mNextGrabCheck = now + BrutalGrab::ApproachTime + .5;
        }

        auto& g = *mPlayerGrab;
        const auto npc = g.attacker;
        Actor* npcActor = findValidGrabActor(npc);
        if (!npcActor || player != g.player || (held && (pos - g.playerStart).length2() > 48.f * 48.f))
        {
            finishPlayerGrab();
            return;
        }
        auto& ctrl = npcActor->getCharacterController();
        auto& attackerStats = npc.getClass().getCreatureStats(npc);
        auto* animation = world->getAnimation(npc);
        const auto space = spaceFor(npc);
        if (attackerStats.mBrutalGrab == Phase::Approach)
        {
            const auto delta = pos - space.base;
            const float distance = delta.length();
            if (g.elapsed > BrutalGrab::ApproachTime || !eligible(npc, ctrl, distance, delta, true))
            {
                finishPlayerGrab();
                return;
            }
            g.elapsed += duration;
            if (distance > space.arm * 1.45f || std::abs(delta.z()) > 36.f)
                return;
            if (forward(player.getRefData().getPosition().rot[2]) * delta > distance * .20f)
                return;
            const float yaw = yawOf(delta);
            const auto plan = animation ? planGrabReach(*animation, space, yaw) : std::nullopt;
            if (!plan)
            {
                finishPlayerGrab();
                return;
            }
            beginPlayerGrabReach(player, npc, ctrl, space.base, yaw, plan->turn, plan->contact, plan->release, now);
            return;
        }
        const float maxDrift = 64.f + g.stepDistance;
        if (!animation || !canContinueGrab(npc, ctrl, held, g.counterGrab, g.forced) || !animation->isPlaying(grabGroup)
            || (space.base - g.attackerStart).length2() > maxDrift * maxDrift)
        {
            // If interrupted in the air let gravity take over at the visible
            // pose. Never pull the player back up to their standing origin.
            dropHeldPlayer();
            return;
        }
        const float t = animation->getCurrentTime(grabGroup) - animation->getTextKeyTime("brutal_npc_grab: start");
        g.elapsed += duration;
        if (g.elapsed > g.release + 1.f)
        {
            finishPlayerGrab();
            return;
        }
        const bool relaxed = g.counterGrab || g.forced;
        if (!held)
        {
            const float yaw = npc.getRefData().getPosition().rot[2];
            const float limit = (relaxed ? 16.f : 5.f) * duration;
            osg::Vec3f liveDelta = pos - space.base;
            liveDelta.z() = 0.f;
            const float liveDist = liveDelta.length();
            if (g.counterGrab && liveDist > 1e-3f)
                g.approachYaw = yawOf(liveDelta);
            world->rotateObject(npc, { 0.f, 0.f, std::clamp(angle(g.approachYaw - yaw), -limit, limit) }, true);
            if (t < g.contact)
            {
                attackerStats.mBrutalGrabVelocity = {};
                if (g.stepSpeed > 0.f && liveDist > space.arm * 1.12f)
                {
                    const osg::Vec3f stepDir = liveDelta / liveDist;
                    const float gap = liveDist - space.arm * 1.10f;
                    const float stepAhead = std::min(gap, g.stepSpeed * std::max(duration, 0.016f)) + space.radius;
                    const osg::Vec3f foot = space.base + stepDir * stepAhead;
                    const auto floor = world->getRayCasting()->castRay(
                        foot + up(std::max(24.f, space.halfHeight * 0.75f)), foot - up(48.f), surfaces);
                    if (floor.mHit && floor.mHitNormal.z() >= .5f
                        && !world->isUnderwater(npc.getCell(), floor.mHitPos + up(space.halfHeight)))
                        attackerStats.mBrutalGrabVelocity
                            = stepDir * std::min(g.stepSpeed, gap / std::max(duration, 0.016f));
                }
                return;
            }
            attackerStats.mBrutalGrabVelocity = {};
            g.attackerStart = space.base;
            g.stepDistance = 0.f;
            g.stepSpeed = 0.f;
            // Once the hand starts reaching, deliberate sidesteps, retreats,
            // or turning away can still evade, but minor slope/combat jitter
            // and nearby bystanders must not abort an already-committed grab.
            const auto delta = pos - space.base;
            const auto dir = forward(g.approachYaw);
            const float maxForward = space.arm * (relaxed ? 2.05f : 1.80f);
            const float maxSide = space.radius * (relaxed ? 2.50f : 2.00f);
            const float maxDz = 48.f;
            const bool facingFail = !relaxed
                && forward(player.getRefData().getPosition().rot[2]) * delta > delta.length() * .50f;
            if (facingFail || delta * dir < -8.f || delta * dir > maxForward
                || std::abs((dir ^ delta).z()) > maxSide || std::abs(delta.z()) > maxDz
                || !world->getLOS(npc, player) || !space.canLift(g.approachYaw, true))
            {
                finishPlayerGrab();
                return;
            }
            if (!space.canTurn(g.approachYaw, g.turn))
            {
                if (const auto alt = space.chooseTurn(g.approachYaw))
                    g.turn = *alt;
                else
                    g.turn = 0.f;
            }
            if (stats.mBrutalCarryingObject)
                world->forceDropHeldObject();
            animation->adjustSpeedMult(std::string(grabGroup), 1.f);
            interruptPlayerAdrenalineStrike(player, npc, 20.f);
            MWBase::Environment::get().getMechanicsManager()->cancelPlayerAttackForKick();
            body->preparePlayerDeathPose();
            if (!body->hasAnimation(heldGroup))
            {
                body->restorePlayerDeathView();
                finishPlayerGrab();
                return;
            }
            g.playerStart = pos;
            g.holding = true;
            attackerStats.mBrutalGrab = Phase::Lift;
            stats.mBrutalGrabber = MWWorld::SafePtr(npc);
            stats.mBrutalGrab = Phase::Held;
            stats.mBrutalBlockRequested = false;
            pc.playPairedAnimation(heldGroup);
            if (auto* camera = world->getCamera())
                camera->startPlayerGrabView();
        }

        const float turnFraction = std::clamp((t - g.contact - .22f) / (g.release - g.contact - .55f), 0.f, 1.f);
        float yaw = g.approachYaw + g.turn * turnFraction * turnFraction * (3.f - 2.f * turnFraction);
        const float previousYaw = npc.getRefData().getPosition().rot[2];
        const float deltaYaw = angle(yaw - previousYaw);
        // Actors and doors can move after the initial plan. Never sweep the
        // held player through an obstruction, but stop the turn instead of
        // aborting an already-committed lift mid-animation.
        if (g.holding && std::abs(deltaYaw) > .0001f && !space.canTurn(previousYaw, deltaYaw))
        {
            g.turn = angle(previousYaw - g.approachYaw);
            yaw = previousYaw;
        }
        world->rotateObject(npc, { 0.f, 0.f, angle(yaw) });
        // The full-body rig must enter the pair facing the hand. Rotating
        // through a side-on pose would sweep the shield through the wrist.
        // The camera eases in from the player's actual viewing direction.
        world->rotateObject(player, { 0.f, 0.f, angle(yaw + osg::PIf) });
        if (t >= g.release - 1e-5f)
        {
            const auto dir = forward(yaw);
            const auto pelvis = body->getBoneWorldMatrix("Bip01 Pelvis");
            const float speed = pelvis ? space.launchSpeed(pelvis->getTrans(), dir, false) : 0.f;
            if (speed > 0.f)
                finishPlayerGrab(dir * speed + up(BrutalGrab::LiftSpeed));
            else
                dropHeldPlayer();
        }
    }

    bool Actors::tryStartAdrenalineCounterGrab(
        const MWWorld::Ptr& npc, const MWWorld::Ptr& player, float targetContact)
    {
        const auto& game = Settings::game();
        auto world = MWBase::Environment::get().getWorld();
        if (!game.mBrutalEnabled || !game.mBrutalRagdoll || !game.mDarkMessiahNpcCombat
            || game.mBrutalClassicNpcAnimations || !game.mUseAdditionalAnimSources || mPlayerGrab || mSwordClinch
            || world->getGodModeState() || !MWBase::Environment::get().getMechanicsManager()->isAIActive()
            || npc.isEmpty() || player.isEmpty() || npc == player)
            return false;

        Actor* playerActor = findValidGrabActor(player);
        Actor* npcActor = findValidGrabActor(npc);
        if (!playerActor || !npcActor)
            return false;

        auto& pc = playerActor->getCharacterController();
        auto& ctrl = npcActor->getCharacterController();
        if (!ready(player, pc) || world->isFlying(player) || world->isSwimming(player) || !world->isOnGround(player))
            return false;

        auto* body = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(player));
        if (!body || body->isRagdollPose() || body->hasPlayerDeathView())
            return false;

        const double now = world->getTimeManager()->getSimulationTime();
        if (now < mNextGrabCheck)
            return false;
        if (!hasGrabRig(npc, ctrl) || !canGrab(npc, player, ctrl, now, true)
            || ctrl.isBrutalNpcActionActive() || ctrl.isCastingSpell()
            || ctrl.isBrutalBowKicking() || world->isFlying(npc) || world->isSwimming(npc)
            || !world->isOnGround(npc) || !world->getLOS(npc, player))
            return false;

        auto* animation = world->getAnimation(npc);
        if (!animation || animation->isRagdollPose() || !animation->hasAnimation(grabGroup))
            return false;

        const auto pos = player.getRefData().getPosition().asVec3();
        const auto half = world->getHalfExtents(player, true);
        const auto size = world->getHalfExtents(npc, true);
        const float grabRadius = std::clamp(half.x(), 14.f, 24.f);
        const float grabHalfHeight = std::max(40.f, half.z());
        const float grabArm = BrutalGrab::armLength(size.z());
        const osg::Vec3f npcBase = npc.getRefData().getPosition().asVec3();

        const auto delta = pos - npcBase;
        const float horizDist = std::hypot(delta.x(), delta.y());
        constexpr float maxStep = 56.f;
        if (horizDist < 18.f || horizDist > grabArm * 1.45f + maxStep || std::abs(delta.z()) > 44.f)
            return false;

        const float yaw = yawOf(delta);
        const osg::Vec3f dir = forward(yaw);
        float stepDist = std::clamp(horizDist - grabArm * 1.15f, 0.f, maxStep);
        osg::Vec3f planBase = npcBase;
        if (stepDist > 1.f)
        {
            const auto* rays = world->getRayCasting();
            const osg::Vec3f dest = npcBase + dir * stepDist;
            const auto floor = rays->castRay(
                dest + up(std::max(24.f, grabHalfHeight * 0.75f)), dest - up(48.f), surfaces);
            if (!floor.mHit || floor.mHitNormal.z() < .55f
                || world->isUnderwater(npc.getCell(), floor.mHitPos + up(grabHalfHeight)))
                return false;
            const std::array<MWWorld::ConstPtr, 2> ignore{ player, npc };
            for (float h : { .65f, 1.35f })
                if (rays->castSphere(npcBase + up(grabHalfHeight * h), dest + up(grabHalfHeight * h),
                        grabRadius * .85f, surfaces, 0xff, ignore).mHit)
                    return false;
            planBase = dest;
            planBase.z() = floor.mHitPos.z();
        }
        const ThrowSpace space{ *world->getRayCasting(), player, { player, npc },
            planBase, grabRadius, grabHalfHeight, grabArm };

        const auto plan = planGrabReach(*animation, space, yaw);
        if (!plan)
            return false;

        auto& attackerStats = npc.getClass().getCreatureStats(npc);
        attackerStats.mBrutalNpcGuardRequested = false;
        attackerStats.mBrutalBlockRaised = false;
        attackerStats.mBrutalParry = false;
        attackerStats.setAttackingOrSpell(false);
        attackerStats.mBrutalGrabVelocity = {};
        attackerStats.mBrutalExternalControlLock = 3;

        world->rotateObject(npc, { 0.f, 0.f, yaw });

        const float startT = animation->getTextKeyTime(std::string(grabGroup) + ": start");
        const float stopT = animation->getTextKeyTime(std::string(grabGroup) + ": stop");
        const float length = stopT - startT;
        // Trim only the initial idle-shift pre-roll (~0.14s) so the counter-grab matches
        // bash/kick timing inside full 0.10x slow-mo while staying gently capped at <= 1.95x.
        const float preTrim = plan->contact > 0.25f ? 0.14f : 0.f;
        const float startPoint = (preTrim > 0.f && length > preTrim) ? std::clamp(preTrim / length, 0.f, 0.10f) : 0.f;
        const float actualTrim = startPoint > 0.f ? startPoint * length : 0.f;
        const float remaining = std::max(0.10f, plan->contact - actualTrim);
        const float aimContact = targetContact > 0.05f ? targetContact : 0.20f;
        const float grabSpeed = remaining > aimContact
            ? std::clamp(remaining / aimContact, 1.35f, 1.95f)
            : 1.35f;
        const float reachTime = remaining / grabSpeed;
        const float stepSpeed = stepDist > 1.f ? std::min(stepDist / std::max(reachTime * 0.85f, 0.10f), 320.f) : 0.f;
        beginPlayerGrabReach(player, npc, ctrl, npcBase, yaw, plan->turn, plan->contact, plan->release, now,
            grabSpeed, stepDist, stepSpeed, true, false, startPoint);
        return true;
    }

    bool Actors::tryForcePlayerGrab(const MWWorld::Ptr& npc, const MWWorld::Ptr& player, std::string& reason)
    {
        const auto& game = Settings::game();
        auto world = MWBase::Environment::get().getWorld();
        if (!game.mBrutalEnabled || !game.mBrutalRagdoll || !game.mDarkMessiahNpcCombat
            || game.mBrutalClassicNpcAnimations || !game.mUseAdditionalAnimSources)
        {
            reason = "Dark Messiah NPC combat or ragdoll is disabled";
            return false;
        }
        if (mPlayerGrab || mSwordClinch)
        {
            reason = "a grab or clinch is already active";
            return false;
        }
        if (world->getGodModeState())
        {
            reason = "player grab is disabled in god mode (tgm)";
            return false;
        }
        if (npc.isEmpty() || player.isEmpty() || npc == player || player != getPlayer())
        {
            reason = "grab must target the player";
            return false;
        }

        Actor* playerActor = findValidGrabActor(player);
        Actor* npcActor = findValidGrabActor(npc);
        if (!playerActor || !npcActor)
        {
            reason = "actor is not active";
            return false;
        }

        auto& pc = playerActor->getCharacterController();
        auto& ctrl = npcActor->getCharacterController();
        if (!ready(player, pc) || world->isFlying(player) || world->isSwimming(player) || !world->isOnGround(player))
        {
            reason = "player is not standing on ground or is busy in a paired animation";
            return false;
        }
        auto* body = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(player));
        if (!body || body->isRagdollPose() || body->hasPlayerDeathView())
        {
            reason = "player animation is unavailable";
            return false;
        }

        if (!hasGrabRig(npc, ctrl))
        {
            reason = "actor's rig does not support grab and throw";
            return false;
        }
        if (!ready(npc, ctrl) || world->isFlying(npc) || world->isSwimming(npc) || !world->isOnGround(npc))
        {
            reason = "actor is not ready on ground";
            return false;
        }
        if (!meleeHandFree(npc))
        {
            reason = "actor's left hand is occupied (shield/light) or non-melee weapon is equipped";
            return false;
        }
        auto* animation = world->getAnimation(npc);
        if (!animation || animation->isRagdollPose() || !animation->hasAnimation(grabGroup))
        {
            reason = "actor has no brutal_npc_grab animation";
            return false;
        }
        if (!world->getLOS(npc, player))
        {
            reason = "no line of sight between actor and player";
            return false;
        }

        const auto pos = player.getRefData().getPosition().asVec3();
        const auto half = world->getHalfExtents(player, true);
        const auto size = world->getHalfExtents(npc, true);
        const ThrowSpace space{ *world->getRayCasting(), player, { player, npc },
            npc.getRefData().getPosition().asVec3(), std::clamp(half.x(), 14.f, 24.f), std::max(40.f, half.z()),
            BrutalGrab::armLength(size.z()) };

        const auto delta = pos - space.base;
        const float distance = delta.length();
        const float maxReach = space.arm * 1.55f;
        if (std::abs(delta.z()) > 36.f)
        {
            reason = "vertical height difference is too large";
            return false;
        }
        if (distance < 18.f || distance > maxReach)
        {
            reason = "distance is " + std::to_string(static_cast<int>(std::round(distance)))
                + "u (grab requires 18.." + std::to_string(static_cast<int>(std::round(maxReach))) + "u)";
            return false;
        }

        const float yaw = yawOf(delta);
        const auto plan = planGrabReach(*animation, space, yaw);
        if (!plan)
        {
            reason = "not enough clear space around actor to lift and throw player";
            return false;
        }

        auto& attackerStats = npc.getClass().getCreatureStats(npc);
        MWWorld::Ptr existingTarget;
        if (!attackerStats.getAiSequence().getCombatTarget(existingTarget) || existingTarget != player)
            attackerStats.getAiSequence().stack(AiCombat(player), npc);

        ctrl.cancelBrutalNpcAction();
        attackerStats.mBrutalNpcGuardRequested = false;
        attackerStats.mBrutalBlockRaised = false;
        attackerStats.mBrutalParry = false;
        attackerStats.setAttackingOrSpell(false);
        attackerStats.setHitRecovery(false);

        world->rotateObject(npc, { 0.f, 0.f, yaw });
        cancelPlayerAttackForKick(player);

        const double now = world->getTimeManager()->getSimulationTime();
        beginPlayerGrabReach(player, npc, ctrl, space.base, yaw, plan->turn, plan->contact, plan->release, now,
            1.f, 0.f, 0.f, true, true);
        return true;
    }

    void Actors::dropHeldPlayer()
    {
        if (!mPlayerGrab)
            return;
        // Give a released body only enough separation to clear the hand.
        const auto& npc = mPlayerGrab->attacker;
        if (!validGrabActor(npc))
        {
            finishPlayerGrab(std::nullopt);
            return;
        }
        finishPlayerGrab(forward(npc.getRefData().getPosition().rot[2]) * 12.f);
    }

    void Actors::finishPlayerGrab(std::optional<osg::Vec3f> launch)
    {
        if (!mPlayerGrab)
            return;
        const auto g = *std::exchange(mPlayerGrab, std::nullopt);
        auto world = MWBase::Environment::get().getWorld();
        Actor* attackerActor = findValidGrabActor(g.attacker);
        const bool attackerValid = attackerActor != nullptr;
        if (attackerValid)
        {
            auto& stats = g.attacker.getClass().getCreatureStats(g.attacker);
            stats.mBrutalGrab = Phase::None;
            stats.mBrutalGrabVelocity = {};
            attackerActor->getCharacterController().finishPairedAnimation(launch && launch->z() > 0.f && !stats.isDead());
        }
        Actor* playerActor = findValidGrabActor(g.player);
        if (!g.holding || !playerActor)
            return;
        const double now = world->getTimeManager()->getSimulationTime();
        mNextGrabCheck = std::max(mNextGrabCheck, now + BrutalGrab::Cooldown);
        auto& stats = g.player.getClass().getCreatureStats(g.player);
        stats.mBrutalStamina.mGrabAttempted = true;
        stats.mBrutalGrab = Phase::None;
        stats.mBrutalGrabber = {};
        auto& ctrl = playerActor->getCharacterController();
        // Disabling the paired clip restores the pelvis to the standing
        // actor's origin. Capture the fitted pose at the hand first, even
        // when a turn has carried the player around the attacker.
        const bool released = !stats.isDead() && launch && attackerValid && world->throwPlayer(g.attacker, *launch);
        ctrl.finishPairedAnimation(false);
        if (stats.isDead() || released)
            return;
        if (auto* camera = world->getCamera())
            camera->endPlayerKnockdownView();
        if (auto* body = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(g.player)))
            body->restorePlayerDeathView();
        if (auto* camera = world->getCamera())
            camera->processViewChange();
        ctrl.forceStateUpdate();
    }
}
