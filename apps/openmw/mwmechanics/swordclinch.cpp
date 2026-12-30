#include "actors.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/misc/rng.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/inputmanager.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/inventorystore.hpp"

#include "actorutil.hpp"
#include "brutaloptions.hpp"
#include "brutalstamina.hpp"
#include "character.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "damagesourcetype.hpp"
#include "movement.hpp"
#include "swordclinch.hpp"
#include "weapontype.hpp"

namespace MWMechanics
{
    namespace
    {
        MWWorld::Ptr clinchSword(const MWWorld::Ptr& actor, bool player)
        {
            if (actor.isEmpty() || !actor.getClass().isNpc())
                return {};
            auto& inventory = actor.getClass().getInventoryStore(actor);
            const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (right == inventory.end() || right->getType() != ESM::Weapon::sRecordId)
                return {};
            const auto type = right->get<ESM::Weapon>()->mBase->mData.mType;
            // The player can use the imported two-handed contest. The NPC still
            // needs a sword suitable for its side of the paired animation.
            const bool playerSet = player && (brutalStaffWeapon(type) || brutalPairedWeapon(type));
            if (!playerSet && type != ESM::WeaponType::ShortBladeOneHand && type != ESM::WeaponType::LongBladeOneHand
                && (player || type != ESM::WeaponType::LongBladeTwoHand))
                return {};
            if (player && !playerSet)
            {
                const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (left != inventory.end() && left->getType() == ESM::Armor::sRecordId)
                    return {};
            }
            return *right;
        }

        void applyClinchGrind(const MWWorld::Ptr& player, ClinchGrind::Action action)
        {
            using Action = ClinchGrind::Action;
            if (action == Action::None || player.isEmpty())
                return;
            static const ESM::RefId id = ESM::RefId::stringRefId("Brutal Sword Parry");
            const auto sounds = MWBase::Environment::get().getSoundManager();
            if (action == Action::Start)
            {
                if (Settings::game().mBrutalCombatSounds && !sounds->playSound3D(player, id, 1.f, 1.f))
                    sounds->playSound3D(player, ESM::RefId::stringRefId("Heavy Armor Hit"), 1.f, 1.f);
            }
            else if (action == Action::Fade)
                sounds->fadeOutSound3D(player, id, .1f);
            else if (action == Action::Stop || !Settings::game().mBrutalCombatSounds)
                sounds->stopSound3D(player, id);
            else
                sounds->setSoundPaused3D(player, id, action == Action::Pause);
        }

        constexpr int terrainMask
            = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;

        bool clinchGround(const osg::Vec3f& position)
        {
            const auto* rays = MWBase::Environment::get().getWorld()->getRayCasting();
            // Check the actual support beneath both feet, including a ledge at
            // either side. The ordinary physics hull still decides all movement.
            for (const osg::Vec3f offset : { osg::Vec3f(), osg::Vec3f(12, 0, 0), osg::Vec3f(-12, 0, 0),
                     osg::Vec3f(0, 12, 0), osg::Vec3f(0, -12, 0) })
            {
                const auto hit = rays->castRay(
                    position + offset + osg::Vec3f(0, 0, 16), position + offset - osg::Vec3f(0, 0, 24), terrainMask);
                if (!hit.mHit || hit.mHitNormal.z() < .85f)
                    return false;
            }
            return true;
        }

        float clipLength(const MWWorld::Ptr& actor, std::string_view group)
        {
            const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(actor);
            if (!animation)
                return 0.f;
            const std::string name(group);
            return std::max(
                0.f, animation->getTextKeyTime(name + ": stop") - animation->getTextKeyTime(name + ": start"));
        }

        // Positive when the opponent has the advantage in strength and weapon skill.
        float clinchAdvantage(const MWWorld::Ptr& player, const MWWorld::Ptr& opponent,
            const MWWorld::Ptr& playerWeapon, const MWWorld::Ptr& opponentWeapon)
        {
            const auto& pStats = player.getClass().getCreatureStats(player);
            const auto& oStats = opponent.getClass().getCreatureStats(opponent);
            const float pStr = pStats.getAttribute(ESM::Attribute::Strength).getModified();
            const float oStr = oStats.getAttribute(ESM::Attribute::Strength).getModified();
            const float pSkill = !playerWeapon.isEmpty()
                ? player.getClass().getSkill(player, playerWeapon.getClass().getEquipmentSkill(playerWeapon))
                : 0.f;
            const float oSkill = !opponentWeapon.isEmpty()
                ? opponent.getClass().getSkill(opponent, opponentWeapon.getClass().getEquipmentSkill(opponentWeapon))
                : 0.f;
            return (oStr + oSkill) - (pStr + pSkill);
        }

        int scaledClinchClicks(const MWWorld::Ptr& player, const MWWorld::Ptr& opponent,
            const MWWorld::Ptr& playerWeapon, const MWWorld::Ptr& opponentWeapon, int baseRequired)
        {
            const float diff = clinchAdvantage(player, opponent, playerWeapon, opponentWeapon);
            const int extra = diff > 20.f ? 2 : (diff > -10.f ? 1 : 0);
            return std::clamp(baseRequired + extra, 1, 30);
        }

        float clinchLossDamage(const MWWorld::Ptr& opponentWeapon, bool scaleDamage)
        {
            if (!scaleDamage || opponentWeapon.isEmpty() || opponentWeapon.getType() != ESM::Weapon::sRecordId)
                return 10.f;
            const auto& data = opponentWeapon.get<ESM::Weapon>()->mBase->mData;
            const float maxDmg = static_cast<float>(std::max({ data.mSlash[1], data.mChop[1], data.mThrust[1] }));
            return std::clamp(maxDmg * 0.45f, 10.f, 28.f);
        }

        // A shield stays equipped but unused while both hands hold the weapon.
        bool carriesShield(const MWWorld::Ptr& actor, const MWWorld::Ptr& weapon)
        {
            if (getWeaponType(weapon.get<ESM::Weapon>()->mBase->mData.mType)->mFlags & ESM::WeaponType::TwoHanded)
                return false;
            const auto& inventory = actor.getClass().getInventoryStore(actor);
            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            return left != inventory.end() && left->getType() == ESM::Armor::sRecordId
                && left->get<ESM::Armor>()->mBase->mData.mType == ESM::Armor::Shield;
        }

        // Rolls once for a contest the player has just won.
        bool tryClinchDisarm(const MWWorld::Ptr& player, const MWWorld::Ptr& opponent,
            const MWWorld::Ptr& playerWeapon, const MWWorld::Ptr& opponentWeapon, const osg::Vec3f& away)
        {
            if (!Settings::game().mBrutalEquipmentPhysics)
                return false;
            const auto world = MWBase::Environment::get().getWorld();
            const float diff = clinchAdvantage(player, opponent, playerWeapon, opponentWeapon);
            const bool wounded = isBrutalWoundedNpc(opponent);
            const bool shield = carriesShield(opponent, opponentWeapon);
            const float chance = Clinch::disarmChance(diff, wounded, shield);
            const bool rolled = chance > 0.f;
            const float roll = rolled ? Misc::Rng::rollProbability(world->getPrng()) : 0.f;
            const bool success = rolled && roll < chance;
            const bool disarmed = success && world->disarmNpcWeapon(opponent, away * 155.f + osg::Vec3f(0, 0, 75.f));
            Log(Debug::Info) << "BRUTAL_CLINCH_DISARM opponent=" << opponent.getCellRef().getRefId()
                             << " diff=" << diff << " wounded=" << wounded << " shield=" << shield
                             << " chance=" << chance << " roll=" << (rolled ? std::to_string(roll) : "none")
                             << " disarmed=" << disarmed
                             << (success && !disarmed ? " (weapon release refused)" : "");
            return disarmed;
        }
    }

    bool Actors::isBrutalChargedStrokeActive(const MWWorld::Ptr& actor) const
    {
        const auto it = mIndex.find(actor.mRef);
        return it != mIndex.end() && it->second->getCharacterController().isBrutalChargedStrokeActive();
    }

    bool Clinch::canEngage(const MWWorld::Ptr& player, const CreatureStats& playerStats,
        const CreatureStats& opponentStats, double now)
    {
        // Every entry claims the pair before Npc::onHit, including an unpredicted adrenaline counter.
        // Leave the assault reaction intact if the NPC is fighting someone else.
        return now >= playerStats.mBrutalClinchCooldownUntil && now >= opponentStats.mBrutalClinchCooldownUntil
            && opponentStats.getAiSequence().isInCombat(player);
    }

    bool Actors::requestSwordClinch(const MWWorld::Ptr& player, const MWWorld::Ptr& opponent)
    {
        if (player != getPlayer() || opponent == player || opponent.isEmpty() || mSwordClinch || mPlayerGrab)
            return false;
        const auto& playerStats = player.getClass().getCreatureStats(player);
        if (!Settings::game().mBrutalClinch || !playerStats.mBrutalClinchEnabled || !Settings::game().mDarkMessiahSwordParry || !brutalDmFirstPerson())
            return false;
        auto world = MWBase::Environment::get().getWorld();
        const double now = world->getTimeManager()->getSimulationTime();
        const auto& opponentStats = opponent.getClass().getCreatureStats(opponent);
        if (!Clinch::canEngage(player, playerStats, opponentStats, now))
            return false;
        if (Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat && !world->getGodModeState()
            && playerStats.mBrutalClinchMinStamina > 0.f)
        {
            const float fatBase = playerStats.getFatigue().getBase();
            if (fatBase > 0.f && playerStats.getFatigue().getCurrent() < fatBase * playerStats.mBrutalClinchMinStamina)
                return false;
        }
        const auto playerIt = mIndex.find(player.mRef), opponentIt = mIndex.find(opponent.mRef);
        if (playerIt == mIndex.end() || opponentIt == mIndex.end()
            || !playerIt->second->getCharacterController().canSwordClinch()
            || !opponentIt->second->getCharacterController().canSwordClinch())
            return false;
        const auto playerWeapon = clinchSword(player, true), opponentWeapon = clinchSword(opponent, false);
        if (playerWeapon.isEmpty() || opponentWeapon.isEmpty())
            return false;
        // The contest is authored for a pair on one level. A step, ledge or crate
        // can put blade contact outside the paired pose's reach; the timed
        // parry then ends as an ordinary deflection with the attacker's recoil.
        constexpr float maximumHeightDifference = 24.f;
        if (std::abs(opponent.getRefData().getPosition().pos[2] - player.getRefData().getPosition().pos[2])
            > maximumHeightDifference)
            return false;
        auto* playerAnimation = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(player));
        auto* opponentAnimation = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(opponent));
        if (!playerAnimation || !opponentAnimation || !playerAnimation->canFitSwordClinchPose(*opponentAnimation))
            return false;
        SwordClinch session;
        session.player = player;
        session.opponent = opponent;
        session.playerWeapon = playerWeapon;
        session.opponentWeapon = opponentWeapon;
        session.playerOrigin = player.getRefData().getPosition().asVec3();
        session.direction = opponent.getRefData().getPosition().asVec3() - session.playerOrigin;
        session.direction.z() = 0.f;
        const float separation = session.direction.normalize();
        if (separation < 35.f || separation > 190.f)
            return false;
        // Dark Messiah's Weapon_Vs_Weapon keeps the player's view: the opponent comes
        // to the player's forward line. The placement itself happens at the first actor update.
        const float playerYaw = player.getRefData().getPosition().rot[2];
        session.forward = osg::Vec3f(std::sin(playerYaw), std::cos(playerYaw), 0.f);
        session.distance = playerStats.mBrutalClinchDistance;
        session.opponentGoal = session.playerOrigin + session.direction * session.distance;
        session.requiredClicks = playerStats.mBrutalClinchScaleClicks
            ? scaledClinchClicks(player, opponent, playerWeapon, opponentWeapon, playerStats.mBrutalClinchRequiredClicks)
            : playerStats.mBrutalClinchRequiredClicks;
        session.duration = playerStats.mBrutalClinchDuration;
        session.entryGrace = playerStats.mBrutalClinchEntryGrace;
        session.waitingRelease = mSwordClinchUseHeld;
        mSwordClinch = session;
        if (!validSwordClinch(false) || !world->isOnGround(player) || !world->isOnGround(opponent))
        {
            mSwordClinch.reset();
            return false;
        }
        // Claim both actors at the contact callback. Ordinary combat cannot steal
        // the pending pair before its authored animation starts next update.
        player.getClass().getCreatureStats(player).mBrutalClinchOpponent = MWWorld::SafePtr(opponent);
        opponent.getClass().getCreatureStats(opponent).mBrutalClinchOpponent = MWWorld::SafePtr(player);
        // Deliberately defer animation changes until the next actor update. This
        // request is called inside the opponent's running melee text-key callback.
        return true;
    }

    bool Actors::validSwordClinch(bool geometry, std::string* reason) const
    {
        const auto invalid = [&](std::string_view value) {
            if (reason)
                *reason = value;
            return false;
        };
        if (!mSwordClinch)
            return invalid("missing_session");
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalClinch
            || !Settings::game().mDarkMessiahSwordParry)
            return invalid("settings");
        const auto& session = *mSwordClinch;
        auto world = MWBase::Environment::get().getWorld();
        for (const MWWorld::Ptr& actor : { session.player, session.opponent })
        {
            const auto it = mIndex.find(actor.mRef);
            if (it == mIndex.end() || it->second->isInvalid() || !actor.isInCell() || !actor.getRefData().isEnabled()
                || !actor.getRefData().getBaseNode())
                return invalid("actor_unavailable");
            const auto& stats = actor.getClass().getCreatureStats(actor);
            const auto* animation = world->getAnimation(actor);
            if (session.phase == 0 && !it->second->getCharacterController().canSwordClinch())
                return invalid("entry_interrupted");
            if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || stats.getFatigue().getCurrent() < 0.f
                || !animation || animation->isRagdollPose() || !world->isActorCollisionEnabled(actor))
                return invalid("actor_incapacitated");
            if (stats.wasTeleported())
                return invalid("teleported");
            if (stats.getDrawState() != DrawState::Weapon)
                return invalid("weapon_sheathed");
            // Winning can knock the weapon away; the paired exit still plays to its end.
            const bool disarmed = actor == session.opponent && session.opponentDisarmed;
            if (!disarmed
                && clinchSword(actor, actor == session.player)
                    != (actor == session.player ? session.playerWeapon : session.opponentWeapon))
                return invalid("equipment_changed");
            if (geometry && (!world->isOnGround(actor) || world->isSwimming(actor) || world->isFlying(actor)))
                return invalid("ground_changed");
        }
        if (!session.player.getClass().getCreatureStats(session.player).mBrutalClinchEnabled)
            return invalid("disabled");
        if (!geometry)
            return true;
        const osg::Vec3f playerPos = session.player.getRefData().getPosition().asVec3();
        const osg::Vec3f opponentPos = session.opponent.getRefData().getPosition().asVec3();
        if (std::abs(playerPos.z() - opponentPos.z()) > 32.f
            || (playerPos - session.playerOrigin).length2() > 28.f * 28.f
            || (opponentPos - playerPos).length2() > 195.f * 195.f)
            return invalid("displaced");
        if (!world->getLOS(session.player, session.opponent))
            return invalid("line_of_sight_blocked");
        const auto obstruction = world->getRayCasting()->castSphere(
            playerPos + osg::Vec3f(0, 0, 55), opponentPos + osg::Vec3f(0, 0, 55), 12.f, terrainMask);
        return !obstruction.mHit || invalid("pair_obstructed");
    }

    void Actors::swordClinchInput(bool pressed)
    {
        const bool rising = pressed && !mSwordClinchUseHeld;
        mSwordClinchUseHeld = pressed;
        // Binding callbacks also occur in menus before a player is registered.
        if (!pressed)
        {
            const MWWorld::Ptr player = getPlayer();
            if (!player.isEmpty() && player.getRefData().getCustomData())
                player.getClass().getCreatureStats(player).mBrutalClinchReleaseUse = false;
        }
        if (!mSwordClinch)
            return;
        if (!pressed)
            mSwordClinch->waitingRelease = false;
        const bool entryReady = mSwordClinch->entryGrace <= 0.f
            || (mSwordClinch->phase >= 1 && mSwordClinch->age >= mSwordClinch->entryGrace);
        if (rising && entryReady && mSwordClinch->phase <= 2 && !mSwordClinch->waitingRelease
            && !MWBase::Environment::get().getWindowManager()->isGuiMode()
            && MWBase::Environment::get().getInputManager()->getControlSwitch("playercontrols"))
        {
            // Progress starts with the parry, including pending/entry frames.
            // Only a new press counts; held input never repeats. Resolve from
            // the next mechanics update, outside the input callback.
            mSwordClinch->clicks = std::min(mSwordClinch->clicks + 1, mSwordClinch->requiredClicks);
            publishSwordClinch();
        }
    }

    void Actors::publishSwordClinch()
    {
        if (!mSwordClinch || mSwordClinch->phase == 0)
            return;
        const auto& session = *mSwordClinch;
        float length = session.duration;
        if (session.phase >= 3 && !session.player.isEmpty() && session.player.getRefData().getCustomData())
        {
            const auto playerIt = mIndex.find(session.player.mRef);
            if (playerIt != mIndex.end() && !playerIt->second->isInvalid())
                length = clipLength(session.player, session.phase == 3 ? "brutal_clinch_win" : "brutal_clinch_lose");
        }
        for (const MWWorld::Ptr& actor : { session.player, session.opponent })
        {
            if (actor.isEmpty() || !actor.getRefData().getCustomData())
                continue;
            auto& stats = actor.getClass().getCreatureStats(actor);
            stats.mBrutalClinchActive = true;
            stats.mBrutalClinchId = session.id;
            const MWWorld::Ptr& other = actor == session.player ? session.opponent : session.player;
            stats.mBrutalClinchOpponent = (!other.isEmpty() && other.getRefData().getCustomData())
                ? MWWorld::SafePtr(other)
                : MWWorld::SafePtr();
            stats.mBrutalClinchPhase = session.phase;
            stats.mBrutalClinchClicks = session.clicks;
            stats.mBrutalClinchTarget = session.requiredClicks;
            stats.mBrutalClinchRemaining = std::max(0.f, length - session.age);
            stats.mBrutalClinchElapsed = session.age;
        }
    }

    void Actors::resolveSwordClinch(std::string_view result, std::string_view reason)
    {
        if (!mSwordClinch || mSwordClinch->resolved || mSwordClinch->phase == 0)
            return;
        auto& session = *mSwordClinch;
        session.resolved = true;
        const auto playerIt = session.player.isEmpty() ? mIndex.end() : mIndex.find(session.player.mRef);
        if (playerIt == mIndex.end() || playerIt->second->isInvalid() || !session.player.getRefData().getCustomData())
            return;
        auto& stats = session.player.getClass().getCreatureStats(session.player);
        stats.mBrutalClinchLastResultId = session.id;
        stats.mBrutalClinchLastResult = result;
        stats.mBrutalClinchLastReason = reason;
        const auto oppIt = session.opponent.isEmpty() ? mIndex.end() : mIndex.find(session.opponent.mRef);
        const MWWorld::Ptr safeOpponent = (oppIt != mIndex.end() && !oppIt->second->isInvalid())
            ? session.opponent
            : MWWorld::Ptr();
        MWBase::Environment::get().getLuaManager()->swordClinchResolved(
            session.player, safeOpponent, session.id, result, reason, session.clicks, session.requiredClicks);
    }

    void Actors::finishSwordClinch(std::string_view reason, bool preserveRecovery, bool emitEvents)
    {
        if (!mSwordClinch)
            return;
        if (emitEvents)
            resolveSwordClinch("cancel", reason);
        applyClinchGrind(mSwordClinch->player, mSwordClinch->grind.stop());
        const auto session = *mSwordClinch;
        mSwordClinch.reset();
        for (const MWWorld::Ptr& actor : { session.player, session.opponent })
        {
            if (actor.isEmpty() || !actor.getRefData().getCustomData())
                continue;
            auto& stats = actor.getClass().getCreatureStats(actor);
            stats.mBrutalClinchActive = false;
            stats.mBrutalClinchOpponent = {};
            stats.mBrutalClinchPhase = 0;
            stats.mBrutalClinchRemaining = stats.mBrutalClinchElapsed = 0.f;
            stats.mBrutalClinchVelocity = {};
            if (actor == session.player)
                stats.mBrutalClinchReleaseUse = emitEvents && mSwordClinchUseHeld;
            auto& movement = actor.getClass().getMovementSettings(actor);
            std::fill(std::begin(movement.mPosition), std::end(movement.mPosition), 0.f);
            std::fill(std::begin(movement.mRotation), std::end(movement.mRotation), 0.f);
            const auto it = mIndex.find(actor.mRef);
            if (it != mIndex.end() && !it->second->isInvalid())
            {
                it->second->getCharacterController().finishPairedAnimation(
                    preserveRecovery && actor == session.opponent && session.phase == 3);
                if (emitEvents)
                    MWBase::Environment::get().getWorld()->queueMovement(actor, {});
            }
        }
        if (emitEvents && !session.opponent.isEmpty() && session.opponent.getRefData().getCustomData())
        {
            const auto oppIt = mIndex.find(session.opponent.mRef);
            if (oppIt != mIndex.end() && !oppIt->second->isInvalid()
                && !session.opponent.getClass().getCreatureStats(session.opponent).isDead())
            {
                auto& oppStats = session.opponent.getClass().getCreatureStats(session.opponent);
                if (session.phase == 0)
                    oppStats.mBrutalParried = true;
                else if (session.phase == 3 && reason == "complete")
                {
                    // Winning a clinch leaves the defeated opponent genuinely open to riposte,
                    // preventing instant counter-grabs or active adrenaline counters out of stagger.
                    const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                    oppStats.mBrutalNpcGuardRequested = false;
                    oppStats.mBrutalBlockRaised = false;
                    oppStats.mBrutalParry = false;
                    oppStats.mBrutalGuardBrokenUntil = std::max(oppStats.mBrutalGuardBrokenUntil, now + 1.8);
                    oppStats.mBrutalGuardCooldownUntil = std::max(oppStats.mBrutalGuardCooldownUntil, now + 1.8);
                }
            }
        }
    }

    void Actors::cancelSwordClinch(const MWWorld::Ptr& participant, std::string_view reason)
    {
        if (mSwordClinch
            && (participant == mSwordClinch->player || participant == mSwordClinch->opponent))
            finishSwordClinch(reason);
    }

    void Actors::updateSwordClinch(float duration, bool paused)
    {
        if (!mSwordClinch)
            return;
        std::string reason;
        const bool checkGeometry = mSwordClinch->phase == 2;
        if (!validSwordClinch(checkGeometry, &reason))
        {
            finishSwordClinch(reason);
            return;
        }
        auto& session = *mSwordClinch;
        if (paused || MWBase::Environment::get().getWindowManager()->isGuiMode())
        {
            applyClinchGrind(session.player, session.grind.update(true, session.age, session.duration));
            return;
        }
        auto world = MWBase::Environment::get().getWorld();
        auto& playerController = mIndex.at(session.player.mRef)->getCharacterController();
        auto& opponentController = mIndex.at(session.opponent.mRef)->getCharacterController();
        const float dt = std::max(0.f, duration);
        if (session.phase <= 3)
        {
            world->clearActorExternalVelocity(session.player);
            world->clearActorExternalVelocity(session.opponent);
        }
        if (session.phase == 0)
        {
            session.id = ++mNextSwordClinchId;
            session.phase = 1;
            session.age = 0.f;
            session.lastPlayerPosition = session.player.getRefData().getPosition().asVec3();
            session.lastOpponentPosition = session.opponent.getRefData().getPosition().asVec3();
            {
                auto& pStats = session.player.getClass().getCreatureStats(session.player);
                if (Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat
                    && !world->getGodModeState() && pStats.mBrutalClinchStaminaCost > 0.f)
                {
                    auto fat = pStats.getFatigue();
                    const float fatBase = fat.getBase();
                    if (fatBase > 0.f)
                    {
                        const float next = std::max(0.f, fat.getCurrent() - fatBase * pStats.mBrutalClinchStaminaCost);
                        fat.setCurrent(next);
                        pStats.setFatigue(fat);
                        BrutalStamina::updateExhaustion(pStats.mBrutalStamina, next, fatBase);
                        const double now = world->getTimeManager()->getSimulationTime();
                        pStats.mBrutalStamina.mRecoveryUntil
                            = std::max(pStats.mBrutalStamina.mRecoveryUntil, now + BrutalStamina::RecoveryDelay);
                    }
                }
            }
            publishSwordClinch();
            // Start the arms and their item-grip keys together, as in DM. The
            // placement below must not freeze or later restart that animation.
            playerController.playPairedAnimation("brutal_clinch");
            opponentController.playPairedAnimation("brutal_clinch");
            world->clearActorExternalVelocity(session.player);
            world->clearActorExternalVelocity(session.opponent);
            // As the original: at once, facing the player, on the floor below the spot, and
            // stopped short by a wall. No floor there keeps the old approach, which cannot
            // cancel the accepted pair.
            const auto* rays = world->getRayCasting();
            const osg::Vec3f from = session.lastPlayerPosition + osg::Vec3f(0, 0, 60);
            osg::Vec3f goal = session.lastPlayerPosition + session.forward * session.distance;
            const auto wall = rays->castRay(from, goal + osg::Vec3f(0, 0, 60), terrainMask);
            if (wall.mHit)
                goal = wall.mHitPos - osg::Vec3f(0, 0, 60) - session.forward * 30.f;
            const auto floor = rays->castRay(goal + osg::Vec3f(0, 0, 60), goal - osg::Vec3f(0, 0, 100), terrainMask);
            const float placedDist = floor.mHit ? (floor.mHitPos - session.lastPlayerPosition) * session.forward : 0.f;
            if (floor.mHit && placedDist >= 45.f && floor.mHitNormal.z() >= .7f && clinchGround(floor.mHitPos))
            {
                session.direction = session.forward;
                session.distance = placedDist;
                // The original teleports. Here the same placement is a short glide
                // alongside the entry animation, so the opponent never visibly jumps.
                session.placeFrom = session.lastOpponentPosition;
                session.placeTo = floor.mHitPos;
                session.placeYawFrom = session.opponent.getRefData().getPosition().rot[2];
                session.placeTime = std::clamp((session.placeTo - session.placeFrom).length() / 450.f, .12f, .25f);
                session.placeAge = 0.f;
                session.placing = true;
            }
        }
        else
            session.age += dt;

        // A timed parry can be ineligible or lose its pending claim before
        // this update. The versus grind belongs to the committed pair only.
        if (session.phase <= 2)
            applyClinchGrind(session.player, session.grind.update(false, session.age, session.duration));

        const auto endContest = [&](bool won) {
            session.phase = won ? 3 : 4;
            session.age = 0.f;
            for (const MWWorld::Ptr& actor : { session.player, session.opponent })
            {
                actor.getClass().getCreatureStats(actor).mBrutalClinchVelocity = {};
                world->queueMovement(actor, {});
            }
            playerController.playPairedAnimation(won ? "brutal_clinch_win" : "brutal_clinch_lose");
            opponentController.playPairedAnimation(won ? "brutal_clinch_lose" : "brutal_clinch_win");
            resolveSwordClinch(won ? "win" : "lose", won ? "contest_complete" : "timeout");
            publishSwordClinch();
            {
                const double now = world->getTimeManager()->getSimulationTime();
                auto& pStats = session.player.getClass().getCreatureStats(session.player);
                auto& oStats = session.opponent.getClass().getCreatureStats(session.opponent);
                if (pStats.mBrutalClinchGlobalCooldown > 0.f)
                    pStats.mBrutalClinchCooldownUntil
                        = std::max(pStats.mBrutalClinchCooldownUntil, now + pStats.mBrutalClinchGlobalCooldown);
                if (pStats.mBrutalClinchCooldownPerTarget > 0.f)
                    oStats.mBrutalClinchCooldownUntil
                        = std::max(oStats.mBrutalClinchCooldownUntil, now + pStats.mBrutalClinchCooldownPerTarget);
            }
            if (won)
            {
                // Both exit clips have started, so they keep the armed animation set.
                auto& oStats = session.opponent.getClass().getCreatureStats(session.opponent);
                const double now = world->getTimeManager()->getSimulationTime();
                oStats.mBrutalNpcGuardRequested = false;
                oStats.mBrutalBlockRaised = false;
                oStats.mBrutalParry = false;
                oStats.mBrutalGuardBrokenUntil = std::max(oStats.mBrutalGuardBrokenUntil, now + 2.0);
                oStats.mBrutalGuardCooldownUntil = std::max(oStats.mBrutalGuardCooldownUntil, now + 2.0);
                session.opponentDisarmed = tryClinchDisarm(session.player, session.opponent, session.playerWeapon,
                    session.opponentWeapon, session.direction);
            }
            else
            {
                // Use the normal attributed health-hit sink once. The scoped
                // native flag distinguishes this authored loss from an incoming
                // third-party hit, so it cannot cancel its own loss animation.
                const auto player = session.player;
                const auto attacker = session.opponent;
                const auto weapon = session.opponentWeapon.getCellRef().getRefId();
                auto& pStats = player.getClass().getCreatureStats(player);
                const float lossDmg = clinchLossDamage(session.opponentWeapon, pStats.mBrutalClinchScaleLossDamage);
                struct LossDamageScope
                {
                    bool& flag;
                    explicit LossDamageScope(bool& value) : flag(value) { flag = true; }
                    ~LossDamageScope() { flag = false; }
                } lossDamage(pStats.mBrutalClinchApplyingLossDamage);
                world->addActorExternalVelocity(player, -session.direction * (400.f * 1.842655477f));
                player.getClass().onHit(player, { { "health", lossDmg } }, weapon, attacker, true, DamageSourceType::Melee);
            }
        };

        // DM's versus input handler aims from the player's eyes at the
        // opponent's animated chest throughout entry and contest. Levelling
        // the pitch loses that framing as the opponent leans into the pair.
        const float pairYaw = std::atan2(session.direction.x(), session.direction.y());
        osg::Vec3f playerLook(0.f, 0.f, pairYaw);
        if (session.phase <= 2)
        {
            const auto* playerAnimation = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(session.player));
            const auto* body = playerAnimation ? playerAnimation->getBodyAwarenessAnimation() : nullptr;
            const auto* opponentAnimation = world->getAnimation(session.opponent);
            const auto eye = body ? body->getBoneWorldMatrix("Bip01 Head") : std::nullopt;
            const auto chest = opponentAnimation ? opponentAnimation->getBoneWorldMatrix("Bip01 Spine2") : std::nullopt;
            if (eye && chest)
            {
                const osg::Vec3f direction = chest->getTrans() - eye->getTrans();
                const float horizontal = std::hypot(direction.x(), direction.y());
                if (horizontal > 1.f)
                    playerLook.set(
                        std::atan2(-direction.z(), horizontal), 0.f, std::atan2(direction.x(), direction.y()));
            }
        }
        if (session.phase == 1)
        {
            const float yaw = pairYaw;
            bool facing = true;
            if (session.placing)
            {
                session.placeAge = std::min(session.placeAge + dt, session.placeTime);
                const float x = session.placeAge / session.placeTime;
                const float eased = x * x * (3.f - 2.f * x);
                session.opponent = world->moveObject(
                    session.opponent, session.placeFrom + (session.placeTo - session.placeFrom) * eased, true);
                const float target = session.placeYawFrom
                    + std::remainder(yaw + osg::PIf - session.placeYawFrom, 2.f * osg::PIf) * eased;
                world->rotateObject(session.opponent,
                    osg::Vec3f(0, 0, std::remainder(target - session.opponent.getRefData().getPosition().rot[2], 2.f * osg::PIf)),
                    true);
                session.opponent.getClass().getCreatureStats(session.opponent).mBrutalClinchVelocity = {};
                session.lastOpponentPosition = session.opponent.getRefData().getPosition().asVec3();
                session.placing = session.placeAge < session.placeTime;
                session.settledFrames = 0;
                session.settledTime = 0.f;
            }
            for (const MWWorld::Ptr& actor : { session.player, session.opponent })
            {
                if (session.placing && actor == session.opponent)
                    continue;
                const float targetYaw = actor == session.player ? playerLook.z() : yaw + osg::PIf;
                const auto& position = actor.getRefData().getPosition();
                const float difference = std::remainder(targetYaw - position.rot[2], 2.f * osg::PIf);
                const float pitch = actor == session.player ? playerLook.x() - position.rot[0] : 0.f;
                facing = facing && std::abs(difference) < .035f && std::abs(pitch) < .035f;
                const float maxTurn = (actor == session.player ? 3.5f : 7.f) * dt;
                world->rotateObject(actor,
                    osg::Vec3f(std::clamp(pitch, -maxTurn, maxTurn), 0, std::clamp(difference, -maxTurn, maxTurn)),
                    true);
            }
            const osg::Vec3f playerPosition = session.player.getRefData().getPosition().asVec3();
            const osg::Vec3f opponentPosition = session.opponent.getRefData().getPosition().asVec3();
            // The previous combat movement can still be in an asynchronous
            // physics job when the parry claims the pair. Follow the player's
            // accepted position while it drains; never reposition either actor.
            session.opponentGoal = playerPosition + session.direction * session.distance;
            // Approach the reference spacing when the floor permits it. A
            // crowded street, slope or blocked step cannot invalidate a parry.
            const bool approaching = !session.placing && session.age < .65f && clinchGround(session.opponentGoal);
            osg::Vec3f correction = session.opponentGoal - opponentPosition;
            correction.z() = 0.f;
            const float distance = correction.normalize();
            auto& velocity = session.opponent.getClass().getCreatureStats(session.opponent).mBrutalClinchVelocity;
            // RefData contains accepted physics positions, not the worker's
            // pending step. A four-frame approach horizon damps that latency;
            // distance/dt overshot by a full 11 MW step at 20 FPS.
            velocity = approaching && distance > 2.f
                ? correction * std::min(220.f, distance / std::max(.15f, 4.f * dt)) : osg::Vec3f();
            const bool stationary = (playerPosition - session.lastPlayerPosition).length2() <= .25f * .25f
                && (opponentPosition - session.lastOpponentPosition).length2() <= .25f * .25f;
            if (!session.placing && (!approaching || distance <= 2.f) && facing && stationary)
            {
                ++session.settledFrames;
                session.settledTime += dt;
            }
            else
            {
                session.settledFrames = 0;
                session.settledTime = 0.f;
            }
            session.lastPlayerPosition = playerPosition;
            session.lastOpponentPosition = opponentPosition;
            // Require several accepted stationary samples after commanding zero.
            // This flushes pending locomotion before the remaining click grace.
            if (!session.placing && ((session.settledFrames >= 3 && session.settledTime >= std::max(.1f, 2.f * dt))
                || session.age >= .95f))
            {
                session.playerOrigin = playerPosition;
                session.opponentGoal = opponentPosition;
                session.phase = 2;
                velocity = {};
                // Placement is settled; the original clip and click window keep
                // running from contact, without replaying the entry grip keys.
            }
        }
        if (session.phase <= 2)
        {
            if (session.phase == 2)
            {
                const auto& position = session.player.getRefData().getPosition();
                const float maxTurn = 7.f * dt;
                world->rotateObject(session.player,
                    osg::Vec3f(std::clamp(playerLook.x() - position.rot[0], -maxTurn, maxTurn), 0.f,
                        std::clamp(
                            std::remainder(playerLook.z() - position.rot[2], 2.f * osg::PIf), -maxTurn, maxTurn)),
                    true);
            }
            if (session.age >= session.duration)
                endContest(session.clicks >= session.requiredClicks);
        }
        else
        {
            const std::string_view group = session.phase == 3 ? "brutal_clinch_win" : "brutal_clinch_lose";
            if (session.age >= std::max(.1f, clipLength(session.player, group)))
            {
                finishSwordClinch("complete", true);
                return;
            }
        }
        publishSwordClinch();
    }
}
