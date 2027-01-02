/*
 * OpenMW - The completely unofficial reimplementation of Morrowind
 *
 * This file (characterbrutalcombat.cpp) is part of the OpenMW package.
 *
 * OpenMW is distributed as free software: you can redistribute it
 * and/or modify it under the terms of the GNU General Public License
 * version 3, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * version 3 along with this program. If not, see
 * https://www.gnu.org/licenses/ .
 */

#include "character.hpp"
#include "characterbrutalinternal.hpp"

#include "brutaloptions.hpp"
#include "../mwphysics/playerkinetics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadgmst.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm/records.hpp>
#include <components/misc/rng.hpp>
#include <components/settings/values.hpp>

#include "../mwrender/animation.hpp"
#include "../mwrender/npcanimation.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/inventorystore.hpp"

#include "actorutil.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "movement.hpp"
#include "swordclinch.hpp"
#include "weapontype.hpp"

namespace MWMechanics::CharacterBrutal
{
    // Dark Messiah's sword combos, parry and kicks use one-handed melee weapons.
    bool isBrutalOneHanded(ESM::RefId weaponType)
    {
        return weaponType == ESM::WeaponType::ShortBladeOneHand || weaponType == ESM::WeaponType::LongBladeOneHand
            || weaponType == ESM::WeaponType::BluntOneHand || weaponType == ESM::WeaponType::AxeOneHand
            || (brutalStaffWeapon(weaponType) && brutalDmFirstPerson());
    }

    // A combo strike pushes in proportion to its keyvalue impactcoeff, anchored on the shield
    // bash (impactcoeff 2, config.lua bashPushSpeed 300) and capped at the kick's 460.
    // Dark Messiah sets mmplayer_rushattackpushfactor and mmplayer_pushfactor alike (400).
    float brutalComboPush(float impactCoeff)
    {
        return std::min(460.f, impactCoeff * 150.f);
    }
}

namespace MWMechanics
{
    ESM::RefId CharacterController::brutalAnimationWeaponType(ESM::RefId weaponType) const
    {
        // The staff viewmodel set replaces the one-handed group names, like the
        // shield set: every combo, kick and body group keeps its established name.
        if (brutalStaffWeapon(weaponType) && mPtr == getPlayer() && mAnimation && mAnimation->useBrutalStaffSet())
            return ESM::WeaponType::LongBladeOneHand;
        return weaponType;
    }

    void CharacterController::tryBeginInFlightAdrenalineCounter()
    {
        if (mPtr != getPlayer() || mWeapon.isEmpty())
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const auto& armed = stats.mPowerStrike;
        if (armed.token.empty() || armed.weapon.ptrOrEmpty() != mWeapon)
            return;
        const float reach = getMeleeWeaponReach(mPtr, mWeapon);
        const std::string_view swing = mAttackType == "slash" || mAttackType == "chop" || mAttackType == "thrust"
            ? std::string_view(mAttackType) : std::string_view("any");
        int contactPart = -1;
        const auto [victim, hitPos] = getHitContact(mPtr, reach + 42.f, &contactPart, swing);
        if (victim.isEmpty() || victim == mPtr || !victim.getClass().isActor()
            || victim.getClass().getCreatureStats(victim).isDead())
            return;

        float rawSpan = 0.22f;
        if (mAnimation && !mCurrentWeapon.empty())
        {
            const std::string prefix = mCurrentWeapon + ": " + getAttackAnimationType();
            const float maxAtk = mAnimation->getTextKeyTime(prefix + " max attack");
            const float hitT = mAnimation->getTextKeyTime(prefix + " hit");
            if (maxAtk >= 0.f && hitT > maxAtk)
                rawSpan = hitT - maxAtk;
        }
        const float weapSpeed = mWeapon.getType() == ESM::Weapon::sRecordId
            ? std::max(0.5f, mWeapon.get<ESM::Weapon>()->mBase->mData.mSpeed) : 1.f;
        // Match the normalized clash release speed (clamp(weapSpeed * 0.72, 0.62, 0.88)) so fast
        // blades still feel snappier than heavy claymores without outrunning physical counters.
        const float clashReleaseSpeed = std::clamp(weapSpeed * 0.72f, 0.62f, 0.88f);
        const float playerTimeToHit = std::clamp(rawSpan / clashReleaseSpeed, 0.16f, 0.45f);

        // Keep the player's attack kind in sync before selecting a context-aware counter.
        stats.mBrutalAttackKind = mAttackType == "chop" ? ESM::Weapon::AT_Chop
            : mAttackType == "thrust"                   ? ESM::Weapon::AT_Thrust
                                                        : ESM::Weapon::AT_Slash;

        // Enter release slow-motion clash immediately for any adrenaline melee strike aimed at
        // an enemy in range. Defer starting the NPC's counter animation by 1-2 frames until
        // slow-motion timescale (< 0.5x) actually engages so 0% of the guard crossfade or
        // counter windup burns at 1.0x full speed!
        stats.mBrutalPowerCounter = {};
        stats.mBrutalPowerCounter.token = armed.token;
        stats.mBrutalPowerCounter.target = MWWorld::SafePtr(victim);
        stats.mBrutalPowerCounter.weapon = MWWorld::SafePtr(mWeapon);
        mPendingAdrenalineCounter.reset();
        if (stats.mBrutalAdrenalineClashId != 0)
            endBrutalAdrenalineClash(mPtr, "cancelled");
        beginBrutalAdrenalineClash(mPtr, victim);
        if (shouldBeginBrutalAdrenalineReleaseCounter(mPtr, victim))
        {
            // Always defer to updatePendingAdrenalineCounter(duration) so the counter only starts
            // on a frame whose actual engine dt is already scaled down by slow-motion (<= 0.008s).
            // Starting on the exact frame Lua calls setSimulationTimeScale(0.10) would still advance
            // renderingSimulationTime by the pre-computed 1.0x dt (~16-33ms) at frame end, burning
            // 50-90% of the guard crossfade in a single visible snap frame!
            const auto world = MWBase::Environment::get().getWorld();
            stats.mBrutalAdrenalineClashCountered = true;
            auto& victimStats = victim.getClass().getCreatureStats(victim);
            victimStats.mBrutalExternalControlLock = std::max(victimStats.mBrutalExternalControlLock, 2);
            mPendingAdrenalineCounter = PendingAdrenalineCounter{
                MWWorld::SafePtr(victim),
                stats.mBrutalAdrenalineClashId,
                playerTimeToHit,
                world->getTimeManager()->getSimulationTime(),
            };
        }
    }

    void CharacterController::updatePendingAdrenalineCounter(float duration)
    {
        if (!mPendingAdrenalineCounter)
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const auto world = MWBase::Environment::get().getWorld();
        const double nowSim = world->getTimeManager()->getSimulationTime();
        const MWWorld::Ptr target = mPendingAdrenalineCounter->mTarget.ptrOrEmpty();
        if (mPtr != getPlayer() || stats.isDead()
            || stats.mBrutalAdrenalineClashId == 0
            || stats.mBrutalAdrenalineClashId != mPendingAdrenalineCounter->mClashId
            || target.isEmpty() || !target.isInCell()
            || target.getClass().getCreatureStats(target).isDead())
        {
            stats.mBrutalAdrenalineClashCountered = false;
            mPendingAdrenalineCounter.reset();
            return;
        }
        const float curScale = world->getTimeManager()->getSimulationTimeScale();
        const float elapsedSim = static_cast<float>(std::max(0.0, nowSim - mPendingAdrenalineCounter->mQueuedAtSim));
        // Wait until slow-motion is active AND the current frame is actually stepping at slow-mo dt
        // (<= 8ms sim, or >= 12ms elapsed sim on low-FPS slow-mo frames), with a bounded fallback if
        // slow-motion is disabled externally.
        const bool slowMoStepping = curScale < 0.5f && (duration <= 0.008f || elapsedSim >= 0.012f);
        if (!slowMoStepping && elapsedSim < 0.055f)
        {
            auto& victimStats = target.getClass().getCreatureStats(target);
            victimStats.mBrutalExternalControlLock = std::max(victimStats.mBrutalExternalControlLock, 2);
            return;
        }
        const auto pending = *std::exchange(mPendingAdrenalineCounter, std::nullopt);
        const float remainingHit = std::clamp(pending.mPlayerTimeToHit - elapsedSim, 0.14f, 0.45f);
        if (!executeBrutalAdrenalineReleaseCounter(mPtr, target, remainingHit))
        {
            stats.mBrutalAdrenalineClashCountered = false;
        }
        else
        {
            auto& victimStats = target.getClass().getCreatureStats(target);
            const bool guardActive = victimStats.mBrutalBlockRaised || victimStats.mBrutalNpcGuardRequested;
            victimStats.mBrutalExternalControlLock
                = std::max(victimStats.mBrutalExternalControlLock, guardActive ? 2 : 3);
        }
    }

    void CharacterController::resolveMeleeHit()
    {
        // Classic target/accuracy selection belongs to the windup's original prepareHit.
        // Authored multi-hit/fast events have no pending vanilla preparation and resolve here.
        if (!Settings::game().mBrutalMeleeGeometry && mReadyToHit)
        {
            refreshMeleeGuardContact(mPtr, mAttackVictim, mAttackHitPos, mAttackContactPart);
            return;
        }
        // Resolve once at the actual hit key. prepareHit captures charge and
        // starts the swish, but cannot lock in an earlier aim/target/blood point.
        mAttackContactPart=-1;
        const std::string_view swing = mAttackType == "slash" || mAttackType == "chop" || mAttackType == "thrust"
            ? std::string_view(mAttackType) : std::string_view("any");
        mAttackSuccess = mPtr.getClass().evaluateHit(mPtr, mAttackVictim, mAttackHitPos, &mAttackContactPart, swing);
        if (!Settings::game().mBrutalMeleeGeometry)
            refreshMeleeGuardContact(mPtr, mAttackVictim, mAttackHitPos, mAttackContactPart);
        // Replacement stamina pays the performed charge, regardless of the
        // accuracy roll. The success flag still prevents damage on a miss.
        if (!mAttackSuccess && !(mPtr == getPlayer() && Settings::game().mBrutalEnabled
                && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat))
            mAttackStrength = 0.f;
    }

    void CharacterController::applyMeleeImpact(int attackType, const std::string* swordKey)
    {
        if (mBrutalStrokeInterrupted)
            return;
        // This path has no sampled weapon trajectory. An aim query can supply
        // one fallback target, but cannot establish additional blade contacts.
        resolveMeleeHit();
        // Unequipping a broken weapon can synchronously reset the controller
        // inside hit(). Keep the target and point alive through damage and Lua.
        const MWWorld::Ptr victim = mAttackVictim;
        const osg::Vec3f position = mAttackHitPos;
        const auto& cls = mPtr.getClass();
        if (swordKey)
        {
            // Actor aim, reach, guard and accuracy belong to the hit key. A
            // confirmed target wins as usual. On an empty swing the rendered
            // blade can still find a wall *in this frame*. Wait for its sweep
            // before sending a miss to Lua, spending stamina or moving props.
            if (victim.isEmpty())
            {
                const auto& stats = cls.getCreatureStats(mPtr);
                mPendingSwordMiss.emplace(PendingSwordMiss{ *swordKey, mBrutalWallSwing, attackType, mAttackStrength,
                    mAttackWindUp, stats.mBrutalFastStrike, stats.mBrutalOffhandStrike, stats.mBrutalSlashRight });
                return;
            }
            ++mBrutalAcceptedStrikes;
            MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, *swordKey);
        }
        cls.hit(mPtr, mAttackStrength, mAttackWindUp, attackType, victim, position, mAttackSuccess, mAttackContactPart);
    }

    void CharacterController::finishSwordWallSweep(bool blocked)
    {
        if (!mPendingSwordMiss)
            return;
        const auto miss = std::exchange(mPendingSwordMiss, std::nullopt);
        if (blocked || miss->mSwing != mBrutalWallSwing || mBrutalStrokeInterrupted)
            return;
        const auto& cls = mPtr.getClass();
        auto& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead())
            return;

        ++mBrutalAcceptedStrikes;
        MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, miss->mTextKey);
        // Fast attacks clear these transient flags immediately after the key.
        const bool fast = std::exchange(stats.mBrutalFastStrike, miss->mFast);
        const bool left = std::exchange(stats.mBrutalOffhandStrike, miss->mLeft);
        const bool right = std::exchange(stats.mBrutalSlashRight, miss->mSlashRight);
        cls.hit(mPtr, miss->mStrength, miss->mWindUp, miss->mAttackType, {}, {}, true, -1);
        stats.mBrutalSlashRight = right;
        stats.mBrutalOffhandStrike = left;
        stats.mBrutalFastStrike = fast;
    }

    bool CharacterController::brutalStaffSecondStrike() const
    {
        return mPtr == getPlayer() && mAnimation && mAnimation->useBrutalStaffSet() && brutalStaffWeapon(mWeaponTypeId);
    }

    bool CharacterController::hasBrutalOffhandDagger() const
    {
        if (!brutalDualWield() || mPtr != getPlayer() || !mAnimation || !brutalDmFirstPerson() || !mPtr.getClass().hasInventoryStore(mPtr))
            return false;
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        return left != inv.end() && left->getType() == ESM::Weapon::sRecordId
            && left->get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::ShortBladeOneHand;
    }

    void CharacterController::normalizeBrutalDualDaggers()
    {
        // A second short blade lives in the left slot only beside a first one. Equipment
        // can change through the UI, scripts or combat, so keep the rule in one place.
        if (mPtr != getPlayer() || !mPtr.getClass().hasInventoryStore(mPtr))
            return;
        auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto isShortBlade = [](const MWWorld::ConstPtr& item) {
            return item.getType() == ESM::Weapon::sRecordId
                && item.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::ShortBladeOneHand;
        };
        const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (left == inv.end() || left->getType() != ESM::Weapon::sRecordId)
            return;
        const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (!brutalDualWield() || !brutalDmFirstPerson() || !isShortBlade(*left) || (right != inv.end() && !isShortBlade(*right)))
            inv.unequipSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        else if (right == inv.end())
        {
            const auto moved = inv.unequipSlot(MWWorld::InventoryStore::Slot_CarriedLeft, false);
            inv.equip(MWWorld::InventoryStore::Slot_CarriedRight, moved);
        }
    }

    void CharacterController::prepareBrutalCombo()
    {
        mAnimation->disable(mCurrentWeapon);
        mReadyToHit = false;
        mBrutalChargedHold = mBrutalGuardCharge = false;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        resetBrutalFastContinuation();
        mUpperBodyState = UpperBodyState::WeaponEquipped;
        mAttackVictim = {};
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
    }

    bool CharacterController::canBrutalRush() const
    {
        const auto world = MWBase::Environment::get().getWorld();
        if (mPtr != getPlayer() || !Settings::game().mDarkMessiahComboAttacks || !brutalDmFirstPerson()
            || !mAnimation || mBrutalCombo != BrutalCombo::None || !mBrutalSprinting || mInJump
            || !world->isOnGround(mPtr) || world->isSwimming(mPtr) || world->isFlying(mPtr)
            || !mAnimation->hasAnimation("brutal_rush"))
            return false;
        // A missing two-handed clip must never fall back to the sword underneath.
        return CharacterBrutal::isBrutalOneHanded(mWeaponTypeId)
            || (usesBrutalPairedWeapon()
                && mAnimation->activeSourceHasTextKey("brutal_rush: start", "brutal_rush: brutal paired grip"));
    }

    bool CharacterController::startBrutalRush()
    {
        if (!canBrutalRush())
            return false;
        // A charge begun before the sprint can still be held overhead.
        // Follow the authored transfer into the cut instead of crossing the wrists.
        const bool fromHigh = mBrutalNeutralAttack && usesBrutalPairedWeapon()
            && mAnimation->activeSourceHasTextKey("brutal_rush: start", "brutal_rush: high start");
        MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
        prepareBrutalCombo();
        playBlendedAnimation("brutal_rush", Priority_Knockdown, MWRender::BlendMask_All, true, 1.f,
            fromHigh ? "high start" : "start", "stop", 0.f, 0);
        mBrutalCombo = BrutalCombo::Rush;
        if (isBrutalHalberd() || usesBrutalPairedWeapon())
        {
            ++mBrutalWallSwing;
            mBrutalWallBodyHit = false;
        }
        if (canUseWeaponSweep())
        {
            const bool pairedRush = brutalPairedWeapon(mWeaponTypeId);
            const bool overhead = mWeaponTypeId == ESM::WeaponType::BluntTwoClose;
            SweepStrokeParams params;
            params.mGroup = "brutal_rush";
            params.mAttackType = overhead ? ESM::Weapon::AT_Chop : ESM::Weapon::AT_Slash;
            params.mComboMultiplier = pairedRush ? 1.f : (.5f / 1.5f);
            params.mComboPush = pairedRush ? CharacterBrutal::brutalComboPush(1.5f) : 0.f;
            params.mWindowStart = mAnimation->getTextKeyTime("brutal_rush: swing");
            params.mSlashRight = pairedRush && mWeaponTypeId == ESM::WeaponType::AxeTwoHand;
            params.mRush = true;
            params.mShieldRush = hasVisibleCarriedShield();
            params.mUseInventorySlot = false;
            beginMeleeStroke(buildSweepStroke(params));
        }
        mBrutalComboRelease = true;
        mBrutalRushPushes = 0;
        mBrutalRushLastZ = mPtr.getRefData().getPosition().pos[2];
        // Carry the run through the shoulder transfer until the drive impulse.
        const bool staffSet = mAnimation && mAnimation->useBrutalStaffSet() && brutalStaffWeapon(mWeaponTypeId);
        if (staffSet || brutalPairedWeapon(mWeaponTypeId))
            mPtr.getClass().getCreatureStats(mPtr).mBrutalRushing = true;
        captureBrutalAttackStealth();
        MWBase::Environment::get().getWorld()->breakInvisibility(mPtr);
        return true;
    }

    void CharacterController::updateBrutalRushMotion(float from, float to)
    {
        if (mBrutalCombo != BrutalCombo::Rush || to <= from)
            return;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        const bool shield = left != inventory.end() && left->getType() == ESM::Armor::sRecordId
            && updateCarriedLeftVisible(mWeaponTypeId);
        const bool daggers = isBrutalDaggerSet();
        const bool staff = mWeaponTypeId == ESM::WeaponType::BluntTwoWide
            && mAnimation && mAnimation->useBrutalStaffSet();
        struct Push
        {
            const char* mKey;
            float mLead;
            float mStrength;
        };
        // Source event 2136 is separate from swing (2107) and contact (2102/2139).
        // Recipe 38 already preserves the latter clocks. Recover the missing
        // movement markers relative to them so existing imports remain usable.
        Push pushes[] = {
            { "brutal_rush: swing", staff ? -1.f / 30.f : shield || daggers ? -2.f / 30.f : -2.f / 24.f, 500.f },
            { "brutal_rush: swing2", daggers ? 2.f / 30.f : staff || shield ? -2.f / 30.f : -2.f / 24.f,
                daggers ? 200.f : staff ? 450.f : 500.f },
        };
        // The spear plants on start and drives its single thrust on swing.
        // The halberd shares the weapon type, but has two distinct cuts.
        if (isBrutalHalberd())
        {
            pushes[0] = { "brutal_rush: swing", 0.f, 500.f };
            pushes[1] = { "brutal_rush: swing2", 0.f, 450.f };
        }
        else if (mWeaponTypeId == ESM::WeaponType::SpearTwoWide && mAnimation && mAnimation->useBrutalStaffSet())
        {
            pushes[0] = { "brutal_rush: start", 0.f, 180.f };
            pushes[1] = { "brutal_rush: swing", 0.f, 380.f };
        }
        // Text-key lookup can also see swing2 on the underlying sword set.
        const unsigned strokes = brutalPairedWeapon(mWeaponTypeId) ? 1 : 2;
        for (unsigned i = 0; i < strokes; ++i)
        {
            const float marker = mAnimation->getTextKeyTime(pushes[i].mKey);
            const float at = marker + pushes[i].mLead;
            if (marker < 0.f || at < from || at > to || (mBrutalRushPushes & (1u << i)))
                continue;
            mBrutalRushPushes |= 1u << i;
            // These are planted-foot lunges, not air acceleration. Consume a
            // missed marker too, so landing cannot replay a skipped impulse.
            const auto world = MWBase::Environment::get().getWorld();
            if (mInJump || !world->isOnGround(mPtr) || world->isSwimming(mPtr) || world->isFlying(mPtr))
                continue;
            const float yaw = mPtr.getRefData().getPosition().rot[2];
            // Let the collision solver follow the floor. Even a small upward
            // component skips its ground probe and launches a downhill rush.
            const osg::Vec3f impulse(std::sin(yaw), std::cos(yaw), 0.f);
            mPtr.getClass().getCreatureStats(mPtr).mBrutalRushing = true;
            world->addActorExternalVelocity(mPtr, impulse * (pushes[i].mStrength * MWPhysics::PlayerKinetics::DmScale));
        }
    }

    bool CharacterController::updateBrutalCombo(bool freshPress)
    {
        if (mPtr != getPlayer() || !Settings::game().mDarkMessiahComboAttacks || !brutalDmFirstPerson() || !mAnimation)
        {
            cancelBrutalCombo();
            return false;
        }
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const CreatureStats& stats = mPtr.getClass().getCreatureStats(mPtr);
        static const std::string rush = "brutal_rush";
        static const std::string fall = "brutal_fallattack";
        if (mBrutalComboRelease && !getAttackingOrSpell())
            mBrutalComboRelease = false;
        const bool onGround = world->isOnGround(mPtr);
        const bool swimming = world->isSwimming(mPtr);
        const bool oneHanded = CharacterBrutal::isBrutalOneHanded(mWeaponTypeId);
        const bool paired = usesBrutalPairedWeapon();
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const bool armed = stats.getDrawState() == DrawState::Weapon && (oneHanded || paired)
            && equipped != inventory.end() && *equipped == mWeapon
            && !stats.isDead() && !swimming && !world->isFlying(mPtr)
            && (mHitState == CharState_None || mHitState == CharState_Block);
        if ((mBrutalCombo != BrutalCombo::None || mBrutalFallPreview) && !armed)
        {
            cancelBrutalCombo();
            return false;
        }
        // A combo owns the arms before updateWeapon reaches its ordinary
        // bounce check. Consume the last rendered contact before another hit.
        if (armed && (mBrutalCombo == BrutalCombo::Rush || mBrutalCombo == BrutalCombo::FallStrike)
            && (isBrutalHalberd() || (paired && mBrutalCombo == BrutalCombo::Rush)) && brutalBounce())
            return true;
        // A new jump can start as the previous strike ends. Recheck combo
        // eligibility immediately, before the ordinary attack starts a windup.
        if ((mBrutalCombo == BrutalCombo::Rush && !mAnimation->isPlaying(rush))
            || (mBrutalCombo == BrutalCombo::FallStrike && !mAnimation->isPlaying(fall)))
            cancelBrutalCombo();
        const float z = mPtr.getRefData().getPosition().pos[2];
        switch (mBrutalCombo)
        {
            case BrutalCombo::None:
                if (mBrutalComboRelease && armed)
                    return true; // A held combo input cannot start an ordinary windup either.
                if (!armed || mBrutalComboRelease || isBrutalShieldBlocking()
                    || mAnimation->isPlaying("brutal_kick1h") || mAnimation->isPlaying("brutal_kick1h_low"))
                {
                    cancelBrutalCombo();
                    return false;
                }
                // Airborne heavy windups (including a charge begun on the
                // ground) enter the falling attack before considering a rush.
                // Grounded sprint clicks keep the ordinary fast-attack path.
                // A requested jump sets mInJump before the physics step has
                // left the floor. Wait for actual air contact so a later
                // still-grounded sample cannot be mistaken for a landing.
                if (!onGround && mAnimation->hasAnimation(fall))
                {
                    if (paired && !mAnimation->activeSourceHasTextKey(
                                      "brutal_fallattack: start", "brutal_fallattack: brutal paired grip"))
                        return false;
                    const bool charging = mUpperBodyState == UpperBodyState::AttackWindUp
                        || mBrutalFast == BrutalFast::Transition || mBrutalFast == BrutalFast::TransitionHold;
                    // Show the airborne preparation from the first press, while
                    // the ordinary windup underneath still decides click strength
                    // and direction. It cannot hit until heavy input is accepted.
                    // The four-strike sets also finish a tap overhead. Keep the
                    // current raise, but never award a heavy falling hit for it.
                    if (freshPress && mUpperBodyState == UpperBodyState::WeaponEquipped
                        && mBrutalFast == BrutalFast::None && !stats.mBrutalBlockRequested)
                    {
                        playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f,
                            "start", "loop start", 0.f, 0);
                        mBrutalFallPreview = true;
                    }
                    const bool strikes = usesBrutalStrikeSet();
                    const bool charged = mBrutalChargedHold || (charging && mBrutalUseHeld >= brutalChargeThreshold());
                    const bool tap = strikes && mBrutalFallPreview && charging && brutalFastAvailable()
                        && !getAttackingOrSpell() && !mBrutalChargedHold;
                    if (!tap && (!charging || !charged || (!getAttackingOrSpell() && !mBrutalChargedHold)))
                    {
                        if (mBrutalFallPreview && !getAttackingOrSpell())
                            cancelBrutalCombo();
                        return false;
                    }
                    MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                    prepareBrutalCombo();
                    if (strikes)
                    {
                        // A held landing must keep the same overhead pose, even
                        // when the jump started in a lateral or forward windup.
                        mBrutalNeutralAttack = true;
                        mAttackType = "chop";
                        mPtr.getClass().getCreatureStats(mPtr).mBrutalSlashRight = false;
                    }
                    mBrutalFallQuick = tap;
                    if (tap || isBrutalHalberd())
                    {
                        ++mBrutalWallSwing;
                        mBrutalWallBodyHit = false;
                        mBrutalStrokeInterrupted = false;
                    }
                    // Falling_Attack_In_Sword: attacking in the air raises the weapon over the head.
                    mBrutalCombo = BrutalCombo::FallRaise;
                    if (!mBrutalFallPreview)
                        playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f, "start",
                            "loop start", 0.f, 0);
                    else if (!mAnimation->isPlaying(fall))
                    {
                        playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f,
                            "loop start", "loop stop", 0.f, std::numeric_limits<uint32_t>::max());
                        mBrutalCombo = BrutalCombo::FallHold;
                    }
                    // Continue the preview clock rather than replaying its raise.
                    mBrutalFallPreview = false;
                    mBrutalFallPeakZ = z;
                    mBrutalFallReleased = !getAttackingOrSpell();
                }
                else
                {
                    if (mBrutalFallPreview)
                        cancelBrutalCombo();
                    return false;
                }
                mBrutalComboRelease = true;
                captureBrutalAttackStealth();
                world->breakInvisibility(mPtr);
                return true;
            case BrutalCombo::Rush:
            case BrutalCombo::FallStrike:
                return true;
            case BrutalCombo::FallRaise:
            case BrutalCombo::FallHold:
                mBrutalFallPeakZ = std::max(mBrutalFallPeakZ, z);
                mBrutalFallReleased = mBrutalFallReleased || !getAttackingOrSpell();
                // The authored raise can be longer than a standing jump. Preserve
                // its last frames instead of seeking straight to the overhead pose.
                if (onGround && mBrutalCombo == BrutalCombo::FallRaise && mAnimation->isPlaying(fall)
                    && usesBrutalStrikeSet())
                    return true;
                if (onGround && !mBrutalFallReleased)
                {
                    // Landing with Use still held returns to the captured
                    // ordinary charged direction without emitting a strike.
                    MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                    cancelBrutalCombo();
                    mBrutalComboRelease = false;
                    if (!startBrutalChargedHold())
                    {
                        // Custom arm sets may have no authored charged idle.
                        // Retain their full windup pose until the button releases.
                        MWRender::Animation::AnimPriority priority(Priority_Weapon);
                        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
                        const std::string maximum = getAttackAnimationType() + " max attack";
                        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false,
                            1.f, maximum, maximum, 0.f, 0);
                        mUpperBodyState = UpperBodyState::AttackWindUp;
                    }
                    return true;
                }
                // A queued release still finishes the minimum raise; landing
                // may commit it immediately, but never substitutes for Use up.
                if (mBrutalFallReleased && (onGround || mBrutalCombo == BrutalCombo::FallHold
                        || !mAnimation->isPlaying(fall)))
                {
                    // Falling_Attack_Out_Sword: explicitly released attack.
                    mAnimation->disable(fall);
                    playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, true, 1.f, "out start",
                        "stop", 0.f, 0);
                    mBrutalCombo = BrutalCombo::FallStrike;
                    if (canUseWeaponSweep())
                    {
                        const bool hasShield = hasVisibleCarriedShield();
                        const float swingTime = mAnimation->getTextKeyTime(fall + ": swing");
                        SweepStrokeParams params;
                        params.mGroup = fall;
                        params.mAttackType = ESM::Weapon::AT_Chop;
                        params.mComboMultiplier = mBrutalFallQuick ? (.7f / 1.5f) : (hasShield ? 1.f : 2.f / 1.5f);
                        params.mComboPush = mBrutalFallQuick ? 0.f : CharacterBrutal::brutalComboPush(hasShield ? 15.f : 2.f);
                        params.mWindowStart
                            = swingTime >= 0.f ? swingTime : mAnimation->getTextKeyTime(fall + ": out start");
                        params.mFast = mBrutalFallQuick;
                        params.mFalling = !mBrutalFallQuick;
                        params.mUseInventorySlot = false;
                        beginMeleeStroke(buildSweepStroke(params));
                    }
                }
                else if (mBrutalCombo == BrutalCombo::FallRaise && !mAnimation->isPlaying(fall))
                {
                    playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f, "loop start",
                        "loop stop", 0.f, std::numeric_limits<uint32_t>::max());
                    mBrutalCombo = BrutalCombo::FallHold;
                }
                return true;
        }
        return false;
    }

    bool CharacterController::brutalChargedAvailable() const
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        // The fast-chain option only controls short clicks. Imported heavy
        // directions, source clocks and held poses remain part of the arm set.
        return mPtr == getPlayer() && mAnimation && brutalDmFirstPerson()
            && (mCurrentWeapon == "weapononehand" || usesBrutalPairedWeapon()) && !stats.mBrutalSlideAttack
            && brutalActiveKey("fasta start");
    }

    bool CharacterController::brutalFastAvailable() const
    {
        return Settings::game().mBrutalFastAttacks && brutalChargedAvailable();
    }

    void CharacterController::chooseBrutalChargedAttack()
    {
        // Spears thrust on either longitudinal step and standing still. Other sets use the
        // source _T and _B swings. Sideways stays the established mapping that the limb cuts rely on.
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const float* move = mPtr.getClass().getMovementSettings(mPtr).mPosition;
        mBrutalNeutralAttack = false;
        if (mBrutalFallPreview && usesBrutalStrikeSet())
        {
            mBrutalNeutralAttack = true;
            mAttackType = "chop";
            stats.mBrutalSlashRight = false;
            return;
        }
        if (canBrutalRush() && !brutalActiveKey("brutal spear grip"))
        {
            // Each rush starts on its held frame, independent of the side-swap option.
            mBrutalNeutralAttack = mWeaponTypeId == ESM::WeaponType::BluntTwoClose;
            mAttackType = mBrutalNeutralAttack ? "chop" : "slash";
            stats.mBrutalSlashRight = mWeaponTypeId == ESM::WeaponType::AxeTwoHand;
            return;
        }
        // Sideways takes priority on diagonal movement (matching Dark Messiah) rather than
        // falling through to the stationary neutral power attack.
        if (std::abs(move[0]) > 0.2f)
            mAttackType = "slash";
        else if (std::abs(move[1]) > 0.2f)
            mAttackType = move[1] > 0.f && !brutalActiveKey("brutal spear grip") ? "chop" : "thrust";
        else if (brutalActiveKey("brutal spear grip"))
            mAttackType = "thrust";
        else if (brutalActiveKey("neutral start"))
        {
            mBrutalNeutralAttack = true;
            // first_basic.qct: the sword's neutral swing is lateral (impactdirY +1, cutheadflag 1),
            // the dagger and staff ones come down and forward.
            const bool lateral = !usesBrutalStrikeSet() && !isBrutalChainStaff() && !isBrutalDaggerSet();
            mAttackType = lateral ? "slash" : "chop";
            stats.mBrutalSlashRight = lateral;
            return;
        }
        const bool selectSlashRight = Settings::game().mBrutalSwapSideAttacks
            ? move[0] > .1f : move[0] < -.1f;
        stats.mBrutalSlashRight = mAttackType == "slash" && selectSlashRight
            && brutalActiveKey("slashright start");
    }

    bool CharacterController::brutalActiveKey(const std::string& key) const
    {
        // The staff and dagger sets load over the sword's, so a section the top set lacks must
        // not resolve to the sword's clip underneath.
        return mAnimation->activeSourceHasTextKey(mCurrentWeapon + ": chop start", mCurrentWeapon + ": " + key);
    }

    bool CharacterController::isBrutalDaggerSet() const
    {
        return brutalActiveKey("fastendb start") && brutalActiveKey("faste start");
    }

    bool CharacterController::usesBrutalStrikeSet() const
    {
        return brutalActiveKey("brutal four strikes");
    }

    float CharacterController::brutalChargeThreshold() const
    {
        // mm_player_mintime_to_bigslash after time scaling. A single short
        // blade gets dagger timing only when the new set is actually mounted.
        return mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand && (isBrutalDaggerSet() || usesBrutalStrikeSet())
            ? .18f
            : .36f;
    }

    bool CharacterController::isBrutalChainStaff() const
    {
        return brutalActiveKey("fastendb start") && !brutalActiveKey("faste start") && !usesBrutalStrikeSet();
    }

    bool CharacterController::usesBrutalPairedWeapon() const
    {
        return mAnimation && mPtr == getPlayer() && brutalDmFirstPerson() && brutalPairedWeapon(mWeaponTypeId)
            && brutalActiveKey("brutal paired grip");
    }

    bool CharacterController::isBrutalHalberd() const
    {
        return mWeaponTypeId == ESM::WeaponType::SpearTwoWide && brutalActiveKey("brutal halberd grip");
    }

    bool CharacterController::isBrutalWallWeapon() const
    {
        return mWeaponTypeId == ESM::WeaponType::LongBladeOneHand || mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand
            || usesBrutalPairedWeapon() || isBrutalChainStaff()
            || isBrutalHalberd();
    }

    void CharacterController::startBrutalFastClip(const std::string& key, BrutalFast phase)
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        std::string start = key + " start";
        float startPoint = 0.f;
        const bool spear = mWeaponTypeId == ESM::WeaponType::SpearTwoWide && brutalActiveKey("brutal spear grip");
        if (spear && phase == BrutalFast::Attack)
        {
            // B and C recoil to shoulder height. A fresh click can also select C or D
            // from idle, or interrupt the descent at any point in the grace period.
            float height = 0.f;
            if ((mBrutalFast == BrutalFast::Attack || mBrutalFast == BrutalFast::End)
                && brutalActiveKey(mBrutalFastClip + " raised"))
            {
                height = 1.f;
                if (mBrutalFast == BrutalFast::End)
                {
                    const std::string end = mCurrentWeapon + ": fastend" + mBrutalFastClip.back();
                    const float lower = mAnimation->getTextKeyTime(end + " lower");
                    const float stop = mAnimation->getTextKeyTime(end + " stop");
                    if (stop > lower)
                        height = std::clamp((stop - mAnimation->getCurrentTime(mCurrentWeapon)) / (stop - lower), 0.f, 1.f);
                }
            }
            const bool lift = brutalActiveKey(key + " lift");
            const std::string entry = key + (lift ? " lift" : " lower");
            const float progress = lift ? height : 1.f - height;
            if (progress < 1.f && (lift || brutalActiveKey(entry)))
            {
                const std::string group = mCurrentWeapon + ": ";
                const float begin = mAnimation->getTextKeyTime(group + entry);
                const float ready = mAnimation->getTextKeyTime(group + start);
                const float stop = mAnimation->getTextKeyTime(group + key + " stop");
                if (begin < ready && ready < stop)
                {
                    start = entry;
                    startPoint = progress * (ready - begin) / (stop - begin);
                }
            }
        }
        if (phase == BrutalFast::Attack)
        {
            mBrutalStrokeInterrupted = false;
            stats.mBrutalPowerCounter = {};
            mBrutalFastClip = key;
            // Announce the authored stroke before its impact, rather than
            // leaving defenders to react to the preceding combo's hit key.
            for (const auto& [name, kind] : std::array<std::pair<const char*, int>, 4>{ {
                     { "chop", 0 }, { "slash", 1 }, { "slashright", 1 }, { "thrust", 2 } } })
                if (brutalActiveKey(key + " " + name + " hit") || brutalActiveKey(key + " " + name + " hit left"))
                {
                    stats.mBrutalAttackKind = kind;
                    break;
                }
        }
        const bool sliding = stats.mBrutalSlidePhase != 0;
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        // A queued continuation starts on the last pose of the preceding
        // stroke. Do not select an intervening idle as the blend source.
        const bool strikes = usesBrutalStrikeSet();
        std::optional<MWRender::Animation::ScopedDeferActiveGroupReset> join;
        if (strikes || spear)
            join.emplace(*mAnimation);
        const float speed = phase == BrutalFast::Attack && !strikes && usesBrutalPairedWeapon() ? .86f : 1.f;
        mAnimation->disable(mCurrentWeapon);
        playBlendedAnimation(mCurrentWeapon, priority,
            sliding ? MWRender::BlendMask_LeftArm | MWRender::BlendMask_RightArm : int(MWRender::BlendMask_All), false,
            speed, start, key + " stop", startPoint, 0);
        mBrutalFast = phase;
        if (phase == BrutalFast::Attack && canUseWeaponSweep())
        {
            int fastType = ESM::Weapon::AT_Slash;
            bool isSlashRight = false;
            bool isLeft = false;
            for (const auto& [name, at] : std::array<std::pair<const char*, int>, 4>{ {
                     { "chop", ESM::Weapon::AT_Chop }, { "slash", ESM::Weapon::AT_Slash },
                     { "slashright", ESM::Weapon::AT_Slash }, { "thrust", ESM::Weapon::AT_Thrust } } })
            {
                if (brutalActiveKey(key + " " + name + " hit"))
                {
                    fastType = at;
                    isSlashRight = std::string_view(name) == "slashright";
                    break;
                }
                if (brutalActiveKey(key + " " + name + " hit left"))
                {
                    fastType = at;
                    isSlashRight = std::string_view(name) == "slashright";
                    isLeft = true;
                    break;
                }
            }
            const float swingT = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + key + " swing");
            const float startT = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + key + " start");
            SweepStrokeParams params;
            params.mGroup = mCurrentWeapon;
            params.mAttackType = fastType;
            params.mComboMultiplier = .7f / 1.5f;
            params.mWindowStart = swingT >= 0.f ? swingT : (startT >= 0.f ? startT : -1.f);
            params.mOffhand = isLeft && hasBrutalOffhandDagger();
            params.mFast = true;
            params.mSlashRight = isSlashRight;
            mPtr.getClass().getCreatureStats(mPtr).mBrutalAttackKind = fastType;
            mAttackType = fastType == ESM::Weapon::AT_Thrust ? "thrust"
                : fastType == ESM::Weapon::AT_Chop         ? "chop"
                : isSlashRight                               ? "slashright"
                                                             : "slash";
            beginMeleeStroke(buildSweepStroke(params));
        }
    }

    void CharacterController::resetBrutalFastContinuation()
    {
        mBrutalFastGrace = 0.f;
        mBrutalFastResumeIndex = 0;
        mBrutalFastWindupIndex = 0;
        mBrutalSpearStrafe = 0;
    }

    int CharacterController::getBrutalSpearStrafe() const
    {
        if (mWeaponTypeId != ESM::WeaponType::SpearTwoWide)
            return 0;
        const auto* move = mPtr.getClass().getMovementSettings(mPtr).mPosition;
        if (std::abs(move[0]) <= std::abs(move[1]) + .2f)
            return 0;
        const int side = move[0] < 0.f ? -1 : 1;
        return Settings::game().mBrutalSwapSideAttacks ? -side : side;
    }

    void CharacterController::startBrutalFastNext()
    {
        // Dark Messiah's attack chains:
        // sword A B C D E B C D E..., daggers A B C D E A..., staff A B C D A...
        const int last = brutalActiveKey("faste start") ? 5 : 4;
        const bool dagger = isBrutalDaggerSet();
        const std::string side = mBrutalSpearStrafe < 0 ? "faststrafeleft" : "faststraferight";
        const bool spearSweep = mBrutalSpearStrafe != 0 && brutalActiveKey(side + " start");
        const bool spear = mWeaponTypeId == ESM::WeaponType::SpearTwoWide && brutalActiveKey("fastloopa start");
        const int previous = spear && !spearSweep && mBrutalFastIndex == 0 ? mBrutalLastSpearJab : mBrutalFastIndex;
        int next = previous + 1;
        if (next > last)
            next = last == 5 && !dagger ? 2 : 1;
        const bool spearLoop = spear && next == 1 && previous == last;
        if (spear && !spearSweep)
            mBrutalLastSpearJab = next;
        mBrutalFastIndex = next;
        resetBrutalFastContinuation();
        if (mBrutalFastQueued > 0)
            --mBrutalFastQueued;
        mReadyToHit = false;
        ++mBrutalWallSwing;
        mBrutalWallBodyHit = false;
        mAttackSuccess = false;
        mAttackVictim = MWWorld::Ptr();
        const char letter = static_cast<char>('a' + next - 1);
        const std::string attack = spearSweep ? side : spearLoop ? "fastloopa" : std::string("fast") + letter;
        startBrutalFastClip(attack, BrutalFast::Attack);
    }

    void CharacterController::startBrutalWindup()
    {
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        const std::string attack = getAttackAnimationType();
        mAnimation->disable(mCurrentWeapon);
        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false, 1.f,
            attack + " start", attack + " max attack", 0.f, 0);
        mBrutalFast = BrutalFast::None;
        mUpperBodyState = UpperBodyState::AttackWindUp;
    }

    bool CharacterController::startBrutalChargedHold()
    {
        if (!brutalChargedAvailable())
            return false;
        const std::string attack = getAttackAnimationType();
        if (!brutalActiveKey(attack + " hold start") || !brutalActiveKey(attack + " hold stop"))
            return false;
        const bool loop = brutalActiveKey(attack + " hold loop start")
            && brutalActiveKey(attack + " hold loop stop");
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        mAnimation->disable(mCurrentWeapon);
        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false, 1.f,
            attack + " hold start", attack + " hold stop", 0.f,
            loop ? std::numeric_limits<uint32_t>::max() : 0, loop);
        mBrutalFast = BrutalFast::None;
        mBrutalFastIndex = 0;
        mBrutalFastQueued = 0;
        mReadyToHit = false;
        mBrutalChargedHold = true;
        resetBrutalFastContinuation();
        mUpperBodyState = UpperBodyState::AttackWindUp;
        return true;
    }

    void CharacterController::updateBrutalFast(bool& animPlaying, float& complete)
    {
        if (mUpperBodyState != UpperBodyState::AttackEnd || mPtr != getPlayer()
            || mAnimation->isPlaying("brutal_kick1h") || mAnimation->isPlaying("brutal_kick1h_low"))
        {
            if (mActiveStroke.mActive && mActiveStroke.mFast)
                finalizeMeleeStroke(true);
            mBrutalFast = BrutalFast::None;
            mBrutalFastIndex = 0;
            mBrutalFastQueued = 0;
            mBrutalFastHeld = 0.f;
            mBrutalStrokeInterrupted = false;
            resetBrutalFastContinuation();
            return;
        }
        const bool button = getAttackingOrSpell();
        const bool interrupted = mBrutalStrokeInterrupted && mBrutalFast == BrutalFast::Attack;
        const bool pressed = button && !mBrutalFastButton && !interrupted;
        if (pressed && !mBrutalFastQueued)
            mBrutalSpearStrafe = getBrutalSpearStrafe();
        mBrutalFastButton = button;
        const float dt = MWBase::Environment::get().getFrameDuration();
        mBrutalFastHeld = pressed || !button ? 0.f : mBrutalFastHeld + dt;
        const bool dagger = isBrutalDaggerSet();
        const bool strikes = usesBrutalStrikeSet();
        const bool recoverBeforeCharge = strikes || isBrutalChainStaff();
        const bool charged = button && !interrupted && mBrutalFastHeld >= brutalChargeThreshold();
        const bool finished = !animPlaying || complete >= 1.f;
        const std::string group = mCurrentWeapon + ": ";
        const char letter = static_cast<char>('a' + std::max(mBrutalFastIndex, 1) - 1);
        // Side sweeps share the combo counter but always finish in middle guard.
        const bool sweep = mBrutalFastClip.starts_with("faststrafe");
        const std::string endKey = std::string("fastend") + ((!recoverBeforeCharge && !dagger) || sweep ? 'a' : letter);
        const bool hasEnd = (recoverBeforeCharge || dagger || mBrutalFastIndex == 1)
            && brutalActiveKey(endKey + " start");
        const auto refresh = [&] { animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete); };
        const auto fastPriority = [] {
            MWRender::Animation::AnimPriority priority(Priority_Weapon);
            priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
            return priority;
        };
        const auto finishChain = [&] {
            mBrutalStrokeInterrupted = false;
            mBrutalFast = BrutalFast::None;
            mBrutalFastIndex = 0;
            complete = 1.f;
        };

        switch (mBrutalFast)
        {
            case BrutalFast::Attack:
                if (pressed)
                {
                    // A long hammer stroke can span two clicks at the usual cadence.
                    // Keep the buffer short and clear it on a guard, hit or equipment change.
                    mBrutalFastQueued = std::min(mBrutalFastQueued + 1, strikes ? 2u : 1u);
                }
                // Never cut an authored stroke short when a queued press turns into a hold.
                if (charged && (finished || (!strikes && !dagger && !brutalActiveKey("fastloopa start"))))
                {
                    mBrutalFastQueued = 0;
                    if (recoverBeforeCharge)
                    {
                        if (hasEnd)
                        {
                            startBrutalFastClip(endKey, BrutalFast::Transition);
                            refresh();
                        }
                        else
                        {
                            mBrutalFast = BrutalFast::TransitionHold;
                            complete = 0.f;
                        }
                        return;
                    }
                    chooseBrutalChargedAttack();
                    if (dagger)
                    {
                        // State 0xa8: a dagger chain charges into the neutral swing whatever the keys.
                        mBrutalNeutralAttack = true;
                        mAttackType = "chop";
                        mPtr.getClass().getCreatureStats(mPtr).mBrutalSlashRight = false;
                    }
                    else if (startBrutalChargedHold())
                    {
                        // The sword enters its charged idle directly. Its MDL
                        // transition clips are not selected by the original handler.
                        refresh();
                        return;
                    }
                    const std::string transKey = std::string("trans") + letter;
                    if (brutalActiveKey(transKey + " start"))
                    {
                        startBrutalFastClip(transKey, BrutalFast::Transition);
                        refresh();
                    }
                    else
                    {
                        mBrutalFast = BrutalFast::TransitionHold;
                        complete = 0.f;
                    }
                    return;
                }
                if (!finished)
                    return;
                if (mBrutalFastQueued)
                {
                    captureBrutalAttackStealth();
                    MWBase::Environment::get().getWorld()->breakInvisibility(mPtr);
                    startBrutalFastNext();
                    refresh();
                }
                else
                {
                    // Keep the original recovery/idle and playback rate. For
                    // .35 seconds after this fast clip, a fresh click keeps the
                    // chain instead of being swallowed by its early end clip.
                    mBrutalFastGrace = .35f;
                    mBrutalFastResumeIndex = mBrutalFastIndex;
                    if (hasEnd)
                    {
                        startBrutalFastClip(endKey, BrutalFast::End);
                        refresh();
                    }
                    else
                        finishChain();
                }
                return;
            case BrutalFast::End:
            {
                if (pressed && mBrutalFastGrace > 0.f && mBrutalFastResumeIndex > 0)
                {
                    mBrutalFastIndex = mBrutalFastResumeIndex;
                    captureBrutalAttackStealth();
                    MWBase::Environment::get().getWorld()->breakInvisibility(mPtr);
                    startBrutalFastNext();
                    refresh();
                    return;
                }
                // Outside the added allowance, keep the original restart window on the original end clip's clock.
                // Dagger C/D can append the separately authored left-idle/item
                // recovery; that must not postpone the existing .6 threshold.
                const float restart = brutalActiveKey(endKey + " restart")
                    ? mAnimation->getTextKeyTime(group + endKey + " restart") : -1.f;
                const float restartStop = brutalActiveKey(endKey + " restart stop")
                    ? mAnimation->getTextKeyTime(group + endKey + " restart stop") : -1.f;
                const float now = mAnimation->getCurrentTime(mCurrentWeapon);
                const bool canRestart = (restart >= 0.f ? now >= restart : complete >= .6f)
                    && (restartStop < 0.f || now < restartStop);
                if (pressed && animPlaying && canRestart)
                {
                    mBrutalFastIndex = 0;
                    captureBrutalAttackStealth();
                    MWBase::Environment::get().getWorld()->breakInvisibility(mPtr);
                    startBrutalFastNext();
                    refresh();
                }
                else if (finished)
                    finishChain();
                return;
            }
            case BrutalFast::Transition:
            case BrutalFast::TransitionHold:
                if (recoverBeforeCharge)
                {
                    if (!button)
                    {
                        // Let go during the end clip: the chain simply ends with it.
                        if (mBrutalFast == BrutalFast::Transition && !finished)
                            mBrutalFast = BrutalFast::End;
                        else
                            finishChain();
                        return;
                    }
                    if (finished || mBrutalFast == BrutalFast::TransitionHold)
                    {
                        // Observed live: the end clip, then a fresh windup still under the button.
                        mBrutalFastIndex = 0;
                        chooseBrutalChargedAttack();
                        startBrutalWindup();
                        refresh();
                    }
                    return;
                }
                if (mBrutalFast == BrutalFast::Transition && finished)
                {
                    if (button && startBrutalChargedHold())
                    {
                        refresh();
                        return;
                    }
                    mBrutalFast = BrutalFast::TransitionHold;
                }
                if (button)
                {
                    complete = 0.f; // Keep holding the pose: the state ends only at the release.
                    return;
                }
                {
                    // Release: the charged swing's out section, as from a full windup.
                    if (mBrutalFast == BrutalFast::TransitionHold && startGroundFinisher())
                    {
                        refresh();
                        return;
                    }
                    if (mBrutalFast == BrutalFast::TransitionHold && startAdrenalineFinisher())
                    {
                        refresh();
                        return;
                    }
                    if (mBrutalFast == BrutalFast::TransitionHold && mPtr == getPlayer() && !mWeapon.isEmpty()
                        && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee)
                    {
                        const auto& powerStats = mPtr.getClass().getCreatureStats(mPtr);
                        if (!powerStats.mPowerStrike.token.empty()
                            && powerStats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon
                            && powerStats.mBrutalPowerCounter.token != powerStats.mPowerStrike.token)
                            tryBeginInFlightAdrenalineCounter();
                    }
                    const bool counteredAdrenalineClash
                        = mPtr == getPlayer() && mPtr.getClass().getCreatureStats(mPtr).mBrutalAdrenalineClashCountered;
                    if (mBrutalFast == BrutalFast::TransitionHold && !counteredAdrenalineClash && startBrutalRush())
                    {
                        refresh();
                        return;
                    }
                    const std::string attack = getAttackAnimationType();
                    mAnimation->disable(mCurrentWeapon);
                    playBlendedAnimation(mCurrentWeapon, fastPriority(), MWRender::BlendMask_All, false, 1.f,
                        attack + " max attack", attack + " max attack", 0.f, 0);
                    mBrutalFast = BrutalFast::None;
                    mBrutalFastIndex = 0;
                    mUpperBodyState = UpperBodyState::AttackRelease;
                    captureBrutalAttackStealth();
                    MWBase::Environment::get().getWorld()->breakInvisibility(mPtr);
                    prepareHit();
                    refresh();
                }
                return;
            case BrutalFast::None:
                return;
        }
    }

    namespace
    {
        bool rollSweepHitSuccess(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& weapon)
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const MWWorld::Class& cls = attacker.getClass();
            float chance = 100.f;
            if (cls.isNpc())
            {
                ESM::RefId weapskill = ESM::Skill::HandToHand;
                if (!weapon.isEmpty())
                    weapskill = weapon.getClass().getEquipmentSkill(weapon);
                const int skill = static_cast<int>(cls.getSkill(attacker, weapskill));
                chance = getHitChance(attacker, victim, skill);
            }
            else if (attacker.getType() == ESM::Creature::sRecordId)
            {
                chance = getHitChance(attacker, victim, attacker.get<ESM::Creature>()->mBase->mData.mCombat);
            }
            const bool rolledSuccess = Misc::Rng::roll0to99(world->getPrng()) < chance;
            return Settings::game().mMeleeContactAlwaysHits || rolledSuccess;
        }
    }

    bool CharacterController::canUseWeaponSweep(unsigned mount, const ESM::RefId& weaponTypeOverride) const
    {
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalMeleeGeometry || !mAnimation)
            return false;
        const auto* weaponAnim = dynamic_cast<const MWRender::WeaponActorAnimation*>(mAnimation);
        if (!weaponAnim)
            return false;
        if (getWeaponType(mWeaponTypeId)->mWeaponClass != ESM::WeaponType::Melee)
            return false;
        ESM::RefId effectiveType = weaponTypeOverride;
        if (effectiveType.empty() && !mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
            effectiveType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
        return weaponAnim->canSampleWeaponSweep(mount, effectiveType);
    }

    struct CharacterController::ScopedStrokeFlags
    {
        CreatureStats& mStats;
        bool mPrevFast;
        bool mPrevOffhand;
        bool mPrevSlashRight;
        bool mPrevSlide;
        bool mPrevRush;
        bool mPrevFall;
        bool mPrevShieldRush;
        float mPrevComboMult;

        ScopedStrokeFlags(CreatureStats& stats, const ActiveMeleeStroke& stroke)
            : mStats(stats)
            , mPrevFast(std::exchange(stats.mBrutalFastStrike, stroke.mFast))
            , mPrevOffhand(std::exchange(stats.mBrutalOffhandStrike, stroke.mOffhand))
            , mPrevSlashRight(std::exchange(stats.mBrutalSlashRight, stroke.mSlashRight))
            , mPrevSlide(std::exchange(stats.mBrutalSlideAttack, stroke.mSlideAttack))
            , mPrevRush(std::exchange(stats.mBrutalRushStrike, stroke.mRush))
            , mPrevFall(std::exchange(stats.mBrutalFallStrike, stroke.mFalling))
            , mPrevShieldRush(std::exchange(stats.mBrutalShieldRush, stroke.mShieldRush))
            , mPrevComboMult(std::exchange(stats.mBrutalComboMultiplier, stroke.mComboMultiplier))
        {
        }

        ~ScopedStrokeFlags()
        {
            mStats.mBrutalComboMultiplier = mPrevComboMult;
            mStats.mBrutalShieldRush = mPrevShieldRush;
            mStats.mBrutalFallStrike = mPrevFall;
            mStats.mBrutalRushStrike = mPrevRush;
            mStats.mBrutalSlideAttack = mPrevSlide;
            mStats.mBrutalSlashRight = mPrevSlashRight;
            mStats.mBrutalOffhandStrike = mPrevOffhand;
            mStats.mBrutalFastStrike = mPrevFast;
        }

        ScopedStrokeFlags(const ScopedStrokeFlags&) = delete;
        ScopedStrokeFlags& operator=(const ScopedStrokeFlags&) = delete;
    };

    bool CharacterController::hasVisibleCarriedShield() const
    {
        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return false;
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        return shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
            && updateCarriedLeftVisible(mWeaponTypeId);
    }

    CharacterController::ActiveMeleeStroke CharacterController::buildSweepStroke(const SweepStrokeParams& params) const
    {
        ActiveMeleeStroke stroke;
        stroke.mActive = true;
        stroke.mUseSweep = true;
        stroke.mGroup = params.mGroup;
        stroke.mAttackType = params.mAttackType;
        stroke.mStrength = params.mStrength;
        stroke.mWindUp = params.mWindUp;
        stroke.mComboMultiplier = params.mComboMultiplier;
        stroke.mComboPush = params.mComboPush;
        stroke.mWindowStart = params.mWindowStart;
        stroke.mOffhand = params.mOffhand;
        stroke.mSecondStroke = params.mSecondStroke;
        stroke.mFast = params.mFast;
        stroke.mSlashRight = params.mSlashRight;
        stroke.mRush = params.mRush;
        stroke.mFalling = params.mFalling;
        stroke.mShieldRush = params.mShieldRush;
        stroke.mHitKeySeen = params.mHitKeySeen;
        stroke.mMount = params.mOffhand ? 1u : 0u;
        if ((params.mOffhand || params.mUseInventorySlot) && mPtr.getClass().hasInventoryStore(mPtr))
        {
            auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto slot = inv.getSlot(params.mOffhand ? MWWorld::InventoryStore::Slot_CarriedLeft
                                                          : MWWorld::InventoryStore::Slot_CarriedRight);
            if (slot != inv.end() && slot->getType() == ESM::Weapon::sRecordId)
            {
                stroke.mWeapon = MWWorld::SafePtr(*slot);
                stroke.mWeaponType = slot->get<ESM::Weapon>()->mBase->mData.mType;
            }
        }
        else
        {
            stroke.mWeapon = mWeapon.isEmpty() ? MWWorld::SafePtr() : MWWorld::SafePtr(mWeapon);
            if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                stroke.mWeaponType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
        }
        return stroke;
    }

    CharacterController::ActiveMeleeStroke CharacterController::makeMeleeStroke(
        std::string group, int attackType, float strength, float windUp, bool offhand)
    {
        SweepStrokeParams params;
        params.mGroup = std::move(group);
        params.mAttackType = attackType;
        params.mStrength = strength;
        params.mWindUp = windUp;
        params.mOffhand = offhand;
        params.mUseInventorySlot = false;
        return buildSweepStroke(params);
    }

    CharacterController::ActiveMeleeStroke CharacterController::makeNpcActionMeleeStroke(
        float strength, float extraPush, bool secondStroke, float windowStart, bool hitKeySeen)
    {
        ActiveMeleeStroke stroke = makeMeleeStroke(mBrutalNpcActionGroup, mBrutalNpcStrikeType, strength, -1.f, false);
        stroke.mNpcAction = true;
        stroke.mSecondStroke = secondStroke;
        stroke.mNpcExtraPush = extraPush;
        if (!secondStroke && mBrutalApproach.jump())
            stroke.mComboMultiplier = 1.25f + std::clamp(mBrutalApproach.drop * .0035f, 0.f, .35f);
        stroke.mWindowStart = windowStart;
        stroke.mHitKeySeen = hitKeySeen;
        return stroke;
    }

    void CharacterController::beginMeleeStroke(ActiveMeleeStroke stroke)
    {
        if (mActiveStroke.mActive && !mActiveStroke.mFinalized)
            finalizeMeleeStroke(false, stroke.mRush && stroke.mSecondStroke);
        // All armed strokes use the same contact rules, including the second
        // hand and each separately authored strike. Fists stop at one body.
        if (!stroke.mWeaponType.empty())
        {
            if (mPtr == getPlayer())
                stroke.mAllowFollowThrough = true;
            else if (usesNpcMelee(mPtr))
            {
                // Scripted attacks without combat targets must not hit bystanders.
                std::vector<MWWorld::Ptr> enemies;
                mPtr.getClass().getCreatureStats(mPtr).getAiSequence().getCombatTargets(enemies);
                stroke.mAllowFollowThrough = enemies.size() > 1;
            }
        }
        stroke.mStrokeId = ++mBrutalWallSwing;
        if (mPtr.getRefData().getCustomData() && mPtr.getClass().isActor())
            ++mPtr.getClass().getCreatureStats(mPtr).mBrutalMeleeStrokeId;
        mBrutalWallBodyHit = false;
        mActiveStroke = std::move(stroke);
    }

    bool CharacterController::hasActiveStrokeSwingStarted() const
    {
        const bool pastStart = mActiveStroke.mHitKeySeen || mActiveStroke.mWindowStart < 0.f
            || (mAnimation && mAnimation->getCurrentTime(mActiveStroke.mGroup) >= mActiveStroke.mWindowStart - 0.005f);
        const bool jumpReady = !mActiveStroke.mNpcAction || mBrutalNpcAction != BrutalNpcAction::AttackJump
            || (mBrutalApproach.planted && MWBase::Environment::get().getWorld()->isOnGround(mPtr));
        return pastStart && jumpReady;
    }

    bool CharacterController::isBrutalChargedStrokeActive() const
    {
        // An NPC action arms its stroke with the clip, long before the blade moves. During that
        // windup a braced shield still owns the contact.
        return mActiveStroke.mActive && mActiveStroke.mUseSweep && !mActiveStroke.mFinalized
            && !mActiveStroke.mStopSweeping && !mActiveStroke.mHitKeySeen && !mActiveStroke.mPrimaryHitDone
            && Clinch::isCharged(mActiveStroke.mStrength, mActiveStroke.mComboMultiplier, mActiveStroke.mFast)
            && hasActiveStrokeSwingStarted()
            && !mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockAttackBracing;
    }

    void CharacterController::finalizeMeleeStroke(bool cancelled, bool preserveClash)
    {
        // Immediately disarm animation sweep state WITHOUT resetting swingId / wall-bounce recoil IK (H1).
        if (auto* weapAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation))
        {
            if (weapAnim->hasActiveWeaponSweep())
                weapAnim->disarmWeaponSweep();
        }
        if (!mActiveStroke.mActive && mActiveStroke.mFinalized)
        {
            mActiveStroke = {};
            if (cancelled && mPtr == getPlayer())
            {
                mPendingAdrenalineCounter.reset();
                endBrutalAdrenalineClash(mPtr, "cancelled");
            }
            return;
        }
        const ActiveMeleeStroke stroke = std::exchange(mActiveStroke, {});
        const auto queueDeferredAttackFastSecond = [&]() {
            if (!cancelled && stroke.mQueueAttackFastSecond && !stroke.mSecondStroke
                && mBrutalNpcAction == BrutalNpcAction::AttackFast && !mBrutalNpcActionHit2Done
                && mAnimation && mAnimation->isPlaying(mBrutalNpcActionGroup)
                && canUseWeaponSweep() && !mWeapon.isEmpty() && hasBrutalNpcActionWeapon())
            {
                beginMeleeStroke(makeNpcActionMeleeStroke(
                    0.55f, 0.f, true, mAnimation->getCurrentTime(mBrutalNpcActionGroup) + 0.04f));
            }
        };
        const MWWorld::Ptr strokeWeapon = stroke.mWeapon.ptrOrEmpty();
        const bool rushSecondPending = preserveClash
            || (stroke.mRush && !stroke.mSecondStroke && mBrutalCombo == BrutalCombo::Rush
                && !brutalPairedWeapon(mWeaponTypeId) && mAnimation && mAnimation->isPlaying("brutal_rush")
                && (mAnimation->getTextKeyTime("brutal_rush: hit2") >= 0.f
                    || mAnimation->getTextKeyTime("brutal_rush: swing2") >= 0.f));
        if (mPtr == getPlayer() && (!stroke.mPrimaryHitDone || cancelled || stroke.mWallBlocked)
            && (cancelled || stroke.mWallBlocked || !rushSecondPending))
            endBrutalAdrenalineClash(mPtr, cancelled ? "cancelled" : (stroke.mWallBlocked ? "wall" : "miss"));
        if (!stroke.mUseSweep || stroke.mFinalized || stroke.mPrimaryHitDone || stroke.mWallBlocked || cancelled)
        {
            queueDeferredAttackFastSecond();
            return;
        }
        if (!mPtr.getRefData().getCustomData())
            return;
        const MWWorld::Class& cls = mPtr.getClass();
        auto& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead())
            return;

        // Crosshair safety net ONLY for tiny loose props (e.g. cups on tables/shelves) or flat floor corpses
        // when the narrow blade arc passed slightly above them. Living actors are NEVER touched here.
        if (mPtr == getPlayer() && (stroke.mHitProps.empty() || stroke.mHitRagdolls.empty()))
        {
            auto world = MWBase::Environment::get().getWorld();
            const auto [eye, aim] = getMeleeAim(mPtr);
            const float baseReach = strokeWeapon.isEmpty()
                ? (world->getStore().get<ESM::GameSetting>().find("fCombatDistance")->mValue.getFloat()
                    * world->getStore().get<ESM::GameSetting>().find("fHandToHandReach")->mValue.getFloat())
                : getMeleeWeaponReach(mPtr, strokeWeapon);
            const float reach = baseReach + world->getHalfExtents(mPtr).y();
            const bool charged = isBrutalChargedAttack(mPtr, stroke.mStrength);
            const bool weak = isBrutalWeakMeleeStrike(mPtr);
            if (stroke.mHitRagdolls.empty() && Settings::game().mBrutalRagdoll)
            {
                const bool hit = world->applyMeleeRagdollHit(mPtr, strokeWeapon, stroke.mAttackType, stroke.mStrength,
                    charged, weak, stroke.mSlashRight, eye, aim, reach);
                if (!hit && stroke.mPendingRagdoll)
                {
                    const auto& p = *stroke.mPendingRagdoll;
                    const MWWorld::Ptr pTarget = p.mTarget.ptrOrEmpty();
                    if (!pTarget.isEmpty() && pTarget.isInCell() && pTarget.getRefData().isEnabled())
                    {
                        MeleeSweepHitInfo ragSweep;
                        ragSweep.mFromWeaponSweep = true;
                        ragSweep.mHasSweepSegment = true;
                        ragSweep.mSweepFrom = p.mSweepFrom;
                        ragSweep.mSweepTo = p.mSweepTo;
                        ragSweep.mSweepDirection = p.mSweepDir;
                        ragSweep.mContactNormal = p.mNormal;
                        world->applySingleMeleeRagdollHit(mPtr, strokeWeapon, pTarget, p.mPosition, p.mNormal, aim,
                            stroke.mAttackType, stroke.mStrength, charged, weak, stroke.mSlashRight, p.mHitPart,
                            &ragSweep);
                        if (Settings::game().mBrutalMeleeSweepDebug)
                            Log(Debug::Info) << "SWEEP_DEBUG: RAGDOLL_DEFERRED target="
                                             << pTarget.getCellRef().getRefId() << " part=" << p.mHitPart
                                             << " aimErr=" << p.mAimError;
                    }
                }
            }
            if (stroke.mHitProps.empty() && Settings::game().mBrutalDynamicProps)
                world->applyMeleePropHit(mPtr, strokeWeapon, stroke.mAttackType, stroke.mStrength, charged, weak,
                    stroke.mSlashRight, eye, aim, reach);
        }

        if (!stroke.mHitTextKey.empty())
            MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, stroke.mHitTextKey);
        if (mPtr == getPlayer())
            ++mBrutalAcceptedStrikes;

        {
            ScopedStrokeFlags scopedFlags(stats, stroke);
            MeleeSweepHitInfo missInfo;
            missInfo.mFromWeaponSweep = true;
            missInfo.mSkipEmptyWorldFallback = true;
            cls.hit(mPtr, stroke.mStrength, stroke.mWindUp, stroke.mAttackType, {}, {}, true, -1, false, nullptr, &missInfo);
        }

        if (Settings::game().mBrutalMeleeSweepDebug)
            Log(Debug::Info) << "SWEEP_DEBUG: MISS attacker=" << (mPtr == getPlayer() ? "player" : "npc")
                             << " stroke=" << stroke.mStrokeId << " group=" << stroke.mGroup
                             << " ragdolls=" << stroke.mHitRagdolls.size()
                             << " props=" << stroke.mHitProps.size();
        queueDeferredAttackFastSecond();
    }

    void CharacterController::onWeaponSweepSampled(
        std::uint64_t swing, const MWRender::WeaponSweepResult& result, bool wallBlocked)
    {
        if (!mActiveStroke.mUseSweep || !mActiveStroke.mActive || mActiveStroke.mFinalized
            || mActiveStroke.mStopSweeping || swing != mActiveStroke.mStrokeId || mBrutalStrokeInterrupted)
            return;

        struct FinalSweepGuard
        {
            CharacterController* self;
            std::uint64_t strokeId;
            bool armed;
            ~FinalSweepGuard()
            {
                if (armed && self->mActiveStroke.mActive && self->mActiveStroke.mStrokeId == strokeId
                    && self->mActiveStroke.mPendingFinalSweep && !self->mActiveStroke.mFinalized)
                {
                    self->finalizeMeleeStroke(false);
                }
            }
        } finalSweepGuard{ this, swing, mActiveStroke.mPendingFinalSweep };

        const auto handleWallBlocked = [&]() {
            if ((!mActiveStroke.mHitProps.empty() || !mActiveStroke.mHitRagdolls.empty())
                && !mActiveStroke.mHitTextKey.empty())
            {
                MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, mActiveStroke.mHitTextKey);
                mActiveStroke.mHitTextKey.clear();
            }
            mActiveStroke.mWallBlocked = true;
            mActiveStroke.mStopSweeping = true;
            mActiveStroke.mFinalized = true;
            if (mPtr.getClass().isActor())
                mPtr.getClass().getCreatureStats(mPtr).mBrutalPowerCounter = {};
            if (Settings::game().mBrutalMeleeSweepDebug && result.wallContact)
                Log(Debug::Info) << "SWEEP_DEBUG: WALL stroke=" << swing << " when=" << result.wallContact->when
                                 << " subSteps=" << result.subSteps << " segs=" << result.sweepSegments
                                 << " ms=" << result.sweepMilliseconds;
        };

        const auto containsSafeTarget = [](const std::vector<MWWorld::SafePtr>& list, const MWWorld::Ptr& target) {
            return std::any_of(
                list.begin(), list.end(), [&](const MWWorld::SafePtr& entry) { return entry.ptrOrEmpty() == target; });
        };
        const MWWorld::Ptr strokeWeapon = mActiveStroke.mWeapon.ptrOrEmpty();

        const bool hasWallBlock = wallBlocked || result.wallContact.has_value();
        if (hasWallBlock && result.actorContacts.empty())
        {
            const bool isFloorWall = result.wallContact && result.wallContact->normal.z() > 0.65f;
            const auto cancelWallBounceForRagdoll = [&]() {
                if (auto* npcAnim = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                    npcAnim->cancelSwordWallContact(swing);
                if (auto* weapAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation))
                    weapAnim->disarmWeaponSweep();
                mBrutalWallBodyHit = true;
            };
            if (mPtr == getPlayer() && Settings::game().mBrutalRagdoll && isFloorWall)
            {
                const bool hitDeadRagdoll = std::any_of(
                    mActiveStroke.mHitRagdolls.begin(), mActiveStroke.mHitRagdolls.end(), [](const auto& safe) {
                        const MWWorld::Ptr p = safe.ptrOrEmpty();
                        return !p.isEmpty() && (!p.getClass().isActor() || p.getClass().getCreatureStats(p).isDead());
                    });
                if (hitDeadRagdoll)
                {
                    // Follow-through after a corpse hit should not bounce off the floor underneath it.
                    cancelWallBounceForRagdoll();
                    if (!mActiveStroke.mHitTextKey.empty())
                    {
                        MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, mActiveStroke.mHitTextKey);
                        mActiveStroke.mHitTextKey.clear();
                    }
                    mActiveStroke.mPrimaryHitDone = true;
                    mActiveStroke.mStopSweeping = true;
                    mActiveStroke.mFinalized = true;
                    if (mPtr.getClass().isActor())
                        mPtr.getClass().getCreatureStats(mPtr).mBrutalPowerCounter = {};
                    return;
                }
                const auto [eye, aimDir] = getMeleeAim(mPtr);
                if (!mActiveStroke.mPendingRagdoll && !result.ragdollContacts.empty())
                {
                    const MWRender::SweepContact* bestRc = nullptr;
                    float bestAimErr = std::numeric_limits<float>::infinity();
                    for (const auto& rc : result.ragdollContacts)
                    {
                        if (rc.target.isEmpty() || containsSafeTarget(mActiveStroke.mHitRagdolls, rc.target))
                            continue;
                        const osg::Vec3f d = rc.position - eye;
                        const float along = std::max(0.f, d * aimDir);
                        const float err = (rc.position - (eye + aimDir * along)).length();
                        if (err < bestAimErr)
                        {
                            bestAimErr = err;
                            bestRc = &rc;
                        }
                    }
                    if (bestRc)
                    {
                        ActiveMeleeStroke::PendingRagdollContact pending;
                        pending.mTarget = MWWorld::SafePtr(bestRc->target);
                        pending.mPosition = bestRc->position;
                        pending.mNormal = bestRc->normal;
                        pending.mSweepFrom = bestRc->sweepFrom;
                        pending.mSweepTo = bestRc->sweepTo;
                        pending.mSweepDir = bestRc->sweepDir;
                        pending.mHitPart = bestRc->hitPart;
                        pending.mAimError = bestAimErr;
                        mActiveStroke.mPendingRagdoll = std::move(pending);
                    }
                }
                if (mActiveStroke.mPendingRagdoll)
                {
                    auto world = MWBase::Environment::get().getWorld();
                    const float baseReach = strokeWeapon.isEmpty()
                        ? (world->getStore().get<ESM::GameSetting>().find("fCombatDistance")->mValue.getFloat()
                            * world->getStore().get<ESM::GameSetting>().find("fHandToHandReach")->mValue.getFloat())
                        : getMeleeWeaponReach(mPtr, strokeWeapon);
                    const float reach = baseReach + world->getHalfExtents(mPtr).y();
                    const bool charged = isBrutalChargedAttack(mPtr, mActiveStroke.mStrength);
                    const bool weak = isBrutalWeakMeleeStrike(mPtr);
                    const auto p = *mActiveStroke.mPendingRagdoll;
                    mActiveStroke.mPendingRagdoll.reset();
                    const MWWorld::Ptr pTarget = p.mTarget.ptrOrEmpty();
                    bool hit = world->applyMeleeRagdollHit(mPtr, strokeWeapon, mActiveStroke.mAttackType,
                        mActiveStroke.mStrength, charged, weak, mActiveStroke.mSlashRight, eye, aimDir, reach);
                    if (!hit && !pTarget.isEmpty() && pTarget.isInCell() && pTarget.getRefData().isEnabled())
                    {
                        MeleeSweepHitInfo ragSweep;
                        ragSweep.mFromWeaponSweep = true;
                        ragSweep.mHasSweepSegment = true;
                        ragSweep.mSweepFrom = p.mSweepFrom;
                        ragSweep.mSweepTo = p.mSweepTo;
                        ragSweep.mSweepDirection = p.mSweepDir;
                        ragSweep.mContactNormal = p.mNormal;
                        hit = world->applySingleMeleeRagdollHit(mPtr, strokeWeapon, pTarget, p.mPosition,
                            p.mNormal, aimDir, mActiveStroke.mAttackType, mActiveStroke.mStrength, charged, weak,
                            mActiveStroke.mSlashRight, p.mHitPart, &ragSweep);
                    }
                    if (hit)
                    {
                        if (!pTarget.isEmpty())
                            mActiveStroke.mHitRagdolls.emplace_back(pTarget);
                        cancelWallBounceForRagdoll();
                        if (!mActiveStroke.mHitTextKey.empty())
                        {
                            MWBase::Environment::get().getLuaManager()->animationTextKey(
                                mPtr, mActiveStroke.mHitTextKey);
                            mActiveStroke.mHitTextKey.clear();
                        }
                        ++mBrutalAcceptedStrikes;
                        mActiveStroke.mPrimaryHitDone = true;
                        mActiveStroke.mStopSweeping = true;
                        mActiveStroke.mFinalized = true;
                        if (mPtr.getClass().isActor())
                            mPtr.getClass().getCreatureStats(mPtr).mBrutalPowerCounter = {};
                        return;
                    }
                }
            }
            handleWallBlocked();
            return;
        }

        // Apply swept corpse ragdoll & loose dynamic prop impacts IMMEDIATELY on the exact
        // frame of physical weapon contact using direct single-target impulse helpers (no whole-cell scans!).
        if (!hasWallBlock && mPtr == getPlayer() && !mActiveStroke.mPrimaryHitDone)
        {
            auto world = MWBase::Environment::get().getWorld();
            const bool charged = isBrutalChargedAttack(mPtr, mActiveStroke.mStrength);
            const bool weak = isBrutalWeakMeleeStrike(mPtr);
            const auto [eye, aimDir] = getMeleeAim(mPtr);
            if (Settings::game().mBrutalRagdoll && mActiveStroke.mHitRagdolls.empty())
            {
                const MWRender::SweepContact* bestRc = nullptr;
                float bestAimErr = std::numeric_limits<float>::infinity();
                for (const auto& rc : result.ragdollContacts)
                {
                    if (rc.target.isEmpty() || containsSafeTarget(mActiveStroke.mHitRagdolls, rc.target))
                        continue;
                    const osg::Vec3f d = rc.position - eye;
                    const float along = std::max(0.f, d * aimDir);
                    const float err = (rc.position - (eye + aimDir * along)).length();
                    if (err < bestAimErr)
                    {
                        bestAimErr = err;
                        bestRc = &rc;
                    }
                }
                if (bestRc)
                {
                    constexpr float kDirectRagdollAimRadius = 14.f;
                    if (bestAimErr <= kDirectRagdollAimRadius)
                    {
                        mActiveStroke.mPendingRagdoll.reset();
                        mActiveStroke.mHitRagdolls.emplace_back(bestRc->target);
                        MeleeSweepHitInfo ragSweep;
                        ragSweep.mFromWeaponSweep = true;
                        ragSweep.mHasSweepSegment = true;
                        ragSweep.mSweepFrom = bestRc->sweepFrom;
                        ragSweep.mSweepTo = bestRc->sweepTo;
                        ragSweep.mSweepDirection = bestRc->sweepDir;
                        ragSweep.mContactNormal = bestRc->normal;
                        world->applySingleMeleeRagdollHit(mPtr, strokeWeapon, bestRc->target,
                            bestRc->position, bestRc->normal, aimDir, mActiveStroke.mAttackType,
                            mActiveStroke.mStrength, charged, weak, mActiveStroke.mSlashRight, bestRc->hitPart,
                            &ragSweep);
                        if (Settings::game().mBrutalMeleeSweepDebug)
                            Log(Debug::Info) << "SWEEP_DEBUG: RAGDOLL target=" << bestRc->target.getCellRef().getRefId()
                                             << " part=" << bestRc->hitPart << " when=" << bestRc->when
                                             << " aimErr=" << bestAimErr;
                    }
                    else if (!mActiveStroke.mPendingRagdoll || bestAimErr < mActiveStroke.mPendingRagdoll->mAimError)
                    {
                        ActiveMeleeStroke::PendingRagdollContact pending;
                        pending.mTarget = MWWorld::SafePtr(bestRc->target);
                        pending.mPosition = bestRc->position;
                        pending.mNormal = bestRc->normal;
                        pending.mSweepFrom = bestRc->sweepFrom;
                        pending.mSweepTo = bestRc->sweepTo;
                        pending.mSweepDir = bestRc->sweepDir;
                        pending.mHitPart = bestRc->hitPart;
                        pending.mAimError = bestAimErr;
                        mActiveStroke.mPendingRagdoll = std::move(pending);
                    }
                }
            }
            if (Settings::game().mBrutalDynamicProps)
            {
                for (const auto& pc : result.propContacts)
                {
                    if (pc.target.isEmpty() || containsSafeTarget(mActiveStroke.mHitProps, pc.target))
                        continue;
                    mActiveStroke.mHitProps.emplace_back(pc.target);
                    world->applySingleMeleePropHit(mPtr, strokeWeapon, pc.target, pc.position, aimDir,
                        mActiveStroke.mAttackType, mActiveStroke.mStrength, charged, weak, mActiveStroke.mSlashRight);
                    if (Settings::game().mBrutalMeleeSweepDebug)
                        Log(Debug::Info) << "SWEEP_DEBUG: PROP target=" << pc.target.getCellRef().getRefId()
                                         << " when=" << pc.when;
                }
            }
        }

        if (result.actorContacts.empty())
            return;

        const MWWorld::Class& cls = mPtr.getClass();
        auto& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead() || stats.getHitRecovery() || stats.isParalyzed() || stats.getKnockedDown()
            || stats.mBrutalParried || stats.inPairedAnimation() || mBrutalStrokeInterrupted
            || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            return;

        bool anyActorHit = false;
        for (const auto& contact : result.actorContacts)
        {
            if (!mActiveStroke.mActive || mActiveStroke.mFinalized)
                break;
            if (contact.target.isEmpty() || !contact.target.getClass().isActor()
                || contact.target.getClass().getCreatureStats(contact.target).isDead())
                continue;
            if (containsSafeTarget(mActiveStroke.mHitActors, contact.target))
                continue;
            if (mActiveStroke.mPrimaryHitDone && !mActiveStroke.mAllowFollowThrough)
                break;
            if (stats.isDead() || stats.getHitRecovery() || stats.isParalyzed() || stats.getKnockedDown()
                || stats.mBrutalParried || stats.inPairedAnimation() || mBrutalStrokeInterrupted
                || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
                break;
            const MWWorld::Ptr activeWeapon = mActiveStroke.mWeapon.ptrOrEmpty();
            if (mActiveStroke.mOffhand)
            {
                if (!cls.hasInventoryStore(mPtr))
                    break;
                const auto& inv = cls.getInventoryStore(mPtr);
                const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (slot == inv.end() || *slot != activeWeapon)
                    break;
            }
            else if (!mActiveStroke.mWeaponType.empty() && activeWeapon.isEmpty())
            {
                break;
            }
            else if (!activeWeapon.isEmpty())
            {
                if (mWeapon != activeWeapon)
                    break;
                if (cls.hasInventoryStore(mPtr))
                {
                    const auto& inv = cls.getInventoryStore(mPtr);
                    const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                    if (slot == inv.end() || *slot != activeWeapon)
                        break;
                }
            }

            // Validate the same reach envelope enforced by Actor::hit()/Creature::hit() BEFORE
            // consuming/finalizing mActiveStroke so boundary contacts past sweepReachCap never
            // swallow a swing that will enter true reach on the next frame (H2).
            const bool isGuardContact = (contact.kind == MWRender::SweepContactKind::Guard);
            if (!isGuardContact)
            {
                const float reach = getMeleeWeaponReach(mPtr, activeWeapon);
                const float sweepReachCap = reach * (mPtr == getPlayer() ? 1.15f : 1.05f);
                if (!isSweepContactInMeleeReach(mPtr, contact.target, sweepReachCap))
                    continue;
            }

            anyActorHit = true;
            const bool isFollowThrough = mActiveStroke.mPrimaryHitDone;
            const bool successful = rollSweepHitSuccess(mPtr, contact.target, activeWeapon);
            const float effectiveStrength = (!successful && !(mPtr == getPlayer() && Settings::game().mBrutalEnabled
                                                && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat))
                ? 0.f
                : mActiveStroke.mStrength;

            mActiveStroke.mHitActors.emplace_back(contact.target);

            MeleeSweepHitInfo sweepInfo;
            sweepInfo.mFromWeaponSweep = true;
            sweepInfo.mHitGuardSurface = isGuardContact;
            sweepInfo.mSkipEmptyWorldFallback = true;
            sweepInfo.mHasSweepSegment = true;
            sweepInfo.mSweepFrom = contact.sweepFrom;
            sweepInfo.mSweepTo = contact.sweepTo;
            sweepInfo.mSweepDirection = contact.sweepDir;
            sweepInfo.mContactNormal = contact.normal;
            sweepInfo.mGuardWeapon = contact.guardWeapon;
            sweepInfo.mGuardTexture = contact.guardTexture;

            // Copy values needed after cls.hit() in case cls.hit() synchronously cancels/resets mActiveStroke.
            const float comboPush = mActiveStroke.mComboPush;
            const bool falling = mActiveStroke.mFalling;
            const float npcExtraPush = mActiveStroke.mNpcExtraPush;
            const MWWorld::Ptr followWeapon = activeWeapon;
            const auto& victimStatsPre = contact.target.getClass().getCreatureStats(contact.target);
            const bool protectedBefore = isPairedHitProtected(contact.target);
            const bool wasBlockImpact = victimStatsPre.mBrutalBlockImpact;
            const auto prevParryResult = victimStatsPre.mBrutalParryResult;
            const auto prevBlockSerial = victimStatsPre.mBrutalLastBlockSerial;

            {
                ScopedStrokeFlags scopedFlags(stats, mActiveStroke);
                stats.mBrutalAttackKind = mActiveStroke.mAttackType;

                if (!isFollowThrough)
                {
                    if (!mActiveStroke.mHitTextKey.empty())
                    {
                        MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, mActiveStroke.mHitTextKey);
                        mActiveStroke.mHitTextKey.clear();
                    }
                    if (mPtr == getPlayer())
                        ++mBrutalAcceptedStrikes;
                    mAttackVictim = contact.target;
                    mAttackHitPos = contact.position;
                    mAttackContactPart = contact.hitPart;
                    mAttackSuccess = successful;
                    mBrutalWallBodyHit = true;
                    mActiveStroke.mPrimaryHitDone = true;
                }

                cls.hit(mPtr, effectiveStrength, mActiveStroke.mWindUp, mActiveStroke.mAttackType, contact.target,
                    contact.position, successful, contact.hitPart, false, isFollowThrough ? &followWeapon : nullptr,
                    &sweepInfo);
            }

            const auto& victimStatsPost = contact.target.getClass().getCreatureStats(contact.target);
            const bool blockedOrParried = isGuardContact
                || victimStatsPost.mBrutalLastBlockSerial != prevBlockSerial
                || (!wasBlockImpact && victimStatsPost.mBrutalBlockImpact)
                || (victimStatsPost.mBrutalParryResult != prevParryResult
                    && victimStatsPost.mBrutalParryResult != BrutalParry_None
                    && victimStatsPost.mBrutalParryResult != BrutalParry_Broken);

            if (!isFollowThrough && successful && !protectedBefore && !blockedOrParried)
            {
                if (comboPush > 0.f)
                    applyBrutalComboPush(contact.target, comboPush, falling);
                if (npcExtraPush > 0.f && contact.target == getPlayer())
                {
                    auto world = MWBase::Environment::get().getWorld();
                    if (!world->getGodModeState() && !victimStatsPost.inPairedAnimation()
                        && victimStatsPost.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
                    {
                        osg::Vec3f away = contact.target.getRefData().getPosition().asVec3()
                            - mPtr.getRefData().getPosition().asVec3();
                        away.z() = 0.f;
                        if (away.normalize() > 0.001f)
                            world->addActorExternalVelocity(contact.target, away * npcExtraPush);
                    }
                }
            }

            if (Settings::game().mBrutalMeleeSweepDebug)
                Log(Debug::Info) << "SWEEP_DEBUG: "
                                 << (isGuardContact ? "GUARD" : "HIT")
                                 << " attacker=" << (mPtr == getPlayer() ? "player" : "npc")
                                 << " target=" << contact.target.getCellRef().getRefId()
                                 << " part=" << contact.hitPart
                                 << " zone=" << static_cast<int>(contact.zone)
                                 << " when=" << contact.when
                                 << " follow=" << (isFollowThrough ? 1 : 0)
                                 << " subSteps=" << result.subSteps
                                 << " segs=" << result.sweepSegments
                                 << " ms=" << result.sweepMilliseconds;

            // Re-entrancy guard: cls.hit() may have synchronously cancelled, finalized, or replaced mActiveStroke.
            if (!mActiveStroke.mActive || mActiveStroke.mStrokeId != swing)
                break;

            if (!mActiveStroke.mAllowFollowThrough || blockedOrParried)
            {
                const bool queueSecond = mActiveStroke.mQueueAttackFastSecond && !mActiveStroke.mSecondStroke
                    && !blockedOrParried;
                mActiveStroke.mStopSweeping = true;
                mActiveStroke.mFinalized = true;
                if (auto* weapAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation))
                    if (weapAnim->hasActiveWeaponSweep())
                        weapAnim->disarmWeaponSweep();
                if (queueSecond)
                    finalizeMeleeStroke(false);
                break;
            }
        }

        if (hasWallBlock)
        {
            if (anyActorHit)
            {
                if (auto* npcAnim = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                {
                    std::string discardedKey;
                    npcAnim->consumeSwordWallContact(swing, discardedKey);
                }
            }
            else if (mActiveStroke.mActive && mActiveStroke.mStrokeId == swing && !mActiveStroke.mFinalized)
            {
                handleWallBlocked();
            }
        }
    }

    void CharacterController::updateBrutalWallSweep(float duration)
    {
        if (!mAnimation)
            return;
        auto* weaponAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation);
        if (!weaponAnim)
            return;
        const bool isPlayer = (mPtr == getPlayer());
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);

        // Publish clean attack phase & intent for defending NPC guard IK BEFORE the idle NPC fast-path
        // return so NPC attackers also publish windups and cleanly transition back to Idle on finish/death.
        const auto publishThreatPhase = [&] {
            using Phase = MWRender::WeaponActorAnimation::LiveWeaponThreat::Phase;
            const bool swingPreHit = mActiveStroke.mActive && mActiveStroke.mUseSweep
                && !mActiveStroke.mStopSweeping && !mActiveStroke.mPrimaryHitDone;
            const bool windupState = !swingPreHit
                && ((mUpperBodyState == UpperBodyState::AttackWindUp && mBrutalFast == BrutalFast::None)
                    || mBrutalCombo == BrutalCombo::FallHold);
            bool windingUp = false;
            if (windupState && !stats.isDead() && !stats.inPairedAnimation()
                && !stats.getHitRecovery() && !stats.isParalyzed() && !stats.getKnockedDown()
                && !stats.mBrutalParried && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
                && !mWeaponTypeId.empty() && mWeaponTypeId != ESM::WeaponType::Spell
                && mWeaponTypeId != ESM::WeaponType::PickProbe)
            {
                windingUp = (mWeaponTypeId == ESM::WeaponType::HandToHand)
                    || (getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee);
            }
            Phase phase = Phase::Idle;
            std::uint64_t episodeId = 0;
            int kind = mBrutalCombo == BrutalCombo::FallHold ? 0 : stats.mBrutalAttackKind;
            bool slashRight = stats.mBrutalSlashRight;
            if (swingPreHit)
            {
                phase = Phase::Swing;
                episodeId = mActiveStroke.mStrokeId;
                kind = mActiveStroke.mAttackType == ESM::Weapon::AT_Chop ? 0
                    : mActiveStroke.mAttackType == ESM::Weapon::AT_Thrust ? 2 : 1;
                slashRight = mActiveStroke.mSlashRight;
            }
            else if (windingUp)
            {
                phase = Phase::Windup;
                episodeId = mBrutalWallSwing + 1000000ull;
            }
            weaponAnim->setLiveThreatPhase(phase, episodeId, kind, slashRight, duration);
        };

        // Ultra-fast idle NPC path: zero dynamic_cast<NpcAnimation*>, zero std::string allocs when idle!
        if (!isPlayer && !mActiveStroke.mActive && !Settings::game().mBrutalMeleeSweepDebug)
        {
            if (weaponAnim->hasActiveWeaponSweep())
                weaponAnim->disarmWeaponSweep();
            publishThreatPhase();
            return;
        }
        auto* npcAnim = isPlayer ? dynamic_cast<MWRender::NpcAnimation*>(mAnimation) : nullptr;
        if (npcAnim)
        {
            static constexpr std::string_view phases[] = { "none", "attack", "end", "transition", "transitionHold" };
            npcAnim->recordWeaponCycleForAudit({ phases[static_cast<unsigned>(mBrutalFast)], mBrutalFastIndex,
                static_cast<int>(mUpperBodyState), mBrutalFastQueued != 0, mBrutalFastButton, mReadyToHit,
                mBrutalFastHeld, mBrutalChargedHold, mBrutalGuardCharge, mBrutalUseHeld, mBrutalAcceptedStrikes });
        }

        // Advance active melee sweep stroke window (shared for player AND NPCs).
        bool meleeArmed = false;
        if (mActiveStroke.mActive && mActiveStroke.mUseSweep)
        {
            bool weaponMismatch = false;
            const MWWorld::Ptr activeWeapon = mActiveStroke.mWeapon.ptrOrEmpty();
            if (mActiveStroke.mOffhand)
            {
                const auto& cls = mPtr.getClass();
                if (!cls.hasInventoryStore(mPtr))
                    weaponMismatch = true;
                else
                {
                    const auto& inv = cls.getInventoryStore(mPtr);
                    const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    weaponMismatch = (slot == inv.end() || *slot != activeWeapon);
                }
            }
            else
            {
                weaponMismatch = (mWeapon != activeWeapon)
                    || (!mActiveStroke.mWeaponType.empty() && activeWeapon.isEmpty());
                if (!weaponMismatch && !activeWeapon.isEmpty() && mPtr.getClass().hasInventoryStore(mPtr))
                {
                    const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
                    const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                    weaponMismatch = (slot == inv.end() || *slot != activeWeapon);
                }
            }
            const bool interrupted = stats.isDead() || stats.getHitRecovery() || stats.isParalyzed()
                || stats.getKnockedDown() || stats.mBrutalParried || stats.inPairedAnimation()
                || mBrutalStrokeInterrupted || weaponMismatch
                || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
            if (interrupted)
            {
                finalizeMeleeStroke(true);
            }
            else if (mActiveStroke.mPendingFinalSweep)
            {
                // The deferred final-frame sweep already had its sampling window on the previous tick.
                finalizeMeleeStroke(false);
            }
            else
            {
                const bool groupPlaying = !mActiveStroke.mGroup.empty() && mAnimation->isPlaying(mActiveStroke.mGroup);
                const bool stateValid = mActiveStroke.mGroup == "brutal_rush"
                    ? (mBrutalCombo == BrutalCombo::Rush)
                    : mActiveStroke.mGroup == "brutal_fallattack"
                        ? (mBrutalCombo == BrutalCombo::FallStrike)
                        : mActiveStroke.mFast
                            ? (mBrutalFast == BrutalFast::Attack)
                            : mActiveStroke.mNpcAction
                                ? (mBrutalNpcAction != BrutalNpcAction::None)
                                : (mUpperBodyState == UpperBodyState::AttackRelease
                                    || mUpperBodyState == UpperBodyState::AttackEnd);
                const float postHitWindow = mActiveStroke.mAllowFollowThrough ? 0.18f : 0.075f;
                // Never expire on the exact frame the clip reaches its hit key (groupPlaying can momentarily
                // turn false for one frame between `max attack..hit` ending and `follow start` beginning,
                // which would otherwise discard the final highest-reach sweep frame into the hit pose!).
                const bool graceHitFrame = mActiveStroke.mHitKeySeen && mActiveStroke.mPostHitAge <= 0.001f;
                if (mActiveStroke.mHitKeySeen)
                    mActiveStroke.mPostHitAge += std::max(duration, 0.f);
                const bool expired = !graceHitFrame
                    && ((!groupPlaying && mUpperBodyState != UpperBodyState::AttackRelease) || !stateValid
                        || (mActiveStroke.mHitKeySeen && mActiveStroke.mPostHitAge > postHitWindow));
                if (expired)
                {
                    // Mechanics update runs BEFORE post-update weapon sweep sampling in the same frame.
                    // On a frame hitch while still in a valid attack state, the clip or postHitWindow can
                    // expire in a single step; defer finalization until this frame's sweep samples the arc
                    // from previous -> current pose. Never defer across !stateValid transitions (e.g. to
                    // idle/block/sheathe) so sweeps cannot interpolate into a non-attack pose.
                    if (stateValid && !mActiveStroke.mStopSweeping && hasActiveStrokeSwingStarted()
                        && (!mActiveStroke.mPrimaryHitDone || mActiveStroke.mAllowFollowThrough))
                    {
                        mActiveStroke.mPendingFinalSweep = true;
                        meleeArmed = true;
                    }
                    else
                    {
                        finalizeMeleeStroke(false);
                    }
                }
                else
                {
                    meleeArmed = !mActiveStroke.mStopSweeping && hasActiveStrokeSwingStarted()
                        && (!mActiveStroke.mPrimaryHitDone || mActiveStroke.mAllowFollowThrough);
                }
            }
        }

        // Compute wall-bounce arming for player first-person wall weapons (existing rules preserved).
        std::string wallGroup = mActiveStroke.mActive ? mActiveStroke.mGroup : mCurrentWeapon;
        std::string wallKey;
        if (isPlayer && npcAnim)
        {
            const bool fast = mBrutalFast == BrutalFast::Attack;
            const bool released = mBrutalFast == BrutalFast::None && mAttackStrength >= 0.f
                && (mUpperBodyState == UpperBodyState::AttackRelease || mUpperBodyState == UpperBodyState::AttackEnd);
            const bool rush = mBrutalCombo == BrutalCombo::Rush;
            const bool falling = mBrutalCombo == BrutalCombo::FallStrike;
            const bool pairedRush = rush && brutalPairedWeapon(mWeaponTypeId);
            const bool wallCombo = pairedRush || ((rush || falling) && isBrutalHalberd());
            if ((fast || released || wallCombo) && Settings::game().mBrutalWallBounce && !mBrutalWallBodyHit
                && !stats.isDead() && !stats.inPairedAnimation() && !stats.mBrutalSlideAttack
                && stats.mBrutalSlidePhase == 0 && brutalDmFirstPerson() && isBrutalWallWeapon()
                && !isScriptedAnimPlaying())
            {
                if (wallCombo)
                {
                    wallGroup = rush ? "brutal_rush" : "brutal_fallattack";
                    const float time = mAnimation->getCurrentTime(wallGroup);
                    const bool second = rush && !pairedRush && time >= mAnimation->getTextKeyTime(wallGroup + ": swing2");
                    const float start = mAnimation->getTextKeyTime(wallGroup + (second ? ": swing2" : ": swing"));
                    const float hit = mAnimation->getTextKeyTime(wallGroup + (pairedRush || second ? ": hit2" : ": hit"));
                    const std::string key = pairedRush ? "bouncerush" : falling ? "bounce" : second ? "bouncer" : "bouncel";
                    if (start >= 0.f && time >= start && time <= hit + .08f && brutalActiveKey(key + " start"))
                        wallKey = key;
                }
                else
                {
                    wallGroup = mCurrentWeapon;
                    const bool strikes = usesBrutalStrikeSet();
                    const std::string attack = fast ? mBrutalFastClip : getAttackAnimationType();
                    const bool fastRight = attack == "faststrafeleft" || (attack != "faststraferight" && mBrutalFastIndex % 2 != 0);
                    const bool tagged = fast && strikes;
                    const bool right = fast ? (tagged ? brutalActiveKey(attack + " slashright hit") : fastRight)
                                             : attack == "slashright";
                    const bool left = fast ? (tagged ? brutalActiveKey(attack + " slash hit") : !fastRight)
                                            : attack == "slash";
                    const bool halberd = isBrutalHalberd();
                    const bool fromRight = halberd && (fast ? brutalActiveKey(attack + " thrust hit")
                                                             : attack == "thrust" || attack == "chop");
                    std::string key = right || fromRight ? "bouncer" : left ? "bouncel" : "bounce";
                    const bool jab = mWeaponTypeId == ESM::WeaponType::SpearTwoWide && brutalActiveKey("brutal spear grip")
                        && (fast ? brutalActiveKey(attack + " thrust hit") : attack == "thrust");
                    if (jab)
                        key = !fast || brutalActiveKey(attack + " lift") ? "bouncehigh" : "bouncejab";
                    const float time = mAnimation->getCurrentTime(mCurrentWeapon);
                    const char* begin = fast ? (halberd || jab ? " swing" : " start") : " max attack";
                    const float start = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attack + begin);
                    const float stop = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attack + (fast ? " stop" : " large follow stop"));
                    if (start >= 0.f && time >= start && stop > start && time < stop
                        && (brutalActiveKey(key + " start")
                            || (strikes && mAnimation->activeSourceHasTextKey(
                                    mCurrentWeapon + ": " + key + " start", mCurrentWeapon + ": " + key + " stop"))))
                        wallKey = key;
                }
            }
        }

        publishThreatPhase();

        // Fast-path idle actors: avoid per-frame WeaponSweepRequest string & vector allocations (M5).
        if (!meleeArmed && wallKey.empty() && !weaponAnim->hasActiveWeaponSweep())
        {
            if (Settings::game().mBrutalMeleeSweepDebug)
            {
                const ESM::RefId wType = (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                    ? mWeapon.get<ESM::Weapon>()->mBase->mData.mType
                    : ESM::RefId();
                weaponAnim->setDebugWeaponType(wType);
            }
            return;
        }

        thread_local MWRender::WeaponSweepRequest req;
        struct ClearSweepRequest
        {
            MWRender::WeaponSweepRequest& ref;
            ~ClearSweepRequest()
            {
                ref.alreadyHitActors.clear();
                ref.alreadyHitProps.clear();
                ref.alreadyHitRagdolls.clear();
                ref.allowedTargets.clear();
                ref.group.clear();
                ref.wallBounceKey.clear();
            }
        } clearReq{ req };
        req.swingId = mActiveStroke.mActive ? mActiveStroke.mStrokeId : mBrutalWallSwing;
        req.group = wallGroup;
        req.wallBounceKey = wallKey;
        req.wallActive = !wallKey.empty();
        req.meleeActive = meleeArmed;
        req.mount = mActiveStroke.mActive ? mActiveStroke.mMount : 0u;
        req.allowFollowThrough = mActiveStroke.mActive && mActiveStroke.mAllowFollowThrough;
        req.isHalberd = isBrutalHalberd();
        req.restrictTargets = false;
        req.alreadyHitActors.clear();
        req.alreadyHitProps.clear();
        req.alreadyHitRagdolls.clear();
        req.allowedTargets.clear();
        if (mActiveStroke.mActive)
        {
            req.weaponType = mActiveStroke.mWeaponType;
            const auto copyLive = [](const std::vector<MWWorld::SafePtr>& src, std::vector<MWWorld::Ptr>& dst) {
                dst.reserve(src.size());
                for (const auto& entry : src)
                {
                    const MWWorld::Ptr p = entry.ptrOrEmpty();
                    if (!p.isEmpty())
                        dst.push_back(p);
                }
            };
            copyLive(mActiveStroke.mHitActors, req.alreadyHitActors);
            copyLive(mActiveStroke.mHitProps, req.alreadyHitProps);
            copyLive(mActiveStroke.mHitRagdolls, req.alreadyHitRagdolls);
        }
        else if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
            req.weaponType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
        else
            req.weaponType = ESM::RefId();

        if (!isPlayer && meleeArmed)
        {
            stats.getAiSequence().getCombatTargets(req.allowedTargets);
            req.restrictTargets = req.allowFollowThrough || !req.allowedTargets.empty();
        }

        weaponAnim->configureWeaponSweep(req);
    }

    bool CharacterController::brutalBounce()
    {
        // A receipt comes only from the evaluated visible blade meeting visible scenery.
        // Consume it outside text-key iteration: seeking there would fire intervening keys.
        auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        if (mPtr != getPlayer() || !animation)
            return false;
        std::string key;
        if (!animation->consumeSwordWallContact(mBrutalWallSwing, key))
            return false;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.inPairedAnimation() || stats.mBrutalSlidePhase != 0 || !isBrutalWallWeapon()
            || mBrutalWallBodyHit
            || (mBrutalCombo == BrutalCombo::None && mUpperBodyState != UpperBodyState::AttackRelease
                && mUpperBodyState != UpperBodyState::AttackEnd))
            return false;
        std::optional<MWRender::Animation::ScopedDeferActiveGroupReset> join;
        if (mBrutalCombo == BrutalCombo::Rush || isBrutalHalberd() || key == "bouncejab" || key == "bouncehigh")
        {
            join.emplace(*mAnimation);
            cancelBrutalCombo();
        }
        mPendingSwordMiss.reset();
        mReadyToHit = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mBrutalOffhandType = -1;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        mBrutalFastIndex = 0;
        mBrutalFastHeld = 0.f;
        resetBrutalFastContinuation();
        mPtr.getClass().getCreatureStats(mPtr).mBrutalSlashRight = false;
        mBrutalNeutralAttack = false;
        mUpperBodyState = UpperBodyState::AttackEnd;
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        mAnimation->disable(mCurrentWeapon);
        finalizeMeleeStroke(true);
        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false, 1.f,
            key + " start", key + " stop", 0.f, 0);
        return true;
    }

    bool CharacterController::startBrutalDeflectBounce()
    {
        if (mPtr != getPlayer() || !mAnimation || !brutalDmFirstPerson() || isScriptedAnimPlaying())
            return false;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.inPairedAnimation() || stats.mBrutalSlidePhase != 0 || stats.mBrutalSlideAttack)
            return false;

        const bool fast = mBrutalFast == BrutalFast::Attack;
        const bool rush = mBrutalCombo == BrutalCombo::Rush;
        const bool falling = mBrutalCombo == BrutalCombo::FallStrike;
        const bool pairedRush = rush && brutalPairedWeapon(mWeaponTypeId);
        const bool strikes = usesBrutalStrikeSet();

        std::string key;
        if (pairedRush)
            key = "bouncerush";
        else if (falling)
            key = "bounce";
        else
        {
            const std::string attack = fast ? mBrutalFastClip : getAttackAnimationType();
            const bool fastRight = attack == "faststrafeleft" || (attack != "faststraferight" && mBrutalFastIndex % 2 != 0);
            const bool tagged = fast && strikes;
            const bool right = fast ? (tagged ? brutalActiveKey(attack + " slashright hit") : fastRight)
                                    : (attack == "slashright" || (attack == "neutral" && stats.mBrutalSlashRight));
            const bool left = fast ? (tagged ? brutalActiveKey(attack + " slash hit") : !fastRight)
                                   : attack == "slash";
            const bool halberd = isBrutalHalberd();
            const bool fromRight = halberd && (fast ? brutalActiveKey(attack + " thrust hit")
                                                    : (attack == "thrust" || attack == "chop"));
            key = (right || fromRight) ? "bouncer" : left ? "bouncel" : "bounce";
            const bool jab = mWeaponTypeId == ESM::WeaponType::SpearTwoWide && brutalActiveKey("brutal spear grip")
                && (fast ? brutalActiveKey(attack + " thrust hit") : attack == "thrust");
            if (jab)
                key = !fast || brutalActiveKey(attack + " lift") ? "bouncehigh" : "bouncejab";
        }

        auto hasBounceKey = [&](const std::string& candidate) {
            return brutalActiveKey(candidate + " start")
                || (strikes && mAnimation->activeSourceHasTextKey(
                        mCurrentWeapon + ": " + candidate + " start", mCurrentWeapon + ": " + candidate + " stop"));
        };
        if (!hasBounceKey(key))
            key = hasBounceKey("bounce") ? "bounce" : std::string();

        const bool useParryBreak = key.empty() && mAnimation->hasAnimation("brutal_parrybreak");
        if (key.empty() && !useParryBreak)
            return false;

        MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
        if (mBrutalCombo != BrutalCombo::None)
            cancelBrutalCombo();
        mPendingSwordMiss.reset();
        mReadyToHit = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mBrutalOffhandType = -1;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        mBrutalFastIndex = 0;
        mBrutalFastHeld = 0.f;
        resetBrutalFastContinuation();
        stats.mBrutalSlashRight = false;
        mBrutalNeutralAttack = false;
        mBrutalWallBodyHit = true;
        mBrutalStrokeInterrupted = false;
        mAnimation->disable(mCurrentWeapon);
        finalizeMeleeStroke(true);
        if (useParryBreak)
        {
            mUpperBodyState = UpperBodyState::WeaponEquipped;
            playBlendedAnimation("brutal_parrybreak", Priority_Knockdown, MWRender::BlendMask_UpperBody, true, 1.f,
                "start", "stop", 0.f, 0);
        }
        else
        {
            mUpperBodyState = UpperBodyState::AttackEnd;
            mResetIdleOnAttackEnd = false;
            MWRender::Animation::AnimPriority priority(Priority_Weapon);
            priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
            playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false, 1.f,
                key + " start", key + " stop", 0.f, 0);
        }
        return true;
    }

    void CharacterController::brutalGuardAttack()
    {
        // Sword guard: a short click does nothing (with a shield the bash is
        // Lua's, on release); a long hold enters the charged idle before release.
        // Daggers and staff cannot attack while keeping the guard raised, even
        // on a long hold. Lowering it under a held button starts the ordinary windup.
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const bool raised = mBrutalBlock == BrutalBlock::Raising || mBrutalBlock == BrutalBlock::Holding;
        const bool button = getAttackingOrSpell();
        if (isBrutalChainStaff() || isBrutalDaggerSet() || !raised
            || mUpperBodyState != UpperBodyState::WeaponEquipped)
        {
            // A lowered guard under a held button starts the ordinary windup (live: parry_out,
            // then bigslash_in).
            mBrutalGuardPress = false;
            mBrutalGuardHeld = 0.f;
            return;
        }
        if (button)
        {
            mBrutalGuardPress = true;
            mBrutalGuardHeld = mBrutalUseHeld;
            if (mBrutalGuardHeld < .36f)
                return;
            // Source reads the current movement at charge eligibility, not
            // the direction of a short step made when Use was first pressed.
            chooseBrutalChargedAttack();
            // The new holds are single poses inside the take. Enter through
            // the windup so the hands do not jump directly out of the guard.
            const bool windup = usesBrutalStrikeSet();
            if (windup || startBrutalChargedHold())
            {
                mAnimation->disable("brutal_block");
                if (windup)
                    startBrutalWindup();
                mBrutalBlock = BrutalBlock::None;
                stats.mBrutalBlockRaised = stats.mBrutalParry = false;
                stats.mBrutalBlockLoweredAt = CharacterBrutal::brutalSimulationTime();
                mBrutalGuardCharge = true;
                mBrutalGuardPress = false;
                mBrutalGuardHeld = 0.f;
                mAttackSuccess = false;
                mAttackVictim = MWWorld::Ptr();
            }
            return;
        }
        if (!mBrutalGuardPress)
            return;
        const bool charged = mBrutalGuardHeld >= .36f;
        mBrutalGuardPress = false;
        mBrutalGuardHeld = 0.f;
        if (!charged)
            return;
        mAnimation->disable("brutal_block");
        mBrutalBlock = BrutalBlock::None;
        stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        stats.mBrutalBlockLoweredAt = CharacterBrutal::brutalSimulationTime();
        const std::string attack = getAttackAnimationType();
        mAnimation->disable(mCurrentWeapon);
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false, 1.f,
            attack + " max attack", attack + " max attack", 0.f, 0);
        mAttackSuccess = false;
        mAttackVictim = MWWorld::Ptr();
        mUpperBodyState = UpperBodyState::AttackRelease;
        captureBrutalAttackStealth();
        MWBase::Environment::get().getWorld()->breakInvisibility(mPtr);
        prepareHit();
    }

    void CharacterController::captureBrutalAttackStealth() const
    {
        if (mPtr != getPlayer())
            return;
        const auto world = MWBase::Environment::get().getWorld();
        const auto mech = MWBase::Environment::get().getMechanicsManager();
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const auto& effects = stats.getMagicEffects();
        const bool wasInvis = effects.getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude() > 0.f;
        stats.mBrutalAttackStealthActive = mech->isSneaking(mPtr) || wasInvis
            || effects.getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude() >= 50.f;
        stats.mBrutalAttackInitiatedInvisible = wasInvis;
        stats.mBrutalAttackStealthAt = world->getTimeManager()->getSimulationTime();
    }

    void CharacterController::brutalFastHit(std::string_view action, const std::string* swordKey)
    {
        const MWWorld::Class& cls = mPtr.getClass();
        CreatureStats& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead())
            return;
        if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mFast)
        {
            mActiveStroke.mHitKeySeen = true;
            if (swordKey)
            {
                if (mActiveStroke.mPrimaryHitDone)
                    MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, *swordKey);
                else
                    mActiveStroke.mHitTextKey = *swordKey;
            }
            return;
        }
        const bool right = action.find(" slashright hit") != std::string_view::npos;
        const bool thrust = action.find(" thrust hit") != std::string_view::npos;
        const bool chop = action.find(" chop hit") != std::string_view::npos;
        mAttackType = thrust ? "thrust" : chop ? "chop" : "slash";
        stats.mBrutalAttackKind = thrust ? 2 : chop ? 0 : 1;
        stats.mBrutalSlashRight = right;
        stats.mBrutalSlideAttack = false;
        mBrutalNeutralAttack = false;
        mAttackStrength = 1.f;
        mAttackWindUp = -1.f;
        // Two daggers take turns: each click is one complete native hit with that dagger's own
        // target, damage, wear, enchantment and effects. One dagger always strikes with itself.
        stats.mBrutalOffhandStrike = action.ends_with(" left") && hasBrutalOffhandDagger();
        stats.mBrutalComboMultiplier = .7f / 1.5f; // first_basic.qct HitPow against the charged swing.
        stats.mBrutalFastStrike = true;
        if (!swordKey)
            ++mBrutalAcceptedStrikes;
        applyMeleeImpact(thrust ? ESM::Weapon::AT_Thrust : chop ? ESM::Weapon::AT_Chop : ESM::Weapon::AT_Slash, swordKey);
        mBrutalWallBodyHit = !mAttackVictim.isEmpty();
        stats.mBrutalFastStrike = false;
        stats.mBrutalComboMultiplier = 1.f;
        stats.mBrutalOffhandStrike = false;
        stats.mBrutalSlashRight = false;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
    }

    void CharacterController::cancelBrutalCombo()
    {
        // Loading a save can clear the actor's custom data before destroying
        // its controller. Do not recreate NPC data during that teardown.
        if (mPtr == getPlayer() && mPtr.getRefData().getCustomData())
            mPtr.getClass().getCreatureStats(mPtr).mBrutalRushing = false;
        if (std::exchange(mBrutalFallPreview, false) && mAnimation)
            mAnimation->disable("brutal_fallattack");
        if (mBrutalCombo == BrutalCombo::None)
            return;
        if (mPtr == getPlayer())
            endBrutalAdrenalineClash(mPtr, "cancelled");
        if (mActiveStroke.mActive
            && (mActiveStroke.mRush || mActiveStroke.mFalling || mActiveStroke.mGroup == "brutal_fallattack"))
            finalizeMeleeStroke(true);
        if (mAnimation)
        {
            mAnimation->disable("brutal_rush");
            mAnimation->disable("brutal_fallattack");
        }
        mBrutalCombo = BrutalCombo::None;
        mBrutalFallReleased = false;
        mBrutalFallQuick = false;
        mBrutalRushPushes = 0;
    }

    void CharacterController::brutalComboHit(float ratio, float push, bool falling, bool slashRight)
    {
        const MWWorld::Class& cls = mPtr.getClass();
        CreatureStats& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead())
            return;
        // A combo contact belongs to a fresh action, not the interrupted weapon stroke.
        mBrutalStrokeInterrupted = false;
        // The native melee hit: target choice, blocking, blood, receipts and adrenaline stay
        // those of an ordinary full-strength swing; only the damage ratio differs.
        // Diagonal rushes cross both the horizontal and vertical swing
        // areas. Only the hammer and falling attack go straight down.
        const bool pairedRush = !falling && brutalPairedWeapon(mWeaponTypeId);
        const bool overhead = falling || mWeaponTypeId == ESM::WeaponType::BluntTwoClose;
        mAttackType = overhead ? "chop" : "any";
        stats.mBrutalSlashRight = pairedRush ? mWeaponTypeId == ESM::WeaponType::AxeTwoHand : !falling && slashRight;
        stats.mBrutalRushStrike = !falling;
        stats.mBrutalFallStrike = falling;
        stats.mBrutalSlideAttack = false;
        mAttackStrength = 1.f;
        mAttackWindUp = -1.f;
        stats.mBrutalComboMultiplier = ratio;
        const auto& inv = cls.getInventoryStore(mPtr);
        const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        stats.mBrutalShieldRush = !falling && shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
            && updateCarriedLeftVisible(mWeaponTypeId);
        applyMeleeImpact(overhead ? ESM::Weapon::AT_Chop : ESM::Weapon::AT_Slash);
        if (pairedRush || isBrutalHalberd())
            mBrutalWallBodyHit = !mAttackVictim.isEmpty();
        stats.mBrutalShieldRush = false;
        stats.mBrutalRushStrike = false;
        stats.mBrutalFallStrike = false;
        stats.mBrutalSlashRight = false;
        stats.mBrutalComboMultiplier = 1.f;
        const MWWorld::Ptr victim = mAttackVictim;
        const bool success = mAttackSuccess;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
        if (!success || victim.isEmpty() || !victim.getClass().isActor()
            || victim.getClass().getCreatureStats(victim).isDead())
            return;
        if (push <= 0.f || isBrutalWeakMeleeStrike(mPtr))
            return;
        applyBrutalComboPush(victim, push, falling);
    }

    void CharacterController::applyBrutalComboPush(const MWWorld::Ptr& victim, float push, bool falling) const
    {
        if (push <= 0.f || victim.isEmpty() || !victim.getClass().isActor()
            || victim.getClass().getCreatureStats(victim).isDead() || isBrutalWeakMeleeStrike(mPtr))
            return;
        // Pushing strikes. The falling attack knocks the target down (chancetofall 0.6) only after a
        // drop of PlayerVerticalAttackHeightToMakeNPCFall (50 inches).
        osg::Vec3f direction = victim.getRefData().getPosition().asVec3() - mPtr.getRefData().getPosition().asVec3();
        direction.z() = 0.f;
        if (direction.normalize() < 1e-3f)
            return;
        constexpr float inch = 1.84265547703229f;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const float drop = mBrutalFallPeakZ - mPtr.getRefData().getPosition().pos[2];
        const bool knockDown
            = falling && drop >= 50.f * inch && Misc::Rng::rollClosedProbability(world->getPrng()) < .6f;
        world->applyNpcKick(victim, direction * push + osg::Vec3f(0, 0, knockDown ? push * .35f : 0.f), mPtr,
            knockDown);
    }

    void CharacterController::updateBrutalShieldBlock(float duration)
    {
        static const std::string group = "brutal_block";
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (mPtr != getPlayer())
        {
            updateBrutalNpcGuard(duration);
            return;
        }
        if (!Settings::game().mBrutalEnabled
            || (!Settings::game().mPlayerActiveShieldBlock && !Settings::game().mDarkMessiahSwordParry))
        {
            if (stats.mBrutalBlockRaised && !brutalDmFirstPerson()) mAnimation->disable("shield");
            mAnimation->disable(group);
            mBrutalBlock = BrutalBlock::None;
            stats.mBrutalBlockRaised = stats.mBrutalBlockImpact = stats.mBrutalParry = false;
            stats.mBrutalParryResult = BrutalParry_None;
            return;
        }
        const BrutalBlock before = mBrutalBlock;

        if (mBrutalBlock != BrutalBlock::None && !mAnimation->isPlaying(group))
            mBrutalBlock = BrutalBlock::None; // Lowered, or cleared by another state change.

        bool hasShield = false;
        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            // Two-handed weapons retain the shield's inventory slot, but cannot
            // use it. A staff raises its own parry even when that slot is occupied.
            hasShield = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId);
        }
        const bool parry = !hasShield && Settings::game().mDarkMessiahSwordParry
            && (CharacterBrutal::isBrutalOneHanded(mWeaponTypeId) || usesBrutalPairedWeapon());
        static const std::string parryBreak = "brutal_parrybreak";
        const bool able = (hasShield || parry) && !mAnimation->isPlaying(parryBreak) && !isBrutalComboActive()
            && CharacterBrutal::brutalSimulationTime() >= stats.mBrutalGuardBrokenUntil
            && (!(Settings::game().mBrutalEnabled && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat)
                || stats.getFatigue().getCurrent() > 0.f)
            && stats.mBrutalSlidePhase == 0 && !stats.mBrutalSlideAttack
            && !isDead() && !stats.isDead() && !stats.isParalyzed() && !isKnockedDown() && !isKnockedOut()
            && stats.getDrawState() == DrawState::Weapon && mWeaponTypeId != ESM::WeaponType::Spell && isReadyToBlock()
            && (mHitState == CharState_None || mHitState == CharState_Block) && !isScriptedAnimPlaying()
            && !MWBase::Environment::get().getWorld()->isSwimming(mPtr);
        const bool wanted = able && stats.mBrutalBlockRequested
            && (parry || (hasShield && Settings::game().mPlayerActiveShieldBlock));
        if (!brutalDmFirstPerson() || !mAnimation->hasAnimation(group))
        {
            // Classic hands can use the guard mechanics independently of imported clips.
            const bool wasRaised = stats.mBrutalBlockRaised;
            if (wanted && !wasRaised)
            {
                stats.mBrutalBlockRaisedAt = CharacterBrutal::brutalSimulationTime();
                if (hasShield && mAnimation->hasAnimation("shield"))
                    playBlendedAnimation("shield", Priority_Block, MWRender::BlendMask_LeftArm, false,
                        0.f, "start", "stop", .5f, 0);
            }
            else if (!wanted && wasRaised)
            {
                stats.mBrutalBlockLoweredAt = CharacterBrutal::brutalSimulationTime();
                mAnimation->disable("shield");
            }
            stats.mBrutalBlockRaised = wanted;
            stats.mBrutalParry = wanted && parry;
            stats.mBrutalBlockImpact = false;
            stats.mBrutalParryResult = BrutalParry_None;
            mBrutalBlock = wanted ? BrutalBlock::Holding : BrutalBlock::None;
            return;
        }

        const bool attacking = mUpperBodyState == UpperBodyState::AttackWindUp
            || mUpperBodyState == UpperBodyState::AttackRelease || mUpperBodyState == UpperBodyState::AttackEnd;
        const bool wallRecovery = mUpperBodyState == UpperBodyState::AttackEnd
            && mBrutalFast == BrutalFast::None && mAttackStrength < 0.f;
        if (wanted && brutalChargedAvailable() && attacking && !wallRecovery && !mBrutalGuardCharge)
        {
            // Source replaces even an in-flight attack with parry immediately.
            // Already delivered hits remain; fading attack layers must not emit
            // any further hit, offhand strike or queued continuation.
            cancelBrutalAttackForBlock();
        }

        const bool matchGuardPhase
            = !mAnimation->activeSourceHasTextKey("brutal_block: start", "brutal_block: dagger arm frame");
        const bool shieldOverlay
            = mAnimation->activeSourceHasTextKey("brutal_block: start", "brutal_block: shield overlay");
        const auto computeGuardStartPoint = [&](bool toRaise) {
            if (!matchGuardPhase)
                return 0.f;
            const float start = mAnimation->getTextKeyTime(group + ": start");
            const float loopStart = mAnimation->getTextKeyTime(group + ": loop start");
            const float cur = mAnimation->getCurrentTime(group);
            if (start < 0.f || loopStart <= start)
                return 0.f;
            if (toRaise)
            {
                if (shieldOverlay)
                {
                    const float stop = mAnimation->getTextKeyTime(group + ": stop");
                    return stop > start ? (loopStart - start) / (stop - start) : 0.f;
                }
                const float lowerStart = mAnimation->getTextKeyTime(group + ": lower start");
                const float stop = mAnimation->getTextKeyTime(group + ": stop");
                if (lowerStart < 0.f || stop <= lowerStart || cur < lowerStart)
                    return 0.f;
                const float lowerFrac = std::clamp((cur - lowerStart) / (stop - lowerStart), 0.f, 1.f);
                const float targetTime = start + (1.f - lowerFrac) * (loopStart - start);
                return std::clamp((targetTime - start) / (stop - start), 0.f, 1.f);
            }
            if (cur < start)
                return 0.f;
            const float raiseFrac = std::clamp((cur - start) / (loopStart - start), 0.f, 1.f);
            return 1.f - raiseFrac;
        };
        const auto disableBlockHits = [&]() {
            for (int i = 1; i <= 3; ++i)
                mAnimation->disable("brutal_blockhit" + std::to_string(i));
        };
        if (wanted && (mBrutalBlock == BrutalBlock::None || mBrutalBlock == BrutalBlock::Lowering)
            && mUpperBodyState == UpperBodyState::WeaponEquipped)
        {
            mBrutalGuardCharge = false;
            const float startPoint = mBrutalBlock == BrutalBlock::Lowering ? computeGuardStartPoint(true) : 0.f;
            MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
            mAnimation->disable(group);
            playBlendedAnimation(group, Priority_Block, MWRender::BlendMask_UpperBody, false, 1.f, "start", "stop",
                startPoint, std::numeric_limits<uint32_t>::max());
            mBrutalBlock = BrutalBlock::Raising;
        }
        else if (!wanted && (mBrutalBlock == BrutalBlock::Raising || mBrutalBlock == BrutalBlock::Holding))
        {
            const bool canPlayLower = able
                || ((hasShield || parry) && !mAnimation->isPlaying(parryBreak) && !isBrutalComboActive()
                    && !isDead() && !stats.isDead() && !stats.isParalyzed() && !isKnockedDown() && !isKnockedOut()
                    && stats.getDrawState() == DrawState::Weapon && mWeaponTypeId != ESM::WeaponType::Spell
                    && isReadyToBlock() && (mHitState == CharState_None || mHitState == CharState_Block)
                    && !isScriptedAnimPlaying() && !MWBase::Environment::get().getWorld()->isSwimming(mPtr));
            if (canPlayLower)
            {
                const float startPoint = !shieldOverlay && mBrutalBlock == BrutalBlock::Raising
                    ? computeGuardStartPoint(false) : 0.f;
                MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
                // Drop any lingering blockhit overlay (Priority_Knockdown) so it does not
                // hide lower start..stop underneath and snap straight to idle when it ends.
                disableBlockHits();
                mAnimation->disable(group);
                playBlendedAnimation(group, Priority_Block, MWRender::BlendMask_UpperBody, true, 1.f, "lower start",
                    "stop", startPoint, 0);
                mBrutalBlock = BrutalBlock::Lowering;
            }
            else
            {
                disableBlockHits();
                mAnimation->disable(group);
                mBrutalBlock = BrutalBlock::None;
            }
        }

        if (mBrutalBlock == BrutalBlock::Raising
            && mAnimation->getCurrentTime(group) >= mAnimation->getTextKeyTime(group + ": loop start"))
            mBrutalBlock = BrutalBlock::Holding;

        bool raised = mBrutalBlock == BrutalBlock::Raising || mBrutalBlock == BrutalBlock::Holding;
        const bool wasRaised = before == BrutalBlock::Raising || before == BrutalBlock::Holding;
        if (raised && !wasRaised)
            stats.mBrutalBlockRaisedAt = CharacterBrutal::brutalSimulationTime();
        else if (!raised && wasRaised)
            stats.mBrutalBlockLoweredAt = CharacterBrutal::brutalSimulationTime();
        if (stats.mBrutalParryResult == BrutalParry_Broken)
        {
            // Parry_Break_Sword: the guard is knocked open and cannot rise until it recovers.
            if ((raised || wasRaised) && mAnimation->hasAnimation(parryBreak))
            {
                disableBlockHits();
                mAnimation->disable(group);
                playBlendedAnimation(parryBreak, Priority_Knockdown, MWRender::BlendMask_UpperBody, true, 1.f,
                    "start", "stop", 0.f, 0);
                mBrutalBlock = BrutalBlock::None;
                raised = false;
                stats.mBrutalBlockLoweredAt = CharacterBrutal::brutalSimulationTime();
            }
        }
        else if (stats.mBrutalParryResult != BrutalParry_None)
            stats.mBrutalBlockImpact = true; // Parry_Parry_Sword plays A, B or C.
        stats.mBrutalParryResult = BrutalParry_None;
        if (stats.mBrutalBlockImpact && raised && mAnimation->hasAnimation("brutal_blockhit1"))
        {
            const std::string impact = chooseRandomGroup("brutal_blockhit");
            {
                MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
                for (int i = 1; i <= 3; ++i)
                    mAnimation->disable("brutal_blockhit" + std::to_string(i));
                playBlendedAnimation(impact, Priority_Knockdown, MWRender::BlendMask_UpperBody, true, 1.f, "start",
                    "stop", 0.f, 0);
            }
        }
        stats.mBrutalBlockImpact = false;
        stats.mBrutalBlockRaised = raised;
        stats.mBrutalParry = raised && !hasShield;
    }

    void CharacterController::cancelBrutalAttackForBlock()
    {
        if (mPtr == getPlayer())
            endBrutalAdrenalineClash(mPtr, "cancelled");
        finalizeMeleeStroke(true);
        if (mBrutalFallPreview)
            cancelBrutalCombo();
        if (mAnimation)
        {
            mAnimation->disable(mCurrentWeapon);
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                mAnimation->detachArrow();
            else
                reattachCrossbowBoltIfReloading();
        }
        const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(mPtr);
        // A release may already have preceded the block. In that case the next
        // press is fresh immediately, without demanding an extra release frame.
        mBrutalAttackCancelled = controls ? controls->mUse != AttackType::NoAttack
                                         : mPtr.getClass().getCreatureStats(mPtr).getAttackingOrSpell();
        mUpperBodyState = UpperBodyState::WeaponEquipped;
        resetTransientBrutalCombatState(false);
    }

    bool CharacterController::isReadyToBlock() const
    {
        if (usesBrutalPairedWeapon())
            return true;
        if (mAnimation && mAnimation->useBrutalStaffSet() && brutalStaffWeapon(mWeaponTypeId))
            return true; // The staff guard is a two-handed parry, not a shield stance.
        return mAnimation && updateCarriedLeftVisible(mWeaponTypeId);
    }

    bool CharacterController::isBrutalMeleeAttackActive() const
    {
        return mWeaponTypeId != ESM::WeaponType::PickProbe
            && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee
            && ((mUpperBodyState >= UpperBodyState::AttackWindUp && mUpperBodyState <= UpperBodyState::AttackEnd)
                || mBrutalFast != BrutalFast::None || mBrutalCombo != BrutalCombo::None
                || isBrutalNpcActionOffensive()
                || mGroundFinisher || mBackstab.mPhase == BrutalBackstabPhase::Executing
                || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None);
    }
}
