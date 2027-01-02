/*
 * OpenMW - The completely unofficial reimplementation of Morrowind
 *
 * This file (characternpcactions.cpp) is part of the OpenMW package.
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

#include "brutalfootsteps.hpp"
#include "brutaloptions.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwphysics/playerkinetics.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm/records.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/rng.hpp>
#include <components/settings/values.hpp>

#include "../mwrender/animation.hpp"
#include "../mwrender/brutalblood.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwrender/projectilemodel.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwphysics/raycasting.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/player.hpp"

#include "actorutil.hpp"
#include "archertactics.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "meleeocclusion.hpp"
#include "movement.hpp"
#include "npcpairedcombat.hpp"
#include "npcstats.hpp"
#include "weapontype.hpp"

namespace MWMechanics::CharacterBrutal
{
    namespace
    {
        struct BrutalNpcWaypoint
        {
            float t;
            float x;
            float y;
        };
    }

    std::string_view rangedSearchGroup(const ESM::RefId& type)
    {
        if (type == ESM::WeaponType::MarksmanCrossbow)
            return "brutal_crossbow_search";
        if (type == ESM::WeaponType::MarksmanThrown)
            return "brutal_throw_search";
        return "brutal_bow_search";
    }

    std::string_view brutalNpcActionGroupName(MWMechanics::BrutalNpcAction action)
    {
        using A = MWMechanics::BrutalNpcAction;
        switch (action)
        {
            case A::DodgeLeft: return "brutal_npc_dodge_left";
            case A::DodgeRight: return "brutal_npc_dodge_right";
            case A::DodgeBackSmall: return "brutal_npc_dodge_back_small";
            case A::DodgeBackMedium: return "brutal_npc_dodge_back_medium";
            case A::DodgeStrikeLeft: return "brutal_npc_dodgestrike_left";
            case A::DodgeStrikeRight: return "brutal_npc_dodgestrike_right";
            case A::ShieldBash: return "brutal_npc_bash";
            case A::MeleeKick: return "brutal_npc_kick";
            case A::Shove: return "brutal_npc_shove";
            case A::ShoulderBash: return "brutal_npc_shoulder_bash";
            case A::BlockAttack: return "brutal_npc_block_attack";
            case A::AttackRight: return "brutal_npc_attack_right";
            case A::AttackFast: return "brutal_npc_attack_fast";
            case A::AttackJump: return "brutal_npc_attack_jump";
            case A::AttackForward: return "brutal_npc_attack_forward";
            case A::AttackLong: return "brutal_npc_attack_long";
            case A::WeaponCheck: return "brutal_npc_weapon_check";
            case A::WeaponCounter: return "brutal_npc_weapon_counter";
            case A::RetreatThrust: return "brutal_npc_retreat_thrust";
            case A::KickSwing: return "brutal_npc_kick_swing";
            case A::None: default: return {};
        }
    }

    osg::Vec2f sampleBrutalNpcActionPos(MWMechanics::BrutalNpcAction action, float time)
    {
        using A = MWMechanics::BrutalNpcAction;
        auto sample = [time](const BrutalNpcWaypoint* pts, std::size_t count, float scale) -> osg::Vec2f {
            if (count == 0 || time <= pts[0].t)
                return { 0.f, 0.f };
            for (std::size_t i = 1; i < count; ++i)
            {
                if (time <= pts[i].t)
                {
                    const float span = std::max(1e-4f, pts[i].t - pts[i - 1].t);
                    const float u = std::clamp((time - pts[i - 1].t) / span, 0.f, 1.f);
                    return {
                        (pts[i - 1].x + (pts[i].x - pts[i - 1].x) * u) * scale,
                        (pts[i - 1].y + (pts[i].y - pts[i - 1].y) * u) * scale
                    };
                }
            }
            return { pts[count - 1].x * scale, pts[count - 1].y * scale };
        };
        // Front-loaded athletic burst on dodges so an NPC physically exits a
        // player kick/swing cone within 0.35s with ZERO i-frames, then plants feet cleanly.
        static constexpr BrutalNpcWaypoint kDodgeLeft[] = {
            { 0.f, 0.f, 0.f }, { 0.140f, -40.0f, 0.f }, { 0.280f, -72.0f, 0.f },
            { 0.420f, -84.0f, 0.f }, { 0.620f, -86.0f, 0.f }, { 0.833f, -86.0f, 0.f }
        };
        static constexpr BrutalNpcWaypoint kDodgeRight[] = {
            { 0.f, 0.f, 0.f }, { 0.140f, 40.0f, 0.f }, { 0.280f, 72.0f, 0.f },
            { 0.420f, 84.0f, 0.f }, { 0.650f, 86.0f, 0.f }, { 0.917f, 86.0f, 0.f }
        };
        static constexpr BrutalNpcWaypoint kDodgeBackSmall[] = {
            { 0.f, 0.f, 0.f }, { 0.160f, 0.f, -38.0f }, { 0.320f, 0.f, -66.0f },
            { 0.550f, 0.f, -74.0f }, { 0.833f, 0.f, -74.0f }
        };
        static constexpr BrutalNpcWaypoint kDodgeBackMedium[] = {
            { 0.f, 0.f, 0.f }, { 0.167f, 0.f, -54.0f }, { 0.333f, 0.f, -102.0f },
            { 0.500f, 0.f, -118.0f }, { 0.700f, 0.f, -124.0f }, { 0.958f, 0.f, -124.0f }
        };
        static constexpr BrutalNpcWaypoint kDodgeStrikeLeft[] = {
            { 0.f, 0.f, 0.f }, { 0.160f, -44.0f, 0.f }, { 0.320f, -76.0f, 4.0f },
            { 0.550f, -82.0f, 12.0f }, { 0.850f, -76.0f, 26.0f },
            { 1.150f, -66.0f, 52.0f }, { 1.500f, -64.0f, 58.0f }, { 1.917f, -62.0f, 60.0f }
        };
        static constexpr BrutalNpcWaypoint kDodgeStrikeRight[] = {
            { 0.f, 0.f, 0.f }, { 0.160f, 44.0f, 0.f }, { 0.320f, 76.0f, 4.0f },
            { 0.550f, 82.0f, 12.0f }, { 0.850f, 76.0f, 26.0f },
            { 1.200f, 66.0f, 54.0f }, { 1.650f, 64.0f, 62.0f }, { 2.083f, 62.0f, 64.0f }
        };
        static constexpr BrutalNpcWaypoint kShieldBash[] = {
            { 0.f, 0.f, 0.f }, { 0.500f, 0.8f, 28.0f }, { 1.000f, -4.6f, 52.3f },
            { 1.500f, 0.0f, 55.3f }
        };
        static constexpr BrutalNpcWaypoint kMeleeKick[] = {
            { 0.f, 0.f, 0.f }, { 0.450f, 0.f, 28.0f }, { 0.850f, 0.f, 28.0f },
            { 1.375f, 0.f, 22.0f }
        };
        // The palm shove compensates for this step in npc_shoves.py.
        static constexpr BrutalNpcWaypoint kShove[] = {
            { 0.14f, 0.f, 0.f }, { .25f, 0.f, 7.36f }, { .36f, 0.f, 16.f }
        };
        // Close the gap during the split step. The left foot lands at .35
        // and stays put through impact, even if proximity cut the step short.
        static constexpr BrutalNpcWaypoint kShoulder[] = {
            { .18f, 0.f, 0.f }, { .22f, 0.f, 6.f }, { .30f, 0.f, 28.f }, { .35f, 0.f, 36.f }
        };
        static constexpr BrutalNpcWaypoint kBlockAttack[] = {
            { 0.f, 0.f, 0.f }, { 0.292f, 4.1f, -12.0f }, { 0.583f, 5.2f, -11.2f },
            { 0.875f, -1.7f, 27.0f }, { 1.167f, -4.9f, 58.8f }, { 1.458f, -2.3f, 66.5f },
            { 1.833f, 0.0f, 92.1f }
        };
        static constexpr BrutalNpcWaypoint kAttackRight[] = {
            { 0.f, 0.f, 0.f }, { 0.417f, 0.f, -8.0f }, { 0.833f, 0.f, 51.6f },
            { 1.250f, 0.f, 69.8f }, { 1.667f, 0.f, 92.1f }
        };
        static constexpr BrutalNpcWaypoint kAttackFast[] = {
            { 0.f, 0.f, 0.f }, { 0.458f, 0.f, 23.5f }, { 0.917f, 0.f, 45.9f },
            { 1.375f, 0.f, 80.0f }, { 1.833f, 0.f, 96.4f }, { 1.917f, 0.f, 100.7f }
        };
        static constexpr BrutalNpcWaypoint kRetreatThrust[] = {
            { 0.f, 0.f, 0.f }, { .15f, 0.f, -11.f }, { .34f, 0.f, -37.f },
            { .52f, 0.f, -42.f }, { .88f, 0.f, -48.f }
        };
        static constexpr BrutalNpcWaypoint kKickSwing[] = {
            { 0.f, 0.f, 0.f }, { .45f, 0.f, 22.f }, { .86f, 0.f, 22.f },
            { 1.11f, 0.f, 32.f }, { 1.34f, 0.f, 58.f }, { 1.55f, 0.f, 62.f }
        };
        switch (action)
        {
            case A::WeaponCheck: return sample(kShieldBash, std::size(kShieldBash), .45f);
            case A::WeaponCounter: return sample(kBlockAttack, std::size(kBlockAttack), .50f);
            case A::RetreatThrust: return sample(kRetreatThrust, std::size(kRetreatThrust), 1.f);
            case A::KickSwing: return sample(kKickSwing, std::size(kKickSwing), 1.f);
            case A::DodgeLeft: return sample(kDodgeLeft, std::size(kDodgeLeft), 1.0f);
            case A::DodgeRight: return sample(kDodgeRight, std::size(kDodgeRight), 1.0f);
            case A::DodgeBackSmall: return sample(kDodgeBackSmall, std::size(kDodgeBackSmall), 1.0f);
            case A::DodgeBackMedium: return sample(kDodgeBackMedium, std::size(kDodgeBackMedium), 1.0f);
            case A::DodgeStrikeLeft: return sample(kDodgeStrikeLeft, std::size(kDodgeStrikeLeft), 1.0f);
            case A::DodgeStrikeRight: return sample(kDodgeStrikeRight, std::size(kDodgeStrikeRight), 1.0f);
            case A::ShieldBash: return sample(kShieldBash, std::size(kShieldBash), 0.80f);
            case A::BlockAttack: return sample(kBlockAttack, std::size(kBlockAttack), 0.75f);
            case A::AttackRight: return sample(kAttackRight, std::size(kAttackRight), 0.65f);
            case A::AttackFast: return sample(kAttackFast, std::size(kAttackFast), 0.75f);
            case A::Shove: return sample(kShove, std::size(kShove), 1.f);
            case A::ShoulderBash: return sample(kShoulder, std::size(kShoulder), 1.f);
            case A::MeleeKick: return sample(kMeleeKick, std::size(kMeleeKick), 0.80f);
            case A::None:
            default:
                return { 0.f, 0.f };
        }
    }
}

namespace MWMechanics
{
    namespace
    {
        const std::string sSwordWipe = "brutal_sword_wipe";

        struct BrutalNpcStrikeParams
        {
            float mStrength = -1.f;
            float mExtraPush = 0.f;
        };

        BrutalNpcStrikeParams brutalNpcActionStrikeParams(MWMechanics::BrutalNpcAction action, bool secondStroke = false)
        {
            using A = MWMechanics::BrutalNpcAction;
            switch (action)
            {
                case A::AttackFast: return { secondStroke ? 0.55f : 0.50f, 0.f };
                case A::AttackJump: return { 1.f, 0.f };
                case A::AttackLong:
                case A::AttackForward: return { 0.90f, 0.f };
                case A::WeaponCounter: return { 0.85f, 0.f };
                case A::RetreatThrust: return { 0.66f, 0.f };
                case A::BlockAttack: return { 0.90f, 150.f };
                case A::DodgeStrikeLeft:
                case A::DodgeStrikeRight:
                case A::AttackRight: return { 0.80f, 0.f };
                case A::KickSwing: return { 0.78f, 0.f };
                default: return {};
            }
        }

        // Piecewise-linear horizontal travel curves derived from Dark Messiah's
        // npc_guard_combat_animations.mdl mstudiomovement_t (converted to Morrowind
        // local X=right, Y=forward via DmInch = 1.8426555, scaled to ~75-80% for

        MWRender::Animation::AnimPriority brutalSlidePriority()
        {
            // The authored low body/camera wins over weapon and movement tracks.
            // Arms keep the slide pose at rest, but an ordinary weapon attack can
            // override them without outranking a death or knockdown interruption.
            MWRender::Animation::AnimPriority priority(Priority_Scripted);
            priority[MWRender::BoneGroup_LeftArm] = Priority_Hit;
            priority[MWRender::BoneGroup_RightArm] = Priority_Hit;
            return priority;
        }
    }

    void CharacterController::resetTransientBrutalCombatState(bool resetButton)
    {
        mPendingSwordMiss.reset();
        mBrutalStrokeInterrupted = false;
        mReadyToHit = false;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mBrutalOffhandType = -1;
        mBrutalOffhandStrength = 0.f;
        mBrutalBowRepeatUntil = -1.;
        mBrutalBowRepeatQueued = mBrutalBowFastDraw = false;
        mBrutalChargedHold = mBrutalGuardCharge = false;
        mBrutalGuardPress = false;
        mBrutalGuardHeld = 0.f;
        mBrutalNeutralAttack = false;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        mBrutalFastIndex = 0;
        mBrutalFastHeld = 0.f;
        if (resetButton)
            mBrutalFastButton = false;
        resetBrutalFastContinuation();
        mResetIdleOnAttackEnd = false;
        if (mPtr.getRefData().getCustomData() && mPtr.getClass().isActor())
        {
            auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            stats.mBrutalPowerCounter = {};
            stats.mBrutalSlashRight = false;
            stats.mBrutalSlideAttack = false;
        }
    }

    void CharacterController::resetBrutalGuardAndPairedState()
    {
        mBrutalBlock = BrutalBlock::None;
        mBrutalGuardLatch = {};
        mBrutalPickupItem = {};
        mBrutalPickupGroup.clear();
        mBrutalBowKickTarget = {};
        mBrutalBowKickWeapon = {};
        if (mAnimation)
        {
            mAnimation->disable("brutal_block");
            mAnimation->disable("brutal_parrybreak");
            if (!mBrutalNpcGuardGroup.empty())
                mAnimation->disable(mBrutalNpcGuardGroup);
            if (!mPairedGroup.empty())
                mAnimation->disable(mPairedGroup);
        }
        mBrutalNpcGuardGroup.clear();
        mPairedGroup.clear();
        if (mPtr.getRefData().getCustomData() && mPtr.getClass().isActor())
        {
            auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            stats.mBrutalBlockRequested = stats.mBrutalBlockRaised = stats.mBrutalBlockImpact = stats.mBrutalParry = false;
            stats.mBrutalParryResult = BrutalParry_None;
            stats.mBrutalNpcGuardRequested = false;
            stats.mBrutalAdrenalineClashGuard = false;
            stats.mBrutalBlockAttackBracing = false;
            stats.mBrutalGuardUntil = 0.0;
            stats.mBrutalPickupPhase = 0;
            stats.mBrutalPickupTarget = {};
        }
    }

    void CharacterController::reattachCrossbowBoltIfReloading() const
    {
        if (!mAnimation || mWeaponTypeId != ESM::WeaponType::MarksmanCrossbow
            || mUpperBodyState != UpperBodyState::AttackEnd || !mPtr.getClass().hasInventoryStore(mPtr))
            return;
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
        const auto ammoType = getWeaponType(ESM::WeaponType::MarksmanCrossbow)->mAmmoType;
        if (ammo != inv.end() && ammo->getType() == ESM::Weapon::sRecordId
            && ammo->get<ESM::Weapon>()->mBase->mData.mType == ammoType)
            mAnimation->attachArrow();
    }

    void CharacterController::cancelBrutalActionsForFormChange()
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        stats.mBrutalPowerCounter = {};
        finalizeMeleeStroke(true);
        const bool hadBrutalMotion = stats.mBrutalSlidePhase != 0 || stats.mBrutalSliding || stats.mBrutalRushing;
        cancelGroundFinisher();
        cancelBackstab(false);
        cancelDaggerThrowStance(false, false);
        cancelAdrenalineFinisher();
        cancelBrutalSlide();
        cancelBrutalCombo();
        cancelBrutalWeaponWipe();
        cancelBrutalNpcAction();
        cancelBrutalPlayerKick();
        cancelAttackForKick();
        mPendingSwordMiss.reset();
        if (mAnimation)
        {
            for (const char* group : { "brutal_kick", "brutal_kick1h", "brutal_kick1h_low",
                     "brutal_shieldbash", "brutal_block", "brutal_parrybreak", "shield" })
                mAnimation->disable(group);
        }
        mBrutalBlock = BrutalBlock::None;
        mBrutalChargedHold = mBrutalGuardCharge = false;
        mBrutalGuardPress = false;
        mBrutalGuardHeld = 0.f;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        mBrutalFastIndex = 0;
        mBrutalFastButton = false;
        mBrutalFastHeld = 0.f;
        resetBrutalFastContinuation();
        stats.mBrutalBlockRequested = stats.mBrutalBlockRaised = stats.mBrutalBlockImpact = stats.mBrutalParry = false;
        stats.mBrutalParryResult = BrutalParry_None;
        stats.mPowerStrike = {};
        stats.mBrutalComboMultiplier = 1.f;
        stats.mBrutalFastStrike = false;
        stats.mBrutalOffhandStrike = false;
        stats.mBrutalSlideAttack = false;
        stats.mBrutalSlashRight = false;
        stats.mBrutalRushing = false;
        stats.mBrutalRushStrike = false;
        stats.mBrutalFallStrike = false;
        if (hadBrutalMotion && mPtr == getPlayer())
            MWBase::Environment::get().getWorld()->clearActorExternalVelocity(mPtr);
    }

    bool CharacterController::usesNpcMeleeRig() const
    {
        return mPtr.getClass().isNpc() || (mAnimation && mAnimation->usesCreatureMelee());
    }

    bool CharacterController::usesCreatureSpecials() const
    {
        return mAnimation && mAnimation->usesCreatureSpecials();
    }

    bool CharacterController::canCreatureSpecialKick() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Kick);
    }

    bool CharacterController::canCreatureSpecialJump() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Jump);
    }

    bool CharacterController::canCreatureSpecialGrab() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Grab);
    }

    bool CharacterController::canCreatureSpecialGuard() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Guard);
    }

    bool CharacterController::canCreatureSpecialBash() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Bash);
    }

    bool CharacterController::usesBrutalNpcMeleeMovement() const
    {
        const auto& cls = mPtr.getClass();
        return mPtr != getPlayer() && usesNpcMeleeRig() && Settings::game().mBrutalEnabled
            && Settings::game().mDarkMessiahNpcCombat && cls.getCreatureStats(mPtr).getAiSequence().isInCombat()
            && isWeaponOrToolType(mWeaponTypeId)
            && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee;
    }

    ESM::RefNum CharacterController::getWeaponWipeItem(bool manual) const
    {
        const bool bladed = mWeaponTypeId == ESM::WeaponType::LongBladeOneHand
            || mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand;
        if (!bladed || mUpperBodyState != UpperBodyState::WeaponEquipped
            || !brutalDmFirstPerson() || (!manual && !Settings::game().mBrutalWeaponBlood) || mWeapon.isEmpty()
            || mInJump || isKnockedDown() || isKnockedOut() || isRecovery() || isScriptedAnimPlaying()
            || mBrutalBlock != BrutalBlock::None || mBrutalCombo != BrutalCombo::None
            || mGroundFinisher || mBackstab.mPhase != BrutalBackstabPhase::None
            || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
            || getAttackingOrSpell() || !mAnimation->hasAnimation(sSwordWipe)
            || mAnimation->isPlaying("brutal_kick1h") || mAnimation->isPlaying("brutal_kick1h_low"))
            return {};

        const auto world = MWBase::Environment::get().getWorld();
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const DrawState requiredState = manual ? DrawState::Weapon : DrawState::Nothing;
        if (stats.getDrawState() != requiredState || stats.isDead() || stats.isParalyzed()
            || stats.inPairedAnimation() || stats.mBrutalCarryingObject || stats.mBrutalSlidePhase != 0
            || stats.mBrutalBlockRequested || !world->isFirstPerson() || !world->isOnGround(mPtr)
            || world->isSwimming(mPtr) || world->isFlying(mPtr)
            || (!manual && world->getPlayer().isInCombat()))
            return {};
        if (manual)
        {
            const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(mPtr);
            if (controls && controls->mUse != AttackType::NoAttack)
                return {};
        }

        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (right == inventory.end() || *right != mWeapon)
            return {};
        const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (left != inventory.end() && left->getType() != ESM::Armor::sRecordId)
            return {};
        return mWeapon.getCellRef().getRefNum();
    }

    bool CharacterController::updateBrutalWeaponWipe(int requestKind)
    {
        const auto request = static_cast<MWWorld::Player::WeaponWipeRequest>(requestKind);
        if (request == MWWorld::Player::WeaponWipeRequest::None && !mBrutalWipeWeapon.isSet())
            return false;
        const bool manual = mBrutalWipeWeapon.isSet()
            ? mBrutalWipeManual
            : (request == MWWorld::Player::WeaponWipeRequest::Manual);
        const auto item = getWeaponWipeItem(manual);
        if (mBrutalWipeWeapon.isSet())
        {
            if (item == mBrutalWipeWeapon && mAnimation->isPlaying(sSwordWipe))
                return true;
            cancelBrutalWeaponWipe();
            return false;
        }

        auto* blood = MWRender::BrutalBlood::get();
        auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        if (!item.isSet() || !animation || (!manual && (!blood || !blood->isBloody(item))))
            return false;

        MWRender::Animation::AnimPriority priority = Priority_Weapon;
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        mBrutalWipeWeapon = item;
        mBrutalWipeManual = manual;
        playBlendedAnimation(sSwordWipe, priority, MWRender::BlendMask_All, true, 1.f, "start", "stop", 0.f, 0);
        if (mAnimation->isPlaying(sSwordWipe))
        {
            animation->setSwordWipeItem(item);
            return true;
        }
        cancelBrutalWeaponWipe();
        return false;
    }

    void CharacterController::cancelBrutalWeaponWipe()
    {
        if (!mBrutalWipeWeapon.isSet())
            return;
        mBrutalWipeWeapon = {};
        mBrutalWipeManual = false;
        if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
            animation->setSwordWipeItem({});
        if (mAnimation)
            mAnimation->disable(sSwordWipe);
    }

    bool CharacterController::hasPhysicalDeath() const
    {
        return Settings::game().mBrutalRagdoll && (mPtr != getPlayer() || brutalPlayerDeathScene())
            && (mPtr.getClass().isNpc() || MWPhysics::findCreatureRig(mPtr));
    }

    bool CharacterController::canSwordClinch() const
    {
        return mAnimation && mPtr.getClass().isNpc() && !isDead() && !mAnimation->isRagdollPose()
            && !isKnockedDown() && !isKnockedOut() && !isScriptedAnimPlaying()
            && mAnimation->hasAnimation("brutal_clinch")
            && mAnimation->hasAnimation("brutal_clinch_win")
            && mAnimation->hasAnimation("brutal_clinch_lose");
    }

    void CharacterController::playPairedAnimation(std::string_view group, float speed, float startPoint)
    {
        if (!mAnimation)
            return;
        // Defer active-group reset across disabling outgoing weapon/guard clips so
        // paired animations (e.g. brutal_clinch) blend smoothly from the live collision
        // pose instead of resetting to empty and snapping in one frame.
        MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        cancelGroundFinisher();
        cancelBackstab(false);
        cancelDaggerThrowStance(false, false);
        cancelAdrenalineFinisher();
        cancelBrutalCombo();
        cancelBrutalWeaponWipe();
        cancelBrutalSlide();
        cancelBrutalNpcAction();
        cancelBrutalPlayerKick();
        finalizeMeleeStroke(true);
        if (!mCurrentWeapon.empty())
            mAnimation->disable(mCurrentWeapon);
        if (!mPairedGroup.empty())
            mAnimation->disable(mPairedGroup);
        if (!mBrutalNpcGuardGroup.empty())
            mAnimation->disable(mBrutalNpcGuardGroup);
        mBrutalNpcGuardGroup.clear();
        stats.mBrutalNpcGuardRequested = false;
        for (std::string_view old : { "brutal_block", "brutal_blockhit1", "brutal_blockhit2",
                 "brutal_blockhit3", "brutal_parrybreak" })
            mAnimation->disable(old);
        resetCurrentHitState();
        resetCurrentMovementState();
        resetCurrentJumpState();
        resetCurrentIdleState();
        resetTransientBrutalCombatState(false);
        mCanCast = mCastingScriptedSpell = false;
        setAttackingOrSpell(false);
        mUpperBodyState = UpperBodyState::WeaponEquipped;
        mBrutalBlock = BrutalBlock::None;
        stats.mPowerStrike = {};
        stats.mBrutalBlockRaised = stats.mBrutalParry = stats.mBrutalBlockImpact = false;
        stats.mBrutalParryResult = BrutalParry_None;
        stats.mBrutalParried = stats.mBrutalGuardBreakRecoil = false;
        stats.mBrutalSlashRight = stats.mBrutalSlideAttack = false;
        stats.setHitRecovery(false);
        stats.setBlock(false);
        mPairedGroup = group;
        // The session is the sole animation owner. Autodisable would expose an
        // armed idle for one frame between a completed clip and the next phase.
        const bool npcRecovery = mPtr != getPlayer() && (group == "brutal_clinch_lose" || group == "brutal_npc_grab");
        mAnimation->play(mPairedGroup, Priority_Knockdown, MWRender::BlendMask_All,
            npcRecovery, speed, "start", "stop", startPoint, 0);
        mAnimation->enableHeadAnimation(false);
    }

    bool CharacterController::updatePairedAnimation(float duration)
    {
        if (mPairedGroup.empty() || !mPtr.getClass().isActor())
            return false;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!stats.inPairedAnimation())
            return false;
        auto world = MWBase::Environment::get().getWorld();
        auto& movement = mPtr.getClass().getMovementSettings(mPtr);
        std::fill(std::begin(movement.mPosition), std::end(movement.mPosition), 0.f);
        std::fill(std::begin(movement.mRotation), std::end(movement.mRotation), 0.f);
        movement.mSpeedFactor = 0.f;
        stats.setAttackingOrSpell(false);
        stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        mAnimation->setLegsYawRadians(0.f);
        mAnimation->setUpperBodyYawRadians(0.f);
        mAnimation->setBodyPitchRadians(0.f);
        mAnimation->enableHeadAnimation(false);
        // The next mechanics step reads the displayed pose to spawn Jolt.
        // Never advance beyond release into the descending follow-through,
        // even at low frame rates.
        float step = std::max(duration, 0.f);
        if (stats.mBrutalGrab == CreatureStats::GrabPhase::Lift)
        {
            const float remaining = mAnimation->getTextKeyTime("brutal_npc_grab: grab release")
                - mAnimation->getCurrentTime(mPairedGroup);
            step = std::min(step, std::max(0.f, remaining));
        }
        const osg::Vec3f rootMotion = mAnimation->runAnimation(step);
        const float yaw = mPtr.getRefData().getPosition().rot[2];
        osg::Vec3f velocity;
        if (stats.mBrutalClinchActive)
            velocity = osg::Quat(yaw, osg::Vec3f(0, 0, 1)) * stats.mBrutalClinchVelocity;
        else if (stats.mBrutalGrab == CreatureStats::GrabPhase::Reach)
            velocity = osg::Quat(yaw, osg::Vec3f(0, 0, 1)) * stats.mBrutalGrabVelocity;
        // Preserve authored exit root motion through the usual collision solver.
        if (stats.mBrutalClinchActive && stats.mBrutalClinchPhase >= 3 && mPtr != getPlayer() && duration > 0.f)
            velocity += rootMotion / duration * mPtr.getCellRef().getScale();
        world->queueMovement(mPtr, velocity);
        mSkipAnim = false;
        return true;
    }

    void CharacterController::finishPairedAnimation(bool preserveRecovery)
    {
        if (mPairedGroup.empty())
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        stats.mBrutalClinchBlendOut = .2f;
        if (preserveRecovery && mAnimation && mAnimation->isPlaying(mPairedGroup))
        {
            // Continue the existing NPC follow-through as genuine full-body
            // recovery, without replaying its first frame when the player exits.
            mCurrentHit = mPairedGroup;
            mHitState = CharState_Hit;
            stats.setHitRecovery(true);
        }
        else if (mAnimation)
            mAnimation->disable(mPairedGroup);
        mPairedGroup.clear();
        stats.setAttackingOrSpell(false);
        stats.mBrutalBlockLoweredAt = CharacterBrutal::brutalSimulationTime();
        mBrutalComboRelease = true;
        mSmoothedSpeed = osg::Vec2f();
        if (mAnimation)
            mAnimation->enableHeadAnimation(!stats.isDead());
    }

    bool CharacterController::stagger(std::string_view preferred, float maximumDuration)
    {
        // The standing kick recoil lasts longer than the player's next boot. Finish the current
        // authored reaction instead of restarting it forever; every hit still owns damage/push.
        if (preferred.starts_with("brutal_push_") && isRecovery() && mCurrentHit.starts_with("brutal_push_"))
            return false;
        // A damage receipt can upgrade a small flinch once, but must not restart
        // a full-body reaction on every following hit. Named kicks remain separate.
        if (preferred.empty() && isRecovery() && !isUpperBodyRecovery())
            return false;
        if (mPtr.getClass().isActor()
            && (isPairedHitProtected(mPtr)
                || mPtr.getClass().getCreatureStats(mPtr).mBrutalGrab == CreatureStats::GrabPhase::Reach))
            return false; // The paired animation owns recovery until it releases this actor.
        const bool playerStandUp = mPtr == getPlayer()
            && (preferred == "brutal_standup_front" || preferred == "brutal_standup_back");
        if (!mAnimation || !mPtr.getClass().isActor() || (mPtr == getPlayer() && !playerStandUp)
            || mPtr.getClass().getCreatureStats(mPtr).isDead() || isDead()
            || mAnimation->isRagdollPose() || (!playerStandUp && (isKnockedDown() || isKnockedOut()))
            || isScriptedAnimPlaying())
            return false;

        std::string group{ preferred };
        if (group.empty() || !mAnimation->hasAnimation(group))
            group = usesNpcMeleeRig() ? "brutal_hit" : "";
        if (!mAnimation->hasAnimation(group))
            group = chooseRandomGroup("hit");
        // Some creatures only own a knockdown: that is still their reaction to a blow.
        if (!mAnimation->hasAnimation(group) && !mPtr.getClass().isNpc())
            group = "knockdown";
        if (!mAnimation->hasAnimation(group))
            return false;

        // Disable the source of weapon/cast text keys before clearing its pending result.
        // Recovery is controller state, not an overlay that leaves a hidden attack running.
        cancelBrutalNpcAction();
        finalizeMeleeStroke(true);
        if (!mCurrentWeapon.empty())
            mAnimation->disable(mCurrentWeapon);
        mReadyToHit = false;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mCanCast = false;
        mCastingScriptedSpell = false;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        mBrutalFastIndex = 0;
        resetBrutalFastContinuation();
        setAttackingOrSpell(false);
        // The disabled weapon animation may be an equip or unequip that has not reached its
        // attach/detach key yet; that key will not come, so finish the change here.
        if (mUpperBodyState == UpperBodyState::Equipping)
        {
            mAnimation->showWeapons(true);
            if (mAnimation->useShieldAnimations())
            {
                mAnimation->disable("shield");
                mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
            }
        }
        if (mUpperBodyState == UpperBodyState::Unequipping)
        {
            mAnimation->showWeapons(false);
            if (!mAnimation->useShieldAnimations())
                mAnimation->showCarriedLeft(updateCarriedLeftVisible(ESM::RefId{}));
            mUpperBodyState = UpperBodyState::None;
            mWeaponTypeId = ESM::RefId{};
        }
        else if (mUpperBodyState != UpperBodyState::None)
            mUpperBodyState = UpperBodyState::WeaponEquipped;
        mResetIdleOnAttackEnd = false;

        resetCurrentHitState();
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!mBrutalNpcGuardGroup.empty())
            mAnimation->disable(mBrutalNpcGuardGroup);
        mBrutalNpcGuardGroup.clear();
        stats.mBrutalNpcGuardRequested = stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        const bool adaptive = (usesNpcMeleeRig() || canCreatureSpecialGuard()) && Settings::game().mDarkMessiahNpcCombat;
        if (!adaptive)
            stats.mBrutalFastPressure = 0;
        stats.mBrutalGuardBreakingAttack = false;
        if (!adaptive)
            stats.mBrutalGuardCooldownUntil = std::max(stats.mBrutalGuardCooldownUntil, CharacterBrutal::brutalSimulationTime() + .8);
        mBrutalBlock = BrutalBlock::None;
        stats.mBrutalSlashRight = false;
        stats.mBrutalSlideAttack = false;
        stats.setBlock(false);
        stats.setHitRecovery(true);
        mHitState = CharState_Hit;
        mCurrentHit = std::move(group);
        float speed = 1.f;
        if (maximumDuration > 0.f)
        {
            const float length = mAnimation->getTextKeyTime(mCurrentHit + ": stop")
                - mAnimation->getTextKeyTime(mCurrentHit + ": start");
            speed = std::max(1.f, length / maximumDuration);
        }
        if (mCurrentHit == "brutal_standup_front" || mCurrentHit == "brutal_standup_back")
            mAnimation->play(mCurrentHit, Priority_Knockdown, MWRender::BlendMask_All, true, 1.f, "start", "stop", 0.f, 0);
        else
            playBlendedAnimation(mCurrentHit, Priority_Knockdown, MWRender::BlendMask_All,
                true, speed, "start", "stop", 0.f, 0);
        return true;
    }

    namespace
    {
        constexpr std::string_view BrutalPickupGroup = "brutal_npc_pickup";
        constexpr std::string_view BrutalPickupTableGroup = "brutal_npc_pickup_table";

        bool hasPickupClip(const MWRender::Animation& animation, std::string_view group)
        {
            return animation.hasAnimation(group)
                && animation.getTextKeyTime(std::string(group) + ": pickup contact") >= 0.f;
        }
    }

    bool CharacterController::canBrutalPickup() const
    {
        return mAnimation && mPtr.getClass().isNpc() && mPtr != getPlayer()
            && hasPickupClip(*mAnimation, BrutalPickupGroup);
    }

    bool CharacterController::hasClearBrutalPickupLine(const MWWorld::Ptr& item) const
    {
        if (item.isEmpty() || !item.isInCell() || !mPtr.isInCell())
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const osg::Vec3f itemPos = world->getLooseEquipmentPosition(item);
        const osg::Vec3f from = getMeleeAim(mPtr).first;
        const osg::Vec3f to = itemPos + osg::Vec3f(0.f, 0.f, 2.f);
        const auto* rays = world->getRayCasting();
        const auto obstruction = rays->castRay(from, to, { mPtr, item }, {}, CharacterBrutal::sBackstabObstruction);
        if (!obstruction.mHit)
            return true;
        // Some loose items rest on a tabletop with their origin slightly below its surface.
        // Allow reaching just above that support, while still tracing against cover on the way.
        if (obstruction.mHitNormal.z() < .7f || (obstruction.mHitPos - itemPos).length2() > 8.f * 8.f)
            return false;
        const osg::Vec3f aboveSupport(itemPos.x(), itemPos.y(), obstruction.mHitPos.z() + 2.f);
        return !rays->castRay(from, aboveSupport, { mPtr, item }, {}, CharacterBrutal::sBackstabObstruction).mHit;
    }

    bool CharacterController::hasClearBrutalPickupReach(const MWWorld::Ptr& item) const
    {
        if (item.isEmpty() || !item.isInCell() || !mPtr.isInCell())
            return false;
        const auto* actorCell = mPtr.getCell();
        const auto* itemCell = item.getCell();
        if (actorCell != itemCell && (!actorCell->isExterior() || !itemCell->isExterior()
                || actorCell->getCell()->getWorldSpace() != itemCell->getCell()->getWorldSpace()))
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const osg::Vec3f actorPos = mPtr.getRefData().getPosition().asVec3();
        const osg::Vec3f itemPos = world->getLooseEquipmentPosition(item);
        const float height = itemPos.z() - actorPos.z();
        if (!canReachBrutalPickupHeight(height) || (itemPos - actorPos).length2() > 160.f * 160.f)
            return false;
        return hasClearBrutalPickupLine(item);
    }

    bool CharacterController::isBrutalPickingUp() const
    {
        return mHitState != CharState_None && !mBrutalPickupGroup.empty() && mCurrentHit == mBrutalPickupGroup
            && mAnimation && mAnimation->isPlaying(mBrutalPickupGroup);
    }

    namespace
    {
        bool isShove(BrutalNpcAction action)
        {
            return action == BrutalNpcAction::Shove || action == BrutalNpcAction::ShoulderBash;
        }

        // A drawn dagger, unlike a short sword, can turn out of the way
        // without sweeping across the target. TES3 groups both as short blades.
        bool isShoveDagger(const MWWorld::Ptr& weapon)
        {
            if (weapon.isEmpty() || weapon.getType() != ESM::Weapon::sRecordId)
                return false;
            const auto& record = *weapon.get<ESM::Weapon>()->mBase;
            if (record.mData.mType != ESM::WeaponType::ShortBladeOneHand)
                return false;
            const auto model = record.mModel.getNormalized();
            return model.value().find("dagger") != std::string_view::npos
                || model.value().find("tanto") != std::string_view::npos
                || (record.mData.mWeight <= 3.f && record.mData.mSpeed >= 2.f);
        }

        BrutalNpcAction shoveFor(const MWWorld::Ptr& actor, const ESM::RefId& type, const MWWorld::Ptr& weapon)
        {
            if (actor.getClass().hasInventoryStore(actor))
            {
                const auto& inv = actor.getClass().getInventoryStore(actor);
                const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (left != inv.end() && !(left->getType() == ESM::Armor::sRecordId
                        && (getWeaponType(type)->mFlags & ESM::WeaponType::TwoHanded)))
                    return BrutalNpcAction::None;
            }
            if (type == ESM::WeaponType::Spell || type == ESM::WeaponType::MarksmanThrown
                || isShoveDagger(weapon))
                return BrutalNpcAction::Shove;
            if (type != ESM::WeaponType::HandToHand && getWeaponType(type)->mWeaponClass != ESM::WeaponType::Melee)
                return BrutalNpcAction::None;
            if (actor.getClass().getCreatureStats(actor).getAttribute(ESM::Attribute::Strength).getModified() >= 75.f)
                return BrutalNpcAction::ShoulderBash;
            return type == ESM::WeaponType::HandToHand ? BrutalNpcAction::Shove : BrutalNpcAction::None;
        }

        std::string_view handShoveGroup(const ESM::RefId& type, const MWWorld::Ptr& weapon)
        {
            if (type == ESM::WeaponType::Spell || weapon.isEmpty())
                return "brutal_npc_shove";
            if (type == ESM::WeaponType::MarksmanThrown && weapon.getType() == ESM::Weapon::sRecordId)
            {
                // A knife pinched by its blade cannot stay between open
                // fingers. Use the same mesh classification as the thrower.
                const auto model = Misc::ResourceHelpers::correctMeshPath(
                    weapon.get<ESM::Weapon>()->mBase->mModel.getNormalized());
                const auto* mount = MWRender::getThrownWeaponModel(model);
                if (mount && mount->mKind == MWRender::ThrownWeaponModel::Grip::Blade)
                    return "brutal_npc_shove";
            }
            return "brutal_npc_shove_armed";
        }

        bool chooseShove(const CreatureStats& stats, BrutalNpcAction candidate, float chance)
        {
            const auto last = stats.mBrutalNpcCombat.mLastAction;
            if (last == candidate)
                chance *= .35f;
            else if (last == BrutalNpcAction::MeleeKick)
                chance = 1.f - (1.f - chance) * .35f;
            return Misc::Rng::rollClosedProbability(MWBase::Environment::get().getWorld()->getPrng()) < chance;
        }

        float guardBreakerReach(BrutalNpcAction action)
        {
            if (action == BrutalNpcAction::Shove)
                return 54.f;
            if (action == BrutalNpcAction::ShoulderBash)
                return 66.f;
            return action == BrutalNpcAction::WeaponCheck ? 56.f : 66.f;
        }

        std::optional<osg::Vec3f> bowKickDirection(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target,
            float reach, float minDot = .5f)
        {
            const auto world = MWBase::Environment::get().getWorld();
            if (target.isEmpty() || !target.getRefData().isEnabled() || !target.getRefData().getBaseNode()
                || !target.getClass().isMobile(target)
                || target.getClass().getCreatureStats(target).isDead()
                || !target.getClass().getCreatureStats(target).mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
                || !isInMeleeReach(attacker, target, reach) || !world->isOnGround(attacker)
                || world->isSwimming(attacker) || world->isFlying(attacker))
                return std::nullopt;
            const auto& pos = attacker.getRefData().getPosition();
            osg::Vec3f away = target.getRefData().getPosition().asVec3() - pos.asVec3();
            away.z() = 0.f;
            const osg::Vec3f forward(std::sin(pos.rot[2]), std::cos(pos.rot[2]), 0.f);
            if (away.normalize() < .001f || forward * away < minDot || !world->getLOS(attacker, target)
                || isNpcMeleeOccluded(attacker, target, getMeleeTorsoPosition(target)))
                return std::nullopt;
            // Eye-level visibility can miss low cover between the kicking leg and its target.
            const auto hip = [&](const MWWorld::Ptr& actor) {
                return actor.getRefData().getPosition().asVec3()
                    + osg::Vec3f(0, 0, world->getHalfExtents(actor).z() * .85f);
            };
            if (world->getRayCasting()->castRay(hip(attacker), hip(target), { attacker, target }, {},
                    CharacterBrutal::sBackstabObstruction).mHit)
                return std::nullopt;
            return away;
        }
    }

    bool CharacterController::isBrutalBowKicking() const
    {
        return mAnimation && (mCurrentHit == CharacterBrutal::sBowKick || mCurrentHit == CharacterBrutal::sCrossbowKick)
            && mAnimation->isPlaying(mCurrentHit);
    }

    void CharacterController::updateRangedSearch(bool searching)
    {
        if (!mAnimation)
            return;
        const bool active = searching && ArcherTactics::supports(mWeaponTypeId)
            && mUpperBodyState == UpperBodyState::WeaponEquipped && mHitState == CharState_None;
        const auto group = CharacterBrutal::rangedSearchGroup(mWeaponTypeId);
        for (std::string_view name : { "brutal_bow_search", "brutal_throw_search", "brutal_crossbow_search" })
            if ((!active || name != group) && mAnimation->isPlaying(name))
                mAnimation->disable(name);
        if (!active)
            return;
        if (mAnimation->hasAnimation(group) && !mAnimation->isPlaying(group))
            playBlendedAnimation(std::string(group), Priority_Weapon, MWRender::BlendMask_All, true, 1.f,
                "start", "stop", 0.f, 0);
    }

    void CharacterController::cancelMissileWindup()
    {
        if (mAnimation && mPtr != getPlayer() && ArcherTactics::supports(mWeaponTypeId)
            && mUpperBodyState == UpperBodyState::AttackWindUp)
        {
            mAnimation->disable(mCurrentWeapon);
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                mAnimation->detachArrow();
            mReadyToHit = false;
            mUpperBodyState = UpperBodyState::WeaponEquipped;
            mPtr.getClass().getCreatureStats(mPtr).setAttackingOrSpell(false);
        }
    }

    void CharacterController::cancelNpcAttackWindup()
    {
        if (mPtr == getPlayer())
            return;
        if (mUpperBodyState != UpperBodyState::AttackWindUp && !mBrutalChargedHold)
            return;
        finalizeMeleeStroke(true);
        if (mAnimation)
        {
            if (auto* weaponAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation))
                weaponAnim->clearLiveWeaponThreat(true);
            if (!mCurrentWeapon.empty())
                mAnimation->disable(mCurrentWeapon);
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                mAnimation->detachArrow();
            else
                reattachCrossbowBoltIfReloading();
        }
        if (mUpperBodyState == UpperBodyState::AttackWindUp)
            mUpperBodyState = UpperBodyState::WeaponEquipped;
        resetTransientBrutalCombatState(false);
        mPtr.getClass().getCreatureStats(mPtr).setAttackingOrSpell(false);
    }

    bool CharacterController::startBrutalRangedDefense(const MWWorld::Ptr& target)
    {
        if (!Settings::game().mDarkMessiahNpcCombat || mPtr == getPlayer() || !mAnimation
            || mHitState != CharState_None || isBrutalNpcActionActive()
            || mUpperBodyState < UpperBodyState::WeaponEquipped || CharacterBrutal::brutalSimulationTime() < mBrutalRangedDefenseReadyAt)
            return false;
        // Only between spells. Never consume a spell request, break a cast,
        // or switch to the weapon which may still be in the inventory slot.
        if (mWeaponTypeId == ESM::WeaponType::Spell)
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            if (mUpperBodyState != UpperBodyState::WeaponEquipped || getAttackingOrSpell()
                || stats.getDrawState() != DrawState::Spell || !hasBrutalNpcAction(BrutalNpcAction::Shove)
                || stats.getFatigue().getCurrent() < stats.getFatigue().getModified() * .30f
                || !bowKickDirection(mPtr, target, 28.f)
                || !startBrutalNpcAction(BrutalNpcAction::Shove, target))
                return false;
            mBrutalRangedDefenseReadyAt = CharacterBrutal::brutalSimulationTime() + 10.;
            return true;
        }
        const auto kick = mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow ? CharacterBrutal::sCrossbowKick : CharacterBrutal::sBowKick;
        if (!mPtr.getClass().isNpc() || !mAnimation->hasAnimation(kick))
            return false;
        const auto weaponClass = getWeaponType(mWeaponTypeId)->mWeaponClass;
        if ((weaponClass != ESM::WeaponType::Ranged && weaponClass != ESM::WeaponType::Thrown)
            || mWeapon.isEmpty())
            return false;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (slot == inventory.end() || *slot != mWeapon)
            return false;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isParalyzed() || stats.getKnockedDown() || stats.getHitRecovery()
            || stats.getDrawState() != DrawState::Weapon)
            return false;
        auto fatigue = stats.getFatigue();
        const float cost = std::max(1.f, fatigue.getBase() * .15f);
        const float minimumFatigue = std::max(cost, fatigue.getModified() * .30f);
        if (fatigue.getCurrent() < minimumFatigue || !bowKickDirection(mPtr, target, 28.f))
            return false;
        const double now = CharacterBrutal::brutalSimulationTime();
        auto& pressure = target.getClass().getCreatureStats(target).mBrutalNpcCombat;
        if (target == getPlayer() && pressure.kickInProgress(now))
            return false;
        if (weaponClass == ESM::WeaponType::Thrown && mUpperBodyState == UpperBodyState::WeaponEquipped
            && shoveFor(mPtr, mWeaponTypeId, mWeapon) == BrutalNpcAction::Shove
            && chooseShove(stats, BrutalNpcAction::Shove, .70f)
            && startBrutalNpcAction(BrutalNpcAction::Shove, target))
        {
            mBrutalRangedDefenseReadyAt = now + 10.;
            return true;
        }
        if (!stagger(kick))
            return false;
        if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
            mAnimation->detachArrow();
        fatigue.setCurrent(fatigue.getCurrent() - cost);
        stats.setFatigue(fatigue);
        mBrutalBowKickTarget = MWWorld::SafePtr(target);
        mBrutalBowKickWeapon = mWeapon.getCellRef().getRefNum();
        mBrutalRangedDefenseReadyAt = now + 10.;
        if (target == getPlayer())
        {
            pressure.mLastIncomingKick = now;
            if (weaponClass == ESM::WeaponType::Thrown)
            {
                stats.mBrutalNpcCombat.mLastAction = BrutalNpcAction::MeleeKick;
                stats.mBrutalNpcCombat.mLastActionAt = now;
            }
        }
        ++stats.mBrutalKickAttempt;
        return true;
    }

    void CharacterController::hitBrutalBowKick()
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const MWWorld::Ptr target = std::exchange(mBrutalBowKickTarget, {}).ptrOrEmpty();
        const ESM::RefNum weapon = std::exchange(mBrutalBowKickWeapon, {});
        if (target.isEmpty() || !weapon.isSet() || !isBrutalBowKicking() || stats.isDead() || stats.isParalyzed()
            || stats.getKnockedDown() || stats.getDrawState() != DrawState::Weapon)
            return;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        // Inventory transfers preserve RefNum but can leave another Ptr in the world registry.
        // Compare the equipped instance's identity directly; resolving a SafePtr can reject the same bow.
        if (slot == inventory.end() || slot->getCellRef().getRefNum() != weapon)
            return;
        const auto away = bowKickDirection(mPtr, target, 46.f);
        if (!away)
            return;
        auto& env = MWBase::Environment::get();
        if (target == getPlayer() && env.getWorld()->getGodModeState())
            return;
        if (target == getPlayer())
        {
            const bool exhaustedKnockdown = rollExhaustedPlayerGuardBreakerKnockdown(target);
            const float pushSpeed = exhaustedKnockdown ? 280.f : 250.f;
            const float liftFactor = exhaustedKnockdown ? .20f : .35f;
            env.getWorld()->applyNpcKick(
                target, *away * pushSpeed + osg::Vec3f(0.f, 0.f, pushSpeed * liftFactor), mPtr, exhaustedKnockdown);
        }
        else
            env.getWorld()->addActorExternalVelocity(target, *away * 250.f);
        if (Settings::game().mBrutalCombatSounds)
            env.getSoundManager()->playSound3D(target, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);
        env.getLuaManager()->onHit(mPtr, target, {}, {}, -1, 1.f, -1.f, 5.f, true,
            getMeleeTorsoPosition(target), true, DamageSourceType::Melee,
            0, false, false, -1, false, nullptr, false, false, Settings::game().mBrutalCombatSounds);
    }

    bool CharacterController::hasBrutalNpcAction(BrutalNpcAction action) const
    {
        if (!mAnimation || action == BrutalNpcAction::None)
            return false;
        if (action == BrutalNpcAction::ShoulderBash && !mWeapon.isEmpty()
            && (getWeaponType(mWeaponTypeId)->mFlags & ESM::WeaponType::TwoHanded))
            return hasPairedNpcAction(action);
        if (action == BrutalNpcAction::Shove)
            return mAnimation->hasAnimation(handShoveGroup(mWeaponTypeId, mWeapon));
        const std::string_view group = CharacterBrutal::brutalNpcActionGroupName(action);
        return !group.empty() && mAnimation->hasAnimation(group);
    }

    bool CharacterController::hasPairedNpcAction(BrutalNpcAction action) const
    {
        return mAnimation && mAnimation->hasNpcPairedGroup(CharacterBrutal::brutalNpcActionGroupName(action));
    }

    float CharacterController::getNpcPairedReach() const
    {
        if (!mAnimation || !Settings::game().mDarkMessiahNpcCombat)
            return 0.f;
        return NpcPairedCombat::reach(mPtr, *mAnimation);
    }

    float CharacterController::getNpcMeleeReach() const
    {
        if (!mAnimation || mPtr == getPlayer())
            return 0.f;
        if (const float paired = getNpcPairedReach(); paired > 0.f)
            return paired;
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalMeleeGeometry)
            return 0.f;
        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return 0.f;

        ESM::RefId weapType;
        const auto weaponSlot = getActiveWeapon(mPtr, &weapType);
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const bool unarmed = weapType == ESM::WeaponType::HandToHand;

        const float factor = mPtr.getCellRef().getScale();
        osg::Vec3f scale(factor, factor, factor);
        mPtr.getClass().adjustScale(mPtr, scale, true);
        const float radius = MWBase::Environment::get().getWorld()->getHalfExtents(mPtr).y();

        if (unarmed)
        {
            if (!mAnimation->supportsNpcUnarmedSweep())
                return 0.f;
            // Match WeaponSweep unarmed collider (synthetic hand + tipExtension 8 + forwardBias 22)
            // plus ordinary punching hand extension (~28u) relative to actor root.
            const float gap = 64.f * scale.x() - radius;
            return std::clamp(gap, 30.f, 70.f);
        }

        if (weaponSlot == inv.end() || !isWeaponType(weapType)
            || getWeaponType(weapType)->mWeaponClass != ESM::WeaponType::Melee)
            return 0.f;

        float base = 0.f;
        const float tip = mAnimation->getNpcMeleeWeaponTip(&base);
        if (tip <= 0.f)
            return 0.f;
        const float rawLen = std::max(0.f, tip - base);
        // Mirror computeWeaponColliderAdjust NPC tipExtension (weaponsweep.cpp) so AI stops
        // within real physical sweep reach of short/medium/long 1H weapons rather than vanilla 128u.
        const float tipExt = std::clamp(rawLen > 1.f ? rawLen * 0.36f : 45.f * 0.36f, 8.f, 24.f);
        constexpr float handExtension = 30.f;
        const float gap = (handExtension + tip + tipExt) * scale.x() - radius;
        return std::clamp(gap, 34.f, 250.f);
    }

    bool CharacterController::isBrutalNpcDodging() const
    {
        switch (mBrutalNpcAction)
        {
            case BrutalNpcAction::DodgeLeft:
            case BrutalNpcAction::DodgeRight:
            case BrutalNpcAction::DodgeBackSmall:
            case BrutalNpcAction::DodgeBackMedium:
            case BrutalNpcAction::DodgeStrikeLeft:
            case BrutalNpcAction::DodgeStrikeRight:
                return true;
            default:
                return false;
        }
    }

    bool CharacterController::isBrutalNpcDodgeEscapePhase() const
    {
        if (!isBrutalNpcDodging() || !mAnimation || mBrutalNpcActionGroup.empty())
            return false;
        return mAnimation->getCurrentTime(mBrutalNpcActionGroup) < 0.42f;
    }

    bool CharacterController::isBrutalNpcActionOffensive() const
    {
        switch (mBrutalNpcAction)
        {
            case BrutalNpcAction::DodgeStrikeLeft:
            case BrutalNpcAction::DodgeStrikeRight:
            case BrutalNpcAction::ShieldBash:
            case BrutalNpcAction::MeleeKick:
            case BrutalNpcAction::Shove:
            case BrutalNpcAction::ShoulderBash:
            case BrutalNpcAction::BlockAttack:
            case BrutalNpcAction::AttackRight:
            case BrutalNpcAction::AttackFast:
            case BrutalNpcAction::AttackForward:
            case BrutalNpcAction::AttackLong:
            case BrutalNpcAction::AttackJump:
            case BrutalNpcAction::WeaponCheck:
            case BrutalNpcAction::WeaponCounter:
            case BrutalNpcAction::RetreatThrust:
            case BrutalNpcAction::KickSwing:
                return true;
            default:
                return false;
        }
    }

    bool CharacterController::isBrutalPlayerKicking() const
    {
        if (!mAnimation)
            return false;
        return mAnimation->isPlaying("brutal_kick") || mAnimation->isPlaying("brutal_kick1h")
            || mAnimation->isPlaying("brutal_kick1h_low");
    }

    void CharacterController::armBrutalPlayerKick(const MWBase::MechanicsManager::BrutalPlayerKickConfig& config)
    {
        MWBase::Environment::get().getWorld()->getPlayer().mKickContacts = {};
        mBrutalPlayerKick = {};
        mBrutalPlayerKick.mArmed = true;
        mBrutalPlayerKick.mConfig = config;
        if (mPtr.getClass().isActor() && !mBrutalWasKicking)
        {
            ++mPtr.getClass().getCreatureStats(mPtr).mBrutalKickAttempt;
            mBrutalWasKicking = true;
        }
    }

    void CharacterController::cancelBrutalPlayerKick()
    {
        mBrutalPlayerKick = {};
    }

    void CharacterController::updateBrutalPlayerKick(float duration)
    {
        if (!mBrutalPlayerKick.mArmed)
            return;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown()
            || stats.mBrutalClinchActive || stats.mBrutalCarryingObject
            || world->isSwimming(mPtr))
        {
            cancelBrutalPlayerKick();
            return;
        }
        if (!isBrutalPlayerKicking())
        {
            if (!world->getPlayer().mKickContacts.mResolved)
                MWBase::Environment::get().getLuaManager()->playerKickResolved(
                    mPtr, "miss", MWWorld::Ptr(), osg::Vec3f(), osg::Vec3f(), 0, false, false);
            cancelBrutalPlayerKick();
            return;
        }
        auto* npcAnim = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        if (!npcAnim)
            return;

        osg::Vec3f currBoot, hipWorld;
        float kickTime = 0.f;
        float kickElev = 0.f;
        if (!npcAnim->sampleProceduralKickBoot(currBoot, hipWorld, kickTime, kickElev))
            return;

        const bool expiredKick = kickTime > 0.46f;
        // Only bridge an expired kick when a frame hitch actually vaulted past 0.46s from
        // inside the active extension window (< 0.38s), never from post-peak retraction.
        if (expiredKick && (!mBrutalPlayerKick.mHasPrevBoot || mBrutalPlayerKick.mPrevKickTime >= 0.38f
                || world->getPlayer().mKickContacts.mResolved))
        {
            if (!world->getPlayer().mKickContacts.mResolved)
            {
                world->getPlayer().mKickContacts.mResolved = true;
                MWBase::Environment::get().getLuaManager()->playerKickResolved(
                    mPtr, "miss", MWWorld::Ptr(), osg::Vec3f(), osg::Vec3f(), 0, false, false);
            }
            return;
        }

        if (!mBrutalPlayerKick.mHasPrevBoot)
        {
            // Start from an actual sample. A guessed path from the hip
            // would create a spurious impulse on a late first frame.
            mBrutalPlayerKick.mPrevBoot = currBoot;
            mBrutalPlayerKick.mPrevKickTime = kickTime;
            mBrutalPlayerKick.mHasPrevBoot = true;
            return;
        }

        if (kickTime >= 0.13f)
        {
            const float stepDt = std::max(kickTime - mBrutalPlayerKick.mPrevKickTime, std::max(duration, 1e-4f));
            MWBase::World::PlayerKickSweepInput input;
            input.mHipWorld = hipWorld;
            input.mPrevBoot = mBrutalPlayerKick.mPrevBoot;
            input.mCurrBoot = currBoot;
            input.mDt = stepDt;
            // If a frame hitch bridged past 0.46s from inside the extension window, clamp
            // the effective kickTime to peak extension so the final sweep still runs.
            input.mKickTime = expiredKick ? std::clamp(mBrutalPlayerKick.mPrevKickTime + 0.08f, 0.24f, 0.375f) : kickTime;
            input.mKickElevRad = kickElev;
            input.mPushSpeed = mBrutalPlayerKick.mConfig.mPushSpeed;
            input.mSuperKickSpeed = mBrutalPlayerKick.mConfig.mSuperKickSpeed;
            input.mRagdollKickSpeed = mBrutalPlayerKick.mConfig.mRagdollKickSpeed;
            input.mHealthDamage = mBrutalPlayerKick.mConfig.mHealthDamage;
            input.mSuperKickHealthDamage = mBrutalPlayerKick.mConfig.mSuperKickHealthDamage;
            input.mFatigueDamage = mBrutalPlayerKick.mConfig.mFatigueDamage;
            input.mSuperKickId = mBrutalPlayerKick.mConfig.mSuperKickId;
            input.mRagdollEnabled = mBrutalPlayerKick.mConfig.mRagdollEnabled;
            input.mDynamicProps = mBrutalPlayerKick.mConfig.mDynamicProps;
            input.mCombatSounds = mBrutalPlayerKick.mConfig.mCombatSounds;
            input.mKickAlwaysRagdoll = mBrutalPlayerKick.mConfig.mKickAlwaysRagdoll;
            if (world->executePlayerKickBootSweep(input))
                npcAnim->notifyKickContact();
        }

        mBrutalPlayerKick.mPrevBoot = currBoot;
        mBrutalPlayerKick.mPrevKickTime = kickTime;

        if (expiredKick && !world->getPlayer().mKickContacts.mResolved)
        {
            world->getPlayer().mKickContacts.mResolved = true;
            MWBase::Environment::get().getLuaManager()->playerKickResolved(
                mPtr, "miss", MWWorld::Ptr(), osg::Vec3f(), osg::Vec3f(), 0, false, false);
        }
    }

    bool CharacterController::isBrutalPlayerBashing() const
    {
        return mAnimation && mAnimation->isPlaying("brutal_shieldbash");
    }

    bool CharacterController::isBrutalPlayerChargingAttack() const
    {
        if (mWeaponTypeId == ESM::WeaponType::PickProbe || getWeaponType(mWeaponTypeId)->mWeaponClass != ESM::WeaponType::Melee)
            return false;
        if (mUpperBodyState != UpperBodyState::AttackWindUp)
            return false;
        return calculateWindUp() >= 0.65f;
    }

    void CharacterController::cancelBrutalNpcAction()
    {
        // The controller can be replaced while its transient brace lives in
        // CreatureStats. Clear it even if this controller owns no action.
        // During world teardown cleared CustomData must never be recreated.
        if (mPtr.getRefData().getCustomData() && mPtr.getClass().isActor())
        {
            mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockAttackBracing = false;
            mPtr.getClass().getCreatureStats(mPtr).mBrutalHitReaction.mCounterUntil = 0.;
        }
        if (mBrutalApproach.active())
        {
            if (mPtr.getRefData().getCustomData())
            {
                auto& stats = mPtr.getClass().getCreatureStats(mPtr);
                stats.mBrutalNpcLeapDrop.reset();
                stats.mBrutalLeapLaunch = {};
            }
            mBrutalApproach = {};
        }
        if (mBrutalNpcAction == BrutalNpcAction::None && mBrutalNpcActionGroup.empty())
            return;
        if (mAnimation && !mBrutalNpcActionGroup.empty())
            mAnimation->disable(mBrutalNpcActionGroup);
        if (mActiveStroke.mNpcAction)
            finalizeMeleeStroke(true);
        mBrutalNpcAction = BrutalNpcAction::None;
        mBrutalNpcActionGroup.clear();
        mBrutalSpellShove = false;
        mBrutalCounterStride = 1.f;
        mBrutalNpcActionAdrenalineCounter = false;
        mBrutalNpcActionTarget = {};
        mBrutalNpcActionWeapon = {};
        mBrutalNpcActionShield = {};
        mBrutalNpcActionHit1Done = false;
        mBrutalNpcActionHit2Done = false;
        mBrutalNpcActionBraceEnded = false;
        mBrutalNpcActionTiming = {};
    }

    bool CharacterController::readyToDodgeBrutalKick() const
    {
        if (readyToStartAttack() || isUpperBodyRecovery())
            return true;
        if (!mAnimation || mBrutalNpcAction != BrutalNpcAction::None)
            return false;
        // The standing kick recoil outlasts the player's kick cooldown; allow
        // dodging out of its late recovery tail so repeated kicks cannot lock out dodges.
        if (mHitState == CharState_Hit && mCurrentHit.starts_with("brutal_push_")
            && mAnimation->isPlaying(mCurrentHit) && mAnimation->getCurrentTime(mCurrentHit) >= 0.55f)
            return true;
        // Post-hit sword follow-through (AttackEnd) has already resolved its strike;
        // allow an alert NPC to sidestep an incoming kick instead of eating it.
        if (mUpperBodyState == UpperBodyState::AttackEnd)
            return true;
        if (mUpperBodyState != UpperBodyState::AttackWindUp || mCurrentWeapon.empty())
            return false;
        const float start = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + getAttackAnimationType() + " start");
        const float time = mAnimation->getCurrentTime(mCurrentWeapon);
        return start >= 0.f && time >= start && time - start <= .60f;
    }

    BrutalNpcCombat::Group CharacterController::getBrutalNpcGroup(const MWWorld::Ptr& target) const
    {
        BrutalNpcCombat::Group group;
        if (target != getPlayer())
            return group;

        // Only sample at a decision, never while advancing an animation.
        const double now = CharacterBrutal::brutalSimulationTime();
        const auto& own = mPtr.getClass().getCreatureStats(mPtr).mBrutalNpcCombat;
        if (now >= own.mLastActionAt && now - own.mLastActionAt <= 4.)
            group.previous = own.mLastAction;
        std::vector<MWWorld::Ptr> nearby;
        MWBase::Environment::get().getMechanicsManager()->getActorsInRange(
            target.getRefData().getPosition().asVec3(), 360.f, nearby);
        for (const auto& other : nearby)
        {
            if (other == mPtr || other == target || !usesNpcMelee(other))
                continue;
            const auto& stats = other.getClass().getCreatureStats(other);
            MWWorld::Ptr opponent;
            if (stats.isDead() || !stats.getAiSequence().getCombatTarget(opponent) || opponent != target)
                continue;
            const auto& policy = stats.mBrutalNpcCombat;
            group.observe(policy.mLastAction, now - policy.mLastActionAt,
                other.getCellRef().getRefNum() < mPtr.getCellRef().getRefNum());
        }
        return group;
    }

    bool CharacterController::startNpcApproach(
        const NpcApproach& plan, const MWWorld::Ptr& target, float retreatSpeed, bool forced)
    {
        // The corridor can be clear even when the capped lunge will fall
        // short. Use only travel up to the hit, never the recovery step.
        // Decline before paying stamina or reserving the target.
        if (plan.active() && !plan.jump() && hasPairedNpcAction(plan.action))
        {
            const float contact = mAnimation->getTextKeyTime(CharacterBrutal::brutalNpcActionGroupName(plan.action), "hit");
            const float reach = getNpcPairedReach();
            if (contact > 0.f && reach > 0.f)
            {
                const float predicted = getDistanceToBounds(mPtr, target) + std::max(0.f, retreatSpeed) * contact;
                if (predicted > plan.travel(contact) + std::min(reach, getMeleeWeaponReach(mPtr, mWeapon)))
                    return false;
            }
        }
        if (!plan.active()
            || !startBrutalNpcAction(plan.action, target, BrutalNpcCombat::Intent::Ordinary, nullptr, forced))
            return false;
        mBrutalApproach = plan;
        if (mBrutalApproach.jump() && mActiveStroke.mActive && mActiveStroke.mNpcAction)
            mActiveStroke.mComboMultiplier = 1.25f + std::clamp(mBrutalApproach.drop * .0035f, 0.f, .35f);
        return true;
    }

    bool CharacterController::startBrutalNpcAction(BrutalNpcAction action, const MWWorld::Ptr& target,
        BrutalNpcCombat::Intent intent, const BrutalNpcCombat::Group* attackers, bool forced,
        float counterContactOverride)
    {
        const bool adrenalineCounter = intent == BrutalNpcCombat::Intent::AdrenalineCounter;
        const bool cancelableOffensiveAction = adrenalineCounter
            && (mBrutalNpcAction == BrutalNpcAction::AttackFast || mBrutalNpcAction == BrutalNpcAction::AttackRight
                || mBrutalNpcAction == BrutalNpcAction::AttackLong || mBrutalNpcAction == BrutalNpcAction::AttackForward
                || mBrutalNpcAction == BrutalNpcAction::RetreatThrust
                || mBrutalNpcAction == BrutalNpcAction::BlockAttack
                || (mBrutalNpcAction == BrutalNpcAction::AttackJump
                    && MWBase::Environment::get().getWorld()->isOnGround(mPtr)));
        if (action == BrutalNpcAction::None || !Settings::game().mBrutalEnabled || !Settings::game().mDarkMessiahNpcCombat
            || (!usesNpcMeleeRig() && !(usesCreatureSpecials()
                && (action == BrutalNpcAction::AttackJump || action == BrutalNpcAction::MeleeKick
                    || action == BrutalNpcAction::ShieldBash || isShove(action))))
            || mPtr == getPlayer()
            || (mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf()) || !mAnimation
            || (mBrutalNpcAction != BrutalNpcAction::None && !forced && !cancelableOffensiveAction))
            return false;
        // A kick/bash cannot displace an immobile creature. Reject before
        // taking fatigue or replacing its weapon pose so AI can choose a blow.
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        // Share every melee decision and its cooldown with the kick. Never
        // substitute for a scripted move, a combo hit or an adrenaline counter.
        if (!forced && !adrenalineCounter && action == BrutalNpcAction::MeleeKick && !target.isEmpty()
            && !stats.mWristWound.active())
        {
            const auto candidate = shoveFor(mPtr, mWeaponTypeId, mWeapon);
            const bool shoulder = candidate == BrutalNpcAction::ShoulderBash;
            if (isShove(candidate) && getDistanceToBounds(mPtr, target) <= (shoulder ? 78.f : 66.f)
                && hasBrutalNpcAction(candidate) && chooseShove(stats, candidate, shoulder ? .55f : .60f))
                action = candidate;
        }
        const bool shove = isShove(action);
        const bool spellShove = action == BrutalNpcAction::Shove && mWeaponTypeId == ESM::WeaponType::Spell;
        if (shove && (shoveFor(mPtr, mWeaponTypeId, mWeapon) != action || stats.mWristWound.active()))
            return false;
        const bool kick = shove || action == BrutalNpcAction::MeleeKick || action == BrutalNpcAction::KickSwing;
        const bool breaker = kick || action == BrutalNpcAction::ShieldBash || action == BrutalNpcAction::WeaponCheck;
        if (breaker && (target.isEmpty() || !target.getClass().isMobile(target)))
            return false;
        std::string_view group = CharacterBrutal::brutalNpcActionGroupName(action);
        if (action == BrutalNpcAction::Shove)
            group = handShoveGroup(mWeaponTypeId, mWeapon);
        const bool dodgeLeft = action == BrutalNpcAction::DodgeLeft;
        if (dodgeLeft || action == BrutalNpcAction::DodgeRight)
        {
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                group = dodgeLeft ? "brutal_bow_dodge_left" : "brutal_bow_dodge_right";
            else if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow)
                group = dodgeLeft ? "brutal_crossbow_dodge_left" : "brutal_crossbow_dodge_right";
            else if (mWeaponTypeId == ESM::WeaponType::MarksmanThrown && mAnimation->hasAnimation("brutal_throw_search"))
                group = dodgeLeft ? "brutal_throw_dodge_left" : "brutal_throw_dodge_right";
        }
        if (group.empty() || !mAnimation->hasAnimation(group))
            return false;
        if (kick && target == getPlayer()
            && target.getClass().getCreatureStats(target).mBrutalNpcCombat.kickInProgress(CharacterBrutal::brutalSimulationTime()))
            return false;
        const bool blockCounter = action == BrutalNpcAction::BlockAttack || action == BrutalNpcAction::WeaponCounter;
        if (action == BrutalNpcAction::WeaponCounter && intent != BrutalNpcCombat::Intent::Counter)
            return false;
        const bool dodge = action == BrutalNpcAction::DodgeLeft || action == BrutalNpcAction::DodgeRight
            || action == BrutalNpcAction::DodgeBackSmall || action == BrutalNpcAction::DodgeBackMedium;
        const bool defensiveDodge = dodge && (intent == BrutalNpcCombat::Intent::KickDodge
            || intent == BrutalNpcCombat::Intent::Recovery || adrenalineCounter);
        const bool kickPushTail = defensiveDodge && intent == BrutalNpcCombat::Intent::KickDodge
            && mHitState == CharState_Hit && mCurrentHit.starts_with("brutal_push_")
            && mAnimation->isPlaying(mCurrentHit) && mAnimation->getCurrentTime(mCurrentHit) >= 0.55f;
        const bool minorRecovery = ((blockCounter || defensiveDodge || adrenalineCounter) && isUpperBodyRecovery())
            || kickPushTail;
        const bool earlyWindup = defensiveDodge
            && (mUpperBodyState == UpperBodyState::AttackWindUp || mUpperBodyState == UpperBodyState::AttackEnd)
            && readyToDodgeBrutalKick();
        const bool wounded = isBrutalWoundedNpc(mPtr);
        if (!forced && wounded
            && (intent == BrutalNpcCombat::Intent::Ordinary || stats.mBrutalNpcCombat.mWoundedEscapeUsed))
            return false;
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || isDead()
            || isKnockedOut() || isKnockedDown() || isScriptedAnimPlaying()
            || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || mAnimation->isRagdollPose()
            || (mHitState != CharState_None && mHitState != CharState_Block && !minorRecovery && !forced)
            || (stats.getHitRecovery() && !minorRecovery && !forced)
            || stats.getDrawState() != (spellShove ? DrawState::Spell : DrawState::Weapon)
            || (spellShove && (mUpperBodyState != UpperBodyState::WeaponEquipped || getAttackingOrSpell()))
            || (mUpperBodyState != UpperBodyState::WeaponEquipped && !earlyWindup && !adrenalineCounter && !forced))
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        if (!world->isOnGround(mPtr) || world->isSwimming(mPtr) || world->isFlying(mPtr))
            return false;

        const auto* wt = getWeaponType(mWeaponTypeId);
        const bool unarmed = mWeaponTypeId == ESM::WeaponType::HandToHand && mWeapon.isEmpty();
        const bool rangedDodge = ArcherTactics::supports(mWeaponTypeId) && (dodgeLeft || action == BrutalNpcAction::DodgeRight);
        const bool thrownShove = action == BrutalNpcAction::Shove && mWeaponTypeId == ESM::WeaponType::MarksmanThrown;
        if (!spellShove && ((!rangedDodge && !thrownShove && wt->mWeaponClass != ESM::WeaponType::Melee)
            || (!unarmed && mWeapon.isEmpty())))
            return false;
        const bool oneHanded = !unarmed && (wt->mFlags & ESM::WeaponType::TwoHanded) == 0;
        if (usesCreatureSpecials() && !usesNpcMeleeRig())
        {
            if (action == BrutalNpcAction::AttackJump && (unarmed || mWeaponTypeId == ESM::WeaponType::SpearTwoWide))
                return false;
            if (action == BrutalNpcAction::ShieldBash && !oneHanded)
                return false;
        }
        // A two-handed fighter can only borrow moves that were actually
        // baked for this grip. In particular there is no 1H combo fallback.
        const bool paired = !oneHanded && !unarmed && hasPairedNpcAction(action);
        const bool approach = action == BrutalNpcAction::AttackJump || action == BrutalNpcAction::AttackLong
            || action == BrutalNpcAction::AttackForward;
        if (approach && (unarmed || (mWeaponTypeId == ESM::WeaponType::SpearTwoWide
                && (!paired || action == BrutalNpcAction::AttackJump))))
            return false;
        if (!paired && (action == BrutalNpcAction::WeaponCounter || action == BrutalNpcAction::WeaponCheck
                || action == BrutalNpcAction::RetreatThrust || action == BrutalNpcAction::KickSwing))
            return false;
        if (!oneHanded && !paired && !approach && !dodge && action != BrutalNpcAction::MeleeKick
            && !(shove && (unarmed || spellShove || thrownShove)))
            return false;

        ESM::RefNum shieldRef;
        bool hasShield = false;
        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            if (!unarmed && !spellShove)
            {
                const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (right == inv.end() || *right != mWeapon)
                    return false;
            }
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            hasShield = left != inv.end() && left->getType() == ESM::Armor::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId);
            if (hasShield)
                shieldRef = left->getCellRef().getRefNum();
        }
        else if (!unarmed && !spellShove)
            return false;
        if ((action == BrutalNpcAction::ShieldBash || action == BrutalNpcAction::BlockAttack) && !hasShield)
            return false;

        // Fatigue checks & costs (DM Stamina_Dodge / melee effort).
        auto fatigue = stats.getFatigue();
        const bool combatCosts
            = Settings::game().mBrutalEnabled && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat;
        float fatigueCost = 0.f;
        if (combatCosts)
        {
            if (action == BrutalNpcAction::DodgeLeft || action == BrutalNpcAction::DodgeRight
                || action == BrutalNpcAction::DodgeBackSmall || action == BrutalNpcAction::DodgeBackMedium)
                fatigueCost = std::max(1.f, fatigue.getBase() * (defensiveDodge ? .04f : .08f));
            else if (action == BrutalNpcAction::DodgeStrikeLeft || action == BrutalNpcAction::DodgeStrikeRight
                || action == BrutalNpcAction::ShieldBash || action == BrutalNpcAction::MeleeKick
                || action == BrutalNpcAction::BlockAttack || action == BrutalNpcAction::AttackFast)
                fatigueCost = std::max(1.f, fatigue.getBase() * 0.10f);
            if (shove)
                fatigueCost = std::max(1.f, fatigue.getBase() * (action == BrutalNpcAction::Shove ? .08f : .12f));
            else if (paired && !dodge && action != BrutalNpcAction::MeleeKick)
            {
                const float fraction = action == BrutalNpcAction::KickSwing || action == BrutalNpcAction::AttackJump
                    ? .15f : action == BrutalNpcAction::WeaponCheck ? .06f : .10f;
                fatigueCost = std::max(1.f, fatigue.getBase() * fraction);
            }
            else if (approach)
                fatigueCost = std::max(1.f, fatigue.getBase() * (action == BrutalNpcAction::AttackJump ? .15f : .10f));
        }
        if (!forced && !adrenalineCounter && (approach || (paired && !dodge)) && combatCosts
            && fatigue.getCurrent() < fatigueCost)
            return false;
        const bool lowReserveEscape = forced || adrenalineCounter
            || (defensiveDodge && intent == BrutalNpcCombat::Intent::KickDodge
                && stats.mBrutalKicksTaken >= 2 && CharacterBrutal::brutalSimulationTime() - stats.mBrutalLastKickTakenAt <= 20.);
        if (!lowReserveEscape && combatCosts && fatigue.getCurrent() < std::max(1.f, fatigueCost * 0.5f))
            return false;

        // A sword can reach much farther than a planted boot or shield.
        // Size a single step from the initial gap and the clip's hit key.
        // Normal collision, ledge and contact checks still apply. The
        // step is fixed at commitment, so the player can still evade it.
        float stride = 1.f;
        if (adrenalineCounter && breaker)
        {
            constexpr float maxStep = 76.f;
            const float reach = guardBreakerReach(action);
            const float contact
                = mAnimation->getTextKeyTime(group, "hit") - mAnimation->getTextKeyTime(group, "start");
            const float travel = CharacterBrutal::sampleBrutalNpcActionPos(action, std::max(0.05f, contact - 0.03f)).y();
            // The horizontal step cannot close a vertical gap. Leave room
            // for the physics tick preceding the impact key.
            constexpr float inset = 16.f;
            const float dz = mPtr.getRefData().getPosition().pos[2] - target.getRefData().getPosition().pos[2];
            if (travel <= 0.f || std::abs(dz) >= reach || !bowKickDirection(mPtr, target, reach + maxStep - inset))
                return false;
            const float advance = getDistanceToBounds(mPtr, target) - reach + inset;
            stride = std::max(1.f, std::min(advance, maxStep) / travel);
        }

        MWRender::Animation::ScopedDeferActiveGroupReset deferActionReset(*mAnimation);
        if ((forced || cancelableOffensiveAction) && mBrutalNpcAction != BrutalNpcAction::None)
            cancelBrutalNpcAction();
        finalizeMeleeStroke(true);
        mBrutalCounterStride = stride;
        mBrutalNpcActionAdrenalineCounter = adrenalineCounter;
        if (minorRecovery || forced || mHitState == CharState_Block)
        {
            // The stock shield recoil uses Priority_Block above the authored
            // full-body action. Its left-arm layer must not survive into bash
            // or Block_attack and pin the shield in the old pose.
            resetCurrentHitState();
            stats.setHitRecovery(false);
        }
        stats.setBlock(false);
        const bool twoHandedKick = action == BrutalNpcAction::MeleeKick && !oneHanded && !paired;
        if (!mCurrentWeapon.empty() && !twoHandedKick)
        {
            mAnimation->disable(mCurrentWeapon);
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                mAnimation->detachArrow();
            else
                reattachCrossbowBoltIfReloading();
        }
        if (!mBrutalNpcGuardGroup.empty())
        {
            if (mBrutalNpcGuardGroup != "shield" || mHitState != CharState_Block || mCurrentHit != "shield")
                mAnimation->disable(mBrutalNpcGuardGroup);
            mBrutalNpcGuardGroup.clear();
        }
        stats.mBrutalNpcGuardRequested = false;
        stats.mBrutalBlockRaised = false;
        stats.mBrutalParry = false;
        stats.mBrutalGuardBreakingAttack = false;
        stats.setAttackingOrSpell(false);
        mBrutalBlock = BrutalBlock::None;
        mPendingSwordMiss.reset();
        mReadyToHit = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mUpperBodyState = UpperBodyState::WeaponEquipped;

        if (fatigueCost > 0.f)
        {
            fatigue.setCurrent(std::max(0.f, fatigue.getCurrent() - fatigueCost));
            stats.setFatigue(fatigue);
        }

        if (thrownShove && group == CharacterBrutal::brutalNpcActionGroupName(BrutalNpcAction::Shove))
            mAnimation->showWeapons(false);
        mBrutalNpcAction = action;
        mBrutalSpellShove = spellShove;
        if (kick)
            ++stats.mBrutalKickAttempt;
        if (!dodge && (!breaker || action == BrutalNpcAction::KickSwing))
        {
            const bool chop = action == BrutalNpcAction::AttackJump
                || (paired && mAnimation->getTextKeyTime(group, "brutal strike chop") >= 0.f);
            const bool thrust = paired && mAnimation->getTextKeyTime(group, "brutal strike thrust") >= 0.f;
            // Lock the attack to the committed clip for both impacts.
            // Another AI request can change the public attack hint.
            mBrutalNpcStrikeType = chop ? ESM::Weapon::AT_Chop
                : thrust ? ESM::Weapon::AT_Thrust : ESM::Weapon::AT_Slash;
            stats.mBrutalAttackKind = mBrutalNpcStrikeType;
        }
        mBrutalNpcActionGroup = std::string(group);
        mBrutalNpcActionTarget = MWWorld::SafePtr(target);
        mBrutalNpcActionWeapon = spellShove || mWeapon.isEmpty() ? ESM::RefNum() : mWeapon.getCellRef().getRefNum();
        mBrutalNpcActionShield = shieldRef;
        mBrutalNpcActionHit1Done = false;
        mBrutalNpcActionHit2Done = false;
        mBrutalNpcActionBraceEnded = false;
        mBrutalNpcActionTiming = {};
        if (target == getPlayer() && isBrutalNpcDodging())
        {
            const auto groupInfo = attackers ? *attackers : getBrutalNpcGroup(target);
            if (groupInfo.count > 1)
            {
                const float length = mAnimation->getTextKeyTime(group, "stop")
                    - mAnimation->getTextKeyTime(group, "start");
                mBrutalNpcActionTiming = BrutalNpcCombat::ActionTiming(length, groupInfo.rank, groupInfo.count);
            }
        }
        if (target == getPlayer())
        {
            stats.mBrutalNpcCombat.mLastAction = action;
            stats.mBrutalNpcCombat.mLastActionAt = CharacterBrutal::brutalSimulationTime();
            if (kick)
                target.getClass().getCreatureStats(target).mBrutalNpcCombat.mLastIncomingKick
                    = stats.mBrutalNpcCombat.mLastActionAt;
        }
        stats.mBrutalBlockAttackBracing = hasShield
            && (action == BrutalNpcAction::BlockAttack || action == BrutalNpcAction::ShieldBash);
        stats.mBrutalNpcCombat.mFreeIdle = 0.f;
        if (wounded)
            stats.mBrutalNpcCombat.mWoundedEscapeUsed = true;
        if (breaker)
        {
            stats.mBrutalNpcCombat.mLightPressure = 0;
            if (fatigue.getCurrent() < fatigue.getBase() * .15f)
                stats.mBrutalNpcCombat.mLowReserveCounterUsed = true;
        }
        float actionSpeed = 1.f;
        float actionStartPoint = 0.f;
        if (adrenalineCounter && breaker)
        {
            const float startT = mAnimation->getTextKeyTime(group, "start");
            const float hitT = mAnimation->getTextKeyTime(group, "hit");
            const float stopT = mAnimation->getTextKeyTime(group, "stop");
            const float contact = hitT - startT;
            const float length = stopT - startT;
            // Inside full 0.10x adrenaline slow-motion, trim only the initial idle-shift
            // pre-roll (before leg lift / shoulder drive) and keep speed gently bounded
            // (<= 2.35x, i.e. <= 0.235x real time) so the counter stays clearly slow-mo
            // while still reaching impact ahead of fast and medium weapons.
            const float preTrim = action == BrutalNpcAction::MeleeKick ? (contact > 0.30f ? 0.11f : 0.f)
                : action == BrutalNpcAction::ShieldBash                ? (contact > 0.28f ? 0.09f : 0.f)
                                                                       : (contact > 0.22f ? 0.06f : 0.f);
            if (preTrim > 0.f && length > preTrim)
                actionStartPoint = std::clamp(preTrim / length, 0.f, 0.16f);
            const float actualTrim = actionStartPoint > 0.f ? actionStartPoint * length : 0.f;
            const float remaining = std::max(0.10f, contact - actualTrim);
            const float aimContact = counterContactOverride > 0.05f ? counterContactOverride : 0.18f;
            if (remaining > aimContact)
                actionSpeed = std::clamp(remaining / aimContact, 1.35f, 2.35f);
            else
                actionSpeed = 1.35f;
        }
        else if (adrenalineCounter && dodge)
        {
            // Smooth slow-motion sidestep/backstep inside 0.10x slow-mo (~0.185x real time)
            // so the defender actively clears the swing arc in visible slow motion as the blade passes.
            actionSpeed = 1.85f;
        }
        if ((intent == BrutalNpcCombat::Intent::Counter || intent == BrutalNpcCombat::Intent::KickDodge
                || adrenalineCounter) && !dodge)
        {
            const char* key = action == BrutalNpcAction::AttackFast ? ": hit1" : ": hit";
            const float contact = mAnimation->getTextKeyTime(std::string(group) + key)
                - mAnimation->getTextKeyTime(std::string(group) + ": start");
            stats.mBrutalHitReaction.mCounterUntil = CharacterBrutal::brutalSimulationTime()
                + std::clamp<double>(contact / actionSpeed, 0., BrutalNpcCombat::CounterPoise);
        }

        const int mask = twoHandedKick ? MWRender::BlendMask_LowerBody | MWRender::BlendMask_Torso
                                       : MWRender::BlendMask_All;
        playBlendedAnimation(mBrutalNpcActionGroup, Priority_Weapon, mask,
            true, actionSpeed, "start", "stop", actionStartPoint, 0);

        if (canUseWeaponSweep() && !mWeapon.isEmpty() && !spellShove && !dodge
            && (!breaker || action == BrutalNpcAction::KickSwing))
        {
            const auto params = brutalNpcActionStrikeParams(action);
            if (params.mStrength > 0.f)
            {
                const float startT = mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "start");
                const float swingT = action == BrutalNpcAction::AttackFast
                    ? mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "swing1")
                    : mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "swing");
                const float fallbackSwing = mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "swing");
                const float kickT = action == BrutalNpcAction::KickSwing
                    ? mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "kick")
                    : -1.f;
                const float windowStart = swingT >= 0.f ? swingT
                    : fallbackSwing >= 0.f              ? fallbackSwing
                    : kickT >= 0.f                      ? (kickT + 0.05f)
                                                        : (std::max(0.f, startT) + 0.05f);
                beginMeleeStroke(makeNpcActionMeleeStroke(params.mStrength, params.mExtraPush, false, windowStart));
            }
        }
        return true;
    }

    bool CharacterController::hasBrutalNpcActionWeapon() const
    {
        if (!mBrutalNpcActionWeapon.isSet())
            return false;
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        return right != inv.end() && right->getCellRef().getRefNum() == mBrutalNpcActionWeapon
            && (!right->getClass().hasItemHealth(*right) || right->getClass().getItemHealth(*right) > 0);
    }

    void CharacterController::updateBrutalNpcAction()
    {
        if (mBrutalNpcAction == BrutalNpcAction::None)
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const auto world = MWBase::Environment::get().getWorld();
        if (!mAnimation || !mAnimation->isPlaying(mBrutalNpcActionGroup)
            || (mBrutalNpcActionWeapon.isSet() && !hasBrutalNpcActionWeapon()) || stats.mWristWound.active()
            || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown()
            || isDead() || isKnockedOut() || isKnockedDown() || isScriptedAnimPlaying()
            || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || mAnimation->isRagdollPose()
            || stats.getDrawState() != (mBrutalSpellShove ? DrawState::Spell : DrawState::Weapon)
            || mUpperBodyState != UpperBodyState::WeaponEquipped
            || world->isSwimming(mPtr))
        {
            cancelBrutalNpcAction();
            return;
        }
        // Keep BlockAttack brace flag active only before "guard end".
        if (mBrutalNpcAction == BrutalNpcAction::BlockAttack || mBrutalNpcAction == BrutalNpcAction::ShieldBash)
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            const bool valid = shield != inv.end() && shield->getCellRef().getRefNum() == mBrutalNpcActionShield
                && shield->getClass().getItemHealth(*shield) > 0;
            stats.mBrutalBlockAttackBracing = valid && (mBrutalNpcAction == BrutalNpcAction::BlockAttack
                ? !mBrutalNpcActionBraceEnded : !mBrutalNpcActionHit1Done);
        }
        else
            stats.mBrutalBlockAttackBracing = false;
        if (mBrutalNpcActionAdrenalineCounter && isBrutalNpcDodging())
        {
            const float startT = mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "start");
            const float curT = mAnimation->getCurrentTime(mBrutalNpcActionGroup);
            if (startT >= 0.f && curT - startT >= 0.35f)
            {
                mAnimation->adjustSpeedMult(mBrutalNpcActionGroup, 1.f);
                mBrutalNpcActionAdrenalineCounter = false;
            }
        }
        // Keep the shoulder-check hitbox active through peak forward torso extension
        // (0.44..0.56s) if the initial hit-key frame narrowly missed while closing.
        if (mBrutalNpcAction == BrutalNpcAction::ShoulderBash && mBrutalNpcActionHit1Done && !mBrutalNpcActionHit2Done)
        {
            const float hitTime = mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "hit");
            const float curTime = mAnimation->getCurrentTime(mBrutalNpcActionGroup);
            if (hitTime >= 0.f && curTime >= hitTime && curTime <= hitTime + 0.12f)
                mBrutalNpcActionHit2Done = hitBrutalNpcGuardBreaker();
        }
    }

    void CharacterController::handleBrutalNpcActionKey(std::string_view action)
    {
        if (mBrutalNpcAction == BrutalNpcAction::None)
            return;
        if (action == "takeoff" && mBrutalApproach.jump())
        {
            if (!mBrutalApproach.launch(mPtr, mBrutalNpcActionTarget.ptrOrEmpty()))
            {
                cancelBrutalNpcAction();
                return;
            }
            mPtr.getClass().getCreatureStats(mPtr).mBrutalNpcLeapDrop = mBrutalApproach.drop;
            return;
        }
        if (action == "guard end")
        {
            if (mBrutalNpcAction == BrutalNpcAction::BlockAttack)
            {
                mBrutalNpcActionBraceEnded = true;
                mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockAttackBracing = false;
            }
            return;
        }
        if (action == "swing" || action == "swing1" || action == "swing2")
        {
            playSwishSound();
            if (canUseWeaponSweep() && !mWeapon.isEmpty() && hasBrutalNpcActionWeapon())
            {
                const bool isHit2 = (action == "swing2");
                const auto params = brutalNpcActionStrikeParams(mBrutalNpcAction, isHit2);
                if (params.mStrength > 0.f)
                {
                    if (!isHit2 && mActiveStroke.mActive && mActiveStroke.mUseSweep && mActiveStroke.mNpcAction
                        && mActiveStroke.mGroup == mBrutalNpcActionGroup && !mBrutalNpcActionHit1Done)
                    {
                        mActiveStroke.mWindowStart = mAnimation->getCurrentTime(mBrutalNpcActionGroup);
                        if (mBrutalApproach.jump())
                            mActiveStroke.mComboMultiplier
                                = 1.25f + std::clamp(mBrutalApproach.drop * .0035f, 0.f, .35f);
                        return;
                    }
                    if (isHit2 && mActiveStroke.mActive)
                        mActiveStroke.mQueueAttackFastSecond = false;
                    auto& stats = mPtr.getClass().getCreatureStats(mPtr);
                    const auto strike = mBrutalNpcStrikeType;
                    stats.mBrutalAttackKind = strike;
                    mAttackType = strike == ESM::Weapon::AT_Chop ? "chop"
                        : strike == ESM::Weapon::AT_Thrust       ? "thrust"
                                                                 : "slash";
                    beginMeleeStroke(makeNpcActionMeleeStroke(
                        params.mStrength, params.mExtraPush, isHit2, mAnimation->getCurrentTime(mBrutalNpcActionGroup)));
                }
            }
            return;
        }
        if (mBrutalNpcAction == BrutalNpcAction::KickSwing)
        {
            if (action == "kick" && !mBrutalNpcActionHit1Done)
            {
                mBrutalNpcActionHit1Done = true;
                hitBrutalNpcGuardBreaker();
            }
            else if (action == "hit" && mBrutalNpcActionHit1Done && !mBrutalNpcActionHit2Done)
            {
                mBrutalNpcActionHit2Done = true;
                if (mActiveStroke.mUseSweep && mActiveStroke.mNpcAction && mActiveStroke.mActive)
                    mActiveStroke.mHitKeySeen = true;
                else
                    hitBrutalNpcActionStrike(.78f, 0.f);
            }
            return;
        }
        if (mBrutalNpcAction == BrutalNpcAction::ShieldBash || mBrutalNpcAction == BrutalNpcAction::MeleeKick
            || mBrutalNpcAction == BrutalNpcAction::WeaponCheck || isShove(mBrutalNpcAction))
        {
            if (action == "hit" && !mBrutalNpcActionHit1Done)
            {
                mBrutalNpcActionHit1Done = true;
                mAnimation->adjustSpeedMult(mBrutalNpcActionGroup, 1.f);
                mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockAttackBracing = false;
                const bool landed = hitBrutalNpcGuardBreaker();
                if (mBrutalNpcAction == BrutalNpcAction::ShoulderBash)
                    mBrutalNpcActionHit2Done = landed;
            }
            return;
        }
        if (mBrutalNpcAction == BrutalNpcAction::AttackFast)
        {
            if (action == "hit1" && !mBrutalNpcActionHit1Done)
            {
                mBrutalNpcActionHit1Done = true;
                if (mActiveStroke.mUseSweep && mActiveStroke.mNpcAction && mActiveStroke.mActive)
                {
                    mActiveStroke.mHitKeySeen = true;
                    // If the AttackFast clip has no swing2 key, defer Stroke 2 until Stroke 1
                    // completes its apex hit frame & post-hit window (H5)!
                    if (mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "swing2") < 0.f && canUseWeaponSweep()
                        && !mWeapon.isEmpty() && hasBrutalNpcActionWeapon())
                    {
                        mActiveStroke.mQueueAttackFastSecond = true;
                    }
                }
                else
                    hitBrutalNpcActionStrike(0.50f, 0.f);
            }
            else if (action == "hit2" && !mBrutalNpcActionHit2Done)
            {
                mBrutalNpcActionHit2Done = true;
                if (mActiveStroke.mUseSweep && mActiveStroke.mNpcAction && mActiveStroke.mActive
                    && mActiveStroke.mSecondStroke)
                {
                    mActiveStroke.mHitKeySeen = true;
                }
                else if (canUseWeaponSweep() && !mWeapon.isEmpty() && hasBrutalNpcActionWeapon())
                {
                    if (mActiveStroke.mActive && !mActiveStroke.mFinalized)
                    {
                        mActiveStroke.mQueueAttackFastSecond = false;
                        finalizeMeleeStroke(false);
                    }
                    const auto params = brutalNpcActionStrikeParams(mBrutalNpcAction, true);
                    beginMeleeStroke(makeNpcActionMeleeStroke(params.mStrength, params.mExtraPush, true, -1.f, true));
                }
                else
                    hitBrutalNpcActionStrike(0.55f, 0.f);
            }
            return;
        }
        if (action == "hit" && !mBrutalNpcActionHit1Done)
        {
            mBrutalNpcActionHit1Done = true;
            if (mActiveStroke.mUseSweep && mActiveStroke.mNpcAction && mActiveStroke.mActive)
            {
                if (mBrutalNpcAction == BrutalNpcAction::AttackJump
                    && (!mBrutalApproach.planted || !MWBase::Environment::get().getWorld()->isOnGround(mPtr)))
                    finalizeMeleeStroke(true);
                else
                    mActiveStroke.mHitKeySeen = true;
                return;
            }
            if (mBrutalNpcAction == BrutalNpcAction::AttackJump
                && (!mBrutalApproach.planted || !MWBase::Environment::get().getWorld()->isOnGround(mPtr)))
                return;
            const auto params = brutalNpcActionStrikeParams(mBrutalNpcAction, false);
            if (params.mStrength > 0.f)
                hitBrutalNpcActionStrike(params.mStrength, params.mExtraPush);
        }
    }

    bool CharacterController::hitBrutalNpcGuardBreaker()
    {
        const auto impact = mBrutalNpcAction == BrutalNpcAction::ShieldBash ? GuardImpact::Shield
            : mBrutalNpcAction == BrutalNpcAction::Shove ? GuardImpact::Shove
            : mBrutalNpcAction == BrutalNpcAction::ShoulderBash ? GuardImpact::Shoulder
            : mBrutalNpcAction == BrutalNpcAction::WeaponCheck ? GuardImpact::Haft
            : mBrutalNpcAction == BrutalNpcAction::KickSwing ? GuardImpact::OpeningKick : GuardImpact::Kick;
        if ((impact == GuardImpact::Haft || impact == GuardImpact::OpeningKick) && !hasBrutalNpcActionWeapon())
            return false;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const MWWorld::Ptr target = mBrutalNpcActionTarget.ptrOrEmpty();
        if (target.isEmpty() || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown()
            || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || stats.getDrawState() != (mBrutalSpellShove ? DrawState::Spell : DrawState::Weapon))
            return false;
        if (isShove(mBrutalNpcAction) && (shoveFor(mPtr, mWeaponTypeId, mWeapon) != mBrutalNpcAction
                || (mBrutalNpcActionWeapon.isSet() && !hasBrutalNpcActionWeapon())))
            return false;
        if (impact == GuardImpact::Shield)
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (left == inv.end() || !mBrutalNpcActionShield.isSet()
                || left->getCellRef().getRefNum() != mBrutalNpcActionShield)
                return false;
        }
        const float reach = guardBreakerReach(mBrutalNpcAction);
        const float minDot = impact == GuardImpact::Shoulder ? .35f : .5f;
        const auto away = bowKickDirection(mPtr, target, reach, minDot);
        if (!away)
            return false;
        stats.mBrutalBlockedByTarget = 0;
        applyBrutalNpcGuardBreakerHit(mPtr, target, impact, *away, mBrutalNpcActionAdrenalineCounter);
        return true;
    }

    void CharacterController::hitBrutalNpcActionStrike(float strength, float extraPush)
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || stats.mBrutalParried
            || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || stats.getDrawState() != DrawState::Weapon || mWeapon.isEmpty()
            || stats.mWristWound.active() || !hasBrutalNpcActionWeapon())
            return;
        const bool leap = mBrutalApproach.jump();
        const auto strike = mBrutalNpcStrikeType;
        stats.mBrutalAttackKind = strike;
        mAttackType = strike == ESM::Weapon::AT_Chop ? "chop" : strike == ESM::Weapon::AT_Thrust ? "thrust" : "slash";
        mAttackStrength = strength;
        mAttackWindUp = -1.f;
        mReadyToHit = false;
        ++mBrutalWallSwing;
        mBrutalWallBodyHit = false;
        mBrutalOffhandType = -1;
        const float previous = stats.mBrutalComboMultiplier;
        if (leap)
            stats.mBrutalComboMultiplier = 1.25f + std::clamp(mBrutalApproach.drop * .0035f, 0.f, .35f);
        applyMeleeImpact(strike);
        stats.mBrutalComboMultiplier = previous;
        mBrutalWallBodyHit = !mAttackVictim.isEmpty();
        mReadyToHit = false;
        if (extraPush > 0.f && mAttackSuccess && !mAttackVictim.isEmpty() && mAttackVictim == getPlayer())
        {
            auto world = MWBase::Environment::get().getWorld();
            const auto& victimStats = mAttackVictim.getClass().getCreatureStats(mAttackVictim);
            if (!world->getGodModeState() && !victimStats.inPairedAnimation()
                && victimStats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            {
                osg::Vec3f away = mAttackVictim.getRefData().getPosition().asVec3()
                    - mPtr.getRefData().getPosition().asVec3();
                away.z() = 0.f;
                if (away.normalize() > 0.001f)
                    world->addActorExternalVelocity(mAttackVictim, away * extraPush);
            }
        }
    }

    bool CharacterController::startBrutalPickup(const MWWorld::Ptr& item)
    {
        if (!canBrutalPickup() || !hasClearBrutalPickupReach(item))
            return false;
        const auto position = MWBase::Environment::get().getWorld()->getLooseEquipmentPosition(item);
        const float height = position.z() - mPtr.getRefData().getPosition().pos[2];
        const std::string_view group
            = height > sBrutalPickupTableHeight && hasPickupClip(*mAnimation, BrutalPickupTableGroup)
            ? BrutalPickupTableGroup
            : BrutalPickupGroup;
        if (!stagger(group))
            return false;
        mBrutalPickupGroup = group;
        mBrutalPickupItem = MWWorld::SafePtr(item);
        mPtr.getClass().getCreatureStats(mPtr).mBrutalPickupTable = group == BrutalPickupTableGroup;
        Log(Debug::Info) << "Brutal pickup: " << mPtr.getCellRef().getRefId() << " plays " << group << " for "
                         << item.getCellRef().getRefId() << " " << height << " units over its feet";
        return true;
    }

    void CharacterController::updateBrutalPickup()
    {
        if (mBrutalPickupItem.ptrOrEmpty().isEmpty())
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!isBrutalPickingUp() || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown())
        {
            mBrutalPickupItem = {};
            return;
        }
        const MWWorld::Ptr pendingItem = mBrutalPickupItem.ptrOrEmpty();
        const bool allowPostCombat = !pendingItem.isEmpty()
            && stats.isBrutalOwnDroppedGear(pendingItem.getCellRef().getRefNum());
        if (!Settings::game().mBrutalNpcWeaponPickup
            || (!stats.getAiSequence().isInCombat() && !allowPostCombat))
        {
            mBrutalPickupItem = {};
            mBrutalPickupGroup.clear();
            resetCurrentHitState();
            stats.setHitRecovery(false);
            return;
        }
        const float contact = mAnimation->getTextKeyTime(mBrutalPickupGroup + ": pickup contact");
        if (mAnimation->getCurrentTime(mBrutalPickupGroup) < contact)
            return;
        const MWWorld::Ptr item = mBrutalPickupItem.ptrOrEmpty();
        mBrutalPickupItem = {};
        if (!takeBrutalPickup(item))
            Log(Debug::Verbose) << "Brutal pickup by " << mPtr.getCellRef().getRefId() << " found nothing to take";
    }

    bool CharacterController::takeBrutalPickup(const MWWorld::Ptr& item, bool allowWaterReach)
    {
        auto world = MWBase::Environment::get().getWorld();
        // The player may have taken or grabbed it, or it fell out of reach during the crouch.
        if (item.isEmpty() || !item.isInCell() || !mPtr.isInCell() || item.getCellRef().getCount() <= 0
            || !item.getRefData().isEnabled() || !item.getRefData().getBaseNode() || world->getHeldObject() == item)
            return false;
        bool reachable = false;
        if (allowWaterReach)
        {
            const auto* actorCell = mPtr.getCell();
            const auto* itemCell = item.getCell();
            const bool sameSpace = actorCell && itemCell
                && (actorCell == itemCell
                    || (actorCell->isExterior() && itemCell->isExterior()
                        && actorCell->getCell()->getWorldSpace() == itemCell->getCell()->getWorldSpace()));
            if (sameSpace)
            {
                const osg::Vec3f delta = world->getLooseEquipmentPosition(item) - mPtr.getRefData().getPosition().asVec3();
                const float horiz2 = delta.x() * delta.x() + delta.y() * delta.y();
                reachable = horiz2 <= 125.f * 125.f && std::abs(delta.z()) <= 165.f && delta.length2() <= 185.f * 185.f
                    && hasClearBrutalPickupLine(item);
            }
        }
        else
            reachable = hasClearBrutalPickupReach(item);
        if (!reachable)
            return false;
        const bool shield = item.getType() == ESM::Armor::sRecordId;
        if ((!shield && item.getType() != ESM::Weapon::sRecordId)
            || (item.getClass().hasItemHealth(item) && item.getClass().getItemHealth(item) <= 0))
            return false;
        const ESM::RefNum itemRef = item.getCellRef().getRefNum();
        auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const MWWorld::ContainerStoreIterator taken
            = inventory.add(item, item.getCellRef().getCount(), false);
        if (taken == inventory.end())
            return false;
        world->deleteObject(item);
        const MWWorld::Ptr held = *taken;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        stats.eraseBrutalDroppedGear(itemRef);
        if (shield)
        {
            const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            const bool twoHanded = right != inventory.end() && right->getType() == ESM::Weapon::sRecordId
                && getWeaponType(right->get<ESM::Weapon>()->mBase->mData.mType)->mFlags & ESM::WeaponType::TwoHanded;
            if (!twoHanded)
                inventory.equip(MWWorld::InventoryStore::Slot_CarriedLeft, taken);
        }
        else
        {
            const auto* weapInfo = getWeaponType(held.get<ESM::Weapon>()->mBase->mData.mType);
            if (weapInfo->mFlags & ESM::WeaponType::TwoHanded)
                inventory.unequipSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            inventory.equip(MWWorld::InventoryStore::Slot_CarriedRight, taken);
            // If picking up a bow or crossbow, equip matching ammunition from inventory when missing.
            if (weapInfo->mWeaponClass == ESM::WeaponType::Ranged && !weapInfo->mAmmoType.empty())
            {
                const auto ammoSlot = inventory.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
                const bool hasMatchingAmmo = ammoSlot != inventory.end()
                    && ammoSlot->getType() == ESM::Weapon::sRecordId
                    && ammoSlot->get<ESM::Weapon>()->mBase->mData.mType == weapInfo->mAmmoType;
                if (!hasMatchingAmmo)
                {
                    MWWorld::ContainerStoreIterator bestAmmo = inventory.end();
                    float bestDamage = -1.f;
                    for (auto it = inventory.begin(MWWorld::ContainerStore::Type_Weapon); it != inventory.end(); ++it)
                    {
                        const ESM::Weapon* ammoWeap = it->get<ESM::Weapon>()->mBase;
                        if (ammoWeap->mData.mType != weapInfo->mAmmoType)
                            continue;
                        const float dmg = (ammoWeap->mData.mChop[0] + ammoWeap->mData.mChop[1]) * 0.5f;
                        if (dmg > bestDamage)
                        {
                            bestDamage = dmg;
                            bestAmmo = it;
                        }
                    }
                    if (bestAmmo != inventory.end())
                        inventory.equip(MWWorld::InventoryStore::Slot_Ammunition, bestAmmo);
                }
            }
            const bool inCombat = stats.getAiSequence().isInCombat();
            if (inCombat || stats.getDrawState() == DrawState::Weapon)
            {
                // Straight into the hand: adopt the weapon as drawn, with no unequip/equip clips
                // after the crouch, as the weapon->weapon path does for a changed type.
                stats.setDrawState(DrawState::Weapon);
                ESM::RefId weaptype;
                const auto active = getActiveWeapon(mPtr, &weaptype);
                if (!mCurrentWeapon.empty())
                    mAnimation->disable(mCurrentWeapon);
                mWeapon = active != inventory.end() ? *active : MWWorld::Ptr();
                mWeaponTypeId = weaptype;
                mCurrentWeapon = getWeaponAnimation(weaptype);
                mAnimation->setWeaponGroup(
                    mCurrentWeapon, getWeaponType(weaptype)->mWeaponClass == ESM::WeaponType::Ranged);
                mUpperBodyState = UpperBodyState::WeaponEquipped;
                mReadyToHit = false;
                setAttackingOrSpell(false);
                resetBrutalFastContinuation();
                mAnimation->showWeapons(true);
            }
            else
            {
                mReadyToHit = false;
                setAttackingOrSpell(false);
                resetBrutalFastContinuation();
                mAnimation->showWeapons(false);
            }
        }
        mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
        const ESM::RefId& sound = held.getClass().getUpSoundId(held);
        if (!sound.empty())
            MWBase::Environment::get().getSoundManager()->playSound3D(mPtr, sound, 1.f, 1.f);
        ++stats.mBrutalPickups;
        Log(Debug::Info) << "Brutal pickup: " << mPtr.getCellRef().getRefId() << " took "
                         << held.getCellRef().getRefId() << (shield ? " (shield)" : "");
        return true;
    }

    void CharacterController::cancelAttackForKick()
    {
        // Dark Messiah lets a kick interrupt any sword phase. Disable the source of
        // weapon text keys before clearing its pending hit, as stagger does, so no
        // blow lands beneath the kick. Held attack input waits for the kick to end.
        if (!mAnimation || mPtr != getPlayer())
            return;
        const bool hasActiveWeaponAnim = !mCurrentWeapon.empty() && mAnimation->getInfo(mCurrentWeapon);
        const bool hasAttackState = mGroundFinisher || mBrutalCombo != BrutalCombo::None
            || mBackstab.mPhase != BrutalBackstabPhase::None
            || mDaggerThrowStance.mPhase != BrutalDaggerThrowPhase::None
            || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
            || mActiveStroke.mActive || mBrutalFast != BrutalFast::None || mPendingSwordMiss.has_value()
            || mBrutalChargedHold || mBrutalGuardCharge || mBrutalGuardPress || mBrutalNeutralAttack
            || mReadyToHit || mBrutalOffhandType != -1 || mUpperBodyState > UpperBodyState::WeaponEquipped
            || hasActiveWeaponAnim;
        if (!hasAttackState)
            return;
        cancelGroundFinisher();
        cancelBackstab(false);
        cancelDaggerThrowStance(false, false);
        if (!mAdrenalineFinisher.mImpaled)
            cancelAdrenalineFinisher();
        cancelBrutalCombo();
        finalizeMeleeStroke(true);
        if (!mCurrentWeapon.empty())
            mAnimation->disable(mCurrentWeapon);
        if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
            mAnimation->detachArrow();
        else
            reattachCrossbowBoltIfReloading();
        resetTransientBrutalCombatState(false);
        setAttackingOrSpell(false);
        // The disabled weapon animation may be an equip or unequip that has not reached its
        // attach/detach key yet; that key will not come, so finish the change here.
        if (mUpperBodyState == UpperBodyState::Equipping)
        {
            if (isWeaponOrToolType(mWeaponTypeId))
                mAnimation->showWeapons(true);
            if (mAnimation->useShieldAnimations())
                mAnimation->disable("shield");
            if (mAnimation->useShieldAnimations() || mDeferringCarriedLeft)
                mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
            mDeferringCarriedLeft = false;
            mUpperBodyState = UpperBodyState::WeaponEquipped;
        }
        else if (mUpperBodyState == UpperBodyState::Unequipping)
        {
            mDeferringCarriedLeft = false;
            mAnimation->showWeapons(false);
            if (!mAnimation->useShieldAnimations())
                mAnimation->showCarriedLeft(updateCarriedLeftVisible(ESM::RefId{}));
            mUpperBodyState = UpperBodyState::None;
            mWeaponTypeId = ESM::RefId{};
        }
        else if (mUpperBodyState != UpperBodyState::None)
            mUpperBodyState = UpperBodyState::WeaponEquipped;
    }

    void CharacterController::cancelBrutalSlide()
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        stats.mBrutalSlideRequested = stats.mBrutalSliding = stats.mBrutalSlideLow = false;
        stats.mBrutalSlideDownhill = false;
        stats.mBrutalSlideImpactStop = false;
        stats.mBrutalSlideEntryMultiplier = MWPhysics::PlayerKinetics::SlideEntrySpeedMultiplier;
        stats.mBrutalSlideBrakeScale = 1.f;
        stats.mBrutalSlideGroundNormal = osg::Vec3f();
        stats.mBrutalSlideGroundPoint = osg::Vec3f();
        stats.mBrutalSlidePhase = 0;
        stats.mBrutalSlideBlend = 0.f;
        mBrutalSlideAge = mBrutalSlideExitAge = mBrutalSlideTravelTime = 0.f;
        mBrutalSlideExitBlend = 1.f;
        mBrutalSlideStopped = false;
        if (mAnimation)
            mAnimation->disable("brutal_slide");
    }

    void CharacterController::updateBrutalSlide(float duration)
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const bool requested = std::exchange(stats.mBrutalSlideRequested, false);
        if ((stats.mBrutalSlidePhase == 1 || stats.mBrutalSlidePhase == 2) && !stats.mBrutalSliding)
        {
            if (stats.mBrutalSlideAttack)
                cancelAttackForKick();
            cancelBrutalSlide();
        }
        const bool isWerewolf = mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf();
        const bool able = Settings::game().mBrutalSlide && Settings::game().mBrutalEnabled && !isWerewolf
            && !stats.isDead() && !stats.isParalyzed()
            && !isKnockedDown() && !isKnockedOut() && !isScriptedAnimPlaying()
            && !world->isSwimming(mPtr) && !world->isFlying(mPtr);
        if (!able)
        {
            if (stats.mBrutalSlideAttack)
                cancelAttackForKick();
            cancelBrutalSlide();
            return;
        }
        static const std::string group = "brutal_slide";
        const auto position = mPtr.getRefData().getPosition().asVec3();
        if (requested && stats.mBrutalSlidePhase == 0
            && (mBrutalSprinting || (!brutalKineticPlayerMovement()
                && stats.getStance(MWMechanics::CreatureStats::Stance_Run)
                && mPtr.getClass().getMovementSettings(mPtr).mPosition[1] > .3f)) && world->isOnGround(mPtr)
            && (mAnimation->hasAnimation(group) || !brutalDmFirstPerson())
            && !mAnimation->isPlaying("brutal_shieldbash")
            && !mAnimation->isPlaying("brutal_kick") && !mAnimation->isPlaying("brutal_kick1h")
            && !mAnimation->isPlaying("brutal_kick1h_low"))
        {
            cancelAttackForKick();
            cancelBrutalCombo();
            mBrutalComboRelease = true;
            mAnimation->disable("brutal_block");
            mBrutalBlock = BrutalBlock::None;
            stats.mBrutalBlockRaised = stats.mBrutalParry = false;
            stats.mBrutalSlidePhase = 1;
            stats.mBrutalSliding = stats.mBrutalSlideLow = true;
            stats.mBrutalSlideDownhill = false;
            stats.mBrutalSlideImpactStop = false;
            float entryMultiplier = MWPhysics::PlayerKinetics::SlideEntrySpeedMultiplier;
            if (Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat && !world->getGodModeState())
            {
                const auto fatigue = stats.getFatigue();
                const float required = fatigue.getBase() * (8.f / 27.f);
                if (required > 0.f && fatigue.getCurrent() < required)
                {
                    const float ratio = std::clamp(fatigue.getCurrent() / required, 0.f, 1.f);
                    // Low-stamina slide still launches (draining fatigue to 0),
                    // but loses the entry boost and trims initial momentum lightly.
                    entryMultiplier = 0.80f + 0.15f * ratio;
                }
            }
            stats.mBrutalSlideEntryMultiplier = entryMultiplier;
            stats.mBrutalSlideBrakeScale = 1.f;
            stats.mBrutalSlideGroundNormal = osg::Vec3f();
            stats.mBrutalSlideGroundPoint = osg::Vec3f();
            mBrutalSlideAge = mBrutalSlideExitAge = mBrutalSlideTravelTime = 0.f;
            mBrutalSlideExitBlend = 1.f;
            mBrutalSlideStopped = false;
            mBrutalSlideTravelStart = position;
            const bool rangedSlide = brutalDmFirstPerson()
                && (mWeaponTypeId == ESM::WeaponType::MarksmanBow || mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow
                    || mWeaponTypeId == ESM::WeaponType::MarksmanThrown);
            const int slideMask = rangedSlide
                ? (MWRender::BlendMask_LowerBody | MWRender::BlendMask_Torso) : MWRender::BlendMask_All;
            playBlendedAnimation(group, brutalSlidePriority(), slideMask, false, 1.f,
                "start", "loop stop", 0.f, std::numeric_limits<uint32_t>::max());
        }
        const float dt = std::max(duration, 0.f);
        if (stats.mBrutalSlidePhase == 0)
        {
            // A completed slide may have to remain crouched under an obstacle.
            // When clearance returns, raise the physical eye over the same exit
            // interval instead of snapping from the low eye to standing.
            stats.mBrutalSlideBlend = stats.mBrutalSlideBlocked ? 1.f
                : std::max(stats.mBrutalSlideBlend - dt / .36666667f, 0.f);
            return;
        }
        if (stats.mBrutalSlidePhase != 3)
        {
            const bool continueDownhill = stats.mBrutalSlideDownhill
                && mPtr.getClass().getMovementSettings(mPtr).mPosition[1] > .3f;
            // Entry and loop use the original Dishonored timing. A distance window
            // avoids treating repeated render positions as a physics collision.
            mBrutalSlideAge += dt;
            mBrutalSlideTravelTime += dt;
            if (mBrutalSlideTravelTime >= .12f)
            {
                osg::Vec3f travel = position - mBrutalSlideTravelStart;
                travel.z() = 0.f;
                const float stopSpeed = continueDownhill
                    ? 5.f
                    : (brutalKineticPlayerMovement()
                        ? 100.f
                        : std::clamp(mPtr.getClass().getRunSpeed(mPtr) * 0.40f, 55.f, 100.f));
                mBrutalSlideStopped = mBrutalSlideStopped
                    || (mBrutalSlideAge > .34f
                        && travel.length() < stopSpeed * mBrutalSlideTravelTime);
                mBrutalSlideTravelStart = position;
                mBrutalSlideTravelTime = 0.f;
            }
            stats.mBrutalSlideBlend = std::min(mBrutalSlideAge / (.33333334f), 1.f);
            if (mBrutalSlideAge >= .33333334f)
                stats.mBrutalSlidePhase = 2;
            const bool bladePreparing = stats.mBrutalSlideAttack
                && (mUpperBodyState == UpperBodyState::AttackWindUp
                    || mUpperBodyState == UpperBodyState::AttackRelease);
            const bool handContactWindow = mBrutalSlideAge < .95f && !stats.mPowerStrike.token.empty()
                && stats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon && CharacterBrutal::isBrutalOneHanded(mWeaponTypeId);
            const bool impactStop = std::exchange(stats.mBrutalSlideImpactStop, false);
            // A front target can stop travel before the held blade lands. Keep
            // that collision in the low pose through the strike. Only supported
            // downhill travel with forward held can extend the ordinary timeout.
            if (impactStop || (mBrutalSlideAge >= .95f && !continueDownhill)
                || (mBrutalSlideStopped && !bladePreparing && !handContactWindow) || !world->isOnGround(mPtr))
            {
                stats.mBrutalSlidePhase = 3;
                stats.mBrutalSliding = false;
                stats.mBrutalSlideDownhill = false;
                // The low exit pose still follows fresh accepted ground support.
                mBrutalSlideExitAge = 0.f;
                mBrutalSlideExitBlend = stats.mBrutalSlideBlend;
                mAnimation->disable(group);
                const bool rangedSlide = brutalDmFirstPerson()
                    && (mWeaponTypeId == ESM::WeaponType::MarksmanBow || mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow
                        || mWeaponTypeId == ESM::WeaponType::MarksmanThrown);
                const int slideMask = rangedSlide
                    ? (MWRender::BlendMask_LowerBody | MWRender::BlendMask_Torso) : MWRender::BlendMask_All;
                playBlendedAnimation(group, brutalSlidePriority(), slideMask, true, 1.f,
                    "out start", "stop", 0.f, 0);
            }
        }
        else
        {
            mBrutalSlideExitAge += dt;
            const float target = stats.mBrutalSlideBlocked ? 1.f
                : std::max(mBrutalSlideExitBlend * (1.f - mBrutalSlideExitAge / .36666667f), 0.f);
            stats.mBrutalSlideBlend = std::max(target, stats.mBrutalSlideBlend - dt / .36666667f);
            if (mBrutalSlideExitAge >= .36666667f && !mAnimation->isPlaying(group))
            {
                const float retainedBlend = stats.mBrutalSlideBlend;
                cancelBrutalSlide();
                stats.mBrutalSlideBlend = retainedBlend;
            }
        }
    }

    void CharacterController::updateBrutalPlayerSteps(
        float duration, CharacterState movestate, bool grounded, float cadence)
    {
        // Dark Messiah's player legs (player_animations.mdl) play Walk, run, sprint and Crouch
        // at their own rate, whatever the arms do, with footstep events 2124 (right) and 2123
        // (left) at fixed points of each cycle.
        using Gait = BrutalFootsteps::Gait;
        if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
        {
            int dmGait = 0;
            float from = 0.f;
            float to = 0.f;
            bool leftFirst = false;
            if (npc->getDmBodyStepAdvance(dmGait, from, to, leftFirst))
            {
                if (!grounded || duration <= 0.f)
                {
                    mBrutalStepPhase = 0.f;
                    return;
                }
                const Gait gait = dmGait == 0 ? Gait::Walk
                    : dmGait == 2             ? Gait::Sprint
                    : dmGait == 3             ? Gait::Stealth
                                              : Gait::Run;
                mBrutalStepGait = static_cast<int>(gait);
                const float first = gait == Gait::Walk ? .292f : .333f;
                const float second = gait == Gait::Walk ? .792f : .75f;
                auto* blood = MWRender::BrutalBlood::get();
                const auto contact = [&](bool isLeft) {
                    if (blood)
                        blood->queueStep(mPtr, isLeft);
                    BrutalFootsteps::play(mPtr, isLeft, false, gait);
                };
                while (true)
                {
                    const float end = std::min(to, 1.f);
                    if (from < first && first <= end)
                        contact(leftFirst);
                    if (from < second && second <= end)
                        contact(!leftFirst);
                    if (to < 1.f)
                        break;
                    from = 0.f;
                    to -= 1.f;
                }
                mBrutalStepPhase = to;
                return;
            }
        }
        Gait gait;
        float cycle = 1.f;
        switch (movestate)
        {
            case CharState_WalkForward:
            case CharState_WalkBack:
            case CharState_WalkLeft:
            case CharState_WalkRight:
                gait = Gait::Walk;
                break;
            case CharState_RunForward:
                gait = mBrutalSprinting ? Gait::Sprint : Gait::Run;
                cycle = 20.f / 24.f; // a_RunN and a_sprintN are 21 frames at 24 fps
                break;
            case CharState_RunBack:
            case CharState_RunLeft:
            case CharState_RunRight:
                gait = Gait::Run;
                break;
            case CharState_SneakForward:
            case CharState_SneakBack:
            case CharState_SneakLeft:
            case CharState_SneakRight:
                gait = Gait::Stealth;
                break;
            default:
                mBrutalStepPhase = 0.f;
                return;
        }
        if (!grounded || duration <= 0.f)
        {
            mBrutalStepPhase = 0.f;
            return;
        }
        mBrutalStepGait = static_cast<int>(gait);
        const float right = gait == Gait::Walk ? .292f : .333f;
        const float left = gait == Gait::Walk ? .792f : .75f;
        auto* blood = MWRender::BrutalBlood::get();
        const auto contact = [&](bool isLeft) {
            if (blood)
                blood->queueStep(mPtr, isLeft);
            BrutalFootsteps::play(mPtr, isLeft, false, gait);
        };
        float from = mBrutalStepPhase;
        float to = from + duration * cadence / cycle;
        while (true)
        {
            const float end = std::min(to, 1.f);
            if (from < right && right <= end)
                contact(false);
            if (from < left && left <= end)
                contact(true);
            if (to < 1.f)
                break;
            from = 0.f;
            to -= 1.f;
        }
        mBrutalStepPhase = to;
    }

    void CharacterController::updateBrutalNpcGuardTarget(bool enabled, bool shield, float duration)
    {
        if (!enabled && !mBrutalGuardLatch.valid && !mBrutalGuardLatch.targetActive)
            return;
        auto* npc = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation);
        if (!npc)
            return;
        const auto disable = [&] {
            mBrutalGuardLatch.valid = false;
            mBrutalGuardLatch.targetActive = false;
            mBrutalGuardLatch.opponent = {};
            npc->setNpcGuardTarget(false, shield, {}, {}, {}, false);
        };
        if (!enabled)
        {
            disable();
            return;
        }
        MWWorld::Ptr opponent;
        mPtr.getClass().getCreatureStats(mPtr).getAiSequence().getCombatTarget(opponent);
        if (opponent.isEmpty() || !opponent.isInCell()
            || opponent.getClass().getCreatureStats(opponent).isDead())
        {
            disable();
            return;
        }
        auto world = MWBase::Environment::get().getWorld();
        auto [origin, aim] = getMeleeAim(opponent);
        // NPC melee hits target the torso even if the attacker is looking straight ahead.
        // Match the guard to that same line. Keep the actual aim for the player and missiles.
        if (opponent != getPlayer() && !mPtr.getClass().getCreatureStats(mPtr).mBrutalMissileGuard)
        {
            osg::Vec3f towardTorso = getMeleeTorsoPosition(mPtr) - origin;
            if (towardTorso.normalize() > .01f)
                aim = towardTorso;
        }
        const auto base = mPtr.getRefData().getPosition().asVec3();
        const auto half = world->getHalfExtents(mPtr, true);
        osg::Vec3f outward = origin - base;
        outward.z() = 0.f;
        if (outward.normalize() < .001f)
        {
            disable();
            return;
        }
        const osg::Vec3f facing = osg::Quat(mPtr.getRefData().getPosition().rot[2], osg::Vec3f(0, 0, -1))
            * osg::Vec3f(0, 1, 0);
        if (outward * facing < std::cos(osg::DegreesToRadians(70.f)))
        {
            disable();
            return;
        }
        const osg::Vec3f right = outward ^ osg::Vec3f(0, 0, 1);
        // The plane belongs to the torso, not the moving guard item. A raised
        // shield cannot pull its own goal ever closer with every blocked hit.
        const osg::Vec3f front = base + outward * (half.y() * .65f);
        osg::Vec3f point = front + osg::Vec3f(0, 0, half.z() * 1.35f);
        const float denominator = aim * outward;
        if (denominator < -.05f)
        {
            const float along = ((front - origin) * outward) / denominator;
            if (along > 0.f)
                point = origin + aim * along;
        }

        // Crisp 3-state WeaponSweep guard targeting:
        //   1. Idle / recovery -> calm, rock-steady neutral guard on aim line with ZERO stroke override
        //      (no horizontal scarecrow idle, no chasing player breathing or post-hit recovery!).
        //   2. Windup (>= 0.14s) -> single crisp, steady pre-parry stance matching attack direction & height.
        //   3. Active pre-hit swing -> snap immediately & LATCH per swingId so the blade intercepts cleanly
        //      and holds firm through impact (with a 0.14s crisp post-impact hold before returning to neutral).
        osg::Vec3f aimRight = aim ^ osg::Vec3f(0, 0, 1);
        if (aimRight.normalize() < .001f)
            aimRight = -right;
        const osg::Vec3f aimUp = aimRight ^ aim;

        float top = base.z() + 2.f * half.z();
        if (const auto head = mAnimation->getBoneWorldMatrix("Bip01 Head"))
            top = std::max(static_cast<float>(head->getTrans().z()) + 13.f, base.z() + half.z() * 1.65f);
        const float headGuardZ = std::max(top - 8.f, base.z() + half.z() * 1.55f);

        const auto clampGuardPoint = [&](const osg::Vec3f& raw) {
            const float lat = std::clamp((raw - front) * right, -half.x() * 1.15f, half.x() * 1.15f);
            const float z = std::clamp(raw.z(), base.z() + 14.f, top);
            return front + right * lat + osg::Vec3f(0, 0, z - base.z());
        };

        const osg::Vec3f neutralPoint = clampGuardPoint(point);
        const float neutralLat = (neutralPoint - front) * right;
        const float neutralRelZ = neutralPoint.z() - base.z();
        osg::Vec3f stroke;
        bool urgent = false;

        const auto* oppAnim = dynamic_cast<const MWRender::WeaponActorAnimation*>(world->getAnimation(opponent));
        const auto& oppStats = opponent.getClass().getCreatureStats(opponent);
        const bool meleeSweepMode = oppAnim && Settings::game().mBrutalMeleeGeometry
            && !mPtr.getClass().getCreatureStats(mPtr).mBrutalMissileGuard;
        if (meleeSweepMode)
        {
            using Phase = MWRender::WeaponActorAnimation::LiveWeaponThreat::Phase;
            const auto& threat = oppAnim->getLiveWeaponThreat();
            const double now = CharacterBrutal::brutalSimulationTime();
            if (mBrutalGuardLatch.valid
                && (mBrutalGuardLatch.opponent.ptrOrEmpty() != opponent || now < mBrutalGuardLatch.latchedAt))
            {
                mBrutalGuardLatch.valid = false;
                mBrutalGuardLatch.opponent = {};
            }

            const bool activeSwing = threat.phase == Phase::Swing;
            const bool readyWindup = threat.phase == Phase::Windup && threat.windupTime >= 0.14f;

            const auto storeLatchStroke = [&](const osg::Vec3f& worldStroke) {
                if (worldStroke.length2() > 0.01f)
                {
                    mBrutalGuardLatch.strokeLat = worldStroke * right;
                    mBrutalGuardLatch.strokeUp = worldStroke * aimUp;
                    mBrutalGuardLatch.hasStroke = true;
                }
                else
                {
                    mBrutalGuardLatch.strokeLat = 0.f;
                    mBrutalGuardLatch.strokeUp = 0.f;
                    mBrutalGuardLatch.hasStroke = false;
                }
            };
            const auto reconstructLatch = [&]() {
                point = clampGuardPoint(front + right * mBrutalGuardLatch.lat
                    + osg::Vec3f(0.f, 0.f, mBrutalGuardLatch.relZ));
                stroke = mBrutalGuardLatch.hasStroke
                    ? (right * mBrutalGuardLatch.strokeLat + aimUp * mBrutalGuardLatch.strokeUp)
                    : osg::Vec3f();
            };
            const bool clashTrack = mPtr.getClass().getCreatureStats(mPtr).mBrutalAdrenalineClashGuard
                || oppStats.mBrutalAdrenalineClashId != 0;
            const auto authoredStrokeFor = [&](int k, bool sr) -> osg::Vec3f {
                if (k == 0)
                    return -aimUp;
                if (k == 1)
                    // mBrutalSlashRight == true (slashright / bigslash_*_R) enters from attacker's RIGHT
                    // and sweeps LEFTWARD (-aimRight); false enters from attacker's LEFT and sweeps RIGHTWARD (+aimRight).
                    return sr ? -aimRight : aimRight;
                if (clashTrack)
                {
                    // Against a slow-mo thrust, cross the thrust axis diagonally so the parrying blade
                    // sweeps cleanly across the incoming point instead of sitting parallel to it.
                    osg::Vec3f diag = aimRight * 0.72f - aimUp * 0.69f;
                    diag.normalize();
                    return diag;
                }
                return osg::Vec3f(); // Thrust: clean authored cross-body diagonal parry.
            };
            const float safeDt = std::clamp(duration, 0.f, 0.05f);

            if (activeSwing)
            {
                urgent = true;
                const bool newSwing = !mBrutalGuardLatch.valid || mBrutalGuardLatch.phase != 2
                    || mBrutalGuardLatch.swingId != threat.swingId;
                // During slow-mo adrenaline clashes, keep tracking the live 3D blade path continuously
                // instead of freezing at 0.065s sim, so camera drags and wide slash arcs stay covered.
                const bool refineWindow = clashTrack || newSwing || (now - mBrutalGuardLatch.latchedAt <= 0.065);
                if (refineWindow)
                {
                    float targetLat = neutralLat;
                    float targetRelZ = neutralRelZ;
                    osg::Vec3f targetStroke = authoredStrokeFor(threat.attackKind, threat.slashRight);

                    const bool isTwoHandedParry = !shield && (mBrutalNpcGuardGroup == "brutal_weapon_guard_2c"
                        || mBrutalNpcGuardGroup == "brutal_weapon_guard_2w");
                    const bool isWideParry = !shield && mBrutalNpcGuardGroup == "brutal_weapon_guard_2w";
                    const bool isOneHandParry = !shield && !isTwoHandedParry;

                    if (threat.attackKind == 0)
                    {
                        // Overhead chop: lift both sword and shield decisively to brow/helmet height.
                        // During slow-mo clash, keep the intercept inside the upper-center camera band
                        // so 2H blade contact and sparks stay clearly visible in first-person view.
                        targetLat = neutralLat * (clashTrack ? 0.65f : 0.35f);
                        if (clashTrack && threat.valid)
                        {
                            const float bladeLat = std::clamp((threat.mid - front) * right, -half.x() * 0.85f, half.x() * 0.85f);
                            targetLat = targetLat * 0.45f + bladeLat * 0.55f;
                        }
                        const float chopGuardZ = clashTrack
                            ? std::clamp(std::max(neutralPoint.z() + 4.f, base.z() + half.z() * 1.44f),
                                base.z() + 85.f, std::min(headGuardZ, neutralPoint.z() + 18.f))
                            : std::max(neutralPoint.z(), headGuardZ);
                        targetRelZ = chopGuardZ - base.z();
                    }
                    else if (threat.attackKind == 1)
                    {
                        // Lateral slash: intercept on the incoming entry flank at real blade height so
                        // wide 1st-person slashes meet the parrying blade before clipping shoulder/ribs.
                        // Keep 1H sword parries inside the right arm's natural reach envelope so the
                        // elbow stays low instead of winging horizontally across the chest.
                        const float sideSign = threat.slashRight ? -1.f : 1.f;
                        const float flankBias = isOneHandParry
                            ? (clashTrack ? 0.28f : 0.25f)
                            : (clashTrack ? 0.50f : 0.30f);
                        const float minLat = isOneHandParry ? -half.x() * 0.55f : -half.x() * 1.05f;
                        const float maxLat = isOneHandParry ? half.x() * 0.80f : half.x() * 1.05f;
                        targetLat = std::clamp(neutralLat + sideSign * (half.x() * flankBias), minLat, maxLat);
                        float z = neutralPoint.z();
                        const float maxSlashZ = (clashTrack && (isOneHandParry || isWideParry))
                            ? std::min(top - 14.f, base.z() + half.z() * 1.44f)
                            : (top - 2.f);
                        if (threat.valid)
                        {
                            const osg::Vec3f bladeRef = clashTrack ? (threat.mid * 0.55f + threat.tip * 0.45f) : threat.mid;
                            const float bladeZ = std::clamp(bladeRef.z(), base.z() + 26.f, maxSlashZ);
                            z = clashTrack ? (z * 0.25f + bladeZ * 0.75f) : (z * 0.45f + bladeZ * 0.55f);
                            if (threat.swinging && threat.hasMotion && threat.speed > (clashTrack ? 30.f : 72.f))
                            {
                                const float velInto = threat.velocityDir * outward;
                                osg::Vec3f est = front + right * targetLat + osg::Vec3f(0.f, 0.f, z - base.z());
                                if (velInto < -0.15f)
                                {
                                    const float tPlane = ((front - bladeRef) * outward) / velInto;
                                    if (tPlane >= -6.f && tPlane <= 95.f)
                                        est = bladeRef + threat.velocityDir * std::max(tPlane, 0.f);
                                }
                                else
                                {
                                    const osg::Vec3f lead
                                        = bladeRef + threat.velocityDir * std::min(threat.speed * 0.033f, 16.f);
                                    est = lead - outward * ((lead - front) * outward);
                                }
                                const float estLat = std::clamp((est - front) * right, minLat, maxLat);
                                const float estZ = std::clamp(est.z(), base.z() + 24.f, maxSlashZ);
                                targetLat = clashTrack ? (targetLat * 0.30f + estLat * 0.70f)
                                                       : (targetLat * 0.45f + estLat * 0.55f);
                                z = clashTrack ? (z * 0.25f + estZ * 0.75f) : (z * 0.40f + estZ * 0.60f);
                            }
                        }
                        targetRelZ = std::min(z, maxSlashZ) - base.z();
                    }
                    else if (threat.valid)
                    {
                        // Thrust: the point drives along the attacker's aim ray (neutralPoint).
                        // Do not dip below neutralPoint just because the weapon hilt starts lower
                        // than the camera; cover the aim line height while tracking lateral drift.
                        const osg::Vec3f bladeRef = clashTrack ? (threat.mid * 0.35f + threat.tip * 0.65f) : threat.mid;
                        const float bladeZ = std::clamp(bladeRef.z(), base.z() + 24.f, top - 4.f);
                        const float aimZ = clashTrack ? std::max(neutralPoint.z(), bladeZ)
                                                      : (neutralPoint.z() * 0.60f + bladeZ * 0.40f);
                        targetRelZ = aimZ - base.z();
                        if (clashTrack)
                        {
                            const float bladeLat = std::clamp((bladeRef - front) * right, -half.x() * 0.90f, half.x() * 0.90f);
                            targetLat = neutralLat * 0.65f + bladeLat * 0.35f;
                        }
                    }

                    // Refine stroke angle with real 3D blade motion ONLY if coherent with authored stroke
                    // (within ~40 deg) so diagonal swings match accurately without ever flipping or spinning!
                    if (threat.valid && threat.swinging && threat.hasMotion && threat.speed > 90.f
                        && targetStroke.length2() > 0.01f)
                    {
                        osg::Vec3f velProj = threat.velocityDir - outward * (threat.velocityDir * outward);
                        if (velProj.normalize() > 0.25f)
                        {
                            osg::Vec3f authUnit = targetStroke;
                            authUnit.normalize();
                            const float alignment = velProj * authUnit;
                            if (alignment > 0.65f)
                            {
                                targetStroke = authUnit * 0.55f + velProj * 0.45f;
                                targetStroke.normalize();
                            }
                            else if (alignment < -0.65f)
                            {
                                targetStroke = authUnit * 0.55f - velProj * 0.45f;
                                targetStroke.normalize();
                            }
                        }
                    }

                    targetLat = std::clamp(targetLat, -half.x() * 1.15f, half.x() * 1.15f);
                    targetRelZ = std::clamp(targetRelZ, 14.f, top - base.z());
                    if (newSwing)
                    {
                        mBrutalGuardLatch.opponent = MWWorld::SafePtr(opponent);
                        mBrutalGuardLatch.swingId = threat.swingId;
                        mBrutalGuardLatch.phase = 2;
                        mBrutalGuardLatch.attackKind = threat.attackKind;
                        mBrutalGuardLatch.slashRight = threat.slashRight;
                        mBrutalGuardLatch.latchedAt = now;
                        mBrutalGuardLatch.lat = targetLat;
                        mBrutalGuardLatch.relZ = targetRelZ;
                        storeLatchStroke(targetStroke);
                        mBrutalGuardLatch.valid = true;
                    }
                    else
                    {
                        const float alpha = 1.f - std::exp(-safeDt / 0.025f);
                        mBrutalGuardLatch.lat += (targetLat - mBrutalGuardLatch.lat) * alpha;
                        mBrutalGuardLatch.relZ += (targetRelZ - mBrutalGuardLatch.relZ) * alpha;
                        if (targetStroke.length2() > 0.01f)
                            storeLatchStroke(targetStroke);
                    }
                }
                mBrutalGuardLatch.holdUntil = now + 0.14;
                reconstructLatch();
            }
            else if (readyWindup)
            {
                urgent = true;
                const bool newWindup = !mBrutalGuardLatch.valid || mBrutalGuardLatch.phase != 1
                    || mBrutalGuardLatch.swingId != threat.swingId
                    || mBrutalGuardLatch.attackKind != threat.attackKind
                    || mBrutalGuardLatch.slashRight != threat.slashRight;
                float targetLat = neutralLat;
                float targetRelZ = neutralRelZ;
                osg::Vec3f targetStroke = authoredStrokeFor(threat.attackKind, threat.slashRight);
                if (threat.attackKind == 0)
                {
                    // During held chop windup, pre-orient horizontally and bias modestly upward while
                    // keeping the aim ray covered; full lift to headGuardZ snaps on swing release.
                    const float desiredZ = std::max(neutralPoint.z(), headGuardZ);
                    targetRelZ = (neutralPoint.z() + std::min(desiredZ - neutralPoint.z(), 6.5f)) - base.z();
                }
                else if (threat.attackKind == 1)
                {
                    const float sideSign = threat.slashRight ? -1.f : 1.f;
                    targetLat = std::clamp(neutralLat + sideSign * std::min(half.x() * 0.25f, 6.f),
                        -half.x() * 1.0f, half.x() * 1.0f);
                }
                targetLat = std::clamp(targetLat, -half.x() * 1.15f, half.x() * 1.15f);
                targetRelZ = std::clamp(targetRelZ, 14.f, top - base.z());
                if (newWindup)
                {
                    mBrutalGuardLatch.opponent = MWWorld::SafePtr(opponent);
                    mBrutalGuardLatch.swingId = threat.swingId;
                    mBrutalGuardLatch.phase = 1;
                    mBrutalGuardLatch.attackKind = threat.attackKind;
                    mBrutalGuardLatch.slashRight = threat.slashRight;
                    mBrutalGuardLatch.latchedAt = now;
                    mBrutalGuardLatch.lat = targetLat;
                    mBrutalGuardLatch.relZ = targetRelZ;
                    storeLatchStroke(targetStroke);
                    mBrutalGuardLatch.valid = true;
                }
                else
                {
                    // During held charge, track player aim smoothly in guard-plane local coordinates
                    // so circling around the NPC rotates the pre-parry cleanly with zero jitter.
                    const float alpha = 1.f - std::exp(-safeDt / 0.065f);
                    mBrutalGuardLatch.lat += (targetLat - mBrutalGuardLatch.lat) * alpha;
                    mBrutalGuardLatch.relZ += (targetRelZ - mBrutalGuardLatch.relZ) * alpha;
                }
                mBrutalGuardLatch.holdUntil = now + 0.08;
                reconstructLatch();
            }
            else if (mBrutalGuardLatch.valid && now < mBrutalGuardLatch.holdUntil)
            {
                // Brief crisp post-impact hold (0.14s) in current torso frame so the parry holds firm
                // through the clash instead of twitching on the exact impact frame; never chases recovery!
                reconstructLatch();
                urgent = false;
            }
            else
            {
                // Calm, rock-steady neutral guard: pure aim ray + authored diagonal guard stance!
                mBrutalGuardLatch.valid = false;
                mBrutalGuardLatch.opponent = {};
                point = neutralPoint;
                stroke = osg::Vec3f();
                urgent = false;
            }
        }
        else
        {
            mBrutalGuardLatch.valid = false;
            mBrutalGuardLatch.opponent = {};
            point = neutralPoint;
            const int kind = oppStats.mBrutalAttackKind;
            stroke = kind == 0 ? -aimUp : kind == 1 ? aimRight : osg::Vec3f();
        }

        point = clampGuardPoint(point);

        constexpr int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
            | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DYNAMIC_WORLD | MWPhysics::Layers::ACTOR;
        const auto cover = world->getRayCasting()->castRay(origin, point, { opponent, mPtr }, {}, mask);
        if (cover.mHit && (cover.mHitPos - origin).length() + .5f < (point - origin).length())
        {
            disable();
            return;
        }
        const osg::Vec3f incoming = point - origin;
        if (incoming.length2() < .001f * .001f)
        {
            disable();
            return;
        }
        if (stroke.length2() > 0.01f)
        {
            osg::Vec3f incomingDir = incoming;
            incomingDir.normalize();
            osg::Vec3f proj = stroke - incomingDir * (stroke * incomingDir);
            if (proj.normalize() > 0.15f)
                stroke = proj;
            else
                stroke = osg::Vec3f();
        }
        mBrutalGuardLatch.targetActive = true;
        npc->setNpcGuardTarget(true, shield, point, incoming, stroke, urgent);
    }

    void CharacterController::updateBrutalNpcGuard(float duration)
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const bool wasRaised = stats.mBrutalBlockRaised;
        // The stock shield reaction also uses "shield". Without an adaptive
        // request or owned guard, leave that layer and the vanilla hit state alone.
        if (!stats.mBrutalNpcGuardRequested && !wasRaised && mBrutalNpcGuardGroup.empty())
        {
            updateBrutalNpcGuardTarget(false, false, duration);
            return;
        }
        const double now = CharacterBrutal::brutalSimulationTime();
        const bool minorRecovery = isUpperBodyRecovery();
        bool hasShield = false;
        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            hasShield = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId);
        }
        const auto* guardWeapon = getWeaponType(mWeaponTypeId);
        const bool meleeGuardWeapon = guardWeapon->mWeaponClass == ESM::WeaponType::Melee;
        const bool twoHandedGuard = meleeGuardWeapon && (guardWeapon->mFlags & ESM::WeaponType::TwoHanded);
        const std::string group = hasShield ? "shield" : twoHandedGuard
            ? (guardWeapon->mShortGroup == "2w" ? "brutal_weapon_guard_2w" : "brutal_weapon_guard_2c")
            : "brutal_weapon_guard";
        const bool hasGuardPose = meleeGuardWeapon && mAnimation->hasAnimation(group)
            && mAnimation->getTextKeyTime(group + ": brutal guard hold") >= 0.f;
        const bool able = (usesNpcMeleeRig() || canCreatureSpecialGuard()) && Settings::game().mBrutalEnabled
            && Settings::game().mDarkMessiahNpcCombat
            && stats.mBrutalNpcGuardRequested && now < stats.mBrutalGuardUntil
            && now >= stats.mBrutalGuardBrokenUntil
            && !stats.isDead() && !stats.isParalyzed() && !stats.getKnockedDown()
            && !isKnockedOut() && !isKnockedDown() && !isScriptedAnimPlaying()
            && mBrutalNpcAction == BrutalNpcAction::None
            && !stats.inPairedAnimation() && !mAnimation->isRagdollPose()
            && (!stats.getHitRecovery() || minorRecovery)
            && stats.getAiSequence().isInCombat() && stats.getDrawState() == DrawState::Weapon
            && mWeaponTypeId != ESM::WeaponType::HandToHand
            && mWeaponTypeId != ESM::WeaponType::Spell && mWeaponTypeId != ESM::RefId{}
            // A guard must not replace the draw/holster before its attach key.
            // Equipping and Unequipping sort below WeaponEquipped in this enum.
            && mUpperBodyState >= UpperBodyState::WeaponEquipped
            && (mUpperBodyState == UpperBodyState::WeaponEquipped || minorRecovery)
            && hasGuardPose && !MWBase::Environment::get().getWorld()->isSwimming(mPtr)
            && (!(Settings::game().mBrutalEnabled && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat)
                || (stats.getFatigue().getCurrent() > 0.f && (wasRaised
                    || stats.mBrutalMissileGuard || stats.mBrutalAdrenalineClashGuard
                    || stats.getFatigue().getCurrent()
                        >= stats.getFatigue().getBase() * BrutalNpcCombat::GuardReserve)));
        if (able)
        {
            // A small reaction may yield to a deliberate defence; a kick, knockdown
            // or full-body stagger must finish first. Both defensive poses come
            // from their own DM source, with the holding key recorded by the importer.
            if (minorRecovery)
            {
                resetCurrentHitState();
                stats.setHitRecovery(false);
                if (!mCurrentWeapon.empty())
                    mAnimation->disable(mCurrentWeapon);
                mUpperBodyState = UpperBodyState::WeaponEquipped;
                mReadyToHit = false;
                mAttackStrength = mAttackWindUp = -1.f;
                stats.mBrutalGuardBreakingAttack = false;
                stats.setAttackingOrSpell(false);
            }
            if (!wasRaised || mBrutalNpcGuardGroup != group || !mAnimation->isPlaying(group))
            {
                MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
                if (mHitState == CharState_Block && mCurrentHit == "shield")
                {
                    // This stock reaction is being replaced by our held pose.
                    // It must not retain ownership of the same group name and
                    // later make cleanup preserve a frozen adaptive layer.
                    resetCurrentHitState();
                    stats.setBlock(false);
                }
                if (!mBrutalNpcGuardGroup.empty())
                    mAnimation->disable(mBrutalNpcGuardGroup);
                mAnimation->disable(group);
                // Paired clips raise once and then cycle above the current gait.
                // The shield and one-handed sources still have a single hold key.
                if (twoHandedGuard && !hasShield && mAnimation->hasNpcPairedGroup(group))
                {
                    float startPoint = 0.f;
                    if (stats.mBrutalAdrenalineClashGuard)
                    {
                        const float startT = mAnimation->getTextKeyTime(group, "start");
                        const float holdT = mAnimation->getTextKeyTime(group, "brutal guard hold");
                        const float stopT = mAnimation->getTextKeyTime(group, "stop");
                        if (startT >= 0.f && holdT > startT && stopT > holdT)
                            startPoint = std::clamp((holdT - startT) / (stopT - startT), 0.f, 0.9f);
                    }
                    playBlendedAnimation(group, Priority_Block, MWRender::BlendMask_UpperBody, false, 1.f,
                        "start", "stop", startPoint, std::numeric_limits<uint32_t>::max());
                }
                else
                    playBlendedAnimation(group, Priority_Block, MWRender::BlendMask_UpperBody,
                        false, 0.f, "brutal guard hold", hasShield ? "block stop" : "stop", 0.f, 0);
                mBrutalNpcGuardGroup = group;
            }
            if (!wasRaised)
                stats.mBrutalBlockRaisedAt = now;
            stats.mBrutalBlockRaised = true;
            stats.mBrutalParry = !hasShield;
            mBrutalBlock = BrutalBlock::Holding;
        }
        else
        {
            if (!mBrutalNpcGuardGroup.empty())
            {
                // A real stock block may already have replaced the held shield
                // during refreshHitRecoilAnims; do not remove that reaction.
                if (mBrutalNpcGuardGroup != "shield" || mHitState != CharState_Block || mCurrentHit != "shield")
                    mAnimation->disable(mBrutalNpcGuardGroup);
                mBrutalNpcGuardGroup.clear();
            }
            if (wasRaised)
                stats.mBrutalBlockLoweredAt = now;
            stats.mBrutalBlockRaised = stats.mBrutalParry = false;
            stats.mBrutalAdrenalineClashGuard = false;
            mBrutalBlock = BrutalBlock::None;
            // Clear any guard request the controller cannot currently fulfill.
            stats.mBrutalNpcGuardRequested = false;
            if (!hasGuardPose)
                stats.mBrutalFastPressure = 0;
        }
        stats.mBrutalBlockImpact = false;
        stats.mBrutalParryResult = BrutalParry_None;
        updateBrutalNpcGuardTarget(stats.mBrutalBlockRaised && stats.mBrutalNpcGuardRequested, hasShield, duration);
    }

    void CharacterController::updateBrutalWounded()
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || mAnimation->isRagdollPose())
            return;
        const bool wounded = isBrutalWoundedNpc(mPtr);
        // A claimed paired animation keeps its pose; the change waits until it ends.
        if (wounded == mBrutalWounded || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            return;
        mBrutalWounded = wounded;
        if (mAnimation->setBrutalWounded(wounded))
            forceStateUpdate();
    }

    bool CharacterController::readyToStartBrutalGuard(bool adrenalineClash) const
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const bool cancelableOffensiveAction = adrenalineClash
            && (mBrutalNpcAction == BrutalNpcAction::AttackFast || mBrutalNpcAction == BrutalNpcAction::AttackRight
                || mBrutalNpcAction == BrutalNpcAction::AttackLong || mBrutalNpcAction == BrutalNpcAction::AttackForward
                || mBrutalNpcAction == BrutalNpcAction::RetreatThrust
                || mBrutalNpcAction == BrutalNpcAction::BlockAttack
                || (mBrutalNpcAction == BrutalNpcAction::AttackJump
                    && MWBase::Environment::get().getWorld()->isOnGround(mPtr)));
        const bool cancelableWeaponAttack = adrenalineClash
            && (mUpperBodyState == UpperBodyState::AttackWindUp || mUpperBodyState == UpperBodyState::AttackRelease
                || mUpperBodyState == UpperBodyState::AttackEnd
                || (mUpperBodyState == UpperBodyState::Equipping && mAnimation && mAnimation->getWeaponsShown()));
        if (!(usesNpcMeleeRig() || canCreatureSpecialGuard()) || !Settings::game().mBrutalEnabled
            || !Settings::game().mDarkMessiahNpcCombat
            || (mBrutalNpcAction != BrutalNpcAction::None && !cancelableOffensiveAction)
            || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown()
            || isDead() || isKnockedOut() || isKnockedDown() || isScriptedAnimPlaying()
            || stats.inPairedAnimation() || !mAnimation || mAnimation->isRagdollPose()
            || (stats.getHitRecovery() && !isUpperBodyRecovery())
            || !stats.getAiSequence().isInCombat() || stats.getDrawState() != DrawState::Weapon
            || mWeaponTypeId == ESM::WeaponType::HandToHand
            || mWeaponTypeId == ESM::WeaponType::Spell || mWeaponTypeId == ESM::RefId{}
            || (mUpperBodyState < UpperBodyState::WeaponEquipped && !cancelableWeaponAttack)
            || !mAnimation->getWeaponsShown()
            || !(readyToPrepareAttack() || isUpperBodyRecovery() || cancelableWeaponAttack
                || cancelableOffensiveAction)
            || MWBase::Environment::get().getWorld()->isSwimming(mPtr))
            return false;
        bool hasShield = false;
        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            hasShield = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId);
        }
        const auto* guardWeapon = getWeaponType(mWeaponTypeId);
        if (guardWeapon->mWeaponClass != ESM::WeaponType::Melee)
            return false;
        const bool twoHandedGuard = (guardWeapon->mFlags & ESM::WeaponType::TwoHanded) != 0;
        const std::string group = hasShield ? "shield" : twoHandedGuard
            ? (guardWeapon->mShortGroup == "2w" ? "brutal_weapon_guard_2w" : "brutal_weapon_guard_2c")
            : "brutal_weapon_guard";
        return mAnimation->hasAnimation(group)
            && mAnimation->getTextKeyTime(group + ": brutal guard hold") >= 0.f;
    }

    bool CharacterController::tryRaiseBrutalNpcGuard(double duration, bool missile, bool adrenalineClash)
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const double now = CharacterBrutal::brutalSimulationTime();
        if (now < stats.mBrutalGuardBrokenUntil || (!adrenalineClash && now < stats.mBrutalGuardCooldownUntil))
            return false;
        if (!readyToStartBrutalGuard(adrenalineClash))
            return false;
        const auto& game = Settings::game();
        if (game.mBrutalEnabled && game.mBrutalStamina && game.mBrutalStaminaCombat)
        {
            const float current = stats.getFatigue().getCurrent();
            if (current <= 0.f
                || (!stats.mBrutalBlockRaised && !missile && !adrenalineClash
                    && current < stats.getFatigue().getBase() * BrutalNpcCombat::GuardReserve))
                return false;
        }
        const double nextGuardUntil = std::max(stats.mBrutalGuardUntil, now + duration);
        if (nextGuardUntil <= now)
            return false;
        if (adrenalineClash)
        {
            // Defer active-group teardown until updateBrutalNpcGuard() installs the new guard
            // layer so AnimBlendController blends directly from the NPC's live attack/action
            // pose instead of snapping through idle for one reset!
            MWRender::Animation::ScopedDeferActiveGroupReset deferGuardReset(*mAnimation);
            if (mBrutalNpcAction != BrutalNpcAction::None)
                cancelBrutalNpcAction();
            if (mUpperBodyState != UpperBodyState::WeaponEquipped)
            {
                finalizeMeleeStroke(true);
                if (!mCurrentWeapon.empty())
                {
                    mAnimation->disable(mCurrentWeapon);
                    if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                        mAnimation->detachArrow();
                    else
                        reattachCrossbowBoltIfReloading();
                }
                mUpperBodyState = UpperBodyState::WeaponEquipped;
                mReadyToHit = false;
                mAttackStrength = mAttackWindUp = -1.f;
                mAttackVictim = MWWorld::Ptr();
                mAttackSuccess = false;
                stats.mBrutalGuardBreakingAttack = false;
                stats.setAttackingOrSpell(false);
            }
            stats.mBrutalAdrenalineClashGuard = true;
            stats.mBrutalNpcGuardRequested = true;
            stats.mBrutalMissileGuard = missile;
            stats.mBrutalGuardUntil = nextGuardUntil;
            updateBrutalNpcGuard(0.f);
            if (!stats.mBrutalBlockRaised)
                stats.mBrutalAdrenalineClashGuard = false;
            else
                stats.mBrutalExternalControlLock = std::max(stats.mBrutalExternalControlLock, missile ? 1 : 2);
            return stats.mBrutalBlockRaised;
        }
        stats.mBrutalNpcGuardRequested = true;
        stats.mBrutalMissileGuard = missile;
        stats.mBrutalGuardUntil = nextGuardUntil;
        updateBrutalNpcGuard(0.f);
        return stats.mBrutalBlockRaised;
    }
}
