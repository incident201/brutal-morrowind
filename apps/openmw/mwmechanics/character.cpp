/*
 * OpenMW - The completely unofficial reimplementation of Morrowind
 *
 * This file (character.cpp) is part of the OpenMW package.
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
#include "difficultyscaling.hpp"
#include "../mwphysics/playerkinetics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadgmst.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm/records.hpp>
#include <components/misc/mathutil.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/rng.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/strings/conversion.hpp>

#include <components/settings/values.hpp>

#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwrender/animation.hpp"
#include "../mwrender/brutalblood.hpp"
#include "../mwrender/camera.hpp"
#include "../mwrender/npcanimation.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwphysics/raycasting.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/player.hpp"
#include "../mwworld/spellcaststate.hpp"

#include "actorutil.hpp"
#include "archertactics.hpp"
#include "aicombataction.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "movement.hpp"
#include "npcpairedcombat.hpp"
#include "npcstats.hpp"
#include "security.hpp"
#include "spellcasting.hpp"
#include "weapontype.hpp"

namespace
{
    const ESM::RefId wolfRun = ESM::RefId::stringRefId("WolfRun");

    std::string_view getBestAttack(const ESM::Weapon* weapon)
    {
        int slash = weapon->mData.mSlash[0] + weapon->mData.mSlash[1];
        int chop = weapon->mData.mChop[0] + weapon->mData.mChop[1];
        int thrust = weapon->mData.mThrust[0] + weapon->mData.mThrust[1];
        if (slash == chop && slash == thrust)
            return "slash";
        else if (thrust >= chop && thrust >= slash)
            return "thrust";
        else if (slash >= chop && slash >= thrust)
            return "slash";
        else
            return "chop";
    }

    // Converts a movement Run state to its equivalent Walk state, if there is one.
    MWMechanics::CharacterState runStateToWalkState(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_RunForward:
                return CharState_WalkForward;
            case CharState_RunBack:
                return CharState_WalkBack;
            case CharState_RunLeft:
                return CharState_WalkLeft;
            case CharState_RunRight:
                return CharState_WalkRight;
            case CharState_SwimRunForward:
                return CharState_SwimWalkForward;
            case CharState_SwimRunBack:
                return CharState_SwimWalkBack;
            case CharState_SwimRunLeft:
                return CharState_SwimWalkLeft;
            case CharState_SwimRunRight:
                return CharState_SwimWalkRight;
            default:
                return state;
        }
    }

    // Converts a Hit state to its equivalent Death state.
    MWMechanics::CharacterState hitStateToDeathState(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_SwimKnockDown:
                return CharState_SwimDeathKnockDown;
            case CharState_SwimKnockOut:
                return CharState_SwimDeathKnockOut;
            case CharState_KnockDown:
                return CharState_DeathKnockDown;
            case CharState_KnockOut:
                return CharState_DeathKnockOut;
            default:
                return CharState_None;
        }
    }

    // Converts a movement state to its equivalent base animation group as long as it is a movement state.
    std::string_view movementStateToAnimGroup(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_WalkForward:
                return "walkforward";
            case CharState_WalkBack:
                return "walkback";
            case CharState_WalkLeft:
                return "walkleft";
            case CharState_WalkRight:
                return "walkright";

            case CharState_SwimWalkForward:
                return "swimwalkforward";
            case CharState_SwimWalkBack:
                return "swimwalkback";
            case CharState_SwimWalkLeft:
                return "swimwalkleft";
            case CharState_SwimWalkRight:
                return "swimwalkright";

            case CharState_RunForward:
                return "runforward";
            case CharState_RunBack:
                return "runback";
            case CharState_RunLeft:
                return "runleft";
            case CharState_RunRight:
                return "runright";

            case CharState_SwimRunForward:
                return "swimrunforward";
            case CharState_SwimRunBack:
                return "swimrunback";
            case CharState_SwimRunLeft:
                return "swimrunleft";
            case CharState_SwimRunRight:
                return "swimrunright";

            case CharState_SneakForward:
                return "sneakforward";
            case CharState_SneakBack:
                return "sneakback";
            case CharState_SneakLeft:
                return "sneakleft";
            case CharState_SneakRight:
                return "sneakright";

            case CharState_TurnLeft:
                return "turnleft";
            case CharState_TurnRight:
                return "turnright";
            case CharState_SwimTurnLeft:
                return "swimturnleft";
            case CharState_SwimTurnRight:
                return "swimturnright";
            default:
                return {};
        }
    }

    // Converts a death state to its equivalent animation group as long as it is a death state.
    std::string_view deathStateToAnimGroup(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_SwimDeath:
                return "swimdeath";
            case CharState_SwimDeathKnockDown:
                return "swimdeathknockdown";
            case CharState_SwimDeathKnockOut:
                return "swimdeathknockout";
            case CharState_DeathKnockDown:
                return "deathknockdown";
            case CharState_DeathKnockOut:
                return "deathknockout";
            case CharState_Death1:
                return "death1";
            case CharState_Death2:
                return "death2";
            case CharState_Death3:
                return "death3";
            case CharState_Death4:
                return "death4";
            case CharState_Death5:
                return "death5";
            default:
                return {};
        }
    }

    // Converts a hit state to its equivalent animation group as long as it is a hit state.
    std::string hitStateToAnimGroup(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_SwimHit:
                return "swimhit";
            case CharState_SwimKnockDown:
                return "swimknockdown";
            case CharState_SwimKnockOut:
                return "swimknockout";

            case CharState_Hit:
                return "hit";
            case CharState_KnockDown:
                return "knockdown";
            case CharState_KnockOut:
                return "knockout";

            case CharState_Block:
                return "shield";

            default:
                return {};
        }
    }

    // Converts an idle state to its equivalent animation group.
    std::string idleStateToAnimGroup(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_IdleSwim:
                return "idleswim";
            case CharState_IdleSneak:
                return "idlesneak";
            case CharState_Idle:
            case CharState_SpecialIdle:
                return "idle";
            default:
                return {};
        }
    }

    MWRender::Animation::AnimPriority getIdlePriority(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        MWRender::Animation::AnimPriority priority(Priority_Default);
        switch (state)
        {
            case CharState_IdleSwim:
                return Priority_SwimIdle;
            case CharState_IdleSneak:
                priority[MWRender::BoneGroup_LowerBody] = Priority_SneakIdleLowerBody;
                [[fallthrough]];
            default:
                return priority;
        }
    }

    float getFallDamage(const MWWorld::Ptr& ptr, float fallHeight)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Store<ESM::GameSetting>& store = world->getStore().get<ESM::GameSetting>();

        const float fallDistanceMin = store.find("fFallDamageDistanceMin")->mValue.getFloat();

        if (fallHeight >= fallDistanceMin)
        {
            const float acrobaticsSkill = static_cast<float>(ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics));
            const float jumpSpellBonus = ptr.getClass()
                                             .getCreatureStats(ptr)
                                             .getMagicEffects()
                                             .getOrDefault(ESM::MagicEffect::Jump)
                                             .getMagnitude();
            const float fallAcroBase = store.find("fFallAcroBase")->mValue.getFloat();
            const float fallAcroMult = store.find("fFallAcroMult")->mValue.getFloat();
            const float fallDistanceBase = store.find("fFallDistanceBase")->mValue.getFloat();
            const float fallDistanceMult = store.find("fFallDistanceMult")->mValue.getFloat();

            float x = fallHeight - fallDistanceMin;
            x -= (1.5f * acrobaticsSkill) + jumpSpellBonus;
            x = std::max(0.0f, x);

            float a = fallAcroBase + fallAcroMult * (100 - acrobaticsSkill);
            x = fallDistanceBase + fallDistanceMult * x;
            x *= a;

            return x;
        }
        return 0.f;
    }

}

namespace MWMechanics::CharacterBrutal
{
    double brutalSimulationTime()
    {
        return MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
    }
}

namespace MWMechanics
{
    namespace
    {
        bool isPlacedCorpse(const MWWorld::Ptr& ptr)
        {
            if (!ptr.getCellRef().getRefNum().hasContentFile()
                || ptr.getClass().getCreatureStats(ptr).getHealth().getBase() != 0.f)
                return false;
            if (ptr.getClass().isNpc())
            {
                const auto* base = ptr.get<ESM::NPC>()->mBase;
                return base->mNpdtType == ESM::NPC::NPC_DEFAULT && base->mNpdt.mHealth == 0;
            }
            return ptr.getType() == ESM::Creature::sRecordId && ptr.get<ESM::Creature>()->mBase->mData.mHealth == 0;
        }
    }

    float calculateRagdollFallDamage(const MWWorld::Ptr& ptr, float height)
    {
        return getFallDamage(ptr, height)*(1.f-.25f*ptr.getClass().getCreatureStats(ptr).getFatigueTerm());
    }

    std::string CharacterController::chooseRandomGroup(const std::string& prefix, int* num) const
    {
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();

        int numAnims = 0;
        while (mAnimation->hasAnimation(prefix + std::to_string(numAnims + 1)))
            ++numAnims;

        int roll = Misc::Rng::rollDice(numAnims, prng) + 1; // [1, numAnims]
        if (num)
            *num = roll;
        return prefix + std::to_string(roll);
    }

    void CharacterController::clearStateAnimation(std::string& anim) const
    {
        if (anim.empty())
            return;
        if (mAnimation)
            mAnimation->disable(anim);
        anim.clear();
    }

    void CharacterController::resetCurrentJumpState()
    {
        clearStateAnimation(mCurrentJump);
        mJumpState = JumpState_None;
    }

    void CharacterController::resetCurrentMovementState()
    {
        clearStateAnimation(mCurrentMovement);
        mMovementState = CharState_None;
        mBrutalSprintRequested = false;
        mMovementAnimationHasMovement = false;
    }

    void CharacterController::resetCurrentIdleState()
    {
        clearStateAnimation(mCurrentIdle);
        clearStateAnimation(mCurrentThrownLeftIdle);
        mIdleState = CharState_None;
    }

    void CharacterController::resetCurrentHitState()
    {
        clearStateAnimation(mCurrentHit);
        mHitState = CharState_None;
    }

    void CharacterController::resetCurrentWeaponState()
    {
        if (mPtr == getPlayer())
            endBrutalAdrenalineClash(mPtr, "cancelled");
        mPendingAdrenalineCounter.reset();
        finalizeMeleeStroke(true);
        cancelBrutalCombo();
        cancelBrutalWeaponWipe();
        cancelGroundFinisher();
        cancelBackstab(false);
        cancelDaggerThrowStance(false, false);
        cancelAdrenalineFinisher();
        clearStateAnimation(mCurrentWeapon);
        mUpperBodyState = UpperBodyState::None;
        resetTransientBrutalCombatState(false);
    }

    void CharacterController::resetCurrentDeathState()
    {
        clearStateAnimation(mCurrentDeath);
        mDeathState = CharState_None;
    }

    // An exhausted actor (fatigue below zero) slumps into a living ragdoll instead of
    // Morrowind's knockout clip, and stays down until its fatigue recovers
    // (PhysicsSystem holds the recovery). True while the ragdoll owns the body.
    bool CharacterController::collapseIntoRagdoll(bool swimming)
    {
        if (!mPtr.getClass().isNpc() || swimming || !Settings::game().mBrutalEnabled
            || !Settings::game().mBrutalRagdoll)
            return false;
        if (mAnimation->isRagdollPose())
            return true;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            return false;
        if (mPtr == getPlayer())
        {
            if (MWBase::Environment::get().getWorld()->isFlying(mPtr)
                || mPtr.getClass().getNpcStats(mPtr).isWerewolf())
                return false;
            cancelAttackForKick();
            cancelBrutalSlide();
        }
        // A slight forward slump: the legs give way under the actor's own weight.
        const float yaw = mPtr.getRefData().getPosition().rot[2];
        const osg::Vec3f slump(std::sin(yaw), std::cos(yaw), 0.f);
        return MWBase::Environment::get().getWorld()->applyNpcKick(mPtr, slump * 60.f, MWWorld::Ptr(), true);
    }

    void CharacterController::finishPlayerKnockdownRecovery()
    {
        if (mPtr != getPlayer() || !mAnimation || mAnimation->isRagdollPose())
            return;
        auto* playerAnim = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        if (!playerAnim || !playerAnim->hasPlayerDeathView())
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead())
            return;
        const auto world = MWBase::Environment::get().getWorld();
        auto* camera = world->getCamera();
        const float targetYaw = (camera && camera->getPlayerKnockdownTargetYaw())
            ? *camera->getPlayerKnockdownTargetYaw()
            : mPtr.getRefData().getPosition().rot[2];
        stats.setKnockedDown(false);
        stats.setHitRecovery(false);
        if (mHitState != CharState_None)
        {
            clearStateAnimation(mCurrentHit);
            mHitState = CharState_None;
            mCurrentHit.clear();
        }
        world->rotateObject(mPtr, osg::Vec3f(0.f, 0.f, targetYaw));
        if (camera)
            camera->endPlayerKnockdownView();
        playerAnim->restorePlayerDeathView(true);
        if (camera)
            camera->processViewChange();
        auto& movementSettings = mPtr.getClass().getMovementSettings(mPtr);
        movementSettings.mPosition[0] = movementSettings.mPosition[1] = movementSettings.mPosition[2] = 0.f;
        movementSettings.mRotation[0] = movementSettings.mRotation[1] = movementSettings.mRotation[2] = 0.f;
        forceStateUpdate();
    }

    void CharacterController::refreshHitRecoilAnims()
    {
        auto& charClass = mPtr.getClass();
        if (!charClass.isActor())
            return;
        const auto world = MWBase::Environment::get().getWorld();
        auto& stats = charClass.getCreatureStats(mPtr);
        bool knockout = stats.getFatigue().getCurrent() < 0 || stats.getFatigue().getBase() == 0;
        bool recovery = stats.getHitRecovery();
        bool knockdown = stats.getKnockedDown();
        stats.mBrutalHitReaction.observe(recovery || knockdown || knockout || isRecovery(),
            isBrutalMeleeAttackActive(), CharacterBrutal::brutalSimulationTime());
        bool block = stats.getBlock() && !knockout && !recovery && !knockdown
            && !isBrutalNpcActionActive();
        bool isSwimming = world->isSwimming(mPtr);

        stats.setBlock(false);

        if (mPtr == getPlayer() && mHitState == CharState_Block && block)
        {
            mHitState = CharState_None;
            resetCurrentIdleState();
        }

        if (!usesNpcMeleeRig() && mUpperBodyState > UpperBodyState::WeaponEquipped)
        {
            recovery = false;
            stats.setHitRecovery(false);
        }

        if (mHitState != CharState_None)
        {
            if (!mAnimation->isPlaying(mCurrentHit))
            {
                if (isKnockedOut() && mCurrentHit.empty() && knockout)
                    return;

                mHitState = CharState_None;
                mCurrentHit.clear();
                stats.setKnockedDown(false);
                stats.setHitRecovery(false);
                stats.mBrutalHitReaction.observe(false, isBrutalMeleeAttackActive(), CharacterBrutal::brutalSimulationTime());
                resetCurrentIdleState();
            }
            else if (isKnockedOut())
                mAnimation->setLoopingEnabled(mCurrentHit, knockout);
            return;
        }

        if (!knockout && !knockdown && !recovery && !block)
            return;

        if (mPtr == getPlayer())
        {
            // Switching from first-person arms to the full body rebuilds the
            // model and re-enters this function. Do not start a second fall
            // before the arm pose and off-hand mount have been transferred.
            // A new exhaustion during the stand-up can still interrupt it.
            const auto* playerAnim = dynamic_cast<const MWRender::NpcAnimation*>(mAnimation);
            const auto* camera = world->getCamera();
            const bool interruptRecovery = knockout && camera && camera->getPlayerKnockdownTargetYaw();
            if (mAnimation->isRagdollPose()
                || (playerAnim && playerAnim->hasPlayerDeathView() && !interruptRecovery))
                return;
        }

        if ((knockout || (mPtr == getPlayer() && knockdown)) && collapseIntoRagdoll(isSwimming))
            return;

        MWRender::Animation::AnimPriority priority(Priority_Knockdown);
        std::string_view startKey = "start";
        std::string_view stopKey = "stop";
        if (knockout)
        {
            mHitState = isSwimming ? CharState_SwimKnockOut : CharState_KnockOut;
            stats.setKnockedDown(true);
        }
        else if (knockdown)
        {
            mHitState = isSwimming ? CharState_SwimKnockDown : CharState_KnockDown;
        }
        else if (recovery)
        {
            mHitState = isSwimming ? CharState_SwimHit : CharState_Hit;
            priority = Priority_Hit;
        }
        else if (block)
        {
            mHitState = CharState_Block;
            priority = Priority_Hit;
            priority[MWRender::BoneGroup_LeftArm] = Priority_Block;
            priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
            startKey = "block start";
            stopKey = "block stop";
        }

        mCurrentHit = hitStateToAnimGroup(mHitState);

        if (isRecovery())
        {
            mCurrentHit = chooseRandomGroup(mCurrentHit);
            if (mHitState == CharState_SwimHit && !mAnimation->hasAnimation(mCurrentHit))
                mCurrentHit = chooseRandomGroup(hitStateToAnimGroup(CharState_Hit));
        }

        // Cancel upper body animations
        if (isKnockedOut() || isKnockedDown())
        {
            cancelBrutalNpcAction();
            finalizeMeleeStroke(true);
            if (!mCurrentWeapon.empty())
                mAnimation->disable(mCurrentWeapon);
            if (mUpperBodyState != UpperBodyState::None)
            {
                mUpperBodyState = UpperBodyState::WeaponEquipped;
                if (isWeaponType(mWeaponTypeId))
                    mAnimation->showWeapons(true);
                if (mDeferringCarriedLeft)
                {
                    mDeferringCarriedLeft = false;
                    if (!mAnimation->useShieldAnimations())
                        mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
                }
            }
        }

        if (!mAnimation->hasAnimation(mCurrentHit))
        {
            mCurrentHit.clear();
            return;
        }

        // Imported Source small-hit layers explicitly exclude root/leg weights.
        // Preserve the underlying locomotion mask rather than replacing it with
        // an empty or neutral lower-body track. Unmarked vanilla clips keep All.
        playBlendedAnimation(mCurrentHit, priority,
            isUpperBodyRecovery() ? MWRender::BlendMask_UpperBody : MWRender::BlendMask_All,
            true, 1, startKey, stopKey, 0.0f, std::numeric_limits<uint32_t>::max());
    }

    void CharacterController::refreshJumpAnims(JumpingState jump, bool force)
    {
        if (!force && jump == mJumpState)
            return;

        if (jump == JumpState_None)
        {
            if (!mCurrentJump.empty())
                resetCurrentIdleState();
            resetCurrentJumpState();
            return;
        }

        std::string_view weapShortGroup = getWeaponShortGroup(mWeaponTypeId);
        std::string jumpAnimName = "jump";
        jumpAnimName += weapShortGroup;
        MWRender::Animation::BlendMask jumpmask = MWRender::BlendMask_All;
        if (!weapShortGroup.empty() && !mAnimation->hasAnimation(jumpAnimName))
            jumpAnimName = fallbackShortWeaponGroup("jump", &jumpmask);

        if (!mAnimation->hasAnimation(jumpAnimName))
        {
            if (!mCurrentJump.empty())
                resetCurrentIdleState();
            resetCurrentJumpState();
            return;
        }

        bool startAtLoop = (jump == mJumpState);
        mJumpState = jump;
        clearStateAnimation(mCurrentJump);

        mCurrentJump = jumpAnimName;
        if (mJumpState == JumpState_InAir)
            playBlendedAnimation(jumpAnimName, Priority_Jump, jumpmask, false, 1.0f,
                startAtLoop ? "loop start" : "start", "stop", 0.f, std::numeric_limits<uint32_t>::max());
        else if (mJumpState == JumpState_Landing)
            playBlendedAnimation(jumpAnimName, Priority_Jump, jumpmask, true, 1.0f, "loop stop", "stop", 0.0f, 0);
    }

    bool CharacterController::onOpen() const
    {
        if (mPtr.getType() == ESM::Container::sRecordId && mAnimation)
        {
            if (!mAnimation->hasAnimation("containeropen"))
                return true;

            if (mAnimation->isPlaying("containeropen"))
                return false;

            if (mAnimation->isPlaying("containerclose"))
                return false;

            mAnimation->play(
                "containeropen", Priority_Scripted, MWRender::BlendMask_All, false, 1.0f, "start", "stop", 0.f, 0);
            if (mAnimation->isPlaying("containeropen"))
                return false;
        }

        return true;
    }

    void CharacterController::onClose() const
    {
        if (mPtr.getType() == ESM::Container::sRecordId)
        {
            if (!mAnimation || !mAnimation->hasAnimation("containerclose"))
                return;

            float complete, startPoint = 0.f;
            bool animPlaying = mAnimation->getInfo("containeropen", &complete);
            if (animPlaying)
                startPoint = 1.f - complete;

            mAnimation->play("containerclose", Priority_Scripted, MWRender::BlendMask_All, false, 1.0f, "start", "stop",
                startPoint, 0);
        }
    }

    std::string_view CharacterController::getWeaponAnimation(ESM::RefId weaponType) const
    {
        weaponType = brutalAnimationWeaponType(weaponType);
        std::string_view weaponGroup = getWeaponType(weaponType)->mLongGroup;
        if (isWeaponOrToolType(weaponType) && !mAnimation->hasAnimation(weaponGroup))
        {
            static const std::string_view oneHandFallback
                = getWeaponType(ESM::WeaponType::LongBladeOneHand)->mLongGroup;
            static const std::string_view twoHandFallback
                = getWeaponType(ESM::WeaponType::LongBladeTwoHand)->mLongGroup;

            const ESM::WeaponType* weapInfo = getWeaponType(weaponType);

            // For real two-handed melee weapons use 2h swords animations as fallback, otherwise use the 1h ones
            if (weapInfo->mFlags & ESM::WeaponType::TwoHanded && weapInfo->mWeaponClass == ESM::WeaponType::Melee)
                weaponGroup = twoHandFallback;
            else
                weaponGroup = oneHandFallback;
        }
        else if (weaponType == ESM::WeaponType::HandToHand && !mPtr.getClass().isBipedal(mPtr))
            return "attack1";

        return weaponGroup;
    }

    std::string_view CharacterController::getWeaponShortGroup(ESM::RefId weaponType) const
    {
        if (weaponType == ESM::WeaponType::HandToHand && !mPtr.getClass().isBipedal(mPtr))
            return {};
        return getWeaponType(brutalAnimationWeaponType(weaponType))->mShortGroup;
    }

    std::string CharacterController::fallbackShortWeaponGroup(
        const std::string& baseGroupName, MWRender::Animation::BlendMask* blendMask) const
    {
        if (!isWeaponOrToolType(mWeaponTypeId))
        {
            if (blendMask != nullptr)
                *blendMask = MWRender::BlendMask_LowerBody;

            return baseGroupName;
        }

        static const std::string_view oneHandFallback = getWeaponShortGroup(ESM::WeaponType::LongBladeOneHand);
        static const std::string_view twoHandFallback = getWeaponShortGroup(ESM::WeaponType::LongBladeTwoHand);

        std::string groupName = baseGroupName;
        const ESM::WeaponType* weapInfo = getWeaponType(mWeaponTypeId);

        // For real two-handed melee weapons use 2h swords animations as fallback, otherwise use the 1h ones
        if (weapInfo->mFlags & ESM::WeaponType::TwoHanded && weapInfo->mWeaponClass == ESM::WeaponType::Melee)
            groupName += twoHandFallback;
        else
            groupName += oneHandFallback;

        // Special case for crossbows - we should apply 1h animations a fallback only for lower body
        if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow && blendMask != nullptr)
            *blendMask = MWRender::BlendMask_LowerBody;
        // Dark Messiah first-person bows have no dedicated jump1h/fallback arm clips:
        // keep the bow mounted in the left hand (idlebow) instead of snapping both
        // arms into the 1h sword jump pose.
        else if (mWeaponTypeId == ESM::WeaponType::MarksmanBow && blendMask != nullptr
            && ((mPtr == getPlayer() && brutalDmFirstPerson() && MWBase::Environment::get().getWorld()->isFirstPerson())
                || (mPtr != getPlayer() && mAnimation->hasAnimation("brutal_bow_search")))
            && mAnimation->hasAnimation("idlebow"))
            *blendMask = MWRender::BlendMask_LowerBody;
        // Dark Messiah first-person thrown weapons keep their right-arm ready stance
        // (idle1t) instead of snapping the throwing hand into a 1h sword grip while moving.
        else if (mWeaponTypeId == ESM::WeaponType::MarksmanThrown && blendMask != nullptr && mPtr == getPlayer()
            && brutalDmFirstPerson() && MWBase::Environment::get().getWorld()->isFirstPerson()
            && mAnimation->hasAnimation("idle1t"))
            *blendMask = static_cast<MWRender::Animation::BlendMask>(
                MWRender::BlendMask_LowerBody | MWRender::BlendMask_LeftArm);

        if (!mAnimation->hasAnimation(groupName))
        {
            groupName = baseGroupName;
            if (blendMask != nullptr)
                *blendMask = MWRender::BlendMask_LowerBody;
        }

        return groupName;
    }

    void CharacterController::refreshMovementAnims(CharacterState movement, bool force)
    {
        if (usesNpcMeleeRig() && mPtr != getPlayer())
        {
            const auto& movementStats = mPtr.getClass().getCreatureStats(mPtr);
            if (mAnimation->setNpcCombatWalking(movementStats.getAiSequence().isInCombat()
                    || (movementStats.mWristWound.active() && !movementStats.isDead())))
                force |= mCurrentMovement.starts_with("walk");
        }
        const bool sprintRequested = (mBrutalSprinting || mBrutalSprintTail) && movement == CharState_RunForward;
        if (movement == mMovementState && !force && sprintRequested == mBrutalSprintRequested)
            return;

        std::string_view movementAnimGroup = movementStateToAnimGroup(movement);

        if (movementAnimGroup.empty())
        {
            if (!mCurrentMovement.empty())
                resetCurrentIdleState();
            resetCurrentMovementState();
            return;
        }
        std::string movementAnimName{ movementAnimGroup };

        mMovementState = movement;
        mBrutalSprintRequested = sprintRequested;
        MWRender::Animation::BlendMask movemask = MWRender::BlendMask_All;

        std::string_view weapShortGroup = getWeaponShortGroup(mWeaponTypeId);

        // Non-biped creatures don't use spellcasting-specific movement animations.
        if (!isWeaponOrToolType(mWeaponTypeId) && !mPtr.getClass().isBipedal(mPtr))
            weapShortGroup = {};

        std::string::size_type swimpos = movementAnimName.find("swim");
        const bool isWerewolf = mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf();
        // Imported DM first-person swim clips are bare-handed strokes. Keep
        // armed, spell, fist, bow, thrown and probe stances when drawn in water.
        const bool bareSwimOnly = swimpos != std::string::npos && !weapShortGroup.empty()
            && !isWerewolf && mPtr == getPlayer() && brutalDmFirstPerson()
            && MWBase::Environment::get().getWorld()->isFirstPerson();
        if (bareSwimOnly || !mAnimation->hasAnimation(movementAnimName))
        {
            if (swimpos != std::string::npos)
            {
                movementAnimName.erase(swimpos, 4);
                swimpos = std::string::npos;
            }
        }

        if (swimpos == std::string::npos && !weapShortGroup.empty())
        {
            std::string weapMovementAnimName;
            // Spellcasting stance turning is a special case
            if (mWeaponTypeId == ESM::WeaponType::Spell && isTurning())
            {
                weapMovementAnimName = weapShortGroup;
                weapMovementAnimName += movementAnimName;
            }
            else
            {
                weapMovementAnimName = movementAnimName;
                weapMovementAnimName += weapShortGroup;
            }

            if (!mAnimation->hasAnimation(weapMovementAnimName))
                weapMovementAnimName = fallbackShortWeaponGroup(movementAnimName, &movemask);

            movementAnimName = std::move(weapMovementAnimName);
        }

        // Dark Messiah's player sprint (@Megasprint_*) replaces the forward run.
        bool sprintAnim = false;
        if (sprintRequested)
        {
            std::string sprint = "brutal_sprint";
            sprint += weapShortGroup;
            // Short blades share the imported one-handed set. Ordinary gait
            // groups already use that fallback; the sprint must use it too.
            if (!mAnimation->hasAnimation(sprint) && mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand)
                sprint = "brutal_sprint1h";
            if (mAnimation->hasAnimation(sprint))
            {
                movementAnimName = std::move(sprint);
                movemask = MWRender::BlendMask_All;
                sprintAnim = true;
            }
        }

        if (!mAnimation->hasAnimation(movementAnimName))
        {
            std::string::size_type runpos = movementAnimName.find("run");
            if (runpos != std::string::npos)
                movementAnimName.replace(runpos, 3, "walk");

            if (!mAnimation->hasAnimation(movementAnimName))
            {
                if (!mCurrentMovement.empty())
                    resetCurrentIdleState();
                resetCurrentMovementState();
                return;
            }
        }

        // Compare the actual playing and next selected sources, including
        // their support-foot contacts. Unknown replacement clips start normally.
        const bool meleeMovement = usesBrutalNpcMeleeMovement();
        const bool npcWalk = meleeMovement
            && ((mAnimation->hasNpcPairedFamily() && movementAnimName.starts_with("walk"))
                || movementAnimName == "walkforward1h" || movementAnimName == "walkback1h"
                || movementAnimName == "walkleft1h" || movementAnimName == "walkright1h");
        const bool oneHandedGait = meleeMovement && movementAnimName.ends_with("1h") && mCurrentMovement.ends_with("1h");
        const bool combatGait = (mAnimation->hasNpcPairedFamily() || oneHandedGait)
            && (movementAnimName.starts_with("walk") || movementAnimName.starts_with("run"))
            && (mCurrentMovement.starts_with("walk") || mCurrentMovement.starts_with("run"));
        const bool carrySwim = !isWerewolf && mPtr == getPlayer() && brutalDmFirstPerson()
            && MWBase::Environment::get().getWorld()->isFirstPerson()
            && mCurrentMovement.starts_with("swim") && movementAnimName.starts_with("swim");
        float startpoint = 0.f;
        if (!mCurrentMovement.empty() && ((!npcWalk && movementAnimName == mCurrentMovement) || carrySwim))
            mAnimation->getInfo(mCurrentMovement, &startpoint);
        else if (npcWalk || combatGait)
            startpoint = mAnimation->getNpcStrideStart(mCurrentMovement, movementAnimName);

        mMovementAnimationHasMovement = true;

        clearStateAnimation(mCurrentMovement);
        mCurrentMovement = std::move(movementAnimName);

        // For non-flying creatures, MW uses the Walk animation to calculate the animation velocity
        // even if we are running. This must be replicated, otherwise the observed speed would differ drastically.
        mAdjustMovementAnimSpeed = true;
        // Imported humanoid combat uses the actual gait's accumulated
        // travel, including different lengths for the walk and run cycles.
        if (mPtr.getClass().getType() == ESM::Creature::sRecordId
            && !(mAnimation->usesCreatureMelee() && meleeMovement
                && (mCurrentMovement.starts_with("walk") || mCurrentMovement.starts_with("run")))
            && !(mPtr.get<ESM::Creature>()->mBase->mFlags & ESM::Creature::Flies))
        {
            CharacterState walkState = runStateToWalkState(mMovementState);
            std::string_view anim = movementStateToAnimGroup(walkState);

            mMovementAnimSpeed = mAnimation->getVelocity(anim);
            if (mMovementAnimSpeed <= 1.0f)
            {
                // Another bug: when using a fallback animation (e.g. RunForward as fallback to SwimRunForward),
                // then the equivalent Walk animation will not use a fallback, and if that animation doesn't exist
                // we will play without any scaling.
                // Makes the speed attribute of most water creatures totally useless.
                // And again, this can not be fixed without patching game data.
                mAdjustMovementAnimSpeed = false;
                mMovementAnimSpeed = 1.f;
            }
        }
        else
        {
            mMovementAnimSpeed = mAnimation->getVelocity(mCurrentMovement);

            if (mMovementAnimSpeed <= 1.0f)
            {
                // The first person anims don't have any velocity to calculate a speed multiplier from.
                // We use the third person velocities instead.
                // FIXME: should be pulled from the actual animation, but it is not presently loaded.
                bool sneaking = mMovementState == CharState_SneakForward || mMovementState == CharState_SneakBack
                    || mMovementState == CharState_SneakLeft || mMovementState == CharState_SneakRight;
                bool swimming = swimpos != std::string::npos;
                mMovementAnimSpeed = swimming ? (isRunning() ? 107.73f : 82.52f)
                                              : (sneaking ? 33.5452f : (isRunning() ? 222.857f : 154.064f));
                mMovementAnimationHasMovement = false;
                const auto& cls = mPtr.getClass();
                if (mPtr == getPlayer() && brutalKineticPlayerMovement()
                    && (cls.getCreatureStats(mPtr).mBrutalGait != MWPhysics::PlayerKinetics::Gait_Stance
                        || cls.getNormalizedEncumbrance(mPtr) > 1.f || swimming))
                {
                    // Imported Dark Messiah clips play at their authored rate at DM's speeds.
                    namespace K = MWPhysics::PlayerKinetics;
                    mMovementAnimSpeed = swimming ? K::SwimSpeed
                        : sneaking                ? K::SneakSpeed
                        : sprintAnim              ? K::SprintSpeed
                        : isRunning()             ? K::RunSpeed
                                                  : K::WalkSpeed;
                }
            }
        }

        playBlendedAnimation(mCurrentMovement, Priority_Movement, movemask, false, 1.f, "start", "stop", startpoint,
            std::numeric_limits<uint32_t>::max(), true);
    }

    void CharacterController::refreshIdleAnims(CharacterState idle, bool force)
    {
        // FIXME: if one of the below states is close to their last animation frame (i.e. will be disabled in the coming
        // update), the idle animation should be displayed
        if (((mUpperBodyState != UpperBodyState::None && mUpperBodyState != UpperBodyState::WeaponEquipped)
                || mMovementState != CharState_None || !mCurrentHit.empty())
            && !mPtr.getClass().isBipedal(mPtr))
        {
            resetCurrentIdleState();
            return;
        }

        if (!force && idle == mIdleState && (mAnimation->isPlaying(mCurrentIdle) || !mAnimQueue.empty()))
            return;

        mIdleState = idle;

        std::string idleGroup = idleStateToAnimGroup(mIdleState);
        if (idleGroup.empty())
        {
            resetCurrentIdleState();
            return;
        }

        // Imported first-person melee sets distinguish bare and armed crouch.
        // The common bare clip must not replace stock bows, spells, fists or probes.
        // Imported DM swimming idle is likewise bare-handed only.
        const std::string_view shortGroup = getWeaponShortGroup(mWeaponTypeId);
        const bool isWerewolf = mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf();
        const bool brutalFp = !isWerewolf && mPtr == getPlayer() && brutalDmFirstPerson()
            && MWBase::Environment::get().getWorld()->isFirstPerson();
        const bool importedWeaponSneak = mIdleState == CharState_IdleSneak && brutalFp && !shortGroup.empty();
        const bool importedWeaponSwim = mIdleState == CharState_IdleSwim && brutalFp && !shortGroup.empty();
        bool importedCrouch = false;
        if (importedWeaponSneak && isWeaponOrToolType(mWeaponTypeId) && mWeaponTypeId != ESM::WeaponType::PickProbe)
        {
            const std::string_view suffix = shortGroup == "1h" || shortGroup == "1s" ? "1h"
                : usesBrutalPairedWeapon()                                           ? shortGroup
                                                                                     : "";
            std::string armedSneak = idleGroup;
            armedSneak += suffix;
            if (!suffix.empty() && mAnimation->hasAnimation(armedSneak))
            {
                idleGroup = std::move(armedSneak);
                importedCrouch = true;
            }
        }

        MWRender::Animation::AnimPriority priority = getIdlePriority(mIdleState);
        size_t numLoops = std::numeric_limits<uint32_t>::max();

        // Only play "idleswim" or "idlesneak" if they exist. Otherwise, fallback to
        // "idle"+weapon or "idle".
        bool fallback = mIdleState != CharState_Idle
            && (!mAnimation->hasAnimation(idleGroup) || (importedWeaponSneak && !importedCrouch)
                || importedWeaponSwim);
        if (fallback)
        {
            priority = getIdlePriority(CharState_Idle);
            idleGroup = idleStateToAnimGroup(CharState_Idle);
        }

        if (fallback || mIdleState == CharState_Idle || mIdleState == CharState_SpecialIdle)
        {
            std::string_view weapShortGroup = getWeaponShortGroup(mWeaponTypeId);
            if (!weapShortGroup.empty())
            {
                std::string weapIdleGroup = idleGroup;
                weapIdleGroup += weapShortGroup;
                if (!mAnimation->hasAnimation(weapIdleGroup))
                    weapIdleGroup = fallbackShortWeaponGroup(idleGroup);
                idleGroup = std::move(weapIdleGroup);

                // play until the Loop Stop key 2 to 5 times, then play until the Stop key
                // this replicates original engine behavior for the "Idle1h" 1st-person animation
                auto& prng = MWBase::Environment::get().getWorld()->getPrng();
                numLoops = 1 + Misc::Rng::rollDice(4, prng);
            }
        }

        if (!mAnimation->hasAnimation(idleGroup))
        {
            resetCurrentIdleState();
            return;
        }

        float startPoint = 0.f;
        // There is no need to restart anim if the new and old anims are the same.
        // Just update the number of loops.
        if (mCurrentIdle == idleGroup)
            mAnimation->getInfo(mCurrentIdle, &startPoint);

        clearStateAnimation(mCurrentIdle);
        // Imported thrown clips animate only the right arm. Keep a separate
        // shield idle on the left, rather than inheriting a previous weapon's
        // pose (or the rebuilt skeleton's rest pose after an inventory pause).
        bool thrownShield = false;
        if (mPtr == getPlayer() && brutalDmFirstPerson()
            && MWBase::Environment::get().getWorld()->isFirstPerson()
            && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Thrown)
        {
            const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            thrownShield = left != inventory.end() && left->getType() == ESM::Armor::sRecordId
                && mAnimation->hasAnimation("idle1h");
        }
        if (thrownShield)
        {
            if (mCurrentThrownLeftIdle.empty() || !mAnimation->isPlaying(mCurrentThrownLeftIdle))
            {
                mCurrentThrownLeftIdle = "idle1h";
                MWRender::Animation::AnimPriority leftPriority(Priority_Default);
                leftPriority[MWRender::BoneGroup_LeftArm] = Priority_WeaponLowerBody;
                playBlendedAnimation(mCurrentThrownLeftIdle, leftPriority, MWRender::BlendMask_LeftArm,
                    false, 1.f, "start", "stop", 0.f, std::numeric_limits<uint32_t>::max(), true);
            }
        }
        else
            clearStateAnimation(mCurrentThrownLeftIdle);

        mCurrentIdle = std::move(idleGroup);
        playBlendedAnimation(mCurrentIdle, priority, MWRender::BlendMask_All, false, 1.0f, "start", "stop", startPoint,
            static_cast<uint32_t>(numLoops), true);
    }

    void CharacterController::refreshCurrentAnims(
        CharacterState idle, CharacterState movement, JumpingState jump, bool force)
    {
        // If the current animation is scripted, do not touch it
        if (isScriptedAnimPlaying())
            return;

        refreshHitRecoilAnims();
        refreshJumpAnims(jump, force);
        refreshMovementAnims(movement, force);

        // idle handled last as it can depend on the other states
        refreshIdleAnims(idle, force);
    }

    void CharacterController::playDeath(float startpoint, CharacterState death)
    {
        if (!mPtr.getClass().isNpc() && mAnimation && mAnimation->isRagdollPose())
            return; // A creature's falling body owns its pose.
        if (Settings::game().mBrutalRagdoll && mPtr.getClass().isNpc() && mPtr != getPlayer())
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            // NPC death never runs a canned sequence. A loaded finished corpse
            // may sample its saved static endpoint, but must not disturb either
            // a physical ragdoll or the unsupported-skeleton frozen fallback.
            if (!stats.isDead() || (!stats.isDeathAnimationFinished() && !isPlacedCorpse(mPtr)) || startpoint < 1.f
                || (mAnimation && mAnimation->isRagdollPose())
                || MWBase::Environment::get().getWorld()->getNpcRagdollStatus(mPtr).mExists)
                return;
        }
        mDeathState = death;
        mCurrentDeath = deathStateToAnimGroup(mDeathState);
        mPtr.getClass().getCreatureStats(mPtr).setDeathAnimation(
            static_cast<signed char>(mDeathState - CharState_Death1));

        // For dead actors, refreshCurrentAnims is no longer called, so we need to disable the movement state manually.
        // Note that these animations wouldn't actually be visible (due to the Death animation's priority being higher).
        // However, they could still trigger text keys, such as Hit events, or sounds.
        resetCurrentMovementState();
        resetCurrentWeaponState();
        resetCurrentHitState();
        resetCurrentIdleState();
        resetCurrentJumpState();

        playBlendedAnimation(
            mCurrentDeath, Priority_Death, MWRender::BlendMask_All, false, 1.0f, "start", "stop", startpoint, 0);
    }

    CharacterState CharacterController::chooseRandomDeathState() const
    {
        int selected = 0;
        chooseRandomGroup("death", &selected);
        return static_cast<CharacterState>(CharState_Death1 + (selected - 1));
    }

    void CharacterController::playRandomDeath(float startpoint)
    {
        if (mPtr == getPlayer())
        {
            const bool deathScene = brutalPlayerDeathScene();
            if (!deathScene)
                MWBase::Environment::get().getWorld()->getCamera()->setMode(MWRender::Camera::Mode::ThirdPerson, true);
            if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
            {
                // Both death views need animations from the full rig.
                if (deathScene)
                    animation->preparePlayerDeathPose();
                else
                    animation->setViewMode(MWRender::NpcAnimation::VM_Normal);
            }
        }

        mDeathState = hitStateToDeathState(mHitState);
        if (mDeathState == CharState_None && MWBase::Environment::get().getWorld()->isSwimming(mPtr))
            mDeathState = CharState_SwimDeath;

        if (mDeathState == CharState_None
            || (mAnimation && !mAnimation->hasAnimation(deathStateToAnimGroup(mDeathState))))
            mDeathState = chooseRandomDeathState();

        // Do not interrupt scripted animation by death
        if (!mAnimation || isScriptedAnimPlaying())
            return;

        playDeath(startpoint, mDeathState);
    }

    std::string CharacterController::chooseRandomAttackAnimation() const
    {
        std::string result;
        bool isSwimming = MWBase::Environment::get().getWorld()->isSwimming(mPtr);
        const bool isSpell = mWeaponTypeId == ESM::WeaponType::Spell;

        if (isSwimming)
            result = isSpell ? "swimattack1" : chooseRandomGroup("swimattack");

        if (!isSwimming || !mAnimation->hasAnimation(result))
            result = isSpell ? "attack1" : chooseRandomGroup("attack");

        return result;
    }

    CharacterController::CharacterController(const MWWorld::Ptr& ptr, MWRender::Animation& anim)
        : mPtr(ptr)
        , mAnimation(&anim)
    {
        mAnimation->setTextKeyListener(this);

        const MWWorld::Class& cls = mPtr.getClass();
        if (cls.isActor())
        {
            /* Accumulate along X/Y only for now, until we can figure out how we should
             * handle knockout and death which moves the character down. */
            mAnimation->setAccumulation(osg::Vec3f(1.0f, 1.0f, 0.0f));

            if (cls.hasInventoryStore(mPtr))
            {
                getActiveWeapon(mPtr, &mWeaponTypeId);
                if (!mWeaponTypeId.empty())
                {
                    mUpperBodyState = UpperBodyState::WeaponEquipped;
                    mCurrentWeapon = getWeaponAnimation(mWeaponTypeId);
                }

                if (!mWeaponTypeId.empty() && mWeaponTypeId != ESM::WeaponType::Spell
                    && mWeaponTypeId != ESM::WeaponType::HandToHand)
                {
                    mAnimation->showWeapons(true);
                    // Note: controllers for ranged weapon should use time for beginning of animation to play shooting
                    // properly, for other weapons they should use absolute time. Some mods rely on this behaviour (to
                    // rotate throwing projectiles, for example)
                    ESM::WeaponType::Class weaponClass = getWeaponType(mWeaponTypeId)->mWeaponClass;
                    bool useRelativeDuration = weaponClass == ESM::WeaponType::Ranged;
                    mAnimation->setWeaponGroup(mCurrentWeapon, useRelativeDuration);
                }

                mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
            }

            if (!cls.getCreatureStats(mPtr).isDead())
            {
                mIdleState = CharState_Idle;
                if (cls.getCreatureStats(mPtr).getFallHeight() > 0)
                    mJumpState = JumpState_InAir;
            }
            else
            {
                const MWMechanics::CreatureStats& cStats = mPtr.getClass().getCreatureStats(mPtr);
                if (cStats.isDeathAnimationFinished())
                {
                    // Set the death state, but don't play it yet
                    // We will play it in the first frame, but only if no script set the skipAnim flag
                    signed char deathanim = cStats.getDeathAnimation();
                    if (deathanim == -1)
                        mDeathState = chooseRandomDeathState();
                    else
                        mDeathState = static_cast<CharacterState>(CharState_Death1 + deathanim);

                    mFloatToSurface = cStats.getHealth().getBase() != 0;
                }
                // else: nothing to do, will detect death in the next frame and start playing death animation
            }
        }
        else
        {
            /* Don't accumulate with non-actors. */
            mAnimation->setAccumulation(osg::Vec3f(0.f, 0.f, 0.f));

            mIdleState = CharState_Idle;
        }

        // Do not update animation status for dead actors
        if (mDeathState == CharState_None && (!cls.isActor() || !cls.getCreatureStats(mPtr).isDead()))
            refreshCurrentAnims(mIdleState, mMovementState, mJumpState, true);

        mAnimation->runAnimation(0.f);

        unpersistAnimationState();
    }

    CharacterController::~CharacterController()
    {
        detachAnimation();
    }

    void CharacterController::detachAnimation()
    {
        // invalidate() already detaches actors before their cell is destroyed.
        // A later destructor must not dereference that actor's old Ptr again.
        if (!mAnimation)
            return;
        // World cleanup can replace an actor's RefData before mechanics
        // destroys this controller. Cancelling a clip would rebuild its layers
        // and lazily recreate those cleared actor data. Only detach in that case.
        if (!mPtr.getRefData().getCustomData())
        {
            mAnimation->setTextKeyListener(nullptr);
            mAnimation = nullptr;
            return;
        }
        cancelBackstab(false);
        cancelDaggerThrowStance(false, false);
        cancelAdrenalineFinisher(false);
        cancelGroundFinisher();
        cancelBrutalCombo();
        cancelBrutalNpcAction();
        finalizeMeleeStroke(true);
        if (mAnimation)
        {
            persistAnimationState();
            mAnimation->setTextKeyListener(nullptr);
            mAnimation = nullptr;
        }
    }

    void CharacterController::handleTextKey(
        std::string_view groupname, SceneUtil::TextKeyMap::ConstIterator key, const SceneUtil::TextKeyMap& map)
    {
        if (!mAnimation)
            return;
        std::string_view evt = key->second;

        const bool ownKey = evt.starts_with(groupname) && evt.substr(groupname.size(), 2) == ": ";
        const auto action = ownKey ? evt.substr(groupname.size() + 2) : std::string_view{};
        const bool meleeHit = action == "chop hit" || action == "chopright hit" || action == "slash hit"
            || action == "slashright hit" || action == "thrust hit" || action == "neutral hit" || action == "hit";
        const bool fastHit = mBrutalFast == BrutalFast::Attack && action.starts_with("fast")
            && (action.ends_with(" hit") || action.ends_with(" hit left"));
        const bool checkWall = ((meleeHit && mReadyToHit) || fastHit) && groupname == mCurrentWeapon
            && mPtr == getPlayer() && Settings::game().mBrutalWallBounce && brutalDmFirstPerson()
            && isBrutalWallWeapon() && dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        const auto* swordKey = checkWall ? &key->second : nullptr;
        if (!swordKey)
            MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, key->second);

        if (evt.substr(0, 7) == "sound: ")
        {
            MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
            sndMgr->playSound3D(mPtr, ESM::RefId::stringRefId(evt.substr(7)), 1.0f, 1.0f);
            return;
        }

        auto& charClass = mPtr.getClass();
        if (evt.substr(0, 10) == "soundgen: ")
        {
            std::string_view soundgen = evt.substr(10);

            // The event can optionally contain volume and pitch modifiers
            float volume = 1.0f;
            float pitch = 1.0f;

            if (soundgen.find(' ') != std::string::npos)
            {
                std::vector<std::string_view> tokens;
                Misc::StringUtils::split(soundgen, tokens);
                soundgen = tokens[0];

                if (tokens.size() >= 2)
                {
                    volume = Misc::StringUtils::toNumeric<float>(tokens[1], volume);
                }

                if (tokens.size() >= 3)
                {
                    pitch = Misc::StringUtils::toNumeric<float>(tokens[2], pitch);
                }
            }

            if (soundgen == "left" || soundgen == "right")
            {
                if (mPtr != getPlayer())
                    if (auto* blood = MWRender::BrutalBlood::get())
                        blood->queueStep(mPtr, soundgen == "left");
                // The player's Dark Messiah steps follow the leg cycle, not the arms' clip.
                if (mPtr == getPlayer() && BrutalFootsteps::available())
                    return;
                if (BrutalFootsteps::play(mPtr, soundgen == "left", false, BrutalFootsteps::Gait::Walk))
                    return;
            }

            const ESM::RefId sound = charClass.getSoundIdFromSndGen(mPtr, soundgen);
            if (!sound.empty())
            {
                MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
                if (soundgen == "left" || soundgen == "right")
                {
                    if (!sndMgr->getSoundPlaying(mPtr, wolfRun))
                        sndMgr->playSound3D(
                            mPtr, sound, volume, pitch, MWSound::Type::Foot, MWSound::PlayMode::NoPlayerLocal);
                }
                else
                {
                    sndMgr->playSound3D(mPtr, sound, volume, pitch);
                }
            }
            return;
        }

        if (!ownKey)
            return;
        if (groupname == CharacterBrutal::sBowKick || groupname == CharacterBrutal::sCrossbowKick)
        {
            if (action == "hit")
                hitBrutalBowKick();
            return;
        }
        if (mBrutalNpcAction != BrutalNpcAction::None && groupname == mBrutalNpcActionGroup)
        {
            handleBrutalNpcActionKey(action);
            return;
        }
        if (groupname == CharacterBrutal::sGroundFinisher)
        {
            if (mGroundFinisher && action == "swing")
                playSwishSound();
            else if (action == "hit")
                hitGroundFinisher();
            else if (action == "return start")
                onGroundFinisherPullOut();
            return;
        }
        if (groupname == CharacterBrutal::sBackstabOut)
        {
            if (mBackstab.mPhase == BrutalBackstabPhase::Executing)
            {
                if (action == "stab1")
                    onBackstabStab(1);
                else if (action == "stab2")
                    onBackstabStab(2);
                else if (action == "release")
                    onBackstabRelease();
            }
            return;
        }
        if (groupname == CharacterBrutal::sImpaleSword)
        {
            if (mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::SwordImpale)
            {
                if (action == "impale")
                    onAdrenalineImpaleHit();
                else if (action == "kick start")
                    mAdrenalineFinisher.mKickStarted = true;
                else if (action == "kick hit")
                    onAdrenalineImpaleKickHit();
            }
            return;
        }
        if (groupname == CharacterBrutal::sDaggerThrow)
        {
            if (mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::DaggerThrow && action == "throw")
                onAdrenalineDaggerThrowRelease();
            return;
        }
        if (mPtr == getPlayer() && (groupname == "brutal_rush" || groupname == "brutal_fallattack"))
        {
            // first_basic.qct HitPow relative to the charged big slash (1.5), which matches a
            // full-strength Morrowind swing: rush event0 0.5 and event1 1.5; falling attack 2,
            // 1.5 with a shield.
            if (action == "swing" || action == "swing2")
            {
                playSwishSound();
                if (groupname == "brutal_rush" && action == "swing2" && !brutalPairedWeapon(mWeaponTypeId)
                    && canUseWeaponSweep(hasBrutalOffhandDagger() ? 1u : 0u))
                {
                    SweepStrokeParams params;
                    params.mGroup = "brutal_rush";
                    params.mAttackType = ESM::Weapon::AT_Slash;
                    params.mComboPush = CharacterBrutal::brutalComboPush(1.5f);
                    params.mWindowStart = mAnimation->getTextKeyTime("brutal_rush: swing2");
                    params.mOffhand = hasBrutalOffhandDagger();
                    params.mSecondStroke = true;
                    params.mSlashRight = true;
                    params.mRush = true;
                    params.mShieldRush = hasVisibleCarriedShield();
                    beginMeleeStroke(buildSweepStroke(params));
                }
            }
            else if (action == "hit" && groupname == "brutal_fallattack" && mBrutalFallQuick)
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == "brutal_fallattack")
                    mActiveStroke.mHitKeySeen = true;
                else
                    brutalFastHit("fast chop hit", nullptr);
            }
            else if (action == "hit" && groupname == "brutal_rush")
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == "brutal_rush")
                    mActiveStroke.mHitKeySeen = true;
                else
                    brutalComboHit(.5f / 1.5f, 0.f, false); // event0 "push 0": an ordinary hit reaction
            }
            else if (action == "hit2")
            {
                const bool canSweepHit2 = mBrutalCombo == BrutalCombo::Rush
                    && canUseWeaponSweep(hasBrutalOffhandDagger() ? 1u : 0u);
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == "brutal_rush"
                    && (mActiveStroke.mSecondStroke || !mActiveStroke.mHitKeySeen))
                {
                    mActiveStroke.mHitKeySeen = true;
                }
                else if (canSweepHit2)
                {
                    // Clip has no swing2 key (or Stroke 1 already expired its post-hit window):
                    // finalize Stroke 1 if still active and arm Stroke 2 with full rush flags (M1).
                    if (mActiveStroke.mActive && !mActiveStroke.mFinalized)
                        finalizeMeleeStroke(false);
                    SweepStrokeParams params;
                    params.mGroup = "brutal_rush";
                    params.mAttackType = ESM::Weapon::AT_Slash;
                    params.mComboPush = CharacterBrutal::brutalComboPush(1.5f);
                    params.mOffhand = hasBrutalOffhandDagger();
                    params.mSecondStroke = true;
                    params.mSlashRight = true;
                    params.mRush = true;
                    params.mShieldRush = hasVisibleCarriedShield();
                    params.mHitKeySeen = true;
                    beginMeleeStroke(buildSweepStroke(params));
                }
                else
                {
                    // The second dagger delivers the rush's second stroke when there is one.
                    auto& offhand = mPtr.getClass().getCreatureStats(mPtr).mBrutalOffhandStrike;
                    offhand = hasBrutalOffhandDagger();
                    brutalComboHit(1.f, CharacterBrutal::brutalComboPush(1.5f), false, true);
                    offhand = false;
                }
            }
            else if (action == "hit")
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == "brutal_fallattack")
                {
                    mActiveStroke.mHitKeySeen = true;
                }
                else
                {
                    const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
                    const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    const bool hasShield = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                        && updateCarriedLeftVisible(mWeaponTypeId);
                    brutalComboHit(hasShield ? 1.f : 2.f / 1.5f, CharacterBrutal::brutalComboPush(hasShield ? 15.f : 2.f), true);
                }
            }
            return;
        }
        if (action == "equip attach")
        {
            if (groupname == "shield")
                mAnimation->showCarriedLeft(true);
            else if (mUpperBodyState == UpperBodyState::Equipping)
                mAnimation->showWeapons(true);
        }
        else if (action == "unequip detach")
        {
            if (groupname == "shield")
                mAnimation->showCarriedLeft(false);
            else if (mUpperBodyState == UpperBodyState::Unequipping)
                mAnimation->showWeapons(false);
        }
        else if (mPtr == getPlayer() && action.starts_with("fast"))
        {
            if (mBrutalFast == BrutalFast::Attack && action.ends_with(" swing"))
                playSwishSound();
            else if (fastHit)
                brutalFastHit(action, swordKey);
        }
        else if (action.ends_with(" swing") && mReadyToHit && mPtr == getPlayer()
            && groupname == mCurrentWeapon && usesBrutalStrikeSet())
            playSwishSound();
        else if (meleeHit)
        {
            int attackType = -1;
            if (action == "hit")
            {
                if (groupname == "attack1" || groupname == "swimattack1")
                    attackType = ESM::Weapon::AT_Chop;
                else if (groupname == "attack2" || groupname == "swimattack2")
                    attackType = ESM::Weapon::AT_Slash;
                else if (groupname == "attack3" || groupname == "swimattack3")
                    attackType = ESM::Weapon::AT_Thrust;
            }
            else if (action == "chop hit" || action == "chopright hit")
                attackType = ESM::Weapon::AT_Chop;
            else if (action == "slash hit" || action == "slashright hit")
                attackType = ESM::Weapon::AT_Slash;
            else if (action == "thrust hit")
                attackType = ESM::Weapon::AT_Thrust;
            else if (action == "neutral hit")
                attackType = mAttackType == "slash" ? ESM::Weapon::AT_Slash
                    : mAttackType == "thrust"       ? ESM::Weapon::AT_Thrust
                                                    : ESM::Weapon::AT_Chop;
            // We want to avoid hit keys that come out of nowhere (e.g. in the follow animation)
            // and processing multiple hit keys for a single attack
            if (mReadyToHit)
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == groupname)
                {
                    mActiveStroke.mAttackType = attackType;
                    mActiveStroke.mHitKeySeen = true;
                    if (swordKey)
                    {
                        if (mActiveStroke.mPrimaryHitDone)
                            MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, *swordKey);
                        else
                            mActiveStroke.mHitTextKey = *swordKey;
                    }
                    const bool cancelled = mAttackStrength < 0.f || mBrutalStrokeInterrupted
                        || !mPtr.getClass().getCreatureStats(mPtr).mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
                    mReadyToHit = false;
                    mBrutalOffhandType = !cancelled && (hasBrutalOffhandDagger() || brutalStaffSecondStrike())
                        ? attackType
                        : -1;
                    mBrutalOffhandStrength = cancelled ? -1.f : mAttackStrength;
                }
                else
                {
                    if (!swordKey)
                        ++mBrutalAcceptedStrikes;
                    applyMeleeImpact(attackType, swordKey);
                    const bool cancelled = !mReadyToHit || mAttackStrength < 0.f || mBrutalStrokeInterrupted
                        || !mPtr.getClass().getCreatureStats(mPtr).mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
                    mBrutalWallBodyHit = !cancelled && !mAttackVictim.isEmpty();
                    mReadyToHit = false;
                    mBrutalOffhandType = !cancelled && (hasBrutalOffhandDagger() || brutalStaffSecondStrike())
                        ? attackType
                        : -1;
                    mBrutalOffhandStrength = cancelled ? -1.f : mAttackStrength;
                }
            }
        }
        else if (mBrutalOffhandType != -1 && (action == "chop swing2" || action == "slash swing2" || action == "thrust swing2" || action == "neutral swing2"))
        {
            playSwishSound();
            if ((hasBrutalOffhandDagger() || brutalStaffSecondStrike())
                && canUseWeaponSweep(hasBrutalOffhandDagger() ? 1u : 0u))
            {
                SweepStrokeParams params;
                params.mGroup = std::string(groupname);
                params.mAttackType = mBrutalOffhandType;
                params.mStrength = mBrutalOffhandStrength;
                params.mWindUp = mAttackWindUp;
                params.mWindowStart = mAnimation->getCurrentTime(groupname);
                params.mOffhand = hasBrutalOffhandDagger();
                params.mSecondStroke = true;
                beginMeleeStroke(buildSweepStroke(params));
            }
        }
        else if (action == "chop hit2" || action == "slash hit2" || action == "thrust hit2" || action == "neutral hit2")
        {
            // The left dagger's own strike in the same authored swing: a complete native
            // melee hit with its own target, damage, wear, enchantment and effects.
            if (mBrutalOffhandType != -1 && (hasBrutalOffhandDagger() || brutalStaffSecondStrike()))
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == groupname
                    && mActiveStroke.mSecondStroke)
                {
                    mActiveStroke.mHitKeySeen = true;
                }
                else
                {
                    auto& stats = charClass.getCreatureStats(mPtr);
                    const MWWorld::Ptr victim = mAttackVictim;
                    const osg::Vec3f hitPos = mAttackHitPos;
                    const bool success = mAttackSuccess;
                    const int part = mAttackContactPart;
                    const float strength = mAttackStrength;
                    stats.mBrutalOffhandStrike = hasBrutalOffhandDagger();
                    mAttackStrength = mBrutalOffhandStrength;
                    ++mBrutalAcceptedStrikes;
                    applyMeleeImpact(mBrutalOffhandType);
                    stats.mBrutalOffhandStrike = false;
                    const bool cancelled = mAttackStrength < 0.f || mBrutalStrokeInterrupted
                        || mUpperBodyState == UpperBodyState::None
                        || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
                    if (!cancelled)
                    {
                        mAttackVictim = victim;
                        mAttackHitPos = hitPos;
                        mAttackSuccess = success;
                        mAttackContactPart = part;
                        mAttackStrength = strength;
                    }
                }
            }
            mBrutalOffhandType = -1;
        }
        else if (isRandomAttackAnimation(groupname) && action == "start")
        {
            std::multimap<float, std::string>::const_iterator hitKey = key;

            // Not all animations have a hit key defined. If there is none, the hit happens with the start key.
            bool hasHitKey = false;
            while (hitKey != map.end())
            {
                if (hitKey->second.starts_with(groupname))
                {
                    std::string_view suffix = std::string_view(hitKey->second).substr(groupname.size());
                    if (suffix == ": hit")
                    {
                        hasHitKey = true;
                        break;
                    }
                    if (suffix == ": stop")
                        break;
                }
                ++hitKey;
            }
            if (!hasHitKey)
            {
                // State update doesn't expect the start key to be the hit key,
                // so we have to do this early. Disarm any sweep started by prepareHit()
                // so armed creatures without a hit key never double-hit (H3).
                prepareHit();
                finalizeMeleeStroke(true);
                resolveMeleeHit();
                const MWWorld::Ptr victim = mAttackVictim;
                const osg::Vec3f position = mAttackHitPos;

                if (groupname == "attack1" || groupname == "swimattack1")
                    charClass.hit(
                        mPtr, mAttackStrength, mAttackWindUp, ESM::Weapon::AT_Chop, victim, position, mAttackSuccess, mAttackContactPart);
                else if (groupname == "attack2" || groupname == "swimattack2")
                    charClass.hit(
                        mPtr, mAttackStrength, mAttackWindUp, ESM::Weapon::AT_Slash, victim, position, mAttackSuccess, mAttackContactPart);
                else if (groupname == "attack3" || groupname == "swimattack3")
                    charClass.hit(
                        mPtr, mAttackStrength, mAttackWindUp, ESM::Weapon::AT_Thrust, victim, position, mAttackSuccess, mAttackContactPart);
                mReadyToHit=false;
            }
        }
        else if (action == "shoot attach" || action == "shoot fast attach")
            mAnimation->attachArrow();
        else if (action == "shoot release" || action == "shoot fast release")
        {
            // See notes for melee release above
            if (mReadyToHit)
            {
                // An ally can still step into the lane during the release
                // animation, after the AI has let go of the attack button.
                if (ArcherTactics::supports(mWeaponTypeId) && ArcherTactics::enabled(mPtr))
                {
                    MWWorld::Ptr enemy;
                    const auto& shooterStats = charClass.getCreatureStats(mPtr);
                    const auto& ai = shooterStats.getAiSequence();
                    if (ai.getCombatTarget(enemy) && !enemy.isEmpty())
                    {
                        bool shotClear = true;
                        if (shooterStats.mBrutalBlindCombatActive)
                        {
                            // In blind combat, validate the actor's actual blind facing lane rather than
                            // querying the concealed target's live coordinates (M7): prevent point-blank
                            // wall shots (<= 55u) and friendly-fire into allies (<= 220u) without letting
                            // a far room wall cancel an otherwise clear blind shot.
                            const auto world = MWBase::Environment::get().getWorld();
                            const auto& pos = mPtr.getRefData().getPosition();
                            const float yaw = pos.rot[2];
                            const float pitch = pos.rot[0];
                            const float cosPitch = std::cos(pitch);
                            const osg::Vec3f dir(std::sin(yaw) * cosPitch, std::cos(yaw) * cosPitch, -std::sin(pitch));
                            const osg::Vec3f from = pos.asVec3() + osg::Z_AXIS * (world->getHalfExtents(mPtr).z() * 1.72f);
                            const std::array<MWWorld::ConstPtr, 2> ignore{ mPtr, enemy };
                            constexpr int solidMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP
                                | MWPhysics::Layers::DOOR | MWPhysics::Layers::DYNAMIC_WORLD;
                            const bool wallNear = world->getRayCasting()
                                ->castSphere(from, from + dir * 55.f, 2.f, solidMask, 0xff, ignore).mHit;
                            const bool actorInLane = world->getRayCasting()
                                ->castSphere(from, from + dir * 220.f, 2.f, MWPhysics::Layers::ACTOR, 0xff, ignore).mHit;
                            shotClear = !wallNear && !actorInLane;
                        }
                        else
                        {
                            const auto* plan = ai.getArcherTactics();
                            const auto offset = plan && plan->mTarget == enemy.getCellRef().getRefNum()
                                ? plan->mAimOffset : osg::Vec3f{};
                            shotClear = ArcherTactics::clearShot(
                                mPtr, enemy, mPtr.getRefData().getPosition().asVec3(), mAttackStrength, offset);
                        }
                        if (!shotClear)
                        {
                            if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow)
                                mBrutalBoltHeld = true;
                            else
                                mAnimation->detachArrow();
                            mReadyToHit = false;
                            return;
                        }
                    }
                }
                MWWorld::ConstPtr ammo;
                if (mPtr == getPlayer() && mWeaponTypeId == ESM::WeaponType::MarksmanBow && brutalDmFirstPerson())
                {
                    const auto& inv = charClass.getInventoryStore(mPtr);
                    const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
                    if (slot != inv.end())
                        ammo = *slot;
                }
                const int count = ammo.isEmpty() ? 0 : ammo.getCellRef().getCount();
                mAnimation->releaseArrow(mAttackStrength, mAttackWindUp);
                if (count > 0 && ammo.getCellRef().getCount() < count)
                    mBrutalBowRepeatUntil = CharacterBrutal::brutalSimulationTime() + 1.15;
                mReadyToHit = false;
            }
        }
        else if (action == "shoot follow attach")
            mAnimation->attachArrow();
        // Make sure this key is actually for the RangeType we are casting. The flame atronach has
        // the same animation for all range types, so there are 3 "release" keys on the same time, one for each range
        // type.
        else if (groupname == "spellcast" && action == mAttackType + " release")
        {
            if (mCanCast)
                MWBase::Environment::get().getWorld()->castSpell(mPtr, mCastingScriptedSpell);
            mCastingScriptedSpell = false;
            mCanCast = false;
        }
        else if (groupname == "containeropen" && action == "loot")
            MWBase::Environment::get().getWindowManager()->pushGuiMode(MWGui::GM_Container, mPtr);
    }

    void CharacterController::updatePtr(const MWWorld::Ptr& ptr)
    {
        mPtr = ptr;
    }

    void CharacterController::updateIdleStormState(bool inwater)
    {
        const auto world = MWBase::Environment::get().getWorld();
        const bool animPlaying = mAnimation->isPlaying("idlestorm");
        const bool inStorm = world->isInStorm();
        if ((!inStorm && !animPlaying) || !mAnimation->hasAnimation("idlestorm"))
        {
            mStormLoweringForWeapon = false;
            return;
        }

        const bool isWerewolf = mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf();
        const bool brutalFpStorm = mPtr == getPlayer() && !isWerewolf && brutalDmFirstPerson()
            && world->isFirstPerson() && mAnimation->getNode("Brutal Camera Pivot") != nullptr;

        if (!brutalFpStorm)
            mStormLoweringForWeapon = false;

        bool actionBusy = false;
        bool drawActive = false;
        if (brutalFpStorm)
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            drawActive = stats.getDrawState() != DrawState::Nothing;
            actionBusy = mBrutalSprinting || stats.mBrutalCarryingObject
                || stats.mBrutalSlidePhase != 0 || stats.inPairedAnimation()
                || stats.mBrutalClinchBlendOut > 0.f || mGroundFinisher
                || mBackstab.mPhase != BrutalBackstabPhase::None
                || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
                || isBrutalPlayerKicking() || isKnockedDown() || isKnockedOut()
                || isScriptedAnimPlaying();
        }

        if (mUpperBodyState != UpperBodyState::None || inwater || actionBusy)
        {
            if (animPlaying)
                mAnimation->disable("idlestorm");
            mStormLoweringForWeapon = false;
            return;
        }

        if (mStormLoweringForWeapon)
        {
            if (!animPlaying || !drawActive)
                mStormLoweringForWeapon = false;
            else
            {
                mAnimation->setLoopingEnabled("idlestorm", false);
                return;
            }
        }

        if (!drawActive && inStorm)
        {
            if (auto* baseNode = mPtr.getRefData().getBaseNode())
            {
                osg::Vec3f stormDirection = world->getStormDirection();
                osg::Vec3f characterDirection = baseNode->getAttitude() * osg::Vec3f(0, 1, 0);
                stormDirection.normalize();
                characterDirection.normalize();
                if (stormDirection * characterDirection < -0.5f)
                {
                    if (!animPlaying)
                    {
                        // On the Dark Messiah first-person rig, drive only the right arm so torso
                        // breathing, walk/run bobbing, and left-hand torches remain untouched.
                        const int mask = brutalFpStorm
                            ? MWRender::BlendMask_RightArm
                            : (MWRender::BlendMask_Torso | MWRender::BlendMask_RightArm);
                        playBlendedAnimation("idlestorm", Priority_Storm, mask, true, 1.0f, "start", "stop", 0.0f,
                            std::numeric_limits<uint32_t>::max(), true);
                    }
                    else
                    {
                        mAnimation->setLoopingEnabled("idlestorm", true);
                    }
                    return;
                }
            }
        }

        if (animPlaying)
        {
            if (brutalFpStorm)
            {
                const float loopStop = mAnimation->getTextKeyTime("idlestorm: loop stop");
                const float curTime = mAnimation->getCurrentTime("idlestorm");
                if (loopStop >= 0.f && curTime >= 0.f && curTime < loopStop)
                {
                    MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                    mAnimation->disable("idlestorm");
                    playBlendedAnimation("idlestorm", Priority_Storm, MWRender::BlendMask_RightArm, true, 1.0f,
                        "loop stop", "stop", 0.0f, 0, false);
                    return;
                }
            }
            mAnimation->setLoopingEnabled("idlestorm", false);
        }
    }

    bool CharacterController::updateCarriedLeftVisible(ESM::RefId weaptype) const
    {
        // Shields/torches shouldn't be visible during any operation involving two hands
        // There seems to be no text keys for this purpose, except maybe for "[un]equip start/stop",
        // but they are also present in weapon drawing animation.
        return mAnimation->updateCarriedLeftVisible(weaptype);
    }

    std::string CharacterController::getAttackAnimationType() const
    {
        if (mAttackType == "shoot" && mBrutalBowFastDraw
            && mAnimation->activeSourceHasTextKey(mCurrentWeapon + ": shoot start",
                mCurrentWeapon + ": shoot fast start"))
            return "shoot fast";
        // A different playback range keeps the logical attack type used
        // by contact resolution, damage and adrenaline rules.
        if (mNpcReverseSwing && (mAttackType == "chop" || mAttackType == "slash"))
            return mAttackType + "right";
        if (mBrutalNeutralAttack && mPtr == getPlayer())
            return "neutral";
        if (mAttackType == "slash" && mPtr == getPlayer()
            && mPtr.getClass().getCreatureStats(mPtr).mBrutalSlashRight)
            return "slashright";
        return mAttackType;
    }

    float CharacterController::getAIMeleeTimeToHit() const
    {
        if (!mAnimation || mCurrentWeapon.empty())
            return 0.f;
        float speed = 1.f;
        if (mWeaponTypeId == ESM::WeaponType::HandToHand)
        {
            if (!mPtr.getClass().isBipedal(mPtr))
                return 0.f;
        }
        else
        {
            if (mWeapon.isEmpty() || mWeapon.getType() != ESM::Weapon::sRecordId)
                return 0.f;
            const auto& weapon = mWeapon.get<ESM::Weapon>()->mBase->mData;
            if (getWeaponType(weapon.mType)->mWeaponClass != ESM::WeaponType::Melee)
                return 0.f;
            speed = weapon.mSpeed;
        }
        float seconds = 0.f;
        // Use the controller's actual set, including fallback groups for daggers
        // and maces. The data-record group need not be the one being played.
        for (const std::string_view kind : { "chop", "slash", "thrust" })
        {
            const std::string prefix = mCurrentWeapon + ": " + std::string(kind);
            const float start = mAnimation->getTextKeyTime(prefix + " start");
            const float hit = mAnimation->getTextKeyTime(prefix + " hit");
            if (start >= 0.f && hit > start)
                seconds = std::max(seconds, (hit - start) / std::max(.1f, speed));
        }
        return std::min(seconds, 1.f);
    }

    float CharacterController::calculateWindUp() const
    {
        if (!mAnimation || mCurrentWeapon.empty() || mWeaponTypeId == ESM::WeaponType::PickProbe
            || isRandomAttackAnimation(mCurrentWeapon))
            return -1.f;

        const std::string attackAnimation = getAttackAnimationType();
        float minAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " min attack");
        float maxAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " max attack");
        if (minAttackTime == -1.f || minAttackTime >= maxAttackTime)
            return -1.f;

        return std::clamp(
            (mAnimation->getCurrentTime(mCurrentWeapon) - minAttackTime) / (maxAttackTime - minAttackTime), 0.f, 1.f);
    }

    void CharacterController::prepareHit()
    {
        if (mReadyToHit)
            return;

        mBrutalStrokeInterrupted = false;

        ++mBrutalWallSwing;
        mBrutalWallBodyHit = false;
        mBrutalOffhandType = -1;
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();
        mAttackStrength = calculateWindUp();
        mAttackWindUp = mAttackStrength;
        if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow && ArcherTactics::enabled(mPtr))
            mAttackStrength = 1.f;
        else if (mAttackStrength == -1.f)
            mAttackStrength = std::min(1.f, 0.1f + Misc::Rng::rollClosedProbability(prng));
        // A ready adrenaline slide finisher needs one click, rather than a
        // charged hold inside the short glide. Keep the authored windup/release
        // and actual hit key; the existing native token still authenticates and
        // spends the charge only through the ordinary melee receipt.
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (mPtr == getPlayer() && stats.mBrutalSlideAttack && !stats.mPowerStrike.token.empty()
            && stats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon)
            mAttackStrength = 1.f;
        ESM::WeaponType::Class weapclass = getWeaponType(mWeaponTypeId)->mWeaponClass;
        if (mPtr == getPlayer() && weapclass == ESM::WeaponType::Melee && !mWeapon.isEmpty()
            && !stats.mPowerStrike.token.empty() && stats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon
            && !stats.mBrutalFastStrike && !stats.mBrutalOffhandStrike
            && mAttackStrength >= stats.mPowerStrike.minimumStrength
            && stats.mBrutalPowerCounter.token != stats.mPowerStrike.token)
            tryBeginInFlightAdrenalineCounter();
        if (weapclass != ESM::WeaponType::Ranged)
        {
            if (!Settings::game().mBrutalMeleeGeometry && weapclass != ESM::WeaponType::Thrown)
            {
                mAttackContactPart = -1;
                mAttackSuccess = mPtr.getClass().evaluateHit(mPtr, mAttackVictim, mAttackHitPos, &mAttackContactPart);
                if (!mAttackSuccess && !(mPtr == getPlayer() && Settings::game().mBrutalEnabled
                        && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat))
                    mAttackStrength = 0.f;
            }
            else if (weapclass == ESM::WeaponType::Melee && canUseWeaponSweep())
            {
                ActiveMeleeStroke stroke;
                stroke.mActive = true;
                stroke.mUseSweep = true;
                stroke.mGroup = mCurrentWeapon;
                stroke.mAttackType = mAttackType == "slash" ? ESM::Weapon::AT_Slash
                    : mAttackType == "thrust"               ? ESM::Weapon::AT_Thrust
                                                            : ESM::Weapon::AT_Chop;
                stroke.mStrength = mAttackStrength;
                stroke.mWindUp = mAttackWindUp;
                stroke.mSlashRight = stats.mBrutalSlashRight;
                stroke.mSlideAttack = stats.mBrutalSlideAttack;
                stroke.mMount = 0u;
                stroke.mWeapon = mWeapon.isEmpty() ? MWWorld::SafePtr() : MWWorld::SafePtr(mWeapon);
                if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                    stroke.mWeaponType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
                else
                    stroke.mWeaponType = ESM::RefId();
                const std::string animPrefix = getAttackAnimationType();
                // Do NOT compare against getCurrentTime() here: prepareHit() runs while the outgoing
                // charged hold-loop clip is still playing at a much higher timeline timestamp!
                const float swingTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + animPrefix + " swing");
                const float maxTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + animPrefix + " max attack");
                const float hitTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + animPrefix + " hit");
                if (swingTime >= 0.f && (hitTime < 0.f || swingTime <= hitTime))
                    stroke.mWindowStart = swingTime;
                else if (maxTime >= 0.f && (hitTime < 0.f || maxTime <= hitTime))
                {
                    // During an adrenaline clash slow-mo, wait until the blade leaves the raised
                    // max-attack hold and actually enters the downswing arc before checking contacts.
                    stroke.mWindowStart = (mPtr == getPlayer() && hitTime > maxTime + 0.05f
                                              && stats.mBrutalAdrenalineClashId != 0)
                        ? (maxTime + std::clamp((hitTime - maxTime) * 0.55f, 0.04f, 0.10f))
                        : maxTime;
                }
                else
                    stroke.mWindowStart = -1.f;
                beginMeleeStroke(std::move(stroke));
            }
            // A partial release can precede the downswing by half a second.
            // Only defer the sound if the selected clip has its own cue.
            if (mPtr != getPlayer() || !usesBrutalStrikeSet() || !brutalActiveKey(getAttackAnimationType() + " swing"))
                playSwishSound();
        }

        mReadyToHit = true;
    }

    bool CharacterController::updateWeaponState()
    {
        if (mPtr == getPlayer()
            && updateBrutalWeaponWipe(
                static_cast<int>(MWBase::Environment::get().getWorld()->getPlayer().takeWeaponWipeRequest())))
            return false;

        auto& inputStats = mPtr.getClass().getCreatureStats(mPtr);
        if (mPtr == getPlayer())
        {
            // Read the controls rather than our masked attack state: cancellation
            // must survive both a held button and a controller/settings refresh.
            const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(mPtr);
            const bool heldUse = controls ? controls->mUse != AttackType::NoAttack : inputStats.getAttackingOrSpell();
            if (!heldUse)
                mBrutalAttackCancelled = false;
            const bool freshBlock = inputStats.mBrutalBlockRequested && !mBrutalCancelBlockHeld;
            mBrutalCancelBlockHeld = inputStats.mBrutalBlockRequested;
            const bool canCancelRanged = (mWeaponTypeId == ESM::WeaponType::MarksmanBow
                    && mUpperBodyState <= UpperBodyState::AttackEnd)
                || ((mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow || mWeaponTypeId == ESM::WeaponType::MarksmanThrown)
                    && mUpperBodyState <= UpperBodyState::AttackWindUp);
            if (freshBlock && Settings::game().mBrutalEnabled && canCancelRanged
                && inputStats.getDrawState() == DrawState::Weapon && !inputStats.isDead() && !inputStats.isParalyzed()
                && mUpperBodyState >= UpperBodyState::WeaponEquipped && !mCastingScriptedSpell
                && (mUpperBodyState > UpperBodyState::WeaponEquipped || inputStats.getAttackingOrSpell())
                && !mGroundFinisher && mBackstab.mPhase == BrutalBackstabPhase::None
                && mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::None
                && mBrutalCombo == BrutalCombo::None && !isScriptedAnimPlaying())
            {
                cancelBrutalAttackForBlock();
                mAnimation->setPitchFactor(0.f);
                mAnimation->setAccurateAiming(false);
                return false;
            }
        }
        // The normal guard-attack keeps the input's age. A cancelled attack is
        // masked until Use is released, so it cannot charge again under the guard.
        const bool use = getAttackingOrSpell();
        const bool freshPress = use && !mBrutalUseButton;
        const float previousUseHeld = mBrutalUseHeld;
        mBrutalUseHeld = use && mBrutalUseButton
            ? mBrutalUseHeld + MWBase::Environment::get().getFrameDuration() : 0.f;
        mBrutalUseButton = use;
        if (!mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockRequested)
            mBrutalGuardCharge = false;
        normalizeBrutalDualDaggers();
        if (updateGroundFinisher())
            return false;
        if (updateAdrenalineFinisher(MWBase::Environment::get().getFrameDuration()))
            return false;
        if (updateBackstab())
            return false;
        if (updateDaggerThrowStance(MWBase::Environment::get().getFrameDuration()))
            return false;
        // Count the continuation allowance in simulation time; pauses cannot
        // consume it. Guard, scripted actions and a changed set discard it.
        if (mBrutalFastGrace > 0.f)
        {
            mBrutalFastGrace = std::max(0.f,
                mBrutalFastGrace - MWBase::Environment::get().getFrameDuration());
            if (mBrutalFastGrace == 0.f)
                mBrutalFastResumeIndex = 0;
        }
        if (mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockRequested || isScriptedAnimPlaying()
            || mAnimation->isPlaying("brutal_kick1h") || mAnimation->isPlaying("brutal_kick1h_low"))
            resetBrutalFastContinuation();
        bool sliding = mPtr == getPlayer()
            && mPtr.getClass().getCreatureStats(mPtr).mBrutalSlidePhase != 0;
        if (sliding && mPtr.getClass().hasInventoryStore(mPtr))
        {
            ESM::RefId currentType;
            auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
            auto current = getActiveWeapon(mPtr, &currentType);
            if (inputStats.getDrawState() == DrawState::Spell)
                current = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            const MWWorld::Ptr currentWeapon = current == inventory.end() ? MWWorld::Ptr() : *current;
            // A hotkey can change the equipped item before the controller's
            // weapon cache. End the old slide before Lua can assign its foot
            // contact to a new blade whose animation has not been installed.
            if (currentType != mWeaponTypeId || currentWeapon != mWeapon)
            {
                cancelAttackForKick();
                cancelBrutalSlide();
                sliding = false;
            }
        }
        if (sliding && !CharacterBrutal::isBrutalOneHanded(mWeaponTypeId))
            return false;
        // If the current animation is scripted, we can't do anything here.
        if (isScriptedAnimPlaying())
        {
            mBrutalBowRepeatUntil = -1.;
            mBrutalBowRepeatQueued = false;
            return false;
        }

        if ((sliding || mPtr.getClass().getCreatureStats(mPtr).mBrutalSlideAttack) && !getAttackingOrSpell())
            mBrutalComboRelease = false;

        // Dark Messiah combos replace the swing that starts while sprinting or airborne.
        if (!sliding && !mPtr.getClass().getCreatureStats(mPtr).mBrutalSlideAttack && updateBrutalCombo(freshPress))
            return false;

        const auto world = MWBase::Environment::get().getWorld();
        auto& prng = world->getPrng();
        MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();

        const MWWorld::Class& cls = mPtr.getClass();
        CreatureStats& stats = cls.getCreatureStats(mPtr);
        ESM::RefId weaponTypeId;
        if (stats.getDrawState() == DrawState::Weapon)
            weaponTypeId = ESM::WeaponType::HandToHand;
        else if (stats.getDrawState() == DrawState::Spell)
            weaponTypeId = ESM::WeaponType::Spell;

        const bool isWerewolf = cls.isNpc() && cls.getNpcStats(mPtr).isWerewolf();

        const ESM::RefId* downSoundId = nullptr;
        bool weaponChanged = false;
        bool ammunition = true;
        float weapSpeed = 1.f;
        if (cls.hasInventoryStore(mPtr))
        {
            MWWorld::InventoryStore& inv = cls.getInventoryStore(mPtr);
            MWWorld::ContainerStoreIterator weapon = getActiveWeapon(mPtr, &weaponTypeId);
            if (stats.getDrawState() == DrawState::Spell)
                weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);

            MWWorld::Ptr newWeapon;
            if (weapon != inv.end())
            {
                newWeapon = *weapon;
                if (isWeaponOrToolType(mWeaponTypeId))
                    downSoundId = &newWeapon.getClass().getDownSoundId(newWeapon);
            }
            // weapon->HtH switch: weapon is empty already, so we need to take sound from previous weapon
            else if (!mWeapon.isEmpty() && weaponTypeId == ESM::WeaponType::HandToHand
                && mWeaponTypeId != ESM::WeaponType::Spell)
                downSoundId = &mWeapon.getClass().getDownSoundId(mWeapon);

            if (mWeapon != newWeapon)
            {
                mWeapon = newWeapon;
                weaponChanged = true;
                resetBrutalFastContinuation();
                finalizeMeleeStroke(true);
            }
            if (mActiveStroke.mActive && mActiveStroke.mOffhand)
            {
                const auto leftSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                const MWWorld::Ptr leftWeapon
                    = (leftSlot != inv.end() && leftSlot->getType() == ESM::Weapon::sRecordId) ? *leftSlot
                                                                                               : MWWorld::Ptr();
                if (leftWeapon != mActiveStroke.mWeapon.ptrOrEmpty())
                    finalizeMeleeStroke(true);
            }

            if (stats.getDrawState() == DrawState::Weapon && !mWeapon.isEmpty()
                && mWeapon.getType() == ESM::Weapon::sRecordId)
            {
                weapSpeed = mWeapon.get<ESM::Weapon>()->mBase->mData.mSpeed;
                MWWorld::ConstContainerStoreIterator ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
                const ESM::RefId ammotype = getWeaponType(mWeapon.get<ESM::Weapon>()->mBase->mData.mType)->mAmmoType;
                if (!ammotype.empty())
                    ammunition = ammo != inv.end() && ammo->get<ESM::Weapon>()->mBase->mData.mType == ammotype;
                // Cancel attack if we no longer have ammunition
                if (!ammunition)
                    setAttackingOrSpell(false);
            }

            MWWorld::ConstContainerStoreIterator torch = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (torch != inv.end() && torch->getType() == ESM::Light::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId))
            {
                if (mAnimation->isPlaying("shield"))
                    mAnimation->disable("shield");

                playBlendedAnimation("torch", Priority_Torch, MWRender::BlendMask_LeftArm, false, 1.0f, "start", "stop",
                    0.0f, std::numeric_limits<uint32_t>::max(), true);
            }
            else if (mAnimation->isPlaying("torch"))
            {
                mAnimation->disable("torch");
            }
        }

        MWRender::Animation::AnimPriority priorityWeapon(Priority_Default);
        if (cls.isBipedal(mPtr))
        {
            // For bipeds, blend weapon animations with lower body animations with higher priority
            // For non-bipeds, movement takes priority
            priorityWeapon = Priority_Weapon;
            priorityWeapon[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        }
        // Keep a slide-origin sword swing on the arms even if the slide naturally
        // enters OUT or finishes before a long-held windup is released.
        // Imported sections carry their own source clocks, including the original
        // attack-rate multiplier where applicable. Morrowind's weapon speed must
        // not multiply them again or compress the independent item/arm fades.
        if (!sliding && brutalChargedAvailable())
            weapSpeed = 1.f;
        const int attackMask = sliding || stats.mBrutalSlideAttack
            ? MWRender::BlendMask_LeftArm | MWRender::BlendMask_RightArm : MWRender::BlendMask_All;

        bool forcestateupdate = false;

        // We should not play equipping animation and sound during weapon->weapon transition
        const bool isStillWeapon = isWeaponOrToolType(mWeaponTypeId) && isWeaponOrToolType(weaponTypeId);

        // The DM draw starts by lowering the empty left hand. Attaching a shield
        // to the outgoing pose (e.g. after throwing a prop) flashes it in view.
        const auto drawingHiddenShield = [&](std::string_view group) {
            if (group != "weapononehand" || mPtr != getPlayer() || !world->isFirstPerson()
                || !brutalDmFirstPerson() || mAnimation->getCarriedLeftShown())
                return false;
            const auto& inv = cls.getInventoryStore(mPtr);
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            return left != inv.end() && left->getType() == ESM::Armor::sRecordId;
        };

        // If the current weapon type was changed in the middle of attack (e.g. by Equip console command or when bound
        // spell expires), we should force actor to the "weapon equipped" state, interrupt attack and update animations.
        // Morrowind does this at the end of the attack (see #4646 and PR 1972).
        // If we decide to cope with the resulting problems, the thrown weapon->H2H case below should be extended.
        if (isStillWeapon && mWeaponTypeId != weaponTypeId && mUpperBodyState > UpperBodyState::WeaponEquipped)
        {
            stats.mBrutalPowerCounter = {};
            finalizeMeleeStroke(true);
            forcestateupdate = true;
            if (!mCurrentWeapon.empty())
                mAnimation->disable(mCurrentWeapon);
            mUpperBodyState = UpperBodyState::WeaponEquipped;
            mReadyToHit = false;
            stats.mBrutalSlashRight = false;
            stats.mBrutalSlideAttack = false;
            setAttackingOrSpell(false);
            mAnimation->showWeapons(true);
        }

        if (!isKnockedOut() && !isKnockedDown() && !isRecovery())
        {
            if (mPtr == getPlayer() && stats.mBrutalCarryingObject && weaponTypeId == ESM::RefId{} && weaponTypeId != mWeaponTypeId)
            {
                stats.mBrutalPowerCounter = {};
                finalizeMeleeStroke(true);
                if (!mCurrentWeapon.empty())
                    mAnimation->disable(mCurrentWeapon);
                mAnimation->disable("shield");
                mAnimation->disable("torch");
                mAnimation->detachArrow();
                mAnimation->showWeapons(false);
                mAnimation->showCarriedLeft(false);
                mDeferringCarriedLeft = false;
                mUpperBodyState = UpperBodyState::None;
                mReadyToHit = false;
                stats.mBrutalSlashRight = false;
                stats.mBrutalSlideAttack = false;
                mBrutalBlock = BrutalBlock::None;
                stats.mBrutalBlockRequested = stats.mBrutalBlockRaised = stats.mBrutalParry = false;
                mWeaponTypeId = weaponTypeId;
                mCurrentWeapon.clear();
            }
            std::string weapgroup;
            // When drawing a weapon or spell out of first-person storm cover, lower the
            // shielding arm briskly back to idle before entering unequip/equip so there
            // is no abrupt snap from the raised brow pose into the sheath/draw frame.
            if (mUpperBodyState == UpperBodyState::None && mWeaponTypeId.empty() && !weaponTypeId.empty()
                && !isStillWeapon && mPtr == getPlayer() && !isWerewolf && brutalDmFirstPerson()
                && world->isFirstPerson() && mAnimation->getNode("Brutal Camera Pivot") != nullptr
                && mAnimation->isPlaying("idlestorm"))
            {
                const float loopStop = mAnimation->getTextKeyTime("idlestorm: loop stop");
                if (loopStop >= 0.f)
                {
                    if (!mStormLoweringForWeapon)
                    {
                        const float curTime = mAnimation->getCurrentTime("idlestorm");
                        if (curTime >= loopStop)
                        {
                            mAnimation->setLoopingEnabled("idlestorm", false);
                            mAnimation->adjustSpeedMult("idlestorm", 2.2f);
                        }
                        else
                        {
                            MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                            mAnimation->disable("idlestorm");
                            playBlendedAnimation("idlestorm", Priority_Storm, MWRender::BlendMask_RightArm,
                                true, 2.2f, "loop stop", "stop", 0.0f, 0, false);
                        }
                        mStormLoweringForWeapon = true;
                    }
                    return false;
                }
            }
            mStormLoweringForWeapon = false;

            if (((!isWerewolf && cls.isBipedal(mPtr)) || mWeaponTypeId != ESM::WeaponType::Spell)
                && weaponTypeId != mWeaponTypeId && mUpperBodyState <= UpperBodyState::AttackWindUp
                && mUpperBodyState != UpperBodyState::Unequipping && !isStillWeapon)
            {
                // We can not play un-equip animation if weapon changed since last update
                if (!weaponChanged)
                {
                    // Note: we do not disable the weapon unequipping animation automatically to avoid body desync
                    weapgroup = getWeaponAnimation(mWeaponTypeId);
                    int unequipMask = MWRender::BlendMask_All;
                    mDeferringCarriedLeft = false;
                    mUpperBodyState = UpperBodyState::Unequipping;
                    mReadyToHit = false;
                    stats.mBrutalSlashRight = false;
                    stats.mBrutalSlideAttack = false;
                    bool useShieldAnims = mAnimation->useShieldAnimations();
                    if (useShieldAnims && mWeaponTypeId != ESM::WeaponType::HandToHand
                        && mWeaponTypeId != ESM::WeaponType::Spell
                        && !(mWeaponTypeId.empty() && weaponTypeId == ESM::WeaponType::Spell))
                    {
                        unequipMask = unequipMask & ~MWRender::BlendMask_LeftArm;
                        mAnimation->disable("shield");
                        playBlendedAnimation("shield", Priority_Block, MWRender::BlendMask_LeftArm, true, 1.0f,
                            "unequip start", "unequip stop", 0.0f, 0);
                    }
                    else if (mWeaponTypeId == ESM::WeaponType::HandToHand)
                        mAnimation->showCarriedLeft(false);

                    mAnimation->disable(weapgroup);
                    playBlendedAnimation(
                        weapgroup, priorityWeapon, unequipMask, false, 1.0f, "unequip start", "unequip stop", 0.0f, 0);

                    mAnimation->detachArrow();

                    // If we do not have the "unequip detach" key, hide weapon manually.
                    if (mAnimation->getTextKeyTime(weapgroup + ": unequip detach") < 0)
                    {
                        mAnimation->showWeapons(false);
                        if (!useShieldAnims && !updateCarriedLeftVisible(weaponTypeId))
                            mAnimation->showCarriedLeft(false);
                    }
                }

                if (downSoundId && !downSoundId->empty())
                {
                    sndMgr->playSound3D(mPtr, *downSoundId, 1.0f, 1.0f);
                }
            }

            float complete;
            bool animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete);
            if (mUpperBodyState == UpperBodyState::Unequipping && animPlaying && complete < 1.0f
                && mAnimation->getCarriedLeftShown() && !mAnimation->useShieldAnimations()
                && !updateCarriedLeftVisible(weaponTypeId))
            {
                const float unequipStart = mAnimation->getTextKeyTime(mCurrentWeapon + ": unequip start");
                const float unequipStop = mAnimation->getTextKeyTime(mCurrentWeapon + ": unequip stop");
                const float unequipDetach = mAnimation->getTextKeyTime(mCurrentWeapon + ": unequip detach");
                const float span = unequipStop - unequipStart;
                float hideTime = unequipDetach;
                if (mPtr == getPlayer() && brutalDmFirstPerson() && span > 0.f)
                {
                    // Dark Messiah first-person unequip clips append a 0.2s return-to-unarmed
                    // tail after the hands tuck off-screen. If unequip detach fires early while
                    // the shield/offhand is still lowering in view, defer hiding carried-left
                    // until the tucked bottom so it lowers cleanly with the arm and never
                    // reappears as the empty hands rise back up.
                    const float tuckTime = std::max(unequipStart + span * 0.5f, unequipStop - 0.2f);
                    if (hideTime < unequipStart || hideTime < tuckTime)
                        hideTime = tuckTime;
                }
                if (hideTime >= 0.f && mAnimation->getCurrentTime(mCurrentWeapon) >= hideTime)
                    mAnimation->showCarriedLeft(false);
            }
            if (!animPlaying || complete >= 1.0f)
            {
                // Weapon is changed, no current animation (e.g. unequipping or attack).
                // Start equipping animation now.
                if (weaponTypeId != mWeaponTypeId && mUpperBodyState <= UpperBodyState::WeaponEquipped)
                {
                    forcestateupdate = true;
                    weapgroup = getWeaponAnimation(weaponTypeId);
                    const bool useShieldAnims = mAnimation->useShieldAnimations();
                    const bool deferCarriedLeft = !useShieldAnims && !isStillWeapon && drawingHiddenShield(weapgroup);
                    mDeferringCarriedLeft = deferCarriedLeft;
                    if (!useShieldAnims && !deferCarriedLeft)
                        mAnimation->showCarriedLeft(updateCarriedLeftVisible(weaponTypeId));

                    // Note: controllers for ranged weapon should use time for beginning of animation to play shooting
                    // properly, for other weapons they should use absolute time. Some mods rely on this behaviour (to
                    // rotate throwing projectiles, for example)
                    ESM::WeaponType::Class weaponClass = getWeaponType(weaponTypeId)->mWeaponClass;
                    bool useRelativeDuration = weaponClass == ESM::WeaponType::Ranged;
                    mAnimation->setWeaponGroup(weapgroup, useRelativeDuration);

                    // A weapon can be replaced while its draw is still in progress.
                    // Retire that completed track before overwriting its name, or
                    // its final frame overrides every following idle and grip.
                    if (animPlaying)
                        mAnimation->disable(mCurrentWeapon);
                    if (!isStillWeapon)
                    {
                        if (!weaponTypeId.empty())
                        {
                            mAnimation->showWeapons(false);
                            int equipMask = MWRender::BlendMask_All;
                            mUpperBodyState = UpperBodyState::Equipping;
                            mResetIdleOnAttackEnd = true;
                            if (useShieldAnims && weaponTypeId != ESM::WeaponType::Spell)
                            {
                                equipMask = equipMask & ~MWRender::BlendMask_LeftArm;
                                mAnimation->disable("shield");
                                playBlendedAnimation("shield", Priority_Block, MWRender::BlendMask_LeftArm, true, 1.0f,
                                    "equip start", "equip stop", 0.0f, 0);
                            }

                            if (weaponTypeId != ESM::WeaponType::Spell || cls.isBipedal(mPtr))
                            {
                                playBlendedAnimation(weapgroup, priorityWeapon, equipMask, false, 1.0f, "equip start",
                                    "equip stop", 0.0f, 0);
                            }

                            // If we do not have the "equip attach" key, show weapon manually.
                            if (weaponTypeId != ESM::WeaponType::Spell
                                && mAnimation->getTextKeyTime(weapgroup + ": equip attach") < 0)
                            {
                                mAnimation->showWeapons(true);
                            }

                            if (!mWeapon.isEmpty() && mWeaponTypeId != ESM::WeaponType::HandToHand
                                && isWeaponOrToolType(weaponTypeId))
                            {
                                const ESM::RefId& upSoundId = mWeapon.getClass().getUpSoundId(mWeapon);
                                if (!upSoundId.empty())
                                    sndMgr->playSound3D(mPtr, upSoundId, 1.0f, 1.0f);
                            }
                        }
                    }

                    if (isWerewolf && !weaponTypeId.empty())
                    {
                        const MWWorld::ESMStore& store = world->getStore();
                        const ESM::Sound* sound = store.get<ESM::Sound>().searchRandom("WolfEquip", prng);
                        if (sound)
                        {
                            sndMgr->playSound3D(mPtr, sound->mId, 1.0f, 1.0f);
                        }
                    }

                    mWeaponTypeId = weaponTypeId;
                    mCurrentWeapon = weapgroup;
                }

                // Make sure that we disabled unequipping animation
                if (mUpperBodyState == UpperBodyState::Unequipping)
                {
                    resetCurrentWeaponState();
                    mWeaponTypeId = {};
                }
            }
        }

        brutalBounce();
        // The visible parry recovery can continue after Source accepts the
        // next attack. Dagger left-idle has its own later readiness marker.
        if (mBrutalBlock == BrutalBlock::Lowering && getAttackingOrSpell()
            && mAnimation->activeSourceHasTextKey("brutal_block: start", "brutal_block: attack ready")
            && mAnimation->getCurrentTime("brutal_block")
                >= mAnimation->getTextKeyTime("brutal_block: attack ready"))
        {
            for (int i = 1; i <= 3; ++i)
                mAnimation->disable("brutal_blockhit" + std::to_string(i));
            mAnimation->disable("brutal_block");
            mBrutalBlock = BrutalBlock::None;
        }
        if (brutalChargedAvailable())
            brutalGuardAttack();
        // Dark Messiah attacks straight out of the sword parry (Parry_Idle + attack); the
        // held guard rises again once the swing is over.
        else if (getAttackingOrSpell() && mBrutalBlock != BrutalBlock::None && stats.mBrutalParry
            && mUpperBodyState == UpperBodyState::WeaponEquipped)
        {
            for (int i = 1; i <= 3; ++i)
                mAnimation->disable("brutal_blockhit" + std::to_string(i));
            mAnimation->disable("brutal_block");
            mBrutalBlock = BrutalBlock::None;
            stats.mBrutalBlockRaised = stats.mBrutalParry = false;
            stats.mBrutalBlockLoweredAt = CharacterBrutal::brutalSimulationTime();
        }

        float complete = 0.f;
        bool animPlaying = false;
        ESM::WeaponType::Class weapclass = getWeaponType(mWeaponTypeId)->mWeaponClass;
        const bool canRepeatBow = mPtr == getPlayer() && mWeaponTypeId == ESM::WeaponType::MarksmanBow
            && weaponTypeId == mWeaponTypeId && ammunition && brutalDmFirstPerson();
        const double bowTime = canRepeatBow ? CharacterBrutal::brutalSimulationTime() : 0.;
        if (!canRepeatBow || weaponChanged || (mBrutalBowRepeatUntil >= 0. && bowTime > mBrutalBowRepeatUntil))
        {
            mBrutalBowRepeatUntil = -1.;
            mBrutalBowRepeatQueued = false;
        }
        const bool repeatBow = canRepeatBow && mBrutalBowRepeatUntil >= bowTime;
        if (canRepeatBow && freshPress && (mUpperBodyState == UpperBodyState::AttackRelease
                                             || mUpperBodyState == UpperBodyState::AttackEnd))
            mBrutalBowRepeatQueued = true;
        const bool bufferedBow = repeatBow && mBrutalBowRepeatQueued;
        if (getAttackingOrSpell() || bufferedBow)
        {
            mResetIdleOnAttackEnd = true;
            if (mUpperBodyState == UpperBodyState::WeaponEquipped && !mBrutalGuardPress
                && (mHitState == CharState_None || mHitState == CharState_Block) && !isBrutalShieldBlocking()
                // A sword must not advance and emit hit keys beneath the scripted kick pose.
                && !(mPtr == getPlayer()
                    && (mAnimation->isPlaying("brutal_kick") || mAnimation->isPlaying("brutal_kick1h")
                        || mAnimation->isPlaying("brutal_kick1h_low"))))
            {
                // A reservation can span several interrupted swings. A counter cannot.
                if (mPtr == getPlayer())
                    stats.mBrutalPowerCounter = {};
                mAttackStrength = mAttackWindUp = -1.f;
                mReadyToHit = mBrutalBoltHeld = false;
                mBrutalChargedHold = mBrutalGuardCharge = false;
                stats.mBrutalSlashRight = false;
                stats.mBrutalSlideAttack = false;
                mBrutalBowFastDraw = repeatBow;
                mBrutalBowRepeatUntil = -1.;
                mBrutalBowRepeatQueued = false;

                // Randomize attacks for non-bipedal creatures
                if (!cls.isBipedal(mPtr)
                    && (!mAnimation->hasAnimation(mCurrentWeapon) || isRandomAttackAnimation(mCurrentWeapon)))
                {
                    mCurrentWeapon = chooseRandomAttackAnimation();
                }

                if (mWeaponTypeId == ESM::WeaponType::Spell)
                {
                    // Unset casting flag, otherwise pressing the mouse button down would
                    // continue casting every frame if there is no animation
                    setAttackingOrSpell(false);
                    if (mPtr == getPlayer())
                    {
                        // For the player, set the spell we want to cast
                        // This has to be done at the start of the casting animation,
                        // *not* when selecting a spell in the GUI (otherwise you could change the spell mid-animation)
                        const ESM::RefId& selectedSpell
                            = MWBase::Environment::get().getWindowManager()->getSelectedSpell();
                        stats.getSpells().setSelectedSpell(selectedSpell);
                    }
                    ESM::RefId spellid = stats.getSpells().getSelectedSpell();
                    bool isMagicItem = false;

                    // Play hand VFX and allow castSpell use (assuming an animation is going to be played) if
                    // spellcasting is successful. Scripted spellcasting bypasses restrictions.
                    MWWorld::SpellCastState spellCastResult = MWWorld::SpellCastState::Success;
                    if (!mCastingScriptedSpell)
                        spellCastResult = world->startSpellCast(mPtr);
                    mCanCast = spellCastResult == MWWorld::SpellCastState::Success;

                    if (spellid.empty())
                    {
                        const MWWorld::ContainerStore& inv = cls.getContainerStore(mPtr);
                        if (inv.getSelectedEnchantItem() != inv.end())
                        {
                            const MWWorld::ConstPtr& enchantItem = *inv.getSelectedEnchantItem();
                            spellid = enchantItem.getClass().getEnchantment(enchantItem);
                            isMagicItem = true;
                        }
                    }

                    if (isMagicItem && !Settings::game().mUseMagicItemAnimations)
                    {
                        world->breakInvisibility(mPtr);
                        // Enchanted items by default do not use casting animations
                        world->castSpell(mPtr);
                        // Spellcasting animation needs to "play" for at least one frame to reset the aiming factor
                        animPlaying = true;
                        mUpperBodyState = UpperBodyState::Casting;
                        // But idle should not be reset
                        mResetIdleOnAttackEnd = false;
                    }
                    // Play the spellcasting animation/VFX if the spellcasting was successful or failed due to
                    // insufficient magicka. Used up powers are exempt from this from some reason.
                    else if (!spellid.empty() && spellCastResult != MWWorld::SpellCastState::PowerAlreadyUsed)
                    {
                        world->breakInvisibility(mPtr);
                        MWMechanics::CastSpell cast(mPtr, {}, false, mCastingScriptedSpell);

                        const std::vector<ESM::IndexedENAMstruct>* effects{ nullptr };
                        const MWWorld::ESMStore& store = world->getStore();
                        if (isMagicItem)
                        {
                            const ESM::Enchantment* enchantment = store.get<ESM::Enchantment>().find(spellid);
                            effects = &enchantment->mEffects.mList;
                            cast.playSpellCastingEffects(enchantment);
                        }
                        else
                        {
                            const ESM::Spell* spell = store.get<ESM::Spell>().find(spellid);
                            effects = &spell->mEffects.mList;
                            cast.playSpellCastingEffects(spell);
                        }
                        if (!effects->empty())
                        {
                            if (mCanCast)
                            {
                                const ESM::MagicEffect* effect = store.get<ESM::MagicEffect>().find(
                                    effects->back().mData.mEffectID); // use last effect of list for color of VFX_Hands

                                const ESM::Static* castStatic
                                    = world->getStore().get<ESM::Static>().find(ESM::RefId::stringRefId("VFX_Hands"));

                                const VFS::Path::Normalized castStaticModel
                                    = Misc::ResourceHelpers::correctMeshPath(castStatic->mModel.getNormalized());

                                if (mAnimation->getNode("Bip01 L Hand"))
                                    mAnimation->addEffect(castStaticModel.value(), "", false, "Bip01 L Hand",
                                        effect->mParticle.getOriginal());

                                if (mAnimation->getNode("Bip01 R Hand"))
                                    mAnimation->addEffect(castStaticModel.value(), "", false, "Bip01 R Hand",
                                        effect->mParticle.getOriginal());
                            }
                            // first effect used for casting animation
                            const ESM::ENAMstruct& firstEffect = effects->front().mData;

                            std::string startKey;
                            std::string stopKey;
                            if (!isRandomAttackAnimation(mCurrentWeapon))
                            {
                                switch (firstEffect.mRange)
                                {
                                    case 0:
                                        mAttackType = "self";
                                        break;
                                    case 1:
                                        mAttackType = "touch";
                                        break;
                                    case 2:
                                        mAttackType = "target";
                                        break;
                                }

                                startKey = mAttackType + " start";
                                stopKey = mAttackType + " stop";

                                if (!cls.isBipedal(mPtr))
                                {
                                    const float startTime
                                        = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + startKey);
                                    const float stopTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + stopKey);
                                    if (startTime == -1.f || stopTime < startTime)
                                        mCurrentWeapon = chooseRandomAttackAnimation();
                                }
                            }

                            if (isRandomAttackAnimation(mCurrentWeapon))
                            {
                                startKey = "start";
                                stopKey = "stop";
                                if (mCanCast)
                                    world->castSpell(mPtr,
                                        mCastingScriptedSpell); // No "release" text key to use, so cast immediately
                                mCastingScriptedSpell = false;
                                mCanCast = false;
                            }

                            playBlendedAnimation(mCurrentWeapon, priorityWeapon, MWRender::BlendMask_All, false, 1,
                                startKey, stopKey, 0.0f, 0);
                            mUpperBodyState = UpperBodyState::Casting;
                        }
                    }
                }
                else
                {
                    std::string startKey = "start";
                    std::string stopKey = "stop";

                    MWBase::LuaManager::ActorControls* actorControls
                        = MWBase::Environment::get().getLuaManager()->getActorControls(mPtr);
                    const bool aiInactive = (actorControls && actorControls->mDisableAI)
                        || !MWBase::Environment::get().getMechanicsManager()->isAIActive();
                    if (mWeaponTypeId != ESM::WeaponType::PickProbe && !isRandomAttackAnimation(mCurrentWeapon))
                    {
                        if (weapclass == ESM::WeaponType::Ranged || weapclass == ESM::WeaponType::Thrown)
                            mAttackType = "shoot";
                        else if (sliding && mCurrentWeapon == "weapononehand")
                        {
                            // The low hand strike always uses the real source _L
                            // slash, independently of strafe, aim height or best-attack.
                            mAttackType = "slash";
                            stats.mBrutalSlideAttack = true;
                        }
                        else if (mPtr == getPlayer())
                        {
                            if (Settings::game().mBestAttack)
                            {
                                if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                                {
                                    mAttackType = getBestAttack(mWeapon.get<ESM::Weapon>()->mBase);
                                }
                                else
                                {
                                    // There is no "best attack" for Hand-to-Hand
                                    mAttackType = getRandomAttackType();
                                }
                            }
                            else
                            {
                                mAttackType = getMovementBasedAttackType();
                            }
                        }
                        else if (aiInactive)
                        {
                            const auto requested = getDesiredAttackType();
                            if (Settings::game().mDarkMessiahNpcCombat && actorControls
                                && actorControls->mBrutalExternalAiManaged && !actorControls->mBrutalExternalAiSuppress
                                && mAnimation->hasNpcPairedFamily() && !mWeapon.isEmpty()
                                && mWeapon.getType() == ESM::Weapon::sRecordId)
                                setAIAttackType(NpcPairedCombat::chooseStroke(
                                    mPtr, *mWeapon.get<ESM::Weapon>()->mBase, stats.mBrutalAttackKind, requested));
                            else if (mAnimation->hasNpcPairedFamily())
                                setAIAttackType(requested.empty() ? getRandomAttackType() : requested);
                            else
                                mAttackType = requested.empty() ? getRandomAttackType() : requested;
                        }

                        // else if (mPtr != getPlayer()) use mAttackType set by AiCombat
                        // Alternate shoulders across chops and slashes on this actor.
                        // Latch the range for the whole attack. Thrusts and sets
                        // without a return stroke leave the next side untouched.
                        mNpcReverseSwing = false;
                        if (mPtr != getPlayer() && mAnimation->hasNpcPairedFamily()
                            && (mAttackType == "chop" || mAttackType == "slash"))
                        {
                            const std::string prefix = mCurrentWeapon + ": " + mAttackType;
                            if (mAnimation->activeSourceHasTextKey(prefix + " start", prefix + "right start")
                                && mAnimation->activeSourceHasTextKey(prefix + " start", prefix + "right max attack")
                                && mAnimation->activeSourceHasTextKey(prefix + " start", prefix + "right hit"))
                            {
                                mNpcReverseSwing = mNpcNextReverseSwing;
                                mNpcNextReverseSwing = !mNpcNextReverseSwing;
                            }
                        }

                        // Default mapping keeps Brutal Morrowind's established left->source _R,
                        // right/stationary->source _L convention; mBrutalSwapSideAttacks swaps
                        // left/right to match Dark Messiah (left->_L, right->_R). Capture it
                        // once: changing direction during a held windup cannot splice
                        // into the opposite release or reverse its hit metadata.
                        const float sideMove = cls.getMovementSettings(mPtr).mPosition[0];
                        const bool selectSlashRight = Settings::game().mBrutalSwapSideAttacks
                            ? sideMove > .1f : sideMove < -.1f;
                        stats.mBrutalSlashRight = mPtr == getPlayer()
                            && (mCurrentWeapon == "weapononehand" || usesBrutalPairedWeapon())
                            && !stats.mBrutalSlideAttack && mAttackType == "slash"
                            && selectSlashRight
                            && mAnimation->activeSourceHasTextKey(
                                mCurrentWeapon + ": slash start", mCurrentWeapon + ": slashright start")
                            && mAnimation->getTextKeyTime(mCurrentWeapon + ": slashright start") >= 0.f
                            && mAnimation->getTextKeyTime(mCurrentWeapon + ": slashright max attack") >= 0.f
                            && mAnimation->getTextKeyTime(mCurrentWeapon + ": slashright hit") >= 0.f;
                        mBrutalNeutralAttack = false;
                        const bool spear = mPtr == getPlayer() && mWeaponTypeId == ESM::WeaponType::SpearTwoWide
                            && brutalDmFirstPerson()
                            && brutalActiveKey("brutal spear grip");
                        if (brutalChargedAvailable() || spear)
                        {
                            chooseBrutalChargedAttack();
                            mBrutalSpearStrafe = getBrutalSpearStrafe();
                        }
                        const std::string attackAnimation = getAttackAnimationType();
                        startKey = attackAnimation + ' ' + startKey;
                        stopKey = attackAnimation + " max attack";
                    }

                    // Latch eligibility at the fresh press, rather than after
                    // the click's short windup. The normal hold threshold still
                    // decides whether release is fast or charged.
                    mBrutalFastWindupIndex = brutalFastAvailable() && mBrutalFastGrace > 0.f
                        ? mBrutalFastResumeIndex : 0;
                    mBrutalFastGrace = 0.f;
                    mBrutalFastResumeIndex = 0;
                    mUpperBodyState = UpperBodyState::AttackWindUp;

                    // Reset the attack results when the attack starts.
                    // Strictly speaking this should probably be done when the attack ends,
                    // but the attack animation might be cancelled in a myriad different ways.
                    mAttackSuccess = false;
                    mAttackVictim = MWWorld::Ptr();
                    mAttackHitPos = osg::Vec3f();
                    mAttackContactPart = -1;

                    const float drawSpeed = mBrutalBowFastDraw && startKey == "shoot start" ? weapSpeed * 1.6f : weapSpeed;
                    playBlendedAnimation(mCurrentWeapon, priorityWeapon, attackMask, false, drawSpeed,
                        startKey, stopKey, 0.0f, 0);
                }
            }
        }

        // Source has a distinct charged idle after the windup. Some are real
        // loops, others settle once and then retain their final pose.
        if (mUpperBodyState == UpperBodyState::AttackWindUp && getAttackingOrSpell()
            && !mBrutalChargedHold && brutalChargedAvailable())
        {
            const float end = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + getAttackAnimationType() + " max attack");
            if (end >= 0.f && mAnimation->getCurrentTime(mCurrentWeapon) >= end)
                startBrutalChargedHold();
        }

        // Random attack and pick/probe animations never have wind up and are played to their end.
        // Other animations must be released when the attack state is unset.
        if (mUpperBodyState == UpperBodyState::AttackWindUp
            && (mWeaponTypeId == ESM::WeaponType::PickProbe || isRandomAttackAnimation(mCurrentWeapon)
                || !getAttackingOrSpell()))
        {
            const bool fullyCharged = mBrutalChargedHold || calculateWindUp() >= 1.f;
            // The finisher supplies its own windup. A deliberate hold can start it
            // even if the ordinary swing (especially the staff) takes longer.
            // Require real time in this windup so a hold carried over from a
            // guard, kick, draw, or previous swing cannot fire a frame-1 finisher.
            const std::string attackPrefix = mCurrentWeapon + ": " + getAttackAnimationType();
            const float windUpStart = mAnimation ? mAnimation->getTextKeyTime(attackPrefix + " start") : -1.f;
            const float windUpElapsed = windUpStart >= 0.f
                ? mAnimation->getCurrentTime(mCurrentWeapon) - windUpStart : -1.f;
            const float chargeThreshold = brutalChargeThreshold();
            const bool deliberateHold = previousUseHeld >= chargeThreshold
                && windUpElapsed >= chargeThreshold * 0.5f;
            if (!getAttackingOrSpell() && mPtr == getPlayer()
                && (fullyCharged || deliberateHold) && startGroundFinisher())
                return false;
            if (!getAttackingOrSpell() && fullyCharged && startAdrenalineFinisher())
                return false;
            if (!getAttackingOrSpell() && canPlayBackstab(false))
            {
                if (const MWWorld::Ptr backstabTarget = findBackstabTarget(false); !backstabTarget.isEmpty())
                {
                    if (startBackstabExecution(backstabTarget))
                        return false;
                }
            }
            if (!getAttackingOrSpell() && fullyCharged && mPtr == getPlayer() && !mWeapon.isEmpty()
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
            if (!getAttackingOrSpell() && fullyCharged && !counteredAdrenalineClash && startBrutalRush())
                return false;
            if (mBrutalChargedHold)
            {
                // Return to the release marker without playing the authored
                // windup history. The visible held pose remains the blend source.
                const std::string attack = getAttackAnimationType();
                mAnimation->disable(mCurrentWeapon);
                playBlendedAnimation(mCurrentWeapon, priorityWeapon, attackMask, false, 1.f,
                    attack + " max attack", attack + " max attack", 0.f, 0);
                mBrutalChargedHold = false;
            }
            // In Dark Messiah a release before the windup clip ends is a click: it strikes the
            // first fast attack instead of a partly charged swing.
            const std::string prefix = mCurrentWeapon + ": " + getAttackAnimationType();
            const float clickEnd = brutalFastAvailable() ? mAnimation->getTextKeyTime(prefix + " max attack") : -1.f;
            // Count time spent leaving a guard or finishing the preceding stroke.
            // A new windup may have started well after the player pressed Use.
            const bool brutalClick = clickEnd >= 0.f && mAnimation->getCurrentTime(mCurrentWeapon) < clickEnd - 1e-3f
                && (!usesBrutalStrikeSet() || previousUseHeld < brutalChargeThreshold());
            mUpperBodyState = UpperBodyState::AttackRelease;
            if (mPtr == getPlayer())
            {
                // Capture stealth commitment BEFORE breaking Invisibility so an upright attack
                // initiated from an actual Invisibility spell receives its sneak critical strike (M4).
                auto& attackStats = mPtr.getClass().getCreatureStats(mPtr);
                const auto mech = MWBase::Environment::get().getMechanicsManager();
                const auto& effects = attackStats.getMagicEffects();
                const bool wasInvis = effects.getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude() > 0.f;
                attackStats.mBrutalAttackStealthActive = mech->isSneaking(mPtr) || wasInvis
                    || effects.getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude() >= 50.f;
                attackStats.mBrutalAttackInitiatedInvisible = wasInvis;
                attackStats.mBrutalAttackStealthAt = world->getTimeManager()->getSimulationTime();
            }
            world->breakInvisibility(mPtr);
            if (brutalClick)
            {
                mBrutalFastIndex = mBrutalFastWindupIndex;
                mBrutalFastQueued = 0;
                mBrutalFastButton = false;
                mBrutalFastHeld = 0.f;
                mUpperBodyState = UpperBodyState::AttackEnd;
                startBrutalFastNext();
            }
            else if (mWeaponTypeId == ESM::WeaponType::PickProbe)
            {
                // TODO: this will only work for the player, and needs to be fixed if NPCs should ever use
                // lockpicks/probes.
                MWWorld::Ptr target = world->getFocusObject();

                if (!target.isEmpty())
                {
                    std::string_view resultMessage, resultSound;
                    if (mWeapon.getType() == ESM::Lockpick::sRecordId)
                        Security(mPtr).pickLock(target, mWeapon, resultMessage, resultSound);
                    else if (mWeapon.getType() == ESM::Probe::sRecordId)
                        Security(mPtr).probeTrap(target, mWeapon, resultMessage, resultSound);
                    if (!resultMessage.empty())
                        MWBase::Environment::get().getWindowManager()->messageBox(resultMessage);
                    if (!resultSound.empty())
                        sndMgr->playSound3D(target, ESM::RefId::stringRefId(resultSound), 1.0f, 1.0f);
                }
            }
            // Evaluate the attack results and play the swish sound.
            // Attack animations with no hit key do this earlier.
            else
            {
                prepareHit();
            }

            if (mWeaponTypeId == ESM::WeaponType::PickProbe || isRandomAttackAnimation(mCurrentWeapon))
                mUpperBodyState = UpperBodyState::AttackEnd;
        }

        // Finish a vetoed shot outside the text-key callback. The bolt
        // is still on the rail, so skip the recoil and reload entirely.
        if (mUpperBodyState == UpperBodyState::AttackRelease && mBrutalBoltHeld)
        {
            mBrutalBoltHeld = false;
            mAnimation->disable(mCurrentWeapon);
            mUpperBodyState = UpperBodyState::WeaponEquipped;
        }
        if (mUpperBodyState == UpperBodyState::AttackRelease)
        {
            // The release state might have been reached before reaching the wind-up section. We'll play the new section
            // only when the wind-up section is reached.
            float currentTime = mAnimation->getCurrentTime(mCurrentWeapon);
            const std::string attackAnimation = getAttackAnimationType();
            float minAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " min attack");
            float maxAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " max attack");
            const bool continuousPlayerSwordRelease = mPtr == getPlayer() && world->isFirstPerson()
                && MWMechanics::brutalDmFirstPerson() && (mCurrentWeapon == "weapononehand" || usesBrutalPairedWeapon())
                && mAnimation->getNode("Brutal Camera Pivot") != nullptr;
            const bool continuousNpcSwordRelease = mPtr != getPlayer() && usesNpcMeleeRig()
                && (mCurrentWeapon == "weapononehand" || mAnimation->hasNpcPairedFamily())
                && mAnimation->getTextKeyTime(mCurrentWeapon + ": brutal continuous release") >= 0.f;
            const bool continuousMissileRelease = (mCurrentWeapon == "throwweapon"
                || (mCurrentWeapon == "crossbow" && mPtr != getPlayer()))
                && mAnimation->getTextKeyTime(mCurrentWeapon + ": brutal continuous release") >= 0.f;
            const bool continuousRelease
                = continuousPlayerSwordRelease || continuousNpcSwordRelease || continuousMissileRelease;
            if (continuousRelease && currentTime < maxAttackTime)
            {
                // prepareHit captured strength at release. Preserve the authored
                // windup speed for four-strike sets. Other continuous attacks
                // accelerate through the remaining windup before the strike.
                if (!continuousPlayerSwordRelease || !usesBrutalStrikeSet())
                    mAnimation->adjustSpeedMult(mCurrentWeapon, weapSpeed * (continuousNpcSwordRelease
                        && mAnimation->hasNpcPairedFamily() ? 1.35f : 3.f));
            }
            if (minAttackTime <= currentTime && currentTime <= maxAttackTime
                && (!continuousRelease || currentTime >= maxAttackTime))
            {
                std::string hit = mAttackType != "shoot" ? "hit" : "release";

                float startPoint = 0.f;

                // Skip a bit of the pre-hit section based on the attack strength
                if (!continuousRelease && minAttackTime != -1.f && minAttackTime < maxAttackTime)
                {
                    startPoint = 1.f - mAttackStrength;
                    float minHitTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " min hit");
                    float hitTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + ' ' + hit);
                    if (maxAttackTime <= minHitTime && minHitTime < hitTime)
                        startPoint *= (minHitTime - maxAttackTime) / (hitTime - maxAttackTime);
                }

                const float releaseSpeed = (mPtr == getPlayer()
                    && mPtr.getClass().getCreatureStats(mPtr).mBrutalAdrenalineClashCountered)
                    ? std::clamp(weapSpeed * 0.72f, 0.62f, 0.88f)
                    : weapSpeed;
                mAnimation->disable(mCurrentWeapon);
                playBlendedAnimation(mCurrentWeapon, priorityWeapon, attackMask, false, releaseSpeed,
                    attackAnimation + " max attack", attackAnimation + ' ' + hit, startPoint, 0);
            }

            animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete);

            // Try playing the "follow" section if the attack animation ended naturally or didn't play at all.
            if (!animPlaying || (currentTime >= maxAttackTime && complete >= 1.f))
            {
                std::string start = "follow start";
                std::string stop = "follow stop";

                // After the last bolt, finish recoil without spanning an
                // empty crossbow. Let combat AI choose the next weapon.
                if (!ammunition && mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow && mPtr != getPlayer()
                    && mAnimation->getTextKeyTime("crossbow: shoot empty stop") >= 0.f)
                    stop = "empty stop";
                else if (mAttackType != "shoot")
                {
                    std::string strength = mAttackStrength < 0.33f ? "small"
                        : mAttackStrength < 0.66f                  ? "medium"
                                                                   : "large";
                    start = strength + ' ' + start;
                    stop = strength + ' ' + stop;
                }

                mReadyToHit = false;

                if (animPlaying)
                    mAnimation->disable(mCurrentWeapon);
                playBlendedAnimation(mCurrentWeapon, priorityWeapon, attackMask, false, weapSpeed,
                    attackAnimation + ' ' + start, attackAnimation + ' ' + stop, 0.0f, 0);
                mUpperBodyState = UpperBodyState::AttackEnd;

                animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete);
            }
        }

        if (!animPlaying)
            animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete);

        if (mDeferringCarriedLeft)
        {
            if (stats.mBrutalCarryingObject || mUpperBodyState == UpperBodyState::None
                || mUpperBodyState == UpperBodyState::Unequipping)
                mDeferringCarriedLeft = false;
            else if (mUpperBodyState == UpperBodyState::Equipping && drawingHiddenShield(mCurrentWeapon)
                && !mAnimation->useShieldAnimations() && updateCarriedLeftVisible(mWeaponTypeId))
            {
                // The hand is off-screen at the end of the 0.2s entry blend.
                const float start = mAnimation->getTextKeyTime(mCurrentWeapon + ": equip start");
                if (!animPlaying || complete >= 1.f || mAnimation->getCurrentTime(mCurrentWeapon) >= start + 0.2f)
                {
                    mDeferringCarriedLeft = false;
                    mAnimation->showCarriedLeft(true);
                }
            }
            else
            {
                // Equip interrupted, item swapped (e.g. to torch/offhand), view mode or
                // settings changed: restore carried-left visibility immediately so it cannot stick hidden.
                mDeferringCarriedLeft = false;
                if (!mAnimation->useShieldAnimations())
                    mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
            }
        }

        if (mBrutalFast != BrutalFast::None)
            updateBrutalFast(animPlaying, complete);

        // The staff's regrip and the bow's recovery can hand off at their chain marker.
        if (animPlaying && mUpperBodyState == UpperBodyState::AttackEnd && mPtr == getPlayer()
            && mBrutalFast == BrutalFast::None && mAttackStrength >= 0.f
            && (stats.getAttackingOrSpell() || bufferedBow))
        {
            const float chain = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + getAttackAnimationType() + " chain");
            if (chain >= 0.f && mAnimation->getCurrentTime(mCurrentWeapon) >= chain)
                complete = 1.f;
        }

        if (!animPlaying || complete >= 1.f)
        {
            if (mUpperBodyState == UpperBodyState::Equipping || mUpperBodyState == UpperBodyState::AttackEnd
                || mUpperBodyState == UpperBodyState::Casting)
            {
                if (ammunition && mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow)
                    mAnimation->attachArrow();

                // Cancel stagger animation at the end of an attack to avoid abrupt transitions
                // in favor of a different abrupt transition, like Morrowind. Brutal NPC hurt
                // reactions keep playing: a blow landing as an attack ends must still show.
                const bool brutalNpcReaction
                    = mPtr != getPlayer() && Settings::game().mNpcHurtHealthFraction > 0.f;
                if (mUpperBodyState != UpperBodyState::Equipping && isRecovery() && !brutalNpcReaction)
                    mAnimation->disable(mCurrentHit);

                if (animPlaying)
                    mAnimation->disable(mCurrentWeapon);

                // Skip Thrown->H2H idle transition (e.g., if we've run out of ammo)
                // In Morrowind this isn't actually specific to this transition
                // See the weapon->weapon mid-attack skip logic above
                if (mUpperBodyState == UpperBodyState::AttackEnd)
                {
                    mBrutalStrokeInterrupted = false;
                    mBrutalBowFastDraw = false;
                    if (!repeatBow)
                        mBrutalBowRepeatQueued = false;
                    stats.mBrutalSlashRight = false;
                    stats.mBrutalSlideAttack = false;
                    if (weapclass == ESM::WeaponType::Thrown && weaponTypeId == ESM::WeaponType::HandToHand)
                    {
                        forcestateupdate = true;
                        mWeaponTypeId = weaponTypeId;
                        mCurrentWeapon = getWeaponAnimation(mWeaponTypeId);
                        mAnimation->showWeapons(false);
                    }
                }
                if (mUpperBodyState == UpperBodyState::Equipping && isWeaponOrToolType(mWeaponTypeId)
                    && !mAnimation->getWeaponsShown())
                {
                    mAnimation->showWeapons(true);
                    if (mAnimation->useShieldAnimations())
                    {
                        mAnimation->disable("shield");
                        mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
                    }
                }

                // We should not break swim, sneak, or first-person crossbow idle loops on reload completion.
                if (mResetIdleOnAttackEnd && mIdleState != CharState_IdleSneak && mIdleState != CharState_IdleSwim
                    && !(mPtr == getPlayer() && mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow && brutalDmFirstPerson()
                        && mUpperBodyState == UpperBodyState::AttackEnd))
                {
                    resetCurrentIdleState();
                }

                mUpperBodyState = UpperBodyState::WeaponEquipped;
            }
            else if (mUpperBodyState == UpperBodyState::Unequipping)
            {
                if (animPlaying)
                    mAnimation->disable(mCurrentWeapon);
                if (mAnimation->getWeaponsShown())
                    mAnimation->showWeapons(false);
                if (!mAnimation->useShieldAnimations())
                    mAnimation->showCarriedLeft(updateCarriedLeftVisible(ESM::RefId{}));
                mUpperBodyState = UpperBodyState::None;
                mWeaponTypeId = ESM::RefId{};
            }
        }

        // The normal equipment refresh restores the current item after
        // either completion or interruption of an open-palm shove.
        if (mUpperBodyState == UpperBodyState::WeaponEquipped && isWeaponOrToolType(mWeaponTypeId) && weaponTypeId == mWeaponTypeId
            && !stats.mBrutalCarryingObject && !mAnimation->getWeaponsShown()
            && mBrutalNpcActionGroup != CharacterBrutal::brutalNpcActionGroupName(BrutalNpcAction::Shove))
        {
            mAnimation->showWeapons(true);
            mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
        }

        mAnimation->setPitchFactor(0.f);
        if (mUpperBodyState > UpperBodyState::WeaponEquipped
            && (weapclass == ESM::WeaponType::Ranged || weapclass == ESM::WeaponType::Thrown))
        {
            mAnimation->setPitchFactor(1.f);

            // A smooth transition can be provided if a pre-wind-up section is defined. Random attack animations never
            // have one.
            if (mUpperBodyState == UpperBodyState::AttackWindUp && !isRandomAttackAnimation(mCurrentWeapon))
            {
                float currentTime = mAnimation->getCurrentTime(mCurrentWeapon);
                const std::string attack = getAttackAnimationType();
                float minAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attack + " min attack");
                float startTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attack + " start");
                if (startTime <= currentTime && currentTime < minAttackTime)
                    mAnimation->setPitchFactor((currentTime - startTime) / (minAttackTime - startTime));
            }
            else if (mUpperBodyState == UpperBodyState::AttackEnd)
            {
                // technically we do not need a pitch for crossbow reload animation,
                // but we should avoid abrupt repositioning
                if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow)
                    mAnimation->setPitchFactor(std::max(0.f, 1.f - complete * 10.f));
                else
                    mAnimation->setPitchFactor(1.f - complete);
            }
        }

        mAnimation->setAccurateAiming(mUpperBodyState > UpperBodyState::WeaponEquipped);

        return forcestateupdate;
    }

    void CharacterController::updateAnimQueue()
    {
        if (mAnimQueue.empty())
            return;

        if (!mAnimation->isPlaying(mAnimQueue.front().mGroup))
        {
            // Playing animations through mwscript is weird. If an animation is
            // a looping animation (idle or other cyclical animations), then they
            // will end as expected. However, if they are non-looping animations, they
            // will stick around forever or until another animation appears in the queue.
            bool shouldPlayOrRestart = mAnimQueue.size() > 1;
            if (shouldPlayOrRestart || !mAnimQueue.front().mScripted
                || (mAnimQueue.front().mLoopCount == 0 && mAnimQueue.front().mLooping))
            {
                mAnimation->setPlayScriptedOnly(false);
                mAnimation->disable(mAnimQueue.front().mGroup);
                mAnimQueue.pop_front();
                shouldPlayOrRestart = true;
            }
            else
                // A non-looping animation will stick around forever, so only restart if the animation
                // actually was removed for some reason.
                shouldPlayOrRestart = !mAnimation->getInfo(mAnimQueue.front().mGroup)
                    && mAnimation->hasAnimation(mAnimQueue.front().mGroup);

            if (shouldPlayOrRestart)
            {
                // Move on to the remaining items of the queue
                playAnimQueue();
            }
        }
        else
        {
            float complete;
            uint32_t loopcount;
            mAnimation->getInfo(mAnimQueue.front().mGroup, &complete, nullptr, &loopcount);
            mAnimQueue.front().mLoopCount = loopcount;
            mAnimQueue.front().mTime = complete;
        }

        if (!mAnimQueue.empty())
            mAnimation->setLoopingEnabled(mAnimQueue.front().mGroup, mAnimQueue.size() <= 1);
    }

    void CharacterController::playAnimQueue(bool loopStart)
    {
        if (!mAnimQueue.empty())
        {
            clearStateAnimation(mCurrentIdle);
            clearStateAnimation(mCurrentThrownLeftIdle);
            mIdleState = CharState_SpecialIdle;
            auto priority = mAnimQueue.front().mScripted ? Priority_Scripted : Priority_Default;
            mAnimation->setPlayScriptedOnly(mAnimQueue.front().mScripted);
            if (mAnimQueue.front().mScripted)
                mAnimation->play(mAnimQueue.front().mGroup, priority, MWRender::BlendMask_All, false,
                    mAnimQueue.front().mSpeed, (loopStart ? "loop start" : mAnimQueue.front().mStartKey),
                    mAnimQueue.front().mStopKey, mAnimQueue.front().mTime, mAnimQueue.front().mLoopCount,
                    mAnimQueue.front().mLooping);
            else
                playBlendedAnimation(mAnimQueue.front().mGroup, priority, MWRender::BlendMask_All, false,
                    mAnimQueue.front().mSpeed, (loopStart ? "loop start" : mAnimQueue.front().mStartKey),
                    mAnimQueue.front().mStopKey, mAnimQueue.front().mTime, mAnimQueue.front().mLoopCount,
                    mAnimQueue.front().mLooping);
        }
    }

    void CharacterController::update(float duration)
    {
        mBrutalSprintTail = false;
        if (!mAnimation)
        {
            mBrutalSprinting = false;
            mBrutalCrouchSprinting = false;
            return;
        }
        const MWWorld::Class& cls = mPtr.getClass();
        if (!cls.isActor())
        {
            // Objects still advance scripted animations, effects and container
            // callbacks, including when a container is opened while paused.
            updateAnimQueue();
            mAnimation->runAnimation(mSkipAnim && !isScriptedAnimPlaying() ? 0.f : duration);
            mSkipAnim = false;
            mAnimation->enableHeadAnimation(false);
            return;
        }

        MWBase::World* world = MWBase::Environment::get().getWorld();
        MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
        const auto clearThreatOnAbort = [&] {
            if (auto* weaponAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation))
                weaponAnim->clearLiveWeaponThreat(true);
        };
        if (mAnimation->isRagdollPose() && mPtr != getPlayer())
        {
            const auto& stats = cls.getCreatureStats(mPtr);
            if (stats.isDead() && !mGroundFinisher && mBackstab.mPhase == BrutalBackstabPhase::None
                && mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::None
                && !stats.inPairedAnimation())
            {
                if (mDeathState != CharState_None && !stats.isDeathAnimationFinished())
                    mBrutalSummonDeathElapsed += duration;
                if (mActiveStroke.mActive)
                    finalizeMeleeStroke(true);
                clearThreatOnAbort();
                if (stats.getActiveSpells().begin() != stats.getActiveSpells().end())
                    updateMagicEffects();
                mBrutalSprinting = false;
            mBrutalCrouchSprinting = false;
                return;
            }
        }
        osg::Vec3f movement(0.f, 0.f, 0.f);
        bool isMoving = false;
        float speed = 0.f;
        float stationaryDmPoseYaw = 0.f;
        float strafingDmPoseYaw = 0.f;

        updateMagicEffects();
        // Paralysis can skip weapon updates, and teleport's flag is cleared
        // below. Release a captured victim before either can hide cancellation.
        if (mGroundFinisher && !canPlayGroundFinisher())
            cancelGroundFinisher();
        if (cls.isActor())
        {
            auto& stats = cls.getCreatureStats(mPtr);
            if (stats.isParalyzed() || stats.wasTeleported() || stats.getKnockedDown()
                || (mPtr == getPlayer() && mAnimation->isRagdollPose()))
            {
                if (mBackstab.mPhase != BrutalBackstabPhase::None)
                    cancelBackstab(false);
                if (mDaggerThrowStance.mPhase != BrutalDaggerThrowPhase::None)
                    cancelDaggerThrowStance(false, false);
                if (mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None)
                    cancelAdrenalineFinisher();
            }
            stats.mBrutalClinchBlendOut = std::max(0.f, stats.mBrutalClinchBlendOut - std::max(duration, 0.f));
        }
        // A living falling ragdoll owns all body motion, without a canned fall
        // or a latent weapon hit. Magic/death updates above remain live.
        if (updatePairedAnimation(duration) || updateBackstabVictim(duration)
            || updateAdrenalineFinisherVictim(duration) || updateGroundFinisherVictim()
            || (mAnimation->isRagdollPose() && !cls.getCreatureStats(mPtr).isDead()))
        {
            if (mActiveStroke.mActive)
                finalizeMeleeStroke(true);
            clearThreatOnAbort();
            mBrutalSprinting = false;
            mBrutalCrouchSprinting = false;
            if (mPtr == getPlayer() && cls.isActor())
            {
                auto& movementSettings = cls.getMovementSettings(mPtr);
                movementSettings.mPosition[0] = movementSettings.mPosition[1] = movementSettings.mPosition[2] = 0.f;
                movementSettings.mRotation[0] = movementSettings.mRotation[1] = movementSettings.mRotation[2] = 0.f;
            }
            return;
        }
        if (cls.isActor() && (cls.getCreatureStats(mPtr).mBrutalParried
                || cls.getCreatureStats(mPtr).mBrutalGuardBreakRecoil))
        {
            auto& stats = cls.getCreatureStats(mPtr);
            const bool parried = stats.mBrutalParried;
            stats.mBrutalParried = stats.mBrutalGuardBreakRecoil = false;
            stagger("brutal_parrybroken", parried ? 0.f : BrutalNpcCombat::GuardBreakReaction);
        }
        // Both NPCs and armed humanoid creatures can be struck out of a leap.
        // Consume the hit once, before the next approach or landing key.
        if (cls.isActor() && cls.getCreatureStats(mPtr).mBrutalWoundedFall.length2() > 0.f)
        {
            auto& stats = cls.getCreatureStats(mPtr);
            const osg::Vec3f push = stats.mBrutalWoundedFall;
            const MWWorld::Ptr attacker = stats.mBrutalWoundedFallAttacker.ptrOrEmpty();
            stats.mBrutalWoundedFall = osg::Vec3f();
            stats.mBrutalWoundedFallAttacker = {};
            if (!stats.isDead() && !stats.getKnockedDown() && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
                MWBase::Environment::get().getWorld()->applyNpcKick(mPtr, push, attacker, true);
            if (mAnimation->isRagdollPose())
            {
                if (mActiveStroke.mActive)
                    finalizeMeleeStroke(true);
                clearThreatOnAbort();
                return;
            }
        }
        if (cls.isNpc() && mPtr != MWMechanics::getPlayer())
        {
            updateBrutalWounded();
            if (mAnimation->isRagdollPose())
            {
                if (mActiveStroke.mActive)
                    finalizeMeleeStroke(true);
                clearThreatOnAbort();
                return;
            }
            const auto& wound = cls.getCreatureStats(mPtr).mWristWound;
            if (wound.active())
            {
                mBrutalPickupItem = {};
                mBrutalPickupGroup.clear();
                if (wound.mDeadline != mWristReactionDeadline)
                {
                    mWristReactionDeadline = wound.mDeadline;
                    if (CharacterBrutal::brutalSimulationTime() - wound.mStart < .25)
                        stagger("brutal_npc_disarmed");
                }
            }
            else
                updateBrutalPickup();
        }

        bool isPlayer = mPtr == MWMechanics::getPlayer();
        bool playerKnockdownRecovering = isPlayer && cls.isActor() && !cls.getCreatureStats(mPtr).isDead()
            && mAnimation && !mAnimation->isRagdollPose()
            && dynamic_cast<MWRender::NpcAnimation*>(mAnimation)
            && static_cast<MWRender::NpcAnimation*>(mAnimation)->hasPlayerDeathView();
        if (playerKnockdownRecovering)
        {
            mBrutalSprinting = false;
            mBrutalCrouchSprinting = false;
            auto& movementSettings = cls.getMovementSettings(mPtr);
            movementSettings.mPosition[0] = movementSettings.mPosition[1] = movementSettings.mPosition[2] = 0.f;
            movementSettings.mRotation[0] = movementSettings.mRotation[1] = movementSettings.mRotation[2] = 0.f;
        }
        if (isPlayer && cls.isActor())
        {
            auto& stats = cls.getCreatureStats(mPtr);
            const bool kicking = isBrutalPlayerKicking();
            if (kicking && !mBrutalWasKicking)
                ++stats.mBrutalKickAttempt;
            mBrutalWasKicking = kicking;
            const bool interruptMelee = std::exchange(stats.mBrutalInterruptMelee, false);
            const bool deflectRecoil = std::exchange(stats.mBrutalDeflectRecoil, false);
            if ((interruptMelee || deflectRecoil) && isBrutalMeleeAttackActive()
                && !mGroundFinisher && mBackstab.mPhase == BrutalBackstabPhase::None
                && mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::None
                && (mBrutalCombo == BrutalCombo::None || mBrutalCombo == BrutalCombo::Rush)
                && !stats.inPairedAnimation())
            {
                // A deflected/interrupted released swing recoils cleanly along its authored bounce clip
                // instead of slicing through the defender's guard and playing a full follow-through spin.
                stats.mBrutalPowerCounter = {};
                if (deflectRecoil && mUpperBodyState != UpperBodyState::AttackWindUp && startBrutalDeflectBounce())
                {
                    mBrutalAttackCancelled = true;
                    setAttackingOrSpell(false);
                }
                else
                {
                    mBrutalStrokeInterrupted = true;
                    if (mBrutalCombo == BrutalCombo::Rush)
                        cancelBrutalCombo();
                    else
                        finalizeMeleeStroke(true);
                    if (mUpperBodyState == UpperBodyState::AttackWindUp)
                        cancelAttackForKick();
                    mReadyToHit = false;
                    mBrutalOffhandType = -1;
                    mBrutalFastQueued = 0;
                    mBrutalFastHeld = 0.f;
                    resetBrutalFastContinuation();
                    mBrutalAttackCancelled = true;
                    setAttackingOrSpell(false);
                }
            }
        }
        if (isPlayer && cls.isActor() && cls.getCreatureStats(mPtr).mBrutalCarryingObject)
        {
            auto& st = cls.getCreatureStats(mPtr);
            if (st.getDrawState() != DrawState::Nothing)
                st.setDrawState(DrawState::Nothing);
            setAttackingOrSpell(false);
            st.mBrutalBlockRequested = st.mBrutalBlockRaised = st.mBrutalParry = false;
            mBrutalBlock = BrutalBlock::None;
            if (mUpperBodyState > UpperBodyState::WeaponEquipped)
                cancelAttackForKick();
        }
        if (isPlayer && mBrutalFast != BrutalFast::Attack)
            cls.getCreatureStats(mPtr).mBrutalAttackKind = mAttackType == "chop" ? 0 : mAttackType == "thrust" ? 2 : 1;
        if (isPlayer && !cls.getCreatureStats(mPtr).mPowerStrike.token.empty())
        {
            auto& inventory = cls.getInventoryStore(mPtr);
            auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            auto& armed = cls.getCreatureStats(mPtr).mPowerStrike;
            if (equipped == inventory.end() || *equipped != armed.weapon.ptrOrEmpty() || cls.getCreatureStats(mPtr).isDead())
                armed = {};
        }

        const bool kineticPlayer = isPlayer && brutalKineticPlayerMovement();
        const bool forcedWalk = kineticPlayer && cls.getNormalizedEncumbrance(mPtr) > 1.f;
        bool isFirstPersonPlayer = isPlayer && MWBase::Environment::get().getWorld()->isFirstPerson();
        bool godmode = isPlayer && MWBase::Environment::get().getWorld()->getGodModeState();
        CharacterState brutalPlayerStepMove = CharState_None;
        bool brutalPlayerStepGrounded = false;
        MWPhysics::PlayerKinetics::GroundMotion groundMotion{};

        float scale = mPtr.getCellRef().getScale();
        if (kineticPlayer)
            scale = 1.f;

        if (!kineticPlayer && !Settings::game().mNormaliseRaceSpeed && cls.isNpc())
        {
            const ESM::NPC* npc = mPtr.get<ESM::NPC>()->mBase;
            const ESM::Race* race = world->getStore().get<ESM::Race>().find(npc->mRace);
            float weight = npc->isMale() ? race->mData.mMaleWeight : race->mData.mFemaleWeight;
            scale *= weight;
        }

        if (cls.isActor() && cls.getCreatureStats(mPtr).wasTeleported())
        {
            if (isPlayer)
            {
                if (playerKnockdownRecovering)
                {
                    // Preserve the destination's facing instead of restoring the pre-teleport yaw.
                    if (auto* camera = world->getCamera())
                        camera->endPlayerKnockdownView();
                    finishPlayerKnockdownRecovery();
                    playerKnockdownRecovering = false;
                }
                if (cls.getCreatureStats(mPtr).mBrutalSlideAttack)
                    cancelAttackForKick();
                cancelBrutalSlide();
                cancelBrutalCombo();
            }
            finalizeMeleeStroke(true);
            mSmoothedSpeed = osg::Vec2f();
            world->clearActorExternalVelocity(mPtr);
            cls.getCreatureStats(mPtr).setTeleported(false);
        }

        if (isPlayer)
        {
            if (forcedWalk)
                mBrutalSprinting = false;
            mBrutalCrouchSprinting = false;
            updateBrutalSlide(duration);
        }

        if (!cls.getCreatureStats(mPtr).isDead())
        {
            bool onground = world->isOnGround(mPtr);
            bool inwater = world->isSwimming(mPtr);
            bool flying = world->isFlying(mPtr);
            bool solid = world->isActorCollisionEnabled(mPtr);
            // Can't run and sneak while flying (see speed formula in Npc/Creature::getSpeed)
            bool sneak
                = cls.getCreatureStats(mPtr).getStance(MWMechanics::CreatureStats::Stance_Sneak) && !flying && !inwater;
            if (isPlayer && isBrutalPlayerKicking())
                sneak = false;
            if (isPlayer && cls.getCreatureStats(mPtr).mBrutalSlideBlocked)
                sneak = true;
            bool isrunning = cls.getCreatureStats(mPtr).getStance(MWMechanics::CreatureStats::Stance_Run) && !flying;
            CreatureStats& stats = cls.getCreatureStats(mPtr);
            // A Lua-selected Dark Messiah gait replaces Morrowind's run stance.
            const int inputGait = (kineticPlayer || Settings::game().mBrutalSlide) ? stats.mBrutalGait : 0;
            const int gait = forcedWalk ? MWPhysics::PlayerKinetics::Gait_Walk : inputGait;
            if (gait != MWPhysics::PlayerKinetics::Gait_Stance)
                isrunning = gait != MWPhysics::PlayerKinetics::Gait_Walk && !flying;
            Movement& movementSettings = cls.getMovementSettings(mPtr);
            if (isPlayer && (mGroundFinisher || mBackstab.mPhase == BrutalBackstabPhase::Executing
                    || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None))
            {
                std::fill(std::begin(movementSettings.mPosition), std::end(movementSettings.mPosition), 0.f);
                movementSettings.mSpeedFactor = 0.f;
            }

            // Force Jump Logic

            isMoving = (std::abs(movementSettings.mPosition[0]) > .5 || std::abs(movementSettings.mPosition[1]) > .5);
            if (!inwater && !flying)
            {
                // Force Jump
                if (stats.getMovementFlag(MWMechanics::CreatureStats::Flag_ForceJump))
                    movementSettings.mPosition[2] = onground ? 1.f : 0.f;
                // Force Move Jump, only jump if they're otherwise moving
                if (stats.getMovementFlag(MWMechanics::CreatureStats::Flag_ForceMoveJump) && isMoving)
                    movementSettings.mPosition[2] = onground ? 1.f : 0.f;
            }

            osg::Vec3f rot = cls.getRotationVector(mPtr);
            osg::Vec3f vec(movementSettings.asVec3());
            // The two source movement events carry the rush; walking input must not steer
            // their retained world momentum while grounded. Matching Dark Messiah, jumping
            // (or falling off a ledge at >= mm_player_speed_to_active_fall = 125) cancels
            // the rush at any point, restores normal friction, and allows chaining straight
            // into a falling attack.
            if (mBrutalCombo == BrutalCombo::Rush)
            {
                const float z = mPtr.getRefData().getPosition().pos[2];
                const float verticalSpeed = duration > 1e-4f ? std::abs(z - mBrutalRushLastZ) / duration : 0.f;
                mBrutalRushLastZ = z;
                constexpr float rushFallCancelSpeed = 125.f * MWPhysics::PlayerKinetics::DmScale;
                const bool rushJumpCancel = vec.z() > 0.f && onground && mJumpState != JumpState_InAir
                    && !sneak && !inwater && !flying && solid && cls.getJump(mPtr) > 0.f
                    && stats.mBrutalSlidePhase == 0
                    && !isKnockedOut() && !isKnockedDown() && !(isRecovery() && !isUpperBodyRecovery())
                    && !isScriptedAnimPlaying() && mBrutalNpcAction == BrutalNpcAction::None;
                const bool rushFallCancel = !onground && !inwater && !flying && solid
                    && verticalSpeed >= rushFallCancelSpeed;
                if (rushJumpCancel || rushFallCancel)
                {
                    cancelBrutalCombo();
                    mBrutalComboRelease = false;
                    // Jump-cancelling a rush must not carry the Source lunge impulse into
                    // mid-air and launch the player forward faster than a normal sprint jump.
                    if (rushJumpCancel)
                    {
                        const float attribute = stats.getAttribute(ESM::Attribute::Speed).getModified();
                        stats.mBrutalRushJumpSpeedCap
                            = kineticPlayer ? MWPhysics::PlayerKinetics::sprintMotion(attribute).mSpeed : 0.f;
                    }
                }
                else
                    vec.x() = vec.y() = 0.f;
            }
            if (kineticPlayer && !inwater && !flying)
            {
                const float jumpInput = vec.z();
                vec.z() = 0.f;
                movementSettings.mSpeedFactor = std::min(vec.length(), 1.f);
                vec.normalize();
                vec.z() = jumpInput;
            }
            else
            {
                movementSettings.mSpeedFactor = std::min(vec.length(), 1.f);
                vec.normalize();
            }

            const bool smoothMovement = Settings::game().mSmoothMovement && !kineticPlayer;
            if (smoothMovement)
            {
                float angle = mPtr.getRefData().getPosition().rot[2];
                osg::Vec2f targetSpeed
                    = Misc::rotateVec2f(osg::Vec2f(vec.x(), vec.y()), -angle) * movementSettings.mSpeedFactor;
                osg::Vec2f delta = targetSpeed - mSmoothedSpeed;
                float speedDelta = movementSettings.mSpeedFactor - mSmoothedSpeed.length();
                float deltaLen = delta.length();

                float maxDelta;
                if (isFirstPersonPlayer)
                    maxDelta = 1;
                else if (std::abs(speedDelta) < deltaLen / 2)
                    // Turning is smooth for player and less smooth for NPCs (otherwise NPC can miss a path point).
                    maxDelta = duration * (isPlayer ? 1.0f / Settings::game().mSmoothMovementPlayerTurningDelay : 6.f);
                else if (isPlayer && speedDelta < -deltaLen / 2)
                    // As soon as controls are released, mwinput switches player from running to walking.
                    // So stopping should be instant for player, otherwise it causes a small twitch.
                    maxDelta = 1;
                else // In all other cases speeding up and stopping are smooth.
                    maxDelta = duration * 3.f;

                if (deltaLen > maxDelta)
                    delta *= maxDelta / deltaLen;
                mSmoothedSpeed += delta;

                osg::Vec2f newSpeed = Misc::rotateVec2f(mSmoothedSpeed, angle);
                movementSettings.mSpeedFactor = newSpeed.normalize();
                vec.x() = newSpeed.x();
                vec.y() = newSpeed.y();

                const float eps = 0.001f;
                if (movementSettings.mSpeedFactor < eps)
                {
                    movementSettings.mSpeedFactor = 0;
                    vec.x() = 0;
                    vec.y() = 1;
                }
                else if ((vec.y() < 0) != mIsMovingBackward)
                {
                    if (targetSpeed.length() < eps || (movementSettings.mPosition[1] < 0) == mIsMovingBackward)
                        vec.y() = mIsMovingBackward ? -eps : eps;
                }
                vec.normalize();
            }

            float effectiveRotation = rot.z();
            const float maxSpeed = cls.getMaxSpeed(mPtr);
            const bool canMove = maxSpeed > 0.f;
            // A melee fighter may approach a free flank while still facing its
            // target. Turn the walking legs with that diagonal movement too.
            const bool dmNpcMeleeMovement = usesBrutalNpcMeleeMovement() && !inwater && !flying;
            const bool dmMoving = movementSettings.mSpeedFactor > 0.f && (vec.x() != 0.f || vec.y() != 0.f);
            const bool turnToMovementDirection = Settings::game().mTurnToMovementDirection || dmNpcMeleeMovement;
            if (!dmNpcMeleeMovement)
            {
                mBrutalNpcMovementStopAge = 0.f;
                mBrutalNpcStrafePose = false;
            }
            const bool isBiped = mPtr.getClass().isBipedal(mPtr);
            if (!isBiped || !turnToMovementDirection || isFirstPersonPlayer)
            {
                movementSettings.mIsStrafing = std::abs(vec.x()) > std::abs(vec.y()) * 2;
                stats.setSideMovementAngle(0);
            }
            else if (dmNpcMeleeMovement)
            {
                // The physical side-speed rule must not inherit visual hysteresis.
                movementSettings.mIsStrafing = std::abs(vec.x()) > std::abs(vec.y()) * 2;
                // Flanking changes the pose, not the AI's requested speed or
                // actor turn. Keep the stance through brief navigation stops.
                if (canMove)
                {
                    float targetYaw = stats.getSideMovementAngle();
                    if (dmMoving)
                    {
                        mBrutalNpcMovementStopAge = 0.f;
                        const float movementAngle
                            = vec.y() >= 0 ? std::atan2(-vec.x(), vec.y()) : std::atan2(vec.x(), -vec.y());
                        const float strafeThreshold
                            = osg::DegreesToRadians(mBrutalNpcStrafePose ? 50.f : 70.f);
                        mBrutalNpcStrafePose = std::abs(movementAngle) > strafeThreshold;
                        targetYaw = mBrutalNpcStrafePose ? 0.f : movementAngle;
                    }
                    else
                    {
                        mBrutalNpcMovementStopAge = std::min(.15f, mBrutalNpcMovementStopAge + duration);
                        if (mBrutalNpcMovementStopAge >= .15f)
                            targetYaw = 0.f;
                    }
                    const float delta = targetYaw - stats.getSideMovementAngle();
                    const float maxDelta = osg::PIf * duration * (2.5f - std::cos(delta));
                    stats.setSideMovementAngle(
                        stats.getSideMovementAngle() + std::clamp(delta, -maxDelta, maxDelta));
                }
            }
            else if (canMove)
            {
                float targetMovementAngle
                    = vec.y() >= 0 ? std::atan2(-vec.x(), vec.y()) : std::atan2(vec.x(), -vec.y());
                movementSettings.mIsStrafing = (stats.getDrawState() != MWMechanics::DrawState::Nothing || inwater)
                    && std::abs(targetMovementAngle) > osg::DegreesToRadians(60.0f);
                if (movementSettings.mIsStrafing)
                    targetMovementAngle = 0;
                float delta = targetMovementAngle - stats.getSideMovementAngle();
                float cosDelta = cosf(delta);

                if ((vec.y() < 0) == mIsMovingBackward)
                    movementSettings.mSpeedFactor
                        *= std::min(std::max(cosDelta, 0.f) + 0.3f, 1.f); // slow down when turn
                if (std::abs(delta) < osg::DegreesToRadians(20.0f))
                    mIsMovingBackward = vec.y() < 0;

                float maxDelta = osg::PIf * duration * (2.5f - cosDelta);
                delta = std::clamp(delta, -maxDelta, maxDelta);
                stats.setSideMovementAngle(stats.getSideMovementAngle() + delta);
                effectiveRotation += delta;
            }

            mAnimation->setLegsYawRadians(stats.getSideMovementAngle());
            const bool strafePose = dmNpcMeleeMovement ? mBrutalNpcStrafePose : movementSettings.mIsStrafing;
            if (dmNpcMeleeMovement && !dmMoving)
                stationaryDmPoseYaw = stats.getSideMovementAngle();
            else if (dmNpcMeleeMovement && strafePose)
                strafingDmPoseYaw = stats.getSideMovementAngle();
            if (stats.getDrawState() == MWMechanics::DrawState::Nothing || inwater)
                mAnimation->setUpperBodyYawRadians(stats.getSideMovementAngle() / 2);
            else
                mAnimation->setUpperBodyYawRadians(stats.getSideMovementAngle() / 4);
            if (smoothMovement && !isPlayer && !inwater)
                mAnimation->setUpperBodyYawRadians(mAnimation->getUpperBodyYawRadians() + mAnimation->getHeadYaw() / 2);
            if (Settings::game().mBrutalEnabled && !isPlayer && !inwater && std::abs(stats.mBrutalSqueezeYaw) > 0.001f
                && stats.getDrawState() == MWMechanics::DrawState::Nothing && !stats.getAiSequence().isInCombat()
                && !stats.isDead() && !stats.getKnockedDown())
            {
                mAnimation->setUpperBodyYawRadians(
                    std::clamp(mAnimation->getUpperBodyYawRadians() + stats.mBrutalSqueezeYaw,
                        -osg::DegreesToRadians(35.f), osg::DegreesToRadians(35.f)));
            }
            else if (!Settings::game().mBrutalEnabled)
                stats.mBrutalSqueezeYaw = 0.f;

            // Turning changes the speed factor and strafing, but not the gait maximum.
            speed = movementSettings.getSpeed(maxSpeed, kineticPlayer);
            if (kineticPlayer && !inwater && !flying && canMove)
            {
                // Dark Messiah picks a speed per pressed direction (slow backpedal, no
                // sideways sprint); vec is already the normalized local input.
                const int effective = gait != MWPhysics::PlayerKinetics::Gait_Stance
                    ? gait
                    : (isrunning ? MWPhysics::PlayerKinetics::Gait_Run : MWPhysics::PlayerKinetics::Gait_Walk);
                groundMotion = MWPhysics::PlayerKinetics::directionalMotion(effective, sneak, vec.x(), vec.y(),
                    stats.getAttribute(ESM::Attribute::Speed).getModified(), movementSettings.mSpeedFactor,
                    static_cast<float>(cls.getSkill(mPtr, ESM::Skill::Sneak)),
                    stats.getAttribute(ESM::Attribute::Agility).getModified(), forcedWalk);
                speed = groundMotion.mSpeed * movementSettings.mSpeedFactor;
            }
            mBrutalSprinting = (kineticPlayer || Settings::game().mBrutalSlide)
                && gait == MWPhysics::PlayerKinetics::Gait_Sprint && !sneak && !inwater && !flying && speed > 0.f
                && MWPhysics::PlayerKinetics::sprintDirection(vec.x(), vec.y());
            mBrutalCrouchSprinting = kineticPlayer && !forcedWalk
                && gait == MWPhysics::PlayerKinetics::Gait_Sprint && sneak && !inwater && !flying && speed > 0.f
                && MWPhysics::PlayerKinetics::sprintDirection(vec.x(), vec.y());
            if (kineticPlayer && !inwater && !flying && canMove)
            {
                vec.x() = groundMotion.mVelocityX * movementSettings.mSpeedFactor;
                vec.y() = groundMotion.mVelocityY * movementSettings.mSpeedFactor;
            }
            else
            {
                vec.x() *= speed;
                vec.y() *= speed;
            }
            // The physics channel retains the sprint's world momentum throughout a
            // slide. Movement input must neither steer it nor start a jumping attack.
            if (isPlayer && stats.mBrutalSlidePhase != 0)
            {
                vec = osg::Vec3f();
                mBrutalSprinting = false;
            mBrutalCrouchSprinting = false;
            }

            if (isKnockedOut() || isKnockedDown() || (isRecovery() && !isUpperBodyRecovery())
                || isScriptedAnimPlaying() || mBrutalNpcAction != BrutalNpcAction::None)
            {
                vec = osg::Vec3f();
                mBrutalSprinting = false;
            mBrutalCrouchSprinting = false;
            }

            CharacterState movestate = CharState_None;
            CharacterState idlestate = CharState_None;
            JumpingState jumpstate = JumpState_None;

            const MWWorld::Store<ESM::GameSetting>& gmst = world->getStore().get<ESM::GameSetting>();
            if (vec.x() != 0.f || vec.y() != 0.f)
            {
                // advance athletics
                if (isPlayer)
                {
                    if (inwater)
                    {
                        mSecondsOfSwimming += duration;
                        while (mSecondsOfSwimming > 1)
                        {
                            cls.skillUsageSucceeded(mPtr, ESM::Skill::Athletics, ESM::Skill::Athletics_SwimOneSecond);
                            mSecondsOfSwimming -= 1;
                        }
                    }
                    else if (isrunning && !sneak)
                    {
                        mSecondsOfRunning += duration;
                        while (mSecondsOfRunning > 1)
                        {
                            cls.skillUsageSucceeded(mPtr, ESM::Skill::Athletics, ESM::Skill::Athletics_RunOneSecond);
                            mSecondsOfRunning -= 1;
                        }
                    }
                }

                const auto& game = Settings::game();
                const bool brutalSprintDrains = isPlayer && mBrutalSprinting && brutalKineticPlayerMovement()
                    && (!game.mBrutalStamina || game.mBrutalStaminaSprint);
                const bool skipVanillaMovementFatigue = isPlayer && game.mBrutalEnabled
                    && ((game.mBrutalStamina && !game.mBrutalStaminaVanillaMovement) || brutalSprintDrains);
                if (!godmode && !skipVanillaMovementFatigue)
                {
                    // reduce fatigue
                    float fatigueLoss = 0.f;
                    static const float fFatigueRunBase = gmst.find("fFatigueRunBase")->mValue.getFloat();
                    static const float fFatigueRunMult = gmst.find("fFatigueRunMult")->mValue.getFloat();
                    static const float fFatigueSwimWalkBase = gmst.find("fFatigueSwimWalkBase")->mValue.getFloat();
                    static const float fFatigueSwimRunBase = gmst.find("fFatigueSwimRunBase")->mValue.getFloat();
                    static const float fFatigueSwimWalkMult = gmst.find("fFatigueSwimWalkMult")->mValue.getFloat();
                    static const float fFatigueSwimRunMult = gmst.find("fFatigueSwimRunMult")->mValue.getFloat();
                    static const float fFatigueSneakBase = gmst.find("fFatigueSneakBase")->mValue.getFloat();
                    static const float fFatigueSneakMult = gmst.find("fFatigueSneakMult")->mValue.getFloat();

                    if (cls.getEncumbrance(mPtr) <= cls.getCapacity(mPtr))
                    {
                        const float encumbrance = cls.getNormalizedEncumbrance(mPtr);
                        if (sneak)
                            fatigueLoss = fFatigueSneakBase + encumbrance * fFatigueSneakMult;
                        else
                        {
                            if (inwater)
                            {
                                if (!isrunning)
                                    fatigueLoss = fFatigueSwimWalkBase + encumbrance * fFatigueSwimWalkMult;
                                else
                                    fatigueLoss = fFatigueSwimRunBase + encumbrance * fFatigueSwimRunMult;
                            }
                            else if (isrunning)
                                fatigueLoss = fFatigueRunBase + encumbrance * fFatigueRunMult;
                        }
                    }
                    fatigueLoss *= duration;
                    fatigueLoss *= movementSettings.mSpeedFactor;
                    DynamicStat<float> fatigue = cls.getCreatureStats(mPtr).getFatigue();
                    fatigue.setCurrent(fatigue.getCurrent() - fatigueLoss, fatigue.getCurrent() < 0);
                    cls.getCreatureStats(mPtr).setFatigue(fatigue);
                }
            }

            // getCurrentSpeed multiplies the gait maximum by this fraction.
            // Report the requested direction, including backpedal and diagonal Shift.
            if (kineticPlayer && !inwater && !flying && canMove)
                movementSettings.mSpeedFactor = speed / maxSpeed;

            bool wasInJump = mInJump;
            mInJump = false;
            // Preserve buffered vertical input until physics consumes it. Most
            // actors have neither a vertical component nor a pending jump.
            const bool sneakJumpBlocked = isPlayer && (stats.mBrutalSlideBlocked || stats.mBrutalSlidePhase != 0);
            const bool checkJump = (!sneak || (isPlayer && !sneakJumpBlocked)) && !inwater && !flying && solid
                && (vec.z() != 0.f || movementSettings.mPosition[2] != 0.f);
            const float jumpHeight = checkJump ? cls.getJump(mPtr) : 0.f;
            if (jumpHeight <= 0.f)
            {
                vec.z() = 0.f;
                // Following code might assign some vertical movement regardless, need to reset this manually
                // This is used for jumping detection
                movementSettings.mPosition[2] = 0;
            }

            if (!inwater && !flying && solid)
            {
                // In the air (either getting up —ascending part of jump— or falling).
                if (!onground)
                {
                    mInJump = true;
                    jumpstate = JumpState_InAir;

                    static const float fJumpMoveBase = gmst.find("fJumpMoveBase")->mValue.getFloat();
                    static const float fJumpMoveMult = gmst.find("fJumpMoveMult")->mValue.getFloat();
                    float factor = fJumpMoveBase
                        + fJumpMoveMult * mPtr.getClass().getSkill(mPtr, ESM::Skill::Acrobatics) / 100.f;
                    factor = kineticPlayer ? 1.f : std::min(1.f, factor);
                    vec.x() *= factor;
                    vec.y() *= factor;
                    vec.z() = 0.0f;
                }
                // Started a jump.
                else if (mJumpState != JumpState_InAir && vec.z() > 0.f)
                {
                    if (isPlayer && !wasInJump && !sneak)
                        BrutalFootsteps::playJump(mPtr);
                    mInJump = true;
                    if (kineticPlayer || (vec.x() == 0 && vec.y() == 0))
                        vec.z() = jumpHeight;
                    else
                    {
                        osg::Vec3f lat(vec.x(), vec.y(), 0.0f);
                        lat.normalize();
                        vec = osg::Vec3f(lat.x(), lat.y(), 1.0f) * jumpHeight * 0.707f;
                    }
                }
            }

            if (!mInJump)
            {
                if (mJumpState == JumpState_InAir && !flying && solid && wasInJump)
                {
                    float height = cls.getCreatureStats(mPtr).land(isPlayer);
                    float healthLost = 0.f;
                    if (!inwater)
                        healthLost = getFallDamage(mPtr, height);

                    if (healthLost > 0.0f)
                    {
                        const float fatigueTerm = cls.getCreatureStats(mPtr).getFatigueTerm();

                        // inflict fall damages
                        if (!godmode)
                        {
                            DynamicStat<float> health = cls.getCreatureStats(mPtr).getHealth();
                            float realHealthLost = healthLost * (1.0f - 0.25f * fatigueTerm);
                            if (Settings::game().mBrutalEnabled)
                                realHealthLost = BrutalTtk::scaleHealthDamage(realHealthLost, mPtr, true);
                            health.setCurrent(health.getCurrent() - realHealthLost);
                            cls.getCreatureStats(mPtr).setHealth(health);
                            sndMgr->playSound3D(mPtr, ESM::RefId::stringRefId("Health Damage"), 1.0f, 1.0f);
                            if (isPlayer)
                                MWBase::Environment::get().getWindowManager()->activateHitOverlay(realHealthLost);
                        }

                        const float acrobaticsSkill = cls.getSkill(mPtr, ESM::Skill::Acrobatics);
                        if (healthLost > (acrobaticsSkill * fatigueTerm))
                        {
                            if (!godmode)
                                cls.getCreatureStats(mPtr).setKnockedDown(true);
                        }
                        else
                        {
                            // report acrobatics progression
                            if (isPlayer)
                                cls.skillUsageSucceeded(mPtr, ESM::Skill::Acrobatics, ESM::Skill::Acrobatics_Fall);
                        }
                    }

                    if (onground && !inwater)
                        if (auto* blood = MWRender::BrutalBlood::get())
                        {
                            blood->queueStep(mPtr, true);
                            blood->queueStep(mPtr, false);
                        }

                    if (mPtr.getClass().isNpc()
                        && !BrutalFootsteps::play(
                            mPtr, true, true, static_cast<BrutalFootsteps::Gait>(isPlayer ? mBrutalStepGait : 0)))
                    {
                        std::string_view sound;
                        osg::Vec3f pos(mPtr.getRefData().getPosition().asVec3());
                        if (world->isUnderwater(mPtr.getCell(), pos) || world->isWalkingOnWater(mPtr))
                            sound = "DefaultLandWater";
                        else if (onground)
                            sound = "DefaultLand";

                        if (!sound.empty())
                            sndMgr->playSound3D(mPtr, ESM::RefId::stringRefId(sound), 1.f, 1.f, MWSound::Type::Foot,
                                MWSound::PlayMode::NoPlayerLocal);
                    }
                }

                if (mAnimation->isPlaying(mCurrentJump))
                    jumpstate = JumpState_Landing;

                vec.z() = 0.0f;

                if (strafePose && (vec.x() != 0.f || vec.y() != 0.f))
                {
                    if (vec.x() > 0.0f)
                        movestate = (inwater ? (isrunning ? CharState_SwimRunRight : CharState_SwimWalkRight)
                                             : (sneak ? CharState_SneakRight
                                                      : (isrunning ? CharState_RunRight : CharState_WalkRight)));
                    else if (vec.x() < 0.0f)
                        movestate = (inwater
                                ? (isrunning ? CharState_SwimRunLeft : CharState_SwimWalkLeft)
                                : (sneak ? CharState_SneakLeft : (isrunning ? CharState_RunLeft : CharState_WalkLeft)));
                }
                else if (vec.length2() > 0.0f)
                {
                    if (vec.y() >= 0.0f)
                        movestate = (inwater ? (isrunning ? CharState_SwimRunForward : CharState_SwimWalkForward)
                                             : (sneak ? CharState_SneakForward
                                                      : (isrunning ? CharState_RunForward : CharState_WalkForward)));
                    else
                        movestate = (inwater
                                ? (isrunning ? CharState_SwimRunBack : CharState_SwimWalkBack)
                                : (sneak ? CharState_SneakBack : (isrunning ? CharState_RunBack : CharState_WalkBack)));
                }
                else
                {
                    // It seems only bipedal actors use turning animations.
                    // Also do not use turning animations in the first-person view and when sneaking.
                    if (!sneak && !isFirstPersonPlayer && isBiped)
                    {
                        if (effectiveRotation > 0.f)
                            movestate = inwater ? CharState_SwimTurnRight : CharState_TurnRight;
                        else if (effectiveRotation < 0.f)
                            movestate = inwater ? CharState_SwimTurnLeft : CharState_TurnLeft;
                    }
                }
            }

            if (turnToMovementDirection && !isFirstPersonPlayer && isBiped
                && (movestate == CharState_SwimRunForward || movestate == CharState_SwimWalkForward
                    || movestate == CharState_SwimRunBack || movestate == CharState_SwimWalkBack))
            {
                float swimmingPitch = mAnimation->getBodyPitchRadians();
                float targetSwimmingPitch = -mPtr.getRefData().getPosition().rot[0];
                float maxSwimPitchDelta = 3.0f * duration;
                swimmingPitch += std::clamp(targetSwimmingPitch - swimmingPitch, -maxSwimPitchDelta, maxSwimPitchDelta);
                mAnimation->setBodyPitchRadians(swimmingPitch);
            }
            else
                mAnimation->setBodyPitchRadians(0);

            if (inwater && isPlayer && !isFirstPersonPlayer && Settings::game().mSwimUpwardCorrection)
            {
                const float swimUpwardCoef = Settings::game().mSwimUpwardCoef;
                vec.z() = std::abs(vec.y()) * swimUpwardCoef;
                vec.y() *= std::sqrt(1.0f - swimUpwardCoef * swimUpwardCoef);
            }

            if (isBiped)
            {
                if (mTurnAnimationThreshold > 0)
                    mTurnAnimationThreshold -= duration;

                if (movestate == CharState_TurnRight || movestate == CharState_TurnLeft
                    || movestate == CharState_SwimTurnRight || movestate == CharState_SwimTurnLeft)
                {
                    mTurnAnimationThreshold = 0.05f;
                }
                else if (movestate == CharState_None && isTurning() && mTurnAnimationThreshold > 0)
                {
                    movestate = mMovementState;
                }
            }

            if (movestate != CharState_None)
            {
                clearAnimQueue();
                jumpstate = JumpState_None;
            }

            bool dmArmTailMove = false;
            if (isPlayer)
            {
                brutalPlayerStepMove = movestate;
                brutalPlayerStepGrounded = !mInJump && onground && !inwater && !flying;
                if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                {
                    MWRender::NpcAnimation::FirstPersonLocomotionInput dmInput;
                    dmInput.mValid = true;
                    dmInput.mCadence = groundMotion.mCadence;
                    dmInput.mStride = groundMotion.mStride;
                    const float rawX = movementSettings.mPosition[0];
                    const float rawY = movementSettings.mPosition[1];
                    dmInput.mMoveX = rawX;
                    dmInput.mMoveY = rawY;
                    dmInput.mHasMoveInput = (movestate != CharState_None)
                        && (std::abs(rawX) > 0.01f || std::abs(rawY) > 0.01f);
                    if (sneak)
                        dmInput.mGait = 3;
                    else if (mBrutalSprinting && rawY > 0.01f)
                        dmInput.mGait = 2;
                    else if (isrunning)
                        dmInput.mGait = 1;
                    else
                        dmInput.mGait = 0;
                    dmInput.mGrounded = !mInJump && onground && !inwater && !flying;
                    const bool attackOrCast = mUpperBodyState == UpperBodyState::AttackWindUp
                        || mUpperBodyState == UpperBodyState::AttackRelease
                        || mUpperBodyState == UpperBodyState::AttackEnd
                        || mUpperBodyState == UpperBodyState::Casting
                        || stats.getAttackingOrSpell();
                    dmInput.mActionBlocked = attackOrCast || mBrutalCombo != BrutalCombo::None
                        || stats.mBrutalSlidePhase != 0 || stats.mBrutalSlideBlocked || stats.mBrutalSlideBlend > 0.f
                        || stats.inPairedAnimation() || stats.mBrutalClinchBlendOut > 0.f
                        || stats.mBrutalCarryingObject || isKnockedDown() || isKnockedOut()
                        || isScriptedAnimPlaying();
                    dmInput.mBlocking = stats.mBrutalBlockRaised || stats.mBrutalParry;
                    dmInput.mCameraYaw = mPtr.getRefData().getPosition().rot[2];
                    dmInput.mCameraPitch = mPtr.getRefData().getPosition().rot[0];
                    npc->setFirstPersonLocomotionInput(dmInput);

                    // Keep first-person arm locomotion synchronized with the DM body's
                    // half-step tail and key-spam grace so arms do not snap back to idle
                    // and twitch on brief taps or rapid movement key spam.
                    int dmGait = 0;
                    int dmSector = 0;
                    if (movestate == CharState_None && dmInput.mGrounded && !dmInput.mActionBlocked
                        && npc->getDmBodyArmMoveState(dmGait, dmSector))
                    {
                        dmArmTailMove = true;
                        groundMotion.mCadence = npc->getLocomotionCadence();
                        const int s = dmSector & 7;
                        if (dmGait == 3) // Sneak
                            movestate = (s == 2) ? CharState_SneakLeft
                                : (s == 6)       ? CharState_SneakRight
                                : (s == 3 || s == 4 || s == 5) ? CharState_SneakBack
                                                               : CharState_SneakForward;
                        else if (dmGait == 0) // Walk
                            movestate = (s == 2) ? CharState_WalkLeft
                                : (s == 6)       ? CharState_WalkRight
                                : (s == 3 || s == 4 || s == 5) ? CharState_WalkBack
                                                               : CharState_WalkForward;
                        else // Run / Sprint
                        {
                            movestate = (s == 2) ? CharState_RunLeft
                                : (s == 6)       ? CharState_RunRight
                                : (s == 3 || s == 4 || s == 5) ? CharState_RunBack
                                                               : CharState_RunForward;
                            if (dmGait == 2 && s == 0)
                                mBrutalSprintTail = true;
                        }
                    }
                }
            }

            updateAnimQueue();
            if (!mAnimQueue.empty())
                idlestate = CharState_SpecialIdle;
            else if (sneak && !mInJump)
                idlestate = CharState_IdleSneak;
            else
                idlestate = CharState_Idle;

            if (inwater)
                idlestate = CharState_IdleSwim;

            if (!mSkipAnim)
            {
                // A paired sprint frees the left hand. Keep its displayed pose until
                // the next gait or idle is ready to blend it back onto the grip.
                std::optional<MWRender::Animation::ScopedDeferActiveGroupReset> sprintReset;
                const bool sprinting = (mBrutalSprinting || mBrutalSprintTail) && movestate == CharState_RunForward;
                if (sprinting != mBrutalSprintRequested && usesBrutalPairedWeapon())
                    sprintReset.emplace(*mAnimation);
                const bool forceWeapon = updateWeaponState();
                // Keep the planted stance while tracking a target. The fallback
                // turn rotates the pelvis under the bow, moving the nock and
                // arrow origin off the shot line. Actual steps still play.
                if ((movestate == CharState_TurnLeft || movestate == CharState_TurnRight)
                    && mUpperBodyState >= UpperBodyState::AttackWindUp && mUpperBodyState <= UpperBodyState::AttackEnd
                    && (mAnimation->hasNpcPairedFamily()
                        || (!isPlayer && ArcherTactics::supports(mWeaponTypeId)
                            && mAnimation->hasAnimation(CharacterBrutal::rangedSearchGroup(mWeaponTypeId)))))
                    movestate = CharState_None;
                refreshCurrentAnims(idlestate, movestate, jumpstate, forceWeapon);
                sprintReset.reset();
                updatePendingAdrenalineCounter(duration);
                updateBrutalNpcAction();
                updateBrutalShieldBlock(duration);
                updateIdleStormState(inwater);
            }

            if (isTurning())
            {
                if (duration > 0)
                {
                    float turnSpeed = std::min(1.5f, std::abs(rot.z()) / duration / static_cast<float>(osg::PI));
                    mAnimation->adjustSpeedMult(mCurrentMovement, turnSpeed);
                }
            }
            else if (mMovementState != CharState_None && mAdjustMovementAnimSpeed)
            {
                // Keep first-person DM sprint and scaled sneak arms on the shared cadence
                // even when high Speed/Sneak exceeds the leg IK stride envelope.
                if (dmArmTailMove
                    || ((mBrutalSprinting || sneak) && kineticPlayer && isFirstPersonPlayer && brutalDmFirstPerson()))
                    mAnimation->adjustSpeedMult(mCurrentMovement, groundMotion.mCadence);
                else
                {
                    // Vanilla caps the played animation speed.
                    const float maxSpeedMult = 10.f;
                    // Only retime the movement track, never a competing combat action.
                    const float speedMult = speed / mMovementAnimSpeed;
                    mAnimation->adjustSpeedMult(mCurrentMovement, std::min(maxSpeedMult, speedMult));
                    // Make sure the actual speed is the "expected" speed even though the animation is slower
                    if (isMovementAnimationControlled())
                        scale *= std::max(1.f, speedMult / maxSpeedMult);
                }
            }

            if (!mSkipAnim)
            {
                if (isPlayer)
                {
                    // During a slide the body reclines along the floor. Smoothly cap
                    // downward look pitch so the camera cannot pitch vertically down
                    // onto the supine torso and detach from the body, while leaving
                    // upward pitch, yaw and normal crouch/standing unrestricted.
                    const float slideMaxDownPitch = osg::DegreesToRadians(28.f);
                    const auto& slideStats = cls.getCreatureStats(mPtr);
                    const bool slidePitchPose = brutalDmFirstPerson() && !slideStats.isDead()
                        && slideStats.mBrutalSlideLow && slideStats.mBrutalSlidePhase != 0;
                    const float curPitch = mPtr.getRefData().getPosition().rot[0];
                    if (slidePitchPose)
                    {
                        const int phase = slideStats.mBrutalSlidePhase;
                        if (mBrutalSlidePitchPhase == 0)
                        {
                            mBrutalSlidePitchEntry = std::clamp(curPitch, slideMaxDownPitch, osg::PI_2f);
                            mBrutalSlidePitchLimit = mBrutalSlidePitchEntry;
                        }
                        if (phase == 3)
                        {
                            if (mBrutalSlidePitchPhase != 3)
                                mBrutalSlidePitchExitStart = mBrutalSlidePitchLimit;
                            const float u = std::clamp(mBrutalSlideExitAge / 0.36666667f, 0.f, 1.f);
                            const float s = u * u * (3.f - 2.f * u);
                            mBrutalSlidePitchLimit
                                = mBrutalSlidePitchExitStart + (osg::PI_2f - mBrutalSlidePitchExitStart) * s;
                        }
                        else
                        {
                            const float u = std::clamp(slideStats.mBrutalSlideBlend, 0.f, 1.f);
                            const float s = u * u * (3.f - 2.f * u);
                            mBrutalSlidePitchLimit
                                = mBrutalSlidePitchEntry + (slideMaxDownPitch - mBrutalSlidePitchEntry) * s;
                        }
                        mBrutalSlidePitchPhase = phase;
                    }
                    else
                    {
                        mBrutalSlidePitchPhase = 0;
                        if (mBrutalSlidePitchLimit < osg::PI_2f)
                        {
                            const float releaseRate = (osg::PI_2f - slideMaxDownPitch) / 0.30f;
                            mBrutalSlidePitchLimit
                                = std::min(osg::PI_2f, mBrutalSlidePitchLimit + std::max(duration, 0.f) * releaseRate);
                        }
                    }
                    if (mBrutalSlidePitchLimit < osg::PI_2f && curPitch + rot.x() > mBrutalSlidePitchLimit)
                        rot.x() = mBrutalSlidePitchLimit - curPitch;
                }
                if (isPlayer && (mGroundFinisher || mBackstab.mPhase == BrutalBackstabPhase::Executing
                        || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
                        || playerKnockdownRecovering))
                    rot = {};
                if (!isKnockedDown() && !isKnockedOut())
                {
                    if (rot != osg::Vec3f())
                        world->rotateObject(mPtr, rot, true);
                }
                else // avoid z-rotating for knockdown
                {
                    if (rot.x() != 0 && rot.y() != 0)
                    {
                        rot.z() = 0.0f;
                        world->rotateObject(mPtr, rot, true);
                    }
                }

                updateHeadTracking(duration);
            }

            movement = vec;
            movementSettings.mPosition[0] = movementSettings.mPosition[1] = 0;

            // Can't reset jump state (mPosition[2]) here in full; we don't know for sure whether the PhysicsSystem will
            // actually handle it in this frame due to the fixed minimum timestep used for the physics update. It will
            // be reset in PhysicsSystem::move once the jump is handled.
            if (movement.z() == 0.f)
                movementSettings.mPosition[2] = 0;
        }
        else if (cls.getCreatureStats(mPtr).isDead())
        {
            if (mDeathState != CharState_None && mAnimation && mAnimation->isRagdollPose()
                && !cls.getCreatureStats(mPtr).isDeathAnimationFinished())
                mBrutalSummonDeathElapsed += duration;
            // initial start of death animation for actors that started the game as dead
            // not done in constructor since we need to give scripts a chance to set the mSkipAnim flag
            if (!mSkipAnim && mDeathState != CharState_None && mCurrentDeath.empty())
            {
                // Fast-forward death animation to end for persisting corpses or corpses after end of death animation
                if (cls.isPersistent(mPtr) || cls.getCreatureStats(mPtr).isDeathAnimationFinished())
                    playDeath(1.f, mDeathState);
            }
        }

        // Sample the weapon clock across this frame. A seek or an interrupted
        // attack must never move the player through a skipped section.
        const bool spearStep = isPlayer && mWeaponTypeId == ESM::WeaponType::SpearTwoWide
            && !mSkipAnim && duration > 0.f && world->isFirstPerson() && brutalDmFirstPerson()
            && (mBrutalFast == BrutalFast::Attack || mUpperBodyState == UpperBodyState::AttackRelease)
            && world->isOnGround(mPtr) && !world->isSwimming(mPtr) && !world->isFlying(mPtr)
            && !isKnockedDown() && !isKnockedOut() && !isScriptedAnimPlaying();
        const float strideFrom = spearStep ? mAnimation->getCurrentTime(mCurrentWeapon) : -1.f;
        const float rushFrom = mBrutalCombo == BrutalCombo::Rush ? mAnimation->getCurrentTime("brutal_rush") : -1.f;
        const float npcActionFrom = mBrutalNpcAction != BrutalNpcAction::None
            ? mAnimation->getCurrentTime(mBrutalNpcActionGroup) : -1.f;
        if (npcActionFrom >= 0.f && !mSkipAnim && mBrutalNpcActionTiming.active())
            mAnimation->adjustSpeedMult(mBrutalNpcActionGroup, mBrutalNpcActionTiming.advance(duration));
        if (npcActionFrom >= 0.f && !mSkipAnim && mBrutalApproach.launched && !mBrutalApproach.planted)
        {
            // Stretch only the airborne section. Hold the plant until
            // physics confirms support, including frames with no Jolt tick.
            auto& leap = mBrutalApproach;
            leap.airTime += duration;
            if (world->isOnGround(mPtr) && cls.getCreatureStats(mPtr).mBrutalLeapLaunch.z() == 0.f)
            {
                // A new obstruction can intercept the body after takeoff. Only
                // abort if we landed far from both the planned spot and the target.
                const MWWorld::Ptr actionTarget = mBrutalNpcActionTarget.ptrOrEmpty();
                const bool nearTarget = !actionTarget.isEmpty()
                    && !actionTarget.getClass().getCreatureStats(actionTarget).isDead()
                    && getDistanceToBounds(mPtr, actionTarget) <= 135.f;
                if (!nearTarget && (mPtr.getRefData().getPosition().asVec3() - leap.landing).length2() > 72.f * 72.f)
                    cancelBrutalNpcAction();
                else
                {
                    leap.planted = true;
                    mAnimation->adjustSpeedMult(mBrutalNpcActionGroup, 1.f);
                }
            }
            else if (leap.airTime > leap.flight + .35f || world->isFlying(mPtr))
                cancelBrutalNpcAction();
            else
            {
                constexpr float plant = 20.f / 24.f;
                const float rate = leap.flight > 1e-4f ? (7.f / 24.f) / leap.flight : 1.f;
                mAnimation->adjustSpeedMult(mBrutalNpcActionGroup,
                    std::clamp((plant - npcActionFrom) / std::max(duration, .0001f), 0.f, rate));
            }
        }
        osg::Vec3f movementFromAnimation
            = mAnimation->runAnimation(mSkipAnim && !isScriptedAnimPlaying() ? 0.f : duration);
        if (playerKnockdownRecovering)
        {
            const bool playingStandUp = mAnimation->isPlaying("brutal_standup_front")
                || mAnimation->isPlaying("brutal_standup_back");
            if (!playingStandUp && !mAnimation->isRagdollRecovering() && !mAnimation->isRagdollPose())
                finishPlayerKnockdownRecovery();
        }
        // The retained flanking pose must not rotate a stationary attack's
        // authored root travel away from the actor's actual facing.
        if (stationaryDmPoseYaw != 0.f)
            movementFromAnimation = osg::Quat(-stationaryDmPoseYaw, osg::Vec3f(0, 0, 1)) * movementFromAnimation;
        if (!mSkipAnim && duration > 0.f && rushFrom >= 0.f)
            updateBrutalRushMotion(rushFrom, mAnimation->getCurrentTime("brutal_rush"));
        if (isPlayer && !cls.getCreatureStats(mPtr).isDead())
        {
            updateBrutalPlayerSteps(duration, brutalPlayerStepMove, brutalPlayerStepGrounded, groundMotion.mCadence);
            updateBrutalPlayerKick(duration);
        }

        if (mPtr.getClass().isActor() && !isScriptedAnimPlaying())
        {
            if (isMovementAnimationControlled())
            {
                if (duration != 0.f && movementFromAnimation != osg::Vec3f())
                {
                    movementFromAnimation /= duration;

                    // Ensure we're moving in the right general direction.
                    // In vanilla, all horizontal movement is taken from animations, even when moving diagonally (which
                    // doesn't have a corresponding animation). So to achieve diagonal movement, we have to rotate the
                    // movement taken from the animation to the intended direction.
                    //
                    // Note that while a complete movement animation cycle will have a well defined direction, no
                    // individual frame will, and therefore we have to determine the direction based on the currently
                    // playing cycle instead.
                    if (speed > 0.f)
                    {
                        // Side clips retain their authored +/-90-degree axis
                        // while the flanking pose yaw finishes blending out.
                        float animMovementAngle = getAnimationMovementDirection() + strafingDmPoseYaw;
                        float targetMovementAngle = std::atan2(-movement.x(), movement.y());
                        float diff = targetMovementAngle - animMovementAngle;
                        movementFromAnimation = osg::Quat(diff, osg::Vec3f(0, 0, 1)) * movementFromAnimation;
                    }

                    movement = movementFromAnimation;
                }
                else
                {
                    movement = osg::Vec3f();
                }
            }
            else if (mSkipAnim)
            {
                movement = osg::Vec3f();
            }

            if (mFloatToSurface && world->isSwimming(mPtr))
            {
                if (cls.getCreatureStats(mPtr).isDead()
                    || (!godmode
                        && cls.getCreatureStats(mPtr)
                                .getMagicEffects()
                                .getOrDefault(ESM::MagicEffect::Paralyze)
                                .getModifier()
                            > 0))
                {
                    movement.z() = 1.0;
                }
            }

            movement.x() *= scale;
            movement.y() *= scale;
            if (spearStep && strideFrom >= 0.f)
            {
                const float strideTo = mAnimation->getCurrentTime(mCurrentWeapon);
                const bool quick = mBrutalFast == BrutalFast::Attack;
                const std::string prefix = mCurrentWeapon + ": " + (quick ? mBrutalFastClip : "thrust");
                const float begin = mAnimation->getTextKeyTime(prefix + " plant");
                const float end = mAnimation->getTextKeyTime(prefix + " weight forward");
                if (begin >= 0.f && end > begin && strideTo > strideFrom && strideTo > begin && strideFrom < end)
                {
                    const auto weight = [=](float t) {
                        const float u = std::clamp((t - begin) / (end - begin), 0.f, 1.f);
                        return u * u * (3.f - 2.f * u);
                    };
                    // Normal actor locomotion resolves walls, other actors, and slopes.
                    movement.y() += (quick ? 18.f : 32.f) * (weight(strideTo) - weight(strideFrom)) / duration;
                }
            }
            if (mGroundFinisher)
            {
                movement = {};
                const float toImpact = mAnimation->getTextKeyTime(CharacterBrutal::sGroundFinisher + ": hit")
                    - mAnimation->getCurrentTime(CharacterBrutal::sGroundFinisher);
                if (toImpact > .06f && !mGroundFinisher->mVictim.ptrOrEmpty().isEmpty())
                {
                    const auto& feet = mPtr.getRefData().getPosition();
                    auto direction = mGroundFinisher->mContact - feet.asVec3();
                    direction.z() = 0.f;
                    const auto strike = mGroundFinisher->mStrikeOffset;
                    const float stanceDistance = strike ? std::clamp(std::hypot(strike->x(), strike->y()), 23.f, 74.f) : 42.f;
                    const float gap = direction.normalize() - stanceDistance;
                    if (std::abs(gap) > 2.f)
                    {
                        // Set the feet for the weapon's reach before the drive, on supported ground.
                        const auto ahead = feet.asVec3() + direction * std::clamp(gap, -18.f, 18.f);
                        const auto floor = world->getRayCasting()->castRay(ahead + osg::Z_AXIS * 14.f,
                            ahead - osg::Z_AXIS * 20.f, CharacterBrutal::sFinisherGround);
                        if (floor.mHit && floor.mHitNormal.z() >= .65f)
                        {
                            const osg::Quat toLocal(feet.rot[2], osg::Z_AXIS);
                            movement = (toLocal * direction) * std::clamp(gap * 7.f, -78.f, 165.f);
                        }
                    }
                }
            }
            if (mBrutalNpcAction != BrutalNpcAction::None)
            {
                movement = osg::Vec3f();
                if (!mSkipAnim && duration > 0.f && npcActionFrom >= 0.f && mAnimation->isPlaying(mBrutalNpcActionGroup))
                {
                    const float npcActionTo = mAnimation->getCurrentTime(mBrutalNpcActionGroup);
                    if (npcActionTo > npcActionFrom)
                    {
                        osg::Vec2f delta = CharacterBrutal::sampleBrutalNpcActionPos(mBrutalNpcAction, npcActionTo)
                            - CharacterBrutal::sampleBrutalNpcActionPos(mBrutalNpcAction, npcActionFrom);
                        if (!mBrutalNpcActionHit1Done && delta.y() > 0.f)
                            delta.y() *= mBrutalCounterStride;
                        if (mBrutalApproach.active())
                        {
                            const float advance = mBrutalApproach.travel(npcActionTo) - mBrutalApproach.travel(npcActionFrom);
                            const auto local = osg::Quat(mPtr.getRefData().getPosition().rot[2], osg::Z_AXIS)
                                * mBrutalApproach.direction;
                            delta.set(local.x() * advance, local.y() * advance);
                        }
                        if (isBrutalNpcActionOffensive() && delta.y() > 0.f)
                        {
                            const MWWorld::Ptr actionTarget = mBrutalNpcActionTarget.ptrOrEmpty();
                            if (!actionTarget.isEmpty() && !actionTarget.getClass().getCreatureStats(actionTarget).isDead())
                            {
                                const float dist = getDistanceToBounds(mPtr, actionTarget);
                                if (dist < 10.f)
                                    delta.y() = 0.f;
                                else if (dist < 26.f)
                                    delta.y() *= (dist - 10.f) / 16.f;
                            }
                        }
                        if (isBrutalNpcActionOffensive() && delta.length2() > 1e-6f)
                        {
                            // Authored attack travel must obey the same ledge
                            // safety as dodges. Recheck the next planted foot:
                            // the opponent can move/turn after action selection.
                            const auto& position = mPtr.getRefData().getPosition();
                            osg::Vec3f step(delta.x(), delta.y(), 0.f);
                            step = osg::Quat(position.rot[2], osg::Vec3f(0, 0, -1)) * step;
                            const float travel = step.normalize();
                            const auto half = world->getHalfExtents(mPtr);
                            const auto foot = position.asVec3()
                                + step * (travel + std::min(half.x(), half.y()) * .75f + 4.f);
                            const auto floor = world->getRayCasting()->castRay(
                                foot + osg::Z_AXIS * std::max(24.f, half.z() * 0.75f),
                                foot - osg::Z_AXIS * 48.f, CharacterBrutal::sFinisherGround);
                            if (!floor.mHit || floor.mHitNormal.z() < .5f
                                || world->isUnderwater(mPtr.getCell(), floor.mHitPos + osg::Z_AXIS * half.z()))
                                delta = {};
                        }
                        movement.x() = delta.x() / duration;
                        movement.y() = delta.y() / duration;
                    }
                }
            }
            world->queueMovement(mPtr, movement);
        }

        if (isPlayer && cls.isActor())
        {
            auto& st = cls.getCreatureStats(mPtr);
            const bool weaponStrike = mWeaponTypeId != ESM::WeaponType::Spell
                && (mUpperBodyState == UpperBodyState::AttackWindUp
                    || mUpperBodyState == UpperBodyState::AttackRelease
                    || mUpperBodyState == UpperBodyState::AttackEnd);
            st.mBrutalStrikeCommitted = !st.isDead()
                && (weaponStrike || mBrutalCombo != BrutalCombo::None || mGroundFinisher.has_value()
                    || mBackstab.mPhase != BrutalBackstabPhase::None
                    || mDaggerThrowStance.mPhase != BrutalDaggerThrowPhase::None
                    || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
                    || st.mBrutalSlideAttack);
            const bool meleeWeapon = mWeaponTypeId != ESM::WeaponType::Spell && !mWeapon.isEmpty()
                && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee;
            const bool windupCharged = mUpperBodyState == UpperBodyState::AttackWindUp
                && (mBrutalChargedHold || calculateWindUp() >= st.mPowerStrike.minimumStrength
                    || (usesBrutalStrikeSet() && mBrutalUseHeld >= brutalChargeThreshold()));
            const bool activeArmedSweep = mActiveStroke.mActive && !mActiveStroke.mPrimaryHitDone
                && !mActiveStroke.mFast && !mActiveStroke.mOffhand
                && mActiveStroke.mStrength >= st.mPowerStrike.minimumStrength;
            const bool releaseCharged = (mUpperBodyState == UpperBodyState::AttackRelease
                && (mAttackStrength >= st.mPowerStrike.minimumStrength
                    || (mAttackStrength < 0.f && calculateWindUp() >= st.mPowerStrike.minimumStrength)))
                || activeArmedSweep || st.mBrutalAdrenalineClashId != 0;
            const bool chargedMeleeIntent = meleeWeapon
                && !st.mPowerStrike.token.empty() && st.mPowerStrike.weapon.ptrOrEmpty() == mWeapon
                && !st.mBrutalFastStrike && !st.mBrutalOffhandStrike
                && (windupCharged || releaseCharged
                    || mBrutalFast == BrutalFast::TransitionHold
                    || mBrutalCombo == BrutalCombo::Rush
                    || mBrutalCombo == BrutalCombo::FallStrike
                    || st.mBrutalSlideAttack);
            st.mBrutalAdrenalineStrikeActive = !st.isDead() && chargedMeleeIntent;
            const bool kicking = mAnimation
                && (mAnimation->isPlaying("brutal_kick") || mAnimation->isPlaying("brutal_kick1h")
                    || mAnimation->isPlaying("brutal_kick1h_low"));
            st.mBrutalCombatAction = !st.isDead()
                && (st.mBrutalStrikeCommitted || mBrutalBlock != BrutalBlock::None || st.mBrutalBlockRequested
                    || st.mBrutalBlockRaised || st.mBrutalParry || st.mBrutalSlidePhase != 0 || kicking
                    || st.inPairedAnimation());
        }

        mSkipAnim = false;

        updateBrutalWallSweep(duration);
        mAnimation->enableHeadAnimation(!cls.getCreatureStats(mPtr).isDead());

        // Werewolf running sound logic
        if (isPlayer)
        {
            bool playWolfRun = false;
            if (movement != osg::Vec3f() && isMoving && mHitState == CharState_None)
            {
                if (mWeaponTypeId.empty() || mUpperBodyState == UpperBodyState::Unequipping)
                {
                    const NpcStats& stats = cls.getNpcStats(mPtr);
                    if (stats.isWerewolf() && !stats.isDead())
                    {
                        const bool sneaking = stats.getStance(MWMechanics::CreatureStats::Stance_Sneak);
                        const bool running = stats.getStance(MWMechanics::CreatureStats::Stance_Run);
                        playWolfRun = running && !sneaking && !world->isSwimming(mPtr);
                    }
                }
            }

            if (playWolfRun)
            {
                if (!sndMgr->getSoundPlaying(mPtr, wolfRun))
                    sndMgr->playSound3D(mPtr, wolfRun, 1.0f, 1.0f, MWSound::Type::Foot, MWSound::PlayMode::Loop);
            }
            else
            {
                if (sndMgr->getSoundPlaying(mPtr, wolfRun))
                    sndMgr->stopSound3D(mPtr, wolfRun);
            }
        }
    }

    void CharacterController::persistAnimationState() const
    {
        ESM::AnimationState& state = mPtr.getRefData().getAnimationState();

        state.mScriptedAnims.clear();
        for (AnimationQueue::const_iterator iter = mAnimQueue.begin(); iter != mAnimQueue.end(); ++iter)
        {
            // TODO: Probably want to presist lua animations too
            if (!iter->mScripted)
                continue;

            ESM::AnimationState::ScriptedAnimation anim;
            anim.mGroup = iter->mGroup;

            if (iter == mAnimQueue.begin() && mAnimation)
            {
                float complete;
                uint32_t loopcount;
                mAnimation->getInfo(anim.mGroup, &complete, nullptr, &loopcount);
                anim.mTime = complete;
                anim.mLoopCount = loopcount;
            }
            else
            {
                anim.mLoopCount = iter->mLoopCount;
                anim.mTime = 0.f;
            }

            state.mScriptedAnims.push_back(std::move(anim));
        }
    }

    void CharacterController::unpersistAnimationState()
    {
        const ESM::AnimationState& state = mPtr.getRefData().getAnimationState();

        if (!state.mScriptedAnims.empty())
        {
            clearAnimQueue();
            for (const ESM::AnimationState::ScriptedAnimation& animation : state.mScriptedAnims)
            {
                AnimationQueueEntry entry;
                entry.mGroup = animation.mGroup;
                entry.mLoopCount = static_cast<uint32_t>(
                    std::min<uint64_t>(animation.mLoopCount, std::numeric_limits<uint32_t>::max()));
                entry.mLooping = mAnimation->isLoopingAnimation(entry.mGroup);
                entry.mScripted = true;
                entry.mStartKey = "start";
                entry.mStopKey = "stop";
                entry.mSpeed = 1.f;
                entry.mTime = animation.mTime;
                if (animation.mAbsolute)
                {
                    const float start = mAnimation->getTextKeyTime(animation.mGroup + ": start");
                    const float stop = mAnimation->getTextKeyTime(animation.mGroup + ": stop");
                    // Missing text keys return -1. A replacement animation may also have an empty interval.
                    if (start >= 0.f && stop > start && std::isfinite(stop) && std::isfinite(animation.mTime))
                        entry.mTime = (std::clamp(animation.mTime, start, stop) - start) / (stop - start);
                    else
                        entry.mTime = 0.f;
                }

                mAnimQueue.push_back(std::move(entry));
            }

            playAnimQueue();
        }
    }

    void CharacterController::playBlendedAnimation(const std::string& groupname, const MWRender::AnimPriority& priority,
        int blendMask, bool autodisable, float speedmult, std::string_view start, std::string_view stop,
        float startpoint, uint32_t loops, bool loopfallback) const
    {
        if (mLuaAnimations)
            MWBase::Environment::get().getLuaManager()->playAnimation(mPtr, groupname, priority, blendMask, autodisable,
                speedmult, start, stop, startpoint, loops, loopfallback);
        else
            mAnimation->play(
                groupname, priority, blendMask, autodisable, speedmult, start, stop, startpoint, loops, loopfallback);
    }

    bool CharacterController::playGroup(std::string_view groupname, int mode, uint32_t count, bool scripted)
    {
        if (!mAnimation || !mAnimation->hasAnimation(groupname))
            return false;

        // We should not interrupt scripted animations with non-scripted ones
        if (isScriptedAnimPlaying() && !scripted)
            return true;

        bool looping = mAnimation->isLoopingAnimation(groupname);

        // If this animation is a looped animation that is already playing
        // and has not yet reached the end of the loop, allow it to continue animating with its existing loop count
        // and remove any other animations that were queued.
        // This emulates observed behavior from the original allows the script "OutsideBanner" to animate banners
        // correctly.
        if (!mAnimQueue.empty() && mAnimQueue.front().mGroup == groupname && looping
            && mAnimation->isPlaying(groupname))
        {
            float endOfLoop = mAnimation->getTextKeyTime(mAnimQueue.front().mGroup + ": loop stop");

            if (endOfLoop < 0) // if no Loop Stop key was found, use the Stop key
                endOfLoop = mAnimation->getTextKeyTime(mAnimQueue.front().mGroup + ": stop");

            if (endOfLoop > 0 && (mAnimation->getCurrentTime(mAnimQueue.front().mGroup) < endOfLoop))
            {
                mAnimQueue.resize(1);
                return true;
            }
        }

        // The loop count in vanilla is weird.
        // if played with a count of 0, all objects play exactly once from start to stop.
        // But if the count is x > 0, actors and non-actors behave differently. actors will loop
        // exactly x times, while non-actors will loop x+1 instead.
        if (mPtr.getClass().isActor() && count > 0)
            count--;

        AnimationQueueEntry entry;
        entry.mGroup = groupname;
        entry.mLoopCount = count;
        entry.mTime = 0.f;
        // "PlayGroup idle" is a special case, used to remove to stop scripted animations playing
        entry.mScripted = (scripted && groupname != "idle");
        entry.mLooping = looping;
        entry.mSpeed = 1.f;
        entry.mStartKey = ((mode == 2) ? "loop start" : "start");
        entry.mStopKey = "stop";

        bool playImmediately = false;

        if (mode != 0 || mAnimQueue.empty() || !isAnimPlaying(mAnimQueue.front().mGroup))
        {
            clearAnimQueue(scripted);

            playImmediately = true;
        }
        else
        {
            mAnimQueue.resize(1);
        }

        mAnimQueue.push_back(std::move(entry));

        if (playImmediately)
            playAnimQueue(mode == 2);

        return true;
    }

    bool CharacterController::playGroupLua(std::string_view groupname, float speed, std::string_view startKey,
        std::string_view stopKey, uint32_t loops, bool forceLoop)
    {
        // Note: In mwscript, "idle" is a special case used to clear the anim queue.
        // In lua we offer an explicit clear method instead so this method does not treat "idle" special.

        if (!mAnimation || !mAnimation->hasAnimation(groupname))
            return false;

        AnimationQueueEntry entry;
        entry.mGroup = groupname;
        // Note: MWScript gives one less loop to actors than non-actors.
        // But this is the Lua version. We don't need to reproduce this weirdness here.
        entry.mLoopCount = loops;
        entry.mStartKey = startKey;
        entry.mStopKey = stopKey;
        entry.mLooping = mAnimation->isLoopingAnimation(groupname) || forceLoop;
        entry.mScripted = true;
        entry.mSpeed = speed;
        entry.mTime = 0;

        if (mAnimQueue.size() > 1)
            mAnimQueue.resize(1);
        mAnimQueue.push_back(std::move(entry));

        if (mAnimQueue.size() == 1)
            playAnimQueue();

        return true;
    }

    void CharacterController::enableLuaAnimations(bool enable)
    {
        mLuaAnimations = enable;
    }

    void CharacterController::skipAnim()
    {
        mSkipAnim = true;
    }

    bool CharacterController::isScriptedAnimPlaying() const
    {
        // If the front of the anim queue is scripted, morrowind treats it as if it's
        // still playing even if it's actually done.
        if (!mAnimQueue.empty())
            return mAnimQueue.front().mScripted;

        return false;
    }

    bool CharacterController::isAnimPlaying(std::string_view groupName) const
    {
        if (mAnimation == nullptr)
            return false;
        return mAnimation->isPlaying(groupName);
    }

    bool CharacterController::isMovementAnimationControlled() const
    {
        if (mPtr == getPlayer() && brutalKineticPlayerMovement())
            return false;

        if ((mHitState != CharState_None && !isUpperBodyRecovery()) || mDeathState != CharState_None)
            return true;

        if (Settings::game().mPlayerMovementIgnoresAnimation && mPtr == getPlayer())
            return false;

        if (mInJump)
            return false;

        bool movementAnimationControlled = mIdleState != CharState_None;
        if (mMovementState != CharState_None)
            movementAnimationControlled = mMovementAnimationHasMovement;
        return movementAnimationControlled;
    }

    void CharacterController::clearAnimQueue(bool clearScriptedAnims)
    {
        // Do not interrupt scripted animations, if we want to keep them
        if (mAnimation && (!isScriptedAnimPlaying() || clearScriptedAnims) && !mAnimQueue.empty())
            mAnimation->disable(mAnimQueue.front().mGroup);

        if (clearScriptedAnims)
        {
            if (mAnimation)
                mAnimation->setPlayScriptedOnly(false);
            mAnimQueue.clear();
            return;
        }

        std::erase_if(mAnimQueue, [](const AnimationQueueEntry& entry) { return !entry.mScripted; });
    }

    void CharacterController::forceStateUpdate()
    {
        if (mPtr.getClass().isActor() && (mPtr.getClass().getCreatureStats(mPtr).inPairedAnimation()
                || !mPtr.getClass().getCreatureStats(mPtr).mBrutalClinchOpponent.ptrOrEmpty().isEmpty()))
            return; // Equipment/control refreshes must not replace a claimed paired animation.
        if (!mAnimation)
            return;
        if (mAdrenalineFinisher.mImpaled && mAnimation->isPlaying(CharacterBrutal::sImpaleSword))
            return; // Preserve an active impale finisher whose clip is still live.
        if (!Settings::game().mBrutalRagdoll && mPtr.getClass().getCreatureStats(mPtr).isDead()
            && mPtr.getClass().getCreatureStats(mPtr).isDeathAnimationFinished())
        {
            const auto saved = mPtr.getClass().getCreatureStats(mPtr).getDeathAnimation();
            playDeath(1.f, saved < 0 ? CharState_Death1 : static_cast<CharacterState>(CharState_Death1 + saved));
            return;
        }
        if (hasPhysicalDeath() && mPtr.getClass().getCreatureStats(mPtr).isDead()
            && (mPtr.getClass().isNpc() || (mAnimation && mAnimation->isRagdollPose())))
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            if (!mAnimation->isRagdollPose() && stats.isDeathAnimationFinished())
            {
                // Equipment/skeleton rebuilds restore the saved static corpse
                // pose; they neither restart a random death nor touch live
                // ragdoll pose ownership, history or physical motion.
                CharacterState death = mDeathState;
                if (death == CharState_None)
                {
                    const signed char saved = stats.getDeathAnimation();
                    death = saved < 0 ? CharState_Death1
                        : static_cast<CharacterState>(CharState_Death1 + saved);
                }
                playDeath(1.f, death);
            }
            return;
        }
        // A reload discarded the former set's clips even when the right-hand
        // item and combo option stayed the same. No action may outlive them.
        cancelGroundFinisher();
        cancelBackstab(false);
        cancelDaggerThrowStance(false, false);
        cancelAdrenalineFinisher();
        cancelBrutalCombo();
        cancelBrutalNpcAction();
        finalizeMeleeStroke(true);
        if (!Settings::game().mBrutalSlide
            || (mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf()))
            cancelBrutalSlide();
        clearAnimQueue();

        // A state refresh can keep the same animation sources (for example,
        // when changing combo options). Merely resetting the controller leaves
        // its old weapon clock alive: Animation::play would retain that group
        // when the next windup starts. End the interrupted action first, but
        // leave equipment attach/detach clips to their existing transition.
        if (mUpperBodyState > UpperBodyState::WeaponEquipped && !mCurrentWeapon.empty())
        {
            mAnimation->disable(mCurrentWeapon);
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                mAnimation->detachArrow();
        }
        mCanCast = false;
        mCastingScriptedSpell = false;
        resetTransientBrutalCombatState(true);
        setAttackingOrSpell(false);
        if (mUpperBodyState > UpperBodyState::WeaponEquipped)
            mUpperBodyState = UpperBodyState::WeaponEquipped;

        refreshCurrentAnims(mIdleState, mMovementState, mJumpState, true);

        if (mUpperBodyState == UpperBodyState::Equipping
            && (mCurrentWeapon.empty() || !mAnimation->getInfo(mCurrentWeapon)))
        {
            if (isWeaponOrToolType(mWeaponTypeId))
                mAnimation->showWeapons(true);
            mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
            mUpperBodyState = UpperBodyState::WeaponEquipped;
        }
        else if (mUpperBodyState == UpperBodyState::Unequipping
            && (mCurrentWeapon.empty() || !mAnimation->getInfo(mCurrentWeapon)))
        {
            mAnimation->showWeapons(false);
            mAnimation->showCarriedLeft(updateCarriedLeftVisible(ESM::RefId{}));
            mUpperBodyState = UpperBodyState::None;
            mWeaponTypeId = ESM::RefId{};
        }

        if (mDeathState != CharState_None)
        {
            playRandomDeath();
        }

        updateAnimQueue();

        mAnimation->runAnimation(0.f);
    }

    CharacterController::KillResult CharacterController::kill()
    {
        if (mDeathState == CharState_None)
        {
            cancelBrutalCombo();
            cancelBackstab(false);
            cancelDaggerThrowStance(false, false);
            cancelAdrenalineFinisher();
            cancelGroundFinisher();
            cancelBrutalNpcAction();
            cancelBrutalSlide();
            cancelBrutalPlayerKick();
            cancelBrutalWeaponWipe();
            finalizeMeleeStroke(true);
            resetTransientBrutalCombatState(true);
            resetBrutalGuardAndPairedState();
            auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            const osg::Vec3f deathPush = std::exchange(stats.mBrutalPlayerDeathPush, {});
            if (hasPhysicalDeath())
            {
                // Non-persistent references with zero health still go through
                // Started and JustFinished. Sample their endpoint like a persistent
                // corpse, then let the usual in-range restore fit the sleeping rig.
                // Simulating a live death from an unevaluated standing pose would
                // displace them before the player reaches the cell.
                if (mPtr != getPlayer() && isPlacedCorpse(mPtr) && mAnimation && !mAnimation->isRagdollPose())
                {
                    mFloatToSurface = false;
                    mDeathState = chooseRandomDeathState();
                    if (!mSkipAnim && !isScriptedAnimPlaying())
                        playDeath(1.f, mDeathState);
                    return Result_DeathAnimStarted;
                }
                // Capture the last evaluated pose before a death animation or
                // its idle/weapon resets can replace the rendered stance.
                // This base NPC death behavior also applies with enhancements
                // disabled; combat already delivered its native point impulse.
                const auto world = MWBase::Environment::get().getWorld();
                auto* playerAnimation = mPtr == getPlayer() ? dynamic_cast<MWRender::NpcAnimation*>(mAnimation) : nullptr;
                bool physical = mAnimation && mAnimation->isRagdollPose();
                if (!physical)
                {
                    try
                    {
                        if (playerAnimation)
                            playerAnimation->preparePlayerDeathPose();
                        physical = world->startNpcRagdoll(mPtr, deathPush);
                    }
                    catch (const std::exception& error)
                    {
                        Log(Debug::Warning) << "Death ragdoll rejected for " << mPtr.getCellRef().getRefId()
                            << ": " << error.what();
                    }
                    if (!physical && (mPtr == getPlayer() || !mPtr.getClass().isNpc()))
                    {
                        if (playerAnimation)
                            playerAnimation->restorePlayerDeathView();
                        if (mAnimation)
                            mAnimation->disable("brutal_backstabbed");
                        // A player or creature with an unsupported rig can still use the normal death animation.
                        playRandomDeath();
                        resetCurrentIdleState();
                        return Result_DeathAnimStarted;
                    }
                    if (!physical)
                    {
                        // Unsupported skeletons keep their current pose. Never
                        // substitute a canned death or retry every update.
                        if (mAnimation)
                        {
                            mAnimation->beginRagdollPose();
                            world->releaseNpcRagdollEquipment(mPtr);
                        }
                        Log(Debug::Warning) << "NPC death retained its current pose without a supported ragdoll: "
                            << mPtr.getCellRef().getRefId();
                    }
                }
                // Retain native Started -> JustFinished -> Finished reporting
                // for dying words, death counts, scripts and spell cleanup.
                mDeathState = CharState_Death1;
                mBrutalSummonDeathElapsed = 0.f;
                mIsSummonedAtDeath = MWBase::Environment::get().getMechanicsManager()->isSummonedCreature(mPtr);
                mCurrentDeath = deathStateToAnimGroup(mDeathState);
                stats.setDeathAnimation(0);
                resetCurrentMovementState();
                resetCurrentWeaponState();
                resetCurrentHitState();
                resetCurrentIdleState();
                resetCurrentJumpState();
                return Result_DeathAnimStarted;
            }
            if (mPtr == getPlayer())
            {
                const auto world = MWBase::Environment::get().getWorld();
                world->enableActorCollision(mPtr, true);
                if (auto* camera = world->getCamera())
                    camera->setPlayerDeathTime(std::nullopt);
                if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                    animation->restorePlayerDeathView();
            }
            playRandomDeath();
            resetCurrentIdleState();
            return Result_DeathAnimStarted;
        }

        MWMechanics::CreatureStats& cStats = mPtr.getClass().getCreatureStats(mPtr);
        // A ragdoll owns the pose immediately, but Actors must still receive
        // Started, then JustFinished exactly once for death counts, Died, spell
        // cleanup and corpse inventory. Never fast-forward the rendered pose.
        if (isAnimPlaying(mCurrentDeath) && !(mAnimation && mAnimation->isRagdollPose()))
            return Result_DeathAnimPlaying;
        // Let a slain summoned creature fall physically in ragdoll before finishing death
        // (which triggers VFX_Summon_End despawn and prevents looting during the fall).
        if (mAnimation && mAnimation->isRagdollPose() && !cStats.isDeathAnimationFinished()
            && mIsSummonedAtDeath && mBrutalSummonDeathElapsed < 1.5f)
            return Result_DeathAnimPlaying;
        if (!cStats.isDeathAnimationFinished())
        {
            cStats.setDeathAnimationFinished(true);
            return Result_DeathAnimJustFinished;
        }
        return Result_DeathAnimFinished;
    }

    void CharacterController::resurrect()
    {
        if (mDeathState == CharState_None)
            return;

        // Ordinary physical removal already ends pose ownership. Unsupported
        // skeletons have no PhysicsSystem body, so release their frozen pose
        // here as well before normal living animations resume.
        if (mAnimation)
            mAnimation->endRagdollPose();
        cancelBrutalNpcAction();
        cancelBrutalCombo();
        cancelBackstab(false);
        cancelDaggerThrowStance(false, false);
        cancelAdrenalineFinisher();
        cancelGroundFinisher();
        cancelBrutalSlide();
        cancelBrutalPlayerKick();
        cancelBrutalWeaponWipe();
        finalizeMeleeStroke(true);
        resetTransientBrutalCombatState(true);
        resetBrutalGuardAndPairedState();
        resetCurrentDeathState();
        mBrutalSummonDeathElapsed = 0.f;
        mIsSummonedAtDeath = false;
        if (mPtr.getClass().isActor())
            mPtr.getClass().getCreatureStats(mPtr).mBrutalDeferredDeathVoiceTicks = 0;
        mWeaponTypeId = ESM::RefId{};
        if (mPtr == getPlayer())
        {
            const auto world = MWBase::Environment::get().getWorld();
            world->enableActorCollision(mPtr, true);
            if (auto* camera = world->getCamera())
                camera->setPlayerDeathTime(std::nullopt);
            if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                animation->restorePlayerDeathView();
        }
    }

    void CharacterController::updateContinuousVfx() const
    {
        // Keeping track of when to stop a continuous VFX seems to be very difficult to do inside the spells code,
        // as it's extremely spread out (ActiveSpells, Spells, InventoryStore effects, etc...) so we do it here.

        // Stop any effects that are no longer active
        std::vector<std::string_view> effects = mAnimation->getLoopingEffects();

        for (std::string_view effectStr : effects)
        {
            auto effectId = ESM::RefId::deserializeText(effectStr);

            if (MWBase::Environment::get().getESMStore()->get<ESM::MagicEffect>().search(effectId)
                && (mPtr.getClass().getCreatureStats(mPtr).isDeathAnimationFinished()
                    || mPtr.getClass()
                            .getCreatureStats(mPtr)
                            .getMagicEffects()
                            .getOrDefault(MWMechanics::EffectKey(effectId))
                            .getMagnitude()
                        <= 0))
                mAnimation->removeEffect(effectStr);
        }
    }

    void CharacterController::updateMagicEffects() const
    {
        if (!mPtr.getClass().isActor())
            return;

        float light = mPtr.getClass()
                          .getCreatureStats(mPtr)
                          .getMagicEffects()
                          .getOrDefault(ESM::MagicEffect::Light)
                          .getMagnitude();
        mAnimation->setLightEffect(light);

        // If you're dead you don't care about whether you've started/stopped being a vampire or not
        if (mPtr.getClass().getCreatureStats(mPtr).isDead())
            return;

        bool vampire = mPtr.getClass()
                           .getCreatureStats(mPtr)
                           .getMagicEffects()
                           .getOrDefault(ESM::MagicEffect::Vampirism)
                           .getMagnitude()
            > 0.0f;
        mAnimation->setVampire(vampire);
    }

    void CharacterController::setVisibility(float visibility) const
    {
        if (!mAnimation)
            return;
        if (auto* actorAnim = dynamic_cast<MWRender::ActorAnimation*>(mAnimation))
            actorAnim->clearDetachedVisibility();

        float alpha = 1.f;

        // We should take actor's invisibility in account
        if (mPtr.getClass().isActor())
        {
            if (mPtr.getClass()
                    .getCreatureStats(mPtr)
                    .getMagicEffects()
                    .getOrDefault(ESM::MagicEffect::Invisibility)
                    .getModifier()) // Ignore base magnitude (see bug #3555).
            {
                if (mPtr == getPlayer())
                    alpha = 0.25f;
                else
                    alpha = 0.05f;
            }
            float chameleon = mPtr.getClass()
                                  .getCreatureStats(mPtr)
                                  .getMagicEffects()
                                  .getOrDefault(ESM::MagicEffect::Chameleon)
                                  .getMagnitude();
            if (chameleon)
            {
                alpha *= std::clamp(1.f - chameleon / 100.f, 0.25f, 0.75f);
            }
        }

        // TODO: implement a dithering shader rather than just change object transparency.
        mAnimation->setAlpha(visibility, alpha);
    }

    void CharacterController::setDetachedVisibility(
        float torsoVisibility, const MWWorld::DetachedFragmentValues& fragmentVisibilities) const
    {
        if (!mAnimation)
            return;
        auto* actorAnim = dynamic_cast<MWRender::ActorAnimation*>(mAnimation);
        if (!actorAnim)
        {
            setVisibility(torsoVisibility);
            return;
        }
        float magicAlpha = 1.f;
        if (mPtr.getClass().isActor())
        {
            if (mPtr.getClass()
                    .getCreatureStats(mPtr)
                    .getMagicEffects()
                    .getOrDefault(ESM::MagicEffect::Invisibility)
                    .getModifier())
                magicAlpha = (mPtr == getPlayer()) ? 0.25f : 0.05f;
            const float chameleon = mPtr.getClass()
                                        .getCreatureStats(mPtr)
                                        .getMagicEffects()
                                        .getOrDefault(ESM::MagicEffect::Chameleon)
                                        .getMagnitude();
            if (chameleon)
                magicAlpha *= std::clamp(1.f - chameleon / 100.f, 0.25f, 0.75f);
        }
        MWWorld::DetachedFragmentValues clamped;
        clamped.reserve(fragmentVisibilities.size());
        for (const auto& [frag, vis] : fragmentVisibilities)
            clamped.push_back({ frag, std::min(vis, magicAlpha) });
        actorAnim->setDetachedVisibility(std::min(torsoVisibility, magicAlpha), clamped);
    }

    std::string_view CharacterController::getMovementBasedAttackType() const
    {
        float* move = mPtr.getClass().getMovementSettings(mPtr).mPosition;
        if (std::abs(move[1]) > std::abs(move[0]) + 0.2f) // forward-backward
            return "thrust";
        if (std::abs(move[0]) > std::abs(move[1]) + 0.2f) // sideway
            return "slash";
        return "chop";
    }

    bool CharacterController::isRandomAttackAnimation(std::string_view group)
    {
        return (group == "attack1" || group == "swimattack1" || group == "attack2" || group == "swimattack2"
            || group == "attack3" || group == "swimattack3");
    }

    bool CharacterController::isAttackPreparing() const
    {
        return mUpperBodyState == UpperBodyState::AttackWindUp;
    }

    bool CharacterController::isCastingSpell() const
    {
        return mCastingScriptedSpell || mUpperBodyState == UpperBodyState::Casting;
    }

    bool CharacterController::isKnockedDown() const
    {
        const auto* playerAnim = mPtr == getPlayer()
            ? dynamic_cast<const MWRender::NpcAnimation*>(mAnimation) : nullptr;
        return mHitState == CharState_KnockDown || mHitState == CharState_SwimKnockDown
            || (playerAnim && playerAnim->hasPlayerDeathView() && !isDead());
    }

    bool CharacterController::isKnockedOut() const
    {
        return mHitState == CharState_KnockOut || mHitState == CharState_SwimKnockOut;
    }

    bool CharacterController::isTurning() const
    {
        return mMovementState == CharState_TurnLeft || mMovementState == CharState_TurnRight
            || mMovementState == CharState_SwimTurnLeft || mMovementState == CharState_SwimTurnRight;
    }

    bool CharacterController::isRecovery() const
    {
        return mHitState == CharState_Hit || mHitState == CharState_SwimHit;
    }

    bool CharacterController::isUpperBodyRecovery() const
    {
        if (!mAnimation || !isRecovery() || mPtr == getPlayer())
            return false;
        if (usesNpcMeleeRig())
            return mAnimation->getTextKeyTime(mCurrentHit + ": brutal upper body") >= 0.f;
        if (usesCreatureSpecials())
            return mCurrentHit != "brutal_parrybroken" && mCurrentHit != "knockdown"
                && !mCurrentHit.starts_with("brutal_push");
        return false;
    }

    bool CharacterController::isAttackingOrSpell() const
    {
        return mUpperBodyState != UpperBodyState::None && mUpperBodyState != UpperBodyState::WeaponEquipped;
    }

    bool CharacterController::isMissileAttackActive() const
    {
        const auto weaponClass = getWeaponType(mWeaponTypeId)->mWeaponClass;
        return (weaponClass == ESM::WeaponType::Ranged || weaponClass == ESM::WeaponType::Thrown)
            && (mUpperBodyState == UpperBodyState::AttackWindUp || mUpperBodyState == UpperBodyState::AttackRelease
                || mUpperBodyState == UpperBodyState::AttackEnd);
    }

    bool CharacterController::isSneaking() const
    {
        return mIdleState == CharState_IdleSneak || mMovementState == CharState_SneakForward
            || mMovementState == CharState_SneakBack || mMovementState == CharState_SneakLeft
            || mMovementState == CharState_SneakRight;
    }

    bool CharacterController::isRunning() const
    {
        return mMovementState == CharState_RunForward || mMovementState == CharState_RunBack
            || mMovementState == CharState_RunLeft || mMovementState == CharState_RunRight
            || mMovementState == CharState_SwimRunForward || mMovementState == CharState_SwimRunBack
            || mMovementState == CharState_SwimRunLeft || mMovementState == CharState_SwimRunRight;
    }

    void CharacterController::setAttackingOrSpell(bool attackingOrSpell) const
    {
        mPtr.getClass().getCreatureStats(mPtr).setAttackingOrSpell(attackingOrSpell);
    }

    void CharacterController::castSpell(const ESM::RefId& spellId, bool scriptedSpell)
    {
        setAttackingOrSpell(true);
        mCastingScriptedSpell = scriptedSpell;
        ActionSpell action = ActionSpell(spellId);
        action.prepare(mPtr);
    }

    void CharacterController::setAIAttackType(std::string_view attackType)
    {
        mAttackType = attackType;
        mPtr.getClass().getCreatureStats(mPtr).mBrutalAttackKind
            = attackType == "chop" ? 0 : attackType == "thrust" ? 2 : 1;
    }

    std::string_view CharacterController::getRandomAttackType()
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        float random = Misc::Rng::rollProbability(world->getPrng());
        if (random >= 2 / 3.f)
            return "thrust";
        if (random >= 1 / 3.f)
            return "slash";
        return "chop";
    }

    bool CharacterController::readyToPrepareAttack() const
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        return mBrutalNpcAction == BrutalNpcAction::None
            && !stats.inPairedAnimation() && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            && !stats.mBrutalBackstabVictim && !stats.mBrutalGroundFinisherVictim
            && !stats.mBrutalAdrenalineFinisherVictim
            && (mHitState == CharState_None || mHitState == CharState_Block)
            && mUpperBodyState <= UpperBodyState::WeaponEquipped;
    }

    bool CharacterController::readyToStartAttack() const
    {
        if (mBrutalNpcAction != BrutalNpcAction::None)
            return false;
        if (mHitState != CharState_None && mHitState != CharState_Block)
            return false;

        return mUpperBodyState == UpperBodyState::WeaponEquipped;
    }

    float CharacterController::getAttackStrength() const
    {
        return mAttackStrength;
    }

    bool CharacterController::getAttackingOrSpell() const
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        return stats.getAttackingOrSpell() && (!mBrutalAttackCancelled || mCastingScriptedSpell) && !stats.inPairedAnimation()
            && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty() && !stats.mBrutalClinchReleaseUse;
    }

    std::string_view CharacterController::getDesiredAttackType() const
    {
        return mPtr.getClass().getCreatureStats(mPtr).getAttackType();
    }

    void CharacterController::setActive(int active) const
    {
        if (mAnimation)
            mAnimation->setActive(active);
    }

    void CharacterController::setHeadTrackTarget(const MWWorld::ConstPtr& target)
    {
        mHeadTrackTarget = target;
    }

    void CharacterController::playSwishSound() const
    {
        static ESM::RefId weaponSwish = ESM::RefId::stringRefId("Weapon Swish");
        const ESM::RefId* soundId = &weaponSwish;
        float volume = 0.98f + mAttackStrength * 0.02f;
        float pitch = 0.75f + mAttackStrength * 0.4f;

        const MWWorld::Class& cls = mPtr.getClass();
        if (cls.isNpc() && cls.getNpcStats(mPtr).isWerewolf())
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const MWWorld::ESMStore& store = world->getStore();
            const ESM::Sound* sound = store.get<ESM::Sound>().searchRandom("WolfSwing", world->getPrng());
            if (sound)
                soundId = &sound->mId;
        }

        if (!soundId->empty())
            MWBase::Environment::get().getSoundManager()->playSound3D(mPtr, *soundId, volume, pitch);
    }

    float CharacterController::getAnimationMovementDirection() const
    {
        if (!mAnimation)
            return 0.f;
        switch (mMovementState)
        {
            case CharState_RunLeft:
            case CharState_SneakLeft:
            case CharState_SwimWalkLeft:
            case CharState_SwimRunLeft:
            case CharState_WalkLeft:
                return osg::PI_2f;
            case CharState_RunRight:
            case CharState_SneakRight:
            case CharState_SwimWalkRight:
            case CharState_SwimRunRight:
            case CharState_WalkRight:
                return -osg::PI_2f;
            case CharState_RunForward:
            case CharState_SneakForward:
            case CharState_SwimRunForward:
            case CharState_SwimWalkForward:
            case CharState_WalkForward:
                return mAnimation->getLegsYawRadians();
            case CharState_RunBack:
            case CharState_SneakBack:
            case CharState_SwimWalkBack:
            case CharState_SwimRunBack:
            case CharState_WalkBack:
                return mAnimation->getLegsYawRadians() - osg::PIf;
            default:
                return 0.0f;
        }
    }

    void CharacterController::updateHeadTracking(float duration)
    {
        if (!mAnimation->hasNode("Bip01 Head"))
            return;

        float zAngleRadians = 0.f;
        float xAngleRadians = 0.f;

        if (!mHeadTrackTarget.isEmpty())
        {
            // Solve the gaze from the underlying pose. Feeding last frame's hit
            // recoil into the smoothed yaw pulls the head back against the blow.
            if (auto* actor = dynamic_cast<MWRender::ActorAnimation*>(mAnimation))
                actor->ActorAnimation::restoreTransientPose();
            const osg::Vec3f headPos = mAnimation->getNodeWorldTransform("Bip01 Head")->getTrans();

            osg::Vec3f direction;
            if (const MWRender::Animation* anim = MWBase::Environment::get().getWorld()->getAnimation(mHeadTrackTarget))
            {
                if (const std::optional<osg::Matrixf> targetHead = anim->getHeadWorldTransform())
                    direction = targetHead->getTrans() - headPos;
                else
                    // no head node to look at, fall back to look at center of collision box
                    direction = MWBase::Environment::get().getWorld()->aimToTarget(mPtr, mHeadTrackTarget, false);
            }
            if (direction.normalize() >= 1e-3f)
            {
                if (!mPtr.getRefData().getBaseNode())
                    return;
                const osg::Vec3f actorDirection = mPtr.getRefData().getBaseNode()->getAttitude() * osg::Vec3f(0, 1, 0);

                zAngleRadians
                    = std::atan2(actorDirection.x(), actorDirection.y()) - std::atan2(direction.x(), direction.y());
                zAngleRadians = static_cast<float>(
                    Misc::normalizeAngle(zAngleRadians - mAnimation->getHeadYaw()) + mAnimation->getHeadYaw());
                const float clampedZ = std::clamp(direction.z(), -1.f, 1.f);
                zAngleRadians *= (1.f - clampedZ * clampedZ);
                xAngleRadians = std::asin(clampedZ);
            }
        }

        const float xLimit = osg::DegreesToRadians(40.f);
        const float zLimit = osg::DegreesToRadians(30.f);
        float zLimitOffset = mAnimation->getUpperBodyYawRadians();
        xAngleRadians = std::clamp(xAngleRadians, -xLimit, xLimit);
        zAngleRadians = std::clamp(zAngleRadians, -zLimit + zLimitOffset, zLimit + zLimitOffset);

        float factor = duration * 5;
        factor = std::min(factor, 1.f);
        xAngleRadians = (1.f - factor) * mAnimation->getHeadPitch() + factor * xAngleRadians;
        zAngleRadians = (1.f - factor) * mAnimation->getHeadYaw() + factor * zAngleRadians;

        mAnimation->setHeadPitch(xAngleRadians);
        mAnimation->setHeadYaw(zAngleRadians);
    }

    MWWorld::MovementDirectionFlags CharacterController::getSupportedMovementDirections() const
    {
        if (!mAnimation)
            return 0;
        using namespace std::string_view_literals;
        // There are fallbacks in the CharacterController::refreshMovementAnims for certain animations. Arrays below
        // represent them.
        constexpr std::array all = { ""sv };
        constexpr std::array walk = { "walk"sv };
        constexpr std::array swimWalk = { "swimwalk"sv, "walk"sv };
        constexpr std::array sneak = { "sneak"sv };
        constexpr std::array run = { "run"sv, "walk"sv };
        constexpr std::array swimRun = { "swimrun"sv, "run"sv, "walk"sv };
        constexpr std::array swim = { "swim"sv };
        switch (mMovementState)
        {
            case CharState_None:
            case CharState_SpecialIdle:
            case CharState_Idle:
            case CharState_IdleSwim:
            case CharState_IdleSneak:
                return mAnimation->getSupportedMovementDirections(all);
            case CharState_WalkForward:
            case CharState_WalkBack:
            case CharState_WalkLeft:
            case CharState_WalkRight:
                return mAnimation->getSupportedMovementDirections(walk);
            case CharState_SwimWalkForward:
            case CharState_SwimWalkBack:
            case CharState_SwimWalkLeft:
            case CharState_SwimWalkRight:
                return mAnimation->getSupportedMovementDirections(swimWalk);
            case CharState_RunForward:
            case CharState_RunBack:
            case CharState_RunLeft:
            case CharState_RunRight:
                return mAnimation->getSupportedMovementDirections(run);
            case CharState_SwimRunForward:
            case CharState_SwimRunBack:
            case CharState_SwimRunLeft:
            case CharState_SwimRunRight:
                return mAnimation->getSupportedMovementDirections(swimRun);
            case CharState_SneakForward:
            case CharState_SneakBack:
            case CharState_SneakLeft:
            case CharState_SneakRight:
                return mAnimation->getSupportedMovementDirections(sneak);
            case CharState_TurnLeft:
            case CharState_TurnRight:
                return mAnimation->getSupportedMovementDirections(all);
            case CharState_SwimTurnLeft:
            case CharState_SwimTurnRight:
                return mAnimation->getSupportedMovementDirections(swim);
            case CharState_Death1:
            case CharState_Death2:
            case CharState_Death3:
            case CharState_Death4:
            case CharState_Death5:
            case CharState_SwimDeath:
            case CharState_SwimDeathKnockDown:
            case CharState_SwimDeathKnockOut:
            case CharState_DeathKnockDown:
            case CharState_DeathKnockOut:
            case CharState_Hit:
            case CharState_SwimHit:
            case CharState_KnockDown:
            case CharState_KnockOut:
            case CharState_SwimKnockDown:
            case CharState_SwimKnockOut:
            case CharState_Block:
                return mAnimation->getSupportedMovementDirections(all);
        }
        return 0;
    }
}
