#include "creaturestats.hpp"

#include <algorithm>
#include <type_traits>

#include <components/esm3/actoridconverter.hpp>
#include <components/esm3/creaturestats.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/settings/values.hpp>

#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/player.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"

namespace MWMechanics
{
    CreatureStats::CreatureStats()
    {
        for (const ESM::Attribute& attribute : MWBase::Environment::get().getESMStore()->get<ESM::Attribute>())
        {
            mAttributes.emplace(attribute.mId, AttributeValue{});
        }
    }

    const AiSequence& CreatureStats::getAiSequence() const
    {
        return mAiSequence;
    }

    AiSequence& CreatureStats::getAiSequence()
    {
        return mAiSequence;
    }

    float CreatureStats::getFatigueTerm() const
    {
        float max = getFatigue().getModified();
        float current = getFatigue().getCurrent();

        float normalised = std::floor(max) == 0 ? 1 : std::max(0.0f, current / max);

        const MWWorld::Store<ESM::GameSetting>& gmst
            = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();

        static const float fFatigueBase = gmst.find("fFatigueBase")->mValue.getFloat();
        static const float fFatigueMult = gmst.find("fFatigueMult")->mValue.getFloat();

        return fFatigueBase - fFatigueMult * (1 - normalised);
    }

    const AttributeValue& CreatureStats::getAttribute(ESM::RefId id) const
    {
        return mAttributes.at(id);
    }

    const DynamicStat<float>& CreatureStats::getHealth() const
    {
        return mDynamic[0];
    }

    const DynamicStat<float>& CreatureStats::getMagicka() const
    {
        return mDynamic[1];
    }

    const DynamicStat<float>& CreatureStats::getFatigue() const
    {
        return mDynamic[2];
    }

    const Spells& CreatureStats::getSpells() const
    {
        return mSpells;
    }

    const ActiveSpells& CreatureStats::getActiveSpells() const
    {
        return mActiveSpells;
    }

    const MagicEffects& CreatureStats::getMagicEffects() const
    {
        return mMagicEffects;
    }

    int CreatureStats::getLevel() const
    {
        return mLevel;
    }

    Stat<int> CreatureStats::getAiSetting(AiSetting index) const
    {
        return mAiSettings[static_cast<std::underlying_type_t<AiSetting>>(index)];
    }

    const DynamicStat<float>& CreatureStats::getDynamic(int index) const
    {
        if (index < 0 || index > 2)
        {
            throw std::runtime_error("dynamic stat index is out of range");
        }
        return mDynamic[index];
    }

    Spells& CreatureStats::getSpells()
    {
        return mSpells;
    }

    ActiveSpells& CreatureStats::getActiveSpells()
    {
        return mActiveSpells;
    }

    MagicEffects& CreatureStats::getMagicEffects()
    {
        return mMagicEffects;
    }

    void CreatureStats::setAttribute(ESM::RefId id, float base)
    {
        AttributeValue current = getAttribute(id);
        current.setBase(base);
        setAttribute(id, current);
    }

    void CreatureStats::setAttribute(ESM::RefId id, const AttributeValue& value)
    {
        const AttributeValue& currentValue = mAttributes.at(id);

        if (value != currentValue)
        {
            mAttributes[id] = value;

            if (id == ESM::Attribute::Intelligence)
                recalculateMagicka();
            else if (id == ESM::Attribute::Strength || id == ESM::Attribute::Willpower || id == ESM::Attribute::Agility
                || id == ESM::Attribute::Endurance)
            {
                float strength = getAttribute(ESM::Attribute::Strength).getModified();
                float willpower = getAttribute(ESM::Attribute::Willpower).getModified();
                float agility = getAttribute(ESM::Attribute::Agility).getModified();
                float endurance = getAttribute(ESM::Attribute::Endurance).getModified();
                DynamicStat<float> fatigue = getFatigue();
                const float oldBase = fatigue.getBase();
                const float oldMod = fatigue.getModifier();
                const float oldMax = fatigue.getModified();
                const float newBase = std::max(0.f, strength + willpower + agility + endurance);
                const float externalMod = oldMod - mBrutalFortifyFatigueBonus;
                const float newBrutalBonus = (oldBase > 0.f && mBrutalFortifyFatigueBonus > 0.f)
                    ? newBase * (mBrutalFortifyFatigueBonus / oldBase)
                    : mBrutalFortifyFatigueBonus;
                const float newMod = externalMod + newBrutalBonus;
                mBrutalFortifyFatigueBonus = newBrutalBonus;
                fatigue.setBase(newBase);
                fatigue.setModifier(newMod);
                const bool brutalExhausted
                    = Settings::game().mBrutalEnabled && Settings::game().mBrutalStamina && mBrutalStamina.mExhausted;
                if (mBrutalFortifyFatigueBonus > 0.f && oldMax > 0.f)
                {
                    if (fatigue.getCurrent() > 0.f)
                    {
                        const float newMax = fatigue.getModified();
                        if (!brutalExhausted || newMax < oldMax)
                            fatigue.setCurrent(newMax * (fatigue.getCurrent() / oldMax), false, true);
                    }
                }
                else
                {
                    const float currentToBaseRatio = oldBase > 0.f ? (fatigue.getCurrent() / oldBase) : 0.f;
                    const float scaled = newBase * currentToBaseRatio;
                    if (!brutalExhausted || scaled < fatigue.getCurrent())
                        fatigue.setCurrent(scaled, false, true);
                }
                setFatigue(fatigue);
            }
        }
    }

    void CreatureStats::setHealth(const DynamicStat<float>& value)
    {
        setDynamic(0, value);
    }

    void CreatureStats::setMagicka(const DynamicStat<float>& value)
    {
        setDynamic(1, value);
    }

    void CreatureStats::setFatigue(const DynamicStat<float>& value)
    {
        setDynamic(2, value);
    }

    void CreatureStats::setDynamic(int index, const DynamicStat<float>& value)
    {
        if (index < 0 || index > 2)
            throw std::runtime_error("dynamic stat index is out of range");

        const float previousHealth = index == 0 ? mDynamic[0].getCurrent() : 0.f;
        mDynamic[index] = value;
        if (index == 0 && !mDead && mWristWound.active() && mDynamic[0].getCurrent() > 1.f)
            mDynamic[0].setCurrent(1.f);
        // Synchronize on the main-thread stat write, including Lua's queued
        // changes and Restore Fatigue. Read-only queries must not change it.
        if (index == 2)
        {
            if (Settings::game().mBrutalEnabled && Settings::game().mBrutalStamina)
                BrutalStamina::updateExhaustion(mBrutalStamina, value.getCurrent(), value.getBase());
            else
                mBrutalStamina.mExhausted = false;
        }

        if (index == 0 && mDynamic[index].getCurrent() < 1)
        {
            if (!mDead && mBrutalAdrenalineFinisherVictim && mBrutalAdrenalineFinisherVictimLethal)
            {
                // The dagger has landed. The throat reaction releases this lock
                // just before delivering the final hit and handing off to ragdoll.
                mDynamic[index].setCurrent(1.f);
                return;
            }
            if (!mDead && mBrutalDeferOnStrikeLethal)
            {
                // Hold instant on-strike magic deaths at 1 HP for one frame so the
                // matching weapon HitAction owns ragdoll impulse, blood and dismemberment.
                if (!mBrutalDeferredOnStrikeKill)
                {
                    mBrutalDeferredOnStrikeHealth = std::max(1.f, previousHealth);
                    mBrutalDeferredOnStrikeKill = true;
                    mBrutalDeferredOnStrikeTicks = 2;
                }
                mDynamic[index].setCurrent(1.f);
                return;
            }
            if (!mDead)
                mTimeOfDeath = MWBase::Environment::get().getWorld()->getTimeStamp();

            mDead = true;
            mPowerStrike = {};
            mBrutalPowerCounter = {};
            mBrutalAdrenalineEffectActive = false;

            mDynamic[index].setCurrent(0);
        }
    }

    void CreatureStats::setLevel(int level)
    {
        mLevel = level;
    }

    void CreatureStats::setAiSetting(AiSetting index, Stat<int> value)
    {
        mAiSettings[static_cast<std::underlying_type_t<AiSetting>>(index)] = value;
    }

    void CreatureStats::setAiSetting(AiSetting index, int base)
    {
        Stat<int> stat = getAiSetting(index);
        stat.setBase(base);
        setAiSetting(index, stat);
    }

    bool CreatureStats::isParalyzed() const
    {
        if (MWBase::World* world = MWBase::Environment::get().getWorld(); world && world->getGodModeState())
        {
            const MWWorld::Ptr player = world->getPlayerPtr();
            if (!player.isEmpty() && this == &player.getClass().getCreatureStats(player))
                return false;
        }

        return mMagicEffects.getOrDefault(ESM::MagicEffect::Paralyze).getMagnitude() > 0;
    }

    bool CreatureStats::isDead() const
    {
        return mDead;
    }

    bool CreatureStats::isDeathAnimationFinished() const
    {
        return mDeathAnimationFinished;
    }

    void CreatureStats::setDeathAnimationFinished(bool finished)
    {
        mDeathAnimationFinished = finished;
    }

    void CreatureStats::notifyDied()
    {
        mDied = true;
    }

    bool CreatureStats::hasDied() const
    {
        return mDied;
    }

    void CreatureStats::clearHasDied()
    {
        mDied = false;
    }

    bool CreatureStats::hasBeenMurdered() const
    {
        return mMurdered;
    }

    void CreatureStats::notifyMurder()
    {
        mMurdered = true;
    }

    void CreatureStats::clearHasBeenMurdered()
    {
        mMurdered = false;
    }

    void CreatureStats::resurrect()
    {
        if (mDead)
        {
            resetBrutalCombatState();
            mDynamic[0].setCurrent(mDynamic[0].getBase());
            mDead = false;
            mDeathAnimationFinished = false;
        }
    }

    bool CreatureStats::hasCommonDisease() const
    {
        return mSpells.hasCommonDisease();
    }

    bool CreatureStats::hasBlightDisease() const
    {
        return mSpells.hasBlightDisease();
    }

    int CreatureStats::getFriendlyHits() const
    {
        return mFriendlyHits;
    }

    void CreatureStats::friendlyHit()
    {
        ++mFriendlyHits;
    }

    void CreatureStats::resetFriendlyHits()
    {
        mFriendlyHits = 0;
    }

    bool CreatureStats::hasTalkedToPlayer() const
    {
        return mTalkedTo;
    }

    void CreatureStats::talkedToPlayer()
    {
        mTalkedTo = true;
    }

    bool CreatureStats::isAlarmed() const
    {
        return mAlarmed;
    }

    void CreatureStats::setAlarmed(bool alarmed)
    {
        mAlarmed = alarmed;
    }

    bool CreatureStats::getAttacked() const
    {
        return mAttacked;
    }

    void CreatureStats::setAttacked(bool attacked)
    {
        mAttacked = attacked;
    }

    float CreatureStats::getEvasion() const
    {
        float evasion = (getAttribute(ESM::Attribute::Agility).getModified() / 5.0f)
            + (getAttribute(ESM::Attribute::Luck).getModified() / 10.0f);
        evasion *= getFatigueTerm();
        evasion += std::min(100.f, mMagicEffects.getOrDefault(ESM::MagicEffect::Sanctuary).getMagnitude());

        return evasion;
    }

    void CreatureStats::setLastHitObject(const ESM::RefId& objectid)
    {
        mLastHitObject = objectid;
    }

    void CreatureStats::clearLastHitObject()
    {
        mLastHitObject = ESM::RefId();
    }

    const ESM::RefId& CreatureStats::getLastHitObject() const
    {
        return mLastHitObject;
    }

    void CreatureStats::setLastHitAttemptObject(const ESM::RefId& objectid)
    {
        mLastHitAttemptObject = objectid;
    }

    void CreatureStats::clearLastHitAttemptObject()
    {
        mLastHitAttemptObject = ESM::RefId();
    }

    const ESM::RefId& CreatureStats::getLastHitAttemptObject() const
    {
        return mLastHitAttemptObject;
    }

    void CreatureStats::setHitAttemptActor(ESM::RefNum actor)
    {
        mHitAttemptActor = actor;
    }

    ESM::RefNum CreatureStats::getHitAttemptActor() const
    {
        return mHitAttemptActor;
    }

    void CreatureStats::addToFallHeight(float height)
    {
        mFallHeight += height;
    }

    float CreatureStats::getFallHeight() const
    {
        return mFallHeight;
    }

    float CreatureStats::land(bool isPlayer)
    {
        if (isPlayer)
            MWBase::Environment::get().getWorld()->getPlayer().setJumping(false);

        float height = mFallHeight;
        mFallHeight = 0;
        return height;
    }

    void CreatureStats::recalculateMagicka()
    {
        auto world = MWBase::Environment::get().getWorld();
        float intelligence = getAttribute(ESM::Attribute::Intelligence).getModified();

        float base = 1.f;
        const auto& player = world->getPlayerPtr();
        if (this == &player.getClass().getCreatureStats(player))
            base = world->getStore().get<ESM::GameSetting>().find("fPCbaseMagickaMult")->mValue.getFloat();
        else
            base = world->getStore().get<ESM::GameSetting>().find("fNPCbaseMagickaMult")->mValue.getFloat();

        float magickaFactor = base
            + mMagicEffects.getOrDefault(EffectKey(ESM::MagicEffect::FortifyMaximumMagicka)).getMagnitude() * 0.1f;

        DynamicStat<float> magicka = getMagicka();
        float currentToBaseRatio = magicka.getBase() > 0 ? magicka.getCurrent() / magicka.getBase() : 0;
        magicka.setBase(magickaFactor * intelligence);
        magicka.setCurrent(magicka.getBase() * currentToBaseRatio, false, true);
        setMagicka(magicka);
    }

    void CreatureStats::setKnockedDown(bool value)
    {
        mKnockdown = value;
        if (!value) // Resets the "OverOneFrame" flag
            setKnockedDownOverOneFrame(false);
    }

    bool CreatureStats::getKnockedDown() const
    {
        return mKnockdown;
    }

    void CreatureStats::setKnockedDownOneFrame(bool value)
    {
        mKnockdownOneFrame = value;
    }

    bool CreatureStats::getKnockedDownOneFrame() const
    {
        return mKnockdownOneFrame;
    }

    void CreatureStats::setKnockedDownOverOneFrame(bool value)
    {
        mKnockdownOverOneFrame = value;
    }
    bool CreatureStats::getKnockedDownOverOneFrame() const
    {
        return mKnockdownOverOneFrame;
    }

    void CreatureStats::setHitRecovery(bool value)
    {
        mHitRecovery = value;
    }

    bool CreatureStats::getHitRecovery() const
    {
        return mHitRecovery;
    }

    void CreatureStats::setBlock(bool value)
    {
        mBlock = value;
    }

    bool CreatureStats::getBlock() const
    {
        return mBlock;
    }

    bool CreatureStats::getMovementFlag(Flag flag) const
    {
        return (mMovementFlags & flag) != 0;
    }

    void CreatureStats::setMovementFlag(Flag flag, bool state)
    {
        if (state)
            mMovementFlags |= flag;
        else
            mMovementFlags &= ~flag;
    }

    bool CreatureStats::getStance(Stance flag) const
    {
        switch (flag)
        {
            case Stance_Run:
                return getMovementFlag(Flag_Run) || getMovementFlag(Flag_ForceRun);
            case Stance_Sneak:
                return getMovementFlag(Flag_Sneak) || getMovementFlag(Flag_ForceSneak);
            default:
                return false;
        }
    }

    DrawState CreatureStats::getDrawState() const
    {
        return mDrawState;
    }

    void CreatureStats::setDrawState(DrawState state)
    {
        mDrawState = mWristWound.active() ? DrawState::Nothing : state;
    }

    void CreatureStats::writeState(ESM::CreatureStats& state) const
    {
        for (const auto& [attribute, value] : mAttributes)
            value.writeState(state.mAttributes[attribute]);

        for (size_t i = 0; i < state.mDynamic.size(); ++i)
            mDynamic[i].writeState(state.mDynamic[i]);

        state.mTradeTime = mLastRestock.toEsm();
        state.mGoldPool = mGoldPool;

        state.mDead = mDead;
        state.mDeathAnimationFinished = mDeathAnimationFinished;
        state.mDied = mDied;
        state.mMurdered = mMurdered;
        // The vanilla engine does not store friendly hits in the save file. Since there's no other mechanism
        // that ever resets the friendly hits (at least not to my knowledge) this should be regarded a feature
        // rather than a bug.
        // state.mFriendlyHits = mFriendlyHits;
        state.mTalkedTo = mTalkedTo;
        state.mAlarmed = mAlarmed;
        state.mAdrenalineArrestCombat = mBrutalAdrenalineArrestCombat;
        state.mAdrenalineEffectActive = mBrutalAdrenalineEffectActive;
        state.mWristWound = mWristWound;
        state.mBrutalFleeUntil = mBrutalFleeUntil;
        state.mBrutalFortifyFatigueBonus = mBrutalFortifyFatigueBonus;
        state.mBrutalStaminaExhausted = mBrutalStamina.mExhausted;
        state.mBrutalInstantRestores = mBrutalStamina.mInstantRestores;
        state.mBrutalDroppedGear.clear();
        state.mBrutalDroppedGear.reserve(mBrutalDroppedGear.size());
        for (const auto& entry : mBrutalDroppedGear)
            state.mBrutalDroppedGear.push_back({ entry.mItem, static_cast<int32_t>(entry.mSlot), entry.mDroppedAt });
        state.mAttacked = mAttacked;
        // TODO: rewrite. does this really need 3 separate bools?
        state.mKnockdown = mKnockdown;
        state.mKnockdownOneFrame = mKnockdownOneFrame;
        state.mKnockdownOverOneFrame = mKnockdownOverOneFrame;
        state.mHitRecovery = mHitRecovery;
        state.mBlock = mBlock;
        state.mMovementFlags = mMovementFlags;
        state.mFallHeight = mFallHeight; // TODO: vertical velocity (move from PhysicActor to CreatureStats?)
        state.mLastHitObject = mLastHitObject;
        state.mLastHitAttemptObject = mLastHitAttemptObject;
        state.mRecalcDynamicStats = false;
        state.mDrawState = static_cast<int>(mDrawState);
        state.mLevel = mLevel;
        state.mDeathAnimation = mDeathAnimation;
        state.mTimeOfDeath = mTimeOfDeath.toEsm();
        // state.mHitAttemptActorId = mHitAttemptActorId;

        mSpells.writeState(state.mSpells);
        mActiveSpells.writeState(state.mActiveSpells);
        mAiSequence.writeState(state.mAiSequence);
        mMagicEffects.writeState(state.mMagicEffects);

        state.mSummonedCreatures = mSummonedCreatures;

        state.mHasAiSettings = true;
        for (size_t i = 0; i < state.mAiSettings.size(); ++i)
            mAiSettings[i].writeState(state.mAiSettings[i]);

        state.mMissingACDT = false;
    }

    void CreatureStats::resetBrutalCombatState()
    {
        // Presentation, live action ownership and timestamps belong to the old
        // actor life/scene. Keep Lua configuration (gait and clinch policy).
        mBrutalStamina = {};
        mBrutalHitReaction = {};
        mBrutalNpcLeapDrop.reset();
        mBrutalLeapLaunch = {};
        mBrutalNextApproach = mBrutalLeapReservedUntil = 0.;
        mBrutalMissileAimed = mBrutalMissileGuard = false;
        mBrutalMissileReadyAt = 0.;
        mBrutalCounterPhase = 0;
        mBrutalCounterRequests = mBrutalCounterStarts = mBrutalCounterCancellations = 0;
        mBrutalTargetPassive = 0.f;
        mBrutalPlayerDeathPush = {};
        mBrutalDeferOnStrikeLethal = mBrutalDeferredOnStrikeKill = false;
        mBrutalDeferredOnStrikeTicks = 0;
        mBrutalDeferredOnStrikeHealth = 0.f;
        mBrutalDeferredOnStrikeAttacker = {};
        mBrutalKillFromPowered = mBrutalKillFromGroundFinisher = false;
        mBrutalWoundedFall = {};
        mBrutalWoundedFallAttacker = {};
        mWristWound = {};
        mBrutalFleeUntil = 0.0;
        mBrutalAiFleeing = false;
        mBrutalLastMoveWorld = {};
        mBrutalBackstabTarget = {};
        mBrutalBackstabPhase = 0;
        mBrutalBackstabVictim = mBrutalSilentBackstab = mBrutalSuppressDeathCry = false;
        mBrutalLastSawPlayerAt = -1e9;
        mBrutalLastKnownPlayerPos = {};
        mBrutalHasLastKnownPlayerPos = false;
        mBrutalLastHitFromPlayerDir = {};
        mBrutalLastHitFromPlayerAt = -1e9;
        mBrutalLastHitPlayerAt = -1e9;
        mBrutalBlindCombatActive = false;
        mBrutalAttackStealthActive = false;
        mBrutalAttackInitiatedInvisible = false;
        mBrutalAttackStealthAt = -1e9;
        mBrutalGroundFinisherVictim = false;
        mBrutalRushing = false;
        mBrutalRushJumpSpeedCap = -1.f;
        mBrutalSlideImpactStop = false;
        mBrutalSlideEntryMultiplier = 1.15f;
        mBrutalSlideBrakeScale = 1.f;
        mBrutalBackstabEyeLift = 0.f;
        mPowerStrike = {};
        mLastConsumedPowerStrikeToken.clear();
        mBrutalPowerCounter = {};
        mBrutalAdrenalineEffectActive = false;
        // Paired actions and their receipts belong to the old live scene, never
        // to a saved actor. Lua reconfigures the supported player rig after load.
        mBrutalGrab = GrabPhase::None;
        mBrutalGrabber = {};
        mBrutalClinchActive = mBrutalClinchReleaseUse = false;
        mBrutalClinchBlendOut = 0.f;
        mBrutalClinchOpponent = {};
        mBrutalClinchId = mBrutalClinchLastResultId = 0;
        mBrutalClinchPhase = mBrutalClinchClicks = mBrutalClinchTarget = 0;
        mBrutalClinchRemaining = mBrutalClinchElapsed = 0.f;
        mBrutalClinchLastResult.clear();
        mBrutalClinchLastReason.clear();
        mBrutalClinchApplyingLossDamage = false;
        mBrutalClinchCooldownUntil = -1e9;
        mBrutalClinchVelocity = {};
        mBrutalGrabVelocity = {};
        mBrutalAdrenalineArrestCombat = false;
        mBrutalActiveHealed = 0.0;
        mBrutalStrikeCommitted = mBrutalAdrenalineStrikeActive = mBrutalCombatAction = false;
        mBrutalAdrenalineClashId = 0;
        mBrutalAdrenalineClashCountered = false;
        mBrutalAdrenalineClashGuard = false;
        mBrutalCarryingObject = false;
        mBrutalThrowWindup = false;
        mBrutalBlockRequested = mBrutalBlockRaised = mBrutalBlockImpact = false;
        mBrutalPerfectShieldBlock = mBrutalParry = mBrutalParried = false;
        mBrutalGuardBreakRecoil = mBrutalInterruptMelee = mBrutalDeflectRecoil = false;
        mBrutalDeferredDeathVoiceTicks = 0;
        mBrutalBlockRaisedAt = -1.;
        mBrutalBlockLoweredAt = -1e9;
        mBrutalParryResult = 0;
        mBrutalOffhandStrike = mBrutalFastStrike = false;
        mBrutalComboMultiplier = 1.f;
        mBrutalShieldRush = mBrutalRushStrike = mBrutalFallStrike = false;
        mBrutalSlashRight = mBrutalSlideAttack = false;
        mBrutalSlideRequested = mBrutalSliding = mBrutalSlideLow = false;
        mBrutalSlideBlocked = mBrutalSlideDownhill = false;
        mBrutalSlideGroundNormal = mBrutalSlideGroundPoint = {};
        mBrutalSlidePhase = 0;
        mBrutalSlideBlend = 0.f;
        mBrutalFastPressure = 0;
        mBrutalLastFastPressureAt = -1e9;
        mBrutalHeavyPressure = 0;
        mBrutalLastHeavyPressureAt = -1e9;
        mBrutalLastHeavyGuardHitAt = -1e9;
        mBrutalGuardReactAt = mBrutalGuardUntil = mBrutalGuardCooldownUntil = mBrutalGuardBrokenUntil = 0.;
        mBrutalNpcGuardRequested = mBrutalAuditGuardHold = mBrutalGuardBreakingAttack = mBrutalBlockAttackBracing = false;
        mBrutalGuardBlocks = mBrutalKicksTaken = mBrutalBlockedByTarget = 0;
        mBrutalLastKickTakenAt = mBrutalLastBlockedByTargetAt = -1e9;
        mBrutalPickupPhase = mBrutalPickups = 0;
        mBrutalPickupTarget = {};
        mBrutalPickupTable = false;
        mBrutalDroppedGear.clear();
        mBrutalBackstabLastDamage = 0.f;
        mBrutalBackstabKills = 0;
        mBrutalAdrenalineFinisherKind = 0;
        mBrutalAdrenalineFinisherTarget = {};
        mBrutalAdrenalineFinisherVictim = false;
        mBrutalAdrenalineFinisherVictimKind = 0;
        mBrutalAdrenalineFinisherEyeLift = 0.f;
        mBrutalAdrenalineFinisherVictimDamage = 0.f;
        mBrutalAdrenalineFinisherVictimWeapon = {};
        mBrutalAdrenalineFinisherVictimPush = {};
        mBrutalAdrenalineFinisherVictimLethal = false;
        mBrutalAdrenalineFinisherVictimBackHit = false;
        mBrutalAiFleeing = false;
        mBrutalLastMoveWorld = {};
        mBrutalAdrenalineFinisherKills = 0;
        mBrutalAttackKind = 1;
        mBrutalExternalControlLock = 0;
        mBrutalFullBodyRecovery = false;
        mActorPushTarget = {};
        mActorPushDir = {};
        mActorPushSpeed = 0.f;
        mBrutalSqueezeYaw = 0.f;
    }

    void CreatureStats::recordBrutalDroppedGear(const ESM::RefNum& item, int slot, double now)
    {
        if (!item.isSet())
            return;
        for (auto& entry : mBrutalDroppedGear)
        {
            if (entry.mItem == item)
            {
                entry.mSlot = slot;
                entry.mDroppedAt = now;
                return;
            }
        }
        mBrutalDroppedGear.push_back({ item, slot, now });
        if (mBrutalDroppedGear.size() > 8)
            mBrutalDroppedGear.erase(mBrutalDroppedGear.begin(), mBrutalDroppedGear.begin() + (mBrutalDroppedGear.size() - 8));
    }

    bool CreatureStats::isBrutalOwnDroppedGear(const ESM::RefNum& item) const
    {
        if (!item.isSet())
            return false;
        return std::any_of(mBrutalDroppedGear.begin(), mBrutalDroppedGear.end(),
            [&](const BrutalDroppedGear& entry) { return entry.mItem == item; });
    }

    void CreatureStats::eraseBrutalDroppedGear(const ESM::RefNum& item)
    {
        if (!item.isSet())
            return;
        std::erase_if(mBrutalDroppedGear, [&](const BrutalDroppedGear& entry) { return entry.mItem == item; });
    }

    void CreatureStats::readState(const ESM::CreatureStats& state)
    {
        resetBrutalCombatState();
        mBrutalClinchEnabled = false;
        if (!state.mMissingACDT)
        {
            for (const auto& [attribute, value] : state.mAttributes)
                mAttributes[attribute].readState(value);

            for (size_t i = 0; i < state.mDynamic.size(); ++i)
                mDynamic[i].readState(state.mDynamic[i]);

            mGoldPool = state.mGoldPool;
            mTalkedTo = state.mTalkedTo;
            mAttacked = state.mAttacked;
        }

        mLastRestock = MWWorld::TimeStamp(state.mTradeTime);

        mDead = state.mDead;
        mDeathAnimationFinished = state.mDeathAnimationFinished;
        mDied = state.mDied;
        mMurdered = state.mMurdered;
        mAlarmed = state.mAlarmed;
        mBrutalAdrenalineArrestCombat = state.mAdrenalineArrestCombat;
        mBrutalAdrenalineEffectActive = state.mAdrenalineEffectActive;
        // The simulation clock is restored by LUAM/LUAW. Keep the saved deadline
        // rather than restarting the flight or rebasing against the old scene.
        mWristWound = state.mWristWound;
        if (mWristWound.active() && !mDead)
            mBrutalExternalControlLock = 3;
        mBrutalFleeUntil = state.mBrutalFleeUntil;
        mBrutalFortifyFatigueBonus = state.mBrutalFortifyFatigueBonus;
        mBrutalStamina.mExhausted = state.mBrutalStaminaExhausted;
        mBrutalStamina.mInstantRestores = state.mBrutalInstantRestores;
        mBrutalDroppedGear.clear();
        mBrutalDroppedGear.reserve(state.mBrutalDroppedGear.size());
        for (const auto& entry : state.mBrutalDroppedGear)
            mBrutalDroppedGear.push_back({ entry.mItem, static_cast<int>(entry.mSlot), entry.mDroppedAt });
        // TODO: rewrite. does this really need 3 separate bools?
        mKnockdown = state.mKnockdown;
        mKnockdownOneFrame = state.mKnockdownOneFrame;
        mKnockdownOverOneFrame = state.mKnockdownOverOneFrame;
        mHitRecovery = state.mHitRecovery;
        mBlock = state.mBlock;
        mMovementFlags = state.mMovementFlags;
        mFallHeight = state.mFallHeight;
        mLastHitObject = state.mLastHitObject;
        mLastHitAttemptObject = state.mLastHitAttemptObject;
        setDrawState(DrawState(state.mDrawState));
        mLevel = state.mLevel;
        mDeathAnimation = state.mDeathAnimation;
        mTimeOfDeath = MWWorld::TimeStamp(state.mTimeOfDeath);
        // mHitAttemptActor = state.mHitAttemptActor;

        mSpells.readState(state.mSpells, this);
        mActiveSpells.readState(state.mActiveSpells);
        mAiSequence.readState(state.mAiSequence);
        mMagicEffects.readState(state.mMagicEffects);

        mSummonedCreatures = state.mSummonedCreatures;

        if (state.mHasAiSettings)
            for (size_t i = 0; i < state.mAiSettings.size(); ++i)
                mAiSettings[i].readState(state.mAiSettings[i]);
        if (state.mRecalcDynamicStats)
            recalculateMagicka();
        if (state.mAiSequence.mActorIdConverter)
        {
            for (auto& [_, refNum] : mSummonedCreatures)
                state.mAiSequence.mActorIdConverter->convert(refNum, refNum.mIndex);
            auto& graveyard = state.mAiSequence.mActorIdConverter->mGraveyard;
            graveyard.insert(graveyard.end(), state.mSummonGraveyard.begin(), state.mSummonGraveyard.end());
        }
    }

    void CreatureStats::setLastRestockTime(MWWorld::TimeStamp tradeTime)
    {
        mLastRestock = tradeTime;
    }

    MWWorld::TimeStamp CreatureStats::getLastRestockTime() const
    {
        return mLastRestock;
    }

    void CreatureStats::setGoldPool(int pool)
    {
        mGoldPool = pool;
    }
    int CreatureStats::getGoldPool() const
    {
        return mGoldPool;
    }

    signed char CreatureStats::getDeathAnimation() const
    {
        return mDeathAnimation;
    }

    void CreatureStats::setDeathAnimation(signed char index)
    {
        mDeathAnimation = index;
    }

    MWWorld::TimeStamp CreatureStats::getTimeOfDeath() const
    {
        return mTimeOfDeath;
    }

    std::multimap<ESM::RefId, ESM::RefNum>& CreatureStats::getSummonedCreatureMap()
    {
        return mSummonedCreatures;
    }

    void CreatureStats::updateAwareness(float duration)
    {
        mAwarenessTimer += duration;
        // Only reroll for awareness every 5 seconds
        if (mAwarenessTimer >= 5.f)
        {
            mAwarenessTimer = 0.f;
            mAwarenessRoll = -1;
        }
    }

    int CreatureStats::getAwarenessRoll()
    {
        if (mAwarenessRoll >= 0)
            return mAwarenessRoll;
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();
        mAwarenessRoll = Misc::Rng::roll0to99(prng);
        return mAwarenessRoll;
    }
}
