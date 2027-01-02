#ifndef GAME_MWMECHANICS_CREATURESTATS_H
#define GAME_MWMECHANICS_CREATURESTATS_H

#include <cstdint>
#include <map>
#include "components/esm3/wristwound.hpp"
#include <optional>
#include <set>
#include <stdexcept>
#include <string>

#include <osg/Vec3f>

#include "activespells.hpp"
#include "aisequence.hpp"
#include "aisetting.hpp"
#include "brutalstamina.hpp"
#include "brutalhitreaction.hpp"
#include "brutalnpccombat.hpp"
#include "drawstate.hpp"
#include "magiceffects.hpp"
#include "spells.hpp"
#include "stat.hpp"
#include "../mwworld/ptr.hpp"

#include <components/esm/attr.hpp>
#include <components/esm/refid.hpp>
#include <components/esm3/magiceffects.hpp>

namespace ESM
{
    struct CreatureStats;
}

namespace MWMechanics
{
    struct CorprusStats
    {
        static constexpr int sWorseningPeriod = 24;

        int mWorsenings[ESM::Attribute::Length];
        MWWorld::TimeStamp mNextWorsening;
    };

    /// \brief Common creature stats
    ///
    ///
    class CreatureStats
    {
        std::map<ESM::RefId, AttributeValue> mAttributes;
        DynamicStat<float> mDynamic[3]; // health, magicka, fatigue
        DrawState mDrawState = DrawState::Nothing;
        Spells mSpells;
        ActiveSpells mActiveSpells;
        MagicEffects mMagicEffects;
        Stat<int> mAiSettings[4];
        AiSequence mAiSequence;
        bool mDead = false;
        bool mDeathAnimationFinished = false;
        bool mDied = false; // flag for OnDeath script function
        bool mMurdered = false;
        int mFriendlyHits = 0;
        bool mTalkedTo = false;
        bool mAlarmed = false;
        bool mAttacked = false;
        bool mKnockdown = false;
        bool mKnockdownOneFrame = false;
        bool mKnockdownOverOneFrame = false;
        bool mHitRecovery = false;
        bool mBlock = false;
        unsigned int mMovementFlags = 0;

        float mFallHeight = 0.f;

        ESM::RefId mLastHitObject; // The last object to hit this actor
        ESM::RefId mLastHitAttemptObject; // The last object to attempt to hit this actor

        // For merchants: the last time items were restocked and gold pool refilled.
        MWWorld::TimeStamp mLastRestock;

        // The pool of merchant gold (not in inventory)
        int mGoldPool = 0;

        // Stores an actor that attacked this actor. Only one is stored at a time, and it is not changed if a different
        // actor attacks. It is cleared when combat ends.
        ESM::RefNum mHitAttemptActor;

        // The difference between view direction and lower body direction.
        float mSideMovementAngle = 0;

        MWWorld::TimeStamp mTimeOfDeath;

    private:
        std::multimap<ESM::RefId, ESM::RefNum> mSummonedCreatures; // <Effect, Actor>

        float mAwarenessTimer = 0.f;
        int mAwarenessRoll = -1;

    protected:
        std::string mAttackType;
        int mLevel = 0;
        bool mAttackingOrSpell = false;

    private:
        // The index of the death animation that was played, or -1 if none played
        signed char mDeathAnimation = -1;

        bool mTeleported = false;

    public:
        CreatureStats();
        void resetBrutalCombatState();

        struct PowerStrike
        {
            std::string token;
            MWWorld::SafePtr weapon;
            float multiplier = 1.f;
            float minimumStrength = 0.8f;
        };
        PowerStrike mPowerStrike;
        std::string mLastConsumedPowerStrikeToken;
        struct BrutalPowerCounter
        {
            std::string token;
            MWWorld::SafePtr target;
            MWWorld::SafePtr weapon;
        };
        BrutalPowerCounter mBrutalPowerCounter;
        // Transient Lua presentation state: defer automatic arrest while adrenaline is visible.
        bool mBrutalAdrenalineEffectActive = false;
        // Transient: this guard left an arrest to fight an adrenaline-charged player who was
        // already fighting; it returns to the arrest when the player's adrenaline fades.
        bool mBrutalAdrenalineArrestCombat = false;
        // Transient: cumulative actual HP restored on the player by active RestoreHealth
        // effects (spells, potions, scrolls, cast-when-used enchantments), excluding passive
        // equipment regen, abilities, and AbsorbHealth lifesteal.
        double mBrutalActiveHealed = 0.0;
        // Transient: player is actively winding up / delivering a weapon strike or special move,
        // or performing a combat action (attack, block/parry, kick, slide, clinch).
        bool mBrutalStrikeCommitted = false;
        bool mBrutalAdrenalineStrikeActive = false;
        uint64_t mBrutalAdrenalineClashId = 0;
        bool mBrutalAdrenalineClashCountered = false;
        bool mBrutalAdrenalineClashGuard = false;
        bool mBrutalCombatAction = false;
        bool mBrutalCarryingObject = false; // Player is gripping/throwing a physics world object.
        bool mBrutalThrowWindup = false; // Player is winding up a held-object throw (RMB cancels instead of inventory).
        bool mBrutalBlockRequested = false; // Player is holding the block control (Lua).
        bool mBrutalBlockRaised = false; // Controller-owned: the shield is up this frame.
        bool mBrutalBlockImpact = false; // A blow landed on the raised shield; consumed by the controller.
        bool mBrutalPerfectShieldBlock = false; // The last shield block met the blow inside the parry window.
        bool mBrutalParry = false; // Controller-owned: the raised guard is a weapon parry (no shield).
        double mBrutalBlockRaisedAt = -1.0; // Simulation time the current guard started rising.
        double mBrutalBlockLoweredAt = -1e9; // Simulation time the previous guard ended.
        int mBrutalParryResult = 0; // BrutalParry; set by blockMeleeAttack, consumed by the controller.
        bool mBrutalOffhandStrike = false; // The current native melee hit is the left dagger's.
        bool mBrutalFastStrike = false; // The current native melee hit is a chain click: no finisher, less adrenaline.
        float mBrutalComboMultiplier = 1.f; // Damage ratio of the combo strike being delivered.
        bool mBrutalShieldRush = false; // Snapshot onHit before leaving the rush hit key.
        bool mBrutalRushStrike = false; // Transient snapshot during brutal_rush melee hit resolution.
        bool mBrutalFallStrike = false; // Transient snapshot during brutal_fallattack melee hit resolution.
        bool mBrutalSlashRight = false; // Latched source _R direction of the ordinary player slash.
        bool mBrutalSlideAttack = false; // This hand slash began during a slide; retained through its hit/end.
        bool mBrutalSlideRequested = false;
        bool mBrutalSliding = false; // IN/LOOP: physics keeps momentum without wish acceleration.
        bool mBrutalSlideLow = false; // Keep the low hull through the exit animation.
        bool mBrutalSlideBlocked = false; // Physics cannot safely restore the standing hull.
        bool mBrutalSlideDownhill = false; // Last accepted physics step: supported downhill travel.
        bool mBrutalSlideImpactStop = false; // Ordinary NPC trip stops the active glide into rising exit.
        float mBrutalSlideEntryMultiplier = 1.15f; // Initial speed scale on slide entry (< 1 when started low on stamina).
        float mBrutalSlideBrakeScale = 1.f; // Horizontal velocity retention consumed on the next physics step.
        float mBrutalRushJumpSpeedCap = -1.f; // One-shot horizontal speed cap consumed on the next physics step after rush jump-cancel.
        osg::Vec3f mBrutalSlideGroundNormal;
        osg::Vec3f mBrutalSlideGroundPoint; // Contact plane for the separate visual body; not a movement target.
        int mBrutalSlidePhase = 0; // 0 idle, 1 entering, 2 sliding, 3 rising.
        float mBrutalSlideBlend = 0.f;
        // Transient paired combat state; neither configuration nor locks enter a save.
        bool mBrutalClinchEnabled = false;
        int mBrutalClinchRequiredClicks = 3;
        float mBrutalClinchDuration = 1.4333333f;
        float mBrutalClinchDistance = 81.07684f;
        float mBrutalClinchCooldownPerTarget = 0.f;
        float mBrutalClinchGlobalCooldown = 0.f;
        float mBrutalClinchEntryGrace = 0.f;
        float mBrutalClinchMinStamina = 0.f;
        float mBrutalClinchStaminaCost = 0.f;
        bool mBrutalClinchScaleClicks = false;
        bool mBrutalClinchScaleLossDamage = false;
        double mBrutalClinchCooldownUntil = -1e9;
        // A reach locks the attacker only. The player can still dodge until hand contact.
        enum class GrabPhase : std::uint8_t { None, Reach, Lift, Held, Approach };
        GrabPhase mBrutalGrab = GrabPhase::None;
        MWWorld::SafePtr mBrutalGrabber; // Only the held player follows the other rig.
        bool isHeldByNpc() const { return mBrutalGrab == GrabPhase::Held; }
        bool inPairedAnimation() const
        {
            return mBrutalClinchActive || (mBrutalGrab != GrabPhase::None && mBrutalGrab != GrabPhase::Approach);
        }
        bool inAdrenalineFinisher() const
        {
            return mBrutalAdrenalineFinisherKind != 0 || mBrutalAdrenalineFinisherVictim;
        }
        bool inProtectedPairedAction() const
        {
            return inPairedAnimation() || inAdrenalineFinisher()
                || mBrutalBackstabPhase == 4 || mBrutalBackstabVictim
                || mBrutalGroundFinisherVictim;
        }
        bool mBrutalClinchActive = false;
        bool mBrutalClinchApplyingLossDamage = false; // Scoped native hit; never exposed to Lua.
        bool mBrutalClinchReleaseUse = false;
        float mBrutalClinchBlendOut = 0.f;
        MWWorld::SafePtr mBrutalClinchOpponent;
        uint64_t mBrutalClinchId = 0;
        int mBrutalClinchPhase = 0; // 0 idle, 1 aligning, 2 contest, 3 win, 4 lose.
        // Transient peaceful corridor passing state (never persisted to saves).
        ESM::RefNum mActorPushTarget;
        osg::Vec3f mActorPushDir;
        float mActorPushSpeed = 0.f;
        float mBrutalSqueezeYaw = 0.f;
        int mBrutalClinchClicks = 0;
        int mBrutalClinchTarget = 0;
        float mBrutalClinchRemaining = 0.f;
        float mBrutalClinchElapsed = 0.f;
        uint64_t mBrutalClinchLastResultId = 0;
        std::string mBrutalClinchLastResult;
        std::string mBrutalClinchLastReason;
        osg::Vec3f mBrutalClinchVelocity; // World-space collision-resolved alignment only.
        osg::Vec3f mBrutalGrabVelocity; // World-space collision-resolved step-in during counter-grab reach.
        bool mBrutalParried = false; // NPC: the player timed a parry of this actor's blow; recoil next update.
        bool mBrutalGuardBreakRecoil = false; // Short NPC guard break, separate from a timed parry punish.
        bool mBrutalInterruptMelee = false; // Authenticated NPC kick/bash contact, consumed by the player controller.
        bool mBrutalDeflectRecoil = false; // Deflected/blocked released swing should recoil instead of finishing follow-through.
        std::uint64_t mBrutalKickAttempt = 0;
        std::uint64_t mBrutalMeleeStrokeId = 0; // Monotonic per-swing stroke ID shared across sweep follow-throughs.
        std::uint64_t mBrutalPoweredStrokeId = 0; // Stroke that spent an adrenaline charge; its follow-throughs share the ID.
        std::uint64_t mBrutalLastBlockSerial = 0; // Monotonic serial incremented on every blocked/parried melee hit.
        // A wounded NPC knocked down by a blow (WoundedFallChance): the push, applied next update.
        osg::Vec3f mBrutalWoundedFall;
        MWWorld::SafePtr mBrutalWoundedFallAttacker;
        ESM::WristWound mWristWound;
        double mBrutalFleeUntil = 0.0;
        bool mBrutalAiFleeing = false; // Transient: true while native AiCombat is actively fleeing.
        osg::Vec3f mBrutalLastMoveWorld; // Transient: last frame's world XY movement intent before clear.
        // The player's lethal blow, consumed by the physical death handoff.
        osg::Vec3f mBrutalPlayerDeathPush;
        // Transient on-strike magic lethal handoff: holds instant enchantment kills
        // for one tick so the matching HitAction owns ragdoll impulse & dismemberment.
        bool mBrutalDeferOnStrikeLethal = false;
        bool mBrutalDeferredOnStrikeKill = false;
        int mBrutalDeferredOnStrikeTicks = 0;
        float mBrutalDeferredOnStrikeHealth = 0.f;
        MWWorld::SafePtr mBrutalDeferredOnStrikeAttacker;
        // Transient kill attribution flags scoped around HitAction::onHit so
        // MechanicsManager::actorKilled knows whether a lethal hit was powered or a ground finisher.
        bool mBrutalKillFromPowered = false;
        bool mBrutalKillFromGroundFinisher = false;
        // Transient adaptive defence: pressure is observed from actual fast contacts,
        // not the player's input; none of these decisions survives a saved game.
        int mBrutalFastPressure = 0;
        double mBrutalLastFastPressureAt = -1e9;
        int mBrutalHeavyPressure = 0;
        double mBrutalLastHeavyPressureAt = -1e9;
        double mBrutalLastHeavyGuardHitAt = -1e9;
        double mBrutalGuardReactAt = 0.0;
        bool mBrutalNpcGuardRequested = false;
        bool mBrutalAuditGuardHold = false; // Transient audit-only stationary infinite-guard mode.
        bool mBrutalMissileAimed = false;
        bool mBrutalMissileGuard = false;
        double mBrutalMissileReadyAt = 0.;
        double mBrutalGuardUntil = 0.0;
        double mBrutalGuardCooldownUntil = 0.0;
        double mBrutalGuardBrokenUntil = 0.0;
        bool mBrutalGuardBreakingAttack = false; // Latched when the NPC chooses its next attack.
        int mBrutalGuardBlocks = 0;
        // Dark Messiah NPC Stage 1 adaptive combat counters (transient runtime state).
        int mBrutalKicksTaken = 0;
        double mBrutalLastKickTakenAt = -1e9;
        int mBrutalBlockedByTarget = 0;
        double mBrutalLastBlockedByTargetAt = -1e9;
        bool mBrutalBlockAttackBracing = false; // Active shield brace window inside brutal_npc_block_attack.
        BrutalStamina::State mBrutalStamina;
        float mBrutalFortifyFatigueBonus = 0.f;
        BrutalHitReaction::State mBrutalHitReaction;
        BrutalNpcCombat::State mBrutalNpcCombat;
        // A windup, launch and recovery belong to the transient animation.
        std::optional<float> mBrutalNpcLeapDrop; // Height lost during the active jump attack.
        osg::Vec3f mBrutalLeapLaunch;
        double mBrutalNextApproach = 0.;
        double mBrutalLeapReservedUntil = 0.;
        int mBrutalCounterPhase = 0;
        unsigned mBrutalCounterRequests = 0;
        unsigned mBrutalCounterStarts = 0;
        unsigned mBrutalCounterCancellations = 0;
        float mBrutalTargetPassive = 0.f;
        // ACT_GRAB_WEAPON, transient and observed by the audit: 0 none, 1 going to the item,
        // 2 crouching for it; the record of the item and the count of items taken.
        int mBrutalPickupPhase = 0;
        ESM::RefId mBrutalPickupTarget;
        int mBrutalPickups = 0;
        bool mBrutalPickupTable = false; // the last pickup reached to a table rather than the floor
        // Transient record of weapons/shields this living NPC dropped on knockdown or disarm,
        // so surviving NPCs and companions can recover strictly their own gear after combat.
        struct BrutalDroppedGear
        {
            ESM::RefNum mItem;
            int mSlot = -1;
            double mDroppedAt = 0.;
        };
        std::vector<BrutalDroppedGear> mBrutalDroppedGear;
        void recordBrutalDroppedGear(const ESM::RefNum& item, int slot, double now);
        bool isBrutalOwnDroppedGear(const ESM::RefNum& item) const;
        void eraseBrutalDroppedGear(const ESM::RefNum& item);
        // Dual-dagger stealth backstab, transient runtime state:
        // phase 0 none, 1 entering, 2 ready, 3 canceling, 4 executing.
        int mBrutalBackstabPhase = 0;
        MWWorld::SafePtr mBrutalBackstabTarget; // Player's target, or victim's attacker during execution.
        bool mBrutalBackstabVictim = false; // NPC is locked in synchronized brutal_backstabbed clip.
        double mBrutalLastSawPlayerAt = -1e9; // Transient sim time this actor last detected the player in combat.
        osg::Vec3f mBrutalLastKnownPlayerPos;
        bool mBrutalHasLastKnownPlayerPos = false;
        osg::Vec3f mBrutalLastHitFromPlayerDir;
        double mBrutalLastHitFromPlayerAt = -1e9;
        double mBrutalLastHitPlayerAt = -1e9;
        bool mBrutalBlindCombatActive = false;
        bool mBrutalAttackStealthActive = false;
        bool mBrutalAttackInitiatedInvisible = false;
        double mBrutalAttackStealthAt = -1e9;
        bool mBrutalGroundFinisherVictim = false; // Retains the prone pose until death or finisher cleanup.
        bool mBrutalRushing = false; // Source rush surface friction, transient after its first movement event.
        bool mBrutalSilentBackstab = false; // Suppresses vanilla cry & telepathic unseen murder crime.
        bool mBrutalSuppressDeathCry = false; // Suppresses vanilla dying words on adrenaline finishers without bypassing crime.
        int mBrutalDeferredDeathVoiceTicks = 0; // Brief wait before playing death "hit" voice so decapitation cuts cleanly to silence.
        float mBrutalBackstabEyeLift = 0.f; // Shared first-person eye and arm offset during the paired pose.
        float mBrutalBackstabLastDamage = 0.f;
        int mBrutalBackstabKills = 0;
        // Dark Messiah adrenaline finishers (1 = 1H sword/dagger impale + kick-off, 2 = dual daggers throat throw).
        int mBrutalAdrenalineFinisherKind = 0;
        MWWorld::SafePtr mBrutalAdrenalineFinisherTarget; // Player's victim, or victim's attacker during execution.
        bool mBrutalAdrenalineFinisherVictim = false; // NPC locked in brutal_die_impaled or brutal_die_daggers_front.
        int mBrutalAdrenalineFinisherVictimKind = 0; // 1 = impale (player-owned), 2 = dagger throw (independent).
        float mBrutalAdrenalineFinisherEyeLift = 0.f; // Shared first-person eye/arm offset during impale.
        float mBrutalAdrenalineFinisherVictimDamage = 0.f;
        MWWorld::SafePtr mBrutalAdrenalineFinisherVictimWeapon;
        osg::Vec3f mBrutalAdrenalineFinisherVictimPush;
        bool mBrutalAdrenalineFinisherVictimLethal = false;
        bool mBrutalAdrenalineFinisherVictimBackHit = false;
        int mBrutalAdrenalineFinisherKills = 0;
        int mBrutalAttackKind = 1; // Transient observed stroke: 0 chop, 1 slash, 2 thrust.
        // Kinetic player gait chosen by Lua (0 = Morrowind run stance, 1 walk, 2 run, 3 sprint).
        int mBrutalGait = 0;
        // Transient external-AI control arbitration: 0 none, 1 block attack (missile guard),
        // 2 guard melee lock (block attack + move), 3 full lock (pickup, action, bow kick, paired anim).
        int mBrutalExternalControlLock = 0;
        float mBrutalExternalMeleeRange = 0.f;
        bool mBrutalExternalPlantedStrike = false;
        bool mBrutalFullBodyRecovery = false;


        DrawState getDrawState() const;
        void setDrawState(DrawState state);

        void recalculateMagicka();

        float getFallHeight() const;
        void addToFallHeight(float height);

        /// Reset the fall height
        /// @return total fall height
        float land(bool isPlayer = false);

        const AttributeValue& getAttribute(ESM::RefId id) const;

        const DynamicStat<float>& getHealth() const;

        const DynamicStat<float>& getMagicka() const;

        const DynamicStat<float>& getFatigue() const;

        const DynamicStat<float>& getDynamic(int index) const;

        const Spells& getSpells() const;

        const ActiveSpells& getActiveSpells() const;

        const MagicEffects& getMagicEffects() const;

        bool getAttackingOrSpell() const { return mAttackingOrSpell; }
        std::string_view getAttackType() const { return mAttackType; }

        int getLevel() const;

        Spells& getSpells();

        ActiveSpells& getActiveSpells();

        MagicEffects& getMagicEffects();

        void setAttribute(ESM::RefId id, const AttributeValue& value);
        // Shortcut to set only the base
        void setAttribute(ESM::RefId id, float base);

        void setHealth(const DynamicStat<float>& value);

        void setMagicka(const DynamicStat<float>& value);

        void setFatigue(const DynamicStat<float>& value);

        void setDynamic(int index, const DynamicStat<float>& value);

        void setAttackingOrSpell(bool attackingOrSpell) { mAttackingOrSpell = attackingOrSpell; }

        void setAttackType(std::string_view attackType) { mAttackType = attackType; }

        void setLevel(int level);

        void setAiSetting(AiSetting index, Stat<int> value);
        void setAiSetting(AiSetting index, int base);
        Stat<int> getAiSetting(AiSetting index) const;

        const AiSequence& getAiSequence() const;

        AiSequence& getAiSequence();

        float getFatigueTerm() const;
        ///< Return effective fatigue

        bool isParalyzed() const;

        bool isDead() const;

        bool isDeathAnimationFinished() const;
        void setDeathAnimationFinished(bool finished);

        void notifyDied();

        bool hasDied() const;

        void clearHasDied();

        bool hasBeenMurdered() const;

        void clearHasBeenMurdered();

        void notifyMurder();

        void resurrect();

        bool hasCommonDisease() const;

        bool hasBlightDisease() const;

        int getFriendlyHits() const;
        ///< Number of friendly hits received.

        void friendlyHit();
        ///< Increase number of friendly hits by one.

        void resetFriendlyHits();

        bool hasTalkedToPlayer() const;
        ///< Has this creature talked with the player before?

        void talkedToPlayer();

        bool isAlarmed() const;
        void setAlarmed(bool alarmed);

        bool getAttacked() const;
        void setAttacked(bool attacked);

        float getEvasion() const;

        void setKnockedDown(bool value);
        /// Returns true for the entire duration of the actor being knocked down or knocked out,
        /// including transition animations (falling down & standing up)
        bool getKnockedDown() const;
        void setKnockedDownOneFrame(bool value);
        /// Returns true only for the first frame of the actor being knocked out; used for "onKnockedOut" command
        bool getKnockedDownOneFrame() const;
        void setKnockedDownOverOneFrame(bool value);
        /// Returns true for all but the first frame of being knocked out; used to know to not reset
        /// mKnockedDownOneFrame
        bool getKnockedDownOverOneFrame() const;
        void setHitRecovery(bool value);
        bool getHitRecovery() const;
        void setBlock(bool value);
        bool getBlock() const;

        std::multimap<ESM::RefId, ESM::RefNum>& getSummonedCreatureMap(); // <Effect, summoned creature>

        enum Flag
        {
            Flag_ForceRun = 1,
            Flag_ForceSneak = 2,
            Flag_Run = 4,
            Flag_Sneak = 8,
            Flag_ForceJump = 16,
            Flag_ForceMoveJump = 32
        };
        enum Stance
        {
            Stance_Run,
            Stance_Sneak
        };

        bool getMovementFlag(Flag flag) const;
        void setMovementFlag(Flag flag, bool state);
        /// Like getMovementFlag, but also takes into account if the flag is Forced
        bool getStance(Stance flag) const;

        void setLastHitObject(const ESM::RefId& objectid);
        void clearLastHitObject();
        const ESM::RefId& getLastHitObject() const;
        void setLastHitAttemptObject(const ESM::RefId& objectid);
        void clearLastHitAttemptObject();
        const ESM::RefId& getLastHitAttemptObject() const;
        void setHitAttemptActor(ESM::RefNum actorId);
        ESM::RefNum getHitAttemptActor() const;

        void writeState(ESM::CreatureStats& state) const;

        void readState(const ESM::CreatureStats& state);

        void setLastRestockTime(MWWorld::TimeStamp tradeTime);
        MWWorld::TimeStamp getLastRestockTime() const;

        void setGoldPool(int pool);
        int getGoldPool() const;

        signed char getDeathAnimation() const; // -1 means not decided
        void setDeathAnimation(signed char index);

        MWWorld::TimeStamp getTimeOfDeath() const;

        float getSideMovementAngle() const { return mSideMovementAngle; }
        void setSideMovementAngle(float angle) { mSideMovementAngle = angle; }

        bool wasTeleported() const { return mTeleported; }
        void setTeleported(bool v) { mTeleported = v; if (v) mPowerStrike = {}; }

        const std::map<ESM::RefId, AttributeValue>& getAttributes() const { return mAttributes; }

        void updateAwareness(float duration);
        int getAwarenessRoll();
    };
}

#endif
