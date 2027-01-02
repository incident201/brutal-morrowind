#ifndef GAME_MWMECHANICS_CHARACTER_HPP
#define GAME_MWMECHANICS_CHARACTER_HPP

#include "../mwworld/detachedfragment.hpp"
#include <deque>
#include <optional>

#include <components/esm3/loadweap.hpp>

#include "../mwworld/ptr.hpp"

#include "../mwbase/mechanicsmanager.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/weaponsweep.hpp"
#include "brutalnpccombat.hpp"
#include "npcapproach.hpp"

namespace MWWorld
{
    class InventoryStore;
}

namespace MWRender
{
    class Animation;
}

namespace MWMechanics
{
    float calculateRagdollFallDamage(const MWWorld::Ptr& ptr, float height);

    struct Movement;
    class CreatureStats;

    enum Priority
    {
        Priority_Default,
        Priority_WeaponLowerBody,
        Priority_SneakIdleLowerBody,
        Priority_SwimIdle,
        Priority_Jump,
        Priority_Movement,
        Priority_Hit,
        Priority_Weapon,
        Priority_Block,
        Priority_Knockdown,
        Priority_Torch,
        Priority_Storm,
        Priority_Death,
        Priority_Scripted,

        Num_Priorities
    };

    enum CharacterState
    {
        CharState_None,

        CharState_SpecialIdle,
        CharState_Idle,
        CharState_IdleSwim,
        CharState_IdleSneak,

        CharState_WalkForward,
        CharState_WalkBack,
        CharState_WalkLeft,
        CharState_WalkRight,

        CharState_SwimWalkForward,
        CharState_SwimWalkBack,
        CharState_SwimWalkLeft,
        CharState_SwimWalkRight,

        CharState_RunForward,
        CharState_RunBack,
        CharState_RunLeft,
        CharState_RunRight,

        CharState_SwimRunForward,
        CharState_SwimRunBack,
        CharState_SwimRunLeft,
        CharState_SwimRunRight,

        CharState_SneakForward,
        CharState_SneakBack,
        CharState_SneakLeft,
        CharState_SneakRight,

        CharState_TurnLeft,
        CharState_TurnRight,
        CharState_SwimTurnLeft,
        CharState_SwimTurnRight,

        CharState_Death1,
        CharState_Death2,
        CharState_Death3,
        CharState_Death4,
        CharState_Death5,
        CharState_SwimDeath,
        CharState_SwimDeathKnockDown,
        CharState_SwimDeathKnockOut,
        CharState_DeathKnockDown,
        CharState_DeathKnockOut,

        CharState_Hit,
        CharState_SwimHit,
        CharState_KnockDown,
        CharState_KnockOut,
        CharState_SwimKnockDown,
        CharState_SwimKnockOut,
        CharState_Block
    };

    enum class UpperBodyState
    {
        None,
        Equipping,
        Unequipping,
        WeaponEquipped,
        AttackWindUp,
        AttackRelease,
        AttackEnd,
        Casting
    };

    enum JumpingState
    {
        JumpState_None,
        JumpState_InAir,
        JumpState_Landing
    };

    struct WeaponInfo;

    class CharacterController : public MWRender::Animation::TextKeyListener
    {
        MWWorld::Ptr mPtr;
        MWWorld::Ptr mWeapon;
        MWRender::Animation* mAnimation;

        struct AnimationQueueEntry
        {
            std::string mGroup;
            uint32_t mLoopCount;
            float mTime;
            bool mLooping;
            bool mScripted;
            std::string mStartKey;
            std::string mStopKey;
            float mSpeed;
        };
        typedef std::deque<AnimationQueueEntry> AnimationQueue;
        AnimationQueue mAnimQueue;
        bool mLuaAnimations{ false };

        CharacterState mIdleState{ CharState_None };
        std::string mCurrentIdle;
        std::string mCurrentThrownLeftIdle;

        CharacterState mMovementState{ CharState_None };
        std::string mCurrentMovement;
        float mMovementAnimSpeed{ 0.f };
        bool mAdjustMovementAnimSpeed{ false };
        bool mBrutalSprinting{ false }; // kinetic player sprints forward this frame
        bool mBrutalCrouchSprinting{ false }; // kinetic player crouch-sprints forward this frame
        bool mBrutalSprintTail{ false }; // finish a visual half-step without charging for it
        bool mBrutalSprintRequested{ false }; // sprint request at the last movement animation refresh
        double mWristReactionDeadline = 0;
        bool mBrutalWounded{ false }; // the NPC plays Dark Messiah's wounded clips
        // ACT_GRAB_WEAPON: the world item this NPC takes into its hand at "pickup contact".
        MWWorld::SafePtr mBrutalPickupItem;
        std::string mBrutalPickupGroup; // the crouch from the ground or the reach to a table
        MWWorld::SafePtr mBrutalBowKickTarget;
        ESM::RefNum mBrutalBowKickWeapon;
        double mBrutalRangedDefenseReadyAt = 0.;
        bool mBrutalSpellShove = false;
        // Dark Messiah Stage 1 NPC melee special moves (dodges without i-frames, dodgestrike,
        // shield bash, melee kick, block counterattack, attack_right, 2-hit attack_fast).
        BrutalNpcAction mBrutalNpcAction{ BrutalNpcAction::None };
        std::string mBrutalNpcActionGroup;
        MWWorld::SafePtr mBrutalNpcActionTarget;
        ESM::RefNum mBrutalNpcActionWeapon;
        ESM::RefNum mBrutalNpcActionShield;
        ESM::Weapon::AttackType mBrutalNpcStrikeType{ ESM::Weapon::AT_Slash };
        bool mBrutalNpcActionHit1Done{ false };
        bool mBrutalNpcActionHit2Done{ false };
        bool mBrutalNpcActionBraceEnded{ false };
        float mBrutalCounterStride = 1.f;
        bool mBrutalNpcActionAdrenalineCounter = false;
        BrutalNpcCombat::ActionTiming mBrutalNpcActionTiming;
        NpcApproach mBrutalApproach;
        float mBrutalStepPhase{ 0.f }; // player footstep clock, a fraction of the leg cycle
        int mBrutalStepGait{ 0 }; // BrutalFootsteps::Gait of the last player step
        bool mMovementAnimationHasMovement{ false };

        CharacterState mDeathState{ CharState_None };
        float mBrutalSummonDeathElapsed = 0.f;
        bool mIsSummonedAtDeath = false;
        std::string mCurrentDeath;
        bool mFloatToSurface{ true };

        CharacterState mHitState{ CharState_None };
        std::string mCurrentHit;

        UpperBodyState mUpperBodyState{ UpperBodyState::None };

        enum class BrutalBlock
        {
            None,
            Raising,
            Holding,
            Lowering
        };
        BrutalBlock mBrutalBlock{ BrutalBlock::None };
        std::string mBrutalNpcGuardGroup; // Owned shield/weapon guard layer; stock block reactions remain separate.
        struct NpcGuardThreatLatch
        {
            MWWorld::SafePtr opponent;
            std::uint64_t swingId = 0;
            std::uint8_t phase = 0; // 0 idle, 1 windup, 2 swing
            int attackKind = 1;
            bool slashRight = false;
            double latchedAt = -1e9;
            double holdUntil = -1e9;
            float lat = 0.f;       // Guard-plane lateral offset along `right`
            float relZ = 0.f;      // Guard-plane height above `base.z()`
            float strokeLat = 0.f; // Stroke projection along `right`
            float strokeUp = 0.f;  // Stroke projection along `aimUp`
            bool hasStroke = false;
            bool valid = false;
            bool targetActive = false;
        };
        NpcGuardThreatLatch mBrutalGuardLatch;

        // Dark Messiah player combos: Rush_Attack and Falling_Attack (In, Idle, Out).
        enum class BrutalCombo
        {
            None,
            Rush,
            FallRaise,
            FallHold,
            FallStrike
        };
        BrutalCombo mBrutalCombo{ BrutalCombo::None };
        bool mBrutalComboRelease{ false }; // The attack that started a combo must be released first.
        unsigned mBrutalRushPushes = 0; // Consumed source movement events, independent of hits.
        float mBrutalRushLastZ = 0.f; // Previous Z while rushing, for airborne fall-speed cancel.
        struct GroundFinisher
        {
            MWWorld::SafePtr mVictim;
            MWWorld::SafePtr mHeldVictim; // Survives the hit key until Lua damage or animation cleanup.
            MWWorld::SafePtr mWeapon;
            osg::Vec3f mContact;
            osg::Vec3f mTorsoOffset;
            std::optional<osg::Vec3f> mStrikeOffset;
            float mStrikePitch, mEyeHeight, mAuthoredDrop, mLowering;
            float mInitialYaw, mInitialPitch;
            float mFocusYaw, mFocusPitch;
            int mAttackType;
        };
        std::optional<GroundFinisher> mGroundFinisher;
        enum class BrutalBackstabPhase
        {
            None,
            Entering,
            Ready,
            Canceling,
            Executing
        };
        struct BrutalBackstab
        {
            BrutalBackstabPhase mPhase = BrutalBackstabPhase::None;
            MWWorld::SafePtr mVictim;
            MWWorld::SafePtr mWeapon;
            MWWorld::SafePtr mOffhandWeapon;
            osg::Vec3f mPlayerOrigin;
            osg::Vec3f mVictimOrigin;
            osg::Vec3f mVictimGoal;
            float mPlayerYaw = 0.f;
            float mPlayerPitch = 0.f;
            float mVictimYaw = 0.f;
            float mPairYaw = 0.f;
            float mNeckPitch = 0.f;
            float mEyeLift = 0.f;
            float mTotalDamage = 0.f;
            float mDealtDamage = 0.f;
            float mLossGrace = 0.f;
            bool mAttackQueued = false;
            bool mLethal = false;
            bool mReleased = false;
        };
        BrutalBackstab mBackstab;
        enum class BrutalDaggerThrowPhase
        {
            None,
            Entering,
            Ready,
            Canceling
        };
        struct BrutalDaggerThrowStance
        {
            BrutalDaggerThrowPhase mPhase = BrutalDaggerThrowPhase::None;
            MWWorld::SafePtr mTarget;
            MWWorld::SafePtr mWeapon;
            MWWorld::SafePtr mOffhandWeapon;
            float mLossGrace = 0.f;
            bool mThrowQueued = false;
            bool mUsesAdrenaline = false;
        };
        BrutalDaggerThrowStance mDaggerThrowStance;
        enum class BrutalAdrenalineFinisherKind
        {
            None,
            SwordImpale,
            DaggerThrow
        };
        struct BrutalAdrenalineFinisher
        {
            BrutalAdrenalineFinisherKind mKind = BrutalAdrenalineFinisherKind::None;
            MWWorld::SafePtr mVictim;
            MWWorld::SafePtr mWeapon;
            MWWorld::SafePtr mOffhandWeapon;
            osg::Vec3f mPlayerOrigin;
            osg::Vec3f mVictimOrigin;
            osg::Vec3f mVictimGoal;
            float mPlayerYaw = 0.f;
            float mPlayerPitch = 0.f;
            float mVictimYaw = 0.f;
            float mPairYaw = 0.f;
            float mTargetPitch = 0.f;
            float mEyeLift = 0.f;
            float mTotalDamage = 0.f;
            float mDealtDamage = 0.f;
            bool mLethal = false;
            bool mUsesAdrenaline = true;
            bool mBackHit = false;
            bool mImpaled = false;
            bool mKickStarted = false;
            bool mReleased = false;
            int mStealthInitiation = 0;
            std::string mToken;
            std::uint64_t mDaggerAttackId = 0;
            bool mDaggerFlying = false;
            bool mDaggerHit = false;
            bool mResolvingDaggerThrowImpact = false;
            bool mDaggerCounterPending = false;
            bool mDaggerCounterChecked = false;
            bool mDaggerDodged = false;
            bool mDaggerShieldGuarded = false;
            bool mDaggerMissTail = false;
            float mDaggerMissTailElapsed = 0.f;
            double mDaggerReleasedAtSim = 0.0;
            osg::Vec3f mDaggerStart;
            osg::Vec3f mDaggerPrevPos;
            osg::Vec3f mDaggerTarget;
            osg::Vec3f mDaggerDir;
            float mDaggerElapsed = 0.f;
            float mDaggerDuration = 0.f;
        };
        BrutalAdrenalineFinisher mAdrenalineFinisher;
        // Dark Messiah clicks: a release before the windup ends strikes the fixed fast attack chain.
        enum class BrutalFast
        {
            None,
            Attack,
            End,
            Transition,
            TransitionHold
        };
        BrutalFast mBrutalFast{ BrutalFast::None };
        int mBrutalFastIndex{ 0 }; // First_basic chain counter: 1 is A.
        std::string mBrutalFastClip;
        unsigned mBrutalFastQueued{ 0 };
        bool mBrutalStrokeInterrupted{ false };
        bool mBrutalWasKicking{ false };
        struct BrutalPlayerKickState
        {
            bool mArmed = false;
            bool mHasPrevBoot = false;
            osg::Vec3f mPrevBoot;
            float mPrevKickTime = 0.f;
            MWBase::MechanicsManager::BrutalPlayerKickConfig mConfig;
        };
        BrutalPlayerKickState mBrutalPlayerKick;
        bool mBrutalFastButton{ false };
        float mBrutalFastHeld{ 0.f };
        // Adapted input tolerance: authored recovery may play while the next
        // fresh click can still continue the previous fast-chain letter.
        float mBrutalFastGrace{ 0.f };
        int mBrutalFastResumeIndex{ 0 };
        int mBrutalFastWindupIndex{ 0 };
        int mBrutalSpearStrafe{ 0 }; // Side sampled when the next stroke is pressed.
        int mBrutalLastSpearJab{ 0 }; // Keep the jab variation across a return to idle.
        bool mBrutalNeutralAttack{ false }; // Stationary charged swing: its own source clip.
        bool mBrutalGuardPress{ false }; // Attack pressed while the guard is up.
        std::uint64_t mBrutalWallSwing = 0;
        bool mBrutalWallBodyHit = false;
        struct PendingSwordMiss
        {
            std::string mTextKey;
            std::uint64_t mSwing;
            int mAttackType;
            float mStrength;
            float mWindUp;
            bool mFast;
            bool mLeft;
            bool mSlashRight;
        };
        std::optional<PendingSwordMiss> mPendingSwordMiss;
        struct ActiveMeleeStroke
        {
            std::uint64_t mStrokeId = 0;
            bool mActive = false;
            bool mUseSweep = false;
            bool mPrimaryHitDone = false;
            bool mStopSweeping = false;
            bool mFinalized = false;
            bool mPendingFinalSweep = false;
            bool mHitKeySeen = false;
            bool mWallBlocked = false;
            bool mAllowFollowThrough = false;
            bool mFast = false;
            bool mOffhand = false;
            bool mSecondStroke = false;
            bool mSlashRight = false;
            bool mSlideAttack = false;
            bool mRush = false;
            bool mFalling = false;
            bool mShieldRush = false;
            bool mNpcAction = false;
            bool mQueueAttackFastSecond = false;
            int mAttackType = ESM::Weapon::AT_Slash;
            unsigned mMount = 0;
            ESM::RefId mWeaponType;
            float mStrength = 1.f;
            float mWindUp = -1.f;
            float mComboMultiplier = 1.f;
            float mComboPush = 0.f;
            float mNpcExtraPush = 0.f;
            float mWindowStart = -1.f;
            float mPostHitAge = 0.f;
            std::string mGroup;
            std::string mHitTextKey;
            MWWorld::SafePtr mWeapon;
            struct PendingRagdollContact
            {
                MWWorld::SafePtr mTarget;
                osg::Vec3f mPosition;
                osg::Vec3f mNormal;
                osg::Vec3f mSweepFrom;
                osg::Vec3f mSweepTo;
                osg::Vec3f mSweepDir;
                int mHitPart = -1;
                float mAimError = std::numeric_limits<float>::infinity();
            };
            std::vector<MWWorld::SafePtr> mHitActors;
            std::vector<MWWorld::SafePtr> mHitProps;
            std::vector<MWWorld::SafePtr> mHitRagdolls;
            std::optional<PendingRagdollContact> mPendingRagdoll;
        };
        ActiveMeleeStroke mActiveStroke;
        struct ScopedStrokeFlags;
        struct SweepStrokeParams
        {
            std::string mGroup;
            int mAttackType = ESM::Weapon::AT_Slash;
            float mStrength = 1.f;
            float mWindUp = -1.f;
            float mComboMultiplier = 1.f;
            float mComboPush = 0.f;
            float mWindowStart = -1.f;
            bool mOffhand = false;
            bool mSecondStroke = false;
            bool mFast = false;
            bool mSlashRight = false;
            bool mRush = false;
            bool mFalling = false;
            bool mShieldRush = false;
            bool mHitKeySeen = false;
            bool mUseInventorySlot = true;
        };
        bool hasVisibleCarriedShield() const;
        ActiveMeleeStroke buildSweepStroke(const SweepStrokeParams& params) const;
        ActiveMeleeStroke makeMeleeStroke(
            std::string group, int attackType, float strength, float windUp, bool offhand = false);
        ActiveMeleeStroke makeNpcActionMeleeStroke(
            float strength, float extraPush, bool secondStroke, float windowStart, bool hitKeySeen = false);
        void resetTransientBrutalCombatState(bool resetButton = false);
        void resetBrutalGuardAndPairedState();
        void reattachCrossbowBoltIfReloading() const;
        float mBrutalGuardHeld{ 0.f };
        bool mBrutalChargedHold = false;
        bool mBrutalGuardCharge = false;
        bool mBrutalUseButton = false;
        float mBrutalUseHeld = 0.f;
        bool mBrutalAttackCancelled = false; // Wait for Use up after a block cancellation.
        bool mBrutalCancelBlockHeld = false;
        std::uint64_t mBrutalAcceptedStrikes = 0;
        float mBrutalFallPeakZ{ 0.f };
        bool mBrutalFallReleased{ false }; // A short tap still finishes the minimum raise.
        bool mBrutalFallQuick = false; // Airborne tap uses the overhead motion with ordinary quick damage.
        bool mBrutalFallPreview = false; // Airborne preparation before the quick/heavy decision.
        float mBrutalSlideAge{ 0.f };
        float mBrutalSlideExitAge{ 0.f };
        float mBrutalSlideExitBlend{ 1.f };
        float mBrutalSlideTravelTime{ 0.f };
        bool mBrutalSlideStopped{ false };
        osg::Vec3f mBrutalSlideTravelStart;
        float mBrutalSlidePitchLimit{ osg::PI_2f };
        float mBrutalSlidePitchEntry{ osg::PI_2f };
        float mBrutalSlidePitchExitStart{ osg::PI_2f };
        int mBrutalSlidePitchPhase{ 0 };
        bool mResetIdleOnAttackEnd{ false };
        std::string mPairedGroup;


        JumpingState mJumpState{ JumpState_None };
        std::string mCurrentJump;
        bool mInJump{ false };

        ESM::RefId mWeaponTypeId;
        std::string mCurrentWeapon;
        ESM::RefNum mBrutalWipeWeapon;
        bool mBrutalWipeManual = false;
        double mBrutalBowRepeatUntil = -1.;
        bool mBrutalBowRepeatQueued = false;
        bool mBrutalBowFastDraw = false;

        float mAttackWindUp{ -1.f };
        float mAttackStrength{ -1.f };
        bool mReadyToHit{ false };
        bool mBrutalBoltHeld = false;
        MWWorld::Ptr mAttackVictim;
        osg::Vec3f mAttackHitPos;
        bool mAttackSuccess{ false };
        int mAttackContactPart = -1;

        bool mSkipAnim{ false };

        // counted for skill increase
        float mSecondsOfSwimming{ 0.f };
        float mSecondsOfRunning{ 0.f };

        MWWorld::ConstPtr mHeadTrackTarget;

        float mTurnAnimationThreshold{
            0.f
        }; // how long to continue playing turning animation after actor stopped turning
        float mBrutalNpcMovementStopAge{ 0.f };
        bool mBrutalNpcStrafePose{ false };

        std::string mAttackType; // slash, chop or thrust
        bool mNpcReverseSwing = false;
        bool mNpcNextReverseSwing = false;

        bool mCanCast{ false };

        bool mCastingScriptedSpell{ false };

        bool mIsMovingBackward{ false };
        osg::Vec2f mSmoothedSpeed;

        std::string_view getMovementBasedAttackType() const;
        std::string getAttackAnimationType() const;

        void clearStateAnimation(std::string& anim) const;
        void resetCurrentJumpState();
        void resetCurrentMovementState();
        void resetCurrentIdleState();
        void resetCurrentHitState();
        void resetCurrentWeaponState();
        void resetCurrentDeathState();

        void refreshCurrentAnims(CharacterState idle, CharacterState movement, JumpingState jump, bool force = false);
        void refreshHitRecoilAnims();
        bool collapseIntoRagdoll(bool swimming);
        void finishPlayerKnockdownRecovery();
        void refreshJumpAnims(JumpingState jump, bool force = false);
        void refreshMovementAnims(CharacterState movement, bool force = false);
        bool usesBrutalNpcMeleeMovement() const;
        void refreshIdleAnims(CharacterState idle, bool force = false);

        bool updateWeaponState();
        void updateIdleStormState(bool inwater);
        bool mStormLoweringForWeapon = false;
        bool mDeferringCarriedLeft = false;

        std::string chooseRandomAttackAnimation() const;
        static bool isRandomAttackAnimation(std::string_view group);

        bool isMovementAnimationControlled() const;
        bool isUpperBodyRecovery() const;

        void updateAnimQueue();
        void playAnimQueue(bool useLoopStart = false);

        void updateHeadTracking(float duration);

        void updateMagicEffects() const;

        void playDeath(float startpoint, CharacterState death);
        CharacterState chooseRandomDeathState() const;
        void playRandomDeath(float startpoint = 0.0f);

        /// choose a random animation group with \a prefix and numeric suffix
        /// @param num if non-nullptr, the chosen animation number will be written here
        std::string chooseRandomGroup(const std::string& prefix, int* num = nullptr) const;

        bool updateCarriedLeftVisible(ESM::RefId weaptype) const;
        ESM::RefId brutalAnimationWeaponType(ESM::RefId weaponType) const;
        void normalizeBrutalDualDaggers();
        bool hasBrutalOffhandDagger() const;
        bool brutalStaffSecondStrike() const;
        int mBrutalOffhandType = -1; // Attack type awaiting the left dagger's strike.
        float mBrutalOffhandStrength = 0.f;

        std::string fallbackShortWeaponGroup(
            const std::string& baseGroupName, MWRender::Animation::BlendMask* blendMask = nullptr) const;

        std::string_view getWeaponAnimation(ESM::RefId weaponType) const;
        std::string_view getWeaponShortGroup(ESM::RefId weaponType) const;

        bool getAttackingOrSpell() const;
        void setAttackingOrSpell(bool attackingOrSpell) const;

        std::string_view getDesiredAttackType() const;

        struct PendingAdrenalineCounter
        {
            MWWorld::SafePtr mTarget;
            uint64_t mClashId = 0;
            float mPlayerTimeToHit = 0.22f;
            double mQueuedAtSim = 0.0;
        };
        std::optional<PendingAdrenalineCounter> mPendingAdrenalineCounter;

        void prepareHit();
        void tryBeginInFlightAdrenalineCounter();
        void updatePendingAdrenalineCounter(float duration);
        void resolveMeleeHit();
        void applyMeleeImpact(int attackType, const std::string* swordKey = nullptr);
        bool canPlayGroundFinisher() const;
        std::optional<osg::Vec3f> groundFinisherContact(
            const MWWorld::Ptr& target, bool lockedTarget, int attackType) const;
        bool startGroundFinisher();
        bool updateGroundFinisher();
        bool updateGroundFinisherVictim();
        void releaseGroundFinisherVictim(const MWWorld::Ptr& victim);
        void cancelGroundFinisher();
        void hitGroundFinisher();
        void onGroundFinisherPullOut();
        bool canPlayBackstab(bool executing = false) const;
        void captureBrutalAttackStealth() const;
        bool isBackstabVictimEligible(const MWWorld::Ptr& target) const;
        bool isValidBackstabTarget(const MWWorld::Ptr& target, bool maintain) const;
        MWWorld::Ptr findBackstabTarget(bool maintain) const;
        void enterBackstabStance(const MWWorld::Ptr& target);
        bool startBackstabExecution(const MWWorld::Ptr& victim);
        bool updateBackstab();
        void cancelBackstab(bool playCancelAnim = false);
        void onBackstabStab(int step);
        void onBackstabRelease();
        bool updateBackstabVictim(float duration);
        void releaseBackstabVictim(const MWWorld::Ptr& victim);
        bool canEnterDaggerThrowStance(bool* outHasAdrenaline = nullptr) const;
        bool isDaggerThrowVictimEligible(
            const MWWorld::Ptr& victim, bool hasAdrenaline, bool maintain = false, bool* outFleeBack = nullptr) const;
        MWWorld::Ptr findDaggerThrowTarget(bool maintain, bool hasAdrenaline,
            const MWWorld::Ptr& preferred = MWWorld::Ptr(), bool* outFleeBack = nullptr) const;
        bool updateDaggerThrowStance(float duration);
        void cancelDaggerThrowStance(bool playCancelAnim = false, bool resumeChargedHold = false);
        bool startAdrenalineDaggerThrow(const MWWorld::Ptr& victim, bool usesAdrenaline = true);
        bool canPlayAdrenalineFinisher(bool executing = false) const;
        MWWorld::Ptr findAdrenalineFinisherTarget(
            BrutalAdrenalineFinisherKind& outKind, osg::Vec3f& outGoal) const;
        bool startAdrenalineFinisher();
        bool updateAdrenalineFinisher(float duration);
        void cancelAdrenalineFinisher(bool applyWear = true);
        void onAdrenalineImpaleHit();
        void onAdrenalineImpaleKickHit();
        void onAdrenalineDaggerThrowRelease();
        void onAdrenalineDaggerThrowImpact();
        bool updateAdrenalineFinisherVictim(float duration);
        void releaseAdrenalineFinisherVictim(const MWWorld::Ptr& victim);

        void unpersistAnimationState();

        void playBlendedAnimation(const std::string& groupname, const MWRender::AnimPriority& priority, int blendMask,
            bool autodisable, float speedmult, std::string_view start, std::string_view stop, float startpoint,
            uint32_t loops, bool loopfallback = false) const;

    public:
        CharacterController(const MWWorld::Ptr& ptr, MWRender::Animation& anim);
        virtual ~CharacterController();

        CharacterController(const CharacterController&) = delete;
        CharacterController(CharacterController&&) = delete;

        void detachAnimation();

        const MWWorld::Ptr& getPtr() const { return mPtr; }

        void handleTextKey(std::string_view groupname, SceneUtil::TextKeyMap::ConstIterator key,
            const SceneUtil::TextKeyMap& map) override;

        // Be careful when to call this, see comment in Actors
        void updateContinuousVfx() const;

        void updatePtr(const MWWorld::Ptr& ptr);

        void update(float duration);

        bool onOpen() const;
        void onClose() const;

        void persistAnimationState() const;
        bool playGroup(std::string_view groupname, int mode, uint32_t count, bool scripted = false);
        bool playGroupLua(std::string_view groupname, float speed, std::string_view startKey, std::string_view stopKey,
            uint32_t loops, bool forceLoop);
        void enableLuaAnimations(bool enable);
        void skipAnim();
        bool isAnimPlaying(std::string_view groupName) const;
        bool isScriptedAnimPlaying() const;
        void clearAnimQueue(bool clearScriptedAnims = false);

        enum KillResult
        {
            Result_DeathAnimStarted,
            Result_DeathAnimPlaying,
            Result_DeathAnimJustFinished,
            Result_DeathAnimFinished
        };
        KillResult kill();

        void resurrect();
        bool isDead() const { return mDeathState != CharState_None; }

        void forceStateUpdate();
        // Full-body recovery; group is a preferred reaction clip (falls back to brutal_hit).
        bool stagger(std::string_view group = {}, float maximumDuration = 0.f);
        // Dark Messiah's ACT_GRAB_WEAPON: the NPC crouches and, at the clip's "pickup contact",
        // takes this loose weapon or shield straight into its hand without drawing it.
        bool canBrutalPickup() const;
        bool hasClearBrutalPickupLine(const MWWorld::Ptr& item) const;
        bool hasClearBrutalPickupReach(const MWWorld::Ptr& item) const;
        bool startBrutalPickup(const MWWorld::Ptr& item);
        // The pickup clip is playing, including the rise after the item was taken.
        bool isBrutalPickingUp() const;
        bool isBrutalSprinting() const { return mBrutalSprinting; }
        bool isBrutalCrouchSprinting() const { return mBrutalCrouchSprinting; }
        bool startBrutalRangedDefense(const MWWorld::Ptr& target);
        bool isBrutalBowKicking() const;
        void updateRangedSearch(bool searching);
        void cancelMissileWindup();
        bool usesNpcMeleeRig() const;
        bool usesCreatureSpecials() const;
        bool canCreatureSpecialKick() const;
        bool canCreatureSpecialJump() const;
        bool canCreatureSpecialGrab() const;
        bool canCreatureSpecialGuard() const;
        bool canCreatureSpecialBash() const;
        bool hasBrutalNpcAction(BrutalNpcAction action) const;
        bool hasPairedNpcAction(BrutalNpcAction action) const;
        float getNpcPairedReach() const;
        float getNpcMeleeReach() const;
        bool startNpcApproach(
            const NpcApproach& plan, const MWWorld::Ptr& target, float retreatSpeed, bool forced = false);
        bool isApproaching() const { return mBrutalApproach.active(); }
        bool isLeapAirborne() const { return mBrutalApproach.jump() && mBrutalApproach.launched && !mBrutalApproach.planted; }
        BrutalNpcCombat::Group getBrutalNpcGroup(const MWWorld::Ptr& target) const;
        bool startBrutalNpcAction(BrutalNpcAction action, const MWWorld::Ptr& target,
            BrutalNpcCombat::Intent intent = BrutalNpcCombat::Intent::Ordinary,
            const BrutalNpcCombat::Group* attackers = nullptr, bool forced = false,
            float counterContactOverride = 0.f);
        bool readyToDodgeBrutalKick() const;
        void cancelBrutalNpcAction();
        bool isBrutalNpcActionActive() const { return mBrutalNpcAction != BrutalNpcAction::None; }
        bool isBrutalNpcDodging() const;
        bool isBrutalNpcDodgeEscapePhase() const;
        bool isBrutalNpcActionOffensive() const;
        BrutalNpcAction getBrutalNpcAction() const { return mBrutalNpcAction; }
        bool isBrutalPlayerKicking() const;
        bool isBrutalPlayerBashing() const;
        bool isBrutalPlayerChargingAttack() const;
        bool canSwordClinch() const;
        /// The active stroke is past its windup and, for a leap, planted again.
        bool hasActiveStrokeSwingStarted() const;
        /// A full-strength swing of either hand, already swinging but not landed and not at its hit moment yet.
        bool isBrutalChargedStrokeActive() const;
        bool hasPhysicalDeath() const;
        void playPairedAnimation(std::string_view group, float speed = 1.f, float startPoint = 0.f);
        void finishPairedAnimation(bool preserveRecovery);
        bool updatePairedAnimation(float duration);

        void cancelAttackForKick();
        void cancelNpcAttackWindup();
        void armBrutalPlayerKick(const MWBase::MechanicsManager::BrutalPlayerKickConfig& config);
        void cancelBrutalPlayerKick();
        void updateBrutalPlayerKick(float duration);
        void cancelBrutalActionsForFormChange();
        void hitBrutalBowKick();
        void updateBrutalNpcAction();
        void handleBrutalNpcActionKey(std::string_view action);
        bool hasBrutalNpcActionWeapon() const;
        bool hitBrutalNpcGuardBreaker();
        void hitBrutalNpcActionStrike(float strength, float extraPush);
        void updateBrutalWounded();
        void updateBrutalPickup();
        bool takeBrutalPickup(const MWWorld::Ptr& item, bool allowWaterReach = false);
        void updateBrutalShieldBlock(float duration);
        void updateBrutalNpcGuard(float duration);
        void updateBrutalNpcGuardTarget(bool enabled, bool shield, float duration);
        void updateBrutalPlayerSteps(float duration, CharacterState movestate, bool grounded, float cadence);
        ESM::RefNum getWeaponWipeItem(bool manual) const;
        bool updateBrutalWeaponWipe(int requestKind);
        void cancelBrutalWeaponWipe();
        bool updateBrutalCombo(bool freshPress);
        void prepareBrutalCombo();
        bool canBrutalRush() const;
        bool startBrutalRush();
        void updateBrutalRushMotion(float from, float to);
        void updateBrutalSlide(float duration);
        void cancelBrutalSlide();
        void cancelBrutalCombo();
        bool brutalChargedAvailable() const;
        bool usesBrutalStrikeSet() const;
        float brutalChargeThreshold() const;
        void startBrutalWindup();
        void cancelBrutalAttackForBlock();
        bool brutalFastAvailable() const;
        void chooseBrutalChargedAttack();
        bool brutalActiveKey(const std::string& key) const;
        bool isBrutalDaggerSet() const;
        bool isBrutalChainStaff() const;
        bool usesBrutalPairedWeapon() const;
        bool isBrutalHalberd() const;
        bool isBrutalWallWeapon() const;
        void startBrutalFastClip(const std::string& key, BrutalFast phase);
        void startBrutalFastNext();
        int getBrutalSpearStrafe() const;
        void resetBrutalFastContinuation();
        bool startBrutalChargedHold();
        void updateBrutalFast(bool& animPlaying, float& complete);
        void brutalFastHit(std::string_view action, const std::string* swordKey);
        void finishSwordWallSweep(bool blocked) override;
        void onWeaponSweepSampled(
            std::uint64_t swing, const MWRender::WeaponSweepResult& result, bool wallBlocked) override;
        bool canUseWeaponSweep(unsigned mount = 0u, const ESM::RefId& weaponTypeOverride = {}) const;
        void beginMeleeStroke(ActiveMeleeStroke stroke);
        void finalizeMeleeStroke(bool cancelled, bool preserveClash = false);
        void applyBrutalComboPush(const MWWorld::Ptr& victim, float push, bool falling) const;
        bool brutalBounce();
        bool startBrutalDeflectBounce();
        void updateBrutalWallSweep(float duration);
        void brutalGuardAttack();
        void brutalComboHit(float ratio, float push, bool falling, bool slashRight = false);
        bool isBrutalComboActive() const { return mBrutalCombo != BrutalCombo::None; }
        bool isBrutalShieldBlocking() const { return mBrutalBlock != BrutalBlock::None; }

        bool isAttackPreparing() const;
        bool isCastingSpell() const;
        bool isReadyToBlock() const;
        bool isKnockedDown() const;
        bool isKnockedOut() const;
        bool isRecovery() const;
        bool isFullBodyRecovery() const { return isRecovery() && !isUpperBodyRecovery(); }
        bool isSneaking() const;
        bool isRunning() const;
        bool isTurning() const;
        bool isAttackingOrSpell() const;
        bool isMissileAttackActive() const;

        void setVisibility(float visibility) const;
        void setDetachedVisibility(
            float torsoVisibility, const MWWorld::DetachedFragmentValues& fragmentVisibilities) const;
        void castSpell(const ESM::RefId& spellId, bool scriptedSpell = false);
        void setAIAttackType(std::string_view attackType);
        static std::string_view getRandomAttackType();

        bool readyToPrepareAttack() const;
        bool readyToStartAttack() const;
        bool isBrutalMeleeAttackActive() const;
        // Adaptive defence may replace a small upper-body flinch, never a full stagger.
        bool readyToStartBrutalGuard(bool adrenalineClash = false) const;
        bool tryRaiseBrutalNpcGuard(double duration, bool missile = false, bool adrenalineClash = false);

        float calculateWindUp() const;
        /// Longest full melee swing of the currently selected animation set, in seconds.
        float getAIMeleeTimeToHit() const;

        float getAttackStrength() const;

        /// @see Animation::setActive
        void setActive(int active) const;

        /// Make this character turn its head towards \a target. To turn off head tracking, pass an empty Ptr.
        void setHeadTrackTarget(const MWWorld::ConstPtr& target);

        void playSwishSound() const;

        float getAnimationMovementDirection() const;

        MWWorld::MovementDirectionFlags getSupportedMovementDirections() const;
    };
}

#endif /* GAME_MWMECHANICS_CHARACTER_HPP */
