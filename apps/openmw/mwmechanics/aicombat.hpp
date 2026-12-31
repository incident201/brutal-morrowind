#ifndef GAME_MWMECHANICS_AICOMBAT_H
#define GAME_MWMECHANICS_AICOMBAT_H

#include "aitemporarybase.hpp"
#include "archertactics.hpp"
#include "brutalcounter.hpp"
#include "brutalmissileguard.hpp"

#include <vector>
#include "aitimer.hpp"
#include "movement.hpp"
#include "typedaipackage.hpp"

#include "../mwbase/luamanager.hpp"
#include "../mwworld/cellstore.hpp" // for Doors

#include <components/esm3/loadpgrd.hpp>

namespace ESM
{
    namespace AiSequence
    {
        struct AiCombat;
    }
}

namespace MWMechanics
{
    class Action;

    float projectileLeadTime(float speed, float perpendicularSpeed, float radialSpeed, float distance, float projection);

    bool aimsMissileAt(const MWWorld::Ptr& shooter, const MWWorld::Ptr& defender);

    /// \brief This class holds the variables AiCombat needs which are deleted if the package becomes inactive.
    struct AiCombatStorage : AiTemporaryBase
    {
        float mAttackCooldown;
        ArcherTactics mArcher;
        AiReactionTimer mReaction;
        float mTimerCombatMove;
        bool mReadyToAttack;
        bool mAttack;
        float mAttackRange;
        bool mCombatMove;
        bool mRotateMove;
        osg::Vec3f mLastTargetPos;
        const MWWorld::CellStore* mCell;
        std::unique_ptr<Action> mCurrentAction;
        float mActionCooldown;
        float mStrength;
        bool mForceNoShortcut;
        ESM::Position mShortcutFailPos;
        MWMechanics::Movement mMovement;

        enum FleeState
        {
            FleeState_None,
            FleeState_Idle,
            FleeState_RunBlindly,
            FleeState_RunToDestination
        };
        FleeState mFleeState;
        bool mLOS;
        float mUpdateLOSTimer;
        float mFleeBlindRunTimer;
        ESM::Pathgrid::Point mFleeDest;
        float mFleeDestTimer = 0.0f;
        float mFleeStuckTimer = 0.0f;
        osg::Vec3f mFleeLastPos{};
        bool mFleeHasLastPos = false;
        bool mFleeHasFailedDest = false;
        ESM::Pathgrid::Point mFleeFailedDest{};

        bool mUseCustomDestination;
        osg::Vec3f mCustomDestination;

        // Health at the last AI decision catches damage outside the native hit handler.
        float mBrutalLastHealth = -1.f;
        bool mBrutalFleeing = false;

        // Dark Messiah's ACT_GRAB_WEAPON (AiCombat::updateBrutalPickup): the loose item this NPC goes
        // for, whether it is a shield, the crouch, the item's last position and how long it lay
        // still, the time spent going to it, the next search and the items it gave up.
        ESM::RefNum mBrutalPickupItem;
        bool mBrutalPickupShield = false;
        bool mBrutalPickupCrouching = false;
        osg::Vec3f mBrutalPickupLastPos;
        float mBrutalPickupStill = 0.f;
        float mBrutalPickupTime = 0.f;
        float mBrutalPickupScan = 0.f;
        float mBrutalPickupPriorityScan = 0.f;
        bool mBrutalPickupPreferAction = false;
        float mBrutalPickupGearScan = 0.f;
        bool mBrutalPickupCachedArmed = false;
        bool mBrutalPickupCachedHasShield = false;
        ESM::RefId mBrutalPickupCachedRightId;
        int mBrutalPickupCachedRightCount = 0;
        ESM::RefId mBrutalPickupCachedLeftId;
        int mBrutalPickupCachedLeftCount = 0;
        ESM::RefId mBrutalPickupCachedAmmoId;
        int mBrutalPickupCachedAmmoCount = 0;
        MWWorld::SafePtr mBrutalPickupCachedTarget;
        bool mBrutalPickupCachedRightHealthy = false;
        bool mBrutalPickupCachedLeftHealthy = false;
        osg::Vec3f mBrutalPickupActorLast; // the NPC's position in the direct approach
        float mBrutalPickupStall = 0.f; // seconds the direct approach has not advanced
        struct PickupRejection
        {
            ESM::RefNum item;
            osg::Vec3f position;
            double retryAt;
        };
        std::vector<PickupRejection> mBrutalPickupRejected;

        // Dark Messiah guard pacing (npc_guard.qct, mm_game_settings.txt).
        bool mDmBerserk = false;
        float mDmRhythmTimer = 0.f;
        float mDmTargetPassive = 0.f;
        float mDmDodgeCooldown = 0.f;
        float mDmRetreatPursuit = 0.f;
        float mDmApproachProbe = 0.f;
        float mDmPreventiveTimer = 0.f;
        float mDmTargetGuardTime = 0.f;
        float mDmChargedHold = 0.f;
        float mDmBlockAttackCooldown = 0.f;
        float mDmGuardBreakerCooldown = 0.f;
        float mDmMeleeKickCooldown = 0.f;
        float mDmKickDodgeCooldown = 0.f;
        float mDmChargeInterruptCooldown = 0.f;
        float mDmSpecialCooldown = 0.f;
        float mDmBackstepCooldown = 0.f;
        bool mDmClosingForGuardBreak = false;
        float mDmCloseTargetGap = 56.f;
        double mDmCloseInUntil = 0.;
        double mDmCloseInCooldownUntil = 0.;
        bool mDmImmediateAttack = false;
        float mDmTargetAttackHoldTime = 0.f;
        float mDmChargeReactThreshold = 0.f;
        int mDmLastMove = 0; // 1=chop, 2=slash, 3=thrust, 4=right, 5=fast, 6=bash, 7=kick, 8=block_attack
        // 9=ordinary counter, 10=dodge, 11=haft, 12=retreat thrust, 13=kick/swing, 14=riposte
        int mDmGuardBlocksAtStart = 0;
        int mDmGuardBlocksChecked = 0;
        bool mDmGuardPauseRolled = false;
        int mDmGuardCounterBlocks = 2;
        double mDmGuardDamageCheckedAt = -1e9;
        bool mDmSawEarlyCharge = false;
        bool mDmRecoveryAttack = false;
        bool mDmSawTargetAttack = false;
        bool mDmSawTargetKick = false;
        bool mDmWatchingFlank = false;
        bool mDmSawTargetCharge = false;
        bool mDmChargeGuard = false;
        bool mDmKickGuard = false;
        bool mDmBackstep = false; // owns the timed melee retreat, not a ranged actor's backing up
        BrutalCounter::State mDmCounter;
        MWWorld::SafePtr mDmCounterTarget;
        MWWorld::SafePtr mDmPressureTarget;
        BrutalMissileGuard::State mDmMissile;
        bool mDmMissileGuard = false;
        bool mDmMissileAimed = false;
        void publishCounterState(const MWWorld::Ptr& actor) const;
        // Pursuit is independent of attack readiness: a withdrawing target may need
        // following through the whole authored swing, even while already in reach.
        bool mDmPursuing = false;
        bool mDmTargetWithdrawing = false;
        bool mDmHaveTargetPosition = false;
        osg::Vec3f mDmPreviousTargetPosition;
        osg::Vec3f mDmPreviousActorPosition;
        float mDmTargetAwaySpeed = 0.f;
        float mDmTargetSpeed = 0.f;
        float mDmActorTowardSpeed = 0.f;
        float mDmStrikeRange = 0.f;
        float mDmTimeToHit = 0.f;
        // Spreading around a shared target: the side to drift (-1 left, 1 right, 0 none),
        // its next re-evaluation, and whether the strafe currently owns mMovement.
        float mBrutalSpreadSide = 0.f;
        float mBrutalSpreadTimer = 0.f;
        bool mBrutalSpreading = false;

        // Ephemeral blind combat & prolonged-undetection state against hidden players (#157).
        struct BlindCombatState
        {
            bool mActive = false;
            float mUndetectedTimer = 0.f;
            float mFlurryTimer = 0.f;
            float mSearchTimer = 0.f;
            float mSweepPhase = 0.f;
            float mSwingCooldown = 0.f;
            float mBumpCooldown = 0.f;
            float mAimYaw = 0.f;
            float mAimPitch = 0.f;
            osg::Vec3f mSearchPos;
            const MWWorld::CellStore* mSearchCell = nullptr;
            bool mHasSearchPos = false;
            bool mReachedSearchPos = false;
            double mHandledHitFromAt = -1e9;
            double mHandledLandedAt = -1e9;
        } mBlind;

        void updateDarkMessiah(float duration, const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
            CharacterController& characterController, bool externalMelee = false);

        AiCombatStorage();

        void startCombatMove(bool isDistantCombat, float distToTarget, float rangeAttack, const MWWorld::Ptr& actor,
            const MWWorld::Ptr& target, const CharacterController& characterController);
        void updateCombatMove(float duration);
        void stopCombatMove();
        void startAttackIfReady(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
            CharacterController& characterController, const ESM::Weapon* weapon, bool distantCombat, bool canShout);
        void updateAttack(const MWWorld::Ptr& actor, CharacterController& characterController);
        void stopAttack();

        void startFleeing();
        void stopFleeing();
        bool isFleeing() const;
    };

    /// \brief Causes the actor to fight another actor
    class AiCombat final : public TypedAiPackage<AiCombat>
    {
    public:
        /// Constructor
        /** \param actor Actor to fight **/
        explicit AiCombat(const MWWorld::Ptr& actor);

        explicit AiCombat(const ESM::AiSequence::AiCombat* combat);

        void init();
        static void clearBrutalPickupClaims();
        void updateFleeing(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration,
            MWWorld::MovementDirectionFlags supportedMovementDirections, AiCombatStorage& storage);
        bool updateBrutalPostCombatPickup(const MWWorld::Ptr& actor, CharacterController& characterController,
            AiCombatStorage& storage, float duration);
        void cancelBrutalPostCombatPickup(const MWWorld::Ptr& actor, AiCombatStorage& storage);

        bool execute(const MWWorld::Ptr& actor, CharacterController& characterController, AiState& state,
            float duration) override;

        /// Run Brutal Morrowind's tactical combat overlay (pickup, bow kick, active guard,
        /// reactive dodges/counters, and 1H special attack interception) when an external Lua AI
        /// (e.g. Mercy: CAO) owns locomotion and attack pacing via enableAI(false).
        /// Returns the control lock level: 0 none, 1 block attack (missile guard),
        /// 2 guard melee lock (block attack + move), 3 full lock (pickup/action/bow kick/paired anim).
        int executeBrutalExternalAI(const MWWorld::Ptr& actor, CharacterController& characterController,
            AiState& state, float duration, const MWBase::LuaManager::ActorControls& luaControls);

        static constexpr AiPackageTypeId getTypeId() { return AiPackageTypeId::Combat; }

        static constexpr Options makeDefaultOptions()
        {
            AiPackage::Options options;
            options.mPriority = 1;
            options.mCanCancel = false;
            options.mShouldCancelPreviousAi = false;
            return options;
        }

        /// Return the combat target if it is an actor, otherwise an empty Ptr.
        MWWorld::Ptr getTarget() const override;

        void writeState(ESM::AiSequence::AiSequence& sequence) const override;

    private:
        /// Returns true if combat should end
        bool attack(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage,
            CharacterController& characterController);

        void updateLOS(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration, AiCombatStorage& storage);
        void finishCombatOnTimeout(
            const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage) const;
        // Returns -1 when combat timed out, 1 when blind combat owns this frame, 0 otherwise.
        int updateBlindCombat(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
            CharacterController& characterController, AiCombatStorage& storage, float duration,
            bool magicalConcealment);

        void approachPlayerGrab(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
            CharacterController& characterController, AiCombatStorage& storage, float duration);
        void updateBrutalPursuit(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage);

        /// An NPC without a weapon goes for one lying nearby, then for a shield right beside it.
        /// Returns true while this owns the actor's movement and actions.
        void updateBrutalSpread(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage,
            float duration);
        bool updateBrutalPickup(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
            CharacterController& characterController, AiCombatStorage& storage, float duration,
            bool externalAI = false);
        void cancelBrutalPickup(const MWWorld::Ptr& actor, AiCombatStorage& storage);


        /// Transfer desired movement (from AiCombatStorage) to Actor
        void updateActorsMovement(const MWWorld::Ptr& actor, float duration, AiCombatStorage& storage);
        void rotateActorOnAxis(const MWWorld::Ptr& actor, int axis, MWMechanics::Movement& actorMovementSettings,
            AiCombatStorage& storage);
    };

}

#endif
