#ifndef GAME_RENDER_NPCANIMATION_H
#define GAME_RENDER_NPCANIMATION_H

#include <string>
#include <tuple>

#include "actoranimation.hpp"
#include "animation.hpp"
#include "npcblood.hpp"
#include "weaponactoranimation.hpp"

#include <components/esm3/refnum.hpp>
#include <components/vfs/pathutil.hpp>

#include "../mwworld/inventorystore.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>
#include <osg/observer_ptr>

namespace ESM
{
    struct NPC;
    struct BodyPart;
    struct ReleasedEquipmentState;
}

namespace MWSound
{
    class Sound;
}

namespace MWPhysics
{
    struct HeldObjectGrip;
    class RayCastingInterface;
}

namespace SceneUtil
{
    class MorphGeometry;
}

namespace MWRender
{

    class RotateController;
    class HeadAnimationTime;
    class PlayerViewCollision;
    class PlayerShadowPose;
    struct PlayerViewGaze;
    struct DecapitationGeometry;
    struct LimbSeveringGeometry;
    class ClippedRenderPrewarm;
    class NpcWeaponPreloader;
    struct PreloadedWeaponClips;

    class NpcAnimation : public WeaponActorAnimation, public MWWorld::InventoryStoreListener
    {
    public:
        static bool isDormantCorpseController(const osg::Callback& callback);
        void equipmentChanged() override;
        void setWeaponPreloader(const std::shared_ptr<NpcWeaponPreloader>& preloader);
        void itemAdded(const MWWorld::ConstPtr& item, int count) override;
        void itemRemoved(const MWWorld::ConstPtr& item, int count) override;
        void removeFromScene() override;

    public:
        typedef std::map<ESM::PartReferenceType, std::string> PartBoneMap;

        enum ViewMode
        {
            VM_Normal,
            VM_FirstPerson,
            VM_HeadOnly
        };

        enum class FirstPersonBody
        {
            None,
            Visible,
            Shadow
        };

        struct SwordWallContact
        {
            bool armed = false, pending = false, soundPlayed = false;
            std::uint64_t count = 0, swing = 0, sounds = 0;
            unsigned int frame = 0, samples = 0;
            float sourceTime = 0.f, sweepFraction = 0.f;
            unsigned int sweepSegments = 0, sweepCandidates = 0, sweepConfirmed = 0;
            float sweepMilliseconds = 0.f;
            std::string key, kind, mount;
            MWWorld::SafePtr target;
            std::string material = "unknown";
            osg::Vec3f position, normal, previousBase, previousTip, bladeBase, bladeTip, sweepFrom, sweepTo;
            osg::Vec3f currentBase, currentTip, currentContactPoint;
        };

        struct HeldGripPose
        {
            unsigned frame = 0;
            float time = 0.f;
            bool picking = false;
            osg::Vec3f offset, retreat, rightHand, leftHand, item;
        };

        // Read-only controller snapshot for comparing real input and rendered
        // weapon lifecycles. It never selects or advances an animation.
        struct WeaponCycleState
        {
            std::string_view phase = "none";
            int index = 0, upperBody = 0;
            bool queued = false, button = false, readyToHit = false;
            float held = 0.f;
            bool chargedHold = false, guardCharge = false;
            float useHeld = 0.f;
            std::uint64_t acceptedStrikes = 0;
        };

    private:
        static const PartBoneMap sPartList;

        // Opt-in private geometry audit. The callback samples after the whole
        // object update traversal, after the rendered ragdoll bones are assigned.
        struct GarmentAudit;
        std::unique_ptr<GarmentAudit> mGarmentAudit;
        void updateRagdollGarmentAudit(float timepassed);
        void dumpRagdollGarmentForAudit(osg::NodeVisitor& visitor);
        struct GarmentCoverage;
        struct BloodDecals;
        std::shared_ptr<BloodDecals> mBloodDecals;
        struct WeaponBloodView;
        std::shared_ptr<WeaponBloodView> mWeaponBloodView;
        void updateWeaponBlood(float dt);
        void rebuildBloodDecals();
        void refreshCutBloodDecals();
        bool useBrutalStaffSet() const override;
        void prewarmBloodDecals();
        void transferBloodDecalsToHead(DecapitationGeometry& target, bool bindSources = false);
        void transferBloodDecalsToLimbs(LimbSeveringGeometry& target, bool bindSources = false);
        std::unique_ptr<GarmentCoverage> mGarmentCoverage;
        bool mGarmentCoveragePrepared = false, mGarmentWasRagdoll = false;
        double mGarmentRagdollAge = 0.;
        void clearRagdollGarmentCoverage();
        void prepareRagdollGarmentCoverage();
        void updateRagdollGarmentCoverage(float timepassed);
        void evaluateRagdollGarmentCoverage(osg::NodeVisitor& visitor);

        std::array<bool, ESM::PRT_Count> mDecapitationReplacedParts{};
        std::array<bool, ESM::PRT_Count> mLimbReplacedParts{};
        bool collectCutSources(CutSources& out) override;
        void commitCutSources(const CutSources& sources) override;
        void bindCutDecals(LimbSeveringGeometry& geometry) override;
        bool rebuildStandaloneHead(bool prewarmOnly = false) override;
        bool canPrewarmDecapitationMaterial() const override;
        bool hasPendingDecapitationWarm() const override { return bool(mDecapitationRenderPrewarm); }
        unsigned getLimbReplacedPartMask() const override;
        std::unique_ptr<ClippedRenderPrewarm> mDecapitationRenderPrewarm;

        // Bounded Parts
        // Only worn clothing and armor, slots Helmet through Robe. Carried
        // items and ammunition always use the normal attachment path.
        using Outfit = std::array<ESM::RefId, MWWorld::InventoryStore::Slot_Robe + 1>;
        std::optional<Outfit> mAttachedOutfit;
        PartHolderPtr mObjectParts[ESM::PRT_Count];
        std::array<std::string, ESM::PRT_Count> mPartModels;
        std::array<std::string, ESM::PRT_Count> mFirstPersonWristCoverage;
        std::array<ESM::RefId, ESM::PRT_Count> mSoundIds;

        const ESM::NPC* mNpc;
        VFS::Path::Normalized mHeadModel;
        VFS::Path::Normalized mHairModel;
        ViewMode mViewMode;
        struct PlayerDeathView
        {
            ViewMode mPrevious;
            KeyframeList mKeyframes;
        };
        std::unique_ptr<PlayerDeathView> mPlayerDeathView;
        std::unique_ptr<PlayerViewCollision> mViewCollision;
        bool mShowWeapons;
        bool mShowCarriedLeft;

        enum NpcType
        {
            Type_Normal,
            Type_Werewolf,
            Type_Vampire
        };
        NpcType mNpcType;

        int mPartslots[ESM::PRT_Count]; // Each part slot is taken by clothing, armor, or is empty
        int mPartPriorities[ESM::PRT_Count];

        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mClinchSourcePose;
        osg::observer_ptr<SceneUtil::Skeleton> mClinchAttackerSkeleton;
        osg::observer_ptr<SceneUtil::Skeleton> mBackstabVictimSkeleton;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mBackstabSourcePose;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mSprintSourcePose;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mKickSourcePose;
        osg::Vec3f mImpaleKickTarget{ 5.f, 64.f, -8.f };
        std::optional<osg::Vec3f> mImpaleEntry;
        struct ProceduralKickState
        {
            bool active = false;
            bool locked = false;
            float currentElevRad = 0.1623f;
            float kickTime = 0.f;
            bool hasStartFoot = false;
            osg::Vec3f startFootLocal;
            std::string group;
        };
        ProceduralKickState mKickPose;
        mutable std::mutex mCachedKickMutex;
        std::optional<osg::Vec3f> mCachedKickBootWorld;
        std::atomic<float> mCachedKickElevRad{ 0.1623f };
        void updateProceduralKickState(float duration);
        void updateCachedProceduralKickBoot();
        std::optional<float> mGroundFinisherPitch;
        float mGroundFinisherLowering = 0.f;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mSwordWipeSourcePose;
        ESM::RefNum mSwordWipeItem;
        std::optional<std::pair<osg::Vec3f, osg::Vec3f>> mBackstabBlade;
        osg::ref_ptr<osg::MatrixTransform> mThrownDaggerVisual;
        std::string mThrownDaggerModel;
        osg::observer_ptr<osg::Node> mClinchBladeNode;
        osg::Vec3f mClinchBladeRange;
        std::uint64_t mClinchPoseId = 0;
        mutable std::mutex mCachedClinchContactMutex;
        std::uint64_t mCachedClinchContactId = 0;
        std::optional<osg::Vec3f> mCachedClinchContact;
        bool mClinchWasContest = false;
        double mClinchExitTime = 0.;
        osg::Vec3f mClinchLastCorrection, mClinchExitCorrection;
        bool mClinchShouldersActive = false;
        float mClinchShoulderWeight = 0.f;
        float mClinchShoulderExitWeight = 0.f;
        osg::Vec3f getClinchBladeRange();

        SwordWallContact mSwordWallContact;
        WeaponCycleState mWeaponCycleState;
        unsigned mWallStruckMount = 0;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mHeldGripSourcePose;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mHeldGripDisplayPose;
        osg::Quat mHeldGripViewRotation;
        HeldGripPose mHeldGripPose;
        bool mHeldGripHidden = false;
        bool mHeldGripPocketStowed = false;
        bool mHeldGripPocketStowDone = false;
        float mHeldGripVisibility = 1.f;
        float mHeldGripVisibilityTarget = 1.f;
        float mHeldRaiseProgress = 0.f;
        std::array<osg::Matrixf, 2> mHeldGripHands;
        std::array<std::optional<osg::Matrixf>, 2> mHeldFingerContacts;
        double mHeldGripSimulationTime = -1.;
        osg::Matrixf mHeldGripPickupTransform;
        std::string mSwordWallGroup, mSwordWallKey;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mSwordWallSourcePose;
        bool mSwordWallStruck = false;
        osg::Matrixf mSwordWallLastCorrection, mSwordWallAppliedTail;
        osg::Vec3f mSwordWallCorrectionOrigin;
        float mSwordWallTailAge = -1.f;
        bool mSwordWallCorrectionValid = false;
        struct SpearGrip
        {
            float draw = 0.f;
            float slide = 0.f;
            float turn = 0.f;
        } mSpearGrip;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mSpearSourcePose;
        void updateWeaponPose(const osg::FrameStamp& frameStamp);
        void applyCloseSpearGrip(float duration, const osg::FrameStamp& frameStamp);
        bool applySwordWallCorrection(
            const osg::Matrixf& correction, const osg::FrameStamp& frameStamp, osg::Matrixf* applied = nullptr);
        bool sampleWeaponWallContact(unsigned mount, osg::Node* node, float duration, const osg::FrameStamp& frameStamp);

        osg::Vec3f mFirstPersonOffset;
        // Field of view to use when rendering first person meshes
        float mFirstPersonFieldOfView;

        std::shared_ptr<HeadAnimationTime> mHeadAnimationTime;
        std::shared_ptr<WeaponAnimationTime> mWeaponAnimationTime;

        bool mSoundsDisabled;

        // These secondary skeletons mirror the player. They cannot drive combat or actor motion.
        bool mBodyAwareness = false;
        bool mShadowOnly = false;
        bool mBeastRace = false; // Khajiit/Argonian anatomy: keeps the Morrowind gait.
        std::weak_ptr<NpcWeaponPreloader> mWeaponPreloader;
        std::map<std::string_view, std::shared_ptr<const PreloadedWeaponClips>> mWeaponPreloads;
        void refreshWeaponPreloads();
        void preloadWeapon(const MWWorld::ConstPtr& item);
        bool skipAdditionalAnimation(const VFS::Path::Normalized& kf) const override;
        bool mBodyAwarenessHiddenForClinch = false;
        void updateBodyAwarenessClinchVisibility();
        osg::ref_ptr<osg::MatrixTransform> mBodyAwarenessRoot;
        osg::ref_ptr<NpcAnimation> mBodyAwarenessAnimation;
        osg::ref_ptr<osg::MatrixTransform> mPlayerShadowRoot;
        osg::ref_ptr<NpcAnimation> mPlayerShadowAnimation;
        std::unique_ptr<PlayerShadowPose> mPlayerShadowPose;
        osg::ref_ptr<osg::NodeCallback> mPlayerShadowCullCallback;
        osg::Vec3f mBodyGroundNormal{ 0.f, 0.f, 1.f };
        osg::Vec3f mBodyGroundUp{ 0.f, 0.f, 1.f };
        osg::Vec3f mBodyGroundAnchor;
        float mBodyGroundOffset = 0.f;
        float mBodyGroundLift = 0.f;
        float mBodyGroundBlend = 0.f;
        void resetBodyAwareness();
        void updateBodyAwareness();
        std::optional<osg::Matrixf> getLeftWeaponGrip() const;
        void attachLeftWeaponMount(const osg::Matrixf& grip);
        void resetPlayerShadow();
        void syncBodyAwareness(float duration);
        void syncFirstPersonBodyPose(NpcAnimation& body, float duration);
        bool mLevitationLegsActive = false;
        float mLevitationLegTime = 0.f;
        double mLevitationSwayTime = 0.;
        std::array<osg::ref_ptr<RotateController>, 2> mLevitationLegControllers;
        // Dark Messiah body_rot_y distributes upper-torso yaw 1/6, 2/6, 3/6 across the three spine bones.
        std::array<osg::ref_ptr<RotateController>, 3> mBodyTwistControllers;
        bool mSwimBodyLegsActive = false;
        float mSwimBodyLegTime = 0.f;
        float mSwimBodyEnterBlend = 0.f;
        float mSwimBodyTrailBlend = 0.f;
        osg::Vec3d mSwimBodyPrevOrigin;
        bool mSwimBodyHasPrevOrigin = false;
        void alignBodyAwareness(float duration);
        std::string bodyAwarenessGroup(
            const NpcAnimation& body, const std::string& group, bool sneaking, bool sprinting) const;

    public:
        struct FirstPersonLocomotionInput
        {
            float mMoveX = 0.f;          // local input: +right, -left
            float mMoveY = 0.f;          // local input: +forward, -back
            int mGait = 0;               // 0=Walk, 1=Run, 2=Sprint, 3=Sneak
            bool mHasMoveInput = false;
            bool mGrounded = false;
            bool mActionBlocked = false; // non-idle/non-locomotion action (attack, kick, slide, grab, swim, air, etc.)
            bool mBlocking = false;      // holding guard/parry
            float mCameraYaw = 0.f;      // actor rot[2] (radians, CW positive)
            float mCameraPitch = 0.f;    // actor rot[0] (radians, down positive)
            float mCadence = 1.f;
            float mStride = 1.f;
            bool mValid = false;
        };

        struct DmBodyAudit
        {
            bool active = false;
            bool moving = false;
            bool halfStepTail = false;
            bool turningInPlace = false;
            bool turnRight = false;
            int gait = 0;
            int sector = 0;
            int idleFoot = 0; // 0=LeftFoot, 1=RightFoot, 2=Middle, 3=MiddleToLeft
            float cycle = 0.f;
            float savedCycle = 0.75f;
            float stopTargetCycle = -1.f;
            float moveYawDeg = 0.f;
            float legsYawDeg = 0.f;
            float bodyYawDeg = 0.f;
            float armYawDeg = 0.f;
            float turnCycle = 0.f;
            std::string chosenGroup;
        };

        void setFirstPersonLocomotionInput(const FirstPersonLocomotionInput& input) { mDmInput = input; }
        bool getDmBodyStepAdvance(int& gait, float& fromCycle, float& toCycle, bool& leftFirst) const;
        bool getDmBodyArmMoveState(int& gait, int& sector) const;
        float getLocomotionCadence() const
        {
            if (mDmBody.active)
                return mDmBody.moving ? mDmBody.cadence : 1.f;
            return mDmInput.mGrounded && mDmInput.mHasMoveInput ? mDmInput.mCadence : 1.f;
        }
        DmBodyAudit getDmBodyAudit() const;

    private:
        enum class DmIdleFoot
        {
            LeftFoot = 0,
            RightFoot = 1,
            Middle = 2,
            MiddleToLeft = 3,
        };
        struct DmBodyState
        {
            bool active = false;
            bool moving = false;
            bool halfStepTail = false;
            float halfStepTailAge = 0.f;
            float cycle = 0.f;
            float stopTargetCycle = -1.f;
            float savedCycle = 0.75f; // @idle_leftfoot matches cycle 0.75
            int lastMoveDirY = 0;
            float cadence = 1.f;
            float stride = 1.f;
            int lastGait = 1;
            int lastSector = 0;
            float moveYawDeg = 0.f;
            DmIdleFoot idleFoot = DmIdleFoot::LeftFoot;
            DmIdleFoot pendingIdleFoot = DmIdleFoot::LeftFoot;
            float revertIdleTimer = -1.f;
            float pendingRevertTimer = -1.f;
            float middleToLeftTime = 0.f;
            float idleLoopTime = 0.f;
            bool stepAdvanced = false;
            float stepPrevCycle = 0.f;
            float stepNextCycle = 0.f;
            float releaseGraceTimer = 0.f;
            osg::Vec3f prevWorldPos;
            bool hasPrevWorldPos = false;

            // Body & camera yaw separation (Dark Messiah server.dll FUN_22436e10 & FUN_223dc520)
            bool yawInitialized = false;
            float feetYaw = 0.f;
            float turnDelta = 0.f;
            float turnProgress = 0.f;
            float turnAnimCycle = 0.f;
            bool turningInPlace = false;
            bool turnRight = false;
            float legsYawOffset = 0.f; // local Bip01 CCW rotation (radians)
            float bodyYaw = 0.f;       // spine twist toward camera (radians, clamped +-47.71 deg)
            float plantedGuardYaw = 0.f;
            float currentArmWorldYaw = 0.f;
            float armYawOffset = 0.f;  // local clavicle CCW rotation (radians)

            std::string chosenGroup;
        };
        FirstPersonLocomotionInput mDmInput;
        DmBodyState mDmBody;
        void resetDmBodyState();
        void updateDmBodyMechanics(float duration);
        float targetFirstPersonArmYawFactor() const;

        // The first-person eye rides on the visible torso: the body rig's neck
        // displacement from its settled standing pose, in object root space.
        osg::Vec3f mBodyEyeReference;
        osg::Vec3f mBodyEyeHeld;
        osg::Vec3f mBodyEyeOutput;
        osg::Vec3f mBodyEyeBlendFrom;
        float mBodyEyeStandingTime = 0.f;
        float mBodyEyeBlendTime = -1.f;
        float mBodyEyeWeight = 1.f;
        bool mBodyEyeReferenceValid = false;
        bool mBodyEyeStandingSettled = false;
        bool mBodyEyePassive = true;
        bool mBodyEyeLive = false;
        void resetBodyEyeFollow();
        void updateBodyEyeFollow(float duration);
        std::optional<osg::Vec3f> bodyNeckLocal() const;
        osg::Vec3f liveBodyEyeOffset() const;

        bool mAccurateAiming;
        enum BrutalViewmodel
        {
            BrutalViewmodel_Default,
            BrutalViewmodel_Shield,
            BrutalViewmodel_Staff,
            BrutalViewmodel_Spear,
            BrutalViewmodel_Halberd,
            BrutalViewmodel_Dagger,
            BrutalViewmodel_Paired,
            BrutalViewmodel_BattleAxe,
            BrutalViewmodel_Warhammer,
            BrutalViewmodel_ShortBlade,
            BrutalViewmodel_ShortBladeShield,
            BrutalViewmodel_Bow,
            BrutalViewmodel_Crossbow,
        };
        static constexpr std::string_view sBrutalLeftWeaponBone = "Brutal Left Weapon";
        std::unique_ptr<std::vector<std::string_view>> mReAnimationSources;
        BrutalViewmodel mViewmodelSet = BrutalViewmodel_Default; // Clip set loaded for the first-person rig.
        BrutalViewmodel mClinchBladeViewmodelSet = BrutalViewmodel_Default;
        osg::Vec3f mStableCrossbowEyeLocal{ 0.f, 0.f, 124.37f };
        // Dark Messiah bow: the nock in the right hand's frame and the arrow rest in the left hand's frame.
        struct ArrowMount
        {
            osg::Vec3f mNock;
            osg::Vec3f mRest;
            osg::Vec3f mHold; // The arrow's direction in the right hand before it is nocked.
        };
        std::optional<ArrowMount> mArrowMount;
        osg::ref_ptr<osg::MatrixTransform> mNockedArrow;
        float mNockedArrowBack = 0.f;
        struct BowstringMorphVertex
        {
            std::size_t mIndex = 0;
            osg::Vec3f mOrigOffset;
            float mAlpha = 1.f;
        };
        struct BowstringMorph
        {
            osg::observer_ptr<SceneUtil::MorphGeometry> mGeometry;
            osg::ref_ptr<osg::Vec3Array> mLiveOffsets;
            osg::Vec3f mRestNock;
            osg::Vec3f mOrigNockDelta;
            osg::Vec3f mLastDrawPull;
            osg::Vec3f mLastAppliedPull;
            std::vector<BowstringMorphVertex> mVertices;
        };
        osg::observer_ptr<osg::Node> mBowstringWeaponNode;
        std::vector<BowstringMorph> mBowstringMorphs;
        osg::Matrixf mBowMountAdjust;
        osg::Vec3f mLastBowArrowNock;
        osg::Vec3f mLastBowArrowForward{ 0.f, 1.f, 0.f };
        bool mHasLastBowArrowAim = false;
        std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>> mBowArmSourcePose;
        struct ArcherPose;
        void loadArrowMount(bool npc = false);
        bool mNpcBowEquipped = false;
        std::optional<osg::Vec3f> getBowNockWorld(bool readOnly = false) const;
        std::optional<osg::Vec3f> getBowRestWorld(bool readOnly = false) const;
        std::optional<osg::Vec3f> getBowstringNockWorld() const;
        void fitBowArm(std::optional<std::optional<osg::Vec3f>>* aimCache = nullptr);
        void collectBowstringMorphs(osg::Node& root);
        void fitBowstring();
        bool hasPolearmViewmodel() const
        {
            return mViewmodelSet == BrutalViewmodel_Staff || mViewmodelSet == BrutalViewmodel_Spear
                || mViewmodelSet == BrutalViewmodel_Halberd;
        }
        bool hasPairedViewmodel() const
        {
            return mViewmodelSet == BrutalViewmodel_Paired || mViewmodelSet == BrutalViewmodel_BattleAxe
                || mViewmodelSet == BrutalViewmodel_Warhammer;
        }
        bool hasShortBladeViewmodel() const
        {
            return mViewmodelSet == BrutalViewmodel_ShortBlade || mViewmodelSet == BrutalViewmodel_ShortBladeShield;
        }
        bool hasShieldViewmodel() const
        {
            return mViewmodelSet == BrutalViewmodel_Shield || mViewmodelSet == BrutalViewmodel_ShortBladeShield;
        }
        BrutalViewmodel brutalViewmodelSet() const;
        bool carriesLeftWeapon() const;
        bool carriesShield() const;
        float mAimingFactor;

        bool isWorldActor() const override { return mViewMode == VM_Normal && !mBodyAwareness; }
        float shieldViewmodelFov() const override
        {
            return mViewMode == VM_FirstPerson && !useFullBodyFirstPerson() ? mFirstPersonFieldOfView : 0.f;
        }

        void updateNpcBase();
        void loadNpcAnimations(bool rebuildSkeleton);

        NpcType getNpcType() const;

        PartHolderPtr insertBoundedPart(VFS::Path::NormalizedView model, std::string_view bonename,
            std::string_view bonefilter, bool enchantedGlow, osg::Vec4f* glowColor, bool isLight);

        void removeIndividualPart(ESM::PartReferenceType type);
        void stopPartSounds();
        void reserveIndividualPart(ESM::PartReferenceType type, int group, int priority);

        void fitFirstPersonRobe(osg::Node& node);
        void fitFirstPersonWrists();
        bool addOrReplaceIndividualPart(ESM::PartReferenceType type, int group, int priority,
            VFS::Path::NormalizedView mesh, bool enchantedGlow = false, osg::Vec4f* glowColor = nullptr,
            bool isLight = false);
        void removePartGroup(int group);
        void addPartGroup(int group, int priority, const std::vector<ESM::PartReference>& parts,
            bool enchantedGlow = false, osg::Vec4f* glowColor = nullptr);

        void setRenderBin();

        osg::ref_ptr<RotateController> mFirstPersonNeckController;
        std::array<osg::ref_ptr<RotateController>, 2> mFirstPersonArmPitchControllers;
        osg::ref_ptr<RotateController> mShieldElbowController;
        float mStandUpArmLowering = 0.f;
        float mArmPitchFactor = 1.f;
        bool mArmPitchFactorInitialized = false;
        float mShieldHeight = 0.f;
        float mShieldAttackBlend = 0.f;
        float mShieldRestBlend = 0.f;
        float targetFirstPersonArmPitchFactor(float pitch, bool& restShield) const;
        float mSwimCameraPivotBlend = 0.f;
        float mSlideCameraPivotBlend = 0.f;

        static bool isFemalePart(const ESM::BodyPart* bodypart);
        static NpcType getNpcType(const MWWorld::Ptr& ptr);

    protected:
        void addControllers() override;
        bool isArrowAttached() const override;
        std::string getSheathedShieldMesh(const MWWorld::ConstPtr& shield) const override;

    public:
        /**
         * @param ptr
         * @param disableListener  Don't listen for equipment changes and magic effects. InventoryStore only supports
         *                         one listener at a time, so you shouldn't do this if creating several NpcAnimations
         *                         for the same Ptr, eg preview dolls for the player.
         *                         Those need to be manually rendered anyway.
         * @param disableSounds    Same as \a disableListener but for playing items sounds
         * @param viewMode
         */
        NpcAnimation(const MWWorld::Ptr& ptr, osg::ref_ptr<osg::Group> parentNode,
            Resource::ResourceSystem* resourceSystem, bool disableSounds = false, ViewMode viewMode = VM_Normal,
            float firstPersonFieldOfView = 55.f, FirstPersonBody body = FirstPersonBody::None);
        virtual ~NpcAnimation();

        void enableHeadAnimation(bool enable) override;
        int getPartForNodePath(const osg::NodePath& path) const override;
        /// The scene node of an equipped part (for example ESM::PRT_Shield), if it is shown.
        osg::Node* getPartNode(ESM::PartReferenceType part) const override;
        bool addBloodDecal(const osg::Vec3f& position, const osg::Vec3f& outward,
            std::string_view kind, bool power, int hitPart = -1) override;
        std::string getBloodDecalData() const override;
        void refreshBloodDecals() override;
        bool restoreBloodDecals(std::string_view data, bool merge = false) override;
        std::map<std::string, double> getBloodDecalStats() const override;
        // Blood left on a held melee weapon by a hit at this world point.
        bool addWeaponBlood(const osg::Vec3f& contact, std::string_view kind, bool power, bool left = false);
        // Hilt and tip of a drawn melee weapon in world space.
        std::optional<std::pair<osg::Vec3f, osg::Vec3f>> getWeaponBladeForBlood(bool left = false) const;
        auto getBackstabBlade() const { return mBackstabBlade; }
        std::map<std::string, double> getWeaponBloodStats() const;
        struct SwordClinchGeometry
        {
            bool active = false, fitted = false, clamped = false;
            unsigned int frame = 0;
            int phase = 0;
            float elapsed = 0.f, sourceElapsed = 0.f, weight = 0.f, rawGap = 0.f, finalGap = 0.f, cameraError = 0.f;
            float exposureScale = 1.f; // Share of the fit kept to keep the shoulders out of view.
            osg::Vec3f correction, requestedCorrection;
            osg::Vec3f playerHilt, playerAxis, opponentHilt, opponentAxis;
            osg::Vec3f playerRange, opponentRange, playerContact, opponentContact;
            float playerParameter = 0.f, opponentParameter = 0.f;

            std::optional<osg::Vec3f> contact() const
            {
                // The blade axes can be a few units apart while their edges touch.
                constexpr float maximumGap = 6.f;
                if (!active || !(finalGap <= maximumGap))
                    return std::nullopt;
                return (playerContact + opponentContact) * .5f;
            }
        };
        SwordClinchGeometry mSwordClinchGeometry;
        void restoreTransientPose() override;
        void fitSprintStride();
        void fitProceduralKickPose();
        void notifyKickContact();
        bool sampleProceduralKickBoot(osg::Vec3f& outBootWorld, osg::Vec3f& outHipWorld,
            float& outKickTime, float& outElevRad) const;
        std::optional<osg::Vec3f> getCachedProceduralKickBoot() const;
        float getProceduralKickElevation() const { return mCachedKickElevRad.load(std::memory_order_relaxed); }
        void fitPlayerGrabPose();
        void fitSwordClinchPose(osg::NodeVisitor& visitor);
        void fitBackstabPose(osg::NodeVisitor& visitor);
        void fitImpaleKick(osg::NodeVisitor& visitor, const NpcAnimation* victim, float elapsed, bool leftLeg);
        void fitAdrenalineFinisherPose(osg::NodeVisitor& visitor);
        void setBrutalThrownDagger(VFS::Path::NormalizedView model, const osg::Matrixf& worldMatrix);
        void clearBrutalThrownDagger();
        float getBrutalRightDaggerThrowShiftScale() const override;
        void setGroundFinisherStance(std::optional<float> pitch, float lowering)
        {
            mGroundFinisherPitch = pitch;
            mGroundFinisherLowering = lowering;
        }
        bool isPlayingGroundFinisher() const { return isPlaying("brutal_ground_finisher"); }
        std::optional<osg::Vec3f> groundFinisherStrikeOffset(std::string_view group, float pitch);
        float groundFinisherCameraDrop(std::string_view group, float time) const;
        void setSwordWipeItem(ESM::RefNum item) { mSwordWipeItem = item; }
        void fitSwordWipePose();
        /// With the Dark Messiah bow, keep a nocked arrow between the right fingers and the bow's arrow rest.
        void fitNockedArrow();
        bool canFitSwordClinchPose(NpcAnimation& opponent);
        std::optional<osg::Vec3f> getSwordClinchContact(std::uint64_t id) const;
        const SwordClinchGeometry& getSwordClinchGeometryForAudit() const { return mSwordClinchGeometry; }
        bool getMeleeWrists(osg::Vec3f& left, osg::Vec3f& right, bool armed) const;

        void configureSwordWallSweep(std::uint64_t swing, std::string_view group, std::string_view key);
        void configureWeaponSweep(const WeaponSweepRequest& request) override;
        void disarmWeaponSweep() override;
        enum class HeldGripResult { Waiting, Placed, Occluded };
        void setHeldGripHidden(bool hidden)
        {
            mHeldGripHidden = hidden;
            mHeldGripVisibilityTarget = hidden ? 0.f : 1.f;
        }
        void clearHeldGripPocketStow()
        {
            mHeldGripPocketStowDone = false;
            mHeldRaiseProgress = 0.f;
            mHeldGripDisplayPose.clear();
        }
        void clearHeldGripDisplayPose()
        {
            mHeldRaiseProgress = 0.f;
            mHeldGripDisplayPose.clear();
        }
        bool isHeldGripHidden() const { return mHeldGripHidden; }
        void advanceHeldGripFade(float duration)
        {
            const float step = std::clamp(duration, 0.f, .05f) / .15f;
            mHeldGripVisibility += std::clamp(mHeldGripVisibilityTarget - mHeldGripVisibility, -step, step);
        }
        float getHeldGripOpacity() const
        {
            return mHeldGripVisibility * mHeldGripVisibility * (3.f - 2.f * mHeldGripVisibility);
        }
        bool reapplyHeldGripPose(const osg::FrameStamp& frameStamp);
        const HeldGripPose& getHeldGripPoseForAudit() const { return mHeldGripPose; }
        HeldGripResult fitHeldObjectGrip(const MWPhysics::HeldObjectGrip& grip, const osg::Matrixf& pickupTransform,
            const osg::Vec3f& eye, const osg::Quat& view,
            const std::function<float(const osg::Vec3f&, const osg::Vec3f&, const osg::Quat&, osg::Vec3f*)>& sweep,
            const std::function<bool(const osg::Vec3f&, const osg::Quat&, osg::Vec3f*)>& clear,
            const osg::FrameStamp& frameStamp, osg::Vec3f& position, osg::Quat& rotation, bool& lifted,
            float realDuration = -1.f);
        struct HeldObjectCullCallbacks
        {
            osg::ref_ptr<osg::Callback> fov;
            osg::ref_ptr<osg::Callback> fade;
        };
        HeldObjectCullCallbacks makeHeldObjectCullCallback() const;
        bool sampleSwordWallContact(float duration, const osg::FrameStamp& frameStamp);
        void finishSwordWallSweep(bool blocked)
        {
            if (mTextKeyListener)
                mTextKeyListener->finishSwordWallSweep(blocked);
        }
        bool consumeSwordWallContact(std::uint64_t swing, std::string& key);
        void cancelSwordWallContact(std::uint64_t swing);
        const SwordWallContact& getSwordWallContactForAudit() const { return mSwordWallContact; }
        void recordWeaponCycleForAudit(const WeaponCycleState& state) { mWeaponCycleState = state; }
        const WeaponCycleState& getWeaponCycleForAudit() const { return mWeaponCycleState; }
        void recordSwordWallSound(std::string_view material, bool played)
        {
            mSwordWallContact.material = material;
            mSwordWallContact.soundPlayed = played;
            if (played)
                ++mSwordWallContact.sounds;
        }
        osg::Vec3f getStandUpEyeOffset() const;
        osg::Vec3d clearPlayerView(const osg::Vec3d& eye, float radius,
            const MWPhysics::RayCastingInterface& world, int mask, const PlayerViewGaze& gaze);
        std::map<std::string, double> getDeathCameraClearanceForAudit(const osg::Vec3f& eye) const;
        struct WeaponGripGeometry
        {
            std::map<std::string, std::string> models;
            std::map<std::string, osg::Matrixf> roots;
            std::map<std::string, std::vector<osg::Vec3f>> triangles;
            bool leftItemVisible = false;
        };
        WeaponGripGeometry getWeaponGripGeometryForAudit() const;
        std::shared_ptr<const ESM::ReleasedEquipmentState> captureReleasedEquipment(int slot,
            const osg::Matrixf& itemRoot, float mass, float& maxWorldVertexError) const override;
        osg::Matrixf getShieldReleaseTransform(const osg::Matrixf& releasedRoot) const override;
        bool getReleasedEquipmentOwnerIsLeft(int slot) const override;
        RagdollExtremityVertices getRagdollExtremityVertices(
            UnsupportedRagdollExtremityBones* unsupportedBones = nullptr) const override;
        bool canSeverLegs() const override;
        bool useFullBodyFirstPerson() const;
        bool useStableCrossbowCamera() const;
        std::optional<osg::Vec3d> getStableFirstPersonEyeWorld() const;
        /// Reapply a run-time animation option to this actor.
        void reloadBrutalAnimations() override;
        const NpcAnimation* getBodyAwarenessAnimation() const { return mBodyAwarenessAnimation.get(); }
        bool useBodyCrouchTransitions() const override;
        bool usePrimaryCrouchTransitions() const override;
        bool consumeSkipHeldGripBlend() override;
        const osg::Vec3f& getBodyGroundUp() const { return mBodyGroundUp; }
        const osg::Vec3f& getBodyGroundAnchor() const { return mBodyGroundAnchor; }
        float getBodyGroundBlend() const { return mBodyGroundBlend; }
        float getBodyGroundLift() const { return mBodyGroundLift; }
        std::map<std::string, osg::Vec3f> getFootGeometryForAudit(const osg::Vec3f& normal) const;
        unsigned int getBodyAwarenessVisibilityMask() const
        { return mBodyAwarenessRoot ? mBodyAwarenessRoot->getNodeMask() : 0u; }
        bool isBodyAwarenessHiddenForClinch() const { return mBodyAwarenessHiddenForClinch; }
        bool isSwimBodyLegsActive() const { return mSwimBodyLegsActive; }
        float getSwimBodyTrailBlend() const { return mSwimBodyTrailBlend; }
        struct CullSnapshot
        {
            bool mFirstPersonIdleHandsHidden = false;
            bool mPlayingSwimArms = false;
            bool mPlayingGroundFinisher = false;
            float mExecutionFovBlend = 0.f;
        };

        bool isPlayingSwimArms() const;
        bool isFirstPersonIdleHandsHidden() const;
        const CullSnapshot& getCullSnapshot() const { return mCullSnapshot; }
        void updateCullSnapshot();

    private:
        CullSnapshot mCullSnapshot;

    public:
        bool hasPlayerShadowBody() const { return mPlayerShadowAnimation.valid(); }
        void updatePlayerShadow();
        void applyPlayerShadowPose();
        /// True when the eye follows the visible torso instead of a fixed sneak height.
        bool hasBodyEyeFollow() const;
        /// The torso displacement applied to the eye and arms (object root space).
        osg::Vec3f getBodyEyeFollow() const { return hasBodyEyeFollow() ? mBodyEyeOutput : osg::Vec3f(); }
        /// Share of the torso displacement used by the eye; a Brutal slide lowers the eye on its own.
        void setBodyEyeFollowWeight(float weight) { mBodyEyeWeight = weight; }
        std::optional<osg::Vec3f> getBodyNeckPositionForAudit() const;
        void setFirstPersonGeometryVisibleForAudit(bool visible);

        /// 1: the first person meshes follow the camera's rotation completely
        /// 0: the first person meshes follow the camera with a reduced factor, so you can look down at your own hands
        void setAccurateAiming(bool enabled) override;

        void setWeaponGroup(const std::string& group, bool relativeDuration) override;

        osg::Vec3f runAnimation(float timepassed) override;

        /// A relative factor (0-1) that decides if and how much the skeleton should be pitched
        /// to indicate the facing orientation of the character.
        void setPitchFactor(float factor) override { mPitchFactor = factor; }

        bool getWeaponsShown() const override { return mShowWeapons; }
        void showWeapons(bool showWeapon) override;

        bool updateCarriedLeftVisible(ESM::RefId weaptype) const override;
        bool getCarriedLeftShown() const override { return mShowCarriedLeft; }
        void showCarriedLeft(bool show) override;

        void attachArrow() override;
        void detachArrow() override;
        void releaseArrow(float attackStrength, float attackWindUp) override;

        osg::Group* getArrowBone() override;
        osg::Node* getWeaponNode() override;
        Resource::ResourceSystem* getResourceSystem() override;

        // WeaponAnimation
        void showWeapon(bool show) override { showWeapons(show); }

        void setViewMode(ViewMode viewMode);
        void preparePlayerDeathPose();
        void restorePlayerDeathView(bool stoodUp = false);
        bool hasPlayerDeathView() const { return mPlayerDeathView != nullptr; }

        void updateParts();

        /// Rebuilds the NPC, updating their root model, animation sources, and equipment.
        void rebuild();

        /// Get the inventory slot that the given node path leads into, or -1 if not found.
        int getSlot(const osg::NodePath& path) const;

        const PartHolder* getPart(ESM::PartReferenceType type) const { return mObjectParts[type].get(); }

        void setVampire(bool vampire) override;

        /// Set a translation offset (in object root space) to apply to meshes when in first person mode.
        void setFirstPersonOffset(const osg::Vec3f& offset);

        void updatePtr(const MWWorld::Ptr& updated) override;

        /// Get a list of body parts that may be used by an NPC of given race and gender.
        /// @note This is a fixed size list, one list item for each ESM::PartReferenceType, may contain nullptr body
        /// parts.
        static const std::vector<const ESM::BodyPart*>& getBodyParts(
            const ESM::RefId& raceId, bool female, bool firstperson, bool werewolf);
    };

}

#endif
