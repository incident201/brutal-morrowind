// Derived from sunspotdark/morrowind-modern-physics
// (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40,
// apps/openmw/mwphysics/ragdoll.hpp), GPLv3; see LICENSE.
// Adapted for OpenMW 0.51: standard dead NPCs only, atomic lifecycle and pose snapshots.
#ifndef OPENMW_MWPHYSICS_RAGDOLL_H
#define OPENMW_MWPHYSICS_RAGDOLL_H
#include "../mwworld/detachedfragment.hpp"
#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>
#include <osg/Matrixf>
#include <osg/Vec3f>
#include <osg/observer_ptr>
#include "ptrholder.hpp"
#include "ragdollstep.hpp"
namespace JPH
{
    class Body;
    class PhysicsSystem;
    class RagdollSettings;
    struct RShapeCast;
    class Shape;
    class ShapeCastSettings;
    class SixDOFConstraint;
}

namespace MWRender
{
    class Animation;
    struct LimbSeveringGeometry;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;
    struct CreatureRig;

    // Shared single-body kick queries used by both Ragdoll bones and detached severed hands.
    float findBodyKickHit(const JPH::PhysicsSystem& world, const JPH::Body& body, const osg::Vec3f& bodyPosition,
        const osg::Vec3f& origin, const osg::Vec3f& forward, float reach, float minimumDot, float bestDistance,
        osg::Vec3f& outPoint);
    float sweepBodyKickBoot(const JPH::PhysicsSystem& world, const JPH::Body& body, const JPH::RShapeCast& shapeCast,
        const JPH::ShapeCastSettings& castSettings, const osg::Vec3f& from, const osg::Vec3f& hip,
        float bestFraction, osg::Vec3f& outPoint);

    class Ragdoll
    {
    public:
        // Includes the skeleton, optional welded mesh transforms and cut layout.
        // Shared by save capture and Lua restore.
        static constexpr std::size_t MaxPoseBytes = 16 * 1024;
        using BoneMatrices = std::map<std::string, osg::Matrixf, std::less<>>;
        using BoneMotion = std::map<std::string, std::pair<osg::Vec3f, osg::Vec3f>, std::less<>>;
        using ExtremityVertices = std::map<std::string, std::vector<osg::Vec3f>, std::less<>>;
        using UnsupportedExtremityBones = std::map<std::string, unsigned, std::less<>>;
        enum class KickProfile { Chest, LowTrip, CollarThrow };
        void fitRestoredCreature(const CreatureRig& rig, bool legacyLayout, bool fitWhole);
        static const std::vector<std::string>& getRequiredBones();
        static BoneMotion sampleAnimationMotion(const BoneMatrices& previous, const BoneMatrices& current,
            const osg::Vec3f& actorTranslation, float duration, BoneMotion result = {});
        static BoneMotion sampleCreatureAnimationMotion(const CreatureRig& rig, const BoneMatrices& previous,
            const BoneMatrices& current, const osg::Vec3f& actorTranslation, float duration, BoneMotion result = {});
        static std::string encodeBonePose(const MWWorld::Ptr& actor, const std::vector<std::string>& boneNames,
            const BoneMatrices& bones, bool saveScale = false);
        static void repairLegacyCreatureScale(const CreatureRig& rig, float actorScale, BoneMatrices& bones);
        static std::string encodeNpcAssembly(const BoneMatrices& bones, const JPH::RMat44& frame);
        static bool decodeNpcAssembly(std::string_view bytes, const JPH::RMat44& frame, BoneMatrices& bones);
        static std::string encodeNpcLocalPose(const BoneMatrices& locals);
        static bool decodeNpcLocalPose(std::string_view bytes, BoneMatrices& locals);
        static std::string captureWeldedPose(const CreatureRig& rig, const MWRender::Animation& animation);
        static std::string encodeWeldedPose(const CreatureRig& rig, std::span<const osg::Matrixf> transforms);
        static bool decodeWeldedPose(const CreatureRig& rig, std::string_view data, std::vector<osg::Matrixf>& transforms);
        static void reconnectCreatureLimbs(const CreatureRig& rig, unsigned mask,
            const BoneMatrices& connected, BoneMatrices& bones);
        enum class BonePose { Rejected, Current, LegacyCreature };
        static BonePose decodeBonePose(const MWWorld::Ptr& actor, const std::vector<std::string>& boneNames,
            std::string_view savedPose, BoneMatrices& bones, bool fitWhole, BoneMatrices* welded = nullptr);
        Ragdoll(const MWWorld::Ptr& actor, const BoneMatrices& bones, const osg::Vec3f& velocity,
            const osg::Vec3f& kick, PhysicsTaskScheduler* scheduler,
            const std::optional<osg::Vec3f>& contact = std::nullopt, const BoneMotion& motion = {},
            const ExtremityVertices& surfaceVertices = {}, const UnsupportedExtremityBones& unsupportedBones = {},
            KickProfile kickProfile = KickProfile::Chest, RagdollStart start = RagdollStart::Active,
            bool startAsleep = false);
        // A creature's body from its planned rig.
        Ragdoll(const MWWorld::Ptr& actor, const CreatureRig& rig, const BoneMatrices& bones,
            const osg::Vec3f& velocity, const osg::Vec3f& kick, PhysicsTaskScheduler* scheduler,
            const std::optional<osg::Vec3f>& contact = std::nullopt, const BoneMotion& motion = {},
            KickProfile kickProfile = KickProfile::Chest, RagdollStart start = RagdollStart::Active,
            std::optional<float> savedBottom = std::nullopt, bool startAsleep = false);
        ~Ragdoll();
        // Render-only interpolation; omitted alpha uses the scheduler's coherent residual clock.
        // Physical transforms and velocities remain the exact latest completed Jolt step.
        std::vector<std::pair<std::string, osg::Matrixf>> getBonePoses(
            std::optional<float> interpolation = std::nullopt, bool onlyChanged = false) const;
        void moveBy(const osg::Vec3f& offset);
        std::optional<osg::Vec3f> getActorPosition();
        // The scene graph needs parent-first order. Hits and Lua use physical part indices.
        const std::vector<std::pair<std::string, osg::Matrixf>>& getBonePosesRef(
            std::optional<float> interpolation = std::nullopt, bool onlyChanged = false) const;
        const std::vector<std::pair<std::string, osg::Matrixf>>& getLastBonePosesRef() const;
        std::vector<std::pair<std::string, osg::Matrixf>> getLastBonePoses() const;
        const std::vector<std::pair<std::string, osg::Matrixf>>& getLastPartPoses() const { return mLastPoses; }
        void updatePtr(const MWWorld::Ptr& updated);
        MWWorld::Ptr getPtr() const;
        const std::vector<JPH::Body*>& getCollisionBodies() const { return mBodies; }
        RagdollStepAction* getStepAction() const { return mRegistered ? mController.get() : nullptr; }
        std::size_t partCount() const { return mParts.size(); }
        float maxJointError() const;
        std::vector<osg::Vec3f> getDynamics() const;
        float bottom() const;
        float retainedBottom() const;
        void recordLanding(float height, float damage) { ++mLandingCount; mLastFallHeight=height; mLastFallDamage=damage; }
        osg::Vec3f getLandingState() const { return osg::Vec3f(mLandingCount,mLastFallHeight,mLastFallDamage); }
        float initialRotationError() const { return mInitialRotationError; }
        float initialMatrixError() const { return mInitialMatrixError; }
        float speed() const { return mMaxSpeed; }
        float angularSpeed() const { return mMaxAngularSpeed; }
        // Zero cut velocity restores a saved severed state without relaunching.
        bool detachHead(const osg::Vec3f& cutVelocity, const osg::Vec3f& headAngularImpulse, bool corpseCut,
            osg::Node* geometry);
        void updateDetachedHeadShape(osg::Node* geometry);
        void updateDetachedLimbShapes(const MWRender::LimbSeveringGeometry* geometry);
        bool detachTorso(const osg::Vec3f& cutVelocity, const osg::Vec3f& upperSeparation,
            const std::string& savedPose = {}, bool corpseCut = false);
        std::string getBisectionPoseData() const;
        bool detachLimbs(unsigned mask, const osg::Vec3f& cutVelocity, const std::string& savedPose,
            std::string_view bonePose);
        void fitRestoredFragments();
        std::string getLimbSeveringPoseData() const;
        std::string getFragmentPose() const;
        bool restoreFragmentPose(std::string_view pose);
        void sleep(RagdollStart placement = RagdollStart::Saved);
        std::string getPoseData() const;
        std::string getAssemblyPose() const;
        void setResidentFragments(bool showOwner, unsigned absent);
        bool hasResidentFragment(unsigned fragment) const;
        unsigned getSeveredLimbsMask() const { return mSeveredLimbsMask; }
        bool isTorsoDetached() const { return mTorsoDetached; }
        bool isHeadDetached() const { return mHeadDetached; }
        bool hasDetachedFragments() const { return mHeadDetached || mTorsoDetached || mSeveredLimbsMask != 0; }
        bool isPublishedSleep() const { return mPublishedSleep; }
        float minDetachedFragmentDistance(const osg::Vec3f& from) const;
        void syncDetachedFragmentTransforms(unsigned fragment) const;
        // A single cut bit in the common layout, or zero for no valid joint.
        unsigned classifyCorpseHitZone(std::size_t part, const osg::Vec3f& hitPoint) const;
        // Bitmask of unsevered cut zones still physically attached to the fragment containing `part`.
        unsigned corpseFragmentZoneMask(std::size_t part) const;
        std::vector<osg::Vec3f> getHeadState() const;
        // Nearest unobstructed collision surface in the kick cone, using the
        // current physical pose. Returns its distance, or a negative value.
        float findKickPart(const osg::Vec3f& origin, const osg::Vec3f& forward, float reach, float minimumDot,
            std::size_t& part, osg::Vec3f& point) const;
        // True 3D sphere sweep of the kicking boot (from -> to, radius) against all active ragdoll parts.
        // Returns earliest sweep fraction in [0, 1] or a negative value if missed.
        float sweepKickBoot(const osg::Vec3f& hip, const osg::Vec3f& from, const osg::Vec3f& to, float radius,
            std::size_t& part, osg::Vec3f& point) const;
        bool isDetachedHeadPart(std::size_t part) const;
        unsigned fragmentIndex(std::size_t part) const;
        static constexpr unsigned HeadFragment = 16;
        static constexpr float NpcHeadRadius = 8.f;
        static constexpr unsigned BisectionFragment = 32;
        MWWorld::DetachedFragmentValues detachedFragmentDistances(const osg::Vec3f& from) const;
        unsigned detachedFragment(std::size_t part) const;
        unsigned detachedFragment(const JPH::Body* body) const;
        std::vector<JPH::Body*> detachedBodies(unsigned fragment) const;
        std::vector<RagdollEnhancement::ConeTwist*> detachedJoints(unsigned fragment) const;
        std::vector<std::pair<std::string, osg::Matrixf>> detachedBonePoses(unsigned fragment) const;
        const osg::Matrixf& getHeadBoneFromBody() const;
        bool isCreature() const { return mCreature; }
        void setLivingRagdoll(bool living) { mLivingRagdoll.store(living, std::memory_order_relaxed); }
        bool isLivingRagdoll() const { return mLivingRagdoll.load(std::memory_order_relaxed); }
        bool canGrabDetachedFragment(unsigned fragment, float* outMass = nullptr, float* outMaxExtent = nullptr) const;
        // One bounded momentum change for exactly the struck connected fragment.
        bool applyKick(std::size_t part, const osg::Vec3f& velocity, const osg::Vec3f& point);
        bool applyCorpseImpulse(std::size_t part, const osg::Vec3f& point,
            const osg::Vec3f& localDeltaV, const osg::Vec3f& carryDeltaV, bool isMelee);
        bool applyCorpseImpulseAtPoint(const osg::Vec3f& point,
            const osg::Vec3f& localDeltaV, const osg::Vec3f& carryDeltaV, bool isMelee,
            unsigned ignoredFragmentMask = 0);
        bool applyGroundFinisherImpulse(const osg::Vec3f& point, float strength, bool pullOut);
        int kickCount() const { return mKickCount; }
        std::map<std::string, double> getEnhancementState() const;
        bool applyImpact(std::size_t part, const osg::Vec3f& point, const osg::Vec3f& impulse,
            std::uint64_t id, bool alreadyApplied = false);
        void configureEnhancement();
        void setWater(bool enabled, float height) { mWaterEnabled = enabled; mWaterHeight = height; }
        bool getEquipmentFrame(bool left, osg::Matrixf& frame, osg::Vec3f& linear, osg::Vec3f& angular) const;
        std::vector<JPH::Body*> getEquipmentGripBodies() const;
        bool startSuperKick(std::uint64_t token, std::uint64_t kickId, const osg::Vec3f& velocity,
            const JPH::Body* attacker);
        std::map<std::string, double> getSuperKickState() const;
        void guardSuperKickSpawn();
        std::size_t chooseWallPinPart(const osg::Vec3f& hitPos, bool headHit, float& outClearance) const;
        osg::Vec3f getPartCenter(std::size_t part, osg::Vec3f* rendered = nullptr) const;
        bool startWallPinCarry(std::size_t part, const osg::Vec3f& wallPos, const osg::Vec3f& wallNormal,
            const osg::Vec3f& pinDir, float carrySpeed, float maxTime, float partClearance);
        WallPinCarryStatus pollWallPinCarry(
            osg::Vec3f& outWallPos, osg::Vec3f& outWallNormal, JPH::BodyID& outSurfaceId) const;
        void cancelWallPinCarry();
        bool lockWallPin(std::size_t part, const osg::Vec3f& pinWorldPos, const osg::Vec3f& pinDir,
            const osg::Vec3f& wallNormal, bool freshImpact);
        bool updateWallPinAnchor(const osg::Vec3f& newPinWorldPos, const osg::Vec3f& newPinDir,
            const osg::Vec3f& newWallNormal);
        bool releaseWallPin(bool wakeAndNudge = true);
        void excludeWallPinWeapon(const JPH::Body& weapon);
        bool isWallPinned() const { return mWallPinned; }
        bool isWallPinCarrying() const;
        std::size_t wallPinPart() const { return mWallPinPart; }
        JPH::Body* wallPinBody() const
        {
            return (mWallPinned && mWallPinPart < mBodies.size()) ? mBodies[mWallPinPart] : nullptr;
        }
        const osg::Vec3f& wallPinPos() const { return mWallPinPos; }
        const osg::Vec3f& wallPinDir() const { return mWallPinDir; }
        const osg::Vec3f& wallPinNormal() const { return mWallPinNormal; }
    private:
        unsigned cutMask() const;
        std::string encodePartPoses(bool allCuts) const;
        struct Part;
        void setDetachedShape(Part& part, const JPH::Shape* shape);
        void alignFragmentJoints(std::vector<JPH::RMat44>& poses, const std::vector<unsigned>& fragments) const;
        void alignNpcFragments(std::vector<JPH::RMat44>& poses, std::string_view bonePose,
            const JPH::RMat44& frame, const std::vector<unsigned>& fragments) const;
        std::optional<std::size_t> cutPart(unsigned bit) const;
        std::optional<std::size_t> findPartByCanonicalBone(std::string_view canonical) const;
        bool isDescendantOf(std::size_t part, std::size_t root) const;
        void makeBody(Part& part, const JPH::RMat44& bodyWorld, float mass);
        void addToWorld(RagdollStart start, std::optional<float> savedBottom = std::nullopt, bool startAsleep = false);
        void setupController(JPH::RagdollSettings& hierarchy);
        void recordInitialPose(const BoneMatrices& bones);
        bool fitLegacyAppendages(const CreatureRig& rig, std::vector<JPH::RMat44>& pose,
            const std::vector<bool>& restored, bool fromBones, std::span<const JPH::RVec3> centers = {}) const;
        void addJoint(size_t parentIndex, size_t childIndex, const osg::Vec3f& position,
            float swing1, float swing2, float twist);
        PhysicsTaskScheduler* mTaskScheduler;
        std::atomic<bool> mLivingRagdoll{ false };
        std::optional<std::vector<JPH::RMat44>> decodeLimbPose(
            std::string_view savedPose, unsigned mask, const JPH::RMat44& frame,
            std::string_view bonePose, const std::vector<unsigned>& fragments) const;
        std::vector<std::unique_ptr<Part>> mParts;
        // Outside the articulated skeleton and its stable save indices.
        std::vector<std::unique_ptr<Part>> mLooseMeshes;
        void dropLooseMeshes(RagdollStart placement);
        std::size_t mRootPoseIndex = 0;
        std::vector<std::unique_ptr<RagdollEnhancement::ConeTwist>> mJoints;
        std::unique_ptr<RagdollStepAction> mController;
        std::vector<JPH::Body*> mBodies;
        std::vector<RagdollEnhancement::ConeTwist*> mConstraints;
        std::array<JPH::Quat, 11> mBoneInBody;
        mutable std::vector<JPH::RMat44> mLastTransforms;
        mutable std::vector<JPH::RMat44> mScratchRendered;
        mutable std::vector<JPH::RMat44> mLastRenderedTransforms;
        mutable std::vector<JPH::RMat44> mLastPublishedTransforms;
        mutable bool mPublishedSleep = false;
        std::optional<RagdollControlConfig> mAppliedConfig;
        mutable std::vector<std::pair<std::string, osg::Matrixf>> mLastPoses;
        mutable std::vector<std::pair<std::string, osg::Matrixf>> mOutputPoses;
        mutable bool mOutputPosesDirty = true;
        osg::Vec3f mActorOffset;
        osg::Vec3f mInitialRootVelocity, mInheritedVelocity, mImpulse, mContact, mCOM, mCOMVelocity, mInitialCOMVelocity;
        mutable std::vector<JPH::Vec3> mLinearVelocities, mAngularVelocities;
        mutable float mMaxSpeed = 0.f, mMaxAngularSpeed = 0.f;
        float mInitialMaxAngularSpeed = 0.f;
        osg::Vec3f mInitialPlacement;
        float mInitialRelativeError = 0.f;
        float mInitialPoseError = 0.f, mInitialRotationError=0.f, mInitialMatrixError=0.f;
        float mLandingCount=0.f, mLastFallHeight=0.f, mLastFallDamage=0.f;
        std::string mAssemblyPose;
        std::string mNpcLocalPose;
        bool mHeadDetached = false;
        osg::observer_ptr<osg::Node> mHeadGeometry, mLimbGeometry;
        bool mTorsoDetached = false;
        unsigned mSeveredLimbsMask = 0;
        std::size_t mHeadPart = 0;
        bool mHasHeadPart = false;
        std::vector<unsigned> mPartFragment;
        std::array<float, 3> mLimbDetachErrors{};
        bool mLimbPoseRestored = false, mLimbPosePayloadRejected = false;
        float mLimbPoseRestoreError = 0;
        std::array<float, 3> mTorsoDetachErrors{};
        bool mTorsoPoseRestored = false, mTorsoPosePayloadRejected = false;
        float mTorsoPoseRestoreError = 0, mTorsoPoseRestoreDisplacement = 0,
            mTorsoPoseRestoreRotation = 0, mTorsoPoseAnchorDistance = 0;
        int mKickCount = 0;
        float mHeadDetachTransformError = 0.f;
        float mHeadDetachLinearVelocityError = 0.f;
        float mHeadDetachAngularVelocityError = 0.f;
        osg::Vec3f mHeadDetachLinearVelocity, mHeadDetachAngularVelocity;
        std::array<osg::Vec3f, 10> mHeadDetachRetainedState{};
        std::array<osg::Vec3f, 8> mHeadDetachAppliedState{};
        std::vector<osg::Vec3f> mHeadDetachPartVelocities;
        UnsupportedExtremityBones mUnsupportedExtremityBones;
        bool mRegistered = false;
        unsigned mFittedCutMask = 0;
        const CreatureRig* mCreature = nullptr; // model cache, shared by all instances
        float mTotalMass = 0.f; // Immutable dynamic mass; held fragments temporarily have zero inverse mass.
        float mKickScale = 1.f;
        bool mWaterEnabled = false;
        float mWaterHeight = 0.f;
        std::uint64_t mSuperKickToken = 0;
        JPH::SixDOFConstraint* mWallPinConstraint = nullptr;
        std::size_t mWallPinPart = 0;
        osg::Vec3f mWallPinPos;
        osg::Vec3f mWallPinDir;
        osg::Vec3f mWallPinNormal;
        JPH::Vec3 mWallPinLocalPos{ 0.f, 0.f, 0.f };
        JPH::Vec3 mWallPinLocalAxisX{ 0.f, 1.f, 0.f };
        JPH::Vec3 mWallPinLocalAxisY{ 1.f, 0.f, 0.f };
        JPH::BodyID mWallPinWeapon;
        bool mWallPinned = false;
    };
}
#endif
