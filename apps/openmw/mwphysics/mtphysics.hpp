#ifndef OPENMW_MWPHYSICS_MTPHYSICS_H
#define OPENMW_MWPHYSICS_MTPHYSICS_H

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <map>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <Jolt/Jolt.h>
#include <Jolt/Core/UnorderedMap.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include "joltlayers.hpp"
#include "components/misc/budgetmeasurement.hpp"
#include "components/esm3/refnum.hpp"
#include "components/misc/framestats.hpp"
#include "physicssystem.hpp"
#include "ptrholder.hpp"
#include "dynamictransform.hpp"
#include "ragdollstep.hpp"
#include "telemetry.hpp"

namespace ESM
{
    struct Container;
}

namespace MWWorld
{
    class ESMStore;
}

namespace MWPhysics
{
    namespace LimbSevering
    {
        struct Split;
    }

    struct ThinPropSweep;
    class ContactEvents;
    class BodyActivationTracker;
    class DynamicsStepListener;

    int physicsWorkerCount(int requested, unsigned int logicalProcessors);

    class PhysicsTaskScheduler
    {
    public:
        explicit PhysicsTaskScheduler(float physicsDt);
        ~PhysicsTaskScheduler();

        /// @brief move actors taking into account desired movements and collisions
        /// @param numSteps how much simulation step to run
        /// @param timeAccum accumulated time from previous run to interpolate movements
        /// @param actorsData per actor data needed to compute new positions
        /// @return new position of each actor
        void applyQueuedMovements(float frameDt, float& timeAccum, std::vector<Simulation>& simulations,
            Misc::FrameClock::time_point statsEpoch, unsigned int frameNumber, Misc::FrameStats& stats);
        void simulateDynamics(float dt);

        void resetSimulation(const ActorMap& actors);
        JPH::ShapeRefC getItemHull(
            const std::vector<osg::Vec3f>& vertices, float scale, bool release, JPH::AABox& bounds);
        osg::Vec3f applyObjectImpulse(const std::shared_ptr<Object>& object, const osg::Vec3f& impulse, float mass,
            const std::optional<osg::Vec3f>& contactOrigin = std::nullopt,
            const std::vector<osg::Vec3f>& vertices = {}, const JPH::Body* owner = nullptr);
        std::shared_ptr<PendingEquipmentHull> prepareReleasedEquipment(
            const std::shared_ptr<const ESM::ReleasedEquipmentState>& snapshot, float scale);
        void addReleasedObject(const std::shared_ptr<Object>& object, const ESM::ReleasedEquipmentState& release);
        void setReleasedObjectMotion(const std::shared_ptr<Object>& object, const osg::Vec3f& linear,
            const osg::Vec3f& angular, const std::vector<JPH::Body*>& gripBodies);
        std::vector<osg::Vec3f> readReleasedObject(const std::shared_ptr<Object>& object) const;
        void changeRagdollVelocities(const std::vector<std::pair<JPH::Body*, JPH::Vec3>>& changes);
        void configureRagdoll(RagdollStepAction* action, const struct RagdollControlConfig& config);
        bool applyRagdollImpact(RagdollStepAction* action, const struct RagdollImpact& event);
        bool applyRagdollKick(RagdollStepAction* action, std::size_t part, const JPH::Vec3& point,
            const JPH::Vec3& velocity, std::uint64_t id);
        bool hasRagdollInBox(const JPH::AABox& box) const;
        bool hasTrackedDynamics() const
        {
            return !mRagdollTransforms.empty() || !mDynamicTransforms.empty() || !mLooseTransforms.empty();
        }
        bool applyRagdollCorpseImpulse(RagdollStepAction* action, std::size_t part, const JPH::Vec3& point,
            const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee);
        bool applyRagdollCorpseImpulseAtPoint(RagdollStepAction* action, const JPH::Vec3& point,
            const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee,
            unsigned ignoredFragmentMask = 0);
        bool applyRagdollGroundFinisherImpulse(RagdollStepAction* action, const JPH::Vec3& point,
            float strength, bool pullOut);
        std::map<std::string, double> readRagdollControl(
            RagdollStepAction* action, const std::vector<JPH::Body*>& bodies) const;
        struct SuperKickActor
        {
            const JPH::Body* object;
            osg::Vec3f velocity;
            ESM::RefNum refNum;
        };
        void setSuperKickActors(const std::vector<SuperKickActor>& actors);
        bool hasActiveSuperKicks() const;
        void startSuperKick(std::uint64_t token, std::uint64_t kickId, const std::vector<JPH::Body*>& bodies,
            const osg::Vec3f& velocity, const JPH::Body* attacker);
        std::map<std::string, double> readSuperKick(std::uint64_t token) const;
        void cancelSuperKick(std::uint64_t token);
        struct SuperKickContact
        {
            std::uint64_t token;
            const JPH::Body* actor;
            osg::Vec3f transfer;
        };
        std::vector<SuperKickContact> takeSuperKickContacts();
        // Newly created victims can overlap the projectile by the time the main
        // thread receives its witness. Exclude only genuinely overlapping pairs
        // until narrow-phase separation, without changing normal world contacts.
        void guardSuperKickSpawn(const std::vector<JPH::Body*>& bodies);
        void setWater(bool enabled, float height);

        // Wait for every independent shape before the caller registers any bodies.
        void buildRagdollShapes(std::size_t count, const std::function<void(std::size_t)>& build);
        void addRagdollBodies(const std::vector<JPH::Body*>& bodies,
            const std::vector<RagdollEnhancement::ConeTwist*>& constraints, RagdollStepAction* action,
            JPH::Vec3Arg safeAnchor, RagdollStart placement, std::optional<float> savedBottom = std::nullopt,
            bool startAsleep = false);
        void removeRagdollBodies(const std::vector<JPH::Body*>& bodies,
            const std::vector<RagdollEnhancement::ConeTwist*>& constraints, RagdollStepAction* action);
        void sleepRagdollBodies(const std::vector<JPH::Body*>& bodies);
        struct RagdollDetachSnapshot
        {
            JPH::RMat44 before, after;
            JPH::Vec3 linearBefore, linearAfter, angularBefore, angularAfter;
            struct Momentum
            {
                JPH::Vec3 center{ 0, 0, 0 }, linear{ 0, 0, 0 }, angular{ 0, 0, 0 };
                float mass = 0;
            } retainedBefore, retainedAfter;
            float retainedTransformError = 0, retainedLinearVelocityError = 0,
                     retainedAngularVelocityError = 0;
            JPH::Vec3 requestedVelocity{ 0, 0, 0 }, requestedHeadImpulse{ 0, 0, 0 },
                headAngularExpected{ 0, 0, 0 }, appliedHeadImpulse{ 0, 0, 0 };
            float targetLinearVelocityError = 0, unclampedHeadAngularSpeed = 0;
            bool launched = false;
            std::vector<JPH::Vec3> partLinearAfter;
        };
        RagdollDetachSnapshot detachRagdollConstraint(RagdollEnhancement::ConeTwist* constraint, RagdollStepAction* oldAction,
            RagdollStepAction* newAction, JPH::Body* detachedBody, const std::vector<JPH::Body*>& bodies,
            const LimbSevering::Split& split,
            const JPH::Vec3& cutVelocity, const JPH::Vec3& headAngularImpulse, bool corpseCut = false);
        // Remove one torso joint and replace its controller between solver steps.
        // Return maximum transform, requested-linear and preserved-angular errors.
        struct RagdollTorsoDetachSnapshot
        {
            // Errors are relative to the intended transforms/velocities, which
            // include the deliberate fragment placement when restoring a save.
            std::array<float, 3> errors{};
            bool poseRestored = false;
            float poseRestoreError = 0, poseRestoreDisplacement = 0,
                poseRestoreRotation = 0, poseAnchorDistance = 0;
        };
        RagdollTorsoDetachSnapshot detachRagdollTorso(RagdollEnhancement::ConeTwist* constraint,
            RagdollStepAction* oldAction, RagdollStepAction* newAction,
            const std::vector<JPH::Body*>& bodies, std::size_t lowerAnchor, std::size_t upperAnchor,
            const LimbSevering::Split& split, const JPH::Vec3& cutVelocity,
            const JPH::Vec3& upperSeparation,
            const std::optional<std::array<JPH::RMat44, 2>>& desiredAnchors = {}, bool corpseCut = false);
        struct RagdollLimbDetachSnapshot
        {
            std::array<float, 3> errors{};
            bool poseRestored = false;
            float poseRestoreError = 0;
        };
        RagdollLimbDetachSnapshot detachRagdollLimbs(const std::vector<RagdollEnhancement::ConeTwist*>& constraints,
            RagdollStepAction* oldAction, RagdollStepAction* newAction,
            const std::vector<JPH::Body*>& bodies, const LimbSevering::Split& split,
            const JPH::Vec3& cutVelocity,
            const std::optional<std::vector<JPH::RMat44>>& desiredPose);
        // LegacyAnchor expects the saved pelvis or chest first in parts.
        enum class FragmentFit { Resting, SleepOnSupport, Resized, LegacyAnchor };
        void fitFragment(const std::vector<JPH::Body*>& parts, FragmentFit mode = FragmentFit::Resting,
            float growth = 0.f);
        void restoreRagdollPart(JPH::Body& body, const JPH::RMat44& transform,
            const JPH::Vec3& linear, const JPH::Vec3& angular);
        JPH::RMat44 renderedRagdollTransform(const JPH::Body& body, std::optional<float> interpolation) const;
        JPH::RMat44 renderedLooseMeshTransform(const JPH::Body& body) const;
        JPH::RMat44 renderedSeveredHandTransform(const JPH::Body& body) const;
        void readRigidBodyTransformsInto(const std::vector<JPH::Body*>& bodies,
            std::vector<JPH::RMat44>& transforms, std::vector<JPH::Vec3>* linear = nullptr,
            std::vector<JPH::Vec3>* angular = nullptr, std::vector<JPH::RMat44>* rendered = nullptr,
            std::optional<float> interpolation = std::nullopt) const;
        std::vector<JPH::RMat44> readRigidBodyTransforms(const std::vector<JPH::Body*>& bodies,
            std::vector<JPH::Vec3>* linear = nullptr, std::vector<JPH::Vec3>* angular = nullptr,
            std::vector<JPH::RMat44>* rendered = nullptr, std::optional<float> interpolation = std::nullopt) const;
        bool hasDynamicBodyInBox(const JPH::AABox& box) const;
        void trackCollidedObject(Object* object);
        void untrackCollidedObject(Object* object);
        void resetCollidedObjects();
        struct DynamicObjectTransform
        {
            MWWorld::Ptr ptr;
            JPH::RMat44 authoritative, rendered;
            bool authoritativeChanged;
            bool missile;
            bool settled;
            bool sleeping;
        };
        std::vector<DynamicObjectTransform> readDynamicObjectTransforms();
        void disableDynamicObjects(bool props, bool equipment);
        bool sceneryNavigationRequired(JPH::Body& body, bool moved);
        void addSleepingProp(const std::shared_ptr<Object>& object, const std::vector<osg::Vec3f>& vertices, float mass,
            const std::optional<osg::Vec3f>& roomHint = std::nullopt, const JPH::Vec3& shift = JPH::Vec3::sZero());
        void excludeInitialOverlap(const JPH::Body& a, const JPH::Body& b);
        void wakeDynamicProp(const std::shared_ptr<Object>& object);
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> getActiveDynamicPropBoxes(float dt) const;
        void holdObject(const std::shared_ptr<Object>& object, const std::vector<osg::Vec3f>& vertices,
            float mass, const JPH::Body* owner, osg::Vec3f* initialLinearVel = nullptr,
            osg::Vec3f* initialAngularVel = nullptr);
        float holdDetachedFragment(const std::vector<JPH::Body*>& bodies,
            const std::vector<RagdollEnhancement::ConeTwist*>& joints,
            const JPH::Body* owner, osg::Vec3f& minimum, osg::Vec3f& maximum, osg::Matrixf& pickupTransform,
            osg::Vec3f* initialLinearVel = nullptr, osg::Vec3f* initialAngularVel = nullptr);
        void setHeldPose(const osg::Vec3f& center, const osg::Quat& rotation, const Object* object);
        float sweepHeldPose(const osg::Vec3f& from, const osg::Vec3f& to,
            const osg::Quat& rotation, osg::Vec3f* outNormal = nullptr, bool includeProps = false) const;
        bool heldPoseClear(const osg::Vec3f& center, const osg::Quat& rotation,
            const osg::Vec3f& eye, osg::Vec3f* separation) const;
        struct SpearFlightParams
        {
            bool spearWeapon = false;
            bool sharpWeapon = false;
            bool pinWeapon = false;
            float weaponWeight = 0.f;
            float weaponTipY = 0.f;
            float weaponLength = 0.f;
            float weaponBladeLength = 0.f;
            osg::Vec3f weaponEdge = osg::Vec3f(1.f, 0.f, 0.f);
            osg::Vec3f weaponAxis = osg::Vec3f(0.f, 1.f, 0.f);
            osg::Vec3f weaponFlat = osg::Vec3f(0.f, 0.f, 1.f);
            osg::Vec3f shaftOffset{};
            osg::Vec3f pinAim{};
            int targetLayer = 0;
            bool targetDynamic = false;
        };
        bool releaseHeldObject(const JPH::Body* owner, const osg::Vec3f& linearVelocity,
            const osg::Vec3f& angularVelocity, bool thrown, bool adrenaline, float mass,
            const SpearFlightParams& spear, bool leaveInPlace = false, bool keepActive = false);
        bool releaseHeldObject(const JPH::Body* owner, const osg::Vec3f& linearVelocity,
            const osg::Vec3f& angularVelocity, bool thrown, bool adrenaline, float mass,
            bool leaveInPlace = false, bool keepActive = false)
        {
            return releaseHeldObject(owner, linearVelocity, angularVelocity, thrown, adrenaline, mass,
                SpearFlightParams{}, leaveInPlace, keepActive);
        }
        void setDynamicBodyVelocity(const JPH::Body* body, const osg::Vec3f& linear, const osg::Vec3f& angular);
        void excludeBodyCollision(const JPH::Body& a, const JPH::Body& b, float minimumTime = 0.5f);
        void setObjectKinematicForPin(const Object& object);
        void setPinnedWeaponPose(const Object& object, const osg::Vec3f& origin, const osg::Quat& rotation);
        void clearHeldState();
        void discardHeldState();
        bool hasHeldObject() const;
        bool willStepDynamics(float dt) const
        {
            const float targetDt = mDefaultPhysicsDt * 0.5f;
            return (hasActiveDynamics() || mHasUnsettledHistory)
                && (mDynamicsTimeAccum + dt >= targetDt);
        }
        osg::Vec3f getHeldCenter() const;
        osg::Quat getHeldRotation() const;
        struct FlyingObjectHit
        {
            const JPH::Body* item = nullptr;
            const JPH::Body* actor = nullptr;
            const JPH::Body* owner = nullptr;
            osg::Vec3f hitPos;
            osg::Vec3f velocity;
            osg::Vec3f hitNormal;
            float mass = 1.f;
            bool adrenaline = false;
            bool thrown = true;
            bool worldHit = false;
            bool spearWeapon = false;
            bool sharpWeapon = false;
            bool pinWeapon = false;
            float weaponWeight = 0.f;
            float weaponTipY = 0.f;
            float weaponLength = 0.f;
            float weaponBladeLength = 0.f;
            osg::Vec3f weaponEdge = osg::Vec3f(1.f, 0.f, 0.f);
            osg::Vec3f weaponAxis = osg::Vec3f(0.f, 1.f, 0.f);
            osg::Vec3f weaponFlat = osg::Vec3f(0.f, 0.f, 1.f);
            osg::Vec3f shaftOffset{};
            osg::Vec3f pinAim{};
            int targetLayer = 0;
            bool targetDynamic = false;
            osg::Quat preImpactRot;
            bool hasPreImpactRot = false;
        };
        std::vector<FlyingObjectHit> takeFlyingObjectHits();

        // Observe live throws between steps, before their first impact retires them.
        template <class Probe>
        MWWorld::Ptr takeAdrenalineThrowTarget(Probe&& probe)
        {
            for (auto& flight : mFlyingObjects)
            {
                if (!flight.adrenaline || flight.approachSent || !flight.body || !flight.owner)
                    continue;
                if (auto target = probe(*flight.body, *flight.owner); !target.isEmpty())
                {
                    flight.approachSent = true;
                    return target;
                }
            }
            return {};
        }

        struct DynamicObjectImpact
        {
            const JPH::Body* item = nullptr;
            osg::Vec3f position;
            osg::Vec3f normal;
            float speed = 0.f;
        };
        std::vector<DynamicObjectImpact> takeDynamicImpacts();

        struct FallingHit
        {
            JPH::BodyID actor, source;
            osg::Vec3f point, velocity, normal;
            float speed;
            bool overhead;
        };
        std::vector<FallingHit> takeFallingHits() { return std::exchange(mFallingHits, {}); }

        JPH::PhysicsSystem& world() { return mWorld; }
        void optimize();
        void setSuppressBroadPhaseReclaim(bool suppress) { mSuppressBroadPhaseReclaim = suppress; }
        std::size_t broadPhaseRemovalsSinceOptimize() const { return mBroadPhaseRemovals; }
        // All scheduler entry points run on the main thread outside Update() and parallelFor().
        JPH::BodyInterface& bodies() { return mWorld.GetBodyInterfaceNoLock(); }
        JPH::Body* createPhysicsBody(const JPH::BodyCreationSettings& settings);
        void addCollisionObject(JPH::Body* body, bool activate = false);
        void destroyCollisionObject(JPH::Body* body);
        void forgetBodyExclusions(const JPH::Body& body);
        void resetDynamicObjectHistory(const Object& object);
        void updateSingleAabb(const std::shared_ptr<PtrHolder>& ptr);
        bool getLineOfSight(const std::shared_ptr<Actor>& actor1, const std::shared_ptr<Actor>& actor2);
        PtrHolder* getUserPointer(const JPH::Body* object) const;
        PtrHolder* getUserPointer(JPH::BodyID id) const;
        void forgetBody(JPH::Body* body);

        std::optional<float> findCachedContainerBaseMass(
            const MWWorld::ESMStore* store, const ESM::Container* base);
        void cacheContainerBaseMass(const MWWorld::ESMStore* store, const ESM::Container* base, float mass);
        void clearContainerMassCache();

        PhysicsTelemetry collectTelemetry() const;
        std::vector<ActiveBodyDiagnostic> diagnoseActiveBodies(std::size_t maxCount = 256) const;
        PhysicsTelemetry& frameTelemetry() { return mFrameTelemetry; }
        const PhysicsTelemetry& frameTelemetry() const { return mFrameTelemetry; }
        void recordBroadPhaseRemovals(std::size_t count);

    private:
        friend class DynamicsStepListener;
        bool hasLineOfSight(const Actor* actor1, const Actor* actor2) const;
        void refreshLOSCache();
        std::tuple<unsigned, float> calculateStepConfig(float timeAccum) const;
        JoltBPLayerInterface mLayers;
        JoltObjectLayerPairFilter mPairs;
        JoltObjectVsBroadPhaseLayerFilter mTrees;
        std::unique_ptr<ContactEvents> mContacts;
        std::unique_ptr<BodyActivationTracker> mActivationTracker;
        std::unique_ptr<DynamicsStepListener> mStepListener;
        std::unique_ptr<JPH::TempAllocator> mAllocator;
        std::unique_ptr<JPH::JobSystem> mJobs;
        std::vector<std::weak_ptr<PendingEquipmentHull>> mPendingEquipmentHulls;
        struct ItemHull
        {
            std::vector<osg::Vec3f> mVertices;
            std::uint64_t mHash = 0;
            float mScale = 0.f;
            bool mRelease = false;
            JPH::AABox mBounds;
            JPH::ShapeRefC mShape;
        };
        std::mutex mItemHullMutex;
        std::array<ItemHull, 64> mItemHulls;
        std::size_t mNextItemHull = 0;
        JPH::PhysicsSystem mWorld;
        struct RagdollBodyState : DynamicTransformHistory
        {
            using DynamicTransformHistory::DynamicTransformHistory;
            unsigned steps = 0;
            unsigned slides = 0;
            unsigned pushes = 0;
        };
        std::unordered_map<const JPH::Body*, RagdollBodyState> mRagdollTransforms;
        // Standalone fragments have no Object and must not count towards ragdoll crowd thresholds.
        std::unordered_map<const JPH::Body*, DynamicTransformHistory> mLooseTransforms;
        std::vector<RagdollStepAction*> mRagdollActions;
        struct SuperKickProjectile
        {
            std::uint64_t kickId = 0;
            std::vector<JPH::Body*> bodies;
            std::vector<JPH::RMat44> before;
            std::vector<JPH::Vec3> linear, angular;
            std::unordered_set<const JPH::Body*> hitActors;
            std::unordered_set<ESM::RefNum> hitRefs;
            const JPH::Body* attacker = nullptr;
            JPH::Vec3 direction{ 0, 0, 0 }, initialCenter{ 0, 0, 0 }, velocity{ 0, 0, 0 },
                lastPoint{ 0, 0, 0 }, lastNormal{ 0, 0, 0 }, lastTransfer{ 0, 0, 0 };
            float age = 0, unsupported = 0, lastFraction = 0, lastContactSpeed = 0;
            unsigned steps = 0, sweeps = 0, contacts = 0, blocked = 0, rejectedSpeed = 0, lastPart = 0;
            int stopped = 0; // 0 active, 1 lifetime, 2 momentum, 3 landing, 4 invalid
            bool airborne = false, lastOverlap = false;
        };
        std::unordered_map<std::uint64_t, SuperKickProjectile> mSuperKicks;
        std::unordered_set<const JPH::Body*> mSuperKickActors;
        std::unordered_map<const JPH::Body*, JPH::Vec3> mSuperKickActorVelocities;
        std::unordered_map<const JPH::Body*, ESM::RefNum> mSuperKickActorRefs;
        std::vector<SuperKickContact> mSuperKickContacts;
        void beforeSuperKickStep();
        void afterSuperKickStep(float duration);
        void forgetSuperKickObject(const JPH::Body* object);
        float mRagdollInterpolation = 1.f;
        float mDynamicsTimeAccum = 0.f;
        float mLastDynamicsStepDt = 1.f / 60.f;
        bool hasActiveDynamics() const;
        // Separate registry: loose items must not alter ragdoll substep policy.
        struct DynamicProp
        {
            DynamicTransformHistory history;
            float waterDensity;
            bool thinShape = false;
            bool isSheet = false;
            JPH::Vec3 sheetNormal = JPH::Vec3::sAxisZ();
            JPH::Vec3 wallOffset = JPH::Vec3::sZero();
            bool publishedSleep = false;
            bool refreshLoad = false;
            JPH::RVec3 navigationPosition = JPH::RVec3::sZero();
            JPH::Quat navigationRotation = JPH::Quat::sIdentity();
            Misc::FrameClock::time_point navigationLastUpdate{};
            bool navigationStarted = false;
            bool navigationPending = false;

            bool atPublishedRest(const JPH::Body& body) const
            {
                return publishedSleep && !body.IsActive() && body.IsDynamic()
                    && history.current() == body.GetCenterOfMassTransform();
            }
        };
        void placeWakingProp(JPH::Body& body, DynamicProp& prop);
        std::unordered_map<JPH::Body*, DynamicProp> mDynamicTransforms;
        std::vector<ThinPropSweep> mThinPropSweeps;
        std::vector<std::pair<JPH::Body*, JPH::Vec3>> mSheetBodies;
        std::mutex mCollidedObjectsMutex;
        std::vector<Object*> mCollidedObjects;
        bool mHasUnsettledHistory = true;
        void trackDynamicProp(const Object& object, JPH::Body* body);
        std::vector<JPH::BodyID> mUnverifiedEquipment;
        void checkReleasedSupport();
        // Loose missiles retired back to static once Jolt naturally puts them to sleep.
        std::unordered_set<const JPH::Body*> mSettlingMissiles;
        void applyWaterToDynamicProps(float dt);
        void wakePropsAbove(const JPH::Body& body);
        bool mWaterEnabled = false;
        float mWaterHeight = 0.f;
        struct HeldState
        {
            JPH::Body* body = nullptr;
            const JPH::Body* owner = nullptr;
            struct Part
            {
                JPH::Body* body;
                JPH::RMat44 relative;
            };
            std::vector<Part> fragment;
            std::vector<RagdollEnhancement::ConeTwist*> joints;
        };
        void makeKinematic(JPH::Body* body);
        HeldState mHeldState;
        struct FlyingObjectState
        {
            JPH::Body* body = nullptr;
            const JPH::Body* owner = nullptr;
            float age = 0.f;
            float mass = 1.f;
            bool adrenaline = false;
            bool thrown = true;
            SpearFlightParams spear{};
            std::vector<JPH::Body*> parts;
            bool approachSent = false;
        };
        std::vector<FlyingObjectState> mFlyingObjects;
        std::unordered_map<const JPH::Body*, float> mImpactSoundCooldowns;
        std::vector<FlyingObjectHit> mFlyingHits;
        std::vector<DynamicObjectImpact> mDynamicImpacts;
        std::vector<FallingHit> mFallingHits;
        void updateFlyingSpears(float dt);
        void processContacts(float dt);
        void sanitizeRagdollSpawn(
            const std::vector<JPH::Body*>& bodies, JPH::Vec3Arg safeAnchor);
        float mDefaultPhysicsDt;

        using LOSPair = std::pair<const Actor*, const Actor*>;
        struct LOSPairHash
        {
            JPH::uint64 operator()(const LOSPair& pair) const { return JPH::HashCombineArgs(pair.first, pair.second); }
        };
        struct LOSRequest
        {
            std::weak_ptr<Actor> mFirst;
            std::weak_ptr<Actor> mSecond;
            int mAge = 0;
            bool mResult = false;

            bool expired() const { return mFirst.expired() || mSecond.expired(); }
        };
        JPH::UnorderedMap<LOSPair, LOSRequest, LOSPairHash> mLOSCache;
        std::vector<LOSRequest*> mLOSRefresh;
        int mLOSCacheExpiry;
        Misc::BudgetMeasurement mBudget;
        unsigned int mBudgetCursor = 0;
        int mHeavySolverTier = 0;
        bool mHeavyPileSleep = false;
        float mCrowdCalmTime = 0.f;
        float mCrowdSleepCooldown = 0.f;
        std::vector<JPH::Body*> mCrowdSleepCandidates;
        std::vector<JPH::BodyID> mCrowdSleepIds;
        std::mutex mContainerBaseMassMutex;
        const MWWorld::ESMStore* mContainerBaseMassStore = nullptr;
        std::unordered_map<const ESM::Container*, float> mContainerBaseMassCache;
        static constexpr std::size_t sBroadPhaseReclaimThreshold = 1024;
        std::size_t mBroadPhaseRemovals = 0;
        std::size_t mBroadPhaseUpdatesSinceRemoval = 0;
        bool mSuppressBroadPhaseReclaim = false;
        PhysicsTelemetry mFrameTelemetry;
    };

}
#endif
