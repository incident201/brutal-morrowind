#ifndef OPENMW_MWPHYSICS_PHYSICSSYSTEM_H
#define OPENMW_MWPHYSICS_PHYSICSSYSTEM_H

#include "../mwworld/detachedfragment.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <unordered_map>
#include <unordered_set>
#include <variant>

#include <osg/BoundingBox>
#include <osg/Matrixf>
#include <osg/Quat>

#include <components/misc/framestats.hpp>
#include <components/vfs/pathutil.hpp>

#include "../mwworld/ptr.hpp"

#include "joltlayers.hpp"
#include "ragdollstep.hpp"
#include "raycasting.hpp"
#include "telemetry.hpp"

namespace osg
{
    class Group;
    class Object;
}

namespace MWWorld
{
    struct SeparatedCorpse;
}

namespace MWRender
{
    class Animation;
    class JoltDebugDrawer;
}

namespace Resource
{
    class PhysicsShapeManager;
    class ResourceSystem;
}

namespace JPH
{
    class Body;
    class Shape;
}

namespace ESM
{
    struct ReleasedEquipmentState;
}

namespace ESMTerrain
{
    class LandObject;
}

namespace MWMechanics
{
    struct MeleeSweepHitInfo;
}

namespace MWPhysics
{
    class HeightField;
    class MWWater;
    class Object;
    class Actor;
    class Ragdoll;
    struct CreatureRig;
    struct PendingEquipmentHull;
    struct WalkingFeet;
    struct SceneryShape;
    struct GripSurface;
    class PhysicsTaskScheduler;
    class Projectile;
    class ProjectileMedium;
    struct ProjectileShield;
    enum ScriptedCollisionType : char;

    using ActorMap = std::unordered_map<const MWWorld::LiveCellRefBase*, std::shared_ptr<Actor>>;

    struct ContactPoint
    {
        MWWorld::Ptr mObject;
        osg::Vec3f mPoint;
        osg::Vec3f mNormal;
    };

    // Keep the last two complete rendered poses. Only an actor entering
    // ragdoll needs the per-bone linear and angular velocities.
    struct RagdollAnimationSample
    {
        using BoneMotion = std::map<std::string, std::pair<osg::Vec3f, osg::Vec3f>, std::less<>>;
        std::map<std::string, osg::Matrixf, std::less<>> bones;
        std::map<std::string, osg::Matrixf, std::less<>> previousBones;
        float deadAge = 0.f;
        float elapsed = 0.f;
        float passiveDelay = 0.f;

        void commitPose(const osg::Vec3f& rootPosition, const CreatureRig* rig);
        BoneMotion motion(const CreatureRig* rig) const;

    private:
        const CreatureRig* mRig = nullptr; // Identity in the model cache.
        osg::Vec3f mRootPosition;
        osg::Vec3f mRootDelta;
        float mPoseInterval = 0.f;
    };

    struct ActorFrameData
    {
        ActorFrameData(Actor& actor, bool inert, bool waterCollision, float slowFall, float waterlevel, bool isPlayer);
        osg::Vec3f mPosition;
        osg::Vec3f mInertia;
        osg::Vec3f mExternalVelocity;
        osg::Vec3f mLocomotionVelocity;
        osg::Vec3f mPushbackResistDir{ 0.f, 0.f, 0.f };
        float mPushbackResistTime = 0.f;
        osg::Vec3f mSimulationVelocity;
        const bool mKineticMovement;
        const bool mBrutalRushing;
        const bool mHasMovementInput;
        const float mFurniturePushScale;
        const bool mBrutalSliding;
        const bool mBrutalSlideLow;
        const float mBrutalSlideFrictionBlend; // Active glide, then the phase-3 exit only.
        bool mBrutalSlideDownhill = false;
        osg::Vec3f mBrutalSlideGroundNormal;
        osg::Vec3f mBrutalSlideGroundPoint;
        float mSlideActorContactTime = 0.f;
        float mExternalImpactSpeed = 0.f;
        osg::Vec3f mExternalImpactPosition;
        osg::Vec3f mExternalImpactNormal;
        JPH::BodyID mExternalImpactObject;
        struct BodyPush
        {
            const JPH::Body* body = nullptr;
            osg::Vec3f point;
            osg::Vec3f direction;
            float speed = 0.f;
            float slideStep = 0.f;
        } mBodyPush;
        struct ActorPush
        {
            JPH::BodyID body;
            osg::Vec3f direction;
            float speed = 0.f;
        } mActorPush;
        JPH::BodyID mStandingOn;
        bool mIsOnGround;
        bool mIsOnSlope;
        bool mWalkingOnWater;
        const bool mInert;
        JPH::Body* mCollisionObject;
        const int mCollisionMask;
        const float mSwimLevel;
        float mGravityScale = 1.f;
        const float mSlowFall;
        osg::Vec2f mRotation;
        osg::Vec3f mMovement;
        osg::Vec3f mLastStuckPosition;
        const float mWaterlevel;
        float mHalfExtentsZ;
        float mOldHeight;
        unsigned int mStuckFrames;
        const bool mFlying;
        const bool mWasOnGround;
        const bool mIsAquatic;
        const bool mWaterCollision;
        const bool mSkipCollisionDetection;
        const bool mIsPlayer;
    };

    struct ProjectileFrameData
    {
        ProjectileFrameData(Projectile& projectile, std::shared_ptr<const std::vector<ProjectileShield>> shields);
        osg::Vec3f mPosition;
        osg::Vec3f mMovement;
        JPH::BodyID mCaster;
        const JPH::Body* mCollisionObject;
        Projectile* mProjectile;
        std::shared_ptr<const std::vector<ProjectileShield>> mShields;
    };

    struct WorldFrameData
    {
        WorldFrameData();
        bool mIsInStorm;
        osg::Vec3f mStormDirection;
        float mStormWalkMult = 1.f;
    };

    struct HeldObjectInfo
    {
        osg::Vec3f halfExtents;
        float mass = 1.f;
        float radius = 4.f;
        bool dualGrip = false;
        bool meleeWeapon = false;
        bool pocketTake = false;
    };

    struct HeldObjectGrip
    {
        osg::Vec3f center, half, contact;
        int lengthAxis = 0;
        int depthAxis = 2;
        float span = 0.f;
        float thickness = 0.f;
        float shieldDepth = 0.f;
        // In model space, right hand first. The empty array is used for rim grips.
        std::array<osg::Vec3f, 2> shieldGrips{};
        std::array<float, 2> shieldGripRadii{};
        osg::Vec3f headForward, headUp;
        osg::Vec3f weaponEdge = osg::Vec3f(1.f, 0.f, 0.f);
        osg::Vec3f weaponAxis = osg::Vec3f(0.f, 1.f, 0.f);
        osg::Vec3f weaponFlat = osg::Vec3f(0.f, 0.f, 1.f);
        osg::Vec3f weaponHandle;
        osg::Vec3f weaponSupport;
        float weaponHandleRadius = 1.2f;
        float weaponSupportThickness = 0.8f;
        float weaponSupportY = 24.f;
        float weaponTipY = 30.f;
        float weaponLength = 30.f;
        float weaponBladeLength = 24.f;
        float weaponWeight = 5.f;
        bool head = false;
        bool narrowEnd = false;
        bool firmGrip = false;
        bool pinchGrip = false;
        bool paperSheet = false;
        bool throwingStar = false;
        bool isCrossbow = false;
        bool isBasket = false;
        signed char endUpSign = 0; // +1: +lengthAxis points up; -1: -lengthAxis points up
        bool dual = false;
        bool shaft = false;
        bool uprightShaft = false;
        bool uprightLight = false;
        bool shield = false;
        bool shieldStraps = false;
        bool scenery = false;
        std::shared_ptr<const GripSurface> surface;
        bool meleeWeapon = false;
        bool sharpWeapon = false;
        bool pinWeapon = false;
        bool pocketTake = false;
    };

    struct ThrownObjectHit
    {
        MWWorld::Ptr item;
        MWWorld::Ptr victim;
        MWWorld::Ptr attacker;
        osg::Vec3f hitPos;
        osg::Vec3f velocity;
        osg::Vec3f hitNormal;
        float mass = 1.f;
        bool adrenaline = false;
        bool thrown = true;
        int ragdollPart = -1;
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
        MWWorld::Ptr worldTarget;
        int targetLayer = 0;
        bool targetDynamic = false;
        osg::Quat preImpactRot;
        bool hasPreImpactRot = false;
    };

    struct DynamicObjectImpact
    {
        MWWorld::Ptr item;
        osg::Vec3f position;
        osg::Vec3f normal;
        float speed = 0.f;
    };

    struct ThrownObjectHitResult
    {
        bool applied = false;
        bool headHit = false;
        bool knockedDown = false;
        float damage = 0.f;
        std::string reaction;
    };

    struct WallPinProbeResult
    {
        bool found = false;
        osg::Vec3f wallPos;
        osg::Vec3f wallNormal;
        osg::Vec3f pinDir;
        MWWorld::Ptr surface;
        float distance = 0.f;
    };

    template <class Ptr, class FrameData>
    class SimulationImpl
    {
    public:
        explicit SimulationImpl(const std::weak_ptr<Ptr>& ptr, FrameData&& data)
            : mPtr(ptr)
            , mData(data)
        {
        }

        std::optional<std::pair<std::shared_ptr<Ptr>, std::reference_wrapper<FrameData>>> lock()
        {
            if (auto locked = mPtr.lock())
                return { { std::move(locked), std::ref(mData) } };
            return std::nullopt;
        }

    private:
        std::weak_ptr<Ptr> mPtr;
        FrameData mData;
    };

    using ActorSimulation = SimulationImpl<Actor, ActorFrameData>;
    using ProjectileSimulation = SimulationImpl<Projectile, ProjectileFrameData>;
    using Simulation = std::variant<ActorSimulation, ProjectileSimulation>;

    class PhysicsSystem : public RayCastingInterface
    {
    public:
        PhysicsSystem(Resource::ResourceSystem* resourceSystem, osg::ref_ptr<osg::Group> parentNode);
        virtual ~PhysicsSystem();

        Resource::PhysicsShapeManager* getShapeManager();

        void optimize();
        void clear();
        void enableWater(float height);
        void setWaterHeight(float height);
        void disableWater();
        std::optional<float> getWaterHeight() const
        {
            return mWaterEnabled ? std::optional<float>(mWaterHeight) : std::nullopt;
        }

        void addObject(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh, osg::Quat rotation,
            int collisionType = Layers::WORLD);
        void addActor(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh);

        int addProjectile(
            const MWWorld::Ptr& caster, const osg::Vec3f& position, VFS::Path::NormalizedView mesh, bool magic);
        void setCaster(int projectileId, const MWWorld::Ptr& caster);
        void removeProjectile(const int projectileId);

        void updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& updated);

        void adjustActorPosition(const MWWorld::Ptr& ptr, const osg::Vec3f& offset);
        Actor* getActor(const MWWorld::Ptr& ptr);
        const Actor* getActor(const MWWorld::ConstPtr& ptr) const;

        const Object* getObject(const MWWorld::ConstPtr& ptr) const;

        Projectile* getProjectile(int projectileId) const;
        const ProjectileMedium& projectileMedium() const { return *mProjectileMedium; }
        void setProjectileShields(std::shared_ptr<const std::vector<ProjectileShield>> shields)
        {
            mProjectileShields = std::move(shields);
        }

        // Object or Actor
        void remove(const MWWorld::Ptr& ptr);

        void updateScale(const MWWorld::Ptr& ptr);

        struct SceneryActivation
        {
            MWWorld::Ptr ptr;
            osg::Vec3f shift;
        };

        float getSceneryMass(const MWWorld::ConstPtr& ptr) const;
        std::optional<float> sceneryCargoLift(const Object& support, const MWWorld::Ptr& item) const;
        bool collectSceneryStack(
            const MWWorld::Ptr& ptr, std::vector<SceneryActivation>& supports, bool lifting = false);
        void activateSceneryStack(const std::vector<SceneryActivation>& supports);
        std::vector<MWWorld::Ptr> getSceneryImpacts(float duration) const;
        bool canHoldObject(const MWWorld::ConstPtr& ptr) const;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> getDynamicPropPromotionBoxes(float dt) const;
        bool promoteSleepingProp(const MWWorld::Ptr& ptr);
        bool wakeDynamicProp(const MWWorld::Ptr& ptr);
        std::pair<MWWorld::Ptr, unsigned> findDetachedGrabFragment(const MWWorld::Ptr& player,
            const osg::Vec3f& from, const osg::Vec3f& to) const;
        bool holdObject(const MWWorld::Ptr& ptr, const MWWorld::Ptr& holder, HeldObjectInfo* info = nullptr,
            unsigned fragment = 0, bool pocketTake = false);
        const HeldObjectGrip& getHeldGrip() const { return mHeldGrip; }
        const osg::Matrixf& getHeldPickupTransform() const { return mHeldPickupTransform; }
        bool advanceHeldPickupCoast(float simDuration);
        void markHeldPickupContacted() { mHeldPickupContacted = true; }
        unsigned getHeldFragment() const { return mHeldFragment; }
        void poseHeldFragment(MWRender::Animation& animation) const;
        void teleportHeldObject(const osg::Vec3f& origin, const osg::Quat& rotation);
        void placeHeldObject(const osg::Vec3f& origin, const osg::Quat& rotation, float duration);
        float sweepHeldObject(const osg::Vec3f& from, const osg::Vec3f& to, const osg::Quat& rotation,
            osg::Vec3f* outNormal = nullptr) const;
        bool heldObjectPoseClear(const osg::Vec3f& origin, const osg::Quat& rotation,
            const osg::Vec3f& eye, osg::Vec3f* separation) const;
        bool releaseHeldObject(const MWWorld::Ptr& holder, const osg::Vec3f& eyePos, const osg::Vec3f& throwDir,
            float throwSpeed, bool adrenaline, bool leaveInPlace = false);
        bool stickDynamicObject(const MWWorld::Ptr& ptr, const osg::Vec3f& position, const osg::Quat& rotation);
        void setDynamicObjectVelocity(const MWWorld::Ptr& ptr, const osg::Vec3f& linear, const osg::Vec3f& angular);
        bool setDynamicObjectKinematicForPin(const MWWorld::Ptr& ptr);
        void setPinnedWeaponPose(const MWWorld::Ptr& ptr, const osg::Vec3f& origin, const osg::Quat& rotation);
        void excludeMissileFromActor(const MWWorld::Ptr& missile, const MWWorld::Ptr& victim);
        void excludeObjectCollision(const MWWorld::Ptr& a, const MWWorld::Ptr& b,
            float minimumTime = std::numeric_limits<float>::infinity());
        void excludeWeaponFromRagdoll(const MWWorld::Ptr& weapon, const MWWorld::Ptr& victim);
        bool isDynamicObject(const MWWorld::ConstPtr& ptr) const;
        std::optional<osg::Matrixd> getObjectTransform(const MWWorld::ConstPtr& ptr) const;
        MWWorld::Ptr findObjectByBodyId(JPH::BodyID id) const;
        WallPinProbeResult probeWallPinSurface(const osg::Vec3f& hitPos, const osg::Vec3f& flightDir,
            float maxRange, const std::vector<MWWorld::ConstPtr>& ignore) const;
        bool canPinVictim(const MWWorld::Ptr& ptr) const;
        bool promoteRagdollToCorpse(const MWWorld::Ptr& ptr);
        bool chooseRagdollWallPinPart(const MWWorld::Ptr& victim, const osg::Vec3f& hitPos, bool headHit,
            std::size_t& outPart, float& outClearance) const;
        osg::Vec3f getRagdollPartCenter(const MWWorld::Ptr& victim, std::size_t part, osg::Vec3f* rendered = nullptr) const;
        bool startRagdollWallPinCarry(const MWWorld::Ptr& victim, std::size_t part, const osg::Vec3f& wallPos,
            const osg::Vec3f& wallNormal, const osg::Vec3f& pinDir, float carrySpeed, float maxTime,
            float partClearance);
        WallPinCarryStatus pollRagdollWallPinCarry(const MWWorld::Ptr& victim,
            osg::Vec3f& outWallPos, osg::Vec3f& outWallNormal, JPH::BodyID& outSurfaceId) const;
        void cancelRagdollWallPinCarry(const MWWorld::Ptr& victim);
        bool lockRagdollWallPin(const MWWorld::Ptr& victim, std::size_t part, const osg::Vec3f& pinWorldPos,
            const osg::Vec3f& pinDir, const osg::Vec3f& wallNormal, bool freshImpact);
        bool updateRagdollWallPinAnchor(const MWWorld::Ptr& victim, const osg::Vec3f& newPinWorldPos,
            const osg::Vec3f& newPinDir, const osg::Vec3f& newWallNormal);
        bool releaseRagdollWallPin(const MWWorld::Ptr& victim, bool wakeAndNudge = true);
        bool isRagdollWallPinned(const MWWorld::Ptr& victim) const;
        std::pair<osg::Vec3f, osg::Quat> getHeldBodyPose() const;
        void clearHeldObject();
        bool hasHeldObject() const;
        MWWorld::Ptr getHeldObject() const;
        MWWorld::Ptr takeAdrenalineThrowTarget(const MWWorld::Ptr& player, float lead);
        std::vector<ThrownObjectHit> takeThrownObjectHits();
        std::vector<DynamicObjectImpact> takeDynamicImpacts();
        ThrownObjectHitResult applyNpcThrownHit(const ThrownObjectHit& hit);
        void updateRotation(const MWWorld::Ptr& ptr, osg::Quat rotate);
        void updatePosition(const MWWorld::Ptr& ptr);

        void addHeightField(const JPH::Shape& shape, int x, int y, int size,
            std::shared_ptr<const ESMTerrain::LandObject> holdObject = {});

        void removeHeightField(int x, int y);

        const HeightField* getHeightField(int x, int y) const;

        bool toggleCollisionMode();

        /// Determine new position based on all queued movements, then clear the list.
        bool willStepSimulation(float dt) const { return mTimeAccum + dt >= mPhysicsDt; }
        bool willStepDynamics(float dt) const;
        void stepSimulation(float dt, bool skipSimulation, Misc::FrameClock::time_point statsEpoch,
            unsigned int frameNumber, Misc::FrameStats& stats);

        /// Apply new positions to actors
        void moveActors();
        osg::Vec3f applyObjectImpulse(const MWWorld::Ptr& ptr, const osg::Vec3f& impulse, float mass,
            const std::optional<osg::Vec3f>& contactOrigin = std::nullopt,
            const MWWorld::Ptr& attacker = MWWorld::Ptr());
        float getDynamicMass(const MWWorld::ConstPtr& ptr) const;
        osg::Vec3f getPropPointVelocity(const MWWorld::ConstPtr& ptr, const osg::Vec3f& point) const;
        static float looseItemMass(const MWWorld::Ptr& ptr);
        // Keep the ticket alive until the item is inserted or the transfer is abandoned.
        std::shared_ptr<PendingEquipmentHull> prepareReleasedEquipment(
            const std::shared_ptr<const ESM::ReleasedEquipmentState>& snapshot, float scale);
        void addReleasedEquipment(const MWWorld::Ptr& ptr);
        void initializeReleasedEquipment(const MWWorld::Ptr& item, const MWWorld::Ptr& actor,
            const osg::Vec3f& linear, const osg::Vec3f& angular);
        bool getRagdollEquipmentFrame(const MWWorld::Ptr& actor, bool left,
            osg::Matrixf& frame, osg::Vec3f& linear, osg::Vec3f& angular) const;
        std::pair<osg::Vec3f, osg::Vec3f> getReleasedEquipmentVelocity(const MWWorld::Ptr& item) const;
        std::vector<osg::Vec3f> getReleasedEquipmentState(const MWWorld::Ptr& item) const;
        void moveDynamicObjects();
        enum class RagdollSpawn { Death, SavedPose, LegacyPose, MissingPose, RejectedPose, Separated };
        bool captureSeparatedPose(
            const MWWorld::Ptr& owner, MWWorld::SeparatedCorpse& record, std::string headCut) const;
        bool restoreSeparatedPose(const MWWorld::Ptr& owner, const MWWorld::SeparatedCorpse& record);
        void setResidentFragments(const MWWorld::Ptr& owner, bool showOwner, unsigned absent,
            const MWWorld::SeparatedCorpse& record, bool rebuilding);
        void forEachResidentFragment(
            const std::function<void(const MWWorld::Ptr&, unsigned, const osg::Vec3f&)>& visit) const;
        bool hasResidentFragment(const MWWorld::Ptr& owner, unsigned fragment) const;
        void createNpcRagdoll(const MWWorld::Ptr& ptr,
            const std::map<std::string, osg::Matrixf, std::less<>>& bones, const osg::Vec3f& kick,
            const std::optional<osg::Vec3f>& contact = std::nullopt, RagdollSpawn spawn = RagdollSpawn::Death,
            bool fitSavedPose = false);
        bool applyNpcRagdollKick(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity, const osg::Vec3f& point);
        void stopNpcRagdoll(const MWWorld::Ptr& ptr);
        bool detachNpcRagdollHead(const MWWorld::Ptr& ptr, const osg::Vec3f& cutVelocity,
            const osg::Vec3f& headAngularImpulse, bool corpseCut = false, bool restoreLegacy = false);
        bool detachNpcRagdollTorso(const MWWorld::Ptr& ptr, const osg::Vec3f& cutVelocity,
            const osg::Vec3f& upperSeparation, const std::string& savedPose = {}, bool corpseCut = false);
        std::string getNpcRagdollPoseData(const MWWorld::Ptr& ptr) const;
        std::string getNpcBisectionPoseData(const MWWorld::Ptr& ptr) const;
        bool detachNpcRagdollLimbs(const MWWorld::Ptr& ptr, unsigned mask,
            const osg::Vec3f& cutVelocity, const std::string& savedPose, std::string_view bonePose);
        std::pair<std::string, std::string> getNpcCutPoses(const MWWorld::Ptr& ptr) const;
        bool restoreNpcCutPose(const MWWorld::Ptr& ptr, std::string_view pose);
        std::pair<std::string, std::string> getNpcLimbSeveringPoseData(const MWWorld::Ptr& ptr) const;
        MWWorld::RagdollStatus getNpcRagdollStatus(const MWWorld::Ptr& ptr) const;
        float getMinDetachedFragmentDistance(const MWWorld::Ptr& ptr, const osg::Vec3f& from) const;
        MWWorld::DetachedFragmentValues getDetachedFragmentDistances(
            const MWWorld::Ptr& ptr, const osg::Vec3f& from) const;
        void appendSeveredHandBounds(
            const osg::BoundingBoxf& queryBox, std::vector<osg::BoundingBoxf>& out) const;
        void moveNpcRagdolls(float duration);
        // Called after OSG has evaluated this frame's animation controllers.
        void sampleNpcRagdollAnimation(float duration);
        bool throwPlayer(const MWWorld::Ptr& attacker, const osg::Vec3f& velocity);
        bool applyNpcKick(const MWWorld::Ptr& ptr, const osg::Vec3f& kick, const MWWorld::Ptr& attacker, bool continuing = false,
            bool knockDown = false, bool slideTrip = false,
            const std::optional<osg::Vec3f>& impactPoint = std::nullopt);
        bool applyNpcSuperKick(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity,
            const MWWorld::Ptr& attacker, std::uint64_t kickId,
            const std::optional<osg::Vec3f>& impactPoint = std::nullopt);
        bool applyNpcMeleeLedgePush(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity,
            const MWWorld::Ptr& attacker);
        int getNpcKickHazardBehind(const MWWorld::Ptr& ptr, const osg::Vec3f& direction) const;
        std::map<std::string, double> getNpcSuperKickState(const MWWorld::Ptr& ptr) const;
        std::vector<osg::Vec3f> getNpcRagdollDynamics(const MWWorld::Ptr& ptr) const;
        bool hasRagdoll(const MWWorld::Ptr& ptr) const { return mRagdolls.contains(ptr.mRef); }
        bool isNpcGroundedRagdoll(const MWWorld::Ptr& ptr) const;
        MWWorld::RagdollState getNpcRagdollState(const MWWorld::Ptr& ptr) const;
        std::map<std::string, double> getNpcRagdollEnhancementState(const MWWorld::Ptr& ptr) const;
        bool applyNpcRagdollImpact(const MWWorld::Ptr& ptr, std::size_t part, const osg::Vec3f& point,
            const osg::Vec3f& impulse, std::uint64_t id);
        bool applyNpcRagdollGroundFinisherImpulse(const MWWorld::Ptr& ptr, const osg::Vec3f& point,
            float strength, bool pullOut);
        bool applyMeleeRagdollHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& weapon, int attackType,
            float attackStrength, bool charged, bool weak, bool slashRight,
            const osg::Vec3f& origin, const osg::Vec3f& forward, float reach);
        bool applySingleMeleeRagdollHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& weapon,
            const MWWorld::Ptr& target, const osg::Vec3f& contactPoint, const osg::Vec3f& contactNormal,
            const osg::Vec3f& forward, int attackType, float attackStrength, bool charged, bool weak, bool slashRight,
            int contactPart = -1, const MWMechanics::MeleeSweepHitInfo* sweepInfo = nullptr,
            std::optional<std::size_t> knownPart = std::nullopt);
        bool applyProjectileRagdollHit(const MWWorld::Ptr& target, const osg::Vec3f& hitPosition,
            const osg::Vec3f& velocity, const MWWorld::Ptr& projectile);
        // Kicks the nearest reachable ragdoll part (body or severed head). Returns the corpse,
        // or an empty Ptr; headHit reports a severed head.
        MWWorld::Ptr kickNpcRagdoll(const osg::Vec3f& origin, const osg::Vec3f& forward, float reach,
            float minimumDot, const osg::Vec3f& velocity, bool& headHit, osg::Vec3f& hitPoint, std::size_t& hitPart);
        float sweepKickItem(const MWWorld::Ptr& item, const osg::Vec3f& from, const osg::Vec3f& to, float radius,
            osg::Vec3f& point) const;
        float sweepKickRagdoll(const osg::Vec3f& hip, const osg::Vec3f& from, const osg::Vec3f& to, float radius,
            MWWorld::Ptr& outCorpse, std::size_t& outPart, osg::Vec3f& outPoint, bool& outHeadHit) const;
        bool applyNpcRagdollKickPart(const MWWorld::Ptr& ptr, std::size_t part,
            const osg::Vec3f& velocity, const osg::Vec3f& point);
        void debugDraw();

        std::vector<MWWorld::Ptr> getCollisions(const MWWorld::ConstPtr& ptr, int collisionGroup,
            int collisionMask) const; ///< get handles this object collides with
        std::vector<ContactPoint> getCollisionsPoints(
            const MWWorld::ConstPtr& ptr, int collisionGroup, int collisionMask) const;
        osg::Vec3f traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, float maxHeight);

        /// @param ignore Optional, a list of Ptr to ignore in the list of results. targets are actors to filter for,
        /// ignoring all other actors.
        RayCastingResult castRay(const osg::Vec3f& from, const osg::Vec3f& to,
            const std::vector<MWWorld::ConstPtr>& ignore = {}, const std::vector<MWWorld::Ptr>& targets = {},
            int mask = CollisionMask_Default, int group = 0xff) const override;
        using RayCastingInterface::castRay;
        std::span<ActorCandidate> queryActorBounds(const osg::Vec3f& min, const osg::Vec3f& max,
            std::span<ActorCandidate> storage, bool& truncated) const override;
        /// Fast BVH raycast against non-held ragdoll bodies (used by Focus picking).
        RayCastingResult castRagdollRay(const osg::Vec3f& from, const osg::Vec3f& to, bool ignorePlayer,
            std::span<const MWWorld::Ptr> ignoreList = {}, unsigned int requiredNodeMask = ~0u,
            bool requirePickOnlyHidden = false) const;

        RayCastingResult castSphere(const osg::Vec3f& from, const osg::Vec3f& to, float radius,
            int mask = CollisionMask_Default, int group = 0xff,
            std::span<const MWWorld::ConstPtr> ignore = {}) const override;
        RayCastingResult castEllipsoid(const osg::Vec3f& from, const osg::Vec3f& to, const osg::Vec3f& axis,
            float radial, float axial, int mask, int group, std::span<const MWWorld::ConstPtr> ignore) const override;

        /// Cast a sphere and return the earliest hit that is not a walkable floor/terrain surface,
        /// so low kicks grazing the floor never occlude crates, props, or walls behind the graze.
        RayCastingResult castSphereIgnoringFloor(const osg::Vec3f& from, const osg::Vec3f& to, float radius,
            int mask = CollisionMask_Default, int group = 0xff,
            std::span<const MWWorld::ConstPtr> ignore = {}) const;
        // Something below the shoulders right behind a kicked actor that it trips over.
        bool tripObstacleBehind(
            const osg::Vec3f& position, const osg::Vec3f& direction, const osg::Vec3f& half, float units) const;

        /// Sweep the actual movement hull between two foot positions.
        bool isActorPathClear(const MWWorld::Ptr& actor, const osg::Vec3f& from,
            const osg::Vec3f& to) const override;

        std::optional<osg::Vec3f> findActorLanding(const MWWorld::Ptr& actor,
            const osg::Vec3f& origin, const osg::Vec3f& candidate) const override;

        /// Return true if actor1 can see actor2.
        bool getLineOfSight(const MWWorld::ConstPtr& actor1, const MWWorld::ConstPtr& actor2) const override;

        bool isOnGround(const MWWorld::Ptr& actor);

        bool canMoveToWaterSurface(const MWWorld::ConstPtr& actor, const float waterlevel);

        /// Get physical half extents (scaled) of the given actor.
        osg::Vec3f getHalfExtents(const MWWorld::ConstPtr& actor) const;

        /// Get physical half extents (not scaled) of the given actor.
        osg::Vec3f getOriginalHalfExtents(const MWWorld::ConstPtr& actor) const;

        /// @see MWPhysics::Actor::getRenderingHalfExtents
        osg::Vec3f getRenderingHalfExtents(const MWWorld::ConstPtr& actor) const;

        /// Get the position of the collision shape for the actor. Use together with getHalfExtents() to get the
        /// collision bounds in world space.
        /// @note The collision shape's origin is in its center, so the position returned can be described as center of
        /// the actor collision box in world space.
        osg::Vec3f getCollisionObjectPosition(const MWWorld::ConstPtr& actor) const;

        /// Get the configured duration of a single physics step in seconds.
        float getPhysicsDt() const { return mPhysicsDt; }

        /// Get bounding box in world space of the given object.
        osg::BoundingBox getBoundingBox(const MWWorld::ConstPtr& object) const;

        /// Queues velocity movement for a Ptr. If a Ptr is already queued, its velocity will
        /// be overwritten. Valid until the next call to stepSimulation
        void queueObjectMovement(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity);

        /// Clear the queued movements list without applying.
        void clearQueuedMovement();

        /// Return true if \a actor has been standing on \a object in this frame
        /// This will trigger whenever the object is directly below the actor.
        /// It doesn't matter if the actor is stationary or moving.
        bool isActorStandingOn(const MWWorld::Ptr& actor, const MWWorld::ConstPtr& object) const;

        /// Get the handle of all actors standing on \a object in this frame.
        void getActorsStandingOn(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const;

        /// Return true if an object of the given type has collided with this object
        bool isObjectCollidingWith(const MWWorld::ConstPtr& object, ScriptedCollisionType type) const;

        /// Get the handle of all actors colliding with \a object in this frame.
        void getActorsCollidingWith(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const;

        bool toggleDebugRendering();

        /// Mark the given object as a 'non-solid' object. A non-solid object means that
        /// \a isOnSolidGround will return false for actors standing on that object.
        void markAsNonSolid(const MWWorld::ConstPtr& ptr);

        bool isOnSolidGround(const MWWorld::Ptr& actor) const;

        void updateAnimatedCollisionShape(const MWWorld::Ptr& object);

        template <class Function>
        void forEachAnimatedObject(Function&& function) const
        {
            std::for_each(mAnimatedObjects.begin(), mAnimatedObjects.end(), function);
        }

        bool isAreaOccupiedByOtherActor(
            const MWWorld::LiveCellRefBase* actor, const osg::Vec3f& position, float radius) const;

        void reportStats(unsigned int frameNumber, Misc::FrameStats& stats) const;
        void reportCollision(const osg::Vec3f& position, const osg::Vec3f& normal);
        PhysicsTelemetry getPhysicsTelemetry() const;
        std::vector<ActiveBodyDiagnostic> getActivePhysicsBodies(std::size_t maxCount = 256) const;
        PhysicsTelemetry& frameTelemetry();

        float mPhysicsDt;

    private:
        void updateWater();
        bool applyNpcKickImpl(const MWWorld::Ptr& ptr, const osg::Vec3f& kick, const MWWorld::Ptr& attacker,
            bool continuing, bool knockDown, bool superKick, bool slideTrip = false,
            std::string_view reactionOverride = {}, const osg::Vec3f* impactPointOverride = nullptr,
            bool ledgeOnly = false, bool playerThrow = false);
        void refreshSuperKickActors();
        void processSuperKickContacts();
        void processFallingHits();
        osg::Vec3f findSafeRecoveryPosition(Actor* actor, const osg::Vec3f& com, float bottomZ,
            const std::optional<osg::Vec3f>& fallbackOrigin, const std::optional<float>& targetYaw,
            bool proneRoll, bool& outOnGround);

        void prepareSimulation(bool willSimulate, std::vector<Simulation>& simulations);

        std::unique_ptr<PhysicsTaskScheduler> mTaskScheduler;
        std::unique_ptr<ProjectileMedium> mProjectileMedium;

        std::unique_ptr<Resource::PhysicsShapeManager> mShapeManager;
        Resource::ResourceSystem* mResourceSystem;

        using ObjectMap = std::unordered_map<const MWWorld::LiveCellRefBase*, std::shared_ptr<Object>>;
        struct PushRagdoll { float age=0.f, settled=0.f, peakZ=0.f, previousZ=0.f, downSpeed=0.f, unsupported=0.f;
            bool landed=false, supported=false, knockDown=false, hasSafeOrigin=false, exhaustOnLanding=false;
            osg::Vec3f safeOrigin; MWWorld::Ptr attacker; };
        std::unordered_map<const MWWorld::LiveCellRefBase*, PushRagdoll> mPushRagdolls;
        struct SuperKickSource
        {
            MWWorld::Ptr attacker;
            std::uint64_t kickId = 0;
            unsigned knockdowns = 0, rejectedContacts = 0;
        };
        std::unordered_map<const MWWorld::LiveCellRefBase*, SuperKickSource> mSuperKickSources;
        std::unordered_map<const MWWorld::LiveCellRefBase*, std::uint64_t> mSuperKickVictims;
        // Accepted nonces remain consumed when a source recovers or is removed;
        // replaying the queued action must never create another powered launch.
        std::unordered_set<std::uint64_t> mSuperKickIds;
        std::deque<std::uint64_t> mSuperKickIdOrder;
        struct KickWatch { MWWorld::Ptr actor, attacker; osg::Vec3f direction; float age=0.f; float lift=0.f; };
        std::unordered_map<const MWWorld::LiveCellRefBase*, KickWatch> mKickWatches;
        std::unordered_map<const MWWorld::LiveCellRefBase*, float> mDynamicImpactCooldowns;
        ObjectMap mObjects;
        void initScenery(Object& object);
        std::map<std::string, std::shared_ptr<const SceneryShape>, std::less<>> mSceneryShapes;
        std::unordered_set<const MWWorld::LiveCellRefBase*> mStaticSceneryRefs;
        void updateFootContacts();
        std::unordered_map<const MWWorld::LiveCellRefBase*, std::unique_ptr<Ragdoll>> mRagdolls;

        std::unordered_map<const MWWorld::LiveCellRefBase*, std::unique_ptr<WalkingFeet>> mWalkingFeet;
        unsigned mPassiveSampleSlot = 0;
        std::unordered_map<const MWWorld::LiveCellRefBase*, RagdollAnimationSample> mRagdollAnimation;

        std::map<Object*, bool> mAnimatedObjects; // stores pointers to elements in mObjects

        ActorMap mActors;

        using ProjectileMap = std::map<int, std::shared_ptr<Projectile>>;
        ProjectileMap mProjectiles;
        std::shared_ptr<const std::vector<ProjectileShield>> mProjectileShields;

        using HeightFieldMap = std::map<std::pair<int, int>, std::unique_ptr<HeightField>>;
        HeightFieldMap mHeightFields;

        bool mDebugDrawEnabled;

        float mTimeAccum;

        unsigned int mProjectileId;

        float mWaterHeight;
        bool mWaterEnabled;

        std::unique_ptr<MWWater> mWater;
        std::unique_ptr<MWRender::JoltDebugDrawer> mDebugDrawer;

        std::vector<Simulation> mSimulations;
        std::vector<std::weak_ptr<Actor>> mSeveredHandOwners;
        std::vector<std::pair<MWWorld::Ptr, osg::Vec3f>> mActorsPositions;
        MWWorld::Ptr mHeldObject;
        unsigned mHeldFragment = 0;
        float mHeldMass = 0.f;
        HeldObjectGrip mHeldGrip;
        enum class PickupBody { Missing, Static, Dynamic };
        PickupBody mHeldPickupBody = PickupBody::Missing;
        osg::Matrixf mHeldPickupTransform;
        osg::Vec3f mHeldPickupLinearVel, mHeldPickupAngularVel;
        float mHeldPickupCoastDist = 0.f;
        bool mHeldPickupContacted = false;
        osg::Vec3f mHeldLastCenter, mHeldVelocity;
        bool mHeldPoseReady = false;

        void resetHeldTracking();
        std::string chooseThrownReaction(const MWWorld::Ptr& ptr, const MWWorld::Ptr& attacker,
            const osg::Vec3f& hitPos, const osg::Vec3f& direction, float mass) const;

        PhysicsSystem(const PhysicsSystem&);
        PhysicsSystem& operator=(const PhysicsSystem&);
    };
}

#endif
