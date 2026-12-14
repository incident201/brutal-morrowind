#include "mtphysics.hpp"
#include "bodypush.hpp"
#include "dynamics.hpp"
#include "joltfilters.hpp"
#include "joltlisteners.hpp"

#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <thread>

#include "components/debug/debuglog.hpp"
#include "components/misc/convert.hpp"
#include <components/physicshelpers/runtime.hpp>
#include <components/settings/values.hpp>

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/npcstats.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/surfacematerial.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/world.hpp"

#include "actor.hpp"
#include "movementsolver.hpp"
#include "peacefulpass.hpp"
#include "playerkinetics.hpp"
#include "object.hpp"
#include "physicssystem.hpp"
#include "projectile.hpp"

namespace
{
    bool isUnderWater(const MWPhysics::ActorFrameData& actorData)
    {
        return actorData.mPosition.z() < actorData.mSwimLevel;
    }

    osg::Vec3f interpolateMovements(const MWPhysics::PtrHolder& ptr, float timeAccum, float physicsDt)
    {
        const float interpolationFactor = std::clamp(timeAccum / physicsDt, 0.0f, 1.0f);
        return ptr.getPosition() * interpolationFactor + ptr.getPreviousPosition() * (1.f - interpolationFactor);
    }

    using LockedActorSimulation
        = std::pair<std::shared_ptr<MWPhysics::Actor>, std::reference_wrapper<MWPhysics::ActorFrameData>>;
    using LockedProjectileSimulation
        = std::pair<std::shared_ptr<MWPhysics::Projectile>, std::reference_wrapper<MWPhysics::ProjectileFrameData>>;

    namespace Visitors
    {
        template <class Impl>
        struct WithLockedPtr
        {
            const Impl& mImpl;

            template <class Ptr, class FrameData>
            void operator()(MWPhysics::SimulationImpl<Ptr, FrameData>& sim) const
            {
                if (auto pair = sim.lock())
                    mImpl(*pair);
            }
        };

        struct InitPosition
        {
            JPH::PhysicsSystem* mCollisionWorld;
            const bool mAdvanceSimulation;
            void operator()(MWPhysics::ActorSimulation& sim) const
            {
                auto locked = sim.lock();
                if (!locked.has_value())
                    return;
                auto& [actor, frameDataRef] = *locked;
                auto& frameData = frameDataRef.get();
                frameData.mPosition = actor->applyOffsetChange();
                if (frameData.mIsPlayer)
                {
                    // prepareSimulation snapshots requests before the previous
                    // batch joins. Shape changes belong here, after Sync and
                    // while prepareWork holds the simulation mutex on main.
                    auto& stats = actor->getPtr().getClass().getCreatureStats(actor->getPtr());
                    stats.mBrutalSlideBlocked = actor->updateSlideCollision(frameData.mBrutalSlideLow, mCollisionWorld);
                    frameData.mHalfExtentsZ = actor->getHalfExtents().z();
                }
                if (frameData.mWaterCollision && frameData.mPosition.z() < frameData.mWaterlevel
                    && actor->canMoveToWaterSurface(frameData.mWaterlevel, mCollisionWorld))
                {
                    const auto offset = osg::Vec3f(0, 0, frameData.mWaterlevel - frameData.mPosition.z());
                    MWBase::Environment::get().getWorld()->moveObjectBy(actor->getPtr(), offset, false);
                    frameData.mPosition = actor->applyOffsetChange();
                }
                actor->updateCollisionObjectPosition();
                frameData.mOldHeight = frameData.mPosition.z();
                const auto rotation = actor->getPtr().getRefData().getPosition().asRotationVec3();
                frameData.mRotation = osg::Vec2f(rotation.x(), rotation.z());
                frameData.mInertia = actor->getInertialForce();
                frameData.mExternalVelocity = actor->getExternalVelocity();
                frameData.mLocomotionVelocity = actor->getLocomotionVelocity();
                // Never consume an increment during a render frame with no physics
                // step: Sync deliberately does not publish results for such frames.
                if (mAdvanceSimulation)
                {
                    bool clear = false;
                    const osg::Vec3f delta = actor->consumeExternalVelocity(clear);
                    if (clear)
                    {
                        frameData.mExternalVelocity = osg::Vec3f();
                        frameData.mLocomotionVelocity = osg::Vec3f();
                    }
                    if (actor->updateSlidingState(frameData.mBrutalSliding && !clear)
                        && frameData.mIsOnGround && !frameData.mIsOnSlope && !frameData.mInert
                        && !frameData.mFlying && !isUnderWater(frameData))
                    {
                        auto& moving = frameData.mLocomotionVelocity;
                        float speed = std::hypot(moving.x(), moving.y());
                        if (speed <= 0.f)
                        {
                            // In Morrowind movement mode (kinetic player movement off),
                            // mLocomotionVelocity is cleared while running. Seed the slide
                            // from the horizontal world velocity of the run-up step.
                            const osg::Vec3f& simVel = actor->getSimulationVelocity();
                            const float simSpeed = std::hypot(simVel.x(), simVel.y());
                            if (simSpeed > 0.f)
                            {
                                moving.x() = simVel.x();
                                moving.y() = simVel.y();
                                speed = simSpeed;
                            }
                        }
                        const float mult = frameData.mIsPlayer
                            ? actor->getPtr().getClass().getCreatureStats(actor->getPtr()).mBrutalSlideEntryMultiplier
                            : MWPhysics::PlayerKinetics::SlideEntrySpeedMultiplier;
                        const float maxEntrySpeed = Settings::game().mKineticPlayerMovement
                            ? MWPhysics::PlayerKinetics::SprintSpeed * mult
                            : std::min(std::max(MWPhysics::PlayerKinetics::SprintSpeed, speed) * mult, 1200.f);
                        const float target = std::min(speed * mult, maxEntrySpeed);
                        if (speed > 0.f && (mult < 1.f || target > speed))
                        {
                            moving.x() *= target / speed;
                            moving.y() *= target / speed;
                        }
                    }
                    if (frameData.mIsPlayer)
                    {
                        auto& stats = actor->getPtr().getClass().getCreatureStats(actor->getPtr());
                        if (stats.mBrutalSlideBrakeScale < 1.f)
                        {
                            const float scale = std::clamp(std::exchange(stats.mBrutalSlideBrakeScale, 1.f), 0.f, 1.f);
                            frameData.mLocomotionVelocity.x() *= scale;
                            frameData.mLocomotionVelocity.y() *= scale;
                        }
                    }
                    frameData.mSlideActorContactTime = actor->getSlideActorContactTime();
                    frameData.mExternalVelocity += delta;
                    const float speed = frameData.mExternalVelocity.length();
                    if (speed > 2000.f)
                        frameData.mExternalVelocity *= 2000.f / speed;
                    if (frameData.mIsPlayer)
                    {
                        auto& stats = actor->getPtr().getClass().getCreatureStats(actor->getPtr());
                        if (stats.mBrutalRushJumpSpeedCap >= 0.f)
                        {
                            const float cap = std::exchange(stats.mBrutalRushJumpSpeedCap, -1.f);
                            if (frameData.mKineticMovement)
                            {
                                // Absorb any pending same-tick rush impulse before clamping so it
                                // cannot survive un-decayed into the jump.
                                frameData.mLocomotionVelocity.x() += frameData.mExternalVelocity.x();
                                frameData.mLocomotionVelocity.y() += frameData.mExternalVelocity.y();
                                frameData.mExternalVelocity.x() = 0.f;
                                frameData.mExternalVelocity.y() = 0.f;
                                const float hspeed
                                    = std::hypot(frameData.mLocomotionVelocity.x(), frameData.mLocomotionVelocity.y());
                                if (hspeed > cap && hspeed > 0.f)
                                {
                                    const float scale = cap / hspeed;
                                    frameData.mLocomotionVelocity.x() *= scale;
                                    frameData.mLocomotionVelocity.y() *= scale;
                                }
                            }
                            else
                            {
                                const float hspeed
                                    = std::hypot(frameData.mExternalVelocity.x(), frameData.mExternalVelocity.y());
                                if (hspeed > cap && hspeed > 0.f)
                                {
                                    const float scale = cap / hspeed;
                                    frameData.mExternalVelocity.x() *= scale;
                                    frameData.mExternalVelocity.y() *= scale;
                                }
                            }
                        }
                    }
                    if (!frameData.mFlying && !isUnderWater(frameData))
                    {
                        // Let vanilla gravity, landing and fall damage own the
                        // vertical component. Horizontal motion remains independent
                        // of movement controls, jumping and animation root motion.
                        frameData.mInertia.z() += frameData.mExternalVelocity.z();
                        if (frameData.mExternalVelocity.z() != 0.f)
                            frameData.mIsOnGround = false;
                        frameData.mExternalVelocity.z() = 0.f;
                    }
                }
                frameData.mStuckFrames = actor->getStuckFrames();
                frameData.mLastStuckPosition = actor->getLastStuckPosition();
                actor->setCanReceiveSlideKnockdown(!frameData.mIsPlayer
                    && !frameData.mInert && !frameData.mFlying && !isUnderWater(frameData)
                    && !frameData.mSkipCollisionDetection && !actor->isRagdoll()
                    && frameData.mInertia.z() <= 0.f && frameData.mMovement.z() <= 0.f
                    && actor->getOnGround() && !actor->getOnSlope() && frameData.mIsOnGround);
                {
                    const auto ptr = actor->getPtr();
                    const auto& cls = ptr.getClass();
                    bool peacefulEligible = cls.isNpc() && !frameData.mInert && !frameData.mSkipCollisionDetection
                        && !actor->isRagdoll() && !frameData.mBrutalSliding && !frameData.mBrutalSlideLow;
                    if (peacefulEligible)
                    {
                        const auto& stats = cls.getCreatureStats(ptr);
                        const auto& npcStats = cls.getNpcStats(ptr);
                        const auto& seq = stats.getAiSequence();
                        peacefulEligible = !npcStats.isWerewolf() && !stats.isDead() && !stats.getKnockedDown()
                            && !stats.mBrutalClinchActive && !seq.isInCombat()
                            && !seq.hasPackage(MWMechanics::AiPackageTypeId::Pursue);
                        if (peacefulEligible && !frameData.mIsPlayer)
                            peacefulEligible = stats.getDrawState() != MWMechanics::DrawState::Weapon
                                && stats.getDrawState() != MWMechanics::DrawState::Spell;
                    }
                    actor->setPeacefulPassRadius(
                        peacefulEligible ? MWPhysics::computePeacefulPassRadius(actor->getHalfExtents()) : 0.f);
                }
            }
            void operator()(MWPhysics::ProjectileSimulation& /*sim*/) const {}
        };

        struct PreStep
        {
            JPH::PhysicsSystem* mCollisionWorld;
            void operator()(const LockedActorSimulation& sim) const
            {
                MWPhysics::MovementSolver::unstuck(sim.second, mCollisionWorld);
            }
            void operator()(const LockedProjectileSimulation& /*sim*/) const {}
        };

        struct UpdatePosition
        {
            MWPhysics::BodyPushes& mPushes;
            std::optional<LockedActorSimulation>& mSlidingPlayer;
            void operator()(const LockedActorSimulation& sim) const
            {
                auto& frameData = sim.second.get();
                const auto& push = frameData.mBodyPush;
                if (push.body)
                    mPushes.add(push.body->GetID(), Misc::Convert::toJolt<JPH::RVec3>(push.point),
                        Misc::Convert::toJolt<JPH::Vec3>(push.direction), push.speed, frameData.mHalfExtentsZ,
                        push.slideStep);
                if (push.slideStep > 0.f)
                {
                    // Only the player uses kinetic movement. Commit once,
                    // after Jolt, so interpolation sees both ends of the step.
                    mSlidingPlayer = sim;
                    return;
                }
                commit(sim);
            }
            static void commit(const LockedActorSimulation& sim)
            {
                auto& [actor, frameDataRef] = sim;
                auto& frameData = frameDataRef.get();
                if (actor->setPosition(frameData.mPosition))
                {
                    frameData.mPosition = actor->getPosition(); // account for potential position change made by script
                    actor->updateCollisionObjectPosition();
                }
            }
            void operator()(const LockedProjectileSimulation& sim) const
            {
                auto& [proj, frameDataRef] = sim;
                auto& frameData = frameDataRef.get();
                proj->setPosition(frameData.mPosition);
                proj->updateCollisionObjectPosition();
            }
        };

        struct Move
        {
            const float mPhysicsDt;
            const JPH::PhysicsSystem* mCollisionWorld;
            const MWPhysics::WorldFrameData& mWorldFrameData;
            void operator()(const LockedActorSimulation& sim) const
            {
                MWPhysics::MovementSolver::move(sim.second, mPhysicsDt, mCollisionWorld, mWorldFrameData);
            }
            void operator()(const LockedProjectileSimulation& sim) const
            {
                if (sim.first->isActive())
                    MWPhysics::MovementSolver::move(sim.second, mPhysicsDt, mCollisionWorld);
            }
        };

        struct Sync
        {
            const bool mAdvanceSimulation;
            const float mTimeAccum;
            const float mPhysicsDt;
            const MWPhysics::PhysicsTaskScheduler* scheduler;
            void operator()(MWPhysics::ActorSimulation& sim) const
            {
                auto locked = sim.lock();
                if (!locked.has_value())
                    return;
                auto& [actor, frameDataRef] = *locked;
                auto& frameData = frameDataRef.get();
                auto ptr = actor->getPtr();

                MWMechanics::CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);
                const float heightDiff = frameData.mPosition.z() - frameData.mOldHeight;
                const bool isStillOnGround = (mAdvanceSimulation && frameData.mWasOnGround && frameData.mIsOnGround);

                if (isStillOnGround || frameData.mFlying || isUnderWater(frameData) || frameData.mSlowFall < 1)
                    stats.land(ptr == MWMechanics::getPlayer() && (frameData.mFlying || isUnderWater(frameData)));
                else if (heightDiff < 0)
                    stats.addToFallHeight(-heightDiff);

                const bool positionAccepted
                    = actor->setSimulationPosition(::interpolateMovements(*actor, mTimeAccum, mPhysicsDt));
                if (!positionAccepted)
                    actor->setCanReceiveSlideKnockdown(false);
                actor->setLastStuckPosition(frameData.mLastStuckPosition);
                actor->setStuckFrames(frameData.mStuckFrames);
                if (mAdvanceSimulation)
                {
                    MWWorld::Ptr standingOn;
                    if (frameData.mStandingOn != nullptr)
                    {
                        auto* const ptrHolder
                            = static_cast<MWPhysics::PtrHolder*>(scheduler->getUserPointer(frameData.mStandingOn));
                        if (ptrHolder != nullptr)
                            standingOn = ptrHolder->getPtr();
                    }
                    actor->setStandingOnPtr(standingOn);
                    // the "on ground" state of an actor might have been updated by a traceDown, don't overwrite the
                    // change
                    if (actor->getOnGround() == frameData.mWasOnGround)
                        actor->setOnGround(frameData.mIsOnGround);
                    actor->setOnSlope(frameData.mIsOnSlope);
                    actor->setWalkingOnWater(frameData.mWalkingOnWater);
                    actor->setInertialForce(frameData.mInertia);
                    actor->setExternalVelocity(frameData.mExternalVelocity);
                    actor->setLocomotionVelocity(frameData.mLocomotionVelocity);
                    actor->setSlideActorContactTime(positionAccepted ? frameData.mSlideActorContactTime : 0.f);
                    if (frameData.mIsPlayer)
                    {
                        // Publish only after workers finish, with the same accepted
                        // position as the support/travel result. A cancelled slide
                        // or pre-teleport snapshot must not revive continuation.
                        const bool sliding = positionAccepted && stats.mBrutalSliding && frameData.mBrutalSliding;
                        const bool lowSupport = positionAccepted && (stats.mBrutalSliding || stats.mBrutalSlideLow)
                            && (frameData.mBrutalSliding || frameData.mBrutalSlideLow);
                        stats.mBrutalSlideDownhill = sliding && frameData.mBrutalSlideDownhill;
                        stats.mBrutalSlideGroundNormal = lowSupport ? frameData.mBrutalSlideGroundNormal : osg::Vec3f();
                        stats.mBrutalSlideGroundPoint = lowSupport ? frameData.mBrutalSlideGroundPoint : osg::Vec3f();
                        stats.mActorPushTarget = {};
                        stats.mActorPushDir = {};
                        stats.mActorPushSpeed = 0.f;
                        if (positionAccepted && frameData.mActorPush.body != nullptr)
                        {
                            auto* const pushedHolder
                                = static_cast<MWPhysics::PtrHolder*>(scheduler->getUserPointer(frameData.mActorPush.body));
                            if (pushedHolder != nullptr)
                            {
                                const MWWorld::Ptr pushedPtr = pushedHolder->getPtr();
                                if (!pushedPtr.isEmpty())
                                {
                                    stats.mActorPushTarget = pushedPtr.getCellRef().getRefNum();
                                    stats.mActorPushDir = frameData.mActorPush.direction;
                                    stats.mActorPushSpeed = frameData.mActorPush.speed;
                                }
                            }
                        }
                    }
                    // A pre-teleport snapshot must not restore the old ragdoll
                    // inheritance velocity after its position was discarded.
                    if (positionAccepted)
                        actor->setSimulationVelocity(frameData.mSimulationVelocity);
                    if (frameData.mExternalImpactSpeed > 1.f && !actor->isExternalVelocityResetPending()
                        && actor->isActive() && !stats.isDead())
                    {
                        MWWorld::Ptr hitObject;
                        if (auto* holder = static_cast<MWPhysics::PtrHolder*>(
                                scheduler->getUserPointer(frameData.mExternalImpactObject)))
                            hitObject = holder->getPtr();
                        MWBase::Environment::get().getLuaManager()->actorExternalImpact(ptr, hitObject,
                            frameData.mExternalImpactPosition, frameData.mExternalImpactNormal,
                            frameData.mExternalImpactSpeed);
                    }
                }
            }
            void operator()(MWPhysics::ProjectileSimulation& sim) const
            {
                auto locked = sim.lock();
                if (!locked.has_value())
                    return;
                auto& [proj, frameData] = *locked;
                proj->setSimulationPosition(::interpolateMovements(*proj, mTimeAccum, mPhysicsDt));
            }
        };
    }
}

namespace MWPhysics
{
    namespace
    {
        void collideBodies(const JPH::Body& a, const JPH::Body& b, JPH::Mat44Arg transformA,
            JPH::Mat44Arg transformB, JPH::CollideShapeSettings& settings, JPH::CollideShapeCollector& collector,
            const JPH::ShapeFilter& filter)
        {
            // Jolt orders dynamic bodies before scenery. The centre velocity
            // of a rotating link is a poor hint for motion at its tip. It can
            // favour an oblique edge normal over both coplanar faces. Let
            // the mesh's active edge flags distinguish seams from ledges.
            if (Layers::group(a.GetObjectLayer()) == Layers::RAGDOLL && !b.IsDynamic()
                && (Layers::group(b.GetObjectLayer()) & Layers::SCENERY))
                settings.mActiveEdgeMovementDirection = JPH::Vec3::sZero();
            JPH::PhysicsSystem::sDefaultSimCollideBodyVsBody(a, b, transformA, transformB, settings, collector, filter);
        }

        // Use the same worker pool for independent casts and constraint islands.
        // Each phase has a barrier before changing bodies or publishing results.
        template <class F>
        void parallelFor(JPH::JobSystem& jobs, std::size_t count, F&& f)
        {
            const auto numJobs = std::min<std::size_t>(jobs.GetMaxConcurrency(), (count + 3) / 4);
            if (numJobs < 2)
            {
                for (std::size_t i = 0; i < count; ++i)
                    f(i);
                return;
            }
            std::atomic_size_t cursor{ 0 };
            auto run = [&] {
                for (;;)
                {
                    const auto i = cursor.fetch_add(1, std::memory_order_relaxed);
                    if (i >= count)
                        break;
                    f(i);
                }
            };
            auto* barrier = jobs.CreateBarrier();
            for (std::size_t i = 1; i < numJobs; ++i)
                barrier->AddJob(jobs.CreateJob("OpenMW casts", JPH::Color::sBlue, run));
            run();
            jobs.WaitForJobs(barrier);
            jobs.DestroyBarrier(barrier);
        }
    }

    int physicsWorkerCount(int requested, unsigned int logicalProcessors)
    {
        if (requested >= 0)
            return std::min(requested, std::max(1, static_cast<int>(logicalProcessors) - 1));
        if (logicalProcessors == 0)
            return 1; // hardware_concurrency could not determine the CPU count
        if (logicalProcessors == 1)
            return 0;
        // Jolt runs jobs on the calling thread too. Leave room for the
        // renderer, streaming and navigation on machines with many cores.
        return std::clamp(static_cast<int>(logicalProcessors / 2) - 1, 1, 7);
    }

    PhysicsTaskScheduler::PhysicsTaskScheduler(float physicsDt)
        : mContacts(std::make_unique<ContactEvents>())
        , mAllocator(std::make_unique<JPH::TempAllocatorImplWithMallocFallback>(32 * 1024 * 1024))
        , mDefaultPhysicsDt(physicsDt)
        , mLOSCacheExpiry(Settings::physics().mLineofsightKeepInactiveCache)
        , mBudget(physicsDt)
    {
        const int threads = physicsWorkerCount(Settings::physics().mAsyncNumThreads, std::thread::hardware_concurrency());
        if (threads > 0)
            mJobs = std::make_unique<JPH::JobSystemThreadPool>(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, threads);
        else
        {
            mJobs = std::make_unique<JPH::JobSystemSingleThreaded>(JPH::cMaxPhysicsJobs);
            mLOSCacheExpiry = 0;
        }

        Log(Debug::Info) << PhysicsSystemHelpers::getVersionDescription() << ", " << threads << " worker threads";
        mWorld.Init(131072, 0, 131072, 65536, mLayers, mTrees, mPairs);
        mWorld.SetContactListener(mContacts.get());
        mWorld.SetSimCollideBodyVsBody(collideBodies);
        // Game units (roughly 70 per metre). The smallest pieces of loose
        // equipment are thinner than a metre-based default penetration slop.
        mWorld.SetGravity(JPH::Vec3(0, 0, -627.2f));
        auto settings = mWorld.GetPhysicsSettings();
        settings.mSpeculativeContactDistance = .7f;
        settings.mPenetrationSlop = .09f;
        settings.mMaxPenetrationDistance = 12.f;
        settings.mLinearCastThreshold = .5f;
        settings.mLinearCastMaxPenetration = .12f;
        settings.mMinVelocityForRestitution = 64.f;
        settings.mPointVelocitySleepThreshold = 3.f;
        settings.mTimeBeforeSleep = .5f;
        settings.mBodyPairCacheMaxDeltaPositionSq = .07f * .07f;
        settings.mContactPointPreserveLambdaMaxDistSq = .7f * .7f;
        settings.mManifoldTolerance = .07f;
        settings.mInternalEdgeRemovalVertexToleranceSq = .007f * .007f;
        settings.mNumVelocitySteps = 10;
        settings.mNumPositionSteps = 4;
        mWorld.SetPhysicsSettings(settings);
        mContacts->mSpeculativeContactDistance = settings.mSpeculativeContactDistance;
    }

    PhysicsTaskScheduler::~PhysicsTaskScheduler()
    {
        assert(mWorld.GetNumBodies() == 0);
    }

    JPH::Body* PhysicsTaskScheduler::createPhysicsBody(const JPH::BodyCreationSettings& settings)
    {
        if (auto* body = bodies().CreateBody(settings))
            return body;
        throw std::runtime_error("Jolt body capacity exceeded");
    }

    void PhysicsTaskScheduler::addCollisionObject(JPH::Body* body, bool activate)
    {
        bodies().AddBody(body->GetID(), activate ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
    }

    void PhysicsTaskScheduler::destroyCollisionObject(JPH::Body* body)
    {
        if (!body)
            return;
        forgetBody(body);
        const auto id = body->GetID();
        if (body->IsInBroadPhase())
            bodies().RemoveBody(id);
        bodies().DestroyBody(id);
    }

    PtrHolder* PhysicsTaskScheduler::getUserPointer(const JPH::Body* object) const
    {
        return object ? Misc::Convert::toPointerFromUserData<PtrHolder>(object->GetUserData()) : nullptr;
    }

    void PhysicsTaskScheduler::updateSingleAabb(const std::shared_ptr<PtrHolder>& ptr)
    {
        if (const auto actor = std::dynamic_pointer_cast<Actor>(ptr))
            actor->updateCollisionObjectPosition();
        else if (const auto object = std::dynamic_pointer_cast<Object>(ptr))
        {
            if (object->commitPositionChange())
                resetDynamicObjectHistory(*object);
        }
    }

    std::tuple<unsigned, float> PhysicsTaskScheduler::calculateStepConfig(float timeAccum) const
    {
        unsigned maxAllowedSteps = 2;
        unsigned numSteps = static_cast<unsigned>(timeAccum / mDefaultPhysicsDt);

        // adjust maximum step count based on whether we're likely physics bottlenecked or not
        // if maxAllowedSteps ends up higher than numSteps, we will not invoke delta time
        // if it ends up lower than numSteps, but greater than 1, we will run a number of true delta time physics steps
        // that we expect to be within budget if it ends up lower than numSteps and also 1, we will run a single delta
        // time physics step if we did not do this, and had a fixed step count limit, we would have an unnecessarily low
        // render framerate if we were only physics bottlenecked, and we would be unnecessarily invoking true delta time
        // if we were only render bottlenecked

        // get physics timing stats
        float budgetMeasurement = mBudget.get();
        // time spent per step in terms of the intended physics framerate
        budgetMeasurement /= mDefaultPhysicsDt;
        // ensure sane minimum value
        budgetMeasurement = std::max(0.00001f, budgetMeasurement);
        // we're spending almost or more than realtime per physics frame; limit to a single step
        if (budgetMeasurement > 0.95f)
            maxAllowedSteps = 1;
        // physics is fairly cheap; limit based on expense
        if (budgetMeasurement < 0.5f)
            maxAllowedSteps = static_cast<unsigned>(std::ceil(1.f / budgetMeasurement));
        // limit to a reasonable amount
        maxAllowedSteps = std::min(10u, maxAllowedSteps);

        // fall back to delta time for this frame if fixed timestep physics would fall behind
        float actualDelta = mDefaultPhysicsDt;
        if (numSteps > maxAllowedSteps)
        {
            numSteps = maxAllowedSteps;
            // ensure that we do not simulate a frame ahead when doing delta time; this reduces stutter and latency
            // this causes interpolation to 100% use the most recent physics result when true delta time is happening
            // and we deliberately simulate up to exactly the timestamp that we want to render
            actualDelta = timeAccum / float(numSteps + 1);
            // actually: if this results in a per-step delta less than the target physics steptime, clamp it
            // this might reintroduce some stutter, but only comes into play in obscure cases
            // (because numSteps is originally based on mDefaultPhysicsDt, this won't cause us to overrun)
            actualDelta = std::max(actualDelta, mDefaultPhysicsDt);
        }

        return std::make_tuple(numSteps, actualDelta);
    }

    void PhysicsTaskScheduler::applyQueuedMovements(float& timeAccum, std::vector<Simulation>& simulations,
        Misc::FrameClock::time_point statsEpoch, unsigned int frameNumber, Misc::FrameStats& stats)
    {
        const auto start = Misc::FrameClock::now();
        auto [numSteps, dt] = calculateStepConfig(timeAccum);
        timeAccum -= numSteps * dt;
        for (auto& sim : simulations)
            std::visit(Visitors::InitPosition{ &mWorld, numSteps != 0 }, sim);

        if (numSteps)
        {
            const WorldFrameData worldData;
            const Visitors::PreStep prepare{ &mWorld };
            const Visitors::Move move{ dt, &mWorld, worldData };
            for (unsigned step = 0; step < numSteps; ++step)
            {
                parallelFor(*mJobs, simulations.size(), [&](std::size_t i) {
                    std::visit(Visitors::WithLockedPtr{ prepare }, simulations[i]);
                    std::visit(Visitors::WithLockedPtr{ move }, simulations[i]);
                });
                BodyPushes pushes(mWorld);
                std::optional<LockedActorSimulation> slidingPlayer;
                const Visitors::UpdatePosition update{ pushes, slidingPlayer };
                for (auto& sim : simulations)
                    std::visit(Visitors::WithLockedPtr{ update }, sim);
                simulateDynamics(dt);
                if (slidingPlayer)
                {
                    MovementSolver::finishSlide(slidingPlayer->second.get(), mWorld);
                    Visitors::UpdatePosition::commit(*slidingPlayer);
                }
                for (const auto& motor : pushes.motors())
                {
                    if (motor->GetTotalLambdaMotorTranslation().GetX() > 0.f)
                        ++mRagdollTransforms.at(motor->GetBody2()).pushes;
                }
            }
            for (const auto& [body, prop] : mDynamicTransforms)
                if (!prop.publishedSleep)
                    static_cast<Object*>(getUserPointer(body))->captureDynamicTransform();
        }

        mRagdollInterpolation = std::clamp(timeAccum / dt, 0.f, 1.f);
        for (auto& sim : simulations)
            std::visit(Visitors::Sync{ numSteps != 0, timeAccum, dt, this }, sim);
        simulations.clear();
        refreshLOSCache();

        const auto end = Misc::FrameClock::now();
        if (numSteps)
            mBudget.update(Misc::secondsBetween(start, end), numSteps, mBudgetCursor++);
        if (stats.collectStats("engine"))
        {
            stats.setAttribute(frameNumber, "physicsworker_time_begin", Misc::secondsBetween(statsEpoch, start));
            stats.setAttribute(frameNumber, "physicsworker_time_taken", Misc::secondsBetween(start, end));
            stats.setAttribute(frameNumber, "physicsworker_time_end", Misc::secondsBetween(statsEpoch, end));
        }
    }

    void PhysicsTaskScheduler::simulateDynamics(float dt)
    {
        if (mRagdollTransforms.empty() && mDynamicTransforms.empty())
            return;

        if (!mUnverifiedEquipment.empty())
            checkReleasedSupport();

        std::size_t activeRagdollBodies = 0;
        bool fastRagdoll = false;
        for (const auto& [body, _] : mRagdollTransforms)
        {
            if (!body->IsActive() || !body->IsDynamic())
                continue;
            ++activeRagdollBodies;
            if (!fastRagdoll
                && (body->GetLinearVelocity().LengthSq() > 60.f * 60.f
                    || body->GetAngularVelocity().LengthSq() > 4.f * 4.f))
                fastRagdoll = true;
        }
        std::size_t activePropBodies = 0;
        for (const auto& [body, _] : mDynamicTransforms)
            if (body->IsActive() && body->IsDynamic())
                ++activePropBodies;
        const bool heavyLoad = activeRagdollBodies + activePropBodies > 120;
        if (heavyLoad != mHeavySolverSteps)
        {
            auto settings = mWorld.GetPhysicsSettings();
            settings.mNumVelocitySteps = heavyLoad ? 8 : 10;
            settings.mNumPositionSteps = heavyLoad ? 3 : 4;
            settings.mPointVelocitySleepThreshold = heavyLoad ? 10.f : 3.f;
            mWorld.SetPhysicsSettings(settings);
            mHeavySolverSteps = heavyLoad;
        }
        const float maxStep = (!heavyLoad && fastRagdoll)
            ? std::min(mDefaultPhysicsDt, activeDynamicsStep) : mDefaultPhysicsDt;
        const int maxOuterSteps = heavyLoad ? 1 : 8;
        const int steps = std::clamp(static_cast<int>(std::ceil(dt / maxStep)), 1, maxOuterSteps);
        const float subDt = dt / steps;
        const bool parallelActions = activeRagdollBodies > 0 && mRagdollActions.size() >= 8;
        for (int step = 0; step < steps; ++step)
        {
            if (parallelActions)
                parallelFor(*mJobs, mRagdollActions.size(),
                    [&](std::size_t i) { mRagdollActions[i]->beforeStep(subDt); });
            else
                for (auto* action : mRagdollActions)
                    action->beforeStep(subDt);
            beforeSuperKickStep();
            applyWaterToDynamicProps(subDt);
            mContacts->mHasFlyingObjects = !mFlyingObjects.empty();
            mContacts->mCrowdIsolation = mRagdollTransforms.size() > 160;
            // Collision steps affect the entire world. Recheck after each
            // update, since a hit may wake or accelerate individual links.
            int collisionSteps = heavyLoad ? std::clamp(static_cast<int>(std::ceil(subDt * 30.f)), 1, 2) : 1;
            if (!heavyLoad)
            {
                const bool rotatingLink = subDt > rotatingLinkStep
                    && std::any_of(mRagdollTransforms.begin(), mRagdollTransforms.end(),
                        [subDt](const auto& entry) { return needsRotationSubstep(*entry.first, subDt); });
                collisionSteps = dynamicsCollisionSteps(subDt, maxStep, rotatingLink);
            }
            // Fast dynamic props (physical projectiles, thrown weapons, falling
            // thin blades) keep full substep protection even during heavy ragdoll
            // piles; resting or slow props exit propCollisionSteps in O(1).
            if (!mDynamicTransforms.empty())
            {
                for (const auto& [body, prop] : mDynamicTransforms)
                {
                    if (collisionSteps == maxCollisionSteps)
                        break;
                    collisionSteps = propCollisionSteps(mWorld, *body, subDt, collisionSteps);
                }
            }
            const auto error = mWorld.Update(subDt, collisionSteps, mAllocator.get(), mJobs.get());
            if (error != JPH::EPhysicsUpdateError::None)
                Log(Debug::Error) << "Jolt physics update failed with flags " << static_cast<unsigned>(error);
            if (parallelActions)
                parallelFor(*mJobs, mRagdollActions.size(),
                    [&](std::size_t i) { mRagdollActions[i]->afterStep(&mWorld, subDt); });
            else
                for (auto* action : mRagdollActions)
                    action->afterStep(&mWorld, subDt);
            if (mCrowdSleepCooldown > 0.f)
                mCrowdSleepCooldown = std::max(0.f, mCrowdSleepCooldown - subDt);
            if (mContacts->mCrowdIsolation && activeRagdollBodies > 160)
            {
                std::size_t activeNow = 0;
                std::size_t calmNow = 0;
                float maxLinSq = 0.f;
                float minVelZ = 0.f;
                for (const auto& [body, _] : mRagdollTransforms)
                {
                    if (!body->IsActive() || !body->IsDynamic())
                        continue;
                    ++activeNow;
                    const auto v = body->GetLinearVelocity();
                    const float lsq = v.LengthSq();
                    maxLinSq = std::max(maxLinSq, lsq);
                    minVelZ = std::min(minVelZ, v.GetZ());
                    if (lsq < 10.f * 10.f)
                        ++calmNow;
                }
                if (activeNow > 160 && maxLinSq < 28.f * 28.f && minVelZ > -18.f
                    && calmNow * 10 >= activeNow * 9)
                {
                    mCrowdCalmTime += subDt;
                    if (mCrowdCalmTime >= 0.75f && mCrowdSleepCooldown <= 0.f)
                    {
                        std::vector<JPH::BodyID> toSleep;
                        toSleep.reserve(activeNow);
                        auto& iface = mWorld.GetBodyInterface();
                        for (const auto& [body, _] : mRagdollTransforms)
                        {
                            if (!body->IsActive() || !body->IsDynamic())
                                continue;
                            iface.SetLinearAndAngularVelocity(body->GetID(), JPH::Vec3::sZero(), JPH::Vec3::sZero());
                            toSleep.push_back(body->GetID());
                        }
                        if (!toSleep.empty())
                            iface.DeactivateBodies(toSleep.data(), static_cast<int>(toSleep.size()));
                        mCrowdCalmTime = 0.f;
                        mCrowdSleepCooldown = 2.0f;
                    }
                }
                else
                {
                    mCrowdCalmTime = 0.f;
                }
            }
            else
            {
                mCrowdCalmTime = 0.f;
            }
            // Also handle items first woken by another body during this substep.
            for (auto& [body, prop] : mDynamicTransforms)
                if (body->IsActive() && !prop.wallOffset.IsNearZero())
                    placeWakingProp(*body, prop);
            afterSuperKickStep(subDt);
            processContacts(subDt);
        }

        for (auto& [body, history] : mRagdollTransforms)
            if (body->IsActive() || !history.settled())
                history.advance(body->GetCenterOfMassTransform());
        for (auto& [body, prop] : mDynamicTransforms)
        {
            if (prop.atPublishedRest(*body))
                continue;
            prop.publishedSleep = false;
            prop.history.advance(body->GetCenterOfMassTransform());
        }
    }

    void PhysicsTaskScheduler::resetSimulation(const ActorMap& actors)
    {
        mBudget.reset(mDefaultPhysicsDt);
        mLOSCache.clear();
        for (const auto& [_, actor] : actors)
        {
            actor->updatePosition();
            auto& stats = actor->getPtr().getClass().getCreatureStats(actor->getPtr());
            stats.mBrutalSlideRequested = false;
            stats.mBrutalSliding = false;
            stats.mBrutalSlideLow = false;
            stats.mBrutalSlideDownhill = false;
            stats.mBrutalSlideGroundNormal = osg::Vec3f();
            stats.mBrutalSlideGroundPoint = osg::Vec3f();
            stats.mBrutalSlideBlocked = actor->updateSlideCollision(false, &mWorld);
            actor->updateCollisionObjectPosition();
        }
    }

    bool PhysicsTaskScheduler::getLineOfSight(
        const std::shared_ptr<Actor>& actor1, const std::shared_ptr<Actor>& actor2)
    {

        auto req = LOSRequest(actor1, actor2);
        auto result = std::find(mLOSCache.begin(), mLOSCache.end(), req);
        if (result == mLOSCache.end())
        {
            req.mResult = hasLineOfSight(actor1.get(), actor2.get());
            mLOSCache.push_back(req);
            return req.mResult;
        }
        result->mAge = 0;
        return result->mResult;
    }

    void PhysicsTaskScheduler::refreshLOSCache()
    {
        parallelFor(*mJobs, mLOSCache.size(), [&](std::size_t i) {
            auto& request = mLOSCache[i];
            auto first = request.mActors[0].lock();
            auto second = request.mActors[1].lock();
            if (request.mAge++ > mLOSCacheExpiry || !first || !second)
                request.mStale = true;
            else
                request.mResult = hasLineOfSight(first.get(), second.get());
        });
        std::erase_if(mLOSCache, [](const auto& request) { return request.mStale; });
    }

    bool PhysicsTaskScheduler::hasLineOfSight(const Actor* actor1, const Actor* actor2) const
    {
        const auto eye = [](const Actor* actor) {
            return actor->getCollisionObjectPosition() + osg::Vec3f(0, 0, actor->getHalfExtents().z() * .9f);
        };
        const auto from = eye(actor1);
        const auto delta = eye(actor2) - from;
        if (delta.length2() < 1.e-10f)
            return true;
        JPH::RRayCast ray(Misc::Convert::toJolt<JPH::RVec3>(from), Misc::Convert::toJolt<JPH::Vec3>(delta));
        JPH::RayCastResult result;
        return !mWorld.GetNarrowPhaseQuery().CastRay(ray, result, {}, MaskedObjectLayerFilter(Layers::SCENERY));
    }
}
