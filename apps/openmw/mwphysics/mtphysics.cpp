#include <components/misc/brutalconstants.hpp>
#include "mtphysics.hpp"
#include "ragdollstep.hpp"
#include "superkick.hpp"
#include "limbsevering.hpp"
#include <BulletDynamics/ConstraintSolver/btTypedConstraint.h>
#include <BulletDynamics/Dynamics/btDiscreteDynamicsWorld.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>

#include <cassert>
#include <cmath>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <stdexcept>
#include <variant>

#include <BulletCollision/BroadphaseCollision/btDbvtBroadphase.h>
#include <BulletCollision/CollisionShapes/btBoxShape.h>
#include <BulletCollision/CollisionShapes/btCompoundShape.h>
#include <BulletCollision/CollisionShapes/btSphereShape.h>
#include <BulletCollision/CollisionShapes/btCollisionShape.h>
#include <BulletCollision/NarrowPhaseCollision/btRaycastCallback.h>
#include <LinearMath/btIDebugDraw.h>
#include <LinearMath/btThreads.h>

#include "components/debug/debuglog.hpp"
#include "components/misc/convert.hpp"
#include <components/misc/barrier.hpp>
#include <components/settings/values.hpp>

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/surfacematerial.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/world.hpp"

#include "actor.hpp"
#include "contacttestwrapper.h"
#include "movementsolver.hpp"
#include "playerkinetics.hpp"
#include "object.hpp"
#include "physicssystem.hpp"
#include "projectile.hpp"

namespace MWPhysics
{
    namespace
    {
        template <class Mutex>
        std::optional<std::unique_lock<Mutex>> makeExclusiveLock(Mutex& mutex, LockingPolicy lockingPolicy)
        {
            if (lockingPolicy == LockingPolicy::NoLocks)
                return {};
            return std::unique_lock(mutex);
        }

        /// @brief A scoped lock that is either exclusive or inexistent depending on configuration
        template <class Mutex>
        class MaybeExclusiveLock
        {
        public:
            /// @param mutex a mutex
            /// @param threadCount decide wether the excluse lock will be taken
            explicit MaybeExclusiveLock(Mutex& mutex, LockingPolicy lockingPolicy)
                : mImpl(makeExclusiveLock(mutex, lockingPolicy))
            {
            }

        private:
            std::optional<std::unique_lock<Mutex>> mImpl;
        };

        template <class Mutex>
        std::optional<std::shared_lock<Mutex>> makeSharedLock(Mutex& mutex, LockingPolicy lockingPolicy)
        {
            if (lockingPolicy == LockingPolicy::NoLocks)
                return {};
            return std::shared_lock(mutex);
        }

        /// @brief A scoped lock that is either shared or inexistent depending on configuration
        template <class Mutex>
        class MaybeSharedLock
        {
        public:
            /// @param mutex a shared mutex
            /// @param threadCount decide wether the shared lock will be taken
            explicit MaybeSharedLock(Mutex& mutex, LockingPolicy lockingPolicy)
                : mImpl(makeSharedLock(mutex, lockingPolicy))
            {
            }

        private:
            std::optional<std::shared_lock<Mutex>> mImpl;
        };

        template <class Mutex>
        std::variant<std::monostate, std::unique_lock<Mutex>, std::shared_lock<Mutex>> makeLock(
            Mutex& mutex, LockingPolicy lockingPolicy)
        {
            switch (lockingPolicy)
            {
                case LockingPolicy::NoLocks:
                    return std::monostate{};
                case LockingPolicy::ExclusiveLocksOnly:
                    return std::unique_lock(mutex);
                case LockingPolicy::AllowSharedLocks:
                    return std::shared_lock(mutex);
            };

            throw std::runtime_error("Unsupported LockingPolicy: "
                + std::to_string(static_cast<std::underlying_type_t<LockingPolicy>>(lockingPolicy)));
        }

        /// @brief A scoped lock that is either shared, exclusive or inexistent depending on configuration
        template <class Mutex>
        class MaybeLock
        {
        public:
            /// @param mutex a shared mutex
            /// @param threadCount decide wether the lock will be shared, exclusive or inexistent
            explicit MaybeLock(Mutex& mutex, LockingPolicy lockingPolicy)
                : mImpl(makeLock(mutex, lockingPolicy))
            {
            }

        private:
            std::variant<std::monostate, std::unique_lock<Mutex>, std::shared_lock<Mutex>> mImpl;
        };
    }
}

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
        template <class Impl, template <class> class Lock>
        struct WithLockedPtr
        {
            const Impl& mImpl;
            std::shared_mutex& mCollisionWorldMutex;
            const MWPhysics::LockingPolicy mLockingPolicy;

            template <class Ptr, class FrameData>
            void operator()(MWPhysics::SimulationImpl<Ptr, FrameData>& sim) const
            {
                auto locked = sim.lock();
                if (!locked.has_value())
                    return;
                auto&& [ptr, frameData] = *std::move(locked);
                // Locked shared_ptr has to be destructed after releasing mCollisionWorldMutex to avoid
                // possible deadlock. Ptr destructor also acquires mCollisionWorldMutex.
                const std::pair arg(std::move(ptr), frameData);
                const Lock<std::shared_mutex> lock(mCollisionWorldMutex, mLockingPolicy);
                mImpl(arg);
            }
        };

        struct InitPosition
        {
            btCollisionWorld* mCollisionWorld;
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
            }
            void operator()(MWPhysics::ProjectileSimulation& /*sim*/) const {}
        };

        struct PreStep
        {
            btCollisionWorld* mCollisionWorld;
            void operator()(const LockedActorSimulation& sim) const
            {
                MWPhysics::MovementSolver::unstuck(sim.second, mCollisionWorld);
            }
            void operator()(const LockedProjectileSimulation& /*sim*/) const {}
        };

        struct UpdatePosition
        {
            btCollisionWorld* mCollisionWorld;
            void operator()(const LockedActorSimulation& sim) const
            {
                auto& [actor, frameDataRef] = sim;
                auto& frameData = frameDataRef.get();
                if (actor->setPosition(frameData.mPosition))
                {
                    frameData.mPosition = actor->getPosition(); // account for potential position change made by script
                    actor->updateCollisionObjectPosition();
                    mCollisionWorld->updateSingleAabb(actor->getCollisionObject());
                }
            }
            void operator()(const LockedProjectileSimulation& sim) const
            {
                auto& [proj, frameDataRef] = sim;
                auto& frameData = frameDataRef.get();
                proj->setPosition(frameData.mPosition);
                proj->updateCollisionObjectPosition();
                mCollisionWorld->updateSingleAabb(proj->getCollisionObject());
            }
        };

        struct Move
        {
            const float mPhysicsDt;
            const btCollisionWorld* mCollisionWorld;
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
        unsigned getMaxBulletSupportedThreads()
        {
            auto broad = std::make_unique<btDbvtBroadphase>();
            assert(BT_MAX_THREAD_COUNT > 0);
            return std::min<unsigned>(broad->m_rayTestStacks.size(), BT_MAX_THREAD_COUNT - 1);
        }

        LockingPolicy detectLockingPolicy()
        {
            if (Settings::physics().mAsyncNumThreads < 1)
                return LockingPolicy::NoLocks;
            if (getMaxBulletSupportedThreads() > 1)
                return LockingPolicy::AllowSharedLocks;
            Log(Debug::Warning) << "Bullet was not compiled with multithreading support, 1 async thread will be used";
            return LockingPolicy::ExclusiveLocksOnly;
        }

        unsigned getNumThreads(LockingPolicy lockingPolicy)
        {
            switch (lockingPolicy)
            {
                case LockingPolicy::NoLocks:
                    return 0;
                case LockingPolicy::ExclusiveLocksOnly:
                    return 1;
                case LockingPolicy::AllowSharedLocks:
                    return static_cast<unsigned>(std::clamp<int>(
                        Settings::physics().mAsyncNumThreads, 0, static_cast<int>(getMaxBulletSupportedThreads())));
            }

            throw std::runtime_error("Unsupported LockingPolicy: "
                + std::to_string(static_cast<std::underlying_type_t<LockingPolicy>>(lockingPolicy)));
        }
    }

    class PhysicsTaskScheduler::WorkersSync
    {
    public:
        void waitForWorkers()
        {
            std::unique_lock lock(mWorkersDoneMutex);
            if (mFrameCounter != mWorkersFrameCounter)
                mWorkersDone.wait(lock);
        }

        void wakeUpWorkers()
        {
            const std::lock_guard lock(mHasJobMutex);
            ++mFrameCounter;
            mHasJob.notify_all();
        }

        void stopWorkers()
        {
            const std::lock_guard lock(mHasJobMutex);
            mShouldStop = true;
            mHasJob.notify_all();
        }

        void workIsDone()
        {
            const std::lock_guard lock(mWorkersDoneMutex);
            ++mWorkersFrameCounter;
            mWorkersDone.notify_all();
        }

        template <class F>
        void runWorker(F&& f) noexcept
        {
            std::size_t lastFrame = 0;
            std::unique_lock lock(mHasJobMutex);
            while (!mShouldStop)
            {
                mHasJob.wait(lock, [&] { return mShouldStop || mFrameCounter != lastFrame; });
                lastFrame = mFrameCounter;
                lock.unlock();
                f();
                lock.lock();
            }
        }

    private:
        std::size_t mWorkersFrameCounter = 0;
        std::condition_variable mWorkersDone;
        std::mutex mWorkersDoneMutex;
        std::condition_variable mHasJob;
        bool mShouldStop = false;
        std::size_t mFrameCounter = 0;
        std::mutex mHasJobMutex;
    };

    PhysicsTaskScheduler::PhysicsTaskScheduler(float physicsDt, btCollisionWorld* collisionWorld)
        : mDefaultPhysicsDt(physicsDt)
        , mPhysicsDt(physicsDt)
        , mTimeAccum(0.f)
        , mCollisionWorld(collisionWorld)
        , mLockingPolicy(detectLockingPolicy())
        , mNumThreads(getNumThreads(mLockingPolicy))
        , mNumJobs(0)
        , mRemainingSteps(0)
        , mLOSCacheExpiry(Settings::physics().mLineofsightKeepInactiveCache)
        , mAdvanceSimulation(false)
        , mNextJob(0)
        , mNextLOS(0)
        , mFrameNumber(0)
        , mPrevStepCount(1)
        , mBudget(physicsDt)
        , mAsyncBudget(0.0f)
        , mBudgetCursor(0)
        , mWorkersSync(mNumThreads >= 1 ? std::make_unique<WorkersSync>() : nullptr)
    {
        const auto& info = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld)->getSolverInfo();
        mRagdollBaselineSolverMode = info.m_solverMode;
        mBaselineSolverIterations = info.m_numIterations;
        if (mNumThreads >= 1)
        {
            Log(Debug::Info) << "Using " << mNumThreads << " async physics threads";
            for (unsigned i = 0; i < mNumThreads; ++i)
                mThreads.emplace_back([&] { worker(); });
        }
        else
        {
            mLOSCacheExpiry = 0;
        }

        mPreStepBarrier = std::make_unique<Misc::Barrier>(mNumThreads);

        mPostStepBarrier = std::make_unique<Misc::Barrier>(mNumThreads);

        mPostSimBarrier = std::make_unique<Misc::Barrier>(mNumThreads);
    }

    PhysicsTaskScheduler::~PhysicsTaskScheduler()
    {
        waitForWorkers();
        {
            MaybeExclusiveLock lock(mSimulationMutex, mLockingPolicy);
            mNumJobs = 0;
            mRemainingSteps = 0;
        }
        if (mWorkersSync != nullptr)
            mWorkersSync->stopWorkers();
        for (auto& thread : mThreads)
            thread.join();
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
        float budgetMeasurement = std::max(mBudget.get(), mAsyncBudget.get());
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
        assert(mSimulations != &simulations);

        waitForWorkers();
        prepareWork(timeAccum, simulations, statsEpoch, frameNumber, stats);
        if (mWorkersSync != nullptr)
            mWorkersSync->wakeUpWorkers();
    }

    void PhysicsTaskScheduler::prepareWork(float& timeAccum, std::vector<Simulation>& simulations,
        Misc::FrameClock::time_point statsEpoch, unsigned int frameNumber, Misc::FrameStats& stats)
    {
        // This function run in the main thread.
        // While the mSimulationMutex is held, background physics threads can't run.

        MaybeExclusiveLock lock(mSimulationMutex, mLockingPolicy);

        auto timeStart = Misc::FrameClock::now();

        // start by finishing previous background computation
        if (mNumThreads != 0)
        {
            syncWithMainThread();

            if (mAdvanceSimulation)
                mAsyncBudget.update(Misc::secondsBetween(mAsyncStartTime, mTimeEnd), mPrevStepCount, mBudgetCursor);
            updateStats(statsEpoch, frameNumber, stats);
        }

        auto [numSteps, newDelta] = calculateStepConfig(timeAccum);
        timeAccum -= numSteps * newDelta;

        // init
        const Visitors::InitPosition vis{ mCollisionWorld, numSteps != 0 };
        for (auto& sim : simulations)
        {
            std::visit(vis, sim);
        }
        mPrevStepCount = numSteps;
        mRemainingSteps = numSteps;
        mTimeAccum = timeAccum;
        mPhysicsDt = newDelta;
        mSimulations = &simulations;
        mAdvanceSimulation = (mRemainingSteps != 0);
        {
            MaybeExclusiveLock worldLock(mCollisionWorldMutex, mLockingPolicy);
            // Until pending steps finish, render only the latest completed pose.
            // Publish the clock with the history, never read the worker's mutable
            // accumulator separately from its rigid-body transforms.
            mRagdollInterpolation = std::clamp(mTimeAccum / mPhysicsDt + float(mRemainingSteps), 0.f, 1.f);
        }
        mNumJobs = static_cast<int>(mSimulations->size());
        mNextLOS.store(0, std::memory_order_relaxed);
        mNextJob.store(0, std::memory_order_release);

        if (mAdvanceSimulation)
            mWorldFrameData = std::make_unique<WorldFrameData>();

        if (mAdvanceSimulation)
            mBudgetCursor += 1;

        if (mNumThreads == 0)
        {
            doSimulation();
            syncWithMainThread();
            if (mAdvanceSimulation)
                mBudget.update(Misc::secondsBetween(timeStart, Misc::FrameClock::now()), numSteps, mBudgetCursor);
            return;
        }

        mAsyncStartTime = Misc::FrameClock::now();
        if (mAdvanceSimulation)
            mBudget.update(Misc::secondsBetween(timeStart, Misc::FrameClock::now()), 1, mBudgetCursor);
    }

    void PhysicsTaskScheduler::resetSimulation(const ActorMap& actors)
    {
        waitForWorkers();
        MaybeExclusiveLock lock(mSimulationMutex, mLockingPolicy);
        mBudget.reset(mDefaultPhysicsDt);
        mAsyncBudget.reset(0.0f);
        if (mSimulations != nullptr)
        {
            mSimulations->clear();
            mSimulations = nullptr;
        }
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
            stats.mBrutalSlideBlocked = actor->updateSlideCollision(false, mCollisionWorld);
            actor->updateCollisionObjectPosition();
        }
    }

    void PhysicsTaskScheduler::rayTest(const btVector3& rayFromWorld, const btVector3& rayToWorld,
        btCollisionWorld::RayResultCallback& resultCallback) const
    {
        MaybeLock lock(mCollisionWorldMutex, mLockingPolicy);
        mCollisionWorld->rayTest(rayFromWorld, rayToWorld, resultCallback);
    }

    void PhysicsTaskScheduler::convexSweepTest(const btConvexShape* castShape, const btTransform& from,
        const btTransform& to, btCollisionWorld::ConvexResultCallback& resultCallback) const
    {
        MaybeLock lock(mCollisionWorldMutex, mLockingPolicy);
        mCollisionWorld->convexSweepTest(castShape, from, to, resultCallback);
    }

    void PhysicsTaskScheduler::contactTest(
        btCollisionObject* colObj, btCollisionWorld::ContactResultCallback& resultCallback)
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        ContactTestWrapper::contactTest(mCollisionWorld, colObj, resultCallback);
    }

    std::optional<btVector3> PhysicsTaskScheduler::getHitPoint(const btTransform& from, btCollisionObject* target)
    {
        MaybeLock lock(mCollisionWorldMutex, mLockingPolicy);
        // target the collision object's world origin, this should be the center of the collision object
        btTransform rayTo;
        rayTo.setIdentity();
        rayTo.setOrigin(target->getWorldTransform().getOrigin());

        btCollisionWorld::ClosestRayResultCallback cb(from.getOrigin(), rayTo.getOrigin());

        mCollisionWorld->rayTestSingle(
            from, rayTo, target, target->getCollisionShape(), target->getWorldTransform(), cb);
        if (!cb.hasHit())
            // didn't hit the target. this could happen if point is already inside the collision box
            return std::nullopt;
        return { cb.m_hitPointWorld };
    }

    void PhysicsTaskScheduler::aabbTest(
        const btVector3& aabbMin, const btVector3& aabbMax, btBroadphaseAabbCallback& callback)
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        mCollisionWorld->getBroadphase()->aabbTest(aabbMin, aabbMax, callback);
    }

    void PhysicsTaskScheduler::getAabb(const btCollisionObject* obj, btVector3& min, btVector3& max)
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        obj->getCollisionShape()->getAabb(obj->getWorldTransform(), min, max);
    }

    void PhysicsTaskScheduler::setCollisionFilterMask(btCollisionObject* collisionObject, int collisionFilterMask)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* proxy = collisionObject ? collisionObject->getBroadphaseHandle() : nullptr;
        if (!proxy || proxy->m_collisionFilterMask == collisionFilterMask)
            return;
        // Changing the proxy bits alone leaves cached contact pairs alive. In
        // particular, a new ragdoll must stop colliding with its own actor hull.
        // Refresh only the broadphase proxy, preserving rigid-body registration.
        proxy->m_collisionFilterMask = collisionFilterMask;
        mCollisionWorld->refreshBroadphaseProxy(collisionObject);
    }

    void PhysicsTaskScheduler::addCollisionObject(
        btCollisionObject* collisionObject, int collisionFilterGroup, int collisionFilterMask)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        mCollisionObjects.insert(collisionObject);
        mCollisionWorld->addCollisionObject(collisionObject, collisionFilterGroup, collisionFilterMask);
    }

    // Dynamic object bodies: derived from sunspotdark/morrowind-modern-physics
    // (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40), GPLv3.
    void PhysicsTaskScheduler::applyObjectImpulse(
        const std::shared_ptr<Object>& object, const osg::Vec3f& impulse, float mass,
        const std::optional<osg::Vec3f>& contactOrigin, const std::vector<osg::Vec3f>& vertices)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        if (object->commitPositionChange())
            resetDynamicObjectHistory(*object);
        auto* old = object->getCollisionObject();
        if (!btRigidBody::upcast(old))
        {
            mCollisionObjects.erase(old);
            world->removeCollisionObject(old);
            if (!vertices.empty())
                object->makeGrabbableDynamic(mass, vertices);
            else
                object->makeDynamic(mass);
            auto* body = btRigidBody::upcast(object->getCollisionObject());
            world->addRigidBody(body, CollisionType_World | CollisionType_Dynamic,
                CollisionType_World | CollisionType_Dynamic | CollisionType_Door | CollisionType_HeightMap
                    | CollisionType_Actor | CollisionType_Projectile | CollisionType_CameraOnly);
            mCollisionObjects.insert(body);
            mDynamicObjects.emplace_back(object);
            trackDynamicProp(*object, body);
        }
        auto* body = btRigidBody::upcast(object->getCollisionObject());
        std::vector<btVector3> wallNormals;
        if (body && !body->isStaticOrKinematicObject() && body->getInvMass() > btScalar(0))
        {
            mPropSettle.erase(body);
            const std::optional<btVector3> roomHint
                = contactOrigin ? std::optional(Misc::Convert::toBullet(*contactOrigin)) : std::nullopt;
            std::vector<AuthoredWallAnchor> anchors;
            if (auto it = mAuthoredWallAnchors.find(body); it != mAuthoredWallAnchors.end())
            {
                anchors = std::move(it->second);
                mAuthoredWallAnchors.erase(it);
            }
            else
            {
                anchors = detectOverlappingWallsUnsafe(body, roomHint, btScalar(2.5));
            }
            if (!anchors.empty())
            {
                wallNormals = enforceWallAnchorsUnsafe(body, anchors, false);
                resetDynamicObjectHistory(*object);
            }
        }
        object->applyDynamicImpulse(impulse, mass, contactOrigin);
        if (body && !body->isStaticOrKinematicObject() && body->getInvMass() > btScalar(0))
        {
            // If the item started flush against or overlapping a wall, deflect any velocity
            // aimed straight into that wall back into the room so it rebounds cleanly off
            // the shelf instead of hammering into the zero-thickness wall mesh.
            btVector3 velocity = body->getLinearVelocity();
            bool deflected = false;
            for (const btVector3& normal : wallNormals)
            {
                const btScalar inward = velocity.dot(normal);
                if (inward < btScalar(0))
                {
                    velocity -= normal * (btScalar(1.18) * inward);
                    deflected = true;
                }
            }
            if (deflected)
            {
                body->setLinearVelocity(velocity);
                body->setInterpolationLinearVelocity(velocity);
            }
        }
        const auto& item = object->getPtr();
        if (MWMechanics::isMissileItem(item) && !item.getRefData().getReleasedEquipment())
            if (body)
                mSettlingMissiles.insert(body);
    }

    namespace
    {
        bool releasedGripOverlaps(btCollisionWorld& world, btCollisionObject* item, btCollisionObject* grip)
        {
            struct Result final : btCollisionWorld::ContactResultCallback
            {
                bool overlaps = false;
                bool needsCollision(btBroadphaseProxy*) const override { return true; }
                btScalar addSingleResult(btManifoldPoint& point, const btCollisionObjectWrapper*, int, int,
                    const btCollisionObjectWrapper*, int, int) override
                {
                    overlaps = overlaps || point.getDistance() <= 0.f;
                    return 0.f;
                }
            } result;
            // Explicit pair query intentionally bypasses its temporary broadphase exclusion.
            world.contactPairTest(item, grip, result);
            return result.overlaps;
        }

        void invalidateReleasedPairs(btCollisionWorld& world, btCollisionObject* item)
        {
            if (auto* proxy = item->getBroadphaseHandle())
                world.getBroadphase()->getOverlappingPairCache()->cleanProxyFromPairs(proxy, world.getDispatcher());
            item->activate(true);
        }
    }

    namespace
    {
        struct StaticWorldRay final : btCollisionWorld::ClosestRayResultCallback
        {
            using ClosestRayResultCallback::ClosestRayResultCallback;
            bool needsCollision(btBroadphaseProxy* proxy) const override
            {
                if (!(proxy->m_collisionFilterGroup & (CollisionType_World | CollisionType_Door | CollisionType_HeightMap | CollisionType_CameraOnly))
                    || (proxy->m_collisionFilterGroup & (CollisionType_Dynamic | CollisionType_Actor)))
                    return false;
                const auto* object = static_cast<const btCollisionObject*>(proxy->m_clientObject);
                const auto* body = btRigidBody::upcast(object);
                return !(body && body->getInvMass() > 0.f);
            }
        };

        btVector3 outwardRayNormal(const btVector3& rawNormal, const btVector3& travel)
        {
            btVector3 normal = rawNormal;
            if (normal.dot(travel) > btScalar(0))
                normal = -normal;
            const btScalar len2 = normal.length2();
            return len2 > btScalar(1e-8) ? normal / btSqrt(len2) : btVector3(0, 0, 1);
        }

        btScalar supportDepthAlong(const btRigidBody* body, const btTransform& transform, const btVector3& unitDir)
        {
            const auto* shape = body->getCollisionShape();
            if (shape->isConvex())
            {
                const btVector3 localDir = transform.getBasis().transpose() * unitDir;
                const btVector3 support
                    = transform * static_cast<const btConvexShape*>(shape)->localGetSupportingVertex(localDir);
                return std::max(btScalar(0.1), (support - transform.getOrigin()).dot(unitDir));
            }
            if (shape->isCompound())
            {
                const auto* comp = static_cast<const btCompoundShape*>(shape);
                btScalar best = btScalar(0.1);
                for (int i = 0; i < comp->getNumChildShapes(); ++i)
                {
                    const auto* child = comp->getChildShape(i);
                    if (!child || !child->isConvex())
                        continue;
                    const btTransform childTr = transform * comp->getChildTransform(i);
                    const btVector3 localDir = childTr.getBasis().transpose() * unitDir;
                    const btVector3 support
                        = childTr * static_cast<const btConvexShape*>(child)->localGetSupportingVertex(localDir);
                    best = std::max(best, (support - transform.getOrigin()).dot(unitDir));
                }
                return best;
            }
            btVector3 lo, hi;
            shape->getAabb(transform, lo, hi);
            const btVector3 corner(unitDir.x() >= 0 ? hi.x() : lo.x(),
                unitDir.y() >= 0 ? hi.y() : lo.y(), unitDir.z() >= 0 ? hi.z() : lo.z());
            return std::max(btScalar(0.1), (corner - transform.getOrigin()).dot(unitDir));
        }
    }

    std::vector<PhysicsTaskScheduler::AuthoredWallAnchor> PhysicsTaskScheduler::detectOverlappingWallsUnsafe(
        const btRigidBody* body, const std::optional<btVector3>& roomHint, btScalar proximityMargin) const
    {
        std::vector<AuthoredWallAnchor> anchors;
        if (!body || !body->getCollisionShape() || !mCollisionWorld)
            return anchors;
        const btTransform transform = body->getWorldTransform();
        const btVector3 origin = transform.getOrigin();
        static constexpr btScalar sInvSqrt2 = btScalar(0.70710678);
        const btVector3 axes[4] = {
            btVector3(1, 0, 0),
            btVector3(0, 1, 0),
            btVector3(sInvSqrt2, sInvSqrt2, 0),
            btVector3(sInvSqrt2, -sInvSqrt2, 0),
        };
        const auto hasFloorOnSide = [&](const btVector3& planePoint, const btVector3& sideNormal) {
            const btScalar depth = supportDepthAlong(body, transform, -sideNormal);
            const btVector3 probe = planePoint + sideNormal * (depth + btScalar(8));
            StaticWorldRay down(probe, probe + btVector3(0, 0, -300));
            mCollisionWorld->rayTest(probe, probe + btVector3(0, 0, -300), down);
            return down.hasHit();
        };
        const auto chooseRoomSide = [&](const btVector3& pointA, btVector3 normalA,
                                        const btVector3& pointB, btVector3 normalB)
            -> std::pair<btVector3, btVector3> {
            const bool floorA = hasFloorOnSide(pointA, normalA);
            const bool floorB = hasFloorOnSide(pointB, normalB);
            if (floorA != floorB)
                return floorA ? std::pair(pointA, normalA) : std::pair(pointB, normalB);
            if (roomHint)
            {
                const btScalar sA = (*roomHint - pointA).dot(normalA);
                const btScalar sB = (*roomHint - pointB).dot(normalB);
                if (std::abs(sA - sB) > btScalar(1))
                    return sA >= sB ? std::pair(pointA, normalA) : std::pair(pointB, normalB);
            }
            const btScalar oA = (origin - pointA).dot(normalA);
            const btScalar oB = (origin - pointB).dot(normalB);
            return oA >= oB ? std::pair(pointA, normalA) : std::pair(pointB, normalB);
        };
        const auto addAnchor = [&](const btVector3& planePoint, const btVector3& rawNormal) {
            btVector3 normal = rawNormal;
            const btScalar len2 = normal.length2();
            if (len2 <= btScalar(1e-8))
                return;
            normal /= btSqrt(len2);
            if (std::abs(normal.z()) >= btScalar(0.65))
                return;
            // Guard against inverted-winding wall meshes or void-facing normals: if the opposite
            // side clearly has floor/room support while this side opens into empty void, flip it.
            const bool floorPos = hasFloorOnSide(planePoint, normal);
            const bool floorNeg = hasFloorOnSide(planePoint, -normal);
            if (!floorPos && floorNeg)
                normal = -normal;
            else if (floorPos == floorNeg && roomHint && (*roomHint - planePoint).dot(normal) < btScalar(-1))
                normal = -normal;
            // Verify this body genuinely penetrates or sits within proximityMargin of this wall plane.
            const btScalar depth = supportDepthAlong(body, transform, -normal);
            const btScalar clearance = (origin - planePoint).dot(normal);
            if (clearance >= depth + proximityMargin)
                return;
            for (auto& existing : anchors)
            {
                if (existing.roomNormal.dot(normal) > btScalar(0.9))
                {
                    const btScalar oldClear = (origin - existing.planePoint).dot(existing.roomNormal);
                    if (clearance < oldClear)
                        existing = { planePoint, normal };
                    return;
                }
            }
            anchors.push_back({ planePoint, normal });
        };

        for (const btVector3& axis : axes)
        {
            const btScalar depthPos = supportDepthAlong(body, transform, axis);
            const btScalar depthNeg = supportDepthAlong(body, transform, -axis);
            const btScalar probePad = std::max(btScalar(0.5), proximityMargin);
            const btVector3 pNeg = origin - axis * (depthNeg + probePad);
            const btVector3 pPos = origin + axis * (depthPos + probePad);

            StaticWorldRay fwd(pNeg, pPos);
            fwd.m_flags = btTriangleRaycastCallback::kF_KeepUnflippedNormal;
            mCollisionWorld->rayTest(pNeg, pPos, fwd);

            StaticWorldRay rev(pPos, pNeg);
            rev.m_flags = btTriangleRaycastCallback::kF_KeepUnflippedNormal;
            mCollisionWorld->rayTest(pPos, pNeg, rev);

            if (!fwd.hasHit() && !rev.hasHit())
                continue;

            if (fwd.hasHit() && rev.hasHit())
            {
                btVector3 nFwd = fwd.m_hitNormalWorld;
                btVector3 nRev = rev.m_hitNormalWorld;
                const btScalar lFwd = nFwd.length2();
                const btScalar lRev = nRev.length2();
                if (lFwd > btScalar(1e-8)) nFwd /= btSqrt(lFwd);
                if (lRev > btScalar(1e-8)) nRev /= btSqrt(lRev);
                // Single-sided room wall: both rays hit the same triangle with the same unflipped room normal.
                if (nFwd.dot(nRev) > btScalar(0.5))
                {
                    addAnchor(fwd.m_hitPointWorld, nFwd);
                    continue;
                }
                // Two-sided solid wall/divider: pick the room side using floor support and roomHint.
                const auto [bestPoint, bestNormal]
                    = chooseRoomSide(fwd.m_hitPointWorld, nFwd, rev.m_hitPointWorld, nRev);
                addAnchor(bestPoint, bestNormal);
            }
            else if (fwd.hasHit())
            {
                addAnchor(fwd.m_hitPointWorld, fwd.m_hitNormalWorld);
            }
            else
            {
                addAnchor(rev.m_hitPointWorld, rev.m_hitNormalWorld);
            }
        }
        return anchors;
    }

    std::vector<btVector3> PhysicsTaskScheduler::enforceWallAnchorsUnsafe(
        btRigidBody* body, const std::vector<AuthoredWallAnchor>& anchors, bool clampOutwardSpeed)
    {
        std::vector<btVector3> appliedNormals;
        if (!body || anchors.empty() || body->isStaticOrKinematicObject() || body->getInvMass() <= btScalar(0))
            return appliedNormals;
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        btTransform current = body->getWorldTransform();
        bool moved = false;
        for (const auto& anchor : anchors)
        {
            const btVector3& normal = anchor.roomNormal;
            const btVector3 origin = current.getOrigin();
            const btScalar depth = supportDepthAlong(body, current, -normal);
            const btScalar clearance = (origin - anchor.planePoint).dot(normal);
            const btScalar target = depth + btScalar(0.08);
            btScalar needed = target - clearance;
            if (needed <= btScalar(0.02))
            {
                if (clearance < depth + btScalar(1.5))
                    appliedNormals.push_back(normal);
                continue;
            }
            // Never shove the item through an opposing wall in a narrow alcove.
            const btVector3 safeStart = clearance > btScalar(0.2)
                ? origin : anchor.planePoint + normal * btScalar(0.2);
            const btScalar probeDist = std::max(btScalar(0.5),
                (origin + normal * (needed + depth) - safeStart).dot(normal));
            StaticWorldRay opp(safeStart, safeStart + normal * probeDist);
            mCollisionWorld->rayTest(safeStart, safeStart + normal * probeDist, opp);
            if (opp.hasHit())
            {
                const btScalar maxOriginClearance = (opp.m_hitPointWorld - anchor.planePoint).dot(normal) - depth - btScalar(0.05);
                needed = std::min(needed, std::max(btScalar(0), maxOriginClearance - clearance));
            }
            if (needed > btScalar(0.01))
            {
                current.setOrigin(origin + normal * needed);
                moved = true;
            }
            appliedNormals.push_back(normal);
        }
        if (moved)
        {
            body->setWorldTransform(current);
            body->setInterpolationWorldTransform(current);
            world->updateSingleAabb(body);
            if (auto* proxy = body->getBroadphaseHandle())
                world->getBroadphase()->getOverlappingPairCache()->cleanProxyFromPairs(proxy, world->getDispatcher());
        }
        if (!appliedNormals.empty())
        {
            btVector3 velocity = body->getLinearVelocity();
            bool velChanged = false;
            for (const btVector3& normal : appliedNormals)
            {
                const btScalar along = velocity.dot(normal);
                if (along < btScalar(0))
                {
                    velocity -= normal * along;
                    velChanged = true;
                }
                else if (clampOutwardSpeed && along > btScalar(160))
                {
                    velocity -= normal * (along - btScalar(160));
                    velChanged = true;
                }
            }
            if (clampOutwardSpeed && velocity.length2() > btScalar(450 * 450))
            {
                velocity = velocity.normalized() * btScalar(450);
                velChanged = true;
            }
            if (velChanged)
            {
                body->setLinearVelocity(velocity);
                body->setInterpolationLinearVelocity(velocity);
            }
            if (clampOutwardSpeed)
            {
                btVector3 ang = body->getAngularVelocity();
                if (ang.length2() > btScalar(64))
                {
                    ang = ang.normalized() * btScalar(8);
                    body->setAngularVelocity(ang);
                    body->setInterpolationAngularVelocity(ang);
                }
            }
        }
        return appliedNormals;
    }

    void PhysicsTaskScheduler::keepDynamicObjectsAboveFloorUnsafe(
        const std::vector<std::pair<btRigidBody*, btTransform>>& before)
    {
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        for (const auto& [body, previous] : before)
        {
            if (body->isStaticOrKinematicObject() || body->getInvMass() <= btScalar(0))
                continue;
            btTransform prevPose = previous;
            btTransform current = body->getWorldTransform();
            btVector3 from = prevPose.getOrigin();
            btVector3 to = current.getOrigin();
            btVector3 delta = to - from;
            btScalar dist2 = delta.length2();

            // Pass 0: if a sleeping prop was authored overlapping a single-sided wall and just
            // woke up (e.g. bumped by a neighbor book on a shelf), enforce its recorded room-side
            // wall plane immediately so Bullet cannot eject it out the back side into the void.
            // Also advance prevPose/from onto the room side of each enforced anchor plane;
            // otherwise Pass 1 would see a void->room segment crossing the wall and slam the
            // prop straight back out into the void.
            if (auto wallIt = mAuthoredWallAnchors.find(body); wallIt != mAuthoredWallAnchors.end())
            {
                if (body->isActive() || dist2 > btScalar(1e-6))
                {
                    const auto anchors = std::move(wallIt->second);
                    mAuthoredWallAnchors.erase(wallIt);
                    enforceWallAnchorsUnsafe(body, anchors, true);
                    current = body->getWorldTransform();
                    to = current.getOrigin();
                    for (const auto& anchor : anchors)
                    {
                        const btScalar depth = supportDepthAlong(body, prevPose, -anchor.roomNormal);
                        const btScalar prevClear = (from - anchor.planePoint).dot(anchor.roomNormal);
                        const btScalar targetClear = depth + btScalar(0.08);
                        if (prevClear < targetClear)
                            from += anchor.roomNormal * (targetClear - prevClear);
                    }
                    prevPose.setOrigin(from);
                    delta = to - from;
                    dist2 = delta.length2();
                }
            }

            if (dist2 <= btScalar(1e-8))
                continue;

            const auto projectOutOfPlane = [&](const btVector3& hitPoint, const btVector3& normal,
                                               btScalar supportDepth, bool crossedCenter, bool& rolledBack) {
                rolledBack = false;
                const btScalar clearance = (to - hitPoint).dot(normal);
                const btScalar targetClearance = supportDepth + btScalar(0.02);
                const btScalar needed = targetClearance - clearance;
                // Non-center projections must stay comfortably above normal contact margins so
                // resting/rocking props on uneven stone meshes never get pumped upward.
                if (!crossedCenter && needed <= btScalar(0.45))
                    return false;
                if (needed <= btScalar(1e-4))
                    return false;
                const btVector3 candidate = to + normal * needed;
                StaticWorldRay block(from, candidate);
                mCollisionWorld->rayTest(from, candidate, block);
                if (block.hasHit())
                {
                    if (!crossedCenter)
                        return false;
                    body->setWorldTransform(prevPose);
                    body->setInterpolationWorldTransform(prevPose);
                    btVector3 velocity = body->getLinearVelocity();
                    const btScalar inward = velocity.dot(normal);
                    if (inward < btScalar(0))
                        velocity -= normal * inward;
                    body->setLinearVelocity(velocity);
                    body->setInterpolationLinearVelocity(velocity);
                    body->setAngularVelocity(body->getAngularVelocity() * btScalar(0.72));
                    body->setInterpolationAngularVelocity(body->getAngularVelocity());
                    world->updateSingleAabb(body);
                    current = prevPose;
                    to = from;
                    rolledBack = true;
                    return true;
                }
                current.setOrigin(candidate);
                body->setWorldTransform(current);
                body->setInterpolationWorldTransform(current);
                btVector3 velocity = body->getLinearVelocity();
                const btScalar inward = velocity.dot(normal);
                if (inward < btScalar(0))
                    velocity -= normal * inward;
                body->setLinearVelocity(velocity);
                body->setInterpolationLinearVelocity(velocity);
                if (crossedCenter)
                {
                    body->setAngularVelocity(body->getAngularVelocity() * btScalar(0.72));
                    body->setInterpolationAngularVelocity(body->getAngularVelocity());
                }
                world->updateSingleAabb(body);
                to = candidate;
                return true;
            };

            // Pass 1: catch any center crossing a zero-thickness static triangle (table, shelf, floor, wall).
            // Iterate up to 3 times so corner impacts against two meeting walls or wall+floor cannot slip through.
            bool rolledBack = false;
            for (int iter = 0; iter < 3; ++iter)
            {
                const btVector3 seg = to - from;
                if (seg.length2() <= btScalar(1e-8))
                    break;
                StaticWorldRay crossRay(from, to);
                mCollisionWorld->rayTest(from, to, crossRay);
                if (!crossRay.hasHit())
                    break;
                const btVector3 normal = outwardRayNormal(crossRay.m_hitNormalWorld, seg);
                const btScalar depth = supportDepthAlong(body, current, -normal);
                if (!projectOutOfPlane(crossRay.m_hitPointWorld, normal, depth, true, rolledBack) || rolledBack)
                    break;
            }
            if (rolledBack)
                continue;

            delta = to - from;
            dist2 = delta.length2();
            if (dist2 <= btScalar(1e-8))
                continue;

            // Pass 2: catch deep leading-face penetration along travel direction before the center
            // gets close enough to flip a single-sided triangle normal on the next substep.
            const btVector3 dir = delta / btSqrt(dist2);
            const btScalar depthDir = supportDepthAlong(body, current, dir);
            StaticWorldRay leadRay(to, to + dir * depthDir);
            mCollisionWorld->rayTest(to, to + dir * depthDir, leadRay);
            if (leadRay.hasHit())
            {
                const btVector3 normal = outwardRayNormal(leadRay.m_hitNormalWorld, dir);
                const btScalar depth = supportDepthAlong(body, current, -normal);
                bool dummy = false;
                projectOutOfPlane(leadRay.m_hitPointWorld, normal, depth, false, dummy);
            }

            // Pass 3: thin items compressed vertically into a tabletop/shelf while sliding sideways.
            // Require meaningful downward motion so slowly rocking props on cobblestones are untouched.
            if (delta.z() < btScalar(-0.04) || body->getLinearVelocity().z() < btScalar(-15))
            {
                const btVector3 down(0, 0, -1);
                const btScalar depthDown = supportDepthAlong(body, current, down);
                StaticWorldRay floorRay(to, to + down * depthDown);
                mCollisionWorld->rayTest(to, to + down * depthDown, floorRay);
                if (floorRay.hasHit())
                {
                    const btVector3 normal = outwardRayNormal(floorRay.m_hitNormalWorld, down);
                    if (normal.z() > btScalar(0.5))
                    {
                        const btScalar depth = supportDepthAlong(body, current, -normal);
                        bool dummy = false;
                        projectOutOfPlane(floorRay.m_hitPointWorld, normal, depth, false, dummy);
                    }
                }
            }
        }
    }

    void PhysicsTaskScheduler::setWater(bool enabled, float height)
    {
        mWaterHeight.store(height, std::memory_order_relaxed);
        mWaterEnabled.store(enabled, std::memory_order_release);
    }

    void PhysicsTaskScheduler::trackDynamicProp(const Object& object, const btRigidBody* body)
    {
        // Resolve record data at registration, outside the substep loop.
        const auto& ptr = object.getPtr();
        const float density = MWWorld::propWaterDensity(
            ptr.getClass().getModel(ptr).value(), ptr.getCellRef().getRefId().toString());
        mDynamicTransforms.insert_or_assign(
            body, DynamicProp{ DynamicTransformHistory(body->getWorldTransform()), density });
    }

    void PhysicsTaskScheduler::applyWaterToDynamicPropsUnsafe(btScalar dt)
    {
        if (!mWaterEnabled.load(std::memory_order_acquire) || mDynamicTransforms.empty() || dt <= btScalar(0))
            return;
        const btScalar waterHeight = btScalar(mWaterHeight.load(std::memory_order_relaxed));
        btRigidBody* heldBody = nullptr;
        {
            std::lock_guard holdLock(mHoldStateMutex);
            heldBody = mHeldState.body;
        }
        constexpr btScalar gravity = btScalar(627.2);
        constexpr btScalar quadDrag = btScalar(0.0055);
        constexpr btScalar linearDrag = btScalar(2.6);
        constexpr btScalar angularDrag = btScalar(3.5);
        for (const auto& [constBody, prop] : mDynamicTransforms)
        {
            auto* body = const_cast<btRigidBody*>(constBody);
            if (!body || body == heldBody || !body->isActive() || body->isStaticOrKinematicObject())
                continue;
            const btScalar invMass = body->getInvMass();
            if (invMass <= btScalar(0))
                continue;
            btVector3 lo, hi;
            body->getCollisionShape()->getAabb(body->getWorldTransform(), lo, hi);
            const btScalar height = hi.z() - lo.z();
            const btScalar submerged = height > btScalar(1e-3)
                ? btClamped((waterHeight - lo.z()) / height, btScalar(0), btScalar(1))
                : (body->getWorldTransform().getOrigin().z() < waterHeight ? btScalar(1) : btScalar(0));
            if (submerged <= btScalar(0))
                continue;
            btVector3 linVel = body->getLinearVelocity();
            const btScalar speed = linVel.length();
            const btScalar quadScale = btScalar(1) / (btScalar(1) + quadDrag * speed * submerged * dt);
            linVel *= quadScale * btExp(-linearDrag * submerged * dt);
            body->setLinearVelocity(linVel);
            body->setAngularVelocity(body->getAngularVelocity() * btExp(-angularDrag * submerged * dt));
            // Apply buoyancy after drag so it balances Bullet gravity at rest.
            body->applyCentralImpulse(btVector3(0, 0, gravity * dt * submerged / (prop.waterDensity * invMass)));
        }
    }

    void PhysicsTaskScheduler::settleDynamicPropsUnsafe(btScalar dt)
    {
        if (mDynamicTransforms.empty() || dt <= btScalar(0))
            return;
        if (mPropSettle.empty() && std::none_of(mDynamicTransforms.begin(), mDynamicTransforms.end(),
                [](const auto& entry) { return entry.first && entry.first->isActive()
                    && !entry.first->isStaticOrKinematicObject(); }))
            return;
        auto* dispatcher = mCollisionWorld ? mCollisionWorld->getDispatcher() : nullptr;
        if (!dispatcher)
            return;
        btRigidBody* heldBody = nullptr;
        {
            std::lock_guard holdLock(mHoldStateMutex);
            heldBody = mHeldState.body;
        }
        std::unordered_set<const btRigidBody*> supported;
        std::unordered_set<const btRigidBody*> levelSupport;
        const int numManifolds = dispatcher->getNumManifolds();
        for (int i = 0; i < numManifolds; ++i)
        {
            const auto* manifold = dispatcher->getManifoldByIndexInternal(i);
            if (!manifold || manifold->getNumContacts() <= 0)
                continue;
            const auto* b0 = manifold->getBody0();
            const auto* b1 = manifold->getBody1();
            const auto* r0 = btRigidBody::upcast(b0);
            const auto* r1 = btRigidBody::upcast(b1);
            const bool dyn0 = r0 && r0 != heldBody && mDynamicTransforms.contains(r0);
            const bool dyn1 = r1 && r1 != heldBody && mDynamicTransforms.contains(r1);
            if (!dyn0 && !dyn1)
                continue;
            for (int c = 0; c < manifold->getNumContacts(); ++c)
            {
                const auto& pt = manifold->getContactPoint(c);
                if (pt.getDistance() > btScalar(0.25))
                    continue;
                if (dyn0 && b1 && b1->getBroadphaseHandle()
                    && (b1->getBroadphaseHandle()->m_collisionFilterGroup & CollisionType_Actor) == 0)
                {
                    // m_normalWorldOnB points from B toward A (the direction supporting A).
                    if (pt.m_normalWorldOnB.z() > btScalar(0.45))
                        supported.insert(r0);
                    if (pt.m_normalWorldOnB.z() > btScalar(.999))
                        levelSupport.insert(r0);
                }
                if (dyn1 && b0 && b0->getBroadphaseHandle()
                    && (b0->getBroadphaseHandle()->m_collisionFilterGroup & CollisionType_Actor) == 0)
                {
                    if (-pt.m_normalWorldOnB.z() > btScalar(0.45))
                        supported.insert(r1);
                    if (-pt.m_normalWorldOnB.z() > btScalar(.999))
                        levelSupport.insert(r1);
                }
            }
        }

        for (const auto& [constBody, history] : mDynamicTransforms)
        {
            auto* body = const_cast<btRigidBody*>(constBody);
            if (!body || body == heldBody || body->isStaticOrKinematicObject() || body->getInvMass() <= btScalar(0)
                || !body->isInWorld())
                continue;
            if (!body->isActive())
            {
                mPropSettle.erase(body);
                continue;
            }
            if (!supported.contains(body))
            {
                if (auto it = mPropSettle.find(body); it != mPropSettle.end())
                {
                    it->second.airTime += float(dt);
                    const btScalar vz = std::abs(body->getLinearVelocity().z());
                    if (it->second.airTime > 0.22f || vz > btScalar(65))
                        mPropSettle.erase(it);
                }
                continue;
            }
            // A slope can sustain rolling/sliding indefinitely. Let the actual
            // hull and contact friction decide that motion, without a rest timer.
            if (!levelSupport.contains(body))
            {
                mPropSettle.erase(body);
                continue;
            }
            btVector3 linVel = body->getLinearVelocity();
            btVector3 angVel = body->getAngularVelocity();
            const btScalar linSpeed = linVel.length();
            const btScalar angSpeed = angVel.length();
            const btTransform& pose = body->getWorldTransform();
            auto [it, inserted] = mPropSettle.try_emplace(body, PropSettleState{ pose, 0.f, 0.f, 0.f });
            auto& st = it->second;
            st.airTime = 0.f;
            if (inserted)
                continue;
            const btScalar posErr = (pose.getOrigin() - st.anchorPose.getOrigin()).length();
            const bool boundedRotation
                = std::abs(pose.getRotation().dot(st.anchorPose.getRotation())) > btScalar(.9992);
            // Paper-thin convex hulls (e.g. bonemold bolt) can micro-chatter axially in place
            // without translating across a level floor. Treat a stationary COM on level ground
            // as bounded too, while any genuinely rolling/sliding item moves past 1u quickly.
            const bool pinnedChatter = posErr < btScalar(1.0) && linSpeed < btScalar(12) && angSpeed < btScalar(8);
            const bool boundedRock = posErr < btScalar(4.5) && boundedRotation && angSpeed < btScalar(3.5);
            if (linSpeed < btScalar(40) && std::abs(linVel.z()) < btScalar(35) && (boundedRock || pinnedChatter))
            {
                st.rockTime += float(dt);
                // Observe a bounded pose before damping: smooth rolling must
                // not be mistaken for rocking just because its speed is low.
                if (st.rockTime < .35f)
                    continue;
                // Progressive contact-gated damping stops curved bows, books, thin blades,
                // and arrows from rocking or micro-jittering endlessly on level stone floors.
                const float ramp = std::clamp(st.rockTime / 0.8f, 0.f, 1.f);
                const btScalar linRate = btScalar(2.8f + 6.5f * ramp);
                const btScalar angRate = btScalar(4.2f + 9.5f * ramp);
                linVel *= btExp(-linRate * dt);
                angVel *= btExp(-angRate * dt);
                body->setLinearVelocity(linVel);
                body->setAngularVelocity(angVel);
                body->setInterpolationLinearVelocity(linVel);
                body->setInterpolationAngularVelocity(angVel);

                const btScalar newLin = linVel.length();
                const btScalar newAng = angVel.length();
                if (posErr < btScalar(1.5) && newLin < btScalar(10) && newAng < btScalar(0.55))
                    st.stillTime += float(dt);
                else
                    st.stillTime = std::max(0.f, st.stillTime - float(dt) * 0.5f);

                if (st.stillTime >= 0.45f
                    || (st.rockTime >= 1.6f && newLin < btScalar(24) && newAng < btScalar(1.5))
                    || (pinnedChatter && st.rockTime >= 2.0f && newLin < btScalar(8) && newAng < btScalar(4.5)))
                {
                    body->setLinearVelocity(btVector3(0, 0, 0));
                    body->setAngularVelocity(btVector3(0, 0, 0));
                    body->setInterpolationLinearVelocity(btVector3(0, 0, 0));
                    body->setInterpolationAngularVelocity(btVector3(0, 0, 0));
                    body->clearForces();
                    body->setDeactivationTime(btScalar(0));
                    body->setActivationState(ISLAND_SLEEPING);
                    mPropSettle.erase(it);
                }
            }
            else
            {
                st.anchorPose = pose;
                st.stillTime = 0.f;
                st.rockTime = 0.f;
            }
        }
    }

    void PhysicsTaskScheduler::separateRagdollIslandsUnsafe(btScalar dt)
    {
        struct Contact
        {
            btRigidBody* a;
            btRigidBody* b;
            btVector3 normal;
            btScalar depth;
        };
        std::vector<Contact> contacts;
        auto* dispatcher = mCollisionWorld->getDispatcher();
        for (int i = 0; i < dispatcher->getNumManifolds(); ++i)
        {
            const auto* manifold = dispatcher->getManifoldByIndexInternal(i);
            auto* a = const_cast<btRigidBody*>(btRigidBody::upcast(manifold->getBody0()));
            auto* b = const_cast<btRigidBody*>(btRigidBody::upcast(manifold->getBody1()));
            if (!a || !b || !mRagdollTransforms.contains(a) || !mRagdollTransforms.contains(b)
                || !a->hasContactResponse() || !b->hasContactResponse() || (!a->isActive() && !b->isActive()))
                continue;
            const auto* holderA = static_cast<const PtrHolder*>(a->getUserPointer());
            const auto* holderB = static_cast<const PtrHolder*>(b->getUserPointer());
            if (!holderA || !holderB || holderA->getPtr() == holderB->getPtr())
                continue;
            for (int c = 0; c < manifold->getNumContacts(); ++c)
            {
                const auto& point = manifold->getContactPoint(c);
                if (point.getDistance() < btScalar(-1))
                    contacts.push_back({ a, b, point.m_normalWorldOnB, -point.getDistance() });
            }
        }
        if (contacts.empty())
            return;
        static const bool auditEnabled = std::getenv("BRUTAL_RAGDOLL_PROJECTION_AUDIT") != nullptr;
        static thread_local unsigned auditStep = 0;
        const bool audit = auditEnabled && (++auditStep % 120 == 0);
        std::sort(
            contacts.begin(), contacts.end(), [](const Contact& a, const Contact& b) { return a.depth > b.depth; });

        // A pile can have many contact points for the same two fragments.
        // Index surviving joints once, then visit each involved island once.
        // Keep this local to the substep so cuts never leave stale links.
        std::unordered_multimap<btRigidBody*, btRigidBody*> neighbours;
        neighbours.reserve(2 * mRagdollConstraints.size());
        for (auto* joint : mRagdollConstraints)
        {
            auto* a = &joint->getRigidBodyA();
            auto* b = &joint->getRigidBodyB();
            neighbours.emplace(a, b);
            neighbours.emplace(b, a);
        }
        struct Island
        {
            std::vector<btRigidBody*> bodies;
            std::vector<btVector3> surfaces;
            btScalar inverseMass = 0;
            btVector3 center{ 0, 0, 0 };
            btVector3 velocity{ 0, 0, 0 };
            bool moved = false;

            bool blocked(const btVector3& direction) const
            {
                return inverseMass == 0 || std::any_of(surfaces.begin(), surfaces.end(),
                    [&](const btVector3& normal) { return direction.dot(normal) < btScalar(-.05); });
            }
        };
        std::unordered_map<const btCollisionObject*, Island*> owners;
        std::deque<Island> islands; // owners keeps pointers across emplace_back
        const auto collect = [&](btRigidBody* seed) {
            if (owners.contains(seed))
                return;
            auto& island = islands.emplace_back();
            owners.emplace(seed, &island);
            island.bodies.push_back(seed);
            btScalar mass = 0;
            bool held = false;
            for (std::size_t next = 0; next < island.bodies.size(); ++next)
            {
                auto* body = island.bodies[next];
                held |= body->isStaticOrKinematicObject() || body->getInvMass() <= 0;
                if (body->getInvMass() > 0)
                {
                    const btScalar bodyMass = btScalar(1) / body->getInvMass();
                    mass += bodyMass;
                    island.center += body->getCenterOfMassPosition() * bodyMass;
                    island.velocity += body->getLinearVelocity() * bodyMass;
                }
                const auto [first, last] = neighbours.equal_range(body);
                for (auto it = first; it != last; ++it)
                    if (owners.emplace(it->second, &island).second)
                        island.bodies.push_back(it->second);
            }
            if (!held && mass > 0)
                island.inverseMass = btScalar(1) / mass;
            if (mass > 0)
            {
                island.center /= mass;
                island.velocity /= mass;
            }
        };
        for (const auto& contact : contacts)
        {
            collect(contact.a);
            collect(contact.b);
        }

        // Confirm static normals once. Triangle edges can produce a
        // horizontal ghost normal on flat floors. Each island moves at most
        // once, so its original normals remain valid until then.
        for (int i = 0; i < dispatcher->getNumManifolds(); ++i)
        {
            const auto* manifold = dispatcher->getManifoldByIndexInternal(i);
            const auto* a = manifold->getBody0();
            const auto* b = manifold->getBody1();
            const bool ownsA = b->isStaticOrKinematicObject();
            const auto* other = ownsA ? b : a;
            const auto* proxy = other->getBroadphaseHandle();
            if (!a->hasContactResponse() || !b->hasContactResponse() || !other->isStaticOrKinematicObject()
                || !proxy || !(proxy->m_collisionFilterGroup
                    & (CollisionType_World | CollisionType_HeightMap | CollisionType_Door))
                || !(proxy->m_collisionFilterMask & CollisionType_Dynamic))
                continue;
            const auto* body = ownsA ? a : b;
            const auto owner = owners.find(body);
            if (owner == owners.end() || owner->second->inverseMass == 0)
                continue;
            for (int c = 0; c < manifold->getNumContacts(); ++c)
            {
                const auto& point = manifold->getContactPoint(c);
                if (point.getDistance() > btScalar(.5))
                    continue;
                const auto from = body->getWorldTransform().getOrigin();
                const auto surface = ownsA ? point.getPositionWorldOnB() : point.getPositionWorldOnA();
                btVector3 travel = surface - from;
                if (travel.length2() < btScalar(1e-6))
                    continue;
                travel += travel.normalized() * btScalar(2);
                StaticWorldRay ray(from, from + travel);
                mCollisionWorld->rayTest(from, from + travel, ray);
                if (ray.hasHit())
                    owner->second->surfaces.push_back(outwardRayNormal(ray.m_hitNormalWorld, travel));
            }
        }
        const auto shift = [&](Island& island, const btVector3& delta, const btVector3& velocityChange) {
            island.moved = true;
            for (auto* body : island.bodies)
            {
                auto transform = body->getWorldTransform();
                transform.getOrigin() += delta;
                body->setWorldTransform(transform);
                body->setInterpolationWorldTransform(transform);
                body->setLinearVelocity(body->getLinearVelocity() + velocityChange);
                body->activate(true);
                mCollisionWorld->updateSingleAabb(body);
            }
        };
        for (const auto& contact : contacts)
        {
            auto& a = *owners.at(contact.a);
            auto& b = *owners.at(contact.b);
            if (a.moved || b.moved)
                continue;
            btVector3 normal = contact.normal;
            if (a.blocked(btVector3(0, 0, -1)) && b.blocked(btVector3(0, 0, -1)))
            {
                // Two interleaved bodies already on the floor cannot unhook by
                // lifting alternating limbs. Clear them along the floor using
                // their stable whole-island centres instead of a changing toe
                // contact normal; real falling bodies can still stack vertically.
                normal = a.center - b.center;
                normal.setZ(0);
                if (normal.length2() < btScalar(.01))
                    normal = btVector3(1, 0, 0);
                else
                    normal.normalize();
            }
            const btScalar wa = a.blocked(normal) ? btScalar(0) : a.inverseMass;
            const btScalar wb = b.blocked(-normal) ? btScalar(0) : b.inverseMass;
            if (audit)
                Log(Debug::Info) << "RagdollProjection depth=" << contact.depth << " parts=" << a.bodies.size() << "/"
                                 << b.bodies.size() << " weights=" << wa << "/" << wb << " normal=" << normal.x() << ","
                                 << normal.y() << "," << normal.z() << " centres=" << a.center.x() << ","
                                 << a.center.y() << "," << a.center.z() << "/" << b.center.x() << "," << b.center.y()
                                 << "," << b.center.z() << " speeds=" << a.velocity.length() << "/"
                                 << b.velocity.length();
            if (wa + wb <= 0)
                continue;
            // Severe spawn overlaps need faster separation before more bodies
            // land on the pile. Keep ordinary corrections at 60 units/s. Joint offsets,
            // orientation and spin are preserved. Cancel only inward relative
            // COM velocity with one mass-weighted, inelastic normal impulse so
            // gravity cannot accumulate unseen speed during upward correction.
            // Floor/wall support receives the blocked half of that impulse.
            const btScalar rate = btClamped(contact.depth * btScalar(6), btScalar(60), btScalar(180));
            const btScalar distance = btMin(contact.depth - btScalar(.5), dt * rate);
            const btScalar approach = btMin(btScalar(0), (a.velocity - b.velocity).dot(normal));
            if (wa > 0)
                shift(a, normal * (distance * wa / (wa + wb)), normal * (-approach * wa / (wa + wb)));
            if (wb > 0)
                shift(b, -normal * (distance * wb / (wa + wb)), normal * (approach * wb / (wa + wb)));
        }
    }

    void PhysicsTaskScheduler::sanitizeRagdollSpawnUnsafe(const std::vector<btRigidBody*>& bodies,
        const std::vector<btTypedConstraint*>& constraints, const btVector3& safeAnchor)
    {
        if (bodies.empty())
            return;
        btVector3 anchor = safeAnchor;
        const auto clearPlane = [&](const btVector3& planePoint, const btVector3& normal,
            btScalar clearance = btScalar(2)) {
            btScalar minimum = BT_LARGE_FLOAT;
            for (const auto* body : bodies)
            {
                const auto* shape = body->getCollisionShape();
                const auto& transform = body->getWorldTransform();
                btVector3 support;
                if (shape->isConvex())
                {
                    const btVector3 localNormal = transform.getBasis().transpose() * normal;
                    support = transform * static_cast<const btConvexShape*>(shape)->localGetSupportingVertex(-localNormal);
                }
                else if (shape->isCompound())
                {
                    const auto* comp = static_cast<const btCompoundShape*>(shape);
                    btScalar bestProj = BT_LARGE_FLOAT;
                    support = transform.getOrigin();
                    for (int ci = 0; ci < comp->getNumChildShapes(); ++ci)
                    {
                        const auto* child = comp->getChildShape(ci);
                        if (!child || !child->isConvex())
                            continue;
                        const btTransform childTr = transform * comp->getChildTransform(ci);
                        const btVector3 localNormal = childTr.getBasis().transpose() * normal;
                        const btVector3 cand
                            = childTr * static_cast<const btConvexShape*>(child)->localGetSupportingVertex(-localNormal);
                        const btScalar proj = (cand - planePoint).dot(normal);
                        if (proj < bestProj)
                        {
                            bestProj = proj;
                            support = cand;
                        }
                    }
                }
                else
                {
                    btVector3 lo, hi;
                    shape->getAabb(transform, lo, hi);
                    support = btVector3(normal.x() >= 0 ? lo.x() : hi.x(),
                        normal.y() >= 0 ? lo.y() : hi.y(), normal.z() >= 0 ? lo.z() : hi.z());
                }
                minimum = std::min(minimum, (support - planePoint).dot(normal));
            }
            // CCD spheres only protect the center's trajectory: an extended
            // calf/forearm capsule can still penetrate a wall by its full length.
            // Clear the real shapes together, keeping all joint/skin offsets.
            const btScalar distance = std::max(btScalar(0), clearance - minimum);
            if (distance <= btScalar(1e-4))
                return;
            // Do not shove already-clear parts through an opposing wall in a
            // narrow corridor or doorway. Clamp travel to safe clearance.
            btScalar allowed = distance;
            for (const auto* body : bodies)
            {
                const btVector3 from = body->getWorldTransform().getOrigin();
                if ((from - planePoint).dot(normal) <= btScalar(1e-4))
                    continue;
                const btVector3 to = from + normal * allowed;
                if ((to - from).length2() <= btScalar(1e-8))
                    break;
                StaticWorldRay path(from, to);
                mCollisionWorld->rayTest(from, to, path);
                if (path.hasHit())
                {
                    const btScalar radius = std::max(body->getCcdSweptSphereRadius(), btScalar(2));
                    const btScalar safeTravel = std::max(btScalar(0),
                        (path.m_hitPointWorld - from).dot(normal) - radius);
                    allowed = std::min(allowed, safeTravel);
                    if (allowed <= btScalar(1e-4))
                        return;
                }
            }
            const btVector3 shift = normal * allowed;
            anchor += shift;
            for (auto* body : bodies)
            {
                btTransform t = body->getWorldTransform();
                t.setOrigin(t.getOrigin() + shift);
                body->setWorldTransform(t);
                body->setInterpolationWorldTransform(t);
            }
        };
        // 1. If the root body itself spawned across a thin wall from the actor's standing center,
        // shift the entire ragdoll back onto the room side before Bullet solves any contacts.
        const btVector3 rootOrigin = bodies.front()->getWorldTransform().getOrigin();
        if ((rootOrigin - safeAnchor).length2() > btScalar(1e-4))
        {
            StaticWorldRay rootRay(safeAnchor, rootOrigin);
            mCollisionWorld->rayTest(safeAnchor, rootOrigin, rootRay);
            if (rootRay.hasHit())
            {
                const btVector3 normal = outwardRayNormal(rootRay.m_hitNormalWorld, rootOrigin - safeAnchor);
                clearPlane(rootRay.m_hitPointWorld, normal);
            }
        }
        // A center-only limb correction separates the existing joint pivots;
        // Bullet then turns that artificial gap into a large ERP launch. Move
        // the complete island instead, preserving every authored joint/skin
        // offset and both baseline/enhanced constraint frames. Clearance can
        // move a corpse away from the wall by an outstretched limb's length.
        for (auto* constraint : constraints)
        {
            const auto& parent = constraint->getRigidBodyA();
            const auto& child = constraint->getRigidBodyB();
            const btVector3 pOrigin = parent.getWorldTransform().getOrigin();
            const btVector3 cOrigin = child.getWorldTransform().getOrigin();
            if ((cOrigin - pOrigin).length2() <= btScalar(1e-4))
                continue;
            StaticWorldRay ray(pOrigin, cOrigin);
            mCollisionWorld->rayTest(pOrigin, cOrigin, ray);
            if (!ray.hasHit())
                continue;
            const btVector3 normal = outwardRayNormal(ray.m_hitNormalWorld, cOrigin - pOrigin);
            // A finite obstacle (crate, doorframe, pillar, stair riser) can have
            // a side face whose infinite plane cuts behind the standing actor.
            // Only shift the full body against planes on the far side of anchor.
            if ((anchor - ray.m_hitPointWorld).dot(normal) <= btScalar(0))
                continue;
            clearPlane(ray.m_hitPointWorld, normal);
        }
        // 3. Lift ragdolls whose lower hulls (e.g. low quadruped bellies/flippers) spawn
        // penetrating the floor while their bone centers sit above it. Without split impulse,
        // even a few units of initial floor penetration converts into a violent ERP rebound.
        btScalar floorPenetration = 0;
        btVector3 bestFloorNormal(0, 0, 1);
        for (const auto* body : bodies)
        {
            const btTransform& tr = body->getWorldTransform();
            const btVector3 origin = tr.getOrigin();
            const auto* shape = body->getCollisionShape();
            btVector3 lo, hi;
            shape->getAabb(tr, lo, hi);
            if (lo.z() >= origin.z() - btScalar(0.5))
                continue;
            StaticWorldRay downRay(origin, btVector3(origin.x(), origin.y(), lo.z() - btScalar(2)));
            mCollisionWorld->rayTest(downRay.m_rayFromWorld, downRay.m_rayToWorld, downRay);
            if (!downRay.hasHit() || downRay.m_hitNormalWorld.z() <= btScalar(0.5))
                continue;
            const btVector3 n = downRay.m_hitNormalWorld.normalized();
            btScalar minProj = BT_LARGE_FLOAT;
            if (shape->isConvex())
            {
                const btVector3 sup = tr * static_cast<const btConvexShape*>(shape)->localGetSupportingVertex(
                    tr.getBasis().transpose() * (-n));
                minProj = (sup - downRay.m_hitPointWorld).dot(n);
            }
            else if (shape->isCompound())
            {
                const auto* comp = static_cast<const btCompoundShape*>(shape);
                for (int ci = 0; ci < comp->getNumChildShapes(); ++ci)
                {
                    const auto* ch = comp->getChildShape(ci);
                    if (!ch || !ch->isConvex())
                        continue;
                    const btTransform ctr = tr * comp->getChildTransform(ci);
                    const btVector3 sup = ctr * static_cast<const btConvexShape*>(ch)->localGetSupportingVertex(
                        ctr.getBasis().transpose() * (-n));
                    minProj = std::min(minProj, (sup - downRay.m_hitPointWorld).dot(n));
                }
            }
            else
                minProj = lo.z() - downRay.m_hitPointWorld.z();
            if (minProj < btScalar(-0.5) && -minProj > floorPenetration)
            {
                floorPenetration = -minProj;
                bestFloorNormal = n;
            }
        }
        if (floorPenetration > btScalar(0.5))
        {
            // Correct only the measured local penetration. A foot on a lower
            // stair must not be lifted to another limb's infinite floor plane.
            btScalar lift = std::min(floorPenetration + btScalar(.5), btScalar(12));
            for (const auto* body : bodies)
            {
                const auto from = body->getWorldTransform().getOrigin();
                StaticWorldRay ceiling(from, from + bestFloorNormal * (lift + btScalar(2)));
                mCollisionWorld->rayTest(ceiling.m_rayFromWorld, ceiling.m_rayToWorld, ceiling);
                if (ceiling.hasHit())
                    lift = std::min(lift, std::max(btScalar(0),
                        (ceiling.m_hitPointWorld - from).dot(bestFloorNormal) - btScalar(2)));
            }
            for (auto* body : bodies)
            {
                auto transform = body->getWorldTransform();
                transform.getOrigin() += bestFloorNormal * lift;
                body->setWorldTransform(transform);
                body->setInterpolationWorldTransform(transform);
            }
        }
    }

    void PhysicsTaskScheduler::keepRagdollsOutOfStaticWorldUnsafe(
        const std::unordered_map<btRigidBody*, btTransform>& before)
    {
        if (before.empty())
            return;
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        const auto connectedBodies = [&](btRigidBody* seed) {
            std::vector<btRigidBody*> island{ seed };
            island.reserve(11);
            for (std::size_t next = 0; next < island.size(); ++next)
                for (auto* constraint : mRagdollConstraints)
                {
                    auto* a = &constraint->getRigidBodyA();
                    auto* b = &constraint->getRigidBodyB();
                    auto* other = a == island[next] ? b : b == island[next] ? a : nullptr;
                    if (other && std::find(island.begin(), island.end(), other) == island.end())
                        island.push_back(other);
                }
            return island;
        };
        const auto movableIsland = [&](const auto& island) {
            return std::all_of(island.begin(), island.end(), [&](const auto* body) {
                return !body->isStaticOrKinematicObject() && body->getInvMass() > btScalar(0)
                    && before.contains(const_cast<btRigidBody*>(body));
            });
        };
        const auto translateIsland = [&](btRigidBody* seed, const btVector3& shift,
                                         const btVector3& planePoint, const btVector3& normal) {
            if (shift.length2() <= btScalar(1e-8))
                return;
            const auto island = connectedBodies(seed);
            if (!movableIsland(island))
                return;
            // Escape the crossed plane without moving the already-clear part
            // of the body through another wall in a narrow corner.
            const bool obstructed = std::any_of(island.begin(), island.end(), [&](const auto* body) {
                const btVector3 from = body->getWorldTransform().getOrigin();
                if ((from - planePoint).dot(normal) <= btScalar(1e-4))
                    return false;
                StaticWorldRay path(from, from + shift);
                mCollisionWorld->rayTest(from, from + shift, path);
                return path.hasHit();
            });
            if (obstructed)
                return;
            for (auto* body : island)
            {
                // Preserve the current articulated pose and tangential motion.
                // A whole-pose rollback on every contact can freeze a falling
                // body against a wall before it has a chance to fold/settle.
                btTransform pose = body->getWorldTransform();
                pose.setOrigin(pose.getOrigin() + shift);
                body->setWorldTransform(pose);
                body->setInterpolationWorldTransform(pose);
                btVector3 velocity = body->getLinearVelocity();
                const btScalar inward = velocity.dot(normal);
                if (inward < btScalar(0))
                    velocity -= normal * inward;
                body->setLinearVelocity(velocity);
                body->setInterpolationLinearVelocity(velocity);
                world->updateSingleAabb(body);
            }
        };
        // Pass 1: catch a center crossing a zero-thickness static surface.
        for (const auto& [body, previous] : before)
        {
            if (body->isStaticOrKinematicObject() || body->getInvMass() <= btScalar(0))
                continue;
            const btVector3 from = previous.getOrigin();
            const btVector3 to = body->getWorldTransform().getOrigin();
            if ((to - from).length2() <= btScalar(1e-6))
                continue;
            StaticWorldRay ray(from, to);
            mCollisionWorld->rayTest(from, to, ray);
            if (ray.hasHit())
            {
                const btVector3 normal = outwardRayNormal(ray.m_hitNormalWorld, to - from);
                const btScalar radius = std::max(body->getCcdSweptSphereRadius(), btScalar(2));
                const btScalar margin = std::min(radius,
                    std::max(btScalar(0), (from - ray.m_hitPointWorld).dot(normal)));
                const btVector3 shift = normal * std::max(btScalar(0),
                    margin - (to - ray.m_hitPointWorld).dot(normal));
                translateIsland(body, shift, ray.m_hitPointWorld, normal);
            }
        }
        // Pass 2 also repairs an existing straddle (e.g. an old save/held pose).
        for (auto* constraint : mRagdollConstraints)
        {
            auto& parent = constraint->getRigidBodyA();
            auto& child = constraint->getRigidBodyB();
            if ((!parent.isActive() && !child.isActive())
                || parent.isStaticOrKinematicObject() || child.isStaticOrKinematicObject()
                || parent.getInvMass() <= btScalar(0) || child.getInvMass() <= btScalar(0))
                continue;
            const auto itA = before.find(&parent);
            const auto itB = before.find(&child);
            if (itA == before.end() || itB == before.end())
                continue;
            const btVector3 pNow = parent.getWorldTransform().getOrigin();
            const btVector3 cNow = child.getWorldTransform().getOrigin();
            if ((cNow - pNow).length2() <= btScalar(1e-6))
                continue;
            StaticWorldRay nowRay(pNow, cNow);
            mCollisionWorld->rayTest(pNow, cNow, nowRay);
            if (!nowRay.hasHit())
                continue;
            const btVector3 normal = outwardRayNormal(nowRay.m_hitNormalWorld, cNow - pNow);
            const btScalar radius = std::max(child.getCcdSweptSphereRadius(), btScalar(2));
            const btVector3 shift = normal * std::max(btScalar(0),
                radius - (cNow - nowRay.m_hitPointWorld).dot(normal));
            // Apply this also to historical straddles instead of permanently
            // trusting an already-invalid previous parent/child ray.
            translateIsland(&parent, shift, nowRay.m_hitPointWorld, normal);
        }
    }

    void PhysicsTaskScheduler::addReleasedObject(
        const std::shared_ptr<Object>& object, const std::vector<osg::Vec3f>& vertices, float mass)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        object->commitPositionChange();
        auto* old = object->getCollisionObject();
        if (btRigidBody::upcast(old))
            throw std::runtime_error("Released equipment registered twice");
        mCollisionObjects.erase(old);
        world->removeCollisionObject(old);
        object->makeReleasedDynamic(mass, vertices, osg::Vec3f(), osg::Vec3f());
        auto* body = btRigidBody::upcast(object->getCollisionObject());
        // Loose equipment follows the ragdoll's actor-filter policy. Kinematic
        // actor sweeps must not treat its moving hull as an immovable wall.
        // World/dynamic contacts and ordinary physical ray queries stay enabled.
        world->addRigidBody(body, CollisionType_World | CollisionType_Dynamic,
            CollisionType_World | CollisionType_Dynamic | CollisionType_Door | CollisionType_HeightMap
                | CollisionType_Projectile | CollisionType_CameraOnly);
        mCollisionObjects.insert(body);
        mDynamicObjects.emplace_back(object);
        trackDynamicProp(*object, body);
    }

    void PhysicsTaskScheduler::setReleasedObjectMotion(const std::shared_ptr<Object>& object,
        const osg::Vec3f& linear, const osg::Vec3f& angular, const std::vector<btRigidBody*>& gripBodies)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* body = btRigidBody::upcast(object->getCollisionObject());
        if (!body)
            throw std::runtime_error("Released equipment has no rigid body");
        if (object->commitPositionChange())
            resetDynamicObjectHistory(*object);
        const auto omega = Misc::Convert::toBullet(angular);
        const auto offset = body->getWorldTransform().getOrigin() - object->getTransform().getOrigin();
        const auto velocity = Misc::Convert::toBullet(linear) + omega.cross(offset);
        for (int axis = 0; axis < 3; ++axis)
            if (!std::isfinite(velocity[axis]) || !std::isfinite(omega[axis]))
                throw std::runtime_error("Non-finite released equipment motion");
        if (velocity.length2() > 2000.f * 2000.f || omega.length2() > 200.f * 200.f)
            throw std::runtime_error("Released equipment motion exceeds numeric bound");
        // A hand knocked down mid-swing moves at up to ~1200 units/s and 24 rad/s; at that speed a
        // dropped sword flew over the arena wall. It keeps its direction at a few metres' flight.
        constexpr btScalar maxSpin = 12.f, maxSpeed = 400.f;
        btVector3 spin = omega;
        if (spin.length() > maxSpin)
            spin *= maxSpin / spin.length();
        btVector3 launch = Misc::Convert::toBullet(linear) + spin.cross(offset);
        if (launch.length() > maxSpeed)
            launch *= maxSpeed / launch.length();
        body->setLinearVelocity(launch);
        body->setAngularVelocity(spin);
        body->setInterpolationLinearVelocity(launch);
        body->setInterpolationAngularVelocity(spin);
        body->activate(true);
        mReleasedGripPairs.reserve(mReleasedGripPairs.size() + gripBodies.size());
        for (auto* grip : gripBodies)
            if (grip && releasedGripOverlaps(*mCollisionWorld, body, grip))
            {
                body->setIgnoreCollisionCheck(grip, true);
                grip->setIgnoreCollisionCheck(body, true);
                mReleasedGripPairs.push_back({ body, grip });
                invalidateReleasedPairs(*mCollisionWorld, grip);
            }
        invalidateReleasedPairs(*mCollisionWorld, body);
    }

    void PhysicsTaskScheduler::clearReleasedGripPairs(btCollisionObject* removed)
    {
        for (auto it = mReleasedGripPairs.begin(); it != mReleasedGripPairs.end();)
            if (it->item == removed || it->grip == removed)
            {
                it->item->setIgnoreCollisionCheck(it->grip, false);
                it->grip->setIgnoreCollisionCheck(it->item, false);
                invalidateReleasedPairs(*mCollisionWorld, it->item);
                invalidateReleasedPairs(*mCollisionWorld, it->grip);
                it = mReleasedGripPairs.erase(it);
            }
            else
                ++it;
    }

    void PhysicsTaskScheduler::updateReleasedGripPairs()
    {
        for (auto it = mReleasedGripPairs.begin(); it != mReleasedGripPairs.end();)
            if (!releasedGripOverlaps(*mCollisionWorld, it->item, it->grip))
            {
                it->item->setIgnoreCollisionCheck(it->grip, false);
                it->grip->setIgnoreCollisionCheck(it->item, false);
                invalidateReleasedPairs(*mCollisionWorld, it->item);
                invalidateReleasedPairs(*mCollisionWorld, it->grip);
                it = mReleasedGripPairs.erase(it);
            }
            else
                ++it;
    }

    namespace
    {
        constexpr int sGrabHeldGroup = CollisionType_World | CollisionType_Dynamic;
        constexpr int sGrabHeldMask = CollisionType_World | CollisionType_Dynamic | CollisionType_Door
            | CollisionType_HeightMap | CollisionType_Projectile | CollisionType_CameraOnly;
        constexpr int sGrabNormalMask = sGrabHeldMask | CollisionType_Actor;
        constexpr int sRagdollMask = CollisionType_World | CollisionType_Door | CollisionType_HeightMap
            | CollisionType_Dynamic | CollisionType_Projectile | CollisionType_CameraOnly | CollisionType_Actor;

        void setGrabCollisionFilter(btDiscreteDynamicsWorld* world, btRigidBody* body, int group, int mask)
        {
            if (!world || !body)
                return;
            if (body->getBroadphaseProxy())
                world->removeRigidBody(body);
            world->addRigidBody(body, group, mask);
        }

        void restoreGrabDynamics(btDiscreteDynamicsWorld* world, btRigidBody* body, float mass, bool ragdoll)
        {
            if (!ragdoll)
            {
                if (auto* obj = dynamic_cast<Object*>(static_cast<PtrHolder*>(body->getUserPointer())))
                    obj->restoreDynamicProperties(mass);
                else
                {
                    btVector3 inertia(0, 0, 0);
                    body->getCollisionShape()->calculateLocalInertia(mass, inertia);
                    body->setMassProps(mass, inertia);
                    body->updateInertiaTensor();
                }
            }
            else
            {
                btVector3 inertia(0, 0, 0);
                body->getCollisionShape()->calculateLocalInertia(mass, inertia);
                body->setMassProps(mass, inertia);
                body->updateInertiaTensor();
            }
            body->setCollisionFlags(body->getCollisionFlags() & ~btCollisionObject::CF_KINEMATIC_OBJECT);
            setGrabCollisionFilter(world, body, ragdoll ? CollisionType_Dynamic : sGrabHeldGroup, sGrabHeldMask);
        }

        template <class IsRagdoll>
        struct FlyingActorContactCallback final : btCollisionWorld::ContactResultCallback
        {
            const btCollisionObject* mSelf;
            const btCollisionObject* mSecondSelf;
            const btCollisionObject* mOwner;
            IsRagdoll mIsRagdoll;
            const btCollisionObject* mHitActor = nullptr;
            btVector3 mHitPoint{ 0, 0, 0 };
            btVector3 mHitNormal{ 0, 0, 1 };
            btScalar mBestDistance = BT_LARGE_FLOAT;

            FlyingActorContactCallback(const btCollisionObject* self, const btCollisionObject* secondSelf,
                const btCollisionObject* owner, IsRagdoll isRagdoll)
                : mSelf(self)
                , mSecondSelf(secondSelf)
                , mOwner(owner)
                , mIsRagdoll(isRagdoll)
            {
                m_collisionFilterGroup = CollisionType_World | CollisionType_Dynamic;
                m_collisionFilterMask = CollisionType_Actor | CollisionType_Dynamic;
            }

            bool needsCollision(btBroadphaseProxy* proxy0) const override
            {
                if (!btCollisionWorld::ContactResultCallback::needsCollision(proxy0))
                    return false;
                const auto* obj = static_cast<const btCollisionObject*>(proxy0->m_clientObject);
                if (!obj || obj == mSelf || obj == mSecondSelf || obj == mOwner)
                    return false;
                return (proxy0->m_collisionFilterGroup & CollisionType_Actor) != 0 || mIsRagdoll(obj);
            }

            btScalar addSingleResult(btManifoldPoint& cp, const btCollisionObjectWrapper* colObj0Wrap, int, int,
                const btCollisionObjectWrapper* colObj1Wrap, int, int) override
            {
                if (cp.getDistance() > 0.f)
                    return 1.f;
                const bool selfIs0 = colObj0Wrap->getCollisionObject() == mSelf;
                const auto* other = selfIs0 ? colObj1Wrap->getCollisionObject() : colObj0Wrap->getCollisionObject();
                if (!other || other == mSelf || other == mSecondSelf || other == mOwner)
                    return 1.f;
                if (cp.getDistance() < mBestDistance)
                {
                    mBestDistance = cp.getDistance();
                    mHitActor = other;
                    mHitPoint = selfIs0 ? cp.getPositionWorldOnB() : cp.getPositionWorldOnA();
                    mHitNormal = selfIs0 ? cp.m_normalWorldOnB : -cp.m_normalWorldOnB;
                }
                return 1.f;
            }
        };

        template <class IsRagdoll>
        struct FlyingActorSweepCallback final : btCollisionWorld::ClosestConvexResultCallback
        {
            const btCollisionObject* mSelf;
            const btCollisionObject* mSecondSelf;
            const btCollisionObject* mOwner;
            IsRagdoll mIsRagdoll;

            FlyingActorSweepCallback(const btVector3& from, const btVector3& to, const btCollisionObject* self,
                const btCollisionObject* secondSelf, const btCollisionObject* owner, IsRagdoll isRagdoll)
                : ClosestConvexResultCallback(from, to)
                , mSelf(self)
                , mSecondSelf(secondSelf)
                , mOwner(owner)
                , mIsRagdoll(isRagdoll)
            {
                m_collisionFilterGroup = CollisionType_World | CollisionType_Dynamic;
                m_collisionFilterMask = CollisionType_Actor | CollisionType_Dynamic;
            }

            bool needsCollision(btBroadphaseProxy* proxy0) const override
            {
                if (!ClosestConvexResultCallback::needsCollision(proxy0))
                    return false;
                const auto* obj = static_cast<const btCollisionObject*>(proxy0->m_clientObject);
                if (!obj || obj == mSelf || obj == mSecondSelf || obj == mOwner)
                    return false;
                return (proxy0->m_collisionFilterGroup & CollisionType_Actor) != 0 || mIsRagdoll(obj);
            }
        };
    }

    void PhysicsTaskScheduler::addSleepingProp(
        const std::shared_ptr<Object>& object, const std::vector<osg::Vec3f>& vertices, float mass,
        const std::optional<osg::Vec3f>& roomHint)
    {
        if (!object)
            return;
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        if (!world)
            return;
        if (object->commitPositionChange())
            resetDynamicObjectHistory(*object);
        btCollisionObject* oldCol = object->getCollisionObject();
        if (btRigidBody::upcast(oldCol))
            return;
        if (oldCol)
        {
            clearObjectTrackingUnsafe(oldCol);
            mCollisionObjects.erase(oldCol);
            world->removeCollisionObject(oldCol);
        }
        object->makeGrabbableDynamic(mass, vertices);
        auto* body = btRigidBody::upcast(object->getCollisionObject());
        if (!body)
            return;
        world->addRigidBody(body, sGrabHeldGroup, sGrabNormalMask);
        body->setLinearVelocity(btVector3(0, 0, 0));
        body->setInterpolationLinearVelocity(btVector3(0, 0, 0));
        body->setAngularVelocity(btVector3(0, 0, 0));
        body->setInterpolationAngularVelocity(btVector3(0, 0, 0));
        body->clearForces();
        body->setDeactivationTime(btScalar(0));
        body->setActivationState(ISLAND_SLEEPING);
        mCollisionObjects.insert(body);
        const std::optional<btVector3> btHint
            = roomHint ? std::optional(Misc::Convert::toBullet(*roomHint)) : std::nullopt;
        if (auto anchors = detectOverlappingWallsUnsafe(body, btHint); !anchors.empty())
            mAuthoredWallAnchors.insert_or_assign(body, std::move(anchors));
        const bool tracked = std::any_of(mDynamicObjects.begin(), mDynamicObjects.end(), [&](const auto& existing) {
            return !existing.owner_before(object) && !object.owner_before(existing);
        });
        if (!tracked)
            mDynamicObjects.push_back(object);
        trackDynamicProp(*object, body);
    }

    void PhysicsTaskScheduler::wakeDynamicProp(const std::shared_ptr<Object>& object)
    {
        if (!object)
            return;
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* body = btRigidBody::upcast(object->getCollisionObject());
        if (!body || body->isStaticOrKinematicObject() || body->getInvMass() <= btScalar(0) || !body->isInWorld())
            return;
        mPropSettle.erase(body);
        if (auto it = mAuthoredWallAnchors.find(body); it != mAuthoredWallAnchors.end())
        {
            enforceWallAnchorsUnsafe(body, it->second, false);
            mAuthoredWallAnchors.erase(it);
            resetDynamicObjectHistory(*object);
        }
        body->setDeactivationTime(btScalar(0));
        body->activate(true);
    }

    void PhysicsTaskScheduler::wakeSleepingPropsAboveUnsafe(
        const std::vector<std::pair<btRigidBody*, btTransform>>& before)
    {
        if (before.empty() || mDynamicTransforms.size() < 2)
            return;
        std::vector<std::pair<btVector3, btVector3>> queue;
        for (const auto& [body, previous] : before)
        {
            if (!body || !body->isInWorld() || !body->getCollisionShape())
                continue;
            const btTransform current = body->getWorldTransform();
            const btVector3 delta = current.getOrigin() - previous.getOrigin();
            const btScalar rotDot = std::abs(current.getRotation().dot(previous.getRotation()));
            if (delta.length2() <= btScalar(0.01) && rotDot >= btScalar(0.9999))
                continue;
            btVector3 lo, hi;
            body->getCollisionShape()->getAabb(previous, lo, hi);
            queue.emplace_back(lo, hi);
        }
        if (queue.empty())
            return;

        struct Candidate
        {
            btRigidBody* body;
            btVector3 lo;
            btVector3 hi;
            bool woken = false;
        };
        std::vector<Candidate> sleeping;
        for (const auto& [body, history] : mDynamicTransforms)
        {
            if (!body || body->isStaticOrKinematicObject() || body->getInvMass() <= btScalar(0)
                || body->isActive() || !body->isInWorld())
                continue;
            btVector3 lo, hi;
            body->getAabb(lo, hi);
            sleeping.push_back({ const_cast<btRigidBody*>(body), lo, hi, false });
        }
        if (sleeping.empty())
            return;

        for (std::size_t idx = 0; idx < queue.size(); ++idx)
        {
            const auto [aMin, aMax] = queue[idx];
            const btScalar aWidthX = std::max<btScalar>(0, aMax.x() - aMin.x());
            const btScalar aWidthY = std::max<btScalar>(0, aMax.y() - aMin.y());
            const btScalar aHeight = std::max<btScalar>(0, aMax.z() - aMin.z());
            const btScalar minStep = std::min<btScalar>(btScalar(0.25), aHeight * btScalar(0.15));
            for (auto& c : sleeping)
            {
                if (c.woken)
                    continue;
                const btScalar bWidthX = std::max<btScalar>(0, c.hi.x() - c.lo.x());
                const btScalar bWidthY = std::max<btScalar>(0, c.hi.y() - c.lo.y());
                const btScalar insetX
                    = std::min<btScalar>(btScalar(0.25), btScalar(0.2) * std::min(aWidthX, bWidthX));
                const btScalar insetY
                    = std::min<btScalar>(btScalar(0.25), btScalar(0.2) * std::min(aWidthY, bWidthY));
                if (c.hi.x() <= aMin.x() + insetX || c.lo.x() >= aMax.x() - insetX
                    || c.hi.y() <= aMin.y() + insetY || c.lo.y() >= aMax.y() - insetY)
                    continue;
                const bool restingAbove = c.lo.z() >= aMin.z() + minStep && c.lo.z() <= aMax.z() + btScalar(3.5);
                const btScalar bCenterX = btScalar(0.5) * (c.lo.x() + c.hi.x());
                const btScalar bCenterY = btScalar(0.5) * (c.lo.y() + c.hi.y());
                const btScalar bCenterZ = btScalar(0.5) * (c.lo.z() + c.hi.z());
                const bool nestedInside = bCenterX >= aMin.x() && bCenterX <= aMax.x()
                    && bCenterY >= aMin.y() && bCenterY <= aMax.y()
                    && bWidthX * bWidthY < aWidthX * aWidthY * btScalar(0.85)
                    && c.lo.z() >= aMin.z() - btScalar(3) && c.lo.z() <= aMax.z() + btScalar(3.5)
                    && bCenterZ > aMin.z() + btScalar(0.25) && c.hi.z() > aMin.z() + btScalar(0.5);
                if (!restingAbove && !nestedInside)
                    continue;
                c.woken = true;
                mPropSettle.erase(c.body);
                c.body->setDeactivationTime(btScalar(0));
                c.body->activate(true);
                queue.emplace_back(c.lo, c.hi);
            }
        }
    }

    std::vector<std::pair<osg::Vec3f, osg::Vec3f>> PhysicsTaskScheduler::getActiveDynamicPropBoxes(float dt) const
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> boxes;
        const btRigidBody* heldBody = nullptr;
        std::vector<const btRigidBody*> heldParts;
        {
            std::lock_guard holdLock(mHoldStateMutex);
            heldBody = mHeldState.body;
            heldParts.reserve(mHeldState.fragment.size());
            for (const auto& part : mHeldState.fragment)
                heldParts.push_back(part.body);
        }
        if (heldBody && heldBody->isInWorld())
        {
            btVector3 lo, hi;
            heldBody->getAabb(lo, hi);
            for (const auto* part : heldParts)
            {
                if (!part || !part->isInWorld())
                    continue;
                btVector3 partLo, partHi;
                part->getAabb(partLo, partHi);
                lo.setMin(partLo);
                hi.setMax(partHi);
            }
            const btVector3 pad(24.f, 24.f, 24.f);
            boxes.emplace_back(Misc::Convert::toOsg(lo - pad), Misc::Convert::toOsg(hi + pad));
        }
        const btScalar step = std::clamp<btScalar>(dt, mPhysicsDt, btScalar(0.1));
        const btVector3 pad(16.f, 16.f, 16.f);
        for (const auto& [body, history] : mDynamicTransforms)
        {
            if (!body || body == heldBody || body->isStaticOrKinematicObject() || !body->isActive()
                || !body->isInWorld())
                continue;
            btVector3 lo, hi;
            body->getAabb(lo, hi);
            btVector3 sweep = body->getLinearVelocity() * step;
            for (int axis = 0; axis < 3; ++axis)
                sweep[axis] = std::clamp<btScalar>(sweep[axis], btScalar(-120), btScalar(120));
            const btVector3 minSweep(std::min<btScalar>(0, sweep.x()), std::min<btScalar>(0, sweep.y()),
                std::min<btScalar>(0, sweep.z()));
            const btVector3 maxSweep(std::max<btScalar>(0, sweep.x()), std::max<btScalar>(0, sweep.y()),
                std::max<btScalar>(0, sweep.z()));
            boxes.emplace_back(Misc::Convert::toOsg(lo + minSweep - pad), Misc::Convert::toOsg(hi + maxSweep + pad));
        }
        return boxes;
    }

    void PhysicsTaskScheduler::holdObject(const std::shared_ptr<Object>& object,
        const std::vector<osg::Vec3f>& vertices, float mass, const btCollisionObject* owner)
    {
        if (!object)
            return;
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        if (!world || hasHeldObject())
            return;

        if (object->commitPositionChange())
            resetDynamicObjectHistory(*object);
        btCollisionObject* oldCol = object->getCollisionObject();
        if (oldCol && !btRigidBody::upcast(oldCol))
        {
            clearObjectTrackingUnsafe(oldCol);
            mCollisionObjects.erase(oldCol);
            world->removeCollisionObject(oldCol);
        }
        object->makeGrabbableDynamic(mass, vertices);
        auto* body = btRigidBody::upcast(object->getCollisionObject());
        if (!body)
            return;

        mCollisionObjects.insert(body);
        beginHoldUnsafe(body, owner);

        const bool tracked = std::any_of(mDynamicObjects.begin(), mDynamicObjects.end(), [&](const auto& existing) {
            return !existing.owner_before(object) && !object.owner_before(existing);
        });
        if (!tracked)
            mDynamicObjects.push_back(object);
        trackDynamicProp(*object, body);
        resetDynamicObjectHistory(*object);
    }

    float PhysicsTaskScheduler::holdDetachedFragment(const std::vector<btRigidBody*>& bodies,
        const std::vector<btTypedConstraint*>& joints,
        const btCollisionObject* owner, osg::Vec3f& minimum, osg::Vec3f& maximum, osg::Matrixf& pickupTransform)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        if (hasHeldObject() || bodies.empty()
            || std::any_of(bodies.begin(), bodies.end(), [&](const auto* body) {
                return !mRagdollTransforms.contains(body) || body->getInvMass() <= 0.f;
            }))
            return 0.f;

        const auto& root = bodies.front()->getWorldTransform();
        pickupTransform.makeRotate(Misc::Convert::toOsg(root.getRotation()));
        pickupTransform.setTrans(Misc::Convert::toOsg(root.getOrigin()));
        const auto rootInverse = root.inverse();
        std::vector<HeldState::Part> fragment;
        btVector3 lower(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT), upper = -lower;
        float mass = 0.f;
        for (auto* body : bodies)
        {
            const float partMass = 1.f / body->getInvMass();
            const auto relative = rootInverse * body->getWorldTransform();
            btVector3 lo, hi;
            body->getCollisionShape()->getAabb(relative, lo, hi);
            lower.setMin(lo);
            upper.setMax(hi);
            fragment.push_back({ body, relative, partMass });
            mass += partMass;
        }
        minimum = Misc::Convert::toOsg(lower);
        maximum = Misc::Convert::toOsg(upper);

        // The elbow's current bend is kept as part of the grip until release.
        for (auto* joint : joints)
            static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld)->removeConstraint(joint);
        for (auto* body : bodies)
            makeKinematicUnsafe(body);
        std::lock_guard holdLock(mHoldStateMutex);
        mHeldState = { bodies.front(), owner, std::move(fragment), joints };
        return mass;
    }

    void PhysicsTaskScheduler::makeKinematicUnsafe(btRigidBody* body)
    {
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        if (const auto timer = mActorIgnoreTimers.find(body); timer != mActorIgnoreTimers.end())
        {
            if (timer->second.owner && mCollisionObjects.contains(timer->second.owner))
                body->setIgnoreCollisionCheck(timer->second.owner, false);
            mActorIgnoreTimers.erase(timer);
        }
        std::erase_if(mFlyingObjects, [body](const FlyingObjectState& f) {
            return f.body == body || f.secondBody == body;
        });
        mAuthoredWallAnchors.erase(body);
        mPropSettle.erase(body);
        body->setMassProps(0, btVector3(0, 0, 0));
        body->setCollisionFlags((body->getCollisionFlags() & ~btCollisionObject::CF_STATIC_OBJECT)
            | btCollisionObject::CF_KINEMATIC_OBJECT);
        setGrabCollisionFilter(world, body, mRagdollTransforms.contains(body) ? CollisionType_Dynamic : sGrabHeldGroup, 0);
        body->setGravity(btVector3(0, 0, 0));
        body->setLinearVelocity(btVector3(0, 0, 0));
        body->setAngularVelocity(btVector3(0, 0, 0));
        body->clearForces();
        body->forceActivationState(DISABLE_DEACTIVATION);
    }

    void PhysicsTaskScheduler::beginHoldUnsafe(btRigidBody* body, const btCollisionObject* owner)
    {
        makeKinematicUnsafe(body);
        if (owner)
            body->setIgnoreCollisionCheck(owner, true);
        std::lock_guard holdLock(mHoldStateMutex);
        mHeldState = { body, owner, {}, {} };
    }

    void PhysicsTaskScheduler::setHeldPose(const osg::Vec3f& center, const osg::Quat& rotation, const Object* object)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        std::lock_guard holdLock(mHoldStateMutex);
        auto* body = mHeldState.body;
        if (!body)
            return;
        const btTransform pose(Misc::Convert::toBullet(rotation), Misc::Convert::toBullet(center));
        const auto place = [&](btRigidBody* part, const btTransform& target) {
            part->setCenterOfMassTransform(target);
            part->setInterpolationWorldTransform(target);
            part->setLinearVelocity(btVector3(0, 0, 0));
            part->setAngularVelocity(btVector3(0, 0, 0));
            mCollisionWorld->updateSingleAabb(part);
        };
        if (object)
        {
            place(body, pose);
            resetDynamicObjectHistory(*object);
        }
        for (const auto& part : mHeldState.fragment)
        {
            const btTransform target = pose * part.relative;
            place(part.body, target);
            mRagdollTransforms.at(part.body) = { target, target };
        }
    }

    float PhysicsTaskScheduler::sweepHeldPose(const osg::Vec3f& from, const osg::Vec3f& to,
        const osg::Quat& rotation) const
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        std::lock_guard holdLock(mHoldStateMutex);
        if (!mHeldState.body)
            return 1.f;
        const auto start = Misc::Convert::toBullet(from);
        const auto end = Misc::Convert::toBullet(to);
        const auto orientation = Misc::Convert::toBullet(rotation);
        struct Sweep final : btCollisionWorld::ClosestConvexResultCallback
        {
            using ClosestConvexResultCallback::ClosestConvexResultCallback;
            bool needsCollision(btBroadphaseProxy* proxy) const override
            {
                // Loose props share the World bit for ordinary traces, but must
                // not turn a neighbouring item into a wall for the held grip.
                return !(proxy->m_collisionFilterGroup & CollisionType_Dynamic)
                    && ClosestConvexResultCallback::needsCollision(proxy);
            }
        } hit(start, end);
        hit.m_collisionFilterGroup = CollisionType_Dynamic;
        hit.m_collisionFilterMask = CollisionType_World | CollisionType_Door | CollisionType_HeightMap
            | CollisionType_CameraOnly;
        const auto sweep = [&](const btRigidBody* body, const btTransform& relative) {
            const auto* shape = body->getCollisionShape();
            if (shape->isConvex())
                mCollisionWorld->convexSweepTest(static_cast<const btConvexShape*>(shape),
                    btTransform(orientation, start) * relative, btTransform(orientation, end) * relative, hit);
            else if (shape->isCompound())
            {
                const auto* comp = static_cast<const btCompoundShape*>(shape);
                for (int ci = 0; ci < comp->getNumChildShapes(); ++ci)
                    if (const auto* child = comp->getChildShape(ci); child && child->isConvex())
                    {
                        const btTransform relChild = relative * comp->getChildTransform(ci);
                        mCollisionWorld->convexSweepTest(static_cast<const btConvexShape*>(child),
                            btTransform(orientation, start) * relChild, btTransform(orientation, end) * relChild, hit);
                    }
            }
        };
        if (mHeldState.fragment.empty())
            sweep(mHeldState.body, btTransform::getIdentity());
        for (const auto& part : mHeldState.fragment)
            sweep(part.body, part.relative);
        return hit.m_closestHitFraction;
    }

    bool PhysicsTaskScheduler::heldPoseClear(const osg::Vec3f& center, const osg::Quat& rotation,
        const osg::Vec3f& eye) const
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        std::lock_guard holdLock(mHoldStateMutex);
        if (!mHeldState.body)
            return false;
        struct Contact final : btCollisionWorld::ContactResultCallback
        {
            bool blocked = false;
            bool needsCollision(btBroadphaseProxy* proxy) const override
            {
                return !(proxy->m_collisionFilterGroup & CollisionType_Dynamic)
                    && ContactResultCallback::needsCollision(proxy);
            }
            btScalar addSingleResult(btManifoldPoint& point, const btCollisionObjectWrapper*, int, int,
                const btCollisionObjectWrapper*, int, int) override
            {
                blocked = blocked || point.getDistance() < -.1f;
                return 0;
            }
        } contact;
        contact.m_collisionFilterGroup = CollisionType_Dynamic;
        contact.m_collisionFilterMask = CollisionType_World | CollisionType_Door | CollisionType_HeightMap
            | CollisionType_CameraOnly;
        btSphereShape eyeShape(6.f);
        btCollisionObject camera;
        camera.setCollisionShape(&eyeShape);
        camera.setWorldTransform(btTransform(btQuaternion::getIdentity(), Misc::Convert::toBullet(eye)));
        const btTransform pose(Misc::Convert::toBullet(rotation), Misc::Convert::toBullet(center));
        const auto clear = [&](const btRigidBody* body, const btTransform& relative) {
            btCollisionObject probe;
            probe.setCollisionShape(const_cast<btCollisionShape*>(body->getCollisionShape()));
            probe.setWorldTransform(pose * relative);
            ContactTestWrapper::contactTest(mCollisionWorld, &probe, contact);
            ContactTestWrapper::contactPairTest(mCollisionWorld, &probe, &camera, contact);
            return !contact.blocked;
        };
        if (mHeldState.fragment.empty())
            return clear(mHeldState.body, btTransform::getIdentity());
        return std::all_of(mHeldState.fragment.begin(), mHeldState.fragment.end(),
            [&](const auto& part) { return clear(part.body, part.relative); });
    }

    bool PhysicsTaskScheduler::releaseHeldObject(const btCollisionObject* owner, const osg::Vec3f& linearVelocity,
        const osg::Vec3f& angularVelocity, bool thrown, bool adrenaline, float mass)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        HeldState held;
        {
            std::lock_guard holdLock(mHoldStateMutex);
            held = std::exchange(mHeldState, {});
        }
        auto* body = held.body;
        const auto* heldOwner = held.owner ? held.owner : owner;
        if (!world || !body || !body->isInWorld())
            return false;
        const auto angular = Misc::Convert::toBullet(angularVelocity);
        const auto root = body->getWorldTransform().getOrigin();
        const auto launch = [&](btRigidBody* part, float partMass, bool ragdoll) {
            restoreGrabDynamics(world, part, partMass, ragdoll);
            part->forceActivationState(ACTIVE_TAG);
            part->setGravity(world->getGravity());
            const auto linear = Misc::Convert::toBullet(linearVelocity)
                + angular.cross(part->getWorldTransform().getOrigin() - root);
            part->setLinearVelocity(linear);
            part->setInterpolationLinearVelocity(linear);
            part->setAngularVelocity(angular);
            part->setInterpolationAngularVelocity(angular);
            invalidateReleasedPairs(*mCollisionWorld, part);
        };
        if (held.fragment.empty())
            launch(body, mass, false);
        for (const auto& part : held.fragment)
            launch(part.body, part.mass, true);
        for (auto* joint : held.joints)
            world->addConstraint(joint, false);

        const float ignoreDelay = thrown ? 4.2f : .35f;
        if (thrown)
        {
            FlyingObjectState flying{ body, heldOwner, 0.f, mass, adrenaline, root };
            if (held.fragment.size() > 1)
            {
                flying.secondBody = held.fragment[1].body;
                flying.secondPrevOrigin = flying.secondBody->getWorldTransform().getOrigin();
            }
            mFlyingObjects.push_back(flying);
        }
        if (held.fragment.empty())
            mActorIgnoreTimers[body] = ActorIgnoreEntry{ ignoreDelay, heldOwner };
        else
            for (const auto& part : held.fragment)
                mActorIgnoreTimers[part.body] = ActorIgnoreEntry{ ignoreDelay, heldOwner };
        return true;
    }

    void PhysicsTaskScheduler::clearHeldState()
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        std::lock_guard holdLock(mHoldStateMutex);
        mHeldState = {};
    }

    bool PhysicsTaskScheduler::hasHeldObject() const
    {
        std::lock_guard holdLock(mHoldStateMutex);
        return mHeldState.body != nullptr;
    }

    osg::Vec3f PhysicsTaskScheduler::getHeldCenter() const
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        std::lock_guard holdLock(mHoldStateMutex);
        if (!mHeldState.body)
            return osg::Vec3f();
        return Misc::Convert::toOsg(mHeldState.body->getWorldTransform().getOrigin());
    }

    osg::Quat PhysicsTaskScheduler::getHeldRotation() const
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        std::lock_guard holdLock(mHoldStateMutex);
        if (!mHeldState.body)
            return osg::Quat();
        return Misc::Convert::toOsg(mHeldState.body->getWorldTransform().getRotation());
    }

    std::vector<PhysicsTaskScheduler::FlyingObjectHit> PhysicsTaskScheduler::takeFlyingObjectHits()
    {
        std::lock_guard lock(mImpactQueueMutex);
        return std::exchange(mFlyingHits, {});
    }

    std::vector<PhysicsTaskScheduler::DynamicObjectImpact> PhysicsTaskScheduler::takeDynamicImpacts()
    {
        std::lock_guard lock(mImpactQueueMutex);
        return std::exchange(mDynamicImpacts, {});
    }

    void PhysicsTaskScheduler::clearObjectTrackingUnsafe(btCollisionObject* collisionObject)
    {
        if (!collisionObject)
            return;
        invalidateReleasedPairs(*mCollisionWorld, collisionObject);
        {
            std::lock_guard holdLock(mHoldStateMutex);
            if (mHeldState.body == collisionObject)
                mHeldState = {};
            else if (mHeldState.owner == collisionObject)
                mHeldState.owner = nullptr;
        }
        std::erase_if(mFlyingObjects, [collisionObject](FlyingObjectState& f) {
            if (f.owner == collisionObject)
                f.owner = nullptr;
            return f.body == collisionObject || f.secondBody == collisionObject;
        });
        if (auto* body = btRigidBody::upcast(collisionObject))
        {
            mActorIgnoreTimers.erase(body);
            mImpactSoundCooldowns.erase(body);
            mSettlingMissiles.erase(body);
            mAuthoredWallAnchors.erase(body);
            mPropSettle.erase(body);
        }
        for (auto& [rb, entry] : mActorIgnoreTimers)
            if (entry.owner == collisionObject)
                entry.owner = nullptr;
    }

    void PhysicsTaskScheduler::updateFlyingObjectsUnsafe(btScalar dt)
    {
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        btRigidBody* heldBody = nullptr;
        std::vector<btRigidBody*> heldParts;
        {
            std::lock_guard holdLock(mHoldStateMutex);
            heldBody = mHeldState.body;
            heldParts.reserve(mHeldState.fragment.size());
            for (const auto& part : mHeldState.fragment)
                heldParts.push_back(part.body);
        }

        for (auto timerIt = mActorIgnoreTimers.begin(); timerIt != mActorIgnoreTimers.end();)
        {
            const bool isHeldPart = timerIt->first == heldBody
                || std::find(heldParts.begin(), heldParts.end(), timerIt->first) != heldParts.end();
            if (isHeldPart)
            {
                ++timerIt;
                continue;
            }
            timerIt->second.timer -= dt;
            if (timerIt->second.timer <= 0.f)
            {
                auto* body = const_cast<btRigidBody*>(timerIt->first);
                const bool stillFlying = std::any_of(mFlyingObjects.begin(), mFlyingObjects.end(),
                    [body](const FlyingObjectState& f) { return f.body == body || f.secondBody == body; });
                if (!stillFlying && world && body && body->isInWorld())
                {
                    if (timerIt->second.owner && mCollisionObjects.contains(timerIt->second.owner))
                        body->setIgnoreCollisionCheck(timerIt->second.owner, false);
                    const bool isRagdoll = mRagdollTransforms.contains(body);
                    setGrabCollisionFilter(world, body, isRagdoll ? CollisionType_Dynamic : sGrabHeldGroup,
                        sGrabNormalMask);
                    invalidateReleasedPairs(*mCollisionWorld, body);
                    body->activate(true);
                }
                timerIt = mActorIgnoreTimers.erase(timerIt);
            }
            else
                ++timerIt;
        }

        for (auto it = mFlyingObjects.begin(); it != mFlyingObjects.end();)
        {
            btRigidBody* body = it->body;
            if (!body || !body->isInWorld())
            {
                it = mFlyingObjects.erase(it);
                continue;
            }
            it->age += dt;
            const btTransform curTransform = body->getWorldTransform();
            const btVector3 curOrigin = curTransform.getOrigin();
            const btVector3 velocity = body->getLinearVelocity();
            const btScalar speed = velocity.length();

            const btCollisionObject* hitActor = nullptr;
            btVector3 hitPos = curOrigin;
            btVector3 hitNormal(0, 0, 1);

            const auto isTargetRagdoll = [&](const btCollisionObject* obj) {
                const auto* rb = btRigidBody::upcast(obj);
                return rb && rb != heldBody && mRagdollTransforms.contains(rb);
            };
            const auto findContact = [&](btRigidBody* part, btRigidBody* otherSelf, const btVector3& previous) {
                const btTransform current = part->getWorldTransform();
                if ((current.getOrigin() - previous).length2() > btScalar(1e-4))
                {
                    const btCollisionShape* rawShape = part->getCollisionShape();
                    const btTransform from(current.getRotation(), previous);
                    FlyingActorSweepCallback sweep(previous, current.getOrigin(), part, otherSelf, it->owner, isTargetRagdoll);
                    if (rawShape && rawShape->isConvex())
                        mCollisionWorld->convexSweepTest(static_cast<const btConvexShape*>(rawShape), from, current, sweep);
                    else
                    {
                        btBoxShape fallbackBox(btVector3(4.f, 4.f, 4.f));
                        mCollisionWorld->convexSweepTest(&fallbackBox, from, current, sweep);
                    }
                    if (sweep.hasHit())
                    {
                        hitActor = sweep.m_hitCollisionObject;
                        hitPos = sweep.m_hitPointWorld;
                        hitNormal = sweep.m_hitNormalWorld;
                        return;
                    }
                }
                FlyingActorContactCallback contact(part, otherSelf, it->owner, isTargetRagdoll);
                ContactTestWrapper::contactTest(mCollisionWorld, part, contact);
                if (contact.mHitActor)
                {
                    hitActor = contact.mHitActor;
                    hitPos = contact.mHitPoint;
                    hitNormal = contact.mHitNormal;
                }
            };
            findContact(body, it->secondBody, it->prevOrigin);
            if (!hitActor && it->secondBody)
                findContact(it->secondBody, body, it->secondPrevOrigin);
            if (!hitActor && mCollisionWorld && mCollisionWorld->getDispatcher())
            {
                // Bullet already resolves Dynamic<->Dynamic contacts during stepSimulation,
                // which can separate the flying prop slightly before sweep/contactTest runs.
                auto* dispatcher = mCollisionWorld->getDispatcher();
                const int numManifolds = dispatcher->getNumManifolds();
                for (int m = 0; m < numManifolds && !hitActor; ++m)
                {
                    const auto* manifold = dispatcher->getManifoldByIndexInternal(m);
                    const auto* b0 = manifold->getBody0();
                    const auto* b1 = manifold->getBody1();
                    const bool match0 = (b0 == body || b0 == it->secondBody) && isTargetRagdoll(b1);
                    const bool match1 = (b1 == body || b1 == it->secondBody) && isTargetRagdoll(b0);
                    if (!match0 && !match1)
                        continue;
                    for (int c = 0; c < manifold->getNumContacts(); ++c)
                    {
                        const auto& pt = manifold->getContactPoint(c);
                        if (pt.getDistance() <= btScalar(0.5))
                        {
                            hitActor = match0 ? b1 : b0;
                            hitPos = match0 ? pt.getPositionWorldOnB() : pt.getPositionWorldOnA();
                            hitNormal = match0 ? pt.m_normalWorldOnB : -pt.m_normalWorldOnB;
                            break;
                        }
                    }
                }
            }

            if (hitActor)
            {
                {
                    std::lock_guard qLock(mImpactQueueMutex);
                    mFlyingHits.push_back(FlyingObjectHit{
                        body, hitActor, it->owner,
                        Misc::Convert::toOsg(hitPos),
                        Misc::Convert::toOsg(velocity),
                        Misc::Convert::toOsg(hitNormal),
                        it->mass, it->adrenaline });
                }
                btVector3 bounce = velocity * btScalar(0.02) + hitNormal * btScalar(28.f) + btVector3(0, 0, 18.f);
                body->setLinearVelocity(bounce);
                body->setAngularVelocity(body->getAngularVelocity() * btScalar(0.25) + btVector3(1.5f, -1.2f, 1.f));
                if (it->secondBody)
                {
                    it->secondBody->setLinearVelocity(bounce);
                    it->secondBody->setAngularVelocity(body->getAngularVelocity());
                }
                mActorIgnoreTimers[body] = ActorIgnoreEntry{ .25f, it->owner };
                if (it->secondBody)
                    mActorIgnoreTimers[it->secondBody] = ActorIgnoreEntry{ .25f, it->owner };
                it = mFlyingObjects.erase(it);
                continue;
            }

            it->prevOrigin = curOrigin;
            if (it->secondBody)
                it->secondPrevOrigin = it->secondBody->getWorldTransform().getOrigin();
            if (it->age > 4.0f || (it->age > .18f && speed < 65.f) || !body->isActive())
            {
                mActorIgnoreTimers[body] = ActorIgnoreEntry{ .1f, it->owner };
                if (it->secondBody)
                    mActorIgnoreTimers[it->secondBody] = ActorIgnoreEntry{ .1f, it->owner };
                it = mFlyingObjects.erase(it);
                continue;
            }
            ++it;
        }
    }

    void PhysicsTaskScheduler::collectDynamicImpactsUnsafe(btScalar dt)
    {
        for (auto cdIt = mImpactSoundCooldowns.begin(); cdIt != mImpactSoundCooldowns.end();)
        {
            cdIt->second -= dt;
            if (cdIt->second <= 0.f)
                cdIt = mImpactSoundCooldowns.erase(cdIt);
            else
                ++cdIt;
        }
        auto* dispatcher = mCollisionWorld ? mCollisionWorld->getDispatcher() : nullptr;
        if (!dispatcher)
            return;
        btRigidBody* heldBody = nullptr;
        {
            std::lock_guard holdLock(mHoldStateMutex);
            heldBody = mHeldState.body;
        }
        const int numManifolds = dispatcher->getNumManifolds();
        std::vector<DynamicObjectImpact> impacts;
        for (int i = 0; i < numManifolds; ++i)
        {
            const auto* manifold = dispatcher->getManifoldByIndexInternal(i);
            const auto* b0 = manifold->getBody0();
            const auto* b1 = manifold->getBody1();
            const auto* r0 = btRigidBody::upcast(b0);
            const auto* r1 = btRigidBody::upcast(b1);
            const bool track0 = r0 && r0 != heldBody && mDynamicTransforms.contains(r0);
            const bool track1 = r1 && r1 != heldBody && mDynamicTransforms.contains(r1);
            if (!track0 && !track1)
                continue;
            const auto* dyn = track0 ? r0 : r1;
            if (mImpactSoundCooldowns.contains(dyn))
                continue;
            const auto* other = track0 ? b1 : b0;
            if (!other || !other->getBroadphaseHandle()
                || (other->getBroadphaseHandle()->m_collisionFilterGroup & CollisionType_Actor) != 0)
                continue;
            const btScalar invMass = dyn->getInvMass();
            if (invMass <= 0.f)
                continue;
            btScalar maxImpulse = 0.f;
            btVector3 bestPos(0, 0, 0);
            btVector3 bestNorm(0, 0, 1);
            for (int c = 0; c < manifold->getNumContacts(); ++c)
            {
                const auto& pt = manifold->getContactPoint(c);
                if (pt.getDistance() <= 0.1f && pt.getAppliedImpulse() > maxImpulse)
                {
                    maxImpulse = pt.getAppliedImpulse();
                    bestPos = track0 ? pt.getPositionWorldOnA() : pt.getPositionWorldOnB();
                    bestNorm = track0 ? pt.m_normalWorldOnB : -pt.m_normalWorldOnB;
                }
            }
            const float deltaSpeed = float(maxImpulse * invMass);
            if (deltaSpeed >= 45.f)
            {
                mImpactSoundCooldowns[dyn] = .12f;
                impacts.push_back(DynamicObjectImpact{
                    dyn, Misc::Convert::toOsg(bestPos), Misc::Convert::toOsg(bestNorm), deltaSpeed });
            }
        }
        if (!impacts.empty())
        {
            std::lock_guard qLock(mImpactQueueMutex);
            const std::size_t budget = mDynamicImpacts.size() < 32 ? 32 - mDynamicImpacts.size() : 0;
            const std::size_t count = std::min(impacts.size(), budget);
            mDynamicImpacts.insert(mDynamicImpacts.end(), impacts.begin(), impacts.begin() + count);
        }
    }

    std::vector<osg::Vec3f> PhysicsTaskScheduler::readReleasedObject(const std::shared_ptr<Object>& object) const
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        const auto* body = btRigidBody::upcast(object->getCollisionObject());
        if (!body)
            return {};
        int contacts = 0, ignored = 0, worldContacts = 0, ragdollContacts = 0;
        auto* dispatcher = mCollisionWorld->getDispatcher();
        for (int index = 0; index < dispatcher->getNumManifolds(); ++index)
        {
            const auto* manifold = dispatcher->getManifoldByIndexInternal(index);
            if (manifold->getBody0() == body || manifold->getBody1() == body)
            {
                const auto* other = manifold->getBody0() == body ? manifold->getBody1() : manifold->getBody0();
                for (int point = 0; point < manifold->getNumContacts(); ++point)
                    if (manifold->getContactPoint(point).getDistance() <= 0.f)
                    {
                        ++contacts;
                        if (mRagdollTransforms.contains(btRigidBody::upcast(other)))
                            ++ragdollContacts;
                        else
                            ++worldContacts;
                    }
            }
        }
        for (const auto& pair : mReleasedGripPairs)
            ignored += pair.item == body;
        return { Misc::Convert::toOsg(body->getWorldTransform().getOrigin()),
            Misc::Convert::toOsg(body->getLinearVelocity()), Misc::Convert::toOsg(body->getAngularVelocity()),
            osg::Vec3f(body->isActive() ? 1.f : 0.f, contacts, ignored),
            osg::Vec3f(worldContacts, ragdollContacts, object->getDynamicMass()) };
    }

    void PhysicsTaskScheduler::changeRagdollVelocities(const std::vector<std::pair<btRigidBody*, btVector3>>& changes)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        for (const auto& [body, change] : changes)
        {
            body->activate(true);
            body->setLinearVelocity(body->getLinearVelocity() + change);
        }
    }

    void PhysicsTaskScheduler::configureRagdoll(btActionInterface* action, const RagdollControlConfig& config)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        static_cast<RagdollStepAction*>(action)->configure(config, mCollisionWorld);
    }

    bool PhysicsTaskScheduler::applyRagdollImpact(btActionInterface* action, const RagdollImpact& event)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        return static_cast<RagdollStepAction*>(action)->impact(event);
    }

    bool PhysicsTaskScheduler::applyRagdollKick(btActionInterface* action, std::size_t part,
        const btVector3& point, const btVector3& velocity, std::uint64_t id)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        return static_cast<RagdollStepAction*>(action)->kick(part, point, velocity, id);
    }

    void PhysicsTaskScheduler::queryRagdollBodiesInAabbs(
        const std::vector<std::pair<btVector3, btVector3>>& boxes,
        std::vector<RagdollBroadphaseHit>& hits) const
    {
        hits.clear();
        if (boxes.empty() || !mCollisionWorld)
            return;
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        if (mRagdollTransforms.empty())
            return;
        btBroadphaseInterface* broadphase = mCollisionWorld->getBroadphase();
        if (!broadphase)
            return;
        struct RagdollAabbCallback final : btBroadphaseAabbCallback
        {
            const std::unordered_map<const btRigidBody*, RagdollTransformHistory>& ragdolls;
            std::size_t boxIndex = 0;
            std::vector<RagdollBroadphaseHit>& out;
            RagdollAabbCallback(const std::unordered_map<const btRigidBody*, RagdollTransformHistory>& map,
                std::vector<RagdollBroadphaseHit>& hitsOut)
                : ragdolls(map)
                , out(hitsOut)
            {
            }
            bool process(const btBroadphaseProxy* proxy) override
            {
                if (!proxy || !(proxy->m_collisionFilterGroup & CollisionType_Dynamic))
                    return true;
                const auto* obj = static_cast<const btCollisionObject*>(proxy->m_clientObject);
                const auto* body = btRigidBody::upcast(obj);
                if (!body || !ragdolls.contains(body))
                    return true;
                if (const auto* holder = static_cast<const PtrHolder*>(body->getUserPointer()))
                {
                    if (const auto* ref = holder->getPtr().mRef)
                        out.push_back(RagdollBroadphaseHit{ boxIndex, body, ref });
                }
                return true;
            }
        };
        RagdollAabbCallback callback(mRagdollTransforms, hits);
        for (std::size_t i = 0; i < boxes.size(); ++i)
        {
            callback.boxIndex = i;
            broadphase->aabbTest(boxes[i].first, boxes[i].second, callback);
        }
    }

    void PhysicsTaskScheduler::applyRagdollFootNudges(std::vector<RagdollFootQuery>& queries)
    {
        if (queries.empty())
            return;
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        for (auto& query : queries)
        {
            if (query.action)
                query.nudgedMask = static_cast<RagdollStepAction*>(query.action)->footNudge(query.contact);
        }
    }

    bool PhysicsTaskScheduler::applyRagdollCorpseImpulse(btActionInterface* action, std::size_t part,
        const btVector3& point, const btVector3& localDeltaV, const btVector3& carryDeltaV, bool isMelee)
    {
        if (!action)
            return false;
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        return static_cast<RagdollStepAction*>(action)->corpseImpulse(part, point, localDeltaV, carryDeltaV, isMelee);
    }

    bool PhysicsTaskScheduler::applyRagdollCorpseImpulseAtPoint(btActionInterface* action,
        const btVector3& point, const btVector3& localDeltaV, const btVector3& carryDeltaV, bool isMelee,
        unsigned ignoredFragmentMask)
    {
        if (!action)
            return false;
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        return static_cast<RagdollStepAction*>(action)->corpseImpulseAtPoint(
            point, localDeltaV, carryDeltaV, isMelee, ignoredFragmentMask);
    }

    bool PhysicsTaskScheduler::applyRagdollGroundFinisherImpulse(btActionInterface* action,
        const btVector3& point, btScalar strength, bool pullOut)
    {
        if (!action)
            return false;
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        return static_cast<RagdollStepAction*>(action)->groundFinisherImpulse(point, strength, pullOut);
    }

    std::map<std::string, double> PhysicsTaskScheduler::readRagdollControl(
        btActionInterface* action, const std::vector<btRigidBody*>& bodies) const
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto result = static_cast<RagdollStepAction*>(action)->snapshot();
        double penetration = 0;
        unsigned contacts = 0;
        auto* dispatcher = mCollisionWorld->getDispatcher();
        for (int i = 0; i < dispatcher->getNumManifolds(); ++i)
        {
            const auto* manifold = dispatcher->getManifoldByIndexInternal(i);
            const auto* a = manifold->getBody0();
            const auto* b = manifold->getBody1();
            const bool ownsA = std::find(bodies.begin(), bodies.end(), a) != bodies.end();
            const bool ownsB = std::find(bodies.begin(), bodies.end(), b) != bodies.end();
            if (ownsA == ownsB || !a->getBroadphaseHandle() || !b->getBroadphaseHandle()
                || a->getBroadphaseHandle()->m_collisionFilterGroup != CollisionType_Dynamic
                || b->getBroadphaseHandle()->m_collisionFilterGroup != CollisionType_Dynamic)
                continue;
            for (int c = 0; c < manifold->getNumContacts(); ++c)
            {
                const double depth = -manifold->getContactPoint(c).getDistance();
                if (depth <= 0)
                    continue;
                penetration = std::max(penetration, depth);
                ++contacts;
            }
        }
        result["otherRagdollPenetration"] = penetration;
        result["otherRagdollContacts"] = contacts;
        return result;
    }

    namespace
    {
        std::pair<btVector3, btVector3> superKickCenter(const std::vector<btRigidBody*>& bodies)
        {
            btVector3 position(0, 0, 0), velocity(0, 0, 0);
            btScalar mass = 0;
            for (const auto* body : bodies)
            {
                const btScalar weight = 1 / body->getInvMass();
                position += body->getCenterOfMassPosition() * weight;
                velocity += body->getLinearVelocity() * weight;
                mass += weight;
            }
            return { position / mass, velocity / mass };
        }

        bool superKickSupported(btCollisionWorld& world, const std::vector<btRigidBody*>& bodies)
        {
            const auto owns = [&](const btCollisionObject* object) {
                return std::find(bodies.begin(), bodies.end(), object) != bodies.end();
            };
            auto* dispatcher = world.getDispatcher();
            for (int index = 0; index < dispatcher->getNumManifolds(); ++index)
            {
                const auto* manifold = dispatcher->getManifoldByIndexInternal(index);
                const bool first = owns(manifold->getBody0());
                if (!first && !owns(manifold->getBody1())) continue;
                const auto* other = first ? manifold->getBody1() : manifold->getBody0();
                const auto* proxy = other->getBroadphaseHandle();
                if (!proxy || !(proxy->m_collisionFilterGroup & SuperKick::WorldMask)) continue;
                for (int point = 0; point < manifold->getNumContacts(); ++point)
                {
                    const auto& contact = manifold->getContactPoint(point);
                    const auto normal = first ? contact.m_normalWorldOnB : -contact.m_normalWorldOnB;
                    if (contact.getDistance() <= 0 && normal.z() > btScalar(.5)) return true;
                }
            }
            return false;
        }
    }

    bool PhysicsTaskScheduler::hasActiveSuperKicks() const
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        return std::any_of(mSuperKicks.begin(), mSuperKicks.end(),
            [](const auto& item) { return !item.second.stopped; });
    }

    void PhysicsTaskScheduler::setSuperKickActors(const std::vector<SuperKickActor>& actors)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        mSuperKickActors.clear();
        mSuperKickActorVelocities.clear();
        mSuperKickActorRefs.clear();
        for (const auto& [actor, velocity, refNum] : actors)
            if (mCollisionObjects.contains(actor))
            {
                mSuperKickActors.insert(actor);
                mSuperKickActorVelocities.emplace(actor, Misc::Convert::toBullet(velocity));
                mSuperKickActorRefs.emplace(actor, refNum);
            }
    }

    void PhysicsTaskScheduler::startSuperKick(std::uint64_t token, std::uint64_t kickId,
        const std::vector<btRigidBody*>& bodies, const osg::Vec3f& velocity, const btCollisionObject* attacker)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        forgetSuperKickObject(bodies.front());
        auto& projectile = mSuperKicks[token];
        projectile.kickId = kickId;
        projectile.bodies = bodies;
        projectile.attacker = attacker;
        projectile.initialCenter = superKickCenter(bodies).first;
        projectile.direction = btVector3(velocity.x(), velocity.y(), 0).normalized();
        projectile.velocity = Misc::Convert::toBullet(velocity);
        if (attacker) projectile.hitActors.insert(attacker);
        // Launch the connected body with exact total COM momentum, while letting the
        // upper torso lead over distal limbs so arms & legs trail naturally
        // instead of flying as a rigid statue.
        const btVector3 spin = btVector3(0, 0, 1).cross(projectile.direction) * btScalar(3.6);
        const btVector3 chestCenter = projectile.initialCenter + btVector3(0, 0, 16);
        btScalar totalMass = 0, weightedMass = 0;
        std::vector<btScalar> shares(bodies.size(), btScalar(1));
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            const btScalar invM = bodies[i]->getInvMass();
            const btScalar m = invM > btScalar(0) ? btScalar(1) / invM : btScalar(0);
            const btScalar dist = (bodies[i]->getCenterOfMassPosition() - chestCenter).length();
            shares[i] = btClamped(btScalar(1) - btScalar(0.009) * dist, btScalar(0.50), btScalar(1));
            totalMass += m;
            weightedMass += m * shares[i];
        }
        const btScalar norm = (totalMass > btScalar(0) && weightedMass > btScalar(0))
            ? (totalMass / weightedMass) : btScalar(1);
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            auto* body = bodies[i];
            const auto linear = projectile.velocity * (shares[i] * norm)
                + spin.cross(body->getCenterOfMassPosition() - projectile.initialCenter);
            body->setLinearVelocity(linear);
            body->setInterpolationLinearVelocity(linear);
            body->setAngularVelocity(spin);
            body->setInterpolationAngularVelocity(spin);
            body->activate(true);
        }
    }

    std::map<std::string, double> PhysicsTaskScheduler::readSuperKick(std::uint64_t token) const
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        const auto found = mSuperKicks.find(token);
        if (found == mSuperKicks.end()) return {};
        const auto& p = found->second;
        std::map<std::string, double> result{
            { "active", p.stopped == 0 }, { "kickId", double(p.kickId) }, { "age", p.age },
            { "airborne", p.airborne }, { "stopReason", p.stopped },
            { "speed", p.velocity.length() }, { "forwardSpeed", p.velocity.dot(p.direction) },
            { "steps", p.steps }, { "sweeps", p.sweeps }, { "collisions", p.contacts },
            { "occluded", p.blocked }, { "rejectedSpeed", p.rejectedSpeed },
            { "lastPart", p.lastPart }, { "lastFraction", p.lastFraction },
            { "lastContactSpeed", p.lastContactSpeed }, { "lastOverlap", p.lastOverlap },
            { "lifetime", SuperKick::Lifetime }, { "momentumShare", SuperKick::MomentumShare }
        };
        for (int axis = 0; axis < 3; ++axis)
        {
            const std::string suffix(1, "XYZ"[axis]);
            result["velocity" + suffix] = p.velocity[axis];
            result["lastPoint" + suffix] = p.lastPoint[axis];
            result["lastNormal" + suffix] = p.lastNormal[axis];
            result["lastTransfer" + suffix] = p.lastTransfer[axis];
        }
        return result;
    }

    std::vector<PhysicsTaskScheduler::SuperKickContact> PhysicsTaskScheduler::takeSuperKickContacts()
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        std::vector<SuperKickContact> result;
        result.swap(mSuperKickContacts);
        return result;
    }

    void PhysicsTaskScheduler::cancelSuperKick(std::uint64_t token)
    {
        if (!token) return;
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        if (const auto found = mSuperKicks.find(token); found != mSuperKicks.end()) found->second.stopped = 4;
        std::erase_if(mSuperKickContacts, [token](const SuperKickContact& contact) { return contact.token == token; });
    }

    void PhysicsTaskScheduler::guardSuperKickSpawn(const std::vector<btRigidBody*>& bodies)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        for (auto* body : bodies)
            for (const auto& [existing, history] : mRagdollTransforms)
            {
                if (std::find(bodies.begin(), bodies.end(), existing) != bodies.end()) continue;
                auto* other = const_cast<btRigidBody*>(existing);
                if (!releasedGripOverlaps(*mCollisionWorld, body, other)) continue;
                body->setIgnoreCollisionCheck(other, true);
                other->setIgnoreCollisionCheck(body, true);
                mReleasedGripPairs.push_back({ body, other });
                invalidateReleasedPairs(*mCollisionWorld, body);
                invalidateReleasedPairs(*mCollisionWorld, other);
            }
    }

    void PhysicsTaskScheduler::forgetSuperKickObject(const btCollisionObject* object)
    {
        mSuperKickActors.erase(object);
        mSuperKickActorVelocities.erase(object);
        mSuperKickActorRefs.erase(object);
        for (auto it = mSuperKicks.begin(); it != mSuperKicks.end();)
            if (std::find(it->second.bodies.begin(), it->second.bodies.end(), object) != it->second.bodies.end())
            {
                const auto token = it->first;
                std::erase_if(mSuperKickContacts, [token](const SuperKickContact& c) { return c.token == token; });
                it = mSuperKicks.erase(it);
            }
            else
            {
                it->second.hitActors.erase(object);
                if (it->second.attacker == object) it->second.attacker = nullptr;
                ++it;
            }
        std::erase_if(mSuperKickContacts, [object](const SuperKickContact& c) { return c.actor == object; });
    }

    void PhysicsTaskScheduler::beforeSuperKickStep()
    {
        for (auto& [token, projectile] : mSuperKicks)
        {
            if (projectile.stopped) continue;
            projectile.before.clear(); projectile.linear.clear(); projectile.angular.clear();
            for (const auto* body : projectile.bodies)
            {
                projectile.before.push_back(body->getWorldTransform());
                projectile.linear.push_back(body->getLinearVelocity());
                projectile.angular.push_back(body->getAngularVelocity());
            }
            projectile.velocity = superKickCenter(projectile.bodies).second;
        }
    }

    void PhysicsTaskScheduler::afterSuperKickStep(btScalar duration)
    {
        for (auto& [token, p] : mSuperKicks)
        {
            if (p.stopped) continue;
            p.age += duration;
            ++p.steps;
            const auto [center, currentVelocity] = superKickCenter(p.bodies);
            if (!SuperKick::finite(center) || !SuperKick::finite(currentVelocity)) { p.stopped = 4; continue; }
            if (p.age > SuperKick::Lifetime) { p.stopped = 1; continue; }
            // A sleeping body resting on another ragdoll is no longer in flight,
            // even when it has no direct floor manifold of its own.
            if (std::all_of(p.bodies.begin(), p.bodies.end(), [](const auto* body) { return !body->isActive(); }))
            { p.stopped = 2; continue; }
            const bool supported = superKickSupported(*mCollisionWorld, p.bodies);
            p.unsupported = supported ? 0 : p.unsupported + duration;
            p.airborne = p.airborne || p.unsupported > btScalar(.025)
                || center.z() - p.initialCenter.z() > 8;
            std::vector<SuperKick::Witness> witnesses;
            for (unsigned part = 0; part < p.bodies.size(); ++part)
            {
                auto result = SuperKick::trace(*mCollisionWorld, *p.bodies[part], p.before[part],
                    p.bodies[part]->getWorldTransform(), mSuperKickActors);
                ++p.sweeps;
                p.blocked += result.blocked;
                for (auto hit : result.hits)
                {
                    const auto refNum = mSuperKickActorRefs.at(hit.actor);
                    if (p.hitActors.contains(hit.actor) || (refNum.isSet() && p.hitRefs.contains(refNum))) continue;
                    hit.part = part;
                    witnesses.push_back(hit);
                }
            }
            std::sort(witnesses.begin(), witnesses.end(), [](const auto& a, const auto& b) {
                if (a.fraction != b.fraction) return a.fraction < b.fraction;
                return a.part < b.part;
            });
            for (const auto& hit : witnesses)
            {
                const auto refNum = mSuperKickActorRefs.at(hit.actor);
                if (p.hitActors.contains(hit.actor) || (refNum.isSet() && p.hitRefs.contains(refNum))) continue;
                const btVector3 targetVelocity = mSuperKickActorVelocities.at(hit.actor);
                const auto contactVelocity = p.linear[hit.part]
                    + p.angular[hit.part].cross(hit.point - p.before[hit.part].getOrigin()) - targetVelocity;
                const btScalar approach = -contactVelocity.dot(hit.normal);
                if (approach < SuperKick::MinimumContactSpeed) { ++p.rejectedSpeed; continue; }
                // Every standard NPC ragdoll uses the same anatomical masses.
                // Transfer only a fraction of relative COM momentum and remove
                // it from the source. Ten victims cannot each inherit a fresh
                // 900 u/s launch. A victim never becomes another projectile.
                const auto sourceVelocity = superKickCenter(p.bodies).second;
                const auto relative = sourceVelocity - targetVelocity;
                const auto delta = SuperKick::transfer(relative);
                for (auto* body : p.bodies)
                    body->setLinearVelocity(body->getLinearVelocity() - delta);
                p.hitActors.insert(hit.actor);
                // A survivor keeps its identity even if a cell unload replaces
                // the capsule. Raw addresses are retired on deletion so an
                // unrelated NPC reusing an allocation remains eligible.
                if (refNum.isSet()) p.hitRefs.insert(refNum);
                ++p.contacts;
                p.lastPart = hit.part; p.lastPoint = hit.point; p.lastNormal = hit.normal;
                p.lastFraction = hit.fraction; p.lastContactSpeed = approach; p.lastOverlap = hit.overlap;
                p.lastTransfer = delta;
                mSuperKickContacts.push_back({ token, hit.actor, Misc::Convert::toOsg(delta) });
            }
            // Initial feet contact is expected during launch. Disarm only once
            // actual flight has occurred, or a failed launch stayed on support.
            if (supported && currentVelocity.z() > -30 && currentVelocity.z() < 30
                && ((p.airborne && p.age > btScalar(.08)) || p.age > btScalar(.25))) p.stopped = 3;
            p.velocity = superKickCenter(p.bodies).second;
        }
    }

    void PhysicsTaskScheduler::addRagdollBodies(const std::vector<btRigidBody*>& bodies,
        const std::vector<btTypedConstraint*>& constraints, btActionInterface* action,
        const std::optional<btVector3>& safeAnchor)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        if (safeAnchor)
        {
            sanitizeRagdollSpawnUnsafe(bodies, constraints, *safeAnchor);
        }
        mCollisionObjects.reserve(mCollisionObjects.size() + bodies.size());
        for (auto* body : bodies)
        {
            world->addRigidBody(body, CollisionType_Dynamic, sRagdollMask);
            mCollisionObjects.insert(body);
            const auto transform = body->getWorldTransform();
            mRagdollTransforms.emplace(body, RagdollTransformHistory{ transform, transform });
            mRagdollStepTransforms.emplace(body, transform);
        }
        for (auto* constraint : constraints)
        {
            world->addConstraint(constraint, false); // Per-pair exclusions are explicitly owned by the ragdoll.
            mRagdollConstraints.push_back(constraint);
        }
        if (action)
        {
            world->addAction(action);
            mRagdollActions.push_back(action);
        }
        // Eleven linked bodies benefit from the donor's firmer solver setting.
        world->getSolverInfo().m_numIterations = std::max(world->getSolverInfo().m_numIterations, 20);
    }

    void PhysicsTaskScheduler::sleepRagdollBodies(const std::vector<btRigidBody*>& bodies)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        for (auto* body : bodies)
        {
            if (!body)
                continue;
            body->setLinearVelocity(btVector3(0, 0, 0));
            body->setAngularVelocity(btVector3(0, 0, 0));
            body->setInterpolationLinearVelocity(btVector3(0, 0, 0));
            body->setInterpolationAngularVelocity(btVector3(0, 0, 0));
            body->clearForces();
            body->setActivationState(ISLAND_SLEEPING);
            if (auto it = mRagdollTransforms.find(body); it != mRagdollTransforms.end())
                it->second = RagdollTransformHistory{ body->getWorldTransform(), body->getWorldTransform() };
            if (auto it = mRagdollStepTransforms.find(body); it != mRagdollStepTransforms.end())
                it->second = body->getWorldTransform();
        }
    }

    void PhysicsTaskScheduler::removeRagdollBodies(const std::vector<btRigidBody*>& bodies,
        const std::vector<btTypedConstraint*>& constraints, btActionInterface* action)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        if (action)
        {
            world->removeAction(action);
            mRagdollActions.erase(std::remove(mRagdollActions.begin(), mRagdollActions.end(), action), mRagdollActions.end());
            if (mRagdollActions.empty())
            {
                world->getSolverInfo().m_numIterations = mBaselineSolverIterations;
                world->getSolverInfo().m_solverMode = mRagdollBaselineSolverMode;
            }
        }
        {
            std::lock_guard holdLock(mHoldStateMutex);
            for (auto* constraint : constraints)
            {
                mRagdollConstraints.erase(
                    std::remove(mRagdollConstraints.begin(), mRagdollConstraints.end(), constraint),
                    mRagdollConstraints.end());
                if (std::find(mHeldState.joints.begin(), mHeldState.joints.end(), constraint) == mHeldState.joints.end())
                    world->removeConstraint(constraint);
            }
        }
        for (auto* body : bodies)
        {
            forgetSuperKickObject(body);
            clearReleasedGripPairs(body);
            clearObjectTrackingUnsafe(body);
            mRagdollTransforms.erase(body);
            mRagdollStepTransforms.erase(body);
            mCollisionObjects.erase(body);
            world->removeRigidBody(body);
        }
    }

    PhysicsTaskScheduler::RagdollDetachSnapshot PhysicsTaskScheduler::detachRagdollConstraint(
        btTypedConstraint* constraint, btActionInterface* oldAction, btActionInterface* newAction,
        btRigidBody* detachedBody, const std::vector<btRigidBody*>& bodies,
        const std::vector<bool>& detachedMask, const std::vector<unsigned>& partFragments,
        const btVector3& cutVelocity, const btVector3& headAngularImpulse, bool corpseCut)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        RagdollDetachSnapshot result;
        if (oldAction && newAction)
            static_cast<RagdollStepAction*>(newAction)->inherit(
                *static_cast<RagdollStepAction*>(oldAction), constraint, mCollisionWorld);
        const auto isDetached = [&](std::size_t idx, btRigidBody* body) {
            return body == detachedBody || (idx < detachedMask.size() && detachedMask[idx]);
        };
        const auto isOtherFragment = [&](std::size_t idx, btRigidBody* body) {
            return !isDetached(idx, body) && idx < partFragments.size() && partFragments[idx] != 0u;
        };
        result.before = detachedBody->getWorldTransform();
        result.linearBefore = detachedBody->getLinearVelocity();
        result.angularBefore = detachedBody->getAngularVelocity();
        result.requestedVelocity = cutVelocity;
        result.requestedHeadImpulse = headAngularImpulse;
        result.launched = cutVelocity.length2() > 0;
        struct PartSnapshot
        {
            btRigidBody* body;
            btTransform transform;
            btVector3 linear, angular;
        };
        std::vector<PartSnapshot> retained;
        const auto momentum = [&](bool before) {
            RagdollDetachSnapshot::Momentum state;
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                btRigidBody* body = bodies[i];
                if (isDetached(i, body) || body->getInvMass() <= 0)
                    continue;
                const btScalar mass = 1 / body->getInvMass();
                state.mass += mass;
                state.center += body->getCenterOfMassPosition() * mass;
                state.linear += body->getLinearVelocity() * mass;
                if (before)
                    retained.push_back({ body, body->getWorldTransform(), body->getLinearVelocity(),
                        body->getAngularVelocity() });
            }
            if (state.mass > 0)
                state.center /= state.mass;
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                btRigidBody* body = bodies[i];
                if (isDetached(i, body) || body->getInvMass() <= 0)
                    continue;
                // Spin plus orbital angular momentum about the retained body's COM.
                state.angular += body->getInvInertiaTensorWorld().inverse() * body->getAngularVelocity()
                    + (body->getCenterOfMassPosition() - state.center)
                        .cross(body->getLinearVelocity() / body->getInvMass());
            }
            return state;
        };
        result.retainedBefore = momentum(true);
        // The old friction action also links the two bodies. Replace it in the
        // same critical section as the constraint; neither can survive the cut.
        if (oldAction)
        {
            world->removeAction(oldAction);
            mRagdollActions.erase(std::remove(mRagdollActions.begin(), mRagdollActions.end(), oldAction), mRagdollActions.end());
        }
        mRagdollConstraints.erase(
            std::remove(mRagdollConstraints.begin(), mRagdollConstraints.end(), constraint), mRagdollConstraints.end());
        world->removeConstraint(constraint);
        if (newAction)
        {
            world->addAction(newAction);
            mRagdollActions.push_back(newAction);
        }
        // Dark Messiah's Cut assigns the same directed linear velocity to the
        // retained body and fragment. Its separate fragment torque is additive.
        // Keep this in the constraint transaction: no intermediate pose/step.
        result.headAngularExpected = result.angularBefore;
        if (result.launched)
        {
            const bool isCreature = newAction
                && static_cast<const RagdollStepAction*>(newAction)->isCreature();
            if (corpseCut)
            {
                // On an already-lying corpse, leave the resting torso and previously
                // detached limbs alone; launch only the severed head cleanly off the neck.
                for (std::size_t i = 0; i < bodies.size(); ++i)
                {
                    btRigidBody* body = bodies[i];
                    if (isOtherFragment(i, body))
                        continue;
                    if (body == detachedBody)
                        body->setLinearVelocity(body->getLinearVelocity() + cutVelocity);
                    body->activate(true);
                }
            }
            else if (isCreature)
            {
                // On creatures with real flat-soled convex boots (e.g. Hircine, Giants, Draugr),
                // assigning identical horizontal velocity to every body with zero spin slides the
                // corpse upright on its feet like skis. Grade linear velocity by height (feet lag
                // behind ground friction) and add a natural tip-over tumble about the retained COM.
                btVector3 retCom(0, 0, 0);
                btScalar retMass = 0;
                btScalar zMin = BT_LARGE_FLOAT, zMax = -BT_LARGE_FLOAT;
                for (std::size_t i = 0; i < bodies.size(); ++i)
                {
                    btRigidBody* b = bodies[i];
                    if (isDetached(i, b) || isOtherFragment(i, b) || b->getInvMass() <= 0)
                        continue;
                    const btScalar m = btScalar(1) / b->getInvMass();
                    const btVector3 p = b->getCenterOfMassPosition();
                    retCom += p * m;
                    retMass += m;
                    zMin = btMin(zMin, p.z());
                    zMax = btMax(zMax, p.z());
                }
                if (retMass > 0)
                    retCom /= retMass;
                btVector3 dir(cutVelocity.x(), cutVelocity.y(), 0);
                if (dir.length2() > btScalar(1))
                    dir.normalize();
                else
                    dir.setValue(1, 0, 0);
                const btVector3 pitchAxis = btVector3(0, 0, 1).cross(dir);
                const btVector3 tipSpin = pitchAxis * btScalar(1.05) + dir * btScalar(1.55);
                const btScalar zSpan = btMax(zMax - zMin, btScalar(20));
                for (std::size_t i = 0; i < bodies.size(); ++i)
                {
                    btRigidBody* body = bodies[i];
                    if (isOtherFragment(i, body))
                        continue;
                    if (isDetached(i, body))
                        body->setLinearVelocity(cutVelocity);
                    else
                    {
                        const btVector3 p = body->getCenterOfMassPosition();
                        const btScalar hFrac = btClamped((p.z() - zMin) / zSpan, btScalar(0), btScalar(1));
                        const btScalar velShare = btScalar(0.30) + btScalar(0.70) * hFrac;
                        body->setLinearVelocity(cutVelocity * velShare + tipSpin.cross(p - retCom));
                        body->setAngularVelocity(tipSpin);
                    }
                    body->activate(true);
                }
            }
            else
            {
                for (std::size_t i = 0; i < bodies.size(); ++i)
                {
                    if (isOtherFragment(i, bodies[i]))
                        continue;
                    bodies[i]->setLinearVelocity(cutVelocity);
                    bodies[i]->activate(true);
                }
            }
            // User-requested separation: central impulse changes head velocity only,
            // without another torque, transform write, or intermediate physics step.
            const btScalar headLift = corpseCut ? btScalar(55) : btScalar(Misc::BrutalHeadSeparationSpeed);
            detachedBody->applyCentralImpulse(btVector3(0, 0, headLift)
                / detachedBody->getInvMass());
            result.headAngularExpected += detachedBody->getInvInertiaTensorWorld() * headAngularImpulse;
            result.unclampedHeadAngularSpeed = result.headAngularExpected.length();
            // The provided Source vphysics environment defaults to 3600 deg/s.
            // Its large cut torque reaches that cap; never feed an unbounded
            // converted torque velocity into Bullet's next solver step.
            constexpr btScalar angularLimit = 62.831853071795864;
            if (result.headAngularExpected.length2() > angularLimit * angularLimit)
                result.headAngularExpected *= angularLimit / result.headAngularExpected.length();
            detachedBody->applyTorqueImpulse(headAngularImpulse);
            detachedBody->setAngularVelocity(result.headAngularExpected);
            // Match rigid-body kinematics for any child parts attached to the head
            // (e.g. scamp ears) so internal head joints experience zero tear on frame 0.
            const btVector3 headOrigin = detachedBody->getCenterOfMassPosition();
            const btVector3 headLin = detachedBody->getLinearVelocity();
            const btVector3 headAng = detachedBody->getAngularVelocity();
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                btRigidBody* body = bodies[i];
                if (body != detachedBody && isDetached(i, body))
                {
                    body->setLinearVelocity(headLin + headAng.cross(body->getCenterOfMassPosition() - headOrigin));
                    body->setAngularVelocity(headAng);
                    body->activate(true);
                }
            }
        }
        detachedBody->activate(true);
        result.after = detachedBody->getWorldTransform();
        result.linearAfter = detachedBody->getLinearVelocity();
        result.angularAfter = detachedBody->getAngularVelocity();
        result.appliedHeadImpulse = detachedBody->getInvInertiaTensorWorld().inverse()
            * (result.angularAfter - result.angularBefore);
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            btRigidBody* body = bodies[i];
            result.partLinearAfter.push_back(body->getLinearVelocity());
            if (result.launched && (!isDetached(i, body) || body == detachedBody))
                result.targetLinearVelocityError = btMax(result.targetLinearVelocityError,
                    (body->getLinearVelocity() - cutVelocity
                        - (body == detachedBody ? btVector3(0, 0, Misc::BrutalHeadSeparationSpeed) : btVector3(0, 0, 0))).length());
        }
        result.retainedAfter = momentum(false);
        for (const PartSnapshot& part : retained)
        {
            const btTransform& after = part.body->getWorldTransform();
            for (int row = 0; row < 3; ++row)
            {
                result.retainedTransformError = btMax(result.retainedTransformError,
                    btFabs(part.transform.getOrigin()[row] - after.getOrigin()[row]));
                for (int column = 0; column < 3; ++column)
                    result.retainedTransformError = btMax(result.retainedTransformError,
                        btFabs(part.transform.getBasis()[row][column] - after.getBasis()[row][column]));
            }
            result.retainedLinearVelocityError = btMax(result.retainedLinearVelocityError,
                ((result.launched ? cutVelocity : part.linear) - part.body->getLinearVelocity()).length());
            result.retainedAngularVelocityError = btMax(result.retainedAngularVelocityError,
                (part.angular - part.body->getAngularVelocity()).length());
        }
        return result;
    }

    PhysicsTaskScheduler::RagdollTorsoDetachSnapshot PhysicsTaskScheduler::detachRagdollTorso(btTypedConstraint* constraint,
        btActionInterface* oldAction, btActionInterface* newAction,
        const std::vector<btRigidBody*>& bodies, std::size_t lowerAnchor, std::size_t upperAnchor,
        const std::vector<bool>& upperMask, const btVector3& cutVelocity,
        const btVector3& upperSeparation, const std::optional<std::array<btTransform, 2>>& desiredAnchors,
        bool corpseCut)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        RagdollTorsoDetachSnapshot result;
        const auto isUpper = [&](std::size_t i) { return i < upperMask.size() && upperMask[i]; };
        const auto finiteRigid = [](const btTransform& transform) {
            const auto& p = transform.getOrigin();
            if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) return false;
            const auto& basis = transform.getBasis();
            for (int row = 0; row < 3; ++row)
            {
                for (int column = 0; column < 3; ++column)
                    if (!std::isfinite(basis[row][column])) return false;
                if (btFabs(basis[row].length2() - 1) > btScalar(.001)) return false;
                for (int other = 0; other < row; ++other)
                    if (btFabs(basis[row].dot(basis[other])) > btScalar(.001)) return false;
            }
            return btFabs(basis.determinant() - 1) <= btScalar(.001);
        };
        const auto transformError = [](const btTransform& actual, const btTransform& expected) {
            btScalar error = 0;
            for (int row = 0; row < 3; ++row)
            {
                error = btMax(error, btFabs(actual.getOrigin()[row] - expected.getOrigin()[row]));
                for (int column = 0; column < 3; ++column)
                    error = btMax(error, btFabs(actual.getBasis()[row][column] - expected.getBasis()[row][column]));
            }
            return error;
        };
        // Finish validation and allocation before changing the controller,
        // constraints, contacts, or any body. A rejected pose still restores an
        // ordinary boolean cut using the caller's zero restoration velocity.
        std::vector<btTransform> restoredTransforms;
        if (desiredAnchors && lowerAnchor < bodies.size() && upperAnchor < bodies.size()
            && upperMask.size() == bodies.size() && finiteRigid((*desiredAnchors)[0])
            && finiteRigid((*desiredAnchors)[1]) && finiteRigid(bodies[lowerAnchor]->getWorldTransform())
            && finiteRigid(bodies[upperAnchor]->getWorldTransform()))
        {
            const std::array<btTransform, 2> delta{
                (*desiredAnchors)[0] * bodies[lowerAnchor]->getWorldTransform().inverse(),
                (*desiredAnchors)[1] * bodies[upperAnchor]->getWorldTransform().inverse() };
            restoredTransforms.reserve(bodies.size());
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                const auto target = delta[isUpper(i) ? 1 : 0] * bodies[i]->getWorldTransform();
                if (!finiteRigid(target) || !mRagdollTransforms.contains(bodies[i]))
                { restoredTransforms.clear(); break; }
                restoredTransforms.push_back(target);
            }
        }
        result.poseRestored = restoredTransforms.size() == bodies.size() && !restoredTransforms.empty();
        static_cast<RagdollStepAction*>(newAction)->inherit(
            *static_cast<RagdollStepAction*>(oldAction), constraint, world);
        world->removeAction(oldAction);
        mRagdollActions.erase(std::remove(mRagdollActions.begin(), mRagdollActions.end(), oldAction), mRagdollActions.end());
        mRagdollConstraints.erase(
            std::remove(mRagdollConstraints.begin(), mRagdollConstraints.end(), constraint), mRagdollConstraints.end());
        world->removeConstraint(constraint);
        world->addAction(newAction);
        mRagdollActions.push_back(newAction);
        const bool launch = !result.poseRestored && cutVelocity.length2() > 0;
        const bool isCreature = static_cast<const RagdollStepAction*>(newAction)->isCreature();
        btVector3 upperCom(0, 0, 0);
        btVector3 lowerCom(0, 0, 0);
        btVector3 upperSpin(0, 0, 0);
        btVector3 lowerSpin(0, 0, 0);
        btVector3 extraSeparation(0, 0, 0);
        if (launch && isCreature)
        {
            btScalar upperMass = 0;
            btScalar lowerMass = 0;
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                if (bodies[i]->getInvMass() <= 0) continue;
                const btScalar m = btScalar(1) / bodies[i]->getInvMass();
                if (isUpper(i))
                {
                    upperCom += bodies[i]->getCenterOfMassPosition() * m;
                    upperMass += m;
                }
                else
                {
                    lowerCom += bodies[i]->getCenterOfMassPosition() * m;
                    lowerMass += m;
                }
            }
            if (upperMass > 0)
                upperCom /= upperMass;
            if (lowerMass > 0)
                lowerCom /= lowerMass;
            // Set consistent opposite roll+pitch tumbles on both severed creature halves so
            // the upper half neither lands upright nor flips 180 deg onto its head, and the
            // lower half collapses off its legs instead of sliding into a standing A-frame arch.
            btVector3 dir(cutVelocity.x(), cutVelocity.y(), 0);
            if (dir.length2() > btScalar(1))
                dir.normalize();
            else
                dir.setValue(1, 0, 0);
            const btVector3 pitchAxis = btVector3(0, 0, 1).cross(dir);
            const btVector3 targetOmega = -pitchAxis * btScalar(1.9) + dir * btScalar(1.7);
            const btVector3 currentOmega = upperAnchor < bodies.size()
                ? bodies[upperAnchor]->getAngularVelocity() : btVector3(0, 0, 0);
            upperSpin = targetOmega - currentOmega;
            const btVector3 lowerTargetOmega = pitchAxis * btScalar(0.85) + dir * btScalar(1.85);
            const btVector3 lowerCurrentOmega = lowerAnchor < bodies.size()
                ? bodies[lowerAnchor]->getAngularVelocity() : btVector3(0, 0, 0);
            lowerSpin = lowerTargetOmega - lowerCurrentOmega;
            // Large creatures (e.g. minotaurs) have wide torsos/limbs that otherwise pile directly
            // onto their own sliding lower half; add a modest lateral clearance perpendicular to the cut.
            if (lowerAnchor < bodies.size())
            {
                const btScalar torsoHeight = upperCom.z() - bodies[lowerAnchor]->getCenterOfMassPosition().z();
                if (torsoHeight > btScalar(28))
                    extraSeparation = pitchAxis * btMin(btScalar(38), (torsoHeight - btScalar(28)) * btScalar(1.2));
            }
        }
        btScalar lowerZMin = BT_LARGE_FLOAT, lowerZMax = -BT_LARGE_FLOAT;
        btScalar upperMaxDist = btScalar(20);
        if (launch && isCreature)
        {
            const btVector3 upperOrigin = upperAnchor < bodies.size()
                ? bodies[upperAnchor]->getCenterOfMassPosition() : upperCom;
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                const btVector3 p = bodies[i]->getCenterOfMassPosition();
                if (isUpper(i))
                    upperMaxDist = btMax(upperMaxDist, (p - upperOrigin).length());
                else
                {
                    lowerZMin = btMin(lowerZMin, p.z());
                    lowerZMax = btMax(lowerZMax, p.z());
                }
            }
        }
        const btVector3 upperOrigin = upperAnchor < bodies.size()
            ? bodies[upperAnchor]->getCenterOfMassPosition() : upperCom;
        const btScalar lowerZSpan = btMax(lowerZMax - lowerZMin, btScalar(15));
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            auto* body = bodies[i];
            const auto before = body->getWorldTransform();
            const auto desiredTransform = result.poseRestored ? restoredTransforms[i] : before;
            // Let the sliced torso/pelvis core lead while distal arms/forearms/head and lower
            // boots lag behind by real inertia: arms immediately whip/flail in mid-air instead of
            // flying as a rigid statue, and lower halves sweep out from over flat boots.
            const btScalar distFrac = isUpper(i)
                ? btClamped((body->getCenterOfMassPosition() - upperOrigin).length() / upperMaxDist, btScalar(0), btScalar(1))
                : btClamped((body->getCenterOfMassPosition().z() - lowerZMin) / lowerZSpan, btScalar(0), btScalar(1));
            const btScalar upperCutShare = (i == upperAnchor) ? btScalar(1.0) : (btScalar(0.66) - btScalar(0.32) * distFrac);
            const btScalar upperSpinShare = (i == upperAnchor) ? btScalar(1.0) : btMax(btScalar(0), btScalar(0.20) - btScalar(0.20) * distFrac);
            const btScalar upperSepShare = (i == upperAnchor) ? btScalar(1.0) : (btScalar(0.40) - btScalar(0.25) * distFrac);
            const btScalar lowerCutShare = (i == lowerAnchor) ? btScalar(0.85) : (btScalar(0.22) + btScalar(0.55) * distFrac);
            const btScalar lowerSpinShare = (i == lowerAnchor) ? btScalar(1.0) : btScalar(0.65);
            const auto desiredAngular = result.poseRestored ? btVector3(0, 0, 0)
                : (launch && isCreature && !corpseCut)
                    ? (body->getAngularVelocity() + (isUpper(i) ? upperSpin * upperSpinShare : lowerSpin * lowerSpinShare))
                    : body->getAngularVelocity();
            const auto desiredLinear = result.poseRestored ? btVector3(0, 0, 0)
                : launch ? (corpseCut
                        ? (body->getLinearVelocity()
                            + (isUpper(i) ? (cutVelocity + upperSeparation + btVector3(0, 0, 25)) : btVector3(0, 0, 0)))
                        : isCreature
                        ? (isUpper(i)
                            ? cutVelocity * upperCutShare
                                + (upperSeparation + extraSeparation) * upperSepShare
                                + (upperSpin * upperSepShare).cross(body->getCenterOfMassPosition() - upperCom)
                            : cutVelocity * lowerCutShare
                                + (lowerSpin * lowerSpinShare).cross(body->getCenterOfMassPosition() - lowerCom))
                        : (cutVelocity + (isUpper(i) ? (upperSeparation + extraSeparation) : btVector3(0, 0, 0))))
                         : body->getLinearVelocity();
            if (result.poseRestored)
            {
                // Each fragment undergoes one rigid change of frame. Its joints
                // and individual limb angles remain internally unchanged.
                body->setCenterOfMassTransform(desiredTransform);
                body->setLinearVelocity(desiredLinear);
                body->setAngularVelocity(desiredAngular);
                body->setInterpolationWorldTransform(desiredTransform);
                body->setInterpolationLinearVelocity(btVector3(0, 0, 0));
                body->setInterpolationAngularVelocity(btVector3(0, 0, 0));
                body->clearForces();
                mRagdollTransforms.at(body) = RagdollTransformHistory{ desiredTransform, desiredTransform };
                result.poseRestoreDisplacement = btMax(result.poseRestoreDisplacement,
                    (desiredTransform.getOrigin() - before.getOrigin()).length());
                const auto a = before.getRotation(), b = desiredTransform.getRotation();
                const btScalar cosine = btClamped(btFabs(a.dot(b)) / btSqrt(a.length2() * b.length2()), btScalar(0), btScalar(1));
                result.poseRestoreRotation = btMax(result.poseRestoreRotation, 2 * btAcos(cosine));
            }
            else if (launch)
            {
                body->setLinearVelocity(desiredLinear);
                if (isCreature)
                    body->setAngularVelocity(desiredAngular);
            }
            body->activate(true);
            const auto& after = body->getWorldTransform();
            result.errors[0] = btMax(result.errors[0], transformError(after, desiredTransform));
            result.errors[1] = btMax(result.errors[1], (body->getLinearVelocity() - desiredLinear).length());
            result.errors[2] = btMax(result.errors[2], (body->getAngularVelocity() - desiredAngular).length());
        }
        if (result.poseRestored)
        {
            // Drop every stale contact from the coherent pre-cut pose before
            // the next solver step. Cross-fragment filters remain owned by the
            // new controller and rearm only after its normal clearance check.
            auto* cache = world->getBroadphase()->getOverlappingPairCache();
            for (auto* body : bodies) world->updateSingleAabb(body);
            for (auto* body : bodies)
                if (auto* proxy = body->getBroadphaseHandle())
                    cache->cleanProxyFromPairs(proxy, world->getDispatcher());
            const std::array<std::size_t, 2> anchorIndices{ lowerAnchor, upperAnchor };
            for (unsigned side = 0; side < 2; ++side)
                result.poseRestoreError = btMax(result.poseRestoreError,
                    transformError(bodies[anchorIndices[side]]->getWorldTransform(), (*desiredAnchors)[side]));
            result.poseAnchorDistance = (bodies[upperAnchor]->getWorldTransform().getOrigin()
                - bodies[lowerAnchor]->getWorldTransform().getOrigin()).length();
        }
        return result;
    }

    PhysicsTaskScheduler::RagdollLimbDetachSnapshot PhysicsTaskScheduler::detachRagdollLimbs(
        const std::vector<btTypedConstraint*>& constraints, btActionInterface* oldAction,
        btActionInterface* newAction, const std::vector<btRigidBody*>& bodies,
        const std::vector<unsigned>& partFragments,
        const btVector3& cutVelocity, const std::optional<std::vector<btTransform>>& desiredPose,
        unsigned newMask)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        RagdollLimbDetachSnapshot result;
        const auto isDetachedLimb = [&](std::size_t i) {
            const auto fragment = i < partFragments.size() ? partFragments[i] : 0u;
            return fragment >= 1 && fragment <= 4 && (newMask & (1u << (fragment - 1)));
        };
        result.poseRestored = desiredPose.has_value() && !bodies.empty() && desiredPose->size() == bodies.size();
        if (result.poseRestored)
            for (std::size_t i = 0; i < bodies.size(); ++i)
                if (!LimbSevering::finiteRigid((*desiredPose)[i]) || !mRagdollTransforms.contains(bodies[i]))
                { result.poseRestored = false; break; }
        // Controller links and collision fragment identities are prepared together.
        // Removed constraints must never remain in the soft/tone/friction drives.
        static_cast<RagdollStepAction*>(newAction)->inherit(
            *static_cast<RagdollStepAction*>(oldAction), nullptr, world);
        world->removeAction(oldAction);
        mRagdollActions.erase(std::remove(mRagdollActions.begin(), mRagdollActions.end(), oldAction), mRagdollActions.end());
        for (auto* constraint : constraints)
        {
            mRagdollConstraints.erase(
                std::remove(mRagdollConstraints.begin(), mRagdollConstraints.end(), constraint),
                mRagdollConstraints.end());
            world->removeConstraint(constraint);
        }
        world->addAction(newAction);
        mRagdollActions.push_back(newAction);
        const btVector3 separation = result.poseRestored ? btVector3(0, 0, 0)
            : LimbSevering::separationVelocity(cutVelocity);
        const bool isCreature = static_cast<const RagdollStepAction*>(newAction)->isCreature();
        const bool freshLimbCut = isCreature && !result.poseRestored && cutVelocity.length2() > 0;
        // Bullet's default btVector3 constructor leaves its scalars uninitialized.
        std::array<btVector3, 5> fragCom;
        for (auto& center : fragCom)
            center.setZero();
        std::array<btScalar, 5> fragMass{};
        btVector3 bodySpin(0, 0, 0), limbSpin(0, 0, 0);
        if (freshLimbCut)
        {
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                const unsigned frag = i < partFragments.size() ? partFragments[i] : 0u;
                if (frag >= fragCom.size() || bodies[i]->getInvMass() <= 0) continue;
                const btScalar m = btScalar(1) / bodies[i]->getInvMass();
                fragCom[frag] += bodies[i]->getCenterOfMassPosition() * m;
                fragMass[frag] += m;
            }
            for (std::size_t f = 0; f < fragCom.size(); ++f)
                if (fragMass[f] > 0)
                    fragCom[f] /= fragMass[f];
            // Tip the remaining body off-vertical (especially important for double-leg cuts and
            // upright bipedal creatures) while giving each severed limb a natural tumble spin.
            btVector3 dir(cutVelocity.x(), cutVelocity.y(), 0);
            if (dir.length2() > btScalar(1e-4))
                dir.normalize();
            else
                dir.setValue(1, 0, 0);
            const btVector3 toppleAxis = btVector3(0, 0, 1).cross(dir);
            bodySpin = toppleAxis * btScalar(2.6) + dir * btScalar(0.6);
            limbSpin = -toppleAxis * btScalar(3.8) + btVector3(0, 0, 2.2);
        }
        const auto transformError = [](const btTransform& actual, const btTransform& expected) {
            btScalar error = 0;
            for (int row = 0; row < 3; ++row)
            {
                error = btMax(error, btFabs(actual.getOrigin()[row] - expected.getOrigin()[row]));
                for (int column = 0; column < 3; ++column)
                    error = btMax(error, btFabs(actual.getBasis()[row][column] - expected.getBasis()[row][column]));
            }
            return error;
        };
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            auto* body = bodies[i];
            const unsigned frag = i < partFragments.size() ? partFragments[i] : 0u;
            // A later cut cannot kick, wake or move an already detached fragment.
            if (!result.poseRestored && frag != 0 && !isDetachedLimb(i))
                continue;
            if (body->isStaticOrKinematicObject())
                continue;
            const btVector3 spin = !freshLimbCut ? btVector3(0, 0, 0)
                : isDetachedLimb(i) ? limbSpin : bodySpin;
            const btVector3 lever = (freshLimbCut && frag < fragCom.size())
                ? (body->getCenterOfMassPosition() - fragCom[frag])
                : btVector3(0, 0, 0);
            const auto before = body->getWorldTransform();
            const auto desiredTransform = result.poseRestored ? (*desiredPose)[i] : before;
            const auto desiredAngular = result.poseRestored ? btVector3(0, 0, 0)
                : (body->getAngularVelocity() + spin);
            const auto desiredLinear = result.poseRestored ? btVector3(0, 0, 0)
                : body->getLinearVelocity() + (isDetachedLimb(i) ? separation : btVector3(0, 0, 0))
                    + spin.cross(lever);
            if (result.poseRestored)
            {
                body->setCenterOfMassTransform(desiredTransform);
                body->setLinearVelocity(desiredLinear);
                body->setAngularVelocity(desiredAngular);
                body->setInterpolationWorldTransform(desiredTransform);
                body->setInterpolationLinearVelocity(btVector3(0, 0, 0));
                body->setInterpolationAngularVelocity(btVector3(0, 0, 0));
                body->clearForces();
                mRagdollTransforms.at(body) = RagdollTransformHistory{ desiredTransform, desiredTransform };
            }
            else if (freshLimbCut)
            {
                body->setLinearVelocity(desiredLinear);
                body->setAngularVelocity(desiredAngular);
            }
            else if (separation.length2() > 0 && isDetachedLimb(i))
                body->setLinearVelocity(desiredLinear);
            body->activate(true);
            result.errors[0] = btMax(result.errors[0], transformError(body->getWorldTransform(), desiredTransform));
            result.errors[1] = btMax(result.errors[1], (body->getLinearVelocity() - desiredLinear).length());
            result.errors[2] = btMax(result.errors[2], (body->getAngularVelocity() - desiredAngular).length());
            if (result.poseRestored)
                result.poseRestoreError = btMax(result.poseRestoreError,
                    transformError(body->getWorldTransform(), (*desiredPose)[i]));
        }
        if (result.poseRestored)
        {
            auto* cache = world->getBroadphase()->getOverlappingPairCache();
            for (auto* body : bodies) world->updateSingleAabb(body);
            for (auto* body : bodies)
                if (auto* proxy = body->getBroadphaseHandle())
                    cache->cleanProxyFromPairs(proxy, world->getDispatcher());
        }
        return result;
    }

    std::vector<btTransform> PhysicsTaskScheduler::readRigidBodyTransforms(
        const std::vector<btRigidBody*>& bodies, std::vector<btVector3>* linear, std::vector<btVector3>* angular,
        std::vector<btTransform>* rendered, std::optional<float> interpolation) const
    {
        MaybeLock lock(mCollisionWorldMutex, mLockingPolicy);
        if (linear) linear->clear();
        if (angular) angular->clear();
        if (rendered) { rendered->clear(); rendered->reserve(bodies.size()); }
        const btScalar alpha = std::clamp(interpolation.value_or(mRagdollInterpolation), 0.f, 1.f);
        std::vector<btTransform> transforms;
        transforms.reserve(bodies.size());
        for (const auto* body : bodies)
        {
            transforms.push_back(body->getWorldTransform());
            if (rendered)
            {
                const auto history = mRagdollTransforms.find(body);
                if (history == mRagdollTransforms.end() || history->second.previous == history->second.current)
                    rendered->push_back(transforms.back());
                else
                {
                    const auto& [previous, current] = history->second;
                    auto rotation = current.getRotation();
                    const auto from = previous.getRotation();
                    if (from.dot(rotation) < 0)
                        rotation = btQuaternion(-rotation.x(), -rotation.y(), -rotation.z(), -rotation.w());
                    rendered->emplace_back(from.slerp(rotation, alpha), previous.getOrigin().lerp(current.getOrigin(), alpha));
                }
            }
            if (linear) linear->push_back(body->getLinearVelocity());
            if (angular) angular->push_back(body->getAngularVelocity());
        }
        return transforms;
    }

    void PhysicsTaskScheduler::disableDynamicObjects(bool props, bool equipment)
    {
        if (mDynamicObjects.empty() || (!props && !equipment)) return;
        waitForWorkers();
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        auto* world = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld);
        for (auto it = mDynamicObjects.begin(); it != mDynamicObjects.end(); )
        {
            const auto object = it->lock();
            if (!object) { it = mDynamicObjects.erase(it); continue; }
            const bool released = bool(object->getPtr().getRefData().getReleasedEquipment());
            if (!(released ? equipment : props)) { ++it; continue; }
            auto* body = btRigidBody::upcast(object->getCollisionObject());
            if (body)
            {
                clearObjectTrackingUnsafe(body);
                clearReleasedGripPairs(body);
                forgetSuperKickObject(body);
                mCollisionObjects.erase(body);
                mDynamicTransforms.erase(body);
                world->removeRigidBody(body);
                object->makeStatic();
                auto* collision = object->getCollisionObject();
                world->addCollisionObject(collision, CollisionType_World,
                    CollisionType_Actor | CollisionType_HeightMap | CollisionType_Projectile | CollisionType_Dynamic);
                mCollisionObjects.insert(collision);
            }
            it = mDynamicObjects.erase(it);
        }
    }

    void PhysicsTaskScheduler::resetDynamicObjectHistory(const Object& object)
    {
        if (const auto* body = btRigidBody::upcast(object.getCollisionObject()))
            if (const auto history = mDynamicTransforms.find(body); history != mDynamicTransforms.end())
                history->second.history.reset(body->getWorldTransform());
    }

    std::vector<PhysicsTaskScheduler::DynamicObjectTransform> PhysicsTaskScheduler::readDynamicObjectTransforms()
    {
        if (mDynamicObjects.empty())
            return {};
        // Match the ragdoll read boundary: finish this frame's pending outer
        // steps before publishing history with its residual clock. Waiting
        // under the collision-world mutex would block those same workers.
        waitForWorkers();
        // Snapshot every item and the shared render clock atomically. World
        // cell moves may remove objects after this lock is released.
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        std::vector<DynamicObjectTransform> result;
        result.reserve(mDynamicObjects.size());
        for (auto it = mDynamicObjects.begin(); it != mDynamicObjects.end(); )
        {
            if (const auto object = it->lock())
            {
                const auto* body = btRigidBody::upcast(object->getCollisionObject());
                const auto history = mDynamicTransforms.find(body);
                if (history != mDynamicTransforms.end())
                {
                    const bool isMissile = mSettlingMissiles.contains(body);
                    const bool settled = isMissile && !body->isStaticOrKinematicObject()
                        && body->getActivationState() == ISLAND_SLEEPING;
                    DynamicObjectTransform snapshot{ object->getPtr(), {}, {}, false, isMissile, settled };
                    if (object->takeDynamicTransforms(history->second.history.rendered(mRagdollInterpolation),
                            snapshot.authoritative, snapshot.rendered, snapshot.authoritativeChanged))
                        result.push_back(std::move(snapshot));
                }
                ++it;
            }
            else
                it = mDynamicObjects.erase(it);
        }
        return result;
    }

    void PhysicsTaskScheduler::removeCollisionObject(btCollisionObject* collisionObject)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        clearObjectTrackingUnsafe(collisionObject);
        forgetSuperKickObject(collisionObject);
        clearReleasedGripPairs(collisionObject);
        mCollisionObjects.erase(collisionObject);
        if (auto* body = btRigidBody::upcast(collisionObject))
        {
            mDynamicTransforms.erase(body);
            static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld)->removeRigidBody(body);
        }
        else
            mCollisionWorld->removeCollisionObject(collisionObject);
    }

    void PhysicsTaskScheduler::updateSingleAabb(const std::shared_ptr<PtrHolder>& ptr, bool immediate)
    {
        if (immediate || mNumThreads == 0)
        {
            updatePtrAabb(ptr);
        }
        else
        {
            MaybeExclusiveLock lock(mUpdateAabbMutex, mLockingPolicy);
            mUpdateAabb.insert(ptr);
        }
    }

    bool PhysicsTaskScheduler::getLineOfSight(
        const std::shared_ptr<Actor>& actor1, const std::shared_ptr<Actor>& actor2)
    {
        MaybeExclusiveLock lock(mLOSCacheMutex, mLockingPolicy);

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
        MaybeSharedLock lock(mLOSCacheMutex, mLockingPolicy);
        int job = 0;
        int numLOS = static_cast<int>(mLOSCache.size());
        while ((job = mNextLOS.fetch_add(1, std::memory_order_relaxed)) < numLOS)
        {
            auto& req = mLOSCache[job];
            auto actorPtr1 = req.mActors[0].lock();
            auto actorPtr2 = req.mActors[1].lock();

            if (req.mAge++ > mLOSCacheExpiry || !actorPtr1 || !actorPtr2)
                req.mStale = true;
            else
                req.mResult = hasLineOfSight(actorPtr1.get(), actorPtr2.get());
        }
    }

    void PhysicsTaskScheduler::updateAabbs()
    {
        MaybeExclusiveLock lock(mUpdateAabbMutex, mLockingPolicy);
        std::for_each(mUpdateAabb.begin(), mUpdateAabb.end(), [this](const std::weak_ptr<PtrHolder>& ptr) {
            auto p = ptr.lock();
            if (p != nullptr)
                updatePtrAabb(p);
        });
        mUpdateAabb.clear();
    }

    void PhysicsTaskScheduler::updatePtrAabb(const std::shared_ptr<PtrHolder>& ptr)
    {
        MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
        if (const auto actor = std::dynamic_pointer_cast<Actor>(ptr))
        {
            actor->updateCollisionObjectPosition();
            mCollisionWorld->updateSingleAabb(actor->getCollisionObject());
        }
        else if (const auto object = std::dynamic_pointer_cast<Object>(ptr))
        {
            if (object->commitPositionChange())
                resetDynamicObjectHistory(*object);
            mCollisionWorld->updateSingleAabb(object->getCollisionObject());
        }
        else if (const auto projectile = std::dynamic_pointer_cast<Projectile>(ptr))
        {
            projectile->updateCollisionObjectPosition();
            mCollisionWorld->updateSingleAabb(projectile->getCollisionObject());
        }
    }

    void PhysicsTaskScheduler::worker()
    {
        mWorkersSync->runWorker([this] {
            std::shared_lock lock(mSimulationMutex);
            doSimulation();
        });
    }

    void PhysicsTaskScheduler::updateActorsPositions()
    {
        const Visitors::UpdatePosition impl{ mCollisionWorld };
        const Visitors::WithLockedPtr<Visitors::UpdatePosition, MaybeExclusiveLock> vis{ impl, mCollisionWorldMutex,
            mLockingPolicy };
        for (Simulation& sim : *mSimulations)
            std::visit(vis, sim);
    }

    bool PhysicsTaskScheduler::hasLineOfSight(const Actor* actor1, const Actor* actor2)
    {
        btVector3 pos1 = Misc::Convert::toBullet(
            actor1->getCollisionObjectPosition() + osg::Vec3f(0, 0, actor1->getHalfExtents().z() * 0.9f)); // eye level
        btVector3 pos2 = Misc::Convert::toBullet(
            actor2->getCollisionObjectPosition() + osg::Vec3f(0, 0, actor2->getHalfExtents().z() * 0.9f));

        if ((pos2 - pos1).fuzzyZero())
            return true;

        btCollisionWorld::ClosestRayResultCallback resultCallback(pos1, pos2);
        resultCallback.m_collisionFilterGroup = CollisionType_AnyPhysical;
        resultCallback.m_collisionFilterMask = CollisionType_World | CollisionType_HeightMap | CollisionType_Door;

        MaybeLock lockColWorld(mCollisionWorldMutex, mLockingPolicy);
        mCollisionWorld->rayTest(pos1, pos2, resultCallback);

        return !resultCallback.hasHit();
    }

    void PhysicsTaskScheduler::doSimulation()
    {
        while (mRemainingSteps)
        {
            mPreStepBarrier->wait([this] { afterPreStep(); });
            int job = 0;
            const Visitors::Move impl{ mPhysicsDt, mCollisionWorld, *mWorldFrameData };
            const Visitors::WithLockedPtr<Visitors::Move, MaybeLock> vis{ impl, mCollisionWorldMutex, mLockingPolicy };
            while ((job = mNextJob.fetch_add(1, std::memory_order_relaxed)) < mNumJobs)
                std::visit(vis, (*mSimulations)[job]);

            mPostStepBarrier->wait([this] { afterPostStep(); });
        }

        refreshLOSCache();
        mPostSimBarrier->wait([this] { afterPostSim(); });
    }

    void PhysicsTaskScheduler::updateStats(
        Misc::FrameClock::time_point statsEpoch, unsigned int frameNumber, Misc::FrameStats& stats)
    {
        if (!stats.collectStats("engine"))
            return;
        if (mFrameNumber == frameNumber - 1)
        {
            stats.setAttribute(mFrameNumber, "physicsworker_time_begin", Misc::secondsBetween(mStatsEpoch, mTimeBegin));
            stats.setAttribute(mFrameNumber, "physicsworker_time_taken", Misc::secondsBetween(mTimeBegin, mTimeEnd));
            stats.setAttribute(mFrameNumber, "physicsworker_time_end", Misc::secondsBetween(mStatsEpoch, mTimeEnd));
        }
        mStatsEpoch = statsEpoch;
        mTimeBegin = Misc::FrameClock::now();
        mFrameNumber = frameNumber;
    }

    void PhysicsTaskScheduler::debugDraw()
    {
        MaybeSharedLock lock(mCollisionWorldMutex, mLockingPolicy);
        btIDebugDraw* debugDrawer = mCollisionWorld->getDebugDrawer();
        debugDrawer->clearLines();
        mCollisionWorld->debugDrawWorld();
        debugDrawer->flushLines();
    }

    void* PhysicsTaskScheduler::getUserPointer(const btCollisionObject* object) const
    {
        auto it = mCollisionObjects.find(object);
        if (it == mCollisionObjects.end())
            return nullptr;
        return (*it)->getUserPointer();
    }

    void PhysicsTaskScheduler::releaseSharedStates()
    {
        waitForWorkers();
        std::scoped_lock lock(mSimulationMutex, mUpdateAabbMutex);
        if (mSimulations != nullptr)
        {
            mSimulations->clear();
            mSimulations = nullptr;
        }
        mUpdateAabb.clear();
    }

    void PhysicsTaskScheduler::afterPreStep()
    {
        updateAabbs();
        if (!mRemainingSteps)
            return;
        const Visitors::PreStep impl{ mCollisionWorld };
        const Visitors::WithLockedPtr<Visitors::PreStep, MaybeExclusiveLock> vis{ impl, mCollisionWorldMutex,
            mLockingPolicy };
        for (auto& sim : *mSimulations)
            std::visit(vis, sim);
    }

    void PhysicsTaskScheduler::afterPostStep()
    {
        if (mRemainingSteps)
        {
            --mRemainingSteps;
            updateActorsPositions();
            // All worker sweeps have finished; no Bullet solver runs concurrently
            // with character queries. Query wrappers honor this exclusive lock.
            MaybeExclusiveLock lock(mCollisionWorldMutex, mLockingPolicy);
            for (auto& [body, history] : mRagdollTransforms)
                history.previous = history.current;
            // Ragdoll limbs turn fast enough on a hard landing (up to ~85 rad/s) that one
            // 1/60 s step solves their joints from too far apart: the elbows and neck opened
            // by up to 9 units. Sleeping corpses require no extra solver frequency; slowly
            // settling corpses drop from 4 substeps to 2.
            const bool activeRagdoll = std::any_of(mRagdollTransforms.begin(), mRagdollTransforms.end(),
                [](const auto& entry) { return entry.first->isActive(); });
            const bool activeDynamicProp = std::any_of(mDynamicTransforms.begin(), mDynamicTransforms.end(),
                [](const auto& entry) {
                    return !entry.first->isStaticOrKinematicObject() && entry.first->isActive();
                });
            bool fastRagdoll = false;
            {
                auto& info = static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld)->getSolverInfo();
                if (activeRagdoll && !mRagdollActions.empty())
                {
                    // Bullet stops solving contacts/friction after the global iteration
                    // count, even when a joint override extends the joint-only loop.
                    // Keep support contacts in the solve until the enhanced joints finish.
                    int iterations = 20;
                    for (btActionInterface* action : mRagdollActions)
                    {
                        auto* ragAction = static_cast<RagdollStepAction*>(action);
                        iterations = std::max(iterations, ragAction->solverIterations());
                        fastRagdoll = fastRagdoll || ragAction->needsFastSubsteps();
                    }
                    info.m_numIterations = iterations;
                    // Resolve sliding in the whole tangent plane, including velocity
                    // created by joint impulses after the initial tangent was chosen.
                    info.m_solverMode = mRagdollBaselineSolverMode;
                    if (iterations > 20)
                        info.m_solverMode |= SOLVER_USE_2_FRICTION_DIRECTIONS;
                }
                else
                {
                    info.m_numIterations = activeDynamicProp
                        ? std::max(mBaselineSolverIterations, 20) : mBaselineSolverIterations;
                    info.m_solverMode = mRagdollBaselineSolverMode;
                }
                // Keep articulated contacts in the joint velocity solve. Loose
                // props use split impulse to stack on thin world surfaces.
                info.m_splitImpulse = activeRagdoll ? 0 : 1;
                info.m_splitImpulsePenetrationThreshold = btScalar(-0.12);
            }
            const int substeps = activeRagdoll ? (fastRagdoll ? 4 : 2) : (activeDynamicProp ? 2 : 1);
            const btScalar subDt = mPhysicsDt / substeps;
            std::vector<std::pair<btRigidBody*, btTransform>> floorGuard;
            floorGuard.reserve(mDynamicTransforms.size());
            for (int i = 0; i < substeps; ++i)
            {
                updateReleasedGripPairs();
                for (btActionInterface* action : mRagdollActions)
                    static_cast<RagdollStepAction*>(action)->beforeStep(subDt);
                beforeSuperKickStep();
                floorGuard.clear();
                // Remember sleeping props too: a colliding item can wake a resting prop and
                // push it across a zero-thickness tabletop/shelf within this very substep.
                for (const auto& [body, history] : mDynamicTransforms)
                    if (!body->isStaticOrKinematicObject() && body->getInvMass() > btScalar(0))
                    {
                        if (body->isActive())
                        {
                            if (auto wallIt = mAuthoredWallAnchors.find(body); wallIt != mAuthoredWallAnchors.end())
                            {
                                enforceWallAnchorsUnsafe(const_cast<btRigidBody*>(body), wallIt->second, false);
                                mAuthoredWallAnchors.erase(wallIt);
                            }
                        }
                        floorGuard.emplace_back(const_cast<btRigidBody*>(body), body->getWorldTransform());
                    }
                // Retain nodes across substeps/frames; registration owns their lifetime.
                // Remember sleeping parts too: a contact can wake one during this step.
                for (auto& [body, pose] : mRagdollStepTransforms)
                    pose = body->getWorldTransform();
                applyWaterToDynamicPropsUnsafe(subDt);
                static_cast<btDiscreteDynamicsWorld*>(mCollisionWorld)->stepSimulation(subDt, 0);
                if (activeRagdoll)
                    separateRagdollIslandsUnsafe(subDt);
                keepDynamicObjectsAboveFloorUnsafe(floorGuard);
                wakeSleepingPropsAboveUnsafe(floorGuard);
                keepRagdollsOutOfStaticWorldUnsafe(mRagdollStepTransforms);
                afterSuperKickStep(subDt);
                updateFlyingObjectsUnsafe(subDt);
                collectDynamicImpactsUnsafe(subDt);
            }
            for (auto& [body, history] : mRagdollTransforms)
                history.current = body->getWorldTransform();
            settleDynamicPropsUnsafe(mPhysicsDt);
            for (auto& [body, prop] : mDynamicTransforms)
                prop.history.advance(body->getWorldTransform());
            mRagdollInterpolation = std::clamp(mTimeAccum / mPhysicsDt + float(mRemainingSteps), 0.f, 1.f);
        }
        mNextJob.store(0, std::memory_order_release);
    }

    void PhysicsTaskScheduler::afterPostSim()
    {
        {
            MaybeExclusiveLock lock(mLOSCacheMutex, mLockingPolicy);
            mLOSCache.erase(
                std::remove_if(mLOSCache.begin(), mLOSCache.end(), [](const LOSRequest& req) { return req.mStale; }),
                mLOSCache.end());
        }
        mTimeEnd = Misc::FrameClock::now();
        if (mWorkersSync != nullptr)
            mWorkersSync->workIsDone();
    }

    void PhysicsTaskScheduler::syncWithMainThread()
    {
        // Workers are joined/asleep here. Capture before exposing render updates.
        for (auto it = mDynamicObjects.begin(); it != mDynamicObjects.end(); )
        {
            if (auto object = it->lock())
            {
                object->captureDynamicTransform();
                ++it;
            }
            else
                it = mDynamicObjects.erase(it);
        }
        if (mSimulations == nullptr)
            return;
        const Visitors::Sync vis{ mAdvanceSimulation, mTimeAccum, mPhysicsDt, this };
        for (auto& sim : *mSimulations)
            std::visit(vis, sim);
        mSimulations->clear();
        mSimulations = nullptr;
    }

    // Attempt to acquire unique lock on mSimulationMutex while not all worker
    // threads are holding shared lock but will have to may lead to a deadlock because
    // C++ standard does not guarantee priority for exclusive and shared locks
    // for std::shared_mutex. For example microsoft STL implementation points out
    // for the absence of such priority:
    // https://docs.microsoft.com/en-us/windows/win32/sync/slim-reader-writer--srw--locks
    void PhysicsTaskScheduler::waitForRagdollStep()
    {
        waitForWorkers();
    }

    void PhysicsTaskScheduler::waitForWorkers()
    {
        if (mWorkersSync != nullptr)
            mWorkersSync->waitForWorkers();
    }
}
