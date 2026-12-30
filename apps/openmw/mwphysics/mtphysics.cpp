#include "mtphysics.hpp"
#include "bodypush.hpp"
#include "dynamics.hpp"
#include "joltfilters.hpp"
#include "joltlisteners.hpp"

#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsStepListener.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <ctime>
#include <exception>
#include <thread>

#include "components/debug/debuglog.hpp"
#include "components/misc/convert.hpp"
#include <components/physicshelpers/runtime.hpp>
#include <components/settings/values.hpp>

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/npcapproach.hpp"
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
    double processCpuSeconds()
    {
#if defined(CLOCK_PROCESS_CPUTIME_ID)
        timespec ts{};
        if (clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts) == 0)
            return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
#endif
        return 0.0;
    }

    double msSince(Misc::FrameClock::time_point begin, Misc::FrameClock::time_point end)
    {
        return Misc::secondsBetween(begin, end) * 1000.0;
    }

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

    bool isFiniteVec3(const osg::Vec3f& v)
    {
        return v.valid() && std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
    }

    bool isFiniteJoltVec3(const JPH::Vec3& v)
    {
        return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ());
    }

    void pushDynamicPropsForActors(JPH::PhysicsSystem& world, std::vector<MWPhysics::Simulation>& simulations,
        const auto& dynamicTransforms, const auto& flights)
    {
        if (dynamicTransforms.empty() || simulations.empty())
            return;

        JPH::AABox propEnvelope;
        bool envelopeBuilt = false;

        // Do not change a throw before the solver sees its first contact.
        // Overlap with the owner's crown is normal during an overhead release.
        const auto airborne = [&](const JPH::Body& body) {
            return std::any_of(flights.begin(), flights.end(), [&](const auto& flight) {
                return std::find(flight.parts.begin(), flight.parts.end(), &body) != flight.parts.end();
            });
        };
        struct PropLayerFilter final : JPH::ObjectLayerFilter
        {
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                return layer == MWPhysics::ObjectLayers::PROP;
            }
        };

        const JPH::SpecifiedBroadPhaseLayerFilter movingFilter(MWPhysics::BroadPhaseLayers::MOVING);
        const PropLayerFilter propFilter;
        auto& bodies = world.GetBodyInterfaceNoLock();
        const auto& lockInterface = world.GetBodyLockInterfaceNoLock();
        const auto& broadPhase = world.GetBroadPhaseQuery();

        for (auto& sim : simulations)
        {
            auto* actorSim = std::get_if<MWPhysics::ActorSimulation>(&sim);
            if (!actorSim)
                continue;
            auto locked = actorSim->lock();
            if (!locked.has_value())
                continue;
            const auto& [actor, frameDataRef] = *locked;
            const auto& frameData = frameDataRef.get();
            if (!actor || !actor->isActive() || actor->isRagdoll() || frameData.mInert
                || frameData.mSkipCollisionDetection
                || actor->getCollisionObject()->GetObjectLayer() != MWPhysics::ObjectLayers::ACTOR)
                continue;

            if (!envelopeBuilt)
            {
                envelopeBuilt = true;
                for (const auto& [body, _] : dynamicTransforms)
                {
                    if (!body || !body->IsDynamic() || !body->IsInBroadPhase()
                        || body->GetObjectLayer() != MWPhysics::ObjectLayers::PROP)
                        continue;
                    propEnvelope.Encapsulate(body->GetWorldSpaceBounds());
                }
                if (!propEnvelope.IsValid())
                    return;
            }

            const osg::Vec3f pos = frameData.mPosition;
            const osg::Vec3f prevPos = actor->getPreviousPosition();
            const osg::Vec3f half = actor->getHalfExtents();
            const float halfXY = std::max(half.x(), half.y());
            if (!isFiniteVec3(pos) || !isFiniteVec3(prevPos) || !std::isfinite(halfXY) || halfXY <= 0.f
                || !std::isfinite(frameData.mHalfExtentsZ))
                continue;

            const float feetZ = pos.z();
            const float topZ = feetZ + 2.f * frameData.mHalfExtentsZ;

            // 1. Overhead shed: keep props from balancing on the actor's flat head box.
            {
                const JPH::AABox overhead(
                    JPH::Vec3(pos.x() - halfXY - 6.f, pos.y() - halfXY - 6.f, topZ - 14.f),
                    JPH::Vec3(pos.x() + halfXY + 6.f, pos.y() + halfXY + 6.f, topZ + 22.f));
                if (propEnvelope.Overlaps(overhead))
                {
                    JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
                    broadPhase.CollideAABox(overhead, hits, movingFilter, propFilter);
                    for (const JPH::BodyID& id : hits.mHits)
                    {
                        JPH::BodyLockWrite bodyLock(lockInterface, id);
                        if (!bodyLock.SucceededAndIsInBroadPhase())
                            continue;
                        auto& body = bodyLock.GetBody();
                        if (!body.IsDynamic() || airborne(body))
                            continue;
                        const JPH::AABox propBounds = body.GetWorldSpaceBounds();
                        if (propBounds.mMin.GetZ() < topZ - 18.f)
                            continue;
                        const JPH::Vec3 com = JPH::Vec3(body.GetCenterOfMassPosition());
                        JPH::Vec3 out(com.GetX() - pos.x(), com.GetY() - pos.y(), 0.f);
                        const float dist = out.Length();
                        if (dist > 1.f)
                            out /= dist;
                        else
                        {
                            const float angle = static_cast<float>(id.GetIndex() % 12) * (2.f * JPH::JPH_PI / 12.f);
                            out = JPH::Vec3(std::cos(angle), std::sin(angle), 0.f);
                        }
                        JPH::Vec3 vel = body.GetLinearVelocity();
                        const float radial = vel.Dot(out);
                        const float targetRadial = 105.f;
                        if (radial < targetRadial)
                            vel += out * (targetRadial - radial);
                        if (vel.GetZ() < 24.f)
                            vel.SetZ(24.f);
                        const JPH::Vec3 angVel = body.GetAngularVelocity() + JPH::Vec3::sAxisZ().Cross(out) * 5.f;
                        if (!isFiniteJoltVec3(vel) || !isFiniteJoltVec3(angVel))
                            continue;
                        body.SetLinearVelocityClamped(vel);
                        body.SetAngularVelocityClamped(angVel);
                        bodyLock.ReleaseLock();
                        bodies.ActivateBody(id);
                    }
                }
            }

            // 2. Slide bowling scatter. Ordinary walking nudges clutter at contact.
            if (!isFiniteVec3(frameData.mSimulationVelocity))
                continue;
            osg::Vec3f hVel(frameData.mSimulationVelocity.x(), frameData.mSimulationVelocity.y(), 0.f);
            if ((frameData.mBrutalSliding || frameData.mBrutalSlideLow)
                && isFiniteVec3(frameData.mLocomotionVelocity))
            {
                const osg::Vec3f loco(frameData.mLocomotionVelocity.x(), frameData.mLocomotionVelocity.y(), 0.f);
                if (loco.length2() > hVel.length2())
                    hVel = loco;
            }
            const float hSpeed = hVel.length();
            if (!std::isfinite(hSpeed))
                continue;
            const bool sliding = frameData.mBrutalSliding || (frameData.mBrutalSlideLow && hSpeed > 60.f);
            if (!sliding)
                continue;

            osg::Vec3f dir = hSpeed > 1.f ? (hVel / hSpeed)
                : osg::Vec3f(std::sin(frameData.mRotation.y()), std::cos(frameData.mRotation.y()), 0.f);
            if (!isFiniteVec3(dir) || dir.normalize() < 0.01f)
                continue;
            const osg::Vec3f side(dir.y(), -dir.x(), 0.f);

            const float leadDist = 46.f;
            const float padXY = halfXY + 16.f;
            const float maxZ = feetZ + 56.f;
            const osg::Vec3f leadPos = pos + dir * leadDist;
            const float minX = std::min({ prevPos.x(), pos.x(), leadPos.x() }) - padXY;
            const float maxX = std::max({ prevPos.x(), pos.x(), leadPos.x() }) + padXY;
            const float minY = std::min({ prevPos.y(), pos.y(), leadPos.y() }) - padXY;
            const float maxY = std::max({ prevPos.y(), pos.y(), leadPos.y() }) + padXY;
            const JPH::AABox sweepBox(JPH::Vec3(minX, minY, feetZ - 6.f), JPH::Vec3(maxX, maxY, maxZ));
            if (!propEnvelope.Overlaps(sweepBox))
                continue;

            JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
            broadPhase.CollideAABox(sweepBox, hits, movingFilter, propFilter);
            for (const JPH::BodyID& id : hits.mHits)
            {
                JPH::BodyLockWrite bodyLock(lockInterface, id);
                if (!bodyLock.SucceededAndIsInBroadPhase())
                    continue;
                auto& body = bodyLock.GetBody();
                if (!body.IsDynamic() || airborne(body))
                    continue;
                const JPH::Vec3 com = JPH::Vec3(body.GetCenterOfMassPosition());
                const JPH::AABox propBounds = body.GetWorldSpaceBounds();
                if (propBounds.mMin.GetZ() > maxZ || propBounds.mMax.GetZ() < feetZ - 6.f)
                    continue;

                const osg::Vec3f rel(com.GetX() - pos.x(), com.GetY() - pos.y(), 0.f);
                const float fwdProj = rel * dir;
                const float sideProj = rel * side;
                const float propRadius = 0.5f * std::hypot(
                    propBounds.mMax.GetX() - propBounds.mMin.GetX(),
                    propBounds.mMax.GetY() - propBounds.mMin.GetY());

                if (std::abs(sideProj) > halfXY + propRadius + 14.f
                    || fwdProj < -halfXY - 10.f || fwdProj > halfXY + leadDist + propRadius)
                    continue;

                const float invMass = body.GetMotionProperties()->GetInverseMass();
                const float mass = invMass > 0.f ? 1.f / invMass : 1.f;
                const float lightScale = std::clamp(1.25f / std::sqrt(std::max(mass, 0.35f)), 0.55f, 1.35f);

                float latSign = sideProj >= 0.f ? 1.f : -1.f;
                if (std::abs(sideProj) < 4.f)
                    latSign = (id.GetIndex() & 1u) ? 1.f : -1.f;
                const float latWeight = std::clamp(0.28f + 0.38f * (std::abs(sideProj) / (halfXY + 16.f)),
                    0.28f, 0.72f);
                osg::Vec3f scatterOsg = dir + side * (latSign * latWeight);
                scatterOsg.normalize();
                const float effectiveSlideSpeed = std::max(hSpeed, 260.f);
                const float targetH = std::clamp(effectiveSlideSpeed * 0.95f * lightScale, 220.f, 560.f);
                const float targetZ = std::clamp((75.f + effectiveSlideSpeed * 0.14f) * lightScale, 60.f, 165.f);
                const float spinRate = 8.5f * lightScale;

                const JPH::Vec3 scatter(scatterOsg.x(), scatterOsg.y(), 0.f);
                JPH::Vec3 vel = body.GetLinearVelocity();
                const float curAlong = vel.Dot(scatter);
                if (curAlong >= targetH * 0.85f)
                    continue;

                vel += scatter * (targetH - curAlong);
                if (vel.GetZ() < targetZ)
                    vel.SetZ(targetZ);
                const JPH::Vec3 angVel = body.GetAngularVelocity() + JPH::Vec3::sAxisZ().Cross(scatter) * spinRate;
                if (!isFiniteJoltVec3(vel) || !isFiniteJoltVec3(angVel))
                    continue;
                body.SetLinearVelocityClamped(vel);
                body.SetAngularVelocityClamped(angVel);
                bodyLock.ReleaseLock();
                bodies.ActivateBody(id);
            }
        }
    }

    void pushWaterRagdollsForActors(JPH::PhysicsSystem& world, float waterHeight,
        std::vector<MWPhysics::Simulation>& simulations, const auto& ragdollTransforms, MWPhysics::BodyPushes& pushes)
    {
        if (ragdollTransforms.empty() || simulations.empty())
            return;

        JPH::AABox waterRagdollEnvelope;
        bool envelopeBuilt = false;

        const JPH::SpecifiedBroadPhaseLayerFilter movingFilter(MWPhysics::BroadPhaseLayers::MOVING);
        const JPH::SpecifiedObjectLayerFilter ragdollFilter(MWPhysics::ObjectLayers::RAGDOLL);
        const auto& lockInterface = world.GetBodyLockInterfaceNoLock();
        const auto& broadPhase = world.GetBroadPhaseQuery();
        const auto& narrowPhase = world.GetNarrowPhaseQuery();

        for (auto& sim : simulations)
        {
            auto* actorSim = std::get_if<MWPhysics::ActorSimulation>(&sim);
            if (!actorSim)
                continue;
            auto locked = actorSim->lock();
            if (!locked.has_value())
                continue;
            const auto& [actor, frameDataRef] = *locked;
            const auto& frameData = frameDataRef.get();
            if (!actor || !actor->isActive() || actor->isRagdoll() || frameData.mInert
                || frameData.mSkipCollisionDetection
                || actor->getCollisionObject()->GetObjectLayer() != MWPhysics::ObjectLayers::ACTOR)
                continue;

            if (!envelopeBuilt)
            {
                envelopeBuilt = true;
                for (const auto& [body, _] : ragdollTransforms)
                {
                    if (!body || !body->IsDynamic() || !body->IsInBroadPhase()
                        || body->GetObjectLayer() != MWPhysics::ObjectLayers::RAGDOLL)
                        continue;
                    const JPH::AABox bounds = body->GetWorldSpaceBounds();
                    if (bounds.mMin.GetZ() < waterHeight + 24.f)
                        waterRagdollEnvelope.Encapsulate(bounds);
                }
                if (!waterRagdollEnvelope.IsValid())
                    return;
            }

            const osg::Vec3f pos = frameData.mPosition;
            const osg::Vec3f prevPos = actor->getPreviousPosition();
            const osg::Vec3f half = actor->getHalfExtents();
            const float halfXY = std::max(half.x(), half.y());
            if (!isFiniteVec3(pos) || !isFiniteVec3(prevPos) || !std::isfinite(halfXY) || halfXY <= 0.f
                || !std::isfinite(frameData.mHalfExtentsZ))
                continue;

            const float minFeetZ = std::min(pos.z(), prevPos.z());
            if (minFeetZ > waterHeight + 24.f)
                continue;

            const osg::Vec3f simVel = frameData.mSimulationVelocity;
            const float speedSq = simVel.length2();
            if (!isFiniteVec3(simVel) || !std::isfinite(speedSq) || speedSq < 12.f * 12.f)
                continue;

            const float actorSpeed = std::sqrt(speedSq);
            const JPH::Vec3 velDir(simVel.x() / actorSpeed, simVel.y() / actorSpeed, simVel.z() / actorSpeed);
            const float maxTopZ = std::max(pos.z(), prevPos.z()) + 2.f * frameData.mHalfExtentsZ;
            const float padXY = halfXY + 6.f;
            const JPH::AABox sweepBox(
                JPH::Vec3(std::min(prevPos.x(), pos.x()) - padXY, std::min(prevPos.y(), pos.y()) - padXY,
                    minFeetZ - 6.f),
                JPH::Vec3(std::max(prevPos.x(), pos.x()) + padXY, std::max(prevPos.y(), pos.y()) + padXY,
                    std::min(maxTopZ + 6.f, waterHeight + 28.f)));
            if (!waterRagdollEnvelope.Overlaps(sweepBox))
                continue;

            JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
            broadPhase.CollideAABox(sweepBox, hits, movingFilter, ragdollFilter);
            if (hits.mHits.empty())
                continue;

            const float segDx = pos.x() - prevPos.x();
            const float segDy = pos.y() - prevPos.y();
            const float segLenSq = segDx * segDx + segDy * segDy;
            const float feetZ = pos.z();
            const float topZ = feetZ + 2.f * frameData.mHalfExtentsZ;

            for (const JPH::BodyID& id : hits.mHits)
            {
                JPH::BodyLockRead bodyLock(lockInterface, id);
                if (!bodyLock.SucceededAndIsInBroadPhase())
                    continue;
                const auto& body = bodyLock.GetBody();
                if (!body.IsDynamic() || body.GetObjectLayer() != MWPhysics::ObjectLayers::RAGDOLL)
                    continue;
                if (!MWPhysics::isWaterborneRagdoll(narrowPhase, body, waterHeight))
                    continue;

                const JPH::AABox bounds = body.GetWorldSpaceBounds();
                if (bounds.mMax.GetZ() < minFeetZ - 6.f || bounds.mMin.GetZ() > maxTopZ + 6.f)
                    continue;

                const JPH::Vec3 com = JPH::Vec3(body.GetCenterOfMassPosition());
                float t = 1.f;
                if (segLenSq > 1e-4f)
                    t = std::clamp(
                        ((com.GetX() - prevPos.x()) * segDx + (com.GetY() - prevPos.y()) * segDy) / segLenSq,
                        0.f, 1.f);
                const float closestX = prevPos.x() + segDx * t;
                const float closestY = prevPos.y() + segDy * t;
                const float clampedZ = std::clamp(com.GetZ(), feetZ, topZ);
                const float dx = com.GetX() - closestX;
                const float dy = com.GetY() - closestY;
                const float bodyR = std::clamp(bounds.GetExtent().Length(), 3.f, 24.f);
                if (dx * dx + dy * dy > JPH::Square(halfXY + bodyR + 4.f))
                    continue;

                const JPH::Vec3 toBody(dx, dy, com.GetZ() - clampedZ);
                const float toBodyLenSq = toBody.LengthSq();
                if (toBodyLenSq > 1.f && velDir.Dot(toBody / std::sqrt(toBodyLenSq)) < -0.25f)
                    continue;

                JPH::Vec3 outXY(dx, dy, 0.f);
                if (outXY.LengthSq() > 1.f)
                    outXY = outXY.Normalized();
                else
                {
                    JPH::Vec3 side(-velDir.GetY(), velDir.GetX(), 0.f);
                    if (side.LengthSq() > 1e-4f)
                        side = side.Normalized();
                    else
                        side = JPH::Vec3::sAxisX();
                    outXY = (id.GetIndex() & 1u) ? side : -side;
                }

                JPH::Vec3 outDir;
                if (velDir.GetZ() < -0.35f && com.GetZ() <= feetZ + 16.f)
                    outDir = (outXY * 0.55f + JPH::Vec3(0.f, 0.f, -0.835f)).Normalized();
                else if (toBodyLenSq > 1.f)
                    outDir = toBody / std::sqrt(toBodyLenSq);
                else
                    outDir = outXY;

                const JPH::Vec3 pushDir = (velDir * 0.65f + outDir * 0.35f).NormalizedOr(velDir);
                const float targetSpeed = std::clamp(actorSpeed * 1.15f, 45.f, 360.f);
                const JPH::RVec3 contactPoint(
                    std::clamp(closestX, bounds.mMin.GetX(), bounds.mMax.GetX()),
                    std::clamp(closestY, bounds.mMin.GetY(), bounds.mMax.GetY()),
                    std::clamp(clampedZ, bounds.mMin.GetZ(), bounds.mMax.GetZ()));
                bodyLock.ReleaseLock();
                pushes.add(id, contactPoint, pushDir, targetSpeed, frameData.mHalfExtentsZ, 0.f, 0.55f);
            }
        }
    }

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
                frameData.mPushbackResistDir = actor->getPushbackResistDir();
                frameData.mPushbackResistTime = actor->getPushbackResistTime();
                // Never consume an increment during a render frame with no physics
                // step: Sync deliberately does not publish results for such frames.
                if (mAdvanceSimulation)
                {
                    bool clear = false;
                    const osg::Vec3f delta = actor->consumeExternalVelocity(clear);
                    const osg::Vec3f rejectDir = actor->consumeRejectLocomotionDir();
                    if (clear)
                    {
                        frameData.mExternalVelocity = osg::Vec3f();
                        frameData.mLocomotionVelocity = osg::Vec3f();
                        frameData.mPushbackResistDir = osg::Vec3f();
                        frameData.mPushbackResistTime = 0.f;
                    }
                    else if (rejectDir.length2() > 0.5f)
                    {
                        auto rejectHorizontal = [&](osg::Vec3f& v) {
                            const float along = v.x() * rejectDir.x() + v.y() * rejectDir.y();
                            if (along < 0.f)
                            {
                                v.x() -= rejectDir.x() * along;
                                v.y() -= rejectDir.y() * along;
                            }
                        };
                        rejectHorizontal(frameData.mLocomotionVelocity);
                        rejectHorizontal(frameData.mExternalVelocity);
                        frameData.mPushbackResistDir = rejectDir;
                        frameData.mPushbackResistTime = 0.22f;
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
                        namespace K = MWPhysics::PlayerKinetics;
                        const auto* playerStats = frameData.mIsPlayer
                            ? &actor->getPtr().getClass().getCreatureStats(actor->getPtr())
                            : nullptr;
                        const float mult
                            = playerStats ? playerStats->mBrutalSlideEntryMultiplier : K::SlideEntrySpeedMultiplier;
                        const bool kinetic
                            = Settings::game().mBrutalEnabled && Settings::game().mKineticPlayerMovement;
                        float sprint = K::SprintSpeed;
                        if (playerStats && kinetic)
                        {
                            const float attribute = playerStats->getAttribute(ESM::Attribute::Speed).getModified();
                            sprint = K::sprintMotion(attribute).mSpeed;
                        }
                        const float maxEntrySpeed
                            = kinetic ? sprint * mult : std::min(std::max(sprint, speed) * mult, 1200.f);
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
                    if (isFiniteVec3(delta))
                        frameData.mExternalVelocity += delta;
                    const float speed = frameData.mExternalVelocity.length();
                    if (!isFiniteVec3(frameData.mExternalVelocity) || !std::isfinite(speed))
                        frameData.mExternalVelocity = osg::Vec3f();
                    else if (speed > 2000.f)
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
                // Consume once per actual physics tick, never once per render
                // frame or substep. From here on normal gravity and collision
                // response own the entire jump, even if the pose is interrupted.
                if (mAdvanceSimulation && !frameData.mIsPlayer)
                {
                    auto& stats = actor->getPtr().getClass().getCreatureStats(actor->getPtr());
                    if (!frameData.mInert)
                    {
                        auto& launch = stats.mBrutalLeapLaunch;
                        if (launch.z() > 0.f)
                        {
                            if (frameData.mIsOnGround && !frameData.mFlying && !isUnderWater(frameData))
                            {
                                frameData.mInertia = launch;
                                frameData.mIsOnGround = false;
                                frameData.mMovement = {};
                                actor->setLeapGravityActive(true);
                            }
                            else
                            {
                                stats.mBrutalNpcLeapDrop.reset();
                            }
                            launch = {};
                        }
                    }
                    if (actor->isLeapGravityActive()
                        && (frameData.mIsOnGround || frameData.mFlying || isUnderWater(frameData)
                            || actor->isRagdoll()))
                    {
                        actor->setLeapGravityActive(false);
                    }
                    frameData.mGravityScale = actor->isLeapGravityActive()
                        ? MWMechanics::NpcApproach::GravityMultiplier
                        : 1.f;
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
                            && !stats.inPairedAnimation() && !seq.isInCombat()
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
            const float mKinematicDt;
            void operator()(const LockedActorSimulation& sim) const
            {
                auto& frameData = sim.second.get();
                const auto& push = frameData.mBodyPush;
                if (push.body)
                    mPushes.add(push.body->GetID(), Misc::Convert::toJolt<JPH::RVec3>(push.point),
                        Misc::Convert::toJolt<JPH::Vec3>(push.direction), push.speed, frameData.mHalfExtentsZ,
                        push.slideStep, push.body->GetObjectLayer() == MWPhysics::ObjectLayers::FURNITURE
                            ? .65f * frameData.mFurniturePushScale : .65f);
                if (push.slideStep > 0.f)
                {
                    // Only the player uses kinetic movement. Commit once,
                    // after Jolt, so interpolation sees both ends of the step.
                    mSlidingPlayer = sim;
                    return;
                }
                commit(sim, mKinematicDt);
            }
            static void commit(const LockedActorSimulation& sim, float kinematicDt = 0.f)
            {
                auto& [actor, frameDataRef] = sim;
                auto& frameData = frameDataRef.get();
                if (actor->setPosition(frameData.mPosition))
                {
                    frameData.mPosition = actor->getPosition(); // account for potential position change made by script
                    actor->updateCollisionObjectPosition(kinematicDt);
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

        struct SnapKinematic
        {
            void operator()(const LockedActorSimulation& sim) const
            {
                sim.first->snapKinematicPosition();
            }
            void operator()(const LockedProjectileSimulation&) const {}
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
                    if (!frameData.mStandingOn.IsInvalid())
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
                    actor->setPushbackResist(frameData.mPushbackResistDir, frameData.mPushbackResistTime);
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
                        if (positionAccepted && !frameData.mActorPush.body.IsInvalid())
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
        template <std::size_t BatchSize = 4, class F>
        void parallelFor(JPH::JobSystem& jobs, std::size_t count, F&& f)
        {
            const auto numJobs = std::min<std::size_t>(jobs.GetMaxConcurrency(), (count + BatchSize - 1) / BatchSize);
            if (numJobs < 2)
            {
                for (std::size_t i = 0; i < count; ++i)
                    f(i);
                return;
            }
            auto* barrier = jobs.CreateBarrier();
            if (!barrier)
            {
                for (std::size_t i = 0; i < count; ++i)
                    f(i);
                return;
            }
            std::atomic_size_t cursor{ 0 };
            std::atomic_bool failed{ false };
            std::exception_ptr firstError;
            std::mutex errorMutex;
            auto run = [&] {
                for (;;)
                {
                    if (failed.load(std::memory_order_relaxed))
                        break;
                    const auto i = cursor.fetch_add(1, std::memory_order_relaxed);
                    if (i >= count)
                        break;
                    try
                    {
                        f(i);
                    }
                    catch (...)
                    {
                        failed.store(true, std::memory_order_relaxed);
                        std::lock_guard lock(errorMutex);
                        if (!firstError)
                            firstError = std::current_exception();
                        break;
                    }
                }
            };
            {
                struct BarrierGuard
                {
                    JPH::JobSystem& jobs;
                    JPH::JobSystem::Barrier* barrier;
                    ~BarrierGuard()
                    {
                        jobs.WaitForJobs(barrier);
                        jobs.DestroyBarrier(barrier);
                    }
                } guard{ jobs, barrier };
                for (std::size_t i = 1; i < numJobs; ++i)
                    barrier->AddJob(jobs.CreateJob("OpenMW casts", JPH::Color::sBlue, run));
                run();
            }
            if (firstError)
                std::rethrow_exception(firstError);
        }
    }

    void PhysicsTaskScheduler::buildRagdollShapes(std::size_t count, const std::function<void(std::size_t)>& build)
    {
        // A single hand or foot hull already costs more than a batch of casts.
        // Keep exceptions inside the barrier until all workers release the pose.
        std::exception_ptr error;
        std::mutex errorMutex;
        parallelFor<1>(*mJobs, count, [&](std::size_t i) {
            try
            {
                build(i);
            }
            catch (...)
            {
                std::lock_guard lock(errorMutex);
                if (!error)
                    error = std::current_exception();
            }
        });
        if (error)
            std::rethrow_exception(error);
    }

    void BodyActivationTracker::onActivated(const JPH::BodyID& id)
    {
        const auto idx = static_cast<std::size_t>(id.GetIndex());
        if (idx >= mBucket.size())
            return;
        const auto* body = mWorld.GetBodyLockInterfaceNoLock().TryGetBody(id);
        std::uint8_t next = 0;
        if (body && body->IsDynamic())
        {
            const auto group = Layers::group(body->GetObjectLayer());
            if (group == Layers::RAGDOLL)
                next = 1;
            else if (group == Layers::PROP)
                next = 2;
        }
        const std::uint8_t prev = mBucket[idx].exchange(next, std::memory_order_relaxed);
        if (prev != next)
        {
            addBucket(prev, -1);
            addBucket(next, 1);
        }
    }

    void BodyActivationTracker::onDeactivated(const JPH::BodyID& id)
    {
        const auto idx = static_cast<std::size_t>(id.GetIndex());
        if (idx >= mBucket.size())
            return;
        const std::uint8_t prev = mBucket[idx].exchange(0, std::memory_order_relaxed);
        if (prev != 0)
            addBucket(prev, -1);
    }

    class DynamicsStepListener final : public JPH::PhysicsStepListener
    {
    public:
        explicit DynamicsStepListener(PhysicsTaskScheduler& scheduler)
            : mScheduler(scheduler)
        {
        }

        void OnStep(const JPH::PhysicsStepListenerContext& context) override
        {
            mScheduler.applyWaterToDynamicProps(context.mDeltaTime);
        }

    private:
        PhysicsTaskScheduler& mScheduler;
    };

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
        : mTrees(mLayers, mPairs)
        , mContacts(std::make_unique<ContactEvents>())
        , mAllocator(std::make_unique<JPH::TempAllocatorImplWithMallocFallback>(32 * 1024 * 1024))
        , mLastDynamicsStepDt(physicsDt)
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
        constexpr unsigned maxBodies = 131072;
        mWorld.Init(maxBodies, 0, maxBodies, 65536, mLayers, mTrees, mPairs);
        mActivationTracker = std::make_unique<BodyActivationTracker>(mWorld, maxBodies);
        mStepListener = std::make_unique<DynamicsStepListener>(*this);
        mWorld.SetBodyActivationListener(mActivationTracker.get());
        mWorld.SetContactListener(mContacts.get());
        mWorld.AddStepListener(mStepListener.get());
        mWorld.SetSimCollideBodyVsBody(collideBodies);
        // Game units (roughly 70 per metre). Calibrate Jolt tolerances cleanly
        // to game units rather than overriding solver iterations or toggling
        // settings mid-simulation on arbitrary body-count thresholds.
        mWorld.SetGravity(JPH::Vec3(0, 0, -627.2f));
        auto settings = mWorld.GetPhysicsSettings();
        settings.mSpeculativeContactDistance = .7f;
        settings.mPenetrationSlop = .09f;
        settings.mMaxPenetrationDistance = 12.f;
        settings.mLinearCastThreshold = .5f;
        settings.mLinearCastMaxPenetration = .12f;
        settings.mMinVelocityForRestitution = 64.f;
        settings.mPointVelocitySleepThreshold = 6.5f;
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
        if (mStepListener)
            mWorld.RemoveStepListener(mStepListener.get());
        mWorld.SetBodyActivationListener(nullptr);
        mWorld.SetContactListener(nullptr);
        assert(mWorld.GetNumBodies() == 0);
    }

    void PhysicsTaskScheduler::optimize()
    {
        mWorld.OptimizeBroadPhase();
        mBroadPhaseRemovals = 0;
        mBroadPhaseUpdatesSinceRemoval = 0;
    }

    void PhysicsTaskScheduler::recordBroadPhaseRemovals(std::size_t count)
    {
        if (count == 0)
            return;
        mBroadPhaseRemovals += count;
        mBroadPhaseUpdatesSinceRemoval = 0;
        if (!mSuppressBroadPhaseReclaim && mBroadPhaseRemovals >= sBroadPhaseReclaimThreshold * 4)
            optimize();
    }

    JPH::Body* PhysicsTaskScheduler::createPhysicsBody(const JPH::BodyCreationSettings& settings)
    {
        if (auto* body = bodies().CreateBody(settings))
            return body;
        throw std::runtime_error("Jolt body capacity exceeded");
    }

    void PhysicsTaskScheduler::addCollisionObject(JPH::Body* body, bool activate)
    {
        if (body->GetObjectLayer() == ObjectLayers::LOOSE_MESH && body->IsDynamic())
            mLooseTransforms.try_emplace(body, body->GetCenterOfMassTransform());
        else if (body->GetObjectLayer() == ObjectLayers::RAGDOLL && body->IsDynamic())
            mRagdollTransforms.try_emplace(body, body->GetCenterOfMassTransform());
        bodies().AddBody(body->GetID(), activate ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
    }

    JPH::RMat44 PhysicsTaskScheduler::renderedLooseMeshTransform(const JPH::Body& body) const
    {
        if (!body.IsActive())
            return body.GetWorldTransform();
        const auto it = mLooseTransforms.find(&body);
        if (it == mLooseTransforms.end())
            return body.GetWorldTransform();
        const auto center = it->second.rendered(mRagdollInterpolation);
        return dynamicItemRoot(center, body.GetShape()->GetCenterOfMass(), 1.f);
    }

    JPH::RMat44 PhysicsTaskScheduler::renderedSeveredHandTransform(const JPH::Body& body) const
    {
        if (!body.IsActive())
            return body.GetWorldTransform();
        const auto it = mRagdollTransforms.find(&body);
        if (it == mRagdollTransforms.end())
            return body.GetWorldTransform();
        const auto center = it->second.rendered(mRagdollInterpolation);
        return dynamicItemRoot(center, body.GetShape()->GetCenterOfMass(), 1.f);
    }

    void PhysicsTaskScheduler::forgetBodyExclusions(const JPH::Body& body)
    {
        if (mContacts)
            mContacts->forget(mWorld, body);
    }

    void PhysicsTaskScheduler::destroyCollisionObject(JPH::Body* body)
    {
        if (!body)
            return;
        if (body->GetObjectLayer() == ObjectLayers::LOOSE_MESH)
            mLooseTransforms.erase(body);
        forgetBody(body);
        const auto id = body->GetID();
        const bool removedFromBroadPhase = body->IsInBroadPhase();
        if (removedFromBroadPhase)
            bodies().RemoveBody(id);
        bodies().DestroyBody(id);
        if (removedFromBroadPhase)
            recordBroadPhaseRemovals(1);
    }

    PtrHolder* PhysicsTaskScheduler::getUserPointer(const JPH::Body* object) const
    {
        return object ? Misc::Convert::toPointerFromUserData<PtrHolder>(object->GetUserData()) : nullptr;
    }

    PtrHolder* PhysicsTaskScheduler::getUserPointer(JPH::BodyID id) const
    {
        if (id.IsInvalid())
            return nullptr;
        return getUserPointer(mWorld.GetBodyLockInterfaceNoLock().TryGetBody(id));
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

    bool PhysicsTaskScheduler::hasActiveDynamics() const
    {
        return hasTrackedDynamics()
            && (mActivationTracker->activeRagdolls() > 0 || mActivationTracker->activeProps() > 0
                || mWorld.GetNumActiveBodies(JPH::EBodyType::RigidBody) > 0
                || hasActiveSuperKicks() || !mFlyingObjects.empty());
    }

    void PhysicsTaskScheduler::applyQueuedMovements(float frameDt, float& timeAccum,
        std::vector<Simulation>& simulations, Misc::FrameClock::time_point statsEpoch, unsigned int frameNumber,
        Misc::FrameStats& stats)
    {
        const auto start = Misc::FrameClock::now();
        auto& tel = mFrameTelemetry;
        tel.actorMoveMs = 0.0;
        tel.dynamicsTotalMs = 0.0;
        tel.joltUpdateMs = 0.0;
        tel.joltUpdateCpuMs = 0.0;
        tel.ragdollHooksMs = 0.0;
        tel.substepDecisionMs = 0.0;
        tel.contactProcessMs = 0.0;
        tel.transformHistoryMs = 0.0;
        tel.syncAndLosMs = 0.0;
        tel.outerSteps = 0;
        tel.dynamicsSteps = 0;
        tel.joltUpdateCalls = 0;
        tel.joltCollisionSteps = 0;

        const float preStepTimeAccum = timeAccum;
        auto [numSteps, dt] = calculateStepConfig(timeAccum);
        tel.outerSteps = numSteps;
        timeAccum -= numSteps * dt;

        // Decouple active Jolt dynamics to 120Hz (half of the 60Hz actor step) so
        // high-FPS frames run one short Jolt step each instead of stalling every 2-3
        // frames with a multi-substep 16.67ms burst. Under heavy crowd load (>120 active
        // bodies), keep 60Hz and coalesce multi-step frames into a single Jolt update.
        const bool heavyDynamics
            = mActivationTracker->activeRagdolls() + mActivationTracker->activeProps() > 120;
        const float dynamicsTargetDt = heavyDynamics ? mDefaultPhysicsDt : std::min(mDefaultPhysicsDt, 1.f / 120.f);
        const bool activeDynamics = hasActiveDynamics();
        if (activeDynamics || mHasUnsettledHistory)
            mDynamicsTimeAccum = std::min(mDynamicsTimeAccum + frameDt, preStepTimeAccum);
        else
            mDynamicsTimeAccum = preStepTimeAccum;

        const auto tInit0 = Misc::FrameClock::now();
        for (auto& sim : simulations)
            std::visit(Visitors::InitPosition{ &mWorld, numSteps != 0 }, sim);
        tel.stepPrepMs += msSince(tInit0, Misc::FrameClock::now());

        bool dynamicsStepped = false;
        if (numSteps)
        {
            const WorldFrameData worldData;
            const Visitors::PreStep prepare{ &mWorld };
            const Visitors::Move move{ dt, &mWorld, worldData };
            for (unsigned step = 0; step < numSteps; ++step)
            {
                const auto tActor0 = Misc::FrameClock::now();
                parallelFor(*mJobs, simulations.size(), [&](std::size_t i) {
                    std::visit(Visitors::WithLockedPtr{ prepare }, simulations[i]);
                    std::visit(Visitors::WithLockedPtr{ move }, simulations[i]);
                });
                BodyPushes pushes(mWorld);
                std::optional<LockedActorSimulation> slidingPlayer;
                const float kinematicDt = hasTrackedDynamics() ? dt : 0.f;
                const Visitors::UpdatePosition update{ pushes, slidingPlayer, kinematicDt };
                for (auto& sim : simulations)
                    std::visit(Visitors::WithLockedPtr{ update }, sim);
                if (!mDynamicTransforms.empty())
                    pushDynamicPropsForActors(mWorld, simulations, mDynamicTransforms, mFlyingObjects);
                if (mWaterEnabled && !mRagdollTransforms.empty())
                    pushWaterRagdollsForActors(mWorld, mWaterHeight, simulations, mRagdollTransforms, pushes);
                const auto tDyn0 = Misc::FrameClock::now();
                tel.actorMoveMs += msSince(tActor0, tDyn0);

                // Check whether any actor activated MoveKinematic so dynamic prop
                // pushing always sees an immediate Jolt step on this actor tick.
                bool anyKinematicActorActive = false;
                if (kinematicDt > 0.f)
                {
                    for (auto& sim : simulations)
                    {
                        if (auto* actorSim = std::get_if<ActorSimulation>(&sim))
                        {
                            if (const auto locked = actorSim->lock())
                            {
                                if (const auto* body = locked->first->getCollisionObject(); body && body->IsActive())
                                {
                                    anyKinematicActorActive = true;
                                    break;
                                }
                            }
                        }
                    }
                }

                // MoveKinematic and push forces are rescaled by at most 2x. Keep the
                // corresponding time floor even when the actor tick expands under load.
                const float immediateDt = std::min(dt, std::max(dynamicsTargetDt, dt * .5f));
                float dynDt = 0.f;
                const unsigned stepsLeft = numSteps - step;
                if (!activeDynamics && !mHasUnsettledHistory)
                {
                    // Sleeping fast-path: keep cooldowns/hooks on the normal 60Hz tick.
                    dynDt = dt;
                    mDynamicsTimeAccum = timeAccum;
                }
                else if (numSteps > 1)
                {
                    if (heavyDynamics && !slidingPlayer && pushes.motors().empty())
                    {
                        // Heavy crowd catch-up: run ONE coalesced Jolt step on the final
                        // actor tick instead of 2-4 full Jolt updates in the same frame,
                        // even when an actor is walking through the pile (velScale bounds
                        // kinematic push velocity to [0.5x, 2x] below).
                        if (stepsLeft == 1)
                        {
                            const float maxDynDt = mDefaultPhysicsDt * 2.0f;
                            const float minDynDt = std::min(dt, maxDynDt);
                            const float totalToConsume = std::max(0.f, mDynamicsTimeAccum - timeAccum);
                            dynDt = std::clamp(totalToConsume, minDynDt, maxDynDt);
                            mDynamicsTimeAccum = timeAccum;
                        }
                        else
                        {
                            dynDt = 0.f;
                        }
                    }
                    else
                    {
                        // Multi-step catch-up: consume ONLY the remaining dynamics time needed
                        // to align with the actor clock without double-counting any prior
                        // intermediate 120Hz half-step.
                        const float totalToConsume = std::max(0.f, mDynamicsTimeAccum - timeAccum);
                        const float reservedForLater = static_cast<float>(stepsLeft - 1) * dt;
                        dynDt = std::clamp(totalToConsume - reservedForLater, 0.f, dt);
                        const bool needsImmediateStep
                            = anyKinematicActorActive || slidingPlayer || !pushes.motors().empty();
                        if (needsImmediateStep)
                            dynDt = std::max(dynDt, immediateDt);
                        if (dynDt > 1e-4f)
                            mDynamicsTimeAccum = std::max(0.f, mDynamicsTimeAccum - dynDt);
                        else
                            dynDt = 0.f;
                    }
                }
                else if (slidingPlayer || !pushes.motors().empty())
                {
                    // Active slide or body-push: flush remaining dynamics debt up to dt
                    // without double-counting time already advanced by a prior half-step,
                    // while never skipping or using a micro-step below dynamicsTargetDt.
                    const float available = std::max(0.f, mDynamicsTimeAccum - timeAccum);
                    dynDt = std::min(dt, available > 1e-4f ? available : mDynamicsTimeAccum);
                    dynDt = std::max(dynDt, immediateDt);
                    mDynamicsTimeAccum = std::max(0.f, mDynamicsTimeAccum - dynDt);
                }
                else if (mDynamicsTimeAccum >= dt * 0.95f)
                {
                    // Slow frame (<=60 FPS): execute full 16.67ms in one call.
                    dynDt = dt;
                    mDynamicsTimeAccum = std::max(0.f, mDynamicsTimeAccum - dynDt);
                }
                else if (mDynamicsTimeAccum >= dynamicsTargetDt)
                {
                    // High-FPS frame after an intermediate half-step: run one 8.33ms half-step.
                    dynDt = anyKinematicActorActive ? immediateDt : dynamicsTargetDt;
                    mDynamicsTimeAccum = std::max(0.f, mDynamicsTimeAccum - dynDt);
                }
                else if (anyKinematicActorActive && (!heavyDynamics || mDynamicsTimeAccum >= dynamicsTargetDt * 0.5f))
                {
                    // Player/NPC actively pushing dynamic props via MoveKinematic: run at least
                    // one dynamicsTargetDt step rather than skipping or stepping a tiny remainder
                    // that would spike kinematic velocities. Under heavy crowd load (>120 bodies),
                    // avoid unscheduled extra full-pile updates when dynamics debt is near zero.
                    dynDt = immediateDt;
                    mDynamicsTimeAccum = std::max(0.f, mDynamicsTimeAccum - dynDt);
                }

                if (dynDt > 0.f)
                {
                    if (kinematicDt > 0.f && anyKinematicActorActive && std::abs(dynDt - kinematicDt) > 1e-5f)
                    {
                        const float velScale = std::clamp(kinematicDt / dynDt, 0.5f, 2.0f);
                        auto& bi = mWorld.GetBodyInterfaceNoLock();
                        for (auto& sim : simulations)
                        {
                            if (auto* actorSim = std::get_if<ActorSimulation>(&sim))
                            {
                                if (const auto locked = actorSim->lock())
                                {
                                    if (const auto* body = locked->first->getCollisionObject(); body && body->IsActive())
                                    {
                                        bi.SetLinearAndAngularVelocity(body->GetID(),
                                            body->GetLinearVelocity() * velScale,
                                            body->GetAngularVelocity() * velScale);
                                    }
                                }
                            }
                        }
                    }
                    if (!pushes.motors().empty() && std::abs(dynDt - dt) > 1e-5f)
                        pushes.rescaleForces(std::clamp(dt / dynDt, 0.5f, 2.0f));
                    mLastDynamicsStepDt = dynDt;
                    simulateDynamics(dynDt);
                    dynamicsStepped = true;
                }
                const auto tDyn1 = Misc::FrameClock::now();
                tel.dynamicsTotalMs += msSince(tDyn0, tDyn1);
                if (kinematicDt > 0.f)
                {
                    const Visitors::SnapKinematic snap{};
                    for (auto& sim : simulations)
                        std::visit(Visitors::WithLockedPtr{ snap }, sim);
                }
                if (slidingPlayer)
                {
                    MovementSolver::finishSlide(slidingPlayer->second.get(), mWorld);
                    Visitors::UpdatePosition::commit(*slidingPlayer);
                }
                for (const auto& motor : pushes.motors())
                {
                    if (motor->GetTotalLambdaMotorTranslation().GetX() > 0.f)
                    {
                        if (auto it = mRagdollTransforms.find(motor->GetBody2()); it != mRagdollTransforms.end())
                            ++it->second.pushes;
                    }
                }
                tel.actorMoveMs += msSince(tDyn1, Misc::FrameClock::now());
            }
            if (numSteps > 1 || (!hasActiveDynamics() && !mHasUnsettledHistory))
                mDynamicsTimeAccum = std::min(mDynamicsTimeAccum, timeAccum);
        }
        else if ((activeDynamics || mHasUnsettledHistory) && mDynamicsTimeAccum >= dynamicsTargetDt)
        {
            const auto tDyn0 = Misc::FrameClock::now();
            const float dynDt = dynamicsTargetDt;
            mDynamicsTimeAccum -= dynDt;
            mLastDynamicsStepDt = dynDt;
            simulateDynamics(dynDt);
            dynamicsStepped = true;
            tel.dynamicsTotalMs += msSince(tDyn0, Misc::FrameClock::now());
        }

        if (dynamicsStepped)
        {
            const auto tHist0 = Misc::FrameClock::now();
            for (const auto& [body, prop] : mDynamicTransforms)
                if (!prop.publishedSleep && body->IsDynamic() && body != mHeldState.body)
                    static_cast<Object*>(getUserPointer(body))->captureDynamicTransform();
            tel.transformHistoryMs += msSince(tHist0, Misc::FrameClock::now());
        }

        const auto tSync0 = Misc::FrameClock::now();
        if (!hasActiveDynamics() && !mHasUnsettledHistory)
        {
            mDynamicsTimeAccum = timeAccum;
            mLastDynamicsStepDt = dt;
        }
        mRagdollInterpolation = dynamicsInterpolation(mDynamicsTimeAccum, mLastDynamicsStepDt, dynamicsTargetDt);
        for (auto& sim : simulations)
            std::visit(Visitors::Sync{ numSteps != 0, timeAccum, dt, this }, sim);
        simulations.clear();
        refreshLOSCache();
        const auto end = Misc::FrameClock::now();
        tel.syncAndLosMs = msSince(tSync0, end);

        const auto contactStats = mContacts->takeStats();
        tel.contactsValidated = contactStats.validated;
        tel.contactsRejected = contactStats.rejected;
        tel.contactsAdded = contactStats.added;
        tel.contactsPersisted = contactStats.persisted;
        tel.contactsRemoved = contactStats.removed;
        tel.queuedContactEvents = contactStats.queued;
        tel.maxPenetration = contactStats.maxPenetration;
        const auto [acts, deacts] = mActivationTracker->takeActivationCounts();
        tel.activations = acts;
        tel.deactivations = deacts;
        tel.heavyLoad = mHeavyPileSleep;
        tel.crowdIsolation = mContacts->mCrowdIsolation;
        tel.workerThreads = static_cast<std::uint32_t>(mJobs->GetMaxConcurrency());
        tel.joltParallelism = tel.joltUpdateMs > 0.001 ? (tel.joltUpdateCpuMs / tel.joltUpdateMs) : 0.0;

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
        if (!hasTrackedDynamics())
        {
            if (mBroadPhaseRemovals >= sBroadPhaseReclaimThreshold)
                optimize();
            return;
        }

        auto& tel = mFrameTelemetry;
        if (!mUnverifiedEquipment.empty())
            checkReleasedSupport();

        const std::size_t activeRagdollBodies = mActivationTracker->activeRagdolls();
        const std::size_t activePropBodies = mActivationTracker->activeProps();
        const bool activeSuperKicks = hasActiveSuperKicks();
        if (activeRagdollBodies == 0 && activePropBodies == 0
            && mWorld.GetNumActiveBodies(JPH::EBodyType::RigidBody) == 0
            && !activeSuperKicks && mFlyingObjects.empty())
        {
            if (mHeavySolverTier != 0 || mHeavyPileSleep)
            {
                auto settings = mWorld.GetPhysicsSettings();
                settings.mNumVelocitySteps = 10;
                settings.mNumPositionSteps = 4;
                settings.mPointVelocitySleepThreshold = 6.5f;
                mWorld.SetPhysicsSettings(settings);
                mHeavySolverTier = 0;
                mHeavyPileSleep = false;
            }
            mCrowdCalmTime = 0.f;
            if (mCrowdSleepCooldown > 0.f)
                mCrowdSleepCooldown = std::max(0.f, mCrowdSleepCooldown - dt);
            mContacts->mCrowdIsolation = mRagdollTransforms.size() > 160;
            const auto t0 = Misc::FrameClock::now();
            for (auto* action : mRagdollActions)
                action->beforeStep(dt);
            const auto t1 = Misc::FrameClock::now();
            tel.ragdollHooksMs += msSince(t0, t1);
            processContacts(dt);
            const auto t2 = Misc::FrameClock::now();
            tel.contactProcessMs += msSince(t1, t2);
            if (mHasUnsettledHistory)
            {
                bool anyUnsettled = false;
                for (auto& [body, history] : mRagdollTransforms)
                    if (!history.settled())
                    {
                        history.advance(body->GetCenterOfMassTransform());
                        anyUnsettled |= !history.settled();
                    }
                for (auto& [body, prop] : mDynamicTransforms)
                {
                    if (prop.atPublishedRest(*body))
                        continue;
                    prop.publishedSleep = false;
                    prop.history.advance(body->GetCenterOfMassTransform());
                    if (auto* obj = static_cast<Object*>(getUserPointer(body)))
                        obj->advanceSackPose();
                    anyUnsettled = true;
                }
                mHasUnsettledHistory = anyUnsettled;
            }
            if (mBroadPhaseRemovals >= sBroadPhaseReclaimThreshold)
                optimize();
            tel.transformHistoryMs += msSince(t2, Misc::FrameClock::now());
            return;
        }
        mHasUnsettledHistory = true;

        const bool heavyLoad = activeRagdollBodies + activePropBodies > 120;
        const int solverTier = heavyLoad ? 1 : 0;
        const bool heavyPile = activeRagdollBodies > 160;
        if (solverTier != mHeavySolverTier || heavyPile != mHeavyPileSleep)
        {
            auto settings = mWorld.GetPhysicsSettings();
            settings.mNumVelocitySteps = solverTier == 1 ? 8 : 10;
            settings.mNumPositionSteps = 4;
            settings.mPointVelocitySleepThreshold = heavyPile ? 12.f : 6.5f;
            mWorld.SetPhysicsSettings(settings);
            mHeavySolverTier = solverTier;
            mHeavyPileSleep = heavyPile;
        }
        mContacts->mCrowdIsolation = mRagdollTransforms.size() > 160;

        const auto tSub0 = Misc::FrameClock::now();
        // Use Jolt's native collisionSteps inside a single Update() for normal fixed steps.
        // Under heavy crowd load (>120 active bodies), keep a single outer step and skip
        // global rotating-link substep escalation so 100-ragdoll falls stay fast.
        const int maxOuterSteps = (heavyLoad || (activeRagdollBodies == 0 && !activeSuperKicks)) ? 1
            : (dt > mDefaultPhysicsDt * 1.5f ? 4 : 1);
        const int steps = std::clamp(static_cast<int>(std::ceil(dt / mDefaultPhysicsDt)), 1, maxOuterSteps);
        const float subDt = dt / steps;
        const bool parallelActions = activeRagdollBodies > 0 && mRagdollActions.size() >= 8;
        // Cap collision substeps by target contact period (mDefaultPhysicsDt / 4 = 240Hz)
        // rather than a fixed multiplier, so a 120Hz half-step (8.33ms) caps at 2
        // substeps (240Hz) instead of escalating to 4 (480Hz).
        const int propStepCap = std::clamp(static_cast<int>(std::ceil(subDt / (mDefaultPhysicsDt * 0.25f))), 1, 4);
        tel.substepDecisionMs += msSince(tSub0, Misc::FrameClock::now());
        tel.dynamicsSteps += static_cast<std::uint32_t>(steps);
        auto& thinProps = mThinPropSweeps;
        for (int step = 0; step < steps; ++step)
        {
            const auto tHook0 = Misc::FrameClock::now();
            if (parallelActions)
                parallelFor(*mJobs, mRagdollActions.size(),
                    [&](std::size_t i) { mRagdollActions[i]->beforeStep(subDt); });
            else
                for (auto* action : mRagdollActions)
                    action->beforeStep(subDt);
            const auto tPre0 = Misc::FrameClock::now();
            tel.ragdollHooksMs += msSince(tHook0, tPre0);
            beforeSuperKickStep();
            updateFlyingSpears(subDt);
            mContacts->mFlyingBodyIds.clear();
            for (const auto& flight : mFlyingObjects)
                for (const auto* part : flight.parts)
                    if (part)
                        mContacts->mFlyingBodyIds.push_back(part->GetID());
            const auto tDec0 = Misc::FrameClock::now();
            tel.contactProcessMs += msSince(tPre0, tDec0);
            // Never let a single Jolt collision substep exceed ~1/60s (even under heavy
            // crowd catch-up), so fast-falling ragdoll limbs never tunnel into thin
            // one-sided roof eaves or static geometry.
            int collisionSteps = heavyLoad
                ? std::clamp(static_cast<int>(std::ceil(subDt * 60.f - 0.05f)), 1, 2)
                : (subDt > mDefaultPhysicsDt * 1.15f ? 2 : 1);
            if (!heavyLoad && activeRagdollBodies > 0 && subDt > rotatingLinkStep && collisionSteps < 2)
            {
                const bool rotatingLink = std::any_of(mRagdollTransforms.begin(), mRagdollTransforms.end(),
                    [subDt](const auto& entry) { return needsRotationSubstep(*entry.first, subDt); });
                if (rotatingLink)
                    collisionSteps = 2;
            }
            thinProps.clear();
            if (!mDynamicTransforms.empty())
            {
                for (const auto& [body, prop] : mDynamicTransforms)
                {
                    if (!prop.isSheet && body->IsDynamic() && body->GetObjectLayer() == ObjectLayers::PROP)
                        thinProps.push_back({ body, body->GetCenterOfMassPosition(), body->GetRotation() });
                    if (activePropBodies == 0 || collisionSteps >= propStepCap)
                        continue;
                    collisionSteps = propCollisionSteps(mWorld, *body, subDt, collisionSteps, propStepCap);
                    if (body->IsActive() && body->GetObjectLayer() == ObjectLayers::FURNITURE)
                        if (auto* obj = static_cast<Object*>(getUserPointer(body)))
                            if (const auto* tip = obj->getSackTip())
                                collisionSteps = propCollisionSteps(mWorld, *tip, subDt, collisionSteps, propStepCap);
                }
            }
            const auto tJolt0 = Misc::FrameClock::now();
            tel.substepDecisionMs += msSince(tDec0, tJolt0);
            const double cpu0 = processCpuSeconds();
            const auto error = mWorld.Update(subDt, collisionSteps, mAllocator.get(), mJobs.get());
            // Jolt's BroadPhaseQuadTree::UpdatePrepare() rebuilds at most one BroadPhaseLayer per
            // Update() call; only clear removal accounting after a full cycle across all layers.
            if (mBroadPhaseRemovals > 0 && ++mBroadPhaseUpdatesSinceRemoval >= BroadPhaseLayers::Count)
            {
                mBroadPhaseRemovals = 0;
                mBroadPhaseUpdatesSinceRemoval = 0;
            }
            const double cpu1 = processCpuSeconds();
            const auto tJolt1 = Misc::FrameClock::now();
            tel.joltUpdateMs += msSince(tJolt0, tJolt1);
            tel.joltUpdateCpuMs += std::max(0.0, (cpu1 - cpu0) * 1000.0);
            ++tel.joltUpdateCalls;
            tel.joltCollisionSteps += static_cast<std::uint32_t>(collisionSteps);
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
                        mCrowdSleepCandidates.clear();
                        mCrowdSleepCandidates.reserve(activeNow);
                        for (const auto* action : mRagdollActions)
                            action->collectGlobalCrowdSleepBodies(mCrowdSleepCandidates, mWaterEnabled, mWaterHeight);
                        mCrowdSleepIds.clear();
                        mCrowdSleepIds.reserve(mCrowdSleepCandidates.size());
                        auto& iface = mWorld.GetBodyInterfaceNoLock();
                        for (JPH::Body* body : mCrowdSleepCandidates)
                        {
                            if (!body || !body->IsActive() || !body->IsDynamic())
                                continue;
                            if (const auto* holder = getUserPointer(body); holder && holder->isLivingRagdoll())
                                continue;
                            iface.SetLinearAndAngularVelocity(
                                body->GetID(), JPH::Vec3::sZero(), JPH::Vec3::sZero());
                            mCrowdSleepIds.push_back(body->GetID());
                        }
                        if (!mCrowdSleepIds.empty())
                        {
                            iface.DeactivateBodies(mCrowdSleepIds.data(), static_cast<int>(mCrowdSleepIds.size()));
                            mCrowdSleepCooldown = mCrowdSleepIds.size() >= activeNow ? 2.0f : 0.5f;
                        }
                        mCrowdCalmTime = 0.f;
                    }
                }
                else
                {
                    mCrowdCalmTime = 0.f;
                    // Per-fragment calm sleep inside large piles: even while 1-5 corpses or
                    // severed limbs are still moving under hits/kicks/footsteps, put calm
                    // neighbours (>= 0.75s at rest) back to sleep so they return to CorpseBatcher
                    // instead of holding a 1000-body Jolt island awake.
                    mCrowdSleepCandidates.clear();
                    for (const auto* action : mRagdollActions)
                        action->collectCalmBodies(mCrowdSleepCandidates);
                    if (mCrowdSleepCandidates.size() >= 11)
                    {
                        mCrowdSleepIds.clear();
                        mCrowdSleepIds.reserve(mCrowdSleepCandidates.size());
                        auto& iface = mWorld.GetBodyInterfaceNoLock();
                        for (JPH::Body* body : mCrowdSleepCandidates)
                        {
                            if (!body || !body->IsActive() || !body->IsDynamic())
                                continue;
                            if (const auto* holder = getUserPointer(body); holder && holder->isLivingRagdoll())
                                continue;
                            iface.SetLinearAndAngularVelocity(
                                body->GetID(), JPH::Vec3::sZero(), JPH::Vec3::sZero());
                            mCrowdSleepIds.push_back(body->GetID());
                        }
                        if (!mCrowdSleepIds.empty())
                            iface.DeactivateBodies(mCrowdSleepIds.data(), static_cast<int>(mCrowdSleepIds.size()));
                    }
                }
            }
            else
            {
                mCrowdCalmTime = 0.f;
            }
            const auto tPost0 = Misc::FrameClock::now();
            tel.ragdollHooksMs += msSince(tJolt1, tPost0);
            for (const auto& sweep : thinProps)
                sweep.recoverFloorCrossing(mWorld);
            thinProps.clear();
            // Also handle items first woken by another body during this substep.
            for (auto& [body, prop] : mDynamicTransforms)
                if (body->IsActive() && !prop.wallOffset.IsNearZero())
                    placeWakingProp(*body, prop);
            afterSuperKickStep(subDt);
            processContacts(subDt);
            tel.contactProcessMs += msSince(tPost0, Misc::FrameClock::now());
        }

        const auto tHist0 = Misc::FrameClock::now();
        for (auto& [body, history] : mRagdollTransforms)
            if (body->IsActive() || !history.settled())
                history.advance(body->GetCenterOfMassTransform());
        for (auto& [body, history] : mLooseTransforms)
        {
            if (body->IsActive())
                history.advance(body->GetCenterOfMassTransform());
            else if (!history.settled())
                history.reset(body->GetCenterOfMassTransform());
        }
        for (auto& [body, prop] : mDynamicTransforms)
        {
            if (prop.atPublishedRest(*body))
                continue;
            prop.publishedSleep = false;
            prop.history.advance(body->GetCenterOfMassTransform());
            if (auto* obj = static_cast<Object*>(getUserPointer(body)))
                obj->advanceSackPose();
        }
        tel.transformHistoryMs += msSince(tHist0, Misc::FrameClock::now());
    }

    void PhysicsTaskScheduler::resetSimulation(const ActorMap& actors)
    {
        mBudget.reset(mDefaultPhysicsDt);
        mDynamicsTimeAccum = 0.f;
        mLastDynamicsStepDt = mDefaultPhysicsDt;
        mCrowdCalmTime = 0.f;
        mCrowdSleepCooldown = 0.f;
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
        LOSPair key{ actor1.get(), actor2.get() };
        if (std::less<const Actor*>{}(key.second, key.first))
            std::swap(key.first, key.second);

        auto [it, inserted] = mLOSCache.try_emplace(key);
        auto& request = it->second;
        // A new actor may reuse an address before the next physics step.
        if (inserted || request.expired())
        {
            request.mFirst = actor1;
            request.mSecond = actor2;
            request.mResult = hasLineOfSight(actor1.get(), actor2.get());
        }
        request.mAge = 0;
        return request.mResult;
    }

    void PhysicsTaskScheduler::refreshLOSCache()
    {
        if (mLOSCacheExpiry <= 0)
        {
            // Frame-local queries are computed on demand. Reuse the buckets across frames.
            mLOSCache.ClearAndKeepMemory();
            return;
        }

        // Erasing entries does not move survivors. Keep the table unchanged while the jobs run.
        for (auto it = mLOSCache.begin(); it != mLOSCache.end();)
        {
            auto& request = it->second;
            if (request.mAge >= mLOSCacheExpiry || request.expired())
            {
                mLOSCache.erase(it++);
                continue;
            }
            ++request.mAge;
            mLOSRefresh.push_back(&request);
            ++it;
        }
        parallelFor(*mJobs, mLOSRefresh.size(), [&](std::size_t i) {
            auto& request = *mLOSRefresh[i];
            const auto first = request.mFirst.lock();
            const auto second = request.mSecond.lock();
            request.mResult = first && second && hasLineOfSight(first.get(), second.get());
        });
        mLOSRefresh.clear();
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

    bool PhysicsTaskScheduler::hasDynamicBodyInBox(const JPH::AABox& box) const
    {
        if (!hasTrackedDynamics())
            return false;
        JPH::AnyHitCollisionCollector<JPH::CollideShapeBodyCollector> collector;
        mWorld.GetBroadPhaseQuery().CollideAABox(box, collector,
            JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING),
            MaskedObjectLayerFilter(Layers::DYNAMIC_WORLD));
        return collector.HadHit();
    }

    void PhysicsTaskScheduler::trackCollidedObject(Object* object)
    {
        std::lock_guard lock(mCollidedObjectsMutex);
        mCollidedObjects.push_back(object);
    }

    void PhysicsTaskScheduler::untrackCollidedObject(Object* object)
    {
        std::lock_guard lock(mCollidedObjectsMutex);
        std::erase(mCollidedObjects, object);
    }

    void PhysicsTaskScheduler::resetCollidedObjects()
    {
        std::lock_guard lock(mCollidedObjectsMutex);
        for (Object* object : mCollidedObjects)
            object->resetCollisions();
        mCollidedObjects.clear();
    }

    PhysicsTelemetry PhysicsTaskScheduler::collectTelemetry() const
    {
        PhysicsTelemetry tel = mFrameTelemetry;
        const auto& settings = mWorld.GetPhysicsSettings();
        tel.totalBodies = mWorld.GetNumBodies();
        tel.activeBodies = mWorld.GetNumActiveBodies(JPH::EBodyType::RigidBody);
        tel.trackedRagdollBodies = static_cast<std::uint32_t>(mRagdollTransforms.size());
        tel.activeRagdollBodies = static_cast<std::uint32_t>(mActivationTracker->activeRagdolls());
        tel.trackedPropBodies = static_cast<std::uint32_t>(mDynamicTransforms.size());
        tel.activePropBodies = static_cast<std::uint32_t>(mActivationTracker->activeProps());
        tel.ragdollCount = static_cast<std::uint32_t>(mRagdollActions.size());
        tel.workerThreads = static_cast<std::uint32_t>(mJobs->GetMaxConcurrency());

        std::uint32_t maxVelSteps = settings.mNumVelocitySteps;
        std::uint32_t maxPosSteps = settings.mNumPositionSteps;
        std::unordered_map<std::uint32_t, std::uint32_t> islandSizes;
        const auto& noLock = mWorld.GetBodyLockInterfaceNoLock();
        const JPH::BodyID* activeIds = mWorld.GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);
        const std::uint32_t numActive = mWorld.GetNumActiveBodies(JPH::EBodyType::RigidBody);
        std::uint32_t activeDynamicCount = 0;
        std::uint32_t linearCastCount = 0;
        double totalKe = 0.0;
        double maxLin = 0.0;
        double maxAng = 0.0;

        for (std::uint32_t i = 0; i < numActive; ++i)
        {
            const JPH::Body* body = noLock.TryGetBody(activeIds[i]);
            if (!body || !body->IsDynamic())
                continue;
            ++activeDynamicCount;
            const auto* mp = body->GetMotionProperties();
            if (mp->GetMotionQuality() == JPH::EMotionQuality::LinearCast)
                ++linearCastCount;
            if (mp->GetNumVelocityStepsOverride() > maxVelSteps)
                maxVelSteps = mp->GetNumVelocityStepsOverride();
            if (mp->GetNumPositionStepsOverride() > maxPosSteps)
                maxPosSteps = mp->GetNumPositionStepsOverride();
            const std::uint32_t island = mp->GetIslandIndexInternal();
            if (island != JPH::MotionProperties::cInactiveIndex)
                ++islandSizes[island];
            const JPH::Vec3 lv = mp->GetLinearVelocity();
            const JPH::Vec3 av = mp->GetAngularVelocity();
            const double linSpeed = lv.Length();
            const double angSpeed = av.Length();
            if (linSpeed > maxLin)
                maxLin = linSpeed;
            if (angSpeed > maxAng)
                maxAng = angSpeed;
            const float invM = mp->GetInverseMass();
            if (invM > 0.f)
            {
                const double mass = 1.0 / invM;
                totalKe += 0.5 * mass * static_cast<double>(lv.LengthSq());
                const JPH::Quat axes = body->GetRotation() * mp->GetInertiaRotation();
                const JPH::Vec3 omega = axes.Conjugated() * av;
                const JPH::Vec3 invI = mp->GetInverseInertiaDiagonal();
                double rotE = 0.0;
                for (int axis = 0; axis < 3; ++axis)
                    if (invI[axis] > 0.f)
                        rotE += static_cast<double>(omega[axis]) * omega[axis] / invI[axis];
                totalKe += 0.5 * rotE;
            }
        }

        std::uint32_t totalDyn = static_cast<std::uint32_t>(mRagdollTransforms.size() + mDynamicTransforms.size());
        for (const auto& [body, _] : mDynamicTransforms)
        {
            if (const auto* obj = static_cast<const Object*>(getUserPointer(body)))
                if (obj->getSackTip())
                    ++totalDyn;
        }
        tel.dynamicBodiesTotal = std::max(totalDyn, activeDynamicCount);
        tel.sleepingDynamicBodies = tel.dynamicBodiesTotal > activeDynamicCount
            ? (tel.dynamicBodiesTotal - activeDynamicCount) : 0;
        tel.linearCastActiveBodies = linearCastCount;
        tel.activeIslands = static_cast<std::uint32_t>(islandSizes.size());
        std::uint32_t largestIsland = 0;
        for (const auto& [_, sz] : islandSizes)
            if (sz > largestIsland)
                largestIsland = sz;
        tel.largestIslandBodies = largestIsland;
        tel.totalKineticEnergy = totalKe;
        tel.maxLinearSpeed = maxLin;
        tel.maxAngularSpeed = maxAng;

        const auto constraints = mWorld.GetConstraints();
        tel.totalConstraints = static_cast<std::uint32_t>(constraints.size());
        std::uint32_t activeConstraints = 0;
        double maxJointErr = 0.0;
        for (const auto& c : constraints)
        {
            if (!c || !c->GetEnabled() || !c->IsActive())
                continue;
            ++activeConstraints;
            if (c->GetNumVelocityStepsOverride() > maxVelSteps)
                maxVelSteps = c->GetNumVelocityStepsOverride();
            if (c->GetNumPositionStepsOverride() > maxPosSteps)
                maxPosSteps = c->GetNumPositionStepsOverride();
            if (c->GetSubType() == JPH::EConstraintSubType::SwingTwist)
            {
                const auto* st = static_cast<const JPH::SwingTwistConstraint*>(c.GetPtr());
                const JPH::Body* b1 = st->GetBody1();
                const JPH::Body* b2 = st->GetBody2();
                if (b1 && b2)
                {
                    const JPH::RVec3 p1 = b1->GetCenterOfMassTransform() * st->GetLocalSpacePosition1();
                    const JPH::RVec3 p2 = b2->GetCenterOfMassTransform() * st->GetLocalSpacePosition2();
                    const double err = JPH::Vec3(p1 - p2).Length();
                    if (err > maxJointErr)
                        maxJointErr = err;
                }
            }
        }
        tel.activeConstraints = activeConstraints;
        tel.effectiveVelSteps = maxVelSteps;
        tel.effectivePosSteps = maxPosSteps;
        tel.maxJointError = maxJointErr;
        return tel;
    }

    std::vector<ActiveBodyDiagnostic> PhysicsTaskScheduler::diagnoseActiveBodies(std::size_t maxCount) const
    {
        std::vector<ActiveBodyDiagnostic> out;
        const auto& noLock = mWorld.GetBodyLockInterfaceNoLock();
        const JPH::BodyID* activeIds = mWorld.GetActiveBodiesUnsafe(JPH::EBodyType::RigidBody);
        const std::uint32_t numActive = mWorld.GetNumActiveBodies(JPH::EBodyType::RigidBody);
        out.reserve(std::min<std::size_t>(numActive, maxCount));
        for (std::uint32_t i = 0; i < numActive && out.size() < maxCount; ++i)
        {
            const JPH::Body* body = noLock.TryGetBody(activeIds[i]);
            if (!body || !body->IsDynamic())
                continue;
            const auto* mp = body->GetMotionProperties();
            ActiveBodyDiagnostic d;
            d.bodyIndex = body->GetID().GetIndex();
            d.layer = static_cast<std::uint32_t>(body->GetObjectLayer());
            if (mRagdollTransforms.contains(body))
                d.kind = "ragdoll";
            else if (mDynamicTransforms.contains(const_cast<JPH::Body*>(body)))
                d.kind = (body->GetObjectLayer() == ObjectLayers::FURNITURE) ? "furniture" : "prop";
            else if (body->GetObjectLayer() == ObjectLayers::FURNITURE)
                d.kind = "sack_tip";
            else if (body->GetObjectLayer() == ObjectLayers::LOOSE_MESH)
                d.kind = "loose_mesh";
            else if (ObjectLayers::isFoot(body->GetObjectLayer()))
                d.kind = "foot";
            else
                d.kind = "other";
            if (const auto* holder = getUserPointer(body))
            {
                const auto ptr = holder->getPtr();
                if (!ptr.isEmpty())
                    d.refId = ptr.getCellRef().getRefId().toString();
            }
            d.linearSpeed = mp->GetLinearVelocity().Length();
            d.angularSpeed = mp->GetAngularVelocity().Length();
            const JPH::RVec3 pos = body->GetCenterOfMassPosition();
            d.posX = pos.GetX();
            d.posY = pos.GetY();
            d.posZ = pos.GetZ();
            d.islandIndex = mp->GetIslandIndexInternal();
            d.velStepsOverride = mp->GetNumVelocityStepsOverride();
            d.posStepsOverride = mp->GetNumPositionStepsOverride();
            d.linearCast = mp->GetMotionQuality() == JPH::EMotionQuality::LinearCast;
            const float invM = mp->GetInverseMass();
            d.mass = invM > 0.f ? (1.0 / invM) : 0.0;
            out.push_back(std::move(d));
        }
        return out;
    }
}
