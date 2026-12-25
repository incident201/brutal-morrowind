#ifndef OPENMW_MWPHYSICS_ACTORCONVEXCALLBACK_H
#define OPENMW_MWPHYSICS_ACTORCONVEXCALLBACK_H

#include <cmath>
#include <limits>
#include <vector>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>

#include <osg/Vec3f>

#include "actor.hpp"
#include "joltfilters.hpp"
#include "joltlayers.hpp"
#include "peacefulpass.hpp"
#include "projectile.hpp"

namespace MWPhysics
{
    class ActorConvexCallback : public JPH::CastShapeCollector
    {
    public:
        ActorConvexCallback()
            : mClosestHitFraction(0.0f)
            , mMinCollisionDot(0.0f)
            , mHitCollisionLayer(ObjectLayers::INACTIVE)
            , mHitPointWorld(0.0f, 0.0f, 0.0f)
            , mHitNormalWorld(JPH::Vec3(0.0, 0.0, 0.0))
            , mMotion(JPH::Vec3(0.0, 0.0, 0.0))
            , mPhysicsSystem(nullptr)
            , mSelfCenterWorld(JPH::RVec3::sZero())
            , mOrigin(JPH::RVec3::sZero())
        {
        }

        ActorConvexCallback(const JPH::BodyID actor, const JPH::PhysicsSystem* inPhysicsSystem,
            JPH::RVec3 selfCenterWorld, JPH::RVec3 origin, float minCollisionDot, JPH::Vec3 motion,
            float waterLevel = -std::numeric_limits<float>::max())
            : mMinCollisionDot(minCollisionDot)
            , mMe(actor)
            , mHitCollisionLayer(ObjectLayers::INACTIVE)
            , mHitPointWorld(0.0f, 0.0f, 0.0f)
            , mHitNormalWorld(JPH::Vec3(0.0f, 0.0f, 0.0f))
            , mMotion(motion)
            , mPhysicsSystem(inPhysicsSystem)
            , mSelfCenterWorld(selfCenterWorld)
            , mOrigin(origin)
            , mWaterLevel(waterLevel)
        {
        }

        virtual void AddHit(const JPH::ShapeCastResult& inResult) override
        {
            // If self, skip
            if (inResult.mBodyID2 == mMe)
            {
                return;
            }

            JPH::BodyLockRead lock(mPhysicsSystem->GetBodyLockInterfaceNoLock(), inResult.mBodyID2);
            if (!lock.Succeeded())
                return;

            const JPH::Body* body = &lock.GetBody();

            if (body->IsSensor())
                return;

            const auto collisionGroup = Layers::group(body->GetObjectLayer());

            // Dynamic physical props (goblets, plates, books, etc.) must never
            // act as immovable walls, ceilings, or jump blockers for actors.
            if (collisionGroup == Layers::PROP && body->IsDynamic()
                && body->GetObjectLayer() != ObjectLayers::FURNITURE)
                return;

            // Waterborne ragdolls and severed parts yield in water and must never
            // act as solid surfaces to jump/stand on or immovable underwater walls.
            if (collisionGroup == Layers::RAGDOLL && mWaterLevel > -1e30f && std::isfinite(mWaterLevel)
                && body->GetWorldSpaceBounds().mMin.GetZ() < mWaterLevel + 24.f
                && isWaterborneRagdoll(mPhysicsSystem->GetNarrowPhaseQuery(), *body, mWaterLevel))
                return;

            // A fast-moving obstacle still blocks a horizontal sweep.
            // Ignoring it for one step lets the walker overtake a body
            // being pushed, then overlap it as soon as it slows down.
            // Only a rising projectile is unsuitable as ground.
            if (collisionGroup == Layers::RAGDOLL && mMotion.GetZ() < 0.f
                && body->IsActive() && body->GetLinearVelocity().GetZ() > 100.f)
                return;

            JPH::Vec3 hitNormalWorld = -inResult.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());

            // override data for actor-actor collisions
            // vanilla Morrowind seems to make overlapping actors collide as though they are both cylinders with a
            // diameter of the distance between them For some reason this doesn't work as well as it should when using
            // capsules, but it still helps a lot.
            float earlyOut = inResult.GetEarlyOutFraction();
            if (collisionGroup == Layers::ACTOR)
            {
                if (!mSelfActorResolved)
                {
                    mSelfActorResolved = true;
                    JPH::BodyLockRead selfLock(mPhysicsSystem->GetBodyLockInterfaceNoLock(), mMe);
                    if (selfLock.Succeeded())
                    {
                        if (const auto* actorA = dynamic_cast<const Actor*>(
                                Misc::Convert::toPointerFromUserData<PtrHolder>(selfLock.GetBody().GetUserData())))
                        {
                            mSelfPeacefulRadius = actorA->getPeacefulPassRadius();
                            mSelfHalfExtentZ = actorA->getHalfExtents().z();
                        }
                    }
                }

                if (mSelfPeacefulRadius > 0.f)
                {
                    // ObjectLayers::ACTOR is exclusively owned by Actor instances.
                    const auto* holderB = Misc::Convert::toPointerFromUserData<PtrHolder>(body->GetUserData());
                    const Actor* actorB = holderB ? static_cast<const Actor*>(holderB) : nullptr;
                    if (actorB && actorB->getPeacefulPassRadius() > 0.f)
                    {
                        const osg::Vec3f originB = Misc::Convert::toOsg(body->GetCenterOfMassTransform().GetTranslation());
                        const PeacefulCylinderHit cylHit = sweepPeacefulCylinders(Misc::Convert::toOsg(mSelfCenterWorld),
                            mSelfPeacefulRadius, mSelfHalfExtentZ, originB,
                            actorB->getPeacefulPassRadius(), actorB->getHalfExtents().z(), Misc::Convert::toOsg(mMotion));
                        if (!cylHit.mHit)
                            return;

                        if (cylHit.mForceEarlyOut)
                        {
                            mHitCollisionObject = body;
                            mHitCollisionLayer = body->GetObjectLayer();
                            mHitPointWorld = cylHit.mHitPoint;
                            mHitNormalWorld = Misc::Convert::toJolt<JPH::Vec3>(cylHit.mNormal);
                            mClosestHitFraction = 0.0f;
                            ForceEarlyOut();
                            return;
                        }

                        if (cylHit.mFraction < GetEarlyOutFraction())
                        {
                            UpdateEarlyOutFraction(cylHit.mFraction);
                            mHitCollisionObject = body;
                            mHitCollisionLayer = body->GetObjectLayer();
                            mHitPointWorld = cylHit.mHitPoint;
                            mHitNormalWorld = Misc::Convert::toJolt<JPH::Vec3>(cylHit.mNormal);
                            mClosestHitFraction = cylHit.mFraction;
                        }
                        return;
                    }
                }

                bool isOverlapping = inResult.mPenetrationDepth != 0.0f;
                if (isOverlapping)
                {
                    const JPH::RVec3 originB = body->GetCenterOfMassTransform().GetTranslation();
                    osg::Vec3f motion = Misc::Convert::toOsg(mMotion);
                    osg::Vec3f normal = Misc::Convert::toOsg(JPH::Vec3(mSelfCenterWorld - originB));
                    normal.z() = 0;
                    motion.z() = 0;

                    // Prefer the vanilla-like horizontal actor-vs-actor response when moving into another actor.
                    // If actors are vertically stacked (normal almost zero), fall back to the standard contact normal
                    // handling below to avoid dropping contacts.
                    if (normal.length2() > 0.0001f && motion.length2() > 0.0001f)
                    {
                        normal.normalize();
                        if (normal * motion < 0.0f)
                        {
                            // Get the contact properties
                            mHitCollisionObject = body;
                            mHitCollisionLayer = body->GetObjectLayer();
                            mHitPointWorld = Misc::Convert::toOsg(mOrigin + inResult.mContactPointOn2);
                            mHitNormalWorld = Misc::Convert::toJolt<JPH::Vec3>(normal);
                            mClosestHitFraction = 0.0f;
                            ForceEarlyOut();
                            return;
                        }
                    }
                }
            }

            if (collisionGroup == Layers::PROJECTILE)
            {
                if (inResult.mFraction <= mClosestHitFraction)
                {
                    auto* shot = static_cast<Projectile*>(
                        Misc::Convert::toPointerFromUserData<PtrHolder>(body->GetUserData()));
                    if (shot && shot->isActive())
                        mProjectileHits.push_back({ shot, inResult.mFraction,
                            Misc::Convert::toOsg(mOrigin + inResult.mContactPointOn2),
                            -Misc::Convert::toOsg(hitNormalWorld) });
                }
                return;
            }

            // At initial contact a flat triangle can give a normal a few
            // float ulps off vertical. A tangential cast then keeps hitting
            // the same floor at t=0 and consumes the entire slide budget.
            const float approachDot = -mMotion.Dot(hitNormalWorld);
            const float tolerance = inResult.mFraction == 0.f
                ? 32 * std::numeric_limits<float>::epsilon() * mMotion.Length() : 0.f;
            if (approachDot <= mMinCollisionDot + tolerance)
                return;

            // Test if this collision is closer/deeper than the previous one
            if (earlyOut < GetEarlyOutFraction())
            {
                // Update early out fraction to this hit
                UpdateEarlyOutFraction(earlyOut);

                // Get the contact properties
                mHitCollisionObject = body;
                mHitCollisionLayer = body->GetObjectLayer();
                mHitPointWorld = Misc::Convert::toOsg(mOrigin + inResult.mContactPointOn2);
                mHitNormalWorld = hitNormalWorld;
                mClosestHitFraction = inResult.mFraction;
            }
        }

        bool hasHit() const { return mHitCollisionObject != nullptr; }

        struct ProjectileHit
        {
            Projectile* mShot;
            float mFraction;
            osg::Vec3f mPoint;
            osg::Vec3f mNormal;
        };

        void dispatchProjectileHits(float maxFraction) const
        {
            if (mProjectileHits.empty() || !mPhysicsSystem)
                return;
            JPH::BodyLockRead self(mPhysicsSystem->GetBodyLockInterfaceNoLock(), mMe);
            if (!self.Succeeded())
                return;
            const JPH::Body& selfBody = self.GetBody();
            for (const auto& hit : mProjectileHits)
            {
                if (hit.mFraction <= maxFraction && hit.mShot->isActive() && hit.mShot->isValidTarget(&selfBody))
                    hit.mShot->hit(&selfBody, hit.mPoint, hit.mNormal, ProjectileHitType::World);
            }
        }

        std::vector<ProjectileHit> mProjectileHits;
        float mClosestHitFraction = 1.f;
        const float mMinCollisionDot;
        const JPH::BodyID mMe;
        const JPH::Body* mHitCollisionObject = nullptr;

        JPH::ObjectLayer mHitCollisionLayer;
        osg::Vec3f mHitPointWorld;
        JPH::Vec3 mHitNormalWorld;
        JPH::Vec3 mMotion;

    private:
        const JPH::PhysicsSystem* mPhysicsSystem;
        JPH::RVec3 mSelfCenterWorld;
        JPH::RVec3 mOrigin;
        float mWaterLevel = -std::numeric_limits<float>::max();
        bool mSelfActorResolved = false;
        float mSelfPeacefulRadius = 0.f;
        float mSelfHalfExtentZ = 0.f;
    };
}

#endif
