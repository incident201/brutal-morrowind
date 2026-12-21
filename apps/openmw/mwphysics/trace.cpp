#include "trace.h"

#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include "actor.hpp"
#include "actorconvexcallback.hpp"
#include "joltfilters.hpp"
#include "joltlayers.hpp"
#include "playerkinetics.hpp"

namespace MWPhysics
{
    namespace
    {
        class ActorSweepFilter final : public JPH::IgnoreSingleBodyFilter
        {
            JPH::AABox mSweptBounds;

        public:
            ActorSweepFilter(JPH::BodyID actor, const JPH::RShapeCast& cast)
                : JPH::IgnoreSingleBodyFilter(actor)
                , mSweptBounds(cast.mShapeWorldBounds)
            {
                mSweptBounds.Translate(cast.mDirection);
                mSweptBounds.Encapsulate(cast.mShapeWorldBounds);
            }

            bool ShouldCollideLocked(const JPH::Body& body) const override
            {
                // A moving body's broad-phase leaf can still cover its old position.
                // With a tiny gap GJK can report an initial overlap and use the cast
                // direction as the normal, making a neighbour look like the floor.
                if (Layers::group(body.GetObjectLayer()) != Layers::ACTOR)
                    return true;

                // Include the entire motion. Sliding along a touching face or
                // moving away leaves at most rounding error on the separating axis.
                const auto overlap = mSweptBounds.Intersect(body.GetWorldSpaceBounds()).GetSize();
                return overlap.ReduceMin() > JPH::cDefaultCollisionTolerance;
            }
        };
    }

    ActorConvexCallback sweepHelper(const JPH::BodyID actor, const JPH::RVec3& from, const JPH::RVec3& to,
        const JPH::PhysicsSystem* physicsSystem, bool actorFilter, const int collisionMask,
        JPH::EBackFaceMode trianglesBackFaceMode, float waterLevel = -std::numeric_limits<float>::max())
    {
        if (collisionMask == 0)
            return {};
        const JPH::RVec3 correctMotion = to - from;

        JPH::BodyLockRead lock(physicsSystem->GetBodyLockInterface(), actor);
        if (lock.Succeeded())
        {
            const JPH::Body& actorBody = lock.GetBody();
            const JPH::ShapeRefC shapeRef = actorBody.GetShape();
            const JPH::RMat44& trans = actorBody.GetWorldTransform();

            JPH::RMat44 transFrom(trans);
            transFrom.SetTranslation(from);

            // Convex shapes (actors) should always check backfaces. Triangle behavior depends on query type.
            JPH::ShapeCastSettings settings;
            settings.mBackFaceModeTriangles = trianglesBackFaceMode;
            settings.mBackFaceModeConvex = JPH::EBackFaceMode::CollideWithBackFaces;
            // Use the shape's convex radius so grazing or flush contacts at t=0 yield
            // the true separating normal instead of falling back to the cast direction.
            settings.mUseShrunkenShapeAndConvexRadius = true;
            settings.mActiveEdgeMovementDirection = Misc::Convert::toJolt<JPH::Vec3>(correctMotion);
            // A moving link can overlap the actor at the start of a
            // sweep. Use Jolt's penetration axis to allow motion out of it.
            settings.mReturnDeepestPoint = !actorFilter;

            JPH::Vec3 scale = JPH::Vec3::sReplicate(1.0f);
            JPH::RShapeCast shapeCast(
                shapeRef.GetPtr(), scale, transFrom, Misc::Convert::toJolt<JPH::Vec3>(correctMotion));

            // Inherit the actor's collision mask
            int actualMask = collisionMask;
            if (actorFilter)
                actualMask &= ~Layers::ACTOR;

            // Only normal movement sweeps can step onto a body. The ground
            // probe used when placing actors must keep finding the world.
            MaskedObjectLayerFilter objectLayerFilter(actualMask, Layers::ACTOR,
                !actorFilter && (actualMask & Layers::ACTOR));

            ActorSweepFilter bodyFilter(actor, shapeCast);

            const JPH::RVec3 castStart = shapeCast.mCenterOfMassStart.GetTranslation();
            ActorConvexCallback collector(actor, physicsSystem, castStart, castStart, 0.0,
                Misc::Convert::toJolt<JPH::Vec3>(correctMotion), waterLevel);
            lock.ReleaseLock();
            physicsSystem->GetNarrowPhaseQuery().CastShape(shapeCast, settings,
                shapeCast.mCenterOfMassStart.GetTranslation(), collector,
                MaskedBroadPhaseLayerFilter(actualMask, Layers::ACTOR), objectLayerFilter,
                bodyFilter);

            return collector;
        }

        // Shouldn't happen, but just incase lock fails (body invalid or something bad happens)
        Log(Debug::Error) << "Unable to lock body for sweep helper";
        ActorConvexCallback collector;
        return collector;
    }

    void ActorTracer::doTrace(const JPH::BodyID actor, const osg::Vec3f& start, const osg::Vec3f& end,
        const JPH::PhysicsSystem* physicsSystem, const int collisionMask, bool notifyProjectiles, float waterLevel)
    {
        const JPH::RVec3 jphStart = Misc::Convert::toJolt<JPH::RVec3>(start);
        JPH::RVec3 jphEnd = Misc::Convert::toJolt<JPH::RVec3>(end);

        const auto traceCallback = sweepHelper(
            actor, jphStart, jphEnd, physicsSystem, false, collisionMask, JPH::EBackFaceMode::IgnoreBackFaces, waterLevel);

        // Copy the hit data over to our trace results struct:
        if (traceCallback.hasHit())
        {
            mFraction = traceCallback.mClosestHitFraction;
            mPlaneNormal = Misc::Convert::toOsg(traceCallback.mHitNormalWorld);
            mEndPos = (end - start) * mFraction + start;
            mHitPoint = traceCallback.mHitPointWorld;
            mHitObject = traceCallback.mHitCollisionObject;
            mHitObjectLayer = traceCallback.mHitCollisionLayer;
        }
        else
        {
            // fallthrough
            mEndPos = end;
            mPlaneNormal = osg::Vec3f(0.0f, 0.0f, 1.0f);
            mFraction = 1.0f;
            mHitPoint = end;
            mHitObject = nullptr;
            mHitObjectLayer = ObjectLayers::INACTIVE;
        }
        if (notifyProjectiles)
            traceCallback.dispatchProjectileHits(mFraction);
    }

    bool ActorTracer::clearsSlidePath(const osg::Vec3f& horizontalNormal, float approachSpeed) const
    {
        if (mHitObjectLayer != ObjectLayers::RAGDOLL || !mHitObject || !mHitObject->IsDynamic() || !mHitObject->IsActive())
            return false;
        // A struck limb can pass sideways across the slide for just one
        // physics step. Use Jolt's contact velocity, including rotation.
        // Keep the glide if the surface is receding or crossing the path
        // faster than we close on it. Slow settling motion does not count.
        const auto velocity
            = Misc::Convert::toOsg(mHitObject->GetPointVelocity(Misc::Convert::toJolt<JPH::RVec3>(mHitPoint)));
        const float away = -(velocity * horizontalNormal);
        const float across = std::abs(velocity.x() * horizontalNormal.y() - velocity.y() * horizontalNormal.x());
        return away > std::max(PlayerKinetics::StopSpeed, approachSpeed)
            || across > std::max(PlayerKinetics::StopSpeed, approachSpeed - away);
    }

    void ActorTracer::findGround(
        const Actor* actor, const osg::Vec3f& start, const osg::Vec3f& end, const JPH::PhysicsSystem* physicsSystem)
    {
        const auto traceCallback = sweepHelper(actor->getPhysicsBody(), Misc::Convert::toJolt<JPH::RVec3>(start),
            Misc::Convert::toJolt<JPH::RVec3>(end), physicsSystem, true, actor->getCollisionMask(),
            JPH::EBackFaceMode::CollideWithBackFaces);
        if (traceCallback.hasHit())
        {
            mFraction = traceCallback.mClosestHitFraction;
            mPlaneNormal = Misc::Convert::toOsg(traceCallback.mHitNormalWorld);
            mEndPos = (end - start) * mFraction + start;
        }
        else
        {
            mEndPos = end;
            mPlaneNormal = osg::Vec3f(0.0f, 0.0f, 1.0f);
            mFraction = 1.0f;
        }
    }

}
