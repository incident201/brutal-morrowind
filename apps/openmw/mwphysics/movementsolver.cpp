#include "movementsolver.hpp"
#include "../mwphysics/playerkinetics.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/InternalEdgeRemovingCollector.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>

#include <Jolt/Physics/PhysicsSystem.h>

#include <components/esm3/loadgmst.hpp>
#include <components/misc/convert.hpp>

#include "../mwbase/environment.hpp"
#include "../mwmechanics/combat.hpp"

#include "../mwworld/esmstore.hpp"

#include "actor.hpp"
#include "joltlayers.hpp"
#include "constants.hpp"
#include "joltfilters.hpp"
#include "object.hpp"
#include "physicssystem.hpp"
#include "projectile.hpp"
#include "stepper.hpp"
#include "trace.h"

#include <algorithm>
#include <cmath>

namespace MWPhysics
{
    static bool isActor(const JPH::Body* obj)
    {
        assert(obj);
        return obj->GetObjectLayer() == ObjectLayers::ACTOR;
    }

    namespace
    {
        // A small grade/speed floor rejects contact noise and stopped wall slides.
        // Use the support plane, not world Z travel (steps and corrections can fall).
        bool isSlidingDownhill(const osg::Vec3f& velocity, const osg::Vec3f& normal)
        {
            const float speed = std::hypot(velocity.x(), velocity.y());
            return speed > 5.f && isWalkableSlope(normal)
                && velocity.x() * normal.x() + velocity.y() * normal.y() > .01f * normal.z() * speed;
        }

        class ContactCollectionCallback : public JPH::CollideShapeCollector
        {
        public:
            explicit ContactCollectionCallback(const osg::Vec3f& velocity)
                : mVelocity(Misc::Convert::toJolt<JPH::Vec3>(velocity))
            {
            }

            virtual void AddHit(const JPH::CollideShapeResult& inResult) override
            {
                // ignore overlap if we're moving in the same direction as it would push us out (don't change this to
                // >=, that would break detection when not moving)
                JPH::Vec3 worldSpaceNormal = -inResult.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                if (worldSpaceNormal.Dot(mVelocity) > 0.0f)
                    return;

                auto delta = worldSpaceNormal * inResult.mPenetrationDepth;
                mContactSum += delta;
                mMaxX = std::max(std::abs(delta.GetX()), mMaxX);
                mMaxY = std::max(std::abs(delta.GetY()), mMaxY);
                mMaxZ = std::max(std::abs(delta.GetZ()), mMaxZ);
                if (-inResult.mPenetrationDepth < mDistance)
                {
                    mDistance = -inResult.mPenetrationDepth;
                    mNormal = worldSpaceNormal;
                    mDelta = delta;
                }

            }

            float mMaxX = 0.0;
            float mMaxY = 0.0;
            float mMaxZ = 0.0;
            JPH::Vec3 mContactSum{ 0.0, 0.0, 0.0 };
            JPH::Vec3 mNormal{ 0.0, 0.0, 0.0 }; // points towards "me"
            JPH::Vec3 mDelta{ 0.0, 0.0, 0.0 }; // points towards "me"
            float mDistance = 0.0; // negative or zero

        protected:
            JPH::Vec3 mVelocity;
        };
    }

    osg::Vec3f MovementSolver::traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, Actor* actor,
        JPH::PhysicsSystem* physicsSystem, float maxHeight)
    {
        osg::Vec3f offset = actor->getCollisionObjectPosition() - ptr.getRefData().getPosition().asVec3();

        ActorTracer tracer;
        tracer.findGround(actor, position + offset, position + offset - osg::Vec3f(0, 0, maxHeight), physicsSystem);
        if (tracer.mFraction >= 1.0f)
        {
            actor->setOnGround(false);
            return position;
        }

        actor->setOnGround(true);

        // Check if we actually found a valid spawn point (use an infinitely thin ray this time).
        // Required for some broken door destinations in Morrowind.esm, where the spawn point
        // intersects with other geometry if the actor's base is taken into account
        JPH::RVec3 rayOrigin = Misc::Convert::toJolt<JPH::RVec3>(position);
        JPH::RRayCast ray(rayOrigin, JPH::Vec3(0.0f, 0.0f, -maxHeight));

        MaskedObjectLayerFilter objectLayerFilter(Layers::WORLD | Layers::HEIGHTMAP, Layers::ACTOR);

        // Cast ray and return closest hit.
        JPH::RayCastResult hit;
        const bool rayHit
            = physicsSystem->GetNarrowPhaseQuery().CastRay(ray, hit, {}, objectLayerFilter);
        if (rayHit)
        {
            JPH::RVec3 hitPointWorld = ray.GetPointOnRay(hit.mFraction);
            if (((Misc::Convert::toOsg(hitPointWorld) - tracer.mEndPos + offset).length2() > 35 * 35
                    || !isWalkableSlope(tracer.mPlaneNormal)))
            {
                JPH::BodyLockRead lock(physicsSystem->GetBodyLockInterface(), hit.mBodyID);
                if (lock.Succeeded())
                {
                    const JPH::Body& hitBody = lock.GetBody();
                    const JPH::Vec3 normal = hitBody.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, hitPointWorld);
                    actor->setOnSlope(!isWalkableSlope(Misc::Convert::toOsg(normal)));
                    return Misc::Convert::toOsg(hitPointWorld) + osg::Vec3f(0.f, 0.f, sGroundOffset);
                }
            }
        }

        actor->setOnSlope(!isWalkableSlope(tracer.mPlaneNormal));

        return tracer.mEndPos - offset + osg::Vec3f(0.f, 0.f, sGroundOffset);
    }

    void MovementSolver::move(
        ActorFrameData& actor, float time, const JPH::PhysicsSystem* collisionWorld, const WorldFrameData& worldData)
    {
        const osg::Vec3f previous=actor.mPosition;
        actor.mSimulationVelocity=osg::Vec3f();
        // Reset per-frame data
        actor.mWalkingOnWater = false;
        actor.mBodyPush = {};
        actor.mActorPush = {};
        actor.mBrutalSlideDownhill = false;
        actor.mBrutalSlideGroundNormal = osg::Vec3f();
        actor.mBrutalSlideGroundPoint = osg::Vec3f();
        // Anything to collide with?
        if (actor.mSkipCollisionDetection)
        {
            actor.mLocomotionVelocity = osg::Vec3f();
            actor.mPosition += (osg::Quat(actor.mRotation.x(), osg::Vec3f(-1, 0, 0))
                                   * osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1)))
                * actor.mMovement * time;
            if (time>0.f) actor.mSimulationVelocity=(actor.mPosition-previous)/time;
            return;
        }

        // Adjust for collision mesh offset relative to actor's "location"
        // (doTrace doesn't take local/interior collision shape translation into account, so we have to do it on our
        // own) for compatibility with vanilla assets, we have to derive this from the vertical half extent instead of
        // from internal hull translation if not for this hack, the "correct" collision hull position would be
        // physicActor->getScaledMeshTranslation()
        actor.mPosition.z() += actor.mHalfExtentsZ; // vanilla-accurate

        float swimlevel = actor.mSwimLevel + actor.mHalfExtentsZ;

        ActorTracer tracer;

        osg::Vec3f velocity;
        osg::Vec3f slideSupportNormal;

        bool resistOpposing = false;
        if (actor.mPushbackResistTime > 0.f && actor.mPushbackResistDir.length2() > 0.5f)
        {
            const float pushSpeed = actor.mExternalVelocity.x() * actor.mPushbackResistDir.x()
                + actor.mExternalVelocity.y() * actor.mPushbackResistDir.y();
            if (pushSpeed > 60.f && !actor.mFlying && actor.mPosition.z() >= swimlevel)
            {
                resistOpposing = true;
                actor.mPushbackResistTime = std::max(0.f, actor.mPushbackResistTime - time);
            }
            else
            {
                actor.mPushbackResistTime = 0.f;
                actor.mPushbackResistDir = osg::Vec3f();
            }
        }

        // Dead and paralyzed actors underwater will float to the surface,
        // if the CharacterController tells us to do so
        if (actor.mMovement.z() > 0 && actor.mInert && actor.mPosition.z() < swimlevel)
        {
            velocity = osg::Vec3f(0, 0, 1) * 25;
        }
        else if (actor.mPosition.z() < swimlevel || actor.mFlying)
        {
            velocity = (osg::Quat(actor.mRotation.x(), osg::Vec3f(-1, 0, 0))
                           * osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1)))
                * actor.mMovement;
        }
        else if (actor.mKineticMovement)
        {
            // Desired input is rotated once. Persisted momentum stays in world space
            // when the player looks around or releases the controls in mid-air.
            osg::Vec3f wish = osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1)) * actor.mMovement;
            const float jump = wish.z();
            wish.z() = 0.f;
            if (resistOpposing)
            {
                const float wishAlong = wish.x() * actor.mPushbackResistDir.x()
                    + wish.y() * actor.mPushbackResistDir.y();
                if (wishAlong < 0.f)
                {
                    wish.x() -= actor.mPushbackResistDir.x() * wishAlong;
                    wish.y() -= actor.mPushbackResistDir.y() * wishAlong;
                }
            }
            const bool grounded = actor.mIsOnGround && !actor.mIsOnSlope;
            osg::Vec3f& moving = actor.mLocomotionVelocity;
            if (actor.mBrutalRushing)
            {
                // Source adds the animation impulse to the player's velocity.
                // Combine it before friction: decaying two channels separately
                // would apply the stop-speed floor twice and distort a turn.
                moving.x() += actor.mExternalVelocity.x();
                moving.y() += actor.mExternalVelocity.y();
                actor.mInertia.z() += actor.mExternalVelocity.z();
                actor.mExternalVelocity = {};
            }
            if (actor.mBrutalSliding && grounded && !actor.mInert && actor.mInertia.z() <= 0.f
                && actor.mStuckFrames == 0)
            {
                // A close hull sweep proves support at this step, including after
                // a relocation. Never use the long stair-down probe to add gravity
                // along a distant surface or retain a slide in the air.
                tracer.doTrace(actor.mCollisionObject->GetID(), actor.mPosition,
                    actor.mPosition - osg::Vec3f(0, 0, 2.f * sGroundOffset), collisionWorld, actor.mCollisionMask, false,
                    actor.mWaterlevel);
                if (tracer.mFraction < 1.f && !isActor(tracer.mHitObject) && isWalkableSlope(tracer.mPlaneNormal))
                    slideSupportNormal = tracer.mPlaneNormal;
            }
            if (grounded)
            {
                // Source CGameMovement::Friction, then Accelerate.
                const float speed = moving.length();
                if (speed > 0.f)
                {
                    // Rising out of a slide restores standing friction continuously.
                    // Idle/crouching under a ceiling has no slide-friction blend.
                    const float friction = actor.mBrutalRushing
                        ? PlayerKinetics::Friction * PlayerKinetics::RushSurfaceFriction
                        : PlayerKinetics::Friction
                            + (PlayerKinetics::SlideFriction - PlayerKinetics::Friction) * actor.mBrutalSlideFrictionBlend;
                    // Downhill gravity has a low terminal speed on shallow grades.
                    // The ordinary stop-speed floor would artificially pin it there.
                    const float control = isSlidingDownhill(moving, slideSupportNormal)
                        ? speed : std::max(speed, PlayerKinetics::StopSpeed);
                    const float drop = control * friction * time;
                    moving *= std::max(speed - drop, 0.f) / speed;
                }
            }
            if (slideSupportNormal.z() > 0.f)
            {
                const float gravityStep = Constants::GravityUnits * time;
                // Horizontal component of gravity rejected from the support normal.
                moving.x() += gravityStep * slideSupportNormal.z() * slideSupportNormal.x();
                moving.y() += gravityStep * slideSupportNormal.z() * slideSupportNormal.y();
            }
            float wishSpeed = wish.length();
            if (wishSpeed > 0.f && !actor.mBrutalSliding)
            {
                const osg::Vec3f direction = wish / wishSpeed;
                const float accelerate = grounded ? PlayerKinetics::Accelerate : PlayerKinetics::AirAccelerate;
                const float target = grounded ? wishSpeed : std::min(wishSpeed, PlayerKinetics::AirWishCap);
                const float add = target - moving * direction;
                if (add > 0.f)
                    moving += direction * std::min(accelerate * wishSpeed * time, add);
            }
            actor.mInertia.x() = actor.mInertia.y() = 0.f;
            if (grounded && jump > 0.f && !actor.mBrutalSliding)
                actor.mInertia.z() = jump;
            velocity = actor.mLocomotionVelocity;
            velocity.z() = actor.mInertia.z();
            if (slideSupportNormal.z() > 0.f)
                velocity.z() = -(velocity.x() * slideSupportNormal.x() + velocity.y() * slideSupportNormal.y())
                    / slideSupportNormal.z();
        }
        else
        {
            velocity = (osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1))) * actor.mMovement;
            if (resistOpposing)
            {
                const float velAlong = velocity.x() * actor.mPushbackResistDir.x()
                    + velocity.y() * actor.mPushbackResistDir.y();
                if (velAlong < 0.f)
                {
                    velocity.x() -= actor.mPushbackResistDir.x() * velAlong;
                    velocity.y() -= actor.mPushbackResistDir.y() * velAlong;
                }
            }

            if ((velocity.z() > 0.f && actor.mIsOnGround && !actor.mIsOnSlope)
                || (velocity.z() > 0.f && velocity.z() + actor.mInertia.z() <= -velocity.z() && actor.mIsOnSlope))
                actor.mInertia = velocity;
            else if (!actor.mIsOnGround || actor.mIsOnSlope)
                velocity = velocity + actor.mInertia;
        }

        velocity += actor.mExternalVelocity;
        if (!actor.mKineticMovement || actor.mFlying || actor.mPosition.z() < swimlevel)
            actor.mLocomotionVelocity = osg::Vec3f();

        // Now that we have the effective movement vector, apply wind forces to it
        const float velLen = velocity.length();
        if (worldData.mIsInStorm && velLen > 0.f)
        {
            const MWWorld::ESMStore* store = MWBase::Environment::get().getESMStore();
            thread_local const MWWorld::ESMStore* cachedStore = nullptr;
            thread_local float cachedStormWalkMult = 1.f;
            if (store != cachedStore)
            {
                cachedStore = store;
                cachedStormWalkMult = 1.f;
                if (store)
                {
                    if (const ESM::GameSetting* gmst = store->get<ESM::GameSetting>().search("fStromWalkMult"))
                    {
                        const float value = gmst->mValue.getFloat();
                        if (std::isfinite(value))
                            cachedStormWalkMult = value;
                    }
                }
            }
            const float angleCos = worldData.mStormDirection * velocity / velLen;
            velocity *= 1.f + cachedStormWalkMult * angleCos;
        }

        Stepper stepper(collisionWorld, actor.mCollisionObject->GetID(), actor.mWaterlevel);
        osg::Vec3f origVelocity = velocity;
        osg::Vec3f newPosition = actor.mPosition;
        /*
         * A loop to find newPosition using tracer, if successful different from the starting position.
         * nextpos is the local variable used to find potential newPosition, using velocity and remainingTime
         * The initial velocity was set earlier (see above).
         */
        float remainingTime = time;

        int numTimesSlid = 0;
        osg::Vec3f lastSlideNormal(0, 0, 1);
        osg::Vec3f lastSlideNormalFallback(0, 0, 1);
        bool forceGroundTest = false;
        bool touchedSlideActor = false;

        for (int iterations = 0; iterations < sMaxIterations && remainingTime > 0.0001f; ++iterations)
        {
            osg::Vec3f nextpos = newPosition + velocity * remainingTime;
            bool underwater = newPosition.z() < swimlevel;

            // If not able to fly, don't allow to swim up into the air
            if (!actor.mFlying && nextpos.z() > swimlevel && underwater)
            {
                const osg::Vec3f down(0, 0, -1);
                velocity = reject(velocity, down);
                // NOTE: remainingTime is unchanged before the loop continues
                continue; // velocity updated, calculate nextpos again
            }

            if ((newPosition - nextpos).length2() > 0.0001)
            {
                // trace to where character would go if there were no obstructions
                tracer.doTrace(actor.mCollisionObject->GetID(), newPosition, nextpos, collisionWorld,
                    actor.mCollisionMask, true, actor.mWaterlevel);

                // check for obstructions
                if (tracer.mFraction >= 1.0f)
                {
                    newPosition = tracer.mEndPos; // ok to move, so set newPosition
                    break;
                }
            }
            else
            {
                // The current position and next position are nearly the same, so just exit.
                // Do not advance to an untested position, even for small displacements.
                break;
            }

            bool seenGround = !actor.mFlying && !underwater
                && ((actor.mIsOnGround && !actor.mIsOnSlope) || isWalkableSlope(tracer.mPlaneNormal));

            // We hit something. Check if we can step up.
            float hitHeight = tracer.mHitPoint.z() - tracer.mEndPos.z() + actor.mHalfExtentsZ;
            osg::Vec3f oldPosition = newPosition;
            bool usedStepLogic = false;
            // Do not run the stair solver over a limb sweeping across a
            // slide. Its elevated trace can block on a different link and
            // consume the rest of the step even though both are moving out.
            bool clearing = false;
            if (actor.mBrutalSlideFrictionBlend > 0.f && tracer.mHitObjectLayer == ObjectLayers::RAGDOLL)
            {
                osg::Vec3f normal(tracer.mPlaneNormal.x(), tracer.mPlaneNormal.y(), 0.f);
                if (normal.normalize() > .001f)
                    clearing = tracer.clearsSlidePath(normal, -(actor.mLocomotionVelocity * normal));
            }
            if (!isActor(tracer.mHitObject))
            {
                if (hitHeight < Constants::sStepSizeUp && !clearing)
                {
                    // Try to step up onto it.
                    // NOTE: this modifies newPosition and velocity on its own if successful
                    usedStepLogic = stepper.step(newPosition, velocity, remainingTime, seenGround, iterations == 0, actor.mCollisionMask);
                }
                auto* ptrHolder = Misc::Convert::toPointerFromUserData<PtrHolder>(tracer.mHitObject->GetUserData());
                if (Object* hitObject = dynamic_cast<Object*>(ptrHolder))
                {
                    hitObject->addCollision(
                        actor.mIsPlayer ? ScriptedCollisionType_Player : ScriptedCollisionType_Actor);
                }
            }
            if (usedStepLogic)
            {
                if (actor.mIsAquatic && newPosition.z() + actor.mHalfExtentsZ > actor.mWaterlevel)
                    newPosition = oldPosition;
                else if (!actor.mFlying && actor.mPosition.z() >= swimlevel)
                    forceGroundTest = true;
            }
            else
            {
                // Can't step up, so slide against what we ran into
                remainingTime *= (1.0f - tracer.mFraction);

                auto planeNormal = tracer.mPlaneNormal;
                // need to know the unadjusted normal to handle certain types of seams properly
                const auto origPlaneNormal = planeNormal;

                // Report only the velocity contributed by the external channel,
                // and only a blocking non-walkable contact (successful stair steps
                // take the other branch). Keep the strongest contact per frame.
                const float closingSpeed = -(actor.mExternalVelocity * origPlaneNormal);
                if (!isWalkableSlope(origPlaneNormal) && closingSpeed > actor.mExternalImpactSpeed)
                {
                    actor.mExternalImpactSpeed = closingSpeed;
                    actor.mExternalImpactPosition = tracer.mHitPoint;
                    actor.mExternalImpactNormal = origPlaneNormal;
                    actor.mExternalImpactObject = tracer.mHitObject;
                }
                if (!isWalkableSlope(origPlaneNormal) && closingSpeed > 0.f)
                {
                    actor.mExternalVelocity = reject(actor.mExternalVelocity, origPlaneNormal);
                    if (!actor.mFlying && !underwater)
                        actor.mExternalVelocity.z() = 0.f;
                }

                // If we touched the ground this frame, and whatever we ran into is a wall of some sort,
                // pretend that its collision normal is pointing horizontally
                // (fixes snagging on slightly downward-facing walls, and crawling up the bases of very steep walls
                // because of the collision margin)
                const bool bodyInWay = tracer.mHitObjectLayer == ObjectLayers::RAGDOLL && !actor.mFlying
                    && !underwater && actor.mInertia.z() <= 0.f && actor.mIsOnGround;
                if ((bodyInWay || (seenGround && !isWalkableSlope(planeNormal))) && planeNormal.z() != 0)
                {
                    planeNormal.z() = 0;
                    planeNormal.normalize();
                }

                // Keep one contact per actor, even at a junction of several
                // links. The parallel sweep only records a request. Jolt
                // resolves it with the joints and the floor in the next step.
                // Some idle animations (e.g. the Hunger) have lateral root
                // motion. They still collide, but do not exert walking thrust
                // on a sleeping body under the actor.
                if (bodyInWay && !actor.mInert && !actor.mBrutalSliding
                    && (actor.mHasMovementInput || actor.mBrutalRushing) && actor.mMovement.length2() > 0.f)
                {
                    const float speed = -((origVelocity - actor.mExternalVelocity) * planeNormal);
                    if (speed > actor.mBodyPush.speed)
                        actor.mBodyPush = { tracer.mHitObject, tracer.mHitPoint, -planeNormal, speed };
                }

                if (actor.mIsPlayer && isActor(tracer.mHitObject) && !actor.mInert && !actor.mBrutalSliding
                    && !actor.mFlying && !underwater && actor.mHasMovementInput)
                {
                    osg::Vec3f hNormal(planeNormal.x(), planeNormal.y(), 0.f);
                    if (hNormal.normalize() > 0.001f)
                    {
                        osg::Vec3f wish = osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1)) * actor.mMovement;
                        wish.z() = 0.f;
                        const float closing = std::max(-(origVelocity * hNormal), -(wish * hNormal));
                        if (closing > 1.f && closing > actor.mActorPush.speed)
                            actor.mActorPush = { tracer.mHitObject, -hNormal, closing };
                    }
                }

                if (actor.mKineticMovement && (bodyInWay || !isWalkableSlope(origPlaneNormal)))
                {
                    // Clip only into the blocking wall. Never store attempted motion
                    // behind walls, and never turn a ceiling hit into horizontal braking.
                    osg::Vec3f horizontalNormal(planeNormal.x(), planeNormal.y(), 0.f);
                    if (horizontalNormal.normalize() > 0.001f
                        && actor.mLocomotionVelocity * horizontalNormal < 0.f)
                    {
                        auto* hitActor = isActor(tracer.mHitObject)
                            ? dynamic_cast<Actor*>(Misc::Convert::toPointerFromUserData<PtrHolder>(tracer.mHitObject->GetUserData())) : nullptr;
                        const float approach = -(actor.mLocomotionVelocity * horizontalNormal);
                        const bool slideContact = actor.mBrutalSlideFrictionBlend > 0.f && actor.mIsOnGround
                            && !actor.mIsOnSlope && !actor.mInert && !actor.mFlying && !underwater
                            && actor.mStuckFrames == 0
                            && actor.mSlideActorContactTime < PlayerKinetics::SlideActorContactDuration
                            && ((hitActor && hitActor->canReceiveSlideKnockdown()) || (bodyInWay && clearing));
                        if (slideContact)
                        {
                            // Keep only the friction-decayed momentum through
                            // knockdown and momentary contact with a yielding
                            // link. The sweep still blocks actual travel.
                            touchedSlideActor = true;
                            if (bodyInWay)
                            {
                                const float speed = std::min(approach, -(origVelocity * horizontalNormal));
                                if (speed > 0.f && speed >= actor.mBodyPush.speed)
                                    actor.mBodyPush
                                        = { tracer.mHitObject, tracer.mHitPoint, -horizontalNormal, speed, time };
                            }
                        }
                        else
                        {
                            actor.mLocomotionVelocity = reject(actor.mLocomotionVelocity, horizontalNormal);
                            // A real obstruction ends the handoff grace for this
                            // glide; removing it must not revive stored motion.
                            actor.mSlideActorContactTime = PlayerKinetics::SlideActorContactDuration;
                        }
                    }
                    if (origPlaneNormal.z() < -0.5f && actor.mInertia.z() > 0.f)
                        actor.mInertia.z() = 0.f;
                }

                // Move up to what we ran into (with a bit of a collision margin)
                if ((newPosition - tracer.mEndPos).length2() > sCollisionMargin * sCollisionMargin)
                {
                    auto direction = velocity;
                    direction.normalize();
                    newPosition = tracer.mEndPos;
                    newPosition -= direction * sCollisionMargin;
                }

                osg::Vec3f newVelocity = (velocity * planeNormal <= 0.0) ? reject(velocity, planeNormal) : velocity;
                bool usedSeamLogic = false;

                // check for the current and previous collision planes forming an acute angle; slide along the seam if
                // they do for this, we want to use the original plane normal, or else certain types of geometry will
                // snag
                if (numTimesSlid > 0)
                {
                    const auto seamNormal = bodyInWay ? planeNormal : origPlaneNormal;
                    auto dotA = lastSlideNormal * seamNormal;
                    auto dotB = lastSlideNormalFallback * seamNormal;
                    if (numTimesSlid <= 1) // ignore fallback normal if this is only the first or second slide
                        dotB = 1.0;
                    if (dotA <= 0.0 || dotB <= 0.0)
                    {
                        osg::Vec3f bestNormal = lastSlideNormal;
                        // use previous-to-previous collision plane if it's acute with current plane but actual previous
                        // plane isn't
                        if (dotB < dotA)
                        {
                            bestNormal = lastSlideNormalFallback;
                            lastSlideNormal = lastSlideNormalFallback;
                        }

                        auto constraintVector = bestNormal ^ seamNormal; // cross product
                        if (constraintVector.length2() > 0) // only if it's not zero length
                        {
                            constraintVector.normalize();
                            newVelocity = project(velocity, constraintVector);

                            // version of surface rejection for acute crevices/seams
                            auto averageNormal = bestNormal + seamNormal;
                            averageNormal.normalize();
                            tracer.doTrace(actor.mCollisionObject->GetID(), newPosition,
                                newPosition + averageNormal * (sCollisionMargin * 2.0), collisionWorld,
                                actor.mCollisionMask, false, actor.mWaterlevel);
                            newPosition = (newPosition + tracer.mEndPos) / 2.0;

                            usedSeamLogic = true;
                        }
                    }
                }
                // otherwise just keep the normal vector rejection

                // move away from the collision plane slightly, if possible
                // this reduces getting stuck in some concave geometry, like the gaps above the railings in some
                // ald'ruhn buildings this is different from the normal collision margin, because the normal collision
                // margin is along the movement path, but this is along the collision normal
                if (!usedSeamLogic)
                {
                    tracer.doTrace(actor.mCollisionObject->GetID(), newPosition,
                        newPosition + planeNormal * (sCollisionMargin * 2.0), collisionWorld, actor.mCollisionMask,
                        false, actor.mWaterlevel);
                    newPosition = (newPosition + tracer.mEndPos) / 2.0;
                }

                // short circuit if we went backwards, but only if it was mostly horizontal and we're on the ground
                if (seenGround && newVelocity * origVelocity <= 0.0f)
                {
                    auto perpendicular = newVelocity ^ origVelocity;
                    if (perpendicular.length2() > 0.0f)
                    {
                        perpendicular.normalize();
                        if (std::abs(perpendicular.z()) > 0.7071f)
                            break;
                    }
                }

                // Do not allow sliding up steep slopes if there is gravity.
                // The purpose of this is to prevent air control from letting you slide up tall, unwalkable slopes.
                // For that purpose, it is not necessary to do it when trying to slide along acute seams/crevices (i.e.
                // usedSeamLogic) and doing so would actually break air control in some situations where vanilla allows
                // air control. Vanilla actually allows you to slide up slopes as long as you're in the "walking"
                // animation, which can be true even in the air, so allowing this for seams isn't a compatibility break.
                if (bodyInWay || (newPosition.z() >= swimlevel && !actor.mFlying && !isWalkableSlope(planeNormal) && !usedSeamLogic))
                    newVelocity.z() = std::min(newVelocity.z(), velocity.z());

                numTimesSlid += 1;
                lastSlideNormalFallback = lastSlideNormal;
                lastSlideNormal = bodyInWay ? planeNormal : origPlaneNormal;
                velocity = newVelocity;
            }
        }

        const osg::Vec3f beforeGroundCorrection = newPosition;
        if (touchedSlideActor)
            actor.mSlideActorContactTime += time;
        osg::Vec3f groundNormal, groundPoint;
        bool continuousWalkableGround = false;
        bool closeSlideSupport = false;
        bool isOnGround = false;
        bool isOnSlope = false;
        if (forceGroundTest || (actor.mInertia.z() <= 0.f && newPosition.z() >= swimlevel))
        {
            const float dropDistance = 2 * sGroundOffset + (actor.mIsOnGround ? sStepSizeDown : 0);
            tracer = stepper.findSupport(newPosition, dropDistance, actor.mCollisionMask);
            if (tracer.mFraction < 1.0f)
            {
                if (!isActor(tracer.mHitObject))
                {
                    isOnGround = true;
                    isOnSlope = !isWalkableSlope(tracer.mPlaneNormal);
                    if (!actor.mFlying)
                        actor.mStandingOn = tracer.mHitObject;

                    if (tracer.mHitObjectLayer == ObjectLayers::WATER)
                        actor.mWalkingOnWater = true;
                    if (!actor.mFlying && !isOnSlope)
                    {
                        // Save this before the clearance trace overwrites the ground hit.
                        groundNormal = tracer.mPlaneNormal;
                        groundPoint = tracer.mHitPoint;
                        const bool onBody = tracer.mHitObjectLayer == ObjectLayers::RAGDOLL;
                        const auto support = tracer.mEndPos;
                        closeSlideSupport = tracer.mFraction * dropDistance <= 2.f * sGroundOffset;
                        continuousWalkableGround = actor.mIsOnGround && !actor.mIsOnSlope;
                        if (tracer.mFraction * dropDistance > sGroundOffset)
                            newPosition.z() = tracer.mEndPos.z() + sGroundOffset;
                        else
                        {
                            newPosition.z() = tracer.mEndPos.z();
                            tracer.doTrace(actor.mCollisionObject->GetID(), newPosition,
                                newPosition + osg::Vec3f(0, 0, 2 * sGroundOffset), collisionWorld, actor.mCollisionMask,
                                false, actor.mWaterlevel);
                            newPosition = (newPosition + tracer.mEndPos) / 2.0;
                        }
                        // On a rounded body the clearance correction alone can
                        // raise the walker a little every frame, even after a
                        // rejected step. Don't let that turn into a climb.
                        if (onBody && actor.mIsOnGround && actor.mInertia.z() <= 0.f
                            && newPosition.z() > actor.mPosition.z()
                            && !stepper.withinStepOfGround(support, actor.mCollisionMask))
                            newPosition.z() = std::max(actor.mPosition.z(), support.z());
                    }
                }
                else
                {
                    // Vanilla allows actors to float on top of other actors. Do not push them off.
                    if (!actor.mFlying && isWalkableSlope(tracer.mPlaneNormal)
                        && tracer.mEndPos.z() + sGroundOffset <= newPosition.z())
                        newPosition.z() = tracer.mEndPos.z() + sGroundOffset;

                    isOnGround = false;
                }
            }
            // forcibly treat stuck actors as if they're on flat ground because buggy collisions when inside of things
            // can/will break ground detection
            if (actor.mStuckFrames > 0)
            {
                isOnGround = true;
                isOnSlope = false;
            }
        }

        // Position corrections are not momentum: the final ground probe may snap a
        // previously grounded actor down after an external position change. Keep only
        // the part needed to follow a continuous walkable slope as physical movement.
        osg::Vec3f groundCorrection = newPosition - beforeGroundCorrection;
        if (continuousWalkableGround && groundNormal.z() > 0.f)
        {
            const osg::Vec3f sweptMovement = beforeGroundCorrection - actor.mPosition;
            const float tangentRise
                = -(groundNormal.x() * sweptMovement.x() + groundNormal.y() * sweptMovement.y()) / groundNormal.z();
            const float tangentCorrection = tangentRise - sweptMovement.z();
            groundCorrection.z() -= std::clamp(tangentCorrection,
                std::min(0.f, groundCorrection.z()), std::max(0.f, groundCorrection.z()));
        }

        if ((isOnGround && !isOnSlope) || newPosition.z() < swimlevel || actor.mFlying)
            actor.mInertia = osg::Vec3f(0.f, 0.f, 0.f);
        else
        {
            // Preserve downhill departure momentum when the supporting ramp ends.
            // Subsequent airborne steps are owned entirely by ordinary gravity.
            if (slideSupportNormal.z() > 0.f)
                actor.mInertia.z() = std::min(actor.mInertia.z(), origVelocity.z());
            actor.mInertia.z() -= time * Constants::GravityUnits;
            if (actor.mInertia.z() < 0)
                actor.mInertia.z() *= actor.mSlowFall;
            actor.mInertia.z() = std::max(actor.mInertia.z(), Constants::MaxFallSpeed);
            if (actor.mSlowFall < 1.f)
            {
                actor.mInertia.x() *= actor.mSlowFall;
                actor.mInertia.y() *= actor.mSlowFall;
            }
        }
        if (actor.mFlying || newPosition.z() < swimlevel)
            actor.mExternalVelocity *= std::exp(-3.f * time);
        else if (isOnGround)
        {
            const float speed = actor.mExternalVelocity.length();
            if (speed > 0.f)
            {
                const float drop = actor.mBrutalRushing
                    ? std::max(speed, PlayerKinetics::StopSpeed) * PlayerKinetics::Friction
                        * PlayerKinetics::RushSurfaceFriction * time
                    : 850.f * time;
                actor.mExternalVelocity *= std::max(0.f, 1.f - drop / speed);
            }
        }

        actor.mIsOnGround = isOnGround;
        actor.mIsOnSlope = isOnSlope;

        actor.mPosition = newPosition;
        // remove what was added earlier in compensating for doTrace not taking interior transformation into account
        actor.mPosition.z() -= actor.mHalfExtentsZ; // vanilla-accurate
        if (time > 0.f)
            actor.mSimulationVelocity = (actor.mPosition - previous - groundCorrection) / time;
        if ((actor.mBrutalSliding || actor.mBrutalSlideLow) && !actor.mInert && closeSlideSupport && isOnGround && !isOnSlope
            && actor.mStuckFrames == 0 && newPosition.z() >= swimlevel)
        {
            actor.mBrutalSlideGroundNormal = groundNormal;
            actor.mBrutalSlideGroundPoint = groundPoint;
            actor.mBrutalSlideDownhill = actor.mBrutalSliding && isSlidingDownhill(actor.mSimulationVelocity, groundNormal);
        }
    }

    void MovementSolver::finishSlide(ActorFrameData& frame, const JPH::PhysicsSystem& world)
    {
        if (!frame.mIsOnGround || frame.mIsOnSlope
            || frame.mSlideActorContactTime >= PlayerKinetics::SlideActorContactDuration)
            return;
        const auto& push = frame.mBodyPush;
        const float remaining = std::clamp(push.speed - frame.mSimulationVelocity * push.direction, 0.f, push.speed);
        const auto start = frame.mPosition + osg::Vec3f(0, 0, frame.mHalfExtentsZ);
        ActorTracer support;
        const Stepper stepper(&world, frame.mCollisionObject->GetID(), frame.mWaterlevel);
        const float distance
            = stepper.followSlide(start, push.direction, remaining * push.slideStep, frame.mCollisionMask, support);
        if (distance <= 0.f)
            return;
        const auto offset = push.direction * distance;
        frame.mPosition += offset;
        frame.mSimulationVelocity += offset / push.slideStep;
        frame.mStandingOn = support.mHitObject;
        frame.mWalkingOnWater = support.mHitObjectLayer == ObjectLayers::WATER;
        frame.mBrutalSlideGroundPoint = support.mHitPoint;
        frame.mBrutalSlideGroundNormal = support.mPlaneNormal;
        frame.mBrutalSlideDownhill
            = frame.mBrutalSliding && isSlidingDownhill(frame.mSimulationVelocity, support.mPlaneNormal);
    }

    namespace
    {
        class ProjectileFilter final : public JPH::BodyFilter
        {
        public:
            explicit ProjectileFilter(const ProjectileFrameData& frame)
                : mFrame(frame)
                , mPhysical(!frame.mProjectile->isMagic() && MWMechanics::physicalProjectiles())
            {
            }

            bool ShouldCollideLocked(const JPH::Body& body) const override
            {
                if (&body == mFrame.mCaster || &body == mFrame.mCollisionObject)
                    return false;
                const Projectile& shot = *mFrame.mProjectile;
                const auto group = Layers::group(body.GetObjectLayer());
                const auto* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(body.GetUserData());
                if (group == Layers::ACTOR)
                    return shot.isValidTarget(&body);
                if (group == Layers::PROJECTILE)
                {
                    const auto* other = static_cast<const Projectile*>(holder);
                    return other->isActive() && other->getCasterCollisionObject()
                        && shot.isValidTarget(other->getCasterCollisionObject());
                }
                if (group == Layers::RAGDOLL)
                {
                    // A knocked-down actor's normal hull is disabled. Magic must
                    // still hit the living actor, but pass through a corpse.
                    if (!holder || (!mPhysical && !holder->isLivingRagdoll()))
                        return false;
                    if (!shot.isValidTargetPtr(holder->getPtr()))
                        return false;
                }
                return !mPhysical || !holder || !(group & (Layers::WORLD | Layers::DYNAMIC_WORLD))
                    || !MWMechanics::isMissileItem(holder->getPtr());
            }

        private:
            const ProjectileFrameData& mFrame;
            bool mPhysical;
        };
    }

    void MovementSolver::move(ProjectileFrameData& projectile, float time, const JPH::PhysicsSystem* collisionWorld)
    {
        const osg::Vec3f from = projectile.mPosition;
        const osg::Vec3f to = from + projectile.mMovement * time;
        if (from == to || !projectile.mProjectile->isActive())
            return;

        int mask = CollisionMask_AnyPhysical | Layers::DYNAMIC_WORLD;
        if (!projectile.mProjectile->collidesWithWater())
            mask &= ~Layers::WATER;

        const auto start = Misc::Convert::toJolt<JPH::RVec3>(from);
        JPH::RShapeCast cast(projectile.mCollisionObject->GetShape(), JPH::Vec3::sReplicate(1),
            JPH::RMat44::sTranslation(start), Misc::Convert::toJolt<JPH::Vec3>(to - from));
        JPH::ShapeCastSettings settings;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        settings.mReturnDeepestPoint = true;
        JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hits;
        collisionWorld->GetNarrowPhaseQuery().CastShape(cast, settings, start, hits, {},
            MaskedObjectLayerFilter(mask), ProjectileFilter(projectile));

        if (projectile.mShields)
        {
            float closestFraction = hits.HadHit() ? hits.mHit.mFraction : 1.f;
            const ProjectileShield* defender = nullptr;
            std::optional<ProjectileShield::Contact> contact;
            for (const auto& shield : *projectile.mShields)
            {
                if (!projectile.mProjectile->isValidTarget(shield.mCollider))
                    continue;
                if (const auto hit = shield.intersect(from, to, closestFraction))
                {
                    closestFraction = hit->mFraction;
                    defender = &shield;
                    contact = hit;
                }
            }
            if (defender)
            {
                projectile.mProjectile->hit(defender->mActor, contact->mPoint,
                    contact->mNormal, ProjectileHitType::Shield);
                projectile.mPosition = contact->mPoint;
                return;
            }
        }
        projectile.mPosition = to;
        if (!hits.HadHit())
            return;

        const auto& hit = hits.mHit;
        JPH::BodyLockRead body(collisionWorld->GetBodyLockInterface(), hit.mBodyID2);
        if (!body.Succeeded())
            return;
        const auto& target = body.GetBody();
        projectile.mPosition = from + Misc::Convert::toOsg(hit.mContactPointOn2);
        const auto normal = Misc::Convert::toOsg(-hit.mPenetrationAxis.NormalizedOr(
            cast.mDirection.NormalizedOr(JPH::Vec3::sAxisZ())));
        const auto type = getProjectileHitType(Layers::group(target.GetObjectLayer()));
        if (type == ProjectileHitType::Projectile)
        {
            auto* other = static_cast<Projectile*>(Misc::Convert::toPointerFromUserData<PtrHolder>(target.GetUserData()));
            other->hit(projectile.mCollisionObject, projectile.mPosition, -normal, type);
        }
        projectile.mProjectile->hit(&target, projectile.mPosition, normal, type);
    }

    void MovementSolver::unstuck(ActorFrameData& actor, const JPH::PhysicsSystem* collisionWorld)
    {
        if (actor.mSkipCollisionDetection) // noclipping/tcl
            return;

        if (actor.mMovement.length2() == 0) // no AI nor player attempted to move, current position is assumed correct
            return;

        auto tempPosition = actor.mPosition;

        if (actor.mStuckFrames >= 10)
        {
            if ((actor.mLastStuckPosition - actor.mPosition).length2() < 100)
                return;
            else
            {
                actor.mStuckFrames = 0;
                actor.mLastStuckPosition = { 0, 0, 0 };
            }
        }

        // use vanilla-accurate collision hull position hack (do same hitbox offset hack as movement solver)
        // if vanilla compatibility didn't matter, the "correct" collision hull position would be
        // physicActor->getScaledMeshTranslation()
        const auto verticalHalfExtent = osg::Vec3f(0.0, 0.0, actor.mHalfExtentsZ);

        // use a 3d approximation of the movement vector to better judge player intent
        auto velocity = (osg::Quat(actor.mRotation.x(), osg::Vec3f(-1, 0, 0))
                            * osg::Quat(actor.mRotation.y(), osg::Vec3f(0, 0, -1)))
            * actor.mMovement;
        // try to pop outside of the world before doing anything else if we're inside of it
        if (!actor.mIsOnGround || actor.mIsOnSlope)
            velocity += actor.mInertia;

        // because of the internal collision box offset hack, and the fact that we're moving the collision box manually,
        // we need to replicate part of the collision box's transform process from scratch
        osg::Vec3f refPosition = tempPosition + verticalHalfExtent;
        osg::Vec3f goodPosition = refPosition;
        auto gatherContacts = [&](JPH::Vec3 newOffset) {
            newOffset += newOffset.NormalizedOr(JPH::Vec3::sZero()) * sCollisionMargin;
            goodPosition = refPosition + Misc::Convert::toOsg(newOffset);
            const auto center = Misc::Convert::toJolt<JPH::RVec3>(goodPosition);
            const auto transform = JPH::RMat44::sRotationTranslation(actor.mCollisionObject->GetRotation(), center);
            ContactCollectionCallback callback(velocity);
            // Probe the candidate transform without moving the live actor. Other
            // workers may be querying its current pose at the same time.
            int mask = actor.mCollisionMask & ~(Layers::ACTOR | Layers::PROJECTILE);
            JPH::CollideShapeSettings settings;
            settings.mActiveEdgeMode = JPH::EActiveEdgeMode::CollideWithAll;
            settings.mCollectFacesMode = JPH::ECollectFacesMode::CollectFaces;
            JPH::InternalEdgeRemovingCollector edgeCollector(callback,
                collisionWorld->GetPhysicsSettings().mInternalEdgeRemovalVertexToleranceSq);
            collisionWorld->GetNarrowPhaseQuery().CollideShape(actor.mCollisionObject->GetShape(),
                JPH::Vec3::sReplicate(1), transform, settings, center, edgeCollector,
                MaskedBroadPhaseLayerFilter(mask, Layers::ACTOR),
                MaskedObjectLayerFilter(mask, Layers::ACTOR));
            edgeCollector.Flush();
            return callback;
        };

        // check whether we're inside the world with our collision box with manually-derived offset
        auto contactCallback = gatherContacts({ 0.0, 0.0, 0.0 });
        if (contactCallback.mDistance < -sAllowedPenetration)
        {
            ++actor.mStuckFrames;
            actor.mLastStuckPosition = actor.mPosition;
            // we are; try moving it out of the world
            auto positionDelta = contactCallback.mContactSum;
            // limit rejection delta to the largest known individual rejections
            if (std::abs(positionDelta.GetX()) > contactCallback.mMaxX)
                positionDelta *= contactCallback.mMaxX / std::abs(positionDelta.GetX());
            if (std::abs(positionDelta.GetY()) > contactCallback.mMaxY)
                positionDelta *= contactCallback.mMaxY / std::abs(positionDelta.GetY());
            if (std::abs(positionDelta.GetZ()) > contactCallback.mMaxZ)
                positionDelta *= contactCallback.mMaxZ / std::abs(positionDelta.GetZ());

            // The center of a large flying creature can already be above
            // the ceiling in a low room. A smaller overlap there can mean
            // moving the whole actor outside the cell. Keep its reference
            // on the room side when trying each unstuck displacement.
            const auto improves = [&](const ContactCollectionCallback& candidate) {
                if (candidate.mDistance <= contactCallback.mDistance)
                    return false;
                if (!actor.mFlying || actor.mIsPlayer)
                    return true;
                const auto origin = Misc::Convert::toJolt<JPH::RVec3>(actor.mPosition) + JPH::Vec3::sAxisZ();
                JPH::RRayCast ray(origin, Misc::Convert::toJolt<JPH::Vec3>(goodPosition - refPosition));
                JPH::RayCastResult path;
                return !collisionWorld->GetNarrowPhaseQuery().CastRay(ray, path, {},
                    MaskedObjectLayerFilter(Layers::SCENERY));
            };
            auto contactCallback2 = gatherContacts(positionDelta);
            // successfully moved further out from contact (does not have to be in open space, just less inside of
            // things)
            if (improves(contactCallback2))
                tempPosition = goodPosition - verticalHalfExtent;
            // try again but only upwards (fixes some bad coc floors)
            else
            {
                // upwards-only offset
                auto contactCallback3 = gatherContacts({ 0.0, 0.0, std::abs(positionDelta.GetZ()) });
                // success
                if (improves(contactCallback3))
                    tempPosition = goodPosition - verticalHalfExtent;
                else
                // try again but fixed distance up
                {
                    auto contactCallback4 = gatherContacts({ 0.0, 0.0, 10.0 });
                    // success
                    if (improves(contactCallback4))
                        tempPosition = goodPosition - verticalHalfExtent;
                }
            }
        }
        else
        {
            actor.mStuckFrames = 0;
            actor.mLastStuckPosition = { 0, 0, 0 };
        }

        actor.mPosition = tempPosition;
    }
}
