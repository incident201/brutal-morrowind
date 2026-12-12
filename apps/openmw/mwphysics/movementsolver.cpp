#include "movementsolver.hpp"
#include "../mwphysics/playerkinetics.hpp"

#include <BulletCollision/CollisionDispatch/btCollisionObject.h>
#include <BulletCollision/CollisionDispatch/btCollisionWorld.h>
#include <BulletCollision/CollisionShapes/btConvexShape.h>

#include <components/esm3/loadgmst.hpp>
#include <components/misc/convert.hpp>

#include "../mwbase/environment.hpp"
#include "../mwmechanics/combat.hpp"

#include "../mwworld/esmstore.hpp"

#include "actor.hpp"
#include "collisiontype.hpp"
#include "constants.hpp"
#include "contacttestwrapper.h"
#include "object.hpp"
#include "physicssystem.hpp"
#include "projectile.hpp"
#include "projectileconvexcallback.hpp"
#include "stepper.hpp"
#include "trace.h"

#include <algorithm>
#include <cmath>

namespace MWPhysics
{
    static bool isActor(const btCollisionObject* obj)
    {
        assert(obj);
        return obj->getBroadphaseHandle()->m_collisionFilterGroup == CollisionType_Actor;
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

        class ContactCollectionCallback : public btCollisionWorld::ContactResultCallback
        {
        public:
            explicit ContactCollectionCallback(const btCollisionObject& me, const osg::Vec3f& velocity)
                : mVelocity(Misc::Convert::toBullet(velocity))
                , mIgnoreDynamic(!(me.getBroadphaseHandle()->m_collisionFilterMask & CollisionType_Actor))
            {
                m_collisionFilterGroup = me.getBroadphaseHandle()->m_collisionFilterGroup;
                m_collisionFilterMask = me.getBroadphaseHandle()->m_collisionFilterMask & ~CollisionType_Projectile;
            }

            bool needsCollision(btBroadphaseProxy* proxy0) const override
            {
                // Ragdoll contact is resolved on the rigid bodies, not by
                // ejecting the character from their articulated pose.
                if (proxy0->m_collisionFilterGroup == CollisionType_Dynamic)
                    return false;
                if (mIgnoreDynamic && (proxy0->m_collisionFilterGroup & CollisionType_Dynamic) != 0)
                    return false;
                return ContactResultCallback::needsCollision(proxy0);
            }

            btScalar addSingleResult(btManifoldPoint& contact, const btCollisionObjectWrapper* colObj0Wrap,
                int /*partId0*/, int /*index0*/, const btCollisionObjectWrapper* colObj1Wrap, int /*partId1*/,
                int /*index1*/) override
            {
                if (isActor(colObj0Wrap->getCollisionObject()) && isActor(colObj1Wrap->getCollisionObject()))
                    return 0.0;
                // ignore overlap if we're moving in the same direction as it would push us out (don't change this to
                // >=, that would break detection when not moving)
                if (contact.m_normalWorldOnB.dot(mVelocity) > 0.0)
                    return 0.0;
                auto delta = contact.m_normalWorldOnB * -contact.m_distance1;
                mContactSum += delta;
                mMaxX = std::max(std::abs(delta.x()), mMaxX);
                mMaxY = std::max(std::abs(delta.y()), mMaxY);
                mMaxZ = std::max(std::abs(delta.z()), mMaxZ);
                if (contact.m_distance1 < mDistance)
                {
                    mDistance = contact.m_distance1;
                    mNormal = contact.m_normalWorldOnB;
                    mDelta = delta;
                    return mDistance;
                }
                else
                {
                    return 0.0;
                }
            }

            btScalar mMaxX = 0.0;
            btScalar mMaxY = 0.0;
            btScalar mMaxZ = 0.0;
            btVector3 mContactSum{ 0.0, 0.0, 0.0 };
            btVector3 mNormal{ 0.0, 0.0, 0.0 }; // points towards "me"
            btVector3 mDelta{ 0.0, 0.0, 0.0 }; // points towards "me"
            btScalar mDistance = 0.0; // negative or zero

        protected:
            btVector3 mVelocity;
            bool mIgnoreDynamic = false;
        };
    }

    osg::Vec3f MovementSolver::traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, Actor* actor,
        btCollisionWorld* collisionWorld, float maxHeight)
    {
        osg::Vec3f offset = actor->getCollisionObjectPosition() - ptr.getRefData().getPosition().asVec3();

        ActorTracer tracer;
        tracer.findGround(actor, position + offset, position + offset - osg::Vec3f(0, 0, maxHeight), collisionWorld);
        if (tracer.mFraction >= 1.0f)
        {
            actor->setOnGround(false);
            return position;
        }

        actor->setOnGround(true);

        // Check if we actually found a valid spawn point (use an infinitely thin ray this time).
        // Required for some broken door destinations in Morrowind.esm, where the spawn point
        // intersects with other geometry if the actor's base is taken into account
        btVector3 from = Misc::Convert::toBullet(position);
        btVector3 to = from - btVector3(0, 0, maxHeight);

        btCollisionWorld::ClosestRayResultCallback resultCallback1(from, to);
        resultCallback1.m_collisionFilterGroup = CollisionType_AnyPhysical;
        resultCallback1.m_collisionFilterMask = CollisionType_World | CollisionType_HeightMap;

        collisionWorld->rayTest(from, to, resultCallback1);

        if (resultCallback1.hasHit()
            && ((Misc::Convert::toOsg(resultCallback1.m_hitPointWorld) - tracer.mEndPos + offset).length2() > 35 * 35
                || !isWalkableSlope(tracer.mPlaneNormal)))
        {
            actor->setOnSlope(!isWalkableSlope(resultCallback1.m_hitNormalWorld));
            return Misc::Convert::toOsg(resultCallback1.m_hitPointWorld) + osg::Vec3f(0.f, 0.f, sGroundOffset);
        }

        actor->setOnSlope(!isWalkableSlope(tracer.mPlaneNormal));

        return tracer.mEndPos - offset + osg::Vec3f(0.f, 0.f, sGroundOffset);
    }

    void MovementSolver::move(
        ActorFrameData& actor, float time, const btCollisionWorld* collisionWorld, const WorldFrameData& worldData)
    {
        const osg::Vec3f previous=actor.mPosition;
        actor.mSimulationVelocity=osg::Vec3f();
        // Reset per-frame data
        actor.mWalkingOnWater = false;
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
                tracer.doTrace(actor.mCollisionObject, actor.mPosition,
                    actor.mPosition - osg::Vec3f(0, 0, 2.f * sGroundOffset), collisionWorld);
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
        if (worldData.mIsInStorm && velocity.length() > 0)
        {
            const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
            const float fStromWalkMult = store.get<ESM::GameSetting>().find("fStromWalkMult")->mValue.getFloat();
            const float angleCos = worldData.mStormDirection * velocity / velocity.length();
            velocity *= 1.f + fStromWalkMult * angleCos;
        }

        Stepper stepper(collisionWorld, actor.mCollisionObject);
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
                tracer.doTrace(actor.mCollisionObject, newPosition, nextpos, collisionWorld, actor.mIsOnGround);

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
                // Note: Bullet can trigger an assert in debug modes if the positions
                // are the same, since that causes it to attempt to normalize a zero
                // length vector (which can also happen with nearly identical vectors, since
                // precision can be lost due to any math Bullet does internally). Since we
                // aren't performing any collision detection, we want to reject the next
                // position, so that we don't slowly move inside another object.
                break;
            }

            bool seenGround = !actor.mFlying && !underwater
                && ((actor.mIsOnGround && !actor.mIsOnSlope) || isWalkableSlope(tracer.mPlaneNormal));

            // We hit something. Check if we can step up.
            float hitHeight = tracer.mHitPoint.z() - tracer.mEndPos.z() + actor.mHalfExtentsZ;
            osg::Vec3f oldPosition = newPosition;
            bool usedStepLogic = false;
            if (!isActor(tracer.mHitObject))
            {
                if (hitHeight < Constants::sStepSizeUp)
                {
                    // Try to step up onto it.
                    // NOTE: this modifies newPosition and velocity on its own if successful
                    usedStepLogic = stepper.step(newPosition, velocity, remainingTime, seenGround, iterations == 0);
                }
                auto* ptrHolder = static_cast<PtrHolder*>(tracer.mHitObject->getUserPointer());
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
                if (seenGround && !isWalkableSlope(planeNormal) && planeNormal.z() != 0)
                {
                    planeNormal.z() = 0;
                    planeNormal.normalize();
                }

                if (actor.mKineticMovement && !isWalkableSlope(origPlaneNormal))
                {
                    // Clip only into the blocking wall. Never store attempted motion
                    // behind walls, and never turn a ceiling hit into horizontal braking.
                    osg::Vec3f horizontalNormal(planeNormal.x(), planeNormal.y(), 0.f);
                    if (horizontalNormal.normalize() > 0.001f
                        && actor.mLocomotionVelocity * horizontalNormal < 0.f)
                    {
                        auto* hitActor = isActor(tracer.mHitObject)
                            ? dynamic_cast<Actor*>(static_cast<PtrHolder*>(tracer.mHitObject->getUserPointer())) : nullptr;
                        const bool slideContact = actor.mBrutalSlideFrictionBlend > 0.f
                            && actor.mIsOnGround && !actor.mIsOnSlope
                            && !actor.mInert && !actor.mFlying && !underwater && actor.mStuckFrames == 0 && hitActor
                            && hitActor->canReceiveSlideKnockdown()
                            && actor.mSlideActorContactTime < PlayerKinetics::SlideActorContactDuration;
                        if (slideContact)
                        {
                            // A witnessed foot contact queues a living knockdown.
                            // Keep only the glide/exit's friction-decayed momentum until
                            // that short handoff completes; the sweep below still
                            // blocks actual travel against the standing hull.
                            touchedSlideActor = true;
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
                    auto dotA = lastSlideNormal * origPlaneNormal;
                    auto dotB = lastSlideNormalFallback * origPlaneNormal;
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

                        auto constraintVector = bestNormal ^ origPlaneNormal; // cross product
                        if (constraintVector.length2() > 0) // only if it's not zero length
                        {
                            constraintVector.normalize();
                            newVelocity = project(velocity, constraintVector);

                            // version of surface rejection for acute crevices/seams
                            auto averageNormal = bestNormal + origPlaneNormal;
                            averageNormal.normalize();
                            tracer.doTrace(actor.mCollisionObject, newPosition,
                                newPosition + averageNormal * (sCollisionMargin * 2.0), collisionWorld);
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
                    tracer.doTrace(actor.mCollisionObject, newPosition,
                        newPosition + planeNormal * (sCollisionMargin * 2.0), collisionWorld);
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
                if (newPosition.z() >= swimlevel && !actor.mFlying && !isWalkableSlope(planeNormal) && !usedSeamLogic)
                    newVelocity.z() = std::min(newVelocity.z(), velocity.z());

                numTimesSlid += 1;
                lastSlideNormalFallback = lastSlideNormal;
                lastSlideNormal = origPlaneNormal;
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
            osg::Vec3f from = newPosition;
            auto dropDistance = 2 * sGroundOffset + (actor.mIsOnGround ? sStepSizeDown : 0);
            osg::Vec3f to = newPosition - osg::Vec3f(0, 0, dropDistance);
            tracer.doTrace(actor.mCollisionObject, from, to, collisionWorld, actor.mIsOnGround);
            if (tracer.mFraction < 1.0f)
            {
                if (!isActor(tracer.mHitObject))
                {
                    isOnGround = true;
                    isOnSlope = !isWalkableSlope(tracer.mPlaneNormal);
                    if (!actor.mFlying)
                        actor.mStandingOn = tracer.mHitObject;

                    if (tracer.mHitObject->getBroadphaseHandle()->m_collisionFilterGroup == CollisionType_Water)
                        actor.mWalkingOnWater = true;
                    if (!actor.mFlying && !isOnSlope)
                    {
                        // Save this before the clearance trace overwrites the ground hit.
                        groundNormal = tracer.mPlaneNormal;
                        groundPoint = tracer.mHitPoint;
                        closeSlideSupport = tracer.mFraction * dropDistance <= 2.f * sGroundOffset;
                        continuousWalkableGround = actor.mIsOnGround && !actor.mIsOnSlope;
                        if (tracer.mFraction * dropDistance > sGroundOffset)
                            newPosition.z() = tracer.mEndPos.z() + sGroundOffset;
                        else
                        {
                            newPosition.z() = tracer.mEndPos.z();
                            tracer.doTrace(actor.mCollisionObject, newPosition,
                                newPosition + osg::Vec3f(0, 0, 2 * sGroundOffset), collisionWorld);
                            newPosition = (newPosition + tracer.mEndPos) / 2.0;
                        }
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

    void MovementSolver::move(ProjectileFrameData& projectile, float time, const btCollisionWorld* collisionWorld)
    {
        btVector3 btFrom = Misc::Convert::toBullet(projectile.mPosition);
        btVector3 btTo = Misc::Convert::toBullet(projectile.mPosition + projectile.mMovement * time);

        if (btFrom == btTo)
            return;

        assert(projectile.mProjectile != nullptr);

        ProjectileConvexCallback resultCallback(
            projectile.mCaster, projectile.mCollisionObject, btFrom, btTo, *projectile.mProjectile);
        // Include CollisionType_Dynamic so living knocked-down ragdolls (whose actor capsule mask is 0)
        // remain hittable by magic bolts and non-physical missiles; dead ragdolls are filtered in callback.
        int collisionMask = CollisionType_AnyPhysical | CollisionType_Dynamic;
        if (!projectile.mProjectile->collidesWithWater())
            collisionMask &= ~CollisionType_Water;
        resultCallback.m_collisionFilterMask = collisionMask;
        resultCallback.m_collisionFilterGroup = CollisionType_Projectile;

        const btQuaternion btrot = btQuaternion::getIdentity();

        const btCollisionShape* shape = projectile.mCollisionObject->getCollisionShape();
        assert(shape->isConvex());
        collisionWorld->convexSweepTest(static_cast<const btConvexShape*>(shape), btTransform(btrot, btFrom),
            btTransform(btrot, btTo), resultCallback);

        if (projectile.mShields)
        {
            const osg::Vec3f from = Misc::Convert::toOsg(btFrom);
            const osg::Vec3f to = Misc::Convert::toOsg(btTo);
            float closestFraction = resultCallback.m_closestHitFraction;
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
                projectile.mProjectile->hit(defender->mActor, Misc::Convert::toBullet(contact->mPoint),
                    Misc::Convert::toBullet(contact->mNormal), ProjectileHitType::Shield);
                projectile.mPosition = contact->mPoint;
                return;
            }
        }
        resultCallback.applyHit();
        projectile.mPosition = Misc::Convert::toOsg(resultCallback.hasHit() ? resultCallback.m_hitPointWorld : btTo);
    }

    btVector3 addMarginToDelta(btVector3 delta)
    {
        if (delta.length2() == 0.0)
            return delta;
        return delta + delta.normalized() * sCollisionMargin;
    }

    void MovementSolver::unstuck(ActorFrameData& actor, const btCollisionWorld* collisionWorld)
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
        const btTransform oldTransform = actor.mCollisionObject->getWorldTransform();
        btTransform newTransform = oldTransform;

        auto gatherContacts = [&](btVector3 newOffset) -> ContactCollectionCallback {
            goodPosition = refPosition + Misc::Convert::toOsg(addMarginToDelta(newOffset));
            newTransform.setOrigin(Misc::Convert::toBullet(goodPosition));
            actor.mCollisionObject->setWorldTransform(newTransform);

            ContactCollectionCallback callback(*actor.mCollisionObject, velocity);
            ContactTestWrapper::contactTest(
                const_cast<btCollisionWorld*>(collisionWorld), actor.mCollisionObject, callback);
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
            if (std::abs(positionDelta.x()) > contactCallback.mMaxX)
                positionDelta *= contactCallback.mMaxX / std::abs(positionDelta.x());
            if (std::abs(positionDelta.y()) > contactCallback.mMaxY)
                positionDelta *= contactCallback.mMaxY / std::abs(positionDelta.y());
            if (std::abs(positionDelta.z()) > contactCallback.mMaxZ)
                positionDelta *= contactCallback.mMaxZ / std::abs(positionDelta.z());

            // The center of a large flying creature can already be above
            // the ceiling in a low room. A smaller overlap there can mean
            // moving the whole actor outside the cell. Keep its reference
            // on the room side when trying each unstuck displacement.
            const auto improves = [&](const ContactCollectionCallback& candidate) {
                if (candidate.mDistance <= contactCallback.mDistance)
                    return false;
                if (!actor.mFlying || actor.mIsPlayer)
                    return true;
                const auto from = Misc::Convert::toBullet(actor.mPosition) + btVector3(0, 0, 1);
                const auto to = from + Misc::Convert::toBullet(goodPosition - refPosition);
                btCollisionWorld::ClosestRayResultCallback path(from, to);
                path.m_collisionFilterGroup = CollisionType_Actor;
                path.m_collisionFilterMask = CollisionType_World | CollisionType_HeightMap | CollisionType_Door;
                collisionWorld->rayTest(from, to, path);
                return !path.hasHit();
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
                auto contactCallback3 = gatherContacts({ 0.0, 0.0, std::abs(positionDelta.z()) });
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

        actor.mCollisionObject->setWorldTransform(oldTransform);
        actor.mPosition = tempPosition;
    }
}
