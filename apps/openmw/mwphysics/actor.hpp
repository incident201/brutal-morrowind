#ifndef OPENMW_MWPHYSICS_ACTOR_H
#define OPENMW_MWPHYSICS_ACTOR_H

#include <array>
#include <memory>
#include <mutex>
#include <utility>

#include "ptrholder.hpp"

#include <components/detournavigator/collisionshapetype.hpp>

#include <osg/Quat>
#include <osg/Vec3f>

namespace JPH
{
    class AABox;
    class BodyInterface;
    class PhysicsSystem;
}

namespace Resource
{
    struct PhysicsShape;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;

    void wakeActorOverheadSupport(JPH::BodyInterface& bodies, const JPH::AABox& oldBounds);

    class Actor final : public PtrHolder
    {
    public:
        Actor(const MWWorld::Ptr& ptr, const Resource::PhysicsShape& shape, PhysicsTaskScheduler* scheduler,
            bool canWaterWalk, DetourNavigator::CollisionShapeType collisionShapeType);
        ~Actor() override;
        static constexpr unsigned LeftHandFragment = 64u;
        static constexpr unsigned RightHandFragment = 128u;
        static constexpr bool isDetachedHandFragment(unsigned fragment)
        {
            return fragment == LeftHandFragment || fragment == RightHandFragment;
        }
        static constexpr unsigned detachedHandSide(unsigned fragment)
        {
            return fragment == RightHandFragment ? 1u : 0u;
        }

        void updateSeveredHands();
        void syncSeveredHands();
        void syncSeveredHand(unsigned side);
        bool hasDetachedHands() const { return mHands[0] || mHands[1]; }
        JPH::Body* getDetachedHandBody(unsigned fragment) const;
        JPH::Body* getDetachedHandBodyBySide(unsigned side) const { return side < mHands.size() ? mHands[side] : nullptr; }
        unsigned detachedHandFragment(const JPH::Body* body) const;
        bool hasResidentHandFragment(unsigned fragment) const;

        Actor(const Actor&) = delete;

        Actor& operator=(const Actor&) = delete;

        /**
         * Sets the collisionMode for this actor. If disabled, the actor can fly and clip geometry.
         */
        void enableCollisionMode(bool collision);

        bool getCollisionMode() const { return mInternalCollisionMode; }

        int getCollisionMask() const;

        /**
         * Enables or disables the *external* collision body. If disabled, other actors will not collide with this
         * actor.
         */
        void enableCollisionBody(bool collision);

        void updateScale();
        void setRotation(osg::Quat quat);

        // Main-thread prepare only, after joining the previous physics batch.
        // Returns true if standing clearance keeps the player hull shortened.
        bool updateSlideCollision(bool low, JPH::PhysicsSystem* world);

        /**
         * Return true if the collision shape looks the same no matter how its Z rotated.
         */
        bool isRotationallyInvariant() const;

        /**
         * Used by the physics simulation to store the simulation result. Used in conjunction with mWorldPosition
         * to account for e.g. scripted movements
         * Returns false when a scripted relocation discards this simulation snapshot.
         */
        bool setSimulationPosition(const osg::Vec3f& position);

        void updateCollisionObjectPosition(float kinematicDt = 0.f);
        void snapKinematicPosition();

        /**
         * Returns the half extents of the collision body (scaled according to collision scale)
         */
        osg::Vec3f getHalfExtents() const;

        /**
         * Returns the half extents of the collision body (not scaled)
         */
        osg::Vec3f getOriginalHalfExtents() const;

        /**
         * Returns the position of the collision body
         * @note The collision shape's origin is in its center, so the position returned can be described as center of
         * the actor collision box in world space.
         */
        osg::Vec3f getCollisionObjectPosition() const;

        /**
         * Store the current position into mPreviousPosition, then move to this position.
         * Returns true if the new position is different.
         */
        bool setPosition(const osg::Vec3f& position);

        // force set actor position to be as in Ptr::RefData
        void updatePosition();

        // register a position offset that will be applied during simulation.
        void adjustPosition(const osg::Vec3f& offset);

        // apply position offset. Can't be called during simulation
        osg::Vec3f applyOffsetChange();

        /**
         * Returns the half extents of the collision body (scaled according to rendering scale)
         * @note The reason we need this extra method is because of an inconsistency in MW - NPC race scales aren't
         * applied to the collision shape, most likely to make environment collision testing easier. However in some
         * cases (swimming level) we want the actual scale.
         */
        osg::Vec3f getRenderingHalfExtents() const;

        /**
         * Sets the current amount of inertial force (incl. gravity) affecting this physic actor
         */
        void setInertialForce(const osg::Vec3f& force);

        // Main-thread state. Workers only use the ActorFrameData snapshot. Pending
        // changes are consumed after previous simulation results have been synced.
        void addExternalVelocity(const osg::Vec3f& delta);
        void rejectOpposingLocomotion(const osg::Vec3f& pushDir);
        void clearExternalVelocity();
        osg::Vec3f consumeExternalVelocity(bool& clear);
        osg::Vec3f consumeRejectLocomotionDir();
        const osg::Vec3f& getPushbackResistDir() const { return mPushbackResistDir; }
        float getPushbackResistTime() const { return mPushbackResistTime; }
        void setPushbackResist(const osg::Vec3f& dir, float time)
        {
            mPushbackResistDir = dir;
            mPushbackResistTime = time;
        }
        bool isExternalVelocityResetPending() const { return mClearExternalVelocity; }
        const osg::Vec3f& getExternalVelocity() const { return mExternalVelocity; }
        const osg::Vec3f& getSimulationVelocity() const { return mSimulationVelocity; }
        void setSimulationVelocity(const osg::Vec3f& value) { mSimulationVelocity=value; }
        const osg::Vec3f& getLocomotionVelocity() const { return mLocomotionVelocity; }
        void setLocomotionVelocity(const osg::Vec3f& value) { mLocomotionVelocity = value; }
        // Main-thread metadata, written only after joining the previous batch.
        // Workers may inspect another actor's eligibility, never its mutable state.
        bool canReceiveSlideKnockdown() const { return mCanReceiveSlideKnockdown; }
        void setCanReceiveSlideKnockdown(bool value) { mCanReceiveSlideKnockdown = value; }
        float getPeacefulPassRadius() const { return mPeacefulPassRadius; }
        void setPeacefulPassRadius(float value) { mPeacefulPassRadius = value; }
        float getSlideActorContactTime() const { return mSlideActorContactTime; }
        void setSlideActorContactTime(float value) { mSlideActorContactTime = value; }
        // Main thread, after Sync, only when a physics step will publish results.
        bool updateSlidingState(bool sliding)
        {
            const bool started = sliding && !mWasSliding;
            mWasSliding = sliding;
            if (started || !sliding)
                mSlideActorContactTime = 0.f;
            return started;
        }
        void setExternalVelocity(const osg::Vec3f& value) { mExternalVelocity = value; }

        /**
         * Gets the current amount of inertial force (incl. gravity) affecting this physic actor
         */
        const osg::Vec3f& getInertialForce() const { return mForce; }

        void setOnGround(bool grounded);

        bool getOnGround() const { return mOnGround; }

        void setOnSlope(bool slope);

        bool getOnSlope() const { return mOnSlope; }

        /// Sets whether this actor should be able to collide with the water surface
        void setCanWaterWalk(bool waterWalk);

        /// Sets whether this actor has been walking on the water surface in the last frame
        void setWalkingOnWater(bool walkingOnWater);
        bool isWalkingOnWater() const;

        MWWorld::Ptr getStandingOnPtr() const;
        void setStandingOnPtr(const MWWorld::Ptr& ptr);

        unsigned int getStuckFrames() const { return mStuckFrames; }
        void setStuckFrames(unsigned int frames) { mStuckFrames = frames; }

        const osg::Vec3f& getLastStuckPosition() const { return mLastStuckPosition; }
        void setLastStuckPosition(osg::Vec3f position) { mLastStuckPosition = position; }

        bool canMoveToWaterSurface(float waterlevel, const JPH::PhysicsSystem* world) const;

        bool isActive() const { return mActive; }
        bool isRagdoll() const { return mRagdoll; }
        void setRagdoll(bool value);

        bool isLeapGravityActive() const { return mLeapGravityActive; }
        void setLeapGravityActive(bool value) { mLeapGravityActive = value; }

        void setActive(bool value)
        {
            mActive = value;
            if (!value)
                clearExternalVelocity();
        }

        DetourNavigator::CollisionShapeType getCollisionShapeType() const { return mCollisionShapeType; }

    private:
        MWWorld::Ptr mStandingOnPtr;
        void updateCollisionMask();

        /// Returns the mesh translation, scaled and rotated as necessary
        osg::Vec3f getScaledMeshTranslation() const;
        osg::Vec3f applyOffsetChangeUnsafe();

        bool mCanWaterWalk;
        bool mWalkingOnWater;

        bool mRotationallyInvariant;

        DetourNavigator::CollisionShapeType mCollisionShapeType;

        JPH::ShapeRefC mStandingShape;
        JPH::ShapeRefC mSlideShape;

        osg::Vec3f mMeshTranslation;
        osg::Vec3f mOriginalHalfExtents;
        osg::Vec3f mHalfExtents;
        osg::Vec3f mRenderingHalfExtents;
        osg::Quat mRotation;

        osg::Vec3f mScale;
        bool mSlideCollisionLow = false;
        bool mWasSliding = false;
        bool mCanReceiveSlideKnockdown = false;
        bool mLeapGravityActive = false;
        float mPeacefulPassRadius = 0.f;
        float mSlideActorContactTime = 0.f;
        osg::Vec3f mPositionOffset;
        bool mSkipSimulation = true;
        mutable std::mutex mPositionMutex;

        unsigned int mStuckFrames;
        osg::Vec3f mLastStuckPosition;

        osg::Vec3f mForce;
        osg::Vec3f mExternalVelocity{ 0.f, 0.f, 0.f };
        osg::Vec3f mLocomotionVelocity{ 0.f, 0.f, 0.f };
        osg::Vec3f mPendingExternalVelocity{ 0.f, 0.f, 0.f };
        osg::Vec3f mPendingRejectLocomotionDir{ 0.f, 0.f, 0.f };
        osg::Vec3f mPushbackResistDir{ 0.f, 0.f, 0.f };
        float mPushbackResistTime = 0.f;
        bool mClearExternalVelocity = false;
        bool mOnGround;
        bool mOnSlope;
        bool mInternalCollisionMode;
        bool mExternalCollisionMode;
        osg::Vec3f mSimulationVelocity;
        bool mRagdoll = false;
        bool mActive;

        PhysicsTaskScheduler* mTaskScheduler;
        std::array<JPH::Body*, 2> mHands{};

        inline void updateScaleUnsafe();

        inline void updateCollisionObjectPositionUnsafe(float kinematicDt = 0.f);
    };

}

#endif
