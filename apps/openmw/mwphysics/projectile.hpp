#ifndef OPENMW_MWPHYSICS_PROJECTILE_H
#define OPENMW_MWPHYSICS_PROJECTILE_H

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <osg/BoundingBox>

#include "ptrholder.hpp"

namespace JPH
{
    class BodyInterface;
}

namespace osg
{
    class Vec3f;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;
    class PhysicsSystem;

    enum class ProjectileHitType
    {
        World,
        Terrain,
        Water,
        Projectile,
        Shield,
    };

    ProjectileHitType getProjectileHitType(int collisionGroup);

    struct ProjectileWaterProfile
    {
        float mLaunchSpeedScale = 0.60f;
        float mLength = 32.f;
        float mBuoyancy = .75f;
        float mDropSpeed = 320.f;
    };

    struct UnderwaterAim
    {
        float mFlightTime;
        float mDrop;
    };

    struct ProjectileMediumStep
    {
        osg::Vec3f mVelocity;
        osg::Vec3f mSweepVelocity;
        bool mInWater = false;
        bool mTouchedWater = false;
        bool mShouldDrop = false;
    };

    ProjectileWaterProfile getProjectileWaterProfile(bool thrown);

    // The flight solver and AI share the same lock-free underwater buoyancy and
    // quadratic drag model, matching Jolt's ApplyBuoyancyImpulse for a slender
    // velocity-aligned projectile without off-world Jolt bodies or mutexes.
    class ProjectileMedium
    {
    public:
        explicit ProjectileMedium(const JPH::BodyInterface&) {}
        ProjectileMediumStep step(const osg::Vec3f& position, const osg::Vec3f& velocity,
            float duration, float gravity, std::optional<float> waterHeight, bool thrown) const;
        UnderwaterAim predict(const osg::Vec3f& start, const osg::Vec3f& aim, float speed,
            float gravity, float waterHeight, bool thrown) const;
    };

    float projectileKineticEnergyScale(float currentSpeed, float airLaunchSpeed, bool touchedWater);

    std::optional<osg::Vec3f> intersectWaterSurface(const osg::Vec3f& from, const osg::Vec3f& to, float waterHeight);

    struct ProjectileShield
    {
        struct Contact
        {
            float mFraction;
            osg::Vec3f mPoint;
            osg::Vec3f mNormal;
        };

        ESM::RefNum mActor;
        const JPH::Body* mCollider;
        osg::Vec3f mForward;
        osg::BoundingBox mBounds;
        std::vector<std::array<osg::Vec3f, 3>> mTriangles;

        std::optional<Contact> intersect(const osg::Vec3f& from, const osg::Vec3f& to, float limit) const;
    };

    class Projectile final : public PtrHolder
    {
    public:
        Projectile(const MWWorld::Ptr& caster, const osg::Vec3f& position, float radius, bool magic,
            PhysicsTaskScheduler* scheduler, PhysicsSystem* physicssystem);
        ~Projectile() override;

        void updateCollisionObjectPosition();

        bool isActive() const { return mActive.load(std::memory_order_acquire); }
        bool isMagic() const { return mMagic; }
        bool collidesWithWater() const { return mCollideWithWater; }

        MWWorld::Ptr getTarget() const;

        MWWorld::Ptr getCaster() const;
        void setCaster(const MWWorld::Ptr& caster);
        JPH::BodyID getCasterBodyId() const;

        ProjectileHitType getHitType() const { return mHitType; }

        void hit(const JPH::Body* target, osg::Vec3f pos, osg::Vec3f normal, ProjectileHitType type);
        void hit(ESM::RefNum target, osg::Vec3f pos, osg::Vec3f normal, ProjectileHitType type);
        void addIgnoredActor(const MWWorld::Ptr& actor);
        void resumeAfterMiss(const osg::Vec3f& position);

        void setValidTargets(const std::vector<MWWorld::Ptr>& targets);
        bool isValidTarget(JPH::BodyID targetId) const;
        bool isValidTarget(const JPH::Body* target) const;
        bool isValidTargetPtr(const MWWorld::Ptr& target) const;

        osg::Vec3f getHitPosition() const { return mHitPosition; }
        osg::Vec3f getHitNormal() const { return mHitNormal; }

    private:
        const bool mMagic;
        const bool mCollideWithWater;
        std::atomic<bool> mActive;
        MWWorld::Ptr mCaster;
        JPH::BodyID mCasterColObj;
        ESM::RefNum mHitTarget;
        ProjectileHitType mHitType = ProjectileHitType::World;
        osg::Vec3f mHitPosition;
        osg::Vec3f mHitNormal;

        std::vector<JPH::BodyID> mValidTargets;
        std::vector<ESM::RefNum> mValidTargetRefs;
        std::vector<JPH::BodyID> mIgnoredActors;
        std::vector<ESM::RefNum> mIgnoredActorRefs;

        mutable std::mutex mMutex;

        PhysicsSystem* mPhysics;
        PhysicsTaskScheduler* mTaskScheduler;

        Projectile(const Projectile&);
        Projectile& operator=(const Projectile&);
    };

}

#endif
