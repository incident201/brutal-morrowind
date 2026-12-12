#include <algorithm>
#include <cmath>
#include <memory>

#include <BulletCollision/CollisionShapes/btSphereShape.h>

#include <components/misc/convert.hpp>

#include "../mwbase/environment.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwrender/npcguardik.hpp"
#include "../mwworld/worldmodel.hpp"

#include "actor.hpp"
#include "collisiontype.hpp"
#include "mtphysics.hpp"
#include "object.hpp"
#include "projectile.hpp"

namespace MWPhysics
{
    ProjectileHitType getProjectileHitType(int collisionGroup)
    {
        if (collisionGroup == CollisionType_Water)
            return ProjectileHitType::Water;
        if (collisionGroup == CollisionType_HeightMap)
            return ProjectileHitType::Terrain;
        if (collisionGroup == CollisionType_Projectile)
            return ProjectileHitType::Projectile;
        return ProjectileHitType::World;
    }

    ProjectileWaterProfile getProjectileWaterProfile(bool thrown)
    {
        if (thrown)
            return { 0.60f, 0.0081f, 0.60f, 320.f };
        return { 0.60f, 0.0060f, 0.25f, 320.f };
    }

    UnderwaterAim predictUnderwaterAim(float distance, float launchSpeed, float airGravity, bool thrown)
    {
        const auto profile = getProjectileWaterProfile(thrown);
        if (launchSpeed <= profile.mDropSpeed || distance <= 0.f)
            return {};
        // Invert the same straight-line quadratic drag integral as the
        // simulation. Stop prediction when the missile becomes a loose prop.
        const float k = profile.mQuadraticDrag;
        const float kd = std::min(k * distance, std::log(launchSpeed / profile.mDropSpeed));
        const float kv = k * launchSpeed;
        // First-order gravity deflection, including drag on vertical speed.
        const float drop = airGravity * profile.mGravityScale * (std::expm1(2 * kd) - 2 * kd) / (4 * kv * kv);
        return { std::expm1(kd) / kv, drop };
    }

    ProjectileMediumStep stepProjectileInMedium(const osg::Vec3f& position, const osg::Vec3f& velocity,
        float duration, float airGravity, std::optional<float> waterHeight, bool thrown)
    {
        const ProjectileWaterProfile profile = getProjectileWaterProfile(thrown);
        if (duration <= 0.f)
        {
            const bool inWater = waterHeight && position.z() < *waterHeight;
            return { velocity, velocity, inWater, inWater,
                inWater && velocity.length2() <= profile.mDropSpeed * profile.mDropSpeed };
        }

        struct SegmentResult
        {
            osg::Vec3f mEndPos;
            osg::Vec3f mEndVel;
        };

        const auto integrateSegment = [&](const osg::Vec3f& pos, const osg::Vec3f& vel, float dt,
                                          bool inWater) -> SegmentResult {
            if (dt <= 0.f)
                return { pos, vel };
            if (!inWater)
            {
                const osg::Vec3f endVel = vel - osg::Vec3f(0.f, 0.f, airGravity * dt);
                return { pos + endVel * dt, endVel };
            }
            const float speed = vel.length();
            const float u = profile.mQuadraticDrag * speed * dt;
            const float endScale = 1.f / (1.f + u);
            const float avgScale = u > 1e-4f ? std::log1p(u) / u : (1.f - 0.5f * u + (u * u) / 3.f);
            const float waterGravity = airGravity * profile.mGravityScale;
            const osg::Vec3f endVel = vel * endScale - osg::Vec3f(0.f, 0.f, waterGravity * dt);
            const osg::Vec3f avgVel = vel * avgScale - osg::Vec3f(0.f, 0.f, 0.5f * waterGravity * dt);
            return { pos + avgVel * dt, endVel };
        };

        if (!waterHeight)
        {
            const SegmentResult air = integrateSegment(position, velocity, duration, false);
            return { air.mEndVel, air.mEndVel, false, false, false };
        }

        const float wh = *waterHeight;
        const bool startInWater = position.z() < wh;
        const SegmentResult probe = integrateSegment(position, velocity, duration, startInWater);
        const bool endInWater = probe.mEndPos.z() < wh;

        SegmentResult finalResult = probe;
        bool touchedWater = startInWater || endInWater;
        if (startInWater != endInWater)
        {
            const float dz = probe.mEndPos.z() - position.z();
            const float fraction = std::abs(dz) > 1e-6f ? std::clamp((wh - position.z()) / dz, 0.f, 1.f) : 0.f;
            const float dt1 = duration * fraction;
            const float dt2 = duration - dt1;
            const SegmentResult mid = integrateSegment(position, velocity, dt1, startInWater);
            finalResult = integrateSegment(mid.mEndPos, mid.mEndVel, dt2, !startInWater);
            touchedWater = true;
        }

        const osg::Vec3f sweepVel = (finalResult.mEndPos - position) / duration;
        const bool finalInWater = finalResult.mEndPos.z() < wh;
        const bool shouldDrop
            = finalInWater && finalResult.mEndVel.length2() <= profile.mDropSpeed * profile.mDropSpeed;
        return { finalResult.mEndVel, sweepVel, finalInWater, touchedWater, shouldDrop };
    }

    float projectileKineticEnergyScale(float currentSpeed, float airLaunchSpeed, bool touchedWater)
    {
        if (!touchedWater || airLaunchSpeed <= 1e-3f)
            return 1.f;
        const float ratio = std::max(0.f, currentSpeed) / airLaunchSpeed;
        return std::clamp(ratio * ratio, 0.f, 1.f);
    }

    std::optional<osg::Vec3f> intersectWaterSurface(const osg::Vec3f& from, const osg::Vec3f& to, float waterHeight)
    {
        const float d0 = from.z() - waterHeight;
        const float d1 = to.z() - waterHeight;
        if ((d0 >= 0.f && d1 >= 0.f) || (d0 < 0.f && d1 < 0.f))
            return std::nullopt;
        const float dz = to.z() - from.z();
        if (std::abs(dz) <= 1e-6f)
            return std::nullopt;
        const float t = std::clamp((waterHeight - from.z()) / dz, 0.f, 1.f);
        osg::Vec3f point = from + (to - from) * t;
        point.z() = waterHeight;
        return point;
    }

    std::optional<ProjectileShield::Contact> ProjectileShield::intersect(
        const osg::Vec3f& from, const osg::Vec3f& to, float limit) const
    {
        const osg::Vec3f travel = to - from;
        const float horizontalLength = std::hypot(travel.x(), travel.y());
        constexpr float minimumFrontalDot = 0.34202014f; // cos(70 degrees)
        if (horizontalLength < 1e-3f || -(travel * mForward) < minimumFrontalDot * horizontalLength)
            return {};

        // Reject rays outside the world-space bounds before testing the shield triangles.
        float start = 0.f;
        float end = limit;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            if (std::abs(travel[axis]) < 1e-6f)
            {
                if (from[axis] < mBounds._min[axis] || from[axis] > mBounds._max[axis])
                    return {};
                continue;
            }
            const float t0 = (mBounds._min[axis] - from[axis]) / travel[axis];
            const float t1 = (mBounds._max[axis] - from[axis]) / travel[axis];
            const auto [near, far] = std::minmax(t0, t1);
            start = std::max(start, near);
            end = std::min(end, far);
            if (start > end)
                return {};
        }

        std::optional<Contact> closest;
        for (const auto& triangle : mTriangles)
        {
            const auto fraction = MWRender::NpcGuardIk::segmentTriangleHit(from, to, triangle);
            if (!fraction || *fraction > limit)
                continue;
            osg::Vec3f normal = (triangle[1] - triangle[0]) ^ (triangle[2] - triangle[0]);
            normal.normalize();
            if (normal * travel > 0.f)
                normal = -normal;
            closest = Contact{ *fraction, from + travel * *fraction, normal };
            limit = *fraction;
        }
        return closest;
    }

    Projectile::Projectile(const MWWorld::Ptr& caster, const osg::Vec3f& position, float radius, bool magic,
        PhysicsTaskScheduler* scheduler, PhysicsSystem* physicssystem)
        : PtrHolder(MWWorld::Ptr(), position)
        , mMagic(magic)
        , mCollideWithWater(magic || !MWMechanics::physicalProjectiles())
        , mActive(true)
        , mPhysics(physicssystem)
        , mTaskScheduler(scheduler)
    {
        mShape = std::make_unique<btSphereShape>(radius);
        mConvexShape = static_cast<btConvexShape*>(mShape.get());

        mCollisionObject = std::make_unique<btCollisionObject>();
        mCollisionObject->setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
        mCollisionObject->setActivationState(DISABLE_DEACTIVATION);
        mCollisionObject->setCollisionShape(mShape.get());
        mCollisionObject->setUserPointer(this);

        mPosition = position;
        mPreviousPosition = position;
        mSimulationPosition = position;
        setCaster(caster);

        int collisionMask = CollisionType_World | CollisionType_HeightMap | CollisionType_Actor
            | CollisionType_Door | CollisionType_Projectile;
        if (mCollideWithWater)
            collisionMask |= CollisionType_Water;
        mTaskScheduler->addCollisionObject(mCollisionObject.get(), CollisionType_Projectile, collisionMask);

        updateCollisionObjectPosition();
    }

    Projectile::~Projectile()
    {
        if (!mActive)
            mPhysics->reportCollision(mHitPosition, mHitNormal);
        mTaskScheduler->removeCollisionObject(mCollisionObject.get());
    }

    void Projectile::updateCollisionObjectPosition()
    {
        std::scoped_lock lock(mMutex);
        auto& trans = mCollisionObject->getWorldTransform();
        trans.setOrigin(Misc::Convert::toBullet(mPosition));
        mCollisionObject->setWorldTransform(trans);
    }

    void Projectile::hit(const btCollisionObject* target, btVector3 pos, btVector3 normal, ProjectileHitType type)
    {
        // Earlier impacts in this batch can replace the collider or remove its owner.
        const auto* holder = static_cast<const PtrHolder*>(target->getUserPointer());
        const auto ptr = holder ? holder->getPtr() : MWWorld::Ptr();
        hit(ptr.isEmpty() ? ESM::RefNum{} : ptr.getCellRef().getRefNum(), pos, normal, type);
    }

    void Projectile::hit(ESM::RefNum target, btVector3 pos, btVector3 normal, ProjectileHitType type)
    {
        std::scoped_lock lock(mMutex);
        if (!mActive.load(std::memory_order_relaxed))
            return;
        mHitTarget = target;
        mHitPosition = pos;
        mHitNormal = normal;
        mHitType = type;
        mActive.store(false, std::memory_order_release);
    }

    MWWorld::Ptr Projectile::getTarget() const
    {
        assert(!isActive());
        if (!mHitTarget.isSet())
            return {};
        const auto ptr = MWBase::Environment::get().getWorldModel()->getPtr(mHitTarget);
        return ptr.isInCell() && !ptr.mRef->isDeleted() && ptr.getRefData().isEnabled() ? ptr : MWWorld::Ptr();
    }

    MWWorld::Ptr Projectile::getCaster() const
    {
        return mCaster;
    }

    void Projectile::setCaster(const MWWorld::Ptr& caster)
    {
        mCaster = caster;
        mCasterColObj = [this, &caster]() -> const btCollisionObject* {
            const Actor* actor = mPhysics->getActor(caster);
            if (actor)
                return actor->getCollisionObject();
            const Object* object = mPhysics->getObject(caster);
            if (object)
                return object->getCollisionObject();
            return nullptr;
        }();
    }

    void Projectile::setValidTargets(const std::vector<MWWorld::Ptr>& targets)
    {
        std::scoped_lock lock(mMutex);
        mValidTargets.clear();
        mValidTargetRefs.clear();
        for (const auto& ptr : targets)
        {
            const auto* physicActor = mPhysics->getActor(ptr);
            if (physicActor)
                mValidTargets.push_back(physicActor->getCollisionObject());
            if (!ptr.isEmpty())
                mValidTargetRefs.push_back(ptr.getCellRef().getRefNum());
        }
    }

    bool Projectile::isValidTarget(const btCollisionObject* target) const
    {
        assert(target);
        std::scoped_lock lock(mMutex);
        if (mCasterColObj == target)
            return false;

        if (mValidTargets.empty())
            return true;

        return std::any_of(mValidTargets.begin(), mValidTargets.end(),
            [target](const btCollisionObject* actor) { return target == actor; });
    }

    bool Projectile::isValidTargetPtr(const MWWorld::Ptr& target) const
    {
        std::scoped_lock lock(mMutex);
        if (target.isEmpty() || target == mCaster)
            return false;

        if (mValidTargetRefs.empty())
            return true;

        const ESM::RefNum refNum = target.getCellRef().getRefNum();
        return std::any_of(
            mValidTargetRefs.begin(), mValidTargetRefs.end(), [refNum](ESM::RefNum ref) { return ref == refNum; });
    }

}
