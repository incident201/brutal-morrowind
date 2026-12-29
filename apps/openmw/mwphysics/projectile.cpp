#include <algorithm>
#include <cmath>
#include <memory>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>

#include <components/misc/convert.hpp>

#include "../mwbase/environment.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwrender/npcguardik.hpp"
#include "../mwworld/worldmodel.hpp"

#include "actor.hpp"
#include "joltlayers.hpp"
#include "mtphysics.hpp"
#include "object.hpp"
#include "projectile.hpp"

namespace MWPhysics
{
    ProjectileHitType getProjectileHitType(int collisionGroup)
    {
        if (collisionGroup == Layers::WATER)
            return ProjectileHitType::Water;
        if (collisionGroup == Layers::HEIGHTMAP)
            return ProjectileHitType::Terrain;
        if (collisionGroup == Layers::PROJECTILE)
            return ProjectileHitType::Projectile;
        return ProjectileHitType::World;
    }

    ProjectileWaterProfile getProjectileWaterProfile(bool thrown)
    {
        // Shorter, denser thrown missiles shed speed faster than arrows.
        return thrown ? ProjectileWaterProfile{ .60f, 12.f, .4f, 320.f } : ProjectileWaterProfile{};
    }

    UnderwaterAim ProjectileMedium::predict(const osg::Vec3f& start, const osg::Vec3f& aim, float speed,
        float gravity, float waterHeight, bool thrown) const
    {
        auto forward = aim;
        const float distance = forward.normalize();
        if (speed <= 0.f || distance <= 0.f
            || (start.z() < waterHeight && speed <= getProjectileWaterProfile(thrown).mDropSpeed))
            return {};
        // Predict actual air/water transitions and stop leading the target
        // once the missile is no longer in flight. Work in a local space to
        // keep substeps accurate in distant exterior cells.
        osg::Vec3f pos;
        osg::Vec3f velocity = forward * speed;
        const float plane = waterHeight - start.z();
        osg::Vec3f projection(forward.x(), forward.y(), 0.f);
        // Lead to the target's horizontal range, even when gravity bends
        // the trajectory away from the initial aim line.
        const bool nearVertical = projection.length2() < 1e-4f;
        projection = nearVertical ? forward : projection / projection.length2();
        constexpr float dt = 1.f / 120.f;
        float time = 0.f;
        for (unsigned i = 0; i < 240; ++i)
        {
            const auto flight = step(pos, velocity, dt, gravity, plane, thrown);
            const auto displacement = flight.mSweepVelocity * dt;
            const float travel = displacement * projection;
            if (travel <= 0.f)
                break;
            const float fraction = std::clamp((distance - pos * projection) / travel, 0.f, 1.f);
            pos += displacement * fraction;
            time += dt * fraction;
            if (fraction < 1.f || flight.mShouldDrop)
                break;
            velocity = flight.mVelocity;
        }
        return { time, nearVertical ? 0.f : forward.z() * (pos * projection) - pos.z() };
    }

    ProjectileMediumStep ProjectileMedium::step(const osg::Vec3f& position, const osg::Vec3f& velocity,
        float duration, float gravity, std::optional<float> waterHeight, bool thrown) const
    {
        const auto profile = getProjectileWaterProfile(thrown);
        const bool startWet = waterHeight && position.z() < *waterHeight;
        if (duration <= 0.f)
            return { velocity, velocity, startWet, startWet,
                startWet && velocity.length2() <= profile.mDropSpeed * profile.mDropSpeed };

        const auto acceleration = osg::Vec3f(0, 0, -gravity);
        const auto airEnd = velocity + acceleration * duration;
        if (!waterHeight || (!startWet && position.z() + airEnd.z() * duration >= *waterHeight))
            return { airEnd, airEnd };

        // Split at the surface. Keep displacements local so subtracting large
        // world coordinates cannot quantise the sweep or affect hit detection.
        osg::Vec3f displacement;
        osg::Vec3f speed = velocity;
        float remaining = duration;
        const float plane = *waterHeight - position.z();
        if (!startWet)
        {
            const float avgVz = 0.5f * (velocity.z() + airEnd.z());
            const float dryTime = plane >= 0.f ? 0.f
                : (avgVz < -1e-6f ? std::clamp(plane / avgVz, 0.f, duration) : duration);
            const osg::Vec3f dryEndSpeed = speed + acceleration * dryTime;
            displacement = (speed + dryEndSpeed) * (0.5f * dryTime);
            displacement.z() = plane;
            speed = dryEndSpeed;
            remaining -= dryTime;
        }

        // Exact closed-form equivalent of Jolt's Body::ApplyBuoyancyImpulse for a
        // fully submerged velocity-aligned 1xLx1 box with linearDrag=0.5, angularDrag=0:
        //   fluidDensity * invMass = buoyancy / length, facingArea = 1.0
        //   dragDeltaV = -clamp(0.25 * (buoyancy / length) * |v| * dt, 0, 1) * v
        //   netGravityDeltaV = (0, 0, (buoyancy - 1) * gravity * dt)
        const float dragCoeff = 0.25f * (profile.mBuoyancy / std::max(1e-4f, profile.mLength));
        const float netAccelZ = (profile.mBuoyancy - 1.f) * gravity;
        const auto impulse = [&](const osg::Vec3f& v, float dt) {
            const float speedSq = v.length2();
            osg::Vec3f delta(0.f, 0.f, netAccelZ * dt);
            if (speedSq > 1e-12f)
                delta -= v * std::min(1.f, dragCoeff * std::sqrt(speedSq) * dt);
            return delta;
        };
        const auto advance = [&](const osg::Vec3f& v, float dt) {
            // Evaluate the fluid impulse at the midpoint. The AI and the
            // flying projectile may run at different frame rates.
            return v + impulse(v + impulse(v, dt * .5f), dt);
        };
        // Short substeps keep a high entry speed from collapsing to zero in
        // one long frame. Interpolate the last step if it crosses back to air.
        const int steps = std::clamp(static_cast<int>(std::ceil(remaining * 480.f)), 1, 256);
        const float dt = remaining / steps;
        for (int i = 0; i < steps; ++i)
        {
            const auto next = advance(speed, dt);
            const auto delta = (speed + next) * (.5f * dt);
            if (delta.z() > 0.f && displacement.z() + delta.z() >= plane)
            {
                const float f = std::clamp((plane - displacement.z()) / delta.z(), 0.f, 1.f);
                displacement += delta * f;
                const float dryTime = dt * (steps - i - f);
                speed = advance(speed, dt * f) + acceleration * dryTime;
                displacement += speed * dryTime;
                break;
            }
            displacement += delta;
            speed = next;
        }
        const bool wet = displacement.z() < plane;
        return { speed, displacement / duration, wet, true,
            wet && speed.length2() <= profile.mDropSpeed * profile.mDropSpeed };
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
        // Trajectories are integrated by ProjectileManager (including water drag).
        // Keep a query body for crossing actors and other missiles. The swept cast
        // below is the only integration of this path in the collision world.
        const float safeRadius = (std::isfinite(radius) && radius > 0.01f) ? radius : 0.01f;
        JPH::BodyCreationSettings settings(new JPH::SphereShape(safeRadius),
            Misc::Convert::toJolt<JPH::RVec3>(position), JPH::Quat::sIdentity(),
            JPH::EMotionType::Kinematic, ObjectLayers::PROJECTILE);
        settings.mUserData = reinterpret_cast<std::uintptr_t>(static_cast<PtrHolder*>(this));
        setCaster(caster);
        mPhysicsBody = mTaskScheduler->createPhysicsBody(settings);
        mTaskScheduler->addCollisionObject(mPhysicsBody);
    }

    Projectile::~Projectile()
    {
        if (!mActive)
            mPhysics->reportCollision(mHitPosition, mHitNormal);
        mTaskScheduler->destroyCollisionObject(mPhysicsBody);
    }

    void Projectile::updateCollisionObjectPosition()
    {
        mTaskScheduler->bodies().SetPosition(getPhysicsBody(),
            Misc::Convert::toJolt<JPH::RVec3>(mPosition), JPH::EActivation::DontActivate);
    }

    void Projectile::hit(const JPH::Body* target, osg::Vec3f pos, osg::Vec3f normal, ProjectileHitType type)
    {
        // Earlier impacts in this batch can replace the collider or remove its owner.
        const auto* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(target->GetUserData());
        const auto ptr = holder ? holder->getPtr() : MWWorld::Ptr();
        hit(ptr.isEmpty() ? ESM::RefNum{} : ptr.getCellRef().getRefNum(), pos, normal, type);
    }

    void Projectile::hit(ESM::RefNum target, osg::Vec3f pos, osg::Vec3f normal, ProjectileHitType type)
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

    void Projectile::addIgnoredActor(const MWWorld::Ptr& actor)
    {
        if (actor.isEmpty())
            return;
        std::scoped_lock lock(mMutex);
        const ESM::RefNum refNum = actor.getCellRef().getRefNum();
        if (std::find(mIgnoredActorRefs.begin(), mIgnoredActorRefs.end(), refNum) == mIgnoredActorRefs.end())
            mIgnoredActorRefs.push_back(refNum);
        if (const auto* physicActor = mPhysics->getActor(actor))
            if (const auto* body = physicActor->getCollisionObject())
            {
                const JPH::BodyID id = body->GetID();
                if (std::find(mIgnoredActors.begin(), mIgnoredActors.end(), id) == mIgnoredActors.end())
                    mIgnoredActors.push_back(id);
            }
    }

    void Projectile::resumeAfterMiss(const osg::Vec3f& position)
    {
        {
            std::scoped_lock lock(mMutex);
            mHitTarget = ESM::RefNum{};
            mHitType = ProjectileHitType::World;
            mHitPosition = position;
            mPosition = position;
            mSimulationPosition = position;
            mPreviousPosition = position;
            mActive.store(true, std::memory_order_release);
        }
        updateCollisionObjectPosition();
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
        std::scoped_lock lock(mMutex);
        return mCaster;
    }

    JPH::BodyID Projectile::getCasterBodyId() const
    {
        std::scoped_lock lock(mMutex);
        return mCasterColObj;
    }

    void Projectile::setCaster(const MWWorld::Ptr& caster)
    {
        std::scoped_lock lock(mMutex);
        mCaster = caster;
        mCasterColObj = [this, &caster]() -> JPH::BodyID {
            const Actor* actor = mPhysics->getActor(caster);
            if (actor)
                return actor->getCollisionObject() ? actor->getCollisionObject()->GetID() : JPH::BodyID();
            const Object* object = mPhysics->getObject(caster);
            if (object)
                return object->getCollisionObject() ? object->getCollisionObject()->GetID() : JPH::BodyID();
            return JPH::BodyID();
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
            if (physicActor && physicActor->getCollisionObject())
                mValidTargets.push_back(physicActor->getCollisionObject()->GetID());
            if (!ptr.isEmpty())
                mValidTargetRefs.push_back(ptr.getCellRef().getRefNum());
        }
    }

    bool Projectile::isValidTarget(JPH::BodyID targetId) const
    {
        if (targetId.IsInvalid())
            return false;
        std::scoped_lock lock(mMutex);
        if (!mCasterColObj.IsInvalid() && mCasterColObj == targetId)
            return false;
        if (std::find(mIgnoredActors.begin(), mIgnoredActors.end(), targetId) != mIgnoredActors.end())
            return false;

        if (mValidTargets.empty() && mValidTargetRefs.empty())
            return true;

        return std::any_of(mValidTargets.begin(), mValidTargets.end(),
            [targetId](JPH::BodyID actorId) { return targetId == actorId; });
    }

    bool Projectile::isValidTarget(const JPH::Body* target) const
    {
        return target && isValidTarget(target->GetID());
    }

    bool Projectile::isValidTargetPtr(const MWWorld::Ptr& target) const
    {
        std::scoped_lock lock(mMutex);
        if (target.isEmpty() || target == mCaster)
            return false;
        const ESM::RefNum refNum = target.getCellRef().getRefNum();
        if (std::find(mIgnoredActorRefs.begin(), mIgnoredActorRefs.end(), refNum) != mIgnoredActorRefs.end())
            return false;

        if (mValidTargetRefs.empty())
            return true;

        return std::any_of(
            mValidTargetRefs.begin(), mValidTargetRefs.end(), [refNum](ESM::RefNum ref) { return ref == refNum; });
    }

}
