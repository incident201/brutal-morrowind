#include "scenery.hpp"
#include "scenerymodels.hpp"

#include "joltfilters.hpp"
#include "mtphysics.hpp"
#include "object.hpp"
#include "physicssystem.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/manualref.hpp"

#include <components/esm3/loadcont.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>

#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ManifoldBetweenTwoFaces.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <algorithm>
#include <array>
#include <cmath>

namespace MWPhysics
{
    Furnishing furnishingType(std::string_view model)
    {
        if (model.starts_with("meshes/"))
            model.remove_prefix(7);
        const auto* entry = std::lower_bound(std::begin(sSceneryModels), std::end(sSceneryModels), model,
            [](const SceneryModel& item, std::string_view path) { return item.path < path; });
        return entry != std::end(sSceneryModels) && entry->path == model ? entry->type : Furnishing::Fixed;
    }

    namespace
    {
        // The edge of a pot on a slope can be lower than the ground at
        // its centre. Only the terrain heightfield has no underside.
        constexpr float maxTerrainInset = 6.f;

        float cargoMass(const MWWorld::Ptr& ptr)
        {
            if (ptr.getType() != ESM::REC_CONT)
                return 0.f;
            // Do not open the container, roll levelled loot, attach scripts or advance
            // the world PRNG just to find out if the player can lift this object.
            if (ptr.getRefData().getCustomData())
                return ptr.getClass().getEncumbrance(ptr) * .5f;
            const auto& store = MWBase::Environment::get().getWorld()->getStore();
            float load = 0.f;
            for (const auto& entry : ptr.get<ESM::Container>()->mBase->mInventory.mList)
            {
                const auto type = store.find(entry.mItem);
                if (!type || type == ESM::REC_LEVI)
                    continue;
                MWWorld::ManualRef item(store, entry.mItem);
                const auto& ref = item.getPtr();
                if (ref.getClass().isItem(ref))
                    load += std::abs(static_cast<float>(entry.mCount)) * ref.getClass().getWeight(ref) * .5f;
            }
            return load;
        }

        struct ActivationObstacles final : JPH::ObjectLayerFilter
        {
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                if (layer & Layers::HELD)
                    return false;
                return FixedScenery().ShouldCollide(layer) || layer == Layers::ACTOR
                    || Layers::group(layer) == Layers::PROP || layer == Layers::RAGDOLL;
            }
        };

        struct PlannedShape
        {
            JPH::TransformedShape shape;
            JPH::AABox bounds;
            float settle;

            bool overlaps(const PlannedShape& other) const
            {
                if (!bounds.Overlaps(other.bounds))
                    return false;
                JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
                shape.CollideShape(other.shape.mShape, JPH::Vec3::sReplicate(1.f),
                    other.shape.GetCenterOfMassTransform(), {}, shape.mShapePositionCOM, hits);
                const float allowed = std::min(settle, other.settle);
                for (const auto& hit : hits.mHits)
                {
                    const float z = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ();
                    if (hit.mPenetrationDepth > (std::abs(z) < .85f ? std::min(.85f, allowed) : allowed))
                        return true;
                }
                return false;
            }
        };
    }

    JPH::ShapeRefC Object::sceneryShape() const
    {
        if (mScale == 1.f)
            return mScenery->shape;
        return new JPH::ScaledShape(mScenery->shape, JPH::Vec3::sReplicate(mScale));
    }

    Object::SceneryLoad Object::sceneryLoad() const
    {
        const auto ptr = getPtr();
        if (!mScenery || !isSolid() || ptr.getCellRef().getCount() <= 0
            || !(mScale >= .2f && mScale * mScenery->bounds.radius() <= 168.f))
            return {};
        const float emptyMass = mScenery->mass * mScale * mScale * mScale;
        constexpr float solverLimit = 500.f;
        if (!(emptyMass < solverLimit))
            return {};

        const float cargo = cargoMass(ptr);
        const bool liftable = std::isfinite(cargo) && canLiftScenery(emptyMass + std::max(0.f, cargo));
        if (std::isfinite(cargo) && cargo <= 0.f)
            return { std::max(.5f, emptyMass), liftable };

        // Stacks inserted by scripts can exceed the container's nominal capacity
        // by orders of magnitude. Limit the *simulated* load by the outside volume
        // in cubic metres. A hollow collider's GetVolume() only measures its walls.
        // A small overfilled container must still fail the uncapped lift test.
        const auto size = (mScenery->bounds._max - mScenery->bounds._min) * (mScale / Constants::UnitsPerMeter);
        float kgPerCubicMetre = 500.f;
        if (mScenery->type == Furnishing::Basket)
            kgPerCubicMetre = 120.f;
        else if (mScenery->type == Furnishing::Sack)
            kgPerCubicMetre = 220.f;
        const float capacity = size.x() * size.y() * size.z() * kgPerCubicMetre;
        const float load = std::isfinite(cargo) ? std::min(cargo, capacity) : capacity;
        return { std::clamp(emptyMass + load, .5f, solverLimit), liftable };
    }

    bool Object::canLiftScenery(float mass) const
    {
        if (!mScenery->hasHandhold || !(mass > 0.f && mass <= 60.f))
            return false;

        // A light bench can still be much too wide to carry. Test the actual
        // scaled span and height independently of the mass used for impacts.
        const auto size = (mScenery->bounds._max - mScenery->bounds._min) * mScale;
        const float span = std::max(size.x(), size.y());
        switch (mScenery->type)
        {
            case Furnishing::Desk:
            case Furnishing::Cabinet:
            case Furnishing::Bookcase:
            case Furnishing::Table:
            case Furnishing::Bench:
                return false;
            case Furnishing::Chest:
                return span <= 52.f && size.z() <= 42.f;
            case Furnishing::Chair:
                return size.x() <= 50.f && size.y() <= 56.f && size.z() <= 76.f;
            case Furnishing::Sack:
                return span <= 72.f && size.z() <= 76.f;
            default:
                return span <= 68.f && size.z() <= 76.f;
        }
    }

    bool Object::hasScenerySupport(std::optional<float> waterHeight) const
    {
        // A placed basket on a separate hook can use exactly the same mesh
        // as a basket on a table. Require a real support just below it before
        // first activation. A carried, dropped or scripted prop can be in air.
        const auto ptr = getPtr();
        if (isDynamic() || !ptr.getCellRef().hasContentFile() || ptr.getRefData().getReleasedMotion()
            || (ptr.getCellRef().getPosition().asVec3() - ptr.getRefData().getPosition().asVec3()).length2() > 1.f)
            return true;
        const auto shape = sceneryShape();
        const auto* body = getCollisionObject();
        const auto transform = body->GetWorldTransform() * JPH::Mat44::sTranslation(shape->GetCenterOfMass());
        const auto bounds = shape->GetWorldSpaceBounds(transform, JPH::Vec3::sReplicate(1));
        if (waterHeight && mScenery->density < 1.f && bounds.mMin.GetZ() <= *waterHeight + 4.f)
            return true;
        // A single leg touching a ledge is not a stable support. Clip the
        // supporting faces as in Jolt's contact solver and check that the
        // resulting contact patch contains the projected centre of mass.
        struct Support final : JPH::CastShapeCollector
        {
            JPH::RVec3 mOrigin;
            float mLimit, mTolerance;
            JPH::Vec3 mFirst = JPH::Vec3::sZero();
            float mMinAngle = 0.f, mMaxAngle = 0.f;
            bool mFound = false, mBalanced = false;
            void AddHit(const JPH::ShapeCastResult& hit) override
            {
                if (hit.mContactPointOn2.GetZ() > mLimit
                    || hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ() > -.55f)
                    return;
                JPH::ContactPoints onObject, onSupport;
                JPH::ManifoldBetweenTwoFaces(hit.mContactPointOn1, hit.mContactPointOn2, hit.mPenetrationAxis,
                    mTolerance, hit.mShape1Face, hit.mShape2Face, onObject, onSupport JPH_IF_DEBUG_RENDERER(, mOrigin));
                for (const auto& p : onSupport)
                {
                    if (!mFound)
                        mFirst = p;
                    mFound = true;
                    // The origin lies inside the convex hull if no half-plane
                    // through it contains all the contact points.
                    const float angle = std::atan2(mFirst.GetX() * p.GetY() - mFirst.GetY() * p.GetX(),
                        mFirst.GetX() * p.GetX() + mFirst.GetY() * p.GetY());
                    mMinAngle = std::min(mMinAngle, angle);
                    mMaxAngle = std::max(mMaxAngle, angle);
                    if (mMaxAngle - mMinAngle > JPH::JPH_PI || p.GetX() * p.GetX() + p.GetY() * p.GetY() < .25f)
                    {
                        mBalanced = true;
                        ForceEarlyOut();
                        break;
                    }
                }
            }
        };
        Support support;
        support.mOrigin = transform.GetTranslation();
        support.mLimit = bounds.mMin.GetZ() - support.mOrigin.GetZ() + std::min(12.f, .3f * bounds.GetSize().GetZ());
        const auto& world = mTaskScheduler->world();
        const auto& physics = world.GetPhysicsSettings();
        support.mTolerance = physics.mSpeculativeContactDistance + physics.mManifoldTolerance;
        JPH::ShapeCastSettings settings;
        settings.mCollectFacesMode = JPH::ECollectFacesMode::CollectFaces;
        const JPH::RShapeCast cast(shape, JPH::Vec3::sReplicate(1), transform, JPH::Vec3(0, 0, -9.f));
        const MaskedObjectLayerFilter scenery(Layers::SCENERY);
        const JPH::IgnoreSingleBodyFilter ignore(body->GetID());
        const auto& query = world.GetNarrowPhaseQuery();
        query.CastShape(cast, settings, support.mOrigin, support, {}, scenery, ignore);
        if (support.mBalanced || !support.mFound)
            return support.mBalanced;
        // A ray between two legs can see the tabletop even when only one
        // leg actually rests on it. Keep such authored arrangements fixed.
        if (mScenery->type == Furnishing::Desk || mScenery->type == Furnishing::Table
            || mScenery->type == Furnishing::Stool
            || mScenery->type == Furnishing::Chair || mScenery->type == Furnishing::Bench)
            return false;
        // Curved feet, tilted pots and convex sacks can start on one point
        // even on a flat floor. Confirm that there is ground under the load.
        auto start = support.mOrigin;
        constexpr float margin = 3.f;
        start.SetZ(bounds.mMin.GetZ() + margin);
        JPH::RayCastResult floor;
        if (query.CastRay(JPH::RRayCast(start, JPH::Vec3(0, 0, -12.f)), floor, {}, scenery, ignore))
            return true;
        // A slightly buried base can put the start of the ray underground.
        // Probe only the missing band above it, without extending the reach
        // below a hanging basket or admitting a nearby wall or shelf.
        if (!ptr.getCell()->isExterior())
            return false;
        constexpr float rise = maxTerrainInset - margin + .5f;
        start.SetZ(start.GetZ() + rise);
        return query.CastRay(JPH::RRayCast(start, JPH::Vec3(0, 0, -rise - .5f)), floor, {},
            MaskedObjectLayerFilter(Layers::HEIGHTMAP), ignore);
    }

    bool PhysicsSystem::collectSceneryStack(const MWWorld::Ptr& ptr, std::vector<MWWorld::Ptr>& supports)
    {
        if (getSceneryMass(ptr) <= 0.f)
            return false;
        // Preflight the entire pile before changing any collision layer. If a
        // fixed object rests on a crate, moving just the crate would expose it.
        const auto& world = mTaskScheduler->world();
        supports.push_back(ptr);
        std::vector<PlannedShape> planned;
        for (std::size_t next = 0; next < supports.size(); ++next)
        {
            const auto current = supports[next];
            const auto& object = mObjects.at(current.mRef);
            if (object->isDynamic())
                continue;
            object->commitPositionChange();
            if (!object->hasScenerySupport(getWaterHeight()))
                return false;
            const auto* body = object->getCollisionObject();
            const auto shape = object->sceneryShape();
            const auto transform = body->GetWorldTransform() * JPH::Mat44::sTranslation(shape->GetCenterOfMass());
            const auto center = transform.GetTranslation();
            JPH::CollideShapeSettings settings;
            settings.mMaxSeparationDistance = 2.5f;
            settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
            JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
            world.GetNarrowPhaseQuery().CollideShape(shape, JPH::Vec3::sReplicate(1), transform, settings, center, hits,
                {}, ActivationObstacles(), JPH::IgnoreSingleBodyFilter(body->GetID()));
            const auto bounds = shape->GetWorldSpaceBounds(transform, JPH::Vec3::sReplicate(1));
            const auto* profile = object->getScenery();
            const auto size = (profile->bounds._max - profile->bounds._min) * current.getCellRef().getScale();
            // A thin object already pressed into a one-sided floor can
            // be squeezed through it by the weight of the object above.
            const float thickness = std::min({ size.x(), size.y(), size.z() });
            // Cloth bulges are often pressed into shelves. Keep the
            // tolerance proportional to the thickness even on flat sacks.
            const float settle = profile->type == Furnishing::Sack ? std::min(3.f, .12f * thickness)
                                                                  : std::min(2.f, .08f * thickness);
            for (const auto& hit : hits.mHits)
            {
                // A broad flat support can tolerate a little settling. A
                // side overlap (e.g. chair legs inside a table) turns that
                // same correction into a large horizontal kick.
                const float vertical = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ();
                const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
                // A corner of a wide, level box can be slightly inside
                // sloping terrain while its centre is still above ground.
                // Heightfields have no underside to fall through. Keep the
                // tighter limits on thin floors, platforms and other props.
                const bool terrain = other && other->GetObjectLayer() == Layers::HEIGHTMAP && vertical < -.92f;
                const float allowance = terrain ? std::max(settle, std::min(maxTerrainInset, .12f * thickness))
                    : std::abs(vertical) < .85f ? std::min(.85f, settle)
                                                : settle;
                // Authored boxes around sacks, baskets and other props
                // can intersect where the actual contents of the pile fit.
                // Substitute both shapes together or leave both untouched.
                const bool deep = hit.mPenetrationDepth > allowance;
                if (!other || !FixedScenery().ShouldCollide(other->GetObjectLayer()))
                {
                    if (deep)
                        return false;
                    continue;
                }
                const float bottom = other->GetWorldSpaceBounds().mMin.GetZ();
                if (!deep && (vertical < .4f || bottom < bounds.mMin.GetZ() + 1.f
                                 || bottom < center.GetZ() + hit.mContactPointOn2.GetZ() - 4.f))
                    continue;
                const auto* holder = mTaskScheduler->getUserPointer(other);
                if (!holder)
                    return false;
                const auto neighbor = holder->getPtr();
                if (neighbor.isEmpty())
                    return false;
                if (!deep && neighbor.getClass().isItem(neighbor) && canHoldObject(neighbor))
                    continue; // Promoted with the other loose cargo.
                if (std::find(supports.begin(), supports.end(), neighbor) == supports.end())
                {
                    if (supports.size() >= 64 || getSceneryMass(neighbor) <= 0.f)
                        return false;
                    supports.push_back(neighbor);
                }
            }
            if (supports.size() > 1)
            {
                const PlannedShape candidate{ JPH::TransformedShape(center, body->GetRotation(), shape, body->GetID()),
                    bounds, settle };
                for (const auto& previous : planned)
                    if (candidate.overlaps(previous))
                        return false;
                planned.push_back(candidate);
            }
        }
        return true;
    }

    void PhysicsSystem::activateSceneryStack(const std::vector<MWWorld::Ptr>& supports)
    {
        for (const auto& support : supports)
        {
            const auto& object = mObjects.at(support.mRef);
            const float mass = object->sceneryLoad().mass;
            if (!object->isDynamic())
                mTaskScheduler->addSleepingProp(object, {}, mass);
            else if (object->getDynamicMass() != mass && object->getCollisionObject()->IsDynamic())
                object->restoreDynamicProperties(mass);
        }
    }

    std::vector<MWWorld::Ptr> PhysicsSystem::getSceneryImpacts(float duration) const
    {
        if (mSceneryShapes.empty() || !mTaskScheduler->hasTrackedDynamics())
            return {};
        // Only a body on an actual collision course can convert a fixed
        // furnishing. An AABB overlap alone wakes neighbouring shelves through
        // walls and makes idle clutter consume simulation time.
        const auto& world = mTaskScheduler->world();
        JPH::BodyIDVector active;
        world.GetActiveBodies(JPH::EBodyType::RigidBody, active);
        std::vector<MWWorld::Ptr> result;
        struct Candidates final : JPH::BodyFilter
        {
            const PhysicsTaskScheduler& mScheduler;

            explicit Candidates(const PhysicsTaskScheduler& scheduler)
                : mScheduler(scheduler)
            {
            }
            bool ShouldCollideLocked(const JPH::Body& body) const override
            {
                if (body.GetObjectLayer() != Layers::WORLD && body.GetObjectLayer() != Layers::RIGID_SURFACE)
                    return false;
                const auto* object = dynamic_cast<const Object*>(mScheduler.getUserPointer(&body));
                return object && object->getScenery();
            }
        };
        const Candidates filter(*mTaskScheduler);
        JPH::ShapeCastSettings settings;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        const float dt = std::clamp(duration, 1.f / 60.f, .08f);
        for (const auto& id : active)
        {
            const auto* body = world.GetBodyLockInterfaceNoLock().TryGetBody(id);
            if (!body || !body->IsDynamic())
                continue;
            const auto layer = body->GetObjectLayer();
            if (layer != Layers::PROP && layer != Layers::FURNITURE && layer != Layers::RAGDOLL)
                continue;
            const auto motion = body->GetLinearVelocity();
            const auto invMass = body->GetMotionProperties()->GetInverseMass();
            if (motion.LengthSq() < JPH::Square(std::max(layer == Layers::RAGDOLL ? 115.f : 34.f, invMass * 120.f)))
                continue;
            JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hits;
            const JPH::RShapeCast cast(
                body->GetShape(), JPH::Vec3::sReplicate(1), body->GetCenterOfMassTransform(), motion * dt);
            world.GetNarrowPhaseQuery().CastShape(cast, settings, body->GetCenterOfMassPosition(), hits,
                JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::WORLD), {}, filter);
            if (!hits.HadHit() || hits.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).Dot(motion) < 20.f)
                continue;
            const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hits.mHit.mBodyID2);
            if (const auto* holder = mTaskScheduler->getUserPointer(other))
            {
                const auto candidate = holder->getPtr();
                if (std::find(result.begin(), result.end(), candidate) == result.end())
                    result.push_back(candidate);
            }
        }
        return result;
    }
}
