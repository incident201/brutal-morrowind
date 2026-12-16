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
#include <components/misc/convert.hpp>

#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>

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
    }

    JPH::ShapeRefC Object::sceneryShape() const
    {
        if (mScale == 1.f)
            return mScenery->shape;
        return new JPH::ScaledShape(mScenery->shape, JPH::Vec3::sReplicate(mScale));
    }

    float Object::sceneryMass() const
    {
        const auto ptr = getPtr();
        if (!mScenery || !isSolid() || ptr.getCellRef().getCount() <= 0 || ptr.getCellRef().isLocked()
            || !ptr.getCellRef().getTrap().empty() || !(mScale >= .2f && mScale * mScenery->bounds.radius() <= 168.f))
            return 0.f;
        const auto mass = mScenery->mass * mScale * mScale * mScale + cargoMass(ptr);
        return std::isfinite(mass) && mass < 500.f ? std::max(.5f, mass) : 0.f;
    }

    bool Object::canLiftScenery() const
    {
        const float mass = sceneryMass();
        return mass > 0.f && mass <= 60.f && mScale * mScenery->bounds.radius() <= 68.f
            && mScenery->type != Furnishing::Cabinet && mScenery->type != Furnishing::Bookcase
            && mScenery->type != Furnishing::Table;
    }

    bool PhysicsSystem::collectSceneryStack(const MWWorld::Ptr& ptr, std::vector<MWWorld::Ptr>& supports)
    {
        if (getSceneryMass(ptr) <= 0.f)
            return false;
        // Preflight the entire pile before changing any collision layer. If a
        // fixed object rests on a crate, moving just the crate would expose it.
        const auto& world = mTaskScheduler->world();
        supports.push_back(ptr);
        for (std::size_t next = 0; next < supports.size(); ++next)
        {
            const auto current = supports[next];
            const auto& object = mObjects.at(current.mRef);
            if (object->isDynamic())
                continue;
            object->commitPositionChange();
            const auto* body = object->getCollisionObject();
            const auto shape = object->sceneryShape();
            const auto transform = body->GetWorldTransform() * JPH::Mat44::sTranslation(shape->GetCenterOfMass());
            const auto center = transform.GetTranslation();
            JPH::CollideShapeSettings settings;
            settings.mMaxSeparationDistance = 2.5f;
            settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
            JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
            world.GetNarrowPhaseQuery().CollideShape(shape, JPH::Vec3::sReplicate(1), transform, settings, center, hits,
                {}, FixedScenery(), JPH::IgnoreSingleBodyFilter(body->GetID()));
            const auto bounds = shape->GetWorldSpaceBounds(transform, JPH::Vec3::sReplicate(1));
            for (const auto& hit : hits.mHits)
            {
                if (hit.mPenetrationDepth > 3.f)
                    return false;
                const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
                if (!other || other->GetWorldSpaceBounds().mMin.GetZ() < bounds.mMin.GetZ() + 1.f
                    || other->GetWorldSpaceBounds().mMin.GetZ() < center.GetZ() + hit.mContactPointOn2.GetZ() - 4.f)
                    continue;
                if (hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ() < .4f)
                    continue;
                const auto* holder = mTaskScheduler->getUserPointer(other);
                if (!holder)
                    return false;
                const auto above = holder->getPtr();
                if (above.getClass().isItem(above) && canHoldObject(above))
                    continue; // Promoted with the other loose cargo.
                if (getSceneryMass(above) <= 0.f)
                    return false;
                if (std::find(supports.begin(), supports.end(), above) == supports.end())
                {
                    if (supports.size() >= 64)
                        return false;
                    supports.push_back(above);
                }
            }
        }
        return true;
    }

    void PhysicsSystem::activateSceneryStack(const std::vector<MWWorld::Ptr>& supports)
    {
        for (const auto& support : supports)
        {
            const auto& object = mObjects.at(support.mRef);
            const float mass = object->sceneryMass();
            if (!object->isDynamic())
                mTaskScheduler->addSleepingProp(object, {}, mass);
            else if (object->getDynamicMass() != mass && object->getCollisionObject()->IsDynamic())
                object->restoreDynamicProperties(mass);
        }
    }

    std::vector<MWWorld::Ptr> PhysicsSystem::getSceneryImpacts(float duration) const
    {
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
