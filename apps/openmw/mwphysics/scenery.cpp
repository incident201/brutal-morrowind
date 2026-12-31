#include "scenery.hpp"
#include "scenerymodels.hpp"

#include "dynamics.hpp"
#include "joltfilters.hpp"
#include "mtphysics.hpp"
#include "object.hpp"
#include "physicssystem.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"

#include <components/esm3/loadalch.hpp>
#include <components/esm3/loadappa.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadbook.hpp>
#include <components/esm3/loadclot.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadingr.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/loadlock.hpp>
#include <components/esm3/loadmisc.hpp>
#include <components/esm3/loadprob.hpp>
#include <components/esm3/loadrepa.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>
#include <components/physicshelpers/rigidsurface.hpp>

#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ManifoldBetweenTwoFaces.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>
#include <unordered_map>
#include <unordered_set>

namespace MWPhysics
{
    float propStrengthScale(const MWWorld::Ptr& actor)
    {
        const auto& stats = actor.getClass().getCreatureStats(actor);
        const float strength = stats.getAttribute(ESM::Attribute::Strength).getModified();
        if (!std::isfinite(strength))
            return 1.f;
        // Diminishing returns for fortified Strength, with ordinary effort at 50.
        return std::sqrt(std::clamp(.2f + .016f * strength, .2f, 5.f));
    }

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

        float recordItemWeight(const MWWorld::ESMStore& store, int type, const ESM::RefId& id)
        {
            switch (type)
            {
                case ESM::REC_ALCH:
                    if (const auto* rec = store.get<ESM::Potion>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_APPA:
                    if (const auto* rec = store.get<ESM::Apparatus>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_ARMO:
                    if (const auto* rec = store.get<ESM::Armor>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_BOOK:
                    if (const auto* rec = store.get<ESM::Book>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_CLOT:
                    if (const auto* rec = store.get<ESM::Clothing>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_INGR:
                    if (const auto* rec = store.get<ESM::Ingredient>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_LIGH:
                    if (const auto* rec = store.get<ESM::Light>().search(id);
                        rec && (rec->mData.mFlags & ESM::Light::Carry))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_LOCK:
                    if (const auto* rec = store.get<ESM::Lockpick>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_MISC:
                    if (const auto* rec = store.get<ESM::Miscellaneous>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_PROB:
                    if (const auto* rec = store.get<ESM::Probe>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_REPA:
                    if (const auto* rec = store.get<ESM::Repair>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                case ESM::REC_WEAP:
                    if (const auto* rec = store.get<ESM::Weapon>().search(id))
                        return rec->mData.mWeight;
                    return 0.f;
                default:
                    return 0.f;
            }
        }

        float cargoMass(const MWWorld::Ptr& ptr, PhysicsTaskScheduler* scheduler)
        {
            if (ptr.getType() != ESM::REC_CONT)
                return 0.f;
            // Do not open the container, roll levelled loot, attach scripts or advance
            // the world PRNG just to find out if the player can lift this object.
            if (ptr.getRefData().getCustomData())
                return ptr.getClass().getEncumbrance(ptr) * .5f;
            const auto* base = ptr.get<ESM::Container>()->mBase;
            if (!base)
                return 0.f;
            const auto& store = MWBase::Environment::get().getWorld()->getStore();
            const bool canCache = scheduler && !store.get<ESM::Container>().isDynamic(base->mId);
            if (canCache)
                if (const auto cached = scheduler->findCachedContainerBaseMass(&store, base))
                    return *cached;

            float load = 0.f;
            for (const auto& entry : base->mInventory.mList)
            {
                const int type = store.find(entry.mItem);
                if (!type || type == ESM::REC_LEVI)
                    continue;
                const float weight = recordItemWeight(store, type, entry.mItem);
                if (weight > 0.f)
                    load += std::abs(static_cast<float>(entry.mCount)) * weight * .5f;
            }
            if (canCache)
                scheduler->cacheContainerBaseMass(&store, base, load);
            return load;
        }

        struct ActivationObstacles final : JPH::ObjectLayerFilter
        {
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                if (ObjectLayers::isHeld(layer))
                    return false;
                return FixedScenery().ShouldCollide(layer)
                    || Layers::group(layer) == Layers::PROP || layer == ObjectLayers::RAGDOLL;
            }
        };

        struct PlannedShape
        {
            JPH::TransformedShape shape;
            JPH::AABox bounds;
            JPH::BodyID bodyId;
            float settle;
            float shiftZ;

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
                    if (hit.mPenetrationDepth > (std::abs(z) < .85f ? std::min(1.25f, allowed) : allowed))
                        return true;
                }
                return false;
            }
        };
    }

    std::optional<float> PhysicsTaskScheduler::findCachedContainerBaseMass(
        const MWWorld::ESMStore* store, const ESM::Container* base)
    {
        std::lock_guard lock(mContainerBaseMassMutex);
        if (mContainerBaseMassStore != store)
        {
            mContainerBaseMassCache.clear();
            mContainerBaseMassStore = store;
            return std::nullopt;
        }
        if (const auto it = mContainerBaseMassCache.find(base); it != mContainerBaseMassCache.end())
            return it->second;
        return std::nullopt;
    }

    void PhysicsTaskScheduler::cacheContainerBaseMass(
        const MWWorld::ESMStore* store, const ESM::Container* base, float mass)
    {
        std::lock_guard lock(mContainerBaseMassMutex);
        if (mContainerBaseMassStore == store)
            mContainerBaseMassCache.emplace(base, mass);
    }

    void PhysicsTaskScheduler::clearContainerMassCache()
    {
        std::lock_guard lock(mContainerBaseMassMutex);
        mContainerBaseMassCache.clear();
        mContainerBaseMassStore = nullptr;
    }

    JPH::ShapeRefC Object::sceneryShape() const
    {
        if (!mScenery || !mScenery->shape || !std::isfinite(mScale) || mScale <= 1e-4f || mScale == 1.f)
            return mScenery ? mScenery->shape : JPH::ShapeRefC{};
        const JPH::Vec3 s = JPH::Vec3::sReplicate(mScale);
        if (!mScenery->shape->IsValidScale(s))
            return mScenery->shape;
        return new JPH::ScaledShape(mScenery->shape, s);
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

        const float cargo = cargoMass(ptr, mTaskScheduler);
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

        // Heavy furniture stays push/kick-only; genuinely oversized scaled props
        // still fail even when empty. Normal scaled baskets, sacks, chests,
        // chairs, urns, barrels, crates, stools and cushions remain liftable.
        const auto size = (mScenery->bounds._max - mScenery->bounds._min) * mScale;
        const float span = std::max(size.x(), size.y());
        const float narrow = std::min(size.x(), size.y());
        switch (mScenery->type)
        {
            case Furnishing::Desk:
            case Furnishing::Cabinet:
            case Furnishing::Bookcase:
            case Furnishing::Table:
            case Furnishing::Bench:
                return false;
            case Furnishing::Chest:
                return span <= 108.f && narrow <= 58.f && size.z() <= 60.f;
            case Furnishing::Chair:
                return span <= 78.f && size.z() <= 102.f;
            case Furnishing::Stool:
                return span <= 78.f && size.z() <= 80.f;
            case Furnishing::Sack:
                return span <= 112.f && size.z() <= 116.f;
            case Furnishing::Basket:
                return span <= 104.f && size.z() <= 112.f;
            case Furnishing::Cushion:
                return span <= 116.f && size.z() <= 45.f;
            case Furnishing::Urn:
                return span <= 86.f && size.z() <= 126.f;
            case Furnishing::Barrel:
                return span <= 90.f && size.z() <= 106.f;
            case Furnishing::Crate:
            case Furnishing::OpenCrate:
                return span <= 96.f && size.z() <= 96.f;
            default:
                return span <= 96.f && size.z() <= 104.f;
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
        const bool exterior = ptr.isInCell() && ptr.getCell()->isExterior();
        Support support;
        support.mOrigin = transform.GetTranslation();
        support.mLimit = bounds.mMin.GetZ() - support.mOrigin.GetZ()
            + std::min(exterior ? 14.f : 12.f, .3f * bounds.GetSize().GetZ());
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
        if (support.mBalanced)
            return true;
        const bool legged = mScenery->type == Furnishing::Desk || mScenery->type == Furnishing::Table
            || mScenery->type == Furnishing::Stool || mScenery->type == Furnishing::Chair
            || mScenery->type == Furnishing::Bench;
        const float height = bounds.GetSize().GetZ();
        // A ray between two legs can see a tabletop when only one leg rests on
        // a ledge, so keep unburied legged furniture strict. When the base is
        // sunk into a real floor or ground surface (interior or exterior), probe
        // down from above the embedded band and require an upward-facing surface.
        const float maxEmbed = legged ? std::min(8.f, .25f * height)
            : mScenery->type == Furnishing::Sack ? std::min(24.f, .45f * height)
                                                 : std::min(exterior ? 14.f : 11.f, .25f * height);
        auto start = support.mOrigin;
        start.SetZ(std::min<double>(support.mOrigin.GetZ(), bounds.mMin.GetZ() + maxEmbed));
        const float reach
            = static_cast<float>(start.GetZ() - bounds.mMin.GetZ()) + (support.mFound && !legged ? 9.f : .5f);
        if (reach <= 0.f)
            return false;
        JPH::RayCastResult floor;
        const JPH::RRayCast ray(start, JPH::Vec3(0, 0, -reach));
        if (!query.CastRay(ray, floor, {}, scenery, ignore))
            return false;
        const auto* hitBody = world.GetBodyLockInterfaceNoLock().TryGetBody(floor.mBodyID);
        if (!hitBody)
            return false;
        const auto hitPos = ray.GetPointOnRay(floor.mFraction);
        const auto normal = hitBody->GetWorldSpaceSurfaceNormal(floor.mSubShapeID2, hitPos);
        if (std::abs(normal.GetZ()) < .55f)
            return false;
        if (legged || !support.mFound)
            return hitPos.GetZ() >= bounds.mMin.GetZ() - .5f;
        return true;
    }

    bool PhysicsSystem::collectSceneryStack(
        const MWWorld::Ptr& ptr, std::vector<SceneryActivation>& supports, bool lifting)
    {
        if (getSceneryMass(ptr) <= 0.f)
            return false;
        // Preflight the entire pile before changing any collision layer. If a
        // fixed object rests on a crate, moving just the crate would expose it.
        const auto& world = mTaskScheduler->world();
        supports.push_back({ ptr, {} });
        std::vector<PlannedShape> planned;
        const auto isQueued = [&](const MWWorld::Ptr& candidate) {
            return std::any_of(supports.begin(), supports.end(),
                [&](const SceneryActivation& entry) { return entry.ptr == candidate; });
        };
        const auto isPlannedBody = [&](JPH::BodyID id) {
            return std::any_of(
                planned.begin(), planned.end(), [&](const PlannedShape& item) { return item.bodyId == id; });
        };
        const auto isQueuedAboveBody = [&](std::size_t currentIndex, JPH::BodyID id) {
            for (std::size_t i = currentIndex + 1; i < supports.size(); ++i)
            {
                const auto it = mObjects.find(supports[i].ptr.mRef);
                if (it != mObjects.end() && it->second->getPhysicsBody() == id)
                    return true;
            }
            return false;
        };
        for (std::size_t next = 0; next < supports.size(); ++next)
        {
            const auto current = supports[next].ptr;
            const auto& object = mObjects.at(current.mRef);
            if (object->isDynamic())
                continue;
            object->commitPositionChange();
            if (!object->hasScenerySupport(getWaterHeight()))
                return false;
            const auto* body = object->getCollisionObject();
            const auto shape = object->sceneryShape();
            const auto rotation = body->GetRotation();
            const auto baseCenter = (body->GetWorldTransform() * JPH::Mat44::sTranslation(shape->GetCenterOfMass()))
                                        .GetTranslation();
            const auto baseTransform = JPH::RMat44::sRotationTranslation(rotation, baseCenter);
            const auto baseBounds = shape->GetWorldSpaceBounds(baseTransform, JPH::Vec3::sReplicate(1));
            const auto* profile = object->getScenery();
            const auto size = (profile->bounds._max - profile->bounds._min) * current.getCellRef().getScale();
            const float thickness = std::min({ size.x(), size.y(), size.z() });
            const float worldHeight = baseBounds.GetSize().GetZ();
            const bool legged = profile->type == Furnishing::Desk || profile->type == Furnishing::Table
                || profile->type == Furnishing::Stool || profile->type == Furnishing::Chair
                || profile->type == Furnishing::Bench;
            const float settle = profile->type == Furnishing::Sack ? std::min(3.f, .12f * thickness)
                                                                   : std::min(2.f, .08f * thickness);
            const float horizExtent = std::min(baseBounds.GetSize().GetX(), baseBounds.GetSize().GetY());
            const float maxHorizShift = std::min(10.f, .32f * std::max(thickness, horizExtent));
            const bool exterior = current.isInCell() && current.getCell()->isExterior();
            const float maxFloorLift = legged ? std::min(8.f, .25f * worldHeight)
                : profile->type == Furnishing::Sack ? std::min(22.f, .35f * worldHeight)
                                                    : std::min(exterior ? 14.f : 10.f, .25f * worldHeight);
            const auto isMovableOther = [&](const JPH::Body* other) {
                if (!other)
                    return false;
                if (other->IsDynamic())
                    return true;
                if (const auto* holder = mTaskScheduler->getUserPointer(other))
                {
                    const auto np = holder->getPtr();
                    return !np.isEmpty() && getSceneryMass(np) > 0.f;
                }
                return false;
            };

            JPH::Vec3 shift = JPH::Vec3::sZero();
            float inheritedLift = 0.f;

            // Resolve minor authored overlaps with floors, baseboards, walls
            // and stacked neighbors into a clean starting pose before waking.
            // When lifting supports[0] directly into the player's hands, it will
            // never be simulated at baseCenter + shift: validate its authored
            // embed bounds and discover anything resting on top on pass 0 without
            // pushing a floor-embedded sack upward into an overhead fixture.
            const bool liftingTarget = lifting && next == 0;
            for (int pass = 0; pass < (liftingTarget ? 1 : 3); ++pass)
            {
                const auto center = baseCenter + shift;
                const auto transform = JPH::RMat44::sRotationTranslation(rotation, center);
                const auto bounds = shape->GetWorldSpaceBounds(transform, JPH::Vec3::sReplicate(1));
                JPH::CollideShapeSettings settings;
                settings.mMaxSeparationDistance = pass == 0 ? 2.5f : 0.f;
                settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
                JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
                world.GetNarrowPhaseQuery().CollideShape(shape, JPH::Vec3::sReplicate(1), transform, settings, center,
                    hits, {}, ActivationObstacles(), JPH::IgnoreSingleBodyFilter(body->GetID()));

                float needZ = 0.f;
                JPH::Vec3 stepH = JPH::Vec3::sZero();

                for (const auto& hit : hits.mHits)
                {
                    if (isPlannedBody(hit.mBodyID2) || isQueuedAboveBody(next, hit.mBodyID2))
                        continue;
                    if (lifting && next > 0 && hit.mBodyID2 == mObjects.at(supports[0].ptr.mRef)->getPhysicsBody())
                        continue;
                    const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
                    if (!other)
                        continue;
                    if (!other->IsDynamic())
                    {
                        if (const auto* holder = mTaskScheduler->getUserPointer(other))
                        {
                            const auto np = holder->getPtr();
                            if (!np.isEmpty() && np.getClass().isItem(np) && canHoldObject(np))
                                continue;
                        }
                    }
                    const auto axis = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                    const float vertical = axis.GetZ();
                    const bool fixedLayer = FixedScenery().ShouldCollide(other->GetObjectLayer());
                    const float bottom = other->GetWorldSpaceBounds().mMin.GetZ();
                    // Discover static objects resting ON TOP of current on pass 0.
                    if (pass == 0 && fixedLayer && vertical >= .4f && bottom >= baseBounds.mMin.GetZ() + 1.f
                        && bottom >= baseCenter.GetZ() + hit.mContactPointOn2.GetZ() - 8.f)
                    {
                        const auto* holder = mTaskScheduler->getUserPointer(other);
                        if (!holder)
                            return false;
                        const auto neighbor = holder->getPtr();
                        if (neighbor.isEmpty())
                            return false;
                        if ((neighbor.getClass().isItem(neighbor) || neighbor.getType() == ESM::REC_LIGH)
                            && canHoldObject(neighbor))
                            continue;
                        if (!isQueued(neighbor))
                        {
                            if (supports.size() >= 64 || getSceneryMass(neighbor) <= 0.f)
                                return false;
                            supports.push_back({ neighbor, {} });
                        }
                        continue;
                    }
                    // The first pass searches beyond contact to find resting
                    // neighbours. Jolt can report positive penetration against
                    // large floor triangles even across a small gap. Such a hit
                    // cannot require a correction if the actual bounds are apart.
                    if (hit.mPenetrationDepth <= 0.f || !bounds.Overlaps(other->GetWorldSpaceBounds()))
                        continue;
                    if (!other->IsDynamic())
                    {
                        if (const auto* holder = mTaskScheduler->getUserPointer(other))
                        {
                            const auto np = holder->getPtr();
                            if (!np.isEmpty() && np.getClass().isItem(np) && canHoldObject(np))
                                continue;
                        }
                    }
                    const bool terrain = other->GetObjectLayer() == ObjectLayers::HEIGHTMAP && vertical < -.75f;
                    const float allow = terrain ? maxTerrainInset
                        : std::abs(vertical) < .85f ? std::min(1.25f, settle)
                                                    : settle;
                    if (hit.mPenetrationDepth <= allow)
                        continue;

                    const bool movable = isMovableOther(other);
                    JPH::Vec3 sepNormal = -axis;
                    float dist = hit.mPenetrationDepth;
                    if (fixedLayer && !movable && other->GetObjectLayer() == ObjectLayers::RIGID_SURFACE)
                    {
                        JPH::SubShapeID remainder;
                        const auto* leaf = other->GetShape()->GetLeafShape(hit.mSubShapeID2, remainder);
                        if (leaf && leaf->GetSubType() == JPH::EShapeSubType::Mesh
                            && PhysicsSystemHelpers::getSurfaceSide(
                                   static_cast<const JPH::MeshShape&>(*leaf), remainder)
                                == PhysicsSystemHelpers::SurfaceSide::Back)
                            continue;
                    }

                    if (sepNormal.GetZ() < -.55f)
                    {
                        if (!movable)
                        {
                            // A tilted soft sack or a crate/barrel grazing a curved wall molding,
                            // pillar bevel or sloped step has a strong horizontal separation
                            // component; nudge it horizontally instead of rejecting as a ceiling.
                            const float maxBevelZ = profile->type == Furnishing::Sack ? -.85f : -.80f;
                            const float maxBevelDist = profile->type == Furnishing::Sack ? 6.f : 5.f;
                            if (sepNormal.GetZ() > maxBevelZ && dist <= maxBevelDist)
                            {
                                JPH::Vec3 h(sepNormal.GetX(), sepNormal.GetY(), 0.f);
                                const float len = h.Length();
                                if (len > 1e-4f)
                                {
                                    h /= len;
                                    const float push = dist / len + .05f;
                                    const float along = h.Dot(stepH);
                                    if (along < push)
                                        stepH += h * (push - along);
                                    continue;
                                }
                            }
                            return false; // Embedded into an overhead ceiling or fixed shelf.
                        }
                        // A tilted or leaning movable neighbor can overhang sideways;
                        // only nudge horizontally if needed and never reject as a ceiling.
                        continue;
                    }
                    if (sepNormal.GetZ() > .55f)
                        needZ = std::max(needZ, dist + .05f);
                    else if (!movable)
                    {
                        // Prioritize clearing immovable architecture (walls, pillars, corners).
                        JPH::Vec3 h(sepNormal.GetX(), sepNormal.GetY(), 0.f);
                        const float len = h.Length();
                        if (len > 1e-4f)
                        {
                            h /= len;
                            const float along = h.Dot(stepH);
                            if (along < dist + .05f)
                                stepH += h * (dist + .05f - along);
                        }
                    }
                    else if (pass == 0 && dist <= 3.f)
                    {
                        // Gently nudge away from touching movable neighbors when room allows.
                        JPH::Vec3 h(sepNormal.GetX(), sepNormal.GetY(), 0.f);
                        const float len = h.Length();
                        if (len > 1e-4f)
                        {
                            h /= len;
                            const float along = h.Dot(stepH);
                            if (along < dist + .05f)
                                stepH += h * (dist + .05f - along);
                        }
                    }
                }

                // Also separate from already-planned bodies in the same stack.
                if (!planned.empty())
                {
                    for (const auto& previous : planned)
                    {
                        if (!bounds.Overlaps(previous.bounds))
                            continue;
                        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> phits;
                        // Pass cur as Shape 1 against previous as Shape 2 so
                        // mPenetrationAxis points from cur to previous (matching the world query above).
                        previous.shape.CollideShape(shape, JPH::Vec3::sReplicate(1.f),
                            transform, {}, center, phits);
                        const float allowed = std::min(settle, previous.settle);
                        for (const auto& phit : phits.mHits)
                        {
                            const auto paxis = phit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                            const float pallow = std::abs(paxis.GetZ()) < .85f ? std::min(1.25f, allowed) : allowed;
                            if (phit.mPenetrationDepth <= pallow)
                                continue;
                            const auto sep = -paxis;
                            if (sep.GetZ() > .4f)
                            {
                                needZ = std::max(needZ, phit.mPenetrationDepth + .05f);
                                inheritedLift = std::max(inheritedLift, previous.shiftZ);
                            }
                            else if (sep.GetZ() >= -.4f)
                            {
                                JPH::Vec3 h(sep.GetX(), sep.GetY(), 0.f);
                                const float len = h.Length();
                                if (len > 1e-4f)
                                {
                                    h /= len;
                                    const float along = h.Dot(stepH);
                                    if (along < phit.mPenetrationDepth + .05f)
                                        stepH += h * (phit.mPenetrationDepth + .05f - along);
                                }
                            }
                        }
                    }
                }

                const JPH::Vec3 step(stepH.GetX(), stepH.GetY(), needZ);
                if (step.LengthSq() < .01f)
                    break;
                shift += step;
                const float horiz = std::hypot(shift.GetX(), shift.GetY());
                const float maxUp = inheritedLift + std::max(maxFloorLift, std::min(10.f, .50f * worldHeight));
                if (horiz > maxHorizShift + .25f || shift.GetZ() > maxUp + .25f || shift.GetZ() < -1.f)
                    return false;
            }

            // Final verification: immovable architecture must be completely clear
            // for bodies waking in place. Moderate sideways overlaps with adjacent
            // movable props are allowed and handled via temporary pair exclusion.
            const auto finalCenter = baseCenter + shift;
            const auto finalTransform = JPH::RMat44::sRotationTranslation(rotation, finalCenter);
            const auto finalBounds = shape->GetWorldSpaceBounds(finalTransform, JPH::Vec3::sReplicate(1));
            if (!liftingTarget)
            {
                JPH::CollideShapeSettings verify;
                verify.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
                JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
                world.GetNarrowPhaseQuery().CollideShape(shape, JPH::Vec3::sReplicate(1), finalTransform, verify,
                    finalCenter, hits, {}, ActivationObstacles(), JPH::IgnoreSingleBodyFilter(body->GetID()));
                for (const auto& hit : hits.mHits)
                {
                    if (isPlannedBody(hit.mBodyID2) || isQueuedAboveBody(next, hit.mBodyID2))
                        continue;
                    if (lifting && next > 0 && hit.mBodyID2 == mObjects.at(supports[0].ptr.mRef)->getPhysicsBody())
                        continue;
                    const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
                    if (!other)
                        continue;
                    if (!other->IsDynamic())
                    {
                        if (const auto* holder = mTaskScheduler->getUserPointer(other))
                        {
                            const auto np = holder->getPtr();
                            if (!np.isEmpty() && np.getClass().isItem(np) && canHoldObject(np))
                                continue;
                        }
                    }
                    const float vertical = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ();
                    const bool terrain = other->GetObjectLayer() == ObjectLayers::HEIGHTMAP && vertical < -.75f;
                    const bool movable = isMovableOther(other);
                    const float maxMovableOverlap = profile->type == Furnishing::Sack
                        ? std::min(16.f, .35f * std::max(thickness, horizExtent))
                        : std::min(8.5f, .45f * thickness);
                    if (movable && hit.mPenetrationDepth <= maxMovableOverlap)
                        continue;
                    if (!movable && other->GetObjectLayer() == ObjectLayers::RIGID_SURFACE)
                    {
                        JPH::SubShapeID remainder;
                        const auto* leaf = other->GetShape()->GetLeafShape(hit.mSubShapeID2, remainder);
                        if (leaf && leaf->GetSubType() == JPH::EShapeSubType::Mesh
                            && PhysicsSystemHelpers::getSurfaceSide(
                                   static_cast<const JPH::MeshShape&>(*leaf), remainder)
                                == PhysicsSystemHelpers::SurfaceSide::Back)
                            continue;
                    }
                    const float allow = terrain ? maxTerrainInset
                        : std::abs(vertical) < .85f ? std::min(1.25f, settle)
                                                    : settle;
                    if (hit.mPenetrationDepth > allow && finalBounds.Overlaps(other->GetWorldSpaceBounds()))
                        return false;
                }
            }
            if (!(lifting && next == 0))
            {
                const PlannedShape candidate{ JPH::TransformedShape(finalCenter, rotation, shape, body->GetID()),
                    finalBounds, body->GetID(), settle, shift.GetZ() };
                for (const auto& previous : planned)
                    if (candidate.overlaps(previous))
                        return false;
                planned.push_back(candidate);
            }
            supports[next].shift = (lifting && next == 0) ? osg::Vec3f() : Misc::Convert::toOsg(shift);
        }
        return true;
    }

    void PhysicsSystem::activateSceneryStack(const std::vector<SceneryActivation>& supports)
    {
        std::vector<Object*> activated;
        activated.reserve(supports.size());
        for (const auto& entry : supports)
        {
            const auto& object = mObjects.at(entry.ptr.mRef);
            const float mass = object->sceneryLoad().mass;
            if (!(mass > 0.f))
                continue;
            if (!object->isDynamic())
            {
                mStaticSceneryRefs.erase(entry.ptr.mRef);
                mTaskScheduler->addSleepingProp(
                    object, {}, mass, std::nullopt, Misc::Convert::toJolt<JPH::Vec3>(entry.shift));
                activated.push_back(object.get());
            }
            else if (object->getDynamicMass() != mass && object->getCollisionObject()->IsDynamic())
                object->restoreDynamicProperties(mass);
        }
        // Exclude only residual SIDEWAYS initial overlaps against neighboring
        // movable props (never fixed architecture and never any body supporting
        // this object from below). Group all hits per neighbor body first so an
        // edge/rim contact on a table, shelf or lower crate can never disable
        // its vertical support surface.
        const auto& world = mTaskScheduler->world();
        for (auto* object : activated)
        {
            const std::array<const JPH::Body*, 2> parts{ object->getCollisionObject(), object->getSackTip() };
            for (const auto* part : parts)
            {
                if (!part)
                    continue;
                const auto partBounds = part->GetWorldSpaceBounds();
                JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
                JPH::CollideShapeSettings settings;
                settings.mMaxSeparationDistance = 2.f;
                settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
                world.GetNarrowPhaseQuery().CollideShape(part->GetShape(), JPH::Vec3::sReplicate(1),
                    part->GetCenterOfMassTransform(), settings, part->GetCenterOfMassPosition(), hits, {},
                    ActivationObstacles(), JPH::IgnoreSingleBodyFilter(part->GetID()));
                struct NeighborState
                {
                    const JPH::Body* body = nullptr;
                    bool deepSide = false;
                    bool supportsBelow = false;
                };
                std::vector<NeighborState> neighbors;
                for (const auto& hit : hits.mHits)
                {
                    const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
                    if (!other || other == parts[0] || other == parts[1])
                        continue;
                    auto it = std::find_if(neighbors.begin(), neighbors.end(),
                        [other](const NeighborState& n) { return n.body == other; });
                    if (it == neighbors.end())
                    {
                        neighbors.push_back({ other, false, false });
                        it = neighbors.end() - 1;
                    }
                    const float vertical = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ();
                    if (std::abs(vertical) > .25f)
                        it->supportsBelow = true;
                    if (hit.mPenetrationDepth > .85f)
                        it->deepSide = true;
                }
                for (const auto& n : neighbors)
                {
                    const auto* other = n.body;
                    // A static weapon/arrow embedded in the crate (including
                    // into its top or side) must not violently depenetrate it
                    // on the first physics step before updateWallPins() runs.
                    if (!other->IsDynamic() && n.deepSide)
                    {
                        if (const auto* holder = mTaskScheduler->getUserPointer(other))
                        {
                            const auto np = holder->getPtr();
                            if (!np.isEmpty() && np.getType() == ESM::Weapon::sRecordId)
                            {
                                mTaskScheduler->excludeInitialOverlap(*part, *other);
                                continue;
                            }
                        }
                    }
                    if (!n.deepSide || n.supportsBelow)
                        continue;
                    // Never exclude a body stacked above or below this prop
                    // (e.g. a table, shelf, crate or chest resting on it).
                    const auto otherBounds = other->GetWorldSpaceBounds();
                    const auto pc = partBounds.GetCenter();
                    const auto oc = otherBounds.GetCenter();
                    const bool partOverOther = pc.GetX() >= otherBounds.mMin.GetX() - 2.f
                        && pc.GetX() <= otherBounds.mMax.GetX() + 2.f
                        && pc.GetY() >= otherBounds.mMin.GetY() - 2.f
                        && pc.GetY() <= otherBounds.mMax.GetY() + 2.f;
                    const bool otherOverPart = oc.GetX() >= partBounds.mMin.GetX() - 2.f
                        && oc.GetX() <= partBounds.mMax.GetX() + 2.f
                        && oc.GetY() >= partBounds.mMin.GetY() - 2.f
                        && oc.GetY() <= partBounds.mMax.GetY() + 2.f;
                    if (partOverOther || otherOverPart)
                        continue;
                    bool movable = other->IsDynamic();
                    if (!movable)
                        if (const auto* holder = mTaskScheduler->getUserPointer(other))
                        {
                            const auto np = holder->getPtr();
                            movable = !np.isEmpty() && getSceneryMass(np) > 0.f;
                        }
                    if (!movable)
                        continue;
                    mTaskScheduler->excludeInitialOverlap(*part, *other);
                }
            }
        }
    }

    std::vector<MWWorld::Ptr> PhysicsSystem::getSceneryImpacts(float duration) const
    {
        if (mStaticSceneryRefs.empty() || !mTaskScheduler->hasTrackedDynamics())
            return {};

        // Only a body on an actual collision course can convert a fixed
        // furnishing. An AABB overlap alone wakes neighbouring shelves through
        // walls and makes idle clutter consume simulation time.
        const auto& world = mTaskScheduler->world();
        thread_local JPH::BodyIDVector active;
        active.clear();
        world.GetActiveBodies(JPH::EBodyType::RigidBody, active);
        if (active.empty())
            return {};

        const float dt = std::clamp(duration, 1.f / 60.f, .08f);
        struct FastBodyEntry
        {
            const JPH::Body* body;
            JPH::Vec3 motion;
            JPH::Vec3 disp;
            JPH::AABox swept;
        };
        thread_local std::vector<FastBodyEntry> fastBodies;
        fastBodies.clear();
        JPH::AABox activeUnion;
        float sumFastVolume = 0.f;
        const auto& lockInterface = world.GetBodyLockInterfaceNoLock();
        for (const auto& id : active)
        {
            const auto* body = lockInterface.TryGetBody(id);
            if (!body || !body->IsDynamic())
                continue;
            const auto layer = body->GetObjectLayer();
            if (layer != ObjectLayers::PROP && layer != ObjectLayers::FURNITURE && layer != ObjectLayers::RAGDOLL)
                continue;
            const auto motion = body->GetLinearVelocity();
            const auto invMass = body->GetMotionProperties()->GetInverseMass();
            if (motion.LengthSq()
                < JPH::Square(std::max(layer == ObjectLayers::RAGDOLL ? 115.f : 34.f, invMass * 120.f)))
                continue;
            const JPH::Vec3 disp = motion * dt;
            JPH::AABox swept = body->GetWorldSpaceBounds();
            JPH::AABox endBox = swept;
            endBox.Translate(disp);
            swept.Encapsulate(endBox);
            activeUnion.Encapsulate(swept);
            sumFastVolume += swept.GetVolume();
            fastBodies.push_back({ body, motion, disp, swept });
        }
        if (fastBodies.empty())
            return {};

        // Collect live unpromoted static scenery overlapping fast bodies' union AABB once per frame
        // when bodies are clustered, or fall back to per-body broadphase when dispersed to avoid
        // O(F * S) cross-scans across unrelated scenery.
        struct StaticSceneryEntry
        {
            JPH::uint32 rawId;
            JPH::AABox bounds;
        };
        thread_local JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> nearby;
        thread_local std::vector<StaticSceneryEntry> staticScenery;
        thread_local std::vector<JPH::uint32> candidateIds;
        staticScenery.clear();

        const JPH::SpecifiedBroadPhaseLayerFilter worldLayerFilter(BroadPhaseLayers::WORLD);
        const FixedScenery fixedSceneryFilter{};
        const auto& broadPhase = world.GetBroadPhaseQuery();

        const auto isStaticSceneryBody = [&](const JPH::Body* staticBody) -> bool {
            if (!staticBody || staticBody->IsDynamic())
                return false;
            const auto layer = staticBody->GetObjectLayer();
            if (layer != ObjectLayers::WORLD && layer != ObjectLayers::RIGID_SURFACE)
                return false;
            const auto* holder = mTaskScheduler->getUserPointer(staticBody);
            if (!holder)
                return false;
            const auto* ref = holder->getPtr().mRef;
            if (!mStaticSceneryRefs.contains(ref))
                return false;
            const auto found = mObjects.find(ref);
            return found != mObjects.end() && found->second && found->second->getCollisionObject() == staticBody
                && !found->second->isDynamic() && found->second->getScenery() != nullptr;
        };

        const float unionVolume = activeUnion.GetVolume();
        const bool useUnionQuery = fastBodies.size() <= 1
            || unionVolume <= std::max(sumFastVolume * 8.f, 256.f * 256.f * 256.f);

        if (useUnionQuery)
        {
            nearby.Reset();
            broadPhase.CollideAABox(activeUnion, nearby, worldLayerFilter, fixedSceneryFilter);
            for (const auto& id : nearby.mHits)
            {
                const auto* staticBody = lockInterface.TryGetBody(id);
                if (!isStaticSceneryBody(staticBody))
                    continue;
                const JPH::AABox bounds = staticBody->GetWorldSpaceBounds();
                if (!bounds.Overlaps(activeUnion))
                    continue;
                staticScenery.push_back({ id.GetIndexAndSequenceNumber(), bounds });
            }
            if (staticScenery.empty())
                return {};
        }

        std::vector<MWWorld::Ptr> result;
        struct Candidates final : JPH::BodyFilter
        {
            const std::vector<JPH::uint32>& mCandidateIds;

            explicit Candidates(const std::vector<JPH::uint32>& candidateIds)
                : mCandidateIds(candidateIds)
            {
            }
            bool contains(const JPH::BodyID& bodyID) const
            {
                const JPH::uint32 raw = bodyID.GetIndexAndSequenceNumber();
                if (mCandidateIds.size() <= 16)
                    return std::find(mCandidateIds.begin(), mCandidateIds.end(), raw) != mCandidateIds.end();
                return std::binary_search(mCandidateIds.begin(), mCandidateIds.end(), raw);
            }
            bool ShouldCollide(const JPH::BodyID& bodyID) const override { return contains(bodyID); }
            bool ShouldCollideLocked(const JPH::Body& body) const override { return contains(body.GetID()); }
        };

        const auto& narrowPhase = world.GetNarrowPhaseQuery();
        JPH::ShapeCastSettings settings;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        for (const auto& fb : fastBodies)
        {
            candidateIds.clear();
            if (useUnionQuery)
            {
                for (const auto& sc : staticScenery)
                    if (fb.swept.Overlaps(sc.bounds))
                        candidateIds.push_back(sc.rawId);
            }
            else
            {
                nearby.Reset();
                broadPhase.CollideAABox(fb.swept, nearby, worldLayerFilter, fixedSceneryFilter);
                for (const auto& id : nearby.mHits)
                {
                    const auto* staticBody = lockInterface.TryGetBody(id);
                    if (isStaticSceneryBody(staticBody) && fb.swept.Overlaps(staticBody->GetWorldSpaceBounds()))
                        candidateIds.push_back(id.GetIndexAndSequenceNumber());
                }
            }
            if (candidateIds.empty())
                continue;
            if (candidateIds.size() > 16)
                std::sort(candidateIds.begin(), candidateIds.end());

            const auto* body = fb.body;
            const Candidates filter(candidateIds);
            JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hits;
            const JPH::RShapeCast cast(
                body->GetShape(), JPH::Vec3::sReplicate(1), body->GetCenterOfMassTransform(), fb.disp);
            narrowPhase.CastShape(cast, settings, body->GetCenterOfMassPosition(), hits, worldLayerFilter, {}, filter);
            if (!hits.HadHit() || hits.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).Dot(fb.motion) < 20.f)
                continue;
            const auto* other = lockInterface.TryGetBody(hits.mHit.mBodyID2);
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
