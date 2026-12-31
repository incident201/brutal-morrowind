#include "mtphysics.hpp"

#include "dynamics.hpp"
#include "joltfilters.hpp"
#include "joltlisteners.hpp"
#include "object.hpp"
#include "ragdollenhancement.hpp"
#include "scenery.hpp"

#include "../mwmechanics/combat.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/surfacematerial.hpp"

#include <components/esm3/releasedequipmentstate.hpp>
#include <components/misc/convert.hpp>
#include <components/settings/values.hpp>
#include <components/physicshelpers/rigidsurface.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <future>
#include <stdexcept>

namespace MWPhysics
{
    namespace
    {
        // Only a front-face crossing of a fixed supporting surface counts. A ray
        // starting inside a solid is ambiguous, as is a hit against a moving door.
        bool crossesFloor(const JPH::PhysicsSystem& world, JPH::RVec3Arg from, JPH::Vec3Arg travel, JPH::Vec3& normal)
        {
            if (travel.GetZ() >= 0.f)
                return false;
            const JPH::RRayCast ray(from, travel);
            // Open scenery has coincident triangles of opposite winding. Reject
            // back faces during the cast, before one can win a closest-hit tie.
            JPH::RayCastSettings settings;
            settings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
            JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
            world.GetNarrowPhaseQuery().CastRay(
                ray, settings, collector, JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::WORLD), FixedScenery{});
            if (!collector.HadHit())
                return false;
            const auto& hit = collector.mHit;
            if (hit.mFraction <= 0.f || hit.mFraction >= 1.f)
                return false;
            const auto* floor = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID);
            if (!floor || !floor->IsStatic() || floor->IsSensor() || floor->GetObjectLayer() == ObjectLayers::DOOR)
                return false;
            normal = floor->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, ray.GetPointOnRay(hit.mFraction));
            return normal.GetZ() >= .5f && normal.Dot(travel) < 0.f;
        }
    }

    static bool hasThinShape(const JPH::Body& body)
    {
        const auto* shape = body.GetShape();
        const float radius = shape->GetInnerRadius();
        return radius > 0.f && radius <= 2.f && shape->GetLocalBounds().GetExtent().ReduceMax() >= 4.f * radius;
    }

    bool ThinPropSweep::isThinProp(const JPH::Body& body)
    {
        return body.GetObjectLayer() == ObjectLayers::PROP && body.IsDynamic() && hasThinShape(body);
    }

    bool ThinPropSweep::applies(const JPH::Body& body)
    {
        return body.IsActive() && isThinProp(body);
    }

    bool ThinPropSweep::recoverFloorCrossing(JPH::PhysicsSystem& world) const
    {
        if (!body->IsActive())
            return false;
        // An impact can accelerate a stationary blade during the solver step.
        // Check the actual displacement even if the predicted sweep was short.
        const JPH::Vec3 travel(body->GetCenterOfMassPosition() - center);
        JPH::Vec3 normal;
        if (!crossesFloor(world, center, travel, normal))
            return false;

        // Roll back only this step. Keep the tangential motion and spin so the
        // solver can settle the object on the next step, including on slopes.
        const auto position = center - rotation * body->GetShape()->GetCenterOfMass();
        const auto velocity = body->GetLinearVelocity();
        auto& bodies = world.GetBodyInterfaceNoLock();
        bodies.SetPositionRotationAndVelocity(body->GetID(), position, rotation,
            velocity - normal * std::min(0.f, velocity.Dot(normal)), body->GetAngularVelocity());
        bodies.InvalidateContactCache(body->GetID());
        return true;
    }

    int propCollisionSteps(
        const JPH::PhysicsSystem& world, const JPH::Body& body, float dt, int currentSteps, int stepCap)
    {
        if (!body.IsActive() || !body.IsDynamic() || currentSteps >= stepCap)
            return currentSteps;

        // A crate's own inner radius says nothing about a small item or
        // limb caught between it and the floor. Escalate substeps only when
        // the furniture actually closes on a thinner target underneath it
        // faster than that target's thickness (ignoring co-falling neighbours
        // and bulky targets whose own radius already prevents tunneling).
        constexpr float supportTravel = 3.f;
        const auto bodyVel = body.GetLinearVelocity();
        const auto displacement = bodyVel * dt;
        if (body.GetObjectLayer() == ObjectLayers::FURNITURE && -displacement.GetZ() > supportTravel * currentSteps)
        {
            struct Supports final : JPH::ObjectLayerFilter
            {
                bool ShouldCollide(JPH::ObjectLayer layer) const override
                {
                    return layer == ObjectLayers::RAGDOLL || layer == ObjectLayers::PROP;
                }
            };
            const float specDist = world.GetPhysicsSettings().mSpeculativeContactDistance;
            const auto bodyBounds = body.GetWorldSpaceBounds();
            auto swept = bodyBounds;
            auto end = swept;
            end.Translate(displacement);
            swept.Encapsulate(end);
            swept.ExpandBy(JPH::Vec3::sReplicate(specDist));
            JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> targets;
            world.GetBroadPhaseQuery().CollideAABox(
                swept, targets, JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING), Supports());
            const auto& noLock = world.GetBodyLockInterfaceNoLock();
            for (const JPH::BodyID& targetId : targets.mHits)
            {
                if (targetId == body.GetID())
                    continue;
                const JPH::Body* target = noLock.TryGetBody(targetId);
                if (!target || !target->IsDynamic())
                    continue;
                const auto targetVel = target->GetLinearVelocity();
                const float relClosingZ = (targetVel.GetZ() - bodyVel.GetZ()) * dt;
                if (relClosingZ <= supportTravel * currentSteps)
                    continue;
                const auto targetBounds = target->GetWorldSpaceBounds();
                const auto relDisp = (bodyVel - targetVel) * dt;
                auto relSwept = bodyBounds;
                auto relEnd = bodyBounds;
                relEnd.Translate(relDisp);
                relSwept.Encapsulate(relEnd);
                relSwept.ExpandBy(JPH::Vec3::sReplicate(specDist));
                if (!relSwept.Overlaps(targetBounds))
                    continue;
                const float targetSafeTravel = std::max(supportTravel, 1.5f * target->GetShape()->GetInnerRadius());
                if (relClosingZ > targetSafeTravel * currentSteps)
                {
                    currentSteps = std::min(stepCap, static_cast<int>(std::ceil(relClosingZ / targetSafeTravel)));
                    if (currentSteps >= stepCap)
                        break;
                }
            }
        }

        // A fast open-basin compound prop (platter/plate/bowl) has thin perimeter
        // rims that LinearCast's COM sphere does not sweep. Subdivide when moving
        // fast past nearby small props so the rim wall cannot discretely tunnel
        // through rings or amulets seated inside the basin.
        const auto* shape = body.GetShape();
        const float horizTravel = std::hypot(displacement.GetX(), displacement.GetY());
        if (body.GetObjectLayer() == ObjectLayers::PROP
            && shape->GetSubType() == JPH::EShapeSubType::StaticCompound
            && horizTravel > 2.f * currentSteps)
        {
            const auto localSize = shape->GetLocalBounds().GetSize();
            if (localSize.GetZ() <= std::max(localSize.GetX(), localSize.GetY()) * 1.15f)
            {
                struct NearbyProps final : JPH::ObjectLayerFilter
                {
                    bool ShouldCollide(JPH::ObjectLayer layer) const override { return layer == ObjectLayers::PROP; }
                };
                const float specDist = world.GetPhysicsSettings().mSpeculativeContactDistance;
                const auto bodyBounds = body.GetWorldSpaceBounds();
                auto swept = bodyBounds;
                auto end = swept;
                end.Translate(displacement);
                swept.Encapsulate(end);
                swept.ExpandBy(JPH::Vec3::sReplicate(specDist + 1.f));
                JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> targets;
                world.GetBroadPhaseQuery().CollideAABox(
                    swept, targets, JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING), NearbyProps());
                const auto& noLock = world.GetBodyLockInterfaceNoLock();
                for (const JPH::BodyID& targetId : targets.mHits)
                {
                    if (targetId == body.GetID())
                        continue;
                    const JPH::Body* target = noLock.TryGetBody(targetId);
                    if (!target || !target->IsDynamic())
                        continue;
                    const auto targetVel = target->GetLinearVelocity();
                    const float relHoriz = std::hypot((bodyVel.GetX() - targetVel.GetX()) * dt,
                        (bodyVel.GetY() - targetVel.GetY()) * dt);
                    const float safeStep = std::max(1.5f, 1.5f * target->GetShape()->GetInnerRadius());
                    if (relHoriz <= safeStep * currentSteps)
                        continue;
                    const auto targetBounds = target->GetWorldSpaceBounds();
                    const auto relDisp = (bodyVel - targetVel) * dt;
                    auto relSwept = bodyBounds;
                    auto relEnd = bodyBounds;
                    relEnd.Translate(relDisp);
                    relSwept.Encapsulate(relEnd);
                    relSwept.ExpandBy(JPH::Vec3::sReplicate(specDist + 1.f));
                    if (!relSwept.Overlaps(targetBounds))
                        continue;
                    currentSteps = std::min(stepCap, static_cast<int>(std::ceil(relHoriz / safeStep)));
                    if (currentSteps >= stepCap)
                        break;
                }
            }
        }

        // A fast prop can start spinning on first impact or be kicked downward into
        // a single-sided heightfield. Subdivide whenever its centre would cross a
        // floor in this step, respecting the world cap.
        const float diameter = 2.f * shape->GetInnerRadius();
        if (diameter > 0.f && -displacement.GetZ() > diameter * currentSteps
            && body.GetObjectLayer() == ObjectLayers::PROP)
        {
            JPH::Vec3 normal;
            if (crossesFloor(world, body.GetCenterOfMassPosition(), displacement, normal))
            {
                const float travel = -normal.Dot(displacement);
                if (travel >= diameter * stepCap)
                    return stepCap;
                currentSteps = std::max(currentSteps, static_cast<int>(std::ceil(travel / diameter)));
            }
        }

        // LinearCast rotates first. Check the rotational reach of the tips separately.
        const float covered = diameter * currentSteps;
        const auto turn = body.GetAngularVelocity() * dt;
        const auto bounds = shape->GetLocalBounds();
        const auto corner = JPH::Vec3::sMax(bounds.mMin.Abs(), bounds.mMax.Abs());
        if (turn.LengthSq() * corner.LengthSq() <= covered * covered)
            return currentSteps;

        // Spinning about a shaft's own axis moves its tips very little.
        // Test the corners in local space. Opposite corners have equal speed.
        const auto local = body.GetRotation().Conjugated() * turn;
        const auto arc = [&](JPH::Vec3Arg r) { return local.Cross(r).LengthSq(); };
        const float arcSq = std::max({ arc(corner), arc(corner * JPH::Vec3(-1, 1, 1)),
            arc(corner * JPH::Vec3(1, -1, 1)), arc(corner * JPH::Vec3(1, 1, -1)) });
        if (arcSq <= covered * covered)
            return currentSteps;

        // Pay for extra world steps only near contact or within rotational reach.
        const auto& physics = world.GetPhysicsSettings();
        JPH::CollideShapeSettings settings;
        settings.mMaxSeparationDistance = physics.mSpeculativeContactDistance + physics.mPenetrationSlop + std::sqrt(arcSq);
        settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
        const auto layer = body.GetObjectLayer();
        JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> hits;
        world.GetNarrowPhaseQuery().CollideShape(shape, JPH::Vec3::sReplicate(1), body.GetCenterOfMassTransform(),
            settings, body.GetCenterOfMassPosition(), hits, world.GetDefaultBroadPhaseLayerFilter(layer),
            world.GetDefaultLayerFilter(layer), JPH::IgnoreSingleBodyFilter(body.GetID()));
        if (!hits.HadHit())
            return currentSteps;
        if (arcSq >= JPH::Square(diameter * stepCap))
            return stepCap;
        return std::min(stepCap, static_cast<int>(std::ceil(std::sqrt(arcSq) / diameter)));
    }

    void PhysicsTaskScheduler::setWater(bool enabled, float height)
    {
        mWaterHeight = height;
        mWaterEnabled = enabled;
    }

    void PhysicsTaskScheduler::applyWaterToDynamicProps(float dt)
    {
        if (!mWaterEnabled)
        {
            for (const auto& [body, normal] : mSheetBodies)
                if (body->IsActive())
                    applySheetAirForces(*body, normal, dt);
            return;
        }
        for (const auto& [body, prop] : mDynamicTransforms)
        {
            if (body->GetObjectLayer() == ObjectLayers::FURNITURE)
            {
                // Either section of a hinged sack can hang below the waterline on its own.
                const auto apply = [&](JPH::Body& part) {
                    if (part.IsActive() && part.GetWorldSpaceBounds().mMin.GetZ() < mWaterHeight)
                        applyWaterForces(part, mWaterHeight, prop.waterDensity, mWorld.GetGravity(), dt, 1.35f, .4f);
                };
                apply(*body);
                if (auto* tip = static_cast<Object*>(getUserPointer(body))->getSackTip())
                    apply(*tip);
                continue;
            }
            if (!body->IsActive())
                continue;
            if (body->GetWorldSpaceBounds().mMin.GetZ() < mWaterHeight)
                applyWaterForces(*body, mWaterHeight, prop.waterDensity, mWorld.GetGravity(), dt);
            else if (prop.isSheet)
            {
                applySheetAirForces(*body, prop.sheetNormal, dt);
            }
        }
    }

    namespace
    {
        float loadedDensity(const Object& object)
        {
            const auto* profile = object.getScenery();
            const float scale = object.getPtr().getCellRef().getScale();
            if (!std::isfinite(scale) || scale <= 1e-4f)
                return profile->density;
            const float volumeScale = scale * scale * scale;
            const float cargo = std::max(0.f, object.getDynamicMass() - std::max(.5f, profile->mass * volumeScale));
            // Inventory changes the mass but not the displaced volume. Let Jolt
            // integrate the submerged portion of the actual scaled shape.
            return profile->density + cargo / std::max(.00001f, profile->displacedMass * volumeScale);
        }
    }

    void PhysicsTaskScheduler::trackDynamicProp(const Object& object, JPH::Body* body)
    {
        const auto& ptr = object.getPtr();
        const auto modelView = ptr.isEmpty() ? VFS::Path::NormalizedView{} : ptr.getClass().getModel(ptr);
        const float density = object.getScenery() ? loadedDensity(object) : MWWorld::propWaterDensity(
            modelView.empty() ? std::string_view{} : modelView.value(),
            ptr.isEmpty() ? std::string{} : ptr.getCellRef().getRefId().toString());
        mDynamicTransforms.insert_or_assign(
            body, DynamicProp{ DynamicTransformHistory(body->GetCenterOfMassTransform()), density,
                      hasThinShape(*body), object.isSheet(), object.getSheetNormal() });
        std::erase_if(mSheetBodies, [body](const auto& entry) { return entry.first == body; });
        if (object.isSheet())
            mSheetBodies.emplace_back(body, object.getSheetNormal());
        mHasUnsettledHistory = true;
    }

    void PhysicsTaskScheduler::resetDynamicObjectHistory(const Object& object)
    {
        auto* body = object.getCollisionObject();
        if (auto it = mDynamicTransforms.find(body); it != mDynamicTransforms.end())
        {
            it->second.publishedSleep = false;
            // A script may have changed the scale of a sleeping container or
            // static. Re-read its mass on the main thread, after the new
            // collision shape has been installed.
            it->second.refreshLoad = true;
            it->second.thinShape = hasThinShape(*body);
            it->second.history.reset(body->GetCenterOfMassTransform());
            it->second.wallOffset = JPH::Vec3::sZero();
        }
    }

    JPH::Vec3 authoredWallOffset(const JPH::PhysicsSystem& world, const JPH::Body& body,
        const std::optional<osg::Vec3f>& roomHint)
    {
        // Some vanilla items straddle a single-sided wall even in their
        // authored pose. A sweep starting behind that triangle cannot catch
        // it. Use its original winding, not the closest exit of the overlap.
        const auto origin = body.GetCenterOfMassPosition();
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
        JPH::CollideShapeSettings settings;
        settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
        world.GetNarrowPhaseQuery().CollideShape(body.GetShape(), JPH::Vec3::sReplicate(1),
            body.GetCenterOfMassTransform(), settings, origin, hits,
            JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::WORLD),
            FixedScenery());

        JPH::Vec3 shift = JPH::Vec3::sZero();
        for (const auto& hit : hits.mHits)
        {
            const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
            if (!other || hit.mPenetrationDepth <= 0.f)
                continue;
            JPH::SubShapeID remainder;
            const auto* leaf = other->GetShape()->GetLeafShape(hit.mSubShapeID2, remainder);
            if (!leaf || leaf->GetSubType() != JPH::EShapeSubType::Mesh)
                continue;
            if (other->GetObjectLayer() == ObjectLayers::RIGID_SURFACE
                && PhysicsSystemHelpers::getSurfaceSide(static_cast<const JPH::MeshShape&>(*leaf), remainder)
                    == PhysicsSystemHelpers::SurfaceSide::Back)
                continue;
            const auto point = origin + hit.mContactPointOn2;
            const auto normal = other->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, point);
            if (std::abs(normal.GetZ()) > .3f)
                continue;
            if (roomHint && normal.Dot(JPH::Vec3(Misc::Convert::toJolt<JPH::RVec3>(*roomHint) - point)) < -1.f)
                continue;
            const auto rotation = JPH::Quat::sFromTo(normal, JPH::Vec3::sAxisZ()) * body.GetRotation();
            const auto support = shapeBottom(*body.GetShape(),
                JPH::RMat44::sRotationTranslation(rotation, JPH::RVec3::sZero()));
            const float distance = normal.Dot(hit.mContactPointOn2 - shift) - support;
            if (distance > 0.f)
                shift += normal * (distance + .05f);
        }
        return shift;
    }

    JPH::Vec3 authoredFloorOffset(const JPH::PhysicsSystem& world, const JPH::Body& body)
    {
        if (body.GetObjectLayer() != ObjectLayers::PROP)
            return JPH::Vec3::sZero();
        const auto* shape = body.GetShape();
        const auto localBounds = shape->GetLocalBounds();
        const auto worldBounds = body.GetWorldSpaceBounds();
        if (!localBounds.IsValid() || !worldBounds.IsValid())
            return JPH::Vec3::sZero();

        struct HeightmapOnly final : JPH::ObjectLayerFilter
        {
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                return layer == ObjectLayers::HEIGHTMAP;
            }
        };
        struct StaticMeshFloor final : JPH::ObjectLayerFilter
        {
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                return layer == ObjectLayers::WORLD || layer == ObjectLayers::RIGID_SURFACE;
            }
        };

        const auto& narrow = world.GetNarrowPhaseQuery();
        const auto& noLock = world.GetBodyLockInterfaceNoLock();
        const JPH::SpecifiedBroadPhaseLayerFilter worldBroad(BroadPhaseLayers::WORLD);
        const auto comTransform = body.GetCenterOfMassTransform();

        float maxLift = 0.f;

        // 1. Single-sided terrain heightfield: test the actual oriented shape corners so
        //    an uphill tip buried beneath a slope is lifted out cleanly without pulling
        //    leaning items upward toward unrelated ground.
        JPH::RayCastSettings raySettings;
        raySettings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
        const JPH::Vec3 localCenter = localBounds.GetCenter();
        const std::array<JPH::Vec3, 9> localSamples = {
            JPH::Vec3(localCenter.GetX(), localCenter.GetY(), localBounds.mMin.GetZ()),
            JPH::Vec3(localBounds.mMin.GetX(), localBounds.mMin.GetY(), localBounds.mMin.GetZ()),
            JPH::Vec3(localBounds.mMax.GetX(), localBounds.mMin.GetY(), localBounds.mMin.GetZ()),
            JPH::Vec3(localBounds.mMin.GetX(), localBounds.mMax.GetY(), localBounds.mMin.GetZ()),
            JPH::Vec3(localBounds.mMax.GetX(), localBounds.mMax.GetY(), localBounds.mMin.GetZ()),
            JPH::Vec3(localBounds.mMin.GetX(), localBounds.mMin.GetY(), localBounds.mMax.GetZ()),
            JPH::Vec3(localBounds.mMax.GetX(), localBounds.mMin.GetY(), localBounds.mMax.GetZ()),
            JPH::Vec3(localBounds.mMin.GetX(), localBounds.mMax.GetY(), localBounds.mMax.GetZ()),
            JPH::Vec3(localBounds.mMax.GetX(), localBounds.mMax.GetY(), localBounds.mMax.GetZ()),
        };
        const float terrainTop = worldBounds.mMax.GetZ() + 48.f;
        const float terrainBottom = worldBounds.mMin.GetZ() - 1.f;
        const float terrainSpan = terrainTop - terrainBottom;
        for (const JPH::Vec3& localP : localSamples)
        {
            const JPH::RVec3 worldP = comTransform * localP;
            const float sampleZ = static_cast<float>(worldP.GetZ());
            const JPH::RRayCast ray(
                JPH::RVec3(worldP.GetX(), worldP.GetY(), terrainTop), JPH::Vec3(0.f, 0.f, -terrainSpan));
            JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> hit;
            narrow.CastRay(ray, raySettings, hit, worldBroad, HeightmapOnly{});
            if (!hit.HadHit() || hit.mHit.mFraction <= 0.f || hit.mHit.mFraction >= 1.f)
                continue;
            const auto* floor = noLock.TryGetBody(hit.mHit.mBodyID);
            if (!floor || !floor->IsStatic() || floor->IsSensor())
                continue;
            const auto point = ray.GetPointOnRay(hit.mHit.mFraction);
            const auto normal = floor->GetWorldSpaceSurfaceNormal(hit.mHit.mSubShapeID2, point);
            if (normal.GetZ() < 0.5f)
                continue;
            const float floorZ = static_cast<float>(point.GetZ());
            const float deficit = floorZ - sampleZ;
            if (deficit <= 0.05f || deficit + 0.25f <= maxLift)
                continue;
            // Do not lift out of an exterior structure that intentionally sits beneath terrain.
            if (floorZ > worldBounds.mMax.GetZ() + 0.5f)
            {
                JPH::RayCastSettings blockerSettings;
                blockerSettings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
                JPH::AnyHitCollisionCollector<JPH::CastRayCollector> blocker;
                const JPH::RRayCast upRay(JPH::RVec3(worldP.GetX(), worldP.GetY(), worldBounds.mMax.GetZ()),
                    JPH::Vec3(0.f, 0.f, floorZ - worldBounds.mMax.GetZ()));
                narrow.CastRay(upRay, blockerSettings, blocker, worldBroad, StaticMeshFloor{});
                if (blocker.HadHit())
                    continue;
            }
            maxLift = std::max(maxLift, deficit + 0.25f);
        }

        // 2. Static mesh floors: use actual shape overlap so empty AABB corners beside
        //    nearby furniture or overhead shelves never cause false upward pops.
        const auto origin = body.GetCenterOfMassPosition();
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
        JPH::CollideShapeSettings settings;
        settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
        narrow.CollideShape(
            shape, JPH::Vec3::sReplicate(1), comTransform, settings, origin, hits, worldBroad, StaticMeshFloor{});
        const float supportZ = shapeBottom(*shape, comTransform);
        const float maxMeshLift = std::min(16.f, worldBounds.GetSize().GetZ() + 2.f);
        for (const auto& hit : hits.mHits)
        {
            const auto* other = noLock.TryGetBody(hit.mBodyID2);
            if (!other || !other->IsStatic() || other->IsSensor() || hit.mPenetrationDepth <= 0.f)
                continue;
            JPH::SubShapeID remainder;
            const auto* leaf = other->GetShape()->GetLeafShape(hit.mSubShapeID2, remainder);
            if (!leaf || leaf->GetSubType() != JPH::EShapeSubType::Mesh)
                continue;
            if (other->GetObjectLayer() == ObjectLayers::RIGID_SURFACE
                && PhysicsSystemHelpers::getSurfaceSide(static_cast<const JPH::MeshShape&>(*leaf), remainder)
                    == PhysicsSystemHelpers::SurfaceSide::Back)
                continue;
            const auto point = origin + hit.mContactPointOn2;
            const auto normal = other->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, point);
            if (normal.GetZ() < 0.5f)
                continue;
            const float deficit = static_cast<float>(point.GetZ()) - supportZ;
            if (deficit > 0.05f && deficit <= maxMeshLift)
                maxLift = std::max(maxLift, deficit + 0.15f);
        }

        return maxLift > 0.f ? JPH::Vec3(0.f, 0.f, maxLift) : JPH::Vec3::sZero();
    }

    void PhysicsTaskScheduler::placeWakingProp(JPH::Body& body, DynamicProp& prop)
    {
        if (prop.wallOffset.IsNearZero())
            return;
        const auto delta = JPH::Vec3(body.GetCenterOfMassPosition() - prop.history.current().GetTranslation());
        const auto normal = prop.wallOffset.Normalized();
        const float distance = normal.Dot(prop.wallOffset - delta);
        if (distance > 0.f)
        {
            bodies().SetPosition(body.GetID(), body.GetPosition() + normal * distance, JPH::EActivation::DontActivate);
            if (normal.GetZ() > 0.5f)
            {
                const auto vel = body.GetLinearVelocity();
                if (vel.GetZ() < 0.f)
                    bodies().SetLinearVelocity(body.GetID(), JPH::Vec3(vel.GetX(), vel.GetY(), 0.f));
            }
            bodies().InvalidateContactCache(body.GetID());
        }
        prop.publishedSleep = false;
        prop.history.reset(body.GetCenterOfMassTransform());
        prop.wallOffset = JPH::Vec3::sZero();
    }

    osg::Vec3f PhysicsTaskScheduler::applyObjectImpulse(const std::shared_ptr<Object>& object,
        const osg::Vec3f& impulse, float mass, const std::optional<osg::Vec3f>& contactOrigin,
        const std::vector<osg::Vec3f>& vertices, const JPH::Body* owner)
    {
        if (object->commitPositionChange())
            resetDynamicObjectHistory(*object);
        if (!object->isDynamic())
        {
            if (vertices.empty())
                object->makeDynamic(mass);
            else
                object->makeGrabbableDynamic(mass, vertices);
            auto* body = object->getCollisionObject();
            trackDynamicProp(*object, body);
            mDynamicTransforms.at(body).wallOffset
                = authoredWallOffset(mWorld, *body, contactOrigin) + authoredFloorOffset(mWorld, *body);
        }
        auto* body = object->getCollisionObject();
        const JPH::RVec3 beforePos = body->GetPosition();
        placeWakingProp(*body, mDynamicTransforms.at(body));
        const JPH::Vec3 appliedOffset = JPH::Vec3(body->GetPosition() - beforePos);
        wakePropsAbove(*body);
        if (const auto* tip = object->getSackTip())
            wakePropsAbove(*tip);
        object->applyDynamicImpulse(impulse, mass, contactOrigin);
        if (body && body->IsDynamic() && body->IsInBroadPhase())
        {
            auto* tip = object->getSackTip();
            std::erase_if(mFlyingObjects, [body, tip](const auto& flight) {
                return flight.body == body
                    || std::find(flight.parts.begin(), flight.parts.end(), body) != flight.parts.end()
                    || (tip && std::find(flight.parts.begin(), flight.parts.end(), tip) != flight.parts.end());
            });
            if (owner)
            {
                float speedSq = body->GetLinearVelocity().LengthSq();
                if (tip && tip->IsDynamic())
                    speedSq = std::max(speedSq, tip->GetLinearVelocity().LengthSq());
                if (speedSq >= FallingImpact::KickedMinimumSpeed * FallingImpact::KickedMinimumSpeed)
                {
                    const float actualMass = object->getDynamicMass() > 0.f ? object->getDynamicMass() : mass;
                    FlyingObjectState flight{ body, owner, 0.f, actualMass, false, false, SpearFlightParams{}, { body } };
                    if (tip && tip->IsDynamic())
                        flight.parts.push_back(tip);
                    mFlyingObjects.push_back(std::move(flight));
                }
            }
        }
        const auto& item = object->getPtr();
        if (MWMechanics::isMissileItem(item) && !item.getRefData().getReleasedEquipment())
            mSettlingMissiles.insert(body);
        return Misc::Convert::toOsg(appliedOffset);
    }

    JPH::ShapeRefC PhysicsTaskScheduler::getItemHull(
        const std::vector<osg::Vec3f>& vertices, float scale, bool release, JPH::AABox& bounds)
    {
        // A shelf can be hit repeatedly while the items on it still block activation.
        // Reuse only the immutable local shape. Poses, contacts and eligibility are
        // checked again on every query. A record ID alone cannot identify modded meshes.
        constexpr std::size_t maxCachedVertices = 4096;
        if (vertices.size() > maxCachedVertices)
            return Object::itemHull(vertices, scale, release, bounds);

        std::uint64_t hash = 14695981039346656037ull;
        const auto mix = [&](std::uint32_t word) {
            hash ^= word;
            hash *= 1099511628211ull;
        };
        mix(static_cast<std::uint32_t>(vertices.size()));
        for (const auto& v : vertices)
        {
            for (int i = 0; i < 3; ++i)
            {
                const float f = v[i] == 0.f ? 0.f : v[i];
                std::uint32_t bits = 0;
                std::memcpy(&bits, &f, sizeof(bits));
                mix(bits);
            }
        }

        {
            std::lock_guard lock(mItemHullMutex);
            for (const auto& entry : mItemHulls)
                if (entry.mShape && entry.mHash == hash && entry.mVertices.size() == vertices.size()
                    && entry.mScale == scale && entry.mRelease == release && entry.mVertices == vertices)
                {
                    bounds = entry.mBounds;
                    return entry.mShape;
                }
        }

        auto shape = Object::itemHull(vertices, scale, release, bounds);
        if (shape)
        {
            std::lock_guard lock(mItemHullMutex);
            mItemHulls[mNextItemHull] = { vertices, hash, scale, release, bounds, shape };
            mNextItemHull = (mNextItemHull + 1) % mItemHulls.size();
        }
        return shape;
    }

    namespace
    {
        Object::ReleasedHull buildReleasedHull(
            const ESM::ReleasedEquipmentState& release, float scale, PhysicsTaskScheduler* scheduler = nullptr)
        {
            std::size_t count = 0;
            for (const auto& drawable : release.mDrawables)
                count += drawable.mVertices.size();
            if (count < 4 || count > ESM::ReleasedEquipmentState::MaxVertices)
                throw std::runtime_error("Invalid released equipment geometry");

            std::vector<osg::Vec3f> vertices;
            vertices.reserve(count);
            for (const auto& drawable : release.mDrawables)
            {
                const osg::Matrixf residual(drawable.mTransform.data());
                for (const auto& value : drawable.mVertices)
                    vertices.push_back(osg::Vec3f(value[0], value[1], value[2]) * residual);
            }
            Object::ReleasedHull hull;
            // Background jobs only own the snapshot and must not reference the scheduler.
            hull.mShape = scheduler ? scheduler->getItemHull(vertices, scale, true, hull.mBounds)
                                    : Object::itemHull(vertices, scale, true, hull.mBounds);
            return hull;
        }
    }

    struct PendingEquipmentHull
    {
        std::shared_ptr<const ESM::ReleasedEquipmentState> mSnapshot;
        float mScale;
        std::future<Object::ReleasedHull> mResult;
    };

    std::shared_ptr<PendingEquipmentHull> PhysicsTaskScheduler::prepareReleasedEquipment(
        const std::shared_ptr<const ESM::ReleasedEquipmentState>& snapshot, float scale)
    {
        if (mJobs->GetMaxConcurrency() < 2)
            return {};

        // Only immutable vertex data crosses the thread boundary. If preparation
        // fails, get() rethrows at the normal scene insertion / rollback point.
        auto task = std::make_shared<std::packaged_task<Object::ReleasedHull()>>(
            [snapshot, scale] { return buildReleasedHull(*snapshot, scale); });
        auto pending = std::make_shared<PendingEquipmentHull>(snapshot, scale, task->get_future());
        std::erase_if(mPendingEquipmentHulls, [](const auto& entry) { return entry.expired(); });
        mPendingEquipmentHulls.emplace_back(pending);
        mJobs->CreateJob("Released equipment hull", JPH::Color::sBlue, [task] { (*task)(); });
        return pending;
    }

    void PhysicsTaskScheduler::addReleasedObject(
        const std::shared_ptr<Object>& object, const ESM::ReleasedEquipmentState& release)
    {
        object->commitPositionChange();
        const float scale = object->getPtr().getCellRef().getScale();
        // Loaded items and single-threaded worlds use the same builder inline.
        // Match the exact captured pose, never just the weapon's record ID.
        std::shared_ptr<PendingEquipmentHull> pending;
        for (const auto& entry : mPendingEquipmentHulls)
        {
            auto job = entry.lock();
            if (job && job->mSnapshot.get() == &release && job->mScale == scale && job->mResult.valid())
            {
                pending = std::move(job);
                break;
            }
        }
        object->makeReleasedDynamic(
            release.mMass, pending ? pending->mResult.get() : buildReleasedHull(release, scale, this));
        auto* body = object->getCollisionObject();
        trackDynamicProp(*object, body);
        using State = ESM::ReleasedEquipmentMotion::State;
        const auto* motion = object->getPtr().getRefData().getReleasedMotion();
        if (!motion)
            return;
        if (motion->mState == State::Moving)
        {
            const auto& v = motion->mLinear;
            const auto& w = motion->mAngular;
            body->SetLinearVelocityClamped(JPH::Vec3(v[0], v[1], v[2]));
            body->SetAngularVelocityClamped(JPH::Vec3(w[0], w[1], w[2]));
        }
        else
        {
            bodies().DeactivateBody(body->GetID());
            if (motion->mState == State::Unknown)
                mUnverifiedEquipment.push_back(body->GetID());
        }
    }

    void PhysicsTaskScheduler::checkReleasedSupport()
    {
        // 0.5.2 did not save equipment motion. Wait until the rest of the
        // cell has joined the broad phase before checking support. Starting
        // a resting shield awake can knock its owner over a second time.
        for (const auto id : mUnverifiedEquipment)
        {
            const auto* body = mWorld.GetBodyLockInterfaceNoLock().TryGetBody(id);
            if (!body || !body->IsInBroadPhase() || body->IsActive() || !body->IsDynamic())
                continue;
            JPH::CollideShapeSettings settings;
            settings.mMaxSeparationDistance = mWorld.GetPhysicsSettings().mSpeculativeContactDistance;
            // A bent sack may rest on either half. Their common seam is
            // never external support, even when the lower part is inverted.
            const auto* tip = static_cast<Object*>(getUserPointer(body))->getSackTip();
            const auto supported = [&](const JPH::Body& part, const JPH::Body* sibling) {
                JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
                mWorld.GetNarrowPhaseQuery().CollideShape(part.GetShape(), JPH::Vec3::sReplicate(1),
                    part.GetCenterOfMassTransform(), settings, part.GetCenterOfMassPosition(), hits, {},
                    MaskedObjectLayerFilter(Layers::SCENERY | Layers::CAMERA_ONLY | Layers::DYNAMIC_WORLD),
                    JPH::IgnoreSingleBodyFilter(part.GetID()));
                return std::any_of(hits.mHits.begin(), hits.mHits.end(), [&](const auto& hit) {
                    return (!sibling || hit.mBodyID2 != sibling->GetID()) && hit.mPenetrationAxis.GetZ() < 0.f;
                });
            };
            if (!supported(*body, tip) && (!tip || !supported(*tip, body)))
            {
                bodies().ActivateBody(id);
                if (tip)
                    bodies().ActivateBody(tip->GetID());
            }
        }
        mUnverifiedEquipment.clear();
    }

    namespace
    {
        ESM::ReleasedEquipmentMotion releasedMotion(const JPH::Body& body)
        {
            using State = ESM::ReleasedEquipmentMotion::State;
            // A carried item will be released on load. The hand's
            // kinematic velocity is not the item's launch velocity.
            if (!body.IsDynamic())
                return { State::Moving };
            if (!body.IsActive())
                return { State::Asleep };
            const auto v = body.GetLinearVelocity();
            const auto w = body.GetAngularVelocity();
            if (v.IsNaN() || w.IsNaN() || !std::isfinite(v.LengthSq()) || !std::isfinite(w.LengthSq()))
                return { State::Asleep };
            return { State::Moving,
                { std::clamp(v.GetX(), -1e6f, 1e6f), std::clamp(v.GetY(), -1e6f, 1e6f),
                    std::clamp(v.GetZ(), -1e6f, 1e6f) },
                { std::clamp(w.GetX(), -1e6f, 1e6f), std::clamp(w.GetY(), -1e6f, 1e6f),
                    std::clamp(w.GetZ(), -1e6f, 1e6f) } };
        }
    }

    void PhysicsTaskScheduler::setReleasedObjectMotion(const std::shared_ptr<Object>& object,
        const osg::Vec3f& linear, const osg::Vec3f& angular, const std::vector<JPH::Body*>& gripBodies)
    {
        if (!object->isDynamic())
            throw std::runtime_error("Released equipment has no rigid body");
        if (object->commitPositionChange())
            resetDynamicObjectHistory(*object);
        auto* body = object->getCollisionObject();
        auto spin = Misc::Convert::toJolt<JPH::Vec3>(angular);
        const auto offset = body->GetRotation() * body->GetShape()->GetCenterOfMass();
        const auto movement = Misc::Convert::toJolt<JPH::Vec3>(linear);
        const auto velocity = movement + spin.Cross(offset);
        if (velocity.IsNaN() || spin.IsNaN() || velocity.LengthSq() > 2000.f * 2000.f || spin.LengthSq() > 200.f * 200.f)
            throw std::runtime_error("Invalid released equipment motion");
        if (spin.LengthSq() > 12.f * 12.f)
            spin = spin.Normalized() * 12.f;
        auto launch = movement + spin.Cross(offset);
        if (launch.LengthSq() > 400.f * 400.f)
            launch = launch.Normalized() * 400.f;
        bodies().SetLinearAndAngularVelocity(body->GetID(), launch, spin);
        object->getPtr().getRefData().setReleasedMotion(releasedMotion(*body));
        for (auto* grip : gripBodies)
            if (grip && bodiesOverlap(*body, *grip, .05f))
                mContacts->exclude(mWorld, *body, *grip);
        bodies().InvalidateContactCache(body->GetID());
    }

    std::vector<osg::Vec3f> PhysicsTaskScheduler::readReleasedObject(const std::shared_ptr<Object>& object) const
    {
        if (!object->isDynamic())
            return {};
        const auto* body = object->getCollisionObject();
        const int ignored = mContacts->countExclusions(*body);
        int worldContacts = 0, ragdollContacts = 0;
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
        JPH::CollideShapeSettings settings;
        settings.mMaxSeparationDistance = .05f;
        mWorld.GetNarrowPhaseQuery().CollideShape(body->GetShape(), JPH::Vec3::sReplicate(1),
            body->GetCenterOfMassTransform(), settings, body->GetCenterOfMassPosition(), hits, {},
            MaskedObjectLayerFilter(Layers::SCENERY | Layers::CAMERA_ONLY | Layers::DYNAMIC_WORLD),
            JPH::IgnoreSingleBodyFilter(body->GetID()));
        for (const auto& hit : hits.mHits)
        {
            auto* other = mWorld.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
            if (other && other != object->getSackTip() && !mContacts->excluded(*body, *other))
                ++(mRagdollTransforms.contains(other) ? ragdollContacts : worldContacts);
        }
        std::vector<osg::Vec3f> result{ Misc::Convert::toOsg(body->GetCenterOfMassPosition()),
            Misc::Convert::toOsg(body->GetLinearVelocity()), Misc::Convert::toOsg(body->GetAngularVelocity()),
            osg::Vec3f(body->IsActive() ? 1.f : 0.f, worldContacts + ragdollContacts, ignored),
            osg::Vec3f(worldContacts, ragdollContacts, object->getDynamicMass()) };
        if (object->getSackTip())
            result.push_back(object->sackDiagnostics());
        return result;
    }

    void PhysicsTaskScheduler::addSleepingProp(const std::shared_ptr<Object>& object,
        const std::vector<osg::Vec3f>& vertices, float mass, const std::optional<osg::Vec3f>& roomHint,
        const JPH::Vec3& shift)
    {
        if (!object || object->isDynamic())
            return;
        object->commitPositionChange();
        object->makeGrabbableDynamic(mass, vertices);
        auto* body = object->getCollisionObject();
        bodies().DeactivateBody(body->GetID());
        if (!object->getPtr().getRefData().getReleasedMotion() && !shift.IsNearZero())
            bodies().SetPosition(body->GetID(), body->GetPosition() + shift, JPH::EActivation::DontActivate);
        // Keep the original display and picking pose until the item is hit.
        if (const auto* motion = object->getPtr().getRefData().getReleasedMotion())
        {
            // Restore between physics steps, after creation at the saved pose.
            // A save made while carrying releases with zero hand velocity.
            if (motion->mState == ESM::ReleasedEquipmentMotion::State::Moving)
            {
                const auto& v = motion->mLinear;
                const auto& w = motion->mAngular;
                body->SetLinearVelocityClamped(JPH::Vec3(v[0], v[1], v[2]));
                body->SetAngularVelocityClamped(JPH::Vec3(w[0], w[1], w[2]));
                bodies().ActivateBody(body->GetID());
            }
            else
                mUnverifiedEquipment.push_back(body->GetID());
            object->enableSackJoint(motion->mBend);
        }
        else
            object->enableSackJoint();
        trackDynamicProp(*object, body);
        if (!object->getScenery() && !object->getPtr().getRefData().getReleasedMotion())
            mDynamicTransforms.at(body).wallOffset
                = authoredWallOffset(mWorld, *body, roomHint) + authoredFloorOffset(mWorld, *body);
    }

    void PhysicsTaskScheduler::excludeInitialOverlap(const JPH::Body& a, const JPH::Body& b)
    {
        mContacts->exclude(mWorld, a, b);
    }

    void PhysicsTaskScheduler::wakeDynamicProp(const std::shared_ptr<Object>& object)
    {
        if (object && object->isDynamic() && object->getCollisionObject()->IsDynamic())
        {
            auto* body = object->getCollisionObject();
            if (auto it = mDynamicTransforms.find(body); it != mDynamicTransforms.end())
                placeWakingProp(*body, it->second);
            bodies().ActivateBody(object->getPhysicsBody());
        }
    }

    void PhysicsTaskScheduler::wakePropsAbove(const JPH::Body& body)
    {
        // A sleeping pile loses support when the player removes its bottom item.
        // Query only the footprint of that support, never every sleeping body.
        if (mDynamicTransforms.size() < 2)
            return;
        auto box = body.GetWorldSpaceBounds();
        box.mMin.SetZ(box.mMin.GetZ() - 0.5f);
        box.mMax.SetZ(box.mMax.GetZ() + 3.5f);
        JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
        mWorld.GetBroadPhaseQuery().CollideAABox(box, hits, {}, MaskedObjectLayerFilter(Layers::DYNAMIC_WORLD));
        for (const auto id : hits.mHits)
        {
            const auto* other = mWorld.GetBodyLockInterfaceNoLock().TryGetBody(id);
            if (other && other != &body && other->IsDynamic() && !other->IsActive())
                bodies().ActivateBody(id);
        }
    }

    std::vector<std::pair<osg::Vec3f, osg::Vec3f>> PhysicsTaskScheduler::getActiveDynamicPropBoxes(float dt) const
    {
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> boxes;
        if (mHeldState.body)
        {
            auto bounds = mHeldState.body->GetWorldSpaceBounds();
            for (const auto& part : mHeldState.fragment)
                bounds.Encapsulate(part.body->GetWorldSpaceBounds());
            bounds.ExpandBy(JPH::Vec3::sReplicate(24.f));
            boxes.emplace_back(Misc::Convert::toOsg(bounds.mMin), Misc::Convert::toOsg(bounds.mMax));
        }
        const float step = std::clamp(dt, mDefaultPhysicsDt, std::max(mDefaultPhysicsDt, .1f));
        for (const auto& [body, prop] : mDynamicTransforms)
        {
            if (!body->IsActive() || !body->IsDynamic())
                continue;
            const auto sweep = JPH::Vec3::sClamp(body->GetLinearVelocity() * step,
                JPH::Vec3::sReplicate(-120), JPH::Vec3::sReplicate(120));
            auto bounds = body->GetWorldSpaceBounds();
            if (const auto* tip = static_cast<Object*>(getUserPointer(body))->getSackTip())
                bounds.Encapsulate(tip->GetWorldSpaceBounds());
            auto future = bounds;
            future.Translate(sweep);
            bounds.Encapsulate(future);
            bounds.ExpandBy(JPH::Vec3::sReplicate(16.f));
            boxes.emplace_back(Misc::Convert::toOsg(bounds.mMin), Misc::Convert::toOsg(bounds.mMax));
        }
        return boxes;
    }

    std::vector<PhysicsTaskScheduler::DynamicObjectTransform> PhysicsTaskScheduler::readDynamicObjectTransforms()
    {
        std::vector<DynamicObjectTransform> result;
        for (auto& [body, prop] : mDynamicTransforms)
        {
            if (!body->IsDynamic() || body == mHeldState.body)
                continue;
            auto* object = static_cast<Object*>(getUserPointer(body));
            // Publish one final unbent pose before disabling the simulation.
            // Sleeping sacks would otherwise retain their old skinned mesh.
            if (object->getSackTip() && (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalDynamicProps))
                object->removeSackJoint(true);
            const bool scenery = object->getScenery() && body->IsDynamic();
            const bool hasInventory = scenery && object->getPtr().getType() == ESM::REC_CONT
                && object->getPtr().getRefData().getCustomData();
            if (scenery && (prop.refreshLoad || hasInventory))
            {
                // ContainerStore caches its weight. Check once more if the
                // inventory gets reset, then stop polling untouched loot.
                prop.refreshLoad = hasInventory;
                const float mass = object->sceneryLoad().mass;
                if (mass > 0.f && mass != object->getDynamicMass())
                    object->restoreDynamicProperties(mass);
                const float density = loadedDensity(*object);
                if (density != prop.waterDensity)
                {
                    prop.waterDensity = density;
                    if (mWaterEnabled && body->GetWorldSpaceBounds().mMin.GetZ() < mWaterHeight)
                        bodies().ActivateBody(body->GetID());
                }
            }
            if (prop.atPublishedRest(*body))
                continue;
            const bool missile = mSettlingMissiles.contains(body);
            const bool asleep = !body->IsActive() && body->IsDynamic();
            // Always publish the final transform and saved motion once. A
            // sleeping body must not freeze on an interpolated in-flight pose.
            if (asleep)
                prop.history.reset(body->GetCenterOfMassTransform());
            DynamicObjectTransform snapshot{
                object->getPtr(), {}, {}, false, missile, missile && asleep, asleep && !missile
            };
            if (object->takeDynamicTransforms(prop.history.rendered(mRagdollInterpolation),
                    snapshot.authoritative, snapshot.rendered, snapshot.authoritativeChanged))
            {
                prop.publishedSleep = asleep && !missile;
                if (result.empty())
                    result.reserve(mDynamicTransforms.size());
                object->interpolateSackPose(asleep ? 1.f : mRagdollInterpolation);
                if (snapshot.ptr.getRefData().getReleasedMotion() || (object->getScenery() && snapshot.authoritativeChanged))
                {
                    auto motion = releasedMotion(*body);
                    if (object->getSackTip())
                        motion.mBend = object->sackMotion();
                    snapshot.ptr.getRefData().setReleasedMotion(motion);
                }
                result.push_back(std::move(snapshot));
            }
        }
        return result;
    }

    bool Object::updateNavigationRequired(bool moved) const
    {
        return isDynamic() ? mTaskScheduler->sceneryNavigationRequired(*mPhysicsBody, moved) : moved;
    }

    bool PhysicsTaskScheduler::sceneryNavigationRequired(JPH::Body& body, bool moved)
    {
        const auto it = mDynamicTransforms.find(&body);
        if (it == mDynamicTransforms.end())
            return moved;
        auto& prop = it->second;
        if (!moved && !prop.navigationPending)
            return false;
        // Jolt and the saved pose are exact every step. Rebuilding the same
        // navigation tiles for every tiny wobble or mid-air tumble of a pile is
        // expensive and starves render/main threads of CPU and L3 cache.
        // Refresh on the first move (to clear the old static footprint),
        // appreciable slow-motion changes, and unconditionally at final rest.
        const bool settled = body.IsDynamic() && !body.IsActive();
        const auto now = Misc::FrameClock::now();
        if (prop.navigationStarted && !settled)
        {
            const float distSq = static_cast<float>((body.GetPosition() - prop.navigationPosition).LengthSq());
            const bool movingFast = body.GetLinearVelocity().LengthSq() > 40.f * 40.f
                || body.GetAngularVelocity().LengthSq() > 1.5f * 1.5f;
            // Even during continuous fast transport (e.g. carrying or pushing a large table
            // across a room without stopping), refresh navmesh once the prop has traveled
            // >= 96u and at least 0.75s elapsed since the last update.
            const bool continuousRefresh = distSq >= 96.f * 96.f
                && Misc::secondsBetween(prop.navigationLastUpdate, now) >= 0.75;
            if (!continuousRefresh
                && (movingFast
                    || (distSq < 24.f * 24.f
                        && std::abs(body.GetRotation().Dot(prop.navigationRotation)) > .9848f))) // 20 degrees
            {
                prop.navigationPending = true;
                return false;
            }
        }
        prop.navigationStarted = true;
        prop.navigationPending = false;
        prop.navigationPosition = body.GetPosition();
        prop.navigationRotation = body.GetRotation();
        prop.navigationLastUpdate = now;
        return true;
    }

    void PhysicsTaskScheduler::disableDynamicObjects(bool props, bool equipment)
    {
        const bool scenery = !Settings::game().mBrutalEnabled || !Settings::game().mBrutalDynamicProps;
        if (!props && !equipment && !scenery)
            return;
        for (auto it = mDynamicTransforms.begin(); it != mDynamicTransforms.end();)
        {
            auto* object = static_cast<Object*>(getUserPointer((it++)->first));
            if (object->getPtr().getRefData().getReleasedEquipment() ? equipment : (object->getScenery() ? scenery : props))
            {
                if (object->getCollisionObject() == mHeldState.body)
                    continue;
                if (object->getScenery())
                    object->getPtr().getRefData().setReleasedMotion({ ESM::ReleasedEquipmentMotion::State::Asleep });
                object->makeStatic();
            }
        }
    }

    void PhysicsTaskScheduler::forgetBody(JPH::Body* body)
    {
        if (mHeldState.body == body || std::any_of(mHeldState.fragment.begin(), mHeldState.fragment.end(),
                [body](const auto& part) { return part.body == body; }))
        {
            auto held = std::exchange(mHeldState, {});
            for (const auto& part : held.fragment)
            {
                if (!part.body || part.body == body || !part.body->IsInBroadPhase())
                    continue;
                const auto id = part.body->GetID();
                bodies().SetMotionType(id, JPH::EMotionType::Dynamic, JPH::EActivation::DontActivate);
                bodies().SetObjectLayer(id, ObjectLayers::withoutHeld(part.body->GetObjectLayer()));
            }
            for (auto* joint : held.joints)
            {
                if (&joint->parent() == body || &joint->child() == body)
                    continue;
                joint->constraint()->ResetWarmStart();
                joint->constraint()->SetEnabled(true);
            }
        }
        if (mHeldState.owner == body)
            mHeldState.owner = nullptr;
        mContacts->forget(mWorld, *body);
        for (auto& f : mFlyingObjects)
            if (f.owner == body)
                f.owner = nullptr;
        std::erase_if(mFlyingObjects, [body](const auto& f) {
            return f.body == body || std::find(f.parts.begin(), f.parts.end(), body) != f.parts.end();
        });
        for (auto& hit : mFlyingHits)
            if (hit.owner == body)
                hit.owner = nullptr;
        std::erase_if(mFlyingHits, [body](const auto& hit) {
            return hit.item == body || hit.actor == body;
        });
        std::erase_if(mDynamicImpacts, [body](const auto& impact) { return impact.item == body; });
        mSettlingMissiles.erase(body);
        mImpactSoundCooldowns.erase(body);
        if (mDynamicTransforms.erase(body) != 0 && !mUnverifiedEquipment.empty())
            std::erase(mUnverifiedEquipment, body->GetID());
        std::erase_if(mSheetBodies, [body](const auto& entry) { return entry.first == body; });
        mRagdollTransforms.erase(body);
        forgetSuperKickObject(body);
    }

    std::vector<PhysicsTaskScheduler::FlyingObjectHit> PhysicsTaskScheduler::takeFlyingObjectHits()
    {
        return std::exchange(mFlyingHits, {});
    }

    std::vector<PhysicsTaskScheduler::DynamicObjectImpact> PhysicsTaskScheduler::takeDynamicImpacts()
    {
        return std::exchange(mDynamicImpacts, {});
    }
}
