#ifndef OPENMW_MWPHYSICS_JOLTFILTERS_H
#define OPENMW_MWPHYSICS_JOLTFILTERS_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/RayCast.h>

#include "dynamics.hpp"
#include "joltlayers.hpp"

namespace MWPhysics
{
    struct FixedScenery final : JPH::ObjectLayerFilter
    {
        bool ShouldCollide(JPH::ObjectLayer layer) const override
        {
            return layer == ObjectLayers::RIGID_SURFACE || layer == ObjectLayers::WORLD
                || layer == ObjectLayers::HEIGHTMAP || layer == ObjectLayers::DOOR;
        }
    };

    inline bool isWaterborneRagdoll(const JPH::NarrowPhaseQuery& query, const JPH::Body& body, float waterLevel)
    {
        if (isBodyInWater(body, waterLevel))
            return true;
        // A limb or severed part resting on top of a floating corpse can sit
        // just above the water surface with no solid scenery underneath it.
        const auto bounds = body.GetWorldSpaceBounds();
        if (bounds.mMin.GetZ() >= waterLevel + 24.f)
            return false;
        const JPH::RVec3 origin = body.GetCenterOfMassPosition();
        const float drop = static_cast<float>(origin.GetZ()) - (waterLevel - 2.f);
        if (drop <= 0.f)
            return true;
        const JPH::RRayCast ray(origin, JPH::Vec3(0.f, 0.f, -drop));
        JPH::RayCastResult hit;
        return !query.CastRay(ray, hit, JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::WORLD), FixedScenery{});
    }

    class MaskedBroadPhaseLayerFilter final : public JPH::BroadPhaseLayerFilter
    {
    public:
        explicit MaskedBroadPhaseLayerFilter(int mask, int group = 0)
            : mWorld((mask & (Layers::WORLD | Layers::DOOR | Layers::HEIGHTMAP | Layers::CAMERA_ONLY)) != 0)
            , mMoving((mask & Layers::ACTOR) != 0
                  || (group != Layers::CAMERA_ONLY && (mask & (Layers::WORLD | Layers::DYNAMIC_WORLD)) != 0))
            , mQueryOnly((mask & (Layers::PROJECTILE | Layers::WATER | Layers::VISUAL_ONLY)) != 0)
        {
        }

        bool ShouldCollide(JPH::BroadPhaseLayer layer) const override
        {
            if (layer == BroadPhaseLayers::WORLD)
                return mWorld;
            if (layer == BroadPhaseLayers::MOVING)
                return mMoving;
            return mQueryOnly;
        }

    private:
        bool mWorld;
        bool mMoving;
        bool mQueryOnly;
    };

    class MaskedObjectLayerFilter final : public JPH::ObjectLayerFilter
    {
    public:
        explicit MaskedObjectLayerFilter(int mask, int group = 0xffff, bool stepOnBodies = false)
            : mMask(mask)
            , mGroup(group)
            , mStepOnBodies(stepOnBodies)
        {
        }

        bool ShouldCollide(JPH::ObjectLayer layer) const override
        {
            // A carried item or fragment follows the first-person grip and is
            // swept separately. It must not hide a door or wall from a world
            // query directed through the player's hands.
            if (ObjectLayers::isHeld(layer))
                return false;
            if (mGroup == Layers::ACTOR && layer == ObjectLayers::RAGDOLL)
                return mStepOnBodies;
            // A movement sweep sees the authored hull. Physical bodies
            // and world / projectile queries see the detailed surface.
            if (layer == ObjectLayers::MOVEMENT_HULL && mGroup != Layers::ACTOR)
                return false;
            if (layer == ObjectLayers::RIGID_SURFACE && mGroup == Layers::ACTOR)
                return false;
            // The camera's floor and head anchor follow fixed scenery.
            // A dropped item is only an obstacle at the actual eye.
            if (mGroup == Layers::CAMERA_ONLY && ObjectLayers::isDynamicWorld(layer))
                return false;
            if (layer == ObjectLayers::FURNITURE)
                return (mMask & Layers::PROP) != 0;
            if (!(mMask & Layers::group(layer)))
                return false;
            if (mGroup == Layers::ACTOR && ObjectLayers::isDynamicWorld(layer) && !(mMask & Layers::ACTOR))
                return false;
            return true;
        }

    private:
        int mMask;
        int mGroup;
        bool mStepOnBodies;
    };
}

#endif
