#ifndef OPENMW_MWPHYSICS_JOLTFILTERS_H
#define OPENMW_MWPHYSICS_JOLTFILTERS_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/RayCast.h>

#include "joltlayers.hpp"

namespace MWPhysics
{
    struct FixedScenery final : JPH::ObjectLayerFilter
    {
        bool ShouldCollide(JPH::ObjectLayer layer) const override
        {
            return layer == Layers::RIGID_SURFACE || layer == Layers::WORLD
                || layer == Layers::HEIGHTMAP || layer == Layers::DOOR;
        }
    };

    class MaskedBroadPhaseLayerFilter final : public JPH::BroadPhaseLayerFilter
    {
    public:
        explicit MaskedBroadPhaseLayerFilter(int mask, int group = 0)
            : mWorld((mask & (Layers::WORLD | Layers::HEIGHTMAP | Layers::CAMERA_ONLY | Layers::MOVEMENT_HULL
                         | Layers::RIGID_SURFACE))
                  != 0)
            , mMoving((mask & (Layers::DYNAMIC_WORLD | Layers::ACTOR | Layers::DOOR | Layers::FOOT)) != 0
                  || (group == Layers::ACTOR && (mask & Layers::ACTOR) != 0))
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
            if (layer & Layers::HELD)
                return false;
            if (mGroup == Layers::ACTOR && layer == Layers::RAGDOLL)
                return mStepOnBodies;
            // A movement sweep sees the authored hull. Physical bodies
            // and world / projectile queries see the detailed surface.
            if (layer == Layers::MOVEMENT_HULL && mGroup != Layers::ACTOR)
                return false;
            if (layer == Layers::RIGID_SURFACE && mGroup == Layers::ACTOR)
                return false;
            // The camera's floor and head anchor follow fixed scenery.
            // A dropped item is only an obstacle at the actual eye.
            if (mGroup == Layers::CAMERA_ONLY && (layer & Layers::DYNAMIC_WORLD))
                return false;
            if (layer == Layers::FURNITURE)
                return (mMask & Layers::PROP) != 0;
            if (!(mMask & Layers::group(layer)))
                return false;
            if (mGroup == Layers::ACTOR && (layer & Layers::DYNAMIC_WORLD) && !(mMask & Layers::ACTOR))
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
