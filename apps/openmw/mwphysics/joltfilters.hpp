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
    class MaskedObjectLayerFilter final : public JPH::ObjectLayerFilter
    {
    public:
        explicit MaskedObjectLayerFilter(int mask, int group = 0xffff)
            : mMask(mask), mGroup(group)
        {
        }

        bool ShouldCollide(JPH::ObjectLayer layer) const override
        {
            if (!(mMask & Layers::group(layer)))
                return false;
            if (mGroup == Layers::ACTOR && (layer == Layers::RAGDOLL || (layer & (Layers::HELD | Layers::RELEASED))
                    || ((layer & Layers::DYNAMIC_WORLD) && !(mMask & Layers::ACTOR))))
                return false;
            return true;
        }

    private:
        int mMask;
        int mGroup;
    };
}

#endif
