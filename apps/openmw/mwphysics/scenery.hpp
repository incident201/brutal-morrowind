#ifndef OPENMW_MWPHYSICS_SCENERY_H
#define OPENMW_MWPHYSICS_SCENERY_H

#include "gripsurface.hpp"
#include <memory>
#include <string_view>

#include <osg/BoundingBox>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

namespace MWPhysics
{
    enum class Furnishing : unsigned char
    {
        Fixed,
        Crate,
        Barrel,
        Basket,
        Urn,
        Sack,
        Chest,
        Stool,
        Chair,
        Bench,
        Table,
        Cabinet,
        Bookcase,
        OpenCrate,
        Cushion
    };

    Furnishing furnishingType(std::string_view model);

    struct SackSections
    {
        JPH::ShapeRefC base, tip;
        osg::Vec3f axis, pivot;
        float halfBand;
        float baseFraction;
    };

    struct SceneryShape
    {
        Furnishing type;
        JPH::ShapeRefC shape;
        osg::BoundingBoxf bounds;
        float density;
        float mass;
        std::unique_ptr<SackSections> sections;
    };

}

#endif
