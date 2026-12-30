#ifndef OPENMW_COMPONENTS_LIQUID_TRIANGLEMESH_H
#define OPENMW_COMPONENTS_LIQUID_TRIANGLEMESH_H

#include <optional>
#include <span>

#include <osg/BoundingBox>

#include "simulation.hpp"

namespace Liquid
{
    // One posed mesh, in world axes relative to a nearby origin.
    struct Triangle
    {
        Vec a, b, c;
    };

    struct Intersection
    {
        Vec point, normal;
        float fraction;
    };

    osg::BoundingBox sweptBox(const Vec& from, const Vec& to, float size);
    std::optional<Intersection> intersectMesh(
        std::span<const Triangle> faces, const Vec& from, const Vec& to, float size);
}
#endif
