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
        Vec velocity{};
    };

    struct MeshPose
    {
        std::span<const Triangle> faces;
        std::span<const osg::BoundingBox> blocks{};
    };

    osg::BoundingBox sweptBox(const Vec& from, const Vec& to, float size);
    // Consecutive triangles in a skinned part usually share vertices. Store
    // one cheap bound per run, preserving the original face and hit order.
    constexpr unsigned trianglesPerBlock = 16;
    void appendBlockBounds(std::span<const Triangle> faces, std::vector<osg::BoundingBox>& blocks);
    std::optional<Intersection> intersectMesh(std::span<const Triangle> faces, const Vec& from, const Vec& to,
        float size, std::span<const osg::BoundingBox> blocks = {}, unsigned* checks = nullptr, Spheroid shape = {});
    // Both meshes have the same topology, in axes relative to their own
    // origins. Coordinates, including the result, use the current origin.
    float motionReach(float dt);
    std::optional<Intersection> intersectMovingMesh(MeshPose old, MeshPose current, const Vec& oldOrigin,
        const Vec& from, const Vec& to, float size, const Sweep& sweep, unsigned* checks = nullptr);
}
#endif
