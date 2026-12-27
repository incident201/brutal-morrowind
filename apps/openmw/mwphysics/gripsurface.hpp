#ifndef OPENMW_MWPHYSICS_GRIPSURFACE_H
#define OPENMW_MWPHYSICS_GRIPSURFACE_H

#include <array>
#include <span>
#include <vector>

#include <osg/Vec3f>

#include <Jolt/Jolt.h>

#include <Jolt/Geometry/AABox.h>

namespace MWPhysics
{
    struct SurfaceTriangle
    {
        osg::Vec3f a, b, c;
    };

    struct HeldObjectGrip;
    enum class Furnishing : unsigned char;
    enum class BottleHint
    {
        None,
        NamedBottle,
        Consumable
    };

    // Silhouette at palm height in scaled model space. Keep the segment
    // normals too, so both hands can brace a tapered or faceted surface.
    struct GripSurface
    {
        struct Edge
        {
            osg::Vec3f start, end, inward;
        };
        std::vector<Edge> edges;
        struct Contact
        {
            osg::Vec3f point, inward;
            float standOff = 1.23f;
        };
        enum class Support
        {
            Free,
            Sides,
            Seat,
            Rim,
            Base,
            Cradle
        };
        Support support = Support::Free;
        bool bottleNeck = false;
        std::array<Contact, 2> pads;
        Contact at(float x) const;
        bool broad() const { return support != Support::Free; }

        struct Face
        {
            JPH::Vec3 a, b, c, normal;
        };
        struct Node
        {
            JPH::AABox bounds;
            unsigned begin, end, left = 0, right = 0;
        };
        std::vector<Face> faces;
        std::vector<Node> nodes;
        unsigned build(unsigned begin, unsigned end);
        float clearance(const osg::Vec3f& point, osg::Vec3f* outward = nullptr) const;
    };

    void measureGripSurface(HeldObjectGrip& grip, std::span<const SurfaceTriangle> triangles, float scale,
        Furnishing furnishing, BottleHint bottle);
}

#endif
