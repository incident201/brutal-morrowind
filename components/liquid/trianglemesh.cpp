#include "trianglemesh.hpp"

#include <components/misc/convert.hpp>

#include <Jolt/Geometry/AABox.h>
#include <Jolt/Geometry/RayTriangle.h>
#include <Jolt/Physics/Collision/CastSphereVsTriangles.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>

namespace Liquid
{
    namespace
    {
        using Misc::Convert::toJolt;
        using Misc::Convert::toOsg;

        bool overlaps(const Triangle& t, const osg::BoundingBox& box)
        {
            for (int i = 0; i < 3; ++i)
            {
                if (std::min({ t.a[i], t.b[i], t.c[i] }) > box._max[i]
                    || std::max({ t.a[i], t.b[i], t.c[i] }) < box._min[i])
                    return false;
            }
            return true;
        }

        template <class Visit>
        void candidates(std::span<const Triangle> faces, const osg::BoundingBox& bounds,
            std::span<const osg::BoundingBox> blocks, unsigned* checks, Visit visit)
        {
            const auto test = [&](std::span<const Triangle> span) {
                if (checks)
                    *checks += span.size();
                for (const auto& t : span)
                    if (overlaps(t, bounds))
                        visit(t);
            };
            if (blocks.size() != (faces.size() + trianglesPerBlock - 1) / trianglesPerBlock)
                return test(faces);
            for (const auto& block : blocks)
            {
                const auto n = std::min<std::size_t>(faces.size(), trianglesPerBlock);
                if (block.intersects(bounds))
                    test(faces.first(n));
                faces = faces.subspan(n);
            }
        }
    }

    void appendBlockBounds(std::span<const Triangle> faces, std::vector<osg::BoundingBox>& blocks)
    {
        while (!faces.empty())
        {
            const auto n = std::min<std::size_t>(faces.size(), trianglesPerBlock);
            // Accumulate all three axes together. A single posed piece can
            // contribute thousands of vertices to the broad phase.
            JPH::AABox box;
            for (const auto& t : faces.first(n))
            {
                box.Encapsulate(toJolt<JPH::Vec3>(t.a));
                box.Encapsulate(toJolt<JPH::Vec3>(t.b));
                box.Encapsulate(toJolt<JPH::Vec3>(t.c));
            }
            blocks.emplace_back(toOsg(box.mMin), toOsg(box.mMax));
            faces = faces.subspan(n);
        }
    }

    osg::BoundingBox sweptBox(const Vec& from, const Vec& to, float size)
    {
        osg::BoundingBox box(from, from);
        box.expandBy(to);
        const Vec extent(size, size, size);
        box._min -= extent;
        box._max += extent;
        return box;
    }

    std::optional<Intersection> intersectMesh(std::span<const Triangle> faces, const Vec& from, const Vec& to,
        float size, std::span<const osg::BoundingBox> blocks, unsigned* checks)
    {
        const auto bounds = sweptBox(from, to, size);
        const auto start = toJolt<JPH::Vec3>(from);
        const auto motion = toJolt<JPH::Vec3>(to - from);
        if (size <= 0)
        {
            const Triangle* first = nullptr;
            float fraction = 1.f;
            candidates(faces, bounds, blocks, checks, [&](const Triangle& t) {
                const float f = JPH::RayTriangle(
                    start, motion, toJolt<JPH::Vec3>(t.a), toJolt<JPH::Vec3>(t.b), toJolt<JPH::Vec3>(t.c));
                if (f >= 0 && f <= fraction)
                {
                    fraction = f;
                    first = &t;
                }
            });
            if (!first)
                return {};
            Vec normal = (first->b - first->a) ^ (first->c - first->a);
            if (normal.normalize() <= 1.e-6f)
                return {};
            if (normal * (to - from) > 0)
                normal = -normal;
            return Intersection{ from + (to - from) * fraction, normal, fraction };
        }

        // Use the same face, edge and vertex sweep as Jolt triangle shapes,
        // without allocating a collision body or rebuilding a mesh shape.
        JPH::SphereShape sphere(size);
        sphere.SetEmbedded();
        const auto unit = JPH::Vec3::sReplicate(1.f);
        JPH::ShapeCast cast(&sphere, unit, JPH::Mat44::sTranslation(start), motion);
        JPH::ShapeCastSettings settings;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        settings.mReturnDeepestPoint = true;
        JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
        JPH::CastSphereVsTriangles tester(cast, settings, unit, JPH::Mat44::sIdentity(), {}, collector);
        candidates(faces, bounds, blocks, checks, [&](const Triangle& t) {
            tester.Cast(toJolt<JPH::Vec3>(t.a), toJolt<JPH::Vec3>(t.b), toJolt<JPH::Vec3>(t.c), 7, {});
        });
        if (!collector.HadHit())
            return {};
        const auto& hit = collector.mHit;
        const Vec normal = toOsg(-hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()));
        return Intersection{ toOsg(hit.mContactPointOn2), normal, hit.mFraction };
    }
}
