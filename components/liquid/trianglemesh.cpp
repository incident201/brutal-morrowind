#include "trianglemesh.hpp"

#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>

#include <Jolt/Geometry/AABox.h>
#include <Jolt/Geometry/ClosestPoint.h>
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
        float size, std::span<const osg::BoundingBox> blocks, unsigned* checks, Spheroid shape)
    {
        const auto bounds = sweptBox(from, to, size * shape.bound());
        const bool shaped = size > 0 && !shape.round();
        const auto start = shaped ? JPH::Vec3::sZero() : toJolt<JPH::Vec3>(from);
        const auto motion = toJolt<JPH::Vec3>(shaped ? shape.toSphere(to - from) : to - from);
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
            const auto local = [&](const Vec& p) { return toJolt<JPH::Vec3>(shaped ? shape.toSphere(p - from) : p); };
            tester.Cast(local(t.a), local(t.b), local(t.c), 7, {});
        });
        if (!collector.HadHit())
            return {};
        const auto& hit = collector.mHit;
        const Vec normal = toOsg(-hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()));
        const Vec point = toOsg(hit.mContactPointOn2);
        if (shaped)
            return Intersection{ from + shape.fromSphere(point), shape.normal(normal), hit.mFraction };
        return Intersection{ point, normal, hit.mFraction };
    }

    float motionReach(float dt)
    {
        // Leave a little room for pose quantisation at a distant world
        // origin. Do not sweep a teleport or a model swap through the room.
        return std::min(2 * Constants::UnitsPerMeter, 1 + 32 * Constants::UnitsPerMeter * dt);
    }

    std::optional<Intersection> intersectMovingMesh(MeshPose old, MeshPose current, const Vec& oldOrigin,
        const Vec& from, const Vec& to, float size, const Sweep& s, unsigned* checks)
    {
        if (size <= 0 || !(s.dt > 0) || old.faces.size() != current.faces.size())
            return intersectMesh(current.faces, from, to, size, current.blocks, checks, s.shape);

        // Advance the sphere towards the triangle using a separating plane
        // at the closest point. Any convex combination of the three vertex
        // velocities closes the gap no faster than its fastest vertex.
        const float reach = motionReach(s.dt);
        const auto bounds = sweptBox(from, to, size * s.shape.bound());
        const Vec delta = to - from;
        const auto local = [&](const Vec& p) { return s.shape.round() ? p : s.shape.toSphere(p); };
        const float span = s.last - s.first;
        std::optional<Intersection> best;
        const auto test = [&](const Triangle& start, const Triangle& end) {
            Vec u = end.a - (start.a + oldOrigin);
            Vec v = end.b - (start.b + oldOrigin);
            Vec w = end.c - (start.c + oldOrigin);
            if (std::max({ u.length2(), v.length2(), w.length2() }) > reach * reach)
                u = v = w = {};
            const Vec a = local(end.a - u * (1 - s.first) - from);
            const Vec b = local(end.b - v * (1 - s.first) - from);
            const Vec c = local(end.c - w * (1 - s.first) - from);
            const Vec da = local(u * span - delta), db = local(v * span - delta), dc = local(w * span - delta);
            for (int i = 0; i < 3; ++i)
            {
                if (std::min({ a[i], b[i], c[i], a[i] + da[i], b[i] + db[i], c[i] + dc[i] }) > size
                    || std::max({ a[i], b[i], c[i], a[i] + da[i], b[i] + db[i], c[i] + dc[i] }) < -size)
                    return;
            }

            float t = 0;
            const float limit = best ? best->fraction : 1;
            for (unsigned i = 0; i < 12 && t <= limit; ++i)
            {
                const auto x = toJolt<JPH::Vec3>(a + da * t);
                const auto y = toJolt<JPH::Vec3>(b + db * t);
                const auto z = toJolt<JPH::Vec3>(c + dc * t);
                JPH::uint32 feature;
                const auto q = JPH::ClosestPoint::GetClosestPointOnTriangle(x, y, z, feature);
                Vec n = -toOsg(q);
                const float distance = n.normalize();
                if (distance <= size + .001f)
                {
                    float p, r, k;
                    if (!JPH::ClosestPoint::GetBaryCentricCoordinates(x - q, y - q, z - q, p, r, k))
                        return;
                    const Vec shift = u * p + v * r + w * k;
                    const Vec relative = local(shift * span - delta);
                    if (distance < 1e-6f)
                    {
                        n = toOsg((y - x).Cross(z - x));
                        if (n.normalize() < 1e-6f)
                            return;
                        if (n * relative < 0)
                            n = -n;
                    }
                    if (t == 0 && n * relative < -1e-5f)
                        return;
                    const Vec offset = s.shape.round() ? toOsg(q) : s.shape.fromSphere(toOsg(q));
                    if (!s.shape.round())
                        n = s.shape.normal(n);
                    best = Intersection{ from + delta * t + offset, n, t, shift / s.dt };
                    return;
                }
                const float closing = std::max({ n * da, n * db, n * dc });
                if (closing <= 0)
                    return;
                t += (distance - size) / closing;
            }
        };
        for (std::size_t base = 0; base < current.faces.size(); base += trianglesPerBlock)
        {
            const std::size_t i = base / trianglesPerBlock;
            if (i < old.blocks.size() && i < current.blocks.size())
            {
                auto bound = current.blocks[i];
                bound.expandBy(old.blocks[i]._min + oldOrigin);
                bound.expandBy(old.blocks[i]._max + oldOrigin);
                if (!bounds.intersects(bound))
                    continue;
            }
            const auto count = std::min<std::size_t>(current.faces.size() - base, trianglesPerBlock);
            if (checks)
                *checks += count;
            for (std::size_t j = base; j < base + count; ++j)
                test(old.faces[j], current.faces[j]);
        }
        return best;
    }
}
