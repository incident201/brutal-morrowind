#include "gripsurface.hpp"

#include "physicssystem.hpp"
#include "scenery.hpp"

#include <Jolt/Geometry/ClosestPoint.h>
#include <components/misc/convert.hpp>

#include <algorithm>
#include <cmath>

namespace MWPhysics
{
    unsigned GripSurface::build(unsigned begin, unsigned end)
    {
        const auto index = static_cast<unsigned>(nodes.size());
        Node node{ {}, begin, end };
        for (unsigned i = begin; i < end; ++i)
        {
            node.bounds.Encapsulate(faces[i].a);
            node.bounds.Encapsulate(faces[i].b);
            node.bounds.Encapsulate(faces[i].c);
        }
        nodes.push_back(node);
        if (end - begin > 6)
        {
            const unsigned axis = node.bounds.GetExtent().GetHighestComponentIndex();
            const auto midpoint = (begin + end) / 2;
            std::nth_element(faces.begin() + begin, faces.begin() + midpoint, faces.begin() + end,
                [axis](const Face& a, const Face& b) { return (a.a + a.b + a.c)[axis] < (b.a + b.b + b.c)[axis]; });
            node.left = build(begin, midpoint);
            node.right = build(midpoint, end);
            nodes[index] = node;
        }
        return index;
    }

    float GripSurface::clearance(const osg::Vec3f& point, osg::Vec3f* outward) const
    {
        constexpr float limit = 8.f;
        if (nodes.empty())
            return limit;
        const auto p = Misc::Convert::toJolt<JPH::Vec3>(point);
        float best = limit * limit;
        float sign = 1.f;
        const auto visit = [&](const auto& self, unsigned i) -> void {
            const auto& node = nodes[i];
            if (node.bounds.GetSqDistanceTo(p) >= best)
                return;
            if (node.left)
            {
                self(self, node.left);
                self(self, node.right);
                return;
            }
            for (unsigned j = node.begin; j < node.end; ++j)
            {
                const auto& t = faces[j];
                JPH::uint32 set;
                const auto nearest
                    = JPH::ClosestPoint::GetClosestPointOnTriangle<false>(t.a - p, t.b - p, t.c - p, set);
                const auto distance = nearest.LengthSq();
                if (distance < best)
                {
                    best = distance;
                    sign = nearest.Dot(t.normal) > .00001f ? -1.f : 1.f;
                    if (outward)
                        *outward = Misc::Convert::toOsg((-sign * nearest).NormalizedOr(t.normal));
                }
            }
        };
        visit(visit, 0);
        return std::sqrt(best) * sign;
    }

    GripSurface::Contact GripSurface::at(float x) const
    {
        Contact best{};
        float distance = std::numeric_limits<float>::max();
        for (const auto& edge : edges)
        {
            const auto v = edge.end - edge.start;
            const auto point = edge.start + v * std::clamp((x - edge.start.x()) / v.x(), 0.f, 1.f);
            const float dx = std::abs(point.x() - x);
            if (dx < distance - .005f || (dx <= distance + .005f && point.y() < best.point.y()))
            {
                best = { point, edge.inward };
                distance = dx;
            }
        }
        return best;
    }

    void measureGripSurface(
        HeldObjectGrip& grip, std::span<const SurfaceTriangle> triangles, float scale, Furnishing furnishing)
    {
        // Build once on pickup. Finger fitting uses the visible triangles,
        // including bevels, rather than a physics proxy or the item's AABB.
        auto surface = std::make_shared<GripSurface>();
        for (const auto& t : triangles)
        {
            const auto a = Misc::Convert::toJolt<JPH::Vec3>(t.a) * scale;
            const auto b = Misc::Convert::toJolt<JPH::Vec3>(t.b) * scale;
            const auto c = Misc::Convert::toJolt<JPH::Vec3>(t.c) * scale;
            const auto normal = (b - a).Cross(c - a);
            if (!normal.IsNaN() && normal.LengthSq() > .000001f && normal.LengthSq() < 1e16f)
                surface->faces.push_back({ a, b, c, normal.Normalized() });
        }
        if (!surface->faces.empty())
        {
            surface->build(0, static_cast<unsigned>(surface->faces.size()));
            grip.surface = surface;
        }
        if (!grip.dual || grip.shaft || grip.shield)
            return;
        grip.lengthAxis = 0;
        grip.depthAxis = 1;
        if (surface->faces.empty())
            return;

        // A grip on a side wall needs two opposing surfaces, not just
        // two points on the face that happens to be nearest the eye.
        const auto section = [&](float z, auto&& accept) {
            for (const auto& face : surface->faces)
            {
                const osg::Vec3f vertices[]
                    = { Misc::Convert::toOsg(face.a), Misc::Convert::toOsg(face.b), Misc::Convert::toOsg(face.c) };
                osg::Vec3f ends[2];
                unsigned n = 0;
                for (unsigned i = 0; i < 3; ++i)
                {
                    const auto& a = vertices[i];
                    const auto& b = vertices[(i + 1) % 3];
                    if ((a.z() < z) != (b.z() < z))
                        ends[n++] = a + (b - a) * ((z - a.z()) / (b.z() - a.z()));
                }
                if (n == 2)
                    accept(ends[0], ends[1], -Misc::Convert::toOsg(face.normal));
            }
        };
        using Support = GripSurface::Support;
        const auto setPads = [&](Support kind, GripSurface::Contact a, GripSurface::Contact b) {
            surface->support = kind;
            surface->pads = { a, b };
            grip.span = (a.point - b.point).length() * .5f;
            grip.contact = (a.point + b.point) * .5f;
        };
        const float front = grip.center.y() - grip.half.y();
        const float top = grip.center.z() + grip.half.z();
        const bool wideSides = furnishing == Furnishing::Crate || furnishing == Furnishing::Barrel
            || furnishing == Furnishing::Basket || furnishing == Furnishing::Chest
            || furnishing == Furnishing::OpenCrate;
        const bool cradle = furnishing == Furnishing::Chest && grip.half.z() <= 10.f;
        if (!cradle && grip.half.x() <= (wideSides ? 36.f : 23.f) && grip.half.z() >= 3.f)
        {
            float best = std::numeric_limits<float>::max();
            const bool large = grip.half.x() > 23.f;
            const auto prefer = std::min(grip.half.z() + 1.7f, large ? 11.5f : 7.7f);
            // The outermost point can be a handle, knot or protruding hoop.
            // Test a palm-sized patch as well as the central cross section.
            const auto patchPenalty = [&](const GripSurface::Contact& pad) {
                auto normal = pad.inward;
                normal.z() = 0.f;
                normal.normalize();
                const auto forward = osg::Vec3f(normal.x() < 0.f ? normal.y() : -normal.y(), std::abs(normal.x()), 0.f);
                float error = 0.f;
                for (float height : { -2.7f, 0.f, 2.7f })
                    for (float offset : { -1.6f, 1.5f, 4.f })
                    {
                        const auto point = pad.point - normal * 1.15f + forward * offset + osg::Vec3f(0, 0, height);
                        const float gap = surface->clearance(point);
                        error += std::min(5.f, std::abs(gap - 1.15f)) + 3.f * std::max(.7f - gap, 0.f);
                    }
                return error;
            };
            for (float drop : { prefer, 4.f, 6.f, 10.f, 13.f, 16.f, 19.f, 22.f, grip.half.z() })
            {
                if (drop >= 2.f * grip.half.z() - 1.f)
                    continue;
                for (float offset :
                    { 1.8f, 3.5f, 6.f, 10.f, 13.f, grip.half.y() * .65f, grip.half.y() * .82f, grip.half.y() })
                {
                    const float y = front + offset;
                    std::array<GripSurface::Contact, 2> pads{};
                    section(top - drop, [&](auto a, auto b, const osg::Vec3f& inward) {
                        if (std::abs(a.y() - b.y()) < .001f || y < std::min(a.y(), b.y()) || y > std::max(a.y(), b.y()))
                            return;
                        const float side = inward.x() < 0.f ? 1.f : -1.f;
                        const auto point = a + (b - a) * ((y - a.y()) / (b.y() - a.y()));
                        auto& contact = pads[side > 0 ? 0 : 1];
                        if (side * (point.x() - grip.center.x()) > 1.f
                            && (contact.inward.length2() == 0.f || side * (point.x() - contact.point.x()) > 0.f))
                            contact = { point, inward };
                    });
                    auto& [a, b] = pads;
                    const float width = (a.point.x() - b.point.x()) * .5f;
                    if (std::min(-a.inward.x(), b.inward.x()) < .58f || width < 4.f || width > 34.5f)
                        continue;
                    const float fit = (grip.half.z() > 21.f ? .7f : 1.1f) * (grip.half.x() - width) + .30f * offset
                        + (grip.half.z() > 21.f ? .95f : .65f) * std::abs(drop - prefer)
                        + 1.7f * (2.f + a.inward.x() - b.inward.x()) + (large && offset > 2.f ? .14f * offset : 0.f);
                    if (fit >= best)
                        continue;
                    const float score = fit + .55f * (patchPenalty(a) + patchPenalty(b));
                    if (score < best)
                    {
                        best = score;
                        setPads(Support::Sides, a, b);
                    }
                }
            }
            if (surface->broad())
                return;
        }

        // Wide pieces are carried by a reachable edge. A thin parcel is
        // supported from below. For tall pieces keep fingers over the rim.
        const bool base = cradle || grip.half.z() < 8.f;
        float best = std::numeric_limits<float>::max();
        GripSurface slice;
        for (float inset : { .12f, .8f, 1.8f, 3.f, 5.f, 8.f, 12.f, 16.f, grip.half.z() })
        {
            if (inset > grip.half.z())
                continue;
            const float height = (base ? -1.f : 1.f) * (grip.half.z() - inset);
            slice.edges.clear();
            section(grip.center.z() + height, [&](auto a, auto b, const osg::Vec3f& inward) {
                if (std::abs(b.x() - a.x()) > .001f && inward.y() > .02f)
                    slice.edges.push_back({ a, b, inward });
            });
            if (slice.edges.empty())
                continue;
            // The lid can be much wider than the floor of a small chest.
            // Brace the thumbs just outside the bottom edges, with the
            // knuckles and the finger pads actually supporting the floor.
            float span = std::clamp(grip.half.x() * .65f, 3.f, 15.f);
            if (cradle)
            {
                const auto right = slice.at(grip.center.x() + grip.half.x());
                const auto left = slice.at(grip.center.x() - grip.half.x());
                span = std::clamp(.5f * (right.point.x() - left.point.x()) - 2.06f, 3.f, 22.f);
            }
            auto a = slice.at(grip.center.x() + span);
            auto b = slice.at(grip.center.x() - span);
            const float width = (a.point.x() - b.point.x()) * .5f;
            if (width < 1.f)
                continue;
            const float score = std::abs(a.point.y() - b.point.y()) + .80f * inset + 2.5f * std::abs(width - span)
                + .20f * (a.point.y() + b.point.y() - 2.f * front);
            if (score < best)
            {
                best = score;
                setPads(cradle ? Support::Cradle : base ? Support::Base : Support::Rim, a, b);
                surface->edges = slice.edges;
            }
        }
    }
}
