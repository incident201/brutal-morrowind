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
            if (node.bounds.GetSqDistanceTo(p) > best + .00001f)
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
                // A convex edge can be reached through either of its
                // triangles. Prefer the visible face on equal distances.
                const bool outside = nearest.Dot(t.normal) <= .00001f || !nodes.front().bounds.Contains(p);
                if (distance < best - .00001f || (distance <= best + .00001f && sign < 0.f && outside))
                {
                    best = distance;
                    sign = outside ? 1.f : -1.f;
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

    namespace
    {
        // A hoop, a seat or a curved backrest may overhang the central
        // cross section. Cast from outside, keeping the outermost face.
        template <unsigned Axis>
        float extentAlong(const GripSurface& surface, const osg::Vec3f& point, float side)
        {
            constexpr unsigned i = (Axis + 1) % 3, j = (Axis + 2) % 3;
            float extent = -std::numeric_limits<float>::max();
            const auto testFace = [&](const GripSurface::Face& face) {
                if (face.normal[Axis] * side < .001f)
                    return;
                const auto a = face.b - face.a;
                const auto b = face.c - face.a;
                const float y = point[i] - face.a[i];
                const float z = point[j] - face.a[j];
                const float det = a[i] * b[j] - a[j] * b[i];
                if (std::abs(det) < .00001f)
                    return;
                const float u = (y * b[j] - z * b[i]) / det;
                const float v = (z * a[i] - y * a[j]) / det;
                if (u >= 0.f && v >= 0.f && u + v <= 1.f)
                    extent = std::max(extent, side * (face.a[Axis] + u * a[Axis] + v * b[Axis] - point[Axis]));
            };
            if (surface.nodes.empty())
            {
                for (const auto& face : surface.faces)
                    testFace(face);
                return extent;
            }
            const auto visit = [&](const auto& self, unsigned idx) -> void {
                const auto& node = surface.nodes[idx];
                if (point[i] < node.bounds.mMin[i] - 1e-4f || point[i] > node.bounds.mMax[i] + 1e-4f
                    || point[j] < node.bounds.mMin[j] - 1e-4f || point[j] > node.bounds.mMax[j] + 1e-4f)
                    return;
                const float maxBound = side > 0.f ? (node.bounds.mMax[Axis] - point[Axis])
                                                  : (point[Axis] - node.bounds.mMin[Axis]);
                if (maxBound <= extent)
                    return;
                if (node.left)
                {
                    self(self, node.left);
                    self(self, node.right);
                    return;
                }
                for (unsigned f = node.begin; f < node.end; ++f)
                    testFace(surface.faces[f]);
            };
            visit(visit, 0);
            return extent;
        }

        template <unsigned Axis>
        float fitPad(const GripSurface& surface, const osg::Vec3f& center, const osg::Vec3f& inward,
            const osg::Vec3f& forward, const osg::Vec3f& thumb, float side)
        {
            // Approximate the fleshy heel, thumb socket and knuckle line
            // in the hand's frame. Only the clearance along the closing
            // axis is shared by the digits. Each hand fits independently.
            const osg::Vec3f samples[] = { { .82f, -6.5f, -1.f }, { .81f, -5.2f, .2f }, { .84f, -5.1f, -1.78f },
                { .52f, -5.2f, 1.95f }, { 1.18f, -3.3f, 1.54f }, { 1.34f, -2.37f, 2.8f }, { .87f, -2.33f, -1.9f },
                { 1.35f, -1.14f, 2.55f }, { 1.f, -1.42f, 3.6f }, { 1.22f, 0.f, 2.38f }, { 1.16f, -1.6f, 1.4f },
                { 1.06f, -1.8f, .4f }, { .94f, -.3f, .85f }, { .8f, -.25f, -.74f }, { .93f, -1.3f, -1.33f },
                { .95f, -1.3f, -.55f }, { .8f, 0.f, -2.1f }, { .94f, -.3f, 0.f }, { .56f, 1.3f, -2.4f },
                { .58f, 1.3f, -.8f }, { .58f, 1.3f, .8f }, { .64f, 1.3f, 2.4f } };
            float width = -std::numeric_limits<float>::max();
            for (const auto& sample : samples)
            {
                const auto point = center + inward * sample.x() + forward * sample.y() + thumb * sample.z();
                width = std::max(width, extentAlong<Axis>(surface, point, side) + .12f);
            }
            return width;
        }

        void fitSidePad(const GripSurface& surface, GripSurface::Contact& pad)
        {
            auto inward = pad.inward;
            inward.z() = 0.f;
            inward.normalize();
            const float side = inward.x() < 0.f ? 1.f : -1.f;
            const auto forward = osg::Vec3f(side * inward.y(), std::abs(inward.x()), 0.f);
            pad.standOff = std::max(.35f, fitPad<0>(surface, pad.point, inward, forward, { 0, 0, 1 }, side));
            // Reject reaches that would thread the fingers through another
            // post or handle beyond the chosen pair of surfaces.
            for (float distance : { 2.8f, 5.f, 7.7f })
                for (float height : { -2.f, -1.f, 0.f, 1.f, 2.f })
                {
                    const auto tip = pad.point + forward * distance + osg::Vec3f(0, 0, height);
                    if (extentAlong<0>(surface, tip, side) > pad.standOff + .6f)
                    {
                        pad.standOff = 5.f;
                        return;
                    }
                }
        }

        bool fitBottleNeck(const GripSurface& surface, HeldObjectGrip& grip, BottleHint hint)
        {
            const float top = grip.center.z() + grip.half.z();
            const float body = std::min(grip.half.x(), grip.half.y());
            if (grip.half.z() < 7.f || grip.half.z() > 20.f || body < 2.f || body > 10.f)
                return false;
            // Many drinks only identify the contents in their record and
            // model names. Look for an actual seal near the top of a full
            // vessel. Open decanters and off-centre spouts stay upright.
            if (hint == BottleHint::Consumable && extentAlong<2>(surface, grip.center, 1.f) < grip.half.z() - .75f)
                return false;

            // Sample actual triangle edges. Sparse vertices can put a
            // nominally narrow grip on a shoulder or on the stopper.
            constexpr float step = .5f;
            std::array<osg::BoundingBoxf, 27> slices;
            for (const auto& face : surface.faces)
            {
                const JPH::Vec3 vertices[] = { face.a, face.b, face.c };
                for (int i = 0; i < 3; ++i)
                {
                    auto a = vertices[i], b = vertices[(i + 1) % 3];
                    if (a.GetZ() < b.GetZ())
                        std::swap(a, b);
                    if (a.GetZ() - b.GetZ() < .0001f)
                        continue;
                    for (std::size_t j = 0; j < slices.size(); ++j)
                    {
                        const float z = top - float(j) * step;
                        if (z <= a.GetZ() && z >= b.GetZ())
                        {
                            const float t = (z - a.GetZ()) / (b.GetZ() - a.GetZ());
                            slices[j].expandBy(Misc::Convert::toOsg(a + (b - a) * t));
                        }
                    }
                }
            }

            // Fit a full hand between the lip and the shoulder, including
            // the thumb on the body side. A handle crossing this interval
            // or an abrupt flare makes a two-handed hold more appropriate.
            float best = std::numeric_limits<float>::max();
            for (std::size_t i = 6; i + 7 < slices.size() && float(i) * step < grip.half.z(); ++i)
            {
                osg::BoundingBoxf band;
                float narrowest = body;
                for (std::size_t j = i - 5; j <= i + 7; ++j)
                {
                    const auto& slice = slices[j];
                    if (!slice.valid())
                    {
                        narrowest = 0.f;
                        break;
                    }
                    band.expandBy(slice);
                    const auto size = slice._max - slice._min;
                    narrowest = std::min(narrowest, .5f * std::min(size.x(), size.y()));
                }
                if (narrowest < .65f)
                    continue;
                const auto half = (band._max - band._min) * .5f;
                if (hint == BottleHint::Consumable)
                {
                    auto offset = band.center() - grip.center;
                    offset.z() = 0.f;
                    if (offset.length2() > 1.f)
                        continue;
                }
                const float radius = std::max(half.x(), half.y());
                if (radius > std::min(3.1f, body * .67f) || radius - narrowest > 1.15f)
                    continue;
                const float score = radius - narrowest + .18f * std::abs(float(i) * step - 5.f);
                if (score >= best)
                    continue;
                best = score;
                grip.contact = band.center();
                grip.contact.z() = top - float(i) * step;
                grip.thickness = radius;
            }
            if (best == std::numeric_limits<float>::max())
                return false;
            grip.dual = false;
            grip.shaft = false;
            grip.narrowEnd = true;
            grip.lengthAxis = 2;
            grip.depthAxis = 0;
            return true;
        }
    }

    void measureGripSurface(HeldObjectGrip& grip, std::span<const SurfaceTriangle> triangles, float scale,
        Furnishing furnishing, BottleHint bottle)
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
        // Some small flat pickups have only the upper skin. A finger
        // reaching through the open underside must not curl into the
        // model. Use its projected footprint as a palm support, keeping
        // the silhouette instead of filling the entire bounding box.
        if (!grip.dual && !grip.narrowEnd && grip.depthAxis == 2 && grip.half.z() < 3.f)
        {
            float missingArea = 0.f;
            for (const auto& face : surface->faces)
                missingArea += (face.b - face.a).Cross(face.c - face.a).GetZ() * .5f;
            if (missingArea > 2.f * grip.half.x() * grip.half.y())
            {
                const float bottom = grip.center.z() - grip.half.z();
                const auto project = [bottom](JPH::Vec3 p) { return JPH::Vec3(p.GetX(), p.GetY(), bottom); };
                const auto count = surface->faces.size();
                for (std::size_t i = 0; i < count; ++i)
                {
                    const auto& face = surface->faces[i];
                    if (face.normal.GetZ() > .001f)
                        surface->faces.push_back(
                            { project(face.a), project(face.c), project(face.b), -JPH::Vec3::sAxisZ() });
                }
            }
        }
        if (!surface->faces.empty())
        {
            surface->nodes.reserve(surface->faces.size());
            surface->build(0, static_cast<unsigned>(surface->faces.size()));
            grip.surface = surface;
        }
        if (grip.shield || surface->faces.empty())
            return;
        if (bottle != BottleHint::None && fitBottleNeck(*surface, grip, bottle))
        {
            surface->bottleNeck = true;
            return;
        }
        const bool drink = bottle == BottleHint::Consumable && grip.half.z() >= 7.f;
        const auto narrow = std::min(grip.half.x(), grip.half.y());
        const bool uprightVessel = narrow >= 4.f
            && (drink || (grip.narrowEnd && grip.lengthAxis == 2 && grip.contact.z() > grip.center.z()));
        if (uprightVessel)
        {
            // A lid or jug handle can mimic a neck. Support a small
            // vessel from below and a wider one by the two walls.
            grip.dual = (drink ? narrow : std::max(grip.half.x(), grip.half.y())) > 5.5f;
            grip.shaft = false;
            grip.narrowEnd = false;
            grip.contact = grip.center;
            grip.thickness = 0.f;
            grip.span = grip.half.x();
            if (!grip.dual)
            {
                grip.lengthAxis = grip.half.x() >= grip.half.y() ? 0 : 1;
                grip.depthAxis = 2;
                grip.contact.z() -= grip.half.z();
                grip.thickness = grip.half[grip.lengthAxis];
            }
        }
        if (!grip.dual)
        {
            if (!grip.narrowEnd && grip.depthAxis == 2)
            {
                // A small cup can fit between the knuckles and the heel
                // of the hand. Place its actual base on the fleshy pad.
                const osg::Vec3f normal(0, 0, 1);
                osg::Vec3f along;
                along[grip.lengthAxis] = 1.f;
                surface->pads[0].standOff
                    = std::clamp(fitPad<2>(*surface, grip.contact, normal, along, along ^ normal, -1.f), .35f, 1.55f);
            }
            else if (grip.narrowEnd && grip.lengthAxis == 2 && grip.contact.z() < grip.center.z() && !grip.uprightLight)
            {
                // Keep the little finger above a goblet's flared foot.
                float lower = grip.contact.z(), upper = grip.center.z();
                for (const auto& face : surface->faces)
                    for (const auto& v : { face.a, face.b, face.c })
                        if (std::abs(v.GetX() - grip.contact.x()) > grip.thickness + .6f)
                        {
                            if (v.GetZ() < grip.contact.z())
                                lower = std::max(lower, v.GetZ() + 4.f);
                            else
                                upper = std::min(upper, v.GetZ() - 3.75f);
                        }
                if (lower <= upper)
                    grip.contact.z() = lower;
            }
            return;
        }

        const auto section = [&](int axis, float plane, auto&& accept) {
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
                    if ((a[axis] < plane) != (b[axis] < plane))
                        ends[n++] = a + (b - a) * ((plane - a[axis]) / (b[axis] - a[axis]));
                }
                if (n == 2)
                    accept(ends[0], ends[1], -Misc::Convert::toOsg(face.normal));
            }
        };
        if (grip.shaft)
        {
            if (grip.uprightLight && grip.lengthAxis == 2)
            {
                // Tall floor candelabra and lamp stands have a narrow central stem between
                // a wide tripod base and burning candles/trays at the top. Find a clean
                // two-hand vertical pole segment well below the flame zone.
                const float height = grip.half.z() * 2.f;
                const float zBottom = grip.center.z() - grip.half.z();
                const float zMinSafe = zBottom + height * .16f;
                const float zMaxSafe = zBottom + height * .78f;
                const auto measureSlice = [&](float z, osg::Vec2f& centerXY, float& radius) {
                    float minX = std::numeric_limits<float>::max(), maxX = -std::numeric_limits<float>::max();
                    float minY = std::numeric_limits<float>::max(), maxY = -std::numeric_limits<float>::max();
                    unsigned count = 0;
                    section(2, z, [&](auto a, auto b, const auto&) {
                        for (const auto& p : { a, b })
                        {
                            minX = std::min(minX, p.x());
                            maxX = std::max(maxX, p.x());
                            minY = std::min(minY, p.y());
                            maxY = std::max(maxY, p.y());
                            ++count;
                        }
                    });
                    if (count == 0)
                        return false;
                    centerXY.set((minX + maxX) * .5f, (minY + maxY) * .5f);
                    radius = std::max(maxX - minX, maxY - minY) * .5f;
                    return radius > .25f;
                };
                constexpr float maxPoleRadius = 5.5f;
                float bestScore = std::numeric_limits<float>::max();
                float bestMidZ = grip.center.z();
                float bestSpan = 0.f;
                float bestRadius = 0.f;
                osg::Vec2f bestXY(grip.center.x(), grip.center.y());
                const float preferredZ = zBottom + height * (height >= 60.f ? .56f : .50f);
                const auto measureBand = [&](float zCenter, osg::Vec2f& centerXY, float& maxR) {
                    if (!measureSlice(zCenter, centerXY, maxR))
                        return false;
                    for (float dz : { -3.5f, 3.5f })
                    {
                        osg::Vec2f c;
                        float r = 0.f;
                        if (measureSlice(zCenter + dz, c, r))
                            maxR = std::max(maxR, r);
                    }
                    return true;
                };
                for (float candidateSpan : { 6.8f, 5.5f, 4.5f })
                {
                    const float loStart = zMinSafe + candidateSpan;
                    const float hiEnd = zMaxSafe - candidateSpan;
                    if (loStart > hiEnd)
                        continue;
                    constexpr int steps = 16;
                    for (int i = 0; i <= steps; ++i)
                    {
                        const float midZ = loStart + (hiEnd - loStart) * (float(i) / float(steps));
                        osg::Vec2f cLo, cMid, cHi;
                        float rLo = 0.f, rMid = 0.f, rHi = 0.f;
                        if (!measureBand(midZ - candidateSpan, cLo, rLo)
                            || !measureSlice(midZ, cMid, rMid)
                            || !measureBand(midZ + candidateSpan, cHi, rHi))
                            continue;
                        const float worstR = std::max({ rLo, rMid, rHi });
                        if (worstR > maxPoleRadius)
                            continue;
                        // Prefer a slim continuous stem close to comfortable chest-carry height,
                        // avoiding decorative collars/flares across the full palm width.
                        const float score = worstR * 4.f + std::abs(midZ - preferredZ) * .12f
                            + (cHi - cLo).length() * 2.f - candidateSpan * .35f;
                        if (score < bestScore)
                        {
                            bestScore = score;
                            bestMidZ = midZ;
                            bestSpan = candidateSpan;
                            bestRadius = worstR;
                            bestXY = cMid;
                        }
                    }
                    if (bestSpan > 0.f)
                        break;
                }
                if (bestSpan > 0.f)
                {
                    grip.contact.set(bestXY.x(), bestXY.y(), bestMidZ);
                    grip.span = bestSpan;
                    grip.thickness = std::clamp(bestRadius, .8f, 4.5f);
                    grip.shaft = true;
                    grip.uprightShaft = true;
                    grip.lengthAxis = 2;
                    grip.depthAxis = 1;
                    return;
                }
                grip.shaft = false;
                grip.uprightShaft = false;
                grip.contact = grip.center;
                grip.thickness = 0.f;
                grip.span = grip.half.x();
            }
            else
            {
                // A narrow neck does not mean that two fists can wrap around
                // a bottle. Measure actual cross-section centroids and radii
                // at both hand centres so off-axis broom bristles / shovel blades
                // do not disqualify a clean wooden handle.
                const int axis = grip.lengthAxis;
                const int u = (axis + 1) % 3, v = (axis + 2) % 3;
                const auto measureAt = [&](float plane, osg::Vec3f& outCenter, float& outRadius) {
                    float minU = std::numeric_limits<float>::max(), maxU = -std::numeric_limits<float>::max();
                    float minV = std::numeric_limits<float>::max(), maxV = -std::numeric_limits<float>::max();
                    unsigned count = 0;
                    section(axis, plane, [&](auto a, auto b, const auto&) {
                        for (const auto& p : { a, b })
                        {
                            minU = std::min(minU, p[u]);
                            maxU = std::max(maxU, p[u]);
                            minV = std::min(minV, p[v]);
                            maxV = std::max(maxV, p[v]);
                            ++count;
                        }
                    });
                    if (!count)
                        return false;
                    outCenter = grip.contact;
                    outCenter[axis] = plane;
                    outCenter[u] = (minU + maxU) * .5f;
                    outCenter[v] = (minV + maxV) * .5f;
                    outRadius = std::max(maxU - minU, maxV - minV) * .5f;
                    return outRadius > .25f;
                };
                constexpr float maxRadius = 4.f;
                const float baseAlong = grip.contact[axis];
                const float halfLen = grip.half[axis];
                bool fitted = false;
                for (float shift : { 0.f, -.18f * halfLen, .18f * halfLen })
                {
                    if (fitted)
                        break;
                    const float cAlong = baseAlong + shift;
                    for (float candSpan : { grip.span, std::min(grip.span, 10.f), std::min(grip.span, 7.5f) })
                    {
                        if (candSpan < 4.f)
                            continue;
                        osg::Vec3f cLo, cHi;
                        float rLo = 0.f, rHi = 0.f;
                        if (measureAt(cAlong - candSpan, cLo, rLo) && measureAt(cAlong + candSpan, cHi, rHi)
                            && rLo <= maxRadius && rHi <= maxRadius)
                        {
                            grip.contact = (cLo + cHi) * .5f;
                            grip.span = candSpan;
                            grip.thickness = (grip.uprightShaft && !grip.uprightLight)
                                ? std::min(std::max(rLo, rHi), 1.45f)
                                : std::max(rLo, rHi);
                            fitted = true;
                            break;
                        }
                    }
                }
                if (fitted)
                    return;
                grip.shaft = false;
                grip.uprightShaft = false;
                grip.contact = grip.center;
                grip.thickness = 0.f;
                grip.span = grip.half.x();
            }
        }
        grip.lengthAxis = 0;
        grip.depthAxis = 1;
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
            || furnishing == Furnishing::OpenCrate || furnishing == Furnishing::Urn;
        const bool isBasket = furnishing == Furnishing::Basket;
        const bool stool = furnishing == Furnishing::Stool;
        const bool cradle = furnishing == Furnishing::Chest && grip.half.z() <= 7.5f;
        // A shallow dish with a flared lip rests in the palms. Trying
        // to pinch its thin upper edge leaves the palms clear of the bowl.
        const bool dish = furnishing == Furnishing::Fixed && grip.half.z() < 8.f
            && std::min(grip.half.x(), grip.half.y()) > 1.8f * grip.half.z();
        // Splayed legs can be wider than the seat. Check reach against
        // the two actual edges before falling back to the front rim.
        const bool wideBasket = isBasket && grip.half.x() > 26.f;
        const float maxSideHalf = isBasket ? 52.f : (furnishing == Furnishing::Chest ? 44.f : (wideSides ? 36.f : 23.f));
        if (!cradle && !dish && !wideBasket && (stool || grip.half.x() <= maxSideHalf)
            && grip.half.z() >= (isBasket ? 2.f : 3.f))
        {
            float best = std::numeric_limits<float>::max();
            const bool large = grip.half.x() > 23.f;
            const auto prefer = stool ? 2.38f
                : isBasket ? std::min(grip.half.z() * .55f, 6.f)
                : furnishing == Furnishing::Urn ? std::clamp(grip.half.z() * .85f, 12.f, 26.f)
                : furnishing == Furnishing::Fixed ? std::clamp(grip.half.z() + 1.f, 7.7f, 17.f)
                                                  : std::min(grip.half.z() + 1.7f, large ? 11.5f : 7.7f);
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
                        const auto patch = pad.point + forward * offset + osg::Vec3f(0, 0, height);
                        const auto point = patch - normal * 1.15f;
                        const float gap = surface->clearance(point);
                        error += std::min(5.f, std::abs(gap - 1.15f)) + 3.f * std::max(.7f - gap, 0.f);
                        // A kettle spout or jug handle can be closer than
                        // the vessel itself. Prefer a continuous support
                        // spanning the hand over a point near the tip.
                        if (furnishing == Furnishing::Fixed)
                        {
                            const float side = normal.x() < 0.f ? 1.f : -1.f;
                            const float step = extentAlong<0>(*surface, patch, side);
                            error += std::min(6.f, std::abs(step));
                        }
                    }
                return error;
            };
            for (float drop : { prefer, 4.f, 6.f, 10.f, 13.f, 16.f, 19.f, 22.f, grip.half.z() })
            {
                // On wide stools only the seat is a valid pair of side
                // contacts. A lower cross section can pick up two legs.
                if (stool && large && drop > prefer)
                    continue;
                // Brace a tall jug below its handles and flared mouth.
                if (drop >= 2.f * grip.half.z() - 1.f || (drink && drop < .85f * grip.half.z()))
                    continue;
                for (float offset :
                    { 1.8f, 3.5f, 6.f, 10.f, 13.f, grip.half.y() * .65f, grip.half.y() * .82f, grip.half.y() })
                {
                    const float y = front + offset;
                    std::array<GripSurface::Contact, 2> pads{};
                    section(2, top - drop, [&](auto a, auto b, const osg::Vec3f& inward) {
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
                    const float maxWidth = stool ? 27.f : (isBasket ? 50.f : (furnishing == Furnishing::Chest ? 42.f : 34.5f));
                    if (std::min(-a.inward.x(), b.inward.x()) < (isBasket ? .42f : .58f) || width < 4.f
                        || width > maxWidth)
                        continue;
                    float fit = (grip.half.z() > 21.f ? .7f : 1.1f) * (grip.half.x() - width) + .30f * offset
                        + (grip.half.z() > 21.f ? .95f : .65f) * std::abs(drop - prefer)
                        + 1.7f * (2.f + a.inward.x() - b.inward.x()) + (large && offset > 2.f ? .14f * offset : 0.f);
                    // Keep the palm on the near half of a rounded vessel.
                    // A rear-facing facet reaches over the widest part of
                    // the pot, driving its rim into the hand during closure.
                    if (uprightVessel)
                        fit += 8.f * std::max(0.f, -std::min(a.inward.y(), b.inward.y()));
                    if (fit >= best)
                        continue;
                    float score = fit + .55f * (patchPenalty(a) + patchPenalty(b));
                    if (score >= best)
                        continue;
                    if (offset >= 3.f || std::abs(a.inward.y()) >= .12f)
                    {
                        fitSidePad(*surface, a);
                        fitSidePad(*surface, b);
                        // Avoid reaching under an overhang into the frame
                        // of a chair, and avoid gripping a handle by its tip.
                        const float reach = std::max(a.standOff, b.standOff);
                        if (reach > (isBasket ? 5.5f : 3.8f))
                            continue;
                        score += 1.5f * std::max(0.f, reach - 1.95f);
                    }
                    if (score < best)
                    {
                        best = score;
                        setPads(stool && drop <= 5.f ? Support::Seat : Support::Sides, a, b);
                    }
                }
            }
            if (surface->broad())
            {
                if (furnishing == Furnishing::Fixed)
                {
                    // A narrow projection (e.g. a rising spout) can slip
                    // between pad samples. Brace the palm against its tip.
                    for (auto& pad : surface->pads)
                    {
                        const float side = pad.inward.x() < 0.f ? 1.f : -1.f;
                        if (extentAlong<0>(*surface, pad.point - osg::Vec3f(0, 2.4f, 0), side) >= -3.5f
                            || extentAlong<0>(*surface, pad.point + osg::Vec3f(0, 2.4f, 0), side) >= -3.5f)
                            continue;
                        for (float height = -2.f; height <= 2.5f; height += .25f)
                        {
                            const float tip = extentAlong<0>(*surface, pad.point + osg::Vec3f(0, 0, height), side);
                            pad.standOff = std::max(pad.standOff, tip + .68f);
                        }
                    }
                }
                return;
            }
        }

        // Wide pieces are carried by a reachable edge. A thin parcel is
        // supported from below. For tall pieces keep fingers over the rim,
        // except upright lights whose top carries burning candles/flames.
        const bool base = cradle || drink || grip.uprightLight || grip.half.z() < 8.f
            || (furnishing == Furnishing::Fixed && grip.half.z() <= std::max(grip.half.x(), grip.half.y()));
        float best = std::numeric_limits<float>::max();
        GripSurface slice;
        for (float inset : { .12f, .8f, 1.8f, 3.f, 5.f, 8.f, 12.f, 16.f, grip.half.z() })
        {
            if (inset > grip.half.z())
                continue;
            const float height = (base ? -1.f : 1.f) * (grip.half.z() - inset);
            slice.edges.clear();
            section(2, grip.center.z() + height, [&](auto a, auto b, const osg::Vec3f& inward) {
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
        if (surface->broad() && !cradle)
        {
            const float side = base ? -1.f : 1.f;
            for (auto& pad : surface->pads)
            {
                const float hand = pad.point.x() > grip.center.x() ? 1.f : -1.f;
                const float z = fitPad<2>(*surface, pad.point - osg::Vec3f(0, .55f, 0), { 0, 0, -side }, { 0, 1, 0 },
                    { -hand * side, 0, 0 }, side);
                const bool thinSheet = base && furnishing == Furnishing::Fixed && grip.half.z() < 1.5f;
                const bool waxCluster = base && grip.uprightLight;
                pad.standOff = waxCluster ? 2.65f
                    : (z < -4.f ? .85f : std::clamp(z, thinSheet ? .65f : -3.6f, 3.8f));
            }
        }
    }
}
