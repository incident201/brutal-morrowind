#include "sceneryshape.hpp"

#include "../mwworld/surfacematerial.hpp"

#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace MWPhysics
{
    namespace
    {
        using Bounds = osg::BoundingBoxf;
        using Point = osg::Vec3f;
        using Mesh = std::span<const SurfaceTriangle>;
        using Misc::Convert::toJolt;

        // A replacer can reuse the path of a closed mesh while omitting its
        // normally hidden faces. Rasterize the two exterior surfaces per axis,
        // once per model. Empty rays through open furniture are harmless.
        bool closedSurfaces(Mesh mesh, const Bounds& bounds)
        {
            constexpr int side = 29;
            struct Depth
            {
                float front = std::numeric_limits<float>::max();
                float back = -std::numeric_limits<float>::max();
                float nearest = std::numeric_limits<float>::max();
                float farthest = -std::numeric_limits<float>::max();
            };
            for (int axis = 0; axis < 3; ++axis)
            {
                std::array<Depth, side * side> pixels{};
                const int u = (axis + 1) % 3, v = (axis + 2) % 3;
                const Point step = (bounds._max - bounds._min) / float(side);
                for (const auto& t : mesh)
                {
                    const auto e = t.b - t.a, f = t.c - t.a;
                    const float area = e[u] * f[v] - e[v] * f[u];
                    if (std::abs(area) < 1e-6f)
                        continue;
                    const auto project = [&](int i, float coordinate) {
                        return std::clamp(int((coordinate - bounds._min[i]) / step[i]), 0, side - 1);
                    };
                    const int x0 = project(u, std::min({ t.a[u], t.b[u], t.c[u] }));
                    const int x1 = project(u, std::max({ t.a[u], t.b[u], t.c[u] }));
                    const int y0 = project(v, std::min({ t.a[v], t.b[v], t.c[v] }));
                    const int y1 = project(v, std::max({ t.a[v], t.b[v], t.c[v] }));
                    for (int y = y0; y <= y1; ++y)
                        for (int x = x0; x <= x1; ++x)
                        {
                            const float a = bounds._min[u] + (x + .41f) * step[u] - t.a[u];
                            const float b = bounds._min[v] + (y + .59f) * step[v] - t.a[v];
                            const float s = (a * f[v] - b * f[u]) / area;
                            const float r = (b * e[u] - a * e[v]) / area;
                            if (s < -1e-5f || r < -1e-5f || s + r > 1.00001f)
                                continue;
                            auto& ray = pixels[x + y * side];
                            const float z = t.a[axis] + e[axis] * s + f[axis] * r;
                            ray.nearest = std::min(ray.nearest, z);
                            ray.farthest = std::max(ray.farthest, z);
                            if (area < 0.f)
                                ray.front = std::min(ray.front, z);
                            else
                                ray.back = std::max(ray.back, z);
                        }
                }
                unsigned covered = 0, missingFront = 0, missingBack = 0;
                for (const auto& ray : pixels)
                {
                    if (ray.front == std::numeric_limits<float>::max()
                        && ray.back == -std::numeric_limits<float>::max())
                        continue;
                    ++covered;
                    // An inner shelf or brace can have the correct winding
                    // while the actual back panel in front of it is absent.
                    if (ray.front > ray.nearest + .25f)
                        ++missingFront;
                    if (ray.back < ray.farthest - .25f)
                        ++missingBack;
                }
                if (!covered || std::max(missingFront, missingBack) > std::max(1u, covered / 32))
                    return false;
            }
            return true;
        }

        JPH::ShapeRefC hull(const std::vector<Point>& points)
        {
            if (points.size() < 4)
                return {};
            // Deduplicate identical vertices and use a Morrowind-scale hull tolerance
            // (~0.7 mm instead of Jolt's 1e-3 meter default = 0.014 mm).
            std::vector<Point> unique = points;
            std::sort(unique.begin(), unique.end(), [](const Point& a, const Point& b) {
                if (a.x() != b.x()) return a.x() < b.x();
                if (a.y() != b.y()) return a.y() < b.y();
                return a.z() < b.z();
            });
            unique.erase(std::unique(unique.begin(), unique.end(), [](const Point& a, const Point& b) {
                return (a - b).length2() < 1e-4f;
            }), unique.end());
            if (unique.size() < 4)
                return {};
            JPH::ConvexHullShapeSettings settings;
            settings.mMaxConvexRadius = .12f;
            settings.mHullTolerance = .05f;
            settings.mPoints.reserve(unique.size());
            for (const Point& point : unique)
                settings.mPoints.push_back(toJolt<JPH::Vec3>(point));
            const auto result = settings.Create();
            if (!result.IsValid() || result.Get()->GetInnerRadius() < .08f || result.Get()->GetVolume() < .1f)
                return {};
            return result.Get();
        }

        std::unique_ptr<SackSections> splitSack(Mesh mesh, const Bounds& bounds)
        {
            const auto size = bounds._max - bounds._min;
            // Flat sacks bend along the ground. Upright ones yield above
            // the weight of the contents, close to the tied end.
            const int axis = size.z() >= .85f * std::max(size.x(), size.y()) ? 2 : size.x() > size.y() ? 0 : 1;
            const float length = size[axis];
            if (length < 20.f)
                return {};
            const float plane = bounds._min[axis] + length * (axis == 2 ? .56f : .52f);
            Bounds seam;
            std::vector<Point> base, tip;
            // Cloth packed flat yields under load. Slice off just the peaks
            // of the bulge to form contact patches on both halves. Leaving
            // only a narrow ridge here lets a whole stack roll off at rest.
            const bool flat = size.z() < .55f * std::min(size.x(), size.y());
            const float yield = flat ? std::min(1.2f, size.z() * .085f) : 0.f;
            const float bottom = bounds.zMin() + yield;
            const float top = bounds.zMax() - yield;
            const auto append = [&](const Point& p) {
                if (p.z() >= bottom && p.z() <= top)
                    (p[axis] <= plane ? base : tip).push_back(p);
            };
            for (const auto& t : mesh)
            {
                const Point v[] = { t.a, t.b, t.c };
                for (int i = 0; i < 3; ++i)
                {
                    const auto& a = v[i];
                    const auto& b = v[(i + 1) % 3];
                    append(a);
                    if (flat)
                        for (const float height : { bottom, top })
                            if ((a.z() < height) != (b.z() < height))
                            {
                                Point p = a + (b - a) * ((height - a.z()) / (b.z() - a.z()));
                                p.z() = height;
                                append(p);
                            }
                    if ((a[axis] <= plane) == (b[axis] <= plane))
                        continue;
                    auto split = a + (b - a) * ((plane - a[axis]) / (b[axis] - a[axis]));
                    split.z() = std::clamp(split.z(), bottom, top);
                    base.push_back(split);
                    tip.push_back(split);
                    seam.expandBy(split);
                }
            }
            if (!seam.valid() || seam.radius() < 1.f)
                return {};
            auto lower = hull(base);
            auto upper = hull(tip);
            if (!lower || !upper)
                return {};
            const float fraction = lower->GetVolume() / (lower->GetVolume() + upper->GetVolume());
            if (fraction < .2f || fraction > .90f)
                return {};
            Point direction;
            direction[axis] = 1.f;
            return std::make_unique<SackSections>(SackSections{ lower, upper, direction, seam.center(),
                length * .20f, fraction });
        }

        struct Parts
        {
            JPH::StaticCompoundShapeSettings parts;

            void box(Point center, Point half, float angle = 0.f)
            {
                if (!std::isfinite(center.x()) || !std::isfinite(center.y()) || !std::isfinite(center.z())
                    || !std::isfinite(half.x()) || !std::isfinite(half.y()) || !std::isfinite(half.z())
                    || !std::isfinite(angle) || std::min({ half.x(), half.y(), half.z() }) < .25f)
                    return;
                const auto radius = toJolt<JPH::Vec3>(half) - JPH::Vec3::sReplicate(.04f);
                parts.AddShape(toJolt<JPH::Vec3>(center), JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), angle),
                    new JPH::BoxShape(radius, .1f));
            }

            void box(const Bounds& bounds)
            {
                if (bounds.valid())
                    box(bounds.center(), (bounds._max - bounds._min) * .5f);
            }

            bool convex(const std::vector<Point>& points)
            {
                auto shape = hull(points);
                if (!shape)
                    return false;
                parts.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), shape.GetPtr());
                return true;
            }

            JPH::ShapeRefC finish()
            {
                if (parts.mSubShapes.empty())
                    return {};
                const auto shape = parts.Create();
                if (!shape.IsValid())
                    return {};
                return shape.Get();
            }
        };

        // Horizontal faces at the same height belong to the same shelf or
        // seat. Keep the actual footprint for round, oval and bevelled tops.
        struct Plane
        {
            float z;
            float area;
            std::vector<Point> rim;
        };

        std::vector<Plane> planes(Mesh mesh, const Bounds& bounds)
        {
            const Point size = bounds._max - bounds._min;
            std::vector<Plane> result;
            for (const auto& t : mesh)
            {
                const Point n = (t.b - t.a) ^ (t.c - t.a);
                if (n.z() <= .001f || n.z() * n.z() < n.length2() * .72f)
                    continue;
                const float z = (t.a.z() + t.b.z() + t.c.z()) / 3.f;
                const float area = n.z() * .5f / (size.x() * size.y());
                auto match = std::find_if(
                    result.begin(), result.end(), [&](const Plane& p) { return std::abs(p.z - z) < 2.5f; });
                if (match == result.end())
                    result.push_back({ z, area, { t.a, t.b, t.c } });
                else
                {
                    match->z = (match->z * match->area + z * area) / (match->area + area);
                    match->area += area;
                    match->rim.insert(match->rim.end(), { t.a, t.b, t.c });
                }
            }
            std::sort(result.begin(), result.end(), [](const auto& a, const auto& b) { return a.z < b.z; });
            return result;
        }

        bool slab(Parts& parts, const Plane& plane, float thickness)
        {
            std::vector<Point> points;
            for (const auto& v : plane.rim)
            {
                points.emplace_back(v.x(), v.y(), plane.z);
                points.emplace_back(v.x(), v.y(), plane.z - thickness);
            }
            return parts.convex(points);
        }

        std::vector<Bounds> supportsAt(Mesh mesh, float z)
        {
            std::vector<Bounds> sections;
            for (const auto& t : mesh)
            {
                Bounds bounds;
                const Point v[] = { t.a, t.b, t.c };
                for (int i = 0; i < 3; ++i)
                {
                    const auto& a = v[i];
                    const auto& b = v[(i + 1) % 3];
                    if ((a.z() < z) != (b.z() < z))
                        bounds.expandBy(a + (b - a) * ((z - a.z()) / (b.z() - a.z())));
                }
                if (!bounds.valid())
                    continue;
                // Join adjoining triangle segments, but preserve air between legs.
                for (auto it = sections.begin(); it != sections.end();)
                {
                    constexpr float seam = .25f;
                    if (it->xMin() > bounds.xMax() + seam || it->xMax() < bounds.xMin() - seam
                        || it->yMin() > bounds.yMax() + seam || it->yMax() < bounds.yMin() - seam)
                        ++it;
                    else
                    {
                        bounds.expandBy(*it);
                        it = sections.erase(it);
                    }
                }
                sections.push_back(bounds);
                if (sections.size() > 128)
                    return {};
            }
            return sections;
        }

        void shelfPanels(Parts& parts, Mesh mesh, const Bounds& bounds)
        {
            const Point size = bounds._max - bounds._min;
            // Measure side/back wall positions from the middle height band so overhanging
            // top cornices and base plinths do not push side colliders outside the actual walls.
            Bounds bodyBounds;
            const float zLo = bounds.zMin() + size.z() * .15f;
            const float zHi = bounds.zMax() - size.z() * .15f;
            for (const auto& t : mesh)
                for (const auto& v : { t.a, t.b, t.c })
                    if (v.z() >= zLo && v.z() <= zHi)
                        bodyBounds.expandBy(v);
            if (!bodyBounds.valid()
                || (bodyBounds.xMax() - bodyBounds.xMin()) < size.x() * .5f
                || (bodyBounds.yMax() - bodyBounds.yMin()) < size.y() * .5f)
                bodyBounds = bounds;
            bodyBounds._min.z() = bounds.zMin();
            bodyBounds._max.z() = bounds.zMax();
            const Point bodySize = bodyBounds._max - bodyBounds._min;

            // The common shelves have a back panel. Open Dunmer shelves can
            // be loaded from either side. Only add an actual full-height back.
            const int wide = bodySize.x() > bodySize.y() ? 0 : 1;
            const int deep = 1 - wide;
            float rear = 0.f, front = 0.f;
            float rearDepthSum = 0.f, frontDepthSum = 0.f;
            // Clips a convex polygon against v[axis] >= value (keepAbove) or <= value.
            const auto clipPolygon = [](std::vector<Point>& poly, int axis, float value, bool keepAbove) {
                if (poly.empty())
                    return;
                std::vector<Point> out;
                out.reserve(poly.size() + 1);
                const auto inside = [&](const Point& p) {
                    return keepAbove ? p[axis] >= value : p[axis] <= value;
                };
                Point prev = poly.back();
                bool prevIn = inside(prev);
                for (const Point& cur : poly)
                {
                    const bool curIn = inside(cur);
                    if (curIn != prevIn)
                    {
                        const float denom = cur[axis] - prev[axis];
                        if (std::abs(denom) > 1e-6f)
                        {
                            const float t = std::clamp((value - prev[axis]) / denom, 0.f, 1.f);
                            out.push_back(prev + (cur - prev) * t);
                        }
                    }
                    if (curIn)
                        out.push_back(cur);
                    prev = cur;
                    prevIn = curIn;
                }
                poly.swap(out);
            };
            std::vector<Point> poly;
            poly.reserve(6);
            for (const auto& t : mesh)
            {
                if (std::max({ t.a.z(), t.b.z(), t.c.z() }) <= bounds.zMin())
                    continue;
                poly = { t.a, t.b, t.c };
                if (std::min({ t.a.z(), t.b.z(), t.c.z() }) < bounds.zMin())
                    clipPolygon(poly, 2, bounds.zMin(), true);
                if (poly.size() < 3)
                    continue;
                for (std::size_t i = 1; i + 1 < poly.size(); ++i)
                {
                    const Point& a = poly[0];
                    const Point& b = poly[i];
                    const Point& c = poly[i + 1];
                    const Point n = (b - a) ^ (c - a);
                    const float triDepth = (a[deep] + b[deep] + c[deep]) / 3.f;
                    const float center = triDepth - bodyBounds.center()[deep];
                    const float area = .5f * std::abs(n[deep]);
                    if (center > bodySize[deep] * .22f)
                    {
                        rear += area;
                        rearDepthSum += triDepth * area;
                    }
                    if (center < -bodySize[deep] * .22f)
                    {
                        front += area;
                        frontDepthSum += triDepth * area;
                    }
                }
            }
            auto panel = [&](int axis, float sign, float thickness) {
                auto center = bodyBounds.center();
                auto half = bodySize * .5f;
                center[axis] += sign * (half[axis] - thickness * .5f);
                half[axis] = thickness * .5f;
                parts.box(center, half);
            };
            for (float sign : { -1.f, 1.f })
                panel(wide, sign, 4.f);
            if (std::max(front, rear) > bodySize[wide] * bodySize.z() * .42f)
            {
                const bool frontBack = front > rear;
                constexpr float backThick = 3.5f;
                const float loDepth = bodyBounds._min[deep] + backThick * .5f;
                const float hiDepth = bodyBounds._max[deep] - backThick * .5f;
                const float rawDepth = frontBack ? (frontDepthSum / front) : (rearDepthSum / rear);
                const float wallDepth = std::clamp(
                    rawDepth, std::min(loDepth, hiDepth), std::max(loDepth, hiDepth));
                auto center = bodyBounds.center();
                auto half = bodySize * .5f;
                center[deep] = wallDepth;
                half[deep] = backThick * .5f;
                parts.box(center, half);
            }
        }

        JPH::ShapeRefC seating(Mesh mesh, const Bounds& bounds, Furnishing type, bool& hasHandhold)
        {
            const auto size = bounds._max - bounds._min;
            auto levels = planes(mesh, bounds);
            const auto top = std::max_element(
                levels.begin(), levels.end(), [](const auto& a, const auto& b) { return a.area < b.area; });
            if (top == levels.end() || top->area < .12f || top->z < bounds.zMin() + size.z() * .16f)
                return {};
            // Some nominal stools are open frames with a few narrow rods,
            // or have a tall projecting rail in the way of the wrists.
            if (type == Furnishing::Stool)
                hasHandhold = top->area >= .35f && bounds.zMax() - top->z <= .22f * size.z();
            const float height = top->z - bounds.zMin();
            const float thickness = type == Furnishing::Desk ? height * .32f : std::clamp(height * .1f, 2.f, 7.f);
            Parts parts;
            if (!slab(parts, *top, thickness))
                return {};
            const auto legs = supportsAt(mesh, bounds.zMin() + .26f * height);
            if (legs.empty() || legs.size() > 16)
                return {};
            for (auto leg : legs)
            {
                if ((leg._max - leg._min).length2() < .16f)
                    continue;
                leg._min.z() = bounds.zMin();
                leg._max.z() = top->z - thickness;
                auto half = (leg._max - leg._min) * .5f;
                half.x() = std::max(half.x(), .85f);
                half.y() = std::max(half.y(), .85f);
                parts.box(leg.center(), half);
            }

            if (parts.parts.mSubShapes.size() < 2)
                return {};
            // Writing desks combine a work surface and a shallow bookcase.
            // A single convex hull would eject loose items from both levels.
            if (type == Furnishing::Desk)
            {
                Bounds rack;
                for (const auto& t : mesh)
                    for (const auto& p : { t.a, t.b, t.c })
                        if (p.z() > top->z + 6.f)
                            rack.expandBy(p);
                if (!rack.valid() || rack.xMax() - rack.xMin() < 5.f || rack.yMax() - rack.yMin() < 5.f)
                    return {};
                rack._min.z() = top->z;
                shelfPanels(parts, mesh, rack);
                for (const auto& plane : levels)
                    if (plane.z > top->z + 8.f && plane.area > .10f && !slab(parts, plane, 3.f))
                        return {};
            }
            // Build the armrests separately from the back. A single convex
            // hull over all three fills the seat (including Ghorak Manor's
            // bottle), even when the item rests exactly on the cushion.
            else if (bounds.zMax() - top->z > 7.f)
            {
                Bounds upper;
                const float highCutoff = top->z + (bounds.zMax() - top->z) * .72f;
                for (const auto& t : mesh)
                    for (const auto& v : { t.a, t.b, t.c })
                        if (v.z() > highCutoff)
                            upper.expandBy(v);
                if (!upper.valid())
                    for (const auto& t : mesh)
                        for (const auto& v : { t.a, t.b, t.c })
                            if (v.z() > (top->z + bounds.zMax()) * .5f)
                                upper.expandBy(v);
                if (upper.valid())
                {
                    const auto clipPoly = [](std::vector<Point>& poly, int axis, float value, bool keepAbove) {
                        if (poly.empty())
                            return;
                        std::vector<Point> out;
                        out.reserve(poly.size() + 1);
                        const auto inside = [&](const Point& p) {
                            return keepAbove ? p[axis] >= value : p[axis] <= value;
                        };
                        Point prev = poly.back();
                        bool prevIn = inside(prev);
                        for (const Point& cur : poly)
                        {
                            const bool curIn = inside(cur);
                            if (curIn != prevIn)
                            {
                                const float denom = cur[axis] - prev[axis];
                                if (std::abs(denom) > 1e-6f)
                                {
                                    const float t = std::clamp((value - prev[axis]) / denom, 0.f, 1.f);
                                    out.push_back(prev + (cur - prev) * t);
                                }
                            }
                            if (curIn)
                                out.push_back(cur);
                            prev = cur;
                            prevIn = curIn;
                        }
                        poly.swap(out);
                    };
                    const auto span = upper._max - upper._min;
                    const int depth = span.x() / size.x() < span.y() / size.y() ? 0 : 1;
                    const int width = 1 - depth;
                    const float zCut = top->z + 4.f;
                    const float loCut = upper._min[depth] - .12f * size[depth];
                    const float hiCut = upper._max[depth] + .12f * size[depth];
                    const float centerW = bounds.center()[width];
                    const float sideCut = .25f * size[width];
                    std::array<std::vector<Point>, 3> rails;
                    const auto addPoly = [&](std::vector<Point>& rail, const std::vector<Point>& poly) {
                        for (const Point& v : poly)
                        {
                            rail.push_back(v);
                            rail.emplace_back(v.x(), v.y(), top->z);
                        }
                    };
                    std::vector<Point> poly, strip, sub;
                    for (const auto& t : mesh)
                    {
                        if (std::max({ t.a.z(), t.b.z(), t.c.z() }) <= zCut)
                            continue;
                        poly = { t.a, t.b, t.c };
                        if (std::min({ t.a.z(), t.b.z(), t.c.z() }) < zCut)
                            clipPoly(poly, 2, zCut, true);
                        if (poly.empty())
                            continue;
                        if (type != Furnishing::Chair)
                        {
                            addPoly(rails[0], poly);
                            continue;
                        }
                        strip = poly;
                        clipPoly(strip, depth, loCut, true);
                        clipPoly(strip, depth, hiCut, false);
                        addPoly(rails[0], strip);
                        for (int side = 0; side < 2; ++side)
                        {
                            strip = poly;
                            clipPoly(strip, depth, side == 0 ? loCut : hiCut, side == 1);
                            if (strip.empty())
                                continue;
                            sub = strip;
                            clipPoly(sub, width, centerW + sideCut, true);
                            addPoly(rails[1], sub);
                            sub = strip;
                            clipPoly(sub, width, centerW - sideCut, false);
                            addPoly(rails[2], sub);
                            sub = strip;
                            clipPoly(sub, width, centerW - sideCut, true);
                            clipPoly(sub, width, centerW + sideCut, false);
                            addPoly(rails[0], sub);
                        }
                    }
                    for (const auto& rail : rails)
                        parts.convex(rail);
                }
            }
            return parts.finish();
        }

        JPH::ShapeRefC shelving(Mesh mesh, const Bounds& bounds)
        {
            const auto levels = planes(mesh, bounds);
            Parts parts;
            float last = std::numeric_limits<float>::max();
            unsigned count = 0;
            // Some shelves sit on a raised plinth which has a second,
            // lower upward face. The highest board carries the load.
            for (auto it = levels.rbegin(); it != levels.rend(); ++it)
            {
                const auto& p = *it;
                if (p.area < .21f || last - p.z < 11.f)
                    continue;
                if (!slab(parts, p, 3.5f))
                    return {};
                last = p.z;
                ++count;
            }
            if (count < 2)
                return {};
            shelfPanels(parts, mesh, bounds);
            return parts.finish();
        }

        float lidHeight(Mesh mesh, const Bounds& bounds)
        {
            // A centre ray distinguishes a lid from a hollow vessel even if
            // both are defined as TES3 containers of the same kind.
            const auto mid = bounds.center();
            float height = bounds.zMin();
            for (const auto& t : mesh)
            {
                const auto a = t.b - t.a, b = t.c - t.a, c = mid - t.a;
                const float det = (a ^ b).z();
                if (det < .001f)
                    continue;
                const float u = (c ^ b).z() / det, v = (a ^ c).z() / det;
                if (u >= -.001f && v >= -.001f && u + v <= 1.001f)
                    height = std::max(height, t.a.z() + u * a.z() + v * b.z());
            }
            return height;
        }

        JPH::ShapeRefC recessedBarrel(Mesh mesh, const Bounds& bounds, float lid)
        {
            // Cups on a barrel rest on the recessed lid. A single hull up
            // to the hoop would put them several units inside the barrel.
            const auto center = bounds.center();
            const auto radius = [&](Point p) {
                p.z() = center.z();
                return (p - center).length();
            };
            const float top = bounds.zMax();
            float inner = std::numeric_limits<float>::max(), outer = 0.f;
            std::vector<Point> body;
            std::vector<SurfaceTriangle> rim;
            for (const auto& t : mesh)
            {
                for (const auto& p : { t.a, t.b, t.c })
                    body.emplace_back(p.x(), p.y(), std::min(p.z(), lid));
                if (std::min({ t.a.z(), t.b.z(), t.c.z() }) < top - .5f
                    || ((t.b - t.a) ^ (t.c - t.a)).z() <= .001f)
                    continue;
                rim.push_back(t);
                for (const auto& p : { t.a, t.b, t.c })
                {
                    inner = std::min(inner, radius(p));
                    outer = std::max(outer, radius(p));
                }
            }
            if (inner < outer * .65f || outer - inner < .5f || rim.size() > 64)
                return {};
            Parts parts;
            if (!parts.convex(body))
                return {};
            const float middle = (inner + outer) * .5f;
            for (const auto& t : rim)
            {
                // Extrude the actual outside edges into annular wedges.
                std::vector<Point> segment;
                for (const auto& p : { t.a, t.b, t.c })
                {
                    const float r = radius(p);
                    if (r <= middle)
                        continue;
                    const Point q = center + (p - center) * (inner / r);
                    for (float z : { lid, top })
                    {
                        segment.emplace_back(q.x(), q.y(), z);
                        segment.emplace_back(p.x(), p.y(), z);
                    }
                }
                if (segment.size() == 8 && !parts.convex(segment))
                    return {};
            }
            return parts.parts.mSubShapes.size() >= 7 ? parts.finish() : JPH::ShapeRefC{};
        }

        JPH::ShapeRefC openContainer(Mesh mesh, const Bounds& bounds, bool rectangular)
        {
            const auto half = (bounds._max - bounds._min) * .5f;
            const auto center = bounds.center();
            const float wall = std::clamp(std::min({ half.x(), half.y(), half.z() }) * .12f, 1.25f, 3.f);
            Parts parts;
            if (rectangular)
            {
                parts.box({ center.x(), center.y(), bounds.zMin() + wall * .5f }, { half.x(), half.y(), wall * .5f });
                for (int i = 0; i < 2; ++i)
                    for (float sign : { -1.f, 1.f })
                    {
                        auto c = center;
                        auto h = half;
                        c.z() += wall * .5f;
                        h.z() -= wall * .5f;
                        c[i] += (half[i] - wall * .5f) * sign;
                        h[i] = wall * .5f;
                        if (i)
                            h[0] -= wall;
                        parts.box(c, h);
                    }
                return parts.finish();
            }

            // Extrude a ring of convex wall segments, tapering to the base
            // measured from the mesh. The interior stays available to cargo.
            Bounds foot;
            for (const auto& t : mesh)
                for (const auto& p : { t.a, t.b, t.c })
                    if (p.z() < bounds.zMin() + half.z() * .1f)
                        foot.expandBy(p);
            auto lower = foot.valid() ? (foot._max - foot._min) * .5f : half;
            for (int i = 0; i < 2; ++i)
                lower[i] = std::clamp(lower[i], half[i] * .42f, half[i]);
            constexpr unsigned sides = 10;
            std::vector<Point> bottom;
            for (unsigned i = 0; i < sides; ++i)
            {
                std::vector<Point> segment;
                for (unsigned j : { i, i + 1 })
                {
                    const float angle = j * float(2. * osg::PI / sides);
                    for (float inset : { 0.f, wall })
                    {
                        const auto point = [&](Point radius, float height) {
                            return Point(center.x() + std::cos(angle) * (radius.x() - inset),
                                center.y() + std::sin(angle) * (radius.y() - inset), height);
                        };
                        segment.push_back(point(lower, bounds.zMin() + wall));
                        segment.push_back(point(half, bounds.zMax()));
                        if (inset == 0.f && j == i)
                        {
                            bottom.push_back(point(lower, bounds.zMin()));
                            bottom.push_back(point(lower, bounds.zMin() + wall));
                        }
                    }
                }
                if (!parts.convex(segment))
                    return {};
            }
            if (!parts.convex(bottom))
                return {};
            return parts.finish();
        }

        JPH::ShapeRefC makeShape(Furnishing type, Mesh mesh, const Bounds& bounds, bool& hasHandhold)
        {
            switch (type)
            {
                case Furnishing::Stool:
                case Furnishing::Chair:
                case Furnishing::Bench:
                case Furnishing::Table:
                case Furnishing::Desk:
                    return seating(mesh, bounds, type, hasHandhold);
                case Furnishing::Bookcase:
                    return shelving(mesh, bounds);
                case Furnishing::Crate:
                {
                    Parts parts;
                    parts.box(bounds);
                    return parts.finish();
                }
                case Furnishing::OpenCrate:
                    return openContainer(mesh, bounds, true);
                case Furnishing::Barrel:
                case Furnishing::Basket:
                case Furnishing::Urn:
                {
                    const float lid = lidHeight(mesh, bounds);
                    if (lid <= bounds.center().z())
                        return openContainer(mesh, bounds, false);
                    if (type == Furnishing::Barrel && lid < bounds.zMax() - 1.f)
                        if (auto barrel = recessedBarrel(mesh, bounds, lid))
                            return barrel;
                    break;
                }
                default:
                    break;
            }
            std::vector<Point> points;
            points.reserve(mesh.size() * 3);
            for (const auto& t : mesh)
                points.insert(points.end(), { t.a, t.b, t.c });
            return hull(points);
        }

        // Dry mass in the same units as loose props. Vessel walls scale with
        // area, filled sacks with volume. Density is relative to fresh water.
        struct Material
        {
            float mass, density;
        };

        Material material(Furnishing type, const Point& size, std::string_view model)
        {
            const float area = 2.f * (size.x() * size.y() + (size.x() + size.y()) * size.z());
            const float volume = size.x() * size.y() * size.z();
            static constexpr std::string_view sceneryMetalExact[]
                = { "silv", "ironbox", "daedric", "daed", "dae", "couldron", "cauldron" };
            const std::string_view file = MWWorld::surfaceFileName(model);
            const bool metal = MWWorld::hasMetalSurfaceToken(file)
                || MWWorld::hasSurfaceToken(file, sceneryMetalExact)
                || model.ends_with("chest_small_01.nif")
                || model.ends_with("tr_cont_dae_amulet.nif")
                || model.ends_with("contain_couldron10.nif");
            if (metal)
                return { area * .0024f, 2.8f };
            switch (type)
            {
                case Furnishing::Sack:
                    return { volume * .00015f, .84f };
                case Furnishing::Cushion:
                    return { volume * .000035f, .28f };
                case Furnishing::Basket:
                    return { area * .00012f, .46f };
                case Furnishing::Urn:
                    return { area * .00079f, 1.42f };
                case Furnishing::Barrel:
                    return { area * .00092f, .52f };
                case Furnishing::Chair:
                case Furnishing::Stool:
                    return { area * .00059f, .64f };
                case Furnishing::Bench:
                case Furnishing::Table:
                    return { area * .00086f, .68f };
                case Furnishing::Bookcase:
                case Furnishing::Desk:
                case Furnishing::Cabinet:
                    return { area * .00136f, .74f };
                case Furnishing::Chest:
                    return { area * .00129f, .69f };
                case Furnishing::OpenCrate:
                    return { area * .000365f, .58f };
                case Furnishing::Crate:
                    return { area * .00045f, .58f };
                default:
                    return { area * .0009f, .58f };
            }
        }
    }

    std::shared_ptr<const SceneryShape> buildSceneryShape(
        Furnishing type, std::string_view model, std::span<const SurfaceTriangle> triangles)
    {
        if (triangles.empty() || triangles.size() >= 16384)
            return {};
        Bounds bounds;
        for (const auto& t : triangles)
            for (const auto& v : { t.a, t.b, t.c })
            {
                if (!std::isfinite(v.length2()) || v.length2() > 1024.f * 1024.f)
                    return {};
                bounds.expandBy(v);
            }
        const auto size = bounds._max - bounds._min;
        if (!bounds.valid() || std::min({ size.x(), size.y(), size.z() }) < 2.f
            || std::max({ size.x(), size.y(), size.z() }) > 304.f || !closedSurfaces(triangles, bounds))
            return {};
        bool hasHandhold = true;
        auto sections = type == Furnishing::Sack ? splitSack(triangles, bounds) : nullptr;
        JPH::ShapeRefC shape;
        if (sections)
        {
            // Preflight and carry the same contact patches that are used
            // after the hinge is enabled, including the flat cloth surfaces.
            Parts rest;
            for (const auto* part : { sections->base.GetPtr(), sections->tip.GetPtr() })
                rest.parts.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), part);
            shape = rest.finish();
        }
        else
            shape = makeShape(type, triangles, bounds, hasHandhold);
        if (!shape || shape->GetInnerRadius() <= .05f || shape->GetVolume() <= .1f)
            return {};
        // Tall furniture (bookcases, cabinets, desks, urns, chairs) is base-heavy
        // in practice; lowering COM slightly prevents feather-touch toppling.
        if (!sections && size.z() > 28.f
            && (type == Furnishing::Bookcase || type == Furnishing::Cabinet || type == Furnishing::Desk
                || type == Furnishing::Urn || type == Furnishing::Chair))
        {
            const float drop = std::min(10.f, size.z() * .10f);
            shape = new JPH::OffsetCenterOfMassShape(shape, JPH::Vec3(0.f, 0.f, -drop));
        }
        const auto [mass, density] = material(type, size, model);
        // GetVolume walks every child of a compound. Measure it once per
        // model, including the compressed volumes of both sack sections.
        constexpr float units = Constants::UnitsPerMeter;
        const float displaced = shape->GetVolume() * (1000.f / (units * units * units));
        return std::make_shared<SceneryShape>(SceneryShape{ type, shape, bounds, density, std::max(mass, .5f),
            displaced, hasHandhold, std::move(sections) });
    }

    JPH::ShapeRefC testSceneryBoxPart(const osg::Vec3f& center, const osg::Vec3f& half, float angle)
    {
        Parts parts;
        parts.box(center, half, angle);
        return parts.finish();
    }
}
