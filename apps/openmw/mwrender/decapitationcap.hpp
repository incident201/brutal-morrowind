#ifndef OPENMW_MWRENDER_DECAPITATIONCAP_H
#define OPENMW_MWRENDER_DECAPITATIONCAP_H

#include <osg/Geometry>
#include <osg/TriangleIndexFunctor>
#include <osgUtil/Tessellator>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include "decapitationcontour.hpp"

namespace MWRender
{
    struct CutRingMetrics
    {
        float area = 0.f;
        float perimeter = 0.f;
        float minWidth = 0.f;
        float maxWidth = 0.f;
        float maxRadius = 0.f;
        float centerDistance = 0.f;
    };

    namespace Detail
    {
        inline float pointToSegmentDistance2(const osg::Vec2f& p, const osg::Vec2f& a, const osg::Vec2f& b)
        {
            const osg::Vec2f ab = b - a;
            const float len2 = ab.length2();
            const float t = len2 > 1e-8f ? std::clamp(((p - a) * ab) / len2, 0.f, 1.f) : 0.f;
            return (p - (a + ab * t)).length2();
        }

        inline bool pointInPolygon2D(const std::vector<osg::Vec2f>& poly, const osg::Vec2f& pt)
        {
            bool inside = false;
            for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
            {
                const auto& a = poly[i];
                const auto& b = poly[j];
                if ((a.y() > pt.y()) != (b.y() > pt.y())
                    && pt.x() < (b.x() - a.x()) * (pt.y() - a.y()) / (b.y() - a.y()) + a.x())
                    inside = !inside;
            }
            return inside;
        }

        inline float polygonGap2D(const std::vector<osg::Vec2f>& a, const std::vector<osg::Vec2f>& b)
        {
            if (a.empty() || b.empty())
                return std::numeric_limits<float>::max();
            for (const auto& p : a)
                if (pointInPolygon2D(b, p))
                    return 0.f;
            for (const auto& p : b)
                if (pointInPolygon2D(a, p))
                    return 0.f;
            // Check segment intersections too (crossing polygons have 0 gap).
            const auto cross2 = [](const osg::Vec2f& u, const osg::Vec2f& v) { return u.x() * v.y() - u.y() * v.x(); };
            for (std::size_t i = 0; i < a.size(); ++i)
            {
                const auto& p1 = a[i];
                const auto& p2 = a[(i + 1) % a.size()];
                const auto d1 = p2 - p1;
                for (std::size_t j = 0; j < b.size(); ++j)
                {
                    const auto& q1 = b[j];
                    const auto& q2 = b[(j + 1) % b.size()];
                    const auto d2 = q2 - q1;
                    const float denom = cross2(d1, d2);
                    if (std::abs(denom) > 1e-8f)
                    {
                        const auto qp = q1 - p1;
                        const float t = cross2(qp, d2) / denom;
                        const float s = cross2(qp, d1) / denom;
                        if (t >= 0.f && t <= 1.f && s >= 0.f && s <= 1.f)
                            return 0.f;
                    }
                }
            }
            float best2 = std::numeric_limits<float>::max();
            for (const auto& p : a)
                for (std::size_t j = 0; j < b.size(); ++j)
                    best2 = std::min(best2, pointToSegmentDistance2(p, b[j], b[(j + 1) % b.size()]));
            for (const auto& p : b)
                for (std::size_t i = 0; i < a.size(); ++i)
                    best2 = std::min(best2, pointToSegmentDistance2(p, a[i], a[(i + 1) % a.size()]));
            return std::sqrt(best2);
        }
    }

    inline CutRingMetrics measureCutRing2D(const std::vector<osg::Vec2f>& poly)
    {
        CutRingMetrics m;
        if (poly.size() < 3)
            return m;
        double signedArea2 = 0.;
        m.minWidth = std::numeric_limits<float>::max();
        float bestCenter2 = std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < poly.size(); ++i)
        {
            const auto& a = poly[i];
            const auto& b = poly[(i + 1) % poly.size()];
            signedArea2 += double(a.x()) * b.y() - double(b.x()) * a.y();
            m.perimeter += (b - a).length();
            m.maxRadius = std::max(m.maxRadius, a.length());
            bestCenter2 = std::min(bestCenter2, Detail::pointToSegmentDistance2(osg::Vec2f(0.f, 0.f), a, b));
        }
        m.area = static_cast<float>(0.5 * std::abs(signedArea2));
        m.centerDistance = Detail::pointInPolygon2D(poly, osg::Vec2f(0.f, 0.f)) ? 0.f : std::sqrt(bestCenter2);
        constexpr int samples = 16;
        for (int k = 0; k < samples; ++k)
        {
            const float angle = 3.14159265358979323846f * k / samples;
            const osg::Vec2f dir(std::cos(angle), std::sin(angle));
            float lo = std::numeric_limits<float>::max();
            float hi = -std::numeric_limits<float>::max();
            for (const auto& p : poly)
            {
                const float proj = p * dir;
                lo = std::min(lo, proj);
                hi = std::max(hi, proj);
            }
            m.minWidth = std::min(m.minWidth, hi - lo);
            m.maxWidth = std::max(m.maxWidth, hi - lo);
        }
        return m;
    }

    // Verify that a fallback convex hull is backed by real cut segments rather than
    // bridging wide empty space across an open sheet, frill, or disconnected scrap.
    inline bool validateFallbackHull(const std::vector<osg::Vec3f>& hull, const std::vector<CutSegment>& segments,
        const osg::Vec3f& center, const osg::Vec3f& u, const osg::Vec3f& v, float safeScale, float maxEmptyEdgeGap,
        float minCoveredRatio)
    {
        if (hull.size() < 3 || segments.empty())
            return false;
        const auto to2d = [&](const osg::Vec3f& p) {
            const auto d = p - center;
            return osg::Vec2f(d * u, d * v);
        };
        std::vector<osg::Vec2f> poly;
        poly.reserve(hull.size());
        for (const auto& p : hull)
            poly.push_back(to2d(p));
        const auto metrics = measureCutRing2D(poly);
        if (metrics.area < 0.05f || metrics.perimeter < 0.1f)
            return false;
        // Reject razor-thin open sheets (single-sided fins, frills, capes).
        if (metrics.minWidth < 0.6f * safeScale || (metrics.maxWidth > 8.f * metrics.minWidth && metrics.minWidth < 2.f * safeScale))
            return false;

        std::vector<std::pair<osg::Vec2f, osg::Vec2f>> segs2d;
        segs2d.reserve(segments.size());
        for (const auto& [a, b] : segments)
            segs2d.emplace_back(to2d(a), to2d(b));

        // Reject hulls that bridge across widely separated disconnected segment clusters
        // (e.g. a real neck seam bridged across empty air to a sliced frill, wing, or cape).
        const std::size_t nSegs = segs2d.size();
        if (nSegs > 1)
        {
            const auto segSegDist2 = [](const osg::Vec2f& a1, const osg::Vec2f& a2,
                                         const osg::Vec2f& b1, const osg::Vec2f& b2) {
                float d2 = Detail::pointToSegmentDistance2(a1, b1, b2);
                d2 = std::min(d2, Detail::pointToSegmentDistance2(a2, b1, b2));
                d2 = std::min(d2, Detail::pointToSegmentDistance2(b1, a1, a2));
                d2 = std::min(d2, Detail::pointToSegmentDistance2(b2, a1, a2));
                return d2;
            };
            // Prim's MST over segments in 2D to find the widest inter-cluster air gap.
            std::vector<bool> inTree(nSegs, false);
            std::vector<float> minD2(nSegs, std::numeric_limits<float>::max());
            minD2[0] = 0.f;
            float maxClusterBridge2 = 0.f;
            for (std::size_t iter = 0; iter < nSegs; ++iter)
            {
                std::size_t uIdx = nSegs;
                for (std::size_t i = 0; i < nSegs; ++i)
                    if (!inTree[i] && (uIdx == nSegs || minD2[i] < minD2[uIdx]))
                        uIdx = i;
                if (uIdx == nSegs)
                    break;
                inTree[uIdx] = true;
                maxClusterBridge2 = std::max(maxClusterBridge2, minD2[uIdx]);
                for (std::size_t vIdx = 0; vIdx < nSegs; ++vIdx)
                    if (!inTree[vIdx])
                    {
                        const float d2 = segSegDist2(
                            segs2d[uIdx].first, segs2d[uIdx].second, segs2d[vIdx].first, segs2d[vIdx].second);
                        if (d2 < minD2[vIdx])
                            minD2[vIdx] = d2;
                    }
            }
            const float maxAllowedClusterGap = 4.f * safeScale;
            if (maxClusterBridge2 > maxAllowedClusterGap * maxAllowedClusterGap)
                return false;
        }

        const float supportTol2 = (1.5f * safeScale) * (1.5f * safeScale);
        float totalPerim = 0.f;
        float coveredPerim = 0.f;
        float maxGap = 0.f;
        float secondMaxGap = 0.f;
        for (std::size_t i = 0; i < poly.size(); ++i)
        {
            const auto& a = poly[i];
            const auto& b = poly[(i + 1) % poly.size()];
            const float len = (b - a).length();
            if (len < 1e-4f)
                continue;
            totalPerim += len;
            const int steps = std::max(2, static_cast<int>(std::ceil(len / std::max(0.5f, 0.5f * safeScale))));
            const float stepLen = len / steps;
            float run = 0.f;
            float edgeMaxGap = 0.f;
            for (int s = 0; s < steps; ++s)
            {
                const auto mid = a + (b - a) * ((s + 0.5f) / steps);
                float best2 = std::numeric_limits<float>::max();
                for (const auto& [sa, sb] : segs2d)
                    best2 = std::min(best2, Detail::pointToSegmentDistance2(mid, sa, sb));
                if (best2 <= supportTol2)
                {
                    coveredPerim += stepLen;
                    run = 0.f;
                }
                else
                {
                    run += stepLen;
                    edgeMaxGap = std::max(edgeMaxGap, run);
                }
            }
            if (edgeMaxGap > maxGap)
            {
                secondMaxGap = maxGap;
                maxGap = edgeMaxGap;
            }
            else if (edgeMaxGap > secondMaxGap)
                secondMaxGap = edgeMaxGap;
        }
        if (totalPerim < 1e-4f)
            return false;
        // A valid open-mouth / C-shaped cross-section has at most one wide opening;
        // two wide empty-air chords indicate a protruding fin, frill, or floating scrap.
        const float maxSecondGap = std::max(6.f * safeScale, 0.25f * metrics.minWidth);
        return maxGap <= maxEmptyEdgeGap && secondMaxGap <= maxSecondGap
            && (coveredPerim / totalPerim) >= minCoveredRatio;
    }

    // Validate a cut's final non-nested cap rings against floating detached islands,
    // razor-thin sheets, runaway radii, and off-joint sections.
    inline bool validateCutRings(const std::vector<std::vector<osg::Vec3f>>& rings, const osg::Vec3f& center,
        const osg::Vec3f& u, const osg::Vec3f& v, float scale, float safeScale, float maxRadius,
        float maxCenterDistance)
    {
        if (rings.empty())
            return false;
        std::vector<std::vector<osg::Vec2f>> polys;
        std::vector<CutRingMetrics> metrics;
        polys.reserve(rings.size());
        metrics.reserve(rings.size());
        for (const auto& ring : rings)
        {
            if (ring.size() < 3)
                return false;
            auto& poly = polys.emplace_back();
            poly.reserve(ring.size());
            for (const auto& p : ring)
            {
                const auto d = p - center;
                if (!std::isfinite(d.x()) || !std::isfinite(d.y()) || !std::isfinite(d.z()))
                    return false;
                poly.emplace_back(d * u, d * v);
            }
            const auto m = measureCutRing2D(poly);
            if (m.area < 0.005f || m.maxRadius > maxRadius)
                return false;
            metrics.push_back(m);
        }

        // Primary ring: largest area among rings close to the joint center (or largest overall).
        std::size_t primary = 0;
        for (std::size_t i = 1; i < metrics.size(); ++i)
            if (metrics[i].area > metrics[primary].area)
                primary = i;

        const auto& pm = metrics[primary];
        const float minScale = std::clamp(scale, 0.25f, 1.f);
        if (pm.minWidth < 0.5f * minScale || (pm.maxWidth > 10.f * pm.minWidth && pm.minWidth < 1.5f * safeScale))
            return false;
        if (pm.centerDistance > maxCenterDistance)
            return false;

        if (polys.size() > 1)
        {
            // Every additional non-nested ring must belong to the same joint cluster:
            // reject distant floating slices and detached razor-thin slivers.
            const float maxClusterGap = std::max(6.f * safeScale, 0.55f * pm.maxWidth);
            std::vector<bool> connected(polys.size(), false);
            connected[primary] = true;
            bool progress = true;
            while (progress)
            {
                progress = false;
                for (std::size_t i = 0; i < polys.size(); ++i)
                {
                    if (connected[i])
                        continue;
                    float bestGap = std::numeric_limits<float>::max();
                    for (std::size_t j = 0; j < polys.size(); ++j)
                        if (connected[j])
                            bestGap = std::min(bestGap, Detail::polygonGap2D(polys[i], polys[j]));
                    if (bestGap <= maxClusterGap)
                    {
                        // A detached floating sliver (e.g. sliced horn/cape/frill edge)
                        // separated from the main section must be rejected.
                        if (bestGap > 1.5f * safeScale
                            && (metrics[i].minWidth < 0.5f * safeScale
                                || (metrics[i].maxWidth > 8.f * metrics[i].minWidth && metrics[i].minWidth < 1.5f * safeScale)))
                            return false;
                        connected[i] = true;
                        progress = true;
                    }
                }
            }
            if (std::any_of(connected.begin(), connected.end(), [](bool ok) { return !ok; }))
                return false;
        }
        return true;
    }

    struct CutCapMesh
    {
        std::vector<std::array<osg::Vec3f, 3>> triangles;
        float extent = 0.f;
        std::size_t contours = 0;
        int failure = 0;
    };

    // Skin and equipment can produce intersecting contours in a posed neck.
    // Tessellate their union: a point or centroid inside another contour does
    // not imply full containment, and drawing separate caps creates overlap.
    inline CutCapMesh buildCutCapMesh(const std::vector<osg::Vec3f>& points,
        const std::vector<std::vector<int>>& loops, const osg::Vec3f& center,
        const osg::Vec3f& normal, float maxExtent)
    {
        CutCapMesh result;
        osg::Vec3f u = normal ^ osg::Vec3f(0, 0, 1);
        if (u.length2() < .01f)
            u = normal ^ osg::Vec3f(0, 1, 0);
        u.normalize();
        const osg::Vec3f v = normal ^ u;
        osg::ref_ptr<osg::Geometry> polygon = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        for (const auto& loop : loops)
        {
            if (loop.size() < 3)
            { result.failure = 8; return result; }
            double area = 0.;
            for (std::size_t i = 0; i < loop.size(); ++i)
            {
                const int a = loop[i], b = loop[(i + 1) % loop.size()];
                if (a < 0 || b < 0 || std::size_t(a) >= points.size() || std::size_t(b) >= points.size())
                { result.failure = 8; return result; }
                const auto da = points[a] - center, db = points[b] - center;
                const osg::Vec2f pa(da * u, da * v), pb(db * u, db * v);
                if (!std::isfinite(pa.x()) || !std::isfinite(pa.y()))
                { result.failure = 8; return result; }
                area += double(pa.x()) * pb.y() - double(pb.x()) * pa.y();
                result.extent = std::max(result.extent, pa.length());
            }
            if (std::abs(area) < .01 || result.extent > maxExtent)
            { result.failure = 8; return result; }
            const auto first = vertices->size();
            // All contours must have the same winding for the nonzero rule
            // to fill nested and overlapping surfaces instead of cutting holes.
            if (area < 0.)
                for (auto it = loop.rbegin(); it != loop.rend(); ++it) vertices->push_back(points[*it]);
            else
                for (int index : loop) vertices->push_back(points[index]);
            polygon->addPrimitiveSet(new osg::DrawArrays(GL_POLYGON, first, loop.size()));
            ++result.contours;
        }
        {
            std::vector<std::vector<osg::Vec3f>> rings;
            rings.reserve(loops.size());
            for (const auto& loop : loops)
            {
                auto& ring = rings.emplace_back();
                ring.reserve(loop.size());
                for (int index : loop)
                    ring.push_back(points[index]);
            }
            const float safeScale = std::max(1.f, maxExtent / 40.f);
            if (!validateCutRings(rings, center, u, v, safeScale, safeScale, maxExtent, std::max(16.f * safeScale, maxExtent * 0.6f)))
            {
                result.failure = 8;
                return result;
            }
        }
        polygon->setVertexArray(vertices);
        osgUtil::Tessellator tessellator;
        tessellator.setTessellationType(osgUtil::Tessellator::TESS_TYPE_GEOMETRY);
        tessellator.setWindingType(osgUtil::Tessellator::TESS_WINDING_NONZERO);
        tessellator.setTessellationNormal(normal);
        tessellator.retessellatePolygons(*polygon);
        struct Triangles
        {
            std::vector<std::array<unsigned, 3>> values;
            void operator()(unsigned a, unsigned b, unsigned c) { values.push_back({ a, b, c }); }
        };
        osg::TriangleIndexFunctor<Triangles> triangles;
        polygon->accept(triangles);
        const auto* coordinates = dynamic_cast<const osg::Vec3Array*>(polygon->getVertexArray());
        if (coordinates)
        {
            const std::size_t coordCount = coordinates->size();
            for (const auto& indices : triangles.values)
            {
                if (indices[0] >= coordCount || indices[1] >= coordCount || indices[2] >= coordCount)
                    continue;
                std::array<osg::Vec3f, 3> triangle{
                    (*coordinates)[indices[0]], (*coordinates)[indices[1]], (*coordinates)[indices[2]] };
                const auto cross = (triangle[1] - triangle[0]) ^ (triangle[2] - triangle[0]);
                if (cross.length2() < 1e-12f)
                    continue;
                if (cross * normal < 0.f)
                    std::swap(triangle[1], triangle[2]);
                result.triangles.push_back(triangle);
            }
        }
        if (result.triangles.empty())
            result.failure = 9;
        return result;
    }
}

#endif
