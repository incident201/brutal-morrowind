#ifndef OPENMW_MWMECHANICS_WRISTCONTACT_H
#define OPENMW_MWMECHANICS_WRISTCONTACT_H

#include <algorithm>
#include <cmath>
#include <limits>

#include <osg/Vec3f>

namespace MWMechanics::WristContact
{
    struct ClosestSegmentPair
    {
        float s = 0.f;
        float t = 0.f;
        osg::Vec3f pointA;
        osg::Vec3f pointB;
        float distance2 = 0.f;
    };

    // Scale-invariant closest approach between two finite 3D line segments [a0, a1] and [b0, b1].
    // Uses relative parallelism threshold (denom > 1e-6 * a * c) and bidirectional endpoint
    // projection for parallel/nearly-parallel segments, preferring the earliest parameter s on ties.
    inline ClosestSegmentPair closestSegmentPair(
        const osg::Vec3f& a0, const osg::Vec3f& a1, const osg::Vec3f& b0, const osg::Vec3f& b1)
    {
        const osg::Vec3f u = a1 - a0;
        const osg::Vec3f v = b1 - b0;
        const osg::Vec3f w = a0 - b0;
        const float a = u * u;
        const float b = u * v;
        const float c = v * v;
        const float d = u * w;
        const float e = v * w;
        const float denom = a * c - b * b;

        float s = 0.f;
        float t = 0.f;
        constexpr float kDegenerate2 = 1e-12f;
        if (a <= kDegenerate2 && c <= kDegenerate2)
        {
            s = 0.f;
            t = 0.f;
        }
        else if (a <= kDegenerate2)
        {
            s = 0.f;
            t = std::clamp(e / c, 0.f, 1.f);
        }
        else if (c <= kDegenerate2)
        {
            s = std::clamp(-d / a, 0.f, 1.f);
            t = 0.f;
        }
        else if (denom > 1e-6f * a * c)
        {
            s = std::clamp((b * e - c * d) / denom, 0.f, 1.f);
            t = (b * s + e) / c;
            if (t < 0.f)
            {
                t = 0.f;
                s = std::clamp(-d / a, 0.f, 1.f);
            }
            else if (t > 1.f)
            {
                t = 1.f;
                s = std::clamp((b - d) / a, 0.f, 1.f);
            }
        }
        else
        {
            // Parallel or nearly parallel segments: project both endpoints of A onto B AND both
            // endpoints of B onto A so interior overlap and seg.to endpoints are handled accurately.
            float bestDist2 = std::numeric_limits<float>::infinity();
            bool hasBest = false;
            const auto consider = [&](float candS, float candT) {
                const osg::Vec3f pa = a0 + u * candS;
                const osg::Vec3f pb = b0 + v * candT;
                const float dist2 = (pa - pb).length2();
                const float tol = hasBest ? 1e-5f * std::max(1.f, bestDist2) : 0.f;
                if (!hasBest || dist2 + tol < bestDist2 || (std::abs(dist2 - bestDist2) <= tol && candS < s))
                {
                    hasBest = true;
                    bestDist2 = dist2;
                    s = candS;
                    t = candT;
                }
            };
            consider(0.f, std::clamp(e / c, 0.f, 1.f));
            consider(1.f, std::clamp((b + e) / c, 0.f, 1.f));
            consider(std::clamp(-d / a, 0.f, 1.f), 0.f);
            consider(std::clamp((b - d) / a, 0.f, 1.f), 1.f);
        }

        const osg::Vec3f pa = a0 + u * s;
        const osg::Vec3f pb = b0 + v * t;
        return { s, t, pa, pb, (pa - pb).length2() };
    }

    // Eye-relative coordinates. A single hand is a sphere (a == b).
    // Only a close two-handed weapon has a continuous target between the hands.
    struct Zone
    {
        osg::Vec3f a, b;
        unsigned mask;

        static osg::Vec3f closest(const osg::Vec3f& start, const osg::Vec3f& end)
        {
            const auto delta = end - start;
            const float length2 = delta.length2();
            return length2 > 1e-6f ? start + delta * std::clamp(-(start * delta) / length2, 0.f, 1.f) : start;
        }

        float distance2(const osg::Vec3f& point) const
        {
            return a == b ? (a - point).length2() : closest(a - point, b - point).length2();
        }

        // Closest approach of a finite, unit-direction fan ray to the zone axis.
        // Project the grip onto the plane perpendicular to the ray. If the
        // closest pair lies beyond the blade, test against the blade tip.
        float rayDistance2(const osg::Vec3f& direction, float reach) const
        {
            if (a == b)
                return (a - direction * std::clamp(a * direction, 0.f, reach)).length2();
            const auto start = a ^ direction;
            const auto delta = (b ^ direction) - start;
            const float length2 = delta.length2();
            const float t = length2 > 1e-6f ? std::clamp(-(start * delta) / length2, 0.f, 1.f) : 0.f;
            const float depth = (a + (b - a) * t) * direction;
            if (depth < 0.f)
                return distance2({});
            if (depth > reach)
                return distance2(direction * reach);
            return (start + delta * t).length2();
        }
    };

    struct Sweep
    {
        Zone zones[2];
        float radius2;
        unsigned hit = 0u;

        Sweep(const osg::Vec3f& left, const osg::Vec3f& right, unsigned allowed, bool armed, float scale)
            : zones{ { left, left, allowed & 1u }, { right, right, allowed & 2u } }
            , radius2(16.f * 16.f * scale * scale)
        {
            if (armed && allowed == 3u && (left - right).length2() <= 32.f * 32.f * scale * scale)
            {
                zones[0] = { left, right, 3u };
                zones[1].mask = 0u;
            }
        }

        void trace(const osg::Vec3f& direction, float reach)
        {
            if (!(reach > 0.f))
                return;
            for (const auto& zone : zones)
                if (zone.mask && !(hit & zone.mask) && (zone.a * direction > 0.f || zone.b * direction > 0.f)
                    && zone.rayDistance2(direction, reach) <= radius2)
                    hit |= zone.mask;
        }

        void traceSegment(const osg::Vec3f& segFrom, const osg::Vec3f& segTo)
        {
            for (const auto& zone : zones)
            {
                if (!zone.mask || (hit & zone.mask))
                    continue;
                if (closestSegmentPair(segFrom, segTo, zone.a, zone.b).distance2 <= radius2)
                    hit |= zone.mask;
            }
        }

        // Choose the cut once for the whole swing. The second hand can be
        // farther from the crosshair than the waist and still be on the stroke.
        unsigned select(const osg::Vec3f& aim, const osg::Vec3f* waist) const
        {
            if (!waist || !hit)
                return hit;
            const float waistGap2 = (*waist ^ aim).length2();
            for (const auto& zone : zones)
                if ((hit & zone.mask) && zone.rayDistance2(aim, std::numeric_limits<float>::max()) <= waistGap2)
                    return hit;
            return 0u;
        }
    };
}

#endif
