#ifndef OPENMW_MWMECHANICS_WRISTCONTACT_H
#define OPENMW_MWMECHANICS_WRISTCONTACT_H

#include <algorithm>
#include <limits>

#include <osg/Vec3f>

namespace MWMechanics::WristContact
{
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
            const osg::Vec3f u = segTo - segFrom;
            const float a = u * u;
            for (const auto& zone : zones)
            {
                if (!zone.mask || (hit & zone.mask))
                    continue;
                if (zone.a == zone.b)
                {
                    const float s = a > 1e-6f ? std::clamp(((zone.a - segFrom) * u) / a, 0.f, 1.f) : 0.f;
                    if ((segFrom + u * s - zone.a).length2() <= radius2)
                        hit |= zone.mask;
                }
                else
                {
                    const osg::Vec3f v = zone.b - zone.a;
                    const osg::Vec3f w = segFrom - zone.a;
                    const float b = u * v, c = v * v, d = u * w, e = v * w;
                    const float denom = a * c - b * b;
                    float s = 0.f, t = 0.f;
                    if (denom > 1e-6f)
                    {
                        s = std::clamp((b * e - c * d) / denom, 0.f, 1.f);
                        t = (b * s + e) / std::max(c, 1e-6f);
                        if (t < 0.f)
                        {
                            t = 0.f;
                            s = std::clamp(-d / std::max(a, 1e-6f), 0.f, 1.f);
                        }
                        else if (t > 1.f)
                        {
                            t = 1.f;
                            s = std::clamp((b - d) / std::max(a, 1e-6f), 0.f, 1.f);
                        }
                    }
                    else if (c > 1e-6f)
                    {
                        // Parallel segments: check both endpoints of seg against [zone.a, zone.b] and vice versa.
                        const float t0 = std::clamp(e / c, 0.f, 1.f);
                        const float d0 = (segFrom - (zone.a + v * t0)).length2();
                        const float t1 = std::clamp(((segTo - zone.a) * v) / c, 0.f, 1.f);
                        const float d1 = (segTo - (zone.a + v * t1)).length2();
                        if (d1 < d0)
                        {
                            s = 1.f;
                            t = t1;
                        }
                        else
                        {
                            s = 0.f;
                            t = t0;
                        }
                    }
                    if (((segFrom + u * s) - (zone.a + v * t)).length2() <= radius2)
                        hit |= zone.mask;
                }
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
