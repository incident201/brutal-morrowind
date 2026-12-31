#include "simulation.hpp"

#include <cmath>

#include <components/misc/constants.hpp>

namespace Liquid
{
    namespace
    {
        constexpr float meter = Constants::UnitsPerMeter;

        bool fixed(const Hit& hit)
        {
            return hit.surface == Surface::Static || hit.surface == Surface::Terrain;
        }

    }

    Vec transport(const Vec& v, const Vec& a, const Vec& b)
    {
        const Vec inPlane = v - a * (v * a);
        return inPlane - (a + b) * ((inPlane * b) / (1 + a * b));
    }

    Hit Simulation::supportRay(const Scene& scene, const Vec& from, const Vec& to)
    {
        if (mCounters.support >= Limits::supportRays || mCounters.rays >= Limits::rays)
        {
            ++mCounters.supportLimit;
            return { Surface::Budget, {}, {} };
        }
        ++mCounters.support;
        return cast(scene, from, to, 0, true);
    }

    std::optional<Simulation::Bend> Simulation::bend(
        const Scene& scene, const Hit& source, const Vec& direction, float reach, FlowStop reason, Hit candidate)
    {
        const auto& n = source.normal;
        const auto& p = source.point;
        const bool outside = reason == FlowStop::Edge;
        if (outside)
        {
            // A missed foot probe does not tell us whether this is a drop
            // or a bend. Look back into the side just below the old plane.
            if (candidate.surface != Surface::None && !fixed(candidate))
                return {};
            if (!fixed(candidate) || candidate.normal * direction < .15f)
            {
                const Vec under = p - n * (.005f * meter);
                candidate = supportRay(scene, under + direction * reach, under - direction * (.003f * meter));
            }
        }
        if (!fixed(candidate))
            return {};
        const Vec& m = candidate.normal;
        const float cosine = n * m;
        const float incidence = direction * m;
        if (cosine > .985f || cosine < -.8f || (outside ? incidence : -incidence) < .12f)
            return {};

        // Intersect the actual planes along the path. Contact positions
        // from the oblique clearance ray can be well above the crease.
        const float distance = (candidate.point - p) * m / incidence;
        if (distance < -.015f || distance > reach + .015f)
            return {};
        const Vec edge = p + direction * std::max(0.f, distance);
        if (!scene.active(edge))
            return {};

        // Both faces must run all the way to the intersection. Check in
        // the section perpendicular to the hinge to reject gaps and T-joints
        // whose supporting side ends short. Keep the probes below 2 mm.
        const auto touches = [&](const Hit& face, const Vec& other) {
            Vec side = other - face.normal * cosine;
            side.normalize();
            const Vec centre = edge + side * ((outside ? -.0014f : .0014f) * meter);
            const Vec depth = face.normal * (.0011f * meter);
            const auto h = supportRay(scene, centre + depth, centre - depth);
            return face.surface == h.surface && face.receiver == h.receiver && face.normal * h.normal > .98f
                && (h.point - centre).length2() < std::pow(.0009f * meter, 2.f);
        };
        if (!touches(source, m) || !touches(candidate, n))
            return {};
        candidate.point = edge;
        return Bend{ candidate, outside };
    }

    Wetting SurfacePatch::foldedSpot(bool refresh) const
    {
        WetSpot other = *this;
        static_cast<Hit&>(other) = fold;
        return { other, point, birth, 0, false, refresh, normal };
    }

    void Simulation::spread(const Scene& scene, SurfacePatch& p)
    {
        // A pool on a level plank can reach the edge without a tangential
        // impulse. Probe only once and on substantial growth. Slopes already
        // have a downhill path.
        p.searched = p.size;
        const auto& m = *p.material;
        const bool level = p.normal.z() > .975f;
        if (!options.collision || m.gravity <= 0 || p.volume < 6 || (level && p.surface == Surface::Terrain)
            || (!level && std::abs(p.normal.z()) > .15f))
            return;

        const float reach = std::min(.89f * p.size, .66f * p.reach);
        const Vec u = perpendicular(p.normal);
        const Vec v = p.normal ^ u;
        const Vec start = p.point + p.normal * (.012f * meter);
        for (const Vec& direction : { u, -u, v, -v })
        {
            // Look sideways on a wall. The ordinary flow handles its foot.
            if (!level && std::abs(direction.z()) > .5f)
                continue;
            const Vec end = p.point + direction * reach;
            const auto h = supportRay(scene, start, end - p.normal * (.0007f * meter));
            if (h.surface == Surface::Budget)
                return;
            if (h.surface != Surface::None && (!fixed(h) || h.normal * p.normal > .985f))
                continue;
            const bool outside = h.surface == Surface::None || h.normal * direction > 0;
            if (level && !outside)
                continue;
            const auto joint = bend(scene, p, direction, reach, outside ? FlowStop::Edge : FlowStop::Obstacle, h);
            if (!joint)
                continue;
            const Vec delta = joint->face.point - p.point;
            const float distance = delta.length();
            if (distance > reach || joint->face.normal.z() < -.12f)
                continue;
            // Match the footprint growth interval. The part inside the
            // pool has no independent strip or second volume of liquid.
            const float progress = std::clamp(distance / p.size, 0.f, 1.f);
            p.arrival = p.birth + (.135f + .49f * m.viscosity) * progress;
            p.fold = joint->face;
            p.head = p.fold;
            p.distance = distance;
            const float moved = p.mobile * (distance / p.reach);
            mCounters.transferred += moved;
            p.mobile -= moved;
            const Vec impulse = direction * (m.flowSpeed * meter * .54f);
            p.velocity = transport(impulse + p.velocity * .35f, p.normal, p.fold.normal);
            p.displacement = {};
            ++p.turns;
            ++mCounters.wraps;
            mWettings.push_back(p.foldedSpot());
            return;
        }
    }

    void Simulation::turn(SurfacePatch& p, const Bend& joint, float width)
    {
        Hit arrival = p.head;
        const Vec delta = joint.face.point - arrival.point;
        const float length = delta.length();
        arrival.point = joint.face.point;
        if (length > .025f)
            advanceFilm(p, arrival, length, width);

        const Vec& a = arrival.normal;
        const Vec& b = joint.face.normal;
        const float loss = (joint.outside ? .22f : .38f) + .28f * p.material->viscosity;
        const float keep = 1.f - loss * std::min(1.f, 1.f - a * b);
        p.velocity = transport(p.velocity, a, b) * keep;
        p.displacement = transport(p.displacement - delta, a, b) * keep;
        p.head = joint.face;
        ++p.turns;
        ++mCounters.wraps;
    }
}
