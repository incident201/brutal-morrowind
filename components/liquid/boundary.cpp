#include "simulation.hpp"
#include "splash.hpp"

#include <cmath>

#include <components/misc/constants.hpp>

namespace Liquid
{
    namespace
    {
        constexpr float meter = Constants::UnitsPerMeter;

        bool compatible(const Hit& source, const Hit& hit)
        {
            // A tracked patch must not outlive any face supporting it.
            if (source.surface == Surface::Prop)
                return hit.surface == Surface::Prop && hit.receiver == source.receiver;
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
            if (candidate.surface != Surface::None && !compatible(source, candidate))
                return {};
            if (!compatible(source, candidate) || candidate.normal * direction < .15f)
            {
                const Vec under = p - n * (.005f * meter);
                candidate = supportRay(scene, under + direction * reach, under - direction * (.003f * meter));
            }
        }
        if (!compatible(source, candidate))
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

    bool Simulation::spread(const Scene& scene, SurfacePatch& p)
    {
        // A pool on a level plank can reach the edge without a tangential
        // impulse. Probe only once and on substantial growth. Slopes already
        // have a downhill path.
        const auto& m = *p.material;
        const bool level = p.normal.z() > .975f;
        if (!options.collision || m.gravity <= 0 || p.volume < 6 || p.mobile < .25f
            || (level && p.surface == Surface::Terrain) || (!level && std::abs(p.normal.z()) > .15f))
            return true;

        const float reach = std::min(.89f * p.size, .66f * p.reach);
        // Keep the four probes aligned with the receiver. World axes
        // undersample a rotated ledge and put the outlet off-centre.
        // On walls use the horizontal tangent regardless of the model.
        Vec u;
        if (level)
        {
            Vec along = p.pose.rotation * Vec(0, 1, 0);
            if (std::abs(along * p.normal) > .7f)
                along = p.pose.rotation * Vec(1, 0, 0);
            u = p.normal ^ along;
            u.normalize();
        }
        else
            u = perpendicular(p.normal);
        const Vec v = p.normal ^ u;
        const Vec start = p.point + p.normal * (.012f * meter);
        std::optional<Vec> open;
        for (const Vec& direction : { u, -u, v, -v })
        {
            // Look sideways on a wall. The ordinary flow handles its foot.
            if (!level && std::abs(direction.z()) > .5f)
                continue;
            const Vec end = p.point + direction * reach;
            const auto h = supportRay(scene, start, end - p.normal * (.0007f * meter));
            if (h.surface == Surface::Budget)
                return false;
            if (h.surface != Surface::None && (!compatible(p, h) || h.normal * p.normal > .985f))
                continue;
            const bool outside = h.surface == Surface::None || h.normal * direction > 0;
            if (level && !outside)
                continue;
            const auto joint = bend(scene, p, direction, reach, outside ? FlowStop::Edge : FlowStop::Obstacle, h);
            if (!joint)
            {
                // A grazing ray can miss a board's side even when it runs
                // the entire width. Prefer a confirmed bend on either axis
                // to detaching a bead in the first unsupported direction.
                if (level && outside && !open)
                    open = direction;
                if (mCounters.support >= Limits::supportRays || mCounters.rays >= Limits::rays)
                    return false;
                continue;
            }
            const Vec delta = joint->face.point - p.point;
            const float distance = delta.length();
            if (distance > reach || joint->face.normal.z() < -.12f)
                continue;
            // Match the footprint growth interval. The part inside the
            // pool has no independent strip or second volume of liquid.
            const float progress = std::clamp(distance / p.size, 0.f, 1.f);
            p.arrival = std::max(mTime, p.birth + (.135f + .49f * m.viscosity) * progress);
            p.fold = joint->face;
            p.foldStart = p.count;
            p.crease = { p.fold.point, p.normal };
            p.head = p.fold;
            p.stop = FlowStop::Moving;
            const float moved = p.mobile * std::max(0.f, distance - p.distance) / (p.reach - p.distance);
            p.distance = std::max(p.distance, distance);
            mCounters.transferred += moved;
            p.mobile -= moved;
            const Vec impulse = direction * (m.flowSpeed * meter * .54f);
            p.velocity = transport(impulse + p.velocity * .35f, p.normal, p.fold.normal);
            p.displacement = {};
            ++p.turns;
            ++mCounters.wraps;
            mWettings.push_back(p.foldedSpot());
            return true;
        }
        if (open)
        {
            if (!openEdge(scene, p, *open, reach, 0))
                return mCounters.support < Limits::supportRays && mCounters.rays < Limits::rays;
            p.stop = FlowStop::Edge;
            p.mobile = 0;
            p.velocity = p.displacement = {};
            ++mCounters.edges;
        }
        return true;
    }

    bool Simulation::openEdge(const Scene& scene, SurfacePatch& p, const Vec& direction, float reach, float width)
    {
        const auto& m = *p.material;
        const Hit& face = width > 0 ? p.head : static_cast<const Hit&>(p);
        if (m.gravity <= 0 || p.mobile < .5f || face.normal.z() < -.12f || direction.z() > .2f
            || !scene.active(face.point + direction * reach))
            return false;

        // A missing face can be a thin ledge or a mesh with an open side.
        // Narrow the last supported interval, never seeking the floor below.
        const Vec lift = face.normal * (.002f * meter);
        Hit lip = face;
        float lo = 0, hi = reach;
        for (unsigned i = 0; i < 9 && hi - lo > .0008f * meter; ++i)
        {
            const float distance = (lo + hi) * .5f;
            const Vec mid = face.point + direction * distance;
            const Hit h = supportRay(scene, mid + lift, mid - lift);
            if (h.surface == face.surface && h.receiver == face.receiver && h.normal * face.normal > .995f)
            {
                lo = distance;
                lip = h;
            }
            else if (h.surface == Surface::None || compatible(face, h))
                hi = distance;
            else
                return false;
        }
        if (hi == reach || !scene.active(lip.point))
            return false;

        Vec outward = face.normal.z() > .7f ? direction : face.normal;
        outward.z() = 0;
        if (outward.normalize() < .1f)
            return false;
        const float span = (lip.point - face.point).length();
        if (span >= (width > 0 ? p.reach - p.distance : p.reach))
            return false;
        if (width > 0 && span > .025f)
            advanceFilm(p, lip, span, width);

        auto& outlet = p.outlet;
        outlet.lip = lip;
        outlet.outward = outward;
        feed(p, p.mobile);
        // Wait for either the expanding footprint or the last strip to arrive.
        outlet.start += width > 0 ? std::min(.2f, span / std::max(p.velocity.length(), 1.f))
                                  : (.135f + .49f * m.viscosity) * span / p.size;
        return true;
    }

    void Simulation::feed(SurfacePatch& p, float available)
    {
        auto& o = p.outlet;
        const auto& m = *p.material;
        if (o.pending == 0)
            o.start = mTime;
        // Bound both the tail after a jet stops and the share pulled off the
        // surface. A refill adds only its own contribution to the reservoir.
        const float cap = std::min(64.f, 9.f * milliliters(m.maxRadius));
        o.pending = std::min({ cap, float(p.volume), o.pending + available * (.38f - .21f * m.adhesion) });
    }

    void Simulation::drain(const Scene& scene, SurfacePatch& p)
    {
        auto& o = p.outlet;
        const auto& m = *p.material;
        const float min = std::max(.06f, milliliters(m.minRadius));
        if (!options.collision || mTime - p.lastWet() >= std::min(6.f, m.dryTime) || o.pending < min
            || !scene.active(o.lip.point))
        {
            o.pending = o.portion = 0;
            return;
        }
        if (mTime < o.start)
            return;
        if (mBeads.size() + mReleases.size() >= Limits::beads || mBeads.size() + mDrops.size() >= Limits::drops)
        {
            ++mCounters.beadLimit;
            o.pending = o.portion = 0;
            return;
        }
        const auto seed = mix(p.seed ^ (0xa6335d31u + o.serial));
        const bool starting = o.portion <= 0;
        if (starting)
        {
            Random rng{ seed };
            const float mm
                = (7.f + 3.2f * m.tension + 2.4f * m.adhesion + 2.f * m.viscosity) * rng.between(.85f, 1.15f);
            o.portion = std::min(o.pending, milliliters(std::clamp(mm, m.minRadius, m.maxRadius)));
            const float gravity = std::clamp(std::sqrt(m.gravity), .35f, 2.f);
            o.interval = (.095f + .38f * m.viscosity + .08f * m.tension + .05f * m.adhesion) * rng.between(.78f, 1.19f)
                / gravity;
        }

        const float t = std::clamp(float(mTime - o.start) / o.interval, 0.f, 1.f);
        const float fullSize = radius(o.portion);
        if (starting || t >= 1)
        {
            // Reserve a free path for the hanging tip. A shelf, moving
            // object or door may have closed the opening during growth.
            const Vec up(0, 0, 1);
            const Vec start = o.lip.point + (o.lip.normal + up) * (.002f * meter);
            const Vec above = o.lip.point + o.outward * (1.1f * fullSize) + up * (.002f * meter);
            const Vec below = above - up * (3.4f * fullSize + .002f * meter);
            if (!scene.active(below) || supportRay(scene, start, above).surface != Surface::None
                || supportRay(scene, above, below).surface != Surface::None)
            {
                o.pending = o.portion = 0;
                return;
            }
        }

        // Grow from a pinned, nearly round cap. The final extension is
        // fast, then the ordinary flight spring rounds out the released bulb.
        const float size = fullSize * std::cbrt(t);
        const float stretch = options.deformation ? 1.f + m.deformation * (.28f * t + .94f * t * t * t * t) : 1.f;
        Vec axis = o.outward * .6f + Vec(0, 0, -1);
        axis.normalize();
        Emission e;
        e.position = o.lip.point + axis * (size * stretch * .92f);
        e.velocity = o.outward * (meter * (.075f + .045f * (1 - m.adhesion))) + Vec(0, 0, -.13f * meter);
        e.volume = o.portion;
        e.material = p.material;
        e.seed = seed;
        e.layer = p.layer;
        if (t < 1)
        {
            if (size > .01f)
            {
                auto& bead = mBeads.emplace_back(Drop{ p.id, p.emission, e.position, {}, t * e.volume, size, p.material,
                    seed, Kind::Drip, p.layer, false, 1 });
                bead.axis = axis;
                bead.stretch = stretch;
            }
            return;
        }
        auto* drop = add(e, p.emission, Kind::Drip, 1);
        if (!drop)
        {
            o.pending = o.portion = 0;
            return;
        }
        drop->axis = axis;
        drop->stretch = stretch;
        mReleases.push_back({ o.lip, p.id, drop->id });
        p.volume -= e.volume;
        mCounters.deposited -= e.volume;
        mCounters.dripped += e.volume;
        ++mCounters.drips;
        o.pending -= e.volume;
        o.portion = 0;
        ++o.serial;
        o.start += o.interval;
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
        p.crease = { joint.face.point, a };
        p.head = joint.face;
        ++p.turns;
        ++mCounters.wraps;
    }
}
