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

    Wetting SurfacePatch::foldedSpot(bool refresh, unsigned index) const
    {
        WetSpot other = *this;
        static_cast<Hit&>(other) = path(index).fold;
        return { other, point, birth, 0, false, refresh, normal, index };
    }

    bool Simulation::spread(const Scene& scene, SurfacePatch& p)
    {
        // A pool on a level plank can reach the edge without a tangential
        // impulse. Probe only once and on substantial growth. Slopes already
        // have a downhill path.
        const auto& m = *p.material;
        const bool level = p.normal.z() > .975f;
        const unsigned prior = p.heading.length2() > 0 ? 1 + p.branches : 0;
        const float mobility = .46f * (1.f - .55f * m.adhesion);
        const float available = prior ? float(p.volume - p.searchedVolume) * mobility : p.mobile;
        if (!options.collision || m.gravity <= 0 || p.volume < 6 || available < .25f
            || (level && p.surface == Surface::Terrain) || (!level && std::abs(p.normal.z()) > .15f))
            return true;

        const float length
            = prior ? meter * std::min(m.flowLength, .145f * std::cbrt(float(p.volume) * mobility)) : p.reach;
        const auto reachFor
            = [&](const Vec& direction) { return std::min(.89f * p.radiusAlong(direction), .66f * length); };
        if (length <= 0 || prior == Limits::paths)
            return true;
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
        struct Edge
        {
            Hit face;
            Vec direction;
            float distance, weight;
            bool fold;
        };
        std::array<Edge, 4> found;
        std::array<Vec, 4> open;
        unsigned openings = 0;
        unsigned edges = 0;
        const auto add = [&](const Hit& face, const Vec& direction, bool folded) {
            const float distance = (face.point - p.point).length();
            const float reach = reachFor(direction);
            if (distance > reach || face.normal.z() < -.12f || prior + edges >= Limits::paths)
                return;
            for (unsigned i = 0; i < prior; ++i)
                if (folded && p.path(i).fold.normal * face.normal > .97f)
                    return;
            const float coverage = 1 - distance / reach;
            const float bias = std::clamp(p.velocity * direction / meter, -.5f, .5f);
            found[edges++] = { face, direction, distance, (.10f + coverage) * (1 + bias), folded };
        };
        for (const Vec& direction : { u, -u, v, -v })
        {
            // Look sideways on a wall. The ordinary flow handles its foot.
            if (!level && std::abs(direction.z()) > .5f)
                continue;
            bool occupied = false;
            for (unsigned i = 0; i < prior; ++i)
                occupied |= p.path(i).heading * direction > .95f;
            if (occupied)
                continue;
            const float reach = reachFor(direction);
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
            // Confirm all reachable sides before allocating the mobile
            // share. Never let direction order decide which edge gets fed.
            if (mCounters.support >= Limits::supportRays || mCounters.rays >= Limits::rays)
                return false;
            if (!joint)
            {
                if (level && outside)
                    open[openings++] = direction;
                continue;
            }
            // Do not open two channels on the same diagonal face.
            if (std::ranges::any_of(std::span(found).first(edges), [&](const Edge& e) {
                    return e.face.receiver == joint->face.receiver && e.face.normal * joint->face.normal > .97f;
                }))
                continue;
            add(joint->face, direction, true);
            if (!level || edges == Limits::paths)
                break;
        }
        // A grazing probe may miss the side of a thick shelf that was
        // already confirmed on the other axis. Do not drip through it.
        const auto folds = std::span(found).first(edges);
        for (const Vec& direction : std::span(open).first(openings))
        {
            const float reach = reachFor(direction);
            const auto across = [&](const Hit& face) {
                const float cosine = direction * face.normal;
                return cosine > 0 && (face.point - p.point) * face.normal <= reach * cosine;
            };
            // On refill the best view of a bevel is often an existing
            // branch. Its probes have already been skipped above.
            bool blocked = false;
            for (unsigned i = 0; i < prior; ++i)
                blocked |= across(p.path(i).fold);
            if (blocked || std::ranges::any_of(folds, [&](const Edge& e) { return across(e.face); }))
                continue;
            if (const auto lip = traceLip(scene, p, direction, reach))
                add(*lip, direction, false);
            if (mCounters.support >= Limits::supportRays || mCounters.rays >= Limits::rays)
                return false;
        }
        if (!edges)
            return true;
        // A tiny deposit has enough water for a single contact line.
        if (available < 4 && edges > 1)
        {
            const auto best = std::ranges::max_element(std::span(found).first(edges), {}, &Edge::weight);
            found[0] = *best;
            edges = 1;
        }
        float weight = float(prior);
        for (const auto& e : std::span(found).first(edges))
            weight += e.weight;
        // A refill can reach an additional edge. Existing routes keep their
        // history and relinquish a proportional share of pending water.
        const float retained = prior / weight;
        for (unsigned i = 0; i < prior; ++i)
        {
            auto& current = p.path(i);
            current.share *= retained;
            current.mobile *= retained;
            current.outlet.pending *= retained;
            current.outlet.portion = std::min(current.outlet.pending, current.outlet.portion);
        }
        const Vec velocity = prior ? Vec{} : p.velocity;
        for (unsigned i = prior; i < prior + edges; ++i)
        {
            const auto& e = found[i - prior];
            if (i)
            {
                p.sides[i - 1].emplace();
                p.branches = i;
            }
            auto& f = p.path(i);
            f.branch = i;
            f.heading = e.direction;
            f.share = e.weight / weight;
            f.mobile = available * f.share;
            f.reach = length;
            // A smaller share takes longer to wet the lip. Give separate
            // pinning sites their own reproducible delay before detachment.
            Random rng{ mix(p.seed ^ (0x4ab79d5fu * (i + 1))) };
            const float delay = (1.f - f.share) * rng.between(.04f, .22f);
            const float wait = (.135f + .49f * m.viscosity) * e.distance / p.size + delay;
            if (!e.fold)
            {
                f.outlet.lip = e.face;
                f.outlet.outward = e.direction;
                f.outlet.outward.z() = 0;
                f.outlet.outward.normalize();
                feed(p, f, f.mobile);
                f.outlet.start += wait;
                f.stop = FlowStop::Edge;
                f.mobile = 0;
                f.velocity = f.displacement = {};
                ++mCounters.edges;
                continue;
            }
            f.arrival = std::max(mTime, p.birth + wait);
            f.fold = e.face;
            f.foldStart = f.count;
            f.crease = { f.fold.point, p.normal };
            f.head = f.fold;
            f.stop = FlowStop::Moving;
            const float moved = f.mobile * std::max(0.f, e.distance - f.distance) / (f.reach - f.distance);
            f.distance = std::max(f.distance, e.distance);
            mCounters.transferred += moved;
            f.mobile -= moved;
            const Vec impulse = e.direction * (m.flowSpeed * meter * .54f);
            f.velocity = transport(impulse + velocity * .35f, p.normal, f.fold.normal);
            f.displacement = {};
            ++f.turns;
            ++mCounters.wraps;
            mWettings.push_back(p.foldedSpot(false, i));
        }
        return true;
    }

    std::optional<Hit> Simulation::traceLip(const Scene& scene, const Hit& face, const Vec& direction, float reach)
    {
        if (!scene.active(face.point + direction * reach))
            return {};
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
                return {};
        }
        if (hi == reach || !scene.active(lip.point))
            return {};

        return lip;
    }

    bool Simulation::openEdge(
        const Scene& scene, const SurfacePatch& pool, FlowPath& p, const Vec& direction, float reach, float width)
    {
        const auto& m = *pool.material;
        const Hit& face = p.head;
        if (m.gravity <= 0 || p.mobile < .5f || face.normal.z() < -.12f || direction.z() > .2f)
            return false;
        const auto end = traceLip(scene, face, direction, reach);
        if (!end)
            return false;
        const auto& lip = *end;
        Vec outward = face.normal.z() > .7f ? direction : face.normal;
        outward.z() = 0;
        if (outward.normalize() < .1f)
            return false;
        const float span = (lip.point - face.point).length();
        if (span >= p.reach - p.distance)
            return false;
        if (span > .025f)
            advanceFilm(pool, p, lip, span, width);

        auto& outlet = p.outlet;
        outlet.lip = lip;
        outlet.outward = outward;
        feed(pool, p, p.mobile);
        outlet.start += std::min(.2f, span / std::max(p.velocity.length(), 1.f));
        return true;
    }

    void Simulation::feed(const SurfacePatch& p, FlowPath& path, float available)
    {
        auto& o = path.outlet;
        const auto& m = *p.material;
        if (o.pending == 0)
            o.start = mTime;
        // Bound both the tail after a jet stops and the share pulled off the
        // surface. A refill adds only its own contribution to the reservoir.
        const float cap = std::min(64.f, 9.f * milliliters(m.maxRadius));
        o.pending = std::min({ cap * std::sqrt(path.share), float(p.volume) * path.share,
            o.pending + available * (.38f - .21f * m.adhesion) });
    }

    void Simulation::drain(const Scene& scene, SurfacePatch& p, FlowPath& path)
    {
        auto& o = path.outlet;
        const auto& m = *p.material;
        const float min = std::max(.06f, milliliters(m.minRadius));
        if (!options.collision || mTime - p.lastWet() >= std::min(6.f, p.effectiveDryTime()) || o.pending < min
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
        const auto seed = mix(p.seed ^ (0xa6335d31u + o.serial + 0x7d35c5adu * path.branch));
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
        e.dryTime = p.effectiveDryTime();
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
        o.pending -= e.volume;
        o.portion = 0;
        withdraw(p, e.volume);
        mCounters.dripped += e.volume;
        ++mCounters.drips;
        ++o.serial;
        o.start += o.interval;
    }

    void Simulation::turn(const SurfacePatch& pool, FlowPath& p, const Bend& joint, float width)
    {
        Hit arrival = p.head;
        const Vec delta = joint.face.point - arrival.point;
        const float length = delta.length();
        arrival.point = joint.face.point;
        if (length > .025f)
            advanceFilm(pool, p, arrival, length, width);

        const Vec& a = arrival.normal;
        const Vec& b = joint.face.normal;
        const float loss = (joint.outside ? .22f : .38f) + .28f * pool.material->viscosity;
        const float keep = 1.f - loss * std::min(1.f, 1.f - a * b);
        p.velocity = transport(p.velocity, a, b) * keep;
        p.displacement = transport(p.displacement - delta, a, b) * keep;
        p.crease = { joint.face.point, a };
        p.head = joint.face;
        ++p.turns;
        ++mCounters.wraps;
    }
}
