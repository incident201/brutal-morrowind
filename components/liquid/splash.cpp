#include "splash.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <components/misc/constants.hpp>

namespace Liquid
{
    float milliliters(float radiusMm)
    {
        return (4.f * std::numbers::pi_v<float> / 3000.f) * radiusMm * radiusMm * radiusMm;
    }

    float filmCapacity(const Material& material)
    {
        // Nominal millilitres at a depth of 16 mm before the thick
        // sheet spreads. A more viscous material stays deeper.
        return std::numbers::pi_v<float> * filmRadiusMetres * filmRadiusMetres * 16000.f
            * (1 + .8f * material.viscosity);
    }

    void depart(Drop& d, float age, const Contact& c)
    {
        d.age = age;
        if (c.transient && c.receiver)
        {
            // A broad strand still overlaps a sleeve after the usual
            // spray delay. Allow about one diameter of relative travel.
            // Other blockers, including neighbouring actors, stay solid.
            float delay = .055f;
            if (d.largeDrip())
            {
                const float speed = (Vec(d.velocity) - c.surfaceVelocity).length();
                delay = std::clamp(2.f * d.size / std::max(speed, 2.f * Constants::UnitsPerMeter), delay, .22f);
            }
            d.displaced[0] = c.receiver;
            d.displacedCount = 1;
            d.clearUntil = age + delay;
        }
    }

    void intersectWater(SweepHit& hit, const Vec& from, const Vec& to, float size, const Spheroid& shape, float level,
        float solidFraction)
    {
        if (std::min(from.z(), to.z()) > level + size * shape.bound())
            return;
        const Vec up(0, 0, 1);
        if (from.z() < level)
        {
            hit = { { Surface::Water, from, up }, {}, 0, 0 };
            return;
        }
        Vec tip = up * size;
        if (size > 0 && !shape.round())
        {
            // Transform the plane normal into the unit sphere, then
            // transform its support point back into the swept spheroid.
            Vec normal = shape.fromSphere(up);
            normal.normalize();
            tip = shape.fromSphere(normal) * size;
        }
        const float gap = from.z() - level - tip.z();
        if (gap > 0 && to.z() - level > tip.z())
            return;
        const float t = gap > 0 ? std::min(1.f, gap / (from.z() - to.z())) : 0.f;
        // A bank can catch the flank before the tip reaches the plane.
        // Reject submerged bottoms even for shallow, grazing casts.
        if (hit.surface != Surface::None && hit.point.z() >= level && (solidFraction < 0 || solidFraction <= t))
            return;
        Vec point = from + (to - from) * t - tip;
        point.z() = level;
        hit = { { Surface::Water, point, up }, {}, 0, t };
    }

    namespace
    {
        constexpr float meter = Constants::UnitsPerMeter;
        constexpr float circle = 2 * std::numbers::pi_v<float>;

        Vec radial(const Vec& side, const Vec& up, float angle)
        {
            return side * std::cos(angle) + up * std::sin(angle);
        }

        Vec direction(const Vec& n, const Vec& side, const Vec& up, float angle, float cosTheta)
        {
            return n * cosTheta + radial(side, up, angle) * std::sqrt(std::max(0.f, 1.f - cosTheta * cosTheta));
        }

        // A grazing impact transfers tangential momentum. Only the normal
        // component can drive the sheet back out of the solid.
        Vec splashVelocity(
            const Contact& c, const Vec& side, const Vec& up, float angle, Random& rng, float rim, float jet)
        {
            if (c.surface == Surface::None)
                return c.velocity * .37f
                    + direction({ 0, 0, 1 }, { 1, 0, 0 }, { 0, 1, 0 }, angle, rng.between(-1, 1))
                    * (rng.between(.16f, .53f) * c.velocity.length());
            const float approach = std::max(0.f, -c.normal * c.velocity);
            const Vec tangent = c.velocity + c.normal * approach;
            const float speed = std::min(approach, 16 * meter);
            const Vec outward = radial(side, up, angle);
            if (jet > 0)
            {
                // A thin fraction escaping from under a heavy volume moves
                // faster than the massive leading edge. Bound its range
                // independently of the drop count and the incident speed.
                const float speedScale = std::min(speed, 5.5f * meter);
                const float drift = rng.between(.22f, .52f);
                const float spread = rng.between(.14f, .43f) + jet * rng.between(.35f, 1.07f);
                const float lift = rng.between(.08f, .28f) + jet * rng.between(.02f, .54f);
                return tangent * drift + (outward * spread + c.normal * lift) * speedScale;
            }
            if (c.surface == Surface::Water)
            {
                // A free surface yields downwards. A smaller, steeper fan
                // escapes from the rim of the cavity than from a hard floor.
                return tangent * rng.between(.16f, .43f) + outward * (speed * rng.between(.07f, .26f))
                    + c.normal * (speed * rng.between(.10f, .43f));
            }
            return tangent * rng.between(.27f, .64f) + outward * (speed * rng.between(.13f, .46f) * (1 + .65f * rim))
                + c.normal * (speed * rng.between(.045f + .055f * rim, .28f + .395f * rim));
        }

        constexpr unsigned maxStrands = Limits::strands;
        // Each strand has a head and an optional tail. Even if every
        // piece lands together they share one normal secondary fan.
        constexpr unsigned strandChildren = Limits::children / (2 * maxStrands);
        static_assert(strandChildren > 0 && strandChildren <= Limits::lobes);

        float intensity(const Contact& c, const Material& m)
        {
            const float speed = c.velocity.length() / meter;
            const float incoming = c.surface == Surface::None ? speed : std::max(0.f, -(c.normal * c.velocity) / meter);
            const float t = std::clamp((.77f * incoming + .23f * speed - .7f) / 9.f, 0.f, 1.f);
            return t * t * (3 - 2 * t) * m.splash * (1 - .53f * m.viscosity);
        }
    }

    Vec Spray::position(double now) const
    {
        const float t = std::clamp(float(now - birth), 0.f, life);
        // Slightly stronger drag for spray. A local arc shared with the lifetime test below.
        return origin + velocity * (t / (1.f + material->drag * t))
            - Vec(0, 0, Constants::GravityUnits * material->gravity * .5f * t * t);
    }

    void Simulation::launchCone(const Emission& e, Id id)
    {
        const float density = detail(e.position, radius(e.volume));
        const int count = std::clamp(int(38.f * std::sqrt(e.volume / 250.f) * density), 1, int(Limits::children));
        Vec n = e.velocity;
        if (n.normalize() < 1e-5f)
            n.set(0, 0, 1);
        const Vec side = perpendicular(n), up = n ^ side;
        const float cosLimit = std::cos(e.angle * circle / 720.f);
        Random rng{ e.seed };
        float remaining = e.volume;
        for (int i = 0; i < count && remaining > 0; ++i)
        {
            Emission part = e;
            part.seed = mix(e.seed + i);
            const Portion drop(remaining, remaining / (count - i) * (i + 1 == count ? 1.f : rng.between(.65f, 1.35f)));
            part.volume = drop.taken;
            const float angle = (i + rng.unit()) * (circle / count);
            part.velocity = direction(n, side, up, angle, rng.between(cosLimit, 1.f))
                * (e.velocity.length() * rng.between(.75f, 1.05f));
            if (!add(part, id, Kind::Free, 0))
                break;
            remaining = drop.remaining;
        }
        if (remaining > 0)
            mCounters.disperse(remaining, Loss::Budget);
    }

    void Simulation::spray(const Contact& c, const Drop& parent, float energy, float density, float rim, float jet)
    {
        const auto& m = *parent.material;
        const float scale = std::min(1.35f, std::sqrt(c.volume / 250.f)) * energy * density;
        const float thickness
            = c.transient || c.surface == Surface::None ? std::clamp(parent.size / (.15f * meter), 1.f, 2.6f) : 1.f;
        const Vec side = perpendicular(c.normal), up = c.normal ^ side;
        for (bool fog : { false, true })
        {
            auto& pool = fog ? mMist : mFine;
            const unsigned max = fog ? Limits::mist : Limits::fine;
            unsigned count = std::lround((fog ? 16 : 116 * (1 + rim)) * scale * (1 - m.viscosity * .69f));
            if (count + pool.size() > max)
            {
                ++(fog ? mCounters.mistLimit : mCounters.fineLimit);
                count = max - pool.size();
            }
            Random rng{ mix(parent.seed ^ (fog ? 0xeabc17u : 0xaff1u)) };
            for (unsigned i = 0; i < count; ++i)
            {
                const float angle = (i + rng.unit()) * (circle / count);
                const Vec velocity
                    = splashVelocity(c, side, up, angle, rng, fog ? 0.f : rim, jet) * (fog ? .35f : 1.27f);
                const float size = meter * (fog ? rng.between(.017f, .052f) : thickness * rng.between(.0016f, .0047f));
                float life = fog ? rng.between(.08f, .23f) : rng.between(.08f, .34f);
                const float normalGravity = Constants::GravityUnits * m.gravity * c.normal.z();
                if (normalGravity > 0 && c.surface != Surface::None)
                    life = std::min(
                        life, 2.f * std::max(0.f, velocity * c.normal) / (normalGravity * (1.f + m.drag * life)));
                const float delay = jet > 0 ? jet * .13f * rng.unit() : 0.f;
                if (life > .012f)
                    pool.push_back({ c.point + c.normal * size, velocity + c.surfaceVelocity, size, life,
                        c.time + delay, parent.material, parent.layer });
            }
        }
        mCounters.peakFine = std::max(mCounters.peakFine, unsigned(mFine.size()));
        mCounters.peakMist = std::max(mCounters.peakMist, unsigned(mMist.size()));
    }

    std::optional<ImpactCap> Crown::cap(double now) const
    {
        const float age = std::max(0.f, float(now - birth));
        if (age >= collapse)
            return std::nullopt;
        const float t = age / collapse;
        const float free = 1 - t;
        if (landing)
        {
            // Continue the upper surface down from its incident speed.
            // The centre descends by half that distance because the
            // bottom is pinned at the actual swept point.
            const float press = t * std::lerp(landing->initialRate, 1.f, t);
            const Vec normalExtent = normal * (landing->offset * normal);
            Vec slide = drift * (age / .32f);
            slide *= size / (size + slide.length());
            const Vec centre = point + landing->offset - normalExtent * press + slide
                + carrierVelocity.value_or(Vec{}) * std::min(age, .05f);
            Drop body{ 0, 0, centre, drift, 0, size, material, seed, Kind::Blob, layer, false };
            body.axis = axis;
            body.stretch = stretch;
            body.age = incomingAge + age;
            const float fade = std::min(1.f, (1.f - press) * 3.2f);
            return ImpactCap{ body, fade * fade * (3 - 2 * fade), normalExtent / size, press };
        }
        // Start on the last swept sphere with its incident shape, phase
        // and highlight intact. As the foot spreads the remaining volume
        // sinks into the growing film, flattening along the contact normal.
        // A cut has only one round leading surface. The retained part
        // rises out of its foot as the moving part leaves, without a
        // second complete ball appearing on the shelf.
        const float unpressed = free * free * (separation ? .30f : 1.f);
        const float press = 1 - unpressed;
        const float scale = (1 - (carrierVelocity ? .80f : .50f) * t * t) * (separation ? .82f : 1.f);
        const float height = std::lerp(stretch, carrierVelocity ? .28f : .10f, press);
        const Vec down = normal * (axis * normal < 0 ? -1.f : 1.f);
        Vec direction = axis + (down - axis) * std::min(1.f, press * 2.5f);
        direction.normalize();
        const float centre = size * (unpressed + (carrierVelocity ? .22f * scale * press : 0));
        Vec slide = drift * (age * (1 - .5f * t));
        slide *= std::min(1.f, .75f * size / std::max(.001f, slide.length()));
        const Vec position = point + normal * centre + slide + carrierVelocity.value_or(Vec{}) * age;
        Drop body{ 0, 0, position, drift, 0, size * scale, material, seed, Kind::Blob, layer, false };
        body.age = incomingAge + age;
        body.axis = direction;
        body.stretch = height;
        const float fade = std::min({ 1.f, 1.65f * free, separation ? 3.8f * t : 1.f });
        return ImpactCap{ body, fade * fade * (3 - 2 * fade) };
    }

    std::optional<Drop> Crown::departing(const Drop& child, double now) const
    {
        if (!separation || child.id != separation->drop || now < birth || now >= birth + life)
            return {};
        const float t = float(now - birth) / life;
        const float free = std::min(1.f, t * 4.2f);
        const float joined = 1 - free * free * (3 - 2 * free);
        Drop body = child;
        body.position += separation->offset * joined;
        body.size = std::lerp(body.size, separation->radius, joined);
        body.stretch = std::lerp(body.stretch, stretch, joined);
        // Aim the tapered tail back at the wet edge. Let it spring free
        // once the leading end is beyond the reach of the sheet.
        Vec tether = Vec(body.position) - separation->lip;
        const float distance = tether.normalize();
        const float bend = std::clamp(2 - .64f * distance / body.size, 0.f, 1.f);
        if (tether * body.axis > 0)
        {
            body.axis += (tether - body.axis) * (.72f * bend * (1 - joined));
            body.axis.normalize();
        }
        return body;
    }

    std::optional<Simulation::Overhang> Simulation::divide(
        const Scene& scene, const Drop& d, const Vec& centre, Contact& c)
    {
        // Only a bulk landing can leave a second bulk volume. Bursts,
        // spray, jets and collisions with animated surfaces cost no probes.
        if (d.volume < 30 || d.cuts >= Limits::turns || (c.surface != Surface::Static && c.surface != Surface::Prop)
            || c.normal.z() < .04f || c.velocity.z() >= -.5f * c.velocity.length())
            return {};

        const float r = d.size;
        const auto same = [&](const Hit& h) { return h.surface == c.surface && h.receiver == c.receiver; };
        // Over the void a sphere touches the edge first. Its separation
        // normal points to the centre, not along the supporting face.
        Hit top = c;
        Vec out(c.normal.x(), c.normal.y(), 0);
        // A small tilt can run along the shelf. Its horizontal component
        // does not reliably point inwards at the lip. Use the ring below
        // to locate the edge in that case, just as on a level surface.
        if (c.normal.z() < .997f)
        {
            out.normalize();
            const Vec p = c.point - out * (.16f * r);
            const Vec z(0, 0, .22f * r);
            top = supportRay(scene, p + z, p - z);
            if (!same(top) || top.normal.z() < .94f || std::abs((top.point - c.point) * top.normal) > .05f * r)
                return {};
        }
        const Vec& n = top.normal;
        const float approach = -c.velocity * n;
        if (approach < .4f * c.velocity.length())
            return {};
        Vec along = c.velocity / approach;
        Vec footprint = centre + along * ((centre - top.point) * n);
        const auto probe = [&](const Vec& p) {
            const Vec lift = n * (.085f * r);
            return supportRay(scene, p + lift, p - lift);
        };

        // Map a cut in the receiving plane back to the unit ball. The
        // support vector includes both axial strain and oblique incidence.
        const auto extent = [&](const Vec& u) {
            const Vec plane = u + n * (u * along);
            const float s = d.stretch;
            Vec v = plane / s + d.axis * ((s * s - 1.f / s) * (d.axis * plane));
            v *= r / std::sqrt(plane * v);
            return v + along * (v * n);
        };
        Vec edge = c.point;
        out = c.normal - n * (c.normal * n);
        if (out.normalize() < .015f)
        {
            // A full landing ends here after four short rays. Neighbouring
            // coplanar receivers count as support, even with a different ID.
            Vec u = perpendicular(n);
            const Vec v = n ^ u;
            Vec open;
            Vec face = n;
            out.set(0, 0, 0);
            for (const Vec& dir : { u, -u, v, -v })
            {
                const Vec q = footprint + extent(dir) * .97f;
                const auto h = probe(q);
                if (h.surface == Surface::Budget || h.surface == Surface::Invalid)
                    return {};
                if (h.surface == Surface::None)
                {
                    open = q;
                    out += dir;
                }
                else if (same(h) && h.normal * n > .995f && std::abs((h.point - c.point) * h.normal) < .05f * r)
                    face = h.normal;
            }
            if (out.normalize() < .5f)
                return {};
            // A sweep against the rim may report a near-vertical separation
            // normal. Use the actual face from a support ray for the longer
            // probes and the clearance sweep. Reproject the ring onto that face.
            if (face != n)
            {
                const float speed = -c.velocity * face;
                if (speed < .4f * c.velocity.length())
                    return {};
                top.normal = face;
                along = c.velocity / speed;
                footprint = centre + along * ((centre - top.point) * n);
                open -= n * ((open - top.point) * n);
                out -= n * (out * n);
                out.normalize();
            }
            Vec reach = open - top.point;
            const float span = reach.normalize();
            if (const auto joint = bend(scene, top, reach, span, FlowStop::Edge, {}))
            {
                edge = joint->face.point;
                const Vec side = joint->face.normal;
                out = side - n * (n * side);
                out.normalize();
            }
            else
            {
                // A thin shelf may have no side triangles. Locate its two
                // ends across the footprint to recover an arbitrarily yawed lip.
                const Vec side = n ^ out;
                const float length = 1.7f * (extent(out) * out);
                const auto end = [&](float offset, Vec& p) {
                    const Vec origin = footprint + side * offset;
                    float a = -length, b = length;
                    if (!same(probe(origin + out * a)) || probe(origin + out * b).surface != Surface::None)
                        return false;
                    for (int i = 0; i < 8; ++i)
                    {
                        const float mid = (a + b) * .5f;
                        const auto h = probe(origin + out * mid);
                        if (same(h))
                            a = mid;
                        else if (h.surface == Surface::None)
                            b = mid;
                        else
                            return false;
                    }
                    p = origin + out * ((a + b) * .5f);
                    return true;
                };
                Vec left, right;
                if (!end(-.36f * r, left) || !end(.36f * r, right))
                    return {};
                edge = (left + right) * .5f;
                out = (right - left) ^ n;
                out.normalize();
            }
        }
        const Vec reach = extent(out);
        const float width = reach * out;
        const float x = std::clamp(((edge - footprint) * out) / width, -1.f, 1.f);
        // Integral of 3/4 (1-x^2), not the area of a circular segment.
        const float fraction = .25f * (1 + x) * (1 + x) * (2 - x);
        const Portion cut(d.volume, d.volume * fraction);
        const float through = cut.remaining;
        if (fraction > .98f || through < 4)
            return {};
        // First moment of each half. The supported centroid must actually
        // lie on this shelf. A slit or a second obstruction must never let
        // the surviving sphere teleport to the other side.
        const float moment = .1875f * (1 - x * x) * (1 - x * x);
        const auto hit = probe(footprint - reach * (.75f * (1 - x) * (1 - x) / (2 - x)));
        if (fraction > 0 && (!same(hit) || hit.normal * n < .98f))
            return {};
        const float size = radius(through);
        const Vec shift = reach * (moment / (1 - fraction));
        Sweep clearance;
        if (options.deformation)
            clearance.shape = d.spheroid();
        const float side = size * std::max(1.f, clearance.shape.fromSphere(out).length());
        // The centre and its projection need not be equally far from the
        // lip. Even a small tilt in the contact normal can put the lower
        // end of the clearance sweep back inside the supporting face.
        const float gap = std::min((centre - edge) * out, (footprint - edge) * out) + shift * out;
        const Vec exit = centre + shift + out * std::max(0.f, side + .0015f * meter - gap);
        // A thin falling lobe can be closer to a rim than the radius of
        // its equal-volume sphere. Sweep away using its real profile,
        // allowing only a small contact tolerance at the starting plane.
        const float support = clearance.shape.fromSphere(c.normal).length();
        const float initial = std::min(size, ((centre - c.point) * c.normal - .0005f * meter) / support);
        if (initial <= 0.f)
            return {};
        // Check the whole opening at the height of the lip, including
        // room to round out again. A centre ray alone can fit in a slit.
        const Vec opening = exit + along * ((exit - top.point) * n);
        const bool ignore = d.ignorePlayer && d.age < .15f;
        if (!scene.active(exit) || !scene.active(opening) || mCounters.spheres + 2 >= mSweepEnd
            || query(scene, centre, exit, initial, ignore, clearance).surface != Surface::None
            || cast(scene, exit, opening, side, ignore).surface != Surface::None)
            return {};
        if (fraction > 0)
            static_cast<Hit&>(c) = hit;
        c.volume = cut.taken;
        c.passing = through;
        return Overhang{ exit, footprint + out * ((edge - footprint) * out) };
    }

    void Simulation::shed(const Contact& c, const Drop& parent, float detail, float& remaining, bool coated)
    {
        // A surface moving out from under the liquid cannot retain its
        // entire deposit. Resolve the excess into a few coherent strands.
        // They are secondary, so they can wet the next surface without
        // applying another impulse or recursively producing more strands.
        const auto& m = *parent.material;
        // Only a thin coating can cling to a moving receiver. Bound the
        // unresolved film by the wetted hemisphere, at most 2 mm thick.
        // When tipping a real pool its retained part stays on that pool.
        const float r = parent.size / meter;
        const float coating = parent.id ? std::min(.24f * remaining, circle * r * r * 2000.f) : .24f * remaining;
        float volume = coated ? remaining : remaining - coating * m.adhesion;
        const bool deflect = parent.generation != 0;
        // At capacity, a retiring parent can still become one coherent
        // strand, never a fan. A continuing portion owns its slot already.
        const bool replace = parent.id && !c.passing && volume >= 20
            && mDrops.size() + 2 * maxStrands > Limits::drops - Limits::primaryReserve;
        const unsigned count = deflect || replace
            ? 1u
            : std::clamp(unsigned(std::lround((1 + 1.65f * std::cbrt(volume / 250)) * detail)), 1u, maxStrands);
        const float approach = std::max(0.f, -c.normal * c.velocity);
        const Vec tangent = c.velocity + c.normal * approach;
        const Vec side = perpendicular(c.normal), up = c.normal ^ side;
        const float speed = std::clamp(approach, .45f * meter, 14.f * meter) * (1 - .5f * m.viscosity);
        Random rng{ mix(parent.seed ^ 0x5ca8ce75u) };
        const float phase = rng.unit() * circle;
        for (unsigned i = 0; i < count; ++i)
        {
            const float amount = i + 1 == count ? volume : volume * rng.between(.65f, 1.4f) / (count - i);
            volume -= amount;
            const float angle = phase + (i + rng.between(-.29f, .29f)) * (circle / count);
            const Vec outward = radial(side, up, angle);
            const Vec sideways = outward * rng.between(.19f, .51f) + c.normal * rng.between(.055f, .22f);
            const Vec slide = tangent * rng.between(.53f, .86f);
            const float tail = !deflect && !replace && amount > 12 ? rng.between(.20f, .42f) : 0;
            Id head = 0;
            for (float part : { 1 - tail, tail })
            {
                if (part == 0)
                    break;
                Emission e;
                e.position = c.point + (c.normal * .43f + outward * (head ? .07f : .23f)) * parent.size;
                e.velocity = c.surfaceVelocity + slide + sideways * (speed * (head ? .52f : 1.f));
                if (deflect)
                {
                    // A returning strand may touch the rotating object or a
                    // second moving obstruction. Slide one packet clear at
                    // the local surface velocity, without another fan or kick.
                    e.position = c.point + c.normal * parent.size;
                    e.velocity = c.surfaceVelocity + tangent * .78f + c.normal * (.18f * speed);
                }
                e.material = parent.material;
                e.layer = parent.layer;
                e.seed = mix(rng.state + (head ? 1 : 0));
                e.dryTime = parent.effectiveDryTime();
                const Portion strand(remaining, amount * part);
                if (!strand.taken)
                    break;
                e.volume = strand.taken;
                auto* d = add(e, c.emission, Kind::Drip, parent.generation + 1, replace);
                if (!d)
                    return;
                remaining = strand.remaining;
                depart(*d, parent.age, c);
                if (options.deformation)
                {
                    // The separated tips are still fed by a narrowing neck.
                    // Give larger strands longer to round off, including
                    // after the rendered connection has broken.
                    const float pull = (head ? 1.23f : .92f) * m.deformation;
                    d->stretch = 1 + pull;
                    d->pull = pull * std::clamp(e.velocity.length() / meter, 0.f, 1.f);
                    d->pullTime = std::clamp(.05f + 2.4f * d->size / meter, .07f, .20f);
                }
                if (head && options.surface)
                    link(head, *d, false);
                head = d->id;
            }
        }
    }

    bool Simulation::launchLobe(
        const Contact& c, const Drop& parent, unsigned index, float volume, const Vec& velocity, Crown* sheet)
    {
        Emission e;
        e.volume = volume;
        e.position = c.point + c.normal * (radius(volume) + .001f * meter);
        e.velocity = velocity + c.surfaceVelocity;
        e.material = parent.material;
        e.layer = parent.layer;
        e.dryTime = parent.effectiveDryTime();
        e.seed = mix(parent.seed + index + 109);
        // Keep the new portion in the ordinary sweep and child budgets.
        // This is a terminal part of the sheet, so it cannot start another fan.
        auto* d = add(e, c.emission, Kind::Drip, Limits::generations);
        if (!d)
            return false;
        d->age = parent.age;
        if (sheet)
        {
            sheet->lobes[sheet->lobeCount++] = { d->id, c.point };
            const float g = Constants::GravityUnits * parent.material->gravity;
            const float flight = 2 * (velocity * c.normal) / std::max(1.f, c.normal.z() * g);
            sheet->life = std::max(sheet->life, std::clamp(flight + .075f, .34f, .5f));
        }
        if (options.deformation)
        {
            d->pull = parent.material->deformation * Random{ e.seed }.between(.92f, 1.53f);
            d->stretch = 1 + d->pull;
            d->pullTime = .52f;
        }
        return true;
    }

    unsigned Simulation::spillOver(
        const Scene& scene, const Contact& c, const Drop& parent, float& remaining, Crown* sheet)
    {
        const auto& m = *parent.material;
        const float capacity = filmCapacity(m);
        if (!parent.id || c.volume <= capacity || c.normal.z() < .9f || m.gravity <= 0 || !options.collision
            || (parent.kind != Kind::Blob && !parent.largeDrip()))
            return 0;

        // A deep landing can exceed the whole lid, even if the centre of
        // the incident volume is supported. Estimate the unsupported area
        // in radial sectors. Adjacent level receivers close a seam.
        const unsigned sectors = parent.generation ? strandChildren : Limits::lobes;
        const unsigned available = std::min(Limits::supportRays - mCounters.support, Limits::rays - mCounters.rays);
        if (available < 2 * sectors)
            return 0;
        const unsigned probes = std::min(5u, available / sectors);
        Contact support = c;
        if (c.normal.z() < .999f && available > probes * sectors)
        {
            // A glancing sweep against the lip can return the separation
            // normal of the rim. Use the actual face for the outgoing arcs.
            const Vec z(0, 0, .05f * meter);
            const auto face = supportRay(scene, c.point + z, c.point - z);
            if (face.surface == c.surface && face.receiver == c.receiver && face.normal.z() > .98f)
                support.normal = face.normal;
        }
        const Vec& n = support.normal;
        const float reach = filmRadiusMetres * meter * std::sqrt(c.volume / capacity);
        const Vec side = perpendicular(n), up = n ^ side;
        const Vec tangent = c.velocity - n * (n * c.velocity);
        const float gravity = Constants::GravityUnits * m.gravity * n.z();
        const Vec bias = tangent * (1.f / std::max(4 * meter, -c.velocity * n));
        Random rng{ mix(parent.seed ^ 0x4017fc2bu) };
        const float phase = rng.unit() * circle;
        unsigned launched = 0;
        for (unsigned i = 0; i < sectors; ++i)
        {
            Vec dir = radial(side, up, phase + (i + rng.between(-.15f, .15f)) * (circle / sectors)) + bias;
            dir.normalize();
            const auto open = [&](float distance) {
                const Vec p = c.point + dir * distance;
                const Vec height = n * (.09f * meter);
                return scene.active(p) && supportRay(scene, p + height, p - height).surface == Surface::None;
            };
            // Find the first gap before refining it. A distant table at
            // the same height must not make a narrow lid appear continuous.
            float lo = 0, hi = reach;
            bool found = false;
            for (unsigned j = 0; j < probes; ++j)
            {
                float next = reach;
                if (found)
                    next = .5f * (lo + hi);
                else if (j + 1 < probes)
                    next = std::min(reach, std::max(filmRadiusMetres * meter, 2.f * lo));
                if (open(next))
                {
                    hi = next;
                    found = true;
                }
                else
                {
                    lo = next;
                    if (next == reach)
                        break;
                }
            }
            if (!found)
                continue;
            const float fraction = (lo + hi) * .5f / reach;
            const float retained = std::max(capacity, c.volume * fraction * fraction);
            const Portion part(remaining, (c.volume - retained) / sectors);
            if (part.taken < 20)
                continue;
            // Leave from the actual impact. The entire crossing of the
            // lid is swept, including any intervening wall or higher step.
            const float path = hi + radius(part.taken) + .025f * meter;
            const float slide = std::max(0.f, tangent * dir);
            const float speed = std::max(
                1.24f * std::sqrt(gravity * path), std::min(9.f * meter, .53f * slide - .38f * (n * c.velocity)));
            const float lift = .55f * gravity * path / speed;
            if (!launchLobe(support, parent, launched, part.taken, dir * speed + n * lift, sheet))
                break;
            remaining = part.remaining;
            ++launched;
        }
        return launched;
    }

    unsigned Simulation::spreadBulk(
        const Contact& c, const Drop& parent, float approach, const Vec& tangent, float& remaining, Crown* sheet)
    {
        const auto& m = *parent.material;
        const float excess = c.volume - filmCapacity(m);
        if (excess <= 0 || c.normal.z() <= 0 || approach <= meter || parent.kind != Kind::Blob || !parent.id)
            return 0;
        // A deep sheet has enough inertia to carry coherent portions beyond
        // the pinned film. Launch them low, in the local contact frame. On
        // an incline the incoming tangent already points downhill.
        const float grade = std::sqrt(std::max(0.f, 1 - c.normal.z() * c.normal.z()));
        const float release = std::clamp((approach / meter - 1) / 3.f, 0.f, 1.f);
        float mobile = excess * release * (.52f + .44f * grade) * m.splash * (1 - .5f * m.viscosity);
        if (mobile < 100)
            return 0;
        const unsigned count = std::clamp(unsigned(std::ceil(mobile / 3900)), 2u, Limits::lobes);
        Random rng{ mix(parent.seed ^ 0x916a3cbu) };
        const float phase = rng.unit() * circle;
        const float speed = std::min(approach, 7 * meter) * (1 - .6f * m.viscosity);
        const Vec side = perpendicular(c.normal), up = c.normal ^ side;
        for (unsigned i = 0; i < count; ++i)
        {
            const float amount = i + 1 == count ? mobile : mobile * rng.between(.65f, 1.35f) / (count - i);
            const Portion part(remaining, amount);
            const float angle = phase + (i + rng.between(-.26f, .26f)) * (circle / count);
            const Vec outward = radial(side, up, angle);
            const float size = radius(part.taken);
            const float slide = rng.between(.65f, .87f);
            const float spread = speed * rng.between(.40f, .62f);
            // Contact happens at the tip. Account for some of the head
            // still above it without teleporting the new portions through
            // nearby geometry. Bound this term by the impact speed.
            const float gravity = Constants::GravityUnits * m.gravity;
            const float head = std::max(0.f, parent.size - size);
            const float pressure = std::min(.12f * speed * speed, .33f * gravity * head);
            const float launch = speed * rng.between(.18f, .25f);
            const float lift = std::sqrt(launch * launch + pressure);
            const Vec velocity = tangent * slide + outward * spread + c.normal * lift;
            if (!launchLobe(c, parent, i, part.taken, velocity, sheet))
                return i;
            remaining = part.remaining;
            mobile -= part.taken;
        }
        return count;
    }

    void Simulation::impact(const Contact& contact, const Drop& parent, const Overhang* edge, const Scene* scene)
    {
        const auto& m = *parent.material;
        // Generate the splash in the frame of the struck surface. Keep the
        // recorded incident speed in world space for consumers of contacts().
        Contact c = contact;
        c.velocity -= c.surfaceVelocity;
        const bool air = c.surface == Surface::None;
        const bool water = c.surface == Surface::Water;
        // A returning fleck joins the water. In particular it cannot start
        // another fan or turn a submerged launch into a surface splash.
        if (water && (!c.waterEntry || (parent.generation && !parent.largeDrip())))
        {
            mCounters.disperse(c.volume, Loss::Immersed);
            return;
        }
        const bool moving = c.impulseMass > 0 || c.surfaceVelocity.length2() > 0;
        const float energy = moving && c.normal * c.velocity >= 0 ? 0.f : intensity(c, m);
        if (c.impulseMass > 0)
        {
            const Vec change = c.impulse / c.impulseMass;
            c.surfaceVelocity += change;
            c.velocity -= change;
        }
        const float density = detail(c.point, parent.size);
        const float approach = std::max(0.f, -(c.normal * c.velocity));
        const Vec tangent = c.velocity + c.normal * approach;
        // Never stack sheets from a continuous jet. A prop must confirm
        // a stationary support in advance() before the first rendered frame.
        const bool fixed = c.surface == Surface::Terrain || c.surface == Surface::Static;
        const Id support = !c.transient && c.surface == Surface::Prop ? c.receiver : 0;
        const bool mobileCap = c.transient && parent.id && options.deformation && c.volume > c.passing;
        bool landing = false, shedLip = false;
        Crown::Lobe* deflected = nullptr;
        if (parent.largeDrip() && (parent.generation == Limits::generations || parent.displacedCount))
            for (auto& front : mCrowns)
                for (auto& lobe : std::span(front.lobes).first(front.lobeCount))
                    if (lobe.drop == parent.id)
                    {
                        lobe.landing = c.point;
                        lobe.impactAge = float(c.time - front.birth);
                        if (c.transient && front.carrierVelocity)
                            deflected = &lobe;
                        shedLip = !c.transient && front.overflow && lobe.impactAge < .93f * front.life;
                        landing = (fixed || support) && lobe.impactAge < (front.overflow ? .35f : 1.f) * front.life;
                    }
        Crown* sheet = nullptr;
        if (!landing && options.surface && (fixed || support || mobileCap || water)
            && (parent.kind == Kind::Blob || parent.largeDrip()) && c.volume >= 15 && approach > .6f * meter
            && density > .1f)
        {
            if (mCrowns.size() < Limits::crowns)
            {
                mCrowns.push_back({ c.point, c.normal, tangent * .32f, parent.size,
                    std::min(approach, 16.f * meter) * (.07f + .25f * energy), .083f + .062f * m.viscosity, parent.seed,
                    c.time, parent.material, parent.layer, support });
                if (parent.id && options.deformation && !shedLip)
                {
                    // A point burst has no incoming volume to flatten.
                    auto& crown = mCrowns.back();
                    crown.axis = parent.axis;
                    crown.stretch = parent.stretch;
                    crown.incomingAge = parent.age;
                    crown.collapse
                        = std::clamp(.015f + 2 * parent.size / approach, .030f, .063f) * (1 + .58f * m.viscosity);
                    const bool deep = parent.kind == Kind::Blob && c.volume > filmCapacity(m);
                    if ((!mobileCap || deep) && !edge && parent.kind == Kind::Blob)
                    {
                        // The centre of a stretched body can be many
                        // centimetres away from point + normal * radius.
                        // Solve v*t + g*t²/2 = height for its trailing edge.
                        const Vec offset = parent.position - osg::Vec3d(c.point);
                        const float height = 2 * (offset * c.normal);
                        if (height > .1f * parent.size)
                        {
                            const float g = Constants::GravityUnits * m.gravity * std::max(0.f, c.normal.z());
                            const float endSpeed = std::sqrt(approach * approach + 2 * g * height);
                            const float travel = 2 * height / (approach + endSpeed);
                            crown.collapse = std::max(crown.collapse, std::min(travel, .5f));
                            crown.landing
                                = Crown::Landing{ offset, std::min(1.25f, approach * crown.collapse / height) };
                        }
                    }
                    crown.life = std::max(crown.life, 1.8f * crown.collapse + .02f);
                    if (mobileCap)
                    {
                        // Only extrapolate the contact point for the brief
                        // compression. The rest of the splash is ballistic.
                        crown.carrierVelocity = c.surfaceVelocity;
                        crown.life = crown.collapse = std::min(crown.collapse, deep ? .22f : .05f);
                    }
                    if (edge)
                        crown.separation = Crown::Separation{ parent.id, Vec(parent.position) - edge->exit, edge->lip,
                            radius(c.volume + c.passing) };
                }
                if (water)
                {
                    auto& crown = mCrowns.back();
                    crown.water = true;
                    crown.speed *= .43f;
                    crown.life = std::max(crown.life, .105f + .065f * energy + std::min(.06f, parent.size / meter));
                }
                sheet = &mCrowns.back();
                mCounters.peakCrowns = std::max(mCounters.peakCrowns, unsigned(mCrowns.size()));
            }
            else
                ++mCounters.crownLimit;
        }

        // Approximately 55/30/15 at a strong, normal impact with the reference
        // material. An unavailable child stays in the local deposit.
        float remaining = c.volume;
        const auto limitBefore = mCounters.dropLimit;
        const bool canSplit = options.secondary && !parent.terminalSpray && parent.generation < Limits::generations;
        if (shedLip && energy > .006f && options.secondary)
            spray(c, parent, energy, density / Limits::lobes, 0, 0);
        // A stream already consists of closely spaced parcels. Releasing
        // a second stream from each hit would multiply the work every frame.
        const bool runoff = c.transient && parent.kind != Kind::Stream && canSplit && c.volume >= 5;
        if (canSplit && !(runoff && parent.generation) && energy > .006f && c.volume > .12f)
        {
            const float share = air ? 1.f : water ? energy * .18f : energy * (1.f - .5f * m.adhesion) * .67f;
            unsigned bulk = 0;
            if (scene && (c.surface == Surface::Static || support) && c.volume > filmCapacity(m))
                bulk = spillOver(*scene, c, parent, remaining, sheet);
            if (sheet && bulk)
            {
                sheet->overflow = true;
                // Keep the falling lip together for roughly one metre of
                // free fall. The resolved parts can outlive it at a cliff.
                const float fall = std::sqrt(2 * meter / (Constants::GravityUnits * m.gravity));
                sheet->life = std::max(sheet->life, std::min(.95f, .31f + fall));
            }
            if (!bulk && fixed && !edge)
                bulk = spreadBulk(c, parent, approach, tangent, remaining, sheet);
            const bool strand = parent.generation && parent.largeDrip();
            const unsigned budget = strand ? strandChildren : Limits::children - (runoff ? 2 * maxStrands : 0);
            const unsigned limit = budget - bulk;
            const float min = milliliters(m.minRadius), max = milliliters(m.maxRadius);
            // Mist accompanies fine spray. It cannot consume litres when
            // the maximum number and size of fine drops have been reached.
            const float sprayVolume = std::min(remaining * share, limit * max * 1.5f);
            const Portion mist(remaining, sprayVolume * .33f);
            float available = sprayVolume - mist.taken;
            remaining = mist.remaining;
            mCounters.disperse(mist.taken, Loss::Mist);
            // On a short fall, the fast thin rim sends a few finer drops
            // clear of the incoming body. Subdivide the same mass, leaving
            // jets, secondary landings and high-speed throws unchanged.
            const float rim = parent.kind == Kind::Blob && (fixed || support)
                ? (1 - m.viscosity) * m.splash * std::clamp((c.volume - 15) / 100, 0.f, 1.f)
                    * std::clamp((4.8f - approach / meter) / 2.45f, 0.f, 1.f)
                : 0.f;
            // Jet packets touch a continuous surface at a very high rate.
            // Keep their spray local rather than multiplying whole jets.
            const float coverage = strand ? density / maxStrands
                : water                   ? density * (parent.kind == Kind::Stream ? .18f : .65f)
                                          : density;
            const float jet = (bulk || water) && parent.kind == Kind::Blob
                ? (1 - m.viscosity) * std::clamp((parent.size / meter - .14f) / .32f, 0.f, 1.f)
                : 0.f;
            // Part of the fine spray tears off the travelling lip. Keep
            // that share in the original fan when the sheet is disabled.
            if (sheet && sheet->overflow)
                sheet->rimSpray = .16f * energy * coverage;
            const float delayed = sheet ? sheet->rimSpray : 0;
            spray(c, parent, energy, coverage * (delayed > 0 ? 1.f : 1 + .16f * bulk), rim, jet);
            // The number of resolved splashes must not grow with the number
            // of sub-portions used to draw a thin jet. For small amounts use
            // a near-linear response, retaining any unresolved mass locally.
            const float sizeFactor = std::min(1.f, std::sqrt(c.volume / 52.f));
            const unsigned target = std::clamp(
                int(std::lround(38 * coverage * energy * std::sqrt(c.volume / 250.f) * sizeFactor * (1 + 1.6f * rim))),
                0, int(limit));
            Random rng{ mix(parent.seed ^ 0x9ca5e3u) };
            const Vec side = perpendicular(c.normal), up = c.normal ^ side;
            for (unsigned i = 0; i < target && available >= min; ++i)
            {
                const float angle = (i + rng.unit()) * (circle / target);
                Emission part;
                const Portion drop(remaining,
                    std::clamp(available / (target - i) * rng.between(.34f, 1.66f), min, std::min(max, available)));
                if (!drop.taken)
                    break;
                part.volume = drop.taken;
                part.position = c.point + c.normal * std::min(.2f, radius(part.volume) * .32f);
                part.velocity = splashVelocity(c, side, up, angle, rng, rim, jet) + c.surfaceVelocity;
                part.material = parent.material;
                part.layer = parent.layer;
                part.seed = mix(parent.seed + i + 37);
                part.dryTime = parent.effectiveDryTime();
                // When a moving receiver sheds strands, they own the
                // next splash. Its accompanying flecks end on contact.
                auto* d = add(part, c.emission, Kind::Free, parent.generation + 1);
                if (!d)
                    break;
                d->terminalSpray = runoff;
                depart(*d, parent.age, c);
                d->stretch = 1.f + .67f * m.deformation;
                remaining = drop.remaining;
                available -= part.volume;
            }
        }
        if (water)
        {
            // The unresolved volume mixes with the receiving body, even
            // when the spray budget is full. It never owns a wet decal.
            mCounters.disperse(remaining, Loss::Immersed);
            return;
        }
        const bool coated = scene && c.transient && !parent.generation
            && (parent.kind == Kind::Blob || parent.kind == Kind::Stream) && coat(*scene, c, parent, remaining);
        if (runoff && remaining >= 1)
        {
            const auto prior = mDrops.size();
            shed(c, parent, density, remaining, coated);
            if (deflected && mDrops.size() == prior + 1)
            {
                // A glance replaces one strand. Its visual trail must
                // follow the successor rather than restart as a sphere.
                deflected->drop = mDrops.back().id;
                deflected->impactAge = -1;
            }
            else if (sheet && mobileCap && !parent.generation && c.volume > filmCapacity(m))
            {
                // This is a view of the existing portions. No changes to
                // their volumes, trajectories or impact generations.
                for (const auto& d : std::span(mDrops).subspan(prior))
                    if (d.largeDrip())
                        sheet->lobes[sheet->lobeCount++] = { d.id, c.point };
                if (sheet->lobeCount)
                {
                    sheet->overflow = true;
                    sheet->rimSpray = .09f * density * energy;
                    sheet->life = std::clamp(.36f + parent.size / meter, .48f, 1.f);
                }
            }
        }
        // A series of drops from a lip feeds a new pool like a slow stream,
        // even when an individual parcel would only make a tiny spray mark.
        const bool feed = parent.kind == Kind::Stream || parent.kind == Kind::Drip;
        const bool small = parent.kind == Kind::Free || (!feed && remaining < 3.f);
        // A prop must be trackable before it can own a patch. Do not retain
        // a per-frame transform dependency for individual flecks of spray.
        if (remaining > 0 && (fixed || (!small && support)))
        {
            if (mDeposits.size() < Limits::deposits)
            {
                Contact deposit = c;
                deposit.volume = remaining;
                mDeposits.push_back(
                    { deposit, parent.material, parent.layer, parent.seed, small, parent.effectiveDryTime() });
                mCounters.deposited += remaining;
                return;
            }
            ++mCounters.depositLimit;
            mCounters.disperse(remaining, Loss::Budget);
            return;
        }
        if (remaining > 0)
            mCounters.disperse(remaining, mCounters.dropLimit > limitBefore ? Loss::Budget : Loss::Residue);
    }
}
