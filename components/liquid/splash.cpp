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
        Vec splashVelocity(const Contact& c, const Vec& side, const Vec& up, float angle, Random& rng, float rim)
        {
            if (c.surface == Surface::None)
                return c.velocity * .37f
                    + direction({ 0, 0, 1 }, { 1, 0, 0 }, { 0, 1, 0 }, angle, rng.between(-1, 1))
                    * (rng.between(.16f, .53f) * c.velocity.length());
            const float approach = std::max(0.f, -c.normal * c.velocity);
            const Vec tangent = c.velocity + c.normal * approach;
            const float speed = std::min(approach, 16 * meter);
            const Vec outward = radial(side, up, angle);
            return tangent * rng.between(.27f, .64f) + outward * (speed * rng.between(.13f, .46f) * (1 + .65f * rim))
                + c.normal * (speed * rng.between(.045f + .055f * rim, .28f + .395f * rim));
        }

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
            part.volume
                = std::min(remaining, remaining / (count - i) * (i + 1 == count ? 1.f : rng.between(.65f, 1.35f)));
            const float angle = (i + rng.unit()) * (circle / count);
            part.velocity = direction(n, side, up, angle, rng.between(cosLimit, 1.f))
                * (e.velocity.length() * rng.between(.75f, 1.05f));
            if (!add(part, id, Kind::Free, 0))
                break;
            remaining -= part.volume;
        }
        mCounters.dispersed += remaining;
    }

    void Simulation::spray(const Contact& c, const Drop& parent, float energy, float density, float rim)
    {
        const auto& m = *parent.material;
        const float scale = std::min(1.35f, std::sqrt(c.volume / 250.f)) * energy * density;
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
                const Vec velocity = splashVelocity(c, side, up, angle, rng, fog ? 0.f : rim) * (fog ? .35f : 1.27f);
                const float size = meter * (fog ? rng.between(.017f, .052f) : rng.between(.0016f, .0047f));
                float life = fog ? rng.between(.08f, .23f) : rng.between(.08f, .34f);
                const float normalGravity = Constants::GravityUnits * m.gravity * c.normal.z();
                if (normalGravity > 0 && c.surface != Surface::None)
                    life = std::min(
                        life, 2.f * std::max(0.f, velocity * c.normal) / (normalGravity * (1.f + m.drag * life)));
                if (life > .012f)
                    pool.push_back(
                        { c.point + c.normal * size, velocity, size, life, c.time, parent.material, parent.layer });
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
        // Start on the last swept sphere with its incident shape, phase
        // and highlight intact. As the foot spreads the remaining volume
        // sinks into the growing film, flattening along the contact normal.
        const float press = 1 - free * free;
        const float scale = 1 - .5f * t * t;
        const float height = std::lerp(stretch, .10f, press);
        const Vec down = normal * (axis * normal < 0 ? -1.f : 1.f);
        Vec direction = axis + (down - axis) * std::min(1.f, press * 2.5f);
        direction.normalize();
        const float centre = size * free * free;
        Vec slide = drift * (age * (1 - .5f * t));
        slide *= std::min(1.f, .75f * size / std::max(.001f, slide.length()));
        const Vec position = point + normal * centre + slide;
        Drop body{ 0, 0, position, drift, 0, size * scale, material, seed, Kind::Blob, layer, false };
        body.age = incomingAge + age;
        body.axis = direction;
        body.stretch = height;
        const float fade = std::min(1.f, 1.65f * free);
        return ImpactCap{ body, fade * fade * (3 - 2 * fade) };
    }

    void Simulation::impact(const Contact& c, const Drop& parent)
    {
        const auto& m = *parent.material;
        const bool air = c.surface == Surface::None;
        const float energy = intensity(c, m);
        const float density = detail(c.point, parent.size);
        const float approach = std::max(0.f, -(c.normal * c.velocity));
        const Vec tangent = c.velocity + c.normal * approach;
        // Never stack sheets from a continuous jet. A prop must confirm
        // a stationary support in advance() before the first rendered frame.
        const bool fixed = c.surface == Surface::Terrain || c.surface == Surface::Static;
        const Id support = c.surface == Surface::Prop ? c.receiver : 0;
        if (options.surface && (fixed || support) && parent.kind == Kind::Blob && c.volume >= 15
            && approach > .6f * meter && density > .1f)
        {
            if (mCrowns.size() < Limits::crowns)
            {
                mCrowns.push_back({ c.point, c.normal, tangent * .32f, parent.size,
                    std::min(approach, 16.f * meter) * (.07f + .25f * energy), .083f + .062f * m.viscosity, parent.seed,
                    c.time, parent.material, parent.layer, support });
                if (parent.id && options.deformation)
                {
                    // A point burst has no incoming volume to flatten.
                    auto& crown = mCrowns.back();
                    crown.axis = parent.axis;
                    crown.stretch = parent.stretch;
                    crown.incomingAge = parent.age;
                    crown.collapse
                        = std::clamp(.015f + 2 * parent.size / approach, .030f, .063f) * (1 + .58f * m.viscosity);
                    crown.life = std::max(crown.life, 1.8f * crown.collapse + .02f);
                }
                mCounters.peakCrowns = std::max(mCounters.peakCrowns, unsigned(mCrowns.size()));
            }
            else
                ++mCounters.crownLimit;
        }

        // Approximately 55/30/15 at a strong, normal impact with the reference
        // material. An unavailable child stays in the local deposit.
        float remaining = c.volume;
        if (options.secondary && parent.generation < Limits::generations && energy > .006f && c.volume > .12f)
        {
            const float share = air ? 1.f : energy * (1.f - .5f * m.adhesion) * .67f;
            const float mist = c.volume * share * .33f;
            float available = c.volume * share - mist;
            remaining -= mist;
            mCounters.dispersed += mist;
            // On a short fall, the fast thin rim sends a few finer drops
            // clear of the incoming body. Subdivide the same mass, leaving
            // jets, secondary landings and high-speed throws unchanged.
            const float rim = parent.kind == Kind::Blob && (fixed || support)
                ? (1 - m.viscosity) * m.splash * std::clamp((c.volume - 15) / 100, 0.f, 1.f)
                    * std::clamp((4.8f - approach / meter) / 2.45f, 0.f, 1.f)
                : 0.f;
            spray(c, parent, energy, density, rim);
            const float min = milliliters(m.minRadius), max = milliliters(m.maxRadius);
            // The number of resolved splashes must not grow with the number
            // of sub-portions used to draw a thin jet. For small amounts use
            // a near-linear response, retaining any unresolved mass locally.
            const float sizeFactor = std::min(1.f, std::sqrt(c.volume / 52.f));
            const unsigned target = std::clamp(
                int(std::lround(38 * density * energy * std::sqrt(c.volume / 250.f) * sizeFactor * (1 + 1.6f * rim))),
                0, int(Limits::children));
            Random rng{ mix(parent.seed ^ 0x9ca5e3u) };
            const Vec side = perpendicular(c.normal), up = c.normal ^ side;
            for (unsigned i = 0; i < target && available >= min; ++i)
            {
                const float angle = (i + rng.unit()) * (circle / target);
                Emission part;
                part.volume
                    = std::clamp(available / (target - i) * rng.between(.34f, 1.66f), min, std::min(max, available));
                part.position = c.point + c.normal * std::min(.2f, radius(part.volume) * .32f);
                part.velocity = splashVelocity(c, side, up, angle, rng, rim);
                part.material = parent.material;
                part.layer = parent.layer;
                part.seed = mix(parent.seed + i + 37);
                auto* d = add(part, c.emission, Kind::Free, parent.generation + 1);
                if (!d)
                    break;
                d->age = parent.age;
                d->stretch = 1.f + .67f * m.deformation;
                remaining -= part.volume;
                available -= part.volume;
            }
        }
        // A series of drops from a lip feeds a new pool like a slow stream,
        // even when an individual parcel would only make a tiny spray mark.
        const bool feed = parent.kind == Kind::Stream || parent.kind == Kind::Drip;
        const bool small = parent.kind == Kind::Free || (!feed && remaining < 3.f);
        // A prop must be trackable before it can own a patch. Do not retain
        // a per-frame transform dependency for individual flecks of spray.
        if (remaining > 0 && (fixed || (!small && c.surface == Surface::Prop && c.receiver)))
        {
            if (mDeposits.size() < Limits::deposits)
            {
                Contact deposit = c;
                deposit.volume = remaining;
                mDeposits.push_back({ deposit, parent.material, parent.layer, parent.seed, small });
                mCounters.deposited += remaining;
                return;
            }
            ++mCounters.depositLimit;
        }
        mCounters.dispersed += remaining;
    }
}
