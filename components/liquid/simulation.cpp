#include "simulation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>

#include <components/misc/constants.hpp>

namespace Liquid
{
    namespace
    {
        using Clock = std::chrono::steady_clock;

        bool finite(const Vec& v)
        {
            return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
        }

        // Integrate dv/dt = g - kv. Keep the centre in double precision even in distant cells.
        void integrate(Drop& d, double dt)
        {
            const double k = d.material->drag;
            const double x = k * dt;
            const double a = x < 1e-5 ? dt * (1 - .5 * x) : -std::expm1(-x) / k;
            const double b = x < 1e-5 ? dt * dt * (.5 - x / 6) : (dt - a) / k;
            const osg::Vec3d g(0, 0, -Constants::GravityUnits * d.material->gravity);
            d.position += d.velocity * a + g * b;
            d.velocity += (g - d.velocity * k) * a;
        }
    }

    float radius(float volume)
    {
        return std::cbrt(volume * (3e-6f / (4 * std::numbers::pi_v<float>))) * Constants::UnitsPerMeter;
    }

    Simulation::Simulation()
    {
        mDrops.reserve(Limits::drops);
        mContacts.reserve(Limits::drops);
    }

    void Simulation::clear()
    {
        mTime = 0;
        mCounters = {};
        mDrops.clear();
        mContacts.clear();
    }

    void Simulation::beginFrame()
    {
        mContacts.clear();
        mCounters.spheres = mCounters.rays = 0;
        mCounters.queryMs = 0;
    }

    Hit Simulation::cast(const Scene& scene, const Vec& from, const Vec& to, float size, bool ignorePlayer)
    {
        unsigned& count = size > 0 ? mCounters.spheres : mCounters.rays;
        if (count >= (size > 0 ? Limits::spheres : Limits::rays))
        {
            ++(size > 0 ? mCounters.sphereLimit : mCounters.rayLimit);
            return { Surface::Invalid, {}, {} };
        }
        ++count;
        const auto start = Clock::now();
        Hit h = scene.cast(from, to, size, ignorePlayer);
        mCounters.queryMs += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        if (h.surface != Surface::None)
        {
            if (!finite(h.point) || !finite(h.normal) || h.normal.normalize() < 1e-5f)
                return { Surface::Invalid, {}, {} };
            if (h.normal * (to - from) > 0)
                h.normal = -h.normal;
        }
        return h;
    }

    Id Simulation::emit(const Emission& request)
    {
        if (!request.material || !request.material->valid() || !finite(request.position) || !finite(request.velocity)
            || !(request.volume > 0 && request.volume <= 10000))
            return 0;
        if (mDrops.size() == Limits::drops)
        {
            mCounters.rejected += request.volume;
            ++mCounters.dropLimit;
            return 0;
        }
        const Id id = mNextId++;
        mDrops.push_back({ id, request.position, request.velocity, request.volume, radius(request.volume),
            request.material, request.seed, request.ignorePlayer });
        mCounters.emitted += request.volume;
        mCounters.peakDrops = std::max(mCounters.peakDrops, static_cast<unsigned>(mDrops.size()));
        return id;
    }

    bool Simulation::move(const Scene& scene, Drop& d, float dt)
    {
        // Bound chord error for long frames. Every chord is swept, including the last one.
        const float span = std::min(dt, d.material->lifetime - d.age);
        const unsigned steps = std::clamp(std::ceil(span * 30.f), 1.f, float(Limits::segments));
        const float step = span / steps;
        for (unsigned i = 0; i < steps; ++i)
        {
            const Vec from(d.position);
            const Vec velocity(d.velocity);
            integrate(d, step);
            const Vec to(d.position);
            const auto h = cast(scene, from, to, d.size, d.ignorePlayer && d.age < .15f);
            if (h.surface != Surface::None)
            {
                ++mCounters.hits[static_cast<unsigned>(h.surface)];
                if (h.surface != Surface::Invalid)
                {
                    // A sphere cast reports the point on the receiver, not the centre.
                    const Vec delta = to - from;
                    const float f = std::clamp(
                        ((h.point + h.normal * d.size - from) * delta) / std::max(1e-10f, delta.length2()), 0.f, 1.f);
                    mContacts.push_back({ h, d.emission, velocity + (Vec(d.velocity) - velocity) * f, d.volume,
                        mTime + (i + f) * step });
                }
                return false;
            }
            d.age += step;
            if (!scene.active(to))
                return false;
        }
        return d.age < d.material->lifetime;
    }

    void Simulation::advance(const Scene& scene, float dt)
    {
        if (!(dt > 0) || !std::isfinite(dt))
            return;
        std::erase_if(mDrops, [&](Drop& d) {
            if (move(scene, d, dt))
                return false;
            mCounters.dispersed += d.volume;
            return true;
        });
        mTime += dt;
    }
}
