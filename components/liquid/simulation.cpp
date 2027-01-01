#include "simulation.hpp"
#include "splash.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <numeric>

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

    float BlobForm::stretch() const
    {
        // Perpendicular axes scale by 1 / sqrt(stretch) to conserve volume.
        return std::cbrt(aspect * aspect);
    }

    Spheroid Drop::spheroid() const
    {
        if (std::abs(stretch - 1.f) * size <= .001f * Constants::UnitsPerMeter)
            return {};
        return { axis, stretch, 1.f / std::sqrt(stretch) };
    }

    std::uint32_t mix(std::uint32_t seed)
    {
        seed ^= seed >> 16;
        seed *= 0x7feb352du;
        seed ^= seed >> 15;
        seed *= 0x846ca68bu;
        return seed ^ (seed >> 16);
    }

    Vec perpendicular(const Vec& unit)
    {
        Vec v = unit ^ (std::abs(unit.z()) < .9f ? Vec(0, 0, 1) : Vec(0, 1, 0));
        v.normalize();
        return v;
    }

    Simulation::Simulation()
    {
        mSources.reserve(Limits::sources);
        // A terminal impact can trade its own slot for one returning
        // portion. Keep the retiring parents stable until compaction.
        mDrops.reserve(Limits::drops + Limits::primaryReserve);
        mBeads.reserve(Limits::beads);
        mReleases.reserve(Limits::beads);
        mLinks.reserve(Limits::links);
        mCrowns.reserve(Limits::crowns);
        mFine.reserve(Limits::fine);
        mMist.reserve(Limits::mist);
        mContacts.reserve(Limits::drops + Limits::bursts + Limits::spheres);
        mDeposits.reserve(Limits::deposits);
        mPatches.reserve(Limits::patches);
        mCoatings.reserve(Limits::films);
        mSupportMotions.reserve(Limits::patches);
        mMarks.reserve(Limits::marks);
        mWettings.reserve(Limits::changes);
    }

    void Simulation::measure(BufferUsage& bytes) const
    {
        bytes.add(true, mSources, mDrops, mBeads, mLinks, mCrowns, mFine, mMist, mPatches, mMarks, mCoatings);
        for (const auto& film : mCoatings)
            film.binding->measure(bytes);
        bytes.add(!empty(), mTraces);
        bytes.add(false, mDeposits, mContacts, mWettings, mReleases, mSupportMotions);
    }

    void Simulation::clear()
    {
        mTime = 0;
        mResume = 0;
        mSweepEnd = Limits::spheres;
        mDetail = 1;
        mCounters = {};
        mSources.clear();
        mDrops.clear();
        mBeads.clear();
        mReleases.clear();
        mLinks.clear();
        mCrowns.clear();
        mFine.clear();
        mMist.clear();
        mContacts.clear();
        mDeposits.clear();
        mPatches.clear();
        mCoatings.clear();
        mSupportMotions.clear();
        mMarks.clear();
        mWettings.clear();
        ++mRetired;
        mNextDry = 0;
        mTraces.clear();
    }

    bool Simulation::empty() const
    {
        return mSources.empty() && mDrops.empty() && mCrowns.empty() && mFine.empty() && mMist.empty()
            && mDeposits.empty() && mPatches.empty() && mMarks.empty() && mCoatings.empty();
    }

    double Simulation::flying() const
    {
        double volume = 0;
        for (const auto& d : mDrops)
            volume += d.volume;
        return volume;
    }

    Inventory Simulation::inventory() const
    {
        // Only requested by diagnostics. Count actual owners rather than
        // rebuilding the result from event totals or projected geometry.
        Inventory result;
        result.airborne = flying();
        for (const auto& p : mPatches)
            result.pools += p.volume;
        for (const auto& p : mMarks)
            result.marks += p.volume;
        for (const auto& d : mDeposits)
            result.pending += d.contact.volume;
        for (const auto& d : mBeads)
            result.attached += d.volume;
        for (const auto& film : mCoatings)
            result.skins += film.volume;
        return result;
    }

    const Drop* Simulation::find(Id id) const
    {
        // IDs are monotonic and compaction is stable. A recycled slot cannot revive an old link.
        const auto it = std::ranges::lower_bound(mDrops, id, {}, &Drop::id);
        return it != mDrops.end() && it->id == id ? &*it : nullptr;
    }

    void Simulation::beginFrame(const Vec& eye, double recentCostMs)
    {
        mEye = eye;
        if (options.debug == Debug::Contacts)
        {
            if (mTraces.capacity() < Limits::traces)
                mTraces.reserve(Limits::traces);
            std::erase_if(mTraces, [this](const Trace& t) { return mTime - t.time >= .55; });
        }
        else
            mTraces.clear();
        mContacts.clear();
        mWettings.clear();
        mSupportMotions.clear();
        mReleases.clear();
        mCounters.spheres = mCounters.rays = mCounters.support = 0;
        mCounters.bindings = 0;
        mCounters.queryMs = 0;
        if (options.quality == Quality::Auto)
        {
            if (recentCostMs > .55 || mDrops.size() > Limits::drops * 3 / 4)
                mDetail = std::max(.28f, mDetail - .08f);
            else if (recentCostMs < .35 && mDrops.size() < Limits::drops / 2)
                mDetail = std::min(1.f, mDetail + .015f);
        }
    }

    float Simulation::detail(const Vec& position, float size) const
    {
        // Select detail at birth. Existing particles keep their paths when the eye turns.
        if (options.quality == Quality::High)
            return 1;
        if (options.quality == Quality::Medium)
            return .68f;
        if (options.quality == Quality::Low)
            return .32f;
        const float distance = (position - mEye).length();
        const float coverage = (Constants::UnitsPerMeter * 2.f + size * 135.f) / std::max(1.f, distance);
        const float pressure = float(mDrops.size()) / Limits::drops;
        return mDetail * std::clamp(coverage, .15f, 1.f) * std::clamp((1.f - pressure) * 2, .1f, 1.f);
    }

    bool QueryBudget::claim(float size)
    {
        unsigned& count = size > 0 ? spheres : rays;
        if (count >= (size > 0 ? Limits::spheres : Limits::rays))
        {
            ++(size > 0 ? sphereLimit : rayLimit);
            return false;
        }
        ++count;
        return true;
    }

    Hit Simulation::cast(const Scene& scene, const Vec& from, const Vec& to, float size, bool ignorePlayer)
    {
        return query(scene, from, to, size, ignorePlayer, {});
    }

    Hit Simulation::pick(const Scene& scene, const Vec& from, const Vec& to)
    {
        // The ordinary aim ray clips the local item search to the visible
        // stretch of the ray. Every pass spends the shared query budget.
        const Hit stop = cast(scene, from, to, 0, true);
        if (stop.surface == Surface::Invalid || stop.surface == Surface::Budget)
            return stop;
        Vec direction = to - from;
        direction.normalize();
        const Vec end = stop.surface == Surface::None ? to : stop.point + direction * .1f;
        Sweep pick;
        pick.pickItems = true;
        const auto hit = query(scene, from, end, 0, true, pick);
        // The first pass may have stopped on the outside of an item's
        // physics proxy. Once its mesh replaces that proxy, the visible
        // face (or the wall through a gap) can be beyond the short ray.
        // Recast from the eye so every intervening blocker is still tested.
        if (hit.surface == Surface::None && stop.surface == Surface::Prop && (to - end) * direction > 0)
            return query(scene, from, to, 0, true, pick);
        return hit;
    }

    SweepHit Simulation::query(
        const Scene& scene, const Vec& from, const Vec& to, float size, bool ignorePlayer, const Sweep& sweep)
    {
        if (!mCounters.claim(size))
            return { { Surface::Budget, {}, {} } };
        const auto start = Clock::now();
        auto h = sweep.dt > 0 || sweep.pickItems || !sweep.ignored.empty() || !sweep.shape.round()
            ? scene.sweep(from, to, size, ignorePlayer, sweep)
            : SweepHit{ scene.cast(from, to, size, ignorePlayer) };
        mCounters.queryMs += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        if (h.surface != Surface::None && h.surface != Surface::Budget)
        {
            if (h.surface >= Surface::Invalid || !finite(h.point) || !finite(h.normal) || h.normal.normalize() < 1e-5f
                || !finite(h.surfaceVelocity) || !std::isfinite(h.impulseMass) || !std::isfinite(h.fraction)
                || h.fraction > 1 || h.fraction < -1)
                return { { Surface::Invalid, {}, {} } };
            if (!sweep.push || !h.receiver || h.surface != Surface::Prop || h.impulseMass <= 0)
                h.impulseMass = 0;
            // A temporal sweep gives an oriented normal at the instant
            // of impact. Do not turn a departing receiver into an impact.
            if (h.fraction < 0 && h.normal * (to - from) > 0)
                h.normal = -h.normal;
        }
        return h;
    }

    namespace
    {
        float targetStretch(const Drop& d, float speed)
        {
            const auto& m = *d.material;
            return 1.f
                + m.deformation * std::min(2.5f, speed * .125f) * (1.45f - m.tension)
                * (d.kind == Kind::Free ? 1.35f : 1.f);
        }

        bool valid(const Emission& e)
        {
            if (e.form
                && !(e.shape == Shape::Blob && e.form->aspect >= BlobForm::minAspect
                    && e.form->aspect <= BlobForm::maxAspect && e.form->axis.length2() > 1e-10f
                    && std::isfinite(e.form->axis.length2())))
                return false;
            if (!std::isfinite(e.dryTime) || e.dryTime < 0 || (e.dryTime > 0 && (e.dryTime < Material::minDryTime || e.dryTime > Material::maxDryTime))
                || !std::isfinite(e.evaporationRate) || e.evaporationRate < Material::minEvaporationRate
                || e.evaporationRate > Material::maxEvaporationRate)
                return false;
            return e.material && e.material->valid() && finite(e.position) && finite(e.velocity) && e.volume >= .1f
                && e.volume <= Emission::maxVolume(e.shape) && e.angle >= 0 && e.angle <= 180
                && e.velocity.length2() < std::pow(100.f * Constants::UnitsPerMeter, 2);
        }

        struct Spring
        {
            float damping, omega;
            explicit Spring(const Material& m)
                : damping(9.f + 12.f * m.tension + 4.f * m.viscosity)
                , omega(24.f + 17.f * m.tension)
            {
            }

            // First zero crossing for a release with zero initial strain rate.
            float roundTime() const { return (.5f * std::numbers::pi_v<float> + std::atan(damping / omega)) / omega; }

            // Exact response to a constant target over this step.
            void step(Drop& d, float target, float dt) const
            {
                const float phase = omega * dt;
                const float a = d.stretch - target, b = (d.stretchRate + damping * a) / omega;
                const float decay = std::exp(-damping * dt);
                const float offset = decay * (a * std::cos(phase) + b * std::sin(phase));
                d.stretchRate = decay * omega * (b * std::cos(phase) - a * std::sin(phase)) - damping * offset;
                d.stretch = std::clamp(target + offset, .5f, 4.2f);
            }
        };

        void deform(Drop& d, float dt)
        {
            const Spring spring(*d.material);
            Vec direction(d.velocity);
            const float speed = direction.normalize() / Constants::UnitsPerMeter;
            if (d.alignIn > 0)
            {
                // Keep the original axis until the first spherical instant.
                // Otherwise a sideways release snaps upright as gravity starts.
                const float held = std::min(dt, d.alignIn);
                spring.step(d, 1.f, held);
                d.alignIn -= held;
                if (d.alignIn > 0)
                    return;
                dt -= held;
                d.stretch = 1;
                if (speed > .03f)
                {
                    // Project the volume-preserving strain rate (v, -v/2, -v/2)
                    // onto the new axis, including its sign for a transverse release.
                    const float cosine = direction * d.axis;
                    d.stretchRate *= 1.5f * cosine * cosine - .5f;
                }
            }
            if (speed > .03f)
                d.axis = direction;
            const float target = targetStretch(d, speed);
            if (d.pullTime > 0)
            {
                // While the back of the lobe is still attached, the front
                // moves with the incident velocity. Release the extra strain
                // at the actual separation time, even at low frame rates.
                const float attached = std::min(dt, d.pullTime);
                spring.step(d, target + d.pull, attached);
                d.pullTime -= attached;
                dt -= attached;
            }
            spring.step(d, target, dt);
        }
    }

    float Emission::resolvedDryTime() const
    {
        const float base = dryTime > 0 ? dryTime : (material ? material->dryTime : Material().dryTime);
        const float speed = evaporationRate > 0 ? evaporationRate : 1.f;
        return std::clamp(base / speed, Material::minDryTime, Material::maxDryTime);
    }

    Drop* Simulation::add(const Emission& e, Id emission, Kind kind, unsigned generation, bool replacesParent)
    {
        const auto max = replacesParent ? Limits::drops + Limits::primaryReserve
            : kind == Kind::Blob        ? Limits::drops
                                        : Limits::drops - Limits::primaryReserve;
        if (mDrops.size() >= max)
        {
            ++mCounters.dropLimit;
            return nullptr;
        }
        auto& d = mDrops.emplace_back(Drop{ reserveId(), emission, e.position, e.velocity, e.volume, radius(e.volume),
            e.material, e.seed, kind, e.layer, e.ignorePlayer, generation });
        d.dryTime = e.resolvedDryTime();
        if (kind == Kind::Blob && e.form && options.deformation && e.material->deformation > 0)
        {
            d.axis = e.form->axis;
            d.axis.normalize();
            d.stretch = e.form->stretch();
            if (d.stretch != 1)
                d.alignIn = Spring(*e.material).roundTime();
        }
        else if (e.velocity.length2() > 1e-5f)
        {
            d.axis = e.velocity;
            const float speed = d.axis.normalize() / Constants::UnitsPerMeter;
            // A launched volume has already stretched during acceleration
            // at its source. A drop released from rest remains spherical.
            if (kind == Kind::Blob && options.deformation)
                d.stretch = std::min(3.f, targetStretch(d, speed));
        }
        if (replacesParent)
            ++mCounters.coalesced;
        else
            mCounters.peakDrops = std::max(mCounters.peakDrops, static_cast<unsigned>(mDrops.size()));
        return &d;
    }

    Id Simulation::emit(const Emission& e, const Scene* scene)
    {
        if (!valid(e) || e.shape == Shape::Stream || e.shape == Shape::Rain)
            return 0;
        const Id id = reserveId();
        if (e.shape == Shape::Burst)
        {
            Hit target = e.target;
            if (target.surface == Surface::None)
                target.point = e.position;
            else if (!finite(target.point) || !finite(target.normal) || target.normal.normalize() < 1e-5f
                || target.surface > Surface::Water)
                return 0;
            if (mContacts.size() >= Limits::bursts)
            {
                mCounters.rejected += e.volume;
                return 0;
            }
            Drop parent{ 0, id, e.position, e.velocity, e.volume, radius(e.volume), e.material, e.seed, Kind::Blob,
                e.layer, false };
            parent.dryTime = e.resolvedDryTime();
            Contact c{ target, id, e.velocity, e.volume, mTime, 0 };
            if (target.surface != Surface::None)
            {
                c.waterEntry = target.surface == Surface::Water;
                c.transient = target.surface == Surface::Actor || target.surface == Surface::Ragdoll
                    || target.surface == Surface::Door
                    || (target.surface == Surface::Prop && scene && !scene->supportPose(target));
                mContacts.push_back(c);
                ++mCounters.hits[static_cast<unsigned>(target.surface)];
            }
            impact(c, parent, nullptr, scene);
        }
        else if (e.shape == Shape::Cone)
            launchCone(e, id);
        else if (!add(e, id, Kind::Blob, 0))
        {
            mCounters.rejected += e.volume;
            return 0;
        }
        mCounters.emitted += e.volume;
        return id;
    }

    Id Simulation::start(const Emission& request, Id reserved)
    {
        if (!valid(request) || (request.shape != Shape::Stream && request.shape != Shape::Rain)
            || !(request.rate >= 1 && request.rate <= 1000) || (request.shape == Shape::Stream && request.volume < 1))
            return 0;
        if (mSources.size() == Limits::sources)
        {
            ++mCounters.sourceLimit;
            return 0;
        }
        const Id id = reserved ? reserved : reserveId();
        if (id >= mNextId || std::ranges::find(mSources, id, &Source::id) != mSources.end())
            return 0;
        mSources.push_back({ id, request, request.position, request.velocity });
        return id;
    }

    bool Simulation::reposition(Id source, const Vec& position, const Vec& velocity, bool enabled)
    {
        auto it = std::ranges::find(mSources, source, &Source::id);
        if (it == mSources.end() || !finite(position) || !finite(velocity))
            return false;
        if (!it->enabled || !enabled
            || (position - it->emission.position).length2() > Constants::UnitsPerMeter * Constants::UnitsPerMeter
            || velocity * it->emission.velocity < .7f * velocity.length() * it->emission.velocity.length())
        {
            it->previousPosition = position;
            it->previousVelocity = velocity;
            it->lastDrop = 0;
        }
        it->emission.position = position;
        it->emission.velocity = velocity;
        it->enabled = enabled;
        return true;
    }

    void Simulation::stop(Id source)
    {
        std::erase_if(mSources, [source](const Source& s) { return !source || source == s.id; });
    }

    void Simulation::updateSources(const Scene& scene, float dt)
    {
        std::erase_if(mSources, [&](const Source& s) { return !scene.active(s.emission.position); });
        for (auto& s : mSources)
        {
            if (!s.enabled)
                continue;
            const auto& e = s.emission;
            const bool rain = e.shape == Shape::Rain;
            const float scale = detail(e.position, radius(e.volume));
            // Carry ml (or fractional rain drops), not frames. Changes in LOD
            // change the size of the next packet without changing the flow rate.
            const double rate = rain ? e.rate : e.volume;
            const double packet = rain ? 1 : rate / std::max(24., std::round(72. * scale));
            const double start = s.carry;
            const double amount = start + rate * dt;
            const double total = std::floor(amount / packet + 1e-8);
            s.carry = std::max(0., amount - total * packet);
            const auto count = static_cast<unsigned>(std::min(total, double(Limits::portionsPerSource)));
            if (total > count)
            {
                ++mCounters.portionLimit;
                mCounters.rejected += (total - count) * (rain ? e.volume : packet);
                s.lastDrop = 0;
            }
            for (unsigned i = 0; i < count; ++i)
            {
                const float t = std::clamp(float(((total - count + i + 1) * packet - start) / rate), 0.f, dt);
                Emission part = e;
                const float f = t / dt;
                part.seed = mix(e.seed + s.serial++);
                part.position = s.previousPosition + (e.position - s.previousPosition) * f;
                part.velocity = s.previousVelocity + (e.velocity - s.previousVelocity) * f;
                if (rain)
                {
                    Random rng{ part.seed };
                    const float angle = rng.unit() * 2 * std::numbers::pi_v<float>;
                    const float r = std::sqrt(rng.unit()) * .75f * Constants::UnitsPerMeter;
                    const Vec offset(std::cos(angle) * r, std::sin(angle) * r, 0);
                    // Lateral rain placement must not consume the sweeps for thrown blobs.
                    if (options.collision
                        && cast(scene, part.position, part.position + offset, 0, false).surface != Surface::None)
                    {
                        mCounters.rejected += part.volume;
                        continue;
                    }
                    part.position += offset;
                }
                else
                {
                    part.volume = static_cast<float>(packet);
                    // Coherent small variations break the jet into uneven
                    // lengths without changing its volume or mean direction.
                    const float phase = float(mix(e.seed) & 255) * .02454f + float(s.serial % 1024) * .67495f;
                    const float variation = (1.f - e.material->viscosity) * e.material->breakup;
                    const Vec side = perpendicular(part.velocity);
                    part.velocity *= 1.f + .021f * variation * std::sin(phase);
                    part.velocity += side * (.008f * variation * std::sin(phase * 2) * part.velocity.length());
                }
                auto* d = add(part, s.id, rain ? Kind::Rain : Kind::Stream, 0);
                if (!d)
                {
                    mCounters.rejected += part.volume;
                    s.lastDrop = 0;
                    continue;
                }
                d->birthOffset = t;
                mCounters.emitted += part.volume;
                if (!rain)
                {
                    if (s.lastDrop && options.surface)
                        link(s.lastDrop, *d, true);
                    s.lastDrop = d->id;
                }
            }
            s.previousPosition = e.position;
            s.previousVelocity = e.velocity;
        }
    }

    void Simulation::link(Id first, const Drop& second, bool stream)
    {
        if (mLinks.size() >= Limits::links)
        {
            ++mCounters.linkLimit;
            return;
        }
        const float viscosity = second.material->viscosity;
        const float life = (stream ? .24f : .088f) + .21f * viscosity;
        mLinks.push_back({ first, second.id, Constants::UnitsPerMeter * ((stream ? .32f : .2f) + .4f * viscosity), life,
            mTime + second.birthOffset, stream });
        mCounters.peakLinks = std::max(mCounters.peakLinks, unsigned(mLinks.size()));
    }

    void Simulation::advanceLinks(const Scene& scene)
    {
        for (auto& source : mSources)
        {
            source.connected = false;
            if (!source.enabled || !source.lastDrop || !options.surface)
                continue;
            if (const auto* d = find(source.lastDrop))
            {
                const Vec from = source.emission.position;
                const float length2 = (d->position - osg::Vec3d(from)).length2();
                source.connected = length2 < std::pow(Constants::UnitsPerMeter * .32f, 2.f)
                    && (!options.collision || length2 < .01f
                        || cast(scene, from, d->position, 0, source.emission.ignorePlayer).surface == Surface::None);
            }
        }
        std::erase_if(mLinks, [&](const Link& l) {
            const auto* a = find(l.first);
            const auto* b = find(l.second);
            if (!options.surface || !a || !b || mTime - l.birth >= l.life)
                return true;
            const float length2 = (a->position - b->position).length2();
            if (length2 > l.length * l.length
                || (options.collision && length2 > 1.f
                    && cast(scene, a->position, b->position, 0, a->ignorePlayer && a->age < .15f).surface
                        != Surface::None))
            {
                ++mCounters.broken;
                return true;
            }
            return false;
        });
    }

    void Simulation::split(Drop& d)
    {
        const auto& m = *d.material;
        if (!options.deformation || d.kind != Kind::Blob || d.alignIn > 0 || d.pullTime > 0 || d.volume < 8.f
            || d.splits >= 3 || m.breakup <= 0 || d.stretch < 1.f + .68f * (1.f - m.breakup))
            return;

        // A fast, already stretched sheet develops a neck sooner.
        // Use the deformation, not the number of frames since emission.
        const float extension = std::min(1.5f, d.stretch - 1.f) * (1.f - m.viscosity) * m.breakup;
        const float delay = .04f + .13f * m.viscosity + .06f * (1 - m.breakup);
        if (d.age * (1.f + 1.75f * extension) < delay * (d.splits + 1))
            return;

        Random rng{ mix(d.seed + 17 * d.splits) };
        const Vec side = perpendicular(d.axis);
        const Vec up = d.axis ^ side;
        const float amount = d.volume * m.breakup * rng.between(.048f, .104f);
        const float r = radius(amount) * 1000.f / Constants::UnitsPerMeter;
        if (r < m.minRadius)
            return;
        const Vec direction = side * rng.between(-1.f, 1.f) + up * rng.between(-1.f, 1.f);
        Emission tail;
        tail.position = d.position;
        tail.velocity = Vec(d.velocity) * rng.between(.74f, .91f)
            + direction * (Constants::UnitsPerMeter * (.65f + .83f * extension));
        const Portion neck(d.volume, amount * std::pow(std::min(1.f, m.maxRadius / r), 3.f));
        if (neck.taken <= 0)
            return;
        tail.volume = neck.taken;
        tail.layer = d.layer;
        tail.material = d.material;
        // The parent already includes the source's evaporation multiplier.
        tail.dryTime = d.effectiveDryTime();
        tail.seed = mix(rng.state);
        tail.ignorePlayer = d.ignorePlayer;
        ++d.splits;
        // The neck has already detached. Failing to resolve its spray must
        // not increase the surviving body's mass, radius or momentum.
        d.volume = neck.remaining;
        d.size = radius(d.volume);
        d.stretchRate -= 4.f;
        if (auto* child = add(tail, d.emission, Kind::Free, 1))
        {
            child->age = d.age;
            child->stretch = d.stretch;
            ++mCounters.splits;
            if (options.surface)
                link(d.id, *child, false);
        }
        else
            mCounters.disperse(tail.volume, Loss::Budget);
    }

    bool Simulation::partition(const Scene& scene, Drop& d, Contact& c, const Vec& centre, float elapsed)
    {
        constexpr float meter = Constants::UnitsPerMeter;
        const float approach = -(c.velocity - c.surfaceVelocity) * c.normal;
        const bool coupled = c.impulseMass > 0;
        Vec carried = c.velocity;
        if (coupled)
        {
            // Normal component of an inelastic collision. The reduced mass
            // prevents light props accelerating past the incident liquid.
            // Tangential motion survives, including on an oblique hit.
            const float kg = d.volume * (.001f * d.material->density);
            const float share = kg / (kg + c.impulseMass);
            const float kick = std::min(share * approach, 13.f * meter);
            if (d.volume < 5 || approach < .35f * meter || kick < .04f * meter)
                return false;
            c.impulse = -c.normal * (kick * c.impulseMass);
            ++mCounters.pushes;
            carried -= c.impulse / kg;

            // Yielding blockers take a smaller part of the incoming bulk.
            // A heavy body or a slow splash disperses all of it locally.
            const float yield = std::clamp((share - .18f) / .82f, 0.f, 1.f);
            const float release = std::clamp((kick / meter - .4f) / 1.6f, 0.f, 1.f);
            const Portion through(d.volume, d.volume * (.90f * yield * release));
            if (through.taken < 5 || d.displacedCount == d.displaced.size())
                return false;
            d.displaced[d.displacedCount++] = c.receiver;
            c.passing = through.taken;
            c.volume = through.remaining;
            mCounters.carried += through.taken;
        }
        else if (c.transient || c.surfaceVelocity.length2() > 0
            || (c.surface != Surface::Static && c.surface != Surface::Prop))
            return false;

        const auto axis = d.axis;
        const auto stretch = d.stretch;
        d.velocity = c.velocity;
        if (options.deformation)
            deform(d, elapsed);
        std::optional<Overhang> edge;
        if (!coupled)
        {
            edge = divide(scene, d, centre, c);
            if (!edge)
            {
                // Keep the last published silhouette on an intact landing.
                d.axis = axis;
                d.stretch = stretch;
                return false;
            }
            ++d.cuts;
            ++mCounters.cuts;
            mCounters.passed += c.passing;
        }
        const float share = c.volume / d.volume;
        const float crossTime = d.size / std::max(.4f * meter, -c.velocity * c.normal);
        if (c.volume > 0)
        {
            mContacts.push_back(c);
            d.position = centre;
            d.volume = c.volume;
            d.size = radius(c.volume);
            impact(c, d, edge ? &*edge : nullptr, &scene);
        }
        else
            --mCounters.hits[static_cast<unsigned>(c.surface)];

        // Sweep every remaining bit of the chord from the same time of
        // contact, including blockers immediately behind a displaced item.
        d.position = edge ? edge->exit : centre;
        d.velocity = carried;
        d.volume = c.passing;
        d.size = radius(c.passing);
        if (options.deformation && d.material->deformation > 0)
        {
            const float strain = 4 * share * (1 - share) * d.material->deformation;
            d.pull = .62f * strain;
            d.pullTime = std::clamp(crossTime * (2.1f + .8f * d.material->viscosity), .028f, .09f);
            d.stretchRate += strain * (29 - 8 * d.material->tension);
        }
        return true;
    }

    bool Simulation::move(const Scene& scene, Drop& d, float dt, unsigned waiting)
    {
        const bool major = d.kind == Kind::Blob;
        // A delayed sweep still queries the most recent pair of poses.
        // Bound catch-up to avoid creating an arbitrarily long chord.
        const float extra = std::min(d.deferred, std::max(0.f, .2f - dt));
        const float duration = dt + extra;
        d.deferred -= extra;
        const float delay = d.birthOffset;
        d.birthOffset = 0;
        const float span = std::min(duration - delay, d.material->lifetime - d.age);
        if (span <= 0)
            return d.age < d.material->lifetime;
        // Drag alone changes speed but never bends a path. Subdividing it
        // would spend twice the ray budget on the first frame over 33 ms.
        const bool straight = d.material->gravity == 0;
        unsigned steps = straight ? 1u : std::clamp(std::ceil(span * 30.f), 1.f, float(Limits::segments));
        if (options.collision && (major || steps > 1))
        {
            // Reserve a complete swept segment for each following drop
            // before refining curvature. A long frame must not spend all
            // the rays on the front half of a splash. Streams may still
            // use spare sphere casts, leaving their rays for later drops.
            const unsigned left = major ? Limits::spheres - mCounters.spheres : Limits::rays - mCounters.rays;
            if (major)
                mSweepEnd = Limits::spheres - std::min(waiting, left ? left - 1 : 0u);
            const auto share = std::max(1u, left / (waiting + 1));
            if (left && steps > share)
            {
                ++(major ? mCounters.sphereLimit : mCounters.rayLimit);
                steps = share;
            }
        }
        const float interval = span / steps;
        // Narrow streams and secondary droplets may fall back to swept rays;
        // the primary blob never advances over an unchecked segment.
        const auto trace = [&](const Vec& a, const Vec& b, Vec normal = {}) {
            if (options.debug != Debug::Contacts)
                return;
            if (mTraces.size() < Limits::traces)
                mTraces.push_back({ a, b, normal, mTime + dt, major });
            else
                ++mCounters.traceLimit;
        };
        float elapsed = 0;
        float shapeStart = 0;
        for (unsigned i = 0; i < steps;)
        {
            const float end = i + 1 == steps ? span : (i + 1) * interval;
            const float step = end - elapsed;
            if (major && options.collision && mCounters.spheres >= mSweepEnd)
            {
                ++mCounters.sphereLimit;
                break;
            }
            const osg::Vec3d startPosition = d.position, startVelocity = d.velocity;
            const Vec from(d.position);
            const Vec velocity(d.velocity);
            integrate(d, step);
            const Vec to(d.position);
            if (options.collision)
            {
                const bool sphere = major
                    || (((d.kind == Kind::Stream && d.size > .45f) || d.largeDrip())
                        && mCounters.spheres < Limits::spheres - Limits::primaryReserve / 2);
                const float size = sphere ? d.size : 0;
                // A stationary sphere can overlap a moving receiver. A ray
                // without length cannot intersect any triangle.
                Sweep sweep;
                if (major)
                {
                    sweep = { dt, (delay + elapsed) / duration, std::min(1.f, (delay + end) / duration),
                        std::span(d.displaced).first(d.displacedCount), options.push };
                    // The visual mesh and the collision hull use the same
                    // volume-preserving axes. Keep near-round drops on the
                    // cheaper sphere path if the tip differs by under 1 mm.
                    if (options.deformation && d.material->deformation > 0)
                    {
                        Drop mid = d;
                        mid.velocity = (startVelocity + d.velocity) * .5;
                        deform(mid, elapsed - shapeStart + .5f * step);
                        sweep.shape = mid.spheroid();
                    }
                }
                else if (d.age < d.clearUntil)
                    sweep.ignored = std::span(d.displaced).first(d.displacedCount);
                const auto h = !sphere && from == to
                    ? SweepHit{}
                    : query(scene, from, to, size, d.ignorePlayer && d.age < .15f, sweep);
                if (h.surface == Surface::Budget)
                {
                    if (major)
                    {
                        d.position = startPosition;
                        d.velocity = startVelocity;
                        break;
                    }
                    mCounters.disperse(d.volume, Loss::Budget);
                    d.volume = 0;
                    return false;
                }
                if (h.surface != Surface::None)
                {
                    ++mCounters.hits[static_cast<unsigned>(h.surface)];
                    if (h.surface == Surface::Invalid || !scene.active(h.point))
                    {
                        ++mCounters.invalid;
                        return false;
                    }
                    // A sphere cast reports the point on the receiver, not its centre.
                    const Vec delta = to - from;
                    const float f = h.fraction >= 0
                        ? h.fraction
                        : std::clamp(
                            ((h.point + h.normal * size - from) * delta) / std::max(1e-10f, delta.length2()), 0.f, 1.f);
                    // For a straight damped sweep, velocity is linear in
                    // distance, but time is the inverse of the integrated drag.
                    const double x = d.material->drag * step;
                    const float t
                        = straight && (h.fraction < 0 || h.surfaceVelocity.length2() == 0) && x > 1e-5 && f < 1.f
                        ? static_cast<float>(-std::log1p(f * std::expm1(-x)) / x)
                        : f;
                    elapsed += step * t;
                    Contact c{ h, d.emission, velocity + (Vec(d.velocity) - velocity) * f, d.volume,
                        mTime + (delay + elapsed) * (dt / duration), d.generation, 0, h.surfaceVelocity,
                        h.impulseMass };
                    if (major || d.kind == Kind::Stream || d.largeDrip())
                        c.transient = c.surface == Surface::Actor || c.surface == Surface::Ragdoll
                            || c.surface == Surface::Door
                            || (c.surface == Surface::Prop && (c.impulseMass > 0 || !scene.supportPose(c)));
                    trace(from, h.point, h.normal);
                    d.age += step * t;
                    if (major && partition(scene, d, c, from + delta * f, elapsed - shapeStart))
                    {
                        shapeStart = elapsed;
                        if (elapsed >= end)
                            ++i;
                        continue;
                    }
                    if (c.transient && c.receiver && d.largeDrip() && d.generation == Limits::generations
                        && d.cuts < Limits::turns)
                    {
                        // Keep the terminal portion intact when it grazes
                        // another moving surface. No new fan, impulse or
                        // sweep this frame. Even zero-time overlaps age.
                        const Vec relative = c.velocity - c.surfaceVelocity;
                        const float normal = relative * c.normal;
                        const float lift = .24f * std::sqrt(Constants::GravityUnits * d.material->gravity * d.size);
                        d.position = startPosition + (d.position - startPosition) * f;
                        d.velocity = c.surfaceVelocity + (relative - c.normal * normal) * .78f
                            + c.normal * std::max(lift, std::abs(normal) * .18f);
                        ++d.cuts;
                        depart(d, d.age + (span - elapsed), c);
                        c.passing = d.volume;
                        c.volume = 0;
                        mContacts.push_back(c);
                        return true;
                    }
                    c.waterEntry = h.surface == Surface::Water && from.z() > h.point.z();
                    mContacts.push_back(c);
                    if (major)
                        d.position = startPosition + (d.position - startPosition) * f;
                    impact(c, d, nullptr, &scene);
                    d.volume = 0;
                    return false;
                }
            }
            trace(from, to);
            d.age += step;
            elapsed = end;
            ++i;
            if (!scene.active(to))
                return false;
        }
        if (d.age >= d.material->lifetime)
            return false;
        if (elapsed < span)
        {
            d.deferred = std::clamp(d.deferred + span - elapsed, 0.f, d.material->lifetime - d.age);
            if (elapsed == 0)
            {
                if (!mResume)
                    mResume = d.id;
                return true;
            }
        }
        if (options.deformation)
            deform(d, std::max(0.f, elapsed - shapeStart));
        else
        {
            d.stretch = 1;
            d.stretchRate = 0;
            d.alignIn = 0;
            d.pullTime = 0;
        }
        split(d);
        return true;
    }

    void Simulation::advance(const Scene& scene, float dt)
    {
        if (!(dt > 0) || !std::isfinite(dt))
            return;
        if (!mCoatings.empty())
            followCoatings(scene, dt);
        updateSources(scene, dt);
        // Keep storage stable while resolving contacts. New children enter the next update.
        const auto live = std::span(mDrops);
        unsigned waiting = std::ranges::count(live, Kind::Blob, &Drop::kind);
        unsigned secondary = live.size() - waiting;
        // Resume at the first unserved ID without reordering the stable
        // storage used by links. A saturated frame must not starve the tail.
        const auto start = mResume ? std::ranges::lower_bound(live, mResume, {}, &Drop::id) : live.begin();
        mResume = 0;
        const auto advanceOne = [&](Drop& d, unsigned left) {
            if (!move(scene, d, dt, left))
            {
                if (d.volume > 0)
                    mCounters.disperse(d.volume, Loss::Removed);
                d.volume = 0;
            }
        };
        for (auto part : { std::span(start, live.end()), std::span(live.begin(), start) })
            for (auto& d : part)
                if (d.kind == Kind::Blob)
                    advanceOne(d, --waiting);
        mSweepEnd = Limits::spheres;
        for (auto& d : live)
            if (d.kind != Kind::Blob)
                advanceOne(d, --secondary);
        std::erase_if(mDrops, [](const Drop& d) { return d.volume <= 0; });
        mTime += dt;
        advanceLinks(scene);
        const auto expired = [this](const auto& particle) { return mTime >= particle.birth + particle.life; };
        for (auto& c : mCrowns)
        {
            if (c.rimSpray > 0 && options.secondary && !expired(c))
            {
                // Emit once per live portion, from its actual position.
                // A wall that already caught it must also stop the spray.
                for (unsigned i = 0; i < c.lobeCount; ++i)
                {
                    const double release = c.birth + c.life * (.22 + .45 * (mix(c.seed + i) & 255) / 255.);
                    if (release > mTime || release <= mTime - dt)
                        continue;
                    if (const auto* d = find(c.lobes[i].drop))
                    {
                        Contact part{};
                        part.point = Vec(d->position);
                        part.normal = c.normal;
                        part.volume = d->volume;
                        part.time = mTime;
                        part.velocity = Vec(d->velocity);
                        part.surfaceVelocity = part.velocity * .35f;
                        spray(part, *d, c.rimSpray, 1, 0, 0);
                    }
                }
            }
            if (!c.support || expired(c))
                continue;
            const auto pose = scene.supportPose({ Surface::Prop, c.point, c.normal, c.support });
            if (!pose)
                c.life = 0;
            else if (!c.pose)
                c.pose = pose;
            else if (c.pose != pose)
            {
                const auto move = SupportMotion::between(c.support, *c.pose, pose, dt);
                if (!move)
                {
                    c.life = 0;
                    continue;
                }
                c.point = move->point(c.point);
                c.normal = move->rotation * c.normal;
                c.drift = move->rotation * c.drift;
                c.axis = move->rotation * c.axis;
                if (c.landing)
                    c.landing->offset = move->rotation * c.landing->offset;
                if (c.separation)
                {
                    c.separation->lip = move->point(c.separation->lip);
                    c.separation->offset = move->rotation * c.separation->offset;
                }
                c.pose = pose;
            }
        }
        std::erase_if(mCrowns, expired);
        std::erase_if(mFine, expired);
        std::erase_if(mMist, expired);
        updateSurfaces(scene, dt);
        // A stream can renew a coating partway through this frame. Retire
        // it only once all the contacts up to this time have been resolved.
        std::erase_if(mCoatings, [&](Coating& film) {
            dryCoating(film, mTime);
            return mTime >= film.expires(options.layerOverride);
        });
        for (auto& film : mCoatings)
            drip(film);
    }
}
