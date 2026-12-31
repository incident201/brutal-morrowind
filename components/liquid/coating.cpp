#include "simulation.hpp"
#include "splash.hpp"

#include <cmath>
#include <numbers>

#include <components/misc/constants.hpp>

namespace Liquid
{
    namespace
    {
        constexpr float meter = Constants::UnitsPerMeter;

        bool valid(const FilmPose& pose)
        {
            return std::isfinite(pose.centre.length2());
        }
    }

    float Coating::capacity() const
    {
        // A thin absorbent layer, with some mobile liquid on top. Width
        // is the projection radius. One square metre holds 1 l per mm.
        const float r = size / meter;
        return std::numbers::pi_v<float> * r * r * (340 + 640 * material->adhesion);
    }

    float Coating::moisture(double time) const
    {
        const float t = std::clamp(float(time - wetted) / effectiveDryTime(), 0.f, 1.f);
        const float fill = std::min(1.f, float(volume) / capacity());
        return material->wetness * std::sqrt(fill) * (1 - t * t * (3 - 2 * t));
    }

    bool Simulation::coat(const Scene& scene, const Contact& c, const Drop& d, float& remaining)
    {
        if (!c.receiver || remaining < .25f || (d.kind == Kind::Blob && c.volume < 5))
            return false;
        Coating* film = nullptr;
        unsigned existing = 0;
        float best = 1.f;
        for (auto& f : mCoatings)
        {
            if (f.receiver != c.receiver)
                continue;
            ++existing;
            if (f.pose.region != c.region)
                continue;
            if (f.layer != d.layer || (f.material != d.material && *f.material != *d.material))
                continue;
            const float distance = (f.point - c.point).length2() / (f.size * f.size);
            if (distance < best)
            {
                best = distance;
                film = &f;
            }
        }
        if (!film)
        {
            if (existing >= 3 || mCoatings.size() >= Limits::films || mCounters.bindings >= Limits::filmBindings)
            {
                ++mCounters.filmLimit;
                return false;
            }
            const float width
                = d.kind == Kind::Stream ? .24f * meter : std::clamp(4.5f * d.size, .085f * meter, .51f * meter);
            ++mCounters.bindings;
            // A protruding seam or a grazing triangle can have a normal
            // pointing almost straight down. Project from the incident side
            // so the lower edge stays on the struck side of the receiver.
            Hit footprint = c;
            Vec incident = -c.velocity;
            if (incident.normalize() > .1f * meter && incident * c.normal > .08f)
            {
                footprint.normal = incident * .73f + c.normal * .27f;
                footprint.normal.normalize();
            }
            auto binding = scene.bindFilm(footprint, width);
            if (!binding)
                return false;
            const auto pose = binding->sample();
            if (!pose || !valid(*pose) || !scene.active(pose->centre))
                return false;
            film = &mCoatings.emplace_back();
            static_cast<WetSpot&>(*film)
                = { c, reserveId(), c.emission, d.material, d.layer, d.seed, c.time, c.time, 0, width };
            film->dryTime = d.effectiveDryTime();
            film->pose = *pose;
            film->point = pose->centre;
            film->binding = std::move(binding);
            film->start = c.time + .24f + .3f * d.material->viscosity;
        }
        const float space = std::max(0.f, film->capacity() - float(film->volume));
        const Portion deposit(remaining, std::min(space, remaining * (.13f + .33f * d.material->adhesion)));
        if (deposit.taken > 0)
        {
            const double prior = film->volume;
            const float incomingDry = d.effectiveDryTime();
            if (prior > 0 && std::abs(film->effectiveDryTime() - incomingDry) > 1e-4f)
                film->dryTime = std::clamp(
                    float((film->effectiveDryTime() * prior + incomingDry * deposit.taken) / (prior + deposit.taken)),
                    Material::minDryTime, Material::maxDryTime);
            remaining = deposit.remaining;
            film->volume += deposit.taken;
            film->draining += deposit.taken * (.52f - .32f * d.material->adhesion);
            film->wetted = c.time;
            mCounters.deposited += deposit.taken;
        }
        return true;
    }

    void Simulation::followCoatings(const Scene& scene, float dt)
    {
        std::array<Id, Limits::filmBindings> splits;
        unsigned count = 0;
        std::erase_if(mCoatings, [&](Coating& film) {
            const Layer layer = options.layerOverride.value_or(film.layer);
            const float life = layer != Layer::None ? std::max(film.effectiveDryTime(), film.material->layerLife)
                                                    : film.effectiveDryTime();
            const bool dry = mTime + dt >= film.wetted + life;
            const float margin = std::min(.55f, .04f + 12.f * dt) * meter;
            const bool mesh
                = options.decals && options.render && scene.visibleFilm(film.point, film.size * 2.4f + margin);
            const auto pose = dry ? std::nullopt : film.binding->sample(mesh);
            if (!pose || !valid(*pose) || !scene.active(pose->centre)
                || (pose->centre - film.point).length2() > std::pow(meter * std::min(2.f, .16f + dt * 32.f), 2))
            {
                mCounters.deposited -= film.volume;
                if (dry)
                    mCounters.dried += film.volume;
                else
                    mCounters.disperse(film.volume, Loss::Removed);
                return true;
            }
            const bool replaced = pose->revision != film.pose.revision;
            if (replaced)
            {
                // No strand or inherited velocity may cross a change of
                // topology. Already detached liquid keeps its own flight.
                film.lastDrop = 0;
                ++mCounters.rebindings;
                if (pose->piece.share > 0 && pose->piece.share < 1 && pose->piece.region != pose->region
                    && pose->piece.share * film.volume >= 1.5
                    && pose->piece.share * film.size * film.size >= (.035f * meter) * (.035f * meter))
                {
                    if (count < splits.size())
                        splits[count++] = film.id;
                    else
                        ++mCounters.filmLimit;
                }
            }
            for (unsigned i = 0; i < Limits::outlets; ++i)
            {
                auto& velocity = film.velocities[i];
                const auto& a = film.pose.tips[i];
                const auto& b = pose->tips[i];
                if (replaced || a.surface == Surface::None || b.surface == Surface::None)
                    velocity = {};
                else
                {
                    Vec motion = (b.point - a.point) / dt;
                    motion *= std::min(1.f, 8 * meter / std::max(1.f, motion.length()));
                    velocity += (motion - velocity) * std::min(1.f, dt * 30.f);
                }
            }
            film.pose = *pose;
            film.region = pose->region;
            film.point = pose->centre;
            return false;
        });

        // Never grow the array while walking existing bindings. A missing
        // piece or a full budget leaves the original reservoir intact.
        for (const Id id : std::span(splits).first(count))
        {
            const auto parent = std::ranges::find(mCoatings, id, &Coating::id);
            if (parent == mCoatings.end())
                continue;
            const auto& piece = parent->pose.piece;
            if (mCoatings.size() >= Limits::films || mCounters.bindings >= Limits::filmBindings
                || std::ranges::count(mCoatings, parent->receiver, &Coating::receiver) >= 3)
            {
                ++mCounters.filmLimit;
                continue;
            }
            if (!std::isfinite(piece.point.length2()) || !scene.active(piece.point)
                || (piece.point - parent->point).length2() > 2.25f * parent->size * parent->size)
                continue;
            Hit hit = *parent;
            hit.point = piece.point;
            hit.region = piece.region;
            const float size = parent->size * std::sqrt(piece.share);
            ++mCounters.bindings;
            auto binding = scene.bindFilm(hit, size);
            const auto pose = binding ? binding->sample() : std::nullopt;
            if (!pose || !valid(*pose) || pose->region != hit.region || !scene.active(pose->centre)
                || (pose->centre - hit.point).length2() > .16f * size * size)
                continue;
            Coating child;
            static_cast<WetSpot&>(child) = *parent;
            child.id = reserveId();
            child.binding = std::move(binding);
            child.pose = *pose;
            child.region = hit.region;
            child.point = pose->centre;
            child.size = size;
            child.seed = mix(parent->seed ^ piece.region ^ 0x876b9321u);
            child.start = mTime + .06;
            child.volume = parent->volume * piece.share;
            child.draining = parent->draining * piece.share;
            parent->volume -= child.volume;
            parent->draining -= child.draining;
            parent->size *= std::sqrt(1 - piece.share);
            parent->portion = 0;
            mCoatings.push_back(std::move(child));
        }
    }

    void Simulation::drip(Coating& film)
    {
        const auto& m = *film.material;
        if (!options.collision || m.gravity <= 0 || film.draining < .08f || mTime < film.start
            || mTime - film.wetted > std::min(4.5f, .65f * film.effectiveDryTime()))
            return;
        const auto seed = mix(film.seed + 11 * film.serial);
        const auto index = (mix(film.seed) + film.serial) % Limits::outlets;
        const auto& tip = film.pose.tips[index];
        if (tip.surface == Surface::None)
        {
            ++film.serial;
            film.portion = 0;
            film.start = mTime + .06;
            return;
        }
        if (film.portion <= 0)
        {
            Random rng{ seed };
            // A newly drenched surface releases a few heavier drops before
            // the supply thins. The cap below still charges only what is left.
            const float head = std::min(1.f, film.draining / 45.f) * std::max(0.f, 1 - film.serial / 7.f);
            const float mm
                = std::clamp(rng.between(5.f, 9.5f) + 2.7f * m.viscosity + 2.4f * head, m.minRadius, m.maxRadius);
            film.portion = std::min({ film.draining, float(film.volume), milliliters(mm) });
            const float slow = 1 + .48f * std::min(3.f, float(mTime - film.wetted));
            film.interval = slow * (.085f + .22f * m.viscosity) * rng.between(.75f, 1.24f)
                / std::clamp(std::sqrt(m.gravity), .4f, 1.8f);
        }
        if (mBeads.size() + mReleases.size() >= Limits::beads || mBeads.size() + mDrops.size() >= Limits::drops)
        {
            ++mCounters.beadLimit;
            film.start = mTime;
            return;
        }
        const float t = std::clamp(float(mTime - film.start) / film.interval, 0.f, 1.f);
        const Vec down(0, 0, -1);
        const float stretch = options.deformation ? 1 + .96f * m.deformation * t * t : 1;
        const float size = radius(film.portion * t);
        const Vec point = tip.point + tip.normal * (size * .72f) + down * (size * t * .58f);
        if (t < 1)
        {
            if (size > .01f)
            {
                auto& bead = mBeads.emplace_back(Drop{ film.id, film.emission, point, {}, t * film.portion, size,
                    film.material, seed, Kind::Drip, film.layer, false, 1 });
                bead.stretch = stretch;
                bead.axis = down;
            }
            return;
        }
        Emission e{ point, film.velocities[index] + (tip.normal * .11f + down * .20f) * meter, film.portion,
            film.material, seed };
        e.layer = film.layer;
        e.dryTime = film.effectiveDryTime();
        film.start = mTime;
        if (auto* drop = add(e, film.emission, Kind::Drip, 1))
        {
            drop->axis = down;
            drop->stretch = stretch;
            drop->displaced[0] = film.receiver;
            drop->displacedCount = 1;
            drop->clearUntil = .095f;
            film.lastDrop = drop->id;
            film.lastTip = index;
            mReleases.push_back({ tip, film.id, drop->id });
            film.volume -= e.volume;
            film.draining -= e.volume;
            mCounters.deposited -= e.volume;
            mCounters.filmDripped += e.volume;
            ++mCounters.filmDrips;
            ++film.serial;
            film.portion = 0;
        }
    }
}
