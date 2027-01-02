#include "simulation.hpp"
#include "splash.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include <components/misc/constants.hpp>

namespace Liquid
{
    namespace
    {
        constexpr float meter = Constants::UnitsPerMeter;
        constexpr float maxFlowSeconds = 6.f;

        Vec tangent(const Vec& v, const Vec& normal)
        {
            return v - normal * (normal * v);
        }

        Vec limited(Vec v, float speed)
        {
            const float length = v.length();
            return length > speed ? v * (speed / length) : v;
        }

        float sizeFor(double volume, const Material& m, bool small, bool singleImpact)
        {
            // A footprint is wider than its spherical source. It saturates
            // under a continuous jet so the projection remains local. A
            // single deep landing (including its returning lobes) can grow
            // to the area of that pulse, never beyond the largest source.
            if (singleImpact && !small && volume > filmCapacity(m))
            {
                const float ml = std::min(float(volume), Emission::maxVolume(Shape::Blob));
                return filmRadiusMetres * meter * std::sqrt(ml / filmCapacity(m));
            }
            return std::min((small ? .076f : filmRadiusMetres) * meter,
                radius(float(volume)) * (small ? 2.85f : 5.4f) * (.93f + .28f * m.adhesion));
        }

        void addVolume(WetSpot& p, const Contact& hit, float size, bool mark)
        {
            const bool returning = hit.generation && p.emission == hit.emission && p.size > filmRadiusMetres * meter;
            p.volume += hit.volume;
            p.size = std::max({ p.size, size, sizeFor(p.volume, *p.material, mark, returning) });
        }

        double earliestExpiry(const WetSpot& p, double last)
        {
            return last + p.effectiveDryTime();
        }

        float blendDryTime(float currentDry, double currentVolume, float incomingDry, double incomingVolume)
        {
            const double total = currentVolume + incomingVolume;
            if (!(total > 0))
                return std::clamp(incomingDry, Material::minDryTime, Material::maxDryTime);
            return std::clamp(float((currentDry * currentVolume + incomingDry * incomingVolume) / total),
                Material::minDryTime, Material::maxDryTime);
        }

        void stopFlow(FlowPath& p, FlowStop reason)
        {
            p.stop = reason;
            p.velocity = {};
            p.displacement = {};
            p.mobile = 0;
        }

        void supply(SurfacePatch& p)
        {
            const auto& m = *p.material;
            const float share = .46f * (1.f - .55f * m.adhesion);
            const float available = float(p.volume) * share;
            p.reach = meter * std::min(m.flowLength, .145f * std::cbrt(available));
            p.mobile = p.reach > p.distance ? available * (1 - p.distance / p.reach) : 0;
        }

        void startFlow(SurfacePatch& p, const Contact& hit)
        {
            p.head = p;
            p.arrival = p.birth;
            const auto& m = *p.material;
            supply(p);
            p.velocity
                = limited(tangent(hit.velocity, p.normal) * (.105f * (1.f - .7f * m.viscosity)), meter * m.flowSpeed);
            p.stop = FlowStop::Moving;
            if (p.reach < .01f * meter || p.mobile < .25f || m.flowSpeed <= 0)
                stopFlow(p, FlowStop::Rest);
        }
    }

    double WetSpot::expires(std::optional<Layer> layerOverride) const
    {
        const float dry = effectiveDryTime();
        const bool glow = layerOverride.value_or(layer) == Layer::Glow && material->layerIntensity > 0;
        return wetted + (glow ? std::max(dry, material->layerLife) : dry);
    }

    float WetSpot::majorRadius() const
    {
        return std::max(size, std::min(filmRadiusMetres * meter, size + extension.length()));
    }

    float WetSpot::radiusAlong(const Vec& unitDirection) const
    {
        Vec axis = extension;
        if (axis.normalize() == 0)
            return size;
        const float stretch = majorRadius() / size;
        const float c = std::clamp(unitDirection * axis, -1.f, 1.f);
        return size / std::sqrt(c * c / (stretch * stretch) + (1 - c * c) * stretch * stretch);
    }

    float WetSpot::wetness(double now) const
    {
        return std::clamp(1 - float(now - wetted) / effectiveDryTime(), 0.f, 1.f);
    }

    double SurfacePatch::lastWet() const
    {
        double last = wetted;
        for (unsigned i = 0; i <= branches; ++i)
        {
            const auto& f = path(i);
            if (f.count)
                last = std::max(last, f.trail[f.count - 1].wetted);
        }
        return last;
    }

    double SurfacePatch::lastExpiry(std::optional<Layer> layerOverride) const
    {
        double endTime = expires(layerOverride);
        const bool extraLayer = layerOverride.value_or(layer) == Layer::Glow && material->layerIntensity > 0;
        for (unsigned i = 0; i <= branches; ++i)
        {
            const auto& f = path(i);
            endTime = std::max(endTime, f.trailDryAt);
            if (extraLayer && f.count)
                endTime = std::max(endTime, f.trail[f.count - 1].wetted + material->layerLife);
        }
        return endTime;
    }

    bool SurfacePatch::draining() const
    {
        for (unsigned i = 0; i <= branches; ++i)
            if (path(i).outlet.pending > 0)
                return true;
        return false;
    }

    void Simulation::refresh(const SurfacePatch& p)
    {
        mWettings.push_back({ p, p.point, p.birth, 0, false, true });
        for (unsigned i = 0; i <= p.branches; ++i)
            if (p.path(i).fold.surface != Surface::None)
                mWettings.push_back(p.foldedSpot(true, i));
    }

    bool Simulation::retained(Id id, bool small) const
    {
        if (small)
            return std::ranges::binary_search(mMarks, id, {}, &WetSpot::id);
        return std::ranges::find(mPatches, id, &WetSpot::id) != mPatches.end();
    }

    FlowStop Simulation::supported(const Scene& scene, const Hit& surface, const Vec& target, Hit& result, float tip,
        const Crease* crease, bool knownEnd)
    {
        // A fresh hit on the same fixed surface already confirms the
        // endpoint. Still check lateral clearance and the intervening gap.
        const unsigned needed = knownEnd ? 2 : 3;
        if (mCounters.support + needed > Limits::supportRays || mCounters.rays + needed > Limits::rays)
        {
            ++mCounters.supportLimit;
            return FlowStop::Limit;
        }
        // In a narrow inside corner the usual 23 mm offset can put
        // the start of the ray behind the previous wall for several
        // steps. Limit the lift to the free space in front of that wall.
        const bool leavingBend = crease && surface.point == crease->point;
        float height = (leavingBend ? .001f : .023f) * meter;
        if (crease && !leavingBend)
        {
            const float cosine = surface.normal * crease->normal;
            const float gap = (surface.point - crease->point) * crease->normal;
            if (cosine < -.01f && gap >= 0)
                height = std::clamp(.8f * gap / -cosine, .001f * meter, height);
        }
        const Vec lift = surface.normal * height;
        Vec start = surface.point + lift;
        Vec front = target + lift;
        if (tip > 0)
        {
            // The rounded leading edge extends beyond the sample centre.
            // Let the same clearance ray reach the lip before it crosses
            // into a floor or wall meeting this surface at an angle.
            Vec direction = target - surface.point;
            const float length = direction.normalize();
            // Jolt also tests backfaces. A ray beginning on the crease can
            // hit the old riser at fraction zero as it travels away from it.
            // Move just the probe into the strip verified by bend().
            if (leavingBend)
                start += direction * std::min(length * .25f, .0014f * meter);
            front = target + direction * tip + surface.normal * std::min(height, .003f * meter);
        }
        result = supportRay(scene, start, front);
        if (result.surface != Surface::None)
            return result.surface == Surface::Budget ? FlowStop::Limit : FlowStop::Obstacle;
        for (const Vec& p : { (surface.point + target) * .5f, target })
        {
            result = supportRay(scene, p + lift, p - lift);
            if (result.surface == Surface::Budget)
                return FlowStop::Limit;
            if (result.surface != surface.surface || result.receiver != surface.receiver
                || result.normal * surface.normal < .93f || !scene.active(result.point)
                || (result.point - p).length2() > (.018f * meter) * (.018f * meter))
                return FlowStop::Edge;
            if (knownEnd)
                break;
        }
        return FlowStop::Moving;
    }

    void Simulation::mixIn(SurfacePatch& p, const Deposit& d)
    {
        const float incomingDry = d.dryTime > 0 ? d.dryTime : d.material->dryTime;
        const float blendedDry = blendDryTime(p.effectiveDryTime(), p.volume, incomingDry, d.contact.volume);
        if (p.material != d.material && *p.material != *d.material)
        {
            const float fraction = float(d.contact.volume / (p.volume + d.contact.volume));
            if (!p.mixture)
                p.mixture = std::make_shared<Material>();
            *p.mixture = p.material->blend(*d.material, fraction);
            p.mixture->dryTime = blendedDry;
            p.material = p.mixture;
        }
        p.dryTime = blendedDry;
        mNextDry = std::min(mNextDry, earliestExpiry(p, std::max(p.wetted, d.contact.time)));
    }

    bool Simulation::coalesce(const Scene& scene, SurfacePatch& p, const Deposit& d, float size)
    {
        // Let two substantial pools form one footprint. Jets hitting the
        // existing core use the much cheaper stationary refresh. A pinned
        // stream or pendant must never teleport to a new support.
        const auto& c = d.contact;
        if (!options.collision || p.count || p.turns || p.heading.length2() > 0 || p.outlet.lip.surface != Surface::None
            || c.time >= p.expires(Layer::None) || p.normal.z() < .99f || c.normal * p.normal < .999f
            || c.surface != p.surface || c.receiver != p.receiver || d.layer != p.layer || c.volume < .16 * p.volume
            || p.volume < .16 * c.volume)
            return false;
        const Vec delta = c.point - p.point;
        const float separation2 = delta.length2();
        const float core = .62f * std::max(p.size, size);
        const float reach = .82f * (p.majorRadius() + size);
        if (separation2 < core * core || separation2 > reach * reach || std::abs(delta * p.normal) > .003f * meter
            || (p.material != d.material && *p.material != *d.material
                && (!p.material->mixGroup || p.material->mixGroup != d.material->mixGroup)))
            return false;
        Vec axis = tangent(delta, p.normal);
        const float distance = axis.normalize();
        if (distance > .82f * (p.radiusAlong(axis) + size))
            return false;

        Hit check;
        if (supported(scene, p, c.point, check) != FlowStop::Moving)
            return false;
        // The middle and end are known. Check each shoulder and the real
        // centre of mass too, in case the support has a gap or a low step.
        const float fraction = float(c.volume / (p.volume + c.volume));
        const Vec lift = p.normal * (.004f * meter);
        for (const float t : { .25f, .75f, fraction })
        {
            const Vec mid = p.point + delta * t;
            const auto h = supportRay(scene, mid + lift, mid - lift);
            if (h.surface != p.surface || h.receiver != p.receiver || h.normal * p.normal < .999f
                || !scene.active(h.point))
                return false;
            check = h;
        }

        // Give the larger footprint a fresh projection at its new centre.
        // An obsolete request may still be waiting in this very frame.
        std::erase_if(mWettings, [&](const Wetting& w) { return w.spot.id == p.id; });
        ++mRetired;
        p.id = reserveId();
        const float prior = p.size;
        p.point = check.point;
        p.localOrigin = p.pose.rotation.inverse() * (p.point - p.pose.position);
        mixIn(p, d);
        addVolume(p, c, size, false);
        p.extension = axis * (.42f * distance * std::sqrt(fraction * (1.f - fraction)));
        p.wetted = std::max(p.wetted, c.time);
        p.searched = 0;
        p.displacement = {};
        startFlow(p, c);
        const bool settled = c.time - p.birth > .12;
        mWettings.push_back({ p, p.point, p.birth, 0, false, false, {}, 0, settled ? prior : 0, distance * fraction });
        ++mCounters.merged;
        return true;
    }

    void Simulation::deposit(const Scene& scene, const Deposit& d)
    {
        const auto& c = d.contact;
        const auto& m = *d.material;
        const float size = sizeFor(c.volume, m, d.small, true);
        const auto discard = [&](double amount, Loss reason = Loss::Budget) {
            mCounters.deposited -= amount;
            mCounters.disperse(amount, reason);
        };
        const auto pose = c.surface == Surface::Prop ? scene.supportPose(c) : std::nullopt;
        if (c.surface == Surface::Prop && !pose)
        {
            discard(c.volume, Loss::Removed);
            return;
        }
        // Thin out only low-volume secondary marks under sustained load.
        // Decisions are local to the hit, independent of the projection queue.
        const float pressure = float(mMarks.size()) / Limits::marks;
        const float odds = std::clamp(c.volume * .95f, .12f, 1.f) * std::clamp((1.f - pressure) * 1.5f, .08f, 1.f);
        const bool cull = c.generation && options.quality == Quality::Auto
            && float(mix(d.seed ^ 0x116c24d1u) >> 8) * (1.f / 16777216.f) > odds;
        if (d.small && (cull || c.volume < .024f || detail(c.point, size) < .16f))
        {
            ++mCounters.skippedMarks;
            discard(c.volume);
            return;
        }

        // Moving the centre requires six probes. When many full-width
        // impacts arrive at once, refill stationary cores first so later
        // impacts can still test their support within the same ray budget.
        const bool packed = !d.small && mDeposits.size() * 6 > Limits::supportRays && size >= filmRadiusMetres * meter
            && c.normal.z() >= .99f && (c.surface == Surface::Terrain || c.surface == Surface::Static);
        const auto merge = [&](WetSpot& p, SurfacePatch* pool) {
            // The trail or its light can outlive the liquid at this point.
            if (p.volume <= 0 || c.time >= p.expires(Layer::None))
                return false;
            const bool mark = pool == nullptr;
            if (p.surface != c.surface || p.receiver != c.receiver || p.layer != d.layer || p.normal * c.normal < .985f)
                return false;
            const Vec delta = p.point - c.point;
            // In a deep spill the projected radius can span several metres
            // of hillside. A lower landing feeds a local pool rather than
            // returning its volume to the original point far uphill.
            if (!mark && !d.small && p.size > filmRadiusMetres * meter && std::abs(delta.z()) > .3f * meter)
                return false;
            // A stream can land anywhere in the existing pool, not just
            // at its centre. Merge flecks on contact with a neighbouring bead.
            const float local
                = p.extension.length2() > 0 && delta.length2() > .001f ? p.radiusAlong(delta / delta.length()) : p.size;
            const float width = mark ? .88f * (p.size + size) : .90f * local + .11f * std::min(size, local);
            if (delta.length2() > width * width || std::abs(delta * p.normal) > .003f * meter)
                return false;
            // Only mix liquid still free to spread on the same support.
            // Retinting a connected rivulet would rewrite its entire history.
            const bool different = p.material != d.material && *p.material != m;
            if (different
                && (!pool || d.small || !m.mixGroup || p.material->mixGroup != m.mixGroup || p.normal.z() < .99f
                    || pool->count || pool->turns || pool->heading.length2() > 0
                    || pool->outlet.lip.surface != Surface::None))
                return false;
            Hit check;
            if (delta.length2() > .001f
                && (!options.collision || supported(scene, p, c.point, check, 0, nullptr, packed) != FlowStop::Moving))
                return false;

            // Re-wet only the root. Existing downstream samples keep their age.
            // A speck falling into an older pool contributes mass without
            // re-igniting the entire surface layer.
            const bool refresh = !d.small || mark || c.volume >= .05 * p.volume;
            if (refresh)
                p.wetted = std::max(p.wetted, c.time);
            const float incomingDry = d.dryTime > 0 ? d.dryTime : m.dryTime;
            if (different)
                mixIn(*pool, d);
            else if (std::abs(p.effectiveDryTime() - incomingDry) > 1e-4f)
            {
                p.dryTime = blendDryTime(p.effectiveDryTime(), p.volume, incomingDry, c.volume);
                mNextDry = std::min(mNextDry, earliestExpiry(p, p.wetted));
            }
            addVolume(p, c, size, mark);
            if (mark)
                mWettings.push_back({ p, p.point, p.birth, 0, true, true });
            ++mCounters.merged;
            return true;
        };

        for (auto it = mPatches.rbegin(); it != mPatches.rend(); ++it)
        {
            if (!d.small && !packed && coalesce(scene, *it, d, size))
                return;
            if (merge(*it, &*it))
            {
                refresh(*it);
                if (!d.small)
                {
                    bool supplied = false;
                    for (unsigned i = 0; i <= it->branches; ++i)
                    {
                        auto& path = it->path(i);
                        if (path.outlet.lip.surface == Surface::None)
                            continue;
                        feed(*it, path, c.volume * path.share);
                        supplied = true;
                    }
                    if (!supplied && !it->turns && !it->count && it->stop == FlowStop::Rest)
                        startFlow(*it, c);
                }
                return;
            }
        }
        if (d.small)
        {
            // Only neighbours in a short impact history are merge candidates.
            const auto count = std::min<std::size_t>(mMarks.size(), 128);
            for (std::size_t i = 0; i < count; ++i)
                if (merge(mMarks[mMarks.size() - i - 1], nullptr))
                    return;
        }

        WetSpot spot{ c, reserveId(), c.emission, d.material, d.layer, d.seed, c.time, c.time, c.volume, size };
        spot.dryTime = d.dryTime > 0 ? d.dryTime : m.dryTime;
        mNextDry = std::min(mNextDry, earliestExpiry(spot, c.time));
        if (d.small)
        {
            if (mMarks.size() == Limits::marks)
            {
                ++mCounters.markLimit;
                ++mCounters.skippedMarks;
                discard(c.volume);
                return;
            }
            mMarks.push_back(spot);
            mWettings.push_back({ spot, spot.point, spot.birth, 0, true });
            mCounters.peakMarks = std::max(mCounters.peakMarks, unsigned(mMarks.size()));
            return;
        }

        if (mPatches.size() == Limits::patches)
        {
            ++mCounters.patchLimit;
            // A landing drop must not evict the film holding the next one.
            auto oldest = std::ranges::min_element(mPatches, {}, [](const SurfacePatch& patch) {
                return std::pair{ patch.draining(), patch.volume <= 0 ? -1. : patch.lastWet() };
            });
            if (oldest->draining() || (oldest->volume > 0 && mTime - oldest->lastWet() < .25))
            {
                discard(c.volume);
                return;
            }
            ++mCounters.evicted;
            ++mRetired;
            discard(oldest->volume);
            if (oldest != mPatches.end() - 1)
                *oldest = std::move(mPatches.back());
            mPatches.pop_back();
        }
        auto& p = mPatches.emplace_back();
        static_cast<WetSpot&>(p) = spot;
        if (pose)
        {
            p.pose = *pose;
            p.localOrigin = pose->rotation.inverse() * (p.point - pose->position);
            p.canTip = p.normal.z() > .85f;
        }
        // A fixed receiver only needs a local frame once, on creation.
        // A missing transform still permits flow on the world geometry.
        else if (p.surface == Surface::Static && p.receiver && p.normal.z() > .975f)
            p.pose = scene.supportPose(p).value_or(SupportPose{});
        mWettings.push_back({ spot, spot.point, spot.birth, 0, false });
        startFlow(p, c);
        mCounters.peakPatches = std::max(mCounters.peakPatches, unsigned(mPatches.size()));
    }

    void Simulation::advanceFilm(const SurfacePatch& pool, FlowPath& p, const Hit& next, float length, float width)
    {
        const Vec from = p.end();
        const float moved = p.mobile * std::min(1.f, length / (p.reach - p.distance));
        p.mobile -= moved;
        p.distance += length;
        mCounters.transferred += moved;
        const double last = p.count > p.foldStart ? p.trail[p.count - 1].wetted : p.arrival;
        const float dryTime = pool.effectiveDryTime();
        p.trail[p.count++]
            = { next.point, next.normal, p.velocity, dryTime, mTime, width, next.surface, next.receiver };
        p.trailDryAt = std::max(p.trailDryAt, mTime + dryTime);
        p.head = next;
        WetSpot spot{ next, pool.id, pool.emission, pool.material, pool.layer, pool.seed, last, mTime, moved, width };
        spot.dryTime = dryTime;
        mWettings.push_back({ spot, from, last, p.count, false, false, {}, p.branch });
        ++mCounters.flowSamples;
    }

    void Simulation::flow(const Scene& scene, const SurfacePatch& pool, FlowPath& p, float dt)
    {
        const auto& m = *pool.material;
        const float age = std::max(0.f, float(mTime - p.arrival));
        const float remaining = p.reach - p.distance;
        if (!options.collision || age >= std::min(maxFlowSeconds, pool.effectiveDryTime()) || p.mobile <= .01f
            || remaining < .05f)
        {
            stopFlow(p, FlowStop::Spent);
            return;
        }
        // Exponential relaxation towards the downhill terminal velocity. Do
        // not integrate in world-space floats until there is a resolvable step.
        const Vec n = p.endNormal();
        Vec downhill = tangent(Vec(0, 0, -1), n);
        const float grade = downhill.normalize();
        const float speed = m.flowSpeed * meter * (1 - .49f * m.viscosity) * (1 - .18f * m.adhesion);
        // A small pinned lateral variation follows the local tangent and
        // disappears entirely on a level surface or without gravity.
        const float phase = float(mix(pool.seed + p.branch * 0x7d35c5adu) & 255) * .02454f;
        const float drift = (.06f + .11f * m.adhesion) * std::sin(phase + 13.f * p.distance / meter)
            + .042f * std::sin(phase * 2 + 25.f * p.distance / meter);
        downhill += (n ^ downhill) * drift;
        downhill.normalize();
        const Vec target = grade > .021f ? downhill * (speed * std::min(1.f, std::sqrt(grade * m.gravity))) : Vec{};
        const float damping = 5.f + 8.f * m.viscosity;
        const float h = std::min(dt, float(mTime - p.arrival));
        if (h <= 0)
            return;
        const float t = -std::expm1(-h * damping);
        const Vec prev = tangent(p.velocity, n);
        p.displacement += target * h + (prev - target) * (t / damping);
        p.velocity = prev + (target - prev) * t;
        const bool atRest = p.velocity.length2() < .15f && target.length2() < .15f;
        const float spacing = std::clamp(p.reach / 22, .022f * meter, .078f * meter);
        if (atRest && p.displacement.length2() < .16f)
        {
            stopFlow(p, FlowStop::Rest);
            return;
        }

        for (unsigned i = 0; i < Limits::segments; ++i)
        {
            const float available = p.displacement.length();
            const float length = std::min(p.reach - p.distance, spacing);
            if (available < length && !atRest)
                return;
            if (p.count >= Limits::samples)
            {
                ++mCounters.flowLimit;
                stopFlow(p, FlowStop::Limit);
                return;
            }
            const float step = std::min(length, available);
            if (step < .05f)
            {
                stopFlow(p, atRest ? FlowStop::Rest : FlowStop::Spent);
                return;
            }
            const Vec from = p.end();
            const Vec movement = p.displacement * (step / available);
            Hit next;
            // Each step deposits the same fraction of the remaining mobile
            // volume as of the remaining distance. On an incline the film
            // narrows as it drains. Its footprint must also fit at the next
            // join, including very short runs with only a few samples.
            const float left = std::max(0.f, (p.reach - p.distance - step) / p.reach);
            const float flat
                = std::clamp(pool.size * std::sqrt(p.share) * (.15f + .11f * left), .01f * meter, .067f * meter);
            const float full = std::clamp(pool.size * std::sqrt(p.share) * .26f, .01f * meter, .067f * meter);
            const float drained = full * std::lerp(.18f, 1.f, left * left * (3.f - 2.f * left));
            const float spread = std::lerp(flat, drained, std::min(1.f, 2.f * grade * grade * m.gravity));
            const bool continuing = p.count > p.foldStart;
            const float width = continuing ? std::max(spread, .7f * p.trail[p.count - 1].size) : spread;
            const auto reason = supported(scene, p.head, from + movement, next, width, p.turns ? &p.crease : nullptr);
            if (reason != FlowStop::Moving)
            {
                if (reason != FlowStop::Limit)
                {
                    if (p.turns < Limits::turns)
                    {
                        const auto joint = bend(scene, p.head, movement / step, step + width, reason, next);
                        if (joint)
                        {
                            const float distance = (joint->face.point - from).length();
                            if (distance > available && !atRest && distance < p.reach - p.distance)
                                return;
                            if (distance <= available + .05f && distance < p.reach - p.distance)
                            {
                                if (!joint->outside || joint->face.normal.z() >= -.12f)
                                {
                                    turn(pool, p, *joint, width);
                                    return;
                                }
                            }
                        }
                        if (reason == FlowStop::Edge)
                            openEdge(scene, pool, p, movement / step, step, width);
                    }
                    ++mCounters.edges;
                }
                stopFlow(p, reason);
                return;
            }
            p.displacement = tangent(p.displacement - movement, next.normal);
            advanceFilm(pool, p, next, step, width);
            if (p.reach - p.distance < .05f || p.mobile <= .01f)
            {
                stopFlow(p, FlowStop::Spent);
                return;
            }
        }
        // A very long frame cannot defer an unbounded line of support work.
        if (p.displacement.length() > spacing)
        {
            ++mCounters.flowLimit;
            stopFlow(p, FlowStop::Limit);
        }
    }

    namespace
    {
        // Every flow probe on a rigid support is constrained to that same
        // receiver. Move the entire trail and any live outlet in one step.
        void carryFilm(SurfacePatch& p, const SupportPose& pose, const SupportMotion& change)
        {
            p.pose = pose;
            p.point = pose.position + pose.rotation * p.localOrigin;
            p.normal = change.rotation * p.normal;
            p.extension = change.rotation * p.extension;
            for (unsigned i = 0; i <= p.branches; ++i)
            {
                auto& f = p.path(i);
                f.heading = change.rotation * f.heading;
                f.velocity = change.rotation * f.velocity;
                f.displacement = change.rotation * f.displacement;
                change.carry(f.head);
                if (f.fold.surface != Surface::None)
                    change.carry(f.fold);
                if (f.crease.normal.length2() > 0)
                {
                    f.crease.point = change.point(f.crease.point);
                    f.crease.normal = change.rotation * f.crease.normal;
                }
                if (f.outlet.lip.surface != Surface::None)
                {
                    change.carry(f.outlet.lip);
                    f.outlet.outward = change.rotation * f.outlet.outward;
                }
                for (auto& sample : std::span(f.trail).first(f.count))
                {
                    sample.point = change.point(sample.point);
                    sample.normal = change.rotation * sample.normal;
                    sample.velocity = change.rotation * sample.velocity;
                }
            }
        }
    }

    void Simulation::withdraw(SurfacePatch& p, double amount)
    {
        p.volume -= amount;
        mCounters.deposited -= amount;
        for (unsigned i = 0; i <= p.branches; ++i)
        {
            auto& f = p.path(i);
            const float available = float(p.volume) * f.share;
            f.mobile = std::min(f.mobile, available);
            f.outlet.pending = std::min(f.outlet.pending, available);
            f.outlet.portion = std::min(f.outlet.portion, f.outlet.pending);
        }
        // Keep the original drying clock and thin all connected faces.
        refresh(p);
    }

    void Simulation::tip(SurfacePatch& p, const Vec& velocity)
    {
        const auto& m = *p.material;
        if (!p.canTip || m.gravity <= 0 || m.flowSpeed <= 0 || p.normal.z() > .92f)
            return;
        // A pool on a level lid may already be at rest when the owner
        // tilts it. Let the usual downhill probes find the new path.
        if (p.stop == FlowStop::Rest && p.distance < p.reach)
        {
            supply(p);
            p.stop = FlowStop::Moving;
        }
        if (p.normal.z() > .22f)
            return;
        p.canTip = false;
        // When the lid stands on end, the still-mobile bulk separates
        // once. Retain a wet film and debit only successful launches.
        const float amount = std::min(float(p.volume), 3000.f) * p.wetness(mTime) * (.8f - .5f * m.adhesion);
        if (!options.secondary || amount < 5)
            return;
        const auto seed = mix(p.seed ^ 0x7d35c5adu);
        Drop parent{ 0, p.emission, p.point, velocity, amount, radius(amount), p.material, seed, Kind::Drip, p.layer,
            false };
        parent.dryTime = p.effectiveDryTime();
        const Vec downhill = tangent(Vec(0, 0, -1), p.normal);
        const Vec slide = downhill * (meter * std::min(2.f, 2.5f * m.flowSpeed) * std::sqrt(m.gravity));
        Contact c{ p, p.emission, slide, amount, mTime, 0 };
        c.surfaceVelocity = limited(velocity, meter * 8.f);
        c.transient = true;
        float remaining = amount;
        shed(c, parent, detail(p.point, parent.size), remaining);
        const double released = double(amount) - remaining;
        if (released <= 0)
            return;
        withdraw(p, released);
        mCounters.tipped += released;
    }

    std::optional<SupportMotion> SupportMotion::between(
        Id receiver, const SupportPose& old, const std::optional<SupportPose>& next, float dt)
    {
        // Use the same discontinuity test for the sheet and the wet footprint.
        if (!next || next->scale != old.scale
            || !((next->position - old.position).length() < meter * std::min(.45f, .02f + 18 * dt)))
            return {};
        const auto rotation = old.rotation.inverse() * next->rotation;
        if (!(std::abs(rotation.w()) > .965))
            return {};
        return SupportMotion{ receiver, old.position, next->position, rotation };
    }

    void Simulation::expireSurfaces(double now)
    {
        mExpiryLayer = options.layerOverride;
        mNextDry = std::numeric_limits<double>::infinity();
        // Keep the footprint until the light fades, but release all of the
        // physical volume on its own clock. A refill cannot recover it.
        const auto retire = [&](WetSpot& p, double waterEnd, double visibleEnd) {
            if (now >= waterEnd && p.volume > 0)
                mCounters.dry(p);
            if (now >= visibleEnd)
            {
                ++mRetired;
                return true;
            }
            mNextDry = std::min(mNextDry, p.volume > 0 ? waterEnd : visibleEnd);
            return false;
        };
        std::erase_if(mPatches, [&](SurfacePatch& p) {
            if (retire(p, p.lastExpiry(Layer::None), p.lastExpiry(mExpiryLayer)))
                return true;
            if (p.volume <= 0)
                for (unsigned i = 0; i <= p.branches; ++i)
                {
                    auto& f = p.path(i);
                    f.outlet = {};
                    stopFlow(f, FlowStop::Spent);
                }
            return false;
        });
        std::erase_if(mMarks, [&](WetSpot& p) { return retire(p, p.expires(Layer::None), p.expires(mExpiryLayer)); });
    }

    void Simulation::updateSurfaces(const Scene& scene, float dt)
    {
        mWettings.clear();
        // Check before merging, releasing a pendant or publishing the frame.
        std::erase_if(mPatches, [&](SurfacePatch& p) {
            if (p.surface != Surface::Prop)
                return false;
            const auto pose = scene.supportPose(p);
            if (pose == p.pose)
                return false;
            if (const auto move = SupportMotion::between(p.receiver, p.pose, pose, dt))
            {
                if (std::ranges::find(mSupportMotions, p.receiver, &SupportMotion::receiver) == mSupportMotions.end())
                    mSupportMotions.push_back(*move);
                const Vec old = p.point;
                carryFilm(p, *pose, *move);
                tip(p, (p.point - old) / dt);
                return false;
            }
            mCounters.deposited -= p.volume;
            mCounters.disperse(p.volume, Loss::Removed);
            ++mCounters.dislodged;
            ++mRetired;
            return true;
        });
        // Turning off a long-lived overlay can make a previously scheduled
        // deadline obsolete, even if no new liquid has landed.
        const double beforeContacts = mDeposits.empty() ? mTime : mTime - dt;
        if (beforeContacts >= mNextDry || mExpiryLayer != options.layerOverride)
            expireSurfaces(beforeContacts);
        // Fresh primary deposits take precedence over specks.
        for (bool small : { false, true })
            for (const auto& d : mDeposits)
                if (d.small == small)
                    deposit(scene, d);
        mDeposits.clear();
        // A newly arrived short-lived splash can already have dried
        // during a long frame or when advancing a replay.
        if (mTime >= mNextDry)
            expireSurfaces(mTime);
        mBeads.clear();
        for (auto& p : mPatches)
        {
            p.mixture.reset();
            if (p.volume <= 0)
                continue;
            if (p.heading.length2() > 0 && p.normal.z() > .975f && p.size > p.searched * 1.15f)
            {
                if (spread(scene, p) || mTime - p.wetted > Limits::maxSurfaceDelay)
                {
                    p.searched = p.size;
                    p.searchedVolume = p.volume;
                }
            }
            else if (!p.turns && !p.branches && p.size > p.searched * 1.3f)
            {
                // A stream's first parcels can move away from the lip.
                // Recheck the root only on substantial growth and while its
                // footprint still contains the short in-plane trail.
                const bool growing = p.searched > 0 && p.normal.z() > .975f && p.surface != Surface::Terrain
                    && p.material->flowSpeed > 0 && p.distance < .75f * p.size
                    && (p.stop == FlowStop::Moving || p.stop == FlowStop::Rest || p.stop == FlowStop::Spent);
                if (growing)
                    supply(p);
                if (growing || (p.stop == FlowStop::Moving && !p.count))
                {
                    // A burst can exhaust all support rays in one frame.
                    // Retry only fresh roots, before the front has moved.
                    // No queue and no deferred work on established trails.
                    if (!spread(scene, p) && !p.count && mTime - p.birth < Limits::maxSurfaceDelay)
                        continue;
                    p.searched = p.size;
                    p.searchedVolume = p.volume;
                }
            }
            for (unsigned i = 0; i <= p.branches; ++i)
            {
                auto& f = p.path(i);
                if (f.stop == FlowStop::Moving)
                    flow(scene, p, f, dt);
                if (f.outlet.pending > 0)
                    drain(scene, p, f);
            }
        }
    }

    void Simulation::unload(float minX, float minY, float maxX, float maxY)
    {
        const auto inside
            = [=](const Vec& p) { return p.x() >= minX && p.x() < maxX && p.y() >= minY && p.y() < maxY; };
        const auto remove = [&](double volume) {
            ++mRetired;
            mCounters.deposited -= volume;
            mCounters.disperse(volume, Loss::Removed);
            return true;
        };
        std::erase_if(mSources, [&](const Source& s) { return inside(s.emission.position); });
        std::erase_if(mDrops, [&](const Drop& d) {
            if (!inside(d.position))
                return false;
            mCounters.disperse(d.volume, Loss::Removed);
            return true;
        });
        std::erase_if(mLinks, [&](const Link& l) { return !find(l.first) || !find(l.second); });
        std::erase_if(mCrowns, [&](const Crown& c) { return inside(c.point); });
        const auto spray = [&](const Spray& s) { return inside(s.position(mTime)); };
        std::erase_if(mFine, spray);
        std::erase_if(mMist, spray);
        std::erase_if(mContacts, [&](const Contact& c) { return inside(c.point); });
        std::erase_if(mTraces, [&](const Trace& t) { return inside(t.from) || inside(t.to); });
        std::erase_if(mDeposits, [&](const Deposit& d) { return inside(d.contact.point) && remove(d.contact.volume); });
        std::erase_if(mMarks, [&](const WetSpot& p) { return inside(p.point) && remove(p.volume); });
        std::erase_if(mCoatings, [&](const Coating& p) { return inside(p.point) && remove(p.volume); });
        std::erase_if(mPatches, [&](const SurfacePatch& p) {
            if (inside(p.point))
                return remove(p.volume);
            for (unsigned i = 0; i <= p.branches; ++i)
            {
                const auto& f = p.path(i);
                if ((f.fold.surface != Surface::None && inside(f.fold.point))
                    || (f.outlet.lip.surface != Surface::None && inside(f.outlet.lip.point)))
                    return remove(p.volume);
                for (const auto& sample : std::span(f.trail).first(f.count))
                    if (inside(sample.point))
                        return remove(p.volume);
            }
            return false;
        });
        const auto attached = [&](Id id) {
            return retained(id, false) || std::ranges::find(mCoatings, id, &Coating::id) != mCoatings.end();
        };
        std::erase_if(mBeads, [&](const Drop& d) { return !attached(d.id); });
        std::erase_if(mReleases, [&](const Release& r) { return !find(r.drop) || !attached(r.patch); });
    }
}
