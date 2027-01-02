#include "projection.hpp"

#include <cmath>
#include <limits>
#include <memory_resource>
#include <numbers>

#include <components/misc/constants.hpp>
#include <components/sceneutil/decalprojector.hpp>

namespace Liquid
{
    namespace
    {
        using Projector = SceneUtil::DecalProjector;
        constexpr float meter = Constants::UnitsPerMeter;
        constexpr float lift = .075f;
        constexpr double minAlignment = .72;

        bool wideTerrain(const Hit& hit, float extent)
        {
            return hit.surface == Surface::Terrain && extent > 2.f * meter;
        }

        double earliestExpiry(const WetSpot& p)
        {
            return p.wetted + p.effectiveDryTime();
        }

        bool same(const Wetting& a, const Wetting& b)
        {
            return a.spot.id == b.spot.id && a.index == b.index && a.branch == b.branch && a.folded() == b.folded();
        }

        double squaredDistance(const Area::Triangle& tri, const osg::Vec3d& centre)
        {
            const osg::Vec3d a(tri[0]), b(tri[1]), c(tri[2]);
            const auto w = Projector::closestWeights(centre, a, b, c);
            return (a + (b - a) * w.y() + (c - a) * w.z() - centre).length2();
        }

        // A simplified collision plane may run through a facing or baseboard.
        // Only look along the contact normal, on the struck mesh. Require a
        // surface at the ordinary support distance before following any relief.
        std::optional<osg::Vec3d> facing(
            std::span<const Area::Triangle> triangles, const osg::Vec3d& point, const osg::Vec3d& outward)
        {
            double front = -2.5;
            bool supported = false;
            std::optional<double> reverse;
            for (const auto& t : triangles)
            {
                const osg::Vec3d a(t[0]), b(t[1]), c(t[2]);
                const auto n = (b - a) ^ (c - a);
                const double alignment = n * outward;
                if (alignment == 0 || alignment * alignment < minAlignment * minAlignment * n.length2())
                    continue;
                const double height = ((a - point) * n) / alignment;
                if (height < -2.5 || height > .075 * meter || (supported && height <= front))
                    continue;
                if (squaredDistance(t, point + outward * height) > 1e-8)
                    continue;
                if (alignment < 0)
                {
                    // The projector supports double-sided panels. Preserve
                    // their nearest face, but never seek relief on the back.
                    if (std::abs(height) <= 2.5 && (!reverse || std::abs(height) < std::abs(*reverse)))
                        reverse = height;
                    continue;
                }
                supported |= height <= 2.5;
                front = std::max(front, height);
            }
            if (supported)
                return point + outward * front;
            if (reverse)
                return point + outward * reverse.value();
            return {};
        }
    }

    float terrainStretch(const Vec& offset, const Vec& normal)
    {
        const float dz = offset * normal;
        if (std::abs(dz) < .01f)
            return 1;
        const float length2 = offset.length2();
        return std::sqrt(length2 / std::max(1.e-6f, length2 - dz * dz));
    }

    bool FlowProfile::build(const SurfacePatch& patch, const Decal& root, double now)
    {
        if (!root.pool() || patch.fold.surface != Surface::None || root.drainage < .65f || !patch.count
            || root.radius() <= 0 || patch.id != root.wetting.spot.id)
            return false;
        const Vec side = root.normal ^ root.axis;
        const float radius = root.radius();
        float x = 0;
        unsigned written = 0;
        double previous = patch.birth;
        osg::Vec4f a(0, patch.trail.front().size / radius, 0, 0);
        for (unsigned i = 0; i < patch.count && written < samples; ++i)
        {
            const auto& hit = patch.trail[i];
            // A joined profile takes its fading from the root shader.
            // Independent or expired sections must use their own stamps.
            if (hit.dryTime > 0
                && (now >= hit.wetted + hit.dryTime
                    || std::abs(hit.dryTime - root.wetting.spot.effectiveDryTime()) > .01f))
                return false;
            const Vec v = hit.point - patch.point;
            const float next = v * root.axis / radius;
            const float lateral = v * side / radius;
            // A chart must be single-valued, coplanar and inside the
            // projected receiver. Never interpolate across a turn or a lip.
            if (next <= x + 1.e-4f || std::abs(lateral) > .69f || std::abs(v * root.normal) > .22f
                || hit.normal * root.normal < .987f)
            {
                if (x < 1.20f)
                    return false;
                break;
            }
            const auto transit = std::clamp(float(hit.wetted - previous), .008f, .36f);
            front = next;
            speed = (next - x) / transit;
            arrival = hit.wetted + transit;
            const osg::Vec4f b(lateral, hit.size / radius, float(hit.wetted - patch.birth), float(i + 1));
            while (written < samples)
            {
                const float along = reach * written / (samples - 1);
                if (along > next)
                    break;
                sections[written++] = a + (b - a) * ((along - x) / (next - x));
            }
            x = next;
            a = b;
            previous = hit.wetted;
        }
        std::fill(sections.begin() + written, sections.end(), a);
        return true;
    }

    bool Barriers::contains(const Vec& point) const
    {
        for (const auto& plane : active())
            if (plane.distance(osg::Vec3d(point)) < -.001)
                return false;
        return true;
    }

    void Barriers::add(const Hit& surface, const Hit& blocker)
    {
        // The probe intersects the partition above the receiver. Keep its
        // full plane so a slanted wall cuts the film at the actual joint.
        // Nearly parallel faces can be part of the same sloping surface.
        Vec normal = blocker.normal;
        if (normal.normalize() < .5f || std::abs(normal * surface.normal) > .93f)
            return;
        if (normal * (surface.point - blocker.point) < 0)
            normal = -normal;
        const osg::Vec3d origin(surface.point);
        const osg::Plane candidate(osg::Vec3d(normal), osg::Vec3d(blocker.point));
        unsigned farthest = 0;
        for (unsigned i = 0; i < count; ++i)
        {
            if (planes[i].getNormal() * candidate.getNormal() > .985)
            {
                if (candidate.distance(origin) < planes[i].distance(origin))
                    planes[i] = candidate;
                return;
            }
            if (planes[i].distance(origin) > planes[farthest].distance(origin))
                farthest = i;
        }
        if (count < planes.size())
            planes[count++] = candidate;
        else if (candidate.distance(origin) < planes[farthest].distance(origin))
            planes[farthest] = candidate;
    }

    bool Area::add(const Triangle& t, bool twoSided)
    {
        if (triangles.size() >= Limits::areaTriangles)
            return false;
        Vec n = (t[1] - t[0]) ^ (t[2] - t[0]);
        if (n.normalize() < 1e-5f)
            return true;
        const float side = n * hit.normal;
        if (side < .55f && (!twoSided || side > -.55f))
            return true;
        if (squaredDistance(t, hit.point) <= reach * reach * 2)
            triangles.push_back(t);
        return true;
    }

    bool Area::covers(const Vec& point, float margin) const
    {
        return std::ranges::any_of(
            primary(), [&](const auto& t) { return squaredDistance(t, point) < margin * margin; });
    }

    Projection::Projection()
    {
        mPending.reserve(Limits::projections);
        mDecals.reserve(Limits::decals);
        mPools.reserve((Limits::paths + 1) * Limits::patches);
        mVertices.reserve(Limits::decalVertices);
        mIndices.reserve(maxIndices);
        for (auto& region : mAreas)
            region.triangles.reserve(Limits::areaTriangles);
        mPositions.reserve(Limits::maxProjectTriangles * 3);
        mTriangles.reserve(Limits::maxProjectTriangles);
    }

    void Projection::measure(BufferUsage& bytes) const
    {
        bytes.add(true, mDecals, mPools, mVertices, mIndices, mPending);
        bytes.add(false, mPositions, mTriangles);
        bytes.reserved += mScratch.size();
        for (const auto& area : mAreas)
            bytes.add(false, area.triangles);
    }

    void Projection::clear()
    {
        mPending.clear();
        mDecals.clear();
        mPools.clear();
        mVertices.clear();
        mBounds.init();
        mIndices.clear();
        for (auto& area : mAreas)
            area.used = -1;
        mStats = {};
        mSampleCount = 0;
        mNextExpiry = 0;
        mMovedAt = -1;
        ++mRevision;
    }

    void Projection::invalidate(const Simulation& sim)
    {
        for (auto& area : mAreas)
            area.used = -1;
        retire(sim);
    }

    void Projection::resume(const Simulation& sim)
    {
        // Rebuild visible film from live samples, never by replaying the
        // source. Prioritise pools over trails and individual flecks. The
        // usual per-frame projection and queue limits still apply.
        clear();
        mMovedAt = sim.time();
        const auto queue = [&](const Wetting& e) {
            if (e.spot.expires(sim.options.layerOverride) > sim.time())
                enqueue(e, sim.time());
        };
        for (const auto& p : sim.patches())
            queue({ p, p.point, p.birth, 0, false });
        for (const auto& p : sim.patches())
        {
            for (unsigned k = 0; k <= p.branches; ++k)
            {
                const auto& f = p.path(k);
                const bool folded = f.fold.surface != Surface::None;
                if (folded)
                    queue(p.foldedSpot(false, k));
                Vec from = p.point;
                double start = p.birth;
                for (unsigned i = 0; i < f.count; ++i)
                {
                    if (mPending.size() == Limits::projections)
                        return;
                    if (folded && i == f.foldStart)
                    {
                        from = f.fold.point;
                        start = f.arrival;
                    }
                    const auto& t = f.trail[i];
                    WetSpot sample{ { t.surface, t.point, t.normal, t.receiver }, p.id, p.emission, p.material, p.layer,
                        p.seed, start, t.wetted, 0, t.size };
                    sample.dryTime = t.dryTime;
                    queue({ sample, from, start, i + 1, false, false, {}, k });
                    from = t.point;
                    start = t.wetted;
                }
            }
        }
        for (const auto& mark : sim.marks())
        {
            if (mPending.size() == Limits::projections)
                return;
            queue({ mark, mark.point, mark.birth, 0, true });
        }
    }

    void Projection::retire(const Simulation& sim)
    {
        if (sim.time() < mNextExpiry && sim.retired() == mRetired && mExpiryLayer == sim.options.layerOverride)
            return;
        mExpiryLayer = sim.options.layerOverride;
        const bool changed = sim.retired() != mRetired;
        mRetired = sim.retired();
        // A rigid prop may return at a different transform with the same
        // receiver id. Keep the much larger static working set warm.
        if (changed)
            for (auto& area : mAreas)
                if (area.hit.surface == Surface::Prop)
                    area.used = -1;
        mNextExpiry = std::numeric_limits<double>::infinity();
        auto expired = [&](const Wetting& e) {
            return e.spot.expires(mExpiryLayer) <= sim.time() || (changed && !sim.retained(e.spot.id, e.small));
        };
        std::erase_if(mPending, [&](const Request& r) { return expired(r.event); });
        // Compact all dead ranges in a single forward pass. No vertex updates
        // are needed between wettings: growth and fading use the shader clock.
        unsigned out = 0, indices = 0, count = 0;
        std::array<unsigned, Limits::decals> moved;
        for (auto& decal : mDecals)
        {
            auto& destination = moved[&decal - mDecals.data()];
            if (decal.reproject || expired(decal.wetting))
            {
                destination = Decal::none;
                continue;
            }
            destination = count;
            mNextExpiry = std::min(mNextExpiry, decal.wetting.spot.expires(mExpiryLayer));
            if (decal.first != out)
            {
                std::move(mVertices.begin() + decal.first, mVertices.begin() + decal.first + decal.count,
                    mVertices.begin() + out);
                std::move(mIndices.begin() + decal.firstIndex, mIndices.begin() + decal.firstIndex + decal.indexCount,
                    mIndices.begin() + indices);
            }
            decal.first = out;
            decal.firstIndex = indices;
            out += decal.count;
            indices += decal.indexCount;
            if (&decal != &mDecals[count])
                mDecals[count] = std::move(decal);
            ++count;
        }
        if (out != mVertices.size())
        {
            mVertices.resize(out);
            mBounds.init();
            for (const auto& v : mVertices)
                mBounds.expandBy(v.position);
            mIndices.resize(indices);
            mDecals.resize(count);
            mPools.clear();
            ++mRevision;
            for (auto& d : mDecals)
            {
                // Compaction can move both vertex and neighbour indices.
                d.revision = mRevision;
                if (d.pool())
                    mPools.push_back(&d - mDecals.data());
                for (auto& c : d.covers)
                    if (c.index != Decal::none)
                    {
                        c.index = moved[c.index];
                        if (c.index == Decal::none)
                            c = {};
                    }
                if (d.covers[0].index == Decal::none)
                    std::swap(d.covers[0], d.covers[1]);
            }
        }
    }

    void Projection::link(unsigned index)
    {
        // Only a new or growing pool can cover an existing footprint.
        // Specks and trail segments check the short list of pools once.
        auto& a = mDecals[index];
        const auto visit = [&](unsigned other) {
            auto& b = mDecals[other];
            const auto& x = a.wetting.spot;
            const auto& y = b.wetting.spot;
            if (index == other || x.surface != y.surface || x.layer != y.layer)
                return;
            const Vec offset = b.centre - a.centre;
            const float distance2 = offset.length2();
            const float reach = (a.majorRadius() + b.majorRadius()) * 1.22f + a.halfLength + b.halfLength;
            if (distance2 > reach * reach || a.normal * b.normal < .965f || !a.barriers.contains(b.centre)
                || !b.barriers.contains(a.centre) || (x.material != y.material && *x.material != *y.material)
                || std::abs(x.effectiveDryTime() - y.effectiveDryTime()) > .05f)
                return;
            // Separate parallel faces, while allowing a change of slope
            // across a land triangle boundary.
            const float tolerance = .002f * meter + std::abs((a.normal - b.normal) * offset);
            if (std::abs(a.normal * offset) > tolerance || std::abs(b.normal * offset) > tolerance)
                return;
            const float distance = std::sqrt(distance2);
            const auto add = [&](Decal& to, unsigned source) {
                const auto& pool = mDecals[source];
                if (!pool.pool())
                    return;
                // A pool on another object can only cover this stamp if the
                // clipper actually reached that object along a welded edge.
                const auto receiver = to.wetting.spot.receiver;
                if (receiver != pool.wetting.spot.receiver
                    && (!receiver || std::ranges::find(pool.neighbours, receiver) == pool.neighbours.end()))
                    return;
                to.revision = mRevision;
                // A channel blends into the coordinates of its own impact
                // film. Keep that in slot zero, even as a neighbour spreads.
                const bool parent = to.wetting.index && to.wetting.spot.id == pool.wetting.spot.id
                    && to.wetting.branch == pool.wetting.branch;
                const float margin = parent ? std::numeric_limits<float>::infinity() : pool.majorRadius() - distance;
                auto& c = to.covers;
                if (c[0].index == source)
                    c[0].margin = margin;
                else if (margin > c[1].margin)
                    c[1] = { source, margin };
                if (c[0].margin < c[1].margin)
                    std::swap(c[0], c[1]);
            };
            add(a, other);
            add(b, index);
        };
        if (a.pool())
        {
            for (unsigned i = 0; i < mDecals.size(); ++i)
                visit(i);
        }
        else
            for (auto i : mPools)
                visit(i);
    }

    void Projection::enqueue(const Wetting& e, double now)
    {
        if (e.refresh)
        {
            // A sustained jet refreshes the same clipped footprint. Its
            // irregular boundary grows in UV space within a reserved margin.
            for (auto& d : mDecals)
                if (same(d.wetting, e))
                {
                    if (d.pool() && e.spot.size > d.scale * .82f)
                    {
                        // A new bulk landing on a small wet spot can exceed
                        // the original mesh. Keep its owner and local clocks.
                        d.reproject = true;
                        mNextExpiry = 0;
                        break;
                    }
                    const bool mixed = e.spot.material != d.wetting.spot.material
                        || std::abs(e.spot.effectiveDryTime() - d.wetting.spot.effectiveDryTime()) > .01f;
                    if (mixed
                        || e.spot.wetted - d.wetting.spot.wetted > std::min(.06f, e.spot.material->layerLife * .25f)
                        || e.spot.size > d.wetting.spot.size * 1.08f || e.spot.volume < d.wetting.spot.volume)
                    {
                        const float previous = d.radius();
                        d.wetting = e;
                        d.revision = ++mRevision;
                        mNextExpiry = std::min(mNextExpiry, earliestExpiry(e.spot));
                        const unsigned index = &d - mDecals.data();
                        if (mixed)
                        {
                            // Old neighbours no longer have the same tint.
                            // Remove both directions before matching again.
                            d.covers = {};
                            for (auto& other : mDecals)
                            {
                                for (auto& mask : other.covers)
                                    if (mask.index == index)
                                    {
                                        mask = {};
                                        other.revision = mRevision;
                                    }
                                if (other.covers[0].index == Decal::none)
                                    std::swap(other.covers[0], other.covers[1]);
                            }
                        }
                        if (d.pool() && (mixed || d.radius() > previous))
                            link(index);
                    }
                    ++mStats.merged;
                    return;
                }
            for (auto& r : mPending)
                if (same(r.event, e))
                {
                    r.event = e;
                    return;
                }
        }
        if (mPending.size() >= Limits::projections)
        {
            ++mStats.queueLimit;
            if (!e.small)
                for (auto& r : mPending)
                    if (r.event.small)
                    {
                        r = { e, now };
                        return;
                    }
            return;
        }
        mPending.push_back({ e, now });
        mStats.peakQueued = std::max(mStats.peakQueued, unsigned(mPending.size()));
    }

    Area* Projection::region(const Hit& hit, float size, double now, Collector& collector)
    {
        Area* oldest = &mAreas.front();
        for (auto& a : mAreas)
        {
            if (a.used < oldest->used)
                oldest = &a;
            if (a.used < 0 || a.triangles.empty() || now - a.used > 1 || a.hit.surface != hit.surface
                || a.hit.receiver != hit.receiver || a.hit.normal * hit.normal < .94f || a.reach < size)
                continue;
            const Vec offset = hit.point - a.hit.point;
            if (std::abs(offset * hit.normal) > 2 || offset.length2() > (a.reach - size) * (a.reach - size))
                continue;
            if (!a.barriers.contains(hit.point) || !a.covers(hit.point, 2.5f))
                continue;
            ++mStats.cached;
            a.used = now;
            return &a;
        }
        const unsigned slots = wideTerrain(hit, size) ? Limits::wideArea : 1;
        if (mStats.areaWork + slots > Limits::areasPerFrame)
        {
            ++mStats.areaLimit;
            return nullptr;
        }
        mStats.areaWork += slots;
        ++mStats.areas;
        oldest->hit = hit;
        oldest->type = Area::Type::Mesh;
        oldest->reach = std::max(.4f * meter, size * 1.25f);
        // A queue of adjacent pools should not gather the same floor
        // triangles four times per frame. Leave room for nearby roots on
        // stable surfaces. The receiver, barrier, normal and triangle
        // coverage checks above still apply to every cached projection.
        const bool shared
            = hit.surface == Surface::Terrain || (hit.surface == Surface::Static && hit.normal.z() >= .99f);
        if (shared && size > .5f * meter && mPending.size() > Limits::areasPerFrame)
            oldest->reach = std::max(oldest->reach, 1.5f * meter);
        oldest->triangles.clear();
        oldest->neighbours = {};
        oldest->barriers.count = 0;
        oldest->used = now;
        collector.collect(*oldest);
        // Never reconstruct a decal from physics probes alone. Hulls can
        // close a visible gap or extend well beyond the rendered surface.
        if (!oldest->covers(hit.point, 2.5f))
        {
            oldest->triangles.clear();
            oldest->type = Area::Type::Unavailable;
        }
        mStats.collected += oldest->triangles.size();
        if (oldest->triangles.size() == Limits::areaTriangles)
            ++mStats.triangleLimit;
        return oldest;
    }

    void Projection::join(const Decal& a, const Decal& b)
    {
        // Only slide common boundary vertices, preserving the unwrapped UVs.
        // The depth bias moves the crease even when the meshes match exactly.
        const float cosine = a.normal * b.normal;
        if (std::abs(cosine) >= .96f)
            return;
        const Vec adjust = (b.normal - a.normal * cosine) / (1 - cosine * cosine);
        const Vec bisector = (a.normal + b.normal) / (1 + cosine);
        const Vec bias = bisector * lift;
        // Two recessed skins can meet just past a thin partition's
        // reverse face. Keep the shared edge slightly inside the wet
        // corner. Only use space both collision skins actually leave.
        const float recess
            = std::min((a.wetting.spot.point - a.centre) * a.normal, (b.wetting.spot.point - b.centre) * b.normal);
        const Vec clearance = bisector * std::clamp(.5f * recess, 0.f, 2 * lift);
        const auto covered = [&](const Decal& face, const Vec& point) {
            const auto& hit = face.wetting.spot;
            return std::ranges::any_of(mAreas, [&](const Area& region) {
                return region.used >= 0 && region.hit.surface == hit.surface && region.hit.receiver == hit.receiver
                    && region.hit.normal * hit.normal > .98f && region.covers(point, .045f);
            });
        };
        for (auto& vertex : std::span(mVertices).subspan(a.first, a.count))
        {
            const float gap = (vertex.position - b.centre) * b.normal;
            Vec joint = vertex.position - adjust * gap;
            if (std::abs(gap - lift * (cosine - 1)) >= .04f)
            {
                // The physics partition can stand slightly proud of the
                // rendered wall. Only extend a cut made at that partition,
                // and only if both real skins reach the visible intersection.
                const Vec foot = vertex.position - a.normal * lift;
                if (std::abs((foot - b.wetting.spot.point) * b.wetting.spot.normal) > .04f
                    || (joint - vertex.position).length2() > 1.f || !covered(a, joint - bias)
                    || !covered(b, joint - bias))
                    continue;
                joint += clearance;
            }
            if (a.pivotOffset)
                vertex.pivotOffset += joint - vertex.position;
            vertex.position = joint;
            mBounds.expandBy(vertex.position);
        }
    }

    void Projection::project(
        const Area& area, const Wetting& e, const Vec& centre, float scale, float halfLength, unsigned slots)
    {
        const auto& spot = e.spot;
        if (mDecals.size() >= Limits::decals)
        {
            ++mStats.decalLimit;
            return;
        }
        // Cut the shared receiver down before building the projector's welded
        // topology. A large paged mesh can never enter this operation directly.
        mPositions.clear();
        mTriangles.clear();
        const auto skin = spot.surface != Surface::Terrain ? facing(area.primary(), centre, spot.normal) : std::nullopt;
        const auto contact = skin.value_or(osg::Vec3d(centre));
        std::array<unsigned, Limits::maxProjectTriangles> owners;
        unsigned part = 0;
        const bool terrainPool = spot.surface == Surface::Terrain && !e.index && !e.small;
        const float reach2
            = terrainPool ? scale * scale + 4 : (scale + halfLength) * (scale + halfLength) + scale * scale + 4;
        for (const auto& t : area.triangles)
        {
            if (part < area.neighbours.size() && area.neighbours[part].receiver
                && area.neighbours[part].first == &t - area.triangles.data())
                ++part;
            // The projector traverses connected edges, including bends in
            // a single mesh. Between objects accept only a flat continuation.
            if (part && (!skin || std::ranges::any_of(t, [&](const Vec& p) {
                    return std::abs((osg::Vec3d(p) - contact) * osg::Vec3d(spot.normal)) > .035;
                })))
                continue;
            if (squaredDistance(t, contact) > reach2)
                continue;
            if (mTriangles.size() == Limits::projectTriangles * slots)
            {
                ++mStats.triangleLimit;
                break;
            }
            const unsigned k = mPositions.size();
            owners[mTriangles.size()] = part;
            mPositions.insert(mPositions.end(), t.begin(), t.end());
            mTriangles.push_back({ k, k + 1, k + 2 });
        }
        const Vec original = e.folded() ? e.foldNormal : spot.normal;
        const Vec side = perpendicular(original);
        const float rotation = float(spot.seed % 1024) * .006135923f;
        Vec tangent
            = e.index ? spot.point - e.from : side * std::cos(rotation) + (original ^ side) * std::sin(rotation);
        float drainage = 0;
        if (!e.index && !e.small)
        {
            const auto& m = *spot.material;
            Vec down = original * original.z() - Vec(0, 0, 1);
            const float grade = down.normalize();
            // Small slopes still show the radial impact pattern. On a
            // wall the thinner film below the hit feeds the main rivulet.
            const float weight = std::clamp((grade - .17f) / .62f, 0.f, 1.f);
            drainage = weight * weight * (3.f - 2.f * weight) * std::min(1.f, m.gravity)
                * std::min(1.f, m.flowSpeed * 6.f) * std::min(1.f, m.flowLength * 5.f);
            if (drainage > 0)
                tangent = down;
            else if (spot.extension.length2() > 0)
            {
                tangent = spot.extension;
                tangent.normalize();
            }
        }
        // The second projection is anchored inside the neighbouring face.
        // Its virtual origin lies across the hinge, so both sides evaluate
        // the very same footprint, with matching growth, age and UVs.
        std::array<osg::Plane, 3> cuts;
        auto planes = area.barriers.active();
        Vec shift;
        Decal* parent = nullptr;
        if (e.folded())
        {
            const auto prior = std::ranges::find_if(mPools,
                [&](unsigned i) { return mDecals[i].wetting.spot.id == spot.id && !mDecals[i].wetting.folded(); });
            if (prior == mPools.end())
            {
                ++mStats.skipped;
                return;
            }
            parent = &mDecals[*prior];
            tangent = transport(tangent, original, spot.normal);
            shift = transport(e.from - spot.point, original, spot.normal) + (spot.point - centre);
            std::ranges::copy(planes, cuts.begin());
            const auto inside = (e.from - spot.point) * spot.normal >= 0 ? original : -original;
            cuts[planes.size()] = osg::Plane(osg::Vec3d(inside), osg::Vec3d(spot.point));
            planes = std::span(cuts).first(planes.size() + 1);
        }
        const float extent = scale + halfLength;
        // Recycle the same arena for each stamp. Its capacity covers a
        // widest patch including both extra boundary planes. Larger STL
        // nodes can fall back to the default resource.
        std::pmr::monotonic_buffer_resource scratch(mScratch.data(), mScratch.size());
        // A sphere on a lip can see both the top and the end face at
        // zero distance. Prefer the verified skin over triangle order.
        // Without that evidence keep the nearest face as an occluder.
        // LAND is a continuous height field. A shallow clipping box slices
        // straight across the wetted area at a ridge. Follow its connected
        // triangles and bound the footprint by 3D distance instead.
        const float depth = terrainPool ? scale : std::clamp(scale * .33f, .4f, 4.f);
        const auto clip = Projector::project(mPositions, mTriangles, contact, spot.normal, tangent, extent * 2,
            scale * 2, depth, 2.5, false, planes, &scratch, skin ? minAlignment : Projector::defaultSeedAlignment);
        const double offset = clip.vertices.empty() ? clip.distance : (clip.point - osg::Vec3d(centre)).length();
        auto& sample = mSamples[mSampleCount++];
        sample = { spot.emission, spot.id, e.index, spot, area.type, unsigned(area.triangles.size()),
            unsigned(mTriangles.size()), 0, float(offset), float(clip.normal * spot.normal) };
        if (clip.vertices.empty() || clip.normal * spot.normal < minAlignment)
        {
            ++mStats.skipped;
            return;
        }
        Vec axis = tangent - Vec(clip.normal) * float(clip.normal * osg::Vec3d(tangent));
        axis.normalize();
        const osg::Vec2f offsetUV(shift * axis, shift * (Vec(clip.normal) ^ axis));
        const unsigned first = mVertices.size(), firstIndex = mIndices.size();
        if (clip.vertices.size() > Limits::verticesPerStamp * slots || firstIndex + clip.vertices.size() > maxIndices)
        {
            ++mStats.vertexLimit;
            return;
        }
        // The clipped fan for each receiver face is contiguous. Accumulate
        // that face only once at a shared vertex, irrespective of how many
        // triangles the clipper produced. Never weld a sharp corner.
        std::array<unsigned, Limits::verticesPerStamp * Limits::wideProjection> lastFace;
        std::array<Id, Area::maxNeighbours> reached{};
        for (const auto& v : clip.vertices)
        {
            if (const unsigned owner = owners[v.indices[0] / 3])
                reached[owner - 1] = area.neighbours[owner - 1].receiver;
            const auto& a = mPositions[v.indices[0]];
            const auto& b = mPositions[v.indices[1]];
            const auto& c = mPositions[v.indices[2]];
            osg::Vec3d n = (b - a) ^ (c - a);
            n.normalize();
            const bool reverse = n * clip.normal < 0;
            if (reverse)
                n = -n;
            const Vec p = a + (b - a) * v.weights.y() + (c - a) * v.weights.z() + clip.normal * double(lift);
            auto uv = osg::Vec2f((2 * v.uv.x() - 1) * extent, (2 * v.uv.y() - 1) * scale) - offsetUV;
            if (terrainPool)
                uv *= terrainStretch(p - Vec(clip.point + clip.normal * double(lift)) - shift, Vec(clip.normal));
            const auto existing = std::find_if(mVertices.begin() + first, mVertices.end(), [&](const DecalVertex& d) {
                return (d.uv - uv).length2() < 1.e-8f && (d.position - p).length2() < 1.e-6f
                    && d.normal * Vec(n) > .82f * d.normal.length();
            });
            const unsigned relative = (existing - mVertices.begin()) - first;
            if (existing == mVertices.end())
            {
                if (mVertices.size() >= Limits::decalVertices)
                {
                    mVertices.resize(first);
                    mIndices.resize(firstIndex);
                    ++mStats.vertexLimit;
                    return;
                }
                mVertices.push_back({ p, Vec(n), uv });
            }
            else if (lastFace[relative] != v.indices[0])
                existing->normal += Vec(n);
            lastFace[relative] = v.indices[0];
            mIndices.push_back(static_cast<unsigned short>(relative));
            // Even a two-sided receiver is only wet on the struck side.
            if (reverse && mIndices.size() % 3 == 0)
                std::iter_swap(mIndices.end() - 2, mIndices.end() - 1);
        }
        for (auto j = first; j < mVertices.size(); ++j)
        {
            mVertices[j].normal.normalize();
            mBounds.expandBy(mVertices[j].position);
        }
        const unsigned index = mDecals.size();
        Decal decal{ e, scale, halfLength, first, unsigned(mVertices.size()) - first, firstIndex,
            unsigned(mIndices.size()) - firstIndex, Vec(clip.point + clip.normal * double(lift)) + shift,
            Vec(clip.normal), axis, axis, axis };
        decal.drainage = drainage;
        decal.neighbours = reached;
        decal.barriers = area.barriers;
        decal.revision = ++mRevision;
        if (e.index > 1)
            for (auto it = mDecals.rbegin(); it != mDecals.rend(); ++it)
                if (it->wetting.spot.id == spot.id && it->wetting.branch == e.branch && it->wetting.index == e.index - 1
                    && it->wetting.spot.point == e.from)
                {
                    Vec join = it->axis + axis;
                    const bool crease = it->normal * decal.normal < .965f;
                    if (crease || join.normalize() > 1.f)
                    {
                        it->continued = true;
                        it->revision = mRevision;
                        if (crease)
                            parent = &*it;
                        else
                            it->endPlane = decal.startPlane = join;
                        decal.startWidth = it->radius() / decal.radius();
                    }
                    break;
                }
        if (parent)
        {
            join(*parent, decal);
            join(decal, *parent);
            parent->revision = mRevision;
            // At a box corner the two side sheets meet each other too.
            // Joining each one only to the top leaves a depth-bias-wide
            // slit down the vertical edge. Keep distinct receivers apart.
            if (e.folded() && e.branch)
                for (const auto i : mPools)
                {
                    auto& sideSheet = mDecals[i];
                    const auto& prior = sideSheet.wetting;
                    if (!prior.folded() || prior.spot.id != spot.id || prior.spot.receiver != spot.receiver)
                        continue;
                    join(sideSheet, decal);
                    join(decal, sideSheet);
                    sideSheet.revision = mRevision;
                }
        }
        sample.vertices = unsigned(mIndices.size()) - firstIndex;
        mDecals.push_back(std::move(decal));
        link(index);
        if (mDecals.back().pool())
            mPools.push_back(index);
        ++mStats.projected;
        mNextExpiry = std::min(mNextExpiry, earliestExpiry(spot));
        mStats.peakDecals = std::max(mStats.peakDecals, unsigned(mDecals.size()));
        mStats.peakVertices = std::max(mStats.peakVertices, unsigned(mVertices.size()));
        mStats.peakIndices = std::max(mStats.peakIndices, unsigned(mIndices.size()));
    }

    void Projection::carryFilm(std::span<const SupportMotion> motions)
    {
        const auto motion = [&](const Hit& hit) -> const SupportMotion* {
            if (hit.surface != Surface::Prop)
                return nullptr;
            const auto it = std::ranges::find(motions, hit.receiver, &SupportMotion::receiver);
            return it == motions.end() ? nullptr : &*it;
        };
        const auto move = [](Wetting& event, const SupportMotion& m) {
            m.carry(event.spot);
            event.spot.extension = m.rotation * event.spot.extension;
            event.from = m.point(event.from);
            event.foldNormal = m.rotation * event.foldNormal;
        };
        for (auto& area : mAreas)
            if (area.used >= 0 && motion(area.hit))
                area.used = -1;
        for (auto& r : mPending)
            if (const auto* m = motion(r.event.spot))
                move(r.event, *m);
        bool moved = false;
        for (auto& d : mDecals)
        {
            const auto* m = motion(d.wetting.spot);
            if (!m)
                continue;
            // A prop projection contains only faces from the prop itself.
            // Preserve its exact clipped silhouette and UVs, including joins.
            move(d.wetting, *m);
            const bool attached = d.pivotOffset.has_value();
            d.pivotOffset = m->rotation * d.pivotOffset.value_or(d.centre - m->from);
            d.centre = m->to + *d.pivotOffset;
            d.normal = m->rotation * d.normal;
            d.axis = m->rotation * d.axis;
            d.startPlane = m->rotation * d.startPlane;
            d.endPlane = m->rotation * d.endPlane;
            for (auto& v : std::span(mVertices).subspan(d.first, d.count))
            {
                v.pivotOffset = m->rotation * (attached ? v.pivotOffset : v.position - m->from);
                v.position = m->to + v.pivotOffset;
                v.normal = m->rotation * v.normal;
            }
            d.revision = ++mRevision;
            moved = true;
        }
        if (moved)
        {
            mBounds.init();
            for (const auto& v : mVertices)
                mBounds.expandBy(v.position);
        }
    }

    void Projection::update(const Simulation& sim, Collector& collector)
    {
        mStats.areas = mStats.cached = mStats.collected = mStats.projected = 0;
        mStats.areaWork = mStats.projectionWork = 0;
        mSampleCount = 0;
        const double now = sim.time();
        retire(sim);
        if (!sim.supportMotions().empty() && mMovedAt != now)
        {
            carryFilm(sim.supportMotions());
            mMovedAt = now;
        }
        for (const auto& e : sim.wettings())
            enqueue(e, now);
        if (mNextExpiry <= now)
            retire(sim);

        for (bool small : { false, true })
        {
            for (auto& r : mPending)
            {
                const auto& e = r.event;
                if (e.small != small)
                    continue;
                if (now - r.queued > Limits::maxSurfaceDelay || now >= e.spot.expires(sim.options.layerOverride))
                {
                    ++mStats.stale;
                    r.queued = -1;
                    continue;
                }
                if (mStats.projectionWork == Limits::projectPerFrame)
                    continue;
                Vec centre = (e.spot.point + e.from) * .5f;
                const float halfLength = e.index ? (e.spot.point - e.from).length() * .5f : 0;
                if (e.folded())
                {
                    Vec direction = transport(e.spot.point - e.from, e.foldNormal, e.spot.normal);
                    direction.normalize();
                    centre = e.spot.point + direction * (.004f * meter);
                }
                // Reserve growth for roots. A long-running stream can keep
                // using one projection even when it started as a tiny parcel.
                const float scale
                    = !e.index && !small ? std::max(.56f * meter, 1.23f * e.spot.size) : e.spot.size * 1.55f;
                const unsigned slots = wideTerrain(e.spot, scale + halfLength) ? Limits::wideProjection : 1;
                if (mStats.projectionWork + slots > Limits::projectPerFrame)
                    continue;
                const auto* regionData = region(
                    { e.spot.surface, centre, e.spot.normal, e.spot.receiver }, scale + halfLength, now, collector);
                if (!regionData)
                    continue;
                mStats.projectionWork += slots;
                project(*regionData, e, centre, scale, halfLength, slots);
                r.queued = -1;
            }
        }
        std::erase_if(mPending, [](const Request& r) { return r.queued < 0; });
        mStats.queued = mPending.size();
        mStats.oldest = 0;
        for (const auto& r : mPending)
            mStats.oldest = std::max(mStats.oldest, now - r.queued);
    }
}
