#include "projection.hpp"

#include <cmath>
#include <limits>
#include <numbers>

#include <components/misc/constants.hpp>
#include <components/sceneutil/decalprojector.hpp>

namespace Liquid
{
    namespace
    {
        using Projector = SceneUtil::DecalProjector;
        constexpr float meter = Constants::UnitsPerMeter;
        constexpr double maxWait = .14;

        double expiry(const WetSpot& p)
        {
            return p.wetted + std::max(p.material->dryTime, p.material->layerLife);
        }

        bool same(const Wetting& a, const Wetting& b)
        {
            return a.spot.id == b.spot.id && a.index == b.index;
        }

        double squaredDistance(const Area::Triangle& tri, const osg::Vec3d& centre)
        {
            const osg::Vec3d a(tri[0]), b(tri[1]), c(tri[2]);
            const auto w = Projector::closestWeights(centre, a, b, c);
            return (a + (b - a) * w.y() + (c - a) * w.z() - centre).length2();
        }
    }

    bool Area::add(const Triangle& t)
    {
        if (triangles.size() >= Limits::areaTriangles)
            return false;
        Vec n = (t[1] - t[0]) ^ (t[2] - t[0]);
        if (n.normalize() < 1e-5f || std::abs(n * hit.normal) < .55f)
            return true;
        if (squaredDistance(t, hit.point) <= reach * reach * 2)
            triangles.push_back(t);
        return true;
    }

    bool Area::covers(const Vec& point, float margin) const
    {
        return std::ranges::any_of(
            triangles, [&](const auto& t) { return squaredDistance(t, point) < margin * margin; });
    }

    void Area::sampleSurface(Simulation& simulation, const Scene& scene)
    {
        // A regular grid can miss an entire narrow pillar between columns.
        // Grow spokes from the confirmed centre and stop each independently
        // on the first unsupported interval. Never span a missing spoke.
        type = Type::Grid;
        triangles.clear();
        constexpr unsigned sides = 12;
        std::array<Vec, sides> edge;
        std::array<bool, sides> valid{};
        const Vec side = perpendicular(hit.normal), up = hit.normal ^ side;
        const Vec lift = hit.normal * 2.3f;
        for (unsigned i = 0; i < sides; ++i)
        {
            const float angle = i * (2 * std::numbers::pi_v<float> / sides);
            const Vec step = (side * std::cos(angle) + up * std::sin(angle)) * reach;
            float previous = 0;
            const auto probe = [&](float f) {
                const Vec p = hit.point + step * f;
                if (!scene.active(p) || simulation.counters().rays >= Limits::rays)
                    return false;
                const auto local = simulation.cast(scene, p + lift, p - lift, 0, true);
                if (local.surface != hit.surface || local.receiver != hit.receiver || local.normal * hit.normal < .94f)
                    return false;
                edge[i] = local.point;
                valid[i] = true;
                previous = f;
                return true;
            };
            for (float f : { .125f, .43f, 1.f })
                if (!probe(f))
                {
                    probe((previous + f) * .5f);
                    break;
                }
        }
        for (unsigned i = 0; i < sides; ++i)
        {
            const unsigned next = (i + 1) % sides;
            if (valid[i] && valid[next])
                add({ hit.point, edge[i], edge[next] });
        }
    }

    Projection::Projection()
    {
        mPending.reserve(Limits::projections);
        mDecals.reserve(Limits::decals);
        mVertices.reserve(Limits::decalVertices);
        mIndices.reserve(maxIndices);
        for (auto& region : mAreas)
            region.triangles.reserve(Limits::areaTriangles);
        mPositions.reserve(Limits::projectTriangles * 3);
        mTriangles.reserve(Limits::projectTriangles);
    }

    void Projection::clear()
    {
        mPending.clear();
        mDecals.clear();
        mVertices.clear();
        mIndices.clear();
        for (auto& area : mAreas)
            area.used = -1;
        mStats = {};
        mSampleCount = 0;
        mNextExpiry = 0;
        ++mRevision;
    }

    void Projection::invalidate(const Simulation& sim)
    {
        for (auto& area : mAreas)
            area.used = -1;
        retire(sim);
    }

    void Projection::retire(const Simulation& sim)
    {
        if (sim.time() < mNextExpiry && sim.retired() == mRetired)
            return;
        const bool changed = sim.retired() != mRetired;
        mRetired = sim.retired();
        mNextExpiry = std::numeric_limits<double>::infinity();
        auto expired = [&](const Wetting& e) {
            return expiry(e.spot) <= sim.time() || (changed && !sim.retained(e.spot.id, e.small));
        };
        std::erase_if(mPending, [&](const Request& r) { return expired(r.event); });
        // Compact all dead ranges in a single forward pass. No vertex updates
        // are needed between wettings: growth and fading use the shader clock.
        unsigned out = 0, indices = 0, count = 0;
        for (auto& decal : mDecals)
        {
            if (expired(decal.wetting))
                continue;
            mNextExpiry = std::min(mNextExpiry, expiry(decal.wetting.spot));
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
            mIndices.resize(indices);
            mDecals.resize(count);
            ++mRevision;
        }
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
                    if (e.spot.wetted - d.wetting.spot.wetted > std::min(.06f, e.spot.material->layerLife * .25f)
                        || e.spot.size > d.wetting.spot.size * 1.08f)
                    {
                        d.wetting = e;
                        ++mRevision;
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
            if (a.type == Area::Type::Grid && !a.covers(hit.point, .36f))
                continue;
            ++mStats.cached;
            a.used = now;
            return &a;
        }
        if (mStats.areas == Limits::areasPerFrame)
        {
            ++mStats.areaLimit;
            return nullptr;
        }
        ++mStats.areas;
        oldest->hit = hit;
        oldest->type = Area::Type::Mesh;
        oldest->reach = std::max(.4f * meter, size * 1.25f);
        oldest->triangles.clear();
        oldest->used = now;
        collector.collect(*oldest);
        mStats.collected += oldest->triangles.size();
        if (oldest->triangles.size() == Limits::areaTriangles)
            ++mStats.triangleLimit;
        return oldest;
    }

    void Projection::project(const Area& area, const Wetting& e, const Vec& centre, float scale, float halfLength)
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
        const float reach2 = (scale + halfLength) * (scale + halfLength) + scale * scale + 4;
        for (const auto& t : area.triangles)
        {
            if (squaredDistance(t, centre) > reach2)
                continue;
            if (mTriangles.size() == Limits::projectTriangles)
            {
                ++mStats.triangleLimit;
                break;
            }
            const unsigned k = mPositions.size();
            mPositions.insert(mPositions.end(), t.begin(), t.end());
            mTriangles.push_back({ k, k + 1, k + 2 });
        }
        const Vec side = perpendicular(spot.normal);
        const float rotation = float(spot.seed % 1024) * .006135923f;
        const Vec tangent
            = e.index ? spot.point - e.from : side * std::cos(rotation) + (spot.normal ^ side) * std::sin(rotation);
        const float extent = scale + halfLength;
        const auto clip = Projector::project(mPositions, mTriangles, centre, spot.normal, tangent, extent * 2,
            scale * 2, std::clamp(scale * .33f, .4f, 4.f), 2.5);
        mSamples[mSampleCount++] = { spot.emission, spot.id, e.index, spot, area.type, unsigned(area.triangles.size()),
            unsigned(mTriangles.size()), unsigned(clip.vertices.size()), float(clip.distance),
            float(clip.normal * spot.normal) };
        if (clip.vertices.empty() || clip.normal * spot.normal < .72)
        {
            ++mStats.skipped;
            return;
        }
        const unsigned first = mVertices.size(), firstIndex = mIndices.size();
        if (clip.vertices.size() > Limits::verticesPerStamp || firstIndex + clip.vertices.size() > maxIndices)
        {
            ++mStats.vertexLimit;
            return;
        }
        // Clipping returns independent triples. Only share vertices within
        // this footprint, and preserve discontinuous faceted normals.
        for (const auto& v : clip.vertices)
        {
            const auto& a = mPositions[v.indices[0]];
            const auto& b = mPositions[v.indices[1]];
            const auto& c = mPositions[v.indices[2]];
            osg::Vec3d n = (b - a) ^ (c - a);
            n.normalize();
            if (n * clip.normal < 0)
                n = -n;
            const Vec p = a + (b - a) * v.weights.y() + (c - a) * v.weights.z() + clip.normal * .075;
            const osg::Vec2f uv{ (2 * v.uv.x() - 1) * extent, (2 * v.uv.y() - 1) * scale };
            const auto existing = std::find_if(mVertices.begin() + first, mVertices.end(), [&](const DecalVertex& d) {
                return (d.uv - uv).length2() < 1.e-8f && (d.position - p).length2() < 1.e-6f
                    && d.normal * Vec(n) > .99999f;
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
            mIndices.push_back(static_cast<unsigned short>(relative));
        }
        if (e.index > 1)
            for (auto it = mDecals.rbegin(); it != mDecals.rend(); ++it)
                if (it->wetting.spot.id == spot.id && it->wetting.index == e.index - 1)
                {
                    it->continued = true;
                    break;
                }
        mDecals.push_back({ e, scale, halfLength, first, unsigned(mVertices.size()) - first, firstIndex,
            unsigned(mIndices.size()) - firstIndex });
        ++mStats.projected;
        mNextExpiry = std::min(mNextExpiry, expiry(spot));
        mStats.peakDecals = std::max(mStats.peakDecals, unsigned(mDecals.size()));
        mStats.peakVertices = std::max(mStats.peakVertices, unsigned(mVertices.size()));
        mStats.peakIndices = std::max(mStats.peakIndices, unsigned(mIndices.size()));
        ++mRevision;
    }

    void Projection::update(const Simulation& sim, Collector& collector)
    {
        mStats.areas = mStats.cached = mStats.collected = mStats.projected = 0;
        mSampleCount = 0;
        const double now = sim.time();
        retire(sim);
        for (const auto& e : sim.wettings())
            enqueue(e, now);

        unsigned work = 0;
        for (bool small : { false, true })
        {
            for (auto& r : mPending)
            {
                const auto& e = r.event;
                if (e.small != small)
                    continue;
                if (now - r.queued > maxWait || now >= expiry(e.spot))
                {
                    ++mStats.stale;
                    r.queued = -1;
                    continue;
                }
                if (work == Limits::projectPerFrame)
                    continue;
                const Vec centre = (e.spot.point + e.from) * .5f;
                const float halfLength = (e.spot.point - e.from).length() * .5f;
                // Reserve growth for roots. A long-running stream can keep
                // using one projection even when it started as a tiny parcel.
                const float scale = !e.index && !small ? .56f * meter : e.spot.size * 1.55f;
                const auto* regionData = region(
                    { e.spot.surface, centre, e.spot.normal, e.spot.receiver }, scale + halfLength, now, collector);
                if (!regionData)
                    continue;
                ++work;
                project(*regionData, e, centre, scale, halfLength);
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
