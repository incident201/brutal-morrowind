#ifndef OPENMW_COMPONENTS_LIQUID_PROJECTION_H
#define OPENMW_COMPONENTS_LIQUID_PROJECTION_H

#include "simulation.hpp"

#include <components/terrain/landgrid.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>

#include <osg/BoundingBox>
#include <osg/Plane>
#include <osg/Vec2f>
#include <osg/Vec4f>

namespace Liquid
{
    // A partition can divide a single continuous mesh. Keep
    // just the two nearest half-spaces, enough for a corner.
    struct Barriers
    {
        std::array<osg::Plane, 2> planes{};
        unsigned count = 0;
        std::span<const osg::Plane> active() const { return { planes.data(), count }; }
        bool contains(const Vec& point) const;
        void add(const Hit& surface, const Hit& blocker);
    };

    // One bounded, local collection. No pointers to scene objects are cached.
    struct Area
    {
        enum class Type
        {
            Mesh,
            Unavailable,
            Terrain
        };
        Type type = Type::Mesh;
        Hit hit;
        float reach = 0;
        double used = -1;
        using Triangle = std::array<Vec, 3>;
        std::vector<Triangle> triangles;
        // The struck receiver comes first. At a tiled corner a single
        // collection can also contain up to three adjacent static meshes.
        static constexpr unsigned maxNeighbours = 3;
        struct Neighbour
        {
            Id receiver;
            unsigned first;
        };
        std::array<Neighbour, maxNeighbours> neighbours{};
        Barriers barriers{};
        std::span<const Triangle> primary() const
        {
            return { triangles.data(), neighbours[0].receiver ? neighbours[0].first : triangles.size() };
        }

        bool add(const Triangle& triangle, bool twoSided = true);
        bool covers(const Vec& point, float margin) const;
    };

    // Use the exact LAND grid and its alternating diagonals. A regular
    // patch centred on the hit bridges valleys between height samples.
    template <class Sample>
    void collectTerrain(Area& area, float spacing, Sample sample)
    {
        area.type = Area::Type::Terrain;
        // Keep only the usable cache margin. The largest single spill
        // still needs at most three LAND intervals in each direction.
        if (!(spacing > 0) || !(area.reach > 0))
            return;
        area.reach = std::min(area.reach, 3 * spacing);
        const auto& p = area.hit.point;
        const int x0 = std::floor((p.x() - area.reach) / spacing);
        const int y0 = std::floor((p.y() - area.reach) / spacing);
        const int width = 1 + int(std::ceil((p.x() + area.reach) / spacing)) - x0;
        const int height = 1 + int(std::ceil((p.y() + area.reach) / spacing)) - y0;
        if (width < 2 || width > 8 || height < 2 || height > 8)
            return;

        std::array<Vec, 64> vertices;
        std::array<bool, 64> valid{};
        for (int j = 0; j < height; ++j)
            for (int i = 0; i < width; ++i)
            {
                const int k = j * width + i;
                Vec v((x0 + i) * spacing, (y0 + j) * spacing, p.z());
                const auto z = sample(v);
                if (!z || !std::isfinite(*z) || *z == std::numeric_limits<float>::lowest())
                    continue;
                valid[k] = true;
                vertices[k].set(v.x(), v.y(), *z);
            }
        Terrain::forEachLandTriangle(width, height, x0, y0, [&](auto a, auto b, auto c) {
            if (valid[a] && valid[b] && valid[c])
                area.add({ vertices[a], vertices[b], vertices[c] });
        });
    }

    // Scale a tangent-plane offset to the distance to the actual land
    // vertex. Both the film and its neighbours need this same mapping.
    float terrainStretch(const Vec& offset, const Vec& normal);

    struct ProjectionSample
    {
        Id emission, id;
        unsigned index;
        Hit hit;
        Area::Type type;
        unsigned collected, candidates, vertices;
        float distance, alignment;
    };

    struct Collector
    {
        virtual ~Collector() = default;
        virtual void collect(Area& area) = 0;
    };

    struct Decal
    {
        static constexpr unsigned none = Limits::decals;
        struct Overlap
        {
            unsigned index = none;
            float margin = -std::numeric_limits<float>::infinity();
        };

        Wetting wetting;
        float scale; // maximum projected radius including the irregular border
        float halfLength;
        unsigned first, count, firstIndex, indexCount;
        Vec centre, normal, axis;
        // Adjacent trail segments share a bisecting plane at the sample.
        Vec startPlane, endPlane;
        float startWidth = 1;
        // On inclines the first UV axis follows gravity. This is the
        // fraction of the footprint that drains across the impact site.
        float drainage = 0;
        std::array<Overlap, 2> covers{};
        std::array<Id, Area::maxNeighbours> neighbours{};
        Barriers barriers{};
        bool continued = false;
        bool reproject = false;
        // A moving prop can travel in sub-pixel steps at a large world
        // origin. Keep the centre relative to its pivot between updates.
        std::optional<Vec> pivotOffset{};
        // Last edit to the vertices, film or the choice of neighbours.
        Id revision = 0;
        bool pool() const { return !wetting.index && !wetting.small; }
        float radius() const { return std::min(wetting.spot.size, scale * .82f); }
        float majorRadius() const { return std::min(wetting.spot.majorRadius(), scale * .82f); }
        float minorRadius() const { return radius() * radius() / majorRadius(); }
        float phase() const { return float(wetting.spot.seed % 1024) * .006135923f; }
    };

    // The projected sheet is often a large, rotated square on the floor.
    // Keep an extra pair of horizontal support intervals at 45 degrees.
    // Maintain both boxes on the same edits, never by walking a live mesh
    // just because the camera moved.
    struct WetBounds
    {
        osg::BoundingBox world;
        osg::BoundingBoxd diagonal;

        static osg::Vec3d rotate(const osg::Vec3d& p)
        {
            constexpr double c = std::numbers::sqrt2 / 2;
            return { c * (p.x() + p.y()), c * (p.y() - p.x()), p.z() };
        }

        void init()
        {
            world.init();
            diagonal.init();
        }

        void expandBy(const Vec& p)
        {
            world.expandBy(p);
            diagonal.expandBy(rotate(p));
        }
    };

    struct DecalVertex
    {
        Vec position, normal;
        osg::Vec2f uv;
        Vec pivotOffset{};
    };

    // Cross sections in the impact's downhill frame. Within the projection
    // the impact and its supported channel can be shaded as one surface.
    // Beyond it, or across a change of receiver plane, the clipped strips
    // continue to follow the collision samples in world space.
    struct FlowProfile
    {
        static constexpr unsigned samples = 32;
        static constexpr float reach = 1.5f;
        // Lateral offset and half width in radii, arrival time since impact,
        // and continuous position along the chain of supporting hits.
        std::array<osg::Vec4f, samples> sections;
        float front = 0, speed = 0;
        double arrival = 0;
        bool build(const SurfacePatch& patch, const Decal& root, double now);
    };

    struct ProjectionStats
    {
        unsigned areas = 0, cached = 0, collected = 0, projected = 0, queued = 0, peakQueued = 0;
        unsigned areaWork = 0, projectionWork = 0;
        unsigned peakVertices = 0, peakIndices = 0, peakDecals = 0;
        unsigned queueLimit = 0, triangleLimit = 0, vertexLimit = 0, decalLimit = 0, areaLimit = 0;
        unsigned skipped = 0, stale = 0, merged = 0;
        double oldest = 0;
    };

    class Projection
    {
    public:
        static constexpr unsigned maxIndices = 3 * Limits::decalVertices;
        Projection();
        void update(const Simulation& sim, Collector& collector);
        void clear();
        void measure(BufferUsage& bytes) const;
        void resume(const Simulation& sim);
        void invalidate(const Simulation& sim);
        std::span<const Decal> decals() const { return mDecals; }
        const WetBounds& bounds() const { return mBounds; }
        std::span<const DecalVertex> vertices() const { return mVertices; }
        // Relative to the start of each stamp, so surviving ranges can move intact.
        std::span<const unsigned short> indices() const { return mIndices; }
        const ProjectionStats& stats() const { return mStats; }
        std::span<const ProjectionSample> samples() const { return { mSamples.data(), mSampleCount }; }
        Id revision() const { return mRevision; }
        bool changed(const Decal& d, Id since) const
        {
            if (d.revision > since)
                return true;
            // A neighbour's own coordinates and wetting time are inputs to
            // this footprint even when the choice of neighbours hasn't changed.
            for (const auto& c : d.covers)
                if (c.index != Decal::none && mDecals[c.index].revision > since)
                    return true;
            return false;
        }

    private:
        struct Request
        {
            Wetting event;
            double queued;
        };
        std::vector<Request> mPending;
        std::array<Area, Limits::cachedAreas> mAreas;
        std::vector<Decal> mDecals;
        std::vector<unsigned> mPools;
        std::vector<DecalVertex> mVertices;
        WetBounds mBounds;
        std::vector<unsigned short> mIndices;
        std::vector<osg::Vec3d> mPositions;
        std::vector<std::array<unsigned, 3>> mTriangles;
        std::array<std::byte, Limits::projectionScratchBytes * Limits::wideProjection> mScratch;
        ProjectionStats mStats;
        std::array<ProjectionSample, Limits::projectPerFrame> mSamples;
        unsigned mSampleCount = 0;
        double mNextExpiry = 0;
        std::optional<Layer> mExpiryLayer;
        double mMovedAt = -1;
        Id mRetired = 0, mRevision = 0;

        void enqueue(const Wetting& event, double now);
        void link(unsigned index);
        void join(const Decal& side, const Decal& other);
        void retire(const Simulation& sim);
        void carryFilm(std::span<const SupportMotion> motions);
        Area* region(const Hit& hit, float size, double now, Collector& collector);
        void project(
            const Area& area, const Wetting& event, const Vec& centre, float scale, float halfLength, unsigned slots);
    };
}
#endif
