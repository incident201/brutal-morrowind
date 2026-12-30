#ifndef OPENMW_COMPONENTS_LIQUID_PROJECTION_H
#define OPENMW_COMPONENTS_LIQUID_PROJECTION_H

#include "simulation.hpp"

#include <osg/Vec2f>

namespace Liquid
{
    // One bounded, local collection. No pointers to scene objects are cached.
    struct Area
    {
        enum class Type
        {
            Mesh,
            Grid,
            Terrain
        };
        Type type = Type::Mesh;
        Hit hit;
        float reach = 0;
        double used = -1;
        using Triangle = std::array<Vec, 3>;
        std::vector<Triangle> triangles;

        bool add(const Triangle& triangle);
        bool covers(const Vec& point, float margin) const;
        // Use when the struck object's render mesh isn't resident.
        void sampleSurface(Simulation& simulation, const Scene& scene);
    };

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
        Wetting wetting;
        float scale; // maximum projected radius including the irregular border
        float halfLength;
        unsigned first, count, firstIndex, indexCount;
        bool continued = false;
    };

    struct DecalVertex
    {
        Vec position, normal;
        osg::Vec2f uv;
    };

    struct ProjectionStats
    {
        unsigned areas = 0, cached = 0, collected = 0, projected = 0, queued = 0, peakQueued = 0;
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
        void invalidate(const Simulation& sim);
        std::span<const Decal> decals() const { return mDecals; }
        std::span<const DecalVertex> vertices() const { return mVertices; }
        // Relative to the start of each stamp, so surviving ranges can move intact.
        std::span<const unsigned short> indices() const { return mIndices; }
        const ProjectionStats& stats() const { return mStats; }
        std::span<const ProjectionSample> samples() const { return { mSamples.data(), mSampleCount }; }
        Id revision() const { return mRevision; }

    private:
        struct Request
        {
            Wetting event;
            double queued;
        };
        std::vector<Request> mPending;
        std::array<Area, Limits::cachedAreas> mAreas;
        std::vector<Decal> mDecals;
        std::vector<DecalVertex> mVertices;
        std::vector<unsigned short> mIndices;
        std::vector<osg::Vec3d> mPositions;
        std::vector<std::array<unsigned, 3>> mTriangles;
        ProjectionStats mStats;
        std::array<ProjectionSample, Limits::projectPerFrame> mSamples;
        unsigned mSampleCount = 0;
        double mNextExpiry = 0;
        Id mRetired = 0, mRevision = 0;

        void enqueue(const Wetting& event, double now);
        void retire(const Simulation& sim);
        Area* region(const Hit& hit, float size, double now, Collector& collector);
        void project(const Area& area, const Wetting& event, const Vec& centre, float scale, float halfLength);
    };
}
#endif
