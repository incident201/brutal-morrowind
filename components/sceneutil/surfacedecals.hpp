#ifndef OPENMW_COMPONENTS_SCENEUTIL_SURFACEDECALS_H
#define OPENMW_COMPONENTS_SCENEUTIL_SURFACEDECALS_H

#include <osg/Geometry>
#include <osg/StateSet>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace osgUtil
{
    class CullVisitor;
}

namespace SceneUtil
{
    // Owned by one rendered surface instance. The source geometry, its arrays,
    // textures and materials are never modified. Call cull after the source has
    // been deformed, in the same local coordinate system and state stack.
    class SurfaceDecals final : public osg::Referenced
    {
    public:
        struct Anchor
        {
            std::array<unsigned int, 3> indices;
            osg::Vec3f weights;
            osg::Vec2f uv;
        };

        struct PatchData
        {
            // Consecutive triples are the clipped output triangles. Every
            // vertex keeps its original source triangle and barycentric weights.
            std::vector<Anchor> vertices;
            osg::ref_ptr<osg::StateSet> stateSet;
            osg::Node::NodeMask mask;
            // Optional overall colour. The owner writes only during scene update.
            std::shared_ptr<const osg::Vec4f> color = nullptr;
        };

        using PatchId = std::uint64_t;

        static constexpr std::size_t DefaultMaxVerticesPerPatch = 3072;

        explicit SurfaceDecals(
            std::size_t maxPatches = 24, std::size_t maxVerticesPerPatch = DefaultMaxVerticesPerPatch);
        SurfaceDecals(const SurfaceDecals&) = delete;
        SurfaceDecals& operator=(const SurfaceDecals&) = delete;

        // Pure, zero-allocation anchor validation mirroring addPatch().
        static bool validateAnchors(
            const std::vector<Anchor>& vertices, std::size_t maxVerticesPerPatch = DefaultMaxVerticesPerPatch);

        // StateSet and the objects it references must be treated as immutable
        // while attached, like ordinary shared renderer materials. Mutations
        // belong to scene update, never concurrent with cull traversal.
        PatchId addPatch(const std::vector<Anchor>& vertices, osg::StateSet* state, osg::Node::NodeMask mask,
            std::shared_ptr<const osg::Vec4f> color = nullptr);
        void removePatch(PatchId id);
        void setPatchState(PatchId id, osg::StateSet* state);
        void clear();

        std::size_t patchCount() const { return mPatches.size(); }
        std::size_t vertexCount() const;
        std::size_t evictedPatchCount() const { return mEvicted; }
        std::size_t evaluationCount() const { return mEvaluations; }
        const PatchData& getPatch(std::size_t index) const { return mPatches.at(index).data; }

        // Also usable when freezing a patch for a severed/released body part.
        // Output arrays must already have patch.vertices.size() elements.
        static bool evaluate(const osg::Vec3Array& sourcePositions, const osg::Vec3Array* sourceNormals,
            osg::Array::Binding normalBinding, const PatchData& patch,
            osg::Vec3Array& positions, osg::Vec3Array& normals);
        static bool evaluate(const osg::Geometry& current, const PatchData& patch,
            osg::Vec3Array& positions, osg::Vec3Array& normals);

        // Double buffering follows RigGeometry/MorphGeometry's draw-thread
        // contract. Never uses a previous-frame source or changes shared assets.
        // A patch's node mask is checked for each view, including shadow views.
        void cull(const osg::Geometry& current, osgUtil::CullVisitor& visitor);

    private:
        struct Source
        {
            const osg::Array* positions;
            const osg::Array* normals;
            unsigned int positionVersion;
            unsigned int normalVersion;
            osg::Geometry::AttributeBinding normalBinding;

            bool operator==(const Source&) const = default;
        };

        struct Buffer
        {
            osg::ref_ptr<osg::Geometry> geometry;
            std::optional<Source> source;
            bool valid = false;
        };

        struct Patch
        {
            PatchId id;
            PatchData data;
            std::array<Buffer, 3> buffers;
        };

        void retireState(osg::ref_ptr<osg::StateSet> state);
        void pruneRetiredStates(unsigned int frameNumber);

        std::size_t mMaxPatches;
        std::size_t mMaxVerticesPerPatch;
        std::size_t mEvicted = 0;
        std::size_t mEvaluations = 0;
        PatchId mNextPatch = 1;
        unsigned int mLastCullFrame = 0;
        std::vector<Patch> mPatches;
        // Keep replaced/removed decal StateSets alive for >= 4 frames so DrawThreadPerContext
        // can safely finish reading StateGraphs that hold raw const StateSet* pointers.
        struct RetiredState
        {
            osg::ref_ptr<osg::StateSet> stateSet;
            unsigned int retiredFrame = 0;
        };
        std::vector<RetiredState> mRetiredStates;
    };
}

#endif
