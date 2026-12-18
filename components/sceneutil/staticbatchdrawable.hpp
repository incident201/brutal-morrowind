#ifndef OPENMW_COMPONENTS_SCENEUTIL_STATICBATCHDRAWABLE_H
#define OPENMW_COMPONENTS_SCENEUTIL_STATICBATCHDRAWABLE_H

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

#include <osg/Array>
#include <osg/BoundingBox>
#include <osg/BufferObject>
#include <osg/Drawable>
#include <osg/Geometry>
#include <osg/PrimitiveSet>
#include <osg/StateSet>
#include <osg/Texture>
#include <osg/Uniform>
#include <osg/Vec2f>
#include <osg/Vec3f>
#include <osg/Vec4f>

namespace SceneUtil
{
    /// Interns an immutable osg::Uniform (no update/event callbacks) by (name, type, count, value bytes)
    /// so identical uniforms across StateSets share a single pointer and avoid redundant glUniform* calls.
    osg::ref_ptr<const osg::Uniform> internImmutableUniform(const osg::Uniform* src);

    /// Generic geometry input piece for StaticBatchBuilder.
    /// Positions/normals/tangents must already be transformed into batch-local coordinates.
    struct StaticBatchInput
    {
        std::uint64_t ownerId = 0;
        osg::ref_ptr<const osg::StateSet> stateSet;
        std::vector<osg::Vec3f> positions;
        std::vector<osg::Vec3f> normals;
        std::vector<osg::Vec4f> tangents; // Bound to texcoord unit 7
        std::vector<osg::Vec4f> colors;
        std::array<std::vector<osg::Vec2f>, 4> uvs;
        std::vector<std::uint32_t> indices;
        std::uint8_t uvMask = 0;
    };

    /// Records the exact vertex span contributed by an owner inside a built drawable,
    /// allowing callers (e.g. CorpseBatcher, ObjectPaging) to attach per-vertex picking metadata.
    struct StaticBatchVertexSpan
    {
        std::uint64_t ownerId = 0;
        std::uint32_t numVertices = 0;
    };

    /// Multi-subbatch static VBO/EBO drawable sharing a single OSG StateSet/StateGraph across
    /// many compatible opaque sub-meshes with distinct textures and material uniforms.
    ///
    /// Thread safety:
    ///   - All GPU arrays, sub-batches, and uniform tables live inside an immutable Snapshot.
    ///   - Never mutate a Snapshot after construction; use cloneWithExcludedOwners() to produce
    ///     a fresh immutable StaticBatchDrawable sharing the immutable vertex buffer.
    ///
    /// GL state safety:
    ///   - Uses OSG's VertexArrayState, Texture::apply(state), and PerContextProgram::apply(uniform)
    ///     so active shaders (main pass, shadows, reflections, mod passes) are always respected.
    ///   - Synchronizes/invalidates touched texture units, VBO/EBO/vertex arrays, and uniform
    ///     cache on exit from drawImplementation().
    class StaticBatchDrawable : public osg::Drawable
    {
    public:
        static constexpr std::size_t kMaxTexUnits = 8;

        struct MaterialUniformSet
        {
            std::vector<osg::ref_ptr<const osg::Uniform>> uniforms;
        };

        struct Slice
        {
            std::uint64_t ownerId = 0;
            std::uint32_t indexOffset = 0; // Offset within parent SubBatch (relative to SubBatch::indexOffset)
            std::uint32_t indexCount = 0;
            osg::BoundingBoxf bounds;
        };

        struct SubBatch
        {
            std::uint32_t indexOffset = 0; // Element offset in Snapshot::indices
            std::uint32_t indexCount = 0;
            std::uint32_t materialIndex = 0;
            std::uint8_t texUnitMask = 0;
            osg::BoundingBoxf bounds;
            std::array<osg::ref_ptr<const osg::Texture>, kMaxTexUnits> textures;
            std::vector<Slice> slices;
        };

        struct Snapshot
        {
            osg::ref_ptr<osg::VertexBufferObject> vbo;
            osg::ref_ptr<osg::ElementBufferObject> ebo;
            osg::ref_ptr<osg::Vec3Array> positions;
            osg::ref_ptr<osg::Vec3Array> normals;
            osg::ref_ptr<osg::Vec4Array> tangents;
            osg::ref_ptr<osg::Vec4Array> colors;
            std::array<osg::ref_ptr<osg::Vec2Array>, 4> uvs;
            osg::ref_ptr<osg::DrawElementsUInt> indices;

            std::vector<MaterialUniformSet> materials;
            std::vector<osg::ref_ptr<const osg::Uniform>> baseUniforms;
            std::vector<SubBatch> subBatches;

            std::uint8_t usedTexUnitMask = 0;
            bool hasAlphaTest = false;
            std::array<unsigned int, kMaxTexUnits> samplerNameIDs{};
            osg::BoundingBoxf totalBounds;
            std::size_t totalIndices = 0;
        };

        StaticBatchDrawable() = default;
        explicit StaticBatchDrawable(std::shared_ptr<const Snapshot> snapshot, osg::StateSet* stateSet);
        StaticBatchDrawable(const StaticBatchDrawable& other, const osg::CopyOp& copyop = osg::CopyOp::SHALLOW_COPY);

        META_Object(SceneUtil, StaticBatchDrawable)

        void drawImplementation(osg::RenderInfo& renderInfo) const override;
        void compileGLObjects(osg::RenderInfo& renderInfo) const override;
        void releaseGLObjects(osg::State* state = nullptr) const override;
        osg::BoundingBox computeBoundingBox() const override;

        bool supports(const osg::PrimitiveFunctor&) const override { return true; }
        void accept(osg::PrimitiveFunctor& pf) const override;

        /// Produces a new immutable StaticBatchDrawable reusing the immutable VBO/vertex arrays
        /// with a fresh compact EBO excluding all slices belonging to excludedOwners.
        /// Returns nullptr if no live triangles remain.
        osg::ref_ptr<StaticBatchDrawable> cloneWithExcludedOwners(
            const std::unordered_set<std::uint64_t>& excludedOwners, std::size_t& outLiveIndices) const;

        std::size_t getSubBatchCount() const { return mSnapshot ? mSnapshot->subBatches.size() : 0; }
        std::size_t getTotalIndexCount() const { return mSnapshot ? mSnapshot->totalIndices : 0; }

    private:
        std::shared_ptr<const Snapshot> mSnapshot;
    };

    /// Output of StaticBatchBuilder::build().
    struct StaticBatchBuildResult
    {
        struct BatchEntry
        {
            osg::ref_ptr<StaticBatchDrawable> drawable;
            std::vector<StaticBatchVertexSpan> vertexSpans;
            std::unordered_set<std::uint64_t> owners;
        };

        struct FallbackEntry
        {
            osg::ref_ptr<osg::Geometry> geometry;
            std::vector<StaticBatchVertexSpan> vertexSpans;
            struct OwnerSlice
            {
                std::uint64_t ownerId = 0;
                std::uint32_t indexOffset = 0;
                std::uint32_t indexCount = 0;
            };
            std::vector<std::uint32_t> fullIndices;
            std::vector<OwnerSlice> slices;
        };

        std::vector<BatchEntry> batches;
        std::vector<FallbackEntry> fallbacks;
    };

    /// General-purpose builder that partitions arbitrary geometry inputs by full compatible
    /// rendering state, packs compatible opaque groups into StaticBatchDrawable instances
    /// (minimizing OSG StateGraphs, VBO/EBO binds, and uniform switches), and routes
    /// transparent, dynamic, single-subbatch, or incompatible inputs to standard osg::Geometry.
    class StaticBatchBuilder
    {
    public:
        /// Minimum distinct sub-batches in a compatible partition before emitting a StaticBatchDrawable
        /// instead of a plain osg::Geometry (avoids any wrapper overhead on tiny scenes).
        std::size_t minSubBatchesForBatchDrawable = 2;

        StaticBatchBuildResult build(const std::vector<const StaticBatchInput*>& inputs) const;
    };

    /// Reusable state-compatibility, partition-key, and partition-StateSet utilities shared across
    /// StaticBatchDrawable (CorpseBatcher, static batching) and DynamicSkinBatch (active RigGeometry batching).
    namespace BatchStateUtil
    {
        bool isEligibleForMultiDrawBatch(const osg::StateSet* ss);
        std::string buildPartitionKey(const osg::StateSet* ss, bool hasNormals, bool hasTangents, bool hasColors,
            std::uint8_t uvMask, std::uint32_t extraTag = 0);
        std::string buildSubBatchKey(const osg::StateSet* ss);
        const osg::ref_ptr<const osg::Uniform>& getKnownDefaultUniform(const std::string& name);
        bool isKnownVaryingMaterialUniform(const std::string& name);

        struct PartitionStateResult
        {
            osg::ref_ptr<osg::StateSet> partitionStateSet;
            std::vector<std::string> varyingUniformNames;
            std::vector<osg::ref_ptr<const osg::Uniform>> baseUniforms;
            std::array<unsigned int, StaticBatchDrawable::kMaxTexUnits> samplerNameIDs{};
            std::uint8_t usedTexUnitMask = 0;
            bool hasAlphaTest = false;
        };

        PartitionStateResult buildPartitionStateSet(
            const osg::StateSet* sampleStateSet, const std::vector<const osg::StateSet*>& subGroupStateSets);

        struct LocalFrustum
        {
            osg::Vec4f planes[5];
            int count = 4;
        };

        LocalFrustum extractLocalFrustum(const osg::Matrixd& mv, const osg::Matrixd& proj);
        bool intersectsFrustum(const osg::BoundingBoxf& bb, const LocalFrustum& frustum);
        osg::BoundingBoxf transformBoundingBox(const osg::BoundingBoxf& localBox, const osg::Matrixd& mat);
    }
}

#endif
