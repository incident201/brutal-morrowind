#ifndef OPENMW_COMPONENTS_SCENEUTIL_DYNAMICRIGIDBATCH_H
#define OPENMW_COMPONENTS_SCENEUTIL_DYNAMICRIGIDBATCH_H

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

#include <osg/Array>
#include <osg/BoundingBox>
#include <osg/BufferObject>
#include <osg/Drawable>
#include <osg/Matrixd>
#include <osg/PrimitiveSet>
#include <osg/StateSet>
#include <osg/Texture>
#include <osg/Uniform>

#include "batchstream.hpp"
#include "batchmaterial.hpp"

namespace SceneUtil
{
    /// Multi-draw dynamic rigid-body batch drawable sharing a single OSG StateSet/StateGraph
    /// and a single immutable static VBO/EBO across many independently moving opaque rigid
    /// meshes with distinct textures and material uniforms.
    ///
    /// Architecture & mod-safety guarantees:
    ///   - Zero shader modifications: uses OpenMW's (or any graphics mod's) unmodified osg::Program.
    ///   - Static prototype buffers for individual instances, CPU-transformed streaming
    ///     buffers for groups of small meshes. Both publish immutable frames through BatchSlot.
    ///   - Per-subbatch and per-instance Gribb-Hartmann frustum culling preserves culling
    ///     granularity across main, shadow, reflection, and RTT cameras.
    ///   - Full OSG GL state cache restoration/invalidation on drawImplementation() exit
    ///     (ModelViewMatrix, VBO/EBO/VertexArrayState, textures, and PerContextProgram uniforms).
    class DynamicRigidBatchDrawable : public osg::Drawable
    {
    public:
        static constexpr std::size_t kMaxTexUnits = BatchTextureUnits;
        static constexpr std::size_t kRingSize = BatchRingSize;

        struct PrototypeSlice
        {
            std::uint32_t indexOffset = 0;
            std::uint32_t indexCount = 0;
            std::uint32_t subBatchIndex = 0;
            osg::BoundingBoxf localBounds;
        };

        struct SubBatchInfo
        {
            std::uint32_t materialIndex = 0;
            std::uint8_t texUnitMask = 0;
            std::array<osg::ref_ptr<const osg::Texture>, kMaxTexUnits> textures;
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
            std::vector<SubBatchInfo> subBatches;
            std::vector<PrototypeSlice> prototypes;

            std::uint8_t usedTexUnitMask = 0;
            bool hasAlphaTest = false;
            std::array<unsigned int, kMaxTexUnits> samplerNameIDs{};
        };

        struct DrawItem
        {
            std::uint32_t indexOffset = 0;
            std::uint32_t indexCount = 0;
            osg::Matrixd worldMatrix;
            osg::BoundingBoxf worldBounds;
        };

        struct SubBatchRange
        {
            std::uint32_t subBatchIndex = 0;
            std::uint32_t firstItem = 0;
            std::uint32_t itemCount = 0;
            std::uint32_t mergedIndexOffset = 0;
            std::uint32_t mergedIndexCount = 0;
            osg::BoundingBoxf bounds;
        };

        struct MergedStreamBinding
        {
            bool enabled = false;
            unsigned int poolSlot = 0;
            std::uint64_t poolTag = 0;
            std::uintptr_t posOffset = 0;
            std::uintptr_t normOffset = 0;
            std::uintptr_t tangOffset = 0;
            std::uintptr_t colorOffset = 0;
            std::array<std::uintptr_t, 4> uvOffsets{};
            std::uint8_t uvMask = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint32_t indexBaseOffset = 0;
            std::uint32_t totalIndices = 0;
        };

        DynamicRigidBatchDrawable();
        explicit DynamicRigidBatchDrawable(osg::StateSet* stateSet, osg::Node::NodeMask mask);
        DynamicRigidBatchDrawable(
            const DynamicRigidBatchDrawable& other, const osg::CopyOp& copyop = osg::CopyOp::SHALLOW_COPY);

        META_Object(SceneUtil, DynamicRigidBatchDrawable)

        struct FrameSlot : BatchSlot
        {
            std::shared_ptr<const Snapshot> snapshot;
            std::vector<DrawItem> items;
            std::vector<SubBatchRange> subRanges;
            MergedStreamBinding merged;
            osg::BoundingBoxf totalBounds;
        };

        /// Acquires a free ring slot for zero-allocation MainThread writing.
        /// Guarantees never overwriting a slot currently read by DrawThread.
        FrameSlot* acquireWriteSlot(std::uint64_t frameTag);

        /// Publishes a previously acquired write slot and updates hysteresis bounds.
        void commitWriteSlot(FrameSlot* slot, std::uint64_t frameTag,
            const std::shared_ptr<const Snapshot>& snapshot, const osg::BoundingBoxf& totalBounds);

        /// Marks the batch empty for this frame without dropping allocated vectors.
        void publishEmpty(std::uint64_t frameTag);

        void drawImplementation(osg::RenderInfo& renderInfo) const override;
        void compileGLObjects(osg::RenderInfo& renderInfo) const override;
        void releaseGLObjects(osg::State* state = nullptr) const override;
        osg::BoundingBox computeBoundingBox() const override;

    private:

        std::array<FrameSlot, kRingSize> mFrames;
        std::atomic<std::uint64_t> mLatestFrameTag{ 0 };
        osg::BoundingBoxf mPaddedBounds;
    };
}

#endif
