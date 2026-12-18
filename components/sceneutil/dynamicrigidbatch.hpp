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

#include <components/sceneutil/staticbatchdrawable.hpp>

namespace SceneUtil
{
    /// Multi-draw dynamic rigid-body batch drawable sharing a single OSG StateSet/StateGraph
    /// and a single immutable static VBO/EBO across many independently moving opaque rigid
    /// meshes with distinct textures and material uniforms.
    ///
    /// Architecture & mod-safety guarantees:
    ///   - Zero shader modifications: uses OpenMW's (or any graphics mod's) unmodified osg::Program.
    ///   - Zero per-frame vertex transforms or VBO uploads: static prototype vertices/normals/
    ///     tangents/colors/UVs/indices are packed once per unique prototype into an immutable
    ///     static VBO/EBO; moving instances update only per-frame world matrices.
    ///   - 3-frame lock-free ring buffer (each slot retains a shared_ptr<const Snapshot>) so
    ///     MainThread updates and prototype rebuilds never race with DrawThreadPerContext.
    ///   - Per-subbatch and per-instance Gribb-Hartmann frustum culling preserves culling
    ///     granularity across main, shadow, reflection, and RTT cameras.
    ///   - Full OSG GL state cache restoration/invalidation on drawImplementation() exit
    ///     (ModelViewMatrix, VBO/EBO/VertexArrayState, textures, and PerContextProgram uniforms).
    class DynamicRigidBatchDrawable : public osg::Drawable
    {
    public:
        static constexpr std::size_t kMaxTexUnits = StaticBatchDrawable::kMaxTexUnits;
        static constexpr std::size_t kRingSize = 4;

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

            std::vector<StaticBatchDrawable::MaterialUniformSet> materials;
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

        /// Shared 4-frame streaming VBO/EBO pool for merged world-space dynamic rigid batches.
        /// MainThread writes disjoint slices into a free ring slot before renderingTraversals();
        /// DrawThread uploads once per frame per GL context and reuses across main, shadow,
        /// water reflection, and refraction passes.
        struct StreamPoolReservation
        {
            unsigned int slotIndex = 0;
            std::uint64_t tag = 0;
            std::uint8_t* vertexBase = nullptr;
            std::uint32_t* indexBase = nullptr;
            bool valid = false;
        };

        static StreamPoolReservation beginStreamFrame(
            std::uint64_t frameTag, std::size_t totalVertexBytes, std::size_t totalIndexCount);
        static void commitStreamFrame(const StreamPoolReservation& res);

        DynamicRigidBatchDrawable();
        explicit DynamicRigidBatchDrawable(osg::StateSet* stateSet, osg::Node::NodeMask mask);
        DynamicRigidBatchDrawable(
            const DynamicRigidBatchDrawable& other, const osg::CopyOp& copyop = osg::CopyOp::SHALLOW_COPY);

        META_Object(SceneUtil, DynamicRigidBatchDrawable)

        struct FrameSlot
        {
            std::shared_ptr<const Snapshot> snapshot;
            std::vector<DrawItem> items;
            std::vector<SubBatchRange> subRanges;
            MergedStreamBinding merged;
            osg::BoundingBoxf totalBounds;
            std::atomic<std::uint64_t> frameTag{ 0 };
            mutable std::atomic<std::uint32_t> activeReaders{ 0 };
        };

        /// Acquires a free ring slot for zero-allocation MainThread writing.
        /// Guarantees never overwriting a slot currently read by DrawThread.
        FrameSlot* acquireWriteSlot(std::uint64_t frameTag);

        /// Publishes a previously acquired write slot and updates hysteresis bounds.
        void commitWriteSlot(FrameSlot* slot, std::uint64_t frameTag,
            const std::shared_ptr<const Snapshot>& snapshot, const osg::BoundingBoxf& totalBounds);

        /// Publishes a frame's visible rigid instances into the lock-free 4-frame ring buffer.
        /// Must be called on MainThread before renderingTraversals().
        void publishFrame(std::uint64_t frameTag, std::shared_ptr<const Snapshot> snapshot,
            std::vector<DrawItem>&& items, std::vector<SubBatchRange>&& subRanges,
            const osg::BoundingBoxf& totalBounds);

        /// Marks the batch empty for this frame without dropping allocated vectors.
        void publishEmpty(std::uint64_t frameTag);

        void drawImplementation(osg::RenderInfo& renderInfo) const override;
        void compileGLObjects(osg::RenderInfo& renderInfo) const override;
        void releaseGLObjects(osg::State* state = nullptr) const override;
        osg::BoundingBox computeBoundingBox() const override;

    private:
        void updateBoundsHysteresis(const osg::BoundingBoxf& totalBounds);

        std::array<FrameSlot, kRingSize> mFrames;
        std::atomic<std::uint64_t> mLatestFrameTag{ 0 };
        osg::BoundingBoxf mPaddedBounds;
    };
}

#endif
