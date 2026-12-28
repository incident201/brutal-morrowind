#ifndef OPENMW_SCENEUTIL_SKINBATCHDRAWABLES_H
#define OPENMW_SCENEUTIL_SKINBATCHDRAWABLES_H

#include "batchgeometry.hpp"
#include "batchmaterial.hpp"
#include "batchstream.hpp"

#include <memory>

#include <osg/BufferObject>
#include <osg/Drawable>
#include <osg/PrimitiveSet>

namespace SceneUtil
{
    class DynamicSkinDrawable : public osg::Drawable
    {
    public:
        struct SubBatch
        {
            std::uint32_t indexOffset = 0;
            std::uint32_t indexCount = 0;
            std::uint32_t materialIndex = 0;
            std::uint8_t texUnitMask = 0;
            std::array<osg::ref_ptr<const osg::Texture>, BatchTextureUnits> textures;
        };

        struct Snapshot
        {
            osg::ref_ptr<osg::VertexBufferObject> staticVbo;
            osg::ref_ptr<osg::ElementBufferObject> ebo;
            osg::ref_ptr<osg::Vec4Array> colors;
            std::array<osg::ref_ptr<osg::Vec2Array>, 4> uvs;
            osg::ref_ptr<osg::DrawElementsUInt> indices;
            std::vector<MaterialUniformSet> materials;
            std::vector<osg::ref_ptr<const osg::Uniform>> baseUniforms;
            std::vector<SubBatch> subBatches;
            std::array<unsigned int, BatchTextureUnits> samplerNameIDs{};
            std::uint8_t usedTexUnitMask = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasAlphaTest = false;
            std::uint32_t totalVerts = 0;
            std::uint32_t totalIndices = 0;
        };

        struct FrameBinding : BatchSlot
        {
            std::uint64_t poolTag = 0;
            unsigned int poolSlot = 0;
            std::uintptr_t posOffset = 0;
            std::uintptr_t normOffset = 0;
            std::uintptr_t tangOffset = 0;
        };

        DynamicSkinDrawable() = default;
        DynamicSkinDrawable(std::shared_ptr<const Snapshot> snap, osg::StateSet* ss, osg::Node::NodeMask mask)
            : mSnapshot(std::move(snap))
        {
            setUseDisplayList(false);
            setUseVertexBufferObjects(true);
            setUseVertexArrayObject(false);
            setCullingActive(false);
            // Immutable bindings and the vertex stream are published together, so
            // DrawThreadPerContext never needs to block MainThread on endDynamicDrawBlock.
            setDataVariance(osg::Object::STATIC);
            setNodeMask(mask);
            if (ss)
                setStateSet(ss);
        }
        DynamicSkinDrawable(const DynamicSkinDrawable& other, const osg::CopyOp& copyop)
            : osg::Drawable(other, copyop)
            , mSnapshot(other.mSnapshot)
        {
        }

        META_Object(SceneUtil, DynamicSkinDrawable)

        FrameBinding* reserveBinding(std::uint64_t frame)
        {
            if (frame == 0)
                return nullptr;
            return reserveBatchSlot(mFrames, frame, mLatestFrameTag.load(std::memory_order_relaxed));
        }

        void publishBinding(FrameBinding& binding, std::uint64_t frame)
        {
            if (frame == 0)
                return;
            binding.frameTag.store(frame, std::memory_order_release);
            mLatestFrameTag.store(frame, std::memory_order_release);
        }

        void releaseGLObjects(osg::State* state = nullptr) const override
        {
            osg::Drawable::releaseGLObjects(state);
            const auto& snap = mSnapshot;
            if (!snap)
                return;
            if (state != nullptr)
            {
                if (snap->staticVbo)
                    snap->staticVbo->releaseGLObjects(state);
                if (snap->ebo)
                    snap->ebo->releaseGLObjects(state);
                return;
            }
            if (snap.use_count() > 2)
                return;
            const auto isUnsharedBuffer = [](const osg::BufferObject* bo) {
                return bo && bo->referenceCount() <= static_cast<int>(1 + bo->getNumBufferData());
            };
            if (isUnsharedBuffer(snap->staticVbo.get()))
                snap->staticVbo->releaseGLObjects(nullptr);
            if (isUnsharedBuffer(snap->ebo.get()))
                snap->ebo->releaseGLObjects(nullptr);
        }

        void drawImplementation(osg::RenderInfo& renderInfo) const override;

    private:
        std::shared_ptr<const Snapshot> mSnapshot;
        std::array<FrameBinding, BatchRingSize> mFrames{};
        std::atomic<std::uint64_t> mLatestFrameTag{ 0 };
    };

    // Compatible partitions sharing a spatial tile and a world-space vertex stream.
    class WorldSkinDrawable : public osg::Drawable
    {
    public:
        struct FrameSlot : BatchSlot
        {
            std::uint64_t poolTag = 0;
            unsigned int poolSlot = 0;
            std::uintptr_t posOffset = 0;
            std::uintptr_t normOffset = 0;
            std::uintptr_t tangOffset = 0;
            std::uintptr_t colorOffset = 0;
            std::array<std::uintptr_t, 4> uvOffsets{};
            std::uint8_t uvMask = 0;
            std::uint8_t usedTexUnitMask = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            bool hasAlphaTest = false;
            std::uint32_t indexBaseOffset = 0;
            std::uint32_t totalIndices = 0;
            std::array<unsigned int, BatchTextureUnits> samplerNameIDs{};
            std::vector<osg::ref_ptr<const osg::Uniform>> baseUniforms;
            std::vector<MaterialUniformSet> materials;
            std::vector<DynamicSkinDrawable::SubBatch> subBatches;
        };

        WorldSkinDrawable()
        {
            setUseDisplayList(false);
            setUseVertexBufferObjects(true);
            setUseVertexArrayObject(false);
            setDataVariance(osg::Object::STATIC);
        }
        WorldSkinDrawable(osg::StateSet* ss, osg::Node::NodeMask mask)
            : WorldSkinDrawable()
        {
            if (ss)
                setStateSet(ss);
            setNodeMask(mask);
        }
        WorldSkinDrawable(const WorldSkinDrawable& other, const osg::CopyOp& copyop)
            : osg::Drawable(other, copyop)
            , mPaddedBounds(other.mPaddedBounds)
        {
            setUseDisplayList(false);
            setUseVertexBufferObjects(true);
            setUseVertexArrayObject(false);
            setDataVariance(osg::Object::STATIC);
        }

        META_Object(SceneUtil, WorldSkinDrawable)

        FrameSlot* acquireWriteSlot(std::uint64_t frameTag)
        {
            if (frameTag == 0)
                return nullptr;
            return reserveBatchSlot(mFrames, frameTag, mLatestFrameTag.load(std::memory_order_relaxed));
        }

        void commitWriteSlot(FrameSlot* slot, std::uint64_t frameTag, const osg::BoundingBoxf& totalBounds)
        {
            if (!slot || frameTag == 0)
                return;
            slot->frameTag.store(frameTag, std::memory_order_release);
            mLatestFrameTag.store(frameTag, std::memory_order_release);
            if (updateBatchBounds(mPaddedBounds, totalBounds))
                dirtyBound();
        }

        void publishEmptySlot(FrameSlot* slot, std::uint64_t frameTag)
        {
            if (!slot || frameTag == 0)
            {
                mLatestFrameTag.store(0, std::memory_order_release);
                if (mPaddedBounds.valid())
                {
                    mPaddedBounds.init();
                    dirtyBound();
                }
                return;
            }
            slot->poolTag = 0;
            slot->totalIndices = 0;
            slot->subBatches.clear();
            slot->materials.clear();
            slot->baseUniforms.clear();
            slot->frameTag.store(frameTag, std::memory_order_release);
            mLatestFrameTag.store(frameTag, std::memory_order_release);
            if (mPaddedBounds.valid())
            {
                mPaddedBounds.init();
                dirtyBound();
            }
        }

        void publishEmpty(std::uint64_t frameTag)
        {
            publishEmptySlot(acquireWriteSlot(frameTag), frameTag);
        }

        osg::BoundingBox computeBoundingBox() const override { return mPaddedBounds; }

        void drawImplementation(osg::RenderInfo& renderInfo) const override;

    private:
        std::array<FrameSlot, BatchRingSize> mFrames{};
        std::atomic<std::uint64_t> mLatestFrameTag{ 0 };
        osg::BoundingBoxf mPaddedBounds;
    };
}

#endif
