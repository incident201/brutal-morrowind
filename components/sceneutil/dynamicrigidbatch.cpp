#include "dynamicrigidbatch.hpp"

#include "batchdrawstate.hpp"
#include "batchgeometry.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <unordered_set>

#include <osg/GLExtensions>
#include <osg/Program>
#include <osg/State>
#include <osg/VertexArrayState>
#include <osg/buffered_value>

namespace SceneUtil
{
    DynamicRigidBatchDrawable::DynamicRigidBatchDrawable()
    {
        setUseDisplayList(false);
        setUseVertexBufferObjects(true);
        setUseVertexArrayObject(false);
        // Uses a 4-frame lock-free ring buffer with per-slot immutable Snapshot ownership,
        // so DrawThreadPerContext never races with MainThread updates and MainThread does not
        // need to stall on endDynamicDrawBlock.
        setDataVariance(osg::Object::STATIC);
    }

    DynamicRigidBatchDrawable::DynamicRigidBatchDrawable(osg::StateSet* stateSet, osg::Node::NodeMask mask)
        : DynamicRigidBatchDrawable()
    {
        if (stateSet)
            setStateSet(stateSet);
        setNodeMask(mask);
    }

    DynamicRigidBatchDrawable::DynamicRigidBatchDrawable(
        const DynamicRigidBatchDrawable& other, const osg::CopyOp& copyop)
        : osg::Drawable(other, copyop)
        , mPaddedBounds(other.mPaddedBounds)
    {
        setUseDisplayList(false);
        setUseVertexBufferObjects(true);
        setUseVertexArrayObject(false);
        setDataVariance(osg::Object::STATIC);
    }

    DynamicRigidBatchDrawable::FrameSlot* DynamicRigidBatchDrawable::acquireWriteSlot(std::uint64_t frameTag)
    {
        if (frameTag == 0)
            return nullptr;
        return reserveBatchSlot(mFrames, frameTag, mLatestFrameTag.load(std::memory_order_relaxed));
    }

    void DynamicRigidBatchDrawable::commitWriteSlot(FrameSlot* slot, std::uint64_t frameTag,
        const std::shared_ptr<const Snapshot>& snapshot, const osg::BoundingBoxf& totalBounds)
    {
        if (!slot || frameTag == 0)
            return;
        if (slot->snapshot.get() != snapshot.get())
            slot->snapshot = snapshot;
        slot->totalBounds = totalBounds;
        slot->frameTag.store(frameTag, std::memory_order_release);
        mLatestFrameTag.store(frameTag, std::memory_order_release);
        if (updateBatchBounds(mPaddedBounds, totalBounds))
            dirtyBound();
    }

    void DynamicRigidBatchDrawable::publishEmpty(std::uint64_t frameTag)
    {
        FrameSlot* slot = acquireWriteSlot(frameTag);
        if (!slot)
        {
            mLatestFrameTag.store(0, std::memory_order_release);
            if (mPaddedBounds.valid())
            {
                mPaddedBounds.init();
                dirtyBound();
            }
            return;
        }
        slot->snapshot.reset();
        slot->items.clear();
        slot->subRanges.clear();
        slot->merged = MergedStreamBinding{};
        slot->totalBounds.init();
        slot->frameTag.store(frameTag, std::memory_order_release);
        mLatestFrameTag.store(frameTag, std::memory_order_release);
        if (mPaddedBounds.valid())
        {
            mPaddedBounds.init();
            dirtyBound();
        }
    }

    osg::BoundingBox DynamicRigidBatchDrawable::computeBoundingBox() const
    {
        return mPaddedBounds;
    }

    void DynamicRigidBatchDrawable::compileGLObjects(osg::RenderInfo& renderInfo) const
    {
        if (!renderInfo.getState())
            return;
        const std::uint64_t latest = mLatestFrameTag.load(std::memory_order_acquire);
        if (latest == 0)
            return;
        BatchReadGuard guard;
        const FrameSlot* lockedSlot = guard.find(mFrames, latest);
        if (!lockedSlot || !lockedSlot->snapshot)
            return;

        const Snapshot& snap = *lockedSlot->snapshot;
        osg::State& state = *renderInfo.getState();
        const unsigned int contextID = state.getContextID();
        if (snap.vbo)
        {
            if (osg::GLBufferObject* vbo = snap.vbo->getOrCreateGLBufferObject(contextID))
                if (vbo->isDirty())
                    vbo->compileBuffer();
        }
        if (snap.ebo)
        {
            if (osg::GLBufferObject* ebo = snap.ebo->getOrCreateGLBufferObject(contextID))
                if (ebo->isDirty())
                    ebo->compileBuffer();
        }
        std::unordered_set<const osg::Texture*> compiled;
        for (const SubBatchInfo& sub : snap.subBatches)
        {
            for (std::size_t u = 0; u < kMaxTexUnits; ++u)
            {
                if ((sub.texUnitMask & (1u << u)) && sub.textures[u] && compiled.insert(sub.textures[u].get()).second)
                    sub.textures[u]->compileGLObjects(state);
            }
        }
    }

    void DynamicRigidBatchDrawable::releaseGLObjects(osg::State* state) const
    {
        osg::Drawable::releaseGLObjects(state);
        for (const FrameSlot& slot : mFrames)
        {
            const std::uint64_t tag = slot.frameTag.load(std::memory_order_acquire);
            if (!tag)
                continue;
            BatchReadGuard guard;
            if (!guard.acquire(slot, tag))
                continue;
            if (const auto& snap = slot.snapshot)
            {
                if (snap->vbo)
                    snap->vbo->releaseGLObjects(state);
                if (snap->ebo)
                    snap->ebo->releaseGLObjects(state);
            }
        }
    }

    void DynamicRigidBatchDrawable::drawImplementation(osg::RenderInfo& renderInfo) const
    {
        if (!renderInfo.getState())
            return;
        osg::State& state = *renderInfo.getState();

        std::uint64_t targetTag = 0;
        if (const osg::FrameStamp* fs = state.getFrameStamp())
            targetTag = fs->getFrameNumber();

        BatchReadGuard readerGuard;
        const auto* activeSlot = readerGuard.find(mFrames, targetTag);
        if (!activeSlot)
            activeSlot = readerGuard.find(mFrames, mLatestFrameTag.load(std::memory_order_acquire));
        if (!activeSlot || !activeSlot->snapshot || activeSlot->subRanges.empty())
            return;
        const bool useMerged = activeSlot->merged.enabled && activeSlot->merged.totalIndices > 0;
        if (!useMerged && activeSlot->items.empty())
            return;

        const Snapshot& snap = *activeSlot->snapshot;
        if (snap.subBatches.empty() || (!useMerged && (!snap.positions || !snap.indices)))
            return;

        const osg::Matrixd origMV = state.getModelViewMatrix();
        const BatchStateUtil::LocalFrustum frustum
            = BatchStateUtil::extractLocalFrustum(origMV, state.getProjectionMatrix());

        if (!BatchStateUtil::intersectsFrustum(activeSlot->totalBounds, frustum))
            return;

        // Fast visibility pre-check across sub-batch ranges before touching VBO/EBO/GL state.
        std::size_t firstVisibleRange = activeSlot->subRanges.size();
        for (std::size_t i = 0; i < activeSlot->subRanges.size(); ++i)
        {
            const SubBatchRange& r = activeSlot->subRanges[i];
            if ((r.itemCount > 0 || r.mergedIndexCount > 0) && BatchStateUtil::intersectsFrustum(r.bounds, frustum))
            {
                firstVisibleRange = i;
                break;
            }
        }
        if (firstVisibleRange == activeSlot->subRanges.size())
            return;

        const unsigned int contextID = state.getContextID();
        BatchDrawState drawState(state, snap);

        osg::VertexArrayState* vas = state.getCurrentVertexArrayState();
        if (!vas)
            return;

        if (useMerged)
        {
            const MergedStreamBinding& mb = activeSlot->merged;
            vas->unbindVertexBufferObject();
            vas->unbindElementBufferObject();

            BatchReadGuard poolGuard;
            if (!BatchStream::rigid().ensureUploaded(mb.poolSlot, mb.poolTag, state, poolGuard, true))
            {
                if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
                {
                    ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
                    ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
                }
                vas->dirty();
                state.dirtyAllVertexArrays();
                return;
            }

            if (mb.hasTangents || (mb.uvMask & 0xEu) != 0)
                vas->assignTexCoordArrayDispatcher(8);

            vas->dirty();
            vas->lazyDisablingOfVertexAttributes();
            vas->disableVertexArray(state);
            if (mb.hasNormals)
                vas->disableNormalArray(state);
            if (mb.hasColors)
                vas->disableColorArray(state);
            if (mb.hasTangents)
                vas->disableTexCoordArray(state, 7);
            for (unsigned int u = 0; u < 4; ++u)
                if (mb.uvMask & (1u << u))
                    vas->disableTexCoordArray(state, u);

            vas->setVertexArray(state, 3, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(mb.posOffset));
            if (mb.hasNormals)
                vas->setNormalArray(state, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(mb.normOffset));
            if (mb.hasColors)
                vas->setColorArray(state, 4, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(mb.colorOffset), GL_FALSE);
            if (mb.hasTangents)
                vas->setTexCoordArray(state, 7, 4, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(mb.tangOffset));
            for (unsigned int u = 0; u < 4; ++u)
                if (mb.uvMask & (1u << u))
                    vas->setTexCoordArray(state, u, 2, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(mb.uvOffsets[u]));

            vas->applyDisablingOfVertexAttributes(state);

            const std::uintptr_t eboBaseOffset = static_cast<std::uintptr_t>(mb.indexBaseOffset) * sizeof(GLuint);
            if (drawState.opaqueShadow())
            {
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(mb.totalIndices), GL_UNSIGNED_INT,
                    reinterpret_cast<const GLvoid*>(eboBaseOffset));
            }
            else
            {
                for (std::size_t ri = firstVisibleRange; ri < activeSlot->subRanges.size(); ++ri)
                {
                    const SubBatchRange& r = activeSlot->subRanges[ri];
                    if (r.mergedIndexCount == 0 || r.subBatchIndex >= snap.subBatches.size())
                        continue;
                    if (ri != firstVisibleRange && !BatchStateUtil::intersectsFrustum(r.bounds, frustum))
                        continue;

                    const SubBatchInfo& sub = snap.subBatches[r.subBatchIndex];
                    drawState.apply(sub.materialIndex, sub.texUnitMask, sub.textures);

                    const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                        eboBaseOffset + static_cast<std::uintptr_t>(r.mergedIndexOffset) * sizeof(GLuint));
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(r.mergedIndexCount), GL_UNSIGNED_INT, offsetPtr);
                }
            }

            if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
            {
                ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
                ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
            }
            vas->dirty();
            state.dirtyAllVertexArrays();
            return;
        }

        if (snap.tangents || snap.uvs[1] || snap.uvs[2] || snap.uvs[3])
            vas->assignTexCoordArrayDispatcher(8);

        vas->lazyDisablingOfVertexAttributes();

        osg::GLBufferObject* vbo = snap.vbo ? snap.vbo->getOrCreateGLBufferObject(contextID) : nullptr;
        if (vbo)
            vas->bindVertexBufferObject(vbo);

        vas->setVertexArray(state, snap.positions.get());
        if (snap.normals)
            vas->setNormalArray(state, snap.normals.get());
        if (snap.colors)
            vas->setColorArray(state, snap.colors.get());
        if (snap.tangents)
            vas->setTexCoordArray(state, 7, snap.tangents.get());
        for (unsigned int u = 0; u < 4; ++u)
            if (snap.uvs[u])
                vas->setTexCoordArray(state, u, snap.uvs[u].get());

        vas->applyDisablingOfVertexAttributes(state);

        osg::GLBufferObject* ebo = snap.ebo ? snap.ebo->getOrCreateGLBufferObject(contextID) : nullptr;
        std::uintptr_t eboBaseOffset = 0;
        const std::uint32_t* clientIndices = nullptr;
        if (ebo)
        {
            vas->bindElementBufferObject(ebo);
            eboBaseOffset = static_cast<std::uintptr_t>(ebo->getOffset(snap.indices->getBufferIndex()));
        }
        else
        {
            clientIndices = snap.indices->asVector().data();
        }

        const auto drawOne = [&](const DrawItem& item) {
            const osg::Matrixd instMV = item.worldMatrix * origMV;
            state.applyModelViewMatrix(instMV);
            if (ebo)
            {
                const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                    eboBaseOffset + static_cast<std::uintptr_t>(item.indexOffset) * sizeof(GLuint));
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(item.indexCount), GL_UNSIGNED_INT, offsetPtr);
            }
            else
            {
                glDrawElements(
                    GL_TRIANGLES, static_cast<GLsizei>(item.indexCount), GL_UNSIGNED_INT, clientIndices + item.indexOffset);
            }
        };

        bool touchedMV = false;

        if (drawState.opaqueShadow())
        {
            // Opaque shadow pass: zero texture binds, zero material uniforms, per-instance frustum cull.
            for (std::size_t ri = firstVisibleRange; ri < activeSlot->subRanges.size(); ++ri)
            {
                const SubBatchRange& r = activeSlot->subRanges[ri];
                if (r.itemCount == 0 || (ri != firstVisibleRange && !BatchStateUtil::intersectsFrustum(r.bounds, frustum)))
                    continue;
                const std::uint32_t endIdx = r.firstItem + r.itemCount;
                for (std::uint32_t ii = r.firstItem; ii < endIdx; ++ii)
                {
                    const DrawItem& item = activeSlot->items[ii];
                    if (item.indexCount == 0 || !BatchStateUtil::intersectsFrustum(item.worldBounds, frustum))
                        continue;
                    drawOne(item);
                    touchedMV = true;
                }
            }
        }
        else
        {
            for (std::size_t ri = firstVisibleRange; ri < activeSlot->subRanges.size(); ++ri)
            {
                const SubBatchRange& r = activeSlot->subRanges[ri];
                if (r.itemCount == 0 || r.subBatchIndex >= snap.subBatches.size())
                    continue;
                if (ri != firstVisibleRange && !BatchStateUtil::intersectsFrustum(r.bounds, frustum))
                    continue;

                const std::uint32_t endIdx = r.firstItem + r.itemCount;
                // Find first visible instance in this sub-batch before binding textures/uniforms.
                std::uint32_t firstVisItem = endIdx;
                for (std::uint32_t ii = r.firstItem; ii < endIdx; ++ii)
                {
                    const DrawItem& item = activeSlot->items[ii];
                    if (item.indexCount > 0 && BatchStateUtil::intersectsFrustum(item.worldBounds, frustum))
                    {
                        firstVisItem = ii;
                        break;
                    }
                }
                if (firstVisItem == endIdx)
                    continue;

                const SubBatchInfo& sub = snap.subBatches[r.subBatchIndex];

                drawState.apply(sub.materialIndex, sub.texUnitMask, sub.textures);

                for (std::uint32_t ii = firstVisItem; ii < endIdx; ++ii)
                {
                    const DrawItem& item = activeSlot->items[ii];
                    if (item.indexCount == 0)
                        continue;
                    if (ii != firstVisItem && !BatchStateUtil::intersectsFrustum(item.worldBounds, frustum))
                        continue;
                    drawOne(item);
                    touchedMV = true;
                }
            }
        }

        // Synchronize and invalidate every touched OSG GL state cache entry before returning.
        if (touchedMV)
            state.applyModelViewMatrix(origMV);

        if (ebo)
            vas->unbindElementBufferObject();
        if (vbo)
            vas->unbindVertexBufferObject();
        if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
        {
            if (ebo)
                ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
            if (vbo)
                ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
        }
        vas->dirty();
        state.dirtyAllVertexArrays();
    }
}
