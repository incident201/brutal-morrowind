#include "dynamicrigidbatch.hpp"

#include <cstddef>
#include <cstdint>
#include <unordered_set>

#include <osg/GLExtensions>
#include <osg/Program>
#include <osg/State>
#include <osg/VertexArrayState>

namespace SceneUtil
{
    DynamicRigidBatchDrawable::DynamicRigidBatchDrawable()
    {
        setUseDisplayList(false);
        setUseVertexBufferObjects(true);
        // Uses a 3-frame lock-free ring buffer with per-slot immutable Snapshot ownership,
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
        setDataVariance(osg::Object::STATIC);
    }

    DynamicRigidBatchDrawable::FrameSlot* DynamicRigidBatchDrawable::acquireWriteSlot(std::uint64_t frameTag)
    {
        FrameSlot& preferred = mFrames[frameTag % kRingSize];
        if (preferred.activeReaders.load(std::memory_order_acquire) == 0)
        {
            // Dekker seq_cst pair with ReaderGuard::tryAcquire guarantees neither
            // x86 store buffers nor ARM64 reordering can let writer and reader overlap.
            preferred.frameTag.store(0, std::memory_order_seq_cst);
            if (preferred.activeReaders.load(std::memory_order_seq_cst) == 0)
                return &preferred;
        }

        FrameSlot* oldestFree = nullptr;
        std::uint64_t oldestTag = UINT64_MAX;
        for (FrameSlot& cand : mFrames)
        {
            if (cand.activeReaders.load(std::memory_order_acquire) != 0)
                continue;
            const std::uint64_t t = cand.frameTag.load(std::memory_order_acquire);
            if (!oldestFree || t < oldestTag)
            {
                oldestFree = &cand;
                oldestTag = t;
            }
        }
        if (oldestFree)
        {
            oldestFree->frameTag.store(0, std::memory_order_seq_cst);
            if (oldestFree->activeReaders.load(std::memory_order_seq_cst) == 0)
                return oldestFree;
        }
        return nullptr;
    }

    void DynamicRigidBatchDrawable::updateBoundsHysteresis(const osg::BoundingBoxf& totalBounds)
    {
        // Hysteresis bounding box (±32u padding) to avoid dirtying parent Group bounds every frame.
        if (!totalBounds.valid())
        {
            if (mPaddedBounds.valid())
            {
                mPaddedBounds.init();
                dirtyBound();
            }
            return;
        }

        constexpr float kPad = 32.f;
        const bool outside = !mPaddedBounds.valid()
            || totalBounds.xMin() < mPaddedBounds.xMin() || totalBounds.xMax() > mPaddedBounds.xMax()
            || totalBounds.yMin() < mPaddedBounds.yMin() || totalBounds.yMax() > mPaddedBounds.yMax()
            || totalBounds.zMin() < mPaddedBounds.zMin() || totalBounds.zMax() > mPaddedBounds.zMax();

        bool shrunkSignificantly = false;
        if (!outside && mPaddedBounds.valid())
        {
            const float curSpan = (totalBounds._max - totalBounds._min).length();
            const float padSpan = (mPaddedBounds._max - mPaddedBounds._min).length();
            shrunkSignificantly = (padSpan > 256.f && curSpan + 2.f * kPad < 0.5f * padSpan);
        }

        if (outside || shrunkSignificantly)
        {
            mPaddedBounds.set(
                totalBounds.xMin() - kPad, totalBounds.yMin() - kPad, totalBounds.zMin() - kPad,
                totalBounds.xMax() + kPad, totalBounds.yMax() + kPad, totalBounds.zMax() + kPad);
            dirtyBound();
        }
    }

    void DynamicRigidBatchDrawable::commitWriteSlot(FrameSlot* slot, std::uint64_t frameTag,
        const std::shared_ptr<const Snapshot>& snapshot, const osg::BoundingBoxf& totalBounds)
    {
        if (!slot)
            return;
        if (slot->snapshot.get() != snapshot.get())
            slot->snapshot = snapshot;
        slot->totalBounds = totalBounds;
        slot->frameTag.store(frameTag, std::memory_order_release);
        mLatestFrameTag.store(frameTag, std::memory_order_release);
        updateBoundsHysteresis(totalBounds);
    }

    void DynamicRigidBatchDrawable::publishFrame(std::uint64_t frameTag, std::shared_ptr<const Snapshot> snapshot,
        std::vector<DrawItem>&& items, std::vector<SubBatchRange>&& subRanges, const osg::BoundingBoxf& totalBounds)
    {
        FrameSlot* slot = acquireWriteSlot(frameTag);
        if (!slot)
            return;
        slot->items = std::move(items);
        slot->subRanges = std::move(subRanges);
        commitWriteSlot(slot, frameTag, snapshot, totalBounds);
    }

    void DynamicRigidBatchDrawable::publishEmpty(std::uint64_t frameTag)
    {
        FrameSlot* slot = acquireWriteSlot(frameTag);
        if (!slot)
            return;
        slot->snapshot.reset();
        slot->items.clear();
        slot->subRanges.clear();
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
        const FrameSlot& slot = mFrames[latest % kRingSize];
        if (slot.frameTag.load(std::memory_order_acquire) != latest || !slot.snapshot)
            return;

        const Snapshot& snap = *slot.snapshot;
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

        struct ReaderGuard
        {
            const FrameSlot* slot = nullptr;
            ReaderGuard() = default;
            ~ReaderGuard()
            {
                if (slot)
                    slot->activeReaders.fetch_sub(1, std::memory_order_release);
            }
            bool tryAcquire(const FrameSlot& cand, std::uint64_t expectedTag)
            {
                cand.activeReaders.fetch_add(1, std::memory_order_seq_cst);
                if (cand.frameTag.load(std::memory_order_seq_cst) == expectedTag)
                {
                    slot = &cand;
                    return true;
                }
                cand.activeReaders.fetch_sub(1, std::memory_order_release);
                return false;
            }
        };

        ReaderGuard readerGuard;
        auto acquireTag = [&](std::uint64_t tag) -> bool {
            if (tag == 0)
                return false;
            if (readerGuard.tryAcquire(mFrames[tag % kRingSize], tag))
                return true;
            for (const FrameSlot& cand : mFrames)
                if (readerGuard.tryAcquire(cand, tag))
                    return true;
            return false;
        };

        if (!acquireTag(targetTag))
            acquireTag(mLatestFrameTag.load(std::memory_order_acquire));

        const FrameSlot* activeSlot = readerGuard.slot;
        if (!activeSlot || !activeSlot->snapshot || activeSlot->items.empty() || activeSlot->subRanges.empty())
            return;

        const Snapshot& snap = *activeSlot->snapshot;
        if (!snap.positions || !snap.indices || snap.subBatches.empty())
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
            if (r.itemCount > 0 && BatchStateUtil::intersectsFrustum(r.bounds, frustum))
            {
                firstVisibleRange = i;
                break;
            }
        }
        if (firstVisibleRange == activeSlot->subRanges.size())
            return;

        const unsigned int contextID = state.getContextID();
        const osg::Program::PerContextProgram* pcp = state.getLastAppliedProgramObject();

        static const unsigned int sAlphaTestShadowsNameID = osg::Uniform::getNameID("alphaTestShadows");
        const bool isOpaqueShadowPass
            = !snap.hasAlphaTest && pcp && pcp->getUniformLocation(sAlphaTestShadowsNameID) >= 0;

        std::uint8_t activeTexUnitMask = isOpaqueShadowPass ? 0u : snap.usedTexUnitMask;
        if (pcp && activeTexUnitMask != 0)
        {
            for (unsigned int u = 0; u < kMaxTexUnits; ++u)
            {
                if ((activeTexUnitMask & (1u << u)) && snap.samplerNameIDs[u] != 0)
                {
                    if (pcp->getUniformLocation(snap.samplerNameIDs[u]) < 0)
                        activeTexUnitMask &= static_cast<std::uint8_t>(~(1u << u));
                }
            }
        }

        osg::VertexArrayState* vas = state.getCurrentVertexArrayState();
        if (!vas)
            return;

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

        std::array<const osg::Texture*, kMaxTexUnits> boundTex{};
        std::uint8_t touchedTexUnits = 0;
        std::uint32_t currentMaterial = UINT32_MAX;
        bool touchedUniforms = false;
        bool touchedMV = false;
        const bool hasMaterials = !isOpaqueShadowPass && pcp && !snap.materials.empty();

        if (isOpaqueShadowPass)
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

                // Apply only changed textures on active units.
                const std::uint8_t subTexMask = sub.texUnitMask & activeTexUnitMask;
                if (subTexMask != 0)
                {
                    for (unsigned int u = 0; u < kMaxTexUnits; ++u)
                    {
                        if ((subTexMask & (1u << u)) == 0)
                            continue;
                        const osg::Texture* tex = sub.textures[u].get();
                        if (tex && tex != boundTex[u])
                        {
                            state.setActiveTextureUnit(u);
                            tex->apply(state);
                            boundTex[u] = tex;
                            touchedTexUnits |= static_cast<std::uint8_t>(1u << u);
                        }
                    }
                }

                // Apply only changed material uniforms.
                if (hasMaterials && sub.materialIndex != currentMaterial && sub.materialIndex < snap.materials.size())
                {
                    for (const auto& u : snap.materials[sub.materialIndex].uniforms)
                    {
                        if (u)
                            pcp->apply(*u);
                    }
                    currentMaterial = sub.materialIndex;
                    touchedUniforms = true;
                }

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
        if (osg::GLExtensions* ext = state.get<osg::GLExtensions>())
        {
            if (ebo)
                ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
            if (vbo)
                ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
        }
        vas->dirty();
        state.dirtyAllVertexArrays();

        if (touchedTexUnits != 0)
        {
            for (unsigned int u = 0; u < kMaxTexUnits; ++u)
            {
                if (touchedTexUnits & (1u << u))
                    state.haveAppliedTextureAttribute(u, boundTex[u]);
            }
            state.setActiveTextureUnit(0);
        }

        if (touchedUniforms && pcp)
        {
            for (const auto& u : snap.baseUniforms)
            {
                if (u)
                    pcp->apply(*u);
            }
            const_cast<osg::Program::PerContextProgram*>(pcp)->resetAppliedUniforms();
        }
    }
}
