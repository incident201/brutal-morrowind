#include "dynamicrigidbatch.hpp"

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
    namespace
    {
        struct RigidStreamPool
        {
            static constexpr std::size_t kPoolSlots = DynamicRigidBatchDrawable::kRingSize;

            struct GLContextSlot
            {
                GLuint vbo = 0;
                GLuint ebo = 0;
                std::size_t vboCapacity = 0;
                std::size_t eboCapacity = 0;
                std::uint64_t uploadedTag = 0;
            };

            struct RingSlot
            {
                std::vector<std::uint8_t> vertexStaging;
                std::vector<std::uint32_t> indexStaging;
                std::size_t usedVertBytes = 0;
                std::size_t usedIndices = 0;
                std::atomic<std::uint64_t> publishedTag{ 0 };
                mutable std::atomic<std::uint32_t> activeReaders{ 0 };
                mutable osg::buffered_object<GLContextSlot> glSlots;
            };

            std::array<RingSlot, kPoolSlots> slots;
            std::uint64_t nextTag = 1;
            std::uint64_t latestCommittedTag = 0;

            static RigidStreamPool& instance()
            {
                static RigidStreamPool sPool;
                return sPool;
            }

            void releaseGLObjects(osg::State* state)
            {
                osg::GLExtensions* ext = state ? state->get<osg::GLExtensions>() : nullptr;
                for (RingSlot& s : slots)
                {
                    if (state)
                    {
                        const unsigned int ctxId = state->getContextID();
                        GLContextSlot& ctx = s.glSlots[ctxId];
                        if (ext && ext->glDeleteBuffers)
                        {
                            if (ctx.vbo != 0)
                                ext->glDeleteBuffers(1, &ctx.vbo);
                            if (ctx.ebo != 0)
                                ext->glDeleteBuffers(1, &ctx.ebo);
                        }
                        ctx = GLContextSlot{};
                    }
                    else
                    {
                        for (unsigned int i = 0; i < s.glSlots.size(); ++i)
                            s.glSlots[i] = GLContextSlot{};
                    }
                }
            }

            DynamicRigidBatchDrawable::StreamPoolReservation beginFrame(
                std::uint64_t frameTag, std::size_t totalVertBytes, std::size_t totalIndices)
            {
                DynamicRigidBatchDrawable::StreamPoolReservation res;
                if (totalVertBytes == 0 || totalIndices == 0)
                    return res;

                unsigned int chosen = static_cast<unsigned int>(frameTag % kPoolSlots);
                RingSlot* target = nullptr;
                auto tryClaim = [&](unsigned int idx) -> bool {
                    RingSlot& s = slots[idx];
                    if (s.activeReaders.load(std::memory_order_acquire) != 0)
                        return false;
                    const std::uint64_t prevTag = s.publishedTag.load(std::memory_order_relaxed);
                    if (prevTag != 0 && prevTag == latestCommittedTag)
                        return false;
                    s.publishedTag.store(0, std::memory_order_seq_cst);
                    if (s.activeReaders.load(std::memory_order_seq_cst) == 0)
                    {
                        chosen = idx;
                        target = &s;
                        return true;
                    }
                    // Restore previous tag if a reader entered before our store(0).
                    s.publishedTag.store(prevTag, std::memory_order_release);
                    return false;
                };

                if (!tryClaim(chosen))
                {
                    // Fall back to oldest published slot first so we never steal an active frame.
                    std::array<unsigned int, kPoolSlots> order{};
                    for (unsigned int i = 0; i < kPoolSlots; ++i)
                        order[i] = i;
                    std::sort(order.begin(), order.end(), [&](unsigned int a, unsigned int b) {
                        return slots[a].publishedTag.load(std::memory_order_relaxed)
                            < slots[b].publishedTag.load(std::memory_order_relaxed);
                    });
                    for (unsigned int i : order)
                    {
                        if (i != chosen && tryClaim(i))
                            break;
                    }
                }
                if (!target)
                    return res;

                if (target->vertexStaging.size() < totalVertBytes)
                    target->vertexStaging.resize(
                        std::max<std::size_t>(totalVertBytes, std::max<std::size_t>(256u * 1024u, target->vertexStaging.size() * 2)));
                if (target->indexStaging.size() < totalIndices)
                    target->indexStaging.resize(
                        std::max<std::size_t>(totalIndices, std::max<std::size_t>(32u * 1024u, target->indexStaging.size() * 2)));

                target->usedVertBytes = totalVertBytes;
                target->usedIndices = totalIndices;

                res.slotIndex = chosen;
                res.tag = nextTag++;
                res.vertexBase = target->vertexStaging.data();
                res.indexBase = target->indexStaging.data();
                res.valid = true;
                return res;
            }

            void commitFrame(const DynamicRigidBatchDrawable::StreamPoolReservation& res)
            {
                if (!res.valid || res.slotIndex >= kPoolSlots)
                    return;
                latestCommittedTag = res.tag;
                slots[res.slotIndex].publishedTag.store(res.tag, std::memory_order_release);
            }

            struct PoolReadGuard
            {
                const RingSlot* slot = nullptr;
                ~PoolReadGuard()
                {
                    if (slot)
                        slot->activeReaders.fetch_sub(1, std::memory_order_release);
                }
            };

            bool acquireAndBind(unsigned int slotIdx, std::uint64_t expectedTag, osg::State& state,
                PoolReadGuard& guard) const
            {
                if (slotIdx >= kPoolSlots || expectedTag == 0)
                    return false;
                const RingSlot& s = slots[slotIdx];
                s.activeReaders.fetch_add(1, std::memory_order_seq_cst);
                if (s.publishedTag.load(std::memory_order_seq_cst) != expectedTag
                    || s.usedVertBytes == 0 || s.usedIndices == 0)
                {
                    s.activeReaders.fetch_sub(1, std::memory_order_release);
                    return false;
                }
                guard.slot = &s;

                osg::GLExtensions* ext = state.get<osg::GLExtensions>();
                if (!ext || !ext->glGenBuffers || !ext->glBindBuffer || !ext->glBufferData
                    || !ext->glBufferSubData)
                    return false;

                GLContextSlot& ctx = s.glSlots[state.getContextID()];
                if (ctx.vbo == 0)
                    ext->glGenBuffers(1, &ctx.vbo);
                if (ctx.ebo == 0)
                    ext->glGenBuffers(1, &ctx.ebo);
                if (ctx.vbo == 0 || ctx.ebo == 0)
                    return false;

                ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, ctx.vbo);
                ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, ctx.ebo);
                if (ctx.uploadedTag != expectedTag)
                {
                    if (s.usedVertBytes > ctx.vboCapacity)
                    {
                        ctx.vboCapacity = std::max<std::size_t>(256u * 1024u, std::max(s.usedVertBytes, ctx.vboCapacity * 2));
                        ext->glBufferData(
                            GL_ARRAY_BUFFER_ARB, static_cast<std::ptrdiff_t>(ctx.vboCapacity), nullptr, GL_STREAM_DRAW_ARB);
                    }
                    ext->glBufferSubData(
                        GL_ARRAY_BUFFER_ARB, 0, static_cast<std::ptrdiff_t>(s.usedVertBytes), s.vertexStaging.data());

                    const std::size_t indexBytes = s.usedIndices * sizeof(std::uint32_t);
                    if (indexBytes > ctx.eboCapacity)
                    {
                        ctx.eboCapacity = std::max<std::size_t>(128u * 1024u, std::max(indexBytes, ctx.eboCapacity * 2));
                        ext->glBufferData(
                            GL_ELEMENT_ARRAY_BUFFER_ARB, static_cast<std::ptrdiff_t>(ctx.eboCapacity), nullptr, GL_STREAM_DRAW_ARB);
                    }
                    ext->glBufferSubData(
                        GL_ELEMENT_ARRAY_BUFFER_ARB, 0, static_cast<std::ptrdiff_t>(indexBytes), s.indexStaging.data());

                    ctx.uploadedTag = expectedTag;
                }
                return true;
            }
        };
    }

    DynamicRigidBatchDrawable::StreamPoolReservation DynamicRigidBatchDrawable::beginStreamFrame(
        std::uint64_t frameTag, std::size_t totalVertexBytes, std::size_t totalIndexCount)
    {
        return RigidStreamPool::instance().beginFrame(frameTag, totalVertexBytes, totalIndexCount);
    }

    void DynamicRigidBatchDrawable::commitStreamFrame(const StreamPoolReservation& res)
    {
        RigidStreamPool::instance().commitFrame(res);
    }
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
        const std::uint64_t latest = mLatestFrameTag.load(std::memory_order_relaxed);
        auto tryClaimSlot = [&](FrameSlot& cand) -> bool {
            if (cand.activeReaders.load(std::memory_order_acquire) != 0)
                return false;
            const std::uint64_t prevTag = cand.frameTag.load(std::memory_order_relaxed);
            if (prevTag != 0 && prevTag == latest)
                return false;
            // Dekker seq_cst pair with ReaderGuard::tryAcquire guarantees neither
            // x86 store buffers nor ARM64 reordering can let writer and reader overlap.
            cand.frameTag.store(0, std::memory_order_seq_cst);
            if (cand.activeReaders.load(std::memory_order_seq_cst) == 0)
                return true;
            cand.frameTag.store(prevTag, std::memory_order_release);
            return false;
        };

        FrameSlot& preferred = mFrames[frameTag % kRingSize];
        if (tryClaimSlot(preferred))
            return &preferred;

        std::array<FrameSlot*, kRingSize> order{};
        for (std::size_t i = 0; i < kRingSize; ++i)
            order[i] = &mFrames[i];
        std::sort(order.begin(), order.end(), [](const FrameSlot* a, const FrameSlot* b) {
            return a->frameTag.load(std::memory_order_relaxed) < b->frameTag.load(std::memory_order_relaxed);
        });
        for (FrameSlot* cand : order)
        {
            if (cand != &preferred && tryClaimSlot(*cand))
                return cand;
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
        slot->merged = MergedStreamBinding{};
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
        const FrameSlot* lockedSlot = nullptr;
        auto tryLock = [&](const FrameSlot& cand) -> bool {
            cand.activeReaders.fetch_add(1, std::memory_order_seq_cst);
            if (cand.frameTag.load(std::memory_order_seq_cst) == latest)
            {
                lockedSlot = &cand;
                return true;
            }
            cand.activeReaders.fetch_sub(1, std::memory_order_release);
            return false;
        };
        if (!tryLock(mFrames[latest % kRingSize]))
        {
            for (const FrameSlot& cand : mFrames)
                if (tryLock(cand))
                    break;
        }
        if (!lockedSlot)
            return;
        struct UnlockGuard
        {
            const FrameSlot* slot;
            ~UnlockGuard() { slot->activeReaders.fetch_sub(1, std::memory_order_release); }
        } guard{ lockedSlot };
        if (!lockedSlot->snapshot)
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
        RigidStreamPool::instance().releaseGLObjects(state);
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

        std::array<const osg::Texture*, kMaxTexUnits> boundTex{};
        std::uint8_t touchedTexUnits = 0;
        std::uint32_t currentMaterial = UINT32_MAX;
        bool touchedUniforms = false;
        const bool hasMaterials = !isOpaqueShadowPass && pcp && !snap.materials.empty();

        if (useMerged)
        {
            const MergedStreamBinding& mb = activeSlot->merged;
            vas->unbindVertexBufferObject();
            vas->unbindElementBufferObject();

            RigidStreamPool::PoolReadGuard poolGuard;
            if (!RigidStreamPool::instance().acquireAndBind(mb.poolSlot, mb.poolTag, state, poolGuard))
                return;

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
            if (isOpaqueShadowPass)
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
                                if (state.setActiveTextureUnit(u))
                                {
                                    tex->apply(state);
                                    boundTex[u] = tex;
                                    touchedTexUnits |= static_cast<std::uint8_t>(1u << u);
                                }
                            }
                        }
                    }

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

                    const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                        eboBaseOffset + static_cast<std::uintptr_t>(r.mergedIndexOffset) * sizeof(GLuint));
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(r.mergedIndexCount), GL_UNSIGNED_INT, offsetPtr);
                }
            }

            if (osg::GLExtensions* ext = state.get<osg::GLExtensions>())
            {
                ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
                ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
            }
            vas->dirty();
            state.dirtyAllVertexArrays();

            if (touchedTexUnits != 0)
            {
                for (unsigned int u = 0; u < kMaxTexUnits; ++u)
                {
                    if (touchedTexUnits & (1u << u))
                        state.haveAppliedTextureAttribute(u, osg::StateAttribute::TEXTURE);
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
            }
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
                            if (state.setActiveTextureUnit(u))
                            {
                                tex->apply(state);
                                boundTex[u] = tex;
                                touchedTexUnits |= static_cast<std::uint8_t>(1u << u);
                            }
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
                    state.haveAppliedTextureAttribute(u, osg::StateAttribute::TEXTURE);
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
        }
    }
}
