#include "skinbatchdrawables.hpp"

#include "batchdrawstate.hpp"

#include <osg/GLExtensions>
#include <osg/VertexArrayState>

namespace SceneUtil
{
    void DynamicSkinDrawable::drawImplementation(osg::RenderInfo& renderInfo) const
    {
        const auto snap = mSnapshot;
        if (!snap || !snap->indices || snap->totalIndices == 0 || snap->subBatches.empty() || !renderInfo.getState())
            return;

        osg::State& state = *renderInfo.getState();
        const unsigned int contextID = state.getContextID();
        std::uint64_t targetTag = 0;
        if (const osg::FrameStamp* fs = state.getFrameStamp())
            targetTag = fs->getFrameNumber();
        BatchReadGuard bindingGuard;
        const auto* binding = bindingGuard.find(mFrames, targetTag);
        if (!binding)
            binding = bindingGuard.find(mFrames, mLatestFrameTag.load(std::memory_order_acquire));
        if (!binding)
            return;
        const FrameBinding& fb = *binding;

        osg::VertexArrayState* vas = state.getCurrentVertexArrayState();
        if (!vas)
            return;

        // Ensure OSG's cached VBO binding is cleared before we bind the streaming VBO.
        vas->unbindVertexBufferObject();
        BatchReadGuard poolGuard;
        const GLuint streamVbo = BatchStream::skin().ensureUploaded(fb.poolSlot, fb.poolTag, state, poolGuard);
        if (streamVbo == 0)
        {
            if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
                ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
            vas->dirty();
            state.dirtyAllVertexArrays();
            return;
        }

        BatchDrawState drawState(state, *snap);

        if (snap->hasTangents || snap->uvs[1] || snap->uvs[2] || snap->uvs[3])
            vas->assignTexCoordArrayDispatcher(8);

        // Explicitly clear cached array pointers on dynamic attributes so OSG's raw-pointer
        // setArray() overload always enables & dispatches against our bound streaming VBO
        // instead of early-returning to disable a previously-bound osg::Array.
        vas->dirty();
        vas->lazyDisablingOfVertexAttributes();
        vas->disableVertexArray(state);
        if (snap->hasNormals)
            vas->disableNormalArray(state);
        if (snap->hasTangents)
            vas->disableTexCoordArray(state, 7);

        vas->setVertexArray(state, 3, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(fb.posOffset));
        if (snap->hasNormals)
            vas->setNormalArray(state, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(fb.normOffset));
        if (snap->hasTangents)
            vas->setTexCoordArray(state, 7, 4, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(fb.tangOffset));

        osg::GLBufferObject* staticVbo
            = snap->staticVbo ? snap->staticVbo->getOrCreateGLBufferObject(contextID) : nullptr;
        if (staticVbo)
            vas->bindVertexBufferObject(staticVbo);

        if (snap->colors)
            vas->setColorArray(state, snap->colors.get());
        for (unsigned int u = 0; u < 4; ++u)
            if (snap->uvs[u])
                vas->setTexCoordArray(state, u, snap->uvs[u].get());

        vas->applyDisablingOfVertexAttributes(state);

        osg::GLBufferObject* ebo = snap->ebo ? snap->ebo->getOrCreateGLBufferObject(contextID) : nullptr;
        std::uintptr_t eboBaseOffset = 0;
        const std::uint32_t* clientIndices = nullptr;
        if (ebo)
        {
            vas->bindElementBufferObject(ebo);
            eboBaseOffset = static_cast<std::uintptr_t>(ebo->getOffset(snap->indices->getBufferIndex()));
        }
        else
        {
            clientIndices = snap->indices->asVector().data();
        }

        if (drawState.opaqueShadow())
        {
            // Single draw call for the entire actor partition in opaque shadow cascades.
            if (ebo)
            {
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(snap->totalIndices), GL_UNSIGNED_INT,
                    reinterpret_cast<const GLvoid*>(eboBaseOffset));
            }
            else
            {
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(snap->totalIndices), GL_UNSIGNED_INT, clientIndices);
            }
        }
        else
        {
            for (const SubBatch& sub : snap->subBatches)
            {
                if (sub.indexCount == 0)
                    continue;
                drawState.apply(sub.materialIndex, sub.texUnitMask, sub.textures);
                if (ebo)
                {
                    const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                        eboBaseOffset + static_cast<std::uintptr_t>(sub.indexOffset) * sizeof(GLuint));
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT, offsetPtr);
                }
                else
                {
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT,
                        clientIndices + sub.indexOffset);
                }
            }
        }

        // Synchronize / invalidate all touched OSG GL state caches on exit.
        if (ebo)
            vas->unbindElementBufferObject();
        if (staticVbo)
            vas->unbindVertexBufferObject();
        if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
            ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
        vas->dirty();
        state.dirtyAllVertexArrays();
    }

    void WorldSkinDrawable::drawImplementation(osg::RenderInfo& renderInfo) const
    {
        if (!renderInfo.getState())
            return;
        osg::State& state = *renderInfo.getState();

        std::uint64_t targetTag = 0;
        if (const osg::FrameStamp* fs = state.getFrameStamp())
            targetTag = fs->getFrameNumber();

        BatchReadGuard guard;
        const auto* published = guard.find(mFrames, targetTag);
        if (!published)
            published = guard.find(mFrames, mLatestFrameTag.load(std::memory_order_acquire));
        if (!published)
            return;
        const FrameSlot& slot = *published;
        if (slot.poolTag == 0 || slot.totalIndices == 0 || slot.subBatches.empty())
            return;

        osg::VertexArrayState* vas = state.getCurrentVertexArrayState();
        if (!vas)
            return;

        vas->unbindVertexBufferObject();
        vas->unbindElementBufferObject();
        BatchReadGuard poolGuard;
        const GLuint streamVbo
            = BatchStream::skin().ensureUploaded(slot.poolSlot, slot.poolTag, state, poolGuard, true);
        if (streamVbo == 0)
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

        BatchDrawState drawState(state, slot);

        if (slot.hasTangents || (slot.uvMask & 0xEu))
            vas->assignTexCoordArrayDispatcher(8);

        vas->dirty();
        vas->lazyDisablingOfVertexAttributes();
        vas->disableVertexArray(state);
        if (slot.hasNormals)
            vas->disableNormalArray(state);
        if (slot.hasTangents)
            vas->disableTexCoordArray(state, 7);
        if (slot.hasColors)
            vas->disableColorArray(state);
        for (unsigned int u = 0; u < 4; ++u)
            if (slot.uvMask & (1u << u))
                vas->disableTexCoordArray(state, u);

        vas->setVertexArray(state, 3, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.posOffset));
        if (slot.hasNormals)
            vas->setNormalArray(state, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.normOffset));
        if (slot.hasTangents)
            vas->setTexCoordArray(state, 7, 4, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.tangOffset));
        if (slot.hasColors)
            vas->setColorArray(state, 4, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.colorOffset));
        for (unsigned int u = 0; u < 4; ++u)
            if (slot.uvMask & (1u << u))
                vas->setTexCoordArray(state, u, 2, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.uvOffsets[u]));

        vas->applyDisablingOfVertexAttributes(state);

        if (drawState.opaqueShadow())
        {
            const GLvoid* offsetPtr
                = reinterpret_cast<const GLvoid*>(static_cast<std::uintptr_t>(slot.indexBaseOffset) * sizeof(GLuint));
            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(slot.totalIndices), GL_UNSIGNED_INT, offsetPtr);
        }
        else
        {
            for (const DynamicSkinDrawable::SubBatch& sub : slot.subBatches)
            {
                if (sub.indexCount == 0)
                    continue;
                drawState.apply(sub.materialIndex, sub.texUnitMask, sub.textures);
                const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                    static_cast<std::uintptr_t>(slot.indexBaseOffset + sub.indexOffset) * sizeof(GLuint));
                glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT, offsetPtr);
            }
        }

        if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
        {
            ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
            ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
        }
        vas->dirty();
        state.dirtyAllVertexArrays();
    }
}
