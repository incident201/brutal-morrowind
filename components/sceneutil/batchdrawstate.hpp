#ifndef OPENMW_SCENEUTIL_BATCHDRAWSTATE_H
#define OPENMW_SCENEUTIL_BATCHDRAWSTATE_H

#include "batchmaterial.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include <osg/GLExtensions>
#include <osg/Program>
#include <osg/State>
#include <osg/VertexArrayState>

namespace SceneUtil
{
    // Shared VertexArrayState + GL VBO/EBO synchronization helpers used by every custom
    // batch drawable so VBO support flags, texcoord dispatcher slots, null-buffer fallbacks,
    // and attribute cleanup stay consistent across OSG 3.6 and strict AMD/NVIDIA drivers.
    namespace BatchVertexArrayUtil
    {
        inline void restoreVboSupport(osg::State& state, osg::VertexArrayState& vas)
        {
            vas.setVertexBufferObjectSupported(state.useVertexBufferObject(true));
        }

        inline void ensureTexCoordUnits(osg::VertexArrayState& vas, unsigned int minUnits)
        {
            if (vas._texCoordArrays.size() < minUnits)
                vas.assignTexCoordArrayDispatcher(minUnits);
        }

        inline void bindOrUnbindVbo(osg::State& state, osg::VertexArrayState& vas, osg::GLBufferObject* vbo)
        {
            if (vbo)
            {
                vas.bindVertexBufferObject(vbo);
                return;
            }
            vas.unbindVertexBufferObject();
            if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
                ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
        }

        inline void bindOrUnbindEbo(osg::State& state, osg::VertexArrayState& vas, osg::GLBufferObject* ebo)
        {
            if (ebo)
            {
                vas.bindElementBufferObject(ebo);
                return;
            }
            vas.unbindElementBufferObject();
            if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
                ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
        }

        inline void cleanup(osg::State& state, osg::VertexArrayState& vas)
        {
            vas.lazyDisablingOfVertexAttributes();
            vas.applyDisablingOfVertexAttributes(state);
            vas.unbindElementBufferObject();
            vas.unbindVertexBufferObject();
            if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
            {
                ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
                ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
            }
            vas.dirty();
            state.dirtyAllVertexArrays();
        }
    }
    // One instance per draw pass. OSG still owns the program and inherited state.
    // Textures and uniforms applied directly to GL must be reconciled on every exit.
    class BatchDrawState
    {
    public:
        template <class Snapshot>
        BatchDrawState(osg::State& state, const Snapshot& snapshot)
            : mState(state)
            , mProgram(state.getLastAppliedProgramObject())
            , mMaterials(snapshot.materials)
            , mDefaults(snapshot.baseUniforms)
            , mActiveUnits(snapshot.usedTexUnitMask)
        {
            if (!mProgram)
                return;
            static const unsigned int shadowId = osg::Uniform::getNameID("alphaTestShadows");
            mOpaqueShadow = !snapshot.hasAlphaTest && mProgram->getUniformLocation(shadowId) >= 0;
            if (mOpaqueShadow)
                return;

            // Capture inherited ancestor uniforms from OSG's state stack (e.g. GlowUpdater
            // envMapColor on mObjectRoot or ShadowsBin useDiffuseMapForShadowAlpha) so
            // sub-batches without an override inherit them and ~BatchDrawState restores them.
            if (!mDefaults.empty())
            {
                const auto& umap = mState.getUniformMap();
                const std::size_t count = std::min(mDefaults.size(), mRestoreUniforms.size());
                for (std::size_t i = 0; i < count; ++i)
                {
                    const osg::Uniform* fallback = mDefaults[i].get();
                    mRestoreUniforms[i] = fallback;
                    if (!fallback)
                        continue;
                    if (auto it = umap.find(fallback->getName());
                        it != umap.end() && !it->second.uniformVec.empty())
                    {
                        const auto& top = it->second.uniformVec.back();
                        if (top.first)
                        {
                            mRestoreUniforms[i] = top.first;
                            if (top.second & osg::StateAttribute::OVERRIDE)
                                mLockedMask |= (1u << i);
                        }
                    }
                }
            }

            if (!mActiveUnits)
                return;
            for (unsigned int unit = 0; unit < BatchTextureUnits; ++unit)
            {
                const auto sampler = snapshot.samplerNameIDs[unit];
                if ((mActiveUnits & (1u << unit)) && sampler && mProgram->getUniformLocation(sampler) < 0)
                    mActiveUnits &= static_cast<std::uint8_t>(~(1u << unit));
            }
        }

        BatchDrawState(const BatchDrawState&) = delete;
        BatchDrawState& operator=(const BatchDrawState&) = delete;

        bool opaqueShadow() const { return mOpaqueShadow; }

        void apply(std::uint32_t material, std::uint8_t textureMask, const BatchTextures& textures)
        {
            if (mOpaqueShadow)
                return;
            if (mProgram && material != mCurrentMaterial && material < mMaterials.size())
            {
                const auto& uniforms = mMaterials[material].uniforms;
                for (std::size_t i = 0; i < uniforms.size(); ++i)
                {
                    if (i < mRestoreUniforms.size() && (mLockedMask & (1u << i)))
                        continue;
                    const osg::Uniform* uniform = uniforms[i].get();
                    if (!uniform)
                    {
                        if (i < mRestoreUniforms.size())
                            uniform = mRestoreUniforms[i];
                        else if (i < mDefaults.size())
                            uniform = mDefaults[i].get();
                    }
                    if (uniform)
                        mProgram->apply(*uniform);
                }
                mCurrentMaterial = material;
            }
            const auto mask = textureMask & mActiveUnits;
            if (!mask)
                return;
            for (unsigned int unit = 0; unit < BatchTextureUnits; ++unit)
            {
                if (!(mask & (1u << unit)))
                    continue;
                const auto* texture = textures[unit].get();
                if (texture && texture != mBound[unit] && mState.setActiveTextureUnit(unit))
                {
                    texture->apply(mState);
                    mBound[unit] = texture;
                    mTouched |= static_cast<std::uint8_t>(1u << unit);
                }
            }
        }

        ~BatchDrawState()
        {
            if (mTouched)
            {
                for (unsigned int unit = 0; unit < BatchTextureUnits; ++unit)
                    if (mTouched & (1u << unit))
                        mState.haveAppliedTextureAttribute(unit, osg::StateAttribute::TEXTURE);
                if (mTouched > 1)
                    mState.setActiveTextureUnit(0);
            }
            if (!mOpaqueShadow && mProgram && mCurrentMaterial != UINT32_MAX)
            {
                for (std::size_t i = 0; i < mDefaults.size(); ++i)
                {
                    if (i < mRestoreUniforms.size() && (mLockedMask & (1u << i)))
                        continue;
                    const osg::Uniform* uniform
                        = (i < mRestoreUniforms.size()) ? mRestoreUniforms[i] : mDefaults[i].get();
                    if (uniform)
                        mProgram->apply(*uniform);
                }
            }
        }

    private:
        static constexpr std::size_t kMaxInlineDefaults = 16;

        osg::State& mState;
        const osg::Program::PerContextProgram* mProgram;
        const std::vector<MaterialUniformSet>& mMaterials;
        const std::vector<osg::ref_ptr<const osg::Uniform>>& mDefaults;
        std::array<const osg::Uniform*, kMaxInlineDefaults> mRestoreUniforms{};
        std::array<const osg::Texture*, BatchTextureUnits> mBound{};
        std::uint32_t mCurrentMaterial = UINT32_MAX;
        std::uint32_t mLockedMask = 0;
        std::uint8_t mActiveUnits;
        std::uint8_t mTouched = 0;
        bool mOpaqueShadow = false;
    };
}

#endif
