#ifndef OPENMW_SCENEUTIL_BATCHDRAWSTATE_H
#define OPENMW_SCENEUTIL_BATCHDRAWSTATE_H

#include "batchmaterial.hpp"

#include <osg/Program>
#include <osg/State>

namespace SceneUtil
{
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
            if (mOpaqueShadow || !mActiveUnits)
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
            if (mProgram && material != mCurrentMaterial && material < mMaterials.size())
            {
                for (const auto& uniform : mMaterials[material].uniforms)
                    if (uniform)
                        mProgram->apply(*uniform);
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
            if (mCurrentMaterial != UINT32_MAX)
                for (const auto& uniform : mDefaults)
                    if (uniform)
                        mProgram->apply(*uniform);
        }

    private:
        osg::State& mState;
        const osg::Program::PerContextProgram* mProgram;
        const std::vector<MaterialUniformSet>& mMaterials;
        const std::vector<osg::ref_ptr<const osg::Uniform>>& mDefaults;
        std::array<const osg::Texture*, BatchTextureUnits> mBound{};
        std::uint32_t mCurrentMaterial = UINT32_MAX;
        std::uint8_t mActiveUnits;
        std::uint8_t mTouched = 0;
        bool mOpaqueShadow = false;
    };
}

#endif
