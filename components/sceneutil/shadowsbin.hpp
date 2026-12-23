#ifndef OPENMW_COMPONENTS_SCENEUTIL_SHADOWBIN_H
#define OPENMW_COMPONENTS_SCENEUTIL_SHADOWBIN_H

#include <array>
#include <cstddef>
#include <optional>
#include <osgUtil/RenderBin>
#include <span>
#include <unordered_set>
#include <vector>

namespace osg
{
    class AlphaFunc;
    class Program;
    class StateSet;
}

namespace SceneUtil
{
    class Material;

    /// renderbin which culls redundant state for shadow map rendering
    class ShadowsBin : public osgUtil::RenderBin
    {
    public:
        template <class T>
        using Array = std::array<T, GL_ALWAYS - GL_NEVER + 1>;

        using CastingPrograms = Array<osg::ref_ptr<osg::Program>>;

        META_Object(SceneUtil, ShadowsBin)
        ShadowsBin(const CastingPrograms& castingPrograms);
        ShadowsBin(const ShadowsBin& rhs, const osg::CopyOp& copyop)
            : osgUtil::RenderBin(rhs, copyop)
            , mNoTestStateSet(rhs.mNoTestStateSet)
            , mShaderAlphaTestStateSet(rhs.mShaderAlphaTestStateSet)
            , mAlphaFuncShaders(rhs.mAlphaFuncShaders)
        {
        }

        void sortImplementation() override;
        void drawImplementation(osg::RenderInfo& renderInfo, osgUtil::RenderLeaf*& previous) override;

        void reset() override;

        // Where sorting puts the leaves of a state graph that casts shadows.
        struct Placement
        {
            bool mKeepsOwnState = false;
            const osg::StateSet* mAlphaBlendTest = nullptr;
            const osg::StateSet* mAlphaFuncShader = nullptr;
        };

        // The shadow casting leaves of a scene culled once for several shadow maps.
        class SharedLeaves
        {
        public:
            const std::vector<osgUtil::RenderLeaf*>& get() const { return mLeaves; }
            void clear();

        private:
            friend class ShadowsBin;

            struct Group
            {
                std::size_t mStateSetPathEnd;
                std::size_t mLeavesEnd;
                Placement mPlacement;
            };

            std::vector<osgUtil::RenderLeaf*> mLeaves;
            // Empty when the root of the scene is above the shadow map's graph.
            std::vector<const osg::StateSet*> mSceneRootPath;
            std::vector<const osg::StateSet*> mStateSetPaths;
            std::vector<Group> mGroups;

            // Reusable scratch storage across frames to avoid per-frame heap allocations.
            std::vector<const osg::StateSet*> mScratchPath;
            std::unordered_set<osgUtil::StateGraph*> mScratchUninteresting;
            std::vector<osgUtil::StateGraph*> mScratchReturnPath;
        };

        bool collectLeaves(osgUtil::StateGraph& stateGraph, SharedLeaves& result) const;

        // Adds the leaves where sorting would have put them, so this bin doesn't need sorting anymore.
        // There has to be one entry for each shared leaf, null if it's outside of this bin's shadow map.
        bool splice(const SharedLeaves& sharedLeaves, std::span<osgUtil::RenderLeaf* const> shadowMapLeaves,
            osgUtil::StateGraph& shadowMapStateGraph);

        struct State
        {
            State()
                : mAlphaBlend(false)
                , mAlphaBlendOverride(false)
                , mAlphaFunc(nullptr)
                , mAlphaFuncOverride(false)
                , mMaterial(nullptr)
                , mMaterialOverride(false)
                , mImportantState(false)
            {
            }

            bool mAlphaBlend;
            bool mAlphaBlendOverride;
            osg::AlphaFunc* mAlphaFunc;
            bool mAlphaFuncOverride;
            SceneUtil::Material* mMaterial;
            bool mMaterialOverride;
            bool mImportantState;
            bool needTexture() const;
            bool needShadows() const;
            // A state is interesting if there's anything about it that might affect whether we can optimise child state
            bool interesting() const
            {
                return !needShadows() || needTexture() || mAlphaBlendOverride || mAlphaFuncOverride || mMaterialOverride
                    || mImportantState;
            }
        };

        osgUtil::StateGraph* cullStateGraph(osgUtil::StateGraph* sg, osgUtil::StateGraph* root,
            std::unordered_set<osgUtil::StateGraph*>& uninteresting, bool cullFaceOverridden,
            std::vector<osgUtil::StateGraph*>& returnPath);

    private:
        struct SharedLeavesCollector;

        ShadowsBin() {}

        std::optional<Placement> getPlacement(osgUtil::StateGraph* sg,
            std::unordered_set<osgUtil::StateGraph*>& uninteresting, bool cullFaceOverridden,
            std::vector<osgUtil::StateGraph*>& returnPath) const;

        // Leaves that don't need their own state are moved to a child of this graph,
        // so they keep the state set on the root of the scene.
        static osgUtil::StateGraph* findSceneRoot(osgUtil::StateGraph* stateGraph);
        static bool isCullFaceOverridden(const osgUtil::StateGraph* sceneRoot);

        osg::ref_ptr<osg::StateSet> mNoTestStateSet;
        osg::ref_ptr<osg::StateSet> mShaderAlphaTestStateSet;

        Array<osg::ref_ptr<osg::StateSet>> mAlphaFuncShaders;

        bool mSorted = false;
    };
}

#endif
