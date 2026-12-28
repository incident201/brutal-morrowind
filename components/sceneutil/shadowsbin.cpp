#include "shadowsbin.hpp"

#include <cassert>
#include <unordered_set>

#include <osg/AlphaFunc>
#include <osg/Program>
#include <osg/StateSet>
#include <osgUtil/RenderLeaf>
#include <osgUtil/StateGraph>

#include <components/sceneutil/material.hpp>

using namespace osgUtil;

namespace
{
    template <typename T>
    inline void accumulateState(T& currentValue, T newValue, bool& isOverride, unsigned int overrideFlags)
    {
        if (isOverride && !(overrideFlags & osg::StateAttribute::PROTECTED))
            return;

        if (overrideFlags & osg::StateAttribute::OVERRIDE)
            isOverride = true;

        currentValue = newValue;
    }

    inline void accumulateModeState(const osg::StateSet* ss, bool& currentValue, bool& isOverride, int mode)
    {
        const osg::StateSet::ModeList& l = ss->getModeList();
        osg::StateSet::ModeList::const_iterator mf = l.find(mode);
        if (mf == l.end())
            return;
        unsigned int flags = mf->second;
        bool newValue = flags & osg::StateAttribute::ON;
        accumulateState(currentValue, newValue, isOverride, flags);
    }

    inline bool materialNeedShadows(SceneUtil::Material* m)
    {
        // I'm pretty sure this needs to check the colour mode - vertex colours might override this value.
        return m->getDiffuse().a() > 0.5;
    }
}

namespace SceneUtil
{

    ShadowsBin::ShadowsBin(const CastingPrograms& castingPrograms)
    {
        mNoTestStateSet = new osg::StateSet;
        mNoTestStateSet->addUniform(new osg::Uniform("useDiffuseMapForShadowAlpha", false));
        mNoTestStateSet->addUniform(new osg::Uniform("alphaTestShadows", false));

        mShaderAlphaTestStateSet = new osg::StateSet;
        mShaderAlphaTestStateSet->addUniform(new osg::Uniform("alphaTestShadows", true));
        mShaderAlphaTestStateSet->addUniform(new osg::Uniform("useDiffuseMapForShadowAlpha", true));
        mShaderAlphaTestStateSet->setMode(
            GL_BLEND, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED | osg::StateAttribute::OVERRIDE);

        for (size_t i = 0; i < castingPrograms.size(); ++i)
        {
            mAlphaFuncShaders[i] = new osg::StateSet;
            mAlphaFuncShaders[i]->setAttribute(castingPrograms[i],
                osg::StateAttribute::ON | osg::StateAttribute::PROTECTED | osg::StateAttribute::OVERRIDE);
        }
    }

    std::optional<ShadowsBin::Placement> ShadowsBin::getPlacement(StateGraph* sg,
        std::unordered_set<StateGraph*>& uninterestingCache, bool cullFaceOverridden,
        std::vector<StateGraph*>& returnPath) const
    {
        returnPath.clear();
        State state;
        StateGraph* sgNew = sg;
        do
        {
            if (uninterestingCache.contains(sgNew))
                break;
            returnPath.push_back(sgNew);
            sgNew = sgNew->_parent;
        } while (sgNew);

        for (auto itr = returnPath.rbegin(); itr != returnPath.rend(); ++itr)
        {
            const osg::StateSet* ss = (*itr)->getStateSet();
            if (!ss)
                continue;

            accumulateModeState(ss, state.mAlphaBlend, state.mAlphaBlendOverride, GL_BLEND);

            const osg::StateSet::AttributeList& attributes = ss->getAttributeList();
            osg::StateSet::AttributeList::const_iterator found
                = attributes.find(std::make_pair(osg::StateAttribute::MATERIAL, 0));
            if (found != attributes.end())
            {
                const osg::StateSet::RefAttributePair& rap = found->second;
                accumulateState(state.mMaterial, static_cast<SceneUtil::Material*>(rap.first.get()),
                    state.mMaterialOverride, rap.second);
                if (state.mMaterial && !materialNeedShadows(state.mMaterial))
                    state.mMaterial = nullptr;
            }

            found = attributes.find(std::make_pair(osg::StateAttribute::ALPHAFUNC, 0));
            if (found != attributes.end())
            {
                // As force shaders is on, we know this is really a RemovedAlphaFunc
                const osg::StateSet::RefAttributePair& rap = found->second;
                accumulateState(state.mAlphaFunc, static_cast<osg::AlphaFunc*>(rap.first.get()),
                    state.mAlphaFuncOverride, rap.second);
            }

            if (!cullFaceOverridden)
            {
                // osg::FrontFace specifies triangle winding, not front-face culling. We can't safely reparent anything
                // under it unless GL_CULL_FACE is off or we flip face culling.
                found = attributes.find(std::make_pair(osg::StateAttribute::FRONTFACE, 0));
                if (found != attributes.end())
                    state.mImportantState = true;
            }

            if ((*itr) != sg && !state.interesting())
                uninterestingCache.insert(*itr);
        }

        if (!state.needShadows())
            return std::nullopt;

        Placement placement;
        if (!state.needTexture() && !state.mImportantState)
            return placement;
        placement.mKeepsOwnState = true;

        if (state.mAlphaBlend)
            placement.mAlphaBlendTest = mShaderAlphaTestStateSet.get();

        // GL_ALWAYS is set by default by mwshadowtechnique
        if (state.mAlphaFunc && state.mAlphaFunc->getFunction() != GL_ALWAYS)
            placement.mAlphaFuncShader = mAlphaFuncShaders[state.mAlphaFunc->getFunction() - GL_NEVER].get();

        return placement;
    }

    StateGraph* ShadowsBin::cullStateGraph(StateGraph* sg, StateGraph* root,
        std::unordered_set<StateGraph*>& uninterestingCache, bool cullFaceOverridden,
        std::vector<StateGraph*>& returnPath)
    {
        const std::optional<Placement> placement
            = getPlacement(sg, uninterestingCache, cullFaceOverridden, returnPath);
        if (!placement)
            return nullptr;

        if (!placement->mKeepsOwnState)
        {
            for (RenderLeaf* leaf : sg->_leaves)
            {
                leaf->_parent = root;
                root->_leaves.push_back(leaf);
            }
            return nullptr;
        }

        for (const osg::StateSet* extraState : { placement->mAlphaBlendTest, placement->mAlphaFuncShader })
        {
            if (extraState == nullptr)
                continue;
            StateGraph* sgNew = sg->find_or_insert(extraState);
            sgNew->_leaves = std::move(sg->_leaves);
            for (RenderLeaf* leaf : sgNew->_leaves)
                leaf->_parent = sgNew;
            sg = sgNew;
        }

        return sg;
    }

    inline bool ShadowsBin::State::needTexture() const
    {
        return mAlphaBlend || (mAlphaFunc && mAlphaFunc->getFunction() != GL_ALWAYS);
    }

    bool ShadowsBin::State::needShadows() const
    {
        if (mAlphaFunc && mAlphaFunc->getFunction() == GL_NEVER)
            return false;
        // other alpha func + material combinations might be skippable
        if (mAlphaBlend && mMaterial)
            return materialNeedShadows(mMaterial);
        return true;
    }

    StateGraph* ShadowsBin::findSceneRoot(StateGraph* stateGraph)
    {
        for (StateGraph* root = stateGraph; root != nullptr; root = root->_parent)
        {
            const osg::StateSet* ss = root->getStateSet();
            if (ss == nullptr)
                continue;
            if ((ss->getMode(GL_NORMALIZE) & osg::StateAttribute::ON) // root stategraph of renderingmanager.cpp
                || ss->getAttribute(osg::StateAttribute::VIEWPORT)) // fallback to rendertarget's sg just in case
                return root;
        }
        return nullptr;
    }

    bool ShadowsBin::isCullFaceOverridden(const StateGraph* sceneRoot)
    {
        for (const StateGraph* ancestor = sceneRoot->_parent; ancestor != nullptr; ancestor = ancestor->_parent)
        {
            if (!ancestor->getStateSet())
                continue;
            unsigned int cullFaceFlags = ancestor->getStateSet()->getMode(GL_CULL_FACE);
            if ((cullFaceFlags & osg::StateAttribute::OVERRIDE) && !(cullFaceFlags & osg::StateAttribute::ON))
                return true;
        }
        return false;
    }

    void ShadowsBin::SharedLeaves::clear()
    {
        mLeaves.clear();
        mSceneRootPath.clear();
        mStateSetPaths.clear();
        mGroups.clear();
    }

    struct ShadowsBin::SharedLeavesCollector
    {
        const ShadowsBin& mShadowsBin;
        SharedLeaves& mResult;
        StateGraph* mSceneRoot = nullptr;
        bool mCullFaceOverridden = false;

        bool collect(StateGraph& stateGraph)
        {
            if (!stateGraph._leaves.empty())
            {
                if (mSceneRoot == nullptr && !setSceneRoot(stateGraph))
                    return false;
                addLeaves(stateGraph);
            }
            for (const auto& [stateSet, child] : stateGraph._children)
            {
                mResult.mScratchPath.push_back(stateSet);
                if (!collect(*child))
                    return false;
                mResult.mScratchPath.pop_back();
            }
            return true;
        }

        bool setSceneRoot(StateGraph& firstWithLeaves)
        {
            mSceneRoot = findSceneRoot(&firstWithLeaves);
            if (mSceneRoot == nullptr)
                return false;
            mCullFaceOverridden = isCullFaceOverridden(mSceneRoot);
            std::size_t stepsToSceneRoot = 0;
            for (const StateGraph* graph = &firstWithLeaves; graph != mSceneRoot; graph = graph->_parent)
                ++stepsToSceneRoot;
            if (stepsToSceneRoot < mResult.mScratchPath.size())
                mResult.mSceneRootPath.assign(
                    mResult.mScratchPath.begin(), mResult.mScratchPath.end() - stepsToSceneRoot);
            return true;
        }

        void addLeaves(StateGraph& stateGraph)
        {
            const std::optional<Placement> placement = mShadowsBin.getPlacement(
                &stateGraph, mResult.mScratchUninteresting, mCullFaceOverridden, mResult.mScratchReturnPath);
            if (!placement)
                return;
            for (const osg::ref_ptr<RenderLeaf>& leaf : stateGraph._leaves)
                mResult.mLeaves.push_back(leaf.get());
            if (placement->mKeepsOwnState)
                mResult.mStateSetPaths.insert(
                    mResult.mStateSetPaths.end(), mResult.mScratchPath.begin(), mResult.mScratchPath.end());
            mResult.mGroups.push_back({ mResult.mStateSetPaths.size(), mResult.mLeaves.size(), *placement });
        }
    };

    bool ShadowsBin::collectLeaves(StateGraph& stateGraph, SharedLeaves& result) const
    {
        result.clear();
        result.mScratchPath.clear();
        result.mScratchUninteresting.clear();
        result.mScratchReturnPath.clear();
        return SharedLeavesCollector{ *this, result }.collect(stateGraph);
    }

    bool ShadowsBin::splice(
        const SharedLeaves& sharedLeaves, std::span<RenderLeaf* const> shadowMapLeaves, StateGraph& shadowMapStateGraph)
    {
        assert(shadowMapLeaves.size() == sharedLeaves.mLeaves.size());
        StateGraph* sceneRoot = &shadowMapStateGraph;
        for (const osg::StateSet* stateSet : sharedLeaves.mSceneRootPath)
            sceneRoot = sceneRoot->find_or_insert(stateSet);
        if (sharedLeaves.mSceneRootPath.empty())
            sceneRoot = findSceneRoot(&shadowMapStateGraph);
        if (sceneRoot == nullptr)
            return false;
        StateGraph* const noTestRoot = sceneRoot->find_or_insert(mNoTestStateSet.get());
        if (noTestRoot->_leaves.capacity() < sharedLeaves.mLeaves.size())
            noTestRoot->_leaves.reserve(sharedLeaves.mLeaves.size());

        std::size_t pathBegin = 0;
        std::size_t leavesBegin = 0;
        for (const SharedLeaves::Group& group : sharedLeaves.mGroups)
        {
            const Placement& placement = group.mPlacement;
            StateGraph* target = placement.mKeepsOwnState ? nullptr : noTestRoot;
            for (std::size_t i = leavesBegin; i < group.mLeavesEnd; ++i)
            {
                if (shadowMapLeaves[i] == nullptr)
                    continue;
                if (target == nullptr)
                {
                    target = &shadowMapStateGraph;
                    for (std::size_t s = pathBegin; s < group.mStateSetPathEnd; ++s)
                        target = target->find_or_insert(sharedLeaves.mStateSetPaths[s]);
                    for (const osg::StateSet* extraState : { placement.mAlphaBlendTest, placement.mAlphaFuncShader })
                        if (extraState != nullptr)
                            target = target->find_or_insert(extraState);
                    if (target->leaves_empty())
                        addStateGraph(target);
                }
                target->addLeaf(shadowMapLeaves[i]);
            }
            pathBegin = group.mStateSetPathEnd;
            leavesBegin = group.mLeavesEnd;
        }
        if (!noTestRoot->leaves_empty())
            addStateGraph(noTestRoot);
        mSorted = true;
        return true;
    }

    void ShadowsBin::drawImplementation(osg::RenderInfo& renderInfo, RenderLeaf*& previous)
    {
        RenderBin::drawImplementation(renderInfo, previous);
        // A captured cascade ends with a pooled leaf. Do not let the next camera inherit
        // its shadow program override when it dispatches the clustered lighting shaders.
        // RenderLeaf applies its own StateSet directly, only its ancestors are on the stack.
        if (mSorted && !_stateGraphList.empty() && previous && previous->_parent && previous->_parent->_parent)
        {
            StateGraph::moveToRootStateGraph(*renderInfo.getState(), previous->_parent->_parent);
            previous = nullptr;
        }
    }

    void ShadowsBin::reset()
    {
        RenderBin::reset();
        mSorted = false;
    }

    void ShadowsBin::sortImplementation()
    {
        if (mSorted)
            return;

        // The cull visitor contains a stategraph.
        // When a stateset is pushed, it's added/found as a child of the current stategraph node, then that node becomes
        // the new current stategraph node. When a drawable is added, the current stategraph node is added to the
        // current renderbin (if it's not there already) and the drawable is added as a renderleaf to the stategraph
        // This means our list only contains stategraph nodes with directly-attached renderleaves, but they might have
        // parents with more state set that needs to be considered.
        if (!_stateGraphList.size())
            return;
        StateGraph* sceneRoot = findSceneRoot(_stateGraphList[0]);
        if (sceneRoot == nullptr)
            return;
        const bool cullFaceOverridden = isCullFaceOverridden(sceneRoot);
        StateGraph* noTestRoot = sceneRoot->find_or_insert(mNoTestStateSet.get());
        // noTestRoot is now a stategraph with useDiffuseMapForShadowAlpha disabled but minimal other state

        noTestRoot->_leaves.reserve(_stateGraphList.size());
        // Reuse the traversal stack across the cascade and compact the graph list
        // in place. cullStateGraph only moves leaves, never appends to this list.
        std::vector<StateGraph*> returnPath;
        std::unordered_set<StateGraph*> uninterestingCache;
        auto out = _stateGraphList.begin();
        for (StateGraph* graph : _stateGraphList)
        {
            if (StateGraph* retained
                = cullStateGraph(graph, noTestRoot, uninterestingCache, cullFaceOverridden, returnPath))
                *out++ = retained;
        }
        _stateGraphList.erase(out, _stateGraphList.end());
        if (!noTestRoot->_leaves.empty())
            _stateGraphList.push_back(noTestRoot);
    }

}
