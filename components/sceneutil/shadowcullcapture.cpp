#include "shadowcullcapture.hpp"

#include <algorithm>
#include <cmath>

#include <osg/BoundingBox>
#include <osg/Group>
#include <osgUtil/CullVisitor>
#include <osgUtil/RenderLeaf>
#include <osgUtil/StateGraph>

namespace SceneUtil
{
    namespace
    {
        void resetDiscardedStage(osgUtil::RenderStage& stage)
        {
            stage.reset();
            stage.setCamera(nullptr);
            stage.setInitialViewMatrix(nullptr);
            stage.setViewport(nullptr);
        }
    }

    void ShadowCullCapture::begin(const osg::Polytope& unionOfShadowMapVolumes)
    {
        mUnionOfShadowMapVolumes = unionOfShadowMapVolumes;
        mCaptured = false;
        mRenderLeafPoolUsed = 0;
        mActive = true;
    }

    void ShadowCullCapture::end()
    {
        mSharedLeaves.clear();
        resetDiscardedStage(*mDiscardedStage);
        // Release strong references held by pool leaves no longer in flight on the draw thread.
        // Captured StateGraphs live under the main CullVisitor's root StateGraph, whose reset()
        // runs prune() before clean() on the next frame — keeping StateGraph nodes warm while
        // automatically releasing captured RenderLeaf references even if shadows turn off.
        for (std::size_t i = mRenderLeafPoolUsed; i < mRenderLeafPool.size(); ++i)
        {
            if (mRenderLeafPool[i]->referenceCount() == 1)
                mRenderLeafPool[i]->reset();
        }
        const std::size_t shrinkTarget = std::max<std::size_t>(mRenderLeafPoolUsed * 2, 1024);
        while (mRenderLeafPool.size() > shrinkTarget && mRenderLeafPool.back()->referenceCount() == 1)
            mRenderLeafPool.pop_back();
        if (mRenderLeafPoolUsed == 0)
            mHasPooledRefs = std::any_of(mRenderLeafPool.begin(), mRenderLeafPool.end(),
                [](const osg::ref_ptr<osgUtil::RenderLeaf>& leaf) { return leaf->referenceCount() > 1; });
        mCaptured = false;
        mActive = false;
    }

    void ShadowCullCapture::releaseUnused()
    {
        if (!mHasPooledRefs && mSharedLeaves.get().empty())
            return;
        mSharedLeaves.clear();
        resetDiscardedStage(*mDiscardedStage);
        bool anyInFlight = false;
        for (auto& leaf : mRenderLeafPool)
        {
            if (leaf->referenceCount() == 1)
                leaf->reset();
            else
                anyInFlight = true;
        }
        if (!anyInFlight)
        {
            if (mRenderLeafPool.size() > 1024)
                mRenderLeafPool.resize(1024);
            mRenderLeafPoolUsed = 0;
            mHasPooledRefs = false;
        }
    }

    bool ShadowCullCapture::cullInto(
        osgUtil::CullVisitor& cv, osg::Group& shadowCastingScene, const osg::Polytope& shadowMapVolume)
    {
        if (!mCaptured)
        {
            mCaptured = true;
            if (!capture(cv, shadowCastingScene))
            {
                end();
                return false;
            }
        }
        if (addLeavesInside(cv, shadowMapVolume))
            return true;
        end();
        return false;
    }

    bool ShadowCullCapture::capture(osgUtil::CullVisitor& cv, osg::Group& shadowCastingScene)
    {
        ShadowsBin* shadowsBin = dynamic_cast<ShadowsBin*>(cv.getCurrentRenderBin());
        if (shadowsBin == nullptr)
            return false;

        bool collected = false;
        {
            // Avoid polluting shadow map 0's calculated near/far planes with drawables from other cascades.
            struct CaptureGuard
            {
                osgUtil::CullVisitor& cv;
                osgUtil::RenderStage& discardedStage;
                ShadowsBin* shadowsBin;
                osg::Polytope savedProjectionFrustum;
                osg::CullSettings::ComputeNearFarMode savedNearFarMode;
                bool pushedCullingSet = false;
                bool switchedBin = false;
                bool pushedStateSet = false;

                ~CaptureGuard()
                {
                    if (pushedStateSet)
                        cv.popStateSet();
                    if (switchedBin)
                        cv.setCurrentRenderBin(shadowsBin);
                    if (pushedCullingSet)
                        cv.popCullingSet();
                    cv.getProjectionCullingStack().back().setFrustum(savedProjectionFrustum);
                    cv.setComputeNearFarMode(savedNearFarMode);
                    resetDiscardedStage(discardedStage);
                }
            };

            CaptureGuard guard{ cv, *mDiscardedStage, shadowsBin,
                cv.getProjectionCullingStack().back().getFrustum(), cv.getComputeNearFarMode() };
            cv.setComputeNearFarMode(osg::CullSettings::DO_NOT_COMPUTE_NEAR_FAR);
            cv.getProjectionCullingStack().back().setFrustum(mUnionOfShadowMapVolumes);
            cv.pushCullingSet();
            guard.pushedCullingSet = true;

            resetDiscardedStage(*mDiscardedStage);
            osgUtil::RenderStage* shadowMapStage = cv.getCurrentRenderStage();
            mDiscardedStage->setCamera(shadowMapStage->getCamera());
            mDiscardedStage->setViewport(shadowMapStage->getViewport());
            mDiscardedStage->setInitialViewMatrix(shadowMapStage->getInitialViewMatrix());
            cv.setCurrentRenderBin(mDiscardedStage.get());
            guard.switchedBin = true;

            cv.pushStateSet(mCaptureRoot.get());
            guard.pushedStateSet = true;
            osgUtil::StateGraph* captured = cv.getCurrentStateGraph();

            shadowCastingScene.osg::Group::traverse(cv);

            collected = shadowsBin->collectLeaves(*captured, mSharedLeaves);
        }

        computeBoundsInLightView();
        return collected;
    }

    void ShadowCullCapture::computeBoundsInLightView()
    {
        const std::vector<osgUtil::RenderLeaf*>& leaves = mSharedLeaves.get();
        mBoundsInLightView.clear();
        mBoundsInLightView.reserve(leaves.size());
        for (const osgUtil::RenderLeaf* leaf : leaves)
        {
            const osg::Drawable* drawable = leaf->getDrawable();
            if (!drawable->isCullingActive())
            {
                mBoundsInLightView.push_back({});
                continue;
            }
            const osg::BoundingBox& bb = drawable->getBoundingBox();
            if (bb.valid())
            {
                const osg::Vec3f c = bb.center();
                const osg::Vec3f e = (bb._max - bb._min) * 0.5f;
                const osg::Matrix& m = *leaf->_modelview;
                mBoundsInLightView.push_back({
                    c * m,
                    osg::Vec3f(static_cast<float>(m(0, 0)), static_cast<float>(m(0, 1)), static_cast<float>(m(0, 2)))
                        * e.x(),
                    osg::Vec3f(static_cast<float>(m(1, 0)), static_cast<float>(m(1, 1)), static_cast<float>(m(1, 2)))
                        * e.y(),
                    osg::Vec3f(static_cast<float>(m(2, 0)), static_cast<float>(m(2, 1)), static_cast<float>(m(2, 2)))
                        * e.z(),
                    true,
                });
            }
            else
            {
                mBoundsInLightView.push_back({});
            }
        }
    }

    osgUtil::RenderLeaf* ShadowCullCapture::createRenderLeaf(
        const osgUtil::RenderLeaf& captured, osg::RefMatrix* projection)
    {
        osg::Drawable* drawable = const_cast<osg::Drawable*>(captured.getDrawable());
        // A leaf still held by a graph that hasn't been drawn yet can't be reused.
        while (
            mRenderLeafPoolUsed < mRenderLeafPool.size() && mRenderLeafPool[mRenderLeafPoolUsed]->referenceCount() > 1)
            ++mRenderLeafPoolUsed;
        if (mRenderLeafPoolUsed < mRenderLeafPool.size())
        {
            osgUtil::RenderLeaf* leaf = mRenderLeafPool[mRenderLeafPoolUsed++].get();
            leaf->set(drawable, projection, captured._modelview.get(), captured._depth);
            mHasPooledRefs = true;
            return leaf;
        }
        mRenderLeafPool.push_back(
            new osgUtil::RenderLeaf(drawable, projection, captured._modelview.get(), captured._depth));
        ++mRenderLeafPoolUsed;
        mHasPooledRefs = true;
        return mRenderLeafPool.back().get();
    }

    bool ShadowCullCapture::addLeavesInside(osgUtil::CullVisitor& cv, const osg::Polytope& shadowMapVolume)
    {
        ShadowsBin* shadowsBin = dynamic_cast<ShadowsBin*>(cv.getCurrentRenderBin());
        if (shadowsBin == nullptr)
            return false;

        mPlanes.clear();
        const osg::Polytope::ClippingMask mask = shadowMapVolume.getCurrentMask();
        osg::Polytope::ClippingMask selector = 1;
        for (const osg::Plane& plane : shadowMapVolume.getPlaneList())
        {
            if (mask & selector)
            {
                const auto& v = plane.asVec4();
                mPlanes.push_back({ static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z()),
                    static_cast<float>(v.w()) });
            }
            selector <<= 1;
        }

        osg::RefMatrix* const projection = cv.getProjectionMatrix();
        const bool computeNearFar = cv.getComputeNearFarMode() != osg::CullSettings::DO_NOT_COMPUTE_NEAR_FAR;
        const std::vector<osgUtil::RenderLeaf*>& sharedLeaves = mSharedLeaves.get();
        mShadowMapLeaves.assign(sharedLeaves.size(), nullptr);
        for (std::size_t i = 0; i < sharedLeaves.size(); ++i)
        {
            const LightViewBox& b = mBoundsInLightView[i];
            if (b.valid)
            {
                bool outside = false;
                for (const PlaneData& p : mPlanes)
                {
                    const float dist = p.nx * b.center.x() + p.ny * b.center.y() + p.nz * b.center.z() + p.d;
                    const float r = std::fabs(p.nx * b.ax.x() + p.ny * b.ax.y() + p.nz * b.ax.z())
                        + std::fabs(p.nx * b.ay.x() + p.ny * b.ay.y() + p.nz * b.ay.z())
                        + std::fabs(p.nx * b.az.x() + p.ny * b.az.y() + p.nz * b.az.z());
                    if (dist < -r)
                    {
                        outside = true;
                        break;
                    }
                }
                if (outside)
                    continue;
            }
            const osgUtil::RenderLeaf& captured = *sharedLeaves[i];
            if (computeNearFar
                && !cv.updateCalculatedNearFar(
                    *captured._modelview, *const_cast<osg::Drawable*>(captured.getDrawable())))
                continue;
            mShadowMapLeaves[i] = createRenderLeaf(captured, projection);
        }
        return shadowsBin->splice(mSharedLeaves, mShadowMapLeaves, *cv.getCurrentStateGraph());
    }
}
