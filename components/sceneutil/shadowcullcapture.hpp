#ifndef OPENMW_COMPONENTS_SCENEUTIL_SHADOWCULLCAPTURE_H
#define OPENMW_COMPONENTS_SCENEUTIL_SHADOWCULLCAPTURE_H

#include <cstddef>
#include <vector>

#include <osg/Polytope>
#include <osg/StateSet>
#include <osg/Vec3f>
#include <osg/ref_ptr>
#include <osgUtil/RenderStage>
#include <osgUtil/StateGraph>

#include "shadowsbin.hpp"

namespace osg
{
    class Group;
}

namespace osgUtil
{
    class CullVisitor;
    class RenderLeaf;
}

namespace SceneUtil
{
    // All shadow maps of one light share the same view matrix and differ only in which slice of the scene they cover.
    // The shadow casting scene is culled once against the union of their volumes, then each shadow map's ShadowsBin
    // receives only the drawables whose light-view oriented bounding box intersects its own volume.
    class ShadowCullCapture
    {
    public:
        struct Scope
        {
            explicit Scope(ShadowCullCapture& capture)
                : mCapture(capture)
            {
            }
            ~Scope() { mCapture.end(); }
            Scope(const Scope&) = delete;
            Scope& operator=(const Scope&) = delete;

        private:
            ShadowCullCapture& mCapture;
        };

        void begin(const osg::Polytope& unionOfShadowMapVolumes);
        void end();
        void releaseUnused();

        bool isActive() const { return mActive; }

        // Returns false if the shadow map must fall back to culling the scene itself.
        bool cullInto(osgUtil::CullVisitor& cv, osg::Group& shadowCastingScene, const osg::Polytope& shadowMapVolume);

    private:
        // Exact light-view oriented bounding box transformed from a Drawable's local AABB.
        struct LightViewBox
        {
            osg::Vec3f center;
            osg::Vec3f ax;
            osg::Vec3f ay;
            osg::Vec3f az;
            bool valid = false;
        };

        struct PlaneData
        {
            float nx, ny, nz, d;
        };

        bool capture(osgUtil::CullVisitor& cv, osg::Group& shadowCastingScene);
        void computeBoundsInLightView();
        bool addLeavesInside(osgUtil::CullVisitor& cv, const osg::Polytope& shadowMapVolume);
        osgUtil::RenderLeaf* createRenderLeaf(const osgUtil::RenderLeaf& captured, osg::RefMatrix* projection);

        osg::Polytope mUnionOfShadowMapVolumes;
        osg::ref_ptr<osg::StateSet> mCaptureRoot = new osg::StateSet;
        osg::ref_ptr<osgUtil::RenderStage> mDiscardedStage = new osgUtil::RenderStage;
        bool mActive = false;
        bool mCaptured = false;

        ShadowsBin::SharedLeaves mSharedLeaves;
        std::vector<LightViewBox> mBoundsInLightView;
        std::vector<PlaneData> mPlanes;
        std::vector<osgUtil::RenderLeaf*> mShadowMapLeaves;
        std::vector<osg::ref_ptr<osgUtil::RenderLeaf>> mRenderLeafPool;
        std::size_t mRenderLeafPoolUsed = 0;
        bool mHasPooledRefs = false;
    };
}

#endif
