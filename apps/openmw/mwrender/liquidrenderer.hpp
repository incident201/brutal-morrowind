#ifndef OPENMW_MWRENDER_LIQUIDRENDERER_H
#define OPENMW_MWRENDER_LIQUIDRENDERER_H

#include <array>
#include <memory>

#include <osg/ref_ptr>

#include "liquidtimer.hpp"

namespace osg
{
    class Group;
    class Program;
    class Texture2D;
}
namespace Resource
{
    class SceneManager;
}
namespace Liquid
{
    class Simulation;
    class Projection;
    class Visibility;
    struct BufferUsage;
}

namespace MWRender
{
    struct LiquidRenderStats
    {
        bool instanced = false;
        unsigned drops = 0, caps = 0, billboards = 0, triangles = 0, batches = 0;
        unsigned dropBytes = 0, sprayBytes = 0, sheetBytes = 0, wetBytes = 0;
        unsigned profiles = 0, profileBytes = 0;
        unsigned skinVertices = 0;
        unsigned lenses = 0, lensLimit = 0;
        float lensPixels = 0;
        unsigned debugBytes = 0, debugLines = 0, debugLimit = 0;
        double geometryMs = 0, sortMs = 0, wetMs = 0;
    };

    class LiquidRenderer
    {
    public:
        LiquidRenderer(osg::Group& parent, Resource::SceneManager& scene);
        ~LiquidRenderer();
        void hide();
        void publish(
            const Liquid::Simulation& sim, const Liquid::Projection& projection, const Liquid::Visibility& view);
        const LiquidRenderStats& stats() const { return mStats; }
        void measure(Liquid::BufferUsage& bytes) const;

    private:
        struct Frame;
        LiquidTimer mTimer;
        osg::ref_ptr<osg::Group> mParent;
        osg::ref_ptr<osg::Program> mDropProgram, mSheetProgram, mSprayProgram, mWetProgram, mDebugProgram;
        osg::ref_ptr<osg::Texture2D> mMask;
        int mOpaqueDepthUnit, mOpaqueColorUnit;
        std::array<std::unique_ptr<Frame>, 3> mFrames;
        unsigned mCurrent = 0, mSphereLevel = 0;
        bool mVisible = false;
        LiquidRenderStats mStats;
    };
}

#endif
