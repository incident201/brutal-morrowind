#ifndef OPENMW_MWRENDER_LIQUIDRENDERER_H
#define OPENMW_MWRENDER_LIQUIDRENDERER_H

#include <array>
#include <memory>

#include <osg/ref_ptr>

namespace osg
{
    class Group;
    class Program;
}
namespace Shader
{
    class ShaderManager;
}
namespace SceneUtil
{
    class Light;
}
namespace Liquid
{
    class Simulation;
}

namespace MWRender
{
    class LiquidRenderer
    {
    public:
        LiquidRenderer(osg::Group& parent, Shader::ShaderManager& shaders);
        ~LiquidRenderer();
        void hide();
        void publish(const Liquid::Simulation& sim, const SceneUtil::Light& sun);

    private:
        struct Frame;
        osg::ref_ptr<osg::Group> mParent;
        osg::ref_ptr<osg::Program> mProgram;
        std::array<std::unique_ptr<Frame>, 3> mFrames;
        unsigned mCurrent = 0;
        bool mVisible = false;
    };
}

#endif
