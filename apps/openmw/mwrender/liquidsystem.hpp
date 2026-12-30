#ifndef OPENMW_MWRENDER_LIQUIDSYSTEM_H
#define OPENMW_MWRENDER_LIQUIDSYSTEM_H

#include <optional>
#include <string>
#include <string_view>

#include <components/liquid/simulation.hpp>

#include "../mwworld/ptr.hpp"
#include "liquidrenderer.hpp"

namespace MWRender
{
    class Camera;

    // Session-local experiment. Owned by RenderingManager only while 'liq on' is in effect.
    class LiquidSystem
    {
    public:
        LiquidSystem(osg::Group& parent, Shader::ShaderManager& shaders);
        void clear();
        std::string command(std::string_view args, const Camera& camera);
        void update(float dt, float nearClip, const SceneUtil::Light& sun);

    private:
        Liquid::Simulation mSimulation;
        LiquidRenderer mRenderer;
        std::shared_ptr<const Liquid::Material> mMaterial = std::make_shared<Liquid::Material>();
        std::vector<MWWorld::ConstPtr> mIgnore;
        std::vector<Liquid::Emission> mPending;
        std::optional<Liquid::Emission> mLast;
    };
}

#endif
