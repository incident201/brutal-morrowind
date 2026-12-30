#ifndef OPENMW_MWRENDER_LIQUIDSYSTEM_H
#define OPENMW_MWRENDER_LIQUIDSYSTEM_H

#include <optional>
#include <string>
#include <string_view>

#include <components/liquid/experiment.hpp>
#include <components/liquid/projection.hpp>

#include "liquidactors.hpp"
#include "liquiddiagnostics.hpp"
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
        void removeCell(const MWWorld::CellStore& store);
        std::string command(std::string_view args, const Camera& camera, float nearClip);
        void repeat(int scan, const Camera& camera, float nearClip);
        void update(float dt, bool paused, unsigned frame, const Camera& camera, float nearClip);

    private:
        Liquid::BufferUsage storage() const;
        LiquidDiagnostics mDiagnostics;
        Liquid::Experiment mExperiment;
        Liquid::Projection mProjection;
        LiquidRenderer mRenderer;
        LiquidActors mActors;
        int mKey = 0;
        double mRecentCost = 0;
    };
}

#endif
