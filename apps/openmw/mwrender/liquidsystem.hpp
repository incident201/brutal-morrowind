#ifndef OPENMW_MWRENDER_LIQUIDSYSTEM_H
#define OPENMW_MWRENDER_LIQUIDSYSTEM_H

#include <optional>
#include <string>
#include <string_view>

#include <components/liquid/experiment.hpp>
#include <components/liquid/projection.hpp>

#include "liquiddiagnostics.hpp"
#include "liquidrenderer.hpp"
#include "liquidtargets.hpp"

namespace MWRender
{
    class Camera;

    struct LiquidViewport
    {
        const osg::Matrixd& projection;
        int height;
        float nearClip, farClip;
    };

    // Session-local experiment. Owned by RenderingManager only while 'liq on' is in effect.
    class LiquidSystem
    {
    public:
        LiquidSystem(osg::Group& parent, Resource::SceneManager& scene);
        void clear();
        void removeCell(const MWWorld::CellStore& store);
        std::string command(std::string_view args, const Camera& camera, float nearClip);
        void repeat(int scan, const Camera& camera, float nearClip);
        void schedule(float dt, bool paused) { mStep = Step{ dt, paused }; }
        void afterPose(unsigned frame, const Camera& camera, const LiquidViewport& viewport);

    private:
        struct Step
        {
            float dt;
            bool paused;
        };
        std::optional<Step> mStep;
        Liquid::BufferUsage storage() const;
        LiquidDiagnostics mDiagnostics;
        Liquid::Experiment mExperiment;
        Liquid::Projection mProjection;
        LiquidRenderer mRenderer;
        LiquidTargets mTargets;
        int mKey = 0;
        double mRecentCost = 0;
    };
}

#endif
