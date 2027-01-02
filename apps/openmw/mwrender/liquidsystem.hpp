#ifndef OPENMW_MWRENDER_LIQUIDSYSTEM_H
#define OPENMW_MWRENDER_LIQUIDSYSTEM_H

#include <array>
#include <optional>
#include <string>
#include <string_view>

#include <components/liquid/experiment.hpp>
#include <components/liquid/projection.hpp>
#include <components/liquid/visibility.hpp>

#include "liquiddiagnostics.hpp"
#include "liquidrenderer.hpp"
#include "liquidtargets.hpp"

namespace MWRender
{
    class Camera;
    class Water;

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
        void afterPose(unsigned frame, const Camera& camera, const LiquidViewport& viewport, Water& water);

    private:
        struct Step
        {
            float dt;
            bool paused;
        };
        std::optional<Step> mStep;
        struct Ripple
        {
            Liquid::Vec point;
            float radius = 0;
            double until = 0;
        };
        std::array<Ripple, Liquid::Limits::ripples> mRipples{};
        void disturbWater(Water& water, const Liquid::Visibility& visibility, LiquidCosts& costs);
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
