#ifndef OPENMW_MWRENDER_LIQUIDDIAGNOSTICS_H
#define OPENMW_MWRENDER_LIQUIDDIAGNOSTICS_H

#include <chrono>
#include <fstream>
#include <string>

namespace Liquid
{
    class Experiment;
    class Projection;
    struct Aim;
    struct BufferUsage;
}

namespace MWRender
{
    struct LiquidRenderStats;

    struct LiquidCosts
    {
        double simulation = 0, projection = 0, total = 0;
        unsigned probes = 0, meshLimits = 0, jointRays = 0;
        unsigned poseQueries = 0, poseReused = 0, poseHits = 0, poseFaces = 0, poseLimit = 0;
        unsigned poseNodes = 0, poseChecks = 0, poseCandidates = 0;
        unsigned sleepCulls = 0, boundsCulls = 0, restingParts = 0, crowdLimit = 0;
        unsigned itemQueries = 0, itemCandidates = 0, movingParts = 0, impulses = 0, impulseErrors = 0;
        unsigned ripples = 0, rippleMerged = 0, rippleLimit = 0;
        float maxRippleRadius = 0;
        double poseMs = 0;
    };

    // Optional measurement client. No file queries, string formatting or UI
    // calls during normal simulation unless explicitly enabled.
    class LiquidDiagnostics
    {
    public:
        LiquidDiagnostics();
        ~LiquidDiagnostics();
        void activated();
        void reset();
        bool tracing() const { return mFrames.is_open() || mEvents.is_open(); }
        std::string timing() const;
        void frame(unsigned frame, float dt, bool paused, float scale, const Liquid::Aim& view,
            const Liquid::Experiment& experiment, const Liquid::Projection& projection, const LiquidRenderStats& render,
            LiquidCosts costs, Liquid::BufferUsage bytes);
        void hide();

    private:
        using Clock = std::chrono::steady_clock;
        Clock::time_point mCreated = Clock::now(), mLast{}, mLastOverlay{};
        std::ofstream mFrames, mEvents;
        double mOnMs = 0, mPeakMs = 0;
        LiquidCosts mCosts;
        bool mShowing = false;

        void overlay(const Liquid::Experiment& experiment, const Liquid::Projection& projection,
            const LiquidRenderStats& render, float scale);
    };
}
#endif
