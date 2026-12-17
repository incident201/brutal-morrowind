#ifndef OPENMW_COMPONENTS_SCENEUTIL_RENDERPROFILER_H
#define OPENMW_COMPONENTS_SCENEUTIL_RENDERPROFILER_H

#include <chrono>
#include <cstdint>
#include <cstdlib>

namespace SceneUtil
{
    struct RenderFrameStats
    {
        double osgUpdateWallMs = 0.0;
        double osgRenderingTraversalsWallMs = 0.0;
        double postUpdateSamplesMs = 0.0;
        double luaFinishWaitMs = 0.0;
        double rigSkinMs = 0.0;
        double rigCullOtherMs = 0.0;
        double rigUpdateBoundsMs = 0.0;
        double lightListMs = 0.0;
        double corpseBatchUpdateMs = 0.0;

        std::uint32_t rigCullCalls = 0;
        std::uint32_t rigSkinExecuted = 0;
        std::uint32_t rigSkinSkippedFrame = 0;
        std::uint32_t rigSkinSkippedPose = 0;
        std::uint32_t rigVerticesSkinned = 0;
        std::uint32_t rigBoundsCalls = 0;
        std::uint32_t rigBoundsUpdated = 0;
        std::uint32_t lightListCalls = 0;
        std::uint32_t lightListRecomputed = 0;
        std::uint32_t corpseBatchRebuilds = 0;
        std::uint32_t corpseBatchUnbakes = 0;
    };

    class RenderProfiler
    {
    public:
        using Clock = std::chrono::steady_clock;

        static bool enabled() noexcept
        {
            static const bool sEnvEnabled = []() {
                const char* v = std::getenv("OPENMW_OSG_STATS_LIST");
                return v != nullptr && v[0] != '\0';
            }();
            return sEnvEnabled;
        }

        static RenderFrameStats& current() noexcept
        {
            static RenderFrameStats sCurrent;
            return sCurrent;
        }

        static const RenderFrameStats& lastCompleted() noexcept
        {
            return lastCompletedMutable();
        }

        static void beginFrame() noexcept
        {
            if (!enabled())
                return;
            lastCompletedMutable() = current();
            current() = RenderFrameStats{};
        }

        static double elapsedMs(Clock::time_point start) noexcept
        {
            return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        }

    private:
        static RenderFrameStats& lastCompletedMutable() noexcept
        {
            static RenderFrameStats sLast;
            return sLast;
        }
    };
}

#endif
