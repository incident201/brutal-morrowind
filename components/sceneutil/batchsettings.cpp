#include "batchsettings.hpp"

#include <atomic>
#include <cstdlib>
#include <iterator>

#include <components/debug/debuglog.hpp>

namespace SceneUtil
{
    void reportBatchFallback(BatchFallback reason)
    {
        static constexpr const char* messages[] = {
            "missing or unsupported vertex positions",
            "unsupported normal format or binding",
            "unsupported color format or binding",
            "unsupported vertex attributes",
            "unsupported UV or tangent format or binding",
            "unsupported or incomplete primitive set",
            "out-of-range triangle index",
            "no triangles",
            "unsupported material state",
            "incomplete sleeping snapshot, keeping original nodes",
            "rigid draw commands unavailable, keeping original nodes",
            "world draw commands unavailable, using per-skeleton groups",
            "skeleton binding busy, using individual rigs",
            "skin stream busy, using individual rigs",
            "rigid stream busy, using per-instance draws",
        };
        static_assert(std::size(messages) == static_cast<unsigned>(BatchFallback::RigidStream) + 1);
        static std::atomic<bool> seen[std::size(messages)]{};
        const auto i = static_cast<unsigned>(reason);
        if (!seen[i].load(std::memory_order_relaxed) && !seen[i].exchange(true, std::memory_order_relaxed))
            Log(Debug::Info) << "Render batch fallback: " << messages[i];
    }

    const BatchSettings& BatchSettings::get()
    {
        static const BatchSettings settings = [] {
            const auto disabled = [](const char* key) {
                const char* value = std::getenv(key);
                return value && *value && *value != '0';
            };
            const bool renderOptimizations = !disabled("OPENMW_DISABLE_RENDER_OPTIMIZATIONS");
            const bool enabled = renderOptimizations && !disabled("OPENMW_DISABLE_RENDER_BATCHES");
            const bool skin = enabled && !disabled("OPENMW_DISABLE_SKIN_BATCH");
            const bool fast = skin && !disabled("OPENMW_DISABLE_SKELETON_FAST_PATH");
            const bool shadowCullCapture = renderOptimizations && !disabled("OPENMW_DISABLE_SHADOW_CULL_CAPTURE");
            const bool waterReflectionCull = renderOptimizations && !disabled("OPENMW_DISABLE_WATER_REFLECTION_CULL");
            const bool waterOcclusionQuery = waterReflectionCull && !disabled("OPENMW_DISABLE_WATER_OCCLUSION_QUERY");
            const BatchSettings result{ enabled && !disabled("OPENMW_DISABLE_SLEEPING_BATCH"),
                enabled && !disabled("OPENMW_DISABLE_DYNAMIC_RIGID_BATCH"), skin,
                fast && !disabled("OPENMW_DISABLE_WORLD_SKIN_BATCH"), fast, shadowCullCapture, waterReflectionCull,
                waterOcclusionQuery };
            Log(Debug::Info) << "Render batches: sleeping=" << result.sleeping << " rigid=" << result.rigid
                             << " skin=" << result.skin << " worldSkin=" << result.worldSkin
                             << " skeletonFastPath=" << result.skeletonFastPath
                             << " shadowCullCapture=" << result.shadowCullCapture
                             << " waterReflectionCull=" << result.waterReflectionCull
                             << " waterOcclusionQuery=" << result.waterOcclusionQuery;
            return result;
        }();
        return settings;
    }
}
