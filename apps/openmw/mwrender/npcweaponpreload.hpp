#ifndef OPENMW_MWRENDER_NPCWEAPONPRELOAD_H
#define OPENMW_MWRENDER_NPCWEAPONPRELOAD_H

#include <deque>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

#include <components/sceneutil/animblendrules.hpp>
#include <components/vfs/pathutil.hpp>

namespace Resource
{
    class ResourceSystem;
}

namespace SceneUtil
{
    struct KeyframeHolder;
    class WorkQueue;
}

namespace MWRender
{
    struct NpcAnimationClip
    {
        VFS::Path::NormalizedView mName;
        std::shared_ptr<const SceneUtil::KeyframeHolder> mKeyframes;
        std::shared_ptr<const SceneUtil::AnimBlendRules> mRules;

        static bool matchesPairedSkeleton(std::string_view path, bool beast);
        void load(Resource::ResourceSystem& resources, SceneUtil::AnimBlendRules::ParseCache& parsed);
    };

    struct PreloadedWeaponClips;

    // Requested only on the main thread. Actors sharing a weapon and skeleton
    // keep the same resources warm until the last of them leaves the scene.
    class NpcWeaponPreloader
    {
    public:
        NpcWeaponPreloader(Resource::ResourceSystem& resources, SceneUtil::WorkQueue& queue);
        std::shared_ptr<const PreloadedWeaponClips> request(std::string_view family, bool beast);

        void update();

    private:
        struct Pending
        {
            std::string mFamily;
            bool mBeast;
            std::weak_ptr<PreloadedWeaponClips> mClips;
        };

        std::deque<Pending> mPending;
        std::size_t mReady = 0;
        Resource::ResourceSystem& mResources;
        SceneUtil::WorkQueue& mQueue;
        std::map<std::pair<std::string, bool>, std::weak_ptr<PreloadedWeaponClips>> mRequests;
    };
}

#endif
