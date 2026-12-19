#include "npcweaponpreload.hpp"

#include <exception>
#include <vector>

#include <components/debug/debuglog.hpp>
#include <components/resource/animblendrulesmanager.hpp>
#include <components/resource/keyframemanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/sceneutil/workqueue.hpp>
#include <components/vfs/recursivedirectoryiterator.hpp>

namespace MWRender
{
    bool NpcAnimationClip::matchesPairedSkeleton(std::string_view path, bool beast)
    {
        if (path.find("/beast/") != std::string_view::npos)
            return beast;
        return !beast || path.find("/human/") == std::string_view::npos;
    }

    void NpcAnimationClip::load(Resource::ResourceSystem& resources, SceneUtil::AnimBlendRules::ParseCache& parsed)
    {
        if (!mKeyframes)
            mKeyframes = resources.getKeyframeManager()->get(mName);
        if (mKeyframes->mTextKeys.empty() || mKeyframes->mKeyframeControllers.empty())
            return;
        VFS::Path::Normalized config(mName);
        config.changeExtension(VFS::Path::ExtensionView("yaml"));
        // These clips have their own rules. Applying the same file as an
        // override just duplicates the rule list for every actor.
        mRules = resources.getAnimBlendRulesManager()->loadRules(config, &parsed);
    }

    // Only the worker accesses this vector. The normal load path always uses
    // the resource managers, even if an equip races an unfinished preload.
    struct PreloadedWeaponClips
    {
        std::vector<NpcAnimationClip> mClips;
    };

    namespace
    {
        class PreloadWeaponClips final : public SceneUtil::WorkItem
        {
        public:
            PreloadWeaponClips(Resource::ResourceSystem& resources, std::string_view family, bool beast,
                const std::shared_ptr<PreloadedWeaponClips>& result)
                : mResources(resources)
                , mPath("animations/brutal_paired/" + std::string(family) + "/")
                , mBeast(beast)
                , mResult(result)
            {
            }

            void doWork() override
            {
                try
                {
                    SceneUtil::AnimBlendRules::ParseCache parsed;
                    constexpr VFS::Path::ExtensionView kf("kf");
                    for (const auto& name : mResources.getVFS()->getRecursiveDirectoryIterator(mPath))
                    {
                        if (name.extension() != kf || !NpcAnimationClip::matchesPairedSkeleton(name.value(), mBeast))
                            continue;
                        // Never keep a departed actor's request alive across files.
                        const auto result = mResult.lock();
                        if (!result)
                            return;
                        NpcAnimationClip clip{ name, {}, {} };
                        clip.load(mResources, parsed);
                        result->mClips.push_back(std::move(clip));
                    }
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Warning) << "Failed to preload NPC weapon clips from " << mPath << ": " << e.what();
                }
            }

        private:
            Resource::ResourceSystem& mResources;
            std::string mPath;
            bool mBeast;
            std::weak_ptr<PreloadedWeaponClips> mResult;
        };
    }

    NpcWeaponPreloader::NpcWeaponPreloader(Resource::ResourceSystem& resources, SceneUtil::WorkQueue& queue)
        : mResources(resources)
        , mQueue(queue)
    {
    }

    std::shared_ptr<const PreloadedWeaponClips> NpcWeaponPreloader::request(std::string_view family, bool beast)
    {
        auto& pending = mRequests[{ std::string(family), beast }];
        if (auto existing = pending.lock())
            return existing;

        auto clips = std::make_shared<PreloadedWeaponClips>();
        pending = clips;
        mPending.push_back({ std::string(family), beast, clips });
        return clips;
    }

    void NpcWeaponPreloader::update()
    {
        // Leave the insertion frame to the scene and give cell/terrain work
        // a chance to run between families. Never wait for a preload.
        while (mReady > 0)
        {
            --mReady;
            const auto request = std::move(mPending.front());
            mPending.pop_front();
            if (const auto clips = request.mClips.lock())
            {
                mQueue.addWorkItem(
                    std::make_shared<PreloadWeaponClips>(mResources, request.mFamily, request.mBeast, clips));
                break;
            }
        }
        mReady = mPending.size();
    }
}
