#include "apps/openmw/mwrender/npcweaponpreload.hpp"

#include <stdexcept>

#include <components/resource/resourcesystem.hpp>
#include <components/sceneutil/workqueue.hpp>
#include <components/testing/util.hpp>

#include <gtest/gtest.h>

namespace
{
    TEST(NpcWeaponPreload, sharesRequestsByFamilyAndSkeleton)
    {
        const VFS::Manager vfs;
        Resource::ResourceSystem resources(&vfs, 1.0, nullptr);
        SceneUtil::WorkQueue queue(0);
        MWRender::NpcWeaponPreloader preloader(resources, queue);
        const auto first = preloader.request("axe", false);
        EXPECT_EQ(first, preloader.request("axe", false));
        const auto beast = preloader.request("axe", true);
        const auto spear = preloader.request("spear", false);
        EXPECT_NE(first, beast);
        EXPECT_NE(first, spear);
        preloader.update();
        EXPECT_EQ(queue.getNumItems(), 0u);
        for (std::size_t i = 1; i <= 3; ++i)
        {
            preloader.update();
            EXPECT_EQ(queue.getNumItems(), i);
        }
        preloader.update();
        EXPECT_EQ(queue.getNumItems(), 3u);
    }

    struct UnreadableClip : TestingOpenMW::VFSTestFile
    {
        UnreadableClip()
            : VFSTestFile("")
        {
        }

        Files::IStreamPtr open() override
        {
            ++mAttempts;
            throw std::runtime_error("test read error");
        }

        int mAttempts = 0;
    };

    TEST(NpcWeaponPreload, skipsAbandonedRequestsAndIsolatesReadErrors)
    {
        UnreadableClip file;
        constexpr VFS::Path::NormalizedView clip("animations/brutal_paired/axe/idle.kf");
        const auto vfs = TestingOpenMW::createTestVFS({ { clip, &file } });
        Resource::ResourceSystem resources(vfs.get(), 1.0, nullptr);
        SceneUtil::WorkQueue queue(0);
        MWRender::NpcWeaponPreloader preloader(resources, queue);

        // Run jobs manually so that the last NPC leaves before the first job starts.
        auto first = preloader.request("axe", false);
        preloader.update();
        preloader.update();
        first.reset();
        preloader.request("spear", false);
        const auto next = preloader.request("axe", false);
        preloader.update();
        preloader.update();
        ASSERT_EQ(queue.getNumItems(), 2u);
        queue.removeWorkItem()->doWork();
        EXPECT_EQ(file.mAttempts, 0);
        EXPECT_NO_THROW(queue.removeWorkItem()->doWork());
        EXPECT_EQ(file.mAttempts, 1);
    }

    TEST(NpcWeaponPreload, filtersGaitBySkeletonIncludingWoundedVariants)
    {
        using MWRender::NpcAnimationClip;
        EXPECT_TRUE(NpcAnimationClip::matchesPairedSkeleton("axe/wounded/beast/walk.kf", true));
        EXPECT_FALSE(NpcAnimationClip::matchesPairedSkeleton("axe/wounded/beast/walk.kf", false));
        EXPECT_FALSE(NpcAnimationClip::matchesPairedSkeleton("axe/human/run.kf", true));
        EXPECT_TRUE(NpcAnimationClip::matchesPairedSkeleton("axe/human/run.kf", false));
        EXPECT_TRUE(NpcAnimationClip::matchesPairedSkeleton("axe/attack.kf", false));
        EXPECT_TRUE(NpcAnimationClip::matchesPairedSkeleton("axe/attack.kf", true));
    }
}
