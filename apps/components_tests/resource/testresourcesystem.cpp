#include <components/files/configurationmanager.hpp>
#include <components/resource/animblendrulesmanager.hpp>
#include <components/resource/resourcemanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/shadow.hpp>
#include <components/sceneutil/workqueue.hpp>
#include <components/testing/util.hpp>
#include <components/toutf8/toutf8.hpp>
#include <components/vfs/manager.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <atomic>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

namespace
{
    using namespace testing;

    TEST(ResourceAnimBlendRules, batch_reuses_identical_yaml_and_preserves_override_priority)
    {
        constexpr VFS::Path::NormalizedView first("animations/a.yaml");
        constexpr VFS::Path::NormalizedView second("animations/b.yaml");
        constexpr VFS::Path::NormalizedView custom("animations/custom.yaml");
        TestingOpenMW::VFSTestFile commonRules(
            "blending_rules:\n"
            "  - {from: '*', to: '*', duration: 0.5, easing: linear}\n"
            "  - {from: '*', to: attack, duration: 0.125, easing: sineInOut, clock: animation}\n");
        TestingOpenMW::VFSTestFile customRules(
            "blending_rules:\n"
            "  - {from: '*', to: attack, duration: 0.25, easing: linear}\n");
        const auto vfs = TestingOpenMW::createTestVFS(
            { { first, &commonRules }, { second, &commonRules }, { custom, &customRules } });
        Resource::AnimBlendRulesManager manager(vfs.get(), 1.0);
        SceneUtil::AnimBlendRules::ParseCache parsed;
        const auto a = manager.loadRules(first, &parsed);
        const auto b = manager.loadRules(second, &parsed);
        ASSERT_TRUE(a);
        ASSERT_TRUE(b);
        EXPECT_EQ(parsed.size(), 1u);
        const auto c = manager.loadRules(custom, &parsed);
        ASSERT_TRUE(c);
        EXPECT_EQ(parsed.size(), 2u);
        const auto standalone = b->findBlendingRule("idle", "", "attack", "");
        ASSERT_TRUE(standalone);
        EXPECT_FLOAT_EQ(standalone->mDuration, 0.125f);
        EXPECT_TRUE(standalone->mAnimationTime);
        const auto merged = manager.getRules(first, custom);
        ASSERT_TRUE(merged);
        const auto overridden = merged->findBlendingRule("idle", "", "attack", "");
        ASSERT_TRUE(overridden);
        EXPECT_FLOAT_EQ(overridden->mDuration, 0.25f);
        EXPECT_FALSE(overridden->mAnimationTime);
    }

    TEST(ResourceAnimBlendRules, applying_same_file_keeps_one_immutable_rule_list)
    {
        constexpr VFS::Path::NormalizedView path("animations/idle.yaml");
        TestingOpenMW::VFSTestFile rules(
            "blending_rules:\n"
            "  - {from: '*', to: '*', duration: 0.5, easing: linear}\n"
            "  - {from: idle, to: attack, duration: 0.125, easing: sineInOut, clock: animation}\n");
        const auto vfs = TestingOpenMW::createTestVFS({ { path, &rules } });
        Resource::AnimBlendRulesManager manager(vfs.get(), 1.0);
        const auto result = manager.getRules(path, path);
        ASSERT_TRUE(result);
        EXPECT_EQ(result, manager.loadRules(path));
        EXPECT_EQ(result->getRules().size(), 2u);
        const auto match = result->findBlendingRule("idle", "", "attack", "");
        ASSERT_TRUE(match);
        EXPECT_FLOAT_EQ(match->mDuration, 0.125f);
        EXPECT_TRUE(match->mAnimationTime);
    }

    TEST(ResourceAnimBlendRules, identical_files_expire_independently)
    {
        constexpr VFS::Path::NormalizedView first("animations/a.yaml");
        constexpr VFS::Path::NormalizedView second("animations/b.yaml");
        TestingOpenMW::VFSTestFile rules("blending_rules: [{from: '*', to: '*', duration: 0.5, easing: linear}]");
        const auto vfs = TestingOpenMW::createTestVFS({ { first, &rules }, { second, &rules } });
        Resource::AnimBlendRulesManager manager(vfs.get(), 1.0);
        SceneUtil::AnimBlendRules::ParseCache parsed;
        const auto active = manager.loadRules(first, &parsed);
        std::weak_ptr<const SceneUtil::AnimBlendRules> unused = manager.loadRules(second, &parsed);
        parsed.clear();
        ASSERT_FALSE(unused.expired());
        manager.updateCache(1.0);
        manager.updateCache(3.0);
        EXPECT_TRUE(unused.expired());
        EXPECT_EQ(active, manager.loadRules(first));
    }

    TEST(ResourceResourceSystem, scenemanager_getinstance_should_be_thread_safe)
    {
        const VFS::Manager vfsManager;
        const ToUTF8::Utf8Encoder encoder(ToUTF8::WINDOWS_1252);
        Resource::ResourceSystem resourceSystem(&vfsManager, 1.0, &encoder.getStatelessEncoder());
        Resource::SceneManager* sceneManager = resourceSystem.getSceneManager();
        const Files::ConfigurationManager configurationManager;
        sceneManager->setShaderPath(configurationManager.getLocalPath() / "resources/shaders");

        auto defines = Shader::getDefaultDefines();

        auto shadowDefines = SceneUtil::ShadowManager::getShadowsDisabledDefines();

        osg::ref_ptr<SceneUtil::LightManager> lightManager
            = new SceneUtil::LightManager(SceneUtil::LightSettings{}, &resourceSystem);
        auto lightDefines = lightManager->getLightDefines();

        for (const auto& define : shadowDefines)
            defines[define.first] = define.second;
        for (const auto& define : lightDefines)
            defines[define.first] = define.second;

        sceneManager->getShaderManager().setGlobalDefines(defines);

        constexpr VFS::Path::NormalizedView noSuchPath("meshes/whatever.nif");
        std::vector<std::thread> threads;

        for (int i = 0; i < 50; ++i)
        {
            threads.emplace_back([=]() { sceneManager->getInstance(noSuchPath); });
        }
        for (std::thread& thread : threads)
            thread.join();
    }

    TEST(ResourceResourceSystem, workqueue_catches_exceptions_and_signals_done)
    {
        struct ThrowingWorkItem final : SceneUtil::WorkItem
        {
            bool mThrowUnknown = false;
            void doWork() override
            {
                if (mThrowUnknown)
                    throw 42;
                throw std::runtime_error("simulated work item failure");
            }
        };

        struct FlagWorkItem final : SceneUtil::WorkItem
        {
            std::atomic<bool> mRan{ false };
            std::atomic<bool> mAborted{ false };
            void doWork() override { mRan.store(true); }
            void abort() override { mAborted.store(true); }
        };

        SceneUtil::WorkQueue queue(1);

        auto stdThrowing = std::make_shared<ThrowingWorkItem>();
        auto unknownThrowing = std::make_shared<ThrowingWorkItem>();
        unknownThrowing->mThrowUnknown = true;
        auto followUp = std::make_shared<FlagWorkItem>();

        queue.addWorkItem(stdThrowing);
        queue.addWorkItem(unknownThrowing);
        queue.addWorkItem(followUp);

        stdThrowing->waitTillDone();
        unknownThrowing->waitTillDone();
        followUp->waitTillDone();

        EXPECT_TRUE(stdThrowing->isDone());
        EXPECT_TRUE(unknownThrowing->isDone());
        EXPECT_TRUE(followUp->isDone());
        EXPECT_TRUE(followUp->mRan.load());

        // Stopping a queue must abort and signalDone() on unstarted items and items added after stop.
        SceneUtil::WorkQueue stoppedQueue(0);
        auto unstarted = std::make_shared<FlagWorkItem>();
        stoppedQueue.addWorkItem(unstarted);
        stoppedQueue.stop();
        EXPECT_TRUE(unstarted->isDone());
        EXPECT_TRUE(unstarted->mAborted.load());
        EXPECT_FALSE(unstarted->mRan.load());

        auto lateItem = std::make_shared<FlagWorkItem>();
        stoppedQueue.addWorkItem(lateItem);
        EXPECT_TRUE(lateItem->isDone());
        EXPECT_TRUE(lateItem->mAborted.load());
        EXPECT_FALSE(lateItem->mRan.load());
    }

    TEST(ResourceResourceSystem, update_cache_is_thread_safe_with_add_remove_manager)
    {
        struct TrackingResourceManager final : Resource::BaseResourceManager
        {
            std::atomic<bool> mAlive{ true };
            std::atomic<int>& mUpdateCount;
            std::atomic<int>& mDestroyedAccesses;

            TrackingResourceManager(std::atomic<int>& updateCount, std::atomic<int>& destroyedAccesses)
                : mUpdateCount(updateCount)
                , mDestroyedAccesses(destroyedAccesses)
            {
            }

            ~TrackingResourceManager() override { mAlive.store(false, std::memory_order_release); }

            void updateCache(double) override
            {
                if (!mAlive.load(std::memory_order_acquire))
                    ++mDestroyedAccesses;
                ++mUpdateCount;
            }

            void clearCache() override
            {
                if (!mAlive.load(std::memory_order_acquire))
                    ++mDestroyedAccesses;
            }

            void setExpiryDelay(double) override {}
            void reportStats(unsigned int, osg::Stats*) const override {}
            void releaseGLObjects(osg::State*) override {}
        };

        const VFS::Manager vfsManager;
        const ToUTF8::Utf8Encoder encoder(ToUTF8::WINDOWS_1252);
        Resource::ResourceSystem resourceSystem(&vfsManager, 1.0, &encoder.getStatelessEncoder());

        std::atomic<bool> stop{ false };
        std::atomic<int> ready{ 0 };
        std::atomic<int> updateCount{ 0 };
        std::atomic<int> destroyedAccesses{ 0 };

        constexpr int kReaders = 2;
        std::vector<std::thread> readers;
        for (int t = 0; t < kReaders; ++t)
        {
            readers.emplace_back([&]() {
                ready.fetch_add(1, std::memory_order_release);
                double refTime = 1.0;
                while (!stop.load(std::memory_order_relaxed))
                {
                    resourceSystem.updateCache(refTime);
                    resourceSystem.clearCache();
                    refTime += 1.0;
                }
            });
        }

        while (ready.load(std::memory_order_acquire) < kReaders)
            std::this_thread::yield();

        for (int i = 0; i < 200; ++i)
        {
            auto mgr = std::make_unique<TrackingResourceManager>(updateCount, destroyedAccesses);
            resourceSystem.addResourceManager(mgr.get());
            std::this_thread::yield();
            resourceSystem.removeResourceManager(mgr.get());
            mgr.reset();
        }

        stop.store(true, std::memory_order_relaxed);
        for (std::thread& reader : readers)
            reader.join();

        EXPECT_EQ(destroyedAccesses.load(), 0);
        EXPECT_GT(updateCount.load(), 0);
    }
}
