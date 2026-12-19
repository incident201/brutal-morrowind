#include <components/files/configurationmanager.hpp>
#include <components/resource/animblendrulesmanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/shadow.hpp>
#include <components/testing/util.hpp>
#include <components/toutf8/toutf8.hpp>
#include <components/vfs/manager.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <thread>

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
}
