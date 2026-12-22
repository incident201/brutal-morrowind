#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#ifndef _WIN32
#include <csignal>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <osg/Geometry>
#include <osg/Group>
#include <osg/observer_ptr>
#include <osgUtil/CullVisitor>
#include <osgUtil/RenderLeaf>
#include <osgUtil/RenderStage>

#include <apps/openmw/mwmechanics/brutalstamina.hpp>
#include <apps/openmw/mwstate/statemanagerimp.hpp>
#include <components/esm3/creaturestats.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/formatversion.hpp>
#include <components/sceneutil/shadowcullcapture.hpp>

namespace
{
    std::filesystem::path makeUniqueTempDir(std::string_view prefix)
    {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        std::filesystem::path dir = std::filesystem::temp_directory_path()
            / (std::string(prefix) + "-" + std::to_string(stamp));
        std::filesystem::create_directories(dir);
        return dir;
    }

    std::string readWholeFile(const std::filesystem::path& path)
    {
        std::ifstream in(path, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }

    TEST(BrutalSaveAtomicity, ReplacesFileAtomicallyAndLeavesNoTempFiles)
    {
        const auto dir = makeUniqueTempDir("brutal-save-ok");
        const auto target = dir / "slot.omwsave";
        {
            std::ofstream out(target, std::ios::binary);
            out << "OLD_SLOT";
        }

        const std::string updated(8192, 'N');
        ASSERT_NO_THROW(MWState::writeFileAtomically(target, updated));
        EXPECT_EQ(readWholeFile(target), updated);

        int fileCount = 0;
        for (const auto& entry : std::filesystem::directory_iterator(dir))
        {
            (void)entry;
            ++fileCount;
        }
        EXPECT_EQ(fileCount, 1);
        std::filesystem::remove_all(dir);
    }

#ifndef _WIN32
    TEST(BrutalSaveAtomicity, PreservesExistingSlotOnFileSizeLimitFailure)
    {
        const auto dir = makeUniqueTempDir("brutal-save-fail");
        for (const std::size_t payloadSize : { std::size_t{ 4097 }, std::size_t{ 16384 } })
        {
            const auto target = dir / ("slot-" + std::to_string(payloadSize) + ".omwsave");
            {
                std::ofstream out(target, std::ios::binary);
                out << "OLD_SLOT_INTACT";
            }

            const pid_t pid = ::fork();
            ASSERT_GE(pid, 0);
            if (pid == 0)
            {
                ::signal(SIGXFSZ, SIG_IGN);
                rlimit lim{};
                lim.rlim_cur = 4096;
                lim.rlim_max = 4096;
                if (::setrlimit(RLIMIT_FSIZE, &lim) != 0)
                    _exit(2);
                const std::string payload(payloadSize, 'X');
                try
                {
                    MWState::writeFileAtomically(target, payload);
                    _exit(3); // Must not succeed when truncated by RLIMIT_FSIZE.
                }
                catch (const std::exception&)
                {
                    _exit(0);
                }
            }

            int status = 0;
            ASSERT_EQ(::waitpid(pid, &status, 0), pid);
            ASSERT_TRUE(WIFEXITED(status));
            EXPECT_EQ(WEXITSTATUS(status), 0) << "payloadSize=" << payloadSize;
            EXPECT_EQ(readWholeFile(target), "OLD_SLOT_INTACT") << "payloadSize=" << payloadSize;

            for (const auto& entry : std::filesystem::directory_iterator(dir))
                EXPECT_EQ(entry.path().filename().string().find(".tmp."), std::string::npos);
        }
        std::filesystem::remove_all(dir);
    }
#endif

    TEST(BrutalStaminaFortify, PreservesIndependentPositiveAndNegativeModifiers)
    {
        // Positive external modifier without Fortify Fatigue must remain untouched in both modes.
        for (const bool enabled : { false, true })
        {
            float mod = 25.f;
            float applied = 0.f;
            float cur = 100.f;
            EXPECT_FALSE(MWMechanics::BrutalStamina::syncFortifyPool(100.f, mod, applied, cur, false, 0.f, enabled));
            EXPECT_FLOAT_EQ(mod, 25.f);
            EXPECT_FLOAT_EQ(applied, 0.f);
            EXPECT_FLOAT_EQ(cur, 100.f);
        }

        // Apply Fortify Fatigue (+60 -> +25% of base 100 = +25) on top of independent +25 modifier, then remove.
        {
            float mod = 25.f;
            float applied = 0.f;
            float cur = 100.f;
            EXPECT_TRUE(MWMechanics::BrutalStamina::syncFortifyPool(100.f, mod, applied, cur, false, 60.f, true));
            EXPECT_NEAR(applied, 25.f, 1e-4f);
            EXPECT_NEAR(mod, 50.f, 1e-4f);
            EXPECT_NEAR(cur, 120.f, 1e-4f);

            // Disable Brutal Stamina -> removes only Brutal's +25, leaving external +25 and cur=100.
            EXPECT_TRUE(MWMechanics::BrutalStamina::syncFortifyPool(100.f, mod, applied, cur, false, 60.f, false));
            EXPECT_NEAR(applied, 0.f, 1e-4f);
            EXPECT_NEAR(mod, 25.f, 1e-4f);
            EXPECT_NEAR(cur, 100.f, 1e-4f);
        }

        // Independent negative modifier (-20) survives Fortify Fatigue apply + expiry.
        {
            float mod = -20.f;
            float applied = 0.f;
            float cur = 80.f;
            EXPECT_TRUE(MWMechanics::BrutalStamina::syncFortifyPool(100.f, mod, applied, cur, false, 60.f, true));
            EXPECT_NEAR(mod, 5.f, 1e-4f);
            EXPECT_NEAR(cur, 105.f, 1e-4f);
            EXPECT_TRUE(MWMechanics::BrutalStamina::syncFortifyPool(100.f, mod, applied, cur, false, 0.f, true));
            EXPECT_NEAR(mod, -20.f, 1e-4f);
            EXPECT_NEAR(cur, 80.f, 1e-4f);
        }
    }

    TEST(BrutalCreatureStatsSave, RoundTripsNewFieldsAndLoadsOldFormatWithoutThem)
    {
        auto writeAndLoad = [](const ESM::CreatureStats& src, ESM::CreatureStats& dst,
                                const std::map<int, int>* fileMap = nullptr) {
            std::stringstream stream;
            ESM::ESMWriter writer;
            writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
            writer.setRecordCount(1);
            writer.save(stream);
            writer.startRecord(ESM::REC_CSTA);
            src.save(writer);
            writer.endRecord(ESM::REC_CSTA);
            writer.close();

            ESM::ESMReader reader;
            if (fileMap)
                reader.setContentFileMapping(fileMap);
            reader.open(std::make_unique<std::istringstream>(stream.str()), "memory.omwsave");
            EXPECT_EQ(reader.getRecName(), ESM::REC_CSTA);
            reader.getRecHeader();
            dst.blank();
            dst.load(reader);
            EXPECT_FALSE(reader.hasMoreSubs());
        };

        // 0.5.2-equivalent record: none of the optional Brutal fields are set or written.
        ESM::CreatureStats plain;
        plain.blank();
        ESM::CreatureStats loadedPlain;
        writeAndLoad(plain, loadedPlain);
        EXPECT_FLOAT_EQ(loadedPlain.mBrutalFortifyFatigueBonus, 0.f);
        EXPECT_FALSE(loadedPlain.mBrutalStaminaExhausted);
        EXPECT_FLOAT_EQ(loadedPlain.mBrutalInstantBurstMagnitude, 0.f);
        EXPECT_FLOAT_EQ(loadedPlain.mBrutalInstantBurstTimeLeft, 0.f);
        EXPECT_TRUE(loadedPlain.mBrutalDroppedGear.empty());

        // Full Brutal state with content-file remapping on dropped gear.
        ESM::CreatureStats full;
        full.blank();
        full.mBrutalFortifyFatigueBonus = 27.5f;
        full.mBrutalStaminaExhausted = true;
        full.mBrutalInstantBurstMagnitude = 45.f;
        full.mBrutalInstantBurstTimeLeft = 0.75f;
        full.mBrutalDroppedGear.push_back({ ESM::RefNum{ 42u, 1 }, 16, 123.5 });
        full.mBrutalDroppedGear.push_back({ ESM::RefNum{ 99u, -1 }, 17, 124.0 });
        full.mBrutalDroppedGear.push_back({ ESM::RefNum{ 77u, 9 }, 16, 125.0 }); // unmapped content file -> dropped

        const std::map<int, int> fileMap{ { 1, 3 } };
        ESM::CreatureStats loadedFull;
        writeAndLoad(full, loadedFull, &fileMap);
        EXPECT_FLOAT_EQ(loadedFull.mBrutalFortifyFatigueBonus, 27.5f);
        EXPECT_TRUE(loadedFull.mBrutalStaminaExhausted);
        EXPECT_FLOAT_EQ(loadedFull.mBrutalInstantBurstMagnitude, 45.f);
        EXPECT_FLOAT_EQ(loadedFull.mBrutalInstantBurstTimeLeft, 0.75f);
        ASSERT_EQ(loadedFull.mBrutalDroppedGear.size(), 2u);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[0].mItem.mIndex, 42u);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[0].mItem.mContentFile, 3);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[0].mSlot, 16);
        EXPECT_DOUBLE_EQ(loadedFull.mBrutalDroppedGear[0].mDroppedAt, 123.5);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[1].mItem.mIndex, 99u);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[1].mItem.mContentFile, -1);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[1].mSlot, 17);
    }

    TEST(BrutalShadowCullCapture, RestoresProjectionFrustumWhenFallbackOccurs)
    {
        osg::ref_ptr<SceneUtil::ShadowsBin> proto = new SceneUtil::ShadowsBin(SceneUtil::ShadowsBin::CastingPrograms{});
        osgUtil::RenderBin::addRenderBinPrototype("TestReviewShadowsBin", proto.get());

        osg::ref_ptr<osgUtil::CullVisitor> cv = new osgUtil::CullVisitor;
        osg::ref_ptr<osgUtil::StateGraph> rootStateGraph = new osgUtil::StateGraph;
        osg::ref_ptr<osgUtil::RenderStage> stage = new osgUtil::RenderStage;
        osg::ref_ptr<osg::Viewport> viewport = new osg::Viewport(0, 0, 512, 512);
        stage->setViewport(viewport.get());
        cv->setStateGraph(rootStateGraph.get());
        cv->setRenderStage(stage.get());
        cv->reset();
        osgUtil::RenderBin* bin = stage->find_or_insert(0, "TestReviewShadowsBin");
        ASSERT_NE(bin, nullptr);
        cv->setCurrentRenderBin(bin);

        osg::ref_ptr<osg::RefMatrix> identity = new osg::RefMatrix;
        cv->pushViewport(viewport.get());
        cv->pushProjectionMatrix(identity.get());
        cv->pushModelViewMatrix(identity.get(), osg::Transform::RELATIVE_RF);

        osg::Polytope cascadeFrustum;
        cascadeFrustum.add(osg::Plane(0.0, 0.0, 1.0, 10.0));
        cascadeFrustum.setupMask();
        cv->getProjectionCullingStack().back().setFrustum(cascadeFrustum);

        osg::Polytope unionFrustum;
        unionFrustum.add(osg::Plane(0.0, 0.0, 1.0, 500.0));
        unionFrustum.setupMask();

        osg::ref_ptr<osg::Group> emptyScene = new osg::Group;
        SceneUtil::ShadowCullCapture capture;
        capture.begin(unionFrustum);
        // Empty scene has no scene root StateGraph, so splice/capture falls back cleanly.
        EXPECT_FALSE(capture.cullInto(*cv, *emptyScene, cascadeFrustum));
        ASSERT_EQ(cv->getProjectionCullingStack().back().getFrustum().getPlaneList().size(), 1u);
        EXPECT_DOUBLE_EQ(cv->getProjectionCullingStack().back().getFrustum().getPlaneList().front()[3], 10.0);
        capture.end();

        cv->popModelViewMatrix();
        cv->popProjectionMatrix();
        cv->popViewport();
        osgUtil::RenderBin::removeRenderBinPrototype(proto.get());
    }
}
