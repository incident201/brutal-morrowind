#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#ifndef _WIN32
#include <csignal>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <osg/Camera>
#include <osg/FrontFace>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/observer_ptr>
#include <osgUtil/CullVisitor>
#include <osgUtil/RenderLeaf>
#include <osgUtil/RenderStage>

#include <cmath>
#include <cstdint>
#include <type_traits>

#include <apps/openmw/mwbase/environment.hpp>
#include <apps/openmw/mwmechanics/brutalstamina.hpp>
#include <apps/openmw/mwmechanics/combat.hpp>
#include <apps/openmw/mwmechanics/creaturestats.hpp>
#include <apps/openmw/mwmechanics/npcapproach.hpp>
#include <apps/openmw/mwmechanics/wristcontact.hpp>
#include <apps/openmw/mwworld/esmstore.hpp>
#include <array>
#include <span>
#include <utility>
#include <apps/openmw/mwphysics/mtphysics.hpp>
#include <apps/openmw/mwphysics/projectile.hpp>
#include <apps/openmw/mwstate/statemanagerimp.hpp>
#include <apps/openmw/mwworld/refdata.hpp>
#include <components/esm3/activespells.hpp>
#include <components/esm3/creaturestats.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/formatversion.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/objectstate.hpp>
#include <components/esm3/projectilestate.hpp>
#include <components/misc/convert.hpp>
#include <components/sceneutil/batchmaterial.hpp>
#include <components/sceneutil/shadowcullcapture.hpp>
#include <components/sceneutil/util.hpp>

namespace MWMechanics
{
    float integrateLethalMagicTimeline(float startHp, float maxHp, float windowSeconds,
        std::span<const std::pair<float, float>> rates, std::span<const std::pair<float, float>> steps);
}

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

    TEST(BrutalSaveAtomicity, TemporaryNameDoesNotExtendLongSlotName)
    {
        const auto dir = makeUniqueTempDir("brutal-long");
        const auto target = dir / (std::string(246, 's') + ".omwsave");
        if (std::ofstream(target, std::ios::binary))
        {
            ASSERT_NO_THROW(MWState::writeFileAtomically(target, "new"));
            EXPECT_EQ(readWholeFile(target), "new");
        }
        else
        {
            std::filesystem::remove_all(dir);
            GTEST_SKIP() << "The platform cannot create the original slot";
        }
        std::filesystem::remove_all(dir);
    }

    TEST(BrutalEquipmentSave, DeletedContentReferenceDropsSnapshotButKeepsPosition)
    {
        ESM::ObjectState slot;
        slot.blank();
        slot.mRef.mRefNum = ESM::RefNum{ 1u, 0 };
        slot.mRef.mCount = 1;
        slot.mPosition.pos[2] = 123.f;
        slot.mReleasedEquipment = std::make_shared<ESM::ReleasedEquipmentState>();
        slot.mReleasedMotion.mState = ESM::ReleasedEquipmentMotion::State::Moving;
        std::weak_ptr<const ESM::ReleasedEquipmentState> snapshot = slot.mReleasedEquipment;
        MWWorld::RefData live(slot, false);
        ASSERT_EQ(live.getReleasedEquipment(), slot.mReleasedEquipment.get());
        ASSERT_NE(live.getReleasedMotion(), nullptr);

        // Older versions could serialize the mesh even for deleted content.
        slot.mRef.mCount = 0;
        MWWorld::RefData deleted(slot, false);
        slot.mReleasedEquipment.reset();
        EXPECT_EQ(deleted.getReleasedEquipment(), nullptr);
        EXPECT_EQ(deleted.getReleasedMotion(), nullptr);
        EXPECT_FLOAT_EQ(deleted.getPosition().pos[2], 123.f);
        live.setReleasedEquipment(nullptr);
        EXPECT_TRUE(snapshot.expired());
        EXPECT_EQ(live.getReleasedMotion(), nullptr);
        EXPECT_FLOAT_EQ(live.getPosition().pos[2], 123.f);
    }

    TEST(BrutalStaminaRestore, OverlapDoesNotRefreshOlderEffects)
    {
        using namespace MWMechanics::BrutalStamina;
        State state;
        queueInstantRestore(state, 100.f);
        EXPECT_NEAR(consumeBurstFraction(state, .9f, 0.f, true), .9f * burstRestoreRate(100.f), 1e-6f);
        queueInstantRestore(state, 1.f);
        EXPECT_NEAR(consumeBurstFraction(state, .3f, 0.f, true),
            .1f * burstRestoreRate(101.f) + .2f * burstRestoreRate(1.f), 1e-6f);
        ASSERT_EQ(state.mInstantRestores.size(), 1u);
        EXPECT_FLOAT_EQ(consumeBurstFraction(state, .5f, 0.f, false), 0.f);
        EXPECT_NEAR(consumeBurstFraction(state, .5f, 0.f, true), .2f * burstRestoreRate(1.f), 1e-6f);
        EXPECT_TRUE(state.mInstantRestores.empty());
    }

    TEST(BrutalProjectileSave, CounterSurvivesLossOfHomingAndFileRemapping)
    {
        for (const bool checked : { false, true })
        {
            ESM::ProjectileState src{};
            src.mId = ESM::RefId::stringRefId("iron arrow");
            src.mCaster = ESM::RefNum{ 1u, -1 };
            src.mFinisherCounterChecked = checked;
            if (checked)
                src.mResistedTarget = ESM::RefNum{ 42u, 1 };
            std::stringstream stream;
            ESM::ESMWriter writer;
            writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
            writer.setRecordCount(1);
            writer.save(stream);
            writer.startRecord(ESM::REC_PROJ);
            src.save(writer);
            writer.endRecord(ESM::REC_PROJ);
            writer.close();

            const std::map<int, int> fileMap{ { 1, 3 } };
            ESM::ESMReader reader;
            reader.setContentFileMapping(&fileMap);
            reader.open(std::make_unique<std::istringstream>(stream.str()), "arrow.omwsave");
            ASSERT_EQ(reader.getRecName(), ESM::REC_PROJ);
            reader.getRecHeader();
            ESM::ProjectileState loaded{};
            loaded.load(reader);
            EXPECT_FALSE(reader.hasMoreSubs());
            EXPECT_FALSE(loaded.mFinisherTarget.isSet());
            EXPECT_EQ(loaded.mFinisherCounterChecked, checked);
            EXPECT_EQ(loaded.mResistedTarget.isSet(), checked);
            if (checked)
            {
                EXPECT_EQ(loaded.mResistedTarget, (ESM::RefNum{ 42u, 3 }));
            }
        }

        // Unmapped content file drops the resisted target cleanly.
        {
            ESM::ProjectileState src{};
            src.mId = ESM::RefId::stringRefId("iron arrow");
            src.mCaster = ESM::RefNum{ 1u, -1 };
            src.mFinisherCounterChecked = true;
            src.mResistedTarget = ESM::RefNum{ 42u, 9 };
            std::stringstream stream;
            ESM::ESMWriter writer;
            writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
            writer.setRecordCount(1);
            writer.save(stream);
            writer.startRecord(ESM::REC_PROJ);
            src.save(writer);
            writer.endRecord(ESM::REC_PROJ);
            writer.close();

            const std::map<int, int> fileMap{ { 1, 3 } };
            ESM::ESMReader reader;
            reader.setContentFileMapping(&fileMap);
            reader.open(std::make_unique<std::istringstream>(stream.str()), "arrow-unmapped.omwsave");
            ASSERT_EQ(reader.getRecName(), ESM::REC_PROJ);
            reader.getRecHeader();
            ESM::ProjectileState loaded{};
            loaded.load(reader);
            EXPECT_FALSE(reader.hasMoreSubs());
            EXPECT_TRUE(loaded.mFinisherCounterChecked);
            EXPECT_FALSE(loaded.mResistedTarget.isSet());
        }
    }

    TEST(BrutalBatchMaterial, PreservesAndPartitionsShaderDefines)
    {
        using namespace SceneUtil::BatchStateUtil;
        osg::ref_ptr<osg::StateSet> plain = new osg::StateSet;
        osg::ref_ptr<osg::StateSet> defA = new osg::StateSet;
        osg::ref_ptr<osg::StateSet> defB = new osg::StateSet;
        defA->setDefine("BRUTAL_TEST_DEFINE", "1", osg::StateAttribute::ON);
        defB->setDefine("BRUTAL_TEST_DEFINE", "2", osg::StateAttribute::ON);

        const std::string keyPlain = buildPartitionKey(plain, true, false, false, 1u);
        const std::string keyA = buildPartitionKey(defA, true, false, false, 1u);
        const std::string keyB = buildPartitionKey(defB, true, false, false, 1u);
        EXPECT_NE(keyPlain, keyA);
        EXPECT_NE(keyA, keyB);

        const auto result = buildPartitionStateSet(defA, { defA.get() });
        ASSERT_NE(result.partitionStateSet, nullptr);
        const auto& defines = result.partitionStateSet->getDefineList();
        const auto found = defines.find("BRUTAL_TEST_DEFINE");
        ASSERT_NE(found, defines.end());
        EXPECT_EQ(found->second.first, "1");
        EXPECT_EQ(found->second.second, osg::StateAttribute::ON);
    }

    TEST(BrutalBatchMaterial, KeepRenderBinAndNestedFaceState)
    {
        osg::ref_ptr<osg::StateSet> parent = new osg::StateSet;
        osg::ref_ptr<osg::StateSet> child = new osg::StateSet;
        parent->setAttribute(new osg::FrontFace(osg::FrontFace::CLOCKWISE));
        bool clockwise = false;
        using namespace SceneUtil::BatchStateUtil;
        EXPECT_TRUE(canBakeFrontFace(parent, { parent }, clockwise));
        EXPECT_TRUE(clockwise);
        EXPECT_GT(matrixDet3x3(osg::Matrixd::identity()), 0);
        EXPECT_LT(matrixDet3x3(osg::Matrixd::scale(-1, 1, 1)), 0);
        child->setAttribute(new osg::FrontFace(osg::FrontFace::COUNTER_CLOCKWISE));
        child->setMode(GL_CULL_FACE, osg::StateAttribute::ON);
        EXPECT_FALSE(canBakeFrontFace(parent, { parent, child }, clockwise));
        parent->setRenderBinDetails(2, "RenderBin");
        EXPECT_FALSE(canBakeFrontFace(parent, { parent }, clockwise));
    }

    TEST(BrutalTransforms, IdentityAndQuarterTurn)
    {
        const float identity[3]{};
        EXPECT_EQ(Misc::Convert::makeQuaternion(identity), osg::Quat());
        const float rotation[3]{ 0.f, 0.f, 1.57079633f };
        const auto result = Misc::Convert::makeQuaternion(rotation) * osg::Vec3d(1, 0, 0);
        EXPECT_NEAR(result.x(), 0., 1e-6);
        EXPECT_NEAR(result.y(), -1., 1e-6);
    }

    TEST(BrutalFrustum, SkipsMaskedPlanes)
    {
        osg::Polytope frustum;
        frustum.add(osg::Plane(0, 0, 1, -10));
        frustum.setupMask();
        EXPECT_FALSE(SceneUtil::isHorizontalRectangleInFrustum(frustum, { 0, 0 }, { 1, 1 }, 0.f));
        frustum.setResultMask(0);
        frustum.pushCurrentMask();
        EXPECT_TRUE(SceneUtil::isHorizontalRectangleInFrustum(frustum, { 0, 0 }, { 1, 1 }, 0.f));
        frustum.popCurrentMask();
    }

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

        // Pre-existing overcap from a non-pooled (0.52 / vanilla) Fortify Fatigue survives pooled buffing & expiry.
        {
            float mod = 0.f;
            float applied = 0.f;
            float cur = 300.f; // base=200 + 100 vanilla overcap
            EXPECT_TRUE(MWMechanics::BrutalStamina::syncFortifyPool(200.f, mod, applied, cur, false, 60.f, true));
            EXPECT_NEAR(applied, 50.f, 1e-4f);
            EXPECT_NEAR(mod, 50.f, 1e-4f);
            EXPECT_NEAR(cur, 350.f, 1e-4f);
            EXPECT_TRUE(MWMechanics::BrutalStamina::syncFortifyPool(200.f, mod, applied, cur, false, 0.f, true));
            EXPECT_NEAR(applied, 0.f, 1e-4f);
            EXPECT_NEAR(mod, 0.f, 1e-4f);
            EXPECT_NEAR(cur, 300.f, 1e-4f);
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
        EXPECT_TRUE(loadedPlain.mBrutalInstantRestores.empty());
        EXPECT_FALSE(loadedPlain.mHasSavedCorpsePosition);
        EXPECT_TRUE(loadedPlain.mBrutalDroppedGear.empty());

        // Full Brutal state with content-file remapping on dropped gear.
        ESM::CreatureStats full;
        full.blank();
        full.mBrutalFortifyFatigueBonus = 27.5f;
        full.mBrutalStaminaExhausted = true;
        full.mBrutalInstantRestores = { { 45.f, 0.75f }, { 1.f, 1.f } };
        full.mDead = true;
        full.mWristWound.mStart = 2.;
        full.mWristWound.mDeadline = 5.;
        full.mWristWound.mMask = 2;
        full.mWristWound.mHands[0] = std::numeric_limits<float>::quiet_NaN();
        full.mBrutalDroppedGear.push_back({ ESM::RefNum{ 42u, 1 }, 16, 123.5 });
        full.mBrutalDroppedGear.push_back({ ESM::RefNum{ 99u, -1 }, 17, 124.0 });
        full.mBrutalDroppedGear.push_back({ ESM::RefNum{ 77u, 9 }, 16, 125.0 }); // unmapped content file -> dropped

        const std::map<int, int> fileMap{ { 1, 3 } };
        ESM::CreatureStats loadedFull;
        writeAndLoad(full, loadedFull, &fileMap);
        EXPECT_FLOAT_EQ(loadedFull.mBrutalFortifyFatigueBonus, 27.5f);
        EXPECT_TRUE(loadedFull.mBrutalStaminaExhausted);
        ASSERT_EQ(loadedFull.mBrutalInstantRestores.size(), 2u);
        EXPECT_FLOAT_EQ(loadedFull.mBrutalInstantRestores[0].mMagnitude, 45.f);
        EXPECT_FLOAT_EQ(loadedFull.mBrutalInstantRestores[0].mTimeLeft, 0.75f);
        EXPECT_FLOAT_EQ(loadedFull.mBrutalInstantRestores[1].mMagnitude, 1.f);
        EXPECT_FLOAT_EQ(loadedFull.mBrutalInstantRestores[1].mTimeLeft, 1.f);
        EXPECT_TRUE(loadedFull.mHasSavedCorpsePosition);
        EXPECT_EQ(loadedFull.mWristWound.resolvedMask(), 2u);
        EXPECT_FLOAT_EQ(loadedFull.mWristWound.mHands[0], 0.f);
        ASSERT_EQ(loadedFull.mBrutalDroppedGear.size(), 2u);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[0].mItem.mIndex, 42u);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[0].mItem.mContentFile, 3);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[0].mSlot, 16);
        EXPECT_DOUBLE_EQ(loadedFull.mBrutalDroppedGear[0].mDroppedAt, 123.5);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[1].mItem.mIndex, 99u);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[1].mItem.mContentFile, -1);
        EXPECT_EQ(loadedFull.mBrutalDroppedGear[1].mSlot, 17);

        // InstantRestore default initializes to zero and load caps excessive entries.
        const ESM::InstantRestore defaultRestore{};
        EXPECT_FLOAT_EQ(defaultRestore.mMagnitude, 0.f);
        EXPECT_FLOAT_EQ(defaultRestore.mTimeLeft, 0.f);
        ESM::CreatureStats many;
        many.blank();
        for (int i = 0; i < 100; ++i)
            many.mBrutalInstantRestores.push_back({ 10.f, 0.5f });
        ESM::CreatureStats loadedMany;
        writeAndLoad(many, loadedMany);
        EXPECT_EQ(loadedMany.mBrutalInstantRestores.size(), 64u);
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

        osg::ref_ptr<osg::Camera> camera = new osg::Camera;
        stage->setCamera(camera);
        const int before = camera->referenceCount();
        osg::ref_ptr<osg::StateSet> sceneState = new osg::StateSet;
        sceneState->setMode(GL_NORMALIZE, osg::StateAttribute::ON);
        cv->pushStateSet(sceneState);
        osg::ref_ptr<osg::Geometry> triangle = new osg::Geometry;
        auto* vertices = new osg::Vec3Array;
        vertices->push_back({ 0, 0, -.5f });
        vertices->push_back({ .5f, 0, -.5f });
        vertices->push_back({ 0, .5f, -.5f });
        triangle->setVertexArray(vertices);
        triangle->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        emptyScene->addChild(triangle);
        const int triBefore = triangle->referenceCount();
        capture.begin(unionFrustum);
        EXPECT_TRUE(capture.cullInto(*cv, *emptyScene, cascadeFrustum));
        EXPECT_FALSE(bin->getStateGraphList().empty());
        capture.end();
        EXPECT_EQ(camera->referenceCount(), before);
        cv->popStateSet();
        rootStateGraph->clean();
        const int beforeRelease = triangle->referenceCount();
        EXPECT_GT(beforeRelease, triBefore);
        capture.releaseUnused();
        EXPECT_EQ(triangle->referenceCount(), beforeRelease - 1);
        cv->popModelViewMatrix();
        cv->popProjectionMatrix();
        cv->popViewport();
        osgUtil::RenderBin::removeRenderBinPrototype(proto.get());
    }

    TEST(BrutalNpcApproach, OpenGroundLeapThresholdMatchesEmpiricalTiers)
    {
        using MWMechanics::NpcApproach;

        // Early/ordinary NPCs and low-tier fighters must keep obstacle/retreat-only leaps.
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 2, 22.f, 51.f, 26.f));  // Fargoth
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 10, 50.f, 38.f, 6.f));  // Dralas Gilu
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 9, 55.f, 58.f, 6.f));   // Alvis Teri
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 20, 75.f, 66.f, 7.f));  // Imperial Guard
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 20, 75.f, 66.f, 70.f)); // Guard with buffed Acrobatics
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 5, 51.f, 54.f, 41.f));  // DB Assassin 1a
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 10, 90.f, 47.f, 6.f));  // BM Reaver 10

        // Elite warriors (including low-Acrobatics warrior classes) qualify.
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 20, 90.f, 100.f, 7.f));  // Umbra
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 19, 67.f, 74.f, 7.f));   // Ordinator Bal Ur
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 20, 64.f, 80.f, 7.f));   // Bolvyn Venim
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 30, 84.f, 85.f, 8.f));   // BM Reaver 30
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 45, 100.f, 100.f, 59.f)); // Royal Guard

        // Agile/acrobatic skirmishers qualify even below the warrior weapon-skill tier.
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 10, 58.f, 72.f, 48.f));  // DB Assassin 2
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 20, 90.f, 91.f, 64.f));  // BM Berserker

        // Ordinary humanoid creatures do not open-ground leap; elite ones do.
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(false, 3, 40.f, 50.f, 20.f));  // Skeleton
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(false, 7, 70.f, 50.f, 20.f));  // Skeleton Warrior
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(false, 9, 80.f, 50.f, 20.f));  // Dremora
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(false, 10, 80.f, 50.f, 20.f)); // Vanilla Skeleton Champion
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(false, 12, 90.f, 70.f, 20.f));  // Dremora Lord
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(false, 20, 80.f, 50.f, 20.f));  // Golden Saint
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(false, 16, 90.f, 75.f, 75.f));  // Worm Lord
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(false, 20, 100.f, 100.f, 20.f)); // BM Skeleton Champion
    }

    TEST(BrutalShieldClassification, UnifiesNonmetalExclusionsAndMetalKeywords)
    {
        using MWMechanics::isMetalShieldName;

        // Metal families (including Imperial/Templar/Dragonscale/Nordic/Indoril/HerHand/Royal/Dwrv).
        EXPECT_TRUE(isMetalShieldName("iron_shield", "a\\a_iron_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("steel_towershield", "a\\a_steel_towershield.nif"));
        EXPECT_TRUE(isMetalShieldName("silver_shield", "a\\a_silver_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("ebony_shield", "a\\a_ebony_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("dwemer_shield", "a\\a_dwrv_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("daedric_towershield", "a\\a_daedric_towershield.nif"));
        EXPECT_TRUE(isMetalShieldName("adamantium_shield", "a\\a_adamantium_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("orcish_towershield", "a\\a_orcish_towershield.nif"));
        EXPECT_TRUE(isMetalShieldName("imperial_shield", "a\\a_imperial_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("imperial_templar_shield", "a\\a_templar_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("dragonscale_towershield", "a\\a_dragonscale_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("indoril_shield", "a\\a_indoril_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("her_hand_shield", "a\\a_herhand_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("royal_guard_shield", "a\\a_royal_shield.nif"));
        EXPECT_TRUE(isMetalShieldName("custom_buckler", "a\\a_steel_buckler.nif"));

        // Nonmetal exclusions must take precedence even when a metal family word also appears.
        EXPECT_FALSE(isMetalShieldName("nordic_fur_shield", "a\\a_nordic_fur_shield.nif"));
        EXPECT_FALSE(isMetalShieldName("imperial_studded_leather_shield", "a\\a_imp_leather.nif"));
        EXPECT_FALSE(isMetalShieldName("ironwood_shield", "a\\a_wood_shield.nif"));
        EXPECT_FALSE(isMetalShieldName("glass_shield", "a\\a_glass_shield.nif"));
        EXPECT_FALSE(isMetalShieldName("chitin_shield", "a\\a_chitin_shield.nif"));
        EXPECT_FALSE(isMetalShieldName("bonemold_shield", "a\\a_bonemold_shield.nif"));
        EXPECT_FALSE(isMetalShieldName("dreugh_shield", "a\\a_dreugh_shield.nif"));
        EXPECT_FALSE(isMetalShieldName("netch_leather_shield", "a\\a_netch_shield.nif"));
        EXPECT_FALSE(isMetalShieldName("wooden_shield", "a\\a_wood_shield.nif"));
        EXPECT_FALSE(isMetalShieldName("custom_buckler", "a\\a_nordic_leather_shield.nif"));

        // Empty Ptr must safely classify as non-metal.
        EXPECT_FALSE(MWMechanics::isMetalShield(MWWorld::Ptr()));
    }

    TEST(BrutalProjectileWaterCrossing, AverageVerticalVelocityGuardsZeroAndComputesAccurateDryTime)
    {
        MWPhysics::PhysicsTaskScheduler scheduler(1.f / 60.f);
        MWPhysics::ProjectileMedium medium(scheduler.bodies());

        // Zero average vertical velocity (v0.z = +50, airEnd.z = -50 -> avgVz = 0) must never divide by zero.
        {
            const auto step = medium.step(osg::Vec3f(0.f, 0.f, 1.f), osg::Vec3f(0.f, 1000.f, 50.f), 0.1f, 1000.f, 0.f, false);
            EXPECT_TRUE(std::isfinite(step.mVelocity.x()) && std::isfinite(step.mVelocity.y())
                && std::isfinite(step.mVelocity.z()));
            EXPECT_TRUE(std::isfinite(step.mSweepVelocity.x()) && std::isfinite(step.mSweepVelocity.y())
                && std::isfinite(step.mSweepVelocity.z()));
            EXPECT_FALSE(step.mInWater);
        }

        // Slightly positive average vertical velocity with negative airEnd.z must remain finite and not snap underwater.
        {
            const auto step = medium.step(osg::Vec3f(0.f, 0.f, 0.5f), osg::Vec3f(0.f, 1000.f, 60.f), 0.1f, 1000.f, 0.f, false);
            EXPECT_TRUE(std::isfinite(step.mVelocity.z()));
            EXPECT_TRUE(std::isfinite(step.mSweepVelocity.z()));
            EXPECT_FALSE(step.mInWater);
        }

        // Falling from rest vertically (v0.z = 0, g = 1000, dt = 0.2 -> airEnd.z = -200, avgVz = -100):
        // crossing z = 0 from z = 10 uses avgVz = -100 (dryTime = 0.1s), leaving 0.1s underwater instead of 0.15s.
        {
            const auto air = medium.step(osg::Vec3f(0.f, 0.f, 10.f), osg::Vec3f(0.f, 1000.f, 0.f), 0.2f, 1000.f, std::nullopt, false);
            const auto split = medium.step(osg::Vec3f(0.f, 0.f, 10.f), osg::Vec3f(0.f, 1000.f, 0.f), 0.2f, 1000.f, 0.f, false);
            const auto allWet = medium.step(osg::Vec3f(0.f, 0.f, -0.01f), osg::Vec3f(0.f, 1000.f, 0.f), 0.2f, 1000.f, 0.f, false);
            EXPECT_TRUE(split.mTouchedWater);
            EXPECT_TRUE(split.mInWater);
            EXPECT_LT(split.mVelocity.y(), air.mVelocity.y());
            EXPECT_GT(split.mVelocity.y(), allWet.mVelocity.y());
        }
    }

    TEST(BrutalCombatContracts, CreatureStatsExposesMonotonicBlockSerialAndStrokeId)
    {
        static_assert(std::is_same_v<decltype(MWMechanics::CreatureStats::mBrutalLastBlockSerial), std::uint64_t>);
        static_assert(std::is_same_v<decltype(MWMechanics::CreatureStats::mBrutalMeleeStrokeId), std::uint64_t>);
        SUCCEED();
    }

    TEST(BrutalLethalMagicGuard, RequiresFlagAppliedAndRespectsAffectsBaseValues)
    {
        using ESM::ActiveEffect;
        using ESM::MagicEffect;

        EXPECT_FALSE(MWMechanics::isAppliedLethalMagicEffect(ActiveEffect::Flag_None));
        EXPECT_FALSE(MWMechanics::isAppliedLethalMagicEffect(ActiveEffect::Flag_Ignore_Resistances));
        EXPECT_FALSE(MWMechanics::isAppliedLethalMagicEffect(ActiveEffect::Flag_Invalid));
        EXPECT_FALSE(MWMechanics::isAppliedLethalMagicEffect(ActiveEffect::Flag_Applied | ActiveEffect::Flag_Invalid));
        EXPECT_TRUE(MWMechanics::isAppliedLethalMagicEffect(ActiveEffect::Flag_Applied));
        EXPECT_TRUE(
            MWMechanics::isAppliedLethalMagicEffect(ActiveEffect::Flag_Applied | ActiveEffect::Flag_Ignore_Resistances));

        EXPECT_TRUE(MWMechanics::shouldScaleLethalMagicDamage(MagicEffect::FireDamage, false));
        EXPECT_TRUE(MWMechanics::shouldScaleLethalMagicDamage(MagicEffect::DamageHealth, false));
        EXPECT_TRUE(MWMechanics::shouldScaleLethalMagicDamage(MagicEffect::AbsorbHealth, false));

        EXPECT_FALSE(MWMechanics::shouldScaleLethalMagicDamage(MagicEffect::FireDamage, true));
        EXPECT_FALSE(MWMechanics::shouldScaleLethalMagicDamage(MagicEffect::DamageHealth, true));
        EXPECT_FALSE(MWMechanics::shouldScaleLethalMagicDamage(MagicEffect::Poison, true));
        EXPECT_TRUE(MWMechanics::shouldScaleLethalMagicDamage(MagicEffect::AbsorbHealth, true));
    }

    TEST(BrutalCombatAttackId, ResetClearsSessionHighWaterMarkAndRestoreRaisesIt)
    {
        MWMechanics::resetCombatAttackId();
        EXPECT_EQ(MWMechanics::getLastCombatAttackId(), 0u);
        EXPECT_EQ(MWMechanics::nextCombatAttackId(), 1u);
        EXPECT_EQ(MWMechanics::nextCombatAttackId(), 2u);

        MWMechanics::restoreCombatAttackId(42u);
        EXPECT_EQ(MWMechanics::getLastCombatAttackId(), 42u);
        MWMechanics::restoreCombatAttackId(10u);
        EXPECT_EQ(MWMechanics::getLastCombatAttackId(), 42u);

        MWMechanics::resetCombatAttackId();
        EXPECT_EQ(MWMechanics::getLastCombatAttackId(), 0u);
        EXPECT_EQ(MWMechanics::nextCombatAttackId(), 1u);
        MWMechanics::resetCombatAttackId();
    }

    TEST(BrutalWristContact, TwoHandedRayDistance2MatchesExactSegmentClosestApproach)
    {
        using MWMechanics::WristContact::Zone;
        using MWMechanics::WristContact::closestSegmentPair;

        // Single-hand sphere (a == b) clamps ray projection to [0, reach].
        {
            const Zone single{ { 1.f, 5.f, 0.f }, { 1.f, 5.f, 0.f }, 1u };
            EXPECT_NEAR(single.rayDistance2({ 0.f, 1.f, 0.f }, 10.f), 1.f, 1e-5f);
            EXPECT_NEAR(single.rayDistance2({ 0.f, 1.f, 0.f }, 2.f), 1.f + 9.f, 1e-5f);
            const Zone behind{ { 1.f, -3.f, 0.f }, { 1.f, -3.f, 0.f }, 1u };
            EXPECT_NEAR(behind.rayDistance2({ 0.f, 1.f, 0.f }, 10.f), 10.f, 1e-5f);
        }

        // Two-handed segment spanning behind and in front of eye (depth < 0 on infinite line):
        // rayDistance2 must match exact closestSegmentPair on [0, reach * dir].
        {
            const Zone span{ { 1.f, -10.f, 0.f }, { 2.f, 1.f, 0.f }, 3u };
            const osg::Vec3f dir(0.f, 1.f, 0.f);
            const float expected = closestSegmentPair({}, dir * 50.f, span.a, span.b).distance2;
            EXPECT_NEAR(span.rayDistance2(dir, 50.f), expected, 1e-5f);
            // Infinite reach (as used by Sweep::select) must stay finite and match.
            const float infResult = span.rayDistance2(dir, std::numeric_limits<float>::max());
            EXPECT_TRUE(std::isfinite(infResult));
            EXPECT_NEAR(infResult, expected, 1e-5f);
        }

        // Skew 3D segment where closest point to ray lies beyond finite reach.
        {
            const Zone farSeg{ { 0.f, 20.f, 1.f }, { 2.f, 30.f, -1.f }, 3u };
            const osg::Vec3f dir(0.f, 1.f, 0.f);
            const float reach = 10.f;
            const float expected = closestSegmentPair({}, dir * reach, farSeg.a, farSeg.b).distance2;
            EXPECT_NEAR(farSeg.rayDistance2(dir, reach), expected, 1e-4f);
            // With unlimited reach, closest point lies at s = 0.25 -> p = (0.5, 22.5, 0.5) -> dist2 = 0.5.
            const float infResult = farSeg.rayDistance2(dir, std::numeric_limits<float>::max());
            EXPECT_TRUE(std::isfinite(infResult));
            EXPECT_NEAR(infResult, 0.5f, 1e-4f);
        }
    }

    TEST(BrutalCreatureStatsReset, ResetBrutalCombatStateClearsRecoilInterruptAndDeferredDeathVoice)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        env.setESMStore(store);

        MWMechanics::CreatureStats stats;
        stats.mBrutalParried = true;
        stats.mBrutalGuardBreakRecoil = true;
        stats.mBrutalInterruptMelee = true;
        stats.mBrutalDeferredDeathVoiceTicks = 4;
        stats.mBrutalClinchActive = true;
        stats.mBrutalClinchPhase = 2;

        stats.resetBrutalCombatState();

        EXPECT_FALSE(stats.mBrutalParried);
        EXPECT_FALSE(stats.mBrutalGuardBreakRecoil);
        EXPECT_FALSE(stats.mBrutalInterruptMelee);
        EXPECT_EQ(stats.mBrutalDeferredDeathVoiceTicks, 0);
        EXPECT_FALSE(stats.mBrutalClinchActive);
        EXPECT_EQ(stats.mBrutalClinchPhase, 0);
    }

    TEST(BrutalLethalMagicTimeline, IntegratesRatesStepsAndClampingAccurately)
    {
        using Entry = std::pair<float, float>;

        // Simple lethal DoT: 11 HP at -5 HP/s drops below 1.0 at t = (11 - 1) / 5 = 2.0s.
        {
            const std::array<Entry, 1> rates{ Entry{ -5.f, 3.f } };
            const float death = MWMechanics::integrateLethalMagicTimeline(11.f, 50.f, 3.f, rates, {});
            EXPECT_NEAR(death, 2.f, 1e-4f);
        }

        // Non-lethal DoT: 11 HP at -5 HP/s for only 1.5s ends at 3.5 HP >= 1.0 -> -1.f.
        {
            const std::array<Entry, 1> rates{ Entry{ -5.f, 1.5f } };
            EXPECT_LT(MWMechanics::integrateLethalMagicTimeline(11.f, 50.f, 3.f, rates, {}), 0.f);
        }

        // Competing RestoreHealth keeps actor alive during its duration, then remaining DoT kills:
        // t in [0, 1]: net = -10 + 10 = 0 -> HP stays 6.
        // t in [1, 3]: net = -10 -> drops below 1.0 at t = 1 + (6 - 1) / 10 = 1.5s.
        {
            const std::array<Entry, 2> rates{ Entry{ -10.f, 3.f }, Entry{ 10.f, 1.f } };
            const float death = MWMechanics::integrateLethalMagicTimeline(6.f, 50.f, 3.f, rates, {});
            EXPECT_NEAR(death, 1.5f, 1e-4f);
        }

        // DrainHealth step restore at t = 1.0s rescues actor and clamps at maxHp:
        // t in [0, 1]: 10 - 8*1 = 2 HP (alive).
        // at t = 1.0: +100 DrainHealth expiry, clamped to maxHp = 20.
        // t in [1, 3]: 20 - 8*2 = 4 HP >= 1.0 -> non-lethal!
        {
            const std::array<Entry, 1> rates{ Entry{ -8.f, 3.f } };
            const std::array<Entry, 1> steps{ Entry{ 1.f, 100.f } };
            EXPECT_LT(MWMechanics::integrateLethalMagicTimeline(10.f, 20.f, 3.f, rates, steps), 0.f);
        }

        // Same DrainHealth expiry at t = 1.0s, but faster DoT kills AFTER the clamped restore:
        // t in [0, 1]: 10 - 8*1 = 2 HP; at t = 1.0: clamped to maxHp = 11.
        // t in [1, 3]: -8 HP/s -> drops below 1.0 at t = 1 + (11 - 1) / 8 = 2.25s.
        {
            const std::array<Entry, 1> rates{ Entry{ -8.f, 3.f } };
            const std::array<Entry, 1> steps{ Entry{ 1.f, 100.f } };
            const float death = MWMechanics::integrateLethalMagicTimeline(10.f, 11.f, 3.f, rates, steps);
            EXPECT_NEAR(death, 2.25f, 1e-4f);
        }

        // Edge cases: non-positive window or already-dead startHp.
        {
            const std::array<Entry, 1> rates{ Entry{ -10.f, 3.f } };
            EXPECT_LT(MWMechanics::integrateLethalMagicTimeline(5.f, 50.f, 0.f, rates, {}), 0.f);
            EXPECT_LT(MWMechanics::integrateLethalMagicTimeline(0.f, 50.f, 3.f, rates, {}), 0.f);
            EXPECT_FLOAT_EQ(MWMechanics::integrateLethalMagicTimeline(0.5f, 50.f, 3.f, rates, {}), 0.f);
        }
    }
}
