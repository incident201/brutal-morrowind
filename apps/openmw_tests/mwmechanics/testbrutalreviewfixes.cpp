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
#include <apps/openmw/mwclass/npc.hpp>
#include <apps/openmw/mwmechanics/activespells.hpp>
#include <apps/openmw/mwmechanics/aicombat.hpp>
#include <apps/openmw/mwmechanics/aicombataction.hpp>
#include <apps/openmw/mwmechanics/brutalstamina.hpp>
#include <apps/openmw/mwmechanics/combat.hpp>
#include <apps/openmw/mwmechanics/creaturestats.hpp>
#include <apps/openmw/mwmechanics/magiceffects.hpp>
#include <apps/openmw/mwmechanics/npcapproach.hpp>
#include <apps/openmw/mwmechanics/npcstats.hpp>
#include <apps/openmw/mwmechanics/spelleffects.hpp>
#include <apps/openmw/mwmechanics/spellpriority.hpp>
#include <apps/openmw/mwmechanics/spells.hpp>
#include <apps/openmw/mwmechanics/wristcontact.hpp>
#include <apps/openmw/mwrender/animblendcontroller.hpp>
#include <apps/openmw/mwworld/class.hpp>
#include <apps/openmw/mwworld/esmstore.hpp>
#include <apps/openmw/mwworld/livecellref.hpp>
#include <apps/openmw/mwworld/worldimp.hpp>
#include <array>
#include <functional>
#include <map>
#include <span>
#include <utility>
#include <apps/openmw/mwphysics/actor.hpp>
#include <apps/openmw/mwphysics/mtphysics.hpp>
#include <apps/openmw/mwphysics/projectile.hpp>
#include <apps/openmw/mwstate/statemanagerimp.hpp>
#include <apps/openmw/mwworld/refdata.hpp>
#include <components/esm3/activespells.hpp>
#include <components/esm3/creaturestats.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/formatversion.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadgmst.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadspel.hpp>
#include <components/esm3/magiceffects.hpp>
#include <components/esm3/objectstate.hpp>
#include <components/esm3/projectilestate.hpp>
#include <components/esm3/spellstate.hpp>
#include <components/misc/convert.hpp>
#include <components/resource/physicsshape.hpp>
#include <components/settings/values.hpp>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <components/sceneutil/batchmaterial.hpp>
#include <components/sceneutil/shadowcullcapture.hpp>
#include <components/sceneutil/util.hpp>

namespace MWMechanics
{
    float integrateLethalMagicTimeline(float startHp, float maxHp, float windowSeconds,
        std::span<const std::pair<float, float>> rates, std::span<const std::pair<float, float>> steps);

    void syncAppliedMagicEffectMagnitude(MagicEffects& magnitudes, ESM::ActiveEffect& effect, int32_t appliedFlags,
        bool wasApplied, float oldMagnitude, float newMagnitude);

    bool evaluateHeldCombatSpell(float currentRating, float ratingIgnoringActive, float& actionCooldown,
        std::unique_ptr<Action>& currentAction, bool& readyToAttack);

    bool applyBrutalPureCasterFallback(const Spells& spells,
        const std::function<float(const ESM::Spell*)>& rateIgnoringActive, float& bestActionRating,
        std::unique_ptr<Action>& bestAction);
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

    TEST(ProjectileLead, PreservesReachableShotsBeyondFormerLimits)
    {
        using MWMechanics::projectileLeadTime;
        // A 60-unit transverse speed leaves 80 units/s along the shot line.
        EXPECT_FLOAT_EQ(projectileLeadTime(100.f, 60.f, 0.f, 1600.f, 0.f), 20.f);
        // A retreating target can require more than four direct flight times.
        const float projection = 100.f * 75.f / std::hypot(75.f, 60.f);
        const float offset = 100.f * 60.f / std::hypot(75.f, 60.f);
        EXPECT_NEAR(projectileLeadTime(100.f, 60.f, 75.f, 100.f, projection), offset / 5.f, 1e-5f);
    }

    TEST(ProjectileLead, RejectsUnreachableAndDegenerateShots)
    {
        using MWMechanics::projectileLeadTime;
        EXPECT_EQ(projectileLeadTime(100.f, 101.f, 0.f, 100.f, 0.f), 0.f);
        EXPECT_EQ(projectileLeadTime(100.f, 60.f, 80.f, 100.f, 0.f), 0.f);
        EXPECT_EQ(projectileLeadTime(100.f, 60.f, 79.9999f, 100.f, 0.f), 0.f);
        EXPECT_EQ(projectileLeadTime(100.f, 0.f, 0.f, 100.f, 100.0001f), 0.f);
        EXPECT_EQ(projectileLeadTime(100.f, 0.f, 0.f, std::numeric_limits<float>::infinity(), 0.f), 0.f);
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
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 5, 51.f, 54.f, 41.f));  // DB Assassin 1a
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 10, 90.f, 47.f, 6.f));  // BM Reaver 10

        // Trained warriors qualify even with low Acrobatics.
        EXPECT_FALSE(NpcApproach::canOpenGroundLeap(true, 20, 75.f, 59.f, 7.f));
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 20, 60.f, 60.f, 7.f));
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 20, 75.f, 66.f, 7.f));  // Imperial Guard
        EXPECT_TRUE(NpcApproach::canOpenGroundLeap(true, 20, 75.f, 66.f, 70.f)); // Guard with buffed Acrobatics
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

    class TestNpcStubClass final : public MWWorld::Class
    {
    public:
        explicit TestNpcStubClass(std::map<const MWWorld::LiveCellRefBase*, MWMechanics::NpcStats*>& statsByRef)
            : MWWorld::Class(ESM::REC_NPC_)
            , mStatsByRef(statsByRef)
        {
        }

        std::string_view getName(const MWWorld::ConstPtr&) const override { return "test_npc"; }
        bool isActor() const override { return true; }
        bool isNpc() const override { return true; }

        MWMechanics::CreatureStats& getCreatureStats(const MWWorld::Ptr& ptr) const override
        {
            return *mStatsByRef.at(ptr.getBase());
        }

        MWMechanics::NpcStats& getNpcStats(const MWWorld::Ptr& ptr) const override
        {
            return *mStatsByRef.at(ptr.getBase());
        }

    private:
        std::map<const MWWorld::LiveCellRefBase*, MWMechanics::NpcStats*>& mStatsByRef;
    };

    TEST(BrutalUpstreamFixes, LineOfSightRespectsFrameBoundariesAndActorLifetime)
    {
        struct NoStats : Misc::FrameStats
        {
            bool collectStats(const std::string&) const override { return false; }
            void setAttribute(unsigned int, const std::string&, double) override {}
        } stats;
        MWBase::Environment env;
        MWWorld::ESMStore store;
        env.setESMStore(store);
        MWClass::Npc::registerSelf();
        ESM::NPC npc;
        npc.blank();
        ESM::CellRef ref;
        ref.blank();
        MWWorld::LiveCellRef<ESM::NPC> live(ref, &npc);
        MWMechanics::NpcStats npcStats;
        std::map<const MWWorld::LiveCellRefBase*, MWMechanics::NpcStats*> lookup{ { &live, &npcStats } };
        TestNpcStubClass stub(lookup);
        live.mClass = &stub;
        Resource::PhysicsShape shape;
        shape.mCollisionBox.mExtents = { 5, 5, 10 };
        MWPhysics::PhysicsTaskScheduler scheduler(1.f / 60.f);
        JPH::BodyCreationSettings wall(new JPH::BoxShape({ 2, 20, 40 }), { 50, 0, 0 }, JPH::Quat::sIdentity(),
            JPH::EMotionType::Static, MWPhysics::ObjectLayers::WORLD);
        auto* body = scheduler.createPhysicsBody(wall);
        scheduler.addCollisionObject(body);
        const auto makeActor = [&](float x) {
            auto actor = std::make_shared<MWPhysics::Actor>(MWWorld::Ptr(&live), shape, &scheduler, false,
                DetourNavigator::CollisionShapeType::Aabb);
            actor->setSimulationPosition({ x, 0, 0 }); // Leave the initial teleport state.
            actor->setPosition({ x, 0, 0 });
            return actor;
        };
        auto first = makeActor(0);
        auto second = makeActor(100);
        EXPECT_FALSE(scheduler.getLineOfSight(first, second));
        second->setPosition({ 25, 0, 0 });
        EXPECT_FALSE(scheduler.getLineOfSight(second, first)); // Same pair within this frame.
        float accumulated = 0.f;
        std::vector<MWPhysics::Simulation> simulations;
        scheduler.applyQueuedMovements(0.f, accumulated, simulations, Misc::FrameClock::now(), 1, stats);
        second->setPosition({ 100, 0, 0 });
        EXPECT_FALSE(scheduler.getLineOfSight(first, second)); // Default expiry must not precompute the next frame.

        scheduler.resetSimulation({});
        // Keep the address fixed while replacing the owner, as in a reused allocation.
        auto oldOwner = std::shared_ptr<MWPhysics::Actor>(second.get(), [](auto*) {});
        EXPECT_FALSE(scheduler.getLineOfSight(first, oldOwner));
        oldOwner.reset();
        second->setPosition({ 25, 0, 0 });
        EXPECT_TRUE(scheduler.getLineOfSight(first, second));
        scheduler.destroyCollisionObject(body);
    }

    void insertFloatGmst(MWWorld::ESMStore& store, std::string_view id, float value)
    {
        ESM::GameSetting gmst;
        gmst.blank();
        gmst.mId = ESM::RefId::stringRefId(id);
        gmst.mValue = ESM::Variant(value);
        store.insertStatic(gmst);
    }

    void insertIntGmst(MWWorld::ESMStore& store, std::string_view id, int32_t value)
    {
        ESM::GameSetting gmst;
        gmst.blank();
        gmst.mId = ESM::RefId::stringRefId(id);
        gmst.mValue = ESM::Variant(value);
        store.insertStatic(gmst);
    }

    TEST(BrutalUpstreamFixes, RestoreFatigueNeedsAPositiveMaximum)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        env.setESMStore(store);
        MWClass::Npc::registerSelf();
        insertFloatGmst(store, "fEffectCostMult", 0.5f);
        insertFloatGmst(store, "iAlchemyMod", 2.f);
        ESM::MagicEffect restore;
        restore.blank();
        restore.mId = ESM::MagicEffect::RestoreFatigue;
        restore.mData.mBaseCost = 2.f;
        restore.mData.mFlags = ESM::MagicEffect::CastSelf;
        store.insertStatic(restore);
        store.setUp();
        ESM::NPC actor;
        actor.blank();
        ESM::CellRef ref;
        ref.blank();
        MWWorld::LiveCellRef<ESM::NPC> live(ref, &actor);
        MWMechanics::NpcStats stats;
        std::map<const MWWorld::LiveCellRefBase*, MWMechanics::NpcStats*> lookup{ { &live, &stats } };
        TestNpcStubClass stub(lookup);
        live.mClass = &stub;
        const ESM::ENAMstruct effect{ restore.mId, {}, {}, ESM::RT_Self, 0, 1, 10, 10 };
        MWMechanics::DynamicStat<float> fatigue(0.f);
        fatigue.setCurrent(-10.f, true);
        stats.setFatigue(fatigue);
        EXPECT_EQ(MWMechanics::rateEffect(effect, MWWorld::Ptr(&live), {}), 0.f);
        fatigue = MWMechanics::DynamicStat<float>(100.f);
        fatigue.setCurrent(10.f);
        stats.setFatigue(fatigue);
        EXPECT_GT(MWMechanics::rateEffect(effect, MWWorld::Ptr(&live), {}), 0.f);
    }

    TEST(BrutalUpstreamFixes, MagicEffectsQuantizationEliminatesDriftAndRoundTrips)
    {
        using MWMechanics::EffectKey;
        using MWMechanics::EffectParam;
        using MWMechanics::MagicEffects;

        const EffectKey key(ESM::MagicEffect::FireDamage);

        // Classic #8539 repro: adding 0.67f and 1.0f then removing in reverse or forward order
        // previously left -1/1024 (-0.0009765625f) drift because truncate() truncated toward zero.
        {
            MagicEffects effects;
            effects.add(key, EffectParam(0.67f));
            effects.add(key, EffectParam(1.0f));
            effects.add(key, EffectParam(-0.67f));
            effects.add(key, EffectParam(-1.0f));
            EXPECT_FLOAT_EQ(effects.getOrDefault(key).getModifier(), 0.f);
        }

        // Reverse add/remove ordering across multiple fractional magnitudes must cancel identically.
        {
            MagicEffects effects;
            const std::array<float, 6> mags{ 0.67f, 1.0f, 0.33f, 0.1f, 0.2f, 3.14159f };
            for (float m : mags)
                effects.add(key, EffectParam(m));
            for (float m : mags)
                effects.add(key, EffectParam(-m));
            EXPECT_FLOAT_EQ(effects.getOrDefault(key).getModifier(), 0.f);

            // Clean zeroed modifiers must NOT emit stale MODI entries on save.
            ESM::MagicEffects saved;
            effects.writeState(saved);
            EXPECT_TRUE(saved.mEffects.empty());
        }

        // Updating an already-applied magnitude (0.1f -> 0.2f) then removing must not drift by 1/1024.
        {
            MagicEffects effects;
            ESM::ActiveEffect active{};
            active.mEffectId = ESM::MagicEffect::FireDamage;
            active.mFlags = ESM::ActiveEffect::Flag_None;

            MWMechanics::syncAppliedMagicEffectMagnitude(
                effects, active, ESM::ActiveEffect::Flag_Applied, false, 0.f, 0.1f);
            active.mFlags |= ESM::ActiveEffect::Flag_Applied;
            MWMechanics::syncAppliedMagicEffectMagnitude(
                effects, active, ESM::ActiveEffect::Flag_Applied, true, active.mMagnitude, 0.2f);
            effects.add(key, EffectParam(-active.mMagnitude));
            EXPECT_FLOAT_EQ(effects.getOrDefault(key).getModifier(), 0.f);
        }

        // Binary save/load round trip of active quantized modifiers and legacy unquantized MODI recovery.
        {
            MagicEffects src;
            src.add(key, EffectParam(0.67f));
            src.add(key, EffectParam(1.0f));

            ESM::MagicEffects esmOut;
            src.writeState(esmOut);
            ASSERT_EQ(esmOut.mEffects.size(), 1u);

            std::stringstream stream;
            ESM::ESMWriter writer;
            writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
            writer.setRecordCount(1);
            writer.save(stream);
            writer.startRecord(ESM::REC_CSTA);
            esmOut.save(writer);
            writer.endRecord(ESM::REC_CSTA);
            writer.close();

            ESM::ESMReader reader;
            reader.open(std::make_unique<std::istringstream>(stream.str()), "magiceffects.omwsave");
            ASSERT_EQ(reader.getRecName(), ESM::REC_CSTA);
            reader.getRecHeader();
            ESM::MagicEffects esmIn;
            esmIn.load(reader);
            EXPECT_FALSE(reader.hasMoreSubs());

            MagicEffects loaded;
            loaded.readState(esmIn);
            loaded.add(key, EffectParam(-0.67f));
            loaded.add(key, EffectParam(-1.0f));
            EXPECT_FLOAT_EQ(loaded.getOrDefault(key).getModifier(), 0.f);

            // Legacy save containing an unquantized 0.67f modifier heals to 0.0f on removal.
            ESM::MagicEffects legacy;
            legacy.mEffects[ESM::MagicEffect::FireDamage] = { 0, 0.67f };
            MagicEffects legacyLoaded;
            legacyLoaded.readState(legacy);
            legacyLoaded.add(key, EffectParam(-0.67f));
            EXPECT_FLOAT_EQ(legacyLoaded.getOrDefault(key).getModifier(), 0.f);
        }

        // Large / non-finite guard in quantizeModifier must not overflow or corrupt values.
        {
            EffectParam large(20000.f);
            EXPECT_FLOAT_EQ(large.getModifier(), 20000.f);
            large -= EffectParam(20000.f);
            EXPECT_FLOAT_EQ(large.getModifier(), 0.f);
        }
    }

    TEST(BrutalUpstreamFixes, UnappliedMagicEffectsDoNotLeakModifiers)
    {
        using MWMechanics::EffectKey;
        using MWMechanics::EffectParam;
        using MWMechanics::MagicEffects;

        // #9188 case 1: applyActorMagicEffect returns Flag_Remove without Flag_Applied
        // (e.g. DrainHealth/AbsorbHealth under tgm, DrainSkill on creature).
        {
            MagicEffects magnitudes;
            ESM::ActiveEffect effect{};
            effect.mEffectId = ESM::MagicEffect::DrainHealth;
            effect.mFlags = ESM::ActiveEffect::Flag_None;

            const int32_t applied = ESM::ActiveEffect::Flag_Remove;
            MWMechanics::syncAppliedMagicEffectMagnitude(magnitudes, effect, applied, false, 0.f, 25.f);
            effect.mFlags |= applied;

            EXPECT_FLOAT_EQ(effect.mMagnitude, 0.f);
            EXPECT_FLOAT_EQ(magnitudes.getOrDefault(EffectKey(ESM::MagicEffect::DrainHealth)).getModifier(), 0.f);

            // onMagicEffectRemoved must early-return when Flag_Applied is unset.
            MWMechanics::ActiveSpells::ActiveSpellParams params(
                MWWorld::Ptr(), ESM::RefId::stringRefId("test_drain"), "Drain", ESM::RefNum{});
            MWMechanics::onMagicEffectRemoved(MWWorld::Ptr(), params, effect);
            EXPECT_FLOAT_EQ(magnitudes.getOrDefault(EffectKey(ESM::MagicEffect::DrainHealth)).getModifier(), 0.f);
        }

        // #9188 case 2: applyActorMagicEffect returns Flag_Invalid without Flag_Applied
        // (e.g. DisintegrateWeapon on creature without inventory).
        {
            MagicEffects magnitudes;
            ESM::ActiveEffect effect{};
            effect.mEffectId = ESM::MagicEffect::DisintegrateWeapon;
            effect.mFlags = ESM::ActiveEffect::Flag_None;

            const int32_t applied = ESM::ActiveEffect::Flag_Remove | ESM::ActiveEffect::Flag_Invalid;
            MWMechanics::syncAppliedMagicEffectMagnitude(magnitudes, effect, applied, false, 0.f, 15.f);
            effect.mFlags |= applied;

            EXPECT_FLOAT_EQ(effect.mMagnitude, 0.f);
            EXPECT_FLOAT_EQ(magnitudes.getOrDefault(EffectKey(ESM::MagicEffect::DisintegrateWeapon)).getModifier(), 0.f);
        }

        // #9188 case 3: effect applied on tick 1, then tgm toggled on tick 2 (wasApplied == true,
        // applied lacks Flag_Applied). Must preserve oldMagnitude so removal balances cleanly to 0.0f.
        {
            MagicEffects magnitudes;
            const EffectKey key(ESM::MagicEffect::AbsorbHealth);
            ESM::ActiveEffect effect{};
            effect.mEffectId = ESM::MagicEffect::AbsorbHealth;
            effect.mFlags = ESM::ActiveEffect::Flag_None;

            MWMechanics::syncAppliedMagicEffectMagnitude(
                magnitudes, effect, ESM::ActiveEffect::Flag_Applied | ESM::ActiveEffect::Flag_Remove, false, 0.f, 10.5f);
            effect.mFlags |= ESM::ActiveEffect::Flag_Applied | ESM::ActiveEffect::Flag_Remove;
            EXPECT_FLOAT_EQ(effect.mMagnitude, 10.5f);
            EXPECT_FLOAT_EQ(magnitudes.getOrDefault(key).getModifier(), 10.5f);

            // Tick 2 under tgm: applyActorMagicEffect returns Flag_Remove only; new roll was 14.25f.
            MWMechanics::syncAppliedMagicEffectMagnitude(
                magnitudes, effect, ESM::ActiveEffect::Flag_Remove, true, effect.mMagnitude, 14.25f);
            EXPECT_FLOAT_EQ(effect.mMagnitude, 10.5f);
            EXPECT_FLOAT_EQ(magnitudes.getOrDefault(key).getModifier(), 10.5f);

            // Removal subtracts effect.mMagnitude -> exact 0.0f.
            magnitudes.add(key, EffectParam(-effect.mMagnitude));
            EXPECT_FLOAT_EQ(magnitudes.getOrDefault(key).getModifier(), 0.f);
        }
    }

    TEST(BrutalUpstreamFixes, DiseaseContractPersistsPerInstanceWithoutMutatingBaseRecord)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        env.setESMStore(store);

        const ESM::RefId diseaseId = ESM::RefId::stringRefId("test_brown_rot");
        const ESM::RefId blightId = ESM::RefId::stringRefId("test_ash_woe");
        const ESM::RefId creatureId = ESM::RefId::stringRefId("test_summon_scamp");
        const ESM::RefId npcId = ESM::RefId::stringRefId("test_guard_clone");

        ESM::Spell disease;
        disease.blank();
        disease.mId = diseaseId;
        disease.mData.mType = ESM::Spell::ST_Disease;
        store.insertStatic(disease);

        ESM::Spell blight;
        blight.blank();
        blight.mId = blightId;
        blight.mData.mType = ESM::Spell::ST_Blight;
        store.insertStatic(blight);

        ESM::Creature crea;
        crea.blank();
        crea.mId = creatureId;
        store.insertStatic(crea);

        ESM::NPC npc;
        npc.blank();
        npc.mId = npcId;
        store.insertStatic(npc);

        store.setUp();

        const ESM::Spell* diseasePtr = store.get<ESM::Spell>().find(diseaseId);
        const ESM::Spell* blightPtr = store.get<ESM::Spell>().find(blightId);

        // Two summoned creatures sharing the same base ESM::Creature record.
        MWMechanics::Spells summonA;
        MWMechanics::Spells summonB;
        summonA.setSpells(creatureId, false);
        summonB.setSpells(creatureId, false);

        // #9365: diseaseContact calls add(spell, false) so only summonA catches the diseases.
        summonA.add(diseasePtr, false);
        summonA.add(blightPtr, false);

        EXPECT_TRUE(summonA.hasSpell(diseaseId));
        EXPECT_TRUE(summonA.hasSpell(blightId));
        EXPECT_TRUE(summonA.hasCommonDisease());
        EXPECT_TRUE(summonA.hasBlightDisease());
        EXPECT_FALSE(summonB.hasSpell(diseaseId));
        EXPECT_FALSE(summonB.hasSpell(blightId));
        EXPECT_TRUE(store.get<ESM::Creature>().find(creatureId)->mSpells.mList.empty());

        // Same isolation for shared base ESM::NPC records.
        MWMechanics::Spells npcA;
        MWMechanics::Spells npcB;
        npcA.setSpells(npcId, false);
        npcB.setSpells(npcId, false);
        npcA.add(diseasePtr, false);
        EXPECT_TRUE(npcA.hasSpell(diseaseId));
        EXPECT_FALSE(npcB.hasSpell(diseaseId));
        EXPECT_TRUE(store.get<ESM::NPC>().find(npcId)->mSpells.mList.empty());

        // Save/load round trip via ESM::SpellState must persist diseases on summonA only.
        ESM::SpellState savedState;
        summonA.writeState(savedState);

        std::stringstream stream;
        ESM::ESMWriter writer;
        writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
        writer.setRecordCount(1);
        writer.save(stream);
        writer.startRecord(ESM::REC_CSTA);
        savedState.save(writer);
        writer.endRecord(ESM::REC_CSTA);
        writer.close();

        ESM::ESMReader reader;
        reader.open(std::make_unique<std::istringstream>(stream.str()), "disease.omwsave");
        ASSERT_EQ(reader.getRecName(), ESM::REC_CSTA);
        reader.getRecHeader();
        ESM::SpellState loadedState;
        loadedState.load(reader);
        EXPECT_FALSE(reader.hasMoreSubs());

        MWMechanics::Spells reloadedA;
        reloadedA.setSpells(creatureId, false);
        reloadedA.readState(loadedState, nullptr);
        EXPECT_TRUE(reloadedA.hasSpell(diseaseId));
        EXPECT_TRUE(reloadedA.hasSpell(blightId));

        // Freshly spawned instance of the same base creature remains disease-free.
        MWMechanics::Spells summonC;
        summonC.setSpells(creatureId, false);
        EXPECT_FALSE(summonC.hasSpell(diseaseId));
        EXPECT_FALSE(summonC.hasSpell(blightId));
        EXPECT_TRUE(store.get<ESM::Creature>().find(creatureId)->mSpells.mList.empty());

        // Purging disease from reloadedA cures only reloadedA without affecting summonA or base record.
        reloadedA.purgeCommonDisease();
        EXPECT_FALSE(reloadedA.hasSpell(diseaseId));
        EXPECT_TRUE(reloadedA.hasSpell(blightId));
        EXPECT_TRUE(summonA.hasSpell(diseaseId));
        EXPECT_TRUE(store.get<ESM::Creature>().find(creatureId)->mSpells.mList.empty());
    }

    TEST(BrutalUpstreamFixes, PureCasterFallbackLeavesAntiFleeAtZeroForSummonerFlee)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        env.setESMStore(store);
        MWClass::Npc::registerSelf();

        insertFloatGmst(store, "fAIFleeHealthMult", 7.f);
        insertFloatGmst(store, "fAIFleeFleeMult", 0.3f);
        insertIntGmst(store, "iWereWolfLevelToAttack", 20);
        insertIntGmst(store, "iWereWolfFleeMod", 100);

        const ESM::RefId selfSpellId = ESM::RefId::stringRefId("test_shield_self");
        const ESM::RefId dotSpellId = ESM::RefId::stringRefId("test_fire_touch_dot");
        const ESM::RefId npcId = ESM::RefId::stringRefId("test_summoner_npc");

        ESM::Spell selfSpell;
        selfSpell.blank();
        selfSpell.mId = selfSpellId;
        selfSpell.mData.mType = ESM::Spell::ST_Spell;
        selfSpell.mEffects.populate(
            { ESM::ENAMstruct{ ESM::MagicEffect::Shield, {}, {}, ESM::RT_Self, 0, 10, 10, 10 } });
        store.insertStatic(selfSpell);

        ESM::Spell dotSpell;
        dotSpell.blank();
        dotSpell.mId = dotSpellId;
        dotSpell.mData.mType = ESM::Spell::ST_Spell;
        dotSpell.mEffects.populate(
            { ESM::ENAMstruct{ ESM::MagicEffect::FireDamage, {}, {}, ESM::RT_Touch, 0, 10, 5, 5 } });
        store.insertStatic(dotSpell);

        ESM::NPC npcBase;
        npcBase.blank();
        npcBase.mId = npcId;
        store.insertStatic(npcBase);
        store.setUp();

        MWMechanics::Spells casterSpells;
        casterSpells.setSpells(npcId, false);
        casterSpells.add(store.get<ESM::Spell>().find(selfSpellId), false);
        casterSpells.add(store.get<ESM::Spell>().find(dotSpellId), false);

        float bestActionRating = 0.f;
        float antiFleeRating = 0.f;
        std::unique_ptr<MWMechanics::Action> bestAction = std::make_unique<MWMechanics::ActionWeapon>(MWWorld::Ptr());

        // Fallback picks the Touch DoT spell (ignoring RT_Self) without modifying antiFleeRating.
        const bool picked = MWMechanics::applyBrutalPureCasterFallback(
            casterSpells,
            [&](const ESM::Spell* spell) { return spell->mId == dotSpellId ? 42.f : 100.f; },
            bestActionRating, bestAction);
        EXPECT_TRUE(picked);
        EXPECT_FLOAT_EQ(bestActionRating, 42.f);
        EXPECT_EQ(bestAction->getSpell(), dotSpellId);
        EXPECT_FLOAT_EQ(antiFleeRating, 0.f);

        // Set up two stub NPCs to exercise real makeFleeDecision.
        std::map<const MWWorld::LiveCellRefBase*, MWMechanics::NpcStats*> statsByRef;
        TestNpcStubClass stubClass(statsByRef);

        MWMechanics::NpcStats casterStats;
        casterStats.setHealth(100.f);
        casterStats.setAiSetting(MWMechanics::AiSetting::Flee, 0);
        MWMechanics::NpcStats targetStats;
        targetStats.setHealth(100.f);

        ESM::CellRef refA{};
        refA.blank();
        refA.mRefID = npcId;
        MWWorld::LiveCellRef<ESM::NPC> liveCaster(refA, store.get<ESM::NPC>().find(npcId));
        MWWorld::LiveCellRef<ESM::NPC> liveTarget(refA, store.get<ESM::NPC>().find(npcId));
        liveCaster.mClass = &stubClass;
        liveTarget.mClass = &stubClass;
        statsByRef[&liveCaster] = &casterStats;
        statsByRef[&liveTarget] = &targetStats;

        MWWorld::Ptr casterPtr(&liveCaster);
        MWWorld::Ptr targetPtr(&liveTarget);

        // Non-summoner pure caster with flee == 0 does NOT flee and keeps holding spell range.
        EXPECT_FALSE(MWMechanics::makeFleeDecision(casterPtr, targetPtr, antiFleeRating));

        // Summoner with an active summon MUST flee when antiFleeRating stays 0.f (#5354).
        casterStats.getSummonedCreatureMap().emplace(
            ESM::MagicEffect::SummonAncestralGhost, ESM::RefNum{ 1u, -1 });
        EXPECT_TRUE(MWMechanics::makeFleeDecision(casterPtr, targetPtr, antiFleeRating));
        // Confirm the old bug: raising antiFleeRating > 0 blocked post-summon flee.
        EXPECT_FALSE(MWMechanics::makeFleeDecision(casterPtr, targetPtr, 42.f));
    }

    TEST(BrutalUpstreamFixes, HeldCombatSpellInvalidatesOnDrawStateSwitchButKeepsTickingDot)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        env.setESMStore(store);
        MWClass::Npc::registerSelf();

        insertFloatGmst(store, "fEffectCostMult", 0.5f);
        insertFloatGmst(store, "iAlchemyMod", 2.f);

        auto addHarmfulMgef = [&](ESM::RefId id, int32_t extraFlags = 0) {
            ESM::MagicEffect mgef;
            mgef.blank();
            mgef.mId = id;
            mgef.mData.mBaseCost = 2.f;
            mgef.mData.mFlags = ESM::MagicEffect::Harmful | ESM::MagicEffect::CastTouch | extraFlags;
            store.insertStatic(mgef);
        };
        addHarmfulMgef(ESM::MagicEffect::Blind);
        addHarmfulMgef(ESM::MagicEffect::Sound);
        addHarmfulMgef(ESM::MagicEffect::Silence, ESM::MagicEffect::NoMagnitude);

        const ESM::RefId npcId = ESM::RefId::stringRefId("test_caster_target");
        ESM::NPC npcBase;
        npcBase.blank();
        npcBase.mId = npcId;
        store.insertStatic(npcBase);
        store.setUp();

        std::map<const MWWorld::LiveCellRefBase*, MWMechanics::NpcStats*> statsByRef;
        TestNpcStubClass stubClass(statsByRef);
        MWMechanics::NpcStats casterStats;
        MWMechanics::NpcStats targetStats;

        ESM::CellRef ref{};
        ref.blank();
        ref.mRefID = npcId;
        MWWorld::LiveCellRef<ESM::NPC> liveCaster(ref, store.get<ESM::NPC>().find(npcId));
        MWWorld::LiveCellRef<ESM::NPC> liveTarget(ref, store.get<ESM::NPC>().find(npcId));
        liveCaster.mClass = &stubClass;
        liveTarget.mClass = &stubClass;
        statsByRef[&liveCaster] = &casterStats;
        statsByRef[&liveTarget] = &targetStats;

        MWWorld::Ptr casterPtr(&liveCaster);
        MWWorld::Ptr targetPtr(&liveTarget);

        const ESM::ENAMstruct blindEffect{ ESM::MagicEffect::Blind, {}, {}, ESM::RT_Touch, 0, 10, 20, 20 };
        const ESM::ENAMstruct silenceEffect{ ESM::MagicEffect::Silence, {}, {}, ESM::RT_Touch, 0, 10, 1, 1 };

        // Blind rates > 0 against Weapon draw state, then drops to 0 when target switches to Spell/Nothing.
        targetStats.setDrawState(MWMechanics::DrawState::Weapon);
        const float blindVsWeapon = MWMechanics::rateEffect(blindEffect, casterPtr, targetPtr);
        EXPECT_GT(blindVsWeapon, 0.f);

        targetStats.setDrawState(MWMechanics::DrawState::Spell);
        const float blindVsSpell = MWMechanics::rateEffect(blindEffect, casterPtr, targetPtr);
        EXPECT_FLOAT_EQ(blindVsSpell, 0.f);

        // Silence rates > 0 against Spell draw state, then drops to 0 when target switches to Weapon.
        EXPECT_GT(MWMechanics::rateEffect(silenceEffect, casterPtr, targetPtr), 0.f);
        targetStats.setDrawState(MWMechanics::DrawState::Weapon);
        EXPECT_FLOAT_EQ(MWMechanics::rateEffect(silenceEffect, casterPtr, targetPtr), 0.f);

        // #7111: When DrawState switch invalidates the held spell (both current and ignoring-active ratings <= 0),
        // evaluateHeldCombatSpell immediately clears mActionCooldown, mCurrentAction, and mReadyToAttack.
        {
            float actionCooldown = 2.5f;
            std::unique_ptr<MWMechanics::Action> currentAction
                = std::make_unique<MWMechanics::ActionSpell>(ESM::RefId::stringRefId("test_blind_spell"));
            bool readyToAttack = true;

            const bool canStart = MWMechanics::evaluateHeldCombatSpell(
                blindVsSpell, blindVsSpell, actionCooldown, currentAction, readyToAttack);
            EXPECT_FALSE(canStart);
            EXPECT_FLOAT_EQ(actionCooldown, 0.f);
            EXPECT_EQ(currentAction, nullptr);
            EXPECT_FALSE(readyToAttack);
        }

        // Pure caster waiting for a still-ticking DoT (current == 0, ignoring-active > 0) MUST keep holding its spell.
        {
            float actionCooldown = 0.5f;
            const ESM::RefId dotId = ESM::RefId::stringRefId("test_dot_spell");
            std::unique_ptr<MWMechanics::Action> currentAction = std::make_unique<MWMechanics::ActionSpell>(dotId);
            bool readyToAttack = true;

            const bool canStart = MWMechanics::evaluateHeldCombatSpell(
                0.f, 25.f, actionCooldown, currentAction, readyToAttack);
            EXPECT_FALSE(canStart);
            EXPECT_FLOAT_EQ(actionCooldown, 0.5f);
            ASSERT_NE(currentAction, nullptr);
            EXPECT_EQ(currentAction->getSpell(), dotId);
            EXPECT_TRUE(readyToAttack);
        }

        // Ready-to-cast spell (current > 0) returns true and preserves state.
        {
            float actionCooldown = 0.f;
            const ESM::RefId readyId = ESM::RefId::stringRefId("test_ready_spell");
            std::unique_ptr<MWMechanics::Action> currentAction = std::make_unique<MWMechanics::ActionSpell>(readyId);
            bool readyToAttack = true;

            const bool canStart = MWMechanics::evaluateHeldCombatSpell(
                blindVsWeapon, blindVsWeapon, actionCooldown, currentAction, readyToAttack);
            EXPECT_TRUE(canStart);
            ASSERT_NE(currentAction, nullptr);
            EXPECT_EQ(currentAction->getSpell(), readyId);
            EXPECT_TRUE(readyToAttack);
        }
    }

    TEST(BrutalAdrenalineCounter, ExecutionThresholdAndHpFactor)
    {
        // Full strong enemy (tier 1.0) resists unconditional one-shot execution above 30% HP;
        // borderline strong enemies transition smoothly up to 80% HP.
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineExecThreshold(1.0f), 0.30f, 1e-5f);
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineExecThreshold(0.5f), 0.55f, 1e-5f);
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineExecThreshold(0.0f), 0.80f, 1e-5f);
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineExecThreshold(2.0f), 0.30f, 1e-5f);
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineExecThreshold(-1.0f), 0.80f, 1e-5f);

        // Active counter HP factor: 0% at or below 30% HP, 100% at or above 95% HP, linear in between.
        EXPECT_FLOAT_EQ(MWMechanics::computeBrutalAdrenalineCounterHpFactor(0.0f), 0.f);
        EXPECT_FLOAT_EQ(MWMechanics::computeBrutalAdrenalineCounterHpFactor(0.30f), 0.f);
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineCounterHpFactor(0.625f), 0.50f, 1e-5f);
        EXPECT_FLOAT_EQ(MWMechanics::computeBrutalAdrenalineCounterHpFactor(0.95f), 1.f);
        EXPECT_FLOAT_EQ(MWMechanics::computeBrutalAdrenalineCounterHpFactor(1.0f), 1.f);
    }

    TEST(BrutalAdrenalineCounter, StatBasedDisarmChance)
    {
        using Params = MWMechanics::BrutalAdrenalineDisarmParams;

        // Equal 1H weapon parry at full fatigue/health -> 24% base.
        Params equalWeapon;
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineDisarmChance(equalWeapon), 0.24f, 1e-5f);

        // Active shield resists disarm more than weapon parry; passive shield gives way more easily.
        Params activeShield = equalWeapon;
        activeShield.mShield = true;
        activeShield.mActiveGuard = true;
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineDisarmChance(activeShield), 0.16f, 1e-5f);

        Params passiveShield = activeShield;
        passiveShield.mActiveGuard = false;
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineDisarmChance(passiveShield), 0.28f, 1e-5f);
        EXPECT_LT(MWMechanics::computeBrutalAdrenalineDisarmChance(activeShield),
            MWMechanics::computeBrutalAdrenalineDisarmChance(equalWeapon));
        EXPECT_GT(MWMechanics::computeBrutalAdrenalineDisarmChance(passiveShield),
            MWMechanics::computeBrutalAdrenalineDisarmChance(activeShield));

        // Floor is 5% even when a weak dagger attacker hits a master defender's active shield.
        Params outmatched;
        outmatched.mAttackerSkill = 20.f;
        outmatched.mDefenderSkill = 100.f;
        outmatched.mAttackerStrength = 35.f;
        outmatched.mDefenderStrength = 100.f;
        outmatched.mShield = true;
        outmatched.mActiveGuard = true;
        outmatched.mAttackerLightWeapon = true;
        EXPECT_FLOAT_EQ(MWMechanics::computeBrutalAdrenalineDisarmChance(outmatched), 0.05f);

        // Skill, strength, defender fatigue depletion, and 2H weight all increase disarm chance.
        Params fatigued = equalWeapon;
        fatigued.mDefenderFatigueRatio = 0.15f;
        EXPECT_GT(MWMechanics::computeBrutalAdrenalineDisarmChance(fatigued),
            MWMechanics::computeBrutalAdrenalineDisarmChance(equalWeapon));

        Params heavyVsOneHand = equalWeapon;
        heavyVsOneHand.mAttackerTwoHanded = true;
        heavyVsOneHand.mDefenderTwoHanded = false;
        EXPECT_NEAR(MWMechanics::computeBrutalAdrenalineDisarmChance(heavyVsOneHand), 0.36f, 1e-5f);

        // Caps remain well below 100% so strong enemies do not automatically lose gear.
        Params maxWeapon;
        maxWeapon.mAttackerSkill = 100.f;
        maxWeapon.mDefenderSkill = 0.f;
        maxWeapon.mAttackerStrength = 150.f;
        maxWeapon.mDefenderStrength = 10.f;
        maxWeapon.mDefenderFatigueRatio = 0.f;
        maxWeapon.mDefenderHealthRatio = 0.30f;
        maxWeapon.mAttackerTwoHanded = true;
        EXPECT_FLOAT_EQ(MWMechanics::computeBrutalAdrenalineDisarmChance(maxWeapon), 0.70f);

        Params maxActiveShield = maxWeapon;
        maxActiveShield.mShield = true;
        maxActiveShield.mActiveGuard = true;
        EXPECT_FLOAT_EQ(MWMechanics::computeBrutalAdrenalineDisarmChance(maxActiveShield), 0.55f);

        Params maxPassiveShield = maxActiveShield;
        maxPassiveShield.mActiveGuard = false;
        EXPECT_FLOAT_EQ(MWMechanics::computeBrutalAdrenalineDisarmChance(maxPassiveShield), 0.65f);
    }

    TEST(BrutalGroundFinisher, WeaknessClassificationAndDeduplication)
    {
        EXPECT_TRUE(MWMechanics::isWeaknessMagicEffect(ESM::MagicEffect::WeaknessToMagicka));
        EXPECT_TRUE(MWMechanics::isWeaknessMagicEffect(ESM::MagicEffect::WeaknessToFire));
        EXPECT_TRUE(MWMechanics::isWeaknessMagicEffect(ESM::MagicEffect::WeaknessToFrost));
        EXPECT_TRUE(MWMechanics::isWeaknessMagicEffect(ESM::MagicEffect::WeaknessToShock));
        EXPECT_TRUE(MWMechanics::isWeaknessMagicEffect(ESM::MagicEffect::WeaknessToPoison));

        EXPECT_FALSE(MWMechanics::isWeaknessMagicEffect(ESM::MagicEffect::WeaknessToNormalWeapons));
        EXPECT_FALSE(MWMechanics::isWeaknessMagicEffect(ESM::MagicEffect::AbsorbHealth));
        EXPECT_FALSE(MWMechanics::isWeaknessMagicEffect(ESM::MagicEffect::ResistMagicka));

        // Removing a replaced non-stackable weapon's existing Weakness before applying the fresh
        // strike's Weakness keeps the simulated resistance exact instead of double-counting,
        // and sequential WeaknessToMagicka -> WeaknessToFire compounds onto subsequent FireDamage.
        MWMechanics::MagicEffects eff;
        eff.add(MWMechanics::EffectKey(ESM::MagicEffect::WeaknessToMagicka), MWMechanics::EffectParam(100.f));
        eff.add(MWMechanics::EffectKey(ESM::MagicEffect::WeaknessToMagicka), MWMechanics::EffectParam(-100.f));
        EXPECT_NEAR(eff.getOrDefault(ESM::MagicEffect::WeaknessToMagicka).getMagnitude(), 0.f, 1e-5f);
        eff.add(MWMechanics::EffectKey(ESM::MagicEffect::WeaknessToMagicka), MWMechanics::EffectParam(100.f));
        const float magickaScale = 1.f + eff.getOrDefault(ESM::MagicEffect::WeaknessToMagicka).getMagnitude() / 100.f;
        EXPECT_NEAR(magickaScale, 2.f, 1e-5f);
        eff.add(MWMechanics::EffectKey(ESM::MagicEffect::WeaknessToFire), MWMechanics::EffectParam(100.f * magickaScale));
        const float fireScale = 1.f + eff.getOrDefault(ESM::MagicEffect::WeaknessToFire).getMagnitude() / 100.f;
        EXPECT_NEAR(fireScale, 3.f, 1e-5f);
    }

    TEST(BrutalAnimBlendLoopWrap, AnimationClockBlendCompletesAcrossLoopWrap)
    {
        struct TestKeyframeController : SceneUtil::KeyframeController
        {
            osg::Object* cloneType() const override { return new TestKeyframeController; }
            osg::Object* clone(const osg::CopyOp&) const override { return new TestKeyframeController; }
            const char* libraryName() const override { return "test"; }
            const char* className() const override { return "TestKeyframeController"; }
            osg::Callback* getAsCallback() override { return nullptr; }
            KfTransform getCurrentTransformation(osg::NodeVisitor*) override
            {
                return { osg::Vec3f(), osg::Quat(), 1.f };
            }
        };

        auto rules = std::make_shared<SceneUtil::AnimBlendRules>(std::vector<SceneUtil::AnimBlendRules::BlendRule>{
            { "idle", "*", "loop_clip", "*", 0.2f, "linear", true },
        });

        osg::ref_ptr<TestKeyframeController> kft1 = new TestKeyframeController;
        osg::ref_ptr<TestKeyframeController> kft2 = new TestKeyframeController;
        *kft2->mTime = 0.90f;

        MWRender::AnimBlendStateData initial{ "idle", "start", 0.f };
        osg::ref_ptr<MWRender::NifAnimBlendController> ctrl
            = new MWRender::NifAnimBlendController(kft1, initial, rules);

        osg::ref_ptr<NifOsg::MatrixTransform> node = new NifOsg::MatrixTransform;
        osg::NodeVisitor nv;
        osg::ref_ptr<osg::FrameStamp> fs = new osg::FrameStamp;
        fs->setSimulationTime(1.0);
        nv.setFrameStamp(fs);

        MWRender::AnimBlendStateData next{ "loop_clip", "start", 0.90f };
        ctrl->setKeyframeTrack(kft2, next, rules);

        // Start blend at t=0.90 -> advance to t=0.98 (40% blended)
        (*ctrl)(node.get(), &nv);
        EXPECT_TRUE(ctrl->isBlending());

        *kft2->mTime = 0.98f;
        fs->setSimulationTime(1.08);
        (*ctrl)(node.get(), &nv);
        EXPECT_TRUE(ctrl->isBlending());

        // Loop wraps back to t=0.02, then advances past the remaining 0.12s of the 0.20s blend.
        *kft2->mTime = 0.02f;
        fs->setSimulationTime(1.12);
        (*ctrl)(node.get(), &nv);
        EXPECT_TRUE(ctrl->isBlending());

        *kft2->mTime = 0.16f;
        fs->setSimulationTime(1.26);
        (*ctrl)(node.get(), &nv);
        EXPECT_FALSE(ctrl->isBlending());
    }

    TEST(BrutalAdrenalineFinisherClamp, RequiresBothVictimAndLethalFlagsToHoldAtOneHp)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        env.setESMStore(store);

        MWMechanics::CreatureStats stats;
        stats.setHealth(MWMechanics::DynamicStat<float>(100.f, 100.f, 50.f));
        stats.mBrutalDeferOnStrikeLethal = true;

        // With both Victim and VictimLethal armed (before on-strike enchantment runs),
        // lethal damage clamps at 1 HP in the finisher guard before reaching on-strike deferral/death.
        stats.mBrutalAdrenalineFinisherVictim = true;
        stats.mBrutalAdrenalineFinisherVictimLethal = true;
        stats.setHealth(MWMechanics::DynamicStat<float>(100.f, 100.f, 0.f));
        EXPECT_FALSE(stats.isDead());
        EXPECT_FALSE(stats.mBrutalDeferredOnStrikeKill);
        EXPECT_FLOAT_EQ(stats.getHealth().getCurrent(), 1.f);

        // Without mBrutalAdrenalineFinisherVictim, the finisher clamp does not fire (falls through
        // to deferred-kill / immediate death when ragdolls are off).
        stats.mBrutalAdrenalineFinisherVictim = false;
        stats.setHealth(MWMechanics::DynamicStat<float>(100.f, 100.f, 0.f));
        EXPECT_TRUE(stats.mBrutalDeferredOnStrikeKill);
    }
}
