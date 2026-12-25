#include <gtest/gtest.h>

#include <apps/openmw/mwrender/bloodrecords.hpp>
#include <apps/openmw/mwstate/character.hpp>
#include <apps/openmw/mwstate/quicksavemanager.hpp>
#include <components/esm3/animationstate.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/formatversion.hpp>
#include <components/esm3/savedgame.hpp>
#include <components/esm3/saverecovery.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace
{
    namespace Recovery = ESM::SaveRecovery;

    // Real ESM record/subrecord headers. Payloads for unrelated record types
    // are intentionally opaque to the integrity layer.
    std::string fixture(ESM::FormatVersion version = ESM::CurrentSaveGameFormatVersion)
    {
        ESM::ESMWriter writer;
        std::ostringstream stream;
        writer.setFormatVersion(version);
        writer.setRecordCount(999);
        writer.save(stream);
        const auto record = [&](ESM::NAME type, const auto& body) {
            writer.startRecord(type);
            body();
            writer.endRecord(type);
        };
        record("SAVE", [&] { writer.writeHNString("PLNA", "Player"); });
        record("LUAM", [&] {
            writer.writeHNString("LUAP", "scripts/brutal_morrowind/combat_effects.lua");
            writer.writeHNString("LUAP", "scripts/quest.lua");
        });
        record("CSTA", [&] {
            writer.writeHNString("OBJE", "dead owner");
            writer.writeHNT("LUAS", 0);
            std::string visual("\0\3(cutState\1", 12);
            const std::string pose = "CUT1" + std::string(40, 'x');
            const std::uint32_t length = pose.size();
            visual.append(reinterpret_cast<const char*>(&length), 4);
            visual += pose;
            visual += "+bloodDecals\1";
            visual.append(reinterpret_cast<const char*>(&length), 4);
            visual += "BMD2" + std::string(40, 'y');
            visual += char(4);
            writer.writeHNString("LUAD", visual);
            writer.writeHNT("LUAS", 1);
            writer.writeHNString("LUAD", "quest progress");
            writer.writeHNString("OBJE", "next actor");
        });
        record("BFRG", [&] { writer.writeHNString("BODY", "bad pose"); });
        record("PROJ", [&] { writer.writeHNString("VEL_", "flight"); });
        record("PLAY", [&] {
            writer.writeHNString("NAME", "shield");
            for (std::string_view arrow : { "first arrow", "second arrow" })
            {
                writer.writeHNString("ESPI", arrow);
                writer.writeHNT("ESPM", 123);
            }
            writer.writeHNString("EQIP", "inventory");
        });
        record("GLOB", [&] { writer.writeHNString("NAME", "CharGenState"); });
        record("GLOB", [&] { writer.writeHNString("NAME", "GameHour"); });
        record("WTHR", [&] { writer.writeHNT("TIME", 7); });
        record("KEYS", [&] { writer.writeHNT("TYPE", 0); });
        writer.close();
        return stream.str();
    }

    std::string complete()
    {
        auto bytes = fixture();
        Recovery::seal(bytes);
        return bytes;
    }

    void flip(std::string& bytes, std::string_view marker)
    {
        const auto at = bytes.find(marker);
        ASSERT_NE(at, bytes.npos) << marker;
        bytes[at] ^= 1;
    }

    TEST(SaveRecovery, acceptsOldEstimateAndRequiresNewCompletionRecord)
    {
        auto legacy = fixture(38);
        const auto original = legacy;
        EXPECT_NO_THROW(Recovery::prepare(legacy));
        EXPECT_EQ(legacy, original);
        auto indexed = fixture();
        EXPECT_THROW(Recovery::prepare(indexed), std::runtime_error);
        auto bytes = complete();
        Recovery::Report report;
        Recovery::prepare(bytes);
        EXPECT_EQ(report.mDiscarded, 0u);
        EXPECT_EQ(bytes.find("BEND"), bytes.npos);
        EXPECT_NE(bytes.find("GameHour"), bytes.npos);
        EXPECT_EQ(Recovery::format(bytes), ESM::CurrentSaveGameFormatVersion);
    }

    TEST(SaveRecovery, rejectsTruncationAtRecordBoundariesAndWithinRecords)
    {
        for (const auto& data : { fixture(41), complete() })
        {
            for (auto tag : { "GLOB", "WTHR", "KEYS" })
            {
                auto cut = data.substr(0, data.find(tag));
                EXPECT_THROW(Recovery::prepare(cut), std::runtime_error);
            }
            auto cut = data.substr(0, data.size() - 1);
            EXPECT_THROW(Recovery::prepare(cut), std::runtime_error);
        }
        auto bytes = complete();
        bytes.resize(bytes.find("BEND"));
        EXPECT_THROW(Recovery::prepare(bytes), std::runtime_error);
    }

    TEST(SaveRecovery, neverDiscardsInventoryGlobalOrForeignScript)
    {
        for (auto marker : { "inventory", "CharGenState", "quest progress", "next actor", "BSUM" })
        {
            auto bytes = complete();
            flip(bytes, marker);
            EXPECT_THROW(Recovery::prepare(bytes), std::runtime_error) << marker;
        }
        auto bytes = complete();
        const auto first = bytes.find("GLOB");
        bytes.erase(first, bytes.find("GLOB", first + 4) - first);
        EXPECT_THROW(Recovery::prepare(bytes), std::runtime_error);
    }

    TEST(SaveRecovery, repairsAcrossRecordsAndCleanResaveDoesNotRepeatDamage)
    {
        auto bytes = complete();
        for (auto marker : { "bad pose", "flight", "first arrow", "CUT1" })
            flip(bytes, marker);
        Recovery::Report report;
        Recovery::prepare(bytes);
        EXPECT_EQ(report.mDiscarded, 4u);
        for (auto absent : { "BFRG", "PROJ", "xxxxxxxx" })
            EXPECT_EQ(bytes.find(absent), bytes.npos) << absent;
        EXPECT_EQ(bytes.find("ESPI"), bytes.rfind("ESPI"));
        for (auto preserved : { "dead owner", "BMD2", "quest progress", "second arrow", "inventory", "CharGenState" })
            EXPECT_NE(bytes.find(preserved), bytes.npos) << preserved;
        Recovery::seal(bytes);
        Recovery::prepare(bytes);
        EXPECT_EQ(report.mDiscarded, 4u);
    }

    TEST(SaveRecovery, damagedFragmentRecordLengthCannotConsumeNextRecords)
    {
        auto bytes = complete();
        bytes[bytes.find("BFRG") + 7] = char(0xff);
        Recovery::prepare(bytes);
        EXPECT_EQ(bytes.find("BFRG"), bytes.npos);
        EXPECT_NE(bytes.find("flight"), bytes.npos);
        EXPECT_NE(bytes.find("inventory"), bytes.npos);
        EXPECT_NO_THROW(Recovery::seal(bytes));
    }

    TEST(SaveRecovery, damagedOptionalSubrecordSizeCannotConsumeTheInventory)
    {
        auto bytes = complete();
        bytes[bytes.find("ESPI") + 7] = char(0xff);
        Recovery::prepare(bytes);
        EXPECT_NE(bytes.find("second arrow"), bytes.npos);
        EXPECT_NE(bytes.find("inventory"), bytes.npos);
        EXPECT_NO_THROW(Recovery::seal(bytes));
    }

    TEST(SaveRecovery, scriptEnvelopeMustBeIntactBeforeDecodingBlood)
    {
        auto bytes = complete();
        flip(bytes, "cutState");
        Recovery::prepare(bytes);
        EXPECT_EQ(bytes.find("BMD2"), bytes.npos);
        EXPECT_NE(bytes.find("quest progress"), bytes.npos);
    }

    TEST(SaveRecovery, legacyArrowWithWrongSizeStopsAtTheNextValidArrow)
    {
        auto stream = std::make_unique<std::stringstream>();
        ESM::ESMWriter writer;
        writer.setFormatVersion(42);
        writer.save(*stream);
        writer.startRecord("PLAY");
        writer.writeHNRefId("ESPI", ESM::RefId::stringRefId("bad"));
        writer.writeHNT("ESPM", 7);
        writer.writeHNRefId("ESPI", ESM::RefId::stringRefId("arrow"));
        writer.writeHNT("ESPM", std::array<float, 16>{});
        writer.writeHNT("EQIP", 42);
        writer.endRecord("PLAY");
        writer.close();
        ESM::ESMReader reader;
        reader.open(std::move(stream), "inventory");
        reader.getRecName();
        reader.getRecHeader();
        ESM::AnimationState state;
        Recovery::Report report;
        state.load(reader);
        ASSERT_EQ(state.mEquippedShieldProjectiles.size(), 1u);
        EXPECT_EQ(state.mEquippedShieldProjectiles[0].mItem, ESM::RefId::stringRefId("arrow"));
        EXPECT_EQ(report.mDiscarded, 1u);
        int slot = 0;
        reader.getHNT(slot, "EQIP");
        EXPECT_EQ(slot, 42);
    }

    TEST(SaveRecovery, protectedSavesNeverEnterAutosaveRotation)
    {
        std::string name = "auto";
        MWState::QuickSaveManager rotation(name, 1);
        MWState::Slot original, clean;
        original.mProfile.mDescription = clean.mProfile.mDescription = name;
        original.mProtected = true;
        rotation.visitSave(&original);
        EXPECT_EQ(rotation.getNextQuickSaveSlot(), nullptr);
        rotation.visitSave(&clean);
        EXPECT_EQ(rotation.getNextQuickSaveSlot(), &clean);
    }

    TEST(SaveRecovery, checkingThePreviousSlotDoesNotPolluteTheNewSaveReport)
    {
        Recovery::Report current;
        {
            Recovery::Report old;
            Recovery::discard("old snapshot");
            EXPECT_EQ(old.mDiscarded, 1u);
        }
        Recovery::scriptError("onSave");
        EXPECT_EQ(current.mScriptErrors, 1u);
        EXPECT_EQ(current.mDiscarded, 0u);
    }

    TEST(SaveRecovery, visualScriptWithNestedWallPinTableRecoversOnlyRagdollPose)
    {
        const auto appendU32 = [](std::string& out, std::uint32_t value) {
            out.append(reinterpret_cast<const char*>(&value), sizeof(value));
        };
        std::string visual("\0\3", 2);
        // Nested wallPin table serialized BEFORE ragdollPose.
        visual.push_back(static_cast<char>(0x20u | 7u));
        visual += "wallPin";
        visual.push_back(char(0x03)); // TABLE_START
        visual.push_back(static_cast<char>(0x20u | 4u));
        visual += "data";
        visual.push_back(char(0x01)); // LONG_STRING
        const std::string pinData = "WPN1" + std::string(36, 'w');
        appendU32(visual, static_cast<std::uint32_t>(pinData.size()));
        visual += pinData;
        visual.push_back(static_cast<char>(0x20u | 6u));
        visual += "weapon";
        visual.push_back(static_cast<char>(0x80u | (8u << 3u) | 5u)); // compact RefNum userdata
        visual += "RefNum";
        visual.append(8, '\x07');
        visual.push_back(char(0x04)); // TABLE_END

        visual.push_back(static_cast<char>(0x20u | 11u));
        visual += "ragdollPose";
        visual.push_back(char(0x01)); // LONG_STRING
        const std::string pose = "RGB3" + std::string(40, 'r');
        appendU32(visual, static_cast<std::uint32_t>(pose.size()));
        visual += pose;
        visual.push_back(char(0x04)); // TABLE_END

        ESM::ESMWriter writer;
        std::ostringstream stream;
        writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
        writer.setRecordCount(1);
        writer.save(stream);
        const auto record = [&](ESM::NAME type, const auto& body) {
            writer.startRecord(type);
            body();
            writer.endRecord(type);
        };
        record("SAVE", [&] { writer.writeHNString("PLNA", "Player"); });
        record("LUAM", [&] {
            writer.writeHNString("LUAP", "scripts/brutal_morrowind/ragdoll_local.lua");
            writer.writeHNString("LUAP", "scripts/quest.lua");
        });
        record("CSTA", [&] {
            writer.writeHNString("OBJE", "dead owner");
            writer.writeHNT("LUAS", 0);
            writer.writeHNString("LUAD", visual);
            writer.writeHNT("LUAS", 1);
            writer.writeHNString("LUAD", "quest progress");
        });
        record("PLAY", [&] { writer.writeHNString("NAME", "player"); });
        record("GLOB", [&] { writer.writeHNString("NAME", "CharGenState"); });
        record("WTHR", [&] { writer.writeHNT("TIME", 7); });
        record("KEYS", [&] { writer.writeHNT("TYPE", 0); });
        writer.close();

        std::string bytes = stream.str();
        Recovery::seal(bytes);

        flip(bytes, "RGB3");
        Recovery::Report report;
        Recovery::prepare(bytes);
        EXPECT_EQ(report.mDiscarded, 1u);
        EXPECT_EQ(bytes.find("rrrrrrrr"), bytes.npos);
        EXPECT_NE(bytes.find("wallPin"), bytes.npos);
        EXPECT_NE(bytes.find("WPN1"), bytes.npos);
        EXPECT_NE(bytes.find("quest progress"), bytes.npos);

        Recovery::seal(bytes);
        Recovery::Report second;
        Recovery::prepare(bytes);
        EXPECT_EQ(second.mDiscarded, 0u);
        EXPECT_NE(bytes.find("WPN1"), bytes.npos);
    }

    TEST(SaveRecovery, deletingLastSaveRemovesEmptyRecoveryDirectories)
    {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto root = std::filesystem::temp_directory_path() / ("openmw_sv104_" + std::to_string(stamp));
        struct TempCleanup
        {
            std::filesystem::path dir;
            ~TempCleanup()
            {
                std::error_code ec;
                std::filesystem::remove_all(dir, ec);
            }
        } guard{ root };

        const auto writeSave = [](const std::filesystem::path& path) {
            std::filesystem::create_directories(path.parent_path());
            std::ofstream out(path, std::ios::binary);
            ESM::ESMWriter writer;
            writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
            writer.setRecordCount(1);
            writer.save(out);
            writer.startRecord(ESM::REC_SAVE);
            ESM::SavedGame profile{};
            profile.mContentFiles = { "Morrowind.esm" };
            profile.mPlayerName = "Test";
            profile.mPlayerLevel = 1;
            profile.mDescription = "Save 1";
            profile.save(writer);
            writer.endRecord(ESM::REC_SAVE);
            writer.close();
        };

        // Case 1: Deleting the final save removes empty .recovery/protected, .recovery, and the character folder.
        {
            const auto charDir = root / "char_empty";
            const auto savePath = charDir / "save1.omwsave";
            writeSave(savePath);
            writeSave(Recovery::backupPath(savePath));
            std::filesystem::create_directories(Recovery::protectionPath(savePath).parent_path());
            std::ofstream(Recovery::protectionPath(savePath), std::ios::binary) << "1";

            MWState::Character character(charDir, "Morrowind.esm");
            ASSERT_NE(character.begin(), character.end());
            character.deleteSlot(&*character.begin());
            EXPECT_FALSE(std::filesystem::exists(charDir / ".recovery" / "protected"));
            EXPECT_FALSE(std::filesystem::exists(charDir / ".recovery"));
            character.cleanup();
            EXPECT_FALSE(std::filesystem::exists(charDir));
        }

        // Case 2: Non-empty .recovery (e.g. another file inside) must NOT be deleted.
        {
            const auto charDir = root / "char_nonempty";
            const auto savePath = charDir / "save1.omwsave";
            const auto otherBackup = charDir / ".recovery" / "other.omwsave.tmp.1.1";
            writeSave(savePath);
            writeSave(Recovery::backupPath(savePath));
            std::filesystem::create_directories(Recovery::protectionPath(savePath).parent_path());
            std::ofstream(Recovery::protectionPath(savePath), std::ios::binary) << "1";
            std::ofstream(otherBackup, std::ios::binary) << "keep";

            MWState::Character character(charDir, "Morrowind.esm");
            ASSERT_NE(character.begin(), character.end());
            character.deleteSlot(&*character.begin());
            character.cleanup();
            EXPECT_FALSE(std::filesystem::exists(charDir / ".recovery" / "protected"));
            EXPECT_TRUE(std::filesystem::exists(otherBackup));
            EXPECT_TRUE(std::filesystem::exists(charDir));
        }
    }

    TEST(SaveRecovery, bloodRecordsUnpackRejectsShortInput)
    {
        Recovery::Report report;
        const std::string emptyWorld = MWRender::BloodRecords::unpack("", false);
        const std::string shortWorld = MWRender::BloodRecords::unpack("BW", false);
        const std::string shortActor = MWRender::BloodRecords::unpack("BMD", true);
        EXPECT_EQ(report.mDiscarded, 3u);
        EXPECT_TRUE(emptyWorld.starts_with("BWB3"));
        EXPECT_EQ(emptyWorld.size(), 4u + 4u * 4u);
        EXPECT_EQ(shortWorld, emptyWorld);
        EXPECT_TRUE(shortActor.starts_with("BMD1"));
        EXPECT_EQ(shortActor.size(), 4u + 4u);
    }
}
