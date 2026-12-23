#include <gtest/gtest.h>

#include <apps/openmw/mwstate/quicksavemanager.hpp>
#include <components/esm3/animationstate.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/formatversion.hpp>
#include <components/esm3/saverecovery.hpp>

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
}
