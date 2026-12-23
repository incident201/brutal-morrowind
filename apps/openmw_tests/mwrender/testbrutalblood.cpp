#include "apps/openmw/mwrender/brutalblood.hpp"

#include <gtest/gtest.h>

#include <apps/openmw/mwrender/bloodrecords.hpp>
#include <apps/openmw/mwrender/npcblood.hpp>

namespace
{
    using MWRender::BrutalBlood;

    class BrutalBloodSaveTest : public ::testing::Test
    {
    protected:
        osg::ref_ptr<osg::Group> mRoot = new osg::Group;
        BrutalBlood mBlood{ nullptr, mRoot, nullptr, {} };

        void addMark(ESM::RefNum key, double hour, std::size_t vertices)
        {
            BrutalBlood::WeaponMark mark;
            mark.hour = hour;
            mark.model = "meshes/w/test.nif";
            mark.anchors = std::make_shared<BrutalBlood::WeaponAnchors>(vertices);
            mBlood.createItem(key).marks.push_back(std::move(mark));
        }
    };

    TEST_F(BrutalBloodSaveTest, keepsNewestWeaponMarksWithinTheLoadBudget)
    {
        for (unsigned i = 0; i < 21; ++i)
            addMark({ 1 + i % 3, 0 }, i, 3000);

        const auto saved = mBlood.save();
        ASSERT_LE(saved.size(), BrutalBlood::MaxSaveBytes);
        ASSERT_TRUE(mBlood.load(saved));
        for (unsigned item = 1; item <= 3; ++item)
        {
            const auto* blood = mBlood.item({ item, 0 });
            ASSERT_NE(blood, nullptr);
            EXPECT_EQ(blood->marks.size(), item == 1 ? 6 : 7);
            EXPECT_EQ(blood->marks.front().hour, item == 1 ? 3 : item - 1);
        }
        EXPECT_EQ(mBlood.save(), saved);
    }

    TEST_F(BrutalBloodSaveTest, recoversOversizedSavesFromThePreviousWriter)
    {
        for (unsigned i = 0; i < 11; ++i)
            addMark({ 1, 0 }, i, 3000);
        std::string legacy = MWRender::BloodRecords::unpack(mBlood.save(), false);
        mBlood.clear();
        for (unsigned i = 0; i < 10; ++i)
            addMark({ 2, 0 }, i + 11, 3000);
        const auto second = MWRender::BloodRecords::unpack(mBlood.save(), false);

        // BWB3 starts with a four-byte tag and a u32 item count. Both fixtures end in
        // three empty world sections (splat, shoe, and pool-source counts).
        constexpr std::size_t headerBytes = 8;
        constexpr std::size_t emptyWorldBytes = 12;
        legacy[4] = 21;
        legacy.erase(legacy.size() - emptyWorldBytes);
        legacy.append(second, headerBytes);
        ASSERT_GT(legacy.size(), BrutalBlood::MaxSaveBytes);
        ASSERT_TRUE(mBlood.load(legacy));
        EXPECT_TRUE(mBlood.isBloody({ 1, 0 }));
        EXPECT_TRUE(mBlood.isBloody({ 2, 0 }));
        const auto bounded = mBlood.save();
        EXPECT_LE(bounded.size(), BrutalBlood::MaxSaveBytes);
        EXPECT_TRUE(mBlood.load(bounded));
    }

    TEST_F(BrutalBloodSaveTest, checksumFailureOnlyRemovesOneMarkOnTheSameWeapon)
    {
        addMark({ 1, 0 }, 1, 3);
        addMark({ 1, 0 }, 2, 3);
        addMark({ 2, 0 }, 3, 3);
        auto damaged = mBlood.save();
        const auto offset = damaged.find("test.nif");
        ASSERT_NE(offset, damaged.npos);
        damaged[offset] ^= 1;
        ESM::SaveRecovery::Report report;
        ASSERT_TRUE(mBlood.load(damaged));
        ASSERT_EQ(report.mDiscarded, 1u);
        ASSERT_TRUE(mBlood.load(mBlood.save()));
        ASSERT_EQ(report.mDiscarded, 1u);
        ASSERT_TRUE(mBlood.isBloody({ 1, 0 }));
        EXPECT_EQ(mBlood.item({ 1, 0 })->marks.size(), 1u);
        EXPECT_EQ(mBlood.item({ 1, 0 })->marks.front().hour, 2.);
        EXPECT_TRUE(mBlood.isBloody({ 2, 0 }));
    }

    TEST_F(BrutalBloodSaveTest, repairsOneDamagedLengthWithoutLosingLaterMarks)
    {
        addMark({ 1, 0 }, 1, 3);
        addMark({ 2, 0 }, 2, 3);
        const auto clean = mBlood.save();
        for (const unsigned offset : { 8, 12 })
        {
            auto damaged = clean;
            damaged[offset] ^= 1;
            ASSERT_TRUE(mBlood.load(damaged));
            EXPECT_EQ(mBlood.save(), clean);
        }
    }

    TEST(ActorBloodRecovery, loadsLegacyAndPreservesNeighbourAfterOneDamagedDecal)
    {
        using namespace MWRender::BloodRecords;
        auto mark = [](std::string_view model) {
            std::string bytes(12, '\0'); // part, ordinal, style
            put(bytes, model.size());
            bytes += model;
            bytes.append(8, '\0'); // fingerprint
            put(bytes, 3);
            bytes.append(3 * 32, '\0'); // three anchors
            return bytes;
        };
        std::string legacy = "BMD1";
        put(legacy, 2);
        legacy += mark("first");
        legacy += mark("second");
        auto saved = MWRender::mergeNpcBloodDecalData(legacy, {});
        ASSERT_TRUE(saved.starts_with("BMD2"));
        ASSERT_NE(saved.find("first"), saved.npos);
        saved[saved.find("first")] ^= 1;
        const auto recovered = MWRender::mergeNpcBloodDecalData(saved, {});
        std::string expected = "BMD2";
        append(expected, Decal, mark("second"));
        EXPECT_EQ(recovered, expected);
        EXPECT_EQ(MWRender::mergeNpcBloodDecalData(recovered, {}), expected);
    }

    TEST_F(BrutalBloodSaveTest, remapsPlacedItemsAndKeepsGeneratedItems)
    {
        addMark({ 1, 4 }, 1, 3);
        addMark({ 1, 5 }, 2, 3);
        addMark({ 2, -1 }, 3, 3);
        const auto saved = mBlood.save();
        const std::map<int, int> mapping{ { 4, 5 } };
        ASSERT_TRUE(mBlood.load(saved, &mapping));
        EXPECT_FALSE(mBlood.isBloody({ 1, 4 }));
        const auto* moved = mBlood.item({ 1, 5 });
        ASSERT_NE(moved, nullptr);
        ASSERT_EQ(moved->marks.size(), 1);
        EXPECT_EQ(moved->marks.front().hour, 1);
        EXPECT_TRUE(mBlood.isBloody({ 2, -1 }));
    }
}
