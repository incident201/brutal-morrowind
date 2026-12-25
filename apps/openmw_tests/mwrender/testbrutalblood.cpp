#include "apps/openmw/mwrender/brutalblood.hpp"

#include <cstring>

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

    TEST_F(BrutalBloodSaveTest, invalidWeaponMarkOnlySkipsBadMarkAndPreservesNeighbours)
    {
        using namespace MWRender::BloodRecords;
        auto putF32 = [](std::string& out, float value) {
            std::uint32_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            put(out, bits);
        };
        auto putF64 = [](std::string& out, double value) {
            std::uint64_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            put(out, static_cast<std::uint32_t>(bits));
            put(out, static_cast<std::uint32_t>(bits >> 32));
        };
        auto putString = [](std::string& out, std::string_view text) {
            put(out, static_cast<std::uint32_t>(text.size()));
            out += text;
        };
        auto makeWeaponFrame = [&](std::uint32_t refIndex, std::uint32_t style, std::uint32_t ordinal,
                                   std::uint32_t vertexCount, std::uint32_t vertexIndex, double hour) {
            std::string payload;
            put(payload, refIndex);
            put(payload, 0u);
            putF64(payload, 0.0); // wash
            put(payload, 1u); // marks
            put(payload, style);
            putString(payload, "meshes/w/test.nif");
            put(payload, ordinal);
            put(payload, 0u); // fingerprint lo
            put(payload, 0u); // fingerprint hi
            putF64(payload, hour);
            put(payload, vertexCount);
            for (std::uint32_t i = 0; i < vertexCount; ++i)
            {
                put(payload, vertexIndex);
                put(payload, 0u);
                put(payload, 0u);
                putF32(payload, 1.f);
                putF32(payload, 0.f);
                putF32(payload, 0.f);
                putF32(payload, 0.5f);
                putF32(payload, 0.5f);
            }
            return payload;
        };
        auto makeValidWorldFrames = [&]() {
            std::string world;
            // One valid Spray splat
            {
                std::string splat;
                putString(splat, "sys::default");
                put(splat, 1u); // exterior
                putF32(splat, 10.f);
                putF32(splat, 20.f);
                putF32(splat, 30.f);
                putF32(splat, 0.f);
                putF32(splat, 0.f);
                putF32(splat, 1.f); // normal
                putF32(splat, 1.f);
                putF32(splat, 0.f);
                putF32(splat, 0.f); // tangent
                putF32(splat, 24.f); // width
                put(splat, BrutalBlood::Style_World);
                putF64(splat, 1.0); // hour
                putF64(splat, 0.0); // wash
                put(splat, static_cast<std::uint32_t>(BrutalBlood::Mark::Spray));
                putF32(splat, 24.f); // height
                putF32(splat, 0.8f); // opacity
                put(splat, 42u); // seed
                put(splat, 0u); // porous
                putF32(splat, 1.f); // elapsed since started
                append(world, Splat, splat);
            }
            // One valid Shoes entry
            {
                std::string shoes;
                put(shoes, 7u);
                put(shoes, 0u);
                for (int s = 0; s < 2; ++s)
                {
                    putF32(shoes, 0.5f);
                    putF32(shoes, 4.f);
                    putF64(shoes, 1.0);
                }
                append(world, Shoes, shoes);
            }
            // One valid Pool source entry
            {
                std::string pool;
                put(pool, 8u);
                put(pool, 0u);
                putString(pool, "Bip01 Spine1");
                putF32(pool, 0.f);
                putF32(pool, 0.f);
                putF32(pool, 0.f);
                putF32(pool, 48.f); // width
                putF32(pool, 5.f); // remaining
                put(pool, 0u); // BloodPoolOutlet::Impact
                append(world, Pool, pool);
            }
            return world;
        };

        // Establish clean expected state: world frames + valid marks on items {1,0} and {2,0}.
        std::string clean = "BWB4";
        clean += makeValidWorldFrames();
        append(clean, Weapon, makeWeaponFrame(1u, BrutalBlood::Style_Slash, 0u, 3u, 0u, 1.0));
        append(clean, Weapon, makeWeaponFrame(1u, BrutalBlood::Style_Small, 0u, 3u, 0u, 2.0));
        append(clean, Weapon, makeWeaponFrame(2u, BrutalBlood::Style_Slash, 0u, 3u, 0u, 3.0));
        ASSERT_TRUE(mBlood.load(clean));
        const std::string expectedRepaired = mBlood.save();

        // Inject four semantically invalid weapon marks (valid CRCs) alongside all intact data.
        std::string damaged = clean;
        append(damaged, Weapon, makeWeaponFrame(1u, BrutalBlood::Style_Count, 0u, 3u, 0u, 4.0)); // bad style
        append(damaged, Weapon, makeWeaponFrame(3u, BrutalBlood::Style_Slash, 4097u, 3u, 0u, 5.0)); // bad ordinal
        append(damaged, Weapon, makeWeaponFrame(4u, BrutalBlood::Style_Slash, 0u, 3u, 65536u, 6.0)); // bad vertex index
        append(damaged, Weapon, makeWeaponFrame(5u, BrutalBlood::Style_Slash, 0u, 4u, 0u, 7.0)); // size % 3 != 0

        ESM::SaveRecovery::Report report;
        ASSERT_TRUE(mBlood.load(damaged));
        EXPECT_EQ(report.mDiscarded, 4u);

        ASSERT_TRUE(mBlood.isBloody({ 1, 0 }));
        EXPECT_EQ(mBlood.item({ 1, 0 })->marks.size(), 2u);
        EXPECT_EQ(mBlood.item({ 1, 0 })->marks[0].hour, 1.0);
        EXPECT_EQ(mBlood.item({ 1, 0 })->marks[1].hour, 2.0);
        ASSERT_TRUE(mBlood.isBloody({ 2, 0 }));
        EXPECT_EQ(mBlood.item({ 2, 0 })->marks.size(), 1u);
        EXPECT_FALSE(mBlood.isBloody({ 3, 0 }));
        EXPECT_FALSE(mBlood.isBloody({ 4, 0 }));
        EXPECT_FALSE(mBlood.isBloody({ 5, 0 }));

        // Second save + reload must match the clean state (preserving splat/shoes/pool) with no further discard.
        const std::string repaired = mBlood.save();
        EXPECT_EQ(repaired, expectedRepaired);
        ASSERT_TRUE(mBlood.load(repaired));
        EXPECT_EQ(report.mDiscarded, 4u);
    }

    TEST(ActorBloodRecovery, invalidActorDecalFieldsOnlySkipBadDecalAndPreserveNeighbours)
    {
        using namespace MWRender::BloodRecords;
        auto makeDecal = [](std::uint32_t part, std::uint32_t ordinal, std::uint32_t style, std::string_view model,
                             std::uint32_t vertices, std::uint32_t firstIndex) {
            std::string bytes;
            put(bytes, part);
            put(bytes, ordinal);
            put(bytes, style);
            put(bytes, static_cast<std::uint32_t>(model.size()));
            bytes += model;
            bytes.append(8, '\0'); // fingerprint
            put(bytes, vertices);
            for (std::uint32_t i = 0; i < vertices; ++i)
            {
                put(bytes, firstIndex);
                bytes.append(28, '\0');
            }
            return bytes;
        };

        const std::string first = makeDecal(0u, 0u, 0u, "first", 3u, 0u);
        const std::string second = makeDecal(0u, 0u, 1u, "second", 3u, 0u);
        std::string saved = "BMD2";
        append(saved, Decal, first);
        append(saved, Decal, makeDecal(0u, 0u, 4u, "bad_style", 3u, 0u));
        append(saved, Decal, makeDecal(0u, 4097u, 0u, "bad_ordinal", 3u, 0u));
        append(saved, Decal, makeDecal(0u, 0u, 0u, "bad_index", 3u, 65536u));
        append(saved, Decal, second);

        std::string expected = "BMD2";
        append(expected, Decal, first);
        append(expected, Decal, second);

        ESM::SaveRecovery::Report report;
        const std::string recovered = MWRender::mergeNpcBloodDecalData(saved, {});
        EXPECT_EQ(report.mDiscarded, 3u);
        EXPECT_EQ(recovered, expected);

        // Second merge/load after recovery reports no further errors.
        EXPECT_EQ(MWRender::mergeNpcBloodDecalData(recovered, {}), expected);
        EXPECT_EQ(report.mDiscarded, 3u);
    }
}
