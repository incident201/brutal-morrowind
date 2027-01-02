#include "apps/openmw/mwrender/brutalblood.hpp"

#include <bit>
#include <cmath>
#include <cstring>
#include <limits>

#include <gtest/gtest.h>
#include <osgUtil/CullVisitor>

#include <apps/openmw/mwrender/bloodrecords.hpp>
#include <apps/openmw/mwrender/npcblood.hpp>
#include <apps/openmw/mwworld/ptr.hpp>
#include <components/sceneutil/surfacedecals.hpp>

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
            std::vector<SceneUtil::SurfaceDecals::Anchor> anchors(vertices);
            for (auto& anchor : anchors)
                anchor.weights = osg::Vec3f(1.f, 0.f, 0.f);
            mark.anchors = std::make_shared<const BrutalBlood::WeaponAnchors>(std::move(anchors));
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

    TEST_F(BrutalBloodSaveTest, partialRinseDoesNotWashFreshHitsOnTheSameBlade)
    {
        const ESM::RefNum key{ 1, 0 };
        addMark(key, 1., 3);
        mBlood.addWear(*mBlood.item(key), 12.);
        addMark(key, 2., 3);
        const auto saved = mBlood.save();
        ASSERT_TRUE(mBlood.load(saved));
        ASSERT_EQ(mBlood.save(), saved);
        auto* blade = mBlood.item(key);
        ASSERT_NE(blade, nullptr);
        ASSERT_EQ(blade->marks.size(), 2u);
        EXPECT_EQ(BrutalBlood::markFade(1., blade->marks.front().wash), .5f);
        EXPECT_EQ(BrutalBlood::markFade(0., blade->marks.back().wash), 0.f);
        mBlood.addWear(*blade, 12.);
        ASSERT_EQ(blade->marks.size(), 1u);
        EXPECT_EQ(blade->marks.front().hour, 2.);
        EXPECT_EQ(blade->marks.front().wash, 12.);
        mBlood.addWear(*blade, 12.);
        EXPECT_FALSE(mBlood.isBloody(key));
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
        auto putF32 = [](std::string& out, float value) {
            std::uint32_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            put(out, bits);
        };
        auto mark = [&](std::string_view model) {
            std::string bytes(12, '\0'); // part, ordinal, style
            put(bytes, model.size());
            bytes += model;
            bytes.append(8, '\0'); // fingerprint
            put(bytes, 3);
            for (int i = 0; i < 3; ++i)
            {
                put(bytes, 0u);
                put(bytes, 1u);
                put(bytes, 2u);
                putF32(bytes, 1.f);
                putF32(bytes, 0.f);
                putF32(bytes, 0.f);
                putF32(bytes, 0.5f);
                putF32(bytes, 0.5f);
            }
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
        {
            std::string nanWashFrame = makeWeaponFrame(6u, BrutalBlood::Style_Slash, 0u, 3u, 0u, 8.0);
            const double nanVal = std::numeric_limits<double>::quiet_NaN();
            std::memcpy(nanWashFrame.data() + 8, &nanVal, sizeof(nanVal));
            append(damaged, Weapon, nanWashFrame); // NaN wash
        }

        ESM::SaveRecovery::Report report;
        ASSERT_TRUE(mBlood.load(damaged));
        EXPECT_EQ(report.mDiscarded, 5u);

        ASSERT_TRUE(mBlood.isBloody({ 1, 0 }));
        EXPECT_EQ(mBlood.item({ 1, 0 })->marks.size(), 2u);
        EXPECT_EQ(mBlood.item({ 1, 0 })->marks[0].hour, 1.0);
        EXPECT_EQ(mBlood.item({ 1, 0 })->marks[1].hour, 2.0);
        ASSERT_TRUE(mBlood.isBloody({ 2, 0 }));
        EXPECT_EQ(mBlood.item({ 2, 0 })->marks.size(), 1u);
        EXPECT_FALSE(mBlood.isBloody({ 3, 0 }));
        EXPECT_FALSE(mBlood.isBloody({ 4, 0 }));
        EXPECT_FALSE(mBlood.isBloody({ 5, 0 }));
        EXPECT_FALSE(mBlood.isBloody({ 6, 0 }));

        // Second save + reload must match the clean state (preserving splat/shoes/pool) with no further discard.
        const std::string repaired = mBlood.save();
        EXPECT_EQ(repaired, expectedRepaired);
        ASSERT_TRUE(mBlood.load(repaired));
        EXPECT_EQ(report.mDiscarded, 5u);

        // Legacy BWB3 save with NaN weapon wash is rejected safely by Reader::f64 nonfinite check.
        std::string legacy = "BWB3";
        put(legacy, 1u); // itemCount
        put(legacy, 9u); // refIndex
        put(legacy, 0u); // contentFile
        putF64(legacy, std::numeric_limits<double>::quiet_NaN()); // NaN wash
        put(legacy, 1u); // marks
        put(legacy, BrutalBlood::Style_Slash);
        putString(legacy, "meshes/w/test.nif");
        put(legacy, 0u); // ordinal
        put(legacy, 0u); // fingerprint lo
        put(legacy, 0u); // fingerprint hi
        putF64(legacy, 2.0); // hour
        put(legacy, 3u); // vertexCount
        for (std::uint32_t i = 0; i < 3u; ++i)
        {
            put(legacy, 0u);
            put(legacy, 0u);
            put(legacy, 0u);
            putF32(legacy, 1.f);
            putF32(legacy, 0.f);
            putF32(legacy, 0.f);
            putF32(legacy, 0.5f);
            putF32(legacy, 0.5f);
        }
        put(legacy, 0u); // splats
        put(legacy, 0u); // shoes
        put(legacy, 0u); // pools
        EXPECT_FALSE(mBlood.load(legacy));
    }

    TEST(ActorBloodRecovery, invalidActorDecalFieldsOnlySkipBadDecalAndPreserveNeighbours)
    {
        using namespace MWRender::BloodRecords;
        auto putF32 = [](std::string& out, float value) {
            std::uint32_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            put(out, bits);
        };
        auto makeDecal = [&](std::uint32_t part, std::uint32_t ordinal, std::uint32_t style, std::string_view model,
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
                put(bytes, 0u);
                put(bytes, 0u);
                putF32(bytes, 1.f);
                putF32(bytes, 0.f);
                putF32(bytes, 0.f);
                putF32(bytes, 0.5f);
                putF32(bytes, 0.5f);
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

    TEST(SurfaceDecals, continuousColorLeavesRigidGeometryAndPreviousDrawsIntact)
    {
        struct Capture final : osgUtil::CullVisitor
        {
            std::vector<osg::Geometry*> draws;
            using osgUtil::CullVisitor::apply;
            void apply(osg::Geometry& geometry) override { draws.push_back(&geometry); }
        };
        osg::ref_ptr<Capture> visitor = new Capture;
        osg::ref_ptr<osg::Geometry> blade = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        vertices->push_back({ 0, 0, 0 });
        vertices->push_back({ 1, 0, 0 });
        vertices->push_back({ 0, 1, 0 });
        blade->setVertexArray(vertices);
        osg::ref_ptr<SceneUtil::SurfaceDecals> decals = new SceneUtil::SurfaceDecals;
        osg::ref_ptr<osg::StateSet> material = new osg::StateSet;
        const std::vector<SceneUtil::SurfaceDecals::Anchor> triangle{
            { { 0, 1, 2 }, { 1, 0, 0 }, {} },
            { { 0, 1, 2 }, { 0, 1, 0 }, {} },
            { { 0, 1, 2 }, { 0, 0, 1 }, {} },
        };
        auto color = std::make_shared<osg::Vec4f>();
        ASSERT_NE(decals->addPatch(triangle, material, ~0u, color), 0u);
        ASSERT_NE(decals->addPatch(triangle, material, ~0u), 0u);
        const auto read = [](const osg::Geometry* draw) {
            return static_cast<const osg::Vec4Array*>(draw->getColorArray())->front();
        };
        for (unsigned frame = 0; frame < 100; ++frame)
        {
            color->set(frame / 100.f, frame / 200.f, 1.f, 1.f);
            visitor->setTraversalNumber(frame);
            decals->cull(*blade, *visitor);
            ASSERT_EQ(visitor->draws.size(), 2 * (frame + 1));
            EXPECT_EQ(visitor->draws.back()->getStateSet(), material.get());
            EXPECT_EQ(read(visitor->draws.back()), osg::Vec4f(1, 1, 1, 1));
            for (unsigned i = 0; i <= std::min(frame, 2u); ++i)
            {
                const auto* draw = visitor->draws[2 * (frame - i)];
                EXPECT_EQ(draw->getStateSet(), material.get());
                EXPECT_EQ(read(draw), osg::Vec4f((frame - i) / 100.f, (frame - i) / 200.f, 1.f, 1.f));
            }
        }
        EXPECT_EQ(decals->evaluationCount(), 6u);
    }

    TEST(SurfaceDecalsValidation, validatesAnchorInvariantsWithoutAllocations)
    {
        using Anchor = SceneUtil::SurfaceDecals::Anchor;
        auto makeTri = [](std::array<unsigned, 3> idx, osg::Vec3f w0, osg::Vec3f w1, osg::Vec3f w2,
                           osg::Vec2f uv = { 0.5f, 0.5f }) {
            return std::vector<Anchor>{
                Anchor{ idx, w0, uv },
                Anchor{ idx, w1, uv },
                Anchor{ idx, w2, uv },
            };
        };

        // Valid triangle (including tiny boundary tolerances matching addPatch).
        EXPECT_TRUE(SceneUtil::SurfaceDecals::validateAnchors(
            makeTri({ 0, 1, 2 }, { 1.f, 0.f, 0.f }, { 0.f, 1.f, 0.f }, { 0.f, 0.f, 1.f })));
        EXPECT_TRUE(SceneUtil::SurfaceDecals::validateAnchors(
            makeTri({ 3, 4, 5 }, { -5e-5f, 0.5f, 0.50005f }, { 0.333f, 0.333f, 0.334f }, { 0.5f, 0.5f, 0.f })));

        // Empty, non-multiple of 3, and exceeding maxVerticesPerPatch.
        EXPECT_FALSE(SceneUtil::SurfaceDecals::validateAnchors({}));
        auto twoVerts = makeTri({ 0, 1, 2 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 });
        twoVerts.pop_back();
        EXPECT_FALSE(SceneUtil::SurfaceDecals::validateAnchors(twoVerts));
        EXPECT_FALSE(SceneUtil::SurfaceDecals::validateAnchors(
            makeTri({ 0, 1, 2 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 }), 2));

        // Negative weight below -1e-4f.
        EXPECT_FALSE(SceneUtil::SurfaceDecals::validateAnchors(
            makeTri({ 0, 1, 2 }, { -0.01f, 0.51f, 0.50f }, { 0, 1, 0 }, { 0, 0, 1 })));

        // Non-unit sum (zero sum and > 1 + 1e-3f).
        EXPECT_FALSE(SceneUtil::SurfaceDecals::validateAnchors(
            makeTri({ 0, 1, 2 }, { 0, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 })));
        EXPECT_FALSE(SceneUtil::SurfaceDecals::validateAnchors(
            makeTri({ 0, 1, 2 }, { 0.5f, 0.5f, 0.5f }, { 0, 1, 0 }, { 0, 0, 1 })));

        // Non-finite weights or UVs.
        const float nan = std::numeric_limits<float>::quiet_NaN();
        EXPECT_FALSE(SceneUtil::SurfaceDecals::validateAnchors(
            makeTri({ 0, 1, 2 }, { nan, 0.5f, 0.5f }, { 0, 1, 0 }, { 0, 0, 1 })));
        EXPECT_FALSE(SceneUtil::SurfaceDecals::validateAnchors(
            makeTri({ 0, 1, 2 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 }, { nan, 0.f })));

        // Mismatched source triangle indices within the same clipped triangle.
        auto mismatched = makeTri({ 0, 1, 2 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 });
        mismatched[2].indices = { 0, 1, 3 };
        EXPECT_FALSE(SceneUtil::SurfaceDecals::validateAnchors(mismatched));
    }

    TEST(ActorBloodRecovery, corruptBarycentricDecalIsDiscardedWhilePreservingValidNeighbour)
    {
        using namespace MWRender::BloodRecords;
        auto putF32 = [](std::string& out, float value) {
            std::uint32_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            put(out, bits);
        };
        auto makeDecal = [&](std::string_view model, osg::Vec3f weights, bool mismatchIndices = false) {
            std::string bytes;
            put(bytes, 0u); // part
            put(bytes, 0u); // ordinal
            put(bytes, 0u); // style
            put(bytes, static_cast<std::uint32_t>(model.size()));
            bytes += model;
            bytes.append(8, '\0'); // fingerprint
            put(bytes, 3u); // vertices
            for (std::uint32_t i = 0; i < 3u; ++i)
            {
                put(bytes, 0u);
                put(bytes, 1u);
                put(bytes, mismatchIndices && i == 2u ? 9u : 2u);
                putF32(bytes, weights.x());
                putF32(bytes, weights.y());
                putF32(bytes, weights.z());
                putF32(bytes, 0.5f);
                putF32(bytes, 0.5f);
            }
            return bytes;
        };

        const std::string validBefore = makeDecal("before", { 0.5f, 0.3f, 0.2f });
        const std::string validAfter = makeDecal("after", { 0.25f, 0.25f, 0.5f });
        const float nan = std::numeric_limits<float>::quiet_NaN();

        std::string saved = "BMD2";
        append(saved, Decal, validBefore);
        append(saved, Decal, makeDecal("zero_weights", { 0.f, 0.f, 0.f }));
        append(saved, Decal, makeDecal("neg_weight", { -0.2f, 0.6f, 0.6f }));
        append(saved, Decal, makeDecal("sum_mismatch", { 0.6f, 0.6f, 0.6f }));
        append(saved, Decal, makeDecal("nan_weight", { nan, 0.5f, 0.5f }));
        append(saved, Decal, makeDecal("tri_mismatch", { 0.5f, 0.3f, 0.2f }, true));
        append(saved, Decal, validAfter);

        std::string expected = "BMD2";
        append(expected, Decal, validBefore);
        append(expected, Decal, validAfter);

        ESM::SaveRecovery::Report report;
        const std::string recovered = MWRender::mergeNpcBloodDecalData(saved, {});
        EXPECT_EQ(report.mDiscarded, 5u);
        EXPECT_EQ(recovered, expected);

        // Second save/reload after recovery reports zero additional errors.
        EXPECT_EQ(MWRender::mergeNpcBloodDecalData(recovered, {}), expected);
        EXPECT_EQ(report.mDiscarded, 5u);

        // Legacy BMD1 with 1 corrupt entry followed by a valid neighbour.
        std::string legacy = "BMD1";
        put(legacy, 2u);
        legacy += makeDecal("bad_legacy", { -0.5f, 0.75f, 0.75f });
        legacy += validAfter;
        const std::string recoveredLegacy = MWRender::mergeNpcBloodDecalData(legacy, {});
        EXPECT_EQ(report.mDiscarded, 6u);
        std::string expectedLegacy = "BMD2";
        append(expectedLegacy, Decal, validAfter);
        EXPECT_EQ(recoveredLegacy, expectedLegacy);
    }

    TEST_F(BrutalBloodSaveTest, rejectsCorruptBarycentricWeaponMarksAndPreservesNeighbours)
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
        auto makeWeaponFrame = [&](std::uint32_t refIndex, double hour, osg::Vec3f weights,
                                   bool mismatchIndices = false) {
            std::string payload;
            put(payload, refIndex);
            put(payload, 0u);
            putF64(payload, 0.0); // wash
            put(payload, 1u); // marks
            put(payload, BrutalBlood::Style_Slash);
            putString(payload, "meshes/w/test.nif");
            put(payload, 0u); // ordinal
            put(payload, 0u); // fingerprint lo
            put(payload, 0u); // fingerprint hi
            putF64(payload, hour);
            put(payload, 3u); // vertices
            for (std::uint32_t i = 0; i < 3u; ++i)
            {
                put(payload, 0u);
                put(payload, 1u);
                put(payload, mismatchIndices && i == 2u ? 7u : 2u);
                putF32(payload, weights.x());
                putF32(payload, weights.y());
                putF32(payload, weights.z());
                putF32(payload, 0.5f);
                putF32(payload, 0.5f);
            }
            return payload;
        };

        std::string clean = "BWB4";
        append(clean, Weapon, makeWeaponFrame(1u, 1.0, { 0.5f, 0.3f, 0.2f }));
        append(clean, Weapon, makeWeaponFrame(2u, 2.0, { 0.25f, 0.25f, 0.5f }));
        ASSERT_TRUE(mBlood.load(clean));
        const std::string expectedRepaired = mBlood.save();

        const float nan = std::numeric_limits<float>::quiet_NaN();
        std::string damaged = "BWB4";
        append(damaged, Weapon, makeWeaponFrame(10u, 10.0, { 0.f, 0.f, 0.f }));
        append(damaged, Weapon, makeWeaponFrame(1u, 1.0, { 0.5f, 0.3f, 0.2f }));
        append(damaged, Weapon, makeWeaponFrame(11u, 11.0, { -0.2f, 0.6f, 0.6f }));
        append(damaged, Weapon, makeWeaponFrame(12u, 12.0, { 0.5f, 0.5f, 0.5f }));
        append(damaged, Weapon, makeWeaponFrame(13u, 13.0, { nan, 0.5f, 0.5f }));
        append(damaged, Weapon, makeWeaponFrame(14u, 14.0, { 0.5f, 0.3f, 0.2f }, true));
        append(damaged, Weapon, makeWeaponFrame(2u, 2.0, { 0.25f, 0.25f, 0.5f }));

        ESM::SaveRecovery::Report report;
        ASSERT_TRUE(mBlood.load(damaged));
        EXPECT_EQ(report.mDiscarded, 5u);
        EXPECT_TRUE(mBlood.isBloody({ 1, 0 }));
        EXPECT_TRUE(mBlood.isBloody({ 2, 0 }));
        for (std::uint32_t bad : { 10u, 11u, 12u, 13u, 14u })
            EXPECT_FALSE(mBlood.isBloody({ bad, 0 }));

        const std::string repaired = mBlood.save();
        EXPECT_EQ(repaired, expectedRepaired);
        ASSERT_TRUE(mBlood.load(repaired));
        EXPECT_EQ(report.mDiscarded, 5u);

        // Legacy BWB3: 1 corrupt barycentric mark followed by a valid neighbour.
        std::string legacy = "BWB3";
        put(legacy, 2u); // itemCount
        legacy += makeWeaponFrame(20u, 3.0, { -0.5f, 0.75f, 0.75f });
        legacy += makeWeaponFrame(21u, 4.0, { 0.2f, 0.3f, 0.5f });
        put(legacy, 0u); // splats
        put(legacy, 0u); // shoes
        put(legacy, 0u); // pools
        ASSERT_TRUE(mBlood.load(legacy));
        EXPECT_EQ(report.mDiscarded, 6u);
        EXPECT_FALSE(mBlood.isBloody({ 20, 0 }));
        ASSERT_TRUE(mBlood.isBloody({ 21, 0 }));
        EXPECT_EQ(mBlood.item({ 21, 0 })->marks.size(), 1u);
        const std::string legacyRepaired = mBlood.save();
        ASSERT_TRUE(mBlood.load(legacyRepaired));
        EXPECT_EQ(report.mDiscarded, 6u);
    }

    TEST_F(BrutalBloodSaveTest, createItemEnforcesMaxSavedItemsCap)
    {
        for (std::uint32_t i = 1; i <= 4104; ++i)
        {
            addMark({ i, 0 }, double(i), 3);
            mBlood.createItem({ i, 0 }).revision = mBlood.nextRevision();
        }
        std::size_t present = 0;
        for (std::uint32_t i = 1; i <= 4104; ++i)
            if (mBlood.isBloody({ i, 0 }))
                ++present;
        EXPECT_LE(present, 4096u);
        EXPECT_FALSE(mBlood.isBloody({ 1, 0 }));
        EXPECT_TRUE(mBlood.isBloody({ 4104, 0 }));
    }

    TEST(ActorBloodRecovery, legacyBmd1NanAnchorOnlySkipsDamagedEntryAndPreservesNeighbours)
    {
        using namespace MWRender::BloodRecords;
        auto putF32 = [](std::string& out, float value) {
            std::uint32_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            put(out, bits);
        };
        auto makeDecal = [&](std::string_view model, osg::Vec3f weights, osg::Vec2f uv) {
            std::string bytes;
            put(bytes, 0u); // part
            put(bytes, 0u); // ordinal
            put(bytes, 0u); // style
            put(bytes, static_cast<std::uint32_t>(model.size()));
            bytes += model;
            bytes.append(8, '\0'); // fingerprint
            put(bytes, 3u); // vertices
            for (std::uint32_t i = 0; i < 3u; ++i)
            {
                put(bytes, 0u);
                put(bytes, 1u);
                put(bytes, 2u);
                putF32(bytes, weights.x());
                putF32(bytes, weights.y());
                putF32(bytes, weights.z());
                putF32(bytes, uv.x());
                putF32(bytes, uv.y());
            }
            return bytes;
        };

        const float nan = std::numeric_limits<float>::quiet_NaN();
        const float inf = std::numeric_limits<float>::infinity();
        const std::string validBefore = makeDecal("before", { 0.5f, 0.3f, 0.2f }, { 0.5f, 0.5f });
        const std::string validAfter = makeDecal("after", { 0.25f, 0.25f, 0.5f }, { 0.5f, 0.5f });

        std::string legacy = "BMD1";
        put(legacy, 4u);
        legacy += validBefore;
        legacy += makeDecal("nan_weight", { nan, 0.5f, 0.5f }, { 0.5f, 0.5f });
        legacy += makeDecal("inf_uv", { 0.5f, 0.3f, 0.2f }, { inf, 0.5f });
        legacy += validAfter;

        std::string expected = "BMD2";
        append(expected, Decal, validBefore);
        append(expected, Decal, validAfter);

        ESM::SaveRecovery::Report report;
        const std::string recovered = MWRender::mergeNpcBloodDecalData(legacy, {});
        EXPECT_EQ(report.mDiscarded, 2u);
        EXPECT_EQ(recovered, expected);

        // Second merge/reload after recovery produces identical bytes with zero new discards.
        EXPECT_EQ(MWRender::mergeNpcBloodDecalData(recovered, {}), expected);
        EXPECT_EQ(report.mDiscarded, 2u);
    }

    TEST_F(BrutalBloodSaveTest, legacyBwb3NanAnchorOnlySkipsDamagedMarkAndPreservesNeighbours)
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
        auto makeLegacyItem = [&](std::uint32_t refIndex, double hour, osg::Vec3f weights, osg::Vec2f uv) {
            std::string payload;
            put(payload, refIndex);
            put(payload, 0u);
            putF64(payload, 0.0); // wash
            put(payload, 1u); // marks
            put(payload, BrutalBlood::Style_Slash);
            putString(payload, "meshes/w/test.nif");
            put(payload, 0u); // ordinal
            put(payload, 0u); // fingerprint lo
            put(payload, 0u); // fingerprint hi
            putF64(payload, hour);
            put(payload, 3u); // vertices
            for (std::uint32_t i = 0; i < 3u; ++i)
            {
                put(payload, 0u);
                put(payload, 1u);
                put(payload, 2u);
                putF32(payload, weights.x());
                putF32(payload, weights.y());
                putF32(payload, weights.z());
                putF32(payload, uv.x());
                putF32(payload, uv.y());
            }
            return payload;
        };

        const float nan = std::numeric_limits<float>::quiet_NaN();
        const float inf = std::numeric_limits<float>::infinity();

        std::string legacy = "BWB3";
        put(legacy, 4u); // itemCount
        legacy += makeLegacyItem(1u, 1.0, { 0.5f, 0.3f, 0.2f }, { 0.5f, 0.5f });
        legacy += makeLegacyItem(2u, 2.0, { nan, 0.5f, 0.5f }, { 0.5f, 0.5f });
        legacy += makeLegacyItem(3u, 3.0, { 0.5f, 0.3f, 0.2f }, { 0.5f, inf });
        legacy += makeLegacyItem(4u, 4.0, { 0.25f, 0.25f, 0.5f }, { 0.5f, 0.5f });
        put(legacy, 0u); // splats
        put(legacy, 0u); // shoes
        put(legacy, 0u); // pools

        ESM::SaveRecovery::Report report;
        ASSERT_TRUE(mBlood.load(legacy));
        EXPECT_EQ(report.mDiscarded, 2u);
        EXPECT_TRUE(mBlood.isBloody({ 1, 0 }));
        EXPECT_FALSE(mBlood.isBloody({ 2, 0 }));
        EXPECT_FALSE(mBlood.isBloody({ 3, 0 }));
        EXPECT_TRUE(mBlood.isBloody({ 4, 0 }));

        // Second save + reload must stay clean with zero further discards.
        const std::string repaired = mBlood.save();
        ASSERT_TRUE(mBlood.load(repaired));
        EXPECT_EQ(report.mDiscarded, 2u);
        EXPECT_EQ(mBlood.save(), repaired);
    }

    TEST_F(BrutalBloodSaveTest, keepsRainExposureAndDeferredRainAcrossRecovery)
    {
        using namespace MWRender::BloodRecords;
        const auto frame = [](std::uint32_t exposure, double pending = 0.) {
            std::string splat;
            put(splat, 0u); // worldspace
            put(splat, exposure);
            for (float v : { 10.f, 20.f, 30.f, 0.f, 0.f, 1.f, 1.f, 0.f, 0.f, 24.f })
                put(splat, std::bit_cast<std::uint32_t>(v)); // position, normal, tangent, width
            put(splat, BrutalBlood::Style_World);
            splat.append(16, '\0'); // hour and wash
            put(splat, static_cast<std::uint32_t>(BrutalBlood::Mark::Pool));
            put(splat, std::bit_cast<std::uint32_t>(24.f)); // height
            put(splat, std::bit_cast<std::uint32_t>(1.f)); // opacity
            put(splat, 1u); // seed
            put(splat, 0u); // porous
            put(splat, 0u); // growth
            if (pending != 0.)
            {
                const auto bits = std::bit_cast<std::uint64_t>(pending);
                put(splat, static_cast<std::uint32_t>(bits));
                put(splat, static_cast<std::uint32_t>(bits >> 32));
            }
            std::string result;
            append(result, Splat, splat);
            return result;
        };
        const std::string old = "BWB4" + frame(0) + frame(1);
        const std::string checked = frame(2) + frame(3);
        const std::string clean = old + frame(1, .5) + checked;
        ESM::SaveRecovery::Report report;
        ASSERT_TRUE(mBlood.load(clean));
        EXPECT_EQ(mBlood.save(), clean);
        EXPECT_EQ(report.mDiscarded, 0u);

        const auto damaged = frame(4) + frame(1, -1.) + frame(1, 2.) + frame(2, .5)
            + frame(1, std::numeric_limits<double>::quiet_NaN());
        ASSERT_TRUE(mBlood.load(old + frame(1, .5) + damaged + checked));
        EXPECT_EQ(report.mDiscarded, 5u);
        const auto repaired = mBlood.save();
        EXPECT_EQ(repaired, clean);
        ASSERT_TRUE(mBlood.load(repaired));
        EXPECT_EQ(mBlood.save(), clean);
        EXPECT_EQ(report.mDiscarded, 5u);
    }

    TEST_F(BrutalBloodSaveTest, rejectsExtremeSplatCoordsNegativeWashAndPreservesMultiMarkFrame)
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
        auto makeSplatFrame = [&](osg::Vec3f pos, osg::Vec3f normal, osg::Vec3f tangent, double wash) {
            std::string splat;
            putString(splat, "sys::default");
            put(splat, 1u);
            putF32(splat, pos.x());
            putF32(splat, pos.y());
            putF32(splat, pos.z());
            putF32(splat, normal.x());
            putF32(splat, normal.y());
            putF32(splat, normal.z());
            putF32(splat, tangent.x());
            putF32(splat, tangent.y());
            putF32(splat, tangent.z());
            putF32(splat, 24.f);
            put(splat, BrutalBlood::Style_World);
            putF64(splat, 1.0);
            putF64(splat, wash);
            put(splat, static_cast<std::uint32_t>(BrutalBlood::Mark::Spray));
            putF32(splat, 24.f);
            putF32(splat, 0.8f);
            put(splat, 7u);
            put(splat, 0u);
            putF32(splat, 1.f);
            return splat;
        };
        auto appendMarkBody = [&](std::string& payload, double hour, osg::Vec3f weights) {
            put(payload, BrutalBlood::Style_Slash);
            putString(payload, "meshes/w/test.nif");
            put(payload, 0u);
            put(payload, 0u);
            put(payload, 0u);
            putF64(payload, hour);
            put(payload, 3u);
            for (std::uint32_t i = 0; i < 3u; ++i)
            {
                put(payload, 0u);
                put(payload, 1u);
                put(payload, 2u);
                putF32(payload, weights.x());
                putF32(payload, weights.y());
                putF32(payload, weights.z());
                putF32(payload, 0.5f);
                putF32(payload, 0.5f);
            }
        };

        std::string clean = "BWB4";
        append(clean, Splat, makeSplatFrame({ 100.f, 200.f, 300.f }, { 0.f, 0.f, 1.f }, { 1.f, 0.f, 0.f }, 0.0));
        append(clean, Splat, makeSplatFrame({ -100.f, -200.f, 50.f }, { 0.f, 0.f, 1.f }, { 1.f, 0.f, 0.f }, 0.5));
        {
            std::string multi;
            put(multi, 3u);
            put(multi, 0u);
            putF64(multi, 0.0);
            put(multi, 2u);
            appendMarkBody(multi, 1.0, { 0.5f, 0.3f, 0.2f });
            appendMarkBody(multi, 3.0, { 0.25f, 0.25f, 0.5f });
            append(clean, Weapon, multi);
        }
        ASSERT_TRUE(mBlood.load(clean));
        const std::string expectedRepaired = mBlood.save();

        std::string damaged = "BWB4";
        append(damaged, Splat, makeSplatFrame({ 100.f, 200.f, 300.f }, { 0.f, 0.f, 1.f }, { 1.f, 0.f, 0.f }, 0.0));
        // Extreme finite position (would overflow splatBucket int cast)
        append(damaged, Splat, makeSplatFrame({ 1e15f, 0.f, 0.f }, { 0.f, 0.f, 1.f }, { 1.f, 0.f, 0.f }, 0.0));
        // Extreme finite normal (length2 overflows to +inf)
        append(damaged, Splat, makeSplatFrame({ 10.f, 10.f, 10.f }, { 1e30f, 0.f, 0.f }, { 1.f, 0.f, 0.f }, 0.0));
        // Negative splat wash
        append(damaged, Splat, makeSplatFrame({ 10.f, 10.f, 10.f }, { 0.f, 0.f, 1.f }, { 1.f, 0.f, 0.f }, -4.0));
        append(damaged, Splat, makeSplatFrame({ -100.f, -200.f, 50.f }, { 0.f, 0.f, 1.f }, { 1.f, 0.f, 0.f }, 0.5));
        // Negative weapon wash
        {
            std::string negWashWeapon;
            put(negWashWeapon, 9u);
            put(negWashWeapon, 0u);
            putF64(negWashWeapon, -2.0);
            put(negWashWeapon, 1u);
            appendMarkBody(negWashWeapon, 1.0, { 0.5f, 0.3f, 0.2f });
            append(damaged, Weapon, negWashWeapon);
        }
        // Multi-mark weapon frame with 1 bad middle mark: earlier & later valid marks must both survive!
        {
            std::string multi;
            put(multi, 3u);
            put(multi, 0u);
            putF64(multi, 0.0);
            put(multi, 3u);
            appendMarkBody(multi, 1.0, { 0.5f, 0.3f, 0.2f });
            appendMarkBody(multi, 2.0, { -0.5f, 0.75f, 0.75f }); // invalid barycentric weight
            appendMarkBody(multi, 3.0, { 0.25f, 0.25f, 0.5f });
            append(damaged, Weapon, multi);
        }

        ESM::SaveRecovery::Report report;
        ASSERT_TRUE(mBlood.load(damaged));
        EXPECT_EQ(report.mDiscarded, 5u);
        EXPECT_FALSE(mBlood.isBloody({ 9, 0 }));
        ASSERT_TRUE(mBlood.isBloody({ 3, 0 }));
        ASSERT_EQ(mBlood.item({ 3, 0 })->marks.size(), 2u);
        EXPECT_EQ(mBlood.item({ 3, 0 })->marks[0].hour, 1.0);
        EXPECT_EQ(mBlood.item({ 3, 0 })->marks[1].hour, 3.0);

        const std::string repaired = mBlood.save();
        EXPECT_EQ(repaired, expectedRepaired);
        ASSERT_TRUE(mBlood.load(repaired));
        EXPECT_EQ(report.mDiscarded, 5u);

        // Null ResourceSystem safety for woundStates(), rainReachesActor() with empty callback, and invalidateStateCaches().
        const auto& wounds = mBlood.woundStates();
        for (const auto& st : wounds)
            EXPECT_EQ(st, nullptr);
        EXPECT_FALSE(mBlood.rainReachesActor(MWWorld::Ptr()));
        mBlood.invalidateStateCaches();
    }
}
