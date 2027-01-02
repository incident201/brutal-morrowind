#include <gtest/gtest.h>

#include <limits>
#include <map>
#include <memory>
#include <sstream>

#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/formatversion.hpp>

#include <apps/openmw/mwphysics/actor.hpp>
#include <apps/openmw/mwworld/separatedcorpse.hpp>
#include <apps/openmw/mwrender/cutlayout.hpp>

namespace
{
    using MWWorld::SeparatedCorpse;

    SeparatedCorpse example()
    {
        SeparatedCorpse result;
        result.ownerCell = ESM::RefId::stringRefId("original room");
        result.destinations.emplace(16, ESM::RefId::esm3ExteriorCell(-1, 63));
        result.destinations.emplace(8, ESM::RefId::stringRefId("second room"));
        result.limbs = 12;
        // The normal skeletal decoders check the contents of these binary
        // strings against the actor's model at the time of reconstruction.
        result.assemblyPose = "RGB1";
        result.assemblyPose.resize(8 + 3 * 28, '\0');
        result.assemblyPose[4] = 3;
        result.headCut = "HCP1";
        result.headCut.resize(68, '\0');
        result.headCut.back() = 'x';
        result.bodies.resize(3);
        result.bodies[0].pose = { 2, 4, 6, 0, 0, 0, 1 };
        result.bodies[1].pose = { -2048, 519808, 109, 0, 1, 0, 0 };
        result.bodies[1].motion = { -4.25f, 1158, -24, 0, 3.5f, -8 };
        result.bodies[2].pose = { -2, -4, 12, 0, 0, 1, 0 };
        result.resumeGrip = 8;
        result.displayOnly = true;
        return result;
    }

    std::optional<ESM::FormId> roundTrip(const SeparatedCorpse& record, SeparatedCorpse& restored,
        ESM::FormId id = { 1, -1 }, const std::map<int, int>& mapping = {})
    {
        ESM::ESMWriter writer;
        auto stream = std::make_unique<std::stringstream>();
        writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);
        writer.save(*stream);
        record.save(writer, id);

        ESM::ESMReader reader;
        reader.open(std::move(stream), "separated corpse");
        reader.setContentFileMapping(&mapping);
        EXPECT_EQ(reader.getRecName().toInt(), SeparatedCorpse::sRecord);
        reader.getRecHeader();
        auto result = restored.load(reader);
        EXPECT_FALSE(reader.hasMoreSubs());
        EXPECT_FALSE(reader.hasMoreRecs());
        return result;
    }

    TEST(SeparatedCorpseTest, PreservesBinaryPosesAndMotionWithoutCopyingRuntimeState)
    {
        const auto record = example();
        SeparatedCorpse restored;
        EXPECT_EQ(roundTrip(record, restored), (ESM::FormId{ 1, -1 }));
        EXPECT_EQ(restored.ownerCell, record.ownerCell);
        EXPECT_EQ(restored.destinations, record.destinations);
        EXPECT_EQ(restored.assemblyPose, record.assemblyPose);
        EXPECT_EQ(restored.limbs, record.limbs);
        EXPECT_EQ(restored.headCut, record.headCut);
        ASSERT_EQ(restored.bodies.size(), record.bodies.size());
        for (std::size_t i = 0; i < restored.bodies.size(); ++i)
        {
            EXPECT_EQ(restored.bodies[i].pose, record.bodies[i].pose);
            EXPECT_EQ(restored.bodies[i].motion, record.bodies[i].motion);
        }
        EXPECT_FALSE(restored.displayOnly);
        EXPECT_EQ(restored.resumeGrip, 0u);
    }

    TEST(SeparatedCorpseTest, JointPlanesSurviveBothLocalAndRemoteSaves)
    {
        auto record = example();
        MWRender::CutLayout layout;
        layout.mask = record.limbs | MWRender::CutLayout::Head | MWRender::CutLayout::Waist;
        for (auto bit : { 4u, 8u, 16u, 32u })
        {
            layout[bit].normalInParent.set(0, 0, 1);
            layout[bit].distance = .1f * bit;
        }
        record.layout = layout.encode();
        record.destinations.emplace(MWRender::CutLayout::Waist, ESM::RefId::stringRefId("third room"));
        record.localPose = "FSP1";
        record.localPose.resize(12 + 3 * 28 + 1, '\0');
        const auto encoded = record.encodeLocal();
        const auto local = SeparatedCorpse::decodeLocal(encoded);
        ASSERT_TRUE(local);
        EXPECT_EQ(local->layout, record.layout);
        EXPECT_EQ(local->assemblyPose, record.assemblyPose);
        EXPECT_EQ(local->localPose, record.localPose);
        EXPECT_EQ(local->limbs, record.limbs);
        EXPECT_TRUE(local->destinations.empty());
        auto bad = encoded;
        bad[10] ^= 1;
        EXPECT_FALSE(SeparatedCorpse::decodeLocal(bad));
        EXPECT_FALSE(SeparatedCorpse::decodeLocal(encoded.substr(0, 11)));
        SeparatedCorpse restored;
        EXPECT_TRUE(roundTrip(record, restored));
        EXPECT_EQ(restored.layout, record.layout);
        EXPECT_EQ(restored.destinations, record.destinations);
        EXPECT_TRUE(restored.localPose.empty());
        layout.mask ^= 4u;
        record.layout = layout.encode();
        EXPECT_ANY_THROW(roundTrip(record, restored));
    }

    TEST(SeparatedCorpseTest, MapsTheOriginalReferenceOnlyOnce)
    {
        auto record = example();
        record.headCut.clear();
        record.destinations.erase(16);
        SeparatedCorpse restored;
        const auto id = roundTrip(record, restored, { 17, 1 }, { { 1, 4 }, { 4, 2 } });
        EXPECT_EQ(id, (ESM::FormId{ 17, 4 }));
        EXPECT_EQ(restored.destinations, record.destinations);
        EXPECT_TRUE(restored.headCut.empty());
    }

    TEST(SeparatedCorpseTest, MissingContentFileLeavesNoOrphan)
    {
        SeparatedCorpse restored;
        EXPECT_FALSE(roundTrip(example(), restored, { 17, 3 }, { { 1, 4 } }));
        EXPECT_TRUE(restored.bodies.empty());
        EXPECT_TRUE(restored.destinations.empty());
    }

    TEST(SeparatedCorpseTest, RejectsInvalidBodyAndDropsOnlyInvalidVelocity)
    {
        auto reject = [](const auto& record) {
            SeparatedCorpse restored;
            EXPECT_THROW(roundTrip(record, restored), std::runtime_error);
        };
        auto invalid = example();
        invalid.bodies[0].pose[6] = 0;
        reject(invalid);
        invalid = example();
        invalid.bodies[2].pose[0] = std::numeric_limits<float>::quiet_NaN();
        reject(invalid);
        invalid = example();
        (*invalid.bodies[1].motion)[5] = std::numeric_limits<float>::infinity();
        SeparatedCorpse restored;
        EXPECT_TRUE(roundTrip(invalid, restored));
        ASSERT_EQ(restored.bodies.size(), invalid.bodies.size());
        EXPECT_FALSE(restored.bodies[1].motion);
        invalid = example();
        invalid.bodies.resize(65, invalid.bodies.front());
        reject(invalid);
        invalid.bodies.clear();
        reject(invalid);
    }

    TEST(SeparatedCorpseTest, RequiresADetachedPartAndACellPerDestination)
    {
        EXPECT_EQ(MWPhysics::Actor::LeftHandFragment & MWRender::CutLayout::All, 0u);
        EXPECT_EQ(MWPhysics::Actor::RightHandFragment & MWRender::CutLayout::All, 0u);
        for (unsigned bit : { 0u, 1u, 12u, 32u, MWPhysics::Actor::LeftHandFragment, MWPhysics::Actor::RightHandFragment })
        {
            auto record = example();
            record.destinations.emplace(bit, ESM::RefId::stringRefId("other room"));
            SeparatedCorpse restored;
            EXPECT_THROW(roundTrip(record, restored), std::runtime_error);
        }
        auto record = example();
        record.headCut.clear();
        SeparatedCorpse restored;
        EXPECT_THROW(roundTrip(record, restored), std::runtime_error);
        record.destinations.clear();
        SeparatedCorpse missing;
        EXPECT_THROW(roundTrip(record, missing), std::runtime_error);
    }
}
