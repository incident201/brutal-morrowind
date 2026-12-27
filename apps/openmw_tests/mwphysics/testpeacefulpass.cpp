#include <gtest/gtest.h>

#include <apps/openmw/mwphysics/peacefulpass.hpp>

namespace
{
    using namespace MWPhysics;

    TEST(PeacefulPassTest, ComputeRadiusScalesAndNeverExceedsBox)
    {
        const float standard = computePeacefulPassRadius(osg::Vec3f(29.28f, 28.48f, 66.5f));
        EXPECT_NEAR(standard, kDefaultPeacefulPassRadius, 0.05f);
        EXPECT_LT(standard, 28.48f);

        const float tiny = computePeacefulPassRadius(osg::Vec3f(10.f, 10.f, 20.f));
        EXPECT_LE(tiny, 10.f);
        EXPECT_GT(tiny, 0.f);

        EXPECT_FLOAT_EQ(computePeacefulPassRadius(osg::Vec3f(0.f, 28.48f, 66.5f)), 0.f);
    }

    TEST(PeacefulPassTest, GrazingPassInsideOuterBoxOutsideInnerCylinderPassesCleanly)
    {
        // Two vanilla humanoids passing at lateral offset 42u:
        // outer BoxShape (58.6u combined) overlaps, inner cylinder (39u combined) clears!
        const osg::Vec3f posA(0.f, 0.f, 66.5f);
        const osg::Vec3f posB(42.f, 50.f, 66.5f);
        const osg::Vec3f motion(0.f, 100.f, 0.f);

        const auto hit = sweepPeacefulCylinders(posA, 19.5f, 66.5f, posB, 19.5f, 66.5f, motion);
        EXPECT_FALSE(hit.mHit);
    }

    TEST(PeacefulPassTest, HeadOnApproachStopsAtCombinedCylinderRadius)
    {
        const osg::Vec3f posA(0.f, 0.f, 66.5f);
        const osg::Vec3f posB(0.f, 80.f, 66.5f);
        const osg::Vec3f motion(0.f, 100.f, 0.f);

        const auto hit = sweepPeacefulCylinders(posA, 19.5f, 66.5f, posB, 19.5f, 66.5f, motion);
        ASSERT_TRUE(hit.mHit);
        EXPECT_FALSE(hit.mForceEarlyOut);
        // Should contact at y = 80 - 39 = 41 -> fraction = 0.41
        EXPECT_NEAR(hit.mFraction, 0.41f, 1e-4f);
        EXPECT_NEAR(hit.mNormal.x(), 0.f, 1e-4f);
        EXPECT_NEAR(hit.mNormal.y(), -1.f, 1e-4f);
        EXPECT_NEAR(hit.mNormal.z(), 0.f, 1e-4f);
    }

    TEST(PeacefulPassTest, InitialOverlapAllowsSlidingOutOrTangentiallyAndBlocksInward)
    {
        const osg::Vec3f posA(0.f, 0.f, 66.5f);
        const osg::Vec3f posB(35.f, 0.f, 66.5f); // Inside 39u combined radius

        // Moving inward toward B -> blocked immediately at t = 0
        const auto inward = sweepPeacefulCylinders(posA, 19.5f, 66.5f, posB, 19.5f, 66.5f, osg::Vec3f(10.f, 0.f, 0.f));
        ASSERT_TRUE(inward.mHit);
        EXPECT_TRUE(inward.mForceEarlyOut);
        EXPECT_FLOAT_EQ(inward.mFraction, 0.f);
        EXPECT_NEAR(inward.mNormal.x(), -1.f, 1e-4f);

        // Moving purely tangentially -> not blocked
        const auto tangent = sweepPeacefulCylinders(posA, 19.5f, 66.5f, posB, 19.5f, 66.5f, osg::Vec3f(0.f, 20.f, 0.f));
        EXPECT_FALSE(tangent.mHit);

        // Moving away from B -> not blocked
        const auto away = sweepPeacefulCylinders(posA, 19.5f, 66.5f, posB, 19.5f, 66.5f, osg::Vec3f(-10.f, 0.f, 0.f));
        EXPECT_FALSE(away.mHit);
    }

    TEST(PeacefulPassTest, CoincidentActorsCanSeparateAfterTeleport)
    {
        const osg::Vec3f origin(20377.f, -102406.f, 140.f);
        for (const auto& step : { osg::Vec3f(0.f, 3.f, 0.f), osg::Vec3f(-2.f, -2.f, 0.f) })
        {
            EXPECT_FALSE(sweepPeacefulCylinders(origin, 19.f, 66.f, origin, 20.f, 66.f, step).mHit);
            EXPECT_FALSE(sweepPeacefulCylinders(origin + step, 19.f, 66.f, origin, 20.f, 66.f, step).mHit);
            EXPECT_TRUE(sweepPeacefulCylinders(origin + step, 19.f, 66.f, origin, 20.f, 66.f, -step).mHit);
        }
    }

    TEST(PeacefulPassTest, VerticalSeparationAndCapLandingHandledAccurately)
    {
        // Actor A falling straight onto B's head from above
        const osg::Vec3f posA(5.f, 0.f, 220.f);
        const osg::Vec3f posB(0.f, 0.f, 66.5f); // combinedZ = 133 -> cap at z = 199.5
        const osg::Vec3f fall(0.f, 0.f, -40.f);

        const auto capHit = sweepPeacefulCylinders(posA, 19.5f, 66.5f, posB, 19.5f, 66.5f, fall);
        ASSERT_TRUE(capHit.mHit);
        EXPECT_NEAR(capHit.mNormal.z(), 1.f, 1e-4f);
        EXPECT_NEAR(capHit.mFraction, (220.f - 199.5f) / 40.f, 1e-3f);

        // Falling beside B outside 39u cylinder -> misses B cleanly
        const osg::Vec3f posBeside(42.f, 0.f, 220.f);
        const auto miss = sweepPeacefulCylinders(posBeside, 19.5f, 66.5f, posB, 19.5f, 66.5f, fall);
        EXPECT_FALSE(miss.mHit);
    }
}
