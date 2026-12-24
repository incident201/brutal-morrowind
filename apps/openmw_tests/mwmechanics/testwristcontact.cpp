#include <gtest/gtest.h>

#include <apps/openmw/mwmechanics/wristcontact.hpp>

namespace
{
    using MWMechanics::WristContact::Sweep;
    using Vec = osg::Vec3f;

    const Vec forward(0.f, 1.f, 0.f);

    TEST(WristContact, OneHandedOnlyExposesWeaponHand)
    {
        Sweep sweep({ -20, 80, 0 }, { 20, 80, 0 }, 2, true, 1);
        sweep.trace(Vec(-.6f, .8f, 0), 120);
        sweep.trace(Vec(-.28f, .96f, 0), 120);
        EXPECT_EQ(sweep.hit, 0u);
        sweep.trace(Vec(.28f, .96f, 0), 120);
        EXPECT_EQ(sweep.hit, 2u);
    }

    TEST(WristContact, OnlyAWeaponConnectsCloseHands)
    {
        Sweep fists({ 0, 80, 0 }, { 26, 80, 0 }, 3, false, 1);
        Sweep axe({ 0, 80, 0 }, { 26, 80, 0 }, 3, true, 1);
        fists.trace(forward, 100);
        axe.trace(forward, 100);
        EXPECT_EQ(fists.hit, 1u);
        EXPECT_EQ(axe.hit, 3u);
        // A ray between the hands passes through the grip but misses both spheres.
        Sweep grip({ -15, 80, 12 }, { 15, 80, 12 }, 3, true, 1);
        grip.trace(forward, 100);
        EXPECT_EQ(grip.hit, 3u);
    }

    TEST(WristContact, TwoFanRaysCanCutBothSeparatedWrists)
    {
        for (bool armed : { false, true })
        {
            Sweep sweep({ -50, 80, 0 }, { 20, 80, 0 }, 3, armed, 1);
            sweep.trace(forward, 120);
            EXPECT_EQ(sweep.hit, 0u);
            sweep.trace(Vec(.28f, .96f, 0), 120);
            EXPECT_EQ(sweep.hit, 2u);
            sweep.trace(Vec(-.6f, .8f, 0), 120);
            EXPECT_EQ(sweep.hit, 3u);
            const Vec waist(0, 90, 8), fartherWaist(0, 90, 25);
            EXPECT_EQ(sweep.select(forward, &waist), 0u);
            EXPECT_EQ(sweep.select(forward, &fartherWaist), 3u);
        }
    }

    TEST(WristContact, ComparesWaistWithEntireGrip)
    {
        Sweep grip({ -14, 70, 5 }, { 14, 70, 5 }, 3, true, 1);
        grip.trace(forward, 100);
        const Vec nearer(0, 90, 2), farther(0, 90, 10);
        EXPECT_EQ(grip.select(forward, &nearer), 0u);
        EXPECT_EQ(grip.select(forward, &farther), 3u);
    }

    TEST(WristContact, WristRadiusAndForwardBoundary)
    {
        Sweep sweep({ -16, 75, 0 }, { 16.1f, 75, 0 }, 3, false, 1);
        sweep.trace(forward, 100);
        EXPECT_EQ(sweep.hit, 1u);
        Sweep behind({ 0, -8, 0 }, { 0, 10, 0 }, 3, false, 1);
        behind.trace(forward, 0);
        EXPECT_EQ(behind.hit, 0u);
        behind.trace(forward, 100);
        EXPECT_EQ(behind.hit, 2u);
    }

    TEST(WristContact, FiniteReachAndScale)
    {
        Sweep sweep({ 0, 120, 0 }, { 10, 90, 0 }, 3, false, .75f);
        sweep.trace(forward, 100);
        EXPECT_EQ(sweep.hit, 2u);
        Sweep grip({ -10, 120, 0 }, { 10, 120, 0 }, 3, true, 1);
        grip.trace(forward, 100);
        EXPECT_EQ(grip.hit, 0u);
        grip.trace(forward, 105);
        EXPECT_EQ(grip.hit, 3u);
    }

    TEST(WristContact, TraceSegmentHandlesSkewAndParallelSweeps)
    {
        // Skew blade segment crossing right wrist sphere.
        Sweep single({ -20, 80, 0 }, { 20, 80, 0 }, 3, false, 1);
        single.traceSegment({ 10, 60, 0 }, { 26, 95, 0 });
        EXPECT_EQ(single.hit, 2u);

        // Parallel segment whose far endpoint (segTo) reaches a two-handed grip zone.
        Sweep grip({ -14, 80, 0 }, { 14, 80, 0 }, 3, true, 1);
        grip.traceSegment({ -60, 82, 0 }, { -10, 82, 0 });
        EXPECT_EQ(grip.hit, 3u);
    }
}
