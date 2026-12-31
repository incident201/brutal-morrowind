#include <components/liquid/visibility.hpp>

#include <gtest/gtest.h>

namespace
{
    using namespace Liquid;

    TEST(LiquidView, RetainsSidesAndClipsOutsideEveryPlane)
    {
        const auto matrix = osg::Matrixd::perspective(90., 2., 1., 240.);
        const Visibility view({ 0, 0, 0 }, { 0, 1, 0 }, { 1, 0, 0 }, matrix, 1000, 1, 240);
        EXPECT_FLOAT_EQ(view.pixels(1.f, 100.f), 5.f);
        EXPECT_FALSE(view.intersects({ 0, -20, 0 }, 1));
        EXPECT_FALSE(view.intersects({ 0, .3f, 0 }, .5f));
        EXPECT_TRUE(view.intersects({ 0, 241, 0 }, 2));
        EXPECT_FALSE(view.intersects({ 0, 245, 0 }, 2));
        for (float sign : { -1.f, 1.f })
        {
            EXPECT_TRUE(view.intersects({ 202.f * sign, 100, 0 }, 1));
            EXPECT_FALSE(view.intersects({ 203.f * sign, 100, 0 }, 1));
            EXPECT_TRUE(view.intersects({ 0, 100, 101.f * sign }, 1));
            EXPECT_FALSE(view.intersects({ 0, 100, 102.f * sign }, 1));
        }
    }

    TEST(LiquidView, FollowsRotationAndAsymmetricProjection)
    {
        const Vec eye(47400, -406610, 300);
        const auto matrix = osg::Matrixd::perspective(90., 1., 1., 240.) * osg::Matrixd::translate(.5, -.5, 0.);
        const Visibility view(eye, { -1, 0, 0 }, { 0, 1, 0 }, matrix, 800, 1, 240);
        EXPECT_FLOAT_EQ(view.depth(eye + Vec(-100, 60, 0)), 100);
        EXPECT_FALSE(view.intersects(eye + Vec(-100, 60, 0), 1));
        EXPECT_TRUE(view.intersects(eye + Vec(-100, -130, 130), 1));
        EXPECT_FALSE(view.intersects(eye + Vec(-100, 0, -60), 1));
    }

    TEST(LiquidView, AThinOpticalPathDoesNotReserveTheWideFace)
    {
        LensBudget lenses(Options{});
        EXPECT_FALSE(lenses.claimDrop(15, .55f, .68f));
        EXPECT_FALSE(lenses.claimDrop(15, 3, .68f));
        EXPECT_EQ(lenses.coverage(), 0);
        EXPECT_TRUE(lenses.claimDrop(24, .5f, .68f));
        EXPECT_TRUE(lenses.claimDrop(15, 1, .68f));
        EXPECT_NEAR(lenses.coverage(), (24 * 24 * 2 + 15 * 15) * 3.14159265, .001);
    }

    TEST(LiquidView, ScreenBudgetRejectsSmallAndRedundantLenses)
    {
        Options opts;
        LensBudget lenses(opts);
        EXPECT_FALSE(lenses.claim(10, 100, .6f));
        EXPECT_FALSE(lenses.claim(30, 30, 0));
        EXPECT_FALSE(lenses.claim(30, 30, 1));
        EXPECT_TRUE(lenses.claim(164, 164, .6f));
        EXPECT_FALSE(lenses.claim(164, 164, .6f));
        EXPECT_TRUE(lenses.claim(40, 50, .6f));
        EXPECT_EQ(lenses.count(), 2u);
        EXPECT_EQ(lenses.skipped(), 1u);
        EXPECT_LE(lenses.coverage(), Limits::lensPixels);

        LensBudget crowded(opts);
        for (unsigned i = 0; i < Limits::lenses; ++i)
            EXPECT_TRUE(crowded.claim(12, 12, .5f));
        EXPECT_FALSE(crowded.claim(12, 12, .5f));

        LensBudget closeUp(opts);
        EXPECT_TRUE(closeUp.claim(350, 350, .6f));
        EXPECT_FALSE(closeUp.claim(12, 12, .6f));
        opts.refraction = false;
        EXPECT_FALSE(LensBudget(opts).claim(350, 350, .6f));
        opts.refraction = true;
        opts.quality = Quality::Low;
        EXPECT_FALSE(LensBudget(opts).claim(350, 350, .6f));
    }

    TEST(LiquidView, RetainSubmillimetreSurfaceOffsetsFarFromTheOrigin)
    {
        const osg::Vec3d eye(47410.554, -406610.337, 319.234);
        osg::Matrixd projection;
        projection.makePerspective(60, 1, 1, 2000);
        const Visibility view(eye, { 1, 0, 0 }, { 0, 1, 0 }, projection, 1080, 1, 2000);
        const osg::Vec3d tip = eye + osg::Vec3d(97.221, -.108, -28.42);
        const auto first = view.relative(tip);
        const auto second = view.relative(tip + osg::Vec3d(0, .003, 0));
        EXPECT_NEAR((second - first).length(), .003f, 1e-6f);
        EXPECT_NEAR(first.y(), -.108f, 1e-6f);
    }
}
