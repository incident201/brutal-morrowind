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
}
