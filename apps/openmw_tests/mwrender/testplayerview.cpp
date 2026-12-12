#include "apps/openmw/mwrender/playerviewcollision.hpp"

#include <gtest/gtest.h>
#include <osg/Math>

namespace
{
    TEST(PlayerViewGaze, DoesNotMoveTheEyeWhenTheNeckIsClearOrUnavailable)
    {
        const osg::Vec3d eye(178.5, 94., -564.);
        MWRender::PlayerViewGaze gaze;
        EXPECT_EQ(gaze.correction(eye).length2(), 0.);
        gaze.mHighestForward.set(0., 1., 0.);
        for (const auto& direction : { osg::Vec3d(0., -5., 0.), osg::Vec3d(6., 1., 0.), osg::Vec3d(0., 1., -6.) })
        {
            gaze.mNeck = eye + direction;
            EXPECT_EQ(gaze.correction(eye).length2(), 0.);
        }
    }

    TEST(PlayerViewGaze, ClearsTheNeckAtThePitchLimitInAnyHeadOrientation)
    {
        const osg::Vec3d eye(178.5, 94., -564.);
        MWRender::PlayerViewGaze gaze;
        const double maxDot = std::cos(osg::DegreesToRadians(MWRender::PlayerViewGaze::MinNeckAngle));
        for (const auto& forward : { osg::Vec3d(0., 1., 0.), osg::Vec3d(.8, 0., -.6), osg::Vec3d(0., 0., -1.) })
        {
            gaze.mHighestForward = forward;
            for (const auto& side : { osg::Vec3d(0., 0., 0.), osg::Vec3d(-1., 2., 0.), osg::Vec3d(0., 0., -2.) })
            {
                gaze.mNeck = eye + forward * 5. + side;
                const auto corrected = eye + gaze.correction(eye);
                auto direction = gaze.mNeck - corrected;
                ASSERT_GT(direction.normalize(), 0.);
                EXPECT_LE(direction * forward, maxDot);
                EXPECT_EQ(gaze.correction(corrected).length2(), 0.);
            }
        }
    }
}
