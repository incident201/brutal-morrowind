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

    TEST(PlayerViewGaze, LeavesRoomForTheNeckWithinTheRemainingNodStep)
    {
        const osg::Vec3d eye(178.5, 94., -564.);
        const osg::Quat eyes(osg::DegreesToRadians(62.), osg::Vec3d(0., 0., 1.));
        const auto neck = eye + eyes * osg::Vec3d(0., 1., -6.);
        const auto full = MWRender::PlayerViewGaze::fromHead(neck, eyes, -osg::DegreesToRadians(90.), 0., {});
        EXPECT_NEAR(full.mHighestForward.z(), std::sin(osg::DegreesToRadians(20.)), 1e-8);
        EXPECT_EQ(full.correction(eye).length2(), 0.);

        // A 30 degree nod can unwind by only 3 degrees this frame.
        const auto moving = MWRender::PlayerViewGaze::fromHead(neck, eyes, osg::DegreesToRadians(27.), 0., {});
        const auto delta = moving.correction(eye);
        EXPECT_GT(delta.length2(), 0.);
        EXPECT_EQ(moving.correction(eye + delta).length2(), 0.);
    }

    TEST(PlayerViewGaze, HandsTheEyeBackToTheStandingViewAfterAnInterruptedRecovery)
    {
        const osg::Vec3d eye(178.5, 94., -564.);
        const auto neck = eye + osg::Vec3d(0., 1., -6.);
        const osg::Quat head(-osg::DegreesToRadians(60.), osg::Vec3d(1., 0., 0.));
        const auto fallen = MWRender::PlayerViewGaze::fromHead(neck, head, 0., 0., {});
        EXPECT_GT(fallen.correction(eye).length2(), 0.);
        const auto standing = MWRender::PlayerViewGaze::fromHead(neck, head, 0., 1., {});
        EXPECT_EQ(standing.correction(eye).length2(), 0.);
        EXPECT_NEAR(standing.mHighestForward.y(), 1., 1e-8);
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
