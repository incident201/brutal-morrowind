#include <gtest/gtest.h>

#include <apps/openmw/mwphysics/joltlayers.hpp>
#include <apps/openmw/mwphysics/projectile.hpp>
#include <apps/openmw/mwphysics/mtphysics.hpp>

namespace
{
    void addPanel(MWPhysics::ProjectileShield& shield, float left, float right)
    {
        const osg::Vec3f lowerLeft(left, 0.f, -20.f);
        const osg::Vec3f lowerRight(right, 0.f, -20.f);
        const osg::Vec3f upperLeft(left, 0.f, 20.f);
        const osg::Vec3f upperRight(right, 0.f, 20.f);
        shield.mTriangles.push_back({ lowerLeft, lowerRight, upperRight });
        shield.mTriangles.push_back({ lowerLeft, upperRight, upperLeft });
        shield.mBounds.expandBy(lowerLeft);
        shield.mBounds.expandBy(upperRight);
    }

    TEST(ProjectileShield, InterceptsAnExposedRimOnlyWhenTheShieldExtendsToTheShot)
    {
        MWPhysics::ProjectileShield large{};
        large.mForward.set(0.f, -1.f, 0.f);
        addPanel(large, -30.f, 30.f);

        MWPhysics::ProjectileShield small{};
        small.mForward = large.mForward;
        addPanel(small, -16.f, 16.f);

        // This trajectory is already outside the defender's body collider at x = +/- 12.
        const osg::Vec3f from(24.f, -60.f, 5.f);
        const osg::Vec3f to(24.f, 40.f, 5.f);
        const auto contact = large.intersect(from, to, 1.f);
        ASSERT_TRUE(contact);
        EXPECT_FLOAT_EQ(contact->mFraction, .6f);
        EXPECT_EQ(contact->mNormal, osg::Vec3f(0.f, -1.f, 0.f));
        EXPECT_FALSE(small.intersect(from, to, 1.f));
    }

    TEST(ProjectileShield, LeavesOpenGapsAndRespectsEarlierCoverAndFacing)
    {
        MWPhysics::ProjectileShield shield{};
        shield.mForward.set(0.f, -1.f, 0.f);
        addPanel(shield, -30.f, -6.f);
        addPanel(shield, 6.f, 30.f);

        const osg::Vec3f from(15.f, -60.f, 5.f);
        const osg::Vec3f to(15.f, 40.f, 5.f);
        EXPECT_TRUE(shield.intersect(from, to, 1.f));
        EXPECT_FALSE(shield.intersect(from, to, .5f));
        EXPECT_FALSE(shield.intersect(to, from, 1.f));
        EXPECT_FALSE(shield.intersect(osg::Vec3f(0.f, -60.f, 5.f), osg::Vec3f(0.f, 40.f, 5.f), 1.f));
    }

    TEST(ProjectileImpact, SeparatesProjectileCollisionsFromTerrain)
    {
        using namespace MWPhysics;
        EXPECT_EQ(getProjectileHitType(Layers::PROJECTILE), ProjectileHitType::Projectile);
        EXPECT_EQ(getProjectileHitType(Layers::HEIGHTMAP), ProjectileHitType::Terrain);
        EXPECT_EQ(getProjectileHitType(Layers::WATER), ProjectileHitType::Water);
        EXPECT_EQ(getProjectileHitType(Layers::WORLD | Layers::DYNAMIC_WORLD), ProjectileHitType::World);
    }

    class ProjectileWaterBallistics : public testing::Test
    {
    protected:
        MWPhysics::PhysicsTaskScheduler mScheduler{ 1.f / 60 };
        MWPhysics::ProjectileMedium mMedium{ mScheduler.bodies() };
    };

    TEST_F(ProjectileWaterBallistics, UnderwaterAimMatchesSimulatedFlightAndStopsAtDrop)
    {
        using namespace MWPhysics;
        for (const bool thrown : { false, true })
        {
            const float distance = thrown ? 180.f : 260.f;
            const auto aim = mMedium.predict(osg::Vec3f(0, 0, -100), osg::Vec3f(0, distance, 0), 2000.f, 533.f, 0.f, thrown);
            EXPECT_GT(aim.mFlightTime, distance / 2000.f);
            osg::Vec3f pos(0.f, 0.f, -100.f), velocity(0.f, 2000.f, 0.f);
            const float dt = aim.mFlightTime / 100;
            for (int i = 0; i < 100; ++i)
            {
                const auto step = mMedium.step(pos, velocity, dt, 533.f, 0.f, thrown);
                pos += step.mSweepVelocity * dt;
                velocity = step.mVelocity;
            }
            EXPECT_NEAR(pos.y(), distance, 0.5f);
            EXPECT_NEAR(-100.f - pos.z(), aim.mDrop, 0.5f);
            EXPECT_EQ(mMedium.predict(osg::Vec3f(0, 0, -100), osg::Vec3f(0, distance, 0), 0.f, 533.f, 0.f, thrown).mFlightTime, 0.f);
            EXPECT_LT(mMedium.predict(osg::Vec3f(0, 0, -100), osg::Vec3f(0, 1e6f, 0), 2000.f, 533.f, 0.f, thrown).mFlightTime, 1.f);
        }
    }

    TEST_F(ProjectileWaterBallistics, AimTracksEntryAndExitAtDifferentFrameRates)
    {
        for (const bool thrown : { false, true })
        {
            for (float height : { -35.f, 35.f })
            {
                const osg::Vec3f start(183421.f, -130721.f, height);
                const osg::Vec3f target(0, 160, -2 * height);
                osg::Vec3f aim = target;
                for (int i = 0; i < 2; ++i)
                    aim.z() = target.z() + mMedium.predict(start, aim, 2200.f, 533.f, 0.f, thrown).mDrop;
                const auto prediction = mMedium.predict(start, aim, 2200.f, 533.f, 0.f, thrown);
                EXPECT_GT(prediction.mFlightTime, target.length() / 2200.f);
                for (const float rate : { 30.f, 60.f, 144.f })
                {
                    auto pos = start;
                    auto velocity = aim * (2200.f / aim.length());
                    float time = 0.f;
                    bool crossed = false;
                    while (time < prediction.mFlightTime)
                    {
                        const float dt = std::min(prediction.mFlightTime - time, 1.f / rate);
                        const auto step = mMedium.step(pos, velocity, dt, 533.f, 0.f, thrown);
                        crossed |= step.mTouchedWater && (step.mInWater != (pos.z() < 0.f));
                        pos += step.mSweepVelocity * dt;
                        velocity = step.mVelocity;
                        time += dt;
                    }
                    EXPECT_TRUE(crossed);
                    EXPECT_NEAR(pos.y() - start.y(), target.y(), 1.f);
                    EXPECT_NEAR(pos.z() - start.z(), target.z(), 1.f);
                }
            }
        }
    }

    TEST_F(ProjectileWaterBallistics, QuadraticDragAndDropThresholdUnderwater)
    {
        using namespace MWPhysics;
        const auto arrow = getProjectileWaterProfile(false);
        const auto thrown = getProjectileWaterProfile(true);
        EXPECT_LT(arrow.mLaunchSpeedScale, 1.f);
        EXPECT_LT(thrown.mLength, arrow.mLength);
        EXPECT_LT(thrown.mBuoyancy, arrow.mBuoyancy);

        osg::Vec3f pos(0.f, 0.f, -50.f);
        osg::Vec3f vel(0.f, 4500.f * arrow.mLaunchSpeedScale, 0.f);
        bool dropped = false;
        float elapsed = 0.f;
        for (int i = 0; i < 120; ++i)
        {
            const auto step = mMedium.step(pos, vel, 1.f / 60.f, 533.f, 0.f, false);
            EXPECT_TRUE(step.mInWater);
            EXPECT_TRUE(step.mTouchedWater);
            EXPECT_LT(step.mVelocity.length(), vel.length());
            pos += step.mSweepVelocity * (1.f / 60.f);
            vel = step.mVelocity;
            elapsed += 1.f / 60.f;
            if (step.mShouldDrop)
            {
                dropped = true;
                break;
            }
        }
        EXPECT_TRUE(dropped);
        EXPECT_GT(pos.y(), 150.f);
        EXPECT_LT(pos.y(), 500.f);
        EXPECT_LT(elapsed, 1.5f);
        EXPECT_LE(vel.length(), arrow.mDropSpeed + 1.f);
    }

    TEST_F(ProjectileWaterBallistics, CrossesAirWaterBoundaryBothWaysAndScalesKineticEnergy)
    {
        using namespace MWPhysics;
        // Air -> Water crossing splits the step and slows the projectile below air-only speed.
        const osg::Vec3f entryPos(0.f, 0.f, 15.f);
        const osg::Vec3f entryVel(0.f, 3000.f, -3000.f);
        const auto airOnly = mMedium.step(entryPos, entryVel, 1.f / 60.f, 533.f, std::nullopt, false);
        const auto intoWater = mMedium.step(entryPos, entryVel, 1.f / 60.f, 533.f, 0.f, false);
        EXPECT_FALSE(airOnly.mTouchedWater);
        EXPECT_TRUE(intoWater.mTouchedWater);
        EXPECT_TRUE(intoWater.mInWater);
        EXPECT_LT(intoWater.mVelocity.length(), airOnly.mVelocity.length() * 0.85f);

        // Water -> Air crossing exits water cleanly without dropping in air, and next air step has no water drag.
        const osg::Vec3f exitPos(0.f, 0.f, -10.f);
        const osg::Vec3f exitVel(0.f, 1200.f, 1800.f);
        const auto outOfWater = mMedium.step(exitPos, exitVel, 1.f / 60.f, 533.f, 0.f, false);
        EXPECT_TRUE(outOfWater.mTouchedWater);
        EXPECT_FALSE(outOfWater.mInWater);
        EXPECT_FALSE(outOfWater.mShouldDrop);
        const osg::Vec3f airPos = exitPos + outOfWater.mSweepVelocity * (1.f / 60.f);
        const auto airFollowup = mMedium.step(airPos, outOfWater.mVelocity, 1.f / 60.f, 533.f, 0.f, false);
        EXPECT_FALSE(airFollowup.mInWater);
        EXPECT_FALSE(airFollowup.mTouchedWater);
        EXPECT_NEAR(airFollowup.mVelocity.y(), outOfWater.mVelocity.y(), 1e-3f);

        // Exact water plane crossing interpolation.
        const auto cross = intersectWaterSurface(osg::Vec3f(0.f, 0.f, 20.f), osg::Vec3f(0.f, 40.f, -20.f), 0.f);
        ASSERT_TRUE(cross);
        EXPECT_NEAR(cross->y(), 20.f, 1e-4f);
        EXPECT_FLOAT_EQ(cross->z(), 0.f);
        EXPECT_FALSE(intersectWaterSurface(osg::Vec3f(0.f, 0.f, 20.f), osg::Vec3f(0.f, 40.f, 5.f), 0.f));

        // Residual kinetic energy scales with (v / v_air)^2 only once water was touched.
        EXPECT_FLOAT_EQ(projectileKineticEnergyScale(2000.f, 4000.f, false), 1.f);
        EXPECT_NEAR(projectileKineticEnergyScale(2000.f, 4000.f, true), 0.25f, 1e-5f);
        EXPECT_FLOAT_EQ(projectileKineticEnergyScale(5000.f, 4000.f, true), 1.f);
        EXPECT_FLOAT_EQ(projectileKineticEnergyScale(0.f, 4000.f, true), 0.f);
    }
}
