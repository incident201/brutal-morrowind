#include <gtest/gtest.h>

#include <apps/openmw/mwmechanics/brutalnpccombat.hpp>

namespace
{
    using MWMechanics::BrutalNpcCombat::ActionTiming;

    TEST(BrutalGroupCombat, DiscouragesCopiesWithoutExcludingAnySafeResponse)
    {
        using Action = MWMechanics::BrutalNpcAction;
        MWMechanics::BrutalNpcCombat::Group group;
        group.previous = Action::DodgeLeft;
        EXPECT_FLOAT_EQ(group.weight(Action::DodgeLeft), 1.f);
        group.observe(Action::DodgeRight, 0., true);
        group.observe(Action::MeleeKick, .25, false);
        group.observe(Action::ShieldBash, .5, false);
        EXPECT_EQ(group.count, 4u);
        EXPECT_EQ(group.rank, 1u);
        EXPECT_GT(group.weight(Action::DodgeRight), 0.f);
        EXPECT_LT(group.weight(Action::DodgeRight), group.weight(Action::DodgeLeft));
        EXPECT_LT(group.weight(Action::DodgeLeft), group.weight(Action::DodgeBackSmall));
        EXPECT_LT(group.weight(Action::MeleeKick), group.weight(Action::ShieldBash));
        EXPECT_FLOAT_EQ(group.weight(Action::ShieldBash), 1.f);
        EXPECT_FLOAT_EQ(group.weight(Action::None), 1.f);
    }

    TEST(BrutalActionTiming, LeavesDuelsAndMissingClipsAlone)
    {
        for (auto clock : { ActionTiming(), ActionTiming(1.f, 0, 1), ActionTiming(0.f, 1, 2),
                 ActionTiming(-1.f, 1, 2), ActionTiming(1.f, 2, 2) })
        {
            EXPECT_FALSE(clock.active());
            EXPECT_FLOAT_EQ(clock.advance(.05f), 1.f);
        }
    }

    TEST(BrutalActionTiming, KeepsEscapeImmediateAndFinishesOnTime)
    {
        for (const float length : { .5f, .875f, 1.375f, 2.f })
        {
            for (unsigned rank = 0; rank < 6; ++rank)
            {
                ActionTiming clock(length, rank, 6);
                float elapsed = 0.f;
                float clip = 0.f;
                for (int frame = 0; elapsed < length; ++frame)
                {
                    const float dt = frame % 2 == 0 ? 1.f / 120 : 1.f / 30;
                    EXPECT_FLOAT_EQ(clock.advance(0.f), 1.f);
                    const float speed = clock.advance(dt);
                    EXPECT_GE(speed, .6999f);
                    EXPECT_LE(speed, 1.3001f);
                    elapsed += dt;
                    clip += dt * speed;
                    EXPECT_GE(clip, elapsed - 1e-5f);
                    EXPECT_LE(clip, elapsed + .09001f);
                    if (elapsed < length - 1e-5f)
                    {
                        EXPECT_LT(clip, length);
                    }
                }
                EXPECT_NEAR(clip, elapsed, 1e-5f);
                EXPECT_FALSE(clock.active());
                EXPECT_FLOAT_EQ(clock.advance(.01f), 1.f);
            }
        }
    }

    TEST(BrutalGroupCombat, OnlyOneKickCanStartThroughContactAndRetraction)
    {
        MWMechanics::BrutalNpcCombat::State player;
        EXPECT_FALSE(player.kickInProgress(10.));
        player.mLastIncomingKick = 10.;
        EXPECT_TRUE(player.kickInProgress(10.));
        EXPECT_TRUE(player.kickInProgress(10.5));
        EXPECT_TRUE(player.kickInProgress(10.89));
        EXPECT_FALSE(player.kickInProgress(10.91));
        EXPECT_FALSE(player.kickInProgress(1.));
        EXPECT_FALSE(MWMechanics::BrutalNpcCombat::State{}.kickInProgress(10.));
    }
}
