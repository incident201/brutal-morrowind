#include <gtest/gtest.h>

#include <limits>
#include <memory>

#include <apps/openmw/mwbase/environment.hpp>
#include <apps/openmw/mwclass/npc.hpp>
#include <apps/openmw/mwmechanics/creaturestats.hpp>
#include <apps/openmw/mwmechanics/swordclinch.hpp>
#include <apps/openmw/mwrender/npcanimation.hpp>
#include <apps/openmw/mwworld/esmstore.hpp>
#include <apps/openmw/mwworld/livecellref.hpp>
#include <apps/openmw/mwworld/worldimp.hpp>

#include <components/esm3/aisequence.hpp>
#include <components/esm3/loadnpc.hpp>

namespace
{
    namespace Clinch = MWMechanics::Clinch;

    TEST(BrutalSwordClinch, OnlyAnEnemyOfThePlayerCanClaimThePair)
    {
        MWBase::Environment env;
        MWWorld::World world{ nullptr, -1, {}, {} };
        env.setWorld(world);
        env.setESMStore(world.getStore());
        MWClass::Npc::registerSelf();
        ESM::NPC npc;
        npc.blank();
        ESM::CellRef ref;
        ref.blank();
        ref.mRefNum = { 1, -1 };
        MWWorld::LiveCellRef<ESM::NPC> live(ref, &npc);
        const MWWorld::Ptr player(&live);
        MWMechanics::CreatureStats playerStats, guard;
        ASSERT_FALSE(Clinch::canEngage(player, playerStats, guard, 0.));

        ESM::AiSequence::AiSequence packages;
        const auto addTarget = [&](ESM::RefNum target) {
            auto combat = std::make_unique<ESM::AiSequence::AiCombat>();
            combat->mTargetActor = target;
            packages.mPackages.push_back({ ESM::AiSequence::Ai_Combat, std::move(combat) });
            guard.getAiSequence().readState(packages);
        };
        addTarget({ 2, -1 });
        ASSERT_TRUE(guard.getAiSequence().isInCombat());
        EXPECT_FALSE(Clinch::canEngage(player, playerStats, guard, 0.));
        addTarget(ref.mRefNum);
        EXPECT_TRUE(Clinch::canEngage(player, playerStats, guard, 0.));
        playerStats.mBrutalClinchCooldownUntil = 1.;
        EXPECT_FALSE(Clinch::canEngage(player, playerStats, guard, .5));
        guard.mBrutalClinchCooldownUntil = 2.;
        EXPECT_FALSE(Clinch::canEngage(player, playerStats, guard, 1.));
        EXPECT_TRUE(Clinch::canEngage(player, playerStats, guard, 2.));
    }

    TEST(BrutalSwordClinch, BothSwingsRequireAChargedStrike)
    {
        EXPECT_TRUE(Clinch::isCharged(.8f, 1.f, false));
        EXPECT_FALSE(Clinch::isCharged(.79f, 1.f, false));
        EXPECT_FALSE(Clinch::isCharged(1.f, 1.f, true));
        EXPECT_FALSE(Clinch::isCharged(1.f, .5f / 1.5f, false));
    }

    TEST(BrutalSwordClinch, SlideAndArmedAdrenalineExcludeBothAttackDirections)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        env.setESMStore(store);
        MWMechanics::CreatureStats player, enemy;
        const auto checkBoth = [&](bool allowed) {
            EXPECT_EQ(Clinch::canClash(player, enemy, true, 1.f), allowed);
            EXPECT_EQ(Clinch::canClash(enemy, player, false, 1.f), allowed);
        };
        checkBoth(true);
        player.mBrutalSlidePhase = 2;
        checkBoth(false);
        player.mBrutalSlidePhase = 0;
        player.mBrutalSlideAttack = true;
        checkBoth(false);
        player.mBrutalSlideAttack = false;
        player.mPowerStrike.token = "armed";
        player.mBrutalOffhandStrike = true;
        checkBoth(false);
        player.mPowerStrike = {};
        checkBoth(true);
    }

    TEST(BrutalSwordClinch, PoweredFollowThroughOnlyExcludesTheSameStroke)
    {
        MWBase::Environment env;
        MWWorld::ESMStore store;
        env.setESMStore(store);
        MWMechanics::CreatureStats player, enemy;
        player.mBrutalMeleeStrokeId = player.mBrutalPoweredStrokeId = 12;
        EXPECT_FALSE(Clinch::canClash(player, enemy, true, 1.f));
        ++player.mBrutalMeleeStrokeId;
        EXPECT_TRUE(Clinch::canClash(player, enemy, true, 1.f));
        player.mBrutalComboMultiplier = .5f / 1.5f;
        EXPECT_FALSE(Clinch::canClash(player, enemy, true, 1.f));
    }

    TEST(BrutalSwordClinch, DisarmBandsIncludeTheExactBoundariesAndRespectShields)
    {
        for (const bool wounded : { false, true })
        {
            EXPECT_FLOAT_EQ(Clinch::disarmChance(20.01f, wounded, false), 0.f);
            EXPECT_FLOAT_EQ(Clinch::disarmChance(20.f, wounded, false), wounded ? .3f : .1f);
            EXPECT_FLOAT_EQ(Clinch::disarmChance(-9.99f, wounded, false), wounded ? .3f : .1f);
            EXPECT_FLOAT_EQ(Clinch::disarmChance(-10.f, wounded, false), wounded ? .3f : .2f);
            EXPECT_FLOAT_EQ(Clinch::disarmChance(-100.f, wounded, true), 0.f);
        }
    }

    TEST(BrutalSwordClinch, SparksRequireCurrentBladeContact)
    {
        MWRender::NpcAnimation::SwordClinchGeometry geometry;
        geometry.playerContact.set(10, 20, 30);
        geometry.opponentContact.set(14, 24, 32);
        EXPECT_FALSE(geometry.contact());
        geometry.active = true;
        for (float gap : { 6.01f, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN() })
        {
            geometry.finalGap = gap;
            EXPECT_FALSE(geometry.contact());
        }
        geometry.finalGap = 6.f;
        ASSERT_TRUE(geometry.contact());
        EXPECT_EQ(*geometry.contact(), osg::Vec3f(12, 22, 31));
    }
}
