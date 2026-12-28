#ifndef OPENMW_MWMECHANICS_SWORDCLINCH_H
#define OPENMW_MWMECHANICS_SWORDCLINCH_H

namespace MWWorld
{
    class Ptr;
}

namespace MWMechanics
{
    class CreatureStats;

    namespace Clinch
    {
        bool canEngage(const MWWorld::Ptr& player, const CreatureStats& playerStats, const CreatureStats& opponentStats,
            double now);

        // A fast attack or the weak opening cut of a rush can have nominally full strength.
        constexpr bool isCharged(float strength, float comboMultiplier, bool fast)
        {
            return strength >= .8f && comboMultiplier >= 1.f && !fast;
        }

        bool canClash(const CreatureStats& attacker, const CreatureStats& victim, bool playerAttacking, float strength);

        constexpr float disarmChance(float advantage, bool wounded, bool shield)
        {
            if (shield || advantage > 20.f)
                return 0.f;
            if (wounded)
                return .30f;
            return advantage > -10.f ? .10f : .20f;
        }
    }
}

#endif
