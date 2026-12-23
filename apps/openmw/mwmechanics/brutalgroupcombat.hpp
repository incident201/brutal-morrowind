#ifndef OPENMW_MWMECHANICS_BRUTALGROUPCOMBAT_H
#define OPENMW_MWMECHANICS_BRUTALGROUPCOMBAT_H

#include <algorithm>
#include <bitset>

namespace MWMechanics
{
    enum class BrutalNpcAction
    {
        None,
        DodgeLeft,
        DodgeRight,
        DodgeBackSmall,
        DodgeBackMedium,
        DodgeStrikeLeft,
        DodgeStrikeRight,
        ShieldBash,
        MeleeKick,
        BlockAttack,
        AttackRight,
        AttackFast,
        AttackForward,
        AttackLong,
        AttackJump,
        WeaponCheck,
        WeaponCounter,
        KickSwing,
        RetreatThrust,
        Shove,
        ShoulderBash,
        Count
    };
}

namespace MWMechanics::BrutalNpcCombat
{
    struct Group
    {
        unsigned rank = 0;
        unsigned count = 1;
        BrutalNpcAction previous = BrutalNpcAction::None;
        std::bitset<static_cast<unsigned>(BrutalNpcAction::Count)> recent;

        void observe(BrutalNpcAction action, double age, bool before)
        {
            ++count;
            rank += before;
            if (age >= 0. && age <= .35 && action != BrutalNpcAction::None)
                recent.set(static_cast<unsigned>(action));
        }

        // Scale the existing lottery only after equipment, floor and cooldown
        // checks. Even a repeated move remains available in a tight space.
        float weight(BrutalNpcAction action) const
        {
            if (count < 2 || action == BrutalNpcAction::None)
                return 1.f;
            const float repeat = action == previous ? .4f : 1.f;
            return recent.test(static_cast<unsigned>(action)) ? .12f * repeat : repeat;
        }
    };

    // Vary the windup and recovery of a committed action together. Animation
    // events and authored movement both follow this same monotonic clock.
    class ActionTiming
    {
        float mDuration = 0.f;
        float mLead = 0.f;
        float mElapsed = 0.f;

        float offset(float time) const
        {
            const float u = std::min(time / mDuration, 1.f);
            return 4.f * mLead * u * (1.f - u);
        }

    public:
        ActionTiming() = default;
        ActionTiming(float duration, unsigned rank, unsigned count)
        {
            if (count < 2 || rank >= count || !(duration > 0.f))
                return;
            // Put neighbours at opposite ends of the interval. No actor
            // waits to respond or trails the original motion. Limit the
            // instantaneous change of speed to 30% even on short clips.
            const unsigned slot = rank % 2 == 0 ? rank / 2 : count - 1 - rank / 2;
            mDuration = duration;
            mLead = std::min(.09f, .075f * duration) * slot / (count - 1);
        }

        bool active() const { return mLead > 0.f && mElapsed < mDuration; }

        float advance(float dt)
        {
            if (!active() || !(dt > 0.f))
                return 1.f;
            const float prior = offset(mElapsed);
            mElapsed += dt;
            return 1.f + (offset(mElapsed) - prior) / dt;
        }
    };
}

#endif
