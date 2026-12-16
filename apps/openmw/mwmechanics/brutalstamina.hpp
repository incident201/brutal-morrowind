#ifndef OPENMW_MWMECHANICS_BRUTALSTAMINA_H
#define OPENMW_MWMECHANICS_BRUTALSTAMINA_H

#include <algorithm>

namespace MWMechanics::BrutalStamina
{
    constexpr double RecoveryDelay = .35;
    constexpr double SeriesWindow = 1.5;
    constexpr float PlayerRegenFraction = 1.56f / 18.f;
    constexpr double ExhaustionReserve = .20;
    constexpr float ExhaustedDamageMultiplier = .25f;
    constexpr float JumpBaseFraction = .5f / 9.f;
    // Adaptive NPC combat stamina: slower regen and longer impact pauses than the player
    // so sustained pressure still breaks guards, while preventing 30-second vanilla stalls.
    constexpr float NpcRegenFraction = 0.052f;
    constexpr double NpcAttackRecoveryDelay = 0.60;
    constexpr double NpcBlockHitRecoveryDelay = 0.75;
    constexpr double NpcGuardBreakRecoveryDelay = 1.10;
    constexpr float NpcGuardHoldRegenBase = 0.22f;
    constexpr float NpcGuardHoldRegenBlockDiv = 1000.f;
    constexpr float NpcHeavyShieldBlockFraction = 4.5f / 9.f;
    constexpr float NpcLightBlockFraction = .8f / 9.f;
    constexpr float NpcHeavyBlockSkillFloor = 0.82f;
    constexpr float PlayerHeavyBlockedFraction = 2.f / 9.f;
    constexpr float NpcChargeGuardMinStaminaFraction = 0.22f;

    // Runtime only: an interrupted action or a saved game never owns an attack queue.
    struct State
    {
        double mRecoveryUntil = 0.;
        double mLastBlockedFastAt = -1e9;
        double mLastMeleeAt = -1e9;
        double mLastSwingAt = -1e9;
        double mLastJumpAt = -1e9;
        int mBlockedFastSeries = 0;
        int mFastSeries = 0;
        float mSwingCost = 0.f; // Current stroke's ordinary fee, replaced by a guard fee on contact.
        bool mExhausted = false;
        bool mGrabAttempted = false; // One opportunity shared by the player's opponents until actual recovery.
        bool mGuardCostPaid = false; // Reset for each independent native melee stroke.
        bool mExhaustedStrike = false; // Snapshot before this stroke spends fatigue; shared by sweep contacts.
    };

    inline bool exhausted(const State& state, float current, float maximum)
    {
        const float reserve = static_cast<float>(std::max(0.f, maximum) * ExhaustionReserve);
        return current <= 0.f || (state.mExhausted && current < reserve);
    }

    inline bool updateExhaustion(State& state, float current, float maximum)
    {
        state.mExhausted = exhausted(state, current, maximum);
        if (!state.mExhausted)
            state.mGrabAttempted = false;
        return state.mExhausted;
    }

    inline void beginStrike(State& state, bool weak)
    {
        state.mGuardCostPaid = false;
        state.mSwingCost = 0.f;
        state.mExhaustedStrike = weak;
        // A strong snapshot also ends a recovered episode before its cost
        // can take the reserve below 20% again without reaching zero.
        state.mExhausted = weak;
        if (!weak)
            state.mGrabAttempted = false;
    }

    inline float blockSkillMultiplier(float skill)
    {
        return 1.25f - .005f * std::clamp(skill, 0.f, 100.f);
    }

    inline float npcHeavyShieldBlockMultiplier(float skill)
    {
        return std::max(NpcHeavyBlockSkillFloor, blockSkillMultiplier(skill));
    }

    inline float npcGuardHoldRegenMultiplier(float blockSkill)
    {
        return NpcGuardHoldRegenBase + std::clamp(blockSkill, 0.f, 100.f) / NpcGuardHoldRegenBlockDiv;
    }

    inline void delayNpcRecovery(State& state, double now, double delay)
    {
        state.mRecoveryUntil = std::max(state.mRecoveryUntil, now + delay);
    }

    inline float jumpFraction(float acrobatics, float normalizedEncumbrance)
    {
        const float acroMult = 1.25f - .005f * std::clamp(acrobatics, 0.f, 100.f);
        const float encMult = 1.f + .5f * std::clamp(normalizedEncumbrance, 0.f, 1.f);
        return JumpBaseFraction * acroMult * encMult;
    }

    inline float blockedFastFraction(State& state, double now)
    {
        state.mBlockedFastSeries = now - std::max(state.mLastBlockedFastAt, state.mLastMeleeAt) <= SeriesWindow
            ? std::min(6, state.mBlockedFastSeries + 1) : 1;
        state.mLastBlockedFastAt = now;
        return std::clamp(.05f * (state.mBlockedFastSeries - 1), .05f, .25f);
    }

    inline float ordinarySwingFraction(State& state, float weight, bool fast, float strength, double now)
    {
        if (now - std::max(state.mLastSwingAt, state.mLastMeleeAt) > SeriesWindow)
            state.mFastSeries = 0;
        state.mLastSwingAt = now;
        const float base = std::clamp(.012f + .0006f * std::max(0.f, weight), .015f, .04f);
        float multiplier;
        if (fast)
        {
            // The first four quick strokes share the base price. Switching
            // hands, targets or attack directions cannot reset the series.
            state.mFastSeries = std::min(12, state.mFastSeries + 1);
            multiplier = std::min(1.6f, 1.f + .08f * std::max(0, state.mFastSeries - 4));
        }
        else
            multiplier = 1.f + .75f * std::clamp(strength, 0.f, 1.f);
        // Includes charges: any ordinary swing stays below the cheapest 5% guard contact.
        return std::min(.045f, base * multiplier);
    }

    inline float guardTopUp(const State& state, float guardCost)
    {
        return std::max(0.f, guardCost - state.mSwingCost);
    }

    // Integrate only the portion of this frame after the recovery delay expires.
    inline float recoveryDuration(State& state, bool attacking, double now, float duration)
    {
        // A defender lowering its shield must not reset the attacker's series
        // while that attacker continues swinging. Only a real pause resets it.
        if (now - std::max(state.mLastBlockedFastAt, state.mLastMeleeAt) > SeriesWindow)
            state.mBlockedFastSeries = 0;
        if (now - std::max(state.mLastSwingAt, state.mLastMeleeAt) > SeriesWindow)
            state.mFastSeries = 0;
        if (attacking)
        {
            state.mLastMeleeAt = now;
            state.mRecoveryUntil = now + RecoveryDelay;
            return 0.f;
        }
        return static_cast<float>(std::clamp(now - state.mRecoveryUntil, 0., static_cast<double>(duration)));
    }
}

#endif
