#ifndef OPENMW_MWMECHANICS_DIFFICULTYSCALING_H
#define OPENMW_MWMECHANICS_DIFFICULTYSCALING_H

#include <algorithm>

namespace MWWorld
{
    class Ptr;
}

namespace MWMechanics::BrutalDifficulty
{
    // Brutal Morrowind replaces Morrowind's extreme +-6x vanilla difficulty curve
    // (fDifficultyMult = 5) with an asymmetric action-combat curve on [-100, +100]:
    // - Negative difficulty (-100..0) offers only a subtle cushion so the player
    //   cannot trivialize combat or bypass stagger, blocking, and wounded states.
    // - Positive difficulty (0..+100) ramps challenge clearly across incoming/outgoing
    //   damage, offensive magic, and NPC combat sharpness without 6x one-shots.
    constexpr int MinDifficulty = -100;
    constexpr int MaxDifficulty = 100;

    constexpr float EasyPlayerOutgoingBonus = 0.15f;     // D = -100 -> 1.15x player damage
    constexpr float EasyPlayerIncomingReduction = 0.20f; // D = -100 -> 0.80x incoming damage
    constexpr float HardPlayerOutgoingReduction = 0.25f; // D = +100 -> 0.75x player damage
    constexpr float HardPlayerIncomingBonus = 1.25f;     // D = +100 -> 2.25x incoming damage

    constexpr float EasyAiReactivityReduction = 0.08f;      // D = -100 -> 0.92x reaction chances
    constexpr float HardAiReactivityBonus = 0.25f;          // D = +100 -> 1.25x reaction chances
    constexpr float EasyAiChargeThresholdBonus = 0.06f;     // D = -100 -> 1.06x hold read time
    constexpr float HardAiChargeThresholdReduction = 0.18f; // D = +100 -> 0.82x hold read time
    constexpr float EasyAiAttackCadenceBonus = 0.08f;       // D = -100 -> 1.08x attack pauses
    constexpr float HardAiAttackCadenceReduction = 0.22f;   // D = +100 -> 0.78x attack pauses
    constexpr float EasyAiCooldownBonus = 0.08f;            // D = -100 -> 1.08x guard/dodge CDs
    constexpr float HardAiCooldownReduction = 0.20f;        // D = +100 -> 0.80x guard/dodge CDs
    constexpr float EasyAiStaminaRegenReduction = 0.05f;    // D = -100 -> 0.95x NPC combat regen
    constexpr float HardAiStaminaRegenBonus = 0.15f;        // D = +100 -> 1.15x NPC combat regen

    inline float clampedTerm(int difficulty)
    {
        return 0.01f * static_cast<float>(std::clamp(difficulty, MinDifficulty, MaxDifficulty));
    }

    inline float damageMultiplierForTerm(float term, bool attackerIsPlayer, bool victimIsPlayer)
    {
        if (attackerIsPlayer == victimIsPlayer)
            return 1.f;
        if (victimIsPlayer)
            return term >= 0.f ? (1.f + HardPlayerIncomingBonus * term) : (1.f + EasyPlayerIncomingReduction * term);
        return term >= 0.f ? (1.f - HardPlayerOutgoingReduction * term) : (1.f - EasyPlayerOutgoingBonus * term);
    }

    float currentTerm();
    float damageMultiplier(bool attackerIsPlayer, bool victimIsPlayer);
    float aiReactivityScale();
    float aiChargeThresholdScale();
    float aiAttackCadenceScale();
    float aiGuardCooldownScale();
    float aiStaminaRegenScale();
}

namespace MWMechanics::BrutalTtk
{
    constexpr float MinMult = 0.1f;
    constexpr float MaxMult = 10.f;
    constexpr float BossHealthThreshold = 1000.f;

    // Ephemeral runtime configuration synced from external TTK mod settings via Lua.
    // Never persisted into saves; inactive by default with zero gameplay effect.
    struct Config
    {
        bool active = false;
        bool health = true;
        bool fatigue = true;
        bool exemptFall = true;
        bool minDamage = false;
        bool bossHandling = false;
        bool debug = false;
        float playerMult = 3.f;
        float npcMult = 3.f;
        float creatureMult = 3.f;
        float bossMult = 3.f;
    };

    void setConfig(const Config& cfg);
    Config getConfig();
    float healthMultiplier(const MWWorld::Ptr& victim);
    float scaleHealthDamage(float damage, const MWWorld::Ptr& victim, bool isFall = false);
}

/// Scales damage dealt to an actor based on difficulty setting
float scaleDamage(float damage, const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim);

#endif
