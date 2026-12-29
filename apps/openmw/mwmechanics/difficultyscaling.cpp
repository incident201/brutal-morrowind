#include "difficultyscaling.hpp"

#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/ptr.hpp"

#include "actorutil.hpp"
#include "creaturestats.hpp"

#include <cmath>

namespace MWMechanics::BrutalDifficulty
{
    float currentTerm()
    {
        if (!Settings::game().mBrutalEnabled)
            return 0.f;
        return clampedTerm(Settings::game().mDifficulty);
    }

    float damageMultiplier(bool attackerIsPlayer, bool victimIsPlayer)
    {
        return damageMultiplierForTerm(currentTerm(), attackerIsPlayer, victimIsPlayer);
    }

    float aiReactivityScale()
    {
        const float t = currentTerm();
        return t >= 0.f ? (1.f + HardAiReactivityBonus * t) : (1.f + EasyAiReactivityReduction * t);
    }

    float aiChargeThresholdScale()
    {
        const float t = currentTerm();
        return t >= 0.f ? (1.f - HardAiChargeThresholdReduction * t) : (1.f - EasyAiChargeThresholdBonus * t);
    }

    float aiAttackCadenceScale()
    {
        const float t = currentTerm();
        return t >= 0.f ? (1.f - HardAiAttackCadenceReduction * t) : (1.f - EasyAiAttackCadenceBonus * t);
    }

    float aiGuardCooldownScale()
    {
        const float t = currentTerm();
        return t >= 0.f ? (1.f - HardAiCooldownReduction * t) : (1.f - EasyAiCooldownBonus * t);
    }

    float aiStaminaRegenScale()
    {
        const float t = currentTerm();
        return t >= 0.f ? (1.f + HardAiStaminaRegenBonus * t) : (1.f + EasyAiStaminaRegenReduction * t);
    }
}

namespace MWMechanics::BrutalTtk
{
    namespace
    {
        Config sConfig;

        float clampMult(float value)
        {
            return std::isfinite(value) ? std::clamp(value, MinMult, MaxMult) : 1.f;
        }
    }

    void setConfig(const Config& cfg)
    {
        sConfig = cfg;
        sConfig.playerMult = clampMult(cfg.playerMult);
        sConfig.npcMult = clampMult(cfg.npcMult);
        sConfig.creatureMult = clampMult(cfg.creatureMult);
        sConfig.bossMult = clampMult(cfg.bossMult);
    }

    Config getConfig()
    {
        return sConfig;
    }

    float healthMultiplier(const MWWorld::Ptr& victim)
    {
        if (!Settings::game().mBrutalEnabled || !sConfig.active || !sConfig.health)
            return 1.f;
        if (victim.isEmpty() || !victim.getClass().isActor())
            return 1.f;
        if (victim == MWMechanics::getPlayer())
            return sConfig.playerMult;
        if (sConfig.bossHandling
            && victim.getClass().getCreatureStats(victim).getHealth().getBase() >= BossHealthThreshold)
            return sConfig.bossMult;
        if (victim.getClass().isNpc())
            return sConfig.npcMult;
        return sConfig.creatureMult;
    }

    float scaleHealthDamage(float damage, const MWWorld::Ptr& victim, bool isFall)
    {
        if (damage <= 0.f || (isFall && sConfig.exemptFall))
            return damage;
        const float mult = healthMultiplier(victim);
        return mult == 1.f ? damage : damage * mult;
    }
}

float scaleDamage(float damage, const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim)
{
    const MWWorld::Ptr& player = MWMechanics::getPlayer();
    if (Settings::game().mBrutalEnabled)
        return damage * MWMechanics::BrutalDifficulty::damageMultiplier(attacker == player, victim == player);

    static const float fDifficultyMult
        = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>().find("fDifficultyMult")->mValue.getFloat();

    const float difficultyTerm = 0.01f * Settings::game().mDifficulty;

    float x = 0;
    if (victim == player)
    {
        if (difficultyTerm > 0)
            x = fDifficultyMult * difficultyTerm;
        else
            x = difficultyTerm / fDifficultyMult;
    }
    else if (attacker == player)
    {
        if (difficultyTerm > 0)
            x = -difficultyTerm / fDifficultyMult;
        else
            x = fDifficultyMult * (-difficultyTerm);
    }

    damage *= 1 + x;
    return damage;
}
