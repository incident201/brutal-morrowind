
#include "combat.hpp"
#include "swordclinch.hpp"
#include "weapontype.hpp"
#include "wristcontact.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <set>
#include <span>
#include <sstream>
#include <vector>

#include <components/debug/debuglog.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/rng.hpp>
#include <components/misc/strings/lower.hpp>
#include <components/settings/values.hpp>

#include <components/sceneutil/positionattitudetransform.hpp>

#include <components/esm3/loadench.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadsoun.hpp>

#include "../mwmechanics/brutaloptions.hpp"
#include "../mwbase/dialoguemanager.hpp"
#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/scriptmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwrender/renderingmanager.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/globals.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/worldmodel.hpp"

#include "actorutil.hpp"
#include "brutalgroupcombat.hpp"
#include "difficultyscaling.hpp"
#include "movement.hpp"
#include "npcpairedcombat.hpp"
#include "npcstats.hpp"
#include "pathfinding.hpp"
#include "playergrab.hpp"
#include "spellcasting.hpp"
#include "spellresistance.hpp"
#include "spellutil.hpp"

namespace
{
    float signedAngleRadians(const osg::Vec3f& v1, const osg::Vec3f& v2, const osg::Vec3f& normal)
    {
        return std::atan2(normal * (v1 ^ v2), v1 * v2);
    }
}

namespace MWMechanics
{
    namespace
    {
        bool isBelowWoundedThreshold(const MWWorld::Ptr& actor)
        {
            if (actor.isEmpty() || !actor.getClass().isActor())
                return false;
            const CreatureStats& stats = actor.getClass().getCreatureStats(actor);
            if (stats.isDead())
                return false;
            const float health = stats.getHealth().getCurrent();
            const float maximum = stats.getHealth().getModified();
            return maximum > 0.f && health > 0.f
                && health < Settings::game().mBrutalNpcWoundedHealthFraction * maximum;
        }
    }

    bool isBrutalWoundedNpc(const MWWorld::Ptr& actor)
    {
        if (actor.isEmpty() || !actor.getClass().isNpc() || actor == getPlayer())
            return false;
        const auto& stats = actor.getClass().getCreatureStats(actor);
        return (stats.mWristWound.active() && !stats.isDead())
            || (Settings::game().mBrutalWoundedNpcs && isBelowWoundedThreshold(actor));
    }

    bool isPairedHitProtected(const MWWorld::Ptr& actor)
    {
        if (actor.isEmpty() || !actor.getClass().isNpc())
            return false;
        const auto& stats = actor.getClass().getCreatureStats(actor);
        // A grab leaves the attacker vulnerable, including during the lift.
        return stats.isHeldByNpc() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
    }

    void recordBrutalNpcHealthLoss(const MWWorld::Ptr& actor, float previousHealth)
    {
        const auto& game = Settings::game();
        if (!game.mBrutalNpcFlee || actor == getPlayer() || !actor.getClass().isNpc())
            return;
        auto& stats = actor.getClass().getCreatureStats(actor);
        const auto& health = stats.getHealth();
        const float current = health.getCurrent();
        if (stats.isDead() || !stats.getAiSequence().isInCombat() || current <= 0.f || current >= previousHealth
            || current >= game.mBrutalNpcFleeHealthFraction * health.getModified())
            return;
        const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
        if (now >= stats.mBrutalFleeUntil)
            stats.mBrutalFleeUntil = now + game.mBrutalNpcFleeTime;
    }

    bool canCompressLethalMagic(const MWWorld::Ptr& target)
    {
        if (!Settings::game().mBrutalRagdoll || target.isEmpty() || !target.isInCell() || !target.getClass().isActor())
            return false;
        if (target == getPlayer())
            return false;
        if (target.getType() != ESM::REC_NPC_ && !MWPhysics::findCreatureRig(target))
            return false;
        const auto& stats = target.getClass().getCreatureStats(target);
        if (stats.isDead() || stats.mBrutalBackstabVictim || stats.mBrutalAdrenalineFinisherVictim
            || isPairedHitProtected(target))
            return false;
        const ESM::RefId& script = target.getClass().getScript(target);
        if (!script.empty()
            && MWBase::Environment::get().getScriptManager()->protectsHealthThresholds(
                script, target.getCellRef().getRefId()))
            return false;
        return true;
    }

    bool isHealthDamageMagicEffect(ESM::RefId effectId)
    {
        return effectId == ESM::MagicEffect::FireDamage
            || effectId == ESM::MagicEffect::ShockDamage
            || effectId == ESM::MagicEffect::FrostDamage
            || effectId == ESM::MagicEffect::DamageHealth
            || effectId == ESM::MagicEffect::Poison
            || effectId == ESM::MagicEffect::AbsorbHealth
            || effectId == ESM::MagicEffect::DrainHealth
            || effectId == ESM::MagicEffect::SunDamage;
    }

    bool isWeaknessMagicEffect(ESM::RefId effectId)
    {
        return effectId == ESM::MagicEffect::WeaknessToMagicka
            || effectId == ESM::MagicEffect::WeaknessToFire
            || effectId == ESM::MagicEffect::WeaknessToFrost
            || effectId == ESM::MagicEffect::WeaknessToShock
            || effectId == ESM::MagicEffect::WeaknessToPoison;
    }

    void attributeLethalMagicKill(
        const MWWorld::Ptr& victim, const MWWorld::Ptr& fallbackAttacker, bool exactAttacker)
    {
        if (victim.isEmpty() || !victim.getClass().isActor())
            return;
        if (exactAttacker && !fallbackAttacker.isEmpty() && fallbackAttacker.getClass().isActor())
        {
            if (fallbackAttacker.getClass().isNpc() && fallbackAttacker.getClass().getNpcStats(fallbackAttacker).isWerewolf())
                fallbackAttacker.getClass().getNpcStats(fallbackAttacker).addWerewolfKill();
            MWBase::Environment::get().getMechanicsManager()->actorKilled(victim, fallbackAttacker);
            return;
        }
        const auto& stats = victim.getClass().getCreatureStats(victim);
        const MWWorld::Ptr player = getPlayer();
        std::set<MWWorld::Ptr> playerFollowers;
        MWBase::Environment::get().getMechanicsManager()->getActorsSidingWith(player, playerFollowers);

        bool credited = false;
        for (const ActiveSpells::ActiveSpellParams& spell : stats.getActiveSpells())
        {
            const MWWorld::Ptr caster = MWBase::Environment::get().getWorldModel()->getPtr(spell.getCaster());
            if (caster.isEmpty())
                continue;
            bool hasDamage = false;
            for (const auto& effect : spell.getEffects())
            {
                if (!(effect.mFlags & ESM::ActiveEffect::Flag_Invalid) && effect.mMagnitude > 0.f
                    && isHealthDamageMagicEffect(effect.mEffectId))
                {
                    hasDamage = true;
                    break;
                }
            }
            if (!hasDamage)
                continue;
            if (caster == player || playerFollowers.find(caster) != playerFollowers.end())
            {
                if (caster.getClass().isNpc() && caster.getClass().getNpcStats(caster).isWerewolf())
                    caster.getClass().getNpcStats(caster).addWerewolfKill();
                MWBase::Environment::get().getMechanicsManager()->actorKilled(victim, player);
                credited = true;
                break;
            }
        }
        if (!credited && !fallbackAttacker.isEmpty() && fallbackAttacker.getClass().isActor())
        {
            if (fallbackAttacker.getClass().isNpc() && fallbackAttacker.getClass().getNpcStats(fallbackAttacker).isWerewolf())
                fallbackAttacker.getClass().getNpcStats(fallbackAttacker).addWerewolfKill();
            MWBase::Environment::get().getMechanicsManager()->actorKilled(victim, fallbackAttacker);
        }
    }

    bool isAppliedLethalMagicEffect(std::int32_t flags)
    {
        return (flags & ESM::ActiveEffect::Flag_Applied) != 0
            && (flags & ESM::ActiveEffect::Flag_Invalid) == 0;
    }

    bool shouldScaleLethalMagicDamage(ESM::RefId effectId, bool affectsBaseValues)
    {
        return !affectsBaseValues || effectId == ESM::MagicEffect::AbsorbHealth;
    }

    namespace
    {
        float computeSunDamageScale(const MWWorld::Ptr& actor)
        {
            if (!actor.isInCell() || !(actor.getCell()->isExterior() || actor.getCell()->isQuasiExterior()))
                return 0.f;
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const float sunRisen = world->getSunPercentage();
            static const float fMagicSunBlockedMult
                = world->getStore().get<ESM::GameSetting>().find("fMagicSunBlockedMult")->mValue.getFloat();
            return std::clamp(
                std::max(world->getSunVisibility() * sunRisen, fMagicSunBlockedMult * sunRisen), 0.f, 1.f);
        }

        struct LethalMagicAbsorbEntry
        {
            float mRate = 0.f; // negative HP/s
            float mEnd = 0.f;
            ESM::RefNum mCaster;
        };

        struct ActiveLethalMagicTimeline
        {
            std::vector<std::pair<float, float>> mRates; // { rate (HP/s), endSeconds }
            std::vector<std::pair<float, float>> mSteps; // { timeSeconds, deltaHp }
            std::vector<LethalMagicAbsorbEntry> mAbsorbs;
            bool mHasDamage = false;
            bool mHasNonPoisonDamage = false;
            bool mHasExplosiveElement = false;
        };

        template <typename SkipSpellPred>
        bool collectActiveLethalMagicTimeline(const MWWorld::Ptr& target, const CreatureStats& stats,
            float windowSeconds, float sunDamageScale, bool scaleDamageEnabled, ActiveLethalMagicTimeline& out,
            SkipSpellPred&& skipSpell)
        {
            for (const ActiveSpells::ActiveSpellParams& spell : stats.getActiveSpells())
            {
                if (skipSpell(spell))
                    continue;
                const bool isTemporary = spell.hasFlag(ESM::ActiveSpells::Flag_Temporary);
                const bool affectsBase = spell.hasFlag(ESM::ActiveSpells::Flag_AffectsBaseValues);
                const MWWorld::Ptr spellCaster = spell.getCaster().isSet()
                    ? MWBase::Environment::get().getWorldModel()->getPtr(spell.getCaster())
                    : MWWorld::Ptr();
                const bool canScaleCaster
                    = scaleDamageEnabled && !spellCaster.isEmpty() && spellCaster != target
                    && spellCaster.getClass().isActor();

                for (const ESM::ActiveEffect& effect : spell.getEffects())
                {
                    if (!isAppliedLethalMagicEffect(effect.mFlags))
                        continue;
                    // Expiring Fortify Health changes both current and maximum health.
                    // Let the native stat lifecycle resolve this boundary before predicting.
                    if (effect.mEffectId == ESM::MagicEffect::FortifyHealth && isTemporary
                        && effect.mMagnitude > 0.f && effect.mTimeLeft > 0.f && effect.mTimeLeft < windowSeconds)
                        return false;
                    if (effect.mEffectId == ESM::MagicEffect::DrainHealth)
                    {
                        if (isTemporary && effect.mTimeLeft > 0.f && effect.mTimeLeft < windowSeconds
                            && effect.mMagnitude > 0.f)
                            out.mSteps.emplace_back(effect.mTimeLeft, effect.mMagnitude);
                        continue;
                    }
                    if (isTemporary && (effect.mDuration == 0.f || effect.mTimeLeft <= 0.f))
                        continue;

                    const float end = isTemporary ? std::min(effect.mTimeLeft, windowSeconds) : windowSeconds;
                    if (end <= 0.f)
                        continue;

                    // Native periodic effects re-roll each tick. A mean roll is not
                    // proof of a lethal future: use the weakest damage / strongest heal.
                    const float magnitude = effect.mEffectId == ESM::MagicEffect::RestoreHealth
                        ? effect.mMaxMagnitude : effect.mMinMagnitude;
                    if (magnitude <= 0.f)
                        continue;

                    if (effect.mEffectId == ESM::MagicEffect::RestoreHealth)
                    {
                        out.mRates.emplace_back(magnitude, end);
                        continue;
                    }

                    float dmgRate = 0.f;
                    float absorbHealRate = 0.f;
                    if (effect.mEffectId == ESM::MagicEffect::FireDamage
                        || effect.mEffectId == ESM::MagicEffect::ShockDamage
                        || effect.mEffectId == ESM::MagicEffect::FrostDamage
                        || effect.mEffectId == ESM::MagicEffect::DamageHealth
                        || effect.mEffectId == ESM::MagicEffect::Poison
                        || effect.mEffectId == ESM::MagicEffect::AbsorbHealth)
                    {
                        const bool scale = canScaleCaster
                            && shouldScaleLethalMagicDamage(effect.mEffectId, affectsBase);
                        dmgRate = scale ? scaleDamage(magnitude, spellCaster, target) : magnitude;
                        absorbHealRate = dmgRate;
                        if (scaleDamageEnabled && shouldScaleLethalMagicDamage(effect.mEffectId, affectsBase))
                            dmgRate = BrutalTtk::scaleHealthDamage(dmgRate, target);
                    }
                    else if (effect.mEffectId == ESM::MagicEffect::SunDamage)
                    {
                        dmgRate = magnitude * sunDamageScale;
                        if (scaleDamageEnabled)
                            dmgRate = BrutalTtk::scaleHealthDamage(dmgRate, target);
                    }
                    if (dmgRate <= 0.f)
                        continue;

                    out.mHasDamage = true;
                    if (effect.mEffectId == ESM::MagicEffect::FireDamage
                        || effect.mEffectId == ESM::MagicEffect::ShockDamage)
                        out.mHasExplosiveElement = true;
                    if (effect.mEffectId != ESM::MagicEffect::Poison)
                        out.mHasNonPoisonDamage = true;

                    out.mRates.emplace_back(-dmgRate, end);
                    if (effect.mEffectId == ESM::MagicEffect::AbsorbHealth && spell.getCaster().isSet())
                        out.mAbsorbs.push_back({ -absorbHealRate, end, spell.getCaster() });
                }
            }
            return true;
        }
    }

    // Piecewise-linear HP integrator shared by compressLethalMagicDamage and isChargedMeleeAttackLethal.
    // Returns the earliest time in [0, windowSeconds] at which HP drops below 1.0, or -1.f if non-lethal.
    float integrateLethalMagicTimeline(float startHp, float maxHp, float windowSeconds,
        std::span<const std::pair<float, float>> rates, std::span<const std::pair<float, float>> steps)
    {
        if (windowSeconds <= 0.f || startHp <= 0.f)
            return -1.f;
        if (startHp < 1.f)
            return 0.f;

        std::vector<float> times;
        times.reserve(2 + rates.size() + steps.size());
        times.push_back(0.f);
        times.push_back(windowSeconds);
        for (const auto& [rate, end] : rates)
            if (end > 0.f && end < windowSeconds)
                times.push_back(end);
        for (const auto& [time, delta] : steps)
            if (time > 0.f && time < windowSeconds)
                times.push_back(time);

        std::sort(times.begin(), times.end());
        times.erase(std::unique(times.begin(), times.end(), [](float a, float b) { return std::abs(a - b) < 1e-4f; }),
            times.end());

        float hp = startHp;
        for (std::size_t i = 0; i + 1 < times.size(); ++i)
        {
            const float t0 = times[i];
            const float t1 = times[i + 1];
            const float dt = t1 - t0;
            if (dt <= 0.f)
                continue;

            // Apply any DrainHealth expirations occurring at t0 before advancing through (t0, t1).
            for (const auto& [time, delta] : steps)
            {
                if (std::abs(time - t0) < 1e-4f)
                    hp = std::min(maxHp, hp + delta);
            }

            const float mid = 0.5f * (t0 + t1);
            float netRate = 0.f;
            for (const auto& [rate, end] : rates)
            {
                if (mid < end)
                    netRate += rate;
            }
            // OpenMW kills actors as soon as current health drops below 1.0.
            if (netRate < 0.f && hp + netRate * dt < 1.f)
                return t0 + std::max(0.f, (hp - 1.f) / (-netRate));
            hp = std::min(maxHp, hp + netRate * dt);
        }
        return -1.f;
    }

    BrutalLethalMagicResult compressLethalMagicDamage(
        const MWWorld::Ptr& target, float windowSeconds, const MWWorld::Ptr& fallbackAttacker)
    {
        BrutalLethalMagicResult result;
        if (windowSeconds <= 0.f || !canCompressLethalMagic(target))
            return result;

        auto& stats = target.getClass().getCreatureStats(target);
        const float healthBefore = stats.getHealth().getCurrent();
        if (healthBefore <= 0.f)
            return result;
        const float maxHealth = std::max(healthBefore, stats.getHealth().getModified());

        ActiveLethalMagicTimeline timeline;
        const float sunDamageScale = computeSunDamageScale(target);
        if (!collectActiveLethalMagicTimeline(target, stats, windowSeconds, sunDamageScale, true, timeline,
                [](const ActiveSpells::ActiveSpellParams&) { return false; })
            || !timeline.mHasDamage)
            return result;

        const float deathTime
            = integrateLethalMagicTimeline(healthBefore, maxHealth, windowSeconds, timeline.mRates, timeline.mSteps);
        if (deathTime < 0.f)
            return result;

        // Compressing a later death must not turn an already-expired Soultrap
        // into a successful trap merely because the visible death happens now.
        for (const auto& spell : stats.getActiveSpells())
            if (spell.hasFlag(ESM::ActiveSpells::Flag_Temporary))
                for (const auto& effect : spell.getEffects())
                    if (effect.mEffectId == ESM::MagicEffect::Soultrap
                        && !(effect.mFlags & ESM::ActiveEffect::Flag_Invalid) && effect.mMagnitude > 0.f
                        && effect.mTimeLeft > 0.f && effect.mTimeLeft <= deathTime)
                        return result;

        // Credit AbsorbHealth casters for the compressed damage up to deathTime.
        for (const LethalMagicAbsorbEntry& entry : timeline.mAbsorbs)
        {
            const float activeDt = std::min(entry.mEnd, deathTime);
            const float heal = (-entry.mRate) * activeDt;
            if (heal <= 0.f)
                continue;
            const MWWorld::Ptr caster = MWBase::Environment::get().getWorldModel()->getPtr(entry.mCaster);
            if (!caster.isEmpty() && caster.getClass().isActor()
                && !caster.getClass().getCreatureStats(caster).isDead())
            {
                auto& casterStats = caster.getClass().getCreatureStats(caster);
                auto casterHealth = casterStats.getHealth();
                casterHealth.setCurrent(casterHealth.getCurrent() + heal);
                casterStats.setHealth(casterHealth);
            }
        }

        auto health = stats.getHealth();
        health.setCurrent(0.f);
        stats.setHealth(health);

        attributeLethalMagicKill(target, fallbackAttacker);

        result.mKilled = true;
        result.mDamageDealt = healthBefore;
        result.mExplosiveElement = timeline.mHasExplosiveElement;
        result.mPoisonOnly = !timeline.mHasNonPoisonDamage;
        return result;
    }

    bool isChargedMeleeAttackLethal(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim,
        const MWWorld::Ptr& weapon, int attackType, float magicWindowSeconds)
    {
        if (attacker.isEmpty() || victim.isEmpty() || weapon.isEmpty() || !victim.getClass().isActor()
            || weapon.getType() != ESM::Weapon::sRecordId)
            return false;

        const auto& victimStats = victim.getClass().getCreatureStats(victim);
        const float currentHealth = victimStats.getHealth().getCurrent();
        if (victimStats.isDead() || currentHealth <= 0.f)
            return false;

        MWBase::World* world = MWBase::Environment::get().getWorld();
        if (victim == getPlayer() && world->getGodModeState())
            return false;

        const float maxHealth = std::max(currentHealth, victimStats.getHealth().getModified());
        const auto& settings = Settings::game();
        const auto& gmst = world->getStore().get<ESM::GameSetting>();

        // 1. Predict physical damage of the full-strength charged melee attack.
        const auto& weaponData = weapon.get<ESM::Weapon>()->mBase->mData;
        const unsigned char* attackRange = nullptr;
        if (attackType == ESM::Weapon::AT_Chop)
            attackRange = weaponData.mChop.data();
        else if (attackType == ESM::Weapon::AT_Slash)
            attackRange = weaponData.mSlash.data();
        else if (attackType == ESM::Weapon::AT_Thrust)
            attackRange = weaponData.mThrust.data();

        float physicalDamage = attackRange ? static_cast<float>(attackRange[1]) : 0.f;
        adjustWeaponDamage(physicalDamage, weapon, attacker);
        if (isNormalWeapon(weapon))
        {
            const MagicEffects& effects = victimStats.getMagicEffects();
            const float resistance = effects.getOrDefault(ESM::MagicEffect::ResistNormalWeapons).getMagnitude() / 100.f;
            const float weakness = effects.getOrDefault(ESM::MagicEffect::WeaknessToNormalWeapons).getMagnitude() / 100.f;
            physicalDamage *= 1.f - std::min(1.f, resistance - weakness);
        }
        applyWerewolfDamageMult(victim, weapon, physicalDamage);
        if (isBrutalMeleeExhausted(attacker))
            physicalDamage *= BrutalStamina::ExhaustedDamageMultiplier;
        if (victimStats.getKnockedDown())
            physicalDamage *= gmst.find("fCombatKODamageMult")->mValue.getFloat();
        physicalDamage = std::max(0.f, physicalDamage);

        // Mirror Lua omw/combat/local.lua armor and difficulty adjustments plus Brutal skill scaling.
        if (physicalDamage > 0.f)
        {
            const float armor = std::max(0.f, victim.getClass().getArmorRating(victim, false));
            const float minMult = gmst.find("fCombatArmorMinMult")->mValue.getFloat();
            const float armorMult = std::max(physicalDamage / (physicalDamage + armor), minMult);
            physicalDamage = std::max(physicalDamage * armorMult, 1.f);
            physicalDamage = scaleDamage(physicalDamage, attacker, victim);

            if (settings.mBrutalEnabled && settings.mMeleeContactAlwaysHits && attacker == getPlayer())
            {
                const ESM::RefId skillId = weapon.getClass().getEquipmentSkill(weapon);
                if (!skillId.empty())
                {
                    const float skill = std::clamp(attacker.getClass().getSkill(attacker, skillId), 0.f, 100.f);
                    float skillMult = 1.f;
                    if (skill <= 50.f)
                    {
                        const float t = skill / 50.f;
                        skillMult = 0.30f + 0.30f * t + 0.40f * t * t;
                    }
                    else
                    {
                        const float t = (skill - 50.f) / 50.f;
                        skillMult = 1.f + 0.20f * (2.f * t - t * t);
                    }
                    physicalDamage *= skillMult;
                }
            }
            if (settings.mBrutalEnabled)
            {
                const float ttkMult = BrutalTtk::healthMultiplier(victim);
                if (ttkMult != 1.f)
                {
                    physicalDamage *= ttkMult;
                    if (BrutalTtk::getConfig().minDamage && physicalDamage > 0.f && physicalDamage < 1.f)
                        physicalDamage = 1.f;
                }
            }
        }

        // OpenMW kills actors as soon as current health drops below 1.0.
        float hpAtZero = currentHealth - physicalDamage;
        if (hpAtZero < 1.f)
            return true;

        if (magicWindowSeconds <= 0.f)
            return false;

        // 2. Include on-strike weapon enchantment damage (instant + conservative DoT within magicWindowSeconds)
        //    alongside active health effects on the victim, mirroring compressLethalMagicDamage.
        const float sunDamageScale = computeSunDamageScale(victim);

        const ESM::Enchantment* enchantment = nullptr;
        const ESM::RefId enchantmentId = weapon.getClass().getEnchantment(weapon);
        if (!enchantmentId.empty())
        {
            if (const ESM::Enchantment* candidate
                = world->getStore().get<ESM::Enchantment>().search(enchantmentId))
            {
                if (candidate->mData.mType == ESM::Enchantment::WhenStrikes)
                {
                    const bool godmode = attacker == getPlayer() && world->getGodModeState();
                    float charge = weapon.getCellRef().getEnchantmentCharge();
                    if (charge == -1.f)
                        charge = static_cast<float>(getEnchantmentCharge(*candidate));
                    const int castCost = getEffectiveEnchantmentCastCost(*candidate, attacker);
                    if (godmode || charge >= static_cast<float>(castCost))
                        enchantment = candidate;
                }
            }
        }

        const ESM::RefId weaponRefId = weapon.getCellRef().getRefId();
        const ESM::RefNum attackerRefNum = attacker.getCellRef().getRefNum();
        const ESM::RefNum weaponRefNum = weapon.getCellRef().getRefNum();
        const auto replacesActiveSpell = [&](const ActiveSpells::ActiveSpellParams& spell) {
            // A fresh non-stackable strike from the same weapon refreshes its own active enchantment.
            return enchantment && !spell.hasFlag(ESM::ActiveSpells::Flag_Stackable)
                && spell.getSourceSpellId() == weaponRefId && spell.getCaster() == attackerRefNum
                && spell.getItem() == weaponRefNum;
        };

        ActiveLethalMagicTimeline timeline;
        if (enchantment)
        {
            const auto& mgefStore = world->getStore().get<ESM::MagicEffect>();
            MagicEffects effectiveEffects = victimStats.getMagicEffects();
            // Remove Weakness effects belonging to the non-stackable active spell that this
            // fresh strike will replace, so re-striking with the same weapon never double-counts Weakness.
            for (const ActiveSpells::ActiveSpellParams& spell : victimStats.getActiveSpells())
            {
                if (!replacesActiveSpell(spell))
                    continue;
                for (const ESM::ActiveEffect& effect : spell.getEffects())
                {
                    if (isAppliedLethalMagicEffect(effect.mFlags) && effect.mMagnitude > 0.f
                        && isWeaknessMagicEffect(effect.mEffectId))
                        effectiveEffects.add(EffectKey(effect.mEffectId), EffectParam(-effect.mMagnitude));
                }
            }
            const bool victimHasReflect = effectiveEffects.getOrDefault(ESM::MagicEffect::Reflect).getMagnitude() > 0.f;
            const bool victimHasAbsorb
                = effectiveEffects.getOrDefault(ESM::MagicEffect::SpellAbsorption).getMagnitude() > 0.f;
            const float willpower = victimStats.getAttribute(ESM::Attribute::Willpower).getModified();
            const float luck = victimStats.getAttribute(ESM::Attribute::Luck).getModified();
            const float resistRollCap = (willpower + 0.1f * luck) * victimStats.getFatigueTerm() * 0.5f;

            auto conservativeMultiplier = [&](ESM::RefId effectId, const ESM::MagicEffect* magicEffect) -> float {
                if (!magicEffect)
                    return 0.f;
                if (victimHasAbsorb)
                    return 0.f;
                if (victimHasReflect && !(magicEffect->mData.mFlags & ESM::MagicEffect::Unreflectable))
                    return 0.f;
                if (ESM::MagicEffect::getResistanceEffect(effectId).empty())
                    return 1.f;
                const float baseResist = getEffectResistanceAttribute(effectId, &effectiveEffects);
                const float worstExtraResist = resistRollCap > 0.f ? 1.f : 0.f;
                const float maxResist = std::min(baseResist + worstExtraResist, 100.f);
                return std::max(0.f, 1.f - maxResist / 100.f);
            };

            for (const ESM::IndexedENAMstruct& enam : enchantment->mEffects.mList)
            {
                if (enam.mData.mRange != ESM::RT_Touch && enam.mData.mRange != ESM::RT_Target)
                    continue;
                const ESM::MagicEffect* magicEffect = mgefStore.search(enam.mData.mEffectID);
                if (!magicEffect)
                    continue;

                const ESM::RefId effectId = enam.mData.mEffectID;
                const bool hasDuration = !(magicEffect->mData.mFlags & ESM::MagicEffect::NoDuration);
                const float duration = hasDuration ? static_cast<float>(enam.mData.mDuration) : 1.f;

                if (effectId == ESM::MagicEffect::FortifyHealth)
                    return false;

                if (effectId == ESM::MagicEffect::RestoreHealth)
                {
                    const float healMax = static_cast<float>(enam.mData.mMagnMax);
                    if (healMax <= 0.f)
                        continue;
                    if (duration == 0.f)
                        hpAtZero = std::min(maxHealth, hpAtZero + healMax);
                    else
                        timeline.mRates.emplace_back(healMax, std::min(duration, magicWindowSeconds));
                    continue;
                }

                // ActiveSpells applies effects sequentially in list order, so an earlier
                // Weakness effect in the same enchantment amplifies later damage effects.
                if (isWeaknessMagicEffect(effectId))
                {
                    const float resistMult = conservativeMultiplier(effectId, magicEffect);
                    const float weakMin = static_cast<float>(enam.mData.mMagnMin) * resistMult;
                    if (weakMin > 0.f)
                        effectiveEffects.add(EffectKey(effectId), EffectParam(weakMin));
                    continue;
                }

                if (!isHealthDamageMagicEffect(effectId))
                    continue;

                const float resistMult = conservativeMultiplier(effectId, magicEffect);
                if (resistMult <= 0.f)
                    continue;

                if (effectId == ESM::MagicEffect::DrainHealth)
                {
                    const float drainMin = static_cast<float>(enam.mData.mMagnMin) * resistMult;
                    if (drainMin <= 0.f)
                        continue;
                    hpAtZero -= drainMin;
                    if (duration < magicWindowSeconds)
                        timeline.mSteps.emplace_back(duration, drainMin);
                    continue;
                }

                float dmg = static_cast<float>(enam.mData.mMagnMin) * resistMult;
                if (effectId == ESM::MagicEffect::SunDamage)
                    dmg *= sunDamageScale;
                else if (settings.mBrutalEnabled && attacker != victim)
                    dmg = scaleDamage(dmg, attacker, victim);
                if (settings.mBrutalEnabled)
                    dmg = BrutalTtk::scaleHealthDamage(dmg, victim);
                if (dmg <= 0.f)
                    continue;

                if (duration == 0.f)
                {
                    hpAtZero -= dmg;
                }
                else
                {
                    timeline.mHasDamage = true;
                    timeline.mRates.emplace_back(-dmg, std::min(duration, magicWindowSeconds));
                }
            }
        }

        // Physical damage plus instant on-strike effects (including Drain Health) kill at t = 0.
        if (hpAtZero < 1.f)
            return true;

        // Avoid compressing future DoT ticks on actors whose script guards health thresholds.
        const ESM::RefId& script = victim.getClass().getScript(victim);
        if (!script.empty()
            && MWBase::Environment::get().getScriptManager()->protectsHealthThresholds(
                script, victim.getCellRef().getRefId()))
            return false;

        if (!collectActiveLethalMagicTimeline(victim, victimStats, magicWindowSeconds, sunDamageScale,
                settings.mBrutalEnabled, timeline, replacesActiveSpell)
            || !timeline.mHasDamage)
            return false;

        return integrateLethalMagicTimeline(hpAtZero, maxHealth, magicWindowSeconds, timeline.mRates, timeline.mSteps)
            >= 0.f;
    }

    void startMagicLethalRagdoll(const MWWorld::Ptr& target, const osg::Vec3f& velocity, const osg::Vec3f& hitPoint)
    {
        if (!Settings::game().mBrutalRagdoll || target.isEmpty() || target == getPlayer() || !target.isInCell()
            || !target.getClass().isActor() || !target.getClass().getCreatureStats(target).isDead())
            return;
        if (target.getType() != ESM::REC_NPC_ && !MWPhysics::findCreatureRig(target))
            return;
        try
        {
            auto world = MWBase::Environment::get().getWorld();
            world->startNpcRagdoll(target, velocity, hitPoint);
        }
        catch (const std::exception& error)
        {
            Log(Debug::Warning) << "Immediate lethal magic ragdoll unavailable: " << error.what();
        }
    }

    bool applyOnStrikeEnchantment(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& object,
        const osg::Vec3f& hitPosition, const bool fromProjectile, const bool deferLethalForHitAction)
    {
        const ESM::RefId enchantmentName = !object.isEmpty() ? object.getClass().getEnchantment(object) : ESM::RefId();
        if (!enchantmentName.empty())
        {
            const ESM::Enchantment* enchantment
                = MWBase::Environment::get().getESMStore()->get<ESM::Enchantment>().find(enchantmentName);
            if (enchantment->mData.mType == ESM::Enchantment::WhenStrikes)
            {
                const bool aliveBefore = !victim.isEmpty() && victim.getClass().isActor()
                    && !victim.getClass().getCreatureStats(victim).isDead();
                MWMechanics::CastSpell cast(attacker, victim, fromProjectile);
                cast.mHitPosition = hitPosition;
                cast.mDeferLethalToWeaponHit = deferLethalForHitAction;
                cast.cast(object, false);
                // Apply magic effects directly instead of waiting a frame to allow soul trap to work on one-hit kills
                if (!victim.isEmpty() && victim.getClass().isActor())
                {
                    const bool defer = deferLethalForHitAction && canCompressLethalMagic(victim);
                    struct DeferGuard
                    {
                        CreatureStats* mStats = nullptr;
                        ~DeferGuard()
                        {
                            if (mStats)
                                mStats->mBrutalDeferOnStrikeLethal = false;
                        }
                    } guard;
                    if (defer)
                    {
                        auto& victimStats = victim.getClass().getCreatureStats(victim);
                        victimStats.mBrutalDeferOnStrikeLethal = true;
                        if (!victimStats.mBrutalDeferredOnStrikeKill)
                            victimStats.mBrutalDeferredOnStrikeAttacker = MWWorld::SafePtr(attacker);
                        guard.mStats = &victimStats;
                    }
                    MWBase::Environment::get().getMechanicsManager()->updateMagicEffects(victim);
                    if (deferLethalForHitAction && !defer && aliveBefore
                        && victim.getClass().getCreatureStats(victim).isDead())
                    {
                        // Non-compressed targets retain native damage ticks,
                        // including real instant deaths. weaponPrimary suppressed
                        // the spell launch, and a later HitAction sees a dead
                        // victim, so attach its weapon-sized impulse here once.
                        osg::Vec3f forward(0.f, 1.f, 0.f);
                        if (!attacker.isEmpty())
                        {
                            const osg::Vec3f delta = victim.getRefData().getPosition().asVec3()
                                - attacker.getRefData().getPosition().asVec3();
                            forward.set(delta.x(), delta.y(), 0.f);
                            if (forward.normalize() < 1e-3f)
                                forward.set(0.f, 1.f, 0.f);
                        }
                        startMagicLethalRagdoll(victim,
                            forward * 180.f + osg::Vec3f(0.f, 0.f, 60.f), hitPosition);
                    }
                }
                return true;
            }
        }
        return false;
    }

    namespace
    {
        // The player's held guard protects a frontal arc. The first-person guard is a
        // viewmodel in front of the camera, not a surface on the body's arm, so AI
        // contact rays met it only by chance.
        bool isInFrontalGuard(const MWWorld::Ptr& blocker, osg::Vec3f towardSource)
        {
            constexpr float frontalArcDegrees = 70.f;
            const osg::Vec3f forward = osg::Quat(blocker.getRefData().getPosition().rot[2], osg::Vec3f(0, 0, -1))
                * osg::Vec3f(0, 1, 0);
            towardSource.z() = 0.f;
            return towardSource.normalize() >= 1e-3f
                && towardSource * forward >= std::cos(osg::DegreesToRadians(frontalArcDegrees));
        }

        bool isInFrontalGuard(const MWWorld::Ptr& attacker, const MWWorld::Ptr& blocker)
        {
            return isInFrontalGuard(blocker,
                attacker.getRefData().getPosition().asVec3() - blocker.getRefData().getPosition().asVec3());
        }

        bool usesAdaptiveGuard(const MWWorld::Ptr& actor)
        {
            if (usesNpcMelee(actor))
                return true;
            if (actor.isEmpty() || !actor.getClass().isActor() || !actor.getClass().hasInventoryStore(actor))
                return false;
            const auto* anim = MWBase::Environment::get().getWorld()->getAnimation(actor);
            return anim && anim->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Guard);
        }

        bool hasAdaptiveGuardMesh(const MWWorld::Ptr& target)
        {
            if (target.isEmpty() || target == getPlayer() || !usesAdaptiveGuard(target)
                || !Settings::game().mDarkMessiahNpcCombat)
                return false;
            const auto& stats = target.getClass().getCreatureStats(target);
            if (stats.isDead() || (!(stats.mBrutalNpcGuardRequested && stats.mBrutalBlockRaised)
                    && !stats.mBrutalBlockAttackBracing))
                return false;
            const auto* npc = dynamic_cast<const MWRender::WeaponActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(target));
            return npc && npc->hasNpcGuardMeshForCombat();
        }

        bool isAdaptiveGuardSurface(const MWWorld::Ptr& target, int part)
        {
            if (!hasAdaptiveGuardMesh(target))
                return false;
            return part == (target.getClass().getCreatureStats(target).mBrutalParry
                    ? ESM::PRT_Weapon : ESM::PRT_Shield);
        }

        bool guardContactAuditEnabled()
        {
            static const bool enabled = [] {
                const char* flag = std::getenv("BRUTAL_GUARD_CONTACT_AUDIT");
                return flag && std::string_view(flag) == "1";
            }();
            return enabled;
        }

        void logNpcGuardContact(const MWWorld::Ptr& blocker, const osg::Vec3f& origin, const osg::Vec3f& end,
            const std::optional<MWRender::WeaponActorAnimation::NpcGuardMeshTrace>& contact, bool passiveShield = false)
        {
            if (!guardContactAuditEnabled())
                return;
            std::ostringstream data;
            data << std::setprecision(17) << "{\"time\":"
                 << MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime()
                 << ",\"valid\":" << (contact ? "true" : "false")
                 << ",\"passiveShield\":" << (passiveShield ? "true" : "false");
            const auto vector = [&](const char* name, const osg::Vec3f& value) {
                data << ",\"" << name << "\":[" << value.x() << ',' << value.y() << ',' << value.z() << ']';
            };
            vector("origin", origin);
            vector("end", end);
            if (contact)
            {
                data << ",\"frame\":" << contact->frame << ",\"gap\":";
                if (std::isfinite(contact->gap))
                    data << contact->gap;
                else
                    data << "null";
                data << ",\"hit\":" << (contact->hit ? "true" : "false");
                vector("point", contact->point);
            }
            if (const auto* base = blocker.getRefData().getBaseNode())
            {
                const auto worlds = base->getWorldMatrices();
                if (!worlds.empty())
                {
                    data << ",\"actorWorld\":[";
                    for (unsigned i = 0; i < 16; ++i)
                        data << (i ? "," : "") << worlds.front().ptr()[i];
                    data << ']';
                }
            }
            data << '}';
            Log(Debug::Info) << "BRUTAL_GUARD_CONTACT " << data.str();
        }

        void extendBrutalGuardBreak(
            CreatureStats& stats, double now, double brokenDuration, double cooldownDuration = -1.0)
        {
            if (stats.mBrutalAuditGuardHold)
                return;
            stats.mBrutalGuardBrokenUntil = std::max(stats.mBrutalGuardBrokenUntil, now + brokenDuration);
            if (cooldownDuration >= 0.0)
                stats.mBrutalGuardCooldownUntil = std::max(stats.mBrutalGuardCooldownUntil, now + cooldownDuration);
        }

        bool isShieldArmor(const MWWorld::ConstPtr& item)
        {
            return !item.isEmpty() && item.getType() == ESM::Armor::sRecordId
                && item.get<ESM::Armor>()->mBase->mData.mType == ESM::Armor::Shield;
        }

        void applyAdrenalineShieldStopImpact(
            const MWWorld::Ptr& blocker, const osg::Vec3f& away, float damage, bool damageShield, bool allowDisarm)
        {
            const auto world = MWBase::Environment::get().getWorld();
            bool disarmedOrBroken = false;
            if (damageShield && blocker.getClass().hasInventoryStore(blocker))
            {
                auto& inv = blocker.getClass().getInventoryStore(blocker);
                const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (shield != inv.end() && isShieldArmor(*shield))
                {
                    int shieldHealth = shield->getClass().getItemHealth(*shield);
                    shieldHealth -= std::min(shieldHealth, std::max(1, int(damage)));
                    shield->getCellRef().setCharge(shieldHealth);
                    if (shieldHealth == 0)
                    {
                        inv.unequipItem(*shield);
                        disarmedOrBroken = true;
                    }
                    else if (allowDisarm && Settings::game().mBrutalEquipmentPhysics)
                    {
                        const osg::Vec3f npcLeft(away.y(), -away.x(), 0.f);
                        disarmedOrBroken = world->disarmNpcShield(
                            blocker, away * 140.f + npcLeft * 210.f + osg::Vec3f(0, 0, 120.f));
                    }
                }
            }
            if (world->isOnGround(blocker))
                world->addActorExternalVelocity(blocker, away * (disarmedOrBroken ? 180.f : 135.f));
        }

        BrutalAdrenalineDisarmParams buildAdrenalineDisarmParams(const MWWorld::Ptr& attacker,
            const MWWorld::Ptr& blocker, const MWWorld::Ptr& weapon, bool shield, bool activeGuard,
            bool defenderTwoHanded)
        {
            BrutalAdrenalineDisarmParams params;
            params.mShield = shield;
            params.mActiveGuard = activeGuard;
            params.mDefenderTwoHanded = defenderTwoHanded;

            if (!weapon.isEmpty() && weapon.getType() == ESM::Weapon::sRecordId)
            {
                const ESM::RefId weaponSkill = weapon.getClass().getEquipmentSkill(weapon);
                params.mAttackerSkill = attacker.getClass().getSkill(attacker, weaponSkill);
                const auto* wt = getWeaponType(weapon.get<ESM::Weapon>()->mBase->mData.mType);
                params.mAttackerTwoHanded = wt && (wt->mFlags & ESM::WeaponType::TwoHanded) != 0;
                params.mAttackerLightWeapon = weaponSkill == ESM::Skill::ShortBlade;
            }
            else
            {
                params.mAttackerSkill = attacker.getClass().getSkill(attacker, ESM::Skill::HandToHand);
                params.mAttackerLightWeapon = true;
            }

            if (shield)
            {
                params.mDefenderSkill = blocker.getClass().getSkill(blocker, ESM::Skill::Block);
            }
            else if (blocker.getClass().hasInventoryStore(blocker))
            {
                const auto& inv = blocker.getClass().getInventoryStore(blocker);
                const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (right != inv.end() && right->getType() == ESM::Weapon::sRecordId)
                    params.mDefenderSkill
                        = blocker.getClass().getSkill(blocker, right->getClass().getEquipmentSkill(*right));
                else
                    params.mDefenderSkill = blocker.getClass().getSkill(blocker, ESM::Skill::Block);
            }
            else
            {
                params.mDefenderSkill = blocker.getClass().getSkill(blocker, ESM::Skill::Block);
            }

            const auto& attackerStats = attacker.getClass().getCreatureStats(attacker);
            const auto& blockerStats = blocker.getClass().getCreatureStats(blocker);
            params.mAttackerStrength = attackerStats.getAttribute(ESM::Attribute::Strength).getModified();
            params.mDefenderStrength = blockerStats.getAttribute(ESM::Attribute::Strength).getModified();

            const auto& fatigue = blockerStats.getFatigue();
            params.mDefenderFatigueRatio = fatigue.getModified() > 0.f
                ? std::clamp(fatigue.getCurrent() / fatigue.getModified(), 0.f, 1.f)
                : 0.f;
            const auto& hp = blockerStats.getHealth();
            params.mDefenderHealthRatio
                = hp.getModified() > 0.f ? std::clamp(hp.getCurrent() / hp.getModified(), 0.f, 1.f) : 0.f;
            return params;
        }

        void openBrutalGuard(const MWWorld::Ptr& blocker)
        {
            auto& stats = blocker.getClass().getCreatureStats(blocker);
            if (stats.mBrutalAuditGuardHold)
                return;
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            const bool npcBlocker = blocker != getPlayer() && usesAdaptiveGuard(blocker);
            const double brokenDuration = npcBlocker ? 1.2 : 1.0;
            stats.mBrutalNpcGuardRequested = false;
            stats.mBrutalAdrenalineClashGuard = false;
            stats.mBrutalGuardUntil = 0.0;
            stats.mBrutalGuardBrokenUntil = std::max(stats.mBrutalGuardBrokenUntil, now + brokenDuration);
            stats.mBrutalGuardCooldownUntil = std::max(stats.mBrutalGuardCooldownUntil, now + brokenDuration);
            stats.mBrutalFastPressure = 0;
            stats.mBrutalParryResult = BrutalParry_Broken;
            if (npcBlocker)
            {
                stats.mBrutalGuardBreakRecoil = true;
                stats.mBrutalExternalControlLock = std::max(stats.mBrutalExternalControlLock, 2);
                BrutalStamina::delayNpcRecovery(stats.mBrutalStamina, now, BrutalStamina::NpcGuardBreakRecoveryDelay);
            }
        }

        constexpr float heavyBlockStaminaFraction = 2.f / 9.f;

        float blockStaminaCost(const DynamicStat<float>& fatigue, float fraction)
        {
            return std::max(0.f, fatigue.getBase()) * fraction;
        }

        bool brutalCombatStaminaEnabled()
        {
            const auto& game = Settings::game();
            return game.mBrutalStamina && game.mBrutalStaminaCombat;
        }

        float defenderBlockStaminaCost(
            const MWWorld::Ptr& blocker, float fraction, bool melee = true, bool heavy = false)
        {
            const auto& game = Settings::game();
            const bool npcBlocker = blocker != getPlayer() && usesAdaptiveGuard(blocker);
            const float blockSkill = blocker.getClass().getSkill(blocker, ESM::Skill::Block);
            if (game.mBrutalEnabled && brutalCombatStaminaEnabled() && melee && heavy && npcBlocker)
            {
                return blockStaminaCost(
                           blocker.getClass().getCreatureStats(blocker).getFatigue(),
                           BrutalStamina::NpcHeavyShieldBlockFraction)
                    * BrutalStamina::npcHeavyShieldBlockMultiplier(blockSkill);
            }
            float multiplier = game.mBrutalEnabled && brutalCombatStaminaEnabled()
                ? BrutalStamina::blockSkillMultiplier(blockSkill)
                : 1.f;
            if (game.mBrutalEnabled && melee && npcBlocker)
                multiplier *= .85f;
            return blockStaminaCost(blocker.getClass().getCreatureStats(blocker).getFatigue(), fraction) * multiplier;
        }

        bool canAbsorbChargedAttack(const MWWorld::Ptr& blocker)
        {
            if (!brutalCombatStaminaEnabled() || MWBase::Environment::get().getWorld()->getGodModeState())
                return true;
            return blocker.getClass().getCreatureStats(blocker).getFatigue().getCurrent()
                >= defenderBlockStaminaCost(blocker, heavyBlockStaminaFraction);
        }

        bool canAbsorbNpcChargedShield(const MWWorld::Ptr& blocker)
        {
            if (!brutalCombatStaminaEnabled())
                return false;
            return blocker.getClass().getCreatureStats(blocker).getFatigue().getCurrent()
                >= defenderBlockStaminaCost(blocker, BrutalStamina::NpcHeavyShieldBlockFraction, true, true);
        }

        // Count guard contacts with either set of fatigue rules.
        void recordBrutalGuardBlock(const MWWorld::Ptr& attacker, const MWWorld::Ptr& blocker)
        {
            auto& defender = blocker.getClass().getCreatureStats(blocker);
            ++defender.mBrutalGuardBlocks;
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            if (defender.mBrutalNpcGuardRequested)
                defender.mBrutalNpcCombat.mLastGuardContact = now;
            if (usesAdaptiveGuard(attacker) && attacker != getPlayer())
            {
                auto& stats = attacker.getClass().getCreatureStats(attacker);
                stats.mBrutalBlockedByTarget = now - stats.mBrutalLastBlockedByTargetAt <= 10.0
                    ? std::min(10, stats.mBrutalBlockedByTarget + 1) : 1;
                stats.mBrutalLastBlockedByTargetAt = now;
            }
        }

        // Impacts against a guard cost more to deliver than to absorb. Fractions of
        // maximum match the player's nine-unit stamina scale and do not favour a
        // particular race/level. Ordinary open hits and misses keep their old costs.
        void spendBrutalBlockStamina(
            const MWWorld::Ptr& attacker, const MWWorld::Ptr& blocker, bool heavy, bool timedParry = false,
            bool activeGuard = true)
        {
            recordBrutalGuardBlock(attacker, blocker);
            if (!brutalCombatStaminaEnabled())
                return;
            const auto spend = [](const MWWorld::Ptr& actor, float amount) {
                if (actor == getPlayer() && MWBase::Environment::get().getWorld()->getGodModeState())
                    return;
                auto& stats = actor.getClass().getCreatureStats(actor);
                auto fatigue = stats.getFatigue();
                fatigue.setCurrent(std::max(0.f, fatigue.getCurrent() - amount));
                stats.setFatigue(fatigue);
            };
            auto& attackerStats = attacker.getClass().getCreatureStats(attacker);
            auto& stamina = attackerStats.mBrutalStamina;
            const bool player = attacker == getPlayer();
            const bool progressive = player && Settings::game().mBrutalEnabled;
            const bool godmode = player && MWBase::Environment::get().getWorld()->getGodModeState();
            // An armed sweep can meet several guards in one stroke. Its
            // attacker pays once, while each contacted guard pays its own cost.
            const bool npcBlocker = blocker != getPlayer() && usesAdaptiveGuard(blocker);
            if (!progressive || !stamina.mGuardCostPaid)
            {
                float fraction = heavy ? 3.f / 9.f : 2.f / 9.f;
                if (heavy && progressive && activeGuard && npcBlocker)
                    fraction = BrutalStamina::PlayerHeavyBlockedFraction;
                else if (progressive && activeGuard && !heavy && !godmode)
                    fraction = BrutalStamina::blockedFastFraction(stamina,
                        MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime());
                const float guardCost = blockStaminaCost(attackerStats.getFatigue(), fraction);
                // The hit key already paid for this swing, even on a miss.
                // A guard replaces that fee; its existing price is the total.
                spend(attacker, progressive ? BrutalStamina::guardTopUp(stamina, guardCost) : guardCost);
                if (progressive)
                {
                    stamina.mGuardCostPaid = true;
                    if (!godmode && attackerStats.getFatigue().getCurrent() <= 0.f)
                        stamina.mExhausted = true;
                }
            }
            if (!timedParry && !isBrutalWeakMeleeStrike(attacker))
            {
                const float blockerFraction = heavy
                    ? (npcBlocker ? BrutalStamina::NpcHeavyShieldBlockFraction : heavyBlockStaminaFraction)
                    : (npcBlocker ? BrutalStamina::NpcLightBlockFraction : 1.f / 9.f);
                const float impact = attackerStats.mBrutalNpcLeapDrop ? 1.5f : 1.f;
                spend(blocker, impact * defenderBlockStaminaCost(blocker, blockerFraction, true, heavy));
                auto& blockerStats = blocker.getClass().getCreatureStats(blocker);
                if (npcBlocker)
                {
                    const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                    BrutalStamina::delayNpcRecovery(
                        blockerStats.mBrutalStamina, now, BrutalStamina::NpcBlockHitRecoveryDelay);
                    if (heavy)
                        blockerStats.mBrutalLastHeavyGuardHitAt = now;
                }
                if (blockerStats.getFatigue().getCurrent() <= 0.f)
                    openBrutalGuard(blocker);
            }
        }

        bool brutalGuardBreakingAttack(const MWWorld::Ptr& attacker, float strength)
        {
            if (isBrutalWeakMeleeStrike(attacker))
                return false;
            const auto& stats = attacker.getClass().getCreatureStats(attacker);
            return attacker == getPlayer() ? !stats.mBrutalFastStrike && strength >= .8f
                                          : stats.mBrutalGuardBreakingAttack;
        }

        bool hasNpcGuardImpact(const MWWorld::Ptr& attacker, const MWWorld::Ptr& blocker,
            const osg::Vec3f& hitPosition, int contactPart, WeaponGuardContact& guard,
            const MeleeSweepHitInfo* sweepInfo = nullptr)
        {
            if (sweepInfo && sweepInfo->mFromWeaponSweep)
            {
                if (!sweepInfo->mHitGuardSurface)
                    return false;
                if (guardContactAuditEnabled())
                {
                    const auto* animation = dynamic_cast<const MWRender::WeaponActorAnimation*>(
                        MWBase::Environment::get().getWorld()->getAnimation(blocker));
                    if (animation)
                    {
                        const auto origin = getMeleeAim(attacker).first;
                        const auto contact = animation->traceNpcGuardMeshForCombat(origin, hitPosition);
                        logNpcGuardContact(blocker, origin, hitPosition, contact);
                    }
                }
                if (blocker.getClass().getCreatureStats(blocker).mBrutalParry)
                {
                    ESM::RefId weaponId = sweepInfo->mGuardWeapon;
                    if (weaponId.empty() && blocker.getClass().hasInventoryStore(blocker))
                    {
                        const auto& inv = blocker.getClass().getInventoryStore(blocker);
                        const auto item = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                        if (item != inv.end() && item->getType() == ESM::Weapon::sRecordId)
                            weaponId = item->getCellRef().getRefId();
                    }
                    if (!weaponId.empty())
                        guard = { weaponId, hitPosition, sweepInfo->mGuardTexture };
                }
                return true;
            }
            // A vanilla blood position alone cannot authenticate a guard contact.
            if (!Settings::game().mBrutalMeleeGeometry && !isAdaptiveGuardSurface(blocker, contactPart))
                return false;
            const auto* animation = dynamic_cast<const MWRender::WeaponActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(blocker));
            if (!animation)
                return false;
            const auto origin = getMeleeAim(attacker).first;
            const auto contact = animation->traceNpcGuardMeshForCombat(origin, hitPosition);
            logNpcGuardContact(blocker, origin, hitPosition, contact);
            if (!contact || !std::isfinite(contact->gap) || contact->gap > sNpcGuardContactMargin)
                return false;
            if (blocker.getClass().getCreatureStats(blocker).mBrutalParry)
            {
                const auto& inv = blocker.getClass().getInventoryStore(blocker);
                const auto item = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (item != inv.end() && item->getType() == ESM::Weapon::sRecordId)
                    guard = { item->getCellRef().getRefId(), contact->point, contact->texture };
            }
            return true;
        }

        bool parryMeleeAttack(const MWWorld::Ptr& attacker, const MWWorld::Ptr& blocker, float damage,
            const osg::Vec3f& hitPosition, WeaponGuardContact& guard)
        {
            MWMechanics::CreatureStats& stats = blocker.getClass().getCreatureStats(blocker);
            if (!isInFrontalGuard(attacker, blocker))
            {
                stats.mBrutalParryResult = BrutalParry_Broken;
                return false; // The blow comes from outside the guard and lands.
            }
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            const float parryWindow = Settings::game().mDarkMessiahParryWindow.get();
            const double guardAge = now - stats.mBrutalBlockRaisedAt;
            const bool timed = guardAge <= parryWindow;
            constexpr float clinchWindowFraction = .7f;

            MWWorld::InventoryStore& inv = blocker.getClass().getInventoryStore(blocker);
            const auto parrying = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (parrying != inv.end())
            {
                MWWorld::Ptr parryWeapon = *parrying;
                MWMechanics::reduceWeaponCondition(damage, true, parryWeapon, blocker);
                if (parryWeapon.getType() == ESM::Weapon::sRecordId)
                    guard = { parryWeapon.getCellRef().getRefId(), hitPosition, {} };
            }
            const auto sounds = MWBase::Environment::get().getSoundManager();
            // Every deflection has a contact impact. The versus grind belongs to
            // a clinch that actually starts, rather than the wider timed-parry window.
            if (!sounds->playSound3D(blocker, ESM::RefId::stringRefId("Brutal Sword Contact"), 1.f, 1.f))
                sounds->playSound3D(blocker, ESM::RefId::stringRefId("Heavy Armor Hit"), 1.f, 1.f);
            // Creature melee sets include the parry reaction, but a paired
            // player clinch requires a real NPC and its scene animations.
            if (timed && usesNpcMelee(attacker)
                && (!attacker.getClass().isNpc() || guardAge > parryWindow * clinchWindowFraction
                    || !MWBase::Environment::get().getMechanicsManager()->requestSwordClinch(blocker, attacker)))
                attacker.getClass().getCreatureStats(attacker).mBrutalParried = true;
            stats.mBrutalParryResult = timed ? BrutalParry_Timed : BrutalParry_Parried;
            spendBrutalBlockStamina(attacker, blocker,
                attacker.getClass().getCreatureStats(attacker).mBrutalGuardBreakingAttack, timed);
            if (blocker == getPlayer())
                blocker.getClass().skillUsageSucceeded(blocker, ESM::Skill::Block, ESM::Skill::Block_Success);
            ++stats.mBrutalLastBlockSerial;
            return true;
        }
    }

    bool isMetalShieldName(std::string_view id, std::string_view model)
    {
        const std::string name = Misc::StringUtils::lowerCase(std::string(id) + " " + std::string(model));
        for (std::string_view skip : { "wood", "chitin", "bone", "glass", "crystal", "bamboo", "leather", "cloth",
                 "fur", "hide", "netch", "boiled", "studded", "dreugh" })
            if (name.find(skip) != std::string::npos)
                return false;
        for (std::string_view family : { "iron", "steel", "silver", "ebony", "dwemer", "dwarven", "dwrv", "daedric",
                 "adamantium", "orcish", "imperial", "templar", "dragonscale", "nordic", "indoril", "herhand",
                 "her_hand", "royal", "metal", "chain", "plate", "brass", "bronze" })
            if (name.find(family) != std::string::npos)
                return true;
        return false;
    }

    bool isMetalShield(const MWWorld::ConstPtr& shield)
    {
        if (shield.isEmpty() || shield.getType() != ESM::Armor::sRecordId)
            return false;
        const auto* armor = shield.get<ESM::Armor>()->mBase;
        return armor && isMetalShieldName(armor->mId.getRefIdString(), armor->mModel.getOriginal());
    }

    bool isMetalWeapon(const MWWorld::ConstPtr& weapon)
    {
        if (weapon.isEmpty() || weapon.getType() != ESM::Weapon::sRecordId)
            return false;
        const auto* w = weapon.get<ESM::Weapon>()->mBase;
        if (!w)
            return false;
        if (w->mData.mType == ESM::WeaponType::BluntTwoWide)
            return false;
        return isMetalShieldName(w->mId.getRefIdString(), w->mModel.getOriginal());
    }

    void spawnBrutalClashSparks(
        const osg::Vec3f& position, const osg::Vec3f& outward, std::string_view woundKind, float intensity)
    {
        const auto& game = Settings::game();
        if (!game.mBrutalEnabled || !game.mBrutalImpactEffects || !game.mBrutalSparkEffects)
            return;
        MWBase::Environment::get().getWorld()->spawnBrutalImpact(
            "sparks", position, outward, intensity, true, -1, woundKind);
    }

    bool blockVanillaMeleeAttack(const MWWorld::Ptr& attacker, const MWWorld::Ptr& blocker, const MWWorld::Ptr& weapon,
        float damage, float attackStrength)
    {
        if (!blocker.getClass().hasInventoryStore(blocker))
            return false;

        MWMechanics::CreatureStats& blockerStats = blocker.getClass().getCreatureStats(blocker);

        if (blockerStats.getDrawState() == DrawState::Spell
            || blockerStats.getKnockedDown() // Used for both knockout or knockdown
            || blockerStats.getHitRecovery() || blockerStats.isParalyzed())
            return false;

        if (!MWBase::Environment::get().getMechanicsManager()->isReadyToBlock(blocker))
            return false;

        MWWorld::InventoryStore& inv = blocker.getClass().getInventoryStore(blocker);
        MWWorld::ContainerStoreIterator shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (shield == inv.end() || !isShieldArmor(*shield))
            return false;

        if (!blocker.getRefData().getBaseNode())
            return false; // shouldn't happen

        float angleDegrees = osg::RadiansToDegrees(signedAngleRadians(
            (attacker.getRefData().getPosition().asVec3() - blocker.getRefData().getPosition().asVec3()),
            blocker.getRefData().getBaseNode()->getAttitude() * osg::Vec3f(0, 1, 0), osg::Vec3f(0, 0, 1)));

        const MWWorld::Store<ESM::GameSetting>& gmst
            = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        static const float fCombatBlockLeftAngle = gmst.find("fCombatBlockLeftAngle")->mValue.getFloat();
        if (angleDegrees < fCombatBlockLeftAngle)
            return false;
        static const float fCombatBlockRightAngle = gmst.find("fCombatBlockRightAngle")->mValue.getFloat();
        if (angleDegrees > fCombatBlockRightAngle)
            return false;

        MWMechanics::CreatureStats& attackerStats = attacker.getClass().getCreatureStats(attacker);

        float blockTerm = blocker.getClass().getSkill(blocker, ESM::Skill::Block)
            + 0.2f * blockerStats.getAttribute(ESM::Attribute::Agility).getModified()
            + 0.1f * blockerStats.getAttribute(ESM::Attribute::Luck).getModified();
        float enemySwing = attackStrength;
        static const float fSwingBlockMult = gmst.find("fSwingBlockMult")->mValue.getFloat();
        static const float fSwingBlockBase = gmst.find("fSwingBlockBase")->mValue.getFloat();
        float swingTerm = enemySwing * fSwingBlockMult + fSwingBlockBase;

        float blockerTerm = blockTerm * swingTerm;
        if (blocker.getClass().getMovementSettings(blocker).mPosition[1] <= 0)
        {
            static const float fBlockStillBonus = gmst.find("fBlockStillBonus")->mValue.getFloat();
            blockerTerm *= fBlockStillBonus;
        }
        blockerTerm *= blockerStats.getFatigueTerm();

        float attackerSkill = 0;
        if (weapon.isEmpty())
            attackerSkill = attacker.getClass().getSkill(attacker, ESM::Skill::HandToHand);
        else
            attackerSkill = attacker.getClass().getSkill(attacker, weapon.getClass().getEquipmentSkill(weapon));
        float attackerTerm = attackerSkill + 0.2f * attackerStats.getAttribute(ESM::Attribute::Agility).getModified()
            + 0.1f * attackerStats.getAttribute(ESM::Attribute::Luck).getModified();
        attackerTerm *= attackerStats.getFatigueTerm();

        static const int iBlockMaxChance = gmst.find("iBlockMaxChance")->mValue.getInteger();
        static const int iBlockMinChance = gmst.find("iBlockMinChance")->mValue.getInteger();
        int x = std::clamp(static_cast<int>(blockerTerm - attackerTerm), iBlockMinChance, iBlockMaxChance);

        auto& prng = MWBase::Environment::get().getWorld()->getPrng();
        if (Misc::Rng::roll0to99(prng) < x)
        {
            MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
            const ESM::RefId skill = shield->getClass().getEquipmentSkill(*shield);
            if (skill == ESM::Skill::LightArmor)
                sndMgr->playSound3D(blocker, ESM::RefId::stringRefId("Light Armor Hit"), 1.0f, 1.0f);
            else if (skill == ESM::Skill::MediumArmor)
                sndMgr->playSound3D(blocker, ESM::RefId::stringRefId("Medium Armor Hit"), 1.0f, 1.0f);
            else if (skill == ESM::Skill::HeavyArmor)
                sndMgr->playSound3D(blocker, ESM::RefId::stringRefId("Heavy Armor Hit"), 1.0f, 1.0f);

            // Reduce shield durability by incoming damage
            int shieldhealth = shield->getClass().getItemHealth(*shield);

            shieldhealth -= std::min(shieldhealth, int(damage));
            shield->getCellRef().setCharge(shieldhealth);
            if (shieldhealth == 0)
                inv.unequipItem(*shield);
            // Reduce blocker fatigue
            static const float fFatigueBlockBase = gmst.find("fFatigueBlockBase")->mValue.getFloat();
            static const float fFatigueBlockMult = gmst.find("fFatigueBlockMult")->mValue.getFloat();
            static const float fWeaponFatigueBlockMult = gmst.find("fWeaponFatigueBlockMult")->mValue.getFloat();
            MWMechanics::DynamicStat<float> fatigue = blockerStats.getFatigue();
            float normalizedEncumbrance = blocker.getClass().getNormalizedEncumbrance(blocker);
            normalizedEncumbrance = std::min(1.f, normalizedEncumbrance);
            float fatigueLoss = fFatigueBlockBase + normalizedEncumbrance * fFatigueBlockMult;
            if (!weapon.isEmpty())
                fatigueLoss += weapon.getClass().getWeight(weapon) * attackStrength * fWeaponFatigueBlockMult;
            if (attacker == getPlayer() && Settings::game().mBrutalEnabled && brutalCombatStaminaEnabled())
                spendBrutalBlockStamina(attacker, blocker, brutalGuardBreakingAttack(attacker, attackStrength), false, false);
            else
            {
                fatigue.setCurrent(fatigue.getCurrent() - fatigueLoss);
                blockerStats.setFatigue(fatigue);
            }

            blockerStats.setBlock(true);

            recordBrutalGuardBlock(attacker, blocker);
            if (blocker == getPlayer())
                blocker.getClass().skillUsageSucceeded(blocker, ESM::Skill::Block, ESM::Skill::Block_Success);

            ++blockerStats.mBrutalLastBlockSerial;
            return true;
        }
        return false;
    }

    bool isBrutalMeleeExhausted(const MWWorld::Ptr& actor)
    {
        const auto& game = Settings::game();
        if (actor != getPlayer() || !game.mBrutalEnabled || !game.mBrutalStamina
            || (!game.mBrutalStaminaCombat && !game.mBrutalStaminaSprint)
            || MWBase::Environment::get().getWorld()->getGodModeState())
            return false;
        const auto& stats = actor.getClass().getCreatureStats(actor);
        return BrutalStamina::exhausted(stats.mBrutalStamina, stats.getFatigue().getCurrent(), stats.getFatigue().getBase());
    }

    bool rollExhaustedPlayerGuardBreakerKnockdown(const MWWorld::Ptr& target)
    {
        constexpr float ExhaustedKnockdownChance = 0.50f;
        if (target != getPlayer() || !Settings::game().mBrutalRagdoll)
            return false;
        auto world = MWBase::Environment::get().getWorld();
        if (world->getGodModeState() || world->isSwimming(target) || world->isFlying(target))
            return false;
        if (!isBrutalMeleeExhausted(target))
            return false;
        return Misc::Rng::rollProbability(world->getPrng()) < ExhaustedKnockdownChance;
    }

    bool isBrutalWeakMeleeStrike(const MWWorld::Ptr& actor)
    {
        return actor == getPlayer() && Settings::game().mBrutalEnabled && brutalCombatStaminaEnabled()
            && !MWBase::Environment::get().getWorld()->getGodModeState()
            && actor.getClass().getCreatureStats(actor).mBrutalStamina.mExhaustedStrike;
    }

    bool isBrutalChargedAttack(const MWWorld::Ptr& attacker, float strength)
    {
        return brutalGuardBreakingAttack(attacker, strength);
    }

    bool Clinch::canClash(const CreatureStats& attacker, const CreatureStats& victim, bool playerAttacking, float strength)
    {
        // Paired animations clear an armed charge, including one preserved by an offhand strike.
        if (!attacker.mPowerStrike.token.empty() || !victim.mPowerStrike.token.empty())
            return false;
        // A powered follow-through retains the stroke ID but loses the primary hit's power flag.
        if (attacker.mBrutalPoweredStrokeId != 0 && attacker.mBrutalPoweredStrokeId == attacker.mBrutalMeleeStrokeId)
            return false;
        const auto& player = playerAttacking ? attacker : victim;
        // A slash begun during a slide can be released after the player has stood up.
        return player.mBrutalSlidePhase == 0 && !player.mBrutalSlideAttack
            && isCharged(strength, attacker.mBrutalComboMultiplier, playerAttacking && attacker.mBrutalFastStrike);
    }

    namespace
    {
        // Two charged swings meeting head-on start the existing sword clinch.
        bool tryChargedClash(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, float strength)
        {
            const MWWorld::Ptr player = getPlayer();
            if (attacker != player && victim != player)
                return false;
            const MWWorld::Ptr& npc = attacker == player ? victim : attacker;
            if (!npc.getClass().isNpc())
                return false;
            const auto& attackerStats = attacker.getClass().getCreatureStats(attacker);
            auto& victimStats = victim.getClass().getCreatureStats(victim);
            if (!Clinch::canClash(attackerStats, victimStats, attacker == player, strength)
                || isBrutalWeakMeleeStrike(attacker))
                return false;
            // The victim's swing has not landed: its exhaustion snapshot still describes the
            // previous strike, and a ready adrenaline charge is only consumed on contact.
            if (brutalCombatStaminaEnabled() && isBrutalMeleeExhausted(victim))
                return false;
            if (!isInFrontalGuard(attacker, victim) || !isInFrontalGuard(victim, attacker))
                return false;
            const auto mechanics = MWBase::Environment::get().getMechanicsManager();
            if (!mechanics->isBrutalChargedStrokeActive(victim))
                return false;
            // requestSwordClinch checks weapons, distance, stamina and cooldown.
            if (!mechanics->requestSwordClinch(player, npc))
                return false;
            Log(Debug::Info) << "BRUTAL_CHARGED_CLINCH started by charged clash: attacker="
                             << attacker.getCellRef().getRefId() << " victim=" << victim.getCellRef().getRefId()
                             << " attackerStrength=" << strength;
            // The sweep found a body, not the crossing of the blades. The paired pose supplies that contact.
            const auto sounds = MWBase::Environment::get().getSoundManager();
            if (!sounds->playSound3D(victim, ESM::RefId::stringRefId("Brutal Sword Contact"), 1.f, 1.f))
                sounds->playSound3D(victim, ESM::RefId::stringRefId("Heavy Armor Hit"), 1.f, 1.f);
            ++victimStats.mBrutalLastBlockSerial; // The sweep ends here, like on any other blocked blow.
            return true;
        }
    }

    bool blockMeleeAttack(const MWWorld::Ptr& attacker, const MWWorld::Ptr& blocker, const MWWorld::Ptr& weapon,
        float damage, float attackStrength, const osg::Vec3f& hitPosition, int contactPart,
        WeaponGuardContact& guard, bool brutalPowered, const MeleeSweepHitInfo* sweepInfo)
    {
        auto& blockerStats = blocker.getClass().getCreatureStats(blocker);
        // Every hit has its own receipt, including early exits for a clinch or a vanilla block.
        blockerStats.mBrutalPerfectShieldBlock = false;
        if (!brutalPowered && tryChargedClash(attacker, blocker, attackStrength))
            return true;

        const auto* blockerAnim = MWBase::Environment::get().getWorld()->getAnimation(blocker);
        const bool specialGuard = blockerAnim && blockerAnim->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Guard);
        const bool adaptiveNpc = (usesNpcMelee(blocker) || specialGuard) && blocker != getPlayer()
            && Settings::game().mDarkMessiahNpcCombat;
        if (adaptiveNpc && !attacker.isEmpty() && (!weapon.isEmpty() || attacker.getClass().isNpc()))
        {
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            if (!brutalGuardBreakingAttack(attacker, attackStrength))
            {
                blockerStats.mBrutalFastPressure = now - blockerStats.mBrutalLastFastPressureAt <= 1.8
                    ? std::min(3, blockerStats.mBrutalFastPressure + 1) : 1;
                blockerStats.mBrutalLastFastPressureAt = now;
                blockerStats.mBrutalNpcCombat.observeLight(now);
                if (blockerStats.mBrutalFastPressure == 2)
                    blockerStats.mBrutalGuardReactAt = now + .12;
            }
            else
            {
                blockerStats.mBrutalHeavyPressure = now - blockerStats.mBrutalLastHeavyPressureAt <= 6.0
                    ? std::min(3, blockerStats.mBrutalHeavyPressure + 1) : 1;
                blockerStats.mBrutalLastHeavyPressureAt = now;
            }
        }
        bool carriesShield = false;
        bool carriedShieldMetal = false;
        bool defenderWeaponMetal = false;
        bool twoHandGuard = false;
        if (blocker.getClass().hasInventoryStore(blocker))
        {
            const auto& inventory = blocker.getClass().getInventoryStore(blocker);
            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            const bool handsOccupied = blockerStats.getDrawState() == DrawState::Weapon && right != inventory.end()
                && right->getType() == ESM::Weapon::sRecordId
                && (getWeaponType(right->get<ESM::Weapon>()->mBase->mData.mType)->mFlags & ESM::WeaponType::TwoHanded);
            twoHandGuard = handsOccupied;
            carriesShield = left != inventory.end() && isShieldArmor(*left) && !handsOccupied;
            if (carriesShield)
                carriedShieldMetal = isMetalShield(*left);
            if (right != inventory.end() && right->getType() == ESM::Weapon::sRecordId)
                defenderWeaponMetal = isMetalWeapon(*right);
        }
        const bool blockAttackBrace = adaptiveNpc && blockerStats.mBrutalBlockAttackBracing && carriesShield;
        const bool npcGuard = adaptiveNpc
            && ((blockerStats.mBrutalNpcGuardRequested && blockerStats.mBrutalBlockRaised) || blockAttackBrace);
        const bool playerGuard = blocker == getPlayer() && (Settings::game().mPlayerActiveShieldBlock
            || (!carriesShield && Settings::game().mDarkMessiahSwordParry));
        if (!playerGuard && !npcGuard && !Settings::game().mBrutalMeleeGeometry)
        {
            if (brutalPowered && attacker == getPlayer() && blocker != getPlayer() && isBelowWoundedThreshold(blocker))
                return false;
            return blockVanillaMeleeAttack(attacker, blocker, weapon, damage, attackStrength);
        }
        if (!blocker.getClass().hasInventoryStore(blocker))
            return false;

        if (blockerStats.getDrawState() == DrawState::Spell
            || blockerStats.getKnockedDown() // Used for both knockout or knockdown
            || blockerStats.getHitRecovery() || blockerStats.isParalyzed())
            return false;

        const bool activeBlock = playerGuard || npcGuard;
        if (activeBlock && !blockerStats.mBrutalBlockRaised && !blockAttackBrace)
            return false;

        if (!npcGuard && !MWBase::Environment::get().getMechanicsManager()->isReadyToBlock(blocker))
            return false;

        if (adaptiveNpc && MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime()
                < blockerStats.mBrutalGuardBrokenUntil)
            return false;
        if (activeBlock)
        {
            if (!isInFrontalGuard(attacker, blocker))
            {
                if (playerGuard && blockerStats.mBrutalParry)
                    blockerStats.mBrutalParryResult = BrutalParry_Broken;
                return false;
            }
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            const bool timedPlayerGuard = playerGuard
                && now - blockerStats.mBrutalBlockRaisedAt <= Settings::game().mDarkMessiahParryWindow.get();
            if (now < blockerStats.mBrutalGuardBrokenUntil
                || (npcGuard && !hasNpcGuardImpact(attacker, blocker, hitPosition, contactPart, guard, sweepInfo)))
                return false;
            // A wounded NPC's guard gives way: Dark Messiah's WoundedParryBreakChance (0.5) for a
            // sword parry and WoundedBlockBreakChance (0.8) for a shield block.
            const bool wounded = npcGuard && isBrutalWoundedNpc(blocker);
            // The disarm threshold for a two-handed guard is independent of
            // the configurable wounded animation / retreat threshold.
            const auto& hp = blockerStats.getHealth();
            const bool belowWounded = twoHandGuard ? hp.getCurrent() <= .30f * hp.getModified()
                                                   : isBelowWoundedThreshold(blocker);
            const bool adrenalineNpcBlock = brutalPowered && attacker == getPlayer() && npcGuard;
            const bool woundedGuardBreak = wounded && !isBrutalWeakMeleeStrike(attacker)
                && Misc::Rng::rollClosedProbability(MWBase::Environment::get().getWorld()->getPrng())
                    < (blockerStats.mBrutalParry ? .5f : .8f);
            // A timed player guard can deflect even when it cannot pay the
            // full charge cost. The ensuing impact still drains the reserve.
            // An adaptive NPC's raised shield absorbs an ordinary charged strike
            // while it holds enough stamina; sword parries, adrenaline blows, and
            // exhausted/wounded guards still break cleanly.
            const bool npcShieldBlock = npcGuard && carriesShield && !blockerStats.mBrutalParry;
            const bool npcCanAbsorbCharged
                = npcShieldBlock && !brutalPowered && !wounded && canAbsorbNpcChargedShield(blocker);
            const bool chargeBreaksGuard = brutalGuardBreakingAttack(attacker, attackStrength)
                && (npcGuard ? !npcCanAbsorbCharged : (!timedPlayerGuard && !canAbsorbChargedAttack(blocker)));
            if (chargeBreaksGuard || woundedGuardBreak || adrenalineNpcBlock)
            {
                const bool adrenalineStopsOnGuard = adrenalineNpcBlock && !belowWounded;
                const bool adrenalinePiercesWounded = adrenalineNpcBlock && belowWounded;
                bool disarmed = false;
                const auto world = MWBase::Environment::get().getWorld();
                osg::Vec3f away = blocker.getRefData().getPosition().asVec3()
                    - attacker.getRefData().getPosition().asVec3();
                away.z() = 0.f;
                if (away.normalize() < 1e-4f)
                    away.set(0.f, 1.f, 0.f);
                if (!adrenalinePiercesWounded && attacker == getPlayer() && npcGuard && blockerStats.mBrutalParry
                    && !carriesShield && Settings::game().mBrutalEquipmentPhysics)
                {
                    const bool shouldDisarmWeapon = adrenalineStopsOnGuard
                        ? (Misc::Rng::rollProbability(world->getPrng())
                              < computeBrutalAdrenalineDisarmChance(buildAdrenalineDisarmParams(
                                  attacker, blocker, weapon, /*shield=*/false, /*activeGuard=*/true, twoHandGuard)))
                        : (chargeBreaksGuard
                              && Misc::Rng::rollProbability(world->getPrng()) < (wounded ? .30f : .10f));
                    if (shouldDisarmWeapon)
                    {
                        const osg::Vec3f disarmVel = adrenalineStopsOnGuard
                            ? (away * 220.f + osg::Vec3f(0, 0, 105.f))
                            : (away * 155.f + osg::Vec3f(0, 0, 75.f));
                        disarmed = world->disarmNpcWeapon(blocker, disarmVel);
                        if (disarmed && world->isOnGround(blocker))
                            world->addActorExternalVelocity(blocker, away * (adrenalineStopsOnGuard ? 120.f : 90.f));
                    }
                }
                bool shieldDisarmed = false;
                if (adrenalineStopsOnGuard && !disarmed)
                {
                    if (carriesShield)
                    {
                        const bool allowShieldDisarm = Settings::game().mBrutalEquipmentPhysics
                            && Misc::Rng::rollProbability(world->getPrng())
                                < computeBrutalAdrenalineDisarmChance(buildAdrenalineDisarmParams(
                                    attacker, blocker, weapon, /*shield=*/true, /*activeGuard=*/true, twoHandGuard));
                        applyAdrenalineShieldStopImpact(blocker, away, damage, true, allowShieldDisarm);
                        if (blocker.getClass().hasInventoryStore(blocker))
                        {
                            const auto& invAfter = blocker.getClass().getInventoryStore(blocker);
                            shieldDisarmed
                                = invAfter.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft) == invAfter.end();
                        }
                    }
                    else
                    {
                        // Held weapon parry: degrade the parrying weapon and push the defender back.
                        if (blockerStats.mBrutalParry && blocker.getClass().hasInventoryStore(blocker))
                        {
                            auto& inv = blocker.getClass().getInventoryStore(blocker);
                            const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                            if (right != inv.end() && right->getType() == ESM::Weapon::sRecordId)
                            {
                                MWWorld::Ptr parrying = *right;
                                reduceWeaponCondition(damage, true, parrying, blocker);
                                if (inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight) == inv.end())
                                    disarmed = true;
                            }
                        }
                        if (world->isOnGround(blocker))
                            world->addActorExternalVelocity(blocker, away * 95.f);
                    }
                }
                guard.mDisarmed = disarmed || shieldDisarmed;
                if (adrenalineStopsOnGuard && attacker == getPlayer())
                    attacker.getClass().getCreatureStats(attacker).mBrutalDeflectRecoil = true;
                // When a metal shield or weapon is knocked out of the blocker's hand before Lua onHit runs,
                // combat_effects.lua can no longer inspect the emptied slot; emit the clash sparks directly.
                // (For weapon guards, guard.mWeapon + guard.mPoint carry the exact blade contact to Lua.)
                if ((shieldDisarmed && carriedShieldMetal)
                    || (disarmed && guard.mWeapon.empty() && (isMetalWeapon(weapon) || defenderWeaponMetal)))
                {
                    const osg::Vec3f sparkOut = -away;
                    const osg::Vec3f sparkBase
                        = hitPosition.length2() > 1e-4f ? hitPosition : getMeleeTorsoPosition(blocker);
                    spawnBrutalClashSparks(sparkBase + sparkOut * 1.0f, sparkOut,
                        disarmed ? "weapon_block" : "shield_block", disarmed ? 2.2f : 1.6f);
                }
                spendBrutalBlockStamina(attacker, blocker, true);
                if (disarmed || shieldDisarmed || adrenalineStopsOnGuard)
                    if (auto* weapAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(world->getAnimation(blocker)))
                        weapAnim->commitPublishedGuardPoseToBlendStart();
                openBrutalGuard(blocker);
                if (adrenalineStopsOnGuard)
                    extendBrutalGuardBreak(blockerStats, now, 1.5, 1.5);
                if (disarmed && MWBase::Environment::get().getMechanicsManager()->staggerActor(blocker,
                        "brutal_npc_disarmed"))
                {
                    blockerStats.mBrutalParried = false;
                    blockerStats.mBrutalGuardBreakRecoil = false;
                }
                if (Settings::game().mBrutalCombatSounds)
                {
                    if (carriesShield && !blockerStats.mBrutalParry)
                    {
                        MWBase::Environment::get().getSoundManager()->playSound3D(blocker,
                            ESM::RefId::stringRefId(carriedShieldMetal ? "Brutal Shield Metal" : "Brutal Shield Wood"),
                            1.f, 1.f);
                    }
                    else
                        MWBase::Environment::get().getSoundManager()->playSound3D(
                            blocker, ESM::RefId::stringRefId("Brutal Sword Contact"), 1.f, 1.f);
                }
                if (adrenalinePiercesWounded)
                    return false;
                if (disarmed || adrenalineStopsOnGuard)
                {
                    ++blockerStats.mBrutalLastBlockSerial;
                    return true;
                }
                return false;
            }
        }
        if (playerGuard && blockerStats.mBrutalParry)
            return parryMeleeAttack(attacker, blocker, damage, hitPosition, guard);
        if (npcGuard && blockerStats.mBrutalParry)
        {
            auto& inventory = blocker.getClass().getInventoryStore(blocker);
            const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (right == inventory.end() || right->getType() != ESM::Weapon::sRecordId)
                return false;
            MWWorld::Ptr parrying = *right;
            reduceWeaponCondition(damage, true, parrying, blocker);
            if (Settings::game().mBrutalCombatSounds)
                MWBase::Environment::get().getSoundManager()->playSound3D(blocker,
                    ESM::RefId::stringRefId("Brutal Sword Contact"), 1.f, 1.f);
            spendBrutalBlockStamina(attacker, blocker, false);
            ++blockerStats.mBrutalLastBlockSerial;
            return true;
        }

        MWWorld::InventoryStore& inv = blocker.getClass().getInventoryStore(blocker);
        MWWorld::ContainerStoreIterator shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (shield == inv.end() || !isShieldArmor(*shield))
            return false;

        if (!blocker.getRefData().getBaseNode())
            return false; // shouldn't happen

        if (activeBlock)
        {
            // Dark Messiah: the player's held shield blocks every blow from a frontal arc.
            if (!isInFrontalGuard(attacker, blocker))
                return false;
        }
        // Other blockers: only the nearest actual shield surface can block a melee hit. This rule is
        // independent of the optional accuracy setting and never turns a body hit into an RNG block.
        else if (contactPart != ESM::PRT_Shield)
            return false;
        if (adaptiveNpc && !npcGuard && brutalGuardBreakingAttack(attacker, attackStrength))
        {
            const bool adrenalineStopsOnShield = brutalPowered && attacker == getPlayer()
                && !isBelowWoundedThreshold(blocker);
            bool allowPassiveShieldDisarm = false;
            if (adrenalineStopsOnShield && Settings::game().mBrutalEquipmentPhysics)
            {
                const auto disarmParams = buildAdrenalineDisarmParams(
                    attacker, blocker, weapon, /*shield=*/true, /*activeGuard=*/false, twoHandGuard);
                allowPassiveShieldDisarm = Misc::Rng::rollProbability(MWBase::Environment::get().getWorld()->getPrng())
                    < computeBrutalAdrenalineDisarmChance(disarmParams);
            }
            spendBrutalBlockStamina(attacker, blocker, true);
            openBrutalGuard(blocker);
            if (adrenalineStopsOnShield)
            {
                const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                extendBrutalGuardBreak(blockerStats, now, 1.5, 1.5);
                osg::Vec3f away = blocker.getRefData().getPosition().asVec3()
                    - attacker.getRefData().getPosition().asVec3();
                away.z() = 0.f;
                if (away.normalize() < 1e-4f)
                    away.set(0.f, 1.f, 0.f);
                applyAdrenalineShieldStopImpact(blocker, away, damage, true, allowPassiveShieldDisarm);
                attacker.getClass().getCreatureStats(attacker).mBrutalDeflectRecoil = true;
                bool shieldDisarmed = false;
                if (blocker.getClass().hasInventoryStore(blocker))
                {
                    const auto& invAfter = blocker.getClass().getInventoryStore(blocker);
                    shieldDisarmed = invAfter.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft) == invAfter.end();
                }
                guard.mDisarmed = shieldDisarmed;
                if (shieldDisarmed && carriedShieldMetal)
                {
                    const osg::Vec3f sparkOut = -away;
                    const osg::Vec3f sparkBase
                        = hitPosition.length2() > 1e-4f ? hitPosition : getMeleeTorsoPosition(blocker);
                    spawnBrutalClashSparks(sparkBase + sparkOut * 1.0f, sparkOut, "shield_block", 1.6f);
                }
                if (Settings::game().mBrutalCombatSounds)
                {
                    if (carriesShield && !blockerStats.mBrutalParry)
                    {
                        MWBase::Environment::get().getSoundManager()->playSound3D(blocker,
                            ESM::RefId::stringRefId(carriedShieldMetal ? "Brutal Shield Metal" : "Brutal Shield Wood"),
                            1.f, 1.f);
                    }
                    else
                        MWBase::Environment::get().getSoundManager()->playSound3D(
                            blocker, ESM::RefId::stringRefId("Brutal Sword Contact"), 1.f, 1.f);
                }
                ++blockerStats.mBrutalLastBlockSerial;
                return true;
            }
            return false;
        }
        if (!activeBlock && brutalPowered && attacker == getPlayer() && blocker != getPlayer()
            && isBelowWoundedThreshold(blocker))
            return false;
        if (adaptiveNpc && !activeBlock && guardContactAuditEnabled())
        {
            // The ordinary melee ray can strike a carried shield even before
            // the first brace. Capture that live transform before it changes.
            const auto* npc = dynamic_cast<const MWRender::WeaponActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(blocker));
            if (npc)
            {
                const auto origin = getMeleeAim(attacker).first;
                logNpcGuardContact(
                    blocker, origin, hitPosition, npc->traceNpcGuardMeshForAudit(origin, hitPosition), true);
            }
        }
        const MWWorld::Store<ESM::GameSetting>& gmst
            = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        {
            MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
            if (Settings::game().mBrutalCombatSounds)
            {
                // Dark Messiah has shield sounds for metal and wood. Morrowind records no
                // material, so match the metal families also used for sparks.
                const bool metal = isMetalShield(*shield);
                // Weapon blows against Dark Messiah's held player guard use Sword_on_Sword.
                const char* id = activeBlock && !weapon.isEmpty() ? "Brutal Sword Contact"
                    : metal                                       ? "Brutal Shield Metal"
                                                                  : "Brutal Shield Wood";
                sndMgr->playSound3D(blocker, ESM::RefId::stringRefId(id), 1.0f, 1.0f);
            }
            else
            {
                const ESM::RefId skill = shield->getClass().getEquipmentSkill(*shield);
                if (skill == ESM::Skill::LightArmor)
                    sndMgr->playSound3D(blocker, ESM::RefId::stringRefId("Light Armor Hit"), 1.0f, 1.0f);
                else if (skill == ESM::Skill::MediumArmor)
                    sndMgr->playSound3D(blocker, ESM::RefId::stringRefId("Medium Armor Hit"), 1.0f, 1.0f);
                else if (skill == ESM::Skill::HeavyArmor)
                    sndMgr->playSound3D(blocker, ESM::RefId::stringRefId("Heavy Armor Hit"), 1.0f, 1.0f);
            }

            // Reduce shield durability by incoming damage
            int shieldhealth = shield->getClass().getItemHealth(*shield);

            shieldhealth -= std::min(shieldhealth, int(damage));
            shield->getCellRef().setCharge(shieldhealth);
            if (shieldhealth == 0)
                inv.unequipItem(*shield);
            // Reduce blocker fatigue
            static const float fFatigueBlockBase = gmst.find("fFatigueBlockBase")->mValue.getFloat();
            static const float fFatigueBlockMult = gmst.find("fFatigueBlockMult")->mValue.getFloat();
            static const float fWeaponFatigueBlockMult = gmst.find("fWeaponFatigueBlockMult")->mValue.getFloat();
            MWMechanics::DynamicStat<float> fatigue = blockerStats.getFatigue();
            float normalizedEncumbrance = blocker.getClass().getNormalizedEncumbrance(blocker);
            normalizedEncumbrance = std::min(1.f, normalizedEncumbrance);
            float fatigueLoss = fFatigueBlockBase + normalizedEncumbrance * fFatigueBlockMult;
            if (!weapon.isEmpty())
                fatigueLoss += weapon.getClass().getWeight(weapon) * attackStrength * fWeaponFatigueBlockMult;
            // Disabling the replacement stamina system restores Morrowind's
            // original shield-block cost instead of making shield impacts free.
            if (isBrutalWeakMeleeStrike(attacker))
                spendBrutalBlockStamina(attacker, blocker, false, false, activeBlock);
            else if (!brutalCombatStaminaEnabled()
                || (!activeBlock && !adaptiveNpc
                    && !(attacker == getPlayer() && Settings::game().mBrutalEnabled)))
            {
                recordBrutalGuardBlock(attacker, blocker);
                fatigue.setCurrent(fatigue.getCurrent() - fatigueLoss);
                blockerStats.setFatigue(fatigue);
            }
            else
                spendBrutalBlockStamina(
                    attacker, blocker, brutalGuardBreakingAttack(attacker, attackStrength), false, activeBlock);

            if (activeBlock)
            {
                blockerStats.mBrutalBlockImpact = true; // Held-block impact instead of the vanilla shield recoil.
                // A shield raised within the parry/clinch window before the blow is a perfect block.
                const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                blockerStats.mBrutalPerfectShieldBlock
                    = now - blockerStats.mBrutalBlockRaisedAt <= Settings::game().mDarkMessiahParryWindow.get();
            }
            else
                blockerStats.setBlock(true);

            if (blocker == getPlayer())
                blocker.getClass().skillUsageSucceeded(blocker, ESM::Skill::Block, ESM::Skill::Block_Success);

            ++blockerStats.mBrutalLastBlockSerial;
            return true;
        }
    }

    namespace
    {
        float clamp01(float value)
        {
            return std::clamp(value, 0.f, 1.f);
        }

        bool npcHasMeleeWeapon(const MWWorld::Ptr& actor)
        {
            if (!actor.getClass().hasInventoryStore(actor))
                return false;
            auto& inv = actor.getClass().getInventoryStore(actor);
            const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (right != inv.end() && right->getType() == ESM::Weapon::sRecordId)
            {
                const auto* wt = getWeaponType(right->get<ESM::Weapon>()->mBase->mData.mType);
                if (wt->mWeaponClass == ESM::WeaponType::Melee)
                    return true;
            }
            // Weapon merchants carry unequipped trade stock; only count what they actually equip.
            if (actor.getClass().isNpc()
                && (actor.get<ESM::NPC>()->mBase->mAiData.mServices & ESM::NPC::Weapon) != 0)
                return false;
            for (auto it = inv.begin(MWWorld::ContainerStore::Type_Weapon); it != inv.end(); ++it)
            {
                if (it->getType() != ESM::Weapon::sRecordId)
                    continue;
                const auto* wt = getWeaponType(it->get<ESM::Weapon>()->mBase->mData.mType);
                if (wt->mWeaponClass == ESM::WeaponType::Melee)
                    return true;
            }
            return false;
        }

        // Reactive adrenaline counters only stay dormant during genuine non-fighting
        // external AI routines (Mercy RETREAT/MERCY/STAND_GROUND/HIDE/casts, Take Cover hide/flee,
        // Fair Care heal) — never during Mercy's 0.35s post-action breather in active FIGHT.
        bool externalAiMeleeCounterSuppressed(const MWWorld::Ptr& actor)
        {
            const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(actor);
            return controls && controls->mBrutalExternalAiSuppress;
        }

        bool actorAiDisabled(const MWWorld::Ptr& actor)
        {
            if (!MWBase::Environment::get().getMechanicsManager()->isAIActive())
                return true;
            const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(actor);
            return controls && !controls->mBrutalExternalAiManaged && controls->mDisableAI;
        }

        bool isPlayerDetectedForCounter(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, bool useCache = true)
        {
            auto world = MWBase::Environment::get().getWorld();
            const auto& attackerStats = attacker.getClass().getCreatureStats(attacker);
            const auto& effects = attackerStats.getMagicEffects();
            const float invisibility = effects.getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude();
            const float chameleon = effects.getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude();
            const double simNow = world->getTimeManager()->getSimulationTime();
            const bool initiatedInvisible = (simNow - attackerStats.mBrutalAttackStealthAt) <= 1.2
                && attackerStats.mBrutalAttackInitiatedInvisible;
            if (invisibility > 0.f || initiatedInvisible || chameleon >= 100.f)
                return false;
            auto mech = MWBase::Environment::get().getMechanicsManager();
            const auto isDetected = [&]() {
                return world->getLOS(victim, attacker) && mech->awarenessCheck(attacker, victim, useCache);
            };
            if (isTargetMagicallyHidden(attacker))
                return isDetected();
            const auto& victimStats = victim.getClass().getCreatureStats(victim);
            if (victimStats.getAiSequence().isInCombat(attacker))
                return true;
            return !mech->isSneaking(attacker) || isDetected();
        }

        void inspectVictimHands(const MWWorld::Ptr& victim, bool& carriesShield, bool& twoHanded)
        {
            carriesShield = false;
            twoHanded = false;
            if (!victim.getClass().hasInventoryStore(victim))
                return;
            const auto& inv = victim.getClass().getInventoryStore(victim);
            const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (right != inv.end() && right->getType() == ESM::Weapon::sRecordId)
            {
                const auto* wt = getWeaponType(right->get<ESM::Weapon>()->mBase->mData.mType);
                twoHanded = (wt->mFlags & ESM::WeaponType::TwoHanded) != 0;
            }
            carriesShield = left != inv.end() && isShieldArmor(*left) && !twoHanded;
        }
    }

    float getBrutalStrongEnemyTier(const MWWorld::Ptr& target, const MWWorld::Ptr& attacker)
    {
        if (!Settings::game().mBrutalEnabled || target.isEmpty() || !target.getClass().isActor()
            || target == getPlayer())
            return 0.f;
        const auto& stats = target.getClass().getCreatureStats(target);
        if (stats.isDead())
            return 0.f;

        const float maxHP = stats.getHealth().getModified();
        if (maxHP <= 1.f)
            return 0.f;
        const int targetLevel = stats.getLevel();
        const int attackerLevel = (!attacker.isEmpty() && attacker.getClass().isActor())
            ? attacker.getClass().getCreatureStats(attacker).getLevel()
            : 1;

        if (target.getClass().isNpc())
        {
            const float ar = target.getClass().getArmorRating(target, false);
            const bool martial = npcHasMeleeWeapon(target) || ar >= 25.f
                || target.getClass().getSkill(target, ESM::Skill::HandToHand) >= 55.f;
            if (!martial && maxHP < 240.f)
                return 0.f;
            const float hpTier = clamp01((maxHP - 165.f) / 75.f);
            const float arTier = clamp01((ar - 28.f) / 32.f) * clamp01((maxHP - 130.f) / 45.f);
            const float lvTier = martial
                ? clamp01((static_cast<float>(targetLevel) - 15.f) / 5.f) * clamp01((maxHP - 140.f) / 40.f)
                : 0.f;
            const float overTier = martial
                ? clamp01((static_cast<float>(targetLevel - attackerLevel) - 5.f) / 5.f)
                    * clamp01((maxHP - 120.f) / 50.f)
                : 0.f;
            return std::max({ hpTier, arTier, lvTier, overTier });
        }

        const float absTier = clamp01((maxHP - 150.f) / 100.f);
        const float overTier = clamp01((static_cast<float>(targetLevel - attackerLevel) - 4.f) / 5.f)
            * clamp01((maxHP - 110.f) / 50.f);
        return std::max(absTier, overTier);
    }

    float computeBrutalAdrenalineExecThreshold(float strongEnemyTier)
    {
        const float tier = clamp01(strongEnemyTier);
        // Full strong enemies (tier 1.0) resist unconditional one-shot executions above 30% HP
        // (receiving an empowered 2.5x strike instead); borderline strong enemies transition smoothly up to 80% HP.
        return 0.30f + (1.f - tier) * 0.50f;
    }

    float computeBrutalAdrenalineCounterHpFactor(float hpFrac)
    {
        // 100% of tier at >= 95% HP, decaying linearly to 0% at <= 30% HP (wounded finisher threshold).
        return clamp01((clamp01(hpFrac) - 0.30f) / 0.65f);
    }

    float computeBrutalAdrenalineDisarmChance(const BrutalAdrenalineDisarmParams& params)
    {
        const float attSkill = std::clamp(params.mAttackerSkill, 0.f, 100.f);
        const float defSkill = std::clamp(params.mDefenderSkill, 0.f, 100.f);
        const float attStr = std::clamp(params.mAttackerStrength, 0.f, 150.f);
        const float defStr = std::clamp(params.mDefenderStrength, 0.f, 150.f);

        const float skillDiff = (attSkill - defSkill) / 100.f;
        const float strDiff = std::clamp((attStr - defStr) / 100.f, -1.f, 1.f);
        const float advantage = 0.70f * skillDiff + 0.30f * strDiff;

        // Shields strapped to the forearm resist disarm better than a weapon grip when actively
        // raised, while an unraised (passive) shield caught mid-swing gives way more easily.
        float chance = params.mShield ? (params.mActiveGuard ? 0.16f : 0.28f) : 0.24f;
        chance += advantage * 0.45f;

        // Exhausted and battered defenders lose their grip much more often.
        const float fatigueRatio = clamp01(params.mDefenderFatigueRatio);
        chance += clamp01((0.60f - fatigueRatio) / 0.60f) * 0.28f;

        const float healthRatio = clamp01(params.mDefenderHealthRatio);
        chance += clamp01((0.55f - healthRatio) / 0.25f) * 0.10f;

        if (params.mAttackerTwoHanded)
        {
            if (params.mShield)
                chance += 0.08f;
            else if (!params.mDefenderTwoHanded)
                chance += 0.12f;
        }
        else if (params.mAttackerLightWeapon)
        {
            if (params.mShield || params.mDefenderTwoHanded)
                chance -= 0.12f;
            else
                chance -= 0.06f;
        }

        const float maxChance = params.mShield ? (params.mActiveGuard ? 0.55f : 0.65f) : 0.70f;
        return std::clamp(chance, 0.05f, maxChance);
    }

    bool isBrutalAdrenalineExecutionResisted(const MWWorld::Ptr& target, const MWWorld::Ptr& attacker)
    {
        const float tier = getBrutalStrongEnemyTier(target, attacker);
        if (tier <= 0.f)
            return false;
        const auto& stats = target.getClass().getCreatureStats(target);
        const auto& hp = stats.getHealth();
        const float maxHP = hp.getModified();
        if (maxHP <= 0.f)
            return false;
        const float hpFrac = clamp01(hp.getCurrent() / maxHP);
        return hpFrac > computeBrutalAdrenalineExecThreshold(tier);
    }

    float getBrutalAdrenalineCounterChance(const MWWorld::Ptr& target, const MWWorld::Ptr& attacker)
    {
        if (!isBrutalAdrenalineExecutionResisted(target, attacker) || actorAiDisabled(target))
            return 0.f;

        const float tier = getBrutalStrongEnemyTier(target, attacker);
        if (tier <= 0.f)
            return 0.f;

        const auto& stats = target.getClass().getCreatureStats(target);
        auto world = MWBase::Environment::get().getWorld();
        const double now = world->getTimeManager()->getSimulationTime();
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || stats.inPairedAnimation()
            || stats.getHitRecovery() || stats.mBrutalFullBodyRecovery
            || stats.getDrawState() == DrawState::Spell
            || stats.mWristWound.active() || now < stats.mBrutalGuardBrokenUntil
            || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            return 0.f;
        if (isBrutalMeleeExhausted(target) || stats.getFatigue().getCurrent() <= 0.f)
            return 0.f;
        if (!attacker.isEmpty() && !isInFrontalGuard(attacker, target))
            return 0.f;
        if (const auto* anim = world->getAnimation(target); anim && anim->isRagdollPose())
            return 0.f;

        const auto& hp = stats.getHealth();
        const float maxHP = hp.getModified();
        const float hpFrac = maxHP > 0.f ? clamp01(hp.getCurrent() / maxHP) : 0.f;
        const float hpFactor = computeBrutalAdrenalineCounterHpFactor(hpFrac);
        if (hpFactor <= 0.f)
            return 0.f;

        return clamp01(tier * hpFactor);
    }

    namespace
    {
        bool canAttemptActiveAdrenalineCounter(
            const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, bool useCache = true)
        {
            auto world = MWBase::Environment::get().getWorld();
            const bool wasInCombat = victim.getClass().getCreatureStats(victim).getAiSequence().isInCombat();
            const bool detected = isPlayerDetectedForCounter(attacker, victim, useCache);
            const auto* victimAnim = world->getAnimation(victim);
            const bool specialBoss = victimAnim && victimAnim->usesCreatureSpecials();
            return detected && (usesNpcMelee(victim) || specialBoss)
                && (!wasInCombat || !externalAiMeleeCounterSuppressed(victim))
                && Settings::game().mDarkMessiahNpcCombat
                && !(victim.getClass().isNpc() && victim.getClass().getNpcStats(victim).isWerewolf())
                && !world->isSwimming(victim) && !world->isFlying(victim) && world->isOnGround(victim);
        }

        bool tryStartAdrenalineDodge(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, bool allowBack)
        {
            auto world = MWBase::Environment::get().getWorld();
            auto mech = MWBase::Environment::get().getMechanicsManager();
            const osg::Vec3f base = victim.getRefData().getPosition().asVec3();
            osg::Vec3f toAttacker = attacker.getRefData().getPosition().asVec3() - base;
            toAttacker.z() = 0.f;
            if (toAttacker.normalize() < 1e-4f)
                return false;
            const osg::Vec3f half = world->getHalfExtents(victim, true);
            const float radius = std::clamp(half.x(), 14.f, 22.f);
            const float halfHeight = std::max(36.f, half.z());
            const auto* rays = world->getRayCasting();
            const int wallMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR
                | MWPhysics::Layers::DYNAMIC_WORLD | MWPhysics::Layers::ACTOR;
            const int floorMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
            const std::array<MWWorld::ConstPtr, 1> ignore{ victim };
            const auto clear = [&](const osg::Vec3f& dir, float dist) {
                const osg::Vec3f from = base + osg::Vec3f(0.f, 0.f, halfHeight);
                const osg::Vec3f to = from + dir * dist;
                if (rays->castSphere(from, to, radius, wallMask, 0xff, ignore).mHit)
                    return false;
                const auto floor = rays->castRay(to, to - osg::Vec3f(0.f, 0.f, halfHeight + 96.f), floorMask);
                return floor.mHit && floor.mHitNormal.z() >= 0.55f;
            };
            const osg::Vec3f leftDir(-toAttacker.y(), toAttacker.x(), 0.f);
            const osg::Vec3f rightDir(toAttacker.y(), -toAttacker.x(), 0.f);
            const bool leftOk = clear(leftDir, 84.f);
            const bool rightOk = clear(rightDir, 84.f);
            const bool backOk = allowBack && clear(-toAttacker, 74.f);
            const auto& attackerStats = attacker.getClass().getCreatureStats(attacker);
            const bool wideSlash = attackerStats.mBrutalAttackKind == ESM::Weapon::AT_Slash;
            const bool isThrust = attackerStats.mBrutalAttackKind == ESM::Weapon::AT_Thrust;
            // Against a wide horizontal slash, stepping back clears the entire arc cleanly.
            // Against a thrust or overhead chop, sidestepping off the centerline works far better
            // than backing straight along the thrust line.
            if (backOk && wideSlash && Misc::Rng::rollProbability(world->getPrng()) < 0.62f
                && mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::DodgeBackSmall))
                return true;
            if (leftOk || rightOk)
            {
                // Against a right-to-left horizontal slash, stepping to the defender's left (behind
                // the blade's entry) clears the arc fastest without moving along the sweep.
                const float leftBias = wideSlash ? (attackerStats.mBrutalSlashRight ? 0.75f : 0.25f) : 0.50f;
                const bool pickLeft = leftOk && (!rightOk || Misc::Rng::rollProbability(world->getPrng()) < leftBias);
                const BrutalNpcAction act = pickLeft ? BrutalNpcAction::DodgeLeft : BrutalNpcAction::DodgeRight;
                if (mech->tryStartBrutalNpcCounterAction(victim, attacker, act))
                    return true;
            }
            if (backOk && !isThrust
                && mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::DodgeBackSmall))
                return true;
            return false;
        }
    }

    void beginBrutalAdrenalineClash(const MWWorld::Ptr& player, const MWWorld::Ptr& target)
    {
        if (player != getPlayer() || player.isEmpty() || target.isEmpty())
            return;
        auto& stats = player.getClass().getCreatureStats(player);
        if (stats.isDead() || stats.mPowerStrike.token.empty())
            return;
        const uint64_t clashId = nextCombatAttackId();
        stats.mBrutalAdrenalineClashId = clashId;
        stats.mBrutalAdrenalineClashCountered = false;
        MWBase::Environment::get().getLuaManager()->adrenalineClashStart(player, target, clashId, 0.10f, 3.2f);
    }

    void endBrutalAdrenalineClash(const MWWorld::Ptr& player, std::string_view reason)
    {
        if (player != getPlayer() || player.isEmpty() || !player.getRefData().getCustomData())
            return;
        auto& stats = player.getClass().getCreatureStats(player);
        stats.mBrutalAdrenalineClashCountered = false;
        const uint64_t clashId = std::exchange(stats.mBrutalAdrenalineClashId, 0);
        if (clashId != 0)
            MWBase::Environment::get().getLuaManager()->adrenalineClashEnd(player, clashId, reason);
    }

    bool shouldBeginBrutalAdrenalineReleaseCounter(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim)
    {
        const float chance = getBrutalAdrenalineCounterChance(victim, attacker);
        if (chance <= 0.f)
            return false;
        auto world = MWBase::Environment::get().getWorld();
        const float releaseChance = std::min(0.85f, chance);
        if (Misc::Rng::rollProbability(world->getPrng()) >= releaseChance)
            return false;
        return canAttemptActiveAdrenalineCounter(attacker, victim);
    }

    bool executeBrutalAdrenalineReleaseCounter(
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, float playerTimeToHit)
    {
        if (attacker.isEmpty() || victim.isEmpty() || !victim.isInCell() || !victim.getClass().isActor()
            || victim.getClass().getCreatureStats(victim).isDead())
            return false;
        if (!canAttemptActiveAdrenalineCounter(attacker, victim, true))
            return false;
        auto world = MWBase::Environment::get().getWorld();

        auto mech = MWBase::Environment::get().getMechanicsManager();
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        if (!victimStats.getAiSequence().isInCombat())
            mech->actorAttacked(victim, attacker);
        const bool drawn = victimStats.getDrawState() == DrawState::Weapon;
        bool carriesShield = false, twoHanded = false;
        inspectVictimHands(victim, carriesShield, twoHanded);

        // Inside full 0.10x slow-motion, target breaker contact ahead of the incoming blade
        // (playerTimeToHit already accounts for weapon speed and clash pacing).
        const float targetContact = std::clamp(playerTimeToHit * 0.64f, 0.15f, 0.21f);
        const float victimStr = victimStats.getAttribute(ESM::Attribute::Strength).getModified();
        const bool canTryGrab = !carriesShield && victimStr >= BrutalGrab::MinimumStrength;
        const bool unarmed = !victim.getClass().hasInventoryStore(victim)
            || victim.getClass().getInventoryStore(victim).getSlot(MWWorld::InventoryStore::Slot_CarriedRight)
                == victim.getClass().getInventoryStore(victim).end();
        const int attackKind = attacker.getClass().getCreatureStats(attacker).mBrutalAttackKind;
        const bool isSlash = attackKind == ESM::Weapon::AT_Slash;
        const bool isThrust = attackKind == ESM::Weapon::AT_Thrust;
        const float distBounds = getDistanceToBounds(attacker, victim);
        const bool closeRange = distBounds <= 38.f;
        const bool canShoulder = !carriesShield && victimStr >= 75.f;

        const auto tryGuard = [&]() {
            return mech->tryRaiseBrutalNpcGuard(victim, 1.05, false, true);
        };
        const auto tryKickOrCloseBreaker = [&]() {
            // At point-blank against a horizontal slash, a slow leg kick extends the shin straight
            // into the blade arc; prefer a fast shoulder check / palm shove in close quarters.
            if (closeRange && isSlash)
            {
                if (canShoulder
                    && mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::ShoulderBash, targetContact))
                    return true;
                if (mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::Shove, targetContact))
                    return true;
            }
            if (closeRange && canShoulder && Misc::Rng::rollProbability(world->getPrng()) < 0.45f
                && mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::ShoulderBash, targetContact))
                return true;
            if (mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::MeleeKick, targetContact))
                return true;
            if (canShoulder
                && mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::ShoulderBash, targetContact))
                return true;
            return false;
        };

        const float roll = Misc::Rng::rollProbability(world->getPrng());

        // High-strength shieldless fighter: grab shines unarmed/sheathed or at close range.
        const float grabPref = (!drawn || unarmed) ? 0.60f : closeRange ? 0.28f : 0.16f;
        if (canTryGrab && roll < grabPref && mech->tryStartAdrenalineCounterGrab(victim, attacker, targetContact))
            return true;

        if (drawn)
        {
            if (carriesShield)
            {
                // Shield-bearer: react to attack geometry — against thrusts, shield block and
                // lateral sidestep shine; against chops/slashes, mix shield block and shield bash.
                if (isThrust)
                {
                    if (roll < 0.50f && tryGuard())
                        return true;
                    if (roll < 0.80f && tryStartAdrenalineDodge(attacker, victim, false))
                        return true;
                    if (mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::ShieldBash, targetContact))
                        return true;
                    if (tryGuard())
                        return true;
                    return tryStartAdrenalineDodge(attacker, victim, true);
                }
                if (roll < 0.48f && tryGuard())
                    return true;
                if (roll < 0.88f
                    && mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::ShieldBash, targetContact))
                    return true;
                if (tryGuard())
                    return true;
                if (mech->tryStartBrutalNpcCounterAction(victim, attacker, BrutalNpcAction::ShieldBash, targetContact))
                    return true;
                return tryStartAdrenalineDodge(attacker, victim, true);
            }

            // Shieldless armed fighter (2H/2W and 1H): match counter to incoming attack geometry!
            // - Chop: blade is high overhead -> IK weapon parry & kick both excel.
            // - Slash: horizontal arc -> flank-tracking IK weapon parry & backstep/side dodge excel;
            //   close-range breakers use ShoulderBash instead of sticking a leg into the blade.
            // - Thrust: narrow point lunge -> lateral sidestep excels, backed by cross-axis IK parry.
            if (isThrust)
            {
                if (roll < 0.52f && tryStartAdrenalineDodge(attacker, victim, false))
                    return true;
                if (roll < 0.86f && tryGuard())
                    return true;
                if (tryKickOrCloseBreaker())
                    return true;
                if (tryGuard())
                    return true;
                return tryStartAdrenalineDodge(attacker, victim, true);
            }
            if (isSlash)
            {
                const float parryWeight = twoHanded ? 0.58f : 0.50f;
                const float dodgeCutoff = twoHanded ? 0.84f : 0.80f;
                if (roll < parryWeight && tryGuard())
                    return true;
                if (roll < dodgeCutoff && tryStartAdrenalineDodge(attacker, victim, true))
                    return true;
                if (tryKickOrCloseBreaker())
                    return true;
                if (tryGuard())
                    return true;
                return tryStartAdrenalineDodge(attacker, victim, true);
            }
            // Chop (or other overhead strike):
            const float parryWeight = twoHanded ? 0.52f : 0.44f;
            const float kickCutoff = twoHanded ? 0.84f : 0.78f;
            if (roll < parryWeight && tryGuard())
                return true;
            if (roll < kickCutoff && tryKickOrCloseBreaker())
                return true;
            if (tryStartAdrenalineDodge(attacker, victim, true))
                return true;
            if (tryGuard())
                return true;
            if (tryKickOrCloseBreaker())
                return true;
        }
        if (canTryGrab && mech->tryStartAdrenalineCounterGrab(victim, attacker, targetContact))
            return true;
        return false;
    }

    bool tryBeginBrutalAdrenalineReleaseCounter(
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, float playerTimeToHit)
    {
        return shouldBeginBrutalAdrenalineReleaseCounter(attacker, victim)
            && executeBrutalAdrenalineReleaseCounter(attacker, victim, playerTimeToHit);
    }

    void interruptPlayerAdrenalineStrike(const MWWorld::Ptr& player, const MWWorld::Ptr& defender, float penalty)
    {
        if (player != getPlayer() || player.isEmpty() || defender.isEmpty() || penalty <= 0.f)
            return;
        auto& stats = player.getClass().getCreatureStats(player);
        if (!stats.mBrutalAdrenalineStrikeActive || stats.mPowerStrike.token.empty())
            return;
        stats.mBrutalInterruptMelee = true;
        stats.mBrutalAdrenalineStrikeActive = false;
        stats.mPowerStrike = {};
        stats.mBrutalPowerCounter = {};
        endBrutalAdrenalineClash(player, "interrupted");
        MWBase::Environment::get().getLuaManager()->adrenalineInterrupted(player, defender, penalty);
    }

    bool shouldCounterBrutalAdrenalineDaggerThrow(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim)
    {
        const float chance = getBrutalAdrenalineCounterChance(victim, attacker);
        if (chance <= 0.f)
            return false;
        auto world = MWBase::Environment::get().getWorld();
        if (chance < 1.f && Misc::Rng::rollProbability(world->getPrng()) >= chance)
            return false;
        const auto& victimStats = victim.getClass().getCreatureStats(victim);
        const bool wasInCombat = victimStats.getAiSequence().isInCombat();
        if (victimStats.getDrawState() != DrawState::Weapon)
            return false;
        return isPlayerDetectedForCounter(attacker, victim, true) && usesNpcMelee(victim)
            && (!wasInCombat || !externalAiMeleeCounterSuppressed(victim))
            && Settings::game().mDarkMessiahNpcCombat
            && !(victim.getClass().isNpc() && victim.getClass().getNpcStats(victim).isWerewolf())
            && !world->isSwimming(victim) && !world->isFlying(victim) && world->isOnGround(victim);
    }

    BrutalRangedCounter tryCounterBrutalAdrenalineDaggerThrow(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim,
        const osg::Vec3f& /*projectilePos*/, const osg::Vec3f& projectileDir)
    {
        auto world = MWBase::Environment::get().getWorld();
        const auto& victimStats = victim.getClass().getCreatureStats(victim);
        const bool wasInCombat = victimStats.getAiSequence().isInCombat();
        if (victimStats.getDrawState() != DrawState::Weapon
            || victimStats.isDead() || victimStats.isParalyzed() || victimStats.getKnockedDown()
            || !isPlayerDetectedForCounter(attacker, victim, true) || !usesNpcMelee(victim)
            || (wasInCombat && externalAiMeleeCounterSuppressed(victim))
            || !Settings::game().mDarkMessiahNpcCombat
            || (victim.getClass().isNpc() && victim.getClass().getNpcStats(victim).isWerewolf())
            || world->isSwimming(victim) || world->isFlying(victim) || !world->isOnGround(victim))
        {
            return BrutalRangedCounter::None;
        }

        auto mech = MWBase::Environment::get().getMechanicsManager();
        osg::Vec3f toShooter(-projectileDir.x(), -projectileDir.y(), 0.f);
        if (toShooter.normalize() < 1e-4f)
        {
            toShooter = attacker.getRefData().getPosition().asVec3() - victim.getRefData().getPosition().asVec3();
            toShooter.z() = 0.f;
            if (toShooter.normalize() < 1e-4f)
                toShooter.set(0.f, 1.f, 0.f);
        }
        const float faceYaw = std::atan2(toShooter.x(), toShooter.y());

        bool carriesShield = false;
        bool twoHanded = false;
        inspectVictimHands(victim, carriesShield, twoHanded);

        if (carriesShield)
        {
            if (!wasInCombat)
                mech->actorAttacked(victim, attacker);
            if (mech->tryRaiseBrutalNpcGuard(victim, 1.35, true, true))
            {
                world->rotateObject(victim, { 0.f, 0.f, faceYaw });
                return BrutalRangedCounter::ShieldGuard;
            }
        }

        // Shieldless armed fighter: only attempt a genuine animated dodge (no un-animated sideways slide).
        const osg::Vec3f base = victim.getRefData().getPosition().asVec3();
        const osg::Vec3f half = world->getHalfExtents(victim, true);
        const float radius = std::clamp(half.x(), 14.f, 22.f);
        const float halfHeight = std::max(36.f, half.z());
        const auto* rays = world->getRayCasting();
        const int wallMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR
            | MWPhysics::Layers::DYNAMIC_WORLD | MWPhysics::Layers::ACTOR;
        const int floorMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
        const std::array<MWWorld::ConstPtr, 1> ignore{ victim };

        const auto sideClear = [&](const osg::Vec3f& side) {
            const osg::Vec3f from = base + osg::Vec3f(0.f, 0.f, halfHeight);
            const osg::Vec3f to = from + side * 88.f;
            if (rays->castSphere(from, to, radius, wallMask, 0xff, ignore).mHit)
                return false;
            const auto floor = rays->castRay(to, to - osg::Vec3f(0.f, 0.f, halfHeight + 96.f), floorMask);
            return floor.mHit && floor.mHitNormal.z() >= 0.55f;
        };

        const osg::Vec3f leftDir(-toShooter.y(), toShooter.x(), 0.f);
        const osg::Vec3f rightDir(toShooter.y(), -toShooter.x(), 0.f);
        const bool leftOk = sideClear(leftDir);
        const bool rightOk = sideClear(rightDir);
        if (!leftOk && !rightOk)
            return BrutalRangedCounter::None;

        const bool pickLeft = leftOk && (!rightOk || Misc::Rng::rollProbability(world->getPrng()) < 0.5f);
        const BrutalNpcAction primary = pickLeft ? BrutalNpcAction::DodgeLeft : BrutalNpcAction::DodgeRight;
        const BrutalNpcAction secondary = pickLeft ? BrutalNpcAction::DodgeRight : BrutalNpcAction::DodgeLeft;
        if (mech->tryStartBrutalNpcCounterAction(victim, attacker, primary))
        {
            world->rotateObject(victim, { 0.f, 0.f, faceYaw });
            return BrutalRangedCounter::Dodge;
        }
        if ((pickLeft ? rightOk : leftOk) && mech->tryStartBrutalNpcCounterAction(victim, attacker, secondary))
        {
            world->rotateObject(victim, { 0.f, 0.f, faceYaw });
            return BrutalRangedCounter::Dodge;
        }
        return BrutalRangedCounter::None;
    }

    bool tryCounterBrutalAdrenalineRanged(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim,
        const osg::Vec3f& /*projectilePos*/, const osg::Vec3f& projectileDir)
    {
        auto world = MWBase::Environment::get().getWorld();
        const bool wasInCombat = victim.getClass().getCreatureStats(victim).getAiSequence().isInCombat();
        if (!isPlayerDetectedForCounter(attacker, victim, true) || !usesNpcMelee(victim)
            || (wasInCombat && externalAiMeleeCounterSuppressed(victim))
            || !Settings::game().mDarkMessiahNpcCombat
            || (victim.getClass().isNpc() && victim.getClass().getNpcStats(victim).isWerewolf())
            || world->isSwimming(victim) || world->isFlying(victim) || !world->isOnGround(victim))
        {
            return false;
        }

        auto mech = MWBase::Environment::get().getMechanicsManager();
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        if (!victimStats.getAiSequence().isInCombat())
            mech->actorAttacked(victim, attacker);

        osg::Vec3f toShooter(-projectileDir.x(), -projectileDir.y(), 0.f);
        if (toShooter.normalize() < 1e-4f)
        {
            toShooter = attacker.getRefData().getPosition().asVec3() - victim.getRefData().getPosition().asVec3();
            toShooter.z() = 0.f;
            if (toShooter.normalize() < 1e-4f)
                toShooter.set(0.f, 1.f, 0.f);
        }
        const float faceYaw = std::atan2(toShooter.x(), toShooter.y());
        world->rotateObject(victim, { 0.f, 0.f, faceYaw });

        bool carriesShield = false;
        bool twoHanded = false;
        inspectVictimHands(victim, carriesShield, twoHanded);

        if (carriesShield && victimStats.getDrawState() == DrawState::Weapon
            && mech->tryRaiseBrutalNpcGuard(victim, 1.35, true))
        {
            // Shield legitimately raised by the controller to intercept the incoming adrenaline arrow.
            return true;
        }

        // Shieldless strong fighter (e.g. Umbra): probe lateral clearance and sidestep out of the arrow's path.
        const osg::Vec3f base = victim.getRefData().getPosition().asVec3();
        const osg::Vec3f half = world->getHalfExtents(victim, true);
        const float radius = std::clamp(half.x(), 14.f, 22.f);
        const float halfHeight = std::max(36.f, half.z());
        const auto* rays = world->getRayCasting();
        const int wallMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR
            | MWPhysics::Layers::DYNAMIC_WORLD | MWPhysics::Layers::ACTOR;
        const int floorMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
        const std::array<MWWorld::ConstPtr, 1> ignore{ victim };

        const auto sideClear = [&](const osg::Vec3f& side) {
            const osg::Vec3f from = base + osg::Vec3f(0.f, 0.f, halfHeight);
            const osg::Vec3f to = from + side * 88.f;
            if (rays->castSphere(from, to, radius, wallMask, 0xff, ignore).mHit)
                return false;
            const auto floor = rays->castRay(to, to - osg::Vec3f(0.f, 0.f, halfHeight + 96.f), floorMask);
            return floor.mHit && floor.mHitNormal.z() >= 0.55f;
        };

        const osg::Vec3f leftDir(-toShooter.y(), toShooter.x(), 0.f);
        const osg::Vec3f rightDir(toShooter.y(), -toShooter.x(), 0.f);
        const bool leftOk = sideClear(leftDir);
        const bool rightOk = sideClear(rightDir);
        if (!leftOk && !rightOk)
        {
            if (victimStats.getDrawState() != DrawState::Weapon)
                victimStats.setDrawState(DrawState::Weapon);
            return false;
        }

        const bool pickLeft = leftOk && (!rightOk || Misc::Rng::rollProbability(world->getPrng()) < 0.5f);
        const osg::Vec3f dodgeDir = pickLeft ? leftDir : rightDir;
        if (victimStats.getDrawState() == DrawState::Weapon)
        {
            const BrutalNpcAction act = pickLeft ? BrutalNpcAction::DodgeLeft : BrutalNpcAction::DodgeRight;
            if (!mech->tryStartBrutalNpcCounterAction(victim, attacker, act))
                world->addActorExternalVelocity(victim, dodgeDir * 320.f + osg::Vec3f(0.f, 0.f, 45.f));
            else
                world->addActorExternalVelocity(victim, dodgeDir * 170.f);
        }
        else
        {
            victimStats.setDrawState(DrawState::Weapon);
            world->addActorExternalVelocity(victim, dodgeDir * 350.f + osg::Vec3f(0.f, 0.f, 55.f));
        }
        return true;
    }

    void applyBrutalNpcGuardBreakerHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target, GuardImpact impact,
        const osg::Vec3f& pushDirection, bool adrenalineCounter)
    {
        const bool isBash = impact == GuardImpact::Shield || impact == GuardImpact::Haft;
        // A short shove or the first beat of an axe combo must not launch
        // the target beyond the follow-up. Both can still be timed-blocked.
        const bool shortPush = (impact == GuardImpact::Haft && !adrenalineCounter) || impact == GuardImpact::OpeningKick;
        const bool counterHaft = impact == GuardImpact::Haft && adrenalineCounter;
        const bool hands = impact == GuardImpact::Shove;
        const bool shoulder = impact == GuardImpact::Shoulder;
        const float damage = hands ? 3.f : shortPush ? 4.f : isBash ? 7.f : 6.f;
        auto& env = MWBase::Environment::get();
        auto world = env.getWorld();
        auto& targetStats = target.getClass().getCreatureStats(target);
        const bool isPlayer = target == getPlayer();
        const bool godmode = isPlayer && world->getGodModeState();
        const bool playerWasExhausted = isPlayer && !godmode && isBrutalMeleeExhausted(target);
        const double now = world->getTimeManager()->getSimulationTime();

        const bool targetGuarding = (isPlayer || (usesAdaptiveGuard(target) && Settings::game().mDarkMessiahNpcCombat))
            && (targetStats.mBrutalBlockRaised || targetStats.mBrutalBlockAttackBracing)
            && now >= targetStats.mBrutalGuardBrokenUntil && isInFrontalGuard(attacker, target);
        bool carriesShield = false;
        if (target.getClass().hasInventoryStore(target))
        {
            const auto& inv = target.getClass().getInventoryStore(target);
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            const bool twoHanded = targetStats.getDrawState() == DrawState::Weapon && right != inv.end()
                && right->getType() == ESM::Weapon::sRecordId
                && (getWeaponType(right->get<ESM::Weapon>()->mBase->mData.mType)->mFlags & ESM::WeaponType::TwoHanded);
            carriesShield = left != inv.end() && isShieldArmor(*left) && !twoHanded;
        }
        const bool timedShieldBlock = isPlayer && targetGuarding && carriesShield && !targetStats.mBrutalParry
            && (now - targetStats.mBrutalBlockRaisedAt <= Settings::game().mDarkMessiahParryWindow.get());

        auto spendTargetFatigue = [&](float amount) {
            if (godmode || amount <= 0.f)
                return;
            auto fatigue = targetStats.getFatigue();
            fatigue.setCurrent(std::max(0.f, fatigue.getCurrent() - amount));
            targetStats.setFatigue(fatigue);
        };

        const float fullPushSpeed = hands ? 320.f : shoulder ? 480.f : shortPush ? 175.f
            : counterHaft ? 400.f : isBash ? 440.f : 540.f;
        const float timedPushSpeed = hands ? 160.f : shoulder ? 240.f : shortPush ? 70.f
            : counterHaft ? 200.f : isBash ? 220.f : 260.f;
        const float knockdownPushSpeed = hands ? 260.f : counterHaft ? 320.f : isBash ? 340.f : 380.f;
        auto applyPlayerImpactPush = [&]() {
            if (isPlayer && !godmode)
            {
                targetStats.mBrutalRushing = false;
                world->rejectActorOpposingLocomotion(target, pushDirection);
            }
            const bool knockedDown = playerWasExhausted && rollExhaustedPlayerGuardBreakerKnockdown(target);
            if (knockedDown)
            {
                const osg::Vec3f velocity
                    = pushDirection * knockdownPushSpeed + osg::Vec3f(0.f, 0.f, knockdownPushSpeed * .20f);
                if (world->applyNpcKick(target, velocity, attacker, true))
                    return;
            }
            if (impact == GuardImpact::Kick && isPlayer)
                world->applyNpcKick(target,
                    pushDirection * fullPushSpeed + osg::Vec3f(0.f, 0.f, fullPushSpeed * .35f), attacker, false);
            else
                world->addActorExternalVelocity(target, pushDirection * fullPushSpeed);
        };

        auto sndMgr = env.getSoundManager();
        if (timedShieldBlock)
        {
            // Timed shield block softens bash/kick: absorbs HP damage and avoids guard break,
            // while still applying moderate stamina cost and a shorter braced pushback (no clinch).
            if (Settings::game().mBrutalCombatSounds)
            {
                if (!sndMgr->playSound3D(target, ESM::RefId::stringRefId("Heavy Armor Hit"), 1.f, 1.f))
                    sndMgr->playSound3D(target, ESM::RefId::stringRefId("Brutal Sword Contact"), 1.f, 1.f);
            }
            const float cost = brutalCombatStaminaEnabled()
                ? defenderBlockStaminaCost(target, 1.5f / 9.f)
                : 15.f;
            spendTargetFatigue(cost);
            if (!godmode && targetStats.getFatigue().getCurrent() <= 0.f)
                openBrutalGuard(target);
            else
            {
                targetStats.mBrutalBlockImpact = true;
                targetStats.mBrutalPerfectShieldBlock = false;
                if (isPlayer)
                    env.getLuaManager()->perfectShieldBlock(target, attacker, nextCombatAttackId());
            }
            if (!godmode)
            {
                if (isPlayer)
                {
                    targetStats.mBrutalRushing = false;
                    world->rejectActorOpposingLocomotion(target, pushDirection);
                }
                world->addActorExternalVelocity(target, pushDirection * timedPushSpeed);
            }
            target.getClass().skillUsageSucceeded(target, ESM::Skill::Block, ESM::Skill::Block_Success);
            return;
        }

        if (isPlayer && !godmode)
        {
            targetStats.mBrutalDeflectRecoil = true;
            targetStats.mBrutalInterruptMelee = true;
            interruptPlayerAdrenalineStrike(target, attacker, 20.f);
        }

        auto emitGuardBreakerClashSparks = [&]() {
            if (!isBash || !isPlayer || !targetGuarding || godmode)
                return;
            bool attackerMetal = false;
            if (attacker.getClass().hasInventoryStore(attacker))
            {
                const auto& aInv = attacker.getClass().getInventoryStore(attacker);
                if (impact == GuardImpact::Shield)
                {
                    const auto aLeft = aInv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    attackerMetal = aLeft != aInv.end() && isMetalShield(*aLeft);
                }
                else
                {
                    const auto aRight = aInv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                    attackerMetal = aRight != aInv.end() && isMetalWeapon(*aRight);
                }
            }
            bool targetMetal = false;
            if (target.getClass().hasInventoryStore(target))
            {
                const auto& tInv = target.getClass().getInventoryStore(target);
                if (targetStats.mBrutalParry)
                {
                    const auto tRight = tInv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                    targetMetal = tRight != tInv.end() && isMetalWeapon(*tRight);
                }
                else if (carriesShield)
                {
                    const auto tLeft = tInv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    targetMetal = tLeft != tInv.end() && isMetalShield(*tLeft);
                }
            }
            if (!attackerMetal && !targetMetal)
                return;
            const auto* targetAnim = world->getAnimation(target);
            const auto guardMat = targetAnim
                ? targetAnim->getBoneWorldMatrix(targetStats.mBrutalParry ? "Weapon Bone" : "Shield Bone")
                : std::nullopt;
            if (!guardMat)
                return;
            const auto [eyePos, aimDir] = getMeleeAim(target);
            const osg::Vec3f clashPos = guardMat->getTrans() + aimDir * 4.f;
            spawnBrutalClashSparks(clashPos, -aimDir,
                (impact == GuardImpact::Haft || targetStats.mBrutalParry) ? "weapon_block" : "shield_block", 2.2f);
        };

        if (targetGuarding)
        {
            // Passive held shield block or weapon parry: bash/kick knocks the guard open,
            // drains heavy stamina, pushes the player back strongly, and deals small HP impact (no clinch).
            emitGuardBreakerClashSparks();
            if (Settings::game().mBrutalCombatSounds)
            {
                if (isBash)
                {
                    if (!sndMgr->playSound3D(target, ESM::RefId::stringRefId("Heavy Armor Hit"), 1.f, 1.f))
                        sndMgr->playSound3D(target, ESM::RefId::stringRefId("Brutal Sword Contact"), 1.f, 1.f);
                }
                else
                    sndMgr->playSound3D(target, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);
            }
            const float cost = brutalCombatStaminaEnabled()
                ? defenderBlockStaminaCost(target, 2.5f / 9.f)
                : 28.f;
            spendTargetFatigue(cost);
            openBrutalGuard(target);
            if (!godmode)
            {
                applyPlayerImpactPush();
                env.getLuaManager()->onHit(attacker, target, {}, {}, -1, 1.f, -1.f, damage, true,
                    getMeleeTorsoPosition(target), true, DamageSourceType::Melee, 0, false, false, -1, false,
                    nullptr, false, false, Settings::game().mBrutalCombatSounds);
            }
            return;
        }

        // Open (unblocked) impact: small HP damage, fatigue shock, and strong physical pushback.
        if (Settings::game().mBrutalCombatSounds)
        {
            if (isBash)
            {
                if (!sndMgr->playSound3D(target, ESM::RefId::stringRefId("Heavy Armor Hit"), 1.f, 1.f))
                    sndMgr->playSound3D(target, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);
            }
            else
                sndMgr->playSound3D(target, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);
        }
        if (godmode)
            return;
        spendTargetFatigue(20.f);
        applyPlayerImpactPush();
        if (!isPlayer)
            env.getMechanicsManager()->staggerActor(target, isBash ? "brutal_hit" : "brutal_push_front");
        env.getLuaManager()->onHit(attacker, target, {}, {}, -1, 1.f, -1.f, damage, true,
            getMeleeTorsoPosition(target), true, DamageSourceType::Melee, 0, false, false, -1, false,
                    nullptr, false, false, Settings::game().mBrutalCombatSounds);
    }

    bool tryBlockPlayerKickWithShield(const MWWorld::Ptr& player, const MWWorld::Ptr& target,
        const osg::Vec3f& direction, const osg::Vec3f& contactPos)
    {
        const auto& game = Settings::game();
        if (!game.mBrutalEnabled || !game.mDarkMessiahNpcCombat || player.isEmpty() || target.isEmpty()
            || target == player || !target.getClass().isActor())
            return false;
        if (getBrutalStrongEnemyTier(target, player) <= 0.f)
            return false;

        auto& stats = target.getClass().getCreatureStats(target);
        auto& env = MWBase::Environment::get();
        auto world = env.getWorld();
        const double now = world->getTimeManager()->getSimulationTime();
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || stats.inPairedAnimation()
            || stats.mWristWound.active() || isBrutalWoundedNpc(target) || now < stats.mBrutalGuardBrokenUntil
            || (!stats.mBrutalBlockRaised && !stats.mBrutalBlockAttackBracing)
            || !isInFrontalGuard(player, target))
            return false;
        if (const auto* anim = world->getAnimation(target); anim && anim->isRagdollPose())
            return false;
        if (!target.getClass().hasInventoryStore(target))
            return false;

        const auto& inv = target.getClass().getInventoryStore(target);
        const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const bool twoHanded = stats.getDrawState() == DrawState::Weapon && right != inv.end()
            && right->getType() == ESM::Weapon::sRecordId
            && (getWeaponType(right->get<ESM::Weapon>()->mBase->mData.mType)->mFlags & ESM::WeaponType::TwoHanded);
        if (twoHanded || left == inv.end() || !isShieldArmor(*left))
            return false;

        auto fatigue = stats.getFatigue();
        const float fatBase = fatigue.getBase();
        const float fatCurr = fatigue.getCurrent();
        const float minReserve = brutalCombatStaminaEnabled() ? std::max(1.f, fatBase * 0.16f) : 15.f;
        if (fatCurr < minReserve)
        {
            // Exhausted shield cannot brace a kick: open the guard so the kick launches normally.
            openBrutalGuard(target);
            extendBrutalGuardBreak(stats, now, 1.2);
            return false;
        }

        const float cost = brutalCombatStaminaEnabled() ? std::max(1.f, fatBase * 0.22f) : 28.f;
        const float nextFat = std::max(0.f, fatCurr - cost);
        fatigue.setCurrent(nextFat);
        stats.setFatigue(fatigue);
        if (!stats.getAiSequence().isInCombat())
            env.getMechanicsManager()->actorAttacked(target, player);

        if (game.mBrutalCombatSounds)
        {
            const bool metal = isMetalShield(*left);
            env.getSoundManager()->playSound3D(contactPos,
                ESM::RefId::stringRefId(metal ? "Brutal Shield Metal" : "Brutal Shield Wood"), 1.f, 0.94f);
        }

        const bool brokeAfter = brutalCombatStaminaEnabled() ? (nextFat < fatBase * 0.10f) : (nextFat <= 0.f);
        if (brokeAfter)
        {
            openBrutalGuard(target);
            extendBrutalGuardBreak(stats, now, 1.5, 1.5);
            if (!stats.mBrutalAuditGuardHold)
                stats.mBrutalGuardBreakRecoil = true;
        }
        else
        {
            stats.setBlock(true);
            recordBrutalGuardBlock(player, target);
        }

        // Short braced pushback that absorbs the kick without tumbling off a ledge.
        const bool hazard = world->getNpcKickHazardBehind(target, direction) > 0;
        const float bracePush = hazard ? 45.f : 95.f;
        osg::Vec3f flat(direction.x(), direction.y(), 0.f);
        if (flat.normalize() > 1e-3f && world->isOnGround(target))
            world->addActorExternalVelocity(target, flat * bracePush);
        return true;
    }

    bool tryBraceCounterAgainstPlayerKick(const MWWorld::Ptr& player, const MWWorld::Ptr& target,
        const osg::Vec3f& direction, const osg::Vec3f& contactPos)
    {
        const auto& game = Settings::game();
        if (!game.mBrutalEnabled || !game.mDarkMessiahNpcCombat || player.isEmpty() || target.isEmpty()
            || target == player || !target.getClass().isActor())
            return false;
        if (getBrutalStrongEnemyTier(target, player) <= 0.f)
            return false;

        auto& stats = target.getClass().getCreatureStats(target);
        auto& env = MWBase::Environment::get();
        auto world = env.getWorld();
        const double now = world->getTimeManager()->getSimulationTime();
        // Only hold stance when the defender is actively mid-counter (e.g. counter-kick on a narrow bridge)
        // facing the kicker with health and stamina left.
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || stats.inPairedAnimation()
            || stats.mWristWound.active() || isBrutalWoundedNpc(target) || now < stats.mBrutalGuardBrokenUntil
            || stats.mBrutalHitReaction.mCounterUntil <= now || !isInFrontalGuard(player, target))
            return false;
        if (const auto* anim = world->getAnimation(target); anim && anim->isRagdollPose())
            return false;

        auto fatigue = stats.getFatigue();
        const float fatBase = fatigue.getBase();
        const float fatCurr = fatigue.getCurrent();
        const float minReserve = brutalCombatStaminaEnabled() ? std::max(1.f, fatBase * 0.12f) : 10.f;
        if (fatCurr < minReserve)
            return false;

        const float cost = brutalCombatStaminaEnabled() ? std::max(1.f, fatBase * 0.16f) : 18.f;
        fatigue.setCurrent(std::max(0.f, fatCurr - cost));
        stats.setFatigue(fatigue);
        if (!stats.getAiSequence().isInCombat())
            env.getMechanicsManager()->actorAttacked(target, player);

        if (game.mBrutalCombatSounds)
            env.getSoundManager()->playSound3D(contactPos, ESM::RefId::stringRefId("Brutal Kick Hit"), 0.9f, 0.92f);
        osg::Vec3f flat(direction.x(), direction.y(), 0.f);
        if (flat.normalize() > 1e-3f && world->isOnGround(target))
            world->addActorExternalVelocity(target, flat * 40.f);
        return true;
    }

    bool isNormalWeapon(const MWWorld::Ptr& weapon)
    {
        if (weapon.isEmpty())
            return false;

        const int flags = weapon.get<ESM::Weapon>()->mBase->mData.mFlags;
        bool isSilver = flags & ESM::Weapon::Silver;
        bool isMagical = flags & ESM::Weapon::Magical;
        bool isEnchanted = !weapon.getClass().getEnchantment(weapon).empty();

        return !isSilver && !isMagical && (!isEnchanted || !Settings::game().mEnchantedWeaponsAreMagical);
    }

    void resistNormalWeapon(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& attacker, const MWWorld::Ptr& weapon, float& damage)
    {
        if (weapon.isEmpty() || !isNormalWeapon(weapon))
            return;

        const MWMechanics::MagicEffects& effects = actor.getClass().getCreatureStats(actor).getMagicEffects();
        const float resistance = effects.getOrDefault(ESM::MagicEffect::ResistNormalWeapons).getMagnitude() / 100.f;
        const float weakness = effects.getOrDefault(ESM::MagicEffect::WeaknessToNormalWeapons).getMagnitude() / 100.f;

        damage *= 1.f - std::min(1.f, resistance - weakness);

        if (resistance - weakness >= 1.f && attacker == getPlayer())
            MWBase::Environment::get().getWindowManager()->messageBox("#{sMagicTargetResistsWeapons}");
    }

    void applyWerewolfDamageMult(const MWWorld::Ptr& actor, const MWWorld::Ptr& weapon, float& damage)
    {
        if (damage == 0 || weapon.isEmpty() || !actor.getClass().isNpc())
            return;

        const int flags = weapon.get<ESM::Weapon>()->mBase->mData.mFlags;
        bool isSilver = flags & ESM::Weapon::Silver;

        if (isSilver && actor.getClass().getNpcStats(actor).isWerewolf())
        {
            const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
            damage *= store.get<ESM::GameSetting>().find("fWereWolfSilverWeaponDamageMult")->mValue.getFloat();
        }
    }

    namespace
    {
        // A held Dark Messiah guard (the player's, or an adaptive NPC's raised guard)
        // also meets projectiles from its frontal arc. A shield stops arrows, bolts and
        // thrown weapons. A weapon guard turns thrown weapons, and arrows or bolts only
        // when it was raised within the parry window. Missiles cost the blocker half a light
        // guard impact and the shooter nothing.
        // Half the cost of an ordinary blocked blow: a guard can hold out under a volley.
        constexpr float projectileBlockStaminaFraction = 1.f / 18.f;

        bool canBlockProjectile(const MWWorld::Ptr& blocker)
        {
            if (!blocker.getClass().isActor() || !blocker.getClass().hasInventoryStore(blocker))
                return false;
            const auto& stats = blocker.getClass().getCreatureStats(blocker);
            const bool npcGuard = usesAdaptiveGuard(blocker) && Settings::game().mDarkMessiahNpcCombat
                && stats.mBrutalNpcGuardRequested;
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            return stats.mBrutalBlockRaised && (blocker == getPlayer() || npcGuard) && !stats.isDead()
                && !stats.getKnockedDown() && !stats.getHitRecovery() && !stats.isParalyzed()
                && now >= stats.mBrutalGuardBrokenUntil;
        }

        ProjectileOutcome blockProjectile(const MWWorld::Ptr& attacker, const MWWorld::Ptr& blocker,
            const MWWorld::Ptr& projectile, float damage,
            const std::pair<osg::Vec3f, osg::Vec3f>* flight, bool shieldHit)
        {
            constexpr ProjectileOutcome unblocked = ProjectileOutcome::Body;
            if (attacker.isEmpty() || !canBlockProjectile(blocker))
                return unblocked;
            const bool frontal = flight ? isInFrontalGuard(blocker, flight->first - flight->second)
                                        : isInFrontalGuard(attacker, blocker);
            if (!frontal)
                return unblocked;
            auto& stats = blocker.getClass().getCreatureStats(blocker);
            const bool player = blocker == getPlayer();
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();

            auto& inventory = blocker.getClass().getInventoryStore(blocker);
            const auto* projectileType = getWeaponType(projectile.get<ESM::Weapon>()->mBase->mData.mType);
            const bool thrown = projectileType->mWeaponClass == ESM::WeaponType::Thrown;
            ProjectileOutcome outcome = ProjectileOutcome::Parried;
            auto sounds = MWBase::Environment::get().getSoundManager();
            if (stats.mBrutalParry)
            {
                const bool timed = now - stats.mBrutalBlockRaisedAt <= Settings::game().mDarkMessiahParryWindow.get();
                if (!thrown && !timed)
                    return unblocked;
                const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (right == inventory.end() || right->getType() != ESM::Weapon::sRecordId)
                    return unblocked;
                MWWorld::Ptr parrying = *right;
                reduceWeaponCondition(damage, true, parrying, blocker);
                if (Settings::game().mBrutalCombatSounds)
                    sounds->playSound3D(blocker, ESM::RefId::stringRefId("Brutal Sword Contact"), 1.f, 1.f);
                if (player)
                    stats.mBrutalParryResult = timed ? BrutalParry_Timed : BrutalParry_Parried;
            }
            else
            {
                const auto shield = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (shield == inventory.end() || !isShieldArmor(*shield))
                    return unblocked;
                // A physical missile is stopped only by actually striking the shield.
                if (flight != nullptr && !shieldHit)
                    return unblocked;
                const bool metal = isMetalShield(*shield);
                outcome = metal ? ProjectileOutcome::MetalShield : ProjectileOutcome::Shield;
                if (Settings::game().mBrutalCombatSounds)
                {
                    sounds->playSound3D(blocker,
                        ESM::RefId::stringRefId(metal ? "Brutal Shield Metal" : "Brutal Shield Wood"), 1.f, 1.f);
                }
                else
                {
                    const ESM::RefId skill = shield->getClass().getEquipmentSkill(*shield);
                    const char* id = skill == ESM::Skill::LightArmor ? "Light Armor Hit"
                        : skill == ESM::Skill::MediumArmor           ? "Medium Armor Hit"
                                                                     : "Heavy Armor Hit";
                    sounds->playSound3D(blocker, ESM::RefId::stringRefId(id), 1.f, 1.f);
                }
                int shieldHealth = shield->getClass().getItemHealth(*shield);
                shieldHealth -= std::min(shieldHealth, int(damage));
                shield->getCellRef().setCharge(shieldHealth);
                if (shieldHealth == 0)
                    inventory.unequipItem(*shield);
            }
            ++stats.mBrutalGuardBlocks;
            if (brutalCombatStaminaEnabled()
                && !(player && MWBase::Environment::get().getWorld()->getGodModeState()))
            {
                auto fatigue = stats.getFatigue();
                fatigue.setCurrent(std::max(
                    0.f, fatigue.getCurrent() - defenderBlockStaminaCost(blocker, projectileBlockStaminaFraction, false)));
                stats.setFatigue(fatigue);
                if (fatigue.getCurrent() <= 0.f)
                    openBrutalGuard(blocker);
            }
            stats.mBrutalPerfectShieldBlock = false;
            if (player)
            {
                stats.mBrutalBlockImpact = true;
                blocker.getClass().skillUsageSucceeded(blocker, ESM::Skill::Block, ESM::Skill::Block_Success);
            }
            return outcome;
        }
    }

    bool canInterceptProjectileWithShield(const MWWorld::Ptr& blocker)
    {
        if (!canBlockProjectile(blocker) || isPairedHitProtected(blocker)
            || blocker.getClass().getCreatureStats(blocker).mBrutalParry)
            return false;
        const auto& inventory = blocker.getClass().getInventoryStore(blocker);
        const auto shield = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        return shield != inventory.end() && isShieldArmor(*shield);
    }

    bool physicalProjectiles()
    {
        return Settings::game().mBrutalEnabled && Settings::game().mBrutalDynamicProps;
    }

    bool isMissileItem(const MWWorld::Ptr& item)
    {
        if (item.isEmpty() || item.getType() != ESM::Weapon::sRecordId)
            return false;
        const auto weaponClass = getWeaponType(item.get<ESM::Weapon>()->mBase->mData.mType)->mWeaponClass;
        return weaponClass == ESM::WeaponType::Ammo || weaponClass == ESM::WeaponType::Thrown;
    }

    namespace
    {
        std::uint64_t sLastCombatAttackId = 0;
    }

    bool usesNpcMelee(const MWWorld::Ptr& actor)
    {
        if (actor.isEmpty())
            return false;
        const auto& cls = actor.getClass();
        if (cls.isNpc())
            return true;
        if (actor.getType() != ESM::REC_CREA || !cls.isBipedal(actor) || !cls.hasInventoryStore(actor))
            return false;
        const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(actor);
        return animation && animation->usesCreatureMelee();
    }

    std::uint64_t nextCombatAttackId()
    {
        return ++sLastCombatAttackId;
    }

    std::uint64_t getLastCombatAttackId()
    {
        return sLastCombatAttackId;
    }

    void restoreCombatAttackId(std::uint64_t id)
    {
        sLastCombatAttackId = std::max(sLastCombatAttackId, id);
    }

    void resetCombatAttackId()
    {
        sLastCombatAttackId = 0;
    }

    bool supportsRangedFinisher(ESM::RefId weaponType)
    {
        return weaponType == ESM::WeaponType::MarksmanBow || weaponType == ESM::WeaponType::MarksmanCrossbow
            || getWeaponType(weaponType)->mWeaponClass == ESM::WeaponType::Thrown;
    }

    static float bowDrawPower(float draw)
    {
        // A snap shot is useful up close, with most of the extra power coming near full draw.
        return std::lerp(.45f, 1.f, draw * draw);
    }

    static float thrownDrawPower(float draw)
    {
        // Under real gravity (0.85g vs vanilla 0.1g), a quick throw still needs enough speed to
        // cross a room, while winding up flattens the arc and extends effective range.
        return std::lerp(.65f, 1.f, draw);
    }

    float getProjectileLaunchSpeed(bool thrown, float attackStrength, bool playerBow)
    {
        const auto& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        const float minimum
            = gmst.find(thrown ? "fThrownWeaponMinSpeed" : "fProjectileMinSpeed")->mValue.getFloat();
        const float maximum
            = gmst.find(thrown ? "fThrownWeaponMaxSpeed" : "fProjectileMaxSpeed")->mValue.getFloat();
        const float strength = std::clamp(attackStrength, 0.f, 1.f);
        const bool physical = physicalProjectiles();
        if (thrown && physical)
            return maximum * thrownDrawPower(strength) * Settings::game().mBrutalThrownSpeed;
        float speed = playerBow && physical ? maximum * bowDrawPower(strength)
                                            : std::lerp(minimum, maximum, strength);
        if (!thrown && physical)
            speed *= Settings::game().mBrutalProjectileSpeed;
        return speed;
    }

    float getProjectileGravity()
    {
        const float g = Constants::GravityUnits;
        return g * (physicalProjectiles() ? Settings::game().mBrutalProjectileGravity.get() : 0.1f);
    }

    ProjectileOutcome projectileHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, MWWorld::Ptr weapon,
        const MWWorld::Ptr& projectile, const osg::Vec3f& hitPosition, float attackStrength, float attackWindUp,
        const std::pair<osg::Vec3f, osg::Vec3f>* flight, std::uint64_t attackId, bool finisherHit,
        const MWRender::ProjectileContact* contact, bool shieldHit, float kineticEnergyScale, bool finisherResisted,
        bool counterAlreadyChecked, int stealthInitiation)
    {
        if (isPairedHitProtected(victim))
            return ProjectileOutcome::Missed;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Store<ESM::GameSetting>& gmst = world->getStore().get<ESM::GameSetting>();

        bool validVictim = !victim.isEmpty() && victim.getClass().isActor();

        ESM::RefId weaponSkill = ESM::Skill::Marksman;
        if (!weapon.isEmpty())
            weaponSkill = weapon.getClass().getEquipmentSkill(weapon);

        float damage = 0.f;
        if (validVictim)
        {
            if (attacker == getPlayer())
                MWBase::Environment::get().getWindowManager()->setEnemy(victim);

            int skillValue = static_cast<int>(attacker.getClass().getSkill(attacker, weaponSkill));

            if (!physicalProjectiles() && Misc::Rng::roll0to99(world->getPrng()) >= getHitChance(attacker, victim, skillValue))
            {
                MWBase::Environment::get().getLuaManager()->onHit(attacker, victim, weapon, projectile, 0,
                    attackStrength, attackWindUp, damage, false, hitPosition, false,
                    MWMechanics::DamageSourceType::Ranged);
                MWMechanics::reduceWeaponCondition(damage, false, weapon, attacker);
                return ProjectileOutcome::Missed;
            }

            const bool hasWeapon = !weapon.isEmpty() && weapon.getType() == ESM::Weapon::sRecordId;
            const bool hasProjectile = !projectile.isEmpty() && projectile.getType() == ESM::Weapon::sRecordId;
            const bool playerBow = physicalProjectiles() && attacker == getPlayer() && hasProjectile
                && projectile.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::Arrow;
            const float strength = playerBow ? 1.f : attackStrength;
            if (hasWeapon)
            {
                const auto& attack = weapon.get<ESM::Weapon>()->mBase->mData.mChop;
                damage = attack[0] + (attack[1] - attack[0]) * strength; // Bow/crossbow damage
            }
            if (hasProjectile)
            {
                // Arrow/bolt damage
                // NB in case of thrown weapons, we are applying the damage twice since projectile == weapon
                const auto& attack = projectile.get<ESM::Weapon>()->mBase->mData.mChop;
                damage += attack[0] + (attack[1] - attack[0]) * strength;
            }
            // A short draw also hurts less with weapon records that have flat damage ranges.
            if (playerBow)
                damage *= bowDrawPower(attackStrength);
            adjustWeaponDamage(damage, weapon, attacker);
            if (physicalProjectiles())
                damage *= std::clamp(kineticEnergyScale, 0.f, 1.f);

            if (finisherHit && attacker == getPlayer() && victim != getPlayer())
            {
                if (!finisherResisted && isBrutalAdrenalineExecutionResisted(victim, attacker))
                    finisherResisted = true;
                if (!counterAlreadyChecked)
                {
                    const float counterChance = getBrutalAdrenalineCounterChance(victim, attacker);
                    if (counterChance > 0.f
                        && (counterChance >= 1.f || Misc::Rng::rollProbability(world->getPrng()) < counterChance))
                    {
                        const osg::Vec3f dir = flight ? (flight->second - flight->first)
                                                      : (hitPosition - attacker.getRefData().getPosition().asVec3());
                        tryCounterBrutalAdrenalineRanged(attacker, victim, hitPosition, dir);
                    }
                }
            }

            const bool counterShieldBlock = finisherHit && finisherResisted
                && canInterceptProjectileWithShield(victim) && isInFrontalGuard(attacker, victim);
            if (const ProjectileOutcome blocked
                = blockProjectile(attacker, victim, projectile, damage, flight, shieldHit || counterShieldBlock);
                blocked != ProjectileOutcome::Body)
            {
                reduceWeaponCondition(damage, true, weapon, attacker);
                MWBase::Environment::get().getLuaManager()->onHit(attacker, victim, weapon, projectile, 0,
                    attackStrength, attackWindUp, 0.f, true, hitPosition, true, MWMechanics::DamageSourceType::Ranged, 0, false,
                    true);
                return blocked;
            }

            if (shieldHit)
                return ProjectileOutcome::Missed;

            // A humanoid NPC's broad collision shape also covers empty space around the visible body.
            // Bipedal creatures (e.g. skeletons with open ribcage gaps) must not be skipped to 0 damage
            // when a centered shot passes between bones.
            if (flight && !contact && victim != getPlayer() && victim.getClass().isNpc() && world->getAnimation(victim))
            {
                reduceWeaponCondition(damage, false, weapon, attacker);
                MWBase::Environment::get().getLuaManager()->onHit(attacker, victim, weapon, projectile, 0,
                    attackStrength, attackWindUp, 0.f, true, hitPosition, false, MWMechanics::DamageSourceType::Ranged);
                return ProjectileOutcome::Missed;
            }
        }

        reduceWeaponCondition(damage, validVictim, weapon, attacker);

        const bool isThrown = !projectile.isEmpty() && projectile.getType() == ESM::Weapon::sRecordId
            && getWeaponType(projectile.get<ESM::Weapon>()->mBase->mData.mType)->mWeaponClass
                == ESM::WeaponType::Thrown;

        if (validVictim)
        {
            if (weapon == projectile || isThrown || Settings::game().mOnlyAppropriateAmmunitionBypassesResistance
                || isNormalWeapon(weapon))
                resistNormalWeapon(victim, attacker, projectile, damage);
            applyWerewolfDamageMult(victim, projectile, damage);

            if (attacker == getPlayer())
                attacker.getClass().skillUsageSucceeded(attacker, weaponSkill, ESM::Skill::Weapon_SuccessfulHit);

            bool unaware = false;
            if (attacker == getPlayer())
            {
                // Use the launch-time stealth commitment captured on the projectile (M4):
                // preserves sneak crits from Invisibility spells (broken at release) and prevents
                // visible shots from gaining a free crit by casting Chameleon mid-flight.
                const bool stealthActive = stealthInitiation > 0;
                unaware = stealthActive && isTargetUnawareOfAttacker(attacker, victim, false, stealthInitiation == 2);
            }
            bool knockedDown = victim.getClass().getCreatureStats(victim).getKnockedDown();
            if (knockedDown || unaware)
            {
                static const float fCombatKODamageMult = gmst.find("fCombatKODamageMult")->mValue.getFloat();
                damage *= fCombatKODamageMult;
                if (!knockedDown)
                    MWBase::Environment::get().getSoundManager()->playSound3D(
                        victim, ESM::RefId::stringRefId("critical damage"), 1.0f, 1.0f);
            }
        }

        // Apply "On hit" effect of the projectile
        const osg::Vec3f& impactPosition = contact ? contact->mPosition : hitPosition;
        bool appliedEnchantment = applyOnStrikeEnchantment(attacker, victim, projectile, impactPosition, true, validVictim);

        if (validVictim)
        {
            if (!Settings::game().mBrutalEnabled)
                applyElementalShields(attacker, victim);
            // Non-enchanted arrows shot at enemies have a chance to turn up in their inventory.
            // Physical missiles are kept by the projectile manager, which shows them stuck in the body.
            if (victim != getPlayer() && !appliedEnchantment && !physicalProjectiles() && isMissileItem(projectile))
            {
                static const float fProjectileThrownStoreChance
                    = gmst.find("fProjectileThrownStoreChance")->mValue.getFloat();
                if (Misc::Rng::rollProbability(world->getPrng()) < fProjectileThrownStoreChance / 100.f)
                {
                    // On point-blank hits the projectile is the attacker's live ammo stack -
                    // adding it directly would duplicate its RefNum into the victim's inventory
                    victim.getClass().getContainerStore(victim).add(projectile.getCellRef().getRefId(), 1);
                }
            }

            if (finisherHit && finisherResisted)
                damage *= 2.5f;

            const osg::Vec3f flightDirection = flight ? flight->second - flight->first : osg::Vec3f();
            const bool thrownFinisher = finisherHit && (weapon == projectile || isThrown);
            const int part = contact && contact->mPart >= 0 ? contact->mPart : thrownFinisher ? ESM::PRT_Head : -1;
            MWBase::Environment::get().getLuaManager()->onHit(attacker, victim, weapon, projectile, 0, attackStrength,
                attackWindUp, damage, true, impactPosition, true, MWMechanics::DamageSourceType::Ranged, attackId, finisherHit,
                false, part, false, contact ? &contact->mNormal : nullptr, false, appliedEnchantment, false, nullptr,
                flight ? &flightDirection : nullptr, finisherResisted);
            return ProjectileOutcome::Body;
        }
        return ProjectileOutcome::NoActor;
    }

    float getHitChance(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, int skillValue)
    {
        MWMechanics::CreatureStats& stats = attacker.getClass().getCreatureStats(attacker);
        const MWMechanics::MagicEffects& mageffects = stats.getMagicEffects();

        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Store<ESM::GameSetting>& gmst = world->getStore().get<ESM::GameSetting>();

        float defenseTerm = 0;
        MWMechanics::CreatureStats& victimStats = victim.getClass().getCreatureStats(victim);
        if (victimStats.getFatigue().getCurrent() >= 0)
        {
            // Maybe we should keep an aware state for actors updated every so often instead of testing every time
            const double simNow = world->getTimeManager()->getSimulationTime();
            const bool initiatedInvis = (attacker == getPlayer())
                && (simNow - stats.mBrutalAttackStealthAt) <= 1.2 && stats.mBrutalAttackInitiatedInvisible;
            bool unaware = (attacker == getPlayer()) && isTargetUnawareOfAttacker(attacker, victim, false, initiatedInvis);
            if (!(victimStats.getKnockedDown() || victimStats.isParalyzed() || unaware))
            {
                defenseTerm = victimStats.getEvasion();
            }
            static const float fCombatInvisoMult = gmst.find("fCombatInvisoMult")->mValue.getFloat();
            defenseTerm += std::min(100.f,
                fCombatInvisoMult
                    * victimStats.getMagicEffects().getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude());
            defenseTerm += std::min(100.f,
                fCombatInvisoMult
                    * victimStats.getMagicEffects().getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude());
        }
        float attackTerm = skillValue + (stats.getAttribute(ESM::Attribute::Agility).getModified() / 5.0f)
            + (stats.getAttribute(ESM::Attribute::Luck).getModified() / 10.0f);
        attackTerm *= stats.getFatigueTerm();
        attackTerm += mageffects.getOrDefault(ESM::MagicEffect::FortifyAttack).getMagnitude()
            - mageffects.getOrDefault(ESM::MagicEffect::Blind).getMagnitude();

        return round(attackTerm - defenseTerm);
    }

    void applyElementalShields(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim)
    {
        // Don't let elemental shields harm the player in god mode.
        bool godmode = attacker == getPlayer() && MWBase::Environment::get().getWorld()->getGodModeState();
        if (godmode)
            return;
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();
        static const std::array<ESM::RefId, 3> elementalShieldEffects{ ESM::MagicEffect::FireShield,
            ESM::MagicEffect::LightningShield, ESM::MagicEffect::FrostShield };
        for (const auto elementalShieldEffect : elementalShieldEffects)
        {
            float magnitude = victim.getClass()
                                  .getCreatureStats(victim)
                                  .getMagicEffects()
                                  .getOrDefault(elementalShieldEffect)
                                  .getMagnitude();

            if (!magnitude)
                continue;

            CreatureStats& attackerStats = attacker.getClass().getCreatureStats(attacker);
            float saveTerm = attacker.getClass().getSkill(attacker, ESM::Skill::Destruction)
                + 0.2f * attackerStats.getAttribute(ESM::Attribute::Willpower).getModified()
                + 0.1f * attackerStats.getAttribute(ESM::Attribute::Luck).getModified();

            float fatigueMax = attackerStats.getFatigue().getModified();
            float fatigueCurrent = attackerStats.getFatigue().getCurrent();

            float normalisedFatigue = floor(fatigueMax) == 0 ? 1 : std::max(0.0f, (fatigueCurrent / fatigueMax));

            saveTerm *= 1.25f * normalisedFatigue;

            float x = std::max(0.f, saveTerm - Misc::Rng::roll0to99(prng));

            ESM::RefId element = ESM::MagicEffect::FireDamage;
            if (elementalShieldEffect == ESM::MagicEffect::LightningShield)
                element = ESM::MagicEffect::ShockDamage;
            if (elementalShieldEffect == ESM::MagicEffect::FrostShield)
                element = ESM::MagicEffect::FrostDamage;

            float elementResistance
                = MWMechanics::getEffectResistanceAttribute(element, &attackerStats.getMagicEffects());

            x = std::min(100.f, x + elementResistance);

            static const float fElementalShieldMult = MWBase::Environment::get()
                                                          .getESMStore()
                                                          ->get<ESM::GameSetting>()
                                                          .find("fElementalShieldMult")
                                                          ->mValue.getFloat();
            x = fElementalShieldMult * magnitude * (1.f - 0.01f * x);

            // Note swapped victim and attacker, since the attacker takes the damage here.
            x = scaleDamage(x, victim, attacker);
            if (Settings::game().mBrutalEnabled)
                x = BrutalTtk::scaleHealthDamage(x, attacker);

            MWMechanics::DynamicStat<float> health = attackerStats.getHealth();
            health.setCurrent(health.getCurrent() - x);
            attackerStats.setHealth(health);

            MWBase::Environment::get().getSoundManager()->playSound3D(
                attacker, ESM::RefId::stringRefId("Health Damage"), 1.0f, 1.0f);
        }
    }

    void reduceWeaponCondition(float damage, bool hit, MWWorld::Ptr& weapon, const MWWorld::Ptr& attacker)
    {
        if (weapon.isEmpty())
            return;

        if (!hit)
            damage = 0.f;

        const bool weaphashealth = weapon.getClass().hasItemHealth(weapon);
        if (weaphashealth)
        {
            int weaphealth = weapon.getClass().getItemHealth(weapon);

            bool godmode
                = attacker == MWMechanics::getPlayer() && MWBase::Environment::get().getWorld()->getGodModeState();

            // weapon condition does not degrade when godmode is on
            if (!godmode)
            {
                const float fWeaponDamageMult = MWBase::Environment::get()
                                                    .getESMStore()
                                                    ->get<ESM::GameSetting>()
                                                    .find("fWeaponDamageMult")
                                                    ->mValue.getFloat();
                float x = std::max(1.f, fWeaponDamageMult * damage);

                weaphealth -= std::min(int(x), weaphealth);
                weapon.getCellRef().setCharge(weaphealth);
            }

            // A thrown weapon may have been unequipped before impact.
            if (weaphealth == 0 && attacker.getClass().hasInventoryStore(attacker))
            {
                auto& inventory = attacker.getClass().getInventoryStore(attacker);
                if (inventory.isEquipped(weapon))
                    weapon = *inventory.unequipItem(weapon);
            }
        }
    }

    void adjustWeaponDamage(float& damage, const MWWorld::Ptr& weapon, const MWWorld::Ptr& attacker)
    {
        if (weapon.isEmpty())
            return;

        const bool weaphashealth = weapon.getClass().hasItemHealth(weapon);
        if (weaphashealth)
        {
            damage *= weapon.getClass().getItemNormalizedHealth(weapon);
        }

        static const float fDamageStrengthBase = MWBase::Environment::get()
                                                     .getESMStore()
                                                     ->get<ESM::GameSetting>()
                                                     .find("fDamageStrengthBase")
                                                     ->mValue.getFloat();
        static const float fDamageStrengthMult = MWBase::Environment::get()
                                                     .getESMStore()
                                                     ->get<ESM::GameSetting>()
                                                     .find("fDamageStrengthMult")
                                                     ->mValue.getFloat();
        damage *= fDamageStrengthBase
            + (attacker.getClass().getCreatureStats(attacker).getAttribute(ESM::Attribute::Strength).getModified()
                * fDamageStrengthMult * 0.1f);
    }

    void getHandToHandDamage(
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, float& damage, bool& healthdmg, float attackStrength)
    {
        const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
        static const float minstrike = store.get<ESM::GameSetting>().find("fMinHandToHandMult")->mValue.getFloat();
        static const float maxstrike = store.get<ESM::GameSetting>().find("fMaxHandToHandMult")->mValue.getFloat();
        damage = static_cast<float>(attacker.getClass().getSkill(attacker, ESM::Skill::HandToHand));
        damage *= minstrike + ((maxstrike - minstrike) * attackStrength);

        MWMechanics::CreatureStats& otherstats = victim.getClass().getCreatureStats(victim);
        healthdmg = otherstats.isParalyzed() || otherstats.getKnockedDown();
        bool isWerewolf = (attacker.getClass().isNpc() && attacker.getClass().getNpcStats(attacker).isWerewolf());

        // Options in the launcher's combo box: unarmedFactorsStrengthComboBox
        // 0 = Do not factor strength into hand-to-hand combat.
        // 1 = Factor into werewolf hand-to-hand combat.
        // 2 = Ignore werewolves.
        const int factorStrength = Settings::game().mStrengthInfluencesHandToHand;
        if (factorStrength == 1 || (factorStrength == 2 && !isWerewolf))
        {
            damage
                *= attacker.getClass().getCreatureStats(attacker).getAttribute(ESM::Attribute::Strength).getModified()
                / 40.0f;
        }

        if (isWerewolf)
        {
            healthdmg = true;
            // GLOB instead of GMST because it gets updated during a quest
            damage *= MWBase::Environment::get().getWorld()->getGlobalFloat(MWWorld::Globals::sWerewolfClawMult);
        }
        if (healthdmg)
        {
            static const float fHandtoHandHealthPer
                = store.get<ESM::GameSetting>().find("fHandtoHandHealthPer")->mValue.getFloat();
            damage *= fHandtoHandHealthPer;
        }

        MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();
        if (isWerewolf)
        {
            const ESM::Sound* sound = store.get<ESM::Sound>().searchRandom("WolfHit", prng);
            if (sound)
                sndMgr->playSound3D(victim, sound->mId, 1.0f, 1.0f);
        }
        else if (!healthdmg)
        {
            static const std::array<ESM::RefId, 2> sounds
                = { ESM::RefId::stringRefId("Hand To Hand Hit"), ESM::RefId::stringRefId("Hand To Hand Hit 2") };
            sndMgr->playSound3D(victim, sounds[Misc::Rng::rollDice(sounds.size(), prng)], 1.0f, 1.0f);
        }
    }

    void applyFatigueLoss(const MWWorld::Ptr& attacker, const MWWorld::Ptr& weapon, float attackStrength, bool melee)
    {
        // somewhat of a guess, but using the weapon weight makes sense
        const MWWorld::Store<ESM::GameSetting>& store
            = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        static const float fFatigueAttackBase = store.find("fFatigueAttackBase")->mValue.getFloat();
        static const float fFatigueAttackMult = store.find("fFatigueAttackMult")->mValue.getFloat();
        static const float fWeaponFatigueMult = store.find("fWeaponFatigueMult")->mValue.getFloat();
        CreatureStats& stats = attacker.getClass().getCreatureStats(attacker);
        MWMechanics::DynamicStat<float> fatigue = stats.getFatigue();
        const float normalizedEncumbrance = attacker.getClass().getNormalizedEncumbrance(attacker);

        bool godmode = attacker == MWMechanics::getPlayer() && MWBase::Environment::get().getWorld()->getGodModeState();
        const bool kinetic = attacker == MWMechanics::getPlayer() && Settings::game().mBrutalEnabled
            && brutalCombatStaminaEnabled();

        if (!godmode && kinetic && melee)
        {
            auto& stamina = stats.mBrutalStamina;
            const float weight = weapon.isEmpty() ? 0.f : weapon.getClass().getWeight(weapon);
            const float fraction = BrutalStamina::ordinarySwingFraction(stamina, weight,
                stats.mBrutalFastStrike, attackStrength,
                MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime());
            stamina.mSwingCost = blockStaminaCost(fatigue, fraction);
            fatigue.setCurrent(std::max(0.f, fatigue.getCurrent() - stamina.mSwingCost));
            stats.setFatigue(fatigue);
            if (fatigue.getCurrent() <= 0.f)
                stamina.mExhausted = true;
        }
        else if (!godmode && !kinetic)
        {
            float fatigueLoss = fFatigueAttackBase + normalizedEncumbrance * fFatigueAttackMult;
            if (!weapon.isEmpty())
                fatigueLoss += weapon.getClass().getWeight(weapon) * attackStrength * fWeaponFatigueMult;
            fatigue.setCurrent(fatigue.getCurrent() - fatigueLoss);
            stats.setFatigue(fatigue);
        }
    }

    int getFightTerm(const MWWorld::Ptr& actor, const MWWorld::Ptr& target)
    {
        const auto mechanicsManager = MWBase::Environment::get().getMechanicsManager();
        int disposition = actor.getClass().isNpc() ? mechanicsManager->getDerivedDisposition(actor) : 50;
        int fight = actor.getClass().getCreatureStats(actor).getAiSetting(AiSetting::Fight).getModified()
            + static_cast<int>(
                getFightDistanceBias(actor, target) + getFightDispositionBias(static_cast<float>(disposition)));

        return fight;
    }

    float getFightDispositionBias(float disposition)
    {
        static const float fFightDispMult = MWBase::Environment::get()
                                                .getESMStore()
                                                ->get<ESM::GameSetting>()
                                                .find("fFightDispMult")
                                                ->mValue.getFloat();
        return ((50.f - disposition) * fFightDispMult);
    }

    float getFightDistanceBias(const MWWorld::Ptr& actor1, const MWWorld::Ptr& actor2)
    {
        osg::Vec3f pos1(actor1.getRefData().getPosition().asVec3());
        osg::Vec3f pos2(actor2.getRefData().getPosition().asVec3());

        float d = getAggroDistance(actor1, pos1, pos2);

        static const int iFightDistanceBase = MWBase::Environment::get()
                                                  .getESMStore()
                                                  ->get<ESM::GameSetting>()
                                                  .find("iFightDistanceBase")
                                                  ->mValue.getInteger();
        static const float fFightDistanceMultiplier = MWBase::Environment::get()
                                                          .getESMStore()
                                                          ->get<ESM::GameSetting>()
                                                          .find("fFightDistanceMultiplier")
                                                          ->mValue.getFloat();

        return (iFightDistanceBase - fFightDistanceMultiplier * d);
    }

    float getAggroDistance(const MWWorld::Ptr& actor, const osg::Vec3f& lhs, const osg::Vec3f& rhs)
    {
        if (canActorMoveByZAxis(actor))
            return distanceIgnoreZ(lhs, rhs);
        return distance(lhs, rhs);
    }

    bool isAggressionCapable(const MWWorld::Ptr& actor)
    {
        // Immobile creatures can enter combat, but are never aggressive
        if (!actor.getClass().isMobile(actor))
            return false;

        const MWWorld::Class& actorClass = actor.getClass();
        MagicEffects magEffects = actorClass.getCreatureStats(actor).getMagicEffects();

        // Actor isn't aggressive if a calm effect is active, as it would cause combat to cycle on/off
        // when combat is activated here and then canceled by the calm effect
        if ((actorClass.isNpc() && magEffects.getOrDefault(ESM::MagicEffect::CalmHumanoid).getMagnitude() > 0)
            || (!actorClass.isNpc() && magEffects.getOrDefault(ESM::MagicEffect::CalmCreature).getMagnitude() > 0))
            return false;

        return true;
    }

    bool isAggressive(const MWWorld::Ptr& actor, const MWWorld::Ptr& target)
    {
        // If already in combat with target, consider aggressive
        if (actor.getClass().getCreatureStats(actor).getAiSequence().isInCombat(target))
            return true;

        if (!isAggressionCapable(actor))
            return false;

        // Aggression is easier if the target is a werewolf
        int fight = getFightTerm(actor, target);
        if (actor.getClass().isNpc() && target.getClass().isNpc())
        {
            if (target.getClass().getNpcStats(target).isWerewolf()
                || (target == getPlayer()
                    && MWBase::Environment::get().getWorld()->getGlobalInt(MWWorld::Globals::sPCKnownWerewolf)))
            {
                const ESM::GameSetting* iWerewolfFightMod
                    = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>().find("iWerewolfFightMod");
                fight += iWerewolfFightMod->mValue.getInteger();
            }
        }

        return (fight >= 100);
    }

    float getDistanceToBounds(const MWWorld::Ptr& actor, const MWWorld::Ptr& target)
    {
        osg::Vec3f actorPos(actor.getRefData().getPosition().asVec3());
        osg::Vec3f targetPos(target.getRefData().getPosition().asVec3());
        MWBase::World* world = MWBase::Environment::get().getWorld();

        float dist = (targetPos - actorPos).length();
        dist -= world->getHalfExtents(actor).y();
        dist -= world->getHalfExtents(target).y();
        return dist;
    }

    float getMeleeWeaponReach(const MWWorld::Ptr& actor, const MWWorld::Ptr& weapon)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Store<ESM::GameSetting>& store = world->getStore().get<ESM::GameSetting>();
        const float fCombatDistance = store.find("fCombatDistance")->mValue.getFloat();
        if (!weapon.isEmpty())
            return fCombatDistance * weapon.get<ESM::Weapon>()->mBase->mData.mReach;
        if (actor.getClass().isNpc())
            return fCombatDistance * store.find("fHandToHandReach")->mValue.getFloat();
        return fCombatDistance;
    }

    bool isInMeleeReach(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const float reach)
    {
        const float heightDiff = actor.getRefData().getPosition().pos[2] - target.getRefData().getPosition().pos[2];
        return std::abs(heightDiff) < reach && getDistanceToBounds(actor, target) < reach;
    }

    bool isSweepContactInMeleeReach(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const float reach)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const osg::Vec3f actorPos(actor.getRefData().getPosition().asVec3());
        const osg::Vec3f targetPos(target.getRefData().getPosition().asVec3());
        const osg::Vec3f actorHalf = world->getHalfExtents(actor);
        const osg::Vec3f targetHalf = world->getHalfExtents(target);

        const float actorMinZ = actorPos.z();
        const float actorMaxZ = actorPos.z() + actorHalf.z() * 2.f;
        const float targetMinZ = targetPos.z();
        const float targetMaxZ = targetPos.z() + targetHalf.z() * 2.f;
        float verticalGap = 0.f;
        if (actorMaxZ < targetMinZ)
            verticalGap = targetMinZ - actorMaxZ;
        else if (targetMaxZ < actorMinZ)
            verticalGap = actorMinZ - targetMaxZ;
        if (verticalGap >= reach)
            return false;

        const float dx = targetPos.x() - actorPos.x();
        const float dy = targetPos.y() - actorPos.y();
        const float horizBounds = std::max(0.f, std::hypot(dx, dy) - actorHalf.y() - targetHalf.y());
        return std::hypot(horizBounds, verticalGap) < reach;
    }

    namespace
    {
        struct WristTargets
        {
            unsigned mask = 0u; // Bit 0 = left hand, bit 1 = right hand.
            bool armed = false;
        };

        WristTargets getWristTargets(const MWWorld::Ptr& target)
        {
            if (target.isEmpty() || !target.getClass().isNpc() || target == getPlayer()
                || target.getClass().getNpcStats(target).isWerewolf())
                return {};
            const auto& stats = target.getClass().getCreatureStats(target);
            if (stats.isDead() || stats.mWristWound.active() || stats.getKnockedDown() || stats.inPairedAnimation()
                || stats.mBrutalNpcLeapDrop || stats.mBrutalBackstabVictim || stats.mBrutalGroundFinisherVictim
                || stats.mBrutalAdrenalineFinisherVictim || stats.getDrawState() == DrawState::Nothing)
                return {};
            // A caster can still have a sheathed weapon in CarriedRight.
            ESM::RefId weaponType;
            getActiveWeapon(target, &weaponType);
            if (weaponType == ESM::WeaponType::Spell || weaponType == ESM::WeaponType::HandToHand)
                return { 3u, false };
            if (!isWeaponType(weaponType))
                return {};
            const auto* type = getWeaponType(weaponType);
            if (type->mWeaponClass != ESM::WeaponType::Melee)
                return {};
            return { (type->mFlags & ESM::WeaponType::TwoHanded) ? 3u : 2u, true };
        }
    }

    bool startWristWound(const MWWorld::Ptr& target, bool powered, unsigned handMask)
    {
        const auto targets = getWristTargets(target);
        const unsigned mask = handMask ? (handMask & targets.mask) : targets.mask;
        if (!mask || !Settings::game().mBrutalEnabled
            || !Settings::game().mBrutalDismemberment || !Settings::game().mBrutalRagdoll)
            return false;
        auto& stats = target.getClass().getCreatureStats(target);
        auto world = MWBase::Environment::get().getWorld();
        auto* animation = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(target));
        // Commit wrist contour(s) before consuming the weapon or sparing a lethal hit.
        if (!animation || animation->isRagdollPose() || !animation->severWrists(mask))
            return false;
        auto& wound = stats.mWristWound;
        wound = {};
        wound.mStart = world->getTimeManager()->getSimulationTime();
        wound.mDeadline = wound.mStart + 6. + Misc::Rng::rollProbability(world->getPrng()) * 4.;
        wound.mPowered = powered;
        wound.mMask = static_cast<std::uint8_t>(mask);
        stats.mBrutalExternalControlLock = 3;
        stats.setAttackingOrSpell(false);
        stats.mBrutalBlockRequested = stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        stats.mBrutalNpcGuardRequested = stats.mBrutalGuardBreakRecoil = stats.mBrutalParried = false;
        stats.mBrutalGuardUntil = 0;
        stats.mBrutalWoundedFall = {};
        if (targets.armed)
        {
            const MWWorld::Ptr player = getPlayer();
            osg::Vec3f away = !player.isEmpty()
                ? (target.getRefData().getPosition().asVec3() - player.getRefData().getPosition().asVec3())
                : osg::Vec3f(0.f, 1.f, 0.f);
            if (away.normalize() <= 1e-4f)
                away = osg::Vec3f(0.f, 1.f, 0.f);
            if (!world->disarmNpcWeapon(target, away * 88.f + osg::Vec3f(0, 0, 45)))
                target.getClass().getInventoryStore(target).unequipSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        }
        stats.setDrawState(DrawState::Nothing);
        animation->startLimbSeveringBloodFlow(.45f);
        return true;
    }

    std::pair<osg::Vec3f, osg::Vec3f> getMeleeAim(const MWWorld::Ptr& actor)
    {
        auto world = MWBase::Environment::get().getWorld();
        const auto& position = actor.getRefData().getPosition();
        osg::Vec3f origin = position.asVec3()
            + osg::Vec3f(0,0,world->getHalfExtents(actor,true).z()*2.f*.85f);
        if (actor == getPlayer() && MWMechanics::brutalDmFirstPerson())
            if (const auto* animation = world->getAnimation(actor))
                if (const auto camera = animation->getBoneWorldMatrix("Camera"))
                    origin = camera->getTrans();
        const auto direction = osg::Quat(position.rot[2],osg::Vec3f(0,0,-1))
            * (osg::Quat(position.rot[0],osg::Vec3f(-1,0,0))*osg::Vec3f(0,1,0));
        return {origin,direction};
    }

    namespace
    {
        osg::Vec3f meleeTorsoPosition(const MWWorld::Ptr& target)
        {
            auto world = MWBase::Environment::get().getWorld();
            osg::Vec3f position = target.getRefData().getPosition().asVec3()
                + osg::Vec3f(0, 0, world->getHalfExtents(target, true).z() * 1.5f);
            const MWRender::Animation* animation = world->getAnimation(target);
            if (const auto* npc = dynamic_cast<const MWRender::NpcAnimation*>(animation))
                if (npc->getBodyAwarenessAnimation())
                    animation = npc->getBodyAwarenessAnimation();
            if (animation)
            {
                const auto spine = animation->getBoneWorldMatrix("Bip01 Spine1");
                const auto neck = animation->getBoneWorldMatrix("Bip01 Neck");
                if (spine && neck)
                    position = (spine->getTrans() + neck->getTrans()) * .5f;
            }
            return position;
        }
    }

    osg::Vec3f getMeleeTorsoPosition(const MWWorld::Ptr& actor)
    {
        return meleeTorsoPosition(actor);
    }

    bool hasReachableNpcGuardContact(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float reach,
        const osg::Vec3f& hitPosition, int contactPart)
    {
        if (!isAdaptiveGuardSurface(target, contactPart))
            return false;
        auto world = MWBase::Environment::get().getWorld();
        const osg::Vec3f origin = getMeleeAim(actor).first;
        const float length = reach + world->getHalfExtents(actor).y();
        const float distance = (hitPosition - origin).length();
        if (!std::isfinite(distance) || distance < .01f || distance > length + .05f)
            return false;
        const osg::Vec3f direction = (hitPosition - origin) / distance;
        const std::array<MWWorld::Ptr, 1> ignore{ actor };
        MWPhysics::RayCastingResult surface;
        if (!world->castRenderingRay(surface, origin, origin + direction * length,
                actor == getPlayer(), false, false, ignore, true, true)
            || surface.mHitObject != target || surface.mHitPart != contactPart)
            return false;
        const auto* animation = dynamic_cast<const MWRender::WeaponActorAnimation*>(world->getAnimation(target));
        if (!animation)
            return false;
        const auto contact = animation->traceNpcGuardMeshForCombat(origin, hitPosition);
        return contact && std::isfinite(contact->gap) && contact->gap <= sNpcGuardContactMargin
            && (contact->point - origin).length() <= length + .05f;
    }

    void refreshMeleeGuardContact(const MWWorld::Ptr& actor, MWWorld::Ptr& victim,
        osg::Vec3f& hitPosition, int& contactPart)
    {
        if (!Settings::game().mDarkMessiahNpcCombat || victim.isEmpty())
            return;
        contactPart = -1;
        auto world = MWBase::Environment::get().getWorld();
        const auto [origin, aimDirection] = getMeleeAim(actor);
        const osg::Vec3f toTorso = meleeTorsoPosition(victim) - origin;
        osg::Vec3f direction = actor == getPlayer() ? aimDirection : toTorso;
        if (direction.normalize() < .01f)
            return;
        MWWorld::Ptr weapon;
        if (actor.getClass().hasInventoryStore(actor))
        {
            auto& inventory = actor.getClass().getInventoryStore(actor);
            const auto slot = inventory.getSlot(actor.getClass().getCreatureStats(actor).mBrutalOffhandStrike
                    ? MWWorld::InventoryStore::Slot_CarriedLeft : MWWorld::InventoryStore::Slot_CarriedRight);
            if (slot != inventory.end() && slot->getType() == ESM::Weapon::sRecordId)
                weapon = *slot;
        }
        const float reach = getMeleeWeaponReach(actor, weapon);
        // Guard interception belongs in front of the selected body. An actor
        // further down the aim ray cannot cover a nearer vanilla target beside it.
        const float length = std::min(reach + world->getHalfExtents(actor).y(), toTorso * direction);
        if (length <= .01f)
            return;
        const std::array<MWWorld::Ptr, 1> ignore{ actor };
        MWPhysics::RayCastingResult surface;
        if (!world->castRenderingRay(surface, origin, origin + direction * length,
                actor == getPlayer(), false, false, ignore, true, true))
            return;
        if (surface.mHitObject == victim && isAdaptiveGuardSurface(victim, surface.mHitPart))
        {
            hitPosition = surface.mHitPos;
            contactPart = surface.mHitPart;
        }
        else if (!surface.mHitObject.isEmpty() && surface.mHitObject != victim
            && surface.mHitObject.getClass().isActor())
        {
            // Keep vanilla's chosen victim and its accuracy roll. Another actor
            // is cover, never a new recipient of the selected victim's hit.
            victim = {};
            hitPosition = {};
        }
    }

    namespace
    {
        // Half extents (degrees) of the visible view. A swing on screen crosses it
        // from edge to edge, so its contact area follows the current camera.
        struct SwingShape
        {
            float mYaw;
            float mPitch;
        };

        SwingShape getSwingShape()
        {
            const float pitch = std::clamp(Settings::camera().mFieldOfView.get(), 1.f, 179.f) * .5f;
            const float aspect = static_cast<float>(Settings::video().mResolutionX)
                / std::max(1, static_cast<int>(Settings::video().mResolutionY));
            const float yaw = osg::RadiansToDegrees(std::atan(std::tan(osg::DegreesToRadians(pitch)) * aspect));
            return { yaw, pitch };
        }

        // Rays end at the view edge: nothing off screen is struck. Skeleton points
        // lie inside the body, so the fallback area keeps a small margin.
        constexpr float sSwingRayMargin = 0.f;
        constexpr float sSwingAreaMargin = 6.f;

        // Cost of meeting a body at an offset (yaw right, pitch up; degrees). The
        // crosshair picks the target: nearest first, and leaving the stroke line
        // costs three times its travel, so a slash at head height meets the head
        // before a shoulder slightly below the line. Equal offsets go to the side
        // the blade reaches first: the imported Dark Messiah slash (bigslash_*_L,
        // impactdir actor-right) sweeps left to right; a chop falls from the top.
        float getSwingCost(std::string_view swing, float yaw, float pitch, bool reverseSlash = false)
        {
            constexpr float bladeTieBreak = .01f;
            const float slash = yaw * yaw + 9.f * pitch * pitch
                + ((reverseSlash ? yaw < 0.f : yaw > 0.f) ? bladeTieBreak : 0.f);
            const float chop = 9.f * yaw * yaw + pitch * pitch + (pitch < 0.f ? bladeTieBreak : 0.f);
            if (swing == "slash")
                return slash;
            if (swing == "chop")
                return chop;
            if (swing == "thrust")
                return yaw * yaw + pitch * pitch;
            return std::min(slash, chop);
        }

        // A body hit needs the nearest ray first. Wrists only need the union
        // of the very same rays, without allocating or sorting a second fan.
        template <class Visit>
        void visitCutRays(std::string_view swing, const SwingShape& shape, Visit visit)
        {
            // Symmetric 6-degree steps through zero, closed by the exact ends.
            const auto steps = [](float edge, auto sample) {
                sample(-edge);
                sample(edge);
                for (float step = 0.f; step < edge; step += 6.f)
                    sample(step);
                for (float step = -6.f; step > -edge; step -= 6.f)
                    sample(step);
            };
            if (swing == "slash" || swing == "any")
                steps(shape.mYaw + sSwingRayMargin, [&](float yaw) {
                    for (float pitch : { -8.f, 0.f, 8.f })
                        visit(osg::Vec2f(yaw, pitch));
                });
            if (swing == "chop" || swing == "any")
                steps(shape.mPitch + sSwingRayMargin, [&](float pitch) {
                    for (float yaw : { -6.f, 0.f, 6.f })
                        visit(osg::Vec2f(yaw, pitch));
                });
        }

        // Angular offsets swept from the aim for one player swing, nearest first.
        std::vector<osg::Vec2f> getSwingFan(std::string_view swing, const SwingShape& shape, bool reverseSlash)
        {
            std::vector<osg::Vec2f> fan;
            visitCutRays(swing, shape, [&](const osg::Vec2f& offset) { fan.push_back(offset); });
            if (swing == "thrust")
                for (int yaw = -10; yaw <= 10; yaw += 5)
                    for (int pitch = -10; pitch <= 10; pitch += 5)
                        if (yaw * yaw + pitch * pitch <= 100)
                            fan.emplace_back(yaw, pitch);
            if (fan.empty())
                fan.emplace_back(0.f, 0.f);
            std::stable_sort(fan.begin(), fan.end(), [&](const osg::Vec2f& a, const osg::Vec2f& b) {
                return getSwingCost(swing, a.x(), a.y(), reverseSlash) < getSwingCost(swing, b.x(), b.y(), reverseSlash);
            });
            fan.erase(std::unique(fan.begin(), fan.end()), fan.end());
            return fan;
        }

        bool clearMeleeContact(MWBase::World& world, const osg::Vec3f& origin, const osg::Vec3f& point,
            const MWWorld::Ptr& target)
        {
            constexpr int coverMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
                | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DYNAMIC_WORLD;
            // A victim's own physical limb hulls may lie outside its rendered
            // skin. Ignore that victim, while retaining intervening cover.
            const auto cover = world.getRayCasting()->castRay(origin, point, { target }, {}, coverMask);
            return !cover.mHit || (cover.mHitPos - origin).length() + .05f >= (point - origin).length();
        }

        osg::Vec3f swingDirection(const osg::Vec3f& aim, const osg::Vec3f& right, const osg::Vec3f& up,
            const osg::Vec2f& offset)
        {
            const float yaw = osg::DegreesToRadians(offset.x()), pitch = osg::DegreesToRadians(offset.y());
            return aim * (std::cos(pitch) * std::cos(yaw)) + right * (std::cos(pitch) * std::sin(yaw))
                + up * std::sin(pitch);
        }

        // The area a swing covers, with tolerance beyond its ray fan (degrees).
        bool isInSwingArea(std::string_view swing, const SwingShape& shape, float yaw, float pitch)
        {
            const bool slash = std::abs(yaw) <= shape.mYaw + sSwingAreaMargin && std::abs(pitch) <= 18.f;
            const bool chop = std::abs(yaw) <= 15.f && pitch >= -shape.mPitch - sSwingAreaMargin
                && pitch <= shape.mPitch + sSwingAreaMargin;
            if (swing == "slash")
                return slash;
            if (swing == "chop")
                return chop;
            if (swing == "thrust")
                return yaw * yaw + pitch * pitch <= 16.f * 16.f;
            return slash || chop;
        }
    }

    unsigned wristContact(const MWWorld::Ptr& target, const osg::Vec3f& origin, const osg::Vec3f& aim, int type,
        const osg::Vec3f* contact, float reach, bool competingCut, const osg::Vec3f* waistCenter,
        const MeleeSweepHitInfo* sweepInfo)
    {
        const auto targets = getWristTargets(target);
        if (!targets.mask || !Settings::game().mBrutalEnabled || !Settings::game().mBrutalRagdoll
            || !Settings::game().mBrutalDismemberment
            || (type != ESM::Weapon::AT_Slash && type != ESM::Weapon::AT_Chop))
            return 0u;
        auto world = MWBase::Environment::get().getWorld();
        const auto* animation = dynamic_cast<const MWRender::NpcAnimation*>(world->getAnimation(target));
        osg::Vec3f left, right;
        if (!animation || !animation->getMeleeWrists(left, right, targets.armed))
            return 0u;
        const float scale = std::clamp(target.getCellRef().getScale(), .6f, 1.6f);
        WristContact::Sweep sweep(left - origin, right - origin, targets.mask, targets.armed, scale);
        if (!contact)
        {
            // The paired-finisher precheck has only an aim line, no confirmed swing.
            sweep.trace(aim, std::numeric_limits<float>::max());
            return sweep.hit;
        }

        // Test the actual 3D contact point first (without artificial reach clipping when confirmed by weapon sweep).
        const auto point = *contact - origin;
        const bool fromSweep = sweepInfo && sweepInfo->mFromWeaponSweep;
        if (fromSweep || point.length2() <= reach * reach)
            for (const auto& zone : sweep.zones)
                if (zone.mask && zone.distance2(point) <= sweep.radius2)
                    sweep.hit |= zone.mask;
        if (fromSweep && sweep.hit != targets.mask)
        {
            // Unified swept weapon segment check + direct aimed wrist assist:
            // test the real blade motion segment first, then the player's direct crosshair aim line
            // (so a blade entering high/side on a neighboring body part never steals an aimed wrist cut).
            const unsigned direct = sweep.hit;
            if (sweepInfo->mHasSweepSegment)
                sweep.traceSegment(sweepInfo->mSweepFrom - origin, sweepInfo->mSweepTo - origin);
            if (sweep.hit != targets.mask)
                sweep.trace(aim, reach);
            if (competingCut && !sweep.hit)
                return 0u;
            for (const auto& zone : sweep.zones)
                if ((sweep.hit & zone.mask) && !(direct & zone.mask)
                    && !clearMeleeContact(*world, origin, origin + (zone.a + zone.b) * .5f, target))
                    sweep.hit &= ~zone.mask;
        }
        else if (!fromSweep && Settings::game().mBrutalMeleeGeometry && sweep.hit != targets.mask)
        {
            const unsigned direct = sweep.hit;
            sweep.trace(aim, reach);
            // A distant edge of the fan must not steal an aimed head, leg
            // or upper-arm cut. Waist overlaps are settled below instead.
            if (competingCut && !sweep.hit)
                return 0u;
            auto across = aim ^ osg::Vec3f(0, 0, 1);
            if (sweep.hit != targets.mask && across.normalize() > .001f)
            {
                const auto up = across ^ aim;
                const auto swing = type == ESM::Weapon::AT_Slash ? "slash" : "chop";
                visitCutRays(swing, getSwingShape(), [&](const osg::Vec2f& offset) {
                    if (sweep.hit != targets.mask)
                        sweep.trace(swingDirection(aim, across, up, offset), reach);
                });
            }
            // Only the accepted contact was already checked against scenery.
            for (const auto& zone : sweep.zones)
                if ((sweep.hit & zone.mask) && !(direct & zone.mask)
                    && !clearMeleeContact(*world, origin, origin + (zone.a + zone.b) * .5f, target))
                    sweep.hit &= ~zone.mask;
        }
        const osg::Vec3f waist = waistCenter ? *waistCenter - origin : osg::Vec3f();
        return sweep.select(aim, waistCenter ? &waist : nullptr);
    }

    std::pair<MWWorld::Ptr, osg::Vec3f> getVanillaHitContact(const MWWorld::Ptr& actor, float reach)
    {
        // Lasciate ogne speranza, voi ch'entrate
        MWWorld::Ptr result;
        osg::Vec3f hitPos;
        float minDist = std::numeric_limits<float>::max();
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Store<ESM::GameSetting>& store = world->getStore().get<ESM::GameSetting>();

        // These GMSTs are not in degrees. They're tolerance angle sines multiplied by 90.
        // With the default values of 60, the actual tolerance angles are roughly 41.8 degrees.
        // Don't think too hard about it. In this place, thinking can cause permanent damage to your mental health.
        const float fCombatAngleXY = store.find("fCombatAngleXY")->mValue.getFloat() / 90.f;
        const float fCombatAngleZ = store.find("fCombatAngleZ")->mValue.getFloat() / 90.f;

        const ESM::Position& posdata = actor.getRefData().getPosition();
        const osg::Vec3f actorPos(posdata.asVec3());
        const osg::Vec3f actorDirXY = osg::Quat(posdata.rot[2], osg::Vec3(0, 0, -1)) * osg::Vec3f(0, 1, 0);
        // Only the player can look up, apparently.
        const float actorVerticalAngle = actor == getPlayer() ? -std::sin(posdata.rot[0]) : 0.f;
        const float actorEyeLevel = world->getHalfExtents(actor, true).z() * 2.f * 0.85f;
        const osg::Vec3f actorEyePos{ actorPos.x(), actorPos.y(), actorPos.z() + actorEyeLevel };
        const bool canMoveByZ = canActorMoveByZAxis(actor);

        // The player can target any active actor, non-playable actors only target their targets
        std::vector<MWWorld::Ptr> targets;
        if (actor != getPlayer())
            actor.getClass().getCreatureStats(actor).getAiSequence().getCombatTargets(targets);
        else
            MWBase::Environment::get().getMechanicsManager()->getActorsInRange(
                actorPos, static_cast<float>(Settings::game().mActorsProcessingRange), targets);

        for (MWWorld::Ptr& target : targets)
        {
            if (actor == target || target.getClass().getCreatureStats(target).isDead())
                continue;

            const float dist = getDistanceToBounds(actor, target);
            if (dist >= minDist || !isInMeleeReach(actor, target, reach))
                continue;

            const osg::Vec3f targetPos(target.getRefData().getPosition().asVec3());

            // Horizontal angle checks.
            osg::Vec2f actorToTargetXY{ targetPos.x() - actorPos.x(), targetPos.y() - actorPos.y() };
            actorToTargetXY.normalize();

            // Use dot product to check if the target is behind first...
            if (actorToTargetXY.x() * actorDirXY.x() + actorToTargetXY.y() * actorDirXY.y() <= 0.f)
                continue;

            // And then perp dot product to calculate the hit angle sine.
            // This gives us a horizontal hit range of [-asin(fCombatAngleXY / 90); asin(fCombatAngleXY / 90)]
            if (std::abs(actorToTargetXY.x() * actorDirXY.y() - actorToTargetXY.y() * actorDirXY.x()) > fCombatAngleXY)
                continue;

            // Vertical angle checks. Nice cliff racer hack, Todd.
            if (!canMoveByZ)
            {
                // The idea is that the body should always be possible to hit.
                // fCombatAngleZ is the tolerance for hitting the target's feet or head.
                osg::Vec3f actorToTargetFeet = targetPos - actorEyePos;
                osg::Vec3f actorToTargetHead = actorToTargetFeet;
                actorToTargetFeet.normalize();
                actorToTargetHead.z() += world->getHalfExtents(target, true).z() * 2.f;
                actorToTargetHead.normalize();

                if (actorVerticalAngle - actorToTargetHead.z() > fCombatAngleZ
                    || actorVerticalAngle - actorToTargetFeet.z() < -fCombatAngleZ)
                    continue;
            }

            // Gotta use physics somehow!
            if (!world->getLOS(actor, target))
                continue;

            minDist = dist;
            result = target;
        }

        // This hit position is currently used for spawning the blood effect.
        // Morrowind does this elsewhere, but roughly at the same time
        // and it would be hard to track the original hit results outside of this function
        // without code duplication
        // The idea is to use a random point on a plane in front of the target
        // that is defined by its width and height
        if (!result.isEmpty())
        {
            osg::Vec3f resultPos(result.getRefData().getPosition().asVec3());
            osg::Vec3f dirToActor = actorPos - resultPos;
            dirToActor.normalize();

            hitPos = resultPos + dirToActor * world->getHalfExtents(result).y();
            // -25% to 25% of width
            float xOffset = Misc::Rng::deviate(0.f, 0.25f, world->getPrng());
            // 20% to 100% of height
            float zOffset = Misc::Rng::deviate(0.6f, 0.4f, world->getPrng());
            hitPos.x() += world->getHalfExtents(result).x() * 2.f * xOffset;
            hitPos.z() += world->getHalfExtents(result).z() * 2.f * zOffset;
        }

        return std::make_pair(result, hitPos);
    }

    std::pair<MWWorld::Ptr, osg::Vec3f> getHitContact(
        const MWWorld::Ptr& actor, float reach, int* contactPart, std::string_view swing)
    {
        if(contactPart)*contactPart=-1;
        if (!Settings::game().mBrutalMeleeGeometry)
        {
            return getVanillaHitContact(actor, reach);
        }
        // Lasciate ogne speranza, voi ch'entrate
        MWWorld::Ptr result;
        osg::Vec3f hitPos;
        float minDist = std::numeric_limits<float>::max();
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Store<ESM::GameSetting>& store = world->getStore().get<ESM::GameSetting>();

        const auto [aimOrigin,aimDirection] = getMeleeAim(actor);
        const auto clearContact = [&](const osg::Vec3f& point, const MWWorld::Ptr& target) {
            return clearMeleeContact(*world, aimOrigin, point, target);
        };
        if (Settings::game().mBrutalMeleeGeometry && actor == getPlayer())
        {
            // Vanilla reach is measured from actor bounds, not its center.
            // Retain that allowance while requiring a real surface on the stroke.
            const float length = reach+world->getHalfExtents(actor).y();
            const SwingShape shape = getSwingShape();
            const bool reverseSlash = actor.getClass().getCreatureStats(actor).mBrutalSlashRight;
            std::vector<osg::Vec2f> fan{ osg::Vec2f() };
            std::vector<MWWorld::Ptr> candidates;
            bool guardInRange = false;
            if (!swing.empty())
            {
                // Air swings cast nothing: a fan only runs with a living actor in reach.
                std::vector<MWWorld::Ptr> nearby;
                MWBase::Environment::get().getMechanicsManager()->getActorsInRange(
                    actor.getRefData().getPosition().asVec3(), length * 2.f, nearby);
                for (const MWWorld::Ptr& other : nearby)
                    if (other != actor && !other.getClass().getCreatureStats(other).isDead())
                    {
                        if (isInMeleeReach(actor, other, reach))
                        {
                            // Controllers remove recoil before updating the base pose. The player
                            // strikes before the render traversal puts it back. Use the same bent
                            // skeleton for the surface query and the ensuing wound classification.
                            if (auto* animation = dynamic_cast<MWRender::ActorAnimation*>(world->getAnimation(other)))
                                animation->applyHitPose();
                            candidates.push_back(other);
                        }
                        guardInRange = guardInRange || hasAdaptiveGuardMesh(other);
                    }
                if (candidates.empty() && !guardInRange)
                    return {};
                fan = getSwingFan(swing, shape, reverseSlash);
            }
            osg::Vec3f right = aimDirection ^ osg::Vec3f(0, 0, 1);
            if (right.normalize() < 1e-3f)
                right = osg::Quat(actor.getRefData().getPosition().rot[2], osg::Vec3f(0, 0, -1)) * osg::Vec3f(1, 0, 0);
            const osg::Vec3f up = right ^ aimDirection;
            struct BodyPoint { std::string_view bone; int part; };
            static constexpr std::array<BodyPoint, 13> bodyPoints{ {
                { "Bip01 Head", ESM::PRT_Head }, { "Bip01 Neck", ESM::PRT_Neck },
                { "Bip01 Spine2", ESM::PRT_Cuirass }, { "Bip01 Spine1", ESM::PRT_Cuirass },
                { "Bip01 Pelvis", ESM::PRT_Groin }, { "Bip01 L UpperArm", ESM::PRT_LUpperarm },
                { "Bip01 R UpperArm", ESM::PRT_RUpperarm }, { "Bip01 L Forearm", ESM::PRT_LForearm },
                { "Bip01 R Forearm", ESM::PRT_RForearm }, { "Bip01 L Thigh", ESM::PRT_LLeg },
                { "Bip01 R Thigh", ESM::PRT_RLeg }, { "Bip01 L Calf", ESM::PRT_LKnee },
                { "Bip01 R Calf", ESM::PRT_RKnee } } };
            constexpr float bodyRadius = 20.f;
            if (actor.getClass().getCreatureStats(actor).mBrutalSlideAttack && swing == "slash")
            {
                // Folded limbs can fall between the regular six-degree rays.
                // Their current bones add samples inside the same visible stroke;
                // only a rendered surface hit below can authenticate the contact.
                for (const MWWorld::Ptr& target : candidates)
                {
                    const MWRender::Animation* animation = world->getAnimation(target);
                    if (const auto* npc = dynamic_cast<const MWRender::NpcAnimation*>(animation))
                        if (npc->getBodyAwarenessAnimation())
                            animation = npc->getBodyAwarenessAnimation();
                    if (!animation)
                        continue;
                    for (const BodyPoint& body : bodyPoints)
                    {
                        const auto bone = animation->getBoneWorldMatrix(body.bone);
                        if (!bone)
                            continue;
                        const osg::Vec3f offset = bone->getTrans() - aimOrigin;
                        const float forward = offset * aimDirection;
                        if (!(forward > 0.f) || offset.length() > length + bodyRadius)
                            continue;
                        const float yaw = osg::RadiansToDegrees(std::atan2(offset * right, forward));
                        const float pitch = osg::RadiansToDegrees(
                            std::atan2(offset * up, std::hypot(forward, offset * right)));
                        if (std::isfinite(yaw) && std::isfinite(pitch) && std::abs(yaw) <= shape.mYaw
                            && std::abs(pitch) <= std::min(8.f, shape.mPitch))
                            fan.emplace_back(yaw, pitch);
                    }
                }
                std::stable_sort(fan.begin(), fan.end(), [&](const osg::Vec2f& a, const osg::Vec2f& b) {
                    return getSwingCost(swing, a.x(), a.y(), reverseSlash)
                        < getSwingCost(swing, b.x(), b.y(), reverseSlash);
                });
                fan.erase(std::unique(fan.begin(), fan.end()), fan.end());
            }
            const bool skipRagdollsInFan = std::none_of(candidates.begin(), candidates.end(), [&](const MWWorld::Ptr& c) {
                const MWRender::Animation* anim = world->getAnimation(c);
                return anim && anim->isRagdollPose();
            });
            std::pair<MWWorld::Ptr, osg::Vec3f> firstContact;
            const auto rayEnd = [&](const osg::Vec2f& offset) {
                return aimOrigin + swingDirection(aimDirection, right, up, offset) * length;
            };
            const auto accept = [&](const MWWorld::Ptr& target, int part, const osg::Vec3f& point) {
                if (target.isEmpty() || !target.getClass().isActor() || target.getClass().getCreatureStats(target).isDead()
                    || (!isInMeleeReach(actor, target, reach) && !isAdaptiveGuardSurface(target, part))
                    || !clearContact(point, target))
                    return false;
                if (contactPart)
                    *contactPart = part;
                firstContact = { target, point };
                return true;
            };

            if (!skipRagdollsInFan || fan.size() == 1)
            {
                // A live ragdoll may only have a hidden Jolt body. Keep the world query for it.
                for (const auto& offset : fan)
                {
                    MWPhysics::RayCastingResult contact;
                    if (world->castRenderingRay(contact, aimOrigin, rayEnd(offset), true, false, false, {}, true,
                            skipRagdollsInFan)
                        && accept(contact.mHitObject, contact.mHitPart, contact.mHitPos))
                        return firstContact;
                }
            }
            else
            {
                std::vector<osg::Vec3f> ends;
                ends.reserve(fan.size());
                for (const auto& offset : fan)
                    ends.push_back(rayEnd(offset));
                world->getRenderingManager()->castPlayerMeleeRays(
                    aimOrigin, ends, [&](const MWRender::RenderingManager::RayResult& hit) {
                        auto target = hit.mHitObject;
                        if (target.isEmpty() && hit.mHitRefnum.isSet())
                            target = MWBase::Environment::get().getWorldModel()->getPtr(hit.mHitRefnum);
                        return accept(target, hit.mHitPart, hit.mHitPointWorld);
                    });
            }
            if (!firstContact.first.isEmpty())
                return firstContact;
            // No ray touched a surface: accept a body whose skeleton lies inside the
            // swing area. The point nearest the stroke is the contact.
            MWWorld::Ptr best;
            osg::Vec3f bestPoint;
            int bestPart = -1;
            float bestAngle = std::numeric_limits<float>::max();
            const auto consider = [&](const MWWorld::Ptr& target, const osg::Vec3f& point, int part) {
                const osg::Vec3f offset = point - aimOrigin;
                const float forward = offset * aimDirection;
                if (forward <= 0.f || offset.length() > length + bodyRadius)
                    return;
                const float yaw = osg::RadiansToDegrees(std::atan2(offset * right, forward));
                const float pitch = osg::RadiansToDegrees(
                    std::atan2(offset * up, std::hypot(forward, offset * right)));
                const float angle = getSwingCost(swing, yaw, pitch, reverseSlash);
                if (angle < bestAngle && isInSwingArea(swing, shape, yaw, pitch) && clearContact(point,target))
                {
                    best = target;
                    bestPoint = point;
                    bestPart = part;
                    bestAngle = angle;
                }
            };
            for (const MWWorld::Ptr& target : candidates)
            {
                if (!world->getLOS(actor, target))
                    continue;
                const MWRender::Animation* animation = world->getAnimation(target);
                if (const auto* npc = dynamic_cast<const MWRender::NpcAnimation*>(animation))
                    if (npc->getBodyAwarenessAnimation())
                        animation = npc->getBodyAwarenessAnimation();
                bool skeleton = false;
                if (animation)
                {
                    for (const BodyPoint& body : bodyPoints)
                        if (const auto bone = animation->getBoneWorldMatrix(body.bone))
                        {
                            consider(target, bone->getTrans(), body.part);
                            skeleton = true;
                        }
                    // The head bone sits at the skull base; the skull centre lies above it.
                    const auto head = animation->getBoneWorldMatrix("Bip01 Head");
                    const auto neck = animation->getBoneWorldMatrix("Bip01 Neck");
                    if (head && neck)
                        consider(target, head->getTrans() + (head->getTrans() - neck->getTrans()) * .6f, ESM::PRT_Head);
                }
                if (!skeleton)
                    consider(target, target.getRefData().getPosition().asVec3()
                        + osg::Vec3f(0, 0, world->getHalfExtents(target, true).z()), -1);
            }
            if (!best.isEmpty())
            {
                MWPhysics::RayCastingResult barrier;
                if (world->castRenderingRay(barrier, aimOrigin, bestPoint, true, false, false, {}, true, true)
                    && isAdaptiveGuardSurface(barrier.mHitObject, barrier.mHitPart)
                    && clearContact(barrier.mHitPos, barrier.mHitObject))
                {
                    if (contactPart)
                        *contactPart = barrier.mHitPart;
                    return { barrier.mHitObject, barrier.mHitPos };
                }
                if(contactPart)*contactPart=bestPart;
                return {best,bestPoint};
            }
            return {};
        }

        // A target can back out of the committed swing during the windup.
        // Cap only actual paired NPC strikes, after the classic and player
        // paths. Keep the usual target, reach, cover and guard tests below.
        if (!swing.empty() && usesNpcMelee(actor))
        {
            if (const auto* animation = world->getAnimation(actor))
            {
                const float limit = NpcPairedCombat::reach(actor, *animation, swing);
                if (limit > 0.f)
                    minDist = limit;
            }
        }

        // These GMSTs are not in degrees. They're tolerance angle sines multiplied by 90.
        // With the default values of 60, the actual tolerance angles are roughly 41.8 degrees.
        // Don't think too hard about it. In this place, thinking can cause permanent damage to your mental health.
        const float fCombatAngleXY = store.find("fCombatAngleXY")->mValue.getFloat() / 90.f;
        const float fCombatAngleZ = store.find("fCombatAngleZ")->mValue.getFloat() / 90.f;

        const ESM::Position& posdata = actor.getRefData().getPosition();
        const osg::Vec3f actorPos(posdata.asVec3());
        const osg::Vec3f actorDirXY = osg::Quat(posdata.rot[2], osg::Vec3(0, 0, -1)) * osg::Vec3f(0, 1, 0);
        // Only the player can look up, apparently.
        const float actorVerticalAngle = actor == getPlayer() ? -std::sin(posdata.rot[0]) : 0.f;
        const float actorEyeLevel = world->getHalfExtents(actor, true).z() * 2.f * 0.85f;
        const osg::Vec3f actorEyePos{ actorPos.x(), actorPos.y(), actorPos.z() + actorEyeLevel };
        const bool canMoveByZ = canActorMoveByZAxis(actor);

        // The player can target any active actor, non-playable actors only target their targets
        std::vector<MWWorld::Ptr> targets;
        if (actor != getPlayer())
            actor.getClass().getCreatureStats(actor).getAiSequence().getCombatTargets(targets);
        else
            MWBase::Environment::get().getMechanicsManager()->getActorsInRange(
                actorPos, static_cast<float>(Settings::game().mActorsProcessingRange), targets);

        for (MWWorld::Ptr& target : targets)
        {
            if (actor == target || target.getClass().getCreatureStats(target).isDead())
                continue;

            const float dist = getDistanceToBounds(actor, target);
            if (dist >= minDist || !isInMeleeReach(actor, target, reach))
                continue;

            const osg::Vec3f targetPos(target.getRefData().getPosition().asVec3());

            // Horizontal angle checks.
            osg::Vec2f actorToTargetXY{ targetPos.x() - actorPos.x(), targetPos.y() - actorPos.y() };
            actorToTargetXY.normalize();

            // Use dot product to check if the target is behind first...
            if (actorToTargetXY.x() * actorDirXY.x() + actorToTargetXY.y() * actorDirXY.y() <= 0.f)
                continue;

            // And then perp dot product to calculate the hit angle sine.
            // This gives us a horizontal hit range of [-asin(fCombatAngleXY / 90); asin(fCombatAngleXY / 90)]
            if (std::abs(actorToTargetXY.x() * actorDirXY.y() - actorToTargetXY.y() * actorDirXY.x()) > fCombatAngleXY)
                continue;

            // Vertical angle checks. Nice cliff racer hack, Todd.
            if (!canMoveByZ)
            {
                // The idea is that the body should always be possible to hit.
                // fCombatAngleZ is the tolerance for hitting the target's feet or head.
                osg::Vec3f actorToTargetFeet = targetPos - actorEyePos;
                osg::Vec3f actorToTargetHead = actorToTargetFeet;
                actorToTargetFeet.normalize();
                actorToTargetHead.z() += world->getHalfExtents(target, true).z() * 2.f;
                actorToTargetHead.normalize();

                if (actorVerticalAngle - actorToTargetHead.z() > fCombatAngleZ
                    || actorVerticalAngle - actorToTargetFeet.z() < -fCombatAngleZ)
                    continue;
            }

            // Gotta use physics somehow!
            if (!world->getLOS(actor, target))
                continue;

            minDist = dist;
            result = target;
        }

        if (!result.isEmpty())
        {
            // AI still chooses its combat target by the existing rules, then
            // resolves a deterministic aimed torso contact instead of a random
            // blood position. The actual current mesh can intercept with a shield.
            const osg::Vec3f target = meleeTorsoPosition(result);
            osg::Vec3f direction=target-aimOrigin;
            const float distance=direction.normalize();
            if(distance<.01f)return {};
            const osg::Vec3f end=target+direction*(world->getHalfExtents(result).y()+16.f);
            const std::array<MWWorld::Ptr,1> ignore{actor};
            MWPhysics::RayCastingResult contact;
            const MWRender::Animation* resultAnim = world->getAnimation(result);
            const bool skipRagdolls = !resultAnim || !resultAnim->isRagdollPose();
            const bool rendered = world->castRenderingRay(
                contact, aimOrigin, end, false, false, false, ignore, true, skipRagdolls);
            if(rendered && contact.mHitObject==result && clearContact(contact.mHitPos,result))
            {
                if(contactPart)*contactPart=contact.mHitPart;
                return {result,contact.mHitPos};
            }
            if(result==getPlayer())
            {
                // The FP torso is intentionally hidden. Its physical body still
                // receives AI blows; a visible shield above was tested first,
                // without the broader character capsule hiding its real surface.
                const auto body=world->getRayCasting()->castRay(aimOrigin,end,{actor},{result},MWPhysics::Layers::ACTOR);
                if(body.mHit && body.mHitObject==result && clearContact(body.mHitPos,result)
                    && (!rendered || (contact.mHitPos-aimOrigin).length()+.05f>=(body.mHitPos-aimOrigin).length()))
                {
                    if(contactPart)*contactPart=ESM::PRT_Cuirass;
                    return {result,body.mHitPos};
                }
            }
            return {};
        }

        return std::make_pair(result, hitPos);
    }

    bool friendlyHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target, bool complain)
    {
        const MWWorld::Ptr& player = getPlayer();
        if (attacker != player)
            return false;

        std::set<MWWorld::Ptr> followersAttacker;
        MWBase::Environment::get().getMechanicsManager()->getActorsSidingWith(attacker, followersAttacker);
        if (followersAttacker.find(target) == followersAttacker.end())
            return false;

        MWMechanics::CreatureStats& statsTarget = target.getClass().getCreatureStats(target);
        if (statsTarget.getAiSequence().isInCombat())
            return true;
        statsTarget.friendlyHit();
        if (statsTarget.getFriendlyHits() >= 4)
            return false;

        if (complain)
            MWBase::Environment::get().getDialogueManager()->say(target, ESM::RefId::stringRefId("hit"));
        return true;
    }

}
