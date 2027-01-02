#ifndef OPENMW_MWPHYSICS_FALLINGIMPACT_H
#define OPENMW_MWPHYSICS_FALLINGIMPACT_H

#include <algorithm>
#include <cmath>

namespace MWPhysics::FallingImpact
{
    // At 627.2 units/s² this takes about 13 units of free fall, and stays above
    // the 120 u/s walking push speed cap for furniture. A grazing contact or an
    // actor walking/jumping into a resting object does not count.
    constexpr float MinimumSpeed = 125.f;
    constexpr float StandingMass = 64.f;
    constexpr float MinimumMass = 3.f;
    constexpr float MinimumMomentum = 1400.f;
    constexpr float LateralKnockdownMass = 10.f;
    constexpr float LateralKnockdownMomentum = 3400.f;
    constexpr float LateralKnockdownTransfer = 44.f;
    // Minimum motion required for a kicked/impulsed prop to register a hit on an actor.
    constexpr float KickedMinimumSpeed = 65.f;
    constexpr float KickedMinimumApproach = 45.f;
    constexpr float KickedMinimumClosing = 30.f;

    enum class Reaction
    {
        None,
        Stagger,
        Knockdown,
    };

    inline bool fromAbove(float normalZ, float height, float halfHeight, float downSpeed, float closingSpeed)
    {
        return normalZ >= .4f && height >= .4f * halfHeight && downSpeed >= MinimumSpeed
            && closingSpeed >= MinimumSpeed && std::isfinite(downSpeed) && std::isfinite(closingSpeed);
    }

    inline bool directImpact(float sourceIntoActor, float closingSpeed)
    {
        return sourceIntoActor >= MinimumSpeed && closingSpeed >= MinimumSpeed
            && std::isfinite(sourceIntoActor) && std::isfinite(closingSpeed);
    }

    inline bool kickedImpact(float speed, float intoTarget, float closingSpeed)
    {
        return speed >= KickedMinimumSpeed && intoTarget >= KickedMinimumApproach
            && closingSpeed >= KickedMinimumClosing && std::isfinite(speed) && std::isfinite(intoTarget)
            && std::isfinite(closingSpeed);
    }

    // Energy-weighted momentum for thrown/kicked non-weapon props: scales smoothly with
    // both mass and impact speed (and indirectly with Strength via launch velocity)
    // without a high flat floor or early saturation cap. Light objects (< 1.0 mass) scale
    // linearly so tiny clutter (darts, knives, forks, quills) isn't inflated by mass^0.65.
    inline float objectHitDamage(float mass, float speed, bool headHit, bool adrenaline)
    {
        if (!std::isfinite(mass) || !std::isfinite(speed) || mass <= 0.f || speed <= 0.f)
            return 0.f;
        const float clampedMass = std::clamp(mass, 0.04f, 500.f);
        const float massScale = clampedMass < 1.f ? clampedMass : std::pow(clampedMass, 0.65f);
        const float raw = 4.2f * massScale * std::pow(speed / 500.f, 1.15f);
        if (adrenaline)
        {
            float damage = std::clamp(raw * 1.35f + 4.f, 8.f, 64.f);
            if (headHit)
                damage = std::min(88.f, damage * 1.45f);
            return damage;
        }
        float damage = std::clamp(raw, 0.25f, 48.f);
        if (headHit)
            damage = std::min(72.f, damage * 1.65f);
        return damage;
    }

    inline float objectHitFatigueDamage(float mass, float speed, bool headHit, bool adrenaline)
    {
        if (!std::isfinite(mass) || !std::isfinite(speed) || mass <= 0.f || speed <= 0.f)
            return 0.f;
        const float clampedMass = std::clamp(mass, 0.1f, 500.f);
        float fatigue = 8.f + 5.5f * std::pow(clampedMass, 0.55f) * std::pow(speed / 500.f, 1.1f);
        if (headHit)
            fatigue *= 1.4f;
        if (adrenaline)
            fatigue *= 1.35f;
        return std::clamp(fatigue, 10.f, 65.f);
    }

    inline float weaponHitDamage(float weaponWeight, float speed, bool headHit, bool adrenaline)
    {
        if (!std::isfinite(weaponWeight) || !std::isfinite(speed) || speed <= 0.f)
            return 0.f;
        const float w = std::clamp(weaponWeight, 1.f, 90.f);
        const float speedScale = std::clamp(speed / 1200.f, 0.35f, 1.60f);
        float damage = (12.f + std::sqrt(w) * 4.8f) * speedScale;
        if (headHit)
            damage *= 1.75f;
        if (adrenaline)
            damage *= 1.45f;
        return std::clamp(damage, 8.f, 88.f);
    }

    // Momentum along the closing direction. A crate can topple someone from
    // a modest height, but loose clutter and light fragments should not.
    inline float transfer(float mass, float speed, float targetMass = StandingMass)
    {
        if (!(mass >= MinimumMass && speed >= MinimumSpeed && mass * speed >= MinimumMomentum && targetMass > 0.f)
            || !std::isfinite(mass) || !std::isfinite(speed) || !std::isfinite(targetMass))
            return 0.f;
        return std::min(165.f, speed * (mass / (targetMass + mass)));
    }

    inline Reaction evaluate(float mass, float speed, bool overhead, float targetMass = StandingMass)
    {
        const float transferred = transfer(mass, speed, targetMass);
        if (transferred <= 0.f)
            return Reaction::None;
        if (overhead)
            return Reaction::Knockdown;
        if (mass >= LateralKnockdownMass && mass * speed >= LateralKnockdownMomentum
            && transferred >= LateralKnockdownTransfer)
            return Reaction::Knockdown;
        return Reaction::Stagger;
    }
}

#endif
