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
