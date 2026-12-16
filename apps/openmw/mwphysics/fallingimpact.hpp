#ifndef OPENMW_MWPHYSICS_FALLINGIMPACT_H
#define OPENMW_MWPHYSICS_FALLINGIMPACT_H

#include <algorithm>
#include <cmath>

namespace MWPhysics::FallingImpact
{
    // At 627.2 units/s² this takes about 13 units of free fall. A grazing
    // contact or an actor jumping up into a resting object does not count.
    constexpr float MinimumSpeed = 125.f;

    inline bool fromAbove(float normalZ, float height, float halfHeight, float downSpeed, float closingSpeed)
    {
        return normalZ >= .4f && height >= .4f * halfHeight && downSpeed >= MinimumSpeed
            && closingSpeed >= MinimumSpeed && std::isfinite(downSpeed) && std::isfinite(closingSpeed);
    }

    // Momentum along the closing direction. A crate can topple someone from
    // a modest height, but loose clutter and light fragments should not.
    inline float transfer(float mass, float speed)
    {
        if (!(mass >= 3.f && speed >= MinimumSpeed && mass * speed >= 1400.f)
            || !std::isfinite(mass) || !std::isfinite(speed))
            return 0.f;
        constexpr float standingMass = 64.f;
        return std::min(165.f, speed * (mass / (standingMass + mass)));
    }
}

#endif
