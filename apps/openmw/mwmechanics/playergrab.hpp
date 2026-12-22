#ifndef OPENMW_MWMECHANICS_PLAYERGRAB_H
#define OPENMW_MWMECHANICS_PLAYERGRAB_H

#include <algorithm>
#include <cmath>

#include <components/misc/constants.hpp>

#include "brutalcounter.hpp"

namespace MWMechanics::BrutalGrab
{
    constexpr float MinimumStrength = 90.f;
    constexpr double Cooldown = 12.;
    constexpr float ApproachTime = 2.2f;
    constexpr float ApproachRange = 320.f;

    constexpr float armLength(float halfHeight)
    {
        return .85f * halfHeight;
    }

    constexpr float Speed = 370.f;
    constexpr float LiftSpeed = 145.f;
    constexpr float ShortSpeed = 250.f;
    // Clearance up to first foot contact, before sliding/rolling takes over.
    constexpr float FlightTime = .6f;

    inline bool vulnerable(bool exhausted, float health, float maximum)
    {
        return exhausted && health > 0.f && maximum > 0.f && health * 10.f <= maximum * 9.f;
    }

    inline bool able(float strength, float fatigue, float maximum)
    {
        return strength >= MinimumStrength && BrutalCounter::hasReserve(fatigue, maximum);
    }

    inline float flightHeight(float t)
    {
        return t * (LiftSpeed - .5f * Constants::GravityUnits * t);
    }

    // Follow consecutive supports. A staircase that descends an entire storey
    // still has a tread below every sample. Require a sustained drop across
    // the whole width of the body and a known lower floor or water surface.
    template <class Sample>
    float dropAlong(float reach, float halfHeight, Sample&& sample)
    {
        const int steps = std::max(3, static_cast<int>(std::ceil(reach / (halfHeight * .25f))));
        float floor = 0.f, edge = 0.f, depth = 0.f;
        for (int step = 1; step <= steps; ++step)
        {
            const float distance = reach * step / steps;
            const auto next = sample(distance, floor);
            if (!next)
                return 0.f;
            if (depth > 0.f)
            {
                if (edge - *next < .65f * halfHeight)
                    depth = 0.f;
                else
                    depth = std::min(depth, edge - *next);
            }
            if (depth == 0.f && floor - *next >= .65f * halfHeight && step < steps)
            {
                edge = floor;
                depth = floor - *next;
            }
            floor = *next;
        }
        return depth;
    }
}

#endif
