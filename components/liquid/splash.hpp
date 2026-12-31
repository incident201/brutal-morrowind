#ifndef OPENMW_COMPONENTS_LIQUID_SPLASH_H
#define OPENMW_COMPONENTS_LIQUID_SPLASH_H

#include "simulation.hpp"

namespace Liquid
{
    float milliliters(float radiusMm);

    // Local to a single event and purpose. Sampling mist never advances a
    // trajectory or the game RNG. Use the high 24 bits for exact float conversion.
    struct Random
    {
        std::uint32_t state;
        float unit() { return float(mix(state += 0x9e3779b9u) >> 8) * (1.f / 16777216.f); }
        float between(float a, float b) { return a + (b - a) * unit(); }
    };
}

#endif
