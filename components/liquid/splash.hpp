#ifndef OPENMW_COMPONENTS_LIQUID_SPLASH_H
#define OPENMW_COMPONENTS_LIQUID_SPLASH_H

#include "simulation.hpp"

#include <algorithm>

namespace Liquid
{
    float milliliters(float radiusMm);

    // A slowly fed patch stays local. A single deep impact can exceed
    // this footprint, both by spreading and by ejecting coherent lobes.
    constexpr float filmRadiusMetres = .45f;
    float filmCapacity(const Material& material);

    // Keep an outgoing portion clear of its own temporary receiver.
    void depart(Drop& drop, float age, const Contact& contact);

    // Clip a scenery sweep to the first free surface. The fraction refers
    // to the centre of the moving body, the contact lies on the receiver.
    void intersectWater(SweepHit& hit, const Vec& from, const Vec& to, float size, const Spheroid& shape, float level,
        float solidFraction);

    // Amounts stored on drops are floats. Compute the smaller part as
    // the difference of two nearby representable values so both stored
    // portions sum to the original, even after many successive splits.
    struct Portion
    {
        float remaining, taken;
        Portion(float total, float request)
            : remaining(std::clamp(total - request, 0.f, total))
            , taken(total - remaining)
        {
        }
    };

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
