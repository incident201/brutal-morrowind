#ifndef OPENMW_ESM_WRISTWOUND_H
#define OPENMW_ESM_WRISTWOUND_H

#include <array>
#include <cstdint>

namespace ESM
{
    // Actor-local lifetime on the same saved simulation clock as BFLE.
    // The hands are independent of the corpse pose, even before death.
    struct WristWound
    {
        double mStart = 0;
        double mDeadline = 0;
        bool mPowered = false;
        // Bit 0 = left hand, bit 1 = right hand (3 = both). Zero defaults to both on legacy saves.
        std::uint8_t mMask = 0;
        // World position and unit quaternion per hand. Zero until the first physics step.
        std::array<float, 14> mHands{};
        bool active() const { return mDeadline > 0; }
        unsigned resolvedMask() const { return active() ? ((mMask & 3u) ? (mMask & 3u) : 3u) : 0u; }
        bool hasLeft() const { return (resolvedMask() & 1u) != 0u; }
        bool hasRight() const { return (resolvedMask() & 2u) != 0u; }
        unsigned handCutMask() const
        {
            const unsigned m = resolvedMask();
            return ((m & 1u) ? 64u : 0u) | ((m & 2u) ? 128u : 0u);
        }
    };
}

#endif
