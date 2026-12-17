#ifndef OPENMW_ESM_WRISTWOUND_H
#define OPENMW_ESM_WRISTWOUND_H

#include <array>

namespace ESM
{
    // Actor-local lifetime on the same saved simulation clock as BFLE.
    // The hands are independent of the corpse pose, even before death.
    struct WristWound
    {
        double mStart = 0;
        double mDeadline = 0;
        bool mPowered = false;
        // World position and unit quaternion per hand. Zero until the first physics step.
        std::array<float, 14> mHands{};
        bool active() const { return mDeadline > 0; }
    };
}

#endif
