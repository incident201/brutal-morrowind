#ifndef OPENMW_MWMECHANICS_BRUTALHITREACTION_H
#define OPENMW_MWMECHANICS_BRUTALHITREACTION_H

#include "brutalnpccombat.hpp"

namespace MWMechanics::BrutalHitReaction
{
    constexpr double LightRecoveryWindow = .8;
    constexpr double MaximumReplyProtection = 2.;

    struct State
    {
        bool mLightReaction = false;
        double mProtectedUntil = 0.;
        double mReplyUntil = 0.;
        bool mReplyUsed = false;
        double mCounterUntil = 0.;
        bool mHeavyReaction = false;
        double mHeavyProtectedUntil = 0.;

        bool allows(bool weak, bool light, double now) const
        {
            return !weak && (light
                ? (!mLightReaction && now >= mProtectedUntil && now >= mReplyUntil && now >= mCounterUntil)
                : now >= mHeavyProtectedUntil);
        }

        void observe(bool reacting, bool attacking, double now)
        {
            if (mHeavyReaction && !reacting)
            {
                mHeavyReaction = false;
                mHeavyProtectedUntil = now + BrutalNpcCombat::HeavyReplyWindow;
            }
            if (mLightReaction && !reacting)
            {
                mLightReaction = false;
                mProtectedUntil = now + LightRecoveryWindow;
                mReplyUsed = false;
            }
            if (!attacking || reacting)
                mReplyUntil = 0.;
            if (!reacting && !mLightReaction && !mReplyUsed && now < mProtectedUntil && attacking)
            {
                // Let the first ordinary reply finish even if its windup starts
                // near the end of the window. A stuck charge cannot own immunity.
                mReplyUsed = true;
                mReplyUntil = now + MaximumReplyProtection;
            }
        }
    };
}

#endif
