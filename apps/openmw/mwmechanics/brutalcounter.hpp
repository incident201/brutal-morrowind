#ifndef OPENMW_MWMECHANICS_BRUTALCOUNTER_H
#define OPENMW_MWMECHANICS_BRUTALCOUNTER_H

namespace MWMechanics::BrutalCounter
{
    constexpr double ReactionTime = .25;
    constexpr double ReservationTime = 1.5;
    constexpr double MinimumReserve = .15;

    constexpr bool hasReserve(float current, float maximum)
    {
        // Round once to the stat's precision. A float multiplier rejects
        // 60/400, while dividing the pool can reject 44.85/299.
        return current >= 1.f && maximum > 0.f && current >= static_cast<float>(maximum * MinimumReserve);
    }

    enum class Phase { None, Reaction, Ready, Committed };

    struct State
    {
        Phase mPhase = Phase::None;
        bool mConsumed = false;
        double mReadyAt = 0.;
        double mUntil = 0.;
        unsigned mRequests = 0;
        unsigned mStarts = 0;
        unsigned mCancellations = 0;

        bool active() const { return mPhase != Phase::None; }
        bool ready() const { return mPhase == Phase::Ready; }

        void cancel()
        {
            if (active())
                ++mCancellations;
            mPhase = Phase::None;
        }

        void observeTarget(bool exhausted)
        {
            if (!exhausted)
            {
                mConsumed = false;
                if (mPhase == Phase::Reaction || mPhase == Phase::Ready)
                    cancel();
            }
        }

        void update(double now, bool exhausted, bool canAct, bool hasReserve, bool nearby, bool attacking)
        {
            observeTarget(exhausted);
            if (active())
            {
                if (!canAct || (mPhase != Phase::Committed && (!exhausted || !hasReserve || now >= mUntil)))
                    cancel();
                else if (mPhase == Phase::Committed)
                {
                    // A normal attack owns its full windup/release/recovery,
                    // even if the target recovers or the reservation time expires.
                    if (!attacking)
                        mPhase = Phase::None;
                }
                else if (now >= mReadyAt)
                    mPhase = Phase::Ready;
                return;
            }
            if (!exhausted || mConsumed || !canAct || !hasReserve || !nearby)
                return;
            mConsumed = true;
            // An ordinary attack already in progress is this episode's response.
            if (attacking)
                return;
            mPhase = Phase::Reaction;
            mReadyAt = now + ReactionTime;
            mUntil = now + ReservationTime;
            ++mRequests;
        }

        void commit()
        {
            if (ready())
            {
                mPhase = Phase::Committed;
                ++mStarts;
            }
        }
    };
}

#endif
