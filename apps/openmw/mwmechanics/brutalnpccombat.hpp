#ifndef OPENMW_MWMECHANICS_BRUTALNPCCOMBAT_H
#define OPENMW_MWMECHANICS_BRUTALNPCCOMBAT_H

#include "brutalgroupcombat.hpp"

#include <algorithm>
#include <cstdint>
#include <vector>

namespace MWMechanics::BrutalNpcCombat
{
    constexpr double PressureWindow = 1.8;
    constexpr float GuardReserve = .12f;
    constexpr float CounterDelay = 1.6f;
    constexpr float GuardImpactPeak = .075f;
    constexpr double GuardDelay = .55;
    constexpr double GuardBreakReaction = .85;
    constexpr double CounterPoise = .55;
    constexpr double HeavyReplyWindow = 1.05;
    constexpr float RecoveryEnter = .35f;
    constexpr float RecoveryExit = .55f;
    constexpr float RecoveryCounterReserve = .25f;
    constexpr double RecoveryMaxDuration = 3.5;
    constexpr double RecoveryCooldown = 4.0;

    enum class Intent { Ordinary, Counter, KickDodge, Recovery, AdrenalineCounter };

    // Transient combat observations. Guard changes and hit reactions do not erase pressure.
    struct State
    {
        // Stored on the player. Reserve only after a real kick has started,
        // through contact and the first part of the leg's return.
        double mLastIncomingKick = -1e9;
        bool kickInProgress(double now) const
        {
            return now >= mLastIncomingKick && now - mLastIncomingKick < .9;
        }

        BrutalNpcAction mLastAction = BrutalNpcAction::None;
        double mLastActionAt = -1e9;
        double mLastGuardContact = -1e9;
        int mLightPressure = 0;
        double mLastLightAt = -1e9;
        struct Loss { double time; float health; };
        std::vector<Loss> mLightLosses;
        bool mRecovering = false;
        double mRecoveringSince = -1e9;
        double mRecoveryCooldownUntil = 0.;
        bool mRecoveryDodgeUsed = false;
        bool mWoundedEscapeUsed = false;
        bool mLowReserveCounterUsed = false;
        float mFreeIdle = 0.f;
        std::uint64_t mLastKickAttempt = 0;

        void observeLight(double now)
        {
            mLightPressure = now - mLastLightAt <= PressureWindow ? std::min(8, mLightPressure + 1) : 1;
            mLastLightAt = now;
        }

        bool pressured(double now) const { return mLightPressure >= 2 && now - mLastLightAt <= PressureWindow; }

        bool counterReserve(float fraction) const { return fraction >= (mLowReserveCounterUsed ? .15f : .08f); }

        void recordLoss(double now, float health)
        {
            mLightLosses.erase(std::remove_if(mLightLosses.begin(), mLightLosses.end(),
                [now](const Loss& loss) { return now - loss.time > PressureWindow; }), mLightLosses.end());
            if (health > 0.f)
                mLightLosses.push_back({ now, health });
        }

        bool urgent(double now, float maximumHealth) const
        {
            float loss = 0.f;
            for (const auto& hit : mLightLosses)
                if (now - hit.time <= PressureWindow)
                    loss += hit.health;
            return maximumHealth > 0.f && loss >= .14f * maximumHealth;
        }

        void updateRecovery(double now, float fraction, bool denseHeavy, bool enabled)
        {
            if (!enabled || fraction >= RecoveryExit
                || (mRecovering && now - mRecoveringSince >= RecoveryMaxDuration))
            {
                if (mRecovering && fraction < RecoveryExit)
                    mRecoveryCooldownUntil = now + RecoveryCooldown;
                mRecovering = false;
            }
            else if (!mRecovering && denseHeavy && fraction < RecoveryEnter && now >= mRecoveryCooldownUntil)
            {
                mRecovering = true;
                mRecoveringSince = now;
                mRecoveryDodgeUsed = false;
            }
        }

        bool observeKick(std::uint64_t attempt)
        {
            if (attempt == 0 || attempt == mLastKickAttempt)
                return false;
            mLastKickAttempt = attempt;
            return true;
        }
    };
}

#endif
