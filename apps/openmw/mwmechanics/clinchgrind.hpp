#ifndef OPENMW_MWMECHANICS_CLINCHGRIND_H
#define OPENMW_MWMECHANICS_CLINCHGRIND_H

namespace MWMechanics
{
    // A single attached sound belongs to a contest. A menu holds its playback cursor.
    class ClinchGrind
    {
        enum class State
        {
            Silent,
            Playing,
            Paused
        };
        State mState = State::Silent;

    public:
        enum class Action
        {
            None,
            Start,
            Pause,
            Resume,
            Fade,
            Stop
        };

        Action update(bool paused, float age, float duration)
        {
            if (age >= duration)
                return stop();
            if (paused)
            {
                if (mState != State::Playing)
                    return Action::None;
                mState = State::Paused;
                return Action::Pause;
            }
            if (mState == State::Playing)
                return Action::None;
            const auto action = mState == State::Paused ? Action::Resume : Action::Start;
            mState = State::Playing;
            return action;
        }

        Action stop()
        {
            if (mState == State::Silent)
                return Action::None;
            const auto action = mState == State::Paused ? Action::Stop : Action::Fade;
            mState = State::Silent;
            return action;
        }
    };
}

#endif
