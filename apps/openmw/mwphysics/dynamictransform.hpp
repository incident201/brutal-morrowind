#ifndef OPENMW_MWPHYSICS_DYNAMICTRANSFORM_H
#define OPENMW_MWPHYSICS_DYNAMICTRANSFORM_H

#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>

#include <algorithm>
#include <cmath>

namespace MWPhysics
{
    // Sample one target tick behind the simulation clock. A full actor
    // step can be followed by a half step (e.g. entering slow motion).
    // Waiting a full step to show it would skip half its motion when the
    // next pair of samples arrives.
    inline float dynamicsInterpolation(float remainder, float lastStep, float targetStep)
    {
        const float delay = std::min(targetStep, lastStep);
        return std::clamp(1.f - (delay - remainder) / std::max(lastStep, 1e-4f), 0.f, 1.f);
    }

    // Render-only history of completed outer physics steps. Reading it never
    // changes the authoritative body, velocities, collision shape or save pose.
    class DynamicTransformHistory
    {
    public:
        explicit DynamicTransformHistory(const JPH::RMat44& transform)
            : mPrevious(transform), mCurrent(transform) {}

        void reset(const JPH::RMat44& transform) { mPrevious = mCurrent = transform; }
        void advance(const JPH::RMat44& transform) { mPrevious = mCurrent; mCurrent = transform; }
        bool settled() const { return mPrevious == mCurrent; }
        const JPH::RMat44& current() const { return mCurrent; }

        JPH::RMat44 rendered(float alpha) const
        {
            if (mPrevious == mCurrent || !std::isfinite(alpha) || alpha >= 1.f)
                return mCurrent;
            if (alpha <= 0.f)
                return mPrevious;
            const auto rotation = mPrevious.GetQuaternion().SLERP(mCurrent.GetQuaternion(), alpha);
            const auto from = mPrevious.GetTranslation();
            return JPH::RMat44::sRotationTranslation(rotation, from + (mCurrent.GetTranslation() - from) * alpha);
        }

    private:
        JPH::RMat44 mPrevious, mCurrent;
    };

    // Interpolate the center of mass first: a rotating offset root follows an
    // arc around it, rather than a straight line between two offset endpoints.
    inline JPH::RMat44 dynamicItemRoot(JPH::RMat44 centerOfMass, const JPH::Vec3& localCenter, float scaleRatio)
    {
        centerOfMass.SetTranslation(centerOfMass * (-localCenter * scaleRatio));
        return centerOfMass;
    }
}

#endif
