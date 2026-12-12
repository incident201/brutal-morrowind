#ifndef OPENMW_MWPHYSICS_RAGDOLLMOTION_H
#define OPENMW_MWPHYSICS_RAGDOLLMOTION_H

#include "ragdollenhancement.hpp"

namespace MWPhysics::RagdollEnhancement
{
    struct AnimationMotion
    {
        JPH::Vec3 linear{0, 0, 0}; // animation relative to actor translation
        JPH::Vec3 angular{0, 0, 0}; // world angular velocity
    };

    // Sample actual animated motion, then add the current physics actor velocity
    // at activation. Subtracting actor translation avoids inheriting it twice.
    inline AnimationMotion animationMotion(const JPH::Vec3& previousCenter, const JPH::Vec3& center,
        const JPH::Quat& previousRotation, const JPH::Quat& rotation,
        const JPH::Vec3& actorTranslation, float dt)
    {
        if (!finite(previousCenter) || !finite(center) || !finite(actorTranslation)
            || !validRotation(previousRotation) || !validRotation(rotation)
            // Passive actors sample at 10 Hz, including a render frame's overshoot.
            // Keep the stale-history guard above that cadence, not on its boundary.
            || !std::isfinite(dt) || dt < float(1e-4) || dt > float(.25)
            || actorTranslation.LengthSq() > float(128 * 128))
            return {};
        const JPH::Vec3 displacement = center - previousCenter - actorTranslation;
        // Scene relocation or a replaced skeleton is not animation velocity.
        if (displacement.LengthSq() > float(128 * 128))
            return {};
        return {clampMagnitude(displacement / dt, 600),
            clampMagnitude(rotationVector(rotation * previousRotation.Conjugated()) / dt, 20)};
    }
}
#endif
