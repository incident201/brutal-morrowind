#ifndef OPENMW_MWPHYSICS_SACKJOINT_H
#define OPENMW_MWPHYSICS_SACKJOINT_H

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>

namespace MWPhysics
{
    // One world reference owns both Jolt bodies. Only its base publishes a
    // transform. A short rotation history drives the fabric of the other half.
    struct SackJoint
    {
        JPH::Body* tip = nullptr;
        JPH::Ref<JPH::SwingTwistConstraint> constraint;
        JPH::Quat previous = JPH::Quat::sIdentity();
        JPH::Quat current = JPH::Quat::sIdentity();
        JPH::Quat rendered = JPH::Quat::sIdentity();
    };
}

#endif
