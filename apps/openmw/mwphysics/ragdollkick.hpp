#ifndef OPENMW_MWPHYSICS_RAGDOLLKICK_H
#define OPENMW_MWPHYSICS_RAGDOLLKICK_H

#include "ragdollenhancement.hpp"
#include <optional>
#include <vector>
#include <Jolt/Physics/Body/BodyInterface.h>

namespace MWPhysics::RagdollKick
{
    // One point contact on the struck body. Connected bodies respond through
    // Jolt's joints; never assign a shared launch or rotation to the fragment.
    struct Plan
    {
        std::vector<JPH::Body*> bodies;
        JPH::Body* hit = nullptr;
        JPH::Vec3 totalImpulse{ 0, 0, 0 }, arm{ 0, 0, 0 }, pointAngularImpulse{ 0, 0, 0 };
        float mass = 0;

        void apply(JPH::BodyInterface& interface) const
        {
            for (auto* body : bodies) interface.ActivateBody(body->GetID());
            hit->AddImpulse(totalImpulse, hit->GetCenterOfMassPosition() + arm);
        }
    };

    inline std::optional<Plan> prepare(const std::vector<JPH::Body*>& bodies,
        JPH::Body* hit, const JPH::Vec3& point, const JPH::Vec3& deltaVelocity)
    {
        using RagdollEnhancement::finite;
        if (!hit || bodies.empty() || !finite(point) || !finite(deltaVelocity)
            || !finite(deltaVelocity.LengthSq()) || deltaVelocity.LengthSq() > float(2000) * 2000)
            return {};
        Plan plan;
        plan.bodies = bodies;
        plan.hit = hit;
        bool containsHit = false;
        for (auto* body : bodies)
        {
            if (!body || !std::isfinite(inverseMass(*body)) || inverseMass(*body) <= 0) return {};
            containsHit |= body == hit;
            plan.mass += 1 / inverseMass(*body);
        }
        if (!containsHit || !std::isfinite(plan.mass) || plan.mass <= 0) return {};
        // Use the fragment's contact effective mass to size the kick. At an
        // extremity some of the boot's motion turns the body rather than
        // translating its entire mass. This only sizes J: do not assign the
        // fragment a rigid velocity field; its joints transmit the contact.
        const auto reference = centerOfMass(*hit);
        JPH::Vec3 offset(0, 0, 0);
        for (auto* body : bodies)
            offset += (centerOfMass(*body) - reference) / inverseMass(*body);
        offset /= plan.mass;
        JPH::Mat44 inertia = JPH::Mat44::sZero();
        for (auto* body : bodies)
        {
            const auto inverse = body->GetInverseInertia();
            if (!finite(inverse.GetDeterminant3x3()) || inverse.GetDeterminant3x3() <= 0) return {};
            const auto r = centerOfMass(*body) - reference - offset;
            inertia = inertia + inverse.Inversed3x3()
                + (JPH::Mat44::sScale(r.LengthSq()) - JPH::Mat44::sOuterProduct(r, r)) * (1 / inverseMass(*body));
        }
        if (!finite(inertia.GetDeterminant3x3()) || inertia.GetDeterminant3x3() <= 0) return {};
        const auto speed = deltaVelocity.Length();
        const JPH::Vec3 direction = speed > float(1e-6) ? deltaVelocity / speed : JPH::Vec3(0, 0, 0);
        const auto lever = (point - reference - offset).Cross(direction);
        const float contactInverseMass = 1 / plan.mass + lever.Dot(inertia.Inversed3x3().Multiply3x3(lever));
        if (!finite(contactInverseMass) || contactInverseMass <= 0) return {};
        plan.totalImpulse = deltaVelocity / contactInverseMass;
        plan.arm = point - centerOfMass(*hit);
        plan.pointAngularImpulse = plan.arm.Cross(plan.totalImpulse);
        const JPH::Vec3 linear = hit->GetLinearVelocity() + plan.totalImpulse * inverseMass(*hit);
        const JPH::Vec3 angular = hit->GetAngularVelocity()
            + (hit->GetInverseInertia().Multiply3x3(plan.pointAngularImpulse));
        if (!finite(plan.totalImpulse) || !finite(plan.totalImpulse.LengthSq())
            || plan.totalImpulse.LengthSq() > float(200000) * 200000 || !finite(plan.arm)
            || !finite(plan.pointAngularImpulse) || !finite(plan.pointAngularImpulse.LengthSq())
            || !finite(linear) || !finite(linear.LengthSq()) || !finite(angular) || !finite(angular.LengthSq())) return {};
        return plan;
    }
}
#endif
