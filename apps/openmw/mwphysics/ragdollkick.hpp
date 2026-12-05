#ifndef OPENMW_MWPHYSICS_RAGDOLLKICK_H
#define OPENMW_MWPHYSICS_RAGDOLLKICK_H

#include "ragdollenhancement.hpp"
#include <optional>
#include <vector>
#include <BulletDynamics/Dynamics/btRigidBody.h>

namespace MWPhysics::RagdollKick
{
    // One point contact on the struck body. Connected bodies respond through
    // Bullet's joints; never assign a shared launch or rotation to the fragment.
    struct Plan
    {
        std::vector<btRigidBody*> bodies;
        btRigidBody* hit = nullptr;
        btVector3 totalImpulse{ 0, 0, 0 }, arm{ 0, 0, 0 }, pointAngularImpulse{ 0, 0, 0 };
        btScalar mass = 0;

        void apply() const
        {
            for (auto* body : bodies) body->activate(true);
            hit->applyImpulse(totalImpulse, arm);
        }
    };

    inline std::optional<Plan> prepare(const std::vector<btRigidBody*>& bodies,
        btRigidBody* hit, const btVector3& point, const btVector3& deltaVelocity)
    {
        using RagdollEnhancement::finite;
        if (!hit || bodies.empty() || !finite(point) || !finite(deltaVelocity)
            || !finite(deltaVelocity.length2()) || deltaVelocity.length2() > btScalar(2000) * 2000)
            return {};
        Plan plan;
        plan.bodies = bodies;
        plan.hit = hit;
        bool containsHit = false;
        for (auto* body : bodies)
        {
            if (!body || !std::isfinite(body->getInvMass()) || body->getInvMass() <= 0
                || body->getLinearFactor() != btVector3(1, 1, 1)) return {};
            containsHit |= body == hit;
            plan.mass += 1 / body->getInvMass();
        }
        if (!containsHit || !std::isfinite(plan.mass) || plan.mass <= 0) return {};
        // Use the fragment's contact effective mass to size the kick. At an
        // extremity some of the boot's motion turns the body rather than
        // translating its entire mass. This only sizes J: do not assign the
        // fragment a rigid velocity field; its joints transmit the contact.
        const auto reference = hit->getCenterOfMassPosition();
        btVector3 offset(0, 0, 0);
        for (auto* body : bodies)
            offset += (body->getCenterOfMassPosition() - reference) / body->getInvMass();
        offset /= plan.mass;
        btMatrix3x3 inertia(0, 0, 0, 0, 0, 0, 0, 0, 0);
        for (auto* body : bodies)
        {
            const auto inverse = body->getInvInertiaTensorWorld();
            if (!finite(inverse.determinant()) || inverse.determinant() <= 0) return {};
            const auto r = body->getCenterOfMassPosition() - reference - offset;
            inertia += inverse.inverse() + btMatrix3x3(
                r.y() * r.y() + r.z() * r.z(), -r.x() * r.y(), -r.x() * r.z(),
                -r.y() * r.x(), r.x() * r.x() + r.z() * r.z(), -r.y() * r.z(),
                -r.z() * r.x(), -r.z() * r.y(), r.x() * r.x() + r.y() * r.y()) * (1 / body->getInvMass());
        }
        if (!finite(inertia.determinant()) || inertia.determinant() <= 0) return {};
        const auto speed = deltaVelocity.length();
        const btVector3 direction = speed > btScalar(1e-6) ? deltaVelocity / speed : btVector3(0, 0, 0);
        const auto lever = (point - reference - offset).cross(direction);
        const btScalar inverseMass = 1 / plan.mass + lever.dot(inertia.inverse() * lever);
        if (!finite(inverseMass) || inverseMass <= 0) return {};
        plan.totalImpulse = deltaVelocity / inverseMass;
        plan.arm = point - hit->getCenterOfMassPosition();
        plan.pointAngularImpulse = plan.arm.cross(plan.totalImpulse);
        const btVector3 linear = hit->getLinearVelocity() + plan.totalImpulse * hit->getInvMass();
        const btVector3 angular = hit->getAngularVelocity()
            + (hit->getInvInertiaTensorWorld() * plan.pointAngularImpulse) * hit->getAngularFactor();
        if (!finite(plan.totalImpulse) || !finite(plan.totalImpulse.length2())
            || plan.totalImpulse.length2() > btScalar(200000) * 200000 || !finite(plan.arm)
            || !finite(plan.pointAngularImpulse) || !finite(plan.pointAngularImpulse.length2())
            || !finite(linear) || !finite(linear.length2()) || !finite(angular) || !finite(angular.length2())) return {};
        return plan;
    }
}
#endif
