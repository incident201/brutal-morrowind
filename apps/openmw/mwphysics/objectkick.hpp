#ifndef OPENMW_MWPHYSICS_OBJECTKICK_H
#define OPENMW_MWPHYSICS_OBJECTKICK_H

#include <optional>
#include <BulletCollision/CollisionDispatch/btCollisionWorld.h>
#include <BulletCollision/CollisionShapes/btSphereShape.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkPairDetector.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkEpaPenetrationDepthSolver.h>
#include <BulletCollision/NarrowPhaseCollision/btPointCollector.h>
#include <BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>

namespace MWPhysics::ObjectKick
{
    inline void apply(btRigidBody& body, const btVector3& impulse, const std::optional<btVector3>& origin)
    {
        body.applyCentralImpulse(impulse);
        if (!origin) return;
        // Query the actual current collision surface after lazy promotion to a
        // dynamic body. The inventory item's visual root need not be its COM.
        const auto center = body.getCenterOfMassPosition();
        // A ray to COM redirects a kick at a long blade's end to its middle.
        // Find the surface nearest the boot instead; all dynamic item proxies
        // are convex boxes/hulls. The result point is on shape B (the item).
        if (!body.getCollisionShape()->isConvex()) return;
        btSphereShape bootPoint(btScalar(.01));
        btVoronoiSimplexSolver simplex;
        btGjkEpaPenetrationDepthSolver penetration;
        btGjkPairDetector detector(&bootPoint,
            static_cast<const btConvexShape*>(body.getCollisionShape()), &simplex, &penetration);
        btDiscreteCollisionDetectorInterface::ClosestPointInput input;
        input.m_transformA = btTransform(btQuaternion::getIdentity(), *origin);
        input.m_transformB = body.getWorldTransform();
        btPointCollector hit;
        detector.getClosestPoints(input, hit, nullptr);
        if (!hit.m_hasResult) return;
        auto torque = (hit.m_pointInWorld - center).cross(impulse);
        const auto angular = (body.getInvInertiaTensorWorld() * torque) * body.getAngularFactor();
        // Limit the added spin without overwriting existing angular momentum.
        if (angular.length2() > 100) torque *= 10 / angular.length();
        body.applyTorqueImpulse(torque);
    }
}
#endif
