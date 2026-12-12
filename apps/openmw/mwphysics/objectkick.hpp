#ifndef OPENMW_MWPHYSICS_OBJECTKICK_H
#define OPENMW_MWPHYSICS_OBJECTKICK_H

#include <optional>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>

namespace MWPhysics::ObjectKick
{
    inline void apply(JPH::Body& body, JPH::Vec3 impulse, const std::optional<JPH::RVec3>& origin)
    {
        body.AddImpulse(impulse);
        if (!origin)
            return;

        // A ray to the COM redirects hits near the tip of a long object to
        // its middle. Ask the narrow phase for the closest point instead.
        const auto center = body.GetCenterOfMassPosition();
        JPH::SphereShape point(.01f);
        point.SetEmbedded();
        JPH::CollideShapeSettings settings;
        settings.mMaxSeparationDistance = static_cast<float>((*origin - center).Length()) + 1.f;
        JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> hits;
        body.GetTransformedShape().CollideShape(&point, JPH::Vec3::sReplicate(1.f),
            JPH::RMat44::sTranslation(*origin), settings, center, hits);
        if (!hits.HadHit())
            return;
        auto torque = hits.mHit.mContactPointOn2.Cross(impulse);
        const auto angular = body.GetInverseInertia().Multiply3x3(torque);
        if (angular.LengthSq() > 100)
            torque *= 10.f / angular.Length();
        body.AddAngularImpulse(torque);
    }
}
#endif
