#ifndef OPENMW_MWPHYSICS_DYNAMICS_H
#define OPENMW_MWPHYSICS_DYNAMICS_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <osg/Vec3f>

namespace JPH
{
    class PhysicsSystem;
}

namespace MWPhysics
{
    JPH::Vec3 authoredWallOffset(const JPH::PhysicsSystem& world, const JPH::Body& body,
        const std::optional<osg::Vec3f>& roomHint);

    inline void configureDynamicBody(JPH::BodyCreationSettings& settings, float mass)
    {
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = mass;
        // Jolt's metre-based default clips even a normal long fall in game units.
        settings.mMaxLinearVelocity = 2400.f;
        settings.mMotionQuality = JPH::EMotionQuality::LinearCast;
        settings.mEnhancedInternalEdgeRemoval = true;
    }

    inline void configureProp(JPH::BodyCreationSettings& settings, float mass, bool release)
    {
        configureDynamicBody(settings, mass);
        settings.mMaxAngularVelocity = 200.f;
        settings.mFriction = 0.75f;
        settings.mRestitution = release ? 0.f : .08f;
        settings.mLinearDamping = .08f;
        settings.mAngularDamping = .08f;
    }

    // Game-space contact positions and animation data use floats. Subtract
    // world positions at Jolt precision before converting a local displacement.
    inline JPH::Vec3 centerOfMass(const JPH::Body& body)
    {
        return JPH::Vec3(body.GetCenterOfMassPosition());
    }

    inline float inverseMass(const JPH::Body& body)
    {
        return body.IsDynamic() ? body.GetMotionProperties()->GetInverseMass() : 0.f;
    }

    inline JPH::Mat44 inertiaAbout(const JPH::Body& body, JPH::Vec3 point)
    {
        const auto d = centerOfMass(body) - point;
        return body.GetInverseInertia().Inversed3x3()
            + (JPH::Mat44::sScale(d.LengthSq()) - JPH::Mat44::sOuterProduct(d, d)) * (1.f / inverseMass(body));
    }

    // Rotated bounding boxes can extend far below a limb. Use the actual
    // support point to place and persist the corpse on its supporting floor.
    inline float shapeBottom(const JPH::Shape& shape, const JPH::RMat44& transform)
    {
        if (shape.GetSubType() == JPH::EShapeSubType::OffsetCenterOfMass)
        {
            const auto& offset = static_cast<const JPH::OffsetCenterOfMassShape&>(shape);
            return shapeBottom(*offset.GetInnerShape(), transform * JPH::Mat44::sTranslation(-offset.GetOffset()));
        }
        if (shape.GetType() == JPH::EShapeType::Compound)
        {
            float bottom = std::numeric_limits<float>::max();
            for (const auto& piece : static_cast<const JPH::CompoundShape&>(shape).GetSubShapes())
                bottom = std::min(bottom, shapeBottom(*piece.mShape,
                    transform * piece.GetLocalTransformNoScale(JPH::Vec3::sReplicate(1))));
            return bottom;
        }
        if (shape.GetType() == JPH::EShapeType::Convex)
        {
            JPH::ConvexShape::SupportBuffer buffer;
            const auto* support = static_cast<const JPH::ConvexShape&>(shape).GetSupportFunction(
                JPH::ConvexShape::ESupportMode::IncludeConvexRadius, buffer, JPH::Vec3::sReplicate(1));
            const auto down = transform.Multiply3x3Transposed(-JPH::Vec3::sAxisZ());
            return static_cast<float>((transform * support->GetSupport(down)).GetZ());
        }
        return shape.GetWorldSpaceBounds(transform, JPH::Vec3::sReplicate(1)).mMin.GetZ();
    }

    inline bool bodiesOverlap(const JPH::Body& a, const JPH::Body& b, float margin = 0.f)
    {
        auto box = a.GetWorldSpaceBounds();
        box.ExpandBy(JPH::Vec3::sReplicate(margin));
        if (!box.Overlaps(b.GetWorldSpaceBounds()))
            return false;
        JPH::CollideShapeSettings settings;
        settings.mMaxSeparationDistance = margin;
        JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> hits;
        b.GetTransformedShape().CollideShape(a.GetShape(), JPH::Vec3::sReplicate(1),
            a.GetCenterOfMassTransform(), settings, b.GetCenterOfMassPosition(), hits);
        return hits.HadHit();
    }

    inline void applyWaterForces(JPH::Body& body, float height, float density, float dt,
        float linearDrag, float angularDrag, float quadraticDrag)
    {
        if (!body.IsActive() || !body.IsDynamic() || body.GetWorldSpaceBounds().mMin.GetZ() >= height)
            return;
        float volume, submerged;
        JPH::Vec3 center;
        body.GetSubmergedVolume(JPH::RVec3(0, 0, height), JPH::Vec3::sAxisZ(), volume, submerged, center);
        if (volume <= 0.f || submerged <= 0.f || density <= 0.f)
            return;
        // Jolt integrates the submerged polyhedron and applies the impulse
        // at its buoyancy center. Retain the game's material-specific drag.
        const float wetTime = std::clamp(submerged / volume, 0.f, 1.f) * dt;
        const auto velocity = body.GetLinearVelocity();
        body.SetLinearVelocity(velocity * (std::exp(-linearDrag * wetTime)
            / (1.f + quadraticDrag * velocity.Length() * wetTime)));
        body.SetAngularVelocity(body.GetAngularVelocity() * std::exp(-angularDrag * wetTime));
        body.ApplyBuoyancyImpulse(volume, submerged, center, 1.f / density, 0, 0, JPH::Vec3::sZero(),
            JPH::Vec3(0, 0, -627.2f), dt);
    }
}
#endif
