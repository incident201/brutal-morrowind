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

    constexpr float activeDynamicsStep = 1.f / 120.f;
    constexpr float rotatingLinkStep = 1.f / 240.f;
    constexpr int maxCollisionSteps = 8;

    int propCollisionSteps(const JPH::PhysicsSystem& world, const JPH::Body& body, float dt, int currentSteps);

    // The outer update caps the number of motor and fluid updates. On a
    // long frame the remaining interval can still exceed the contact step,
    // even after halving it for a rotating limb.
    inline int dynamicsCollisionSteps(float dt, float maxStep, bool rotatingLink)
    {
        const float target = rotatingLink ? std::min(maxStep, rotatingLinkStep) : maxStep;
        return std::clamp(static_cast<int>(std::ceil(dt / target)), 1, maxCollisionSteps);
    }

    // LinearCast follows the centre of mass. A thin child can still sweep
    // through a triangle on a rotating wing or tail. Bound its arc over the
    // next step by the distance to the farthest corner about the actual COM.
    inline bool needsRotationSubstep(const JPH::Body& body, float dt)
    {
        if (!body.IsActive() || !body.IsDynamic())
            return false;
        const auto* shape = body.GetShape();
        const auto* inner = shape;
        if (inner->GetSubType() == JPH::EShapeSubType::OffsetCenterOfMass)
            inner = static_cast<const JPH::OffsetCenterOfMassShape*>(inner)->GetInnerShape();
        if (inner->GetType() != JPH::EShapeType::Compound)
            return false;

        const auto bounds = shape->GetLocalBounds();
        const float reachSq = JPH::Vec3::sMax(bounds.mMin.Abs(), bounds.mMax.Abs()).LengthSq();
        // For a compound Jolt returns the smallest inner radius of its children.
        const float radius = shape->GetInnerRadius();
        return body.GetAngularVelocity().LengthSq() * dt * dt * reachSq > radius * radius;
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

    // A heavily loaded crate can weigh as much as the entire stack below
    // it. Spend extra solver iterations only on islands supporting such loads.
    struct FurnishingIterations
    {
        unsigned velocity;
        unsigned position;
    };

    constexpr FurnishingIterations furnishingIterations(float mass)
    {
        if (mass > 90.f)
            return { 36, 8 };
        if (mass > 38.f)
            return { 24, 6 };
        return { 12, 4 };
    }

    inline void configureFurnishing(JPH::BodyCreationSettings& settings, float mass)
    {
        configureProp(settings, mass, false);
        settings.mFriction = .68f;
        settings.mRestitution = .01f;
        settings.mMaxAngularVelocity = 12.f;
        settings.mAngularDamping = .28f;
        const auto steps = furnishingIterations(mass);
        settings.mNumVelocityStepsOverride = steps.velocity;
        settings.mNumPositionStepsOverride = steps.position;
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

    inline void applyWaterForces(JPH::Body& body, float height, float density, JPH::Vec3Arg gravity, float dt,
        float linearDrag = .5f, float angularDrag = .15f)
    {
        if (!body.IsActive() || !body.IsDynamic() || body.GetWorldSpaceBounds().mMin.GetZ() >= height || density <= 0.f)
            return;
        // Jolt integrates the submerged shape. Its drag model accounts for
        // projected area, velocity at the centre of buoyancy and inertia.
        if (!body.ApplyBuoyancyImpulse(JPH::RVec3(0, 0, height), JPH::Vec3::sAxisZ(), 1.f / density,
                linearDrag, angularDrag, JPH::Vec3::sZero(), gravity, dt))
            return;
        // Jolt's quadratic fluid drag vanishes near rest, letting submerged
        // bodies bob indefinitely. Gently damp low-speed drift so they settle.
        auto* motion = body.GetMotionProperties();
        const auto linear = motion->GetLinearVelocity();
        if (linear.LengthSq() < 400.f)
            motion->SetLinearVelocityClamped(linear * std::exp(-4.f * dt));
        const auto angular = motion->GetAngularVelocity();
        if (angular.LengthSq() < 4.f)
            motion->SetAngularVelocityClamped(angular * std::exp(-6.f * dt));
    }
}
#endif
