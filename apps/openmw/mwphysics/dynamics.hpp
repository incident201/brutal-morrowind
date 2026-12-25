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
    JPH::Vec3 authoredFloorOffset(const JPH::PhysicsSystem& world, const JPH::Body& body);

    inline void configureDynamicBody(JPH::BodyCreationSettings& settings, float mass)
    {
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = mass;
        // Jolt's metre-based default clips even a normal long fall in game units.
        settings.mMaxLinearVelocity = 2400.f;
        // Keep Jolt's LinearCast CCD enabled on all dynamic bodies (including ragdoll
        // torsos/pelvises whose inner radius exceeds 8u): Jolt only invokes CCD when
        // displacement exceeds mLinearCastThreshold * innerRadius, so slow piles pay
        // zero overhead while fast falls from heights never tunnel through thin roofs.
        settings.mMotionQuality = JPH::EMotionQuality::LinearCast;
        settings.mEnhancedInternalEdgeRemoval = true;
    }

    constexpr float activeDynamicsStep = 1.f / 120.f;
    constexpr float rotatingLinkStep = 1.f / 240.f;
    constexpr int maxCollisionSteps = 8;

    // Capture the actual pose at the start of a single Jolt update. Render history
    // can span several updates and may include a teleport or a change of ownership.
    struct ThinPropSweep
    {
        JPH::Body* body;
        JPH::RVec3 center;
        JPH::Quat rotation;

        static bool isThinProp(const JPH::Body& body);
        static bool applies(const JPH::Body& body);
        bool recoverFloorCrossing(JPH::PhysicsSystem& world) const;
    };

    int propCollisionSteps(const JPH::PhysicsSystem& world, const JPH::Body& body, float dt, int currentSteps,
        int stepCap = maxCollisionSteps);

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

    inline void configureProp(JPH::BodyCreationSettings& settings, float mass, bool release, bool sheet = false)
    {
        configureDynamicBody(settings, mass);
        if (sheet)
        {
            settings.mMaxAngularVelocity = 45.f;
            settings.mFriction = 0.85f;
            settings.mRestitution = 0.f;
            settings.mLinearDamping = .35f;
            settings.mAngularDamping = .55f;
            return;
        }
        // Jolt's own default angular velocity cap is ~47 rad/s; 25 rad/s (~4 rev/s)
        // keeps thrown/kicked props lively while preventing thin blades and polearms
        // from rotating across one-sided static triangles in a single integration step.
        settings.mMaxAngularVelocity = 25.f;
        settings.mFriction = 0.75f;
        settings.mRestitution = release ? 0.f : .08f;
        settings.mLinearDamping = .08f;
        settings.mAngularDamping = .22f;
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
        // Jolt uses the MAX override across an entire island. With ContactEvents::conditionSupport
        // conditioning high mass ratios directly in ContactSettings, moderate overrides keep
        // heavy stacks rock-solid without multiplying solver cost across mixed piles.
        if (mass > 90.f)
            return { 16, 5 };
        if (mass > 38.f)
            return { 12, 4 };
        return { 0, 0 };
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

    inline void applySheetAirForces(JPH::Body& body, JPH::Vec3Arg localNormal, float dt)
    {
        if (!body.IsActive() || !body.IsDynamic() || dt <= 0.f)
            return;
        auto* motion = body.GetMotionProperties();
        const JPH::Vec3 linear = motion->GetLinearVelocity();
        const float speedSq = linear.LengthSq();
        if (speedSq < 16.f)
            return;
        const JPH::Vec3 normal = (body.GetRotation() * localNormal).NormalizedOr(JPH::Vec3::sAxisZ());
        const float vn = linear.Dot(normal);
        const JPH::Vec3 vt = linear - normal * vn;
        const float vtLen = vt.Length();
        // Strong quadratic + linear aerodynamic drag perpendicular to the flat sheet
        // yields a realistic ~80-95 u/s flat terminal descent, while moderate quadratic
        // edge drag prevents edge-on paper sheets from accelerating laterally into walls.
        const float normalDrag = std::min(.92f, (3.2f + .048f * std::abs(vn)) * dt);
        const float tangentDrag = std::min(.55f, (1.4f + .018f * vtLen) * dt);
        JPH::Vec3 nextLinear = vt * (1.f - tangentDrag) + normal * (vn * (1.f - normalDrag));

        // Gentle passive aerodynamic pitching/flutter when falling obliquely through air.
        // Lateral glide is strictly bounded by dissipated normal momentum and never increases
        // total kinetic energy.
        const float speed = std::sqrt(speedSq);
        if (speed > 18.f && std::abs(vn) > 10.f)
        {
            const JPH::Vec3 vDir = linear / speed;
            const JPH::Vec3 face = vn >= 0.f ? normal : -normal;
            const JPH::Vec3 pitch = face.Cross(vDir);
            const float sinTilt = pitch.Length();
            if (sinTilt > .05f)
            {
                const float flutter = std::min(1.f, (speed - 18.f) / 140.f);
                JPH::Vec3 angular = motion->GetAngularVelocity();
                // Center of pressure lies slightly toward the leading edge: pitch up gently.
                angular += pitch * (5.0f * flutter * dt);
                // Convert a fraction of dissipated normal speed into soft lateral sway.
                const JPH::Vec3 glide = (vDir - face * face.Dot(vDir)).NormalizedOr(JPH::Vec3::sZero());
                const float dissipatedNormal = std::abs(vn) * normalDrag;
                nextLinear += glide * (dissipatedNormal * sinTilt * 0.45f);
                const float angLenSq = angular.LengthSq();
                if (angLenSq > 36.f)
                    angular *= 6.f / std::sqrt(angLenSq);
                motion->SetAngularVelocityClamped(angular);
            }
        }
        // Strictly passive aerodynamics: never inject net kinetic energy.
        const float nextSpeedSq = nextLinear.LengthSq();
        if (nextSpeedSq > speedSq)
            nextLinear *= speed / std::sqrt(nextSpeedSq);
        motion->SetLinearVelocityClamped(nextLinear);
    }

    inline bool isBodyInWater(const JPH::Body& body, float waterLevel)
    {
        const auto bounds = body.GetWorldSpaceBounds();
        if (bounds.mMin.GetZ() >= waterLevel)
            return false;
        const float submerged = waterLevel - bounds.mMin.GetZ();
        const float height = bounds.mMax.GetZ() - bounds.mMin.GetZ();
        return submerged > 2.f || height <= 0.f || submerged >= 0.25f * height;
    }

    inline void applyWaterForces(JPH::Body& body, float height, float density, JPH::Vec3Arg gravity, float dt,
        float linearDrag = .5f, float angularDrag = .15f)
    {
        const auto bounds = body.GetWorldSpaceBounds();
        if (!body.IsActive() || !body.IsDynamic() || bounds.mMin.GetZ() >= height || density <= 0.f)
            return;
        float totalVolume = 0.f;
        float submergedVolume = 0.f;
        JPH::Vec3 centerOfBuoyancy;
        body.GetSubmergedVolume(
            JPH::RVec3(0, 0, height), JPH::Vec3::sAxisZ(), totalVolume, submergedVolume, centerOfBuoyancy);
        if (submergedVolume <= 0.f)
            return;

        // Jolt's quadratic fluid drag vanishes near rest, letting floating bodies
        // bob indefinitely. Apply gentle linear viscosity to the true pre-impulse
        // velocity (never to ApplyBuoyancyImpulse's gravity-cancelling delta) so
        // submerged bodies glide, rise, or sink naturally without freezing mid-water
        // and still settle cleanly at the surface or seabed.
        auto* motion = body.GetMotionProperties();
        const bool atSurface = bounds.mMax.GetZ() > height;
        auto linear = motion->GetLinearVelocity();
        const float vzBefore = linear.GetZ();
        const float horizSq = linear.GetX() * linear.GetX() + linear.GetY() * linear.GetY();
        if (horizSq < 625.f)
        {
            const float hDecay = std::exp((atSurface ? -1.3f : -1.0f) * dt);
            linear.SetX(linear.GetX() * hDecay);
            linear.SetY(linear.GetY() * hDecay);
        }
        if (atSurface)
        {
            if (std::abs(vzBefore) < 30.f)
                linear.SetZ(vzBefore * std::exp(-1.8f * dt));
        }
        else
        {
            const bool risingBuoyant = density < 0.995f && vzBefore >= 0.f;
            const bool sinkingDense = density > 1.005f && vzBefore <= 0.f;
            if (!risingBuoyant && !sinkingDense && std::abs(vzBefore) < 25.f)
                linear.SetZ(vzBefore * std::exp(-1.0f * dt));
        }
        motion->SetLinearVelocityClamped(linear);
        const auto angular = motion->GetAngularVelocity();
        if (angular.LengthSq() < 6.25f)
            motion->SetAngularVelocityClamped(angular * std::exp((atSurface ? -2.2f : -1.5f) * dt));

        // Jolt integrates the submerged shape. Its drag model accounts for
        // projected area, velocity at the centre of buoyancy and inertia.
        body.ApplyBuoyancyImpulse(totalVolume, submergedVolume, centerOfBuoyancy, 1.f / density,
            linearDrag, angularDrag, JPH::Vec3::sZero(), gravity, dt);

        // Jolt's sleep sphere test can prematurely sleep a submerged buoyant or
        // dense body during a slow plunge turnaround or steady rise/sink in open
        // water. Keep it awake while it is actively moving vertically underwater;
        // bodies resting on the seabed or trapped under an underwater ceiling have
        // |vzBefore| <= 2 and sleep cleanly.
        if (!atSurface && (density < 0.99f || density > 1.01f) && std::abs(vzBefore) > 2.f)
            body.ResetSleepTimer();
    }
}
#endif
