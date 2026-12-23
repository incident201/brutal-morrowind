#ifndef OPENMW_MWPHYSICS_RAGDOLLENHANCEMENT_H
#define OPENMW_MWPHYSICS_RAGDOLLENHANCEMENT_H

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <span>
#include <vector>

#include <Jolt/Jolt.h>
#include <Jolt/Geometry/Ellipse.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include "dynamics.hpp"

namespace MWPhysics::RagdollEnhancement
{
    inline bool finite(float value) { return std::isfinite(value); }
    inline bool finite(const JPH::Vec3& value)
    {
        return finite(value.GetX()) && finite(value.GetY()) && finite(value.GetZ());
    }
    inline bool finite(const JPH::Quat& value)
    {
        return finite(value.GetX()) && finite(value.GetY()) && finite(value.GetZ()) && finite(value.GetW());
    }

    // Start the support sweep on the original side of a thin floor
    // even if straightening a bent joint extends a link below it. Use
    // one translation for the chain so its new anchors stay connected.
    inline float projectedSupportLift(std::span<JPH::Body* const> bodies, std::span<const JPH::RMat44> pose)
    {
        JPH_ASSERT(bodies.size() == pose.size());
        float before = std::numeric_limits<float>::max();
        float after = before;
        for (std::size_t i = 0; i < pose.size(); ++i)
        {
            const auto& shape = *bodies[i]->GetShape();
            before = std::min(before, shapeBottom(shape, bodies[i]->GetCenterOfMassTransform()));
            after = std::min(after, shapeBottom(shape, pose[i]));
        }
        return std::max(0.f, before - after);
    }

    // Stabilize redistributes mass along the chain. For a fine tail or
    // tentacle the resulting mass can be much larger than its hull would
    // carry at the mean density. Give it at least the axial moment of a
    // square section at that density, retaining Jolt's principal axes.
    inline void setLinkMass(JPH::MotionProperties& motion, const JPH::MassProperties& props, float volume,
        float meanSpecificVolume)
    {
        motion.SetMassProperties(JPH::EAllowedDOFs::All, props);
        // Jolt orders moments largest first. Limit their ratio for the
        // iterative solver so that an off-centre contact on a thin link
        // cannot turn into a large twist while bending barely responds.
        const auto inverse = motion.GetInverseInertiaDiagonal();
        constexpr float maxRatio = 64.f;
        float minimum = 1.f / (inverse.GetX() * maxRatio);
        const float targetVolume = props.mMass * meanSpecificVolume;
        if (targetVolume > volume)
        {
            // Longest side of Jolt's equivalent solid box. Only compute
            // this side, since roundoff can make the shortest side imaginary.
            const auto diagonal = inverse.Reciprocal();
            const float length = std::sqrt(6.f * (diagonal.GetX() + diagonal.GetY() - diagonal.GetZ()) / props.mMass);
            const float area = targetVolume / std::max(length, std::cbrt(targetVolume));
            minimum = std::max(minimum, props.mMass * area / 6.f);
        }
        if (inverse.GetZ() * minimum > 1.f)
            motion.SetInverseInertia(JPH::Vec3::sMin(inverse, JPH::Vec3::sReplicate(1.f / minimum)),
                motion.GetInertiaRotation());
    }

    inline bool validRotation(const JPH::Quat& value)
    {
        return finite(value) && finite(value.LengthSq()) && value.LengthSq() > float(1e-12);
    }

    inline JPH::Vec3 clampMagnitude(const JPH::Vec3& value, float maximum)
    {
        if (!finite(value) || !finite(maximum) || maximum <= 0)
            return JPH::Vec3(0, 0, 0);
        // Scale first so finite but unusually large input cannot overflow length2().
        const float largest = std::max({ std::abs(value.GetX()), std::abs(value.GetY()), std::abs(value.GetZ()) });
        if (largest <= 0)
            return JPH::Vec3(0, 0, 0);
        const JPH::Vec3 scaled = value / largest;
        const float scaledLength = scaled.Length();
        if (largest <= maximum / scaledLength)
            return value;
        return scaled * (maximum / scaledLength);
    }

    inline JPH::Quat canonicalRotation(JPH::Quat value)
    {
        value = value.Normalized();
        bool negate = value.GetW() < 0;
        // Resolve the exact half-turn q/-q ambiguity identically, without normalizing xyz.
        if (value.GetW() == 0)
        {
            int axis = 0;
            for (int i = 1; i < 3; ++i)
                if (std::abs(value.GetXYZ()[i]) > std::abs(value.GetXYZ()[axis]))
                    axis = i;
            negate = value.GetXYZ()[axis] < 0;
        }
        return negate ? -value : value;
    }

    inline JPH::Vec3 rotationVector(const JPH::Quat& rotation)
    {
        if (!validRotation(rotation))
            return JPH::Vec3(0, 0, 0);
        const JPH::Quat q = canonicalRotation(rotation);
        const JPH::Vec3 vector(q.GetX(), q.GetY(), q.GetZ());
        const float sine = vector.Length();
        if (sine < float(1e-6))
            return vector * 2;
        return vector * (2 * std::atan2(sine, q.GetW()) / sine);
    }

    // Keep game joint profiles in anatomical order (swing Z, swing Y,
    // twist X). Both the hard joint and the cushion inside its limits use
    // Jolt's projection, including its locked and free axis conventions.
    inline void setLimits(JPH::SwingTwistConstraintPart& limit, JPH::Vec3Arg spans, float width,
        JPH::ESwingType type = JPH::ESwingType::Cone)
    {
        const auto halfAngle = [width](float angle) {
            if (angle >= JPH::JPH_PI)
                return JPH::JPH_PI;
            return std::max(angle * .5f, angle - width);
        };
        const float x = halfAngle(spans.GetZ());
        const float y = halfAngle(spans.GetY());
        const float z = halfAngle(spans.GetX());
        limit.SetSwingType(type);
        limit.SetLimits(-x, x, -y, y, -z, z);
    }

    // A death animation can start outside a creature's bind-pose limits.
    // Fit its swing in the same half-angle ellipse used by Jolt. Flexion
    // must not unlock twist, nor axial rotation open both swing axes.
    inline JPH::Vec3 fitCreatureJoint(JPH::Vec3 spans, JPH::QuatArg pose, bool tail = false)
    {
        JPH::Quat swing, twist;
        canonicalRotation(pose).GetSwingTwist(swing, twist);
        const float margin = tail ? 0.f : JPH::DegreesToRadians(4.f);
        const float angle = std::abs(twist.GetRotationAngle(JPH::Vec3::sAxisX()));
        if (angle > spans.GetZ())
            spans.SetZ(std::min(JPH::JPH_PI, angle + margin));

        const float z = std::abs(swing.GetZ());
        const float y = std::abs(swing.GetY());
        const float a = std::sin(.5f * spans.GetX());
        const float b = std::sin(.5f * spans.GetY());
        // With a locked axis the admissible region is a line segment.
        if ((y == 0.f && z <= a) || (z == 0.f && y <= b)
            || (a > 0.f && b > 0.f && JPH::Ellipse(a, b).IsInside({ z, y })))
            return spans;

        const float sine = std::hypot(z, y);
        const float half = std::min(.5f * JPH::JPH_PI, std::atan2(sine, swing.GetW()) + .5f * margin);
        if (tail)
            return JPH::Vec3::sMax(spans, JPH::Vec3(2 * half, 2 * half, 0.f));

        // Minimize A^2 + B^2 while keeping both original radii and admitting
        // (u,v). On the boundary t = (u/A)^2 = 1 - (v/B)^2. The unconstrained
        // minimum is t = u/(u+v). Each radius is bounded above by one.
        const double scale = std::sin(double(half)) / std::hypot(double(z), double(y));
        const double u = z * scale, v = y * scale;
        const double lo = b > 0.f ? std::max(u * u, 1.0 - JPH::Square(v / b)) : u * u;
        const double hi = a > 0.f ? std::min(1.0 - v * v, JPH::Square(u / a)) : 1.0 - v * v;
        const double t = std::clamp(u / (u + v), lo, std::max(lo, hi));
        const auto cone = [](double component, double weight) {
            if (component == 0.)
                return 0.f;
            return weight <= component * component ? JPH::JPH_PI
                : static_cast<float>(2. * std::asin(component / std::sqrt(weight)));
        };
        return JPH::Vec3::sMax(spans, JPH::Vec3(cone(u, t), cone(v, 1. - t), 0.f));
    }

    class ConeTwist final
    {
    public:
        ConeTwist(JPH::Body& a, JPH::Body& b, const JPH::Mat44& frameA, const JPH::Mat44& frameB,
            JPH::ESwingType type = JPH::ESwingType::Cone)
            : mParent(a), mChild(b), mParentFrame(frameA), mChildFrame(frameB), mSwingType(type)
        {
        }

        void configure(const JPH::Mat44& frameA, const JPH::Mat44& frameB, JPH::Vec3 spans,
            JPH::PhysicsSystem* world = nullptr)
        {
            JPH::SwingTwistConstraintSettings settings;
            if (mConstraint)
                settings.mConstraintPriority = mConstraint->GetConstraintPriority();
            configure(settings, frameA, frameB, spans, world);
        }

        void configure(JPH::SwingTwistConstraintSettings& settings, const JPH::Mat44& frameA,
            const JPH::Mat44& frameB, JPH::Vec3 spans, JPH::PhysicsSystem* world = nullptr)
        {
            // Update limits in-place when joint frames are unchanged so Jolt
            // preserves its warm-start cache instead of rebuilding the constraint.
            const float normalHalf = std::clamp(spans.GetX(), 0.f, JPH::JPH_PI);
            const float planeHalf = std::clamp(spans.GetY(), 0.f, JPH::JPH_PI);
            const float twistMax = std::clamp(spans.GetZ(), 0.f, JPH::JPH_PI);
            if (mConstraint && mParentFrame.IsClose(frameA, 1e-5f) && mChildFrame.IsClose(frameB, 1e-5f))
            {
                mConstraint->SetNormalHalfConeAngle(normalHalf);
                mConstraint->SetPlaneHalfConeAngle(planeHalf);
                mConstraint->SetTwistMinAngle(-twistMax);
                mConstraint->SetTwistMaxAngle(twistMax);
                mSpans = JPH::Vec3(normalHalf, planeHalf, twistMax);
                return;
            }
            settings.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
            settings.mSwingType = mSwingType;
            settings.mPosition1 = JPH::RVec3(frameA.GetTranslation());
            settings.mPosition2 = JPH::RVec3(frameB.GetTranslation());
            settings.mTwistAxis1 = frameA.GetAxisX().Normalized();
            settings.mTwistAxis2 = frameB.GetAxisX().Normalized();
            settings.mPlaneAxis1 = frameA.GetAxisZ().Normalized();
            settings.mPlaneAxis2 = frameB.GetAxisZ().Normalized();
            // The profile stores rotation around Z, Y, X respectively. Jolt's
            // plane axis becomes local Z, its normal becomes local Y.
            settings.mNormalHalfConeAngle = normalHalf;
            settings.mPlaneHalfConeAngle = planeHalf;
            settings.mTwistMaxAngle = twistMax;
            settings.mTwistMinAngle = -twistMax;
            settings.mNumVelocityStepsOverride = settings.mConstraintPriority >= 6 ? 16 : 12;
            settings.mNumPositionStepsOverride = 5;
            JPH::Ref<JPH::SwingTwistConstraint> next = new JPH::SwingTwistConstraint(mParent, mChild, settings);
            if (mConstraint)
            {
                next->SetEnabled(mConstraint->GetEnabled());
                next->SetMaxFrictionTorque(mConstraint->GetMaxFrictionTorque());
                if (world)
                    world->RemoveConstraint(mConstraint);
            }
            mParentFrame = frameA;
            mChildFrame = frameB;
            mSpans = JPH::Vec3(settings.mNormalHalfConeAngle, settings.mPlaneHalfConeAngle, settings.mTwistMaxAngle);
            mConstraint = next;
            if (world)
                world->AddConstraint(mConstraint);
        }

        JPH::SwingTwistConstraint* constraint() const { return mConstraint.GetPtr(); }
        JPH::Body& parent() const { return mParent; }
        JPH::Body& child() const { return mChild; }
        const JPH::Mat44& parentFrame() const { return mParentFrame; }
        const JPH::Mat44& childFrame() const { return mChildFrame; }
        JPH::Vec3 spans() const { return mSpans; }

        void notifyShapeChanged(const JPH::Body& body, JPH::Vec3Arg delta)
        {
            auto& frame = &body == &mParent ? mParentFrame : mChildFrame;
            frame.SetTranslation(frame.GetTranslation() - delta);
            mConstraint->NotifyShapeChanged(body.GetID(), delta);
            mConstraint->ResetWarmStart();
        }

        void configureLimits(JPH::SwingTwistConstraintPart& limits, float width) const
        {
            setLimits(limits, mSpans, width, mSwingType);
        }

        JPH::Quat relativeRotation() const
        {
            return mConstraint->GetRotationInConstraintSpace();
        }

        JPH::Vec3 allowedTorqueWorld(const JPH::Vec3& torque) const
        {
            if (!finite(torque))
                return JPH::Vec3(0, 0, 0);
            const JPH::Quat a = parent().GetRotation() * parentFrame().GetQuaternion();
            if (!validRotation(a))
                return JPH::Vec3(0, 0, 0);
            JPH::Vec3 local = (a.Conjugated() * torque);
            if (mSpans.GetZ() < sLockedAngle)
                local.SetX(0);
            // Locked hinge coordinates cannot accept an applied moment.
            if (mSpans.GetY() < sLockedAngle)
                local.SetY(0);
            if (mSpans.GetX() < sLockedAngle)
                local.SetZ(0);
            const JPH::Vec3 result = (a * local);
            return finite(result) ? result : JPH::Vec3(0, 0, 0);
        }

        bool clampToLimits(JPH::Quat& rotation) const
        {
            JPH::SwingTwistConstraintPart limits;
            configureLimits(limits, 0.f);
            JPH::Quat swing, twist;
            rotation.GetSwingTwist(swing, twist);
            JPH::uint clamped;
            limits.ClampSwingTwist(swing, twist, clamped);
            if (!clamped)
                return false;
            rotation = swing * twist;
            return true;
        }

        float limitViolation(JPH::QuatArg rotation) const
        {
            if (!validRotation(rotation))
                return std::numeric_limits<float>::max();
            JPH::Quat projected = rotation;
            return clampToLimits(projected) ? rotationVector(projected.Conjugated() * rotation).Length() : 0.f;
        }

    private:
        static constexpr float sLockedAngle = JPH::DegreesToRadians(.5f);
        JPH::Body& mParent;
        JPH::Body& mChild;
        JPH::Mat44 mParentFrame, mChildFrame;
        JPH::ESwingType mSwingType;
        JPH::Vec3 mSpans = JPH::Vec3::sZero();
        JPH::Ref<JPH::SwingTwistConstraint> mConstraint;
    };

    struct AngularImpulse
    {
        JPH::Body* body = nullptr;
        JPH::Vec3 impulse = JPH::Vec3(0, 0, 0);
        float maxAddedAngularSpeed = 0;
    };

    inline bool accumulateAngularImpulse(std::vector<AngularImpulse>& accumulated, JPH::Body* body,
        const JPH::Vec3& impulse, float maxAddedAngularSpeed)
    {
        if (!body || !finite(impulse) || !finite(maxAddedAngularSpeed) || maxAddedAngularSpeed < 0)
            return false;
        const auto found = std::find_if(accumulated.begin(), accumulated.end(),
            [&](const AngularImpulse& entry) { return entry.body == body; });
        if (found != accumulated.end())
        {
            const JPH::Vec3 sum = found->impulse + impulse;
            if (!finite(sum))
                return false;
            found->impulse = sum;
            found->maxAddedAngularSpeed = std::min(found->maxAddedAngularSpeed, maxAddedAngularSpeed);
        }
        else
            accumulated.push_back({ body, impulse, maxAddedAngularSpeed });
        return true;
    }

    inline float commonImpulseScale(const std::vector<AngularImpulse>& accumulated)
    {
        float scale = 1;
        for (const AngularImpulse& entry : accumulated)
        {
            if (!entry.body || !finite(entry.impulse) || !finite(entry.maxAddedAngularSpeed)
                || entry.maxAddedAngularSpeed < 0)
                return 0;
            const JPH::Vec3 delta = entry.body->GetInverseInertia().Multiply3x3(entry.impulse);
            if (!finite(delta) || !finite(delta.LengthSq()))
                return 0;
            const float magnitude = delta.Length();
            if (magnitude > entry.maxAddedAngularSpeed && magnitude > 0)
                scale = std::min(scale, entry.maxAddedAngularSpeed / magnitude);
        }
        return scale;
    }

    inline float effectiveInertia(const JPH::Body& a, const JPH::Body& b, const JPH::Vec3& unitAxisWorld)
    {
        const auto inverseAlongAxis = [&](const JPH::Body& body) {
            return body.IsDynamic() ? unitAxisWorld.Dot(body.GetInverseInertia().Multiply3x3(unitAxisWorld)) : 0.f;
        };
        const float inverse = inverseAlongAxis(a) + inverseAlongAxis(b);
        return finite(inverse) && inverse > 0.f ? 1.f / inverse : 0.f;
    }
}

#endif
