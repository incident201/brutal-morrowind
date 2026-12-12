#ifndef OPENMW_MWPHYSICS_RAGDOLLENHANCEMENT_H
#define OPENMW_MWPHYSICS_RAGDOLLENHANCEMENT_H

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include "dynamics.hpp"

namespace MWPhysics::RagdollEnhancement
{
    // All dimensional parameters use the existing game-length/mass/second units.
    // These are moments, not impulses: AddTorque() must not receive another dt factor.
    struct SoftStopSettings
    {
        float widthRad = float(0.2);
        // Cap on dU/d(radial angle); SO(3) geometry can make the world moment
        // larger. Clamping that vector would destroy the potential gradient.
        float springAtLimit = 0;
        float damping = 0;
        float maxDamping = 0;
        bool approachOnly = false;
    };

    struct ToneSettings
    {
        float stiffness = 0;
        float damping = 0;
        float maxSpring = 0;
        float maxDamping = 0;
    };

    inline bool finite(float value) { return std::isfinite(value); }
    inline bool finite(const JPH::Vec3& value)
    {
        return finite(value.GetX()) && finite(value.GetY()) && finite(value.GetZ());
    }
    inline bool finite(const JPH::Quat& value)
    {
        return finite(value.GetX()) && finite(value.GetY()) && finite(value.GetZ()) && finite(value.GetW());
    }

    inline bool validRotation(const JPH::Quat& value)
    {
        return finite(value) && finite(value.LengthSq()) && value.LengthSq() > float(1e-12);
    }

    inline bool valid(const SoftStopSettings& settings)
    {
        return finite(settings.widthRad) && settings.widthRad >= 0 && finite(settings.springAtLimit)
            && settings.springAtLimit >= 0 && finite(settings.damping) && settings.damping >= 0
            && finite(settings.maxDamping) && settings.maxDamping >= 0;
    }
    inline bool valid(const ToneSettings& settings)
    {
        return finite(settings.stiffness) && settings.stiffness >= 0 && finite(settings.damping)
            && settings.damping >= 0 && finite(settings.maxSpring) && settings.maxSpring >= 0
            && finite(settings.maxDamping) && settings.maxDamping >= 0;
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

    struct TorqueComponents
    {
        JPH::Vec3 spring = JPH::Vec3(0, 0, 0);
        JPH::Vec3 damping = JPH::Vec3(0, 0, 0);
        JPH::Vec3 total() const { return spring + damping; }
    };

    struct SoftWidth
    {
        double value;
        double derivativeLimit;
    };

    // C1 soft minimum of requested width and .45*limit. The narrow transition
    // keeps opposite zones disjoint, is exact outside +/-10% of requestedWidth,
    // and is at most 2.5% narrower at the former min() derivative kink.
    inline SoftWidth softWidth(double requestedWidth, double limit)
    {
        if (!std::isfinite(requestedWidth) || !std::isfinite(limit) || requestedWidth <= 0 || limit <= 0)
            return { 0, 0 };
        const double boundedWidth = .45 * limit;
        const double transition = .1 * requestedWidth;
        const double difference = boundedWidth - requestedWidth;
        if (difference <= -transition) return { boundedWidth, .45 };
        if (difference >= transition) return { requestedWidth, 0 };
        return { (requestedWidth + boundedWidth) / 2 - difference * difference / (4 * transition) - transition / 4,
            .45 * (.5 - difference / (2 * transition)) };
    }

    // Bound an explicitly integrated damping pair using the actual world
    // inertias and substep. Damping that is dissipative in continuous time can
    // add energy if a high coefficient reverses relative motion within one step.
    // A quarter of the local work budget also covers this profile's maximum
    // graph degree of four: summing all pairs cannot add free-body angular energy.
    // Only damping is scaled; keep the spring components separate at the caller.
    inline JPH::Vec3 boundedDampingTorqueWorld(const JPH::Vec3& damping, const JPH::Vec3& relativeAngularVelocity,
        const JPH::Mat44& inverseInertiaSumWorld, float dt, float* scaleOut = nullptr)
    {
        const JPH::Vec3 response = inverseInertiaSumWorld.Multiply3x3(damping);
        const auto dotDouble = [](const JPH::Vec3& a, const JPH::Vec3& b) {
            return double(a.GetX()) * b.GetX() + double(a.GetY()) * b.GetY() + double(a.GetZ()) * b.GetZ();
        };
        const double work = dotDouble(damping, relativeAngularVelocity);
        const double quadratic = dotDouble(damping, response);
        float scale = 0;
        if (finite(damping) && finite(relativeAngularVelocity) && finite(response) && finite(dt) && dt > 0
            && std::isfinite(work) && std::isfinite(quadratic))
        {
            if (damping == JPH::Vec3(0, 0, 0)) scale = 1;
            else if (work < 0 && quadratic > 0)
                scale = float(std::min(1., -work / (4. * double(dt) * quadratic)));
        }
        if (scaleOut) *scaleOut = scale;
        return scale > 0 ? damping * scale : JPH::Vec3(0, 0, 0);
    }

    inline TorqueComponents softStop(float penetration, float width, float outwardSpeed,
        const JPH::Vec3& outwardAxisWorld, const SoftStopSettings& settings)
    {
        TorqueComponents result;
        if (!valid(settings) || !finite(penetration) || !finite(width) || width <= 0
            || !finite(outwardSpeed) || !finite(outwardAxisWorld) || penetration <= 0)
            return result;
        const float x = std::clamp(penetration / width, float(0), float(1));
        const float activation = x * x * (3 - 2 * x);
        result.spring = -outwardAxisWorld * (settings.springAtLimit * x * x);
        const float speed = settings.approachOnly ? std::max(float(0), outwardSpeed) : outwardSpeed;
        const float damping = std::clamp(settings.damping * activation * speed,
            -settings.maxDamping, settings.maxDamping);
        result.damping = -outwardAxisWorld * damping;
        return result;
    }

    // The solver owns the hard limits and friction. The anatomical profile
    // provides soft stops and the neutral-pose potential in the same frame.
    class ConeTwist final
    {
    public:
        ConeTwist(JPH::Body& a, JPH::Body& b, const JPH::Mat44& frameA, const JPH::Mat44& frameB)
            : mParent(a), mChild(b), mParentFrame(frameA), mChildFrame(frameB)
        {
        }

        void configure(const JPH::Mat44& frameA, const JPH::Mat44& frameB, JPH::Vec3 spans,
            JPH::PhysicsSystem* world = nullptr)
        {
            JPH::SwingTwistConstraintSettings settings;
            settings.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
            settings.mPosition1 = JPH::RVec3(frameA.GetTranslation());
            settings.mPosition2 = JPH::RVec3(frameB.GetTranslation());
            settings.mTwistAxis1 = frameA.GetAxisX().Normalized();
            settings.mTwistAxis2 = frameB.GetAxisX().Normalized();
            settings.mPlaneAxis1 = frameA.GetAxisZ().Normalized();
            settings.mPlaneAxis2 = frameB.GetAxisZ().Normalized();
            // The profile stores rotation around Z, Y, X respectively. Jolt's
            // plane axis becomes local Z, its normal becomes local Y.
            const auto swing = [](float angle) { return angle < sLockedAngle ? 0.f : std::min(angle, JPH::JPH_PI); };
            settings.mNormalHalfConeAngle = swing(spans.GetX());
            settings.mPlaneHalfConeAngle = swing(spans.GetY());
            settings.mTwistMaxAngle = std::clamp(spans.GetZ(), 0.f, JPH::JPH_PI);
            settings.mTwistMinAngle = -settings.mTwistMaxAngle;
            settings.mNumVelocityStepsOverride = 14;
            settings.mNumPositionStepsOverride = 6;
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
            mSpans = spans;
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
            if (mSpans.GetZ() == 0)
                local.SetX(0);
            // Locked hinge coordinates cannot accept an applied moment.
            if (mSpans.GetY() < sLockedAngle)
                local.SetY(0);
            if (mSpans.GetX() < sLockedAngle)
                local.SetZ(0);
            const JPH::Vec3 result = (a * local);
            return finite(result) ? result : JPH::Vec3(0, 0, 0);
        }

        JPH::Vec3 neutralTorqueWorld(const JPH::Quat& neutralInParentJointFrame,
            const ToneSettings& settings, TorqueComponents* components = nullptr) const
        {
            TorqueComponents result;
            const JPH::Quat relative = relativeRotation();
            const JPH::Vec3 relativeOmega = child().GetAngularVelocity() - parent().GetAngularVelocity();
            if (valid(settings) && validRotation(neutralInParentJointFrame) && validRotation(relative)
                && finite(relativeOmega))
            {
                const JPH::Quat a = parent().GetRotation() * parentFrame().GetQuaternion();
                const JPH::Vec3 error = rotationVector(neutralInParentJointFrame.Normalized() * relative.Conjugated());
                result.spring = allowedTorqueWorld((a * clampMagnitude(error * settings.stiffness,
                    settings.maxSpring)));
                result.damping = allowedTorqueWorld(clampMagnitude(-relativeOmega * settings.damping,
                    settings.maxDamping));
            }
            if (components)
                *components = result;
            return result.total();
        }

        JPH::Vec3 softStopTorqueWorld(const SoftStopSettings& settings, TorqueComponents* components = nullptr)
        {
            TorqueComponents result;
            const JPH::Quat a = parent().GetRotation() * parentFrame().GetQuaternion();
            const JPH::Quat b = child().GetRotation() * childFrame().GetQuaternion();
            const JPH::Vec3 omega = child().GetAngularVelocity() - parent().GetAngularVelocity();
            if (!valid(settings) || settings.widthRad <= 0 || !validRotation(a) || !validRotation(b) || !finite(omega))
            {
                if (components)
                    *components = result;
                return result.total();
            }
            JPH::Quat cone, twist;
            split(b.Conjugated() * a, cone, twist);
            const auto add = [&](float angle, float limit, const JPH::Vec3& outwardAxis) {
                if (!finite(angle) || !finite(limit) || limit <= 0 || limit >= JPH::JPH_PI
                    || !finite(outwardAxis) || outwardAxis.LengthSq() < float(0.5))
                    return;
                // Keep the opposite zones disjoint even for the narrowest valid span.
                const float width = float(softWidth(settings.widthRad, limit).value);
                const TorqueComponents stop = softStop(width + angle - limit, width, outwardAxis.Dot(omega),
                    outwardAxis, settings);
                result.damping += stop.damping;
            };
            if (mSpans.GetX() >= sLockedAngle && mSpans.GetY() >= sLockedAngle)
            {
                float angle = 0, limit = 0;
                JPH::Vec3 axis(0, 0, 0);
                computeConeLimitInfo(cone, angle, axis, limit);
                if (angle > std::numeric_limits<float>::epsilon())
                {
                    axis = JPH::Vec3(0, axis.GetY() / (mSpans.GetY() * mSpans.GetY()),
                        axis.GetZ() / (mSpans.GetX() * mSpans.GetX())).NormalizedOr(axis);
                    add(angle, limit, (b * -axis));
                }
            }
            else
            {
                // Evaluate a hinge in its local plane.
                const JPH::Vec3 childX = (b * JPH::Vec3(1, 0, 0));
                const JPH::Vec3 parentX = (a * JPH::Vec3(1, 0, 0));
                if (mSpans.GetX() >= sLockedAngle)
                {
                    const JPH::Vec3 parentY = (a * JPH::Vec3(0, 1, 0));
                    const float angle = std::atan2(childX.Dot(parentY), childX.Dot(parentX));
                    add(std::abs(angle), mSpans.GetX(), (a * JPH::Vec3(0, 0, angle < 0 ? -1 : 1)));
                }
                else if (mSpans.GetY() >= sLockedAngle)
                {
                    const JPH::Vec3 parentZ = (a * JPH::Vec3(0, 0, 1));
                    const float angle = std::atan2(-childX.Dot(parentZ), childX.Dot(parentX));
                    add(std::abs(angle), mSpans.GetY(), (a * JPH::Vec3(0, angle < 0 ? -1 : 1, 0)));
                }
            }
            if (mSpans.GetZ() > 0)
            {
                float angle = 0;
                JPH::Vec3 axis(0, 0, 0);
                computeTwistLimitInfo(twist, angle, axis);
                if (angle > std::numeric_limits<float>::epsilon())
                    add(angle, mSpans.GetZ(), (b * -axis));
            }
            // Differentiate the soft potential in SO(3), including its
            // direction-dependent width, to avoid a follower force.
            const PotentialSample potential = sampleSoftPotential(a.Conjugated() * b, settings);
            result.spring = allowedTorqueWorld((a * JPH::Vec3(-float(potential.gradient[0]),
                -float(potential.gradient[1]), -float(potential.gradient[2]))));
            result.damping = allowedTorqueWorld(result.damping);
            if (components)
                *components = result;
            return result.total();
        }

        // Energy in the same native units as torque * radians. This read-only
        // query also permits an independent finite-difference gradient oracle.
        double softStopPotential(const JPH::Quat& relativeInParentJointFrame, const SoftStopSettings& settings) const
        {
            return sampleSoftPotential(relativeInParentJointFrame, settings).value;
        }

        // A positive result rejects an out-of-range neutral target.
        float limitViolation(const JPH::Quat& relativeInParentJointFrame)
        {
            if (!validRotation(relativeInParentJointFrame))
                return std::numeric_limits<float>::max();
            JPH::Quat cone, twist;
            split(relativeInParentJointFrame.Conjugated(), cone, twist);
            float violation = 0;
            if (mSpans.GetX() >= sLockedAngle && mSpans.GetY() >= sLockedAngle)
            {
                float angle = 0, limit = 0;
                JPH::Vec3 axis(0, 0, 0);
                computeConeLimitInfo(cone, angle, axis, limit);
                if (!finite(angle) || !finite(limit))
                    return std::numeric_limits<float>::max();
                if (angle > std::numeric_limits<float>::epsilon())
                    violation = std::max(violation, angle - limit);
            }
            else
            {
                const JPH::Vec3 direction = (relativeInParentJointFrame.Normalized() * JPH::Vec3(1, 0, 0));
                const float swing1 = std::atan2(direction.GetY(), direction.GetX());
                const float swing2 = std::atan2(-direction.GetZ(), direction.GetX());
                violation = std::max(violation, std::abs(swing1) - std::max(float(0), mSpans.GetX()));
                violation = std::max(violation, std::abs(swing2) - std::max(float(0), mSpans.GetY()));
            }
            if (mSpans.GetZ() >= 0)
            {
                float angle = 0;
                JPH::Vec3 axis(0, 0, 0);
                computeTwistLimitInfo(twist, angle, axis);
                if (!finite(angle))
                    return std::numeric_limits<float>::max();
                violation = std::max(violation, angle - mSpans.GetZ());
            }
            return std::max(float(0), violation);
        }

    private:
        struct PotentialSample
        {
            double value = 0;
            std::array<double, 3> gradient{ 0, 0, 0 }; // parent joint frame, world-left SO(3) derivative
        };

        PotentialSample sampleSoftPotential(const JPH::Quat& rotation, const SoftStopSettings& settings) const
        {
            PotentialSample result;
            if (!valid(settings) || settings.widthRad <= 0 || settings.springAtLimit <= 0 || !validRotation(rotation)
                || !finite(mSpans.GetX()) || !finite(mSpans.GetY()) || !finite(mSpans.GetZ()))
                return result;
            using Vector = std::array<double, 3>;
            const auto cross = [](const Vector& u, const Vector& v) -> Vector {
                return { u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0] };
            };
            const auto add = [](Vector& u, const Vector& v, double scale) {
                for (int i = 0; i < 3; ++i) u[i] += scale * v[i];
            };
            double x = rotation.GetX(), y = rotation.GetY(), z = rotation.GetZ(), w = rotation.GetW();
            const double length = std::sqrt(x * x + y * y + z * z + w * w);
            x /= length; y /= length; z /= length; w /= length;
            const double pi = std::acos(-1.);
            const double spring = settings.springAtLimit;
            const double span1 = mSpans.GetX(), span2 = mSpans.GetY(), twistSpan = mSpans.GetZ();
            const bool swing1 = span1 >= sLockedAngle, swing2 = span2 >= sLockedAngle;
            const Vector direction{ 1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y) };
            const Vector childX{ direction[0], 2 * (x * y + w * z), 2 * (x * z - w * y) };
            const double sine = std::hypot(direction[1], direction[2]);
            const double angle = std::atan2(sine, direction[0]);
            const double guardStart = pi * (5. / 6.);
            const double maximumAngle = (guardStart + pi) / 2;
            const auto maximum = [&](double limit) {
                if (!(limit > 0 && limit < pi)) return 0.;
                const double width = softWidth(settings.widthRad, limit).value;
                const double p = width + maximumAngle - limit;
                return p <= 0 ? 0. : p >= width ? spring * (p - 2 * width / 3)
                    : spring * p * p * p / (3 * width * width);
            };
            const double ceiling = maximum(swing1 && swing2 ? std::min(span1, span2)
                : swing1 ? span1 : swing2 ? span2 : 0.) + maximum(twistSpan);
            if (!(ceiling > 0)) return result;

            // The shortest-arc swing/twist chart is singular at antipodal X.
            // Far outside ordinary hard cones (150..180 degrees), blend the
            // entire energy to its finite upper bound. Differentiating the
            // blend keeps the guard conservative, and avoids a torque clamp.
            double guard = 1;
            Vector guardGradient{ 0, 0, 0 };
            if (angle > guardStart)
            {
                const double t = std::clamp((angle - guardStart) / (pi - guardStart), 0., 1.);
                const double r = 1 - t;
                guard = r * r * r * (1 + 3 * t + 6 * t * t);
                const double derivative = -30 * t * t * r * r / (pi - guardStart);
                if (sine > 0)
                    guardGradient = { 0, -derivative * childX[2] / sine, derivative * childX[1] / sine };
            }
            if (guard <= 0) { result.value = ceiling; return result; }

            // A hinge's atan2 chart also becomes singular when its forbidden
            // coordinate is almost a quarter turn off the hinge manifold.
            // This second guard is active only within five degrees of that pole.
            if (swing1 != swing2)
            {
                const int coordinate = swing1 ? 1 : 2;
                const double radius2 = childX[0] * childX[0] + childX[coordinate] * childX[coordinate];
                const double threshold = std::pow(std::sin(pi / 36), 2);
                if (radius2 < threshold)
                {
                    const double t = std::clamp(radius2 / threshold, 0., 1.);
                    const double h = t * t * t * (10 - 15 * t + 6 * t * t);
                    Vector plane{ childX[0], 0, 0 }; plane[coordinate] = childX[coordinate];
                    const Vector radiusGradient = cross(childX, plane);
                    Vector combined = guardGradient;
                    for (int i = 0; i < 3; ++i)
                        combined[i] = h * guardGradient[i] + guard * 60 * t * t * (1 - t) * (1 - t)
                            / threshold * radiusGradient[i];
                    guardGradient = combined;
                    guard *= h;
                }
            }
            if (guard <= 0) { result.value = ceiling; return result; }

            // Returns dU/d(angle), dU/d(limit), including the C1 width derivative.
            const auto radial = [&](double theta, double limit) -> std::array<double, 2> {
                if (!(limit > 0 && limit < pi)) return { 0, 0 };
                double thetaDerivative = 1;
                if (theta > guardStart)
                {
                    // Smooth the absolute-angle cusp at +/-pi as well as the
                    // swing chart pole, without exceeding the radial spring cap.
                    const double t = std::clamp((theta - guardStart) / (pi - guardStart), 0., 1.);
                    const double r = 1 - t;
                    theta = guardStart + (pi - guardStart)
                        * (t - 2.5 * std::pow(t, 4) + 3 * std::pow(t, 5) - std::pow(t, 6));
                    thetaDerivative = r * r * r * (1 + 3 * t + 6 * t * t);
                }
                const SoftWidth zone = softWidth(settings.widthRad, limit);
                const double width = zone.value;
                const double penetration = width + theta - limit;
                if (penetration <= 0) return { 0, 0 };
                const double u = std::min(1., penetration / width);
                const double c = spring * u * u;
                const double widthDerivative = zone.derivativeLimit;
                result.value += penetration >= width ? spring * (penetration - 2 * width / 3)
                    : spring * penetration * penetration * penetration / (3 * width * width);
                return { c * thetaDerivative, penetration >= width ? spring * (-1 + widthDerivative / 3)
                    : c * (-1 + widthDerivative * (1 - 2 * u / 3)) };
            };
            if (swing1 && swing2 && sine > 0)
            {
                // Elliptical soft limit, evaluated in
                // double precision so the potential is a useful FD oracle.
                const double limit = sine / std::hypot(direction[1] / span1, direction[2] / span2);
                const auto derivatives = radial(angle, limit);
                const Vector g{ -derivatives[0] / sine,
                    derivatives[1] * limit * direction[1] / (sine * sine) * (1 - limit * limit / (span1 * span1)),
                    derivatives[1] * limit * direction[2] / (sine * sine) * (1 - limit * limit / (span2 * span2)) };
                const Vector childTorque = cross(direction, g);
                const Vector qv{ x, y, z };
                Vector parentTorque = childTorque;
                const Vector c1 = cross(qv, childTorque), c2 = cross(qv, c1);
                add(parentTorque, c1, 2 * w); add(parentTorque, c2, 2);
                add(result.gradient, parentTorque, -1);
            }
            else if (swing1 != swing2)
            {
                const int coordinate = swing1 ? 1 : 2;
                const double sign = swing1 ? 1 : -1;
                const double theta = std::atan2(sign * childX[coordinate], childX[0]);
                const auto derivatives = radial(std::abs(theta), swing1 ? span1 : span2);
                const double radius2 = childX[0] * childX[0] + childX[coordinate] * childX[coordinate];
                if (radius2 > 0)
                {
                    Vector g{ -sign * childX[coordinate] / radius2, 0, 0 };
                    g[coordinate] = sign * childX[0] / radius2;
                    add(result.gradient, cross(childX, g), derivatives[0] * (theta < 0 ? -1 : 1));
                }
            }
            if (twistSpan > 0 && twistSpan < pi)
            {
                const double denominator = x * x + w * w;
                if (denominator > 0)
                {
                    const auto derivatives = radial(2 * std::atan2(std::abs(x), std::abs(w)), twistSpan);
                    const double sign = x * w < 0 ? -1 : 1;
                    add(result.gradient, Vector{ 1, (w * z + x * y) / denominator,
                        (-w * y + x * z) / denominator }, sign * derivatives[0]);
                }
            }
            for (int i = 0; i < 3; ++i)
                result.gradient[i] = guard * result.gradient[i] + (result.value - ceiling) * guardGradient[i];
            result.value = guard * result.value + (1 - guard) * ceiling;
            return result;
        }

        static constexpr float sLockedAngle = .05f;
        JPH::Body& mParent;
        JPH::Body& mChild;
        JPH::Mat44 mParentFrame, mChildFrame;
        JPH::Vec3 mSpans = JPH::Vec3::sZero();
        JPH::Ref<JPH::SwingTwistConstraint> mConstraint;

        static void split(const JPH::Quat& relative, JPH::Quat& cone, JPH::Quat& twist)
        {
            canonicalRotation(relative).GetSwingTwist(cone, twist);
        }

        void computeConeLimitInfo(const JPH::Quat& cone, float& angle, JPH::Vec3& axis, float& limit) const
        {
            cone.GetAxisAngle(axis, angle);
            limit = angle > 0.f ? 1.f / std::hypot(axis.GetY() / mSpans.GetY(), axis.GetZ() / mSpans.GetX()) : 0.f;
        }

        static void computeTwistLimitInfo(const JPH::Quat& twist, float& angle, JPH::Vec3& axis)
        {
            angle = twist.GetRotationAngle(JPH::Vec3::sAxisX());
            axis = angle < 0.f ? -JPH::Vec3::sAxisX() : JPH::Vec3::sAxisX();
            angle = std::abs(angle);
        }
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
        const float inverse = unitAxisWorld.Dot(
            (a.GetInverseInertia() + b.GetInverseInertia()).Multiply3x3(unitAxisWorld));
        return finite(inverse) && inverse > std::numeric_limits<float>::epsilon() ? 1 / inverse : 0;
    }
}

#endif
