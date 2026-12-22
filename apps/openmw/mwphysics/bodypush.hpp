#ifndef OPENMW_MWPHYSICS_BODYPUSH_H
#define OPENMW_MWPHYSICS_BODYPUSH_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <cmath>
#include <vector>

#include "joltlayers.hpp"

namespace MWPhysics
{
    // One unilateral motor per blocked walker, for just the duration of
    // this physics step. The actor is kinematic, so a rigid constraint on
    // its hull would supply unlimited force against a pinned body.
    class BodyPushes
    {
    public:
        explicit BodyPushes(JPH::PhysicsSystem& world)
            : mWorld(world)
        {
        }

        BodyPushes(const BodyPushes&) = delete;
        BodyPushes& operator=(const BodyPushes&) = delete;

        ~BodyPushes()
        {
            for (const auto& motor : mMotors)
                mWorld.RemoveConstraint(motor);
        }

        void add(JPH::BodyID id, JPH::RVec3Arg point, JPH::Vec3Arg direction, float speed, float halfHeight,
            float slideStep = 0.f, float forceScale = .65f)
        {
            JPH::BodyLockWrite lock(mWorld.GetBodyLockInterfaceNoLock(), id);
            if (!lock.SucceededAndIsInBroadPhase())
                return;
            auto& body = lock.GetBody();
            if (!body.IsDynamic() || body.GetObjectLayer() != ObjectLayers::RAGDOLL)
                return;

            // A glancing sweep can have a tiny closing velocity even when
            // a neighbour is merely turning. Do not wake an entire sleeping
            // island for a motor below Jolt's own sleep threshold.
            if (!body.IsActive() && speed <= mWorld.GetPhysicsSettings().mPointVelocitySleepThreshold)
                return;

            // Limit traction to a fraction of the actor's weight. The
            // reference human rig weighs 64. Scale strength by area.
            const float scale = halfHeight / 64.f;
            const float mass = 64.f * scale * scale;
            float force = forceScale * mass * mWorld.GetGravity().Length();
            if (slideStep > 0.f)
            {
                // A glancing impact transfers momentum, not walking thrust.
                // Bound the one-step impulse by the low hull's effective
                // mass and the closing velocity at the actual contact.
                const float closing = speed - body.GetPointVelocity(point).Dot(direction);
                if (closing <= 0.f || !body.IsActive())
                    return;
                force = mass * closing / slideStep;
            }
            const JPH::Vec3 refAxis
                = std::abs(direction.GetZ()) < .9f ? JPH::Vec3::sAxisZ() : JPH::Vec3::sAxisX();
            const JPH::Vec3 axisY = refAxis.Cross(direction).Normalized();
            JPH::SixDOFConstraintSettings settings;
            settings.mPosition1 = settings.mPosition2 = point;
            settings.mAxisX1 = settings.mAxisX2 = direction;
            settings.mAxisY1 = settings.mAxisY2 = axisY;
            settings.mMotorSettings[0].SetForceLimits(0.f, force);
            auto& motor = mMotors.emplace_back(new JPH::SixDOFConstraint(JPH::Body::sFixedToWorld, body, settings));
            if (slideStep > 0.f)
                mSlideMotorIndices.push_back(mMotors.size() - 1);
            motor->SetMotorState(JPH::SixDOFConstraint::EAxis::TranslationX, JPH::EMotorState::Velocity);
            motor->SetTargetVelocityCS(JPH::Vec3(speed, 0.f, 0.f));
            lock.ReleaseLock();
            mWorld.GetBodyInterfaceNoLock().ActivateBody(id);
            mWorld.AddConstraint(motor);
        }

        void rescaleForces(float factor)
        {
            if (factor <= 0.f || !std::isfinite(factor))
                return;
            for (const auto& motor : mMotors)
            {
                auto& settings = motor->GetMotorSettings(JPH::SixDOFConstraint::EAxis::TranslationX);
                settings.SetForceLimits(0.f, settings.mMaxForceLimit * factor);
            }
        }

        void rescaleSlideForces(float factor)
        {
            if (factor <= 0.f || !std::isfinite(factor))
                return;
            for (const std::size_t idx : mSlideMotorIndices)
            {
                if (idx >= mMotors.size())
                    continue;
                auto& settings = mMotors[idx]->GetMotorSettings(JPH::SixDOFConstraint::EAxis::TranslationX);
                settings.SetForceLimits(0.f, settings.mMaxForceLimit * factor);
            }
        }

        const auto& motors() const { return mMotors; }

    private:
        JPH::PhysicsSystem& mWorld;
        std::vector<JPH::Ref<JPH::SixDOFConstraint>> mMotors;
        std::vector<std::size_t> mSlideMotorIndices;
    };
}

#endif
