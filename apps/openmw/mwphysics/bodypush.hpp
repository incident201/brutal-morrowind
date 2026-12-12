#ifndef OPENMW_MWPHYSICS_BODYPUSH_H
#define OPENMW_MWPHYSICS_BODYPUSH_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>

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

        void add(JPH::BodyID id, JPH::RVec3Arg point, JPH::Vec3Arg direction, float speed, float halfHeight)
        {
            JPH::BodyLockWrite lock(mWorld.GetBodyLockInterface(), id);
            if (!lock.SucceededAndIsInBroadPhase())
                return;
            auto& body = lock.GetBody();
            if (!body.IsDynamic() || body.GetObjectLayer() != Layers::RAGDOLL)
                return;

            // A glancing sweep can have a tiny closing velocity even when
            // a neighbour is merely turning. Do not wake an entire sleeping
            // island for a motor below Jolt's own sleep threshold.
            if (!body.IsActive() && speed <= mWorld.GetPhysicsSettings().mPointVelocitySleepThreshold)
                return;

            // Limit traction to a fraction of the actor's weight. The
            // reference human rig weighs 64. Scale strength by area.
            const float scale = halfHeight / 64.f;
            const float traction = .65f * 64.f * scale * scale * mWorld.GetGravity().Length();
            JPH::SixDOFConstraintSettings settings;
            settings.mPosition1 = settings.mPosition2 = point;
            settings.mAxisX1 = settings.mAxisX2 = direction;
            settings.mAxisY1 = settings.mAxisY2 = JPH::Vec3::sAxisZ();
            settings.mMotorSettings[0].SetForceLimits(0.f, traction);
            auto& motor = mMotors.emplace_back(new JPH::SixDOFConstraint(JPH::Body::sFixedToWorld, body, settings));
            motor->SetMotorState(JPH::SixDOFConstraint::EAxis::TranslationX, JPH::EMotorState::Velocity);
            motor->SetTargetVelocityCS(JPH::Vec3(speed, 0.f, 0.f));
            lock.ReleaseLock();
            mWorld.GetBodyInterface().ActivateBody(id);
            mWorld.AddConstraint(motor);
        }

        const auto& motors() const { return mMotors; }

    private:
        JPH::PhysicsSystem& mWorld;
        std::vector<JPH::Ref<JPH::SixDOFConstraint>> mMotors;
    };
}

#endif
