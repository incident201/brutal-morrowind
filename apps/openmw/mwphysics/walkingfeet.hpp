#ifndef OPENMW_MWPHYSICS_WALKINGFEET_H
#define OPENMW_MWPHYSICS_WALKINGFEET_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>

#include "dynamics.hpp"
#include "mtphysics.hpp"

namespace MWPhysics
{
    // A boot is allowed to yield when a leg is blocked. A kinematic boot
    // would have infinite mass and could force a body through a wall or
    // floor. The motor limits the load even when the actor walks on.
    struct WalkingFeet
    {
        struct Boot
        {
            PhysicsTaskScheduler& scheduler;
            JPH::Body* body;
            JPH::Ref<JPH::SixDOFConstraint> motor;
            JPH::RVec3 anchor;
            float radius;
            bool sliding;

            Boot(PhysicsTaskScheduler& tasks, JPH::RVec3Arg target, JPH::Vec3Arg velocity, float size, bool slide)
                : scheduler(tasks)
                , anchor(target)
                , radius(size)
                , sliding(slide)
            {
                JPH::BodyCreationSettings bodySettings(new JPH::SphereShape(radius), target,
                    JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic,
                    sliding ? ObjectLayers::SLIDING_FOOT : ObjectLayers::FOOT);
                const float scale = radius / 8.f;
                const float mass = (sliding ? 4.f : 1.25f) * scale * scale;
                configureDynamicBody(bodySettings, mass);
                bodySettings.mAllowedDOFs = JPH::EAllowedDOFs::TranslationX
                    | JPH::EAllowedDOFs::TranslationY | JPH::EAllowedDOFs::TranslationZ;
                bodySettings.mGravityFactor = 0.f;
                bodySettings.mLinearVelocity = velocity;
                bodySettings.mFriction = .4f;
                body = scheduler.createPhysicsBody(bodySettings);
                scheduler.addCollisionObject(body, true);

                JPH::SixDOFConstraintSettings settings;
                settings.mPosition1 = settings.mPosition2 = anchor;
                const float force = mass * scheduler.world().GetGravity().Length() * 4.f;
                for (int i = 0; i < 3; ++i)
                    settings.mMotorSettings[i] = JPH::MotorSettings(9.f, 1.f, force, 0.f);
                motor = new JPH::SixDOFConstraint(JPH::Body::sFixedToWorld, *body, settings);
                for (int i = 0; i < 3; ++i)
                    motor->SetMotorState(static_cast<JPH::SixDOFConstraint::EAxis>(i), JPH::EMotorState::PositionAndVelocity);
                scheduler.world().AddConstraint(motor);
            }

            ~Boot()
            {
                scheduler.world().RemoveConstraint(motor);
                motor = nullptr;
                scheduler.destroyCollisionObject(body);
            }
        };

        std::array<std::unique_ptr<Boot>, 2> boots;
        bool updated = false;

        void track(PhysicsTaskScheduler& tasks, std::size_t index, JPH::RVec3Arg position, JPH::Vec3Arg velocity,
            float radius, bool sliding)
        {
            auto& boot = boots[index];
            // The stance foot can fall behind when stepping over a large
            // animal. Lift it at the end of the stride and plant it again
            // only in free space. Never insert a new body inside the animal.
            if (boot && (boot->radius != radius || boot->sliding != sliding
                    || (position - boot->body->GetPosition()).LengthSq() > 16.f * radius * radius
                    || (position - boot->anchor).LengthSq() > 512.f * 512.f))
                boot.reset();
            if (!boot)
            {
                JPH::SphereShape shape(radius);
                shape.SetEmbedded();
                JPH::RVec3 spawnPos = position;
                {
                    // Avoid spawning the boot sphere embedded inside the floor/terrain beneath the foot.
                    JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> floorHits;
                    tasks.world().GetNarrowPhaseQuery().CollideShape(&shape, JPH::Vec3::sReplicate(1),
                        JPH::RMat44::sTranslation(spawnPos), {}, spawnPos, floorHits,
                        JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::WORLD),
                        MaskedObjectLayerFilter(Layers::WORLD | Layers::HEIGHTMAP));
                    if (floorHits.HadHit() && floorHits.mHit.mPenetrationDepth > 0.25f)
                    {
                        const JPH::Vec3 up = -floorHits.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                        if (up.GetZ() > 0.5f)
                            spawnPos += JPH::RVec3(up * std::min(floorHits.mHit.mPenetrationDepth, radius));
                    }
                }
                JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> hits;
                tasks.world().GetNarrowPhaseQuery().CollideShape(&shape, JPH::Vec3::sReplicate(1),
                    JPH::RMat44::sTranslation(spawnPos), {}, spawnPos, hits,
                    JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING),
                    JPH::SpecifiedObjectLayerFilter(ObjectLayers::RAGDOLL));
                if (hits.HadHit())
                    return;
                boot = std::make_unique<Boot>(tasks, spawnPos, velocity, radius, sliding);
            }

            boot->motor->SetTargetPositionCS(JPH::Vec3(position - boot->anchor));
            boot->motor->SetTargetVelocityCS(velocity);
            const float sleepThresh = tasks.world().GetPhysicsSettings().mPointVelocitySleepThreshold;
            const bool moving = velocity.LengthSq() > sleepThresh * sleepThresh
                || (position - boot->body->GetPosition()).LengthSq() > 0.25f;
            if (moving)
                tasks.bodies().ActivateBody(boot->body->GetID());
        }
    };
}

#endif
