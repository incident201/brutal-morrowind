#ifndef OPENMW_MWPHYSICS_RAGDOLLSTEP_H
#define OPENMW_MWPHYSICS_RAGDOLLSTEP_H

#include <cstdint>
#include <map>
#include <string>
#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>

namespace JPH
{
    class PhysicsSystem;
}

namespace MWPhysics
{
    // Only an active body can rely on the solver to finish clearing
    // partially buried tips. Saved poses already include their offsets.
    enum class RagdollStart { Active, Placed, Saved };

    namespace RagdollEnhancement
    {
        class ConeTwist;
    }

    // Engine length/mass/time units throughout. Configuration is copied while the
    // scheduler owns its world lock, never read from Settings on a physics worker.
    struct RagdollControlConfig
    {
        bool enabled = false;
        bool softStops = true;
        bool neutralPose = true;
        bool limbResponse = true;
        bool selfCollision = true;
        float softStrength = 1.f;
        float toneStrength = 1.f;
        float impactStrength = 1.f;
        // Water applies to every body, with or without the anatomical profile.
        bool waterEnabled = false;
        float waterHeight = 0.f;
        bool operator==(const RagdollControlConfig&) const = default;
    };

    struct RagdollImpact
    {
        std::uint64_t id = 0;
        std::size_t part = 0;
        JPH::Vec3 point{ 0, 0, 0 };
        JPH::Vec3 impulse{ 0, 0, 0 };
        bool alreadyApplied = false;
    };

    struct RagdollFootContact
    {
        JPH::Vec3 position{ 0, 0, 0 };
        JPH::Vec3 velocity{ 0, 0, 0 };
        float radius = 0;
        float zMin = 0;
        float zMax = 0;
        unsigned ignoredFragmentMask = 0;
        bool sliding = false;
    };

    class RagdollStepAction
    {
    public:
        virtual ~RagdollStepAction() = default;
        virtual void afterStep(JPH::PhysicsSystem* world, float dt) = 0;
        virtual void beforeStep(float dt) = 0;
        virtual void configure(const RagdollControlConfig& config, JPH::PhysicsSystem* world) = 0;
        virtual bool impact(const RagdollImpact& event) = 0;
        virtual bool kick(std::size_t part, const JPH::Vec3& point, const JPH::Vec3& velocity,
            std::uint64_t id) = 0;
        virtual unsigned footNudge(const RagdollFootContact& contact) = 0;
        virtual bool corpseImpulse(std::size_t part, const JPH::Vec3& point,
            const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee) = 0;
        virtual bool corpseImpulseAtPoint(const JPH::Vec3& point,
            const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee,
            unsigned ignoredFragmentMask = 0) = 0;
        virtual bool groundFinisherImpulse(const JPH::Vec3& point, float strength, bool pullOut) = 0;
        virtual void inherit(const RagdollStepAction& previous, RagdollEnhancement::ConeTwist* removed,
            JPH::PhysicsSystem* world = nullptr) = 0;
        virtual std::map<std::string, double> snapshot() const = 0;
        virtual bool isCreature() const { return false; }
        virtual bool needsFastSubsteps() const { return false; }
    };
}
#endif
