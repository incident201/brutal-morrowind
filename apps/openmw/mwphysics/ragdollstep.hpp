#ifndef OPENMW_MWPHYSICS_RAGDOLLSTEP_H
#define OPENMW_MWPHYSICS_RAGDOLLSTEP_H

#include <cstdint>
#include <map>
#include <string>
#include <vector>
#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Physics/Body/BodyID.h>

namespace JPH
{
    class Body;
    class PhysicsSystem;
}

namespace MWPhysics
{
    // Only an active body can rely on the solver to finish clearing
    // partially buried tips. Saved poses already include their offsets.
    enum class RagdollStart { Active, Placed, Saved, RestoredWhole, RebuiltWhole };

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

    enum class WallPinCarryStatus
    {
        None,
        Carrying,
        Arrived,
        Failed,
    };

    struct WallPinCarryParams
    {
        std::size_t part = 0;
        JPH::RVec3 targetWallPos{ 0, 0, 0 };
        JPH::Vec3 targetWallNormal{ 0, 1, 0 };
        JPH::Vec3 pinDir{ 0, -1, 0 };
        float partClearance = 10.f;
        float carrySpeed = 850.f;
        float maxTime = 0.45f;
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
        virtual bool corpseImpulse(std::size_t part, const JPH::Vec3& point,
            const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee) = 0;
        virtual bool corpseImpulseAtPoint(const JPH::Vec3& point,
            const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee,
            unsigned ignoredFragmentMask = 0) = 0;
        virtual bool groundFinisherImpulse(const JPH::Vec3& point, float strength, bool pullOut) = 0;
        virtual bool startWallPinCarry(const WallPinCarryParams& params) = 0;
        virtual WallPinCarryStatus pollWallPinCarry(
            JPH::RVec3& outWallPos, JPH::Vec3& outWallNormal, JPH::BodyID& outSurfaceId) const = 0;
        virtual void clearWallPinCarry() = 0;
        virtual void setWallPinned(bool pinned, std::size_t part = 0) = 0;
        virtual void collectCalmBodies(std::vector<JPH::Body*>& /*outSleep*/) const {}
        virtual void collectGlobalCrowdSleepBodies(
            std::vector<JPH::Body*>& /*outSleep*/, bool /*waterEnabled*/, float /*waterHeight*/) const
        {
        }
        virtual void wakeAllForUnpin(const JPH::Vec3& nudge) = 0;
        virtual void inherit(const RagdollStepAction& previous, RagdollEnhancement::ConeTwist* removed,
            JPH::PhysicsSystem* world = nullptr) = 0;
        virtual std::map<std::string, double> snapshot() const = 0;
        virtual float simulatedAge() const = 0;
        virtual bool isCreature() const { return false; }
    };
}
#endif
