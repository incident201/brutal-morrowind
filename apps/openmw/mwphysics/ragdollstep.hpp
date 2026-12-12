#ifndef OPENMW_MWPHYSICS_RAGDOLLSTEP_H
#define OPENMW_MWPHYSICS_RAGDOLLSTEP_H

#include <cstdint>
#include <map>
#include <string>
#include <BulletDynamics/Dynamics/btActionInterface.h>
#include <LinearMath/btVector3.h>
class btTypedConstraint;

namespace MWPhysics
{
    // With split impulse off, Bullet adds ERP * depth / dt to the
    // separating velocity. Keep its default response for shallow contacts.
    inline btScalar ragdollSceneryErp(btScalar depth, btScalar dt)
    {
        constexpr btScalar normalErp = btScalar(.2);
        constexpr btScalar maxCorrectionSpeed = btScalar(60);
        return depth > 0 && dt > 0 ? btMin(normalErp, maxCorrectionSpeed * dt / depth) : normalErp;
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
        btVector3 point{ 0, 0, 0 };
        btVector3 impulse{ 0, 0, 0 };
        bool alreadyApplied = false;
    };

    struct RagdollFootContact
    {
        btVector3 position{ 0, 0, 0 };
        btVector3 velocity{ 0, 0, 0 };
        btScalar radius = 0;
        btScalar zMin = 0;
        btScalar zMax = 0;
        unsigned ignoredFragmentMask = 0;
        bool sliding = false;
    };

    class RagdollStepAction : public btActionInterface
    {
    public:
        virtual void beforeStep(btScalar dt) = 0;
        virtual int solverIterations() const = 0;
        virtual void configure(const RagdollControlConfig& config, btCollisionWorld* world) = 0;
        virtual bool impact(const RagdollImpact& event) = 0;
        virtual bool kick(std::size_t part, const btVector3& point, const btVector3& velocity,
            std::uint64_t id) = 0;
        virtual unsigned footNudge(const RagdollFootContact& contact) = 0;
        virtual bool corpseImpulse(std::size_t part, const btVector3& point,
            const btVector3& localDeltaV, const btVector3& carryDeltaV, bool isMelee) = 0;
        virtual bool corpseImpulseAtPoint(const btVector3& point,
            const btVector3& localDeltaV, const btVector3& carryDeltaV, bool isMelee,
            unsigned ignoredFragmentMask = 0) = 0;
        virtual bool groundFinisherImpulse(const btVector3& point, btScalar strength, bool pullOut) = 0;
        virtual void inherit(const RagdollStepAction& previous, btTypedConstraint* removed,
            btCollisionWorld* world = nullptr) = 0;
        virtual std::map<std::string, double> snapshot() const = 0;
        virtual bool isCreature() const { return false; }
        virtual bool needsFastSubsteps() const { return false; }
    };
}
#endif
