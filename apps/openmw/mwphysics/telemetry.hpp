#ifndef OPENMW_MWPHYSICS_TELEMETRY_H
#define OPENMW_MWPHYSICS_TELEMETRY_H

#include <cstdint>
#include <string>
#include <vector>

namespace MWPhysics
{
    struct PhysicsTelemetry
    {
        // Frame & world-level timings (ms)
        double frameDtMs = 0.0;
        double worldDoPhysicsMs = 0.0;
        double promotePropsMs = 0.0;
        double stepSimulationMs = 0.0;
        double stepPrepMs = 0.0;
        double actorMoveMs = 0.0;
        double dynamicsTotalMs = 0.0;
        double joltUpdateMs = 0.0;
        double joltUpdateCpuMs = 0.0;
        double ragdollHooksMs = 0.0;
        double substepDecisionMs = 0.0;
        double contactProcessMs = 0.0;
        double transformHistoryMs = 0.0;
        double syncAndLosMs = 0.0;
        double moveActorsMs = 0.0;
        double moveDynamicObjectsMs = 0.0;
        double moveNpcRagdollsMs = 0.0;
        double worldMiscMs = 0.0;

        // Steps & substeps
        std::uint32_t outerSteps = 0;
        std::uint32_t dynamicsSteps = 0;
        std::uint32_t joltUpdateCalls = 0;
        std::uint32_t joltCollisionSteps = 0;
        std::uint32_t effectiveVelSteps = 0;
        std::uint32_t effectivePosSteps = 0;
        bool heavyLoad = false;
        bool crowdIsolation = false;

        // Body counts
        std::uint32_t totalBodies = 0;
        std::uint32_t activeBodies = 0;
        std::uint32_t dynamicBodiesTotal = 0;
        std::uint32_t sleepingDynamicBodies = 0;
        std::uint32_t trackedRagdollBodies = 0;
        std::uint32_t activeRagdollBodies = 0;
        std::uint32_t trackedPropBodies = 0;
        std::uint32_t activePropBodies = 0;
        std::uint32_t ragdollCount = 0;
        std::uint32_t linearCastActiveBodies = 0;

        // Contacts, constraints, islands
        std::uint64_t contactsAdded = 0;
        std::uint64_t contactsPersisted = 0;
        std::uint64_t contactsRemoved = 0;
        std::uint64_t contactsValidated = 0;
        std::uint64_t contactsRejected = 0;
        std::uint64_t queuedContactEvents = 0;
        std::uint32_t totalConstraints = 0;
        std::uint32_t activeConstraints = 0;
        std::uint32_t activeIslands = 0;
        std::uint32_t largestIslandBodies = 0;

        // Multithreading
        std::uint32_t workerThreads = 0;
        double joltParallelism = 0.0;

        // Correctness & sync diagnostics
        std::uint64_t activations = 0;
        std::uint64_t deactivations = 0;
        double maxPenetration = 0.0;
        double totalKineticEnergy = 0.0;
        double maxLinearSpeed = 0.0;
        double maxAngularSpeed = 0.0;
        double maxJointError = 0.0;
        std::uint32_t dynamicTransformSyncs = 0;
        std::uint32_t dynamicAuthoritativeSyncs = 0;
        std::uint32_t ragdollPoseSyncs = 0;
        std::uint32_t ragdollBoneWrites = 0;
        std::uint32_t ragdollMoveObjectCalls = 0;
        std::uint32_t promotedPropsCount = 0;

        // Render / OSG profiling telemetry (previous completed frame, ms & counts)
        double osgEventMs = 0.0;
        double osgUpdateMs = 0.0;
        double osgUpdateWallMs = 0.0;
        double osgCullMs = 0.0;
        double osgDrawMs = 0.0;
        double osgGpuMs = 0.0;
        double osgRenderingTraversalsWallMs = 0.0;
        double postUpdateSamplesMs = 0.0;
        double luaFinishWaitMs = 0.0;
        double engineMechanicsMs = 0.0;
        double engineWorldMs = 0.0;
        double engineGuiMs = 0.0;
        double engineFocusMs = 0.0;
        double engineScriptMs = 0.0;
        double engineLuaSyncMs = 0.0;
        double engineLuaMs = 0.0;

        double rigSkinMs = 0.0;
        double rigCullOtherMs = 0.0;
        double rigUpdateBoundsMs = 0.0;
        double lightListMs = 0.0;
        double corpseBatchUpdateMs = 0.0;

        std::uint32_t rigCullCalls = 0;
        std::uint32_t rigSkinExecuted = 0;
        std::uint32_t rigSkinSkippedFrame = 0;
        std::uint32_t rigSkinSkippedPose = 0;
        std::uint32_t rigVerticesSkinned = 0;
        std::uint32_t rigBoundsCalls = 0;
        std::uint32_t rigBoundsUpdated = 0;
        std::uint32_t lightListCalls = 0;
        std::uint32_t lightListRecomputed = 0;

        std::uint32_t corpseBatchBaked = 0;
        std::uint32_t corpseBatchBuckets = 0;
        std::uint32_t corpseBatchDrawables = 0;
        std::uint32_t corpseBatchRebuilds = 0;
        std::uint32_t corpseBatchUnbakes = 0;

        std::uint32_t osgVisibleDrawables = 0;
        std::uint32_t osgStateGraphs = 0;
        std::uint32_t osgOrderedLeaves = 0;
        std::uint32_t osgVisibleVertices = 0;
        std::uint32_t osgVisiblePrimitives = 0;
    };

    struct ActiveBodyDiagnostic
    {
        std::uint32_t bodyIndex = 0;
        std::uint32_t layer = 0;
        std::string kind;
        std::string refId;
        double linearSpeed = 0.0;
        double angularSpeed = 0.0;
        double posX = 0.0;
        double posY = 0.0;
        double posZ = 0.0;
        std::uint32_t islandIndex = 0;
        std::uint32_t velStepsOverride = 0;
        std::uint32_t posStepsOverride = 0;
        bool linearCast = false;
        double mass = 0.0;
    };
}

#endif
