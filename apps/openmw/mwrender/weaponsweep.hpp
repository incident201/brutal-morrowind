#ifndef OPENMW_MWRENDER_WEAPONSWEEP_H
#define OPENMW_MWRENDER_WEAPONSWEEP_H

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <osg/BoundingBox>
#include <osg/Matrixd>
#include <osg/Matrixf>
#include <osg/Node>
#include <osg/Quat>
#include <osg/Vec3f>
#include <osg/observer_ptr>

#include <components/esm/refid.hpp>

#include "../mwworld/ptr.hpp"

namespace MWRender
{
    class Camera;
    class WeaponSweepDebug;

    inline constexpr float npcGuardSweepMargin(bool isParry)
    {
        return isParry ? 11.5f : 7.0f;
    }

    enum class WeaponZone : unsigned char
    {
        Blade = 0, // Cutting/striking edge, blade, tip, axe/hammer head
        Shaft = 1, // Polearm/axe/hammer/staff handle/haft
        Grip = 2, // Hilt, pommel, hand grip
    };

    enum class SweepContactKind : unsigned char
    {
        None = 0,
        Wall = 1,
        Guard = 2,
        Actor = 3,
        Ragdoll = 4,
        Prop = 5,
    };

    struct WeaponMeshGeometry
    {
        std::vector<osg::Vec3f> vertices;
        std::vector<std::pair<std::size_t, std::size_t>> edges;
        std::vector<osg::Vec3f> recoilHull;
        osg::BoundingBoxf localBounds;
        float base = 0.f;
        float tip = 0.f;

        bool empty() const { return vertices.empty() || edges.empty(); }
    };

    struct WeaponPoseDecomposed
    {
        osg::Vec3f translation;
        osg::Vec3f scale{ 1.f, 1.f, 1.f };
        osg::Quat rotation;
        osg::Quat scaleRotation;

        WeaponPoseDecomposed() = default;
        explicit WeaponPoseDecomposed(const osg::Matrixf& matrix);
    };

    struct WeaponPoseHistory
    {
        osg::observer_ptr<osg::Node> node;
        WeaponMeshGeometry mesh;
        bool isSyntheticHand = false;
        bool recoilHullAttempted = false;
        ESM::RefId cachedWeaponType;

        osg::Matrixd previousMatrix;
        osg::Matrixd previousCamera;
        osg::Vec3f previousRootScale{ 1.f, 1.f, 1.f };
        osg::Vec3f previousRootPosition;
        osg::Quat previousRootAttitude;
        float previousFovRatio = 1.f;
        osg::Vec3f previousActorPosition;
        float previousClipTime = -1.f;
        bool history = false;

        // Wall-bounce recoil state (kept per mount)
        osg::Vec3f materialPoint;
        bool materialWitness = false;
        float recoilAge = -1.f;
        osg::Vec3f recoilFoldAxis;
        int recoilFoldDegrees = 0;
        bool recoilFoldValid = false;

        void resetHistory()
        {
            history = false;
            recoilAge = -1.f;
        }
    };

    struct WeaponColliderAdjust
    {
        float tipExtension = 0.f;      // Extra length past mesh.tip along blade axis (combat only, never wall bounce)
        float baseExtension = 0.f;     // Extra length past mesh.base along -Y for double-ended staves (combat only)
        float halfWidth = 0.f;         // Half-width of extra combat band around blade edges
        float combatDepthScale = 1.f;  // Pixel-preserving view-space depth restoration for 1st-person combat (never wall bounce)
        float forwardBias = 0.f;       // Optional forward reach along aim/facing
        osg::Vec3f aimForward;         // World-space forward direction used when forwardBias > 0
    };

    struct WeaponSweepSegment
    {
        osg::Vec3f from;
        osg::Vec3f to;
        osg::Vec3f localFrom;
        osg::Vec3f localTo;
        float t0 = 0.f;
        float t1 = 0.f;
        unsigned bucket = 0;
        bool motion = false;
        WeaponZone zone = WeaponZone::Blade;
        bool combatOnly = false;
    };

    struct SweepContact
    {
        SweepContactKind kind = SweepContactKind::None;
        MWWorld::Ptr target;
        osg::Vec3f position;
        osg::Vec3f normal;
        osg::Vec3f sweepFrom;
        osg::Vec3f sweepTo;
        osg::Vec3f sweepDir;
        osg::Vec3f materialPoint;
        float when = 0.f;
        float fraction = 0.f;
        int hitPart = -1;
        WeaponZone zone = WeaponZone::Blade;
        bool motion = false;
        ESM::RefId guardWeapon;
        std::string guardTexture;
    };

    struct WeaponSweepConfig
    {
        MWWorld::Ptr attacker;
        unsigned mount = 0;
        bool isPlayer = false;
        bool firstPerson = false;
        bool checkWallBounce = false;
        bool checkWallOcclusion = true;
        bool checkActors = false;
        bool checkRagdolls = false;
        bool checkProps = false;
        bool allowFollowThrough = false;
        bool isHalberd = false;
        ESM::RefId weaponType;
        osg::Vec3f eye;
        osg::Vec3f camForward;
        osg::Vec3f aimRight;
        osg::Vec3f aimUp;
        float nearClip = 1.f;
        const std::vector<MWWorld::Ptr>* alreadyHitActors = nullptr;
        const std::vector<MWWorld::Ptr>* alreadyHitProps = nullptr;
        const std::vector<MWWorld::Ptr>* alreadyHitRagdolls = nullptr;
        const std::vector<MWWorld::Ptr>* allowedTargets = nullptr; // null = any living actor (player)
        WeaponSweepDebug* debug = nullptr;
    };

    struct WeaponSweepRequest
    {
        std::uint64_t swingId = 0;
        std::string group;
        std::string wallBounceKey;
        unsigned mount = 0;
        bool meleeActive = false;
        bool wallActive = false;
        bool allowFollowThrough = false;
        bool isHalberd = false;
        ESM::RefId weaponType;
        bool restrictTargets = false;
        std::vector<MWWorld::Ptr> alreadyHitActors;
        std::vector<MWWorld::Ptr> alreadyHitProps;
        std::vector<MWWorld::Ptr> alreadyHitRagdolls;
        std::vector<MWWorld::Ptr> allowedTargets;
    };

    struct WeaponSweepResult
    {
        std::optional<SweepContact> wallContact;
        std::vector<SweepContact> actorContacts;
        std::vector<SweepContact> ragdollContacts;
        std::vector<SweepContact> propContacts;

        unsigned int sweepSegments = 0;
        unsigned int sweepCandidates = 0;
        unsigned int sweepConfirmed = 0;
        unsigned int subSteps = 0;
        float sweepMilliseconds = 0.f;
        osg::Vec3f previousBase, previousTip;
        osg::Vec3f currentBase, currentTip;
        osg::Matrixf currentMatrix;
    };

    WeaponZone classifyWeaponZone(const osg::Vec3f& localPoint, const ESM::RefId& weaponType, float base, float tip);
    WeaponMeshGeometry extractWeaponMesh(osg::Node* root, bool buildRecoilHull);
    WeaponMeshGeometry buildUnarmedHandGeometry(float radius = 6.f);
    bool ensureWeaponSweepMesh(
        WeaponPoseHistory& state, osg::Node* node, const ESM::RefId& weaponType, bool buildRecoilHull);

    // Centralized collider tuning shared by player and NPC weapon sweeps (never used for wall bounce).
    WeaponColliderAdjust computeWeaponColliderAdjust(bool isPlayer, bool firstPersonViewmodel,
        const ESM::RefId& weaponType, const WeaponMeshGeometry& mesh, const osg::Vec3f& aimForward);

    // Pure contact merging and post-wall pruning/sorting helpers (unit-tested directly).
    bool segmentIntersectsSolidCylinder(const osg::Vec3f& a, const osg::Vec3f& b, const osg::Vec3f& basePos,
        float radius, float height, const osg::Vec3f& sweepDir, float& outRatio, osg::Vec3f& outPos,
        osg::Vec3f& outNormal);
    void mergeActorContact(std::vector<SweepContact>& contacts, const SweepContact& candidate,
        bool allowFollowThrough, float& earliestStop, float guardTieWindow = 0.025f);
    bool hasPropBeforeOrAtWall(const WeaponSweepResult& result);
    bool hasRagdollBeforeOrAtWall(const WeaponSweepResult& result);
    void pruneAndSortSweepContacts(WeaponSweepResult& result);

    osg::Matrixf interpolateWeaponPose(const WeaponPoseDecomposed& a, const WeaponPoseDecomposed& b, float t);
    osg::Matrixf projectFirstPersonMatrix(const osg::Matrixd& pose, const osg::Matrixd& cameraWorld,
        const osg::Matrixd& invCameraWorld, float fovRatio);
    osg::Matrixf projectFirstPersonMatrix(
        const osg::Matrixd& pose, const osg::Matrixd& cameraWorld, float fovRatio);
    osg::Matrixf depthScaleFirstPersonMatrix(const osg::Matrixd& projectedPose, const osg::Matrixd& cameraWorld,
        const osg::Matrixd& invCameraWorld, float depthScale);
    osg::Matrixf depthScaleFirstPersonMatrix(
        const osg::Matrixd& projectedPose, const osg::Matrixd& cameraWorld, float depthScale);
    float angleBetweenQuats(const osg::Quat& a, const osg::Quat& b);

    // Samples current pose, updates history, builds sub-stepped swept segments, and returns
    // whether continuous motion history was valid for this step.
    bool sampleAndBuildWeaponSegments(WeaponPoseHistory& state, osg::Node* node, const osg::Node* actorRoot,
        const osg::Vec3f& actorPosition, const osg::Vec3f& rootScale, const osg::Vec3f& rootPosition,
        const osg::Quat& rootAttitude, const Camera* camera, bool firstPersonViewmodel, float firstPersonFov,
        bool buildRecoilHull, const ESM::RefId& weaponType, float duration, float clipTime,
        std::vector<WeaponSweepSegment>& outSegments, std::vector<std::pair<osg::Vec3f, osg::Vec3f>>& outRays,
        std::vector<unsigned>& outBuckets, std::vector<osg::Matrixf>* outStepMatrices,
        osg::Matrixf& outCurrentRaw, osg::Matrixf& outCurrentProjected, osg::Matrixf& outPreviousProjected,
        osg::Matrixf& outCameraWorld, float& outFovRatio, float& outNearClip, unsigned& outSubSteps,
        const WeaponColliderAdjust& colliderAdjust = {}, bool emitSegments = true);

    WeaponSweepResult evaluateWeaponSweep(const WeaponSweepConfig& config,
        std::span<const WeaponSweepSegment> segments, std::span<const std::pair<osg::Vec3f, osg::Vec3f>> rays,
        std::span<const unsigned> buckets, const WeaponMeshGeometry& mesh, const osg::Matrixf& currentMatrix,
        const osg::Matrixf& previousMatrix, const std::vector<osg::Matrixf>* stepMatrices = nullptr);
}

#endif
