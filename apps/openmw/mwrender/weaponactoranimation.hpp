#ifndef OPENMW_MWRENDER_WEAPONACTORANIMATION_H
#define OPENMW_MWRENDER_WEAPONACTORANIMATION_H

#include "actoranimation.hpp"
#include "weaponanimation.hpp"

#include <components/esm3/loadarmo.hpp>

#include <array>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include <osg/observer_ptr>

namespace MWRender
{
    // Equipment and the pose that holds it belong to the same skeleton.
    // NPCs have replaceable body parts, creatures have a single skinned model.
    class WeaponActorAnimation : public ActorAnimation, public WeaponAnimation
    {
    public:
        using ActorAnimation::ActorAnimation;

        virtual void reloadBrutalAnimations() = 0;
        std::map<std::string, osg::Vec3f> getShieldGeometryForAudit() const;
        virtual osg::Node* getPartNode(ESM::PartReferenceType part) const = 0;
        std::vector<std::array<osg::Vec3f, 3>> getProjectileShieldTriangles() const;
        ProjectileAttachment attachStuckProjectileToShield(VFS::Path::NormalizedView model, const osg::Vec3f& hitPosition,
            const osg::Vec3f& flight, const ESM::RefId& item);

        struct NpcGuardMeshTrace
        {
            unsigned int frame = 0;
            bool hit = false;
            float gap = 0.f;
            osg::Vec3f point;
            std::string texture;
        };

        struct NpcGuardRigAudit
        {
            unsigned frame = 0;
            std::map<std::string, osg::Matrixf> matrices;
            std::map<std::string, osg::Vec3f> vectors;
            std::map<std::string, float> scalars;
        };

        struct NpcGuardGeometry
        {
            bool enabled = false, active = false, shield = false, fitted = false;
            bool twoHanded = false, leftNatural = false;
            bool clamped = false, meshAvailable = false;
            bool jointLimited = false;
            bool releasing = false;
            bool recovering = false;
            bool cacheUsed = false, cacheNegative = false, fullSearch = false;
            bool sourceGroupMatches = false, sourceBlendActive = false, sourceHoldReached = false;
            bool referenceReady = false;
            bool goalNatural = false, goalWorking = false, goalFromSafe = false, pathAccepted = false;
            unsigned int frame = 0;
            unsigned int searchCandidates = 0;
            float weight = 0.f, contactError = 0.f, reachClamp = 0.f;
            float shoulderError = 0.f, gripError = 0.f;
            float sourceUpperLength = 0.f, sourceForeLength = 0.f;
            float finalUpperLength = 0.f, finalForeLength = 0.f;
            float wristSwingDegrees = 0.f, wristTwistDegrees = 0.f;
            float palmFlexDegrees = 0.f, palmSideDegrees = 0.f;
            float forearmTwistDegrees = 0.f, upperSwingDegrees = 0.f;
            float upperTwistDegrees = 0.f, signedElbowFlexDegrees = 0.f, elbowHingeErrorDegrees = 0.f;
            float totalPronationDegrees = 0.f, releaseTimeLeft = 0.f, overlayCorrectionDegrees = 0.f;
            float goalContactError = 0.f, goalTargetError = 0.f, goalReachClamp = 0.f, pathFraction = 0.f;
            float goalWristSwingDegrees = 0.f, goalWristTwistDegrees = 0.f;
            float goalPalmFlexDegrees = 0.f, goalPalmSideDegrees = 0.f;
            float goalForearmTwistDegrees = 0.f, goalUpperSwingDegrees = 0.f, goalUpperTwistDegrees = 0.f;
            float goalSignedElbowFlexDegrees = 0.f, goalElbowHingeErrorDegrees = 0.f;
            float goalBodyClearance = 0.f, goalInwardError = 0.f, goalStanceMargin = 0.f;
            float sourceTime = 0.f, sourceHoldTime = 0.f, impactWeight = 0.f;
            float sourceUpperLengthUnscaled = 0.f, sourceForeLengthUnscaled = 0.f;
            float finalUpperLengthUnscaled = 0.f, finalForeLengthUnscaled = 0.f;
            float maxLocalOrthoError = 0.f, maxLocalTranslationError = 0.f;
            float bodyClearance = 0.f;
            float elbowFlexDegrees = 0.f;
            float upperLocalOrthoError = 0.f, foreLocalOrthoError = 0.f, handLocalOrthoError = 0.f;
            float shieldCenterAbovePelvis = 0.f, shieldForwardDistance = 0.f, shieldTiltDegrees = 0.f;
            float leftGripError = 0.f, leftShoulderError = 0.f;
            float leftSourceUpperLengthUnscaled = 0.f, leftSourceForeLengthUnscaled = 0.f;
            float leftFinalUpperLengthUnscaled = 0.f, leftFinalForeLengthUnscaled = 0.f;
            float leftMaxLocalOrthoError = 0.f, leftMaxLocalTranslationError = 0.f;
            float leftWristSwingDegrees = 0.f, leftWristTwistDegrees = 0.f;
            float leftPalmFlexDegrees = 0.f, leftPalmSideDegrees = 0.f;
            float leftForearmTwistDegrees = 0.f, leftUpperSwingDegrees = 0.f, leftUpperTwistDegrees = 0.f;
            float leftSignedElbowFlexDegrees = 0.f, leftElbowHingeErrorDegrees = 0.f, leftBodyClearance = 0.f;
            osg::Vec3f requestedTarget, interceptPoint, sourceContact, itemContact;
            osg::Vec3f handTarget, sourceWrist, wrist, shoulder, elbow;
            osg::Vec3f itemAxis, requestedAxis, materialPoint;
            osg::Vec3f palmForward, palmLateral, palmNormal;
            osg::Vec3f skeletonShoulder, skeletonElbow, skeletonWrist;
            osg::Vec3f shieldCenter;
            osg::Vec3f goalWrist, goalContact;
            osg::Vec3f guardPelvis, guardTorso, shieldBottom, shieldTop, shieldBackPoint, shieldFrontPoint;
            osg::Vec3f renderActorOrigin, renderActorRight, renderActorForward, renderActorUp;
            osg::Vec3f leftSourceWrist, leftShoulder, leftElbow, leftWrist;
        };

        // Pass the full displacement from the attack origin to the threatened
        // body point. Its length constrains the guard at close quarters.
        void setNpcGuardTarget(bool enabled, bool shield, const osg::Vec3f& worldPoint,
            const osg::Vec3f& incomingDirection, const osg::Vec3f& strokeDirection = {});
        const NpcGuardGeometry& getNpcGuardGeometryForAudit() const { return mNpcGuardGeometry; }
        std::optional<NpcGuardMeshTrace> traceNpcGuardMeshForAudit(
            const osg::Vec3f& origin, const osg::Vec3f& end) const;
        // Combat keeps the last actual item-to-actor pose and reprojects it
        // through the actor's current transform. The audit uses its exact frame.
        std::optional<NpcGuardMeshTrace> traceNpcGuardMeshForCombat(
            const osg::Vec3f& origin, const osg::Vec3f& end) const;
        bool hasNpcGuardMeshForCombat() const;
        // Explicit one-shot capture of the next ready post-update paired solve.
        // No diagnostic maps are allocated during ordinary guard updates.
        void requestNpcGuardRigAudit();
        std::optional<NpcGuardRigAudit> getNpcGuardRigForAudit() const;

    protected:
        virtual bool isWorldActor() const { return true; }
        virtual float shieldViewmodelFov() const { return 0.f; }
        enum class Grip
        {
            Ordinary,
            ShortBlade,
            Dagger,
            Paired,
            PairedNpc,
        };
        void fitMeleeHandle(osg::ref_ptr<osg::Node>& attached, VFS::Path::NormalizedView model,
            std::string_view bonename, Grip grip, bool left = false);
        void updateNpcPairedFamily();
        void restoreShieldProjectiles(const MWWorld::ConstPtr& item, osg::Group* shield);
        std::string mNpcPairedModel;

        // Source matrices are restored before every update and blend capture. The
        // fit is applied only after the whole scene has evaluated its current pose.
        struct NpcGuardPose;
        std::shared_ptr<NpcGuardPose> mNpcGuardPose;
        NpcGuardGeometry mNpcGuardGeometry;
        void restoreNpcGuardPose();
        void fitNpcGuardPose(osg::NodeVisitor& visitor);
        void updateNpcGuardPose(float duration);
        void clearNpcGuardPose();
        struct NpcTwoHandGuardPose;
        std::shared_ptr<NpcTwoHandGuardPose> mNpcTwoHandGuardPose;
        bool mNpcGuardRigAuditRequested = false;
        std::optional<NpcGuardRigAudit> mNpcGuardRigAudit;
        bool usesNpcTwoHandGuard() const;
        void setNpcTwoHandGuardTarget(bool enabled, const osg::Vec3f& point, const osg::Vec3f& direction,
            const osg::Vec3f& stroke);
        void restoreNpcTwoHandGuardPose();
        void updateNpcTwoHandGuardPose(float duration);
        void fitNpcTwoHandGuardPose(osg::NodeVisitor& visitor);
        void clearNpcTwoHandGuardPose();
        std::optional<NpcGuardMeshTrace> traceNpcTwoHandGuardMeshForAudit(
            const osg::Vec3f& origin, const osg::Vec3f& end, bool combat = false) const;
        bool hasNpcTwoHandGuardMeshForCombat() const;
        std::optional<NpcGuardMeshTrace> traceNpcGuardMeshSnapshot(
            const osg::Vec3f& origin, const osg::Vec3f& end, bool combat) const;
        std::optional<osg::Matrixf> projectileShieldFrame(osg::Node& shield) const;

    private:
        struct WeaponHandleSeat
        {
            osg::observer_ptr<const osg::Node> source;
            osg::Vec3f shift;
            float turn = 0.f;
            float extension = 0.f;
            float pommel = 0.f;
            float tip = 0.f;
            float butt = 0.f;
            float cx = 0.f, cz = 0.f, rx = 0.f, rz = 0.f;
        };
        // Bounded per-actor cache, invalidated when SceneManager replaces a template.
        std::map<std::tuple<std::string, ESM::RefId, Grip, bool>, WeaponHandleSeat> mWeaponHandleSeats;
    };
}
#endif
