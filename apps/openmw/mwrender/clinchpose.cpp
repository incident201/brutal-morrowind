#include "camera.hpp"
#include "griparms.hpp"
#include "npcanimation.hpp"
#include "npcguardik.hpp"
#include "rotatecontroller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <ranges>
#include <vector>

#include <osg/FrameStamp>
#include <osg/Geometry>
#include <osg/MatrixTransform>
#include <components/sceneutil/skeleton.hpp>
#include <components/debug/debuglog.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwworld/class.hpp"

namespace MWRender
{
    namespace
    {
        constexpr float maximumCorrection = 28.f;
        constexpr float blendTime = .2f;

        std::optional<osg::Matrixf> nodeWorld(osg::Node* node)
        {
            if (!node)
                return std::nullopt;
            const auto paths = node->getParentalNodePaths();
            if (paths.empty())
                return std::nullopt;
            return osg::computeLocalToWorld(paths.front());
        }

        class BladeTipVisitor : public osg::NodeVisitor
        {
            osg::Matrixf mRootInverse;
        public:
            float tip = 0.f;
            explicit BladeTipVisitor(osg::Node* root)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , mRootInverse(osg::Matrixf::inverse(osg::computeLocalToWorld(osg::NodePath{ root })))
            {
                setNodeMaskOverride(~0u);
            }
            void apply(osg::Geometry& geometry) override
            {
                const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry.getVertexArray());
                if (!vertices)
                    return;
                // All model transforms are included, but the actor's animated/race
                // transform is excluded. Sword meshes extend along local +Y.
                const osg::Matrixf local = osg::computeLocalToWorld(getNodePath()) * mRootInverse;
                for (const auto& vertex : *vertices)
                {
                    const float y = (vertex * local).y();
                    if (std::isfinite(y))
                        tip = std::max(tip, y);
                }
            }
        };

        struct Contact
        {
            float a = 0.f, b = 0.f;
            osg::Vec3f delta;
            float distance2 = std::numeric_limits<float>::max();
        };

        Contact closestInterior(const osg::Vec3f& p, const osg::Vec3f& u, const osg::Vec3f& rangeA,
            const osg::Vec3f& q, const osg::Vec3f& w, const osg::Vec3f& rangeB)
        {
            Contact best;
            const float uu = u * u, ww = w * w, uw = u * w;
            if (uu < 1e-6f || ww < 1e-6f)
                return best;
            const osg::Vec3f d = q - p;
            const auto candidate = [&](float a, float b) {
                const osg::Vec3f delta = d + w * b - u * a;
                const float distance2 = delta.length2();
                if (distance2 < best.distance2)
                    best = { a, b, delta, distance2 };
            };
            // The constrained quadratic reaches its minimum either inside the
            // rectangle or on one of its four edges. This also handles parallel blades.
            const float determinant = uu * ww - uw * uw;
            if (determinant > 1e-6f * uu * ww)
            {
                const float a = ((d * u) * ww - (d * w) * uw) / determinant;
                const float b = ((d * u) * uw - (d * w) * uu) / determinant;
                if (a >= rangeA.x() && a <= rangeA.y() && b >= rangeB.x() && b <= rangeB.y())
                    candidate(a, b);
            }
            for (float a : { rangeA.x(), rangeA.y() })
                candidate(a, std::clamp(((p + u * a - q) * w) / ww, rangeB.x(), rangeB.y()));
            for (float b : { rangeB.x(), rangeB.y() })
                candidate(std::clamp(((q + w * b - p) * u) / uu, rangeA.x(), rangeA.y()), b);
            return best;
        }

        float smooth(float x)
        {
            x = std::clamp(x, 0.f, 1.f);
            return x * x * (3.f - 2.f * x);
        }
    }

    osg::Vec3f NpcAnimation::getClinchBladeRange()
    {
        osg::Node* node = getWeaponNode();
        if (node != mClinchBladeNode.get() || mViewmodelSet != mClinchBladeViewmodelSet)
        {
            mClinchBladeNode = node;
            mClinchBladeViewmodelSet = mViewmodelSet;
            mClinchBladeRange = {};
            if (node)
            {
                BladeTipVisitor visitor(node);
                node->accept(visitor);
                // Exclude pommel, grip, guard and the unstable tip. The interval
                // scales with the actual equipped mesh, including short swords.
                if (visitor.tip >= 8.f && visitor.tip <= 250.f)
                {
                    // The lower blade of a claymore is long enough to meet a
                    // shortsword without bringing the hilt back into the body.
                    const float start = mViewmodelSet == BrutalViewmodel_Paired ? .14f : .25f;
                    mClinchBladeRange = osg::Vec3f(std::max(3.f, visitor.tip * start), visitor.tip * .75f, visitor.tip);
                }
            }
        }
        return mClinchBladeRange;
    }

    bool NpcAnimation::canFitSwordClinchPose(NpcAnimation& opponent)
    {
        return mViewMode == VM_FirstPerson && !useFullBodyFirstPerson() && !mBodyAwareness
            && getNode("Bip01 L Clavicle") && getNode("Bip01 R Clavicle")
            && getClinchBladeRange().y() > getClinchBladeRange().x()
            && opponent.getClinchBladeRange().y() > opponent.getClinchBladeRange().x()
            && nodeWorld(getWeaponNode()).has_value() && nodeWorld(opponent.getWeaponNode()).has_value();
    }

    void NpcAnimation::restoreTransientPose()
    {
        restoreNpcGuardPose();
        restoreNpcTwoHandGuardPose();
        ActorAnimation::restoreTransientPose();
        const auto restoreArmPitch = [this] {
            bool restored = mShieldElbowController && mShieldElbowController->restoreTransientPose();
            for (const auto& controller : mFirstPersonArmPitchControllers)
                if (controller && controller->restoreTransientPose())
                    restored = true;
            return restored;
        };
        if (!mSprintSourcePose.empty())
        {
            for (const auto& [node, source] : mSprintSourcePose)
                if (osg::ref_ptr<osg::MatrixTransform> ref; node.lock(ref))
                    ref->setMatrix(source);
            mSprintSourcePose.clear();
            for (auto* body : { mBodyAwarenessAnimation.get(), mPlayerShadowAnimation.get() })
                if (body && body->mSkeleton)
                    body->mSkeleton->bumpPoseVersion();
        }
        if (!mKickSourcePose.empty())
        {
            for (const auto& [node, source] : mKickSourcePose | std::views::reverse)
                if (osg::ref_ptr<osg::MatrixTransform> ref; node.lock(ref))
                    ref->setMatrix(source);
            mKickSourcePose.clear();
            for (auto* body : { mBodyAwarenessAnimation.get(), mPlayerShadowAnimation.get(), this })
                if (body && body->mSkeleton)
                    body->mSkeleton->bumpPoseVersion();
        }
        const bool wipeFitted = !mSwordWipeSourcePose.empty();
        for (const auto& [node, source] : mSwordWipeSourcePose)
            if (osg::ref_ptr<osg::MatrixTransform> ref; node.lock(ref))
                ref->setMatrix(source);
        mSwordWipeSourcePose.clear();
        const bool bowArmFitted = !mBowArmSourcePose.empty();
        for (const auto& [node, source] : mBowArmSourcePose | std::views::reverse)
            if (osg::ref_ptr<osg::MatrixTransform> ref; node.lock(ref))
                ref->setMatrix(source);
        mBowArmSourcePose.clear();
        if (!wipeFitted && !bowArmFitted && mClinchSourcePose.empty() && mSwordWallSourcePose.empty()
            && mSpearSourcePose.empty() && mHeldGripSourcePose.empty() && mBackstabSourcePose.empty())
        {
            if (restoreArmPitch() && mSkeleton)
                mSkeleton->bumpPoseVersion();
            return;
        }
        for (const auto& [node, source] : mBackstabSourcePose | std::views::reverse)
            if (osg::ref_ptr<osg::MatrixTransform> ref; node.lock(ref))
                ref->setMatrix(source);
        mBackstabSourcePose.clear();
        if (osg::ref_ptr<SceneUtil::Skeleton> skeleton; mBackstabVictimSkeleton.lock(skeleton))
            skeleton->bumpPoseVersion();
        mBackstabVictimSkeleton = nullptr;
        for (const auto& [node, source] : mHeldGripSourcePose | std::views::reverse)
            if (osg::ref_ptr<osg::MatrixTransform> ref; node.lock(ref))
                ref->setMatrix(source);
        mHeldGripSourcePose.clear();
        for (const auto& [node, source] : mSwordWallSourcePose | std::views::reverse)
            if (osg::ref_ptr<osg::MatrixTransform> ref; node.lock(ref))
                ref->setMatrix(source);
        mSwordWallSourcePose.clear();
        // Recoil is fitted on top of the close spear grip.
        for (const auto& [node, source] : mSpearSourcePose | std::views::reverse)
            if (osg::ref_ptr<osg::MatrixTransform> ref; node.lock(ref))
                ref->setMatrix(source);
        mSpearSourcePose.clear();
        for (const auto& [node, source] : mClinchSourcePose | std::views::reverse)
            if (osg::ref_ptr<osg::MatrixTransform> ref; node.lock(ref))
                ref->setMatrix(source);
        mClinchSourcePose.clear();
        if (osg::ref_ptr<SceneUtil::Skeleton> skeleton; mClinchAttackerSkeleton.lock(skeleton))
            skeleton->bumpPoseVersion();
        mClinchAttackerSkeleton = nullptr;
        // The fitters captured the already aimed limbs. Remove their edits
        // before restoring the pre-pitch source, otherwise the fit could put
        // that additive rotation back on a bone with no animation track.
        restoreArmPitch();
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
        if (mBodyAwarenessAnimation && mBodyAwarenessAnimation->mSkeleton)
            mBodyAwarenessAnimation->mSkeleton->bumpPoseVersion();
    }

    std::optional<osg::Vec3f> NpcAnimation::groundFinisherStrikeOffset(std::string_view group, float pitch)
    {
        const float hit = getTextKeyTime(std::string(group) + ": hit");
        const bool sweeping = hasPolearmViewmodel();
        const bool dualDagger = mViewmodelSet == BrutalViewmodel_Dagger;
        const auto mount = sampleBoneInModelSpace(
            group, dualDagger ? "Brutal Left Weapon" : "Weapon Bone", hit + (sweeping ? .018f : 0.f));
        const auto eye = sampleBoneInModelSpace(group, "Brutal Camera Pivot", hit);
        const auto carrier = sampleBoneInModelSpace(group, "Brutal Camera Carrier", hit);
        const auto root = nodeWorld(mObjectRoot);
        if (hit < 0.f || !mount || !eye || !carrier || !root)
            return std::nullopt;

        float reach = getClinchBladeRange().z();
        if (reach <= 0.f)
            return std::nullopt;
        if (sweeping)
            reach = std::min(reach * .65f, 38.f);

        const osg::Vec3f pivot = eye->getTrans() + carrier->getTrans();
        const osg::Quat tilt(pitch, -osg::X_AXIS);
        const osg::Vec3f strikingPoint = osg::Vec3f(0.f, reach, 0.f) * *mount;
        const osg::Vec3f worldPoint = (pivot + tilt * (strikingPoint - pivot)) * *root;
        const auto& actor = mPtr.getRefData().getPosition();
        return osg::Quat(actor.rot[2], osg::Z_AXIS) * (worldPoint - actor.asVec3());
    }

    float NpcAnimation::groundFinisherCameraDrop(std::string_view group, float time) const
    {
        const auto carrier = sampleBoneInModelSpace(group, "Brutal Camera Carrier", time);
        const auto root = nodeWorld(mObjectRoot);
        return carrier && root ? -osg::Matrixf::transform3x3(osg::Vec3f(carrier->getTrans()), *root).z() : 0.f;
    }

    void NpcAnimation::fitPlayerGrabPose()
    {
        if (!mPlayerDeathView || isRagdollPose() || mPtr.isEmpty())
            return;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!stats.isHeldByNpc() || stats.isDead())
            return;
        const auto npc = stats.mBrutalGrabber.ptrOrEmpty();
        auto* attacker = npc.isEmpty() ? nullptr
            : MWBase::Environment::get().getWorld()->getAnimation(npc);
        if (!attacker)
            return;
        const auto hand = attacker->getBoneWorldMatrix("Bip01 L Hand");
        const auto neck = getBoneWorldMatrix("Bip01 Neck");
        auto pelvis = getBoneWorldMatrix("Bip01 Pelvis");
        if (!hand || !neck || !pelvis)
            return;

        // Both skeletons have just evaluated their native keyframes. Carry the
        // entire animated body by the neck, never stretch a spine or constrain
        // the ragdoll by one joint. The next frame re-evaluates the pelvis KF.
        const float yaw = npc.getRefData().getPosition().rot[2];
        const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.f);
        const auto finger = attacker->getBoneWorldMatrix("Bip01 L Finger2");
        osg::Vec3f palm = finger ? (hand->getTrans() + finger->getTrans()) * .5f : hand->getTrans();

        // Shorter attackers need to raise the shoulder angle, especially in
        // the follow-through. Measure the animated leg extension (including
        // the struggle) and rotate the entire arm about its real socket.
        const auto left = getBoneWorldMatrix("Bip01 L Foot");
        const auto right = getBoneWorldMatrix("Bip01 R Foot");
        const auto shoulder = attacker->getBoneWorldMatrix("Bip01 L UpperArm");
        if (left && right && shoulder)
        {
            const float floor = std::max(npc.getRefData().getPosition().pos[2], mPtr.getRefData().getPosition().pos[2]);
            const float height = neck->getTrans().z() - std::min(left->getTrans().z(), right->getTrans().z());
            const osg::Vec3f pivot = shoulder->getTrans();
            const osg::Vec3f arm = palm - pivot;
            const float z = std::min(floor + height + 10.f - pivot.z(), arm.length() * .85f);
            auto* upper = attacker->getBoneTransform("Bip01 L UpperArm");
            if (z > arm.z() && upper)
            {
                osg::Vec3f desired(arm.x(), arm.y(), 0.f);
                if (desired.normalize() < .001f)
                {
                    desired = forward;
                    if (desired.normalize() < .001f)
                        desired = osg::Vec3f(0.f, 1.f, 0.f);
                }
                desired *= std::sqrt(std::max(0.f, arm.length2() - z * z));
                desired.z() = z;
                osg::Quat rise;
                rise.makeRotate(arm, desired);
                mClinchSourcePose.emplace_back(upper, upper->getMatrix());
                mClinchAttackerSkeleton = attacker->getSkeleton();
                attacker->setBoneWorldMatrix("Bip01 L UpperArm", *shoulder * osg::Matrixf::translate(-pivot)
                    * osg::Matrixf::rotate(rise) * osg::Matrixf::translate(pivot));
                upper->dirtyBound();
                if (auto* skeleton = attacker->getSkeleton())
                {
                    skeleton->bumpPoseVersion();
                    skeleton->markDirty();
                }
                if (auto* attackerRoot = attacker->getObjectRoot())
                    attackerRoot->dirtyBound();
                palm = pivot + desired;
            }
        }
        const auto target = palm + forward * 5.f;
        const float t = std::clamp(getCurrentTime("brutal_player_held") / .12f, 0.f, 1.f);
        pelvis->setTrans(pelvis->getTrans() + (target - neck->getTrans()) * (t * t * (3.f - 2.f * t)));
        if (auto* pelvisNode = getBoneTransform("Bip01 Pelvis"))
            mClinchSourcePose.emplace_back(pelvisNode, pelvisNode->getMatrix());
        setBoneWorldMatrix("Bip01 Pelvis", *pelvis);
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
    }

    std::optional<osg::Vec3f> NpcAnimation::getSwordClinchContact(std::uint64_t id) const
    {
        if (id == 0)
            return std::nullopt;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!stats.mBrutalClinchActive || stats.mBrutalClinchId != id
            || stats.mBrutalClinchPhase < 1 || stats.mBrutalClinchPhase > 2)
            return std::nullopt;
        std::lock_guard<std::mutex> lock(mCachedClinchContactMutex);
        if (id != mCachedClinchContactId)
            return std::nullopt;
        return mCachedClinchContact;
    }

    void NpcAnimation::fitSwordClinchPose(osg::NodeVisitor& visitor)
    {
        // Refresh even on cancellation/death/paused frames without runAnimation.
        updateBodyAwarenessClinchVisibility();
        auto& audit = mSwordClinchGeometry;
        audit.active = audit.fitted = audit.clamped = false;
        audit.weight = 0.f;
        // Unknown until this frame's fit completes; an early return must not report a contact.
        audit.finalGap = std::numeric_limits<float>::infinity();
        struct ClinchContactPublisher
        {
            NpcAnimation& mSelf;
            ~ClinchContactPublisher()
            {
                std::lock_guard<std::mutex> lock(mSelf.mCachedClinchContactMutex);
                mSelf.mCachedClinchContactId = mSelf.mClinchPoseId;
                mSelf.mCachedClinchContact = mSelf.mSwordClinchGeometry.contact();
            }
        } contactPublisher{ *this };
        if (mPtr != MWMechanics::getPlayer() || mViewMode != VM_FirstPerson || useFullBodyFirstPerson()
            || mBodyAwareness || isRagdollPose() || !visitor.getFrameStamp())
        {
            mClinchWasContest = false;
            mClinchLastCorrection = {};
            mClinchExitCorrection = {};
            mClinchShouldersActive = false;
            mClinchShoulderWeight = mClinchShoulderExitWeight = 0.f;
            return;
        }
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead())
        {
            mClinchWasContest = false;
            mClinchLastCorrection = {};
            mClinchExitCorrection = {};
            mClinchShouldersActive = false;
            mClinchShoulderWeight = mClinchShoulderExitWeight = 0.f;
            return;
        }
        const double now = visitor.getFrameStamp()->getSimulationTime();
        const bool contest = stats.mBrutalClinchActive && stats.mBrutalClinchPhase <= 2;
        const bool polearm = hasPolearmViewmodel();
        auto world = MWBase::Environment::get().getWorld();
        auto* opponent = stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty() ? nullptr
            : dynamic_cast<NpcAnimation*>(world->getAnimation(stats.mBrutalClinchOpponent.ptrOrEmpty()));
        const auto playerMatrix = nodeWorld(getWeaponNode());
        const auto opponentMatrix = opponent ? nodeWorld(opponent->getWeaponNode()) : std::nullopt;
        osg::Vec3f correction;
        float polearmExit = 0.f;
        audit.frame = visitor.getTraversalNumber();
        audit.phase = stats.mBrutalClinchPhase;
        audit.elapsed = stats.mBrutalClinchElapsed;
        audit.sourceElapsed = contest
            ? std::max(0.f, getCurrentTime("brutal_clinch") - getTextKeyTime("brutal_clinch: start")) : 0.f;
        if (contest && opponent && playerMatrix && opponentMatrix && canFitSwordClinchPose(*opponent))
        {
            if (mClinchPoseId != stats.mBrutalClinchId)
            {
                mClinchPoseId = stats.mBrutalClinchId;
                mClinchExitCorrection = {};
            }
            // Follow the running entry clip while the pair approaches. A separate
            // alignment gate would snap the fit on after the arms have settled.
            audit.active = true;
            audit.playerHilt = playerMatrix->getTrans();
            audit.opponentHilt = opponentMatrix->getTrans();
            // OSG uses row vectors. Keep scale in the +Y axes: parameters remain
            // model-local units even with the NPC's anisotropic race weight.
            audit.playerAxis = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), *playerMatrix);
            audit.opponentAxis = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), *opponentMatrix);
            audit.playerRange = getClinchBladeRange();
            audit.opponentRange = opponent->getClinchBladeRange();
            const auto contact = closestInterior(audit.playerHilt, audit.playerAxis, audit.playerRange,
                audit.opponentHilt, audit.opponentAxis, audit.opponentRange);
            audit.rawGap = std::sqrt(contact.distance2);
            audit.requestedCorrection = contact.delta;
            correction = contact.delta;
            audit.clamped = correction.length2() > maximumCorrection * maximumCorrection;
            if (audit.clamped)
                correction *= maximumCorrection / correction.length();
            audit.weight = smooth(audit.sourceElapsed / blendTime);
            correction *= audit.weight;
            mClinchLastCorrection = correction;
            mClinchWasContest = true;
            // Contact fitting is visual only. It never changes the click
            // outcome or cancels an already accepted contest.
        }
        else
        {
            if (mClinchWasContest)
            {
                mClinchWasContest = false;
                mClinchExitTime = now;
                mClinchExitCorrection = mClinchLastCorrection;
            }
            const float fade = 1.f - smooth(static_cast<float>(now - mClinchExitTime) / .2f);
            correction = mClinchExitCorrection * fade;
            audit.weight = fade;
            if (polearm && stats.mBrutalClinchActive && stats.mBrutalClinchPhase >= 3)
                polearmExit = 1.f - smooth(static_cast<float>(now - mClinchExitTime) / .55f);
        }
        // Diagnostics only: compare the authored contest pose without any fit.
        static const bool sFitDiagnosticsOff = std::getenv("BRUTAL_CLINCH_FIT_DIAGNOSTICS_OFF") != nullptr;
        if (sFitDiagnosticsOff)
            correction = {};
        audit.correction = correction;
        const bool daggerShoulders = mViewmodelSet == BrutalViewmodel_Dagger && mBodyAwarenessAnimation;
        const bool shouldersActive = daggerShoulders && stats.mBrutalClinchActive;
        if (!shouldersActive && mClinchShouldersActive)
            mClinchShoulderExitWeight = mClinchShoulderWeight;
        mClinchShouldersActive = shouldersActive;
        const float shoulderWeight = !daggerShoulders ? 0.f
            : shouldersActive ? (contest ? smooth(audit.sourceElapsed / blendTime) : 1.f)
                              : mClinchShoulderExitWeight * smooth(stats.mBrutalClinchBlendOut / blendTime);
        mClinchShoulderWeight = shoulderWeight;
        static const bool sShoulderAudit = std::getenv("BRUTAL_CLINCH_SHOULDER_AUDIT") != nullptr;
        if (sShoulderAudit)
            Log(Debug::Info) << "ClinchShoulders frame=" << audit.frame << " active=" << shouldersActive
                             << " source=" << audit.sourceElapsed << " weight=" << shoulderWeight
                             << " exitFrom=" << mClinchShoulderExitWeight
                             << " remaining=" << stats.mBrutalClinchBlendOut;
        const bool pairedShoulders = hasPairedViewmodel() && (stats.mBrutalClinchActive || stats.mBrutalClinchBlendOut > 0.f);
        if (correction.length2() < 1e-8f && !audit.active && polearmExit <= 0.f && shoulderWeight <= 0.f && !pairedShoulders)
            return;

        const auto cameraBefore = getBoneWorldMatrix("Camera");
        const auto clavicleNode = [&](std::string_view name) -> osg::MatrixTransform* {
            const auto found = getNodeMap().find(name);
            return found == getNodeMap().end() ? nullptr : found->second.get();
        };
        std::array<osg::MatrixTransform*, 2> clavicles{ clavicleNode("Bip01 L Clavicle"),
            clavicleNode("Bip01 R Clavicle") };
        if (!clavicles[0] || !clavicles[1])
            return;
        // The fit shifts both clavicles rigidly. It must never bring the arms' own
        // shoulder ends into the first-person view (a sloped stair, a spear held
        // wide): shorten the shift until no more of the shoulders is on screen
        // than in the authored pose.
        audit.exposureScale = 1.f;
        const bool pairedGrip = hasPairedViewmodel() || polearm;
        constexpr std::array<std::array<std::string_view, 3>, 2> sideBones{ {
            { "Bip01 L Clavicle", "Bip01 L UpperArm", "Bip01 L Forearm" },
            { "Bip01 R Clavicle", "Bip01 R UpperArm", "Bip01 R Forearm" },
        } };
        if (auto* camera = world->getCamera(); camera && !pairedGrip)
        {
            const osg::Matrixf view = camera->getViewMatrix();
            double fov = mFirstPersonFieldOfView, aspect = 1., near = 1., far = 8192.;
            if (camera->getProjectionMatrix().getPerspective(fov, aspect, near, far) && aspect > 0.0)
            {
                const float tanY = std::tan(osg::DegreesToRadians(float(mFirstPersonFieldOfView)) * .5f) * 1.05f;
                const float tanX = tanY * float(aspect);
                std::array<osg::Vec3f, 10> points;
                std::size_t pointCount = 0;
                for (const auto& [clavicleName, upperName, foreName] : sideBones)
                {
                    const auto clavicle = getBoneWorldMatrix(clavicleName);
                    const auto upper = getBoneWorldMatrix(upperName);
                    const auto fore = getBoneWorldMatrix(foreName);
                    if (!clavicle || !upper || !fore)
                        continue;
                    for (float t : { .5f, 1.f })
                        points[pointCount++] = clavicle->getTrans() * (1.f - t) + upper->getTrans() * t;
                    for (float t : { .25f, .5f, .75f })
                        points[pointCount++] = upper->getTrans() * (1.f - t) + fore->getTrans() * t;
                }
                // Sleeves and pauldrons are thicker than the bones: test spheres, not points.
                constexpr float radius = 7.f;
                const float slackX = radius * std::sqrt(1.f + tanX * tanX),
                            slackY = radius * std::sqrt(1.f + tanY * tanY);
                const auto visible = [&](const osg::Vec3f& shift) {
                    int count = 0;
                    for (std::size_t i = 0; i < pointCount; ++i)
                    {
                        const osg::Vec3f v = (points[i] + shift) * view;
                        const float depth = -v.z();
                        if (depth > float(near) - radius && std::abs(v.x()) < depth * tanX + slackX
                            && std::abs(v.y()) < depth * tanY + slackY)
                            ++count;
                    }
                    return count;
                };
                const int authored = visible(osg::Vec3f());
                float scale = 1.f;
                while (scale > 0.f && visible(correction * scale) > authored)
                    scale = std::max(0.f, scale - .125f);
                audit.exposureScale = scale;
                correction *= scale;
                audit.correction = correction;
            }
        }
        if (pairedGrip)
        {
            std::array<GripArm, 2> arms;
            osg::Matrixf fitted;
            const auto local = [](osg::MatrixTransform* bone) { return osg::Matrixf(bone->getMatrix()); };
            const float yaw = mPtr.getRefData().getPosition().rot[2];
            // The high polearm grip brings the dominant elbow into view at
            // the side. The close grip needs the same help on the support arm.
            GripArmLimits limits;
            limits.clavicleTurn = osg::DegreesToRadians(polearm ? 25.f : 33.f);
            if (polearm)
            {
                auto& elbow = limits.elbows[0];
                elbow.guide.set(std::sin(yaw), std::cos(yaw), -.4f);
                elbow.turn = osg::DegreesToRadians(55.f) * audit.weight;
                if (polearmExit > 0.f)
                {
                    // The release folds the dominant arm back toward the camera.
                    // Support its elbow longer than the fading blade correction.
                    elbow.guide -= osg::Vec3f(std::cos(yaw), -std::sin(yaw), 0.f) * (.35f * polearmExit);
                    elbow.turn = osg::DegreesToRadians(72.f) * polearmExit;
                }
            }
            else
            {
                // Keep both elbows tucked downward during two-handed clinch so neither
                // forearm flares horizontally across the face when blade contact pulls back.
                const osg::Vec3f fwd(std::sin(yaw), std::cos(yaw), 0.f);
                const osg::Vec3f right(std::cos(yaw), -std::sin(yaw), 0.f);
                limits.elbows[0].guide = fwd * 0.35f + right * 0.25f + osg::Vec3f(0.f, 0.f, -0.90f);
                limits.elbows[0].turn = osg::DegreesToRadians(52.f) * audit.weight;
                limits.elbows[1].guide = fwd * 0.35f - right * 0.25f + osg::Vec3f(0.f, 0.f, -0.90f);
                limits.elbows[1].turn = osg::DegreesToRadians(52.f) * audit.weight;
            }
            if (!solveSharedGripArms(
                    getNodeMap(), osg::Matrixf::translate(correction), {}, local, arms, fitted, limits))
                return;
            for (const auto& arm : arms)
            {
                if (arm.clavicle)
                {
                    mClinchSourcePose.emplace_back(arm.clavicle, arm.clavicleSource);
                    arm.clavicle->setMatrix(arm.clavicleResult);
                }
                for (std::size_t joint = 0; joint < arm.bones.size(); ++joint)
                {
                    mClinchSourcePose.emplace_back(arm.bones[joint], arm.source[joint]);
                    arm.bones[joint]->setMatrix(arm.result[joint]);
                }
            }
            audit.correction = fitted.getTrans();
            if (contest)
                mClinchLastCorrection = audit.correction;
        }
        else
        {
            std::array<osg::NodePath, 2> parentPaths;
            for (std::size_t i = 0; i < clavicles.size(); ++i)
            {
                auto paths = clavicles[i]->getParentalNodePaths();
                if (paths.empty())
                    return;
                paths.front().pop_back();
                parentPaths[i] = std::move(paths.front());
            }
            for (std::size_t i = 0; i < clavicles.size(); ++i)
            {
                auto* clavicle = clavicles[i];
                osg::Matrixd invParentD;
                if (!invParentD.invert(osg::computeLocalToWorld(parentPaths[i])))
                    continue;
                const osg::Matrixf parentInverse(invParentD);
                const osg::Matrixf source = clavicle->getMatrix();
                const auto wall = std::find_if(mSwordWallSourcePose.begin(), mSwordWallSourcePose.end(),
                    [clavicle](const auto& entry) { return entry.first.get() == clavicle; });
                mClinchSourcePose.emplace_back(clavicle, wall == mSwordWallSourcePose.end() ? source : wall->second);
                osg::Matrixf fitted = source;
                fitted.setTrans(source.getTrans() + osg::Matrixf::transform3x3(correction, parentInverse));
                clavicle->setMatrix(fitted);
            }
        }
        if (shoulderWeight > 0.f)
        {
            // The anatomical import preserves the palm and native segment
            // lengths by translating the clavicle. In this high dagger pose
            // that leaves the open sleeve ends in front of the eye. Attach the
            // shoulders to the player's body and span only the upper arm to
            // the existing elbow. Forearms, palms, grips and blades retain
            // their evaluated world transforms, including the contact fit.
            for (const auto& [clavicleName, upperName, foreName] : sideBones)
            {
                auto* clavicle = clavicleNode(clavicleName);
                auto* upper = clavicleNode(upperName);
                auto* fore = clavicleNode(foreName);
                const auto bodyClavicle = mBodyAwarenessAnimation->getBoneWorldMatrix(clavicleName);
                const auto bodyUpper = mBodyAwarenessAnimation->getBoneWorldMatrix(upperName);
                const auto clavicleWorld = nodeWorld(clavicle), upperWorld = nodeWorld(upper), foreWorld = nodeWorld(fore);
                if (!clavicle || !upper || !fore || !bodyClavicle || !bodyUpper || !clavicleWorld || !upperWorld || !foreWorld)
                    continue;
                const osg::Vec3f shoulder = upperWorld->getTrans();
                const osg::Vec3f attached = shoulder * (1.f - shoulderWeight) + bodyUpper->getTrans() * shoulderWeight;
                osg::Vec3f along = foreWorld->getTrans() - shoulder;
                osg::Vec3f target = foreWorld->getTrans() - attached;
                const float length = along.normalize(), span = target.normalize();
                if (!(length >= .001f) || !(span >= .001f))
                    continue;
                osg::Matrixf stretch;
                for (int row = 0; row < 3; ++row)
                    for (int col = 0; col < 3; ++col)
                        stretch(row, col) += (span / length - 1.f) * along[row] * along[col];
                osg::Quat turn;
                turn.makeRotate(along, target);
                const osg::Matrixf attachedUpper = *upperWorld * osg::Matrixf::translate(-shoulder) * stretch
                    * osg::Matrixf::rotate(turn) * osg::Matrixf::translate(attached);
                osg::Matrixf attachedClavicle = *clavicleWorld;
                attachedClavicle.setTrans(
                    clavicleWorld->getTrans() * (1.f - shoulderWeight) + bodyClavicle->getTrans() * shoulderWeight);
                osg::Matrixd invClavicleLocalD;
                if (!invClavicleLocalD.invert(osg::Matrixd(clavicle->getMatrix())))
                    continue;
                const osg::Matrixd parentD = invClavicleLocalD * osg::Matrixd(*clavicleWorld);
                const osg::Matrixd attachedClavicleD(attachedClavicle);
                const osg::Matrixd attachedUpperD(attachedUpper);
                osg::Matrixd invParentD, invAttachedClavicleD, invAttachedUpperD;
                if (!invParentD.invert(parentD) || !invAttachedClavicleD.invert(attachedClavicleD)
                    || !invAttachedUpperD.invert(attachedUpperD))
                    continue;
                for (auto* bone : { clavicle, upper, fore })
                    if (std::ranges::none_of(
                            mClinchSourcePose, [bone](const auto& entry) { return entry.first.get() == bone; }))
                        mClinchSourcePose.emplace_back(bone, bone->getMatrix());
                clavicle->setMatrix(osg::Matrixf(attachedClavicleD * invParentD));
                upper->setMatrix(osg::Matrixf(attachedUpperD * invAttachedClavicleD));
                fore->setMatrix(osg::Matrixf(osg::Matrixd(*foreWorld) * invAttachedUpperD));
            }
        }
        else if (hasPairedViewmodel() && (stats.mBrutalClinchActive || stats.mBrutalClinchBlendOut > 0.f))
        {
            // During a losing/late clinch, Dark Messiah's camera head leans backward
            // behind the static first-person shoulders, exposing both pauldrons in
            // front of the lens. Keep the shoulders behind the eye while preserving
            // the evaluated elbow, forearm, palm and crossed-blade world transforms.
            if (auto* camera = world->getCamera())
            {
                const osg::Vec3f eye(camera->getViewPosition());
                const float yaw = mPtr.getRefData().getPosition().rot[2];
                const osg::Vec3f fwd(std::sin(yaw), std::cos(yaw), 0.f);
                const float retreatWeight = stats.mBrutalClinchActive
                    ? (contest ? smooth(audit.sourceElapsed / blendTime) : 1.f)
                    : smooth(stats.mBrutalClinchBlendOut / blendTime);
                constexpr float minShoulderBehindEye = 8.5f;
                for (const auto& [clavicleName, upperName, foreName] : sideBones)
                {
                    auto* clavicle = clavicleNode(clavicleName);
                    auto* upper = clavicleNode(upperName);
                    auto* fore = clavicleNode(foreName);
                    const auto clavicleWorld = nodeWorld(clavicle);
                    const auto upperWorld = nodeWorld(upper);
                    const auto foreWorld = nodeWorld(fore);
                    if (!clavicle || !upper || !fore || !clavicleWorld || !upperWorld || !foreWorld)
                        continue;
                    const osg::Vec3f shoulder = upperWorld->getTrans();
                    const float forwardOfEye = (shoulder - eye) * fwd;
                    const float pullBack = (forwardOfEye + minShoulderBehindEye) * retreatWeight;
                    if (!(pullBack > 0.05f))
                        continue;
                    const osg::Vec3f shift = -fwd * pullBack;
                    const osg::Vec3f attached = shoulder + shift;
                    osg::Vec3f along = foreWorld->getTrans() - shoulder;
                    osg::Vec3f target = foreWorld->getTrans() - attached;
                    const float length = along.normalize(), span = target.normalize();
                    if (!(length >= .001f) || !(span >= .001f))
                        continue;
                    osg::Matrixf stretch;
                    for (int row = 0; row < 3; ++row)
                        for (int col = 0; col < 3; ++col)
                            stretch(row, col) += (span / length - 1.f) * along[row] * along[col];
                    osg::Quat turn;
                    turn.makeRotate(along, target);
                    const osg::Matrixf attachedUpper = *upperWorld * osg::Matrixf::translate(-shoulder) * stretch
                        * osg::Matrixf::rotate(turn) * osg::Matrixf::translate(attached);
                    osg::Matrixf attachedClavicle = *clavicleWorld;
                    attachedClavicle.setTrans(clavicleWorld->getTrans() + shift);
                    osg::Matrixd invClavicleLocalD;
                    if (!invClavicleLocalD.invert(osg::Matrixd(clavicle->getMatrix())))
                        continue;
                    const osg::Matrixd parentD = invClavicleLocalD * osg::Matrixd(*clavicleWorld);
                    const osg::Matrixd attachedClavicleD(attachedClavicle);
                    const osg::Matrixd attachedUpperD(attachedUpper);
                    osg::Matrixd invParentD, invAttachedClavicleD, invAttachedUpperD;
                    if (!invParentD.invert(parentD) || !invAttachedClavicleD.invert(attachedClavicleD)
                        || !invAttachedUpperD.invert(attachedUpperD))
                        continue;
                    for (auto* bone : { clavicle, upper, fore })
                        if (std::ranges::none_of(
                                mClinchSourcePose, [bone](const auto& entry) { return entry.first.get() == bone; }))
                            mClinchSourcePose.emplace_back(bone, bone->getMatrix());
                    clavicle->setMatrix(osg::Matrixf(attachedClavicleD * invParentD));
                    upper->setMatrix(osg::Matrixf(attachedUpperD * invAttachedClavicleD));
                    fore->setMatrix(osg::Matrixf(osg::Matrixd(*foreWorld) * invAttachedUpperD));
                }
            }
        }
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
        // Refresh skin bounds with the fitted transforms but do not invoke any
        // keyframe/controller callbacks again. Actual skinning follows in CULL.
        NpcGuardIk::refreshBoundsAfterPose(mObjectRoot.get(), visitor);

        const auto cameraAfter = getBoneWorldMatrix("Camera");
        audit.cameraError
            = cameraBefore && cameraAfter ? (cameraAfter->getTrans() - cameraBefore->getTrans()).length() : 0.f;
        if (audit.active)
        {
            // Measure the final rendered matrices, not the requested offset.
            // This catches wrong ancestry, axis conventions and stale transforms.
            const auto actual = nodeWorld(getWeaponNode());
            const auto other = nodeWorld(opponent->getWeaponNode());
            if (actual && other)
            {
                audit.playerHilt = actual->getTrans();
                audit.opponentHilt = other->getTrans();
                audit.playerAxis = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), *actual);
                audit.opponentAxis = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), *other);
                const auto final = closestInterior(audit.playerHilt, audit.playerAxis, audit.playerRange,
                    audit.opponentHilt, audit.opponentAxis, audit.opponentRange);
                audit.playerParameter = final.a;
                audit.opponentParameter = final.b;
                audit.playerContact = audit.playerHilt + audit.playerAxis * final.a;
                audit.opponentContact = audit.opponentHilt + audit.opponentAxis * final.b;
                audit.finalGap = std::sqrt(final.distance2);
                audit.fitted = audit.finalGap < .15f && audit.cameraError < .001f;
            }
        }
    }
}
