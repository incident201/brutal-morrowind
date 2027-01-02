#include <components/settings/values.hpp>
#include "npcanimation.hpp"
#include "weaponsweep.hpp"
#include "weaponsweepdebug.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <set>
#include <unordered_set>

#include <osg/Geometry>
#include <osg/FrameStamp>
#include <components/debug/debuglog.hpp>
#include <components/esm/defs.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/skeleton.hpp>

#include "camera.hpp"
#include "griparms.hpp"
#include "renderingmanager.hpp"
#include "vismask.hpp"
#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/class.hpp"

namespace MWRender
{
    namespace
    {
        using Pose = WeaponPoseDecomposed;

        constexpr float sGuideTravel = 21.f;

        // A thrust can recoil through the open guide, just as on the drive.
        // Keep its wrist near the authored station and cap the slide at the
        // intersection of the shaft with the arm's reach sphere.
        osg::Vec3f guideSlide(const osg::Vec3f& wrist, const osg::Vec3f& shoulder, float reach,
            const osg::Matrixf& correction, osg::Vec3f shaft)
        {
            shaft.normalize();
            const osg::Vec3f target = wrist * correction;
            const osg::Vec3f offset = target - shoulder;
            const float along = offset * shaft;
            const float room = std::sqrt(std::max(0.f, reach * reach - offset.length2() + along * along)) - along;
            return shaft * std::clamp((wrist - target) * shaft, 0.f, std::clamp(room, 0.f, sGuideTravel));
        }

        bool isSpearRecoil(std::string_view key)
        {
            return key == "bouncejab" || key == "bouncehigh";
        }

        // The support arm straightens through the eye as the second staff cut
        // comes down. Lean the shoulder towards the wrist just enough to bend
        // the elbow outwards, keeping the authored hand and staff in place.
        bool fitStaffRushElbow(const NpcAnimation& actor, const Animation::NodeMap& nodes, const Camera& camera,
            std::vector<std::pair<osg::observer_ptr<osg::MatrixTransform>, osg::Matrixf>>& sourcePose)
        {
            const float swing = actor.getTextKeyTime("brutal_rush: swing2");
            const float t = actor.getCurrentTime("brutal_rush") - swing;
            if (swing < 0.f || t <= -.18f || t >= .09f)
                return false;
            const float u = std::min({ (t + .18f) / .10f, (.09f - t) / .09f, 1.f });
            const float weight = u * u * (3.f - 2.f * u);
            const auto upper = actor.getBoneWorldMatrix("Bip01 L UpperArm");
            const auto hand = actor.getBoneWorldMatrix("Bip01 L Hand");
            const auto clavicle = nodes.find("Bip01 L Clavicle");
            if (!upper || !hand || clavicle == nodes.end())
                return false;
            osg::Vec3f lean = hand->getTrans() - upper->getTrans();
            if (lean.normalize() < .001f)
                return false;
            lean *= 3.f * weight * weight;
            const auto& view = camera.getViewMatrix();
            GripArmLimits limits;
            limits.origin = hand->getTrans();
            limits.elbows[0] = { osg::Vec3f(-view(0, 0), -view(1, 0), -view(2, 0)), float(osg::PI) * weight };
            std::array<GripArm, 2> arms;
            float clamp = 0.f;
            // Solve relative to the advanced shoulder before moving the chain.
            if (!solveGripArms(nodes, osg::Matrixf::translate(-lean),
                    [](osg::MatrixTransform* bone) { return bone->getMatrix(); }, arms, clamp, limits, nullptr, 1,
                    nullptr, true))
                return false;
            const auto& arm = arms[0];
            if (!arm.bones[0]->getNumParents() || arm.bones[0]->getParent(0) != clavicle->second.get())
                return false;
            osg::Matrixf base = clavicle->second->getMatrix();
            sourcePose.emplace_back(clavicle->second.get(), base);
            base.setTrans(base.getTrans() + osg::Matrixf::transform3x3(lean, osg::Matrixf::inverse(arm.parent) * base));
            clavicle->second->setMatrix(base);
            for (unsigned i = 0; i < arm.bones.size(); ++i)
            {
                sourcePose.emplace_back(arm.bones[i], arm.source[i]);
                arm.bones[i]->setMatrix(arm.result[i]);
            }
            return true;
        }

        osg::Matrixf between(const Pose& a, const Pose& b, float t)
        {
            return interpolateWeaponPose(a, b, t);
        }

        struct ActiveSweepRegistry
        {
            std::mutex mutex;
            std::unordered_set<WeaponActorAnimation*> animations;
        };

        ActiveSweepRegistry& activeSweepRegistry()
        {
            static ActiveSweepRegistry registry;
            return registry;
        }
    }

    WeaponActorAnimation::~WeaponActorAnimation()
    {
        setActiveSweepRegistered(false);
    }

    void WeaponActorAnimation::removeFromScene()
    {
        disarmWeaponSweep();
        clearNpcGuardPose();
        clearNpcTwoHandGuardPose();
        ActorAnimation::removeFromScene();
    }

    void WeaponActorAnimation::setActiveSweepRegistered(bool registered)
    {
        auto& reg = activeSweepRegistry();
        std::lock_guard<std::mutex> lock(reg.mutex);
        if (mActiveSweepRegistered == registered)
            return;
        mActiveSweepRegistered = registered;
        if (registered)
            reg.animations.insert(this);
        else
            reg.animations.erase(this);
    }

    std::vector<WeaponActorAnimation*> WeaponActorAnimation::snapshotActiveSweepAnimations()
    {
        auto& reg = activeSweepRegistry();
        std::lock_guard<std::mutex> lock(reg.mutex);
        return std::vector<WeaponActorAnimation*>(reg.animations.begin(), reg.animations.end());
    }

    bool WeaponActorAnimation::isActiveSweepAnimation(const WeaponActorAnimation* anim)
    {
        if (anim == nullptr)
            return false;
        auto& reg = activeSweepRegistry();
        std::lock_guard<std::mutex> lock(reg.mutex);
        return reg.animations.contains(const_cast<WeaponActorAnimation*>(anim));
    }

    const WeaponMeshGeometry& WeaponActorAnimation::getCachedParryWeaponMesh(osg::Node* weaponNode) const
    {
        if (!weaponNode)
        {
            mCachedParryWeaponNode = nullptr;
            mCachedParryWeaponMesh = {};
            return mCachedParryWeaponMesh;
        }
        if (mCachedParryWeaponNode.get() != weaponNode)
        {
            mCachedParryWeaponMesh = extractWeaponMesh(weaponNode, false);
            mCachedParryWeaponNode = weaponNode;
        }
        return mCachedParryWeaponMesh;
    }

    float WeaponActorAnimation::getNpcMeleeWeaponTip(float* baseOut) const
    {
        if (!getWeaponsShown())
            return 0.f;
        if (osg::Node* node = getPartNode(ESM::PRT_Weapon))
        {
            const auto& mesh = getCachedParryWeaponMesh(node);
            if (mesh.tip > 0.f)
            {
                if (baseOut)
                    *baseOut = mesh.base;
                return mesh.tip;
            }
        }
        return getNpcWeaponTip();
    }

    bool WeaponActorAnimation::supportsNpcUnarmedSweep() const
    {
        return getSweepMountNode(0u, ESM::RefId()) != nullptr || getSweepMountNode(1u, ESM::RefId()) != nullptr;
    }

    void WeaponActorAnimation::configureWeaponSweep(const WeaponSweepRequest& request)
    {
        if (mSweepRequest.swingId != request.swingId)
        {
            for (auto& weapon : mSweepWeapons)
                weapon.recoilAge = -1.f;
        }
        mSweepRequest = request;
        setActiveSweepRegistered(hasActiveWeaponSweep());
    }

    void WeaponActorAnimation::disarmWeaponSweep()
    {
        mSweepRequest.meleeActive = false;
        mSweepRequest.wallActive = false;
        clearLiveWeaponThreat(true);
        setActiveSweepRegistered(false);
    }

    bool WeaponActorAnimation::canSampleWeaponSweep(unsigned mount, const ESM::RefId& weaponType) const
    {
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalMeleeGeometry)
            return false;
        if (!mPtr.getRefData().getBaseNode() || !mPtr.getClass().isActor())
            return false;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.inPairedAnimation())
            return false;
        if (weaponType.empty())
            return getSweepMountNode(0u, weaponType) != nullptr || getSweepMountNode(1u, weaponType) != nullptr;
        return getSweepMountNode(mount, weaponType) != nullptr;
    }

    osg::Node* WeaponActorAnimation::getSweepMountNode(unsigned mount, const ESM::RefId& weaponType) const
    {
        if (weaponType.empty())
        {
            const char* boneName = mount == 1u ? "Bip01 L Hand" : "Bip01 R Hand";
            const auto it = getNodeMap().find(boneName);
            return it != getNodeMap().end() ? it->second.get() : nullptr;
        }
        if (mount == 0u)
            return getWeaponsShown() ? getPartNode(ESM::PRT_Weapon) : nullptr;
        return getCarriedLeftShown() ? getPartNode(ESM::PRT_Shield) : nullptr;
    }

    bool WeaponActorAnimation::sampleActorWeaponSweep(float duration, const osg::FrameStamp& /*frameStamp*/)
    {
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalMeleeGeometry)
        {
            clearLiveWeaponThreat(false);
            for (auto& w : mSweepWeapons)
                w.history = false;
            return false;
        }
        auto world = MWBase::Environment::get().getWorld();
        if (!world)
        {
            clearLiveWeaponThreat(false);
            return false;
        }
        auto* debug = world->getRenderingManager() ? world->getRenderingManager()->getWeaponSweepDebug() : nullptr;
        const bool debugOn = debug && debug->isEnabled();

        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.inPairedAnimation() || stats.getHitRecovery() || stats.isParalyzed()
            || stats.getKnockedDown() || stats.mBrutalParried)
        {
            clearLiveWeaponThreat(true);
            for (auto& w : mSweepWeapons)
                w.history = false;
            return false;
        }

        const auto* root = mPtr.getRefData().getBaseNode();
        if (!root)
        {
            clearLiveWeaponThreat(false);
            return false;
        }

        // Only track history and sweep while actively swinging (or drawing debug wireframes).
        if (!mSweepRequest.meleeActive && !debugOn)
        {
            clearLiveWeaponThreat(false);
            for (auto& w : mSweepWeapons)
                w.history = false;
            return false;
        }

        const ESM::RefId& weaponType = mSweepRequest.weaponType;
        const bool dualUnarmed = weaponType.empty() && mSweepRequest.meleeActive;
        const unsigned firstMount = dualUnarmed ? 0u : (mSweepRequest.mount == 1u ? 1u : 0u);
        const unsigned lastMount = dualUnarmed ? 1u : firstMount;
        const float clipTime = mSweepRequest.group.empty() ? -1.f : getCurrentTime(mSweepRequest.group);
        const osg::Vec3f actorPos = mPtr.getRefData().getPosition().asVec3();
        const auto [eye, forward] = MWMechanics::getMeleeAim(mPtr);

        osg::Vec3f right = forward ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
            right.set(1.f, 0.f, 0.f);
        const osg::Vec3f up = right ^ forward;

        bool anyHit = false;
        bool threatUpdated = false;
        float bestThreatSpd = -1.f;
        const float safeDt = std::max(duration, 1e-4f);
        for (unsigned mount = firstMount; mount <= lastMount; ++mount)
        {
            osg::Node* node = getSweepMountNode(mount, weaponType);
            if (!node)
            {
                mSweepWeapons[mount].history = false;
                continue;
            }

            ensureWeaponSweepMesh(mSweepWeapons[mount], node, weaponType, false);

            const WeaponColliderAdjust npcAdjust = mSweepRequest.meleeActive
                ? computeWeaponColliderAdjust(false, false, weaponType, mSweepWeapons[mount].mesh, forward)
                : WeaponColliderAdjust{};

            std::vector<WeaponSweepSegment> segments;
            std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rays;
            std::vector<unsigned> buckets;
            std::vector<osg::Matrixf> stepMatrices;
            osg::Matrixf currentRaw, currentMatrix, previousMatrix, cameraWorld;
            float fovRatio = 1.f, nearClip = 1.f;
            unsigned subSteps = 0;

            const bool hadHistory = sampleAndBuildWeaponSegments(mSweepWeapons[mount], node, root, actorPos,
                root->getScale(), root->getPosition(), root->getAttitude(), nullptr, false, 0.f, false, weaponType,
                duration, clipTime, segments, rays, buckets, debugOn ? &stepMatrices : nullptr, currentRaw,
                currentMatrix, previousMatrix, cameraWorld, fovRatio, nearClip, subSteps, npcAdjust,
                /*emitSegments=*/mSweepRequest.meleeActive);

            if (!mSweepWeapons[mount].mesh.empty())
            {
                const osg::Vec3f curBase = osg::Vec3f(0.f, mSweepWeapons[mount].mesh.base, 0.f) * currentMatrix;
                const osg::Vec3f curTip = osg::Vec3f(0.f, mSweepWeapons[mount].mesh.tip, 0.f) * currentMatrix;
                const osg::Vec3f curMid = curBase * 0.35f + curTip * 0.65f;
                const osg::Vec3f prevBase = osg::Vec3f(0.f, mSweepWeapons[mount].mesh.base, 0.f) * previousMatrix;
                const osg::Vec3f prevTip = osg::Vec3f(0.f, mSweepWeapons[mount].mesh.tip, 0.f) * previousMatrix;
                const osg::Vec3f prevMid = prevBase * 0.35f + prevTip * 0.65f;
                osg::Vec3f vel = curMid - prevMid;
                const float spd = hadHistory ? (vel.normalize() / safeDt) : 0.f;
                if (!threatUpdated || spd > bestThreatSpd)
                {
                    bestThreatSpd = spd;
                    threatUpdated = true;
                    mLiveThreat.valid = true;
                    mLiveThreat.swinging = mSweepRequest.meleeActive;
                    mLiveThreat.base = curBase;
                    mLiveThreat.tip = curTip;
                    mLiveThreat.mid = curMid;
                    mLiveThreat.hasMotion = hadHistory && spd > 15.f;
                    mLiveThreat.velocityDir = mLiveThreat.hasMotion ? vel : osg::Vec3f();
                    mLiveThreat.speed = spd;
                }
            }

            if (debugOn && !mSweepWeapons[mount].mesh.empty())
                debug->recordLiveWeapon(mSweepWeapons[mount].mesh.vertices, mSweepWeapons[mount].mesh.edges,
                    currentMatrix, weaponType, mSweepWeapons[mount].mesh.base, mSweepWeapons[mount].mesh.tip,
                    mSweepRequest.meleeActive, false, mSweepRequest.meleeActive ? &npcAdjust : nullptr, &currentMatrix);

            if (!mSweepRequest.meleeActive || segments.empty())
                continue;

            WeaponSweepConfig cfg;
            cfg.attacker = mPtr;
            cfg.mount = mount;
            cfg.isPlayer = false;
            cfg.firstPerson = false;
            cfg.checkWallBounce = false;
            cfg.checkWallOcclusion = true;
            cfg.checkActors = true;
            cfg.checkRagdolls = false;
            cfg.checkProps = false;
            cfg.allowFollowThrough = mSweepRequest.allowFollowThrough;
            cfg.isHalberd = mSweepRequest.isHalberd;
            cfg.weaponType = weaponType;
            cfg.eye = eye;
            cfg.camForward = forward;
            cfg.aimRight = right;
            cfg.aimUp = up;
            cfg.nearClip = 1.f;
            cfg.alreadyHitActors = &mSweepRequest.alreadyHitActors;
            cfg.allowedTargets = mSweepRequest.restrictTargets ? &mSweepRequest.allowedTargets : nullptr;
            cfg.debug = debugOn ? debug : nullptr;

            WeaponSweepResult result = evaluateWeaponSweep(cfg, segments, rays, buckets, mSweepWeapons[mount].mesh,
                currentMatrix, previousMatrix, debugOn ? &stepMatrices : nullptr);
            result.subSteps = subSteps;

            if (mTextKeyListener)
                mTextKeyListener->onWeaponSweepSampled(mSweepRequest.swingId, result, false);
            if (!result.actorContacts.empty())
            {
                anyHit = true;
                if (!mSweepRequest.allowFollowThrough)
                    break;
            }
            if (!mSweepRequest.meleeActive)
                break;
        }
        if (!threatUpdated)
            clearLiveWeaponThreat(false);
        return anyHit;
    }

    void NpcAnimation::configureWeaponSweep(const WeaponSweepRequest& request)
    {
        WeaponActorAnimation::configureWeaponSweep(request);
        configureSwordWallSweep(request.swingId, request.group, request.wallActive ? request.wallBounceKey : "");
    }

    void NpcAnimation::disarmWeaponSweep()
    {
        WeaponActorAnimation::disarmWeaponSweep();
        mSwordWallContact.armed = false;
    }

    void NpcAnimation::configureSwordWallSweep(std::uint64_t swing, std::string_view group, std::string_view key)
    {
        auto& contact = mSwordWallContact;
        if (contact.swing != swing)
        {
            contact.swing = swing;
            contact.pending = false;
            contact.samples = 0;
            contact.material = "unknown";
            mSwordWallStruck = false;
            mWallStruckMount = 0;
            for (auto& weapon : mSweepWeapons)
                weapon.recoilAge = -1.f;
        }
        contact.armed = !key.empty() && !mSwordWallStruck;
        mSwordWallGroup = group;
        mSwordWallKey = key;
        if (key.empty())
        {
            contact.pending = false;
            contact.material = "unknown";
        }
    }

    bool NpcAnimation::consumeSwordWallContact(std::uint64_t swing, std::string& key)
    {
        auto& contact = mSwordWallContact;
        if (!contact.pending)
            return false;
        contact.pending = false;
        if (contact.swing != swing || (mWallStruckMount == 0 ? getWeaponNode()
                : mShowCarriedLeft && mObjectParts[ESM::PRT_Shield] ? mObjectParts[ESM::PRT_Shield]->getNode().get() : nullptr)
                != mSweepWeapons[mWallStruckMount].node.get())
            return false;
        key = contact.key;
        return true;
    }

    void NpcAnimation::cancelSwordWallContact(std::uint64_t swing)
    {
        auto& contact = mSwordWallContact;
        if (contact.swing != swing)
            return;
        contact.pending = false;
        contact.material = "unknown";
        mSwordWallStruck = false;
        mSwordWallCorrectionValid = false;
        mSwordWallTailAge = -1.f;
        if (mWallStruckMount < mSweepWeapons.size())
        {
            mSweepWeapons[mWallStruckMount].recoilAge = -1.f;
            mSweepWeapons[mWallStruckMount].recoilFoldValid = false;
        }
    }

    void NpcAnimation::updateWeaponPose(const osg::FrameStamp& frameStamp)
    {
        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
        thread_local osg::ref_ptr<osg::FrameStamp> reusableFrameStamp;
        if (!reusableFrameStamp || reusableFrameStamp->referenceCount() > 1)
            reusableFrameStamp = new osg::FrameStamp(frameStamp);
        else
            *reusableFrameStamp = frameStamp;
        osg::NodeVisitor bounds(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
        bounds.setVisitorType(osg::NodeVisitor::UPDATE_VISITOR);
        bounds.setTraversalNumber(frameStamp.getFrameNumber());
        bounds.setFrameStamp(reusableFrameStamp.get());
        bounds.setNodeMaskOverride(~0u);
        mObjectRoot->accept(bounds);
    }

    bool NpcAnimation::applySwordWallCorrection(
        const osg::Matrixf& correction, const osg::FrameStamp& frameStamp, osg::Matrixf* applied)
    {
        struct CorrectedBone
        {
            osg::MatrixTransform* node;
            osg::Matrixf sourceWorld, published;
        };
        std::vector<CorrectedBone> checked;
        osg::Matrixf sourceGrip;
        const bool paired = hasPairedViewmodel();
        const bool polearm = hasPolearmViewmodel();
        const bool highJab = mViewmodelSet == BrutalViewmodel_Spear && mSwordWallContact.key == "bouncehigh";
        const bool twoHanded = paired || (polearm && !highJab);
        const bool leftOnly = !twoHanded && mWallStruckMount == 1u;
        unsigned armCount = twoHanded ? 2u : 1u;
        const bool auditArms = std::getenv("BRUTAL_SWORD_WALL_DIAGNOSTICS") != nullptr;
        // Keep the authored pose for restoring, also when the clinch fit moved this bone first.
        const auto authored = [&](osg::MatrixTransform* bone) {
            const auto clinch = std::find_if(mClinchSourcePose.begin(), mClinchSourcePose.end(),
                [bone](const auto& entry) { return entry.first.get() == bone; });
            return clinch == mClinchSourcePose.end() ? osg::Matrixf(bone->getMatrix()) : clinch->second;
        };
        const auto remember = [&](osg::MatrixTransform* bone) {
            if (std::none_of(mSwordWallSourcePose.begin(), mSwordWallSourcePose.end(),
                    [bone](const auto& entry) { return entry.first.get() == bone; }))
                mSwordWallSourcePose.emplace_back(bone, authored(bone));
        };
        if (applied)
            *applied = correction;
        // Always solve anchored two-bone arm IK rather than detaching clavicles from the spine.
        // One-handed weapons and dual daggers only solve the arm holding the struck blade; the
        // opposite arm keeps its authored bounce animation untouched.
        const char* primaryHandName = leftOnly ? "Bip01 L Hand" : "Bip01 R Hand";
        const auto primaryHandIt = getNodeMap().find(primaryHandName);
        if (primaryHandIt == getNodeMap().end() || primaryHandIt->second->getParentalNodePaths().empty())
            return false;
        const bool composeWithTail = std::any_of(mSwordWallSourcePose.begin(), mSwordWallSourcePose.end(),
            [bone = primaryHandIt->second.get()](const auto& entry) { return entry.first.get() == bone; });
        const osg::Matrixf total = composeWithTail ? mSwordWallAppliedTail * correction : correction;
        const auto sourceLocal = [&](osg::MatrixTransform* bone) {
            const auto found = std::find_if(mSwordWallSourcePose.begin(), mSwordWallSourcePose.end(),
                [bone](const auto& entry) { return entry.first.get() == bone; });
            return found == mSwordWallSourcePose.end() ? osg::Matrixf(bone->getMatrix()) : found->second;
        };
        osg::Vec3f pivot = osg::computeLocalToWorld(primaryHandIt->second->getParentalNodePaths().front()).getTrans();
        if (twoHanded)
        {
            const auto leftHandIt = getNodeMap().find("Bip01 L Hand");
            if (leftHandIt != getNodeMap().end() && !leftHandIt->second->getParentalNodePaths().empty())
                pivot = (pivot
                            + osg::computeLocalToWorld(leftHandIt->second->getParentalNodePaths().front()).getTrans())
                    * .5f;
        }
        std::array<GripArm, 2> arms;
        osg::Matrixf fitted;
        GripArmLimits limits;
        const bool jab = mViewmodelSet == BrutalViewmodel_Spear && isSpearRecoil(mSwordWallContact.key);
        if (jab)
        {
            // The rear wrist can pass directly beside the shoulder on a
            // deep withdrawal. Match the rear elbow pole in spear_dm.py
            // as the wrist returns directly to the low grip.
            const float yaw = mPtr.getRefData().getPosition().rot[2];
            const osg::Vec3f right(std::cos(yaw), -std::sin(yaw), 0.f);
            const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.f);
            const float weight = std::min((pivot * total - pivot).length() / 4.f, 1.f);
            limits.elbows[0] = { right - forward * .35f - osg::Z_AXIS * .28f, float(osg::PI) * weight };
        }
        if (!solveSharedGripArms(getNodeMap(), total, pivot, sourceLocal, arms, fitted, limits, armCount, leftOnly))
            return false;
        if (applied)
            *applied = fitted;
        float catchWeight = 1.f;
        if (highJab && !mSwordWallContact.pending)
        {
            // The left palm is free until the shaft drops back to the hip.
            // Ease it onto the corrected grip during the authored catch,
            // including the correction tail that carries over into idle.
            const float time = getCurrentTime(mSwordWallGroup);
            const float start = getTextKeyTime(mSwordWallGroup + ": bouncehigh catch");
            const float stop = getTextKeyTime(mSwordWallGroup + ": bouncehigh stop");
            if (start >= 0.f && stop > start && (time > start || mSwordWallTailAge >= 0.f))
            {
                const float t = time > start ? std::min((time - start) / (stop - start), 1.f) : 1.f;
                catchWeight = t * t * (3.f - 2.f * t);
                std::array<GripArm, 2> left;
                float clamp = 0.f;
                if (solveGripArms(getNodeMap(), {}, sourceLocal, left, clamp, {}, nullptr, 1, nullptr, true))
                {
                    arms[1] = left[0];
                    armCount = 2;
                }
            }
        }
        if (armCount == 2 && (auditArms || jab))
        {
            const auto* weaponNode = getWeaponNode();
            const auto weaponPaths = weaponNode ? weaponNode->getParentalNodePaths() : osg::NodePathList{};
            const auto handPaths = arms[0].bones[2] ? arms[0].bones[2]->getParentalNodePaths() : osg::NodePathList{};
            if (!weaponPaths.empty() && !handPaths.empty())
            {
                const osg::Matrixd itemD = osg::computeLocalToWorld(weaponPaths.front());
                const osg::Matrixd currentHandD = osg::computeLocalToWorld(handPaths.front());
                osg::Matrixd invCurrentHandD;
                if (invCurrentHandD.invert(currentHandD))
                {
                    const osg::Matrixd sourceItemD = itemD * invCurrentHandD * osg::Matrixd(arms[0].world[2]);
                    const osg::Matrixf sourceItem(sourceItemD);
                    osg::Matrixd invSourceItemD;
                    if (invSourceItemD.invert(sourceItemD))
                        sourceGrip = osg::Matrixf(osg::Matrixd(arms[1].world[2]) * invSourceItemD);
                    if (jab)
                    {
                        const auto& arm = arms[1].world;
                        const float reach = (arm[1].getTrans() - arm[0].getTrans()).length()
                            + (arm[2].getTrans() - arm[1].getTrans()).length() - .05f;
                        const auto slide = guideSlide(arm[2].getTrans(), arm[0].getTrans(), reach, fitted,
                            osg::Matrixf::transform3x3(osg::Y_AXIS, sourceItem * fitted));
                        osg::Matrixf guide = fitted * osg::Matrixf::translate(slide);
                        if (highJab)
                        {
                            // A tight fold may carry the shaft behind the left shoulder.
                            // Let the free hand wait until the shaft returns in front.
                            const float yaw = mPtr.getRefData().getPosition().rot[2];
                            const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.f);
                            const float depth = (arm[2].getTrans() * guide - arm[0].getTrans()) * forward;
                            const float room = std::clamp(depth / 16.f, 0.f, 1.f);
                            catchWeight *= room * room * (3.f - 2.f * room);
                        }
                        if (catchWeight < 1.f)
                        {
                            const auto wrist = arm[2].getTrans();
                            osg::Quat turn;
                            turn.slerp(catchWeight, osg::Quat(), guide.getRotate());
                            guide = osg::Matrixf::translate(-wrist) * osg::Matrixf::rotate(turn)
                                * osg::Matrixf::translate(wrist + (wrist * guide - wrist) * catchWeight);
                        }
                        const std::array<osg::Matrixf, 2> goals{ fitted, guide };
                        std::array<GripArm, 2> guided;
                        float clamp = 0.f;
                        if (solveGripArms(getNodeMap(), fitted, sourceLocal, guided, clamp, limits, &goals)
                            && clamp < .005f)
                        {
                            arms[1] = guided[1];
                            osg::Matrixd invFittedItemD;
                            if (invFittedItemD.invert(sourceItemD * osg::Matrixd(fitted)))
                                sourceGrip = osg::Matrixf(
                                    osg::Matrixd(arm[2]) * osg::Matrixd(goals[1]) * invFittedItemD);
                        }
                    }
                }
            }
        }
        if (auditArms)
        {
            for (unsigned side = 0; side < armCount; ++side)
                for (unsigned joint = 0; joint < arms[side].bones.size(); ++joint)
                    checked.push_back({ arms[side].bones[joint], arms[side].world[joint], arms[side].result[joint] });
        }
        // All validation and IK solves finish before any bone is modified.
        for (unsigned side = 0; side < armCount; ++side)
            for (unsigned joint = 0; joint < arms[side].bones.size(); ++joint)
            {
                remember(arms[side].bones[joint]);
                arms[side].bones[joint]->setMatrix(arms[side].result[joint]);
            }
        updateWeaponPose(frameStamp);
        if (!checked.empty())
        {
            double anchorError = 0., lengthError = 0., callbackError = 0.;
            std::array<osg::Matrixf, 6> actual;
            bool allPathsValid = true;
            for (unsigned i = 0; i < checked.size(); ++i)
            {
                const auto nodePaths = checked[i].node ? checked[i].node->getParentalNodePaths() : osg::NodePathList{};
                if (nodePaths.empty())
                {
                    allPathsValid = false;
                    continue;
                }
                actual[i] = osg::computeLocalToWorld(nodePaths.front());
                if (i % 3 == 0)
                    anchorError = std::max(anchorError,
                        (actual[i].getTrans() - checked[i].sourceWorld.getTrans()).length());
                else if (allPathsValid)
                    lengthError = std::max(lengthError, std::abs(
                        (actual[i].getTrans() - actual[i - 1].getTrans()).length()
                        - (checked[i].sourceWorld.getTrans() - checked[i - 1].sourceWorld.getTrans()).length()));
                const auto& local = checked[i].node->getMatrix();
                for (unsigned element = 0; element < 16; ++element)
                    callbackError = std::max(callbackError,
                        std::abs(local.ptr()[element] - checked[i].published.ptr()[element]));
            }
            float gripError = 0.f;
            if (allPathsValid && armCount == 2 && checked.size() == 6)
            {
                if (const auto* item = getWeaponNode())
                {
                    const auto itemPaths = item->getParentalNodePaths();
                    if (!itemPaths.empty())
                    {
                        const osg::Matrixd itemWorldD = osg::computeLocalToWorld(itemPaths.front());
                        osg::Matrixd invItemWorldD;
                        if (invItemWorldD.invert(itemWorldD))
                        {
                            const osg::Matrixf actualGrip(osg::Matrixd(actual[5]) * invItemWorldD);
                            gripError = (actualGrip.getTrans() - sourceGrip.getTrans()).length();
                        }
                    }
                }
            }
            Log(Debug::Info) << (paired ? "Paired recoil audit: anchorError="
                                        : polearm ? "Polearm recoil audit: anchorError="
                                                  : "Single-arm recoil audit: anchorError=")
                             << anchorError << " lengthError=" << lengthError << " gripError=" << gripError
                             << " callbackError=" << callbackError;
        }
        return true;
    }

    void NpcAnimation::applyCloseSpearGrip(float duration, const osg::FrameStamp& frameStamp)
    {
        const auto state = mStates.find("weapononehand");
        const auto smooth = [](float t) {
            t = std::clamp(t, 0.f, 1.f);
            return t * t * (3.f - 2.f * t);
        };
        auto world = MWBase::Environment::get().getWorld();
        auto* camera = world->getCamera();
        const auto& mesh = mSweepWeapons[0].mesh;
        if (!camera || mesh.empty() || !mShowWeapons)
        {
            mSpearGrip = {};
            return;
        }
        const bool active = state != mStates.end() && getActiveGroup(BoneGroup_RightArm) == state->first;
        const std::string_view key = active ? std::string_view(state->second.mStartKey) : std::string_view();
        const bool thrust = key.starts_with("thrust ") || key.starts_with("neutral ");
        auto& grip = mSpearGrip;
        const float dt = std::max(duration, 0.f);
        if (thrust && key.ends_with(" start") && !key.ends_with(" follow start"))
        {
            // The focus point supplies clearance only. Hit detection still uses the
            // moving weapon. Take a shorter grip as the open hand catches the toss.
            const auto& focus = world->getFocusRay();
            const float distance = focus.mHit ? (focus.mHitPos - osg::Vec3f(camera->getViewPosition())).length() : 64.f;
            const float lift = key.ends_with(" hold start") ? 1.f : smooth((state->second.getCompletion() - .28f) / .42f);
            const float target = lift * smooth((64.f - distance) / 34.f);
            // Bound the slide when the crosshair crosses a silhouette during a long hold.
            const float change = (target - grip.draw) * (1.f - std::exp(-dt * 22.f));
            grip.draw += std::clamp(change, -6.f * dt, 6.f * dt);
            grip.turn = grip.slide = grip.draw;
        }
        else if (thrust && grip.draw > 0.f)
        {
            // Freeze the distance on release. Let the point return to the
            // authored line as the arm extends, then feed the shaft back
            // through the opening fist before the left hand catches it.
            const std::string prefix = key.starts_with("thrust ") ? "weapononehand: thrust " : "weapononehand: neutral ";
            const float start = getTextKeyTime(prefix + "min hit");
            const float hit = getTextKeyTime(prefix + "hit");
            const float time = state->second.getTime();
            const bool follow = key.ends_with(" follow start");
            float baseSlide = grip.draw;
            if (start >= 0.f && hit > start)
            {
                const float drive = smooth((time - start) / (hit - start));
                grip.turn = grip.draw * (1.f - drive);
                baseSlide = grip.draw * (1.f - .28f * drive);
            }
            else if (follow)
            {
                grip.turn = 0.f;
                baseSlide = grip.draw * .72f;
            }
            grip.slide = follow
                ? baseSlide * (1.f - smooth((state->second.getCompletion() - .25f) / .55f))
                : baseSlide;
        }
        else
        {
            // Interrupted thrusts (including rebounds) blend out from the last
            // applied pose, even when the arm was already fully extended.
            const float decay = std::exp(-dt * 20.f);
            grip.turn *= decay;
            grip.slide *= decay;
            grip.draw = grip.slide;
        }
        if (grip.slide < .001f)
        {
            mSpearGrip = {};
            return;
        }

        const auto& nodes = getNodeMap();
        const auto upper = nodes.find("Bip01 R UpperArm");
        const auto item = nodes.find("Weapon Bone");
        if (upper == nodes.end() || item == nodes.end())
            return;
        auto paths = upper->second->getParentalNodePaths();
        if (paths.empty())
            return;

        // Swing the entire arm about the shoulder. The forearm, wrist and
        // fingers keep their authored local rotations throughout the toss.
        paths.front().pop_back();
        const auto parent = osg::computeLocalToWorld(paths.front());
        const osg::Matrixd toView = parent * camera->getViewMatrix();
        osg::Matrixd invToView;
        if (!invToView.invert(toView))
            return;
        const auto rot = osg::Matrixd::rotate(osg::DegreesToRadians(-9. * grip.turn), osg::X_AXIS,
            osg::DegreesToRadians(14. * grip.turn), osg::Y_AXIS, 0., osg::Z_AXIS);
        auto arm = upper->second->getMatrix();
        auto weapon = item->second->getMatrix();
        mSpearSourcePose.emplace_back(upper->second.get(), arm);
        mSpearSourcePose.emplace_back(item->second.get(), weapon);
        const auto pivot = arm.getTrans();
        arm = arm * toView * rot * invToView;
        arm.setTrans(pivot);
        // The rear hand is seated 28 units behind the mount in spear_dm.py.
        // Leave at least 26 units of shaft in front of it on shorter models.
        const float draw = std::clamp(mesh.tip + 2.f, 0.f, 61.f) * grip.slide;
        weapon.preMult(osg::Matrix::translate(0.f, -draw, 0.f));
        upper->second->setMatrix(arm);
        item->second->setMatrix(weapon);
        updateWeaponPose(frameStamp);
    }

    bool NpcAnimation::sampleSwordWallContact(float duration, const osg::FrameStamp& frameStamp)
    {
        mSwordWallAppliedTail.makeIdentity();
        auto world = MWBase::Environment::get().getWorld();
        auto* debug = world && world->getRenderingManager() ? world->getRenderingManager()->getWeaponSweepDebug() : nullptr;
        const bool debugOn = debug && debug->isEnabled();
        const bool wallAllowed = Settings::game().mBrutalEnabled && Settings::game().mBrutalWallBounce
            && mViewMode == VM_FirstPerson && mShowWeapons && !mBodyAwareness && !useFullBodyFirstPerson();
        const bool meleeAllowed = Settings::game().mBrutalEnabled && Settings::game().mBrutalMeleeGeometry
            && !mBodyAwareness && mPtr == MWMechanics::getPlayer()
            && (mSweepRequest.meleeActive || debugOn);

        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.inPairedAnimation() || isRagdollPose())
        {
            clearLiveWeaponThreat(true);
            mSpearGrip = {};
            mSwordWallCorrectionValid = false;
            mSwordWallTailAge = -1.f;
            for (auto& weapon : mSweepWeapons)
            {
                weapon.history = false;
                weapon.recoilAge = -1.f;
            }
            return false;
        }
        if (world && !mBodyAwareness && !useFullBodyFirstPerson() && mShowWeapons
            && mPtr == MWMechanics::getPlayer() && Settings::game().mBrutalEnabled
            && mViewmodelSet == BrutalViewmodel_Staff && mViewMode == VM_FirstPerson
            && getActiveGroup(BoneGroup_LeftArm) == "brutal_rush" && world->getCamera()
            && fitStaffRushElbow(*this, getNodeMap(), *world->getCamera(), mSpearSourcePose))
            updateWeaponPose(frameStamp);
        const bool spear = mViewmodelSet == BrutalViewmodel_Spear && mViewMode == VM_FirstPerson
            && !mBodyAwareness && !useFullBodyFirstPerson() && mShowWeapons && mPtr == MWMechanics::getPlayer()
            && Settings::game().mBrutalEnabled && Settings::game().mBrutalMeleeGeometry;
        if (!spear)
            mSpearGrip = {};
        if (!wallAllowed && !meleeAllowed && !spear)
        {
            clearLiveWeaponThreat(false);
            mSwordWallCorrectionValid = false;
            mSwordWallTailAge = -1.f;
            for (auto& weapon : mSweepWeapons)
            {
                weapon.history = false;
                weapon.recoilAge = -1.f;
            }
            return false;
        }
        const bool sliding = stats.mBrutalSlidePhase != 0;
        if (sliding)
        {
            // Slides suppress wall recoil, never melee weapon sweep sampling (C1).
            mSwordWallCorrectionValid = false;
            mSwordWallTailAge = -1.f;
            for (auto& weapon : mSweepWeapons)
                weapon.recoilAge = -1.f;
        }
        const bool unarmedMelee = mSweepRequest.meleeActive && mSweepRequest.weaponType.empty();
        osg::Node* rightNode = unarmedMelee
            ? getSweepMountNode(0u, ESM::RefId())
            : (mShowWeapons ? getWeaponNode() : nullptr);
        osg::Node* leftNode = nullptr;
        if (unarmedMelee)
            leftNode = getSweepMountNode(1u, ESM::RefId());
        else if (mShowCarriedLeft && carriesLeftWeapon() && mObjectParts[ESM::PRT_Shield])
            leftNode = mObjectParts[ESM::PRT_Shield]->getNode().get();
        if (spear && !sliding && rightNode && mSweepWeapons[0].node.get() == rightNode)
            applyCloseSpearGrip(duration, frameStamp);
        else
            mSpearGrip = {};
        const std::array<osg::Node*, 2> nodes{ rightNode, leftNode };
        if (mSwordWallStruck && mSweepWeapons[mWallStruckMount].node.get() != nodes[mWallStruckMount])
        {
            mSwordWallStruck = false;
            mWallStruckMount = 0;
            mSwordWallCorrectionValid = false;
            mSwordWallTailAge = -1.f;
        }
        const auto& struck = mSweepWeapons[mWallStruckMount];
        if (!wallAllowed || sliding || struck.node.get() != nodes[mWallStruckMount])
        {
            // A replacement weapon/rig cannot inherit the outgoing model's recovery.
            mSwordWallCorrectionValid = false;
            mSwordWallTailAge = -1.f;
        }
        bool active = false;
        if (mSwordWallCorrectionValid)
        {
            const auto& contact = mSwordWallContact;
            const float time = mSwordWallGroup.empty() ? -1.f : getCurrentTime(mSwordWallGroup);
            const float start = getTextKeyTime(mSwordWallGroup + ": " + contact.key + " start");
            const float stop = getTextKeyTime(mSwordWallGroup + ": " + contact.key + " stop");
            active = struck.materialWitness && struck.recoilAge >= 0.f
                && struck.recoilAge + std::max(duration, 0.f) <= .45f
                && (contact.pending || (time >= start && time <= stop));
        }
        if (mSwordWallCorrectionValid && !active)
        {
            // The clearance fold does not become zero when the extra retreat
            // envelope ends. Carry the actual last correction into the incoming
            // idle/attack pose and release it continuously, also on a new swing.
            mSwordWallTailAge = mSwordWallTailAge < 0.f ? 0.f : mSwordWallTailAge + std::max(duration, 0.f);
            const float t = std::clamp(mSwordWallTailAge / .28f, 0.f, 1.f);
            // Interpolate in a nearby frame. A world-space rotation about an
            // exterior pivot has a huge cancelling translation; interpolating
            // those independently sends the hands thousands of units away.
            const float blend = t * t * (3.f - 2.f * t);
            const osg::Vec3d originD(mSwordWallCorrectionOrigin);
            const osg::Matrixf tail(osg::Matrixd::translate(-originD)
                * osg::Matrixd(between(Pose(mSwordWallLastCorrection), Pose(osg::Matrixf()), blend))
                * osg::Matrixd::translate(originD));
            applySwordWallCorrection(tail, frameStamp, &mSwordWallAppliedTail);
            if (t >= 1.f)
            {
                mSwordWallCorrectionValid = false;
                mSwordWallTailAge = -1.f;
            }
        }
        // Both real dagger mounts participate. A shield is never treated as a blade.
        // The first certified contact owns the swing, the effect and the recoil.
        // Reset live blade geometry before looping mounts so unarmed left-fist punches pick the faster fist
        // and skipped/wall-struck mounts never leave stale geometry behind.
        clearLiveWeaponThreat(false);
        bool hit = false;
        for (unsigned mount = 0; mount < nodes.size(); ++mount)
        {
            if (mSwordWallStruck && mount != mWallStruckMount)
            {
                // Its arm also recoils, although only the struck item owns the
                // response. Never sweep this sibling from a pre-recoil pose.
                mSweepWeapons[mount].history = false;
                continue;
            }
            const bool wasMelee = mSweepRequest.meleeActive;
            hit = sampleWeaponWallContact(mount, nodes[mount], duration, frameStamp) || hit;
            // If mount 0 already completed a non-follow-through melee stroke (e.g. unarmed right fist),
            // don't waste a second full sweep on mount 1 on the same frame (M3).
            if (wasMelee && !mSweepRequest.meleeActive && !mSwordWallContact.armed && !mSwordWallCorrectionValid)
            {
                if (mount == 0)
                    mSweepWeapons[1].history = false;
                break;
            }
        }
        return hit;
    }

    bool NpcAnimation::sampleWeaponWallContact(unsigned mount, osg::Node* node, float duration,
        const osg::FrameStamp& frameStamp)
    {
        auto& weapon = mSweepWeapons[mount];
        auto& contact = mSwordWallContact;
        auto world = MWBase::Environment::get().getWorld();
        auto* camera = world->getCamera();
        auto* debug = world->getRenderingManager() ? world->getRenderingManager()->getWeaponSweepDebug() : nullptr;
        const bool debugOn = debug && debug->isEnabled();
        const bool firstPersonVm = mViewMode == VM_FirstPerson && !useFullBodyFirstPerson();
        if (mPtr != MWMechanics::getPlayer() || mBodyAwareness || !camera)
        {
            weapon.history = false;
            return false;
        }

        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        ESM::RefId equippedWeaponType;
        if (mount == 0 && right != inventory.end() && right->getType() == ESM::Weapon::sRecordId)
            equippedWeaponType = right->get<ESM::Weapon>()->mBase->mData.mType;
        else if (mount == 1)
        {
            const auto leftSlot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (leftSlot != inventory.end() && leftSlot->getType() == ESM::Weapon::sRecordId)
                equippedWeaponType = leftSlot->get<ESM::Weapon>()->mBase->mData.mType;
        }
        const ESM::RefId activeWeaponType = (mSweepRequest.meleeActive
            && (mSweepRequest.mount == mount || mSweepRequest.weaponType.empty()))
            ? mSweepRequest.weaponType
            : equippedWeaponType;

        const bool shortBlade = right != inventory.end() && right->getType() == ESM::Weapon::sRecordId
            && right->get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::ShortBladeOneHand;
        // Broad axe heads need hull clearance and a bounded change of pose,
        // including the halberd even though its rig is a polearm.
        const bool halberd = mViewmodelSet == BrutalViewmodel_Halberd;
        const bool paired = hasPairedViewmodel() || halberd;
        const bool pairedGrasp = hasPolearmViewmodel() || paired;
        const bool wantRecoilHull = firstPersonVm && (hasPairedViewmodel() || halberd);

        const bool dualUnarmedMount = mSweepRequest.meleeActive && mSweepRequest.weaponType.empty();
        const unsigned threatMount = mSweepRequest.meleeActive ? mSweepRequest.mount : 0u;
        if (!node)
        {
            weapon.history = false;
            return false;
        }
        const auto* root = mPtr.getRefData().getBaseNode();
        if (!root)
            return false;

        ensureWeaponSweepMesh(weapon, node, activeWeaponType, wantRecoilHull);

        const std::string& activeGroup = !mSweepRequest.group.empty() ? mSweepRequest.group : mSwordWallGroup;
        const float time = activeGroup.empty() ? -1.f : getCurrentTime(activeGroup);
        const osg::Vec3f position = mPtr.getRefData().getPosition().asVec3();
        const osg::Matrixf previousRaw(weapon.previousMatrix);

        const bool wantMeleePre = Settings::game().mBrutalMeleeGeometry && mSweepRequest.meleeActive
            && (mSweepRequest.mount == mount || mSweepRequest.weaponType.empty()) && !mSwordWallStruck;
        const bool wantWallPre = firstPersonVm && Settings::game().mBrutalWallBounce && contact.armed
            && !mSwordWallStruck && mShowWeapons && !activeWeaponType.empty() && stats.mBrutalSlidePhase == 0;
        WeaponColliderAdjust playerAdjust;
        if (wantMeleePre)
        {
            const osg::Quat aimRot = osg::Quat(camera->getPitch(), osg::Vec3d(1, 0, 0))
                * osg::Quat(camera->getYaw(), osg::Vec3d(0, 0, 1));
            const osg::Vec3f aimFwd = aimRot * osg::Vec3f(0.f, 1.f, 0.f);
            playerAdjust = computeWeaponColliderAdjust(true, firstPersonVm, activeWeaponType, weapon.mesh, aimFwd);
        }

        std::vector<WeaponSweepSegment> segments;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rays;
        std::vector<unsigned> buckets;
        std::vector<osg::Matrixf> stepMatrices;
        osg::Matrixf raw, matrix, previous, cameraWorld;
        float fovRatio = 1.f, near = 1.f;
        unsigned subSteps = 0;

        const bool hadHistory = sampleAndBuildWeaponSegments(weapon, node, root, position, root->getScale(),
            root->getPosition(), root->getAttitude(), camera, firstPersonVm, mFirstPersonFieldOfView, wantRecoilHull,
            activeWeaponType, duration, time, segments, rays, buckets, debugOn ? &stepMatrices : nullptr, raw, matrix,
            previous, cameraWorld, fovRatio, near, subSteps, playerAdjust,
            /*emitSegments=*/wantWallPre || wantMeleePre);

        if (weapon.mesh.empty())
            return false;

        const osg::Matrixd viewD(camera->getViewMatrix());
        const osg::Matrixf view(viewD);
        osg::Matrixd cameraWorldD;
        if (!cameraWorldD.invert(viewD))
            cameraWorldD = osg::Matrixd(cameraWorld);
        const auto angleBetween = angleBetweenQuats;

        contact.currentBase = osg::Vec3f(0, weapon.mesh.base, 0) * matrix;
        contact.currentTip = osg::Vec3f(0, weapon.mesh.tip, 0) * matrix;
        if (weapon.materialWitness)
            contact.currentContactPoint = weapon.materialPoint * matrix;

        // Publish live 3D weapon pose & motion (units/s) for adaptive NPC guard IK!
        if (dualUnarmedMount || mount == threatMount)
        {
            const osg::Vec3f curMid = contact.currentBase * 0.35f + contact.currentTip * 0.65f;
            const osg::Vec3f prevBase = osg::Vec3f(0, weapon.mesh.base, 0) * previous;
            const osg::Vec3f prevTip = osg::Vec3f(0, weapon.mesh.tip, 0) * previous;
            const osg::Vec3f prevMid = prevBase * 0.35f + prevTip * 0.65f;
            osg::Vec3f vel = curMid - prevMid;
            const float safeDt = std::max(duration, 1e-4f);
            const float spd = hadHistory ? (vel.normalize() / safeDt) : 0.f;
            if (!mLiveThreat.valid || spd > mLiveThreat.speed)
            {
                mLiveThreat.valid = true;
                mLiveThreat.swinging = wantMeleePre;
                mLiveThreat.base = contact.currentBase;
                mLiveThreat.tip = contact.currentTip;
                mLiveThreat.mid = curMid;
                mLiveThreat.hasMotion = hadHistory && spd > 15.f;
                mLiveThreat.velocityDir = mLiveThreat.hasMotion ? vel : osg::Vec3f();
                mLiveThreat.speed = spd;
            }
        }

        const bool wantMeleeThisMount = wantMeleePre;
        const bool wantWallThisMount = wantWallPre;

        if (debugOn)
        {
            osg::Matrixf combatMat = matrix;
            if (wantMeleeThisMount && firstPersonVm)
                combatMat = depthScaleFirstPersonMatrix(matrix, cameraWorldD, viewD, playerAdjust.combatDepthScale);
            debug->recordLiveWeapon(weapon.mesh.vertices, weapon.mesh.edges, matrix, activeWeaponType,
                weapon.mesh.base, weapon.mesh.tip, wantMeleeThisMount || wantWallThisMount, true,
                wantMeleeThisMount ? &playerAdjust : nullptr, &combatMat);
        }

        const auto recoil = [&](bool fresh) {
            if (!firstPersonVm || !weapon.materialWitness || weapon.recoilAge < 0.f || stats.isDead()
                || stats.inPairedAnimation() || stats.mBrutalSlidePhase != 0)
                return;
            if (!fresh)
            {
                weapon.recoilAge += std::max(duration, 0.f);
                const float start = getTextKeyTime(mSwordWallGroup + ": " + contact.key + " start");
                const float stop = getTextKeyTime(mSwordWallGroup + ": " + contact.key + " stop");
                if (!contact.pending && (time < start || time > stop))
                {
                    weapon.recoilAge = -1.f;
                    return;
                }
            }
            if (weapon.recoilAge > .45f)
            {
                weapon.recoilAge = -1.f;
                return;
            }
            const bool jab = mViewmodelSet == BrutalViewmodel_Spear && isSpearRecoil(contact.key);
            const bool highJab = jab && contact.key == "bouncehigh";
            const auto smooth = [](float t) { t = std::clamp(t, 0.f, 1.f); return t * t * (3.f - 2.f * t); };
            const float age = weapon.recoilAge;
            const float retreat = age < .1f ? 8.f * smooth(age / .1f)
                : age < .25f ? 8.f : 8.f * (1.f - smooth((age - .25f) / .2f));
            const double safeFovRatio = (std::isfinite(fovRatio) && fovRatio > 1e-4f)
                ? static_cast<double>(fovRatio)
                : 1.0;
            const osg::Matrixf inverseProjection(viewD
                * osg::Matrixd::scale(1.0 / safeFovRatio, 1.0 / safeFovRatio, 1.0)
                * cameraWorldD);
            struct Reach
            {
                osg::Vec3f shoulder, wrist;
                float minimum, maximum;
                bool constrainDepth;
            };
            std::vector<Reach> reaches;
            const auto addReach = [&](const char* prefix, bool constrainDepth = true) {
                std::array<osg::Vec3f, 3> joints;
                unsigned index = 0;
                for (const char* suffix : { "UpperArm", "Forearm", "Hand" })
                {
                    const auto found = getNodeMap().find(std::string(prefix) + suffix);
                    if (found == getNodeMap().end() || found->second->getParentalNodePaths().empty())
                        break;
                    joints[index++] = osg::computeLocalToWorld(found->second->getParentalNodePaths().front()).getTrans();
                }
                if (index == 3)
                {
                    const float upperLength = (joints[1] - joints[0]).length();
                    const float foreLength = (joints[2] - joints[1]).length();
                    const float currentDist = (joints[2] - joints[0]).length();
                    const float naturalMin = std::sqrt(std::max(0.f,
                        upperLength * upperLength + foreLength * foreLength
                            + 2.f * upperLength * foreLength * std::cos(osg::DegreesToRadians(150.f))));
                    const float minimum = std::min(std::max(std::abs(upperLength - foreLength) + .05f, naturalMin),
                        std::max(std::abs(upperLength - foreLength) + .01f, currentDist - .01f));
                    reaches.push_back({ joints[0], joints[2], minimum, upperLength + foreLength - .05f, constrainDepth });
                }
            };
            if (pairedGrasp)
            {
                addReach("Bip01 R ", !jab);
                if (!highJab)
                    addReach("Bip01 L ");
            }
            else
                addReach(mount == 0 ? "Bip01 R " : "Bip01 L ");

            // Rotate about the gripping wrist(s) instead of the distant blade contact point:
            // pivoting 60 units out at the tip swings the wrist out of arm reach in tight corners,
            // whereas folding at the wrist clears the blade while keeping the arm anchored.
            osg::Vec3f pivot = contact.position * inverseProjection;
            if (reaches.size() == 2)
                pivot = (reaches[0].wrist + reaches[1].wrist) * .5f;
            else if (reaches.size() == 1)
                pivot = reaches[0].wrist;

            osg::Vec3f bladeDirection = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), raw);
            bladeDirection.normalize();
            osg::Vec3f up = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), cameraWorld);
            up -= contact.normal * (up * contact.normal);
            if (up.normalize() < .01f)
                up = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), cameraWorld);
            // The right hand can withdraw beside the head as the point
            // glances up and left. Keep this motion in the contact plane.
            osg::Vec3f lateralWithdrawal;
            if (highJab)
            {
                const osg::Vec3f screenRight = osg::Matrixf::transform3x3(osg::X_AXIS, cameraWorld);
                osg::Vec3f lateral = screenRight - contact.normal * (screenRight * contact.normal);
                if (lateral.normalize() > .1f)
                {
                    up -= lateral * 1.6f;
                    lateralWithdrawal = osg::Matrixf::transform3x3(lateral, inverseProjection) * (10.f * smooth(age / .16f));
                }
            }
            // Turn the long axe head back along the incident plane.
            osg::Vec3f axis = bladeDirection ^ (halberd ? contact.normal : up);
            float axisLength = axis.normalize();
            if (axisLength < .01f)
            {
                axis = bladeDirection ^ (halberd ? up : contact.normal);
                axisLength = axis.normalize();
            }
            if (!fresh && weapon.recoilFoldValid)
            {
                // A stable plane and bounded per-frame angular step avoid sign/plane
                // flips when tight corner geometry leaves only compromise solutions.
                axis = weapon.recoilFoldAxis;
                axisLength = axis.length();
            }
            osg::Matrixf correction;
            float bestPenalty = std::numeric_limits<float>::infinity();
            int selectedDegrees = 0;
            osg::Vec3f selectedAxis = axis;
            float selectedRequired = 0.f, selectedDepth = 0.f;
            constexpr int maxDegrees = 95;
            const float maximumWithdrawal = shortBlade || pairedGrasp ? 32.f : 24.f;
            const float fallbackWithdrawal = shortBlade || pairedGrasp ? 44.f : 32.f;
            // Build the clearance margin with the withdrawal. A full margin on the
            // first frame would force a large rotation of an already extended spear.
            const float margin = highJab ? 5.f + 5.f * smooth(age / .16f) : 10.f;
            const float minimumDepth = std::max(float(near) + 2.f, margin);
            float minAuthoredHandDepth = std::numeric_limits<float>::infinity();
            for (const auto& reach : reaches)
                minAuthoredHandDepth = std::min(minAuthoredHandDepth, -(reach.wrist * view).z());
            // The rear fist pulls back beside the body. Give it room to
            // withdraw before rotating the axe to make up the difference.
            const bool rush = contact.key == "bouncerush";
            const float handDepth = halberd || rush ? 12.f : 17.f;
            const float minimumHandDepth = std::max(float(near) + 4.f,
                std::isfinite(minAuthoredHandDepth) ? std::min(handDepth, minAuthoredHandDepth - 2.f) : 12.f);
            const osg::Vec3f normalRaw = osg::Matrixf::transform3x3(contact.normal, inverseProjection);
            const float normalTowardEye = osg::Matrixf::transform3x3(normalRaw, view).z();
            float bestMovement = std::numeric_limits<float>::infinity();
            const auto fitStarted = std::chrono::steady_clock::now();
            const auto& envelope = weapon.mesh.recoilHull.empty() ? weapon.mesh.vertices : weapon.mesh.recoilHull;
            // Vertex travel alone misses a roll about the long shaft. Compare
            // the complete rotation against the last displayed pose, including
            // when the clearance solver tries a different fold plane.
            // The rush can meet a close wall while the hammer is still over
            // the shoulder. Keep its incoming orientation in the first fit too.
            const bool trackTurn = rush || ((halberd || jab) && !fresh);
            const osg::Quat lastFold = trackTurn
                ? Pose(raw).rotation.inverse() * Pose(previousRaw).rotation : osg::Quat();
            osg::Matrixd invCameraWorldD;
            if (!invCameraWorldD.invert(cameraWorldD))
                invCameraWorldD = viewD;
            const auto consider = [&](const osg::Vec3f& foldAxis, int degrees, float budget) {
                const osg::Vec3d pivotD(pivot);
                const osg::Matrixf turn(osg::Matrixd::translate(-pivotD)
                    * osg::Matrixd::rotate(osg::DegreesToRadians(static_cast<double>(degrees)), osg::Vec3d(foldAxis))
                    * osg::Matrixd::translate(pivotD));
                const osg::Matrixf candidate
                    = projectFirstPersonMatrix(osg::Matrixd(raw * turn), cameraWorldD, invCameraWorldD, fovRatio);
                float clearance = std::numeric_limits<float>::infinity();
                for (const auto& vertex : envelope)
                    clearance = std::min(clearance, (vertex * candidate - contact.position) * contact.normal);
                const float required = std::max(.25f + retreat - clearance, 0.f);
                // Never pull the wrist into the camera face even in a tight corner:
                // cap normal withdrawal so the hand stays clear of the near plane and let
                // the wrist fold clear the remaining blade span.
                float safeBudget = budget;
                if (normalTowardEye > .05f)
                    for (const auto& reach : reaches)
                    {
                        // The rear fist already lies beside the eye or hip.
                        // Clamping its depth forces an axial jab to rotate upright.
                        if (!reach.constrainDepth)
                            continue;
                        const float turnedDepth = -((reach.wrist * turn) * view).z() + (jab ? sGuideTravel : 0.f);
                        safeBudget = std::min(
                            safeBudget, std::max(turnedDepth - minimumHandDepth, 0.f) / normalTowardEye);
                    }
                const float withdrawal = std::min(required, safeBudget);
                osg::Vec3f delta = normalRaw * withdrawal;
                if (highJab)
                    delta += lateralWithdrawal * smooth((withdrawal - 10.f) / 22.f);
                const osg::Matrixf adjusted = turn * osg::Matrixf::translate(delta);
                const osg::Matrixf visible
                    = projectFirstPersonMatrix(osg::Matrixd(raw * adjusted), cameraWorldD, invCameraWorldD, fovRatio);
                float nearest = std::numeric_limits<float>::infinity(), movement = 0.f, travel2 = 0.f;
                if (highJab)
                {
                    // The hull can have vertices only at the two ends of
                    // the haft. Check the segment itself against the eye.
                    const osg::Matrixf shaft = visible * view;
                    osg::Vec3f line = osg::Matrixf::transform3x3(osg::Y_AXIS, shaft);
                    const float scale = line.normalize();
                    const osg::Vec3f origin = shaft.getTrans();
                    const float station = std::clamp(-(origin * line), weapon.mesh.base * scale, weapon.mesh.tip * scale);
                    nearest = (origin + line * station).length();
                }
                for (const auto& vertex : envelope)
                {
                    const auto point = vertex * visible;
                    // The ends of a halberd can pass beside or behind the
                    // camera. Keep the whole hull clear of the eye and wall
                    // without levering the shaft upright to keep it on screen.
                    const osg::Vec3f inView = point * view;
                    nearest = std::min(nearest, (halberd || jab || rush) ? inView.length() : -inView.z());
                    movement += (point - vertex * matrix).length2();
                    if (!fresh)
                    {
                        const float step2 = (point - vertex * previous).length2();
                        travel2 = std::max(travel2, step2);
                        movement += step2 * 2.f;
                    }
                }
                float reachPenalty = 0.f;
                float handDepthPenalty = 0.f;
                for (const auto& reach : reaches)
                {
                    osg::Vec3f wristTarget = reach.wrist * adjusted;
                    if (jab && reach.constrainDepth)
                        wristTarget += guideSlide(reach.wrist, reach.shoulder, reach.maximum, adjusted,
                            osg::Matrixf::transform3x3(bladeDirection, adjusted));
                    const float distance = (wristTarget - reach.shoulder).length();
                    reachPenalty += std::max(distance - reach.maximum, 0.f)
                        + std::max(reach.minimum - distance, 0.f);
                    const float wristDepth = -(wristTarget * view).z();
                    if (reach.constrainDepth)
                        handDepthPenalty += std::max(minimumHandDepth - wristDepth, 0.f);
                }
                // A tiny improvement to the retreat envelope must not flip
                // the broad side of a hammer through the other hand.
                const float rateDt = std::max(duration, 1.f / 120.f);
                float jump = (paired || jab)
                    ? std::max(std::sqrt(travel2) - 720.f * rateDt, 0.f) : 0.f;
                if (trackTurn)
                {
                    const float turnStep = angleBetween(lastFold, turn.getRotate());
                    jump += 30.f * std::max(turnStep - osg::DegreesToRadians(600.f) * rateDt, 0.f);
                }
                const float shortage = std::max(required - safeBudget, 0.f);
                const float withdrawalPenalty = paired
                    ? 2.f * shortage + 35.f * std::max(shortage - retreat, 0.f)
                    : 10.f * shortage;
                const float penalty = withdrawalPenalty + std::max(minimumDepth - nearest, 0.f) * 20.f
                    + handDepthPenalty * 30.f + reachPenalty * (paired ? 60.f : 40.f) + jump * 3.f;
                if (penalty < bestPenalty
                    || (penalty < .001f && bestPenalty < .001f && movement < bestMovement))
                {
                    bestPenalty = penalty;
                    bestMovement = movement;
                    correction = adjusted;
                    selectedDegrees = degrees;
                    selectedAxis = foldAxis;
                    selectedRequired = required;
                    selectedDepth = nearest;
                }
                return std::pair(penalty, movement);
            };
            const auto search = [&](const osg::Vec3f& foldAxis, float budget, int center, int minDeg, int maxDeg) {
                if (maxDeg - minDeg <= 24)
                {
                    for (int degrees = minDeg; degrees <= maxDeg; ++degrees)
                        consider(foldAxis, degrees, budget);
                    return;
                }
                std::array<int, 2> coarseBest{ minDeg - 1, maxDeg + 1 };
                const std::pair<float, float> worst{ std::numeric_limits<float>::infinity(),
                    std::numeric_limits<float>::infinity() };
                std::array<std::pair<float, float>, 2> score{ worst, worst };
                // Coarse sweep followed by one-degree local refinement. The
                // previous fold is an exact candidate, keeping recoil stable.
                for (int option = 0; option <= 2 * (maxDeg - minDeg + 10) / 10 + 2; ++option)
                {
                    const int magnitude = ((option + 1) / 2) * 10;
                    const int degrees = center + (option % 2 ? magnitude : -magnitude);
                    if (degrees < minDeg || degrees > maxDeg) continue;
                    const auto candidate = consider(foldAxis, degrees, budget);
                    const unsigned side = degrees < center ? 0 : 1;
                    if (candidate < score[side]) { score[side] = candidate; coarseBest[side] = degrees; }
                }
                for (const int coarse : coarseBest)
                    if (coarse >= minDeg && coarse <= maxDeg)
                        for (int delta = -9; delta <= 9; ++delta)
                            if (delta && coarse + delta >= minDeg && coarse + delta <= maxDeg)
                                consider(foldAxis, coarse + delta, budget);
            };
            const bool lockFold = !fresh && weapon.recoilFoldValid;
            const int prevDegrees = lockFold ? std::clamp(weapon.recoilFoldDegrees, -maxDegrees, maxDegrees) : 0;
            // On a middle jab, keep the upward deflection as the wrist
            // comes back past the shoulder. Reduce the turn rate once the
            // extra retreat starts to unwind so the elbow follows smoothly.
            const bool upwardJab = lockFold && jab && !highJab && prevDegrees >= 0;
            const bool returning = upwardJab && age > .25f;
            const float maxRate = returning ? 240.f : (age <= .05f ? 600.f : 420.f);
            const int minStep = returning ? 3 : (age <= .05f ? 10 : 6);
            const int maxStep = std::max(minStep, int(std::ceil(std::max(duration, 1.f / 120.f) * maxRate)));
            const int lower = upwardJab ? 0 : -maxDegrees;
            const int minDeg = lockFold ? std::max(lower, prevDegrees - maxStep) : lower;
            const int maxDeg = lockFold ? std::min(maxDegrees, prevDegrees + maxStep) : maxDegrees;
            if (axisLength >= .01f)
                search(axis, maximumWithdrawal, prevDegrees, minDeg, maxDeg);
            else
                consider(axis, 0, maximumWithdrawal);
            if (bestPenalty > .001f && axisLength >= .01f)
            {
                if (lockFold)
                {
                    // Stay on the established fold plane and slew window during ongoing recoil;
                    // only allow the wider withdrawal budget so corners never snap 180 degrees.
                    search(axis, fallbackWithdrawal, prevDegrees, minDeg, maxDeg);
                }
                else
                {
                    // On impact (or initial bounce entry), search alternate fold planes if the
                    // primary plane is blocked by the wall, near plane, or shoulder reach.
                    osg::Vec3f crossAxis = bladeDirection ^ axis;
                    if (crossAxis.normalize() < .01f)
                    {
                        crossAxis = contact.normal ^ axis;
                        crossAxis.normalize();
                    }
                    osg::Vec3f diagonalA = axis + crossAxis, diagonalB = axis - crossAxis;
                    diagonalA.normalize();
                    diagonalB.normalize();
                    const std::array<osg::Vec3f, 4> axes{ axis, crossAxis, diagonalA, diagonalB };
                    const std::array<float, 2> budgets{ maximumWithdrawal, fallbackWithdrawal };
                    for (const float budget : budgets)
                    {
                        for (unsigned plane = budget == maximumWithdrawal ? 1u : 0u; plane < axes.size(); ++plane)
                            if (axes[plane].length2() > .01f)
                                search(axes[plane], budget, 0, -maxDegrees, maxDegrees);
                        if (bestPenalty < .001f)
                            break;
                    }
                }
            }
            // A vertical cut can turn edge-on to face-on and need another
            // fold plane. On a withdrawing jab this unrestricted search can
            // reverse the shaft in one frame, bypassing the slew limit above.
            if (bestPenalty > .001f && !(jab && lockFold))
            {
                osg::Vec3f outward = bladeDirection ^ normalRaw;
                if (outward.normalize() > .01f)
                    search(outward, fallbackWithdrawal, 0, -maxDegrees, maxDegrees);
            }
            if (bestPenalty > .001f && paired)
            {
                // A wide hammer head can straddle the wall even with the
                // shaft parallel to it. Try the two actual cross-section
                // axes, scoring the entire mesh and both arms as above.
                const osg::Matrixf projection(viewD
                    * osg::Matrixd::scale(static_cast<double>(fovRatio), static_cast<double>(fovRatio), 1.0)
                    * cameraWorldD);
                osg::Vec3f plane = osg::Matrixf::transform3x3(contact.normal, projection);
                plane.normalize();
                const auto tryTurn = [&](osg::Quat turn, int spread) {
                    if (turn.w() < 0.)
                        turn = -turn;
                    double radians;
                    osg::Vec3f fold;
                    turn.getRotate(radians, fold);
                    if (!std::isfinite(radians) || !std::isfinite(fold.x()) || !std::isfinite(fold.y())
                        || !std::isfinite(fold.z()))
                        return;
                    const int center = std::lround(osg::RadiansToDegrees(radians));
                    for (int d = std::max(0, center - spread); d <= std::min(fresh ? maxDegrees : 175, center + spread); ++d)
                        consider(fold, d, fallbackWithdrawal);
                };
                for (const auto& local : { osg::X_AXIS, osg::Z_AXIS })
                {
                    osg::Vec3f face = osg::Matrixf::transform3x3(local, raw);
                    if (face.normalize() < .001f)
                        continue;
                    const osg::Vec3f ref = fresh ? face : osg::Matrixf::transform3x3(local, previousRaw);
                    if (ref * plane < 0.f)
                        face = -face;
                    osg::Quat align;
                    align.makeRotate(face, plane);
                    tryTurn(align, 5);
                    for (int spin = -60; spin <= 60; spin += 10)
                        if (spin != 0)
                            tryTurn(align * osg::Quat(osg::DegreesToRadians(float(spin)), plane), 0);
                }
                if (!fresh)
                {
                    // Retain the last orientation as the hands start their
                    // authored recoil. The grip still follows this frame's pose.
                    const osg::Quat previousTurn = Pose(raw).rotation.inverse() * Pose(previousRaw).rotation;
                    tryTurn(previousTurn, 5);
                    const osg::Quat target = correction.getRotate();
                    for (int step = 1; step <= 6; ++step)
                    {
                        osg::Quat partial;
                        partial.slerp(step / 8., previousTurn, target);
                        tryTurn(partial, 0);
                    }
                }
                // Refine a compromise about the fitted pose. A few degrees of
                // roll can clear a guard that the broad fold would otherwise
                // pull through the wall when the wrists reach their near limit.
                for (const float step : { 4.f, 2.f, 1.f })
                {
                    if (bestPenalty < .001f)
                        break;
                    const osg::Quat current = correction.getRotate();
                    for (const auto& local : { osg::X_AXIS, osg::Y_AXIS, osg::Z_AXIS })
                        for (const float sign : { -1.f, 1.f })
                            tryTurn(current * osg::Quat(osg::DegreesToRadians(step * sign), local), 0);
                }
            }
            if (bestPenalty > .001f && std::getenv("BRUTAL_SWORD_WALL_DIAGNOSTICS"))
                Log(Debug::Info) << "Sword recoil clearance compromise: age=" << age
                    << " degrees=" << selectedDegrees << " required=" << selectedRequired
                    << " nearDepth=" << selectedDepth << " penalty=" << bestPenalty;
            if ((shortBlade || pairedGrasp) && std::getenv("BRUTAL_SWORD_WALL_DIAGNOSTICS"))
                Log(Debug::Info) << "Blade recoil fit: age=" << age << " degrees=" << selectedDegrees
                    << " required=" << selectedRequired << " nearDepth=" << selectedDepth << " penalty=" << bestPenalty
                    << " fitMilliseconds=" << std::chrono::duration<float, std::milli>(
                        std::chrono::steady_clock::now() - fitStarted).count();
            weapon.recoilFoldAxis = selectedAxis;
            weapon.recoilFoldDegrees = selectedDegrees;
            weapon.recoilFoldValid = true;
            osg::Matrixf applied;
            if (!applySwordWallCorrection(correction, frameStamp, &applied))
                return;
            mSwordWallCorrectionOrigin = pivot;
            const osg::Vec3d originD(mSwordWallCorrectionOrigin);
            mSwordWallLastCorrection = osg::Matrixf(
                osg::Matrixd::translate(originD) * osg::Matrixd(applied) * osg::Matrixd::translate(-originD));
            mSwordWallCorrectionValid = true;
            mSwordWallTailAge = -1.f;
            const auto paths = node->getParentalNodePaths();
            if (paths.empty())
                return;
            const osg::Matrixd finalRawD = osg::computeLocalToWorld(paths.front());
            const osg::Matrixf final = projectFirstPersonMatrix(finalRawD, cameraWorldD, invCameraWorldD, fovRatio);
            weapon.previousMatrix = finalRawD;
            contact.currentBase = osg::Vec3f(0, weapon.mesh.base, 0) * final;
            contact.currentTip = osg::Vec3f(0, weapon.mesh.tip, 0) * final;
            contact.currentContactPoint = weapon.materialPoint * final;
        };
        if ((!wantWallThisMount && !wantMeleeThisMount) || stats.isDead() || stats.inPairedAnimation())
        {
            recoil(false);
            return false;
        }

        contact.sourceTime = time;
        contact.frame = frameStamp.getFrameNumber();
        ++contact.samples;
        contact.bladeBase = contact.currentBase;
        contact.bladeTip = contact.currentTip;
        contact.previousBase = osg::Vec3f(0, weapon.mesh.base, 0) * previous;
        contact.previousTip = osg::Vec3f(0, weapon.mesh.tip, 0) * previous;
        if (segments.empty())
            return false;
        // Preserve wall-bounce history guard: replacement/load/teleport never causes a wall bounce.
        const bool allowWallOnThisFrame = wantWallThisMount && hadHistory;
        if (!allowWallOnThisFrame && !wantMeleeThisMount)
            return false;

        // The rendered weapon still follows camera motion. Determine which
        // way the player is attacking independently of the cosmetic head turn
        // during a swing, so it cannot make a side wall block an open lane.
        // In 1st-person use the live eye/camera position; in 3rd-person use the actor's own melee eye
        // so geometry behind the trailing 3rd-person camera never falsely occludes hits in front of the player (H3).
        const osg::Vec3f eye = firstPersonVm ? osg::Vec3f(camera->getViewPosition())
                                             : MWMechanics::getMeleeAim(mPtr).first;
        const osg::Quat aimRotation = osg::Quat(camera->getPitch(), osg::Vec3d(1, 0, 0))
            * osg::Quat(camera->getYaw(), osg::Vec3d(0, 0, 1));
        const osg::Vec3f camForward = aimRotation * osg::Vec3f(0, 1, 0);
        const osg::Vec3f aimRight = aimRotation * osg::Vec3f(1, 0, 0);
        const osg::Vec3f aimUp = aimRotation * osg::Vec3f(0, 0, 1);

        WeaponSweepConfig sweepCfg;
        sweepCfg.attacker = mPtr;
        sweepCfg.mount = mount;
        sweepCfg.isPlayer = true;
        sweepCfg.firstPerson = firstPersonVm;
        sweepCfg.checkWallBounce = allowWallOnThisFrame;
        sweepCfg.checkWallOcclusion = true;
        sweepCfg.checkActors = wantMeleeThisMount;
        sweepCfg.checkRagdolls
            = wantMeleeThisMount && Settings::game().mBrutalRagdoll && mSweepRequest.alreadyHitRagdolls.empty();
        sweepCfg.checkProps = wantMeleeThisMount && Settings::game().mBrutalDynamicProps;
        sweepCfg.allowFollowThrough = mSweepRequest.allowFollowThrough;
        sweepCfg.isHalberd = halberd;
        sweepCfg.weaponType = activeWeaponType;
        sweepCfg.eye = eye;
        sweepCfg.camForward = camForward;
        sweepCfg.aimRight = aimRight;
        sweepCfg.aimUp = aimUp;
        sweepCfg.nearClip = near;
        sweepCfg.alreadyHitActors = &mSweepRequest.alreadyHitActors;
        sweepCfg.alreadyHitProps = &mSweepRequest.alreadyHitProps;
        sweepCfg.alreadyHitRagdolls = &mSweepRequest.alreadyHitRagdolls;
        sweepCfg.debug = debugOn ? debug : nullptr;

        WeaponSweepResult sweep = evaluateWeaponSweep(
            sweepCfg, segments, rays, buckets, weapon.mesh, matrix, previous, debugOn ? &stepMatrices : nullptr);
        sweep.subSteps = subSteps;

        contact.sweepSegments = sweep.sweepSegments;
        contact.sweepCandidates = sweep.sweepCandidates;
        contact.sweepConfirmed = sweep.sweepConfirmed;
        contact.sweepMilliseconds = sweep.sweepMilliseconds;

        // Suppress wall bounce only when at least one pre-wall actor contact passes melee reach validation
        // (matching CharacterController::onWeaponSweepSampled), so out-of-reach grazes never steal wall bounce.
        if (sweep.wallContact && wantMeleeThisMount && !sweep.actorContacts.empty())
        {
            const auto weaponSlot = (mount == 1u)
                ? inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft)
                : right;
            const MWWorld::Ptr weaponPtr
                = (weaponSlot != inventory.end() && weaponSlot->getType() == ESM::Weapon::sRecordId)
                ? *weaponSlot
                : MWWorld::Ptr();
            const float sweepReachCap = MWMechanics::getMeleeWeaponReach(mPtr, weaponPtr) * 1.15f;
            const bool hasReachableActor = std::any_of(sweep.actorContacts.begin(), sweep.actorContacts.end(),
                [&](const SweepContact& ac) {
                    if (ac.target.isEmpty() || !ac.target.getClass().isActor()
                        || ac.target.getClass().getCreatureStats(ac.target).isDead())
                        return false;
                    return ac.kind == SweepContactKind::Guard
                        || MWMechanics::isSweepContactInMeleeReach(mPtr, ac.target, sweepReachCap);
                });
            if (hasReachableActor)
                sweep.wallContact.reset();
        }

        if (sweep.wallContact)
        {
            const auto& wc = *sweep.wallContact;
            contact.target = MWWorld::SafePtr(wc.target);
            contact.position = wc.position;
            contact.normal = wc.normal;
            contact.sweepFrom = wc.sweepFrom;
            contact.sweepTo = wc.sweepTo;
            contact.sweepFraction = wc.fraction;
            contact.kind = wc.motion ? "motion" : "edge";
            weapon.materialPoint = wc.materialPoint;

            mWallStruckMount = mount;
            contact.mount = mount == 0 ? "right" : "left";
            weapon.materialWitness = true;
            contact.currentContactPoint = weapon.materialPoint * matrix;
            ++contact.count;
            contact.key = mSwordWallKey;
            contact.pending = true;
            contact.armed = false;
            mSwordWallStruck = true;
            if (mTextKeyListener)
                mTextKeyListener->onWeaponSweepSampled(mSweepRequest.swingId, sweep, true);
            if (!mSwordWallStruck || !contact.pending)
                return false;
            weapon.recoilAge = 0.f;
            recoil(true);
            return true;
        }

        if (wantMeleeThisMount && mTextKeyListener)
            mTextKeyListener->onWeaponSweepSampled(mSweepRequest.swingId, sweep, false);
        return false;
    }
}
