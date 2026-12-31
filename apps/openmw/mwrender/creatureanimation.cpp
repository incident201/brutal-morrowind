#include "creatureanimation.hpp"
#include "actoranimation.hpp"
#include "npcweaponpreload.hpp"

#include <components/nifosg/controller.hpp>
#include <components/vfs/manager.hpp>
#include "releasedequipmentcapture.hpp"

#include <osg/MatrixTransform>
#include <components/misc/strings/algorithm.hpp>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/sceneutil/lightcommon.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/visitor.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwmechanics/weapontype.hpp"

#include "../mwworld/class.hpp"

#include <algorithm>
#include <cmath>

namespace MWRender
{

    namespace
    {
        // Generalized retargeting of xbase_anim DM combat clips onto non-standard
        // Bip01 creature rigs (different link lengths, hip/clavicle parents,
        // extra neck links, or bind-pose root yaw). Retargets before blending
        // on private controller copies.
        class CreatureActionTrack final : public NifOsg::KeyframeController
        {
            osg::Vec3f mOffset;
            float mTransScale = 0.f;
            osg::ref_ptr<const NifOsg::KeyframeController> mFoldParent;
            std::optional<osg::Quat> mRoot;

        public:
            CreatureActionTrack() = default;
            explicit CreatureActionTrack(const osg::Matrixf& fixed)
                : mOffset(fixed.getTrans())
                , mRoot(fixed.getRotate())
            {
            }
            CreatureActionTrack(const NifOsg::KeyframeController& track, const osg::Vec3f& offset,
                const NifOsg::KeyframeController* foldParent, float transScale = 0.f)
                : NifOsg::KeyframeController(track, osg::CopyOp::SHALLOW_COPY)
                , mOffset(offset)
                , mTransScale(transScale)
                , mFoldParent(foldParent)
            {
            }
            CreatureActionTrack(const CreatureActionTrack& other, const osg::CopyOp& op)
                : osg::Object(other, op)
                , NifOsg::KeyframeController(other, op)
                , mOffset(other.mOffset)
                , mTransScale(other.mTransScale)
                , mFoldParent(other.mFoldParent)
                , mRoot(other.mRoot)
            {
            }
            META_Object(MWRender, CreatureActionTrack)

            osg::Vec3f getTranslation(float t) const override
            {
                if (mTransScale > 0.f)
                    return NifOsg::KeyframeController::getTranslation(t) * mTransScale;
                return mOffset;
            }

            KfTransform getCurrentTransformation(osg::NodeVisitor* nv) override
            {
                if (!hasInput())
                    return {};
                if (mRoot)
                    return { mOffset, mRoot, {} };
                const float t = getInputValue(nv);
                auto pose = sampleTransformation(t);
                if (mTransScale > 0.f)
                {
                    if (pose.mTranslation)
                        *pose.mTranslation *= mTransScale;
                }
                else
                    pose.mTranslation = mOffset;
                // OSG composes child first. When a child attaches one link
                // higher than in xbase_anim (e.g. Thigh->Pelvis instead of
                // Thigh->Spine, or Clavicle->Spine2 instead of Clavicle->Neck),
                // fold the skipped parent's rotation into the child.
                if (mFoldParent && pose.mRotation)
                    if (const auto parentRot = mFoldParent->sampleTransformation(t).mRotation)
                        pose.mRotation = *pose.mRotation * *parentRot;
                return pose;
            }
        };

        struct CreatureSpecialRig
        {
            bool valid = false;
            bool thighOnPelvis = false;
            bool clavicleOnSpine2 = false;
            bool canKick = false;
            bool canJump = false;
            bool canGrab = false;
            bool canBackstab = false;
            bool canGuard = false;
            bool canBash = false;
            float pelvisTransScale = 1.f;
            osg::Matrixf bip01Canonical;
            std::string extraNeck;
            osg::Matrixf extraNeckFixed;
        };

        float quatAngleDeg(const osg::Quat& a, const osg::Quat& b)
        {
            const float dot = std::clamp(std::abs(static_cast<float>(a.asVec4() * b.asVec4())), 0.f, 1.f);
            return osg::RadiansToDegrees(2.f * std::acos(dot));
        }

        // Compute world matrix of a node within the skeleton tree (up to root).
        osg::Matrixf bindWorldMatrix(const osg::MatrixTransform* node, const osg::Node* stopRoot)
        {
            osg::Matrixf m = node->getMatrix();
            const osg::Node* cur = node;
            while (cur->getNumParents() == 1)
            {
                const osg::Node* p = cur->getParent(0);
                if (!p || p == stopRoot)
                    break;
                if (const auto* mt = dynamic_cast<const osg::MatrixTransform*>(p))
                    m = m * mt->getMatrix();
                cur = p;
            }
            return m;
        }

        // Canonical xbase_anim bind-pose rotations in OSG row-vector convention.
        osg::Quat canonicalBip01Rot()
        {
            return osg::Quat(osg::PI_2, osg::Z_AXIS);
        }

        osg::Quat canonicalPelvisLocalRot()
        {
            // NIF R = [[0,1,0],[0,0,1],[1,0,0]] -> OSG rows (0,0,1), (1,0,0), (0,1,0).
            osg::Matrixf m(
                0.f, 0.f, 1.f, 0.f,
                1.f, 0.f, 0.f, 0.f,
                0.f, 1.f, 0.f, 0.f,
                0.f, 0.f, 0.f, 1.f);
            return m.getRotate();
        }

        osg::Quat canonicalWeaponBoneLocalRot()
        {
            // NIF R ≈ [[1,0,0],[0,0,-1],[0,1,0]] -> OSG rows (1,0,0), (0,0,1), (0,-1,0).
            osg::Matrixf m(
                1.f, 0.f, 0.f, 0.f,
                0.f, 0.f, 1.f, 0.f,
                0.f, -1.f, 0.f, 0.f,
                0.f, 0.f, 0.f, 1.f);
            return m.getRotate();
        }

        CreatureSpecialRig classifyCreatureSpecialRig(
            const Animation::NodeMap& nodes, const osg::Node* root, const ESM::Creature& base, bool hasWeaponSlot)
        {
            CreatureSpecialRig rig;
            const bool pureSwimmer
                = (base.mFlags & ESM::Creature::Swims) != 0 && (base.mFlags & ESM::Creature::Walks) == 0;
            if (base.mData.mHealth <= 0 || (base.mFlags & ESM::Creature::Flies) != 0 || pureSwimmer)
                return rig;

            const auto find = [&](std::string_view name) -> const osg::MatrixTransform* {
                const auto it = nodes.find(name);
                return it != nodes.end() ? it->second.get() : nullptr;
            };
            const auto isChildOf = [&](const osg::MatrixTransform* child, const osg::MatrixTransform* parent) {
                return child && parent && child->getNumParents() == 1 && child->getParent(0) == parent;
            };

            const auto* bip01 = find("Bip01");
            const auto* pelvis = find("Bip01 Pelvis");
            const auto* spine = find("Bip01 Spine");
            const auto* spine1 = find("Bip01 Spine1");
            const auto* spine2 = find("Bip01 Spine2");
            const auto* neck = find("Bip01 Neck");
            const auto* head = find("Bip01 Head");
            const auto* lClav = find("Bip01 L Clavicle");
            const auto* rClav = find("Bip01 R Clavicle");
            const auto* lUpper = find("Bip01 L UpperArm");
            const auto* rUpper = find("Bip01 R UpperArm");
            const auto* lFore = find("Bip01 L Forearm");
            const auto* rFore = find("Bip01 R Forearm");
            const auto* lHand = find("Bip01 L Hand");
            const auto* rHand = find("Bip01 R Hand");
            const auto* lThigh = find("Bip01 L Thigh");
            const auto* rThigh = find("Bip01 R Thigh");
            const auto* lCalf = find("Bip01 L Calf");
            const auto* rCalf = find("Bip01 R Calf");
            const auto* lFoot = find("Bip01 L Foot");
            const auto* rFoot = find("Bip01 R Foot");

            if (!isChildOf(pelvis, bip01) || !isChildOf(spine, pelvis) || !isChildOf(spine1, spine)
                || !isChildOf(spine2, spine1) || !isChildOf(neck, spine2)
                || !isChildOf(lUpper, lClav) || !isChildOf(rUpper, rClav)
                || !isChildOf(lFore, lUpper) || !isChildOf(rFore, rUpper)
                || !isChildOf(lHand, lFore) || !isChildOf(rHand, rFore)
                || !isChildOf(lCalf, lThigh) || !isChildOf(rCalf, rThigh)
                || !isChildOf(lFoot, lCalf) || !isChildOf(rFoot, rCalf))
                return rig;

            // Head may attach directly to Neck, or through one intermediate link (e.g. Bip01 Neck1 on goblins).
            if (!isChildOf(head, neck))
            {
                if (!head || head->getNumParents() != 1)
                    return rig;
                const auto* mid = dynamic_cast<const osg::MatrixTransform*>(head->getParent(0));
                if (!isChildOf(mid, neck) || mid->getName().empty())
                    return rig;
                rig.extraNeck = mid->getName();
                rig.extraNeckFixed = osg::Matrixf::translate(mid->getMatrix().getTrans());
            }

            // Thighs attach to Spine (xbase_anim) or directly to Pelvis (Almalexia, Dagoth Ur, Hircine, goblins).
            if (isChildOf(lThigh, pelvis) && isChildOf(rThigh, pelvis))
                rig.thighOnPelvis = true;
            else if (isChildOf(lThigh, spine) && isChildOf(rThigh, spine))
                rig.thighOnPelvis = false;
            else
                return rig;

            // Clavicles attach to Neck (standard) or Spine2 (e.g. TR Nocturnals).
            if (isChildOf(lClav, neck) && isChildOf(rClav, neck))
                rig.clavicleOnSpine2 = false;
            else if (isChildOf(lClav, spine2) && isChildOf(rClav, spine2))
                rig.clavicleOnSpine2 = true;
            else
                return rig;

            // Reject rigs whose Bip01 Pelvis is detached from Bip01 (floating ghosts like dwarvenspecter).
            if (pelvis->getMatrix().getTrans().length() > 2.5f)
                return rig;

            // Verify standard 3ds Max Character Studio Bip01 local axis conventions:
            // every core limb/spine segment extends along parent local +X.
            for (const auto* bone : { spine1, spine2, neck, lFore, rFore, lHand, rHand, lCalf, rCalf, lFoot, rFoot })
            {
                osg::Vec3f dir = bone->getMatrix().getTrans();
                const float len = dir.normalize();
                if (len < 0.25f || dir.x() < 0.90f)
                    return rig;
            }

            // Verify Pelvis local rotation matches xbase_anim (within 20 deg).
            if (quatAngleDeg(pelvis->getMatrix().getRotate(), canonicalPelvisLocalRot()) > 20.f)
                return rig;

            const osg::Matrixf bip01World = bindWorldMatrix(bip01, root);
            const osg::Vec3f bip01Up = bip01World.getRotate() * osg::Vec3f(0.f, 0.f, 1.f);
            if (bip01Up.z() < 0.80f)
                return rig;

            // Reject strongly rotated/floating non-facing rigs for combat specials
            // (Dagoth Ur is 38.5 deg, goblins 41.8 deg). Upright humanoids whose bind pose
            // was exported yaw-turned by ~1 rad (Ash Slaves/Zombies at 57.4 deg) can still
            // receive backstab retargeting because bip01Canonical resets Bip01 forward.
            const float bip01RotDeg = quatAngleDeg(bip01World.getRotate(), canonicalBip01Rot());
            if (bip01RotDeg > 65.f)
                return rig;
            const bool combatSpecialsAllowed = bip01RotDeg <= 48.f;

            // Compute bind-pose world proportions & posture.
            const osg::Vec3f pelvisW = bindWorldMatrix(pelvis, root).getTrans();
            const osg::Vec3f headW = bindWorldMatrix(head, root).getTrans();
            const osg::Vec3f lThighW = bindWorldMatrix(lThigh, root).getTrans();
            const osg::Vec3f lCalfW = bindWorldMatrix(lCalf, root).getTrans();
            const osg::Vec3f lFootW = bindWorldMatrix(lFoot, root).getTrans();
            const osg::Vec3f rFootW = bindWorldMatrix(rFoot, root).getTrans();

            const float footZ = std::min(lFootW.z(), rFootW.z());
            const float pelvisZ = pelvisW.z() - footZ;
            const float heightZ = headW.z() - footZ;
            if (pelvisZ < 32.f || heightZ < 55.f)
                return rig;

            const float scale = std::clamp(base.mScale > 0.f ? base.mScale : 1.f, 0.5f, 3.f);
            const float effHeight = heightZ * scale;

            osg::Vec3f torsoDir = headW - pelvisW;
            if (torsoDir.normalize() < 1e-3f)
                return rig;
            const float uprightDeg = osg::RadiansToDegrees(std::acos(std::clamp(torsoDir.z(), -1.f, 1.f)));

            osg::Vec3f vTC = lCalfW - lThighW;
            osg::Vec3f vCF = lFootW - lCalfW;
            const float kneeBendDeg = (vTC.normalize() > 1e-3f && vCF.normalize() > 1e-3f)
                ? osg::RadiansToDegrees(std::acos(std::clamp(vTC * vCF, -1.f, 1.f)))
                : 90.f;

            const bool hasTail = nodes.find("Bip01 Tail") != nodes.end();
            const bool hasWing = std::ranges::any_of(nodes, [](const auto& node) {
                return Misc::StringUtils::ciStartsWith(node.first, "Bip01 L Wing")
                    || Misc::StringUtils::ciStartsWith(node.first, "Bip01 R Wing");
            });

            // Build canonical Bip01 root matrix: xbase_anim forward rotation + target's hip height.
            // Zeroing stale XY idle stance offset avoids off-axis kicks/grabs on creatures whose
            // bind pose was exported from a turned combat stance (e.g. Dagoth Ur, Ash Vampires, goblins).
            const osg::Vec3f bip01Trans = bip01->getMatrix().getTrans();
            const float hipZ = std::max(32.f, bip01Trans.z());
            rig.bip01Canonical = osg::Matrixf::rotate(canonicalBip01Rot())
                * osg::Matrixf::translate(osg::Vec3f(0.f, 1.8f * std::min(1.f, hipZ / 76.4f), hipZ));
            rig.pelvisTransScale = std::clamp(hipZ / 76.4f, 0.55f, 1.15f);

            if (hasWeaponSlot)
            {
                if (uprightDeg > 56.f || kneeBendDeg > 72.f)
                    return rig;
                const auto* weaponBone = find("Weapon Bone");
                if (!isChildOf(weaponBone, rHand))
                    return rig;
                // Reject floating wraiths/ghosts whose Weapon Bone is rotated ~71 deg off xbase_anim.
                if (quatAngleDeg(weaponBone->getMatrix().getRotate(), canonicalWeaponBoneLocalRot()) > 30.f)
                    return rig;

                const auto* shieldBone = find("Shield Bone");
                const bool hasShieldBone = isChildOf(shieldBone, lHand) || isChildOf(shieldBone, lFore);

                const bool uprightPaired = uprightDeg <= 22.f && kneeBendDeg <= 45.f && !hasWing
                    && effHeight >= 88.f && effHeight <= 155.f;
                if (combatSpecialsAllowed)
                {
                    rig.valid = true;
                    rig.canKick = true;
                    rig.canJump = true;
                    rig.canGuard = true;
                    rig.canBash = hasShieldBone;
                    // Paired grab requires upright human-sized proportions so hand/player alignment holds.
                    rig.canGrab = uprightPaired;
                    rig.canBackstab = uprightPaired && !hasTail;
                }
                else if (uprightPaired && !hasTail)
                {
                    rig.valid = true;
                    rig.canBackstab = true;
                }
                return rig;
            }

            // Unarmed upright humanoids (Vivec, Dagoth Ur, Ash Vampires, Hircine Hunt Aspect,
            // Ash Ghouls, Ash Slaves/Zombies for backstab, Spriggans, TR Nocturnals, Herne/Morphoid).
            // Exclude hunched monsters, elementals/atronachs (upright >= 25 deg), giants (effHeight > 155),
            // and winged beasts.
            if (uprightDeg > 22.f || kneeBendDeg > 72.f || hasWing || effHeight < 88.f || effHeight > 155.f)
                return rig;

            if (combatSpecialsAllowed)
            {
                rig.valid = true;
                rig.canKick = true;
                rig.canGrab = !hasTail && effHeight >= 90.f && effHeight <= 150.f;
                rig.canBackstab = rig.canGrab;
            }
            else if (!hasTail && effHeight >= 90.f && effHeight <= 150.f)
            {
                rig.valid = true;
                rig.canBackstab = true;
            }
            return rig;
        }

        bool retargetCreatureAction(
            NpcAnimationClip& clip, const Animation::NodeMap& nodes, const CreatureSpecialRig& rig)
        {
            const auto& original = *clip.mKeyframes;
            const auto& tracks = original.mKeyframeControllers;
            const auto spine = tracks.find("Bip01 Spine");
            if (spine == tracks.end() || !tracks.contains("Bip01 Pelvis") || !tracks.contains("Bip01 L Thigh")
                || !tracks.contains("Bip01 R Thigh") || original.mTextKeys.getGroups().size() != 1)
                return false;
            const auto* spineSource = dynamic_cast<const NifOsg::KeyframeController*>(spine->second.get());
            if (!spineSource)
                return false;
            // Interpolators cache their last key. Never sample the shared resource.
            osg::ref_ptr<NifOsg::KeyframeController> spineParent;
            if (rig.thighOnPelvis)
                spineParent = osg::clone(spineSource, osg::CopyOp::SHALLOW_COPY);

            osg::ref_ptr<NifOsg::KeyframeController> neckParent;
            if (rig.clavicleOnSpine2)
            {
                const auto neck = tracks.find("Bip01 Neck");
                if (neck != tracks.end())
                    if (const auto* neckSource = dynamic_cast<const NifOsg::KeyframeController*>(neck->second.get()))
                        neckParent = osg::clone(neckSource, osg::CopyOp::SHALLOW_COPY);
            }

            auto result = std::make_shared<SceneUtil::KeyframeHolder>();
            result->mTextKeys = original.mTextKeys;
            auto& out = result->mKeyframeControllers;
            // Use canonical forward Bip01 orientation + target hip height so
            // turned bind poses do not skew kicks/grabs, and never animate
            // weapon/shield mounts that native KFs would not reset on exit.
            out["Bip01"] = new CreatureActionTrack(rig.bip01Canonical);
            if (!rig.extraNeck.empty())
                out[rig.extraNeck] = new CreatureActionTrack(rig.extraNeckFixed);

            for (const auto& [name, track] : tracks)
            {
                if (name == "Bip01" || name == "Shield Bone" || name == "Weapon Bone")
                    continue;
                const auto node = nodes.find(name);
                const auto* kf = dynamic_cast<const NifOsg::KeyframeController*>(track.get());
                if (!kf)
                    return false;
                if (node == nodes.end())
                {
                    if (name.find("Finger") != std::string::npos)
                        continue;
                    return false;
                }
                if (name == "Bip01 Pelvis")
                {
                    if (std::abs(rig.pelvisTransScale - 1.f) > 0.03f)
                        out[name] = new CreatureActionTrack(*kf, osg::Vec3f(), nullptr, rig.pelvisTransScale);
                    else
                        out[name] = track;
                }
                else
                {
                    const NifOsg::KeyframeController* fold = nullptr;
                    if (rig.thighOnPelvis && (name == "Bip01 L Thigh" || name == "Bip01 R Thigh"))
                        fold = spineParent.get();
                    else if (rig.clavicleOnSpine2 && (name == "Bip01 L Clavicle" || name == "Bip01 R Clavicle"))
                        fold = neckParent.get();
                    out[name] = new CreatureActionTrack(*kf, node->second->getMatrix().getTrans(), fold);
                }
            }
            clip.mKeyframes = std::move(result);
            return true;
        }
    }

    void Animation::loadCreatureSpecials(const std::string& model, Resource::ResourceSystem* resourceSystem,
        const ESM::Creature& base, bool hasWeaponSlot)
    {
        if (!Settings::game().mUseAdditionalAnimSources)
            return;
        const auto rig = classifyCreatureSpecialRig(getNodeMap(), mObjectRoot.get(), base, hasWeaponSlot);
        if (!rig.valid)
            return;

        SceneUtil::AnimBlendRules::ParseCache parsed;
        auto tryLoad = [&](const char* group, uint8_t cap, bool requireGuardKey = false) {
            const auto path = VFS::Path::toNormalized(std::string("animations/brutal_npc/") + group + ".kf");
            if (!resourceSystem->getVFS()->exists(path))
                return;
            if (requireGuardKey ? getTextKeyTime(std::string(group) + ": brutal guard hold") >= 0.f
                                : hasAnimation(group))
                return;
            NpcAnimationClip clip{ path, {}, {} };
            clip.load(*resourceSystem, parsed);
            if (clip.mKeyframes && clip.mKeyframes->mTextKeys.hasGroupStart(group)
                && retargetCreatureAction(clip, getNodeMap(), rig))
                addCreatureSpecial(clip, model, cap);
        };

        if (rig.canKick)
        {
            tryLoad("brutal_npc_kick", CreatureSpecial_Kick);
            tryLoad("brutal_npc_shove", CreatureSpecial_None);
            tryLoad("brutal_npc_shoulder_bash", CreatureSpecial_None);
            if (hasWeaponSlot)
                tryLoad("brutal_npc_shove_armed", CreatureSpecial_None);
        }
        if (rig.canJump)
            tryLoad("brutal_npc_attack_jump", CreatureSpecial_Jump);
        if (rig.canGrab)
            tryLoad("brutal_npc_grab", CreatureSpecial_Grab);
        if (rig.canBackstab)
            tryLoad("brutal_backstabbed", CreatureSpecial_None);
        if (rig.canGuard)
        {
            tryLoad("brutal_weapon_guard", CreatureSpecial_Guard, true);
            tryLoad("brutal_weapon_guard_2c", CreatureSpecial_Guard, true);
            tryLoad("brutal_weapon_guard_2w", CreatureSpecial_Guard, true);
            tryLoad("brutal_parrybroken", CreatureSpecial_Guard);
            if (rig.canBash)
                tryLoad("shield", CreatureSpecial_Guard, true);
        }
        if (rig.canBash)
            tryLoad("brutal_npc_bash", CreatureSpecial_Bash);
    }

    CreatureAnimation::CreatureAnimation(
        const MWWorld::Ptr& ptr, const std::string& model, Resource::ResourceSystem* resourceSystem, bool animated)
        : ActorAnimation(ptr, osg::ref_ptr<osg::Group>(ptr.getRefData().getBaseNode()), resourceSystem)
    {
        MWWorld::LiveCellRef<ESM::Creature>* ref = mPtr.get<ESM::Creature>();

        if (!model.empty())
        {
            setObjectRoot(model, false, false, true);

            const bool bipedal = (ref->mBase->mFlags & ESM::Creature::Bipedal) != 0;
            if (bipedal)
                addAnimSource(Settings::models().mXbaseanim.get(), model);

            if (animated)
                addAnimSource(model, model);

            if (animated || bipedal)
                loadCreatureSpecials(model, resourceSystem, *ref->mBase, false);
        }
    }

    CreatureWeaponAnimation::CreatureWeaponAnimation(
        const MWWorld::Ptr& ptr, const std::string& model, Resource::ResourceSystem* resourceSystem, bool animated)
        : WeaponActorAnimation(ptr, osg::ref_ptr<osg::Group>(ptr.getRefData().getBaseNode()), resourceSystem)
        , mShowWeapons(false)
        , mShowCarriedLeft(false)
        , mWeaponAnimationTime(std::make_shared<WeaponAnimationTime>(this))
    {
        MWWorld::LiveCellRef<ESM::Creature>* ref = mPtr.get<ESM::Creature>();

        if (!model.empty())
        {
            setObjectRoot(model, true, false, true);

            const bool bipedal = (ref->mBase->mFlags & ESM::Creature::Bipedal) != 0;
            if (bipedal)
                addAnimSource(Settings::models().mXbaseanim.get(), model);

            if (animated)
                addAnimSource(model, model);

            // Establish compatibility once in bind pose. The player can change
            // the animation setting later, when the joint transforms have moved.
            if (Settings::game().mUseAdditionalAnimSources && ref->mBase->mData.mHealth > 0
                && bipedal && !(ref->mBase->mFlags & ESM::Creature::Flies) && hasHumanoidRig())
            {
                mNpcPairedModel = model;
                const auto backstabPath = VFS::Path::toNormalized("animations/brutal_npc/brutal_backstabbed.kf");
                if (resourceSystem->getVFS()->exists(backstabPath))
                    addSingleAnimSource(backstabPath, model);
            }
            else if (animated || bipedal)
                loadCreatureSpecials(model, resourceSystem, *ref->mBase, true);

            equipmentChanged();
        }
    }

    CreatureWeaponAnimation::~CreatureWeaponAnimation()
    {
        clearNpcGuardPose();
        clearNpcTwoHandGuardPose();
    }

    void CreatureWeaponAnimation::removeFromScene()
    {
        mAmmunition.reset();
        mWeapon.reset();
        mShield.reset();
        WeaponActorAnimation::removeFromScene();
    }

    void CreatureWeaponAnimation::restoreTransientPose()
    {
        restoreNpcGuardPose();
        restoreNpcTwoHandGuardPose();
        ActorAnimation::restoreTransientPose();
    }

    bool CreatureWeaponAnimation::hasHumanoidRig() const
    {
        // The biped flag grants access to xbase_anim. Its names alone do not
        // guarantee the joint layout or lever lengths used by the paired IK.
        // Compare local lengths before any controllers run, independent of the
        // creature record's scale and its initial stance.
        const auto& nodes = getNodeMap();
        const auto link = [&](std::string_view joint, std::string_view parent, float length, float tolerance) {
            const auto it = nodes.find(joint);
            const auto up = nodes.find(parent);
            if (it == nodes.end() || up == nodes.end() || it->second->getNumParents() != 1
                || it->second->getParent(0) != up->second.get())
                return false;
            return std::abs(it->second->getMatrix().getTrans().length() - length) <= tolerance;
        };
        // Digitigrade rigs need their own idle/footwork. Non-flying decorative wings
        // on exact xbase_anim rigs (e.g. TR Dark Seducer) are allowed since caller
        // already rejects ESM::Creature::Flies.
        const bool hasShieldBone = link("Shield Bone", "Bip01 L Hand", 5.2f, 1.f)
            || link("Shield Bone", "Bip01 L Forearm", 12.f, 6.f);
        if (hasNode("Bip01 Tail")
            || !link("Bip01 Pelvis", "Bip01", 0.f, 2.f)
            || !link("Bip01 Spine", "Bip01 Pelvis", 7.6f, .8f)
            || !link("Bip01 Spine1", "Bip01 Spine", 8.4f, .8f)
            || !link("Bip01 Spine2", "Bip01 Spine1", 11.5f, 1.f)
            || !link("Bip01 Neck", "Bip01 Spine2", 10.4f, 1.f)
            || !link("Bip01 Head", "Bip01 Neck", 5.f, .8f)
            || !link("Weapon Bone", "Bip01 R Hand", 6.7f, 1.f)
            || !hasShieldBone)
            return false;
        for (const std::string side : { "Bip01 L ", "Bip01 R " })
        {
            if (!link(side + "Clavicle", "Bip01 Neck", 2.3f, .6f)
                || !link(side + "UpperArm", side + "Clavicle", 9.6f, .8f)
                || !link(side + "Forearm", side + "UpperArm", 18.f, .9f)
                || !link(side + "Hand", side + "Forearm", 16.9f, .9f)
                || !link(side + "Thigh", "Bip01 Spine", 10.2f, 1.f)
                || !link(side + "Calf", side + "Thigh", 32.45f, 1.f)
                || !link(side + "Foot", side + "Calf", 37.36f, 1.f))
                return false;
        }
        return true;
    }

    bool CreatureWeaponAnimation::skipAdditionalAnimation(const VFS::Path::Normalized& kf) const
    {
        const auto path = kf.value();
        if (path.starts_with("animations/brutal_paired/"))
            return path.find("/beast/") != std::string_view::npos || path.find("/wounded/") != std::string_view::npos;
        if (!path.starts_with("animations/brutal_npc/"))
            return false;
        // Leave unarmed motion, casting, death and scripted scenes native.
        const auto clip = kf.filename().value();
        return !(clip == "weapononehand.kf" || clip == "shield.kf" || clip.ends_with("1h.kf")
            || clip.starts_with("brutal_npc_attack_") || clip.starts_with("brutal_npc_dodge")
            || clip == "brutal_npc_bash.kf" || clip == "brutal_npc_block_attack.kf"
            || clip == "brutal_npc_shove.kf" || clip == "brutal_npc_shove_armed.kf"
            || clip == "brutal_npc_shoulder_bash.kf"
            || clip == "brutal_npc_kick.kf" || clip == "brutal_weapon_guard.kf"
            || clip.starts_with("hit") || clip.starts_with("brutal_hit")
            || clip.starts_with("brutal_push_") || clip.starts_with("brutal_parrybroken"));
    }

    void CreatureWeaponAnimation::equipmentChanged()
    {
        updateMeleeSelection();
        updateParts();
    }

    void CreatureWeaponAnimation::reloadBrutalAnimations()
    {
        // Keep the creature's own clips, skin, cuts and ragdoll. Only the
        // equipment-specific layers change when switching animation packs.
        const bool wasMelee = mCreatureMelee;
        updateMeleeSelection();
        if (wasMelee == mCreatureMelee || isRagdollPose())
            return;
        updateParts();
        MWBase::Environment::get().getMechanicsManager()->forceStateUpdate(mPtr);
    }

    void CreatureWeaponAnimation::updateMeleeSelection()
    {
        if (mNpcPairedModel.empty())
            return;
        clearNpcGuardPose();
        clearNpcTwoHandGuardPose();
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const auto* type = right != inv.end() && right->getType() == ESM::Weapon::sRecordId
            ? MWMechanics::getWeaponType(right->get<ESM::Weapon>()->mBase->mData.mType)
            : nullptr;
        const auto& game = Settings::game();
        const bool wasMelee = mCreatureMelee;
        mCreatureMelee = game.mBrutalEnabled && !game.mBrutalClassicNpcAnimations && type
            && type->mWeaponClass == ESM::WeaponType::Melee;
        // The paired imports are self-contained. Load only the set this
        // creature uses and require its guard and attack keys together.
        if (mCreatureMelee && (type->mFlags & ESM::WeaponType::TwoHanded))
        {
            updateNpcPairedFamily();
            const auto* guard = type->mShortGroup == "2w" ? "brutal_weapon_guard_2w" : "brutal_weapon_guard_2c";
            mCreatureMelee = hasNpcPairedGroup(type->mLongGroup) && hasNpcPairedGroup(guard)
                && hasNpcPairedGroup("brutal_npc_weapon_check");
        }
        else if (mCreatureMelee)
        {
            if (!mOneHandClipsLoaded)
            {
                loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_npc.nif"), mNpcPairedModel);
                mOneHandClipsLoaded = true;
            }
            selectNpcMeleeFamily({}, mNpcPairedModel);
            mCreatureMelee = mNpcMeleeGroups.contains("brutal_npc_attack_fast")
                && mNpcMeleeGroups.contains("brutal_weapon_guard");
        }
        if (!mCreatureMelee)
            selectNpcMeleeFamily({}, mNpcPairedModel);
        if (wasMelee != mCreatureMelee)
        {
            mAnimVelocities.clear();
            mSupportedDirections.clear();
        }
    }

    osg::Node* CreatureWeaponAnimation::getPartNode(ESM::PartReferenceType part) const
    {
        if (part == ESM::PRT_Weapon && mWeapon)
            return mWeapon->getNode().get();
        if (part == ESM::PRT_Shield && mShield)
            return mShield->getNode().get();
        return nullptr;
    }

    int CreatureWeaponAnimation::getPartForNodePath(const osg::NodePath& path) const
    {
        if (mCreatureMelee || hasCreatureSpecialCap(CreatureSpecial_Guard))
            for (auto part : { ESM::PRT_Weapon, ESM::PRT_Shield })
                if (const auto* item = getPartNode(part); item && std::find(path.begin(), path.end(), item) != path.end())
                    return part;
        return -1;
    }

    void CreatureWeaponAnimation::showWeapons(bool showWeapon)
    {
        if (showWeapon != mShowWeapons)
        {
            mShowWeapons = showWeapon;
            updateParts();
        }
    }

    void CreatureWeaponAnimation::showCarriedLeft(bool show)
    {
        if (show != mShowCarriedLeft)
        {
            mShowCarriedLeft = show;
            updateParts();
        }
    }

    void CreatureWeaponAnimation::updateParts()
    {
        mAmmunition.reset();
        mWeapon.reset();
        mShield.reset();
        mWeaponModel.clear();
        mShieldModel.clear();

        updateHolsteredWeapon(!mShowWeapons);
        updateQuiver();
        updateHolsteredShield(mShowCarriedLeft);

        if (mShowWeapons)
            updatePart(mWeapon, MWWorld::InventoryStore::Slot_CarriedRight);
        if (mShowCarriedLeft)
            updatePart(mShield, MWWorld::InventoryStore::Slot_CarriedLeft);
    }

    void CreatureWeaponAnimation::updatePart(PartHolderPtr& scene, int slot)
    {
        if (!mObjectRoot)
            return;

        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator it = inv.getSlot(slot);

        if (it == inv.end())
        {
            scene.reset();
            return;
        }
        MWWorld::ConstPtr item = *it;

        std::string_view bonename;
        VFS::Path::Normalized itemModel = item.getClass().getCorrectedModel(item);
        if (slot == MWWorld::InventoryStore::Slot_CarriedRight)
        {
            if (item.getType() == ESM::Weapon::sRecordId)
            {
                const ESM::RefId type = item.get<ESM::Weapon>()->mBase->mData.mType;
                bonename = MWMechanics::getWeaponType(type)->mAttachBone;
                if (bonename != "Weapon Bone")
                {
                    const NodeMap& nodeMap = getNodeMap();
                    NodeMap::const_iterator found = nodeMap.find(bonename);
                    if (found == nodeMap.end())
                        bonename = "Weapon Bone";
                }
            }
            else
                bonename = "Weapon Bone";
        }
        else
        {
            bonename = "Shield Bone";
            if (item.getType() == ESM::Armor::sRecordId)
            {
                itemModel = getShieldMesh(item, false);
            }
        }

        try
        {
            osg::ref_ptr<osg::Node> attached
                = attach(itemModel, bonename, bonename, item.getType() == ESM::Light::sRecordId);

            if (mCreatureMelee && hasNpcPairedFamily() && bonename == "Weapon Bone")
                fitMeleeHandle(attached, itemModel, bonename, Grip::PairedNpc);

            scene = std::make_unique<PartHolder>(attached, itemModel);
            if (slot == MWWorld::InventoryStore::Slot_CarriedRight)
                mWeaponModel = itemModel;
            else if (slot == MWWorld::InventoryStore::Slot_CarriedLeft)
            {
                mShieldModel = itemModel;
                if (!mNpcPairedModel.empty() && item.getType() == ESM::Armor::sRecordId)
                    restoreShieldProjectiles(item, attached->asGroup());
            }

            if (!item.getClass().getEnchantment(item).empty())
                registerEquipmentGlow(
                    SceneUtil::addEnchantedGlow(attached, mResourceSystem, item.getClass().getEnchantmentColor(item)));

            // Crossbows start out with a bolt attached
            // FIXME: code duplicated from NpcAnimation
            if (slot == MWWorld::InventoryStore::Slot_CarriedRight)
            {
                if (item.getType() == ESM::Weapon::sRecordId
                    && item.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::MarksmanCrossbow)
                {
                    const ESM::WeaponType* weaponInfo = MWMechanics::getWeaponType(ESM::WeaponType::MarksmanCrossbow);
                    MWWorld::ConstContainerStoreIterator ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
                    if (ammo != inv.end() && ammo->getType() == ESM::Weapon::sRecordId
                        && ammo->get<ESM::Weapon>()->mBase->mData.mType == weaponInfo->mAmmoType)
                        attachArrow();
                    else
                        mAmmunition.reset();
                }
                else
                    mAmmunition.reset();
            }

            std::shared_ptr<SceneUtil::ControllerSource> source;

            if (slot == MWWorld::InventoryStore::Slot_CarriedRight)
                source = mWeaponAnimationTime;
            else
                source = mAnimationTimePtr[0];

            SceneUtil::AssignControllerSourcesVisitor assignVisitor(std::move(source));
            attached->accept(assignVisitor);

            if (item.getType() == ESM::Light::sRecordId)
                if (osg::Group* group = scene->getNode()->asGroup())
                    addExtraLight(group, SceneUtil::LightCommon(*item.get<ESM::Light>()->mBase));
        }
        catch (std::exception& e)
        {
            Log(Debug::Error) << "Can not add creature part: " << e.what();
        }
    }

    bool CreatureWeaponAnimation::isArrowAttached() const
    {
        return mAmmunition != nullptr;
    }

    void CreatureWeaponAnimation::detachArrow()
    {
        WeaponAnimation::detachArrow(mPtr);
        updateQuiver();
    }

    void CreatureWeaponAnimation::attachArrow()
    {
        WeaponAnimation::attachArrow(mPtr);

        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
        if (ammo != inv.end() && !ammo->getClass().getEnchantment(*ammo).empty())
        {
            osg::Group* bone = getArrowBone();
            if (bone != nullptr && bone->getNumChildren())
                SceneUtil::addEnchantedGlow(
                    bone->getChild(0), mResourceSystem, ammo->getClass().getEnchantmentColor(*ammo));
        }

        updateQuiver();
    }

    void CreatureWeaponAnimation::releaseArrow(float attackStrength, float attackWindUp)
    {
        WeaponAnimation::releaseArrow(mPtr, attackStrength, attackWindUp);
        updateQuiver();
    }

    osg::Group* CreatureWeaponAnimation::getArrowBone()
    {
        if (!mWeapon)
            return nullptr;

        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return nullptr;

        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (weapon == inv.end() || weapon->getType() != ESM::Weapon::sRecordId)
            return nullptr;

        const ESM::RefId type = weapon->get<ESM::Weapon>()->mBase->mData.mType;
        const ESM::RefId ammoType = MWMechanics::getWeaponType(type)->mAmmoType;
        if (ammoType.empty())
            return nullptr;

        // Try to find and attachment bone in actor's skeleton, otherwise fall back to the ArrowBone in weapon's mesh
        osg::Group* bone = getBoneByName(MWMechanics::getWeaponType(ammoType)->mAttachBone);
        if (bone == nullptr)
        {
            SceneUtil::FindByNameVisitor findVisitor("ArrowBone");
            mWeapon->getNode()->accept(findVisitor);
            bone = findVisitor.mFoundNode;
        }
        return bone;
    }

    osg::Node* CreatureWeaponAnimation::getWeaponNode()
    {
        return mWeapon ? mWeapon->getNode().get() : nullptr;
    }

    Resource::ResourceSystem* CreatureWeaponAnimation::getResourceSystem()
    {
        return mResourceSystem;
    }

    void CreatureWeaponAnimation::addControllers()
    {
        Animation::addControllers();
        if (mObjectRoot)
        {
            std::lock_guard<std::mutex> lock(mNodeMapMutex);
            WeaponAnimation::addControllers(mNodeMap, mActiveControllers, mObjectRoot.get());
        }
    }

    osg::Vec3f CreatureWeaponAnimation::runAnimation(float duration)
    {
        osg::Vec3f ret = ActorAnimation::runAnimation(duration);
        if (mCreatureMelee || hasCreatureSpecialCap(CreatureSpecial_Guard))
        {
            updateNpcGuardPose(duration);
            updateNpcTwoHandGuardPose(duration);
        }

        WeaponAnimation::configureControllers(mPtr.getRefData().getPosition().rot[0] + getBodyPitchRadians());

        return ret;
    }

    std::shared_ptr<const ESM::ReleasedEquipmentState> CreatureWeaponAnimation::captureReleasedEquipment(int slot,
        const osg::Matrixf& itemRoot, float mass, float& maxWorldVertexError) const
    {
        const bool ammunition = slot == MWWorld::InventoryStore::Slot_Ammunition;
        const bool left = slot == MWWorld::InventoryStore::Slot_CarriedLeft;
        if ((!left && !ammunition && slot != MWWorld::InventoryStore::Slot_CarriedRight)
            || !(left ? mShowCarriedLeft : mShowWeapons))
            return {};
        const auto* root = ammunition ? mAmmunition.get() : (left ? mShield.get() : mWeapon.get());
        const auto& model = left ? mShieldModel : mWeaponModel;
        if (!root || (!ammunition && model.empty()))
            return {};
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto item = inventory.getSlot(slot);
        if (item == inventory.end())
            return {};
        auto saved = std::make_shared<ESM::ReleasedEquipmentState>();
        if (ammunition)
            saved->mModel = item->getClass().getCorrectedModel(*item).value();
        else
            saved->mModel = model.value();
        saved->mMass = mass;
        const std::function<std::optional<osg::Matrixd>(std::string_view)> bones
            = [&](std::string_view name) -> std::optional<osg::Matrixd> {
            const auto found = getNodeMap().find(std::string(name));
            if (found == getNodeMap().end())
                return {};
            return SceneUtil::computeLocalToWorldUnmasked(
                releasedEquipmentPath(found->second, mPtr.getRefData().getBaseNode()));
        };
        ReleasedEquipmentCapture capture(*saved, root->getNode(),
            !ammunition && mAmmunition ? mAmmunition->getNode().get() : nullptr, itemRoot, bones,
            mPtr.getRefData().getBaseNode(),
            item->getType() == ESM::Light::sRecordId || item->getType() == ESM::Weapon::sRecordId);
        capture.snapshot();
        maxWorldVertexError = capture.maxWorldVertexError;
        if (!saved->valid())
            throw std::runtime_error("Equipped item capture descriptor is invalid");
        if (!std::isfinite(maxWorldVertexError) || maxWorldVertexError > .001f)
            throw std::runtime_error("Equipped item continuity error " + std::to_string(maxWorldVertexError)
                + " exceeds 0.001 world units");
        return saved;
    }

    osg::Matrixf CreatureWeaponAnimation::getShieldReleaseTransform(const osg::Matrixf& releasedRoot) const
    {
        if (!mShield)
            return {};
        return SceneUtil::computeLocalToWorldUnmasked(releasedEquipmentPath(mShield->getNode(), mPtr.getRefData().getBaseNode()))
            * osg::Matrixd::inverse(osg::Matrixd(releasedRoot));
    }

    bool CreatureWeaponAnimation::getReleasedEquipmentOwnerIsLeft(int slot) const
    {
        const PartHolder* part = slot == MWWorld::InventoryStore::Slot_Ammunition ? mAmmunition.get()
            : (slot == MWWorld::InventoryStore::Slot_CarriedLeft ? mShield.get() : mWeapon.get());
        if (part)
        {
            const auto path = releasedEquipmentPath(part->getNode(), mPtr.getRefData().getBaseNode());
            for (auto node = path.rbegin(); node != path.rend(); ++node)
            {
                if (Misc::StringUtils::ciEqual((*node)->getName(), "Bip01 L Forearm")
                    || Misc::StringUtils::ciEqual((*node)->getName(), "Bip01 L Hand")
                    || Misc::StringUtils::ciEqual((*node)->getName(), "Shield Bone"))
                    return true;
                if (Misc::StringUtils::ciEqual((*node)->getName(), "Bip01 R Forearm")
                    || Misc::StringUtils::ciEqual((*node)->getName(), "Bip01 R Hand")
                    || Misc::StringUtils::ciEqual((*node)->getName(), "Weapon Bone"))
                    return false;
            }
        }
        return slot == MWWorld::InventoryStore::Slot_CarriedLeft;
    }

    std::vector<const osg::Node*> CreatureWeaponAnimation::getDismembermentExcludedRoots() const
    {
        auto roots = ActorAnimation::getDismembermentExcludedRoots();
        if (mWeapon)
            roots.push_back(mWeapon->getNode().get());
        if (mShield)
            roots.push_back(mShield->getNode().get());
        if (mAmmunition)
            roots.push_back(mAmmunition->getNode().get());
        return roots;
    }

}
