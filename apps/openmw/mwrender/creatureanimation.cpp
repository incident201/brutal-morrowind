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
        // The Tribunal warrior and xbase_anim share axes, but not link lengths
        // or hip parents. Retarget before blending, on private controller copies.
        class CreatureActionTrack final : public NifOsg::KeyframeController
        {
            osg::Vec3f mOffset;
            osg::ref_ptr<const NifOsg::KeyframeController> mSpine;
            std::optional<osg::Quat> mRoot;

        public:
            CreatureActionTrack() = default;
            explicit CreatureActionTrack(const osg::Matrixf& root)
                : mOffset(root.getTrans())
                , mRoot(root.getRotate())
            {
            }
            CreatureActionTrack(const NifOsg::KeyframeController& track, const osg::Vec3f& offset,
                const NifOsg::KeyframeController* spine)
                : NifOsg::KeyframeController(track, osg::CopyOp::SHALLOW_COPY)
                , mOffset(offset)
                , mSpine(spine)
            {
            }
            CreatureActionTrack(const CreatureActionTrack& other, const osg::CopyOp& op)
                : osg::Object(other, op)
                , NifOsg::KeyframeController(other, op)
                , mOffset(other.mOffset)
                , mSpine(other.mSpine)
                , mRoot(other.mRoot)
            {
            }
            META_Object(MWRender, CreatureActionTrack)

            osg::Vec3f getTranslation(float) const override { return mOffset; }

            KfTransform getCurrentTransformation(osg::NodeVisitor* nv) override
            {
                if (!hasInput())
                    return {};
                if (mRoot)
                    return { mOffset, mRoot, {} };
                const float t = getInputValue(nv);
                auto pose = sampleTransformation(t);
                pose.mTranslation = mOffset;
                // OSG composes child first. Thighs attach directly to the
                // pelvis here, so fold the missing spine link into each thigh.
                if (mSpine && pose.mRotation)
                    if (const auto spine = mSpine->sampleTransformation(t).mRotation)
                        pose.mRotation = *pose.mRotation * *spine;
                return pose;
            }
        };

        bool retargetCreatureAction(NpcAnimationClip& clip, const Animation::NodeMap& nodes)
        {
            const auto& original = *clip.mKeyframes;
            const auto& tracks = original.mKeyframeControllers;
            const auto spine = tracks.find("Bip01 Spine");
            if (spine == tracks.end() || !tracks.contains("Bip01 Pelvis") || !tracks.contains("Bip01 L Thigh")
                || !tracks.contains("Bip01 R Thigh") || original.mTextKeys.getGroups().size() != 1)
                return false;
            const auto* source = dynamic_cast<const NifOsg::KeyframeController*>(spine->second.get());
            if (!source)
                return false;
            // Interpolators cache their last key. Never sample the shared resource.
            osg::ref_ptr<NifOsg::KeyframeController> parent = osg::clone(source, osg::CopyOp::SHALLOW_COPY);
            auto result = std::make_shared<SceneUtil::KeyframeHolder>();
            result->mTextKeys = original.mTextKeys;
            auto& out = result->mKeyframeControllers;
            // The pelvis supplies vertical movement. Do not retain the root
            // tilt from the last native running frame, or animate the sword
            // mount which the native KF would never reset on exit.
            out["Bip01"] = new CreatureActionTrack(nodes.at("bip01")->getMatrix());
            for (const auto& [name, track] : tracks)
            {
                if (name == "Bip01" || name == "Shield Bone" || name == "Weapon Bone")
                    continue;
                const auto node = nodes.find(name);
                const auto* kf = dynamic_cast<const NifOsg::KeyframeController*>(track.get());
                if (node == nodes.end() || !kf)
                    return false;
                if (name == "Bip01 Pelvis")
                    out[name] = track;
                else
                {
                    const bool hip = name == "Bip01 L Thigh" || name == "Bip01 R Thigh";
                    out[name] = new CreatureActionTrack(*kf, node->second->getMatrix().getTrans(),
                        hip ? parent.get() : nullptr);
                }
            }
            clip.mKeyframes = std::move(result);
            return true;
        }

        bool hasWarriorRig(const Animation::NodeMap& nodes)
        {
            const auto link = [&](std::string_view name, std::string_view parent) {
                const auto it = nodes.find(name);
                const auto up = nodes.find(parent);
                return it != nodes.end() && up != nodes.end() && it->second->getNumParents() == 1
                    && it->second->getParent(0) == up->second.get();
            };
            return link("Bip01 Pelvis", "Bip01") && link("Bip01 Spine", "Bip01 Pelvis")
                && link("Bip01 L Thigh", "Bip01 Pelvis") && link("Bip01 R Thigh", "Bip01 Pelvis")
                && link("Weapon Bone", "Bip01 R Hand") && link("Bip01 L Hand", "Bip01 L Forearm");
        }
    }

    CreatureAnimation::CreatureAnimation(
        const MWWorld::Ptr& ptr, const std::string& model, Resource::ResourceSystem* resourceSystem, bool animated)
        : ActorAnimation(ptr, osg::ref_ptr<osg::Group>(ptr.getRefData().getBaseNode()), resourceSystem)
    {
        MWWorld::LiveCellRef<ESM::Creature>* ref = mPtr.get<ESM::Creature>();

        if (!model.empty())
        {
            setObjectRoot(model, false, false, true);

            if ((ref->mBase->mFlags & ESM::Creature::Bipedal))
                addAnimSource(Settings::models().mXbaseanim.get(), model);

            if (animated)
                addAnimSource(model, model);
        }
    }

    CreatureWeaponAnimation::CreatureWeaponAnimation(
        const MWWorld::Ptr& ptr, const std::string& model, Resource::ResourceSystem* resourceSystem, bool animated)
        : WeaponActorAnimation(ptr, osg::ref_ptr<osg::Group>(ptr.getRefData().getBaseNode()), resourceSystem)
        , mShowWeapons(false)
        , mShowCarriedLeft(false)
    {
        MWWorld::LiveCellRef<ESM::Creature>* ref = mPtr.get<ESM::Creature>();

        if (!model.empty())
        {
            setObjectRoot(model, true, false, true);

            if ((ref->mBase->mFlags & ESM::Creature::Bipedal))
                addAnimSource(Settings::models().mXbaseanim.get(), model);

            if (animated)
                addAnimSource(model, model);

            // Establish compatibility once in bind pose. The player can change
            // the animation setting later, when the joint transforms have moved.
            if (Settings::game().mUseAdditionalAnimSources && ref->mBase->mData.mHealth > 0
                && (ref->mBase->mFlags & ESM::Creature::Bipedal)
                && !(ref->mBase->mFlags & ESM::Creature::Flies) && hasHumanoidRig())
                mNpcPairedModel = model;
            else if (animated && Settings::game().mUseAdditionalAnimSources
                && model == "meshes/r/xalmelexia_warrior.nif" && hasWarriorRig(getNodeMap()))
            {
                SceneUtil::AnimBlendRules::ParseCache parsed;
                for (const char* group : { "brutal_npc_attack_jump", "brutal_npc_kick", "brutal_npc_grab",
                         "brutal_weapon_guard", "brutal_parrybroken" })
                {
                    const auto path = VFS::Path::toNormalized(std::string("animations/brutal_npc/") + group + ".kf");
                    if (!resourceSystem->getVFS()->exists(path) || hasAnimation(group))
                        continue;
                    NpcAnimationClip clip{ path, {}, {} };
                    clip.load(*resourceSystem, parsed);
                    if (clip.mKeyframes && clip.mKeyframes->mTextKeys.hasGroupStart(group) && retargetCreatureAction(clip, getNodeMap()))
                        addCreatureSpecial(clip, model);
                }
            }

            equipmentChanged();
        }

        mWeaponAnimationTime = std::make_shared<WeaponAnimationTime>(this);
    }

    CreatureWeaponAnimation::~CreatureWeaponAnimation()
    {
        clearNpcGuardPose();
        clearNpcTwoHandGuardPose();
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
        // Digitigrade and winged creatures need their own idle/footwork.
        if (hasNode("Bip01 Tail")
            || std::ranges::any_of(nodes, [](const auto& node) {
                   return Misc::StringUtils::ciStartsWith(node.first, "Bip01 L Wing")
                       || Misc::StringUtils::ciStartsWith(node.first, "Bip01 R Wing");
               })
            || !link("Bip01 Pelvis", "Bip01", 0.f, 2.f)
            || !link("Bip01 Spine", "Bip01 Pelvis", 7.6f, .8f)
            || !link("Bip01 Spine1", "Bip01 Spine", 8.4f, .8f)
            || !link("Bip01 Spine2", "Bip01 Spine1", 11.5f, 1.f)
            || !link("Bip01 Neck", "Bip01 Spine2", 10.4f, 1.f)
            || !link("Bip01 Head", "Bip01 Neck", 5.f, .8f)
            || !link("Weapon Bone", "Bip01 R Hand", 6.7f, 1.f)
            || !link("Shield Bone", "Bip01 L Hand", 5.2f, 1.f))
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
        if (mCreatureMelee || mCreatureSpecials)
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
                mGlowUpdater
                    = SceneUtil::addEnchantedGlow(attached, mResourceSystem, item.getClass().getEnchantmentColor(item));

            // Crossbows start out with a bolt attached
            // FIXME: code duplicated from NpcAnimation
            if (slot == MWWorld::InventoryStore::Slot_CarriedRight && item.getType() == ESM::Weapon::sRecordId
                && item.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::MarksmanCrossbow)
            {
                const ESM::WeaponType* weaponInfo = MWMechanics::getWeaponType(ESM::WeaponType::MarksmanCrossbow);
                MWWorld::ConstContainerStoreIterator ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
                if (ammo != inv.end() && ammo->get<ESM::Weapon>()->mBase->mData.mType == weaponInfo->mAmmoType)
                    attachArrow();
                else
                    mAmmunition.reset();
            }
            else
                mAmmunition.reset();

            std::shared_ptr<SceneUtil::ControllerSource> source;

            if (slot == MWWorld::InventoryStore::Slot_CarriedRight)
                source = mWeaponAnimationTime;
            else
                source = mAnimationTimePtr[0];

            SceneUtil::AssignControllerSourcesVisitor assignVisitor(std::move(source));
            attached->accept(assignVisitor);

            if (item.getType() == ESM::Light::sRecordId)
                addExtraLight(scene->getNode()->asGroup(), SceneUtil::LightCommon(*item.get<ESM::Light>()->mBase));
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
            WeaponAnimation::addControllers(mNodeMap, mActiveControllers, mObjectRoot.get());
    }

    osg::Vec3f CreatureWeaponAnimation::runAnimation(float duration)
    {
        osg::Vec3f ret = ActorAnimation::runAnimation(duration);
        if (mCreatureMelee || mCreatureSpecials)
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
