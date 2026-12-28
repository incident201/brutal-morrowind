#include "actoranimation.hpp"

#include <components/sceneutil/skeleton.hpp>

#include <bit>

#include <components/nifosg/controller.hpp>
#include <components/nifosg/nifloader.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <tuple>
#include <unordered_map>
#include <utility>

#include <osg/BlendFunc>
#include <osg/Camera>
#include <osg/Group>
#include <components/sceneutil/material.hpp>
#include <osg/MatrixTransform>
#include <osg/Node>
#include <osg/Texture2D>
#include <osg/Uniform>
#include <osg/Vec4f>
#include <osgUtil/CullVisitor>
#include <osgUtil/IncrementalCompileOperation>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadbody.hpp>
#include <components/esm3/loadcell.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/loadrace.hpp>

#include <components/resource/imagemanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>

#include <components/sceneutil/attach.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/lightcommon.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/lightutil.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/texturetype.hpp>
#include <components/sceneutil/util.hpp>
#include <components/sceneutil/visitor.hpp>

#include <components/misc/resourcehelpers.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/strings/lower.hpp>

#include <components/settings/values.hpp>

#include <components/vfs/manager.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/drawstate.hpp"
#include "../mwmechanics/npcstats.hpp"
#include "../mwmechanics/weapontype.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwphysics/ragdoll.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/ptr.hpp"

#include "actorutil.hpp"
#include "decapitation.hpp"
#include "decapitationplane.hpp"
#include "cutplane.hpp"
#include "limbsevering.hpp"
#include "vismask.hpp"

namespace MWRender
{

    ActorAnimation::ActorAnimation(
        const MWWorld::Ptr& ptr, osg::ref_ptr<osg::Group> parentNode, Resource::ResourceSystem* resourceSystem)
        : Animation(ptr, std::move(parentNode), resourceSystem)
    {
        MWWorld::ContainerStore& store = mPtr.getClass().getContainerStore(mPtr);

        for (MWWorld::ConstContainerStoreIterator iter = store.cbegin(MWWorld::ContainerStore::Type_Light);
             iter != store.cend(); ++iter)
        {
            const ESM::Light* light = iter->get<ESM::Light>()->mBase;
            if (!(light->mData.mFlags & ESM::Light::Carry))
            {
                addHiddenItemLight(*iter, light);
            }
        }

        // Make sure we cleaned object from effects, just in cast if we re-use node
        removeEffects();
    }

    ActorAnimation::~ActorAnimation()
    {
        removeFromSceneImpl();
    }

    PartHolderPtr ActorAnimation::attachMesh(
        VFS::Path::NormalizedView model, std::string_view bonename, const osg::Vec4f* glowColor)
    {
        osg::Group* parent = getBoneByName(bonename);
        if (!parent)
            return nullptr;

        osg::ref_ptr<osg::Node> instance = mResourceSystem->getSceneManager()->getInstance(model, parent);

        const NodeMap& nodeMap = getNodeMap();
        NodeMap::const_iterator found = nodeMap.find(bonename);
        if (found == nodeMap.end())
            return {};

        if (glowColor != nullptr)
            registerEquipmentGlow(SceneUtil::addEnchantedGlow(instance, mResourceSystem, *glowColor));

        return std::make_unique<PartHolder>(instance, model);
    }

    osg::ref_ptr<osg::Node> ActorAnimation::attach(VFS::Path::NormalizedView model, std::string_view bonename,
        std::string_view bonefilter, bool isLight, bool allowLeftMirror)
    {
        osg::ref_ptr<const osg::Node> templateNode = mResourceSystem->getSceneManager()->getTemplate(model);

        const NodeMap& nodeMap = getNodeMap();
        auto found = nodeMap.find(bonename);
        if (found == nodeMap.end())
            throw std::runtime_error("Can't find attachment node " + std::string{ bonename });
        if (isLight)
        {
            osg::Quat rotation(osg::DegreesToRadians(-90.f), osg::Vec3f(1, 0, 0));
            return SceneUtil::attach(templateNode, mObjectRoot, bonefilter, found->second,
                mResourceSystem->getSceneManager(), &rotation, allowLeftMirror);
        }
        return SceneUtil::attach(std::move(templateNode), mObjectRoot, bonefilter, found->second,
            mResourceSystem->getSceneManager(), nullptr, allowLeftMirror);
    }

    VFS::Path::Normalized ActorAnimation::getShieldMesh(const MWWorld::ConstPtr& shield, bool female) const
    {
        const ESM::Armor* armor = shield.get<ESM::Armor>()->mBase;
        const std::vector<ESM::PartReference>& bodyparts = armor->mParts.mParts;
        // Try to recover the body part model, use ground model as a fallback otherwise.
        if (!bodyparts.empty())
        {
            const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
            const MWWorld::Store<ESM::BodyPart>& partStore = store.get<ESM::BodyPart>();
            for (const auto& part : bodyparts)
            {
                if (part.mPart != ESM::PRT_Shield)
                    continue;

                const ESM::RefId* bodypartName = nullptr;
                if (female && !part.mFemale.empty())
                    bodypartName = &part.mFemale;
                else if (!part.mMale.empty())
                    bodypartName = &part.mMale;

                if (bodypartName && !bodypartName->empty())
                {
                    const ESM::BodyPart* bodypart = partStore.search(*bodypartName);
                    if (bodypart == nullptr || bodypart->mData.mType != ESM::BodyPart::MT_Armor)
                        return VFS::Path::Normalized();
                    if (!bodypart->mModel.getNormalized().empty())
                        return Misc::ResourceHelpers::correctMeshPath(bodypart->mModel.getNormalized());
                }
            }
        }
        return shield.getClass().getCorrectedModel(shield);
    }

    std::string ActorAnimation::getSheathedShieldMesh(const MWWorld::ConstPtr& shield) const
    {
        std::string mesh = getShieldMesh(shield, false);

        if (mesh.empty())
            return mesh;

        const VFS::Path::Normalized holsteredName(addSuffixBeforeExtension(mesh, "_sh"));
        if (mResourceSystem->getVFS()->exists(holsteredName))
        {
            osg::ref_ptr<osg::Node> shieldTemplate = mResourceSystem->getSceneManager()->getInstance(holsteredName);
            SceneUtil::FindByNameVisitor findVisitor("Bip01 Sheath");
            shieldTemplate->accept(findVisitor);
            osg::ref_ptr<osg::Node> sheathNode = findVisitor.mFoundNode;
            if (!sheathNode)
                return std::string();
        }

        return mesh;
    }

    bool ActorAnimation::updateCarriedLeftVisible(ESM::RefId weaptype) const
    {
        if (Settings::game().mShieldSheathing && mObjectRoot)
        {
            const MWWorld::Class& cls = mPtr.getClass();
            MWMechanics::CreatureStats& stats = cls.getCreatureStats(mPtr);
            if (cls.hasInventoryStore(mPtr) && stats.getDrawState() == MWMechanics::DrawState::Nothing)
            {
                SceneUtil::FindByNameVisitor findVisitor("Bip01 AttachShield");
                mObjectRoot->accept(findVisitor);
                if (findVisitor.mFoundNode)
                {
                    const MWWorld::InventoryStore& inv = cls.getInventoryStore(mPtr);
                    const MWWorld::ConstContainerStoreIterator shield
                        = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    if (shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                        && !getSheathedShieldMesh(*shield).empty())
                        return false;
                }
            }
        }

        return !(MWMechanics::getWeaponType(weaptype)->mFlags & ESM::WeaponType::TwoHanded);
    }

    void ActorAnimation::updateHolsteredShield(bool showCarriedLeft)
    {
        if (!Settings::game().mShieldSheathing)
            return;

        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return;

        mHolsteredShield.reset();

        if (showCarriedLeft)
            return;

        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (shield == inv.end() || shield->getType() != ESM::Armor::sRecordId)
            return;

        // Can not show holdstered shields with two-handed weapons at all
        const MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (weapon == inv.end())
            return;

        auto type = weapon->getType();
        if (type == ESM::Weapon::sRecordId)
        {
            const MWWorld::LiveCellRef<ESM::Weapon>* ref = weapon->get<ESM::Weapon>();
            const ESM::RefId weaponType = ref->mBase->mData.mType;
            if (MWMechanics::getWeaponType(weaponType)->mFlags & ESM::WeaponType::TwoHanded)
                return;
        }

        const VFS::Path::Normalized mesh = getSheathedShieldMesh(*shield);
        if (mesh.empty())
            return;

        constexpr std::string_view boneName = "Bip01 AttachShield";
        const bool isEnchanted = !shield->getClass().getEnchantment(*shield).empty();
        const osg::Vec4f glowColor = isEnchanted ? shield->getClass().getEnchantmentColor(*shield) : osg::Vec4f();
        const VFS::Path::Normalized holsteredName = addSuffixBeforeExtension(mesh, "_sh");

        // If we have no dedicated sheath model, use basic shield model as fallback.
        if (!mResourceSystem->getVFS()->exists(holsteredName))
            mHolsteredShield = attachMesh(mesh, boneName, isEnchanted ? &glowColor : nullptr);
        else
            mHolsteredShield = attachMesh(holsteredName, boneName, isEnchanted ? &glowColor : nullptr);

        if (!mHolsteredShield)
            return;

        SceneUtil::FindByNameVisitor findVisitor("Bip01 Sheath");
        mHolsteredShield->getNode()->accept(findVisitor);
        osg::Group* shieldNode = findVisitor.mFoundNode;

        // If mesh author declared an empty sheath node, use transformation from this node, but use the common shield
        // mesh. This approach allows to tweak shield position without need to store the whole shield mesh in the _sh
        // file.
        if (shieldNode && !shieldNode->getNumChildren())
        {
            osg::ref_ptr<osg::Node> fallbackNode = mResourceSystem->getSceneManager()->getInstance(mesh, shieldNode);
            if (isEnchanted)
                SceneUtil::addEnchantedGlow(shieldNode, mResourceSystem, glowColor);
        }
    }

    bool ActorAnimation::useShieldAnimations() const
    {
        if (!Settings::game().mShieldSheathing)
            return false;

        const MWWorld::Class& cls = mPtr.getClass();
        if (!cls.hasInventoryStore(mPtr))
            return false;

        if (getTextKeyTime("shield: equip attach") < 0 || getTextKeyTime("shield: unequip detach") < 0)
            return false;

        const MWWorld::InventoryStore& inv = cls.getInventoryStore(mPtr);
        const MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const MWWorld::ConstContainerStoreIterator shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (weapon != inv.end() && shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
            && !getSheathedShieldMesh(*shield).empty())
        {
            auto type = weapon->getType();
            if (type == ESM::Weapon::sRecordId)
            {
                const MWWorld::LiveCellRef<ESM::Weapon>* ref = weapon->get<ESM::Weapon>();
                const ESM::RefId weaponType = ref->mBase->mData.mType;
                return !(MWMechanics::getWeaponType(weaponType)->mFlags & ESM::WeaponType::TwoHanded);
            }
            else if (type == ESM::Lockpick::sRecordId || type == ESM::Probe::sRecordId)
                return true;
        }

        return false;
    }

    osg::Group* ActorAnimation::getBoneByName(std::string_view boneName) const
    {
        if (!mObjectRoot)
            return nullptr;

        SceneUtil::FindByNameVisitor findVisitor(boneName);
        mObjectRoot->accept(findVisitor);

        return findVisitor.mFoundNode;
    }

    std::string_view ActorAnimation::getHolsteredWeaponBoneName(const MWWorld::ConstPtr& weapon)
    {
        if (weapon.isEmpty())
            return {};

        auto type = weapon.getClass().getType();
        if (type == ESM::Weapon::sRecordId)
        {
            const MWWorld::LiveCellRef<ESM::Weapon>* ref = weapon.get<ESM::Weapon>();
            const ESM::RefId weaponType = ref->mBase->mData.mType;
            return MWMechanics::getWeaponType(weaponType)->mSheathingBone;
        }

        return {};
    }

    void ActorAnimation::resetControllers(osg::Node* node)
    {
        if (node == nullptr)
            return;

        // This is used to avoid playing animations intended for equipped weapons on holstered weapons.
        SceneUtil::ForceControllerSourcesVisitor removeVisitor(std::make_shared<NullAnimationTime>());
        node->accept(removeVisitor);
    }

    void ActorAnimation::updateHolsteredWeapon(bool showHolsteredWeapons)
    {
        if (!Settings::game().mWeaponSheathing)
            return;

        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return;

        mScabbard.reset();

        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (weapon == inv.end() || weapon->getType() != ESM::Weapon::sRecordId)
            return;

        // Since throwing weapons stack themselves, do not show such weapon itself
        const ESM::RefId type = weapon->get<ESM::Weapon>()->mBase->mData.mType;
        auto weaponClass = MWMechanics::getWeaponType(type)->mWeaponClass;
        if (weaponClass == ESM::WeaponType::Thrown)
            showHolsteredWeapons = false;

        const VFS::Path::Normalized mesh = weapon->getClass().getCorrectedModel(*weapon);
        if (mesh.empty())
            return;

        const std::string_view boneName = getHolsteredWeaponBoneName(*weapon);
        if (boneName.empty())
            return;

        // If the scabbard is not found, use the weapon mesh as fallback.
        const VFS::Path::Normalized scabbardName = addSuffixBeforeExtension(mesh, "_sh");
        const bool isEnchanted = !weapon->getClass().getEnchantment(*weapon).empty();
        if (!mResourceSystem->getVFS()->exists(scabbardName))
        {
            if (showHolsteredWeapons)
            {
                const osg::Vec4f glowColor
                    = isEnchanted ? weapon->getClass().getEnchantmentColor(*weapon) : osg::Vec4f();
                mScabbard = attachMesh(mesh, boneName, isEnchanted ? &glowColor : nullptr);
                if (mScabbard && weaponClass == ESM::WeaponType::Ranged)
                    resetControllers(mScabbard->getNode());
            }

            return;
        }

        mScabbard = attachMesh(scabbardName, boneName);

        if (!mScabbard || !mScabbard->getNode())
            return;

        if (weaponClass == ESM::WeaponType::Ranged)
            resetControllers(mScabbard->getNode());

        SceneUtil::FindByNameVisitor findVisitor("Bip01 Weapon");
        mScabbard->getNode()->accept(findVisitor);
        osg::Group* weaponNode = findVisitor.mFoundNode;

        if (!weaponNode)
            return;

        // When we draw weapon, hide the Weapon node from sheath model.
        // Otherwise add the enchanted glow to it.
        if (!showHolsteredWeapons)
        {
            weaponNode->setNodeMask(0);
        }
        else
        {
            // If mesh author declared empty weapon node, use transformation from this node, but use the common weapon
            // mesh. This approach allows to tweak weapon position without need to store the whole weapon mesh in the
            // _sh file.
            if (!weaponNode->getNumChildren())
            {
                osg::ref_ptr<osg::Node> fallbackNode
                    = mResourceSystem->getSceneManager()->getInstance(mesh, weaponNode);

                if (weaponClass == ESM::WeaponType::Ranged)
                    resetControllers(fallbackNode);
            }

            if (isEnchanted)
            {
                osg::Vec4f glowColor = weapon->getClass().getEnchantmentColor(*weapon);
                registerEquipmentGlow(SceneUtil::addEnchantedGlow(weaponNode, mResourceSystem, glowColor));
            }
        }
    }

    void ActorAnimation::updateQuiver()
    {
        if (!Settings::game().mWeaponSheathing)
            return;

        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return;

        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (weapon == inv.end() || weapon->getType() != ESM::Weapon::sRecordId)
            return;

        const VFS::Path::NormalizedView mesh = weapon->getClass().getModel(*weapon);
        std::string_view boneName = getHolsteredWeaponBoneName(*weapon);
        if (mesh.empty() || boneName.empty())
            return;

        osg::Group* ammoNode = getBoneByName("Bip01 Ammo");
        if (!ammoNode)
            return;

        // Special case for throwing weapons - they do not use ammo, but they stack themselves
        bool suitableAmmo = false;
        MWWorld::ConstContainerStoreIterator ammo = weapon;
        unsigned int ammoCount = 0;
        const ESM::RefId type = weapon->get<ESM::Weapon>()->mBase->mData.mType;
        const auto& weaponType = MWMechanics::getWeaponType(type);
        if (weaponType->mWeaponClass == ESM::WeaponType::Thrown)
        {
            ammoCount = ammo->getCellRef().getCount();
            osg::Group* throwingWeaponNode = getBoneByName(weaponType->mAttachBone);
            if (throwingWeaponNode && throwingWeaponNode->getNumChildren())
                ammoCount--;

            suitableAmmo = true;
        }
        else
        {
            ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
            if (ammo == inv.end())
                return;

            ammoCount = ammo->getCellRef().getCount();
            bool arrowAttached = isArrowAttached();
            if (arrowAttached)
                ammoCount--;

            if (ammo->getType() != ESM::Weapon::sRecordId)
                return;
            suitableAmmo = ammo->get<ESM::Weapon>()->mBase->mData.mType == weaponType->mAmmoType;
        }

        if (!suitableAmmo)
            return;

        // We should not show more ammo than equipped and more than quiver mesh has
        ammoCount = std::min(ammoCount, ammoNode->getNumChildren());

        // Remove existing ammo nodes
        for (unsigned int i = 0; i < ammoNode->getNumChildren(); ++i)
        {
            osg::ref_ptr<osg::Group> arrowNode = ammoNode->getChild(i)->asGroup();
            if (!arrowNode || !arrowNode->getNumChildren())
                continue;

            osg::ref_ptr<osg::Node> arrowChildNode = arrowNode->getChild(0);
            arrowNode->removeChild(arrowChildNode);
        }

        // Add new ones
        osg::Vec4f glowColor = ammo->getClass().getEnchantmentColor(*ammo);
        const VFS::Path::Normalized model(ammo->getClass().getCorrectedModel(*ammo));
        for (unsigned int i = 0; i < ammoCount; ++i)
        {
            osg::ref_ptr<osg::Group> arrowNode = ammoNode->getChild(i)->asGroup();
            if (!arrowNode)
                continue;
            osg::ref_ptr<osg::Node> arrow = mResourceSystem->getSceneManager()->getInstance(model, arrowNode);
            if (!ammo->getClass().getEnchantment(*ammo).empty())
                registerEquipmentGlow(SceneUtil::addEnchantedGlow(std::move(arrow), mResourceSystem, glowColor));
        }
    }

    void ActorAnimation::itemAdded(const MWWorld::ConstPtr& item, int /*count*/)
    {
        if (item.getType() == ESM::Light::sRecordId)
        {
            const ESM::Light* light = item.get<ESM::Light>()->mBase;
            if (!(light->mData.mFlags & ESM::Light::Carry))
            {
                addHiddenItemLight(item, light);
            }
        }

        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return;

        // If the count of equipped ammo or throwing weapon was changed, we should update quiver
        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (weapon == inv.end() || weapon->getType() != ESM::Weapon::sRecordId)
            return;

        MWWorld::ConstContainerStoreIterator ammo = inv.end();
        const ESM::RefId type = weapon->get<ESM::Weapon>()->mBase->mData.mType;
        if (MWMechanics::getWeaponType(type)->mWeaponClass == ESM::WeaponType::Thrown)
            ammo = weapon;
        else
            ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);

        if (ammo != inv.end() && item.getCellRef().getRefId() == ammo->getCellRef().getRefId())
            updateQuiver();
    }

    void ActorAnimation::itemRemoved(const MWWorld::ConstPtr& item, int /*count*/)
    {
        if (item.getType() == ESM::Light::sRecordId)
        {
            ItemLightMap::iterator iter = mItemLights.find(item);
            if (iter != mItemLights.end())
            {
                if (!item.getCellRef().getCount())
                {
                    removeHiddenItemLight(item);
                }
            }
        }

        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return;

        // If the count of equipped ammo or throwing weapon was changed, we should update quiver
        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (weapon == inv.end() || weapon->getType() != ESM::Weapon::sRecordId)
            return;

        MWWorld::ConstContainerStoreIterator ammo = inv.end();
        const ESM::RefId type = weapon->get<ESM::Weapon>()->mBase->mData.mType;
        if (MWMechanics::getWeaponType(type)->mWeaponClass == ESM::WeaponType::Thrown)
            ammo = weapon;
        else
            ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);

        if (ammo != inv.end() && item.getCellRef().getRefId() == ammo->getCellRef().getRefId())
            updateQuiver();
    }

    void ActorAnimation::addHiddenItemLight(const MWWorld::ConstPtr& item, const ESM::Light* esmLight)
    {
        if (mItemLights.find(item) != mItemLights.end())
            return;

        bool exterior = mPtr.isInCell() && mPtr.getCell()->getCell()->isExterior();

        osg::Vec4f ambient(1, 1, 1, 1);
        osg::ref_ptr<SceneUtil::LightSource> lightSource
            = SceneUtil::createLightSource(SceneUtil::LightCommon(*esmLight), Mask_Lighting, exterior, ambient);

        mInsert->addChild(lightSource);

        if (mLightListCallback && mPtr == MWMechanics::getPlayer())
            mLightListCallback->getIgnoredLightSources().insert(lightSource.get());

        mItemLights.insert(std::make_pair(item, lightSource));
    }

    void ActorAnimation::removeHiddenItemLight(const MWWorld::ConstPtr& item)
    {
        ItemLightMap::iterator iter = mItemLights.find(item);
        if (iter == mItemLights.end())
            return;

        if (mLightListCallback && mPtr == MWMechanics::getPlayer())
        {
            std::set<SceneUtil::LightSource*>::iterator ignoredIter
                = mLightListCallback->getIgnoredLightSources().find(iter->second.get());
            if (ignoredIter != mLightListCallback->getIgnoredLightSources().end())
                mLightListCallback->getIgnoredLightSources().erase(ignoredIter);
        }

        mInsert->removeChild(iter->second);
        mItemLights.erase(iter);
    }

    void ActorAnimation::removeFromScene()
    {
        removeFromSceneImpl();
        Animation::removeFromScene();
    }

    void ActorAnimation::removeFromSceneImpl()
    {
        clearHitPose();
        clearDetachedVisibility();
        clearCutBloodFlow();
        mDecapitation.reset();
        mLimbSevering.reset();
        mStandaloneCut.reset();
        if (mInsert)
            for (const auto& [k, v] : mItemLights)
                mInsert->removeChild(v);
        mItemLights.clear();
    }

    osg::Vec3f ActorAnimation::runAnimation(float duration)
    {
        updateActorPose(duration);
        return Animation::runAnimation(duration);
    }

    void ActorAnimation::updateActorPose(float dt)
    {
        if (mHitPose)
            updateHitPose(dt);
        updateCutBloodFlow(dt);
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const bool allowed = Settings::game().mBrutalDismemberment && Settings::game().mBrutalRagdoll
            && (stats.isDead() || stats.mWristWound.active());
        if (!allowed && cutMask())
            clearCuts();
    }

    bool ActorAnimation::canSeverLegs() const
    {
        return MWPhysics::classifyDismemberment(mPtr, this).canSeverLegs;
    }

    bool ActorAnimation::canPrewarmDecapitationMaterial() const
    {
        return mPtr != MWMechanics::getPlayer();
    }

    bool ActorAnimation::prewarmDecapitationMaterial()
    {
        if (mDecapitationCapState && mDecapitationHeadCapState)
            return true;
        if (!canPrewarmDecapitationMaterial())
            return false;
        static std::mutex mutex;
        using MaterialPair = std::array<osg::observer_ptr<osg::StateSet>, 2>;
        static std::map<Resource::ResourceSystem*, MaterialPair> materials;
        std::lock_guard lock(mutex);
        auto& cached = materials[mResourceSystem];
        if (cached[0].lock(mDecapitationCapState) && cached[1].lock(mDecapitationHeadCapState))
            return true;
        try
        {
            std::array<osg::ref_ptr<osg::StateSet>, 2> prepared;
            for (unsigned side = 0; side < 2; ++side)
            {
                const VFS::Path::NormalizedView original(
                    side ? "textures/brutal_dm/cut_head.png" : "textures/brutal_dm/cut_body.png");
                const VFS::Path::NormalizedView fallback("textures/brutal/neck_cut.png");
                const auto path = mResourceSystem->getVFS()->exists(original) ? original : fallback;
                if (!mResourceSystem->getVFS()->exists(path))
                    return false;
                osg::ref_ptr<osg::Texture2D> texture
                    = new osg::Texture2D(mResourceSystem->getImageManager()->getImage(path));
                texture->setWrap(osg::Texture::WRAP_S, osg::Texture::CLAMP_TO_EDGE);
                texture->setWrap(osg::Texture::WRAP_T, osg::Texture::CLAMP_TO_EDGE);
                texture->setResizeNonPowerOfTwoHint(false);
                mResourceSystem->getSceneManager()->applyFilterSettings(texture);
                osg::ref_ptr<osg::StateSet> state = new osg::StateSet;
                osg::ref_ptr<SceneUtil::Material> material
                    = new SceneUtil::Material({ .mAmbient = { .6f, .6f, .6f, 1.f } });
                material->setStateSet(state);
                state->setMode(GL_LIGHTING, osg::StateAttribute::ON);
                state->setMode(GL_CULL_FACE, osg::StateAttribute::ON);
                state->setMode(GL_BLEND, osg::StateAttribute::OFF);
                state->setAttributeAndModes(new SceneUtil::AutoDepth);
                state->setTextureAttributeAndModes(0, texture, osg::StateAttribute::ON);
                state->setTextureAttribute(0, new SceneUtil::TextureType("diffuseMap"));
                const std::vector<DecapitationGeometry::Vertex> vertices{
                    { osg::Vec3f(0, 0, 0), osg::Vec3f(0, 0, 1), osg::Vec2f(0, 0), osg::Vec4f(1, 1, 1, 1) },
                    { osg::Vec3f(1, 0, 0), osg::Vec3f(0, 0, 1), osg::Vec2f(1, 0), osg::Vec4f(1, 1, 1, 1) },
                    { osg::Vec3f(0, 1, 0), osg::Vec3f(0, 0, 1), osg::Vec2f(0, 1), osg::Vec4f(1, 1, 1, 1) }
                };
                auto warm = DecapitationGeometry::makeGeometry(vertices, state, osg::Matrixf::identity());
                mResourceSystem->getSceneManager()->recreateShaders(warm);
                if (auto* compile = mResourceSystem->getSceneManager()->getIncrementalCompileOperation())
                {
                    compile->add(warm);
                    ++mDecapitationPrewarmQueued;
                }
                prepared[side] = warm->getStateSet();
                cached[side] = prepared[side];
            }
            mDecapitationCapState = prepared[0];
            mDecapitationHeadCapState = prepared[1];
            return true;
        }
        catch (const std::exception& error)
        {
            Log(Debug::Warning) << "Could not prewarm neck material: " << error.what();
            return false;
        }
    }

    std::vector<const osg::Node*> ActorAnimation::getDismembermentExcludedRoots() const
    {
        std::vector<const osg::Node*> roots;
        if (mScabbard)
            roots.push_back(mScabbard->getNode().get());
        if (mHolsteredShield)
            roots.push_back(mHolsteredShield->getNode().get());
        if (mDecapitation)
        {
            roots.push_back(mDecapitation->lower.get());
            roots.push_back(mDecapitation->upper.get());
        }
        if (mLimbSevering)
        {
            for (const auto& r : mLimbSevering->regions)
                roots.push_back(r.get());
            for (const auto& cut : mLimbSevering->cuts)
                for (const auto& cap : cut.caps)
                    roots.push_back(cap.get());
        }
        return roots;
    }

    namespace
    {
        thread_local const osgUtil::CullVisitor* sActiveDetachedCullVisitor = nullptr;

        struct ScopedDetachedCullVisitor
        {
            const osgUtil::CullVisitor* prev;
            explicit ScopedDetachedCullVisitor(const osgUtil::CullVisitor* cv)
                : prev(sActiveDetachedCullVisitor)
            {
                sActiveDetachedCullVisitor = cv;
            }
            ~ScopedDetachedCullVisitor() { sActiveDetachedCullVisitor = prev; }
        };

        class DetachedFragmentCullGuard final : public osg::NodeCallback
        {
        public:
            void operator()(osg::Node* node, osg::NodeVisitor* nv) override
            {
                if (nv->getVisitorType() != osg::NodeVisitor::CULL_VISITOR)
                {
                    traverse(node, nv);
                    return;
                }
                if (sActiveDetachedCullVisitor != static_cast<osgUtil::CullVisitor*>(nv))
                    return;
                traverse(node, nv);
            }
        };

        std::size_t quantizeFadeBucket(float alpha)
        {
            const float clamped = std::clamp(std::isfinite(alpha) ? alpha : 1.f, 0.f, 1.f);
            return static_cast<std::size_t>(std::lround(clamped * 255.f));
        }

        osg::StateSet* getQuantizedFadeStateSet(std::size_t bucket)
        {
            if (bucket >= 255)
                return nullptr;
            static std::mutex sMutex;
            static std::array<osg::ref_ptr<osg::StateSet>, 255> sBuckets;
            std::lock_guard lock(sMutex);
            auto& ss = sBuckets[bucket];
            if (!ss)
            {
                ss = new osg::StateSet;
                ss->setDataVariance(osg::Object::STATIC);
                osg::BlendFunc* blendfunc = new osg::BlendFunc;
                ss->setAttributeAndModes(blendfunc, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
                ss->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
                ss->setRenderBinMode(osg::StateSet::OVERRIDE_RENDERBIN_DETAILS);
                ss->addUniform(
                    new osg::Uniform("alpha", static_cast<float>(bucket) / 255.f),
                    osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
            }
            return ss.get();
        }
    }

    class ActorAnimation::DismemberedVisibilityCallback final : public osg::NodeCallback
    {
    public:
        struct Entry
        {
            unsigned fragment = 0;
            float alpha = 1.f;
            osg::observer_ptr<osg::Node> node;
            osg::ref_ptr<DetachedFragmentCullGuard> guard;
            osg::observer_ptr<const osg::Node> directParent;
            std::vector<osg::observer_ptr<const osg::Transform>> ancestorTransforms;
            bool chainValid = false;
        };

        float mTorsoAlpha = 1.f;
        std::map<unsigned, float> mFragmentAlphas;
        std::vector<Entry> mEntries;
        osg::observer_ptr<const osg::Node> mCachedRoot;
        osg::observer_ptr<const SceneUtil::Skeleton> mSkeleton;
        unsigned int mCachedStructureVersion = 0;

        static bool rebuildEntryChain(Entry& entry, const osg::Node* root, const osg::Node* node)
        {
            entry.ancestorTransforms.clear();
            entry.directParent = nullptr;
            entry.chainValid = false;
            if (!root || !node)
                return false;
            if (node->getNumParents() == 1)
            {
                const osg::Node* directParent = node->getParent(0);
                const osg::Node* cur = directParent;
                bool singleParentPath = true;
                while (cur && cur != root)
                {
                    if (const auto* transform = cur->asTransform())
                        entry.ancestorTransforms.emplace_back(transform);
                    if (cur->getNumParents() != 1)
                    {
                        singleParentPath = false;
                        break;
                    }
                    cur = cur->getParent(0);
                }
                if (singleParentPath && cur == root)
                {
                    std::reverse(entry.ancestorTransforms.begin(), entry.ancestorTransforms.end());
                    entry.directParent = directParent;
                    entry.chainValid = true;
                    return true;
                }
                entry.ancestorTransforms.clear();
            }
            const osg::NodePathList paths = const_cast<osg::Node*>(node)->getParentalNodePaths(
                const_cast<osg::Node*>(root));
            for (const auto& path : paths)
            {
                if (path.size() >= 2 && path.front() == root)
                {
                    entry.ancestorTransforms.reserve(path.size() - 2);
                    for (std::size_t i = 1; i + 1 < path.size(); ++i)
                        if (const auto* transform = path[i]->asTransform())
                            entry.ancestorTransforms.emplace_back(transform);
                    entry.directParent = path[path.size() - 2];
                    entry.chainValid = true;
                    return true;
                }
            }
            return false;
        }

        void clearGuards()
        {
            for (auto& entry : mEntries)
                if (osg::ref_ptr<osg::Node> node; entry.node.lock(node) && entry.guard)
                    node->removeCullCallback(entry.guard);
            mEntries.clear();
            mFragmentAlphas.clear();
            mCachedRoot = nullptr;
            mSkeleton = nullptr;
            mCachedStructureVersion = 0;
        }

        void update(float torsoAlpha, const MWWorld::DetachedFragmentValues& fragmentAlphas,
            const ActorAnimation& owner)
        {
            mTorsoAlpha = torsoAlpha;
            mFragmentAlphas.clear();
            const osg::Node* root = owner.mObjectRoot.get();
            mCachedRoot = root;
            mSkeleton = owner.mSkeleton;
            mCachedStructureVersion = owner.mSkeleton ? owner.mSkeleton->getStructureVersion() : 0;

            std::vector<std::tuple<unsigned, float, osg::Node*>> desired;
            for (const auto& [frag, alpha] : fragmentAlphas)
            {
                mFragmentAlphas[frag] = alpha;
                if (std::abs(alpha - torsoAlpha) <= 1e-4f)
                    continue;
                for (osg::Node* node : owner.getDetachedFragmentNodes(frag))
                    if (node)
                        desired.emplace_back(frag, alpha, node);
            }

            for (auto it = mEntries.begin(); it != mEntries.end();)
            {
                osg::ref_ptr<osg::Node> existing;
                it->node.lock(existing);
                const bool keep = existing
                    && std::any_of(desired.begin(), desired.end(),
                        [&](const auto& d) { return std::get<2>(d) == existing.get(); });
                if (!keep)
                {
                    if (existing && it->guard)
                        existing->removeCullCallback(it->guard);
                    it = mEntries.erase(it);
                }
                else
                    ++it;
            }

            for (const auto& [frag, alpha, rawNode] : desired)
            {
                auto it = std::find_if(mEntries.begin(), mEntries.end(), [rawNode](const Entry& e) {
                    osg::ref_ptr<osg::Node> node;
                    return e.node.lock(node) && node.get() == rawNode;
                });
                if (it != mEntries.end())
                {
                    it->fragment = frag;
                    it->alpha = alpha;
                    rebuildEntryChain(*it, root, rawNode);
                }
                else
                {
                    osg::ref_ptr<DetachedFragmentCullGuard> guard = new DetachedFragmentCullGuard;
                    rawNode->addCullCallback(guard);
                    Entry e;
                    e.fragment = frag;
                    e.alpha = alpha;
                    e.node = rawNode;
                    e.guard = std::move(guard);
                    rebuildEntryChain(e, root, rawNode);
                    mEntries.push_back(std::move(e));
                }
            }
        }

        void operator()(osg::Node* root, osg::NodeVisitor* nv) override
        {
            if (nv->getVisitorType() != osg::NodeVisitor::CULL_VISITOR)
            {
                traverse(root, nv);
                return;
            }
            auto* cv = static_cast<osgUtil::CullVisitor*>(nv);

            if (mTorsoAlpha > 0.f)
            {
                osg::StateSet* torsoState = getQuantizedFadeStateSet(quantizeFadeBucket(mTorsoAlpha));
                if (torsoState)
                    cv->pushStateSet(torsoState);
                traverse(root, cv);
                if (torsoState)
                    cv->popStateSet();
            }

            osg::ref_ptr<const SceneUtil::Skeleton> skeleton;
            const bool hasSkeleton = mSkeleton.lock(skeleton);
            const unsigned int structureVersion = hasSkeleton ? skeleton->getStructureVersion() : 0;
            osg::ref_ptr<const osg::Node> cachedRoot;
            const bool invalidateAll = (!mCachedRoot.lock(cachedRoot) || cachedRoot.get() != root)
                || (hasSkeleton && structureVersion != mCachedStructureVersion);
            if (invalidateAll)
            {
                mCachedRoot = root;
                mCachedStructureVersion = structureVersion;
                for (auto& entry : mEntries)
                    entry.chainValid = false;
            }

            for (auto& entry : mEntries)
            {
                if (entry.alpha <= 0.f)
                    continue;
                osg::ref_ptr<osg::Node> node;
                if (!entry.node.lock(node) || !cv->validNodeMask(*node))
                    continue;
                osg::ref_ptr<const osg::Node> directParent;
                bool chainReady = entry.chainValid && node->getNumParents() > 0
                    && (node->getNumParents() != 1
                        || (entry.directParent.lock(directParent) && node->getParent(0) == directParent.get()));
                osg::Matrix localToRoot;
                if (chainReady)
                {
                    for (const auto& weakTransform : entry.ancestorTransforms)
                    {
                        osg::ref_ptr<const osg::Transform> transform;
                        if (!weakTransform.lock(transform))
                        {
                            chainReady = false;
                            entry.chainValid = false;
                            break;
                        }
                        transform->computeLocalToWorldMatrix(localToRoot, cv);
                    }
                }
                if (!chainReady)
                {
                    if (!rebuildEntryChain(entry, root, node.get()))
                        continue;
                    localToRoot.makeIdentity();
                    for (const auto& weakTransform : entry.ancestorTransforms)
                    {
                        osg::ref_ptr<const osg::Transform> transform;
                        if (!weakTransform.lock(transform))
                        {
                            entry.chainValid = false;
                            break;
                        }
                        transform->computeLocalToWorldMatrix(localToRoot, cv);
                    }
                    if (!entry.chainValid)
                        continue;
                }
                osg::ref_ptr<osg::RefMatrix> childMV = new osg::RefMatrix(localToRoot * (*cv->getModelViewMatrix()));
                cv->pushModelViewMatrix(childMV, osg::Transform::RELATIVE_RF);
                osg::StateSet* fragState = getQuantizedFadeStateSet(quantizeFadeBucket(entry.alpha));
                if (fragState)
                    cv->pushStateSet(fragState);
                {
                    ScopedDetachedCullVisitor scope(cv);
                    node->accept(*cv);
                }
                if (fragState)
                    cv->popStateSet();
                cv->popModelViewMatrix();
            }
        }
    };

    std::map<std::string, osg::Vec3f> ActorAnimation::getDetachedBoundsForAudit(unsigned fragment) const
    {
        // Use the visible triangles, including replacement meshes and worn
        // equipment. Bone origins can be well outside the posed surface.
        std::vector<DecapitationGeometry::Snapshot> snapshots;
        const DecapitationGeometry::BoneWorld bones
            = [this](std::string_view name) { return tryGetBoneWorldMatrixReadOnly(name); };
        DecapitationGeometry::SnapshotVisitor visitor(snapshots, bones, osg::Matrixf(), false);
        // A severed limb exposes its live skinned buffer to intersection
        // visitors. The wrapper arrays still contain the pose at the cut.
        visitor.setVisitorType(osg::NodeVisitor::INTERSECTION_VISITOR);
        visitor.setNodeMaskOverride(0u);
        for (auto* node : getDetachedFragmentNodes(fragment))
            if (node)
                visitor.snapshot(node);
        if (visitor.failed)
            return {};

        osg::BoundingBoxf bounds;
        for (const auto& snapshot : snapshots)
        {
            const auto* vertices = dynamic_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray());
            if (!vertices)
                return {};
            osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> faces;
            snapshot.geometry->accept(faces);
            for (const auto& face : faces.triangles)
                for (auto index : face)
                {
                    if (index >= vertices->size())
                        return {};
                    bounds.expandBy((*vertices)[index]);
                }
        }
        if (!bounds.valid())
            return {};
        return { { "minimum", bounds._min }, { "maximum", bounds._max } };
    }

    osg::Node* ActorAnimation::getDetachedHeadNode() const
    {
        const auto nodes = getDetachedFragmentNodes(LimbSeveringGeometry::Head);
        return nodes.empty() ? nullptr : nodes.front();
    }

    std::vector<osg::Node*> ActorAnimation::getDetachedFragmentNodes(unsigned fragment) const
    {
        if (fragment == MWPhysics::Ragdoll::HeadFragment && mDecapitation)
            return { mDecapitation->upper.get() };
        std::vector<osg::Node*> nodes;
        if (mLimbSevering)
        {
            if (!fragment)
                nodes.push_back(mLimbSevering->regions.front().get());
            for (std::size_t i = 0; i < mLimbSevering->cuts.size(); ++i)
            {
                const auto& cut = mLimbSevering->cuts[i];
                if (cut.bit == fragment)
                {
                    nodes.push_back(mLimbSevering->regions[i + 1].get());
                    nodes.push_back(cut.caps[1].get());
                }
            }
            // A stump belongs to the piece its parent bone is on. The
            // neck and shoulder caps can move with a separate upper body.
            for (const auto& cut : mLimbSevering->cuts)
                if (cut.parentBit == fragment)
                    nodes.push_back(cut.caps[0].get());
        }
        return nodes;
    }

    void ActorAnimation::setDetachedVisibility(
        float torsoAlpha, const MWWorld::DetachedFragmentValues& fragmentAlphas)
    {
        if (!mObjectRoot)
            return;
        const bool needsSplit = torsoAlpha <= 0.f
            || std::any_of(fragmentAlphas.begin(), fragmentAlphas.end(),
                [torsoAlpha](const auto& entry) { return std::abs(entry.value - torsoAlpha) > 1e-4f; });
        if (!needsSplit)
        {
            if (!mDismemberedVisibility && std::abs(getAlpha() - torsoAlpha) <= 1e-4f)
                return;
            setRagdollSleeping(false);
            clearDetachedVisibility();
            setAlpha(1.f, torsoAlpha);
            return;
        }
        if (mDismemberedVisibility && std::abs(getAlpha() - 1.f) <= 1e-4f
            && std::abs(mDismemberedVisibility->mTorsoAlpha - torsoAlpha) <= 1e-4f
            && mDismemberedVisibility->mFragmentAlphas.size() == fragmentAlphas.size()
            && std::all_of(fragmentAlphas.begin(), fragmentAlphas.end(), [&](const auto& entry) {
                   const auto it = mDismemberedVisibility->mFragmentAlphas.find(entry.fragment);
                   return it != mDismemberedVisibility->mFragmentAlphas.end()
                       && std::abs(it->second - entry.value) <= 1e-4f;
               }))
            return;
        setRagdollSleeping(false);
        setAlpha(1.f, 1.f);
        if (!mDismemberedVisibility)
        {
            mDismemberedVisibility = new DismemberedVisibilityCallback;
            mObjectRoot->addCullCallback(mDismemberedVisibility);
        }
        mDismemberedVisibility->update(torsoAlpha, fragmentAlphas, *this);
    }

    bool ActorAnimation::isVisibleForIntersection(const osg::NodePath& path) const
    {
        // Intersection visitors bypass the cull callbacks. A hidden torso
        // or a fragment in another cell must not steal a pick at the same
        // coordinates, or occlude the next visible object along the ray.
        if (!mDismemberedVisibility)
            return true;
        for (const auto& entry : mDismemberedVisibility->mEntries)
        {
            osg::ref_ptr<osg::Node> node;
            if (entry.node.lock(node) && std::find(path.begin(), path.end(), node.get()) != path.end())
                return entry.alpha > 0.f;
        }
        return mDismemberedVisibility->mTorsoAlpha > 0.f;
    }

    void ActorAnimation::clearDetachedVisibility()
    {
        if (!mDismemberedVisibility)
            return;
        mDismemberedVisibility->clearGuards();
        if (mObjectRoot)
            mObjectRoot->removeCullCallback(mDismemberedVisibility);
        mDismemberedVisibility = nullptr;
    }

    float ActorAnimation::getTorsoVisibilityAlpha() const
    {
        return mDismemberedVisibility ? mDismemberedVisibility->mTorsoAlpha : getAlpha();
    }

    std::map<unsigned, float> ActorAnimation::getDetachedVisibilityAlphas() const
    {
        return mDismemberedVisibility ? mDismemberedVisibility->mFragmentAlphas : std::map<unsigned, float>{};
    }

    std::size_t ActorAnimation::getDetachedVisibilityValidNodes() const
    {
        if (!mDismemberedVisibility)
            return 0;
        std::size_t count = 0;
        for (const auto& entry : mDismemberedVisibility->mEntries)
        {
            osg::ref_ptr<osg::Node> node;
            if (entry.node.lock(node))
                ++count;
        }
        return count;
    }

    void ActorAnimation::refreshDetachedVisibilityNodes()
    {
        // Dismemberment mutates bone subtrees (adding cut regions/caps under bones)
        // and sets NodeMask(0) on replaced original parts without changing direct
        // children of mSkeleton; invalidate DynamicSkinBatch and CullCache immediately.
        if (mSkeleton)
        {
            mSkeleton->setDynamicSkinBatch(nullptr);
            mSkeleton->markDirty();
        }
        if (!mDismemberedVisibility)
            return;
        if (!mDecapitation && !mLimbSevering)
        {
            clearDetachedVisibility();
            return;
        }
        MWWorld::DetachedFragmentValues alphas;
        alphas.reserve(mDismemberedVisibility->mFragmentAlphas.size());
        for (const auto& [fragment, alpha] : mDismemberedVisibility->mFragmentAlphas)
            alphas.push_back({ fragment, alpha });
        mDismemberedVisibility->update(mDismemberedVisibility->mTorsoAlpha, alphas, *this);
    }

    std::string ActorAnimation::getCutLayout() const
    {
        if (mStandaloneCut)
            return mStandaloneCut->encode();
        if (!mLimbSevering)
            return {};
        CutLayout layout;
        // Wrist planes are deterministic and the two free bodies belong to
        // the actor's wound record. They are not joints in the corpse pose.
        layout.mask = cutMask() & CutLayout::All;
        for (const auto& cut : mLimbSevering->cuts)
            if (cut.bit & layout.mask)
                layout[cut.bit] = cut.frame;
        return layout.encode();
    }

    bool ActorAnimation::restoreCutLayout(unsigned mask, std::string_view data)
    {
        const auto layout = CutLayout::decode(data, mask);
        if (!layout || (cutMask() & CutLayout::All))
            return false;
        if (!mPtr.getClass().isNpc() || mask != CutLayout::Head || mPtr.getClass().getCreatureStats(mPtr).mWristWound.active())
            return rebuildCuts(mask, &*layout);

        if (rebuildCuts(mask, &*layout))
            return true;
        // Older saves may store a standalone decapitation plane solved outside
        // the shared skin partition. Fall back to the standalone head path.
        mStandaloneCut = std::make_unique<CutLayout>(*layout);
        mRestoredHeadInNeck = (*layout)[mask].childInParent;
        if (setHeadSevered(true))
            return true;
        mStandaloneCut.reset();
        mRestoredHeadInNeck.reset();
        return false;
    }

    std::string ActorAnimation::getHeadCutPoseData() const
    {
        const auto* head = mLimbSevering ? mLimbSevering->find(LimbSeveringGeometry::Head) : nullptr;
        if (!mDecapitation && !head)
            return {};
        const auto& pose = head ? head->frame.childInParent : mDecapitation->headInNeck;
        std::string data("HCP1");
        for (unsigned i = 0; i < 16; ++i)
        {
            const auto bits = std::bit_cast<std::uint32_t>(pose.ptr()[i]);
            for (unsigned shift = 0; shift < 32; shift += 8)
                data.push_back(static_cast<char>((bits >> shift) & 0xff));
        }
        return data;
    }

    bool ActorAnimation::restoreHeadCutPoseData(std::string_view data)
    {
        if (data.size() != 68 || data.substr(0, 4) != "HCP1")
            return false;
        osg::Matrixf pose;
        for (unsigned i = 0; i < 16; ++i)
        {
            std::uint32_t bits = 0;
            for (unsigned byte = 0; byte < 4; ++byte)
                bits |= std::uint32_t(static_cast<unsigned char>(data[4 + i * 4 + byte])) << (byte * 8);
            const float value = std::bit_cast<float>(bits);
            if (!std::isfinite(value) || std::abs(value) > 1024.f)
                return false;
            pose.ptr()[i] = value;
        }
        for (unsigned row = 0; row < 3; ++row)
        {
            const osg::Vec3f axis(pose(row, 0), pose(row, 1), pose(row, 2));
            if (axis.length2() < .01f || axis.length2() > 100.f)
                return false;
        }
        osg::Matrixf inverse;
        if (std::abs(pose(0, 3)) > 1e-4f || std::abs(pose(1, 3)) > 1e-4f || std::abs(pose(2, 3)) > 1e-4f
            || std::abs(pose(3, 3) - 1.f) > 1e-4f || pose.getTrans().length2() > 64.f * 64.f || !inverse.invert(pose))
            return false;
        pose(0, 3) = pose(1, 3) = pose(2, 3) = 0.f;
        pose(3, 3) = 1.f;
        mRestoredHeadInNeck = pose;
        return true;
    }

    unsigned ActorAnimation::cutMask() const
    {
        if (mLimbSevering)
            return mLimbSevering->mask;
        return mDecapitation ? LimbSeveringGeometry::Head : 0u;
    }

    bool ActorAnimation::isHeadSevered() const
    {
        return cutMask() & LimbSeveringGeometry::Head;
    }

    bool ActorAnimation::isTorsoSevered() const
    {
        return cutMask() & LimbSeveringGeometry::Waist;
    }

    unsigned ActorAnimation::getSeveredLimbsMask() const
    {
        return cutMask() & LimbSeveringGeometry::Limbs;
    }

    // Retain the neck/helmet clearance solution if another cut later
    // moves the head into the shared mesh partition.
    void ActorAnimation::rememberHeadCut()
    {
        if (mStandaloneCut || !mDecapitation)
            return;
        mStandaloneCut = std::make_unique<CutLayout>();
        mStandaloneCut->mask = CutLayout::Head;
        auto& plane = (*mStandaloneCut)[CutLayout::Head];
        plane.childInParent = mDecapitation->headInNeck;
        plane.distance = mDecapitation->cutDistance;
        plane.normalInParent = mDecapitation->surfaceU[0] ^ mDecapitation->surfaceV[0];
        plane.normalInParent.normalize();
    }

    unsigned ActorAnimation::cutSeed()
    {
        if (!mCutSeed)
        {
            // Inspect a copy. Geometry must never change gameplay rolls.
            auto rng = MWBase::Environment::get().getWorld()->getPrng();
            const auto id = mPtr.getCellRef().getRefNum();
            mCutSeed = static_cast<unsigned>(rng()) ^ (id.mIndex * 0x9e3779b9u) ^ static_cast<unsigned>(id.mContentFile);
            if (!mCutSeed)
                mCutSeed = 1;
        }
        return mCutSeed;
    }

    void ActorAnimation::clearCuts()
    {
        mCutSeed = 0;
        mFailedCutMask = 0;
        mFailedFixedCutMask = 0;
        mFailedLegCutMask = 0;
        mFailedLegPoseHash = 0;
        mStandaloneCut.reset();
        clearCutBloodFlow();
        mDecapitation.reset();
        mLimbSevering.reset();
        mRestoredHeadInNeck.reset();
        mDecapitationFailure = mLimbSeveringFailure = 0;
        refreshDetachedVisibilityNodes();
    }

    bool ActorAnimation::setHeadSevered(bool severed)
    {
        if (severed == isHeadSevered())
            return true;
        setRagdollSleeping(false);
        if (cutMask() & ~LimbSeveringGeometry::Head)
            return rebuildCuts(cutMask() ^ LimbSeveringGeometry::Head);
        if (!severed)
        {
            clearCuts();
            return true;
        }
        // HCP1 supplies an NPC neck pose. Creatures use the same bind
        // geometry for their first cut, later cuts and old saves alike.
        if (!mPtr.getClass().isNpc())
            return rebuildCuts(LimbSeveringGeometry::Head);
        // Prefer the shared bind-pose skin partition for fresh NPC head cuts
        // so neck planes are validated against collars/garments upfront and
        // stay compatible with subsequent limb and torso cuts.
        if (!mStandaloneCut && !mRestoredHeadInNeck && rebuildCuts(LimbSeveringGeometry::Head))
            return true;
        const int previous = mDecapitationFailure;
        const bool result = rebuildStandaloneHead();
        if (!result && !mStandaloneCut && previous != mDecapitationFailure)
            Log(Debug::Warning) << "Procedural head separation unavailable, stage " << mDecapitationFailure;
        if (result)
        {
            mFailedCutMask &= ~LimbSeveringGeometry::Head;
            rememberHeadCut();
            mRestoredHeadInNeck.reset();
            refreshDetachedVisibilityNodes();
        }
        return result;
    }

    bool ActorAnimation::setTorsoSevered(bool severed)
    {
        if (severed == isTorsoSevered())
            return true;
        setRagdollSleeping(false);
        const unsigned mask = cutMask() ^ LimbSeveringGeometry::Waist;
        if (mask)
            return rebuildCuts(mask);
        clearCuts();
        return true;
    }

    bool ActorAnimation::setLimbsSevered(unsigned mask)
    {
        if (mask & ~LimbSeveringGeometry::Limbs)
            return false;
        if (mask == getSeveredLimbsMask())
            return true;
        setRagdollSleeping(false);
        mask |= cutMask() & ~LimbSeveringGeometry::Limbs;
        if (mask)
            return rebuildCuts(mask);
        clearCuts();
        return true;
    }

    std::map<std::string, double> ActorAnimation::combinedCutStats(unsigned bit) const
    {
        auto out = getLimbSeveringStats();
        if (bit == LimbSeveringGeometry::Head)
        {
            out["helmetInteriorTriangles"] = mLimbSevering->helmetInteriorTriangles;
            out["helmetSurfaceError"] = mLimbSevering->helmetSurfaceError;
        }
        if (const auto* cut = mLimbSevering->find(bit))
        {
            out["severed"] = 1;
            out["cutDistance"] = cut->distance;
            out["surfaceRadius"] = std::max(cut->surfaceRadii[0], cut->surfaceRadii[1]);
            out["lowerAttached"] = cut->caps[0]->getNumParents();
            out["upperAttached"] = cut->caps[1]->getNumParents();
        }
        return out;
    }

    std::map<std::string, double> ActorAnimation::getDecapitationStats() const
    {
        if (mLimbSevering && isHeadSevered())
            return combinedCutStats(LimbSeveringGeometry::Head);
        std::map<std::string, double> out{ { "severed", mDecapitation ? 1. : 0. },
            { "failure", mDecapitationFailure } };
        out["prewarmQueued"] = mDecapitationPrewarmQueued;
        out["warmDrawn"] = mDecapitationWarmDrawn;
        out["warmTimedOut"] = mDecapitationWarmTimedOut;
        out["warmDrawables"] = mDecapitationWarmDrawables;
        out["warmPending"] = hasPendingDecapitationWarm() ? 1. : 0.;
        if (mDecapitation)
        {
            out["sourceTriangles"] = mDecapitation->sourceTriangles;
            out["resultTriangles"] = mDecapitation->resultTriangles;
            out["capTriangles"] = mDecapitation->capTriangles;
            out["capLoops"] = mDecapitation->capLoops;
            out["openCutEdges"] = mDecapitation->openCutEdges;
            out["seamTearEdges"] = mDecapitation->seamTearEdges;
            out["uncappedOpaqueMeshes"] = mDecapitation->uncappedOpaqueMeshes;
            out["helmetInteriorTriangles"] = mDecapitation->helmetInteriorTriangles;
            out["helmetSurfaceError"] = mDecapitation->helmetSurfaceError;
            out["cutDistance"] = mDecapitation->cutDistance;
            out["posedCutPlane"] = mDecapitation->posedCutPlane;
            out["retainedRigs"] = mDecapitation->retainedRigs.size();
            out["retainedVertices"] = mDecapitation->retainedVertices;
            out["retainedVertexMaximum"] = mDecapitation->retainedVertexMaximum;
            out["reconstructionError"] = mDecapitation->reconstructionError;
            out["preparationMilliseconds"] = mDecapitation->preparationMilliseconds;
            out["lowerAttached"] = mDecapitation->lower->getNumParents();
            out["upperAttached"] = mDecapitation->upper->getNumParents();
        }
        return out;
    }

    std::map<std::string, osg::Vec3f> ActorAnimation::getDecapitationSurfacesForAudit() const
    {
        if (mLimbSevering)
            return cutSurfaces(LimbSeveringGeometry::Head);
        std::map<std::string, osg::Vec3f> out;
        if (!mDecapitation)
            return out;
        for (int side = 0; side < 2; ++side)
        {
            const auto world = tryGetBoneWorldMatrixReadOnly(side ? mDecapitation->headBone : mDecapitation->neckBone);
            if (!world)
                continue;
            const auto u = osg::Matrixf::transform3x3(mDecapitation->surfaceU[side], *world);
            const auto v = osg::Matrixf::transform3x3(mDecapitation->surfaceV[side], *world);
            auto normal = u ^ v;
            normal.normalize();
            const std::string prefix = side ? "upper" : "lower";
            out[prefix + "Center"] = mDecapitation->surfaceCenters[side] * *world;
            out[prefix + "Normal"] = normal;
            out[prefix + "Radius"] = osg::Vec3f(mDecapitation->surfaceRadius, 0, 0);
        }
        return out;
    }

    std::map<std::string, double> ActorAnimation::getBisectionStats() const
    {
        if (mLimbSevering && isTorsoSevered())
            return combinedCutStats(LimbSeveringGeometry::Waist);
        return { { "severed", 0. }, { "failure", mLimbSeveringFailure } };
    }

    std::map<std::string, osg::Vec3f> ActorAnimation::getBisectionSurfacesForAudit() const
    {
        return mLimbSevering ? cutSurfaces(LimbSeveringGeometry::Waist) : std::map<std::string, osg::Vec3f>{};
    }

    std::map<std::string, double> ActorAnimation::getLimbSeveringStats() const
    {
        std::map<std::string, double> out{ { "mask", getSeveredLimbsMask() },
            { "severed", getSeveredLimbsMask() ? 1. : 0. }, { "failure", mLimbSeveringFailure } };
        if (!mLimbSevering)
            return out;
        const auto& cut = *mLimbSevering;
        out["sourceTriangles"] = cut.sourceTriangles;
        out["resultTriangles"] = cut.resultTriangles;
        out["capTriangles"] = cut.capTriangles;
        out["capLoops"] = cut.capLoops;
        out["openCutEdges"] = cut.openCutEdges;
        out["seamTearEdges"] = cut.seamTearEdges;
        out["uncappedOpaqueMeshes"] = cut.uncappedOpaqueMeshes;
        out["seamFallbacks"] = cut.seamFallbacks;
        out["articulatedSurfaces"] = cut.articulatedSurfaces;
        out["decalTriangles"] = cut.decalTriangles;
        out["reconstructionError"] = cut.reconstructionError;
        out["preparationMilliseconds"] = cut.preparationMilliseconds;
        out["replacedParts"] = cut.originals.size();
        out["replacedPartMask"] = getLimbReplacedPartMask();
        if ((cut.mask & 3u) == 3u)
        {
            const auto& left = *cut.find(1u);
            const auto& right = *cut.find(2u);
            out["legPlaneDot"] = std::abs(left.normal * right.normal);
            out["legPlaneGap"] = std::abs((right.center - left.center) * left.normal);
        }
        for (const auto& limb : cut.cuts)
        {
            out[limb.name + "CutDistance"] = limb.distance;
            out[limb.name + "StumpRadius"] = limb.surfaceRadii[0];
            out[limb.name + "FragmentRadius"] = limb.surfaceRadii[1];
            out[limb.name + "StumpAttached"] = limb.caps[0]->getNumParents();
            out[limb.name + "FragmentAttached"] = limb.caps[1]->getNumParents();
        }
        return out;
    }

    std::map<std::string, osg::Vec3f> ActorAnimation::getLimbSeveringSurfacesForAudit() const
    {
        return cutSurfaces(LimbSeveringGeometry::Limbs | LimbSeveringGeometry::Hands);
    }

    std::map<std::string, osg::Vec3f> ActorAnimation::cutSurfaces(unsigned mask) const
    {
        std::map<std::string, osg::Vec3f> out;
        if (!mLimbSevering)
            return out;
        for (const auto& cut : mLimbSevering->cuts)
        {
            if (!(cut.bit & mask))
                continue;
            for (unsigned side = 0; side < 2; ++side)
            {
                auto world = tryGetBoneWorldMatrixReadOnly(side ? cut.child : cut.parent);
                if (side && (cut.bit & LimbSeveringGeometry::Hands))
                {
                    const auto& hand = mLimbSevering->hands[cut.bit == LimbSeveringGeometry::LeftHand ? 0 : 1];
                    if (!hand)
                        continue;
                    std::array<const osg::Node*, 64> chain;
                    std::size_t depth = 0;
                    const osg::Node* cur = hand.get();
                    bool fallback = false;
                    while (cur)
                    {
                        if (const osg::Camera* camera = cur->asCamera())
                        {
                            if (camera->getReferenceFrame() != osg::Transform::RELATIVE_RF
                                || camera->getNumParents() == 0)
                                break;
                        }
                        if (depth >= chain.size())
                        {
                            fallback = true;
                            break;
                        }
                        chain[depth++] = cur;
                        const unsigned parents = cur->getNumParents();
                        if (parents == 0)
                            break;
                        if (parents > 1)
                        {
                            fallback = true;
                            break;
                        }
                        cur = cur->getParent(0);
                    }
                    if (fallback)
                    {
                        const osg::NodePathList paths = hand->getParentalNodePaths();
                        if (paths.empty())
                            continue;
                        world = osg::Matrixf(SceneUtil::computeLocalToWorldUnmasked(paths.front()));
                    }
                    else if (depth > 0)
                    {
                        osg::Matrix matrix;
                        for (std::size_t i = depth; i > 0; --i)
                            if (const osg::Transform* transform = chain[i - 1]->asTransform())
                                transform->computeLocalToWorldMatrix(matrix, nullptr);
                        world = osg::Matrixf(matrix);
                    }
                    else
                        continue;
                }
                if (!world)
                    continue;
                const auto u = osg::Matrixf::transform3x3(cut.surfaceU[side], *world),
                           v = osg::Matrixf::transform3x3(cut.surfaceV[side], *world);
                auto normal = u ^ v;
                normal.normalize();
                const std::string prefix = (cut.bit & (LimbSeveringGeometry::Limbs | LimbSeveringGeometry::Hands))
                    ? cut.name + (side ? "Fragment" : "Stump") : (side ? "upper" : "lower");
                out[prefix + "Center"] = cut.surfaceCenters[side] * *world;
                out[prefix + "Normal"] = normal;
                out[prefix + "Radius"] = osg::Vec3f(cut.surfaceRadii[side], 0, 0);
            }
        }
        return out;
    }

    namespace
    {
        struct CollectedDrawable
        {
            osg::ref_ptr<osg::Drawable> drawable;
            osg::NodePath path;
            std::vector<osg::ref_ptr<osg::StateSet>> statePath;
            bool isRig = false;
        };

        class CreatureDrawableCollector : public osg::NodeVisitor
        {
        public:
            std::vector<CollectedDrawable> drawables;
            std::set<const osg::Node*> excluded;
            osg::Node* rootNode = nullptr;
            std::set<const osg::Node*> hiddenOriginals;
            const SceneUtil::ControllerSource& actorTime;

            bool isHidden(osg::Node& node) const
            {
                if (node.getNodeMask() == 0)
                    return !hiddenOriginals.contains(&node);
                // A restore can precede the first traversal of the new
                // pose. The stale mask can hide the body or still show the
                // death animation's replacement (a skull or ash pile).
                // Only the actor's own clock is valid without a frame stamp.
                for (auto* cb = node.getUpdateCallback(); cb; cb = cb->getNestedCallback())
                {
                    auto* vis = dynamic_cast<NifOsg::VisController*>(cb);
                    if (vis && vis->getSource().get() == &actorTime)
                        return !vis->calculate(vis->getInputValue(nullptr));
                }
                return node.getNodeMask() == NifOsg::Loader::getHiddenNodeMask();
            }

            void includeOriginals(const LimbSeveringGeometry* cut)
            {
                if (cut)
                    for (const auto& [node, mask] : cut->originals)
                        if (mask != 0 && mask != NifOsg::Loader::getHiddenNodeMask())
                            hiddenOriginals.insert(node.get());
            }

            CreatureDrawableCollector(const std::vector<const osg::Node*>& skip, const SceneUtil::ControllerSource& time)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , excluded(skip.begin(), skip.end())
                , actorTime(time)
            {
                setNodeMaskOverride(~0u);
            }

            void collect(osg::Node* root)
            {
                if (!root)
                    return;
                rootNode = root;
                const auto paths = root->getParentalNodePaths();
                if (paths.empty())
                    return;
                const auto& path = paths.front();
                for (std::size_t i = 0; i + 1 < path.size(); ++i)
                    pushOntoNodePath(path[i]);
                root->accept(*this);
                for (std::size_t i = 0; i + 1 < path.size(); ++i)
                    popFromNodePath();
            }

            static bool isHelperNodeName(const std::string& name)
            {
                if (name.empty())
                    return false;
                const std::string low = Misc::StringUtils::lowerCase(name);
                return low.find("shadow") != std::string::npos || low.find("bounding") != std::string::npos
                    || low.find("collision") != std::string::npos;
            }

            void apply(osg::Node& node) override
            {
                if (isHidden(node) || excluded.contains(&node)
                    || dynamic_cast<SceneUtil::LightSource*>(&node) || isHelperNodeName(node.getName()))
                    return;
                traverse(node);
            }

            void apply(osg::Drawable& drawable) override
            {
                if (isHidden(drawable) || excluded.contains(&drawable)
                    || isHelperNodeName(drawable.getName()))
                    return;
                auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(&drawable);
                auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable);
                auto* plain = (!rig && !morph) ? drawable.asGeometry() : nullptr;
                if (!rig && !morph && !plain)
                    return;
                const osg::NodePath& path = getNodePath();
                if (path.empty())
                    return;
                CollectedDrawable entry;
                entry.drawable = &drawable;
                entry.path = path;
                entry.isRig = rig != nullptr;
                const auto start = std::find(path.begin(), path.end(), rootNode);
                for (auto it = start; it != path.end(); ++it)
                    if ((!plain || *it != &drawable) && (*it)->getStateSet())
                        entry.statePath.emplace_back(
                            new osg::StateSet(*(*it)->getStateSet(), osg::CopyOp::DEEP_COPY_USERDATA));
                drawables.push_back(std::move(entry));
            }
        };

        osg::ref_ptr<osg::Geometry> copySnapshotGeometry(const osg::Geometry& source)
        {
            const auto* vertices = dynamic_cast<const osg::Vec3Array*>(source.getVertexArray());
            if (!vertices)
                return {};
            osg::ref_ptr<osg::Geometry> copy = new osg::Geometry;
            copy->setUseVertexBufferObjects(false);
            if (const auto* srcState = source.getStateSet())
                copy->setStateSet(new osg::StateSet(*srcState, osg::CopyOp::DEEP_COPY_USERDATA));
            copy->setVertexArray(new osg::Vec3Array(vertices->begin(), vertices->end()));
            if (const auto* normals = dynamic_cast<const osg::Vec3Array*>(source.getNormalArray()))
                copy->setNormalArray(new osg::Vec3Array(normals->begin(), normals->end()),
                    static_cast<osg::Array::Binding>(normals->getBinding()));
            if (const auto* colors = source.getColorArray())
                copy->setColorArray(const_cast<osg::Array*>(colors), colors->getBinding());
            for (unsigned unit = 0; unit < 8; ++unit)
            {
                if (const auto* tex = source.getTexCoordArray(unit))
                {
                    if (unit == 7)
                    {
                        if (const auto* tangents = dynamic_cast<const osg::Vec4Array*>(tex))
                            copy->setTexCoordArray(7, new osg::Vec4Array(tangents->begin(), tangents->end()));
                    }
                    else
                        copy->setTexCoordArray(unit, const_cast<osg::Array*>(tex));
                }
            }
            copy->setPrimitiveSetList(source.getPrimitiveSetList());
            return copy;
        }

        bool snapshotCollectedDrawable(const CollectedDrawable& item,
            const CutSources& sources, DecapitationGeometry::Snapshot& out)
        {
            osg::ref_ptr<osg::Geometry> geometry;
            bool world = false;
            if (auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(item.drawable.get()))
            {
                geometry = rig->snapshotWorldGeometry(item.path, sources.posed, false, false, sources.origin);
                world = true;
            }
            else if (auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(item.drawable.get()))
            {
                if (!morph->getSourceGeometry())
                    return false;
                geometry = copySnapshotGeometry(*morph->getSourceGeometry());
                if (!geometry)
                    return false;
                auto* v = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray());
                const auto& targets = morph->getMorphTargetList();
                if (v && !targets.empty())
                {
                    for (const auto& target : targets)
                        if (!target.getOffsets() || target.getOffsets()->size() != v->size())
                            return false;
                    *v = *targets.front().getOffsets();
                    for (std::size_t t = 1; t < targets.size(); ++t)
                        for (std::size_t i = 0; i < v->size(); ++i)
                            (*v)[i] += (*targets[t].getOffsets())[i] * targets[t].getWeight();
                }
            }
            else if (auto* plain = item.drawable->asGeometry())
            {
                geometry = copySnapshotGeometry(*plain);
            }
            if (!geometry)
                return false;
            auto* v = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray());
            auto* n = dynamic_cast<osg::Vec3Array*>(geometry->getNormalArray());
            if (!v || v->empty())
                return false;
            if (!world)
            {
                auto matrix = SceneUtil::computeLocalToWorldUnmasked(item.path);
                matrix.setTrans(matrix.getTrans() - sources.origin);
                for (auto& p : *v)
                    p = p * matrix;
                if (n)
                    for (auto& p : *n)
                        p = osg::Matrixf::transform3x3(p, matrix);
                if (auto* tangents = dynamic_cast<osg::Vec4Array*>(geometry->getTexCoordArray(7)))
                    for (auto& t : *tangents)
                    {
                        const auto xyz = osg::Matrixf::transform3x3(osg::Vec3f(t.x(), t.y(), t.z()), matrix);
                        t = osg::Vec4f(xyz, t.w());
                    }
            }
            out = DecapitationGeometry::Snapshot{ geometry, false, false, item.statePath, item.drawable.get(),
                item.path, false, -1, {}, {}, {}, false };
            out.alphaDecor = DecapitationGeometry::isAlphaDecor(geometry->getStateSet(), item.statePath);
            return true;
        }
    }

    bool ActorAnimation::collectCutSources(CutSources& out)
    {
        auto excluded = getDismembermentExcludedRoots();
        if (const auto* rig = MWPhysics::findCreatureRig(mPtr))
            for (const auto& prop : rig->mLooseMeshes)
                if (const auto* node = getNode(prop.mBone))
                    excluded.push_back(node);
        CreatureDrawableCollector collector(excluded, *mAnimationTimePtr[0]);
        collector.includeOriginals(mLimbSevering.get());
        collector.collect(mObjectRoot.get());
        for (const auto& item : collector.drawables)
        {
            bool relevant = false;
            if (item.isRig)
            {
                auto* rig = static_cast<SceneUtil::RigGeometry*>(item.drawable.get());
                for (const auto& name : rig->getInfluencingBoneNames())
                    if (out.targets(name) && !rig->getVerticesInfluencedBy(name).empty())
                    {
                        relevant = true;
                        break;
                    }
            }
            else
            {
                for (const auto* node : item.path)
                    if (out.targets(node->getName()))
                    {
                        relevant = true;
                        break;
                    }
            }
            if (!relevant)
                continue;
            DecapitationGeometry::Snapshot snap;
            if (!snapshotCollectedDrawable(item, out, snap))
                return false;
            snap.bodySkin = true;
            out.snapshots.push_back(std::move(snap));
            auto target = LimbSeveringGeometry::visibilityTarget(item.path);
            if (!target)
                return false;
            out.originals.emplace_back(std::move(target));
        }
        return true;
    }

    void ActorAnimation::bindCutDecals(LimbSeveringGeometry& geometry)
    {
        transferCreatureBloodDecalsToLimbs(geometry, true);
    }

    bool ActorAnimation::severWrists(unsigned handMask)
    {
        const unsigned hands = ((handMask & 1u) ? LimbSeveringGeometry::LeftHand : 0u)
            | ((handMask & 2u) ? LimbSeveringGeometry::RightHand : 0u);
        return hands != 0u && ((cutMask() & hands) == hands || rebuildCuts(cutMask() | hands));
    }

    void ActorAnimation::setSeveredHandPose(unsigned side, const osg::Matrixf& transform)
    {
        if (!mLimbSevering || !mLimbSevering->hands.at(side))
            return;
        const auto paths = mObjectRoot->getParentalNodePaths();
        if (!paths.empty())
            mLimbSevering->hands[side]->setMatrix(osg::Matrixd(transform)
                * osg::Matrixd::inverse(SceneUtil::computeLocalToWorldUnmasked(paths.front())));
    }

    bool ActorAnimation::rebuildCuts(unsigned mask, const CutLayout* restored)
    {
        const auto started = std::chrono::steady_clock::now();
        mLimbSeveringFailure = 1;
        const auto caps = MWPhysics::classifyDismemberment(mPtr, this, MWPhysics::CutUse::Rebuild);
        const unsigned wristCutMask = mPtr.getClass().isNpc()
            ? mPtr.getClass().getCreatureStats(mPtr).mWristWound.handCutMask()
            : 0u;
        if (wristCutMask)
            mask |= wristCutMask;
        if (!mask || !mObjectRoot || (mask & ~(caps.mask() | (caps.allowed && mPtr.getClass().isNpc()
                ? LimbSeveringGeometry::Hands : 0u))))
            return false;
        const bool npc = mPtr.getClass().isNpc();
        const bool werewolf = npc && mPtr.getClass().getNpcStats(mPtr).isWerewolf();
        const unsigned freshMask = mask & ~cutMask() & ~(restored ? restored->mask : 0u);
        // If an already-committed bind-pose cut failed validation under the
        // current equipment, no subsequent cut can succeed until equipment changes.
        if (!restored && freshMask != 0u && (cutMask() & mFailedFixedCutMask) != 0u)
            return false;
        // Bind-skeleton cuts (head/waist/arms on NPCs, and all creature cuts) are
        // deterministic for the current equipment. Skip repeated rebuilds after a
        // geometry rejection (e.g. non-manifold third-party armor) until parts change.
        const bool isLiveLegFresh = npc && !werewolf && (freshMask & 3u) != 0u;
        const bool cacheableFailure = !restored && freshMask != 0u && !isLiveLegFresh;
        if (cacheableFailure && (freshMask & mFailedCutMask) == freshMask)
            return false;
        const auto* creature = npc ? nullptr : MWPhysics::findCreatureRig(mPtr);
        const auto* animal = caps.animal;
        const std::string pelvisBone = animal ? animal->mParts.front().mBone
            : MWPhysics::resolveHumanoidBoneName(*this, "Bip01 Pelvis");
        if (pelvisBone.empty())
            return false;
        const auto& nodes = getNodeMap();
        using WeakBoneMap = std::unordered_map<std::string, osg::observer_ptr<osg::MatrixTransform>,
            Misc::StringUtils::CiHash, Misc::StringUtils::CiEqual>;
        auto liveNodes = std::make_shared<WeakBoneMap>();
        for (const auto& [name, node] : nodes)
            liveNodes->emplace(name, node.get());
        const auto resolveBone = [liveNodes](std::string_view name, const osg::Vec3d& origin)
            -> std::optional<osg::Matrixf> {
            const auto found = liveNodes->find(std::string(name));
            osg::ref_ptr<osg::MatrixTransform> node;
            if (found == liveNodes->end() || !found->second.lock(node))
                return {};
            const auto paths = node->getParentalNodePaths();
            if (paths.empty())
                return {};
            auto matrix = SceneUtil::computeLocalToWorldUnmasked(paths.front());
            matrix.setTrans(matrix.getTrans() - origin);
            return osg::Matrixf(matrix);
        };
        const LimbSeveringGeometry::BoneWorld liveBones
            = [resolveBone](std::string_view name) { return resolveBone(name, {}); };
        const auto pelvisWorld = liveBones(pelvisBone);
        if (!pelvisWorld)
            return false;
        // In Vos a single world-space float step is almost the entire
        // contour weld tolerance. Subtract the same origin from bones,
        // skin and rigid garments before rounding any of them to float.
        // Keep liveBones in world space for rendering the moving islands.
        const osg::Vec3d origin = pelvisWorld->getTrans();
        const auto relativeBone = [&](std::string_view name) { return resolveBone(name, origin); };
        std::uint64_t legPoseHash = 0;
        if (!restored && isLiveLegFresh)
        {
            const osg::Matrixd invPelvis = osg::Matrixd::inverse(*pelvisWorld);
            legPoseHash = 14695981039346656037ull;
            const auto hashFloat = [&](float v) {
                const auto q = static_cast<std::int64_t>(std::llround(double(v) * 200.0));
                legPoseHash ^= static_cast<std::uint64_t>(q);
                legPoseHash *= 1099511628211ull;
            };
            for (const char* bone : { "Bip01 L Thigh", "Bip01 L Calf", "Bip01 L Foot",
                     "Bip01 R Thigh", "Bip01 R Calf", "Bip01 R Foot" })
            {
                if (const auto m = liveBones(bone))
                {
                    const osg::Matrixd rel = osg::Matrixd(*m) * invPelvis;
                    for (int r = 0; r < 4; ++r)
                        for (int c = 0; c < 3; ++c)
                            hashFloat(static_cast<float>(rel(r, c)));
                }
            }
            if ((freshMask & mFailedLegCutMask) == freshMask && legPoseHash == mFailedLegPoseHash)
                return false;
        }
        const auto descendant = [&](std::string_view name, std::string_view ancestor) {
            const auto found = nodes.find(std::string(name));
            if (found == nodes.end())
                return false;
            const auto paths = found->second->getParentalNodePaths();
            if (paths.empty())
                return false;
            return std::any_of(paths.front().begin(), paths.front().end(),
                [&](const auto* node) { return Misc::StringUtils::ciEqual(node->getName(), ancestor); });
        };

        using Geometry = LimbSeveringGeometry;
        // The inverse of a detached bone takes its entire branch back to
        // the original joint. Compose from the leaves upwards: hand -> arm
        // first, then the whole upper body -> pelvis. Do this only for the
        // geometry snapshot. Live Jolt transforms are never changed here.
        struct Join
        {
            std::string child;
            osg::Matrixd correction;
        };
        std::vector<Join> joins;
        const auto reconnect = [&](const std::string& child, const std::string& parent, const osg::Matrixf& local) {
            const auto actual = relativeBone(child), pivot = relativeBone(parent);
            if (actual && pivot)
                joins.push_back({ child, osg::Matrixd::inverse(*actual) * local * *pivot });
        };
        if (mLimbSevering)
            for (const auto& cut : mLimbSevering->cuts)
                reconnect(cut.child, cut.parent, cut.frame.childInParent);
        if (mDecapitation)
            reconnect(mDecapitation->headBone, mDecapitation->neckBone, mDecapitation->headInNeck);
        // Pick contours on the authored skeleton. In a fallen pose a
        // bent neck can cross the chest or a shoulder can fold through
        // the abdomen. Re-skin the result on the actual moving bones.
        osg::Matrixf modelScale;
        osg::Matrixd toSkeleton;
        using BindBoneMap = std::map<std::string, osg::Matrixf, Misc::StringUtils::CiComp>;
        const BindBoneMap* npcBind = nullptr;
        if (npc)
        {
            const auto& base = *mPtr.get<ESM::NPC>()->mBase;
            const auto& race = *MWBase::Environment::get().getESMStore()->get<ESM::Race>().find(base.mRace);
            const bool beast = (race.mData.mFlags & ESM::Race::Beast) != 0;
            const auto model = Misc::ResourceHelpers::correctActorModelPath(
                VFS::Path::toNormalized(getActorSkeleton(false, !base.isMale(), beast, werewolf)),
                mResourceSystem->getVFS());
            const auto root = mResourceSystem->getSceneManager()->getTemplate(model);
            struct CachedBind
            {
                osg::observer_ptr<const osg::Node> root;
                BindBoneMap bones;
            };
            static std::unordered_map<std::string, CachedBind> sNpcBindCache;
            auto& entry = sNpcBindCache[std::string(model.value())];
            osg::ref_ptr<const osg::Node> lockedRoot;
            if (!entry.root.lock(lockedRoot) || lockedRoot.get() != root.get() || entry.bones.empty())
            {
                entry.bones.clear();
                const auto collect = [&](const auto& self, const osg::Node& node, osg::Matrixf pose) -> void {
                    if (const auto* transform = dynamic_cast<const osg::MatrixTransform*>(&node))
                    {
                        pose = transform->getMatrix() * pose;
                        entry.bones.emplace(node.getName(), pose);
                    }
                    if (const auto* group = node.asGroup())
                        for (unsigned i = 0; i < group->getNumChildren(); ++i)
                            self(self, *group->getChild(i), pose);
                };
                collect(collect, *root, {});
                entry.root = root.get();
            }
            npcBind = &entry.bones;
            const auto pelvis = npcBind->find(pelvisBone);
            if (pelvis == npcBind->end())
                return false;
            const auto* baseNode = mPtr.getRefData().getBaseNode();
            if (!baseNode)
                return false;
            const float size = baseNode->getScale().x();
            modelScale.makeScale(size, size, size);
            // Live legs already include race width and height. Inverting
            // the complete pelvis matrix here would stretch them again
            // along a different axis each time the body rolls. Only rotate
            // and translate the live points into the authored pelvis frame.
            osg::Vec3f translation, scale;
            osg::Quat current, bind, orientation;
            pelvisWorld->decompose(translation, current, scale, orientation);
            pelvis->second.decompose(translation, bind, scale, orientation);
            toSkeleton = osg::Matrixd::rotate(current.inverse()) * osg::Matrixd::rotate(bind);
            toSkeleton.setTrans((pelvis->second * modelScale).getTrans());
        }
        else if (creature)
        {
            if (creature->mParts.empty())
                return false;
            const float bindScale = creature->mParts.front().mBindWorld.getScale().x();
            const float liveScale = pelvisWorld->getScale().x();
            if (!std::isfinite(bindScale) || !std::isfinite(liveScale) || std::abs(bindScale) <= 1e-6f)
                return false;
            const float size = liveScale / bindScale;
            if (!std::isfinite(size) || size <= 1e-6f)
                return false;
            modelScale.makeScale(size, size, size);
        }
        const Geometry::BoneWorld posedBones = [&](std::string_view name) -> std::optional<osg::Matrixf> {
            if (npc && npcBind)
            {
                // Both shins have to meet one physical plane even when
                // the knees are bent differently. Bring the two live legs
                // into the same pelvis frame with one rigid transform.
                const bool liveLeg = !werewolf && (mask & 3u)
                    && (descendant(name, "Bip01 L Thigh") || descendant(name, "Bip01 R Thigh"));
                if (const auto node = npcBind->find(name); node != npcBind->end() && !liveLeg)
                    return node->second * modelScale;
            }
            else if (creature)
            {
                const auto& bind = creature->mBind;
                if (const auto node = bind.find(Misc::StringUtils::lowerCase(name)); node != bind.end())
                    return node->second.mWorld * modelScale;
            }
            const auto actual = relativeBone(name);
            if (!actual)
                return {};
            osg::Matrixd matrix(*actual);
            for (const auto& join : joins)
                if (descendant(name, join.child))
                    matrix *= join.correction;
            return osg::Matrixf(matrix * toSkeleton);
        };

        std::vector<LimbSeveringGeometry::Cut> cuts;
        std::vector<std::string> nextBones;
        for (const auto& [bit, name, parentCanon, fallbackParent, childCanon, nextCanon] : {
                 std::tuple{ 1u, "leftLeg", "Bip01 L Thigh", "", "Bip01 L Calf", "Bip01 L Foot" },
                 std::tuple{ 2u, "rightLeg", "Bip01 R Thigh", "", "Bip01 R Calf", "Bip01 R Foot" },
                 std::tuple{ Geometry::LeftHand, "leftHand", "Bip01 L Forearm", "", "Bip01 L Hand", "Bip01 L Hand" },
                 std::tuple{ Geometry::RightHand, "rightHand", "Bip01 R Forearm", "", "Bip01 R Hand", "Bip01 R Hand" },
                 std::tuple{ 4u, "leftArm", "Bip01 L Clavicle", "Bip01 Spine1", "Bip01 L UpperArm", "Bip01 L Forearm" },
                 std::tuple{ 8u, "rightArm", "Bip01 R Clavicle", "Bip01 Spine1", "Bip01 R UpperArm", "Bip01 R Forearm" },
                 std::tuple{ Geometry::Head, "head", "Bip01 Neck", "", "Bip01 Head", "Bip01 Head" },
                 std::tuple{ Geometry::Waist, "waist", "Bip01 Pelvis", "", "Bip01 Spine1", "Bip01 Neck" } })
            if (mask & bit)
            {
                std::string parent, child, next;
                if (animal)
                {
                    const auto& joint = animal->mAnimalCuts.joint(bit);
                    if (joint.mPart < 0)
                        return false;
                    parent = joint.mParent;
                    child = animal->mParts[joint.mPart].mBone;
                    next = joint.mNext;
                }
                else
                {
                    parent = MWPhysics::resolveHumanoidBoneName(*this, parentCanon);
                    if (parent.empty() && fallbackParent[0] != '\0')
                        parent = MWPhysics::resolveHumanoidBoneName(*this, fallbackParent);
                    child = MWPhysics::resolveHumanoidBoneName(*this, childCanon);
                    next = MWPhysics::resolveHumanoidBoneName(*this, nextCanon);
                }
                if (parent.empty() || child.empty() || next.empty() || !liveBones(parent) || !liveBones(child)
                    || !liveBones(next))
                    return false;
                LimbSeveringGeometry::Cut cut;
                cut.bit = bit;
                cut.name = name;
                cut.parent = std::move(parent);
                cut.child = std::move(child);
                cuts.push_back(std::move(cut));
                nextBones.push_back(std::move(next));
            }

        // Child regions must precede parents. Keep the two shins first
        // for the shared leg plane, followed by wrists, then shoulders.
        if (restored)
            for (const auto& cut : cuts)
                if (restored->mask & cut.bit)
                    reconnect(cut.child, cut.parent, (*restored)[cut.bit].childInParent);

        // In some NIFs the limbs are independent animation branches,
        // reparented to the trunk by the physical skeleton (sabre cats,
        // mammoths). Use the same joint graph for the skin and Jolt.
        std::vector<unsigned> partRegions;
        if (animal)
        {
            partRegions.resize(animal->mParts.size());
            for (unsigned i = 0; i < cuts.size(); ++i)
            {
                const int part = animal->mAnimalCuts.joint(cuts[i].bit).mPart;
                if (part >= 0 && static_cast<std::size_t>(part) < partRegions.size())
                    partRegions[part] = i + 1;
            }
            for (std::size_t i = 1; i < partRegions.size(); ++i)
            {
                const int parent = animal->mParts[i].mParent;
                if (!partRegions[i] && parent >= 0 && static_cast<std::size_t>(parent) < partRegions.size())
                    partRegions[i] = partRegions[parent];
            }
        }
        const LimbSeveringGeometry::BoneRegion boneRegion = [&](std::string_view name) {
            if (animal)
            {
                const auto& bind = animal->mBind;
                if (auto node = bind.find(Misc::StringUtils::lowerCase(name)); node != bind.end()
                    && node->second.mOwner >= 0 && static_cast<std::size_t>(node->second.mOwner) < partRegions.size())
                    return partRegions[node->second.mOwner];
            }
            for (unsigned i = 0; i < cuts.size(); ++i)
                if (descendant(name, cuts[i].child))
                    return i + 1;
            return 0u;
        };
        const LimbSeveringGeometry::BoneTargets boneTargets = [&](std::string_view name) {
            unsigned targets = 0;
            for (const auto& cut : cuts)
            {
                // In the stock skeleton both clavicles are children of Neck.
                // A folded shoulder must never become part of a head cut.
                // Some creatures have several links between Neck1 and
                // Head. Include the chain without including its branches.
                const bool parent = cut.bit == Geometry::Head
                    ? Misc::StringUtils::ciEqual(name, cut.parent)
                        || (creature && !animal && descendant(name, cut.parent) && descendant(cut.child, name))
                    : descendant(name, cut.parent);
                if (cut.bit == Geometry::Waist || parent || descendant(name, cut.child))
                    targets |= cut.bit;
            }
            return targets;
        };
        std::vector<std::pair<std::string, unsigned>> fixedSides;
        const unsigned upper = mask & Geometry::Waist;
        const unsigned armSkin = creature && !animal && (mask & Geometry::Head) ? Geometry::ArmSkin : 0u;
        if (upper || armSkin)
        {
            const auto fixSide = [&](std::string_view canonical, unsigned side) {
                std::string name = MWPhysics::resolveHumanoidBoneName(*this, canonical);
                if (!name.empty())
                    fixedSides.emplace_back(std::move(name), side);
            };
            if (animal)
            {
                const auto& joints = animal->mAnimalCuts;
                for (std::size_t i = 0; i < animal->mParts.size(); ++i)
                {
                    const auto& part = animal->mParts[i];
                    const unsigned zone = joints.mZones[i];
                    if (zone & (12u | Geometry::Head))
                        fixedSides.emplace_back(part.mBone, Geometry::Waist);
                    if ((zone & 3u) || part.mIsTail)
                        fixedSides.emplace_back(part.mBone, Geometry::BelowWaist);
                }
            }
            else
            {
                // Match the arm branches before their ancestors. Both
                // clavicles can be children of the neck.
                for (const auto* arm : { "Bip01 L UpperArm", "Bip01 R UpperArm" })
                    fixSide(arm, upper | armSkin);
                if (upper)
                {
                    for (const auto* name : { "Bip01 Neck", "Bip01 L Clavicle", "Bip01 R Clavicle" })
                        fixSide(name, upper);
                    for (const auto* lower : { "Bip01 L Thigh", "Bip01 R Thigh", "Bip01 Tail" })
                        fixSide(lower, Geometry::BelowWaist);
                }
            }
        }
        const LimbSeveringGeometry::BoneTargets distalTargets = [&](std::string_view name) {
            unsigned targets = 0;
            for (std::size_t i = 0; i < cuts.size(); ++i)
                if ((cuts[i].bit & Geometry::Limbs) && (descendant(name, nextBones[i])
                    || (cuts[i].bit == 1u && Misc::StringUtils::ciEqual(name, "Left Ankle"))
                    || (cuts[i].bit == 2u && Misc::StringUtils::ciEqual(name, "Right Ankle"))))
                    targets |= cuts[i].bit;
            for (const auto& [root, side] : fixedSides)
                if (descendant(name, root))
                    return targets | side;
            return targets;
        };
        // An articulated face (e.g. the Ascended Sleeper) can fold
        // tentacles back through the neck plane. Only the skin joining
        // neck and skull is a seam. A separate jaw stays with the head.
        // Follow connected skin even across material seams. In the
        // werewolf mesh the mane and foreleg share a patch, so split
        // its neck at the joint. Humanoid creatures also need this
        // treatment for digitigrade legs and continuous waist skins.
        // The wrist plane lies in the forearm, so hand bone weights alone
        // cannot describe the entire contour across modular sleeves.
        unsigned islandMask = mask & ~Geometry::Hands;
        if (werewolf)
            islandMask &= ~Geometry::Head;
        else if (creature && !animal)
            islandMask &= Geometry::Waist | 3u;
        if (creature && !animal && (mask & Geometry::Head))
        {
            const auto& head = std::find_if(cuts.begin(), cuts.end(),
                [](const auto& cut) { return cut.bit == Geometry::Head; })->child;
            const auto& parts = creature->mParts;
            if (std::any_of(parts.begin(), parts.end(), [&](const auto& part) {
                    return part.mParent >= 0 && Misc::StringUtils::ciEqual(parts[part.mParent].mBone, head);
                }))
                islandMask |= Geometry::Head;
        }
        const float scale = npc ? 1.f : caps.torsoScale;
        for (std::size_t i = 0; i < cuts.size(); ++i)
        {
            auto& cut = cuts[i];
            cut.parentWorld = *posedBones(cut.parent);
            cut.childWorld = *posedBones(cut.child);
            const auto next = *posedBones(nextBones[i]);
            const bool limb = cut.bit & Geometry::Limbs;
            cut.normal = next.getTrans() - (limb ? cut.childWorld : cut.parentWorld).getTrans();
            if (werewolf && (cut.bit & 3u))
            {
                // In the digitigrade stance the ankle points backwards
                // under the thigh. Follow the knee-to-toe axis instead.
                if (const auto toe = posedBones(cut.bit == 1u ? "Bip01 L Toe0" : "Bip01 R Toe0"))
                    cut.normal = toe->getTrans() - cut.childWorld.getTrans();
            }
            if (creature && !animal && limb)
            {
                const bool leg = cut.bit & 3u;
                const std::string side = cut.bit == 1 || cut.bit == 4 ? "L" : "R";
                if (const auto tip = posedBones("Bip01 " + side + (leg ? " Toe0" : " Hand")))
                {
                    auto axis = tip->getTrans() - cut.childWorld.getTrans();
                    const float reach = axis.normalize();
                    // A digitigrade ankle can point back under the thigh.
                    // On the Vermai the short upper arm is also a poor
                    // guide to the direction of the whole limb.
                    if (reach > .01f && (leg || reach > cut.normal.length() * 3.f))
                        cut.normal = axis * (leg ? cut.normal.length() : reach * .62f);
                }
            }
            cut.length = cut.normal.normalize();
            if (cut.length < .1f)
                return false;
            if (animal && limb)
            {
                // In a crouched stance the paw may bend back across a
                // perpendicular cut through its shin. Include the direction
                // of the paw, while keeping the plane through the joint.
                const auto& bind = animal->mBind;
                const auto it = bind.find(Misc::StringUtils::lowerCase(nextBones[i]));
                if (it != bind.end() && it->second.mOwner >= 0)
                {
                    const auto& tip = animal->mParts[it->second.mOwner];
                    osg::Vec3f forward = tip.mCenter * tip.mBindWorld * modelScale - next.getTrans();
                    if (tip.mParent == animal->mAnimalCuts.joint(cut.bit).mPart && forward.normalize() > .1f
                        && forward * cut.normal < .1f)
                    {
                        cut.normal += forward * .7f;
                        cut.normal.normalize();
                    }
                }
            }
            if (cut.bit & Geometry::Hands)
                cut.distance = -.17f * cut.length;
            else if (cut.bit == Geometry::Head)
            {
                cut.distance = cut.length * (animal ? .75f : .5f);
                cut.protectForelegs = animal != nullptr;
            }
            else if (cut.bit & 12u)
            {
                cut.distance = animal ? cut.length * .59f : std::clamp(cut.length * .48f, 3.f * scale, 16.f * scale);
                cut.distal = nextBones[i];
                cut.toDistal = osg::Matrixd::inverse(next);
            }
            else if (cut.bit & 3u)
            {
                osg::Vec3f thigh = cut.childWorld.getTrans() - cut.parentWorld.getTrans();
                const float bend = npc && thigh.normalize() > .1f
                    ? std::clamp((.7f - thigh * cut.normal) / .7f, 0.f, 1.f) : 0.f;
                const bool atFoot = animal && Misc::StringUtils::ciEndsWith(cut.child, " Foot");
                cut.distance = animal || werewolf ? cut.length * (atFoot ? .32f : .18f)
                    : std::clamp(cut.length * (.075f + .165f * bend), .75f * scale, (2.5f + 3.5f * bend) * scale);
            }
            if (creature && !limb)
            {
                const auto& sections = creature->mSections;
                const auto& fit = cut.bit == Geometry::Head ? sections.mNeckFit : sections.mWaistFit;
                if (fit)
                {
                    cut.normal = fit->mNormal;
                    cut.distance = fit->mOffset * modelScale(0, 0);
                    cut.narrowWaist = cut.bit == Geometry::Waist;
                }
            }
            // Preserve a selected plane in its joint frame through later
            // cuts and equipment swaps, regardless of the live orientation.
            const auto* previous = mLimbSevering ? mLimbSevering->find(cut.bit) : nullptr;
            const auto* layout = restored ? restored : mStandaloneCut.get();
            if ((layout && (layout->mask & cut.bit)) || previous)
            {
                // Keep the original frame byte-for-byte, even after many
                // inventory changes or save cycles in far exterior cells.
                cut.frame = previous ? previous->frame : (*layout)[cut.bit];
                if (!cut.applyFrame())
                    return false;
            }
            else
            {
                const osg::Matrixd inverse = osg::Matrixd::inverse(cut.parentWorld);
                cut.frame.childInParent = osg::Matrixd(cut.childWorld) * inverse;
            }
        }

        try
        {
            mLimbSeveringFailure = 2;
            CutSources sources{ mask, posedBones, boneTargets, boneRegion, origin, {}, {} };
            if (!collectCutSources(sources) || sources.snapshots.empty())
                return false;
            // RigGeometry was sampled in the assembled pose. Bring rigid
            // armor, hair and morphed face attachments into that same frame.
            for (auto& snap : sources.snapshots)
            {
                if (dynamic_cast<SceneUtil::RigGeometry*>(snap.sourceDrawable.get()))
                    continue;
                if (creature)
                {
                    // Material wrappers such as __NDL_MultiMtl_Node do
                    // not define a physics link. Use the same named parent
                    // for the bind pose, live attachment and hull refit.
                    auto& path = snap.sourcePath;
                    for (auto node = path.rbegin(); node != path.rend(); ++node)
                    {
                        // TR reuses the same mesh holder name on helmets,
                        // shoulders and belts. Walk up this instance's path
                        // until the named transform is actually on it.
                        const auto& name = (*node)->getName();
                        if (getNode(name) != *node)
                            continue;
                        const auto it = creature->mBind.find(Misc::StringUtils::lowerCase(name));
                        if (it != creature->mBind.end() && it->second.mOwner >= 0)
                        {
                            path.erase(node.base(), path.end());
                            break;
                        }
                    }
                }
                for (auto node = snap.sourcePath.rbegin(); node != snap.sourcePath.rend(); ++node)
                    if (const auto actual = relativeBone((*node)->getName()))
                    {
                        const auto correction = osg::Matrixd::inverse(*actual) * *posedBones((*node)->getName());
                        for (auto& p : *static_cast<osg::Vec3Array*>(snap.geometry->getVertexArray()))
                            p = p * correction;
                        if (auto* normals = dynamic_cast<osg::Vec3Array*>(snap.geometry->getNormalArray()))
                            for (auto& n : *normals)
                                n = osg::Matrixd::transform3x3(n, correction);
                        if (auto* tangents = dynamic_cast<osg::Vec4Array*>(snap.geometry->getTexCoordArray(7)))
                            for (auto& t : *tangents)
                                t = osg::Vec4f(osg::Matrixd::transform3x3(osg::Vec3f(t.x(), t.y(), t.z()), correction), t.w());
                        break;
                    }
            }
            if (!prewarmDecapitationMaterial())
            {
                mLimbSeveringFailure = 11;
                return false;
            }
            const unsigned fresh = freshMask;
            std::unique_ptr<Geometry> prepared;
            unsigned lastFailedCutBit = 0;
            // Keep every existing surface fixed. On a sparse or non-manifold
            // mesh, first reduce the tilt, then try the joint and adjacent
            // cross-sections. No new random draws or detached nodes on retry.
            for (const auto& [strength, offset] : { std::pair{ 1.f, 0.f }, { .45f, 0.f }, { 0.f, 0.f },
                     { 0.f, 1.f }, { 0.f, -1.f }, { 0.f, -1.5f }, { 0.f, 2.f }, { 0.f, 3.f }, { 0.f, 4.f },
                     { 0.f, 5.f }, { 0.f, 8.f } })
            {
                // A cuirass may open into a wide armhole above the belt
                // (female Dragonbone). Find the intact rim slightly lower
                // instead of bridging across the missing chest surface.
                if (offset < -1.f && !(npc && fresh == Geometry::Waist))
                    continue;
                const bool paw = werewolf && (fresh & 3u);
                if (offset > 1.f && ((npc && !paw) || (offset > 2.f && !(animal && (fresh & Geometry::Limbs)))))
                    break;
                auto candidates = cuts;
                if (fresh && !Geometry::placeCuts(candidates, fresh, cutSeed(), strength, offset, scale, animal))
                    continue;
                auto attempt = std::make_unique<Geometry>();
                if (attempt->build(sources.snapshots, std::move(candidates), posedBones, liveBones, boneRegion,
                        boneTargets, distalTargets, mDecapitationCapState, mDecapitationHeadCapState, scale, pelvisBone,
                        islandMask)
                    && !attempt->openCutEdges && !attempt->uncappedOpaqueMeshes && !attempt->seamTearEdges)
                {
                    prepared = std::move(attempt);
                    break;
                }
                mLimbSeveringFailure = attempt->failure ? attempt->failure : 14;
                lastFailedCutBit = attempt->failedCutBit;
                // Only abort early if an unvalidated standalone cut (e.g. a
                // restored legacy decapitation plane) failed — never when an
                // already-validated LimbSevering cut interacts with a tilted fresh cut.
                if (!mLimbSevering && lastFailedCutBit != 0u && (lastFailedCutBit & fresh) == 0u)
                    break;
                if (!fresh || (attempt->failure != 0 && attempt->failure != 4 && attempt->failure != 9
                        && attempt->failure != 10))
                    break;
            }
            if (!prepared)
            {
                if (!restored && !mLimbSevering && lastFailedCutBit != 0u && (lastFailedCutBit & (fresh | 3u)) == 0u)
                    mFailedFixedCutMask |= lastFailedCutBit;
                if (cacheableFailure)
                    mFailedCutMask |= freshMask;
                else if (!restored && isLiveLegFresh)
                {
                    if (mFailedLegPoseHash != legPoseHash)
                        mFailedLegCutMask = 0;
                    mFailedLegCutMask |= freshMask;
                    mFailedLegPoseHash = legPoseHash;
                }
                Log(Debug::Warning) << "Procedural separation unavailable, stage " << mLimbSeveringFailure;
                return false;
            }
            for (const auto& region : prepared->regions)
                mResourceSystem->getSceneManager()->recreateShaders(region);
            for (const auto& cut : prepared->cuts)
                for (const auto& cap : cut.caps)
                    mResourceSystem->getSceneManager()->recreateShaders(cap);
            bindCutDecals(*prepared);
            prepared->prepareDrawBuffers();
            for (const auto& anchor : prepared->anchors)
                if (nodes.find(anchor) == nodes.end())
                    return false;
            for (const auto& cut : prepared->cuts)
                if (nodes.find(cut.parent) == nodes.end() || nodes.find(cut.child) == nodes.end())
                    return false;
            for (const auto& drawable : sources.originals)
                prepared->originals.emplace_back(drawable, 0);
            struct CutAttachRollback
            {
                std::vector<std::pair<osg::Group*, osg::Node*>> added;
                bool committed = false;
                void track(osg::Group* parent, osg::Node* child)
                {
                    if (parent && child)
                        added.emplace_back(parent, child);
                }
                ~CutAttachRollback()
                {
                    if (committed)
                        return;
                    for (auto it = added.rbegin(); it != added.rend(); ++it)
                        it->first->removeChild(it->second);
                }
            } rollback;
            for (std::size_t i = 0; i < prepared->regions.size(); ++i)
            {
                prepared->regions[i]->setNodeMask(0);
                osg::Group* parent = nodes.at(prepared->anchors[i]);
                if (!parent->addChild(prepared->regions[i]))
                    return false;
                rollback.track(parent, prepared->regions[i]);
            }
            for (const auto& cut : prepared->cuts)
            {
                cut.caps[0]->setNodeMask(0);
                cut.caps[1]->setNodeMask(0);
                osg::Group* parentBone = nodes.at(cut.parent);
                osg::Group* childBone = nodes.at(cut.child);
                if (!parentBone->addChild(cut.caps[0]))
                    return false;
                rollback.track(parentBone, cut.caps[0]);
                if (!childBone->addChild(cut.caps[1]))
                    return false;
                rollback.track(childBone, cut.caps[1]);
            }
            for (std::size_t i = 0; i < prepared->cuts.size(); ++i)
            {
                const auto& cut = prepared->cuts[i];
                if (!(cut.bit & Geometry::Hands))
                    continue;
                auto& hand = prepared->hands[cut.bit == Geometry::LeftHand ? 0 : 1];
                hand = new osg::MatrixTransform;
                hand->setName("Brutal Detached " + cut.name);
                hand->setCullingActive(false);
                auto& bone = nodes.at(cut.child);
                const auto paths = mObjectRoot->getParentalNodePaths();
                if (paths.empty())
                    return false;
                const auto liveChild = liveBones(cut.child);
                if (!liveChild)
                    return false;
                osg::Matrixd invRoot;
                if (!invRoot.invert(SceneUtil::computeLocalToWorldUnmasked(paths.front())))
                    return false;
                hand->setMatrix(osg::Matrixd(*liveChild) * invRoot);
                for (auto& node : { prepared->regions[i + 1], cut.caps[1] })
                {
                    bone->removeChild(node);
                    hand->addChild(node);
                }
                if (!mObjectRoot->addChild(hand))
                    return false;
                rollback.track(mObjectRoot, hand);
            }
            // All surfaces and caps now exist, hidden. Publish the entire
            // partition together, after restoring the true original masks.
            mDecapitation.reset();
            mLimbSevering.reset();
            mStandaloneCut.reset();
            commitCutSources(sources);
            for (auto& [node, oldMask] : prepared->originals)
            {
                oldMask = node->getNodeMask();
                node->setNodeMask(0);
            }
            for (const auto& region : prepared->regions)
                region->setNodeMask(~0u);
            for (const auto& cut : prepared->cuts)
                for (const auto& cap : cut.caps)
                    cap->setNodeMask(~0u);
            prepared->committed = true;
            rollback.committed = true;
            prepared->preparationMilliseconds
                = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
            mLimbSevering = std::move(prepared);
            mFailedCutMask &= ~mask;
            mFailedFixedCutMask &= ~mask;
            mFailedLegCutMask &= ~mask;
            mRestoredHeadInNeck.reset();
            mDecapitationFailure = mLimbSeveringFailure = 0;
            refreshDetachedVisibilityNodes();
            return true;
        }
        catch (const std::exception& error)
        {
            Log(Debug::Warning) << "Procedural separation rejected: " << error.what();
            return false;
        }
    }
}
