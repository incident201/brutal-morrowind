#include "actoranimation.hpp"

#include <bit>

#include <components/nifosg/nifloader.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <set>
#include <tuple>
#include <unordered_map>
#include <utility>

#include <osg/BlendFunc>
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

#include <components/resource/imagemanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>

#include <components/sceneutil/attach.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/lightcommon.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/lightutil.hpp>
#include <components/sceneutil/morphgeometry.hpp>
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
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/drawstate.hpp"
#include "../mwmechanics/weapontype.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwphysics/ragdoll.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/ptr.hpp"

#include "actorutil.hpp"
#include "bisection.hpp"
#include "decapitation.hpp"
#include "decapitationplane.hpp"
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
            mGlowUpdater = SceneUtil::addEnchantedGlow(instance, mResourceSystem, *glowColor);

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
                mGlowUpdater = SceneUtil::addEnchantedGlow(weaponNode, mResourceSystem, glowColor);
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
            if (!arrowNode->getNumChildren())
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
            osg::ref_ptr<osg::Node> arrow = mResourceSystem->getSceneManager()->getInstance(model, arrowNode);
            if (!ammo->getClass().getEnchantment(*ammo).empty())
                mGlowUpdater = SceneUtil::addEnchantedGlow(std::move(arrow), mResourceSystem, glowColor);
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
        clearDetachedVisibility();
        clearCutBloodFlow();
        mDecapitation.reset();
        mBisection.reset();
        mLimbSevering.reset();
        for (const auto& [k, v] : mItemLights)
            mInsert->removeChild(v);
    }

    osg::Vec3f ActorAnimation::runAnimation(float duration)
    {
        updateDismembermentState(duration);
        return Animation::runAnimation(duration);
    }

    void ActorAnimation::updateDismembermentState(float dt)
    {
        updateCutBloodFlow(dt);
        const bool allowed = Settings::game().mBrutalDismemberment && Settings::game().mBrutalRagdoll
            && mPtr.getClass().getCreatureStats(mPtr).isDead();
        if (!allowed && cutMask())
            clearCuts();
    }

    bool ActorAnimation::canSeverLegs() const
    {
        return MWPhysics::classifyHumanoidDismemberment(mPtr, this).canSeverLegs;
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
        if (mBisection)
        {
            roots.push_back(mBisection->lower.get());
            roots.push_back(mBisection->upper.get());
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

        osg::StateSet* getOrUpdateFadeStateSet(std::mutex& mutex,
            std::map<osgUtil::CullVisitor*, osg::ref_ptr<osg::StateSet>>& cache, osgUtil::CullVisitor* cv, float alpha)
        {
            std::lock_guard lock(mutex);
            auto& ss = cache[cv];
            if (!ss)
            {
                ss = new osg::StateSet;
                osg::BlendFunc* blendfunc = new osg::BlendFunc;
                ss->setAttributeAndModes(blendfunc, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
                ss->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
                ss->setRenderBinMode(osg::StateSet::OVERRIDE_RENDERBIN_DETAILS);
                ss->addUniform(new osg::Uniform("alpha", alpha), osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
            }
            else
                ss->getUniform("alpha")->set(alpha);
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
            std::map<osgUtil::CullVisitor*, osg::ref_ptr<osg::StateSet>> fadeStates;
        };

        float mTorsoAlpha = 1.f;
        std::map<unsigned, float> mFragmentAlphas;
        std::vector<Entry> mEntries;
        std::map<osgUtil::CullVisitor*, osg::ref_ptr<osg::StateSet>> mTorsoFadeStates;
        std::mutex mFadeMutex;

        void clearGuards()
        {
            for (auto& entry : mEntries)
                if (osg::ref_ptr<osg::Node> node = entry.node.get(); node && entry.guard)
                    node->removeCullCallback(entry.guard);
            mEntries.clear();
            mFragmentAlphas.clear();
        }

        void update(float torsoAlpha, const MWWorld::DetachedFragmentValues& fragmentAlphas,
            const ActorAnimation& owner)
        {
            mTorsoAlpha = torsoAlpha;
            mFragmentAlphas.clear();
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
                osg::ref_ptr<osg::Node> existing = it->node.get();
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
                auto it = std::find_if(mEntries.begin(), mEntries.end(),
                    [rawNode](const Entry& e) { return e.node.get() == rawNode; });
                if (it != mEntries.end())
                {
                    it->fragment = frag;
                    it->alpha = alpha;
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
                const bool fadeTorso = mTorsoAlpha < 1.f;
                if (fadeTorso)
                    cv->pushStateSet(getOrUpdateFadeStateSet(mFadeMutex, mTorsoFadeStates, cv, mTorsoAlpha));
                traverse(root, cv);
                if (fadeTorso)
                    cv->popStateSet();
            }

            for (auto& entry : mEntries)
            {
                if (entry.alpha <= 0.f)
                    continue;
                osg::ref_ptr<osg::Node> node = entry.node.get();
                if (!node || !cv->validNodeMask(*node))
                    continue;
                const osg::NodePathList paths = node->getParentalNodePaths(root);
                const osg::NodePath* chosen = nullptr;
                for (const auto& path : paths)
                {
                    if (path.size() >= 2 && path.front() == root)
                    {
                        chosen = &path;
                        break;
                    }
                }
                if (!chosen)
                    continue;
                osg::Matrix localToRoot;
                for (std::size_t i = 1; i + 1 < chosen->size(); ++i)
                    if (const auto* transform = (*chosen)[i]->asTransform())
                        transform->computeLocalToWorldMatrix(localToRoot, cv);
                osg::ref_ptr<osg::RefMatrix> childMV = new osg::RefMatrix(localToRoot * (*cv->getModelViewMatrix()));
                cv->pushModelViewMatrix(childMV, osg::Transform::RELATIVE_RF);
                const bool fadeFrag = entry.alpha < 1.f;
                if (fadeFrag)
                    cv->pushStateSet(getOrUpdateFadeStateSet(mFadeMutex, entry.fadeStates, cv, entry.alpha));
                {
                    ScopedDetachedCullVisitor scope(cv);
                    node->accept(*cv);
                }
                if (fadeFrag)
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
            = [this](std::string_view name) { return getBoneWorldMatrix(name); };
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
        if (fragment == MWPhysics::Ragdoll::BisectionFragment && mBisection)
            return { mBisection->upper.get() };
        if (mLimbSevering)
            for (std::size_t i = 0; i < mLimbSevering->cuts.size(); ++i)
                if (mLimbSevering->cuts[i].bit == fragment)
                    return { mLimbSevering->regions[i + 1].get(), mLimbSevering->cuts[i].caps[1].get() };
        return {};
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
            clearDetachedVisibility();
            setAlpha(1.f, torsoAlpha);
            return;
        }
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
            if (const auto* node = entry.node.get(); node && std::find(path.begin(), path.end(), node) != path.end())
                return entry.alpha > 0.f;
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
            if (entry.node.valid())
                ++count;
        return count;
    }

    void ActorAnimation::refreshDetachedVisibilityNodes()
    {
        if (!mDismemberedVisibility)
            return;
        if (!mDecapitation && !mBisection && !mLimbSevering)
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
        if (!mLimbSevering)
            return {};
        CutLayout layout;
        layout.mask = cutMask();
        for (const auto& cut : mLimbSevering->cuts)
            layout[cut.bit] = cut.frame;
        return layout.encode();
    }

    bool ActorAnimation::restoreCutLayout(unsigned mask, std::string_view data)
    {
        const auto layout = CutLayout::decode(data, mask);
        return layout && !cutMask() && rebuildCuts(mask, &*layout);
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
        if (mDecapitation)
            return LimbSeveringGeometry::Head;
        return mBisection ? LimbSeveringGeometry::Waist : 0u;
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

    void ActorAnimation::clearCuts()
    {
        clearCutBloodFlow();
        mDecapitation.reset();
        mBisection.reset();
        mLimbSevering.reset();
        mRestoredHeadInNeck.reset();
        mDecapitationFailure = mBisectionFailure = mLimbSeveringFailure = 0;
        refreshDetachedVisibilityNodes();
    }

    bool ActorAnimation::setHeadSevered(bool severed)
    {
        if (severed == isHeadSevered())
            return true;
        if (cutMask() & ~LimbSeveringGeometry::Head)
            return rebuildCuts(cutMask() ^ LimbSeveringGeometry::Head);
        if (!severed)
        {
            clearCuts();
            return true;
        }
        const int previous = mDecapitationFailure;
        const bool result = rebuildSeveredHead();
        if (!result && previous != mDecapitationFailure)
            Log(Debug::Warning) << "Procedural head separation unavailable, stage " << mDecapitationFailure;
        if (result)
        {
            mRestoredHeadInNeck.reset();
            refreshDetachedVisibilityNodes();
        }
        return result;
    }

    bool ActorAnimation::setTorsoSevered(bool severed)
    {
        if (severed == isTorsoSevered())
            return true;
        if (cutMask() & ~LimbSeveringGeometry::Waist)
            return rebuildCuts(cutMask() ^ LimbSeveringGeometry::Waist);
        if (!severed)
        {
            clearCuts();
            return true;
        }
        return rebuildSeveredTorso();
    }

    bool ActorAnimation::setLimbsSevered(unsigned mask)
    {
        if (mask & ~LimbSeveringGeometry::Limbs)
            return false;
        if (mask == getSeveredLimbsMask())
            return true;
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
            const auto world = getBoneWorldMatrix(side ? mDecapitation->headBone : mDecapitation->neckBone);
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
        std::map<std::string, double> out{ { "severed", mBisection ? 1. : 0. }, { "failure", mBisectionFailure } };
        if (mBisection)
        {
            const auto& cut = *mBisection;
            out["sourceTriangles"] = cut.sourceTriangles;
            out["resultTriangles"] = cut.resultTriangles;
            out["capTriangles"] = cut.capTriangles;
            out["capLoops"] = cut.capLoops;
            out["openCutEdges"] = cut.openCutEdges;
            out["seamTearEdges"] = cut.seamTearEdges;
            out["uncappedOpaqueMeshes"] = cut.uncappedOpaqueMeshes;
            out["protectedTriangles"] = cut.protectedTriangles;
            out["articulatedSurfaces"] = cut.articulatedSurfaces;
            out["decalTriangles"] = cut.decalTriangles;
            out["cutDistance"] = cut.cutDistance;
            out["surfaceRadius"] = cut.surfaceRadius;
            out["reconstructionError"] = cut.reconstructionError;
            out["preparationMilliseconds"] = cut.preparationMilliseconds;
            out["lowerAttached"] = cut.lower->getNumParents();
            out["upperAttached"] = cut.upper->getNumParents();
            out["replacedParts"] = cut.originals.size();
        }
        return out;
    }

    std::map<std::string, osg::Vec3f> ActorAnimation::getBisectionSurfacesForAudit() const
    {
        if (mLimbSevering)
            return cutSurfaces(LimbSeveringGeometry::Waist);
        std::map<std::string, osg::Vec3f> out;
        if (!mBisection)
            return out;
        for (unsigned side = 0; side < 2; ++side)
        {
            const auto world = getBoneWorldMatrix(mBisection->anchors[side]);
            if (!world)
                continue;
            const auto u = osg::Matrixf::transform3x3(mBisection->surfaceU[side], *world),
                       v = osg::Matrixf::transform3x3(mBisection->surfaceV[side], *world);
            auto normal = u ^ v;
            normal.normalize();
            const std::string prefix = side ? "upper" : "lower";
            out[prefix + "Center"] = mBisection->surfaceCenters[side] * *world;
            out[prefix + "Normal"] = normal;
            out[prefix + "Radius"] = osg::Vec3f(mBisection->surfaceRadius, 0, 0);
        }
        return out;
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
        return cutSurfaces(LimbSeveringGeometry::Limbs);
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
                const auto world = getBoneWorldMatrix(side ? cut.child : cut.parent);
                if (!world)
                    continue;
                const auto u = osg::Matrixf::transform3x3(cut.surfaceU[side], *world),
                           v = osg::Matrixf::transform3x3(cut.surfaceV[side], *world);
                auto normal = u ^ v;
                normal.normalize();
                const std::string prefix = (cut.bit & LimbSeveringGeometry::Limbs)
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
            bool isMorph = false;
        };

        class CreatureDrawableCollector : public osg::NodeVisitor
        {
        public:
            std::vector<CollectedDrawable> drawables;
            std::set<const osg::Node*> excluded;
            osg::Node* rootNode = nullptr;
            std::set<const osg::Node*> hiddenOriginals;

            template <class Cut> void includeOriginals(const Cut* cut)
            {
                if (cut)
                    for (const auto& [node, mask] : cut->originals)
                        if (mask != 0 && mask != NifOsg::Loader::getHiddenNodeMask())
                            hiddenOriginals.insert(node.get());
            }

            explicit CreatureDrawableCollector(const std::vector<const osg::Node*>& skip)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , excluded(skip.begin(), skip.end())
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
                if ((node.getNodeMask() == 0 && !hiddenOriginals.contains(&node))
                    || node.getNodeMask() == NifOsg::Loader::getHiddenNodeMask() || excluded.contains(&node)
                    || dynamic_cast<SceneUtil::LightSource*>(&node) || isHelperNodeName(node.getName()))
                    return;
                traverse(node);
            }

            void apply(osg::Drawable& drawable) override
            {
                if ((drawable.getNodeMask() == 0 && !hiddenOriginals.contains(&drawable))
                    || drawable.getNodeMask() == NifOsg::Loader::getHiddenNodeMask() || excluded.contains(&drawable)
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
                entry.isMorph = morph != nullptr;
                const auto start = std::find(path.begin(), path.end(), rootNode);
                for (auto it = start; it != path.end(); ++it)
                    if ((!plain || *it != &drawable) && (*it)->getStateSet())
                        entry.statePath.emplace_back(
                            new osg::StateSet(*(*it)->getStateSet(), osg::CopyOp::DEEP_COPY_USERDATA));
                drawables.push_back(std::move(entry));
            }
        };

        bool snapshotCollectedDrawable(const CollectedDrawable& item,
            const DecapitationGeometry::BoneWorld& bones, const osg::Matrixf& rigidCorrection,
            const std::function<bool(const osg::Node*)>& applyCorrectionToNode,
            bool isHair, DecapitationGeometry::Snapshot& out)
        {
            osg::ref_ptr<osg::Geometry> geometry;
            bool world = false;
            if (auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(item.drawable.get()))
            {
                geometry = rig->snapshotWorldGeometry(item.path, bones);
                world = true;
            }
            else if (auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(item.drawable.get()))
            {
                if (!morph->getSourceGeometry())
                    return false;
                geometry = new osg::Geometry(*morph->getSourceGeometry(), osg::CopyOp::DEEP_COPY_ALL);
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
                geometry = new osg::Geometry(*plain, osg::CopyOp::DEEP_COPY_ALL);
            }
            if (!geometry)
                return false;
            auto* v = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray());
            auto* n = dynamic_cast<osg::Vec3Array*>(geometry->getNormalArray());
            if (!v || v->empty())
                return false;
            if (!world)
            {
                osg::Matrixf matrix = SceneUtil::computeLocalToWorldUnmasked(item.path);
                if (applyCorrectionToNode)
                    for (auto* node : item.path)
                        if (applyCorrectionToNode(node))
                        {
                            matrix *= rigidCorrection;
                            break;
                        }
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
            out = DecapitationGeometry::Snapshot{ geometry, isHair, false, item.statePath, item.drawable.get(),
                item.path, false, -1, {}, {}, {}, false };
            out.alphaDecor = DecapitationGeometry::isAlphaDecor(geometry->getStateSet(), item.statePath);
            return true;
        }
    }

    bool ActorAnimation::rebuildSeveredHead(bool prewarmOnly)
    {
        const auto preparationStart = std::chrono::steady_clock::now();
        mDecapitationFailure = 1;
        const auto caps = MWPhysics::classifyHumanoidDismemberment(mPtr, this);
        if (!caps.allowed || !caps.canDecapitate || mBisection || mLimbSevering || !mObjectRoot)
            return false;
        const std::string neckBone = MWPhysics::resolveHumanoidBoneName(*this, "Bip01 Neck");
        const std::string headBone = MWPhysics::resolveHumanoidBoneName(*this, "Bip01 Head");
        if (neckBone.empty() || headBone.empty())
            return false;
        const auto neck = getBoneWorldMatrix(neckBone);
        const auto actualHead = getBoneWorldMatrix(headBone);
        const auto& nodes = getNodeMap();
        const auto neckNode = nodes.find(neckBone);
        const auto headNode = nodes.find(headBone);
        if (!neck || !actualHead || neckNode == nodes.end() || headNode == nodes.end())
            return false;

        const osg::Matrixf head = mDecapitation ? mDecapitation->headInNeck * *neck : *actualHead;
        const osg::Matrixf correction = osg::Matrixf::inverse(*actualHead) * head;
        const osg::Matrixf neckInverse = osg::Matrixf::inverse(*neck);

        using WeakBoneMap = std::unordered_map<std::string, osg::observer_ptr<osg::MatrixTransform>,
            Misc::StringUtils::CiHash, Misc::StringUtils::CiEqual>;
        auto liveNodes = std::make_shared<WeakBoneMap>();
        for (const auto& [name, node] : nodes)
            liveNodes->emplace(name, node.get());
        const DecapitationGeometry::BoneWorld liveBoneWorld
            = [liveNodes](std::string_view name) -> std::optional<osg::Matrixf> {
            const auto found = liveNodes->find(std::string(name));
            osg::ref_ptr<osg::MatrixTransform> node;
            if (found == liveNodes->end() || !found->second.lock(node))
                return {};
            const auto paths = node->getParentalNodePaths();
            if (paths.empty())
                return {};
            return SceneUtil::computeLocalToWorldUnmasked(paths.front());
        };
        const auto isArmOrWingName = [](std::string_view n) {
            const std::string low = Misc::StringUtils::lowerCase(n);
            return low.find("clavicle") != std::string::npos || low.find("upperarm") != std::string::npos
                || low.find("forearm") != std::string::npos || low.find("hand") != std::string::npos
                || low.find("finger") != std::string::npos || low.find("wing") != std::string::npos;
        };
        const auto followsBone = [&](std::string_view name, std::string_view ancestor) {
            const auto found = nodes.find(std::string(name));
            if (found == nodes.end())
                return false;
            const auto paths = found->second->getParentalNodePaths();
            return !paths.empty()
                && std::any_of(paths.front().begin(), paths.front().end(),
                    [&](const osg::Node* n) { return Misc::StringUtils::ciEqual(n->getName(), ancestor); });
        };
        // In Morrowind Bip01 skeletons, L/R Clavicle (both arms) and wings are children of Bip01 Neck.
        // Neck classification must never include arm or wing subtrees.
        const auto followsNeckOnly = [&](std::string_view name) {
            const auto found = nodes.find(std::string(name));
            if (found == nodes.end())
                return false;
            const auto paths = found->second->getParentalNodePaths();
            if (paths.empty())
                return false;
            bool underNeck = false;
            for (const auto* n : paths.front())
            {
                if (Misc::StringUtils::ciEqual(n->getName(), neckBone))
                    underNeck = true;
                if (underNeck && (Misc::StringUtils::ciEqual(n->getName(), headBone) || isArmOrWingName(n->getName())))
                    return false;
            }
            return underNeck;
        };
        const DecapitationGeometry::BoneWorld boneWorld = [&](std::string_view name) -> std::optional<osg::Matrixf> {
            auto world = liveBoneWorld(name);
            if (world && followsBone(name, headBone))
                *world *= correction;
            return world;
        };

        osg::Vec3f cutAxis = head.getTrans() - neck->getTrans();
        const float neckLength = cutAxis.normalize();
        if (neckLength < .1f)
        {
            mDecapitationFailure = 3;
            return false;
        }
        const float scale = std::max(1.f, caps.torsoScale);
        const float maxExtent = 40.f * scale;
        const float maxGap = 4.f * scale;

        try
        {
            mDecapitationFailure = 2;
            CreatureDrawableCollector collector(getDismembermentExcludedRoots());
            collector.includeOriginals(mDecapitation.get());
            collector.includeOriginals(mBisection.get());
            collector.includeOriginals(mLimbSevering.get());
            collector.collect(mObjectRoot.get());

            std::vector<DecapitationGeometry::Snapshot> snapshots;
            std::vector<osg::ref_ptr<osg::Drawable>> replacedDrawables;
            const auto pathHasBone = [](const osg::NodePath& path, std::string_view boneName) {
                return std::any_of(path.begin(), path.end(),
                    [&](const osg::Node* n) { return Misc::StringUtils::ciEqual(n->getName(), boneName); });
            };
            const auto pathHasNeckOnly = [&](const osg::NodePath& path) {
                bool underNeck = false;
                for (const auto* n : path)
                {
                    if (Misc::StringUtils::ciEqual(n->getName(), neckBone))
                        underNeck = true;
                    if (underNeck
                        && (Misc::StringUtils::ciEqual(n->getName(), headBone) || isArmOrWingName(n->getName())))
                        return false;
                }
                return underNeck;
            };
            const auto isHeadNode = [&](const osg::Node* n) { return Misc::StringUtils::ciEqual(n->getName(), headBone); };

            // Collect all skinned drawables touching Head or Neck; the position-welded BFS below
            // welds multi-material neck seams cleanly without tearing unconnected chest/back geometry.
            bool anySkinnedHasHead = false;
            for (const auto& item : collector.drawables)
            {
                if (!item.isRig)
                    continue;
                auto* rig = static_cast<SceneUtil::RigGeometry*>(item.drawable.get());
                for (const auto& name : rig->getInfluencingBoneNames())
                    if (followsBone(name, headBone) && !rig->getVerticesInfluencedBy(name).empty())
                    {
                        anySkinnedHasHead = true;
                        break;
                    }
                if (anySkinnedHasHead)
                    break;
            }

            std::vector<std::set<unsigned short>> snapshotSeedVerts;
            for (const auto& item : collector.drawables)
            {
                if (item.isRig)
                {
                    auto* rig = static_cast<SceneUtil::RigGeometry*>(item.drawable.get());
                    bool hasHead = false, hasNeck = false, hasOther = false;
                    std::set<unsigned short> headVerts, neckOrHeadVerts;
                    std::map<std::string, osg::Matrixf, Misc::StringUtils::CiComp> neckOverrides;
                    for (const auto& name : rig->getInfluencingBoneNames())
                    {
                        const auto verts = rig->getVerticesInfluencedBy(name);
                        if (verts.empty())
                            continue;
                        const bool isH = followsBone(name, headBone);
                        const bool isN = !isH && followsNeckOnly(name);
                        if (isH)
                        {
                            hasHead = true;
                            headVerts.insert(verts.begin(), verts.end());
                            neckOrHeadVerts.insert(verts.begin(), verts.end());
                            if (const auto w = boneWorld(name))
                                neckOverrides.emplace(name, *w * neckInverse);
                        }
                        else if (isN)
                        {
                            hasNeck = true;
                            neckOrHeadVerts.insert(verts.begin(), verts.end());
                        }
                        else
                        {
                            hasOther = true;
                        }
                    }
                    if (!hasHead && !hasNeck)
                        continue;
                    if (hasHead && !hasNeck && !hasOther)
                    {
                        DecapitationGeometry::Snapshot snap;
                        if (!snapshotCollectedDrawable(item, boneWorld, correction, isHeadNode, true, snap))
                            return false;
                        snapshots.push_back(std::move(snap));
                        snapshotSeedVerts.emplace_back();
                        replacedDrawables.push_back(item.drawable);
                        continue;
                    }
                    DecapitationGeometry::Snapshot snap;
                    if (!snapshotCollectedDrawable(item, boneWorld, correction, isHeadNode, false, snap))
                        return false;
                    const auto* vertices = static_cast<const osg::Vec3Array*>(snap.geometry->getVertexArray());
                    if (!hasHead)
                    {
                        float maxDist = std::numeric_limits<float>::lowest();
                        for (auto idx : neckOrHeadVerts)
                            if (idx < vertices->size())
                                maxDist = std::max(maxDist, ((*vertices)[idx] - neck->getTrans()) * cutAxis);
                        if (maxDist < -.5f * scale)
                            continue;
                    }
                    snap.bodySkin = true;
                    snap.liveBones = liveBoneWorld;
                    snap.neckBoneOverrides = std::move(neckOverrides);
                    snap.neckVertices.assign(vertices->size(), false);
                    for (auto idx : neckOrHeadVerts)
                        if (idx < snap.neckVertices.size())
                            snap.neckVertices[idx] = true;
                    const auto& seedSet = anySkinnedHasHead ? headVerts : neckOrHeadVerts;
                    osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> tris;
                    snap.geometry->accept(tris);
                    for (const auto& tri : tris.triangles)
                        if (tri[0] < vertices->size() && tri[1] < vertices->size() && tri[2] < vertices->size()
                            && (seedSet.count(tri[0]) || seedSet.count(tri[1]) || seedSet.count(tri[2])))
                        {
                            snap.neckVertices[tri[0]] = true;
                            snap.neckVertices[tri[1]] = true;
                            snap.neckVertices[tri[2]] = true;
                        }
                    snapshots.push_back(std::move(snap));
                    snapshotSeedVerts.push_back(seedSet);
                    replacedDrawables.push_back(item.drawable);
                }
                else if (pathHasBone(item.path, headBone))
                {
                    DecapitationGeometry::Snapshot snap;
                    if (!snapshotCollectedDrawable(item, boneWorld, correction, isHeadNode, true, snap))
                        return false;
                    snapshots.push_back(std::move(snap));
                    snapshotSeedVerts.emplace_back();
                    replacedDrawables.push_back(item.drawable);
                }
                else if (pathHasNeckOnly(item.path))
                {
                    DecapitationGeometry::Snapshot snap;
                    if (!snapshotCollectedDrawable(item, boneWorld, correction, isHeadNode, false, snap))
                        return false;
                    snapshots.push_back(std::move(snap));
                    snapshotSeedVerts.emplace_back();
                    replacedDrawables.push_back(item.drawable);
                }
            }

            if (snapshots.empty())
                return false;
            mDecapitationFailure = 11;
            if (!prewarmDecapitationMaterial())
                return false;

            std::vector<std::array<osg::Vec3f, 3>> neckTriangles;
            std::vector<osg::Vec3f> neckPoints;
            const auto gatherNeckTriangles = [&](bool includeAlpha) {
                neckTriangles.clear();
                neckPoints.clear();
                for (const auto& snapshot : snapshots)
                {
                    if (snapshot.hair || snapshot.helmet)
                        continue;
                    if (!includeAlpha && snapshot.alphaDecor)
                        continue;
                    const auto* vertices = dynamic_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray());
                    if (!vertices)
                        continue;
                    osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> triangles;
                    snapshot.geometry->accept(triangles);
                    for (const auto& triangle : triangles.triangles)
                    {
                        if (triangle[0] >= vertices->size() || triangle[1] >= vertices->size()
                            || triangle[2] >= vertices->size())
                            continue;
                        if (snapshot.bodySkin && !snapshot.neckVertices[triangle[0]]
                            && !snapshot.neckVertices[triangle[1]] && !snapshot.neckVertices[triangle[2]])
                            continue;
                        neckTriangles.push_back(
                            { (*vertices)[triangle[0]], (*vertices)[triangle[1]], (*vertices)[triangle[2]] });
                        for (unsigned idx : triangle)
                            neckPoints.push_back((*vertices)[idx]);
                    }
                }
            };
            gatherNeckTriangles(false);
            if (neckTriangles.empty())
                gatherNeckTriangles(true);
            if (neckTriangles.empty())
            {
                mDecapitationFailure = 4;
                return false;
            }

            // Prebuild one position-welded connectivity graph across all bodySkin snapshots
            // (bridging both UV seams and multi-material neck seams).
            using QPt = std::tuple<long long, long long, long long>;
            const auto quantPt = [](const osg::Vec3f& p) -> QPt {
                return { std::llround(p.x() * 20.0), std::llround(p.y() * 20.0), std::llround(p.z() * 20.0) };
            };
            std::map<QPt, unsigned> weldedIds;
            std::vector<osg::Vec3f> weldedPos;
            std::vector<std::vector<std::pair<std::size_t, unsigned>>> weldedMembers;
            std::vector<std::vector<unsigned>> weldedAdj;
            std::vector<unsigned> weldedSeeds;
            for (std::size_t si = 0; si < snapshots.size(); ++si)
            {
                const auto& snap = snapshots[si];
                if (!snap.bodySkin)
                    continue;
                const auto* vertices = dynamic_cast<const osg::Vec3Array*>(snap.geometry->getVertexArray());
                if (!vertices || vertices->empty())
                    continue;
                const std::size_t nVerts = vertices->size();
                std::vector<unsigned> vToNode(nVerts, 0);
                for (std::size_t vi = 0; vi < nVerts; ++vi)
                {
                    const QPt q = quantPt((*vertices)[vi]);
                    auto [it, inserted] = weldedIds.emplace(q, static_cast<unsigned>(weldedPos.size()));
                    if (inserted)
                    {
                        weldedPos.push_back((*vertices)[vi]);
                        weldedMembers.emplace_back();
                        weldedAdj.emplace_back();
                    }
                    const unsigned nid = it->second;
                    vToNode[vi] = nid;
                    weldedMembers[nid].emplace_back(si, static_cast<unsigned>(vi));
                    if (vi <= std::numeric_limits<unsigned short>::max()
                        && snapshotSeedVerts[si].count(static_cast<unsigned short>(vi)))
                        weldedSeeds.push_back(nid);
                }
                osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> tris;
                snap.geometry->accept(tris);
                for (const auto& tri : tris.triangles)
                {
                    if (tri[0] >= nVerts || tri[1] >= nVerts || tri[2] >= nVerts)
                        continue;
                    const unsigned a = vToNode[tri[0]], b = vToNode[tri[1]], c = vToNode[tri[2]];
                    if (a != b) { weldedAdj[a].push_back(b); weldedAdj[b].push_back(a); }
                    if (b != c) { weldedAdj[b].push_back(c); weldedAdj[c].push_back(b); }
                    if (c != a) { weldedAdj[c].push_back(a); weldedAdj[a].push_back(c); }
                }
            }

            // Flood-fill neckVertices from head seeds across all position-welded edges on the head
            // side of the candidate cut plane so the clip mask boundary never tears across the plane.
            const auto updatePlaneMasks = [&](const osg::Vec3f& normal, float distance) {
                if (weldedPos.empty() || weldedSeeds.empty())
                    return;
                const osg::Vec3f planeCenter = neck->getTrans() + normal * distance;
                std::vector<bool> visited(weldedPos.size(), false);
                std::vector<unsigned> queue;
                queue.reserve(weldedPos.size());
                for (unsigned nid : weldedSeeds)
                {
                    if (!visited[nid])
                    {
                        visited[nid] = true;
                        queue.push_back(nid);
                    }
                }
                for (std::size_t qi = 0; qi < queue.size(); ++qi)
                {
                    const unsigned u = queue[qi];
                    for (unsigned v : weldedAdj[u])
                    {
                        if (visited[v])
                            continue;
                        if (((weldedPos[v] - planeCenter) * normal) > -0.25f)
                        {
                            visited[v] = true;
                            queue.push_back(v);
                        }
                    }
                }
                for (std::size_t si = 0; si < snapshots.size(); ++si)
                    if (snapshots[si].bodySkin)
                        std::fill(snapshots[si].neckVertices.begin(), snapshots[si].neckVertices.end(), false);
                for (unsigned nid = 0; nid < weldedPos.size(); ++nid)
                    if (visited[nid])
                        for (const auto& [si, vi] : weldedMembers[nid])
                            if (vi < snapshots[si].neckVertices.size())
                                snapshots[si].neckVertices[vi] = true;
            };

            std::unique_ptr<DecapitationGeometry> bestFallback;
            std::size_t bestFallbackScore = std::numeric_limits<std::size_t>::max();
            const auto tryBuild = [&](const osg::Vec3f& normal, float distance, bool allowGapClosing,
                                      bool requireZeroTears) -> std::unique_ptr<DecapitationGeometry> {
                updatePlaneMasks(normal, distance);
                auto candidate = std::make_unique<DecapitationGeometry>();
                candidate->lower->setName("Brutal Decapitation Lower");
                candidate->upper->setName("Brutal Decapitation Upper");
                if (candidate->build(snapshots, *neck, head, mDecapitationCapState, distance, normal,
                        mDecapitationHeadCapState, scale, neckBone, headBone, allowGapClosing,
                        requireZeroTears && !allowGapClosing))
                {
                    const auto score = candidate->openCutEdges + candidate->seamTearEdges
                        + candidate->uncappedOpaqueMeshes * 10;
                    if (requireZeroTears && score != 0)
                    {
                        if (score < bestFallbackScore)
                        {
                            bestFallbackScore = score;
                            bestFallback = std::move(candidate);
                        }
                        return nullptr;
                    }
                    return candidate;
                }
                mDecapitationFailure = candidate->failure ? candidate->failure : 12;
                return nullptr;
            };

            // Candidate axes: primary Neck->Head, plus Spine1->Head for hunched creatures whose upper
            // back rises above the horizontal Neck plane (e.g. scamp, corprus_lame, draugr, riekling).
            std::vector<osg::Vec3f> candidateAxes{ cutAxis };
            const std::string spineBoneName = MWPhysics::resolveHumanoidBoneName(*this, "Bip01 Spine1");
            if (!spineBoneName.empty())
            {
                if (const auto spineMat = getBoneWorldMatrix(spineBoneName))
                {
                    osg::Vec3f spineHeadAxis = head.getTrans() - spineMat->getTrans();
                    if (spineHeadAxis.normalize() > 1e-3f && (spineHeadAxis * cutAxis) > 0.25f
                        && (spineHeadAxis * cutAxis) < 0.995f)
                        candidateAxes.push_back(spineHeadAxis);
                }
            }

            std::unique_ptr<DecapitationGeometry> prepared;
            constexpr float fracs[] = { .5f, .6f, .4f, .7f, .3f, .8f, .2f, .9f, .1f, .05f, .95f, 1.0f, 0.f, -.15f };
            // Pass 1: strictly closed & zero seam tears (no gap closing) across primary/tilted axes & anatomical planes.
            // Pass 2: allow gap closing, still requiring zero open edges & zero seam tears across all axes & planes.
            // Retain the best pass-2 fallback instead of building those candidates again.
            for (const auto& [allowGap, zeroTears] : std::array<std::pair<bool, bool>, 2>{
                     { { false, true }, { true, true } } })
            {
                const float passGap = allowGap ? maxGap : 0.f;
                for (const auto& ax : candidateAxes)
                {
                    for (float frac : fracs)
                    {
                        const float d = neckLength * frac;
                        if (!hasClosedCutContour(neckTriangles, neck->getTrans() + ax * d, ax, maxExtent, passGap))
                            continue;
                        if (auto candidate = tryBuild(ax, d, allowGap, zeroTears))
                        {
                            prepared = std::move(candidate);
                            break;
                        }
                    }
                    if (prepared)
                        break;
                }
                if (prepared)
                    break;
                AnatomicalCutPlane posed;
                if (selectAnatomicalCutPlane(neck->getTrans(), head.getTrans(),
                        osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), head),
                        osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), *neck),
                        osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), head), {}, neckPoints, {}, posed,
                        [&](const osg::Vec3f& normal, float distance) {
                            if (!hasClosedCutContour(
                                    neckTriangles, neck->getTrans() + normal * distance, normal, maxExtent, passGap))
                                return false;
                            auto candidate = tryBuild(normal, distance, allowGap, zeroTears);
                            if (!candidate)
                                return false;
                            prepared = std::move(candidate);
                            return true;
                        }))
                    break;
            }
            if (!prepared)
                prepared = std::move(bestFallback);
            if (!prepared)
            {
                if (!mDecapitationFailure)
                    mDecapitationFailure = 13;
                return false;
            }
            mResourceSystem->getSceneManager()->recreateShaders(prepared->lower);
            mResourceSystem->getSceneManager()->recreateShaders(prepared->upper);
            if (!prewarmOnly)
                transferCreatureBloodDecalsToHead(*prepared, true);
            prepared->prepareDrawBuffers();
            if (prewarmOnly)
                return true;
            if (mDecapitation)
                mDecapitation->restore();
            for (const auto& drawable : replacedDrawables)
            {
                prepared->originals.emplace_back(drawable, drawable->getNodeMask());
                drawable->setNodeMask(0);
            }
            neckNode->second->addChild(prepared->lower);
            headNode->second->addChild(prepared->upper);
            prepared->committed = true;
            prepared->preparationMilliseconds = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - preparationStart).count();
            mDecapitation = std::move(prepared);
            mDecapitationFailure = 0;
            return true;
        }
        catch (const std::exception& error)
        {
            if (!prewarmOnly)
                Log(Debug::Warning) << "Procedural creature head separation rejected: " << error.what();
            return false;
        }
    }

    bool ActorAnimation::rebuildSeveredTorso()
    {
        const auto started = std::chrono::steady_clock::now();
        mBisectionFailure = 1;
        const auto caps = MWPhysics::classifyHumanoidDismemberment(mPtr, this);
        if (!caps.allowed || !caps.canBisect || mDecapitation || mLimbSevering || !mObjectRoot)
            return false;
        const std::string pelvisBone = MWPhysics::resolveHumanoidBoneName(*this, "Bip01 Pelvis");
        const std::string spineBone = MWPhysics::resolveHumanoidBoneName(*this, "Bip01 Spine1");
        const std::string neckBone = MWPhysics::resolveHumanoidBoneName(*this, "Bip01 Neck");
        if (pelvisBone.empty() || spineBone.empty() || neckBone.empty())
            return false;
        const auto pelvis = getBoneWorldMatrix(pelvisBone);
        const auto actualSpine = getBoneWorldMatrix(spineBone);
        const auto actualNeck = getBoneWorldMatrix(neckBone);
        const auto& nodes = getNodeMap();
        const auto lowerNode = nodes.find(pelvisBone);
        const auto upperNode = nodes.find(spineBone);
        if (!pelvis || !actualSpine || !actualNeck || lowerNode == nodes.end() || upperNode == nodes.end())
            return false;
        const osg::Matrixf spine = mBisection ? mBisection->spineInPelvis * *pelvis : *actualSpine;
        const osg::Matrixf correction = osg::Matrixf::inverse(*actualSpine) * spine;
        osg::Vec3f axis = ((*actualNeck) * correction).getTrans() - pelvis->getTrans();
        if (axis.normalize() < .1f)
            return false;

        using WeakBoneMap = std::unordered_map<std::string, osg::observer_ptr<osg::MatrixTransform>,
            Misc::StringUtils::CiHash, Misc::StringUtils::CiEqual>;
        auto liveNodes = std::make_shared<WeakBoneMap>();
        for (const auto& [name, node] : nodes)
            liveNodes->emplace(name, node.get());
        const BisectionGeometry::BoneWorld liveBoneWorld
            = [liveNodes](std::string_view name) -> std::optional<osg::Matrixf> {
            const auto found = liveNodes->find(std::string(name));
            osg::ref_ptr<osg::MatrixTransform> node;
            if (found == liveNodes->end() || !found->second.lock(node))
                return {};
            const auto paths = node->getParentalNodePaths();
            if (paths.empty())
                return {};
            return SceneUtil::computeLocalToWorldUnmasked(paths.front());
        };
        const BisectionGeometry::BoneSide boneSide = [&](std::string_view name) {
            const auto found = nodes.find(std::string(name));
            if (found == nodes.end())
                return -1;
            const auto paths = found->second->getParentalNodePaths();
            if (paths.empty())
                return -1;
            for (const auto* node : paths.front())
                if (Misc::StringUtils::ciEqual(node->getName(), spineBone))
                    return 1;
            return 0;
        };
        const BisectionGeometry::BoneWorld boneWorld = [&](std::string_view name) -> std::optional<osg::Matrixf> {
            auto matrix = liveBoneWorld(name);
            if (matrix && boneSide(name) == 1)
                *matrix *= correction;
            return matrix;
        };
        std::vector<std::string> upperGuardBones, lowerGuardBones;
        for (std::string_view canonical : { "Bip01 L Clavicle", "Bip01 R Clavicle", "Bip01 L UpperArm",
                 "Bip01 R UpperArm", "Bip01 Neck" })
            if (std::string b = MWPhysics::resolveHumanoidBoneName(*this, canonical); !b.empty())
                upperGuardBones.push_back(std::move(b));
        for (std::string_view canonical : { "Bip01 L Thigh", "Bip01 R Thigh", "Bip01 Tail", "Bip01 Tail1",
                 "Bip01 Tail2", "Bip01 Tail3", "Bip01 Tail4" })
            if (std::string b = MWPhysics::resolveHumanoidBoneName(*this, canonical); !b.empty())
                lowerGuardBones.push_back(std::move(b));
        const BisectionGeometry::LimbSide limbSide = [&](std::string_view name) {
            const auto found = nodes.find(std::string(name));
            if (found == nodes.end())
                return -1;
            const auto paths = found->second->getParentalNodePaths();
            if (paths.empty())
                return -1;
            for (const auto* node : paths.front())
            {
                for (const auto& upper : upperGuardBones)
                    if (Misc::StringUtils::ciEqual(node->getName(), upper))
                        return 1;
                for (const auto& lower : lowerGuardBones)
                    if (Misc::StringUtils::ciEqual(node->getName(), lower))
                        return 0;
            }
            return -1;
        };
        const float scale = std::max(1.f, caps.torsoScale);
        // Some rigs (e.g. pc_minotaur_01/02) place Bip01 Spine1 directly on Bip01 Pelvis inside the thighs.
        // Detect coincident Pelvis/Spine1 and prefer cutting near Bip01 Spine2 where the waist ring is closed.
        float preferredOffset = 0.f;
        if ((spine.getTrans() - pelvis->getTrans()).length() < 2.f * scale)
        {
            const std::string spine2Bone = MWPhysics::resolveHumanoidBoneName(*this, "Bip01 Spine2");
            if (!spine2Bone.empty())
            {
                if (const auto actualSpine2 = getBoneWorldMatrix(spine2Bone))
                {
                    const float spine2Dist = (((*actualSpine2) * correction).getTrans() - spine.getTrans()) * axis;
                    if (std::isfinite(spine2Dist) && spine2Dist > 4.f * scale && spine2Dist < 60.f * scale)
                        preferredOffset = spine2Dist;
                }
            }
        }

        try
        {
            mBisectionFailure = 2;
            CreatureDrawableCollector collector(getDismembermentExcludedRoots());
            collector.includeOriginals(mDecapitation.get());
            collector.includeOriginals(mBisection.get());
            collector.includeOriginals(mLimbSevering.get());
            collector.collect(mObjectRoot.get());

            std::vector<DecapitationGeometry::Snapshot> snapshots;
            std::vector<osg::ref_ptr<osg::Drawable>> replacedDrawables;
            const auto isSpineNode
                = [&](const osg::Node* n) { return Misc::StringUtils::ciEqual(n->getName(), spineBone); };
            const float band = std::max(4.f * scale, preferredOffset + 6.f * scale);

            for (const auto& item : collector.drawables)
            {
                if (item.isMorph)
                    continue;
                if (item.isRig)
                {
                    auto* rig = static_cast<SceneUtil::RigGeometry*>(item.drawable.get());
                    unsigned branches = 0;
                    bool hasCentral = false;
                    for (const auto& name : rig->getInfluencingBoneNames())
                    {
                        if (rig->getVerticesInfluencedBy(name).empty())
                            continue;
                        const int side = boneSide(name);
                        if (side < 0)
                            continue;
                        branches |= 1u << side;
                        if (limbSide(name) < 0)
                            hasCentral = true;
                    }
                    if (branches != 3 && !hasCentral)
                        continue;
                    DecapitationGeometry::Snapshot snap;
                    if (!snapshotCollectedDrawable(item, boneWorld, correction, isSpineNode, false, snap))
                        return false;
                    if (branches != 3)
                    {
                        const auto* verts = static_cast<const osg::Vec3Array*>(snap.geometry->getVertexArray());
                        float lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
                        for (const auto& v : *verts)
                        {
                            const float d = (v - spine.getTrans()) * axis;
                            lo = std::min(lo, d);
                            hi = std::max(hi, d);
                        }
                        if (lo > band || hi < -band)
                            continue;
                    }
                    snapshots.push_back(std::move(snap));
                    replacedDrawables.push_back(item.drawable);
                }
                else
                {
                    // Skip rigid meshes attached to head/arms/legs/tail.
                    bool onLimbOrHead = false;
                    for (const auto* node : item.path)
                    {
                        if (limbSide(node->getName()) >= 0)
                        {
                            onLimbOrHead = true;
                            break;
                        }
                    }
                    if (onLimbOrHead)
                        continue;
                    DecapitationGeometry::Snapshot snap;
                    if (!snapshotCollectedDrawable(item, boneWorld, correction, isSpineNode, false, snap))
                        return false;
                    const auto* verts = static_cast<const osg::Vec3Array*>(snap.geometry->getVertexArray());
                    float lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
                    for (const auto& v : *verts)
                    {
                        const float d = (v - spine.getTrans()) * axis;
                        lo = std::min(lo, d);
                        hi = std::max(hi, d);
                    }
                    if (lo > band || hi < -band)
                        continue;
                    snapshots.push_back(std::move(snap));
                    replacedDrawables.push_back(item.drawable);
                }
            }

            if (snapshots.empty())
                return false;
            if (!prewarmDecapitationMaterial())
            {
                mBisectionFailure = 11;
                return false;
            }
            std::vector<float> candidateOffsets;
            if (preferredOffset > 0.f)
            {
                for (float delta : { 0.f, -2.f, 2.f, -4.f, 4.f, -8.f, 8.f })
                    candidateOffsets.push_back(preferredOffset + delta * scale);
            }
            for (float baseOffset : { 0.f, .125f, -.125f, .5f, -.5f, 1.f, -1.f, 2.f, -2.f, 3.5f, -3.5f, 5.f, -5.f,
                     8.f, -8.f, 12.f, 16.f, 20.f, 24.f, 28.f, 32.f })
                candidateOffsets.push_back(baseOffset * scale);
            std::unique_ptr<BisectionGeometry> prepared;
            for (bool allowGapClosing : { false, true })
            {
                for (float offset : candidateOffsets)
                {
                    auto candidate = std::make_unique<BisectionGeometry>();
                    if (candidate->build(snapshots, boneWorld, liveBoneWorld, boneSide, limbSide, *pelvis, spine, axis,
                            offset, mDecapitationCapState, mDecapitationHeadCapState, scale, pelvisBone,
                            spineBone, allowGapClosing))
                    {
                        prepared = std::move(candidate);
                        break;
                    }
                    mBisectionFailure = candidate->failure;
                }
                if (prepared)
                    break;
            }
            if (!prepared)
            {
                Log(Debug::Warning) << "Procedural creature waist separation unavailable, stage "
                                    << mBisectionFailure;
                return false;
            }
            mResourceSystem->getSceneManager()->recreateShaders(prepared->lower);
            mResourceSystem->getSceneManager()->recreateShaders(prepared->upper);
            transferCreatureBloodDecalsToTorso(*prepared, true);
            prepared->prepareDrawBuffers();
            if (mBisection)
                mBisection->restore();
            for (const auto& drawable : replacedDrawables)
            {
                prepared->originals.emplace_back(drawable, drawable->getNodeMask());
                drawable->setNodeMask(0);
            }
            lowerNode->second->addChild(prepared->lower);
            upperNode->second->addChild(prepared->upper);
            prepared->committed = true;
            prepared->preparationMilliseconds
                = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
            mBisection = std::move(prepared);
            mBisectionFailure = 0;
            refreshDetachedVisibilityNodes();
            return true;
        }
        catch (const std::exception& error)
        {
            Log(Debug::Warning) << "Procedural creature waist separation rejected: " << error.what();
            return false;
        }
    }

    bool ActorAnimation::collectCutSources(CutSources& out)
    {
        CreatureDrawableCollector collector(getDismembermentExcludedRoots());
        collector.includeOriginals(mDecapitation.get());
        collector.includeOriginals(mBisection.get());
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
            if (!snapshotCollectedDrawable(item, out.posed, osg::Matrixf::identity(), {}, false, snap))
                return false;
            out.snapshots.push_back(std::move(snap));
            out.originals.emplace_back(item.drawable);
        }
        return true;
    }

    void ActorAnimation::bindCutDecals(LimbSeveringGeometry& geometry)
    {
        transferCreatureBloodDecalsToLimbs(geometry, true);
    }

    bool ActorAnimation::rebuildCuts(unsigned mask, const CutLayout* restored)
    {
        const auto started = std::chrono::steady_clock::now();
        mLimbSeveringFailure = 1;
        const auto caps = MWPhysics::classifyHumanoidDismemberment(mPtr, this);
        if (!mask || (mask & ~63u) || !caps.allowed || !mObjectRoot
            || ((mask & LimbSeveringGeometry::Head) && !caps.canDecapitate)
            || ((mask & LimbSeveringGeometry::Waist) && !caps.canBisect)
            || ((mask & 3u) && !caps.canSeverLegs && !(getSeveredLimbsMask() & 3u)) || ((mask & 12u) && !caps.canSeverArms))
            return false;
        const std::string pelvisBone = MWPhysics::resolveHumanoidBoneName(*this, "Bip01 Pelvis");
        if (pelvisBone.empty())
            return false;
        const auto& nodes = getNodeMap();
        using WeakBoneMap = std::unordered_map<std::string, osg::observer_ptr<osg::MatrixTransform>,
            Misc::StringUtils::CiHash, Misc::StringUtils::CiEqual>;
        auto liveNodes = std::make_shared<WeakBoneMap>();
        for (const auto& [name, node] : nodes)
            liveNodes->emplace(name, node.get());
        const LimbSeveringGeometry::BoneWorld liveBones
            = [liveNodes](std::string_view name) -> std::optional<osg::Matrixf> {
            const auto found = liveNodes->find(std::string(name));
            osg::ref_ptr<osg::MatrixTransform> node;
            if (found == liveNodes->end() || !found->second.lock(node))
                return {};
            const auto paths = node->getParentalNodePaths();
            if (paths.empty())
                return {};
            return SceneUtil::computeLocalToWorldUnmasked(paths.front());
        };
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
            const auto actual = liveBones(child), pivot = liveBones(parent);
            if (actual && pivot)
                joins.push_back({ child, osg::Matrixd::inverse(*actual) * local * *pivot });
        };
        if (mLimbSevering)
            for (const auto& cut : mLimbSevering->cuts)
                reconnect(cut.child, cut.parent, cut.frame.childInParent);
        if (mDecapitation)
            reconnect(mDecapitation->headBone, mDecapitation->neckBone, mDecapitation->headInNeck);
        if (mBisection)
            reconnect(mBisection->anchors[1], mBisection->anchors[0], mBisection->spineInPelvis);
        const Geometry::BoneWorld posedBones = [&](std::string_view name) -> std::optional<osg::Matrixf> {
            const auto actual = liveBones(name);
            if (!actual)
                return {};
            osg::Matrixd matrix(*actual);
            for (const auto& join : joins)
                if (descendant(name, join.child))
                    matrix *= join.correction;
            return osg::Matrixf(matrix);
        };

        std::vector<LimbSeveringGeometry::Cut> cuts;
        std::vector<std::string> nextBones;
        for (const auto& [bit, name, parentCanon, fallbackParent, childCanon, nextCanon] : {
                 std::tuple{ 1u, "leftLeg", "Bip01 L Thigh", "", "Bip01 L Calf", "Bip01 L Foot" },
                 std::tuple{ 2u, "rightLeg", "Bip01 R Thigh", "", "Bip01 R Calf", "Bip01 R Foot" },
                 std::tuple{ 4u, "leftArm", "Bip01 L Clavicle", "Bip01 Spine1", "Bip01 L UpperArm", "Bip01 L Forearm" },
                 std::tuple{ 8u, "rightArm", "Bip01 R Clavicle", "Bip01 Spine1", "Bip01 R UpperArm", "Bip01 R Forearm" },
                 std::tuple{ Geometry::Head, "head", "Bip01 Neck", "", "Bip01 Head", "Bip01 Head" },
                 std::tuple{ Geometry::Waist, "waist", "Bip01 Pelvis", "", "Bip01 Spine1", "Bip01 Neck" } })
            if (mask & bit)
            {
                std::string parent = MWPhysics::resolveHumanoidBoneName(*this, parentCanon);
                if (parent.empty() && fallbackParent[0] != '\0')
                    parent = MWPhysics::resolveHumanoidBoneName(*this, fallbackParent);
                std::string child = MWPhysics::resolveHumanoidBoneName(*this, childCanon);
                std::string next = MWPhysics::resolveHumanoidBoneName(*this, nextCanon);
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

        if (restored)
            for (const auto& cut : cuts)
                reconnect(cut.child, cut.parent, (*restored)[cut.bit].childInParent);

        const LimbSeveringGeometry::BoneRegion boneRegion = [&](std::string_view name) {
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
                const bool parent = cut.bit == Geometry::Head ? Misc::StringUtils::ciEqual(name, cut.parent)
                                                              : descendant(name, cut.parent);
                if (cut.bit == Geometry::Waist || parent || descendant(name, cut.child))
                    targets |= cut.bit;
            }
            return targets;
        };
        const LimbSeveringGeometry::BoneTargets distalTargets = [&](std::string_view name) {
            unsigned targets = 0;
            for (std::size_t i = 0; i < cuts.size(); ++i)
                if ((cuts[i].bit & Geometry::Limbs) && (descendant(name, nextBones[i])
                    || (cuts[i].bit == 1u && Misc::StringUtils::ciEqual(name, "Left Ankle"))
                    || (cuts[i].bit == 2u && Misc::StringUtils::ciEqual(name, "Right Ankle"))))
                    targets |= cuts[i].bit;
            if (mask & Geometry::Waist)
            {
                for (const auto* upper : { "Bip01 Neck", "Bip01 L Clavicle", "Bip01 R Clavicle",
                         "Bip01 L UpperArm", "Bip01 R UpperArm" })
                    if (descendant(name, upper))
                        return targets | Geometry::Waist;
                for (const auto* lower : { "Bip01 L Thigh", "Bip01 R Thigh", "Bip01 Tail" })
                    if (descendant(name, lower))
                        return targets | Geometry::BelowWaist;
            }
            return targets;
        };
        const bool npc = mPtr.getClass().isNpc();
        const float scale = npc ? 1.f : std::max(1.f, caps.torsoScale);
        for (std::size_t i = 0; i < cuts.size(); ++i)
        {
            auto& cut = cuts[i];
            cut.parentWorld = *posedBones(cut.parent);
            cut.childWorld = *posedBones(cut.child);
            const auto next = *posedBones(nextBones[i]);
            const bool limb = cut.bit & Geometry::Limbs;
            cut.normal = next.getTrans() - (limb ? cut.childWorld : cut.parentWorld).getTrans();
            cut.length = cut.normal.normalize();
            if (cut.length < .1f)
                return false;
            if (cut.bit == Geometry::Head)
                cut.distance = cut.length * .5f;
            else if (cut.bit & 12u)
            {
                cut.distance = std::clamp(cut.length * .48f, 3.f * scale, 16.f * scale);
                cut.distal = nextBones[i];
                cut.toDistal = osg::Matrixd::inverse(next);
            }
            else if (cut.bit & 3u)
            {
                osg::Vec3f thigh = cut.childWorld.getTrans() - cut.parentWorld.getTrans();
                const float bend = npc && thigh.normalize() > .1f
                    ? std::clamp((.7f - thigh * cut.normal) / .7f, 0.f, 1.f) : 0.f;
                cut.distance = std::clamp(cut.length * (.075f + .165f * bend),
                    .75f * scale, (2.5f + 3.5f * bend) * scale);
            }
            // Preserve a selected plane in its joint frame through later
            // cuts and equipment swaps, regardless of the live orientation.
            const auto reuse = [&](float distance, const osg::Vec3f& u, const osg::Vec3f& v) {
                cut.distance = distance;
                cut.normal = osg::Matrixf::transform3x3(u, cut.parentWorld)
                    ^ osg::Matrixf::transform3x3(v, cut.parentWorld);
                cut.normal.normalize();
            };
            const auto* previous = mLimbSevering ? mLimbSevering->find(cut.bit) : nullptr;
            if (restored || previous)
            {
                // Keep the original frame byte-for-byte, even after many
                // inventory changes or save cycles in far exterior cells.
                cut.frame = restored ? (*restored)[cut.bit] : previous->frame;
                cut.distance = cut.frame.distance;
                cut.normal = osg::Matrixf::transform3x3(cut.frame.normalInParent, cut.parentWorld);
                if (cut.normal.normalize() < .001f)
                    return false;
            }
            else
            {
                if (cut.bit == Geometry::Head && mDecapitation)
                    reuse(mDecapitation->cutDistance, mDecapitation->surfaceU[0], mDecapitation->surfaceV[0]);
                else if (cut.bit == Geometry::Waist && mBisection)
                    reuse(mBisection->cutDistance, mBisection->surfaceU[0], mBisection->surfaceV[0]);
                const osg::Matrixd inverse = osg::Matrixd::inverse(cut.parentWorld);
                cut.frame.childInParent = osg::Matrixd(cut.childWorld) * inverse;
                cut.frame.distance = cut.distance;
                cut.frame.normalInParent = osg::Matrixd::transform3x3(cut.normal, inverse);
                if (cut.frame.normalInParent.normalize() < .001f)
                    return false;
            }
            cut.center = (cut.bit == Geometry::Head ? cut.parentWorld : cut.childWorld).getTrans()
                + cut.normal * cut.distance;
        }

        try
        {
            mLimbSeveringFailure = 2;
            CutSources sources{ mask, posedBones, boneTargets, {}, {} };
            if (!collectCutSources(sources) || sources.snapshots.empty())
                return false;
            // RigGeometry was sampled in the assembled pose. Bring rigid
            // armor, hair and morphed face attachments into that same frame.
            for (auto& snap : sources.snapshots)
            {
                if (dynamic_cast<SceneUtil::RigGeometry*>(snap.sourceDrawable.get()))
                    continue;
                for (auto node = snap.sourcePath.rbegin(); node != snap.sourcePath.rend(); ++node)
                    if (const auto actual = liveBones((*node)->getName()))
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
            auto prepared = std::make_unique<LimbSeveringGeometry>();
            if (!prepared->build(sources.snapshots, cuts, posedBones, liveBones, boneRegion, boneTargets, distalTargets,
                    mDecapitationCapState, mDecapitationHeadCapState, scale, pelvisBone))
            {
                mLimbSeveringFailure = prepared->failure;
                Log(Debug::Warning) << "Procedural separation unavailable, stage "
                                    << mLimbSeveringFailure;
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
            for (std::size_t i = 0; i < prepared->regions.size(); ++i)
            {
                prepared->regions[i]->setNodeMask(0);
                if (!nodes.at(prepared->anchors[i])->addChild(prepared->regions[i]))
                    return false;
            }
            for (const auto& cut : prepared->cuts)
            {
                cut.caps[0]->setNodeMask(0);
                cut.caps[1]->setNodeMask(0);
                if (!nodes.at(cut.parent)->addChild(cut.caps[0]) || !nodes.at(cut.child)->addChild(cut.caps[1]))
                    return false;
            }
            // All surfaces and caps now exist, hidden. Publish the entire
            // partition together, after restoring the true original masks.
            mDecapitation.reset();
            mBisection.reset();
            mLimbSevering.reset();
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
            prepared->preparationMilliseconds
                = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
            mLimbSevering = std::move(prepared);
            mRestoredHeadInNeck.reset();
            mDecapitationFailure = mBisectionFailure = mLimbSeveringFailure = 0;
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
