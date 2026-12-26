#include "objects.hpp"
#include <components/esm/fourcc.hpp>
#include <components/esm3/loadcont.hpp>

#include <osg/Group>
#include <osg/NodeVisitor>

#include <components/misc/resourcehelpers.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/sceneutil/batchsettings.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/unrefqueue.hpp>
#include <components/sceneutil/userdata.hpp>

#include "../mwworld/class.hpp"
#include "../mwworld/ptr.hpp"

#include "animation.hpp"
#include "corpsebatcher.hpp"
#include "creatureanimation.hpp"
#include "cutsurface.hpp"
#include "dynamicrigidbatcher.hpp"
#include "esm4npcanimation.hpp"
#include "npcanimation.hpp"
#include "npcweaponpreload.hpp"
#include "sceneryrepair.hpp"
#include "vismask.hpp"

namespace MWRender
{

    Objects::Objects(Resource::ResourceSystem* resourceSystem, const osg::ref_ptr<osg::Group>& rootNode,
        SceneUtil::UnrefQueue& unrefQueue, SceneUtil::WorkQueue& workQueue)
        : mRootNode(rootNode)
        , mResourceSystem(resourceSystem)
        , mUnrefQueue(unrefQueue)
        , mWeaponPreloader(std::make_shared<NpcWeaponPreloader>(*resourceSystem, workQueue))
    {
        const auto& modes = SceneUtil::BatchSettings::get();
        if (modes.rigid)
            mDynamicRigidBatcher = std::make_unique<DynamicRigidBatcher>(rootNode, unrefQueue);
        if (modes.sleeping)
        {
            mCorpseBatcher = std::make_unique<CorpseBatcher>(rootNode, unrefQueue);
            mCorpseBatcher->setDynamicRigidBatcher(mDynamicRigidBatcher.get());
        }
    }

    Objects::~Objects()
    {
        for (auto& [ref, animation] : mObjects)
            animation->setCorpseBatcher(nullptr);
        if (mCorpseBatcher)
            mCorpseBatcher->setDynamicRigidBatcher(nullptr);
        mDynamicRigidBatcher.reset();
        mCorpseBatcher.reset();
        mObjects.clear();

        for (CellMap::iterator iter = mCellSceneNodes.begin(); iter != mCellSceneNodes.end(); ++iter)
            iter->second.root->getParent(0)->removeChild(iter->second.root);
        mCellSceneNodes.clear();
    }

    namespace
    {
        bool isPotentiallyDynamicCellObject(const MWWorld::Ptr& ptr)
        {
            const unsigned int type = ptr.getType();
            return type == ESM::REC_NPC_ || type == ESM::REC_NPC_4 || type == ESM::REC_CREA
                || type == ESM::REC_CONT || type == ESM::REC_WEAP || type == ESM::REC_ARMO
                || type == ESM::REC_CLOT || type == ESM::REC_MISC || type == ESM::REC_INGR
                || type == ESM::REC_ALCH || type == ESM::REC_BOOK || type == ESM::REC_APPA
                || type == ESM::REC_LOCK || type == ESM::REC_PROB || type == ESM::REC_REPA;
        }
    }

    Objects::CellNodeGroup& Objects::getOrCreateCellGroup(const MWWorld::CellStore* cell)
    {
        CellMap::iterator found = mCellSceneNodes.find(cell);
        if (found != mCellSceneNodes.end())
            return found->second;

        CellNodeGroup group;
        group.root = new osg::Group;
        group.root->setName("Cell Root");
        group.staticGroup = new osg::Group;
        group.staticGroup->setName("Cell Static");
        group.dynamicGroup = new osg::Group;
        group.dynamicGroup->setName("Cell Dynamic");
        group.root->addChild(group.staticGroup);
        group.root->addChild(group.dynamicGroup);
        mRootNode->addChild(group.root);
        return mCellSceneNodes.emplace(cell, std::move(group)).first->second;
    }

    void Objects::insertBegin(const MWWorld::Ptr& ptr)
    {
        assert(mObjects.find(ptr.mRef) == mObjects.end());

        CellNodeGroup& cellGroup = getOrCreateCellGroup(ptr.getCell());
        osg::Group* targetGroup
            = isPotentiallyDynamicCellObject(ptr) ? cellGroup.dynamicGroup.get() : cellGroup.staticGroup.get();

        osg::ref_ptr<SceneUtil::PositionAttitudeTransform> insert(new SceneUtil::PositionAttitudeTransform);
        targetGroup->addChild(insert);

        SceneUtil::addUserData(*insert, ptr);

        const float* f = ptr.getRefData().getPosition().pos;

        insert->setPosition(osg::Vec3(f[0], f[1], f[2]));

        const float scale = ptr.getCellRef().getScale();
        osg::Vec3f scaleVec(scale, scale, scale);
        ptr.getClass().adjustScale(ptr, scaleVec, true);
        insert->setScale(scaleVec);

        ptr.getRefData().setBaseNode(std::move(insert));
    }

    void Objects::insertModel(const MWWorld::Ptr& ptr, const std::string& mesh, bool allowLight)
    {
        insertBegin(ptr);
        ptr.getRefData().getBaseNode()->setNodeMask(Mask_Object);
        bool animated = ptr.getClass().useAnim();
        std::string animationMesh = mesh;
        if (animated && !mesh.empty())
        {
            animationMesh = Misc::ResourceHelpers::correctActorModelPath(
                VFS::Path::toNormalized(mesh), mResourceSystem->getVFS());
            if (animationMesh == mesh && Misc::StringUtils::ciEndsWith(animationMesh, ".nif"))
                animated = false;
        }

        osg::ref_ptr<ObjectAnimation> anim(new ObjectAnimation(ptr, animationMesh, mResourceSystem, animated, allowLight));
        anim->setCorpseBatcher(mCorpseBatcher.get());
        mObjects.emplace(ptr.mRef, std::move(anim));
        if (!animated && (ptr.getType() == ESM::REC_CONT || ptr.getType() == ESM::REC_INGR))
            repairSceneryBase(*ptr.getRefData().getBaseNode(), mesh);
        // Active moving props are registered lazily in notifyPropDynamic() when physics
        // actually activates them, avoiding per-frame tracking of untouched static clutter.
    }

    void Objects::notifyPropDynamic(const MWWorld::Ptr& ptr)
    {
        if (!mDynamicRigidBatcher || mDynamicRigidBatcher->hasProp(ptr.mRef))
            return;
        if (!isPotentiallyDynamicCellObject(ptr))
            return;
        const auto it = mObjects.find(ptr.mRef);
        if (it == mObjects.end())
            return;
        if (auto* objAnim = dynamic_cast<ObjectAnimation*>(it->second.get()))
            mDynamicRigidBatcher->registerProp(ptr, objAnim);
    }

    void Objects::insertCreature(const MWWorld::Ptr& ptr, const std::string& mesh, bool weaponsShields)
    {
        insertBegin(ptr);
        ptr.getRefData().getBaseNode()->setNodeMask(Mask_Actor);

        bool animated = true;
        std::string animationMesh
            = Misc::ResourceHelpers::correctActorModelPath(VFS::Path::toNormalized(mesh), mResourceSystem->getVFS());
        if (animationMesh == mesh && Misc::StringUtils::ciEndsWith(animationMesh, ".nif"))
            animated = false;

        // CreatureAnimation
        osg::ref_ptr<ActorAnimation> anim;

        if (weaponsShields)
            anim = new CreatureWeaponAnimation(ptr, animationMesh, mResourceSystem, animated);
        else
            anim = new CreatureAnimation(ptr, animationMesh, mResourceSystem, animated);

        ActorAnimation* listener = anim.get();
        anim->setCorpseBatcher(mCorpseBatcher.get());
        if (mObjects.emplace(ptr.mRef, std::move(anim)).second)
        {
            // Publish listeners only after the model and all imported clips
            // have loaded and the scene owns the animation.
            if (auto* armed = dynamic_cast<CreatureWeaponAnimation*>(listener); armed && !animationMesh.empty())
                ptr.getClass().getInventoryStore(ptr).setInvListener(armed);
            ptr.getClass().getContainerStore(ptr).setContListener(listener);
            if (mDynamicRigidBatcher)
                mDynamicRigidBatcher->registerActor(ptr, listener);
        }
    }

    void Objects::updateWeaponPreloads()
    {
        mWeaponPreloader->update();
    }

    void Objects::insertNPC(const MWWorld::Ptr& ptr)
    {
        insertBegin(ptr);
        ptr.getRefData().getBaseNode()->setNodeMask(Mask_Actor);

        if (ptr.getType() == ESM::REC_NPC_4)
        {
            mObjects.emplace(ptr.mRef,
                new ESM4NpcAnimation(
                    ptr, osg::ref_ptr<osg::Group>(ptr.getRefData().getBaseNode()), mResourceSystem));
        }
        else
        {
            osg::ref_ptr<NpcAnimation> anim = new NpcAnimation(
                ptr, osg::ref_ptr<osg::Group>(ptr.getRefData().getBaseNode()), mResourceSystem);

            anim->setWeaponPreloader(mWeaponPreloader);
            NpcAnimation* listener = anim.get();
            anim->setCorpseBatcher(mCorpseBatcher.get());
            if (mObjects.emplace(ptr.mRef, std::move(anim)).second)
            {
                ptr.getClass().getInventoryStore(ptr).setInvListener(listener);
                ptr.getClass().getInventoryStore(ptr).setContListener(listener);
                if (mDynamicRigidBatcher)
                    mDynamicRigidBatcher->registerActor(ptr, listener);
            }
        }
    }

    bool Objects::removeObject(const MWWorld::Ptr& ptr)
    {
        if (mDynamicRigidBatcher)
            mDynamicRigidBatcher->unregister(ptr.mRef);
        if (mCorpseBatcher)
            mCorpseBatcher->unbake(ptr.mRef);
        if (!ptr.getRefData().getBaseNode())
            return true;

        const auto iter = mObjects.find(ptr.mRef);
        if (iter != mObjects.end())
        {
            iter->second->setCorpseBatcher(nullptr);
            iter->second->removeFromScene();
            mUnrefQueue.push(std::make_shared<osg::ref_ptr<Animation>>(std::move(iter->second)));
            mObjects.erase(iter);

            if (ptr.getClass().isActor())
            {
                if (ptr.getClass().hasInventoryStore(ptr))
                    ptr.getClass().getInventoryStore(ptr).setInvListener(nullptr);

                ptr.getClass().getContainerStore(ptr).setContListener(nullptr);
            }

            ptr.getRefData().getBaseNode()->getParent(0)->removeChild(ptr.getRefData().getBaseNode());

            ptr.getRefData().setBaseNode(nullptr);
            // A remote fragment can be the only scene node associated
            // with an inactive cell. There will be no removeCell for it.
            const auto cell = ptr.isInCell() ? mCellSceneNodes.find(ptr.getCell()) : mCellSceneNodes.end();
            if (cell != mCellSceneNodes.end()
                && cell->second.staticGroup->getNumChildren() == 0
                && cell->second.dynamicGroup->getNumChildren() == 0)
            {
                mRootNode->removeChild(cell->second.root);
                mCellSceneNodes.erase(cell);
            }
            return true;
        }
        return false;
    }

    void Objects::removeCell(const MWWorld::CellStore* store)
    {
        if (mDynamicRigidBatcher)
            mDynamicRigidBatcher->removeCell(store);
        if (mCorpseBatcher)
            mCorpseBatcher->removeCell(store);
        for (PtrAnimationMap::iterator iter = mObjects.begin(); iter != mObjects.end();)
        {
            MWWorld::Ptr ptr = iter->second->getPtr();
            if (ptr.getCell() == store)
            {
                if (ptr.getClass().isActor() && ptr.getRefData().getCustomData())
                {
                    if (ptr.getClass().hasInventoryStore(ptr))
                        ptr.getClass().getInventoryStore(ptr).setInvListener(nullptr);
                    ptr.getClass().getContainerStore(ptr).setContListener(nullptr);
                }

                iter->second->setCorpseBatcher(nullptr);
                iter->second->removeFromScene();
                mUnrefQueue.push(std::make_shared<osg::ref_ptr<Animation>>(std::move(iter->second)));
                iter = mObjects.erase(iter);
            }
            else
                ++iter;
        }

        CellMap::iterator cell = mCellSceneNodes.find(store);
        if (cell != mCellSceneNodes.end())
        {
            cell->second.root->getParent(0)->removeChild(cell->second.root);
            mCellSceneNodes.erase(cell);
        }
    }

    void Objects::updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& cur)
    {
        if (mCorpseBatcher)
            mCorpseBatcher->unbake(old.mRef);
        if (mDynamicRigidBatcher)
            mDynamicRigidBatcher->updatePtr(old.mRef, cur);
        osg::ref_ptr<osg::Node> objectNode = cur.getRefData().getBaseNode();
        if (!objectNode)
            return;

        MWWorld::CellStore* newCell = cur.getCell();
        CellNodeGroup& cellGroup = getOrCreateCellGroup(newCell);
        osg::Group* targetGroup
            = isPotentiallyDynamicCellObject(cur) ? cellGroup.dynamicGroup.get() : cellGroup.staticGroup.get();

        if (MWWorld::Ptr* ptr = SceneUtil::findUserData<MWWorld::Ptr>(*objectNode))
            *ptr = cur;

        if (objectNode->getNumParents())
            objectNode->getParent(0)->removeChild(objectNode);
        targetGroup->addChild(objectNode);

        PtrAnimationMap::iterator iter = mObjects.find(old.mRef);
        if (iter != mObjects.end())
            iter->second->updatePtr(cur);
    }

    Animation* Objects::getAnimation(const MWWorld::Ptr& ptr)
    {
        PtrAnimationMap::const_iterator iter = mObjects.find(ptr.mRef);
        if (iter != mObjects.end())
            return iter->second.get();

        return nullptr;
    }

    const Animation* Objects::getAnimation(const MWWorld::ConstPtr& ptr) const
    {
        PtrAnimationMap::const_iterator iter = mObjects.find(ptr.mRef);
        if (iter != mObjects.end())
            return iter->second.get();

        return nullptr;
    }

    void Objects::updateDynamicRigidBatch(unsigned int frameNumber)
    {
        if (mDynamicRigidBatcher)
            mDynamicRigidBatcher->update(frameNumber);
    }

    void Objects::refreshBloodDecals()
    {
        for (auto& [ref, anim] : mObjects)
        {
            if (auto* actorAnim = dynamic_cast<ActorAnimation*>(anim.get()))
                actorAnim->refreshBloodDecals();
        }
        if (mRootNode)
        {
            struct CutRimRefreshVisitor : osg::NodeVisitor
            {
                CutRimRefreshVisitor()
                    : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
                {
                    setNodeMaskOverride(~0u);
                }
                void apply(osg::Geometry& geom) override
                {
                    if (auto* rim = dynamic_cast<CutRim*>(&geom))
                        rim->refreshStateSet();
                }
            };
            CutRimRefreshVisitor visitor;
            mRootNode->accept(visitor);
        }
    }

}
