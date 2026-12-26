#ifndef GAME_RENDER_OBJECTS_H
#define GAME_RENDER_OBJECTS_H

#include <map>
#include <memory>
#include <string>

#include <osg/ref_ptr>

#include "../mwworld/ptr.hpp"

namespace osg
{
    class Group;
}

namespace Resource
{
    class ResourceSystem;
}

namespace MWWorld
{
    class CellStore;
}

namespace SceneUtil
{
    class UnrefQueue;
    class WorkQueue;
}

namespace MWRender
{

    class Animation;
    class CorpseBatcher;
    class DynamicRigidBatcher;
    class NpcWeaponPreloader;

    class Objects
    {
        using PtrAnimationMap = std::map<const MWWorld::LiveCellRefBase*, osg::ref_ptr<Animation>>;

        struct CellNodeGroup
        {
            osg::ref_ptr<osg::Group> root;
            osg::ref_ptr<osg::Group> staticGroup;
            osg::ref_ptr<osg::Group> dynamicGroup;
        };
        typedef std::map<const MWWorld::CellStore*, CellNodeGroup> CellMap;
        CellMap mCellSceneNodes;
        PtrAnimationMap mObjects;
        osg::ref_ptr<osg::Group> mRootNode;
        Resource::ResourceSystem* mResourceSystem;
        SceneUtil::UnrefQueue& mUnrefQueue;
        std::unique_ptr<CorpseBatcher> mCorpseBatcher;
        std::unique_ptr<DynamicRigidBatcher> mDynamicRigidBatcher;
        std::shared_ptr<NpcWeaponPreloader> mWeaponPreloader;

        CellNodeGroup& getOrCreateCellGroup(const MWWorld::CellStore* cell);
        void insertBegin(const MWWorld::Ptr& ptr);

    public:
        Objects(Resource::ResourceSystem* resourceSystem, const osg::ref_ptr<osg::Group>& rootNode,
            SceneUtil::UnrefQueue& unrefQueue, SceneUtil::WorkQueue& workQueue);
        ~Objects();

        /// @param allowLight If false, no lights will be created, and particles systems will be removed.
        void insertModel(const MWWorld::Ptr& ptr, const std::string& model, bool allowLight = true);

        void insertNPC(const MWWorld::Ptr& ptr);
        void updateWeaponPreloads();
        void insertCreature(const MWWorld::Ptr& ptr, const std::string& model, bool weaponsShields);

        Animation* getAnimation(const MWWorld::Ptr& ptr);
        const Animation* getAnimation(const MWWorld::ConstPtr& ptr) const;

        bool removeObject(const MWWorld::Ptr& ptr);
        ///< \return found?

        void removeCell(const MWWorld::CellStore* store);

        /// Updates containing cell for object rendering data
        void updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& cur);

        CorpseBatcher* getCorpseBatcher() const { return mCorpseBatcher.get(); }
        DynamicRigidBatcher* getDynamicRigidBatcher() const { return mDynamicRigidBatcher.get(); }
        void notifyPropDynamic(const MWWorld::Ptr& ptr);
        void updateDynamicRigidBatch(unsigned int frameNumber);
        void refreshBloodDecals();

    private:
        void operator=(const Objects&);
        Objects(const Objects&);
    };
}
#endif
