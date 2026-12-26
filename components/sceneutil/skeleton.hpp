#ifndef OPENMW_COMPONENTS_NIFOSG_SKELETON_H
#define OPENMW_COMPONENTS_NIFOSG_SKELETON_H

#include <osg/Group>
#include <osg/observer_ptr>

#include <memory>
#include <unordered_map>

namespace osgUtil
{
    class CullVisitor;
}

namespace SceneUtil
{
    struct DynamicSkinBatch;

    /// @brief Defines a Bone hierarchy, used for updating of skeleton-space bone matrices.
    /// @note To prevent unnecessary updates, only bones that are used for skinning will be added to this hierarchy.
    class Bone
    {
    public:
        Bone();

        osg::Matrixf mMatrixInSkeletonSpace;

        osg::observer_ptr<osg::MatrixTransform> mNode;

        std::vector<std::unique_ptr<Bone>> mChildren;

        /// Update the skeleton-space matrix of this bone and all its children.
        void update(const osg::Matrixf* parentMatrixInSkeletonSpace);
    };

    /// @brief Handles the bone matrices for any number of child RigGeometries.
    /// @par Bones should be created as osg::MatrixTransform children of the skeleton.
    /// To be a referenced by a RigGeometry, a bone needs to have a unique name.
    class Skeleton : public osg::Group
    {
    public:
        Skeleton();
        Skeleton(const Skeleton& copy, const osg::CopyOp& copyop);

        META_Node(SceneUtil, Skeleton)

        /// Retrieve a bone by name.
        Bone* getBone(const std::string& name);

        /// Request an update of bone matrices. May be a no-op if already updated in this frame.
        void updateBoneMatrices(unsigned int traversalNumber);
        void forceUpdateBoneMatrices();
        void updateBoneMatricesIfDirty();
        bool needsBoneMatrixUpdate() const { return mNeedToUpdateBoneMatrices; }
        void markBonesUpdatedByFastPath(unsigned int frameNumber) { mFastPathBonesUpdatedFrame = frameNumber; }
        unsigned int getFastPathBonesUpdatedFrame() const { return mFastPathBonesUpdatedFrame; }

        enum ActiveType
        {
            Inactive = 0,
            SemiActive, /// Like Active, but don't bother with Update (including new bounding box) if we're off-screen
            Active
        };

        /// Set the skinning active flag. Inactive skeletons will not have their child rigs updated.
        /// You should set this flag to false if you know that bones are not currently moving.
        void setActive(ActiveType active);

        bool getActive() const;

        void traverse(osg::NodeVisitor& nv) override;
        osg::BoundingSphere computeBound() const override;

        void markDirty();

        /// Monotonic pose revision incremented whenever bones move outside OSG traversal
        /// (e.g. ragdoll bone writes) or skeleton structure changes.
        void bumpPoseVersion()
        {
            ++mPoseVersion;
            mNeedToUpdateBoneMatrices = true;
            mFastPathBonesUpdatedFrame = 0;
        }
        unsigned int getPoseVersion() const { return mPoseVersion; }

        void bumpStructureVersion()
        {
            ++mStructureVersion;
            ++mCullCacheVersion;
        }
        unsigned int getStructureVersion() const { return mStructureVersion; }

        /// Incremented when visibility masks of child subtrees change (e.g. DynamicRigidBatcher
        /// hide/unhide) without changing skinned RigGeometry geometry or bone topology.
        void bumpCullCacheVersion() { ++mCullCacheVersion; }
        unsigned int getCullCacheVersion() const { return mCullCacheVersion; }

        const std::shared_ptr<DynamicSkinBatch>& getDynamicSkinBatch() const { return mDynamicSkinBatch; }
        void setDynamicSkinBatch(std::shared_ptr<DynamicSkinBatch> batch) { mDynamicSkinBatch = std::move(batch); }

        void releaseGLObjects(osg::State* state = nullptr) const override;

        void childInserted(unsigned int) override;
        void childRemoved(unsigned int, unsigned int) override;

    private:
        // The root bone is not a "real" bone, it has no corresponding node in the scene graph.
        // As far as the scene graph goes we support multiple root bones.
        std::unique_ptr<Bone> mRootBone;

        typedef std::unordered_map<std::string, std::vector<osg::observer_ptr<osg::MatrixTransform>>> BoneCache;
        BoneCache mBoneCache;
        bool mBoneCacheInit;

        bool mNeedToUpdateBoneMatrices;

        ActiveType mActive;

        unsigned int mLastFrameNumber;
        unsigned int mLastCullFrameNumber;
        unsigned int mFastPathBonesUpdatedFrame{ 0 };
        unsigned int mPoseVersion;
        unsigned int mLastUpdatePoseVersion;
        unsigned int mStructureVersion;
        unsigned int mCullCacheVersion{ 0 };
        std::shared_ptr<DynamicSkinBatch> mDynamicSkinBatch;
    };

}

#endif
