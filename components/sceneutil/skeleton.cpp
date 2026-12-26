#include "skeleton.hpp"
#include "riggeometry.hpp"

#include <osg/MatrixTransform>
#include <osgUtil/CullVisitor>

#include <components/debug/debuglog.hpp>
#include <components/misc/strings/lower.hpp>

#include <algorithm>

namespace SceneUtil
{

    class InitBoneCacheVisitor : public osg::NodeVisitor
    {
    public:
        typedef std::vector<osg::observer_ptr<osg::MatrixTransform>> TransformPath;
        InitBoneCacheVisitor(std::unordered_map<std::string, TransformPath>& cache)
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            , mCache(cache)
        {
        }

        void apply(osg::MatrixTransform& node) override
        {
            mPath.emplace_back(&node);
            mCache.emplace(Misc::StringUtils::lowerCase(node.getName()), mPath);
            traverse(node);
            mPath.pop_back();
        }

    private:
        TransformPath mPath;
        std::unordered_map<std::string, TransformPath>& mCache;
    };

    Skeleton::Skeleton()
        : mBoneCacheInit(false)
        , mNeedToUpdateBoneMatrices(true)
        , mActive(Active)
        , mLastFrameNumber(0)
        , mLastCullFrameNumber(0)
        , mPoseVersion(1)
        , mLastUpdatePoseVersion(0)
        , mStructureVersion(1)
    {
    }

    Skeleton::Skeleton(const Skeleton& copy, const osg::CopyOp& copyop)
        : osg::Group(copy, copyop)
        , mBoneCacheInit(false)
        , mNeedToUpdateBoneMatrices(true)
        , mActive(copy.mActive)
        , mLastFrameNumber(0)
        , mLastCullFrameNumber(0)
        , mPoseVersion(1)
        , mLastUpdatePoseVersion(0)
        , mStructureVersion(1)
    {
    }

    Bone* Skeleton::getBone(const std::string& name)
    {
        const std::string lowerName = Misc::StringUtils::lowerCase(name);
        for (int attempt = 0; attempt < 2; ++attempt)
        {
            if (!mBoneCacheInit)
            {
                mBoneCache.clear();
                InitBoneCacheVisitor visitor(mBoneCache);
                accept(visitor);
                mBoneCacheInit = true;
            }

            BoneCache::iterator found = mBoneCache.find(lowerName);
            if (found == mBoneCache.end())
                return nullptr;

            bool expired = false;
            for (const auto& obs : found->second)
            {
                osg::ref_ptr<osg::MatrixTransform> check;
                if (!obs.lock(check))
                {
                    expired = true;
                    break;
                }
            }
            if (expired)
            {
                mBoneCacheInit = false;
                continue;
            }

            // find or insert in the bone hierarchy

            if (!mRootBone.get())
            {
                mRootBone = std::make_unique<Bone>();
            }

            Bone* bone = mRootBone.get();
            for (const auto& obs : found->second)
            {
                osg::ref_ptr<osg::MatrixTransform> matrixTransform;
                if (!obs.lock(matrixTransform))
                    return nullptr;
                const auto it = std::find_if(bone->mChildren.begin(), bone->mChildren.end(),
                    [&](const auto& v) { return v->mNode.get() == matrixTransform.get(); });

                if (it == bone->mChildren.end())
                {
                    bone = bone->mChildren.emplace_back(std::make_unique<Bone>()).get();
                    mNeedToUpdateBoneMatrices = true;
                }
                else
                    bone = it->get();

                bone->mNode = matrixTransform.get();
            }

            return bone;
        }
        return nullptr;
    }

    void Skeleton::updateBoneMatrices(unsigned int traversalNumber)
    {
        if (traversalNumber != mLastFrameNumber)
        {
            // Inactive skeletons (e.g. sleeping ragdolls) only dirty bone matrices
            // via bumpPoseVersion() / markDirty() / forceUpdateBoneMatrices().
            if (mActive != Inactive)
                mNeedToUpdateBoneMatrices = true;
        }

        mLastFrameNumber = traversalNumber;

        if (mNeedToUpdateBoneMatrices)
        {
            if (mRootBone.get())
            {
                for (const auto& child : mRootBone->mChildren)
                    child->update(nullptr);
            }

            mNeedToUpdateBoneMatrices = false;
        }
    }

    void Skeleton::forceUpdateBoneMatrices()
    {
        mNeedToUpdateBoneMatrices = true;
        updateBoneMatricesIfDirty();
    }

    void Skeleton::updateBoneMatricesIfDirty()
    {
        if (mNeedToUpdateBoneMatrices)
        {
            if (mRootBone.get())
            {
                for (const auto& child : mRootBone->mChildren)
                    child->update(nullptr);
            }

            mNeedToUpdateBoneMatrices = false;
        }
    }

    void Skeleton::setActive(ActiveType active)
    {
        if (mActive == Inactive && active != Inactive)
            mNeedToUpdateBoneMatrices = true;
        mActive = active;
    }

    bool Skeleton::getActive() const
    {
        return mActive != Inactive;
    }

    void Skeleton::markDirty()
    {
        mLastFrameNumber = 0;
        mFastPathBonesUpdatedFrame = 0;
        mNeedToUpdateBoneMatrices = true;
        ++mPoseVersion;
        ++mStructureVersion;
        ++mCullCacheVersion;
        mBoneCache.clear();
        mBoneCacheInit = false;
    }

    void Skeleton::releaseGLObjects(osg::State* state) const
    {
        osg::Group::releaseGLObjects(state);
        if (mDynamicSkinBatch)
            RigGeometry::releaseDynamicSkinBatchGLObjects(*mDynamicSkinBatch, state);
    }

    void Skeleton::traverse(osg::NodeVisitor& nv)
    {
        if (nv.getVisitorType() == osg::NodeVisitor::UPDATE_VISITOR)
        {
            if (mActive == Inactive && mLastFrameNumber != 0 && mLastUpdatePoseVersion == mPoseVersion)
                return;
            if (mActive == SemiActive && mLastFrameNumber != 0 && mLastCullFrameNumber + 3 <= nv.getTraversalNumber())
                return;
            mLastUpdatePoseVersion = mPoseVersion;
            if (mDynamicSkinBatch && RigGeometry::tryUpdateDynamicSkinFastPath(*this, &nv))
                return;
        }
        else if (nv.getVisitorType() == osg::NodeVisitor::CULL_VISITOR)
        {
            mLastCullFrameNumber = nv.getTraversalNumber();
            if (mDynamicSkinBatch
                && RigGeometry::tryCullDynamicSkinFastPath(*this, static_cast<osgUtil::CullVisitor*>(&nv)))
                return;
        }

        osg::Group::traverse(nv);

        if (nv.getVisitorType() == osg::NodeVisitor::CULL_VISITOR && mDynamicSkinBatch)
            RigGeometry::cullDynamicSkinBatch(*this, static_cast<osgUtil::CullVisitor*>(&nv));
    }

    osg::BoundingSphere Skeleton::computeBound() const
    {
        if (mDynamicSkinBatch)
        {
            osg::BoundingSphere bs;
            if (RigGeometry::tryComputeDynamicSkinBound(*this, bs))
                return bs;
        }
        return osg::Group::computeBound();
    }

    void Skeleton::childInserted(unsigned int)
    {
        markDirty();
    }

    void Skeleton::childRemoved(unsigned int, unsigned int)
    {
        markDirty();
    }

    Bone::Bone()
        : mNode(nullptr)
    {
    }

    void Bone::update(const osg::Matrixf* parentMatrixInSkeletonSpace)
    {
        osg::MatrixTransform* node = mNode.get();
        if (!node)
            return;
        if (parentMatrixInSkeletonSpace)
            mMatrixInSkeletonSpace = node->getMatrix() * (*parentMatrixInSkeletonSpace);
        else
            mMatrixInSkeletonSpace = node->getMatrix();

        for (const auto& child : mChildren)
            child->update(&mMatrixInSkeletonSpace);
    }

}
