#include "rotatecontroller.hpp"

#include <osg/MatrixTransform>
#include <osgAnimation/Bone>

namespace MWRender
{

    RotateController::RotateController(osg::Node* relativeTo)
        : mEnabled(true)
        , mRelativeTo(relativeTo)
    {
    }

    void RotateController::setEnabled(bool enabled)
    {
        mEnabled = enabled;
    }

    void RotateController::setRotate(const osg::Quat& rotate)
    {
        mRotate = rotate;
    }

    void RotateController::setOffset(const osg::Vec3f& offset)
    {
        mOffset = offset;
    }

    bool RotateController::restoreTransientPose()
    {
        bool restored = false;
        osg::ref_ptr<osg::MatrixTransform> node;
        if (mSourceNode.lock(node))
        {
            node->setMatrix(mSourceMatrix);
            restored = true;
        }
        mSourceNode = nullptr;
        return restored;
    }

    void RotateController::operator()(osg::MatrixTransform* node, osg::NodeVisitor* nv)
    {
        if (!mEnabled)
        {
            traverse(node, nv);
            return;
        }
        osg::Matrix matrix = node->getMatrix();
        if (mTransientPose)
        {
            mSourceNode = node;
            mSourceMatrix = matrix;
        }

        osg::Quat worldOrient;
        osg::Matrixf worldMat;
        osg::NodePathList nodepaths = node->getParentalNodePaths(mRelativeTo);

        if (!nodepaths.empty())
        {
            worldMat = osg::computeLocalToWorld(nodepaths[0]);
            worldOrient = worldMat.getRotate();
        }

        osg::Quat worldOrientInverse = worldOrient.inverse();

        osg::Vec3f postPivot;
        osg::Matrixf parentWorld;
        bool hasParentWorld = false;
        if (mUseRotationPivot && !nodepaths.empty())
        {
            osg::Matrixf invMatrix;
            if (!invMatrix.invert(matrix))
            {
                traverse(node, nv);
                return;
            }
            // First-person upper limbs aim about the stable eye rather than the
            // neck behind it, so looking up cannot swing the hands through the camera.
            parentWorld = invMatrix * worldMat;
            osg::Matrixf invParentWorld;
            if (!invParentWorld.invert(parentWorld))
            {
                traverse(node, nv);
                return;
            }
            hasParentWorld = true;
            // The carrier is an animated ancestor, so its callback has already run.
            // Its body/head translation remains outside the view-pitch rotation.
            osg::Vec3f pivot = mPivotProvider ? mPivotProvider() : mRotationPivot;
            osg::ref_ptr<const osg::MatrixTransform> carrier;
            if (mRotationCarrier.lock(carrier))
                pivot += carrier->getMatrix().getTrans();
            postPivot = pivot + mPostPivotOffset;
            if (mPivotTargetBlend > 0.f || mPivotTargetFullBlend > 0.f)
            {
                osg::ref_ptr<const osg::Node> target;
                if (mPivotTarget.lock(target))
                {
                    osg::Matrixf localToNode;
                    const osg::Node* cur = target.get();
                    while (cur && cur != node)
                    {
                        if (const auto* transform = cur->asTransform())
                            if (const auto* mt = transform->asMatrixTransform())
                                localToNode *= mt->getMatrix();
                        cur = cur->getNumParents() ? cur->getParent(0) : nullptr;
                    }
                    if (cur == node)
                    {
                        // Preserve the land pivot's natural forward/backward head lean (X/Y)
                        // while cancelling only the downward Z dip of the target (Camera)
                        // when swimming, or the full downward forward/vertical arc when
                        // sliding so looking down does not carry the eye out over the pelvis.
                        const osg::Vec3f targetPos = (localToNode * worldMat).getTrans();
                        const osg::Vec3f rotatedPos = (targetPos - pivot) * osg::Matrixf::rotate(mRotate) + pivot;
                        const osg::Vec3f delta = rotatedPos - targetPos;
                        if (mPivotTargetFullBlend > 0.f && delta.y() > 0.f)
                            postPivot -= delta * mPivotTargetFullBlend;
                        if (mPivotTargetBlend > 0.f && delta.z() < 0.f)
                        {
                            const float remaining = 1.f - (delta.y() > 0.f ? mPivotTargetFullBlend : 0.f);
                            postPivot.z() -= delta.z() * mPivotTargetBlend * std::max(0.f, remaining);
                        }
                    }
                }
            }
            matrix = worldMat * osg::Matrixf::translate(-pivot) * osg::Matrixf::rotate(mRotate)
                * osg::Matrixf::translate(postPivot) * invParentWorld;
        }
        else
        {
            osg::Quat orient = worldOrient * mRotate * worldOrientInverse * matrix.getRotate();
            matrix.setRotate(orient);
        }
        const osg::Vec3f offset = mOffsetProvider ? mOffset + mOffsetProvider() : mOffset;
        const osg::Vec3f localDelta = worldOrientInverse * offset;
        matrix.setTrans(matrix.getTrans() + localDelta);
        bool finite = true;
        for (int i = 0; i < 16; ++i)
            if (!std::isfinite(matrix.ptr()[i]))
                finite = false;
        if (!finite)
        {
            traverse(node, nv);
            return;
        }
        if (hasParentWorld)
            mLastPostPivot = postPivot + osg::Matrixf::transform3x3(localDelta, parentWorld);

        node->setMatrix(matrix);

        // If we are linked to a bone we must call setMatrixInSkeletonSpace
        osgAnimation::Bone* b = dynamic_cast<osgAnimation::Bone*>(node);
        if (b)
        {
            osgAnimation::Bone* parent = b->getBoneParent();
            if (parent)
                matrix *= parent->getMatrixInSkeletonSpace();

            b->setMatrixInSkeletonSpace(matrix);
        }

        traverse(node, nv);
    }
}
