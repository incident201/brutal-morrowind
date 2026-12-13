#include "cutsurface.hpp"

#include <osg/BufferObject>

namespace MWRender
{
    void CutSurface::prepare()
    {
        std::lock_guard lock(mMutex);
        if (mDraw[0] && mDraw[1])
        {
            // Shader recreation replaces the wrapper StateSet; preserve the
            // live vertex buffers while publishing its current material.
            for (auto& buffer : mDraw)
                buffer->setStateSet(getStateSet());
            if (mPick)
                mPick->setStateSet(getStateSet());
            return;
        }
        for (auto& buffer : mDraw)
        {
            // Arrays are private, including their buffer objects. Materials
            // remain immutable and shared with this actor's prepared surface.
            buffer = new osg::Geometry(*this, osg::CopyOp::DEEP_COPY_ARRAYS | osg::CopyOp::DEEP_COPY_PRIMITIVES);
            buffer->setCullingActive(false);
            osg::ref_ptr<osg::VertexBufferObject> vbo = new osg::VertexBufferObject;
            vbo->setUsage(GL_DYNAMIC_DRAW_ARB);
            buffer->getVertexArray()->setVertexBufferObject(vbo);
            if (buffer->getNormalArray())
                buffer->getNormalArray()->setVertexBufferObject(vbo);
            if (buffer->getTexCoordArray(7))
                buffer->getTexCoordArray(7)->setVertexBufferObject(vbo);
        }
        mLastTraversal = sQuery;
    }

    void CutSurface::invalidatePose()
    {
        std::lock_guard lock(mMutex);
        mLastTraversal = sQuery;
    }

    osg::Geometry* CutSurface::pickBuffer() const
    {
        // The visitor's node path already contains the current anchor.
        // Applying it to the last cull's vertices would combine different
        // poses. A query can also precede the first cull or run offscreen.
        // Keep the two draw buffers untouched while the GPU uses them.
        if (!mDraw[0])
            return nullptr;
        if (!mPick)
            mPick = new osg::Geometry(*this, osg::CopyOp::DEEP_COPY_ARRAYS);
        return pose(mPick.get(), sQuery) ? mPick.get() : nullptr;
    }

    void CutSurface::accept(osg::NodeVisitor& visitor)
    {
        if (!visitor.validNodeMask(*this))
            return;
        if (visitor.getVisitorType() == osg::NodeVisitor::INTERSECTION_VISITOR)
        {
            std::lock_guard lock(mMutex);
            if (auto* buffer = pickBuffer())
            {
                // Keep the owning fragment in the hit path.
                visitor.pushOntoNodePath(this);
                buffer->accept(visitor);
                visitor.popFromNodePath();
                return;
            }
        }
        if (!visitor.asCullVisitor())
        {
            osg::Geometry::accept(visitor);
            return;
        }
        std::lock_guard lock(mMutex);
        const unsigned frame = visitor.getTraversalNumber();
        auto& buffer = mDraw[frame % 2];
        if (!buffer)
            return;
        if (mLastTraversal != frame && pose(buffer.get(), frame))
            mLastTraversal = frame;
        buffer->accept(visitor);
    }

    void CutSurface::accept(osg::PrimitiveFunctor& functor) const
    {
        std::lock_guard lock(mMutex);
        if (auto* buffer = pickBuffer())
            buffer->accept(functor);
        else
            osg::Geometry::accept(functor);
    }

    void CutSurface::accept(osg::PrimitiveIndexFunctor& functor) const
    {
        std::lock_guard lock(mMutex);
        if (auto* buffer = pickBuffer())
            buffer->accept(functor);
        else
            osg::Geometry::accept(functor);
    }
}
