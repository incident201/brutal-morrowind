#include "cutsurface.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <osg/BufferObject>
#include <osg/Group>

#include <components/settings/values.hpp>

#include "brutalblood.hpp"
#include "vismask.hpp"

namespace MWRender
{
    void CutSurface::prepare()
    {
        std::lock_guard lock(mMutex);
        if (mDraw[0] && mDraw[1] && mDraw[2])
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
            // Triple-buffered per-frame geometry (mDraw[frame % 3]) keeps DrawThread
            // reading an immutable slot while MainThread writes the next frame's pose,
            // so STATIC avoids serializing DrawThreadPerContext on endDynamicDrawBlock.
            buffer = new osg::Geometry(*this,
                osg::CopyOp::DEEP_COPY_ARRAYS | osg::CopyOp::DEEP_COPY_PRIMITIVES | osg::CopyOp::DEEP_COPY_OBJECTS);
            buffer->setDataVariance(osg::Object::STATIC);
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
        mLastBufferIndex = mDraw.size();
    }

    void CutSurface::invalidatePose()
    {
        std::lock_guard lock(mMutex);
        mLastTraversal = sQuery;
        mLastBufferIndex = mDraw.size();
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
            mPick = new osg::Geometry(*this, osg::CopyOp::DEEP_COPY_ARRAYS | osg::CopyOp::DEEP_COPY_OBJECTS);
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
        if (auto* buffer = drawBuffer(visitor.getTraversalNumber()))
            buffer->accept(visitor);
    }

    osg::Geometry* CutSurface::drawBuffer(unsigned frame)
    {
        if (mLastBufferIndex < mDraw.size() && mDraw[mLastBufferIndex])
        {
            if (mLastTraversal == frame || isPoseUnchanged(frame))
            {
                mLastTraversal = frame;
                return mDraw[mLastBufferIndex].get();
            }
        }
        const std::size_t slot = mLastBufferIndex < mDraw.size()
            ? (mLastBufferIndex + 1) % mDraw.size()
            : frame % mDraw.size();
        auto& buffer = mDraw[slot];
        if (buffer && pose(buffer.get(), frame))
        {
            mLastTraversal = frame;
            mLastBufferIndex = slot;
            ++mPoseRevision;
            return buffer.get();
        }
        return mLastBufferIndex < mDraw.size() ? mDraw[mLastBufferIndex].get() : buffer.get();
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

    CutRim::CutRim()
    {
        setName("Blood along cut rim");
        setNodeMask(Mask_Effect);
        setUserValue("shaderPrefix", std::string("blooddecal"));
        setUseDisplayList(false);
        setUseVertexBufferObjects(true);
        setCullingActive(false);
        setVertexArray(new osg::Vec3Array);
        setTexCoordArray(0, new osg::Vec2Array);
    }

    CutRim::CutRim(const CutRim& copy, const osg::CopyOp& op)
        : CutSurface(copy, op)
        , mPatches(copy.mPatches)
    {
    }

    void CutRim::add(osg::Geometry& skin, const osg::Matrixd& toPose, std::span<const osg::Vec3f> contour,
        const osg::Vec3f& center, const osg::Vec3f& u, const osg::Vec3f& v, float radius, float phase)
    {
        const auto* vertices = dynamic_cast<const osg::Vec3Array*>(skin.getVertexArray());
        if (!vertices || contour.empty() || radius < .01f)
            return;
        const float width = std::clamp(.39f * radius, .58f, 3.1f);
        const float repeats = std::clamp(std::round(radius / 5.f), 1.f, 6.f);
        auto* uv = static_cast<osg::Vec2Array*>(getTexCoordArray(0));
        auto* out = static_cast<osg::Vec3Array*>(getVertexArray());
        Patch patch{ &skin, {} };
        const osg::Vec3f normal = u ^ v;
        auto relative = toPose;
        relative.setTrans(toPose.getTrans() - center);
        // Keep only triangles near this contour. Measuring distance to its
        // actual points prevents a stripe across unrelated folds that happen
        // to cross the same infinite plane.
        for (unsigned i = 0; i + 2 < vertices->size(); i += 3)
        {
            std::array<osg::Vec3f, 3> points;
            bool nearby = false;
            for (unsigned j = 0; j < 3; ++j)
            {
                const auto p = points[j] = (*vertices)[i + j] * relative;
                nearby |= std::abs(p * normal) <= width && p.length2() < (radius + width) * (radius + width);
            }
            if (!nearby)
                continue;
            std::array<float, 3> distances;
            for (unsigned j = 0; j < 3; ++j)
            {
                float d = std::numeric_limits<float>::max();
                for (const auto& boundary : contour)
                    d = std::min(d, (points[j] - (boundary - center)).length2());
                distances[j] = std::sqrt(d) / width;
            }
            const unsigned first = std::min_element(distances.begin(), distances.end()) - distances.begin();
            if (distances[first] >= 1.f)
                continue;
            const auto turn = [&](unsigned j) {
                return std::atan2(points[j] * v, points[j] * u) / (2.f * osg::PIf);
            };
            const float start = turn(first);
            for (unsigned j = 0; j < 3; ++j)
            {
                // Unwrap each triangle before interpolation across +/- pi.
                const float angle = turn(j);
                uv->push_back({ phase + repeats * (angle - std::round(angle - start)), distances[j] });
                out->push_back((*vertices)[i + j]);
                patch.corners.push_back(i + j);
            }
        }
        if (!patch.corners.empty())
            mPatches.push_back(std::move(patch));
    }

    void CutRim::attach(osg::Group& parent)
    {
        auto* blood = BrutalBlood::get();
        if (!blood || mPatches.empty())
            return;
        setStateSet(blood->cutRimState());
        addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, getVertexArray()->getNumElements()));
        prepare();
        parent.addChild(this);
    }

    void CutRim::accept(osg::NodeVisitor& visitor)
    {
        if (visitor.asCullVisitor() && Settings::game().mNpcBloodDecals)
            CutSurface::accept(visitor);
    }

    bool CutRim::isPoseUnchanged(unsigned frame) const
    {
        if (mPatches.empty())
            return true;
        for (const auto& patch : mPatches)
        {
            auto* surface = dynamic_cast<CutSurface*>(patch.skin.get());
            if (!surface)
                return false;
            std::unique_lock<std::mutex> lock(surface->mMutex);
            if (!surface->drawBuffer(frame))
                return false;
            if (surface->mPoseRevision == 0 || surface->mPoseRevision != patch.lastPoseRevision)
                return false;
        }
        return true;
    }

    bool CutRim::pose(osg::Geometry* buffer, unsigned frame) const
    {
        auto* output = static_cast<osg::Vec3Array*>(buffer->getVertexArray());
        auto it = output->begin();
        for (const auto& patch : mPatches)
        {
            const osg::Geometry* mesh = patch.skin;
            std::unique_lock<std::mutex> lock;
            if (auto* surface = dynamic_cast<CutSurface*>(patch.skin.get()))
            {
                lock = std::unique_lock(surface->mMutex);
                mesh = surface->drawBuffer(frame);
                patch.lastPoseRevision = surface->mPoseRevision;
            }
            if (!mesh)
                return false;
            const auto& points = *static_cast<const osg::Vec3Array*>(mesh->getVertexArray());
            for (unsigned corner : patch.corners)
                *it++ = points[corner];
        }
        output->dirty();
        return true;
    }
}
