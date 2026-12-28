#include "cutsurface.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <osg/BufferObject>
#include <osg/FrameStamp>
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
        osg::ref_ptr<osg::VertexBufferObject> staticVbo = new osg::VertexBufferObject;
        staticVbo->setUsage(GL_STATIC_DRAW_ARB);
        if (auto* color = getColorArray())
            color->setVertexBufferObject(staticVbo);
        for (unsigned unit = 0; unit < 7; ++unit)
            if (auto* tex = getTexCoordArray(unit))
                tex->setVertexBufferObject(staticVbo);
        for (auto& buffer : mDraw)
        {
            // Triple-buffered per-frame geometry (mDraw[frame % 3]) keeps DrawThread
            // reading an immutable slot while MainThread writes the next frame's pose,
            // so STATIC avoids serializing DrawThreadPerContext on endDynamicDrawBlock.
            // Share immutable color, UV(0..6) and primitive arrays across slots and
            // clone only the vertex/normal/tangent arrays updated by pose().
            buffer = new osg::Geometry(*this, osg::CopyOp::SHALLOW_COPY);
            buffer->setDataVariance(osg::Object::STATIC);
            buffer->setCullingActive(false);
            osg::ref_ptr<osg::VertexBufferObject> vbo = new osg::VertexBufferObject;
            vbo->setUsage(GL_DYNAMIC_DRAW_ARB);
            if (auto* verts = getVertexArray())
            {
                osg::ref_ptr<osg::Array> cloned = static_cast<osg::Array*>(verts->clone(osg::CopyOp::DEEP_COPY_ALL));
                cloned->setVertexBufferObject(vbo);
                buffer->setVertexArray(cloned);
            }
            if (auto* normals = getNormalArray())
            {
                osg::ref_ptr<osg::Array> cloned = static_cast<osg::Array*>(normals->clone(osg::CopyOp::DEEP_COPY_ALL));
                cloned->setVertexBufferObject(vbo);
                buffer->setNormalArray(cloned, normals->getBinding());
            }
            if (auto* tangents = getTexCoordArray(7))
            {
                osg::ref_ptr<osg::Array> cloned = static_cast<osg::Array*>(tangents->clone(osg::CopyOp::DEEP_COPY_ALL));
                cloned->setVertexBufferObject(vbo);
                buffer->setTexCoordArray(7, cloned);
            }
        }
        mLastTraversal = sQuery;
        mLastBufferIndex = mDraw.size();
        mForcePose = false;
    }

    void CutSurface::invalidatePose()
    {
        std::lock_guard lock(mMutex);
        mLastTraversal = sQuery;
        mForcePose = true;
    }

    void CutSurface::releaseGLObjects(osg::State* state) const
    {
        std::lock_guard lock(mMutex);
        for (const auto& buffer : mDraw)
            if (buffer)
                buffer->releaseGLObjects(state);
        if (mPick)
            mPick->releaseGLObjects(state);
        osg::Geometry::releaseGLObjects(state);
    }

    void CutSurface::resizeGLObjectBuffers(unsigned int maxSize)
    {
        std::lock_guard lock(mMutex);
        for (const auto& buffer : mDraw)
            if (buffer)
                buffer->resizeGLObjectBuffers(maxSize);
        if (mPick)
            mPick->resizeGLObjectBuffers(maxSize);
        osg::Geometry::resizeGLObjectBuffers(maxSize);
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
        const unsigned frame = visitor.getFrameStamp()
            ? visitor.getFrameStamp()->getFrameNumber()
            : visitor.getTraversalNumber();
        if (auto* buffer = drawBuffer(frame))
            buffer->accept(visitor);
    }

    osg::Geometry* CutSurface::drawBuffer(unsigned frame)
    {
        if (frame == sQuery)
            return pickBuffer();
        if (!mForcePose && mLastBufferIndex < mDraw.size() && mDraw[mLastBufferIndex])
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
            mForcePose = false;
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

    bool CutSurface::applyToDrawBuffers(const std::function<void(osg::Geometry&)>& fn)
    {
        std::lock_guard lock(mMutex);
        bool any = false;
        for (auto& buffer : mDraw)
        {
            if (!buffer)
                continue;
            fn(*buffer);
            any = true;
        }
        return any;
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
        if (&skin == this)
            return;
        const auto* vertices = dynamic_cast<const osg::Vec3Array*>(skin.getVertexArray());
        if (!vertices || contour.empty() || !(radius >= .01f))
            return;
        const float width = std::clamp(.39f * radius, .58f, 3.1f);
        const float repeats = std::clamp(std::round(radius / 5.f), 1.f, 6.f);
        auto* uv = static_cast<osg::Vec2Array*>(getTexCoordArray(0));
        auto* out = static_cast<osg::Vec3Array*>(getVertexArray());
        Patch patch{ &skin, {} };
        const osg::Vec3f normal = u ^ v;
        auto relative = toPose;
        relative.setTrans(toPose.getTrans() - center);
        std::vector<osg::Vec3f> relContour;
        relContour.reserve(contour.size());
        for (const auto& boundary : contour)
            relContour.push_back(boundary - center);
        const float maxRadiusSq = (radius + width) * (radius + width);
        const float widthSq = width * width;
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
                nearby |= std::abs(p * normal) <= width && p.length2() < maxRadiusSq;
            }
            if (!nearby)
                continue;
            std::array<float, 3> distancesSq;
            float minDistSq = std::numeric_limits<float>::max();
            unsigned first = 0;
            for (unsigned j = 0; j < 3; ++j)
            {
                float d = std::numeric_limits<float>::max();
                for (const auto& boundary : relContour)
                    d = std::min(d, (points[j] - boundary).length2());
                distancesSq[j] = d;
                if (d < minDistSq)
                {
                    minDistSq = d;
                    first = j;
                }
            }
            if (minDistSq >= widthSq)
                continue;
            std::array<float, 3> distances;
            for (unsigned j = 0; j < 3; ++j)
                distances[j] = std::sqrt(distancesSq[j]) / width;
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

    void CutRim::refreshStateSet()
    {
        auto* blood = BrutalBlood::get();
        if (!blood || mPatches.empty())
            return;
        setStateSet(blood->cutRimState());
        prepare();
    }

    void CutRim::accept(osg::NodeVisitor& visitor)
    {
        if (!visitor.asCullVisitor())
        {
            osg::Geometry::accept(visitor);
            return;
        }
        if (Settings::game().mNpcBloodDecals)
            CutSurface::accept(visitor);
    }

    bool CutRim::isCullEnabled() const
    {
        return Settings::game().mNpcBloodDecals;
    }

    bool CutRim::isPoseUnchanged(unsigned frame) const
    {
        if (frame == sQuery)
            return false;
        if (mPatches.empty())
            return true;
        for (const auto& patch : mPatches)
        {
            if (auto* surface = dynamic_cast<CutSurface*>(patch.skin.get()))
            {
                if (surface == this)
                    return false;
                std::lock_guard<std::mutex> lock(surface->mMutex);
                if (surface->mLastTraversal != frame || surface->mPoseRevision == 0
                    || surface->mPoseRevision != patch.lastPoseRevision)
                    return false;
            }
            else
            {
                const auto* verts = patch.skin ? patch.skin->getVertexArray() : nullptr;
                if (!verts)
                    return false;
                const std::uint64_t rev = static_cast<std::uint64_t>(verts->getModifiedCount()) + 1u;
                if (patch.lastPoseRevision != rev)
                    return false;
            }
        }
        return true;
    }

    bool CutRim::pose(osg::Geometry* buffer, unsigned frame) const
    {
        auto* output = dynamic_cast<osg::Vec3Array*>(buffer ? buffer->getVertexArray() : nullptr);
        if (!output)
            return false;
        auto it = output->begin();
        std::vector<std::uint64_t> nextRevisions;
        if (frame != sQuery)
            nextRevisions.reserve(mPatches.size());
        for (const auto& patch : mPatches)
        {
            const osg::Geometry* mesh = patch.skin;
            std::unique_lock<std::mutex> lock;
            std::uint64_t nextRev = patch.lastPoseRevision;
            if (auto* surface = dynamic_cast<CutSurface*>(patch.skin.get()))
            {
                if (surface == this)
                    return false;
                lock = std::unique_lock(surface->mMutex);
                mesh = frame == sQuery ? surface->pickBuffer() : surface->drawBuffer(frame);
                nextRev = surface->mPoseRevision;
            }
            else if (mesh && mesh->getVertexArray())
                nextRev = static_cast<std::uint64_t>(mesh->getVertexArray()->getModifiedCount()) + 1u;
            const auto* points = dynamic_cast<const osg::Vec3Array*>(mesh ? mesh->getVertexArray() : nullptr);
            if (!points)
                return false;
            const std::size_t remaining = static_cast<std::size_t>(output->end() - it);
            if (patch.corners.size() > remaining)
                return false;
            for (unsigned corner : patch.corners)
            {
                if (corner >= points->size())
                    return false;
                *it++ = (*points)[corner];
            }
            if (frame != sQuery)
                nextRevisions.push_back(nextRev);
        }
        if (frame != sQuery)
            for (std::size_t i = 0; i < mPatches.size(); ++i)
                mPatches[i].lastPoseRevision = nextRevisions[i];
        output->dirty();
        buffer->dirtyBound();
        return true;
    }
}
