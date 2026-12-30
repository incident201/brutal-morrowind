#include "surfacedecals.hpp"

#include <osg/BufferObject>
#include <osgUtil/CullVisitor>

#include <algorithm>
#include <cmath>
#include <utility>

namespace SceneUtil
{
    namespace
    {
        bool finite(const osg::Vec3f& value)
        {
            return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
        }
    }

    SurfaceDecals::SurfaceDecals(std::size_t maxPatches, std::size_t maxVerticesPerPatch)
        : mMaxPatches(maxPatches)
        , mMaxVerticesPerPatch(maxVerticesPerPatch)
    {
        mPatches.reserve(maxPatches);
    }

    bool SurfaceDecals::validateAnchors(const std::vector<Anchor>& vertices, std::size_t maxVerticesPerPatch)
    {
        if (vertices.empty() || vertices.size() % 3 != 0 || vertices.size() > maxVerticesPerPatch)
            return false;
        for (std::size_t i = 0; i < vertices.size(); ++i)
        {
            const Anchor& anchor = vertices[i];
            const float sum = anchor.weights.x() + anchor.weights.y() + anchor.weights.z();
            if (!finite(anchor.weights) || !std::isfinite(anchor.uv.x()) || !std::isfinite(anchor.uv.y())
                || std::abs(sum - 1.f) > 1e-3f || anchor.weights.x() < -1e-4f
                || anchor.weights.y() < -1e-4f || anchor.weights.z() < -1e-4f
                || anchor.indices != vertices[i - i % 3].indices)
                return false;
        }
        return true;
    }

    SurfaceDecals::PatchId SurfaceDecals::addPatch(
        const std::vector<Anchor>& vertices, osg::StateSet* state, osg::Node::NodeMask mask,
        std::shared_ptr<const osg::Vec4f> patchColor)
    {
        if (!mMaxPatches || !state || !mask || !validateAnchors(vertices, mMaxVerticesPerPatch))
            return 0;

        Patch patch;
        patch.id = mNextPatch++;
        patch.data = { vertices, state, mask, std::move(patchColor) };
        for (Anchor& anchor : patch.data.vertices)
            anchor.weights /= anchor.weights.x() + anchor.weights.y() + anchor.weights.z();
        osg::ref_ptr<osg::Vec2Array> uv = new osg::Vec2Array;
        uv->reserve(vertices.size());
        for (const Anchor& anchor : vertices)
            uv->push_back(anchor.uv);
        uv->setVertexBufferObject(new osg::VertexBufferObject);
        osg::ref_ptr<osg::Vec4Array> color;
        for (auto& buffer : patch.buffers)
        {
            auto& geometry = buffer.geometry;
            geometry = new osg::Geometry;
            // Triple-buffered per-frame geometry (buffers[frame % 3]) keeps DrawThread
            // reading an immutable slot without blocking DrawThreadPerContext.
            geometry->setDataVariance(osg::Object::STATIC);
            geometry->setName("Surface decal");
            geometry->setNodeMask(mask);
            geometry->setStateSet(state);
            geometry->setUseDisplayList(false);
            geometry->setUseVertexBufferObjects(true);
            // The source drawable supplies the conservative animated bound.
            geometry->setCullingActive(false);
            osg::ref_ptr<osg::VertexBufferObject> vbo = new osg::VertexBufferObject;
            vbo->setUsage(GL_DYNAMIC_DRAW_ARB);
            osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array(vertices.size());
            osg::ref_ptr<osg::Vec3Array> normals = new osg::Vec3Array(vertices.size());
            positions->setVertexBufferObject(vbo);
            normals->setVertexBufferObject(vbo);
            geometry->setVertexArray(positions);
            geometry->setNormalArray(normals, osg::Array::BIND_PER_VERTEX);
            geometry->setTexCoordArray(0, uv, osg::Array::BIND_PER_VERTEX);
            // Only immutable white can be shared with the previous draw frame.
            if (!color || patch.data.color)
            {
                color = new osg::Vec4Array;
                color->push_back(patch.data.color ? *patch.data.color : osg::Vec4f(1.f, 1.f, 1.f, 1.f));
            }
            geometry->setColorArray(color, osg::Array::BIND_OVERALL);
            geometry->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, vertices.size()));
        }
        // Prepare all buffers before changing the visible patch collection.
        if (mPatches.size() == mMaxPatches)
        {
            retireState(std::move(mPatches.front().data.stateSet));
            mPatches.erase(mPatches.begin());
            ++mEvicted;
        }
        mPatches.push_back(std::move(patch));
        return mPatches.back().id;
    }

    void SurfaceDecals::retireState(osg::ref_ptr<osg::StateSet> state)
    {
        if (state)
            mRetiredStates.push_back({ std::move(state), mLastCullFrame });
    }

    void SurfaceDecals::pruneRetiredStates(unsigned int frameNumber)
    {
        if (mRetiredStates.empty())
            return;
        std::erase_if(mRetiredStates, [&](const RetiredState& entry) {
            return frameNumber >= entry.retiredFrame + 4u;
        });
    }

    void SurfaceDecals::removePatch(PatchId id)
    {
        const auto patch = std::ranges::find(mPatches, id, &Patch::id);
        if (patch != mPatches.end())
        {
            retireState(std::move(patch->data.stateSet));
            mPatches.erase(patch);
        }
    }

    void SurfaceDecals::setPatchState(PatchId id, osg::StateSet* state)
    {
        const auto patch = std::ranges::find(mPatches, id, &Patch::id);
        if (patch != mPatches.end() && patch->data.stateSet != state)
        {
            retireState(std::move(patch->data.stateSet));
            patch->data.stateSet = state;
        }
    }

    void SurfaceDecals::clear()
    {
        for (Patch& patch : mPatches)
            retireState(std::move(patch.data.stateSet));
        mPatches.clear();
    }

    std::size_t SurfaceDecals::vertexCount() const
    {
        std::size_t result = 0;
        for (const Patch& patch : mPatches)
            result += patch.data.vertices.size();
        return result;
    }

    bool SurfaceDecals::evaluate(const osg::Vec3Array& sourcePositions, const osg::Vec3Array* sourceNormals,
        osg::Array::Binding normalBinding, const PatchData& patch,
        osg::Vec3Array& positions, osg::Vec3Array& normals)
    {
        if (positions.size() != patch.vertices.size() || normals.size() != positions.size())
            return false;
        const bool perVertexNormals = sourceNormals && sourceNormals->size() == sourcePositions.size()
            && normalBinding == osg::Array::BIND_PER_VERTEX;
        const bool overallNormal = sourceNormals && !sourceNormals->empty()
            && normalBinding == osg::Array::BIND_OVERALL;
        for (std::size_t i = 0; i < patch.vertices.size(); ++i)
        {
            const Anchor& anchor = patch.vertices[i];
            const auto& index = anchor.indices;
            if (index[0] >= sourcePositions.size() || index[1] >= sourcePositions.size()
                || index[2] >= sourcePositions.size())
                return false;
            const osg::Vec3f& a = sourcePositions[index[0]];
            const osg::Vec3f& b = sourcePositions[index[1]];
            const osg::Vec3f& c = sourcePositions[index[2]];
            // The affine form avoids multiplying the whole world/local origin
            // by a slightly rounded barycentric sum.
            positions[i] = a + (b - a) * anchor.weights.y() + (c - a) * anchor.weights.z();
            osg::Vec3f normal;
            if (perVertexNormals)
                normal = (*sourceNormals)[index[0]] * anchor.weights.x()
                    + (*sourceNormals)[index[1]] * anchor.weights.y()
                    + (*sourceNormals)[index[2]] * anchor.weights.z();
            else if (overallNormal)
                normal = sourceNormals->front();
            if (!finite(normal) || normal.length2() < 1e-12f)
            {
                normal = (b - a) ^ (c - a);
                normal.normalize();
            }
            if (!finite(positions[i]) || !finite(normal))
                return false;
            // Preserve interpolated source normals. Normalizing each newly
            // clipped vertex would change per-pixel lighting across the patch.
            normals[i] = normal;
        }
        return true;
    }

    bool SurfaceDecals::evaluate(const osg::Geometry& current, const PatchData& patch,
        osg::Vec3Array& positions, osg::Vec3Array& normals)
    {
        const auto* sourcePositions = dynamic_cast<const osg::Vec3Array*>(current.getVertexArray());
        const auto* sourceNormals = dynamic_cast<const osg::Vec3Array*>(current.getNormalArray());
        if (!sourcePositions)
            return false;
        return evaluate(*sourcePositions, sourceNormals,
            static_cast<osg::Array::Binding>(current.getNormalBinding()), patch, positions, normals);
    }

    void SurfaceDecals::cull(const osg::Geometry& current, osgUtil::CullVisitor& visitor)
    {
        const unsigned int frameNumber
            = visitor.getFrameStamp() ? visitor.getFrameStamp()->getFrameNumber() : visitor.getTraversalNumber();
        mLastCullFrame = frameNumber;
        pruneRetiredStates(frameNumber);
        if (mPatches.empty())
            return;
        const unsigned int bufferIndex = frameNumber % 3;
        const auto* vertices = current.getVertexArray();
        const auto* normals = current.getNormalArray();
        const Source source{ vertices, normals, vertices ? vertices->getModifiedCount() : 0u,
            normals ? normals->getModifiedCount() : 0u, current.getNormalBinding() };
        // apply(source) has already popped the source's own StateSet; reproduce
        // it here beneath the patch's explicitly supplied material overrides.
        const osg::StateSet* sourceState = current.getStateSet();
        if (sourceState)
            visitor.pushStateSet(sourceState);
        for (Patch& patch : mPatches)
        {
            auto& buffer = patch.buffers[bufferIndex];
            osg::Geometry& geometry = *buffer.geometry;
            if (!patch.data.stateSet || !visitor.validNodeMask(geometry))
                continue;
            if (buffer.source != source)
            {
                auto* positions = static_cast<osg::Vec3Array*>(geometry.getVertexArray());
                auto* patchNormals = static_cast<osg::Vec3Array*>(geometry.getNormalArray());
                buffer.valid = evaluate(current, patch.data, *positions, *patchNormals);
                buffer.source = source;
                ++mEvaluations;
                if (buffer.valid)
                {
                    positions->dirty();
                    patchNormals->dirty();
                    geometry.dirtyBound();
                }
            }
            if (buffer.valid)
            {
                // Colour can change on a rigid surface without invalidating its anchors.
                if (patch.data.color)
                {
                    auto* color = static_cast<osg::Vec4Array*>(geometry.getColorArray());
                    if (color->front() != *patch.data.color)
                    {
                        color->front() = *patch.data.color;
                        color->dirty();
                    }
                }
                if (geometry.getStateSet() != patch.data.stateSet)
                    geometry.setStateSet(patch.data.stateSet);
                geometry.accept(visitor);
            }
        }
        if (sourceState)
            visitor.popStateSet();
    }
}
