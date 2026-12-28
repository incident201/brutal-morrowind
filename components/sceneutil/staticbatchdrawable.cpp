#include "staticbatchdrawable.hpp"

#include "batchdrawstate.hpp"

#include <algorithm>
#include <unordered_map>

#include <osg/GLExtensions>
#include <osg/Program>
#include <osg/State>
#include <osg/VertexArrayState>

namespace SceneUtil
{
    namespace
    {
        osg::ref_ptr<osg::Geometry> buildFallbackGeometry(
            const std::vector<const StaticBatchInput*>& pieces, const osg::StateSet* stateSet,
            osg::VertexBufferObject* sharedVbo, osg::ElementBufferObject* sharedEbo,
            StaticBatchBuildResult::FallbackEntry& outEntry)
        {
            std::size_t totalVerts = 0;
            std::size_t totalIndices = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint8_t uvMask = 0;
            for (const StaticBatchInput* p : pieces)
            {
                totalVerts += p->positions.size();
                totalIndices += p->indices.size();
                hasNormals = hasNormals || !p->normals.empty();
                hasTangents = hasTangents || !p->tangents.empty();
                hasColors = hasColors || !p->colors.empty();
                uvMask |= p->uvMask;
            }
            if (totalVerts == 0 || totalIndices == 0)
                return nullptr;

            osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;
            geom->setUseDisplayList(false);
            geom->setUseVertexBufferObjects(true);
            geom->setDataVariance(osg::Object::STATIC);
            if (stateSet)
            {
                osg::ref_ptr<osg::StateSet> ss = new osg::StateSet(*stateSet, osg::CopyOp::SHALLOW_COPY);
                const auto uniforms = stateSet->getUniformList();
                for (const auto& [name, up] : uniforms)
                    if (up.first)
                        if (auto interned = internImmutableUniform(up.first.get()))
                            ss->addUniform(const_cast<osg::Uniform*>(interned.get()), up.second);
                geom->setStateSet(ss.get());
            }

            osg::ref_ptr<osg::Vec3Array> posArr = new osg::Vec3Array;
            posArr->reserve(totalVerts);
            if (sharedVbo)
                posArr->setVertexBufferObject(sharedVbo);

            osg::ref_ptr<osg::Vec3Array> normArr = hasNormals ? new osg::Vec3Array : nullptr;
            if (normArr)
            {
                normArr->reserve(totalVerts);
                if (sharedVbo)
                    normArr->setVertexBufferObject(sharedVbo);
            }
            osg::ref_ptr<osg::Vec4Array> tangArr = hasTangents ? new osg::Vec4Array : nullptr;
            if (tangArr)
            {
                tangArr->reserve(totalVerts);
                if (sharedVbo)
                    tangArr->setVertexBufferObject(sharedVbo);
            }
            osg::ref_ptr<osg::Vec4Array> colArr = hasColors ? new osg::Vec4Array : nullptr;
            if (colArr)
            {
                colArr->reserve(totalVerts);
                if (sharedVbo)
                    colArr->setVertexBufferObject(sharedVbo);
            }
            std::array<osg::ref_ptr<osg::Vec2Array>, 4> uvArrs;
            for (unsigned int u = 0; u < 4; ++u)
            {
                if (uvMask & (1u << u))
                {
                    uvArrs[u] = new osg::Vec2Array;
                    uvArrs[u]->reserve(totalVerts);
                    if (sharedVbo)
                        uvArrs[u]->setVertexBufferObject(sharedVbo);
                }
            }

            osg::ref_ptr<osg::DrawElementsUInt> idxArr = new osg::DrawElementsUInt(GL_TRIANGLES);
            idxArr->reserve(totalIndices);
            if (sharedEbo)
                idxArr->setElementBufferObject(sharedEbo);

            outEntry.fullIndices.reserve(totalIndices);
            outEntry.slices.reserve(pieces.size());
            outEntry.vertexSpans.reserve(pieces.size());

            std::uint32_t baseVertex = 0;
            for (const StaticBatchInput* piece : pieces)
            {
                const std::uint32_t idxStart = static_cast<std::uint32_t>(outEntry.fullIndices.size());
                posArr->insert(posArr->end(), piece->positions.begin(), piece->positions.end());
                if (normArr)
                {
                    if (piece->normals.size() == piece->positions.size())
                        normArr->insert(normArr->end(), piece->normals.begin(), piece->normals.end());
                    else
                        normArr->insert(normArr->end(), piece->positions.size(), osg::Vec3f(0.f, 0.f, 1.f));
                }
                if (tangArr)
                {
                    if (piece->tangents.size() == piece->positions.size())
                        tangArr->insert(tangArr->end(), piece->tangents.begin(), piece->tangents.end());
                    else
                        tangArr->insert(tangArr->end(), piece->positions.size(), osg::Vec4f(1.f, 0.f, 0.f, 1.f));
                }
                if (colArr)
                {
                    if (piece->colors.size() == piece->positions.size())
                        colArr->insert(colArr->end(), piece->colors.begin(), piece->colors.end());
                    else
                        colArr->insert(colArr->end(), piece->positions.size(), osg::Vec4f(1.f, 1.f, 1.f, 1.f));
                }
                for (unsigned int u = 0; u < 4; ++u)
                {
                    if (uvArrs[u])
                    {
                        if (piece->uvs[u].size() == piece->positions.size())
                            uvArrs[u]->insert(uvArrs[u]->end(), piece->uvs[u].begin(), piece->uvs[u].end());
                        else
                            uvArrs[u]->insert(uvArrs[u]->end(), piece->positions.size(), osg::Vec2f(0.f, 0.f));
                    }
                }
                for (std::uint32_t idx : piece->indices)
                {
                    const std::uint32_t shifted = baseVertex + idx;
                    idxArr->push_back(shifted);
                    outEntry.fullIndices.push_back(shifted);
                }
                const std::uint32_t idxCount = static_cast<std::uint32_t>(piece->indices.size());
                if (!outEntry.slices.empty() && outEntry.slices.back().ownerId == piece->ownerId)
                    outEntry.slices.back().indexCount += idxCount;
                else
                    outEntry.slices.push_back({ piece->ownerId, idxStart, idxCount });
                outEntry.vertexSpans.push_back({ piece->ownerId, static_cast<std::uint32_t>(piece->positions.size()) });
                baseVertex += static_cast<std::uint32_t>(piece->positions.size());
            }

            geom->setVertexArray(posArr);
            if (normArr)
                geom->setNormalArray(normArr, osg::Array::BIND_PER_VERTEX);
            if (tangArr)
                geom->setTexCoordArray(7, tangArr, osg::Array::BIND_PER_VERTEX);
            if (colArr)
                geom->setColorArray(colArr, osg::Array::BIND_PER_VERTEX);
            for (unsigned int u = 0; u < 4; ++u)
                if (uvArrs[u])
                    geom->setTexCoordArray(u, uvArrs[u], osg::Array::BIND_PER_VERTEX);
            geom->addPrimitiveSet(idxArr);
            outEntry.geometry = geom;
            return geom;
        }
    }

    StaticBatchDrawable::StaticBatchDrawable(std::shared_ptr<const Snapshot> snapshot, osg::StateSet* stateSet)
        : mSnapshot(std::move(snapshot))
    {
        setUseDisplayList(false);
        setUseVertexBufferObjects(true);
        setUseVertexArrayObject(false);
        setDataVariance(osg::Object::STATIC);
        if (stateSet)
            setStateSet(stateSet);
        if (mSnapshot && mSnapshot->totalBounds.valid())
            setInitialBound(mSnapshot->totalBounds);
    }

    StaticBatchDrawable::StaticBatchDrawable(const StaticBatchDrawable& other, const osg::CopyOp& copyop)
        : osg::Drawable(other, copyop)
        , mSnapshot(other.mSnapshot)
    {
    }

    osg::BoundingBox StaticBatchDrawable::computeBoundingBox() const
    {
        return mSnapshot ? mSnapshot->totalBounds : osg::BoundingBox();
    }

    void StaticBatchDrawable::accept(osg::PrimitiveFunctor& pf) const
    {
        const auto snap = mSnapshot;
        if (!snap || !snap->positions || !snap->indices || snap->subBatches.empty())
            return;
        pf.setVertexArray(static_cast<unsigned int>(snap->positions->size()), snap->positions->asVector().data());
        const auto* idxData = snap->indices->asVector().data();
        for (const SubBatch& sub : snap->subBatches)
        {
            if (sub.indexCount > 0)
                pf.drawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), idxData + sub.indexOffset);
        }
    }

    void StaticBatchDrawable::compileGLObjects(osg::RenderInfo& renderInfo) const
    {
        const auto snap = mSnapshot;
        if (!snap || !renderInfo.getState())
            return;
        osg::State& state = *renderInfo.getState();
        const unsigned int contextID = state.getContextID();
        if (snap->vbo)
        {
            if (osg::GLBufferObject* vbo = snap->vbo->getOrCreateGLBufferObject(contextID))
                if (vbo->isDirty())
                    vbo->compileBuffer();
        }
        if (snap->ebo)
        {
            if (osg::GLBufferObject* ebo = snap->ebo->getOrCreateGLBufferObject(contextID))
                if (ebo->isDirty())
                    ebo->compileBuffer();
        }
        std::unordered_set<const osg::Texture*> compiled;
        for (const SubBatch& sub : snap->subBatches)
        {
            for (std::size_t u = 0; u < kMaxTexUnits; ++u)
            {
                if ((sub.texUnitMask & (1u << u)) && sub.textures[u] && compiled.insert(sub.textures[u].get()).second)
                    sub.textures[u]->compileGLObjects(state);
            }
        }
    }

    void StaticBatchDrawable::releaseGLObjects(osg::State* state) const
    {
        osg::Drawable::releaseGLObjects(state);
        const auto& snap = mSnapshot;
        if (!snap)
            return;
        if (state != nullptr)
        {
            if (snap->vbo)
                snap->vbo->releaseGLObjects(state);
            if (snap->ebo)
                snap->ebo->releaseGLObjects(state);
            return;
        }
        if (snap.use_count() > 1)
            return;
        // Skip releasing BufferObjects shared with sibling live drawables (e.g.
        // cloneWithExcludedOwners() sharing oldSnap->vbo); OSG's buffer GC will
        // reclaim them once the final owning drawable releases them.
        const auto isUnsharedBuffer = [](const osg::BufferObject* bo) {
            return bo && bo->referenceCount() <= static_cast<int>(1 + bo->getNumBufferData());
        };
        if (isUnsharedBuffer(snap->vbo.get()))
            snap->vbo->releaseGLObjects(nullptr);
        if (isUnsharedBuffer(snap->ebo.get()))
            snap->ebo->releaseGLObjects(nullptr);
    }

    void StaticBatchDrawable::drawImplementation(osg::RenderInfo& renderInfo) const
    {
        const auto snap = mSnapshot;
        if (!snap || !snap->positions || !snap->indices || snap->subBatches.empty() || !renderInfo.getState())
            return;

        osg::State& state = *renderInfo.getState();
        const unsigned int contextID = state.getContextID();
        const auto frustum = BatchStateUtil::extractLocalFrustum(state.getModelViewMatrix(), state.getProjectionMatrix());

        // Fast visibility pre-check: avoid VBO/EBO/state touches if every sub-batch is culled.
        std::size_t firstVisible = snap->subBatches.size();
        for (std::size_t i = 0; i < snap->subBatches.size(); ++i)
        {
            const SubBatch& sub = snap->subBatches[i];
            if (sub.indexCount > 0 && intersectsFrustum(sub.bounds, frustum))
            {
                firstVisible = i;
                break;
            }
        }
        if (firstVisible == snap->subBatches.size())
            return;

        BatchDrawState drawState(state, *snap);

        // Bind shared VBO + vertex attributes + shared EBO ONCE for all visible sub-batches
        // using OSG's own VertexArrayState so internal VBO/VAO tracking stays consistent.
        osg::VertexArrayState* vas = state.getCurrentVertexArrayState();
        if (!vas)
            return;
        BatchVertexArrayUtil::restoreVboSupport(state, *vas);

        if (snap->tangents || snap->uvs[0] || snap->uvs[1] || snap->uvs[2] || snap->uvs[3])
            BatchVertexArrayUtil::ensureTexCoordUnits(*vas, 8);

        vas->lazyDisablingOfVertexAttributes();

        osg::GLBufferObject* vbo = snap->vbo ? snap->vbo->getOrCreateGLBufferObject(contextID) : nullptr;
        BatchVertexArrayUtil::bindOrUnbindVbo(state, *vas, vbo);

        vas->setVertexArray(state, snap->positions.get());
        if (snap->normals)
            vas->setNormalArray(state, snap->normals.get());
        if (snap->colors)
            vas->setColorArray(state, snap->colors.get());
        if (snap->tangents)
            vas->setTexCoordArray(state, 7, snap->tangents.get());
        for (unsigned int u = 0; u < 4; ++u)
            if (snap->uvs[u])
                vas->setTexCoordArray(state, u, snap->uvs[u].get());

        vas->applyDisablingOfVertexAttributes(state);

        osg::GLBufferObject* ebo = snap->ebo ? snap->ebo->getOrCreateGLBufferObject(contextID) : nullptr;
        std::uintptr_t eboBaseOffset = 0;
        const std::uint32_t* clientIndices = nullptr;
        BatchVertexArrayUtil::bindOrUnbindEbo(state, *vas, ebo);
        if (ebo)
            eboBaseOffset = static_cast<std::uintptr_t>(ebo->getOffset(snap->indices->getBufferIndex()));
        else
            clientIndices = snap->indices->asVector().data();

        if (drawState.opaqueShadow())
        {
            // Coalesce contiguous visible sub-batches into minimal glDrawElements calls
            // (zero texture binds, zero material uniform updates).
            std::size_t i = firstVisible;
            while (i < snap->subBatches.size())
            {
                const SubBatch& firstSub = snap->subBatches[i];
                if (firstSub.indexCount == 0 || (i != firstVisible && !intersectsFrustum(firstSub.bounds, frustum)))
                {
                    ++i;
                    continue;
                }
                const std::uint32_t runOffset = firstSub.indexOffset;
                std::uint32_t runCount = firstSub.indexCount;
                ++i;
                while (i < snap->subBatches.size())
                {
                    const SubBatch& nextSub = snap->subBatches[i];
                    if (nextSub.indexCount == 0 || !intersectsFrustum(nextSub.bounds, frustum))
                        break;
                    if (nextSub.indexOffset != runOffset + runCount)
                        break;
                    runCount += nextSub.indexCount;
                    ++i;
                }
                if (ebo)
                {
                    const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                        eboBaseOffset + static_cast<std::uintptr_t>(runOffset) * sizeof(GLuint));
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(runCount), GL_UNSIGNED_INT, offsetPtr);
                }
                else
                {
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(runCount), GL_UNSIGNED_INT,
                        clientIndices + runOffset);
                }
            }
        }
        else
        {
            for (std::size_t i = firstVisible; i < snap->subBatches.size(); ++i)
            {
                const SubBatch& sub = snap->subBatches[i];
                if (sub.indexCount == 0)
                    continue;
                if (i != firstVisible && !intersectsFrustum(sub.bounds, frustum))
                    continue;

                drawState.apply(sub.materialIndex, sub.texUnitMask, sub.textures);

                if (ebo)
                {
                    const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                        eboBaseOffset + static_cast<std::uintptr_t>(sub.indexOffset) * sizeof(GLuint));
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT, offsetPtr);
                }
                else
                {
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT,
                        clientIndices + sub.indexOffset);
                }
            }
        }

        // Synchronize / invalidate all touched OSG GL state caches before returning.
        BatchVertexArrayUtil::cleanup(state, *vas);
    }

    osg::ref_ptr<StaticBatchDrawable> StaticBatchDrawable::cloneWithExcludedOwners(
        const std::unordered_set<std::uint64_t>& excludedOwners, std::size_t& outLiveIndices) const
    {
        outLiveIndices = 0;
        const auto oldSnap = mSnapshot;
        if (!oldSnap)
            return nullptr;

        auto newSnap = std::make_shared<Snapshot>();
        // Reuse the exact immutable vertex buffer & vertex arrays (zero vertex re-upload).
        newSnap->vbo = oldSnap->vbo;
        newSnap->positions = oldSnap->positions;
        newSnap->normals = oldSnap->normals;
        newSnap->tangents = oldSnap->tangents;
        newSnap->colors = oldSnap->colors;
        newSnap->uvs = oldSnap->uvs;
        newSnap->materials = oldSnap->materials;
        newSnap->baseUniforms = oldSnap->baseUniforms;
        newSnap->usedTexUnitMask = oldSnap->usedTexUnitMask;
        newSnap->hasAlphaTest = oldSnap->hasAlphaTest;
        newSnap->samplerNameIDs = oldSnap->samplerNameIDs;

        std::size_t estimatedIndices = 0;
        for (const SubBatch& sub : oldSnap->subBatches)
            for (const Slice& sl : sub.slices)
                if (!excludedOwners.contains(sl.ownerId))
                    estimatedIndices += sl.indexCount;
        if (estimatedIndices == 0)
            return nullptr;

        newSnap->ebo = new osg::ElementBufferObject;
        newSnap->ebo->setUsage(GL_STATIC_DRAW_ARB);
        newSnap->indices = new osg::DrawElementsUInt(GL_TRIANGLES);
        newSnap->indices->reserve(estimatedIndices);
        newSnap->indices->setElementBufferObject(newSnap->ebo);
        newSnap->subBatches.reserve(oldSnap->subBatches.size());

        const auto& oldIdx = oldSnap->indices->asVector();
        for (const SubBatch& oldSub : oldSnap->subBatches)
        {
            SubBatch newSub;
            newSub.materialIndex = oldSub.materialIndex;
            newSub.texUnitMask = oldSub.texUnitMask;
            newSub.textures = oldSub.textures;
            newSub.indexOffset = static_cast<std::uint32_t>(newSnap->indices->size());
            newSub.slices.reserve(oldSub.slices.size());

            for (const Slice& sl : oldSub.slices)
            {
                if (excludedOwners.contains(sl.ownerId) || sl.indexCount == 0)
                    continue;
                const std::uint32_t srcStart = oldSub.indexOffset + sl.indexOffset;
                const std::uint32_t dstLocalOffset
                    = static_cast<std::uint32_t>(newSnap->indices->size()) - newSub.indexOffset;
                newSnap->indices->insert(
                    newSnap->indices->end(), oldIdx.begin() + srcStart, oldIdx.begin() + srcStart + sl.indexCount);
                newSub.slices.push_back({ sl.ownerId, dstLocalOffset, sl.indexCount, sl.bounds });
                newSub.bounds.expandBy(sl.bounds);
            }

            newSub.indexCount = static_cast<std::uint32_t>(newSnap->indices->size()) - newSub.indexOffset;
            if (newSub.indexCount > 0)
            {
                newSnap->totalBounds.expandBy(newSub.bounds);
                newSnap->subBatches.push_back(std::move(newSub));
            }
        }

        newSnap->totalIndices = newSnap->indices->size();
        outLiveIndices = newSnap->totalIndices;
        if (newSnap->totalIndices == 0)
            return nullptr;

        return new StaticBatchDrawable(std::move(newSnap), const_cast<osg::StateSet*>(getStateSet()));
    }

    StaticBatchBuildResult StaticBatchBuilder::build(const std::vector<const StaticBatchInput*>& inputs) const
    {
        StaticBatchBuildResult result;
        if (inputs.empty())
            return result;

        struct SubGroupAccum
        {
            osg::ref_ptr<const osg::StateSet> sampleStateSet;
            std::vector<const StaticBatchInput*> pieces;
            std::size_t totalVerts = 0;
            std::size_t totalIndices = 0;
        };

        struct PartitionAccum
        {
            osg::ref_ptr<const osg::StateSet> sampleStateSet;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint8_t uvMask = 0;
            std::unordered_map<std::string, SubGroupAccum> subGroups;
        };

        std::unordered_map<std::string, PartitionAccum> partitions;
        std::vector<SubGroupAccum> fallbackGroups;

        for (const StaticBatchInput* in : inputs)
        {
            if (!in || in->positions.empty() || in->indices.empty())
                continue;
            if (!BatchStateUtil::isEligibleForMultiDrawBatch(in->stateSet.get()))
            {
                // Preserve per-piece sorting for fallback drawables (in particular, blood decals).
                auto& fg = fallbackGroups.emplace_back();
                if (!fg.sampleStateSet)
                    fg.sampleStateSet = in->stateSet;
                fg.pieces.push_back(in);
                fg.totalVerts += in->positions.size();
                fg.totalIndices += in->indices.size();
                continue;
            }

            const std::string pkey = BatchStateUtil::buildPartitionKey(in->stateSet.get(),
                !in->normals.empty(), !in->tangents.empty(), !in->colors.empty(), in->uvMask);
            auto& part = partitions[pkey];
            if (!part.sampleStateSet)
            {
                part.sampleStateSet = in->stateSet;
                part.hasNormals = !in->normals.empty();
                part.hasTangents = !in->tangents.empty();
                part.hasColors = !in->colors.empty();
                part.uvMask = in->uvMask;
            }
            const std::string skey = BatchStateUtil::buildSubBatchKey(in->stateSet.get());
            auto& sg = part.subGroups[skey];
            if (!sg.sampleStateSet)
                sg.sampleStateSet = in->stateSet;
            sg.pieces.push_back(in);
            sg.totalVerts += in->positions.size();
            sg.totalIndices += in->indices.size();
        }

        // Shared VBO/EBO for fallback geometries (transparent / single-subbatch / custom state).
        osg::ref_ptr<osg::VertexBufferObject> fallbackVbo = new osg::VertexBufferObject;
        fallbackVbo->setUsage(GL_STATIC_DRAW_ARB);
        osg::ref_ptr<osg::ElementBufferObject> fallbackEbo = new osg::ElementBufferObject;
        fallbackEbo->setUsage(GL_STATIC_DRAW_ARB);

        for (auto& [pkey, part] : partitions)
        {
            if (part.subGroups.size() < minSubBatchesForBatchDrawable)
            {
                for (auto& [skey, sg] : part.subGroups)
                {
                    StaticBatchBuildResult::FallbackEntry entry;
                    if (buildFallbackGeometry(sg.pieces, sg.sampleStateSet.get(), fallbackVbo.get(), fallbackEbo.get(), entry))
                        result.fallbacks.push_back(std::move(entry));
                }
                continue;
            }

            std::vector<const osg::StateSet*> states;
            states.reserve(part.subGroups.size());
            std::size_t totalVerts = 0;
            std::size_t totalIndices = 0;
            for (const auto& [key, group] : part.subGroups)
            {
                states.push_back(group.sampleStateSet.get());
                totalVerts += group.totalVerts;
                totalIndices += group.totalIndices;
            }
            auto partState = BatchStateUtil::buildPartitionStateSet(part.sampleStateSet.get(), states);

            // Build deduplicated material uniform sets & sort sub-groups by (materialIndex, tex0, tex1...).
            struct PreparedSub
            {
                const SubGroupAccum* acc = nullptr;
                std::uint32_t materialIndex = 0;
                std::uint8_t texUnitMask = 0;
                std::array<osg::ref_ptr<const osg::Texture>, StaticBatchDrawable::kMaxTexUnits> textures;
            };

            auto snap = std::make_shared<StaticBatchDrawable::Snapshot>();
            snap->usedTexUnitMask = partState.usedTexUnitMask;
            snap->hasAlphaTest = partState.hasAlphaTest;
            snap->samplerNameIDs = partState.samplerNameIDs;
            snap->baseUniforms = std::move(partState.baseUniforms);
            BatchStateUtil::MaterialTable materials(partState, snap->materials);
            std::vector<PreparedSub> prepared;
            prepared.reserve(part.subGroups.size());

            for (const auto& [skey, sg] : part.subGroups)
            {
                PreparedSub ps;
                ps.acc = &sg;

                ps.materialIndex = materials.prepare(*sg.sampleStateSet, ps.textures, ps.texUnitMask);
                prepared.push_back(std::move(ps));
            }

            // Sort sub-batches to minimize material uniform switches first, then texture switches.
            std::sort(prepared.begin(), prepared.end(), [](const PreparedSub& a, const PreparedSub& b) {
                if (a.materialIndex != b.materialIndex)
                    return a.materialIndex < b.materialIndex;
                for (std::size_t u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                {
                    if (a.textures[u].get() != b.textures[u].get())
                        return a.textures[u].get() < b.textures[u].get();
                }
                return false;
            });

            // Pack all vertices & indices of this partition into ONE shared static VBO + ONE EBO.
            snap->vbo = new osg::VertexBufferObject;
            snap->vbo->setUsage(GL_STATIC_DRAW_ARB);
            snap->ebo = new osg::ElementBufferObject;
            snap->ebo->setUsage(GL_STATIC_DRAW_ARB);

            snap->positions = new osg::Vec3Array;
            snap->positions->reserve(totalVerts);
            snap->positions->setVertexBufferObject(snap->vbo);
            if (part.hasNormals)
            {
                snap->normals = new osg::Vec3Array;
                snap->normals->reserve(totalVerts);
                snap->normals->setVertexBufferObject(snap->vbo);
            }
            if (part.hasTangents)
            {
                snap->tangents = new osg::Vec4Array;
                snap->tangents->reserve(totalVerts);
                snap->tangents->setVertexBufferObject(snap->vbo);
            }
            if (part.hasColors)
            {
                snap->colors = new osg::Vec4Array;
                snap->colors->reserve(totalVerts);
                snap->colors->setVertexBufferObject(snap->vbo);
            }
            for (unsigned int u = 0; u < 4; ++u)
            {
                if (part.uvMask & (1u << u))
                {
                    snap->uvs[u] = new osg::Vec2Array;
                    snap->uvs[u]->reserve(totalVerts);
                    snap->uvs[u]->setVertexBufferObject(snap->vbo);
                }
            }
            snap->indices = new osg::DrawElementsUInt(GL_TRIANGLES);
            snap->indices->reserve(totalIndices);
            snap->indices->setElementBufferObject(snap->ebo);
            snap->subBatches.reserve(prepared.size());

            StaticBatchBuildResult::BatchEntry batchEntry;
            std::uint32_t baseVertex = 0;

            for (const PreparedSub& ps : prepared)
            {
                StaticBatchDrawable::SubBatch sub;
                sub.materialIndex = ps.materialIndex;
                sub.texUnitMask = ps.texUnitMask;
                sub.textures = ps.textures;
                sub.indexOffset = static_cast<std::uint32_t>(snap->indices->size());
                sub.slices.reserve(ps.acc->pieces.size());

                for (const StaticBatchInput* piece : ps.acc->pieces)
                {
                    const std::uint32_t localIdxOffset
                        = static_cast<std::uint32_t>(snap->indices->size()) - sub.indexOffset;
                    osg::BoundingBoxf pieceBounds;
                    for (const osg::Vec3f& p : piece->positions)
                    {
                        snap->positions->push_back(p);
                        pieceBounds.expandBy(p);
                    }
                    if (snap->normals)
                    {
                        if (piece->normals.size() == piece->positions.size())
                            snap->normals->insert(snap->normals->end(), piece->normals.begin(), piece->normals.end());
                        else
                            snap->normals->insert(snap->normals->end(), piece->positions.size(), osg::Vec3f(0.f, 0.f, 1.f));
                    }
                    if (snap->tangents)
                    {
                        if (piece->tangents.size() == piece->positions.size())
                            snap->tangents->insert(snap->tangents->end(), piece->tangents.begin(), piece->tangents.end());
                        else
                            snap->tangents->insert(snap->tangents->end(), piece->positions.size(), osg::Vec4f(1.f, 0.f, 0.f, 1.f));
                    }
                    if (snap->colors)
                    {
                        if (piece->colors.size() == piece->positions.size())
                            snap->colors->insert(snap->colors->end(), piece->colors.begin(), piece->colors.end());
                        else
                            snap->colors->insert(snap->colors->end(), piece->positions.size(), osg::Vec4f(1.f, 1.f, 1.f, 1.f));
                    }
                    for (unsigned int u = 0; u < 4; ++u)
                    {
                        if (snap->uvs[u])
                        {
                            if (piece->uvs[u].size() == piece->positions.size())
                                snap->uvs[u]->insert(snap->uvs[u]->end(), piece->uvs[u].begin(), piece->uvs[u].end());
                            else
                                snap->uvs[u]->insert(snap->uvs[u]->end(), piece->positions.size(), osg::Vec2f(0.f, 0.f));
                        }
                    }

                    for (std::uint32_t idx : piece->indices)
                        snap->indices->push_back(baseVertex + idx);

                    const std::uint32_t idxCount = static_cast<std::uint32_t>(piece->indices.size());
                    if (!sub.slices.empty() && sub.slices.back().ownerId == piece->ownerId)
                    {
                        sub.slices.back().indexCount += idxCount;
                        sub.slices.back().bounds.expandBy(pieceBounds);
                    }
                    else
                    {
                        sub.slices.push_back({ piece->ownerId, localIdxOffset, idxCount, pieceBounds });
                    }
                    sub.bounds.expandBy(pieceBounds);
                    batchEntry.vertexSpans.push_back({ piece->ownerId, static_cast<std::uint32_t>(piece->positions.size()) });
                    batchEntry.owners.insert(piece->ownerId);
                    baseVertex += static_cast<std::uint32_t>(piece->positions.size());
                }

                sub.indexCount = static_cast<std::uint32_t>(snap->indices->size()) - sub.indexOffset;
                if (sub.indexCount > 0)
                {
                    snap->totalBounds.expandBy(sub.bounds);
                    snap->subBatches.push_back(std::move(sub));
                }
            }

            snap->totalIndices = snap->indices->size();
            if (snap->totalIndices > 0)
            {
                batchEntry.drawable = new StaticBatchDrawable(std::move(snap), partState.partitionStateSet.get());
                result.batches.push_back(std::move(batchEntry));
            }
        }

        for (auto& fg : fallbackGroups)
        {
            StaticBatchBuildResult::FallbackEntry entry;
            if (buildFallbackGeometry(fg.pieces, fg.sampleStateSet.get(), fallbackVbo.get(), fallbackEbo.get(), entry))
                result.fallbacks.push_back(std::move(entry));
        }

        return result;
    }

}
