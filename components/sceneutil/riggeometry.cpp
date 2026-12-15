#include "riggeometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <osg/MatrixTransform>
#include <osg/TriangleIndexFunctor>

#include <osgUtil/CullVisitor>

#include <components/debug/debuglog.hpp>
#include <components/misc/strings/algorithm.hpp>

#include "skeleton.hpp"
#include "util.hpp"

namespace SceneUtil
{
    osg::Matrix computeLocalToWorldUnmasked(const osg::NodePath& path, bool ignoreCameras)
    {
        osg::Matrix matrix;
        std::size_t start = 0;
        if (ignoreCameras)
        {
            for (std::size_t j = path.size(); j-- > 0;)
            {
                if (const osg::Camera* camera = path[j]->asCamera())
                {
                    if (camera->getReferenceFrame() != osg::Transform::RELATIVE_RF || camera->getNumParents() == 0)
                    {
                        start = j + 1;
                        break;
                    }
                }
            }
        }
        for (std::size_t i = start; i < path.size(); ++i)
            if (const osg::Transform* transform = path[i]->asTransform())
                transform->computeLocalToWorldMatrix(matrix, nullptr);
        return matrix;
    }

    RigGeometry::RigGeometry()
    {
        setNumChildrenRequiringUpdateTraversal(1);
        // update done in accept(NodeVisitor&)
    }

    RigGeometry::RigGeometry(const RigGeometry& copy, const osg::CopyOp& copyop)
        : Drawable(copy, copyop)
        , mSkinTransform(copy.mData ? copy.mData->mTransform : osg::Matrixf())
        , mData(copy.mData)
    {
        setSourceGeometry(copy.mSourceGeometry);
        setNumChildrenRequiringUpdateTraversal(1);
    }

    void RigGeometry::setSourceGeometry(osg::ref_ptr<osg::Geometry> sourceGeometry)
    {
        if (mSurfaceDecals && mSourceGeometry != sourceGeometry)
            mSurfaceDecals->clear();
        mSkinPoses.reset();
        mLastSkinnedPoseVersion = 0;
        mLastBoundsPoseVersion = 0;
        for (unsigned int i = 0; i < 2; ++i)
            mGeometry[i] = nullptr;

        mSourceGeometry = sourceGeometry;

        for (unsigned int i = 0; i < 2; ++i)
        {
            const osg::Geometry& from = *sourceGeometry;

            // DO NOT COPY AND PASTE THIS CODE. Cloning osg::Geometry without also cloning its contained Arrays is
            // generally unsafe. In this specific case the operation is safe under the following two assumptions:
            // - When Arrays are removed or replaced in the cloned geometry, the original Arrays in their place must
            // outlive the cloned geometry regardless. (ensured by mSourceGeometry)
            // - Arrays that we add or replace in the cloned geometry must be explicitely forbidden from reusing
            // BufferObjects of the original geometry. (ensured by vbo below)
            mGeometry[i] = new osg::Geometry(from, osg::CopyOp::SHALLOW_COPY);
            mGeometry[i]->getOrCreateUserDataContainer()->addUserObject(mSourceGeometry.get());

            osg::Geometry& to = *mGeometry[i];
            to.setSupportsDisplayList(false);
            to.setUseVertexBufferObjects(true);
            to.setCullingActive(false); // make sure to disable culling since that's handled by this class
            to.setComputeBoundingBoxCallback(new CopyBoundingBoxCallback());
            to.setComputeBoundingSphereCallback(new CopyBoundingSphereCallback());

            // vertices and normals are modified every frame, so we need to deep copy them.
            // assign a dedicated VBO to make sure that modifications don't interfere with source geometry's VBO.
            osg::ref_ptr<osg::VertexBufferObject> vbo(new osg::VertexBufferObject);
            vbo->setUsage(GL_DYNAMIC_DRAW_ARB);

            osg::ref_ptr<osg::Array> vertexArray
                = static_cast<osg::Array*>(from.getVertexArray()->clone(osg::CopyOp::DEEP_COPY_ALL));
            if (vertexArray)
            {
                vertexArray->setVertexBufferObject(vbo);
                to.setVertexArray(vertexArray);
            }

            if (const osg::Array* normals = from.getNormalArray())
            {
                osg::ref_ptr<osg::Array> normalArray
                    = static_cast<osg::Array*>(normals->clone(osg::CopyOp::DEEP_COPY_ALL));
                if (normalArray)
                {
                    normalArray->setVertexBufferObject(vbo);
                    to.setNormalArray(normalArray, osg::Array::BIND_PER_VERTEX);
                }
            }

            if (const osg::Vec4Array* tangents = dynamic_cast<const osg::Vec4Array*>(from.getTexCoordArray(7)))
            {
                mSourceTangents = tangents;
                osg::ref_ptr<osg::Array> tangentArray
                    = static_cast<osg::Array*>(tangents->clone(osg::CopyOp::DEEP_COPY_ALL));
                tangentArray->setVertexBufferObject(vbo);
                to.setTexCoordArray(7, tangentArray, osg::Array::BIND_PER_VERTEX);
            }
            else
                mSourceTangents = nullptr;
        }
    }

    osg::ref_ptr<osg::Geometry> RigGeometry::getSourceGeometry() const
    {
        return mSourceGeometry;
    }

    SurfaceDecals* RigGeometry::getOrCreateSurfaceDecals()
    {
        if (!mSurfaceDecals)
            mSurfaceDecals = new SurfaceDecals;
        return mSurfaceDecals.get();
    }

    osg::ref_ptr<osg::Geometry> RigGeometry::snapshotWorldGeometry(const osg::NodePath& path,
        const std::function<std::optional<osg::Matrixf>(std::string_view)>& boneWorld, bool positionsOnly,
        bool dynamicArraysOnly, const std::optional<osg::Vec3d>& referenceOrigin)
    {
        if (!mData || !mSourceGeometry || path.size() < 2) return {};
        auto skel = std::find_if(path.begin(), path.end(), [](osg::Node* n) {
            return dynamic_cast<Skeleton*>(n) != nullptr;
        });
        if (skel == path.end()) return {};
        osg::Matrixf skeletonInverse, drawableWorld;
        if (referenceOrigin)
        {
            auto skeletonWorld = computeLocalToWorldUnmasked(osg::NodePath(path.begin(), skel + 1));
            auto localDrawableWorld = computeLocalToWorldUnmasked(path);
            skeletonWorld.setTrans(skeletonWorld.getTrans() - *referenceOrigin);
            localDrawableWorld.setTrans(localDrawableWorld.getTrans() - *referenceOrigin);
            skeletonInverse = osg::Matrixf::inverse(skeletonWorld);
            drawableWorld = localDrawableWorld;
        }
        else
        {
            // Head and bisection snapshots evaluate the full skeleton path.
            skeletonInverse = osg::Matrixf::inverse(
                computeLocalToWorldUnmasked(osg::NodePath(path.begin(), skel + 1)));
            drawableWorld = computeLocalToWorldUnmasked(path);
        }
        const osg::Matrixf suffix = skinTransform(path, skel) * drawableWorld;
        std::vector<osg::Matrixf> matrices;
        for (const auto& info : mData->mBones)
        {
            auto world = boneWorld(info.mName);
            if (!world) return {};
            matrices.push_back(info.mInvBindMatrix * *world * skeletonInverse);
        }
        osg::ref_ptr<osg::Geometry> out;
        if (positionsOnly || dynamicArraysOnly)
        {
            const auto* source = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
            if (!source) return {};
            // Pure CPU arrays constructed via iterator range so OSG never attaches
            // transient snapshot arrays to mSourceGeometry's shared VertexBufferObject
            // while DrawThreadPerContext is compiling it.
            out = new osg::Geometry;
            out->setUseVertexBufferObjects(false);
            out->setVertexArray(new osg::Vec3Array(source->begin(), source->end()));
            if (dynamicArraysOnly && !positionsOnly)
            {
                // Actor-owned transient skinning output. Do not clone materials,
                // textures, topology, or cached model state on every frame.
                if (const auto* normals = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray()))
                    out->setNormalArray(new osg::Vec3Array(normals->begin(), normals->end()),
                        static_cast<osg::Array::Binding>(normals->getBinding()));
                if (const auto* tangents = dynamic_cast<const osg::Vec4Array*>(mSourceGeometry->getTexCoordArray(7)))
                    out->setTexCoordArray(7, new osg::Vec4Array(tangents->begin(), tangents->end()));
            }
        }
        else
            out = new osg::Geometry(*mSourceGeometry, osg::CopyOp::DEEP_COPY_ALL);
        auto* positions = dynamic_cast<osg::Vec3Array*>(out->getVertexArray());
        auto* normals = dynamic_cast<osg::Vec3Array*>(out->getNormalArray());
        if (!positions) return {};
        const auto* sourcePositions=static_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        const auto* sourceNormals=dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const auto* sourceTangents=dynamic_cast<const osg::Vec4Array*>(mSourceGeometry->getTexCoordArray(7));
        auto* tangents=dynamic_cast<osg::Vec4Array*>(out->getTexCoordArray(7));
        // Match cull's unchanged bind-space fallback for vertices with no influences.
        for(auto& p:*positions) p=p*drawableWorld;
        if(normals)for(auto& n:*normals)n=osg::Matrixf::transform3x3(n,drawableWorld);
        if(tangents)for(auto& t:*tangents)t=osg::Vec4f(osg::Matrixf::transform3x3(osg::Vec3f(t.x(),t.y(),t.z()),drawableWorld),t.w());
        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            osg::Matrixf matrix(0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,1);
            for (const auto& [index, weight] : influences)
                for (int i=0; i<16; ++i)
                    if (i%4 != 3) matrix.ptr()[i] += matrices[index].ptr()[i] * weight;
            matrix *= suffix;
            for (auto vertex : vertices)
            {
                (*positions)[vertex] = (*sourcePositions)[vertex] * matrix;
                if (normals && normals->size() == positions->size())
                    (*normals)[vertex] = osg::Matrixf::transform3x3((*sourceNormals)[vertex], matrix);
                if(tangents && tangents->size()==positions->size())
                {
                    const auto& t=(*sourceTangents)[vertex];
                    (*tangents)[vertex]=osg::Vec4f(osg::Matrixf::transform3x3(osg::Vec3f(t.x(),t.y(),t.z()),matrix),t.w());
                }
            }
        }
        return out;
    }

    void RigGeometry::setBonePoseOverrides(BonePoseOverrides overrides)
    {
        mBonePoseOverrides=std::move(overrides);
        mSkeleton=nullptr;mNodes.clear();mBoundsFirstFrame=true;mLastFrameNumber=~0u;
        mLastSkinnedPoseVersion=0;mLastBoundsPoseVersion=0;
    }

    void RigGeometry::clearBonePoseOverrides()
    {
        if(mBonePoseOverrides.empty())return;
        mBonePoseOverrides.clear();
        mSkeleton=nullptr;mNodes.clear();mBoundsFirstFrame=true;mLastFrameNumber=~0u;
        mLastSkinnedPoseVersion=0;mLastBoundsPoseVersion=0;
    }

    std::vector<std::string> RigGeometry::getInfluencingBoneNames() const
    {
        std::vector<std::string> result;
        if(mData)for(const auto& bone:mData->mBones)result.push_back(bone.mName);
        return result;
    }

    std::string_view RigGeometry::getHitBone(unsigned primitive, const osg::Vec3d& point) const
    {
        const auto* geometry = getGeometry(mLastFrameNumber);
        if (!geometry || !mData)
            return {};
        const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray());
        if (!vertices)
            return {};

        // RigGeometry is a Drawable, so OSG does not reliably supply an
        // indexList and ratioList. Use the same triangle order as accept().
        struct Triangle
        {
            unsigned wanted = 0, current = 0;
            std::array<unsigned, 3> indices{};
            void operator()(unsigned a, unsigned b, unsigned c)
            {
                if (current++ == wanted)
                    indices = { a, b, c };
            }
        };
        osg::TriangleIndexFunctor<Triangle> hit;
        hit.wanted = primitive;
        geometry->accept(hit);
        if (primitive >= hit.current || *std::max_element(hit.indices.begin(), hit.indices.end()) >= vertices->size())
            return {};
        const osg::Vec3d a = (*vertices)[hit.indices[0]];
        const osg::Vec3d u = osg::Vec3d((*vertices)[hit.indices[1]]) - a;
        const osg::Vec3d v = osg::Vec3d((*vertices)[hit.indices[2]]) - a;
        const auto normal = u ^ v;
        const double area = normal.length2();
        if (area < 1e-16)
            return {};
        const double bWeight = (((point - a) ^ v) * normal) / area;
        const double cWeight = ((u ^ (point - a)) * normal) / area;
        const std::array<double, 3> barycentric{ 1. - bWeight - cWeight, bWeight, cWeight };
        // Aggregate across all three corners. Picking the nearest vertex
        // alone can send the same hit to either side of a blended joint.
        std::vector<double> weights(mData->mBones.size());
        for (const auto& [influences, indices] : mData->mInfluences)
        {
            double weight = 0;
            for (std::size_t corner = 0; corner < 3; ++corner)
                if (std::binary_search(indices.begin(), indices.end(), hit.indices[corner]))
                    weight += std::clamp(barycentric[corner], 0., 1.);
            if (weight > 0)
                for (const auto& [bone, influence] : influences)
                    if (bone < weights.size())
                        weights[bone] += weight * influence;
        }
        const auto best = std::max_element(weights.begin(), weights.end());
        if (best == weights.end() || *best <= 0)
            return {};
        return mData->mBones[best - weights.begin()].mName;
    }

    std::vector<unsigned short> RigGeometry::getVerticesInfluencedBy(std::string_view name) const
    {
        std::vector<unsigned short> result;
        if(!mData)return result;
        for(const auto& [influences,vertices]:mData->mInfluences)
            for(const auto& [index,weight]:influences)
                if(weight>0.f && Misc::StringUtils::ciEqual(mData->mBones[index].mName,name))
                {result.insert(result.end(),vertices.begin(),vertices.end());break;}
        return result;
    }

    void RigGeometry::accumulateBoneWeights(std::string_view name, std::vector<float>& weights) const
    {
        if (!mData)
            return;
        for (const auto& [influences, vertices] : mData->mInfluences)
            for (const auto& [index, weight] : influences)
                if (weight > 0.f && Misc::StringUtils::ciEqual(mData->mBones[index].mName, name))
                {
                    for (unsigned short vertex : vertices)
                        if (vertex < weights.size())
                            weights[vertex] += weight;
                    break;
                }
    }

    std::optional<float> RigGeometry::getBoneLocalMaxX(std::string_view name) const
    {
        if (!mData || !mSourceGeometry)
            return {};
        const auto* vertices = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!vertices)
            return {};
        std::optional<float> result;
        for (const auto& [influences, indices] : mData->mInfluences)
            for (const auto& [bone, weight] : influences)
            {
                const auto& info = mData->mBones[bone];
                if (weight <= .5f || !Misc::StringUtils::ciEqual(info.mName, name))
                    continue;
                for (const auto index : indices)
                    if (index < vertices->size())
                    {
                        const float x = ((*vertices)[index] * info.mInvBindMatrix).x();
                        if (std::isfinite(x) && (!result || x > *result))
                            result = x;
                    }
            }
        return result;
    }

    std::vector<RigGeometry::BoneVertex> RigGeometry::collectDominantBoneVertices(const osg::NodePath& path,
        const std::function<std::optional<osg::Matrixf>(std::string_view)>& boneWorld,
        std::vector<BoneVertex>* contributions) const
    {
        std::vector<BoneVertex> result;
        if (!mData || !mSourceGeometry || path.size() < 2)
            return result;
        const auto* sourcePositions = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!sourcePositions || sourcePositions->empty())
            return result;
        auto skel = std::find_if(path.begin(), path.end(), [](osg::Node* n) {
            return dynamic_cast<Skeleton*>(n) != nullptr;
        });
        if (skel == path.end())
            return result;
        const osg::Matrixf skeletonInverse
            = osg::Matrixf::inverse(computeLocalToWorldUnmasked(osg::NodePath(path.begin(), skel + 1)));
        const osg::Matrixf drawableWorld = computeLocalToWorldUnmasked(path);
        const osg::Matrixf suffix = skinTransform(path, skel) * drawableWorld;
        std::vector<std::optional<osg::Matrixf>> matrices;
        matrices.reserve(mData->mBones.size());
        for (const auto& info : mData->mBones)
        {
            if (auto world = boneWorld(info.mName))
                matrices.emplace_back(info.mInvBindMatrix * *world * skeletonInverse);
            else
                matrices.emplace_back(std::nullopt);
        }
        result.reserve(sourcePositions->size());
        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            std::size_t bestBone = mData->mBones.size();
            float bestWeight = 0.f;
            float totalWeight = 0.f;
            osg::Matrixf matrix(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
            for (const auto& [index, weight] : influences)
            {
                if (index >= matrices.size() || !matrices[index] || weight <= 0.f)
                    continue;
                totalWeight += weight;
                if (weight > bestWeight)
                {
                    bestWeight = weight;
                    bestBone = index;
                }
                for (int i = 0; i < 16; ++i)
                    if (i % 4 != 3)
                        matrix.ptr()[i] += matrices[index]->ptr()[i] * weight;
            }
            if (bestBone >= mData->mBones.size() || totalWeight <= 1e-4f)
                continue;
            if (std::abs(totalWeight - 1.f) > 1e-3f)
            {
                const float invTotal = 1.f / totalWeight;
                for (int i = 0; i < 16; ++i)
                    if (i % 4 != 3)
                        matrix.ptr()[i] *= invTotal;
            }
            matrix *= suffix;
            if (contributions && totalWeight > bestWeight)
            {
                for (const auto& [index, weight] : influences)
                {
                    if (index >= matrices.size() || !matrices[index] || weight <= 0.f)
                        continue;
                    const osg::Matrixf pose = *matrices[index] * suffix;
                    for (unsigned short vertex : vertices)
                    {
                        if (vertex >= sourcePositions->size())
                            continue;
                        const osg::Vec3f point = (*sourcePositions)[vertex] * pose;
                        if (std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z()))
                            contributions->push_back({ mData->mBones[index].mName, point, weight / totalWeight, vertex });
                    }
                }
            }
            const std::string& ownerName = mData->mBones[bestBone].mName;
            for (unsigned short vertex : vertices)
            {
                if (vertex >= sourcePositions->size())
                    continue;
                const osg::Vec3f pos = (*sourcePositions)[vertex] * matrix;
                if (std::isfinite(pos.x()) && std::isfinite(pos.y()) && std::isfinite(pos.z()))
                    result.push_back({ ownerName, pos, bestWeight / totalWeight, vertex });
            }
        }
        return result;
    }

    void RigGeometry::slimAroundBones(const std::map<std::string, float, std::less<>>& factors)
    {
        if (!mData || !mSourceGeometry)
            return;
        const auto* source = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!source)
            return;
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array(*source, osg::CopyOp::DEEP_COPY_ALL);
        bool changed = false;
        for (const auto& [influences, list] : mData->mInfluences)
        {
            for (const unsigned short index : list)
            {
                if (index >= source->size())
                    continue;
                const osg::Vec3f original = (*source)[index];
                osg::Vec3f offset;
                // Weighted per bone, so a vertex shared with the torso moves only by the arm's share.
                for (const auto& [bone, weight] : influences)
                {
                    const auto& info = mData->mBones[bone];
                    const auto factor = std::find_if(factors.begin(), factors.end(),
                        [&](const auto& item) { return Misc::StringUtils::ciEqual(item.first, info.mName); });
                    if (factor == factors.end() || weight <= 0.f)
                        continue;
                    osg::Vec3f local = original * info.mInvBindMatrix;
                    local.y() *= factor->second;
                    local.z() *= factor->second;
                    offset += (local * osg::Matrixf::inverse(info.mInvBindMatrix) - original) * weight;
                }
                if (offset.length2() > 0.f)
                {
                    (*vertices)[index] = original + offset;
                    changed = true;
                }
            }
        }
        if (!changed)
            return;
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry(*mSourceGeometry, osg::CopyOp::SHALLOW_COPY);
        geometry->setVertexArray(vertices);
        setSourceGeometry(geometry);
    }

    void RigGeometry::removeTrianglesOfBones(const std::vector<std::string>& bones)
    {
        if (!mData || !mSourceGeometry)
            return;
        const auto* source = mSourceGeometry->getVertexArray();
        if (!source)
            return;
        // A vertex belongs to these bones when they hold most of its weight.
        std::vector<char> owned(source->getNumElements(), 0);
        for (const auto& [influences, list] : mData->mInfluences)
        {
            float share = 0.f;
            for (const auto& [bone, weight] : influences)
                for (const std::string& name : bones)
                    if (Misc::StringUtils::ciEqual(mData->mBones[bone].mName, name))
                        share += weight;
            if (share > .5f)
                for (const unsigned short index : list)
                    if (index < owned.size())
                        owned[index] = 1;
        }
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry(*mSourceGeometry, osg::CopyOp::SHALLOW_COPY);
        geometry->removePrimitiveSet(0, geometry->getNumPrimitiveSets());
        bool changed = false;
        for (unsigned int set = 0; set < mSourceGeometry->getNumPrimitiveSets(); ++set)
        {
            auto* primitives = mSourceGeometry->getPrimitiveSet(set);
            auto* elements = primitives->getDrawElements();
            if (!elements || primitives->getMode() != GL_TRIANGLES)
            {
                geometry->addPrimitiveSet(primitives);
                continue;
            }
            osg::ref_ptr<osg::DrawElementsUInt> kept = new osg::DrawElementsUInt(GL_TRIANGLES);
            for (unsigned int i = 0; i + 2 < elements->getNumIndices(); i += 3)
            {
                const unsigned int a = elements->index(i), b = elements->index(i + 1), d = elements->index(i + 2);
                if (a < owned.size() && b < owned.size() && d < owned.size() && owned[a] && owned[b] && owned[d])
                {
                    changed = true;
                    continue;
                }
                kept->push_back(a);
                kept->push_back(b);
                kept->push_back(d);
            }
            if (kept->size())
                geometry->addPrimitiveSet(kept);
        }
        if (changed)
            setSourceGeometry(geometry);
    }

    void RigGeometry::retainTrianglesOfBones(const std::vector<std::string>& bones)
    {
        if (!mData || !mSourceGeometry || !mSourceGeometry->getVertexArray())
            return;
        std::vector<bool> retainedBones(mData->mBones.size(), false);
        for (std::size_t index = 0; index < retainedBones.size(); ++index)
            retainedBones[index] = std::any_of(bones.begin(), bones.end(), [&](const std::string& name) {
                return Misc::StringUtils::ciEqual(mData->mBones[index].mName, name);
            });
        std::vector<bool> retainedVertices(mSourceGeometry->getVertexArray()->getNumElements(), false);
        auto data = std::make_shared<InfluenceData>(*mData);
        data->mInfluences.clear();
        bool changed = false;
        for (const auto& [weights, vertices] : mData->mInfluences)
        {
            float retainedWeight = 0.f, totalWeight = 0.f;
            for (const auto& [bone, weight] : weights)
            {
                totalWeight += weight;
                if (retainedBones[bone])
                    retainedWeight += weight;
            }
            if (!(retainedWeight > totalWeight * .5f) || !(retainedWeight > 0.f))
            {
                changed = true;
                continue;
            }
            BoneWeights fitted;
            for (const auto& [bone, weight] : weights)
                if (retainedBones[bone] && weight > 0.f)
                    fitted.emplace_back(bone, weight / retainedWeight);
            changed = changed || fitted != weights;
            data->mInfluences.emplace_back(std::move(fitted), vertices);
            for (const auto vertex : vertices)
                if (vertex < retainedVertices.size())
                    retainedVertices[vertex] = true;
        }
        // Empty influence lists are omitted by setInfluences. Even unchanged arm
        // weights do not mean that every indexed vertex belongs to an arm.
        for (unsigned int set = 0; !changed && set < mSourceGeometry->getNumPrimitiveSets(); ++set)
        {
            const auto* primitives = mSourceGeometry->getPrimitiveSet(set);
            for (unsigned int i = 0; i < primitives->getNumIndices(); ++i)
            {
                const auto vertex = primitives->index(i);
                if (vertex >= retainedVertices.size() || !retainedVertices[vertex])
                {
                    changed = true;
                    break;
                }
            }
        }
        if (!changed)
            return;

        struct ArmTriangles
        {
            const std::vector<bool>* vertices = nullptr;
            osg::DrawElementsUInt* indices = nullptr;
            void operator()(unsigned int a, unsigned int b, unsigned int c)
            {
                if (a < vertices->size() && b < vertices->size() && c < vertices->size()
                    && (*vertices)[a] && (*vertices)[b] && (*vertices)[c])
                {
                    indices->push_back(a);
                    indices->push_back(b);
                    indices->push_back(c);
                }
            }
        };
        osg::ref_ptr<osg::DrawElementsUInt> indices = new osg::DrawElementsUInt(GL_TRIANGLES);
        osg::TriangleIndexFunctor<ArmTriangles> triangles;
        triangles.vertices = &retainedVertices;
        triangles.indices = indices;
        mSourceGeometry->accept(triangles);
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry(*mSourceGeometry, osg::CopyOp::SHALLOW_COPY);
        geometry->removePrimitiveSet(0, geometry->getNumPrimitiveSets());
        if (!indices->empty())
            geometry->addPrimitiveSet(indices);
        mData = std::move(data); // Detach shared skin weights for this arm instance only.
        setSourceGeometry(geometry);
    }

    osg::Matrixf RigGeometry::getBoneMatrix(std::size_t index) const
    {
        auto found=mBonePoseOverrides.find(mData->mBones[index].mName);
        if(found!=mBonePoseOverrides.end() && found->second.anchorNode)
            return found->second.relative * found->second.anchorNode->mMatrixInSkeletonSpace;
        return mNodes[index]->mMatrixInSkeletonSpace;
    }

    bool RigGeometry::initFromParentSkeleton(osg::NodeVisitor* nv)
    {
        const osg::NodePath& path = nv->getNodePath();
        for (osg::NodePath::const_reverse_iterator it = path.rbegin() + 1; it != path.rend(); ++it)
        {
            osg::Node* node = *it;
            if (node->asTransform())
                continue;
            if (Skeleton* skel = dynamic_cast<Skeleton*>(node))
            {
                mSkeleton = skel;
                break;
            }
        }

        if (!mSkeleton)
        {
            Log(Debug::Error) << "Error: A RigGeometry did not find its parent skeleton";
            return false;
        }

        if (!mData)
        {
            Log(Debug::Error) << "Error: No influence data set on RigGeometry";
            return false;
        }

        mNodes.clear();
        for (const BoneInfo& info : mData->mBones)
        {
            mNodes.push_back(mSkeleton->getBone(info.mName));
            if (!mNodes.back())
                Log(Debug::Error) << "Error: RigGeometry did not find bone " << info.mName;
        }

        for(auto& [name,pose]:mBonePoseOverrides)
            pose.anchorNode=mSkeleton->getBone(pose.anchor);
        return true;
    }

    bool RigGeometry::SkinPose::matches(const SkinPose& previous) const
    {
        // Exact comparison keeps slow animation and morphing responsive, while
        // sleeping physical poses and paused animations need no vertex uploads.
        return sourceVersions == previous.sourceVersions && transform == previous.transform && bones == previous.bones;
    }

    void RigGeometry::cull(osg::NodeVisitor* nv)
    {
        if (!mSkeleton)
        {
            Log(Debug::Error)
                << "Error: RigGeometry rendering with no skeleton, should have been initialized by UpdateVisitor";
            // try to recover anyway, though rendering is likely to be incorrect.
            if (!initFromParentSkeleton(nv))
                return;
        }

        const auto draw = [&](osg::Geometry& geom) {
            nv->pushOntoNodePath(&geom);
            nv->apply(geom);
            nv->popFromNodePath();
            if (mSurfaceDecals)
                mSurfaceDecals->cull(geom, *static_cast<osgUtil::CullVisitor*>(nv));
        };
        unsigned int traversalNumber = nv->getTraversalNumber();
        const unsigned int poseVersion = mSkeleton->getPoseVersion();
        if (mLastFrameNumber == traversalNumber
            || (mLastFrameNumber != 0 && !mSkeleton->getActive() && mLastSkinnedPoseVersion == poseVersion))
        {
            draw(*getGeometry(mLastFrameNumber));
            return;
        }
        mLastFrameNumber = traversalNumber;
        mLastSkinnedPoseVersion = poseVersion;
        osg::Geometry& geom = *getGeometry(mLastFrameNumber);

        mSkeleton->updateBoneMatrices(traversalNumber);

        // skinning
        const osg::Vec3Array* positionSrc = static_cast<osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        const osg::Vec3Array* normalSrc = static_cast<osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const osg::Vec4Array* tangentSrc = mSourceTangents;

        osg::Vec3Array* positionDst = static_cast<osg::Vec3Array*>(geom.getVertexArray());
        osg::Vec3Array* normalDst = static_cast<osg::Vec3Array*>(geom.getNormalArray());
        osg::Vec4Array* tangentDst = static_cast<osg::Vec4Array*>(geom.getTexCoordArray(7));

        SkinPose pose{ std::vector<osg::Matrixf>(mNodes.size()), mSkinTransform,
            { positionSrc->getModifiedCount(), normalSrc ? normalSrc->getModifiedCount() : 0u,
                tangentSrc ? tangentSrc->getModifiedCount() : 0u } };
        std::vector<Bone*>::const_iterator bone = mNodes.begin();
        std::vector<BoneInfo>::const_iterator boneInfo = mData->mBones.begin();
        for (osg::Matrixf& boneMat : pose.bones)
        {
            if (*bone != nullptr)
                boneMat = boneInfo->mInvBindMatrix * getBoneMatrix(std::distance(mNodes.cbegin(),bone));
            ++bone;
            ++boneInfo;
        }

        // Both render buffers keep their last skin pose. A resting corpse can
        // stay active so it can be moved again, with no need to skin or upload
        // its unchanged mesh and blood patches on every traversal.
        if (!mSkinPoses)
            mSkinPoses = std::make_unique<std::array<std::optional<SkinPose>, 2>>();
        const auto& previous = (*mSkinPoses)[traversalNumber % 2];
        if (previous && pose.matches(*previous))
        {
            draw(geom);
            return;
        }

        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);

            for (const auto& [index, weight] : influences)
            {
                if (mNodes[index] == nullptr)
                    continue;
                const float* boneMatPtr = pose.bones[index].ptr();
                float* resultMatPtr = resultMat.ptr();
                for (int i = 0; i < 16; ++i, ++resultMatPtr, ++boneMatPtr)
                    if (i % 4 != 3)
                        *resultMatPtr += *boneMatPtr * weight;
            }

            resultMat *= pose.transform;

            for (unsigned short vertex : vertices)
            {
                (*positionDst)[vertex] = resultMat.preMult((*positionSrc)[vertex]);
                if (normalDst)
                    (*normalDst)[vertex] = osg::Matrixf::transform3x3((*normalSrc)[vertex], resultMat);

                if (tangentDst)
                {
                    const osg::Vec4f& srcTangent = (*tangentSrc)[vertex];
                    osg::Vec3f transformedTangent = osg::Matrixf::transform3x3(
                        osg::Vec3f(srcTangent.x(), srcTangent.y(), srcTangent.z()), resultMat);
                    (*tangentDst)[vertex] = osg::Vec4f(transformedTangent, srcTangent.w());
                }
            }
        }

        positionDst->dirty();
        if (normalDst)
            normalDst->dirty();
        if (tangentDst)
            tangentDst->dirty();

        geom.osg::Drawable::dirtyGLObjects();

        (*mSkinPoses)[traversalNumber % 2] = std::move(pose);
        draw(geom);
    }

    std::optional<RigGeometry::EvaluatedSkin> RigGeometry::evaluateCurrentSkin(osg::NodeVisitor* nv)
    {
        if (!mData || !mSourceGeometry || !nv)
            return std::nullopt;
        if (!mSkeleton && !initFromParentSkeleton(nv))
            return std::nullopt;
        mSkeleton->updateBoneMatricesIfDirty();

        const auto& path = nv->getNodePath();
        const osg::Matrixf xform = skinTransform(path, std::find(path.begin(), path.end(), mSkeleton));

        const auto* positionSrc = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!positionSrc || positionSrc->empty())
            return std::nullopt;
        const auto* normalSrc = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const osg::Vec4Array* tangentSrc = mSourceTangents;

        // Pure CPU arrays constructed via iterator range — never attached to any
        // osg::Geometry or shared VertexBufferObject, so OSG's draw thread can never
        // race with GLBufferObject::compileBuffer() on mSourceGeometry's VBO.
        EvaluatedSkin out;
        out.positions = new osg::Vec3Array(positionSrc->begin(), positionSrc->end());
        if (normalSrc && normalSrc->size() == positionSrc->size())
        {
            out.normals = new osg::Vec3Array(normalSrc->begin(), normalSrc->end());
            out.normalBinding = static_cast<osg::Array::Binding>(normalSrc->getBinding());
        }
        if (tangentSrc && tangentSrc->size() == positionSrc->size())
            out.tangents = new osg::Vec4Array(tangentSrc->begin(), tangentSrc->end());

        std::vector<osg::Matrixf> boneMats(mNodes.size());
        for (std::size_t i = 0; i < mNodes.size(); ++i)
            if (mNodes[i] != nullptr)
                boneMats[i] = mData->mBones[i].mInvBindMatrix * getBoneMatrix(i);

        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
            for (const auto& [index, weight] : influences)
            {
                if (index >= mNodes.size() || mNodes[index] == nullptr)
                    continue;
                const float* boneMatPtr = boneMats[index].ptr();
                float* resultMatPtr = resultMat.ptr();
                for (int i = 0; i < 16; ++i, ++resultMatPtr, ++boneMatPtr)
                    if (i % 4 != 3)
                        *resultMatPtr += *boneMatPtr * weight;
            }
            resultMat *= xform;

            for (unsigned short vertex : vertices)
            {
                if (vertex >= out.positions->size())
                    continue;
                (*out.positions)[vertex] = resultMat.preMult((*positionSrc)[vertex]);
                if (out.normals)
                    (*out.normals)[vertex] = osg::Matrixf::transform3x3((*normalSrc)[vertex], resultMat);
                if (out.tangents)
                {
                    const osg::Vec4f& srcTangent = (*tangentSrc)[vertex];
                    osg::Vec3f transformedTangent = osg::Matrixf::transform3x3(
                        osg::Vec3f(srcTangent.x(), srcTangent.y(), srcTangent.z()), resultMat);
                    (*out.tangents)[vertex] = osg::Vec4f(transformedTangent, srcTangent.w());
                }
            }
        }
        return out;
    }

    void RigGeometry::updateBounds(osg::NodeVisitor* nv)
    {
        if (!mSkeleton)
        {
            if (!initFromParentSkeleton(nv))
                return;
        }

        const unsigned int poseVersion = mSkeleton->getPoseVersion();
        if (!mSkeleton->getActive() && !mBoundsFirstFrame && mLastBoundsPoseVersion == poseVersion)
            return;
        mBoundsFirstFrame = false;
        mLastBoundsPoseVersion = poseVersion;

        mSkeleton->updateBoneMatrices(nv->getTraversalNumber());

        const auto& path = nv->getNodePath();
        mSkinTransform = skinTransform(path, std::find(path.begin(), path.end(), mSkeleton));

        osg::BoundingBox box;
        size_t index = 0;
        for (const BoneInfo& info : mData->mBones)
        {
            const Bone* bone = mNodes[index++];
            if (bone == nullptr)
                continue;

            osg::BoundingSpheref bs = info.mBoundSphere;
            transformBoundingSphere(getBoneMatrix(index-1) * mSkinTransform, bs);
            box.expandBy(bs);
        }

        if (box != _boundingBox)
        {
            _boundingBox = box;
            _boundingSphere = osg::BoundingSphere(_boundingBox);
            _boundingSphereComputed = true;
            for (unsigned int i = 0; i < getNumParents(); ++i)
                getParent(i)->dirtyBound();

            for (unsigned int i = 0; i < 2; ++i)
            {
                osg::Geometry& geom = *mGeometry[i];
                static_cast<CopyBoundingBoxCallback*>(geom.getComputeBoundingBoxCallback())->boundingBox = _boundingBox;
                static_cast<CopyBoundingSphereCallback*>(geom.getComputeBoundingSphereCallback())->boundingSphere
                    = _boundingSphere;
                geom.dirtyBound();
            }
        }
    }

    osg::Matrixf RigGeometry::skinTransform(
        const osg::NodePath& path, osg::NodePath::const_iterator skeleton) const
    {
        if (skeleton == path.end() || skeleton + 1 == path.end())
            return mData->mTransform;
        const auto begin = skeleton + 1;
        auto root = path.end();
        if (!mData->mRootBone.empty())
            root = std::find_if(begin, path.end(), [&](const osg::Node* node) {
                return Misc::StringUtils::ciEqual(node->getName(), mData->mRootBone);
            });

        // Usually the shape is a direct child of the skin root. Its own
        // transform is paired with NiSkinData's bind transform. When the
        // root is absent, stop before the shape's optional transform.
        auto end = path.end() - 1;
        if (end != begin && (*(end - 1))->getName() == getName())
            --end;
        bool nested = false;
        if (root != path.end())
        {
            // Some skins hang from one of the very bones that deforms
            // them (e.g. the skeleton's tail). Its animated transform is
            // already in the weighted vertices. Cancel the entire path to
            // drawable space, including that bone, exactly once.
            for (auto it = root + 1; it < end; ++it)
            {
                if ((*it)->asTransform() && std::any_of(mData->mBones.begin(), mData->mBones.end(),
                        [node = *it](const BoneInfo& bone) {
                            return Misc::StringUtils::ciEqual(node->getName(), bone.mName);
                        }))
                {
                    nested = true;
                    break;
                }
            }
            end = nested ? path.end() : root + 1;
        }
        osg::Matrix inverse;
        for (auto it = begin; it != end; ++it)
            if (const auto* transform = (*it)->asTransform())
            {
                const auto* matrix = transform->asMatrixTransform();
                if (!matrix || !matrix->getMatrix().isIdentity())
                    transform->computeWorldToLocalMatrix(inverse, nullptr);
            }
        return nested ? osg::Matrixf(inverse) : osg::Matrixf(inverse) * mData->mTransform;
    }

    void RigGeometry::setBoneInfo(std::vector<BoneInfo>&& bones)
    {
        mSkinPoses.reset();
        mLastSkinnedPoseVersion = 0;
        mLastBoundsPoseVersion = 0;
        if (!mData)
            mData = std::make_shared<InfluenceData>();

        mData->mBones = std::move(bones);
    }

    void RigGeometry::setInfluences(const std::vector<BoneWeights>& influences)
    {
        mSkinPoses.reset();
        mLastSkinnedPoseVersion = 0;
        mLastBoundsPoseVersion = 0;
        if (!mData)
            mData = std::make_shared<InfluenceData>();

        std::map<BoneWeights, VertexList> influencesToVertices;
        for (size_t i = 0; i < influences.size(); i++)
            influencesToVertices[influences[i]].emplace_back(static_cast<VertexList::value_type>(i));
        influencesToVertices.erase(BoneWeights());

        mData->mInfluences.reserve(influencesToVertices.size());
        mData->mInfluences.assign(influencesToVertices.begin(), influencesToVertices.end());
    }

    void RigGeometry::setTransform(osg::Matrixf&& transform)
    {
        if (!mData)
            mData = std::make_shared<InfluenceData>();
        mData->mTransform = transform;
        mSkinTransform = transform;
    }

    void RigGeometry::setRootBone(std::string_view name)
    {
        if (!mData)
            mData = std::make_shared<InfluenceData>();
        mData->mRootBone = name;
    }

    void RigGeometry::accept(osg::NodeVisitor& nv)
    {
        if (!nv.validNodeMask(*this))
            return;

        nv.pushOntoNodePath(this);

        if (nv.getVisitorType() == osg::NodeVisitor::CULL_VISITOR)
        {
            // The cull visitor won't be applied to the node itself,
            // but we want to use its state to render the child geometry.
            osg::StateSet* stateset = getStateSet();
            osgUtil::CullVisitor* cv = static_cast<osgUtil::CullVisitor*>(&nv);
            if (stateset)
                cv->pushStateSet(stateset);

            cull(&nv);
            if (stateset)
                cv->popStateSet();
        }
        else if (nv.getVisitorType() == osg::NodeVisitor::UPDATE_VISITOR)
            updateBounds(&nv);
        else
            nv.apply(*this);

        nv.popFromNodePath();
    }

    void RigGeometry::accept(osg::PrimitiveFunctor& func) const
    {
        getGeometry(mLastFrameNumber)->accept(func);
    }

    osg::Geometry* RigGeometry::getGeometry(unsigned int frame) const
    {
        return mGeometry[frame % 2].get();
    }

}
