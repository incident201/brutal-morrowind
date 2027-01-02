#include "riggeometry.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <unordered_map>
#include <unordered_set>

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

#include <osg/BufferObject>
#include <osg/LightSource>
#include <osg/MatrixTransform>
#include <osg/Texture>
#include <osg/TriangleIndexFunctor>

#include <osgUtil/CullVisitor>

#include <components/debug/debuglog.hpp>
#include <components/misc/strings/algorithm.hpp>

#include "batchstream.hpp"
#include "lightmanager.hpp"
#include "positionattitudetransform.hpp"
#include "renderprofiler.hpp"
#include "skeleton.hpp"
#include "util.hpp"

namespace SceneUtil
{
    namespace
    {
        inline bool isAffineMatrix(const osg::Matrixf& m) noexcept
        {
            const float* p = m.ptr();
            return std::abs(p[3]) < 1e-6f && std::abs(p[7]) < 1e-6f && std::abs(p[11]) < 1e-6f
                && std::abs(p[15] - 1.f) < 1e-6f;
        }

        inline void blendMatrix4x3(osg::Matrixf& dst, const osg::Matrixf& src, float weight) noexcept
        {
            float* d = dst.ptr();
            const float* s = src.ptr();
#if defined(__SSE2__)
            const __m128 w = _mm_set1_ps(weight);
            _mm_storeu_ps(d + 0, _mm_add_ps(_mm_loadu_ps(d + 0), _mm_mul_ps(_mm_loadu_ps(s + 0), w)));
            _mm_storeu_ps(d + 4, _mm_add_ps(_mm_loadu_ps(d + 4), _mm_mul_ps(_mm_loadu_ps(s + 4), w)));
            _mm_storeu_ps(d + 8, _mm_add_ps(_mm_loadu_ps(d + 8), _mm_mul_ps(_mm_loadu_ps(s + 8), w)));
            _mm_storeu_ps(d + 12, _mm_add_ps(_mm_loadu_ps(d + 12), _mm_mul_ps(_mm_loadu_ps(s + 12), w)));
#else
            for (int r = 0; r < 16; r += 4)
            {
                d[r + 0] += s[r + 0] * weight;
                d[r + 1] += s[r + 1] * weight;
                d[r + 2] += s[r + 2] * weight;
            }
#endif
        }

        inline void initScaledMatrix4x3(osg::Matrixf& dst, const osg::Matrixf& src, float weight) noexcept
        {
            float* d = dst.ptr();
            const float* s = src.ptr();
#if defined(__SSE2__)
            const __m128 w = _mm_set1_ps(weight);
            _mm_storeu_ps(d + 0, _mm_mul_ps(_mm_loadu_ps(s + 0), w));
            _mm_storeu_ps(d + 4, _mm_mul_ps(_mm_loadu_ps(s + 4), w));
            _mm_storeu_ps(d + 8, _mm_mul_ps(_mm_loadu_ps(s + 8), w));
            _mm_storeu_ps(d + 12, _mm_mul_ps(_mm_loadu_ps(s + 12), w));
#else
            for (int r = 0; r < 16; r += 4)
            {
                d[r + 0] = s[r + 0] * weight;
                d[r + 1] = s[r + 1] * weight;
                d[r + 2] = s[r + 2] * weight;
            }
#endif
            d[3] = 0.f;
            d[7] = 0.f;
            d[11] = 0.f;
            d[15] = 1.f;
        }

        inline osg::Matrixf cofactor3x3Matrix(const osg::Matrixf& m) noexcept
        {
            const float m00 = m(0, 0), m01 = m(0, 1), m02 = m(0, 2);
            const float m10 = m(1, 0), m11 = m(1, 1), m12 = m(1, 2);
            const float m20 = m(2, 0), m21 = m(2, 1), m22 = m(2, 2);
            return osg::Matrixf(
                m11 * m22 - m12 * m21, m12 * m20 - m10 * m22, m10 * m21 - m11 * m20, 0.f,
                m21 * m02 - m22 * m01, m22 * m00 - m20 * m02, m20 * m01 - m21 * m00, 0.f,
                m01 * m12 - m02 * m11, m02 * m10 - m00 * m12, m00 * m11 - m01 * m10, 0.f,
                0.f, 0.f, 0.f, 1.f);
        }

        inline void skinVerticesAffineWithNormalMat(const osg::Matrixf& m, const osg::Matrixf& normM,
            const std::uint16_t* verts, std::size_t count, const osg::Vec3f* posSrc, osg::Vec3f* posDst,
            const osg::Vec3f* normSrc, osg::Vec3f* normDst, const osg::Vec4f* tangSrc, osg::Vec4f* tangDst) noexcept
        {
#if defined(__SSE2__)
            const float* mp = m.ptr();
            const __m128 r0 = _mm_loadu_ps(mp + 0);
            const __m128 r1 = _mm_loadu_ps(mp + 4);
            const __m128 r2 = _mm_loadu_ps(mp + 8);
            const __m128 r3 = _mm_loadu_ps(mp + 12);
            const float* nmp = normM.ptr();
            const __m128 nr0 = _mm_loadu_ps(nmp + 0);
            const __m128 nr1 = _mm_loadu_ps(nmp + 4);
            const __m128 nr2 = _mm_loadu_ps(nmp + 8);
            alignas(16) float tmp[4];

            if (normDst && tangDst)
            {
                for (std::size_t i = 0; i < count; ++i)
                {
                    const std::uint16_t v = verts[i];
                    const osg::Vec3f& p = posSrc[v];
                    const __m128 rp = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.x()), r0), _mm_mul_ps(_mm_set1_ps(p.y()), r1)),
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.z()), r2), r3));
                    _mm_store_ps(tmp, rp);
                    posDst[v].set(tmp[0], tmp[1], tmp[2]);

                    const osg::Vec3f& n = normSrc[v];
                    const __m128 rn = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(n.x()), nr0), _mm_mul_ps(_mm_set1_ps(n.y()), nr1)),
                        _mm_mul_ps(_mm_set1_ps(n.z()), nr2));
                    _mm_store_ps(tmp, rn);
                    normDst[v].set(tmp[0], tmp[1], tmp[2]);

                    const osg::Vec4f& t = tangSrc[v];
                    const __m128 rt = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(t.x()), r0), _mm_mul_ps(_mm_set1_ps(t.y()), r1)),
                        _mm_mul_ps(_mm_set1_ps(t.z()), r2));
                    _mm_store_ps(tmp, rt);
                    tangDst[v].set(tmp[0], tmp[1], tmp[2], t.w());
                }
            }
            else if (normDst)
            {
                for (std::size_t i = 0; i < count; ++i)
                {
                    const std::uint16_t v = verts[i];
                    const osg::Vec3f& p = posSrc[v];
                    const __m128 rp = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.x()), r0), _mm_mul_ps(_mm_set1_ps(p.y()), r1)),
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.z()), r2), r3));
                    _mm_store_ps(tmp, rp);
                    posDst[v].set(tmp[0], tmp[1], tmp[2]);

                    const osg::Vec3f& n = normSrc[v];
                    const __m128 rn = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(n.x()), nr0), _mm_mul_ps(_mm_set1_ps(n.y()), nr1)),
                        _mm_mul_ps(_mm_set1_ps(n.z()), nr2));
                    _mm_store_ps(tmp, rn);
                    normDst[v].set(tmp[0], tmp[1], tmp[2]);
                }
            }
            else
            {
                for (std::size_t i = 0; i < count; ++i)
                {
                    const std::uint16_t v = verts[i];
                    const osg::Vec3f& p = posSrc[v];
                    const __m128 rp = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.x()), r0), _mm_mul_ps(_mm_set1_ps(p.y()), r1)),
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.z()), r2), r3));
                    _mm_store_ps(tmp, rp);
                    posDst[v].set(tmp[0], tmp[1], tmp[2]);
                    if (tangDst)
                    {
                        const osg::Vec4f& t = tangSrc[v];
                        const __m128 rt = _mm_add_ps(
                            _mm_add_ps(_mm_mul_ps(_mm_set1_ps(t.x()), r0), _mm_mul_ps(_mm_set1_ps(t.y()), r1)),
                            _mm_mul_ps(_mm_set1_ps(t.z()), r2));
                        _mm_store_ps(tmp, rt);
                        tangDst[v].set(tmp[0], tmp[1], tmp[2], t.w());
                    }
                }
            }
#else
            const float m00 = m(0, 0), m01 = m(0, 1), m02 = m(0, 2);
            const float m10 = m(1, 0), m11 = m(1, 1), m12 = m(1, 2);
            const float m20 = m(2, 0), m21 = m(2, 1), m22 = m(2, 2);
            const float m30 = m(3, 0), m31 = m(3, 1), m32 = m(3, 2);
            const float n00 = normM(0, 0), n01 = normM(0, 1), n02 = normM(0, 2);
            const float n10 = normM(1, 0), n11 = normM(1, 1), n12 = normM(1, 2);
            const float n20 = normM(2, 0), n21 = normM(2, 1), n22 = normM(2, 2);
            for (std::size_t i = 0; i < count; ++i)
            {
                const std::uint16_t v = verts[i];
                const osg::Vec3f& p = posSrc[v];
                posDst[v].set(
                    m00 * p.x() + m10 * p.y() + m20 * p.z() + m30,
                    m01 * p.x() + m11 * p.y() + m21 * p.z() + m31,
                    m02 * p.x() + m12 * p.y() + m22 * p.z() + m32);
                if (normDst)
                {
                    const osg::Vec3f& n = normSrc[v];
                    normDst[v].set(
                        n00 * n.x() + n10 * n.y() + n20 * n.z(),
                        n01 * n.x() + n11 * n.y() + n21 * n.z(),
                        n02 * n.x() + n12 * n.y() + n22 * n.z());
                }
                if (tangDst)
                {
                    const osg::Vec4f& t = tangSrc[v];
                    tangDst[v].set(
                        m00 * t.x() + m10 * t.y() + m20 * t.z(),
                        m01 * t.x() + m11 * t.y() + m21 * t.z(),
                        m02 * t.x() + m12 * t.y() + m22 * t.z(),
                        t.w());
                }
            }
#endif
        }

        inline void skinVerticesAffine(const osg::Matrixf& m, const std::uint16_t* verts, std::size_t count,
            const osg::Vec3f* posSrc, osg::Vec3f* posDst, const osg::Vec3f* normSrc, osg::Vec3f* normDst,
            const osg::Vec4f* tangSrc, osg::Vec4f* tangDst) noexcept
        {
            skinVerticesAffineWithNormalMat(m, m, verts, count, posSrc, posDst, normSrc, normDst, tangSrc, tangDst);
        }
    }

    void RigGeometry::InfluenceData::rebuildFlatInfluences(std::size_t numVertices)
    {
        mFlatGroups.clear();
        mFlatVertices.clear();
        mOverflowGroupIndices.clear();
        mUninfluencedVertices.clear();
        mNumVertices = numVertices;
        mMaxVertexIndex = 0;
        mHasInfluencedVertices = false;

        const std::size_t boneCount = mBones.size();
        const std::size_t maxU16Bone = static_cast<std::size_t>(std::numeric_limits<std::uint16_t>::max());

        std::vector<std::uint8_t> influenced(numVertices, 0);
        std::size_t totalVerts = 0;
        for (const auto& [influences, verts] : mInfluences)
        {
            if (verts.empty())
                continue;
            std::size_t validBoneCount = 0;
            for (const auto& [bone, weight] : influences)
                if (bone < boneCount)
                    ++validBoneCount;
            if (validBoneCount == 0)
                continue;
            if (validBoneCount <= 4)
                totalVerts += verts.size();
            for (unsigned short v : verts)
            {
                if (!mHasInfluencedVertices || v > mMaxVertexIndex)
                {
                    mMaxVertexIndex = v;
                    mHasInfluencedVertices = true;
                }
                if (v < numVertices)
                    influenced[v] = 1;
            }
        }
        for (std::size_t v = 0; v < numVertices; ++v)
            if (!influenced[v])
                mUninfluencedVertices.push_back(static_cast<std::uint16_t>(v));

        mFlatGroups.reserve(mInfluences.size());
        mFlatVertices.reserve(totalVerts);

        for (std::size_t gi = 0; gi < mInfluences.size(); ++gi)
        {
            const auto& [influences, verts] = mInfluences[gi];
            if (influences.empty() || verts.empty())
                continue;
            FlatInfluenceGroup fg;
            bool overflow = false;
            for (const auto& [bone, weight] : influences)
            {
                if (bone >= boneCount)
                    continue;
                if (fg.count >= 4 || bone > maxU16Bone)
                {
                    overflow = true;
                    break;
                }
                fg.bones[fg.count] = static_cast<std::uint16_t>(bone);
                fg.weights[fg.count] = weight;
                ++fg.count;
            }
            if (overflow)
            {
                mOverflowGroupIndices.push_back(gi);
            }
            else if (fg.count > 0)
            {
                fg.vertOffset = static_cast<std::uint32_t>(mFlatVertices.size());
                fg.vertCount = static_cast<std::uint32_t>(verts.size());
                mFlatVertices.insert(mFlatVertices.end(), verts.begin(), verts.end());
                mFlatGroups.push_back(fg);
            }
        }
    }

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
        if (osg::ref_ptr<Skeleton> skel; mSkeleton.lock(skel))
            skel->bumpStructureVersion();
        mSkinPoses.reset();
        mStreamedView.frameTag = mBatchedStreamFrame = 0;
        mLastFrameNumber = 0;
        mActiveBuffer = 0;
        mLastSkinnedPoseVersion = 0;
        mLastBoundsPoseVersion = 0;
        mTightBoundingBox.init();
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
        {
            mSurfaceDecals = new SurfaceDecals;
            if (osg::ref_ptr<Skeleton> skel; mSkeleton.lock(skel))
                skel->bumpStructureVersion();
        }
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
        {
            const auto* source = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
            if (!source) return {};
            // Pure CPU snapshot: clone only the posed vertex/normal/tangent arrays and isolate
            // the StateSet wrapper without deep-copying Textures, Images, or immutable arrays.
            out = new osg::Geometry;
            out->setUseVertexBufferObjects(false);
            if (const auto* srcState = mSourceGeometry->getStateSet())
                out->setStateSet(new osg::StateSet(*srcState, osg::CopyOp::DEEP_COPY_USERDATA));
            out->setVertexArray(new osg::Vec3Array(source->begin(), source->end()));
            if (const auto* srcNorms = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray()))
                out->setNormalArray(new osg::Vec3Array(srcNorms->begin(), srcNorms->end()),
                    static_cast<osg::Array::Binding>(srcNorms->getBinding()));
            if (const auto* srcColors = mSourceGeometry->getColorArray())
                out->setColorArray(const_cast<osg::Array*>(srcColors), srcColors->getBinding());
            for (unsigned unit = 0; unit < 8; ++unit)
            {
                if (const auto* srcTex = mSourceGeometry->getTexCoordArray(unit))
                {
                    if (unit == 7)
                    {
                        if (const auto* srcTangs = dynamic_cast<const osg::Vec4Array*>(srcTex))
                            out->setTexCoordArray(7, new osg::Vec4Array(srcTangs->begin(), srcTangs->end()));
                    }
                    else
                        out->setTexCoordArray(unit, const_cast<osg::Array*>(srcTex));
                }
            }
            out->setPrimitiveSetList(mSourceGeometry->getPrimitiveSetList());
        }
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
            {
                if (index < 0 || static_cast<std::size_t>(index) >= matrices.size())
                    continue;
                for (int i=0; i<16; ++i)
                    if (i%4 != 3) matrix.ptr()[i] += matrices[index].ptr()[i] * weight;
            }
            matrix *= suffix;
            for (auto vertex : vertices)
            {
                if (vertex >= positions->size() || !sourcePositions || vertex >= sourcePositions->size())
                    continue;
                (*positions)[vertex] = (*sourcePositions)[vertex] * matrix;
                if (normals && sourceNormals && vertex < normals->size() && vertex < sourceNormals->size())
                    (*normals)[vertex] = osg::Matrixf::transform3x3((*sourceNormals)[vertex], matrix);
                if (tangents && sourceTangents && vertex < tangents->size() && vertex < sourceTangents->size())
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
        if (osg::ref_ptr<Skeleton> skel; mSkeleton.lock(skel))
            skel->bumpStructureVersion();
        mBonePoseOverrides=std::move(overrides);
        mHasBonePoseOverrides=!mBonePoseOverrides.empty();
        mBoneOverrideLookup.clear();
        mSkeleton=nullptr;mNodes.clear();mCachedSkinValid=false;mBoundsFirstFrame=true;mLastFrameNumber=~0u;
        mLastSkinnedPoseVersion=0;mLastBoundsPoseVersion=0;
        mStreamedView.frameTag = mBatchedStreamFrame = 0;
    }

    void RigGeometry::clearBonePoseOverrides()
    {
        if(mBonePoseOverrides.empty())return;
        if (osg::ref_ptr<Skeleton> skel; mSkeleton.lock(skel))
            skel->bumpStructureVersion();
        mBonePoseOverrides.clear();
        mHasBonePoseOverrides=false;
        mBoneOverrideLookup.clear();
        mSkeleton=nullptr;mNodes.clear();mCachedSkinValid=false;mBoundsFirstFrame=true;mLastFrameNumber=~0u;
        mLastSkinnedPoseVersion=0;mLastBoundsPoseVersion=0;
        mStreamedView.frameTag = mBatchedStreamFrame = 0;
    }

    std::vector<std::string> RigGeometry::getInfluencingBoneNames() const
    {
        std::vector<std::string> result;
        if(mData)for(const auto& bone:mData->mBones)result.push_back(bone.mName);
        return result;
    }

    bool RigGeometry::evaluatePositionsInto(
        const osg::Matrixf& xform, const std::vector<osg::Matrixf>& boneMats, std::vector<osg::Vec3f>& out) const
    {
        if (!mSourceGeometry || !mData || mNodes.size() != boneMats.size())
            return false;
        const auto* positionSrc = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!positionSrc || positionSrc->empty())
            return false;
        const std::size_t vertCount = positionSrc->size();
        const osg::Vec3f* posSrcPtr = positionSrc->asVector().data();
        out.assign(posSrcPtr, posSrcPtr + vertCount);
        osg::Vec3f* posDstPtr = out.data();
        const bool affine = isAffineMatrix(xform);
        const bool verticesInRange = !mData->mHasInfluencedVertices || mData->mMaxVertexIndex < vertCount;
        const bool bonesMatch = boneMats.size() >= mData->mBones.size();
        if (affine && verticesInRange && bonesMatch && !mData->mFlatGroups.empty())
        {
            const std::uint16_t* flatVerts = mData->mFlatVertices.data();
            const Bone* const* nodes = mNodes.data();
            for (const FlatInfluenceGroup& fg : mData->mFlatGroups)
            {
                osg::Matrixf resultMat;
                bool initialized = false;
                for (std::uint8_t k = 0; k < fg.count; ++k)
                {
                    const std::uint16_t bi = fg.bones[k];
                    if (bi >= mNodes.size() || nodes[bi] == nullptr)
                        continue;
                    if (!initialized)
                    {
                        initScaledMatrix4x3(resultMat, boneMats[bi], fg.weights[k]);
                        initialized = true;
                    }
                    else
                        blendMatrix4x3(resultMat, boneMats[bi], fg.weights[k]);
                }
                if (!initialized)
                    resultMat.set(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                else
                {
                    float* d = resultMat.ptr();
                    d[3] = 0.f;
                    d[7] = 0.f;
                    d[11] = 0.f;
                    d[15] = 1.f;
                }
                resultMat *= xform;
                skinVerticesAffine(
                    resultMat, flatVerts + fg.vertOffset, fg.vertCount, posSrcPtr, posDstPtr, nullptr, nullptr, nullptr, nullptr);
            }
            for (const std::size_t gi : mData->mOverflowGroupIndices)
            {
                const auto& [influences, vertices] = mData->mInfluences[gi];
                const auto resultMat = skinMatrix(xform, boneMats, influences);
                for (const unsigned short v : vertices)
                    if (v < vertCount)
                        posDstPtr[v] = resultMat.preMult(posSrcPtr[v]);
            }
            return true;
        }
        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            const auto resultMat = skinMatrix(xform, boneMats, influences);
            for (const unsigned short v : vertices)
                if (v < vertCount)
                    posDstPtr[v] = resultMat.preMult(posSrcPtr[v]);
        }
        return true;
    }

    bool RigGeometry::readSkinnedPositions(const osg::Vec3f*& outPtr, std::size_t& outCount,
        osg::Matrixf& outLocalToRig, std::vector<osg::Vec3f>& scratch, BatchReadGuard& guard) const
    {
        outLocalToRig.makeIdentity();
        if (mStreamedView.frameTag != 0 && mStreamedView.slot < BatchRingSize && mStreamedView.vertCount > 0)
        {
            const auto* data = BatchStream::skin().readVertices(mStreamedView.slot, mStreamedView.frameTag,
                mStreamedView.posByteOffset, mStreamedView.vertCount * sizeof(osg::Vec3f), guard);
            if (data)
            {
                outPtr = reinterpret_cast<const osg::Vec3f*>(data);
                outCount = mStreamedView.vertCount;
                if (!mStreamedView.localToOutIsIdentity)
                    outLocalToRig = osg::Matrixf::inverse(mStreamedView.localToOut);
                return true;
            }
            // Off-screen and sleeping actors can outlive a whole stream ring. Their
            // double-buffered geometry may predate the last streamed pose.
            if (!evaluatePositionsInto(mStreamedView.skinTransform, mBoneMatScratch, scratch))
                return false;
            outPtr = scratch.data();
            outCount = scratch.size();
            return true;
        }
        const auto* geometry = getActiveGeometry();
        if ((!geometry || !geometry->getVertexArray() || geometry->getVertexArray()->getNumElements() == 0)
            && mSourceGeometry)
            geometry = mSourceGeometry.get();
        if (!geometry)
            return false;
        const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray());
        if (!vertices || vertices->empty())
            return false;
        outPtr = vertices->asVector().data();
        outCount = vertices->size();
        return true;
    }

    bool RigGeometry::getLastSkinnedRigLocalPositions(
        const osg::Vec3f*& outPtr, std::size_t& outCount, std::vector<osg::Vec3f>& scratch,
        BatchReadGuard& guard) const
    {
        osg::Matrixf localToRig;
        if (!readSkinnedPositions(outPtr, outCount, localToRig, scratch, guard))
            return false;
        if (!localToRig.isIdentity())
        {
            scratch.resize(outCount);
            for (std::size_t i = 0; i < outCount; ++i)
                scratch[i] = outPtr[i] * localToRig;
            outPtr = scratch.data();
        }
        return true;
    }

    std::string_view RigGeometry::getHitBone(unsigned primitive, const osg::Vec3d& point) const
    {
        const auto* geometry = getActiveGeometry();
        if (!geometry || !mData)
            return {};
        const osg::Vec3f* vertsPtr = nullptr;
        std::size_t vertCount = 0;
        std::vector<osg::Vec3f> scratch;
        BatchReadGuard guard;
        if (!getLastSkinnedRigLocalPositions(vertsPtr, vertCount, scratch, guard))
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
        if (primitive >= hit.current || *std::max_element(hit.indices.begin(), hit.indices.end()) >= vertCount)
            return {};
        const osg::Vec3d a = vertsPtr[hit.indices[0]];
        const osg::Vec3d u = osg::Vec3d(vertsPtr[hit.indices[1]]) - a;
        const osg::Vec3d v = osg::Vec3d(vertsPtr[hit.indices[2]]) - a;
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
        if (!mData)
            return result;
        std::vector<unsigned char> matched(mData->mBones.size(), 0);
        bool any = false;
        for (std::size_t i = 0; i < mData->mBones.size(); ++i)
            if (Misc::StringUtils::ciEqual(mData->mBones[i].mName, name))
            {
                matched[i] = 1;
                any = true;
            }
        if (!any)
            return result;
        for (const auto& [influences, vertices] : mData->mInfluences)
            for (const auto& [index, weight] : influences)
                if (weight > 0.f && index < matched.size() && matched[index])
                {
                    result.insert(result.end(), vertices.begin(), vertices.end());
                    break;
                }
        return result;
    }

    void RigGeometry::accumulateBoneWeights(std::string_view name, std::vector<float>& weights) const
    {
        if (!mData)
            return;
        std::vector<unsigned char> matched(mData->mBones.size(), 0);
        bool any = false;
        for (std::size_t i = 0; i < mData->mBones.size(); ++i)
            if (Misc::StringUtils::ciEqual(mData->mBones[i].mName, name))
            {
                matched[i] = 1;
                any = true;
            }
        if (!any)
            return;
        for (const auto& [influences, vertices] : mData->mInfluences)
            for (const auto& [index, weight] : influences)
                if (weight > 0.f && index < matched.size() && matched[index])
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
                if (bone >= mData->mBones.size())
                    continue;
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
                    if (bone >= mData->mBones.size())
                        continue;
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
            {
                if (bone >= mData->mBones.size())
                    continue;
                for (const std::string& name : bones)
                    if (Misc::StringUtils::ciEqual(mData->mBones[bone].mName, name))
                        share += weight;
            }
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
                if (bone < retainedBones.size() && retainedBones[bone])
                    retainedWeight += weight;
            }
            if (!(retainedWeight > totalWeight * .5f) || !(retainedWeight > 0.f))
            {
                changed = true;
                continue;
            }
            BoneWeights fitted;
            for (const auto& [bone, weight] : weights)
                if (bone < retainedBones.size() && retainedBones[bone] && weight > 0.f)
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
            if (!primitives)
                continue;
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
        data->rebuildFlatInfluences(retainedVertices.size());
        mData = std::move(data); // Detach shared skin weights for this arm instance only.
        setSourceGeometry(geometry);
    }

    osg::Matrixf RigGeometry::getBoneMatrix(std::size_t index) const
    {
        if (mHasBonePoseOverrides)
        {
            if (index < mBoneOverrideLookup.size())
            {
                if (const BonePoseOverride* ov = mBoneOverrideLookup[index]; ov && ov->anchorNode)
                    return ov->relative * ov->anchorNode->mMatrixInSkeletonSpace;
            }
            else if (auto found = mBonePoseOverrides.find(mData->mBones[index].mName);
                found != mBonePoseOverrides.end() && found->second.anchorNode)
            {
                return found->second.relative * found->second.anchorNode->mMatrixInSkeletonSpace;
            }
        }
        return mNodes[index]->mMatrixInSkeletonSpace;
    }

    bool RigGeometry::initFromParentSkeleton(osg::NodeVisitor* nv)
    {
        mSkeleton = nullptr;
        const osg::NodePath& path = nv->getNodePath();
        osg::ref_ptr<Skeleton> foundSkel;
        for (osg::NodePath::const_reverse_iterator it = path.rbegin() + 1; it != path.rend(); ++it)
        {
            osg::Node* node = *it;
            if (node->asTransform())
                continue;
            if (Skeleton* skel = dynamic_cast<Skeleton*>(node))
            {
                foundSkel = skel;
                mSkeleton = skel;
                break;
            }
        }

        if (!foundSkel)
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
        mNodes.reserve(mData->mBones.size());
        for (const BoneInfo& info : mData->mBones)
        {
            mNodes.push_back(foundSkel->getBone(info.mName));
            if (!mNodes.back())
                Log(Debug::Error) << "Error: RigGeometry did not find bone " << info.mName;
        }

        mHasBonePoseOverrides = !mBonePoseOverrides.empty();
        mBoneOverrideLookup.clear();
        if (mHasBonePoseOverrides)
        {
            for (auto& [name, pose] : mBonePoseOverrides)
                pose.anchorNode = foundSkel->getBone(pose.anchor);
            mBoneOverrideLookup.resize(mData->mBones.size(), nullptr);
            for (std::size_t i = 0; i < mData->mBones.size(); ++i)
            {
                if (auto found = mBonePoseOverrides.find(mData->mBones[i].mName);
                    found != mBonePoseOverrides.end() && found->second.anchorNode)
                    mBoneOverrideLookup[i] = &found->second;
            }
        }

        buildSkinTransformCache(path);
        return true;
    }

    bool RigGeometry::SkinPose::matches(const SkinPose& previous) const
    {
        // Exact comparison keeps slow animation and morphing responsive, while
        // sleeping physical poses and paused animations need no vertex uploads.
        return previous.valid && sourceVersions == previous.sourceVersions && transform == previous.transform
            && bones.size() == previous.bones.size()
            && (bones.empty()
                || std::memcmp(bones.data(), previous.bones.data(), bones.size() * sizeof(osg::Matrixf)) == 0);
    }

    void RigGeometry::skinForFrame(unsigned int traversalNumber, double* outSkinMs, std::uint32_t* outVertsSkinned,
        bool* outExecuted, bool* outSkippedPose)
    {
        osg::ref_ptr<Skeleton> skel;
        if (!mSkeleton.lock(skel))
            return;
        auto publishLocal = [&] {
            mStreamedView.frameTag = 0;
            mBatchedStreamFrame = 0;
            mLastFrameNumber = traversalNumber;
            mLastSkinnedPoseVersion = skel->getPoseVersion();
        };

        const osg::Vec3Array* positionSrc = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!positionSrc)
            return;
        const osg::Vec3Array* normalSrc = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const osg::Vec4Array* tangentSrc = mSourceTangents;

        const std::size_t boneCount = mNodes.size();
        mBoneMatScratch.resize(boneCount);
        const BoneInfo* boneInfos = mData->mBones.data();
        const Bone* const* nodes = mNodes.data();
        for (std::size_t bi = 0; bi < boneCount; ++bi)
        {
            if (nodes[bi] != nullptr)
                mBoneMatScratch[bi] = boneInfos[bi].mInvBindMatrix * getBoneMatrix(bi);
            else
                mBoneMatScratch[bi].makeIdentity();
        }

        const std::array<unsigned int, 3> srcVersions{ positionSrc->getModifiedCount(),
            normalSrc ? normalSrc->getModifiedCount() : 0u, tangentSrc ? tangentSrc->getModifiedCount() : 0u };

        if (!mSkinPoses)
            mSkinPoses = std::make_unique<std::array<SkinPose, 2>>();
        auto poseMatches = [&](const SkinPose& pose) {
            return pose.valid && pose.sourceVersions == srcVersions && pose.transform == mSkinTransform
                && pose.bones.size() == boneCount
                && (boneCount == 0
                    || std::memcmp(pose.bones.data(), mBoneMatScratch.data(), boneCount * sizeof(osg::Matrixf)) == 0);
        };
        // Always prefer writing into the inactive double-buffer slot so DrawThreadPerContext
        // can never read the buffer we are mutating on frame N+2 after a clean frame N+1.
        // Once both slots hold the resting pose, alternate cleanly with zero uploads.
        const unsigned int nextBuffer = mActiveBuffer ^ 1u;
        if (poseMatches((*mSkinPoses)[nextBuffer]))
        {
            mActiveBuffer = nextBuffer;
            publishLocal();
            if (outSkippedPose)
                *outSkippedPose = true;
            return;
        }
        if (poseMatches((*mSkinPoses)[mActiveBuffer]) && (*mSkinPoses)[nextBuffer].valid)
        {
            publishLocal();
            if (outSkippedPose)
                *outSkippedPose = true;
            return;
        }

        osg::Geometry& geom = *mGeometry[nextBuffer];
        SkinPose& prev = (*mSkinPoses)[nextBuffer];

        osg::Vec3Array* positionDst = dynamic_cast<osg::Vec3Array*>(geom.getVertexArray());
        if (!positionDst)
            return;
        osg::Vec3Array* normalDst = normalSrc ? dynamic_cast<osg::Vec3Array*>(geom.getNormalArray()) : nullptr;
        osg::Vec4Array* tangentDst = static_cast<osg::Vec4Array*>(geom.getTexCoordArray(7));

        const bool prof = outSkinMs != nullptr;
        const auto skinStart = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};
        std::uint32_t vertsSkinned = 0;

        const osg::Vec3f* posSrcPtr = positionSrc->empty() ? nullptr : &(*positionSrc)[0];
        osg::Vec3f* posDstPtr = positionDst->empty() ? nullptr : &(*positionDst)[0];
        const std::size_t vertCount = std::min(positionSrc->size(), positionDst->size());
        const bool validNormals = normalSrc && normalDst && !normalSrc->empty()
            && normalSrc->size() == positionSrc->size() && normalDst->size() == positionDst->size();
        const osg::Vec3f* normSrcPtr = validNormals ? &(*normalSrc)[0] : nullptr;
        osg::Vec3f* normDstPtr = validNormals ? &(*normalDst)[0] : nullptr;
        const bool validTangents = tangentSrc && tangentDst && !tangentSrc->empty()
            && tangentSrc->size() == positionSrc->size() && tangentDst->size() == positionDst->size();
        const osg::Vec4f* tangSrcPtr = validTangents ? &(*tangentSrc)[0] : nullptr;
        osg::Vec4f* tangDstPtr = validTangents ? &(*tangentDst)[0] : nullptr;

        const bool affine = isAffineMatrix(mSkinTransform);
        const bool verticesInRange = !mData->mHasInfluencedVertices || mData->mMaxVertexIndex < vertCount;
        const bool bonesMatch = boneCount >= mData->mBones.size();
        const osg::Matrixf* boneMats = mBoneMatScratch.data();

        // Fast contiguous SIMD path for all groups with <= 4 bone weights.
        if (affine && verticesInRange && bonesMatch && posSrcPtr && posDstPtr && !mData->mFlatGroups.empty())
        {
            const std::uint16_t* flatVerts = mData->mFlatVertices.data();
            for (const FlatInfluenceGroup& fg : mData->mFlatGroups)
            {
                osg::Matrixf resultMat;
                bool initialized = false;
                for (std::uint8_t k = 0; k < fg.count; ++k)
                {
                    const std::uint16_t idx = fg.bones[k];
                    if (nodes[idx] == nullptr)
                        continue;
                    if (!initialized)
                    {
                        initScaledMatrix4x3(resultMat, boneMats[idx], fg.weights[k]);
                        initialized = true;
                    }
                    else
                    {
                        blendMatrix4x3(resultMat, boneMats[idx], fg.weights[k]);
                    }
                }
                if (!initialized)
                    resultMat.set(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                else
                {
                    float* d = resultMat.ptr();
                    d[3] = 0.f;
                    d[7] = 0.f;
                    d[11] = 0.f;
                    d[15] = 1.f;
                }

                resultMat *= mSkinTransform;
                vertsSkinned += fg.vertCount;
                skinVerticesAffine(resultMat, flatVerts + fg.vertOffset, fg.vertCount, posSrcPtr, posDstPtr,
                    normSrcPtr, normDstPtr, tangSrcPtr, tangDstPtr);
            }

            for (std::size_t gi : mData->mOverflowGroupIndices)
            {
                const auto& [influences, vertices] = mData->mInfluences[gi];
                osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                for (const auto& [index, weight] : influences)
                {
                    if (index >= boneCount || nodes[index] == nullptr)
                        continue;
                    blendMatrix4x3(resultMat, boneMats[index], weight);
                }
                float* d = resultMat.ptr();
                d[3] = 0.f;
                d[7] = 0.f;
                d[11] = 0.f;
                d[15] = 1.f;
                resultMat *= mSkinTransform;
                vertsSkinned += static_cast<std::uint32_t>(vertices.size());
                skinVerticesAffine(resultMat, vertices.data(), vertices.size(), posSrcPtr, posDstPtr, normSrcPtr,
                    normDstPtr, tangSrcPtr, tangDstPtr);
            }
        }
        else
        {
            for (const auto& [influences, vertices] : mData->mInfluences)
            {
                osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                for (const auto& [index, weight] : influences)
                {
                    if (index >= boneCount || nodes[index] == nullptr)
                        continue;
                    blendMatrix4x3(resultMat, boneMats[index], weight);
                }
                float* d = resultMat.ptr();
                d[3] = 0.f;
                d[7] = 0.f;
                d[11] = 0.f;
                d[15] = 1.f;
                resultMat *= mSkinTransform;

                for (unsigned short vertex : vertices)
                {
                    if (vertex >= vertCount)
                        continue;
                    ++vertsSkinned;
                    (*positionDst)[vertex] = resultMat.preMult((*positionSrc)[vertex]);
                    if (validNormals)
                        (*normalDst)[vertex] = osg::Matrixf::transform3x3((*normalSrc)[vertex], resultMat);
                    if (validTangents)
                    {
                        const osg::Vec4f& srcTangent = (*tangentSrc)[vertex];
                        osg::Vec3f transformedTangent = osg::Matrixf::transform3x3(
                            osg::Vec3f(srcTangent.x(), srcTangent.y(), srcTangent.z()), resultMat);
                        (*tangentDst)[vertex] = osg::Vec4f(transformedTangent, srcTangent.w());
                    }
                }
            }
        }

        positionDst->dirty();
        if (validNormals)
            normalDst->dirty();
        if (tangentDst)
            tangentDst->dirty();

        geom.osg::Drawable::dirtyGLObjects();

        prev.bones.assign(mBoneMatScratch.begin(), mBoneMatScratch.end());
        prev.transform = mSkinTransform;
        prev.sourceVersions = srcVersions;
        prev.valid = true;
        mActiveBuffer = nextBuffer;
        publishLocal();

        if (outExecuted)
            *outExecuted = true;
        if (outVertsSkinned)
            *outVertsSkinned = vertsSkinned;
        if (prof)
            *outSkinMs = RenderProfiler::elapsedMs(skinStart);
    }

    void RigGeometry::skinToExternalBuffers(const osg::Matrixf& targetSkinTransform,
        const osg::Matrixf& targetLocalToOut, bool useCofactorNormals, osg::Vec3f* posDstPtr, osg::Vec3f* normDstPtr,
        osg::Vec4f* tangDstPtr, std::size_t expectedVerts, double* outSkinMs, std::uint32_t* outVertsSkinned)
    {
        if (!mSourceGeometry || !mData || !posDstPtr)
            return;
        const auto* positionSrc = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!positionSrc || positionSrc->size() != expectedVerts)
            return;
        const auto* normalSrc = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const osg::Vec4Array* tangentSrc = mSourceTangents;

        const std::size_t boneCount = mNodes.size();
        mBoneMatScratch.resize(boneCount);
        const BoneInfo* boneInfos = mData->mBones.data();
        const Bone* const* nodes = mNodes.data();
        for (std::size_t bi = 0; bi < boneCount; ++bi)
        {
            if (nodes[bi] != nullptr)
                mBoneMatScratch[bi] = boneInfos[bi].mInvBindMatrix * getBoneMatrix(bi);
            else
                mBoneMatScratch[bi].makeIdentity();
        }

        const bool prof = outSkinMs != nullptr;
        const auto skinStart = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};
        std::uint32_t vertsSkinned = 0;

        const osg::Vec3f* posSrcPtr = positionSrc->asVector().data();
        const osg::Vec3f* normSrcPtr = (normalSrc && normalSrc->size() == expectedVerts) ? normalSrc->asVector().data() : nullptr;
        const osg::Vec4f* tangSrcPtr = (tangentSrc && tangentSrc->size() == expectedVerts) ? tangentSrc->asVector().data() : nullptr;
        osg::Vec3f* normDst = normSrcPtr ? normDstPtr : nullptr;
        osg::Vec4f* tangDst = tangSrcPtr ? tangDstPtr : nullptr;

        if (!mData->mUninfluencedVertices.empty())
        {
            const osg::Matrixf uninfNormMat = (useCofactorNormals && normDst)
                ? cofactor3x3Matrix(targetLocalToOut)
                : targetLocalToOut;
            for (std::uint16_t v : mData->mUninfluencedVertices)
            {
                if (v >= expectedVerts)
                    continue;
                posDstPtr[v] = posSrcPtr[v] * targetLocalToOut;
                if (normDst)
                    normDst[v] = osg::Matrixf::transform3x3(normSrcPtr[v], uninfNormMat);
                if (tangDst)
                {
                    const osg::Vec4f& t = tangSrcPtr[v];
                    osg::Vec3f tt = osg::Matrixf::transform3x3(osg::Vec3f(t.x(), t.y(), t.z()), targetLocalToOut);
                    tangDst[v].set(tt.x(), tt.y(), tt.z(), t.w());
                }
            }
        }

        const bool affine = isAffineMatrix(targetSkinTransform);
        const bool verticesInRange = !mData->mHasInfluencedVertices || mData->mMaxVertexIndex < expectedVerts;
        const bool bonesMatch = boneCount >= mData->mBones.size();
        const osg::Matrixf* boneMats = mBoneMatScratch.data();

        if (affine && verticesInRange && bonesMatch && !mData->mFlatGroups.empty())
        {
            const std::uint16_t* flatVerts = mData->mFlatVertices.data();
            for (const FlatInfluenceGroup& fg : mData->mFlatGroups)
            {
                osg::Matrixf resultMat;
                bool initialized = false;
                for (std::uint8_t k = 0; k < fg.count; ++k)
                {
                    const std::uint16_t idx = fg.bones[k];
                    if (nodes[idx] == nullptr)
                        continue;
                    if (!initialized)
                    {
                        initScaledMatrix4x3(resultMat, boneMats[idx], fg.weights[k]);
                        initialized = true;
                    }
                    else
                    {
                        blendMatrix4x3(resultMat, boneMats[idx], fg.weights[k]);
                    }
                }
                if (!initialized)
                    resultMat.set(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                else
                {
                    float* d = resultMat.ptr();
                    d[3] = 0.f;
                    d[7] = 0.f;
                    d[11] = 0.f;
                    d[15] = 1.f;
                }
                resultMat *= targetSkinTransform;
                vertsSkinned += fg.vertCount;
                if (useCofactorNormals && normDst)
                {
                    const osg::Matrixf normMat = cofactor3x3Matrix(resultMat);
                    skinVerticesAffineWithNormalMat(resultMat, normMat, flatVerts + fg.vertOffset, fg.vertCount,
                        posSrcPtr, posDstPtr, normSrcPtr, normDst, tangSrcPtr, tangDst);
                }
                else
                {
                    skinVerticesAffine(resultMat, flatVerts + fg.vertOffset, fg.vertCount, posSrcPtr, posDstPtr,
                        normSrcPtr, normDst, tangSrcPtr, tangDst);
                }
            }

            for (std::size_t gi : mData->mOverflowGroupIndices)
            {
                const auto& [influences, vertices] = mData->mInfluences[gi];
                osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                for (const auto& [index, weight] : influences)
                {
                    if (index >= boneCount || nodes[index] == nullptr)
                        continue;
                    blendMatrix4x3(resultMat, boneMats[index], weight);
                }
                float* d = resultMat.ptr();
                d[3] = 0.f;
                d[7] = 0.f;
                d[11] = 0.f;
                d[15] = 1.f;
                resultMat *= targetSkinTransform;
                vertsSkinned += static_cast<std::uint32_t>(vertices.size());
                if (useCofactorNormals && normDst)
                {
                    const osg::Matrixf normMat = cofactor3x3Matrix(resultMat);
                    skinVerticesAffineWithNormalMat(resultMat, normMat, vertices.data(), vertices.size(), posSrcPtr,
                        posDstPtr, normSrcPtr, normDst, tangSrcPtr, tangDst);
                }
                else
                {
                    skinVerticesAffine(resultMat, vertices.data(), vertices.size(), posSrcPtr, posDstPtr, normSrcPtr,
                        normDst, tangSrcPtr, tangDst);
                }
            }
        }
        else
        {
            for (const auto& [influences, vertices] : mData->mInfluences)
            {
                osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                for (const auto& [index, weight] : influences)
                {
                    if (index >= boneCount || nodes[index] == nullptr)
                        continue;
                    blendMatrix4x3(resultMat, boneMats[index], weight);
                }
                float* d = resultMat.ptr();
                d[3] = 0.f;
                d[7] = 0.f;
                d[11] = 0.f;
                d[15] = 1.f;
                resultMat *= targetSkinTransform;
                const osg::Matrixf normMat = (useCofactorNormals && normDst) ? cofactor3x3Matrix(resultMat) : resultMat;
                for (unsigned short vertex : vertices)
                {
                    if (vertex >= expectedVerts)
                        continue;
                    ++vertsSkinned;
                    posDstPtr[vertex] = resultMat.preMult(posSrcPtr[vertex]);
                    if (normDst)
                        normDst[vertex] = osg::Matrixf::transform3x3(normSrcPtr[vertex], normMat);
                    if (tangDst)
                    {
                        const osg::Vec4f& srcTangent = tangSrcPtr[vertex];
                        osg::Vec3f transformedTangent = osg::Matrixf::transform3x3(
                            osg::Vec3f(srcTangent.x(), srcTangent.y(), srcTangent.z()), resultMat);
                        tangDst[vertex] = osg::Vec4f(transformedTangent, srcTangent.w());
                    }
                }
            }
        }

        if (outVertsSkinned)
            *outVertsSkinned = vertsSkinned;
        if (prof)
            *outSkinMs = RenderProfiler::elapsedMs(skinStart);
    }

    void RigGeometry::cull(osg::NodeVisitor* nv)
    {
        const bool prof = RenderProfiler::enabled();
        const auto cullStart = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};
        if (prof)
            ++RenderProfiler::current().rigCullCalls;

        osg::ref_ptr<Skeleton> skel;
        if (!mSkeleton.lock(skel))
        {
            Log(Debug::Error)
                << "Error: RigGeometry rendering with no skeleton, should have been initialized by UpdateVisitor";
            // try to recover anyway, though rendering is likely to be incorrect.
            if (!initFromParentSkeleton(nv) || !mSkeleton.lock(skel))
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
        mLastCullTraversal = traversalNumber;
        const unsigned int poseVersion = skel->getPoseVersion();
        if (!mStreamedView.frameTag && mLastFrameNumber
            && (mLastFrameNumber == traversalNumber || (!skel->getActive() && mLastSkinnedPoseVersion == poseVersion)))
        {
            if (prof)
            {
                if (mLastFrameNumber == traversalNumber)
                    ++RenderProfiler::current().rigSkinSkippedFrame;
                else
                    ++RenderProfiler::current().rigSkinSkippedPose;
            }
            draw(*getActiveGeometry());
            if (prof)
                RenderProfiler::current().rigCullOtherMs += RenderProfiler::elapsedMs(cullStart);
            return;
        }

        skel->updateBoneMatrices(traversalNumber);

        double skinElapsed = 0.0;
        std::uint32_t vertsSkinned = 0;
        bool executed = false;
        bool skippedPose = false;
        skinForFrame(traversalNumber, prof ? &skinElapsed : nullptr, &vertsSkinned, &executed, &skippedPose);

        if (prof)
        {
            auto& cur = RenderProfiler::current();
            cur.rigSkinMs += skinElapsed;
            cur.rigVerticesSkinned += vertsSkinned;
            if (executed)
                ++cur.rigSkinExecuted;
            if (skippedPose)
                ++cur.rigSkinSkippedPose;
        }

        draw(*getActiveGeometry());
        if (prof)
            RenderProfiler::current().rigCullOtherMs += std::max(0.0, RenderProfiler::elapsedMs(cullStart) - skinElapsed);
    }

    std::optional<osg::Matrixf> RigGeometry::currentSkinMatrices(
        osg::NodeVisitor* nv, std::vector<osg::Matrixf>& boneMats)
    {
        if (!mData || !mSourceGeometry || !nv)
            return std::nullopt;
        osg::ref_ptr<Skeleton> skel;
        if (!mSkeleton.lock(skel) && (!initFromParentSkeleton(nv) || !mSkeleton.lock(skel)))
            return std::nullopt;
        skel->updateBoneMatricesIfDirty();

        const auto& path = nv->getNodePath();
        const osg::Matrixf xform = skinTransform(path, std::find(path.begin(), path.end(), skel.get()));

        boneMats.resize(mNodes.size());
        for (std::size_t i = 0; i < mNodes.size(); ++i)
            if (mNodes[i] != nullptr)
                boneMats[i] = mData->mBones[i].mInvBindMatrix * getBoneMatrix(i);

        return xform;
    }

    osg::Matrixf RigGeometry::skinMatrix(
        const osg::Matrixf& xform, const std::vector<osg::Matrixf>& boneMats, const BoneWeights& influences) const
    {
        osg::Matrixf resultMat;
        bool initialized = false;
        for (const auto& [index, weight] : influences)
        {
            if (index >= mNodes.size() || mNodes[index] == nullptr)
                continue;
            if (!initialized)
            {
                initScaledMatrix4x3(resultMat, boneMats[index], weight);
                initialized = true;
            }
            else
                blendMatrix4x3(resultMat, boneMats[index], weight);
        }
        if (!initialized)
            resultMat.set(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
        else
        {
            float* d = resultMat.ptr();
            d[3] = 0.f;
            d[7] = 0.f;
            d[11] = 0.f;
            d[15] = 1.f;
        }
        resultMat *= xform;
        return resultMat;
    }

    std::optional<RigGeometry::EvaluatedSkin> RigGeometry::evaluateCurrentSkin(osg::NodeVisitor* nv)
    {
        std::vector<osg::Matrixf> bones;
        const auto transform = currentSkinMatrices(nv, bones);
        if (!transform)
            return std::nullopt;
        return evaluateSkin(*transform, bones, false);
    }

    bool RigGeometry::sampleCurrentSkin(
        osg::NodeVisitor* nv, std::span<const unsigned short> unique, SkinSamples& out, SkinSubset* subset)
    {
        constexpr auto unused = std::numeric_limits<unsigned short>::max();
        if (!mData || !mSourceGeometry || !nv || unique.empty() || unique.size() > unused)
            return false;
        const auto* src = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!src || src->empty())
            return false;
        const auto* normals = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const bool smooth = normals && normals->size() == src->size();
        osg::ref_ptr<Skeleton> skel;
        if (!mSkeleton.lock(skel) && (!initFromParentSkeleton(nv) || !mSkeleton.lock(skel)))
            return false;
        skel->updateBoneMatricesIfDirty();
        const auto& path = nv->getNodePath();
        const osg::Matrixf transform = hasValidSkinTransformCache(*skel)
            ? evaluateCachedSkinTransform()
            : skinTransform(path, std::find(path.begin(), path.end(), skel.get()));

        if (subset)
        {
            if (!subset->valid || subset->data.lock() != mData || subset->sourceVertices != src->size()
                || subset->sampleCount != unique.size())
            {
                subset->clear();
                out.slots.assign(src->size(), unused);
                for (std::size_t i = 0; i < unique.size(); ++i)
                {
                    const auto v = unique[i];
                    if (v >= out.slots.size() || out.slots[v] != unused)
                        return false;
                    out.slots[v] = static_cast<unsigned short>(i);
                }
                std::vector<std::uint8_t> influenced(unique.size(), 0);
                std::vector<std::uint8_t> usedBone(mData->mBones.size(), 0);
                for (std::size_t gi = 0; gi < mData->mInfluences.size(); ++gi)
                {
                    const auto& [influences, vertices] = mData->mInfluences[gi];
                    const auto first = static_cast<std::uint32_t>(subset->srcVertices.size());
                    for (const auto v : vertices)
                    {
                        if (v >= out.slots.size() || out.slots[v] == unused)
                            continue;
                        const auto slot = out.slots[v];
                        subset->srcVertices.push_back(v);
                        subset->dstSlots.push_back(slot);
                        influenced[slot] = 1;
                    }
                    const auto count = static_cast<std::uint32_t>(subset->srcVertices.size()) - first;
                    if (count)
                    {
                        subset->groups.push_back({ static_cast<std::uint32_t>(gi), first, count });
                        for (const auto& [bi, w] : influences)
                            if (bi < usedBone.size())
                                usedBone[bi] = 1;
                    }
                }
                for (std::size_t bi = 0; bi < usedBone.size(); ++bi)
                    if (usedBone[bi])
                        subset->bones.push_back(static_cast<std::uint16_t>(bi));
                for (std::size_t i = 0; i < unique.size(); ++i)
                    if (!influenced[i])
                    {
                        subset->uninfluencedSrc.push_back(unique[i]);
                        subset->uninfluencedDst.push_back(static_cast<std::uint16_t>(i));
                    }
                subset->data = mData;
                subset->sourceVertices = src->size();
                subset->sampleCount = unique.size();
                subset->valid = true;
            }
            out.matrices.resize(mNodes.size());
            for (const auto bi : subset->bones)
                if (bi < mNodes.size() && mNodes[bi] != nullptr)
                    out.matrices[bi] = mData->mBones[bi].mInvBindMatrix * getBoneMatrix(bi);
            out.positions.resize(unique.size());
            out.normals.resize(smooth ? unique.size() : 0);
            const osg::Vec3f* srcPos = src->asVector().data();
            const osg::Vec3f* srcNorm = smooth ? normals->asVector().data() : nullptr;
            osg::Vec3f* dstPos = out.positions.data();
            osg::Vec3f* dstNorm = smooth ? out.normals.data() : nullptr;
            for (std::size_t i = 0; i < subset->uninfluencedSrc.size(); ++i)
            {
                const auto sv = subset->uninfluencedSrc[i];
                const auto dv = subset->uninfluencedDst[i];
                dstPos[dv] = srcPos[sv];
                if (smooth)
                    dstNorm[dv] = srcNorm[sv];
            }
            for (const auto& g : subset->groups)
            {
                const auto matrix = skinMatrix(transform, out.matrices, mData->mInfluences[g.influence].first);
                const std::uint32_t end = g.first + g.count;
                for (std::uint32_t k = g.first; k < end; ++k)
                {
                    const auto sv = subset->srcVertices[k];
                    const auto dv = subset->dstSlots[k];
                    dstPos[dv] = matrix.preMult(srcPos[sv]);
                    if (smooth)
                        dstNorm[dv] = osg::Matrixf::transform3x3(srcNorm[sv], matrix);
                }
            }
            return true;
        }

        out.matrices.resize(mNodes.size());
        for (std::size_t i = 0; i < mNodes.size(); ++i)
            if (mNodes[i] != nullptr)
                out.matrices[i] = mData->mBones[i].mInvBindMatrix * getBoneMatrix(i);
        out.positions.resize(unique.size());
        out.normals.resize(smooth ? unique.size() : 0);
        out.slots.assign(src->size(), unused);
        // Keep the source position for vertices without any influence.
        for (std::size_t i = 0; i < unique.size(); ++i)
        {
            const auto v = unique[i];
            if (v >= out.slots.size() || out.slots[v] != unused)
                return false;
            out.slots[v] = static_cast<unsigned short>(i);
            out.positions[i] = (*src)[v];
            if (smooth)
                out.normals[i] = (*normals)[v];
        }
        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            std::optional<osg::Matrixf> matrix;
            for (const auto v : vertices)
            {
                if (v >= out.slots.size() || out.slots[v] == unused)
                    continue;
                if (!matrix)
                    matrix = skinMatrix(transform, out.matrices, influences);
                const auto i = out.slots[v];
                out.positions[i] = matrix->preMult((*src)[v]);
                if (smooth)
                    out.normals[i] = osg::Matrixf::transform3x3((*normals)[v], *matrix);
            }
        }
        return true;
    }

    std::optional<RigGeometry::EvaluatedSkin> RigGeometry::evaluateSkin(
        const osg::Matrixf& xform, const std::vector<osg::Matrixf>& boneMats, bool positionsOnly) const
    {
        if (!mSourceGeometry || !mData || mNodes.size() != boneMats.size())
            return std::nullopt;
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
        if (!positionsOnly && normalSrc && normalSrc->size() == positionSrc->size())
        {
            out.normals = new osg::Vec3Array(normalSrc->begin(), normalSrc->end());
            out.normalBinding = static_cast<osg::Array::Binding>(normalSrc->getBinding());
        }
        if (!positionsOnly && tangentSrc && tangentSrc->size() == positionSrc->size())
            out.tangents = new osg::Vec4Array(tangentSrc->begin(), tangentSrc->end());

        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            const auto resultMat = skinMatrix(xform, boneMats, influences);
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

    void RigGeometry::buildSkinTransformCache(const osg::NodePath& path)
    {
        mCachedSkinChain.clear();
        mRigToSkeletonChain.clear();
        mCachedSkinPath.clear();
        mBatchAncestorStateSets.clear();
        mCachedSkinNested = false;
        mBatchHasAncestorCullCallback = (getCullCallback() != nullptr);
        mBatchEffectiveNodeMask = getNodeMask();
        mCachedSkinPath.reserve(path.size());
        for (const osg::Node* n : path)
            mCachedSkinPath.emplace_back(n);
        mCachedSkinSkeletonIndex = 0;
        mCachedSkinHasSkeletonIndex = false;
        mCachedSkinStructureVersion = 0;
        mCachedSkinValid = true;

        osg::ref_ptr<Skeleton> skel;
        if (!mSkeleton.lock(skel))
            return;
        mCachedSkinStructureVersion = skel->getStructureVersion();

        auto skeleton = std::find(path.begin(), path.end(), static_cast<const osg::Node*>(skel.get()));
        if (skeleton == path.end() || skeleton + 1 == path.end())
            return;

        mCachedSkinSkeletonIndex = static_cast<std::size_t>(skeleton - path.begin());
        mCachedSkinHasSkeletonIndex = true;

        const auto begin = skeleton + 1;
        for (auto it = begin; it + 1 < path.end(); ++it)
        {
            const osg::Node* n = *it;
            if (const auto* transform = n->asTransform())
                mRigToSkeletonChain.emplace_back(transform);
            if (const osg::StateSet* ss = n->getStateSet())
                mBatchAncestorStateSets.emplace_back(ss);
            if (n->getCullCallback() != nullptr)
                mBatchHasAncestorCullCallback = true;
            mBatchEffectiveNodeMask &= n->getNodeMask();
        }

        auto root = path.end();
        if (!mData->mRootBone.empty())
            root = std::find_if(begin, path.end(), [&](const osg::Node* node) {
                return Misc::StringUtils::ciEqual(node->getName(), mData->mRootBone);
            });

        auto end = path.end() - 1;
        if (end != begin && (*(end - 1))->getName() == getName())
            --end;
        bool nested = false;
        if (root != path.end())
        {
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
        mCachedSkinNested = nested;
        for (auto it = begin; it != end; ++it)
            if (const auto* transform = (*it)->asTransform())
                mCachedSkinChain.emplace_back(transform);
    }

    bool RigGeometry::hasValidSkinTransformCache(const Skeleton& skeleton) const
    {
        if (!mCachedSkinValid || mCachedSkinStructureVersion != skeleton.getStructureVersion())
            return false;
        for (const auto& obs : mCachedSkinChain)
            if (!obs.valid())
                return false;
        for (const auto& obs : mRigToSkeletonChain)
            if (!obs.valid())
                return false;
        if (mCachedSkinHasSkeletonIndex)
        {
            if (mCachedSkinSkeletonIndex + 1 > mCachedSkinPath.size())
                return false;
            for (std::size_t pi = mCachedSkinSkeletonIndex + 1; pi + 1 < mCachedSkinPath.size(); ++pi)
                if (!mCachedSkinPath[pi].valid())
                    return false;
        }
        return true;
    }

    bool RigGeometry::refreshBatchEffectiveNodeMask()
    {
        osg::Node::NodeMask mask = getNodeMask();
        bool hasCullCb = (getCullCallback() != nullptr);
        std::size_t ssIdx = 0;
        if (mCachedSkinHasSkeletonIndex)
        {
            if (mCachedSkinSkeletonIndex + 1 > mCachedSkinPath.size())
                return false;
            for (std::size_t pi = mCachedSkinSkeletonIndex + 1; pi + 1 < mCachedSkinPath.size(); ++pi)
            {
                osg::ref_ptr<const osg::Node> anc;
                if (!mCachedSkinPath[pi].lock(anc))
                    return false;
                mask &= anc->getNodeMask();
                if (anc->getCullCallback() != nullptr)
                    hasCullCb = true;
                if (const osg::StateSet* ss = anc->getStateSet())
                {
                    if (ssIdx >= mBatchAncestorStateSets.size() || mBatchAncestorStateSets[ssIdx].get() != ss
                        || ss->requiresUpdateTraversal() || ss->requiresEventTraversal())
                    {
                        mCachedSkinValid = false;
                        return false;
                    }
                    ++ssIdx;
                }
            }
        }
        if (ssIdx != mBatchAncestorStateSets.size())
        {
            mCachedSkinValid = false;
            return false;
        }
        if (hasCullCb != mBatchHasAncestorCullCallback)
        {
            mBatchHasAncestorCullCallback = hasCullCb;
            mCachedSkinValid = false;
            return false;
        }
        if (const osg::StateSet* ss = getStateSet();
            ss && (ss->requiresUpdateTraversal() || ss->requiresEventTraversal()))
        {
            mCachedSkinValid = false;
            return false;
        }
        mBatchEffectiveNodeMask = mask;
        return true;
    }

    osg::Matrixf RigGeometry::evaluateRigToSkeletonMatrix() const
    {
        if (mRigToSkeletonChain.empty())
            return osg::Matrixf::identity();
        osg::Matrix localToSkel;
        for (const auto& weakTransform : mRigToSkeletonChain)
        {
            osg::ref_ptr<const osg::Transform> transform;
            if (!weakTransform.lock(transform))
                continue;
            const auto* matrix = transform->asMatrixTransform();
            if (!matrix || !matrix->getMatrix().isIdentity())
                transform->computeLocalToWorldMatrix(localToSkel, nullptr);
        }
        return osg::Matrixf(localToSkel);
    }

    osg::Matrixf RigGeometry::evaluateCachedSkinTransform() const
    {
        if (mCachedSkinChain.empty())
            return mCachedSkinNested ? osg::Matrixf::identity() : mData->mTransform;
        osg::Matrix inverse;
        for (const auto& weakTransform : mCachedSkinChain)
        {
            osg::ref_ptr<const osg::Transform> transform;
            if (!weakTransform.lock(transform))
                continue;
            const auto* matrix = transform->asMatrixTransform();
            if (!matrix || !matrix->getMatrix().isIdentity())
                transform->computeWorldToLocalMatrix(inverse, nullptr);
        }
        return mCachedSkinNested ? osg::Matrixf(inverse) : osg::Matrixf(inverse) * mData->mTransform;
    }

    void RigGeometry::updateBounds(osg::NodeVisitor* nv)
    {
        const bool prof = RenderProfiler::enabled();
        const auto start = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};
        if (prof)
            ++RenderProfiler::current().rigBoundsCalls;

        osg::ref_ptr<Skeleton> skel;
        if (!mSkeleton.lock(skel))
        {
            if (!initFromParentSkeleton(nv) || !mSkeleton.lock(skel))
                return;
        }

        const unsigned int traversalNumber = nv->getTraversalNumber();
        const unsigned int poseVersion = skel->getPoseVersion();
        const bool active = skel->getActive();
        if (!active && !mBoundsFirstFrame && mLastBoundsPoseVersion == poseVersion && hasValidSkinTransformCache(*skel))
        {
            if (prof)
                RenderProfiler::current().rigUpdateBoundsMs += RenderProfiler::elapsedMs(start);
            return;
        }
        mBoundsFirstFrame = false;
        mLastBoundsPoseVersion = poseVersion;

        skel->updateBoneMatrices(traversalNumber);

        const auto& path = nv->getNodePath();
        bool cacheValid = mCachedSkinValid && mCachedSkinStructureVersion == skel->getStructureVersion()
            && mCachedSkinPath.size() == path.size();
        if (cacheValid)
        {
            for (std::size_t i = 0; i < path.size(); ++i)
            {
                if (mCachedSkinPath[i].get() != path[i])
                {
                    cacheValid = false;
                    break;
                }
            }
        }
        if (!cacheValid)
            buildSkinTransformCache(path);
        else if (!refreshBatchEffectiveNodeMask())
        {
            buildSkinTransformCache(path);
            skel->bumpStructureVersion();
        }
        mSkinTransform = evaluateCachedSkinTransform();
        mBatchLocalToSkeleton = evaluateRigToSkeletonMatrix();
        mBatchLocalToSkeletonIsIdentity = mBatchLocalToSkeleton.isIdentity();

        osg::BoundingBox box;
        const std::size_t boneCount = mData->mBones.size();
        const BoneInfo* boneInfos = mData->mBones.data();
        const Bone* const* nodes = mNodes.data();
        const bool skinIsIdentity = mSkinTransform.isIdentity();
        for (std::size_t index = 0; index < boneCount; ++index)
        {
            if (nodes[index] == nullptr)
                continue;

            osg::BoundingSpheref bs = boneInfos[index].mBoundSphere;
            if (skinIsIdentity)
                transformBoundingSphere(getBoneMatrix(index), bs);
            else
                transformBoundingSphere(getBoneMatrix(index) * mSkinTransform, bs);
            box.expandBy(bs);
        }

        mTightBoundingBox = box;

        // Hysteresis bounds for active skeletons: pad by 12u so tiny per-frame bone
        // motion doesn't trigger hundreds of dirtyBound() walks up Cell Root every frame.
        bool updateBox = false;
        osg::BoundingBox targetBox = box;
        if (!active)
        {
            updateBox = (box != _boundingBox);
        }
        else if (!_boundingBox.valid() || !box.valid()
            || box.xMin() < _boundingBox.xMin() || box.xMax() > _boundingBox.xMax()
            || box.yMin() < _boundingBox.yMin() || box.yMax() > _boundingBox.yMax()
            || box.zMin() < _boundingBox.zMin() || box.zMax() > _boundingBox.zMax())
        {
            if (box.valid())
            {
                constexpr float kPad = 12.f;
                targetBox.set(box.xMin() - kPad, box.yMin() - kPad, box.zMin() - kPad,
                    box.xMax() + kPad, box.yMax() + kPad, box.zMax() + kPad);
            }
            updateBox = true;
        }
        else if ((_boundingBox.xMax() - _boundingBox.xMin()) > (box.xMax() - box.xMin()) * 2.5f + 48.f
            || (_boundingBox.yMax() - _boundingBox.yMin()) > (box.yMax() - box.yMin()) * 2.5f + 48.f
            || (_boundingBox.zMax() - _boundingBox.zMin()) > (box.zMax() - box.zMin()) * 2.5f + 48.f)
        {
            constexpr float kPad = 12.f;
            targetBox.set(box.xMin() - kPad, box.yMin() - kPad, box.zMin() - kPad,
                box.xMax() + kPad, box.yMax() + kPad, box.zMax() + kPad);
            updateBox = true;
        }

        if (updateBox)
        {
            if (prof)
                ++RenderProfiler::current().rigBoundsUpdated;
            _boundingBox = targetBox;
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

        // Queue recently-visible active rigs for parallel SIMD pre-skinning right
        // before renderingTraversals() so CullVisitor only submits ready VBOs.
        if (mSourceGeometry && mQueuedSkinFrame != traversalNumber
            && (active || mLastSkinnedPoseVersion != poseVersion)
            && mLastCullTraversal + 2 >= traversalNumber)
        {
            mQueuedSkinFrame = traversalNumber;
            queueSkinning();
        }

        if (prof)
            RenderProfiler::current().rigUpdateBoundsMs += RenderProfiler::elapsedMs(start);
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
        if (osg::ref_ptr<Skeleton> skel; mSkeleton.lock(skel))
            skel->bumpStructureVersion();
        mSkinPoses.reset();
        mStreamedView.frameTag = mBatchedStreamFrame = 0;
        mLastSkinnedPoseVersion = 0;
        mLastBoundsPoseVersion = 0;
        mSkeleton = nullptr;
        mNodes.clear();
        mBoneOverrideLookup.clear();
        mCachedSkinValid = false;
        if (!mData)
            mData = std::make_shared<InfluenceData>();

        mData->mBones = std::move(bones);
        if (!mData->mInfluences.empty())
            mData->rebuildFlatInfluences(mData->mNumVertices);
    }

    void RigGeometry::setInfluences(const std::vector<BoneWeights>& influences)
    {
        mSkinPoses.reset();
        mStreamedView.frameTag = mBatchedStreamFrame = 0;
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
        mData->rebuildFlatInfluences(influences.size());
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
            if (mBatchedStreamFrame && mBatchedStreamFrame == nv.getTraversalNumber())
            {
                mLastCullTraversal = nv.getTraversalNumber();
                nv.popFromNodePath();
                return;
            }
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
        if (mStreamedView.frameTag != 0 && mSourceGeometry)
        {
            const osg::Vec3f* vertsPtr = nullptr;
            std::size_t vertCount = 0;
            std::vector<osg::Vec3f> scratch;
            BatchReadGuard guard;
            if (getLastSkinnedRigLocalPositions(vertsPtr, vertCount, scratch, guard))
            {
                func.setVertexArray(static_cast<unsigned int>(vertCount), vertsPtr);
                for (unsigned int i = 0; i < mSourceGeometry->getNumPrimitiveSets(); ++i)
                    if (const osg::PrimitiveSet* ps = mSourceGeometry->getPrimitiveSet(i))
                        ps->accept(func);
                return;
            }
            // A stale stream tag can outlive a recycled batch. Keep the same
            // active/source fallback as a non-streamed intersection query.
        }
        osg::Geometry* geom = getActiveGeometry();
        if ((!geom || !geom->getVertexArray() || geom->getVertexArray()->getNumElements() == 0) && mSourceGeometry)
            geom = mSourceGeometry.get();
        if (geom)
            geom->accept(func);
    }

    osg::Geometry* RigGeometry::getActiveGeometry() const
    {
        return mGeometry[mActiveBuffer].get();
    }

    osg::BoundingBox RigGeometry::computeBoundingBox() const
    {
        if (mTightBoundingBox.valid())
            return mTightBoundingBox;
        if (mSourceGeometry)
            return mSourceGeometry->getBoundingBox();
        return {};
    }

}
