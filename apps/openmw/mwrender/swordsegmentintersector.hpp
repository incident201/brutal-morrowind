#ifndef OPENMW_MWRENDER_SWORDSEGMENTINTERSECTOR_H
#define OPENMW_MWRENDER_SWORDSEGMENTINTERSECTOR_H

// Batched, conservative candidate finder and direct multi-layer hit resolver for
// many world-space line segments in ONE IntersectionVisitor traversal. Each drawable's
// triangles are walked once and tested against every segment whose box can touch them.
//
// Contract:
//   hits()[i].lowerRatio == +infinity : no triangle can be hit by segment i.
//   hits()[i].layers[0..layerCount)   : up to kMaxLayers nearest distinct-owner hits
//     in front-to-back order (exact ratio, world point, normal, object/refnum, part).
//   hits()[i].needsConfirm == true    : more than kMaxLayers distinct owners overlapped
//     segment i or a drawable requested exact single-ray confirmation.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <span>
#include <utility>
#include <vector>

#include <osg/Array>
#include <osg/BoundingBox>
#include <osg/BoundingSphere>
#include <osg/Drawable>
#include <osg/Geometry>
#include <osg/Matrixd>
#include <osg/Node>
#include <osg/PrimitiveSet>
#include <osg/TriangleFunctor>
#include <osg/TriangleIndexFunctor>
#include <osg/Vec3d>
#include <osg/Vec3f>
#include <osgUtil/IntersectionVisitor>

#include <components/esm3/refnum.hpp>

#include "../mwworld/ptr.hpp"

namespace SceneUtil
{
    class RigGeometry;
}

namespace MWPhysics
{
    struct CreatureRig;
}

namespace MWRender
{
    struct SwordSegmentLayerHit
    {
        float ratio = std::numeric_limits<float>::infinity();
        osg::Vec3f position;
        osg::Vec3f normal;
        MWWorld::Ptr object;
        ESM::RefNum refnum;
        int hitPart = -1;
        std::uintptr_t ownerKey = 0;
        bool nonObjectWorld = false;
        const SceneUtil::RigGeometry* animalSkin = nullptr;
        const MWPhysics::CreatureRig* animalRig = nullptr;
        unsigned int primitiveIndex = 0;
        osg::Vec3f localPoint;
    };

    struct SwordSegmentHit
    {
        static constexpr std::size_t kMaxLayers = 4;

        float lowerRatio = std::numeric_limits<float>::infinity();
        std::uint8_t layerCount = 0;
        bool needsConfirm = false;
        std::array<SwordSegmentLayerHit, kMaxLayers> layers{};
    };

    class SwordSegmentIntersector : public osgUtil::Intersector
    {
    public:
        struct RefnumSpan
        {
            unsigned int endVertex = 0; // exclusive; 0 means unbounded (matches any vertex)
            ESM::RefNum refnum;
            bool ignored = false;
        };

        struct DrawableClassification
        {
            bool skip = false;
            bool needsConfirm = false;
            bool nonObjectWorld = false;
            bool wallOnly = false;
            int hitPart = -1;
            std::uintptr_t ownerKey = 0;
            MWWorld::Ptr object;
            ESM::RefNum singleRefnum;
            const SceneUtil::RigGeometry* animalSkin = nullptr;
            const MWPhysics::CreatureRig* animalRig = nullptr;
            std::vector<RefnumSpan> refnumSpans;
        };

        using DrawableClassifier = std::function<DrawableClassification(osgUtil::IntersectionVisitor&, osg::Drawable*)>;

        struct Stats
        {
            std::size_t drawables = 0; // drawables whose triangles were walked
            std::size_t culledDrawables = 0; // rejected by local bounding box
            std::size_t skippedDrawables = 0; // rejected by classifier before triangle walk
            std::size_t triangles = 0; // triangles delivered by the functor
            std::size_t worldTriangles = 0; // passed local cull, transformed to world
            std::size_t segmentTests = 0; // exact segment-triangle tests performed
            std::size_t candidateUpdates = 0; // nearest ratio improvements
        };

        static std::uintptr_t refnumOwnerKey(const ESM::RefNum& refnum) noexcept
        {
            const std::uint64_t lo = static_cast<std::uint64_t>(refnum.mIndex);
            const std::uint64_t hi = static_cast<std::uint64_t>(static_cast<std::uint32_t>(refnum.mContentFile));
            return static_cast<std::uintptr_t>((1ull << 62) | ((hi & 0x3FFFFFFFull) << 32) | lo);
        }

        SwordSegmentIntersector(std::span<const std::pair<osg::Vec3f, osg::Vec3f>> segments,
            std::span<const unsigned> buckets, DrawableClassifier classifier = {},
            std::span<const std::uint8_t> segmentCombatOnly = {})
            : osgUtil::Intersector(MODEL, NO_LIMIT)
            , mShared(std::make_shared<Shared>())
        {
            Shared& shared = *mShared;
            shared.classifier = std::move(classifier);
            const std::size_t count = segments.size();
            const bool hasCombatFlags = segmentCombatOnly.size() == count;
            shared.segments.resize(count);
            shared.hits.resize(count);
            for (std::size_t i = 0; i < count; ++i)
            {
                Segment& segment = shared.segments[i];
                segment.start = osg::Vec3d(segments[i].first);
                const osg::Vec3d end(segments[i].second);
                osg::Vec3d direction = end - segment.start;
                const double length = direction.length();
                if (!std::isfinite(length) || length < 1e-6)
                    continue; // Degenerate: the original ray cannot hit anything either.
                segment.direction = direction / length;
                segment.length = length;
                segment.invLength = 1.0 / length;
                segment.distanceEps = 1e-4 * length + 1e-3;
                segment.combatOnly = hasCombatFlags && segmentCombatOnly[i] != 0;
                segment.valid = true;
                segment.box.expandBy(segment.start);
                segment.box.expandBy(end);
                pad(segment.box, 2.0);
                shared.box.expandBy(segment.box);
                if (!segment.combatOnly)
                    shared.wallBox.expandBy(segment.box);
            }

            // Group segments by caller bucket id (e.g. interpolation step), with non-combatOnly
            // (wall-eligible) segments placed first in each bucket so static scenery skips
            // combatOnly segments in O(1).
            std::vector<std::size_t> order(count);
            std::iota(order.begin(), order.end(), std::size_t(0));
            const bool useBuckets = buckets.size() == count;
            if (useBuckets)
                std::stable_sort(
                    order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return buckets[a] < buckets[b]; });
            auto makeSegBox = [](const osg::BoundingBoxd& b) {
                auto lo = [](double v) {
                    const float f = static_cast<float>(v);
                    return f - std::max(0.25f, std::abs(f) * 1e-5f);
                };
                auto hi = [](double v) {
                    const float f = static_cast<float>(v);
                    return f + std::max(0.25f, std::abs(f) * 1e-5f);
                };
                return SegBox{ lo(b._min.x()), hi(b._max.x()), lo(b._min.y()), hi(b._max.y()), lo(b._min.z()),
                    hi(b._max.z()) };
            };
            shared.order.reserve(count);
            shared.orderedBoxes.reserve(count);
            for (std::size_t k = 0; k < count;)
            {
                Bucket bucket;
                bucket.begin = shared.order.size();
                std::size_t m = k;
                for (; m < count && (!useBuckets || buckets[order[m]] == buckets[order[k]]); ++m)
                {
                    const Segment& segment = shared.segments[order[m]];
                    if (!segment.valid || segment.combatOnly)
                        continue;
                    shared.order.push_back(order[m]);
                    shared.orderedBoxes.push_back(makeSegBox(segment.box));
                    bucket.wallBox.expandBy(segment.box);
                    bucket.box.expandBy(segment.box);
                }
                bucket.wallEnd = shared.order.size();
                for (std::size_t j = k; j < m; ++j)
                {
                    const Segment& segment = shared.segments[order[j]];
                    if (!segment.valid || !segment.combatOnly)
                        continue;
                    shared.order.push_back(order[j]);
                    shared.orderedBoxes.push_back(makeSegBox(segment.box));
                    bucket.box.expandBy(segment.box);
                }
                bucket.end = shared.order.size();
                if (bucket.end > bucket.begin)
                    shared.buckets.push_back(bucket);
                k = m;
            }
            mLocalBox = shared.box; // root frame is world (no model matrix)
            mLocalValid = shared.box.valid();
        }

        ~SwordSegmentIntersector() override = default;

        std::vector<float> ratios() const
        {
            std::vector<float> out(mShared->hits.size());
            for (std::size_t i = 0; i < out.size(); ++i)
                out[i] = mShared->hits[i].lowerRatio;
            return out;
        }
        const std::vector<SwordSegmentHit>& hits() const { return mShared->hits; }
        std::vector<SwordSegmentHit> takeHits() { return std::move(mShared->hits); }
        const Stats& stats() const { return mShared->stats; }

        Intersector* clone(osgUtil::IntersectionVisitor& iv) override
        {
            osg::Matrixd localToWorld;
            if (const osg::RefMatrix* model = iv.getModelMatrix())
                localToWorld = *model;
            return new SwordSegmentIntersector(mShared, localToWorld);
        }

        bool enter(const osg::Node& node) override
        {
            if (!mShared->box.valid())
                return false;
            if (!mLocalValid || !node.isCullingActive())
                return true;
            const osg::BoundingSphere& sphere = node.getBound();
            if (!sphere.valid())
                return true;
            const osg::Vec3d center(sphere.center());
            double distance2 = 0.0;
            for (int axis = 0; axis < 3; ++axis)
            {
                const double c = center[axis];
                if (c < mLocalBox._min[axis])
                    distance2 += (mLocalBox._min[axis] - c) * (mLocalBox._min[axis] - c);
                else if (c > mLocalBox._max[axis])
                    distance2 += (c - mLocalBox._max[axis]) * (c - mLocalBox._max[axis]);
            }
            const double radius = double(sphere.radius()) * (1.0 + 1e-5) + 1e-3;
            return distance2 <= radius * radius;
        }

        void leave() override {}

        void intersect(osgUtil::IntersectionVisitor& iv, osg::Drawable* drawable) override
        {
            if (!drawable || mShared->buckets.empty())
                return;
            Stats& stats = mShared->stats;
            if (mLocalValid)
            {
                const osg::BoundingBox& bounds = drawable->getBoundingBox();
                if (bounds.valid())
                {
                    if (double(bounds._max.x()) < mLocalBox._min.x() || double(bounds._min.x()) > mLocalBox._max.x()
                        || double(bounds._max.y()) < mLocalBox._min.y() || double(bounds._min.y()) > mLocalBox._max.y()
                        || double(bounds._max.z()) < mLocalBox._min.z() || double(bounds._min.z()) > mLocalBox._max.z())
                    {
                        ++stats.culledDrawables;
                        return;
                    }
                }
            }
            if (iv.getDoDummyTraversal())
                return;
            if (mShared->classifier)
            {
                mCurrentDrawable = mShared->classifier(iv, drawable);
                if (mCurrentDrawable.skip || (mCurrentDrawable.wallOnly && !mShared->wallBox.valid()))
                {
                    ++stats.skippedDrawables;
                    return;
                }
            }
            else
            {
                mCurrentDrawable = {};
                mCurrentDrawable.needsConfirm = true;
                mCurrentDrawable.ownerKey = reinterpret_cast<std::uintptr_t>(drawable);
            }
            ++stats.drawables;
            if (const auto* geom = drawable->asGeometry())
            {
                if (const auto* verts = dynamic_cast<const osg::Vec3Array*>(geom->getVertexArray());
                    verts && !verts->empty())
                {
                    osg::TriangleIndexFunctor<IndexedTriangleSink> functor;
                    functor.self = this;
                    functor.verts = verts->asVector().data();
                    functor.vertCount = verts->size();
                    drawable->accept(functor);
                    return;
                }
            }
            IndexedPrimitiveFunctor primFunctor(this);
            if (drawable->supports(static_cast<const osg::PrimitiveFunctor&>(primFunctor)))
            {
                drawable->accept(primFunctor);
                if (!primFunctor.unsupportedVertexArray)
                    return;
            }
            if (!mCurrentDrawable.refnumSpans.empty())
            {
                mCurrentDrawable.needsConfirm = true;
                mCurrentDrawable.refnumSpans.clear();
            }
            osg::TriangleFunctor<TriangleSink> functor;
            functor.self = this;
            drawable->accept(functor);
        }

        void reset() override
        {
            osgUtil::Intersector::reset();
            for (auto& h : mShared->hits)
                h = SwordSegmentHit{};
            mShared->stats = Stats{};
        }

        bool containsIntersections() override { return mShared->stats.candidateUpdates != 0; }

    private:
        struct Segment
        {
            osg::Vec3d start;
            osg::Vec3d direction; // unit
            double length = 0.0;
            double invLength = 0.0;
            double distanceEps = 1e-3;
            osg::BoundingBoxd box;
            bool combatOnly = false;
            bool valid = false;
        };

        struct SegBox
        {
            float minX, maxX, minY, maxY, minZ, maxZ;
        };

        struct Bucket
        {
            osg::BoundingBoxd box;
            osg::BoundingBoxd wallBox;
            std::size_t begin = 0, wallEnd = 0, end = 0; // ranges into Shared::order
        };

        struct Shared
        {
            DrawableClassifier classifier;
            std::vector<Segment> segments;
            std::vector<std::size_t> order; // valid segment indices grouped by bucket
            std::vector<SegBox> orderedBoxes; // compact contiguous float AABBs parallel to order
            std::vector<Bucket> buckets;
            osg::BoundingBoxd box; // overall world box
            osg::BoundingBoxd wallBox; // world box of non-combatOnly segments
            std::vector<SwordSegmentHit> hits;
            Stats stats;
        };

        struct IndexedTriangleSink
        {
            SwordSegmentIntersector* self = nullptr;
            const osg::Vec3f* verts = nullptr;
            std::size_t vertCount = 0;
            unsigned int primitiveIndex = 0;
            void operator()(unsigned int i0, unsigned int i1, unsigned int i2)
            {
                const unsigned int prim = primitiveIndex++;
                if (i0 < vertCount && i1 < vertCount && i2 < vertCount)
                    self->triangle(verts[i0], verts[i1], verts[i2], i0, prim);
            }
        };

        // Preserves vertex indices across osg::Drawable::accept(osg::PrimitiveFunctor&)
        // (such as SceneUtil::StaticBatchDrawable), allowing RefnumSpan resolution without
        // falling back to needsConfirm single-ray re-confirmation.
        struct IndexedPrimitiveFunctor final : osg::PrimitiveFunctor
        {
            SwordSegmentIntersector* self = nullptr;
            const osg::Vec3f* vertsF = nullptr;
            const osg::Vec3d* vertsD = nullptr;
            std::size_t vertCount = 0;
            unsigned int primitiveIndex = 0;
            bool unsupportedVertexArray = false;

            explicit IndexedPrimitiveFunctor(SwordSegmentIntersector* s)
                : self(s)
            {
            }

            void setVertexArray(unsigned int, const osg::Vec2*) override
            {
                vertsF = nullptr;
                vertsD = nullptr;
                vertCount = 0;
                unsupportedVertexArray = true;
            }
            void setVertexArray(unsigned int count, const osg::Vec3* vertices) override
            {
                vertsF = vertices;
                vertsD = nullptr;
                vertCount = vertices ? count : 0;
            }
            void setVertexArray(unsigned int, const osg::Vec4*) override
            {
                vertsF = nullptr;
                vertsD = nullptr;
                vertCount = 0;
                unsupportedVertexArray = true;
            }
            void setVertexArray(unsigned int, const osg::Vec2d*) override
            {
                vertsF = nullptr;
                vertsD = nullptr;
                vertCount = 0;
                unsupportedVertexArray = true;
            }
            void setVertexArray(unsigned int count, const osg::Vec3d* vertices) override
            {
                vertsF = nullptr;
                vertsD = vertices;
                vertCount = vertices ? count : 0;
            }
            void setVertexArray(unsigned int, const osg::Vec4d*) override
            {
                vertsF = nullptr;
                vertsD = nullptr;
                vertCount = 0;
                unsupportedVertexArray = true;
            }

            void emitTriangle(unsigned int i0, unsigned int i1, unsigned int i2)
            {
                const unsigned int prim = primitiveIndex++;
                if (i0 >= vertCount || i1 >= vertCount || i2 >= vertCount)
                    return;
                if (vertsF)
                    self->triangle(vertsF[i0], vertsF[i1], vertsF[i2], i0, prim);
                else if (vertsD)
                    self->triangle(osg::Vec3f(vertsD[i0]), osg::Vec3f(vertsD[i1]), osg::Vec3f(vertsD[i2]), i0, prim);
            }

            template <class IndexAt>
            void dispatchMode(GLenum mode, GLsizei count, IndexAt&& indexAt)
            {
                if ((!vertsF && !vertsD) || count < 3)
                    return;
                switch (mode)
                {
                    case GL_TRIANGLES:
                        for (GLsizei i = 2; i < count; i += 3)
                            emitTriangle(indexAt(i - 2), indexAt(i - 1), indexAt(i));
                        break;
                    case GL_TRIANGLE_STRIP:
                        for (GLsizei i = 2; i < count; ++i)
                        {
                            if (i & 1)
                                emitTriangle(indexAt(i - 2), indexAt(i), indexAt(i - 1));
                            else
                                emitTriangle(indexAt(i - 2), indexAt(i - 1), indexAt(i));
                        }
                        break;
                    case GL_TRIANGLE_FAN:
                    case GL_POLYGON:
                    {
                        const unsigned int i0 = indexAt(0);
                        for (GLsizei i = 2; i < count; ++i)
                            emitTriangle(i0, indexAt(i - 1), indexAt(i));
                        break;
                    }
                    case GL_QUADS:
                        for (GLsizei i = 3; i < count; i += 4)
                        {
                            const unsigned int a = indexAt(i - 3);
                            const unsigned int b = indexAt(i - 2);
                            const unsigned int c = indexAt(i - 1);
                            const unsigned int d = indexAt(i);
                            emitTriangle(a, b, c);
                            emitTriangle(a, c, d);
                        }
                        break;
                    case GL_QUAD_STRIP:
                        for (GLsizei i = 3; i < count; i += 2)
                        {
                            const unsigned int a = indexAt(i - 3);
                            const unsigned int b = indexAt(i - 2);
                            const unsigned int c = indexAt(i - 1);
                            const unsigned int d = indexAt(i);
                            emitTriangle(a, b, c);
                            emitTriangle(b, d, c);
                        }
                        break;
                    default:
                        break;
                }
            }

            void drawArrays(GLenum mode, GLint first, GLsizei count) override
            {
                if (first < 0 || count < 3)
                    return;
                dispatchMode(mode, count, [first](GLsizei k) { return static_cast<unsigned int>(first + k); });
            }
            void drawElements(GLenum mode, GLsizei count, const GLubyte* indices) override
            {
                if (!indices || count < 3)
                    return;
                dispatchMode(mode, count, [indices](GLsizei k) { return static_cast<unsigned int>(indices[k]); });
            }
            void drawElements(GLenum mode, GLsizei count, const GLushort* indices) override
            {
                if (!indices || count < 3)
                    return;
                dispatchMode(mode, count, [indices](GLsizei k) { return static_cast<unsigned int>(indices[k]); });
            }
            void drawElements(GLenum mode, GLsizei count, const GLuint* indices) override
            {
                if (!indices || count < 3)
                    return;
                dispatchMode(mode, count, [indices](GLsizei k) { return static_cast<unsigned int>(indices[k]); });
            }
        };

        struct TriangleSink
        {
            SwordSegmentIntersector* self = nullptr;
            unsigned int primitiveIndex = 0;
            void operator()(const osg::Vec3& a, const osg::Vec3& b, const osg::Vec3& c, bool /*temp*/ = false)
            {
                self->triangle(a, b, c, 0u, primitiveIndex++);
            }
        };

        SwordSegmentIntersector(const std::shared_ptr<Shared>& shared, const osg::Matrixd& localToWorld)
            : osgUtil::Intersector(MODEL, NO_LIMIT)
            , mShared(shared)
            , mLocalToWorld(localToWorld)
            , mIdentity(localToWorld.isIdentity())
        {
            osg::Matrixd worldToLocal;
            mLocalValid = shared->box.valid() && worldToLocal.invert(localToWorld);
            if (mLocalValid)
            {
                // Conservative local box: 8 transformed corners of the padded world box.
                for (unsigned int i = 0; i < 8; ++i)
                    mLocalBox.expandBy(shared->box.corner(i) * worldToLocal);
                pad(mLocalBox, 2.0);
                mLocalValid = mLocalBox.valid() && std::isfinite(mLocalBox.radius());
            }
        }

        static void pad(osg::BoundingBoxd& box, double scale = 1.0)
        {
            if (!box.valid())
                return;
            const double extent = (box._max - box._min).length();
            const double margin = (1e-3 + 1e-5 * extent) * scale;
            box._min -= osg::Vec3d(margin, margin, margin);
            box._max += osg::Vec3d(margin, margin, margin);
        }

        static bool boxOverlaps(double minX, double maxX, double minY, double maxY, double minZ, double maxZ,
            const osg::BoundingBoxd& box)
        {
            return maxX >= box._min.x() && minX <= box._max.x() && maxY >= box._min.y() && minY <= box._max.y()
                && maxZ >= box._min.z() && minZ <= box._max.z();
        }

        void triangle(
            const osg::Vec3& a, const osg::Vec3& b, const osg::Vec3& c, unsigned int vertexIndex0, unsigned int primIndex)
        {
            Shared& shared = *mShared;
            ++shared.stats.triangles;
            if (mLocalValid)
            {
                const double lxMin = std::min({ double(a.x()), double(b.x()), double(c.x()) });
                if (lxMin > mLocalBox._max.x())
                    return;
                const double lxMax = std::max({ double(a.x()), double(b.x()), double(c.x()) });
                if (lxMax < mLocalBox._min.x())
                    return;
                const double lyMin = std::min({ double(a.y()), double(b.y()), double(c.y()) });
                if (lyMin > mLocalBox._max.y())
                    return;
                const double lyMax = std::max({ double(a.y()), double(b.y()), double(c.y()) });
                if (lyMax < mLocalBox._min.y())
                    return;
                const double lzMin = std::min({ double(a.z()), double(b.z()), double(c.z()) });
                if (lzMin > mLocalBox._max.z())
                    return;
                const double lzMax = std::max({ double(a.z()), double(b.z()), double(c.z()) });
                if (lzMax < mLocalBox._min.z())
                    return;
            }
            const osg::Vec3d v0 = mIdentity ? osg::Vec3d(a) : osg::Vec3d(a) * mLocalToWorld;
            const osg::Vec3d v1 = mIdentity ? osg::Vec3d(b) : osg::Vec3d(b) * mLocalToWorld;
            const osg::Vec3d v2 = mIdentity ? osg::Vec3d(c) : osg::Vec3d(c) * mLocalToWorld;
            const double wMinX = std::min({ v0.x(), v1.x(), v2.x() });
            const double wMaxX = std::max({ v0.x(), v1.x(), v2.x() });
            const double wMinY = std::min({ v0.y(), v1.y(), v2.y() });
            const double wMaxY = std::max({ v0.y(), v1.y(), v2.y() });
            const double wMinZ = std::min({ v0.z(), v1.z(), v2.z() });
            const double wMaxZ = std::max({ v0.z(), v1.z(), v2.z() });
            if (!std::isfinite(wMinX) || !std::isfinite(wMaxX) || !std::isfinite(wMinY) || !std::isfinite(wMaxY)
                || !std::isfinite(wMinZ) || !std::isfinite(wMaxZ))
                return;
            const bool wallOnly = mCurrentDrawable.wallOnly;
            const osg::BoundingBoxd& overallBox = wallOnly ? shared.wallBox : shared.box;
            if (!boxOverlaps(wMinX, wMaxX, wMinY, wMaxY, wMinZ, wMaxZ, overallBox))
                return;
            const osg::Vec3d e1 = v1 - v0, e2 = v2 - v0;
            const osg::Vec3d cross = e1 ^ e2;
            const double crossLen2 = cross.length2();
            if (!(crossLen2 > 0.0) || !std::isfinite(crossLen2))
                return; // Degenerate triangle: no face for the original ray to hit.

            // Resolve per-triangle RefnumMarker span once before testing segments.
            std::uintptr_t triOwnerKey = mCurrentDrawable.ownerKey;
            ESM::RefNum triRefnum = mCurrentDrawable.singleRefnum;
            if (!mCurrentDrawable.refnumSpans.empty())
            {
                const auto& spans = mCurrentDrawable.refnumSpans;
                auto it = std::upper_bound(spans.begin(), spans.end(), vertexIndex0,
                    [](unsigned int v, const RefnumSpan& span) {
                        return span.endVertex == 0u || v < span.endVertex;
                    });
                if (it != spans.end())
                {
                    if (it->ignored)
                    {
                        if (!mCurrentDrawable.nonObjectWorld)
                            return;
                        triOwnerKey = 2u;
                        triRefnum = ESM::RefNum{};
                    }
                    else
                    {
                        triRefnum = it->refnum;
                        triOwnerKey = refnumOwnerKey(triRefnum);
                    }
                }
                else if (!mCurrentDrawable.nonObjectWorld)
                {
                    return;
                }
                else
                {
                    triOwnerKey = 2u;
                }
            }

            ++shared.stats.worldTriangles;
            const float fMinX = static_cast<float>(wMinX);
            const float fMaxX = static_cast<float>(wMaxX);
            const float fMinY = static_cast<float>(wMinY);
            const float fMaxY = static_cast<float>(wMaxY);
            const float fMinZ = static_cast<float>(wMinZ);
            const float fMaxZ = static_cast<float>(wMaxZ);
            const SegBox* boxes = shared.orderedBoxes.data();
            const std::size_t* orderPtr = shared.order.data();
            bool normalReady = false;
            osg::Vec3f triNormal;
            for (const Bucket& bucket : shared.buckets)
            {
                const std::size_t endK = wallOnly ? bucket.wallEnd : bucket.end;
                if (endK <= bucket.begin)
                    continue;
                const osg::BoundingBoxd& bBox = wallOnly ? bucket.wallBox : bucket.box;
                if (!boxOverlaps(wMinX, wMaxX, wMinY, wMaxY, wMinZ, wMaxZ, bBox))
                    continue;
                for (std::size_t k = bucket.begin; k < endK; ++k)
                {
                    const SegBox& sb = boxes[k];
                    if (fMaxX < sb.minX || fMinX > sb.maxX || fMaxY < sb.minY || fMinY > sb.maxY || fMaxZ < sb.minZ
                        || fMinZ > sb.maxZ)
                        continue;
                    const std::size_t index = orderPtr[k];
                    const Segment& segment = shared.segments[index];
                    ++shared.stats.segmentTests;
                    double lowerRatio = 0.0;
                    double exactRatio = 0.0;
                    double baryU = 0.0;
                    double baryV = 0.0;
                    bool exactInside = false;
                    if (!candidate(segment, v0, e1, e2, lowerRatio, exactRatio, baryU, baryV, exactInside))
                        continue;

                    SwordSegmentHit& hit = shared.hits[index];
                    // Never admit conservative epsilon-band hits (outside exact triangle/segment bounds)
                    // directly as confirmed layer hits; route them through exact confirmation instead.
                    if (mCurrentDrawable.needsConfirm || !exactInside)
                        hit.needsConfirm = true;

                    const float lowerF = static_cast<float>(lowerRatio);
                    const float exactF = static_cast<float>(exactRatio);
                    if (lowerF < hit.lowerRatio)
                    {
                        hit.lowerRatio = lowerF;
                        ++shared.stats.candidateUpdates;
                    }
                    if (hit.needsConfirm)
                        continue;

                    // Find existing layer for triOwnerKey or insert sorted by exactF.
                    std::size_t slot = hit.layerCount;
                    for (std::size_t li = 0; li < hit.layerCount; ++li)
                    {
                        if (hit.layers[li].ownerKey == triOwnerKey)
                        {
                            slot = li;
                            break;
                        }
                    }

                    bool writeSlot = false;
                    if (slot < hit.layerCount)
                    {
                        if (exactF < hit.layers[slot].ratio)
                            writeSlot = true;
                    }
                    else if (hit.layerCount < SwordSegmentHit::kMaxLayers)
                    {
                        slot = hit.layerCount++;
                        writeSlot = true;
                    }
                    else
                    {
                        // More than kMaxLayers distinct owners intersected this single segment:
                        // mark for exact confirmation raycast.
                        hit.needsConfirm = true;
                        continue;
                    }

                    if (writeSlot)
                    {
                        if (!normalReady)
                        {
                            const double invLen = 1.0 / std::sqrt(crossLen2);
                            triNormal.set(static_cast<float>(cross.x() * invLen),
                                static_cast<float>(cross.y() * invLen), static_cast<float>(cross.z() * invLen));
                            normalReady = true;
                        }
                        SwordSegmentLayerHit& layer = hit.layers[slot];
                        layer.ratio = exactF;
                        layer.position = osg::Vec3f(segment.start + segment.direction * (exactRatio * segment.length));
                        layer.normal = triNormal;
                        layer.object = mCurrentDrawable.object;
                        layer.refnum = triRefnum;
                        layer.hitPart = mCurrentDrawable.hitPart;
                        layer.ownerKey = triOwnerKey;
                        layer.nonObjectWorld = mCurrentDrawable.nonObjectWorld;
                        layer.animalSkin = mCurrentDrawable.animalSkin;
                        layer.animalRig = mCurrentDrawable.animalRig;
                        layer.primitiveIndex = primIndex;
                        if (mCurrentDrawable.animalSkin)
                        {
                            const float u = static_cast<float>(std::clamp(baryU, 0.0, 1.0));
                            const float v = static_cast<float>(std::clamp(baryV, 0.0, 1.0));
                            const float w = std::max(0.f, 1.f - u - v);
                            layer.localPoint = a * w + b * u + c * v;
                        }
                        while (slot > 0 && hit.layers[slot].ratio < hit.layers[slot - 1].ratio)
                        {
                            std::swap(hit.layers[slot], hit.layers[slot - 1]);
                            --slot;
                        }
                    }
                }
            }
        }

        // Generous Moller-Trumbore, both windings. Returns lower-bound, exact ratios, barycentrics,
        // and whether the intersection lies strictly inside exact triangle and segment bounds.
        static bool candidate(const Segment& segment, const osg::Vec3d& v0, const osg::Vec3d& e1, const osg::Vec3d& e2,
            double& lowerRatio, double& exactRatio, double& outU, double& outV, bool& exactInside)
        {
            constexpr double barycentricEps = 1e-4;
            const osg::Vec3d p = segment.direction ^ e2;
            const double det = e1 * p;
            if (!(std::abs(det) > 0.0) || !std::isfinite(det))
                return false; // Exactly parallel: LineSegmentIntersector rejects too.
            const double inverse = 1.0 / det;
            const osg::Vec3d t = segment.start - v0;
            const double u = (t * p) * inverse;
            if (!(u >= -barycentricEps && u <= 1.0 + barycentricEps))
                return false;
            const osg::Vec3d q = t ^ e1;
            const double v = (segment.direction * q) * inverse;
            if (!(v >= -barycentricEps && u + v <= 1.0 + barycentricEps))
                return false;
            const double distance = (e2 * q) * inverse;
            if (!(distance >= -segment.distanceEps && distance <= segment.length + segment.distanceEps))
                return false;
            lowerRatio = std::clamp((distance - segment.distanceEps) * segment.invLength, 0.0, 1.0);
            exactRatio = std::clamp(distance * segment.invLength, 0.0, 1.0);
            outU = u;
            outV = v;
            exactInside = (u >= 0.0 && v >= 0.0 && u + v <= 1.0)
                && (distance >= 0.0 && distance <= segment.length);
            return true;
        }

        std::shared_ptr<Shared> mShared;
        osg::Matrixd mLocalToWorld;
        bool mIdentity = true;
        osg::BoundingBoxd mLocalBox;
        bool mLocalValid = false;
        DrawableClassification mCurrentDrawable;
    };
}

#endif
