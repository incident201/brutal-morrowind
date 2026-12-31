#include "liquidcoating.hpp"

#include <algorithm>
#include <limits>

#include <osg/NodeVisitor>
#include <osg/TriangleIndexFunctor>
#include <osg/observer_ptr>

#include <components/sceneutil/batchmaterial.hpp>
#include <components/sceneutil/decalprojector.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/riggeometry.hpp>

#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        using namespace Liquid;
        using Projector = SceneUtil::DecalProjector;

        struct Face
        {
            unsigned part;
            std::array<unsigned, 3> index;
            std::array<Vec, 3> uvw;
            float distance, facing;
        };

        // Barycentric locations of the impact and low points of the film.
        // Selection is done only once, in the coordinates of the impact pose.
        struct Anchor
        {
            unsigned triangle = 0;
            Vec weights;
            float distance = std::numeric_limits<float>::max();

            void consider(const Vec& target, const std::array<Vec, 3>& p, unsigned triangleIndex)
            {
                const Vec w = Projector::closestWeights(target, p[0], p[1], p[2]);
                const Vec delta = p[0] * w.x() + p[1] * w.y() + p[2] * w.z() - target;
                if (delta.length2() < distance)
                {
                    triangle = triangleIndex;
                    distance = delta.length2();
                    weights = w;
                }
            }
        };

        struct Part
        {
            osg::observer_ptr<osg::Drawable> drawable;
            osg::observer_ptr<const osg::Geometry> source;
            std::uintptr_t branch;
            unsigned first = 0, count = 0;
            bool seen = false;
        };

        struct Collector
        {
            const osg::Vec3Array* positions;
            const osg::Vec3Array* normals;
            osg::Matrixd toWorld;
            Vec side, down;
            Hit hit;
            float width;
            unsigned part;
            std::vector<Face>* faces;
            bool accepted = false;

            void operator()(unsigned a, unsigned b, unsigned c)
            {
                if (std::max({ a, b, c }) >= positions->size())
                    return;
                const auto map = [&](unsigned i) {
                    const Vec p = (osg::Vec3d((*positions)[i]) * toWorld - osg::Vec3d(hit.point)) / width;
                    return Vec(p * side, p * down, p * hit.normal);
                };
                Face f{ part, { a, b, c }, { map(a), map(b), map(c) }, 0, 0 };
                const auto& p = f.uvw;
                constexpr std::array<float, 3> lower{ -1.2f, -1.2f, -.82f }, upper{ 1.2f, 1.83f, .56f };
                for (int i = 0; i < 3; ++i)
                    if (std::min({ p[0][i], p[1][i], p[2][i] }) > upper[i]
                        || std::max({ p[0][i], p[1][i], p[2][i] }) < lower[i])
                        return;
                Vec n;
                if (normals && normals->size() == positions->size())
                {
                    n = osg::Matrixd::transform3x3((*normals)[a] + (*normals)[b] + (*normals)[c], toWorld);
                    n.normalize();
                    f.facing = n * hit.normal;
                }
                else
                {
                    n = (p[1] - p[0]) ^ (p[2] - p[0]);
                    n.normalize();
                    f.facing = n.z();
                }
                if (f.facing < -.35f)
                    return;
                Anchor nearest;
                nearest.consider({ 0, .21f, 0 }, p, 0);
                if (nearest.distance > 2.7f)
                    return;
                f.distance = nearest.distance + .12f * (1 - f.facing);
                // Keep the near faces, independent of the order of body
                // parts in the model. Never grow the heap beyond the budget.
                const auto closer = [](const Face& x, const Face& y) { return x.distance < y.distance; };
                if (faces->size() == Limits::filmFaces)
                {
                    if (f.distance >= faces->front().distance)
                        return;
                    std::pop_heap(faces->begin(), faces->end(), closer);
                    faces->back() = f;
                }
                else
                    faces->push_back(f);
                std::push_heap(faces->begin(), faces->end(), closer);
                accepted = true;
            }
        };

        class SkinFilm final : public FilmBinding, private osg::NodeVisitor
        {
            osg::observer_ptr<osg::Node> mOwner;
            Hit mHit;
            float mWidth;
            Vec mSide, mDown;
            std::array<Part, 24> mParts;
            unsigned mCount = 0, mNodes = 0, mRemaining = 0;
            bool mBinding = true, mCentred = false;
            std::vector<Face> mFaces;
            std::vector<FilmVertex> mVertices;
            std::vector<std::uint16_t> mIndices, mSlots;
            Anchor mCentre;
            std::array<Anchor, Limits::outlets> mTips;
            FilmPose mPose;

            void apply(osg::Node& node) override
            {
                if (mNodes++ < 1536)
                    traverse(node);
            }

            void apply(osg::Drawable& drawable) override
            {
                if (mNodes++ >= 1536)
                    return;
                // The same mesh can be instanced on both arms. Distinguish
                // occurrences by the path, without retaining parent nodes.
                std::uintptr_t branch = 0;
                for (const auto* node : getNodePath())
                    branch = (branch * 1000003u) ^ reinterpret_cast<std::uintptr_t>(node);
                Part* part = nullptr;
                if (mBinding)
                {
                    if (mCount == mParts.size())
                        return;
                }
                else
                {
                    auto parts = std::span(mParts).first(mCount);
                    const auto found = std::ranges::find_if(parts, [&](const Part& p) {
                        return p.count && !p.seen && p.branch == branch && p.drawable.get() == &drawable;
                    });
                    if (found == parts.end())
                        return;
                    part = &*found;
                    part->seen = true;
                }
                const auto matrix = SceneUtil::computeLocalToWorldUnmasked(getNodePath());
                if (mBinding)
                {
                    const auto bounds
                        = SceneUtil::BatchStateUtil::transformBoundingBox(drawable.getBoundingBox(), matrix);
                    if (bounds.valid() && (bounds.center() - mHit.point).length() > bounds.radius() + mWidth * 1.9f)
                        return;
                }
                auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(&drawable);
                auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable);
                const auto* source = rig ? rig->getSourceGeometry().get()
                    : morph              ? morph->getLastMorphedGeometry()
                                         : drawable.asGeometry();
                if (!source || (!mBinding && !morph && part->source.get() != source))
                    return;
                const auto* positions = dynamic_cast<const osg::Vec3Array*>(source->getVertexArray());
                const auto* normals = dynamic_cast<const osg::Vec3Array*>(source->getNormalArray());
                if (!positions || positions->empty() || positions->size() > mRemaining)
                    return;
                mRemaining -= positions->size();
                std::optional<SceneUtil::RigGeometry::EvaluatedSkin> skin;
                if (rig)
                {
                    skin = rig->evaluateCurrentSkin(this);
                    if (!skin || !skin->positions)
                        return;
                    positions = skin->positions;
                    normals = skin->normals;
                }
                if (mBinding)
                {
                    if (source->getNumPrimitiveSets() > 64)
                        return;
                    unsigned capacity = 49152;
                    for (const auto& set : source->getPrimitiveSetList())
                    {
                        if (set->getNumIndices() > capacity)
                            return;
                        capacity -= set->getNumIndices();
                    }
                    osg::TriangleIndexFunctor<Collector> collector;
                    static_cast<Collector&>(collector)
                        = { positions, normals, matrix, mSide, mDown, mHit, mWidth, mCount, &mFaces };
                    source->accept(collector);
                    // Ignore nearby but entirely dry parts. A multipart outfit
                    // can otherwise exhaust the budget before reaching the hit.
                    if (collector.accepted)
                        mParts[mCount++] = { &drawable, source, branch };
                    return;
                }
                const bool smooth = normals && normals->size() == positions->size();
                constexpr auto unused = std::numeric_limits<std::uint16_t>::max();
                mSlots.assign(positions->size(), unused);
                for (unsigned i = part->first; i < part->first + part->count; ++i)
                {
                    const auto& f = mFaces[i];
                    if (std::ranges::max(f.index) >= positions->size())
                        continue;
                    // Textile seams and mirrored parts keep their own normals.
                    // Interior vertices are transformed and uploaded only once.
                    for (int j = 0; j < 3; ++j)
                    {
                        const unsigned k = f.index[j];
                        auto& slot = mSlots[k];
                        if (slot == unused)
                        {
                            slot = static_cast<std::uint16_t>(mVertices.size());
                            Vec n;
                            if (smooth)
                                n = osg::Matrixd::transform3x3((*normals)[k], matrix);
                            if (n.normalize() < 1.e-5f)
                            {
                                n = osg::Matrixd::transform3x3(((*positions)[f.index[1]] - (*positions)[f.index[0]])
                                        ^ ((*positions)[f.index[2]] - (*positions)[f.index[0]]),
                                    matrix);
                                if (n.normalize() < 1.e-5f)
                                    n = mHit.normal;
                            }
                            mVertices.push_back({ osg::Vec3d((*positions)[k]) * matrix, n, f.uvw[j] });
                        }
                        mIndices.push_back(slot);
                    }
                    const auto& a = mVertices[mSlots[f.index[0]]];
                    const auto& b = mVertices[mSlots[f.index[1]]];
                    const auto& c = mVertices[mSlots[f.index[2]]];
                    const auto point = [&](const Vec& w) {
                        return a.position + (b.position - a.position) * w.y() + (c.position - a.position) * w.z();
                    };
                    if (mCentre.triangle == i)
                    {
                        mCentred = true;
                        mPose.centre = point(mCentre.weights);
                    }
                    for (unsigned j = 0; j < mTips.size(); ++j)
                    {
                        const auto& anchor = mTips[j];
                        if (anchor.triangle != i)
                            continue;
                        const auto& w = anchor.weights;
                        Vec n = a.normal * w.x() + b.normal * w.y() + c.normal * w.z();
                        if (n.normalize() < .5f)
                            n = a.normal;
                        mPose.tips[j] = { mHit.surface, point(w), n, mHit.receiver };
                    }
                }
            }

        public:
            SkinFilm(osg::Node& root, const Hit& contact, float width)
                : osg::NodeVisitor(TRAVERSE_ACTIVE_CHILDREN)
                , mOwner(&root)
                , mHit(contact)
                , mWidth(width)
            {
                setTraversalMask(Mask_Actor | Mask_Player | Mask_ActorPickOnly | Mask_Object | Mask_ObjectPickOnly
                    | Mask_Static | Mask_Scene);
                const Vec down(0, 0, -1);
                mDown = down - contact.normal * (down * contact.normal);
                if (mDown.normalize() < .04f)
                    mDown = perpendicular(contact.normal);
                mSide = mDown ^ contact.normal;
                mFaces.reserve(Limits::filmFaces);
            }

            std::optional<FilmPose> sample() override
            {
                osg::ref_ptr<osg::Node> owner;
                if (!mOwner.lock(owner) || !owner->getNumParents())
                    return {};
                if (mBinding)
                {
                    mRemaining = 24576;
                    owner->accept(*this);
                    if (mFaces.empty())
                        return {};
                    std::ranges::sort(mFaces, {}, &Face::part);
                    const std::array<Vec, 3> target{ Vec(-.41f, .89f, .19f), Vec(.06f, 1.16f, .21f),
                        Vec(.43f, .98f, .19f) };
                    for (unsigned i = 0; i < mFaces.size(); ++i)
                    {
                        const auto& f = mFaces[i];
                        auto& part = mParts[f.part];
                        if (!part.count++)
                            part.first = i;
                        mCentre.consider({}, f.uvw, i);
                        if (f.facing < .22f)
                            continue;
                        for (unsigned j = 0; j < target.size(); ++j)
                            mTips[j].consider(target[j], f.uvw, i);
                    }
                    if (mCentre.distance > .16f)
                        return {};
                    for (auto& tip : mTips)
                        if (tip.distance > 1.15f)
                            tip = mCentre;
                    mVertices.reserve(mFaces.size());
                    mIndices.reserve(mFaces.size() * 3);
                    mBinding = false;
                }
                mVertices.clear();
                mIndices.clear();
                for (auto& part : std::span(mParts).first(mCount))
                    part.seen = false;
                mCentred = false;
                mPose = {};
                mNodes = 0;
                mRemaining = 24576;
                owner->accept(*this);
                if (!mCentred)
                    return {};
                return mPose;
            }

            std::span<const FilmVertex> vertices() const override { return mVertices; }
            std::span<const std::uint16_t> indices() const override { return mIndices; }
            void measure(BufferUsage& bytes) const override
            {
                bytes.add(true, mFaces, mVertices, mIndices);
                bytes.add(false, mSlots);
            }
        };
    }

    std::shared_ptr<Liquid::FilmBinding> bindLiquidFilm(osg::Node& root, const Liquid::Hit& hit, float radius)
    {
        return std::make_shared<SkinFilm>(root, hit, radius);
    }
}
