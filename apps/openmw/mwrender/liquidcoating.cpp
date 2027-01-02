#include "liquidcoating.hpp"

#include <algorithm>
#include <functional>
#include <limits>
#include <numbers>

#include <osg/LOD>
#include <osg/NodeVisitor>
#include <osg/Sequence>
#include <osg/Switch>
#include <osg/TriangleIndexFunctor>
#include <osg/observer_ptr>

#include <components/sceneutil/batchmaterial.hpp>
#include <components/sceneutil/decalprojector.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>

#include "actoranimation.hpp"
#include "cutsurface.hpp"
#include "limbsevering.hpp"
#include "vismask.hpp"

namespace MWRender
{
    LiquidRegions::LiquidRegions(const ActorAnimation* owner)
        : actor(owner)
        , body(actor ? actor->getDetachedLimbGeometry() : nullptr)
        , head(actor && !body && actor->isHeadSevered() ? actor->getDetachedHeadNode() : nullptr)
    {
    }

    unsigned LiquidRegions::at(const osg::NodePath& path) const
    {
        const auto contains = [&](const osg::Node* n) { return n && std::ranges::find(path, n) != path.end(); };
        if (body)
        {
            for (std::size_t i = 0; i < body->cuts.size() && i + 1 < body->regions.size(); ++i)
            {
                const auto& cut = body->cuts[i];
                if (contains(body->regions[i + 1]) || contains(cut.caps[1]))
                    return cut.bit;
                if (contains(cut.caps[0]))
                    return cut.parentBit;
            }
            if (!body->regions.empty() && contains(body->regions.front()))
                return 0;
            // Equipment entirely on one side of a cut can stay on its
            // original bone. Test children before their ancestors, just
            // as in the cut builder, after accounting for generated meshes.
            for (const auto& cut : body->cuts)
                if (contains(actor->getNode(cut.child)))
                    return cut.bit;
        }
        return contains(head) ? LimbSeveringGeometry::Head : 0;
    }

    unsigned LiquidRegions::previous(unsigned region, unsigned newCuts) const
    {
        // A newly detached piece may itself come from an earlier fragment.
        // Walk only the new joints back to the last published pose.
        while (region & newCuts)
        {
            newCuts &= ~region;
            const auto* cut = body ? body->find(region) : nullptr;
            region = cut ? cut->parentBit : 0;
        }
        return region;
    }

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
            unsigned primitive;
        };

        struct FootprintArea
        {
            float weight = 0;
            Vec moment;
            void add(const Face& face)
            {
                if (face.facing <= .08f)
                    return;
                const auto& p = face.uvw;
                const float area = std::abs(((p[1] - p[0]) ^ (p[2] - p[0])).z());
                // Three interior samples capture the shoulder of a
                // broad triangle crossing the edge of the contact.
                const Vec sum = (p[0] + p[1] + p[2]) / 6;
                for (const auto& vertex : p)
                {
                    const Vec q = sum + vertex * .5f;
                    const float y = (q.y() - .13f) * (q.y() > .13f ? .91f : 1.26f);
                    const float d2 = q.x() * q.x() + y * y + 1.17f * q.z() * q.z();
                    const float w
                        = area * std::clamp((1.f - d2) * 1.72f, 0.f, 1.f) * std::clamp((.55f - q.z()) / .27f, 0.f, 1.f);
                    weight += w;
                    moment += q * w;
                }
            }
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
            unsigned region;
            osg::observer_ptr<const osg::StateAttribute> material;
            std::vector<osg::observer_ptr<osg::Node>> path;
            std::vector<unsigned> childHints;
            SceneUtil::RigGeometry::SkinSubset fullSubset, anchorSubset;
            unsigned first = 0, count = 0, samples = 0, required = 0, anchors = 0;
            bool seen = false;
        };

        const osg::StateAttribute* surfaceMaterial(const osg::NodePath& path)
        {
            for (auto i = path.rbegin(); i != path.rend(); ++i)
                if (const auto* state = (*i)->getStateSet())
                    if (const auto* texture = state->getTextureAttribute(0, osg::StateAttribute::TEXTURE))
                        return texture;
            return nullptr;
        }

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
            unsigned ordinal = 0;

            void operator()(unsigned a, unsigned b, unsigned c)
            {
                const unsigned primitive = ordinal++;
                if (std::max({ a, b, c }) >= positions->size())
                    return;
                const auto map = [&](unsigned i) {
                    const Vec p = (osg::Vec3d((*positions)[i]) * toWorld - osg::Vec3d(hit.point)) / width;
                    return Vec(p * side, p * down, p * hit.normal);
                };
                Face f{ part, { a, b, c }, { map(a), map(b), map(c) }, 0, 0, primitive };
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

        // CutSurface prepares its posed pick buffer on intersection
        // traversal. Ask only the selected surfaces, after the outer
        // traversal has checked visibility, bounds and branch identity.
        struct CutReader final : osg::NodeVisitor
        {
            std::function<void(const osg::Geometry*)> receive;

            CutReader()
                : osg::NodeVisitor(INTERSECTION_VISITOR, TRAVERSE_NONE)
            {
                getNodePath().reserve(2);
            }

            void apply(osg::Drawable& buffer) override { receive(buffer.asGeometry()); }
        };

        class SkinFilm final : public FilmBinding, private osg::NodeVisitor
        {
            osg::observer_ptr<osg::Node> mOwner;
            osg::observer_ptr<const ActorAnimation> mActor;
            bool mRigid;
            float mCoveredFraction = 1.f;
            osg::observer_ptr<const osg::Node> mAssembly;
            osg::observer_ptr<const osg::StateAttribute> mContactMaterial;
            unsigned mLayout = 0, mNewCuts = 0, mRegion = 0, mRevision = 0;
            Vec mSurfaceNormal;
            std::string mBone;
            osg::Vec3d mBonePoint, mBoneNormal;
            bool mCapture = false;
            Hit mHit;
            float mWidth;
            Vec mSide, mDown;
            static constexpr unsigned maxParts = 64;
            static constexpr float maxRebindDistance2 = .25f * .25f; // relative to the wet radius
            std::array<Part, maxParts> mParts;
            std::optional<LiquidRegions> mRegions;
            CutReader mCut;
            unsigned mCount = 0, mNodes = 0, mRemaining = 0;
            bool mBinding = true, mCentred = false;
            std::vector<Face> mFaces;
            std::vector<FilmVertex> mVertices;
            // Indices are local to a part. A hidden part can disappear
            // without invalidating the rest of the footprint.
            std::vector<std::uint16_t> mIndices, mCorners, mLocalIndices, mSources;
            SceneUtil::RigGeometry::SkinSamples mSamples;
            osg::observer_ptr<const SceneUtil::Skeleton> mRestSkeleton;
            unsigned mRestPose = 0, mRestStructure = 0, mRestCull = 0;
            std::vector<osg::Matrixd> mRestTransforms;
            bool mCheckRest = false, mAnchorsOnly = false;
            Anchor mCentre;
            std::array<Anchor, Limits::outlets> mTips;
            FilmPose mPose;

            struct WetAnchor
            {
                std::string bone;
                osg::Vec3d local;
                Vec localNormal;
                float weight;
            };
            std::vector<WetAnchor> mWetAnchors;
            float mCoveredArea = 0;

            std::string boneAt(const ActorAnimation& actor, const SceneUtil::RigGeometry* rig, const Face& face,
                const osg::Matrixd& toWorld, const Vec& point) const
            {
                std::string name;
                if (rig)
                {
                    osg::Matrixd local;
                    if (local.invert(toWorld))
                        name = rig->getHitBone(face.primitive, osg::Vec3d(point) * local);
                }
                if (name.empty())
                {
                    const auto& path = getNodePath();
                    for (auto it = path.rbegin(); it != path.rend(); ++it)
                    {
                        const auto& parent = (*it)->getName();
                        if (!parent.empty() && (*it)->asTransform() && actor.getNode(parent) == *it)
                        {
                            name = parent;
                            break;
                        }
                    }
                }
                return name;
            }

            void captureBone(const ActorAnimation& actor, const SceneUtil::RigGeometry* rig, const Face& face,
                const osg::Matrixd& toWorld)
            {
                if (mBone.empty())
                    mBone = boneAt(actor, rig, face, toWorld, mPose.centre);
                if (mBone.empty())
                    return;
                const auto matrix = actor.getBoneWorldMatrix(mBone);
                osg::Matrixd inverse;
                if (!matrix || !inverse.invert(osg::Matrixd(*matrix)))
                {
                    mBone.clear();
                    return;
                }
                mBonePoint = osg::Vec3d(mPose.centre) * inverse;
                // Preserve the projection frame of the incoming liquid.
                // A contact triangle on a collar can point far away from
                // the helmet even when both were visibly covered.
                mBoneNormal = osg::Matrixd::transform3x3(osg::Vec3d(mHit.normal), inverse);
            }

            void apply(osg::Node& node) override
            {
                if (mNodes++ < 1536)
                    traverse(node);
            }

            void processDrawable(osg::Drawable& drawable, Part* part, std::uintptr_t branch, unsigned region)
            {
                // Checking a detached limb locks its visibility entries.
                // On an existing film only wet branches need that check.
                const auto* actor = mActor.get();
                if (actor && actor->hasDetachedVisibility() && !actor->isVisibleForIntersection(getNodePath()))
                    return;
                const auto matrix = SceneUtil::computeLocalToWorldUnmasked(getNodePath());
                if (part)
                {
                    if (mCheckRest)
                    {
                        part->seen = mRestTransforms[part - mParts.data()] == matrix;
                        return;
                    }
                    part->seen = true;
                    if (!mRestTransforms.empty())
                        mRestTransforms[part - mParts.data()] = matrix;
                }
                if (mBinding)
                {
                    const auto bounds
                        = SceneUtil::BatchStateUtil::transformBoundingBox(drawable.getBoundingBox(), matrix);
                    if (bounds.valid() && (bounds.center() - mHit.point).length() > bounds.radius() + mWidth * 1.9f)
                        return;
                }
                if (auto* cut = dynamic_cast<CutSurface*>(&drawable))
                {
                    if (!cut->isCullEnabled() || dynamic_cast<CutRim*>(cut))
                        return;
                    // The pick buffer is valid only for the duration of
                    // the call. Keep the wrapper as the persistent key.
                    const auto read = [&](const osg::Geometry* current) {
                        if (current && current != cut)
                            samplePart(drawable, current, nullptr, part, matrix, branch, region);
                    };
                    mCut.receive = std::ref(read);
                    cut->accept(mCut);
                    mCut.receive = {};
                    return;
                }
                auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(&drawable);
                auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable);
                const auto* source = rig ? rig->getSourceGeometry().get()
                    : morph              ? morph->getLastMorphedGeometry()
                                         : drawable.asGeometry();
                if (!source || (!mBinding && !morph && part->source.get() != source))
                    return;
                samplePart(drawable, source, rig, part, matrix, branch, region);
            }

            bool validatePartPath(Part& part, osg::Node& owner, bool& active)
            {
                active = false;
                if (part.path.size() < 2)
                    return false;
                osg::Node* root = part.path.front().get();
                osg::Drawable* leaf = part.drawable.get();
                if (root != &owner || !leaf || part.path.back().get() != leaf)
                    return false;
                if (!validNodeMask(*root))
                    return true;
                for (std::size_t i = 1; i < part.path.size(); ++i)
                {
                    osg::Node* parentNode = part.path[i - 1].get();
                    osg::Node* child = part.path[i].get();
                    if (!parentNode || !child)
                        return false;
                    const auto* group = parentNode->asGroup();
                    if (!group)
                        return false;
                    const auto* sw = parentNode->asSwitch();
                    unsigned idx = part.childHints[i - 1];
                    if (idx >= group->getNumChildren() || group->getChild(idx) != child)
                    {
                        idx = group->getChildIndex(child);
                        if (idx >= group->getNumChildren())
                            return false;
                        part.childHints[i - 1] = idx;
                    }
                    if (sw && !sw->getValue(idx))
                        return true;
                    if (!validNodeMask(*child))
                        return true;
                }
                active = true;
                return true;
            }

            bool tryDirectParts(osg::Node& owner)
            {
                std::array<bool, maxParts> active{};
                auto wetParts = std::span(mParts).first(mCount);
                for (std::size_t i = 0; i < wetParts.size(); ++i)
                {
                    auto& part = wetParts[i];
                    if (!part.count || (mAnchorsOnly && !mCheckRest && !part.anchors))
                        continue;
                    if (!validatePartPath(part, owner, active[i]))
                        return false;
                }
                auto& path = getNodePath();
                path.clear();
                for (std::size_t i = 0; i < wetParts.size(); ++i)
                {
                    if (!active[i])
                        continue;
                    auto& part = wetParts[i];
                    path.clear();
                    for (const auto& entry : part.path)
                        path.push_back(entry.get());
                    processDrawable(*part.drawable.get(), &part, part.branch, part.region);
                }
                path.clear();
                return true;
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
                unsigned region = mRegion;
                if (mBinding)
                {
                    if (mCount == mParts.size())
                        return;
                    if (mLayout)
                    {
                        region = mRegions->at(getNodePath());
                        if (mRegions->previous(region, mNewCuts) != mRegion)
                            return;
                    }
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
                    if (mAnchorsOnly && !mCheckRest && !part->anchors)
                        return;
                }
                processDrawable(drawable, part, branch, region);
            }

            void samplePart(osg::Drawable& drawable, const osg::Geometry* source, SceneUtil::RigGeometry* rig,
                Part* part, const osg::Matrixd& matrix, std::uintptr_t branch, unsigned region)
            {
                const auto* positions = dynamic_cast<const osg::Vec3Array*>(source->getVertexArray());
                const auto* normals = dynamic_cast<const osg::Vec3Array*>(source->getNormalArray());
                if (!positions || positions->empty() || positions->size() > mRemaining)
                    return;
                mRemaining -= positions->size();
                std::optional<SceneUtil::RigGeometry::EvaluatedSkin> skin;
                if (rig && mBinding)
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
                    {
                        auto& entry = mParts[mCount++];
                        entry = {};
                        entry.drawable = &drawable;
                        entry.source = source;
                        entry.branch = branch;
                        entry.region = region;
                        entry.material = surfaceMaterial(getNodePath());
                        const auto& nodePath = getNodePath();
                        // Node types cannot change while the weak path is
                        // valid. Only ordinary groups and switches may skip
                        // traversal. Leave the path empty for LODs and sequences.
                        const auto requiresTraversal = [](const osg::Node* node) {
                            return !node->asSwitch()
                                && (dynamic_cast<const osg::LOD*>(node) || dynamic_cast<const osg::Sequence*>(node));
                        };
                        if (nodePath.size() >= 2 && std::ranges::none_of(nodePath, requiresTraversal))
                        {
                            entry.path.reserve(nodePath.size());
                            for (auto* node : nodePath)
                                entry.path.emplace_back(node);
                            entry.childHints.assign(nodePath.size() - 1, 0);
                        }
                    }
                    return;
                }
                if (positions->size() < part->required)
                    return;
                const bool smooth = normals && normals->size() == positions->size();
                const auto base = mVertices.size();
                const auto first = part->first * 3;
                const auto count = mAnchorsOnly ? part->anchors : part->samples;
                auto* subset = mAnchorsOnly ? &part->anchorSubset : &part->fullSubset;
                if (rig && !rig->sampleCurrentSkin(this, std::span(mSources).subspan(first, count), mSamples, subset))
                    return;
                const osg::Vec3d origin = matrix.getTrans();
                const osg::Matrixf rotScale(matrix);
                const auto corners = std::span(mCorners).subspan(first, count);
                for (unsigned idx = 0; idx < count; ++idx)
                {
                    const auto corner = corners[idx];
                    const unsigned tri = corner / 3;
                    const auto& f = mFaces[tri];
                    const unsigned k = f.index[corner % 3];
                    const Vec& localPos = rig ? mSamples.positions[idx] : (*positions)[k];
                    Vec n;
                    if (smooth)
                    {
                        const Vec& normal = rig ? mSamples.normals[idx] : (*normals)[k];
                        n = osg::Matrixf::transform3x3(normal, rotScale);
                    }
                    if (n.normalize() < 1.e-5f)
                    {
                        const auto cornerPos = [&](unsigned c) -> const Vec& {
                            return rig ? mSamples.positions[mLocalIndices[3 * tri + c]] : (*positions)[f.index[c]];
                        };
                        n = osg::Matrixf::transform3x3(
                            (cornerPos(1) - cornerPos(0)) ^ (cornerPos(2) - cornerPos(0)), rotScale);
                        if (n.normalize() < 1.e-5f)
                            n = mHit.normal;
                    }
                    mVertices.push_back(
                        { origin + osg::Vec3d(osg::Matrixf::transform3x3(localPos, rotScale)), n, f.uvw[corner % 3] });
                }
                if (!mAnchorsOnly)
                {
                    const auto offset = mIndices.size();
                    mIndices.resize(offset + 3 * part->count);
                    std::transform(mLocalIndices.begin() + first, mLocalIndices.begin() + first + 3 * part->count,
                        mIndices.begin() + offset, [base](unsigned i) { return std::uint16_t(base + i); });
                }

                // Only four barycentric points need interpolation, regardless
                // of the number of triangles in the footprint.
                const auto locate = [&](const Anchor& anchor) {
                    const auto* indices = mLocalIndices.data() + 3 * anchor.triangle;
                    const auto& a = mVertices[base + indices[0]];
                    const auto& b = mVertices[base + indices[1]];
                    const auto& c = mVertices[base + indices[2]];
                    const auto& w = anchor.weights;
                    const auto p = a.position + (b.position - a.position) * w.y() + (c.position - a.position) * w.z();
                    Vec n = a.normal * w.x() + b.normal * w.y() + c.normal * w.z();
                    if (n.normalize() < .5f)
                        n = a.normal;
                    return Hit{ mHit.surface, p, n, mHit.receiver, mRegion };
                };
                const auto partIndex = static_cast<unsigned>(part - mParts.data());
                const auto& centre = mFaces[mCentre.triangle];
                if (centre.part == partIndex)
                {
                    const auto hit = locate(mCentre);
                    mCentred = true;
                    mPose.centre = hit.point;
                    mSurfaceNormal = hit.normal;
                    if (mCapture)
                        captureBone(*mActor.get(), rig, centre, matrix);
                }
                for (unsigned j = 0; j < mTips.size(); ++j)
                    if (mFaces[mTips[j].triangle].part == partIndex)
                        mPose.tips[j] = locate(mTips[j]);

                if (mCapture && mCount > 1)
                {
                    // A detached part can already be outside the original
                    // projection by the time the new pose becomes available.
                    // Keep a representative local point for each wet mesh.
                    FootprintArea area;
                    for (const auto& f : std::span(mFaces).subspan(part->first, part->count))
                        area.add(f);
                    mCoveredArea += area.weight;
                    if (area.weight < .002f || centre.part == partIndex)
                        return;
                    Anchor anchor;
                    const Vec target = area.moment / area.weight;
                    for (unsigned i = part->first; i < part->first + part->count; ++i)
                        anchor.consider(target, mFaces[i].uvw, i);
                    const Hit wet = locate(anchor);
                    const auto& actor = *mActor.get();
                    auto bone = boneAt(actor, rig, mFaces[anchor.triangle], matrix, wet.point);
                    if (bone.empty() || bone == mBone)
                        return;
                    const auto transform = actor.tryGetBoneWorldMatrixReadOnly(bone);
                    osg::Matrixd inverse;
                    if (transform && inverse.invert(osg::Matrixd(*transform)))
                        mWetAnchors.push_back({ std::move(bone), osg::Vec3d(wet.point) * inverse,
                            osg::Matrixd::transform3x3(wet.normal, inverse), area.weight });
                }
            }

            unsigned detachedAnchor(const ActorAnimation& actor) const
            {
                if (!mNewCuts || mBone.empty() || !mContactMaterial.valid())
                    return 0;
                const auto* node = actor.getNode(mBone);
                if (!node)
                    return 0;
                const auto paths = node->getParentalNodePaths();
                if (paths.empty())
                    return 0;
                const auto region = LiquidRegions(&actor).at(paths.front());
                return (region & mNewCuts) ? region : 0;
            }

            FilmPiece priorFootprint(const ActorAnimation& actor) const
            {
                FilmPiece best;
                if (mCoveredArea <= 0 || !mNewCuts)
                    return best;
                const LiquidRegions regions(&actor);
                for (const auto& anchor : mWetAnchors)
                {
                    const auto* node = actor.getNode(anchor.bone);
                    if (!node || anchor.weight <= best.share * mCoveredArea)
                        continue;
                    const auto paths = node->getParentalNodePaths();
                    if (paths.empty())
                        continue;
                    const auto region = regions.at(paths.front());
                    if (region == mRegion || regions.previous(region, mNewCuts) != regions.previous(mRegion, mNewCuts))
                        continue;
                    const auto matrix = SceneUtil::computeLocalToWorldUnmasked(paths.front());
                    const Vec point = anchor.local * matrix;
                    if (std::isfinite(point.length2()))
                    {
                        best = { region, point, anchor.weight / mCoveredArea };
                        best.normal = osg::Matrixd::transform3x3(anchor.localNormal, matrix);
                    }
                }
                return best;
            }

            FilmPiece separatedFootprint() const
            {
                // The collector already rejected hidden surfaces and
                // descendants of other pieces. Integrate the visible wet
                // area in impact UVs, not the number of mesh triangles.
                struct Area : FootprintArea
                {
                    unsigned region = 0;
                };
                std::array<Area, 8> areas{};
                unsigned count = 0;
                for (const auto& face : mFaces)
                {
                    if (face.facing <= .08f)
                        continue;
                    const auto region = mParts[face.part].region;
                    auto used = std::span(areas).first(count);
                    const auto found = std::ranges::find(used, region, &Area::region);
                    const auto index = found - used.begin();
                    if (found == used.end())
                    {
                        if (count == areas.size())
                            continue;
                        areas[count++].region = region;
                    }
                    areas[index].add(face);
                }
                float total = 0;
                const Area* other = nullptr;
                for (const auto& a : std::span(areas).first(count))
                {
                    total += a.weight;
                    if (a.region != mRegion && (!other || a.weight > other->weight))
                        other = &a;
                }
                // Filter numerical slivers here. The owner of the actual
                // liquid decides if this area can sustain another film.
                if (!other || other->weight < .002f || total <= 0)
                    return {};
                const Vec centre = other->moment / other->weight;
                Anchor anchor;
                for (unsigned i = 0; i < mFaces.size(); ++i)
                    if (mParts[mFaces[i].part].region == other->region && mFaces[i].facing > .08f)
                        anchor.consider(centre, mFaces[i].uvw, i);
                if (anchor.distance > .16f)
                    return {};
                const auto& p = mFaces[anchor.triangle].uvw;
                const auto& w = anchor.weights;
                const Vec q = p[0] * w.x() + p[1] * w.y() + p[2] * w.z();
                const Vec point = mHit.point + (mSide * q.x() + mDown * q.y() + mHit.normal * q.z()) * mWidth;
                return { other->region, point, other->weight / total };
            }

            void indexFootprint()
            {
                static_assert(3 * Limits::filmFaces < std::numeric_limits<std::uint16_t>::max());
                // Source vertex order and seams only change on a rebind.
                // Keep one representative corner for each transformed vertex.
                auto& slots = mIndices;
                mLocalIndices.resize(mFaces.size() * 3);
                mCorners.resize(mFaces.size() * 3);
                mSources.resize(mFaces.size() * 3);
                unsigned vertices = 0;
                for (auto& part : std::span(mParts).first(mCount))
                {
                    if (!part.count)
                        continue;
                    const auto faces = std::span(mFaces).subspan(part.first, part.count);
                    for (const auto& f : faces)
                        part.required = std::max(part.required, 1 + std::ranges::max(f.index));
                    constexpr auto unused = std::numeric_limits<std::uint16_t>::max();
                    slots.assign(part.required, unused);
                    const unsigned first = 3 * part.first;
                    const auto add = [&](unsigned i) {
                        auto& slot = slots[mFaces[i / 3].index[i % 3]];
                        if (slot == unused)
                        {
                            mCorners[first + part.samples] = static_cast<std::uint16_t>(i);
                            mSources[first + part.samples] = static_cast<std::uint16_t>(mFaces[i / 3].index[i % 3]);
                            slot = static_cast<std::uint16_t>(part.samples++);
                        }
                        mLocalIndices[i] = slot;
                    };
                    // Store the four anchor triangles first. The same
                    // deduplicated vertices drive both visible and hidden
                    // drainage, including face-normal fallbacks.
                    const auto anchor = [&](const Anchor& a) {
                        if (a.triangle >= part.first && a.triangle < part.first + part.count)
                            for (unsigned i = 0; i < 3; ++i)
                                add(3 * a.triangle + i);
                    };
                    anchor(mCentre);
                    for (const auto& tip : mTips)
                        anchor(tip);
                    part.anchors = part.samples;
                    for (unsigned i = first; i < first + 3 * part.count; ++i)
                        add(i);
                    vertices += part.samples;
                }
                mVertices.reserve(vertices);
                slots.clear();
                mIndices.reserve(mLocalIndices.size());
            }

            void orient(const Vec& normal)
            {
                mHit.normal = normal;
                const Vec down(0, 0, -1);
                mDown = down - normal * (down * normal);
                if (mDown.normalize() < .04f)
                    mDown = perpendicular(normal);
                mSide = mDown ^ normal;
            }

        public:
            SkinFilm(osg::Node& root, const ActorAnimation* actor, const Hit& contact, float width)
                : osg::NodeVisitor(TRAVERSE_ACTIVE_CHILDREN)
                , mOwner(&root)
                , mActor(actor)
                , mRigid(!actor)
                , mRegion(contact.region)
                , mHit(contact)
                , mWidth(width)
            {
                setTraversalMask(Mask_Actor | Mask_Player | Mask_ActorPickOnly | Mask_Object | Mask_ObjectPickOnly
                    | Mask_Static | Mask_Scene);
                orient(contact.normal);
                mFaces.reserve(Limits::filmFaces);
            }

            std::optional<FilmPose> sample(bool mesh) override
            {
                osg::ref_ptr<osg::Node> owner;
                osg::ref_ptr<const ActorAnimation> actor;
                if (!mOwner.lock(owner) || !owner->getNumParents()
                    || (!mRigid && (!mActor.lock(actor) || actor->getAlpha() <= 0)))
                    return {};
                const auto* parts = actor ? actor->getDetachedLimbGeometry() : nullptr;
                const unsigned layout = parts         ? parts->mask
                    : actor && actor->isHeadSevered() ? LimbSeveringGeometry::Head
                                                      : 0;
                const auto* assembly = parts && !parts->regions.empty() ? parts->regions.front().get() : nullptr;
                // Removing a cuirass reconstructs even a detached helmet.
                // Only recover a coating on the same piece and material.
                const bool rebuilt = !mBinding && assembly && layout == mLayout && mAssembly.get() != assembly;
                const bool changed = !mBinding && (mLayout != layout || rebuilt);
                std::array<const osg::StateAttribute*, maxParts> materials;
                unsigned materialCount = 0;
                if (changed)
                {
                    // The original meshes are replaced. Seed only at the
                    // previous contact and never move the film to a remote
                    // piece, or back onto a reassembled body.
                    if ((mLayout & layout) != mLayout)
                        return {};
                    mHit.point = mPose.centre;
                    Vec direction = mSurfaceNormal;
                    if (!mBone.empty())
                        if (const auto transform = actor->getBoneWorldMatrix(mBone))
                        {
                            const osg::Matrixd matrix(*transform);
                            mHit.point = mBonePoint * matrix;
                            direction = osg::Matrixd::transform3x3(mBoneNormal, matrix);
                            if (direction.normalize() < .5f || !std::isfinite(mHit.point.length2()))
                                return {};
                        }
                    orient(direction);
                    for (auto& part : std::span(mParts).first(mCount))
                    {
                        if (rebuilt && part.count && part.material.valid())
                            materials[materialCount++] = part.material.get();
                        part = {};
                    }
                    mNodes = mCount = 0;
                    mFaces.clear();
                    mCentre = {};
                    mTips = {};
                    mBinding = true;
                    ++mRevision;
                }
                mNewCuts = changed ? layout & ~mLayout : 0;
                mLayout = layout;
                mCapture = mBinding && !mRigid;
                mAnchorsOnly = !mesh && !mBinding;
                FilmPiece separated;
                if (mBinding)
                {
                    mAssembly = assembly;
                    mRemaining = 24576;
                    mRegions.emplace(actor.get());
                    owner->accept(*this);
                    mRegions.reset();
                    if (rebuilt)
                    {
                        // Keep the remaining helmet or sleeve, but never
                        // wet a newly exposed shirt underneath its edge.
                        const auto previous = std::span(materials).first(materialCount);
                        std::erase_if(mFaces, [&](const Face& f) {
                            return std::ranges::find(previous, mParts[f.part].material.get()) == previous.end();
                        });
                    }
                    if (mFaces.empty())
                        return {};
                    if (mRigid)
                    {
                        // Clamp the capacity of a small object to the
                        // projected area of its actual receiving triangles.
                        // Coordinates here are in units of the wet radius.
                        float twiceArea = 0;
                        for (const auto& face : mFaces)
                        {
                            if (face.facing <= .08f)
                                continue;
                            const auto& v = face.uvw;
                            twiceArea += std::abs(((v[1] - v[0]) ^ (v[2] - v[0])).z());
                        }
                        mCoveredFraction = std::min(1.f, twiceArea / (2.f * std::numbers::pi_v<float>));
                        if (!(mCoveredFraction > 0))
                            return {};
                    }
                    if (mLayout)
                    {
                        // A single reservoir, its outlets and every triangle
                        // in the draw must belong to the same physical piece.
                        // At separation both cut surfaces can be closer to
                        // the old impact than the cloth that was actually hit.
                        // Follow the original bone only on a nearby, visible
                        // descendant that still has the contact material.
                        const auto attached = detachedAnchor(*actor);
                        Anchor closest;
                        for (unsigned i = 0; i < mFaces.size(); ++i)
                            closest.consider({}, mFaces[i].uvw, i);
                        if (attached && mParts[mFaces[closest.triangle].part].region != attached)
                        {
                            Anchor anchored;
                            for (unsigned i = 0; i < mFaces.size(); ++i)
                            {
                                const auto& face = mFaces[i];
                                const auto& part = mParts[face.part];
                                if (part.region == attached && part.material.get() == mContactMaterial.get())
                                    anchored.consider({}, face.uvw, i);
                            }
                            if (anchored.distance <= maxRebindDistance2)
                                closest = anchored;
                        }
                        if (closest.distance > .16f)
                            return {};
                        mRegion = mParts[mFaces[closest.triangle].part].region;
                        if (mNewCuts)
                        {
                            separated = separatedFootprint();
                            auto prior = priorFootprint(*actor);
                            if (prior.share > separated.share)
                            {
                                // The larger pre-cut footprint can follow a
                                // rapidly moving piece outside the old projection.
                                // Keep the live triangle as a fallback only for
                                // the same piece, never for a neighbouring limb.
                                if (separated.share > 0 && prior.region == separated.region)
                                    prior.meshPoint = separated.point;
                                separated = prior;
                            }
                        }
                        std::erase_if(mFaces, [&](const Face& f) { return mParts[f.part].region != mRegion; });
                    }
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
                    if (mCentre.distance > (changed ? maxRebindDistance2 : .16f))
                        return {};
                    const auto& material = mParts[mFaces[mCentre.triangle].part].material;
                    if (rebuilt && (!mContactMaterial.valid() || mContactMaterial.get() != material.get()))
                        return {};
                    mContactMaterial = material;
                    for (auto& tip : mTips)
                        if (tip.distance > 1.15f)
                            tip = mCentre;
                    indexFootprint();
                    mWetAnchors.clear();
                    mCoveredArea = 0;
                    mBinding = false;
                }
                const auto wetParts = std::span(mParts).first(mCount);
                const auto traverseParts = [&] {
                    for (auto& part : wetParts)
                        part.seen = false;
                    mNodes = 0;
                    mRemaining = 24576;
                    if (!tryDirectParts(*owner))
                        owner->accept(*this);
                };
                // A sleeping ragdoll publishes no new bones until it wakes.
                // Still check the paths, masks and world transforms of every
                // wet piece, including equipment and separately hidden limbs.
                const auto* rest = actor && actor->isRagdollAsleep() ? actor->getSkeleton() : nullptr;
                if (rest && !mCapture && mRestSkeleton.get() == rest && mRestPose == rest->getPoseVersion()
                    && mRestStructure == rest->getStructureVersion() && mRestCull == rest->getCullCacheVersion())
                {
                    mCheckRest = true;
                    traverseParts();
                    mCheckRest = false;
                    if (std::ranges::all_of(wetParts, [](const Part& part) { return !part.count || part.seen; }))
                        return mPose;
                }
                mRestTransforms.resize(rest ? mCount : 0);
                if (rest)
                {
                    mRestPose = rest->getPoseVersion();
                    mRestStructure = rest->getStructureVersion();
                    mRestCull = rest->getCullCacheVersion();
                }
                mVertices.clear();
                mIndices.clear();
                mCentred = false;
                mPose = {};
                mPose.piece = separated;
                mPose.coveredFraction = mCoveredFraction;
                mPose.region = mRegion;
                mPose.revision = mRevision;
                traverseParts();
                if (!mCentred)
                    return {};
                if (mAnchorsOnly)
                    mVertices.clear();
                // A hidden branch may become visible again at the very
                // same transform. Never cache an incomplete footprint.
                mRestSkeleton = mIndices.size() == 3 * mFaces.size() ? rest : nullptr;
                return mPose;
            }

            std::span<const FilmVertex> vertices() const override { return mVertices; }
            std::span<const std::uint16_t> indices() const override { return mIndices; }
            void measure(BufferUsage& bytes) const override
            {
                bytes.reserved += sizeof(*this);
                bytes.active += sizeof(*this);
                bytes.add(true, mFaces, mVertices, mIndices, mWetAnchors);
                bytes.add(true, mCorners, mLocalIndices, mSources, mRestTransforms);
                for (const auto& part : std::span(mParts).first(mCount))
                {
                    bytes.add(true, part.path, part.childHints);
                    for (const auto* subset : { &part.fullSubset, &part.anchorSubset })
                        bytes.add(true, subset->bones, subset->groups, subset->srcVertices, subset->dstSlots,
                            subset->uninfluencedSrc, subset->uninfluencedDst);
                }
                bytes.add(false, mSamples.positions, mSamples.normals, mSamples.matrices, mSamples.slots);
            }
        };
    }

    std::shared_ptr<Liquid::FilmBinding> bindLiquidFilm(
        osg::Node& root, const ActorAnimation* actor, const Liquid::Hit& hit, float radius)
    {
        return std::make_shared<SkinFilm>(root, actor, hit, radius);
    }
}
