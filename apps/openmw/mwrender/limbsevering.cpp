#include "limbsevering.hpp"

#include "cutislands.hpp"
#include "cutplane.hpp"
#include "../mwphysics/creaturerig.hpp"

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadarmo.hpp>
#include <osg/ValueObject>
#include <cstring>
#include <limits>

namespace MWRender
{
    namespace
    {
        using Vertex = DecapitationGeometry::Vertex;
        struct BoundVertex
        {
            Vertex vertex;
            std::array<unsigned, 3> indices{};
            osg::Vec3f weights;
            int fixedCut = -1;
            BoundVertex mix(const BoundVertex& other, float t, int cut) const
            {
                return { vertex.mix(other.vertex, t), indices, weights + (other.weights - weights) * t, cut };
            }
        };

        bool finite(const osg::Vec3f& point)
        {
            return std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z());
        }

        void clipInto(const std::vector<BoundVertex>& polygon,
            const osg::Vec3f& center, const osg::Vec3f& normal, unsigned side, int cut,
            std::vector<BoundVertex>& result)
        {
            result.clear();
            for (std::size_t i = 0; i < polygon.size(); ++i)
            {
                const auto& a = polygon[i];
                const auto& b = polygon[(i + 1) % polygon.size()];
                const float da = (a.vertex.p - center) * normal, db = (b.vertex.p - center) * normal;
                if (side ? da >= 0 : da <= 0)
                {
                    result.push_back(a);
                    if (std::abs(da) < 1e-5f) result.back().fixedCut = cut;
                }
                if ((da < 0 && db > 0) || (da > 0 && db < 0))
                    result.push_back(a.mix(b, da / (da - db), cut));
            }
        }

        void append(std::vector<BoundVertex>& out, const std::vector<BoundVertex>& polygon)
        {
            for (std::size_t i = 1; i + 1 < polygon.size(); ++i)
                if (((polygon[i].vertex.p - polygon[0].vertex.p)
                        ^ (polygon[i + 1].vertex.p - polygon[0].vertex.p)).length2() > 1e-12f)
                {
                    out.push_back(polygon[0]);
                    out.push_back(polygon[i]);
                    out.push_back(polygon[i + 1]);
                }
        }

        struct PartitionScratch
        {
            std::vector<BoundVertex> input;
            std::vector<BoundVertex> body;
            std::vector<BoundVertex> detached;
            std::vector<BoundVertex> retained;

            PartitionScratch()
            {
                input.reserve(3);
                body.reserve(12);
                detached.reserve(12);
                retained.reserve(12);
            }
        };

        bool validIndices(std::size_t size, const auto& vertex)
        {
            return vertex.indices[0] < size && vertex.indices[1] < size && vertex.indices[2] < size;
        }

        osg::Vec3f interpolate(const osg::Vec3Array& points, const auto& vertex)
        {
            if (!validIndices(points.size(), vertex))
                return {};
            const auto& a = points[vertex.indices[0]];
            return a + (points[vertex.indices[1]] - a) * vertex.weights.y()
                + (points[vertex.indices[2]] - a) * vertex.weights.z();
        }
    }

    struct LimbSeveringGeometry::Source
    {
        std::mutex mutex;
        struct BonePose { osg::Matrixf world; unsigned region = 0, distal = 0; };
        struct CutPose
        {
            unsigned bit, parentRegion;
            std::string parent, child;
            osg::Matrixd inverseParent, inverseChild;
            osg::Vec3f center, normal;
        };
        DecapitationGeometry::Snapshot snapshot;
        osg::ref_ptr<SceneUtil::RigGeometry> rig;
        std::vector<osg::observer_ptr<osg::Node>> sourcePath;
        BoneWorld bones;
        std::map<std::string, BonePose, Misc::StringUtils::CiComp> bonePoses;
        std::vector<CutPose> cuts;
        std::vector<std::string> anchors;
        std::vector<osg::Matrixd> initialInverse, toLocal;
        std::vector<osg::ref_ptr<osg::Geometry>> sampled;
        std::vector<unsigned> traversal;
        std::vector<std::uint64_t> poseRevision;
        std::vector<unsigned> checkedFrame;
        std::vector<bool> checkedUnchanged;
        std::vector<std::vector<osg::Matrixf>> cachedMatrices;
        std::vector<unsigned> targets, distal, owners;
        std::vector<unsigned> islandRegions;
        unsigned skinnedRims = 0;
        unsigned islandCuts = 0;
        unsigned clippableCuts = ~0u;
        std::string rigidAnchor;
        int part = -1;
        unsigned ordinal = 0;
        std::string model;
        std::uint64_t fingerprint = 0;

        // Long hair may include separate locks weighted to the back or
        // shoulders. Keep those weights for posing, outside the body mesh
        // graphs used to decide which side of a cut owns each triangle.
        bool partitionSkin() const { return rig && snapshot.part != ESM::PRT_Hair; }

        bool frozenRegion(unsigned region) const
        {
            return region > 0 && region <= cuts.size() && (cuts[region - 1].bit & Hands) != 0u;
        }

        std::optional<osg::Matrixf> pose(std::string_view name, unsigned region, const BoneWorld& skeleton) const
        {
            const auto found = bonePoses.find(name);
            if (frozenRegion(region))
                return found != bonePoses.end() ? std::optional<osg::Matrixf>(found->second.world) : skeleton(name);
            if (found == bonePoses.end()) return skeleton(name);
            const auto& bone = found->second;
            if (bone.region == region)
                return skeleton(name);
            // Walk towards this surface, stopping at the first missing
            // joint. Its stump follows the parent (e.g. the clavicle on a
            // detached chest), never the now independent child or pelvis.
            for (unsigned child = bone.region; child != 0;)
            {
                const auto& cut = cuts[child - 1];
                if (cut.parentRegion == region)
                {
                    if (const auto parent = skeleton(cut.parent))
                        return osg::Matrixf(osg::Matrixd(bone.world) * cut.inverseParent * osg::Matrixd(*parent));
                    return {};
                }
                child = cut.parentRegion;
            }
            if (const auto anchor = skeleton(anchors[region]))
                return osg::Matrixf(osg::Matrixd(bone.world) * initialInverse[region] * osg::Matrixd(*anchor));
            return {};
        }

        bool captureRegionMatrices(unsigned region, const BoneWorld& skeleton, std::vector<osg::Matrixf>& out) const
        {
            out.clear();
            const auto anchor = skeleton(anchors[region]);
            if (!anchor)
                return false;
            out.push_back(*anchor);
            if (rig)
            {
                for (const auto& [name, bone] : bonePoses)
                {
                    if (bone.region == region)
                    {
                        if (const auto m = skeleton(name))
                            out.push_back(*m);
                        else
                            return false;
                    }
                }
            }
            else
            {
                if (const auto cur = pose(rigidAnchor, region, skeleton))
                    out.push_back(*cur);
                else
                    return false;
            }
            for (const auto& cut : cuts)
            {
                if (const auto p = skeleton(cut.parent))
                    out.push_back(*p);
                else
                    return false;
                if (const auto c = skeleton(cut.child))
                    out.push_back(*c);
                else
                    return false;
            }
            return true;
        }

        bool isPoseUnchanged(unsigned region, unsigned frame, const BoneWorld& skeleton)
        {
            if (frame == CutSurface::sQuery || region >= sampled.size() || !sampled[region])
                return false;
            if (frozenRegion(region))
            {
                traversal[region] = frame;
                return true;
            }
            if (region < checkedFrame.size() && checkedFrame[region] == frame)
                return checkedUnchanged[region];
            if (checkedFrame.size() <= region)
            {
                checkedFrame.resize(region + 1, CutSurface::sQuery);
                checkedUnchanged.resize(region + 1, false);
                cachedMatrices.resize(region + 1);
                poseRevision.resize(region + 1, 0);
            }
            checkedFrame[region] = frame;
            if (cachedMatrices[region].empty())
            {
                checkedUnchanged[region] = false;
                return false;
            }
            std::vector<osg::Matrixf> current;
            current.reserve(cachedMatrices[region].size());
            if (!captureRegionMatrices(region, skeleton, current) || current.size() != cachedMatrices[region].size())
            {
                checkedUnchanged[region] = false;
                return false;
            }
            const bool same = std::memcmp(
                current.data(), cachedMatrices[region].data(), current.size() * sizeof(osg::Matrixf)) == 0;
            checkedUnchanged[region] = same;
            if (same)
                traversal[region] = frame;
            return same;
        }

        osg::ref_ptr<osg::Geometry> sample(unsigned region, unsigned frame, const BoneWorld& skeleton,
            const std::optional<osg::Vec3d>& origin = {}, osg::Matrixd* outToLocal = nullptr)
        {
            const bool isQuery = frame == CutSurface::sQuery;
            if (!isQuery && traversal[region] == frame)
            {
                if (outToLocal)
                    *outToLocal = toLocal[region];
                return sampled[region];
            }
            if (!isQuery)
            {
                traversal[region] = frame;
                sampled[region] = nullptr;
            }
            const bool frozen = frozenRegion(region);
            osg::Matrixd localToLocal;
            if (frozen)
                localToLocal = initialInverse[region];
            else
            {
                const auto anchor = skeleton(anchors[region]);
                if (!anchor)
                    return nullptr;
                if (!localToLocal.invert(osg::Matrixd(*anchor)))
                    return nullptr;
            }
            osg::ref_ptr<osg::Geometry> result;
            if (rig)
            {
                osg::NodePath path;
                std::vector<osg::ref_ptr<osg::Node>> keepAlive;
                for (const auto& weak : sourcePath)
                {
                    osg::ref_ptr<osg::Node> node;
                    if (!weak.lock(node))
                        return nullptr;
                    path.push_back(node.get());
                    keepAlive.push_back(std::move(node));
                }
                const BoneWorld posed = [&](std::string_view name) { return pose(name, region, skeleton); };
                result = rig->snapshotWorldGeometry(
                    path, posed, false, true, frozen ? std::optional<osg::Vec3d>{} : origin);
            }
            else
            {
                const auto found = bonePoses.find(rigidAnchor);
                const auto current = pose(rigidAnchor, region, skeleton);
                if (found == bonePoses.end() || !current)
                    return nullptr;
                osg::Matrixd invBindWorld;
                if (!invBindWorld.invert(osg::Matrixd(found->second.world)))
                    return nullptr;
                const auto correction = invBindWorld * osg::Matrixd(*current);
                result = new osg::Geometry(*snapshot.geometry, osg::CopyOp::DEEP_COPY_ARRAYS);
                auto* verts = dynamic_cast<osg::Vec3Array*>(result->getVertexArray());
                if (!verts)
                    return nullptr;
                for (auto& p : *verts)
                    p = p * correction;
                if (auto* normals = dynamic_cast<osg::Vec3Array*>(result->getNormalArray()))
                    for (auto& n : *normals)
                        n = osg::Matrixd::transform3x3(n, correction);
                if (auto* tangents = dynamic_cast<osg::Vec4Array*>(result->getTexCoordArray(7)))
                    for (auto& t : *tangents)
                        t = osg::Vec4f(
                            osg::Matrixd::transform3x3(osg::Vec3f(t.x(), t.y(), t.z()), correction), t.w());
            }
            if (outToLocal)
                *outToLocal = localToLocal;
            if (!isQuery)
            {
                toLocal[region] = localToLocal;
                sampled[region] = result;
                if (result)
                {
                    if (poseRevision.size() <= region)
                    {
                        poseRevision.resize(region + 1, 0);
                        checkedFrame.resize(region + 1, CutSurface::sQuery);
                        checkedUnchanged.resize(region + 1, false);
                        cachedMatrices.resize(region + 1);
                    }
                    ++poseRevision[region];
                    if (!captureRegionMatrices(region, skeleton, cachedMatrices[region]))
                        cachedMatrices[region].clear();
                    checkedFrame[region] = frame;
                    checkedUnchanged[region] = false;
                }
            }
            return result;
        }

        bool rigidRim(const BoundVertex& vertex) const
        {
            return vertex.fixedCut >= 0 && !(skinnedRims & cuts[vertex.fixedCut].bit);
        }

        osg::Matrixd boundaryTransform(const BoundVertex& vertex, unsigned region, const BoneWorld& skeleton,
            const osg::Matrixd& regionToLocal) const
        {
            if (frozenRegion(region))
                return initialInverse[region];
            const auto& cut = cuts[vertex.fixedCut];
            const bool detached = region == unsigned(vertex.fixedCut + 1);
            // A second plane can subdivide a triangle already clipped by
            // another joint (e.g. the rat's foreleg against its short torso).
            // Such an intersection has no live joint on this piece. Keep
            // it in this region's frame instead of stretching it to a
            // neighbouring fragment as that fragment rolls away.
            if (!detached && region != cut.parentRegion)
                return initialInverse[region];
            const auto current = skeleton(detached ? cut.child : cut.parent);
            if (!current) return initialInverse[region];
            return (detached ? cut.inverseChild : cut.inverseParent) * osg::Matrixd(*current) * regionToLocal;
        }

        // Whole sleeves, boots, and folded limbs can project through
        // another joint's plane. A decision made independently for each
        // triangle tears their shared edges. Vote over each connected
        // patch on one side of the plane, including duplicated UV seams.
        void classifyLocal(std::span<const osg::Vec3f> points, std::span<const std::array<unsigned, 3>> faces)
        {
            if (snapshot.part == ESM::PRT_Hair && std::ranges::any_of(cuts, [](const auto& c) { return c.bit == Head; }))
            {
                islandRegions.assign(points.size(), Head);
                return;
            }
            islandRegions.resize(points.size());
            for (auto& mask : islandRegions)
                mask &= islandCuts;
            std::optional<CutIslands> graph;
            std::vector<float> votes;
            for (std::size_t ci = 0; ci < cuts.size(); ++ci)
            {
                const auto& cut = cuts[ci];
                if ((islandCuts & cut.bit) || !(clippableCuts & cut.bit))
                    continue;
                if (std::ranges::none_of(targets, [&](unsigned target) { return target & cut.bit; }))
                    continue;

                enum Operation : unsigned { Keep = 1, Transfer = 2, Clip = 4 };
                unsigned operations = 0;
                votes.assign(points.size(), 0.f);
                for (const auto& face : faces)
                {
                    if (face[0] >= points.size() || face[1] >= points.size() || face[2] >= points.size())
                        continue;
                    unsigned affected = 0, protectedDistal = ~0u, triangleOwners = 0;
                    for (auto index : face)
                    {
                        affected |= targets[index];
                        protectedDistal &= distal[index];
                        triangleOwners |= owners[index];
                    }
                    // A thigh plate can project through the shin when
                    // crouching. It never belongs to the lower leg.
                    const bool fixed = !(affected & cut.bit) || (cut.bit == Waist && (protectedDistal & BelowWaist))
                        || ((cut.bit & Limbs) && (rig || snapshot.part >= 0 || (cut.bit & 12u))
                            && !(triangleOwners & (1u << (ci + 1))));
                    // A modular face can dip below the collar. Keep the
                    // chin on the skull, never as a second stump.
                    const bool distalPart = (cut.bit == Head && (snapshot.hair || snapshot.part == ESM::PRT_Head))
                        || (protectedDistal & cut.bit);
                    const auto op = fixed ? Keep : distalPart ? Transfer : Clip;
                    operations |= op;
                    for (auto index : face)
                    {
                        const bool positive = (points[index] - cut.center) * cut.normal >= 0.f;
                        votes[index] += (op == Transfer || (op == Clip && positive)) ? 1.f : -1.f;
                    }
                }
                if (operations == Keep)
                    continue;
                if (operations == Transfer)
                    for (auto& bits : islandRegions)
                        bits |= cut.bit;
                else if (operations == Clip)
                {
                    for (std::size_t i = 0; i < points.size(); ++i)
                        if ((points[i] - cut.center) * cut.normal >= 0.f)
                            islandRegions[i] |= cut.bit;
                }
                else
                {
                    if (!graph)
                        graph.emplace(points, faces);
                    graph->classifyVotes(points, cut.center, cut.normal, votes, cut.bit, islandRegions);
                }
            }
        }

        void partition(const std::vector<BoundVertex>& input, std::vector<std::vector<BoundVertex>>& output,
            PartitionScratch& scratch, std::vector<std::vector<CutSegment>>* segments = nullptr) const
        {
            unsigned anyDetached = 0, allDetached = ~0u;
            for (const auto& vertex : input)
                for (const auto index : vertex.indices)
                    if (index < islandRegions.size())
                    {
                        anyDetached |= islandRegions[index];
                        allDetached &= islandRegions[index];
                    }
            if (!anyDetached)
            {
                append(output[0], input);
                return;
            }
            if (anyDetached == allDetached)
            {
                for (std::size_t ci = 0; ci < cuts.size(); ++ci)
                    if (allDetached & cuts[ci].bit)
                    {
                        append(output[ci + 1], input);
                        return;
                    }
            }
            scratch.body = input;
            const auto* positions = static_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray());
            for (std::size_t ci = 0; ci < cuts.size() && !scratch.body.empty(); ++ci)
            {
                const auto& cut = cuts[ci];
                osg::Vec3f normal = cut.normal;
                if (!(anyDetached & cut.bit))
                    continue;
                if (allDetached & cut.bit)
                {
                    append(output[ci + 1], scratch.body);
                    return;
                }
                const unsigned index = input.front().indices.front();
                if ((((*positions)[index] - cut.center) * normal >= 0.f) != bool(islandRegions[index] & cut.bit))
                    normal = -normal;
                if (segments)
                    for (std::size_t i = 1; i + 1 < scratch.body.size(); ++i)
                        appendCutSegment({ scratch.body[0].vertex.p, scratch.body[i].vertex.p, scratch.body[i + 1].vertex.p },
                            cut.center, normal, (*segments)[ci]);
                clipInto(scratch.body, cut.center, normal, 1, int(ci), scratch.detached);
                append(output[ci + 1], scratch.detached);
                clipInto(scratch.body, cut.center, normal, 0, int(ci), scratch.retained);
                scratch.body.swap(scratch.retained);
            }
            append(output[0], scratch.body);
        }
    };
    class LimbSeveringGeometry::Surface final : public CutSurface
    {
    public:
        Surface() = default;
        Surface(const Surface& copy, const osg::CopyOp& op)
            : CutSurface(copy, op), source(copy.source), vertices(copy.vertices), side(copy.side), decal(copy.decal)
        {
        }
        META_Object(MWRender, Surface)

        std::shared_ptr<Source> source;
        std::vector<BoundVertex> vertices;
        osg::BoundingBoxf worldBounds;
        unsigned side = 0;
        bool decal = false;
        mutable std::uint64_t lastSourceRevision = 0;

        bool isPoseUnchanged(unsigned frame) const override
        {
            std::lock_guard sourceLock(source->mutex);
            if (!source->isPoseUnchanged(side, frame, source->bones))
                return false;
            return side < source->poseRevision.size()
                && source->poseRevision[side] != 0
                && source->poseRevision[side] == lastSourceRevision;
        }

        bool pose(osg::Geometry* buffer, unsigned frame) const override
        {
            std::lock_guard sourceLock(source->mutex);
            osg::Matrixd localToLocal;
            const auto sampled = source->sample(side, frame, source->bones, {}, &localToLocal);
            if (sampled)
            {
                const auto* p = dynamic_cast<const osg::Vec3Array*>(sampled->getVertexArray());
                const auto* n = dynamic_cast<const osg::Vec3Array*>(sampled->getNormalArray());
                const auto* t = dynamic_cast<const osg::Vec4Array*>(sampled->getTexCoordArray(7));
                auto* outP = dynamic_cast<osg::Vec3Array*>(buffer->getVertexArray());
                auto* outN = dynamic_cast<osg::Vec3Array*>(buffer->getNormalArray());
                auto* outT = dynamic_cast<osg::Vec4Array*>(buffer->getTexCoordArray(7));
                if (!p || !outP || outP->size() < vertices.size())
                    return false;
                const bool hasOutN = outN && outN->size() >= vertices.size() && n && n->size() == p->size();
                const bool hasOutT = outT && outT->size() >= vertices.size() && t && t->size() == p->size();
                for (std::size_t i = 0; i < vertices.size(); ++i)
                {
                    const auto& vertex = vertices[i];
                    // Rigid seams follow their cap. Articulated seams
                    // use the same interpolants as the surrounding skin.
                    if (source->rigidRim(vertex))
                    {
                        const auto transform = source->boundaryTransform(vertex, side, source->bones, localToLocal);
                        (*outP)[i] = vertex.vertex.p * transform;
                        if (outN && outN->size() >= vertices.size())
                        {
                            (*outN)[i] = osg::Matrixd::transform3x3(vertex.vertex.n, transform);
                            (*outN)[i].normalize();
                        }
                        if (outT && outT->size() >= vertices.size())
                        {
                            const auto& tangent = vertex.vertex.tex[7];
                            auto xyz = osg::Matrixd::transform3x3(
                                osg::Vec3f(tangent.x(), tangent.y(), tangent.z()), transform);
                            xyz.normalize();
                            (*outT)[i] = osg::Vec4f(xyz, tangent.w());
                        }
                        continue;
                    }
                    if (!validIndices(p->size(), vertex))
                        continue;
                    (*outP)[i] = interpolate(*p, vertex) * localToLocal;
                    if (hasOutN)
                    {
                        (*outN)[i] = osg::Matrixd::transform3x3(interpolate(*n, vertex), localToLocal);
                        (*outN)[i].normalize();
                    }
                    if (hasOutT)
                    {
                        osg::Vec4f tangent;
                        for (unsigned j = 0; j < 3; ++j)
                            tangent += (*t)[vertex.indices[j]] * vertex.weights[j];
                        auto xyz = osg::Matrixd::transform3x3(
                            osg::Vec3f(tangent.x(), tangent.y(), tangent.z()), localToLocal);
                        xyz.normalize();
                        (*outT)[i] = osg::Vec4f(xyz, tangent.w());
                    }
                }
                outP->dirty();
                if (outN)
                    outN->dirty();
                if (outT)
                    outT->dirty();
                buffer->dirtyBound();
                if (frame != CutSurface::sQuery && side < source->poseRevision.size())
                    lastSourceRevision = source->poseRevision[side];
                return true;
            }
            return false;
        }
    };

    namespace
    {
        void setSurfaceData(CutSurface* result, osg::Geometry* geometry, osg::StateSet* state)
        {
            result->setVertexArray(geometry->getVertexArray());
            result->setNormalArray(geometry->getNormalArray(), osg::Array::BIND_PER_VERTEX);
            result->setColorArray(geometry->getColorArray(), osg::Array::BIND_PER_VERTEX);
            for (unsigned unit = 0; unit < 8; ++unit)
                if (geometry->getTexCoordArray(unit))
                    result->setTexCoordArray(unit, geometry->getTexCoordArray(unit));
            result->setPrimitiveSetList(geometry->getPrimitiveSetList());
            result->setStateSet(state);
            result->setUseDisplayList(false);
            result->setUseVertexBufferObjects(true);
            result->setCullingActive(false);
        }

        // A single animal skin may bend at several joints inside one
        // physical limb. Sample the *same* edge interpolants for the cap
        // and the skin, including on the retained side of the joint.
        class SkinCap final : public CutSurface
        {
        public:
            using Source = LimbSeveringGeometry::Source;
            struct Link
            {
                std::size_t output;
                std::array<unsigned, 3> indices;
                osg::Vec3f weights;
            };
            struct Derived
            {
                std::size_t output;
                std::vector<std::pair<std::size_t, float>> terms;
            };
            std::map<std::shared_ptr<Source>, std::vector<Link>> mLinks;
            std::vector<Derived> mDerived;
            std::string mAnchor;
            unsigned mRegion = 0;
            mutable std::vector<std::uint64_t> mLastSourceRevisions;
            mutable osg::Matrixf mLastAnchorMatrix;
            mutable bool mHasCachedAnchor = false;

            SkinCap() = default;
            SkinCap(const SkinCap& copy, const osg::CopyOp& op)
                : CutSurface(copy, op), mLinks(copy.mLinks), mDerived(copy.mDerived), mAnchor(copy.mAnchor), mRegion(copy.mRegion)
            {
            }
            META_Object(MWRender, SkinCap)

            bool isPoseUnchanged(unsigned frame) const override
            {
                if (!mHasCachedAnchor || mLinks.empty() || mLastSourceRevisions.size() != mLinks.size())
                    return false;
                const auto bone = mLinks.begin()->first->bones(mAnchor);
                if (!bone || std::memcmp(bone->ptr(), mLastAnchorMatrix.ptr(), sizeof(osg::Matrixf)) != 0)
                    return false;
                std::size_t idx = 0;
                for (const auto& [source, _] : mLinks)
                {
                    std::lock_guard lock(source->mutex);
                    if (!source->isPoseUnchanged(mRegion, frame, source->bones))
                        return false;
                    if (mRegion >= source->poseRevision.size() || source->poseRevision[mRegion] == 0
                        || source->poseRevision[mRegion] != mLastSourceRevisions[idx])
                        return false;
                    ++idx;
                }
                return true;
            }

            bool pose(osg::Geometry* buffer, unsigned frame) const override
            {
                if (mLinks.empty() || !buffer)
                    return false;
                auto* points = dynamic_cast<osg::Vec3Array*>(buffer->getVertexArray());
                auto* normals = dynamic_cast<osg::Vec3Array*>(buffer->getNormalArray());
                const auto bone = mLinks.begin()->first->bones(mAnchor);
                if (!bone || !points || !normals || normals->size() < points->size())
                    return false;
                osg::Matrixd inverse;
                if (!inverse.invert(*bone))
                    return false;
                std::vector<std::uint64_t> revs;
                if (frame != CutSurface::sQuery)
                    revs.reserve(mLinks.size());
                for (const auto& [source, links] : mLinks)
                {
                    std::lock_guard lock(source->mutex);
                    const auto sampled = source->sample(mRegion, frame, source->bones);
                    if (!sampled)
                        return false;
                    if (frame != CutSurface::sQuery)
                        revs.push_back(mRegion < source->poseRevision.size() ? source->poseRevision[mRegion] : 0);
                    const auto* skin = dynamic_cast<const osg::Vec3Array*>(sampled->getVertexArray());
                    if (!skin)
                        return false;
                    for (const auto& link : links)
                        if (link.output < points->size() && validIndices(skin->size(), link))
                            (*points)[link.output] = interpolate(*skin, link) * inverse;
                }
                for (const auto& derived : mDerived)
                {
                    if (derived.output >= points->size())
                        continue;
                    osg::Vec3f pos;
                    for (const auto& [src, w] : derived.terms)
                        if (src < points->size())
                            pos += (*points)[src] * w;
                    (*points)[derived.output] = pos;
                }
                for (std::size_t i = 0; i + 2 < points->size(); i += 3)
                {
                    auto n = ((*points)[i + 1] - (*points)[i]) ^ ((*points)[i + 2] - (*points)[i]);
                    if (n.normalize() > 0.f)
                        (*normals)[i] = (*normals)[i + 1] = (*normals)[i + 2] = n;
                }
                points->dirty();
                normals->dirty();
                buffer->dirtyBound();
                if (frame != CutSurface::sQuery)
                {
                    mLastAnchorMatrix = *bone;
                    mHasCachedAnchor = true;
                    mLastSourceRevisions = std::move(revs);
                }
                return true;
            }
        };

        osg::ref_ptr<osg::Geometry> skinCap(osg::Geometry* geometry, const std::vector<Vertex>& cap,
            const std::vector<osg::ref_ptr<LimbSeveringGeometry::Surface>>& surfaces, int cutIndex,
            unsigned region, const std::string& anchor)
        {
            osg::ref_ptr<SkinCap> result = new SkinCap;
            result->mAnchor = anchor;
            result->mRegion = region;
            struct RimPoint
            {
                const BoundVertex* vertex;
                const std::shared_ptr<SkinCap::Source>* source;
            };
            // Find the original triangle on either side of the seam. A
            // second cut can move part of the border to a third region.
            // Prefer vertices on this side when two materials overlap.
            std::vector<RimPoint> rim;
            for (const bool local : { true, false })
                for (const auto& surface : surfaces)
                    if ((surface->side == region) == local && !surface->decal)
                        for (const auto& vertex : surface->vertices)
                            if (vertex.fixedCut == cutIndex)
                                rim.push_back({ &vertex, &surface->source });
            if (rim.empty())
                return geometry; // Separate modular pieces have no shared skin.

            std::vector<bool> linked(cap.size(), false);
            std::vector<std::size_t> uniqueLinked;
            const auto recordLinked = [&](std::size_t idx) {
                linked[idx] = true;
                if (std::none_of(uniqueLinked.begin(), uniqueLinked.end(), [&](std::size_t prev) {
                        return (cap[prev].p - cap[idx].p).length2() < .0001f;
                    }))
                    uniqueLinked.push_back(idx);
            };
            for (std::size_t i = 0; i < cap.size(); ++i)
            {
                const auto match = std::find_if(rim.begin(), rim.end(), [&](const RimPoint& p) {
                    return (p.vertex->vertex.p - cap[i].p).length2() < .0001f;
                });
                if (match != rim.end())
                {
                    const auto& v = *match->vertex;
                    result->mLinks[*match->source].push_back({ i, v.indices, v.weights });
                    recordLinked(i);
                    continue;
                }
                // Tessellation and the diagonal of an already clipped
                // polygon can introduce new points between rim vertices.
                // Recover the skin weights in the original triangle.
                for (const auto& candidate : rim)
                {
                    const auto& source = *candidate.source;
                    const auto& tri = candidate.vertex->indices;
                    const auto* points = source->snapshot.geometry
                        ? dynamic_cast<const osg::Vec3Array*>(source->snapshot.geometry->getVertexArray())
                        : nullptr;
                    if (!points || !validIndices(points->size(), *candidate.vertex))
                        continue;
                    const osg::Vec3d a = (*points)[tri[0]], ab = osg::Vec3d((*points)[tri[1]]) - a,
                        ac = osg::Vec3d((*points)[tri[2]]) - a, ap = osg::Vec3d(cap[i].p) - a;
                    const auto normal = ab ^ ac;
                    const double area2 = normal.length2();
                    if (area2 < 1e-14 || std::abs(normal * ap) > .01 * std::sqrt(area2))
                        continue;
                    const double b = ((ap ^ ac) * normal) / area2;
                    const double c = ((ab ^ ap) * normal) / area2;
                    if (b < -.0001 || c < -.0001 || b + c > 1.0001)
                        continue;
                    result->mLinks[source].push_back({ i, tri, osg::Vec3f(1. - b - c, b, c) });
                    recordLinked(i);
                    break;
                }
            }
            if (result->mLinks.empty() || uniqueLinked.empty())
                return geometry;
            // Interior fan centers or tessellator Steiner vertices are not on a rim
            // triangle. Bind them to angularly-binned (8 octants) nearest linked rim
            // vertices so unevenly subdivided custom meshes (e.g. Better Bodies /
            // Robert's Bodies) never cluster all weights onto one narrow arc.
            constexpr std::size_t MaxDerivedRimTerms = 8;
            osg::Vec3f capNormal(0.f, 0.f, 1.f);
            for (std::size_t ti = 0; ti + 2 < cap.size(); ti += 3)
            {
                auto n = (cap[ti + 1].p - cap[ti].p) ^ (cap[ti + 2].p - cap[ti].p);
                if (n.normalize() > 1e-5f)
                {
                    capNormal = n;
                    break;
                }
            }
            osg::Vec3f axisU = (std::abs(capNormal.z()) < 0.9f ? osg::Z_AXIS : osg::X_AXIS) ^ capNormal;
            if (axisU.normalize() < 1e-5f)
                axisU = osg::X_AXIS;
            osg::Vec3f axisV = capNormal ^ axisU;
            axisV.normalize();

            std::vector<std::pair<float, std::size_t>> candidates;
            candidates.reserve(uniqueLinked.size());
            std::vector<std::pair<float, std::size_t>> selected;
            selected.reserve(MaxDerivedRimTerms);
            for (std::size_t i = 0; i < cap.size(); ++i)
            {
                if (linked[i])
                    continue;
                std::array<float, MaxDerivedRimTerms> octantDist2;
                octantDist2.fill(std::numeric_limits<float>::infinity());
                std::array<std::size_t, MaxDerivedRimTerms> octantSrc{};
                std::array<bool, MaxDerivedRimTerms> octantUsed{};
                candidates.clear();
                for (std::size_t src : uniqueLinked)
                {
                    const osg::Vec3f delta = cap[src].p - cap[i].p;
                    const float dist2 = delta.length2();
                    candidates.emplace_back(dist2, src);
                    const float u = delta * axisU;
                    const float v = delta * axisV;
                    if (u * u + v * v > 1e-10f)
                    {
                        const double angle = std::atan2(static_cast<double>(v), static_cast<double>(u));
                        const std::size_t oct = static_cast<std::size_t>(
                            std::clamp(static_cast<int>(std::floor((angle + osg::PI) * (4.0 / osg::PI))), 0, 7));
                        if (!octantUsed[oct] || dist2 < octantDist2[oct])
                        {
                            octantUsed[oct] = true;
                            octantDist2[oct] = dist2;
                            octantSrc[oct] = src;
                        }
                    }
                }
                selected.clear();
                for (std::size_t oct = 0; oct < MaxDerivedRimTerms; ++oct)
                    if (octantUsed[oct])
                        selected.emplace_back(octantDist2[oct], octantSrc[oct]);
                if (selected.size() < MaxDerivedRimTerms && candidates.size() > selected.size())
                {
                    std::sort(candidates.begin(), candidates.end(),
                        [](const auto& a, const auto& b) { return a.first < b.first; });
                    for (const auto& [dist2, src] : candidates)
                    {
                        if (selected.size() >= MaxDerivedRimTerms)
                            break;
                        if (std::none_of(selected.begin(), selected.end(),
                                [src](const auto& entry) { return entry.second == src; }))
                            selected.emplace_back(dist2, src);
                    }
                }
                SkinCap::Derived derived{ i, {} };
                derived.terms.reserve(selected.size());
                float totalWeight = 0.f;
                for (const auto& [dist2, src] : selected)
                {
                    const float w = 1.f / (dist2 + 1e-4f);
                    derived.terms.emplace_back(src, w);
                    totalWeight += w;
                }
                if (totalWeight > 0.f)
                {
                    for (auto& [src, w] : derived.terms)
                        w /= totalWeight;
                    result->mDerived.push_back(std::move(derived));
                }
            }
            setSurfaceData(result, geometry, geometry->getStateSet());
            return result;
        }

        osg::ref_ptr<LimbSeveringGeometry::Surface> makeSurface(const std::shared_ptr<LimbSeveringGeometry::Source>& source,
            std::vector<BoundVertex> bound, unsigned side, osg::StateSet* state,
            const std::array<int, 8>& texDimensions = {}, bool decal = false)
        {
            const osg::Matrixd& toLocal = source->initialInverse[side];
            osg::ref_ptr<LimbSeveringGeometry::Surface> result = new LimbSeveringGeometry::Surface;
            osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec3Array> normals = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec2Array> uv = new osg::Vec2Array;
            osg::ref_ptr<osg::Vec4Array> color = new osg::Vec4Array;
            positions->reserve(bound.size());
            normals->reserve(bound.size());
            uv->reserve(bound.size());
            color->reserve(bound.size());
            osg::BoundingBoxf bounds;
            for (const auto& bv : bound)
            {
                const auto& v = bv.vertex;
                bounds.expandBy(v.p);
                positions->push_back(v.p * toLocal);
                auto n = osg::Matrixd::transform3x3(v.n, toLocal);
                n.normalize();
                normals->push_back(n);
                uv->push_back(v.uv);
                color->push_back(v.color);
            }
            result->setVertexArray(positions);
            result->setNormalArray(normals, osg::Array::BIND_PER_VERTEX);
            result->setTexCoordArray(0, uv);
            result->setColorArray(color, osg::Array::BIND_PER_VERTEX);
            for (unsigned unit = 0; unit < texDimensions.size(); ++unit)
            {
                if (!texDimensions[unit])
                    continue;
                if (texDimensions[unit] == 2)
                {
                    osg::ref_ptr<osg::Vec2Array> t2 = new osg::Vec2Array;
                    t2->reserve(bound.size());
                    for (const auto& bv : bound)
                        t2->push_back(osg::Vec2f(bv.vertex.tex[unit].x(), bv.vertex.tex[unit].y()));
                    result->setTexCoordArray(unit, t2);
                }
                else if (texDimensions[unit] == 3)
                {
                    osg::ref_ptr<osg::Vec3Array> t3 = new osg::Vec3Array;
                    t3->reserve(bound.size());
                    for (const auto& bv : bound)
                        t3->push_back(osg::Vec3f(bv.vertex.tex[unit].x(), bv.vertex.tex[unit].y(), bv.vertex.tex[unit].z()));
                    result->setTexCoordArray(unit, t3);
                }
                else
                {
                    osg::ref_ptr<osg::Vec4Array> t4 = new osg::Vec4Array;
                    t4->reserve(bound.size());
                    for (const auto& bv : bound)
                    {
                        auto t = bv.vertex.tex[unit];
                        if (unit == 7 && texDimensions[unit] == 4)
                        {
                            auto xyz = osg::Matrixd::transform3x3(osg::Vec3f(t.x(), t.y(), t.z()), toLocal);
                            xyz.normalize();
                            t = osg::Vec4f(xyz, t.w());
                        }
                        t4->push_back(t);
                    }
                    result->setTexCoordArray(unit, t4);
                }
            }
            result->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, bound.size()));
            result->setStateSet(state);
            result->setUseDisplayList(false);
            result->setUseVertexBufferObjects(true);
            result->setCullingActive(false);
            result->source = source;
            result->vertices = std::move(bound);
            result->worldBounds = bounds;
            result->side = side;
            result->decal = decal;
            return result;
        }
    }

    namespace
    {
        // Convex seam closure is deliberately a fallback: modular Bethesda body
        // parts may end at the joint, or leave a small open clothing seam. Such a
        // mesh still has a useful cut; it must not disable the combat outcome.
        std::vector<osg::Vec3f> projectedHull(const std::vector<osg::Vec3f>& points,
            const osg::Vec3f& center, const osg::Vec3f& u, const osg::Vec3f& v)
        {
            struct Point { osg::Vec2f xy; osg::Vec3f original; };
            std::vector<Point> ordered;
            for (const auto& p : points) ordered.push_back({ { (p - center) * u, (p - center) * v }, p });
            std::sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) {
                return a.xy.x() < b.xy.x() || (a.xy.x() == b.xy.x() && a.xy.y() < b.xy.y());
            });
            ordered.erase(std::unique(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) {
                return (a.xy - b.xy).length2() < 1e-8f;
            }), ordered.end());
            if (ordered.size() < 3) return {};
            const auto cross = [](const Point& a, const Point& b, const Point& c) {
                const auto x = b.xy - a.xy, y = c.xy - a.xy;
                return x.x() * y.y() - x.y() * y.x();
            };
            std::vector<Point> hull;
            for (const auto& p : ordered)
            {
                while (hull.size() > 1 && cross(hull[hull.size() - 2], hull.back(), p) <= 0) hull.pop_back();
                hull.push_back(p);
            }
            const auto lower = hull.size();
            for (auto p = ordered.rbegin() + 1; p != ordered.rend(); ++p)
            {
                while (hull.size() > lower && cross(hull[hull.size() - 2], hull.back(), *p) <= 0) hull.pop_back();
                hull.push_back(*p);
            }
            hull.pop_back();
            std::vector<osg::Vec3f> result;
            for (const auto& p : hull) result.push_back(p.original);
            return result;
        }
    }

    osg::ref_ptr<osg::Node> LimbSeveringGeometry::visibilityTarget(const osg::NodePath& path)
    {
        if (path.size() < 2)
            return {};
        auto* drawable = path.back();
        auto* parent = path[path.size() - 2]->asGroup();
        if (!parent || !drawable)
            return {};
        // Static drawables are shared with the NIF template and other
        // actors. Change only this instance's mask, keeping the drawable
        // identity and arrays intact for the skin and its existing decals.
        struct Instance final : osg::Group {};
        if (dynamic_cast<Instance*>(parent))
            return parent;
        if (drawable->getNumParents() < 2)
            return drawable;
        osg::ref_ptr<Instance> instance = new Instance;
        instance->addChild(drawable);
        if (!parent->replaceChild(drawable, instance))
            return {};
        return instance;
    }

    LimbSeveringGeometry::LimbSeveringGeometry() = default;
    LimbSeveringGeometry::~LimbSeveringGeometry() { restore(); }

    void LimbSeveringGeometry::restore()
    {
        if (committed)
            for (const auto& [node, oldMask] : originals) node->setNodeMask(oldMask);
        // Staged, hidden attachments are also removed after a failed publication.
        for (const auto& region : regions)
            while (region->getNumParents()) region->getParent(0)->removeChild(region);
        for (const auto& cut : cuts)
            for (const auto& cap : cut.caps)
                while (cap->getNumParents()) cap->getParent(0)->removeChild(cap);
        for (auto& hand : hands)
            if (hand)
                while (hand->getNumParents()) hand->getParent(0)->removeChild(hand);
        committed = false;
    }

    bool LimbSeveringGeometry::Cut::applyFrame()
    {
        distance = frame.distance;
        normal = osg::Matrixf::transform3x3(frame.normalInParent, parentWorld);
        if (normal.normalize() < .001f)
            return false;
        center = (bit == Head ? parentWorld : childWorld).getTrans() + normal * distance;
        return true;
    }

    bool LimbSeveringGeometry::placeCuts(std::vector<Cut>& cuts, unsigned fresh, unsigned seed, float strength,
        float offset, float scale, bool animal)
    {
        if ((fresh & 3u) == 3u)
        {
            // Recompute the same joint-relative height on both legs even if
            // only one knee was bent at impact.
            if (cuts.size() < 2)
                return false;
            Cut* left = nullptr;
            Cut* right = nullptr;
            for (auto& cut : cuts)
            {
                if (cut.bit == 1u)
                    left = &cut;
                else if (cut.bit == 2u)
                    right = &cut;
            }
            if (!left || !right || !(left->length > 1e-6f) || !(right->length > 1e-6f))
                return false;
            const auto variation = CutVariation::sample(seed, 3u);
            const float fraction = std::clamp(std::max(left->distance / left->length, right->distance / right->length)
                    + .08f * (variation.height * strength + offset), .035f, animal ? .88f : .35f);
            std::array<osg::Vec3f, 2> normals;
            std::array<float, 2> distances;
            if (!variation.paired({ left->childWorld.getTrans(), left->normal, left->length },
                    { right->childWorld.getTrans(), right->normal, right->length }, fraction, .22f * strength,
                    normals, distances))
                return false;
            left->normal = normals[0];
            left->distance = distances[0];
            right->normal = normals[1];
            right->distance = distances[1];
        }
        for (auto& cut : cuts)
        {
            if (!(fresh & cut.bit))
                continue;
            if (!(cut.bit & 3u) || (fresh & 3u) != 3u)
            {
                const auto variation = CutVariation::sample(seed, cut.bit);
                const auto reference = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), cut.parentWorld);
                const float slope = cut.narrowWaist ? .055f : cut.bit == Head ? .13f : .23f;
                if (!(cut.bit & Hands))
                    cut.normal = variation.tilt(cut.normal, reference, slope * strength);
                const float delta = variation.height * strength
                    + (animal && (cut.bit & Limbs) ? offset : std::min(offset, cut.bit == Head ? 2.f : 1.5f));
                if (cut.bit == Waist)
                    cut.distance += delta * std::min(.075f * cut.length * (cut.narrowWaist ? .25f : 1.f), 3.5f * scale);
                else if (cut.bit == Head)
                    cut.distance += delta * cut.length * .09f;
                else if (cut.bit & Hands)
                    cut.distance += offset * .06f * cut.length;
                else if (cut.bit & 12u)
                {
                    cut.distance += delta * std::min(.125f * cut.length, .29f * cut.distance);
                    if (animal)
                        cut.distance = std::clamp(cut.distance, .12f * cut.length, 1.1f * cut.length);
                }
                else
                    cut.distance = std::clamp(cut.distance + delta * cut.length * (animal ? .09f : .065f),
                        .025f * cut.length, (animal ? .88f : .35f) * cut.length);
            }
            cut.frame.distance = cut.distance;
            osg::Matrixd parentInv;
            if (!parentInv.invert(cut.parentWorld))
                return false;
            cut.frame.normalInParent = osg::Matrixd::transform3x3(cut.normal, parentInv);
            // Round-trip the joint frame before choosing the contour. A
            // vertex exactly on its edge must classify the same after a
            // later cut, an equipment swap or loading the saved frame.
            if (cut.frame.normalInParent.normalize() < .001f || !cut.applyFrame())
                return false;
        }
        return true;
    }

    namespace
    {
        using Faces = std::vector<std::array<unsigned, 3>>;

        // A connected torso may be split over several drawables by NIF
        // materials or UV seams. Vote on the whole skin before clipping
        // individual materials. Otherwise a single piece can win every
        // vote on one flank and leave half of the waist open.
        bool classifyWaist(const std::vector<std::shared_ptr<LimbSeveringGeometry::Source>>& sources,
            const std::vector<Faces>& triangles, const LimbSeveringGeometry::Cut& cut)
        {
            std::vector<osg::Vec3f> vertices;
            Faces faces;
            std::vector<float> weights;
            std::vector<unsigned> protectedRegions;
            for (std::size_t n = 0; n < sources.size(); ++n)
            {
                const auto& source = *sources[n];
                if (!source.partitionSkin())
                    continue;
                const auto& points = *static_cast<const osg::Vec3Array*>(source.snapshot.geometry->getVertexArray());
                const auto offset = static_cast<unsigned>(vertices.size());
                vertices.insert(vertices.end(), points.begin(), points.end());
                for (const auto& tri : triangles[n])
                    if (tri[0] < points.size() && tri[1] < points.size() && tri[2] < points.size())
                        faces.push_back({ offset + tri[0], offset + tri[1], offset + tri[2] });

                std::vector<float> upper(points.size());
                for (const auto& [name, bone] : source.bonePoses)
                    for (unsigned region = bone.region; region; region = source.cuts[region - 1].parentRegion)
                        if (source.cuts[region - 1].bit == cut.bit)
                        {
                            source.rig->accumulateBoneWeights(name, upper);
                            break;
                        }
                weights.insert(weights.end(), upper.begin(), upper.end());
                // A folded hind knee can project forward through the waist
                // plane (Durzog). An edge within a limb is never a waist
                // seam, even when the limb shares the torso's drawable.
                for (const auto bits : source.distal)
                    protectedRegions.push_back(bits & (cut.bit | LimbSeveringGeometry::BelowWaist));
            }
            if (faces.empty())
                return true;
            std::vector<unsigned> regions(vertices.size());
            CutIslands islands(vertices, faces);
            islands.classify(vertices, cut.center, cut.normal, weights, cut.bit, regions, {}, protectedRegions);
            // Modular halves can meet at an open rim with no connecting
            // triangle. Leave those to the ordinary bone and rim handling.
            if (std::none_of(faces.begin(), faces.end(), [&](const auto& tri) {
                    return regions[tri[0]] != regions[tri[1]] || regions[tri[0]] != regions[tri[2]];
                }))
                return true;
            // A broad skin blend across the hips can bridge the trunk
            // while a separate drawable (e.g. a minotaur's belt) still
            // crosses the plane. Keep the trunk's original skin partition
            // if the extra links have pulled limbs onto the wrong side.
            for (std::size_t j = 0; j < regions.size(); ++j)
                if (protectedRegions[j] && (protectedRegions[j] & cut.bit) != regions[j])
                {
                    std::fill(regions.begin(), regions.end(), 0);
                    islands.classify(vertices, cut.center, cut.normal, weights, cut.bit, regions);
                    break;
                }
            // The wing membrane of a Winged Twilight joins the hips to
            // the fingers. Connectivity through that membrane can outvote
            // even an entire hand. If the graph contradicts an unambiguous
            // distal mesh, use joint-local clipping for this waist instead.
            std::size_t offset = 0;
            for (const auto& source : sources)
                if (source->partitionSkin())
                {
                    const auto patch = std::span(regions).subspan(offset, source->distal.size());
                    offset += patch.size();
                    unsigned fixed = cut.bit | LimbSeveringGeometry::BelowWaist;
                    for (unsigned bits : source->distal)
                        fixed &= bits;
                    if (fixed && std::ranges::any_of(patch, [&](unsigned bits) {
                            return (bits & cut.bit) != (fixed & cut.bit);
                        }))
                        return true;
                }
            // The unprotected pass can still put a folded hind leg on
            // the chest (nix-hound). That would make a later leg cut
            // impossible without moving the saved waist. Reject this
            // plane while we can still choose another one. NPC clothing
            // uses overlapping slots and is handled separately.
            if (sources.front()->snapshot.part < 0)
                for (std::size_t j = 0; j < regions.size(); ++j)
                    if (protectedRegions[j] && (protectedRegions[j] & cut.bit) != regions[j])
                        return false;

            std::size_t i = 0;
            for (const auto& source : sources)
                if (source->partitionSkin())
                {
                    source->islandCuts |= cut.bit;
                    for (auto& bits : source->islandRegions)
                        bits |= regions[i++];
                }
            return true;
        }
    }

    bool LimbSeveringGeometry::build(const std::vector<DecapitationGeometry::Snapshot>& snapshots,
        std::vector<Cut> requestedCuts, const BoneWorld& posedBones, const BoneWorld& liveBones,
        const BoneRegion& boneRegion, const BoneTargets& boneTargets, const BoneTargets& distalTargets,
        osg::StateSet* stumpCap, osg::StateSet* fragmentCap,
        float scale, std::string pelvisBone, unsigned islandMask)
    {
        failure = 2;
        failedCutBit = 0;
        const auto pelvis = posedBones(pelvisBone);
        if (!pelvis || snapshots.empty() || snapshots.size() > 256 || requestedCuts.empty() || requestedCuts.size() > 8)
            return false;
        const float safeScale = std::max(1.f, scale);
        const float maxGap = 3.f * safeScale;
        const float maxRadius = 40.f * safeScale;
        cuts = std::move(requestedCuts);
        anchors.push_back(std::move(pelvisBone));
        osg::Matrixd pelvisInv;
        if (!pelvisInv.invert(*pelvis))
            return false;
        inverse.push_back(pelvisInv);
        std::vector<osg::Matrixd> cutParentInverses;
        cutParentInverses.reserve(cuts.size());
        for (auto& cut : cuts)
        {
            cut.caps = { new osg::Group, new osg::Group };
            cut.surfaceRadii = {};
            if (!finite(cut.center) || !finite(cut.normal) || std::abs(cut.normal.length2() - 1) > 1e-4f)
                return false;
            const unsigned parent = boneRegion(cut.parent);
            const unsigned region = static_cast<unsigned>(anchors.size());
            if (!cut.bit || (mask & cut.bit) || (parent && (parent <= region || parent > cuts.size())))
                return false;
            osg::Matrixd parentInv;
            osg::Matrixd childInv;
            if (!parentInv.invert(cut.parentWorld) || !childInv.invert(cut.childWorld))
                return false;
            cut.parentBit = parent ? cuts[parent - 1].bit : 0u;
            mask |= cut.bit;
            anchors.push_back(cut.child);
            inverse.push_back(childInv);
            cutParentInverses.push_back(parentInv);
        }
        islandMask &= mask;
        for (const auto& name : anchors)
        {
            osg::ref_ptr<osg::Group> region = new osg::Group;
            region->setName("Brutal Limb Surface " + name);
            region->setCullingActive(false);
            regions.push_back(region);
        }
        using LoopSet = std::pair<std::vector<osg::Vec3f>, std::vector<std::vector<int>>>;
        std::vector<std::vector<LoopSet>> closedLoopSets(cuts.size());
        std::array<float, 4> distalSkin{}, retainedSkin{};
        unsigned continuous = 0;
        std::vector<std::vector<CutSegment>> openSegments(cuts.size()), allSegments(cuts.size());
        std::vector<std::vector<CutSegment>> alphaSkin(cuts.size());
        std::vector<std::vector<std::vector<CutSegment>>> perMeshOpenSegments(cuts.size());
        std::vector<DecapitationGeometry::HelmetSurface> helmets;
        std::vector<Faces> faces;
        faces.reserve(snapshots.size());
        std::size_t totalVertices = 0;
        for (const auto& snapshot : snapshots)
        {
            auto source = std::make_shared<Source>();
            source->snapshot = snapshot;
            for (auto* node : snapshot.sourcePath) source->sourcePath.emplace_back(node);
            source->snapshot.sourcePath.clear();
            source->bones = liveBones;
            source->anchors = anchors;
            source->initialInverse = inverse;
            source->toLocal.resize(regions.size());
            source->sampled.resize(regions.size());
            // Even if two planes meet, each clipped skin vertex must
            // follow its own triangle. Pinning the entire ring to a
            // single bone can stretch it across another moving joint.
            source->skinnedRims = islandMask;
            source->traversal.resize(regions.size(), ~0u);
            for (std::size_t ci = 0; ci < cuts.size(); ++ci)
            {
                const auto& cut = cuts[ci];
                source->cuts.push_back({ cut.bit, boneRegion(cut.parent), cut.parent, cut.child, cutParentInverses[ci],
                    inverse[ci + 1], cut.center, cut.normal });
            }
            source->rig = dynamic_cast<SceneUtil::RigGeometry*>(snapshot.sourceDrawable.get());
            auto* geometry = snapshot.geometry.get();
            const bool alphaDecor = snapshot.alphaDecor
                || DecapitationGeometry::isAlphaDecor(geometry->getStateSet(), snapshot.statePath);
            source->snapshot.alphaDecor = alphaDecor;
            const auto* positions = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray());
            if (!positions || positions->empty() || positions->size() > 65535
                || (totalVertices += positions->size()) > 524288 || snapshot.sourcePath.empty()) return false;
            source->targets.resize(positions->size());
            source->distal.resize(positions->size());
            source->owners.resize(positions->size());
            for (const auto& p : *positions) if (!finite(p)) return false;
            if (source->rig)
            {
                std::vector<float> above, below;
                if (mask & Waist)
                {
                    above.resize(positions->size());
                    below.resize(positions->size());
                }
                for (const auto& name : source->rig->getInfluencingBoneNames())
                {
                    const auto world = posedBones(name);
                    if (!world) { failure = 13; return false; }
                    const unsigned target = boneTargets(name), distal = distalTargets(name);
                    if ((mask & Waist) && (distal & (Waist | BelowWaist)))
                        source->rig->accumulateBoneWeights(name, (distal & Waist) ? above : below);
                    source->bonePoses.emplace(name, Source::BonePose{ *world, boneRegion(name), distal });
                    for (unsigned index : source->rig->getVerticesInfluencedBy(name))
                    {
                        if (index >= positions->size()) return false;
                        source->targets[index] |= target;
                        source->distal[index] |= (distal & ~(Waist | BelowWaist));
                        source->owners[index] |= 1u << boneRegion(name);
                    }
                }
                for (std::size_t i = 0; i < above.size(); ++i)
                {
                    if (above[i] > .5f && above[i] > below[i])
                        source->distal[i] |= Waist;
                    else if (below[i] > .5f && below[i] > above[i])
                        source->distal[i] |= BelowWaist;
                }
            }
            else
            {
                // Rigid armor can use a named body-part attachment below a bone.
                // Find its nearest actual skeleton bone rather than assuming pelvis.
                for (auto i = snapshot.sourcePath.rbegin(); i != snapshot.sourcePath.rend(); ++i)
                    if (!(*i)->getName().empty())
                    if (const auto world = posedBones((*i)->getName()))
                    {
                        source->rigidAnchor = (*i)->getName();
                        source->bonePoses.emplace(source->rigidAnchor,
                            Source::BonePose{ *world, boneRegion(source->rigidAnchor) });
                        break;
                    }
                if (source->rigidAnchor.empty()) { failure = 13; return false; }
                // Vanilla attaches the rigid neck to a separate "Neck"
                // node below Bip01 Neck, alongside the clavicles.
                const auto targets = boneTargets(source->rigidAnchor) | (snapshot.part == ESM::PRT_Neck ? Head : 0u);
                std::fill(source->targets.begin(), source->targets.end(), targets);
                std::fill(source->distal.begin(), source->distal.end(), distalTargets(source->rigidAnchor));
                std::fill(source->owners.begin(), source->owners.end(), 1u << boneRegion(source->rigidAnchor));
            }
            osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> triangles;
            geometry->accept(triangles);
            if (islandMask)
            {
                // A rigid claw or a separate skin fully owned by the foot
                // belongs to the limb even if a distant torso plane happens
                // to cross it. Only a shared skin needs graph partitioning.
                // Rigid NPC clothes can extend across their attachment
                // joint. Clip them at the same plane as the skin.
                if (source->rig || snapshot.part < 0)
                    source->islandCuts = islandMask & mask & ~(Head | Waist);
                source->islandRegions.resize(positions->size());
            }
            if (islandMask && !source->rig && snapshot.part < 0)
            {
                source->islandCuts |= islandMask & Waist;
                for (auto region = boneRegion(source->rigidAnchor); region; region = source->cuts[region - 1].parentRegion)
                    for (auto& vertex : source->islandRegions)
                        vertex |= cuts[region - 1].bit;
            }
            if ((islandMask & ~Waist) && source->partitionSkin())
            {
                const std::span<const osg::Vec3f> points(&positions->front(), positions->size());
                std::optional<CutIslands> islands;
                std::vector<float> weights(points.size());
                for (std::size_t ci = 0; ci < cuts.size(); ++ci)
                {
                    const auto& cut = cuts[ci];
                    // A modular neck and its overlapping chest skin may
                    // have less than half their weight on the head even at
                    // the very top (Better Bodies). Let classifyLocal cut
                    // both at the collar using their neck influences.
                    if (!(islandMask & cut.bit) || cut.bit == Waist || (cut.bit == Head && snapshot.part >= 0))
                        continue;
                    std::fill(weights.begin(), weights.end(), 0.f);
                    bool anyBoneInRegion = false;
                    for (const auto& [name, bone] : source->bonePoses)
                        for (unsigned region = bone.region; region != 0; region = source->cuts[region - 1].parentRegion)
                            if (region == ci + 1)
                            {
                                source->rig->accumulateBoneWeights(name, weights);
                                anyBoneInRegion = true;
                                break;
                            }
                    // Rigid decorations and modular parts attached by a
                    // single joint have no continuous skin across this cut.
                    const auto [low, high] = anyBoneInRegion
                        ? std::minmax_element(weights.begin(), weights.end())
                        : std::pair{ weights.begin(), weights.begin() };
                    const bool cutThroughPart = snapshot.part >= 0 && (cut.bit & Limbs)
                        && source->bonePoses.contains(cut.child);
                    if (anyBoneInRegion && *low >= .5f && !cutThroughPart)
                    {
                        // Remember this decision in classifyLocal as well.
                        // A separate jaw or tentacle can curl right back
                        // through the collar without joining the trunk.
                        source->islandCuts |= cut.bit;
                        for (auto& vertex : source->islandRegions)
                            vertex |= cut.bit;
                    }
                    else if (anyBoneInRegion && *high > .5f)
                    {
                        source->islandCuts |= cut.bit;
                        // Some necks and upper limbs are weighted mostly
                        // to the same bone on both sides of the plane.
                        // Give that bone's proximal skin to the stump.
                        // More distant bones keep their full influence.
                        std::vector<float> joint(points.size());
                        source->rig->accumulateBoneWeights(cut.child, joint);
                        std::vector<unsigned> protectedRegions;
                        if (cut.bit & Limbs)
                        {
                            // The same plane can pass through the belly
                            // between the knees. Keep edges outside this
                            // joint's influence together.
                            // A small foreleg influence on an animal's
                            // belly does not turn it into a second elbow.
                            const float limit = (cut.bit & 12u) && snapshot.part < 0 ? .2f : .0001f;
                            protectedRegions.resize(points.size());
                            for (std::size_t z = 0; z < points.size(); ++z)
                                if (weights[z] <= limit)
                                    protectedRegions[z] = 1;
                        }
                        else if (cut.protectForelegs)
                        {
                            // A pig's neck plane can cross the forelegs as
                            // well. On humanoids, joining the shoulders
                            // here would bridge the neck itself.
                            protectedRegions.resize(points.size());
                            for (std::size_t z = 0; z < points.size(); ++z)
                                if (!(source->targets[z] & Head))
                                    protectedRegions[z] = 1;
                        }
                        const float jointRadius = !cutThroughPart
                            ? std::clamp(cut.length * 1.5f, 8.f, 32.f) : 0.f;
                        if (!islands)
                            islands.emplace(points, triangles.triangles);
                        islands->classify(points, cut.center, cut.normal, weights, cut.bit, source->islandRegions, joint,
                            protectedRegions, jointRadius);
                        // A small isolated patch can cross the plane while
                        // the rest of the shin remains connected to the
                        // thigh. Require the majority of the weighted skin
                        // beyond the plane, including alpha-tested bodies
                        // (TR goblin shaman). Ignore a lone triangle.
                        if (snapshot.part < 0 && (cut.bit & Limbs))
                        {
                            float beyond = 0.f, retained = 0.f;
                            for (std::size_t z = 0; z < points.size(); ++z)
                                if (weights[z] > .5f && (points[z] - cut.center) * cut.normal > 0.f)
                                {
                                    beyond += weights[z];
                                    if (source->islandRegions[z] & cut.bit)
                                        retained += weights[z];
                                }
                            if (beyond > 3.f && retained < .5f * beyond)
                            {
                                failure = 4;
                                failedCutBit = cut.bit;
                                return false;
                            }
                        }
                        if (snapshot.part < 0 && !alphaDecor && std::any_of(triangles.triangles.begin(), triangles.triangles.end(),
                                [&](const auto& tri) {
                                    if (tri[0] >= weights.size() || tri[1] >= weights.size() || tri[2] >= weights.size())
                                        return false;
                                    const bool side = weights[tri[0]] > .5f;
                                    return side != (weights[tri[1]] > .5f) || side != (weights[tri[2]] > .5f);
                                }))
                            continuous |= cut.bit;
                    }
                    if (!alphaDecor && (cut.bit & Limbs))
                    {
                        // The ankle and toe can share a wide blend ring.
                        // A trace of toe influence on the ankle is not an
                        // entire toe vertex. Measure only the distal bones.
                        std::fill(weights.begin(), weights.end(), 0.f);
                        for (const auto& [name, bone] : source->bonePoses)
                            if (bone.distal & cut.bit)
                                source->rig->accumulateBoneWeights(name, weights);
                        const auto k = std::countr_zero(cut.bit);
                        for (std::size_t z = 0; z < points.size(); ++z)
                            if (weights[z] > 0.f)
                            {
                                distalSkin[k] += weights[z];
                                if (source->islandRegions[z] & cut.bit)
                                    retainedSkin[k] += weights[z];
                            }
                    }
                }
            }
            faces.emplace_back(std::move(triangles.triangles));
            sources.push_back(std::move(source));
        }
        if ((islandMask & Waist) && !classifyWaist(sources, faces, *find(Waist)))
        {
            failure = 4;
            failedCutBit = Waist;
            return false;
        }

        PartitionScratch scratch;

        for (std::size_t n = 0; n < sources.size(); ++n)
        {
            const auto& source = sources[n];
            const auto& snapshot = snapshots[n];
            const auto& triangles = faces[n];
            const bool alphaDecor = source->snapshot.alphaDecor;
            auto* geometry = snapshot.geometry.get();
            const auto* positions = static_cast<const osg::Vec3Array*>(geometry->getVertexArray());
            const auto* normals = dynamic_cast<const osg::Vec3Array*>(geometry->getNormalArray());
            const auto* colors = dynamic_cast<const osg::Vec4Array*>(geometry->getColorArray());
            std::vector<bool> usedVertices(positions->size(), false);
            for (const auto& tri : triangles)
                if (tri[0] < positions->size() && tri[1] < positions->size() && tri[2] < positions->size()
                    && (((*positions)[tri[1]] - (*positions)[tri[0]])
                           ^ ((*positions)[tri[2]] - (*positions)[tri[0]])).length2() > 1e-12f)
                {
                    usedVertices[tri[0]] = true;
                    usedVertices[tri[1]] = true;
                    usedVertices[tri[2]] = true;
                }
            source->clippableCuts = 0;
            for (std::size_t ci = 0; ci < cuts.size(); ++ci)
            {
                const auto& cut = cuts[ci];
                if (!(cut.bit & 12u))
                {
                    source->clippableCuts |= cut.bit;
                    continue;
                }
                // Sleeveless torso/cuirass/shoulder meshes can share armpit blend weights
                // with UpperArm while the arm itself is a separate mesh. Only surfaces with
                // dedicated arm vertices (unblended with region 0) extend across the bicep cut.
                const unsigned regionBit = 1u << (ci + 1);
                const unsigned parentBit = 1u << source->cuts[ci].parentRegion;
                for (std::size_t i = 0; i < positions->size(); ++i)
                    if (usedVertices[i] && (source->owners[i] & regionBit) && !(source->owners[i] & parentBit))
                    {
                        source->clippableCuts |= cut.bit;
                        break;
                    }
            }
            source->classifyLocal({ &positions->front(), positions->size() }, triangles);
            // A tilted collar can catch part of a hunched shoulder in
            // the same connected patch (Tribunal goblin officer). Reject
            // it before committing the neck. Moving the arm plane later
            // cannot free skin that already belongs to the head.
            if ((mask & Head) && snapshot.part < 0 && source->rig)
                for (std::size_t z = 0; z < positions->size(); ++z)
                    if (usedVertices[z] && (source->islandRegions[z] & Head)
                        && (source->distal[z] & ArmSkin) && !(source->targets[z] & Head))
                    {
                        failure = 4;
                        failedCutBit = Head;
                        return false;
                    }
            std::array<int, 8> dimensions{};
            std::array<const osg::Array*, 8> texArrays{};
            for (unsigned unit = 0; unit < 8; ++unit)
                if (const auto* array = geometry->getTexCoordArray(unit); array && array->getNumElements() == positions->size())
                {
                    texArrays[unit] = array;
                    if (dynamic_cast<const osg::Vec2Array*>(array)) dimensions[unit] = 2;
                    else if (dynamic_cast<const osg::Vec3Array*>(array)) dimensions[unit] = 3;
                    else if (dynamic_cast<const osg::Vec4Array*>(array)) dimensions[unit] = 4;
                }
            std::vector<std::vector<BoundVertex>> pieces(regions.size());
            std::vector<std::vector<CutSegment>> meshSegments(cuts.size());
            bool uniformRegion = true;
            unsigned uniformBits = 0;
            bool hasUsedVertex = false;
            for (std::size_t i = 0; i < positions->size(); ++i)
            {
                if (!usedVertices[i])
                    continue;
                const unsigned bits = i < source->islandRegions.size() ? source->islandRegions[i] : 0u;
                if (!hasUsedVertex)
                {
                    uniformBits = bits;
                    hasUsedVertex = true;
                }
                else if (bits != uniformBits)
                {
                    uniformRegion = false;
                    break;
                }
            }
            unsigned targetUniformRegion = 0;
            if (uniformRegion && uniformBits != 0u)
            {
                for (std::size_t ci = 0; ci < cuts.size(); ++ci)
                    if (uniformBits & cuts[ci].bit)
                    {
                        targetUniformRegion = static_cast<unsigned>(ci + 1);
                        break;
                    }
            }
            if (uniformRegion)
                pieces[targetUniformRegion].reserve(triangles.size() * 3);
            for (const auto& tri : triangles)
            {
                if (++sourceTriangles > 524288 || tri[0] >= positions->size()
                    || tri[1] >= positions->size() || tri[2] >= positions->size()) return false;
                if (uniformRegion)
                {
                    const auto& p0 = (*positions)[tri[0]];
                    const auto& p1 = (*positions)[tri[1]];
                    const auto& p2 = (*positions)[tri[2]];
                    if (((p1 - p0) ^ (p2 - p0)).length2() <= 1e-12f)
                        continue;
                    osg::Vec3f face = (p1 - p0) ^ (p2 - p0);
                    face.normalize();
                    auto& out = pieces[targetUniformRegion];
                    for (unsigned j = 0; j < 3; ++j)
                    {
                        const auto index = tri[j];
                        Vertex vertex{ (*positions)[index], normals && normals->size() == positions->size() ? (*normals)[index] : face,
                            {}, colors && !colors->empty() ? (*colors)[colors->size() == positions->size() ? index : 0] : osg::Vec4f(1, 1, 1, 1) };
                        for (unsigned unit = 0; unit < 8; ++unit)
                        {
                            if (!dimensions[unit]) continue;
                            const auto* array = texArrays[unit];
                            if (dimensions[unit] == 2)
                            { const auto t = (*static_cast<const osg::Vec2Array*>(array))[index]; vertex.tex[unit].set(t.x(), t.y(), 0, 0); }
                            else if (dimensions[unit] == 3)
                                vertex.tex[unit] = osg::Vec4f((*static_cast<const osg::Vec3Array*>(array))[index], 0);
                            else if (dimensions[unit] == 4)
                                vertex.tex[unit] = (*static_cast<const osg::Vec4Array*>(array))[index];
                        }
                        vertex.uv.set(vertex.tex[0].x(), vertex.tex[0].y());
                        osg::Vec3f weight; weight[j] = 1;
                        out.push_back({ vertex, tri, weight, -1 });
                    }
                    continue;
                }
                scratch.input.clear();
                osg::Vec3f face = ((*positions)[tri[1]] - (*positions)[tri[0]]) ^ ((*positions)[tri[2]] - (*positions)[tri[0]]);
                face.normalize();
                for (unsigned j = 0; j < 3; ++j)
                {
                    const auto index = tri[j];
                    Vertex vertex{ (*positions)[index], normals && normals->size() == positions->size() ? (*normals)[index] : face,
                        {}, colors && !colors->empty() ? (*colors)[colors->size() == positions->size() ? index : 0] : osg::Vec4f(1, 1, 1, 1) };
                    for (unsigned unit = 0; unit < 8; ++unit)
                    {
                        if (!dimensions[unit]) continue;
                        const auto* array = texArrays[unit];
                        if (dimensions[unit] == 2)
                        { const auto t = (*static_cast<const osg::Vec2Array*>(array))[index]; vertex.tex[unit].set(t.x(), t.y(), 0, 0); }
                        else if (dimensions[unit] == 3)
                            vertex.tex[unit] = osg::Vec4f((*static_cast<const osg::Vec3Array*>(array))[index], 0);
                        else if (dimensions[unit] == 4)
                            vertex.tex[unit] = (*static_cast<const osg::Vec4Array*>(array))[index];
                    }
                    vertex.uv.set(vertex.tex[0].x(), vertex.tex[0].y());
                    osg::Vec3f weight; weight[j] = 1;
                    scratch.input.push_back({ vertex, tri, weight, -1 });
                }
                source->partition(scratch.input, pieces, scratch, &meshSegments);
            }
            if (!uniformRegion)
            {
                for (std::size_t ci = 0; ci < cuts.size(); ++ci)
                    if (!meshSegments[ci].empty())
                    {
                        if (alphaDecor)
                        {
                            if (snapshot.bodySkin)
                                alphaSkin[ci].insert(alphaSkin[ci].end(), meshSegments[ci].begin(), meshSegments[ci].end());
                            continue;
                        }
                        allSegments[ci].insert(allSegments[ci].end(), meshSegments[ci].begin(), meshSegments[ci].end());
                        std::vector<osg::Vec3f> meshPoints;
                        std::vector<std::vector<int>> meshLoops;
                        if (buildCutContours(meshSegments[ci], meshPoints, meshLoops) == 0)
                            closedLoopSets[ci].emplace_back(std::move(meshPoints), std::move(meshLoops));
                        else
                        {
                            openSegments[ci].insert(openSegments[ci].end(),
                                meshSegments[ci].begin(), meshSegments[ci].end());
                            perMeshOpenSegments[ci].push_back(std::move(meshSegments[ci]));
                        }
                    }
                // Only a new vertex on a cut contour may occur on both sides.
                // If an original vertex away from the seam has two owners,
                // a shared edge will open when the pieces move. A contour
                // vertex must also stay on one of its two pieces. A third
                // owner would pull the skin away from the cap at that joint.
                std::vector<unsigned> assigned(positions->size());
                for (unsigned region = 0; region < regions.size(); ++region)
                    for (const auto& vertex : pieces[region])
                        if (vertex.fixedCut < 0)
                        {
                            const unsigned k = vertex.weights.x() == 1.f ? 0 : vertex.weights.y() == 1.f ? 1 : 2;
                            assigned[vertex.indices[k]] |= 1u << region;
                        }
                        else if (region != unsigned(vertex.fixedCut + 1)
                            && region != source->cuts[vertex.fixedCut].parentRegion)
                            ++seamTearEdges;
                for (auto bits : assigned)
                    if (std::popcount(bits) > 1)
                        ++seamTearEdges;
            }
            for (unsigned region = 0; region < regions.size(); ++region)
                if (!pieces[region].empty())
                {
                    if (snapshot.helmet && region && cuts[region - 1].bit == Head)
                    {
                        // Only the inside of a closed helmet is repainted. Use
                        // the same neck footprint as the detached cap below.
                        auto& helmet = helmets.emplace_back(
                            DecapitationGeometry::HelmetSurface{ &snapshot, {}, dimensions });
                        for (const auto& vertex : pieces[region])
                            helmet.vertices.push_back(vertex.vertex);
                        continue;
                    }
                    auto surface = makeSurface(source, std::move(pieces[region]), region, geometry->getStateSet(), dimensions);
                    resultTriangles += surface->vertices.size() / 3;
                    articulatedSurfaces += bool(source->rig);
                    const auto* local = static_cast<const osg::Vec3Array*>(surface->getVertexArray());
                    osg::Matrixd world;
                    if (!world.invert(inverse[region]))
                        return false;
                    for (std::size_t i = 0; i < local->size(); ++i)
                        reconstructionError = std::max(reconstructionError,
                            ((*local)[i] * world - surface->vertices[i].vertex.p).length());
                    osg::ref_ptr<osg::Node> material = surface;
                    for (auto state = snapshot.statePath.rbegin(); state != snapshot.statePath.rend(); ++state)
                    {
                        osg::ref_ptr<osg::Group> group = new osg::Group;
                        group->setStateSet(new osg::StateSet(**state, osg::CopyOp::DEEP_COPY_USERDATA));
                        group->addChild(material);
                        material = group;
                    }
                    regions[region]->addChild(material);
                    surfaces.push_back(surface);
                }
        }
        std::vector<osg::ref_ptr<CutRim>> rims(regions.size());
        for (std::size_t ci = 0; ci < cuts.size(); ++ci)
        {
            // Detect an empty fragment before fitting its cap. The opposite
            // rim cannot be used as evidence that any distal skin survived.
            if (regions[ci + 1]->getNumChildren() == 0) { failure = 10; failedCutBit = cuts[ci].bit; return false; }
            auto& cut = cuts[ci];
            osg::Vec3f u = cut.normal ^ osg::Vec3f(0, 0, 1);
            if (u.length2() < .01f) u = cut.normal ^ osg::Vec3f(0, 1, 0);
            u.normalize();
            const osg::Vec3f v = cut.normal ^ u;
            std::vector<std::vector<CutSegment>> fallbackOpenMeshes;
            // A plane too close to the belly can leave the actual paw on
            // the trunk, clipping only a claw. Retry a neighbouring plane
            // unless the distal skin followed the detached joint.
            if (cut.bit & Limbs)
            {
                const auto k = std::countr_zero(cut.bit);
                if (distalSkin[k] > 3.f && retainedSkin[k] < .85f * distalSkin[k])
                {
                    failure = 4;
                    failedCutBit = cut.bit;
                    return false;
                }
            }
            // Some models (Dagoth Ur) use alpha testing on the entire
            // body. Prefer the actual skin intersection over an estimated
            // rim through nearby points on the hands or legs. Keep separate
            // transparent overlays out of an existing opaque section.
            if (allSegments[ci].empty() && !alphaSkin[ci].empty())
            {
                allSegments[ci] = alphaSkin[ci];
                openSegments[ci] = alphaSkin[ci];
                perMeshOpenSegments[ci].push_back(std::move(alphaSkin[ci]));
            }
            // A claw on a separate node does not prove that the paw
            // itself was separated. A continuous skin requires a real
            // intersection on this joint, never a floating substitute cap.
            if ((continuous & cut.bit) && allSegments[ci].empty())
            {
                failure = 4;
                failedCutBit = cut.bit;
                return false;
            }
            if (!openSegments[ci].empty())
            {
                std::vector<osg::Vec3f> mergedPoints;
                std::vector<std::vector<int>> mergedLoops;
                bool closed = buildCutContours(openSegments[ci], mergedPoints, mergedLoops) == 0;
                if (!closed && closeOpenCutChains(openSegments[ci], maxGap))
                    closed = buildCutContours(openSegments[ci], mergedPoints, mergedLoops) == 0;
                if (closed)
                    closedLoopSets[ci].emplace_back(std::move(mergedPoints), std::move(mergedLoops));
                else
                {
                    for (auto& meshSegs : perMeshOpenSegments[ci])
                    {
                        mergedPoints.clear();
                        mergedLoops.clear();
                        if (closeOpenCutChains(meshSegs, maxGap)
                            && buildCutContours(meshSegs, mergedPoints, mergedLoops) == 0)
                            closedLoopSets[ci].emplace_back(std::move(mergedPoints), std::move(mergedLoops));
                        else
                            fallbackOpenMeshes.push_back(std::move(meshSegs));
                    }
                }
            }
            std::vector<osg::Vec3f> points;
            std::vector<std::vector<int>> loops;
            std::vector<std::vector<osg::Vec3f>> rings;
            for (const auto& [setPoints, setLoops] : closedLoopSets[ci])
            {
                const int base = static_cast<int>(points.size());
                points.insert(points.end(), setPoints.begin(), setPoints.end());
                for (const auto& loop : setLoops)
                {
                    std::vector<int> shifted;
                    shifted.reserve(loop.size());
                    for (int idx : loop) shifted.push_back(base + idx);
                    loops.push_back(std::move(shifted));
                }
            }
            if (!loops.empty())
            {
                const auto xy = [&](int idx) {
                    const auto d = points[idx] - cut.center;
                    return osg::Vec2f(d * u, d * v);
                };
                const auto contains = [&](const std::vector<int>& loop, const osg::Vec2f& pt) {
                    bool inside = false;
                    for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
                    {
                        const auto a = xy(loop[i]), b = xy(loop[j]);
                        if ((a.y() > pt.y()) != (b.y() > pt.y())
                            && pt.x() < (b.x() - a.x()) * (pt.y() - a.y()) / (b.y() - a.y()) + a.x())
                            inside = !inside;
                    }
                    return inside;
                };
                std::vector<float> absAreas(loops.size(), 0.f);
                for (std::size_t li = 0; li < loops.size(); ++li)
                {
                    float aSum = 0.f;
                    for (std::size_t i = 0; i < loops[li].size(); ++i)
                    {
                        const auto a = xy(loops[li][i]), b = xy(loops[li][(i + 1) % loops[li].size()]);
                        aSum += a.x() * b.y() - b.x() * a.y();
                    }
                    absAreas[li] = std::abs(aSum);
                }
                for (std::size_t li = 0; li < loops.size(); ++li)
                {
                    bool nested = false;
                    for (std::size_t j = 0; j < loops.size(); ++j)
                        if (j != li && (absAreas[li] < absAreas[j] || (absAreas[li] == absAreas[j] && li > j))
                            && std::all_of(loops[li].begin(), loops[li].end(),
                                [&](int index) { return contains(loops[j], xy(index)); }))
                        {
                            nested = true;
                            break;
                        }
                    if (nested) continue;
                    std::vector<osg::Vec3f> ring;
                    for (int index : loops[li]) ring.push_back(points[index]);
                    rings.push_back(std::move(ring));
                }
            }
            else if (!allSegments[ci].empty())
            {
                // Other joints can remove part of a waist contour.
                // With only one cut, a wide opening after joining short
                // seams would instead hide a hole in the original torso.
                if (cut.bit == Waist && mask == Waist)
                {
                    failure = 4;
                    failedCutBit = cut.bit;
                    return false;
                }
                if (allSegments[ci].size() < 3)
                {
                    failure = 4;
                    failedCutBit = cut.bit;
                    return false;
                }
                points.clear();
                for (const auto& [a, b] : allSegments[ci]) { points.push_back(a); points.push_back(b); }
                auto hull = projectedHull(points, cut.center, u, v);
                std::vector<osg::Vec2f> hull2d;
                hull2d.reserve(hull.size());
                for (const auto& p : hull) hull2d.emplace_back((p - cut.center) * u, (p - cut.center) * v);
                const auto hm = measureCutRing2D(hull2d);
                const float maxBridge = std::max(10.f * safeScale, 0.92f * hm.maxWidth);
                if (hull.size() < 3 || hm.maxRadius > maxRadius
                    || !validateFallbackHull(hull, allSegments[ci], cut.center, u, v, safeScale, maxBridge, 0.45f))
                {
                    failure = 4;
                    failedCutBit = cut.bit;
                    return false;
                }
                rings.push_back(std::move(hull));
                ++seamFallbacks;
            }
            // If an open opaque sleeve/pauldron/wrap sub-mesh failed contour closing alongside an
            // already-closed inner limb ring, cap it via its projected hull (or combined outer hull
            // when only 1-2 scrap segments remain) so no open rim remains. Reject open sheets,
            // floating frills, or scraps that would bridge wide empty space.
            if (!rings.empty() && !fallbackOpenMeshes.empty())
            {
                float closedRadius = 0.f;
                float closedWidth = 0.f;
                for (const auto& ring : rings)
                {
                    std::vector<osg::Vec2f> poly;
                    poly.reserve(ring.size());
                    for (const auto& p : ring) poly.emplace_back((p - cut.center) * u, (p - cut.center) * v);
                    const auto rm = measureCutRing2D(poly);
                    closedRadius = std::max(closedRadius, rm.maxRadius);
                    closedWidth = std::max(closedWidth, rm.maxWidth);
                }
                bool needCombinedHull = false;
                for (const auto& meshSegs : fallbackOpenMeshes)
                {
                    if (countUncoveredCutSegments(meshSegs, rings, cut.center, u, v, 0.75f * safeScale) == 0)
                        continue;
                    std::vector<osg::Vec3f> pts;
                    pts.reserve(meshSegs.size() * 2);
                    for (const auto& [a, b] : meshSegs) { pts.push_back(a); pts.push_back(b); }
                    auto hull = projectedHull(pts, cut.center, u, v);
                    const float maxBridge = std::max(6.f * safeScale, 0.65f * closedWidth);
                    if (hull.size() >= 3
                        && validateFallbackHull(hull, meshSegs, cut.center, u, v, safeScale, maxBridge, 0.50f))
                    {
                        rings.push_back(std::move(hull));
                        ++seamFallbacks;
                    }
                    else
                        needCombinedHull = true;
                }
                if (needCombinedHull && !allSegments[ci].empty())
                {
                    std::vector<osg::Vec3f> pts;
                    pts.reserve(allSegments[ci].size() * 2);
                    for (const auto& [a, b] : allSegments[ci]) { pts.push_back(a); pts.push_back(b); }
                    auto hull = projectedHull(pts, cut.center, u, v);
                    std::vector<osg::Vec2f> hull2d;
                    hull2d.reserve(hull.size());
                    for (const auto& p : hull) hull2d.emplace_back((p - cut.center) * u, (p - cut.center) * v);
                    const auto hm = measureCutRing2D(hull2d);
                    const float maxBridge = std::max(6.f * safeScale, 0.65f * closedWidth);
                    if (hull.size() >= 3
                        && hm.maxRadius <= maxRadius
                        && hm.maxRadius <= std::max(closedRadius * 1.75f, closedRadius + 6.f * safeScale)
                        && validateFallbackHull(hull, allSegments[ci], cut.center, u, v, safeScale, maxBridge, 0.50f))
                    {
                        rings.clear();
                        rings.push_back(std::move(hull));
                        ++seamFallbacks;
                    }
                    else
                    {
                        failure = 4;
                        failedCutBit = cut.bit;
                        return false;
                    }
                }
            }
            // If we cut through skinned triangles, only their actual contour
            // can follow this joint. A grazing cut can leave a zero-area ring
            // on a bent knee. Retry a nearby plane instead of stretching a cap
            // to a different ring of vertices on the thigh.
            if (!allSegments[ci].empty() && rings.empty())
            {
                failure = 4;
                failedCutBit = cut.bit;
                return false;
            }
            std::vector<std::array<osg::Vec3f, 3>> footprint;
            for (unsigned side = 0; side < 2; ++side)
            {
                const unsigned region = side ? ci + 1 : boneRegion(cut.parent);
                auto sideRings = rings;
                if (sideRings.empty())
                {
                    // Separate skins can overlap or stop short of the plane.
                    // The sign of a vertex's distance does not say which skin
                    // owns it. Use only the faces that will move with this rim.
                    std::vector<osg::Vec3f> nearby;
                    float nearest = std::numeric_limits<float>::max();
                    const float radius = std::max(12.f, cut.length * .8f);
                    for (const auto& surface : surfaces)
                    {
                        const auto& snapshot = surface->source->snapshot;
                        if (surface->side != region || surface->decal || snapshot.hair || snapshot.helmet)
                            continue;
                        for (const auto& vertex : surface->vertices)
                        {
                            if (vertex.fixedCut >= 0 && vertex.fixedCut != static_cast<int>(ci))
                                continue;
                            const auto delta = vertex.vertex.p - cut.center;
                            if (delta.length2() > radius * radius)
                                continue;
                            nearby.push_back(vertex.vertex.p);
                            nearest = std::min(nearest, std::abs(delta * cut.normal));
                        }
                    }
                    // Coarse or angled rims may end at several different depths.
                    std::vector<osg::Vec3f> hull;
                    const float band = std::clamp(.20f * cut.length, 2.f, 6.f * safeScale);
                    for (const float width : { 1.5f, band })
                    {
                        std::vector<osg::Vec3f> seam;
                        for (const auto& p : nearby)
                            if (std::abs((p - cut.center) * cut.normal) <= nearest + width)
                                seam.push_back(p);
                        hull = projectedHull(seam, cut.center, u, v);
                        if (hull.size() >= 3)
                            break;
                    }
                    if (hull.size() < 3) { failure = 4; failedCutBit = cut.bit; return false; }
                    sideRings.push_back(std::move(hull));
                    ++seamFallbacks;
                }
                if (side == 0 && !allSegments[ci].empty())
                {
                    const std::size_t uncovered = countUncoveredCutSegments(
                        allSegments[ci], sideRings, cut.center, u, v, 0.75f * safeScale);
                    openCutEdges += uncovered;
                    if (uncovered > 0)
                        failedCutBit |= cut.bit;
                }
                std::vector<osg::Vec3f> exterior;
                std::vector<std::vector<osg::Vec3f>> emittedRings;
                const osg::Matrixd& toLocal = side ? inverse[ci + 1] : cutParentInverses[ci];
                const auto addCap = [&](const std::vector<Vertex>& cap) {
                    cut.caps[side]->setName("Brutal " + cut.name + (side ? " Fragment Cap" : " Stump Cap"));
                    cut.caps[side]->setCullingActive(false);
                    auto mesh = DecapitationGeometry::makeGeometry(cap, side ? fragmentCap : stumpCap, toLocal);
                    if (islandMask & cut.bit)
                        mesh = skinCap(mesh, cap, surfaces, static_cast<int>(ci),
                            region, side ? cut.child : cut.parent);
                    cut.caps[side]->addChild(mesh);
                    capTriangles += cap.size() / 3;
                    ++capLoops;
                    if (side && cut.bit == Head && !helmets.empty())
                        for (std::size_t i = 0; i + 2 < cap.size(); i += 3)
                            footprint.push_back({ cap[i].p, cap[i + 2].p, cap[i + 1].p });
                };
                for (auto ring : sideRings)
                {
                    float area = 0, radius = 0;
                    for (std::size_t i = 0; i < ring.size(); ++i)
                    {
                        area += ((ring[i] - cut.center) ^ (ring[(i + 1) % ring.size()] - cut.center)) * cut.normal;
                        radius = std::max(radius, (ring[i] - cut.center).length());
                    }
                    if (std::abs(area) < .001f || radius > maxRadius) continue;
                    if (area < 0) std::reverse(ring.begin(), ring.end());
                    osg::ref_ptr<osg::Geometry> polygon = new osg::Geometry;
                    osg::ref_ptr<osg::Vec3Array> coordinates = new osg::Vec3Array;
                    for (const auto& p : ring) coordinates->push_back(p - cut.center);
                    polygon->setVertexArray(coordinates);
                    polygon->addPrimitiveSet(new osg::DrawArrays(GL_POLYGON, 0, coordinates->size()));
                    osgUtil::Tessellator tessellator;
                    tessellator.setTessellationType(osgUtil::Tessellator::TESS_TYPE_GEOMETRY);
                    tessellator.setTessellationNormal(cut.normal);
                    tessellator.retessellatePolygons(*polygon);
                    osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> triangles;
                    polygon->accept(triangles);
                    const auto* tessellated = dynamic_cast<const osg::Vec3Array*>(polygon->getVertexArray());
                    std::vector<Vertex> cap;
                    if (tessellated)
                    {
                        const std::size_t vertCount = tessellated->size();
                        for (auto tri : triangles.triangles)
                        {
                            if (tri[0] >= vertCount || tri[1] >= vertCount || tri[2] >= vertCount)
                                continue;
                            const float signedArea = (((*tessellated)[tri[1]] - (*tessellated)[tri[0]])
                                ^ ((*tessellated)[tri[2]] - (*tessellated)[tri[0]])) * cut.normal;
                            if (std::abs(signedArea) < .001f) continue;
                            if (signedArea < 0) std::swap(tri[1], tri[2]);
                            if (side) std::swap(tri[1], tri[2]);
                            for (unsigned index : tri)
                            {
                                const auto delta = (*tessellated)[index], p = delta + cut.center;
                                cap.push_back({ p, side ? -cut.normal : cut.normal,
                                    osg::Vec2f(.5f + delta * u / (2 * radius), .5f + delta * v / (2 * radius)), osg::Vec4f(1, 1, 1, 1) });
                            }
                        }
                    }
                    if (cap.empty()) continue;
                    addCap(cap);
                    emittedRings.push_back(ring);
                    exterior.insert(exterior.end(), ring.begin(), ring.end());
                }
                if (exterior.empty())
                {
                    // A closed edge graph is not necessarily a usable polygon:
                    // skin folds or coincident garment layers can cancel its area
                    // or leave the tessellator with only degenerate triangles.
                    // Close its projected outer rim directly before rejecting it.
                    const auto addFallbackCap = [&](const std::vector<osg::Vec3f>& candidates) {
                        const auto hull = projectedHull(candidates, cut.center, u, v);
                        if (hull.size() < 3) return false;
                        osg::Vec3f middle;
                        float radius = 0;
                        for (const auto& p : hull)
                        {
                            middle += p - cut.center;
                            radius = std::max(radius, (p - cut.center).length());
                        }
                        if (radius < .01f || radius > maxRadius) return false;
                        middle = cut.center + middle / float(hull.size());
                        std::vector<Vertex> cap;
                        for (std::size_t i = 0; i < hull.size(); ++i)
                        {
                            std::array<osg::Vec3f, 3> triangle{ middle, hull[i], hull[(i + 1) % hull.size()] };
                            const float area = ((triangle[1] - triangle[0]) ^ (triangle[2] - triangle[0])) * cut.normal;
                            if (std::abs(area) < .001f) continue;
                            if ((area < 0) != bool(side)) std::swap(triangle[1], triangle[2]);
                            for (const auto& p : triangle)
                            {
                                const auto delta = p - cut.center;
                                cap.push_back({ p, side ? -cut.normal : cut.normal,
                                    osg::Vec2f(.5f + delta * u / (2 * radius), .5f + delta * v / (2 * radius)),
                                    osg::Vec4f(1, 1, 1, 1) });
                            }
                        }
                        if (cap.empty()) return false;
                        addCap(cap);
                        ++seamFallbacks;
                        emittedRings.push_back(hull);
                        exterior.insert(exterior.end(), hull.begin(), hull.end());
                        return true;
                    };
                    std::vector<osg::Vec3f> candidates;
                    for (const auto& ring : sideRings) candidates.insert(candidates.end(), ring.begin(), ring.end());
                    if (!addFallbackCap(candidates))
                    {
                        failure = 4;
                        failedCutBit = cut.bit;
                        return false;
                    }
                    Log(Debug::Verbose) << "Limb cap tessellation recovered: limb=" << cut.name << " side=" << side
                        << " segments=" << allSegments[ci].size() << " rings=" << sideRings.size();
                }
                const float maxCenterDist = std::max(14.f * safeScale, cut.length * 1.25f);
                if (!validateCutRings(emittedRings, cut.center, u, v, scale, safeScale, maxRadius, maxCenterDist))
                {
                    failure = 4;
                    failedCutBit = cut.bit;
                    return false;
                }
                osg::Vec3f surfaceCenter;
                osg::BoundingBoxf exteriorBounds;
                for (const auto& p : exterior)
                {
                    surfaceCenter += p - cut.center;
                    exteriorBounds.expandBy(p);
                }
                surfaceCenter = cut.center + surfaceCenter / float(exterior.size());
                for (const auto& p : exterior)
                    cut.surfaceRadii[side] = std::max(cut.surfaceRadii[side], (p - surfaceCenter).length());
                const osg::BoundingBoxf pinBounds(
                    exteriorBounds._min - osg::Vec3f(.05f, .05f, .05f),
                    exteriorBounds._max + osg::Vec3f(.05f, .05f, .05f));
                // Actual modular end rims must follow the cap's joint frame too.
                // Otherwise a mixed skin weight can pull an initially closed seam
                // away from its cap when the corpse starts moving.
                for (const auto& surface : surfaces)
                    if (surface->side == region && surface->worldBounds.intersects(pinBounds))
                        for (auto& vertex : surface->vertices)
                            if (vertex.fixedCut < 0
                                && std::abs((vertex.vertex.p - cut.center) * cut.normal) <= .02f)
                                for (const auto& p : exterior)
                                    if ((vertex.vertex.p - p).length2() < .0001f)
                                    { vertex.fixedCut = int(ci); break; }
                cut.surfaceCenters[side] = surfaceCenter * toLocal;
                cut.surfaceU[side] = osg::Matrixd::transform3x3(u, toLocal);
                cut.surfaceV[side] = osg::Matrixd::transform3x3(side ? -v : v, toLocal);
                auto& rim = rims[region];
                if (!rim)
                    rim = new CutRim;
                osg::Matrixd toPose;
                if (!toPose.invert(inverse[region]))
                    return false;
                const float phase = .618034f * std::countr_zero(cut.bit) + .37f * cut.distance;
                const float rimReach = cut.surfaceRadii[side] + std::clamp(.39f * cut.surfaceRadii[side], .58f, 3.1f) + .1f;
                const osg::BoundingBoxf rimBounds(
                    surfaceCenter - osg::Vec3f(rimReach, rimReach, rimReach),
                    surfaceCenter + osg::Vec3f(rimReach, rimReach, rimReach));
                for (const auto& surface : surfaces)
                    if (surface->side == region && !surface->source->snapshot.hair && !surface->source->snapshot.helmet
                        && surface->worldBounds.intersects(rimBounds))
                        rim->add(*surface, toPose, exterior, surfaceCenter, u, v, cut.surfaceRadii[side], phase);
            }
            if (cut.bit == Head && !helmets.empty()
                && !DecapitationGeometry::addHelmetSurfaces(helmets, footprint, std::max(cut.surfaceRadii[1], .1f),
                    cut.center, cut.normal, u, v, cut.childWorld, regions[ci + 1], fragmentCap, reconstructionError,
                    resultTriangles, helmetInteriorTriangles, helmetSurfaceError, failure))
            {
                failedCutBit = cut.bit;
                return false;
            }
        }
        if (reconstructionError >= .02f) { failure = 10; return false; }
        for (std::size_t i = 0; i < regions.size(); ++i)
            if (rims[i])
                rims[i]->attach(*regions[i]);
        failure = 0;
        return true;
    }

    std::vector<std::vector<osg::Vec3f>> LimbSeveringGeometry::getCreatureCollisionVertices(
        const MWPhysics::CreatureRig& rig, const std::vector<int>& roots,
        const std::map<std::string, osg::Matrixf, std::less<>>& assembly) const
    {
        // A paw can have a separate foot, a welded foot or several toes.
        // Leave the untouched hulls alone. Refit the links that exchanged
        // skin, including both sides of each cap, in their own bone frames.
        const auto& parts = rig.mParts;
        std::vector<std::vector<osg::Vec3f>> result(parts.size());
        std::vector<bool> changed(parts.size());
        std::vector<unsigned> region(parts.size());
        for (std::size_t i = 0; i < roots.size(); ++i)
            if (roots[i] < 0 || static_cast<std::size_t>(roots[i]) >= parts.size())
                return {};
        for (std::size_t i = 1; i < roots.size(); ++i)
            region[roots[i]] = static_cast<unsigned>(i);
        if (sources.empty())
            return {};
        const auto& live = sources.front()->bones;
        std::vector<osg::Matrixd> toAssembly;
        std::vector<osg::Matrixf> inverseBones;
        std::optional<osg::Vec3d> assemblyOrigin;
        for (std::size_t i = 0; i < parts.size(); ++i)
        {
            if (parts[i].mParent >= 0 && !region[i])
                region[i] = region[parts[i].mParent];
            const auto pose = live(parts[i].mBone);
            if (!pose)
                return {};
            const auto it = assembly.find(parts[i].mBone);
            const auto& fitted = it != assembly.end() ? it->second : *pose;
            if (!assemblyOrigin && !assembly.empty())
                assemblyOrigin = pose->getTrans();
            osg::Matrixd poseInv;
            osg::Matrixf fittedInv;
            if (!poseInv.invert(*pose) || !fittedInv.invert(fitted))
                return {};
            toAssembly.push_back(poseInv * fitted);
            inverseBones.push_back(fittedInv);
        }
        const auto ownerOf = [&](std::string_view name) {
            const auto& bind = rig.mBind;
            const auto it = bind.find(Misc::StringUtils::lowerCase(name));
            return it == bind.end() ? -1 : it->second.mOwner;
        };
        // Map each visual helper through its physical owner. Geometry
        // queries must never write the temporary pose into the scene.
        const BoneWorld fit = [&](std::string_view name) -> std::optional<osg::Matrixf> {
            if (const auto it = assembly.find(name); it != assembly.end())
                return it->second;
            auto current = live(name);
            if (!current || assembly.empty())
                return current;
            int owner = ownerOf(name);
            if (owner < 0)
                for (const auto& link : rig.mWeldedBones)
                    if (Misc::StringUtils::ciEqual(link.mBone, name))
                    {
                        owner = link.mParent;
                        break;
                    }
            return osg::Matrixf(osg::Matrixd(*current) * toAssembly[std::max(0, owner)]);
        };
        for (const auto& source : sources)
        {
            // Alpha testing also occurs on solid anatomy, including
            // the entire Bloodmoon bear head. Only decals lack volume.
            const std::size_t count = source->owners.size();
            std::vector<int> owners(count, ownerOf(source->rigidAnchor));
            std::vector<std::vector<float>> linkWeights(parts.size());
            if (source->rig)
            {
                std::vector<float> strongest(count), weights(count);
                for (const auto& [name, pose] : source->bonePoses)
                {
                    const int part = ownerOf(name);
                    if (part < 0)
                        continue;
                    std::fill(weights.begin(), weights.end(), 0.f);
                    source->rig->accumulateBoneWeights(name, weights);
                    auto& link = linkWeights[part];
                    link.resize(count);
                    for (std::size_t i = 0; i < count; ++i)
                    {
                        link[i] += weights[i];
                        if (weights[i] > strongest[i])
                        {
                            strongest[i] = weights[i];
                            owners[i] = part;
                        }
                    }
                }
            }
            for (const auto& surface : surfaces)
            {
                if (surface->decal || surface->source != source)
                    continue;
                const unsigned side = surface->side;
                std::lock_guard lock(source->mutex);
                osg::Matrixd localToLocal;
                const auto sample = source->sample(side, CutSurface::sQuery, fit, assemblyOrigin, &localToLocal);
                if (!sample)
                    continue;
                const auto* skin = dynamic_cast<const osg::Vec3Array*>(sample->getVertexArray());
                if (!skin)
                    continue;
                osg::Matrixd world;
                if (!world.invert(localToLocal))
                    continue;
                // Some creature skins include a permanent accessory bound
                // to a helper outside the physical skeleton (Draugr Lord).
                // Only fit it to a detached arm with one unambiguous owner.
                // Live equipment and the whole corpse keep their usual shape.
                const bool detachedArm = side && (cuts[side - 1].bit & 12u);
                int attachment = -1;
                if (source->rig && detachedArm && std::ranges::find(owners, -1) != owners.end())
                    for (const auto& [name, pose] : source->bonePoses)
                    {
                        const int part = ownerOf(name);
                        if (part < 0 || region[part] != side)
                            continue;
                        if (attachment >= 0 && attachment != part)
                        {
                            attachment = -1;
                            break;
                        }
                        attachment = part;
                    }
                for (const auto& v : surface->vertices)
                {
                    int part = -1;
                    if (v.fixedCut >= 0)
                    {
                        const unsigned child = unsigned(v.fixedCut + 1);
                        if (side == child && child < roots.size())
                            part = roots[child];
                        else if (static_cast<std::size_t>(v.fixedCut) < source->cuts.size()
                            && side == source->cuts[v.fixedCut].parentRegion && child < roots.size())
                            part = parts[roots[child]].mParent;
                        else if (side < roots.size())
                            part = roots[side]; // Same frame as Source::boundaryTransform.
                        if (part >= 0 && static_cast<std::size_t>(part) < changed.size())
                            changed[part] = true;
                        // The rim on a skinned model moves with the clipped
                        // edge. For example, a short waist can reach skin
                        // weighted entirely to a thigh. Follow that link
                        // when it carries most of the interpolated weight
                        // and is still on this side of the severed joint.
                        if (!source->rigidRim(v))
                            for (std::size_t i = 0; i < linkWeights.size(); ++i)
                            {
                                const auto& weights = linkWeights[i];
                                if (weights.empty() || region[i] != side || !validIndices(weights.size(), v))
                                    continue;
                                const float influence = v.weights.x() * weights[v.indices[0]]
                                    + v.weights.y() * weights[v.indices[1]] + v.weights.z() * weights[v.indices[2]];
                                if (influence > .5f)
                                {
                                    part = static_cast<int>(i);
                                    changed[i] = true;
                                    break;
                                }
                            }
                    }
                    else
                    {
                        const unsigned corner = v.weights.y() > .5f ? 1 : v.weights.z() > .5f ? 2 : 0;
                        part = v.indices[corner] < owners.size() ? owners[v.indices[corner]] : -1;
                        if (part < 0 && attachment >= 0 && static_cast<std::size_t>(attachment) < changed.size())
                        {
                            part = attachment;
                            changed[part] = true;
                        }
                        // A rigid accessory may already have a valid hand
                        // owner but was intentionally omitted from the live
                        // forearm hull so it could not prop up the whole body.
                        if (detachedArm && !source->rig && part >= 0 && static_cast<std::size_t>(part) < region.size()
                            && region[part] == side)
                            changed[part] = true;
                        if (part >= 0 && static_cast<std::size_t>(part) < region.size() && region[part] != side)
                        {
                            changed[part] = true;
                            // Same missing joint as Source::pose. A piece of
                            // the original upper arm now belongs to the chest.
                            const unsigned origin = region[part];
                            part = side < roots.size() ? roots[side] : -1;
                            for (unsigned child = origin; child && child - 1 < source->cuts.size();
                                 child = source->cuts[child - 1].parentRegion)
                                if (source->cuts[child - 1].parentRegion == side)
                                {
                                    part = child < roots.size() ? parts[roots[child]].mParent : -1;
                                    break;
                                }
                            if (part >= 0 && static_cast<std::size_t>(part) < changed.size())
                                changed[part] = true;
                        }
                    }
                    if (part >= 0 && static_cast<std::size_t>(part) < result.size())
                    {
                        if (!source->rigidRim(v) && !validIndices(skin->size(), v))
                            continue;
                        const auto point = source->rigidRim(v)
                            ? v.vertex.p * source->boundaryTransform(v, side, fit, localToLocal) * world
                            : interpolate(*skin, v);
                        result[part].push_back(point * inverseBones[part]);
                    }
                }
            }
        }
        for (std::size_t i = 0; i < parts.size(); ++i)
            if (!changed[i])
                result[i].clear();
        return result;
    }

    LimbSeveringGeometry::CollisionVertices LimbSeveringGeometry::getCollisionVertices() const
    {
        CollisionVertices result;
        for (const auto& surface : surfaces)
        {
            if (!surface->side || surface->decal || surface->source->snapshot.alphaDecor)
                continue;
            const auto& cut = cuts[surface->side - 1];
            if (!(cut.bit & (Limbs | Hands)))
                continue;
            auto& proximal = result[cut.child];
            const auto& toChild = inverse[surface->side];
            if (cut.distal.empty())
            {
                // Boot and shin move as one rigid link.
                for (const auto& v : surface->vertices)
                    proximal.push_back(v.vertex.p * toChild);
                continue;
            }

            // A folded elbow can put the hand next to the stump. Use the
            // skin weights at the actual clipped vertices in the original
            // joined pose, also when rebuilding after looting a gauntlet.
            const auto& source = *surface->source;
            std::vector<float> weights(source.distal.size());
            if (source.rig)
            {
                for (const auto& [name, pose] : source.bonePoses)
                    if (pose.distal & cut.bit)
                        source.rig->accumulateBoneWeights(name, weights);
            }
            else if (!source.distal.empty() && (source.distal.front() & cut.bit))
                std::fill(weights.begin(), weights.end(), 1.f);
            auto& distal = result[cut.distal];
            for (const auto& v : surface->vertices)
            {
                float weight = 0.f;
                if (validIndices(weights.size(), v))
                {
                    for (unsigned i = 0; i < 3; ++i)
                        weight += weights[v.indices[i]] * v.weights[i];
                }
                if (v.fixedCut < 0 && weight >= .5f)
                    distal.push_back(v.vertex.p * cut.toDistal);
                else
                    proximal.push_back(v.vertex.p * toChild);
            }
        }
        return result;
    }

    void LimbSeveringGeometry::bindDecalSource(osg::Drawable* drawable, int part, unsigned ordinal,
        const std::string& model, std::uint64_t fingerprint)
    {
        for (const auto& source : sources)
            if (source->part < 0 && (source->snapshot.part < 0 || source->snapshot.part == part)
                && source->snapshot.sourceDrawable.get() == drawable)
            {
                source->part = part;
                source->ordinal = ordinal;
                source->model = model;
                source->fingerprint = fingerprint;
                source->snapshot.sourceDrawable = nullptr;
                break;
            }
    }

    void LimbSeveringGeometry::addDecal(int part, unsigned ordinal, const std::string& model,
        std::uint64_t fingerprint, const SceneUtil::SurfaceDecals::PatchData& patch)
    {
        const auto found = std::find_if(sources.begin(), sources.end(), [&](const auto& source) {
            return source->part == part && source->ordinal == ordinal && source->model == model
                && source->fingerprint == fingerprint;
        });
        if (found == sources.end() || patch.vertices.empty() || patch.vertices.size() % 3) return;
        const auto& source = *found;
        osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array(patch.vertices.size()),
            normals = new osg::Vec3Array(patch.vertices.size());
        if (!SceneUtil::SurfaceDecals::evaluate(*source->snapshot.geometry, patch, *positions, *normals)) return;
        std::vector<std::vector<BoundVertex>> pieces(regions.size());
        PartitionScratch scratch;
        for (std::size_t i = 0; i < patch.vertices.size(); i += 3)
        {
            scratch.input.clear();
            for (unsigned j = 0; j < 3; ++j)
            {
                const auto& anchor = patch.vertices[i + j];
                scratch.input.push_back({ { (*positions)[i + j], (*normals)[i + j], anchor.uv, osg::Vec4f(1, 1, 1, 1) },
                    anchor.indices, anchor.weights, -1 });
            }
            source->partition(scratch.input, pieces, scratch);
        }
        for (unsigned region = 0; region < regions.size(); ++region)
            if (!pieces[region].empty())
            {
                auto surface = makeSurface(source, std::move(pieces[region]), region, patch.stateSet, {}, true);
                surface->setNodeMask(patch.mask);
                surface->setName("Severed limb NPC blood decal");
                surface->setUserValue("shaderPrefix", std::string("blooddecal"));
                decalTriangles += surface->vertices.size() / 3;
                regions[region]->addChild(surface);
                surfaces.push_back(surface);
            }
    }

    void LimbSeveringGeometry::clearDecals()
    {
        for (const auto& surface : surfaces)
            if (surface->decal)
                while (surface->getNumParents()) surface->getParent(0)->removeChild(surface);
        surfaces.erase(std::remove_if(surfaces.begin(), surfaces.end(), [](const auto& surface) { return surface->decal; }), surfaces.end());
        decalTriangles = 0;
    }

    void LimbSeveringGeometry::prepareDrawBuffers()
    {
        for (const auto& surface : surfaces) surface->prepare();
        for (const auto& region : regions)
            if (region)
                for (unsigned i = 0; i < region->getNumChildren(); ++i)
                    if (auto* rim = dynamic_cast<CutRim*>(region->getChild(i)))
                        rim->prepare();
        for (const auto& cut : cuts)
            for (const auto& side : cut.caps)
                for (unsigned i = 0; i < side->getNumChildren(); ++i)
                    if (auto* cap = dynamic_cast<CutSurface*>(side->getChild(i)))
                        cap->prepare();
    }
}
