#ifndef OPENMW_MWRENDER_DECAPITATION_H
#define OPENMW_MWRENDER_DECAPITATION_H

#include "cutsurface.hpp"
#include "decapitationcap.hpp"
#include "decapitationcontour.hpp"
#include <components/misc/strings/algorithm.hpp>

// Procedural geometry is owned by one NpcAnimation. No model-cache object is edited.
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <osg/AlphaFunc>
#include <osg/Material>
#include <osg/TriangleIndexFunctor>
#include <osg/ValueObject>
#include <osg/observer_ptr>
#include <osgUtil/IntersectionVisitor>
#include <map>
#include <mutex>
#include <set>
#include <array>
#include <cstdint>
#include <functional>
#include <limits>

namespace MWRender
{
    // Shared topological integrity checks for procedural dismemberment cuts.
    // 1) countSeamTearEdges: counts original opaque mesh edges shared between a clipped
    //    triangle (action == -1) and an unclipped/protected triangle (action == 0/1) whose
    //    vertices extend onto the opposite side of the cut plane, tearing a hole in the shell.
    inline std::size_t countSeamTearEdges(const osg::Vec3Array& positions,
        const std::vector<std::array<unsigned, 3>>& triangles, const std::vector<int>& triAction,
        const osg::Vec3f& center, const osg::Vec3f& normal)
    {
        using QPt = std::tuple<long long, long long, long long>;
        const auto isQuantizable = [](const osg::Vec3f& p) {
            return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z())
                && std::abs(p.x()) < 1e15f && std::abs(p.y()) < 1e15f && std::abs(p.z()) < 1e15f;
        };
        const auto quant = [](const osg::Vec3f& p) -> QPt {
            return { std::llround(p.x() * 20.0), std::llround(p.y() * 20.0), std::llround(p.z() * 20.0) };
        };
        struct EdgeInfo
        {
            unsigned mask = 0; // bit 0: clipped (-1), bit 1: side 0, bit 2: side 1
            osg::Vec3f a, b;
        };
        std::map<std::pair<QPt, QPt>, EdgeInfo> edges;
        const std::size_t count = std::min(triangles.size(), triAction.size());
        for (std::size_t ti = 0; ti < count; ++ti)
        {
            const int act = triAction[ti];
            if (act < -1 || act > 1)
                continue;
            const unsigned bit = act < 0 ? 1u : (act == 0 ? 2u : 4u);
            const auto& tri = triangles[ti];
            if (tri[0] >= positions.size() || tri[1] >= positions.size() || tri[2] >= positions.size())
                continue;
            for (int e = 0; e < 3; ++e)
            {
                const osg::Vec3f& pa = positions[tri[e]];
                const osg::Vec3f& pb = positions[tri[(e + 1) % 3]];
                if (!isQuantizable(pa) || !isQuantizable(pb))
                    continue;
                const QPt qa = quant(pa), qb = quant(pb);
                if (qa == qb)
                    continue;
                const auto key = qa < qb ? std::make_pair(qa, qb) : std::make_pair(qb, qa);
                auto& info = edges[key];
                if (info.mask == 0)
                {
                    info.a = pa;
                    info.b = pb;
                }
                info.mask |= bit;
            }
        }
        std::size_t tears = 0;
        for (const auto& [key, info] : edges)
        {
            if (!(info.mask & 1u))
                continue;
            const float da = (info.a - center) * normal;
            const float db = (info.b - center) * normal;
            if ((info.mask & 2u) && (da > 0.25f || db > 0.25f))
                ++tears;
            else if ((info.mask & 4u) && (da < -0.25f || db < -0.25f))
                ++tears;
        }
        return tears;
    }

    // 2) countUncoveredCutSegments: counts opaque cut-plane segments whose midpoint is
    //    neither on the boundary nor inside any generated exterior cap polygon.
    inline std::size_t countUncoveredCutSegments(const std::vector<CutSegment>& segments,
        const std::vector<std::vector<osg::Vec3f>>& capRings, const osg::Vec3f& center,
        const osg::Vec3f& u, const osg::Vec3f& v, float tol)
    {
        if (segments.empty())
            return 0;
        if (capRings.empty())
            return segments.size();
        const float tolSq = tol * tol;
        std::vector<std::vector<osg::Vec2f>> loops2d;
        loops2d.reserve(capRings.size());
        for (const auto& ring : capRings)
        {
            if (ring.size() < 3)
                continue;
            std::vector<osg::Vec2f> poly;
            poly.reserve(ring.size());
            for (const auto& p : ring)
            {
                const osg::Vec3f d = p - center;
                poly.emplace_back(d * u, d * v);
            }
            loops2d.push_back(std::move(poly));
        }
        if (loops2d.empty())
            return segments.size();
        const auto pointInPoly = [](const std::vector<osg::Vec2f>& poly, const osg::Vec2f& pt) {
            bool inside = false;
            for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
            {
                const auto& a = poly[i];
                const auto& b = poly[j];
                if ((a.y() > pt.y()) != (b.y() > pt.y())
                    && pt.x() < (b.x() - a.x()) * (pt.y() - a.y()) / (b.y() - a.y()) + a.x())
                    inside = !inside;
            }
            return inside;
        };
        const auto distSqToSeg = [](const osg::Vec2f& pt, const osg::Vec2f& a, const osg::Vec2f& b) {
            const osg::Vec2f ab = b - a;
            const float len2 = ab.length2();
            if (len2 < 1e-10f)
                return (pt - a).length2();
            const float t = std::clamp(((pt - a) * ab) / len2, 0.f, 1.f);
            return (pt - (a + ab * t)).length2();
        };
        std::size_t uncovered = 0;
        for (const auto& [a, b] : segments)
        {
            if ((b - a).length2() < 1e-4f)
                continue;
            const osg::Vec3f mid = (a + b) * 0.5f - center;
            const osg::Vec2f pm(mid * u, mid * v);
            bool covered = false;
            for (const auto& poly : loops2d)
            {
                if (pointInPoly(poly, pm))
                {
                    covered = true;
                    break;
                }
                for (std::size_t i = 0; i < poly.size(); ++i)
                {
                    if (distSqToSeg(pm, poly[i], poly[(i + 1) % poly.size()]) <= tolSq)
                    {
                        covered = true;
                        break;
                    }
                }
                if (covered)
                    break;
            }
            if (!covered)
                ++uncovered;
        }
        return uncovered;
    }

    struct DecapitationGeometry
    {
        using BoneWorld = std::function<std::optional<osg::Matrixf>(std::string_view)>;
        struct Snapshot
        {
            osg::ref_ptr<osg::Geometry> geometry;
            bool hair = false;
            bool helmet = false;
            std::vector<osg::ref_ptr<osg::StateSet>> statePath;
            osg::observer_ptr<osg::Drawable> sourceDrawable;
            osg::NodePath sourcePath;
            bool bodySkin = false;
            int part = -1;
            BoneWorld liveBones;
            std::map<std::string, osg::Matrixf, Misc::StringUtils::CiComp> neckBoneOverrides;
            std::vector<bool> neckVertices;
            bool alphaDecor = false;
        };
        static bool isAlphaDecorStateSet(const osg::StateSet* state)
        {
            if (!state) return false;
            if ((state->getMode(GL_BLEND) & osg::StateAttribute::ON) != 0)
                return true;
            if (state->getAttribute(osg::StateAttribute::ALPHAFUNC) != nullptr)
                return true;
            return false;
        }
        static bool isAlphaDecor(const osg::StateSet* geomState,
            const std::vector<osg::ref_ptr<osg::StateSet>>& statePath)
        {
            if (isAlphaDecorStateSet(geomState)) return true;
            for (const auto& state : statePath)
                if (isAlphaDecorStateSet(state.get())) return true;
            return false;
        }
        struct BloodSource
        {
            // Used only to bind the stable identity immediately after build.
            // Never retains the source scene or its materials/textures.
            osg::observer_ptr<osg::Drawable> sourceDrawable;
            osg::ref_ptr<osg::Vec3Array> positions;
            int part = -1;
            unsigned ordinal = 0;
            std::string model;
            std::uint64_t fingerprint = 0;
            bool wholeHead = false;
        };
        std::vector<BloodSource> bloodSources;
        // In distant exterior cells, forming an inverse in float loses
        // more than the cut tolerance before even applying it to a vertex.
        // Keep world-to-anchor transforms in double until vertices are local.
        osg::Matrixd bloodNeckInverse, bloodHeadInverse;
        struct RetainedRig
        {
            osg::ref_ptr<SceneUtil::RigGeometry> geometry;
            SceneUtil::RigGeometry::BonePoseOverrides poses;
        };
        std::vector<RetainedRig> retainedRigs;
        float cutDistance=0.f, retainedVertexMaximum=-1000000.f;
        bool posedCutPlane=false;
        std::size_t retainedVertices=0, helmetInteriorTriangles=0;
        float helmetSurfaceError=0.f;
        osg::ref_ptr<osg::Group> lower = new osg::Group;
        osg::ref_ptr<osg::Group> upper = new osg::Group;
        std::vector<std::pair<osg::ref_ptr<osg::Node>, osg::Node::NodeMask>> originals;
        osg::Matrixf headInNeck;
        std::size_t sourceTriangles = 0, resultTriangles = 0, capTriangles = 0, capLoops = 0;
        std::size_t openCutEdges = 0, seamTearEdges = 0, uncappedOpaqueMeshes = 0;
        float reconstructionError = 0.f;
        double preparationMilliseconds = 0.;
        bool committed = false;
        int failure = 0;
        std::vector<osg::Vec3f> diagnosticRanges;
        osg::Vec3f diagnosticCenter, diagnosticNormal;
        std::array<osg::Vec3f,2> surfaceCenters, surfaceU, surfaceV;
        float surfaceRadius=0.f;
        std::string neckBone = "Bip01 Neck";
        std::string headBone = "Bip01 Head";

        DecapitationGeometry()
        {
            // Like a detached limb, the head can be several cells away.
            // A scaled ancestor's bounding sphere can exclude the visible
            // head. Keep testing its own mesh for both drawing and picking.
            upper->setCullingActive(false);
        }

        void restore()
        {
            if (!committed) return;
            for(auto& rig:retainedRigs)rig.geometry->clearBonePoseOverrides();
            for (auto& [node, mask] : originals) node->setNodeMask(mask);
            while (lower->getNumParents()) lower->getParent(0)->removeChild(lower);
            while (upper->getNumParents()) upper->getParent(0)->removeChild(upper);
            committed = false;
        }
        ~DecapitationGeometry() { restore(); }

        struct SnapshotVisitor : osg::NodeVisitor
        {
            std::vector<Snapshot>& output;
            const std::function<std::optional<osg::Matrixf>(std::string_view)>& bones;
            osg::Matrixf headCorrection;
            std::optional<osg::Vec3d> referenceOrigin;
            bool hair, helmet, failed = false;
            bool positionsOnly = false;
            std::string headBone = "Bip01 Head";
            osg::Node* partRoot = nullptr;
            SnapshotVisitor(std::vector<Snapshot>& out,
                const std::function<std::optional<osg::Matrixf>(std::string_view)>& b,
                const osg::Matrixf& correction, bool isHair, bool isHelmet = false,
                std::string headBoneName = "Bip01 Head")
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN), output(out), bones(b),
                  headCorrection(correction), hair(isHair), helmet(isHelmet), headBone(std::move(headBoneName))
            { setNodeMaskOverride(~0u); }
            void snapshot(osg::Node* root)
            {
                partRoot=root;
                const auto paths=root->getParentalNodePaths();
                if(paths.empty()){failed=true;return;}
                const auto& path=paths.front();
                for(std::size_t i=0;i+1<path.size();++i)pushOntoNodePath(path[i]);
                root->accept(*this);
                for(std::size_t i=0;i+1<path.size();++i)popFromNodePath();
            }
            osg::ref_ptr<osg::Geometry> copyGeometry(const osg::Geometry& source) const
            {
                const auto* vertices = dynamic_cast<const osg::Vec3Array*>(source.getVertexArray());
                if (!vertices)
                    return {};
                osg::ref_ptr<osg::Geometry> copy = new osg::Geometry;
                copy->setUseVertexBufferObjects(false);
                copy->setVertexArray(new osg::Vec3Array(vertices->begin(), vertices->end()));
                if (positionsOnly)
                    return copy;
                if (const auto* srcState = source.getStateSet())
                    copy->setStateSet(new osg::StateSet(*srcState, osg::CopyOp::DEEP_COPY_USERDATA));
                if (const auto* normals = dynamic_cast<const osg::Vec3Array*>(source.getNormalArray()))
                    copy->setNormalArray(new osg::Vec3Array(normals->begin(), normals->end()),
                        static_cast<osg::Array::Binding>(normals->getBinding()));
                if (const auto* colors = source.getColorArray())
                    copy->setColorArray(const_cast<osg::Array*>(colors), colors->getBinding());
                for (unsigned unit = 0; unit < 8; ++unit)
                {
                    if (const auto* tex = source.getTexCoordArray(unit))
                    {
                        if (unit == 7)
                        {
                            if (const auto* tangents = dynamic_cast<const osg::Vec4Array*>(tex))
                                copy->setTexCoordArray(7, new osg::Vec4Array(tangents->begin(), tangents->end()));
                        }
                        else
                            copy->setTexCoordArray(unit, const_cast<osg::Array*>(tex));
                    }
                }
                copy->setPrimitiveSetList(source.getPrimitiveSetList());
                return copy;
            }
            void apply(osg::Drawable& drawable) override
            {
                // Drawables can be shared between cached templates and many actor instances.
                // Only this visitor's prefixed traversal path identifies the requested actor.
                const osg::NodePath& path = getNodePath();
                if (path.empty()) { failed = true; return; }
                osg::ref_ptr<osg::Geometry> geometry;
                bool world = false, plainGeometry = false;
                if (auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(&drawable))
                { geometry = rig->snapshotWorldGeometry(path, bones, positionsOnly, false, referenceOrigin); world = true; }
                else if (auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable))
                {
                    if (!morph->getSourceGeometry()) { failed = true; return; }
                    geometry = copyGeometry(*morph->getSourceGeometry());
                    if (!geometry) { failed = true; return; }
                    auto* v = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray());
                    const auto& targets = morph->getMorphTargetList();
                    if (v && !targets.empty())
                    {
                        const auto* baseOffsets = targets.front().getOffsets();
                        if (!baseOffsets || baseOffsets->size() != v->size()) { failed = true; return; }
                        *v = *baseOffsets;
                        for (std::size_t t=1; t<targets.size(); ++t)
                        {
                            const auto* offsets = targets[t].getOffsets();
                            if (!offsets || offsets->size() != v->size()) { failed = true; return; }
                            const float weight = targets[t].getWeight();
                            for (std::size_t i=0; i<v->size(); ++i)
                                (*v)[i] += (*offsets)[i] * weight;
                        }
                    }
                }
                else if (auto* plain = drawable.asGeometry())
                {
                    geometry = copyGeometry(*plain);
                    plainGeometry=true;
                }
                if (!geometry) { failed = true; return; }
                auto* v = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray());
                auto* n = dynamic_cast<osg::Vec3Array*>(geometry->getNormalArray());
                if (!v || v->empty()) { failed = true; return; }
                if (!world)
                {
                    auto matrix = SceneUtil::computeLocalToWorldUnmasked(path);
                    if (referenceOrigin)
                        matrix.setTrans(matrix.getTrans() - *referenceOrigin);
                    for (auto* node : path)
                        if (Misc::StringUtils::ciEqual(node->getName(), headBone))
                        { matrix *= headCorrection; break; }
                    for (auto& p : *v) p = p * matrix;
                    if (n) for (auto& p : *n) p = osg::Matrixd::transform3x3(p, matrix);
                    if(auto* tangents=dynamic_cast<osg::Vec4Array*>(geometry->getTexCoordArray(7)))
                        for(auto& t:*tangents){auto xyz=osg::Matrixd::transform3x3(osg::Vec3f(t.x(),t.y(),t.z()),matrix);t=osg::Vec4f(xyz,t.w());}
                }
                if (positionsOnly)
                {
                    output.push_back({ geometry, hair, helmet, {}, &drawable, {}, false, -1, {}, {}, {}, false });
                    return;
                }
                Snapshot snapshot{ geometry, hair, helmet, {}, &drawable, path, false, -1, {}, {}, {}, false };
                // Keep the actual local state stack, including shader AddedState metadata.
                // Flattening the entire world stack can reinterpret normal/shadow textures as diffuse maps.
                auto start=std::find(path.begin(),path.end(),partRoot);
                for(auto it=start;it!=path.end();++it)
                    if((!plainGeometry || *it!=&drawable) && (*it)->getStateSet())
                        snapshot.statePath.emplace_back(new osg::StateSet(*(*it)->getStateSet(),osg::CopyOp::DEEP_COPY_USERDATA));
                output.push_back(std::move(snapshot));
            }
        };

        struct RetainedRigVisitor : osg::NodeVisitor
        {
            std::vector<std::pair<osg::ref_ptr<SceneUtil::RigGeometry>,osg::NodePath>> rigs;
            RetainedRigVisitor():osg::NodeVisitor(TRAVERSE_ALL_CHILDREN){}
            void snapshot(osg::Node* root)
            {
                const auto paths=root->getParentalNodePaths();if(paths.empty())return;
                const auto& path=paths.front();
                for(std::size_t i=0;i+1<path.size();++i)pushOntoNodePath(path[i]);
                root->accept(*this);
                for(std::size_t i=0;i+1<path.size();++i)popFromNodePath();
            }
            void apply(osg::Drawable& drawable) override
            {
                if(auto* rig=dynamic_cast<SceneUtil::RigGeometry*>(&drawable))rigs.emplace_back(rig,getNodePath());
            }
        };

        struct TriangleList
        {
            std::vector<std::array<unsigned,3>> triangles;
            void operator()(unsigned a, unsigned b, unsigned c) { triangles.push_back({a,b,c}); }
        };
        struct Vertex
        {
            osg::Vec3f p, n;
            osg::Vec2f uv;
            osg::Vec4f color;
            std::array<osg::Vec4f,8> tex{};
            Vertex mix(const Vertex& b, float t) const
            {
                Vertex out{p+(b.p-p)*t,n+(b.n-n)*t,uv+(b.uv-uv)*t,color+(b.color-color)*t};
                for(std::size_t i=0;i<tex.size();++i)out.tex[i]=tex[i]+(b.tex[i]-tex[i])*t;
                return out;
            }
        };
        struct BoundVertex
        {
            Vertex vertex;
            std::array<unsigned, 3> indices{};
            osg::Vec3f weights;
            bool fixed = false;
            BoundVertex mix(const BoundVertex& other, float t) const
            {
                return { vertex.mix(other.vertex, t), indices, weights + (other.weights - weights) * t, true };
            }
        };
        struct ArticulatedSource
        {
            std::mutex mutex;
            osg::observer_ptr<osg::Drawable> sourceDrawable;
            osg::ref_ptr<osg::Geometry> snapshotGeometry;
            osg::ref_ptr<SceneUtil::RigGeometry> rig;
            std::vector<osg::observer_ptr<osg::Node>> sourcePath;
            BoneWorld bones;
            std::string neckBone = "Bip01 Neck";
            std::map<std::string, osg::Matrixf, Misc::StringUtils::CiComp> neckOverrides;
            std::vector<bool> neckVertices;
            osg::ref_ptr<osg::Geometry> sampled;
            osg::Matrixd toLocal, initialInverse;
            unsigned traversal = ~0u;

            osg::ref_ptr<osg::Geometry> sample(unsigned frame, osg::Matrixd* outToLocal = nullptr)
            {
                const bool isQuery = frame == CutSurface::sQuery;
                if (!isQuery && traversal == frame)
                {
                    if (outToLocal)
                        *outToLocal = toLocal;
                    return sampled;
                }
                if (!isQuery)
                {
                    traversal = frame;
                    sampled = nullptr;
                }
                if (!bones || !rig)
                    return nullptr;
                const auto anchor = bones(neckBone);
                if (!anchor)
                    return nullptr;
                osg::Matrixd localToLocal;
                if (!localToLocal.invert(osg::Matrixd(*anchor)))
                    return nullptr;
                osg::NodePath path;
                std::vector<osg::ref_ptr<osg::Node>> keepAlive;
                path.reserve(sourcePath.size());
                keepAlive.reserve(sourcePath.size());
                for (const auto& weak : sourcePath)
                {
                    osg::ref_ptr<osg::Node> node;
                    if (!weak.lock(node))
                        return nullptr;
                    path.push_back(node.get());
                    keepAlive.push_back(std::move(node));
                }
                const BoneWorld posed = [&](std::string_view name) -> std::optional<osg::Matrixf> {
                    if (const auto found = neckOverrides.find(name); found != neckOverrides.end())
                        return std::optional<osg::Matrixf>(found->second * *anchor);
                    return bones(name);
                };
                osg::ref_ptr<osg::Geometry> result = rig->snapshotWorldGeometry(path, posed, false, true);
                if (outToLocal)
                    *outToLocal = localToLocal;
                if (!isQuery)
                {
                    toLocal = localToLocal;
                    sampled = result;
                }
                return result;
            }
        };
        class ArticulatedSurface final : public CutSurface
        {
        public:
            ArticulatedSurface() = default;
            ArticulatedSurface(const ArticulatedSurface& copy, const osg::CopyOp& op)
                : CutSurface(copy, op), source(copy.source), vertices(copy.vertices), decal(copy.decal)
            {
            }
            osg::Object* cloneType() const override { return new ArticulatedSurface(); }
            osg::Object* clone(const osg::CopyOp& op) const override { return new ArticulatedSurface(*this, op); }
            bool isSameKindAs(const osg::Object* obj) const override { return dynamic_cast<const ArticulatedSurface*>(obj) != nullptr; }
            const char* libraryName() const override { return "MWRender"; }
            const char* className() const override { return "DecapitationArticulatedSurface"; }

            std::shared_ptr<ArticulatedSource> source;
            std::vector<BoundVertex> vertices;
            bool decal = false;

            static bool validIndices(std::size_t size, const BoundVertex& vertex)
            {
                return vertex.indices[0] < size && vertex.indices[1] < size && vertex.indices[2] < size;
            }

            static osg::Vec3f interpolate(const osg::Vec3Array& points, const BoundVertex& vertex)
            {
                if (!validIndices(points.size(), vertex))
                    return {};
                const auto& a = points[vertex.indices[0]];
                return a + (points[vertex.indices[1]] - a) * vertex.weights.y()
                    + (points[vertex.indices[2]] - a) * vertex.weights.z();
            }

            bool pose(osg::Geometry* buffer, unsigned frame) const override
            {
                if (!source || !source->rig || !source->bones || !buffer)
                    return false;
                std::lock_guard sourceLock(source->mutex);
                osg::Matrixd localToLocal;
                if (const auto sampled = source->sample(frame, &localToLocal))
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
                        if (vertex.fixed || !validIndices(p->size(), vertex))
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
                    return true;
                }
                return false;
            }
        };
        std::vector<std::shared_ptr<ArticulatedSource>> articulatedSources;
        std::vector<osg::ref_ptr<ArticulatedSurface>> articulatedSurfaces;

        static osg::ref_ptr<ArticulatedSurface> makeArticulatedSurface(
            const std::shared_ptr<ArticulatedSource>& source, std::vector<BoundVertex> bound,
            osg::StateSet* state, const std::array<int, 8>& texDimensions = {}, bool decal = false)
        {
            std::vector<Vertex> vertices;
            vertices.reserve(bound.size());
            for (const auto& vertex : bound)
                vertices.push_back(vertex.vertex);
            const auto geometry = makeGeometry(vertices, state, source->initialInverse, texDimensions);
            osg::ref_ptr<ArticulatedSurface> result = new ArticulatedSurface;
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
            result->source = source;
            result->vertices = std::move(bound);
            result->decal = decal;
            return result;
        }
        void prepareDrawBuffers()
        {
            for (const auto& surface : articulatedSurfaces)
                surface->prepare();
            for (const auto& group : { lower, upper })
                if (group)
                    for (unsigned i = 0; i < group->getNumChildren(); ++i)
                        if (auto* rim = dynamic_cast<CutRim*>(group->getChild(i)))
                            rim->prepare();
        }
        void clearDecals()
        {
            for (const auto& surface : articulatedSurfaces)
                if (surface->decal)
                    while (surface->getNumParents())
                        surface->getParent(0)->removeChild(surface);
            articulatedSurfaces.erase(std::remove_if(articulatedSurfaces.begin(), articulatedSurfaces.end(),
                [](const auto& surface) { return surface->decal; }), articulatedSurfaces.end());
        }
        void addDecal(osg::Drawable* drawable, const SceneUtil::SurfaceDecals::PatchData& patch)
        {
            const auto found = std::find_if(articulatedSources.begin(), articulatedSources.end(),
                [&](const auto& source) { return source->sourceDrawable.get() == drawable; });
            if (found == articulatedSources.end() || patch.vertices.empty() || patch.vertices.size() % 3)
                return;
            const auto& source = *found;
            osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array(patch.vertices.size()),
                normals = new osg::Vec3Array(patch.vertices.size());
            if (!SceneUtil::SurfaceDecals::evaluate(*source->snapshotGeometry, patch, *positions, *normals))
                return;
            std::vector<BoundVertex> lowerDecal;
            std::vector<Vertex> upperDecal;
            const osg::Vec3f center = diagnosticCenter, normal = diagnosticNormal;
            for (std::size_t i = 0; i < patch.vertices.size(); i += 3)
            {
                std::vector<BoundVertex> input;
                bool canClip = false;
                for (unsigned j = 0; j < 3; ++j)
                {
                    const auto& anchor = patch.vertices[i + j];
                    for (unsigned idx : anchor.indices)
                        if (idx < source->neckVertices.size() && source->neckVertices[idx])
                            canClip = true;
                    input.push_back({ { (*positions)[i + j], (*normals)[i + j], anchor.uv, osg::Vec4f(1, 1, 1, 1) },
                        anchor.indices, anchor.weights, false });
                }
                if (!canClip)
                {
                    for (const auto& v : input) lowerDecal.push_back(v);
                    continue;
                }
                std::vector<BoundVertex> polyLow;
                std::vector<Vertex> polyHigh;
                for (int k = 0; k < 3; ++k)
                {
                    const auto& a = input[k];
                    const auto& b = input[(k + 1) % 3];
                    const float da = (a.vertex.p - center) * normal, db = (b.vertex.p - center) * normal;
                    if (da <= 0.f)
                    {
                        polyLow.push_back(a);
                        if (std::abs(da) < 1e-5f) polyLow.back().fixed = true;
                    }
                    if (da >= 0.f)
                        polyHigh.push_back(a.vertex);
                    if ((da < 0.f && db > 0.f) || (da > 0.f && db < 0.f))
                    {
                        const float t = da / (da - db);
                        polyLow.push_back(a.mix(b, t));
                        polyHigh.push_back(a.vertex.mix(b.vertex, t));
                    }
                }
                for (std::size_t k = 1; k + 1 < polyLow.size(); ++k)
                    if (((polyLow[k].vertex.p - polyLow[0].vertex.p)
                            ^ (polyLow[k + 1].vertex.p - polyLow[0].vertex.p)).length2() > 1e-12f)
                    { lowerDecal.push_back(polyLow[0]); lowerDecal.push_back(polyLow[k]); lowerDecal.push_back(polyLow[k + 1]); }
                appendPolygon(upperDecal, polyHigh);
            }
            if (!lowerDecal.empty())
            {
                auto surface = makeArticulatedSurface(source, std::move(lowerDecal), patch.stateSet, {}, true);
                surface->setNodeMask(patch.mask);
                surface->setName("Decapitated NPC articulated blood decal");
                surface->setUserValue("shaderPrefix", std::string("blooddecal"));
                lower->addChild(surface);
                articulatedSurfaces.push_back(surface);
            }
            if (!upperDecal.empty())
            {
                auto geom = makeGeometry(upperDecal, patch.stateSet, bloodHeadInverse);
                geom->setNodeMask(patch.mask);
                geom->setName("Frozen NPC blood decal");
                geom->setUserValue("shaderPrefix", std::string("blooddecal"));
                upper->addChild(geom);
            }
        }
        static std::vector<Vertex> clipPolygon(const std::vector<Vertex>& polygon,
            const std::function<float(const osg::Vec3f&)>& distance, bool positive)
        {
            std::vector<Vertex> result;
            for(std::size_t i=0;i<polygon.size();++i)
            {
                const auto& a=polygon[i];const auto& b=polygon[(i+1)%polygon.size()];
                const float da=distance(a.p),db=distance(b.p);
                if(positive ? da>=0.f : da<=0.f)result.push_back(a);
                if((da<0.f && db>0.f)||(da>0.f && db<0.f))result.push_back(a.mix(b,da/(da-db)));
            }
            return result;
        }
        static void appendPolygon(std::vector<Vertex>& output,const std::vector<Vertex>& polygon)
        {
            for(std::size_t i=1;i+1<polygon.size();++i)
                if(((polygon[i].p-polygon[0].p)^(polygon[i+1].p-polygon[0].p)).length2()>1e-12f)
                {output.push_back(polygon[0]);output.push_back(polygon[i]);output.push_back(polygon[i+1]);}
        }
        static osg::ref_ptr<osg::Geometry> makeGeometry(const std::vector<Vertex>& vertices,
            osg::StateSet* state, const osg::Matrixd& toLocal, const std::array<int,8>& texDimensions = {})
        {
            osg::ref_ptr<osg::Geometry> out = new osg::Geometry;
            osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array, normals = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec2Array> uv = new osg::Vec2Array;
            osg::ref_ptr<osg::Vec4Array> color = new osg::Vec4Array;
            positions->reserve(vertices.size());
            normals->reserve(vertices.size());
            uv->reserve(vertices.size());
            color->reserve(vertices.size());
            for (const auto& v : vertices)
            {
                positions->push_back(v.p * toLocal);
                auto n = osg::Matrixd::transform3x3(v.n, toLocal); n.normalize(); normals->push_back(n);
                uv->push_back(v.uv); color->push_back(v.color);
            }
            out->setVertexArray(positions); out->setNormalArray(normals, osg::Array::BIND_PER_VERTEX);
            out->setTexCoordArray(0,uv); out->setColorArray(color,osg::Array::BIND_PER_VERTEX);
            for(unsigned unit=0;unit<texDimensions.size();++unit)
            {
                if(!texDimensions[unit])continue;
                osg::ref_ptr<osg::Vec2Array> t2 = texDimensions[unit]==2 ? new osg::Vec2Array : nullptr;
                osg::ref_ptr<osg::Vec3Array> t3 = texDimensions[unit]==3 ? new osg::Vec3Array : nullptr;
                osg::ref_ptr<osg::Vec4Array> t4 = texDimensions[unit]==4 ? new osg::Vec4Array : nullptr;
                if (t2) t2->reserve(vertices.size());
                else if (t3) t3->reserve(vertices.size());
                else if (t4) t4->reserve(vertices.size());
                for(const auto& v:vertices)
                {
                    auto t=v.tex[unit];
                    if(unit==7 && texDimensions[unit]==4)
                    {auto xyz=osg::Matrixd::transform3x3(osg::Vec3f(t.x(),t.y(),t.z()),toLocal);xyz.normalize();t=osg::Vec4f(xyz,t.w());}
                    if(t2)t2->push_back(osg::Vec2f(t.x(),t.y()));
                    else if(t3)t3->push_back(osg::Vec3f(t.x(),t.y(),t.z()));
                    else t4->push_back(t);
                }
                if(t2)out->setTexCoordArray(unit,t2);
                else if(t3)out->setTexCoordArray(unit,t3);
                else out->setTexCoordArray(unit,t4);
            }
            out->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES,0,vertices.size()));
            out->setStateSet(state); out->setUseDisplayList(false); out->setUseVertexBufferObjects(true);
            return out;
        }
        struct HelmetSurface
        {
            const Snapshot* snapshot;
            std::vector<Vertex> vertices;
            std::array<int,8> texDimensions;
        };

        static bool addHelmetSurfaces(const std::vector<HelmetSurface>& helmetSurfaces,
            const std::vector<std::array<osg::Vec3f, 3>>& capFootprint, float bloodExtent,
            const osg::Vec3f& center, const osg::Vec3f& normal, const osg::Vec3f& u, const osg::Vec3f& v,
            const osg::Matrixf& head, osg::Group* upper, osg::StateSet* capState, float& reconstructionError,
            std::size_t& resultTriangles, std::size_t& helmetInteriorTriangles, float& helmetSurfaceError, int& failure)
        {
            const auto headInv = osg::Matrixd::inverse(head);
            // Some helmets contain an opaque painted cavity floor below the neck.
            // Partition that original surface by the real cut footprint: recolor only
            // its body-facing interior, retaining every position and the exterior rim.
            struct FootprintBox
            {
                float minU = std::numeric_limits<float>::max();
                float maxU = std::numeric_limits<float>::lowest();
                float minV = std::numeric_limits<float>::max();
                float maxV = std::numeric_limits<float>::lowest();
                void expand(const osg::Vec3f& delta, const osg::Vec3f& uAxis, const osg::Vec3f& vAxis)
                {
                    const float pu = delta * uAxis, pv = delta * vAxis;
                    minU = std::min(minU, pu);
                    maxU = std::max(maxU, pu);
                    minV = std::min(minV, pv);
                    maxV = std::max(maxV, pv);
                }
                bool overlaps(const FootprintBox& other) const
                {
                    constexpr float eps = 1e-4f;
                    return maxU >= other.minU - eps && other.maxU >= minU - eps
                        && maxV >= other.minV - eps && other.maxV >= minV - eps;
                }
            };
            std::vector<FootprintBox> footprintBoxes;
            footprintBoxes.reserve(capFootprint.size());
            FootprintBox totalFootprintBox;
            for(const auto& footprint:capFootprint)
            {
                FootprintBox box;
                for(const auto& p:footprint)
                    box.expand(p-center,u,v);
                totalFootprintBox.minU=std::min(totalFootprintBox.minU,box.minU);
                totalFootprintBox.maxU=std::max(totalFootprintBox.maxU,box.maxU);
                totalFootprintBox.minV=std::min(totalFootprintBox.minV,box.minV);
                totalFootprintBox.maxV=std::max(totalFootprintBox.maxV,box.maxV);
                footprintBoxes.push_back(box);
            }
            const auto polygonBox=[&](const std::vector<Vertex>& poly)
            {
                FootprintBox box;
                for(const auto& vertex:poly)
                    box.expand(vertex.p-center,u,v);
                return box;
            };
            for(const auto& helmet:helmetSurfaces)
            {
                std::vector<Vertex> original,blood;
                for(std::size_t i=0;i+2<helmet.vertices.size();i+=3)
                {
                    std::vector<Vertex> triangle{helmet.vertices[i],helmet.vertices[i+1],helmet.vertices[i+2]};
                    auto face=(triangle[1].p-triangle[0].p)^(triangle[2].p-triangle[0].p);face.normalize();
                    if(face*normal>=-1e-6f)
                    {appendPolygon(original,triangle);continue;}
                    const auto cutDistanceFn=[&](const osg::Vec3f& point){return (point-center)*normal;};
                    appendPolygon(original,clipPolygon(triangle,cutDistanceFn,true));
                    auto below=clipPolygon(triangle,cutDistanceFn,false);
                    if(below.size()<3)continue;
                    const FootprintBox belowBox=polygonBox(below);
                    if(capFootprint.empty() || !belowBox.overlaps(totalFootprintBox))
                    {appendPolygon(original,below);continue;}
                    std::vector<std::vector<Vertex>> remaining;
                    remaining.push_back(std::move(below));
                    for(std::size_t fi=0;fi<capFootprint.size();++fi)
                    {
                        if(!belowBox.overlaps(footprintBoxes[fi]))continue;
                        const auto& footprint=capFootprint[fi];
                        const auto& fpBox=footprintBoxes[fi];
                        std::vector<std::vector<Vertex>> outside;
                        for(auto& polygon:remaining)
                        {
                            if(!polygonBox(polygon).overlaps(fpBox))
                            {outside.push_back(std::move(polygon));continue;}
                            auto inside=polygon;
                            std::vector<std::vector<Vertex>> splitOutside;
                            for(int edge=0;edge<3 && inside.size()>=3;++edge)
                            {
                                const auto a=footprint[edge],direction=footprint[(edge+1)%3]-a;
                                const auto edgeDistance=[&](const osg::Vec3f& point){return (direction^(point-a))*normal;};
                                auto piece=clipPolygon(inside,edgeDistance,false);
                                if(piece.size()>=3)splitOutside.push_back(std::move(piece));
                                inside=clipPolygon(inside,edgeDistance,true);
                            }
                            if(inside.size()>=3)
                            {
                                for(auto& vertex:inside)
                                {
                                    helmetSurfaceError=std::max(helmetSurfaceError,std::abs((vertex.p-triangle[0].p)*face));
                                    const auto delta=vertex.p-center;
                                    vertex.uv=osg::Vec2f(.5f+delta*u/(bloodExtent*2),.5f+delta*v/(bloodExtent*2));
                                    vertex.color=osg::Vec4f(1,1,1,1);
                                }
                                appendPolygon(blood,inside);
                                for(auto& piece:splitOutside)outside.push_back(std::move(piece));
                            }
                            else
                                outside.push_back(std::move(polygon));
                        }
                        if(outside.size()>4096 || original.size()+blood.size()>262144)
                        {failure=15;return false;}
                        remaining=std::move(outside);
                        if(remaining.empty())break;
                    }
                    for(const auto& polygon:remaining)appendPolygon(original,polygon);
                }
                for(int treated=0;treated<2;++treated)
                {
                    const auto& vertices=treated?blood:original;if(vertices.empty())continue;
                    auto out=makeGeometry(vertices,treated?capState:helmet.snapshot->geometry->getStateSet(),headInv,
                        treated?std::array<int,8>{}:helmet.texDimensions);
                    const auto* local=static_cast<const osg::Vec3Array*>(out->getVertexArray());
                    for(std::size_t i=0;i<local->size();++i)
                        reconstructionError=std::max(reconstructionError,((*local)[i]*osg::Matrixd(head)-vertices[i].p).length());
                    osg::ref_ptr<osg::Node> materialNode=out;
                    if(!treated)for(auto state=helmet.snapshot->statePath.rbegin();state!=helmet.snapshot->statePath.rend();++state)
                    {
                        osg::ref_ptr<osg::Group> group=new osg::Group;
                        group->setStateSet(new osg::StateSet(**state,osg::CopyOp::DEEP_COPY_USERDATA));
                        group->addChild(materialNode);materialNode=group;
                    }
                    upper->addChild(materialNode);resultTriangles+=vertices.size()/3;
                    if(treated)helmetInteriorTriangles+=vertices.size()/3;
                }
            }
            if(helmetSurfaceError>.01f){failure=14;return false;}
            return true;
        }

        bool build(const std::vector<Snapshot>& snapshots, const osg::Matrixf& neck,
            const osg::Matrixf& head, osg::StateSet* capState, float selectedCutDistance,
            osg::Vec3f normal, osg::StateSet* headCapState = nullptr, float scale = 1.f,
            std::string neckBoneName = "Bip01 Neck", std::string headBoneName = "Bip01 Head",
            bool allowGapClosing = true, bool requireZeroTears = false)
        {
            neckBone = std::move(neckBoneName);
            headBone = std::move(headBoneName);
            const float safeScale = std::max(1.f, scale);
            const float maxExtent = 40.f * safeScale;
            const float maxGap = 4.f * safeScale;
            osg::Matrixd neckInv, headInv;
            if (!neckInv.invert(osg::Matrixd(neck)) || !headInv.invert(osg::Matrixd(head)))
            {
                failure = 2;
                return false;
            }
            headInNeck = osg::Matrixd(head) * neckInv;
            bloodNeckInverse = neckInv;
            bloodHeadInverse = headInv;
            bloodSources.clear();
            articulatedSources.clear();
            articulatedSurfaces.clear();
            std::size_t bloodSourceVertices = 0;
            for (const auto& snapshot : snapshots)
            {
                if (snapshot.bodySkin || !snapshot.geometry)
                    continue;
                const auto* positions = dynamic_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray());
                if (!positions || !snapshot.sourceDrawable.valid() || positions->size() > 65535
                    || bloodSources.size() >= 64 || bloodSourceVertices + positions->size() > 131072)
                    continue;
                BloodSource source;
                source.sourceDrawable = snapshot.sourceDrawable;
                source.part = snapshot.part;
                // A range copy has no shared VBO and keeps only the exact cut
                // pose, including the head correction used for this build.
                source.positions = new osg::Vec3Array(positions->begin(), positions->end());
                source.wholeHead = snapshot.hair;
                bloodSourceVertices += positions->size();
                bloodSources.push_back(std::move(source));
            }
            // The caller already normalized and validated this exact normal
            // against the contour oracle. Renormalizing here can change strict
            // edge crossings after float rounding; retain the accepted plane.
            if (!std::isfinite(normal.x()) || !std::isfinite(normal.y()) || !std::isfinite(normal.z())
                || std::abs(normal.length2() - 1.f) > 1e-4f)
            {failure=3;return false;}
            cutDistance=selectedCutDistance;
            const osg::Vec3f center=neck.getTrans()+normal*selectedCutDistance;
            diagnosticCenter=center;diagnosticNormal=normal;
            std::vector<std::pair<osg::Vec3f,osg::Vec3f>> segments;
            std::vector<CutSegment> allOpaqueCutSegments;
            std::vector<std::pair<std::vector<osg::Vec3f>, std::vector<std::vector<int>>>> extraLoopSets;
            std::vector<CutSegment> openBodySegments;
            std::vector<std::vector<CutSegment>> perMeshOpenBodySegments;
            std::vector<CutSegment> alphaBodySegments;
            std::vector<HelmetSurface> helmetSurfaces;
            std::vector<std::array<osg::Vec3f,3>> capFootprint;
            std::array<std::vector<osg::Geometry*>, 2> rimSurfaces;
            float bloodExtent=0.f;
            for (const auto& snapshot : snapshots)
            {
                auto* geom=snapshot.geometry.get();
                if (!geom)
                    continue;
                const auto* p=dynamic_cast<const osg::Vec3Array*>(geom->getVertexArray());
                if (!p)
                    continue;
                const auto* n=dynamic_cast<const osg::Vec3Array*>(geom->getNormalArray());
                const auto* uv=dynamic_cast<const osg::Vec2Array*>(geom->getTexCoordArray(0));
                const auto* color=dynamic_cast<const osg::Vec4Array*>(geom->getColorArray());
                std::array<int,8> texDimensions{};
                for(unsigned unit=0;unit<8;++unit)
                {
                    const auto* array=geom->getTexCoordArray(unit);
                    if(array && array->getNumElements()==p->size())
                    {
                        if(dynamic_cast<const osg::Vec2Array*>(array))texDimensions[unit]=2;
                        else if(dynamic_cast<const osg::Vec3Array*>(array))texDimensions[unit]=3;
                        else if(dynamic_cast<const osg::Vec4Array*>(array))texDimensions[unit]=4;
                    }
                }
                osg::TriangleIndexFunctor<TriangleList> triangles; geom->accept(triangles);
                float minimum=std::numeric_limits<float>::max(),maximum=-minimum;
                for(const auto& vertex:*p){float d=(vertex-center)*normal;minimum=std::min(minimum,d);maximum=std::max(maximum,d);}
                diagnosticRanges.emplace_back(minimum,maximum,float(triangles.triangles.size()));
                std::vector<Vertex> halves[2];
                std::vector<BoundVertex> articulatedLower;
                std::vector<CutSegment> bodySegments;
                std::vector<int> triAction;
                const bool alphaDecor = snapshot.alphaDecor || isAlphaDecor(geom->getStateSet(), snapshot.statePath);
                if (snapshot.bodySkin && !alphaDecor)
                    triAction.reserve(triangles.triangles.size());
                for (const auto& tri : triangles.triangles)
                {
                    if (tri[0]>=p->size()||tri[1]>=p->size()||tri[2]>=p->size()) { failure = 10; return false; }
                    ++sourceTriangles;
                    std::vector<Vertex> input;
                    osg::Vec3f face=((*p)[tri[1]]-(*p)[tri[0]])^((*p)[tri[2]]-(*p)[tri[0]]); face.normalize();
                    for (auto index:tri)
                    {
                        Vertex vertex{(*p)[index],n&&n->size()==p->size()?(*n)[index]:face,
                            uv&&uv->size()==p->size()?(*uv)[index]:osg::Vec2f(),
                            color&&!color->empty()?(*color)[color->size()==p->size()?index:0]:osg::Vec4f(1,1,1,1)};
                        for(unsigned unit=0;unit<8;++unit)
                        {
                            if(texDimensions[unit]==2){const auto& t=(*static_cast<const osg::Vec2Array*>(geom->getTexCoordArray(unit)))[index];vertex.tex[unit].set(t.x(),t.y(),0,0);}
                            else if(texDimensions[unit]==3){const auto& t=(*static_cast<const osg::Vec3Array*>(geom->getTexCoordArray(unit)))[index];vertex.tex[unit]=osg::Vec4f(t,0);}
                            else if(texDimensions[unit]==4)vertex.tex[unit]=(*static_cast<const osg::Vec4Array*>(geom->getTexCoordArray(unit)))[index];
                        }
                        input.push_back(vertex);
                    }
                    if (snapshot.bodySkin)
                    {
                        std::array<BoundVertex, 3> bound;
                        bool canClip = false;
                        for (unsigned j = 0; j < 3; ++j)
                        {
                            osg::Vec3f weight;
                            weight[j] = 1.f;
                            bound[j] = { input[j], tri, weight, false };
                            if (tri[j] < snapshot.neckVertices.size() && snapshot.neckVertices[tri[j]])
                                canClip = true;
                        }
                        if (!alphaDecor)
                            triAction.push_back(canClip ? -1 : 0);
                        if (!canClip)
                        {
                            if (((bound[1].vertex.p - bound[0].vertex.p)
                                    ^ (bound[2].vertex.p - bound[0].vertex.p)).length2() > 1e-12f)
                                for (const auto& bv : bound) articulatedLower.push_back(bv);
                            continue;
                        }
                        appendCutSegment({ input[0].p, input[1].p, input[2].p }, center, normal, bodySegments);
                        std::vector<BoundVertex> polyLow;
                        std::vector<Vertex> polyHigh;
                        for (int i = 0; i < 3; ++i)
                        {
                            const auto& a = bound[i];
                            const auto& b = bound[(i + 1) % 3];
                            const float da = (a.vertex.p - center) * normal, db = (b.vertex.p - center) * normal;
                            if (da <= 0.f)
                            {
                                polyLow.push_back(a);
                                if (std::abs(da) < 1e-5f) polyLow.back().fixed = true;
                            }
                            if (da >= 0.f)
                                polyHigh.push_back(a.vertex);
                            if ((da < 0.f && db > 0.f) || (da > 0.f && db < 0.f))
                            {
                                const float t = da / (da - db);
                                polyLow.push_back(a.mix(b, t));
                                polyHigh.push_back(a.vertex.mix(b.vertex, t));
                            }
                        }
                        for (std::size_t i = 1; i + 1 < polyLow.size(); ++i)
                            if (((polyLow[i].vertex.p - polyLow[0].vertex.p)
                                    ^ (polyLow[i + 1].vertex.p - polyLow[0].vertex.p)).length2() > 1e-12f)
                            {
                                articulatedLower.push_back(polyLow[0]);
                                articulatedLower.push_back(polyLow[i]);
                                articulatedLower.push_back(polyLow[i + 1]);
                            }
                        appendPolygon(halves[1], polyHigh);
                        continue;
                    }
                    if (snapshot.hair) { halves[1].insert(halves[1].end(),input.begin(),input.end()); continue; }
                    if (!alphaDecor && !snapshot.helmet)
                    {
                        appendCutSegment({input[0].p,input[1].p,input[2].p},center,normal,segments);
                        appendCutSegment({input[0].p,input[1].p,input[2].p},center,normal,allOpaqueCutSegments);
                    }
                    else if (!alphaDecor)
                        appendCutSegment({input[0].p,input[1].p,input[2].p},center,normal,segments);
                    for (int side=0;side<2;++side)
                    {
                        std::vector<Vertex> poly;
                        for (int i=0;i<3;++i)
                        {
                            const auto& a=input[i]; const auto& b=input[(i+1)%3];
                            float da=(a.p-center)*normal,db=(b.p-center)*normal;
                            bool inside=side?da>=0:da<=0;
                            if (inside) poly.push_back(a);
                            if ((da<0&&db>0)||(da>0&&db<0))
                            { auto v=a.mix(b,da/(da-db));poly.push_back(v); }
                        }
                        for (std::size_t i=1;i+1<poly.size();++i)
                        { halves[side].push_back(poly[0]);halves[side].push_back(poly[i]);halves[side].push_back(poly[i+1]); }
                    }
                }
                if (snapshot.bodySkin)
                {
                    if (!alphaDecor && !triAction.empty())
                        seamTearEdges += countSeamTearEdges(*p, triangles.triangles, triAction, center, normal);
                    if (!bodySegments.empty())
                    {
                        if (alphaDecor)
                            alphaBodySegments.insert(alphaBodySegments.end(), bodySegments.begin(), bodySegments.end());
                        else
                        {
                            allOpaqueCutSegments.insert(allOpaqueCutSegments.end(), bodySegments.begin(), bodySegments.end());
                            std::vector<osg::Vec3f> bodyPoints;
                            std::vector<std::vector<int>> bodyLoops;
                            if (buildCutContours(bodySegments, bodyPoints, bodyLoops) == 0)
                                extraLoopSets.emplace_back(std::move(bodyPoints), std::move(bodyLoops));
                            else
                            {
                                openBodySegments.insert(openBodySegments.end(), bodySegments.begin(), bodySegments.end());
                                perMeshOpenBodySegments.push_back(std::move(bodySegments));
                            }
                        }
                    }
                    auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(snapshot.sourceDrawable.get());
                    if (!rig) { failure = 11; return false; }
                    auto source = std::make_shared<ArticulatedSource>();
                    source->sourceDrawable = snapshot.sourceDrawable;
                    source->snapshotGeometry = snapshot.geometry;
                    source->rig = rig;
                    for (auto* node : snapshot.sourcePath) source->sourcePath.emplace_back(node);
                    source->bones = snapshot.liveBones;
                    source->neckBone = neckBone;
                    source->neckOverrides = snapshot.neckBoneOverrides;
                    source->neckVertices = snapshot.neckVertices;
                    source->initialInverse = neckInv;
                    articulatedSources.push_back(source);
                    if (!articulatedLower.empty())
                    {
                        auto surface = makeArticulatedSurface(source, std::move(articulatedLower), geom->getStateSet(), texDimensions);
                        const auto* vp = static_cast<const osg::Vec3Array*>(surface->getVertexArray());
                        for (std::size_t i = 0; i < vp->size(); ++i)
                            reconstructionError = std::max(reconstructionError, ((*vp)[i] * osg::Matrixd(neck) - surface->vertices[i].vertex.p).length());
                        osg::ref_ptr<osg::Node> materialNode = surface;
                        for (auto state = snapshot.statePath.rbegin(); state != snapshot.statePath.rend(); ++state)
                        {
                            osg::ref_ptr<osg::Group> group = new osg::Group;
                            group->setStateSet(new osg::StateSet(**state, osg::CopyOp::DEEP_COPY_USERDATA));
                            group->addChild(materialNode);
                            materialNode = group;
                        }
                        lower->addChild(materialNode);
                        if (!snapshot.hair)
                            rimSurfaces[0].push_back(surface);
                        resultTriangles += surface->vertices.size() / 3;
                        articulatedSurfaces.push_back(surface);
                    }
                    if (!halves[1].empty())
                    {
                        auto out = makeGeometry(halves[1], geom->getStateSet(), headInv, texDimensions);
                        const auto* vp = static_cast<const osg::Vec3Array*>(out->getVertexArray());
                        for (std::size_t i = 0; i < vp->size(); ++i)
                            reconstructionError = std::max(reconstructionError, ((*vp)[i] * osg::Matrixd(head) - halves[1][i].p).length());
                        osg::ref_ptr<osg::Node> materialNode = out;
                        for (auto state = snapshot.statePath.rbegin(); state != snapshot.statePath.rend(); ++state)
                        {
                            osg::ref_ptr<osg::Group> group = new osg::Group;
                            group->setStateSet(new osg::StateSet(**state, osg::CopyOp::DEEP_COPY_USERDATA));
                            group->addChild(materialNode);
                            materialNode = group;
                        }
                        upper->addChild(materialNode);
                        if (!snapshot.hair && !snapshot.helmet)
                            rimSurfaces[1].push_back(out);
                        resultTriangles += halves[1].size() / 3;
                    }
                    continue;
                }
                if(snapshot.helmet)
                {
                    helmetSurfaces.push_back({&snapshot,std::move(halves[1]),texDimensions});
                    continue;
                }
                for(int side=0;side<2;++side) if(!halves[side].empty())
                {
                    auto out=makeGeometry(halves[side],geom->getStateSet(),side?headInv:neckInv,texDimensions);
                    auto* vp=static_cast<osg::Vec3Array*>(out->getVertexArray());
                    for(std::size_t i=0;i<vp->size();++i)
                        reconstructionError=std::max(reconstructionError,((*vp)[i]*osg::Matrixd(side?head:neck)-halves[side][i].p).length());
                    osg::ref_ptr<osg::Node> materialNode=out;
                    for(auto state=snapshot.statePath.rbegin();state!=snapshot.statePath.rend();++state)
                    {
                        osg::ref_ptr<osg::Group> group=new osg::Group;
                        group->setStateSet(new osg::StateSet(**state,osg::CopyOp::DEEP_COPY_USERDATA));
                        group->addChild(materialNode);materialNode=group;
                    }
                    if (!snapshot.hair)
                        rimSurfaces[side].push_back(out);
                    (side?upper:lower)->addChild(materialNode);resultTriangles+=halves[side].size()/3;
                }
            }
            // Weld open body submeshes together (e.g. multi-material creature skins)
            // before falling back to per-mesh gap closing. Never accept an uncapped opaque body mesh.
            bool uncappedOpaqueBody = false;
            if (!openBodySegments.empty())
            {
                std::vector<osg::Vec3f> bodyPoints;
                std::vector<std::vector<int>> bodyLoops;
                bool closed = buildCutContours(openBodySegments, bodyPoints, bodyLoops) == 0;
                if (!closed && allowGapClosing && closeOpenCutChains(openBodySegments, maxGap))
                    closed = buildCutContours(openBodySegments, bodyPoints, bodyLoops) == 0;
                if (closed)
                    extraLoopSets.emplace_back(std::move(bodyPoints), std::move(bodyLoops));
                else
                {
                    for (auto& meshSegs : perMeshOpenBodySegments)
                    {
                        bodyPoints.clear();
                        bodyLoops.clear();
                        if (allowGapClosing && closeOpenCutChains(meshSegs, maxGap)
                            && buildCutContours(meshSegs, bodyPoints, bodyLoops) == 0)
                            extraLoopSets.emplace_back(std::move(bodyPoints), std::move(bodyLoops));
                        else
                        {
                            uncappedOpaqueBody = true;
                            ++uncappedOpaqueMeshes;
                        }
                    }
                }
            }
            if (uncappedOpaqueBody)
            {
                failure = 4;
                return false;
            }
            if (segments.empty() && extraLoopSets.empty() && !alphaBodySegments.empty())
            {
                std::vector<osg::Vec3f> bodyPoints;
                std::vector<std::vector<int>> bodyLoops;
                bool closed = buildCutContours(alphaBodySegments, bodyPoints, bodyLoops) == 0;
                if (!closed && allowGapClosing && closeOpenCutChains(alphaBodySegments, maxGap))
                    closed = buildCutContours(alphaBodySegments, bodyPoints, bodyLoops) == 0;
                if (closed)
                    extraLoopSets.emplace_back(std::move(bodyPoints), std::move(bodyLoops));
            }
            // Weld geometric seams, not texture indices. Reject open/nonmanifold contours rather than leave holes.
            std::vector<osg::Vec3f> points;
            std::vector<std::vector<int>> loops;
            if (!segments.empty() || extraLoopSets.empty())
            {
                int contourFailure = buildCutContours(segments, points, loops);
                if (contourFailure && allowGapClosing && !segments.empty() && closeOpenCutChains(segments, maxGap))
                {
                    points.clear();
                    loops.clear();
                    contourFailure = buildCutContours(segments, points, loops);
                }
                if (contourFailure)
                {
                    if (extraLoopSets.empty() || !allowGapClosing)
                    { failure = contourFailure; return false; }
                    points.clear();
                    loops.clear();
                }
            }
            for (const auto& [extraPoints, extraLoops] : extraLoopSets)
            {
                const int base = static_cast<int>(points.size());
                points.insert(points.end(), extraPoints.begin(), extraPoints.end());
                for (const auto& loop : extraLoops)
                {
                    std::vector<int> shifted;
                    shifted.reserve(loop.size());
                    for (int idx : loop) shifted.push_back(base + idx);
                    loops.push_back(std::move(shifted));
                }
            }
            if (loops.empty()) { failure = 4; return false; }
            osg::Vec3f u=normal^osg::Vec3f(0,0,1);if(u.length2()<.01f)u=normal^osg::Vec3f(0,1,0);u.normalize();
            osg::Vec3f v=normal^u;
            const auto caps = buildCutCapMesh(points, loops, center, normal, maxExtent);
            if (caps.failure) { failure = caps.failure; return false; }
            bloodExtent = caps.extent;
            capLoops = caps.contours;
            capFootprint = caps.triangles;
            std::vector<std::vector<osg::Vec3f>> capRingsForAudit;
            for (const auto& triangle : caps.triangles)
                capRingsForAudit.emplace_back(triangle.begin(), triangle.end());
            for (int side = 0; side < 2; ++side)
            {
                std::vector<Vertex> cap;
                for (auto triangle : caps.triangles)
                {
                    if (side) std::swap(triangle[1], triangle[2]);
                    for (const auto& point : triangle)
                    {
                        const auto delta = point - center;
                        cap.push_back({ point, side ? -normal : normal,
                            osg::Vec2f(.5f + delta * u / (bloodExtent * 2), .5f + delta * v / (bloodExtent * 2)),
                            osg::Vec4f(1, 1, 1, 1) });
                    }
                }
                (side ? upper : lower)->addChild(makeGeometry(cap,
                    side && headCapState ? headCapState : capState, side ? headInv : neckInv));
                capTriangles += cap.size() / 3;
            }
            openCutEdges = countUncoveredCutSegments(allOpaqueCutSegments, capRingsForAudit, center, u, v, .75f * safeScale);
            if ((!allowGapClosing || requireZeroTears)
                && (openCutEdges > 0 || seamTearEdges > 0 || uncappedOpaqueMeshes > 0))
            {
                failure = 4;
                return false;
            }
            if (!addHelmetSurfaces(helmetSurfaces, capFootprint, bloodExtent, center, normal, u, v,
                    head, upper, headCapState ? headCapState : capState, reconstructionError, resultTriangles,
                    helmetInteriorTriangles, helmetSurfaceError, failure))
                return false;
            osg::Vec3f surfaceCenter;
            for(const auto& point:points)surfaceCenter+=point;
            surfaceCenter/=float(points.size());
            for(const auto& point:points)surfaceRadius=std::max(surfaceRadius,(point-surfaceCenter).length());
            for(int side=0;side<2;++side)
            {
                const auto& inverse=side?headInv:neckInv;
                surfaceCenters[side]=surfaceCenter*inverse;
                surfaceU[side]=osg::Matrixd::transform3x3(u,inverse);
                surfaceV[side]=osg::Matrixd::transform3x3(side?-v:v,inverse);
                osg::ref_ptr<CutRim> rim = new CutRim;
                for (auto* surface : rimSurfaces[side])
                    rim->add(*surface, osg::Matrixd(side ? head : neck), points, surfaceCenter, u, v,
                        surfaceRadius, .37f * selectedCutDistance);
                rim->attach(*(side ? upper : lower));
            }
            const bool ok = capLoops > 0 && capTriangles > 0 && reconstructionError < .02f;
            failure = ok ? 0 : 10;
            return ok;
        }
    };
}
#endif
