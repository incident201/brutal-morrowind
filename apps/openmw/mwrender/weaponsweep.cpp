#include "weaponsweep.hpp"
#include "weaponsweepdebug.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <set>
#include <unordered_map>

#include <osg/Geometry>
#include <osg/TriangleIndexFunctor>

#include <Jolt/Jolt.h>
#include <Jolt/Geometry/ConvexHullBuilder.h>

#include <components/esm/defs.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/misc/convert.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/meleeocclusion.hpp"
#include "../mwmechanics/wristcontact.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/inventorystore.hpp"

#include "camera.hpp"
#include "npcguardik.hpp"
#include "renderingmanager.hpp"
#include "swordsegmentintersector.hpp"
#include "vismask.hpp"
#include "weaponactoranimation.hpp"

namespace MWRender
{
    namespace
    {
        bool isFiniteVec(const osg::Vec3f& p)
        {
            return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z());
        }

        bool isBetterActorContact(float candidateWhen, SweepContactKind candidateKind, WeaponZone candidateZone,
            const SweepContact& existing, float guardTieWindow = 0.025f)
        {
            const bool involvesGuard
                = candidateKind == SweepContactKind::Guard || existing.kind == SweepContactKind::Guard;
            const float tieWindow = involvesGuard ? guardTieWindow : 0.025f;
            if (std::abs(candidateWhen - existing.when) <= tieWindow)
            {
                const int candidatePrio = (candidateKind == SweepContactKind::Guard ? 2 : 0)
                    + (candidateZone == WeaponZone::Blade ? 1 : 0);
                const int existingPrio = (existing.kind == SweepContactKind::Guard ? 2 : 0)
                    + (existing.zone == WeaponZone::Blade ? 1 : 0);
                if (candidatePrio != existingPrio)
                    return candidatePrio > existingPrio;
                return candidateWhen + 0.001f < existing.when;
            }
            return candidateWhen + tieWindow < existing.when;
        }

        bool isDynamicProp(MWBase::World& world, const MWWorld::Ptr& ptr)
        {
            return !ptr.isEmpty() && ptr != world.getHeldObject()
                && ((ptr.getClass().isItem(ptr) && world.canHoldObject(ptr)) || world.getSceneryMass(ptr) > 0.f);
        }

        class WeaponMeshVisitor : public osg::NodeVisitor
        {
            static constexpr std::size_t kMaxCollectedEdges = 4096;
            static constexpr std::size_t kNumSupportDirs = 26;

            struct GeometryEntry
            {
                const osg::Geometry* geometry = nullptr;
                osg::Matrixf local;
                std::size_t vertexCount = 0;
            };

            struct BoundedEdgeReservoir
            {
                const osg::Vec3Array* vertices = nullptr;
                osg::Matrixf local;
                std::size_t limit = 0;
                std::size_t seen = 0;
                std::uint64_t rngState = 0x9e3779b97f4a7c15ULL;
                std::vector<std::pair<unsigned int, unsigned int>> edges;
                std::array<std::pair<osg::Vec3f, osg::Vec3f>, 6>* extremeEdges = nullptr;
                std::array<float, 6>* extremeSupport = nullptr;
                std::array<bool, 6>* hasExtremeEdge = nullptr;

                std::uint64_t nextRand()
                {
                    std::uint64_t x = rngState;
                    x ^= x << 13;
                    x ^= x >> 7;
                    x ^= x << 17;
                    rngState = x;
                    return x;
                }

                void considerEdge(unsigned int a, unsigned int b, const osg::Vec3f& pa, const osg::Vec3f& pb)
                {
                    if (a == b || !isFiniteVec(pa) || !isFiniteVec(pb))
                        return;
                    if (a > b)
                        std::swap(a, b);

                    for (unsigned axis = 0; axis < 3; ++axis)
                    {
                        const float negVal = std::max(-pa[axis], -pb[axis]);
                        const unsigned negIdx = axis * 2;
                        if (!(*hasExtremeEdge)[negIdx] || negVal > (*extremeSupport)[negIdx])
                        {
                            (*extremeSupport)[negIdx] = negVal;
                            (*extremeEdges)[negIdx] = { pa, pb };
                            (*hasExtremeEdge)[negIdx] = true;
                        }
                        const float posVal = std::max(pa[axis], pb[axis]);
                        const unsigned posIdx = axis * 2 + 1;
                        if (!(*hasExtremeEdge)[posIdx] || posVal > (*extremeSupport)[posIdx])
                        {
                            (*extremeSupport)[posIdx] = posVal;
                            (*extremeEdges)[posIdx] = { pa, pb };
                            (*hasExtremeEdge)[posIdx] = true;
                        }
                    }

                    if (limit == 0)
                        return;
                    ++seen;
                    if (edges.size() < limit)
                        edges.emplace_back(a, b);
                    else
                    {
                        const std::size_t slot = static_cast<std::size_t>(nextRand() % seen);
                        if (slot < limit)
                            edges[slot] = { a, b };
                    }
                }

                void operator()(unsigned int a, unsigned int b, unsigned int c)
                {
                    if (!vertices)
                        return;
                    const std::size_t count = vertices->size();
                    if (a >= count || b >= count || c >= count)
                        return;
                    const osg::Vec3f pa = (*vertices)[a] * local;
                    const osg::Vec3f pb = (*vertices)[b] * local;
                    const osg::Vec3f pc = (*vertices)[c] * local;
                    considerEdge(a, b, pa, pb);
                    considerEdge(b, c, pb, pc);
                    considerEdge(c, a, pc, pa);
                }
            };

            static const std::array<osg::Vec3f, kNumSupportDirs>& supportDirections()
            {
                static const std::array<osg::Vec3f, kNumSupportDirs> dirs = [] {
                    std::array<osg::Vec3f, kNumSupportDirs> result;
                    std::size_t idx = 0;
                    for (int x = -1; x <= 1; ++x)
                        for (int y = -1; y <= 1; ++y)
                            for (int z = -1; z <= 1; ++z)
                                if (x != 0 || y != 0 || z != 0)
                                    result[idx++] = osg::Vec3f(
                                        static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
                    return result;
                }();
                return dirs;
            }

            osg::Matrixf mRootInverse;
            std::vector<GeometryEntry> mGeometries;
            std::array<osg::Vec3f, kNumSupportDirs> mExtremeVertices{};
            std::array<float, kNumSupportDirs> mExtremeVertexSupport{};
            std::array<bool, kNumSupportDirs> mHasExtremeVertex{};

        public:
            std::vector<std::pair<osg::Vec3f, osg::Vec3f>> edges;
            osg::BoundingBoxf bounds;
            float tip = -std::numeric_limits<float>::infinity();

            explicit WeaponMeshVisitor(osg::Node* root)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
                mExtremeVertexSupport.fill(-std::numeric_limits<float>::infinity());
                osg::Matrixd invRootD;
                if (invRootD.invert(osg::computeLocalToWorld(osg::NodePath{ root })))
                    mRootInverse = osg::Matrixf(invRootD);
                else
                    mRootInverse.makeIdentity();
                setTraversalMask(~(Mask_UpdateVisitor | Mask_Effect | Mask_ParticleSystem));
            }

            std::vector<osg::Vec3f> buildRecoilHull() const
            {
                if (edges.size() < 3 || edges.size() > 100000)
                    return {};
                JPH::ConvexHullBuilder::Positions points;
                points.reserve(edges.size() * 2 + kNumSupportDirs);
                for (const auto& [a, b] : edges)
                {
                    points.push_back(Misc::Convert::toJolt<JPH::Vec3>(a));
                    points.push_back(Misc::Convert::toJolt<JPH::Vec3>(b));
                }
                for (std::size_t i = 0; i < kNumSupportDirs; ++i)
                    if (mHasExtremeVertex[i])
                        points.push_back(Misc::Convert::toJolt<JPH::Vec3>(mExtremeVertices[i]));
                JPH::ConvexHullBuilder hull(points);
                const char* error = nullptr;
                const auto result = hull.Initialize(128, .01f, error);
                if (result != JPH::ConvexHullBuilder::EResult::Success
                    && result != JPH::ConvexHullBuilder::EResult::MaxVerticesReached)
                    return {};
                std::vector<osg::Vec3f> support;
                support.reserve(hull.GetNumVerticesUsed());
                std::vector<bool> used(points.size());
                for (const auto* face : hull.GetFaces())
                {
                    const auto* edge = face->mFirstEdge;
                    do
                    {
                        const int index = edge->mStartIdx;
                        if (!used[index])
                        {
                            support.push_back(Misc::Convert::toOsg(points[index]));
                            used[index] = true;
                        }
                        edge = edge->mNextEdge;
                    } while (edge != face->mFirstEdge);
                }
                return support;
            }

            void limitSamples()
            {
                constexpr std::size_t limit = 64;
                if (edges.size() <= limit)
                    return;
                std::vector<std::pair<osg::Vec3f, osg::Vec3f>> selected;
                std::vector<bool> used(edges.size(), false);
                std::vector<float> distance(edges.size(), std::numeric_limits<float>::infinity());
                const auto take = [&](std::size_t index) {
                    if (used[index])
                        return;
                    used[index] = true;
                    const auto edge = edges[index];
                    selected.push_back(edge);
                    for (std::size_t i = 0; i < edges.size(); ++i)
                    {
                        const auto center = (edges[i].first + edges[i].second) * .5f;
                        distance[i] = std::min(distance[i],
                            std::min((center - edge.first).length2(), (center - edge.second).length2()));
                    }
                };
                for (unsigned axis = 0; axis < 3; ++axis)
                    for (const float sign : { -1.f, 1.f })
                    {
                        std::size_t best = 0;
                        float support = -std::numeric_limits<float>::infinity();
                        for (std::size_t i = 0; i < edges.size(); ++i)
                        {
                            const float value = std::max(edges[i].first[axis] * sign, edges[i].second[axis] * sign);
                            if (value > support)
                            {
                                support = value;
                                best = i;
                            }
                        }
                        take(best);
                    }
                while (selected.size() < limit)
                {
                    std::size_t best = edges.size();
                    float farthest = -1.f;
                    for (std::size_t i = 0; i < edges.size(); ++i)
                        if (!used[i] && distance[i] > farthest)
                        {
                            best = i;
                            farthest = distance[i];
                        }
                    if (best == edges.size())
                        break;
                    take(best);
                }
                edges = std::move(selected);
            }

            void apply(osg::Geometry& geometry) override
            {
                const auto* array = dynamic_cast<const osg::Vec3Array*>(geometry.getVertexArray());
                if (!array || array->empty())
                    return;
                const osg::Matrixf local = osg::computeLocalToWorld(getNodePath()) * mRootInverse;
                const auto& dirs = supportDirections();
                for (const auto& vertex : *array)
                {
                    const osg::Vec3f point = vertex * local;
                    if (!isFiniteVec(point))
                        continue;
                    tip = std::max(tip, point.y());
                    bounds.expandBy(point);
                    for (std::size_t i = 0; i < kNumSupportDirs; ++i)
                    {
                        const float proj = point * dirs[i];
                        if (!mHasExtremeVertex[i] || proj > mExtremeVertexSupport[i])
                        {
                            mExtremeVertexSupport[i] = proj;
                            mExtremeVertices[i] = point;
                            mHasExtremeVertex[i] = true;
                        }
                    }
                }
                mGeometries.push_back({ &geometry, local, array->size() });
            }

            void finalize()
            {
                if (mGeometries.empty())
                    return;
                // Process lower-vertex-count geometries first so simple blades never starve behind ornate hilts,
                // while rolling unused budget forward to higher-detail parts.
                std::stable_sort(mGeometries.begin(), mGeometries.end(),
                    [](const GeometryEntry& a, const GeometryEntry& b) { return a.vertexCount < b.vertexCount; });

                std::array<std::pair<osg::Vec3f, osg::Vec3f>, 6> extremeEdges{};
                std::array<float, 6> extremeSupport{};
                extremeSupport.fill(-std::numeric_limits<float>::infinity());
                std::array<bool, 6> hasExtremeEdge{};

                edges.reserve(std::min(kMaxCollectedEdges, mGeometries.size() * 64 + 6));
                for (std::size_t gi = 0; gi < mGeometries.size(); ++gi)
                {
                    const auto& entry = mGeometries[gi];
                    const auto* array = dynamic_cast<const osg::Vec3Array*>(entry.geometry->getVertexArray());
                    if (!array || array->empty())
                        continue;
                    const std::size_t remaining = edges.size() < kMaxCollectedEdges
                        ? (kMaxCollectedEdges - edges.size())
                        : 0;
                    const std::size_t remainingGeoms = mGeometries.size() - gi;
                    const std::size_t geomBudget
                        = remaining > 0 ? std::max<std::size_t>(1, remaining / remainingGeoms) : 0;

                    osg::TriangleIndexFunctor<BoundedEdgeReservoir> collector;
                    collector.vertices = array;
                    collector.local = entry.local;
                    collector.limit = geomBudget;
                    collector.rngState = 0x9e3779b97f4a7c15ULL ^ (static_cast<std::uint64_t>(gi + 1) * 0xbf58476d1ce4e5b9ULL);
                    collector.extremeEdges = &extremeEdges;
                    collector.extremeSupport = &extremeSupport;
                    collector.hasExtremeEdge = &hasExtremeEdge;
                    if (geomBudget > 0)
                        collector.edges.reserve(std::min<std::size_t>(geomBudget, entry.vertexCount * 3));
                    entry.geometry->accept(collector);

                    if (!collector.edges.empty())
                    {
                        std::sort(collector.edges.begin(), collector.edges.end());
                        collector.edges.erase(
                            std::unique(collector.edges.begin(), collector.edges.end()), collector.edges.end());
                        for (const auto& [a, b] : collector.edges)
                        {
                            if (edges.size() >= kMaxCollectedEdges)
                                break;
                            edges.emplace_back((*array)[a] * entry.local, (*array)[b] * entry.local);
                        }
                    }
                }

                for (std::size_t i = 0; i < 6; ++i)
                    if (hasExtremeEdge[i])
                        edges.push_back(extremeEdges[i]);
            }
        };

        bool isSolidSceneryHit(const MWPhysics::RayCastingResult& hit)
        {
            const auto& ptr = hit.mHitObject;
            if (ptr.isEmpty())
                return true;
            if (!(hit.mCollisionGroup & MWPhysics::Layers::SCENERY))
                return false;
            const unsigned int type = ptr.getType();
            return type == ESM::REC_STAT || type == ESM::REC_DOOR || type == ESM::REC_ACTI || type == ESM::REC_CONT
                || type == ESM::REC_STAT4 || type == ESM::REC_DOOR4 || type == ESM::REC_ACTI4
                || type == ESM::REC_CONT4;
        }

        bool isClearSceneryLine(MWBase::World& world, const osg::Vec3f& origin, const osg::Vec3f& point,
            const MWWorld::Ptr& target, std::vector<MWWorld::ConstPtr>& ignoreScratch)
        {
            constexpr int coverMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
                | MWPhysics::Layers::HEIGHTMAP;
            ignoreScratch.clear();
            ignoreScratch.push_back(target);
            const auto cover = world.getRayCasting()->castRay(origin, point, ignoreScratch, {}, coverMask);
            return !cover.mHit || (cover.mHitPos - origin).length() + 0.5f >= (point - origin).length();
        }

        bool segmentHitsBox(const osg::Vec3f& a, const osg::Vec3f& b, const osg::BoundingBoxf& box)
        {
            if (!box.valid())
                return false;
            osg::BoundingBoxf seg;
            seg.expandBy(a);
            seg.expandBy(b);
            return seg.intersects(box);
        }

        osg::Matrixd projectFirstPersonMatrixD(const osg::Matrixd& poseD, const osg::Matrixd& cameraWorldD,
            const osg::Matrixd& invCameraWorldD, float fovRatio)
        {
            if (std::abs(fovRatio - 1.f) < 1e-5f)
                return poseD;
            const double ratioD = static_cast<double>(fovRatio);
            return poseD * invCameraWorldD * osg::Matrixd::scale(ratioD, ratioD, 1.0) * cameraWorldD;
        }

        osg::Matrixd depthScaleFirstPersonMatrixD(const osg::Matrixd& projectedPoseD, const osg::Matrixd& cameraWorldD,
            const osg::Matrixd& invCameraWorldD, float depthScale)
        {
            if (depthScale <= 1.001f)
                return projectedPoseD;
            const double sd = static_cast<double>(depthScale);
            return projectedPoseD * invCameraWorldD * osg::Matrixd::scale(sd, sd, sd) * cameraWorldD;
        }
    }

    WeaponPoseDecomposed::WeaponPoseDecomposed(const osg::Matrixf& matrix)
    {
        matrix.decompose(translation, rotation, scale, scaleRotation);
    }

    WeaponZone classifyWeaponZone(const osg::Vec3f& localPoint, const ESM::RefId& weaponType, float base, float tip)
    {
        const float span = tip - base;
        if (!(span > 1e-3f) || !std::isfinite(span) || weaponType.empty())
            return WeaponZone::Blade;
        const float frac = (localPoint.y() - base) / span;
        if (weaponType == ESM::WeaponType::AxeOneHand || weaponType == ESM::WeaponType::AxeTwoHand
            || weaponType == ESM::WeaponType::BluntOneHand || weaponType == ESM::WeaponType::BluntTwoClose)
        {
            if (frac >= 0.52f)
                return WeaponZone::Blade;
            return frac <= 0.20f ? WeaponZone::Grip : WeaponZone::Shaft;
        }
        if (weaponType == ESM::WeaponType::SpearTwoWide)
        {
            if (frac >= 0.62f)
                return WeaponZone::Blade;
            return frac <= 0.18f ? WeaponZone::Grip : WeaponZone::Shaft;
        }
        if (weaponType == ESM::WeaponType::BluntTwoWide)
        {
            if (frac >= 0.58f || frac <= 0.34f)
                return WeaponZone::Blade;
            return WeaponZone::Shaft;
        }
        if (weaponType == ESM::WeaponType::ShortBladeOneHand || weaponType == ESM::WeaponType::LongBladeOneHand
            || weaponType == ESM::WeaponType::LongBladeTwoHand)
        {
            return frac >= 0.14f ? WeaponZone::Blade : WeaponZone::Grip;
        }
        return WeaponZone::Blade;
    }

    WeaponMeshGeometry extractWeaponMesh(osg::Node* root, bool buildRecoilHull)
    {
        WeaponMeshGeometry result;
        if (!root)
            return result;
        WeaponMeshVisitor mesh(root);
        root->accept(mesh);
        mesh.finalize();
        if (buildRecoilHull)
            result.recoilHull = mesh.buildRecoilHull();
        mesh.limitSamples();
        result.tip = std::isfinite(mesh.tip) ? mesh.tip : 0.f;
        result.base = 0.f;
        result.localBounds = mesh.bounds;
        const auto vertex = [&](const osg::Vec3f& point) {
            const auto found = std::find_if(result.vertices.begin(), result.vertices.end(),
                [&](const osg::Vec3f& v) { return (point - v).length2() < 1e-8f; });
            if (found != result.vertices.end())
                return static_cast<std::size_t>(found - result.vertices.begin());
            result.vertices.push_back(point);
            return result.vertices.size() - 1;
        };
        std::set<std::pair<std::size_t, std::size_t>> unique;
        if (std::isfinite(mesh.tip))
        {
            for (const auto& [a, b] : mesh.edges)
            {
                result.base = std::min({ result.base, a.y(), b.y() });
                auto i = vertex(a), j = vertex(b);
                if (i > j)
                    std::swap(i, j);
                if (i != j && unique.emplace(i, j).second)
                    result.edges.emplace_back(i, j);
            }
        }
        return result;
    }

    WeaponMeshGeometry buildUnarmedHandGeometry(float radius)
    {
        WeaponMeshGeometry result;
        const float r = std::max(radius, 2.f);
        result.vertices = {
            { r, 0.f, 0.f }, { -r, 0.f, 0.f },
            { 0.f, r * 1.4f, 0.f }, { 0.f, -r * 0.6f, 0.f },
            { 0.f, 0.f, r }, { 0.f, 0.f, -r },
        };
        result.edges = {
            { 0, 2 }, { 1, 2 }, { 4, 2 }, { 5, 2 },
            { 0, 3 }, { 1, 3 }, { 4, 3 }, { 5, 3 },
            { 0, 4 }, { 4, 1 }, { 1, 5 }, { 5, 0 },
        };
        for (const auto& v : result.vertices)
            result.localBounds.expandBy(v);
        result.base = -r * 0.6f;
        result.tip = r * 1.4f;
        return result;
    }

    bool ensureWeaponSweepMesh(
        WeaponPoseHistory& state, osg::Node* node, const ESM::RefId& weaponType, bool buildRecoilHull)
    {
        if (!node)
            return false;
        const bool wantSyntheticHand = weaponType.empty();
        const bool nodeChanged = node != state.node.get() || state.isSyntheticHand != wantSyntheticHand;
        const bool typeChanged = state.cachedWeaponType != weaponType;
        if (nodeChanged || typeChanged)
            state.recoilHullAttempted = false;
        const bool needRecoilHull
            = buildRecoilHull && !wantSyntheticHand && state.mesh.recoilHull.empty() && !state.recoilHullAttempted;
        if (nodeChanged || needRecoilHull)
        {
            state.node = node;
            state.isSyntheticHand = wantSyntheticHand;
            state.cachedWeaponType = weaponType;
            state.recoilHullAttempted = buildRecoilHull && !wantSyntheticHand;
            if (nodeChanged)
            {
                state.history = false;
                state.materialWitness = false;
                state.recoilAge = -1.f;
            }
            state.mesh = wantSyntheticHand ? buildUnarmedHandGeometry(6.5f) : extractWeaponMesh(node, buildRecoilHull);
        }
        else if (typeChanged)
        {
            state.cachedWeaponType = weaponType;
        }
        return !state.mesh.empty();
    }

    WeaponColliderAdjust computeWeaponColliderAdjust(bool isPlayer, bool firstPersonViewmodel,
        const ESM::RefId& weaponType, const WeaponMeshGeometry& mesh, const osg::Vec3f& aimForward)
    {
        WeaponColliderAdjust adj;
        const float rawLen = std::max(0.f, mesh.tip - mesh.base);
        if (isPlayer)
        {
            const float downwardBonus = (firstPersonViewmodel && aimForward.z() < -0.35f) ? 0.12f : 0.f;
            if (weaponType.empty())
            {
                adj.combatDepthScale = firstPersonViewmodel ? (1.32f + downwardBonus) : 1.f;
                adj.tipExtension = 10.f;
                adj.halfWidth = 5.5f;
                adj.forwardBias = 16.f;
                adj.aimForward = aimForward;
            }
            else if (weaponType == ESM::WeaponType::ShortBladeOneHand)
            {
                const float estLen = rawLen > 1.f ? rawLen : 26.f;
                adj.combatDepthScale = firstPersonViewmodel ? (1.34f + downwardBonus) : 1.f;
                adj.tipExtension = std::clamp(estLen * 0.24f, 8.f, 13.f);
                adj.halfWidth = 4.2f;
                adj.forwardBias = firstPersonViewmodel ? 10.f : 4.f;
                adj.aimForward = aimForward;
            }
            else if (weaponType == ESM::WeaponType::BluntTwoWide)
            {
                // Quarterstaves are gripped near the center of the shaft, so each half extends
                // less past the hand than a pommel-gripped sword and the opening combo strikes
                // with the rear (-Y) butt end. Give both ends a proportional combat margin so
                // side swings match/exceed a one-handed longsword without breaking wall bounce.
                const float estLen = rawLen > 1.f ? rawLen : 100.f;
                adj.combatDepthScale = firstPersonViewmodel ? (1.44f + downwardBonus) : 1.f;
                adj.tipExtension = std::clamp(estLen * 0.24f, 16.f, 26.f);
                adj.baseExtension = std::clamp(estLen * 0.28f, 20.f, 30.f);
                adj.halfWidth = 5.5f;
                adj.forwardBias = firstPersonViewmodel ? 22.f : 8.f;
                adj.aimForward = aimForward;
            }
            else
            {
                const float estLen = rawLen > 1.f ? rawLen : 52.f;
                adj.combatDepthScale = firstPersonViewmodel ? (1.34f + downwardBonus) : 1.f;
                adj.tipExtension = std::clamp(estLen * 0.14f, 6.f, 12.f);
                adj.halfWidth = 4.2f;
                adj.forwardBias = firstPersonViewmodel ? 6.f : 0.f;
                adj.aimForward = aimForward;
            }
        }
        else
        {
            // Keep NPC collider proportional to real visual weapon length: small margin on short
            // daggers (no 44u invisible stick across empty air), scaling smoothly on longer weapons
            // to match Morrowind's AiCombat spacing while strictly blocked by walls, shields & parries.
            if (weaponType.empty())
            {
                adj.tipExtension = 8.f;
                adj.halfWidth = 5.5f;
                adj.forwardBias = 22.f;
                adj.aimForward = aimForward;
            }
            else
            {
                const float estLen = rawLen > 1.f ? rawLen : 45.f;
                adj.tipExtension = std::clamp(estLen * 0.36f, 8.f, 24.f);
                adj.halfWidth = 5.0f;
            }
        }
        return adj;
    }

    bool segmentIntersectsSolidCylinder(const osg::Vec3f& a, const osg::Vec3f& b, const osg::Vec3f& basePos,
        float radius, float height, const osg::Vec3f& sweepDir, float& outRatio, osg::Vec3f& outPos,
        osg::Vec3f& outNormal)
    {
        if (!std::isfinite(radius) || !std::isfinite(height) || radius <= 0.f || height <= 0.f
            || !isFiniteVec(a) || !isFiniteVec(b) || !isFiniteVec(basePos))
            return false;
        const osg::Vec3f d = b - a;
        const float zMin = basePos.z();
        const float zMax = basePos.z() + height;
        float tzMin = 0.f;
        float tzMax = 1.f;
        if (std::abs(d.z()) < 1e-6f)
        {
            if (a.z() < zMin || a.z() > zMax)
                return false;
        }
        else
        {
            float t0 = (zMin - a.z()) / d.z();
            float t1 = (zMax - a.z()) / d.z();
            if (t0 > t1)
                std::swap(t0, t1);
            tzMin = t0;
            tzMax = t1;
        }

        const float mx = a.x() - basePos.x();
        const float my = a.y() - basePos.y();
        const float coeffA = d.x() * d.x() + d.y() * d.y();
        const float coeffB = mx * d.x() + my * d.y();
        const float coeffC = mx * mx + my * my - radius * radius;
        float tcMin = 0.f;
        float tcMax = 1.f;
        if (coeffA < 1e-8f)
        {
            if (coeffC > 0.f)
                return false;
        }
        else
        {
            const float disc = coeffB * coeffB - coeffA * coeffC;
            if (disc < 0.f)
                return false;
            const float root = std::sqrt(disc);
            tcMin = (-coeffB - root) / coeffA;
            tcMax = (-coeffB + root) / coeffA;
        }

        const float tEnter = std::max({ 0.f, tzMin, tcMin });
        const float tExit = std::min({ 1.f, tzMax, tcMax });
        if (tEnter > tExit)
            return false;

        outRatio = tEnter;
        outPos = a + d * tEnter;
        if (tEnter <= 1e-4f)
        {
            outNormal = -sweepDir;
            if (outNormal.normalize() < 1e-4f)
                outNormal = osg::Vec3f(0.f, 0.f, 1.f);
        }
        else if (tzMin > tcMin)
        {
            outNormal = osg::Vec3f(0.f, 0.f, d.z() > 0.f ? -1.f : 1.f);
        }
        else
        {
            outNormal = osg::Vec3f(outPos.x() - basePos.x(), outPos.y() - basePos.y(), 0.f);
            if (outNormal.normalize() < 1e-4f)
                outNormal = -sweepDir;
        }
        return true;
    }

    void mergeActorContact(std::vector<SweepContact>& contacts, const SweepContact& candidate,
        bool allowFollowThrough, float& earliestStop, float guardTieWindow)
    {
        auto existing = std::find_if(
            contacts.begin(), contacts.end(), [&](const SweepContact& c) { return c.target == candidate.target; });
        if (existing != contacts.end())
        {
            if (isBetterActorContact(candidate.when, candidate.kind, candidate.zone, *existing, guardTieWindow))
                *existing = candidate;
        }
        else
        {
            contacts.push_back(candidate);
        }
        if (candidate.kind == SweepContactKind::Guard || !allowFollowThrough)
            earliestStop = std::min(earliestStop, candidate.when);
    }

    bool hasPropBeforeOrAtWall(const WeaponSweepResult& result)
    {
        if (!result.wallContact)
            return false;
        const float wallTime = result.wallContact->when;
        return std::any_of(result.propContacts.begin(), result.propContacts.end(),
            [wallTime](const SweepContact& prop) { return prop.when <= wallTime + 1e-4f; });
    }

    bool hasRagdollBeforeOrAtWall(const WeaponSweepResult& result)
    {
        if (!result.wallContact)
            return false;
        const float wallTime = result.wallContact->when;
        return std::any_of(result.ragdollContacts.begin(), result.ragdollContacts.end(),
            [wallTime](const SweepContact& rag) { return rag.when <= wallTime + 1e-4f; });
    }

    void pruneAndSortSweepContacts(WeaponSweepResult& result)
    {
        if (result.wallContact)
        {
            const float wallTime = result.wallContact->when;
            const auto afterWall = [wallTime](const SweepContact& c) { return c.when > wallTime + 1e-4f; };
            result.actorContacts.erase(
                std::remove_if(result.actorContacts.begin(), result.actorContacts.end(), afterWall),
                result.actorContacts.end());
            if (result.wallContact->normal.z() <= 0.65f)
                result.ragdollContacts.erase(
                    std::remove_if(result.ragdollContacts.begin(), result.ragdollContacts.end(), afterWall),
                    result.ragdollContacts.end());
            result.propContacts.erase(
                std::remove_if(result.propContacts.begin(), result.propContacts.end(), afterWall),
                result.propContacts.end());
        }

        // A single time bucket can include contacts from both sides of a
        // raised guard. Keep the impact list and the debug markers in sync.
        const auto byTime = [&result](const SweepContact& a, const SweepContact& b) {
            if (a.when != b.when)
                return a.when < b.when;
            if (a.kind != b.kind)
                return a.kind == SweepContactKind::Guard;
            // A thrust can start with two opponents already intersecting
            // different edges. Resolve from the base outwards in that pose.
            const auto base = result.previousBase + (result.currentBase - result.previousBase) * a.when;
            return (a.position - base).length2() < (b.position - base).length2();
        };
        std::stable_sort(result.actorContacts.begin(), result.actorContacts.end(), byTime);
        const auto guard = std::find_if(result.actorContacts.begin(), result.actorContacts.end(),
            [](const SweepContact& c) { return c.kind == SweepContactKind::Guard; });
        if (guard != result.actorContacts.end())
            result.actorContacts.erase(guard + 1, result.actorContacts.end());
        std::stable_sort(result.ragdollContacts.begin(), result.ragdollContacts.end(), byTime);
        std::stable_sort(result.propContacts.begin(), result.propContacts.end(), byTime);
    }

    osg::Matrixf interpolateWeaponPose(const WeaponPoseDecomposed& a, const WeaponPoseDecomposed& b, float t)
    {
        osg::Quat rotation, scaleRotation;
        rotation.slerp(t, a.rotation, b.rotation);
        scaleRotation.slerp(t, a.scaleRotation, b.scaleRotation);
        return osg::Matrixf::rotate(scaleRotation.inverse())
            * osg::Matrixf::scale(a.scale * (1.f - t) + b.scale * t)
            * osg::Matrixf::rotate(scaleRotation) * osg::Matrixf::rotate(rotation)
            * osg::Matrixf::translate(a.translation * (1.f - t) + b.translation * t);
    }

    osg::Matrixf projectFirstPersonMatrix(const osg::Matrixd& pose, const osg::Matrixd& cameraWorld,
        const osg::Matrixd& invCameraWorld, float fovRatio)
    {
        return osg::Matrixf(projectFirstPersonMatrixD(pose, cameraWorld, invCameraWorld, fovRatio));
    }

    osg::Matrixf projectFirstPersonMatrix(const osg::Matrixd& pose, const osg::Matrixd& cameraWorld, float fovRatio)
    {
        if (std::abs(fovRatio - 1.f) < 1e-5f)
            return osg::Matrixf(pose);
        // Perform view-space inversion and FOV rescaling in 64-bit double to prevent float cancellation
        // jitter/drift at large world coordinates (e.g. Tamriel Rebuilt / Narsis / Vos at ±350,000+ units).
        osg::Matrixd invCameraWorld;
        if (!invCameraWorld.invert(cameraWorld))
            return osg::Matrixf(pose);
        return osg::Matrixf(projectFirstPersonMatrixD(pose, cameraWorld, invCameraWorld, fovRatio));
    }

    osg::Matrixf depthScaleFirstPersonMatrix(const osg::Matrixd& projectedPose, const osg::Matrixd& cameraWorld,
        const osg::Matrixd& invCameraWorld, float depthScale)
    {
        return osg::Matrixf(depthScaleFirstPersonMatrixD(projectedPose, cameraWorld, invCameraWorld, depthScale));
    }

    osg::Matrixf depthScaleFirstPersonMatrix(
        const osg::Matrixd& projectedPose, const osg::Matrixd& cameraWorld, float depthScale)
    {
        if (depthScale <= 1.001f)
            return osg::Matrixf(projectedPose);
        osg::Matrixd invCameraWorld;
        if (!invCameraWorld.invert(cameraWorld))
            return osg::Matrixf(projectedPose);
        return osg::Matrixf(depthScaleFirstPersonMatrixD(projectedPose, cameraWorld, invCameraWorld, depthScale));
    }

    float angleBetweenQuats(const osg::Quat& a, const osg::Quat& b)
    {
        return static_cast<float>(2. * std::acos(std::clamp(std::abs(a.asVec4() * b.asVec4()), 0., 1.)));
    }

    bool sampleAndBuildWeaponSegments(WeaponPoseHistory& state, osg::Node* node, const osg::Node* actorRoot,
        const osg::Vec3f& actorPosition, const osg::Vec3f& rootScale, const osg::Vec3f& rootPosition,
        const osg::Quat& rootAttitude, const Camera* camera, bool firstPersonViewmodel, float firstPersonFov,
        bool buildRecoilHull, const ESM::RefId& weaponType, float duration, float clipTime,
        std::vector<WeaponSweepSegment>& outSegments, std::vector<std::pair<osg::Vec3f, osg::Vec3f>>& outRays,
        std::vector<unsigned>& outBuckets, std::vector<osg::Matrixf>* outStepMatrices,
        osg::Matrixf& outCurrentRaw, osg::Matrixf& outCurrentProjected, osg::Matrixf& outPreviousProjected,
        osg::Matrixf& outCameraWorld, float& outFovRatio, float& outNearClip, unsigned& outSubSteps,
        const WeaponColliderAdjust& colliderAdjust, bool emitSegments)
    {
        outSegments.clear();
        outRays.clear();
        outBuckets.clear();
        if (outStepMatrices)
            outStepMatrices->clear();
        outSubSteps = 0;
        outFovRatio = 1.f;
        outNearClip = 1.f;

        if (!node || !actorRoot)
        {
            state.history = false;
            return false;
        }

        if (!ensureWeaponSweepMesh(state, node, weaponType, buildRecoilHull))
            return false;

        const auto paths = node->getParentalNodePaths();
        if (paths.empty())
            return false;

        const osg::Matrixd rawD = osg::computeLocalToWorld(paths.front());
        const osg::Matrixf raw(rawD);

        osg::Matrixd cameraWorldD;
        osg::Matrixd invCameraWorldD;
        osg::Matrixf cameraWorld;
        float fovRatio = 1.f;
        double nearClip = 1.0;
        if (firstPersonViewmodel && camera)
        {
            const osg::Matrixd viewD(camera->getViewMatrix());
            if (cameraWorldD.invert(viewD))
            {
                const osg::Vec3d viewPos = camera->getViewPosition();
                if (std::isfinite(viewPos.length2()) && (cameraWorldD.getTrans() - viewPos).length2() < 1.0)
                    cameraWorldD.setTrans(viewPos);
                if (!invCameraWorldD.invert(cameraWorldD))
                {
                    cameraWorldD.makeIdentity();
                    invCameraWorldD.makeIdentity();
                }
            }
            else
            {
                cameraWorldD.makeIdentity();
                invCameraWorldD.makeIdentity();
            }
            cameraWorld = osg::Matrixf(cameraWorldD);
            double fov = firstPersonFov, aspect = 1.0, farClip = 8192.0;
            if (camera->getProjectionMatrix().getPerspective(fov, aspect, nearClip, farClip) && firstPersonFov > 1.f)
            {
                const double clampedFov = std::clamp(fov, 1.0, 179.0);
                const double clampedFirstPersonFov = std::clamp(static_cast<double>(firstPersonFov), 1.0, 179.0);
                const double ratio = std::tan(osg::DegreesToRadians(clampedFov) * 0.5)
                    / std::tan(osg::DegreesToRadians(clampedFirstPersonFov) * 0.5);
                if (std::isfinite(ratio) && ratio > 1e-4)
                    fovRatio = static_cast<float>(ratio);
            }
        }

        const osg::Matrixd matrixD = projectFirstPersonMatrixD(rawD, cameraWorldD, invCameraWorldD, fovRatio);
        const osg::Matrixf matrix(matrixD);
        if (!emitSegments)
        {
            // Idle history/wireframe fast-path: record current pose in 64-bit Matrixd with zero
            // actorRoot traversal, zero rootLocalD inversion, zero decomposition, and zero segment allocs.
            state.previousMatrix = rawD;
            state.previousCamera = cameraWorldD;
            state.previousRootScale = rootScale;
            state.previousRootPosition = rootPosition;
            state.previousRootAttitude = rootAttitude;
            state.previousFovRatio = fovRatio;
            state.previousActorPosition = actorPosition;
            state.previousClipTime = clipTime;
            state.history = true;
            outCurrentRaw = raw;
            outCurrentProjected = matrix;
            outPreviousProjected = matrix;
            outCameraWorld = cameraWorld;
            outFovRatio = fovRatio;
            outNearClip = static_cast<float>(nearClip);
            outSubSteps = 0;
            return false;
        }

        const auto rootPaths = actorRoot->getParentalNodePaths();
        if (rootPaths.empty())
            return false;
        const osg::Matrixd rootLocalD = osg::Matrixd::scale(osg::Vec3d(rootScale))
            * osg::Matrixd::rotate(rootAttitude) * osg::Matrixd::translate(osg::Vec3d(rootPosition));
        const osg::Matrixd rootWorldD = osg::computeLocalToWorld(rootPaths.front());
        osg::Matrixd invRootLocalD, invRootWorldD, invPrevCameraD, invPreviousRootD;
        if (!invRootLocalD.invert(rootLocalD) || !invRootWorldD.invert(rootWorldD))
            return false;
        const osg::Matrixd parentD = invRootLocalD * rootWorldD;
        const osg::Matrixd previousRootD = osg::Matrixd::scale(osg::Vec3d(state.previousRootScale))
            * osg::Matrixd::rotate(state.previousRootAttitude)
            * osg::Matrixd::translate(osg::Vec3d(state.previousRootPosition)) * parentD;

        const osg::Matrixd prevCameraD = state.previousCamera;
        const bool prevInvertible = invPrevCameraD.invert(prevCameraD) && invPreviousRootD.invert(previousRootD);
        if (!prevInvertible)
        {
            invPrevCameraD.makeIdentity();
            invPreviousRootD.makeIdentity();
        }
        const osg::Matrixd previousD
            = projectFirstPersonMatrixD(state.previousMatrix, prevCameraD, invPrevCameraD, state.previousFovRatio);
        const osg::Matrixf previous(previousD);
        const WeaponPoseDecomposed a(osg::Matrixf(state.previousMatrix * invPreviousRootD));
        const WeaponPoseDecomposed b(osg::Matrixf(rawD * invRootWorldD));
        osg::Vec3d camTransA, camScaleA, camTransB, camScaleB;
        osg::Quat camRotA, camScaleRotA, camRotB, camScaleRotB;
        prevCameraD.decompose(camTransA, camRotA, camScaleA, camScaleRotA);
        cameraWorldD.decompose(camTransB, camRotB, camScaleB, camScaleRotB);

        const float rootAngle = angleBetweenQuats(state.previousRootAttitude, rootAttitude);
        const float angle = angleBetweenQuats(a.rotation, b.rotation) + rootAngle
            + (std::abs(fovRatio - 1.f) > 1e-5f ? angleBetweenQuats(camRotA, camRotB) : 0.f);
        const auto uniformScale = [](const osg::Vec3f& s) {
            return std::abs(s.x() - s.y()) < 0.002f && std::abs(s.x() - s.z()) < 0.002f;
        };

        const osg::Vec3f prevTip = osg::Vec3f(0.f, state.mesh.tip, 0.f) * previous;
        const osg::Vec3f currTip = osg::Vec3f(0.f, state.mesh.tip, 0.f) * matrix;
        // Tolerate up to the engine's 200ms simulation dt clamp (plus headroom) and
        // large swing/turn deltas during a frame hitch so stutters never discard the
        // swept arc and teleport the blade through enemies. Still reject teleports,
        // clip restarts, non-finite transforms, and non-uniform scale glitches.
        const bool validHistory = state.history && prevInvertible && duration > 0.f && duration <= 0.25f
            && isFiniteVec(prevTip) && isFiniteVec(currTip) && uniformScale(a.scale)
            && uniformScale(b.scale) && (actorPosition - state.previousActorPosition).length2() < 320.f * 320.f
            && !(clipTime >= 0.f && state.previousClipTime >= 0.f && clipTime < state.previousClipTime - 0.001f)
            && angle <= osg::DegreesToRadians(175.f) && (currTip - prevTip).length2() <= 400.f * 400.f;

        const osg::Vec3f prevRootScale = state.previousRootScale;
        const osg::Vec3f prevRootPosition = state.previousRootPosition;
        const osg::Quat prevRootAttitude = state.previousRootAttitude;
        const float prevFovRatio = state.previousFovRatio;

        state.previousMatrix = rawD;
        state.previousCamera = cameraWorldD;
        state.previousRootScale = rootScale;
        state.previousRootPosition = rootPosition;
        state.previousRootAttitude = rootAttitude;
        state.previousFovRatio = fovRatio;
        state.previousActorPosition = actorPosition;
        state.previousClipTime = clipTime;
        state.history = true;

        outCurrentRaw = raw;
        outCurrentProjected = matrix;
        outPreviousProjected = validHistory ? previous : matrix;
        outCameraWorld = cameraWorld;
        outFovRatio = fovRatio;
        outNearClip = static_cast<float>(nearClip);

        enum class Source { Mesh, Reach, Margin };
        const auto add = [&](const osg::Vec3f& from, const osg::Vec3f& to, float t0, float t1, bool motion,
                             const osg::Vec3f& localFrom, const osg::Vec3f& localTo, unsigned bucket,
                             Source source) {
            if ((to - from).length2() < 1e-8f)
                return;
            const WeaponZone zone = source == Source::Margin
                ? WeaponZone::Blade
                : classifyWeaponZone((localFrom + localTo) * 0.5f, weaponType, state.mesh.base, state.mesh.tip);
            if (source == Source::Reach && zone == WeaponZone::Grip)
                return;
            outSegments.push_back({ from, to, localFrom, localTo, t0, t1, bucket, motion, zone, source != Source::Mesh });
            outRays.emplace_back(from, to);
            outBuckets.push_back(bucket);
        };

        // Optional gaming combat-only collider margin: extends the blade tip (and rear butt on
        // double-ended staves) / adds a narrow swept band ONLY for actor/guard/ragdoll/prop
        // collision while keeping wall bounce 1:1.
        std::vector<osg::Vec3f> combatVerts;
        std::vector<std::pair<std::size_t, std::size_t>> combatEdges;
        const bool hasCombatMargin = colliderAdjust.tipExtension > 0.1f || colliderAdjust.baseExtension > 0.1f
            || colliderAdjust.halfWidth > 0.1f;
        const bool hasForwardBias = colliderAdjust.forwardBias > 0.1f && colliderAdjust.aimForward.length2() > 0.01f;
        if (hasCombatMargin)
        {
            const float tip = state.mesh.tip;
            const float base = state.mesh.base;
            const float extTip = tip + std::max(colliderAdjust.tipExtension, 0.f);
            // Cover the full blade (from just above the grip to the extended tip) on single-ended
            // weapons so point-blank swings where the lower blade crosses the target never miss.
            const float midY = colliderAdjust.baseExtension > 0.1f
                ? base + (tip - base) * 0.55f
                : base + (tip - base) * 0.20f;
            const float w = std::max(colliderAdjust.halfWidth, 0.f);
            // 0: mesh tip, 1: extended tip
            combatVerts.push_back({ 0.f, tip, 0.f });
            combatVerts.push_back({ 0.f, extTip, 0.f });
            if (colliderAdjust.tipExtension > 0.1f)
                combatEdges.emplace_back(0, 1);
            if (w > 0.1f)
            {
                // Symmetric ±w band along blade (X and Z) + extended tip cross
                const std::size_t baseIdx = combatVerts.size();
                combatVerts.push_back({ w, midY, 0.f });
                combatVerts.push_back({ -w, midY, 0.f });
                combatVerts.push_back({ w, extTip, 0.f });
                combatVerts.push_back({ -w, extTip, 0.f });
                combatVerts.push_back({ 0.f, extTip, w });
                combatVerts.push_back({ 0.f, extTip, -w });
                combatVerts.push_back({ 0.f, midY, w });
                combatVerts.push_back({ 0.f, midY, -w });
                combatEdges.emplace_back(baseIdx + 0, baseIdx + 2);
                combatEdges.emplace_back(baseIdx + 1, baseIdx + 3);
                combatEdges.emplace_back(baseIdx + 2, baseIdx + 3);
                combatEdges.emplace_back(baseIdx + 4, baseIdx + 5);
                combatEdges.emplace_back(baseIdx + 6, baseIdx + 4);
                combatEdges.emplace_back(baseIdx + 7, baseIdx + 5);
            }
            if (colliderAdjust.baseExtension > 0.1f)
            {
                const float extBase = base - colliderAdjust.baseExtension;
                const float lowMidY = base + (tip - base) * 0.45f;
                const std::size_t bAnchor = combatVerts.size();
                combatVerts.push_back({ 0.f, base, 0.f });
                combatVerts.push_back({ 0.f, extBase, 0.f });
                combatEdges.emplace_back(bAnchor + 0, bAnchor + 1);
                if (w > 0.1f)
                {
                    const std::size_t bBand = combatVerts.size();
                    combatVerts.push_back({ w, lowMidY, 0.f });
                    combatVerts.push_back({ -w, lowMidY, 0.f });
                    combatVerts.push_back({ w, extBase, 0.f });
                    combatVerts.push_back({ -w, extBase, 0.f });
                    combatVerts.push_back({ 0.f, extBase, w });
                    combatVerts.push_back({ 0.f, extBase, -w });
                    combatEdges.emplace_back(bBand + 0, bBand + 2);
                    combatEdges.emplace_back(bBand + 1, bBand + 3);
                    combatEdges.emplace_back(bBand + 2, bBand + 3);
                    combatEdges.emplace_back(bBand + 4, bBand + 5);
                }
            }
        }
        osg::Vec3f biasVec;
        if (hasForwardBias)
        {
            biasVec = colliderAdjust.aimForward;
            biasVec.normalize();
            biasVec *= colliderAdjust.forwardBias;
        }
        const bool hasDepthScale = firstPersonViewmodel && camera && colliderAdjust.combatDepthScale > 1.001f;
        const auto depthScaled = [&](const osg::Matrixd& projectedMatD, const osg::Matrixd& camD,
                                     const osg::Matrixd& invCamD) -> osg::Matrixd {
            if (!hasDepthScale)
                return projectedMatD;
            // Uniform view-space scaling in 64-bit double keeps the exact same on-screen pixel silhouette
            // while restoring compressed 1st-person depth cleanly even at Narsis-scale coordinates!
            return depthScaleFirstPersonMatrixD(projectedMatD, camD, invCamD, colliderAdjust.combatDepthScale);
        };

        // A body hit can disarm wall recoil mid-stroke. Both the exact mesh
        // and the reach-adjusted shaft must survive for subsequent actors.
        const auto addStep = [&](const osg::Matrixd& mPrevD, const osg::Matrixd& mCurrD, const osg::Matrixd& camPrevD,
                                 const osg::Matrixd& invCamPrevD, const osg::Matrixd& camCurrD,
                                 const osg::Matrixd& invCamCurrD, float t0, float t1, unsigned bucket,
                                 bool withMotion) {
            const auto addMesh = [&](const osg::Matrixd& pD, const osg::Matrixd& qD, Source source) {
                if (withMotion)
                    for (const auto& v : state.mesh.vertices)
                        add(osg::Vec3f(osg::Vec3d(v) * pD), osg::Vec3f(osg::Vec3d(v) * qD), t0, t1, true, v, v, bucket,
                            source);
                for (const auto& [i, j] : state.mesh.edges)
                    add(osg::Vec3f(osg::Vec3d(state.mesh.vertices[i]) * qD),
                        osg::Vec3f(osg::Vec3d(state.mesh.vertices[j]) * qD), t1, t1, false, state.mesh.vertices[i],
                        state.mesh.vertices[j], bucket, source);
            };
            addMesh(mPrevD, mCurrD, Source::Mesh);
            const osg::Matrixd cPrevD = depthScaled(mPrevD, camPrevD, invCamPrevD);
            const osg::Matrixd cCurrD = depthScaled(mCurrD, camCurrD, invCamCurrD);
            if (hasDepthScale)
                addMesh(cPrevD, cCurrD, Source::Reach);
            if (hasCombatMargin)
            {
                if (withMotion)
                {
                    for (std::size_t vi = 1; vi < combatVerts.size(); ++vi)
                        add(osg::Vec3f(osg::Vec3d(combatVerts[vi]) * cPrevD),
                            osg::Vec3f(osg::Vec3d(combatVerts[vi]) * cCurrD), t0, t1, true, combatVerts[vi],
                            combatVerts[vi], bucket, Source::Margin);
                }
                for (const auto& [i, j] : combatEdges)
                    add(osg::Vec3f(osg::Vec3d(combatVerts[i]) * cCurrD),
                        osg::Vec3f(osg::Vec3d(combatVerts[j]) * cCurrD), t1, t1, false, combatVerts[i], combatVerts[j],
                        bucket, Source::Margin);
            }
            if (hasForwardBias)
            {
                const bool doubleEnded = colliderAdjust.baseExtension > 0.1f;
                const float tipAnchorY = doubleEnded
                    ? (state.mesh.tip + std::max(colliderAdjust.tipExtension, 0.f))
                    : state.mesh.tip;
                const osg::Vec3f handCurr = osg::Vec3f(osg::Vec3d(0.0, tipAnchorY, 0.0) * cCurrD);
                const osg::Vec3f reachCurr = handCurr + biasVec;
                add(handCurr, reachCurr, t1, t1, false, { 0.f, tipAnchorY, 0.f }, { 0.f, tipAnchorY, 0.f },
                    bucket, Source::Margin);
                if (withMotion)
                {
                    const osg::Vec3f handPrev = osg::Vec3f(osg::Vec3d(0.0, tipAnchorY, 0.0) * cPrevD);
                    add(handPrev + biasVec, reachCurr, t0, t1, true, { 0.f, tipAnchorY, 0.f },
                        { 0.f, tipAnchorY, 0.f }, bucket, Source::Margin);
                }
                if (doubleEnded)
                {
                    const float baseAnchorY = state.mesh.base - colliderAdjust.baseExtension;
                    const osg::Vec3f buttCurr = osg::Vec3f(osg::Vec3d(0.0, baseAnchorY, 0.0) * cCurrD);
                    const osg::Vec3f buttReach = buttCurr + biasVec;
                    add(buttCurr, buttReach, t1, t1, false, { 0.f, baseAnchorY, 0.f },
                        { 0.f, baseAnchorY, 0.f }, bucket, Source::Margin);
                    if (withMotion)
                    {
                        const osg::Vec3f buttPrev = osg::Vec3f(osg::Vec3d(0.0, baseAnchorY, 0.0) * cPrevD);
                        add(buttPrev + biasVec, buttReach, t0, t1, true, { 0.f, baseAnchorY, 0.f },
                            { 0.f, baseAnchorY, 0.f }, bucket, Source::Margin);
                    }
                }
            }
        };

        if (!validHistory)
        {
            outSubSteps = 1;
            if (outStepMatrices)
                outStepMatrices->push_back(matrix);
            addStep(matrixD, matrixD, cameraWorldD, invCameraWorldD, cameraWorldD, invCameraWorldD, 0.f, 0.f, 0, false);
            return false;
        }

        const int steps = std::clamp(static_cast<int>(std::ceil(angle / osg::DegreesToRadians(5.f))), 1, 24);
        outSubSteps = static_cast<unsigned>(steps);
        const std::size_t estPerStep
            = state.mesh.vertices.size() + state.mesh.edges.size()
            + (hasDepthScale ? (state.mesh.vertices.size() + state.mesh.edges.size()) : 0)
            + (hasCombatMargin ? (combatVerts.size() + combatEdges.size()) : 0)
            + (hasForwardBias ? (colliderAdjust.baseExtension > 0.1f ? 4 : 2) : 0);
        const std::size_t estTotal = static_cast<std::size_t>(steps + 1) * estPerStep;
        outSegments.reserve(estTotal);
        outRays.reserve(estTotal);
        outBuckets.reserve(estTotal);
        const auto camAt = [&](float t) -> osg::Matrixd {
            if (!firstPersonViewmodel)
                return cameraWorldD;
            const double td = static_cast<double>(t);
            osg::Quat rot, scaleRot;
            rot.slerp(td, camRotA, camRotB);
            scaleRot.slerp(td, camScaleRotA, camScaleRotB);
            return osg::Matrixd::rotate(scaleRot.inverse())
                * osg::Matrixd::scale(camScaleA * (1.0 - td) + camScaleB * td)
                * osg::Matrixd::rotate(scaleRot) * osg::Matrixd::rotate(rot)
                * osg::Matrixd::translate(camTransA * (1.0 - td) + camTransB * td);
        };
        const auto matrixAt = [&](float t, const osg::Matrixd& camD, const osg::Matrixd& invCamD) -> osg::Matrixd {
            osg::Quat attitude;
            attitude.slerp(t, prevRootAttitude, rootAttitude);
            const osg::Vec3d interpPos = osg::Vec3d(prevRootPosition) * (1.0 - t) + osg::Vec3d(rootPosition) * t;
            const osg::Vec3d interpScale = osg::Vec3d(prevRootScale) * (1.0 - t) + osg::Vec3d(rootScale) * t;
            const osg::Matrixd actorD
                = osg::Matrixd::scale(interpScale) * osg::Matrixd::rotate(attitude) * osg::Matrixd::translate(interpPos)
                * parentD;
            return projectFirstPersonMatrixD(
                osg::Matrixd(interpolateWeaponPose(a, b, t)) * actorD, camD, invCamD,
                prevFovRatio * (1.f - t) + fovRatio * t);
        };

        const osg::Matrixd prevCamD = firstPersonViewmodel ? prevCameraD : cameraWorldD;
        const osg::Matrixd prevInvCamD = firstPersonViewmodel ? invPrevCameraD : invCameraWorldD;
        addStep(previousD, previousD, prevCamD, prevInvCamD, prevCamD, prevInvCamD, 0.f, 0.f, 0, false);
        osg::Matrixd pD = previousD;
        osg::Matrixd pCamD = prevCamD;
        osg::Matrixd pInvCamD = prevInvCamD;
        if (outStepMatrices)
            outStepMatrices->push_back(previous);
        for (int step = 1; step <= steps; ++step)
        {
            const float t0 = static_cast<float>(step - 1) / static_cast<float>(steps);
            const float t1 = static_cast<float>(step) / static_cast<float>(steps);
            const osg::Matrixd qCamD = step == steps ? cameraWorldD : camAt(t1);
            osg::Matrixd qInvCamD = invCameraWorldD;
            if (step != steps && firstPersonViewmodel)
            {
                if (!qInvCamD.invert(qCamD))
                    qInvCamD = invCameraWorldD;
            }
            const osg::Matrixd qD = step == steps ? matrixD : matrixAt(t1, qCamD, qInvCamD);
            if (outStepMatrices)
                outStepMatrices->push_back(osg::Matrixf(qD));
            addStep(pD, qD, pCamD, pInvCamD, qCamD, qInvCamD, t0, t1, static_cast<unsigned>(step), true);
            pD = qD;
            pCamD = qCamD;
            pInvCamD = qInvCamD;
        }
        return true;
    }

    WeaponSweepResult evaluateWeaponSweep(const WeaponSweepConfig& config,
        std::span<const WeaponSweepSegment> segments, std::span<const std::pair<osg::Vec3f, osg::Vec3f>> rays,
        std::span<const unsigned> buckets, const WeaponMeshGeometry& mesh, const osg::Matrixf& currentMatrix,
        const osg::Matrixf& previousMatrix, const std::vector<osg::Matrixf>* stepMatrices)
    {
        WeaponSweepResult result;
        result.currentMatrix = currentMatrix;
        result.currentBase = osg::Vec3f(0.f, mesh.base, 0.f) * currentMatrix;
        result.currentTip = osg::Vec3f(0.f, mesh.tip, 0.f) * currentMatrix;
        result.previousBase = osg::Vec3f(0.f, mesh.base, 0.f) * previousMatrix;
        result.previousTip = osg::Vec3f(0.f, mesh.tip, 0.f) * previousMatrix;
        result.sweepSegments = static_cast<unsigned int>(segments.size());

        if (segments.empty())
            return result;

        auto world = MWBase::Environment::get().getWorld();
        if (!world)
            return result;

        const auto sweepStarted = std::chrono::steady_clock::now();

        osg::BoundingBoxf sweepBox;
        for (const auto& seg : segments)
        {
            sweepBox.expandBy(seg.from);
            sweepBox.expandBy(seg.to);
        }
        const osg::Vec3f sweepCenter = sweepBox.center();
        const float sweepRadius = sweepBox.radius();

        // Prepare attacker ignore list for unified OSG traversal.
        std::vector<MWWorld::Ptr> baseIgnore;
        if (!config.attacker.isEmpty())
            baseIgnore.push_back(config.attacker);

        // Apply bent hit-poses on nearby actors and gather tight AABBs for nearby dead ragdolls
        // (avoids firing Jolt DYNAMIC_WORLD rays on every motion segment when a corpse is merely in the room).
        std::vector<MWWorld::Ptr> nearbyActors;
        std::vector<osg::BoundingBoxf> nearbyRagdollBoxes;
        if (config.checkActors || config.checkRagdolls)
        {
            MWBase::Environment::get().getMechanicsManager()->getActorsInRange(
                sweepCenter, sweepRadius + 128.f, nearbyActors);
            for (const auto& other : nearbyActors)
            {
                if (other == config.attacker)
                    continue;
                if (other.getClass().getCreatureStats(other).isDead())
                {
                    if (config.checkRagdolls)
                    {
                        const osg::Vec3f rPos = other.getRefData().getPosition().asVec3();
                        const osg::Vec3f rExt = world->getHalfExtents(other, true);
                        const float spread = std::max({ rExt.x(), rExt.y(), rExt.z(), 42.f }) + 48.f;
                        osg::BoundingBoxf rBox;
                        rBox.expandBy(rPos - osg::Vec3f(spread, spread, 36.f));
                        rBox.expandBy(rPos + osg::Vec3f(spread, spread, std::max(rExt.z() * 2.f, 72.f)));
                        if (rBox.intersects(sweepBox))
                            nearbyRagdollBoxes.push_back(rBox);
                    }
                    continue;
                }
                if (config.checkActors)
                {
                    if (config.alreadyHitActors
                        && std::find(config.alreadyHitActors->begin(), config.alreadyHitActors->end(), other)
                            != config.alreadyHitActors->end())
                        continue;
                    if (config.allowedTargets
                        && std::find(config.allowedTargets->begin(), config.allowedTargets->end(), other)
                            == config.allowedTargets->end())
                        continue;
                    const osg::Vec3f aPos = other.getRefData().getPosition().asVec3();
                    const osg::Vec3f aExt = world->getHalfExtents(other, true);
                    const float padXY = std::max(aExt.x(), aExt.y()) + 56.f;
                    osg::BoundingBoxf aBox;
                    aBox.expandBy(aPos - osg::Vec3f(padXY, padXY, aExt.z() + 16.f));
                    aBox.expandBy(aPos + osg::Vec3f(padXY, padXY, aExt.z() * 2.f + 42.f));
                    if (aBox.intersects(sweepBox))
                        if (auto* anim = dynamic_cast<MWRender::ActorAnimation*>(world->getAnimation(other)))
                            anim->applyHitPose();
                }
            }
            if (config.checkRagdolls)
                world->appendSeveredHandBounds(sweepBox, nearbyRagdollBoxes);
        }
        const bool hasNearbyDeadRagdoll = !nearbyRagdollBoxes.empty();

        // Gather adaptive NPC guard meshes (pre-transformed once with tight world AABBs!)
        // and 1st-person player defender surfaces inside the sweep AABB.
        struct GuardTarget
        {
            MWWorld::Ptr actor;
            const WeaponActorAnimation* anim = nullptr;
            bool isParry = false;
            float guardMargin = 7.f;
            ESM::RefId weaponId;
            WeaponActorAnimation::PreparedNpcGuardMesh mesh;
        };
        std::vector<GuardTarget> npcGuards;
        const bool slowMoPrecision = world->getTimeManager()->getSimulationTimeScale() < 0.5f
            || (config.isPlayer && !config.attacker.isEmpty() && config.attacker.getClass().isActor()
                && config.attacker.getClass().getCreatureStats(config.attacker).mBrutalAdrenalineClashId != 0);
        const double sweepSimNow = world->getTimeManager()->getSimulationTime();
        const float guardTieWindow = slowMoPrecision ? 0.060f : 0.025f;
        MWWorld::Ptr playerPtr = MWMechanics::getPlayer();
        const auto isGuardParryStillRaising
            = [&](const MWWorld::Ptr& defender, const MWMechanics::CreatureStats& stats,
                  const WeaponActorAnimation* anim) {
                  // Only gate NPC adaptive guard parries; 3rd-person player parries should
                  // behave consistently with the 1st-person player defender path.
                  if (defender == playerPtr || !slowMoPrecision || !stats.mBrutalParry
                      || stats.mBrutalBlockAttackBracing)
                      return false;
                  const double age = sweepSimNow - stats.mBrutalBlockRaisedAt;
                  if (stats.mBrutalAdrenalineClashGuard)
                  {
                      if (age < 0.032)
                          return true;
                      if (anim && anim->getNpcGuardGeometryForAudit().sourceBlendActive)
                          return true;
                      return false;
                  }
                  return age < 0.085;
              };

        struct PlayerShieldTri
        {
            std::array<osg::Vec3f, 3> v;
            osg::BoundingBoxf box;
        };
        bool checkPlayerFirstPersonBody = false;
        std::vector<PlayerShieldTri> playerGuardTriangles;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> playerParrySegments;
        osg::BoundingBoxf playerGuardBox;
        osg::BoundingBoxf playerBodyBox;
        osg::Vec3f playerBodyPos;
        osg::Vec3f playerBodyHalfExtents;
        float playerBodyRadius = 0.f;
        ESM::RefId playerGuardWeaponId;

        if (config.checkActors)
        {
            for (const auto& actor : nearbyActors)
            {
                if (actor == config.attacker || actor.getClass().getCreatureStats(actor).isDead())
                    continue;
                if (config.alreadyHitActors
                    && std::find(config.alreadyHitActors->begin(), config.alreadyHitActors->end(), actor)
                        != config.alreadyHitActors->end())
                    continue;
                const auto& stats = actor.getClass().getCreatureStats(actor);
                if (actor == playerPtr && !config.isPlayer)
                {
                    if (config.allowedTargets
                        && std::find(config.allowedTargets->begin(), config.allowedTargets->end(), playerPtr)
                            == config.allowedTargets->end())
                        continue;
                    if (world->isFirstPerson())
                    {
                        const osg::Vec3f pPos = playerPtr.getRefData().getPosition().asVec3();
                        const osg::Vec3f physExt = world->getHalfExtents(playerPtr, false);
                        const osg::Vec3f rendExt = world->getHalfExtents(playerPtr, true);
                        const float physRadius = std::max(physExt.x(), physExt.y());
                        // Use live physics height (so sliding lowers the hull accurately) while
                        // letting horizontal width reflect real shoulder bounds (capped tightly).
                        const float hullRadius
                            = std::clamp(std::max(rendExt.x(), rendExt.y()), physRadius, physRadius + 6.f);
                        const osg::Vec3f ext(hullRadius, hullRadius, physExt.z());
                        playerBodyPos = pPos;
                        playerBodyHalfExtents = ext;
                        playerBodyRadius = hullRadius;
                        playerBodyBox.expandBy(pPos - osg::Vec3f(hullRadius, hullRadius, 2.f));
                        playerBodyBox.expandBy(pPos + osg::Vec3f(hullRadius, hullRadius, physExt.z() * 2.f + 4.f));

                        if (stats.mBrutalBlockRaised)
                        {
                            if (const auto* playerAnim
                                = dynamic_cast<const WeaponActorAnimation*>(world->getAnimation(playerPtr)))
                            {
                                const auto* cam = world->getRenderingManager()->getCamera();
                                const osg::Vec3f playerEye = cam ? osg::Vec3f(cam->getViewPosition())
                                                                 : (pPos + osg::Vec3f(0.f, 0.f, ext.z() * 1.75f));
                                const float minGuardDepth = hullRadius + 5.f;
                                const auto projectToHullFront = [&](const osg::Vec3f& p) {
                                    osg::Vec3f dir = p - playerEye;
                                    const float d = dir.length();
                                    if (d > 1e-3f && d < minGuardDepth)
                                        return playerEye + dir * (minGuardDepth / d);
                                    return p;
                                };
                                if (!stats.mBrutalParry)
                                {
                                    const auto rawTris = playerAnim->getProjectileShieldTriangles();
                                    playerGuardTriangles.reserve(rawTris.size());
                                    for (auto tri : rawTris)
                                    {
                                        PlayerShieldTri pt;
                                        for (unsigned k = 0; k < 3; ++k)
                                        {
                                            pt.v[k] = projectToHullFront(tri[k]);
                                            pt.box.expandBy(pt.v[k]);
                                        }
                                        playerGuardBox.expandBy(pt.box);
                                        playerGuardTriangles.push_back(pt);
                                    }
                                }
                                else if (playerPtr.getClass().hasInventoryStore(playerPtr))
                                {
                                    const auto& inv = playerPtr.getClass().getInventoryStore(playerPtr);
                                    const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                                    if (slot != inv.end() && slot->getType() == ESM::Weapon::sRecordId)
                                        playerGuardWeaponId = slot->getCellRef().getRefId();
                                    if (osg::Node* weapNode = playerAnim->getPartNode(ESM::PRT_Weapon))
                                    {
                                        const auto paths = weapNode->getParentalNodePaths();
                                        if (!paths.empty() && cam)
                                        {
                                            const WeaponMeshGeometry& parryMesh
                                                = playerAnim->getCachedParryWeaponMesh(weapNode);
                                            if (!parryMesh.empty())
                                            {
                                                const osg::Matrixd viewD(cam->getViewMatrix());
                                                osg::Matrixd camWorldD;
                                                osg::Matrixd invCamWorldD;
                                                if (camWorldD.invert(viewD))
                                                {
                                                    const osg::Vec3d viewPos = cam->getViewPosition();
                                                    if (std::isfinite(viewPos.length2())
                                                        && (camWorldD.getTrans() - viewPos).length2() < 1.0)
                                                        camWorldD.setTrans(viewPos);
                                                    if (invCamWorldD.invert(camWorldD))
                                                    {
                                                        double fov = 75.0, aspect = 1.0, znear = 1.0, zfar = 1000.0;
                                                        float ratio = 1.f;
                                                        const float vmFov = playerAnim->shieldViewmodelFov();
                                                        if (cam->getProjectionMatrix().getPerspective(
                                                                fov, aspect, znear, zfar)
                                                            && vmFov > 1.f)
                                                        {
                                                            const double clampedFov = std::clamp(fov, 1.0, 179.0);
                                                            const double clampedVmFov
                                                                = std::clamp(static_cast<double>(vmFov), 1.0, 179.0);
                                                            const double ratioD
                                                                = std::tan(osg::DegreesToRadians(clampedFov) * 0.5)
                                                                / std::tan(osg::DegreesToRadians(clampedVmFov) * 0.5);
                                                            if (std::isfinite(ratioD) && ratioD > 1e-4)
                                                                ratio = static_cast<float>(ratioD);
                                                        }
                                                        const osg::Matrixf mat = projectFirstPersonMatrix(
                                                            osg::computeLocalToWorld(paths.front()), camWorldD,
                                                            invCamWorldD, ratio);
                                                        for (const auto& [i, j] : parryMesh.edges)
                                                        {
                                                            if (i >= parryMesh.vertices.size()
                                                                || j >= parryMesh.vertices.size())
                                                                continue;
                                                            const osg::Vec3f a
                                                                = projectToHullFront(parryMesh.vertices[i] * mat);
                                                            const osg::Vec3f b
                                                                = projectToHullFront(parryMesh.vertices[j] * mat);
                                                            playerParrySegments.emplace_back(a, b);
                                                            playerGuardBox.expandBy(a);
                                                            playerGuardBox.expandBy(b);
                                                        }
                                                        if (playerGuardBox.valid())
                                                        {
                                                            playerGuardBox._min -= osg::Vec3f(14.f, 14.f, 14.f);
                                                            playerGuardBox._max += osg::Vec3f(14.f, 14.f, 14.f);
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        // Only run Step 2 1st-person defender checks if this swing actually overlaps the player!
                        checkPlayerFirstPersonBody = playerBodyBox.intersects(sweepBox)
                            || (playerGuardBox.valid() && playerGuardBox.intersects(sweepBox));
                    }
                    continue;
                }

                if (Settings::game().mDarkMessiahNpcCombat
                    && ((stats.mBrutalNpcGuardRequested && stats.mBrutalBlockRaised)
                        || stats.mBrutalBlockAttackBracing))
                {
                    const auto* anim = dynamic_cast<const WeaponActorAnimation*>(world->getAnimation(actor));
                    if (anim && anim->hasNpcGuardMeshForCombat()
                        && (!config.allowedTargets
                            || std::find(config.allowedTargets->begin(), config.allowedTargets->end(), actor)
                                != config.allowedTargets->end()))
                    {
                        const osg::Vec3f pos = actor.getRefData().getPosition().asVec3();
                        const osg::Vec3f ext = world->getHalfExtents(actor, true);
                        osg::BoundingBoxf coarseBox;
                        coarseBox.expandBy(pos - osg::Vec3f(ext.x() + 56.f, ext.y() + 56.f, 16.f));
                        coarseBox.expandBy(pos + osg::Vec3f(ext.x() + 56.f, ext.y() + 56.f, ext.z() * 2.f + 42.f));
                        if (coarseBox.intersects(sweepBox) && !isGuardParryStillRaising(actor, stats, anim))
                        {
                            GuardTarget gt;
                            gt.actor = actor;
                            gt.anim = anim;
                            gt.isParry = stats.mBrutalParry;
                            gt.guardMargin = slowMoPrecision
                                ? (gt.isParry ? 6.5f : 1.5f)
                                : std::max(MWMechanics::sNpcGuardContactMargin, npcGuardSweepMargin(gt.isParry));
                            if (anim->prepareNpcGuardMeshForCombat(gt.mesh, gt.guardMargin)
                                && gt.mesh.bounds.intersects(sweepBox))
                            {
                                if (gt.isParry && actor.getClass().hasInventoryStore(actor))
                                {
                                    const auto& inv = actor.getClass().getInventoryStore(actor);
                                    const auto rightSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                                    if (rightSlot != inv.end() && rightSlot->getType() == ESM::Weapon::sRecordId)
                                        gt.weaponId = rightSlot->getCellRef().getRefId();
                                }
                                npcGuards.push_back(std::move(gt));
                            }
                        }
                    }
                }
            }
        }

        // Single unified batched OSG candidate pass covering BOTH scenery and actors!
        static const bool legacy = std::getenv("BRUTAL_SWORD_WALL_LEGACY") != nullptr;
        const bool ignoreActorsInPass = !config.checkActors;
        // Skip OSG Mask_Player when Step 2 owns the 1st-person player defender so NPC swings never
        // intersect unprojected Mask_FirstPerson viewmodel arms/hands/shields at wrong FOV/depth (H2)!
        const bool ignorePlayerInPass = config.isPlayer || !config.checkActors || world->isFirstPerson();
        // Ragdolls are already tested via tight AABB-culled Jolt DYNAMIC_WORLD rays in step 2b,
        // so skip redundant per-ray castRagdollRay() inside castRenderingRay()!
        const bool skipRagdollsInPass = true;
        const auto appendDeadRagdolls = [](std::vector<MWWorld::Ptr>& dst, const std::vector<MWWorld::Ptr>* src) {
            if (!src)
                return;
            // Severed-hand contacts on living wrist-wounded NPCs share the living owner's Ptr.
            // Keep living actors hittable in the OSG actor pass even if their detached hand was
            // clipped earlier in the same swing (ragIgnore still prevents duplicate hand hits).
            for (const auto& p : *src)
                if (!p.isEmpty() && (!p.getClass().isActor() || p.getClass().getCreatureStats(p).isDead()))
                    dst.push_back(p);
        };
        std::vector<MWWorld::Ptr> candidateIgnore = baseIgnore;
        if (config.alreadyHitActors)
            candidateIgnore.insert(
                candidateIgnore.end(), config.alreadyHitActors->begin(), config.alreadyHitActors->end());
        if (config.alreadyHitProps)
            candidateIgnore.insert(
                candidateIgnore.end(), config.alreadyHitProps->begin(), config.alreadyHitProps->end());
        appendDeadRagdolls(candidateIgnore, config.alreadyHitRagdolls);
        const bool actorsOnly = !config.checkWallBounce && !config.checkProps && !config.checkRagdolls;
        // When an NPC swings strictly at targets that are already handled outside OSG
        // (e.g. 1st-person player defender handled in Step 2), skip the OSG scene pass completely.
        bool skipOsgPass = false;
        if (!legacy && actorsOnly && config.allowedTargets)
        {
            skipOsgPass = true;
            for (const auto& t : *config.allowedTargets)
            {
                if (t.isEmpty() || t == config.attacker)
                    continue;
                if (ignorePlayerInPass && t == playerPtr)
                    continue;
                if (std::find(candidateIgnore.begin(), candidateIgnore.end(), t) != candidateIgnore.end())
                    continue;
                if (!t.getClass().isActor() || t.getClass().getCreatureStats(t).isDead())
                    continue;
                skipOsgPass = false;
                break;
            }
        }
        std::vector<std::uint8_t> segmentCombatOnly;
        if (!legacy && !skipOsgPass && !actorsOnly)
        {
            segmentCombatOnly.resize(segments.size());
            for (std::size_t i = 0; i < segments.size(); ++i)
                segmentCombatOnly[i] = segments[i].combatOnly ? 1u : 0u;
        }
        auto* rendering = world->getRenderingManager();
        const std::vector<SwordSegmentHit> osgHits = (legacy || skipOsgPass || !rendering)
            ? std::vector<SwordSegmentHit>()
            : rendering->findSegmentHits(rays, buckets, ignorePlayerInPass, ignoreActorsInPass, candidateIgnore,
                skipRagdollsInPass, actorsOnly, segmentCombatOnly, actorsOnly ? config.allowedTargets : nullptr);
        std::unordered_map<const MWWorld::LiveCellRefBase*, int> collisionGroupCache;
        const auto getCachedCollisionGroup = [&](const MWWorld::Ptr& ptr) {
            if (ptr.isEmpty())
                return 0;
            auto [it, inserted] = collisionGroupCache.emplace(ptr.mRef, 0);
            if (inserted)
                it->second = world->getObjectCollisionGroup(ptr);
            return it->second;
        };

        // Wall-bounce directional & corridor filtering (preserves swordwallcontact.cpp behavior cleanly).
        const float minContactDepth = std::max(config.nearClip + 4.f, 10.f);
        const float maxHorizTan = std::tan(osg::DegreesToRadians(40.f));
        const float maxUpTan = std::tan(osg::DegreesToRadians(35.f));
        const float maxDownTan = std::tan(osg::DegreesToRadians(38.f));
        constexpr float minSurfaceFacing = 0.65f;

        std::vector<MWWorld::Ptr> decorations = baseIgnore;
        const auto castSolidScenery = [&](MWPhysics::RayCastingResult& hit, const osg::Vec3f& from, const osg::Vec3f& to) {
            while (world->castRenderingRay(hit, from, to, true, true, false, decorations))
            {
                if (isSolidSceneryHit(hit))
                    return true;
                if (std::find(decorations.begin(), decorations.end(), hit.mHitObject) != decorations.end())
                    break;
                decorations.push_back(hit.mHitObject);
            }
            return false;
        };

        bool aimRaySampled = false;
        bool aimRayHit = false;
        float aimRayDistance = std::numeric_limits<float>::infinity();
        const auto isAimBlockedWithin = [&](float maxDistance) {
            if (!aimRaySampled)
            {
                aimRaySampled = true;
                MWPhysics::RayCastingResult aim{};
                constexpr float probeLength = 160.f;
                if (castSolidScenery(aim, config.eye, config.eye + config.camForward * probeLength))
                {
                    aimRayHit = true;
                    aimRayDistance = (aim.mHitPos - config.eye) * config.camForward;
                }
            }
            return aimRayHit && aimRayDistance <= maxDistance;
        };

        const auto isAllowedActor = [&](const MWWorld::Ptr& target) {
            if (target.isEmpty() || target == config.attacker || !target.getClass().isActor())
                return false;
            if (target.getClass().getCreatureStats(target).isDead())
                return false;
            if (config.alreadyHitActors
                && std::find(config.alreadyHitActors->begin(), config.alreadyHitActors->end(), target)
                    != config.alreadyHitActors->end())
                return false;
            if (config.allowedTargets
                && std::find(config.allowedTargets->begin(), config.allowedTargets->end(), target)
                    == config.allowedTargets->end())
                return false;
            return true;
        };

        const std::span<const MWWorld::Ptr> sweepTargets = config.allowFollowThrough && config.allowedTargets
            ? std::span<const MWWorld::Ptr>(*config.allowedTargets) : std::span<const MWWorld::Ptr>();
        float earliestWall = std::numeric_limits<float>::infinity();
        float earliestStop = std::numeric_limits<float>::infinity();
        float earliestRagdoll = std::numeric_limits<float>::infinity();

        const auto recordAuxContact = [](std::vector<SweepContact>& list, const SweepContact& candidate,
                                          const std::vector<MWWorld::Ptr>* alreadyHit) {
            if (alreadyHit && std::find(alreadyHit->begin(), alreadyHit->end(), candidate.target) != alreadyHit->end())
                return;
            auto existing = std::find_if(
                list.begin(), list.end(), [&](const SweepContact& c) { return c.target == candidate.target; });
            if (existing != list.end())
            {
                if (candidate.when + 0.001f < existing->when)
                    *existing = candidate;
            }
            else
                list.push_back(candidate);
        };

        const auto recordActorContact = [&](const SweepContact& candidate) {
            mergeActorContact(result.actorContacts, candidate, config.allowFollowThrough, earliestStop, guardTieWindow);
        };

        const auto canImproveActorContact
            = [&](const MWWorld::Ptr& target, float when, bool isGuard, WeaponZone zone) {
                  auto existing = std::find_if(result.actorContacts.begin(), result.actorContacts.end(),
                      [&](const SweepContact& c) { return c.target == target; });
                  if (existing == result.actorContacts.end())
                      return true;
                  return isBetterActorContact(
                      when, isGuard ? SweepContactKind::Guard : SweepContactKind::Actor, zone, *existing, guardTieWindow);
              };

        const auto canImproveAuxContact = [](const std::vector<SweepContact>& list, const MWWorld::Ptr& target,
                                              float when, const std::vector<MWWorld::Ptr>* alreadyHit) {
            if (alreadyHit && std::find(alreadyHit->begin(), alreadyHit->end(), target) != alreadyHit->end())
                return false;
            auto existing = std::find_if(
                list.begin(), list.end(), [&](const SweepContact& c) { return c.target == target; });
            return existing == list.end() || when + 0.001f < existing->when;
        };

        const auto aimRayError = [&](const osg::Vec3f& pt) -> float {
            const osg::Vec3f d = pt - config.eye;
            const float along = std::max(0.f, d * config.camForward);
            return (config.eye + config.camForward * along - pt).length();
        };
        const auto isHeadHitPart = [](int hitPart) -> bool {
            return hitPart == ESM::PRT_Head || hitPart == ESM::PRT_Hair || hitPart == ESM::PRT_Neck;
        };
        const auto isBetterRagdollContact = [&](const SweepContact& candidate, const SweepContact& existing) -> bool {
            if (!config.isPlayer)
                return candidate.when + 0.001f < existing.when;
            const float candErr = aimRayError(candidate.position);
            const float existErr = aimRayError(existing.position);
            const bool candHead = isHeadHitPart(candidate.hitPart) && candErr <= 22.f;
            const bool existHead = isHeadHitPart(existing.hitPart) && existErr <= 22.f;
            if (candHead != existHead)
                return candHead;
            if (candErr + 4.f < existErr)
                return true;
            if (existErr + 4.f < candErr)
                return false;
            return candidate.when + 0.001f < existing.when;
        };
        const auto canImproveRagdollContact = [&](const MWWorld::Ptr& target, float when, const osg::Vec3f& pos,
                                                  int hitPart) -> bool {
            if (config.alreadyHitRagdolls
                && std::find(config.alreadyHitRagdolls->begin(), config.alreadyHitRagdolls->end(), target)
                    != config.alreadyHitRagdolls->end())
                return false;
            auto existing = std::find_if(result.ragdollContacts.begin(), result.ragdollContacts.end(),
                [&](const SweepContact& c) { return c.target == target; });
            if (existing == result.ragdollContacts.end())
                return true;
            SweepContact probe;
            probe.when = when;
            probe.position = pos;
            probe.hitPart = hitPart;
            return isBetterRagdollContact(probe, *existing);
        };
        const auto recordRagdollContact = [&](const SweepContact& candidate) {
            if (config.alreadyHitRagdolls
                && std::find(config.alreadyHitRagdolls->begin(), config.alreadyHitRagdolls->end(), candidate.target)
                    != config.alreadyHitRagdolls->end())
                return;
            auto existing = std::find_if(result.ragdollContacts.begin(), result.ragdollContacts.end(),
                [&](const SweepContact& c) { return c.target == candidate.target; });
            if (existing != result.ragdollContacts.end())
            {
                if (isBetterRagdollContact(candidate, *existing))
                    *existing = candidate;
            }
            else
                result.ragdollContacts.push_back(candidate);
        };
        const auto allowsRagdollAgainstWall = [&](float when) -> bool {
            return when <= earliestWall + 1e-3f
                || (result.wallContact && result.wallContact->normal.z() > 0.65f);
        };

        const bool denseRagdollPile = nearbyRagdollBoxes.size() > 4;
        const auto acceptWallBounce = [&](const MWPhysics::RayCastingResult& hit, const WeaponSweepSegment& seg,
                                          float ratio, float when, const osg::Vec3f& materialPt) -> bool {
            if (config.isHalberd && !seg.motion && materialPt.y() < 0.f)
                return false;
            if (when >= earliestWall)
                return false;
            osg::Vec3f normal = hit.mHitNormal;
            if (normal.normalize() < 1e-4f)
                return false;
            if (normal * (config.eye - hit.mHitPos) < 0.f)
                normal = -normal;
            if (seg.motion)
            {
                const osg::Vec3f delta = seg.to - seg.from;
                const float deltaLen = delta.length();
                if (deltaLen > 1e-4f && (delta * normal) >= -0.10f * deltaLen)
                    return false;
            }
            const float normalFacing = -(normal * config.camForward);
            if (normalFacing < minSurfaceFacing)
                return false;
            const osg::Vec3f delta = hit.mHitPos - config.eye;
            const float vz = delta * config.camForward;
            const float horizontal = std::abs(delta * config.aimRight);
            const float vertical = delta * config.aimUp;
            if (vz < minContactDepth)
                return false;
            const bool outside = horizontal > vz * maxHorizTan || vertical > vz * maxUpTan
                || vertical < -vz * maxDownTan;
            if (outside && (!config.isHalberd || normalFacing < 0.80f))
                return false;
            const float denom = config.camForward * normal;
            const float planeAimDist = std::abs(denom) > 1e-4f ? ((hit.mHitPos - config.eye) * normal) / denom : -1.f;
            const bool aimObstructed = planeAimDist > 0.f && isAimBlockedWithin(std::min(planeAimDist, 130.f) + 24.f);
            if (outside && (!aimObstructed || std::abs(aimRayDistance - planeAimDist) > 12.f))
                return false;
            const bool closeCentralObstacle
                = vz <= 60.f && horizontal <= 18.f && std::abs(vertical) <= 22.f && normalFacing >= 0.80f;
            if (!aimObstructed && !closeCentralObstacle)
                return false;

            earliestWall = when;
            // When swinging down at a nearby lying ragdoll on a horizontal floor, do not abort
            // remaining sweep buckets via earliestStop; let Step 2b still find the corpse on this
            // frame (bounded by first hit bucket and dense-pile ray budget) and clear the floor bounce if it connects.
            const bool allowFloorRagdollContinue
                = config.isPlayer && config.checkRagdolls && hasNearbyDeadRagdoll && normal.z() > 0.65f;
            if (config.checkWallBounce && !allowFloorRagdollContinue)
                earliestStop = std::min(earliestStop, when);
            SweepContact wall;
            wall.kind = SweepContactKind::Wall;
            wall.target = hit.mHitObject;
            wall.position = hit.mHitPos;
            wall.normal = normal;
            wall.sweepFrom = seg.from;
            wall.sweepTo = seg.to;
            wall.sweepDir = seg.to - seg.from;
            if (wall.sweepDir.normalize() < 1e-4f)
                wall.sweepDir = config.camForward;
            wall.materialPoint = materialPt;
            wall.when = when;
            wall.fraction = ratio;
            wall.hitPart = -1;
            wall.zone = seg.zone;
            wall.motion = seg.motion;
            result.wallContact = wall;
            return true;
        };

        const bool anyMotionSegments
            = std::any_of(segments.begin(), segments.end(), [](const WeaponSweepSegment& s) { return s.motion; });
        // Hoist ignore vectors out of the per-segment hot loop (zero per-segment heap allocations!).
        int denseRagdollRays = 0;
        unsigned lastDenseRagdollBucket = ~0u;
        int denseBucketRays = 0;
        constexpr int kMaxDenseRagdollRays = 32;
        constexpr int kMaxDenseBucketRays = 4;
        std::vector<MWWorld::ConstPtr> ragIgnore;
        if (config.checkRagdolls && hasNearbyDeadRagdoll)
        {
            if (!config.attacker.isEmpty())
                ragIgnore.push_back(config.attacker);
            if (config.alreadyHitRagdolls)
                ragIgnore.insert(ragIgnore.end(), config.alreadyHitRagdolls->begin(), config.alreadyHitRagdolls->end());
        }
        std::vector<MWWorld::Ptr> baseSegIgnore = baseIgnore;
        if (config.alreadyHitActors)
            baseSegIgnore.insert(
                baseSegIgnore.end(), config.alreadyHitActors->begin(), config.alreadyHitActors->end());
        if (config.alreadyHitProps)
            baseSegIgnore.insert(baseSegIgnore.end(), config.alreadyHitProps->begin(), config.alreadyHitProps->end());
        appendDeadRagdolls(baseSegIgnore, config.alreadyHitRagdolls);
        std::vector<MWWorld::Ptr> segIgnore;
        segIgnore.reserve(baseSegIgnore.size() + 8);
        std::vector<MWWorld::ConstPtr> sceneryIgnoreScratch;
        sceneryIgnoreScratch.reserve(1);
        std::vector<MWWorld::ConstPtr> occlusionIgnoreScratch;
        occlusionIgnoreScratch.reserve(4);
        const auto populateGuardMetadata = [&](SweepContact& contact, const MWWorld::Ptr& target,
                                               const WeaponSweepSegment& seg) {
            if (contact.kind != SweepContactKind::Guard || target.isEmpty())
                return;
            if (contact.hitPart == ESM::PRT_Weapon && target.getClass().hasInventoryStore(target))
            {
                const auto& inv = target.getClass().getInventoryStore(target);
                const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (slot != inv.end() && slot->getType() == ESM::Weapon::sRecordId)
                    contact.guardWeapon = slot->getCellRef().getRefId();
            }
            if (contact.guardTexture.empty())
            {
                if (const auto* anim = dynamic_cast<const WeaponActorAnimation*>(world->getAnimation(target));
                    anim && anim->hasNpcGuardMeshForCombat())
                {
                    if (const auto trace = anim->traceNpcGuardMeshForCombat(seg.from, seg.to))
                        contact.guardTexture = trace->texture;
                }
            }
        };
        std::vector<MWWorld::ConstPtr> playerIgnoreOne;
        if (!config.attacker.isEmpty())
            playerIgnoreOne.push_back(config.attacker);
        std::vector<MWWorld::Ptr> playerTargetOne;
        if (!playerPtr.isEmpty())
            playerTargetOne.push_back(playerPtr);

        osg::BoundingBoxf npcGuardsUnionBox;
        for (const auto& guard : npcGuards)
            npcGuardsUnionBox.expandBy(guard.mesh.bounds);
        osg::BoundingBoxf ragdollsUnionBox;
        for (const auto& rBox : nearbyRagdollBoxes)
            ragdollsUnionBox.expandBy(rBox);
        osg::BoundingBoxf specialUnionBox;
        if (npcGuardsUnionBox.valid())
            specialUnionBox.expandBy(npcGuardsUnionBox);
        if (checkPlayerFirstPersonBody)
        {
            if (playerBodyBox.valid())
                specialUnionBox.expandBy(playerBodyBox);
            if (playerGuardBox.valid())
                specialUnionBox.expandBy(playerGuardBox);
        }
        if (config.checkRagdolls && ragdollsUnionBox.valid())
            specialUnionBox.expandBy(ragdollsUnionBox);

        const auto testSegment = [&](const WeaponSweepSegment& seg, bool osgCandidate, const SwordSegmentHit* directHit) {
            if (seg.t0 > earliestStop + 1e-3f)
                return;
            const osg::Vec3f segVec = seg.to - seg.from;
            const float segLen2 = segVec.length2();
            if (segLen2 < 1e-8f)
                return;
            osg::Vec3f sweepDir = segVec / std::sqrt(segLen2);
            osg::BoundingBoxf segBox;
            segBox.expandBy(seg.from);
            segBox.expandBy(seg.to);

            // 1. Test pre-transformed adaptive NPC guard meshes with tight mesh & per-triangle AABB culling!
            if (!npcGuards.empty() && segBox.intersects(npcGuardsUnionBox))
            for (const auto& guard : npcGuards)
            {
                if (!segBox.intersects(guard.mesh.bounds))
                    continue;
                const double margin2 = static_cast<double>(guard.guardMargin) * static_cast<double>(guard.guardMargin);
                float firstHit = std::numeric_limits<float>::infinity();
                double bestGap2 = margin2 + 1.0;
                osg::Vec3f bestPt;
                osg::Vec3f bestBladePt;
                std::size_t bestFace = 0;
                for (const auto& tri : guard.mesh.triangles)
                {
                    if (!segBox.intersects(tri.box))
                        continue;
                    if (const auto hit = NpcGuardIk::segmentTriangleHit(seg.from, seg.to, tri.v);
                        hit && *hit < firstHit)
                    {
                        firstHit = *hit;
                        bestFace = tri.face;
                    }
                    if (std::isfinite(firstHit))
                        continue;
                    for (const auto& endpoint : { seg.from, seg.to })
                    {
                        const auto meshPoint = NpcGuardIk::closestPoint(endpoint, tri.v);
                        const double sq = (osg::Vec3d(endpoint) - osg::Vec3d(meshPoint)).length2();
                        if (sq < bestGap2)
                        {
                            bestGap2 = sq;
                            bestPt = meshPoint;
                            bestBladePt = endpoint;
                            bestFace = tri.face;
                        }
                    }
                    for (unsigned edge = 0; edge < 3; ++edge)
                    {
                        const auto gap = NpcGuardIk::segmentEdgeGap(
                            seg.from, seg.to, tri.v[edge], tri.v[(edge + 1) % 3]);
                        if (gap.squared < bestGap2)
                        {
                            bestGap2 = gap.squared;
                            bestPt = gap.point;
                            const float tBlade = std::clamp(((gap.point - seg.from) * segVec) / segLen2, 0.f, 1.f);
                            bestBladePt = seg.from + segVec * tBlade;
                            bestFace = tri.face;
                        }
                    }
                }
                if (!std::isfinite(firstHit) && bestGap2 > margin2)
                    continue;
                osg::Vec3f hitPt = std::isfinite(firstHit)
                    ? (seg.from + segVec * firstHit)
                    : (guard.isParry ? (bestPt + bestBladePt) * 0.5f : bestPt);
                if (!std::isfinite(firstHit) && !guard.isParry && guard.mesh.bounds.valid())
                {
                    // Pull extreme outer-rim shield grazes slightly onto the visible shield face
                    // so impact sparks burst cleanly off the metal rim/face instead of hanging in midair.
                    osg::Vec3f inward = guard.mesh.bounds.center() - hitPt;
                    const float distToCenter = inward.normalize();
                    if (distToCenter > 2.f)
                        hitPt += inward * std::min(distToCenter * 0.28f, 4.5f);
                }
                const float ratio = std::isfinite(firstHit)
                    ? firstHit
                    : std::clamp(((hitPt - seg.from) * segVec) / segLen2, 0.f, 1.f);
                const float when = seg.motion ? seg.t0 + ratio * (seg.t1 - seg.t0) : seg.t1;
                if (when > earliestWall + 1e-3f)
                    continue;
                if (config.checkWallOcclusion
                    && !isClearSceneryLine(*world, config.eye, hitPt, guard.actor, sceneryIgnoreScratch))
                    continue;
                if (!config.isPlayer
                    && MWMechanics::isNpcMeleeOccluded(
                        config.attacker, guard.actor, hitPt, sweepTargets, occlusionIgnoreScratch))
                    continue;
                SweepContact contact;
                contact.kind = SweepContactKind::Guard;
                contact.target = guard.actor;
                contact.position = hitPt;
                contact.normal = -sweepDir;
                contact.sweepFrom = seg.from;
                contact.sweepTo = seg.to;
                contact.sweepDir = sweepDir;
                contact.materialPoint = seg.localFrom * (1.f - ratio) + seg.localTo * ratio;
                contact.when = when;
                contact.fraction = ratio;
                contact.hitPart = guard.isParry ? ESM::PRT_Weapon : ESM::PRT_Shield;
                contact.zone = seg.zone;
                contact.motion = seg.motion;
                contact.guardTexture = guard.anim->getNpcGuardSurfaceTexture(bestFace, guard.mesh.twoHand);
                contact.guardWeapon = guard.weaponId;
                recordActorContact(contact);
            }

            // 2. Test 1st-person player defender (visible raised shield + Jolt body capsule) when attacker is NPC.
            if (checkPlayerFirstPersonBody && isAllowedActor(playerPtr))
            {
                bool hitPlayerShield = false;
                if (!playerGuardTriangles.empty() && segBox.intersects(playerGuardBox))
                {
                    float bestShieldRatio = 2.f;
                    osg::Vec3f shieldPt;
                    osg::Vec3f shieldNormal = -sweepDir;
                    for (const auto& tri : playerGuardTriangles)
                    {
                        if (!segBox.intersects(tri.box))
                            continue;
                        if (const auto tHit = NpcGuardIk::segmentTriangleHit(seg.from, seg.to, tri.v);
                            tHit && *tHit < bestShieldRatio)
                        {
                            bestShieldRatio = *tHit;
                            shieldPt = seg.from + segVec * (*tHit);
                            osg::Vec3f n = (tri.v[1] - tri.v[0]) ^ (tri.v[2] - tri.v[0]);
                            if (n.normalize() > 1e-4f)
                            {
                                if (n * sweepDir > 0.f)
                                    n = -n;
                                shieldNormal = n;
                            }
                        }
                    }
                    if (bestShieldRatio <= 1.f)
                    {
                        const float when = seg.motion ? seg.t0 + bestShieldRatio * (seg.t1 - seg.t0) : seg.t1;
                        if (when <= earliestWall + 1e-3f
                            && (!config.checkWallOcclusion
                                || isClearSceneryLine(*world, config.eye, shieldPt, playerPtr, sceneryIgnoreScratch))
                            && !MWMechanics::isNpcMeleeOccluded(
                                config.attacker, playerPtr, shieldPt, sweepTargets, occlusionIgnoreScratch))
                        {
                            SweepContact contact;
                            contact.kind = SweepContactKind::Guard;
                            contact.target = playerPtr;
                            contact.position = shieldPt;
                            contact.normal = shieldNormal;
                            contact.sweepFrom = seg.from;
                            contact.sweepTo = seg.to;
                            contact.sweepDir = sweepDir;
                            contact.materialPoint = seg.localFrom * (1.f - bestShieldRatio) + seg.localTo * bestShieldRatio;
                            contact.when = when;
                            contact.fraction = bestShieldRatio;
                            contact.hitPart = ESM::PRT_Shield;
                            contact.zone = seg.zone;
                            contact.motion = seg.motion;
                            recordActorContact(contact);
                            hitPlayerShield = true;
                        }
                    }
                }
                if (!hitPlayerShield && !playerParrySegments.empty() && segmentHitsBox(seg.from, seg.to, playerGuardBox))
                {
                    // Closest distance between swept blade segment and player's projected parry weapon edges.
                    constexpr float parryMargin2 = 11.5f * 11.5f;
                    float bestRatio = 2.f;
                    osg::Vec3f parryPt;
                    for (const auto& [pa, pb] : playerParrySegments)
                    {
                        const auto closest = MWMechanics::WristContact::closestSegmentPair(seg.from, seg.to, pa, pb);
                        if (closest.distance2 <= parryMargin2 && closest.s < bestRatio)
                        {
                            bestRatio = closest.s;
                            parryPt = (closest.pointA + closest.pointB) * 0.5f;
                        }
                    }
                    if (bestRatio <= 1.f)
                    {
                        const float when = seg.motion ? seg.t0 + bestRatio * (seg.t1 - seg.t0) : seg.t1;
                        if (when <= earliestWall + 1e-3f
                            && (!config.checkWallOcclusion
                                || isClearSceneryLine(*world, config.eye, parryPt, playerPtr, sceneryIgnoreScratch))
                            && !MWMechanics::isNpcMeleeOccluded(
                                config.attacker, playerPtr, parryPt, sweepTargets, occlusionIgnoreScratch))
                        {
                            SweepContact contact;
                            contact.kind = SweepContactKind::Guard;
                            contact.target = playerPtr;
                            contact.position = parryPt;
                            contact.normal = -sweepDir;
                            contact.sweepFrom = seg.from;
                            contact.sweepTo = seg.to;
                            contact.sweepDir = sweepDir;
                            contact.materialPoint = seg.localFrom * (1.f - bestRatio) + seg.localTo * bestRatio;
                            contact.when = when;
                            contact.fraction = bestRatio;
                            contact.hitPart = ESM::PRT_Weapon;
                            contact.guardWeapon = playerGuardWeaponId;
                            contact.zone = seg.zone;
                            contact.motion = seg.motion;
                            recordActorContact(contact);
                            hitPlayerShield = true;
                        }
                    }
                }
                if (!hitPlayerShield && segBox.intersects(playerBodyBox))
                {
                    bool hitBody = false;
                    float ratio = 0.f;
                    osg::Vec3f hitPos;
                    osg::Vec3f hitNormal = -sweepDir;
                    const auto body = world->getRayCasting()->castRay(
                        seg.from, seg.to, playerIgnoreOne, playerTargetOne, MWPhysics::Layers::ACTOR);
                    if (body.mHit && body.mHitObject == playerPtr)
                    {
                        hitBody = true;
                        ratio = std::clamp(((body.mHitPos - seg.from) * segVec) / segLen2, 0.f, 1.f);
                        hitPos = body.mHitPos;
                        hitNormal = body.mHitNormal;
                        if (hitNormal.normalize() < 1e-4f)
                            hitNormal = -sweepDir;
                    }
                    else if (segmentIntersectsSolidCylinder(seg.from, seg.to, playerBodyPos, playerBodyRadius,
                                 playerBodyHalfExtents.z() * 2.f, sweepDir, ratio, hitPos, hitNormal))
                    {
                        hitBody = true;
                    }
                    if (hitBody)
                    {
                        const float when = seg.motion ? seg.t0 + ratio * (seg.t1 - seg.t0) : seg.t1;
                        if (when <= earliestWall + 1e-3f
                            && (!config.checkWallOcclusion
                                || isClearSceneryLine(*world, config.eye, hitPos, playerPtr, sceneryIgnoreScratch))
                            && !MWMechanics::isNpcMeleeOccluded(
                                config.attacker, playerPtr, hitPos, sweepTargets, occlusionIgnoreScratch))
                        {
                            SweepContact contact;
                            contact.kind = SweepContactKind::Actor;
                            contact.target = playerPtr;
                            contact.position = hitPos;
                            contact.normal = hitNormal;
                            contact.sweepFrom = seg.from;
                            contact.sweepTo = seg.to;
                            contact.sweepDir = sweepDir;
                            contact.materialPoint = seg.localFrom * (1.f - ratio) + seg.localTo * ratio;
                            contact.when = when;
                            contact.fraction = ratio;
                            contact.hitPart = ESM::PRT_Cuirass;
                            contact.zone = seg.zone;
                            contact.motion = seg.motion;
                            recordActorContact(contact);
                        }
                    }
                }
            }

            // 2b. Test nearby Jolt ragdolls. In dense piles (>4 corpses overlapping the sweep),
            // bound to the first hit bucket and cap per-bucket/per-sweep Jolt rays so 50-100 corpse
            // piles stay strictly bounded on both hits and misses. For small counts (<=4 corpses),
            // allow player sweeps to continue across buckets so grazing a foot/leg at the start of
            // an arc cannot steal the hit from a head/limb directly under the crosshair.
            // When no motion history is available (first armed frame or post-discontinuity),
            // fall back to static blade mesh segments so ragdolls aren't completely blind-spotted.
            const bool ragdollSegEligible = seg.motion || (!anyMotionSegments && !seg.combatOnly);
            if (config.checkRagdolls && hasNearbyDeadRagdoll && ragdollSegEligible
                && ((!config.isPlayer || denseRagdollPile) ? (seg.t0 <= earliestRagdoll + 1e-3f) : true)
                && segBox.intersects(ragdollsUnionBox))
            {
                bool touchesRagBox = false;
                if (nearbyRagdollBoxes.size() <= 16)
                {
                    for (const auto& rBox : nearbyRagdollBoxes)
                    {
                        if (segmentHitsBox(seg.from, seg.to, rBox))
                        {
                            touchesRagBox = true;
                            break;
                        }
                    }
                }
                else
                {
                    touchesRagBox = true;
                }
                if (touchesRagBox && denseRagdollPile)
                {
                    if (seg.bucket != lastDenseRagdollBucket)
                    {
                        lastDenseRagdollBucket = seg.bucket;
                        denseBucketRays = 0;
                    }
                    if (denseRagdollRays >= kMaxDenseRagdollRays || denseBucketRays >= kMaxDenseBucketRays)
                        touchesRagBox = false;
                    else
                    {
                        ++denseRagdollRays;
                        ++denseBucketRays;
                    }
                }
                if (touchesRagBox)
                {
                    const auto ragHit = world->getRayCasting()->castRay(
                        seg.from, seg.to, ragIgnore, {}, MWPhysics::Layers::DYNAMIC_WORLD);
                    if (ragHit.mHit && !ragHit.mHitObject.isEmpty() && ragHit.mHitObject.getClass().isActor())
                    {
                        const auto& ragStats = ragHit.mHitObject.getClass().getCreatureStats(ragHit.mHitObject);
                        if (ragStats.isDead() || ragStats.mWristWound.active())
                        {
                        const float ratio = std::clamp(((ragHit.mHitPos - seg.from) * segVec) / segLen2, 0.f, 1.f);
                        const float when = seg.t0 + ratio * (seg.t1 - seg.t0);
                        if (allowsRagdollAgainstWall(when)
                            && (config.isPlayer || when < earliestRagdoll)
                            && canImproveRagdollContact(ragHit.mHitObject, when, ragHit.mHitPos, -1)
                            && (!config.checkWallOcclusion
                                || isClearSceneryLine(
                                    *world, config.eye, ragHit.mHitPos, ragHit.mHitObject, sceneryIgnoreScratch)))
                        {
                            earliestRagdoll = std::min(earliestRagdoll, when);
                            osg::Vec3f n = ragHit.mHitNormal;
                            if (n.normalize() < 1e-4f)
                                n = -sweepDir;
                            SweepContact contact;
                            contact.kind = SweepContactKind::Ragdoll;
                            contact.target = ragHit.mHitObject;
                            contact.position = ragHit.mHitPos;
                            contact.normal = n;
                            contact.sweepFrom = seg.from;
                            contact.sweepTo = seg.to;
                            contact.sweepDir = sweepDir;
                            contact.materialPoint = seg.localFrom * (1.f - ratio) + seg.localTo * ratio;
                            contact.when = when;
                            contact.fraction = ratio;
                            contact.zone = seg.zone;
                            contact.motion = seg.motion;
                            recordRagdollContact(contact);
                        }
                        }
                    }
                }
            }

            if (!osgCandidate)
                return;

            // 3. Process OSG hit. SwordSegmentIntersector records up to kMaxLayers distinct-owner
            // hits in front-to-back order (including paged RefnumMarkers and creature RigGeometry),
            // eliminating per-segment castRenderingRay() scene-graph traversals. Fall back to
            // castRenderingRay() only when >kMaxLayers distinct owners overlap one segment.
            if (directHit && directHit->layerCount > 0 && !directHit->needsConfirm)
            {
                for (std::uint8_t li = 0; li < directHit->layerCount; ++li)
                {
                    const auto& layer = directHit->layers[li];
                    const MWWorld::Ptr& hitObj = layer.object;
                    if (!hitObj.isEmpty()
                        && std::find(baseSegIgnore.begin(), baseSegIgnore.end(), hitObj) != baseSegIgnore.end())
                        continue;

                    const float ratio = layer.ratio;
                    const osg::Vec3f materialPt = seg.localFrom * (1.f - ratio) + seg.localTo * ratio;
                    const float when = seg.motion ? seg.t0 + ratio * (seg.t1 - seg.t0) : seg.t1;
                    osg::Vec3f normal = layer.normal;
                    if (normal.normalize() < 1e-4f)
                        normal = -sweepDir;

                    if (!hitObj.isEmpty() && hitObj.getClass().isActor())
                    {
                        const auto& targetStats = hitObj.getClass().getCreatureStats(hitObj);
                        if (!targetStats.isDead())
                        {
                            const bool eligible = config.checkActors && isAllowedActor(hitObj);
                            bool hitGuardSurface = false;
                            bool blocksRay = false;
                            if (eligible && when <= earliestWall + 1e-3f)
                            {
                                const auto* targetAnim
                                    = dynamic_cast<const WeaponActorAnimation*>(world->getAnimation(hitObj));
                                const bool guardActive
                                    = (targetStats.mBrutalBlockRaised
                                          && !isGuardParryStillRaising(hitObj, targetStats, targetAnim))
                                    || targetStats.mBrutalBlockAttackBracing;
                                hitGuardSurface = guardActive
                                    && (layer.hitPart == ESM::PRT_Shield || layer.hitPart == ESM::PRT_Weapon);
                                const bool canImprove
                                    = canImproveActorContact(hitObj, when, hitGuardSurface, seg.zone);
                                const bool wouldStop = hitGuardSurface || !config.allowFollowThrough;
                                if ((canImprove || wouldStop)
                                    && (!config.checkWallOcclusion
                                        || isClearSceneryLine(
                                            *world, config.eye, layer.position, hitObj, sceneryIgnoreScratch))
                                    && (config.isPlayer
                                        || !MWMechanics::isNpcMeleeOccluded(config.attacker, hitObj, layer.position,
                                            sweepTargets, occlusionIgnoreScratch)))
                                {
                                    if (canImprove)
                                    {
                                        SweepContact contact;
                                        contact.kind = hitGuardSurface ? SweepContactKind::Guard : SweepContactKind::Actor;
                                        contact.target = hitObj;
                                        contact.position = layer.position;
                                        contact.normal = normal;
                                        contact.sweepFrom = seg.from;
                                        contact.sweepTo = seg.to;
                                        contact.sweepDir = sweepDir;
                                        contact.materialPoint = materialPt;
                                        contact.when = when;
                                        contact.fraction = ratio;
                                        contact.hitPart = layer.hitPart;
                                        contact.zone = seg.zone;
                                        contact.motion = seg.motion;
                                        populateGuardMetadata(contact, hitObj, seg);
                                        recordActorContact(contact);
                                    }
                                    if (wouldStop)
                                        blocksRay = true;
                                }
                            }
                            if (blocksRay)
                                break;
                            continue;
                        }
                        else if (config.checkRagdolls && allowsRagdollAgainstWall(when)
                            && canImproveRagdollContact(hitObj, when, layer.position, layer.hitPart)
                            && (!config.checkWallOcclusion
                                || isClearSceneryLine(
                                    *world, config.eye, layer.position, hitObj, sceneryIgnoreScratch)))
                        {
                            SweepContact contact;
                            contact.kind = SweepContactKind::Ragdoll;
                            contact.target = hitObj;
                            contact.position = layer.position;
                            contact.normal = normal;
                            contact.sweepFrom = seg.from;
                            contact.sweepTo = seg.to;
                            contact.sweepDir = sweepDir;
                            contact.materialPoint = materialPt;
                            contact.when = when;
                            contact.fraction = ratio;
                            contact.hitPart = layer.hitPart;
                            contact.zone = seg.zone;
                            contact.motion = seg.motion;
                            recordRagdollContact(contact);
                        }
                        continue;
                    }

                    if (isDynamicProp(*world, hitObj))
                    {
                        if (config.checkProps && when <= earliestWall + 1e-3f
                            && canImproveAuxContact(result.propContacts, hitObj, when, config.alreadyHitProps)
                            && (!config.checkWallOcclusion
                                || isClearSceneryLine(
                                    *world, config.eye, layer.position, hitObj, sceneryIgnoreScratch)))
                        {
                            SweepContact contact;
                            contact.kind = SweepContactKind::Prop;
                            contact.target = hitObj;
                            contact.position = layer.position;
                            contact.normal = normal;
                            contact.sweepFrom = seg.from;
                            contact.sweepTo = seg.to;
                            contact.sweepDir = sweepDir;
                            contact.materialPoint = materialPt;
                            contact.when = when;
                            contact.fraction = ratio;
                            contact.zone = seg.zone;
                            contact.motion = seg.motion;
                            recordAuxContact(result.propContacts, contact, config.alreadyHitProps);
                        }
                        continue;
                    }

                    MWPhysics::RayCastingResult hit{};
                    hit.mHit = true;
                    hit.mHitPos = layer.position;
                    hit.mHitNormal = layer.normal;
                    hit.mHitObject = hitObj;
                    hit.mHitPart = layer.hitPart;
                    hit.mCollisionGroup = getCachedCollisionGroup(hitObj);
                    if (isSolidSceneryHit(hit))
                    {
                        if (config.checkWallBounce && !seg.combatOnly)
                            acceptWallBounce(hit, seg, ratio, when, materialPt);
                        break;
                    }
                    if (hitObj.isEmpty())
                        break;
                }
                return;
            }

            // Fallback confirmation OSG rendering ray (multi-object segments, paged RefnumMarkers, creature cuts).
            // Keep ignores local to this segment. Other segments can still find an
            // earlier or better contact on the same actor. Adaptive guards were tested above.
            MWPhysics::RayCastingResult hit{};
            segIgnore.assign(baseSegIgnore.begin(), baseSegIgnore.end());

            // Limit recasts through clutter independently of how many bodies the weapon crossed.
            int skippedObjects = 0;
            while (skippedObjects < 8)
            {
                if (!world->castRenderingRay(hit, seg.from, seg.to, ignorePlayerInPass, ignoreActorsInPass, false,
                        segIgnore, /*melee=*/true, skipRagdollsInPass, /*includeAdaptiveGuards=*/false))
                    break;

                const float ratio = std::clamp(((hit.mHitPos - seg.from) * segVec) / segLen2, 0.f, 1.f);
                const osg::Vec3f materialPt = seg.localFrom * (1.f - ratio) + seg.localTo * ratio;
                const float when = seg.motion ? seg.t0 + ratio * (seg.t1 - seg.t0) : seg.t1;
                osg::Vec3f normal = hit.mHitNormal;
                if (normal.normalize() < 1e-4f)
                    normal = -sweepDir;

                // Living actor hit (passive unraised shields/weapons are skipped by RenderingManager::castRay)
                if (!hit.mHitObject.isEmpty() && hit.mHitObject.getClass().isActor())
                {
                    const auto& targetStats = hit.mHitObject.getClass().getCreatureStats(hit.mHitObject);
                    if (!targetStats.isDead())
                    {
                        const bool eligible = config.checkActors && isAllowedActor(hit.mHitObject);
                        bool hitGuardSurface = false;
                        bool recorded = false;
                        bool blocksRay = false;
                        if (eligible && when <= earliestWall + 1e-3f)
                        {
                            const auto* targetAnim
                                = dynamic_cast<const WeaponActorAnimation*>(world->getAnimation(hit.mHitObject));
                            const bool guardActive
                                = (targetStats.mBrutalBlockRaised
                                      && !isGuardParryStillRaising(hit.mHitObject, targetStats, targetAnim))
                                || targetStats.mBrutalBlockAttackBracing;
                            hitGuardSurface = guardActive
                                && (hit.mHitPart == ESM::PRT_Shield || hit.mHitPart == ESM::PRT_Weapon);
                            const bool canImprove
                                = canImproveActorContact(hit.mHitObject, when, hitGuardSurface, seg.zone);
                            const bool wouldStop = hitGuardSurface || !config.allowFollowThrough;
                            // Verify no solid scenery wall or living bystander sits between the attacker and this contact point.
                            if ((canImprove || wouldStop)
                                && (!config.checkWallOcclusion
                                    || isClearSceneryLine(
                                        *world, config.eye, hit.mHitPos, hit.mHitObject, sceneryIgnoreScratch))
                                && (config.isPlayer
                                    || !MWMechanics::isNpcMeleeOccluded(config.attacker, hit.mHitObject, hit.mHitPos,
                                        sweepTargets, occlusionIgnoreScratch)))
                            {
                                if (canImprove)
                                {
                                    SweepContact contact;
                                    contact.kind = hitGuardSurface ? SweepContactKind::Guard : SweepContactKind::Actor;
                                    contact.target = hit.mHitObject;
                                    contact.position = hit.mHitPos;
                                    contact.normal = normal;
                                    contact.sweepFrom = seg.from;
                                    contact.sweepTo = seg.to;
                                    contact.sweepDir = sweepDir;
                                    contact.materialPoint = materialPt;
                                    contact.when = when;
                                    contact.fraction = ratio;
                                    contact.hitPart = hit.mHitPart;
                                    contact.zone = seg.zone;
                                    contact.motion = seg.motion;
                                    populateGuardMetadata(contact, hit.mHitObject, seg);
                                    recordActorContact(contact);
                                    recorded = true;
                                }
                                if (wouldStop)
                                    blocksRay = true;
                            }
                        }
                        // Recast past follow-through hits and rejected/occluded actors; stop on guard or non-follow-through hits.
                        if (!blocksRay
                            && std::find(segIgnore.begin(), segIgnore.end(), hit.mHitObject) == segIgnore.end())
                        {
                            if (!recorded)
                                ++skippedObjects;
                            segIgnore.push_back(hit.mHitObject);
                            continue;
                        }
                        break;
                    }
                    else if (config.checkRagdolls && allowsRagdollAgainstWall(when)
                        && canImproveRagdollContact(hit.mHitObject, when, hit.mHitPos, hit.mHitPart)
                        && (!config.checkWallOcclusion
                            || isClearSceneryLine(*world, config.eye, hit.mHitPos, hit.mHitObject, sceneryIgnoreScratch)))
                    {
                        SweepContact contact;
                        contact.kind = SweepContactKind::Ragdoll;
                        contact.target = hit.mHitObject;
                        contact.position = hit.mHitPos;
                        contact.normal = normal;
                        contact.sweepFrom = seg.from;
                        contact.sweepTo = seg.to;
                        contact.sweepDir = sweepDir;
                        contact.materialPoint = materialPt;
                        contact.when = when;
                        contact.fraction = ratio;
                        contact.hitPart = hit.mHitPart;
                        contact.zone = seg.zone;
                        contact.motion = seg.motion;
                        recordRagdollContact(contact);
                    }
                    if (std::find(segIgnore.begin(), segIgnore.end(), hit.mHitObject) == segIgnore.end())
                    {
                        ++skippedObjects;
                        segIgnore.push_back(hit.mHitObject);
                        continue;
                    }
                    break;
                }

                // Loose dynamic holdable prop OR movable physical furniture (crates/barrels/cabinets with sceneryMass > 0, H5)
                if (isDynamicProp(*world, hit.mHitObject))
                {
                    if (config.checkProps && when <= earliestWall + 1e-3f
                        && canImproveAuxContact(result.propContacts, hit.mHitObject, when, config.alreadyHitProps)
                        && (!config.checkWallOcclusion
                            || isClearSceneryLine(*world, config.eye, hit.mHitPos, hit.mHitObject, sceneryIgnoreScratch)))
                    {
                        SweepContact contact;
                        contact.kind = SweepContactKind::Prop;
                        contact.target = hit.mHitObject;
                        contact.position = hit.mHitPos;
                        contact.normal = normal;
                        contact.sweepFrom = seg.from;
                        contact.sweepTo = seg.to;
                        contact.sweepDir = sweepDir;
                        contact.materialPoint = materialPt;
                        contact.when = when;
                        contact.fraction = ratio;
                        contact.zone = seg.zone;
                        contact.motion = seg.motion;
                        recordAuxContact(result.propContacts, contact, config.alreadyHitProps);
                    }
                    // Loose items/movable props should not trigger wall bounce or mask targets behind them.
                    if (std::find(segIgnore.begin(), segIgnore.end(), hit.mHitObject) != segIgnore.end())
                        break;
                    ++skippedObjects;
                    segIgnore.push_back(hit.mHitObject);
                    continue;
                }

                // Solid scenery wall / door / terrain hit (strictly 1:1 visual geometry, never combatOnly margin!)
                if (isSolidSceneryHit(hit))
                {
                    if (config.checkWallBounce && !seg.combatOnly)
                        acceptWallBounce(hit, seg, ratio, when, materialPt);
                    break;
                }

                // Decorative non-solid object: skip and re-cast.
                if (hit.mHitObject.isEmpty()
                    || std::find(segIgnore.begin(), segIgnore.end(), hit.mHitObject) != segIgnore.end())
                    break;
                ++skippedObjects;
                segIgnore.push_back(hit.mHitObject);
            }
        };

        unsigned currentBucket = 0;
        for (std::size_t index = 0; index < segments.size(); ++index)
        {
            const auto& segment = segments[index];
            if (segment.bucket != currentBucket)
            {
                if (std::isfinite(earliestStop))
                    break;
                currentBucket = segment.bucket;
                // Once time moves past an already-recorded actor's tie window, no later bucket can
                // improve that contact; ignore it so follow-through recasts skip it completely.
                for (const auto& c : result.actorContacts)
                {
                    if (segment.t0 > c.when + guardTieWindow + 0.001f
                        && std::find(baseSegIgnore.begin(), baseSegIgnore.end(), c.target) == baseSegIgnore.end())
                        baseSegIgnore.push_back(c.target);
                }
                if (config.checkRagdolls && (!config.isPlayer || denseRagdollPile))
                {
                    for (const auto& c : result.ragdollContacts)
                    {
                        if (segment.t0 > c.when + 0.001f
                            && std::find(ragIgnore.begin(), ragIgnore.end(), c.target) == ragIgnore.end())
                            ragIgnore.push_back(c.target);
                    }
                }
            }

            bool osgCandidate = legacy;
            const SwordSegmentHit* directHit = nullptr;
            if (!legacy && index < osgHits.size() && std::isfinite(osgHits[index].lowerRatio))
            {
                ++result.sweepCandidates;
                const float candidateTime = segment.motion
                    ? segment.t0 + osgHits[index].lowerRatio * (segment.t1 - segment.t0)
                    : segment.t1;
                if (candidateTime <= earliestStop + 1e-3f)
                {
                    osgCandidate = true;
                    directHit = &osgHits[index];
                }
            }

            const bool needsSpecialTest
                = specialUnionBox.valid() && segmentHitsBox(segment.from, segment.to, specialUnionBox);
            if (!osgCandidate && !needsSpecialTest)
                continue;

            ++result.sweepConfirmed;
            testSegment(segment, osgCandidate, directHit);
        }

        const auto clearWallKeepingPreWall = [&](bool keepPostWallRagdolls) {
            if (!result.wallContact)
                return;
            const float wallCutoff = result.wallContact->when + 1e-4f;
            result.actorContacts.erase(
                std::remove_if(result.actorContacts.begin(), result.actorContacts.end(),
                    [&](const SweepContact& c) { return c.when > wallCutoff; }),
                result.actorContacts.end());
            result.propContacts.erase(
                std::remove_if(result.propContacts.begin(), result.propContacts.end(),
                    [&](const SweepContact& c) { return c.when > wallCutoff; }),
                result.propContacts.end());
            if (!keepPostWallRagdolls)
            {
                result.ragdollContacts.erase(
                    std::remove_if(result.ragdollContacts.begin(), result.ragdollContacts.end(),
                        [&](const SweepContact& c) { return c.when > wallCutoff; }),
                    result.ragdollContacts.end());
            }
            result.wallContact.reset();
        };

        // Preserve loose dynamic prop override on shelves BEFORE pruning post-wall contacts:
        // if this frame struck a loose prop at or before the wall OR the crosshair points at a loose prop within reach,
        // let the prop impact land before wall bounce recoil.
        if (result.wallContact && config.isPlayer && Settings::game().mBrutalDynamicProps)
        {
            if (hasPropBeforeOrAtWall(result))
                clearWallKeepingPreWall(false);
            else if (config.attacker.getClass().hasInventoryStore(config.attacker))
            {
                auto& inventory = config.attacker.getClass().getInventoryStore(config.attacker);
                const int slot = config.mount == 1u ? MWWorld::InventoryStore::Slot_CarriedLeft
                                                    : MWWorld::InventoryStore::Slot_CarriedRight;
                const auto weaponSlot = inventory.getSlot(slot);
                if (weaponSlot != inventory.end() && weaponSlot->getType() == ESM::Weapon::sRecordId)
                {
                    const auto [origin, direction] = MWMechanics::getMeleeAim(config.attacker);
                    const float reach = MWMechanics::getMeleeWeaponReach(config.attacker, *weaponSlot)
                        + world->getHalfExtents(config.attacker).y();
                    MWPhysics::RayCastingResult aim{};
                    if (world->castRenderingRay(aim, origin, origin + direction * reach, true, false)
                        && isDynamicProp(*world, aim.mHitObject))
                        clearWallKeepingPreWall(false);
                }
            }
        }

        // Preserve ragdoll corpse strike over floor/wall bounce when swinging at a lying corpse:
        // a blade slicing a corpse on the ground inevitably grazes the floor beneath it,
        // and aiming directly at a corpse within reach must not bounce off the floor first.
        if (result.wallContact && config.isPlayer && config.checkRagdolls && Settings::game().mBrutalRagdoll)
        {
            const bool floorWall = result.wallContact->normal.z() > 0.65f;
            const bool hasRagdoll = !result.ragdollContacts.empty()
                && (floorWall || hasRagdollBeforeOrAtWall(result));
            if (hasRagdoll)
                clearWallKeepingPreWall(floorWall);
            else if (floorWall && hasNearbyDeadRagdoll && config.attacker.getClass().hasInventoryStore(config.attacker))
            {
                auto& inventory = config.attacker.getClass().getInventoryStore(config.attacker);
                const int slot = config.mount == 1u ? MWWorld::InventoryStore::Slot_CarriedLeft
                                                    : MWWorld::InventoryStore::Slot_CarriedRight;
                const auto weaponSlot = inventory.getSlot(slot);
                if (weaponSlot != inventory.end() && weaponSlot->getType() == ESM::Weapon::sRecordId)
                {
                    const auto [origin, direction] = MWMechanics::getMeleeAim(config.attacker);
                    const float reach = MWMechanics::getMeleeWeaponReach(config.attacker, *weaponSlot)
                        + world->getHalfExtents(config.attacker).y();
                    const auto aimRag = world->getRayCasting()->castRay(origin, origin + direction * reach,
                        ragIgnore, {}, MWPhysics::Layers::SCENERY | MWPhysics::Layers::DYNAMIC_WORLD);
                    if (aimRag.mHit && !aimRag.mHitObject.isEmpty() && aimRag.mHitObject.getClass().isActor())
                    {
                        const auto& aimStats = aimRag.mHitObject.getClass().getCreatureStats(aimRag.mHitObject);
                        if (aimStats.isDead() || aimStats.mWristWound.active())
                            clearWallKeepingPreWall(true);
                    }
                }
            }
        }

        pruneAndSortSweepContacts(result);

        // Emit debug sweep ribbon (clipped at stopping wall/guard contact!) & contact markers!
        if (config.debug && config.debug->isEnabled())
        {
            const float trailCutoff = result.wallContact ? result.wallContact->when : earliestStop;
            const bool wallOnlyTrail = !config.checkActors;
            for (const auto& seg : segments)
            {
                if (seg.t0 > trailCutoff + 1e-3f)
                    continue;
                if (wallOnlyTrail && seg.combatOnly)
                    continue;
                if (seg.motion || seg.bucket == 0 || (!buckets.empty() && seg.bucket == buckets.back()))
                    config.debug->recordSweepTrail(
                        seg.from, seg.to, seg.zone, config.isPlayer, seg.motion, wallOnlyTrail);
            }
            const auto outlineAt = [&](float when, const osg::Vec4f& color) {
                if (stepMatrices && !stepMatrices->empty())
                {
                    const std::size_t idx = std::min(stepMatrices->size() - 1,
                        static_cast<std::size_t>(std::lround(std::clamp(when, 0.f, 1.f)
                            * static_cast<float>(stepMatrices->size() - 1))));
                    config.debug->recordImpactOutline(mesh.vertices, mesh.edges, (*stepMatrices)[idx], color, 2.2f);
                }
                else
                    config.debug->recordImpactOutline(mesh.vertices, mesh.edges, currentMatrix, color, 2.2f);
            };
            if (result.wallContact)
            {
                const auto& c = *result.wallContact;
                config.debug->recordContact(c.kind, c.position, c.normal, c.sweepFrom, c.sweepTo, c.hitPart, config.isPlayer);
                outlineAt(c.when, { 1.0f, 0.90f, 0.15f, 0.85f });
            }
            for (const auto& c : result.actorContacts)
            {
                config.debug->recordContact(c.kind, c.position, c.normal, c.sweepFrom, c.sweepTo, c.hitPart, config.isPlayer);
                const osg::Vec4f outCol = c.kind == SweepContactKind::Guard
                    ? osg::Vec4f(0.10f, 0.95f, 1.0f, 0.85f)
                    : (c.hitPart == ESM::PRT_Head || c.hitPart == ESM::PRT_Hair || c.hitPart == ESM::PRT_Neck)
                        ? osg::Vec4f(1.0f, 0.15f, 0.15f, 0.85f)
                        : osg::Vec4f(0.15f, 0.95f, 0.25f, 0.85f);
                outlineAt(c.when, outCol);
            }
            for (const auto& c : result.ragdollContacts)
                config.debug->recordContact(c.kind, c.position, c.normal, c.sweepFrom, c.sweepTo, c.hitPart, config.isPlayer);
            for (const auto& c : result.propContacts)
                config.debug->recordContact(c.kind, c.position, c.normal, c.sweepFrom, c.sweepTo, c.hitPart, config.isPlayer);
        }

        result.sweepMilliseconds
            = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - sweepStarted).count();
        return result;
    }
}
