#include "creaturerig.hpp"
#include "limbsevering.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <components/misc/convert.hpp>
#include <Jolt/Geometry/ConvexHullBuilder.h>
#include <Jolt/Math/EigenValueSymmetric.h>
#include <Jolt/Math/Matrix.h>
#include <osg/Geometry>
#include <osg/LightSource>
#include <osg/MatrixTransform>
#include <osg/NodeVisitor>
#include <osg/PositionAttitudeTransform>
#include <osg/TriangleIndexFunctor>

#include <components/debug/debuglog.hpp>
#include <components/physicshelpers/runtime.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/strings/lower.hpp>
#include <components/nifosg/controller.hpp>
#include <components/nifosg/nifloader.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/vfs/manager.hpp>
#include <components/vfs/pathutil.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwrender/actoranimation.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/cutislands.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/livecellref.hpp"
#include "../mwworld/ptr.hpp"

namespace MWPhysics
{
    struct CreatureHullFit
    {
        struct Group
        {
            std::string mSource;
            bool mSkinned = false;
            std::vector<osg::Vec3f> mPoints;
            std::vector<std::array<unsigned, 3>> mTriangles;
            std::string mPivot{};
            bool mMaterialGroup = false;
            bool mMembrane = false;
        };

        struct Child
        {
            std::size_t mGroup;
            std::string mBone;
            osg::Matrixf mPartToBone;
        };
        std::vector<Group> mGroups;
        std::vector<Child> mChildren;
        float mFallbackRadius;
        float mMinThickness;
        bool mSimplify;
    };

    bool CreatureHull::missesConnectingTriangle(const CreatureHull& other, std::span<const osg::Vec3f> points,
        std::span<const std::array<unsigned, 3>> triangles, float minThickness) const
    {
        if (triangles.empty())
            return false;
        osg::Vec3f axis = other.mCenter - mCenter;
        axis.normalize();
        float nearEnd = mCenter * axis;
        float farEnd = other.mCenter * axis;
        for (const auto& v : mVertices)
            nearEnd = std::max(nearEnd, v * axis);
        for (const auto& v : other.mVertices)
            farEnd = std::min(farEnd, v * axis);

        // A sparse shin can have almost all of its vertices at the ends.
        // Clustering them into two small hulls leaves the entire shaft
        // unsupported. Keep real gaps and the recesses of broad shells.
        const float gap = farEnd - nearEnd;
        const auto narrow = [&](const CreatureHull& hull) {
            return std::ranges::all_of(hull.mVertices, [&](const auto& v) {
                return ((v - hull.mCenter) ^ axis).length2() < .25f * gap * gap;
            });
        };
        if (gap <= minThickness || !narrow(*this) || !narrow(other))
            return false;
        return std::ranges::any_of(triangles, [&](const auto& indices) {
            const float a = points[indices[0]] * axis;
            const float b = points[indices[1]] * axis;
            const float c = points[indices[2]] * axis;
            return std::min({ a, b, c }) <= nearEnd + minThickness && std::max({ a, b, c }) >= farEnd - minThickness;
        });
    }

    // Use the same eigensolver as Jolt's principal inertia calculation.
    // Pivot selection needs the largest principal axis first.
    std::array<osg::Vec3f, 3> creaturePrincipalAxes(
        const std::vector<osg::Vec3f>& points, const osg::Vec3f& center)
    {
        using Matrix = JPH::Matrix<3, 3>;
        Matrix covariance = Matrix::sZero();
        for (const auto& p : points)
        {
            const auto d = p - center;
            for (unsigned row = 0; row < 3; ++row)
                for (unsigned col = row; col < 3; ++col)
                    covariance(row, col) += d[row] * d[col];
        }
        for (unsigned row = 0; row < 3; ++row)
            for (unsigned col = 0; col < row; ++col)
                covariance(row, col) = covariance(col, row);

        // Flat or collinear skin patches have a null eigenvalue. Shift the
        // spectrum uniformly to bound the condition number by 1001 for
        // Jolt's relative residual check. We only use the eigenvectors and
        // their order, both invariant under this shift.
        const float trace = covariance(0, 0) + covariance(1, 1) + covariance(2, 2);
        for (unsigned i = 0; i < 3; ++i)
            covariance(i, i) += trace * .001f;

        Matrix axes = Matrix::sIdentity();
        JPH::Vector<3> values;
        if (!(trace > 0) || !std::isfinite(trace) || !JPH::EigenValueSymmetric(covariance, axes, values))
            return { osg::Vec3f(1, 0, 0), osg::Vec3f(0, 1, 0), osg::Vec3f(0, 0, 1) };
        std::array<unsigned, 3> order = { 0, 1, 2 };
        std::sort(order.begin(), order.end(), [&](unsigned a, unsigned b) { return values[a] > values[b]; });
        std::array<osg::Vec3f, 3> result;
        for (unsigned i = 0; i < order.size(); ++i)
            result[i].set(axes(0, order[i]), axes(1, order[i]), axes(2, order[i]));
        return result;
    }

    namespace
    {
        constexpr float sHumanMass = 64.f;
        constexpr float sHumanVolume = 50000.f;
        constexpr std::size_t sMaxParts = 18;
        constexpr int sMaxHullVertices = 32;
        constexpr float sMinHullThickness = 1.6f;

        std::string rigKey(std::string_view model)
        {
            std::string key = Misc::StringUtils::lowerCase(model);
            std::replace(key.begin(), key.end(), '/', '\\');
            return key;
        }

        bool isFiniteVec(const osg::Vec3f& v)
        {
            return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
        }

        // The exporter repeats this name on different limbs to group
        // material slots. Traverse its children with the local
        // transform intact and keep the enclosing joint as their owner.
        bool isMaterialGroup(std::string_view name)
        {
            return Misc::StringUtils::ciEqual(name, "__NDL_MultiMtl_Node");
        }

        bool isIgnoredNodeName(std::string_view name)
        {
            const std::string lower = Misc::StringUtils::lowerCase(name);
            if (lower.empty())
                return false;
            constexpr std::array<std::string_view, 16> prefixes = {
                "shadow",
                "tri shadow",
                "bounding box",
                "rootcollisionnode",
                "collision",
                "attachlight",
                "bip01 footsteps",
                "weapon bone",
                "shield bone",
                "quiver",
                "scabbard",
                "__ndl_",
                "particle",
                "emitter",
                "marker",
                "editor",
            };
            for (const auto prefix : prefixes)
                if (lower.starts_with(prefix))
                    return true;
            return false;
        }

        bool containsAny(std::string_view lower, std::initializer_list<std::string_view> tokens)
        {
            for (const auto token : tokens)
                if (lower.find(token) != std::string_view::npos)
                    return true;
            return false;
        }

        std::string oppositeBone(std::string name)
        {
            if (const auto side = name.find(" l "); side != std::string::npos)
                name[side + 1] = 'r';
            else if (const auto right = name.find(" r "); right != std::string::npos)
                name[right + 1] = 'l';
            else
                return {};
            return name;
        }

        CreatureHull makeFallbackBoxHull(const osg::Vec3f& center, const osg::Vec3f& halfExtents)
        {
            const osg::Vec3f he(std::max(halfExtents.x(), 1.2f), std::max(halfExtents.y(), 1.2f), std::max(halfExtents.z(), 1.2f));
            CreatureHull hull;
            hull.mCenter = center;
            hull.mVolume = 8.f * he.x() * he.y() * he.z();
            hull.mMinThickness = std::min({ he.x(), he.y(), he.z() });
            hull.mVertices.reserve(8);
            for (int sx : { -1, 1 })
                for (int sy : { -1, 1 })
                    for (int sz : { -1, 1 })
                        hull.mVertices.emplace_back(center.x() + sx * he.x(), center.y() + sy * he.y(), center.z() + sz * he.z());
            return hull;
        }

        // Compute volume, center of mass and collision vertices from the same
        // bounded hull. Reducing the vertex list afterwards changes inertia
        // and can discard the tip or sole supporting a limb.
        CreatureHull computeConvexHull(const std::vector<osg::Vec3f>& rawPoints,
            float minThickness = sMinHullThickness, bool membrane = false)
        {
            if (rawPoints.empty())
                return {};

            auto pts = rawPoints;
            // Ensure minimum thickness along thin axes (wings, shields, flat shells) so GJK/EPA is rock solid.
            osg::Vec3f mean(0, 0, 0);
            for (const auto& p : pts)
                mean += p;
            mean /= static_cast<float>(pts.size());
            const auto axes = creaturePrincipalAxes(pts, mean);
            if (membrane)
            {
                // Both faces need thickness along the full span, including
                // the trailing edge where the two spars meet.
                const auto offset = axes[2] * (.5f * minThickness);
                const std::size_t count = pts.size();
                pts.reserve(2 * count);
                for (std::size_t i = 0; i < count; ++i)
                {
                    pts.push_back(pts[i] - offset);
                    pts[i] += offset;
                }
            }
            std::array<float, 3> minP = { 1e30f, 1e30f, 1e30f };
            std::array<float, 3> maxP = { -1e30f, -1e30f, -1e30f };
            for (const auto& p : pts)
            {
                const osg::Vec3f d = p - mean;
                for (int a = 0; a < 3; ++a)
                {
                    const float proj = d * axes[a];
                    minP[a] = std::min(minP[a], proj);
                    maxP[a] = std::max(maxP[a], proj);
                }
            }
            std::array<float, 3> extents = { maxP[0] - minP[0], maxP[1] - minP[1], maxP[2] - minP[2] };
            for (int a = 0; a < 3; ++a)
            {
                if (extents[a] < minThickness)
                {
                    const float pad = 0.5f * (minThickness - extents[a]);
                    const std::size_t origCount = pts.size();
                    pts.reserve(origCount + 16);
                    // Pad extreme points along the other two axes so the hull becomes a clean thick plate.
                    const osg::Vec3f offset = axes[a] * pad;
                    for (std::size_t k = 0; k < origCount; k += std::max<std::size_t>(1, origCount / 24))
                    {
                        pts.push_back(pts[k] + offset);
                        pts.push_back(pts[k] - offset);
                    }
                    extents[a] = minThickness;
                }
            }

            JPH::ConvexHullBuilder::Positions positions;
            positions.reserve(pts.size());
            for (const auto& p : pts)
                positions.push_back(Misc::Convert::toJolt<JPH::Vec3>(p));
            JPH::ConvexHullBuilder builder(positions);
            const char* error = nullptr;
            const auto result = builder.Initialize(sMaxHullVertices, .01f, error);
            if (result == JPH::ConvexHullBuilder::EResult::Success
                || result == JPH::ConvexHullBuilder::EResult::MaxVerticesReached)
            {
                JPH::Vec3 center;
                CreatureHull hull;
                builder.GetCenterOfMassAndVolume(center, hull.mVolume);
                if (std::isfinite(hull.mVolume) && hull.mVolume >= 1e-3f)
                {
                    hull.mCenter = Misc::Convert::toOsg(center);
                    hull.mMinThickness = std::max(.5f * std::min({ extents[0], extents[1], extents[2] }), .8f);
                    std::vector<bool> used(positions.size());
                    hull.mVertices.reserve(builder.GetNumVerticesUsed());
                    for (const auto* face : builder.GetFaces())
                    {
                        const auto* edge = face->mFirstEdge;
                        do
                        {
                            const int index = edge->mStartIdx;
                            if (!used[index])
                            {
                                hull.mVertices.push_back(pts[index]);
                                used[index] = true;
                            }
                            edge = edge->mNextEdge;
                        } while (edge != face->mFirstEdge);
                    }
                    return hull;
                }
            }

            // Nearly collinear bones still need a solid shape. Keep the
            // bounding box in the principal frame in which it was measured.
            auto center = mean;
            for (unsigned i = 0; i < 3; ++i)
                center += axes[i] * (.5f * (minP[i] + maxP[i]));
            auto box = makeFallbackBoxHull({}, osg::Vec3f(extents[0], extents[1], extents[2]) * .5f);
            box.mCenter = center;
            for (auto& vertex : box.mVertices)
                vertex = center + axes[0] * vertex.x() + axes[1] * vertex.y() + axes[2] * vertex.z();
            return box;
        }

        // Fast 2-means spatial bisection seeded along principal axis.
        bool splitTwoMeans(const std::vector<osg::Vec3f>& pts, std::vector<osg::Vec3f>& outA, std::vector<osg::Vec3f>& outB)
        {
            if (pts.size() < 16)
                return false;
            osg::Vec3f mean(0, 0, 0);
            for (const auto& p : pts)
                mean += p;
            mean /= static_cast<float>(pts.size());
            const auto axes = creaturePrincipalAxes(pts, mean);
            float minP = 1e30f, maxP = -1e30f;
            osg::Vec3f cA = mean, cB = mean;
            for (const auto& p : pts)
            {
                const float proj = (p - mean) * axes[0];
                if (proj < minP) { minP = proj; cA = p; }
                if (proj > maxP) { maxP = proj; cB = p; }
            }
            if ((cB - cA).length2() < 4.f)
                return false;

            std::vector<uint8_t> assign(pts.size(), 0);
            for (int iter = 0; iter < 8; ++iter)
            {
                osg::Vec3f sumA(0, 0, 0), sumB(0, 0, 0);
                std::size_t nA = 0, nB = 0;
                for (std::size_t i = 0; i < pts.size(); ++i)
                {
                    if ((pts[i] - cA).length2() <= (pts[i] - cB).length2())
                    {
                        assign[i] = 0;
                        sumA += pts[i];
                        ++nA;
                    }
                    else
                    {
                        assign[i] = 1;
                        sumB += pts[i];
                        ++nB;
                    }
                }
                if (nA < 6 || nB < 6)
                    return false;
                cA = sumA / static_cast<float>(nA);
                cB = sumB / static_cast<float>(nB);
            }
            outA.clear();
            outB.clear();
            outA.reserve(pts.size() / 2);
            outB.reserve(pts.size() / 2);
            for (std::size_t i = 0; i < pts.size(); ++i)
                (assign[i] == 0 ? outA : outB).push_back(pts[i]);
            return outA.size() >= 6 && outB.size() >= 6;
        }

        using LocalGroup = CreatureHullFit::Group;

        struct PartBounds
        {
            osg::BoundingBoxf mBounds;
            std::size_t mPointCount = 0;
            std::size_t mGroupCount = 0;

            void add(const LocalGroup& group)
            {
                for (const auto& p : group.mPoints)
                    mBounds.expandBy(p);
                mPointCount += group.mPoints.size();
                ++mGroupCount;
            }

            float diagonal() const
            {
                return mPointCount >= 4 ? (mBounds._max - mBounds._min).length() : 0.f;
            }
        };

        struct RigidTriangles
        {
            LocalGroup* mGroup = nullptr;
            void operator()(unsigned a, unsigned b, unsigned c)
            {
                if (std::max({ a, b, c }) < mGroup->mPoints.size())
                    mGroup->mTriangles.push_back({ a, b, c });
            }
        };

        std::vector<osg::Vec3f> removeIsolatedOutliers(const std::vector<osg::Vec3f>& pts)
        {
            if (pts.size() < 20)
                return pts;
            std::vector<float> xs, ys, zs;
            xs.reserve(pts.size()); ys.reserve(pts.size()); zs.reserve(pts.size());
            for (const auto& p : pts) { xs.push_back(p.x()); ys.push_back(p.y()); zs.push_back(p.z()); }
            auto med = [](std::vector<float>& v) {
                std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
                return v[v.size() / 2];
            };
            const osg::Vec3f median(med(xs), med(ys), med(zs));
            std::vector<float> dists;
            dists.reserve(pts.size());
            for (const auto& p : pts)
                dists.push_back((p - median).length());
            std::vector<float> sortedD = dists;
            std::nth_element(sortedD.begin(), sortedD.begin() + (sortedD.size() * 9) / 10, sortedD.end());
            const float p90 = std::max(sortedD[(sortedD.size() * 9) / 10], 2.f);
            const float thresh = p90 * 4.0f;
            const float neighSq = (p90 * 0.5f) * (p90 * 0.5f);
            if (std::none_of(dists.begin(), dists.end(), [thresh](float d) { return d > thresh; }))
                return pts;
            using Cell = std::tuple<int, int, int>;
            const float invCell = 1.f / std::sqrt(neighSq);
            const auto cellOf = [invCell](const osg::Vec3f& p) {
                return Cell(static_cast<int>(std::floor(p.x() * invCell)),
                    static_cast<int>(std::floor(p.y() * invCell)),
                    static_cast<int>(std::floor(p.z() * invCell)));
            };
            std::map<Cell, std::vector<std::size_t>> buckets;
            for (std::size_t i = 0; i < pts.size(); ++i)
                buckets[cellOf(pts[i])].push_back(i);
            std::vector<osg::Vec3f> clean;
            clean.reserve(pts.size());
            for (std::size_t i = 0; i < pts.size(); ++i)
            {
                if (dists[i] <= thresh)
                {
                    clean.push_back(pts[i]);
                    continue;
                }
                int neighbors = 0;
                const auto [cx, cy, cz] = cellOf(pts[i]);
                for (int x = -1; x <= 1 && neighbors < 2; ++x)
                    for (int y = -1; y <= 1 && neighbors < 2; ++y)
                        for (int z = -1; z <= 1 && neighbors < 2; ++z)
                            if (const auto bucket = buckets.find(Cell(cx + x, cy + y, cz + z)); bucket != buckets.end())
                                for (const auto j : bucket->second)
                                    if (i != j && (pts[i] - pts[j]).length2() <= neighSq && ++neighbors >= 2)
                                        break;
                if (neighbors >= 2)
                    clean.push_back(pts[i]);
            }
            return clean.size() >= 8 ? clean : pts;
        }

        // A second hull multiplies narrowphase work. Reserve compounds for
        // pronounced concavity, while retaining the finer aquatic tentacles:
        // bridging their gaps can interlock adjacent chains on land.
        std::vector<CreatureHull> buildPartHulls(
            const std::vector<LocalGroup>& groups, float fallbackRadius, float minThickness, bool simplifyCompounds)
        {
            std::vector<osg::Vec3f> allPts;
            std::size_t totalCount = 0;
            for (const auto& g : groups)
                totalCount += g.mPoints.size();
            allPts.reserve(totalCount);
            for (const auto& g : groups)
                allPts.insert(allPts.end(), g.mPoints.begin(), g.mPoints.end());

            if (allPts.size() < 4)
            {
                const float r = std::clamp(fallbackRadius, 1.5f, 5.f);
                return { makeFallbackBoxHull(osg::Vec3f(0, 0, 0), osg::Vec3f(r, r, r)) };
            }

            // The empty space between two spars is filled by the membrane.
            // A point clustering pass can split this very skin into two
            // disconnected shapes. Keep a single thin shell per wing link,
            // including the shared edges, also when the wing is animated.
            if (std::ranges::any_of(groups, &LocalGroup::mMembrane))
            {
                std::sort(allPts.begin(), allPts.end());
                allPts.erase(std::unique(allPts.begin(), allPts.end()), allPts.end());
                return { computeConvexHull(allPts, minThickness, true) };
            }

            allPts = removeIsolatedOutliers(allPts);
            CreatureHull single = computeConvexHull(allPts, minThickness);
            if (allPts.size() < 24 || single.mVolume < 64.f)
                return { std::move(single) };

            float bestRatio = 1.0f;
            std::vector<CreatureHull> bestSplit;

            auto consider = [&](std::vector<CreatureHull>&& candidate, float maxAcceptRatio) {
                if (candidate.size() < 2 || candidate.size() > 4)
                    return;
                float volSum = 0.f;
                for (const auto& h : candidate)
                    volSum += h.mVolume;
                const float ratio = volSum / std::max(single.mVolume, 1.f);
                if (ratio < maxAcceptRatio && ratio < bestRatio)
                {
                    if (candidate.size() == 2 && std::ranges::any_of(groups, [&](const LocalGroup& group) {
                            return candidate[0].missesConnectingTriangle(
                                candidate[1], group.mPoints, group.mTriangles, minThickness);
                        }))
                        return;
                    bestRatio = ratio;
                    bestSplit = std::move(candidate);
                }
            };

            // Armor on two different pivots can turn into a single
            // convex bridge across both shoulders and trap a forearm
            // against the chest. Keep each rigid attachment together
            // across all its materials, both at rest and when refitting.
            if (groups.size() >= 3
                && std::any_of(groups.begin(), groups.end(), [](const auto& g) { return g.mMaterialGroup; })
                && std::any_of(groups.begin(), groups.end(), [](const auto& g) { return g.mSkinned; }))
            {
                std::map<std::string_view, std::vector<osg::Vec3f>> sections;
                for (const auto& group : groups)
                {
                    auto& section = sections[group.mMaterialGroup ? group.mPivot : std::string_view{}];
                    section.insert(section.end(), group.mPoints.begin(), group.mPoints.end());
                }
                if (sections.size() >= 3 && sections.size() <= 4
                    && std::all_of(sections.begin(), sections.end(),
                        [](const auto& entry) { return entry.second.size() >= 4; }))
                {
                    std::vector<CreatureHull> hulls;
                    for (const auto& [pivot, points] : sections)
                        hulls.push_back(computeConvexHull(points, minThickness));
                    consider(std::move(hulls), .82f);
                }
            }

            // Candidate A: Natural sub-group split (distinct merged sub-bones / rigid attachments).
            if (groups.size() >= 2)
            {
                std::vector<std::vector<osg::Vec3f>> clusters;
                std::vector<osg::Vec3f> centroids;
                std::vector<osg::Vec3f> leftover;
                for (const auto& g : groups)
                {
                    if (g.mPoints.size() >= 8)
                    {
                        osg::Vec3f c(0, 0, 0);
                        for (const auto& p : g.mPoints) c += p;
                        c /= static_cast<float>(g.mPoints.size());
                        clusters.push_back(g.mPoints);
                        centroids.push_back(c);
                    }
                    else
                        leftover.insert(leftover.end(), g.mPoints.begin(), g.mPoints.end());
                }
                if (!leftover.empty() && !clusters.empty())
                {
                    osg::Vec3f lc(0, 0, 0);
                    for (const auto& p : leftover) lc += p;
                    lc /= static_cast<float>(leftover.size());
                    std::size_t nearest = 0;
                    float bestD = std::numeric_limits<float>::infinity();
                    for (std::size_t i = 0; i < centroids.size(); ++i)
                    {
                        const float d = (centroids[i] - lc).length2();
                        if (d < bestD) { bestD = d; nearest = i; }
                    }
                    clusters[nearest].insert(clusters[nearest].end(), leftover.begin(), leftover.end());
                }
                while (clusters.size() > 2)
                {
                    std::size_t bi = 0, bj = 1;
                    float bestD = std::numeric_limits<float>::infinity();
                    for (std::size_t i = 0; i < clusters.size(); ++i)
                        for (std::size_t j = i + 1; j < clusters.size(); ++j)
                        {
                            const float d = (centroids[i] - centroids[j]).length2();
                            if (d < bestD) { bestD = d; bi = i; bj = j; }
                        }
                    clusters[bi].insert(clusters[bi].end(), clusters[bj].begin(), clusters[bj].end());
                    osg::Vec3f c(0, 0, 0);
                    for (const auto& p : clusters[bi]) c += p;
                    centroids[bi] = c / static_cast<float>(clusters[bi].size());
                    clusters.erase(clusters.begin() + static_cast<std::ptrdiff_t>(bj));
                    centroids.erase(centroids.begin() + static_cast<std::ptrdiff_t>(bj));
                }
                if (clusters.size() >= 2)
                {
                    std::vector<CreatureHull> hulls;
                    hulls.reserve(clusters.size());
                    for (const auto& cl : clusters)
                        hulls.push_back(computeConvexHull(cl, minThickness));
                    consider(std::move(hulls), simplifyCompounds ? 0.58f : 0.70f);
                }
            }

            // Candidate B: Core + Protrusion lobes (horned/antlered skulls, winged forearms, snouts).
            {
                std::vector<float> xs, ys, zs;
                xs.reserve(allPts.size()); ys.reserve(allPts.size()); zs.reserve(allPts.size());
                for (const auto& p : allPts) { xs.push_back(p.x()); ys.push_back(p.y()); zs.push_back(p.z()); }
                auto med = [](std::vector<float>& v) {
                    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
                    return v[v.size() / 2];
                };
                const osg::Vec3f median(med(xs), med(ys), med(zs));
                std::vector<float> dists;
                dists.reserve(allPts.size());
                float maxD = 0.f;
                for (const auto& p : allPts)
                {
                    const float d = (p - median).length();
                    dists.push_back(d);
                    maxD = std::max(maxD, d);
                }
                std::vector<float> sortedD = dists;
                std::nth_element(sortedD.begin(), sortedD.begin() + (sortedD.size() * 60) / 100, sortedD.end());
                const float r60 = std::max(sortedD[(sortedD.size() * 60) / 100], 2.f);
                if (maxD > 1.48f * r60)
                {
                    std::vector<osg::Vec3f> corePts, extPts;
                    corePts.reserve(allPts.size());
                    extPts.reserve(allPts.size() / 2);
                    for (std::size_t i = 0; i < allPts.size(); ++i)
                    {
                        if (dists[i] <= 1.12f * r60)
                            corePts.push_back(allPts[i]);
                        if (dists[i] > 1.00f * r60)
                            extPts.push_back(allPts[i]);
                    }
                    if (corePts.size() >= 8 && extPts.size() >= 8)
                    {
                        CreatureHull coreHull = computeConvexHull(corePts, minThickness);
                        CreatureHull extHull = computeConvexHull(extPts, minThickness);
                        std::vector<CreatureHull> twoHulls;
                        twoHulls.push_back(std::move(coreHull));
                        twoHulls.push_back(std::move(extHull));
                        consider(std::move(twoHulls), simplifyCompounds ? 0.58f : 0.72f);
                    }
                }
            }

            // Candidate C: Single 2-means spatial bisection (L-shapes, V-shapes, horns, snouts, bent wings).
            // Cap at 2 child hulls per part so nearly-convex limbs remain single convex hulls
            // instead of heavy compound shapes on triangle-mesh floors.
            {
                std::vector<osg::Vec3f> aPts, bPts;
                if (splitTwoMeans(allPts, aPts, bPts))
                {
                    CreatureHull hA = computeConvexHull(aPts, minThickness);
                    CreatureHull hB = computeConvexHull(bPts, minThickness);
                    const float ratio = simplifyCompounds ? 0.58f : 0.72f;
                    if (hA.mVolume + hB.mVolume < ratio * single.mVolume)
                    {
                        std::vector<CreatureHull> hulls;
                        hulls.push_back(std::move(hA));
                        hulls.push_back(std::move(hB));
                        consider(std::move(hulls), ratio);
                    }
                }
            }

            // The empty seat inside a rigid frame must remain available to
            // the attached actor. Try cutting the actual mesh at planes in
            // the bone's local space. Include crossing edges on both sides
            // so that splitting a long triangle cannot create a hole.
            if (allPts.size() >= 80 && groups.size() > 1
                && std::all_of(groups.begin(), groups.end(), [](const auto& g) { return !g.mTriangles.empty(); }))
            {
                osg::BoundingBoxf bounds;
                for (const auto& p : allPts)
                    bounds.expandBy(p);
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    for (float t : { 1.f / 3.f, .5f, 2.f / 3.f })
                    {
                        const float plane = std::lerp(bounds._min[axis], bounds._max[axis], t);
                        std::array<std::vector<osg::Vec3f>, 2> spans;
                        for (const auto& group : groups)
                        {
                            for (const auto& p : group.mPoints)
                                spans[p[axis] > plane].push_back(p);
                            for (const auto& triangle : group.mTriangles)
                            {
                                const auto* a = &group.mPoints[triangle.back()];
                                for (const auto index : triangle)
                                {
                                    const auto* b = &group.mPoints[index];
                                    if (((*a)[axis] > plane) != ((*b)[axis] > plane))
                                    {
                                        const auto p = *a + (*b - *a)
                                            * ((plane - (*a)[axis]) / ((*b)[axis] - (*a)[axis]));
                                        spans[0].push_back(p);
                                        spans[1].push_back(p);
                                    }
                                    a = b;
                                }
                            }
                        }
                        if (spans[0].size() < 8 || spans[1].size() < 8)
                            continue;
                        consider({ computeConvexHull(spans[0], minThickness),
                                     computeConvexHull(spans[1], minThickness) },
                            .82f);
                    }
                }
            }

            if (!bestSplit.empty())
                return bestSplit;
            return { std::move(single) };
        }

        // Extracts bind-pose bone hierarchy and all visible vertices (skinned + rigid) from an OSG template.
        struct TemplateData
        {
            struct BoneNode
            {
                std::string mOriginalName;
                std::string mParentLower;
                osg::Matrixf mBindWorld;
                osg::Matrixf mBindLocal;
                std::vector<LocalGroup> mModelGroups; // vertices in model space!
                bool mHasChildTransform = false;
                bool mHasDirectDrawable = false;
                bool mHasInlineController = false;
                bool mInfluencesSkin = false;
                bool mDuplicateName = false;
            };
            std::map<std::string, BoneNode, std::less<>> mBones;
            struct Attachment
            {
                std::string mName, mParent;
                osg::Matrixf mLocal;
                bool mCarriesMesh = false;
            };
            std::map<std::string, Attachment, std::less<>> mAttachments;
            std::vector<std::string> mOrder; // lowercased names in DFS preorder
            std::set<std::string, std::less<>> mSkinBones; // lowercased
            std::set<std::string, std::less<>> mAnimatedPivots;
            std::map<std::string, std::set<osg::Vec3f>, std::less<>> mWingEdges, mWingSupports;
            std::map<std::string, std::vector<LocalGroup>, std::less<>> mMaterialSurfaces;
            bool mSharedHem = false;
        };

        // A triangle spanning two moving links needs support at both ends.
        // Include its opposite corners in each wing hull. The root may join
        // the torso, which should not acquire a wing-sized collision shape.
        struct WingEdges
        {
            struct Corner
            {
                const osg::Vec3f* point = nullptr;
                std::set<osg::Vec3f>* neighbours = nullptr;
            };
            std::vector<Corner> corners;

            void operator()(unsigned a, unsigned b, unsigned c)
            {
                if (std::max({ a, b, c }) >= corners.size())
                    return;
                const auto edge = [&](unsigned i, unsigned j) {
                    const auto& from = corners[i];
                    const auto& to = corners[j];
                    if (from.neighbours == to.neighbours || !from.point || !to.point)
                        return;
                    if (from.neighbours)
                        from.neighbours->insert(*to.point);
                    if (to.neighbours)
                        to.neighbours->insert(*from.point);
                };
                edge(a, b);
                edge(b, c);
                edge(c, a);
            }
        };

        void collectWingEdges(const SceneUtil::RigGeometry& mesh, TemplateData& data,
            std::span<const SceneUtil::RigGeometry::BoneVertex> skin)
        {
            const auto geometry = mesh.getSourceGeometry();
            if (!geometry || !geometry->getVertexArray())
                return;
            const auto count = geometry->getVertexArray()->getNumElements();
            if (count < 3 || count > 65535)
                return;
            osg::TriangleIndexFunctor<WingEdges> edges;
            edges.corners.resize(count);
            for (const auto& vertex : skin)
            {
                if (vertex.mIndex >= count || !isFiniteVec(vertex.mPosition))
                    continue;
                auto& corner = edges.corners[vertex.mIndex];
                corner.point = &vertex.mPosition;
                const auto lower = Misc::StringUtils::lowerCase(vertex.mBoneName);
                if (containsAny(lower, { "wing" }))
                    corner.neighbours = &data.mWingEdges[lower];
            }
            geometry->accept(edges);
        }

        bool hasSharedHem(const SceneUtil::RigGeometry& mesh, const TemplateData& data,
            std::span<const SceneUtil::RigGeometry::BoneVertex> skin, std::string_view left, std::string_view right)
        {
            const auto geometry = mesh.getSourceGeometry();
            if (!geometry || !geometry->getVertexArray())
                return false;
            const auto count = geometry->getVertexArray()->getNumElements();
            if (count < 3 || count > 65535)
                return false;
            const auto& l = data.mBones.find(left)->second;
            const auto& r = data.mBones.find(right)->second;
            const auto thighL = data.mBones.find(l.mParentLower);
            const auto thighR = data.mBones.find(r.mParentLower);
            if (thighL == data.mBones.end() || thighR == data.mBones.end())
                return false;
            const osg::Vec3f knees = (l.mBindWorld.getTrans() + r.mBindWorld.getTrans()) * .5f;
            const osg::Vec3f hips = (thighL->second.mBindWorld.getTrans() + thighR->second.mBindWorld.getTrans()) * .5f;
            // Some digitigrade skeletons label the link just below the
            // pelvis "Calf". Follow the whole leg and never count the
            // connection across the groin as a skirt (e.g. the Vermai).
            const auto foot = [&](std::string_view calf) {
                std::string name(calf.substr(0, calf.size() - 4));
                if (const auto it = data.mBones.find(name + "foot"); it != data.mBones.end())
                    return osg::Vec3f(it->second.mBindWorld.getTrans());
                return osg::Vec3f(knees + (knees - hips));
            };
            auto down = (foot(left) + foot(right)) * .5f - hips;
            const float length = down.normalize();
            if (length < .1f)
                return false;
            const auto section = hips + down * std::max(.5f * length, (knees - hips) * down);
            LocalGroup group;
            group.mPoints.resize(count, hips);
            std::vector<unsigned char> sides(count);
            for (const auto& v : skin)
            {
                if (v.mIndex >= count)
                    return false;
                group.mPoints[v.mIndex] = v.mPosition;
                if (Misc::StringUtils::ciEqual(v.mBoneName, left))
                    sides[v.mIndex] = 1;
                else if (Misc::StringUtils::ciEqual(v.mBoneName, right))
                    sides[v.mIndex] = 2;
            }
            osg::TriangleIndexFunctor<RigidTriangles> triangles;
            triangles.mGroup = &group;
            geometry->accept(triangles);
            MWRender::CutIslands islands(group.mPoints, group.mTriangles);
            return islands.joinsShins(group.mPoints, section, down, sides);
        }

        class TemplateExtractor : public osg::NodeVisitor
        {
        public:
            explicit TemplateExtractor(const MWRender::Animation& animation)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , mAnimation(animation)
            {
                setNodeMaskOverride(~0u);
            }

            void extract(const osg::Node* root)
            {
                if (!root)
                    return;
                mCurModel.makeIdentity();
                mCurBone.clear();
                const_cast<osg::Node*>(root)->accept(*this);

                // Now resolve all skinned RigGeometries with complete bind-pose bone lookup.
                const std::function<std::optional<osg::Matrixf>(std::string_view)> boneWorld
                    = [&](std::string_view name) -> std::optional<osg::Matrixf> {
                    const std::string lower = Misc::StringUtils::lowerCase(name);
                    if (const auto it = mData.mBones.find(lower); it != mData.mBones.end())
                    {
                        it->second.mInfluencesSkin = true;
                        return it->second.mBindWorld;
                    }
                    if (const auto it = mData.mAttachments.find(lower); it != mData.mAttachments.end())
                        it->second.mCarriesMesh = true;
                    return std::nullopt;
                };
                const bool winged = std::ranges::any_of(mData.mBones,
                    [](const auto& bone) { return containsAny(bone.first, { "wing" }); });
                for (const auto& [rig, path] : mRigGeoms)
                {
                    std::vector<SceneUtil::RigGeometry::BoneVertex> contributions;
                    const auto domVerts = rig->collectDominantBoneVertices(path, boneWorld,
                        winged ? &contributions : nullptr);
                    std::map<std::string, std::vector<osg::Vec3f>, std::less<>> byBone;
                    for (const auto& dv : domVerts)
                    {
                        const std::string lower = Misc::StringUtils::lowerCase(dv.mBoneName);
                        if (mData.mBones.contains(lower))
                        {
                            mData.mSkinBones.insert(lower);
                            byBone[lower].push_back(dv.mPosition);
                        }
                    }
                    if (winged && std::ranges::any_of(byBone,
                            [](const auto& g) { return containsAny(g.first, { "wing" }); }))
                    {
                        collectWingEdges(*rig, mData, domVerts);
                        // Skinning blends the results of different inverse bind
                        // matrices. The two endpoints can be far from their
                        // average even when neighbouring fingers barely move.
                        // Keep significant contributions on their own links.
                        // Tiny weights would extend a finger across the wing.
                        for (const auto& point : contributions)
                        {
                            if (point.mWeight < .25f)
                                continue;
                            const auto lower = Misc::StringUtils::lowerCase(point.mBoneName);
                            if (containsAny(lower, { "wing" }))
                                mData.mWingSupports[lower].insert(point.mPosition);
                        }
                    }
                    if (!mData.mSharedHem)
                    {
                        std::string_view left, right;
                        for (const auto& [name, points] : byBone)
                        {
                            if (name.ends_with(" l calf"))
                                left = name;
                            else if (name.ends_with(" r calf"))
                                right = name;
                        }
                        if (!left.empty() && !right.empty())
                            mData.mSharedHem = hasSharedHem(*rig, mData, domVerts, left, right);
                    }
                    for (auto& [lower, pts] : byBone)
                    {
                        if (!pts.empty())
                            mData.mBones[lower].mModelGroups.push_back({ lower, true, std::move(pts), {} });
                    }
                }
            }

            void apply(osg::Node& node) override
            {
                if (std::string_view(node.libraryName()) == "osgParticle")
                    return;
                if (dynamic_cast<osg::LightSource*>(&node) != nullptr)
                    return;
                if (!isMaterialGroup(node.getName()) && isIgnoredNodeName(node.getName()))
                    return;
                const bool prevHidden = mHidden;
                if (isHiddenMask(node.getNodeMask()))
                    mHidden = true;
                traverse(node);
                mHidden = prevHidden;
            }

            void apply(osg::Transform& transform) override
            {
                const bool materialGroup = isMaterialGroup(transform.getName());
                if (!materialGroup && isIgnoredNodeName(transform.getName()))
                {
                    if (const auto* node = dynamic_cast<const osg::MatrixTransform*>(&transform))
                    {
                        const auto name = Misc::StringUtils::lowerCase(node->getName());
                        const bool permanent = node->getNumChildren() > 0
                            && (name.starts_with("weapon bone") || name.starts_with("shield bone")
                                || name.starts_with("scabbard") || name.starts_with("quiver"));
                        mData.mAttachments.try_emplace(name,
                            TemplateData::Attachment{ node->getName(), mCurBone, node->getMatrix(), permanent });
                    }
                    return;
                }

                const osg::Matrixf prevModel = mCurModel;
                const std::string prevBone = mCurBone;
                const std::string prevPivot = mCurPivot;
                const bool prevHidden = mHidden;
                if (isHiddenMask(transform.getNodeMask()))
                    mHidden = true;

                osg::Matrix localMat;
                if (auto* mt = dynamic_cast<osg::MatrixTransform*>(&transform))
                    localMat = mt->getMatrix();
                else
                    transform.computeLocalToWorldMatrix(localMat, this);
                mCurModel = osg::Matrixf(localMat) * prevModel;

                if (!materialGroup && !transform.getName().empty())
                {
                    if (!prevBone.empty())
                        mData.mBones[prevBone].mHasChildTransform = true;
                    const std::string baseLower = Misc::StringUtils::lowerCase(transform.getName());
                    std::string lower = baseLower;
                    const bool duplicate = mData.mBones.contains(lower);
                    if (duplicate)
                    {
                        unsigned suffix = 2;
                        do
                        {
                            lower = baseLower + "#" + std::to_string(suffix++);
                        } while (mData.mBones.contains(lower));
                    }
                    auto [it, _] = mData.mBones.emplace(lower, TemplateData::BoneNode{
                        transform.getName(), prevBone, mCurModel, osg::Matrixf(localMat), {} });
                    it->second.mDuplicateName = duplicate;
                    mData.mOrder.push_back(lower);
                    if (transform.getUpdateCallback() != nullptr)
                        it->second.mHasInlineController = true;
                    mCurBone = lower;
                    // Mesh holder names can repeat under different limbs. Track
                    // the animated pivot on this occurrence's path. Visibility
                    // keys on alternative meshes do not define joints.
                    bool animated = !duplicate && mAnimation.hasBoneController(transform.getName());
                    for (auto* cb = transform.getUpdateCallback(); cb && !animated; cb = cb->getNestedCallback())
                        animated = dynamic_cast<NifOsg::KeyframeController*>(cb) != nullptr;
                    if (animated && !duplicate)
                    {
                        mCurPivot = lower;
                        mData.mAnimatedPivots.insert(lower);
                    }
                }

                traverse(transform);
                mCurModel = prevModel;
                mCurBone = prevBone;
                mCurPivot = prevPivot;
                mHidden = prevHidden;
            }

            void apply(osg::Drawable& drawable) override
            {
                if (mHidden || isHiddenMask(drawable.getNodeMask()))
                    return;
                if (std::string_view(drawable.libraryName()) == "osgParticle")
                    return;
                if (isIgnoredNodeName(drawable.getName()))
                    return;

                if (auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(&drawable))
                {
                    mRigGeoms.emplace_back(rig, getNodePath());
                    return;
                }
                const osg::Geometry* geom = dynamic_cast<const osg::Geometry*>(&drawable);
                osg::ref_ptr<osg::Geometry> morphSource;
                if (!geom)
                {
                    if (auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable))
                    {
                        morphSource = morph->getSourceGeometry();
                        geom = morphSource.get();
                    }
                }
                if (geom)
                {
                    if (mCurBone.empty())
                        return;
                    const auto* verts = dynamic_cast<const osg::Vec3Array*>(geom->getVertexArray());
                    if (!verts || verts->empty())
                        return;
                    std::vector<osg::Vec3f> modelPts;
                    modelPts.reserve(verts->size());
                    for (const auto& v : *verts)
                    {
                        const osg::Vec3f p = v * mCurModel;
                        if (isFiniteVec(p))
                            modelPts.push_back(p);
                    }
                    if (!modelPts.empty())
                    {
                        std::string src = drawable.getName().empty() ? mCurBone : Misc::StringUtils::lowerCase(drawable.getName());
                        // Skip rigid held weapon/club/spear/log props baked into creature hand bones
                        // (e.g. Cave Troll's flora_bc_log_01 club or giant hammers) so they never turn
                        // forearms into giant floor-propping boxes.
                        const bool inHandOrWeapon = containsAny(mCurBone, { "hand", "weapon", "finger", "wrist", "forearm", "shield" });
                        const bool isWeaponMesh = containsAny(src, { "weapon", "club", "hammer", "spear", "sword", "axe", "mace", "staff", "bow", "shield", "halberd", "dagger", "flora_", "_log_" });
                        if (inHandOrWeapon && isWeaponMesh)
                            return;
                        mData.mBones[mCurBone].mHasDirectDrawable = true;
                        const bool grouped = std::any_of(getNodePath().begin(), getNodePath().end(),
                            [](const auto* node) { return isMaterialGroup(node->getName()); });
                        auto& groups = grouped ? mData.mMaterialSurfaces[mCurBone] : mData.mBones[mCurBone].mModelGroups;
                        auto& group = groups.emplace_back(
                            LocalGroup{ mCurBone, false, std::move(modelPts), {}, mCurPivot, grouped });
                        if (verts->size() == group.mPoints.size())
                        {
                            osg::TriangleIndexFunctor<RigidTriangles> triangles;
                            triangles.mGroup = &group;
                            geom->accept(triangles);
                        }
                    }
                }
            }

            TemplateData mData;

        private:
            static bool isHiddenMask(osg::Node::NodeMask mask)
            {
                const unsigned hiddenMask = NifOsg::Loader::getHiddenNodeMask();
                return mask == 0 || (hiddenMask != 0 && mask == hiddenMask);
            }

            osg::Matrixf mCurModel;
            const MWRender::Animation& mAnimation;
            std::string mCurBone;
            std::string mCurPivot;
            bool mHidden = false;
            std::vector<std::pair<const SceneUtil::RigGeometry*, osg::NodePath>> mRigGeoms;
        };

        std::string resolveTemplateHumanoidBone(const TemplateData& data, std::string_view canonical)
        {
            for (const auto& candidate : humanoidBoneCandidates(canonical))
            {
                const std::string lower = Misc::StringUtils::lowerCase(candidate);
                if (data.mBones.contains(lower))
                    return lower;
            }
            return {};
        }

        // A quadruped can curl up with its feet opposite its head. Equally,
        // a humanoid can tuck both knees against its chest. Neither pose
        // changes which cuts the skeleton and the mesh support.
        CreatureRig::HumanoidDimensions measureHumanoid(
            const TemplateData& data, const std::set<std::string, std::less<>>& liveBones)
        {
            const auto bonePos = [&](std::string_view canonical) -> std::optional<osg::Vec3f> {
                const auto resolved = resolveTemplateHumanoidBone(data, canonical);
                if (resolved.empty() || !liveBones.contains(resolved))
                    return std::nullopt;
                return data.mBones.at(resolved).mBindWorld.getTrans();
            };
            const auto pelvis = bonePos("Bip01 Pelvis");
            const auto spine1 = bonePos("Bip01 Spine1");
            const auto neck = bonePos("Bip01 Neck");
            const auto head = bonePos("Bip01 Head");
            const auto lUpper = bonePos("Bip01 L UpperArm");
            const auto rUpper = bonePos("Bip01 R UpperArm");
            const auto lForearm = bonePos("Bip01 L Forearm");
            const auto rForearm = bonePos("Bip01 R Forearm");
            const auto lHand = bonePos("Bip01 L Hand");
            const auto rHand = bonePos("Bip01 R Hand");
            const auto lThigh = bonePos("Bip01 L Thigh");
            const auto rThigh = bonePos("Bip01 R Thigh");
            const auto lCalf = bonePos("Bip01 L Calf");
            const auto rCalf = bonePos("Bip01 R Calf");
            const auto lFoot = bonePos("Bip01 L Foot");
            const auto rFoot = bonePos("Bip01 R Foot");
            if (!pelvis || !spine1 || !neck || !head || !lUpper || !rUpper || !lForearm || !rForearm
                || !lHand || !rHand || !lThigh || !rThigh || !lCalf || !rCalf || !lFoot || !rFoot)
                return {};

            const osg::Vec3f midThigh = (*lThigh + *rThigh) * 0.5f;
            const osg::Vec3f midFoot = (*lFoot + *rFoot) * 0.5f;
            const osg::Vec3f hipOrigin = ((*pelvis - midFoot).length2() < (midThigh - midFoot).length2() * 0.25f)
                ? midThigh : *pelvis;
            osg::Vec3f spine = *neck - hipOrigin;
            osg::Vec3f leg = midFoot - midThigh;
            const float spineLength = spine.normalize();
            const float legLength = leg.normalize();
            const auto shoulder = (*lUpper + *rUpper) * .5f - hipOrigin;
            if (spine.z() < .5f || shoulder.z() < .45f * spineLength || head->z() <= hipOrigin.z()
                || spine * leg > -.45f)
                return {};
            return { spineLength, legLength, (*lUpper - *rUpper).length(), (*head - midFoot).length() };
        }

        // Joint limits tuned by archetype and anatomical role.
        void assignJointLimits(CreatureArchetype archetype, const std::string& lowerBone,
            bool isWing, bool isAppendage, bool isThin, float& swing1, float& swing2, float& twist)
        {
            if (isThin || containsAny(lowerBone, { "tent", "tongue" }))
            {
                // Jellyfish/netch tentacles and whip-tails need >90 deg swing so they drape
                // completely flat instead of locking into an umbrella tripod on the floor.
                swing1 = (archetype == CreatureArchetype::Aquatic) ? 140.f : 95.f;
                swing2 = (archetype == CreatureArchetype::Aquatic) ? 140.f : 95.f;
                // Axial twist is free on flexible aquatic appendages. A hard
                // twist stop at the far end of this wide cone can rotate the
                // entire chain when a curled tentacle changes direction.
                twist = archetype == CreatureArchetype::Aquatic ? 180.f : 55.f;
                return;
            }
            if (isWing)
            {
                // A folded wing must also rotate about its long axis to
                // lay the membrane flat. A narrower twist stop can keep
                // rocking a load-bearing wing against the floor.
                swing1 = 95.f;
                swing2 = twist = 60.f;
                return;
            }
            if (archetype == CreatureArchetype::Arthropod)
            {
                if (containsAny(lowerBone, { "head", "body", "thorax", "abdomen", "carapace", "chair" }))
                { swing1 = 30.f; swing2 = 25.f; twist = 15.f; }
                else
                { swing1 = 85.f; swing2 = 85.f; twist = 40.f; }
                return;
            }
            if (archetype == CreatureArchetype::Aquatic)
            {
                if (containsAny(lowerBone, { "head", "body", "cowbody", "netch" }))
                { swing1 = 35.f; swing2 = 35.f; twist = 20.f; }
                else
                { swing1 = 95.f; swing2 = 95.f; twist = 55.f; }
                return;
            }
            if (archetype == CreatureArchetype::Flyer)
            {
                if (containsAny(lowerBone, { "tail", "rudder" }))
                { swing1 = 55.f; swing2 = 55.f; twist = 30.f; }
                else
                { swing1 = 45.f; swing2 = 40.f; twist = 25.f; }
                return;
            }
            if (archetype == CreatureArchetype::Quadruped)
            {
                if (containsAny(lowerBone, { "ponytail" }))
                { swing1 = 38.f; swing2 = 34.f; twist = 20.f; }
                else if (containsAny(lowerBone, { "tail" }))
                { swing1 = 30.f; swing2 = 26.f; twist = 16.f; }
                else if (containsAny(lowerBone, { "forearm", "lowerarm", "elbow", "calf", "shin", "knee", "lowerleg", "hock" }))
                { swing1 = 68.f; swing2 = 18.f; twist = 12.f; }
                else if (containsAny(lowerBone, { "upperarm", "shoulder", "thigh", "hip", "upperleg" }))
                {
                    swing1 = 50.f;
                    swing2 = 20.f;
                    twist = 12.f;
                }
                else if (containsAny(lowerBone, { "head", "neck", "jaw" }))
                { swing1 = 32.f; swing2 = 28.f; twist = 20.f; }
                else if (containsAny(lowerBone, { "spine", "pelvis", "torso", "chest" }))
                { swing1 = 24.f; swing2 = 22.f; twist = 12.f; }
                else
                { swing1 = 36.f; swing2 = 26.f; twist = 16.f; }
                return;
            }
            if (isAppendage || containsAny(lowerBone, { "tail", "ponytail", "antena", "antenna", "rudder" }))
            {
                swing1 = 65.f; swing2 = 65.f; twist = 35.f;
                return;
            }
            if (containsAny(lowerBone, { "forearm", "lowerarm", "elbow" }))
            { swing1 = 70.f; swing2 = 20.f; twist = 15.f; }
            else if (containsAny(lowerBone, { "calf", "shin", "knee", "lowerleg" }))
            { swing1 = 65.f; swing2 = 15.f; twist = 10.f; }
            else if (containsAny(lowerBone, { "upperarm", "clavicle", "shoulder" }))
            { swing1 = 80.f; swing2 = 80.f; twist = 40.f; }
            else if (containsAny(lowerBone, { "thigh", "hip", "upperleg" }))
            { swing1 = 65.f; swing2 = 40.f; twist = 20.f; }
            else if (containsAny(lowerBone, { "head", "jaw", "neck" }))
            { swing1 = 40.f; swing2 = 40.f; twist = 35.f; }
            else if (containsAny(lowerBone, { "spine", "pelvis", "torso", "body", "chest" }))
            { swing1 = 25.f; swing2 = 25.f; twist = 15.f; }
            else
            { swing1 = 55.f; swing2 = 45.f; twist = 25.f; }
        }

        struct WorkingPart
        {
            std::vector<LocalGroup> mModelGroups;
            bool mPinned = false;
            bool mHoldsRigid = false;
        };
        using WorkingParts = std::map<std::string, WorkingPart, std::less<>>;

        // The old whole-model size budget can fuse an entire leg
        // into a large animal. Recover independently weighted chains,
        // keeping a foot with its ankle. Do not split out an extra
        // pivot between two bodies which already share a joint.
        WorkingParts extractFoldedLimbs(const TemplateData& td, const std::set<std::string, std::less<>>& liveBones,
            float bodyDiag, WorkingParts& parts, bool aquatic)
        {
            std::set<std::string, std::less<>> intermediate;
            std::set<std::string, std::less<>> movingParents;
            for (const auto& [name, part] : parts)
            {
                auto parent = td.mBones.at(name).mParentLower;
                while (!parent.empty() && !parts.contains(parent))
                {
                    intermediate.insert(parent);
                    parent = td.mBones.at(parent).mParentLower;
                }
            }
            for (const auto& name : td.mAnimatedPivots)
                movingParents.insert(td.mBones.at(name).mParentLower);

            const float minSpan = std::max(.055f * bodyDiag, 2 * sMinHullThickness);
            // The extent of a swimmer can be dominated by its tentacles.
            // Look for separately animated arms in the skin hierarchy so
            // that a claw on a long arm cannot become a rigid part of the
            // chest. Include intermediate pivots leading to a retained claw.
            std::set<std::string, std::less<>> arms;
            if (aquatic)
            {
                const auto arm = [&](const std::string& bone) {
                    return bone.find("arm") != std::string::npos && !containsAny(bone, { "armor", "armature" })
                        && liveBones.contains(bone) && td.mSkinBones.contains(bone)
                        && td.mAnimatedPivots.contains(bone);
                };
                for (const auto& name : td.mSkinBones)
                {
                    if (!arm(name))
                        continue;
                    const auto& node = td.mBones.at(name);
                    const auto& parent = node.mParentLower;
                    if (!arm(parent))
                        continue;
                    const auto span = node.mBindWorld.getTrans() - td.mBones.at(parent).mBindWorld.getTrans();
                    if (span.length() >= 2 * sMinHullThickness)
                    {
                        arms.insert(name);
                        arms.insert(parent);
                    }
                }
                if (arms.empty())
                    return {};
            }
            WorkingParts segments;
            for (auto& [hub, part] : parts)
            {
                auto& groups = part.mModelGroups;
                if (groups.size() < (aquatic ? 2 : 3))
                    continue;
                std::map<std::string, PartBounds, std::less<>> candidates;
                for (const auto& group : groups)
                {
                    const auto& name = group.mSource;
                    if (!group.mSkinned || parts.contains(name)
                        || (aquatic ? !arms.contains(name) : intermediate.contains(name))
                        || !liveBones.contains(name) || !td.mAnimatedPivots.contains(name)
                        || containsAny(name, { "finger", "toe", "tail", "clavicle", "dummy", "nub", "hair" }))
                        continue;
                    candidates[name].add(group);
                }
                std::set<std::string, std::less<>> joints;
                for (const auto& [name, bounds] : candidates)
                {
                    if (aquatic)
                    {
                        if (bounds.diagonal() >= 2 * sMinHullThickness)
                            joints.insert(name);
                        continue;
                    }
                    const auto& node = td.mBones.at(name);
                    const auto& parent = node.mParentLower;
                    if (!candidates.contains(parent) || bounds.diagonal() < minSpan
                        || candidates.at(parent).diagonal() < minSpan)
                        continue;
                    const auto arm = node.mBindWorld.getTrans() - td.mBones.at(parent).mBindWorld.getTrans();
                    if (arm.length() < 2 * sMinHullThickness)
                        continue;
                    joints.insert(parent);
                    if (movingParents.contains(name))
                        joints.insert(name);
                }
                if (joints.empty() || parts.size() + segments.size() + joints.size() > LimbSevering::MaxParts)
                    continue;
                std::vector<std::string> assignment;
                assignment.reserve(groups.size());
                for (const auto& group : groups)
                {
                    auto name = group.mSource;
                    while (!name.empty() && name != hub && !joints.contains(name))
                        name = td.mBones.at(name).mParentLower;
                    assignment.push_back(joints.contains(name) ? name : std::string());
                }
                if (std::none_of(assignment.begin(), assignment.end(), [](const auto& name) { return name.empty(); }))
                    continue;
                for (std::size_t i = 0; i < groups.size(); ++i)
                {
                    if (assignment[i].empty())
                        continue;
                    auto& target = segments[assignment[i]];
                    target.mModelGroups.emplace_back(std::exchange(groups[i], LocalGroup{}));
                }
                std::erase_if(groups, [](const auto& group) { return group.mPoints.empty(); });
            }
            return segments;
        }

        // A plantigrade foot can share the shin's body. On a digitigrade
        // biped the same NIF node carries a long, upright metatarsal. If it
        // is welded to the shin, both halves of a bisected creature can
        // balance upright on a pair of immovable hooves.
        WorkingParts extractHocks(const TemplateData& td, const std::set<std::string, std::less<>>& liveBones,
            const std::array<std::string, 2>& calves, WorkingParts& parts)
        {
            if (parts.size() + 2 > LimbSevering::MaxParts)
                return {};

            std::array<std::string, 2> feet;
            for (const auto& [toe, node] : td.mBones)
            {
                const auto& foot = node.mParentLower;
                if (toe.find("toe") == std::string::npos || !foot.ends_with(" foot") || parts.contains(foot)
                    || !liveBones.contains(foot) || !td.mSkinBones.contains(foot))
                    continue;
                const auto& ankle = td.mBones.at(foot);
                const auto& calf = ankle.mParentLower;
                if (calf != calves[0] && calf != calves[1])
                    continue;
                const auto pivot = ankle.mBindWorld.getTrans();
                const auto shin = pivot - td.mBones.at(calf).mBindWorld.getTrans();
                const auto paw = node.mBindWorld.getTrans() - pivot;
                // A long flat foot can also reach half a shin below the
                // ankle in a crouched bind pose. Split only if the toe is
                // further below the ankle than it extends horizontally.
                const float reach2 = paw.x() * paw.x() + paw.y() * paw.y();
                if (shin.length() > 2 * sMinHullThickness && -paw.z() > 2 * sMinHullThickness
                    && -paw.z() > .5f * shin.length() && paw.z() * paw.z() > reach2)
                    feet[calf == calves[0] ? 0 : 1] = foot;
            }

            // Move whole subtrees, including the toes. Only split a pair
            // when all four resulting links have their own load-bearing skin.
            std::array<std::vector<std::size_t>, 2> distal;
            for (unsigned side : { 0u, 1u })
            {
                if (feet[side].empty() || !parts.contains(calves[side]))
                    return {};
                const auto& groups = parts.at(calves[side]).mModelGroups;
                PartBounds shin, foot;
                for (std::size_t i = 0; i < groups.size(); ++i)
                {
                    auto name = groups[i].mSource;
                    while (name != feet[side] && name != calves[side] && td.mBones.contains(name))
                        name = td.mBones.at(name).mParentLower;
                    if (name == feet[side])
                    {
                        distal[side].push_back(i);
                        foot.add(groups[i]);
                    }
                    else
                        shin.add(groups[i]);
                }
                if (std::min(shin.diagonal(), foot.diagonal()) < 2 * sMinHullThickness)
                    return {};
            }

            WorkingParts segments;
            for (unsigned side : { 0u, 1u })
            {
                auto& groups = parts.at(calves[side]).mModelGroups;
                auto& target = segments[feet[side]].mModelGroups;
                for (const auto i : distal[side])
                    target.emplace_back(std::exchange(groups[i], LocalGroup{}));
                std::erase_if(groups, [](const auto& g) { return g.mPoints.empty(); });
            }
            return segments;
        }

        enum class CutModel { Excluded, Humanoid, Automatic };
        enum class RigBuildStatus { Built, Unsupported, TransientFailure };

        struct RigBuildResult
        {
            RigBuildStatus mStatus = RigBuildStatus::Unsupported;
            std::optional<CreatureRig> mRig;
        };

        RigBuildResult buildRuntimeCreatureRig(const MWWorld::Ptr& ptr,
            const MWRender::Animation& animation, const std::string& modelKey, CutModel cutModel)
        {
            const auto* record = ptr.get<ESM::Creature>()->mBase;
            if (!record || record->mModel.empty())
                return { RigBuildStatus::Unsupported, std::nullopt };

            const auto resourceSystem = MWBase::Environment::get().getResourceSystem();
            const auto* vfs = resourceSystem->getVFS();
            const VFS::Path::Normalized mesh = ptr.getClass().getCorrectedModel(ptr);
            const VFS::Path::Normalized animMesh = Misc::ResourceHelpers::correctActorModelPath(mesh, vfs);
            if (!vfs->exists(animMesh) && !vfs->exists(mesh))
                return { RigBuildStatus::Unsupported, std::nullopt };

            osg::ref_ptr<const osg::Node> tmpl;
            try
            {
                tmpl = resourceSystem->getSceneManager()->getTemplate(animMesh, false);
            }
            catch (const std::exception&)
            {
                try { tmpl = resourceSystem->getSceneManager()->getTemplate(mesh, false); }
                catch (const std::exception&) { return { RigBuildStatus::TransientFailure, std::nullopt }; }
            }
            if (!tmpl)
                return { RigBuildStatus::TransientFailure, std::nullopt };

            TemplateExtractor extractor(animation);
            extractor.extract(tmpl.get());
            // Animated effects can share a skin with the creature. A
            // control-root cluster parked entirely below the origin and
            // separated by more than its own span from the remaining skin
            // (e.g. ice spikes) must not extend a flying body's collider.
            for (auto& [name, node] : extractor.mData.mBones)
            {
                if (name != "root" && name != "root bone" && name != "bip01")
                    continue;
                if (node.mModelGroups.empty())
                    continue;
                PartBounds effects;
                for (const auto& group : node.mModelGroups)
                    if (group.mSkinned)
                        effects.add(group);
                if (!effects.mPointCount || effects.mBounds.zMax() >= 0.f)
                    continue;
                PartBounds body;
                for (const auto& [other, part] : extractor.mData.mBones)
                    if (other != name)
                        for (const auto& group : part.mModelGroups)
                            if (group.mSkinned)
                                body.add(group);
                if (body.mPointCount && body.mBounds.zMin() > 0.f
                    && body.mBounds.zMin() - effects.mBounds.zMax() > effects.diagonal())
                {
                    std::erase_if(node.mModelGroups, [](const LocalGroup& group) { return group.mSkinned; });
                    extractor.mData.mSkinBones.erase(name);
                }
            }
            // Rigid machines consist almost entirely of material groups.
            // On a skinned model they are rigid attachments (e.g. Hircine's
            // antlers). Fit those to the finished skeleton below: adding
            // headgear must not weld the animal's feet or change its pose IDs.
            const bool skinned = extractor.mData.mSkinBones.size() >= 4;
            if (!skinned)
                for (auto& [name, groups] : extractor.mData.mMaterialSurfaces)
                {
                    auto& target = extractor.mData.mBones.at(name).mModelGroups;
                    target.insert(target.end(), std::make_move_iterator(groups.begin()),
                        std::make_move_iterator(groups.end()));
                }
            const TemplateData& td = extractor.mData;

            // Compute overall bind-pose bounding box of all visible geometry.
            osg::Vec3f bodyLo(1e30f, 1e30f, 1e30f), bodyHi(-1e30f, -1e30f, -1e30f);
            std::size_t totalVerts = 0;
            for (const auto& [name, node] : td.mBones)
                for (const auto& g : node.mModelGroups)
                    for (const auto& p : g.mPoints)
                    {
                        bodyLo.x() = std::min(bodyLo.x(), p.x()); bodyLo.y() = std::min(bodyLo.y(), p.y()); bodyLo.z() = std::min(bodyLo.z(), p.z());
                        bodyHi.x() = std::max(bodyHi.x(), p.x()); bodyHi.y() = std::max(bodyHi.y(), p.y()); bodyHi.z() = std::max(bodyHi.z(), p.z());
                        ++totalVerts;
                    }
            if (totalVerts < 8)
                return { RigBuildStatus::Unsupported, std::nullopt };
            const osg::Vec3f bodySpan = bodyHi - bodyLo;
            const float bodyDiag = bodySpan.length();
            if (!std::isfinite(bodyDiag) || bodyDiag < 4.f)
                return { RigBuildStatus::Unsupported, std::nullopt };

            // Identify which template bones exist in the live animation so every retained part is poseable.
            std::set<std::string, std::less<>> liveBones;
            for (const auto& lower : td.mOrder)
            {
                const auto& node = td.mBones.at(lower);
                if (node.mDuplicateName)
                    continue;
                if (animation.getBoneWorldMatrix(node.mOriginalName))
                    liveBones.insert(lower);
            }
            if (liveBones.empty())
                return { RigBuildStatus::Unsupported, std::nullopt };

            // Check canonical 11 humanoid bones in bind pose.
            constexpr std::array<std::string_view, 11> canonicalBiped = {
                "Bip01 Pelvis", "Bip01 Spine1", "Bip01 Head",
                "Bip01 L UpperArm", "Bip01 L Forearm", "Bip01 R UpperArm", "Bip01 R Forearm",
                "Bip01 L Thigh", "Bip01 L Calf", "Bip01 R Thigh", "Bip01 R Calf"
            };
            std::map<std::string_view, std::string> resolvedBiped;
            for (const auto canon : canonicalBiped)
            {
                const std::string found = resolveTemplateHumanoidBone(td, canon);
                if (!found.empty() && liveBones.contains(found))
                    resolvedBiped.emplace(canon, found);
            }

            // Classify CreatureArchetype from live bind-pose geometry + ESM flags.
            const unsigned flags = record->mFlags;
            CreatureArchetype archetype = CreatureArchetype::Generic;
            bool isUprightBiped = false;
            if (resolvedBiped.size() == canonicalBiped.size())
            {
                const osg::Vec3f pelvisP = td.mBones.at(resolvedBiped["Bip01 Pelvis"]).mBindWorld.getTrans();
                const osg::Vec3f headP = td.mBones.at(resolvedBiped["Bip01 Head"]).mBindWorld.getTrans();
                const osg::Vec3f lThP = td.mBones.at(resolvedBiped["Bip01 L Thigh"]).mBindWorld.getTrans();
                const osg::Vec3f rThP = td.mBones.at(resolvedBiped["Bip01 R Thigh"]).mBindWorld.getTrans();
                const osg::Vec3f lCaP = td.mBones.at(resolvedBiped["Bip01 L Calf"]).mBindWorld.getTrans();
                const osg::Vec3f rCaP = td.mBones.at(resolvedBiped["Bip01 R Calf"]).mBindWorld.getTrans();
                const osg::Vec3f midTh = (lThP + rThP) * 0.5f;
                const osg::Vec3f midCa = (lCaP + rCaP) * 0.5f;
                const osg::Vec3f hipOrigin = ((pelvisP - midCa).length2() < (midTh - midCa).length2() * 0.25f) ? midTh : pelvisP;
                osg::Vec3f spineVec = headP - hipOrigin;
                osg::Vec3f legVec = midCa - midTh;
                const float spineLen = spineVec.normalize();
                const float legLen = legVec.normalize();
                // Distinguish upright & hunched/digitigrade bipeds (minotaurs, trolls, daedroths,
                // ascended sleepers) from horizontal Bip01 quadrupeds (wolves, bears, rats, nix-hounds).
                if (spineLen > 5.f && spineVec.z() >= 0.42f && (legLen < 2.f || legVec.z() <= -0.25f))
                    isUprightBiped = true;
            }

            bool hasWingBones = false;
            int arthropodHints = 0;
            for (const auto& lower : td.mOrder)
            {
                if (containsAny(lower, { "wing" }))
                    hasWingBones = true;
                if (containsAny(lower, { "mandible", "antena", "antenna", "digit", "crab", "chair", "rbl", "lbl" }))
                    ++arthropodHints;
            }

            if (isUprightBiped)
                archetype = CreatureArchetype::Biped;
            else if ((flags & ESM::Creature::Flies) && (hasWingBones || std::max(bodySpan.x(), bodySpan.y()) > bodySpan.z() * 1.15f))
                archetype = CreatureArchetype::Flyer;
            else if ((flags & ESM::Creature::Flies) && bodySpan.z() > std::max(bodySpan.x(), bodySpan.y()) * 1.15f)
                archetype = CreatureArchetype::Aquatic; // e.g. Bull/Betty Netch (floating dome + long tentacles)
            else if ((flags & ESM::Creature::Swims) && !(flags & ESM::Creature::Walks) && !(flags & ESM::Creature::Bipedal))
                archetype = CreatureArchetype::Aquatic;
            else if (arthropodHints >= 2 || containsAny(modelKey, { "mudcrab", "shalk", "scrib", "kwama", "spider", "byagram" }))
                archetype = CreatureArchetype::Arthropod;
            else if (std::max(bodySpan.x(), bodySpan.y()) > bodySpan.z() * 0.85f
                && (resolvedBiped.size() >= 6 || containsAny(modelKey, { "wolf", "bear", "guar", "alit", "kagouti", "clannfear", "nixhound", "rat", "mount", "durzog", "boar", "hound" })))
                archetype = CreatureArchetype::Quadruped;
            else
                archetype = CreatureArchetype::Generic;

            // Step 1: Collect bones with vertices (only live poseable bones, bubbling up any non-live bone's verts).
            auto nearestLiveAncestor = [&](std::string lower) -> std::string {
                while (!lower.empty())
                {
                    if (liveBones.contains(lower))
                        return lower;
                    const auto it = td.mBones.find(lower);
                    if (it == td.mBones.end())
                        break;
                    lower = it->second.mParentLower;
                }
                return {};
            };

            // Static leaf geometry transforms (unanimated NiTriShape containers under a real
            // animated NiNode bone, e.g. Tri Rob / Tri hood / Tri Steam_Cent_body or kitbashed
            // offset legs) are baked mesh offsets, never skeleton joints. Bubble their geometry
            // up to their owning NiNode bone so sub-meshes cannot detach on bogus ConeTwist pivots.
            const bool hasAnyAnimation = std::any_of(td.mOrder.begin(), td.mOrder.end(), [&](const std::string& l) {
                const auto& n = td.mBones.at(l);
                return n.mHasInlineController || animation.hasBoneController(n.mOriginalName);
            });
            auto isStaticLeafGeometryWrapper = [&](const std::string& lower) -> bool {
                const auto it = td.mBones.find(lower);
                if (it == td.mBones.end() || !it->second.mHasDirectDrawable || it->second.mHasChildTransform)
                    return false;
                if (td.mSkinBones.contains(lower))
                    return false;
                if (it->second.mHasInlineController || animation.hasBoneController(it->second.mOriginalName))
                    return false;
                if (it->second.mParentLower.empty())
                    return false;
                const auto pit = td.mBones.find(it->second.mParentLower);
                if (pit == td.mBones.end() || !liveBones.contains(it->second.mParentLower)
                    || pit->second.mParentLower.empty())
                    return false;
                if (hasAnyAnimation)
                    return true;
                const osg::Vec3f nodeOrigin = it->second.mBindWorld.getTrans();
                const osg::Vec3f parentOrigin = pit->second.mBindWorld.getTrans();
                if ((nodeOrigin - parentOrigin).length() <= std::max(16.f, bodyDiag * 0.12f))
                    return false;
                osg::Vec3f centroid(0, 0, 0);
                std::size_t count = 0;
                for (const auto& g : it->second.mModelGroups)
                    for (const auto& p : g.mPoints)
                    {
                        centroid += p;
                        ++count;
                    }
                if (count == 0)
                    return false;
                centroid /= static_cast<float>(count);
                return (centroid - nodeOrigin).length() > (centroid - parentOrigin).length() * 1.5f + 12.f;
            };

            WorkingParts parts;
            for (const auto& lower : td.mOrder)
            {
                const auto& node = td.mBones.at(lower);
                if (node.mModelGroups.empty())
                    continue;
                const std::string target = isStaticLeafGeometryWrapper(lower)
                    ? nearestLiveAncestor(node.mParentLower)
                    : nearestLiveAncestor(lower);
                if (target.empty())
                    continue;
                auto& wp = parts[target];
                for (const auto& g : node.mModelGroups)
                    wp.mModelGroups.push_back(g);
            }
            if (parts.empty())
                return { RigBuildStatus::Unsupported, std::nullopt };

            const auto partDiag = [](const WorkingPart& part) {
                PartBounds bounds;
                for (const auto& group : part.mModelGroups)
                    bounds.add(group);
                return bounds.diagonal();
            };

            const auto weldTo = [&](const std::string& child, const std::string& parent) {
                auto source = parts.extract(child);
                auto& groups = source.mapped().mModelGroups;
                auto& target = parts[parent].mModelGroups;
                target.insert(target.end(), std::make_move_iterator(groups.begin()),
                    std::make_move_iterator(groups.end()));
            };

            // On non-skinned rigid hierarchies, collapse co-located mesh-holder leaves and twin bones
            // (e.g. Bonelord Rob->Spine1, hood->Neck, Skull->Head, ulna/radius forearm pairs,
            // Sphere Centurion ball/hip->Root Bone) onto their shared structural pivot so torso robes
            // and hoods stay unified with the skeleton instead of detaching as sibling bodies.
            if (!skinned)
            {
                bool collapsed = true;
                while (collapsed)
                {
                    collapsed = false;
                    for (auto it = td.mOrder.rbegin(); it != td.mOrder.rend(); ++it)
                    {
                        const std::string& lower = *it;
                        if (!parts.contains(lower))
                            continue;
                        const std::string parent = nearestLiveAncestor(td.mBones.at(lower).mParentLower);
                        if (parent.empty() || parent == lower || td.mBones.at(parent).mParentLower.empty())
                            continue;
                        const float dist = (td.mBones.at(lower).mBindWorld.getTrans()
                            - td.mBones.at(parent).mBindWorld.getTrans()).length();
                        if (dist < 3.0f)
                        {
                            weldTo(lower, parent);
                            collapsed = true;
                        }
                    }
                }
            }

            // Choose root bone cleanly (never an arbitrary limb leaf!).
            auto ancestorsOf = [&](const std::string& bone) {
                std::vector<std::string> chain;
                std::string cur = bone;
                while (!cur.empty())
                {
                    chain.push_back(cur);
                    const auto it = td.mBones.find(cur);
                    if (it == td.mBones.end())
                        break;
                    cur = it->second.mParentLower;
                }
                std::reverse(chain.begin(), chain.end());
                return chain;
            };

            // Skinned models can have detached scene-root props. On
            // rigid models the named "body" may be just one of several
            // segments (scrib) or exclude a sibling shell (centurion).
            // Preserve the name for decoding old poses in the latter case.
            const auto namedRoot = std::find_if(td.mOrder.begin(), td.mOrder.end(), [&](const auto& lower) {
                if (!liveBones.contains(lower) || !parts.contains(lower))
                    return false;
                return lower == "bip01 pelvis" || lower == "a_bip01 pelvis" || lower == "bbip01 pelvis"
                    || lower == "b_bip01 pelvis" || lower == "root bone" || lower == "body bone"
                    || lower == "main bone" || lower == "mian bone" || lower == "body" || lower == "body1"
                    || lower == "chair" || lower == "root link" || lower == "monster_netchi_bull";
            });
            std::string rootBone;
            if (isUprightBiped)
                rootBone = resolvedBiped["Bip01 Pelvis"];
            else
            {
                if (namedRoot != td.mOrder.end())
                {
                    // Ignore control markers below the minimum span for a limb
                    // (TR butterflies). A real sibling branch, however,
                    // needs a shared root and its own collision geometry.
                    const auto outside = [&](const auto& entry) {
                        auto node = entry.first;
                        while (!node.empty())
                        {
                            if (node == *namedRoot)
                                return false;
                            node = td.mBones.at(node).mParentLower;
                        }
                        return partDiag(entry.second) >= 2.f * sMinHullThickness;
                    };
                    if (skinned || std::none_of(parts.begin(), parts.end(), outside))
                        rootBone = *namedRoot;
                }
                if (rootBone.empty())
                {
                    // Lowest common ancestor of all geometry-owning live bones.
                    std::vector<std::vector<std::string>> chains;
                    for (const auto& [b, _] : parts)
                        chains.push_back(ancestorsOf(b));
                    std::size_t minLen = chains[0].size();
                    for (const auto& ch : chains)
                        minLen = std::min(minLen, ch.size());
                    std::string shared;
                    for (std::size_t d = 0; d < minLen; ++d)
                    {
                        bool same = true;
                        for (std::size_t c = 1; c < chains.size(); ++c)
                            if (chains[c][d] != chains[0][d]) { same = false; break; }
                        if (!same)
                            break;
                        if (liveBones.contains(chains[0][d]))
                            shared = chains[0][d];
                    }
                    // If LCA itself has geometry, or is the branching parent of >=2 geometry subtrees, use it!
                    if (!shared.empty())
                    {
                        if (parts.contains(shared))
                            rootBone = shared;
                        else
                        {
                            std::set<std::string, std::less<>> directBranches;
                            std::map<std::string, std::size_t, std::less<>> counts;
                            for (const auto& [b, wp] : parts)
                            {
                                std::size_t n = 0;
                                for (const auto& g : wp.mModelGroups) n += g.mPoints.size();
                                const auto ch = ancestorsOf(b);
                                auto it = std::find(ch.begin(), ch.end(), shared);
                                if (it != ch.end() && (it + 1) != ch.end() && liveBones.contains(*(it + 1)))
                                {
                                    directBranches.insert(*(it + 1));
                                    counts[*(it + 1)] += n;
                                }
                            }
                            if (directBranches.size() >= 2)
                                rootBone = shared;
                            else
                            {
                                std::size_t bestN = 0;
                                for (const auto& [b, n] : counts)
                                    if (n > bestN) { bestN = n; rootBone = b; }
                            }
                        }
                    }
                    if (rootBone.empty())
                    {
                        std::size_t bestN = 0;
                        for (const auto& [b, wp] : parts)
                        {
                            std::size_t n = 0;
                            for (const auto& g : wp.mModelGroups) n += g.mPoints.size();
                            if (n > bestN) { bestN = n; rootBone = b; }
                        }
                    }
                }
            }
            if (rootBone.empty() || !liveBones.contains(rootBone))
                return { RigBuildStatus::Unsupported, std::nullopt };
            parts[rootBone].mPinned = true;

            // Pin the 11 canonical humanoid bones on upright bipeds (guarantees dismemberment!),
            // and pin major skinned limb/head bones on quadrupeds (never rigid sub-mesh holders
            // like WHead_00) so elbows & knees stay articulated.
            if (isUprightBiped)
            {
                for (const auto& [_, lower] : resolvedBiped)
                {
                    parts[lower].mPinned = true;
                }
            }
            else if (archetype == CreatureArchetype::Quadruped)
            {
                int pinnedTail = 0;
                for (const auto& lower : td.mOrder)
                {
                    if (!parts.contains(lower))
                        continue;
                    if (skinned && !td.mSkinBones.contains(lower))
                        continue;
                    if (containsAny(lower, { "head", "upperarm", "forearm", "thigh", "calf" })
                        && !containsAny(lower, { "finger", "toe", "nub", "dummy" }))
                        parts[lower].mPinned = true;
                    // Keep long multi-segment quadruped tails (e.g. Guar) articulated instead of
                    // collapsing them into a 140-unit rigid plank that props the rear off the floor.
                    // Exclude "ponytail" (head/neck frills) so it never steals slots from Bip01 Tail.
                    else if (pinnedTail < 2 && containsAny(lower, { "tail" })
                        && !containsAny(lower, { "ponytail", "nub", "dummy" }))
                    {
                        parts[lower].mPinned = true;
                        ++pinnedTail;
                    }
                }
            }

            // Build skinned-descendant lookup on template tree so rigid mesh subtrees
            // (e.g. wolf WHead_00 -> Tri WHead_00, troll udyrfrykte_head, rigid horns/armor)
            // always fuse cleanly into their owning skinned bone instead of detaching with offset pivots.
            std::set<std::string, std::less<>> hasSkinnedDescendant;
            for (const auto& skinBone : td.mSkinBones)
            {
                std::string cur = td.mBones.at(skinBone).mParentLower;
                while (!cur.empty())
                {
                    hasSkinnedDescendant.insert(cur);
                    const auto it = td.mBones.find(cur);
                    if (it == td.mBones.end())
                        break;
                    cur = it->second.mParentLower;
                }
            }

            auto isDescendantOfRoot = [&](const std::string& lower) -> bool {
                std::string cur = lower;
                while (!cur.empty())
                {
                    if (cur == rootBone)
                        return true;
                    const auto it = td.mBones.find(cur);
                    if (it == td.mBones.end())
                        break;
                    cur = it->second.mParentLower;
                }
                return false;
            };
            CreatureRig rig;
            // Keep rigid meshes outside the physical hierarchy out of the
            // root collider so long props cannot support the torso.
            for (auto it = parts.begin(); it != parts.end();)
            {
                if (it->first != rootBone && !it->second.mPinned && !isDescendantOfRoot(it->first)
                    && !td.mSkinBones.contains(it->first) && !hasSkinnedDescendant.contains(it->first))
                {
                    const auto& node = td.mBones.at(it->first);
                    const auto& root = td.mBones.at(rootBone);
                    if (skinned && isUprightBiped && !root.mParentLower.empty()
                        && node.mParentLower == root.mParentLower && liveBones.contains(it->first)
                        && liveBones.contains(root.mParentLower))
                    {
                        // The rigid belt on TR's archer shares a holder with
                        // the skinned armor. Only follow the pelvis with
                        // stationary siblings enclosing its bind pivot.
                        osg::BoundingBoxf box;
                        for (const auto& group : it->second.mModelGroups)
                            for (const auto& point : group.mPoints)
                                box.expandBy(point);
                        if (td.mAnimatedPivots.contains(it->first))
                        {
                            // E.g. Hircine's separately animated prop is
                            // part of the NIF, not an inventory object.
                            CreatureRig::LooseMesh prop{ node.mOriginalName, {} };
                            const osg::Matrixf inverse = osg::Matrixf::inverse(node.mBindWorld);
                            for (const auto& group : it->second.mModelGroups)
                                for (const auto& point : group.mPoints)
                                    prop.mHull.mVertices.push_back(point * inverse);
                            if (prop.mHull.mVertices.size() >= 4)
                            {
                                if (rig.mLooseMeshes.empty())
                                {
                                    const auto& parent = td.mBones.at(root.mParentLower);
                                    rig.mWeldedBones.push_back({ parent.mOriginalName, 0, parent.mBindLocal });
                                }
                                rig.mWeldedBones.push_back({ node.mOriginalName, 0, node.mBindLocal });
                                rig.mLooseMeshes.emplace_back(std::move(prop));
                            }
                        }
                        else if (box.contains(root.mBindWorld.getTrans()))
                        {
                            const auto& parent = td.mBones.at(root.mParentLower);
                            rig.mSkinRoot = CreatureRig::SkinRoot{ parent.mOriginalName,
                                parent.mBindWorld * osg::Matrixf::inverse(root.mBindWorld) };
                        }
                    }
                    it = parts.erase(it);
                }
                else
                    ++it;
            }

            auto nearestPart = [&](const std::string& lower) -> std::string {
                std::string cur = td.mBones.at(lower).mParentLower;
                while (!cur.empty())
                {
                    if (parts.contains(cur))
                        return cur;
                    cur = td.mBones.at(cur).mParentLower;
                }
                return rootBone;
            };

            // Rigid attachment subtrees on a skinned body stay rigidly fused to their parent bone
            // so no seam tears open and no offset sub-mesh transform becomes a bogus joint pivot.
            auto isRigidHolder = [&](const std::string& lower) {
                return skinned && lower != rootBone && !td.mSkinBones.contains(lower)
                    && !hasSkinnedDescendant.contains(lower) && !parts.at(lower).mPinned;
            };
            for (const auto& lower : td.mOrder)
            {
                if (!parts.contains(lower) || !isRigidHolder(lower))
                    continue;
                const std::string parent = nearestLiveAncestor(td.mBones.at(lower).mParentLower);
                if (!parent.empty() && !td.mBones.at(parent).mParentLower.empty())
                {
                    parts[parent].mHoldsRigid = true;
                }
            }

            // Merge rigid holders & small humanoid accessories (neck, clavicle, spine intermediates, hands/feet/fingers/toes).
            auto isAccessory = [&](const std::string& lower) {
                if (isRigidHolder(lower))
                    return true;
                if (parts.at(lower).mPinned || lower == rootBone)
                    return false;
                if (archetype == CreatureArchetype::Quadruped)
                {
                    // Max Bip01 puts clavicles under Neck even though the
                    // shoulders are sewn into the chest. Fuse the shoulder hub
                    // into its torso ancestor; keep Head and real neck chains.
                    if (containsAny(lower, { "clavicle" }))
                        return true;
                    if (containsAny(lower, { "neck" }))
                        for (const auto& [child, node] : td.mBones)
                            if (node.mParentLower == lower && containsAny(child, { "clavicle" }))
                                return true;
                    const std::string& parent = td.mBones.at(lower).mParentLower;
                    if (containsAny(lower, { "spine" }) && !parent.empty() && containsAny(parent, { "pelvis" })
                        && (td.mBones.at(lower).mBindWorld.getTrans() - td.mBones.at(parent).mBindWorld.getTrans())
                                .length()
                            < bodyDiag * 0.06f)
                        return true;
                }
                if (isUprightBiped)
                {
                    // Keep substantial tails, wings, and ponytails as real articulated parts; merge fingers/toes/hands/feet/clavicles/neck/spine.
                    if (containsAny(lower, { "tail", "wing", "ponytail", "tent" }))
                        return false;
                    return !lower.starts_with("bip01")
                        || containsAny(lower, { "spine", "spjne", "neck", "clavicle", "foot", "hand", "toe", "finger", "nub", "head" });
                }
                // On non-bipeds, merge tiny terminal digits/toes/fingers/eyes/nubs into their limb parent.
                return containsAny(lower, { "toe", "finger", "nub", "eye", "brow", "ear" });
            };

            for (auto it = td.mOrder.rbegin(); it != td.mOrder.rend(); ++it)
            {
                const std::string& lower = *it;
                if (!parts.contains(lower) || !isAccessory(lower))
                    continue;
                const std::string target = nearestPart(lower);
                if (target != lower)
                    weldTo(lower, target);
            }

            // Bone indices in old poses follow the original merge budget.
            std::set<std::string, std::less<>> omittedInLegacy;
            const float minSizeRatio = (archetype == CreatureArchetype::Aquatic) ? 0.09f
                : (archetype == CreatureArchetype::Arthropod) ? 0.12f : 0.15f;
            if (!skinned)
            {
                // Merge rigid hierarchies bottom-up (leaves into their parents first) so proximal
                // shoulder/hip joints stay intact instead of collapsing upper arms into the torso
                // while leaving orphaned forearms behind.
                while (true)
                {
                    std::map<std::string, std::vector<std::string>, std::less<>> children;
                    for (const auto& [lower, _] : parts)
                        if (lower != rootBone)
                            children[nearestPart(lower)].push_back(lower);

                    std::string smallestLeaf;
                    float smallestLeafDiag = std::numeric_limits<float>::infinity();
                    for (const auto& [lower, wp] : parts)
                    {
                        if (lower == rootBone || wp.mPinned || wp.mHoldsRigid || !children[lower].empty())
                            continue;
                        const float d = partDiag(wp);
                        if (d < smallestLeafDiag)
                        {
                            smallestLeafDiag = d;
                            smallestLeaf = lower;
                        }
                    }
                    if (!smallestLeaf.empty()
                        && (smallestLeafDiag < minSizeRatio * bodyDiag || parts.size() > sMaxParts))
                    {
                        const std::string target = nearestPart(smallestLeaf);
                        if (target == smallestLeaf)
                            break;
                        weldTo(smallestLeaf, target);
                        continue;
                    }

                    bool mergedParent = false;
                    for (auto it = td.mOrder.rbegin(); it != td.mOrder.rend(); ++it)
                    {
                        const std::string& lower = *it;
                        auto pit = parts.find(lower);
                        if (pit == parts.end() || lower == rootBone || pit->second.mPinned || pit->second.mHoldsRigid)
                            continue;
                        const auto& ch = children[lower];
                        if (ch.empty() || partDiag(pit->second) >= 0.09f * bodyDiag)
                            continue;
                        if (ch.size() == 1)
                        {
                            const std::string& child = ch.front();
                            auto cit = parts.find(child);
                            if (cit != parts.end() && !cit->second.mPinned && !cit->second.mHoldsRigid)
                            {
                                weldTo(child, lower);
                                mergedParent = true;
                                break;
                            }
                        }
                        const std::string target = nearestPart(lower);
                        if (target != lower)
                        {
                            weldTo(lower, target);
                            mergedParent = true;
                            break;
                        }
                    }
                    if (!mergedParent)
                        break;
                }
            }
            else
            {
                while (true)
                {
                    std::string smallest;
                    float smallestDiag = std::numeric_limits<float>::infinity();
                    for (const auto& [lower, wp] : parts)
                    {
                        if (lower == rootBone || wp.mPinned || wp.mHoldsRigid)
                            continue;
                        const float d = partDiag(wp);
                        if (d < smallestDiag)
                        {
                            smallestDiag = d;
                            smallest = lower;
                        }
                    }
                    if (smallest.empty())
                        break;
                    if (smallestDiag >= minSizeRatio * bodyDiag)
                    {
                        if (parts.size() <= sMaxParts)
                            break;
                        // If both sides have substantial skin, keep the last
                        // pair together. Welding just one wing finger changes
                        // its parent's hull, hinge axis and lever arm.
                        if (parts.size() == sMaxParts + 1 && parts.contains(oppositeBone(smallest)))
                        {
                            omittedInLegacy.insert(smallest);
                            break;
                        }
                    }
                    const std::string target = nearestPart(smallest);
                    if (target == smallest)
                        break;
                    weldTo(smallest, target);
                }
            }

            // 0.5.2 omitted large, branching underwater hubs along with
            // any merged limbs. Keep every surface in the Jolt rig. Only
            // the decoder for an old pose needs the former bone order.
            if (archetype == CreatureArchetype::Aquatic && parts.size() >= 4)
            {
                std::map<std::string, int, std::less<>> branches;
                for (const auto& [name, part] : parts)
                    if (name != rootBone)
                        ++branches[nearestPart(name)];
                for (const auto& [hub, count] : branches)
                    if (hub != rootBone && count >= 3 && !parts.at(hub).mPinned && partDiag(parts.at(hub)) > .35f * bodyDiag)
                        omittedInLegacy.insert(hub);
            }

            std::string removedMarker;
            const auto isSpineSegment = [](const std::string& bone) {
                return bone.starts_with("back")
                    || containsAny(bone, { "torso", "chest", "spine", "rump", "pelvis", "hips", "thorax", "belly" });
            };

            // Retain the former order only for models whose layout changes.
            const auto poseLayout = [&](bool legacy = false) {
                std::vector<CreatureRig::SavedBone> layout;
                layout.reserve(parts.size());
                layout.push_back({ rootBone });
                std::map<std::string, int, std::less<>> indices;
                indices.emplace(rootBone, 0);
                for (const auto& name : td.mOrder)
                {
                    if (name == rootBone || !parts.contains(name) || (legacy && omittedInLegacy.contains(name)))
                        continue;
                    auto ancestor = nearestPart(name);
                    while (legacy && omittedInLegacy.contains(ancestor))
                        ancestor = nearestPart(ancestor);
                    // A marker can be the only common ancestor of the
                    // forelegs and the chest. After removing the marker,
                    // use the closest segment of the spine. Attaching both
                    // shoulders to the hips locks the back when they fold.
                    if (!legacy && skinned && !removedMarker.empty() && ancestor == rootBone
                        && td.mBones.at(name).mParentLower == removedMarker)
                    {
                        const auto point = td.mBones.at(name).mBindWorld.getTrans();
                        auto distance = [&](const auto& other) {
                            return (td.mBones.at(other).mBindWorld.getTrans() - point).length2();
                        };
                        for (const auto& [other, index] : indices)
                            if (isSpineSegment(other) && distance(other) < distance(ancestor))
                                ancestor = other;
                    }
                    const auto parent = indices.find(ancestor);
                    indices.emplace(name, static_cast<int>(layout.size()));
                    layout.push_back({ name, parent == indices.end() ? 0 : parent->second });
                }
                return layout;
            };
            const auto preserveLayout = [&]() {
                if (rig.mLegacyPose.empty())
                    rig.mLegacyPose = poseLayout(true);
            };

            if (!omittedInLegacy.empty())
                preserveLayout();

            // Rigid models can use several nested meshes for one moving
            // segment. The mesh origins are often at the far end of a wing
            // or on the opposite side of the model. Only the controlling
            // transform can serve as a physical pivot for those pieces.
            bool remappedHolders = false;
            if (!skinned && !isUprightBiped && !td.mAnimatedPivots.empty())
            {
                const auto pivotFor = [&](const std::string& owner, const LocalGroup& group) -> const std::string& {
                    if (owner == rootBone || td.mAnimatedPivots.contains(owner) || group.mSkinned
                        || group.mPivot.empty() || !liveBones.contains(group.mPivot)
                        || !isDescendantOfRoot(group.mPivot))
                        return owner;
                    return group.mPivot;
                };
                std::set<std::string, std::less<>> pivots{ rootBone };
                bool changed = false;
                for (const auto& [owner, part] : parts)
                    for (const auto& group : part.mModelGroups)
                    {
                        const auto& pivot = pivotFor(owner, group);
                        pivots.insert(pivot);
                        changed |= pivot != owner;
                    }
                if (changed && pivots.size() <= sMaxParts)
                {
                    preserveLayout();
                    remappedHolders = true;
                    WorkingParts rebuilt;
                    rebuilt.try_emplace(rootBone);
                    for (auto& [owner, part] : parts)
                    {
                        for (auto& group : part.mModelGroups)
                        {
                            const auto& pivot = pivotFor(owner, group);
                            auto& target = rebuilt[pivot];
                            target.mModelGroups.emplace_back(std::move(group));
                        }
                    }
                    parts = std::move(rebuilt);
                }
            }

            std::set<std::string, std::less<>> riderBones;
            // Restore articulated limbs hidden by the overall size of a
            // winged creature or the combined bounds of a mount and rider.
            const bool flyer = archetype == CreatureArchetype::Flyer;
            // The common part budget can weld just some of a scrib's
            // knees. Restore full-sized animated segments on all sides,
            // keeping small claws on their respective lower legs.
            const bool legChains = !skinned && archetype == CreatureArchetype::Arthropod
                && parts.size() >= sMaxParts;
            if (!isUprightBiped && (skinned || remappedHolders || flyer || legChains))
            {
                std::map<std::string, std::string, std::less<>> reassigned;
                std::set<std::string, std::less<>> added;
                const auto sourceBone = [skinned](const LocalGroup& group) -> const std::string& {
                    return skinned ? group.mSource : group.mPivot;
                };
                bool articulatedBase = false;
                for (const auto& [hub, part] : parts)
                {
                    if (part.mModelGroups.size() < 2 && hub != rootBone)
                        continue;
                    std::map<std::string, PartBounds, std::less<>> animated;
                    for (const auto& group : part.mModelGroups)
                    {
                        const auto& node = td.mBones.at(group.mSource);
                        if (group.mSkinned)
                        {
                            // A size budget can leave one upper leg on the
                            // empty control root and retain its knee. Keep
                            // that pivot, just like its opposite limb.
                            if (hub == rootBone && !td.mSkinBones.contains(hub)
                                && node.mParentLower == hub && !parts.contains(group.mSource)
                                && liveBones.contains(group.mSource) && node.mHasChildTransform
                                && std::any_of(parts.begin(), parts.end(), [&](const auto& child) {
                                    return td.mBones.at(child.first).mParentLower == group.mSource;
                                }))
                            {
                                reassigned[group.mSource] = group.mSource;
                                added.insert(group.mSource);
                            }
                            continue;
                        }
                        const auto bone = !skinned ? group.mPivot
                            : nearestLiveAncestor(isStaticLeafGeometryWrapper(group.mSource)
                                ? node.mParentLower : group.mSource);
                        if (bone.empty() || parts.contains(bone) || td.mSkinBones.contains(bone)
                            || hasSkinnedDescendant.contains(bone))
                            continue;
                        const auto& pivot = td.mBones.at(bone);
                        if (pivot.mParentLower.empty() || (!pivot.mHasInlineController
                                && !animation.hasBoneController(pivot.mOriginalName)))
                            continue;
                        const auto& parent = td.mBones.at(pivot.mParentLower);
                        if ((pivot.mBindWorld.getTrans() - parent.mBindWorld.getTrans()).length() < sMinHullThickness)
                            continue;
                        animated[bone].add(group);
                    }
                    // Require a genuine chain of separately animated meshes.
                    // Single horns, armor plates and weapon holders stay fused.
                    std::set<std::string, std::less<>> linked;
                    for (const auto& [bone, segment] : animated)
                    {
                        const auto& parent = td.mBones.at(bone).mParentLower;
                        if (animated.contains(parent))
                        {
                            linked.insert(parent);
                            linked.insert(bone);
                        }
                    }
                    if (!legChains && linked.empty())
                        continue;
                    articulatedBase = true;
                    std::set<std::string, std::less<>> joints;
                    for (const auto& [bone, segment] : animated)
                    {
                        const float cutoff = !legChains && linked.contains(bone) ? .04f : minSizeRatio;
                        if (segment.diagonal() > cutoff * bodyDiag)
                            joints.insert(bone);
                    }
                    for (const auto& group : part.mModelGroups)
                    {
                        if (group.mSkinned)
                            continue;
                        auto name = sourceBone(group);
                        while (!name.empty() && name != hub && !joints.contains(name))
                            name = td.mBones.at(name).mParentLower;
                        if (joints.contains(name))
                        {
                            reassigned[sourceBone(group)] = name;
                            added.insert(name);
                        }
                    }
                }
                // A skinned rider can sit on an independently animated,
                // rigid mount. The overall size threshold then tends to
                // merge a forearm or an entire leg into the torso. Restore
                // paired pivots from the rider's own skeleton.
                std::map<std::string, std::vector<LocalGroup>, std::less<>> attachments;
                if (articulatedBase && skinned)
                {
                    std::set<std::string, std::less<>> pivots;
                    const bool hasClavicle = std::any_of(parts.begin(), parts.end(),
                        [](const auto& entry) { return entry.first.ends_with(" clavicle"); });
                    unsigned arms = 0;
                    for (const auto& name : liveBones)
                    {
                        if (name.ends_with(" upperarm") && td.mSkinBones.contains(name))
                            ++arms;
                        const auto& node = td.mBones.at(name);
                        if ((name.ends_with(" head") && !node.mHasDirectDrawable
                                && (node.mHasInlineController || animation.hasBoneController(node.mOriginalName)))
                            || (td.mSkinBones.contains(name)
                            && (name.ends_with(" upperarm") || name.ends_with(" forearm")
                                || name.ends_with(" thigh") || name.ends_with(" calf")
                                || (hasClavicle && name.ends_with(" clavicle")))))
                            pivots.insert(name);
                    }
                    if (arms >= 2)
                    {
                        // A rider's back, hips and arms must not inherit the
                        // wide cone of a mechanical leg or a wing.
                        riderBones = pivots;
                        for (const auto& name : liveBones)
                            if (td.mSkinBones.contains(name)
                                && containsAny(name, { " spine", " pelvis", " torso", " chest", " neck", " clavicle" }))
                                riderBones.insert(name);
                        std::set<std::string, std::less<>> assigned;
                        for (const auto& [name, part] : parts)
                            for (const auto& group : part.mModelGroups)
                                assigned.insert(group.mSource);
                        for (const auto& [name, node] : td.mBones)
                        {
                            if (node.mModelGroups.empty())
                                continue;
                            auto pivot = name;
                            while (!pivot.empty() && !parts.contains(pivot) && !pivots.contains(pivot))
                                pivot = td.mBones.at(pivot).mParentLower;
                            if (!pivots.contains(pivot) || parts.contains(pivot))
                                continue;
                            if (assigned.contains(name))
                                reassigned[name] = pivot;
                            else if (pivot.ends_with(" head"))
                                for (const auto& group : node.mModelGroups)
                                    attachments[pivot].push_back(group);
                            else
                                continue;
                            added.insert(pivot);
                        }
                    }
                }
                // A rigid flyer's wingspan can hide entire chains of leg
                // joints under the normal size threshold. Welding a folded
                // leg into one lever can pin the thorax against the floor.
                // Keep all linked pivots together or leave the rig intact.
                const std::size_t budget = skinned || flyer || legChains ? LimbSevering::MaxParts : sMaxParts;
                if (!added.empty() && parts.size() + added.size() <= budget)
                {
                    preserveLayout();
                    WorkingParts segments;
                    for (auto& [bone, part] : parts)
                    {
                        for (auto& group : part.mModelGroups)
                        {
                            if (const auto it = reassigned.find(sourceBone(group)); it != reassigned.end())
                            {
                                auto& target = segments[it->second];
                                target.mModelGroups.emplace_back(std::exchange(group, LocalGroup{}));
                            }
                        }
                        std::erase_if(part.mModelGroups, [](const auto& group) { return group.mPoints.empty(); });
                    }
                    for (auto& [bone, groups] : attachments)
                    {
                        auto& target = segments[bone];
                        for (auto& group : groups)
                            target.mModelGroups.emplace_back(std::move(group));
                    }
                    parts.merge(segments);
                }
            }

            // A rigid spine mesh may be a leaf alongside the next
            // vertebra. Attach its hull to their common joint. Otherwise
            // both the visible strut and the chest swing independently
            // from the base, even with zero constraint error.
            if (!skinned && !isUprightBiped)
            {
                for (const auto& name : td.mOrder)
                {
                    if (name == rootBone || !parts.contains(name) || !isSpineSegment(name))
                        continue;
                    const auto& parent = td.mBones.at(name).mParentLower;
                    if (parent.empty() || parts.contains(parent) || !liveBones.contains(parent)
                        || !isSpineSegment(parent))
                        continue;
                    bool branch = false;
                    bool leaf = true;
                    for (const auto& [other, part] : parts)
                    {
                        if (other == name || other == rootBone)
                            continue;
                        const auto chain = ancestorsOf(other);
                        leaf &= std::find(chain.begin(), chain.end(), name) == chain.end();
                        branch |= std::find(chain.begin(), chain.end(), parent) != chain.end();
                    }
                    if (leaf && branch)
                    {
                        preserveLayout();
                        auto node = parts.extract(name);
                        node.key() = parent;
                        parts.insert(std::move(node));
                    }
                }
            }

            // The Sphere Centurion's ball and hip share their parent's
            // pivot. The Archer's two shells and axle share a pivot above
            // the ground controller. Form one compound for each assembly
            // so the pieces cannot swing through one another.
            std::string formerHub;
            if (!skinned && parts.at(rootBone).mModelGroups.empty())
            {
                const auto pivot = [&](const std::string& bone) { return td.mBones.at(bone).mBindWorld.getTrans(); };
                const auto atPivot = [&](const std::string& a, const std::string& b) {
                    return (pivot(a) - pivot(b)).length2() < .0001f;
                };
                std::vector<std::string> leaves, assembly;
                for (const auto& [name, part] : parts)
                {
                    if (td.mBones.at(name).mParentLower != rootBone)
                        continue;
                    if (atPivot(name, rootBone))
                        assembly.push_back(name);
                    else if (std::none_of(parts.begin(), parts.end(),
                        [&](const auto& entry) { return nearestPart(entry.first) == name; }))
                        leaves.push_back(name);
                }
                // A left/right pair alone can be articulated (e.g. wings).
                if (assembly.empty())
                {
                    for (const auto& hub : leaves)
                    {
                        for (const auto& leaf : leaves)
                            if (atPivot(leaf, hub))
                                assembly.push_back(leaf);
                        if (assembly.size() >= 3)
                            break;
                        assembly.clear();
                    }
                }
                for (const auto& name : assembly)
                {
                    if (namedRoot != td.mOrder.end() && name == *namedRoot)
                        formerHub = name;
                    weldTo(name, rootBone);
                }
            }

            // Some models have a ground-level node with no skin or just
            // a tiny marker mesh (e.g. a silt strider) as the lowest
            // common ancestor of their torso and legs. It is an animation
            // handle. Use the largest attached trunk segment as the hub
            // and attach the other branches to it at their pivots.
            if (!isUprightBiped && parts.size() > 1 && partDiag(parts.at(rootBone)) < .005f * bodyDiag)
            {
                std::string hub;
                bool hasTorso = false;
                float largest = 0.f;
                for (const auto& [name, part] : parts)
                {
                    if (name == rootBone || nearestPart(name) != rootBone)
                        continue;
                    const float size = partDiag(part);
                    // A long wing or thigh can be the largest child of an
                    // animation marker. Prefer a real torso when available.
                    const bool torso = skinned && isSpineSegment(name);
                    if ((torso && !hasTorso) || (torso == hasTorso && size > largest))
                    {
                        hub = name;
                        hasTorso = torso;
                        largest = size;
                    }
                }
                if (!hub.empty())
                {
                    preserveLayout();
                    removedMarker = rootBone;
                    parts.erase(rootBone);
                    rootBone = hub;
                }
            }

            if (skinned)
            {
                auto restored = isUprightBiped
                    ? extractHocks(td, liveBones, { resolvedBiped.at("Bip01 L Calf"), resolvedBiped.at("Bip01 R Calf") },
                        parts)
                    : extractFoldedLimbs(td, liveBones, bodyDiag, parts, archetype == CreatureArchetype::Aquatic);
                if (!restored.empty())
                {
                    preserveLayout();
                    parts.merge(restored);
                }
            }

            // A tail can be long and articulated even if the vertices of any
            // one joint account for little of the creature's overall extent.
            // Regroup the weighted vertices by their actual NIF bones. Otherwise
            // every other bone can follow animation while its neighbours move
            // as a single rigid body, folding the skin through the support.
            // The same names also drive jointed horns on skinned land
            // creatures. Keep their segments when extending tail support
            // to swimmers and fliers.
            const auto isTail = [&](const std::string& bone) {
                return bone.find("tail") != std::string::npos && !containsAny(bone, { "nub", "dummy" })
                    && (isUprightBiped || archetype == CreatureArchetype::Quadruped
                        || bone.find("ponytail") == std::string::npos);
            };
            for (auto& [bone, part] : parts)
            {
                if (!isTail(bone))
                    continue;
                std::map<std::string, PartBounds, std::less<>> segments;
                for (const auto& group : part.mModelGroups)
                    if (group.mSkinned && isTail(group.mSource) && !parts.contains(group.mSource))
                        segments[group.mSource].add(group);
                for (const auto& [name, bounds] : segments)
                {
                    if (parts.size() >= LimbSevering::MaxParts || bounds.mGroupCount == part.mModelGroups.size()
                        || bounds.diagonal() < 2 * sMinHullThickness)
                        continue;
                    preserveLayout();
                    auto& target = parts[name];
                    auto& groups = part.mModelGroups;
                    for (auto& group : groups)
                        if (group.mSkinned && group.mSource == name)
                            target.mModelGroups.emplace_back(std::exchange(group, LocalGroup{}));
                    std::erase_if(groups, [](const auto& group) { return group.mPoints.empty(); });
                }
            }

            // The very end of a tapered tail can be a single vertex,
            // too small for its own joint. If the preceding link just
            // became physical, its tip has to follow that link as well.
            // Keeping it on an earlier vertebra extends the wrong hull.
            for (auto& [bone, part] : parts)
            {
                if (!isTail(bone))
                    continue;
                auto& groups = part.mModelGroups;
                if (std::ranges::none_of(groups, [&](const auto& g) { return g.mSource == bone; }))
                    continue;
                for (auto& group : groups)
                {
                    if (!group.mSkinned || !isTail(group.mSource) || parts.contains(group.mSource))
                        continue;
                    const auto owner = nearestPart(group.mSource);
                    if (owner != bone && isTail(owner))
                        parts.at(owner).mModelGroups.emplace_back(std::exchange(group, LocalGroup{}));
                }
                std::erase_if(groups, [](const auto& group) { return group.mPoints.empty(); });
            }

            if (skinned)
                for (const auto& [name, groups] : td.mMaterialSurfaces)
                    if (isDescendantOfRoot(name))
                    {
                        auto& target = parts.at(parts.contains(name) ? name : nearestPart(name)).mModelGroups;
                        target.insert(target.end(), groups.begin(), groups.end());
                    }

            std::vector<std::string> ordered;
            std::vector<int> parentIdx;
            std::vector<std::vector<int>> childrenOf(parts.size());
            for (auto&& part : poseLayout())
            {
                if (part.mParent >= 0)
                    childrenOf[part.mParent].push_back(static_cast<int>(ordered.size()));
                ordered.push_back(std::move(part.mBone));
                parentIdx.push_back(part.mParent);
            }
            if (!formerHub.empty())
            {
                // In 0.5.2 the upper support held the world transform.
                // Reuse the joint layout but account for
                // the difference between those two NIF coordinate frames.
                rig.mLegacyPose = poseLayout(true);
                rig.mLegacyPose.front().mBone = formerHub;
                const auto& node = td.mBones.at(formerHub);
                rig.mLegacyRootHolder = node.mOriginalName;
                rig.mLegacyRootLocal = node.mBindWorld * osg::Matrixf::inverse(td.mBones.at(rootBone).mBindWorld);
            }
            for (auto& old : rig.mLegacyPose)
            {
                const auto it = std::find(ordered.begin(), ordered.end(), old.mBone);
                if (it != ordered.end())
                    old.mBody = static_cast<int>(it - ordered.begin());
                old.mBone = td.mBones.at(old.mBone).mOriginalName;
            }

            if (remappedHolders)
            {
                std::vector<bool> retained(ordered.size());
                for (const auto& old : rig.mLegacyPose)
                    if (old.mBody >= 0)
                        retained[old.mBody] = true;
                if (!retained.front() && !rig.mLegacyRootHolder.empty())
                    retained.front() = true;
                if (!retained.front())
                {
                    // The discarded control root may have no geometry. Take
                    // the torso's pose from the rigid mesh that carried it.
                    for (const auto& old : rig.mLegacyPose)
                    {
                        const auto lower = Misc::StringUtils::lowerCase(old.mBone);
                        const auto& node = td.mBones.at(lower);
                        if (old.mBody < 0 && node.mParentLower == rootBone && !td.mAnimatedPivots.contains(lower))
                        {
                            rig.mLegacyRootHolder = old.mBone;
                            rig.mLegacyRootLocal = node.mBindWorld * osg::Matrixf::inverse(td.mBones.at(rootBone).mBindWorld);
                            retained.front() = true;
                            break;
                        }
                    }
                }
                // Refitting an entire limb is only necessary if two adjacent
                // segments are new. Preserve the pose of single replacements.
                for (std::size_t i = 1; i < ordered.size(); ++i)
                    if (!retained[i] && parentIdx[i] >= 0 && !retained[parentIdx[i]])
                        rig.mRebuildRigidPose = true;
            }

            // The old layout can keep a control root while omitting its
            // actual torso. The control still defines a saved coordinate
            // frame for the torso and all the branches attached to it.
            if (rig.mLegacyRootHolder.empty() && !rig.mLegacyPose.empty()
                && std::none_of(rig.mLegacyPose.begin(), rig.mLegacyPose.end(),
                    [](const auto& old) { return old.mBody == 0; }))
            {
                const auto& hub = td.mBones.at(rootBone);
                const auto& marker = rig.mLegacyPose.front().mBone;
                if (Misc::StringUtils::ciEqual(hub.mParentLower, marker))
                {
                    rig.mLegacyRootHolder = marker;
                    rig.mLegacyRootLocal = td.mBones.at(hub.mParentLower).mBindWorld * osg::Matrixf::inverse(hub.mBindWorld);
                }
            }

            // Build geometry-driven hulls and properties for each part.
            rig.mArchetype = archetype;
            if (archetype == CreatureArchetype::Biped)
                rig.mHumanoid = measureHumanoid(td, liveBones);
            rig.mBodyExtent = bodyDiag;
            rig.mParts.resize(ordered.size());
            // Physics needs the hub first. To apply world-space matrices we
            // must instead write every NIF ancestor before its descendants.
            for (const auto& name : td.mOrder)
            {
                if (name == rootBone)
                    break;
                if (parts.contains(name))
                    ++rig.mRootPoseIndex;
            }

            float totalWorldVolume = 0.f;
            std::map<std::string, int, std::less<>> welded;
            std::vector<float> partWorldVolumes(ordered.size(), 1.f);
            std::vector<float> partBoneScales(ordered.size(), 1.f);

            for (std::size_t i = 0; i < ordered.size(); ++i)
            {
                const std::string& lower = ordered[i];
                const auto& bNode = td.mBones.at(lower);
                const osg::Matrixf invBind = osg::Matrixf::inverse(bNode.mBindWorld);
                const osg::Vec3f bScale = bNode.mBindWorld.getScale();
                const float rawMeanScale = (std::abs(bScale.x()) + std::abs(bScale.y()) + std::abs(bScale.z())) / 3.f;
                const float meanScale = (std::isfinite(rawMeanScale) && rawMeanScale > 1e-3f) ? rawMeanScale : 1.f;
                partBoneScales[i] = meanScale;

                // Pelvis-weighted vertices below the hip can be actual
                // anatomy. The compound hull builder preserves the gaps
                // between groups without clipping a guessed skirt plane.
                std::vector<LocalGroup> localGroups;
                localGroups.reserve(parts[lower].mModelGroups.size());
                std::size_t vertexCount = 0;
                for (const auto& mg : parts[lower].mModelGroups)
                {
                    LocalGroup lg;
                    lg.mSource = mg.mSource;
                    lg.mPivot = mg.mPivot;
                    lg.mMaterialGroup = mg.mMaterialGroup;
                    lg.mSkinned = mg.mSkinned;
                    lg.mPoints.reserve(mg.mPoints.size());
                    for (const auto& mp : mg.mPoints)
                    {
                        const osg::Vec3f lp = mp * invBind;
                        if (isFiniteVec(lp))
                            lg.mPoints.push_back(lp);
                    }
                    if (lg.mPoints.size() == mg.mPoints.size())
                        lg.mTriangles = mg.mTriangles;
                    if (mg.mSkinned && containsAny(lower, { "wing" }))
                    {
                        const auto edges = td.mWingEdges.find(mg.mSource);
                        if (edges != td.mWingEdges.end() && !edges->second.empty())
                        {
                            lg.mMembrane = true;
                            for (const auto& mp : edges->second)
                                if (const auto lp = mp * invBind; isFiniteVec(lp))
                                    lg.mPoints.push_back(lp);
                        }
                    }
                    vertexCount += lg.mPoints.size();
                    if (!lg.mPoints.empty())
                        localGroups.push_back(std::move(lg));
                }

                CreatureRigPart& part = rig.mParts[i];
                part.mBone = bNode.mOriginalName;
                part.mParent = parentIdx[i];
                part.mBindWorld = bNode.mBindWorld;
                if (isUprightBiped)
                {
                    if (lower == resolvedBiped["Bip01 Pelvis"])
                        part.mHumanoidRole = CreatureHumanoidRole::Pelvis;
                    else if (lower == resolvedBiped["Bip01 Spine1"])
                        part.mHumanoidRole = CreatureHumanoidRole::Spine;
                    else if (lower == resolvedBiped["Bip01 Head"])
                        part.mHumanoidRole = CreatureHumanoidRole::Head;
                    else if (lower == resolvedBiped["Bip01 L UpperArm"])
                        part.mHumanoidRole = CreatureHumanoidRole::LUpperArm;
                    else if (lower == resolvedBiped["Bip01 L Forearm"])
                        part.mHumanoidRole = CreatureHumanoidRole::LForearm;
                    else if (lower == resolvedBiped["Bip01 R UpperArm"])
                        part.mHumanoidRole = CreatureHumanoidRole::RUpperArm;
                    else if (lower == resolvedBiped["Bip01 R Forearm"])
                        part.mHumanoidRole = CreatureHumanoidRole::RForearm;
                    else if (lower == resolvedBiped["Bip01 L Thigh"])
                        part.mHumanoidRole = CreatureHumanoidRole::LThigh;
                    else if (lower == resolvedBiped["Bip01 L Calf"])
                        part.mHumanoidRole = CreatureHumanoidRole::LCalf;
                    else if (lower == resolvedBiped["Bip01 R Thigh"])
                        part.mHumanoidRole = CreatureHumanoidRole::RThigh;
                    else if (lower == resolvedBiped["Bip01 R Calf"])
                        part.mHumanoidRole = CreatureHumanoidRole::RCalf;
                }
                const float partMinThickness = std::clamp(bodyDiag * 0.009f, sMinHullThickness, 4.5f) / meanScale;
                const bool foot = containsAny(lower, {"foot", "hoof", "toe"});
                // A flat foot bearing the entire chain can pivot across a
                // one-sided triangle during the angular part of a step.
                // Give only those thin soles a load-bearing contact patch.
                const float radius = bodyDiag * .03f / meanScale;
                const float thickness = foot ? 2.f * partMinThickness : partMinThickness;
                const bool simplify = archetype != CreatureArchetype::Aquatic;
                part.mHasGeometry = vertexCount >= 4;
                part.mHulls = buildPartHulls(localGroups, radius, thickness, simplify);

                // Adjacent fingers share skin. Its support points extend
                // the collision envelope without adding material or mass.
                float skinVolume = 0.f;
                if (!td.mWingSupports.empty() && part.mHulls.size() == 1)
                {
                    bool extended = false;
                    for (auto& group : localGroups)
                    {
                        if (!group.mMembrane)
                            continue;
                        const auto found = td.mWingSupports.find(group.mSource);
                        if (found == td.mWingSupports.end())
                            continue;
                        for (const auto& point : found->second)
                            if (const auto local = point * invBind; isFiniteVec(local))
                            {
                                group.mPoints.push_back(local);
                                extended = true;
                            }
                    }
                    if (extended)
                    {
                        skinVolume = part.mHulls.front().mVolume;
                        part.mHulls = buildPartHulls(localGroups, radius, thickness, simplify);
                    }
                }

                std::vector<CreatureHullFit::Child> children;
                for (std::size_t g = 0; g < localGroups.size(); ++g)
                {
                    const auto& group = localGroups[g];
                    const auto& source = group.mSkinned ? group.mSource : group.mPivot;
                    if (source.empty() || source == lower || !liveBones.contains(source))
                        continue;
                    // Stop at the next physical bone. Its motion is handled
                    // by a joint and must never deform this body's hull.
                    auto ancestor = source;
                    bool animated = false;
                    while (!ancestor.empty() && !parts.contains(ancestor))
                    {
                        animated |= td.mAnimatedPivots.contains(ancestor);
                        ancestor = td.mBones.at(ancestor).mParentLower;
                    }
                    if (ancestor != lower || !animated)
                        continue;
                    const auto& node = td.mBones.at(source);
                    osg::Matrixf inverse;
                    if (inverse.invert(node.mBindWorld))
                    {
                        children.push_back({ g, node.mOriginalName, part.mBindWorld * inverse });
                        for (auto pivot = source; pivot != lower; pivot = td.mBones.at(pivot).mParentLower)
                            if (td.mAnimatedPivots.contains(pivot) && liveBones.contains(pivot))
                                welded.emplace(pivot, static_cast<int>(i));
                    }
                }
                if (!children.empty())
                    part.mHullFit = std::make_shared<const CreatureHullFit>(CreatureHullFit{
                        std::move(localGroups), std::move(children), radius, thickness, simplify });

                // Volume-weighted COM, total volume, and bounding principal dimensions in bone-local space.
                float volSum = 0.f;
                osg::Vec3f com(0, 0, 0);
                std::vector<osg::Vec3f> allHullVerts;
                for (const auto& h : part.mHulls)
                {
                    volSum += h.mVolume;
                    com += h.mCenter * h.mVolume;
                    allHullVerts.insert(allHullVerts.end(), h.mVertices.begin(), h.mVertices.end());
                }
                part.mVolume = std::max(volSum, 1.f);
                part.mCenter = volSum > 1e-3f ? (com / volSum) : osg::Vec3f(0, 0, 0);

                const auto axes = creaturePrincipalAxes(allHullVerts, part.mCenter);
                osg::Vec3f primaryAxis = axes[0];
                // Prefer the true skeletal bone-to-child direction for joint frames/axes so bulky
                // muscular limbs, pauldrons, clawed feet, or winged forearms never tilt hinge axes
                // off the real anatomical bone segment (while mHulls keeps exact mesh geometry).
                bool axisFromSkeleton = false;
                if (childrenOf[i].size() == 1)
                {
                    osg::Vec3f seg = td.mBones.at(ordered[childrenOf[i][0]]).mBindWorld.getTrans() * invBind;
                    if (seg.normalize() > 4.f)
                    {
                        primaryAxis = seg;
                        axisFromSkeleton = true;
                    }
                }
                if (!axisFromSkeleton)
                {
                    // For terminal limbs (Forearm->Hand, Calf->Foot, etc.), check direct template children.
                    osg::Vec3f avgSub(0, 0, 0);
                    int subCount = 0;
                    for (const auto& [candLower, candNode] : td.mBones)
                    {
                        if (candNode.mParentLower == lower && td.mSkinBones.contains(candLower))
                        {
                            const osg::Vec3f p = candNode.mBindWorld.getTrans() * invBind;
                            if (p.length() > 4.f)
                            {
                                avgSub += p;
                                ++subCount;
                            }
                        }
                    }
                    if (subCount > 0)
                    {
                        avgSub /= static_cast<float>(subCount);
                        if (avgSub.normalize() > 4.f)
                        {
                            primaryAxis = avgSub;
                            axisFromSkeleton = true;
                        }
                    }
                }
                // Otherwise orient PCA primary axis distally (toward children or COM).
                if (!axisFromSkeleton)
                {
                    if (!childrenOf[i].empty())
                    {
                        osg::Vec3f avgChild(0, 0, 0);
                        for (int ch : childrenOf[i])
                            avgChild += td.mBones.at(ordered[ch]).mBindWorld.getTrans() * invBind;
                        avgChild /= static_cast<float>(childrenOf[i].size());
                        if (avgChild.length() > 1e-2f && (primaryAxis * avgChild) < 0.f)
                            primaryAxis = -primaryAxis;
                    }
                    else if (part.mCenter.length() > 1e-2f && (primaryAxis * part.mCenter) < 0.f)
                        primaryAxis = -primaryAxis;
                }

                float minA = 1e30f, maxA = -1e30f;
                float maxRad = 0.f;
                for (const auto& v : allHullVerts)
                {
                    const osg::Vec3f d = v - part.mCenter;
                    const float along = d * primaryAxis;
                    minA = std::min(minA, along);
                    maxA = std::max(maxA, along);
                    maxRad = std::max(maxRad, (d - primaryAxis * along).length());
                }
                const float halfSpan = std::max(0.5f * (maxA - minA), 1.f);
                part.mAxis = primaryAxis;
                part.mHasDistalBone = axisFromSkeleton || !childrenOf[i].empty();
                part.mRadius = std::max(maxRad * 0.78f, 1.2f);
                part.mHalfLength = std::max(halfSpan - part.mRadius, 0.1f);
                part.mIsRider = riderBones.contains(lower);
                part.mIsWing = containsAny(lower, { "wing" });
                // The Winged Twilight has no separate wing bones. Its fingers
                // stretch one membrane from the arm to the hip. Preserve the
                // normal elbow joint and only change how its cut skin is fitted.
                part.mCutMembrane = modelKey == "r\\wingedtwilight.nif" && containsAny(lower, { "upperarm", "forearm" });
                part.mIsAppendage = containsAny(lower, { "tail", "ponytail", "tent", "tongue", "antena", "antenna", "rudder" })
                    || (!part.mIsRider && archetype == CreatureArchetype::Arthropod && i > 0
                        && !containsAny(lower, { "head", "body", "thorax", "abdomen", "chair" }));
                part.mIsThin = (part.mHalfLength > part.mRadius * 5.2f)
                    || (archetype == CreatureArchetype::Aquatic && i > 0 && childrenOf[i].size() <= 1 && halfSpan > maxRad * 4.5f);

                // Derive natural bind-pose hinge axis for 2-link limb/wing/leg chains.
                if (part.mParent >= 0)
                {
                    const osg::Matrixf& parentBind = rig.mParts[part.mParent].mBindWorld;
                    const osg::Vec3f pPos = parentBind.getTrans();
                    const osg::Vec3f iPos = bNode.mBindWorld.getTrans();
                    osg::Vec3f tipPos = (part.mCenter + part.mAxis * halfSpan) * bNode.mBindWorld;
                    if (childrenOf[i].size() == 1)
                        tipPos = td.mBones.at(ordered[childrenOf[i][0]]).mBindWorld.getTrans();
                    osg::Vec3f v1 = iPos - pPos;
                    osg::Vec3f v2 = tipPos - iPos;
                    if (v1.normalize() > 2.f && v2.normalize() > 2.f)
                    {
                        osg::Vec3f bend = v1 ^ v2;
                        if (archetype == CreatureArchetype::Quadruped
                            && containsAny(lower, { "thigh", "upperarm", "shoulder", "hip", "upperleg" }))
                        {
                            const auto other = oppositeBone(lower);
                            if (!other.empty() && td.mBones.contains(other))
                            {
                                // The parent-to-hip offset runs sideways, not
                                // down the limb. Its cross product gave the
                                // broad swing to abduction. Paired joints give
                                // the lateral hinge axis even on rotated rigs.
                                osg::Vec3f lateral = iPos - td.mBones.at(other).mBindWorld.getTrans();
                                if (lateral.normalize() > 1e-4f)
                                    bend = lateral - v2 * (lateral * v2);
                            }
                        }
                        const float sinA = bend.normalize();
                        if (sinA > 0.16f && std::isfinite(sinA))
                        {
                            osg::Vec3f bendParent = osg::Matrixf::transform3x3(bend, osg::Matrixf::inverse(parentBind));
                            if (bendParent.normalize() > 1e-4f)
                            {
                                part.mBindBendAxisParent = bendParent;
                                part.mHasBendAxis = true;
                            }
                        }
                    }
                }

                assignJointLimits(part.mIsRider ? CreatureArchetype::Biped : archetype,
                    lower, part.mIsWing, part.mIsAppendage, part.mIsThin && !part.mIsRider,
                    part.mSwing1, part.mSwing2, part.mTwist);

                // A slender tapered link still belongs to the caudal chain.
                // The broad swing for isolated tendrils would let a single
                // vertebra absorb the curvature of the entire tail.
                // Keep articulated head frills, but do not classify them as caudal vertebrae.
                part.mIsTail = isTail(lower) && lower.find("ponytail") == std::string::npos;
                if (part.mIsTail && part.mParent >= 0 && rig.mParts[part.mParent].mIsTail)
                {
                    part.mSwing1 = 30.f;
                    part.mSwing2 = 30.f;
                    part.mTwist = 16.f;
                }

                const float massVolume = skinVolume > 0.f ? skinVolume : part.mVolume;
                const float worldVol = massVolume * meanScale * meanScale * meanScale;
                partWorldVolumes[i] = std::max(worldVol, 1.f);
                totalWorldVolume += partWorldVolumes[i];
            }

            // Sublinear total mass from real polyhedron volume, smoothed along parent-child chains
            // with healthy anatomical hierarchy (core heavier than distal extremities) so the solver's
            // PGS solver stays rock-solid and heavy boots/horns/wings never prop corpses upright.
            float totalMass = std::clamp(
                sHumanMass * std::pow(std::max(totalWorldVolume, 100.f) / sHumanVolume, 0.75f), 4.f, 400.f);
            if (archetype == CreatureArchetype::Aquatic && (flags & ESM::Creature::Flies))
                totalMass = std::min(totalMass, 75.f);
            else if (archetype == CreatureArchetype::Flyer)
                totalMass = std::min(totalMass, 45.f);
            else if (archetype == CreatureArchetype::Arthropod)
                totalMass = std::min(totalMass, 85.f);

            std::vector<float> worldMasses(rig.mParts.size(), 1.f);
            for (std::size_t i = 0; i < rig.mParts.size(); ++i)
                worldMasses[i] = std::clamp(totalMass * partWorldVolumes[i] / std::max(totalWorldVolume, 1.f), 0.6f, 160.f);

            if (isUprightBiped)
            {
                // Enforce core-dominant anatomical ratios on bipeds (prevents 42 kg Minotaur horn-blocks
                // or Draugr boots outweighing Pelvis/Spine1 and pinning legs upright).
                const float minPelvis = totalMass * 0.18f;
                const float minSpine = totalMass * 0.24f;
                const float maxHead = totalMass * 0.14f;
                worldMasses[0] = std::max(worldMasses[0], minPelvis);
                for (std::size_t i = 1; i < rig.mParts.size(); ++i)
                {
                    const std::string& lb = ordered[i];
                    if (lb == resolvedBiped["Bip01 Spine1"])
                        worldMasses[i] = std::max(worldMasses[i], minSpine);
                    else if (lb == resolvedBiped["Bip01 Head"])
                        worldMasses[i] = std::clamp(worldMasses[i], totalMass * 0.05f, maxHead);
                }
                for (std::size_t i = 1; i < rig.mParts.size(); ++i)
                {
                    const std::string& lb = ordered[i];
                    const float pMass = worldMasses[rig.mParts[i].mParent];
                    if (lb == resolvedBiped["Bip01 L Thigh"] || lb == resolvedBiped["Bip01 R Thigh"])
                        worldMasses[i] = std::clamp(worldMasses[i], pMass * 0.30f, pMass * 0.85f);
                    else if (lb == resolvedBiped["Bip01 L Calf"] || lb == resolvedBiped["Bip01 R Calf"])
                        worldMasses[i] = std::clamp(worldMasses[i], pMass * 0.30f, pMass * 0.65f);
                    else if (lb == resolvedBiped["Bip01 L UpperArm"] || lb == resolvedBiped["Bip01 R UpperArm"])
                        worldMasses[i] = std::clamp(worldMasses[i], pMass * 0.12f, pMass * 0.45f);
                    else if (lb == resolvedBiped["Bip01 L Forearm"] || lb == resolvedBiped["Bip01 R Forearm"])
                        worldMasses[i] = std::clamp(worldMasses[i], pMass * 0.25f, pMass * 0.70f);
                    else if (rig.mParts[i].mIsWing || rig.mParts[i].mIsAppendage)
                        worldMasses[i] = std::min(worldMasses[i], worldMasses[0] * 0.25f);
                }
            }
            else
            {
                const float minRootShare = (archetype == CreatureArchetype::Flyer || archetype == CreatureArchetype::Aquatic)
                    ? 0.45f : 0.28f;
                worldMasses[0] = std::max(worldMasses[0], totalMass * minRootShare);
                for (std::size_t i = 1; i < rig.mParts.size(); ++i)
                {
                    const auto& part = rig.mParts[i];
                    const float pMass = worldMasses[part.mParent];
                    const float rootMass = worldMasses[0];
                    if (part.mIsWing || part.mIsAppendage || archetype == CreatureArchetype::Arthropod
                        || archetype == CreatureArchetype::Flyer || archetype == CreatureArchetype::Aquatic)
                        worldMasses[i] = std::min(worldMasses[i], rootMass * 0.18f);
                    worldMasses[i] = std::clamp(worldMasses[i], std::max(0.5f, pMass / 6.f), pMass * 0.85f);
                }
            }

            // Renormalize to target totalMass while preserving the clean anatomical ratios.
            float massSum = 0.f;
            for (float wm : worldMasses)
                massSum += wm;
            const float normScale = massSum > 1e-3f ? (totalMass / massSum) : 1.f;
            for (const auto& name : td.mOrder)
                if (const auto found = welded.find(name); found != welded.end())
                {
                    const auto& node = td.mBones.at(name);
                    rig.mWeldedBones.push_back({ node.mOriginalName, found->second, node.mBindLocal });
                }

            rig.mTotalMass = 0.f;
            for (std::size_t i = 0; i < rig.mParts.size(); ++i)
            {
                const float worldMass = std::max(0.4f, worldMasses[i] * normScale);
                rig.mParts[i].mMass
                    = std::max(0.25f, worldMass / std::pow(partBoneScales[i], sCreatureMassScaleExponent));
                rig.mTotalMass += worldMass;
            }

            const bool animal = cutModel == CutModel::Automatic
                && (rig.mArchetype == CreatureArchetype::Quadruped || rig.mArchetype == CreatureArchetype::Generic);
            const bool humanoid = cutModel == CutModel::Humanoid
                || (cutModel == CutModel::Automatic && rig.mHumanoid.mHeight > 0.f);
            if (humanoid || animal)
            {
                for (const auto& name : td.mOrder)
                {
                    const auto& node = td.mBones.at(name);
                    auto& bind = rig.mBind;
                    int owner = -1;
                    if (const auto part = std::find(ordered.begin(), ordered.end(), name); part != ordered.end())
                        owner = static_cast<int>(part - ordered.begin());
                    else if (const auto merged = welded.find(name); merged != welded.end())
                        owner = merged->second;
                    else if (rig.mSkinRoot && rig.mSkinRoot->mBone == node.mOriginalName)
                        owner = 0;
                    else if (const auto parent = bind.find(node.mParentLower); parent != bind.end())
                    {
                        owner = parent->second.mOwner;
                        // The last two tail joints of TR cattle contribute
                        // to the skin but never have the largest weight.
                        // They share a hull with the preceding link. Keep
                        // their relative pose when restoring that hull.
                        if (owner >= 0 && node.mInfluencesSkin && td.mAnimatedPivots.contains(name)
                            && liveBones.contains(name))
                            rig.mWeldedBones.push_back({ node.mOriginalName, owner, node.mBindLocal });
                    }
                    bind.emplace(name, CreatureRig::BindBone{ node.mBindWorld, owner });
                }
                // Some permanent meshes (TR draugr forearms) are bound
                // to an equipment attachment. It has no body of its own,
                // but a death animation can turn it between save and load.
                // Keep its local transform with the other welded links.
                for (const auto& [name, node] : td.mAttachments)
                {
                    if (!node.mCarriesMesh)
                        continue;
                    const auto parent = rig.mBind.find(node.mParent);
                    if (parent != rig.mBind.end() && parent->second.mOwner >= 0)
                        rig.mWeldedBones.push_back({ node.mName, parent->second.mOwner, node.mLocal });
                }
                // Resolve visual pivots first. The toes can be welded to a
                // physical paw even when they define the weight-bearing axis.
                if (animal)
                    rig.mAnimalCuts = CreatureCuts::build(rig, animation);
                if (!humanoid && !rig.mAnimalCuts.mMask)
                {
                    rig.mBind.clear();
                    return { RigBuildStatus::Built, std::move(rig) };
                }
                rig.mSections = CreatureSections::measure(rig);
                rig.mSections.mSharedHem = !rig.mAnimalCuts.mMask && td.mSharedHem;
            }
            return { RigBuildStatus::Built, std::move(rig) };
        }

        struct KnownModelPolicy
        {
            bool canDecapitate = true;
            bool canBisect = true;
            bool canSeverArms = true;
            bool canSeverLegs = true;
        };

        // Verified upright fleshy humanoid creature models from Morrowind + Tribunal + Bloodmoon + TR.
        const std::map<std::string, KnownModelPolicy, std::less<>>& knownFleshyHumanoids()
        {
            static const std::map<std::string, KnownModelPolicy, std::less<>> models = {
                // Bosses and deities
                { "r\\lordvivec.nif", {} },
                { "r\\almelexia.nif", {} },
                { "r\\almelexia_warrior.nif", {} },
                { "r\\dagothr.nif", {} },
                { "r\\hircine.nif", {} },
                // Humanoid daedra
                { "r\\dremora.nif", {} },
                { "r\\golden saint.nif", {} },
                { "r\\scamp_fetch.nif", {} },
                { "r\\daedroth.nif", {} },
                { "r\\wingedtwilight.nif", {} },
                { "r\\hunger.nif", {} },
                // Sixth House & corprus
                { "r\\ashslave.nif", {} },
                { "r\\ashzombie.nif", {} },
                { "r\\ashghoul.nif", {} },
                { "r\\ascendedsleeper.nif", { true, true, true, false } }, // floating robe, dummy leg bones
                { "r\\ashvampire.nif", {} },
                { "r\\lame_corprus.nif", { false, true, true, true } }, // dummy Bip01 Head bone
                { "r\\corprus_stalker.nif", {} },
                // Fleshy undead & others
                { "r\\bonewalker.nif", {} },
                { "r\\greatbonewalker.nif", {} },
                { "r\\cr_draugr.nif", {} },
                { "r\\draugrlord.nif", {} },
                { "r\\goblin01.nif", {} },
                { "r\\goblin02.nif", {} },
                { "r\\goblin03.nif", {} },
                { "r\\udyrfrykte.nif", {} },
                { "wolf\\skinnpc.nif", {} },
                // Aliased Bip01 humanoids
                { "r\\iceminion.nif", {} },
                // Verified Tamriel Rebuilt / Project Tamriel fleshy humanoids
                { "pc\\cr\\pc_minotaur_01.nif", {} },
                { "pc\\cr\\pc_minotaur_02.nif", {} },
                { "sky\\r\\sky_draugr_axeman.nif", {} },
                { "sky\\r\\sky_draugrlord.nif", {} },
                { "sky\\r\\sky_giant.nif", {} },
                { "sky\\r\\sky_goblinthr_01.nif", {} },
                { "sky\\r\\sky_hagraven_01.nif", {} },
                { "sky\\r\\sky_wereboar_01.nif", {} },
                { "sky\\r\\sky_werewolf_01.nif", {} },
                { "tr\\cr\\tr_cr_daedroth_mrch.nif", {} },
                { "tr\\cr\\tr_cr_devourer_01.nif", {} },
                { "tr\\cr\\tr_cr_herne_01.nif", {} },
                { "tr\\cr\\tr_cr_morphoid_01.nif", {} },
                { "tr\\cr\\tr_cr_nocturnal_01.nif", {} },
                { "tr\\cr\\tr_cr_nocturnal_02.nif", {} },
                { "tr\\cr\\tr_cr_seducer_01.nif", {} },
                { "tr\\cr\\tr_cr_seducerdark_02.nif", {} },
                { "tr\\cr\\tr_dremora.nif", {} },
                { "tr\\cr\\tr_dremora_archer.nif", {} },
                { "tr\\cr\\tr_dremora_caster.nif", {} },
                { "tr\\cr\\tr_goblin_blind_01.nif", {} },
                { "tr\\cr\\tr_goblin_blind_02.nif", {} },
                { "tr\\cr\\tr_goblin_blind_03.nif", {} },
                { "tr\\cr\\tr_goblin_blind_04.nif", {} },
                { "tr\\cr\\tr_goblinshaman.nif", {} },
                { "tr\\cr\\tr_troll_armor_01.nif", {} },
                { "tr\\cr\\tr_troll_armor_02.nif", {} },
                { "tr\\cr\\tr_troll_armor_03.nif", {} },
                { "tr\\cr\\tr_troll_armor_04.nif", {} },
                { "tr\\cr\\tr_troll_cave01.nif", {} },
                { "tr\\cr\\tr_troll_cave02.nif", {} },
                { "tr\\cr\\tr_troll_cave03.nif", {} },
                { "tr\\cr\\tr_troll_cave04.nif", {} },
                { "tr\\cr\\tr_troll_frost01.nif", {} },
                { "tr\\cr\\tr_troll_frost02.nif", {} },
                { "tr\\cr\\tr_troll_frost03.nif", {} },
                { "tr\\cr\\tr_troll_frost04.nif", {} },
                { "tr\\cr\\tr_vermai.nif", {} },
                { "tr\\cr\\tr_vermai_helmet.nif", {} },
                { "tr\\cr\\tr_vile_dae_c.nif", {} },
                { "tr\\cr\\tr_xivilai.nif", {} },
            };
            return models;
        }

        // Known non-flesh or composite-skeleton models excluded from dismemberment.
        const std::set<std::string, std::less<>>& dismemberBlacklist()
        {
            static const std::set<std::string, std::less<>> blocked = {
                "r\\atronach_fire.nif",
                "r\\atronach_frost.nif",
                "r\\atronach_storm.nif",
                "r\\ancestorghost.nif",
                "r\\dwarvenspecter.nif",
                "r\\skeleton.nif",
                "r\\liche.nif",
                "r\\liche_king.nif",
                "r\\spriggan.nif",
                "r\\steam_centurions.nif",
                "r\\centurion_sphere.nif",
                "r\\centurion_spider.nif",
                "r\\fabricant.nif",
                "r\\fabricant_hulking.nif",
                "r\\fabricant_imperfect.nif",
                "r\\kwama warior.nif",
                "r\\kwama queen.nif",
                "r\\kwama worker.nif",
                "r\\kwama forager.nif",
                "r\\icemraider.nif",
                "r\\bonelord.nif",
                "r\\byagram.nif",
                "r\\heart_akulakhan.nif",
                "r\\hircine_bear_larger.nif",
                "r\\hircinewolf.nif",
                "r\\clannfear_daddy.nif",
                "r\\frostgiant.nif",
                "r\\ice troll.nif",
                "pc\\cr\\pc_sload_01.nif",
                "pc\\cr\\pc_spriggan.nif",
                "pc\\cr\\pc_wraith_01.nif",
                "pc\\cr\\pc_wraith_02.nif",
                "tr\\cr\\tr_monarch_flame.nif",
                "tr\\cr\\tr_monarch_frost.nif",
                "tr\\cr\\tr_storm_tyrant.nif",
            };
            return blocked;
        }
    }

    float CreatureRig::kickScale(float actorScale) const
    {
        const float mass = mTotalMass * std::pow(std::max(actorScale, .01f), sCreatureMassScaleExponent);
        return std::clamp(std::pow(sHumanMass / std::max(mass, 1.f), 0.85f), .16f, 1.f);
    }

    std::vector<std::string> humanoidBoneCandidates(std::string_view canonical)
    {
        std::vector<std::string> out;
        out.emplace_back(canonical);
        if (Misc::StringUtils::ciEqual(canonical, "Bip01 Head"))
        {
            out.emplace_back("Bip01 Head nolook");
            out.emplace_back("Bip01 Head1");
            out.emplace_back("Bip01 BoneHead");
            out.emplace_back("Bone Head");
        }
        else if (Misc::StringUtils::ciEqual(canonical, "Bip01 Neck"))
            out.emplace_back("Bip01 Neck1");
        else if (Misc::StringUtils::ciEqual(canonical, "Bip01 Spine1"))
            out.emplace_back("Bip01 Spjne1");
        else if (Misc::StringUtils::ciEqual(canonical, "Bip01 L Forearm"))
            out.emplace_back("Bip01 LA_L");
        out.push_back("B_" + std::string(canonical));
        return out;
    }

    std::string resolveHumanoidBoneName(const MWRender::Animation& animation, std::string_view canonical, bool readOnly)
    {
        for (const auto& candidate : humanoidBoneCandidates(canonical))
            if (readOnly ? animation.tryGetBoneWorldMatrixReadOnly(candidate) : animation.getBoneWorldMatrix(candidate))
                return candidate;
        return {};
    }

    DismemberCapabilities classifyDismemberment(
        const MWWorld::Ptr& ptr, const MWRender::Animation* animation, CutUse use, bool computeScale, bool readOnly)
    {
        DismemberCapabilities caps;
        if (ptr.isEmpty() || !animation || ptr == MWMechanics::getPlayer())
            return caps;

        const auto computeTorsoScale = [&](const CreatureRig* rig = nullptr) {
            const std::string pName = resolveHumanoidBoneName(*animation, "Bip01 Pelvis", readOnly);
            const std::string nName = resolveHumanoidBoneName(*animation, "Bip01 Neck", readOnly);
            if (!pName.empty() && !nName.empty())
            {
                // A bisected corpse may have its upper body in a different
                // cell. Its arm thickness still follows the intact model.
                if (rig && use == CutUse::Rebuild)
                {
                    const auto p = rig->mBind.find(Misc::StringUtils::lowerCase(pName));
                    const auto n = rig->mBind.find(Misc::StringUtils::lowerCase(nName));
                    if (p != rig->mBind.end() && n != rig->mBind.end())
                    {
                        const float length = (n->second.mWorld.getTrans() - p->second.mWorld.getTrans()).length();
                        const auto* node = ptr.getRefData().getBaseNode();
                        const float scale = node ? node->getScale().x() : ptr.getCellRef().getScale();
                        if (std::isfinite(length) && length > 5.f && std::isfinite(scale) && scale > 0.f)
                            return std::clamp(length * scale / 45.f, .5f, 3.f);
                    }
                }
                const auto p = readOnly ? animation->tryGetBoneWorldMatrixReadOnly(pName)
                                        : animation->getBoneWorldMatrix(pName);
                const auto n = readOnly ? animation->tryGetBoneWorldMatrixReadOnly(nName)
                                        : animation->getBoneWorldMatrix(nName);
                if (p && n)
                {
                    const float len = (n->getTrans() - p->getTrans()).length();
                    if (std::isfinite(len) && len > 5.f)
                        return std::clamp(len / 45.f, 0.5f, 3.f);
                }
            }
            return 1.f;
        };

        if (ptr.getClass().isNpc())
        {
            caps.allowed = true;
            caps.canDecapitate = true;
            caps.canBisect = true;
            caps.canSeverArms = true;
            const auto* actor = dynamic_cast<const MWRender::ActorAnimation*>(animation);
            caps.canSeverLegs = use == CutUse::Rebuild || !actor || actor->canSeverLegs();
            if (computeScale)
                caps.torsoScale = computeTorsoScale();
            return caps;
        }

        if (ptr.getType() != ESM::Creature::sRecordId)
            return caps;

        const auto* record = ptr.get<ESM::Creature>()->mBase;
        if (!record)
            return caps;
        if (record->mBloodType != 0)
            return caps;
        const unsigned flags = record->mFlags;
        if (flags & ESM::Creature::Flies)
            return caps;
        if ((flags & ESM::Creature::Swims) && !(flags & ESM::Creature::Walks) && !(flags & ESM::Creature::Bipedal))
            return caps;

        const std::string key = rigKey(record->mModel.getOriginal());
        if (dismemberBlacklist().contains(key))
            return caps;

        const auto* rig = readOnly ? tryFindCachedCreatureRig(ptr).mRig : findCreatureRig(ptr);
        if (!rig)
            return caps;

        const auto* node = ptr.getRefData().getBaseNode();
        const float rawScale = node ? node->getScale().x() : ptr.getCellRef().getScale();
        const float scale = (std::isfinite(rawScale) && rawScale > 0.f) ? rawScale : 1.f;
        const auto sized = [&]() {
            // Size gates govern a new cut, never reconstruction of an
            // existing wound (including a pose imported from 0.5.2).
            const unsigned mask = use == CutUse::New ? rig->mSections.available(scale) : 63u;
            caps.canSeverLegs &= (mask & 3u) == 3u;
            caps.canSeverArms &= (mask & 12u) == 12u;
            caps.canDecapitate &= (mask & 16u) != 0;
            caps.canBisect &= (mask & 32u) != 0;
            caps.allowed = caps.mask() != 0;
            return caps;
        };
        if (const auto found = knownFleshyHumanoids().find(key); found != knownFleshyHumanoids().end())
        {
            caps.canDecapitate = found->second.canDecapitate;
            caps.canBisect = found->second.canBisect;
            caps.canSeverArms = found->second.canSeverArms;
            caps.canSeverLegs = found->second.canSeverLegs;
            if (computeScale)
                caps.torsoScale = computeTorsoScale(rig);
            return sized();
        }

        // The same mesh can back a living animal and an undead variant.
        // Eligibility is per record, while the joint mapping is per model.
        if (const unsigned cuts = rig->mAnimalCuts.mMask)
        {
            if (record->mData.mType == ESM::Creature::Undead || key.find("undead") != std::string::npos
                || key.find("skeleton") != std::string::npos)
                return caps;
            caps.animal = rig;
            caps.canDecapitate = cuts & 16u;
            caps.canBisect = cuts & 32u;
            caps.canSeverLegs = (cuts & 3u) == 3u;
            caps.canSeverArms = (cuts & 12u) == 12u;
            caps.torsoScale = std::clamp(rig->mBodyExtent * scale / 130.f, .25f, 4.f);
            return sized();
        }
        if (!rig->mHumanoid.fits(scale))
            return caps;

        caps.canDecapitate = true;
        caps.canBisect = true;
        caps.canSeverArms = true;
        caps.canSeverLegs = true;
        caps.torsoScale = std::clamp(rig->mHumanoid.mSpine * scale / 45.f, .5f, 3.f);
        return sized();
    }

    bool CreatureRig::hasScatteredMeshes(const MWRender::Animation& animation) const
    {
        for (const auto& bone : mWeldedBones)
        {
            const auto* node = dynamic_cast<const osg::MatrixTransform*>(animation.getNode(bone.mBone));
            if (!node)
                continue;
            const auto& part = mParts[bone.mParent];
            const auto offset = bone.mBindLocal.getTrans();
            const auto motion = osg::Vec3f(node->getMatrix().getTrans()) - offset;
            if (motion.length() > offset.length() + 2.f * (part.mRadius + part.mHalfLength))
                return true;
        }
        return false;
    }

    std::vector<CreatureHull> CreatureRigPart::fitCutHulls(std::vector<osg::Vec3f> vertices) const
    {
        std::sort(vertices.begin(), vertices.end());
        vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());
        if (vertices.empty())
            return {};
        // Spatial clustering can isolate a sliver of membrane and let it
        // rotate through a one-sided floor. Keep one closed hull per link.
        if (mCutMembrane)
            return { computeConvexHull(vertices, sMinHullThickness, true) };
        const float thickness = std::clamp(mRadius * .08f, .4f, sMinHullThickness);
        // A clip may leave only one triangle or edge on this link. Let
        // the principal-axis padding give it volume at the actual rim.
        // Keeping the intact limb here can put it through the floor on load.
        if (vertices.size() < 4)
            return { computeConvexHull(vertices, thickness) };
        std::vector<LocalGroup> groups(1);
        groups.front().mPoints = std::move(vertices);
        return buildPartHulls(groups, mRadius, thickness, false);
    }

    std::vector<CreatureRigPart::HullTransform> CreatureRigPart::captureHullPose(
        const MWRender::Animation* animation) const
    {
        if (!mHullFit || !animation)
            return {};
        const auto* owner = animation->getNode(mBone);
        if (!owner)
            return {};

        // Evaluate each welded child in its parent's local frame. Taking
        // the relative path avoids subtracting two large world positions
        // on the mainland. No live node or pose is kept in the model cache.
        std::vector<HullTransform> pose;
        pose.reserve(mHullFit->mChildren.size());
        for (const auto& child : mHullFit->mChildren)
        {
            const auto* node = animation->getNode(child.mBone);
            if (!node)
                continue;
            const auto paths = node->getParentalNodePaths();
            if (paths.empty())
                continue;
            const auto& path = paths.front();
            const auto it = std::find(path.begin(), path.end(), owner);
            if (it == path.end())
                continue;
            const auto local = SceneUtil::computeLocalToWorldUnmasked(osg::NodePath(it + 1, path.end()));
            pose.push_back({ child.mGroup, child.mPartToBone * osg::Matrixf(local) });
        }
        return pose;
    }

    std::vector<CreatureHull> CreatureRigPart::fitAnimatedHulls(
        std::span<const HullTransform> pose, osg::Vec3f& center) const
    {
        if (pose.empty() || !mHullFit)
            return {};
        const auto& fit = *mHullFit;
        auto groups = fit.mGroups;
        float movement2 = 0.f;
        for (const auto& [group, deform] : pose)
        {
            for (auto& point : groups[group].mPoints)
            {
                const osg::Vec3f posed = point * deform;
                if (!isFiniteVec(posed))
                    return {};
                movement2 = std::max(movement2, (posed - point).length2());
                point = posed;
            }
        }
        // Keep the cached hull for changes smaller than its contact skin.
        if (movement2 < .25f * fit.mMinThickness * fit.mMinThickness)
            return {};

        auto hulls = buildPartHulls(groups, fit.mFallbackRadius, fit.mMinThickness, fit.mSimplify);
        osg::Vec3f weighted;
        float volume = 0.f;
        for (const auto& hull : hulls)
        {
            weighted += hull.mCenter * hull.mVolume;
            volume += hull.mVolume;
        }
        if (volume <= 1.e-3f || !std::isfinite(volume) || !isFiniteVec(weighted))
            return {};
        center = weighted / volume;
        return hulls;
    }

    namespace
    {
        struct CreatureRigCacheState
        {
            std::mutex mMutex;
            std::map<std::string, std::optional<CreatureRig>, std::less<>> mCache;
            std::map<std::string, unsigned, std::less<>> mTransientFailures;
            bool mHooked = false;
        };

        CreatureRigCacheState& creatureRigCacheState()
        {
            static CreatureRigCacheState state;
            return state;
        }
    }

    CachedCreatureRigResult tryFindCachedCreatureRig(const MWWorld::Ptr& ptr)
    {
        if (ptr.isEmpty() || ptr.getType() != ESM::Creature::sRecordId)
            return { CachedCreatureRigStatus::Unsupported, nullptr };
        const auto* record = ptr.get<ESM::Creature>()->mBase;
        if (!record || record->mModel.empty())
            return { CachedCreatureRigStatus::Unsupported, nullptr };
        const std::string key = rigKey(record->mModel.getOriginal());
        if (key == "r\\heart_akulakhan.nif")
            return { CachedCreatureRigStatus::Unsupported, nullptr };

        auto& state = creatureRigCacheState();
        std::lock_guard lock(state.mMutex);
        if (const auto it = state.mCache.find(key); it != state.mCache.end())
        {
            if (it->second)
                return { CachedCreatureRigStatus::Ready, &*it->second };
            return { CachedCreatureRigStatus::Unsupported, nullptr };
        }
        return { CachedCreatureRigStatus::Uncached, nullptr };
    }

    const CreatureRig* findCreatureRig(const MWWorld::Ptr& ptr, bool* buildBudget)
    {
        if (ptr.isEmpty() || ptr.getType() != ESM::Creature::sRecordId)
            return nullptr;
        const auto* record = ptr.get<ESM::Creature>()->mBase;
        if (!record || record->mModel.empty())
            return nullptr;
        const std::string key = rigKey(record->mModel.getOriginal());
        // Scripted set piece whose death is part of a quest scene.
        if (key == "r\\heart_akulakhan.nif")
            return nullptr;

        auto& state = creatureRigCacheState();
        {
            std::lock_guard lock(state.mMutex);
            if (!state.mHooked)
            {
                state.mHooked = true;
                PhysicsSystemHelpers::Runtime::addShutdownHook([] {
                    auto& cache = creatureRigCacheState();
                    std::lock_guard guard(cache.mMutex);
                    cache.mCache.clear();
                    cache.mTransientFailures.clear();
                });
            }
            if (const auto it = state.mCache.find(key); it != state.mCache.end())
                return it->second ? &*it->second : nullptr;
        }

        const auto world = MWBase::Environment::get().getWorld();
        if (!world)
            return nullptr;
        const auto* animation = world->getAnimation(ptr);
        if (!animation)
            return nullptr;

        if (buildBudget)
        {
            if (!*buildBudget)
                return nullptr; // Retry next sampling frame; do not cache a deferred model as unsupported.
            *buildBudget = false;
        }
        const CutModel cutModel = dismemberBlacklist().contains(key) ? CutModel::Excluded
            : knownFleshyHumanoids().contains(key) ? CutModel::Humanoid : CutModel::Automatic;
        RigBuildResult built = buildRuntimeCreatureRig(ptr, *animation, key, cutModel);

        std::lock_guard lock(state.mMutex);
        if (built.mStatus == RigBuildStatus::TransientFailure)
        {
            constexpr unsigned maxTransientRetries = 3;
            if (++state.mTransientFailures[key] < maxTransientRetries)
                return nullptr;
            state.mTransientFailures.erase(key);
            state.mCache.emplace(key, std::nullopt);
            return nullptr;
        }
        state.mTransientFailures.erase(key);
        auto [it, inserted] = state.mCache.emplace(key, std::move(built.mRig));
        if (inserted && it->second)
        {
            std::size_t totalHulls = 0;
            for (const auto& p : it->second->mParts)
                totalHulls += p.mHulls.size();
            static constexpr const char* archetypeNames[] = { "biped", "quadruped", "arthropod", "flyer", "aquatic", "generic" };
            Log(Debug::Info) << "Built geometry-driven creature ragdoll rig for " << key
                             << " (archetype=" << archetypeNames[static_cast<int>(it->second->mArchetype)]
                             << ", parts=" << it->second->mParts.size()
                             << ", hulls=" << totalHulls
                             << ", mass=" << it->second->mTotalMass << ")";
        }
        return it->second ? &*it->second : nullptr;
    }
}
