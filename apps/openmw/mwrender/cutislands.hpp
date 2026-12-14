#ifndef OPENMW_MWRENDER_CUTISLANDS_H
#define OPENMW_MWRENDER_CUTISLANDS_H

#include <algorithm>
#include <array>
#include <numeric>
#include <span>
#include <utility>
#include <vector>

#include <osg/Vec3f>

namespace MWRender
{
    // One skin can cover the entire animal. The same plane through a folded
    // leg can also slice the belly, the other leg and the tail. Split the
    // mesh graph at that plane first. A contour is a cut only where its
    // two connected patches belong to opposite sides of the actual joint.
    class CutIslands
    {
        std::vector<std::pair<unsigned, unsigned>> mEdges;
        std::vector<unsigned> mRoots;
        std::vector<float> mVotes;
        std::vector<bool> mPositive;

        unsigned root(unsigned i)
        {
            while (mRoots[i] != i)
            {
                mRoots[i] = mRoots[mRoots[i]];
                i = mRoots[i];
            }
            return i;
        }

        void partition(std::span<const osg::Vec3f> vertices, const osg::Vec3f& center, const osg::Vec3f& normal,
            std::span<const unsigned> protectedRegions = {})
        {
            std::iota(mRoots.begin(), mRoots.end(), 0u);
            for (std::size_t i = 0; i < vertices.size(); ++i)
                mPositive[i] = (vertices[i] - center) * normal >= 0.f;
            for (const auto& [a, b] : mEdges)
                if (mPositive[a] == mPositive[b]
                    || (!protectedRegions.empty() && (protectedRegions[a] & protectedRegions[b])))
                {
                    const unsigned x = root(a), y = root(b);
                    mRoots[std::max(x, y)] = std::min(x, y);
                }
        }

        void assign(unsigned bit, std::span<unsigned> regions, const auto& vote)
        {
            std::fill(mVotes.begin(), mVotes.end(), 0.f);
            for (unsigned i = 0; i < mRoots.size(); ++i)
                mVotes[root(i)] += vote(i);
            for (unsigned i = 0; i < mRoots.size(); ++i)
                if (mVotes[root(i)] > 0.f)
                    regions[i] |= bit;
        }

    public:
        CutIslands(std::span<const osg::Vec3f> vertices, std::span<const std::array<unsigned, 3>> triangles)
            : mRoots(vertices.size())
            , mVotes(vertices.size())
            , mPositive(vertices.size())
        {
            mEdges.reserve(triangles.size() * 3);
            // Rejoin the duplicated vertices at UV seams and hard normals
            // for connectivity only. Keep the original attributes when clipping.
            std::iota(mRoots.begin(), mRoots.end(), 0u);
            std::sort(mRoots.begin(), mRoots.end(), [&](auto i, auto j) { return vertices[i] < vertices[j]; });
            for (std::size_t k = 1; k < mRoots.size(); ++k)
                if (vertices[mRoots[k - 1]] == vertices[mRoots[k]])
                    mEdges.emplace_back(mRoots[k - 1], mRoots[k]);
            for (const auto& t : triangles)
                if (t[0] < vertices.size() && t[1] < vertices.size() && t[2] < vertices.size())
                    for (int j = 0; j < 3; ++j)
                        mEdges.emplace_back(t[j], t[(j + 1) % 3]);
        }

        // A robe may bridge the shins through several rows of vertices
        // weighted to the pelvis. Boots sharing a drawable are separate
        // islands and a seam at the hips is above this plane.
        bool joinsShins(std::span<const osg::Vec3f> vertices, const osg::Vec3f& knees, const osg::Vec3f& down,
            std::span<const unsigned char> sides)
        {
            partition(vertices, knees, down);
            std::vector<unsigned char> owners(vertices.size());
            for (unsigned i = 0; i < vertices.size(); ++i)
                if (mPositive[i] && (owners[root(i)] |= sides[i]) == 3)
                    return true;
            return false;
        }

        void classify(std::span<const osg::Vec3f> vertices, const osg::Vec3f& center, const osg::Vec3f& normal,
            std::span<const float> detachedWeights, unsigned bit, std::span<unsigned> regions,
            std::span<const float> joint = {}, std::span<const unsigned> protectedRegions = {},
            float jointRadius = 0.f)
        {
            partition(vertices, center, normal, protectedRegions);
            std::vector<bool> allowJoint;
            if (jointRadius > 0.f && !joint.empty())
            {
                // A distant backward-flaring appendage weighted purely to the
                // detached head/limb (e.g. a Clannfear's frill, horns, or braids)
                // must not be chopped onto the stump merely because it extends
                // behind the cut plane. Only demote negative-side islands that
                // touch proximal/body weights or lie within the joint itself.
                std::vector<bool> hasProximal(mRoots.size(), false);
                std::vector<bool> nearCenter(mRoots.size(), false);
                std::vector<float> jointSum(mRoots.size(), 0.f);
                std::vector<float> detachedSum(mRoots.size(), 0.f);
                const float radius2 = jointRadius * jointRadius;
                for (unsigned i = 0; i < mRoots.size(); ++i)
                {
                    if (mPositive[i])
                        continue;
                    const unsigned r = root(i);
                    if (detachedWeights[i] < .99f)
                        hasProximal[r] = true;
                    if ((vertices[i] - center).length2() <= radius2)
                        nearCenter[r] = true;
                    jointSum[r] += joint[i];
                    detachedSum[r] += detachedWeights[i];
                }
                allowJoint.assign(mRoots.size(), false);
                for (unsigned r = 0; r < mRoots.size(); ++r)
                    allowJoint[r] = hasProximal[r] || (nearCenter[r] && jointSum[r] >= .5f * detachedSum[r]);
            }
            assign(bit, regions, [&](unsigned i) {
                const bool applyJoint = !mPositive[i] && !joint.empty()
                    && (allowJoint.empty() || allowJoint[root(i)]);
                const float proximal = applyJoint ? joint[i] : 0.f;
                return detachedWeights[i] - proximal - .5f;
            });
        }

        void classifyVotes(std::span<const osg::Vec3f> vertices, const osg::Vec3f& center, const osg::Vec3f& normal,
            std::span<const float> votes, unsigned bit, std::span<unsigned> regions)
        {
            partition(vertices, center, normal);
            assign(bit, regions, [&](unsigned i) { return votes[i]; });
        }
    };
}

#endif
