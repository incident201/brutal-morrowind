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
            std::span<const float> joint = {}, std::span<const unsigned> protectedRegions = {})
        {
            partition(vertices, center, normal, protectedRegions);
            std::fill(mVotes.begin(), mVotes.end(), 0.f);
            for (unsigned i = 0; i < vertices.size(); ++i)
            {
                const float proximal = !mPositive[i] && !joint.empty() ? joint[i] : 0.f;
                mVotes[root(i)] += detachedWeights[i] - proximal - .5f;
            }
            bool detached = false;
            for (unsigned i = 0; i < vertices.size(); ++i)
                if (mVotes[root(i)] > 0.f)
                {
                    regions[i] |= bit;
                    detached = true;
                }

            // A foreleg or paw can begin with a ring weighted entirely
            // to its parent (e.g. the muskrat). When protecting that ring
            // erased the whole limb, use the actual plane on this skin.
            // No bits have been assigned for it yet. Waist partitions
            // have no joint weights and keep their separate seam rules.
            if (!detached && !joint.empty() && !protectedRegions.empty())
                classify(vertices, center, normal, detachedWeights, bit, regions, joint);
        }
    };
}

#endif
