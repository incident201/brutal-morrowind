#ifndef OPENMW_MWWORLD_DETACHEDFRAGMENT_H
#define OPENMW_MWWORLD_DETACHEDFRAGMENT_H

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

#include <osg/Vec3f>

namespace MWWorld
{
    // Gameplay needs cut flags even during assembly, before the next
    // rendered pose. Keep this independent of mesh and contact diagnostics.
    struct RagdollStatus
    {
        bool mExists = false;
        bool mHeadDetached = false;
        bool mTorsoDetached = false;
        unsigned mLimbsMask = 0;
        std::size_t mParts = 0;
    };

    // Detailed diagnostics use physical link order, also used for impulses.
    // Two creatures with the same link count can have different skeletons.
    struct RagdollState
    {
        struct Bone
        {
            std::string mName;
            osg::Vec3f mPhysics;
            osg::Vec3f mRendered;
        };

        std::size_t mParts = 0;
        float mJointError = 0;
        float mRetainedBodyBottom = 0;
        bool mWallPinned = false;
        bool mWallPinCarrying = false;
        std::size_t mWallPinPart = 0;
        osg::Vec3f mWallPinPos;
        std::vector<Bone> mBones;
    };

    // Shared by distance and visibility queries. Keep this a project-owned type:
    // osgAnimation exports vector<pair<unsigned, float>> on Windows, so using that
    // specialization here causes duplicate STL symbols when linking the engine.
    struct DetachedFragmentValue
    {
        unsigned fragment;
        float value;
    };

    using DetachedFragmentValues = std::vector<DetachedFragmentValue>;

    inline float actorFade(float distance, float range)
    {
        if (distance >= range)
            return 0.f;
        const float start = range * .9f;
        return std::clamp((range - distance) / (range - start), 0.f, 1.f);
    }
}

#endif
