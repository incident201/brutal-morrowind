#ifndef OPENMW_MWPHYSICS_CREATURECUTS_H
#define OPENMW_MWPHYSICS_CREATURECUTS_H

#include <array>
#include <bit>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <osg/Vec3f>

namespace MWRender
{
    class Animation;
}

namespace MWPhysics
{
    struct CreatureRig;

    struct CreatureSections
    {
        // The narrowest diameter across each unposed section, before
        // applying the individual creature reference's scale.
        std::array<float, 6> mWidths{};

        // An adjusted plane in the authored skeleton, shared by the
        // thickness test and the renderer. Offset is in model units.
        struct Fit
        {
            osg::Vec3f mNormal;
            float mOffset;
        };
        std::optional<Fit> mWaistFit, mNeckFit;
        bool mSharedHem = false;
        static CreatureSections measure(const CreatureRig& rig);
        unsigned available(float scale) const;
    };

    // Animal skeletons often have a different number of spine and neck
    // links, and may weld a foot to its calf. Resolve the visible bones
    // and the physical joint together once, on the unposed model.
    struct CreatureCuts
    {
        struct Joint
        {
            int mPart = -1; // physical child of the Jolt constraint
            std::string mParent; // visual pivot, possibly welded
            std::string mNext; // end of the segment that defines the cut axis
        };

        unsigned mMask = 0;
        std::array<Joint, 6> mJoints;
        std::vector<unsigned> mZones;

        const Joint& joint(unsigned bit) const { return mJoints[std::countr_zero(bit)]; }
        static CreatureCuts build(const CreatureRig& rig, const MWRender::Animation& animation);
        int hitPart(const CreatureRig& rig, std::string_view bone) const;
        unsigned contact(const CreatureRig& rig, const MWRender::Animation& animation, const osg::Vec3f& point,
            int part, unsigned allowedMask = 63u) const;
        bool aimedHeadContact(const CreatureRig& rig, const MWRender::Animation& animation,
            const osg::Vec3f& hitPos, const osg::Vec3f& aimOrigin, const osg::Vec3f& aimDir,
            const osg::Vec3f* sweepFrom = nullptr, const osg::Vec3f* sweepTo = nullptr) const;
    };
}

#endif
