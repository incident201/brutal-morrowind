#ifndef OPENMW_MWRENDER_PLAYERSHADOW_H
#define OPENMW_MWRENDER_PLAYERSHADOW_H

#include "animation.hpp"

#include <osg/observer_ptr>

#include <array>
#include <vector>

namespace MWRender
{
    class NpcAnimation;

    // Both source skeletons and the caster belong to the same first-person view.
    // Rebuild this binding whenever the view is rebuilt. Equipment can change independently.
    class PlayerShadowPose
    {
        using Bone = osg::MatrixTransform;

        struct Copy
        {
            osg::observer_ptr<const Bone> mSource;
            osg::observer_ptr<Bone> mTarget;
        };

        struct Arm
        {
            Copy mUpper, mForearm, mHand;
        };

        std::vector<Copy> mBody;
        std::array<Arm, 2> mArms{};

    public:
        bool bind(const Animation::NodeMap& body, const Animation::NodeMap& arms, const Animation::NodeMap& shadow);
        void apply(const osg::Group& parent, const NpcAnimation& player, NpcAnimation& shadow) const;
    };
}

#endif
