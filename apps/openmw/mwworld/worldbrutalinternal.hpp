#ifndef GAME_MWWORLD_WORLDBRUTALINTERNAL_H
#define GAME_MWWORLD_WORLDBRUTALINTERNAL_H

#include <osg/Matrixf>
#include <osg/Quat>
#include <osg/Vec3f>

#include <components/esm/position.hpp>
#include <components/misc/mathutil.hpp>

namespace MWWorld::BrutalInternal
{
    inline constexpr float sSlowMotionLead = .17f; // Simulation seconds before the predicted contact.

    inline osg::Matrixf shieldTransform(float scale, const osg::Quat& rotation, const osg::Vec3f& position)
    {
        return osg::Matrixf::scale(scale, scale, scale) * osg::Matrixf::rotate(rotation)
            * osg::Matrixf::translate(position);
    }

    inline ESM::Position embeddedProjectilePose(const osg::Matrixf& transform)
    {
        ESM::Position pose;
        const osg::Vec3f origin = transform.getTrans();
        const auto angles = Misc::toEulerAnglesZYX(transform.getRotate());
        for (int axis = 0; axis < 3; ++axis)
        {
            pose.pos[axis] = origin[axis];
            pose.rot[axis] = angles[axis];
        }
        return pose;
    }
}

#endif
