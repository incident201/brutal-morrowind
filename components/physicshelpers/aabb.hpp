#ifndef OPENMW_COMPONENTS_JOLTHELPERS_AABB_H
#define OPENMW_COMPONENTS_JOLTHELPERS_AABB_H

#include <osg/Matrixd>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

#include <components/misc/convert.hpp>

namespace PhysicsSystemHelpers
{
    // OSG transforms the model origin, Jolt transforms the scaled center of mass.
    inline JPH::AABox getAabb(const JPH::Shape& shape, const osg::Matrixd& transform)
    {
        const auto scale = Misc::Convert::toJolt<JPH::Vec3>(transform.getScale());
        const auto position = Misc::Convert::toJolt<JPH::RVec3>(
            osg::Vec3d(Misc::Convert::toOsg(shape.GetCenterOfMass())) * transform);
        osg::Matrixd rotation;
        rotation.orthoNormalize(transform);
        const auto orientation = Misc::Convert::toJolt(rotation.getRotate()).Normalized();
        return shape.GetWorldSpaceBounds(JPH::RMat44::sRotationTranslation(orientation, position), scale);
    }

    inline JPH::AABox getAabb(const JPH::Shape* shape, const osg::Matrixd& transform)
    {
        return getAabb(*shape, transform);
    }
}

#endif
