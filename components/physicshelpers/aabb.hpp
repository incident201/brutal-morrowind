#ifndef OPENMW_COMPONENTS_JOLTHELPERS_AABB_H
#define OPENMW_COMPONENTS_JOLTHELPERS_AABB_H

#include <osg/Matrixd>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <components/misc/convert.hpp>

namespace PhysicsSystemHelpers
{
    // OSG transforms the model origin, Jolt transforms the scaled center of mass.
    inline JPH::TransformedShape getTransformedShape(const JPH::Shape& shape, const osg::Matrixd& transform)
    {
        const auto scale = Misc::Convert::toJolt<JPH::Vec3>(transform.getScale());
        const auto position = Misc::Convert::toJolt<JPH::RVec3>(
            osg::Vec3d(Misc::Convert::toOsg(shape.GetCenterOfMass())) * transform);
        osg::Matrixd rotation;
        rotation.orthoNormalize(transform);
        const auto orientation = Misc::Convert::toJolt(rotation.getRotate()).Normalized();
        JPH::TransformedShape result(position, orientation, &shape, JPH::BodyID());
        result.SetShapeScale(scale);
        return result;
    }

    inline JPH::AABox getAabb(const JPH::Shape& shape, const osg::Matrixd& transform)
    {
        return getTransformedShape(shape, transform).GetWorldSpaceBounds();
    }
}

#endif
