#ifndef OPENMW_COMPONENTS_PHYSICSHELPERS_SHAPETRANSFORM_H
#define OPENMW_COMPONENTS_PHYSICSHELPERS_SHAPETRANSFORM_H

#include <cmath>
#include <optional>

#include <osg/Matrixf>

#include <Jolt/Jolt.h>
#include <Jolt/Math/Mat44.h>
#include <Jolt/Physics/Collision/Shape/ScaleHelpers.h>

namespace PhysicsSystemHelpers
{
    struct ShapeTransform
    {
        JPH::Vec3 mOrigin;
        JPH::Quat mRotation;
        JPH::Vec3 mScale;
    };

    // NIF nodes can mirror one side of an animated model. Preserve the
    // reflection in the signed scale and give Jolt a right-handed rotation
    // both when cooking the mesh and when updating its compound child.
    inline std::optional<ShapeTransform> decomposeShapeTransform(const osg::Matrixf& transform)
    {
        const auto column = [&](int row) {
            return JPH::Vec4(transform(row, 0), transform(row, 1), transform(row, 2), transform(row, 3));
        };
        const JPH::Mat44 matrix(column(0), column(1), column(2), column(3));
        const float determinant = matrix.GetDeterminant3x3();
        if (!std::isfinite(determinant) || determinant == 0.f || !std::isfinite(matrix.GetTranslation().LengthSq()))
            return std::nullopt;

        JPH::Vec3 scale;
        const auto rigid = matrix.Decompose(scale);
        if (!std::isfinite(scale.LengthSq()) || JPH::ScaleHelpers::IsZeroScale(scale))
            return std::nullopt;
        if (JPH::ScaleHelpers::IsNotScaled(scale))
            scale = JPH::Vec3::sOne();
        const JPH::Quat q = rigid.GetQuaternion();
        if (!std::isfinite(q.LengthSq()) || q.LengthSq() <= 1e-12f)
            return std::nullopt;
        return ShapeTransform{ rigid.GetTranslation(), q.Normalized(), scale };
    }
}

#endif
