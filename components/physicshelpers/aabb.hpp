#ifndef OPENMW_COMPONENTS_JOLTHELPERS_AABB_H
#define OPENMW_COMPONENTS_JOLTHELPERS_AABB_H

#include <osg/Matrixd>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <components/misc/convert.hpp>

#include <cmath>

namespace PhysicsSystemHelpers
{
    // OSG transforms the model origin, Jolt transforms the scaled center of mass.
    inline JPH::TransformedShape getTransformedShape(const JPH::Shape& shape, const osg::Matrixd& transform)
    {
        constexpr double minScale = 1e-4;
        const auto sanitizeScale = [](double v) -> float {
            if (!std::isfinite(v))
                return 1.f;
            const float f = static_cast<float>(v <= minScale ? minScale : v);
            return std::isfinite(f) ? f : 1.f;
        };

        const osg::Vec3d r0(transform(0, 0), transform(0, 1), transform(0, 2));
        const osg::Vec3d r1(transform(1, 0), transform(1, 1), transform(1, 2));
        const osg::Vec3d r2(transform(2, 0), transform(2, 1), transform(2, 2));
        const bool upperFinite = std::isfinite(r0.x()) && std::isfinite(r0.y()) && std::isfinite(r0.z())
            && std::isfinite(r1.x()) && std::isfinite(r1.y()) && std::isfinite(r1.z())
            && std::isfinite(r2.x()) && std::isfinite(r2.y()) && std::isfinite(r2.z());
        // Row-vector convention (v * S * R): row norms are the local pre-rotation axis scales,
        // matching Jolt's TransformedShape (mShapeRotation * (mShapeScale * v)).
        const osg::Vec3d rawScale = upperFinite
            ? osg::Vec3d(r0.length(), r1.length(), r2.length())
            : osg::Vec3d(1.0, 1.0, 1.0);
        JPH::Vec3 scale(
            sanitizeScale(rawScale.x()), sanitizeScale(rawScale.y()), sanitizeScale(rawScale.z()));
        const double det = upperFinite ? (r0 * (r1 ^ r2)) : 0.0;

        JPH::Quat orientation = JPH::Quat::sIdentity();
        if (upperFinite && std::isfinite(det) && std::abs(det) > 1e-12
            && std::isfinite(rawScale.x()) && rawScale.x() > minScale
            && std::isfinite(rawScale.y()) && rawScale.y() > minScale
            && std::isfinite(rawScale.z()) && rawScale.z() > minScale)
        {
            const double sign = det < 0.0 ? -1.0 : 1.0;
            if (det < 0.0)
                scale = -scale;
            osg::Matrixd basis = osg::Matrixd::identity();
            const osg::Vec3d u0 = r0 * (sign / rawScale.x());
            const osg::Vec3d u1 = r1 * (sign / rawScale.y());
            const osg::Vec3d u2 = r2 * (sign / rawScale.z());
            basis(0, 0) = u0.x(); basis(0, 1) = u0.y(); basis(0, 2) = u0.z();
            basis(1, 0) = u1.x(); basis(1, 1) = u1.y(); basis(1, 2) = u1.z();
            basis(2, 0) = u2.x(); basis(2, 1) = u2.y(); basis(2, 2) = u2.z();
            osg::Matrixd rotation;
            rotation.orthoNormalize(basis);
            const JPH::Quat rawQuat = Misc::Convert::toJolt(rotation.getRotate());
            const float lenSq = rawQuat.LengthSq();
            if (std::isfinite(lenSq) && lenSq > 1e-12f)
            {
                const JPH::Quat normalized = rawQuat / std::sqrt(lenSq);
                if (std::isfinite(normalized.GetX()) && std::isfinite(normalized.GetY())
                    && std::isfinite(normalized.GetZ()) && std::isfinite(normalized.GetW()))
                    orientation = normalized;
            }
        }

        const osg::Vec3d com(Misc::Convert::toOsg(shape.GetCenterOfMass()));
        osg::Vec3d worldPos = com * transform;
        if (!std::isfinite(worldPos.x()) || !std::isfinite(worldPos.y()) || !std::isfinite(worldPos.z()))
        {
            const osg::Vec3d trans = transform.getTrans();
            worldPos.set(std::isfinite(trans.x()) ? trans.x() : 0.0,
                std::isfinite(trans.y()) ? trans.y() : 0.0,
                std::isfinite(trans.z()) ? trans.z() : 0.0);
        }

        const auto position = Misc::Convert::toJolt<JPH::RVec3>(worldPos);
        JPH::TransformedShape result(position, orientation, &shape, JPH::BodyID());
        if (!shape.IsValidScale(scale))
        {
            const JPH::Vec3 validScale = shape.MakeScaleValid(scale);
            if (shape.IsValidScale(validScale))
                scale = validScale;
            else
            {
                const JPH::Vec3 absScale = scale.Abs();
                scale = shape.IsValidScale(absScale) ? absScale : JPH::Vec3::sReplicate(1.f);
            }
        }
        result.SetShapeScale(scale);
        return result;
    }

    inline JPH::AABox getAabb(const JPH::Shape& shape, const osg::Matrixd& transform)
    {
        return getTransformedShape(shape, transform).GetWorldSpaceBounds();
    }
}

#endif
