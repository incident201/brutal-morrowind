#include "physicsshape.hpp"

#include <cassert>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>

#include <components/physicshelpers/shapetransform.hpp>

namespace Resource
{
    std::shared_ptr<PhysicsShapeInstance> makeInstance(std::shared_ptr<const PhysicsShape> source)
    {
        return std::make_shared<PhysicsShapeInstance>(std::move(source));
    }

    PhysicsShapeInstance::PhysicsShapeInstance(std::shared_ptr<const PhysicsShape> source)
        : PhysicsShape(*source)
        , mSource(std::move(source))
    {
        // Only the child transforms are per reference. Immutable meshes can
        // still be shared by every instance and the navigation resource cache.
        if (mCollisionShape && mCollisionShape->GetSubType() == JPH::EShapeSubType::MutableCompound)
            mCollisionShape = static_cast<const JPH::MutableCompoundShape&>(*mCollisionShape).Clone().GetPtr();
    }

    bool PhysicsShapeInstance::updateAnimatedChild(int index, const std::optional<osg::Matrixf>& transform)
    {
        assert(mCollisionShape && mCollisionShape->GetSubType() == JPH::EShapeSubType::MutableCompound);
        auto& compound = static_cast<JPH::MutableCompoundShape&>(*mCollisionShape);
        const auto childIndex = static_cast<JPH::uint>(index);
        assert(childIndex < compound.GetNumSubShapes());
        const auto& child = compound.GetSubShape(childIndex);
        const bool hidden = child.mShape->GetSubType() == JPH::EShapeSubType::Empty;
        const auto pose = transform ? PhysicsSystemHelpers::decomposeShapeTransform(*transform) : std::nullopt;
        if (!pose)
        {
            // Both disabled switches and zero-scale keys hide the mesh.
            // Keep its index and the original source for the next key.
            if (hidden)
                return false;
            compound.ModifyShape(childIndex, JPH::Vec3::sZero(), JPH::Quat::sIdentity(), new JPH::EmptyShape());
            return true;
        }

        const auto& [origin, rotation, scale] = *pose;
        const auto* scaled = dynamic_cast<const JPH::ScaledShape*>(child.mShape.GetPtr());
        const auto currentScale = scaled ? scaled->GetScale() : JPH::Vec3::sOne();
        if (hidden || !currentScale.IsClose(scale, 1.e-12f * scale.LengthSq()))
        {
            const auto& source = static_cast<const JPH::MutableCompoundShape&>(*mSource->mCollisionShape);
            const auto* base = source.GetSubShape(childIndex).mShape.GetPtr();
            if (const auto* originalScale = dynamic_cast<const JPH::ScaledShape*>(base))
                base = originalScale->GetInnerShape();
            compound.ModifyShape(childIndex, origin, rotation,
                scale == JPH::Vec3::sOne() ? base : new JPH::ScaledShape(base, scale));
            return true;
        }

        // SubShape stores the XYZ components of a quaternion with positive W.
        // Comparing with a decompressed W dirties stationary near-half-turns.
        const auto center = origin - compound.GetCenterOfMass() + rotation * child.mShape->GetCenterOfMass();
        if (JPH::Vec3(child.mRotation).IsClose(rotation.EnsureWPositive().GetXYZ())
            && child.GetPositionCOM().IsClose(center))
            return false;
        compound.ModifyShape(childIndex, origin, rotation);
        return true;
    }
}
