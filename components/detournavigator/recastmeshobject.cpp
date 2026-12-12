#include "recastmeshobject.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>

namespace DetourNavigator
{
    namespace
    {
        RecastMeshObject::Change compare(const JPH::MutableCompoundShape& current, const JPH::MutableCompoundShape& old)
        {
            using Change = RecastMeshObject::Change;
            if (current.GetNumSubShapes() != old.GetNumSubShapes())
                return Change::Geometry;
            bool moved = current.GetCenterOfMass() != old.GetCenterOfMass();
            for (JPH::uint i = 0; i < current.GetNumSubShapes(); ++i)
            {
                const auto& a = current.GetSubShape(i);
                const auto& b = old.GetSubShape(i);
                if (a.mShape != b.mShape)
                    return Change::Geometry;
                if (a.GetPositionCOM() != b.GetPositionCOM() || a.GetRotation() != b.GetRotation())
                    moved = true;
            }
            return moved ? Change::Transform : Change::None;
        }
    }

    RecastMeshObject::RecastMeshObject(const CollisionShape& shape, const osg::Matrixd& transform, AreaType areaType)
        : mSource(shape.getInstance() ? shape.getInstance()->getSource() : nullptr)
        , mObjectTransform(shape.getObjectTransform())
        , mShape(&shape.getShape())
        , mTransform(transform)
        , mAreaType(areaType)
    {
        // Animated NIFs store all changing transforms in the top-level
        // compound. A clone shares the immutable meshes but owns the poses.
        if (mShape->GetSubType() == JPH::EShapeSubType::MutableCompound)
        {
            mAnimatedShape = mShape;
            mShape = static_cast<const JPH::MutableCompoundShape&>(*mAnimatedShape).Clone().GetPtr();
        }
    }

    RecastMeshObject::Change RecastMeshObject::update(const osg::Matrixd& transform, AreaType areaType)
    {
        Change change = Change::None;
        if (mAnimatedShape)
        {
            const auto& live = static_cast<const JPH::MutableCompoundShape&>(*mAnimatedShape);
            change = compare(live, static_cast<const JPH::MutableCompoundShape&>(*mShape));
            // A background tile build can still be reading the last snapshot.
            if (change != Change::None)
                mShape = live.Clone().GetPtr();
        }
        if (mTransform != transform)
        {
            mTransform = transform;
            if (change == Change::None)
                change = Change::Transform;
        }
        if (mAreaType != areaType)
        {
            mAreaType = areaType;
            change = Change::Geometry;
        }
        return change;
    }
}
