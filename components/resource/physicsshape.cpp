#include "physicsshape.hpp"

#include <stdexcept>
#include <string>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>

#include <components/debug/debuglog.hpp>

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
}
