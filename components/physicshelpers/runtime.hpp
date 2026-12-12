#ifndef OPENMW_COMPONENTS_PHYSICSHELPERS_RUNTIME_H
#define OPENMW_COMPONENTS_PHYSICSHELPERS_RUNTIME_H

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/RegisterTypes.h>

namespace PhysicsSystemHelpers
{
    // One registry per process, outliving all worlds, physics jobs and cached shapes.
    class Runtime
    {
    public:
        Runtime()
        {
            JPH::RegisterDefaultAllocator();
            JPH::Factory::sInstance = new JPH::Factory;
            JPH::RegisterTypes();
        }

        ~Runtime()
        {
            JPH::UnregisterTypes();
            delete JPH::Factory::sInstance;
            JPH::Factory::sInstance = nullptr;
        }

        Runtime(const Runtime&) = delete;
        Runtime& operator=(const Runtime&) = delete;
    };
}

#endif
