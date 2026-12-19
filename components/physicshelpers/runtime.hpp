#ifndef OPENMW_COMPONENTS_PHYSICSHELPERS_RUNTIME_H
#define OPENMW_COMPONENTS_PHYSICSHELPERS_RUNTIME_H

#include <functional>
#include <string>

namespace PhysicsSystemHelpers
{
    std::string getVersionDescription();

    // One registry per process, outliving all worlds, physics jobs and cached shapes.
    class Runtime
    {
    public:
        Runtime();
        ~Runtime();

        Runtime(const Runtime&) = delete;
        Runtime& operator=(const Runtime&) = delete;

        // Register a cleanup callback run immediately before JPH::UnregisterTypes().
        static void addShutdownHook(std::function<void()> hook);
    };
}

#endif
