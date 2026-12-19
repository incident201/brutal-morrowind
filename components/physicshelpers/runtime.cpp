#include "runtime.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/IssueReporting.h>
#include <Jolt/RegisterTypes.h>

#include <components/debug/debuglog.hpp>

#include <cstdarg>
#include <cstdio>
#include <mutex>
#include <vector>

namespace PhysicsSystemHelpers
{
    namespace
    {
        void trace(const char* format, ...)
        {
            char buffer[2048]{};
            std::va_list args;
            va_start(args, format);
            std::vsnprintf(buffer, sizeof(buffer), format, args);
            va_end(args);
            Log(Debug::Warning) << "Jolt: " << buffer;
        }

#ifdef JPH_ENABLE_ASSERTS
        bool assertFailed(const char* expression, const char* message, const char* file, JPH::uint line)
        {
            Log(Debug::Error) << "Jolt assertion failed at " << file << ':' << line << ": " << expression
                              << (message ? " - " : "") << (message ? message : "");
            return true;
        }
#endif
        std::mutex& shutdownMutex()
        {
            static std::mutex sMutex;
            return sMutex;
        }

        std::vector<std::function<void()>>& shutdownHooks()
        {
            static std::vector<std::function<void()>> sHooks;
            return sHooks;
        }
    }

    std::string getVersionDescription()
    {
        return "Jolt Physics " + std::to_string(JPH_VERSION_MAJOR) + "." + std::to_string(JPH_VERSION_MINOR) + "."
            + std::to_string(JPH_VERSION_PATCH);
    }

    void Runtime::addShutdownHook(std::function<void()> hook)
    {
        std::lock_guard lock(shutdownMutex());
        shutdownHooks().push_back(std::move(hook));
    }

    Runtime::Runtime()
    {
        JPH::Trace = trace;
#ifdef JPH_ENABLE_ASSERTS
        JPH::AssertFailed = assertFailed;
#endif
        JPH::RegisterDefaultAllocator();
        JPH::Factory::sInstance = new JPH::Factory;
        JPH::RegisterTypes();
    }

    Runtime::~Runtime()
    {
        std::vector<std::function<void()>> hooks;
        {
            std::lock_guard lock(shutdownMutex());
            hooks = shutdownHooks();
        }
        for (const auto& hook : hooks)
            if (hook)
                hook();
        JPH::UnregisterTypes();
        delete JPH::Factory::sInstance;
        JPH::Factory::sInstance = nullptr;
    }
}
