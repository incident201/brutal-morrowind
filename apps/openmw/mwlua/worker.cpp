#include "worker.hpp"

#include <chrono>

#include "luamanagerimp.hpp"

#include "apps/openmw/profile.hpp"

#include <components/debug/debuglog.hpp>
#include <components/settings/values.hpp>

namespace MWLua
{
    namespace
    {
        // Step size (roughly KBytes of GC work) per background-loop lua_gc call.
        // Individual steps may still include an indivisible Lua GC phase.
        constexpr int sGcStepSize = 10;

        // Uncapped frames can have almost no idle time after rendering. Start
        // collection while the renderer is busy, but don't spend the whole
        // render traversal repeatedly scanning the Lua heap.
        constexpr auto sRenderGcBudget = std::chrono::milliseconds(1);
    }

    Worker::Worker(LuaManager& manager)
        : mManager(manager)
    {
        if (Settings::lua().mLuaNumThreads > 0)
            mThread = std::thread([this] { run(); });
    }

    Worker::~Worker()
    {
        if (mThread && mThread->joinable())
        {
            Log(Debug::Error)
                << "Unexpected destruction of LuaWorker; likely there is an unhandled exception in the main thread.";
            join();
        }
    }

    void Worker::allowUpdate(Misc::FrameClock::time_point statsEpoch, unsigned frameNumber, Misc::FrameStats& stats)
    {
        if (!mThread)
            return;
        {
            std::lock_guard<std::mutex> lk(mMutex);
            mGcCycleCompleted = false;
            mUpdateRequest = UpdateRequest{ .mStatsEpoch = statsEpoch, .mFrameNumber = frameNumber, .mStats = &stats };
        }
        mCV.notify_one();
    }

    void Worker::finishUpdate(Misc::FrameClock::time_point statsEpoch, unsigned frameNumber, Misc::FrameStats& stats)
    {
        if (mThread)
        {
            std::unique_lock<std::mutex> lk(mMutex);
            mCV.wait(lk, [&] { return !mUpdateRequest.has_value(); });
        }
        else
            update(statsEpoch, frameNumber, stats);
    }

    void Worker::gc()
    {
        const int steps = Settings::lua().mGcStepsPerFrame;
        if (steps <= 0)
            return;
        if (!mThread)
        {
            mManager.gcStep(steps);
            return;
        }
        {
            std::lock_guard<std::mutex> lk(mMutex);
            if (mGcCycleCompleted)
                return;
            mGcDeadline = Misc::FrameClock::time_point::max();
        }
        mCV.notify_one();
    }

    void Worker::finishGc()
    {
        if (!mThread)
            return;
        std::unique_lock<std::mutex> lk(mMutex);
        mGcDeadline.reset();
        mCV.wait(lk, [&] { return !mGcInProgress; });
    }

    void Worker::join()
    {
        if (mThread && mThread->joinable())
        {
            {
                std::lock_guard<std::mutex> lk(mMutex);
                mJoinRequest = true;
            }
            mCV.notify_one();
            mThread->join();
        }
    }

    void Worker::update(Misc::FrameClock::time_point statsEpoch, unsigned frameNumber, Misc::FrameStats& stats)
    {
        OMW::ScopedProfile<OMW::UserStatsType::Lua> profile(statsEpoch, frameNumber, stats);

        mManager.update();
    }

    void Worker::run() noexcept
    {
        while (true)
        {
            std::unique_lock<std::mutex> lk(mMutex);
            mCV.wait(lk, [&] { return mUpdateRequest.has_value() || mGcDeadline.has_value() || mJoinRequest; });
            if (mJoinRequest)
                break;

            if (!mUpdateRequest.has_value())
            {
                // GC step with the lock dropped: finishGc() can post its stop request
                // while the step runs. The mutex guards only the flags.
                mGcInProgress = true;
                lk.unlock();
                bool cycleFinished = false;
                try
                {
                    cycleFinished = mManager.gcStep(sGcStepSize);
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Error) << "Failed to run Lua GC step: " << e.what();
                    cycleFinished = true;
                }
                catch (...)
                {
                    Log(Debug::Error) << "Failed to run Lua GC step: unknown exception";
                    cycleFinished = true;
                }
                lk.lock();
                mGcInProgress = false;
                if (cycleFinished)
                    mGcCycleCompleted = true;
                if (cycleFinished || (mGcDeadline && Misc::FrameClock::now() >= *mGcDeadline))
                    mGcDeadline.reset();
                if (!mGcDeadline)
                {
                    lk.unlock();
                    mCV.notify_one();
                }
                continue;
            }

            try
            {
                update(mUpdateRequest->mStatsEpoch, mUpdateRequest->mFrameNumber, *mUpdateRequest->mStats);
            }
            catch (const std::exception& e)
            {
                Log(Debug::Error) << "Failed to update LuaManager: " << e.what();
            }
            catch (...)
            {
                Log(Debug::Error) << "Failed to update LuaManager: unknown exception";
            }

            if (Settings::lua().mGcStepsPerFrame > 0)
                mGcDeadline = Misc::FrameClock::now() + sRenderGcBudget;
            mUpdateRequest.reset();
            lk.unlock();
            mCV.notify_one();
        }
    }
}
