#include "batchexecutor.hpp"

#include <algorithm>
#include <system_error>

#include <components/debug/debuglog.hpp>

namespace SceneUtil
{
    BatchExecutor::~BatchExecutor()
    {
        {
            std::lock_guard lock(mMutex);
            mStopping = true;
        }
        mStart.notify_all();
        for (auto& thread : mThreads)
            thread.join();
    }

    bool BatchExecutor::startWorkers()
    {
        if (!mStarted)
        {
            const auto hw = std::thread::hardware_concurrency();
            const auto count = hw > 1 ? std::min<std::size_t>(hw - 1, MaxWorkers) : 0;
            mThreads.reserve(count);
            try
            {
                for (std::size_t i = 0; i < count; ++i)
                    mThreads.emplace_back(&BatchExecutor::workerLoop, this, i);
            }
            catch (const std::system_error& error)
            {
                Log(Debug::Warning) << "Using " << mThreads.size() << " batch workers: " << error.what();
            }
            mStarted = true;
        }
        return !mThreads.empty();
    }

    void BatchExecutor::dispatch(const Work& work)
    {
        {
            std::lock_guard lock(mMutex);
            mNext.store(0, std::memory_order_relaxed);
            mWork = &work;
            mActive = mThreads.size();
            mError = nullptr;
            ++mGeneration;
        }
        mStart.notify_all();
        execute(mThreads.size());
        std::unique_lock lock(mMutex);
        mDone.wait(lock, [&] { return mActive == 0; });
        mWork = nullptr;
        if (mError)
            std::rethrow_exception(mError);
    }

    void BatchExecutor::execute(std::size_t worker)
    {
        try
        {
            (*mWork)(worker);
        }
        catch (...)
        {
            // Complete the barrier even if the caller or a worker failed.
            std::lock_guard lock(mMutex);
            if (!mError)
                mError = std::current_exception();
        }
    }

    void BatchExecutor::workerLoop(std::size_t worker)
    {
        std::uint64_t seen = 0;
        std::unique_lock lock(mMutex);
        for (;;)
        {
            mStart.wait(lock, [&] { return mStopping || seen != mGeneration; });
            if (mStopping)
                return;
            seen = mGeneration;
            lock.unlock();
            execute(worker);
            lock.lock();
            if (--mActive == 0)
                mDone.notify_one();
        }
    }
}
