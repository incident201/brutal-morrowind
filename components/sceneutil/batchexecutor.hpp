#ifndef OPENMW_SCENEUTIL_BATCHEXECUTOR_H
#define OPENMW_SCENEUTIL_BATCHEXECUTOR_H

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace SceneUtil
{
    // Synchronous frame jobs. One producer per executor, no nested dispatch.
    // The calling thread participates and all captured frame data stays live until the join.
    class BatchExecutor
    {
    public:
        static constexpr std::size_t MaxWorkers = 7;

        BatchExecutor() = default;
        BatchExecutor(const BatchExecutor&) = delete;
        BatchExecutor& operator=(const BatchExecutor&) = delete;
        ~BatchExecutor();

        template <class Job>
        void run(std::size_t count, std::size_t parallelThreshold, const Job& job)
        {
            if (count < parallelThreshold || !startWorkers())
            {
                for (std::size_t i = 0; i < count; ++i)
                    job(i, 0);
                return;
            }

            // Type erasure once per worker, never per vertex or task.
            const auto runRange = [this, &job, count](std::size_t worker) {
                for (;;)
                {
                    const auto i = mNext.fetch_add(1, std::memory_order_relaxed);
                    if (i >= count)
                        return;
                    job(i, worker);
                }
            };
            dispatch(std::cref(runRange));
        }

    private:
        using Work = std::function<void(std::size_t)>;
        bool startWorkers();
        void dispatch(const Work& work);
        void execute(std::size_t worker);
        void workerLoop(std::size_t worker);

        std::vector<std::thread> mThreads;
        std::mutex mMutex;
        std::condition_variable mStart;
        std::condition_variable mDone;
        std::atomic<std::size_t> mNext{ 0 };
        const Work* mWork = nullptr;
        std::exception_ptr mError;
        std::uint64_t mGeneration = 0;
        std::size_t mActive = 0;
        bool mStarted = false;
        bool mStopping = false;
    };
}

#endif
