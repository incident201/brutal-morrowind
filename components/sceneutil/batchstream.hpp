#ifndef OPENMW_SCENEUTIL_BATCHSTREAM_H
#define OPENMW_SCENEUTIL_BATCHSTREAM_H

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

#include <osg/GL>

namespace osg
{
    class State;
}

namespace SceneUtil
{
    constexpr unsigned int BatchRingSize = 4;

    // One writer during Update. Draw/compile may still be reading earlier publications.
    // Zero denotes an unpublished slot. The latest committed slot stays available until
    // the next publication, even when it has no readers at the moment.
    struct BatchSlot
    {
        std::atomic<std::uint64_t> frameTag{ 0 };
        mutable std::atomic<std::uint32_t> activeReaders{ 0 };

        bool tryClaim(std::uint64_t latest)
        {
            if (activeReaders.load(std::memory_order_acquire))
                return false;
            const auto previous = frameTag.load(std::memory_order_relaxed);
            if (previous && previous == latest)
                return false;
            frameTag.store(0, std::memory_order_seq_cst);
            if (!activeReaders.load(std::memory_order_seq_cst))
                return true;
            frameTag.store(previous, std::memory_order_release);
            return false;
        }
    };

    template <class Slot>
    Slot* reserveBatchSlot(std::array<Slot, BatchRingSize>& slots, std::uint64_t frame, std::uint64_t latest)
    {
        Slot& preferred = slots[frame % BatchRingSize];
        if (preferred.tryClaim(latest))
            return &preferred;
        std::array<Slot*, BatchRingSize> order{};
        for (std::size_t i = 0; i < slots.size(); ++i)
            order[i] = &slots[i];
        std::sort(order.begin(), order.end(), [](const Slot* a, const Slot* b) {
            return a->frameTag.load(std::memory_order_relaxed) < b->frameTag.load(std::memory_order_relaxed);
        });
        for (Slot* slot : order)
            if (slot != &preferred && slot->tryClaim(latest))
                return slot;
        return nullptr;
    }

    class BatchReadGuard
    {
    public:
        BatchReadGuard() = default;
        BatchReadGuard(const BatchReadGuard&) = delete;
        BatchReadGuard& operator=(const BatchReadGuard&) = delete;
        ~BatchReadGuard()
        {
            if (mSlot)
                mSlot->activeReaders.fetch_sub(1, std::memory_order_release);
        }

        bool acquire(const BatchSlot& slot, std::uint64_t tag)
        {
            if (!tag || mSlot)
                return false;
            slot.activeReaders.fetch_add(1, std::memory_order_seq_cst);
            if (slot.frameTag.load(std::memory_order_seq_cst) == tag)
            {
                mSlot = &slot;
                return true;
            }
            slot.activeReaders.fetch_sub(1, std::memory_order_release);
            return false;
        }

        template <class Slot>
        const Slot* find(const std::array<Slot, BatchRingSize>& slots, std::uint64_t tag)
        {
            if (!tag)
                return nullptr;
            const Slot& preferred = slots[tag % BatchRingSize];
            if (acquire(preferred, tag))
                return &preferred;
            for (const Slot& candidate : slots)
                if (&candidate != &preferred && acquire(candidate, tag))
                    return &candidate;
            return nullptr;
        }

    private:
        const BatchSlot* mSlot = nullptr;
    };

    class BatchStream
    {
    public:
        struct Reservation
        {
            unsigned int slotIndex = 0;
            std::uint64_t tag = 0;
            std::uint8_t* vertexBase = nullptr;
            std::uint32_t* indexBase = nullptr;
            bool valid = false;
        };

        static void checkContext(osg::State& state);
        static BatchStream& skin();
        static BatchStream& rigid();

        Reservation beginFrame(std::uint64_t frame, std::size_t vertexBytes, std::size_t indexCount);
        void commitFrame(const Reservation& reservation);
        GLuint ensureUploaded(unsigned int slot, std::uint64_t tag, osg::State& state, BatchReadGuard& guard,
            bool bindIndices = false) const;
        const std::uint8_t* readVertices(
            unsigned int slot, std::uint64_t tag, std::size_t offset, std::size_t bytes, BatchReadGuard& guard) const;
        bool available() const { return !mUploadFailed.load(std::memory_order_relaxed); }

    private:
        explicit BatchStream(unsigned int index)
            : mIndex(index)
        {
        }
        struct Slot : BatchSlot
        {
            std::unique_ptr<std::uint8_t[]> vertices;
            std::size_t vertexCapacity = 0;
            std::unique_ptr<std::uint32_t[]> indices;
            std::size_t indexCapacity = 0;
            std::size_t usedBytes = 0;
            std::size_t usedIndices = 0;
            std::uint64_t vertexLowSinceTag = 0;
            std::size_t vertexWindowPeak = 0;
            std::uint64_t indexLowSinceTag = 0;
            std::size_t indexWindowPeak = 0;
        };
        std::array<Slot, BatchRingSize> mSlots;
        const unsigned int mIndex;
        std::uint64_t mNext = 1;
        std::uint64_t mLatest = 0;
        mutable std::atomic<bool> mUploadFailed{ false };
    };
}

#endif
