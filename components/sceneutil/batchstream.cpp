#include "batchstream.hpp"

#include <algorithm>
#include <limits>
#include <type_traits>

#include <osg/ContextData>
#include <osg/GLExtensions>
#include <osg/State>

#include <components/debug/debuglog.hpp>

#include "batchsettings.hpp"

namespace SceneUtil
{
    namespace
    {
        constexpr std::uint64_t kShrinkWindowFrames = 300;
        constexpr std::size_t kMinShrinkBytes = 256 * 1024;
        constexpr std::size_t kMinShrinkIndices = kMinShrinkBytes / sizeof(std::uint32_t);

        template <class T>
        std::unique_ptr<T[]> allocUninitialized(std::size_t count)
        {
#if defined(__cpp_lib_smart_ptr_for_overwrite) && __cpp_lib_smart_ptr_for_overwrite >= 202002L
            return std::make_unique_for_overwrite<T[]>(count);
#else
            return std::unique_ptr<T[]>(new T[count]);
#endif
        }

        // Lifetime follows OSG's context, independent of the number of drawables in a cell.
        class BatchBuffers final : public osg::GraphicsObjectManager
        {
        public:
            struct Buffer
            {
                GLuint id = 0;
                std::size_t capacity = 0;
                std::uint64_t tag = 0;
                std::uint64_t lowSinceTag = 0;
                std::size_t lowWindowPeak = 0;

                bool upload(osg::GLExtensions& gl, GLenum target, std::uint64_t current, const void* data,
                    std::size_t size, std::size_t initialCapacity)
                {
                    gl.glBindBuffer(target, id);
                    if (tag == current)
                        return true;
                    constexpr std::size_t maxCap = static_cast<std::size_t>(std::numeric_limits<std::ptrdiff_t>::max());
                    if (size > maxCap)
                        return false;
                    const std::size_t minShrinkCap = std::max(initialCapacity, kMinShrinkBytes);
                    bool reallocate = false;
                    std::size_t newCapacity = capacity;
                    if (size > capacity)
                    {
                        const std::size_t doubled = capacity <= maxCap / 2 ? capacity * 2 : maxCap;
                        newCapacity = std::max({ initialCapacity, size, doubled });
                        reallocate = true;
                        lowSinceTag = 0;
                        lowWindowPeak = 0;
                    }
                    else if (capacity > minShrinkCap && size < capacity / 4)
                    {
                        if (lowSinceTag == 0 || current < lowSinceTag)
                        {
                            lowSinceTag = current;
                            lowWindowPeak = size;
                        }
                        else
                        {
                            lowWindowPeak = std::max(lowWindowPeak, size);
                            if (current - lowSinceTag >= kShrinkWindowFrames)
                            {
                                const std::size_t targetCap = std::max(minShrinkCap,
                                    lowWindowPeak <= maxCap / 2 ? lowWindowPeak * 2 : maxCap);
                                if (targetCap < capacity)
                                {
                                    newCapacity = targetCap;
                                    reallocate = true;
                                }
                                lowSinceTag = 0;
                                lowWindowPeak = 0;
                            }
                        }
                    }
                    else
                    {
                        lowSinceTag = 0;
                        lowWindowPeak = 0;
                    }
                    if (reallocate)
                    {
                        // Clear any pre-existing GL error so we observe only our own allocation result.
                        // Bound the drain loop so a latched error (e.g. GL_CONTEXT_LOST) cannot hang DrawThread.
                        int drains = 0;
                        while (glGetError() != GL_NO_ERROR && ++drains < 16) {}
                        if (drains >= 16 && glGetError() != GL_NO_ERROR)
                        {
                            capacity = 0;
                            tag = 0;
                            lowSinceTag = 0;
                            lowWindowPeak = 0;
                            return false;
                        }
                        gl.glBufferData(target, static_cast<std::ptrdiff_t>(newCapacity), nullptr, GL_STREAM_DRAW_ARB);
                        if (glGetError() != GL_NO_ERROR)
                        {
                            capacity = 0;
                            tag = 0;
                            lowSinceTag = 0;
                            lowWindowPeak = 0;
                            return false;
                        }
                        capacity = newCapacity;
                    }
                    gl.glBufferSubData(target, 0, static_cast<std::ptrdiff_t>(size), data);
                    tag = current;
                    return true;
                }
            };
            struct Pair
            {
                Buffer vertices, indices;
            };
            std::array<std::array<Pair, BatchRingSize>, 2> streams{};

            explicit BatchBuffers(unsigned int context)
                : osg::GraphicsObjectManager("SceneUtil batch buffers", context)
            {
            }
            void flushDeletedGLObjects(double, double&) override {}
            void flushAllDeletedGLObjects() override {}
            void discardAllGLObjects() override { streams = {}; }
            void deleteAllGLObjects() override
            {
                auto* gl = osg::GLExtensions::Get(getContextID(), false);
                if (gl && gl->glDeleteBuffers)
                {
                    for (auto& stream : streams)
                        for (auto& pair : stream)
                        {
                            const GLuint ids[] = { pair.vertices.id, pair.indices.id };
                            gl->glDeleteBuffers(2, ids);
                        }
                }
                discardAllGLObjects();
            }
        };

        // Cache the context manager in State so the draw loop does not need to
        // look up the global ContextData on every pass of every drawable.
        struct BufferHandle final : osg::Referenced
        {
            explicit BufferHandle(unsigned int context)
                : buffers(osg::get<BatchBuffers>(context))
            {
            }
            osg::ref_ptr<BatchBuffers> buffers;
        };

        bool supportsBuffers(const osg::GLExtensions* gl)
        {
            return gl && gl->glGenBuffers && gl->glBindBuffer && gl->glBufferData && gl->glBufferSubData
                && gl->glDeleteBuffers;
        }
    }

    void BatchStream::checkContext(osg::State& state)
    {
        if (supportsBuffers(state.get<osg::GLExtensions>()))
            return;

        // Update builds one set of drawables for all contexts. Do not hide
        // the original geometry if any of them cannot consume the stream.
        rigid().mUploadFailed.store(true);
        if (!skin().mUploadFailed.exchange(true))
            Log(Debug::Warning) << "Disabling batch streams because context " << state.getContextID()
                                << " lacks required buffer functions";
    }

    BatchStream& BatchStream::skin()
    {
        static BatchStream stream(0);
        return stream;
    }

    BatchStream& BatchStream::rigid()
    {
        static BatchStream stream(1);
        return stream;
    }

    BatchStream::Reservation BatchStream::beginFrame(std::uint64_t frame, std::size_t bytes, std::size_t indices)
    {
        if (!bytes || !available())
            return {};
        Slot* slot = reserveBatchSlot(mSlots, frame, mLatest);
        if (!slot)
        {
            reportBatchFallback(mIndex == 0 ? BatchFallback::SkinSlot : BatchFallback::RigidStream);
            return {};
        }
        const std::uint64_t tag = mNext++;
        auto adjustCapacity = [tag]<class T>(std::unique_ptr<T[]>& buf, std::size_t& cap, std::size_t needed,
                                  std::size_t minShrinkCap, std::uint64_t& lowSinceTag, std::size_t& windowPeak) {
            constexpr std::size_t maxElems = std::numeric_limits<std::size_t>::max() / sizeof(T);
            if (needed > maxElems)
                return false;
            if (cap < needed)
            {
                const std::size_t doubled = cap <= maxElems / 2 ? cap * 2 : maxElems;
                const std::size_t newCap = std::max(needed, doubled);
                buf = allocUninitialized<T>(newCap);
                cap = newCap;
                lowSinceTag = 0;
                windowPeak = 0;
                return true;
            }
            if (cap > minShrinkCap && needed < cap / 4)
            {
                if (lowSinceTag == 0 || tag < lowSinceTag)
                {
                    lowSinceTag = tag;
                    windowPeak = needed;
                }
                else
                {
                    windowPeak = std::max(windowPeak, needed);
                    if (tag - lowSinceTag >= kShrinkWindowFrames)
                    {
                        const std::size_t targetCap
                            = std::max(minShrinkCap, windowPeak <= maxElems / 2 ? windowPeak * 2 : maxElems);
                        if (targetCap < cap)
                        {
                            buf = allocUninitialized<T>(targetCap);
                            cap = targetCap;
                        }
                        lowSinceTag = 0;
                        windowPeak = 0;
                    }
                }
            }
            else
            {
                lowSinceTag = 0;
                windowPeak = 0;
            }
            return true;
        };
        if (!adjustCapacity(slot->vertices, slot->vertexCapacity, bytes, kMinShrinkBytes, slot->vertexLowSinceTag,
                slot->vertexWindowPeak)
            || !adjustCapacity(slot->indices, slot->indexCapacity, indices, kMinShrinkIndices, slot->indexLowSinceTag,
                slot->indexWindowPeak))
            return {};
        slot->usedBytes = bytes;
        slot->usedIndices = indices;
        return { static_cast<unsigned int>(slot - mSlots.data()), tag, slot->vertices.get(),
            indices ? slot->indices.get() : nullptr, true };
    }

    void BatchStream::commitFrame(const Reservation& res)
    {
        if (!res.valid)
            return;
        mLatest = res.tag;
        mSlots[res.slotIndex].frameTag.store(res.tag, std::memory_order_release);
    }

    const std::uint8_t* BatchStream::readVertices(
        unsigned int index, std::uint64_t tag, std::size_t offset, std::size_t bytes, BatchReadGuard& guard) const
    {
        if (index >= mSlots.size() || !guard.acquire(mSlots[index], tag))
            return nullptr;
        const auto& slot = mSlots[index];
        if (!slot.vertices || offset > slot.usedBytes || bytes > slot.usedBytes - offset)
            return nullptr;
        return slot.vertices.get() + offset;
    }

    GLuint BatchStream::ensureUploaded(
        unsigned int index, std::uint64_t tag, osg::State& state, BatchReadGuard& guard, bool bindIndices) const
    {
        if (index >= mSlots.size() || !guard.acquire(mSlots[index], tag))
            return 0;
        const auto& slot = mSlots[index];
        if (!slot.usedBytes || !slot.vertices || (bindIndices && (!slot.usedIndices || !slot.indices)))
            return 0;

        auto* gl = state.get<osg::GLExtensions>();
        auto& buffers = state.get<BufferHandle>()->buffers->streams[mIndex][index];
        const bool supported = supportsBuffers(gl);
        if (supported)
        {
            if (!buffers.vertices.id)
                gl->glGenBuffers(1, &buffers.vertices.id);
            if (bindIndices && !buffers.indices.id)
                gl->glGenBuffers(1, &buffers.indices.id);
        }
        if (!supported || !buffers.vertices.id || (bindIndices && !buffers.indices.id))
        {
            // Cull has already submitted this draw. Change strategy only on the next Update.
            if (!mUploadFailed.exchange(true))
                Log(Debug::Warning) << "Disabling batch stream " << mIndex << " after buffer creation failure";
            return 0;
        }
        if (!buffers.vertices.upload(*gl, GL_ARRAY_BUFFER_ARB, tag, slot.vertices.get(), slot.usedBytes, 256 * 1024))
        {
            gl->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
            if (!mUploadFailed.exchange(true))
                Log(Debug::Warning) << "Disabling batch stream " << mIndex << " after vertex buffer allocation failure";
            return 0;
        }
        if (bindIndices
            && !buffers.indices.upload(*gl, GL_ELEMENT_ARRAY_BUFFER_ARB, tag, slot.indices.get(),
                slot.usedIndices * sizeof(std::uint32_t), 128 * 1024))
        {
            gl->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
            gl->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
            if (!mUploadFailed.exchange(true))
                Log(Debug::Warning) << "Disabling batch stream " << mIndex << " after index buffer allocation failure";
            return 0;
        }
        return buffers.vertices.id;
    }
}
