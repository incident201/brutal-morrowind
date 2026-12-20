#include "batchstream.hpp"

#include <osg/ContextData>
#include <osg/GLExtensions>
#include <osg/State>

#include <components/debug/debuglog.hpp>

#include "batchsettings.hpp"

namespace SceneUtil
{
    namespace
    {
        // Lifetime follows OSG's context, independent of the number of drawables in a cell.
        class BatchBuffers final : public osg::GraphicsObjectManager
        {
        public:
            struct Buffer
            {
                GLuint id = 0;
                std::size_t capacity = 0;
                std::uint64_t tag = 0;

                void upload(osg::GLExtensions& gl, GLenum target, std::uint64_t current, const void* data,
                    std::size_t size, std::size_t initialCapacity)
                {
                    gl.glBindBuffer(target, id);
                    if (tag == current)
                        return;
                    if (size > capacity)
                    {
                        capacity = std::max({ initialCapacity, size, capacity * 2 });
                        gl.glBufferData(target, static_cast<std::ptrdiff_t>(capacity), nullptr, GL_STREAM_DRAW_ARB);
                    }
                    gl.glBufferSubData(target, 0, static_cast<std::ptrdiff_t>(size), data);
                    tag = current;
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
        if (slot->vertices.size() < bytes)
            slot->vertices.resize(std::max(bytes, slot->vertices.size() * 2));
        if (slot->indices.size() < indices)
            slot->indices.resize(std::max(indices, slot->indices.size() * 2));
        slot->usedBytes = bytes;
        slot->usedIndices = indices;
        return { static_cast<unsigned int>(slot - mSlots.data()), mNext++, slot->vertices.data(),
            indices ? slot->indices.data() : nullptr, true };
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
        if (offset > slot.usedBytes || bytes > slot.usedBytes - offset)
            return nullptr;
        return slot.vertices.data() + offset;
    }

    GLuint BatchStream::ensureUploaded(
        unsigned int index, std::uint64_t tag, osg::State& state, BatchReadGuard& guard, bool bindIndices) const
    {
        if (index >= mSlots.size() || !guard.acquire(mSlots[index], tag))
            return 0;
        const auto& slot = mSlots[index];
        if (!slot.usedBytes || (bindIndices && !slot.usedIndices))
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
        buffers.vertices.upload(*gl, GL_ARRAY_BUFFER_ARB, tag, slot.vertices.data(), slot.usedBytes, 256 * 1024);
        if (bindIndices)
            buffers.indices.upload(*gl, GL_ELEMENT_ARRAY_BUFFER_ARB, tag, slot.indices.data(),
                slot.usedIndices * sizeof(std::uint32_t), 128 * 1024);
        return buffers.vertices.id;
    }
}
