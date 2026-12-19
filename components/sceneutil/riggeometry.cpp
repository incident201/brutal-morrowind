#include "riggeometry.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

#include <osg/Billboard>
#include <osg/BufferObject>
#include <osg/ClipNode>
#include <osg/GLExtensions>
#include <osg/LightSource>
#include <osg/LOD>
#include <osg/MatrixTransform>
#include <osg/OccluderNode>
#include <osg/Program>
#include <osg/Sequence>
#include <osg/Switch>
#include <osg/Texture>
#include <osg/TriangleIndexFunctor>
#include <osg/VertexArrayState>

#include <osgParticle/ParticleSystem>

#include <osgUtil/CullVisitor>

#include <components/debug/debuglog.hpp>
#include <components/misc/strings/algorithm.hpp>

#include "lightmanager.hpp"
#include "positionattitudetransform.hpp"
#include "renderprofiler.hpp"
#include "skeleton.hpp"
#include "staticbatchdrawable.hpp"
#include "util.hpp"

namespace SceneUtil
{
    namespace
    {
        constexpr unsigned int kSkinStreamRingCount = 4;

        inline std::size_t align16(std::size_t n) noexcept
        {
            return (n + 15u) & ~std::size_t(15u);
        }

        // Shared 4-frame ring-buffered streaming VBO/EBO for all active skinned RigGeometries
        // (both per-skeleton DynamicSkinDrawable and world-space crowd WorldSkinDrawable).
        // Main thread / parallel workers write disjoint slices into staging[frame % 4] before Cull;
        // DrawThread uploads the entire frame's skinned vertex (+ crowd index) data in ONE
        // glBufferData(orphan) + ONE glBufferSubData per context per frame.
        struct RigSkinStreamPool
        {
            struct GLContextSlot
            {
                GLuint vbo = 0;
                std::size_t capacity = 0;
                std::uint64_t uploadedTag = 0;
                GLuint ebo = 0;
                std::size_t eboCapacity = 0;
                std::uint64_t uploadedEboTag = 0;
            };

            struct RingSlot
            {
                std::vector<std::uint8_t> staging;
                std::size_t usedBytes = 0;
                std::vector<std::uint32_t> indexStaging;
                std::size_t usedIndices = 0;
                std::atomic<std::uint64_t> publishedTag{ 0 };
                mutable std::atomic<std::uint32_t> activeReaders{ 0 };
                mutable osg::buffered_object<GLContextSlot> glSlots;
            };

            struct PoolReadGuard
            {
                const RingSlot* slot = nullptr;
                ~PoolReadGuard()
                {
                    if (slot)
                        slot->activeReaders.fetch_sub(1, std::memory_order_release);
                }
            };

            std::array<RingSlot, kSkinStreamRingCount> slots;
            std::uint64_t nextFrameTag = 1;
            std::uint64_t latestCommittedTag = 0;

            static RigSkinStreamPool& instance()
            {
                static RigSkinStreamPool sPool;
                return sPool;
            }

            void releaseGLObjects(osg::State* state)
            {
                osg::GLExtensions* ext = state ? state->get<osg::GLExtensions>() : nullptr;
                for (RingSlot& s : slots)
                {
                    if (state)
                    {
                        const unsigned int ctxId = state->getContextID();
                        GLContextSlot& ctx = s.glSlots[ctxId];
                        if (ext && ext->glDeleteBuffers)
                        {
                            if (ctx.vbo != 0)
                                ext->glDeleteBuffers(1, &ctx.vbo);
                            if (ctx.ebo != 0)
                                ext->glDeleteBuffers(1, &ctx.ebo);
                        }
                        ctx = GLContextSlot{};
                    }
                    else
                    {
                        for (unsigned int i = 0; i < s.glSlots.size(); ++i)
                            s.glSlots[i] = GLContextSlot{};
                    }
                }
            }

            std::uint64_t beginFrame(unsigned int& slotIdx, std::size_t totalBytes, std::size_t totalIndices = 0)
            {
                auto tryClaim = [&](unsigned int idx) -> bool {
                    RingSlot& s = slots[idx];
                    if (s.activeReaders.load(std::memory_order_acquire) != 0)
                        return false;
                    const std::uint64_t prevTag = s.publishedTag.load(std::memory_order_relaxed);
                    if (prevTag != 0 && prevTag == latestCommittedTag)
                        return false;
                    s.publishedTag.store(0, std::memory_order_seq_cst);
                    if (s.activeReaders.load(std::memory_order_seq_cst) == 0)
                    {
                        slotIdx = idx;
                        return true;
                    }
                    s.publishedTag.store(prevTag, std::memory_order_release);
                    return false;
                };

                bool claimed = tryClaim(slotIdx);
                if (!claimed)
                {
                    std::array<unsigned int, kSkinStreamRingCount> order{};
                    for (unsigned int i = 0; i < kSkinStreamRingCount; ++i)
                        order[i] = i;
                    std::sort(order.begin(), order.end(), [&](unsigned int a, unsigned int b) {
                        return slots[a].publishedTag.load(std::memory_order_relaxed)
                            < slots[b].publishedTag.load(std::memory_order_relaxed);
                    });
                    for (unsigned int i : order)
                    {
                        if (i != slotIdx && tryClaim(i))
                        {
                            claimed = true;
                            break;
                        }
                    }
                }
                if (!claimed)
                    return 0;

                RingSlot& s = slots[slotIdx];
                s.usedBytes = totalBytes;
                s.usedIndices = totalIndices;
                if (s.staging.size() < totalBytes)
                    s.staging.resize(std::max<std::size_t>(totalBytes, s.staging.size() * 2));
                if (s.indexStaging.size() < totalIndices)
                    s.indexStaging.resize(std::max<std::size_t>(totalIndices, s.indexStaging.size() * 2));
                return nextFrameTag++;
            }

            void commitFrame(unsigned int slotIdx, std::uint64_t tag)
            {
                if (slotIdx >= kSkinStreamRingCount || tag == 0)
                    return;
                latestCommittedTag = tag;
                slots[slotIdx].publishedTag.store(tag, std::memory_order_release);
            }

            GLuint ensureUploaded(unsigned int slotIdx, std::uint64_t expectedTag, osg::State& state,
                PoolReadGuard& guard, bool bindEbo = false) const
            {
                if (slotIdx >= kSkinStreamRingCount || expectedTag == 0)
                    return 0;
                const RingSlot& s = slots[slotIdx];
                s.activeReaders.fetch_add(1, std::memory_order_seq_cst);
                if (s.publishedTag.load(std::memory_order_seq_cst) != expectedTag || s.usedBytes == 0
                    || (bindEbo && s.usedIndices == 0))
                {
                    s.activeReaders.fetch_sub(1, std::memory_order_release);
                    return 0;
                }
                guard.slot = &s;
                osg::GLExtensions* ext = state.get<osg::GLExtensions>();
                if (!ext || !ext->glGenBuffers || !ext->glBindBuffer || !ext->glBufferData
                    || !ext->glBufferSubData)
                    return 0;

                GLContextSlot& ctx = s.glSlots[state.getContextID()];
                if (ctx.vbo == 0)
                    ext->glGenBuffers(1, &ctx.vbo);
                if (ctx.vbo == 0)
                    return 0;

                ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, ctx.vbo);
                if (ctx.uploadedTag != expectedTag)
                {
                    if (s.usedBytes > ctx.capacity)
                    {
                        ctx.capacity = std::max<std::size_t>(256u * 1024u, std::max(s.usedBytes, ctx.capacity * 2));
                        ext->glBufferData(
                            GL_ARRAY_BUFFER_ARB, static_cast<std::ptrdiff_t>(ctx.capacity), nullptr, GL_STREAM_DRAW_ARB);
                    }
                    ext->glBufferSubData(
                        GL_ARRAY_BUFFER_ARB, 0, static_cast<std::ptrdiff_t>(s.usedBytes), s.staging.data());
                    ctx.uploadedTag = expectedTag;
                }

                if (bindEbo)
                {
                    if (ctx.ebo == 0)
                        ext->glGenBuffers(1, &ctx.ebo);
                    if (ctx.ebo == 0)
                    {
                        ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
                        return 0;
                    }
                    ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, ctx.ebo);
                    if (ctx.uploadedEboTag != expectedTag)
                    {
                        const std::size_t idxBytes = s.usedIndices * sizeof(std::uint32_t);
                        if (idxBytes > ctx.eboCapacity)
                        {
                            ctx.eboCapacity
                                = std::max<std::size_t>(128u * 1024u, std::max(idxBytes, ctx.eboCapacity * 2));
                            ext->glBufferData(GL_ELEMENT_ARRAY_BUFFER_ARB, static_cast<std::ptrdiff_t>(ctx.eboCapacity),
                                nullptr, GL_STREAM_DRAW_ARB);
                        }
                        ext->glBufferSubData(GL_ELEMENT_ARRAY_BUFFER_ARB, 0, static_cast<std::ptrdiff_t>(idxBytes),
                            s.indexStaging.data());
                        ctx.uploadedEboTag = expectedTag;
                    }
                }
                return ctx.vbo;
            }
        };

        struct WorldSubIndexCopy
        {
            std::uint32_t srcIndexOffset = 0;
            std::uint32_t dstIndexOffset = 0;
            std::uint32_t indexCount = 0;
        };

        struct SkinTask
        {
            enum class Mode : std::uint8_t
            {
                Solo = 0,
                BatchedSkin,
                WorldCopy,
            };

            Mode mode = Mode::Solo;
            bool useCofactorNormals = false;
            RigGeometry* rig = nullptr;
            osg::Matrixf skinMatrix;
            osg::Matrixf localToOut;
            osg::Vec3f* posDst = nullptr;
            osg::Vec3f* normDst = nullptr;
            osg::Vec4f* tangDst = nullptr;
            std::size_t expectedVerts = 0;

            // WorldCopy payload (copies static colors/UVs + offsets indices into world ring buffer).
            const osg::Vec4f* srcColors = nullptr;
            std::array<const osg::Vec2f*, 4> srcUvs{};
            const std::uint32_t* srcIndices = nullptr;
            osg::Vec4f* colorDst = nullptr;
            std::array<osg::Vec2f*, 4> uvDst{};
            std::uint32_t* idxBase = nullptr;
            std::uint32_t vertBase = 0;
            std::uint32_t copyVerts = 0;
            std::uint32_t subCopyOffset = 0;
            std::uint32_t subCopyCount = 0;
        };

        struct ParallelSkinPool
        {
            std::vector<osg::observer_ptr<RigGeometry>> pending;
            std::vector<SkinTask> tasks;
            std::vector<WorldSubIndexCopy> worldSubCopies;
            std::vector<std::thread> workers;
            std::mutex mtx;
            std::condition_variable cvStart;
            std::condition_variable cvDone;
            std::atomic<std::size_t> nextIndex{ 0 };
            std::size_t taskCount = 0;
            unsigned int frameNumber = 0;
            std::uint64_t generation = 0;
            std::size_t activeWorkers = 0;
            bool stopping = false;

            struct WorkerAccum
            {
                double skinMs = 0.0;
                std::uint32_t verts = 0;
                std::uint32_t executed = 0;
                std::uint32_t skippedPose = 0;
            };
            using ItemRunner = void (*)(const SkinTask&, unsigned int, bool, WorkerAccum&);
            ItemRunner runner = nullptr;
            std::vector<WorkerAccum> accums;

            ParallelSkinPool() = default;

            ~ParallelSkinPool()
            {
                {
                    std::lock_guard<std::mutex> lock(mtx);
                    stopping = true;
                    ++generation;
                }
                cvStart.notify_all();
                for (auto& t : workers)
                    if (t.joinable())
                        t.join();
            }

            void ensureWorkers()
            {
                if (!workers.empty())
                    return;
                const unsigned int hw = std::thread::hardware_concurrency();
                const unsigned int workerCount = hw > 2 ? std::min(hw - 1, 7u) : (hw > 1 ? 1u : 0u);
                accums.resize(workerCount + 1);
                workers.reserve(workerCount);
                for (unsigned int wi = 0; wi < workerCount; ++wi)
                {
                    workers.emplace_back([this, wi]() { workerLoop(wi); });
                }
            }

            void runWorkerRange(std::size_t slot);

            void workerLoop(std::size_t slot)
            {
                std::uint64_t seenGen = 0;
                for (;;)
                {
                    {
                        std::unique_lock<std::mutex> lock(mtx);
                        cvStart.wait(lock, [&]() { return stopping || generation != seenGen; });
                        if (stopping)
                            return;
                        seenGen = generation;
                    }
                    runWorkerRange(slot);
                    {
                        std::lock_guard<std::mutex> lock(mtx);
                        if (--activeWorkers == 0)
                            cvDone.notify_one();
                    }
                }
            }
        };

        ParallelSkinPool& skinPool()
        {
            static ParallelSkinPool sPool;
            return sPool;
        }

        inline bool isAffineMatrix(const osg::Matrixf& m) noexcept
        {
            const float* p = m.ptr();
            return std::abs(p[3]) < 1e-6f && std::abs(p[7]) < 1e-6f && std::abs(p[11]) < 1e-6f
                && std::abs(p[15] - 1.f) < 1e-6f;
        }

        inline void blendMatrix4x3(osg::Matrixf& dst, const osg::Matrixf& src, float weight) noexcept
        {
            float* d = dst.ptr();
            const float* s = src.ptr();
#if defined(__SSE2__)
            const __m128 w = _mm_set1_ps(weight);
            _mm_storeu_ps(d + 0, _mm_add_ps(_mm_loadu_ps(d + 0), _mm_mul_ps(_mm_loadu_ps(s + 0), w)));
            _mm_storeu_ps(d + 4, _mm_add_ps(_mm_loadu_ps(d + 4), _mm_mul_ps(_mm_loadu_ps(s + 4), w)));
            _mm_storeu_ps(d + 8, _mm_add_ps(_mm_loadu_ps(d + 8), _mm_mul_ps(_mm_loadu_ps(s + 8), w)));
            _mm_storeu_ps(d + 12, _mm_add_ps(_mm_loadu_ps(d + 12), _mm_mul_ps(_mm_loadu_ps(s + 12), w)));
#else
            for (int r = 0; r < 16; r += 4)
            {
                d[r + 0] += s[r + 0] * weight;
                d[r + 1] += s[r + 1] * weight;
                d[r + 2] += s[r + 2] * weight;
            }
#endif
        }

        inline void initScaledMatrix4x3(osg::Matrixf& dst, const osg::Matrixf& src, float weight) noexcept
        {
            float* d = dst.ptr();
            const float* s = src.ptr();
#if defined(__SSE2__)
            const __m128 w = _mm_set1_ps(weight);
            _mm_storeu_ps(d + 0, _mm_mul_ps(_mm_loadu_ps(s + 0), w));
            _mm_storeu_ps(d + 4, _mm_mul_ps(_mm_loadu_ps(s + 4), w));
            _mm_storeu_ps(d + 8, _mm_mul_ps(_mm_loadu_ps(s + 8), w));
            _mm_storeu_ps(d + 12, _mm_mul_ps(_mm_loadu_ps(s + 12), w));
#else
            for (int r = 0; r < 16; r += 4)
            {
                d[r + 0] = s[r + 0] * weight;
                d[r + 1] = s[r + 1] * weight;
                d[r + 2] = s[r + 2] * weight;
            }
#endif
            d[3] = 0.f;
            d[7] = 0.f;
            d[11] = 0.f;
            d[15] = 1.f;
        }

        inline osg::Matrixf cofactor3x3Matrix(const osg::Matrixf& m) noexcept
        {
            const float m00 = m(0, 0), m01 = m(0, 1), m02 = m(0, 2);
            const float m10 = m(1, 0), m11 = m(1, 1), m12 = m(1, 2);
            const float m20 = m(2, 0), m21 = m(2, 1), m22 = m(2, 2);
            return osg::Matrixf(
                m11 * m22 - m12 * m21, m12 * m20 - m10 * m22, m10 * m21 - m11 * m20, 0.f,
                m21 * m02 - m22 * m01, m22 * m00 - m20 * m02, m20 * m01 - m21 * m00, 0.f,
                m01 * m12 - m02 * m11, m02 * m10 - m00 * m12, m00 * m11 - m01 * m10, 0.f,
                0.f, 0.f, 0.f, 1.f);
        }

        inline void skinVerticesAffineWithNormalMat(const osg::Matrixf& m, const osg::Matrixf& normM,
            const std::uint16_t* verts, std::size_t count, const osg::Vec3f* posSrc, osg::Vec3f* posDst,
            const osg::Vec3f* normSrc, osg::Vec3f* normDst, const osg::Vec4f* tangSrc, osg::Vec4f* tangDst) noexcept
        {
#if defined(__SSE2__)
            const float* mp = m.ptr();
            const __m128 r0 = _mm_loadu_ps(mp + 0);
            const __m128 r1 = _mm_loadu_ps(mp + 4);
            const __m128 r2 = _mm_loadu_ps(mp + 8);
            const __m128 r3 = _mm_loadu_ps(mp + 12);
            const float* nmp = normM.ptr();
            const __m128 nr0 = _mm_loadu_ps(nmp + 0);
            const __m128 nr1 = _mm_loadu_ps(nmp + 4);
            const __m128 nr2 = _mm_loadu_ps(nmp + 8);
            alignas(16) float tmp[4];

            if (normDst && tangDst)
            {
                for (std::size_t i = 0; i < count; ++i)
                {
                    const std::uint16_t v = verts[i];
                    const osg::Vec3f& p = posSrc[v];
                    const __m128 rp = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.x()), r0), _mm_mul_ps(_mm_set1_ps(p.y()), r1)),
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.z()), r2), r3));
                    _mm_store_ps(tmp, rp);
                    posDst[v].set(tmp[0], tmp[1], tmp[2]);

                    const osg::Vec3f& n = normSrc[v];
                    const __m128 rn = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(n.x()), nr0), _mm_mul_ps(_mm_set1_ps(n.y()), nr1)),
                        _mm_mul_ps(_mm_set1_ps(n.z()), nr2));
                    _mm_store_ps(tmp, rn);
                    normDst[v].set(tmp[0], tmp[1], tmp[2]);

                    const osg::Vec4f& t = tangSrc[v];
                    const __m128 rt = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(t.x()), r0), _mm_mul_ps(_mm_set1_ps(t.y()), r1)),
                        _mm_mul_ps(_mm_set1_ps(t.z()), r2));
                    _mm_store_ps(tmp, rt);
                    tangDst[v].set(tmp[0], tmp[1], tmp[2], t.w());
                }
            }
            else if (normDst)
            {
                for (std::size_t i = 0; i < count; ++i)
                {
                    const std::uint16_t v = verts[i];
                    const osg::Vec3f& p = posSrc[v];
                    const __m128 rp = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.x()), r0), _mm_mul_ps(_mm_set1_ps(p.y()), r1)),
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.z()), r2), r3));
                    _mm_store_ps(tmp, rp);
                    posDst[v].set(tmp[0], tmp[1], tmp[2]);

                    const osg::Vec3f& n = normSrc[v];
                    const __m128 rn = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(n.x()), nr0), _mm_mul_ps(_mm_set1_ps(n.y()), nr1)),
                        _mm_mul_ps(_mm_set1_ps(n.z()), nr2));
                    _mm_store_ps(tmp, rn);
                    normDst[v].set(tmp[0], tmp[1], tmp[2]);
                }
            }
            else
            {
                for (std::size_t i = 0; i < count; ++i)
                {
                    const std::uint16_t v = verts[i];
                    const osg::Vec3f& p = posSrc[v];
                    const __m128 rp = _mm_add_ps(
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.x()), r0), _mm_mul_ps(_mm_set1_ps(p.y()), r1)),
                        _mm_add_ps(_mm_mul_ps(_mm_set1_ps(p.z()), r2), r3));
                    _mm_store_ps(tmp, rp);
                    posDst[v].set(tmp[0], tmp[1], tmp[2]);
                    if (tangDst)
                    {
                        const osg::Vec4f& t = tangSrc[v];
                        const __m128 rt = _mm_add_ps(
                            _mm_add_ps(_mm_mul_ps(_mm_set1_ps(t.x()), r0), _mm_mul_ps(_mm_set1_ps(t.y()), r1)),
                            _mm_mul_ps(_mm_set1_ps(t.z()), r2));
                        _mm_store_ps(tmp, rt);
                        tangDst[v].set(tmp[0], tmp[1], tmp[2], t.w());
                    }
                }
            }
#else
            const float m00 = m(0, 0), m01 = m(0, 1), m02 = m(0, 2);
            const float m10 = m(1, 0), m11 = m(1, 1), m12 = m(1, 2);
            const float m20 = m(2, 0), m21 = m(2, 1), m22 = m(2, 2);
            const float m30 = m(3, 0), m31 = m(3, 1), m32 = m(3, 2);
            const float n00 = normM(0, 0), n01 = normM(0, 1), n02 = normM(0, 2);
            const float n10 = normM(1, 0), n11 = normM(1, 1), n12 = normM(1, 2);
            const float n20 = normM(2, 0), n21 = normM(2, 1), n22 = normM(2, 2);
            for (std::size_t i = 0; i < count; ++i)
            {
                const std::uint16_t v = verts[i];
                const osg::Vec3f& p = posSrc[v];
                posDst[v].set(
                    m00 * p.x() + m10 * p.y() + m20 * p.z() + m30,
                    m01 * p.x() + m11 * p.y() + m21 * p.z() + m31,
                    m02 * p.x() + m12 * p.y() + m22 * p.z() + m32);
                if (normDst)
                {
                    const osg::Vec3f& n = normSrc[v];
                    normDst[v].set(
                        n00 * n.x() + n10 * n.y() + n20 * n.z(),
                        n01 * n.x() + n11 * n.y() + n21 * n.z(),
                        n02 * n.x() + n12 * n.y() + n22 * n.z());
                }
                if (tangDst)
                {
                    const osg::Vec4f& t = tangSrc[v];
                    tangDst[v].set(
                        m00 * t.x() + m10 * t.y() + m20 * t.z(),
                        m01 * t.x() + m11 * t.y() + m21 * t.z(),
                        m02 * t.x() + m12 * t.y() + m22 * t.z(),
                        t.w());
                }
            }
#endif
        }

        inline void skinVerticesAffine(const osg::Matrixf& m, const std::uint16_t* verts, std::size_t count,
            const osg::Vec3f* posSrc, osg::Vec3f* posDst, const osg::Vec3f* normSrc, osg::Vec3f* normDst,
            const osg::Vec4f* tangSrc, osg::Vec4f* tangDst) noexcept
        {
            skinVerticesAffineWithNormalMat(m, m, verts, count, posSrc, posDst, normSrc, normDst, tangSrc, tangDst);
        }
    }

    void RigGeometry::InfluenceData::rebuildFlatInfluences(std::size_t numVertices)
    {
        mFlatGroups.clear();
        mFlatVertices.clear();
        mOverflowGroupIndices.clear();
        mUninfluencedVertices.clear();

        std::vector<std::uint8_t> influenced(numVertices, 0);
        std::size_t totalVerts = 0;
        for (const auto& [influences, verts] : mInfluences)
        {
            if (!influences.empty() && influences.size() <= 4)
                totalVerts += verts.size();
            if (!influences.empty() && numVertices > 0)
                for (unsigned short v : verts)
                    if (v < numVertices)
                        influenced[v] = 1;
        }
        for (std::size_t v = 0; v < numVertices; ++v)
            if (!influenced[v])
                mUninfluencedVertices.push_back(static_cast<std::uint16_t>(v));

        mFlatGroups.reserve(mInfluences.size());
        mFlatVertices.reserve(totalVerts);

        for (std::size_t gi = 0; gi < mInfluences.size(); ++gi)
        {
            const auto& [influences, verts] = mInfluences[gi];
            if (influences.empty() || verts.empty())
                continue;
            if (influences.size() <= 4)
            {
                FlatInfluenceGroup fg;
                fg.count = static_cast<std::uint8_t>(influences.size());
                for (std::size_t k = 0; k < influences.size(); ++k)
                {
                    fg.bones[k] = static_cast<std::uint16_t>(influences[k].first);
                    fg.weights[k] = influences[k].second;
                }
                fg.vertOffset = static_cast<std::uint32_t>(mFlatVertices.size());
                fg.vertCount = static_cast<std::uint32_t>(verts.size());
                mFlatVertices.insert(mFlatVertices.end(), verts.begin(), verts.end());
                mFlatGroups.push_back(fg);
            }
            else
            {
                mOverflowGroupIndices.push_back(gi);
            }
        }
    }

    osg::Matrix computeLocalToWorldUnmasked(const osg::NodePath& path, bool ignoreCameras)
    {
        osg::Matrix matrix;
        std::size_t start = 0;
        if (ignoreCameras)
        {
            for (std::size_t j = path.size(); j-- > 0;)
            {
                if (const osg::Camera* camera = path[j]->asCamera())
                {
                    if (camera->getReferenceFrame() != osg::Transform::RELATIVE_RF || camera->getNumParents() == 0)
                    {
                        start = j + 1;
                        break;
                    }
                }
            }
        }
        for (std::size_t i = start; i < path.size(); ++i)
            if (const osg::Transform* transform = path[i]->asTransform())
                transform->computeLocalToWorldMatrix(matrix, nullptr);
        return matrix;
    }

    RigGeometry::RigGeometry()
    {
        setNumChildrenRequiringUpdateTraversal(1);
        // update done in accept(NodeVisitor&)
    }

    RigGeometry::RigGeometry(const RigGeometry& copy, const osg::CopyOp& copyop)
        : Drawable(copy, copyop)
        , mSkinTransform(copy.mData ? copy.mData->mTransform : osg::Matrixf())
        , mData(copy.mData)
    {
        setSourceGeometry(copy.mSourceGeometry);
        setNumChildrenRequiringUpdateTraversal(1);
    }

    void RigGeometry::setSourceGeometry(osg::ref_ptr<osg::Geometry> sourceGeometry)
    {
        if (mSurfaceDecals && mSourceGeometry != sourceGeometry)
            mSurfaceDecals->clear();
        if (mSkeleton)
            mSkeleton->bumpStructureVersion();
        mSkinPoses.reset();
        mLastSkinnedPoseVersion = 0;
        mLastBoundsPoseVersion = 0;
        mBatchedStreamFrame = 0;
        mStreamedView.frameTag = 0;
        for (unsigned int i = 0; i < 2; ++i)
            mGeometry[i] = nullptr;

        mSourceGeometry = sourceGeometry;

        for (unsigned int i = 0; i < 2; ++i)
        {
            const osg::Geometry& from = *sourceGeometry;

            // DO NOT COPY AND PASTE THIS CODE. Cloning osg::Geometry without also cloning its contained Arrays is
            // generally unsafe. In this specific case the operation is safe under the following two assumptions:
            // - When Arrays are removed or replaced in the cloned geometry, the original Arrays in their place must
            // outlive the cloned geometry regardless. (ensured by mSourceGeometry)
            // - Arrays that we add or replace in the cloned geometry must be explicitely forbidden from reusing
            // BufferObjects of the original geometry. (ensured by vbo below)
            mGeometry[i] = new osg::Geometry(from, osg::CopyOp::SHALLOW_COPY);
            mGeometry[i]->getOrCreateUserDataContainer()->addUserObject(mSourceGeometry.get());

            osg::Geometry& to = *mGeometry[i];
            to.setSupportsDisplayList(false);
            to.setUseVertexBufferObjects(true);
            to.setCullingActive(false); // make sure to disable culling since that's handled by this class
            to.setComputeBoundingBoxCallback(new CopyBoundingBoxCallback());
            to.setComputeBoundingSphereCallback(new CopyBoundingSphereCallback());

            // vertices and normals are modified every frame, so we need to deep copy them.
            // assign a dedicated VBO to make sure that modifications don't interfere with source geometry's VBO.
            osg::ref_ptr<osg::VertexBufferObject> vbo(new osg::VertexBufferObject);
            vbo->setUsage(GL_DYNAMIC_DRAW_ARB);

            osg::ref_ptr<osg::Array> vertexArray
                = static_cast<osg::Array*>(from.getVertexArray()->clone(osg::CopyOp::DEEP_COPY_ALL));
            if (vertexArray)
            {
                vertexArray->setVertexBufferObject(vbo);
                to.setVertexArray(vertexArray);
            }

            if (const osg::Array* normals = from.getNormalArray())
            {
                osg::ref_ptr<osg::Array> normalArray
                    = static_cast<osg::Array*>(normals->clone(osg::CopyOp::DEEP_COPY_ALL));
                if (normalArray)
                {
                    normalArray->setVertexBufferObject(vbo);
                    to.setNormalArray(normalArray, osg::Array::BIND_PER_VERTEX);
                }
            }

            if (const osg::Vec4Array* tangents = dynamic_cast<const osg::Vec4Array*>(from.getTexCoordArray(7)))
            {
                mSourceTangents = tangents;
                osg::ref_ptr<osg::Array> tangentArray
                    = static_cast<osg::Array*>(tangents->clone(osg::CopyOp::DEEP_COPY_ALL));
                tangentArray->setVertexBufferObject(vbo);
                to.setTexCoordArray(7, tangentArray, osg::Array::BIND_PER_VERTEX);
            }
            else
                mSourceTangents = nullptr;
        }
    }

    osg::ref_ptr<osg::Geometry> RigGeometry::getSourceGeometry() const
    {
        return mSourceGeometry;
    }

    SurfaceDecals* RigGeometry::getOrCreateSurfaceDecals()
    {
        if (!mSurfaceDecals)
        {
            mSurfaceDecals = new SurfaceDecals;
            if (mSkeleton)
                mSkeleton->bumpStructureVersion();
        }
        return mSurfaceDecals.get();
    }

    osg::ref_ptr<osg::Geometry> RigGeometry::snapshotWorldGeometry(const osg::NodePath& path,
        const std::function<std::optional<osg::Matrixf>(std::string_view)>& boneWorld, bool positionsOnly,
        bool dynamicArraysOnly, const std::optional<osg::Vec3d>& referenceOrigin)
    {
        if (!mData || !mSourceGeometry || path.size() < 2) return {};
        auto skel = std::find_if(path.begin(), path.end(), [](osg::Node* n) {
            return dynamic_cast<Skeleton*>(n) != nullptr;
        });
        if (skel == path.end()) return {};
        osg::Matrixf skeletonInverse, drawableWorld;
        if (referenceOrigin)
        {
            auto skeletonWorld = computeLocalToWorldUnmasked(osg::NodePath(path.begin(), skel + 1));
            auto localDrawableWorld = computeLocalToWorldUnmasked(path);
            skeletonWorld.setTrans(skeletonWorld.getTrans() - *referenceOrigin);
            localDrawableWorld.setTrans(localDrawableWorld.getTrans() - *referenceOrigin);
            skeletonInverse = osg::Matrixf::inverse(skeletonWorld);
            drawableWorld = localDrawableWorld;
        }
        else
        {
            // Head and bisection snapshots evaluate the full skeleton path.
            skeletonInverse = osg::Matrixf::inverse(
                computeLocalToWorldUnmasked(osg::NodePath(path.begin(), skel + 1)));
            drawableWorld = computeLocalToWorldUnmasked(path);
        }
        const osg::Matrixf suffix = skinTransform(path, skel) * drawableWorld;
        std::vector<osg::Matrixf> matrices;
        for (const auto& info : mData->mBones)
        {
            auto world = boneWorld(info.mName);
            if (!world) return {};
            matrices.push_back(info.mInvBindMatrix * *world * skeletonInverse);
        }
        osg::ref_ptr<osg::Geometry> out;
        if (positionsOnly || dynamicArraysOnly)
        {
            const auto* source = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
            if (!source) return {};
            // Pure CPU arrays constructed via iterator range so OSG never attaches
            // transient snapshot arrays to mSourceGeometry's shared VertexBufferObject
            // while DrawThreadPerContext is compiling it.
            out = new osg::Geometry;
            out->setUseVertexBufferObjects(false);
            out->setVertexArray(new osg::Vec3Array(source->begin(), source->end()));
            if (dynamicArraysOnly && !positionsOnly)
            {
                // Actor-owned transient skinning output. Do not clone materials,
                // textures, topology, or cached model state on every frame.
                if (const auto* normals = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray()))
                    out->setNormalArray(new osg::Vec3Array(normals->begin(), normals->end()),
                        static_cast<osg::Array::Binding>(normals->getBinding()));
                if (const auto* tangents = dynamic_cast<const osg::Vec4Array*>(mSourceGeometry->getTexCoordArray(7)))
                    out->setTexCoordArray(7, new osg::Vec4Array(tangents->begin(), tangents->end()));
            }
        }
        else
            out = new osg::Geometry(*mSourceGeometry, osg::CopyOp::DEEP_COPY_ALL);
        auto* positions = dynamic_cast<osg::Vec3Array*>(out->getVertexArray());
        auto* normals = dynamic_cast<osg::Vec3Array*>(out->getNormalArray());
        if (!positions) return {};
        const auto* sourcePositions=static_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        const auto* sourceNormals=dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const auto* sourceTangents=dynamic_cast<const osg::Vec4Array*>(mSourceGeometry->getTexCoordArray(7));
        auto* tangents=dynamic_cast<osg::Vec4Array*>(out->getTexCoordArray(7));
        // Match cull's unchanged bind-space fallback for vertices with no influences.
        for(auto& p:*positions) p=p*drawableWorld;
        if(normals)for(auto& n:*normals)n=osg::Matrixf::transform3x3(n,drawableWorld);
        if(tangents)for(auto& t:*tangents)t=osg::Vec4f(osg::Matrixf::transform3x3(osg::Vec3f(t.x(),t.y(),t.z()),drawableWorld),t.w());
        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            osg::Matrixf matrix(0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,1);
            for (const auto& [index, weight] : influences)
                for (int i=0; i<16; ++i)
                    if (i%4 != 3) matrix.ptr()[i] += matrices[index].ptr()[i] * weight;
            matrix *= suffix;
            for (auto vertex : vertices)
            {
                (*positions)[vertex] = (*sourcePositions)[vertex] * matrix;
                if (normals && normals->size() == positions->size())
                    (*normals)[vertex] = osg::Matrixf::transform3x3((*sourceNormals)[vertex], matrix);
                if(tangents && tangents->size()==positions->size())
                {
                    const auto& t=(*sourceTangents)[vertex];
                    (*tangents)[vertex]=osg::Vec4f(osg::Matrixf::transform3x3(osg::Vec3f(t.x(),t.y(),t.z()),matrix),t.w());
                }
            }
        }
        return out;
    }

    void RigGeometry::setBonePoseOverrides(BonePoseOverrides overrides)
    {
        mBonePoseOverrides=std::move(overrides);
        mHasBonePoseOverrides=!mBonePoseOverrides.empty();
        mBoneOverrideLookup.clear();
        mSkeleton=nullptr;mNodes.clear();mCachedSkinValid=false;mBoundsFirstFrame=true;mLastFrameNumber=~0u;
        mLastSkinnedPoseVersion=0;mLastBoundsPoseVersion=0;
    }

    void RigGeometry::clearBonePoseOverrides()
    {
        if(mBonePoseOverrides.empty())return;
        mBonePoseOverrides.clear();
        mHasBonePoseOverrides=false;
        mBoneOverrideLookup.clear();
        mSkeleton=nullptr;mNodes.clear();mCachedSkinValid=false;mBoundsFirstFrame=true;mLastFrameNumber=~0u;
        mLastSkinnedPoseVersion=0;mLastBoundsPoseVersion=0;
    }

    std::vector<std::string> RigGeometry::getInfluencingBoneNames() const
    {
        std::vector<std::string> result;
        if(mData)for(const auto& bone:mData->mBones)result.push_back(bone.mName);
        return result;
    }

    bool RigGeometry::getLastSkinnedRigLocalPositions(
        const osg::Vec3f*& outPtr, std::size_t& outCount, std::vector<osg::Vec3f>& scratch) const
    {
        if (mStreamedView.frameTag != 0 && mStreamedView.slot < kSkinStreamRingCount && mStreamedView.vertCount > 0)
        {
            const auto& s = RigSkinStreamPool::instance().slots[mStreamedView.slot];
            if (s.publishedTag.load(std::memory_order_acquire) == mStreamedView.frameTag
                && mStreamedView.posByteOffset + mStreamedView.vertCount * sizeof(osg::Vec3f) <= s.staging.size())
            {
                const auto* skelPos
                    = reinterpret_cast<const osg::Vec3f*>(s.staging.data() + mStreamedView.posByteOffset);
                if (mStreamedView.localToOutIsIdentity)
                {
                    outPtr = skelPos;
                    outCount = mStreamedView.vertCount;
                    return true;
                }
                const osg::Matrixf invLocalToOut = osg::Matrixf::inverse(mStreamedView.localToOut);
                scratch.resize(mStreamedView.vertCount);
                for (std::size_t i = 0; i < mStreamedView.vertCount; ++i)
                    scratch[i] = skelPos[i] * invLocalToOut;
                outPtr = scratch.data();
                outCount = mStreamedView.vertCount;
                return true;
            }
        }
        const auto* geometry = getGeometry(mLastFrameNumber);
        if (!geometry)
            return false;
        const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray());
        if (!vertices || vertices->empty())
            return false;
        outPtr = vertices->asVector().data();
        outCount = vertices->size();
        return true;
    }

    std::string_view RigGeometry::getHitBone(unsigned primitive, const osg::Vec3d& point) const
    {
        const auto* geometry = getGeometry(mLastFrameNumber);
        if (!geometry || !mData)
            return {};
        const osg::Vec3f* vertsPtr = nullptr;
        std::size_t vertCount = 0;
        std::vector<osg::Vec3f> scratch;
        if (!getLastSkinnedRigLocalPositions(vertsPtr, vertCount, scratch))
            return {};

        // RigGeometry is a Drawable, so OSG does not reliably supply an
        // indexList and ratioList. Use the same triangle order as accept().
        struct Triangle
        {
            unsigned wanted = 0, current = 0;
            std::array<unsigned, 3> indices{};
            void operator()(unsigned a, unsigned b, unsigned c)
            {
                if (current++ == wanted)
                    indices = { a, b, c };
            }
        };
        osg::TriangleIndexFunctor<Triangle> hit;
        hit.wanted = primitive;
        geometry->accept(hit);
        if (primitive >= hit.current || *std::max_element(hit.indices.begin(), hit.indices.end()) >= vertCount)
            return {};
        const osg::Vec3d a = vertsPtr[hit.indices[0]];
        const osg::Vec3d u = osg::Vec3d(vertsPtr[hit.indices[1]]) - a;
        const osg::Vec3d v = osg::Vec3d(vertsPtr[hit.indices[2]]) - a;
        const auto normal = u ^ v;
        const double area = normal.length2();
        if (area < 1e-16)
            return {};
        const double bWeight = (((point - a) ^ v) * normal) / area;
        const double cWeight = ((u ^ (point - a)) * normal) / area;
        const std::array<double, 3> barycentric{ 1. - bWeight - cWeight, bWeight, cWeight };
        // Aggregate across all three corners. Picking the nearest vertex
        // alone can send the same hit to either side of a blended joint.
        std::vector<double> weights(mData->mBones.size());
        for (const auto& [influences, indices] : mData->mInfluences)
        {
            double weight = 0;
            for (std::size_t corner = 0; corner < 3; ++corner)
                if (std::binary_search(indices.begin(), indices.end(), hit.indices[corner]))
                    weight += std::clamp(barycentric[corner], 0., 1.);
            if (weight > 0)
                for (const auto& [bone, influence] : influences)
                    if (bone < weights.size())
                        weights[bone] += weight * influence;
        }
        const auto best = std::max_element(weights.begin(), weights.end());
        if (best == weights.end() || *best <= 0)
            return {};
        return mData->mBones[best - weights.begin()].mName;
    }

    std::vector<unsigned short> RigGeometry::getVerticesInfluencedBy(std::string_view name) const
    {
        std::vector<unsigned short> result;
        if(!mData)return result;
        for(const auto& [influences,vertices]:mData->mInfluences)
            for(const auto& [index,weight]:influences)
                if(weight>0.f && Misc::StringUtils::ciEqual(mData->mBones[index].mName,name))
                {result.insert(result.end(),vertices.begin(),vertices.end());break;}
        return result;
    }

    void RigGeometry::accumulateBoneWeights(std::string_view name, std::vector<float>& weights) const
    {
        if (!mData)
            return;
        for (const auto& [influences, vertices] : mData->mInfluences)
            for (const auto& [index, weight] : influences)
                if (weight > 0.f && Misc::StringUtils::ciEqual(mData->mBones[index].mName, name))
                {
                    for (unsigned short vertex : vertices)
                        if (vertex < weights.size())
                            weights[vertex] += weight;
                    break;
                }
    }

    std::optional<float> RigGeometry::getBoneLocalMaxX(std::string_view name) const
    {
        if (!mData || !mSourceGeometry)
            return {};
        const auto* vertices = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!vertices)
            return {};
        std::optional<float> result;
        for (const auto& [influences, indices] : mData->mInfluences)
            for (const auto& [bone, weight] : influences)
            {
                const auto& info = mData->mBones[bone];
                if (weight <= .5f || !Misc::StringUtils::ciEqual(info.mName, name))
                    continue;
                for (const auto index : indices)
                    if (index < vertices->size())
                    {
                        const float x = ((*vertices)[index] * info.mInvBindMatrix).x();
                        if (std::isfinite(x) && (!result || x > *result))
                            result = x;
                    }
            }
        return result;
    }

    std::vector<RigGeometry::BoneVertex> RigGeometry::collectDominantBoneVertices(const osg::NodePath& path,
        const std::function<std::optional<osg::Matrixf>(std::string_view)>& boneWorld,
        std::vector<BoneVertex>* contributions) const
    {
        std::vector<BoneVertex> result;
        if (!mData || !mSourceGeometry || path.size() < 2)
            return result;
        const auto* sourcePositions = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!sourcePositions || sourcePositions->empty())
            return result;
        auto skel = std::find_if(path.begin(), path.end(), [](osg::Node* n) {
            return dynamic_cast<Skeleton*>(n) != nullptr;
        });
        if (skel == path.end())
            return result;
        const osg::Matrixf skeletonInverse
            = osg::Matrixf::inverse(computeLocalToWorldUnmasked(osg::NodePath(path.begin(), skel + 1)));
        const osg::Matrixf drawableWorld = computeLocalToWorldUnmasked(path);
        const osg::Matrixf suffix = skinTransform(path, skel) * drawableWorld;
        std::vector<std::optional<osg::Matrixf>> matrices;
        matrices.reserve(mData->mBones.size());
        for (const auto& info : mData->mBones)
        {
            if (auto world = boneWorld(info.mName))
                matrices.emplace_back(info.mInvBindMatrix * *world * skeletonInverse);
            else
                matrices.emplace_back(std::nullopt);
        }
        result.reserve(sourcePositions->size());
        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            std::size_t bestBone = mData->mBones.size();
            float bestWeight = 0.f;
            float totalWeight = 0.f;
            osg::Matrixf matrix(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
            for (const auto& [index, weight] : influences)
            {
                if (index >= matrices.size() || !matrices[index] || weight <= 0.f)
                    continue;
                totalWeight += weight;
                if (weight > bestWeight)
                {
                    bestWeight = weight;
                    bestBone = index;
                }
                for (int i = 0; i < 16; ++i)
                    if (i % 4 != 3)
                        matrix.ptr()[i] += matrices[index]->ptr()[i] * weight;
            }
            if (bestBone >= mData->mBones.size() || totalWeight <= 1e-4f)
                continue;
            if (std::abs(totalWeight - 1.f) > 1e-3f)
            {
                const float invTotal = 1.f / totalWeight;
                for (int i = 0; i < 16; ++i)
                    if (i % 4 != 3)
                        matrix.ptr()[i] *= invTotal;
            }
            matrix *= suffix;
            if (contributions && totalWeight > bestWeight)
            {
                for (const auto& [index, weight] : influences)
                {
                    if (index >= matrices.size() || !matrices[index] || weight <= 0.f)
                        continue;
                    const osg::Matrixf pose = *matrices[index] * suffix;
                    for (unsigned short vertex : vertices)
                    {
                        if (vertex >= sourcePositions->size())
                            continue;
                        const osg::Vec3f point = (*sourcePositions)[vertex] * pose;
                        if (std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z()))
                            contributions->push_back({ mData->mBones[index].mName, point, weight / totalWeight, vertex });
                    }
                }
            }
            const std::string& ownerName = mData->mBones[bestBone].mName;
            for (unsigned short vertex : vertices)
            {
                if (vertex >= sourcePositions->size())
                    continue;
                const osg::Vec3f pos = (*sourcePositions)[vertex] * matrix;
                if (std::isfinite(pos.x()) && std::isfinite(pos.y()) && std::isfinite(pos.z()))
                    result.push_back({ ownerName, pos, bestWeight / totalWeight, vertex });
            }
        }
        return result;
    }

    void RigGeometry::slimAroundBones(const std::map<std::string, float, std::less<>>& factors)
    {
        if (!mData || !mSourceGeometry)
            return;
        const auto* source = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!source)
            return;
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array(*source, osg::CopyOp::DEEP_COPY_ALL);
        bool changed = false;
        for (const auto& [influences, list] : mData->mInfluences)
        {
            for (const unsigned short index : list)
            {
                if (index >= source->size())
                    continue;
                const osg::Vec3f original = (*source)[index];
                osg::Vec3f offset;
                // Weighted per bone, so a vertex shared with the torso moves only by the arm's share.
                for (const auto& [bone, weight] : influences)
                {
                    const auto& info = mData->mBones[bone];
                    const auto factor = std::find_if(factors.begin(), factors.end(),
                        [&](const auto& item) { return Misc::StringUtils::ciEqual(item.first, info.mName); });
                    if (factor == factors.end() || weight <= 0.f)
                        continue;
                    osg::Vec3f local = original * info.mInvBindMatrix;
                    local.y() *= factor->second;
                    local.z() *= factor->second;
                    offset += (local * osg::Matrixf::inverse(info.mInvBindMatrix) - original) * weight;
                }
                if (offset.length2() > 0.f)
                {
                    (*vertices)[index] = original + offset;
                    changed = true;
                }
            }
        }
        if (!changed)
            return;
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry(*mSourceGeometry, osg::CopyOp::SHALLOW_COPY);
        geometry->setVertexArray(vertices);
        setSourceGeometry(geometry);
    }

    void RigGeometry::removeTrianglesOfBones(const std::vector<std::string>& bones)
    {
        if (!mData || !mSourceGeometry)
            return;
        const auto* source = mSourceGeometry->getVertexArray();
        if (!source)
            return;
        // A vertex belongs to these bones when they hold most of its weight.
        std::vector<char> owned(source->getNumElements(), 0);
        for (const auto& [influences, list] : mData->mInfluences)
        {
            float share = 0.f;
            for (const auto& [bone, weight] : influences)
                for (const std::string& name : bones)
                    if (Misc::StringUtils::ciEqual(mData->mBones[bone].mName, name))
                        share += weight;
            if (share > .5f)
                for (const unsigned short index : list)
                    if (index < owned.size())
                        owned[index] = 1;
        }
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry(*mSourceGeometry, osg::CopyOp::SHALLOW_COPY);
        geometry->removePrimitiveSet(0, geometry->getNumPrimitiveSets());
        bool changed = false;
        for (unsigned int set = 0; set < mSourceGeometry->getNumPrimitiveSets(); ++set)
        {
            auto* primitives = mSourceGeometry->getPrimitiveSet(set);
            auto* elements = primitives->getDrawElements();
            if (!elements || primitives->getMode() != GL_TRIANGLES)
            {
                geometry->addPrimitiveSet(primitives);
                continue;
            }
            osg::ref_ptr<osg::DrawElementsUInt> kept = new osg::DrawElementsUInt(GL_TRIANGLES);
            for (unsigned int i = 0; i + 2 < elements->getNumIndices(); i += 3)
            {
                const unsigned int a = elements->index(i), b = elements->index(i + 1), d = elements->index(i + 2);
                if (a < owned.size() && b < owned.size() && d < owned.size() && owned[a] && owned[b] && owned[d])
                {
                    changed = true;
                    continue;
                }
                kept->push_back(a);
                kept->push_back(b);
                kept->push_back(d);
            }
            if (kept->size())
                geometry->addPrimitiveSet(kept);
        }
        if (changed)
            setSourceGeometry(geometry);
    }

    void RigGeometry::retainTrianglesOfBones(const std::vector<std::string>& bones)
    {
        if (!mData || !mSourceGeometry || !mSourceGeometry->getVertexArray())
            return;
        std::vector<bool> retainedBones(mData->mBones.size(), false);
        for (std::size_t index = 0; index < retainedBones.size(); ++index)
            retainedBones[index] = std::any_of(bones.begin(), bones.end(), [&](const std::string& name) {
                return Misc::StringUtils::ciEqual(mData->mBones[index].mName, name);
            });
        std::vector<bool> retainedVertices(mSourceGeometry->getVertexArray()->getNumElements(), false);
        auto data = std::make_shared<InfluenceData>(*mData);
        data->mInfluences.clear();
        bool changed = false;
        for (const auto& [weights, vertices] : mData->mInfluences)
        {
            float retainedWeight = 0.f, totalWeight = 0.f;
            for (const auto& [bone, weight] : weights)
            {
                totalWeight += weight;
                if (retainedBones[bone])
                    retainedWeight += weight;
            }
            if (!(retainedWeight > totalWeight * .5f) || !(retainedWeight > 0.f))
            {
                changed = true;
                continue;
            }
            BoneWeights fitted;
            for (const auto& [bone, weight] : weights)
                if (retainedBones[bone] && weight > 0.f)
                    fitted.emplace_back(bone, weight / retainedWeight);
            changed = changed || fitted != weights;
            data->mInfluences.emplace_back(std::move(fitted), vertices);
            for (const auto vertex : vertices)
                if (vertex < retainedVertices.size())
                    retainedVertices[vertex] = true;
        }
        // Empty influence lists are omitted by setInfluences. Even unchanged arm
        // weights do not mean that every indexed vertex belongs to an arm.
        for (unsigned int set = 0; !changed && set < mSourceGeometry->getNumPrimitiveSets(); ++set)
        {
            const auto* primitives = mSourceGeometry->getPrimitiveSet(set);
            for (unsigned int i = 0; i < primitives->getNumIndices(); ++i)
            {
                const auto vertex = primitives->index(i);
                if (vertex >= retainedVertices.size() || !retainedVertices[vertex])
                {
                    changed = true;
                    break;
                }
            }
        }
        if (!changed)
            return;

        struct ArmTriangles
        {
            const std::vector<bool>* vertices = nullptr;
            osg::DrawElementsUInt* indices = nullptr;
            void operator()(unsigned int a, unsigned int b, unsigned int c)
            {
                if (a < vertices->size() && b < vertices->size() && c < vertices->size()
                    && (*vertices)[a] && (*vertices)[b] && (*vertices)[c])
                {
                    indices->push_back(a);
                    indices->push_back(b);
                    indices->push_back(c);
                }
            }
        };
        osg::ref_ptr<osg::DrawElementsUInt> indices = new osg::DrawElementsUInt(GL_TRIANGLES);
        osg::TriangleIndexFunctor<ArmTriangles> triangles;
        triangles.vertices = &retainedVertices;
        triangles.indices = indices;
        mSourceGeometry->accept(triangles);
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry(*mSourceGeometry, osg::CopyOp::SHALLOW_COPY);
        geometry->removePrimitiveSet(0, geometry->getNumPrimitiveSets());
        if (!indices->empty())
            geometry->addPrimitiveSet(indices);
        data->rebuildFlatInfluences();
        mData = std::move(data); // Detach shared skin weights for this arm instance only.
        setSourceGeometry(geometry);
    }

    osg::Matrixf RigGeometry::getBoneMatrix(std::size_t index) const
    {
        if (mHasBonePoseOverrides)
        {
            if (index < mBoneOverrideLookup.size())
            {
                if (const BonePoseOverride* ov = mBoneOverrideLookup[index]; ov && ov->anchorNode)
                    return ov->relative * ov->anchorNode->mMatrixInSkeletonSpace;
            }
            else if (auto found = mBonePoseOverrides.find(mData->mBones[index].mName);
                found != mBonePoseOverrides.end() && found->second.anchorNode)
            {
                return found->second.relative * found->second.anchorNode->mMatrixInSkeletonSpace;
            }
        }
        return mNodes[index]->mMatrixInSkeletonSpace;
    }

    bool RigGeometry::initFromParentSkeleton(osg::NodeVisitor* nv)
    {
        const osg::NodePath& path = nv->getNodePath();
        for (osg::NodePath::const_reverse_iterator it = path.rbegin() + 1; it != path.rend(); ++it)
        {
            osg::Node* node = *it;
            if (node->asTransform())
                continue;
            if (Skeleton* skel = dynamic_cast<Skeleton*>(node))
            {
                mSkeleton = skel;
                break;
            }
        }

        if (!mSkeleton)
        {
            Log(Debug::Error) << "Error: A RigGeometry did not find its parent skeleton";
            return false;
        }

        if (!mData)
        {
            Log(Debug::Error) << "Error: No influence data set on RigGeometry";
            return false;
        }

        mNodes.clear();
        mNodes.reserve(mData->mBones.size());
        for (const BoneInfo& info : mData->mBones)
        {
            mNodes.push_back(mSkeleton->getBone(info.mName));
            if (!mNodes.back())
                Log(Debug::Error) << "Error: RigGeometry did not find bone " << info.mName;
        }

        mHasBonePoseOverrides = !mBonePoseOverrides.empty();
        mBoneOverrideLookup.clear();
        if (mHasBonePoseOverrides)
        {
            for (auto& [name, pose] : mBonePoseOverrides)
                pose.anchorNode = mSkeleton->getBone(pose.anchor);
            mBoneOverrideLookup.resize(mData->mBones.size(), nullptr);
            for (std::size_t i = 0; i < mData->mBones.size(); ++i)
            {
                if (auto found = mBonePoseOverrides.find(mData->mBones[i].mName);
                    found != mBonePoseOverrides.end() && found->second.anchorNode)
                    mBoneOverrideLookup[i] = &found->second;
            }
        }

        buildSkinTransformCache(path);
        return true;
    }

    bool RigGeometry::SkinPose::matches(const SkinPose& previous) const
    {
        // Exact comparison keeps slow animation and morphing responsive, while
        // sleeping physical poses and paused animations need no vertex uploads.
        return previous.valid && sourceVersions == previous.sourceVersions && transform == previous.transform
            && bones.size() == previous.bones.size()
            && (bones.empty()
                || std::memcmp(bones.data(), previous.bones.data(), bones.size() * sizeof(osg::Matrixf)) == 0);
    }

    void RigGeometry::skinForFrame(unsigned int traversalNumber, double* outSkinMs, std::uint32_t* outVertsSkinned,
        bool* outExecuted, bool* outSkippedPose)
    {
        mLastFrameNumber = traversalNumber;
        mLastSkinnedPoseVersion = mSkeleton->getPoseVersion();
        osg::Geometry& geom = *getGeometry(mLastFrameNumber);

        const osg::Vec3Array* positionSrc = static_cast<osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        const osg::Vec3Array* normalSrc = static_cast<osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const osg::Vec4Array* tangentSrc = mSourceTangents;

        osg::Vec3Array* positionDst = static_cast<osg::Vec3Array*>(geom.getVertexArray());
        osg::Vec3Array* normalDst = static_cast<osg::Vec3Array*>(geom.getNormalArray());
        osg::Vec4Array* tangentDst = static_cast<osg::Vec4Array*>(geom.getTexCoordArray(7));

        const std::size_t boneCount = mNodes.size();
        mBoneMatScratch.resize(boneCount);
        const BoneInfo* boneInfos = mData->mBones.data();
        const Bone* const* nodes = mNodes.data();
        for (std::size_t bi = 0; bi < boneCount; ++bi)
        {
            if (nodes[bi] != nullptr)
                mBoneMatScratch[bi] = boneInfos[bi].mInvBindMatrix * getBoneMatrix(bi);
            else
                mBoneMatScratch[bi].makeIdentity();
        }

        const std::array<unsigned int, 3> srcVersions{ positionSrc->getModifiedCount(),
            normalSrc ? normalSrc->getModifiedCount() : 0u, tangentSrc ? tangentSrc->getModifiedCount() : 0u };

        if (!mSkinPoses)
            mSkinPoses = std::make_unique<std::array<SkinPose, 2>>();
        SkinPose& prev = (*mSkinPoses)[traversalNumber % 2];
        if (prev.valid && prev.sourceVersions == srcVersions && prev.transform == mSkinTransform
            && prev.bones.size() == boneCount
            && (boneCount == 0
                || std::memcmp(prev.bones.data(), mBoneMatScratch.data(), boneCount * sizeof(osg::Matrixf)) == 0))
        {
            if (outSkippedPose)
                *outSkippedPose = true;
            return;
        }

        const bool prof = outSkinMs != nullptr;
        const auto skinStart = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};
        std::uint32_t vertsSkinned = 0;

        const osg::Vec3f* posSrcPtr = positionSrc->empty() ? nullptr : &(*positionSrc)[0];
        osg::Vec3f* posDstPtr = positionDst->empty() ? nullptr : &(*positionDst)[0];
        const osg::Vec3f* normSrcPtr = (normalSrc && !normalSrc->empty()) ? &(*normalSrc)[0] : nullptr;
        osg::Vec3f* normDstPtr = (normalDst && !normalDst->empty()) ? &(*normalDst)[0] : nullptr;
        const osg::Vec4f* tangSrcPtr = (tangentSrc && !tangentSrc->empty()) ? &(*tangentSrc)[0] : nullptr;
        osg::Vec4f* tangDstPtr = (tangentDst && !tangentDst->empty()) ? &(*tangentDst)[0] : nullptr;

        const bool affine = isAffineMatrix(mSkinTransform);
        const osg::Matrixf* boneMats = mBoneMatScratch.data();

        // Fast contiguous SIMD path for all groups with <= 4 bone weights.
        if (affine && posSrcPtr && posDstPtr && !mData->mFlatGroups.empty())
        {
            const std::uint16_t* flatVerts = mData->mFlatVertices.data();
            for (const FlatInfluenceGroup& fg : mData->mFlatGroups)
            {
                osg::Matrixf resultMat;
                bool initialized = false;
                for (std::uint8_t k = 0; k < fg.count; ++k)
                {
                    const std::uint16_t idx = fg.bones[k];
                    if (nodes[idx] == nullptr)
                        continue;
                    if (!initialized)
                    {
                        initScaledMatrix4x3(resultMat, boneMats[idx], fg.weights[k]);
                        initialized = true;
                    }
                    else
                    {
                        blendMatrix4x3(resultMat, boneMats[idx], fg.weights[k]);
                    }
                }
                if (!initialized)
                    resultMat.set(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                else
                {
                    float* d = resultMat.ptr();
                    d[3] = 0.f;
                    d[7] = 0.f;
                    d[11] = 0.f;
                    d[15] = 1.f;
                }

                resultMat *= mSkinTransform;
                vertsSkinned += fg.vertCount;
                skinVerticesAffine(resultMat, flatVerts + fg.vertOffset, fg.vertCount, posSrcPtr, posDstPtr,
                    normSrcPtr, normDstPtr, tangSrcPtr, tangDstPtr);
            }

            for (std::size_t gi : mData->mOverflowGroupIndices)
            {
                const auto& [influences, vertices] = mData->mInfluences[gi];
                osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                for (const auto& [index, weight] : influences)
                {
                    if (nodes[index] == nullptr)
                        continue;
                    blendMatrix4x3(resultMat, boneMats[index], weight);
                }
                float* d = resultMat.ptr();
                d[3] = 0.f;
                d[7] = 0.f;
                d[11] = 0.f;
                d[15] = 1.f;
                resultMat *= mSkinTransform;
                vertsSkinned += static_cast<std::uint32_t>(vertices.size());
                skinVerticesAffine(resultMat, vertices.data(), vertices.size(), posSrcPtr, posDstPtr, normSrcPtr,
                    normDstPtr, tangSrcPtr, tangDstPtr);
            }
        }
        else
        {
            for (const auto& [influences, vertices] : mData->mInfluences)
            {
                osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                for (const auto& [index, weight] : influences)
                {
                    if (nodes[index] == nullptr)
                        continue;
                    blendMatrix4x3(resultMat, boneMats[index], weight);
                }
                float* d = resultMat.ptr();
                d[3] = 0.f;
                d[7] = 0.f;
                d[11] = 0.f;
                d[15] = 1.f;
                resultMat *= mSkinTransform;
                vertsSkinned += static_cast<std::uint32_t>(vertices.size());

                for (unsigned short vertex : vertices)
                {
                    (*positionDst)[vertex] = resultMat.preMult((*positionSrc)[vertex]);
                    if (normalDst)
                        (*normalDst)[vertex] = osg::Matrixf::transform3x3((*normalSrc)[vertex], resultMat);
                    if (tangentDst)
                    {
                        const osg::Vec4f& srcTangent = (*tangentSrc)[vertex];
                        osg::Vec3f transformedTangent = osg::Matrixf::transform3x3(
                            osg::Vec3f(srcTangent.x(), srcTangent.y(), srcTangent.z()), resultMat);
                        (*tangentDst)[vertex] = osg::Vec4f(transformedTangent, srcTangent.w());
                    }
                }
            }
        }

        positionDst->dirty();
        if (normalDst)
            normalDst->dirty();
        if (tangentDst)
            tangentDst->dirty();

        geom.osg::Drawable::dirtyGLObjects();

        prev.bones.assign(mBoneMatScratch.begin(), mBoneMatScratch.end());
        prev.transform = mSkinTransform;
        prev.sourceVersions = srcVersions;
        prev.valid = true;

        if (outExecuted)
            *outExecuted = true;
        if (outVertsSkinned)
            *outVertsSkinned = vertsSkinned;
        if (prof)
            *outSkinMs = RenderProfiler::elapsedMs(skinStart);
    }

    namespace
    {
        bool extractRigTriangles(const osg::Geometry& geom, std::vector<std::uint32_t>& outIndices, std::uint32_t baseVertex)
        {
            const auto* verts = dynamic_cast<const osg::Vec3Array*>(geom.getVertexArray());
            if (!verts || verts->empty())
                return false;
            const std::uint32_t numVerts = static_cast<std::uint32_t>(verts->size());
            const std::size_t before = outIndices.size();
            auto emitTri = [&](unsigned int a, unsigned int b, unsigned int c) {
                if (a >= numVerts || b >= numVerts || c >= numVerts)
                    return;
                outIndices.push_back(baseVertex + a);
                outIndices.push_back(baseVertex + b);
                outIndices.push_back(baseVertex + c);
            };
            for (unsigned int p = 0; p < geom.getNumPrimitiveSets(); ++p)
            {
                const osg::PrimitiveSet* ps = geom.getPrimitiveSet(p);
                if (!ps)
                    continue;
                const GLenum mode = ps->getMode();
                if (mode != GL_TRIANGLES && mode != GL_TRIANGLE_STRIP && mode != GL_TRIANGLE_FAN)
                    return false;
                const unsigned int n = ps->getNumIndices();
                if (n < 3)
                    continue;
                if (mode == GL_TRIANGLES)
                {
                    for (unsigned int i = 0; i + 2 < n; i += 3)
                        emitTri(ps->index(i), ps->index(i + 1), ps->index(i + 2));
                }
                else if (mode == GL_TRIANGLE_STRIP)
                {
                    for (unsigned int i = 0; i + 2 < n; ++i)
                    {
                        if (i & 1)
                            emitTri(ps->index(i + 1), ps->index(i), ps->index(i + 2));
                        else
                            emitTri(ps->index(i), ps->index(i + 1), ps->index(i + 2));
                    }
                }
                else if (mode == GL_TRIANGLE_FAN)
                {
                    const unsigned int root = ps->index(0);
                    for (unsigned int i = 1; i + 1 < n; ++i)
                        emitTri(root, ps->index(i), ps->index(i + 1));
                }
            }
            return outIndices.size() > before;
        }

        osg::ref_ptr<const osg::StateSet> mergeRigStateSetStack(
            const std::vector<osg::observer_ptr<const osg::StateSet>>& ancestors, const osg::StateSet* rigSS,
            const osg::StateSet* geomSS)
        {
            std::vector<osg::ref_ptr<const osg::StateSet>> keepAlive;
            keepAlive.reserve(ancestors.size());
            std::vector<const osg::StateSet*> stack;
            stack.reserve(ancestors.size() + 2);
            auto pushIfNonEmpty = [&](const osg::StateSet* ss) {
                if (!ss)
                    return;
                if (ss->getAttributeList().empty() && ss->getTextureAttributeList().empty()
                    && ss->getUniformList().empty() && ss->getModeList().empty()
                    && ss->getTextureModeList().empty()
                    && ss->getRenderBinMode() == osg::StateSet::INHERIT_RENDERBIN_DETAILS)
                    return;
                stack.push_back(ss);
            };
            for (const auto& weakSS : ancestors)
            {
                osg::ref_ptr<const osg::StateSet> ss;
                if (weakSS.lock(ss))
                {
                    pushIfNonEmpty(ss.get());
                    keepAlive.push_back(std::move(ss));
                }
            }
            pushIfNonEmpty(rigSS);
            pushIfNonEmpty(geomSS);
            if (stack.empty())
                return nullptr;
            if (stack.size() == 1)
                return stack[0];
            osg::ref_ptr<osg::StateSet> merged = new osg::StateSet(*stack[0], osg::CopyOp::SHALLOW_COPY);
            for (std::size_t i = 1; i < stack.size(); ++i)
                merged->merge(*stack[i]);
            return merged;
        }

        class DynamicSkinDrawable : public osg::Drawable
        {
        public:
            struct SubBatch
            {
                std::uint32_t indexOffset = 0;
                std::uint32_t indexCount = 0;
                std::uint32_t materialIndex = 0;
                std::uint8_t texUnitMask = 0;
                std::array<osg::ref_ptr<const osg::Texture>, StaticBatchDrawable::kMaxTexUnits> textures;
            };

            struct Snapshot
            {
                osg::ref_ptr<osg::VertexBufferObject> staticVbo;
                osg::ref_ptr<osg::ElementBufferObject> ebo;
                osg::ref_ptr<osg::Vec4Array> colors;
                std::array<osg::ref_ptr<osg::Vec2Array>, 4> uvs;
                osg::ref_ptr<osg::DrawElementsUInt> indices;
                std::vector<StaticBatchDrawable::MaterialUniformSet> materials;
                std::vector<osg::ref_ptr<const osg::Uniform>> baseUniforms;
                std::vector<SubBatch> subBatches;
                std::array<unsigned int, StaticBatchDrawable::kMaxTexUnits> samplerNameIDs{};
                std::uint8_t usedTexUnitMask = 0;
                bool hasNormals = false;
                bool hasTangents = false;
                bool hasAlphaTest = false;
                std::uint32_t totalVerts = 0;
                std::uint32_t totalIndices = 0;
            };

            struct FrameBinding
            {
                std::uint64_t frameTag = 0;
                unsigned int poolSlot = 0;
                std::uintptr_t posOffset = 0;
                std::uintptr_t normOffset = 0;
                std::uintptr_t tangOffset = 0;
            };

            DynamicSkinDrawable() = default;
            DynamicSkinDrawable(std::shared_ptr<const Snapshot> snap, osg::StateSet* ss, osg::Node::NodeMask mask)
                : mSnapshot(std::move(snap))
            {
                setUseDisplayList(false);
                setUseVertexBufferObjects(true);
                setUseVertexArrayObject(false);
                setCullingActive(false);
                // Uses a 3-frame lock-free ring buffer (RigSkinStreamPool + mFrames[3]), so
                // DrawThreadPerContext never needs to block MainThread on endDynamicDrawBlock.
                setDataVariance(osg::Object::STATIC);
                setNodeMask(mask);
                if (ss)
                    setStateSet(ss);
            }
            DynamicSkinDrawable(const DynamicSkinDrawable& other, const osg::CopyOp& copyop)
                : osg::Drawable(other, copyop)
                , mSnapshot(other.mSnapshot)
            {
            }

            META_Object(SceneUtil, DynamicSkinDrawable)

            void setFrameBinding(unsigned int frameSlot, const FrameBinding& fb)
            {
                mFrames[frameSlot % kSkinStreamRingCount] = fb;
                mLastSlot.store(frameSlot % kSkinStreamRingCount, std::memory_order_release);
            }

            void releaseGLObjects(osg::State* state = nullptr) const override
            {
                osg::Drawable::releaseGLObjects(state);
                RigSkinStreamPool::instance().releaseGLObjects(state);
                const auto snap = mSnapshot;
                if (!snap)
                    return;
                if (snap->staticVbo)
                    snap->staticVbo->releaseGLObjects(state);
                if (snap->ebo)
                    snap->ebo->releaseGLObjects(state);
            }

            void drawImplementation(osg::RenderInfo& renderInfo) const override
            {
                const auto snap = mSnapshot;
                if (!snap || !snap->indices || snap->totalIndices == 0 || snap->subBatches.empty()
                    || !renderInfo.getState())
                    return;

                osg::State& state = *renderInfo.getState();
                const unsigned int contextID = state.getContextID();
                const unsigned int slotIdx = state.getFrameStamp()
                    ? (state.getFrameStamp()->getFrameNumber() % kSkinStreamRingCount)
                    : mLastSlot.load(std::memory_order_acquire);
                const FrameBinding fb = mFrames[slotIdx];
                if (fb.frameTag == 0)
                    return;

                osg::VertexArrayState* vas = state.getCurrentVertexArrayState();
                if (!vas)
                    return;

                // Ensure OSG's cached VBO binding is cleared before we bind the streaming VBO.
                vas->unbindVertexBufferObject();
                RigSkinStreamPool::PoolReadGuard poolGuard;
                const GLuint streamVbo
                    = RigSkinStreamPool::instance().ensureUploaded(fb.poolSlot, fb.frameTag, state, poolGuard);
                if (streamVbo == 0)
                    return;

                const osg::Program::PerContextProgram* pcp = state.getLastAppliedProgramObject();
                static const unsigned int sAlphaTestShadowsNameID = osg::Uniform::getNameID("alphaTestShadows");
                const bool isOpaqueShadowPass
                    = !snap->hasAlphaTest && pcp && pcp->getUniformLocation(sAlphaTestShadowsNameID) >= 0;

                std::uint8_t activeTexUnitMask = isOpaqueShadowPass ? 0u : snap->usedTexUnitMask;
                if (pcp && activeTexUnitMask != 0)
                {
                    for (unsigned int u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                    {
                        if ((activeTexUnitMask & (1u << u)) && snap->samplerNameIDs[u] != 0)
                        {
                            if (pcp->getUniformLocation(snap->samplerNameIDs[u]) < 0)
                                activeTexUnitMask &= static_cast<std::uint8_t>(~(1u << u));
                        }
                    }
                }

                if (snap->hasTangents || snap->uvs[1] || snap->uvs[2] || snap->uvs[3])
                    vas->assignTexCoordArrayDispatcher(8);

                // Explicitly clear cached array pointers on dynamic attributes so OSG's raw-pointer
                // setArray() overload always enables & dispatches against our bound streaming VBO
                // instead of early-returning to disable a previously-bound osg::Array.
                vas->dirty();
                vas->lazyDisablingOfVertexAttributes();
                vas->disableVertexArray(state);
                if (snap->hasNormals)
                    vas->disableNormalArray(state);
                if (snap->hasTangents)
                    vas->disableTexCoordArray(state, 7);

                vas->setVertexArray(state, 3, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(fb.posOffset));
                if (snap->hasNormals)
                    vas->setNormalArray(state, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(fb.normOffset));
                if (snap->hasTangents)
                    vas->setTexCoordArray(state, 7, 4, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(fb.tangOffset));

                osg::GLBufferObject* staticVbo
                    = snap->staticVbo ? snap->staticVbo->getOrCreateGLBufferObject(contextID) : nullptr;
                if (staticVbo)
                    vas->bindVertexBufferObject(staticVbo);

                if (snap->colors)
                    vas->setColorArray(state, snap->colors.get());
                for (unsigned int u = 0; u < 4; ++u)
                    if (snap->uvs[u])
                        vas->setTexCoordArray(state, u, snap->uvs[u].get());

                vas->applyDisablingOfVertexAttributes(state);

                osg::GLBufferObject* ebo = snap->ebo ? snap->ebo->getOrCreateGLBufferObject(contextID) : nullptr;
                std::uintptr_t eboBaseOffset = 0;
                const std::uint32_t* clientIndices = nullptr;
                if (ebo)
                {
                    vas->bindElementBufferObject(ebo);
                    eboBaseOffset = static_cast<std::uintptr_t>(ebo->getOffset(snap->indices->getBufferIndex()));
                }
                else
                {
                    clientIndices = snap->indices->asVector().data();
                }

                std::array<const osg::Texture*, StaticBatchDrawable::kMaxTexUnits> boundTex{};
                std::uint8_t touchedTexUnits = 0;
                std::uint32_t currentMaterial = UINT32_MAX;
                bool touchedUniforms = false;
                const bool hasMaterials = !isOpaqueShadowPass && pcp && !snap->materials.empty();

                if (isOpaqueShadowPass)
                {
                    // Single draw call for the entire actor partition in opaque shadow cascades.
                    if (ebo)
                    {
                        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(snap->totalIndices), GL_UNSIGNED_INT,
                            reinterpret_cast<const GLvoid*>(eboBaseOffset));
                    }
                    else
                    {
                        glDrawElements(
                            GL_TRIANGLES, static_cast<GLsizei>(snap->totalIndices), GL_UNSIGNED_INT, clientIndices);
                    }
                }
                else
                {
                    for (const SubBatch& sub : snap->subBatches)
                    {
                        if (sub.indexCount == 0)
                            continue;
                        if (hasMaterials && sub.materialIndex != currentMaterial)
                        {
                            for (const auto& u : snap->materials[sub.materialIndex].uniforms)
                                pcp->apply(*u);
                            currentMaterial = sub.materialIndex;
                            touchedUniforms = true;
                        }
                        const std::uint8_t bindMask = static_cast<std::uint8_t>(sub.texUnitMask & activeTexUnitMask);
                        if (bindMask != 0)
                        {
                            for (unsigned int u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                            {
                                if (!(bindMask & (1u << u)))
                                    continue;
                                const osg::Texture* tex = sub.textures[u].get();
                                if (tex && tex != boundTex[u])
                                {
                                    if (state.setActiveTextureUnit(u))
                                    {
                                        tex->apply(state);
                                        boundTex[u] = tex;
                                        touchedTexUnits |= static_cast<std::uint8_t>(1u << u);
                                    }
                                }
                            }
                        }
                        if (ebo)
                        {
                            const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                                eboBaseOffset + static_cast<std::uintptr_t>(sub.indexOffset) * sizeof(GLuint));
                            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT, offsetPtr);
                        }
                        else
                        {
                            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT,
                                clientIndices + sub.indexOffset);
                        }
                    }
                }

                // Synchronize / invalidate all touched OSG GL state caches on exit.
                if (ebo)
                    vas->unbindElementBufferObject();
                if (staticVbo)
                    vas->unbindVertexBufferObject();
                if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
                    ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
                vas->dirty();
                state.dirtyAllVertexArrays();

                if (touchedTexUnits != 0)
                {
                    for (unsigned int u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                        if (touchedTexUnits & (1u << u))
                            state.haveAppliedTextureAttribute(u, osg::StateAttribute::TEXTURE);
                    if (touchedTexUnits > 1u)
                        state.setActiveTextureUnit(0);
                }

                if (touchedUniforms && pcp)
                {
                    for (const auto& u : snap->baseUniforms)
                        pcp->apply(*u);
                }
            }

        private:
            std::shared_ptr<const Snapshot> mSnapshot;
            std::array<FrameBinding, kSkinStreamRingCount> mFrames{};
            std::atomic<unsigned int> mLastSlot{ 0 };
        };

        // Multi-actor world-space skinned crowd drawable.
        // Merges >= 4 active skeletons sharing a (768x768x1024 spatial tile, worldPartitionKey)
        // into ONE OSG Drawable under ONE LightListCallback tile Group, collapsing ~100
        // LightList StateSet switches and ~400 glDrawElements calls per camera down to 1 & ~4.
        class WorldSkinDrawable : public osg::Drawable
        {
        public:
            struct FrameSlot
            {
                std::uint64_t poolTag = 0;
                unsigned int poolSlot = 0;
                std::uintptr_t posOffset = 0;
                std::uintptr_t normOffset = 0;
                std::uintptr_t tangOffset = 0;
                std::uintptr_t colorOffset = 0;
                std::array<std::uintptr_t, 4> uvOffsets{};
                std::uint8_t uvMask = 0;
                std::uint8_t usedTexUnitMask = 0;
                bool hasNormals = false;
                bool hasTangents = false;
                bool hasColors = false;
                bool hasAlphaTest = false;
                std::uint32_t indexBaseOffset = 0;
                std::uint32_t totalIndices = 0;
                std::array<unsigned int, StaticBatchDrawable::kMaxTexUnits> samplerNameIDs{};
                std::vector<osg::ref_ptr<const osg::Uniform>> baseUniforms;
                std::vector<StaticBatchDrawable::MaterialUniformSet> materials;
                std::vector<DynamicSkinDrawable::SubBatch> subBatches;
                std::atomic<std::uint64_t> frameTag{ 0 };
                mutable std::atomic<std::uint32_t> activeReaders{ 0 };
            };

            WorldSkinDrawable()
            {
                setUseDisplayList(false);
                setUseVertexBufferObjects(true);
                setUseVertexArrayObject(false);
                setDataVariance(osg::Object::STATIC);
            }
            WorldSkinDrawable(osg::StateSet* ss, osg::Node::NodeMask mask)
                : WorldSkinDrawable()
            {
                if (ss)
                    setStateSet(ss);
                setNodeMask(mask);
            }
            WorldSkinDrawable(const WorldSkinDrawable& other, const osg::CopyOp& copyop)
                : osg::Drawable(other, copyop)
                , mPaddedBounds(other.mPaddedBounds)
            {
                setUseDisplayList(false);
                setUseVertexBufferObjects(true);
                setUseVertexArrayObject(false);
                setDataVariance(osg::Object::STATIC);
            }

            META_Object(SceneUtil, WorldSkinDrawable)

            FrameSlot* acquireWriteSlot(std::uint64_t frameTag)
            {
                const std::uint64_t latest = mLatestFrameTag.load(std::memory_order_relaxed);
                auto tryClaim = [&](FrameSlot& cand) -> bool {
                    if (cand.activeReaders.load(std::memory_order_acquire) != 0)
                        return false;
                    const std::uint64_t prevTag = cand.frameTag.load(std::memory_order_relaxed);
                    if (prevTag != 0 && prevTag == latest)
                        return false;
                    cand.frameTag.store(0, std::memory_order_seq_cst);
                    if (cand.activeReaders.load(std::memory_order_seq_cst) == 0)
                        return true;
                    cand.frameTag.store(prevTag, std::memory_order_release);
                    return false;
                };

                FrameSlot& preferred = mFrames[frameTag % kSkinStreamRingCount];
                if (tryClaim(preferred))
                    return &preferred;

                std::array<FrameSlot*, kSkinStreamRingCount> order{};
                for (std::size_t i = 0; i < kSkinStreamRingCount; ++i)
                    order[i] = &mFrames[i];
                std::sort(order.begin(), order.end(), [](const FrameSlot* a, const FrameSlot* b) {
                    return a->frameTag.load(std::memory_order_relaxed) < b->frameTag.load(std::memory_order_relaxed);
                });
                for (FrameSlot* cand : order)
                {
                    if (cand != &preferred && tryClaim(*cand))
                        return cand;
                }
                return nullptr;
            }

            void releaseGLObjects(osg::State* state = nullptr) const override
            {
                osg::Drawable::releaseGLObjects(state);
                RigSkinStreamPool::instance().releaseGLObjects(state);
            }

            void commitWriteSlot(FrameSlot* slot, std::uint64_t frameTag, const osg::BoundingBoxf& totalBounds)
            {
                if (!slot)
                    return;
                slot->frameTag.store(frameTag, std::memory_order_release);
                mLatestFrameTag.store(frameTag, std::memory_order_release);
                updateBoundsHysteresis(totalBounds);
            }

            void publishEmpty(std::uint64_t frameTag)
            {
                FrameSlot* slot = acquireWriteSlot(frameTag);
                if (!slot)
                    return;
                slot->poolTag = 0;
                slot->totalIndices = 0;
                slot->subBatches.clear();
                slot->frameTag.store(frameTag, std::memory_order_release);
                mLatestFrameTag.store(frameTag, std::memory_order_release);
                if (mPaddedBounds.valid())
                {
                    mPaddedBounds.init();
                    dirtyBound();
                }
            }

            osg::BoundingBox computeBoundingBox() const override { return mPaddedBounds; }

            void drawImplementation(osg::RenderInfo& renderInfo) const override
            {
                if (!renderInfo.getState())
                    return;
                osg::State& state = *renderInfo.getState();

                std::uint64_t targetTag = 0;
                if (const osg::FrameStamp* fs = state.getFrameStamp())
                    targetTag = fs->getFrameNumber();

                struct ReaderGuard
                {
                    const FrameSlot* slot = nullptr;
                    ~ReaderGuard()
                    {
                        if (slot)
                            slot->activeReaders.fetch_sub(1, std::memory_order_release);
                    }
                    bool tryAcquire(const FrameSlot& cand, std::uint64_t expectedTag)
                    {
                        cand.activeReaders.fetch_add(1, std::memory_order_seq_cst);
                        if (cand.frameTag.load(std::memory_order_seq_cst) == expectedTag)
                        {
                            slot = &cand;
                            return true;
                        }
                        cand.activeReaders.fetch_sub(1, std::memory_order_release);
                        return false;
                    }
                };

                ReaderGuard guard;
                auto acquireTag = [&](std::uint64_t tag) -> bool {
                    if (tag == 0)
                        return false;
                    if (guard.tryAcquire(mFrames[tag % kSkinStreamRingCount], tag))
                        return true;
                    for (const FrameSlot& cand : mFrames)
                        if (guard.tryAcquire(cand, tag))
                            return true;
                    return false;
                };
                if (!acquireTag(targetTag))
                {
                    const std::uint64_t latest = mLatestFrameTag.load(std::memory_order_acquire);
                    if (!acquireTag(latest))
                        return;
                }

                const FrameSlot& slot = *guard.slot;
                if (slot.poolTag == 0 || slot.totalIndices == 0 || slot.subBatches.empty())
                    return;

                osg::VertexArrayState* vas = state.getCurrentVertexArrayState();
                if (!vas)
                    return;

                vas->unbindVertexBufferObject();
                vas->unbindElementBufferObject();
                RigSkinStreamPool::PoolReadGuard poolGuard;
                const GLuint streamVbo
                    = RigSkinStreamPool::instance().ensureUploaded(slot.poolSlot, slot.poolTag, state, poolGuard, true);
                if (streamVbo == 0)
                    return;

                const osg::Program::PerContextProgram* pcp = state.getLastAppliedProgramObject();
                static const unsigned int sAlphaTestShadowsNameID = osg::Uniform::getNameID("alphaTestShadows");
                const bool isOpaqueShadowPass
                    = !slot.hasAlphaTest && pcp && pcp->getUniformLocation(sAlphaTestShadowsNameID) >= 0;

                std::uint8_t activeTexUnitMask = isOpaqueShadowPass ? 0u : slot.usedTexUnitMask;
                if (pcp && activeTexUnitMask != 0)
                {
                    for (unsigned int u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                    {
                        if ((activeTexUnitMask & (1u << u)) && slot.samplerNameIDs[u] != 0)
                        {
                            if (pcp->getUniformLocation(slot.samplerNameIDs[u]) < 0)
                                activeTexUnitMask &= static_cast<std::uint8_t>(~(1u << u));
                        }
                    }
                }

                if (slot.hasTangents || (slot.uvMask & 0xEu))
                    vas->assignTexCoordArrayDispatcher(8);

                vas->dirty();
                vas->lazyDisablingOfVertexAttributes();
                vas->disableVertexArray(state);
                if (slot.hasNormals)
                    vas->disableNormalArray(state);
                if (slot.hasTangents)
                    vas->disableTexCoordArray(state, 7);
                if (slot.hasColors)
                    vas->disableColorArray(state);
                for (unsigned int u = 0; u < 4; ++u)
                    if (slot.uvMask & (1u << u))
                        vas->disableTexCoordArray(state, u);

                vas->setVertexArray(state, 3, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.posOffset));
                if (slot.hasNormals)
                    vas->setNormalArray(state, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.normOffset));
                if (slot.hasTangents)
                    vas->setTexCoordArray(state, 7, 4, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.tangOffset));
                if (slot.hasColors)
                    vas->setColorArray(state, 4, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.colorOffset));
                for (unsigned int u = 0; u < 4; ++u)
                    if (slot.uvMask & (1u << u))
                        vas->setTexCoordArray(
                            state, u, 2, GL_FLOAT, 0, reinterpret_cast<const GLvoid*>(slot.uvOffsets[u]));

                vas->applyDisablingOfVertexAttributes(state);

                std::array<const osg::Texture*, StaticBatchDrawable::kMaxTexUnits> boundTex{};
                std::uint8_t touchedTexUnits = 0;
                std::uint32_t currentMaterial = UINT32_MAX;
                bool touchedUniforms = false;
                const bool hasMaterials = !isOpaqueShadowPass && pcp && !slot.materials.empty();

                if (isOpaqueShadowPass)
                {
                    const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                        static_cast<std::uintptr_t>(slot.indexBaseOffset) * sizeof(GLuint));
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(slot.totalIndices), GL_UNSIGNED_INT, offsetPtr);
                }
                else
                {
                    for (const DynamicSkinDrawable::SubBatch& sub : slot.subBatches)
                    {
                        if (sub.indexCount == 0)
                            continue;
                        if (hasMaterials && sub.materialIndex != currentMaterial)
                        {
                            for (const auto& u : slot.materials[sub.materialIndex].uniforms)
                                pcp->apply(*u);
                            currentMaterial = sub.materialIndex;
                            touchedUniforms = true;
                        }
                        const std::uint8_t bindMask = static_cast<std::uint8_t>(sub.texUnitMask & activeTexUnitMask);
                        if (bindMask != 0)
                        {
                            for (unsigned int u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                            {
                                if (!(bindMask & (1u << u)))
                                    continue;
                                const osg::Texture* tex = sub.textures[u].get();
                                if (tex && tex != boundTex[u])
                                {
                                    if (state.setActiveTextureUnit(u))
                                    {
                                        tex->apply(state);
                                        boundTex[u] = tex;
                                        touchedTexUnits |= static_cast<std::uint8_t>(1u << u);
                                    }
                                }
                            }
                        }
                        const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                            static_cast<std::uintptr_t>(slot.indexBaseOffset + sub.indexOffset) * sizeof(GLuint));
                        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT, offsetPtr);
                    }
                }

                if (osg::GLExtensions* ext = state.get<osg::GLExtensions>(); ext && ext->glBindBuffer)
                {
                    ext->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER_ARB, 0);
                    ext->glBindBuffer(GL_ARRAY_BUFFER_ARB, 0);
                }
                vas->dirty();
                state.dirtyAllVertexArrays();

                if (touchedTexUnits != 0)
                {
                    for (unsigned int u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                        if (touchedTexUnits & (1u << u))
                            state.haveAppliedTextureAttribute(u, osg::StateAttribute::TEXTURE);
                    if (touchedTexUnits > 1u)
                        state.setActiveTextureUnit(0);
                }

                if (touchedUniforms && pcp)
                {
                    for (const auto& u : slot.baseUniforms)
                        pcp->apply(*u);
                }
            }

        private:
            void updateBoundsHysteresis(const osg::BoundingBoxf& totalBounds)
            {
                if (!totalBounds.valid())
                {
                    if (mPaddedBounds.valid())
                    {
                        mPaddedBounds.init();
                        dirtyBound();
                    }
                    return;
                }
                constexpr float kPad = 32.f;
                const bool outside = !mPaddedBounds.valid()
                    || totalBounds.xMin() < mPaddedBounds.xMin() || totalBounds.xMax() > mPaddedBounds.xMax()
                    || totalBounds.yMin() < mPaddedBounds.yMin() || totalBounds.yMax() > mPaddedBounds.yMax()
                    || totalBounds.zMin() < mPaddedBounds.zMin() || totalBounds.zMax() > mPaddedBounds.zMax();
                bool shrunk = false;
                if (!outside && mPaddedBounds.valid())
                {
                    const float curSpan = (totalBounds._max - totalBounds._min).length();
                    const float padSpan = (mPaddedBounds._max - mPaddedBounds._min).length();
                    shrunk = (padSpan > 256.f && curSpan + 2.f * kPad < 0.5f * padSpan);
                }
                if (outside || shrunk)
                {
                    mPaddedBounds.set(
                        totalBounds.xMin() - kPad, totalBounds.yMin() - kPad, totalBounds.zMin() - kPad,
                        totalBounds.xMax() + kPad, totalBounds.yMax() + kPad, totalBounds.zMax() + kPad);
                    dirtyBound();
                }
            }

            std::array<FrameSlot, kSkinStreamRingCount> mFrames{};
            std::atomic<std::uint64_t> mLatestFrameTag{ 0 };
            osg::BoundingBoxf mPaddedBounds;
        };

        struct WorldSkinTileKey
        {
            int x = 0;
            int y = 0;
            int z = 0;
            bool operator==(const WorldSkinTileKey& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
        };

        struct WorldSkinTileKeyHash
        {
            std::size_t operator()(const WorldSkinTileKey& k) const noexcept
            {
                std::size_t h = static_cast<std::size_t>(k.x) * 73856093u;
                h ^= static_cast<std::size_t>(k.y) * 19349663u;
                h ^= static_cast<std::size_t>(k.z) * 83492791u;
                return h;
            }
        };

        struct WorldSkinManager
        {
            static constexpr float kTileSizeXY = 768.f;
            static constexpr float kTileSizeZ = 1024.f;
            static constexpr std::size_t kMinSkeletonsToMerge = 4;
            static constexpr std::uint32_t kEmptyFramesBeforeCleanup = 120;

            struct Bucket
            {
                osg::ref_ptr<WorldSkinDrawable> drawable;
                unsigned int lastActiveFrame = 0;
                bool active = false;
            };

            struct Tile
            {
                osg::ref_ptr<osg::Group> group;
                std::unordered_map<std::string, Bucket> buckets;
                std::uint32_t emptyFrames = 0;
            };

            osg::observer_ptr<osg::Group> sceneRoot;
            osg::ref_ptr<osg::Group> root;
            osg::Node::NodeMask actorMask = 0;
            std::unordered_map<WorldSkinTileKey, Tile, WorldSkinTileKeyHash> tiles;
            bool anyActive = false;

            static WorldSkinManager& instance()
            {
                static WorldSkinManager sMgr;
                return sMgr;
            }

            static WorldSkinTileKey tileForPos(const osg::Vec3f& p) noexcept
            {
                return WorldSkinTileKey{
                    static_cast<int>(std::floor((p.x() + 0.5f * kTileSizeXY) / kTileSizeXY)),
                    static_cast<int>(std::floor((p.y() + 0.5f * kTileSizeXY) / kTileSizeXY)),
                    static_cast<int>(std::floor((p.z() + 0.5f * kTileSizeZ) / kTileSizeZ)),
                };
            }

            void setSceneRoot(osg::Group* newSceneRoot, osg::Node::NodeMask newActorMask)
            {
                if (osg::ref_ptr<osg::Group> oldScene; sceneRoot.lock(oldScene) && root)
                    oldScene->removeChild(root);
                tiles.clear();
                root = nullptr;
                sceneRoot = nullptr;
                actorMask = 0;
                anyActive = false;

                if (!newSceneRoot || newActorMask == 0)
                    return;

                sceneRoot = newSceneRoot;
                actorMask = newActorMask;
                root = new osg::Group;
                root->setName("DynamicSkinWorldRoot");
                root->setNodeMask(newActorMask);
                root->setDataVariance(osg::Object::STATIC);
                newSceneRoot->addChild(root);
            }

            WorldSkinDrawable* getOrCreateBucket(const WorldSkinTileKey& tileKey, const std::string& partKey,
                osg::StateSet* stateSet, osg::Node::NodeMask partMask, unsigned int frameNumber)
            {
                if (!root)
                    return nullptr;
                auto [tit, tileIns] = tiles.try_emplace(tileKey);
                Tile& tile = tit->second;
                if (tileIns)
                {
                    tile.group = new osg::Group;
                    tile.group->setName("DynamicSkinWorldTile");
                    tile.group->setNodeMask(actorMask);
                    tile.group->addCullCallback(new SceneUtil::LightListCallback);
                    tile.group->setDataVariance(osg::Object::STATIC);
                    root->addChild(tile.group);
                }
                tile.emptyFrames = 0;
                auto [bit, bIns] = tile.buckets.try_emplace(partKey);
                Bucket& b = bit->second;
                if (bIns)
                {
                    b.drawable = new WorldSkinDrawable(stateSet, partMask);
                    tile.group->addChild(b.drawable);
                }
                b.lastActiveFrame = frameNumber;
                b.active = true;
                anyActive = true;
                return b.drawable.get();
            }

            void publishEmptyStale(unsigned int frameNumber)
            {
                if (!anyActive && tiles.empty())
                    return;
                bool stillActive = false;
                for (auto tit = tiles.begin(); tit != tiles.end();)
                {
                    Tile& tile = tit->second;
                    bool tileHasActive = false;
                    for (auto& [pk, b] : tile.buckets)
                    {
                        if (b.lastActiveFrame == frameNumber && b.active)
                        {
                            tileHasActive = true;
                            stillActive = true;
                        }
                        else if (b.active)
                        {
                            if (b.drawable)
                                b.drawable->publishEmpty(frameNumber);
                            b.active = false;
                        }
                    }
                    if (!tileHasActive)
                    {
                        if (++tile.emptyFrames >= kEmptyFramesBeforeCleanup)
                        {
                            if (root && tile.group)
                                root->removeChild(tile.group);
                            tit = tiles.erase(tit);
                            continue;
                        }
                    }
                    else
                    {
                        tile.emptyFrames = 0;
                    }
                    ++tit;
                }
                anyActive = stillActive;
            }
        };

        bool isEmptyStateSet(const osg::StateSet* ss) noexcept
        {
            if (!ss)
                return true;
            return ss->getAttributeList().empty() && ss->getTextureAttributeList().empty()
                && ss->getUniformList().empty() && ss->getModeList().empty()
                && ss->getTextureModeList().empty()
                && ss->getRenderBinMode() == osg::StateSet::INHERIT_RENDERBIN_DETAILS;
        }

        bool tryExtractWorldTransform(Skeleton* skel, const osg::Group* sceneRoot, osg::Node::NodeMask actorMask,
            osg::Matrixf& outSkelToWorld, osg::Vec3f& outWorldPos, bool& outNonUniformScale,
            const char** outRejectReason = nullptr)
        {
            auto reject = [&](const char* r) {
                if (outRejectReason)
                    *outRejectReason = r;
                return false;
            };
            if (!skel || !sceneRoot || actorMask == 0)
                return reject("null");
            auto isAllowedCullCallbacks = [](osg::Node* n) -> bool {
                for (osg::Callback* cb = n->getCullCallback(); cb != nullptr; cb = cb->getNestedCallback())
                {
                    auto* llc = dynamic_cast<SceneUtil::LightListCallback*>(cb);
                    if (!llc || !llc->getIgnoredLightSources().empty())
                        return false;
                }
                return true;
            };
            if (!isEmptyStateSet(skel->getStateSet()))
                return reject("skel_stateset");
            if (!isAllowedCullCallbacks(skel))
                return reject("skel_cullcb");
            if (skel->getNumParents() != 1)
                return reject("skel_parents");

            const osg::Transform* transforms[8];
            std::size_t numTransforms = 0;
            bool sawActorPat = false;
            bool reachedSceneRoot = false;

            osg::Node* cur = skel->getParent(0);
            for (int depth = 0; cur && depth < 8; ++depth)
            {
                if (cur == sceneRoot)
                {
                    reachedSceneRoot = true;
                    break;
                }
                if ((cur->getNodeMask() & actorMask) == 0)
                    return reject("anc_mask");
                if (!isEmptyStateSet(cur->getStateSet()))
                    return reject("anc_stateset");
                if (!isAllowedCullCallbacks(cur))
                    return reject("anc_cullcb");
                if (const auto* pat = dynamic_cast<const SceneUtil::PositionAttitudeTransform*>(cur))
                {
                    if (pat->getNodeMask() != actorMask)
                        return reject("pat_mask");
                    sawActorPat = true;
                }
                if (const osg::Transform* tr = cur->asTransform())
                {
                    if (numTransforms >= std::size(transforms))
                        return reject("tr_depth");
                    transforms[numTransforms++] = tr;
                }
                if (cur->getNumParents() != 1)
                    return reject("anc_parents");
                cur = cur->getParent(0);
            }

            if (!reachedSceneRoot || !sawActorPat || numTransforms == 0)
                return reject(!reachedSceneRoot ? "no_sceneroot" : (!sawActorPat ? "no_pat" : "no_tr"));

            osg::Matrixd m;
            m.makeIdentity();
            for (std::size_t i = numTransforms; i > 0; --i)
                transforms[i - 1]->computeLocalToWorldMatrix(m, nullptr);

            const osg::Vec3d trans = m.getTrans();
            if (std::abs(trans.x()) > 500000.0 || std::abs(trans.y()) > 500000.0 || std::abs(trans.z()) > 500000.0)
                return reject("far_origin");

            // Require positive determinant (no mirrored winding); allow non-uniform race scale
            // (e.g. Bosmer height=0.90, weight=1.00) using exact cofactor normal matrices.
            const osg::Vec3d rx(m(0, 0), m(0, 1), m(0, 2));
            const osg::Vec3d ry(m(1, 0), m(1, 1), m(1, 2));
            const osg::Vec3d rz(m(2, 0), m(2, 1), m(2, 2));
            const double lx2 = rx.length2();
            const double ly2 = ry.length2();
            const double lz2 = rz.length2();
            if (lx2 < 1e-6 || ly2 < 1e-6 || lz2 < 1e-6)
                return reject("zero_scale");
            const double det = (rx ^ ry) * rz;
            if (det <= 1e-6)
                return reject("neg_det");

            const double tol = 2e-3 * lx2;
            outNonUniformScale = (std::abs(ly2 - lx2) > tol || std::abs(lz2 - lx2) > tol
                || std::abs(rx * ry) > tol || std::abs(rx * rz) > tol || std::abs(ry * rz) > tol);

            outSkelToWorld = osg::Matrixf(m);
            outWorldPos.set(
                static_cast<float>(trans.x()), static_cast<float>(trans.y()), static_cast<float>(trans.z()));
            return true;
        }
    }

    void RigGeometry::setWorldSkinRoot(osg::Group* sceneRoot, osg::Node::NodeMask actorMask)
    {
        WorldSkinManager::instance().setSceneRoot(sceneRoot, actorMask);
    }

    osg::Group* RigGeometry::getWorldSkinRoot()
    {
        return WorldSkinManager::instance().root.get();
    }

    struct DynamicSkinBatch
    {
        struct RigSlot
        {
            osg::observer_ptr<RigGeometry> rig;
            const osg::Geometry* sourceGeom = nullptr;
            const osg::StateSet* rigStateSet = nullptr;
            osg::Node::NodeMask effectiveNodeMask = ~0u;
            std::uint32_t vertOffset = 0;
            std::uint32_t vertCount = 0;
        };

        struct Partition
        {
            osg::ref_ptr<DynamicSkinDrawable> drawable;
            std::shared_ptr<const DynamicSkinDrawable::Snapshot> snapshot;
            std::string worldPartitionKey;
            std::vector<RigSlot> rigs;
            std::uint32_t totalVerts = 0;
            osg::Node::NodeMask effectiveNodeMask = ~0u;
            std::uint8_t uvMask = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            unsigned int worldBatchedFrame = 0;
        };

        struct UnbatchedLeaf
        {
            osg::observer_ptr<osg::Drawable> drawable;
            std::vector<osg::observer_ptr<osg::Node>> chain;
        };

        unsigned int structureVersion = 0;
        unsigned int lastStreamedFrame = 0;
        unsigned int lastValidatedFrame = 0;
        unsigned int lastCullMarkedFrame = 0;
        bool incomplete = false;
        std::vector<Partition> partitions;
        std::unordered_set<const RigGeometry*> batchedSet;

        // Cached Cull fast-path state (lazily built on cullCacheVersion changes).
        bool cullFastPathBuilt = false;
        bool cullFastPathValid = false;
        unsigned int cullFastPathVersion = 0;
        osg::Node::NodeMask cullExcludedMaskUnion = 0;
        std::vector<UnbatchedLeaf> unbatchedLeaves;

        // Cached Update fast-path state (skips bone MatrixTransform traversal when Skeleton
        // has no Group/Transform UpdateCallbacks beneath it, running any leaf Drawable
        // callbacks like MorphGeometry directly).
        bool updateFastPathBuilt = false;
        bool updateFastPathValid = false;
        unsigned int updateFastPathVersion = 0;
        std::vector<osg::observer_ptr<osg::Drawable>> updateCallbackDrawables;
    };

    void RigGeometry::skinToExternalBuffers(const osg::Matrixf& targetSkinTransform,
        const osg::Matrixf& targetLocalToOut, bool useCofactorNormals, osg::Vec3f* posDstPtr, osg::Vec3f* normDstPtr,
        osg::Vec4f* tangDstPtr, std::size_t expectedVerts, double* outSkinMs, std::uint32_t* outVertsSkinned)
    {
        if (!mSourceGeometry || !mData || !posDstPtr)
            return;
        const auto* positionSrc = static_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!positionSrc || positionSrc->size() != expectedVerts)
            return;
        const auto* normalSrc = static_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const osg::Vec4Array* tangentSrc = mSourceTangents;

        const std::size_t boneCount = mNodes.size();
        mBoneMatScratch.resize(boneCount);
        const BoneInfo* boneInfos = mData->mBones.data();
        const Bone* const* nodes = mNodes.data();
        for (std::size_t bi = 0; bi < boneCount; ++bi)
        {
            if (nodes[bi] != nullptr)
                mBoneMatScratch[bi] = boneInfos[bi].mInvBindMatrix * getBoneMatrix(bi);
            else
                mBoneMatScratch[bi].makeIdentity();
        }

        const bool prof = outSkinMs != nullptr;
        const auto skinStart = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};
        std::uint32_t vertsSkinned = 0;

        const osg::Vec3f* posSrcPtr = positionSrc->asVector().data();
        const osg::Vec3f* normSrcPtr = (normalSrc && normalSrc->size() == expectedVerts) ? normalSrc->asVector().data() : nullptr;
        const osg::Vec4f* tangSrcPtr = (tangentSrc && tangentSrc->size() == expectedVerts) ? tangentSrc->asVector().data() : nullptr;
        osg::Vec3f* normDst = normSrcPtr ? normDstPtr : nullptr;
        osg::Vec4f* tangDst = tangSrcPtr ? tangDstPtr : nullptr;

        if (!mData->mUninfluencedVertices.empty())
        {
            const osg::Matrixf uninfNormMat = (useCofactorNormals && normDst)
                ? cofactor3x3Matrix(targetLocalToOut)
                : targetLocalToOut;
            for (std::uint16_t v : mData->mUninfluencedVertices)
            {
                if (v >= expectedVerts)
                    continue;
                posDstPtr[v] = posSrcPtr[v] * targetLocalToOut;
                if (normDst)
                    normDst[v] = osg::Matrixf::transform3x3(normSrcPtr[v], uninfNormMat);
                if (tangDst)
                {
                    const osg::Vec4f& t = tangSrcPtr[v];
                    osg::Vec3f tt = osg::Matrixf::transform3x3(osg::Vec3f(t.x(), t.y(), t.z()), targetLocalToOut);
                    tangDst[v].set(tt.x(), tt.y(), tt.z(), t.w());
                }
            }
        }

        const bool affine = isAffineMatrix(targetSkinTransform);
        const osg::Matrixf* boneMats = mBoneMatScratch.data();

        if (affine && !mData->mFlatGroups.empty())
        {
            const std::uint16_t* flatVerts = mData->mFlatVertices.data();
            for (const FlatInfluenceGroup& fg : mData->mFlatGroups)
            {
                osg::Matrixf resultMat;
                bool initialized = false;
                for (std::uint8_t k = 0; k < fg.count; ++k)
                {
                    const std::uint16_t idx = fg.bones[k];
                    if (nodes[idx] == nullptr)
                        continue;
                    if (!initialized)
                    {
                        initScaledMatrix4x3(resultMat, boneMats[idx], fg.weights[k]);
                        initialized = true;
                    }
                    else
                    {
                        blendMatrix4x3(resultMat, boneMats[idx], fg.weights[k]);
                    }
                }
                if (!initialized)
                    resultMat.set(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                else
                {
                    float* d = resultMat.ptr();
                    d[3] = 0.f;
                    d[7] = 0.f;
                    d[11] = 0.f;
                    d[15] = 1.f;
                }
                resultMat *= targetSkinTransform;
                vertsSkinned += fg.vertCount;
                if (useCofactorNormals && normDst)
                {
                    const osg::Matrixf normMat = cofactor3x3Matrix(resultMat);
                    skinVerticesAffineWithNormalMat(resultMat, normMat, flatVerts + fg.vertOffset, fg.vertCount,
                        posSrcPtr, posDstPtr, normSrcPtr, normDst, tangSrcPtr, tangDst);
                }
                else
                {
                    skinVerticesAffine(resultMat, flatVerts + fg.vertOffset, fg.vertCount, posSrcPtr, posDstPtr,
                        normSrcPtr, normDst, tangSrcPtr, tangDst);
                }
            }

            for (std::size_t gi : mData->mOverflowGroupIndices)
            {
                const auto& [influences, vertices] = mData->mInfluences[gi];
                osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                for (const auto& [index, weight] : influences)
                {
                    if (nodes[index] == nullptr)
                        continue;
                    blendMatrix4x3(resultMat, boneMats[index], weight);
                }
                float* d = resultMat.ptr();
                d[3] = 0.f;
                d[7] = 0.f;
                d[11] = 0.f;
                d[15] = 1.f;
                resultMat *= targetSkinTransform;
                vertsSkinned += static_cast<std::uint32_t>(vertices.size());
                if (useCofactorNormals && normDst)
                {
                    const osg::Matrixf normMat = cofactor3x3Matrix(resultMat);
                    skinVerticesAffineWithNormalMat(resultMat, normMat, vertices.data(), vertices.size(), posSrcPtr,
                        posDstPtr, normSrcPtr, normDst, tangSrcPtr, tangDst);
                }
                else
                {
                    skinVerticesAffine(resultMat, vertices.data(), vertices.size(), posSrcPtr, posDstPtr, normSrcPtr,
                        normDst, tangSrcPtr, tangDst);
                }
            }
        }
        else
        {
            for (const auto& [influences, vertices] : mData->mInfluences)
            {
                osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
                for (const auto& [index, weight] : influences)
                {
                    if (nodes[index] == nullptr)
                        continue;
                    blendMatrix4x3(resultMat, boneMats[index], weight);
                }
                float* d = resultMat.ptr();
                d[3] = 0.f;
                d[7] = 0.f;
                d[11] = 0.f;
                d[15] = 1.f;
                resultMat *= targetSkinTransform;
                const osg::Matrixf normMat = (useCofactorNormals && normDst) ? cofactor3x3Matrix(resultMat) : resultMat;
                vertsSkinned += static_cast<std::uint32_t>(vertices.size());
                for (unsigned short vertex : vertices)
                {
                    posDstPtr[vertex] = resultMat.preMult(posSrcPtr[vertex]);
                    if (normDst)
                        normDst[vertex] = osg::Matrixf::transform3x3(normSrcPtr[vertex], normMat);
                    if (tangDst)
                    {
                        const osg::Vec4f& srcTangent = tangSrcPtr[vertex];
                        osg::Vec3f transformedTangent = osg::Matrixf::transform3x3(
                            osg::Vec3f(srcTangent.x(), srcTangent.y(), srcTangent.z()), resultMat);
                        tangDst[vertex] = osg::Vec4f(transformedTangent, srcTangent.w());
                    }
                }
            }
        }

        if (outVertsSkinned)
            *outVertsSkinned = vertsSkinned;
        if (prof)
            *outSkinMs = RenderProfiler::elapsedMs(skinStart);
    }

    void ParallelSkinPool::runWorkerRange(std::size_t slot)
    {
        auto& acc = accums[slot];
        acc = WorkerAccum{};
        const bool prof = RenderProfiler::enabled();
        for (;;)
        {
            const std::size_t idx = nextIndex.fetch_add(1, std::memory_order_relaxed);
            if (idx >= taskCount)
                break;
            runner(tasks[idx], frameNumber, prof, acc);
        }
    }

    namespace
    {
        bool isRigVisibleInSkeleton(const RigGeometry& rig, const Skeleton* skel)
        {
            if (!skel || rig.getNodeMask() == 0 || rig.getNumParents() == 0)
                return false;
            const osg::Node* cur = &rig;
            while (cur && cur != skel)
            {
                if (cur->getNodeMask() == 0)
                    return false;
                const unsigned int np = cur->getNumParents();
                if (np == 0)
                    return false;
                if (np == 1)
                {
                    cur = cur->getParent(0);
                    continue;
                }
                const osg::NodePathList paths = cur->getParentalNodePaths(const_cast<Skeleton*>(skel));
                for (const auto& path : paths)
                {
                    if (path.empty() || path.front() != skel)
                        continue;
                    bool ok = true;
                    for (std::size_t i = 1; i < path.size(); ++i)
                    {
                        if (path[i]->getNodeMask() == 0)
                        {
                            ok = false;
                            break;
                        }
                    }
                    if (ok)
                        return true;
                }
                return false;
            }
            return cur == skel;
        }
    }

    void RigGeometry::clearPendingSkinning()
    {
        skinPool().pending.clear();
    }

    void RigGeometry::cullDynamicSkinBatch(Skeleton& skeleton, osgUtil::CullVisitor* cv)
    {
        const auto& batch = skeleton.getDynamicSkinBatch();
        const unsigned int frameNumber = cv->getTraversalNumber();
        if (!batch || batch->lastStreamedFrame != frameNumber)
            return;

        // Keep batched RigGeometries marked visible for the next frame's
        // updateBounds() parallel-skinning queue even when Skeleton Cull
        // fast-path or WorldSkinBatcher skips individual RigGeometry submission.
        // Mark once per frame (avoid repeating across reflection/refraction/shadow cameras).
        if (batch->lastCullMarkedFrame != frameNumber)
        {
            batch->lastCullMarkedFrame = frameNumber;
            for (const auto& part : batch->partitions)
            {
                for (const auto& rs : part.rigs)
                {
                    if (osg::ref_ptr<RigGeometry> r; rs.rig.lock(r))
                        r->mLastCullTraversal = frameNumber;
                }
            }
        }

        for (const auto& part : batch->partitions)
        {
            if (part.worldBatchedFrame == frameNumber)
                continue;
            if (part.drawable && cv->validNodeMask(*part.drawable))
            {
                cv->pushOntoNodePath(part.drawable.get());
                cv->apply(*part.drawable);
                cv->popFromNodePath();
            }
        }
    }

    bool RigGeometry::tryCullDynamicSkinFastPath(Skeleton& skeleton, osgUtil::CullVisitor* cv)
    {
        static const bool sDisabled = [] {
            const char* env = std::getenv("OPENMW_DISABLE_SKELETON_FAST_PATH");
            return env && env[0] != '\0' && env[0] != '0';
        }();
        if (sDisabled)
            return false;

        const auto& batch = skeleton.getDynamicSkinBatch();
        if (!batch || batch->incomplete || batch->lastStreamedFrame != cv->getTraversalNumber())
            return false;

        const unsigned int cullVer = skeleton.getCullCacheVersion();
        const osg::Node::NodeMask travMask = cv->getTraversalMask();
        const bool needBuild = !batch->cullFastPathBuilt || batch->cullFastPathVersion != cullVer
            || (batch->cullExcludedMaskUnion & travMask) != 0;

        if (needBuild)
        {
            batch->cullFastPathBuilt = true;
            batch->cullFastPathVersion = cullVer;
            batch->cullFastPathValid = true;
            batch->cullExcludedMaskUnion = 0;
            batch->unbatchedLeaves.clear();

            struct FastPathCollector : osg::NodeVisitor
            {
                const DynamicSkinBatch& batch;
                osg::Node::NodeMask mask;
                std::vector<osg::Node*> stack;
                bool ok = true;
                osg::Node::NodeMask excludedUnion = 0;
                std::vector<DynamicSkinBatch::UnbatchedLeaf> leaves;

                FastPathCollector(const DynamicSkinBatch& b, osg::Node::NodeMask m)
                    : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                    , batch(b)
                    , mask(m)
                {
                }

                bool checkNodeCommon(osg::Node& node)
                {
                    const osg::Node::NodeMask nm = node.getNodeMask();
                    if ((nm & mask) == 0)
                    {
                        excludedUnion |= nm;
                        return false;
                    }
                    if (node.getCullCallback() != nullptr)
                    {
                        ok = false;
                        return false;
                    }
                    return true;
                }

                void apply(osg::Node& node) override
                {
                    if (!ok || !checkNodeCommon(node))
                        return;
                    if (dynamic_cast<const osg::Switch*>(&node) || dynamic_cast<const osg::LOD*>(&node)
                        || dynamic_cast<const osg::Sequence*>(&node) || dynamic_cast<const osg::Billboard*>(&node)
                        || dynamic_cast<const osg::LightSource*>(&node) || dynamic_cast<const osg::ClipNode*>(&node)
                        || dynamic_cast<const osg::OccluderNode*>(&node))
                    {
                        ok = false;
                        return;
                    }
                    stack.push_back(&node);
                    traverse(node);
                    stack.pop_back();
                }

                void apply(osg::Drawable& drawable) override
                {
                    if (!ok || !checkNodeCommon(drawable))
                        return;
                    if (const auto* rig = dynamic_cast<const RigGeometry*>(&drawable))
                    {
                        if (!batch.batchedSet.contains(rig))
                            ok = false;
                        return;
                    }
                    if (dynamic_cast<const osgParticle::ParticleSystem*>(&drawable))
                    {
                        ok = false;
                        return;
                    }
                    if (leaves.size() >= 4)
                    {
                        ok = false;
                        return;
                    }
                    DynamicSkinBatch::UnbatchedLeaf leaf;
                    leaf.drawable = &drawable;
                    leaf.chain.reserve(stack.size());
                    for (osg::Node* n : stack)
                        leaf.chain.emplace_back(n);
                    leaves.push_back(std::move(leaf));
                }
            };

            FastPathCollector collector(*batch, travMask);
            skeleton.osg::Group::traverse(collector);
            batch->cullFastPathValid = collector.ok;
            batch->cullExcludedMaskUnion = collector.excludedUnion;
            if (collector.ok)
                batch->unbatchedLeaves = std::move(collector.leaves);
        }

        if (!batch->cullFastPathValid)
            return false;

        // Verify observers are alive before skipping bone traversal.
        for (const auto& leaf : batch->unbatchedLeaves)
        {
            if (!leaf.drawable.valid())
            {
                batch->cullFastPathBuilt = false;
                return false;
            }
            for (const auto& obs : leaf.chain)
            {
                if (!obs.valid())
                {
                    batch->cullFastPathBuilt = false;
                    return false;
                }
            }
        }

        // Cull the 0..4 remaining unbatched drawables (e.g. MorphGeometry head) with their
        // exact bone transform chain and ancestor StateSets.
        for (const auto& leaf : batch->unbatchedLeaves)
        {
            osg::ref_ptr<osg::Drawable> drw;
            if (!leaf.drawable.lock(drw) || !cv->validNodeMask(*drw))
                continue;

            bool maskOk = true;
            bool hasTransform = false;
            osg::Matrix accum;
            unsigned int pushedStateSets = 0;
            osg::Node* pushedNodes[32];
            unsigned int pushedNodeCount = 0;

            for (const auto& obs : leaf.chain)
            {
                osg::ref_ptr<osg::Node> n;
                if (!obs.lock(n) || !cv->validNodeMask(*n))
                {
                    maskOk = false;
                    break;
                }
                if (const osg::Transform* tr = n->asTransform())
                {
                    if (const osg::MatrixTransform* mt = tr->asMatrixTransform())
                    {
                        if (!mt->getMatrix().isIdentity())
                        {
                            accum.preMult(mt->getMatrix());
                            hasTransform = true;
                        }
                    }
                    else
                    {
                        tr->computeLocalToWorldMatrix(accum, cv);
                        hasTransform = true;
                    }
                }
                if (const osg::StateSet* ss = n->getStateSet())
                {
                    cv->pushStateSet(ss);
                    ++pushedStateSets;
                }
                if (pushedNodeCount < std::size(pushedNodes))
                {
                    cv->pushOntoNodePath(n.get());
                    pushedNodes[pushedNodeCount++] = n.get();
                }
            }

            if (maskOk)
            {
                bool pushedMV = false;
                if (hasTransform)
                {
                    osg::ref_ptr<osg::RefMatrix> mv = new osg::RefMatrix(*cv->getModelViewMatrix());
                    mv->preMult(accum);
                    cv->pushModelViewMatrix(mv.get(), osg::Transform::RELATIVE_RF);
                    pushedMV = true;
                }
                // Use accept(*cv) rather than cv->apply(*drw) so custom drawables
                // such as SceneUtil::MorphGeometry (NPC faces) execute their own
                // accept() -> cull() path and push their StateSet/NodePath properly.
                drw->accept(*cv);
                if (pushedMV)
                    cv->popModelViewMatrix();
            }

            while (pushedNodeCount-- > 0)
                cv->popFromNodePath();
            while (pushedStateSets-- > 0)
                cv->popStateSet();
        }

        cullDynamicSkinBatch(skeleton, cv);
        return true;
    }

    bool RigGeometry::tryUpdateDynamicSkinFastPath(Skeleton& skeleton, osg::NodeVisitor* nv)
    {
        const auto& batch = skeleton.getDynamicSkinBatch();
        if (!batch || batch->incomplete || batch->structureVersion != skeleton.getStructureVersion()
            || batch->partitions.empty())
            return false;

        const unsigned int cullVer = skeleton.getCullCacheVersion();
        if (!batch->updateFastPathBuilt || batch->updateFastPathVersion != cullVer)
        {
            batch->updateFastPathBuilt = true;
            batch->updateFastPathVersion = cullVer;
            batch->updateCallbackDrawables.clear();

            struct UpdateProbe final : osg::NodeVisitor
            {
                const DynamicSkinBatch& batch;
                std::vector<osg::observer_ptr<osg::Drawable>>& cbDrawables;
                bool ok = true;
                UpdateProbe(const DynamicSkinBatch& b, std::vector<osg::observer_ptr<osg::Drawable>>& cbs)
                    : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                    , batch(b)
                    , cbDrawables(cbs)
                {
                }
                void apply(osg::Node& node) override
                {
                    if (!ok || node.getNodeMask() == 0)
                        return;
                    if (node.getUpdateCallback() != nullptr
                        || dynamic_cast<const osg::Switch*>(&node)
                        || dynamic_cast<const osg::Sequence*>(&node)
                        || dynamic_cast<const osg::LOD*>(&node))
                    {
                        ok = false;
                        return;
                    }
                    if (node.getNumChildrenRequiringUpdateTraversal() > 0)
                        traverse(node);
                }
                void apply(osg::Drawable& drawable) override
                {
                    if (!ok || drawable.getNodeMask() == 0)
                        return;
                    if (dynamic_cast<const osgParticle::ParticleSystem*>(&drawable))
                    {
                        ok = false;
                        return;
                    }
                    if (const auto* rig = dynamic_cast<const RigGeometry*>(&drawable))
                    {
                        if (drawable.getUpdateCallback() != nullptr || !batch.batchedSet.contains(rig))
                            ok = false;
                        return;
                    }
                    if (drawable.getUpdateCallback() != nullptr)
                        cbDrawables.emplace_back(&drawable);
                }
            };
            UpdateProbe probe(*batch, batch->updateCallbackDrawables);
            skeleton.osg::Group::traverse(probe);
            batch->updateFastPathValid = probe.ok;
            if (!probe.ok)
                batch->updateCallbackDrawables.clear();
        }

        if (!batch->updateFastPathValid)
            return false;

        // Pre-validate all batched rigs and updateable drawables before executing any
        // callbacks so a bailout to osg::Group::traverse never double-runs callbacks.
        for (const auto& obs : batch->updateCallbackDrawables)
        {
            osg::ref_ptr<osg::Drawable> drw;
            if (!obs.lock(drw))
            {
                batch->updateFastPathBuilt = false;
                return false;
            }
        }
        for (const auto& part : batch->partitions)
        {
            for (const auto& rs : part.rigs)
            {
                osg::ref_ptr<RigGeometry> r;
                if (!rs.rig.lock(r) || r->mSkeleton != &skeleton || !r->mCachedSkinValid || !r->mData)
                    return false;
                if (!isRigVisibleInSkeleton(*r, &skeleton))
                    return false;
            }
        }

        for (const auto& obs : batch->updateCallbackDrawables)
        {
            osg::ref_ptr<osg::Drawable> drw;
            if (!obs.lock(drw) || drw->getNodeMask() == 0)
                continue;
            if (osg::Callback* cb = drw->getUpdateCallback())
                cb->run(drw.get(), nv);
        }

        const unsigned int traversalNumber = nv->getTraversalNumber();
        const unsigned int poseVersion = skeleton.getPoseVersion();
        const bool active = skeleton.getActive();
        skeleton.updateBoneMatrices(traversalNumber);
        skeleton.markBonesUpdatedByFastPath(traversalNumber);

        bool allBatchValid = true;
        for (const auto& part : batch->partitions)
        {
            for (const auto& rs : part.rigs)
            {
                osg::ref_ptr<RigGeometry> r;
                if (!rs.rig.lock(r))
                    continue;
                if (r->mSourceGeometry.get() != rs.sourceGeom || r->getStateSet() != rs.rigStateSet
                    || r->mBatchEffectiveNodeMask != rs.effectiveNodeMask || r->mSurfaceDecals
                    || r->mBatchHasAncestorCullCallback)
                {
                    allBatchValid = false;
                }

                if (!active && !r->mBoundsFirstFrame && r->mLastBoundsPoseVersion == poseVersion)
                    continue;
                r->mBoundsFirstFrame = false;
                r->mLastBoundsPoseVersion = poseVersion;

                r->mSkinTransform = r->evaluateCachedSkinTransform();
                r->mBatchLocalToSkeleton = r->evaluateRigToSkeletonMatrix();
                r->mBatchLocalToSkeletonIsIdentity = r->mBatchLocalToSkeleton.isIdentity();

                osg::BoundingBox box;
                const std::size_t boneCount = r->mData->mBones.size();
                const BoneInfo* boneInfos = r->mData->mBones.data();
                const Bone* const* nodes = r->mNodes.data();
                const bool skinIsIdentity = r->mSkinTransform.isIdentity();
                for (std::size_t index = 0; index < boneCount; ++index)
                {
                    if (nodes[index] == nullptr)
                        continue;
                    osg::BoundingSpheref bs = boneInfos[index].mBoundSphere;
                    if (skinIsIdentity)
                        transformBoundingSphere(r->getBoneMatrix(index), bs);
                    else
                        transformBoundingSphere(r->getBoneMatrix(index) * r->mSkinTransform, bs);
                    box.expandBy(bs);
                }

                bool updateBox = false;
                osg::BoundingBox targetBox = box;
                if (!active)
                {
                    updateBox = (box != r->_boundingBox);
                }
                else if (!r->_boundingBox.valid() || !box.valid()
                    || box.xMin() < r->_boundingBox.xMin() || box.xMax() > r->_boundingBox.xMax()
                    || box.yMin() < r->_boundingBox.yMin() || box.yMax() > r->_boundingBox.yMax()
                    || box.zMin() < r->_boundingBox.zMin() || box.zMax() > r->_boundingBox.zMax())
                {
                    if (box.valid())
                    {
                        constexpr float kPad = 12.f;
                        targetBox.set(box.xMin() - kPad, box.yMin() - kPad, box.zMin() - kPad,
                            box.xMax() + kPad, box.yMax() + kPad, box.zMax() + kPad);
                    }
                    updateBox = true;
                }
                if (updateBox)
                {
                    r->_boundingBox = targetBox;
                    r->_boundingSphere = osg::BoundingSphere(r->_boundingBox);
                    r->_boundingSphereComputed = true;
                    for (unsigned int i = 0; i < r->getNumParents(); ++i)
                        r->getParent(i)->dirtyBound();
                    for (unsigned int i = 0; i < 2; ++i)
                    {
                        osg::Geometry& geom = *r->mGeometry[i];
                        static_cast<CopyBoundingBoxCallback*>(geom.getComputeBoundingBoxCallback())->boundingBox
                            = r->_boundingBox;
                        static_cast<CopyBoundingSphereCallback*>(geom.getComputeBoundingSphereCallback())->boundingSphere
                            = r->_boundingSphere;
                        geom.dirtyBound();
                    }
                }

                if (r->mSourceGeometry && r->mQueuedSkinFrame != traversalNumber
                    && (active || r->mLastSkinnedPoseVersion != poseVersion)
                    && r->mLastCullTraversal + 2 >= traversalNumber)
                {
                    r->mQueuedSkinFrame = traversalNumber;
                    skinPool().pending.push_back(r.get());
                }
            }
        }
        if (allBatchValid)
            batch->lastValidatedFrame = traversalNumber;
        return true;
    }

    bool RigGeometry::tryComputeDynamicSkinBound(const Skeleton& skeleton, osg::BoundingSphere& outBound)
    {
        const auto& batch = skeleton.getDynamicSkinBatch();
        if (!batch || batch->incomplete || batch->structureVersion != skeleton.getStructureVersion()
            || !batch->cullFastPathBuilt || !batch->cullFastPathValid
            || !batch->unbatchedLeaves.empty() || batch->partitions.empty())
            return false;

        osg::BoundingBox totalBox;
        for (const auto& part : batch->partitions)
        {
            for (const auto& rs : part.rigs)
            {
                osg::ref_ptr<RigGeometry> r;
                if (!rs.rig.lock(r) || !r->_boundingBox.valid())
                    return false;
                if (r->mBatchLocalToSkeletonIsIdentity)
                {
                    totalBox.expandBy(r->_boundingBox);
                }
                else
                {
                    const osg::BoundingBox& b = r->_boundingBox;
                    for (int ci = 0; ci < 8; ++ci)
                        totalBox.expandBy(b.corner(ci) * r->mBatchLocalToSkeleton);
                }
            }
        }
        if (!totalBox.valid())
            return false;
        outBound = osg::BoundingSphere(totalBox);
        return true;
    }

    void RigGeometry::releaseDynamicSkinBatchGLObjects(const DynamicSkinBatch& batch, osg::State* state)
    {
        for (const auto& part : batch.partitions)
            if (part.drawable)
                part.drawable->releaseGLObjects(state);
    }

    void RigGeometry::flushParallelSkinning(unsigned int frameNumber)
    {
        auto& pool = skinPool();
        auto& worldMgr = WorldSkinManager::instance();
        if (pool.pending.empty())
        {
            worldMgr.publishEmptyStale(frameNumber);
            return;
        }

        static const bool sWorldBatchDisabled = [] {
            const char* env = std::getenv("OPENMW_DISABLE_WORLD_SKIN_BATCH");
            return env && env[0] != '\0' && env[0] != '0';
        }();
        static const bool sWorldBatchDebug = [] {
            const char* env = std::getenv("OPENMW_DEBUG_WORLD_SKIN_BATCH");
            return env && env[0] != '\0' && env[0] != '0';
        }();

        const bool prof = RenderProfiler::enabled();
        const auto wallStart = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};

        // Group queued rigs by Skeleton and update bone matrices only when not already
        // finalized by tryUpdateDynamicSkinFastPath() during this frame's UpdateVisitor.
        std::vector<Skeleton*> uniqueSkeletons;
        std::unordered_map<Skeleton*, std::vector<RigGeometry*>> rigsBySkeleton;
        uniqueSkeletons.reserve(32);
        std::vector<osg::ref_ptr<RigGeometry>> livePending;
        livePending.reserve(pool.pending.size());
        for (const auto& weakRig : pool.pending)
        {
            osg::ref_ptr<RigGeometry> rig;
            if (!weakRig.lock(rig) || !rig->mSkeleton)
                continue;
            auto& list = rigsBySkeleton[rig->mSkeleton];
            if (list.empty())
            {
                uniqueSkeletons.push_back(rig->mSkeleton);
                if (rig->mSkeleton->getFastPathBonesUpdatedFrame() != frameNumber
                    || rig->mSkeleton->needsBoneMatrixUpdate())
                {
                    rig->mSkeleton->forceUpdateBoneMatrices();
                }
            }
            list.push_back(rig.get());
            livePending.push_back(std::move(rig));
        }

        // Helper to build a Skeleton's DynamicSkinBatch partitions from all currently eligible rigs.
        auto rebuildSkeletonBatch = [](Skeleton* skel, const std::vector<RigGeometry*>& queuedRigs) {
            auto batch = std::make_shared<DynamicSkinBatch>();
            batch->structureVersion = skel->getStructureVersion();

            // Walk the skeleton once to capture all currently visible RigGeometry children
            // (skipping any NodeMask == 0 subtrees such as hidden dismemberment originals).
            struct CollectVisitor : osg::NodeVisitor
            {
                std::vector<RigGeometry*> rigs;
                CollectVisitor()
                    : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                {
                }
                void apply(osg::Node& n) override
                {
                    if (n.getNodeMask() == 0)
                        return;
                    traverse(n);
                }
                void apply(osg::Drawable& d) override
                {
                    if (d.getNodeMask() == 0)
                        return;
                    if (auto* r = dynamic_cast<RigGeometry*>(&d))
                        rigs.push_back(r);
                }
            };
            CollectVisitor collector;
            skel->osg::Group::traverse(collector);
            if (collector.rigs.empty())
            {
                for (RigGeometry* r : queuedRigs)
                    if (r && isRigVisibleInSkeleton(*r, skel))
                        collector.rigs.push_back(r);
            }

            struct Candidate
            {
                RigGeometry* rig = nullptr;
                const osg::Geometry* src = nullptr;
                osg::ref_ptr<const osg::StateSet> effectiveSS;
                std::uint32_t numVerts = 0;
                bool hasNormals = false;
                bool hasTangents = false;
                bool hasColors = false;
                std::uint8_t uvMask = 0;
                std::vector<std::uint32_t> localIndices;
            };

            struct PartAccum
            {
                osg::ref_ptr<const osg::StateSet> sampleSS;
                bool hasNormals = false;
                bool hasTangents = false;
                bool hasColors = false;
                std::uint8_t uvMask = 0;
                osg::Node::NodeMask effectiveNodeMask = ~0u;
                std::vector<Candidate> candidates;
            };

            std::unordered_map<std::string, PartAccum> partMap;
            std::vector<std::string> partOrder;

            for (RigGeometry* rig : collector.rigs)
            {
                if (!rig || rig->mSkeleton != skel || !rig->mSourceGeometry || !rig->mData)
                    continue;
                if (!rig->mCachedSkinValid || rig->mNodes.empty())
                {
                    batch->incomplete = true;
                    continue;
                }
                if (rig->mSurfaceDecals || rig->mBatchHasAncestorCullCallback || rig->mBatchEffectiveNodeMask == 0)
                    continue;

                const osg::Geometry& src = *rig->mSourceGeometry;
                const auto* posArr = dynamic_cast<const osg::Vec3Array*>(src.getVertexArray());
                if (!posArr || posArr->empty() || posArr->size() > 65535u)
                    continue;

                const auto* normArr = dynamic_cast<const osg::Vec3Array*>(src.getNormalArray());
                if (src.getNormalArray() && (!normArr || normArr->size() != posArr->size()))
                    continue;
                const auto* tangArr = rig->mSourceTangents.get();
                if (tangArr && tangArr->size() != posArr->size())
                    continue;

                // Verify supported color & UV arrays.
                bool hasColors = false;
                if (const osg::Array* col = src.getColorArray())
                {
                    const bool okType = dynamic_cast<const osg::Vec4Array*>(col) || dynamic_cast<const osg::Vec3Array*>(col);
                    const bool okBind = (col->getBinding() == osg::Array::BIND_PER_VERTEX && col->getNumElements() == posArr->size())
                        || (col->getBinding() == osg::Array::BIND_OVERALL && col->getNumElements() >= 1);
                    if (!okType || !okBind)
                        continue;
                    hasColors = true;
                }
                std::uint8_t uvMask = 0;
                bool uvOk = true;
                for (unsigned int u = 0; u < src.getNumTexCoordArrays(); ++u)
                {
                    if (u == 7)
                        continue;
                    const osg::Array* uv = src.getTexCoordArray(u);
                    if (!uv)
                        continue;
                    if (u >= 4)
                    {
                        uvOk = false;
                        break;
                    }
                    const auto* uv2 = dynamic_cast<const osg::Vec2Array*>(uv);
                    if (!uv2 || uv2->size() != posArr->size())
                    {
                        uvOk = false;
                        break;
                    }
                    uvMask |= static_cast<std::uint8_t>(1u << u);
                }
                if (!uvOk)
                    continue;

                osg::ref_ptr<const osg::StateSet> effSS
                    = mergeRigStateSetStack(rig->mBatchAncestorStateSets, rig->getStateSet(), src.getStateSet());
                if (!effSS || !BatchStateUtil::isEligibleForMultiDrawBatch(effSS.get()))
                    continue;

                Candidate cand;
                cand.rig = rig;
                cand.src = &src;
                cand.effectiveSS = effSS;
                cand.numVerts = static_cast<std::uint32_t>(posArr->size());
                cand.hasNormals = (normArr != nullptr);
                cand.hasTangents = (tangArr != nullptr);
                cand.hasColors = hasColors;
                cand.uvMask = uvMask;
                if (!extractRigTriangles(src, cand.localIndices, 0))
                    continue;

                const std::string pkey = BatchStateUtil::buildPartitionKey(effSS.get(), cand.hasNormals,
                    cand.hasTangents, cand.hasColors, cand.uvMask, static_cast<std::uint32_t>(rig->mBatchEffectiveNodeMask));
                auto [it, inserted] = partMap.try_emplace(pkey);
                if (inserted)
                {
                    partOrder.push_back(pkey);
                    it->second.sampleSS = effSS;
                    it->second.hasNormals = cand.hasNormals;
                    it->second.hasTangents = cand.hasTangents;
                    it->second.hasColors = cand.hasColors;
                    it->second.uvMask = cand.uvMask;
                    it->second.effectiveNodeMask = rig->mBatchEffectiveNodeMask;
                }
                it->second.candidates.push_back(std::move(cand));
            }

            for (const std::string& pkey : partOrder)
            {
                PartAccum& acc = partMap[pkey];
                if (acc.candidates.empty())
                    continue;

                // Group sub-batches by identical (textures + material uniforms) to minimize switches.
                struct SubGroup
                {
                    osg::ref_ptr<const osg::StateSet> sampleSS;
                    std::vector<const Candidate*> items;
                    std::uint32_t materialIndex = 0;
                    std::uint8_t texUnitMask = 0;
                    std::array<osg::ref_ptr<const osg::Texture>, StaticBatchDrawable::kMaxTexUnits> textures;
                };
                std::unordered_map<std::string, SubGroup> subMap;
                std::vector<const osg::StateSet*> subSampleStateSets;
                for (const Candidate& c : acc.candidates)
                {
                    const std::string skey = BatchStateUtil::buildSubBatchKey(c.effectiveSS.get());
                    auto [sit, ins] = subMap.try_emplace(skey);
                    if (ins)
                    {
                        sit->second.sampleSS = c.effectiveSS;
                        subSampleStateSets.push_back(c.effectiveSS.get());
                    }
                    sit->second.items.push_back(&c);
                }

                auto partState = BatchStateUtil::buildPartitionStateSet(acc.sampleSS.get(), subSampleStateSets);
                std::sort(partState.varyingUniformNames.begin(), partState.varyingUniformNames.end());
                auto snap = std::make_shared<DynamicSkinDrawable::Snapshot>();
                snap->usedTexUnitMask = partState.usedTexUnitMask;
                snap->samplerNameIDs = partState.samplerNameIDs;
                snap->baseUniforms = std::move(partState.baseUniforms);
                std::sort(snap->baseUniforms.begin(), snap->baseUniforms.end(),
                    [](const osg::ref_ptr<const osg::Uniform>& a, const osg::ref_ptr<const osg::Uniform>& b) {
                        return a->getNameID() < b->getNameID();
                    });
                snap->hasAlphaTest = partState.hasAlphaTest;
                snap->hasNormals = acc.hasNormals;
                snap->hasTangents = acc.hasTangents;

                std::unordered_map<std::string, std::uint32_t> matMap;
                std::vector<SubGroup*> orderedSubs;
                orderedSubs.reserve(subMap.size());
                for (auto& [skey, sg] : subMap)
                {
                    if (!partState.varyingUniformNames.empty())
                    {
                        std::string mkey;
                        StaticBatchDrawable::MaterialUniformSet mset;
                        mset.uniforms.reserve(partState.varyingUniformNames.size());
                        const auto& ulist = sg.sampleSS->getUniformList();
                        for (const std::string& name : partState.varyingUniformNames)
                        {
                            osg::ref_ptr<const osg::Uniform> u;
                            if (auto it = ulist.find(name); it != ulist.end() && it->second.first)
                                u = internImmutableUniform(it->second.first.get());
                            else
                                u = BatchStateUtil::getKnownDefaultUniform(name);
                            const auto* ptr = u.get();
                            mkey.append(reinterpret_cast<const char*>(&ptr), sizeof(ptr));
                            mset.uniforms.push_back(std::move(u));
                        }
                        auto [mit, ins] = matMap.emplace(std::move(mkey), static_cast<std::uint32_t>(snap->materials.size()));
                        if (ins)
                            snap->materials.push_back(std::move(mset));
                        sg.materialIndex = mit->second;
                    }
                    const auto& tal = sg.sampleSS->getTextureAttributeList();
                    for (unsigned int u = 0; u < tal.size() && u < StaticBatchDrawable::kMaxTexUnits; ++u)
                    {
                        for (const auto& [tm, ap] : tal[u])
                        {
                            if (tm.first == osg::StateAttribute::TEXTURE)
                            {
                                if (const auto* tex = dynamic_cast<const osg::Texture*>(ap.first.get()))
                                {
                                    sg.textures[u] = tex;
                                    sg.texUnitMask |= static_cast<std::uint8_t>(1u << u);
                                }
                            }
                        }
                    }
                    orderedSubs.push_back(&sg);
                }

                std::sort(orderedSubs.begin(), orderedSubs.end(), [](const SubGroup* a, const SubGroup* b) {
                    if (a->materialIndex != b->materialIndex)
                        return a->materialIndex < b->materialIndex;
                    for (std::size_t u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                        if (a->textures[u].get() != b->textures[u].get())
                            return a->textures[u].get() < b->textures[u].get();
                    return false;
                });

                std::uint32_t totalVerts = 0;
                std::uint32_t totalIndices = 0;
                for (const SubGroup* sg : orderedSubs)
                {
                    for (const Candidate* c : sg->items)
                    {
                        totalVerts += c->numVerts;
                        totalIndices += static_cast<std::uint32_t>(c->localIndices.size());
                    }
                }
                if (totalVerts == 0 || totalIndices == 0)
                    continue;

                const bool needStaticVbo = acc.hasColors || acc.uvMask != 0;
                if (needStaticVbo)
                {
                    snap->staticVbo = new osg::VertexBufferObject;
                    snap->staticVbo->setUsage(GL_STATIC_DRAW_ARB);
                }
                if (acc.hasColors)
                {
                    snap->colors = new osg::Vec4Array;
                    snap->colors->reserve(totalVerts);
                    snap->colors->setBinding(osg::Array::BIND_PER_VERTEX);
                    snap->colors->setVertexBufferObject(snap->staticVbo);
                }
                for (unsigned int u = 0; u < 4; ++u)
                {
                    if (acc.uvMask & (1u << u))
                    {
                        snap->uvs[u] = new osg::Vec2Array;
                        snap->uvs[u]->reserve(totalVerts);
                        snap->uvs[u]->setBinding(osg::Array::BIND_PER_VERTEX);
                        snap->uvs[u]->setVertexBufferObject(snap->staticVbo);
                    }
                }

                snap->ebo = new osg::ElementBufferObject;
                snap->ebo->setUsage(GL_STATIC_DRAW_ARB);
                snap->indices = new osg::DrawElementsUInt(GL_TRIANGLES);
                snap->indices->reserve(totalIndices);
                snap->indices->setElementBufferObject(snap->ebo);
                snap->subBatches.reserve(orderedSubs.size());

                DynamicSkinBatch::Partition part;
                part.hasNormals = acc.hasNormals;
                part.hasTangents = acc.hasTangents;
                part.hasColors = acc.hasColors;
                part.uvMask = acc.uvMask;
                part.effectiveNodeMask = acc.effectiveNodeMask;
                part.totalVerts = totalVerts;
                part.rigs.reserve(acc.candidates.size());

                // Build canonical world-batch partition key: identical keys guarantee identical
                // Partition StateSet (including constant material uniforms), baseUniforms, and varyingUniformNames.
                part.worldPartitionKey = pkey;
                part.worldPartitionKey.push_back('\x1f');
                if (partState.partitionStateSet)
                {
                    const auto& ulist = partState.partitionStateSet->getUniformList();
                    const std::uint32_t constUniformCount = static_cast<std::uint32_t>(ulist.size());
                    part.worldPartitionKey.append(
                        reinterpret_cast<const char*>(&constUniformCount), sizeof(constUniformCount));
                    for (const auto& [uname, uval] : ulist)
                    {
                        part.worldPartitionKey.append(uname);
                        part.worldPartitionKey.push_back('\0');
                        const std::uint32_t flags = static_cast<std::uint32_t>(uval.second);
                        part.worldPartitionKey.append(reinterpret_cast<const char*>(&flags), sizeof(flags));
                        if (const osg::Uniform* u = dynamic_cast<const osg::Uniform*>(uval.first.get()))
                        {
                            const auto type = static_cast<std::uint32_t>(u->getType());
                            part.worldPartitionKey.append(reinterpret_cast<const char*>(&type), sizeof(type));
                            if (const osg::FloatArray* fa = u->getFloatArray())
                                part.worldPartitionKey.append(
                                    reinterpret_cast<const char*>(fa->asVector().data()), fa->getTotalDataSize());
                            else if (const osg::IntArray* ia = u->getIntArray())
                                part.worldPartitionKey.append(
                                    reinterpret_cast<const char*>(ia->asVector().data()), ia->getTotalDataSize());
                            else if (const osg::UIntArray* ua = u->getUIntArray())
                                part.worldPartitionKey.append(
                                    reinterpret_cast<const char*>(ua->asVector().data()), ua->getTotalDataSize());
                        }
                    }
                }
                const std::uint32_t baseUniformCount = static_cast<std::uint32_t>(snap->baseUniforms.size());
                part.worldPartitionKey.append(reinterpret_cast<const char*>(&baseUniformCount), sizeof(baseUniformCount));
                for (const auto& u : snap->baseUniforms)
                {
                    const osg::Uniform* ptr = u.get();
                    part.worldPartitionKey.append(reinterpret_cast<const char*>(&ptr), sizeof(ptr));
                }
                const std::uint32_t varyingCount = static_cast<std::uint32_t>(partState.varyingUniformNames.size());
                part.worldPartitionKey.append(reinterpret_cast<const char*>(&varyingCount), sizeof(varyingCount));
                for (const std::string& name : partState.varyingUniformNames)
                {
                    part.worldPartitionKey.append(name);
                    part.worldPartitionKey.push_back('\0');
                }

                std::uint32_t baseVert = 0;
                for (const SubGroup* sg : orderedSubs)
                {
                    DynamicSkinDrawable::SubBatch sub;
                    sub.indexOffset = static_cast<std::uint32_t>(snap->indices->size());
                    sub.materialIndex = sg->materialIndex;
                    sub.texUnitMask = sg->texUnitMask;
                    sub.textures = sg->textures;

                    for (const Candidate* c : sg->items)
                    {
                        if (acc.hasColors)
                        {
                            const osg::Array* col = c->src->getColorArray();
                            if (const auto* c4 = dynamic_cast<const osg::Vec4Array*>(col))
                            {
                                if (col->getBinding() == osg::Array::BIND_OVERALL)
                                    snap->colors->insert(snap->colors->end(), c->numVerts, (*c4)[0]);
                                else
                                    snap->colors->insert(snap->colors->end(), c4->begin(), c4->end());
                            }
                            else if (const auto* c3 = dynamic_cast<const osg::Vec3Array*>(col))
                            {
                                if (col->getBinding() == osg::Array::BIND_OVERALL)
                                {
                                    const osg::Vec3f& v = (*c3)[0];
                                    snap->colors->insert(
                                        snap->colors->end(), c->numVerts, osg::Vec4f(v.x(), v.y(), v.z(), 1.f));
                                }
                                else
                                {
                                    for (const osg::Vec3f& v : *c3)
                                        snap->colors->push_back(osg::Vec4f(v.x(), v.y(), v.z(), 1.f));
                                }
                            }
                        }
                        for (unsigned int u = 0; u < 4; ++u)
                        {
                            if (snap->uvs[u])
                            {
                                const auto* uv2 = static_cast<const osg::Vec2Array*>(c->src->getTexCoordArray(u));
                                snap->uvs[u]->insert(snap->uvs[u]->end(), uv2->begin(), uv2->end());
                            }
                        }
                        for (std::uint32_t idx : c->localIndices)
                            snap->indices->push_back(baseVert + idx);

                        part.rigs.push_back({ c->rig, c->src, c->rig->getStateSet(), c->rig->mBatchEffectiveNodeMask,
                            baseVert, c->numVerts });
                        batch->batchedSet.insert(c->rig);
                        baseVert += c->numVerts;
                    }

                    sub.indexCount = static_cast<std::uint32_t>(snap->indices->size()) - sub.indexOffset;
                    if (sub.indexCount > 0)
                        snap->subBatches.push_back(std::move(sub));
                }

                snap->totalVerts = totalVerts;
                snap->totalIndices = static_cast<std::uint32_t>(snap->indices->size());
                if (snap->totalIndices > 0)
                {
                    part.snapshot = snap;
                    part.drawable = new DynamicSkinDrawable(
                        std::move(snap), partState.partitionStateSet.get(), acc.effectiveNodeMask);
                    batch->partitions.push_back(std::move(part));
                }
            }

            skel->setDynamicSkinBatch(batch);
            return batch;
        };

        // Step 1: Ensure every active skeleton has an up-to-date DynamicSkinBatch and classify
        // partitions into world-space crowd candidates vs per-skeleton solo partitions.
        struct WorldCandidate
        {
            Skeleton* skel = nullptr;
            DynamicSkinBatch::Partition* part = nullptr;
            osg::Matrixf skelToWorld;
            bool nonUniformScale = false;
        };
        struct WorldBucketKey
        {
            WorldSkinTileKey tile;
            std::string partKey;
            bool operator==(const WorldBucketKey& o) const noexcept { return tile == o.tile && partKey == o.partKey; }
        };
        struct WorldBucketKeyHash
        {
            std::size_t operator()(const WorldBucketKey& k) const noexcept
            {
                return WorldSkinTileKeyHash{}(k.tile) ^ (std::hash<std::string>{}(k.partKey) * 0x9e3779b97f4a7c15ull);
            }
        };

        struct ActivePartLayout
        {
            DynamicSkinBatch::Partition* part = nullptr;
            std::size_t posOffset = 0;
            std::size_t normOffset = 0;
            std::size_t tangOffset = 0;
        };

        osg::ref_ptr<osg::Group> worldSceneRoot;
        const bool worldBatchEnabled = !sWorldBatchDisabled && worldMgr.root != nullptr
            && worldMgr.actorMask != 0 && worldMgr.sceneRoot.lock(worldSceneRoot);

        std::unordered_map<WorldBucketKey, std::vector<WorldCandidate>, WorldBucketKeyHash> worldGroups;
        std::vector<DynamicSkinBatch::Partition*> soloParts;
        soloParts.reserve(uniqueSkeletons.size() * 2);

        for (Skeleton* skel : uniqueSkeletons)
        {
            const auto& queuedRigs = rigsBySkeleton[skel];
            auto batch = skel->getDynamicSkinBatch();
            bool needRebuild = !batch || batch->structureVersion != skel->getStructureVersion() || batch->incomplete;
            if (!needRebuild && batch->lastValidatedFrame != frameNumber)
            {
                for (const auto& part : batch->partitions)
                {
                    for (const auto& rs : part.rigs)
                    {
                        osg::ref_ptr<RigGeometry> r;
                        if (!rs.rig.lock(r) || r->mSourceGeometry.get() != rs.sourceGeom
                            || r->getStateSet() != rs.rigStateSet || r->mBatchEffectiveNodeMask != rs.effectiveNodeMask
                            || r->mSurfaceDecals || r->mBatchHasAncestorCullCallback
                            || !isRigVisibleInSkeleton(*r, skel))
                        {
                            needRebuild = true;
                            break;
                        }
                    }
                    if (needRebuild)
                        break;
                }
            }
            if (needRebuild)
            {
                batch = rebuildSkeletonBatch(skel, queuedRigs);
                skel->bumpCullCacheVersion();
            }

            if (batch && !batch->partitions.empty())
            {
                batch->lastStreamedFrame = frameNumber;
                bool worldEligible = false;
                bool nonUniformScale = false;
                osg::Matrixf skelToWorld;
                WorldSkinTileKey tileKey;
                const char* rejectReason = nullptr;
                if (worldBatchEnabled && batch->cullFastPathBuilt && batch->cullFastPathValid)
                {
                    osg::Vec3f worldPos;
                    if (tryExtractWorldTransform(skel, worldSceneRoot.get(), worldMgr.actorMask, skelToWorld, worldPos,
                            nonUniformScale, sWorldBatchDebug ? &rejectReason : nullptr))
                    {
                        worldEligible = true;
                        tileKey = WorldSkinManager::tileForPos(worldPos);
                    }
                }
                if (sWorldBatchDebug && frameNumber % 120 == 0 && !worldEligible && uniqueSkeletons.size() >= 10)
                {
                    static unsigned int sLastRejectLogFrame = 0;
                    if (sLastRejectLogFrame != frameNumber)
                    {
                        sLastRejectLogFrame = frameNumber;
                        Log(Debug::Info) << "WorldSkinBatch reject sample f=" << frameNumber
                                         << " enabled=" << worldBatchEnabled
                                         << " cfBuilt=" << batch->cullFastPathBuilt
                                         << " cfValid=" << batch->cullFastPathValid
                                         << " reason=" << (rejectReason ? rejectReason : "cf");
                    }
                }

                for (auto& part : batch->partitions)
                {
                    part.worldBatchedFrame = 0;
                    if (worldEligible && part.snapshot && part.drawable
                        && (part.effectiveNodeMask & worldMgr.actorMask) != 0)
                    {
                        worldGroups[WorldBucketKey{ tileKey, part.worldPartitionKey }].push_back(
                            WorldCandidate{ skel, &part, skelToWorld, nonUniformScale });
                    }
                    else
                    {
                        soloParts.push_back(&part);
                    }
                }
            }
        }

        // Step 1b: Promote world groups with >= kMinSkeletonsToMerge skeletons into WorldSkinDrawable
        // buckets; demote smaller groups back to per-skeleton DynamicSkinDrawable.
        struct WorldBucketPlan
        {
            WorldSkinDrawable* drawable = nullptr;
            WorldSkinDrawable::FrameSlot* slot = nullptr;
            std::vector<WorldCandidate> entries;
            std::vector<std::uint32_t> entryVertBase;
            osg::BoundingBoxf totalBounds;
            std::size_t posOffset = 0;
            std::size_t normOffset = 0;
            std::size_t tangOffset = 0;
            std::size_t colorOffset = 0;
            std::array<std::size_t, 4> uvOffsets{};
            std::uint32_t indexBaseOffset = 0;
            std::uint32_t totalVerts = 0;
            std::uint32_t totalIndices = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint8_t uvMask = 0;
            // Per-entry subbatch copy offsets into pool.worldSubCopies (filled once indexStaging exists).
            struct EntrySubCopyPlan
            {
                std::uint32_t subCopyOffset = 0;
                std::uint32_t subCopyCount = 0;
            };
            std::vector<EntrySubCopyPlan> entrySubPlans;
        };

        std::vector<WorldBucketPlan> worldPlans;
        std::size_t totalStreamBytes = 0;
        std::size_t totalWorldIndices = 0;
        pool.worldSubCopies.clear();

        for (auto& [key, entries] : worldGroups)
        {
            if (entries.size() < WorldSkinManager::kMinSkeletonsToMerge)
            {
                for (const WorldCandidate& wc : entries)
                    soloParts.push_back(wc.part);
                continue;
            }

            const DynamicSkinBatch::Partition& refPart = *entries[0].part;
            const DynamicSkinDrawable::Snapshot& refSnap = *refPart.snapshot;
            WorldSkinDrawable* drawable = worldMgr.getOrCreateBucket(
                key.tile, key.partKey, refPart.drawable->getStateSet(), refPart.effectiveNodeMask, frameNumber);
            WorldSkinDrawable::FrameSlot* slot = drawable ? drawable->acquireWriteSlot(frameNumber) : nullptr;
            if (!drawable || !slot)
            {
                for (const WorldCandidate& wc : entries)
                    soloParts.push_back(wc.part);
                continue;
            }

            WorldBucketPlan plan;
            plan.drawable = drawable;
            plan.slot = slot;
            plan.hasNormals = refPart.hasNormals;
            plan.hasTangents = refPart.hasTangents;
            plan.hasColors = refPart.hasColors;
            plan.uvMask = refPart.uvMask;
            plan.entries = std::move(entries);
            plan.entryVertBase.resize(plan.entries.size(), 0);
            plan.entrySubPlans.resize(plan.entries.size());

            // Merge sub-batches across all entries in this bucket by identical (material uniforms + textures).
            struct MergedSubAccum
            {
                std::uint32_t materialIndex = 0;
                std::uint8_t texUnitMask = 0;
                std::array<osg::ref_ptr<const osg::Texture>, StaticBatchDrawable::kMaxTexUnits> textures;
                std::uint32_t totalIndices = 0;
                std::uint32_t indexOffset = 0;
                std::uint32_t cursor = 0;
            };
            std::unordered_map<std::string, std::uint32_t> mergedMatMap;
            std::unordered_map<std::string, std::uint32_t> mergedSubMap;
            std::vector<MergedSubAccum> mergedSubs;
            slot->materials.clear();

            // Record (mergedSubIdx) for each (entryIdx, localSubIdx).
            struct LocalSubRef
            {
                std::uint32_t mergedSubIdx = 0;
                std::uint32_t srcIndexOffset = 0;
                std::uint32_t indexCount = 0;
            };
            std::vector<std::vector<LocalSubRef>> entryLocalSubs(plan.entries.size());

            for (std::size_t ei = 0; ei < plan.entries.size(); ++ei)
            {
                const DynamicSkinBatch::Partition& ep = *plan.entries[ei].part;
                const DynamicSkinDrawable::Snapshot& es = *ep.snapshot;
                plan.entryVertBase[ei] = plan.totalVerts;
                plan.totalVerts += ep.totalVerts;
                entryLocalSubs[ei].reserve(es.subBatches.size());

                for (const DynamicSkinDrawable::SubBatch& sub : es.subBatches)
                {
                    if (sub.indexCount == 0)
                        continue;
                    std::uint32_t mergedMatIdx = 0;
                    if (!es.materials.empty() && sub.materialIndex < es.materials.size())
                    {
                        const auto& mset = es.materials[sub.materialIndex];
                        std::string mkey;
                        mkey.reserve(mset.uniforms.size() * sizeof(const osg::Uniform*));
                        for (const auto& u : mset.uniforms)
                        {
                            const osg::Uniform* ptr = u.get();
                            mkey.append(reinterpret_cast<const char*>(&ptr), sizeof(ptr));
                        }
                        auto [mit, mins] = mergedMatMap.emplace(std::move(mkey), static_cast<std::uint32_t>(slot->materials.size()));
                        if (mins)
                            slot->materials.push_back(mset);
                        mergedMatIdx = mit->second;
                    }

                    std::string skey;
                    skey.reserve(sizeof(mergedMatIdx) + 1 + StaticBatchDrawable::kMaxTexUnits * sizeof(const osg::Texture*));
                    skey.append(reinterpret_cast<const char*>(&mergedMatIdx), sizeof(mergedMatIdx));
                    skey.push_back(static_cast<char>(sub.texUnitMask));
                    for (std::size_t u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                    {
                        const osg::Texture* tp = sub.textures[u].get();
                        skey.append(reinterpret_cast<const char*>(&tp), sizeof(tp));
                    }

                    auto [sit, sins] = mergedSubMap.emplace(std::move(skey), static_cast<std::uint32_t>(mergedSubs.size()));
                    if (sins)
                    {
                        MergedSubAccum acc;
                        acc.materialIndex = mergedMatIdx;
                        acc.texUnitMask = sub.texUnitMask;
                        acc.textures = sub.textures;
                        mergedSubs.push_back(std::move(acc));
                    }
                    const std::uint32_t msIdx = sit->second;
                    mergedSubs[msIdx].totalIndices += sub.indexCount;
                    plan.totalIndices += sub.indexCount;
                    entryLocalSubs[ei].push_back(LocalSubRef{ msIdx, sub.indexOffset, sub.indexCount });
                }
            }

            if (plan.totalVerts == 0 || plan.totalIndices == 0 || mergedSubs.empty())
            {
                if (plan.drawable)
                    plan.drawable->publishEmpty(frameNumber);
                for (const WorldCandidate& wc : plan.entries)
                    soloParts.push_back(wc.part);
                continue;
            }

            // Order merged sub-batches by (materialIndex, textures) to minimize GL state switches.
            std::vector<std::uint32_t> order(mergedSubs.size());
            for (std::uint32_t i = 0; i < mergedSubs.size(); ++i)
                order[i] = i;
            std::sort(order.begin(), order.end(), [&](std::uint32_t a, std::uint32_t b) {
                const auto& ma = mergedSubs[a];
                const auto& mb = mergedSubs[b];
                if (ma.materialIndex != mb.materialIndex)
                    return ma.materialIndex < mb.materialIndex;
                for (std::size_t u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                    if (ma.textures[u].get() != mb.textures[u].get())
                        return ma.textures[u].get() < mb.textures[u].get();
                return false;
            });

            slot->subBatches.clear();
            slot->subBatches.reserve(order.size());
            std::uint32_t idxCursor = 0;
            for (std::uint32_t origIdx : order)
            {
                MergedSubAccum& ms = mergedSubs[origIdx];
                ms.indexOffset = idxCursor;
                ms.cursor = idxCursor;
                DynamicSkinDrawable::SubBatch wsub;
                wsub.indexOffset = idxCursor;
                wsub.indexCount = ms.totalIndices;
                wsub.materialIndex = ms.materialIndex;
                wsub.texUnitMask = ms.texUnitMask;
                wsub.textures = ms.textures;
                slot->subBatches.push_back(std::move(wsub));
                idxCursor += ms.totalIndices;
            }

            // Flatten per-entry sub-batch copy descriptors into pool.worldSubCopies.
            for (std::size_t ei = 0; ei < plan.entries.size(); ++ei)
            {
                plan.entrySubPlans[ei].subCopyOffset = static_cast<std::uint32_t>(pool.worldSubCopies.size());
                for (const LocalSubRef& ref : entryLocalSubs[ei])
                {
                    MergedSubAccum& ms = mergedSubs[ref.mergedSubIdx];
                    pool.worldSubCopies.push_back(WorldSubIndexCopy{ ref.srcIndexOffset, ms.cursor, ref.indexCount });
                    ms.cursor += ref.indexCount;
                }
                plan.entrySubPlans[ei].subCopyCount
                    = static_cast<std::uint32_t>(pool.worldSubCopies.size()) - plan.entrySubPlans[ei].subCopyOffset;
            }

            // Reserve contiguous VBO + EBO staging offsets for this world bucket.
            plan.posOffset = align16(totalStreamBytes);
            totalStreamBytes = plan.posOffset + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec3f);
            if (plan.hasNormals)
            {
                plan.normOffset = align16(totalStreamBytes);
                totalStreamBytes = plan.normOffset + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec3f);
            }
            if (plan.hasTangents)
            {
                plan.tangOffset = align16(totalStreamBytes);
                totalStreamBytes = plan.tangOffset + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec4f);
            }
            if (plan.hasColors)
            {
                plan.colorOffset = align16(totalStreamBytes);
                totalStreamBytes = plan.colorOffset + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec4f);
            }
            for (unsigned int u = 0; u < 4; ++u)
            {
                if (plan.uvMask & (1u << u))
                {
                    plan.uvOffsets[u] = align16(totalStreamBytes);
                    totalStreamBytes
                        = plan.uvOffsets[u] + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec2f);
                }
            }
            plan.indexBaseOffset = static_cast<std::uint32_t>(totalWorldIndices);
            totalWorldIndices += plan.totalIndices;

            slot->usedTexUnitMask = refSnap.usedTexUnitMask;
            slot->samplerNameIDs = refSnap.samplerNameIDs;
            slot->baseUniforms = refSnap.baseUniforms;
            slot->hasAlphaTest = refSnap.hasAlphaTest;
            slot->hasNormals = plan.hasNormals;
            slot->hasTangents = plan.hasTangents;
            slot->hasColors = plan.hasColors;
            slot->uvMask = plan.uvMask;
            slot->posOffset = plan.posOffset;
            slot->normOffset = plan.normOffset;
            slot->tangOffset = plan.tangOffset;
            slot->colorOffset = plan.colorOffset;
            slot->uvOffsets = plan.uvOffsets;
            slot->indexBaseOffset = plan.indexBaseOffset;
            slot->totalIndices = plan.totalIndices;

            for (WorldCandidate& wc : plan.entries)
                wc.part->worldBatchedFrame = frameNumber;

            worldPlans.push_back(std::move(plan));
        }

        // Reserve per-skeleton staging offsets for remaining solo partitions.
        std::vector<ActivePartLayout> activeParts;
        activeParts.reserve(soloParts.size());
        for (DynamicSkinBatch::Partition* part : soloParts)
        {
            ActivePartLayout lay;
            lay.part = part;
            lay.posOffset = align16(totalStreamBytes);
            totalStreamBytes = lay.posOffset + static_cast<std::size_t>(part->totalVerts) * sizeof(osg::Vec3f);
            if (part->hasNormals)
            {
                lay.normOffset = align16(totalStreamBytes);
                totalStreamBytes = lay.normOffset + static_cast<std::size_t>(part->totalVerts) * sizeof(osg::Vec3f);
            }
            if (part->hasTangents)
            {
                lay.tangOffset = align16(totalStreamBytes);
                totalStreamBytes = lay.tangOffset + static_cast<std::size_t>(part->totalVerts) * sizeof(osg::Vec4f);
            }
            activeParts.push_back(lay);
        }

        // Step 2: Reserve 1 single contiguous staging slice in the 4-frame ring buffer and build task list.
        pool.tasks.clear();
        pool.tasks.reserve(pool.pending.size() + worldPlans.size() * 16 + 32);

        unsigned int slotIdx = frameNumber % kSkinStreamRingCount;
        std::uint64_t frameTag = 0;
        std::uint8_t* stagingBase = nullptr;
        std::uint32_t* indexStagingBase = nullptr;
        if (totalStreamBytes > 0)
        {
            auto& streamPool = RigSkinStreamPool::instance();
            frameTag = streamPool.beginFrame(slotIdx, totalStreamBytes, totalWorldIndices);
            if (frameTag != 0)
            {
                stagingBase = streamPool.slots[slotIdx].staging.data();
                if (totalWorldIndices > 0)
                    indexStagingBase = streamPool.slots[slotIdx].indexStaging.data();
            }
            else
            {
                // All ring slots busy with DrawThread readers: demote batched parts to solo for this frame.
                for (WorldBucketPlan& plan : worldPlans)
                {
                    if (plan.drawable)
                        plan.drawable->publishEmpty(frameNumber);
                    for (WorldCandidate& wc : plan.entries)
                        wc.part->worldBatchedFrame = 0;
                }
                worldPlans.clear();
                activeParts.clear();
            }
        }

        // Build tasks for WorldSkinBatcher buckets (skinning directly to world space + static UV/color/index copies).
        for (WorldBucketPlan& plan : worldPlans)
        {
            plan.slot->poolSlot = slotIdx;
            plan.slot->poolTag = frameTag;
            plan.totalBounds.init();

            auto* bucketPos = reinterpret_cast<osg::Vec3f*>(stagingBase + plan.posOffset);
            auto* bucketNorm = plan.hasNormals ? reinterpret_cast<osg::Vec3f*>(stagingBase + plan.normOffset) : nullptr;
            auto* bucketTang = plan.hasTangents ? reinterpret_cast<osg::Vec4f*>(stagingBase + plan.tangOffset) : nullptr;
            auto* bucketCol = plan.hasColors ? reinterpret_cast<osg::Vec4f*>(stagingBase + plan.colorOffset) : nullptr;
            std::array<osg::Vec2f*, 4> bucketUvs{};
            for (unsigned int u = 0; u < 4; ++u)
                if (plan.uvMask & (1u << u))
                    bucketUvs[u] = reinterpret_cast<osg::Vec2f*>(stagingBase + plan.uvOffsets[u]);
            std::uint32_t* bucketIdxBase = indexStagingBase + plan.indexBaseOffset;

            for (std::size_t ei = 0; ei < plan.entries.size(); ++ei)
            {
                const WorldCandidate& wc = plan.entries[ei];
                const std::uint32_t vertBase = plan.entryVertBase[ei];
                const DynamicSkinDrawable::Snapshot& snap = *wc.part->snapshot;

                // Queue parallel static color/UV/index copy for this skeleton entry.
                {
                    SkinTask copyTask;
                    copyTask.mode = SkinTask::Mode::WorldCopy;
                    copyTask.srcColors = snap.colors ? snap.colors->asVector().data() : nullptr;
                    for (unsigned int u = 0; u < 4; ++u)
                        copyTask.srcUvs[u] = snap.uvs[u] ? snap.uvs[u]->asVector().data() : nullptr;
                    copyTask.srcIndices = snap.indices ? snap.indices->asVector().data() : nullptr;
                    copyTask.colorDst = bucketCol ? (bucketCol + vertBase) : nullptr;
                    for (unsigned int u = 0; u < 4; ++u)
                        copyTask.uvDst[u] = bucketUvs[u] ? (bucketUvs[u] + vertBase) : nullptr;
                    copyTask.idxBase = bucketIdxBase;
                    copyTask.vertBase = vertBase;
                    copyTask.copyVerts = wc.part->totalVerts;
                    copyTask.subCopyOffset = plan.entrySubPlans[ei].subCopyOffset;
                    copyTask.subCopyCount = plan.entrySubPlans[ei].subCopyCount;
                    pool.tasks.push_back(copyTask);
                }

                // Queue parallel world-space skinning for each rig in this partition.
                for (const auto& rs : wc.part->rigs)
                {
                    osg::ref_ptr<RigGeometry> r;
                    if (!rs.rig.lock(r))
                        continue;

                    const osg::Matrixf rigToWorld = r->mBatchLocalToSkeletonIsIdentity
                        ? wc.skelToWorld
                        : (r->mBatchLocalToSkeleton * wc.skelToWorld);

                    r->mBatchedStreamFrame = frameNumber;
                    r->mLastFrameNumber = frameNumber;
                    r->mLastSkinnedPoseVersion = r->mSkeleton ? r->mSkeleton->getPoseVersion() : 0;

                    r->mStreamedView.slot = slotIdx;
                    r->mStreamedView.frameTag = frameTag;
                    r->mStreamedView.posByteOffset
                        = plan.posOffset + static_cast<std::size_t>(vertBase + rs.vertOffset) * sizeof(osg::Vec3f);
                    r->mStreamedView.vertCount = rs.vertCount;
                    r->mStreamedView.localToOutIsIdentity = false;
                    r->mStreamedView.localToOut = rigToWorld;

                    if (r->_boundingBox.valid())
                    {
                        const osg::BoundingBox& b = r->_boundingBox;
                        for (int ci = 0; ci < 8; ++ci)
                            plan.totalBounds.expandBy(b.corner(ci) * rigToWorld);
                    }

                    SkinTask task;
                    task.mode = SkinTask::Mode::BatchedSkin;
                    task.useCofactorNormals = wc.nonUniformScale;
                    task.rig = r.get();
                    task.skinMatrix = r->mSkinTransform * rigToWorld;
                    task.localToOut = rigToWorld;
                    task.posDst = bucketPos + vertBase + rs.vertOffset;
                    task.normDst = bucketNorm ? (bucketNorm + vertBase + rs.vertOffset) : nullptr;
                    task.tangDst = bucketTang ? (bucketTang + vertBase + rs.vertOffset) : nullptr;
                    task.expectedVerts = rs.vertCount;
                    pool.tasks.push_back(task);
                }
            }
        }

        // Build tasks for solo per-skeleton DynamicSkinDrawables (frame bindings are committed
        // AFTER parallel skinning workers finish so DrawThread never reads partially written staging memory).
        std::vector<std::pair<DynamicSkinDrawable*, DynamicSkinDrawable::FrameBinding>> pendingSoloBindings;
        pendingSoloBindings.reserve(activeParts.size());
        for (const ActivePartLayout& lay : activeParts)
        {
            DynamicSkinDrawable::FrameBinding fb;
            fb.frameTag = frameTag;
            fb.poolSlot = slotIdx;
            fb.posOffset = lay.posOffset;
            fb.normOffset = lay.normOffset;
            fb.tangOffset = lay.tangOffset;
            pendingSoloBindings.emplace_back(lay.part->drawable.get(), fb);

            auto* partPos = reinterpret_cast<osg::Vec3f*>(stagingBase + lay.posOffset);
            auto* partNorm = lay.part->hasNormals ? reinterpret_cast<osg::Vec3f*>(stagingBase + lay.normOffset) : nullptr;
            auto* partTang = lay.part->hasTangents ? reinterpret_cast<osg::Vec4f*>(stagingBase + lay.tangOffset) : nullptr;

            for (const auto& rs : lay.part->rigs)
            {
                osg::ref_ptr<RigGeometry> r;
                if (!rs.rig.lock(r))
                    continue;
                r->mBatchedStreamFrame = frameNumber;
                r->mLastFrameNumber = frameNumber;
                r->mLastSkinnedPoseVersion = r->mSkeleton ? r->mSkeleton->getPoseVersion() : 0;

                r->mStreamedView.slot = slotIdx;
                r->mStreamedView.frameTag = frameTag;
                r->mStreamedView.posByteOffset = lay.posOffset + static_cast<std::size_t>(rs.vertOffset) * sizeof(osg::Vec3f);
                r->mStreamedView.vertCount = rs.vertCount;
                r->mStreamedView.localToOutIsIdentity = r->mBatchLocalToSkeletonIsIdentity;
                if (!r->mBatchLocalToSkeletonIsIdentity)
                    r->mStreamedView.localToOut = r->mBatchLocalToSkeleton;

                SkinTask task;
                task.mode = SkinTask::Mode::BatchedSkin;
                task.rig = r.get();
                task.skinMatrix = r->mBatchLocalToSkeletonIsIdentity
                    ? r->mSkinTransform
                    : (r->mSkinTransform * r->mBatchLocalToSkeleton);
                task.localToOut = r->mBatchLocalToSkeleton;
                task.posDst = partPos + rs.vertOffset;
                task.normDst = partNorm ? (partNorm + rs.vertOffset) : nullptr;
                task.tangDst = partTang ? (partTang + rs.vertOffset) : nullptr;
                task.expectedVerts = rs.vertCount;
                pool.tasks.push_back(task);
            }
        }

        // Any queued rigs that were NOT eligible for DynamicSkinBatch still skin via their normal path.
        for (Skeleton* skel : uniqueSkeletons)
        {
            const auto& batch = skel->getDynamicSkinBatch();
            for (RigGeometry* rig : rigsBySkeleton[skel])
            {
                if (batch && batch->lastStreamedFrame == frameNumber && batch->batchedSet.contains(rig))
                    continue;
                rig->mBatchedStreamFrame = 0;
                SkinTask task;
                task.mode = SkinTask::Mode::Solo;
                task.rig = rig;
                pool.tasks.push_back(task);
            }
        }

        pool.runner = [](const SkinTask& task, unsigned int fn, bool profFlag, ParallelSkinPool::WorkerAccum& acc) {
            if (task.mode == SkinTask::Mode::WorldCopy)
            {
                if (task.colorDst && task.srcColors)
                    std::memcpy(task.colorDst, task.srcColors, static_cast<std::size_t>(task.copyVerts) * sizeof(osg::Vec4f));
                for (unsigned int u = 0; u < 4; ++u)
                {
                    if (task.uvDst[u] && task.srcUvs[u])
                        std::memcpy(task.uvDst[u], task.srcUvs[u], static_cast<std::size_t>(task.copyVerts) * sizeof(osg::Vec2f));
                }
                if (task.srcIndices && task.idxBase)
                {
                    const auto& copies = skinPool().worldSubCopies;
                    const std::uint32_t vBase = task.vertBase;
                    for (std::uint32_t ci = 0; ci < task.subCopyCount; ++ci)
                    {
                        const WorldSubIndexCopy& sc = copies[task.subCopyOffset + ci];
                        const std::uint32_t* src = task.srcIndices + sc.srcIndexOffset;
                        std::uint32_t* dst = task.idxBase + sc.dstIndexOffset;
                        for (std::uint32_t k = 0; k < sc.indexCount; ++k)
                            dst[k] = vBase + src[k];
                    }
                }
                return;
            }

            double skinMs = 0.0;
            std::uint32_t verts = 0;
            bool executed = false;
            bool skippedPose = false;
            if (task.mode == SkinTask::Mode::BatchedSkin)
            {
                task.rig->skinToExternalBuffers(task.skinMatrix, task.localToOut, task.useCofactorNormals, task.posDst,
                    task.normDst, task.tangDst, task.expectedVerts, profFlag ? &skinMs : nullptr, &verts);
                executed = true;
            }
            else
            {
                task.rig->skinForFrame(fn, profFlag ? &skinMs : nullptr, &verts, &executed, &skippedPose);
            }
            if (profFlag)
            {
                acc.skinMs += skinMs;
                acc.verts += verts;
                if (executed)
                    ++acc.executed;
                if (skippedPose)
                    ++acc.skippedPose;
            }
        };

        const std::size_t count = pool.tasks.size();
        bool ranParallel = false;
        if (count >= 6)
        {
            pool.ensureWorkers();
            if (!pool.workers.empty())
            {
                ranParallel = true;
                {
                    std::lock_guard<std::mutex> lock(pool.mtx);
                    pool.taskCount = count;
                    pool.frameNumber = frameNumber;
                    pool.nextIndex.store(0, std::memory_order_relaxed);
                    pool.activeWorkers = pool.workers.size();
                    ++pool.generation;
                }
                pool.cvStart.notify_all();

                pool.runWorkerRange(pool.workers.size());

                {
                    std::unique_lock<std::mutex> lock(pool.mtx);
                    pool.cvDone.wait(lock, [&]() { return pool.activeWorkers == 0; });
                }
            }
        }

        if (!ranParallel)
        {
            ParallelSkinPool::WorkerAccum acc;
            for (const SkinTask& task : pool.tasks)
                pool.runner(task, frameNumber, prof, acc);
            if (prof)
            {
                auto& cur = RenderProfiler::current();
                cur.rigSkinMs += RenderProfiler::elapsedMs(wallStart);
                cur.rigVerticesSkinned += acc.verts;
                cur.rigSkinExecuted += acc.executed;
                cur.rigSkinSkippedPose += acc.skippedPose;
            }
        }
        else if (prof)
        {
            auto& cur = RenderProfiler::current();
            cur.rigSkinMs += RenderProfiler::elapsedMs(wallStart);
            for (const auto& acc : pool.accums)
            {
                cur.rigSkinExecuted += acc.executed;
                cur.rigSkinSkippedPose += acc.skippedPose;
                cur.rigVerticesSkinned += acc.verts;
            }
        }

        // Publish streaming pool slot, solo DynamicSkinDrawable bindings, and WorldSkinDrawable
        // slots ONLY after parallel workers have finished writing staging buffers.
        if (frameTag != 0)
            RigSkinStreamPool::instance().commitFrame(slotIdx, frameTag);
        for (const auto& [drw, fb] : pendingSoloBindings)
            drw->setFrameBinding(frameNumber % kSkinStreamRingCount, fb);
        for (WorldBucketPlan& plan : worldPlans)
            plan.drawable->commitWriteSlot(plan.slot, frameNumber, plan.totalBounds);
        worldMgr.publishEmptyStale(frameNumber);

        if (sWorldBatchDebug && frameNumber % 60 == 0 && !worldPlans.empty())
        {
            std::size_t mergedSkels = 0, mergedSubs = 0;
            for (const auto& p : worldPlans)
            {
                mergedSkels += p.entries.size();
                mergedSubs += p.slot->subBatches.size();
            }
            Log(Debug::Info) << "WorldSkinBatch f=" << frameNumber << " buckets=" << worldPlans.size()
                             << " mergedSkels=" << mergedSkels << " soloParts=" << activeParts.size()
                             << " mergedSubs=" << mergedSubs << " totalVertsBytes=" << totalStreamBytes
                             << " totalWorldIndices=" << totalWorldIndices;
        }

        pool.pending.clear();
    }

    void RigGeometry::cull(osg::NodeVisitor* nv)
    {
        const bool prof = RenderProfiler::enabled();
        const auto cullStart = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};
        if (prof)
            ++RenderProfiler::current().rigCullCalls;

        if (!mSkeleton)
        {
            Log(Debug::Error)
                << "Error: RigGeometry rendering with no skeleton, should have been initialized by UpdateVisitor";
            // try to recover anyway, though rendering is likely to be incorrect.
            if (!initFromParentSkeleton(nv))
                return;
        }

        const auto draw = [&](osg::Geometry& geom) {
            nv->pushOntoNodePath(&geom);
            nv->apply(geom);
            nv->popFromNodePath();
            if (mSurfaceDecals)
                mSurfaceDecals->cull(geom, *static_cast<osgUtil::CullVisitor*>(nv));
        };
        unsigned int traversalNumber = nv->getTraversalNumber();
        mLastCullTraversal = traversalNumber;
        const unsigned int poseVersion = mSkeleton->getPoseVersion();
        if (mLastFrameNumber == traversalNumber
            || (mLastFrameNumber != 0 && !mSkeleton->getActive() && mLastSkinnedPoseVersion == poseVersion))
        {
            if (prof)
            {
                if (mLastFrameNumber == traversalNumber)
                    ++RenderProfiler::current().rigSkinSkippedFrame;
                else
                    ++RenderProfiler::current().rigSkinSkippedPose;
            }
            draw(*getGeometry(mLastFrameNumber));
            if (prof)
                RenderProfiler::current().rigCullOtherMs += RenderProfiler::elapsedMs(cullStart);
            return;
        }

        mSkeleton->updateBoneMatrices(traversalNumber);

        double skinElapsed = 0.0;
        std::uint32_t vertsSkinned = 0;
        bool executed = false;
        bool skippedPose = false;
        skinForFrame(traversalNumber, prof ? &skinElapsed : nullptr, &vertsSkinned, &executed, &skippedPose);

        if (prof)
        {
            auto& cur = RenderProfiler::current();
            cur.rigSkinMs += skinElapsed;
            cur.rigVerticesSkinned += vertsSkinned;
            if (executed)
                ++cur.rigSkinExecuted;
            if (skippedPose)
                ++cur.rigSkinSkippedPose;
        }

        draw(*getGeometry(mLastFrameNumber));
        if (prof)
            RenderProfiler::current().rigCullOtherMs += std::max(0.0, RenderProfiler::elapsedMs(cullStart) - skinElapsed);
    }

    std::optional<RigGeometry::EvaluatedSkin> RigGeometry::evaluateCurrentSkin(osg::NodeVisitor* nv)
    {
        if (!mData || !mSourceGeometry || !nv)
            return std::nullopt;
        if (!mSkeleton && !initFromParentSkeleton(nv))
            return std::nullopt;
        mSkeleton->updateBoneMatricesIfDirty();

        const auto& path = nv->getNodePath();
        const osg::Matrixf xform = skinTransform(path, std::find(path.begin(), path.end(), mSkeleton));

        const auto* positionSrc = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getVertexArray());
        if (!positionSrc || positionSrc->empty())
            return std::nullopt;
        const auto* normalSrc = dynamic_cast<const osg::Vec3Array*>(mSourceGeometry->getNormalArray());
        const osg::Vec4Array* tangentSrc = mSourceTangents;

        // Pure CPU arrays constructed via iterator range — never attached to any
        // osg::Geometry or shared VertexBufferObject, so OSG's draw thread can never
        // race with GLBufferObject::compileBuffer() on mSourceGeometry's VBO.
        EvaluatedSkin out;
        out.positions = new osg::Vec3Array(positionSrc->begin(), positionSrc->end());
        if (normalSrc && normalSrc->size() == positionSrc->size())
        {
            out.normals = new osg::Vec3Array(normalSrc->begin(), normalSrc->end());
            out.normalBinding = static_cast<osg::Array::Binding>(normalSrc->getBinding());
        }
        if (tangentSrc && tangentSrc->size() == positionSrc->size())
            out.tangents = new osg::Vec4Array(tangentSrc->begin(), tangentSrc->end());

        std::vector<osg::Matrixf> boneMats(mNodes.size());
        for (std::size_t i = 0; i < mNodes.size(); ++i)
            if (mNodes[i] != nullptr)
                boneMats[i] = mData->mBones[i].mInvBindMatrix * getBoneMatrix(i);

        for (const auto& [influences, vertices] : mData->mInfluences)
        {
            osg::Matrixf resultMat(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1);
            for (const auto& [index, weight] : influences)
            {
                if (index >= mNodes.size() || mNodes[index] == nullptr)
                    continue;
                const float* boneMatPtr = boneMats[index].ptr();
                float* resultMatPtr = resultMat.ptr();
                for (int i = 0; i < 16; ++i, ++resultMatPtr, ++boneMatPtr)
                    if (i % 4 != 3)
                        *resultMatPtr += *boneMatPtr * weight;
            }
            resultMat *= xform;

            for (unsigned short vertex : vertices)
            {
                if (vertex >= out.positions->size())
                    continue;
                (*out.positions)[vertex] = resultMat.preMult((*positionSrc)[vertex]);
                if (out.normals)
                    (*out.normals)[vertex] = osg::Matrixf::transform3x3((*normalSrc)[vertex], resultMat);
                if (out.tangents)
                {
                    const osg::Vec4f& srcTangent = (*tangentSrc)[vertex];
                    osg::Vec3f transformedTangent = osg::Matrixf::transform3x3(
                        osg::Vec3f(srcTangent.x(), srcTangent.y(), srcTangent.z()), resultMat);
                    (*out.tangents)[vertex] = osg::Vec4f(transformedTangent, srcTangent.w());
                }
            }
        }
        return out;
    }

    void RigGeometry::buildSkinTransformCache(const osg::NodePath& path)
    {
        mCachedSkinChain.clear();
        mRigToSkeletonChain.clear();
        mBatchAncestorStateSets.clear();
        mCachedSkinNested = false;
        mBatchHasAncestorCullCallback = (getCullCallback() != nullptr);
        mBatchEffectiveNodeMask = getNodeMask();
        mCachedSkinPathSize = path.size();
        mCachedSkinParent = path.size() >= 2 ? path[path.size() - 2] : nullptr;
        mCachedSkinSkeletonIndex = 0;
        mCachedSkinHasSkeletonIndex = false;
        mCachedSkinValid = true;

        auto skeleton = std::find(path.begin(), path.end(), static_cast<const osg::Node*>(mSkeleton));
        if (skeleton == path.end() || skeleton + 1 == path.end())
            return;

        mCachedSkinSkeletonIndex = static_cast<std::size_t>(skeleton - path.begin());
        mCachedSkinHasSkeletonIndex = true;

        const auto begin = skeleton + 1;
        for (auto it = begin; it + 1 < path.end(); ++it)
        {
            const osg::Node* n = *it;
            if (const auto* transform = n->asTransform())
                mRigToSkeletonChain.push_back(transform);
            if (const osg::StateSet* ss = n->getStateSet())
                mBatchAncestorStateSets.push_back(ss);
            if (n->getCullCallback() != nullptr)
                mBatchHasAncestorCullCallback = true;
            mBatchEffectiveNodeMask &= n->getNodeMask();
        }

        auto root = path.end();
        if (!mData->mRootBone.empty())
            root = std::find_if(begin, path.end(), [&](const osg::Node* node) {
                return Misc::StringUtils::ciEqual(node->getName(), mData->mRootBone);
            });

        auto end = path.end() - 1;
        if (end != begin && (*(end - 1))->getName() == getName())
            --end;
        bool nested = false;
        if (root != path.end())
        {
            for (auto it = root + 1; it < end; ++it)
            {
                if ((*it)->asTransform() && std::any_of(mData->mBones.begin(), mData->mBones.end(),
                        [node = *it](const BoneInfo& bone) {
                            return Misc::StringUtils::ciEqual(node->getName(), bone.mName);
                        }))
                {
                    nested = true;
                    break;
                }
            }
            end = nested ? path.end() : root + 1;
        }
        mCachedSkinNested = nested;
        for (auto it = begin; it != end; ++it)
            if (const auto* transform = (*it)->asTransform())
                mCachedSkinChain.push_back(transform);
    }

    osg::Matrixf RigGeometry::evaluateRigToSkeletonMatrix() const
    {
        if (mRigToSkeletonChain.empty())
            return osg::Matrixf::identity();
        osg::Matrix localToSkel;
        for (const osg::Transform* transform : mRigToSkeletonChain)
        {
            const auto* matrix = transform->asMatrixTransform();
            if (!matrix || !matrix->getMatrix().isIdentity())
                transform->computeLocalToWorldMatrix(localToSkel, nullptr);
        }
        return osg::Matrixf(localToSkel);
    }

    osg::Matrixf RigGeometry::evaluateCachedSkinTransform() const
    {
        if (mCachedSkinChain.empty())
            return mCachedSkinNested ? osg::Matrixf::identity() : mData->mTransform;
        osg::Matrix inverse;
        for (const osg::Transform* transform : mCachedSkinChain)
        {
            const auto* matrix = transform->asMatrixTransform();
            if (!matrix || !matrix->getMatrix().isIdentity())
                transform->computeWorldToLocalMatrix(inverse, nullptr);
        }
        return mCachedSkinNested ? osg::Matrixf(inverse) : osg::Matrixf(inverse) * mData->mTransform;
    }

    void RigGeometry::updateBounds(osg::NodeVisitor* nv)
    {
        const bool prof = RenderProfiler::enabled();
        const auto start = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};
        if (prof)
            ++RenderProfiler::current().rigBoundsCalls;

        if (!mSkeleton)
        {
            if (!initFromParentSkeleton(nv))
                return;
        }

        const unsigned int traversalNumber = nv->getTraversalNumber();
        const unsigned int poseVersion = mSkeleton->getPoseVersion();
        const bool active = mSkeleton->getActive();
        if (!active && !mBoundsFirstFrame && mLastBoundsPoseVersion == poseVersion)
        {
            if (prof)
                RenderProfiler::current().rigUpdateBoundsMs += RenderProfiler::elapsedMs(start);
            return;
        }
        mBoundsFirstFrame = false;
        mLastBoundsPoseVersion = poseVersion;

        mSkeleton->updateBoneMatrices(traversalNumber);

        const auto& path = nv->getNodePath();
        const osg::Node* parent = path.size() >= 2 ? path[path.size() - 2] : nullptr;
        if (!mCachedSkinValid || mCachedSkinPathSize != path.size() || mCachedSkinParent != parent)
            buildSkinTransformCache(path);
        mSkinTransform = evaluateCachedSkinTransform();
        mBatchLocalToSkeleton = evaluateRigToSkeletonMatrix();
        mBatchLocalToSkeletonIsIdentity = mBatchLocalToSkeleton.isIdentity();
        // Keep effective mask fresh if a limb's NodeMask is toggled at runtime
        // using the cached skeleton index instead of scanning NodePath every frame.
        osg::Node::NodeMask mask = getNodeMask();
        if (mCachedSkinHasSkeletonIndex && mCachedSkinSkeletonIndex + 1 < path.size())
        {
            for (std::size_t pi = mCachedSkinSkeletonIndex + 1; pi + 1 < path.size(); ++pi)
                mask &= path[pi]->getNodeMask();
        }
        mBatchEffectiveNodeMask = mask;

        osg::BoundingBox box;
        const std::size_t boneCount = mData->mBones.size();
        const BoneInfo* boneInfos = mData->mBones.data();
        const Bone* const* nodes = mNodes.data();
        const bool skinIsIdentity = mSkinTransform.isIdentity();
        for (std::size_t index = 0; index < boneCount; ++index)
        {
            if (nodes[index] == nullptr)
                continue;

            osg::BoundingSpheref bs = boneInfos[index].mBoundSphere;
            if (skinIsIdentity)
                transformBoundingSphere(getBoneMatrix(index), bs);
            else
                transformBoundingSphere(getBoneMatrix(index) * mSkinTransform, bs);
            box.expandBy(bs);
        }

        // Hysteresis bounds for active skeletons: pad by 12u so tiny per-frame bone
        // motion doesn't trigger hundreds of dirtyBound() walks up Cell Root every frame.
        bool updateBox = false;
        osg::BoundingBox targetBox = box;
        if (!active)
        {
            updateBox = (box != _boundingBox);
        }
        else if (!_boundingBox.valid() || !box.valid()
            || box.xMin() < _boundingBox.xMin() || box.xMax() > _boundingBox.xMax()
            || box.yMin() < _boundingBox.yMin() || box.yMax() > _boundingBox.yMax()
            || box.zMin() < _boundingBox.zMin() || box.zMax() > _boundingBox.zMax())
        {
            if (box.valid())
            {
                constexpr float kPad = 12.f;
                targetBox.set(box.xMin() - kPad, box.yMin() - kPad, box.zMin() - kPad,
                    box.xMax() + kPad, box.yMax() + kPad, box.zMax() + kPad);
            }
            updateBox = true;
        }
        else if ((_boundingBox.xMax() - _boundingBox.xMin()) > (box.xMax() - box.xMin()) * 2.5f + 48.f
            || (_boundingBox.yMax() - _boundingBox.yMin()) > (box.yMax() - box.yMin()) * 2.5f + 48.f
            || (_boundingBox.zMax() - _boundingBox.zMin()) > (box.zMax() - box.zMin()) * 2.5f + 48.f)
        {
            constexpr float kPad = 12.f;
            targetBox.set(box.xMin() - kPad, box.yMin() - kPad, box.zMin() - kPad,
                box.xMax() + kPad, box.yMax() + kPad, box.zMax() + kPad);
            updateBox = true;
        }

        if (updateBox)
        {
            if (prof)
                ++RenderProfiler::current().rigBoundsUpdated;
            _boundingBox = targetBox;
            _boundingSphere = osg::BoundingSphere(_boundingBox);
            _boundingSphereComputed = true;
            for (unsigned int i = 0; i < getNumParents(); ++i)
                getParent(i)->dirtyBound();

            for (unsigned int i = 0; i < 2; ++i)
            {
                osg::Geometry& geom = *mGeometry[i];
                static_cast<CopyBoundingBoxCallback*>(geom.getComputeBoundingBoxCallback())->boundingBox = _boundingBox;
                static_cast<CopyBoundingSphereCallback*>(geom.getComputeBoundingSphereCallback())->boundingSphere
                    = _boundingSphere;
                geom.dirtyBound();
            }
        }

        // Queue recently-visible active rigs for parallel SIMD pre-skinning right
        // before renderingTraversals() so CullVisitor only submits ready VBOs.
        if (mSourceGeometry && mQueuedSkinFrame != traversalNumber
            && (active || mLastSkinnedPoseVersion != poseVersion)
            && mLastCullTraversal + 2 >= traversalNumber)
        {
            mQueuedSkinFrame = traversalNumber;
            skinPool().pending.push_back(this);
        }

        if (prof)
            RenderProfiler::current().rigUpdateBoundsMs += RenderProfiler::elapsedMs(start);
    }

    osg::Matrixf RigGeometry::skinTransform(
        const osg::NodePath& path, osg::NodePath::const_iterator skeleton) const
    {
        if (skeleton == path.end() || skeleton + 1 == path.end())
            return mData->mTransform;
        const auto begin = skeleton + 1;
        auto root = path.end();
        if (!mData->mRootBone.empty())
            root = std::find_if(begin, path.end(), [&](const osg::Node* node) {
                return Misc::StringUtils::ciEqual(node->getName(), mData->mRootBone);
            });

        // Usually the shape is a direct child of the skin root. Its own
        // transform is paired with NiSkinData's bind transform. When the
        // root is absent, stop before the shape's optional transform.
        auto end = path.end() - 1;
        if (end != begin && (*(end - 1))->getName() == getName())
            --end;
        bool nested = false;
        if (root != path.end())
        {
            // Some skins hang from one of the very bones that deforms
            // them (e.g. the skeleton's tail). Its animated transform is
            // already in the weighted vertices. Cancel the entire path to
            // drawable space, including that bone, exactly once.
            for (auto it = root + 1; it < end; ++it)
            {
                if ((*it)->asTransform() && std::any_of(mData->mBones.begin(), mData->mBones.end(),
                        [node = *it](const BoneInfo& bone) {
                            return Misc::StringUtils::ciEqual(node->getName(), bone.mName);
                        }))
                {
                    nested = true;
                    break;
                }
            }
            end = nested ? path.end() : root + 1;
        }
        osg::Matrix inverse;
        for (auto it = begin; it != end; ++it)
            if (const auto* transform = (*it)->asTransform())
            {
                const auto* matrix = transform->asMatrixTransform();
                if (!matrix || !matrix->getMatrix().isIdentity())
                    transform->computeWorldToLocalMatrix(inverse, nullptr);
            }
        return nested ? osg::Matrixf(inverse) : osg::Matrixf(inverse) * mData->mTransform;
    }

    void RigGeometry::setBoneInfo(std::vector<BoneInfo>&& bones)
    {
        mSkinPoses.reset();
        mLastSkinnedPoseVersion = 0;
        mLastBoundsPoseVersion = 0;
        if (!mData)
            mData = std::make_shared<InfluenceData>();

        mData->mBones = std::move(bones);
    }

    void RigGeometry::setInfluences(const std::vector<BoneWeights>& influences)
    {
        mSkinPoses.reset();
        mLastSkinnedPoseVersion = 0;
        mLastBoundsPoseVersion = 0;
        if (!mData)
            mData = std::make_shared<InfluenceData>();

        std::map<BoneWeights, VertexList> influencesToVertices;
        for (size_t i = 0; i < influences.size(); i++)
            influencesToVertices[influences[i]].emplace_back(static_cast<VertexList::value_type>(i));
        influencesToVertices.erase(BoneWeights());

        mData->mInfluences.reserve(influencesToVertices.size());
        mData->mInfluences.assign(influencesToVertices.begin(), influencesToVertices.end());
        mData->rebuildFlatInfluences(influences.size());
    }

    void RigGeometry::setTransform(osg::Matrixf&& transform)
    {
        if (!mData)
            mData = std::make_shared<InfluenceData>();
        mData->mTransform = transform;
        mSkinTransform = transform;
    }

    void RigGeometry::setRootBone(std::string_view name)
    {
        if (!mData)
            mData = std::make_shared<InfluenceData>();
        mData->mRootBone = name;
    }

    void RigGeometry::accept(osg::NodeVisitor& nv)
    {
        if (!nv.validNodeMask(*this))
            return;

        nv.pushOntoNodePath(this);

        if (nv.getVisitorType() == osg::NodeVisitor::CULL_VISITOR)
        {
            if (mBatchedStreamFrame == nv.getTraversalNumber())
            {
                mLastCullTraversal = nv.getTraversalNumber();
                nv.popFromNodePath();
                return;
            }
            // The cull visitor won't be applied to the node itself,
            // but we want to use its state to render the child geometry.
            osg::StateSet* stateset = getStateSet();
            osgUtil::CullVisitor* cv = static_cast<osgUtil::CullVisitor*>(&nv);
            if (stateset)
                cv->pushStateSet(stateset);

            cull(&nv);
            if (stateset)
                cv->popStateSet();
        }
        else if (nv.getVisitorType() == osg::NodeVisitor::UPDATE_VISITOR)
            updateBounds(&nv);
        else
            nv.apply(*this);

        nv.popFromNodePath();
    }

    void RigGeometry::accept(osg::PrimitiveFunctor& func) const
    {
        if (mStreamedView.frameTag != 0 && mSourceGeometry)
        {
            const osg::Vec3f* vertsPtr = nullptr;
            std::size_t vertCount = 0;
            std::vector<osg::Vec3f> scratch;
            if (getLastSkinnedRigLocalPositions(vertsPtr, vertCount, scratch))
            {
                func.setVertexArray(static_cast<unsigned int>(vertCount), vertsPtr);
                for (unsigned int i = 0; i < mSourceGeometry->getNumPrimitiveSets(); ++i)
                    if (const osg::PrimitiveSet* ps = mSourceGeometry->getPrimitiveSet(i))
                        ps->accept(func);
                return;
            }
        }
        getGeometry(mLastFrameNumber)->accept(func);
    }

    osg::Geometry* RigGeometry::getGeometry(unsigned int frame) const
    {
        return mGeometry[frame % 2].get();
    }

}
