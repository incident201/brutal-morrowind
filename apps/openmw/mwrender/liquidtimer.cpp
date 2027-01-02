#include "liquidtimer.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdlib>

#include <osg/Camera>
#include <osg/ContextData>
#include <osg/Drawable>
#include <osg/GLExtensions>
#include <osg/RenderInfo>
#include <osg/State>

#include <components/misc/constants.hpp>

namespace MWRender
{
    struct LiquidTimings
    {
        // A single atomic publishes the original frame, pass and elapsed ns.
        static constexpr std::uint64_t timeMask = (1u << 28) - 1;
        std::array<std::atomic_uint64_t, 128> completed{};
        std::atomic_uint cursor{};

        void record(unsigned frame, unsigned pass, std::uint64_t elapsed)
        {
            if (elapsed > timeMask)
                return;
            const auto slot = cursor.fetch_add(1, std::memory_order_relaxed) % completed.size();
            completed[slot].store((std::uint64_t(frame) << 32) | (pass << 28) | elapsed, std::memory_order_relaxed);
        }
    };

    namespace
    {
        constexpr GLenum timestamp = 0x8e28;
        constexpr GLenum resultAvailable = 0x8867;
        constexpr GLenum result = 0x8866;

        // Like water occlusion queries, these are scoped to one GL context.
        class Timers final : public osg::GraphicsObjectManager
        {
        public:
            struct Pair
            {
                GLuint start = 0, end = 0;
                unsigned frame = 0, pass = 0;
                bool pending = false;
            };
            std::weak_ptr<LiquidTimings> owner;
            std::array<Pair, 32> pairs{};
            unsigned lastFrame = 0;

            explicit Timers(unsigned id)
                : osg::GraphicsObjectManager("MWRender liquid timers", id)
            {
            }

            void flushDeletedGLObjects(double, double&) override
            {
                if (pairs.front().start && owner.expired())
                    deleteAllGLObjects();
            }
            void flushAllDeletedGLObjects() override
            {
                if (owner.expired())
                    deleteAllGLObjects();
            }
            void discardAllGLObjects() override
            {
                pairs = {};
                owner.reset();
                lastFrame = 0;
            }
            void deleteAllGLObjects() override
            {
                auto* gl = osg::GLExtensions::Get(getContextID(), false);
                if (gl && gl->glDeleteQueries)
                    for (auto& pair : pairs)
                        if (pair.start)
                        {
                            gl->glDeleteQueries(1, &pair.start);
                            gl->glDeleteQueries(1, &pair.end);
                        }
                discardAllGLObjects();
            }

            Pair* next(osg::GLExtensions& gl, unsigned frame, unsigned pass, const std::shared_ptr<LiquidTimings>& sink)
            {
                if (owner.lock() != sink)
                {
                    owner = sink;
                    for (auto& pair : pairs)
                        pair.pending = false;
                }
                if (lastFrame != frame)
                {
                    lastFrame = frame;
                    for (auto& pair : pairs)
                    {
                        if (!pair.pending || frame - pair.frame < 3)
                            continue;
                        GLuint available = 0;
                        gl.glGetQueryObjectuiv(pair.end, resultAvailable, &available);
                        if (!available)
                            continue;
                        GLuint64 begin = 0, end = 0;
                        gl.glGetQueryObjectui64v(pair.start, result, &begin);
                        gl.glGetQueryObjectui64v(pair.end, result, &end);
                        if (end >= begin)
                            sink->record(pair.frame, pair.pass, end - begin);
                        pair.pending = false;
                    }
                }
                for (auto& pair : pairs)
                {
                    if (pair.pending)
                        continue;
                    if (!pair.start)
                    {
                        gl.glGenQueries(1, &pair.start);
                        gl.glGenQueries(1, &pair.end);
                    }
                    pair.frame = frame;
                    pair.pass = pass;
                    pair.pending = true;
                    return &pair;
                }
                return nullptr; // Drop the sample instead of stalling the renderer.
            }
        };

        class DrawTimer final : public osg::Drawable::DrawCallback
        {
        public:
            DrawTimer(std::shared_ptr<LiquidTimings> out, unsigned pass)
                : mOut(std::move(out))
                , mPass(pass)
            {
            }
            void drawImplementation(osg::RenderInfo& info, const osg::Drawable* drawable) const override
            {
                auto* state = info.getState();
                auto* camera = info.getCurrentCamera();
                auto* gl = state->get<osg::GLExtensions>();
                Timers::Pair* pair = nullptr;
                if ((!camera || camera->getName() == Constants::SceneCamera) && state->getFrameStamp() && gl
                    && gl->glGenQueries && gl->glDeleteQueries && gl->glQueryCounter && gl->glGetQueryObjectuiv
                    && gl->glGetQueryObjectui64v && gl->isARBTimerQuerySupported)
                {
                    auto* timers = osg::get<Timers>(state->getContextID());
                    pair = timers->next(*gl, state->getFrameStamp()->getFrameNumber(), mPass, mOut);
                }
                if (pair)
                    gl->glQueryCounter(pair->start, timestamp);
                drawable->drawImplementation(info);
                if (pair)
                    gl->glQueryCounter(pair->end, timestamp);
            }

        private:
            std::shared_ptr<LiquidTimings> mOut;
            unsigned mPass;
        };
    }

    LiquidTimer::LiquidTimer()
    {
        if (const char* path = std::getenv("BRUTAL_LIQUID_GPU"); path && *path)
        {
            mFile.open(path, std::ios::out | std::ios::app);
            if (mFile)
            {
                if (mFile.tellp() == 0)
                    mFile << "frame,pass,gpu_ms\n";
                mTimings = std::make_shared<LiquidTimings>();
            }
        }
    }

    LiquidTimer::~LiquidTimer()
    {
        drain();
    }

    void LiquidTimer::attach(osg::Drawable& drawable, unsigned pass) const
    {
        if (mTimings)
            drawable.setDrawCallback(new DrawTimer(mTimings, pass));
    }

    void LiquidTimer::drain()
    {
        if (!mTimings)
            return;
        for (auto& sample : mTimings->completed)
            if (const auto bits = sample.exchange(0, std::memory_order_relaxed))
                mFile << (bits >> 32) << ',' << ((bits >> 28) & 15) << ',' << (bits & LiquidTimings::timeMask) * 1.e-6
                      << '\n';
    }
}
