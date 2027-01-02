#ifndef OPENMW_TESTS_SCOPEDGLCONTEXT_H
#define OPENMW_TESTS_SCOPEDGLCONTEXT_H

#ifdef __APPLE__
#include <OpenGL/OpenGL.h>

#include <stdexcept>
#endif

namespace TestingOpenMW
{
    // OSG's matrix setters and extension queries call GL even with a no-op
    // drawable. The macOS GL dispatch table needs a current context. These
    // tests do not draw pixels, so no window or framebuffer is required.
    class ScopedGLContext
    {
    public:
        ScopedGLContext(const ScopedGLContext&) = delete;
        ScopedGLContext& operator=(const ScopedGLContext&) = delete;

#ifdef __APPLE__
        ScopedGLContext()
        {
            if (CGLGetCurrentContext())
                return;

            const CGLPixelFormatAttribute attributes[] = { kCGLPFAAllowOfflineRenderers, CGLPixelFormatAttribute{} };
            CGLPixelFormatObj format = nullptr;
            GLint count = 0;
            const auto chosen = CGLChoosePixelFormat(attributes, &format, &count);
            if (chosen != kCGLNoError || !format)
                throw std::runtime_error("No OpenGL pixel format for the offscreen test context");

            const auto created = CGLCreateContext(format, nullptr, &mContext);
            CGLReleasePixelFormat(format);
            if (created != kCGLNoError)
                throw std::runtime_error(CGLErrorString(created));
            if (const auto error = CGLSetCurrentContext(mContext); error != kCGLNoError)
            {
                CGLReleaseContext(mContext);
                throw std::runtime_error(CGLErrorString(error));
            }
        }

        ~ScopedGLContext()
        {
            if (mContext)
            {
                CGLSetCurrentContext(nullptr);
                CGLReleaseContext(mContext);
            }
        }

    private:
        CGLContextObj mContext = nullptr;
#else
        ScopedGLContext() = default;
#endif
    };
}

#endif
