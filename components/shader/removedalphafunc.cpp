#include "removedalphafunc.hpp"

#include <cassert>
#include <mutex>

#include <osg/State>

namespace Shader
{
    std::array<osg::ref_ptr<RemovedAlphaFunc>, GL_ALWAYS - GL_NEVER + 1> RemovedAlphaFunc::sInstances{};

    osg::ref_ptr<RemovedAlphaFunc> RemovedAlphaFunc::getInstance(GLenum func)
    {
        assert(func >= GL_NEVER && func <= GL_ALWAYS);
        if (func < GL_NEVER || func > GL_ALWAYS)
            return nullptr;
        static std::once_flag initFlag;
        std::call_once(initFlag, [] {
            for (GLenum f = GL_NEVER; f <= GL_ALWAYS; ++f)
                sInstances[f - GL_NEVER]
                    = new RemovedAlphaFunc(static_cast<osg::AlphaFunc::ComparisonFunction>(f), 1.0f);
        });
        return sInstances[func - GL_NEVER];
    }
}
