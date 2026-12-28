#include "glextensions.hpp"

#include <osg/GraphicsContext>

#include <mutex>
#include <set>
#include <stdexcept>

#include "batchstream.hpp"

namespace SceneUtil
{
    namespace
    {
        std::mutex sGLExtensionsMutex;
        std::set<osg::GLExtensions*> sGLExtensions;

        class GLExtensionsObserver : public osg::Observer
        {
        public:
            static GLExtensionsObserver sInstance;

            ~GLExtensionsObserver() override
            {
                std::lock_guard<std::mutex> lock(sGLExtensionsMutex);
                for (osg::GLExtensions* ptr : sGLExtensions)
                {
                    if (ptr)
                        ptr->removeObserver(this);
                }
                sGLExtensions.clear();
            }

            void objectDeleted(void* referenced) override
            {
                std::lock_guard<std::mutex> lock(sGLExtensionsMutex);
                sGLExtensions.erase(static_cast<osg::GLExtensions*>(referenced));
            }
        };

        // construct after sGLExtensionsMutex and sGLExtensions so this gets destroyed first.
        GLExtensionsObserver GLExtensionsObserver::sInstance{};
    }

    bool glExtensionsReady()
    {
        std::lock_guard<std::mutex> lock(sGLExtensionsMutex);
        return !sGLExtensions.empty();
    }

    osg::GLExtensions& getGLExtensions()
    {
        std::lock_guard<std::mutex> lock(sGLExtensionsMutex);
        if (sGLExtensions.empty())
            throw std::runtime_error(
                "GetGLExtensionsOperation was not used when the current context was created or there is no current "
                "context");
        return **sGLExtensions.begin();
    }

    GetGLExtensionsOperation::GetGLExtensionsOperation()
        : GraphicsOperation("GetGLExtensionsOperation", false)
    {
    }

    void GetGLExtensionsOperation::operator()(osg::GraphicsContext* graphicsContext)
    {
        if (!graphicsContext || !graphicsContext->getState())
            return;
        if (osg::GLExtensions* ext = graphicsContext->getState()->get<osg::GLExtensions>())
        {
            std::lock_guard<std::mutex> lock(sGLExtensionsMutex);
            auto [itr, inserted] = sGLExtensions.emplace(ext);
            if (inserted)
                (*itr)->addObserver(&GLExtensionsObserver::sInstance);
        }
        BatchStream::checkContext(*graphicsContext->getState());
    }
}
