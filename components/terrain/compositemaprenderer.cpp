#include "compositemaprenderer.hpp"

#include <osg/FrameBufferObject>
#include <osg/RenderInfo>
#include <osg/Texture2D>

#include <algorithm>

namespace Terrain
{

    CompositeMapRenderer::CompositeMapRenderer()
        : mTargetFrameRate(120)
        , mMinimumTimeAvailable(0.0025)
    {
        setSupportsDisplayList(false);
        setCullingActive(false);

        mFBO = new osg::FrameBufferObject;
    }

    CompositeMapRenderer::~CompositeMapRenderer() = default;

    void CompositeMapRenderer::releaseGLObjects(osg::State* state) const
    {
        osg::Drawable::releaseGLObjects(state);
        if (mFBO)
            mFBO->releaseGLObjects(state);
    }

    void CompositeMapRenderer::drawImplementation(osg::RenderInfo& renderInfo) const
    {
        double dt = mTimer.time_s();
        dt = std::min(dt, 0.2);
        mTimer.setStartTick();
        double targetFrameTime = 1.0 / static_cast<double>(mTargetFrameRate);
        double conservativeTimeRatio(0.75);
        double availableTime = std::max((targetFrameTime - dt) * conservativeTimeRatio, mMinimumTimeAvailable);

        std::unique_lock<std::mutex> lock(mMutex);

        if (mImmediateCompileSet.empty() && mCompileSet.empty())
            return;

        while (!mImmediateCompileSet.empty())
        {
            std::shared_ptr<CompositeMap> node = *mImmediateCompileSet.begin();
            mImmediateCompileSet.erase(node);

            lock.unlock();
            compile(*node, renderInfo);
            lock.lock();
        }

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(availableTime);
        while (!mCompileSet.empty() && std::chrono::steady_clock::now() < deadline)
        {
            std::shared_ptr<CompositeMap> node = *mCompileSet.begin();
            mCompileSet.erase(node);

            lock.unlock();
            compile(*node, renderInfo);
            lock.lock();

            if (node->mCompiled < node->mDrawables.size())
            {
                // We did not compile the map fully.
                // Place it back to queue to continue work in the next time.
                mCompileSet.insert(std::move(node));
            }
        }
        mTimer.setStartTick();
    }

    void CompositeMapRenderer::compile(CompositeMap& compositeMap, osg::RenderInfo& renderInfo) const
    {
        const auto abandonMap = [&]() {
            compositeMap.mCompiled = compositeMap.mDrawables.size();
            compositeMap.mDrawables = std::vector<osg::ref_ptr<osg::Drawable>>();
        };

        // if there are no more external references we can assume the texture is no longer required
        if (!compositeMap.mTexture || compositeMap.mTexture->referenceCount() <= 1)
        {
            abandonMap();
            return;
        }

        osg::State& state = *renderInfo.getState();
        osg::GLExtensions* ext = state.get<osg::GLExtensions>();

        if (!mFBO || !ext || !ext->isFrameBufferObjectSupported)
        {
            abandonMap();
            return;
        }

        GLint prevDrawFbo = 0;
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING_EXT, &prevDrawFbo);

        bool viewportChanged = false;
        struct FboGuard
        {
            osg::FrameBufferObject* mFbo;
            osg::GLExtensions* mExt;
            osg::State& mState;
            GLint mPrevDrawFbo;
            bool& mViewportChanged;
            ~FboGuard()
            {
                if (mViewportChanged)
                    mState.haveAppliedAttribute(osg::StateAttribute::VIEWPORT);
                if (mFbo)
                    mFbo->setAttachment(osg::Camera::COLOR_BUFFER, osg::FrameBufferAttachment());
                mExt->glBindFramebuffer(GL_DRAW_FRAMEBUFFER_EXT, static_cast<GLuint>(mPrevDrawFbo));
            }
        } fboGuard{ mFBO.get(), ext, state, prevDrawFbo, viewportChanged };

        osg::FrameBufferAttachment attach(compositeMap.mTexture);
        mFBO->setAttachment(osg::Camera::COLOR_BUFFER, attach);
        mFBO->apply(state, osg::FrameBufferObject::DRAW_FRAMEBUFFER);

        GLenum status = ext->glCheckFramebufferStatus(GL_DRAW_FRAMEBUFFER_EXT);

        if (status != GL_FRAMEBUFFER_COMPLETE_EXT)
        {
            OSG_ALWAYS << "Error attaching FBO" << std::endl;
            abandonMap();
            return;
        }

        // inform State that Texture attribute has changed due to compiling of FBO texture
        // should OSG be doing this on its own?
        state.haveAppliedTextureAttribute(state.getActiveTextureUnit(), osg::StateAttribute::TEXTURE);

        for (size_t i = compositeMap.mCompiled; i < compositeMap.mDrawables.size(); ++i)
        {
            osg::Drawable* drw = compositeMap.mDrawables[i];
            if (!drw)
            {
                ++compositeMap.mCompiled;
                continue;
            }
            osg::StateSet* stateset = drw->getStateSet();

            if (stateset)
                renderInfo.getState()->pushStateSet(stateset);

            renderInfo.getState()->apply();

            viewportChanged = true;
            glViewport(0, 0, compositeMap.mTexture->getTextureWidth(), compositeMap.mTexture->getTextureHeight());
            drw->drawImplementation(renderInfo);

            if (stateset)
                renderInfo.getState()->popStateSet();

            ++compositeMap.mCompiled;

            compositeMap.mDrawables[i] = nullptr;
        }
        if (compositeMap.mCompiled == compositeMap.mDrawables.size())
            compositeMap.mDrawables = std::vector<osg::ref_ptr<osg::Drawable>>();
    }

    void CompositeMapRenderer::setMinimumTimeAvailableForCompile(double time)
    {
        mMinimumTimeAvailable = time;
    }

    void CompositeMapRenderer::setTargetFrameRate(float framerate)
    {
        mTargetFrameRate = framerate;
    }

    void CompositeMapRenderer::addCompositeMap(const std::shared_ptr<CompositeMap>& compositeMap, bool immediate)
    {
        std::lock_guard<std::mutex> lock(mMutex);
        if (immediate)
            mImmediateCompileSet.insert(compositeMap);
        else
            mCompileSet.insert(compositeMap);
    }

    void CompositeMapRenderer::setImmediate(const std::shared_ptr<CompositeMap>& compositeMap)
    {
        std::lock_guard<std::mutex> lock(mMutex);
        CompileSet::iterator found = mCompileSet.find(compositeMap);
        if (found == mCompileSet.end())
            return;
        else
        {
            mImmediateCompileSet.insert(compositeMap);
            mCompileSet.erase(found);
        }
    }

    size_t CompositeMapRenderer::getCompileSetSize() const
    {
        std::lock_guard<std::mutex> lock(mMutex);
        return mCompileSet.size();
    }

}
