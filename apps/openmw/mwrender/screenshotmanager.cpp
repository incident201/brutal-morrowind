#include "screenshotmanager.hpp"

#include <atomic>
#include <condition_variable>
#include <mutex>

#include <components/stereo/multiview.hpp>
#include <components/stereo/stereomanager.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"

#include "npcanimation.hpp"
#include "postprocessor.hpp"

namespace MWRender
{

    class NotifyDrawCompletedCallback : public osg::Camera::DrawCallback
    {
    public:
        NotifyDrawCompletedCallback()
            : mArmed(false)
            , mDone(true)
            , mFrame(0)
        {
        }

        void operator()(osg::RenderInfo& renderInfo) const override
        {
            if (!mArmed.load(std::memory_order_acquire))
                return;
            std::lock_guard<std::mutex> lock(mMutex);
            if (!mArmed.load(std::memory_order_relaxed))
                return;
            if (renderInfo.getState() && renderInfo.getState()->getFrameStamp()
                && renderInfo.getState()->getFrameStamp()->getFrameNumber() >= mFrame && !mDone)
            {
                mDone = true;
                mArmed.store(false, std::memory_order_release);
                mCondition.notify_one();
            }
        }

        void waitTillDone()
        {
            std::unique_lock<std::mutex> lock(mMutex);
            mCondition.wait(lock, [this]() { return mDone; });
        }

        void reset(unsigned int frame)
        {
            std::lock_guard<std::mutex> lock(mMutex);
            mDone = false;
            mFrame = frame;
            mArmed.store(true, std::memory_order_release);
        }

        mutable std::atomic<bool> mArmed;
        mutable std::condition_variable mCondition;
        mutable std::mutex mMutex;
        mutable bool mDone;
        unsigned int mFrame;
    };

    class ReadImageFromFramebufferCallback : public osg::Drawable::DrawCallback
    {
    public:
        ReadImageFromFramebufferCallback(osg::Image* image, int width, int height)
            : mWidth(width)
            , mHeight(height)
            , mImage(image)
        {
        }
        void drawImplementation(osg::RenderInfo& renderInfo, const osg::Drawable* /*drawable*/) const override
        {
            const osg::Camera* camera = renderInfo.getCurrentCamera();
            if (!camera)
                return;
            const osg::Viewport* viewport = camera->getViewport();
            if (!viewport)
                return;

            int screenW = static_cast<int>(viewport->width());
            int screenH = static_cast<int>(viewport->height());
            if (Stereo::getStereo())
            {
                auto eyeRes = Stereo::Manager::instance().eyeResolution();
                screenW = eyeRes.x();
                screenH = eyeRes.y();
            }
            if (screenW <= 0 || screenH <= 0 || mWidth <= 0 || mHeight <= 0)
                return;
            double imageaspect = double(mWidth) / double(mHeight);
            int leftPadding = std::max(0, static_cast<int>(screenW - screenH * imageaspect) / 2);
            int topPadding = std::max(0, static_cast<int>(screenH - screenW / imageaspect) / 2);
            int width = screenW - leftPadding * 2;
            int height = screenH - topPadding * 2;
            if (width <= 0 || height <= 0)
                return;

            mImage->readPixels(leftPadding, topPadding, width, height, GL_RGB, GL_UNSIGNED_BYTE);
            mImage->scaleImage(mWidth, mHeight, 1);
        }

    private:
        int mWidth;
        int mHeight;
        osg::ref_ptr<osg::Image> mImage;
    };

    ScreenshotManager::ScreenshotManager(osgViewer::Viewer* viewer)
        : mViewer(viewer)
        , mDrawCompleteCallback(new NotifyDrawCompletedCallback)
    {
        if (mViewer && mViewer->getCamera())
            mViewer->getCamera()->addFinalDrawCallback(mDrawCompleteCallback);
    }

    ScreenshotManager::~ScreenshotManager()
    {
        if (mViewer && mViewer->getCamera() && mDrawCompleteCallback)
        {
            const bool wasRunning = mViewer->areThreadsRunning();
            if (wasRunning)
                mViewer->stopThreading();
            mViewer->getCamera()->removeFinalDrawCallback(mDrawCompleteCallback);
            if (wasRunning)
                mViewer->startThreading();
        }
    }

    void ScreenshotManager::screenshot(osg::Image* image, int w, int h)
    {
        auto world = MWBase::Environment::get().getWorld();
        osg::Camera* camera = world->getPostProcessor()->getHUDCamera();
        osg::ref_ptr<osg::Drawable> tempDrw = new osg::Drawable;
        tempDrw->setDrawCallback(new ReadImageFromFramebufferCallback(image, w, h));
        tempDrw->setCullingActive(false);
        tempDrw->getOrCreateStateSet()->setRenderBinDetails(100, "RenderBin",
            osg::StateSet::USE_RENDERBIN_DETAILS); // so its after all scene bins but before POST_RENDER gui camera
        camera->addChild(tempDrw);

        // Ref https://gitlab.com/OpenMW/openmw/-/issues/6013
        mDrawCompleteCallback->reset(mViewer->getFrameStamp()->getFrameNumber());
        mViewer->eventTraversal();
        mViewer->updateTraversal();
        // This extra traversal resets procedural hand poses. Reuse the last
        // displayed grip without stepping the pickup or releasing a throw.
        if (!world->getHeldObject().isEmpty())
            if (auto* animation = dynamic_cast<NpcAnimation*>(world->getAnimation(world->getPlayerPtr())))
                animation->reapplyHeldGripPose(*mViewer->getFrameStamp());
        mViewer->renderingTraversals();
        mDrawCompleteCallback->waitTillDone();

        // now that we've "used up" the current frame, get a fresh frame number for the next frame() following after the
        // screenshot is completed
        mViewer->advance(mViewer->getFrameStamp()->getSimulationTime());
        camera->removeChild(tempDrw);
    }
}
