#include "water.hpp"

#include <algorithm>
#include <atomic>
#include <sstream>
#include <memory>

#include <osg/ClipNode>
#include <osg/ContextData>
#include <osg/Depth>
#include <osg/Fog>
#include <osg/FrontFace>
#include <osg/GLExtensions>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/PositionAttitudeTransform>
#include <osg/ViewportIndexed>

#include <osgUtil/CullVisitor>
#include <osgUtil/IncrementalCompileOperation>

#include <components/resource/imagemanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>

#include <components/sceneutil/batchsettings.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/fog.hpp>
#include <components/sceneutil/material.hpp>
#include <components/sceneutil/rtt.hpp>
#include <components/sceneutil/shadow.hpp>
#include <components/sceneutil/waterutil.hpp>

#include <components/misc/constants.hpp>
#include <components/stereo/stereomanager.hpp>
#include <components/terrain/heightcull.hpp>

#include <components/nifosg/controller.hpp>

#include <components/shader/shadermanager.hpp>

#include <components/esm3/loadcell.hpp>

#include <components/fallback/fallback.hpp>

#include <components/settings/values.hpp>

#include "../mwworld/cellstore.hpp"

#include "renderbin.hpp"
#include "ripples.hpp"
#include "ripplesimulation.hpp"
#include "util.hpp"
#include "vismask.hpp"

namespace MWRender
{

    // --------------------------------------------------------------------------------------------------------------------------------

    /// @brief Allows to cull and clip meshes that are below a plane. Useful for reflection camera effects.
    /// Also handles flipping of the plane when the eye point goes below it.
    /// To use, simply create the scene as subgraph of this node, then do setPlane(const osg::Plane& plane);
    class ClipCullNode : public osg::Group
    {
        class PlaneCullCallback : public SceneUtil::NodeCallback<PlaneCullCallback, osg::Node*, osgUtil::CullVisitor*>
        {
        public:
            /// @param cullPlane The culling plane (in world space).
            PlaneCullCallback(const osg::Plane* cullPlane)
                : mCullPlane(cullPlane)
            {
            }

            void operator()(osg::Node* node, osgUtil::CullVisitor* cv)
            {
                osg::Polytope::PlaneList origPlaneList
                    = cv->getProjectionCullingStack().back().getFrustum().getPlaneList();

                osg::Plane plane = *mCullPlane;
                plane.transform(*cv->getCurrentRenderStage()->getInitialViewMatrix());

                osg::Vec3d eyePoint = cv->getEyePoint();
                if (mCullPlane->intersect(osg::BoundingSphere(osg::Vec3d(0, 0, eyePoint.z()), 0)) > 0)
                    plane.flip();

                cv->getProjectionCullingStack().back().getFrustum().add(plane);

                traverse(node, cv);

                // undo
                cv->getProjectionCullingStack().back().getFrustum().set(origPlaneList);
            }

        private:
            const osg::Plane* mCullPlane;
        };

        class FlipCallback : public SceneUtil::NodeCallback<FlipCallback, osg::Node*, osgUtil::CullVisitor*>
        {
        public:
            FlipCallback(const osg::Plane* cullPlane)
                : mCullPlane(cullPlane)
            {
            }

            void operator()(osg::Node* node, osgUtil::CullVisitor* cv)
            {
                osg::Vec3d eyePoint = cv->getEyePoint();

                osg::RefMatrix* modelViewMatrix = new osg::RefMatrix(*cv->getModelViewMatrix());

                // apply the height of the plane
                // we can't apply this height in the addClipPlane() since the "flip the below graph" function would
                // otherwise flip the height as well
                modelViewMatrix->preMultTranslate(mCullPlane->getNormal() * ((*mCullPlane)[3] * -1));

                // flip the below graph if the eye point is above the plane
                if (mCullPlane->intersect(osg::BoundingSphere(osg::Vec3d(0, 0, eyePoint.z()), 0)) > 0)
                {
                    modelViewMatrix->preMultScale(osg::Vec3(1, 1, -1));
                }

                // move the plane back along its normal a little bit to prevent bleeding at the water shore
                const float fov = Settings::camera().mFieldOfView;
                constexpr double clipFudgeMin = 2.5; // minimum offset of clip plane
                constexpr double clipFudgeScale = -15000.0;
                double clipFudge
                    = std::abs(std::abs((*mCullPlane)[3]) - eyePoint.z()) * fov / clipFudgeScale - clipFudgeMin;
                modelViewMatrix->preMultTranslate(mCullPlane->getNormal() * clipFudge);

                cv->pushModelViewMatrix(modelViewMatrix, osg::Transform::RELATIVE_RF);
                traverse(node, cv);
                cv->popModelViewMatrix();
            }

        private:
            const osg::Plane* mCullPlane;
        };

    public:
        ClipCullNode()
        {
            addCullCallback(new PlaneCullCallback(&mPlane));

            mClipNodeTransform = new osg::Group;
            mClipNodeTransform->addCullCallback(new FlipCallback(&mPlane));
            osg::Group::addChild(mClipNodeTransform);

            mClipNode = new osg::ClipNode;

            mClipNodeTransform->addChild(mClipNode);
        }

        void setPlane(const osg::Plane& plane)
        {
            if (plane == mPlane)
                return;
            mPlane = plane;

            mClipNode->getClipPlaneList().clear();
            mClipNode->addClipPlane(
                new osg::ClipPlane(0, osg::Plane(mPlane.getNormal(), 0))); // mPlane.d() applied in FlipCallback
            mClipNode->setStateSetModes(*getOrCreateStateSet(), osg::StateAttribute::ON);
            mClipNode->setCullingActive(false);
        }

    private:
        osg::ref_ptr<osg::Group> mClipNodeTransform;
        osg::ref_ptr<osg::ClipNode> mClipNode;

        osg::Plane mPlane;
    };

    /// This callback on the Camera has the effect of a RELATIVE_RF_INHERIT_VIEWPOINT transform mode (which does not
    /// exist in OSG). We want to keep the View Point of the parent camera so we will not have to recreate LODs.
    class InheritViewPointCallback
        : public SceneUtil::NodeCallback<InheritViewPointCallback, osg::Node*, osgUtil::CullVisitor*>
    {
    public:
        InheritViewPointCallback() {}

        void operator()(osg::Node* node, osgUtil::CullVisitor* cv)
        {
            osg::ref_ptr<osg::RefMatrix> modelViewMatrix = new osg::RefMatrix(*cv->getModelViewMatrix());
            cv->popModelViewMatrix();
            cv->pushModelViewMatrix(modelViewMatrix, osg::Transform::ABSOLUTE_RF_INHERIT_VIEWPOINT);
            traverse(node, cv);
        }
    };

    /// Moves water mesh away from the camera slightly if the camera gets too close on the Z axis.
    /// The offset works around graphics artifacts that occurred with the GL_DEPTH_CLAMP when the camera gets extremely
    /// close to the mesh (seen on NVIDIA at least). Must be added as a Cull callback.
    class FudgeCallback : public SceneUtil::NodeCallback<FudgeCallback, osg::Node*, osgUtil::CullVisitor*>
    {
    public:
        void operator()(osg::Node* node, osgUtil::CullVisitor* cv)
        {
            const float fudge = 0.2f;
            if (std::abs(cv->getEyeLocal().z()) < fudge)
            {
                float diff = fudge - cv->getEyeLocal().z();
                osg::RefMatrix* modelViewMatrix = new osg::RefMatrix(*cv->getModelViewMatrix());

                if (cv->getEyeLocal().z() >= 0)
                    modelViewMatrix->preMultTranslate(osg::Vec3f(0, 0, -diff));
                else
                    modelViewMatrix->preMultTranslate(osg::Vec3f(0, 0, diff));

                cv->pushModelViewMatrix(modelViewMatrix, osg::Transform::RELATIVE_RF);
                traverse(node, cv);
                cv->popModelViewMatrix();
            }
            else
                traverse(node, cv);
        }
    };

    class RainSettingsUpdater : public SceneUtil::StateSetUpdater
    {
    public:
        RainSettingsUpdater() = default;

        void setRainIntensity(float rainIntensity) { mRainIntensity = rainIntensity; }

    protected:
        void setDefaults(osg::StateSet* stateset) override
        {
            osg::ref_ptr<osg::Uniform> rainIntensityUniform = new osg::Uniform("rainIntensity", 0.0f);
            stateset->addUniform(rainIntensityUniform.get());
        }

        void apply(osg::StateSet* stateset, osg::NodeVisitor* /*nv*/) override
        {
            osg::ref_ptr<osg::Uniform> rainIntensityUniform = stateset->getUniform("rainIntensity");
            if (rainIntensityUniform != nullptr)
                rainIntensityUniform->set(mRainIntensity);
        }

    private:
        float mRainIntensity{ 0.f };
    };

    struct WaterOcclusionState
    {
        std::atomic<bool> active{ false };
        std::atomic<bool> supported{ false };
        std::atomic<int> occludedStreak{ 0 };
        std::atomic<unsigned int> lastResolvedFrame{ 0 };
        std::atomic<unsigned int> resetFrame{ 0 };
        std::atomic<unsigned int> lastCullFrame{ 0 };
        std::atomic<unsigned int> lastMainWaterCullFrame{ 0 };

        void reset()
        {
            // Advance resetFrame monotonically; the draw thread owns occludedStreak
            // and resets it whenever resetFrame changes, avoiding lost-update races.
            const unsigned int target = std::max(lastCullFrame.load(std::memory_order_relaxed),
                                            lastResolvedFrame.load(std::memory_order_relaxed))
                + 1;
            unsigned int prev = resetFrame.load(std::memory_order_relaxed);
            while (prev < target && !resetFrame.compare_exchange_weak(prev, target, std::memory_order_release))
            {
            }
        }
    };

    class WaterCullTrackCallback : public osg::DrawableCullCallback
    {
    public:
        explicit WaterCullTrackCallback(std::shared_ptr<WaterOcclusionState> occlusion)
            : mOcclusion(std::move(occlusion))
        {
        }

        using osg::DrawableCullCallback::cull;

        bool cull(osg::NodeVisitor* nv, osg::Drawable* drawable, osg::RenderInfo* /*renderInfo*/) const override
        {
            auto* cv = dynamic_cast<osgUtil::CullVisitor*>(nv);
            if (!cv || !drawable || !mOcclusion)
                return false;
            const osg::Camera* camera = cv->getCurrentCamera();
            const bool isMainCamera = !camera || camera->getName() == Constants::SceneCamera;
            if (isMainCamera && !cv->isCulled(drawable->getBoundingBox()))
            {
                const unsigned int frame = cv->getFrameStamp() ? cv->getFrameStamp()->getFrameNumber() : 0;
                if (frame > 0)
                    mOcclusion->lastMainWaterCullFrame.store(frame, std::memory_order_release);
            }
            return false;
        }

    private:
        std::shared_ptr<WaterOcclusionState> mOcclusion;
    };

    class Reflection : public SceneUtil::RTTNode
    {
    public:
        Reflection(uint32_t rttSize, bool isInterior, std::shared_ptr<WaterOcclusionState> occlusion)
            : RTTNode(rttSize, rttSize, 0, false, 0, StereoAwareness::Aware, shouldAddMSAAIntermediateTarget())
            , mOcclusion(std::move(occlusion))
        {
            setInterior(isInterior);
            setDepthBufferInternalFormat(GL_DEPTH32F_STENCIL8);
            mClipCullNode = new ClipCullNode;
        }

        void setDefaults(osg::Camera* camera) override
        {
            camera->setReferenceFrame(osg::Camera::RELATIVE_RF);
            camera->setSmallFeatureCullingPixelSize(Settings::water().mSmallFeatureCullingPixelSize);
            camera->setName("ReflectionCamera");
            camera->addCullCallback(new InheritViewPointCallback);

            // Inform the shader that we're in a reflection
            camera->getOrCreateStateSet()->addUniform(new osg::Uniform("isReflection", true));

            // XXX: should really flip the FrontFace on each renderable instead of forcing clockwise.
            osg::ref_ptr<osg::FrontFace> frontFace(new osg::FrontFace);
            frontFace->setMode(osg::FrontFace::CLOCKWISE);
            camera->getOrCreateStateSet()->setAttributeAndModes(frontFace, osg::StateAttribute::ON);

            camera->addChild(mClipCullNode);
            camera->setNodeMask(Mask_RenderToTexture);

            SceneUtil::ShadowManager::instance().disableShadowsForStateSet(*camera->getOrCreateStateSet());
        }

        void apply(osg::Camera* camera) override
        {
            camera->setViewMatrix(mViewMatrix);
            camera->setCullMask(mNodeMask);
        }

        bool isRenderingNeeded(osgUtil::CullVisitor* cv) override
        {
            const auto& batchSettings = SceneUtil::BatchSettings::get();
            if (!batchSettings.waterReflectionCull)
                return true;

            const unsigned int frame = cv && cv->getFrameStamp() ? cv->getFrameStamp()->getFrameNumber() : 0;
            if (mOcclusion && frame > 0)
                mOcclusion->lastCullFrame.store(frame, std::memory_order_relaxed);

            if (mWaterCulling != nullptr && !mWaterCulling->isVisible())
                return false;

            if (!batchSettings.waterOcclusionQuery || !cv || !mOcclusion
                || !mOcclusion->supported.load(std::memory_order_acquire) || Stereo::getStereo())
            {
                mHasRenderedOnce = true;
                return true;
            }

            const osg::RefMatrix* mvPtr = cv->getModelViewMatrix();
            if (!mvPtr)
            {
                mHasRenderedOnce = true;
                return true;
            }
            const osg::Vec3d eye = cv->getEyePoint();
            const osg::Matrixd& mv = *mvPtr;
            osg::Vec3d look(-mv(0, 2), -mv(1, 2), -mv(2, 2));
            look.normalize();

            bool cameraChanged = false;
            if (mHasPrevCamera)
            {
                if ((eye - mPrevEye).length2() > 128.0 * 128.0 || (look * mPrevLook) < 0.992)
                    cameraChanged = true;
            }
            mPrevEye = eye;
            mPrevLook = look;
            mHasPrevCamera = true;

            if (eye.z() <= static_cast<double>(mWaterLevel) + 16.0 || cameraChanged)
            {
                unsigned int prev = mOcclusion->resetFrame.load(std::memory_order_relaxed);
                while (prev < frame
                    && !mOcclusion->resetFrame.compare_exchange_weak(prev, frame, std::memory_order_release))
                {
                }
                mHasRenderedOnce = true;
                return true;
            }

            // If mWaterGeom was frustum-culled out of the main camera (e.g. looking straight up
            // at the sky or away from interior water), DepthClampCallback does not run and GPU
            // occlusion queries stop advancing. Skip the Reflection RTT instead of failing open
            // after 6 frames (cameraChanged above still fails open conservatively on motion).
            const unsigned int lastWaterCull = mOcclusion->lastMainWaterCullFrame.load(std::memory_order_acquire);
            if (mHasRenderedOnce && frame > 1
                && (lastWaterCull == 0 || (frame > lastWaterCull && (frame - lastWaterCull) > 1)))
                return false;

            const unsigned int resolved = mOcclusion->lastResolvedFrame.load(std::memory_order_acquire);
            const unsigned int resetFrame = mOcclusion->resetFrame.load(std::memory_order_acquire);
            const int streak = mOcclusion->occludedStreak.load(std::memory_order_acquire);
            if (!mHasRenderedOnce || resolved == 0 || resolved < resetFrame || frame < resolved
                || (frame - resolved) > 6 || streak < 2)
            {
                mHasRenderedOnce = true;
                return true;
            }

            return false;
        }

        void setWaterCulling(Terrain::HeightCullCallback* waterCulling) { mWaterCulling = waterCulling; }

        void setInterior(bool isInterior)
        {
            mInterior = isInterior;
            mNodeMask = calcNodeMask();
        }

        void setWaterLevel(float waterLevel)
        {
            mWaterLevel = waterLevel;
            mViewMatrix = osg::Matrix::scale(1, 1, -1) * osg::Matrix::translate(0, 0, 2 * waterLevel);
            mClipCullNode->setPlane(osg::Plane(osg::Vec3d(0, 0, 1), osg::Vec3d(0, 0, waterLevel)));
        }

        void setScene(osg::Node* scene)
        {
            if (mScene)
                mClipCullNode->removeChild(mScene);
            mScene = scene;
            mClipCullNode->addChild(scene);
        }

        void showWorld(bool show)
        {
            if (show)
                mNodeMask = calcNodeMask();
            else
                mNodeMask = calcNodeMask() & ~sToggleWorldMask;
        }

    private:
        unsigned int calcNodeMask()
        {
            int reflectionDetail = Settings::water().mReflectionDetail;
            reflectionDetail = std::clamp(reflectionDetail, mInterior ? 2 : 0, 5);
            unsigned int extraMask = 0;
            if (reflectionDetail >= 1)
                extraMask |= Mask_Terrain;
            if (reflectionDetail >= 2)
                extraMask |= Mask_Static;
            if (reflectionDetail >= 3)
                extraMask |= Mask_Effect | Mask_ParticleSystem | Mask_Object;
            if (reflectionDetail >= 4)
                extraMask |= Mask_Player | Mask_Actor;
            if (reflectionDetail >= 5)
                extraMask |= Mask_Groundcover;
            return Mask_Scene | Mask_Sky | Mask_Lighting | extraMask;
        }

        osg::ref_ptr<ClipCullNode> mClipCullNode;
        osg::ref_ptr<osg::Node> mScene;
        osg::ref_ptr<Terrain::HeightCullCallback> mWaterCulling;
        std::shared_ptr<WaterOcclusionState> mOcclusion;
        osg::Node::NodeMask mNodeMask;
        osg::Matrix mViewMatrix{ osg::Matrix::identity() };
        float mWaterLevel{ 0.f };
        bool mInterior;
        bool mHasRenderedOnce{ false };
        bool mHasPrevCamera{ false };
        osg::Vec3d mPrevEye;
        osg::Vec3d mPrevLook;
    };

    namespace
    {
        void updateOcclusionState(
            const std::shared_ptr<WaterOcclusionState>& occlusion, bool enabled, bool toggled, bool showWorld)
        {
            if (!occlusion)
                return;
            occlusion->active.store(
                SceneUtil::BatchSettings::get().waterOcclusionQuery && Settings::water().mShader && enabled && toggled
                    && showWorld,
                std::memory_order_release);
            occlusion->reset();
        }

        class WaterOcclusionQueries final : public osg::GraphicsObjectManager
        {
        public:
            static constexpr int kRingSize = 4;

            std::weak_ptr<WaterOcclusionState> owner;
            bool depthClampSupported = false;
            GLuint ids[kRingSize]{};
            unsigned int frames[kRingSize]{};
            bool inFlight[kRingSize]{};
            int next = 0;
            int streak = 0;
            unsigned int lastResetFrame = 0;
            GLenum target = 0;
            bool initialized = false;

            explicit WaterOcclusionQueries(unsigned int context)
                : osg::GraphicsObjectManager("MWRender water occlusion queries", context)
                , depthClampSupported(osg::isGLExtensionOrVersionSupported(context, "GL_ARB_depth_clamp", 3.3f))
            {
            }

            void flushDeletedGLObjects(double, double&) override {}
            void flushAllDeletedGLObjects() override {}
            void discardAllGLObjects() override
            {
                for (int i = 0; i < kRingSize; ++i)
                {
                    ids[i] = 0;
                    frames[i] = 0;
                    inFlight[i] = false;
                }
                next = 0;
                streak = 0;
                lastResetFrame = 0;
                target = 0;
                initialized = false;
                owner.reset();
            }
            void deleteAllGLObjects() override
            {
                auto* gl = osg::GLExtensions::Get(getContextID(), false);
                if (gl && gl->glDeleteQueries && target != 0)
                    gl->glDeleteQueries(kRingSize, ids);
                discardAllGLObjects();
            }
        };
    }

    /// DepthClampCallback enables GL_DEPTH_CLAMP for the current draw, if supported,
    /// and runs a non-blocking GPU occlusion query on the main scene camera so
    /// completely occluded city water can skip its Reflection RTT pass.
    class DepthClampCallback : public osg::Drawable::DrawCallback
    {
    public:
        explicit DepthClampCallback(std::shared_ptr<WaterOcclusionState> occlusion)
            : mOcclusion(std::move(occlusion))
        {
        }

        void drawImplementation(osg::RenderInfo& renderInfo, const osg::Drawable* drawable) const override
        {
            osg::State* state = renderInfo.getState();
            const unsigned int contextID = state->getContextID();
            auto& ctx = *osg::get<WaterOcclusionQueries>(contextID);
            const bool depthClampSupported = ctx.depthClampSupported;

            if (depthClampSupported)
                glEnable(GL_DEPTH_CLAMP);

            const osg::Camera* camera = renderInfo.getCurrentCamera();
            const bool isMainCamera = !camera || camera->getName() == Constants::SceneCamera;
            const bool trackOcclusion = SceneUtil::BatchSettings::get().waterOcclusionQuery
                && mOcclusion && mOcclusion->active.load(std::memory_order_relaxed)
                && !Stereo::getStereo() && isMainCamera && state->getFrameStamp();
            osg::GLExtensions* ext = trackOcclusion ? state->get<osg::GLExtensions>() : nullptr;
            GLuint activeQuery = 0;
            GLenum activeTarget = 0;
            if (trackOcclusion && ext && ext->glGenQueries && ext->glDeleteQueries && ext->glBeginQuery
                && ext->glEndQuery && ext->glGetQueryObjectuiv)
            {
                constexpr GLenum kAnySamplesPassed = 0x8C2F; // GL_ANY_SAMPLES_PASSED
                constexpr GLenum kSamplesPassed = 0x8914; // GL_SAMPLES_PASSED
                constexpr GLenum kQueryResult = 0x8866; // GL_QUERY_RESULT
                constexpr GLenum kQueryResultAvailable = 0x8867; // GL_QUERY_RESULT_AVAILABLE
                constexpr int kRingSize = WaterOcclusionQueries::kRingSize;
                if (ctx.owner.lock() != mOcclusion)
                {
                    // Query IDs belong to the context. Pending results belong to the old water plane.
                    ctx.owner = mOcclusion;
                    std::fill_n(ctx.inFlight, kRingSize, false);
                    ctx.next = ctx.streak = 0;
                    ctx.lastResetFrame = 0;
                    mOcclusion->occludedStreak.store(0, std::memory_order_release);
                }
                if (!ctx.initialized)
                {
                    ctx.initialized = true;
                    if (osg::isGLExtensionOrVersionSupported(contextID, "GL_ARB_occlusion_query2", 3.3f))
                        ctx.target = kAnySamplesPassed;
                    else if (ext->isARBOcclusionQuerySupported)
                        ctx.target = kSamplesPassed;
                    if (ctx.target != 0)
                    {
                        ext->glGenQueries(kRingSize, ctx.ids);
                        if (std::none_of(ctx.ids, ctx.ids + kRingSize, [](GLuint id) { return id != 0; }))
                            ctx.target = 0;
                    }
                }
                if (ctx.target != 0)
                {
                    if (!mOcclusion->supported.load(std::memory_order_relaxed))
                        mOcclusion->supported.store(true, std::memory_order_release);
                    const unsigned int frame = state->getFrameStamp()->getFrameNumber();
                    const unsigned int resetFrame = mOcclusion->resetFrame.load(std::memory_order_acquire);
                    if (resetFrame != ctx.lastResetFrame)
                    {
                        ctx.streak = 0;
                        ctx.lastResetFrame = resetFrame;
                    }
                    // Poll completed queries non-blockingly in oldest-first order.
                    for (int offset = 0; offset < kRingSize; ++offset)
                    {
                        const int slot = (ctx.next + offset) % kRingSize;
                        if (!ctx.inFlight[slot] || ctx.frames[slot] == frame)
                            continue;
                        GLuint available = 0;
                        ext->glGetQueryObjectuiv(ctx.ids[slot], kQueryResultAvailable, &available);
                        if (!available)
                            continue;
                        GLuint passed = 1;
                        ext->glGetQueryObjectuiv(ctx.ids[slot], kQueryResult, &passed);
                        const unsigned int qFrame = ctx.frames[slot];
                        ctx.inFlight[slot] = false;
                        if (qFrame >= mOcclusion->lastResolvedFrame.load(std::memory_order_relaxed))
                        {
                            if (passed != 0 || qFrame < resetFrame)
                                ctx.streak = 0;
                            else
                                ctx.streak = std::min(ctx.streak + 1, 64);
                            mOcclusion->occludedStreak.store(ctx.streak, std::memory_order_release);
                            mOcclusion->lastResolvedFrame.store(qFrame, std::memory_order_release);
                        }
                    }

                    // Claim a free slot for this frame; never block if the ring is full.
                    for (int i = 0; i < kRingSize; ++i)
                    {
                        const int slot = (ctx.next + i) % kRingSize;
                        if (!ctx.inFlight[slot] && ctx.ids[slot] != 0)
                        {
                            activeQuery = ctx.ids[slot];
                            activeTarget = ctx.target;
                            ctx.inFlight[slot] = true;
                            ctx.frames[slot] = frame;
                            ctx.next = (slot + 1) % kRingSize;
                            break;
                        }
                    }
                }
            }

            if (activeQuery != 0)
            {
                ext->glBeginQuery(activeTarget, activeQuery);
                drawable->drawImplementation(renderInfo);
                ext->glEndQuery(activeTarget);
            }
            else
                drawable->drawImplementation(renderInfo);

            // restore default
            if (depthClampSupported)
                glDisable(GL_DEPTH_CLAMP);
        }

    private:
        std::shared_ptr<WaterOcclusionState> mOcclusion;
    };

    Water::Water(osg::Group* parent, osg::Group* sceneRoot, Resource::ResourceSystem* resourceSystem,
        osgUtil::IncrementalCompileOperation* ico)
        : mRainSettingsUpdater(nullptr)
        , mParent(parent)
        , mSceneRoot(sceneRoot)
        , mResourceSystem(resourceSystem)
        , mEnabled(true)
        , mToggled(true)
        , mTop(0)
        , mInterior(false)
        , mShowWorld(true)
        , mCullCallback(nullptr)
        , mShaderWaterStateSetUpdater(nullptr)
        , mOcclusion(SceneUtil::BatchSettings::get().waterOcclusionQuery
                  ? std::make_shared<WaterOcclusionState>()
                  : nullptr)
    {
        mSimulation = std::make_unique<RippleSimulation>(mSceneRoot, resourceSystem);

        mWaterGeom = SceneUtil::createWaterGeometry(Constants::CellSizeInUnits * 150, 40, 900);
        mWaterGeom->setUseDisplayList(false);
        mWaterGeom->setUseVertexBufferObjects(true);
        mWaterGeom->setDrawCallback(new DepthClampCallback(mOcclusion));
        mWaterGeom->setNodeMask(Mask_Water);
        mWaterGeom->setDataVariance(osg::Object::STATIC);
        mWaterGeom->setName("Water Geometry");

        mWaterNode = new osg::PositionAttitudeTransform;
        mWaterNode->setName("Water Root");
        mWaterNode->addChild(mWaterGeom);
        mWaterNode->addCullCallback(new FudgeCallback);

        // simple water fallback for the local map
        osg::ref_ptr<osg::Geometry> geom2(osg::clone(mWaterGeom.get(), osg::CopyOp::DEEP_COPY_NODES));
        geom2->setDrawCallback(new DepthClampCallback(nullptr));
        createSimpleWaterStateSet(geom2, Fallback::Map::getFloat("Water_Map_Alpha"));
        geom2->setNodeMask(Mask_SimpleWater);
        geom2->setName("Simple Water Geometry");
        mWaterNode->addChild(geom2);

        if (mOcclusion)
            mWaterGeom->setCullCallback(new WaterCullTrackCallback(mOcclusion));

        mSceneRoot->addChild(mWaterNode);

        setHeight(mTop);

        updateWaterMaterial();

        if (ico)
            ico->add(mWaterNode);
    }

    void Water::setCullCallback(Terrain::HeightCullCallback* callback)
    {
        if (mCullCallback)
            mWaterNode->removeCullCallback(mCullCallback);

        mCullCallback = callback;

        if (callback)
            mWaterNode->addCullCallback(callback);
        if (mReflection)
            mReflection->setWaterCulling(callback);
        updateOcclusionState(mOcclusion, mEnabled, mToggled, mShowWorld);
    }

    void Water::updateWaterMaterial()
    {
        if (mShaderWaterStateSetUpdater)
        {
            mWaterNode->removeCullCallback(mShaderWaterStateSetUpdater);
            mShaderWaterStateSetUpdater = nullptr;
        }
        if (mReflection)
        {
            mParent->removeChild(mReflection);
            mReflection = nullptr;
        }
        if (mRipples)
        {
            mParent->removeChild(mRipples);
            mRipples = nullptr;
            mSimulation->setRipples(nullptr);
        }

        mWaterNode->setStateSet(nullptr);
        mWaterGeom->setStateSet(nullptr);
        mWaterGeom->setUpdateCallback(nullptr);

        updateOcclusionState(mOcclusion, mEnabled, mToggled, mShowWorld);

        if (Settings::water().mShader)
        {
            const unsigned int rttSize = Settings::water().mRttSize;

            mReflection = new Reflection(rttSize, mInterior, mOcclusion);
            mReflection->setWaterLevel(mTop);
            mReflection->setScene(mSceneRoot);
            mReflection->setWaterCulling(mCullCallback);
            mParent->addChild(mReflection);

            mRipples = new Ripples(mResourceSystem);
            mSimulation->setRipples(mRipples);
            mParent->addChild(mRipples);

            showWorld(mShowWorld);

            createShaderWaterStateSet(mWaterNode);
        }
        else
            createSimpleWaterStateSet(mWaterGeom, Fallback::Map::getFloat("Water_World_Alpha"));

        mResourceSystem->getSceneManager()->setUpNormalsRTForStateSet(mWaterGeom->getOrCreateStateSet(), true);

        updateVisible();
    }

    osg::Vec3d Water::getPosition() const
    {
        return mWaterNode->getPosition();
    }

    osg::Drawable* Water::getDrawable() const
    {
        return mWaterGeom;
    }

    void Water::createSimpleWaterStateSet(osg::Node* node, float alpha)
    {
        osg::ref_ptr<osg::StateSet> stateset
            = SceneUtil::createSimpleWaterStateSet(alpha, MWRender::RenderBin_DepthSorted);

        node->setStateSet(stateset);
        node->setUpdateCallback(nullptr);
        mRainSettingsUpdater = nullptr;

        // Add animated textures
        std::vector<osg::ref_ptr<osg::Texture2D>> textures;
        const int frameCount = std::clamp(Fallback::Map::getInt("Water_SurfaceFrameCount"), 0, 320);
        std::string_view texture = Fallback::Map::getString("Water_SurfaceTexture");
        for (int i = 0; i < frameCount; ++i)
        {
            std::ostringstream texname;
            texname << "textures/water/" << texture << std::setw(2) << std::setfill('0') << i << ".dds";
            const VFS::Path::Normalized path(texname.str());
            osg::ref_ptr<osg::Texture2D> tex(new osg::Texture2D(mResourceSystem->getImageManager()->getImage(path)));
            tex->setWrap(osg::Texture::WRAP_S, osg::Texture::REPEAT);
            tex->setWrap(osg::Texture::WRAP_T, osg::Texture::REPEAT);
            mResourceSystem->getSceneManager()->applyFilterSettings(tex);
            textures.push_back(tex);
        }

        if (textures.empty())
            return;

        float fps = Fallback::Map::getFloat("Water_SurfaceFPS");

        osg::ref_ptr<NifOsg::FlipController> controller(new NifOsg::FlipController(0, 1.f / fps, textures));
        controller->setSource(std::make_shared<SceneUtil::FrameTimeSource>());
        node->setUpdateCallback(controller);

        stateset->setTextureAttribute(0, textures[0], osg::StateAttribute::ON);

        // use a shader to render the simple water, ensuring that fog is applied per pixel as required.
        // this could be removed if a more detailed water mesh, using some sort of paging solution, is implemented.
        Resource::SceneManager* sceneManager = mResourceSystem->getSceneManager();
        sceneManager->recreateShaders(node);
    }

    class ShaderWaterStateSetUpdater : public SceneUtil::StateSetUpdater
    {
    public:
        ShaderWaterStateSetUpdater(Water* water, Resource::ResourceSystem* resourceSystem, Reflection* reflection,
            Ripples* ripples, osg::ref_ptr<osg::Program> program, osg::ref_ptr<osg::Texture2D> normalMap)
            : mWater(water)
            , mReflection(reflection)
            , mRipples(ripples)
            , mProgram(std::move(program))
            , mNormalMap(std::move(normalMap))
            , mResourceSystem(resourceSystem)
            , mOpaqueDepthTextureUnit(resourceSystem->getSceneManager()->getShaderManager().reserveGlobalTextureUnits(
                  Shader::ShaderManager::Slot::OpaqueDepthTexture))
            , mOpaqueColorTextureUnit(resourceSystem->getSceneManager()->getShaderManager().reserveGlobalTextureUnits(
                  Shader::ShaderManager::Slot::OpaqueColorTexture))
        {
        }

        void setDefaults(osg::StateSet* stateset) override
        {
            stateset->addUniform(new osg::Uniform("normalMap", 0));
            stateset->setTextureAttribute(0, mNormalMap, osg::StateAttribute::ON);
            stateset->setMode(GL_CULL_FACE, osg::StateAttribute::OFF);
            stateset->setAttributeAndModes(mProgram, osg::StateAttribute::ON);

            stateset->addUniform(new osg::Uniform("reflectionMap", 1));
            stateset->addUniform(new osg::Uniform("opaqueColorTex", mOpaqueColorTextureUnit));
            stateset->addUniform(new osg::Uniform("opaqueDepthTex", mOpaqueDepthTextureUnit));
            stateset->setMode(GL_BLEND, osg::StateAttribute::ON);
            stateset->addUniform(new osg::Uniform("waterSurface", true));
            stateset->setRenderBinDetails(MWRender::RenderBin_DepthSorted, "DepthSortedBin");
            // LESS keeps water clamped to the far plane from drawing over the sky.
            osg::ref_ptr<osg::Depth> depth = new SceneUtil::AutoDepth(osg::Depth::LESS);
            depth->setWriteMask(false);
            stateset->setAttributeAndModes(depth, osg::StateAttribute::ON);

            if (mRipples)
            {
                stateset->addUniform(new osg::Uniform("rippleMap", 4));
            }
            stateset->addUniform(new osg::Uniform("nodePosition", osg::Vec3f(mWater->getPosition())));
        }

        void apply(osg::StateSet* stateset, osg::NodeVisitor* nv) override
        {
            osgUtil::CullVisitor* cv = static_cast<osgUtil::CullVisitor*>(nv);
            stateset->setTextureAttribute(1, mReflection->getColorTexture(cv), osg::StateAttribute::ON);
            stateset->setTextureAttribute(mOpaqueColorTextureUnit,
                mResourceSystem->getSceneManager()->getOpaqueColorTex(cv->getTraversalNumber()),
                osg::StateAttribute::ON);
            stateset->setTextureAttribute(mOpaqueDepthTextureUnit,
                mResourceSystem->getSceneManager()->getOpaqueDepthTex(cv->getTraversalNumber()),
                osg::StateAttribute::ON);

            if (mRipples)
            {
                stateset->setTextureAttribute(4, mRipples->getColorTexture(), osg::StateAttribute::ON);
            }
            stateset->getUniform("nodePosition")->set(osg::Vec3f(mWater->getPosition()));
        }

    private:
        Water* mWater;
        Reflection* mReflection;
        Ripples* mRipples;
        osg::ref_ptr<osg::Program> mProgram;
        osg::ref_ptr<osg::Texture2D> mNormalMap;
        Resource::ResourceSystem* mResourceSystem;
        int mOpaqueDepthTextureUnit;
        int mOpaqueColorTextureUnit;
    };

    void Water::createShaderWaterStateSet(osg::Node* node)
    {
        // use a define map to conditionally compile the shader
        std::map<std::string, std::string> defineMap;
        const int rippleDetail = Settings::water().mRainRippleDetail;
        defineMap["waterRefraction"] = std::string(Settings::water().mRefraction ? "1" : "0");
        defineMap["rainRippleDetail"] = std::to_string(rippleDetail);
        defineMap["rippleMapWorldScale"] = std::to_string(RipplesSurface::sWorldScaleFactor);
        defineMap["rippleMapSize"] = std::to_string(RipplesSurface::sRTTSize) + ".0";
        defineMap["sunlightScattering"] = Settings::water().mSunlightScattering ? "1" : "0";
        defineMap["wobblyShores"] = Settings::water().mWobblyShores ? "1" : "0";

        Stereo::shaderStereoDefines(defineMap);

        Shader::ShaderManager& shaderMgr = mResourceSystem->getSceneManager()->getShaderManager();
        osg::ref_ptr<osg::Program> program = shaderMgr.getProgram("water", defineMap);

        constexpr VFS::Path::NormalizedView waterImage("textures/omw/water_nm.png");
        osg::ref_ptr<osg::Texture2D> normalMap(
            new osg::Texture2D(mResourceSystem->getImageManager()->getImage(waterImage)));
        normalMap->setWrap(osg::Texture::WRAP_S, osg::Texture::REPEAT);
        normalMap->setWrap(osg::Texture::WRAP_T, osg::Texture::REPEAT);
        mResourceSystem->getSceneManager()->applyFilterSettings(normalMap);

        mRainSettingsUpdater = new RainSettingsUpdater();
        node->setUpdateCallback(mRainSettingsUpdater);

        mShaderWaterStateSetUpdater = new ShaderWaterStateSetUpdater(
            this, mResourceSystem, mReflection, mRipples, std::move(program), std::move(normalMap));
        node->addCullCallback(mShaderWaterStateSetUpdater);
    }

    void Water::processChangedSettings(const Settings::CategorySettingVector& settings)
    {
        updateWaterMaterial();
    }

    Water::~Water()
    {
        if (mSceneRoot)
            mSceneRoot->removeChild(mWaterNode);

        if (mReflection)
        {
            mParent->removeChild(mReflection);
            mReflection = nullptr;
        }
        if (mRipples)
        {
            mParent->removeChild(mRipples);
            mRipples = nullptr;
            mSimulation->setRipples(nullptr);
        }
    }

    void Water::listAssetsToPreload(std::vector<VFS::Path::Normalized>& textures)
    {
        const int frameCount = std::clamp(Fallback::Map::getInt("Water_SurfaceFrameCount"), 0, 320);
        std::string_view texture = Fallback::Map::getString("Water_SurfaceTexture");
        for (int i = 0; i < frameCount; ++i)
        {
            std::ostringstream texname;
            texname << "textures/water/" << texture << std::setw(2) << std::setfill('0') << i << ".dds";
            textures.emplace_back(texname.str());
        }
    }

    void Water::setEnabled(bool enabled)
    {
        mEnabled = enabled;
        updateVisible();
    }

    void Water::changeCell(const MWWorld::CellStore* store)
    {
        bool isInterior = !store->getCell()->isExterior();
        bool wasInterior = mInterior;
        if (!isInterior)
        {
            mWaterNode->setPosition(
                getSceneNodeCoordinates(store->getCell()->getGridX(), store->getCell()->getGridY()));
            mInterior = false;
        }
        else
        {
            mWaterNode->setPosition(osg::Vec3f(0, 0, mTop));
            mInterior = true;
        }
        if (mInterior != wasInterior && mReflection)
            mReflection->setInterior(mInterior);
        updateOcclusionState(mOcclusion, mEnabled, mToggled, mShowWorld);
    }

    void Water::setHeight(const float height)
    {
        mTop = height;

        mSimulation->setWaterHeight(height);

        osg::Vec3f pos = mWaterNode->getPosition();
        pos.z() = height;
        mWaterNode->setPosition(pos);

        if (mReflection)
            mReflection->setWaterLevel(mTop);
        updateOcclusionState(mOcclusion, mEnabled, mToggled, mShowWorld);
    }

    void Water::setRainIntensity(float rainIntensity)
    {
        if (mRainSettingsUpdater)
            mRainSettingsUpdater->setRainIntensity(rainIntensity);
    }

    void Water::update(float dt, bool paused)
    {
        if (!paused)
        {
            mSimulation->update(dt);
        }

        if (mRipples)
        {
            mRipples->setPaused(paused);
        }
    }

    void Water::updateVisible()
    {
        bool visible = mEnabled && mToggled;
        mWaterNode->setNodeMask(visible ? ~0u : 0u);
        if (mReflection)
            mReflection->setNodeMask(visible ? Mask_RenderToTexture : 0u);
        if (mRipples)
            mRipples->setNodeMask(visible ? Mask_RenderToTexture : 0u);
        updateOcclusionState(mOcclusion, mEnabled, mToggled, mShowWorld);
    }

    bool Water::toggle()
    {
        mToggled = !mToggled;
        updateVisible();
        return mToggled;
    }

    bool Water::isUnderwater(const osg::Vec3f& pos) const
    {
        return pos.z() < mTop && mToggled && mEnabled;
    }

    osg::Vec3f Water::getSceneNodeCoordinates(int gridX, int gridY)
    {
        return osg::Vec3f(static_cast<float>(gridX * Constants::CellSizeInUnits + (Constants::CellSizeInUnits / 2)),
            static_cast<float>(gridY * Constants::CellSizeInUnits + (Constants::CellSizeInUnits / 2)), mTop);
    }

    void Water::addEmitter(const MWWorld::Ptr& ptr, float scale, float force)
    {
        mSimulation->addEmitter(ptr, scale, force);
    }

    void Water::removeEmitter(const MWWorld::Ptr& ptr)
    {
        mSimulation->removeEmitter(ptr);
    }

    void Water::updateEmitterPtr(const MWWorld::Ptr& old, const MWWorld::Ptr& ptr)
    {
        mSimulation->updateEmitterPtr(old, ptr);
    }

    bool Water::emitRipple(const osg::Vec3f& pos, float radius)
    {
        return mSimulation->emitRipple(pos, radius);
    }

    void Water::removeCell(const MWWorld::CellStore* store)
    {
        mSimulation->removeCell(store);
    }

    void Water::clearRipples()
    {
        mSimulation->clear();
        if (mRipples)
            mRipples->clear();
    }

    void Water::showWorld(bool show)
    {
        mShowWorld = show;
        if (mReflection)
            mReflection->showWorld(show);
        updateOcclusionState(mOcclusion, mEnabled, mToggled, mShowWorld);
    }

}
