#include "renderingmanager.hpp"
#include "brutalblood.hpp"
#include "liquidsystem.hpp"
#include "swordsegmentintersector.hpp"
#include "weaponsweepdebug.hpp"

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <set>
#include <sstream>

#include <osg/ClipControl>
#include <osg/ComputeBoundsVisitor>
#include <osg/Group>
#include <osg/Light>
#include <osg/Material>
#include <osg/NodeCallback>
#include <osg/Texture>
#include <osg/observer_ptr>
#include <osg/Image>
#include <osg/Matrix>
#include <osg/UserDataContainer>

#include <osgDB/Registry>

#include <osgUtil/LineSegmentIntersector>
#include <osgUtil/PolytopeIntersector>
#include <osg/TriangleIndexFunctor>

#include <osgViewer/Viewer>

#include <components/nifosg/nifloader.hpp>

#include <components/debug/debuglog.hpp>

#include <components/stereo/multiview.hpp>
#include <components/stereo/stereomanager.hpp>

#include <components/resource/imagemanager.hpp>
#include <components/resource/keyframemanager.hpp>
#include <components/resource/resourcesystem.hpp>

#include <components/shader/removedalphafunc.hpp>
#include <components/shader/shadermanager.hpp>

#include <components/settings/values.hpp>

#include <components/sceneutil/cullsafeboundsvisitor.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/material.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/renderprofiler.hpp>
#include <components/sceneutil/rtt.hpp>
#include <components/sceneutil/shadow.hpp>
#include <components/sceneutil/stateupdater.hpp>
#include <components/sceneutil/texmat.hpp>
#include <components/sceneutil/userdata.hpp>
#include <components/sceneutil/visitor.hpp>
#include <components/sceneutil/workqueue.hpp>
#include <components/sceneutil/writescene.hpp>

#include <components/misc/constants.hpp>

#include <components/terrain/quadtreeworld.hpp>
#include <components/terrain/terraingrid.hpp>

#include <components/esm3/loadcell.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/esm4/loadcell.hpp>

#include <components/debug/debugdraw.hpp>
#include <components/detournavigator/navigator.hpp>
#include <components/detournavigator/navmeshcacheitem.hpp>

#include "../mwworld/cellstore.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/groundcoverstore.hpp"
#include "../mwworld/scene.hpp"
#include "../mwworld/weather.hpp"
#include "../mwworld/worldmodel.hpp"

#include "../mwgui/postprocessorhud.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "actorspaths.hpp"
#include "camera.hpp"
#include "dynamicrigidbatcher.hpp"
#include "characterpreview.hpp"
#include "corpsebatcher.hpp"
#include "../mwphysics/telemetry.hpp"
#include "effectmanager.hpp"
#include "fogmanager.hpp"
#include "groundcover.hpp"
#include "localmap.hpp"
#include "navmesh.hpp"
#include "npcanimation.hpp"
#include "objectpaging.hpp"
#include "pathgrid.hpp"
#include "postprocessor.hpp"
#include "recastmesh.hpp"
#include "screenshotmanager.hpp"
#include "sky.hpp"
#include "terrainstorage.hpp"
#include "util.hpp"
#include "vismask.hpp"
#include "water.hpp"

namespace
{
    class LightManagerUpdateVisitor : public osg::NodeVisitor
    {
    public:
        LightManagerUpdateVisitor()
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
        {
            setNodeMaskOverride(~0u);
        }

        void apply(osg::Node& node) override
        {
            if (auto* rtt = dynamic_cast<SceneUtil::RTTNode*>(&node))
            {
                for (const auto& [_, vdd] : rtt->getViewDependentDataMap())
                {
                    traverse(*vdd->mCamera.get());
                }
            }

            traverse(node);
        }

        void apply(osg::Group& node) override
        {
            if (auto* lm = dynamic_cast<SceneUtil::LightManager*>(&node))
            {
                if (mDoThreadUnsafeOps)
                {
                    lm->updateMaxLights(Settings::shaders().mMaxLights);
                    lm->enableClustered(Settings::shaders().mClusteredLighting);
                }

                lm->processChangedSettings(Settings::shaders().mLightRadiusMultiplier,
                    Settings::shaders().mMaximumLightDistance, Settings::shaders().mLightFadeStart);

                return;
            }
            traverse(node);
        }

        void setDoThreadUnsafeOps(bool doThreadUnsafeOps) { mDoThreadUnsafeOps = doThreadUnsafeOps; }

    private:
        bool mDoThreadUnsafeOps = false;
    };

    unsigned int getIndoorShadowCastingMask()
    {
        unsigned int mask = MWRender::Mask_Scene;
        if (Settings::shadows().mActorShadows)
            mask |= MWRender::Mask_Actor;
        if (Settings::shadows().mPlayerShadows)
            mask |= MWRender::Mask_Player | MWRender::Mask_PlayerShadow;
        return mask;
    }

    unsigned int getOutdoorShadowCastingMask()
    {
        unsigned int mask = getIndoorShadowCastingMask();
        if (Settings::shadows().mObjectShadows)
            mask |= (MWRender::Mask_Object | MWRender::Mask_Static);
        if (Settings::shadows().mTerrainShadows)
            mask |= MWRender::Mask_Terrain;
        return mask;
    }
}

namespace MWRender
{
    class SwordClinchPoseCallback : public osg::NodeCallback
    {
        osg::observer_ptr<NpcAnimation> mOwner;
    public:
        explicit SwordClinchPoseCallback(NpcAnimation* owner) : mOwner(owner) {}
        void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
        {
            osg::ref_ptr<NpcAnimation> owner;
            const bool update = visitor && visitor->getVisitorType() == osg::NodeVisitor::UPDATE_VISITOR
                && mOwner.lock(owner);
            if (update)
                owner->restoreTransientPose();
            traverse(node, visitor);
            // Both participants now have this frame's complete animated transforms.
            // RigGeometry skins during CULL, so this fit affects the same frame.
            if (update)
            {
                owner->fitSprintStride();
                owner->fitProceduralKickPose();
                owner->fitSwordClinchPose(*visitor);
                owner->fitPlayerGrabPose();
                owner->fitBackstabPose(*visitor);
                owner->fitAdrenalineFinisherPose(*visitor);
                owner->fitSwordWipePose();
                owner->fitNockedArrow();
            }
        }
    };

    class PreloadCommonAssetsWorkItem : public SceneUtil::WorkItem
    {
    public:
        PreloadCommonAssetsWorkItem(Resource::ResourceSystem* resourceSystem)
            : mResourceSystem(resourceSystem)
        {
        }

        void doWork() override
        {
            try
            {
                for (const VFS::Path::Normalized& v : mModels)
                    mResourceSystem->getSceneManager()->getTemplate(v);
                for (const VFS::Path::Normalized& v : mTextures)
                    mResourceSystem->getImageManager()->getImage(v);
                for (const VFS::Path::Normalized& v : mKeyframes)
                    mResourceSystem->getKeyframeManager()->get(v);
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "Failed to preload common assets: " << e.what();
            }
        }

        std::vector<VFS::Path::Normalized> mModels;
        std::vector<VFS::Path::Normalized> mTextures;
        std::vector<VFS::Path::Normalized> mKeyframes;

    private:
        Resource::ResourceSystem* mResourceSystem;
    };

    RenderingManager::RenderingManager(osgViewer::Viewer* viewer, osg::ref_ptr<osg::Group> rootNode,
        Resource::ResourceSystem* resourceSystem, const std::shared_ptr<SceneUtil::WorkQueue>& workQueue,
        DetourNavigator::Navigator& navigator, const MWWorld::GroundcoverStore& groundcoverStore,
        SceneUtil::UnrefQueue& unrefQueue)
        : mSkyBlending(Settings::fog().mSkyBlending)
        , mViewer(viewer)
        , mRootNode(rootNode)
        , mResourceSystem(resourceSystem)
        , mWorkQueue(workQueue)
        , mNavigator(navigator)
        , mNightEyeFactor(0.f)
        // TODO: Near clip should not need to be bounded like this, but too small values break OSG shadow calculations
        // CPU-side. See issue: #6072
        , mNearClip(Settings::camera().mNearClip)
        , mViewDistance(Settings::camera().mViewingDistance)
        , mFieldOfViewOverridden(false)
        , mFieldOfViewOverride(0.f)
        , mFieldOfView(Settings::camera().mFieldOfView)
        , mFirstPersonFieldOfView(Settings::camera().mFirstPersonFieldOfView)
        , mGroundCoverStore(groundcoverStore)
    {
        bool reverseZ = SceneUtil::AutoDepth::isReversed();

        resourceSystem->getSceneManager()->setParticleSystemMask(MWRender::Mask_ParticleSystem);
        resourceSystem->getSceneManager()->setAutoUseNormalMaps(Settings::shaders().mAutoUseObjectNormalMaps);
        resourceSystem->getSceneManager()->setNormalMapPattern(Settings::shaders().mNormalMapPattern);
        resourceSystem->getSceneManager()->setNormalHeightMapPattern(Settings::shaders().mNormalHeightMapPattern);
        resourceSystem->getSceneManager()->setAutoUseSpecularMaps(Settings::shaders().mAutoUseObjectSpecularMaps);
        resourceSystem->getSceneManager()->setSpecularMapPattern(Settings::shaders().mSpecularMapPattern);
        resourceSystem->getSceneManager()->setConvertAlphaTestToAlphaToCoverage(shouldAddMSAAIntermediateTarget());
        resourceSystem->getSceneManager()->setAdjustCoverageForAlphaTest(
            Settings::shaders().mAdjustCoverageForAlphaTest);

        // Let LightManager choose which backend to use based on our hint.
        // Ultimately dependent on support for various OpenGL extensions.
        osg::ref_ptr<SceneUtil::LightManager> sceneRoot = new SceneUtil::LightManager(
            SceneUtil::LightSettings{
                .mClusteredLighting = Settings::shaders().mClusteredLighting,
                .mMaxLights = Settings::shaders().mMaxLights,
                .mMaximumLightDistance = Settings::shaders().mMaximumLightDistance,
                .mLightFadeStart = Settings::shaders().mLightFadeStart,
                .mLightRadiusMultiplier = Settings::shaders().mLightRadiusMultiplier,
            },
            resourceSystem);

        resourceSystem->getSceneManager()->setSupportsClusteredLighting(sceneRoot->isClusteredSupported());

        // Sync clustered lighting setting so it's more intuitive when viewed in the in-game setting panel
        Settings::shaders().mClusteredLighting.set(sceneRoot->getClusteredLighting());

        sceneRoot->setLightingMask(Mask_Lighting);
        mSceneRoot = sceneRoot;
        sceneRoot->setNodeMask(Mask_Scene);
        sceneRoot->setName("Scene Root");

        mShadowManager = std::make_unique<SceneUtil::ShadowManager>(sceneRoot, mRootNode, getOutdoorShadowCastingMask(),
            getIndoorShadowCastingMask(), Mask_Terrain | Mask_Object | Mask_Static, Mask_PlayerShadow, Settings::shadows(),
            mResourceSystem->getSceneManager()->getShaderManager());

        Shader::ShaderManager::DefineMap globalDefines = Shader::getDefaultDefines();
        mAppliedShadowDefines = mShadowManager->getShadowDefines(Settings::shadows());
        Shader::ShaderManager::DefineMap lightDefines = sceneRoot->getLightDefines();

        for (const auto& [key, value] : mAppliedShadowDefines)
            globalDefines[key] = value;

        globalDefines["forcePPL"] = Settings::shaders().mForcePerPixelLighting ? "1" : "0";
        globalDefines["clamp"] = Settings::shaders().mClampLighting ? "1" : "0";
        globalDefines["preLightEnv"] = Settings::shaders().mApplyLightingToEnvironmentMaps ? "1" : "0";
        globalDefines["classicFalloff"] = Settings::shaders().mClassicFalloff ? "1" : "0";
        const bool exponentialFog = Settings::fog().mExponentialFog;
        globalDefines["radialFog"] = (exponentialFog || Settings::fog().mRadialFog) ? "1" : "0";
        globalDefines["exponentialFog"] = exponentialFog ? "1" : "0";
        globalDefines["skyBlending"] = mSkyBlending ? "1" : "0";
        globalDefines["particlePointLighting"] = Settings::shaders().mParticlePointLighting ? "1" : "0";

        for (auto itr = lightDefines.begin(); itr != lightDefines.end(); itr++)
            globalDefines[itr->first] = itr->second;

        // Refactor this at some point - most shaders don't care about these defines
        const float groundcoverDistance = Settings::groundcover().mRenderingDistance;
        globalDefines["groundcoverFadeStart"] = std::to_string(groundcoverDistance * 0.9f);
        globalDefines["groundcoverFadeEnd"] = std::to_string(groundcoverDistance);
        globalDefines["groundcoverStompMode"] = std::to_string(Settings::groundcover().mStompMode);
        globalDefines["groundcoverStompIntensity"] = std::to_string(Settings::groundcover().mStompIntensity);

        globalDefines["reverseZ"] = reverseZ ? "1" : "0";

        // It is unnecessary to stop/start the viewer as no frames are being rendered yet.
        mResourceSystem->getSceneManager()->getShaderManager().setGlobalDefines(globalDefines);

        // Only set up the shadow casting shaders once our global defines have been set
        mShadowManager->setupShaders(mResourceSystem->getSceneManager()->getShaderManager());

        mNavMesh = std::make_unique<NavMesh>(mRootNode, mWorkQueue, Settings::navigator().mEnableNavMeshRender,
            Settings::navigator().mNavMeshRenderMode);
        mActorsPaths = std::make_unique<ActorsPaths>(mRootNode, Settings::navigator().mEnableAgentsPathsRender);
        mRecastMesh = std::make_unique<RecastMesh>(mRootNode, Settings::navigator().mEnableRecastMeshRender);
        mPathgrid = std::make_unique<Pathgrid>(mRootNode);

        mObjects = std::make_unique<Objects>(mResourceSystem, sceneRoot, unrefQueue, *mWorkQueue);
        SceneUtil::RigGeometry::setWorldSkinRoot(sceneRoot, Mask_Actor);

        if (getenv("OPENMW_DONT_PRECOMPILE") == nullptr)
        {
            mViewer->setIncrementalCompileOperation(new osgUtil::IncrementalCompileOperation);
            mViewer->getIncrementalCompileOperation()->setTargetFrameRate(Settings::cells().mTargetFramerate);
        }

        mDebugDraw = new Debug::DebugDrawer(mResourceSystem->getSceneManager()->getShaderManager());
        mDebugDraw->setNodeMask(Mask_Debug);
        sceneRoot->addChild(mDebugDraw);

        mWeaponSweepDebug = std::make_unique<WeaponSweepDebug>(sceneRoot);

        mResourceSystem->getSceneManager()->setIncrementalCompileOperation(mViewer->getIncrementalCompileOperation());

        mEffectManager = std::make_unique<EffectManager>(sceneRoot, mResourceSystem);
        BrutalBlood::SceneAccess bloodAccess;
        bloodAccess.castStatic = [](const osg::Vec3f& origin, const osg::Vec3f& end)
            -> std::optional<BrutalBlood::Surface> {
            const auto world = MWBase::Environment::get().getWorld();
            const auto hit = world->getRayCasting()->castRay(
                origin, end, MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP);
            if (!hit.mHit || (!hit.mHitObject.isEmpty() && hit.mHitObject.getType() != ESM::Static::sRecordId))
                return std::nullopt;
            const auto player = world->getPlayerPtr();
            const auto surface = hit.mHitObject.isEmpty() ? player : hit.mHitObject;
            const auto* cell = surface.isInCell() ? surface.getCell() : nullptr;
            if (cell && world->isUnderwater(cell, hit.mHitPos))
                return std::nullopt;
            osg::Vec3f normal = hit.mHitNormal;
            if (normal.normalize() < 1e-3f)
                return std::nullopt;
            if (normal * (end - origin) > 0.f)
                normal = -normal;
            return BrutalBlood::Surface{ hit.mHitPos, normal, hit.mHitObject.isEmpty() };
        };
        bloodAccess.collectStatic = [this](const osg::Vec3f& center, float radius, std::vector<osg::Vec3d>& positions,
                                        std::vector<std::array<unsigned, 3>>& triangles) {
            collectBloodSurfaces(center, radius, positions, triangles);
        };
        bloodAccess.rainReaches = [](const osg::Vec3f& position) {
            // Include non-solid scenery such as awnings. The camera query group skips
            // moving bodies, so a corpse cannot shelter its own pool.
            using namespace MWPhysics::Layers;
            const auto* rays = MWBase::Environment::get().getWorld()->getRayCasting();
            const osg::Vec3f sky = position + osg::Z_AXIS * Constants::CellSizeInUnits;
            return !rays->castRay(position, sky, {}, {}, SCENERY | CAMERA_ONLY | VISUAL_ONLY, CAMERA_ONLY).mHit;
        };
        mBrutalBlood = std::make_unique<BrutalBlood>(mResourceSystem, sceneRoot, mEffectManager.get(), bloodAccess);

        const std::string& normalMapPattern = Settings::shaders().mNormalMapPattern;
        const std::string& heightMapPattern = Settings::shaders().mNormalHeightMapPattern;
        const std::string& specularMapPattern = Settings::shaders().mTerrainSpecularMapPattern;
        const bool useTerrainNormalMaps = Settings::shaders().mAutoUseTerrainNormalMaps;
        const bool useTerrainSpecularMaps = Settings::shaders().mAutoUseTerrainSpecularMaps;

        mTerrainStorage = std::make_unique<TerrainStorage>(mResourceSystem, normalMapPattern, heightMapPattern,
            useTerrainNormalMaps, specularMapPattern, useTerrainSpecularMaps);

        WorldspaceChunkMgr& chunkMgr = getWorldspaceChunkMgr(ESM::Cell::sDefaultWorldspaceId);
        mTerrain = chunkMgr.mTerrain.get();
        mGroundcover = chunkMgr.mGroundcover.get();
        mObjectPaging = chunkMgr.mObjectPaging.get();

        mStateUpdater = new SceneUtil::StateUpdater();
        sceneRoot->addUpdateCallback(mStateUpdater);

        mSharedUniformStateUpdater = new SceneUtil::SharedUniformStateUpdater(Settings::fog().mSkyBlendingStart);
        rootNode->addUpdateCallback(mSharedUniformStateUpdater);

        mPerViewUniformStateUpdater = new SceneUtil::PerViewUniformStateUpdater(mResourceSystem->getSceneManager(),
            mResourceSystem->getSceneManager()->getShaderManager().reserveGlobalTextureUnits(
                Shader::ShaderManager::Slot::OpaqueDepthTexture),
            mResourceSystem->getSceneManager()->getShaderManager().reserveGlobalTextureUnits(
                Shader::ShaderManager::Slot::OpaqueColorTexture));
        rootNode->addCullCallback(mPerViewUniformStateUpdater);

        mPostProcessor = new PostProcessor(*this, viewer, mRootNode, resourceSystem->getVFS());
        resourceSystem->getSceneManager()->setOpaqueDepthTex(
            mPostProcessor->getTexture(PostProcessor::Tex_OpaqueDepth, 0),
            mPostProcessor->getTexture(PostProcessor::Tex_OpaqueDepth, 1));
        resourceSystem->getSceneManager()->setOpaqueColorTex(
            mPostProcessor->getTexture(PostProcessor::Tex_OpaqueColor, 0),
            mPostProcessor->getTexture(PostProcessor::Tex_OpaqueColor, 1));
        resourceSystem->getSceneManager()->setSupportsNormalsRT(mPostProcessor->getSupportsNormalsRT());
        resourceSystem->getSceneManager()->setWeatherParticleOcclusion(Settings::shaders().mWeatherParticleOcclusion);

        // water goes after terrain for correct waterculling order
        mWater = std::make_unique<Water>(
            sceneRoot->getParent(0), sceneRoot, mResourceSystem, mViewer->getIncrementalCompileOperation());
        mPostProcessor->setupTransparentBin(mWater.get());

        mCamera = std::make_unique<Camera>(mViewer->getCamera());

        mScreenshotManager = std::make_unique<ScreenshotManager>(viewer);

        mViewer->setLightingMode(osgViewer::View::NO_LIGHT);

        mSunLight = std::make_shared<SceneUtil::Light>();
        mSunLight->setDiffuse(osg::Vec4f(0, 0, 0, 1));
        mSunLight->setAmbient(osg::Vec4f(0, 0, 0, 1));
        mSunLight->setSpecular(osg::Vec4f(0, 0, 0, 0));
        mSunLight->setConstantAttenuation(1.f);
        sceneRoot->setSunlight(mSunLight);

        sceneRoot->getOrCreateStateSet()->setMode(GL_CULL_FACE, osg::StateAttribute::ON);
        sceneRoot->getOrCreateStateSet()->setMode(GL_NORMALIZE, osg::StateAttribute::ON);
        osg::ref_ptr<SceneUtil::Material> defaultMat(new SceneUtil::Material);
        defaultMat->setStateSetInterned(sceneRoot->getOrCreateStateSet(), osg::StateAttribute::ON, false);
        sceneRoot->getOrCreateStateSet()->setAttribute(defaultMat);
        sceneRoot->getOrCreateStateSet()->addUniform(new osg::Uniform("distortionStrength", 0.f));
        sceneRoot->getOrCreateStateSet()->addUniform(new osg::Uniform("alpha", 1.f));
        sceneRoot->getOrCreateStateSet()->addUniform(new osg::Uniform("actorFade", 1.f));
        sceneRoot->getOrCreateStateSet()->addUniform(new osg::Uniform("heldGripFade", 0.f));

        resourceSystem->getSceneManager()->setUpNormalsRTForStateSet(sceneRoot->getOrCreateStateSet(), true);

        mFog = std::make_unique<FogManager>();

        mSky = std::make_unique<SkyManager>(
            sceneRoot, mRootNode, mViewer->getCamera(), resourceSystem->getSceneManager(), mSkyBlending);
        if (mSkyBlending)
        {
            int skyTextureUnit = mResourceSystem->getSceneManager()->getShaderManager().reserveGlobalTextureUnits(
                Shader::ShaderManager::Slot::SkyTexture);
            mPerViewUniformStateUpdater->enableSkyRTT(skyTextureUnit, mSky->getSkyRTT());
        }

        osg::Camera::CullingMode cullingMode = osg::Camera::DEFAULT_CULLING | osg::Camera::FAR_PLANE_CULLING;

        if (!Settings::camera().mSmallFeatureCulling)
            cullingMode &= ~(osg::CullStack::SMALL_FEATURE_CULLING);
        else
        {
            mViewer->getCamera()->setSmallFeatureCullingPixelSize(Settings::camera().mSmallFeatureCullingPixelSize);
            cullingMode |= osg::CullStack::SMALL_FEATURE_CULLING;
        }

        mViewer->getCamera()->setComputeNearFarMode(osg::Camera::DO_NOT_COMPUTE_NEAR_FAR);
        mViewer->getCamera()->setCullingMode(cullingMode);
        mViewer->getCamera()->setName(Constants::SceneCamera);

        auto mask = ~(Mask_UpdateVisitor | Mask_SimpleWater | Mask_PlayerShadow | Mask_ObjectPickOnly | Mask_ActorPickOnly);
        MWBase::Environment::get().getWindowManager()->setCullMask(mask);
        NifOsg::Loader::setHiddenNodeMask(Mask_UpdateVisitor);
        NifOsg::Loader::setIntersectionDisabledNodeMask(Mask_Effect);
        NifOsg::Loader::setSoftEffectEnabled(Settings::shaders().mSoftParticles);

        mStateUpdater->setFogEnd(mViewDistance);

        // Hopefully, anything genuinely requiring the default alpha func of GL_ALWAYS explicitly sets it
        mViewer->getSceneData()->getOrCreateStateSet()->setAttribute(Shader::RemovedAlphaFunc::getInstance(GL_ALWAYS));
        // The transparent renderbin sets alpha testing on because that was faster on old GPUs. It's now slower and
        // breaks things.
        mRootNode->getOrCreateStateSet()->setMode(GL_ALPHA_TEST, osg::StateAttribute::OFF);

        if (reverseZ)
        {
            osg::ref_ptr<osg::ClipControl> clipcontrol
                = new osg::ClipControl(osg::ClipControl::LOWER_LEFT, osg::ClipControl::ZERO_TO_ONE);
            mRootNode->getOrCreateStateSet()->setAttributeAndModes(new SceneUtil::AutoDepth, osg::StateAttribute::ON);
            mRootNode->getOrCreateStateSet()->setAttributeAndModes(clipcontrol, osg::StateAttribute::ON);
        }

        SceneUtil::initTexMatForStateSet(*mViewer->getSceneData()->getOrCreateStateSet());

        mRootNode->getOrCreateStateSet()->setMode(
            GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED | osg::StateAttribute::OVERRIDE);

        SceneUtil::setCameraClearDepth(mViewer->getCamera());

        updateProjectionMatrix();

        mViewer->getCamera()->setClearMask(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    }

    RenderingManager::~RenderingManager()
    {
        SceneUtil::RigGeometry::setWorldSkinRoot(nullptr);
        // let background loading thread finish before we delete anything else
        mWorkQueue = nullptr;
        if (mPostProcessor)
            mPostProcessor->detachFromViewer();
    }

    osgUtil::IncrementalCompileOperation* RenderingManager::getIncrementalCompileOperation()
    {
        return mViewer->getIncrementalCompileOperation();
    }

    MWRender::Objects& RenderingManager::getObjects()
    {
        return *mObjects.get();
    }

    Resource::ResourceSystem* RenderingManager::getResourceSystem()
    {
        return mResourceSystem;
    }

    std::unique_ptr<InventoryPreview> RenderingManager::createInventoryPreview(const MWWorld::Ptr& character)
    {
        return std::make_unique<InventoryPreview>(mRootNode, mResourceSystem, character);
    }

    std::unique_ptr<RaceSelectionPreview> RenderingManager::createRaceSelectionPreview()
    {
        return std::make_unique<RaceSelectionPreview>(mRootNode, mResourceSystem);
    }

    std::unique_ptr<LocalMap> RenderingManager::createLocalMap()
    {
        return std::make_unique<LocalMap>(mRootNode);
    }

    const std::shared_ptr<SceneUtil::WorkQueue>& RenderingManager::getWorkQueue() const
    {
        return mWorkQueue;
    }

    Terrain::World* RenderingManager::getTerrain()
    {
        return mTerrain;
    }

    void RenderingManager::preloadCommonAssets(const MWWorld::WeatherStore& weathers)
    {
        auto workItem = std::make_shared<PreloadCommonAssetsWorkItem>(mResourceSystem);
        for (const MWWorld::Weather* weather : weathers)
        {
            if (!weather->mParticleEffect.empty())
                workItem->mModels.push_back(weather->mParticleEffect);
        }
        mSky->listAssetsToPreload(workItem->mModels, workItem->mTextures);
        mWater->listAssetsToPreload(workItem->mTextures);

        workItem->mModels.push_back(Settings::models().mXbaseanim);
        workItem->mModels.push_back(Settings::models().mXbaseanim1st);
        workItem->mModels.push_back(Settings::models().mXbaseanimfemale);
        workItem->mModels.push_back(Settings::models().mXargonianswimkna);

        workItem->mKeyframes.push_back(Settings::models().mXbaseanimkf);
        workItem->mKeyframes.push_back(Settings::models().mXbaseanim1stkf);
        workItem->mKeyframes.push_back(Settings::models().mXbaseanimfemalekf);
        workItem->mKeyframes.push_back(Settings::models().mXargonianswimknakf);

        workItem->mTextures.emplace_back("textures/_land_default.dds");

        mWorkQueue->addWorkItem(std::move(workItem));
    }

    double RenderingManager::getReferenceTime() const
    {
        return mViewer->getFrameStamp()->getReferenceTime();
    }

    SceneUtil::LightManager* RenderingManager::getLightRoot()
    {
        return mSceneRoot.get();
    }

    void RenderingManager::setNightEyeFactor(float factor)
    {
        if (factor != mNightEyeFactor)
        {
            mNightEyeFactor = factor;
            updateAmbient();
        }
    }

    void RenderingManager::setAmbientColour(const osg::Vec4f& colour)
    {
        mAmbientColor = colour;
        updateAmbient();
    }

    int RenderingManager::skyGetMasserPhase() const
    {
        return mSky->getMasserPhase();
    }

    int RenderingManager::skyGetSecundaPhase() const
    {
        return mSky->getSecundaPhase();
    }

    void RenderingManager::skySetMoonColour(bool red)
    {
        mSky->setMoonColour(red);
    }

    void RenderingManager::configureAmbient(const MWWorld::Cell& cell)
    {
        bool isInterior = !cell.isExterior() && !cell.isQuasiExterior();
        bool needsAdjusting = false;
        needsAdjusting = isInterior && (!Settings::shaders().mClassicFalloff || Settings::shaders().mClusteredLighting);

        osg::Vec4f ambient = SceneUtil::colourFromRGB(cell.getMood().mAmbiantColor);

        if (needsAdjusting)
        {
            constexpr float pR = 0.2126f;
            constexpr float pG = 0.7152f;
            constexpr float pB = 0.0722f;

            // we already work in linear RGB so no conversions are needed for the luminosity function
            float relativeLuminance = pR * ambient.r() + pG * ambient.g() + pB * ambient.b();
            const float minimumAmbientLuminance = Settings::shaders().mMinimumInteriorBrightness;
            if (relativeLuminance < minimumAmbientLuminance)
            {
                // brighten ambient so it reaches the minimum threshold but no more, we want to mess with content data
                // as least we can
                if (ambient.r() == 0.f && ambient.g() == 0.f && ambient.b() == 0.f)
                    ambient = osg::Vec4(
                        minimumAmbientLuminance, minimumAmbientLuminance, minimumAmbientLuminance, ambient.a());
                else
                    ambient *= minimumAmbientLuminance / relativeLuminance;
            }
        }

        setAmbientColour(ambient);

        osg::Vec4f diffuse = SceneUtil::colourFromRGB(cell.getMood().mDirectionalColor);

        setSunColour(diffuse, diffuse, 0.f);
        // This is total nonsense but it's what Morrowind uses
        static const osg::Vec4f interiorSunPos
            = osg::Vec4f(-1.f, osg::DegreesToRadians(45.f), osg::DegreesToRadians(45.f), 0.f);
        mPostProcessor->getStateUpdater()->setSunPos(interiorSunPos, false);
        mPostProcessor->getStateUpdater()->setSunVec(-interiorSunPos);
        mSunLight->setPosition(interiorSunPos);
    }

    void RenderingManager::setSunColour(const osg::Vec4f& diffuse, const osg::Vec4f& specular, float sunVis)
    {
        // need to wrap this in a StateUpdater?
        mSunLight->setDiffuse(diffuse);
        mSunLight->setSpecular(osg::Vec4f(specular.x(), specular.y(), specular.z(), specular.w() * sunVis));

        mPostProcessor->getStateUpdater()->setSunColor(diffuse);
        mPostProcessor->getStateUpdater()->setSunVis(sunVis);
    }

    const osg::Vec4f& RenderingManager::getSunLightPosition() const
    {
        return mSunLight->getPosition();
    }

    void RenderingManager::setSunDirection(const osg::Vec3f& direction)
    {
        osg::Vec3f position = -direction;

        // This is based on the exterior sun orbit and won't make sense for interiors, see WeatherManager::update
        position.z() = 400.f - std::abs(position.x());

        // The sun is not always synchronized with the sunlight because reasons
        const osg::Vec3f sunlightPos = Settings::shaders().mMatchSunlightToSun ? position : -direction;
        // need to wrap this in a StateUpdater?
        mSunLight->setPosition(osg::Vec4f(sunlightPos, 0.f));

        mSky->setSunDirection(position);

        mPostProcessor->getStateUpdater()->setSunPos(osg::Vec4f(position, 0.f), mNight);
        mPostProcessor->getStateUpdater()->setSunVec(osg::Vec4f(-sunlightPos, 0.f));
    }

    void RenderingManager::addCell(const MWWorld::CellStore* store)
    {
        mPathgrid->addCell(store);

        mWater->changeCell(store);

        if (store->getCell()->isExterior())
        {
            enableTerrain(true, store->getCell()->getWorldSpace());
            mTerrain->loadCell(store->getCell()->getGridX(), store->getCell()->getGridY());
        }
    }
    void RenderingManager::removeCell(const MWWorld::CellStore* store)
    {
        if (mLiquid)
            mLiquid->removeCell(*store);
        mPathgrid->removeCell(store);
        mActorsPaths->removeCell(store);
        mObjects->removeCell(store);

        if (store->getCell()->isExterior())
        {
            getWorldspaceChunkMgr(store->getCell()->getWorldSpace())
                .mTerrain->unloadCell(store->getCell()->getGridX(), store->getCell()->getGridY());
        }

        mWater->removeCell(store);
    }

    void RenderingManager::enableTerrain(bool enable, ESM::RefId worldspace)
    {
        if (!enable)
            mWater->setCullCallback(nullptr);
        else
        {
            WorldspaceChunkMgr& newChunks = getWorldspaceChunkMgr(worldspace);
            if (newChunks.mTerrain.get() != mTerrain)
            {
                mTerrain->enable(false);
                mTerrain = newChunks.mTerrain.get();
                mGroundcover = newChunks.mGroundcover.get();
                mObjectPaging = newChunks.mObjectPaging.get();
            }
        }
        mTerrain->enable(enable);
    }

    void RenderingManager::setSkyEnabled(bool enabled)
    {
        mSky->setEnabled(enabled);
        if (enabled)
            mShadowManager->enableOutdoorMode();
        else
            mShadowManager->enableIndoorMode(Settings::shadows());
        mPostProcessor->getStateUpdater()->setIsInterior(!enabled);
    }

    bool RenderingManager::toggleBorders()
    {
        bool borders = !mTerrain->getBordersVisible();
        mTerrain->setBordersVisible(borders);
        return borders;
    }

    bool RenderingManager::toggleRenderMode(RenderMode mode)
    {
        if (mode == Render_CollisionDebug || mode == Render_Pathgrid)
            return mPathgrid->toggleRenderMode(mode);
        else if (mode == Render_Wireframe)
        {
            bool wireframe = !mStateUpdater->getWireframe();
            mStateUpdater->setWireframe(wireframe);
            return wireframe;
        }
        else if (mode == Render_Water)
        {
            const bool enabled = mWater->toggle();
            mStateUpdater->setWaterEnabled(mWater->isVisible());
            return enabled;
        }
        else if (mode == Render_Scene)
        {
            const auto wm = MWBase::Environment::get().getWindowManager();
            unsigned int mask = wm->getCullMask();
            bool enabled = !(mask & sToggleWorldMask);
            if (enabled)
                mask |= sToggleWorldMask;
            else
                mask &= ~sToggleWorldMask;
            mWater->showWorld(enabled);
            wm->setCullMask(mask);
            return enabled;
        }
        else if (mode == Render_NavMesh)
        {
            return mNavMesh->toggle();
        }
        else if (mode == Render_ActorsPaths)
        {
            return mActorsPaths->toggle();
        }
        else if (mode == Render_RecastMesh)
        {
            return mRecastMesh->toggle();
        }
        return false;
    }

    void RenderingManager::configureFog(const MWWorld::Cell& cell)
    {
        mFog->configure(mViewDistance, cell);
    }

    void RenderingManager::configureFog(
        float fogDepth, float underwaterFog, float dlFactor, float dlOffset, const osg::Vec4f& color)
    {
        mFog->configure(mViewDistance, fogDepth, underwaterFog, dlFactor, dlOffset, color);
    }

    SkyManager* RenderingManager::getSkyManager()
    {
        return mSky.get();
    }

    void RenderingManager::update(float dt, bool paused)
    {
        reportStats();

        mResourceSystem->getSceneManager()->getShaderManager().update(*mViewer);

        mWater->setRainIntensity(mSky->getRainRipplesEnabled() ? mSky->getPrecipitationAlpha() : 0.f);

        mWater->update(dt, paused);
        if (!paused)
        {
            mEffectManager->update(dt);
            mSky->update(dt);

            const MWWorld::Ptr& player = mPlayerAnimation->getPtr();
            osg::Vec3f playerPos(player.getRefData().getPosition().asVec3());
            if (player.isInCell())
            {
                const auto* cell = player.getCell()->getCell();
                const bool exterior = cell->isExterior() || cell->isQuasiExterior();
                const int weather = MWBase::Environment::get().getWorld()->getCurrentWeatherScriptId();
                // Rain and thunderstorm; ash, blight and snow do not wash blood.
                mBrutalBlood->update(dt, playerPos, cell->getWorldSpace().serializeText(), exterior,
                    weather == 4 || weather == 5);
            }

            float windSpeed = mSky->getBaseWindSpeed();
            mSharedUniformStateUpdater->setWindSpeed(windSpeed);
            mSharedUniformStateUpdater->setPlayerPos(playerPos);
        }

        if (mObjects)
        {
            mObjects->updateWeaponPreloads();
            if (auto* batcher = mObjects->getCorpseBatcher())
                batcher->update();
        }

        if (mWeaponSweepDebug)
            mWeaponSweepDebug->setEnabled(Settings::game().mBrutalEnabled && Settings::game().mBrutalMeleeSweepDebug);

        updateNavMesh();
        updateRecastMesh();

        if (mUpdateProjectionMatrix.exchange(false, std::memory_order_acq_rel))
        {
            updateProjectionMatrix();
        }
        mCamera->update(dt, paused);
        if (mLiquid)
            mLiquid->schedule(dt, paused);
        if (!paused)
        {
            const osg::Vec3f camPos = mCamera->getPosition();
            const osg::Vec3f camFwd = mCamera->getOrient() * osg::Vec3f(0, 1, 0);
            mEffectManager->updateBrutalPrewarm(camPos, camFwd, mNearClip);
            if (mBrutalBlood)
                mBrutalBlood->updatePrewarm(camPos, camFwd, mNearClip);
        }

        float fogStart = mFog->getFogStart(false);
        float fogEnd = mFog->getFogEnd(false);
        osg::Vec4f fogColor = mFog->getFogColor(false);

        float fogUnderwaterStart = mFog->getFogStart(true);
        float fogUnderwaterEnd = mFog->getFogEnd(true);
        osg::Vec4f fogUnderwaterColor = mFog->getFogColor(true);

        bool isUnderwater = mWater->isUnderwater(mCamera->getPosition());

        mStateUpdater->setFogColor(fogColor);
        mStateUpdater->setFogStart(fogStart);
        mStateUpdater->setFogEnd(fogEnd);
        mStateUpdater->setUnderwaterFogStart(fogUnderwaterStart);
        mStateUpdater->setUnderwaterFogEnd(fogUnderwaterEnd);
        mStateUpdater->setUnderwaterFogColor(fogUnderwaterColor);

        mViewer->getCamera()->setClearColor(isUnderwater ? fogUnderwaterColor : fogColor);

        auto world = MWBase::Environment::get().getWorld();
        const auto& stateUpdater = mPostProcessor->getStateUpdater();

        stateUpdater->setFogRange(fogStart, fogEnd);
        stateUpdater->setNearFar(mNearClip, mViewDistance);
        stateUpdater->setIsUnderwater(isUnderwater);
        stateUpdater->setFogColor(fogColor);
        stateUpdater->setGameHour(world->getTimeStamp().getHour());
        stateUpdater->setWeatherId(world->getCurrentWeatherScriptId());
        stateUpdater->setNextWeatherId(world->getNextWeatherScriptId());
        stateUpdater->setWeatherTransition(world->getWeatherTransition());
        stateUpdater->setWindSpeed(world->getWindSpeed());
        stateUpdater->setSkyColor(mSky->getSkyColor());
        mPostProcessor->setUnderwaterFlag(isUnderwater);
    }

    void RenderingManager::updatePlayerPtr(const MWWorld::Ptr& ptr)
    {
        if (mPlayerAnimation.get())
        {
            setupPlayer(ptr);
            mPlayerAnimation->updatePtr(ptr);
        }
        mCamera->attachTo(ptr);
    }

    void RenderingManager::removePlayer(const MWWorld::Ptr& player)
    {
        mWater->removeEmitter(player);
    }

    void RenderingManager::rotateObject(const MWWorld::Ptr& ptr, const osg::Quat& rot)
    {
        if (mObjects)
            if (auto* batcher = mObjects->getCorpseBatcher())
                batcher->unbake(ptr.mRef);
        if (ptr == mCamera->getTrackingPtr() && !mCamera->isVanityOrPreviewModeEnabled())
        {
            mCamera->rotateCameraToTrackingPtr();
        }

        ptr.getRefData().getBaseNode()->setAttitude(rot);
    }

    void RenderingManager::moveObject(const MWWorld::Ptr& ptr, const osg::Vec3f& pos)
    {
        if (mObjects)
            if (auto* batcher = mObjects->getCorpseBatcher())
                batcher->unbake(ptr.mRef);
        ptr.getRefData().getBaseNode()->setPosition(pos);
    }

    void RenderingManager::moveAndRotateObject(const MWWorld::Ptr& ptr, const osg::Vec3f& pos, const osg::Quat& rot)
    {
        if (mObjects)
        {
            if (auto* batcher = mObjects->getCorpseBatcher(); batcher && batcher->bakedCount() != 0)
                batcher->unbake(ptr.mRef);
            mObjects->notifyPropDynamic(ptr);
        }
        if (ptr == mCamera->getTrackingPtr() && !mCamera->isVanityOrPreviewModeEnabled())
            mCamera->rotateCameraToTrackingPtr();
        auto* node = ptr.getRefData().getBaseNode();
        const bool posChanged = (node->getPosition() - pos).length2() > 1e-10f;
        const auto curRot = node->getAttitude();
        const double dot = curRot.x() * rot.x() + curRot.y() * rot.y() + curRot.z() * rot.z() + curRot.w() * rot.w();
        const bool rotChanged = std::abs(dot) < 1.0 - 1e-7;
        if (posChanged)
            node->setPosition(pos);
        if (rotChanged)
            node->setAttitude(rot);
    }

    void RenderingManager::scaleObject(const MWWorld::Ptr& ptr, const osg::Vec3f& scale)
    {
        if (mObjects)
            if (auto* batcher = mObjects->getCorpseBatcher())
                batcher->unbake(ptr.mRef);
        ptr.getRefData().getBaseNode()->setScale(scale);

        if (ptr == mCamera->getTrackingPtr()) // update height of camera
            mCamera->processViewChange();
    }

    void RenderingManager::setDynamicObjectSleeping(const MWWorld::Ptr& ptr, bool sleeping)
    {
        if (!mObjects)
            return;
        auto* batcher = mObjects->getCorpseBatcher();
        if (!batcher)
            return;
        if (sleeping)
            batcher->registerSleepingProp(ptr);
        else
            batcher->unbake(ptr.mRef);
    }

    void RenderingManager::unbakeObject(const MWWorld::Ptr& ptr)
    {
        if (mObjects)
            if (auto* batcher = mObjects->getCorpseBatcher())
                batcher->unbake(ptr.mRef);
    }

    void RenderingManager::updateDynamicRigidBatch(unsigned int frameNumber)
    {
        // The animation callbacks and parallel skinning pass have now
        // published this frame's pose. Coat that pose before rigid batching
        // and before cull, still on the world thread.
        if (mLiquid)
            mLiquid->afterPose(frameNumber, *mCamera,
                { mViewer->getCamera()->getProjectionMatrix(), Settings::video().mResolutionY, mNearClip,
                    mViewDistance },
                *mWater);
        if (mObjects)
            mObjects->updateDynamicRigidBatch(frameNumber);
    }

    void RenderingManager::removeObject(const MWWorld::Ptr& ptr)
    {
        mActorsPaths->remove(ptr);
        mObjects->removeObject(ptr);
        mWater->removeEmitter(ptr);
    }

    void RenderingManager::setWaterEnabled(bool enabled)
    {
        mWater->setEnabled(enabled);
        mSky->setWaterEnabled(enabled);
        mStateUpdater->setWaterEnabled(mWater->isVisible());

        mPostProcessor->getStateUpdater()->setIsWaterEnabled(enabled);
    }

    void RenderingManager::setWaterHeight(float height)
    {
        mWater->setCullCallback(mTerrain->getHeightCullCallback(height, Mask_Water));
        mWater->setHeight(height);
        mSky->setWaterHeight(height);
        mStateUpdater->setWaterHeight(height);

        mPostProcessor->getStateUpdater()->setWaterHeight(height);
    }

    std::vector<char> RenderingManager::screenshot(int w, int h)
    {
        osg::ref_ptr<osg::Image> image(new osg::Image);
        mScreenshotManager->screenshot(image.get(), w, h);

        osgDB::ReaderWriter* readerwriter = osgDB::Registry::instance()->getReaderWriterForExtension("jpg");
        if (!readerwriter)
        {
            Log(Debug::Error) << "Error: Unable to write screenshot, can't find a jpg ReaderWriter";
            return {};
        }

        std::ostringstream ostream;
        osgDB::ReaderWriter::WriteResult result = readerwriter->writeImage(*image, ostream);
        if (!result.success())
        {
            Log(Debug::Error) << "Error: Unable to write screenshot: " << result.message() << " code "
                              << result.status();
            return {};
        }

        const std::string data = ostream.str();
        return std::vector<char>(data.begin(), data.end());
    }

    osg::BoundingBox RenderingManager::getObjectBounds(const MWWorld::Ptr& ptr, unsigned int ignoreMask) const
    {
        SceneUtil::PositionAttitudeTransform* baseNode = ptr.getRefData().getBaseNode();
        if (baseNode == nullptr)
            return {};
        osg::ComputeBoundsVisitor computeBounds;
        computeBounds.setTraversalMask(~ignoreMask);
        baseNode->accept(computeBounds);
        return computeBounds.getBoundingBox();
    }

    osg::Vec2f RenderingManager::getScreenCoords(const osg::BoundingBox& bb)
    {
        if (bb.valid())
        {
            const osg::Matrix viewProj
                = mViewer->getCamera()->getViewMatrix() * mViewer->getCamera()->getProjectionMatrix();
            const osg::Vec3f worldPoint((bb.xMin() + bb.xMax()) * 0.5f, (bb.yMin() + bb.yMax()) * 0.5f, bb.zMax());
            const osg::Vec4f clipPoint = osg::Vec4f(worldPoint, 1.0f) * viewProj;
            if (clipPoint.w() > 0.f)
            {
                const float screenPointX = (clipPoint.x() / clipPoint.w() + 1.f) * 0.5f;
                const float screenPointY = (clipPoint.y() / clipPoint.w() - 1.f) * (-0.5f);
                if (screenPointX >= 0.f && screenPointX <= 1.f && screenPointY >= 0.f && screenPointY <= 1.f)
                    return osg::Vec2f(screenPointX, screenPointY);
            }
        }

        return osg::Vec2f(0.5f, 0.f);
    }

    namespace
    {
        struct MeleePartClassification
        {
            int part = -1;
            bool skip = false;
        };

        MeleePartClassification classifyMeleeEquipmentPart(const MWWorld::Ptr& hitPtr, const Animation* animation,
            const osg::NodePath& path, const MWWorld::Ptr& playerPtr, bool dmNpcCombat)
        {
            MeleePartClassification out;
            const auto* npc = dynamic_cast<const WeaponActorAnimation*>(animation);
            if (npc)
            {
                out.part = npc->getPartForNodePath(path);
                if (out.part == ESM::PRT_Shield
                    && (hitPtr.getClass().isNpc() || npc->usesCreatureMelee()
                        || npc->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Guard)))
                {
                    const auto& stats = hitPtr.getClass().getCreatureStats(hitPtr);
                    const bool activeGuard = stats.mBrutalBlockRaised || stats.mBrutalBlockAttackBracing;
                    // Passive shields carried at the side must not intercept melee swings or hide limbs/torso
                    // (applies uniformly to both NPCs and 3rd-person player — M5).
                    if (!activeGuard)
                    {
                        out.skip = true;
                        return out;
                    }
                    if (hitPtr != playerPtr && dmNpcCombat
                        && ((stats.mBrutalNpcGuardRequested && stats.mBrutalBlockRaised)
                            || stats.mBrutalBlockAttackBracing)
                        && npc->hasNpcGuardMeshForCombat())
                    {
                        // Combat tests the published shield on the segment to the body hit.
                        out.skip = true;
                        return out;
                    }
                }
            }
            // Carried weapons must not substitute for a body target unless the target is actively
            // parrying without a separate adaptive combat guard mesh (e.g. 3rd-person player / non-DM NPC).
            if (out.part == ESM::PRT_Weapon)
            {
                bool activeParryMesh = false;
                if (hitPtr.getClass().isActor())
                {
                    const auto& stats = hitPtr.getClass().getCreatureStats(hitPtr);
                    const bool parrying
                        = (stats.mBrutalBlockRaised || stats.mBrutalBlockAttackBracing) && stats.mBrutalParry;
                    if (parrying && !(dmNpcCombat && npc && npc->hasNpcGuardMeshForCombat()))
                        activeParryMesh = true;
                }
                if (!activeParryMesh)
                    out.skip = true;
            }
            return out;
        }
    }

    RenderingManager::RayResult getIntersectionResult(osgUtil::LineSegmentIntersector* intersector,
        const osg::ref_ptr<osgUtil::IntersectionVisitor>& visitor, std::span<const MWWorld::Ptr> ignoreList = {}, bool melee = false)
    {
        constexpr auto nonObjectWorldMask = Mask_Terrain | Mask_Water;
        RenderingManager::RayResult result;
        result.mHit = false;
        result.mRatio = 0;

        if (!intersector->containsIntersections())
            return result;

        const MWWorld::Ptr playerPtr = melee ? MWMechanics::getPlayer() : MWWorld::Ptr();
        const bool dmNpcCombat = melee && Settings::game().mDarkMessiahNpcCombat;

        auto test = [&](const osgUtil::LineSegmentIntersector::Intersection& intersection) {
            const MWWorld::Ptr* hitPtr = nullptr;
            std::vector<const RefnumMarker*> refnumMarkers;
            bool hitNonObjectWorld = false;
            for (osg::Node* node : intersection.nodePath)
            {
                const auto& nodeMask = node->getNodeMask();
                if (!hitNonObjectWorld)
                    hitNonObjectWorld = nodeMask & nonObjectWorldMask;

                SceneUtil::forEachUserData<MWWorld::Ptr>(*node, [&](const MWWorld::Ptr& ptr) {
                    if (std::find(ignoreList.begin(), ignoreList.end(), ptr) == ignoreList.end())
                        hitPtr = &ptr;
                });
                SceneUtil::forEachUserData<RefnumMarker>(
                    *node, [&](const RefnumMarker& marker) { refnumMarkers.push_back(&marker); });
            }

            if (hitPtr)
            {
                int part = -1;
                const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(*hitPtr);
                if (melee)
                {
                    const auto classified
                        = classifyMeleeEquipmentPart(*hitPtr, animation, intersection.nodePath, playerPtr, dmNpcCombat);
                    if (classified.skip)
                        return;
                    part = classified.part;
                }
                else if (const auto* npc = dynamic_cast<const WeaponActorAnimation*>(animation))
                {
                    part = npc->getPartForNodePath(intersection.nodePath);
                }
                if (part < 0 && melee && animation && hitPtr->getType() == ESM::REC_CREA && Settings::game().mBrutalEnabled
                    && Settings::game().mBrutalDismemberment && Settings::game().mBrutalRagdoll)
                {
                    if (const auto* rig = MWPhysics::classifyDismemberment(*hitPtr, animation).animal)
                    {
                        const auto& cuts = rig->mAnimalCuts;
                        if (const auto* skin = dynamic_cast<const SceneUtil::RigGeometry*>(intersection.drawable.get()))
                            part = cuts.hitPart(*rig, skin->getHitBone(intersection.primitiveIndex,
                                intersection.getLocalIntersectPoint()));
                        else
                            for (auto it = intersection.nodePath.rbegin(); it != intersection.nodePath.rend(); ++it)
                                if ((part = cuts.hitPart(*rig, (*it)->getName())) >= 0)
                                    break;
                    }
                }
                result.mHitObject = *hitPtr;
                result.mHitPart = part;
            }

            unsigned int vertexCounter = 0;
            for (unsigned int i = 0; i < refnumMarkers.size(); ++i)
            {
                unsigned int intersectionIndex = intersection.indexList.empty() ? 0 : intersection.indexList[0];
                if (!refnumMarkers[i]->mNumVertices
                    || (intersectionIndex >= vertexCounter
                        && intersectionIndex < vertexCounter + refnumMarkers[i]->mNumVertices))
                {
                    auto it = std::find_if(
                        ignoreList.begin(), ignoreList.end(), [target = refnumMarkers[i]->mRefnum](const auto& ptr) {
                            return target == ptr.getCellRef().getRefNum();
                        });

                    if (it == ignoreList.end())
                    {
                        result.mHitRefnum = refnumMarkers[i]->mRefnum;
                    }

                    break;
                }
                vertexCounter += refnumMarkers[i]->mNumVertices;
            }

            if (!result.mHitObject.isEmpty() || result.mHitRefnum.isSet() || hitNonObjectWorld)
            {
                result.mHit = true;
                result.mHitPointWorld = intersection.getWorldIntersectPoint();
                result.mHitNormalWorld = intersection.getWorldIntersectNormal();
                result.mRatio = static_cast<float>(intersection.ratio);
            }
        };

        if ((!melee && ignoreList.empty()) || intersector->getIntersectionLimit() != osgUtil::LineSegmentIntersector::NO_LIMIT)
        {
            test(intersector->getFirstIntersection());
        }
        else
        {
            for (const auto& intersection : intersector->getIntersections())
            {
                test(intersection);

                if (result.mHit)
                {
                    break;
                }
            }
        }

        return result;
    }

    class IntersectionVisitorWithIgnoreList : public osgUtil::IntersectionVisitor
    {
    public:
        // A swing runs synchronously against one pose. Only cache indices in the
        // engine's plain cell groups, in traversal order. Never cache a hit or a
        // transformed bound across scene updates.
        struct MeleeCandidates
        {
            osg::Vec3d mOrigin;
            double mReach = 0;
            std::unordered_map<const osg::Group*, std::vector<unsigned int>> mChildren;

            struct MeshCheck
            {
                const osg::Geometry* mGeometry;
                osg::Matrix mModel;
                bool mOutside;
            };
            std::vector<MeshCheck> mMeshes;
            std::span<const osg::Vec3f> mEnds;
            bool mInStaticCell = false;

            // Large interior pieces can enclose the entire swing in empty space. Reject
            // only when every triangle is separated from the local box of ALL rays.
            // Any candidate, including a wall between the player and a target, goes
            // through the original intersector with its full primitive order intact.
            bool outsideMesh(const osg::Geometry& geometry, const osg::Matrix& model)
            {
                const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry.getVertexArray());
                if (!vertices || vertices->size() < 512 || geometry.getNumPrimitiveSets() != 1
                    || geometry.getDataVariance() == osg::Object::DYNAMIC || geometry.getShape())
                    return false;
                for (const auto& entry : mMeshes)
                    if (entry.mGeometry == &geometry && entry.mModel == model)
                        return entry.mOutside;

                const auto* indices = dynamic_cast<const osg::DrawElementsUShort*>(geometry.getPrimitiveSet(0));
                if (!indices || indices->getMode() != GL_TRIANGLES || indices->empty() || indices->size() % 3 != 0)
                    return false;

                osg::Matrix inverse;
                if (!inverse.invert(model) || !inverse.valid())
                    return false;
                osg::BoundingBoxd box;
                box.expandBy(mOrigin * inverse);
                for (const auto& end : mEnds)
                    box.expandBy(osg::Vec3d(end) * inverse);
                const osg::Vec3d padding(0.01, 0.01, 0.01);
                box._min -= padding;
                box._max += padding;

                const auto separated = [&](const osg::Vec3f& a, const osg::Vec3f& b, const osg::Vec3f& c) {
                    for (int axis = 0; axis < 3; ++axis)
                        if (std::min({ a[axis], b[axis], c[axis] }) > box._max[axis]
                            || std::max({ a[axis], b[axis], c[axis] }) < box._min[axis])
                            return true;
                    return false;
                };
                auto& entry = mMeshes.emplace_back(MeshCheck{ &geometry, model, false });
                for (std::size_t i = 0; i < indices->size(); i += 3)
                {
                    const auto a = (*indices)[i], b = (*indices)[i + 1], c = (*indices)[i + 2];
                    if (std::max({ a, b, c }) >= vertices->size()
                        || !separated((*vertices)[a], (*vertices)[b], (*vertices)[c]))
                        return false;
                }
                entry.mOutside = true;
                return true;
            }

            MeleeCandidates(const osg::Vec3f& origin, std::span<const osg::Vec3f> ends)
                : mOrigin(origin)
            {
                // Include the actual rounded endpoints, also in distant exterior cells.
                double maxLengthSquared = 0;
                for (const auto& end : ends)
                    maxLengthSquared = std::max(maxLengthSquared, (osg::Vec3d(end) - mOrigin).length2());
                mReach = std::sqrt(maxLengthSquared) + 0.01;
            }

            bool outside(const osg::Node& node) const
            {
                // In particular, do not force a bound update on a skipped ragdoll.
                if (const auto mask = node.getNodeMask();
                    mask != ~0u && (mask & (Mask_Actor | Mask_ActorPickOnly)) != 0)
                {
                    const auto* actor = dynamic_cast<const SceneUtil::PositionAttitudeTransform*>(&node);
                    if (!actor || actor->isRagdollPose())
                        return false;
                }
                if (!node.isCullingActive())
                    return false;
                const auto& bound = node.getBound();
                const double distance = mReach + bound.radius();
                return bound.valid() && (osg::Vec3d(bound.center()) - mOrigin).length2() > distance * distance;
            }
        };

        void traverseCell(osg::Group& group)
        {
            if (!mMelee || getModelMatrix())
            {
                traverse(group);
                return;
            }
            auto [it, inserted] = mMelee->mChildren.try_emplace(&group);
            auto& indices = it->second;
            if (inserted)
            {
                for (unsigned int i = 0; i < group.getNumChildren(); ++i)
                {
                    const auto& child = *group.getChild(i);
                    if (validNodeMask(child) && !mMelee->outside(child))
                        indices.push_back(i);
                }
            }
            for (unsigned int i : indices)
                group.getChild(i)->accept(*this);
        }

        std::optional<MeleeCandidates> mMelee;

        bool skipTransform(osg::Transform& transform)
        {
            // Most melee rays have no exclusions. Avoid walking user data
            // on every transform when no object can be filtered here.
            if ((mContainsPagedRefs || mIgnoreList.empty()) && !mIgnoreMissileItems)
                return false;

            if (const MWWorld::Ptr* p = SceneUtil::findUserData<MWWorld::Ptr>(transform))
                return (mIgnoreMissileItems && MWMechanics::isMissileItem(*p))
                    || (!mContainsPagedRefs && std::ranges::find(mIgnoreList, *p) != mIgnoreList.end());

            return false;
        }

        void apply(osg::Group& group) override
        {
            if (mCorpseBatchRoot && &group == mCorpseBatchRoot)
                return;
            if (mPropBatchRoot && &group == mPropBatchRoot)
                return;
            if (mDynamicRigidBatchRoot && &group == mDynamicRigidBatchRoot)
                return;
            if (mWorldSkinBatchRoot && &group == mWorldSkinBatchRoot)
                return;
            // When skipping ragdolls (e.g. crosshair focus ray), avoid calling enter() ->
            // getBound() on the top-level world/postprocessor/shadow/scene/cell container
            // Groups: that forces OSG to recursively recompute dirty bounding spheres across
            // hundreds of moving ragdoll bone transforms before apply(Transform&) can skip them.
            if (mSkipRagdolls)
            {
                for (const osg::Group* container : mSkipBoundContainers)
                {
                    if (&group == container)
                    {
                        traverse(group);
                        return;
                    }
                }
                if (mSceneRoot && group.getNumParents() == 1 && typeid(group) == typeid(osg::Group))
                {
                    const osg::Group* parent = group.getParent(0);
                    if (parent == mSceneRoot)
                    {
                        traverse(group);
                        return;
                    }
                    if (parent && parent->getNumParents() == 1 && parent->getParent(0) == mSceneRoot)
                    {
                        if (group.getName() == "Cell Dynamic")
                        {
                            traverseCell(group);
                            return;
                        }
                        if (group.getName() == "Cell Static")
                        {
                            if (mActorsOnly)
                                return;
                            if (mMelee)
                            {
                                // Static groups normally go through IntersectionVisitor::apply.
                                // Preserve its per-ray culling before visiting the shortlist.
                                if (enter(group))
                                {
                                    mMelee->mInStaticCell = true;
                                    traverseCell(group);
                                    mMelee->mInStaticCell = false;
                                    leave();
                                }
                                return;
                            }
                        }
                    }
                }
            }
            osgUtil::IntersectionVisitor::apply(group);
        }

        void apply(osg::Transform& transform) override
        {
            if (skipTransform(transform))
            {
                return;
            }
            const auto* previous = mSplitActor;
            if (const auto mask = transform.getNodeMask();
                mask != ~0u && (mask & (Mask_Actor | Mask_ActorPickOnly)) != 0)
            {
                if (mSkipRagdolls)
                {
                    if (const auto* pat = dynamic_cast<const SceneUtil::PositionAttitudeTransform*>(&transform);
                        pat && pat->isRagdollPose())
                        return;
                }
                if (const auto* ptr = SceneUtil::findUserData<MWWorld::Ptr>(transform))
                {
                    const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(*ptr);
                    if (mSkipRagdolls && animation && animation->isRagdollPose())
                        return;
                    if (const auto* actor = dynamic_cast<const ActorAnimation*>(animation);
                        actor && actor->hasDetachedVisibility())
                        mSplitActor = actor;
                }
            }
            osgUtil::IntersectionVisitor::apply(transform);
            mSplitActor = previous;
        }

        void apply(osg::Drawable& drawable) override
        {
            if (mMelee && mMelee->mInStaticCell && !mMelee->mEnds.empty() && getModelMatrix()
                && typeid(drawable) == typeid(osg::Geometry)
                && mMelee->outsideMesh(static_cast<const osg::Geometry&>(drawable), *getModelMatrix()))
                return;
            if (!mSplitActor || mSplitActor->isVisibleForIntersection(getNodePath()))
                osgUtil::IntersectionVisitor::apply(drawable);
        }

        void setIgnoreList(std::span<const MWWorld::Ptr> ignoreList) { mIgnoreList = ignoreList; }
        void setContainsPagedRefs(bool contains) { mContainsPagedRefs = contains; }
        void setIgnoreMissileItems(bool ignore) { mIgnoreMissileItems = ignore; }
        void setSkipRagdolls(bool skip) { mSkipRagdolls = skip; }
        void setActorsOnly(bool actorsOnly) { mActorsOnly = actorsOnly; }
        void setCorpseBatchRoot(const osg::Group* root) { mCorpseBatchRoot = root; }
        void setPropBatchRoot(const osg::Group* root) { mPropBatchRoot = root; }
        void setDynamicRigidBatchRoot(const osg::Group* root) { mDynamicRigidBatchRoot = root; }
        void setWorldSkinBatchRoot(const osg::Group* root) { mWorldSkinBatchRoot = root; }
        void setContainerRoots(const osg::Group* cameraRoot, const osg::Group* sceneRoot)
        {
            mSceneRoot = sceneRoot;
            mSkipBoundContainers.clear();
            if (!sceneRoot)
                return;
            // Collect all container Groups on the path from Camera down to SceneRoot
            // (PostProcessor, RootNode, ShadowedScene, SceneRoot).
            const osg::Node* cur = sceneRoot;
            while (cur && cur != cameraRoot && mSkipBoundContainers.size() < 8)
            {
                if (const auto* grp = cur->asGroup())
                    mSkipBoundContainers.push_back(grp);
                if (cur->getNumParents() != 1)
                    break;
                cur = cur->getParent(0);
            }
        }

    private:
        std::span<const MWWorld::Ptr> mIgnoreList;
        const ActorAnimation* mSplitActor = nullptr;
        const osg::Group* mCorpseBatchRoot = nullptr;
        const osg::Group* mPropBatchRoot = nullptr;
        const osg::Group* mDynamicRigidBatchRoot = nullptr;
        const osg::Group* mWorldSkinBatchRoot = nullptr;
        const osg::Group* mSceneRoot = nullptr;
        std::vector<const osg::Group*> mSkipBoundContainers;
        bool mContainsPagedRefs = false;
        bool mIgnoreMissileItems = false;
        bool mSkipRagdolls = false;
        bool mActorsOnly = false;
    };

    osg::ref_ptr<osgUtil::IntersectionVisitor> RenderingManager::getIntersectionVisitor(
        osgUtil::Intersector* intersector, bool ignorePlayer, bool ignoreActors, bool ignoreTerrain,
        std::span<const MWWorld::Ptr> ignoreList, bool ignoreMissileItems)
    {
        if (!mIntersectionVisitor)
            mIntersectionVisitor = new IntersectionVisitorWithIgnoreList;

        mIntersectionVisitor->mMelee.reset();
        mIntersectionVisitor->setIgnoreList(ignoreList);
        mIntersectionVisitor->setContainsPagedRefs(false);
        mIntersectionVisitor->setIgnoreMissileItems(ignoreMissileItems);
        mIntersectionVisitor->setSkipRagdolls(false);
        mIntersectionVisitor->setActorsOnly(false);
        mIntersectionVisitor->setCorpseBatchRoot(
            mObjects && mObjects->getCorpseBatcher() ? mObjects->getCorpseBatcher()->getBatchRoot() : nullptr);
        mIntersectionVisitor->setPropBatchRoot(
            mObjects && mObjects->getCorpseBatcher() ? mObjects->getCorpseBatcher()->getPropBatchRoot() : nullptr);
        mIntersectionVisitor->setDynamicRigidBatchRoot(
            mObjects && mObjects->getDynamicRigidBatcher() ? mObjects->getDynamicRigidBatcher()->getRoot() : nullptr);
        mIntersectionVisitor->setWorldSkinBatchRoot(SceneUtil::RigGeometry::getWorldSkinRoot());
        mIntersectionVisitor->setContainerRoots(mViewer->getCamera(), mSceneRoot.get());

        MWWorld::Scene* worldScene = MWBase::Environment::get().getWorldScene();
        for (const auto& ptr : ignoreList)
        {
            if (worldScene->isPagedRef(ptr))
            {
                mIntersectionVisitor->setContainsPagedRefs(true);
                intersector->setIntersectionLimit(osgUtil::LineSegmentIntersector::NO_LIMIT);
                break;
            }
        }

        mIntersectionVisitor->setTraversalNumber(mViewer->getFrameStamp()->getFrameNumber());
        mIntersectionVisitor->setFrameStamp(mViewer->getFrameStamp());
        mIntersectionVisitor->setIntersector(intersector);
        // Terrain picks its LOD from the eye point.
        mIntersectionVisitor->setReferenceEyePoint(osg::Vec3f());
        mIntersectionVisitor->setReferenceEyePointCoordinateFrame(osgUtil::Intersector::VIEW);

        unsigned int mask = ~0u;
        mask &= ~(Mask_RenderToTexture | Mask_Sky | Mask_Debug | Mask_Effect | Mask_Water | Mask_SimpleWater
            | Mask_Groundcover | Mask_PlayerShadow);
        if (ignorePlayer)
            mask &= ~(Mask_Player);
        if (ignoreActors)
            mask &= ~(Mask_Actor | Mask_ActorPickOnly | Mask_Player);
        if (ignoreTerrain)
            mask &= ~(Mask_Terrain);

        mIntersectionVisitor->setTraversalMask(mask);
        return mIntersectionVisitor;
    }

    namespace
    {
        // A traversal below the camera has no view matrix. Without a world-space eye,
        // a terrain cache miss can synchronously build paged geometry around (0, 0, 0).
        void intersectWorld(osg::Node& root, osgUtil::IntersectionVisitor& visitor, const osg::Vec3f& eye)
        {
            visitor.setReferenceEyePoint(eye);
            visitor.setReferenceEyePointCoordinateFrame(osgUtil::Intersector::MODEL);
            root.accept(visitor);
        }

        // Only surfaces that never move keep blood: statics, merged static
        // chunks and terrain. Doors, containers, items and actors are skipped.
        constexpr unsigned BloodSurfaceMask = ~0u
            & ~(Mask_RenderToTexture | Mask_Sky | Mask_Debug | Mask_Effect | Mask_Water | Mask_SimpleWater
                | Mask_Groundcover | Mask_Actor | Mask_ActorPickOnly | Mask_Player | Mask_FirstPerson | Mask_Object
                | Mask_ObjectPickOnly | Mask_ParticleSystem | Mask_WeatherParticles | Mask_Sun);

        struct BloodTriangles
        {
            std::vector<std::array<unsigned, 3>> triangles;
            void operator()(unsigned a, unsigned b, unsigned c) { triangles.push_back({ a, b, c }); }
        };
    }

    void RenderingManager::collectBloodSurfaces(const osg::Vec3f& center, float radius,
        std::vector<osg::Vec3d>& positions, std::vector<std::array<unsigned, 3>>& triangles)
    {
        const osg::Vec3f extent(radius, radius, radius);
        const osg::BoundingBox box(center - extent, center + extent);
        osg::Polytope polytope;
        polytope.setToBoundingBox(box);
        osg::ref_ptr<osgUtil::PolytopeIntersector> intersector(
            new osgUtil::PolytopeIntersector(osgUtil::Intersector::MODEL, polytope));
        intersector->setPrimitiveMask(osgUtil::PolytopeIntersector::TRIANGLE_PRIMITIVES);
        // collectBloodSurfaces deduplicates hits by (drawable, matrix) and then scans the
        // drawable's triangles directly against box, so one hit per drawable is sufficient
        // and avoids allocating thousands of redundant PolytopeIntersector intersections.
        intersector->setIntersectionLimit(osgUtil::Intersector::LIMIT_ONE_PER_DRAWABLE);
        auto visitor = getIntersectionVisitor(intersector, true, true);
        // Heights are sampled below, but paged statics still traverse the terrain tree.
        visitor->setTraversalMask(BloodSurfaceMask & ~Mask_Terrain);
        intersectWorld(*mRootNode, *visitor, center);
        const MWWorld::Ptr player = mPlayerAnimation ? mPlayerAnimation->getPtr() : MWWorld::Ptr();
        if (!player.isEmpty() && player.isInCell() && (player.getCell()->getCell()->isExterior()))
        {
            const ESM::RefId worldspace = player.getCell()->getCell()->getWorldSpace();
            const auto world = MWBase::Environment::get().getWorld();
            const float step = std::clamp(radius / 5.f, 8.f, 32.f);
            const int n = int(std::ceil(radius / step));
            const unsigned first = unsigned(positions.size());
            bool near = false;
            for (int y = -n; y <= n; ++y)
                for (int x = -n; x <= n; ++x)
                {
                    osg::Vec3f p = center + osg::Vec3f(x * step, y * step, 0.f);
                    p.z() = world->getTerrainHeightAt(p, worldspace) + .3f;
                    near |= std::abs(p.z() - center.z()) < radius;
                    positions.push_back(osg::Vec3d(p));
                }
            if (!near)
                positions.resize(first);
            else
            {
                const unsigned side = unsigned(2 * n + 1);
                for (unsigned y = 0; y + 1 < side; ++y)
                    for (unsigned x = 0; x + 1 < side; ++x)
                    {
                        const unsigned a = first + y * side + x;
                        triangles.push_back({ a, a + 1, a + side + 1 });
                        triangles.push_back({ a, a + side + 1, a + side });
                    }
            }
        }
        struct SeenBloodDrawable
        {
            const osg::Drawable* drawable = nullptr;
            const osg::RefMatrix* matrixPtr = nullptr;
            osg::Matrixd matrix;
        };
        std::vector<SeenBloodDrawable> seen;
        std::vector<int> remap;
        osg::TriangleIndexFunctor<BloodTriangles> functor;
        for (const auto& hit : intersector->getIntersections())
        {
            if (!hit.drawable)
                continue;
            const osg::RefMatrix* matPtr = hit.matrix.get();
            const osg::Matrixd matrix = matPtr ? osg::Matrixd(*matPtr) : osg::Matrixd();
            const bool duplicate = std::any_of(seen.begin(), seen.end(), [&](const SeenBloodDrawable& entry) {
                return entry.drawable == hit.drawable.get()
                    && (entry.matrixPtr == matPtr || entry.matrix == matrix);
            });
            if (duplicate)
                continue;
            seen.push_back(SeenBloodDrawable{ hit.drawable.get(), matPtr, matrix });
            const auto* geometry = hit.drawable->asGeometry();
            if (!geometry)
                continue;
            const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray());
            if (!vertices || vertices->empty())
                continue;
            functor.triangles.clear();
            const_cast<osg::Geometry*>(geometry)->accept(functor);
            remap.assign(vertices->size(), -1);
            for (const auto& t : functor.triangles)
            {
                if (t[0] >= vertices->size() || t[1] >= vertices->size() || t[2] >= vertices->size())
                    continue;
                osg::BoundingBox triangleBox;
                std::array<osg::Vec3d, 3> world;
                for (unsigned k = 0; k < 3; ++k)
                {
                    world[k] = osg::Vec3d((*vertices)[t[k]]) * matrix;
                    triangleBox.expandBy(osg::Vec3f(world[k]));
                }
                if (!triangleBox.intersects(box))
                    continue;
                std::array<unsigned, 3> output;
                for (unsigned k = 0; k < 3; ++k)
                {
                    if (remap[t[k]] < 0)
                    {
                        remap[t[k]] = int(positions.size());
                        positions.push_back(world[k]);
                    }
                    output[k] = unsigned(remap[t[k]]);
                }
                triangles.push_back(output);
                if (triangles.size() > 60000)
                    return;
            }
        }
    }

    RenderingManager::RayResult RenderingManager::castRay(const osg::Vec3f& origin, const osg::Vec3f& dest,
        bool ignorePlayer, bool ignoreActors, bool ignoreTerrain, std::span<const MWWorld::Ptr> ignoreList,
        bool melee, bool skipRagdolls, bool includeAdaptiveGuards)
    {
        osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector(
            new osgUtil::LineSegmentIntersector(osgUtil::LineSegmentIntersector::MODEL, origin, dest));
        intersector->setIntersectionLimit(melee ? osgUtil::LineSegmentIntersector::NO_LIMIT
            : osgUtil::LineSegmentIntersector::LIMIT_NEAREST);

        auto visitor = getIntersectionVisitor(intersector, ignorePlayer, ignoreActors, ignoreTerrain, ignoreList);
        const bool effectiveSkipRagdolls = skipRagdolls || ignoreActors;
        mIntersectionVisitor->setSkipRagdolls(effectiveSkipRagdolls);
        // Cull distant cell objects before searching their user data for excluded Ptrs,
        // even when there is only one ray (e.g. NPC swings and scenery placement checks).
        if (effectiveSkipRagdolls && !ignoreList.empty())
            mIntersectionVisitor->mMelee.emplace(origin, std::span(&dest, 1));
        intersectWorld(*mRootNode, *visitor, origin);
        mIntersectionVisitor->mMelee.reset();

        RayResult result = getIntersectionResult(intersector, mIntersectionVisitor, ignoreList, melee);
        if (melee && !ignoreActors && includeAdaptiveGuards && Settings::game().mDarkMessiahNpcCombat)
            intersectMeleeGuards(result, origin, dest, ignoreList);
        return result;
    }

    void RenderingManager::flushWeaponSweepDebug(float dt)
    {
        if (mWeaponSweepDebug && mWeaponSweepDebug->isEnabled())
            mWeaponSweepDebug->update(dt);
    }

    std::optional<RenderingManager::AdaptiveGuardCandidate> RenderingManager::resolveAdaptiveGuardCandidate(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& player, std::span<const MWWorld::Ptr> ignoreList) const
    {
        if (actor == player || (!actor.getClass().isNpc() && !actor.getClass().hasInventoryStore(actor))
            || (!ignoreList.empty() && std::find(ignoreList.begin(), ignoreList.end(), actor) != ignoreList.end()))
            return std::nullopt;
        const auto& stats = actor.getClass().getCreatureStats(actor);
        if (stats.isDead()
            || (!(stats.mBrutalNpcGuardRequested && stats.mBrutalBlockRaised) && !stats.mBrutalBlockAttackBracing))
            return std::nullopt;
        const auto* npc = dynamic_cast<const WeaponActorAnimation*>(getAnimation(actor));
        if (!npc || !npc->hasNpcGuardMeshForCombat()
            || (!actor.getClass().isNpc() && !actor.getClass().isBipedal(actor)
                && !npc->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Guard)))
            return std::nullopt;
        return AdaptiveGuardCandidate{ actor, npc, stats.mBrutalParry };
    }

    void RenderingManager::intersectMeleeGuards(RayResult& result, const osg::Vec3f& origin, const osg::Vec3f& dest,
        std::span<const MWWorld::Ptr> ignoreList, const std::vector<AdaptiveGuardCandidate>* preResolvedCandidates)
    {
        const osg::Vec3f segment = dest - origin;
        const float lengthSquared = segment.length2();
        if (lengthSquared > 1e-6f)
        {
            // Authored shield transforms can already have been restored for
            // the next animation update. Insert the actual guard surfaces in
            // front-to-back order, retaining their owner even if that owner's
            // body is outside this ray and another actor stands behind it.
            std::vector<AdaptiveGuardCandidate> localCandidates;
            const std::vector<AdaptiveGuardCandidate>* candidates = preResolvedCandidates;
            if (!candidates)
            {
                std::vector<MWWorld::Ptr> nearbyActors;
                MWBase::Environment::get().getMechanicsManager()->getActorsInRange(
                    origin, std::sqrt(lengthSquared) + 128.f, nearbyActors);
                const MWWorld::Ptr player = MWMechanics::getPlayer();
                localCandidates.reserve(nearbyActors.size());
                for (const auto& actor : nearbyActors)
                {
                    if (auto cand = resolveAdaptiveGuardCandidate(actor, player, ignoreList))
                        localCandidates.push_back(std::move(*cand));
                }
                candidates = &localCandidates;
            }
            float closest = result.mHit ? result.mRatio : 1.f;
            for (const AdaptiveGuardCandidate& cand : *candidates)
            {
                const auto guard = cand.animation->traceNpcGuardMeshForCombat(origin, origin + segment * closest);
                if (!guard || !std::isfinite(guard->gap) || guard->gap > MWMechanics::sNpcGuardContactMargin)
                    continue;
                const float ratio = (guard->point - origin) * segment / lengthSquared;
                if (!std::isfinite(ratio) || ratio < 0.f || ratio > closest)
                    continue;
                RayResult contact;
                contact.mHit = true;
                contact.mHitObject = cand.actor;
                contact.mHitPart = cand.parry ? ESM::PRT_Weapon : ESM::PRT_Shield;
                contact.mHitPointWorld = guard->point;
                contact.mHitNormalWorld = -segment / std::sqrt(lengthSquared);
                contact.mRatio = ratio;
                result = contact;
                closest = ratio;
            }
        }
    }

    void RenderingManager::castPlayerMeleeRays(const osg::Vec3f& origin, std::span<const osg::Vec3f> ends,
        const std::function<bool(const RayResult&)>& accept)
    {
        using Ray = osgUtil::LineSegmentIntersector;
        osg::ref_ptr<osgUtil::IntersectorGroup> group = new osgUtil::IntersectorGroup;
        auto& rays = group->getIntersectors();
        rays.reserve(8);
        auto visitor = getIntersectionVisitor(group, true, false);
        mIntersectionVisitor->setSkipRagdolls(true);
        mIntersectionVisitor->mMelee.emplace(origin, ends);

        std::vector<AdaptiveGuardCandidate> guardCandidates;
        if (Settings::game().mDarkMessiahNpcCombat && !ends.empty())
        {
            float maxLengthSquared = 0.f;
            for (const auto& end : ends)
                maxLengthSquared = std::max(maxLengthSquared, (end - origin).length2());
            if (maxLengthSquared > 1e-6f)
            {
                std::vector<MWWorld::Ptr> nearbyActors;
                MWBase::Environment::get().getMechanicsManager()->getActorsInRange(
                    origin, std::sqrt(maxLengthSquared) + 128.f, nearbyActors);
                const MWWorld::Ptr player = MWMechanics::getPlayer();
                guardCandidates.reserve(nearbyActors.size());
                for (const auto& actor : nearbyActors)
                {
                    if (auto cand = resolveAdaptiveGuardCandidate(actor, player, {}))
                        guardCandidates.push_back(std::move(*cand));
                }
            }
        }

        bool done = false;
        for (std::size_t next = 0; !done && next < ends.size();)
        {
            // Trace the centre individually for early exits.
            const std::size_t groupSize = next < 8 ? 1 : (next < 16 ? 4 : 8);
            const auto samples = ends.subspan(next, std::min(groupSize, ends.size() - next));
            for (const auto& end : samples)
            {
                // A carried weapon may precede the body. Keep all ordered intersections.
                osg::ref_ptr<Ray> ray = new Ray(Ray::MODEL, origin, end);
                ray->setIntersectionLimit(Ray::NO_LIMIT);
                group->addIntersector(ray);
            }
            // Keep the cheap early exit for single central rays. Amortize mesh
            // checks only once we actually have a batch to trace.
            if (samples.size() > 1 && mIntersectionVisitor->mMelee->mEnds.empty())
                mIntersectionVisitor->mMelee->mEnds = ends.subspan(next);
            visitor->setIntersector(samples.size() == 1 ? rays.front().get() : group.get());
            intersectWorld(*mRootNode, *visitor, origin);
            for (std::size_t i = 0; i < samples.size(); ++i)
            {
                auto* ray = static_cast<Ray*>(rays[i].get());
                auto hit = getIntersectionResult(ray, visitor, {}, true);
                if (!guardCandidates.empty())
                    intersectMeleeGuards(hit, origin, samples[i], {}, &guardCandidates);
                if (hit.mHit && accept(hit))
                {
                    done = true;
                    break;
                }
            }
            group->clear();
            next += samples.size();
        }
        mIntersectionVisitor->mMelee.reset();
    }

    // Derived from sunspotdark/morrowind-modern-physics
    // (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40), GPLv3.
    RenderingManager::SurfaceResult RenderingManager::castRayForSurface(
        const osg::Vec3f& origin, const osg::Vec3f& dest)
    {
        osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector(
            new osgUtil::LineSegmentIntersector(osgUtil::LineSegmentIntersector::MODEL, origin, dest));
        intersector->setIntersectionLimit(osgUtil::LineSegmentIntersector::LIMIT_NEAREST);
        auto visitor = getIntersectionVisitor(intersector, true, true, false, {}, true);
        intersectWorld(*mRootNode, *visitor, origin);

        SurfaceResult result;
        if (!intersector->containsIntersections())
            return result;
        const osgUtil::LineSegmentIntersector::Intersection& intersection = intersector->getFirstIntersection();
        result.mHit = true;
        result.mPosition = intersection.getWorldIntersectPoint();
        result.mNormal = intersection.getWorldIntersectNormal();
        for (osg::Node* node : intersection.nodePath)
        {
            if (node->getNodeMask() == Mask_Terrain)
                result.mTerrain = true;
            SceneUtil::forEachUserData<MWWorld::Ptr>(*node, [&](const MWWorld::Ptr& ptr) { result.mObject = ptr; });
        }

        // The base texture, looking from the drawable up towards the root, as rendering would apply it.
        const auto findTexture = [](const osg::StateSet* stateSet) -> std::string {
            if (stateSet == nullptr)
                return {};
            for (unsigned int unit = 0; unit < stateSet->getTextureAttributeList().size(); ++unit)
            {
                const auto* texture = dynamic_cast<const osg::Texture*>(
                    stateSet->getTextureAttribute(unit, osg::StateAttribute::TEXTURE));
                if (texture == nullptr || texture->getNumImages() == 0 || texture->getImage(0) == nullptr)
                    continue;
                if (unit == 0 || texture->getName() == "diffuseMap")
                    return texture->getImage(0)->getFileName();
            }
            return {};
        };
        if (intersection.drawable)
            result.mTexture = findTexture(intersection.drawable->getStateSet());
        for (auto it = intersection.nodePath.rbegin(); result.mTexture.empty() && it != intersection.nodePath.rend();
             ++it)
            result.mTexture = findTexture((*it)->getStateSet());
        return result;
    }

    std::vector<float> RenderingManager::findSegmentCandidates(
        std::span<const std::pair<osg::Vec3f, osg::Vec3f>> segments, std::span<const unsigned> buckets,
        bool ignorePlayer, bool ignoreActors, std::span<const MWWorld::Ptr> ignoreList, bool skipRagdolls)
    {
        if (segments.empty())
            return {};

        osg::ref_ptr<SwordSegmentIntersector> intersector = new SwordSegmentIntersector(segments, buckets);
        auto visitor = getIntersectionVisitor(intersector, ignorePlayer, ignoreActors, false, ignoreList);
        mIntersectionVisitor->setSkipRagdolls(skipRagdolls || ignoreActors);
        intersectWorld(*mRootNode, *visitor, segments.front().first);
        return intersector->ratios();
    }

    std::vector<SwordSegmentHit> RenderingManager::findSegmentHits(
        std::span<const std::pair<osg::Vec3f, osg::Vec3f>> segments, std::span<const unsigned> buckets,
        bool ignorePlayer, bool ignoreActors, std::span<const MWWorld::Ptr> ignoreList, bool skipRagdolls,
        bool actorsOnly, std::span<const std::uint8_t> segmentCombatOnly,
        const std::vector<MWWorld::Ptr>* allowedActors)
    {
        if (segments.empty())
            return {};

        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Ptr playerPtr = MWMechanics::getPlayer();
        const bool dmNpcCombat = Settings::game().mDarkMessiahNpcCombat;
        const bool animalCutsEnabled = Settings::game().mBrutalEnabled && Settings::game().mBrutalDismemberment
            && Settings::game().mBrutalRagdoll;

        std::vector<const RefnumMarker*> refnumMarkers;
        auto classifier = [&](osgUtil::IntersectionVisitor& iv,
                              osg::Drawable* drawable) -> SwordSegmentIntersector::DrawableClassification {
            constexpr auto nonObjectWorldMask = Mask_Terrain | Mask_Water;
            SwordSegmentIntersector::DrawableClassification info;
            const osg::NodePath& path = iv.getNodePath();
            const MWWorld::Ptr* hitPtr = nullptr;
            bool hasNonObjectWorld = false;
            bool hasStaticMask = false;
            bool hasActorOrObjectMask = false;
            refnumMarkers.clear();
            auto scanNode = [&](osg::Node* node) {
                const auto nodeMask = node->getNodeMask();
                if (nodeMask != ~0u)
                {
                    if (nodeMask & nonObjectWorldMask)
                        hasNonObjectWorld = true;
                    if (nodeMask & Mask_Static)
                        hasStaticMask = true;
                    if (nodeMask & (Mask_Actor | Mask_Player | Mask_Object | Mask_ActorPickOnly | Mask_ObjectPickOnly))
                        hasActorOrObjectMask = true;
                }
                SceneUtil::forEachUserData<MWWorld::Ptr>(*node, [&](const MWWorld::Ptr& ptr) {
                    if (std::find(ignoreList.begin(), ignoreList.end(), ptr) == ignoreList.end())
                        hitPtr = &ptr;
                });
                SceneUtil::forEachUserData<RefnumMarker>(
                    *node, [&](const RefnumMarker& marker) { refnumMarkers.push_back(&marker); });
            };
            for (osg::Node* node : path)
                scanNode(node);
            if (drawable && (path.empty() || path.back() != drawable))
                scanNode(drawable);

            info.nonObjectWorld = hasNonObjectWorld;

            if (!refnumMarkers.empty())
            {
                // ObjectPaging (Mask_Static only) excludes movable scenery, items, and actors,
                // while CorpseBatcher uses Mask_Actor and PropBatcher uses Mask_Object.
                // Requiring hasStaticMask && !hasActorOrObjectMask ensures combatOnly reach/margin
                // segments only skip pure static geometry and never batched corpses or sleeping props.
                info.wallOnly = hasNonObjectWorld || (hasStaticMask && !hasActorOrObjectMask);
                if (refnumMarkers[0]->mNumVertices == 0)
                {
                    const ESM::RefNum target = refnumMarkers[0]->mRefnum;
                    const bool ignored = std::any_of(ignoreList.begin(), ignoreList.end(),
                        [target](const auto& ptr) { return target == ptr.getCellRef().getRefNum(); });
                    if (ignored)
                    {
                        if (!info.nonObjectWorld)
                        {
                            info.skip = true;
                            return info;
                        }
                        info.ownerKey = 2u;
                        return info;
                    }
                    info.singleRefnum = target;
                    info.ownerKey = SwordSegmentIntersector::refnumOwnerKey(target);
                    return info;
                }
                unsigned int vertexCounter = 0;
                info.refnumSpans.reserve(refnumMarkers.size());
                bool anyUnignored = false;
                for (const RefnumMarker* marker : refnumMarkers)
                {
                    const bool ignored = std::any_of(ignoreList.begin(), ignoreList.end(),
                        [target = marker->mRefnum](const auto& ptr) { return target == ptr.getCellRef().getRefNum(); });
                    if (!ignored)
                        anyUnignored = true;
                    if (marker->mNumVertices == 0)
                    {
                        info.refnumSpans.push_back({ 0u, marker->mRefnum, ignored });
                        break;
                    }
                    vertexCounter += marker->mNumVertices;
                    info.refnumSpans.push_back({ vertexCounter, marker->mRefnum, ignored });
                }
                if (!anyUnignored && !info.nonObjectWorld)
                {
                    info.skip = true;
                    return info;
                }
                return info;
            }

            if (hitPtr && !hitPtr->isEmpty())
            {
                if (actorsOnly && allowedActors
                    && std::find(allowedActors->begin(), allowedActors->end(), *hitPtr) == allowedActors->end())
                {
                    info.skip = true;
                    return info;
                }
                if (!hitPtr->getClass().isActor() && !hitPtr->getClass().isItem(*hitPtr) && world
                    && world->getSceneryMass(*hitPtr) <= 0.f)
                {
                    info.wallOnly = true;
                }
                const auto* animation = world ? world->getAnimation(*hitPtr) : nullptr;
                const auto classified = classifyMeleeEquipmentPart(*hitPtr, animation, path, playerPtr, dmNpcCombat);
                if (classified.skip)
                {
                    info.skip = true;
                    return info;
                }
                int part = classified.part;
                if (part < 0 && animation && hitPtr->getType() == ESM::REC_CREA && animalCutsEnabled)
                {
                    if (const auto* rig = MWPhysics::classifyDismemberment(*hitPtr, animation).animal)
                    {
                        if (const auto* skin = dynamic_cast<const SceneUtil::RigGeometry*>(drawable))
                        {
                            info.animalSkin = skin;
                            info.animalRig = rig;
                        }
                        else
                        {
                            const auto& cuts = rig->mAnimalCuts;
                            for (auto it = path.rbegin(); it != path.rend(); ++it)
                                if ((part = cuts.hitPart(*rig, (*it)->getName())) >= 0)
                                    break;
                        }
                    }
                }

                info.object = *hitPtr;
                info.hitPart = part;
                info.ownerKey = reinterpret_cast<std::uintptr_t>(hitPtr->mRef);
                return info;
            }

            if (info.nonObjectWorld)
            {
                info.wallOnly = true;
                info.ownerKey = 2u;
                return info;
            }

            info.skip = true;
            return info;
        };

        osg::ref_ptr<SwordSegmentIntersector> intersector
            = new SwordSegmentIntersector(segments, buckets, std::move(classifier), segmentCombatOnly);
        auto visitor = getIntersectionVisitor(intersector, ignorePlayer, ignoreActors, actorsOnly, ignoreList);
        mIntersectionVisitor->setSkipRagdolls(skipRagdolls || ignoreActors);
        if (actorsOnly)
        {
            mIntersectionVisitor->setActorsOnly(true);
            visitor->setTraversalMask(
                visitor->getTraversalMask() & ~(Mask_Static | Mask_Terrain | Mask_Object | Mask_ObjectPickOnly));
        }
        intersectWorld(*mRootNode, *visitor, segments.front().first);
        auto hits = intersector->takeHits();

        // Post-pass: resolve RefNum -> Ptr (cached per unique RefNum) and creature RigGeometry
        // animal-cut hit parts only for the surviving layer hits, never per triangle.
        auto worldModel = MWBase::Environment::get().getWorldModel();
        std::unordered_map<std::uintptr_t, MWWorld::Ptr> refnumCache;
        for (auto& h : hits)
        {
            if (h.needsConfirm)
                continue;
            for (std::uint8_t li = 0; li < h.layerCount; ++li)
            {
                auto& layer = h.layers[li];
                if (layer.object.isEmpty() && layer.refnum.isSet())
                {
                    auto [it, inserted] = refnumCache.try_emplace(layer.ownerKey);
                    if (inserted)
                        it->second = worldModel->getPtr(layer.refnum);
                    layer.object = it->second;
                }
                if (layer.animalSkin && layer.animalRig && layer.hitPart < 0)
                {
                    layer.hitPart = layer.animalRig->mAnimalCuts.hitPart(*layer.animalRig,
                        layer.animalSkin->getHitBone(layer.primitiveIndex, osg::Vec3d(layer.localPoint)));
                }
            }
        }
        return hits;
    }

    RenderingManager::RayResult RenderingManager::castCameraToViewportRay(
        const float nX, const float nY, float maxDistance, bool ignorePlayer, bool ignoreActors, bool ignoreTerrain,
        bool skipRagdolls, osg::Vec3f* outFrom, osg::Vec3f* outTo)
    {
        osg::ref_ptr<osgUtil::LineSegmentIntersector> intersector(new osgUtil::LineSegmentIntersector(
            osgUtil::LineSegmentIntersector::PROJECTION, nX * 2.f - 1.f, nY * (-2.f) + 1.f));

        osg::Vec3d dist(0.f, 0.f, -maxDistance);

        dist = dist * mViewer->getCamera()->getProjectionMatrix();

        osg::Vec3d end = intersector->getEnd();
        end.z() = dist.z();
        intersector->setEnd(end);
        intersector->setIntersectionLimit(osgUtil::LineSegmentIntersector::LIMIT_NEAREST);

        if (outFrom || outTo)
        {
            const osg::Matrixd invVP = osg::Matrixd::inverse(
                mViewer->getCamera()->getViewMatrix() * mViewer->getCamera()->getProjectionMatrix());
            if (outFrom)
                *outFrom = osg::Vec3f(intersector->getStart() * invVP);
            if (outTo)
                *outTo = osg::Vec3f(intersector->getEnd() * invVP);
        }

        auto visitor = getIntersectionVisitor(intersector, ignorePlayer, ignoreActors, ignoreTerrain);
        static_cast<IntersectionVisitorWithIgnoreList*>(visitor.get())->setSkipRagdolls(skipRagdolls);
        mViewer->getCamera()->accept(*visitor);

        return getIntersectionResult(intersector, mIntersectionVisitor);
    }

    void RenderingManager::updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& updated)
    {
        mObjects->updatePtr(old, updated);
        mActorsPaths->updatePtr(old, updated);
    }

    void RenderingManager::spawnEffect(VFS::Path::NormalizedView model, std::string_view texture,
        const osg::Vec3f& worldPosition, float scale, bool isMagicVFX, bool useAmbientLight, std::string_view effectId,
        bool loop)
    {
        mEffectManager->addEffect(model, texture, worldPosition, scale, isMagicVFX, useAmbientLight, effectId, loop);
    }

    void RenderingManager::spawnBrutalImpact(std::string_view kind, const osg::Vec3f& position,
        const osg::Vec3f& direction, float intensity, bool power, int bloodType, std::string_view woundKind)
    {
        if (kind.starts_with("cut"))
            mEffectManager->queueCutBlood(kind, position, direction, intensity);
        else
            mEffectManager->spawnBrutalImpact(kind, position, direction, intensity, power, bloodType, woundKind);
    }

    bool RenderingManager::spawnBrutalDecapitation(const osg::Vec3f& lowerCenter, const osg::Vec3f& lowerNormal,
        const osg::Vec3f& upperCenter, const osg::Vec3f& upperNormal, const osg::Vec3f& inheritedVelocity,
        float intensityScale)
    {
        return mEffectManager->spawnBrutalDecapitation(lowerCenter, lowerNormal, upperCenter, upperNormal,
            inheritedVelocity, intensityScale);
    }

    std::map<std::string, double> RenderingManager::getBrutalImpactStats() const
    {
        return mEffectManager->getBrutalImpactStats();
    }

    void RenderingManager::removeEffect(std::string_view effectId)
    {
        mEffectManager->removeEffect(effectId);
    }

    std::string RenderingManager::liquidCommand(std::string_view args)
    {
        if (args.empty() || args == "help")
            return Liquid::Experiment::help({});
        if (args.starts_with("help "))
            return Liquid::Experiment::help(args.substr(5));
        if (args == "off")
        {
            mLiquid.reset();
            return "Liquid off";
        }
        if (args == "on")
        {
            if (!mLiquid)
                mLiquid = std::make_unique<LiquidSystem>(*mSceneRoot, *mResourceSystem->getSceneManager());
            return "Liquid on";
        }
        if (!mLiquid)
            throw std::runtime_error("Use liq on first");
        return mLiquid->command(args, *mCamera, mNearClip);
    }

    void RenderingManager::repeatLiquid(int scan)
    {
        if (mLiquid)
            mLiquid->repeat(scan, *mCamera, mNearClip);
    }

    void RenderingManager::notifyWorldSpaceChanged()
    {
        if (mLiquid)
            mLiquid->clear();
        mEffectManager->clear();
        mBrutalBlood->unloadSplats();
        mWater->clearRipples();
        if (mWeaponSweepDebug)
            mWeaponSweepDebug->clear();
    }

    void RenderingManager::clear()
    {
        mLiquid.reset();
        mCamera->setPlayerDeathTime(std::nullopt);
        mSky->setMoonColour(false);

        notifyWorldSpaceChanged();
        mBrutalBlood->clear();
        if (mWeaponSweepDebug)
            mWeaponSweepDebug->clear();
        if (mObjectPaging)
            mObjectPaging->clear();
    }

    MWRender::Animation* RenderingManager::getAnimation(const MWWorld::Ptr& ptr)
    {
        if (mPlayerAnimation.get() && ptr == mPlayerAnimation->getPtr())
            return mPlayerAnimation.get();

        return mObjects->getAnimation(ptr);
    }

    const MWRender::Animation* RenderingManager::getAnimation(const MWWorld::ConstPtr& ptr) const
    {
        if (mPlayerAnimation.get() && ptr == mPlayerAnimation->getPtr())
            return mPlayerAnimation.get();

        return mObjects->getAnimation(ptr);
    }

    PostProcessor* RenderingManager::getPostProcessor()
    {
        return mPostProcessor;
    }

    void RenderingManager::setupPlayer(const MWWorld::Ptr& player)
    {
        if (!mPlayerNode)
        {
            mPlayerNode = new SceneUtil::PositionAttitudeTransform;
            mPlayerNode->setNodeMask(Mask_Player);
            mPlayerNode->setName("Player Root");
            mSceneRoot->addChild(mPlayerNode);
        }

        mPlayerNode->setUserDataContainer(new osg::DefaultUserDataContainer);
        SceneUtil::addUserData(*mPlayerNode, player);

        player.getRefData().setBaseNode(mPlayerNode);

        mWater->removeEmitter(player);
        mWater->addEmitter(player);
    }

    void RenderingManager::applyPlayerShadowPose()
    {
        if (mPlayerAnimation)
            mPlayerAnimation->applyPlayerShadowPose();
    }

    void RenderingManager::renderPlayer(const MWWorld::Ptr& player)
    {
        if (mPlayerAnimation)
            mPlayerAnimation->removeFromScene();
        mPlayerAnimation = new NpcAnimation(player, player.getRefData().getBaseNode(), mResourceSystem, 0,
            NpcAnimation::VM_Normal, mFirstPersonFieldOfView);

        if (mSwordClinchPoseCallback)
            mSceneRoot->removeUpdateCallback(mSwordClinchPoseCallback);
        mSwordClinchPoseCallback = new SwordClinchPoseCallback(mPlayerAnimation.get());
        mSceneRoot->addUpdateCallback(mSwordClinchPoseCallback);
        mCamera->setAnimation(mPlayerAnimation.get());
        mCamera->attachTo(player);
    }

    void RenderingManager::rebuildPtr(const MWWorld::Ptr& ptr)
    {
        NpcAnimation* anim = nullptr;
        if (ptr == mPlayerAnimation->getPtr())
            anim = mPlayerAnimation.get();
        else
            anim = dynamic_cast<NpcAnimation*>(mObjects->getAnimation(ptr));
        if (anim)
        {
            anim->rebuild();
            if (mCamera->getTrackingPtr() == ptr)
            {
                mCamera->attachTo(ptr);
                mCamera->setAnimation(anim);
            }
        }
    }

    void RenderingManager::addWaterRippleEmitter(const MWWorld::Ptr& ptr)
    {
        mWater->addEmitter(ptr);
    }

    void RenderingManager::removeWaterRippleEmitter(const MWWorld::Ptr& ptr)
    {
        mWater->removeEmitter(ptr);
    }

    void RenderingManager::emitWaterRipple(const osg::Vec3f& pos)
    {
        mWater->emitRipple(pos);
    }

    void RenderingManager::updateProjectionMatrix()
    {
        if (mNearClip < 0.0f)
            throw std::runtime_error("Near clip is less than zero");
        if (mViewDistance < mNearClip)
            throw std::runtime_error("Viewing distance is less than near clip");

        const int width = Settings::video().mResolutionX;
        const int height = Settings::video().mResolutionY;

        const double aspect = (height == 0) ? 1.0 : static_cast<double>(width) / height;
        const float fov = mFieldOfViewOverridden ? mFieldOfViewOverride : mFieldOfView;

        osg::Matrix unreversedProjectionMatrix = osg::Matrix::perspective(fov, aspect, mNearClip, mViewDistance);

        osg::Matrix projectionMatrix = SceneUtil::AutoDepth::isReversed()
            ? SceneUtil::getReversedZProjectionMatrixAsPerspective(fov, aspect, mNearClip, mViewDistance)
            : unreversedProjectionMatrix;

        if (width != 0 && height != 0)
        {
            const osg::Vec2f projectionOffset = getProjectionOffset();
            double offsetX = (projectionOffset.x() / width) * 2.0;
            double offsetY = (projectionOffset.y() / height) * 2.0;

            const osg::Matrix translation = osg::Matrix::translate(offsetX, offsetY, 0.0);

            projectionMatrix.postMult(translation);
            unreversedProjectionMatrix.postMult(translation);
        }

        // We always set the cameras projection matrix to the un-reversed variant for correct frustum culling.
        mViewer->getCamera()->setProjectionMatrix(unreversedProjectionMatrix);

        mPerViewUniformStateUpdater->setProjectionMatrix(projectionMatrix);

        mSharedUniformStateUpdater->setNear(mNearClip);
        mSharedUniformStateUpdater->setFar(mViewDistance);

        if (Stereo::getStereo())
        {
            auto res = Stereo::Manager::instance().eyeResolution();
            setScreenRes(res.x(), res.y());
            Stereo::Manager::instance().setMasterProjectionMatrix(mPerViewUniformStateUpdater->getProjectionMatrix());
        }
        else
        {
            setScreenRes(width, height);
        }

        // Since our fog is not radial yet, we should take FOV in account, otherwise terrain near viewing distance may
        // disappear. Limit FOV here just for sure, otherwise viewing distance can be too high.
        float distanceMult = std::cos(osg::DegreesToRadians(std::min(fov, 140.f)) / 2.f);
        mTerrain->setViewDistance(mViewDistance * (distanceMult ? 1.f / distanceMult : 1.f));

        if (mPostProcessor)
        {
            mPostProcessor->getStateUpdater()->setProjectionMatrix(mPerViewUniformStateUpdater->getProjectionMatrix());
            mPostProcessor->getStateUpdater()->setFov(fov);
        }
    }

    void RenderingManager::setScreenRes(int width, int height)
    {
        mSharedUniformStateUpdater->setScreenRes(static_cast<float>(width), static_cast<float>(height));
    }

    void RenderingManager::updateTextureFiltering()
    {
        mResourceSystem->getSceneManager()->setFilterSettings(Settings::general().mTextureMagFilter,
            Settings::general().mTextureMinFilter, Settings::general().mTextureMipmap,
            static_cast<float>(Settings::general().mAnisotropy));

        mTerrain->updateTextureFiltering();
        if (mBrutalBlood)
        {
            mBrutalBlood->invalidateStateCaches();
            if (mObjects)
                mObjects->refreshBloodDecals();
        }
    }

    void RenderingManager::updateAmbient()
    {
        osg::Vec4f color = mAmbientColor;

        if (mNightEyeFactor > 0.f)
            color += osg::Vec4f(0.7f, 0.7f, 0.7f, 0.0f) * mNightEyeFactor;

        mSunLight->setAmbient(color);

        mPostProcessor->getStateUpdater()->setAmbientColor(color);
        mStateUpdater->setAmbientColor(color);
    }

    RenderingManager::WorldspaceChunkMgr& RenderingManager::getWorldspaceChunkMgr(ESM::RefId worldspace)
    {
        auto existingChunkMgr = mWorldspaceChunks.find(worldspace);
        if (existingChunkMgr != mWorldspaceChunks.end())
            return existingChunkMgr->second;
        RenderingManager::WorldspaceChunkMgr newChunkMgr;

        const float lodFactor = Settings::terrain().mLodFactor;
        const bool groundcover = Settings::groundcover().mEnabled && worldspace == ESM::Cell::sDefaultWorldspaceId;
        const bool distantTerrain = Settings::terrain().mDistantTerrain;
        const double expiryDelay = Settings::cells().mCacheExpiryDelay;
        if (distantTerrain || groundcover)
        {
            const int compMapResolution = Settings::terrain().mCompositeMapResolution;
            const int compMapPower = Settings::terrain().mCompositeMapLevel;
            const float compMapLevel = static_cast<float>(std::pow(2, compMapPower));
            const int vertexLodMod = Settings::terrain().mVertexLodMod;
            const float maxCompGeometrySize = Settings::terrain().mMaxCompositeGeometrySize;
            const bool debugChunks = Settings::terrain().mDebugChunks;
            auto quadTreeWorld = std::make_unique<Terrain::QuadTreeWorld>(mSceneRoot, mRootNode, mResourceSystem,
                mTerrainStorage.get(), Mask_Terrain, Mask_PreCompile, Mask_Debug, compMapResolution, compMapLevel,
                lodFactor, vertexLodMod, maxCompGeometrySize, debugChunks, worldspace, expiryDelay);
            if (Settings::terrain().mObjectPaging)
            {
                newChunkMgr.mObjectPaging
                    = std::make_unique<ObjectPaging>(mResourceSystem->getSceneManager(), worldspace);
                quadTreeWorld->addChunkManager(newChunkMgr.mObjectPaging.get());
                mResourceSystem->addResourceManager(newChunkMgr.mObjectPaging.get());
            }
            if (groundcover)
            {
                const float groundcoverDistance = Settings::groundcover().mRenderingDistance;
                const float density = Settings::groundcover().mDensity;

                newChunkMgr.mGroundcover = std::make_unique<Groundcover>(
                    mResourceSystem->getSceneManager(), density, groundcoverDistance, mGroundCoverStore);
                quadTreeWorld->addChunkManager(newChunkMgr.mGroundcover.get());
                mResourceSystem->addResourceManager(newChunkMgr.mGroundcover.get());
            }
            newChunkMgr.mTerrain = std::move(quadTreeWorld);
        }
        else
            newChunkMgr.mTerrain = std::make_unique<Terrain::TerrainGrid>(mSceneRoot, mRootNode, mResourceSystem,
                mTerrainStorage.get(), Mask_Terrain, worldspace, expiryDelay, Mask_PreCompile, Mask_Debug);

        newChunkMgr.mTerrain->setTargetFrameRate(Settings::cells().mTargetFramerate);
        float distanceMult = std::cos(osg::DegreesToRadians(std::min(mFieldOfView, 140.f)) / 2.f);
        newChunkMgr.mTerrain->setViewDistance(mViewDistance * (distanceMult ? 1.f / distanceMult : 1.f));
        newChunkMgr.mTerrain->enableHeightCullCallback(Settings::terrain().mWaterCulling);

        return mWorldspaceChunks.emplace(worldspace, std::move(newChunkMgr)).first->second;
    }

    void RenderingManager::reportStats() const
    {
        osg::Stats* stats = mViewer->getViewerStats();
        unsigned int frameNumber = mViewer->getFrameStamp()->getFrameNumber();
        if (stats->collectStats("resource"))
        {
            mTerrain->reportStats(frameNumber, stats);
            if (mObjects)
                if (const auto* batcher = mObjects->getCorpseBatcher())
                {
                    stats->setAttribute(frameNumber, "CorpseBatch Baked", static_cast<double>(batcher->bakedCount()));
                    stats->setAttribute(frameNumber, "CorpseBatch Buckets", static_cast<double>(batcher->bucketCount()));
                    stats->setAttribute(
                        frameNumber, "CorpseBatch Drawables", static_cast<double>(batcher->batchDrawableCount()));
                }
        }
    }

    void RenderingManager::fillRenderTelemetry(MWPhysics::PhysicsTelemetry& out) const
    {
        const auto& rp = SceneUtil::RenderProfiler::lastCompleted();
        out.osgUpdateWallMs = rp.osgUpdateWallMs;
        out.osgRenderingTraversalsWallMs = rp.osgRenderingTraversalsWallMs;
        out.postUpdateSamplesMs = rp.postUpdateSamplesMs;
        out.luaFinishWaitMs = rp.luaFinishWaitMs;
        out.rigSkinMs = rp.rigSkinMs;
        out.rigCullOtherMs = rp.rigCullOtherMs;
        out.rigUpdateBoundsMs = rp.rigUpdateBoundsMs;
        out.lightListMs = rp.lightListMs;
        out.corpseBatchUpdateMs = rp.corpseBatchUpdateMs;
        out.rigCullCalls = rp.rigCullCalls;
        out.rigSkinExecuted = rp.rigSkinExecuted;
        out.rigSkinSkippedFrame = rp.rigSkinSkippedFrame;
        out.rigSkinSkippedPose = rp.rigSkinSkippedPose;
        out.rigVerticesSkinned = rp.rigVerticesSkinned;
        out.rigBoundsCalls = rp.rigBoundsCalls;
        out.rigBoundsUpdated = rp.rigBoundsUpdated;
        out.lightListCalls = rp.lightListCalls;
        out.lightListRecomputed = rp.lightListRecomputed;
        out.corpseBatchRebuilds = rp.corpseBatchRebuilds;
        out.corpseBatchUnbakes = rp.corpseBatchUnbakes;

        if (mObjects)
        {
            if (const auto* batcher = mObjects->getCorpseBatcher())
            {
                out.corpseBatchBaked = static_cast<std::uint32_t>(batcher->bakedCount());
                out.corpseBatchBuckets = static_cast<std::uint32_t>(batcher->bucketCount());
                out.corpseBatchDrawables = static_cast<std::uint32_t>(batcher->batchDrawableCount());
            }
        }

        if (!mViewer || !mViewer->getFrameStamp())
            return;

        const unsigned int curFrame = mViewer->getFrameStamp()->getFrameNumber();
        const unsigned int prevFrame = curFrame >= 1 ? curFrame - 1 : 0;
        const unsigned int drawFrame = curFrame >= 2 ? curFrame - 2 : prevFrame;

        auto readMs = [](osg::Stats* st, unsigned int fn, const std::string& key) -> double {
            double val = 0.0;
            if (st && st->getAttribute(fn, key, val))
                return val * 1000.0;
            return 0.0;
        };

        if (osg::Stats* vs = mViewer->getViewerStats())
        {
            out.osgEventMs = readMs(vs, prevFrame, "Event traversal time taken");
            out.osgUpdateMs = readMs(vs, prevFrame, "Update traversal time taken");
            out.engineMechanicsMs = readMs(vs, prevFrame, "mechanics_time_taken");
            out.engineWorldMs = readMs(vs, prevFrame, "world_time_taken");
            out.engineGuiMs = readMs(vs, prevFrame, "gui_time_taken");
            out.engineFocusMs = readMs(vs, prevFrame, "focusobject_time_taken");
            out.engineScriptMs = readMs(vs, prevFrame, "script_time_taken");
            out.engineLuaSyncMs = readMs(vs, prevFrame, "luasyncupdate_time_taken");
            out.engineLuaMs = readMs(vs, prevFrame, "lua_time_taken");
        }

        osgViewer::Viewer::Cameras cameras;
        mViewer->getCameras(cameras);
        for (osg::Camera* cam : cameras)
        {
            osg::Stats* cs = cam ? cam->getStats() : nullptr;
            if (!cs)
                continue;
            double v = 0.0;
            if (cs->getAttribute(drawFrame, "Cull traversal time taken", v))
                out.osgCullMs += v * 1000.0;
            if (cs->getAttribute(drawFrame, "Draw traversal time taken", v))
                out.osgDrawMs += v * 1000.0;
            if (cs->getAttribute(drawFrame, "GPU draw time taken", v))
                out.osgGpuMs += v * 1000.0;
            if (cs->getAttribute(drawFrame, "Visible number of drawables", v))
                out.osgVisibleDrawables += static_cast<std::uint32_t>(v);
            if (cs->getAttribute(drawFrame, "Number of StateGraphs", v))
                out.osgStateGraphs += static_cast<std::uint32_t>(v);
            if (cs->getAttribute(drawFrame, "Number of ordered leaves", v))
                out.osgOrderedLeaves += static_cast<std::uint32_t>(v);
            if (cs->getAttribute(drawFrame, "Visible vertex count", v))
                out.osgVisibleVertices += static_cast<std::uint32_t>(v);
            if (cs->getAttribute(drawFrame, "Visible number of PrimitiveSets", v))
                out.osgVisiblePrimitives += static_cast<std::uint32_t>(v);
        }
    }

    void RenderingManager::processChangedSettings(const Settings::CategorySettingVector& changed)
    {
        bool updateProjection = false;
        bool updateFilters = false;
        bool updateWater = false;

        for (Settings::CategorySettingVector::const_iterator it = changed.begin(); it != changed.end(); ++it)
        {
            if (it->first == "Camera" && it->second == "field of view")
            {
                mFieldOfView = Settings::camera().mFieldOfView;
                updateProjection = true;
            }
            else if (it->first == "Video" && (it->second == "resolution x" || it->second == "resolution y"))
            {
                updateProjection = true;
            }
            else if (it->first == "Camera" && it->second == "viewing distance")
            {
                setViewDistance(Settings::camera().mViewingDistance);
            }
            else if (it->first == "General"
                && (it->second == "texture filter" || it->second == "texture mipmap" || it->second == "anisotropy"))
            {
                updateFilters = true;
            }
            else if (it->first == "Water")
            {
                updateWater = true;
            }
            else if (it->first == "Shaders" && it->second == "minimum interior brightness")
            {
                if (MWMechanics::getPlayer().isInCell())
                    configureAmbient(*MWMechanics::getPlayer().getCell()->getCell());
            }
            else if (it->first == "Shaders"
                && (it->second == "force per pixel lighting" || it->second == "classic falloff"
                    || it->second == "clamp lighting"))
            {
                const bool wasRunning = mViewer->areThreadsRunning();
                if (wasRunning)
                    mViewer->stopThreading();
                struct ThreadResumeGuard
                {
                    osgViewer::Viewer* mViewer;
                    bool mResume;
                    ~ThreadResumeGuard()
                    {
                        if (mResume)
                            mViewer->startThreading();
                    }
                } resumeGuard{ mViewer.get(), wasRunning };

                auto defines = mResourceSystem->getSceneManager()->getShaderManager().getGlobalDefines();
                defines["forcePPL"] = Settings::shaders().mForcePerPixelLighting ? "1" : "0";
                defines["classicFalloff"] = Settings::shaders().mClassicFalloff ? "1" : "0";
                defines["clamp"] = Settings::shaders().mClampLighting ? "1" : "0";
                mResourceSystem->getSceneManager()->getShaderManager().setGlobalDefines(defines);
                if (mBrutalBlood)
                {
                    mBrutalBlood->invalidateStateCaches();
                    if (mObjects)
                        mObjects->refreshBloodDecals();
                }

                if (MWMechanics::getPlayer().isInCell() && it->second == "classic falloff")
                    configureAmbient(*MWMechanics::getPlayer().getCell()->getCell());
            }
            else if (it->first == "Shaders"
                && (it->second == "light radius multiplier" || it->second == "maximum light distance"
                    || it->second == "light fade start" || it->second == "max lights"
                    || it->second == "clustered lighting" || it->second == "particle point lighting"))
            {
                if (MWMechanics::getPlayer().isInCell())
                    configureAmbient(*MWMechanics::getPlayer().getCell()->getCell());

                LightManagerUpdateVisitor visitor;
                bool lightManagersUpdated = false;

                if (it->second == "max lights" || it->second == "clustered lighting"
                    || it->second == "particle point lighting")
                {
                    const bool wasRunning = mViewer->areThreadsRunning();
                    if (wasRunning)
                        mViewer->stopThreading();
                    struct ThreadResumeGuard
                    {
                        osgViewer::Viewer* mViewer;
                        bool mResume;
                        ~ThreadResumeGuard()
                        {
                            if (mResume)
                                mViewer->startThreading();
                        }
                    } resumeGuard{ mViewer.get(), wasRunning };

                    visitor.setDoThreadUnsafeOps(true);
                    mViewer->getSceneData()->accept(visitor);
                    lightManagersUpdated = true;

                    auto defines = mResourceSystem->getSceneManager()->getShaderManager().getGlobalDefines();
                    for (const auto& [name, key] : getLightRoot()->getLightDefines())
                        defines[name] = key;
                    defines["particlePointLighting"] = Settings::shaders().mParticlePointLighting ? "1" : "0";
                    mResourceSystem->getSceneManager()->getShaderManager().setGlobalDefines(defines);
                    if (mBrutalBlood)
                    {
                        mBrutalBlood->invalidateStateCaches();
                        if (mObjects)
                            mObjects->refreshBloodDecals();
                    }

                    mStateUpdater->reset();
                }

                if (!lightManagersUpdated)
                    mViewer->getSceneData()->accept(visitor);
            }
            else if (it->first == "Shadows")
            {
                const bool wasRunning = mViewer->areThreadsRunning();
                if (wasRunning)
                    mViewer->stopThreading();
                struct ThreadResumeGuard
                {
                    osgViewer::Viewer* mViewer;
                    bool mResume;
                    ~ThreadResumeGuard()
                    {
                        if (mResume)
                            mViewer->startThreading();
                    }
                } resumeGuard{ mViewer.get(), wasRunning };

                if (mPlayerAnimation && (it->second == "player shadows" || it->second == "enable shadows"))
                    mPlayerAnimation->updatePlayerShadow();
                mShadowManager->setupShadowSettings(
                    Settings::shadows(), mResourceSystem->getSceneManager()->getShaderManager());
                mShadowManager->setIndoorShadowCastingMask(getIndoorShadowCastingMask());
                mShadowManager->setOutdoorShadowCastingMask(getOutdoorShadowCastingMask());
                if (mSky->isEnabled())
                    mShadowManager->enableOutdoorMode();
                else
                    mShadowManager->enableIndoorMode(Settings::shadows());

                Shader::ShaderManager::DefineMap shadowDefines = mShadowManager->getShadowDefines(Settings::shadows());
                if (mAppliedShadowDefines != shadowDefines)
                {
                    auto defines = mResourceSystem->getSceneManager()->getShaderManager().getGlobalDefines();
                    for (const auto& [key, value] : mAppliedShadowDefines)
                        defines.erase(key);
                    for (const auto& [key, value] : shadowDefines)
                        defines[key] = value;
                    mResourceSystem->getSceneManager()->getShaderManager().setGlobalDefines(defines);
                    if (mBrutalBlood)
                    {
                        mBrutalBlood->invalidateStateCaches();
                        if (mObjects)
                            mObjects->refreshBloodDecals();
                    }
                    mAppliedShadowDefines = std::move(shadowDefines);
                }
            }
            else if (it->first == "Post Processing" && it->second == "enabled")
            {
                if (Settings::postProcessing().mEnabled)
                    mPostProcessor->enable();
                else
                {
                    mPostProcessor->disable();
                    if (auto* hud = MWBase::Environment::get().getWindowManager()->getPostProcessorHud())
                        hud->setVisible(false);
                }
            }
        }

        if (updateFilters || updateWater)
        {
            // Both categories rebuild the same static water geometry. Wait for draw once.
            struct ResumeDrawing
            {
                osgViewer::Viewer* mViewer;
                ~ResumeDrawing()
                {
                    if (mViewer)
                        mViewer->startThreading();
                }
            };
            const bool running = mViewer->areThreadsRunning();
            if (running)
                mViewer->stopThreading();
            const ResumeDrawing resume{ running ? mViewer.get() : nullptr };
            if (updateFilters)
                updateTextureFiltering();
            mWater->processChangedSettings(changed);
        }

        if (updateProjection)
        {
            updateProjectionMatrix();
        }
    }

    void RenderingManager::setViewDistance(float distance, bool delay)
    {
        mViewDistance = distance;

        if (delay)
        {
            mUpdateProjectionMatrix = true;
            return;
        }

        updateProjectionMatrix();
    }

    float RenderingManager::getTerrainHeightAt(const osg::Vec3f& pos, ESM::RefId worldspace)
    {
        return getWorldspaceChunkMgr(worldspace).mTerrain->getHeightAt(pos);
    }

    void RenderingManager::overrideFieldOfView(float val)
    {
        if (mFieldOfViewOverridden != true || mFieldOfViewOverride != val)
        {
            mFieldOfViewOverridden = true;
            mFieldOfViewOverride = val;
            updateProjectionMatrix();
        }
    }

    void RenderingManager::setFieldOfView(float val)
    {
        mFieldOfView = val;
        mUpdateProjectionMatrix = true;
    }

    float RenderingManager::getFieldOfView() const
    {
        return mFieldOfViewOverridden ? mFieldOfViewOverride : mFieldOfView;
    }

    osg::Vec3f RenderingManager::getHalfExtents(const MWWorld::ConstPtr& object) const
    {
        osg::Vec3f halfExtents(0, 0, 0);
        VFS::Path::Normalized modelName(object.getClass().getCorrectedModel(object));
        if (modelName.empty())
            return halfExtents;

        osg::ref_ptr<const osg::Node> node = mResourceSystem->getSceneManager()->getTemplate(modelName);
        osg::ComputeBoundsVisitor computeBoundsVisitor;
        computeBoundsVisitor.setTraversalMask(~(MWRender::Mask_ParticleSystem | MWRender::Mask_Effect));
        const_cast<osg::Node*>(node.get())->accept(computeBoundsVisitor);
        osg::BoundingBox bounds = computeBoundsVisitor.getBoundingBox();

        if (bounds.valid())
        {
            halfExtents[0] = std::abs(bounds.xMax() - bounds.xMin()) / 2.f;
            halfExtents[1] = std::abs(bounds.yMax() - bounds.yMin()) / 2.f;
            halfExtents[2] = std::abs(bounds.zMax() - bounds.zMin()) / 2.f;
        }

        return halfExtents;
    }

    osg::BoundingBox RenderingManager::getCullSafeBoundingBox(const MWWorld::Ptr& ptr) const
    {
        if (ptr.isEmpty())
            return {};

        osg::ref_ptr<SceneUtil::PositionAttitudeTransform> rootNode = ptr.getRefData().getBaseNode();

        // Recalculate bounds on the ptr's template when the object is not loaded or is loaded but paged
        MWWorld::Scene* worldScene = MWBase::Environment::get().getWorldScene();
        if (!rootNode || worldScene->isPagedRef(ptr))
        {
            const VFS::Path::Normalized model(ptr.getClass().getCorrectedModel(ptr));

            if (model.empty())
                return {};

            rootNode = new SceneUtil::PositionAttitudeTransform;
            // Hack even used by osg internally, osg's NodeVisitor won't accept const qualified nodes
            rootNode->addChild(const_cast<osg::Node*>(mResourceSystem->getSceneManager()->getTemplate(model).get()));

            const float refScale = ptr.getCellRef().getScale();
            rootNode->setScale({ refScale, refScale, refScale });
            const auto& rotation = ptr.getCellRef().getPosition().rot;
            if (!ptr.getClass().isActor())
                rootNode->setAttitude(osg::Quat(rotation[0], osg::Vec3(-1, 0, 0))
                    * osg::Quat(rotation[1], osg::Vec3(0, -1, 0)) * osg::Quat(rotation[2], osg::Vec3(0, 0, -1)));
            rootNode->setPosition(ptr.getCellRef().getPosition().asVec3());

            osg::ref_ptr<Animation> animation;

            if (ptr.getClass().isNpc())
            {
                rootNode->setNodeMask(Mask_Actor);
                animation = new NpcAnimation(ptr, osg::ref_ptr<osg::Group>(rootNode), mResourceSystem, true);
            }
        }

        SceneUtil::CullSafeBoundsVisitor computeBounds;
        computeBounds.setTraversalMask(~(MWRender::Mask_ParticleSystem | MWRender::Mask_Effect));
        rootNode->accept(computeBounds);

        return computeBounds.mBoundingBox;
    }

    void RenderingManager::resetFieldOfView()
    {
        if (mFieldOfViewOverridden == true)
        {
            mFieldOfViewOverridden = false;

            updateProjectionMatrix();
        }
    }
    void RenderingManager::exportSceneGraph(
        const MWWorld::Ptr& ptr, const std::filesystem::path& filename, const std::string& format)
    {
        osg::Node* node = mViewer->getSceneData();
        if (!ptr.isEmpty())
            node = ptr.getRefData().getBaseNode();

        SceneUtil::writeScene(node, filename, format);
    }

    LandManager* RenderingManager::getLandManager() const
    {
        return mTerrainStorage->getLandManager();
    }

    void RenderingManager::updateActorPath(const MWWorld::ConstPtr& actor, const std::deque<osg::Vec3f>& path,
        const DetourNavigator::AgentBounds& agentBounds, const osg::Vec3f& start, const osg::Vec3f& end) const
    {
        mActorsPaths->update(actor, path, agentBounds, start, end, mNavigator.getSettings());
    }

    void RenderingManager::removeActorPath(const MWWorld::ConstPtr& actor) const
    {
        mActorsPaths->remove(actor);
    }

    void RenderingManager::setNavMeshNumber(const std::size_t value)
    {
        mNavMeshNumber = value;
    }

    void RenderingManager::updateNavMesh()
    {
        if (!mNavMesh->isEnabled())
            return;

        const auto navMeshes = mNavigator.getNavMeshes();

        auto it = navMeshes.begin();
        for (std::size_t i = 0; it != navMeshes.end() && i < mNavMeshNumber; ++i)
            ++it;
        if (it == navMeshes.end())
        {
            mNavMesh->reset();
        }
        else
        {
            try
            {
                mNavMesh->update(it->second, mNavMeshNumber, mNavigator.getSettings());
            }
            catch (const std::exception& e)
            {
                Log(Debug::Error) << "NavMesh render update exception: " << e.what();
            }
        }
    }

    void RenderingManager::updateRecastMesh()
    {
        if (!mRecastMesh->isEnabled())
            return;

        mRecastMesh->update(mNavigator.getRecastMeshTiles(), mNavigator.getSettings());
    }

    void RenderingManager::setActiveGrid(const osg::Vec4i& grid)
    {
        mTerrain->setActiveGrid(grid);
    }
    bool RenderingManager::pagingEnableObject(int type, const MWWorld::ConstPtr& ptr, bool enabled)
    {
        if (!ptr.isInCell() || !ptr.getCell()->isExterior() || !mObjectPaging)
            return false;
        if (mObjectPaging->enableObject(type, ptr.getCellRef().getRefNum(), ptr.getCellRef().getPosition().asVec3(),
                osg::Vec2i(ptr.getCell()->getCell()->getGridX(), ptr.getCell()->getCell()->getGridY()), enabled))
        {
            mTerrain->rebuildViews();
            return true;
        }
        return false;
    }
    void RenderingManager::pagingBlacklistObject(int type, const MWWorld::ConstPtr& ptr)
    {
        if (!ptr.isInCell() || !ptr.getCell()->isExterior() || !mObjectPaging)
            return;
        ESM::RefNum refnum = ptr.getCellRef().getRefNum();
        if (!refnum.hasContentFile())
            return;
        if (mObjectPaging->blacklistObject(type, refnum, ptr.getCellRef().getPosition().asVec3(),
                osg::Vec2i(ptr.getCell()->getCell()->getGridX(), ptr.getCell()->getCell()->getGridY())))
            mTerrain->rebuildViews();
    }
    bool RenderingManager::pagingUnlockCache()
    {
        if (mObjectPaging && mObjectPaging->unlockCache())
        {
            mTerrain->rebuildViews();
            return true;
        }
        return false;
    }
    void RenderingManager::getPagedRefnums(const osg::Vec4i& activeGrid, std::vector<ESM::RefNum>& out)
    {
        if (mObjectPaging)
            mObjectPaging->getPagedRefnums(activeGrid, out);
    }

    void RenderingManager::setNavMeshMode(Settings::NavMeshRenderMode value)
    {
        mNavMesh->setMode(value);
    }
}
