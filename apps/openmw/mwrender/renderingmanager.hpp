#ifndef OPENMW_MWRENDER_RENDERINGMANAGER_H
#define OPENMW_MWRENDER_RENDERINGMANAGER_H
#include <map>

#include "objects.hpp"
#include "renderinginterface.hpp"
#include "rendermode.hpp"

#include <components/settings/settings.hpp>
#include <components/vfs/pathutil.hpp>

#include <osg/ref_ptr>

#include <osgUtil/IncrementalCompileOperation>

#include <array>
#include <atomic>
#include <bit>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <utility>
#include <vector>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

namespace osg
{
    class Group;
    class PositionAttitudeTransform;
}

namespace osgUtil
{
    class IntersectionVisitor;
    class Intersector;
}

namespace Resource
{
    class ResourceSystem;
}

namespace osgViewer
{
    class Viewer;
}

namespace ESM
{
    struct Cell;
    struct FormId;
    using RefNum = FormId;
}

namespace Terrain
{
    class World;
}

namespace Fallback
{
    class Map;
}

namespace SceneUtil
{
    class ShadowManager;
    class WorkQueue;
    class LightManager;
    class UnrefQueue;
    class PerViewUniformStateUpdater;
    class SharedUniformStateUpdater;
    class StateUpdater;
    class Light;
}

namespace DetourNavigator
{
    struct Navigator;
    struct Settings;
    struct AgentBounds;
}

namespace MWPhysics
{
    struct PhysicsTelemetry;
}

namespace MWWorld
{
    class GroundcoverStore;
    class Cell;
    class WeatherStore;
}

namespace Debug
{
    struct DebugDrawer;
}

namespace MWRender
{
    class IntersectionVisitorWithIgnoreList;

    class EffectManager;
    class LiquidSystem;
    class BrutalBlood;
    struct SwordSegmentHit;
    class WeaponSweepDebug;
    class ScreenshotManager;
    class FogManager;
    class SkyManager;
    class NpcAnimation;
    class WeaponActorAnimation;
    class Pathgrid;
    class Camera;
    class Water;
    class TerrainStorage;
    class LandManager;
    class NavMesh;
    class ActorsPaths;
    class RecastMesh;
    class ObjectPaging;
    class Groundcover;
    class PostProcessor;
    class InventoryPreview;
    class RaceSelectionPreview;
    class LocalMap;

    class RenderingManager : public MWRender::RenderingInterface
    {
    public:
        RenderingManager(osgViewer::Viewer* viewer, osg::ref_ptr<osg::Group> rootNode,
            Resource::ResourceSystem* resourceSystem, const std::shared_ptr<SceneUtil::WorkQueue>& workQueue,
            DetourNavigator::Navigator& navigator, const MWWorld::GroundcoverStore& groundcoverStore,
            SceneUtil::UnrefQueue& unrefQueue);
        ~RenderingManager();

        osgUtil::IncrementalCompileOperation* getIncrementalCompileOperation();

        MWRender::Objects& getObjects() override;

        Resource::ResourceSystem* getResourceSystem();

        std::unique_ptr<InventoryPreview> createInventoryPreview(const MWWorld::Ptr& character);
        std::unique_ptr<RaceSelectionPreview> createRaceSelectionPreview();
        std::unique_ptr<LocalMap> createLocalMap();

        const std::shared_ptr<SceneUtil::WorkQueue>& getWorkQueue() const;
        Terrain::World* getTerrain();

        void preloadCommonAssets(const MWWorld::WeatherStore&);

        double getReferenceTime() const;

        SceneUtil::LightManager* getLightRoot();

        void setNightEyeFactor(float factor);

        void setAmbientColour(const osg::Vec4f& colour);

        int skyGetMasserPhase() const;
        int skyGetSecundaPhase() const;
        void skySetMoonColour(bool red);

        const osg::Vec4f& getSunLightPosition() const;
        void setSunDirection(const osg::Vec3f& direction);
        void setSunColour(const osg::Vec4f& diffuse, const osg::Vec4f& specular, float sunVis);
        void setNight(bool isNight) { mNight = isNight; }

        void configureAmbient(const MWWorld::Cell& cell);
        void configureFog(const MWWorld::Cell& cell);
        void configureFog(
            float fogDepth, float underwaterFog, float dlFactor, float dlOffset, const osg::Vec4f& colour);

        void addCell(const MWWorld::CellStore* store);
        void removeCell(const MWWorld::CellStore* store);

        void enableTerrain(bool enable, ESM::RefId worldspace);

        void updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& updated);

        void rotateObject(const MWWorld::Ptr& ptr, const osg::Quat& rot);
        void moveObject(const MWWorld::Ptr& ptr, const osg::Vec3f& pos);
        void moveAndRotateObject(const MWWorld::Ptr& ptr, const osg::Vec3f& pos, const osg::Quat& rot);
        void scaleObject(const MWWorld::Ptr& ptr, const osg::Vec3f& scale);
        void setDynamicObjectSleeping(const MWWorld::Ptr& ptr, bool sleeping);
        void unbakeObject(const MWWorld::Ptr& ptr);
        void updateDynamicRigidBatch(unsigned int frameNumber);

        void removeObject(const MWWorld::Ptr& ptr);

        void setWaterEnabled(bool enabled);
        void setWaterHeight(float level);

        /// Take a screenshot of w*h, not including the GUI, encoded as JPEG. Empty on failure.
        std::vector<char> screenshot(int w, int h);

        struct RayResult
        {
            bool mHit;
            osg::Vec3f mHitNormalWorld;
            osg::Vec3f mHitPointWorld;
            MWWorld::Ptr mHitObject;
            ESM::RefNum mHitRefnum;
            float mRatio;
            int mHitPart = -1;
        };

        RayResult castRay(const osg::Vec3f& origin, const osg::Vec3f& dest, bool ignorePlayer,
            bool ignoreActors = false, bool ignoreTerrain = false, std::span<const MWWorld::Ptr> ignoreList = {},
            bool melee = false, bool skipRagdolls = false, bool includeAdaptiveGuards = true);

        /// Visit player swing hits in sample order until the callback accepts one.
        void castPlayerMeleeRays(const osg::Vec3f& origin, std::span<const osg::Vec3f> ends,
            const std::function<bool(const RayResult&)>& accept);

        struct SurfaceResult
        {
            bool mHit = false;
            bool mTerrain = false;
            osg::Vec3f mPosition;
            osg::Vec3f mNormal;
            MWWorld::Ptr mObject;
            std::string mTexture;
        };

        /// The visible world surface (not actors) on a segment, with its object and base texture.
        SurfaceResult castRayForSurface(const osg::Vec3f& origin, const osg::Vec3f& dest);

        std::vector<float> findSegmentCandidates(
            std::span<const std::pair<osg::Vec3f, osg::Vec3f>> segments,
            std::span<const unsigned> buckets,
            bool ignorePlayer = true,
            bool ignoreActors = true,
            std::span<const MWWorld::Ptr> ignoreList = {},
            bool skipRagdolls = true);

        std::vector<SwordSegmentHit> findSegmentHits(
            std::span<const std::pair<osg::Vec3f, osg::Vec3f>> segments,
            std::span<const unsigned> buckets,
            bool ignorePlayer = true,
            bool ignoreActors = true,
            std::span<const MWWorld::Ptr> ignoreList = {},
            bool skipRagdolls = true,
            bool actorsOnly = false,
            std::span<const std::uint8_t> segmentCombatOnly = {},
            const std::vector<MWWorld::Ptr>* allowedActors = nullptr);

        /// Return the object under the mouse cursor / crosshair position, given by nX and nY normalized screen
        /// coordinates, where (0,0) is the top left corner.
        RayResult castCameraToViewportRay(const float nX, const float nY, float maxDistance, bool ignorePlayer,
            bool ignoreActors = false, bool ignoreTerrain = false, bool skipRagdolls = false,
            osg::Vec3f* outFrom = nullptr, osg::Vec3f* outTo = nullptr);

        /// Get normalized screen coordinates of the bounding box's summit, where (0,0) is the top left corner
        osg::Vec2f getScreenCoords(const osg::BoundingBox& bb);

        /// Get the bounding box of the object's scene graph, leaving out nodes in ignoreMask. Invalid if the object
        /// is not in the scene.
        osg::BoundingBox getObjectBounds(const MWWorld::Ptr& ptr, unsigned int ignoreMask) const;

        void setSkyEnabled(bool enabled);

        bool toggleRenderMode(RenderMode mode);

        SkyManager* getSkyManager();

        void spawnEffect(VFS::Path::NormalizedView model, std::string_view texture, const osg::Vec3f& worldPosition,
            float scale = 1.f, bool isMagicVFX = true, bool useAmbientLight = true, std::string_view effectId = {},
            bool loop = false);

        void removeEffect(std::string_view effectId);
        void spawnBrutalImpact(std::string_view kind, const osg::Vec3f& position,
            const osg::Vec3f& direction, float intensity, bool power,
            int bloodType = 0, std::string_view woundKind = {});
        bool spawnBrutalDecapitation(const osg::Vec3f& lowerCenter, const osg::Vec3f& lowerNormal,
            const osg::Vec3f& upperCenter, const osg::Vec3f& upperNormal, const osg::Vec3f& inheritedVelocity,
            float intensityScale = 1.f);
        std::map<std::string, double> getBrutalImpactStats() const;
        std::string liquidCommand(std::string_view args);
        void repeatLiquid(int scan);
        BrutalBlood* getBrutalBlood() { return mBrutalBlood.get(); }
        WeaponSweepDebug* getWeaponSweepDebug() { return mWeaponSweepDebug.get(); }
        void flushWeaponSweepDebug(float dt);


        /// Clear all savegame-specific data
        void clear();

        /// Clear all worldspace-specific data
        void notifyWorldSpaceChanged();

        void update(float dt, bool paused);

        Animation* getAnimation(const MWWorld::Ptr& ptr);
        const Animation* getAnimation(const MWWorld::ConstPtr& ptr) const;

        PostProcessor* getPostProcessor();

        void addWaterRippleEmitter(const MWWorld::Ptr& ptr);
        void removeWaterRippleEmitter(const MWWorld::Ptr& ptr);
        void emitWaterRipple(const osg::Vec3f& pos);

        void updatePlayerPtr(const MWWorld::Ptr& ptr);

        void removePlayer(const MWWorld::Ptr& player);
        void setupPlayer(const MWWorld::Ptr& player);
        void renderPlayer(const MWWorld::Ptr& player);
        void applyPlayerShadowPose();

        void rebuildPtr(const MWWorld::Ptr& ptr);

        void processChangedSettings(const Settings::CategorySettingVector& settings);

        float getNearClipDistance() const { return mNearClip; }
        float getViewDistance() const { return mViewDistance; }

        void setViewDistance(float distance, bool delay = false);

        float getTerrainHeightAt(const osg::Vec3f& pos, ESM::RefId worldspace);

        // camera stuff
        Camera* getCamera() { return mCamera.get(); }

        /// temporarily override the field of view with given value.
        void overrideFieldOfView(float val);
        void setFieldOfView(float val);
        float getFieldOfView() const;
        /// reset a previous overrideFieldOfView() call, i.e. revert to field of view specified in the settings file.
        void resetFieldOfView();

        osg::Vec3f getHalfExtents(const MWWorld::ConstPtr& object) const;

        // Return local bounding box. Safe to be called in parallel with cull thread.
        osg::BoundingBox getCullSafeBoundingBox(const MWWorld::Ptr& ptr) const;

        void exportSceneGraph(
            const MWWorld::Ptr& ptr, const std::filesystem::path& filename, const std::string& format);

        Debug::DebugDrawer& getDebugDrawer() const { return *mDebugDraw; }

        LandManager* getLandManager() const;

        bool toggleBorders();

        void updateActorPath(const MWWorld::ConstPtr& actor, const std::deque<osg::Vec3f>& path,
            const DetourNavigator::AgentBounds& agentBounds, const osg::Vec3f& start, const osg::Vec3f& end) const;

        void removeActorPath(const MWWorld::ConstPtr& actor) const;

        void setNavMeshNumber(const std::size_t value);

        void setActiveGrid(const osg::Vec4i& grid);

        bool pagingEnableObject(int type, const MWWorld::ConstPtr& ptr, bool enabled);
        void pagingBlacklistObject(int type, const MWWorld::ConstPtr& ptr);
        bool pagingUnlockCache();
        void getPagedRefnums(const osg::Vec4i& activeGrid, std::vector<ESM::RefNum>& out);

        void updateProjectionMatrix();

        void setScreenRes(int width, int height);

        void setNavMeshMode(Settings::NavMeshRenderMode value);

        void setProjectionOffset(const osg::Vec2f& offset)
        {
            const std::uint64_t packed = (static_cast<std::uint64_t>(std::bit_cast<std::uint32_t>(offset.x())) << 32)
                | static_cast<std::uint64_t>(std::bit_cast<std::uint32_t>(offset.y()));
            mProjectionOffsetPacked.store(packed, std::memory_order_relaxed);
            mUpdateProjectionMatrix.store(true, std::memory_order_release);
        }
        osg::Vec2f getProjectionOffset() const
        {
            const std::uint64_t packed = mProjectionOffsetPacked.load(std::memory_order_relaxed);
            return osg::Vec2f(
                std::bit_cast<float>(static_cast<std::uint32_t>(packed >> 32)),
                std::bit_cast<float>(static_cast<std::uint32_t>(packed & 0xffffffffu)));
        }

        void fillRenderTelemetry(MWPhysics::PhysicsTelemetry& out) const;

    private:
        void updateTextureFiltering();
        void updateAmbient();
        struct WorldspaceChunkMgr
        {
            std::unique_ptr<Terrain::World> mTerrain;
            std::unique_ptr<ObjectPaging> mObjectPaging;
            std::unique_ptr<Groundcover> mGroundcover;
        };

        WorldspaceChunkMgr& getWorldspaceChunkMgr(ESM::RefId worldspace);

        void reportStats() const;

        void updateNavMesh();

        void updateRecastMesh();

        const bool mSkyBlending;

        struct AdaptiveGuardCandidate
        {
            MWWorld::Ptr actor;
            const WeaponActorAnimation* animation = nullptr;
            bool parry = false;
        };

        std::optional<AdaptiveGuardCandidate> resolveAdaptiveGuardCandidate(
            const MWWorld::Ptr& actor, const MWWorld::Ptr& player, std::span<const MWWorld::Ptr> ignoreList) const;

        void intersectMeleeGuards(RayResult& result, const osg::Vec3f& origin, const osg::Vec3f& dest,
            std::span<const MWWorld::Ptr> ignoreList,
            const std::vector<AdaptiveGuardCandidate>* preResolvedCandidates = nullptr);

        osg::ref_ptr<osgUtil::IntersectionVisitor> getIntersectionVisitor(osgUtil::Intersector* intersector,
            bool ignorePlayer, bool ignoreActors, bool ignoreTerrain = false, std::span<const MWWorld::Ptr> ignoreList = {},
            bool ignoreMissileItems = false);

        osg::ref_ptr<IntersectionVisitorWithIgnoreList> mIntersectionVisitor;

        osg::ref_ptr<osgViewer::Viewer> mViewer;
        osg::ref_ptr<osg::Group> mRootNode;
        osg::ref_ptr<SceneUtil::LightManager> mSceneRoot;
        osg::ref_ptr<osg::NodeCallback> mSwordClinchPoseCallback;
        Resource::ResourceSystem* mResourceSystem;

        std::shared_ptr<SceneUtil::WorkQueue> mWorkQueue;

        std::shared_ptr<SceneUtil::Light> mSunLight;

        DetourNavigator::Navigator& mNavigator;
        std::unique_ptr<NavMesh> mNavMesh;
        std::size_t mNavMeshNumber = 0;
        std::unique_ptr<ActorsPaths> mActorsPaths;
        std::unique_ptr<RecastMesh> mRecastMesh;
        std::unique_ptr<Pathgrid> mPathgrid;
        std::unique_ptr<Objects> mObjects;
        std::unique_ptr<Water> mWater;
        std::unordered_map<ESM::RefId, WorldspaceChunkMgr> mWorldspaceChunks;
        Terrain::World* mTerrain;
        std::unique_ptr<TerrainStorage> mTerrainStorage;
        ObjectPaging* mObjectPaging;
        Groundcover* mGroundcover;
        std::unique_ptr<SkyManager> mSky;
        std::unique_ptr<FogManager> mFog;
        std::unique_ptr<ScreenshotManager> mScreenshotManager;
        std::unique_ptr<EffectManager> mEffectManager;
        std::unique_ptr<LiquidSystem> mLiquid;
        std::unique_ptr<BrutalBlood> mBrutalBlood;
        std::unique_ptr<WeaponSweepDebug> mWeaponSweepDebug;
        void collectBloodSurfaces(const osg::Vec3f& center, float radius, std::vector<osg::Vec3d>& positions,
            std::vector<std::array<unsigned, 3>>& triangles);
        std::unique_ptr<SceneUtil::ShadowManager> mShadowManager;
        osg::ref_ptr<PostProcessor> mPostProcessor;
        osg::ref_ptr<NpcAnimation> mPlayerAnimation;
        osg::ref_ptr<SceneUtil::PositionAttitudeTransform> mPlayerNode;
        std::unique_ptr<Camera> mCamera;
        osg::ref_ptr<Debug::DebugDrawer> mDebugDraw;

        osg::ref_ptr<SceneUtil::StateUpdater> mStateUpdater;
        osg::ref_ptr<SceneUtil::SharedUniformStateUpdater> mSharedUniformStateUpdater;
        osg::ref_ptr<SceneUtil::PerViewUniformStateUpdater> mPerViewUniformStateUpdater;

        osg::Vec4f mAmbientColor;
        float mNightEyeFactor;

        float mNearClip;
        float mViewDistance;
        bool mFieldOfViewOverridden;
        float mFieldOfViewOverride;
        float mFieldOfView;
        float mFirstPersonFieldOfView;
        std::atomic<bool> mUpdateProjectionMatrix{ false };
        bool mNight = false;
        std::atomic<std::uint64_t> mProjectionOffsetPacked{ 0 };
        const MWWorld::GroundcoverStore& mGroundCoverStore;
        std::map<std::string, std::string> mAppliedShadowDefines;

        void operator=(const RenderingManager&);
        RenderingManager(const RenderingManager&);
    };

}

#endif
