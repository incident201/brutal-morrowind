#include "cellpreloader.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <limits>
#include <set>
#include <span>

#include <components/debug/debuglog.hpp>
#include <components/esm/esmterrain.hpp>
#include <components/esm/util.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadbody.hpp>
#include <components/esm3/loadcell.hpp>
#include <components/esm3/loadclot.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/loadinglistener/reporter.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/framestats.hpp>
#include <components/misc/pathhelpers.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/strings/lower.hpp>
#include <components/resource/keyframemanager.hpp>
#include <components/resource/physicsshapemanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/terrain/view.hpp>
#include <components/terrain/world.hpp>
#include <components/vfs/manager.hpp>

#include "../mwbase/environment.hpp"
#include "../mwphysics/heightfield.hpp"
#include "../mwrender/landmanager.hpp"

#include "cellstore.hpp"
#include "class.hpp"
#include "esmstore.hpp"

namespace MWWorld
{
    namespace
    {
        bool contains(std::span<const PositionCellGrid> positions, const PositionCellGrid& contained, float tolerance)
        {
            const float squaredTolerance = tolerance * tolerance;
            const auto predicate = [&](const PositionCellGrid& v) {
                return (contained.mPosition - v.mPosition).length2() < squaredTolerance
                    && contained.mCellBounds == v.mCellBounds;
            };
            return std::ranges::any_of(positions, predicate);
        }

        bool contains(
            std::span<const PositionCellGrid> container, std::span<const PositionCellGrid> contained, float tolerance)
        {
            const auto predicate = [&](const PositionCellGrid& v) { return contains(container, v, tolerance); };
            return std::ranges::all_of(contained, predicate);
        }

        // Unvisited NPCs have no equipped slots yet. Only inspect explicit base
        // records: creating an inventory here would roll leveled lists early.
        void collectOutfitMeshes(const ESM::NPC& npc, std::set<VFS::Path::Normalized>& meshes)
        {
            const ESMStore& store = *MWBase::Environment::get().getESMStore();
            const auto& bodyParts = store.get<ESM::BodyPart>();
            // A merchant can carry far more than one outfit. Limit speculation
            // to one model per body part and leave actual selection to autoEquip.
            std::array<bool, ESM::PRT_Count> seen{};
            for (const auto& item : npc.mInventory.mList)
            {
                if (item.mCount == 0)
                    continue;
                const ESM::PartReferenceList* parts;
                if (const auto* clothing = store.get<ESM::Clothing>().search(item.mItem))
                    parts = &clothing->mParts;
                else if (const auto* armor = store.get<ESM::Armor>().search(item.mItem))
                    parts = &armor->mParts;
                else
                    continue;

                for (const auto& ref : parts->mParts)
                {
                    if (ref.mPart >= seen.size() || seen[ref.mPart])
                        continue;
                    const ESM::BodyPart* part = nullptr;
                    if (!npc.isMale() && !ref.mFemale.empty())
                        part = bodyParts.search(ref.mFemale);
                    if (!part && !ref.mMale.empty())
                        part = bodyParts.search(ref.mMale);
                    if (part && !part->mModel.empty())
                    {
                        meshes.insert(Misc::ResourceHelpers::correctMeshPath(part->mModel.getNormalized()));
                        seen[ref.mPart] = true;
                    }
                }
            }
        }
    }

    struct ListModelsVisitor
    {
        bool operator()(const MWWorld::ConstPtr& ptr)
        {
            ptr.getClass().getModelsToPreload(ptr, mOut);
            if (ptr.getType() == ESM::NPC::sRecordId && !ptr.getRefData().getCustomData())
                collectOutfitMeshes(*ptr.get<ESM::NPC>()->mBase, mOutfits);

            return true;
        }

        std::vector<VFS::Path::NormalizedView>& mOut;
        std::set<VFS::Path::Normalized>& mOutfits;
    };

    /// Worker thread item: preload models in a cell.
    class PreloadItem : public SceneUtil::WorkItem
    {
    public:
        /// Constructor to be called from the main thread.
        explicit PreloadItem(MWWorld::CellStore* cell, Resource::SceneManager* sceneManager,
            Resource::PhysicsShapeManager* physicsShapeManager, Resource::KeyframeManager* keyframeManager,
            Terrain::World* terrain, MWRender::LandManager* landManager, bool preloadInstances)
            : mIsExterior(cell->getCell()->isExterior())
            , mCellLocation(cell->getCell()->getExteriorCellLocation())
            , mCellId(cell->getCell()->getId())
            , mSceneManager(sceneManager)
            , mPhysicsShapeManager(physicsShapeManager)
            , mKeyframeManager(keyframeManager)
            , mTerrain(terrain)
            , mLandManager(landManager)
            , mPreloadInstances(preloadInstances)
            , mAbort(false)
        {
            mTerrainView = mTerrain ? mTerrain->createView() : nullptr;

            std::vector<VFS::Path::NormalizedView> meshViews;
            ListModelsVisitor visitor{ meshViews, mOutfits };
            cell->forEachConst(visitor);
            mMeshes.reserve(meshViews.size());
            for (const VFS::Path::NormalizedView path : meshViews)
                mMeshes.emplace_back(path);
        }

        void abort() override { mAbort = true; }

        const JPH::Shape* getHeightFieldShape(const ESMTerrain::LandObject& land) const
        {
            // isDone publishes the worker's results. A replacement LAND must use its own heights.
            if (!isDone() || mLand.get() != &land)
                return nullptr;
            return mHeightFieldShape.GetPtr();
        }

        /// Preload work to be called from the worker thread.
        void doWork() override
        {
            if (mIsExterior && mTerrain)
            {
                try
                {
                    mTerrain->cacheCell(mTerrainView.get(), mCellLocation.mX, mCellLocation.mY);
                    if (mLandManager)
                        mLand = mLandManager->getLand(mCellLocation);
                    if (mLand && !mAbort)
                    {
                        const ESM::LandData* data = mLand->getData(ESM::Land::DATA_VHGT);
                        if (data && data->getMinHeight() != data->getMaxHeight())
                            mHeightFieldShape = MWPhysics::HeightField::makeShape(data->getHeights().data(),
                                ESM::getCellSize(mCellLocation.mWorldspace),
                                ESM::getLandSize(mCellLocation.mWorldspace), data->getMinHeight(),
                                data->getMaxHeight());
                    }
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Warning) << "Failed to cache terrain for exterior cell " << mCellLocation << ": "
                                        << e.what();
                }
            }

            // Clothing is attached to the actor, not a separate physics object.
            // Keep only immutable render templates and let insertBoundedPart
            // clone the selected parts on the main thread.
            for (const auto& mesh : mOutfits)
            {
                if (mAbort)
                    return;
                try
                {
                    if (mSceneManager->getVFS()->exists(mesh))
                        mPreloadedObjects.insert(mSceneManager->getTemplate(mesh));
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Warning) << "Failed to preload outfit mesh " << mesh << " from cell " << mCellId << ": "
                                        << e.what();
                }
            }

            VFS::Path::Normalized mesh;
            VFS::Path::Normalized kfname;
            for (const VFS::Path::Normalized& path : mMeshes)
            {
                if (mAbort)
                    break;

                try
                {
                    const VFS::Manager& vfs = *mSceneManager->getVFS();
                    mesh = Misc::ResourceHelpers::correctMeshPath(path);
                    mesh = Misc::ResourceHelpers::correctActorModelPath(mesh, &vfs);

                    if (!vfs.exists(mesh))
                        continue;

                    constexpr VFS::Path::ExtensionView nif("nif");
                    if (Misc::getFileName(mesh).starts_with('x') && mesh.extension() == nif)
                    {
                        kfname = mesh;
                        constexpr VFS::Path::ExtensionView kf("kf");
                        kfname.changeExtension(kf);
                        if (vfs.exists(kfname))
                            mPreloadedOwnedObjects.insert(mKeyframeManager->get(kfname));
                    }

                    mPreloadedObjects.insert(mSceneManager->getTemplate(mesh));
                    if (mPreloadInstances)
                        mPreloadedOwnedObjects.insert(mPhysicsShapeManager->cacheInstance(mesh));
                    else
                        mPreloadedOwnedObjects.insert(mPhysicsShapeManager->getShape(mesh));
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Warning) << "Failed to preload mesh \"" << path << "\" from cell " << mCellId << ": "
                                        << e.what();
                }
            }
        }

    private:
        bool mIsExterior;
        ESM::ExteriorCellLocation mCellLocation;
        ESM::RefId mCellId;
        std::vector<VFS::Path::Normalized> mMeshes;
        std::set<VFS::Path::Normalized> mOutfits;
        Resource::SceneManager* mSceneManager;
        Resource::PhysicsShapeManager* mPhysicsShapeManager;
        Resource::KeyframeManager* mKeyframeManager;
        Terrain::World* mTerrain;
        MWRender::LandManager* mLandManager;
        std::shared_ptr<const ESMTerrain::LandObject> mLand;
        JPH::ShapeRefC mHeightFieldShape;
        bool mPreloadInstances;

        std::atomic<bool> mAbort;

        std::unique_ptr<Terrain::View> mTerrainView;

        // Keep the loaded objects alive for as long as this cell is preloaded. Two sets
        // because the render-owned ones are still osg::Object; they merge once those move
        // behind the render backend.
        std::set<osg::ref_ptr<const osg::Object>> mPreloadedObjects;
        std::set<std::shared_ptr<const void>> mPreloadedOwnedObjects;
    };

    class TerrainPreloadItem : public SceneUtil::WorkItem
    {
    public:
        explicit TerrainPreloadItem(const std::vector<std::shared_ptr<Terrain::View>>& views, Terrain::World* world,
            std::span<const PositionCellGrid> preloadPositions)
            : mAbort(false)
            , mTerrainViews(views)
            , mWorld(world)
            , mPreloadPositions(preloadPositions.begin(), preloadPositions.end())
        {
        }

        void doWork() override
        {
            try
            {
                for (unsigned int i = 0; i < mTerrainViews.size() && i < mPreloadPositions.size() && !mAbort; ++i)
                {
                    mTerrainViews[i]->reset();
                    mWorld->preload(mTerrainViews[i].get(), mPreloadPositions[i].mPosition,
                        mPreloadPositions[i].mCellBounds, mAbort, mLoadingReporter);
                }
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "Failed to preload terrain: " << e.what();
            }
            catch (...)
            {
                Log(Debug::Warning) << "Failed to preload terrain: unknown exception";
            }
            mTerrainViews.clear();
            mLoadingReporter.complete();
        }

        void abort() override { mAbort = true; }

        void wait(Loading::Listener& listener) const { mLoadingReporter.wait(listener); }

    private:
        std::atomic<bool> mAbort;
        std::vector<std::shared_ptr<Terrain::View>> mTerrainViews;
        Terrain::World* mWorld;
        std::vector<PositionCellGrid> mPreloadPositions;
        Loading::Reporter mLoadingReporter;
    };

    /// Worker thread item: update the resource system's cache, effectively deleting unused entries.
    class UpdateCacheItem : public SceneUtil::WorkItem
    {
    public:
        UpdateCacheItem(Resource::ResourceSystem* resourceSystem, double referenceTime)
            : mReferenceTime(referenceTime)
            , mResourceSystem(resourceSystem)
        {
        }

        void doWork() override { mResourceSystem->updateCache(mReferenceTime); }

    private:
        double mReferenceTime;
        Resource::ResourceSystem* mResourceSystem;
    };

    CellPreloader::CellPreloader(Resource::ResourceSystem* resourceSystem,
        Resource::PhysicsShapeManager* physicsShapeManager, Terrain::World* terrain, MWRender::LandManager* landManager)
        : mResourceSystem(resourceSystem)
        , mPhysicsShapeManager(physicsShapeManager)
        , mTerrain(terrain)
        , mLandManager(landManager)
        , mExpiryDelay(0.0)
        , mPreloadInstances(true)
        , mLastResourceCacheUpdate(0.0)
        , mLoadedTerrainTimestamp(0.0)
    {
    }

    CellPreloader::~CellPreloader()
    {
        clearAllTasks();
    }

    void CellPreloader::preload(CellStore& cell, double timestamp)
    {
        if (!mWorkQueue)
        {
            Log(Debug::Error) << "Error: can't preload, no work queue set";
            return;
        }
        if (cell.getState() == CellStore::State_Unloaded)
        {
            Log(Debug::Error) << "Error: can't preload objects for unloaded cell";
            return;
        }

        PreloadMap::iterator found = mPreloadCells.find(&cell);
        if (found != mPreloadCells.end())
        {
            // already preloaded, nothing to do other than updating the timestamp
            found->second.mTimeStamp = timestamp;
            return;
        }

        while (mPreloadCells.size() >= mMaxCacheSize)
        {
            // throw out oldest cell to make room
            PreloadMap::iterator oldestCell = mPreloadCells.begin();
            double oldestTimestamp = std::numeric_limits<double>::max();
            double threshold = 1.0; // seconds
            for (PreloadMap::iterator it = mPreloadCells.begin(); it != mPreloadCells.end(); ++it)
            {
                if (it->second.mTimeStamp < oldestTimestamp)
                {
                    oldestTimestamp = it->second.mTimeStamp;
                    oldestCell = it;
                }
            }

            if (oldestTimestamp + threshold < timestamp)
            {
                detachWorkItem(std::move(oldestCell->second.mWorkItem));
                mPreloadCells.erase(oldestCell);
                ++mEvicted;
            }
            else
                return;
        }

        auto item = std::make_shared<PreloadItem>(&cell, mResourceSystem->getSceneManager(), mPhysicsShapeManager,
            mResourceSystem->getKeyframeManager(), mTerrain, mLandManager, mPreloadInstances);
        mWorkQueue->addWorkItem(item);

        mPreloadCells.emplace(&cell, PreloadEntry(timestamp, item));
        ++mAdded;
    }

    const JPH::Shape* CellPreloader::getHeightFieldShape(
        const CellStore& cell, const ESMTerrain::LandObject& land) const
    {
        const auto it = mPreloadCells.find(&cell);
        if (it == mPreloadCells.end())
            return nullptr;
        return it->second.mWorkItem->getHeightFieldShape(land);
    }

    void CellPreloader::notifyLoaded(CellStore* cell)
    {
        PreloadMap::iterator found = mPreloadCells.find(cell);
        if (found != mPreloadCells.end())
        {
            detachWorkItem(std::move(found->second.mWorkItem));
            mPreloadCells.erase(found);
            ++mLoaded;
        }
    }

    void CellPreloader::clear()
    {
        clearAllTasks();
        mTerrainPreloadPositions.clear();
        mLoadedTerrainPositions.clear();
    }

    void CellPreloader::updateCache(double timestamp)
    {
        for (PreloadMap::iterator it = mPreloadCells.begin(); it != mPreloadCells.end();)
        {
            if (mPreloadCells.size() >= mMinCacheSize && it->second.mTimeStamp < timestamp - mExpiryDelay)
            {
                detachWorkItem(std::move(it->second.mWorkItem));
                mPreloadCells.erase(it++);
                ++mExpired;
            }
            else
                ++it;
        }

        std::erase_if(mDetachedItems,
            [](const std::shared_ptr<SceneUtil::WorkItem>& item) { return !item || item->isDone(); });

        if (mWorkQueue && timestamp - mLastResourceCacheUpdate > 1.0 && (!mUpdateCacheItem || mUpdateCacheItem->isDone()))
        {
            // the resource cache is cleared from the worker thread so that we're not holding up the main thread with
            // delete operations
            mUpdateCacheItem = std::make_shared<UpdateCacheItem>(mResourceSystem, timestamp);
            mWorkQueue->addWorkItem(mUpdateCacheItem, true);
            mLastResourceCacheUpdate = timestamp;
        }

        if (mTerrainPreloadItem && mTerrainPreloadItem->isDone())
        {
            mLoadedTerrainPositions = mTerrainPreloadPositions;
            mLoadedTerrainTimestamp = timestamp;
            mTerrainPreloadItem.reset();
        }
    }

    void CellPreloader::setExpiryDelay(double expiryDelay)
    {
        mExpiryDelay = expiryDelay;
    }

    void CellPreloader::setPreloadInstances(bool preload)
    {
        mPreloadInstances = preload;
    }

    void CellPreloader::setWorkQueue(std::shared_ptr<SceneUtil::WorkQueue> workQueue)
    {
        mWorkQueue = std::move(workQueue);
    }

    void CellPreloader::syncTerrainLoad(Loading::Listener& listener)
    {
        if (mTerrainPreloadItem != nullptr && !mTerrainPreloadItem->isDone())
            mTerrainPreloadItem->wait(listener);
    }

    void CellPreloader::abortTerrainPreloadExcept(const PositionCellGrid* exceptPos)
    {
        if (exceptPos != nullptr && contains(mTerrainPreloadPositions, *exceptPos, Constants::CellSizeInUnits))
            return;
        if (mTerrainPreloadItem && !mTerrainPreloadItem->isDone())
        {
            mTerrainPreloadItem->abort();
            mTerrainPreloadItem->waitTillDone();
        }
        setTerrainPreloadPositions({});
    }

    void CellPreloader::setTerrainPreloadPositions(std::span<const PositionCellGrid> positions)
    {
        if (positions.empty())
        {
            mTerrainPreloadPositions.clear();
            mLoadedTerrainPositions.clear();
        }
        else if (contains(mTerrainPreloadPositions, positions, terrainPreloadMergeDistance))
            return;
        if (mTerrainPreloadItem && !mTerrainPreloadItem->isDone())
        {
            const bool sameGrids = std::ranges::equal(mTerrainPreloadPositions, positions,
                [](const PositionCellGrid& l, const PositionCellGrid& r) { return l.mCellBounds == r.mCellBounds; });
            if (positions.empty() || !sameGrids)
            {
                detachWorkItem(std::move(mTerrainPreloadItem));
                mTerrainViews.clear();
                // Do not record the aborted target as loaded in updateCache.
                mTerrainPreloadPositions.clear();
            }
            return;
        }
        else
        {
            if (!positions.empty() && (!mWorkQueue || !mTerrain))
                return;

            if (mTerrainViews.size() > positions.size())
                mTerrainViews.resize(positions.size());
            else if (mTerrainViews.size() < positions.size())
            {
                for (size_t i = mTerrainViews.size(); i < positions.size(); ++i)
                    mTerrainViews.emplace_back(mTerrain->createView());
            }

            mTerrainPreloadPositions.assign(positions.begin(), positions.end());
            if (!positions.empty())
            {
                mTerrainPreloadItem = std::make_shared<TerrainPreloadItem>(mTerrainViews, mTerrain, positions);
                mWorkQueue->addWorkItem(mTerrainPreloadItem);
            }
        }
    }

    bool CellPreloader::isTerrainLoaded(const PositionCellGrid& position, double referenceTime) const
    {
        return mLoadedTerrainTimestamp + mResourceSystem->getSceneManager()->getExpiryDelay() > referenceTime
            && contains(mLoadedTerrainPositions, position, Constants::CellSizeInUnits);
    }

    void CellPreloader::setTerrain(Terrain::World* terrain)
    {
        if (terrain != mTerrain)
        {
            clearAllTasks();
            mTerrainViews.clear();
            mTerrainPreloadPositions.clear();
            mLoadedTerrainPositions.clear();
            mTerrain = terrain;
        }
    }

    void CellPreloader::detachWorkItem(std::shared_ptr<SceneUtil::WorkItem> item)
    {
        if (!item)
            return;
        item->abort();
        if (!item->isDone())
            mDetachedItems.push_back(std::move(item));
    }

    void CellPreloader::clearAllTasks()
    {
        if (mTerrainPreloadItem)
            mTerrainPreloadItem->abort();

        for (const auto& [cell, entry] : mPreloadCells)
            if (entry.mWorkItem)
                entry.mWorkItem->abort();

        for (const auto& item : mDetachedItems)
            if (item)
                item->abort();

        if (mTerrainPreloadItem)
        {
            mTerrainPreloadItem->waitTillDone();
            mTerrainPreloadItem = nullptr;
        }

        if (mUpdateCacheItem)
        {
            mUpdateCacheItem->waitTillDone();
            mUpdateCacheItem = nullptr;
        }

        for (const auto& [cell, entry] : mPreloadCells)
            if (entry.mWorkItem)
                entry.mWorkItem->waitTillDone();

        for (const auto& item : mDetachedItems)
            if (item)
                item->waitTillDone();

        mPreloadCells.clear();
        mDetachedItems.clear();
    }

    void CellPreloader::reportStats(unsigned int frameNumber, Misc::FrameStats& stats) const
    {
        stats.setAttribute(frameNumber, "CellPreloader Count", static_cast<double>(mPreloadCells.size()));
        stats.setAttribute(frameNumber, "CellPreloader Added", static_cast<double>(mAdded));
        stats.setAttribute(frameNumber, "CellPreloader Evicted", static_cast<double>(mEvicted));
        stats.setAttribute(frameNumber, "CellPreloader Loaded", static_cast<double>(mLoaded));
        stats.setAttribute(frameNumber, "CellPreloader Expired", static_cast<double>(mExpired));
    }
}
