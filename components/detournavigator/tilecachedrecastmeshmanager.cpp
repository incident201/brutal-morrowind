#include "tilecachedrecastmeshmanager.hpp"
#include <memory>

#include "changetype.hpp"
#include "gettilespositions.hpp"
#include "recastmeshbuilder.hpp"
#include "settingsutils.hpp"
#include "stats.hpp"
#include "updateguard.hpp"

#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>
#include <components/physicshelpers/aabb.hpp>

#include <boost/geometry/geometry.hpp>

#include <algorithm>
#include <limits>

namespace DetourNavigator
{
    namespace
    {
        const TilesPositionsRange infiniteRange{
            .mBegin = TilePosition(std::numeric_limits<int>::min(), std::numeric_limits<int>::min()),
            .mEnd = TilePosition(std::numeric_limits<int>::max(), std::numeric_limits<int>::max()),
        };

        struct AddHeightfield
        {
            osg::Vec2i mCellPosition;
            int mCellSize;
            RecastMeshBuilder& mBuilder;

            void operator()(const HeightfieldSurface& v)
            {
                mBuilder.addHeightfield(mCellPosition, mCellSize, v.mHeights, v.mSize, v.mMinHeight, v.mMaxHeight);
            }

            void operator()(HeightfieldPlane v) { mBuilder.addHeightfield(mCellPosition, mCellSize, v.mHeight); }
        };

        TilePosition makeTilePosition(const boost::geometry::model::point<int, 2, boost::geometry::cs::cartesian>& v)
        {
            return TilePosition(v.get<0>(), v.get<1>());
        }

        template <class Mutex>
        class MaybeLockGuard
        {
        public:
            explicit MaybeLockGuard(Mutex& mutex, const UpdateGuard* guard)
                : mImpl(guard == nullptr ? std::optional<std::unique_lock<Mutex>>(mutex) : std::nullopt)
            {
            }

        private:
            const std::optional<std::unique_lock<Mutex>> mImpl;
        };

        TilesPositionsRange getIndexRange(const auto& index)
        {
            const auto bounds = index.bounds();
            return TilesPositionsRange{
                .mBegin = makeTilePosition(bounds.min_corner()),
                .mEnd = makeTilePosition(bounds.max_corner()) + TilePosition(1, 1),
            };
        }
    }

    TileCachedRecastMeshManager::TileCachedRecastMeshManager(const RecastSettings& settings)
        : mSettings(settings)
        , mRange(infiniteRange)
    {
    }

    void TileCachedRecastMeshManager::setRange(const TilesPositionsRange& range, const UpdateGuard* guard)
    {
        const MaybeLockGuard lock(mMutex, guard);

        if (mRange == range)
            return;

        bool changed = false;
        if (mRange != infiniteRange)
        {
            const auto addStripChanges = [&](const TilesPositionsRange& strip) {
                if (strip.mBegin.x() >= strip.mEnd.x() || strip.mBegin.y() >= strip.mEnd.y())
                    return;
                const auto query = boost::geometry::index::intersects(makeIndexBox(strip));
                for (auto it = mObjectIndex.qbegin(query); it != mObjectIndex.qend(); ++it)
                {
                    getTilesPositions(getIntersection(strip, it->second->mRange), [&](const TilePosition& v) {
                        markTileChanged(v);
                        changed = true;
                    });
                }
            };

            const auto addDiffChanges = [&](const TilesPositionsRange& from, const TilesPositionsRange& excluded) {
                const TilesPositionsRange inter = getIntersection(from, excluded);
                if (inter.mBegin.x() >= inter.mEnd.x() || inter.mBegin.y() >= inter.mEnd.y())
                {
                    addStripChanges(from);
                    return;
                }
                addStripChanges(TilesPositionsRange{
                    .mBegin = from.mBegin,
                    .mEnd = TilePosition(inter.mBegin.x(), from.mEnd.y()),
                });
                addStripChanges(TilesPositionsRange{
                    .mBegin = TilePosition(inter.mEnd.x(), from.mBegin.y()),
                    .mEnd = from.mEnd,
                });
                addStripChanges(TilesPositionsRange{
                    .mBegin = TilePosition(inter.mBegin.x(), from.mBegin.y()),
                    .mEnd = TilePosition(inter.mEnd.x(), inter.mBegin.y()),
                });
                addStripChanges(TilesPositionsRange{
                    .mBegin = TilePosition(inter.mBegin.x(), inter.mEnd.y()),
                    .mEnd = TilePosition(inter.mEnd.x(), from.mEnd.y()),
                });
            };

            addDiffChanges(mRange, range);
            addDiffChanges(range, mRange);

            std::erase_if(mCache, [&](const auto& entry) { return !isInTilesPositionsRange(range, entry.first); });
        }

        if (changed)
            mRevision.fetch_add(1, std::memory_order_acq_rel);

        mRange = range;
    }

    TilesPositionsRange TileCachedRecastMeshManager::getLimitedObjectsRange(const UpdateGuard* guard) const
    {
        const MaybeLockGuard lock(mMutex, guard);
        std::optional<TilesPositionsRange> result;
        if (!mWaterIndex.empty())
            result = getIndexRange(mWaterIndex);
        if (!mHeightfieldIndex.empty())
        {
            const TilesPositionsRange range = getIndexRange(mHeightfieldIndex);
            if (result.has_value())
                result = getUnion(*result, range);
            else
                result = range;
        }
        if (!mObjectIndex.empty())
        {
            const TilesPositionsRange range = getIndexRange(mObjectIndex);
            if (result.has_value())
                result = getUnion(*result, range);
            else
                result = range;
        }
        if (result.has_value())
            return getIntersection(mRange, *result);
        return {};
    }

    void TileCachedRecastMeshManager::setWorldspace(ESM::RefId worldspace, const UpdateGuard* guard)
    {
        const MaybeLockGuard lock(mMutex, guard);
        if (mWorldspace == worldspace)
            return;
        mWorldspace = worldspace;
        ++mGeneration;
        mRevision.fetch_add(1, std::memory_order_acq_rel);
        mObjectIndex.clear();
        mObjects.clear();
        mWaterIndex.clear();
        mWater.clear();
        mInfiniteWater = mWater.end();
        mHeightfieldIndex.clear();
        mHeightfields.clear();
        mInfiniteHeightfield = mHeightfields.end();
        {
            const std::lock_guard changedLock(mChangedTilesMutex);
            mChangedTiles.clear();
            mTileRevisions.clear();
        }
        mReportedTiles.clear();
        mCache.clear();
    }

    bool TileCachedRecastMeshManager::addObject(ObjectId id, const CollisionShape& shape, const osg::Matrixd& transform,
        const AreaType areaType, const UpdateGuard* guard)
    {
        const TilesPositionsRange range = makeTilesPositionsRange(shape.getShape(), transform, mSettings);
        {
            const MaybeLockGuard lock(mMutex, guard);
            const auto it = mObjects.find(id);
            if (it != mObjects.end())
                return false;
            const std::size_t revision = mRevision.fetch_add(1, std::memory_order_acq_rel) + 1;
            ObjectData* const dataPtr = mObjects
                                            .emplace_hint(it, id,
                                                std::unique_ptr<ObjectData>(new ObjectData{
                                                    .mObject = RecastMeshObject(shape, transform, areaType),
                                                    .mRange = range,
                                                    .mAabb = CommulativeAabb(revision,
                                                        PhysicsSystemHelpers::getAabb(shape.getShape(), transform)),
                                                    .mGeneration = mGeneration,
                                                    .mRevision = revision,
                                                    .mLastNavMeshReportedChange = {},
                                                    .mLastNavMeshReport = {},
                                                }))
                                            ->second.get();
            assert(range.mBegin != range.mEnd);
            mObjectIndex.insert(makeObjectIndexValue(range, dataPtr));
            getTilesPositions(getIntersection(range, mRange), [&](const TilePosition& v) { markTileChanged(v); });
        }
        return true;
    }

    bool TileCachedRecastMeshManager::updateObject(
        ObjectId id, const osg::Matrixd& transform, const AreaType areaType, const UpdateGuard* guard)
    {
        TilesPositionsRange newRange;
        TilesPositionsRange oldRange;
        {
            const MaybeLockGuard lock(mMutex, guard);
            const auto it = mObjects.find(id);
            if (it == mObjects.end())
                return false;

            const auto change = it->second->mObject.update(transform, areaType);
            if (change == RecastMeshObject::Change::None)
                return false;

            const std::size_t lastChangeRevision = it->second->mLastNavMeshReportedChange.has_value()
                ? it->second->mLastNavMeshReportedChange->mRevision
                : mRevision.load(std::memory_order_acquire);
            const JPH::Shape& shape = it->second->mObject.getShape();
            // The bounds of an oscillating object often stay inside a previous
            // envelope. A collision switch can remove geometry inside it too.
            const bool expanded
                = it->second->mAabb.update(lastChangeRevision, PhysicsSystemHelpers::getAabb(shape, transform));
            if (!expanded && change == RecastMeshObject::Change::Transform)
                return false;

            newRange = makeTilesPositionsRange(shape, transform, mSettings);
            oldRange = it->second->mRange;
            if (newRange != oldRange)
            {
                mObjectIndex.remove(makeObjectIndexValue(oldRange, it->second.get()));
                mObjectIndex.insert(makeObjectIndexValue(newRange, it->second.get()));
                it->second->mRange = newRange;
            }
            it->second->mRevision = mRevision.fetch_add(1, std::memory_order_acq_rel) + 1;

            if (newRange == oldRange)
            {
                getTilesPositions(
                    getIntersection(newRange, mRange), [&](const TilePosition& v) { markTileChanged(v); });
            }
            else
            {
                getTilesPositions(
                    getIntersection(newRange, mRange), [&](const TilePosition& v) { markTileChanged(v); });
                getTilesPositions(getIntersection(oldRange, mRange), [&](const TilePosition& v) {
                    if (!isInTilesPositionsRange(newRange, v))
                        markTileChanged(v);
                });
            }
        }
        return true;
    }

    void TileCachedRecastMeshManager::removeObject(ObjectId id, const UpdateGuard* guard)
    {
        TilesPositionsRange range;
        {
            const MaybeLockGuard lock(mMutex, guard);
            const auto it = mObjects.find(id);
            if (it == mObjects.end())
                return;
            range = it->second->mRange;
            mObjectIndex.remove(makeObjectIndexValue(range, it->second.get()));
            mObjects.erase(it);
            mRevision.fetch_add(1, std::memory_order_acq_rel);
            getTilesPositions(getIntersection(range, mRange), [&](const TilePosition& v) { markTileChanged(v); });
        }
    }

    void TileCachedRecastMeshManager::addWater(
        const osg::Vec2i& cellPosition, const int cellSize, const float level, const UpdateGuard* guard)
    {
        const osg::Vec3f shift = getWaterShift3d(cellPosition, cellSize, level);
        const std::optional<TilesPositionsRange> range = cellSize == std::numeric_limits<int>::max()
            ? std::optional<TilesPositionsRange>()
            : makeTilesPositionsRange(cellSize, shift, mSettings);
        {
            const MaybeLockGuard lock(mMutex, guard);
            auto it = mWater.find(cellPosition);
            if (it != mWater.end())
                return;
            const std::size_t revision = mRevision.fetch_add(1, std::memory_order_acq_rel) + 1;
            it = mWater.emplace_hint(it, cellPosition,
                WaterData{
                    .mWater = Water{ .mCellSize = cellSize, .mLevel = level },
                    .mRange = range,
                    .mRevision = revision,
                });
            if (range.has_value())
                mWaterIndex.insert(makeWaterIndexValue(*range, it));
            else
                mInfiniteWater = it;
            addChangedTiles(range);
        }
    }

    void TileCachedRecastMeshManager::removeWater(const osg::Vec2i& cellPosition, const UpdateGuard* guard)
    {
        std::optional<TilesPositionsRange> range;
        {
            const MaybeLockGuard lock(mMutex, guard);
            const auto it = mWater.find(cellPosition);
            if (it == mWater.end())
                return;
            range = it->second.mRange;
            if (range.has_value())
                mWaterIndex.remove(makeWaterIndexValue(*range, it));
            else
                mInfiniteWater = mWater.end();
            mWater.erase(it);
            mRevision.fetch_add(1, std::memory_order_acq_rel);
            addChangedTiles(range);
        }
    }

    void TileCachedRecastMeshManager::addHeightfield(
        const osg::Vec2i& cellPosition, const int cellSize, const HeightfieldShape& shape, const UpdateGuard* guard)
    {
        const osg::Vec3f shift = getHeightfieldShift(shape, cellPosition, cellSize);
        const std::optional<TilesPositionsRange> range = cellSize == std::numeric_limits<int>::max()
            ? std::optional<TilesPositionsRange>()
            : makeTilesPositionsRange(cellSize, shift, mSettings);
        {
            const MaybeLockGuard lock(mMutex, guard);
            auto it = mHeightfields.find(cellPosition);
            if (it != mHeightfields.end())
                return;
            const std::size_t revision = mRevision.fetch_add(1, std::memory_order_acq_rel) + 1;
            it = mHeightfields.emplace_hint(it, cellPosition,
                HeightfieldData{
                    .mCellSize = cellSize,
                    .mShape = shape,
                    .mRange = range,
                    .mRevision = revision,
                });
            if (range.has_value())
                mHeightfieldIndex.insert(makeHeightfieldIndexValue(*range, it));
            else
                mInfiniteHeightfield = it;
            addChangedTiles(range);
        }
    }

    void TileCachedRecastMeshManager::removeHeightfield(const osg::Vec2i& cellPosition, const UpdateGuard* guard)
    {
        std::optional<TilesPositionsRange> range;
        {
            const MaybeLockGuard lock(mMutex, guard);
            const auto it = mHeightfields.find(cellPosition);
            if (it == mHeightfields.end())
                return;
            range = it->second.mRange;
            if (range.has_value())
                mHeightfieldIndex.remove(makeHeightfieldIndexValue(*range, it));
            else
                mInfiniteHeightfield = mHeightfields.end();
            mHeightfields.erase(it);
            mRevision.fetch_add(1, std::memory_order_acq_rel);
            addChangedTiles(range);
        }
    }

    std::shared_ptr<RecastMesh> TileCachedRecastMeshManager::getMesh(
        ESM::RefId worldspace, const TilePosition& tilePosition)
    {
        {
            const std::lock_guard lock(mMutex);
            if (mWorldspace != worldspace)
                return nullptr;
            if (!isInTilesPositionsRange(mRange, tilePosition))
                return nullptr;
            const auto it = mCache.find(tilePosition);
            if (it != mCache.end() && it->second.mRecastMesh->getVersion() == it->second.mVersion)
                return it->second.mRecastMesh;
        }
        std::size_t tileRevision = 0;
        auto result = makeMesh(tilePosition, &tileRevision);
        if (result != nullptr)
        {
            const std::lock_guard lock(mMutex);
            if (mWorldspace != worldspace || !isInTilesPositionsRange(mRange, tilePosition)
                || result->getVersion().mGeneration != mGeneration)
                return nullptr;
            const bool tileUpToDate = getTileRevision(tilePosition) == tileRevision;
            const auto it = mCache.find(tilePosition);
            if (tileUpToDate && (it == mCache.end() || it->second.mVersion.mRevision <= result->getVersion().mRevision))
            {
                mCache.insert_or_assign(tilePosition,
                    CachedTile{
                        .mVersion = result->getVersion(),
                        .mRecastMesh = result,
                    });
            }
        }
        return result;
    }

    std::shared_ptr<RecastMesh> TileCachedRecastMeshManager::getCachedMesh(
        ESM::RefId worldspace, const TilePosition& tilePosition) const
    {
        const std::lock_guard lock(mMutex);
        if (mWorldspace != worldspace)
            return nullptr;
        if (!isInTilesPositionsRange(mRange, tilePosition))
            return nullptr;
        const auto it = mCache.find(tilePosition);
        if (it == mCache.end())
            return nullptr;
        return it->second.mRecastMesh;
    }

    std::shared_ptr<RecastMesh> TileCachedRecastMeshManager::getNewMesh(
        ESM::RefId worldspace, const TilePosition& tilePosition) const
    {
        {
            const std::lock_guard lock(mMutex);
            if (mWorldspace != worldspace)
                return nullptr;
        }
        return makeMesh(tilePosition);
    }

    void TileCachedRecastMeshManager::reportNavMeshChange(
        const TilePosition& tilePosition, Version recastMeshVersion, Version navMeshVersion)
    {
        const std::lock_guard lock(mMutex);
        for (auto it = mObjectIndex.qbegin(makeIndexQuery(tilePosition)); it != mObjectIndex.qend(); ++it)
        {
            ObjectData& object = *it->second;
            if (recastMeshVersion.mGeneration != object.mGeneration)
                continue;
            if (object.mLastNavMeshReport.has_value() && navMeshVersion < object.mLastNavMeshReport->mNavMeshVersion)
                continue;
            object.mLastNavMeshReport = { recastMeshVersion.mRevision, navMeshVersion };
            if (!object.mLastNavMeshReportedChange.has_value()
                || object.mLastNavMeshReportedChange->mNavMeshVersion < object.mLastNavMeshReport->mNavMeshVersion)
                object.mLastNavMeshReportedChange = object.mLastNavMeshReport;
        }
    }

    void TileCachedRecastMeshManager::addChangedTile(const TilePosition& tilePosition)
    {
        const std::lock_guard lock(mChangedTilesMutex);
        mChangedTiles.push_back(tilePosition);
        ++mTileRevisions[tilePosition];
        mRevision.fetch_add(1, std::memory_order_acq_rel);
    }

    std::map<osg::Vec2i, ChangeType> TileCachedRecastMeshManager::takeChangedTiles(const UpdateGuard* guard)
    {
        std::map<osg::Vec2i, ChangeType> result;
        {
            const MaybeLockGuard lock(mMutex, guard);
            std::vector<TilePosition> changedTiles;
            {
                const std::lock_guard changedLock(mChangedTilesMutex);
                changedTiles.swap(mChangedTiles);
            }
            std::sort(changedTiles.begin(), changedTiles.end());
            changedTiles.erase(std::unique(changedTiles.begin(), changedTiles.end()), changedTiles.end());
            mReportedTilesBuffer.clear();
            mReportedTilesBuffer.reserve(mReportedTiles.size() + changedTiles.size());
            auto reported = mReportedTiles.cbegin();
            for (const TilePosition& tilePosition : changedTiles)
            {
                while (reported != mReportedTiles.cend() && *reported < tilePosition)
                {
                    mReportedTilesBuffer.push_back(*reported);
                    ++reported;
                }
                const bool wasReported = reported != mReportedTiles.cend() && *reported == tilePosition;
                if (wasReported)
                    ++reported;
                if (const auto it = mCache.find(tilePosition); it != mCache.end())
                    ++it->second.mVersion.mRevision;

                ChangeType changeType = ChangeType::remove;
                bool hasInput = false;
                if (isInTilesPositionsRange(mRange, tilePosition))
                {
                    const auto query = makeIndexQuery(tilePosition);
                    hasInput = mWaterIndex.qbegin(query) != mWaterIndex.qend()
                        || mHeightfieldIndex.qbegin(query) != mHeightfieldIndex.qend()
                        || mObjectIndex.qbegin(query) != mObjectIndex.qend();
                }
                if (hasInput)
                {
                    mReportedTilesBuffer.push_back(tilePosition);
                    changeType = wasReported ? ChangeType::update : ChangeType::add;
                }
                result.emplace(tilePosition, changeType);
            }
            mReportedTilesBuffer.insert(mReportedTilesBuffer.end(), reported, mReportedTiles.cend());
            mReportedTiles.swap(mReportedTilesBuffer);
        }
        return result;
    }

    TileCachedRecastMeshManagerStats TileCachedRecastMeshManager::getStats() const
    {
        const std::lock_guard lock(mMutex);
        return TileCachedRecastMeshManagerStats{
            .mTiles = mCache.size(),
            .mObjects = mObjects.size(),
            .mHeightfields = mHeightfields.size(),
            .mWater = mWater.size(),
        };
    }

    TileCachedRecastMeshManager::IndexPoint TileCachedRecastMeshManager::makeIndexPoint(
        const TilePosition& tilePosition)
    {
        return IndexPoint(tilePosition.x(), tilePosition.y());
    }

    TileCachedRecastMeshManager::IndexBox TileCachedRecastMeshManager::makeIndexBox(const TilesPositionsRange& range)
    {
        assert(range.mBegin != range.mEnd);
        return IndexBox(makeIndexPoint(range.mBegin), makeIndexPoint(range.mEnd - TilePosition(1, 1)));
    }

    TileCachedRecastMeshManager::ObjectIndexValue TileCachedRecastMeshManager::makeObjectIndexValue(
        const TilesPositionsRange& range, ObjectData* id)
    {
        return { makeIndexBox(range), id };
    }

    TileCachedRecastMeshManager::WaterIndexValue TileCachedRecastMeshManager::makeWaterIndexValue(
        const TilesPositionsRange& range, std::map<osg::Vec2i, WaterData>::const_iterator it)
    {
        return { makeIndexBox(range), it };
    }

    TileCachedRecastMeshManager::HeightfieldIndexValue TileCachedRecastMeshManager::makeHeightfieldIndexValue(
        const TilesPositionsRange& range, std::map<osg::Vec2i, HeightfieldData>::const_iterator it)
    {
        return { makeIndexBox(range), it };
    }

    auto TileCachedRecastMeshManager::makeIndexQuery(const TilePosition& tilePosition)
        -> decltype(boost::geometry::index::intersects(IndexBox()))
    {
        const IndexPoint point = makeIndexPoint(tilePosition);
        return boost::geometry::index::intersects(IndexBox(point, point));
    }

    std::shared_ptr<RecastMesh> TileCachedRecastMeshManager::makeMesh(
        const TilePosition& tilePosition, std::size_t* tileRevision) const
    {
        RecastMeshBuilder builder(makeRealTileBoundsWithBorder(mSettings, tilePosition));
        using Object = std::tuple<std::shared_ptr<const Resource::PhysicsShape>, ObjectTransform,
            JPH::ShapeRefC, osg::Matrixd, AreaType>;
        std::vector<Object> objects;
        objects.reserve(64);
        Version version;
        bool hasInput = false;
        {
            const std::lock_guard lock(mMutex);
            for (auto it = mWaterIndex.qbegin(makeIndexQuery(tilePosition)); it != mWaterIndex.qend(); ++it)
            {
                const auto& [cellPosition, data] = *it->second;
                builder.addWater(cellPosition, data.mWater);
                hasInput = true;
            }
            for (auto it = mHeightfieldIndex.qbegin(makeIndexQuery(tilePosition)); it != mHeightfieldIndex.qend(); ++it)
            {
                const auto& [cellPosition, data] = *it->second;
                std::visit(AddHeightfield{ cellPosition, data.mCellSize, builder }, data.mShape);
                hasInput = true;
            }
            for (auto it = mObjectIndex.qbegin(makeIndexQuery(tilePosition)); it != mObjectIndex.qend(); ++it)
            {
                const auto& object = it->second->mObject;
                objects.emplace_back(object.getSource(), object.getObjectTransform(), &object.getShape(),
                    object.getTransform(), object.getAreaType());
                hasInput = true;
            }
            if (hasInput)
            {
                if (mInfiniteWater != mWater.end())
                    builder.addWater(mInfiniteWater->first, mInfiniteWater->second.mWater);
                if (mInfiniteHeightfield != mHeightfields.end())
                    std::visit(
                        AddHeightfield{ mInfiniteHeightfield->first, mInfiniteHeightfield->second.mCellSize, builder },
                        mInfiniteHeightfield->second.mShape);
                version.mGeneration = mGeneration;
                {
                    const std::lock_guard changedLock(mChangedTilesMutex);
                    version.mRevision = mRevision.load(std::memory_order_acquire);
                    if (tileRevision != nullptr)
                    {
                        const auto it = mTileRevisions.find(tilePosition);
                        *tileRevision = it == mTileRevisions.end() ? 0 : it->second;
                    }
                }
            }
        }
        if (!hasInput)
            return nullptr;
        for (const auto& [source, objectTransform, shape, transform, areaType] : objects)
            builder.addObject(*shape, transform, areaType, source, objectTransform);
        return std::move(builder).create(version);
    }

    std::size_t TileCachedRecastMeshManager::getTileRevision(const TilePosition& tilePosition) const
    {
        const std::lock_guard lock(mChangedTilesMutex);
        const auto it = mTileRevisions.find(tilePosition);
        return it == mTileRevisions.end() ? 0 : it->second;
    }

    void TileCachedRecastMeshManager::markTileChanged(const TilePosition& tilePosition)
    {
        const std::lock_guard lock(mChangedTilesMutex);
        mChangedTiles.push_back(tilePosition);
        ++mTileRevisions[tilePosition];
    }

    void TileCachedRecastMeshManager::addChangedTiles(const std::optional<TilesPositionsRange>& range)
    {
        if (range.has_value())
            getTilesPositions(*range, [&](const TilePosition& v) { markTileChanged(v); });
    }
}
