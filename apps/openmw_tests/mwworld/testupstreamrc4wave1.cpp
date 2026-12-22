#include <gtest/gtest.h>

#include <apps/openmw/mwclass/static.hpp>
#include <apps/openmw/mwworld/cell.hpp>
#include <apps/openmw/mwworld/cellstore.hpp>
#include <apps/openmw/mwworld/esmstore.hpp>
#include <components/bsa/bsafile.hpp>
#include <components/detournavigator/navmeshtilescache.hpp>
#include <components/detournavigator/preparednavmeshdata.hpp>
#include <components/detournavigator/recastmesh.hpp>
#include <components/detournavigator/settings.hpp>
#include <components/detournavigator/stats.hpp>
#include <components/detournavigator/tilecachedrecastmeshmanager.hpp>
#include <components/esm3/loadcell.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/esm3/readerscache.hpp>
#include <components/lua_ui/resources.hpp>
#include <components/resource/objectcache.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>

#include <osg/Object>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
    using namespace DetourNavigator;

    Mesh makeSimpleMesh(float offset = 0.0f)
    {
        std::vector<int> indices{ 0, 1, 2 };
        std::vector<float> vertices{ offset, 0, 0, offset + 1, 0, 0, offset + 1, 1, 0 };
        std::vector<AreaType> areaTypes{ AreaType_ground };
        return Mesh(std::move(indices), std::move(vertices), std::move(areaTypes));
    }

    RecastMesh makeSimpleRecastMesh(float offset = 0.0f)
    {
        return RecastMesh(Version{ 0, 0 }, makeSimpleMesh(offset), {}, {}, {}, {});
    }

    RecastSettings makeRecastSettings()
    {
        RecastSettings settings;
        settings.mBorderSize = 16;
        settings.mCellSize = 0.2f;
        settings.mRecastScaleFactor = 0.017647058823529415f;
        settings.mTileSize = 64;
        return settings;
    }

    // -------------------------------------------------------------------------
    // Wave 1.1: NavMeshTilesCache TOCTOU race & self-move safety
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave1, NavMeshTilesCacheConcurrentAcquireReleaseInvariants)
    {
        const AgentBounds bounds{ CollisionShapeType::Aabb, { 1, 2, 3 } };
        const TilePosition tile0{ 0, 0 };
        const TilePosition tile1{ 1, 0 };
        const RecastMesh mesh0 = makeSimpleRecastMesh(0.0f);
        const RecastMesh mesh1 = makeSimpleRecastMesh(10.0f);

        auto sample = std::make_unique<PreparedNavMeshData>();
        sample->mUserId = 1;
        const std::size_t oneItemSize = sizeof(RecastMesh) + getSize(mesh0) + sizeof(PreparedNavMeshData) + getSize(*sample);
        // Tight cache: fits at most 1 item, forcing immediate eviction whenever a free item exists.
        const std::size_t maxSize = oneItemSize;
        NavMeshTilesCache cache(maxSize);

        // Pre-populate tile0 once.
        {
            auto initial = cache.set(bounds, tile0, mesh0, std::move(sample));
            ASSERT_TRUE(initial);
        }

        std::atomic<bool> stop{ false };
        std::atomic<bool> invariantBroken{ false };
        constexpr int kThreads = 4;
        constexpr int kIters = 15000;

        std::vector<std::thread> workers;
        workers.reserve(kThreads);
        for (int t = 0; t < kThreads; ++t)
        {
            workers.emplace_back([&, t] {
                for (int i = 0; i < kIters && !stop.load(std::memory_order_relaxed); ++i)
                {
                    const bool useFirst = ((i + t) % 2) == 0;
                    const TilePosition& tile = useFirst ? tile0 : tile1;
                    const RecastMesh& mesh = useFirst ? mesh0 : mesh1;

                    auto val = cache.get(bounds, tile, mesh);
                    if (!val)
                    {
                        auto data = std::make_unique<PreparedNavMeshData>();
                        data->mUserId = static_cast<unsigned int>(useFirst ? 1 : 2);
                        val = cache.set(bounds, tile, mesh, std::move(data));
                    }
                    if (val)
                    {
                        const unsigned int expectedId = useFirst ? 1u : 2u;
                        if (val.get().mUserId != expectedId)
                        {
                            invariantBroken.store(true, std::memory_order_relaxed);
                            stop.store(true, std::memory_order_relaxed);
                        }
                    }

                    if ((i & 0x3f) == 0)
                    {
                        const auto stats = cache.getStats();
                        if (stats.mNavMeshCacheSize > maxSize || stats.mUsedNavMeshTiles > 2
                            || stats.mCachedNavMeshTiles > 2)
                        {
                            invariantBroken.store(true, std::memory_order_relaxed);
                            stop.store(true, std::memory_order_relaxed);
                        }
                    }
                }
            });
        }
        for (auto& w : workers)
            w.join();

        EXPECT_FALSE(invariantBroken.load());
        const auto finalStats = cache.getStats();
        EXPECT_LE(finalStats.mNavMeshCacheSize, maxSize);
        EXPECT_EQ(finalStats.mUsedNavMeshTiles, 0u);
        EXPECT_LE(finalStats.mCachedNavMeshTiles, 1u);
    }

    TEST(UpstreamRc4Wave1, NavMeshTilesCacheSelfMoveDuplicateAndOversized)
    {
        const AgentBounds bounds{ CollisionShapeType::Aabb, { 1, 2, 3 } };
        const TilePosition tile0{ 0, 0 };
        const RecastMesh mesh0 = makeSimpleRecastMesh(0.0f);

        auto sample = std::make_unique<PreparedNavMeshData>();
        sample->mUserId = 7;
        const std::size_t oneItemSize = sizeof(RecastMesh) + getSize(mesh0) + sizeof(PreparedNavMeshData) + getSize(*sample);
        NavMeshTilesCache cache(oneItemSize * 2);

        // Oversized item rejected cleanly.
        {
            NavMeshTilesCache tiny(oneItemSize - 1);
            auto oversized = tiny.set(bounds, tile0, mesh0, std::make_unique<PreparedNavMeshData>());
            EXPECT_FALSE(oversized);
        }

        // Insert, self-move, and duplicate set().
        auto val = cache.set(bounds, tile0, mesh0, std::move(sample));
        ASSERT_TRUE(val);
        auto* valPtr = &val;
        val = std::move(*valPtr);
        ASSERT_TRUE(val);
        EXPECT_EQ(val.get().mUserId, 7u);

        auto dupData = std::make_unique<PreparedNavMeshData>();
        dupData->mUserId = 99;
        auto dup = cache.set(bounds, tile0, mesh0, std::move(dupData));
        ASSERT_TRUE(dup);
        EXPECT_EQ(dup.get().mUserId, 7u);

        const auto stats = cache.getStats();
        EXPECT_EQ(stats.mUsedNavMeshTiles, 1u);
        EXPECT_EQ(stats.mCachedNavMeshTiles, 0u);
    }

    // -------------------------------------------------------------------------
    // Wave 1.2: TileCachedRecastMeshManager setWorldspace / getLimitedObjectsRange / setRange
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave1, TileCachedRecastMeshManagerGetLimitedObjectsRangeIgnoresInfiniteWater)
    {
        const RecastSettings settings = makeRecastSettings();
        TileCachedRecastMeshManager manager(settings);
        const ESM::RefId interior = ESM::RefId::stringRefId("wave1_interior");
        manager.setWorldspace(interior, nullptr);

        // Interior infinite water uses cellSize == std::numeric_limits<int>::max() and is NOT inserted into mWaterIndex.
        manager.addWater(osg::Vec2i(0, 0), std::numeric_limits<int>::max(), -100.0f, nullptr);

        const TilesPositionsRange range = manager.getLimitedObjectsRange();
        EXPECT_EQ(range, TilesPositionsRange{});
    }

    TEST(UpstreamRc4Wave1, TileCachedRecastMeshManagerSetWorldspaceClearsWaterHeightfieldAndChangedTiles)
    {
        const RecastSettings settings = makeRecastSettings();
        TileCachedRecastMeshManager manager(settings);
        const ESM::RefId ws1 = ESM::RefId::stringRefId("wave1_ws1");
        const ESM::RefId ws2 = ESM::RefId::stringRefId("wave1_ws2");
        manager.setWorldspace(ws1, nullptr);
        manager.setRange(TilesPositionsRange{ TilePosition(-4, -4), TilePosition(4, 4) }, nullptr);

        // Populate finite water, infinite water, and heightfield in ws1 without removing them before setWorldspace.
        manager.addWater(osg::Vec2i(0, 0), 8192, 0.0f, nullptr);
        manager.addWater(osg::Vec2i(1, 1), std::numeric_limits<int>::max(), -50.0f, nullptr);
        manager.addHeightfield(osg::Vec2i(0, 0), 8192, HeightfieldPlane{ 0.0f }, nullptr);

        // Switch worldspace directly without removing water/heightfield first.
        manager.setWorldspace(ws2, nullptr);

        // Stale changed tiles from ws1 must be cleared.
        EXPECT_TRUE(manager.takeChangedTiles(nullptr).empty());

        // Switching worldspace must leave no dangling water/heightfield entries in ws2.
        EXPECT_EQ(manager.getMesh(ws2, TilePosition(0, 0)), nullptr);
        EXPECT_EQ(manager.getLimitedObjectsRange(), TilesPositionsRange{});

        // Adding a single object in ws2 must NOT pull in dangling infinite water or heightfield from ws1.
        const auto shapeRes = std::make_shared<Resource::PhysicsShape>();
        const auto shapeInst = std::make_shared<Resource::PhysicsShapeInstance>(shapeRes);
        const JPH::ShapeRefC box = new JPH::BoxShape(JPH::Vec3(20, 20, 20));
        const ObjectTransform tr{ ESM::Position{ { 0, 0, 0 }, { 0, 0, 0 } }, 0.0f };
        const CollisionShape cs(shapeInst, *box, tr);
        ASSERT_TRUE(manager.addObject(ObjectId(&box), cs, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));

        const auto mesh = manager.getMesh(ws2, TilePosition(0, 0));
        ASSERT_NE(mesh, nullptr);
        EXPECT_TRUE(mesh->getWater().empty());
        EXPECT_TRUE(mesh->getHeightfields().empty());
        EXPECT_TRUE(mesh->getFlatHeightfields().empty());
    }

    TEST(UpstreamRc4Wave1, TileCachedRecastMeshManagerSetRangeMarksSymmetricDifference)
    {
        const RecastSettings settings = makeRecastSettings();
        TileCachedRecastMeshManager manager(settings);
        const ESM::RefId ws = ESM::RefId::stringRefId("wave1_range_ws");
        manager.setWorldspace(ws, nullptr);
        manager.setRange(TilesPositionsRange{ TilePosition(-2, -2), TilePosition(2, 2) }, nullptr);

        const auto shapeRes = std::make_shared<Resource::PhysicsShape>();
        const auto shapeInst = std::make_shared<Resource::PhysicsShapeInstance>(shapeRes);
        const JPH::ShapeRefC box = new JPH::BoxShape(JPH::Vec3(4000, 4000, 100));
        const ObjectTransform tr{ ESM::Position{ { 0, 0, 0 }, { 0, 0, 0 } }, 0.0f };
        const CollisionShape cs(shapeInst, *box, tr);
        ASSERT_TRUE(manager.addObject(ObjectId(&box), cs, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));

        // Populate cache for tile (-2, -2) and drain initial changed tiles.
        ASSERT_NE(manager.getMesh(ws, TilePosition(-2, -2)), nullptr);
        (void)manager.takeChangedTiles(nullptr);

        // Shift range by (+1, 0): column x=-2 leaves, column x=2 enters.
        manager.setRange(TilesPositionsRange{ TilePosition(-1, -2), TilePosition(3, 2) }, nullptr);
        const auto changed = manager.takeChangedTiles(nullptr);

        EXPECT_EQ(manager.getCachedMesh(ws, TilePosition(-2, -2)), nullptr);
        for (int y = -2; y < 2; ++y)
        {
            EXPECT_TRUE(changed.contains(TilePosition(-2, y))) << "missing leaving tile (-2, " << y << ")";
            EXPECT_TRUE(changed.contains(TilePosition(2, y))) << "missing entering tile (2, " << y << ")";
            EXPECT_FALSE(changed.contains(TilePosition(0, y))) << "unexpected unchanged tile (0, " << y << ")";
        }

        // Diagonal shift exercises all 4 difference strips.
        manager.setRange(TilesPositionsRange{ TilePosition(0, -1), TilePosition(4, 3) }, nullptr);
        const auto diagChanged = manager.takeChangedTiles(nullptr);
        EXPECT_TRUE(diagChanged.contains(TilePosition(-1, -2)));
        EXPECT_TRUE(diagChanged.contains(TilePosition(0, -2)));
        EXPECT_TRUE(diagChanged.contains(TilePosition(3, 2)));
        EXPECT_FALSE(diagChanged.contains(TilePosition(1, 0)));

        // Infinite water + finite object must not let empty/infinite water corrupt getLimitedObjectsRange().
        manager.addWater(osg::Vec2i(0, 0), std::numeric_limits<int>::max(), -10.0f, nullptr);
        const TilesPositionsRange limited = manager.getLimitedObjectsRange();
        EXPECT_NE(limited, TilesPositionsRange{});
        EXPECT_LE(limited.mBegin.x(), limited.mEnd.x());
        EXPECT_LE(limited.mBegin.y(), limited.mEnd.y());
    }

    // -------------------------------------------------------------------------
    // Wave 1.4b: LuaUi::ResourceManager::registerTexture must not retain strong ref
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave1, LuaUiResourceManagerRegisterTextureDoesNotLeak)
    {
        LuaUi::ResourceManager rm;
        std::weak_ptr<LuaUi::TextureResource> weak;
        {
            auto tex = rm.registerTexture(LuaUi::TextureData{ VFS::Path::Normalized("white"), { 0, 0 }, { 0, 0 } });
            ASSERT_NE(tex, nullptr);
            weak = tex;
        }
        EXPECT_TRUE(weak.expired());
    }

    // -------------------------------------------------------------------------
    // Wave 1.5: ObjectCache::update with expiryDelay == 0.0
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave1, ObjectCacheZeroExpiryDelayPreservesInUseAndFreshEntries)
    {
        Resource::GenericObjectCache<std::string, osg::ref_ptr<osg::Object>> cache;
        const std::string activeKey = "active_nif";
        const std::string freshKey = "fresh_nif";

        osg::ref_ptr<osg::Object> activeObj = new osg::DummyObject();
        cache.addEntryToObjectCache(activeKey, activeObj, 0.0);

        {
            osg::ref_ptr<osg::Object> freshObj = new osg::DummyObject();
            cache.addEntryToObjectCache(freshKey, freshObj, 0.0);
        }

        // First update with expiryDelay == 0.0:
        // - activeObj has external ref (useCount > 1) -> MUST NOT be evicted.
        // - freshObj has mLastUsage == 0 -> survives initial timestamping once.
        cache.update(10.0, 0.0);
        EXPECT_NE(cache.getRefFromObjectCache(activeKey), nullptr);
        EXPECT_NE(cache.getRefFromObjectCache(freshKey), nullptr);

        // Second update at a later timestamp:
        // - activeObj is STILL referenced externally -> MUST NOT be evicted.
        // - freshObj has no external ref and was already stamped at 10.0 -> MUST be evicted.
        cache.update(11.0, 0.0);
        EXPECT_NE(cache.getRefFromObjectCache(activeKey), nullptr);
        EXPECT_EQ(cache.getRefFromObjectCache(freshKey), nullptr);

        // Once external ref is dropped, activeObj is evicted on the next update.
        activeObj = nullptr;
        cache.update(12.0, 0.0);
        EXPECT_EQ(cache.getRefFromObjectCache(activeKey), nullptr);
    }

    // -------------------------------------------------------------------------
    // Wave 1.6a: CellStore::hasId on State_Loaded
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave1, CellStoreHasIdReturnsTrueForLoadedRefAndFalseForMissing)
    {
        MWClass::Static::registerSelf();

        ESM::Static stat;
        stat.blank();
        stat.mId = ESM::RefId::stringRefId("wave1_test_static");

        ESM::Cell esmCell;
        esmCell.blank();
        esmCell.mName = "wave1_test_cell";
        esmCell.mData.mFlags = ESM::Cell::Interior;

        MWWorld::ESMStore store;
        store.insert(stat);

        ESM::ReadersCache readers;
        MWWorld::Cell cell(esmCell);
        MWWorld::CellStore cellStore(std::move(cell), store, readers);
        cellStore.load();

        ESM::CellRef cellRef;
        cellRef.blank();
        cellRef.mRefID = stat.mId;
        cellRef.mRefNum = ESM::RefNum{ .mIndex = 1, .mContentFile = 0 };
        MWWorld::LiveCellRef<ESM::Static> liveRef(cellRef, &stat);
        cellStore.insert(&liveRef);

        EXPECT_TRUE(cellStore.hasId(stat.mId));
        EXPECT_FALSE(cellStore.hasId(ESM::RefId::stringRefId("wave1_nonexistent_static")));
    }

    // -------------------------------------------------------------------------
    // Wave 1.6b: BSAFile::readHeader rejects dirsize < 12 * filenum cleanly
    // -------------------------------------------------------------------------
    TEST(UpstreamRc4Wave1, BSAFileRejectsCorruptDirSizeUnderflowCleanly)
    {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto path = std::filesystem::temp_directory_path() / ("wave1-corrupt-" + std::to_string(stamp) + ".bsa");
        struct TempFileGuard
        {
            std::filesystem::path mPath;
            ~TempFileGuard() { std::error_code ec; std::filesystem::remove(mPath, ec); }
        } guard{ path };
        {
            std::ofstream out(path, std::ios::binary);
            // BSA format 0x100, dirsize = 12, filenum = 2 -> filenum*21 (42) <= fsize-12 (52),
            // dirsize + 8*filenum (28) <= 52, but dirsize (12) < 12*filenum (24) -> unsigned underflow!
            const uint32_t header[3] = { 0x100u, 12u, 2u };
            out.write(reinterpret_cast<const char*>(header), sizeof(header));
            const std::vector<char> padding(52, 0);
            out.write(padding.data(), static_cast<std::streamsize>(padding.size()));
        }

        Bsa::BSAFile bsa;
        try
        {
            bsa.open(path);
            FAIL() << "Expected BSAFile::open to reject corrupt dirsize < 12 * filenum";
        }
        catch (const std::length_error& e)
        {
            FAIL() << "Unsigned underflow triggered std::length_error instead of BSAFile::fail: " << e.what();
        }
        catch (const std::bad_alloc& e)
        {
            FAIL() << "Unsigned underflow triggered std::bad_alloc instead of BSAFile::fail: " << e.what();
        }
        catch (const std::runtime_error& e)
        {
            EXPECT_NE(std::string_view(e.what()).find("Directory"), std::string_view::npos) << e.what();
        }
    }
}
