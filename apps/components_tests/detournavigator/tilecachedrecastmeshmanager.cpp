
#include <components/detournavigator/debug.hpp>
#include <components/detournavigator/recastmesh.hpp>
#include <components/detournavigator/settingsutils.hpp>
#include <components/detournavigator/stats.hpp>
#include <components/detournavigator/tilecachedrecastmeshmanager.hpp>
#include <atomic>
#include <memory>
#include <thread>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>

#include <osg/io_utils>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

namespace
{
    using namespace testing;
    using namespace DetourNavigator;

    struct DetourNavigatorTileCachedRecastMeshManagerTest : Test
    {
        RecastSettings mSettings;
        const ObjectTransform mObjectTransform{ ESM::Position{ { 0, 0, 0 }, { 0, 0, 0 } }, 0.0f };
        const std::shared_ptr<const Resource::PhysicsShape> mShape = std::make_shared<Resource::PhysicsShape>();
        const std::shared_ptr<const Resource::PhysicsShapeInstance> mInstance = std::make_shared<Resource::PhysicsShapeInstance>(mShape);
        const ESM::RefId mWorldspace = ESM::RefId::stringRefId("worldspace");
        const ESM::RefId mOtherWorldspace = ESM::RefId::stringRefId("other");

        DetourNavigatorTileCachedRecastMeshManagerTest()
        {
            mSettings.mBorderSize = 16;
            mSettings.mCellSize = 0.2f;
            mSettings.mRecastScaleFactor = 0.017647058823529415f;
            mSettings.mTileSize = 64;
        }
    };

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, get_mesh_for_empty_should_return_nullptr)
    {
        TileCachedRecastMeshManager manager(mSettings);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(0, 0)), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, get_revision_for_empty_should_return_zero)
    {
        const TileCachedRecastMeshManager manager(mSettings);
        EXPECT_EQ(manager.getRevision(), 0);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_object_for_new_object_should_return_true)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        EXPECT_TRUE(manager.addObject(
            ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_object_for_existing_object_should_return_false)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_FALSE(manager.addObject(
            ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_object_should_add_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        ASSERT_TRUE(manager.addObject(
            ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
        for (int x = -1; x < 1; ++x)
            for (int y = -1; y < 1; ++y)
                ASSERT_NE(manager.getMesh(mWorldspace, TilePosition(x, y)), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_object_should_return_add_changed_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        const TilesPositionsRange range{
            .mBegin = TilePosition(0, 0),
            .mEnd = TilePosition(1, 1),
        };
        manager.setRange(range, nullptr);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr), ElementsAre(std::pair(TilePosition(0, 0), ChangeType::add)));
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, collision_switch_keeps_cached_geometry_current)
    {
        const auto zero = JPH::Vec3::sZero();
        const auto rotation = JPH::Quat::sIdentity();
        JPH::MutableCompoundShapeSettings settings;
        settings.AddShape(zero, rotation, new JPH::BoxShape(JPH::Vec3(10, 10, 20)));
        settings.AddShape(zero, rotation, new JPH::BoxShape(JPH::Vec3(20, 20, 100)));
        auto result = settings.Create();
        ASSERT_FALSE(result.HasError());
        auto& compound = static_cast<JPH::MutableCompoundShape&>(*result.Get());
        const ObjectId id(&compound);
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const CollisionShape shape(mInstance, compound, mObjectTransform);
        const auto transform = osg::Matrixd::identity();
        ASSERT_TRUE(manager.addObject(id, shape, transform, AreaType_ground, nullptr));
        const auto tile = TilePosition(0, 0);
        EXPECT_EQ(manager.takeChangedTiles(nullptr).at(tile), ChangeType::add);
        const auto before = manager.getMesh(mWorldspace, tile);
        ASSERT_NE(before, nullptr);
        EXPECT_EQ(before->getMesh().getIndices().size(), 72u);

        // A disappearing child may leave the compound's bounds unchanged.
        compound.ModifyShape(0, zero, rotation, new JPH::EmptyShape());
        EXPECT_TRUE(manager.updateObject(id, transform, AreaType_ground, nullptr));
        EXPECT_EQ(manager.takeChangedTiles(nullptr).at(tile), ChangeType::update);
        const auto after = manager.getMesh(mWorldspace, tile);
        ASSERT_NE(after, nullptr);
        EXPECT_EQ(after->getMesh().getIndices().size(), 36u);
        EXPECT_EQ(before->getMesh().getIndices().size(), 72u);
        EXPECT_FALSE(manager.updateObject(id, transform, AreaType_ground, nullptr));
        EXPECT_TRUE(manager.takeChangedTiles(nullptr).empty());

        compound.ModifyShape(0, zero, rotation, new JPH::BoxShape(JPH::Vec3(10, 10, 20)));
        EXPECT_TRUE(manager.updateObject(id, transform, AreaType_ground, nullptr));
        EXPECT_EQ(manager.takeChangedTiles(nullptr).at(tile), ChangeType::update);
        const auto restored = manager.getMesh(mWorldspace, tile);
        ASSERT_NE(restored, nullptr);
        EXPECT_EQ(restored->getMesh().getIndices(), before->getMesh().getIndices());
        EXPECT_EQ(restored->getMesh().getVertices(), before->getMesh().getVertices());
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, update_object_for_changed_object_should_add_changed_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const osg::Matrixd transform
            = osg::Matrixd::translate(osg::Vec3f(getTileSize(mSettings) / mSettings.mRecastScaleFactor, 0, 0));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        const TilesPositionsRange range{
            .mBegin = TilePosition(-1, -1),
            .mEnd = TilePosition(2, 2),
        };
        manager.setRange(range, nullptr);
        manager.addObject(ObjectId(&boxShape), shape, transform, AreaType::AreaType_ground, nullptr);
        manager.takeChangedTiles(nullptr);
        EXPECT_TRUE(
            manager.updateObject(ObjectId(&boxShape), osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
        EXPECT_THAT(manager.takeChangedTiles(nullptr),
            ElementsAre(std::pair(TilePosition(-1, -1), ChangeType::add),
                std::pair(TilePosition(-1, 0), ChangeType::add), std::pair(TilePosition(0, -1), ChangeType::update),
                std::pair(TilePosition(0, 0), ChangeType::update), std::pair(TilePosition(1, -1), ChangeType::remove),
                std::pair(TilePosition(1, 0), ChangeType::remove)));
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, object_removals_report_types)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape1 = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const JPH::ShapeRefC boxShape2 = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape1(mInstance, *boxShape1, mObjectTransform);
        const CollisionShape shape2(mInstance, *boxShape2, mObjectTransform);
        const TilesPositionsRange range{
            .mBegin = TilePosition(0, 0),
            .mEnd = TilePosition(1, 1),
        };
        manager.setRange(range, nullptr);
        manager.addWater(osg::Vec2i(0, 0), std::numeric_limits<int>::max(), 0.0f, nullptr);
        manager.addObject(ObjectId(&boxShape1), shape1, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        manager.addObject(ObjectId(&boxShape2), shape2, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr), ElementsAre(std::pair(TilePosition(0, 0), ChangeType::add)));
        manager.removeObject(ObjectId(&boxShape1), nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr), ElementsAre(std::pair(TilePosition(0, 0), ChangeType::update)));
        manager.removeObject(ObjectId(&boxShape2), nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr), ElementsAre(std::pair(TilePosition(0, 0), ChangeType::remove)));
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, pending_remove_reports_add)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape1 = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const JPH::ShapeRefC boxShape2 = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape1(mInstance, *boxShape1, mObjectTransform);
        const CollisionShape shape2(mInstance, *boxShape2, mObjectTransform);
        const TilesPositionsRange range{
            .mBegin = TilePosition(0, 0),
            .mEnd = TilePosition(1, 1),
        };
        manager.setRange(range, nullptr);
        manager.addObject(ObjectId(&boxShape1), shape1, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        manager.addObject(ObjectId(&boxShape2), shape2, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        manager.removeObject(ObjectId(&boxShape1), nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr), ElementsAre(std::pair(TilePosition(0, 0), ChangeType::add)));
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        update_object_for_not_changed_object_should_not_add_changed_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        manager.takeChangedTiles(nullptr);
        EXPECT_FALSE(
            manager.updateObject(ObjectId(&boxShape), osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
        EXPECT_THAT(manager.takeChangedTiles(nullptr), IsEmpty());
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, remove_object_should_return_add_changed_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        const TilesPositionsRange range{
            .mBegin = TilePosition(0, 0),
            .mEnd = TilePosition(1, 1),
        };
        manager.setRange(range, nullptr);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        manager.takeChangedTiles(nullptr);
        manager.removeObject(ObjectId(&boxShape), nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr), ElementsAre(std::pair(TilePosition(0, 0), ChangeType::remove)));
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_mesh_after_add_object_should_return_recast_mesh_for_each_used_tile)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(-1, -1)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(-1, 0)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, -1)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, 0)), nullptr);
    }

    TEST_F(
        DetourNavigatorTileCachedRecastMeshManagerTest, get_mesh_after_add_object_should_return_nullptr_for_unused_tile)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(1, 0)), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_mesh_for_moved_object_should_return_recast_mesh_for_each_used_tile)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const TilesPositionsRange range{
            .mBegin = TilePosition(-1, -1),
            .mEnd = TilePosition(2, 2),
        };
        manager.setRange(range, nullptr);
        manager.setWorldspace(mWorldspace, nullptr);

        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const osg::Matrixd transform
            = osg::Matrixd::translate(osg::Vec3f(getTileSize(mSettings) / mSettings.mRecastScaleFactor, 0, 0));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);

        manager.addObject(ObjectId(&boxShape), shape, transform, AreaType::AreaType_ground, nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, -1)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, 0)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(1, 0)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(1, -1)), nullptr);

        manager.updateObject(ObjectId(&boxShape), osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(-1, -1)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(-1, 0)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, -1)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, 0)), nullptr);
    }

    TEST_F(
        DetourNavigatorTileCachedRecastMeshManagerTest, get_mesh_for_moved_object_should_return_nullptr_for_unused_tile)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);

        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const osg::Matrixd transform
            = osg::Matrixd::translate(osg::Vec3f(getTileSize(mSettings) / mSettings.mRecastScaleFactor, 0, 0));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);

        manager.addObject(ObjectId(&boxShape), shape, transform, AreaType::AreaType_ground, nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(-1, -1)), nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(-1, 0)), nullptr);

        manager.updateObject(ObjectId(&boxShape), osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(1, 0)), nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(1, -1)), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_mesh_for_removed_object_should_return_nullptr_for_all_previously_used_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        manager.removeObject(ObjectId(&boxShape), nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(-1, -1)), nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(-1, 0)), nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(0, -1)), nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, TilePosition(0, 0)), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_mesh_for_not_changed_object_after_update_should_return_recast_mesh_for_same_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);

        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(-1, -1)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(-1, 0)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, -1)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, 0)), nullptr);

        manager.updateObject(ObjectId(&boxShape), osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(-1, -1)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(-1, 0)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, -1)), nullptr);
        EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(0, 0)), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_revision_after_add_object_new_should_return_incremented_value)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const auto initialRevision = manager.getRevision();
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_EQ(manager.getRevision(), initialRevision + 1);
    }

    TEST_F(
        DetourNavigatorTileCachedRecastMeshManagerTest, get_revision_after_add_object_existing_should_return_same_value)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        const auto beforeAddRevision = manager.getRevision();
        EXPECT_FALSE(manager.addObject(
            ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
        EXPECT_EQ(manager.getRevision(), beforeAddRevision);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_revision_after_update_moved_object_should_return_incremented_value)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const osg::Matrixd transform
            = osg::Matrixd::translate(osg::Vec3f(getTileSize(mSettings) / mSettings.mRecastScaleFactor, 0, 0));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, transform, AreaType::AreaType_ground, nullptr);
        const auto beforeUpdateRevision = manager.getRevision();
        manager.updateObject(ObjectId(&boxShape), osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_EQ(manager.getRevision(), beforeUpdateRevision + 1);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_revision_after_update_not_changed_object_should_return_same_value)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        const auto beforeUpdateRevision = manager.getRevision();
        manager.updateObject(ObjectId(&boxShape), osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        EXPECT_EQ(manager.getRevision(), beforeUpdateRevision);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_revision_after_remove_existing_object_should_return_incremented_value)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        const auto beforeRemoveRevision = manager.getRevision();
        manager.removeObject(ObjectId(&boxShape), nullptr);
        EXPECT_EQ(manager.getRevision(), beforeRemoveRevision + 1);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_revision_after_remove_absent_object_should_return_same_value)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const auto beforeRemoveRevision = manager.getRevision();
        manager.removeObject(ObjectId(&manager), nullptr);
        EXPECT_EQ(manager.getRevision(), beforeRemoveRevision);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_water_for_new_water_should_add_changed_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 8192;
        manager.addWater(cellPosition, cellSize, 0.0f, nullptr);
        const auto changedTiles = manager.takeChangedTiles(nullptr);
        EXPECT_EQ(changedTiles.begin()->first, TilePosition(-1, -1));
        EXPECT_EQ(changedTiles.rbegin()->first, TilePosition(11, 11));
        for (const auto& [k, v] : changedTiles)
            EXPECT_EQ(v, ChangeType::add) << k;
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_water_for_not_max_int_should_add_new_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 8192;
        manager.addWater(cellPosition, cellSize, 0.0f, nullptr);
        for (int x = -1; x < 12; ++x)
            for (int y = -1; y < 12; ++y)
                ASSERT_NE(manager.getMesh(mWorldspace, TilePosition(x, y)), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_water_for_max_int_should_not_add_new_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        ASSERT_TRUE(manager.addObject(
            ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = std::numeric_limits<int>::max();
        manager.addWater(cellPosition, cellSize, 0.0f, nullptr);
        for (int x = -6; x < 6; ++x)
            for (int y = -6; y < 6; ++y)
                ASSERT_EQ(manager.getMesh(mWorldspace, TilePosition(x, y)) != nullptr,
                    -1 <= x && x <= 0 && -1 <= y && y <= 0);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, remove_water_for_absent_cell_should_not_add_changed_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.removeWater(osg::Vec2i(0, 0), nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr), ElementsAre());
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, remove_water_for_existing_cell_should_add_changed_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 8192;
        manager.addWater(cellPosition, cellSize, 0.0f, nullptr);
        manager.takeChangedTiles(nullptr);
        manager.removeWater(cellPosition, nullptr);
        const auto changedTiles = manager.takeChangedTiles(nullptr);
        EXPECT_EQ(changedTiles.begin()->first, TilePosition(-1, -1));
        EXPECT_EQ(changedTiles.rbegin()->first, TilePosition(11, 11));
        for (const auto& [k, v] : changedTiles)
            EXPECT_EQ(v, ChangeType::remove) << k;
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, water_removal_reports_types)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 8192;
        manager.addWater(cellPosition, cellSize, 0.0f, nullptr);
        manager.takeChangedTiles(nullptr);
        manager.removeWater(cellPosition, nullptr);
        const auto changedTiles = manager.takeChangedTiles(nullptr);
        EXPECT_EQ(changedTiles.size(), 169);
        for (const auto& [k, v] : changedTiles)
        {
            const bool hasObject = -1 <= k.x() && k.x() <= 0 && -1 <= k.y() && k.y() <= 0;
            EXPECT_EQ(v, hasObject ? ChangeType::update : ChangeType::remove) << k;
        }
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, remove_water_for_existing_cell_should_remove_empty_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 8192;
        manager.addWater(cellPosition, cellSize, 0.0f, nullptr);
        manager.removeWater(cellPosition, nullptr);
        for (int x = -6; x < 6; ++x)
            for (int y = -6; y < 6; ++y)
                ASSERT_EQ(manager.getMesh(mWorldspace, TilePosition(x, y)), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, remove_water_for_existing_cell_should_leave_not_empty_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        ASSERT_TRUE(manager.addObject(
            ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 8192;
        manager.addWater(cellPosition, cellSize, 0.0f, nullptr);
        manager.removeWater(cellPosition, nullptr);
        for (int x = -6; x < 6; ++x)
            for (int y = -6; y < 6; ++y)
                ASSERT_EQ(manager.getMesh(mWorldspace, TilePosition(x, y)) != nullptr,
                    -1 <= x && x <= 0 && -1 <= y && y <= 0);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, remove_object_should_not_remove_tile_with_water)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 8192;
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        ASSERT_TRUE(manager.addObject(
            ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
        manager.addWater(cellPosition, cellSize, 0.0f, nullptr);
        manager.removeObject(ObjectId(&boxShape), nullptr);
        for (int x = -1; x < 12; ++x)
            for (int y = -1; y < 12; ++y)
                ASSERT_NE(manager.getMesh(mWorldspace, TilePosition(x, y)), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, set_new_worldspace_should_remove_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const TilesPositionsRange range{
            .mBegin = TilePosition(0, 0),
            .mEnd = TilePosition(1, 1),
        };
        manager.setRange(range, nullptr);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(nullptr, *boxShape, mObjectTransform);
        ASSERT_TRUE(manager.addObject(
            ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
        EXPECT_THAT(manager.takeChangedTiles(nullptr), ElementsAre(std::pair(TilePosition(0, 0), ChangeType::add)));
        const ESM::RefId otherWorldspace(ESM::FormId::fromUint32(0x1));
        manager.setWorldspace(otherWorldspace, nullptr);
        ASSERT_EQ(manager.getMesh(otherWorldspace, TilePosition(0, 0)), nullptr);
        ASSERT_TRUE(manager.addObject(
            ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr));
        EXPECT_THAT(manager.takeChangedTiles(nullptr), ElementsAre(std::pair(TilePosition(0, 0), ChangeType::add)));
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, set_bounds_should_add_changed_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        const TilesPositionsRange range1{
            .mBegin = TilePosition(0, 0),
            .mEnd = TilePosition(1, 1),
        };
        manager.setRange(range1, nullptr);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);
        const TilesPositionsRange range2{
            .mBegin = TilePosition(-1, -1),
            .mEnd = TilePosition(0, 0),
        };
        manager.takeChangedTiles(nullptr);
        manager.setRange(range2, nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr),
            ElementsAre(
                std::pair(TilePosition(-1, -1), ChangeType::add), std::pair(TilePosition(0, 0), ChangeType::remove)));
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, set_range_should_remove_cached_recast_meshes_outside_range)
    {
        TileCachedRecastMeshManager manager(mSettings);

        manager.setWorldspace(mWorldspace, nullptr);

        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(100, 100, 20));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        const TilesPositionsRange range1{
            .mBegin = TilePosition(0, 0),
            .mEnd = TilePosition(1, 1),
        };
        manager.setRange(range1, nullptr);
        manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType::AreaType_ground, nullptr);

        const TilePosition tilePosition(0, 0);

        ASSERT_EQ(manager.getCachedMesh(mWorldspace, tilePosition), nullptr);
        ASSERT_NE(manager.getMesh(mWorldspace, tilePosition), nullptr);
        ASSERT_NE(manager.getCachedMesh(mWorldspace, tilePosition), nullptr);

        const TilesPositionsRange range2{
            .mBegin = TilePosition(-1, -1),
            .mEnd = TilePosition(0, 0),
        };
        manager.takeChangedTiles(nullptr);
        manager.setRange(range2, nullptr);

        ASSERT_EQ(manager.getCachedMesh(mWorldspace, tilePosition), nullptr);
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_heightfield_plane_should_add_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const osg::Vec2i cellPosition(1, 2);
        const int cellSize = 32;
        const HeightfieldPlane plane{
            .mHeight = 1000,
        };
        manager.addHeightfield(cellPosition, cellSize, plane, nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr),
            ElementsAre( //
                std::pair(TilePosition(-1, -1), ChangeType::add), //
                std::pair(TilePosition(-1, 0), ChangeType::add), //
                std::pair(TilePosition(0, -1), ChangeType::add), //
                std::pair(TilePosition(0, 0), ChangeType::add) //
                ));
        for (int x = -1; x < 1; ++x)
            for (int y = -1; y < 1; ++y)
                EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(x, y)), nullptr) << x << " " << y;
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_heightfield_surface_should_add_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const osg::Vec2i cellPosition(1, 2);
        const int cellSize = 32;
        const std::array<float, 25> heights{ {
            1000, 1100, 1200, 1300, 1400, // 0
            1100, 1200, 1300, 1400, 1600, // 1
            1200, 1300, 1400, 1500, 1500, // 2
            1400, 1500, 1600, 1700, 1800, // 3
            1600, 1700, 1800, 1900, 2000, // 4
        } };
        const HeightfieldSurface surface{
            .mHeights = heights.data(),
            .mSize = 5,
            .mMinHeight = 1000,
            .mMaxHeight = 2000,
        };
        manager.addHeightfield(cellPosition, cellSize, surface, nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr),
            ElementsAre( //
                std::pair(TilePosition(-1, -1), ChangeType::add), //
                std::pair(TilePosition(-1, 0), ChangeType::add), //
                std::pair(TilePosition(0, -1), ChangeType::add), //
                std::pair(TilePosition(0, 0), ChangeType::add) //
                ));
        for (int x = -1; x < 1; ++x)
            for (int y = -1; y < 1; ++y)
                EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(x, y)), nullptr) << x << " " << y;
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, add_water_should_add_tiles)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const osg::Vec2i cellPosition(1, 2);
        const int cellSize = 32;
        const float level = 1000;
        manager.addWater(cellPosition, cellSize, level, nullptr);
        EXPECT_THAT(manager.takeChangedTiles(nullptr),
            ElementsAre( //
                std::pair(TilePosition(-1, -1), ChangeType::add), //
                std::pair(TilePosition(-1, 0), ChangeType::add), //
                std::pair(TilePosition(0, -1), ChangeType::add), //
                std::pair(TilePosition(0, 0), ChangeType::add) //
                ));
        for (int x = -1; x < 1; ++x)
            for (int y = -1; y < 1; ++y)
                EXPECT_NE(manager.getMesh(mWorldspace, TilePosition(x, y)), nullptr) << x << " " << y;
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest, heightfield_surface_owner_keeps_heights_alive_for_get_mesh)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const osg::Vec2i cellPosition(1, 2);
        const int cellSize = 32;
        auto heights = std::make_shared<std::array<float, 25>>(std::array<float, 25>{
            1000, 1100, 1200, 1300, 1400,
            1100, 1200, 1300, 1400, 1600,
            1200, 1300, 1400, 1500, 1500,
            1400, 1500, 1600, 1700, 1800,
            1600, 1700, 1800, 1900, 2000,
        });
        const std::weak_ptr<std::array<float, 25>> weakOwner = heights;
        {
            const HeightfieldSurface surface{
                .mHeights = heights->data(),
                .mSize = 5,
                .mMinHeight = 1000,
                .mMaxHeight = 2000,
                .mOwner = heights,
            };
            manager.addHeightfield(cellPosition, cellSize, surface, nullptr);
        }
        heights.reset();
        ASSERT_FALSE(weakOwner.expired());

        const auto mesh = manager.getMesh(mWorldspace, TilePosition(0, 0));
        ASSERT_NE(mesh, nullptr);
        ASSERT_EQ(mesh->getHeightfields().size(), 1u);
        const auto& hf = mesh->getHeightfields().front();
        EXPECT_EQ(hf.mOriginalSize, 5u);
        EXPECT_FLOAT_EQ(hf.mMinHeight, 1000.f);
        EXPECT_FLOAT_EQ(hf.mMaxHeight, 2000.f);
        ASSERT_FALSE(hf.mHeights.empty());
        for (const float h : hf.mHeights)
        {
            EXPECT_GE(h, 1000.f);
            EXPECT_LE(h, 2000.f);
        }

        manager.removeHeightfield(cellPosition, nullptr);
        EXPECT_TRUE(weakOwner.expired());
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        get_mesh_does_not_cache_stale_tile_after_worldspace_or_range_change)
    {
        TileCachedRecastMeshManager manager(mSettings);
        const JPH::ShapeRefC boxShape = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const CollisionShape shape(mInstance, *boxShape, mObjectTransform);
        const TilePosition tile(0, 0);
        const TilesPositionsRange inRange{
            .mBegin = TilePosition(0, 0),
            .mEnd = TilePosition(1, 1),
        };
        const TilesPositionsRange outOfRange{
            .mBegin = TilePosition(10, 10),
            .mEnd = TilePosition(11, 11),
        };

        // Direct checks after out-of-range and worldspace switch.
        manager.setWorldspace(mWorldspace, nullptr);
        manager.setRange(inRange, nullptr);
        ASSERT_TRUE(manager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType_ground, nullptr));
        manager.setRange(outOfRange, nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, tile), nullptr);
        EXPECT_EQ(manager.getCachedMesh(mWorldspace, tile), nullptr);
        EXPECT_EQ(manager.getStats().mTiles, 0u);

        manager.setRange(inRange, nullptr);
        manager.setWorldspace(mOtherWorldspace, nullptr);
        EXPECT_EQ(manager.getMesh(mWorldspace, tile), nullptr);
        EXPECT_EQ(manager.getCachedMesh(mOtherWorldspace, tile), nullptr);
        EXPECT_EQ(manager.getStats().mTiles, 0u);

        // Concurrent getMesh() vs setWorldspace() / setRange(): cache must never retain stale tiles.
        for (int iter = 0; iter < 64; ++iter)
        {
            TileCachedRecastMeshManager iterManager(mSettings);
            iterManager.setWorldspace(mWorldspace, nullptr);
            iterManager.setRange(inRange, nullptr);
            ASSERT_TRUE(
                iterManager.addObject(ObjectId(&boxShape), shape, osg::Matrixd::identity(), AreaType_ground, nullptr));

            std::atomic<bool> start{ false };
            std::thread worker([&] {
                while (!start.load(std::memory_order_acquire))
                {
                }
                (void)iterManager.getMesh(mWorldspace, tile);
            });
            start.store(true, std::memory_order_release);
            if ((iter & 1) == 0)
                iterManager.setWorldspace(mOtherWorldspace, nullptr);
            else
                iterManager.setRange(outOfRange, nullptr);
            worker.join();

            EXPECT_EQ(iterManager.getStats().mTiles, 0u) << "iter=" << iter;
            EXPECT_EQ(iterManager.getCachedMesh(mWorldspace, tile), nullptr);
            EXPECT_EQ(iterManager.getCachedMesh(mOtherWorldspace, tile), nullptr);
        }
    }

    TEST_F(DetourNavigatorTileCachedRecastMeshManagerTest,
        add_changed_tile_bumps_revision_and_stale_get_mesh_does_not_overwrite_invalidated_tile)
    {
        TileCachedRecastMeshManager manager(mSettings);
        manager.setWorldspace(mWorldspace, nullptr);
        const TilePosition tile(0, 0);
        const TilePosition unrelatedTile(10, 10);
        const JPH::ShapeRefC boxShape1 = new JPH::BoxShape(JPH::Vec3(20, 20, 100));
        const JPH::ShapeRefC boxShape2 = new JPH::BoxShape(JPH::Vec3(30, 30, 100));
        const CollisionShape shape1(mInstance, *boxShape1, mObjectTransform);
        const CollisionShape shape2(mInstance, *boxShape2, mObjectTransform);

        ASSERT_TRUE(manager.addObject(ObjectId(&boxShape1), shape1, osg::Matrixd::identity(), AreaType_ground, nullptr));
        manager.takeChangedTiles(nullptr);

        // addChangedTile() must bump mRevision and work safely even while an UpdateGuard holds mMutex.
        const std::size_t revBefore = manager.getRevision();
        manager.addChangedTile(tile);
        EXPECT_GT(manager.getRevision(), revBefore);
        {
            const auto guard = manager.makeUpdateGuard();
            const std::size_t revGuarded = manager.getRevision();
            manager.addChangedTile(unrelatedTile);
            EXPECT_GT(manager.getRevision(), revGuarded);
        }
        const auto changed = manager.takeChangedTiles(nullptr);
        EXPECT_TRUE(changed.contains(tile));
        EXPECT_TRUE(changed.contains(unrelatedTile));

        // Invalidating an unrelated tile must not prevent caching an unaffected tile.
        manager.addChangedTile(unrelatedTile);
        ASSERT_NE(manager.getMesh(mWorldspace, tile), nullptr);
        EXPECT_NE(manager.getCachedMesh(mWorldspace, tile), nullptr);

        // Concurrent getMesh() vs same-generation tile invalidation must never leave a stale cached mesh.
        for (int iter = 0; iter < 64; ++iter)
        {
            TileCachedRecastMeshManager iterManager(mSettings);
            iterManager.setWorldspace(mWorldspace, nullptr);
            ASSERT_TRUE(
                iterManager.addObject(ObjectId(&boxShape1), shape1, osg::Matrixd::identity(), AreaType_ground, nullptr));
            iterManager.takeChangedTiles(nullptr);

            std::atomic<bool> start{ false };
            std::thread worker([&] {
                while (!start.load(std::memory_order_acquire))
                {
                }
                (void)iterManager.getMesh(mWorldspace, tile);
            });
            start.store(true, std::memory_order_release);
            ASSERT_TRUE(
                iterManager.addObject(ObjectId(&boxShape2), shape2, osg::Matrixd::identity(), AreaType_ground, nullptr));
            const std::size_t postUpdateRevision = iterManager.getRevision();
            iterManager.takeChangedTiles(nullptr);
            worker.join();

            const auto finalMesh = iterManager.getMesh(mWorldspace, tile);
            ASSERT_NE(finalMesh, nullptr) << "iter=" << iter;
            EXPECT_GE(finalMesh->getVersion().mRevision, postUpdateRevision) << "iter=" << iter;
        }
    }
}
