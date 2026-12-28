#include "operators.hpp"
#include "settings.hpp"
#include <memory>

#include <components/detournavigator/agentbounds.hpp>
#include <components/detournavigator/flags.hpp>
#include <components/detournavigator/makenavmesh.hpp>
#include <components/detournavigator/navmeshdata.hpp>
#include <components/detournavigator/offmeshconnection.hpp>
#include <components/detournavigator/preparednavmeshdata.hpp>
#include <components/detournavigator/recastmesh.hpp>
#include <components/detournavigator/recastmeshbuilder.hpp>
#include <components/detournavigator/settingsutils.hpp>
#include <components/esm3/loadland.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <DetourCommon.h>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <new>

namespace DetourNavigator
{
    static inline bool operator==(const Water& lhs, const Water& rhs)
    {
        const auto tie = [](const Water& v) { return std::tie(v.mCellSize, v.mLevel); };
        return tie(lhs) == tie(rhs);
    }

    static inline bool operator==(const CellWater& lhs, const CellWater& rhs)
    {
        const auto tie = [](const CellWater& v) { return std::tie(v.mCellPosition, v.mWater); };
        return tie(lhs) == tie(rhs);
    }

    static inline bool operator==(const Heightfield& lhs, const Heightfield& rhs)
    {
        return makeTuple(lhs) == makeTuple(rhs);
    }

    static inline bool operator==(const FlatHeightfield& lhs, const FlatHeightfield& rhs)
    {
        const auto tie = [](const FlatHeightfield& v) { return std::tie(v.mCellPosition, v.mCellSize, v.mHeight); };
        return tie(lhs) == tie(rhs);
    }
}

namespace
{
    using namespace testing;
    using namespace DetourNavigator;

    struct DetourNavigatorRecastMeshBuilderTest : Test
    {
        TileBounds mBounds;
        const Version mVersion{ 0, 0 };
        const std::shared_ptr<const Resource::PhysicsShape> mSource{ nullptr };
        const ObjectTransform mObjectTransform{ ESM::Position{ { 0, 0, 0 }, { 0, 0, 0 } }, 0.0f };

        DetourNavigatorRecastMeshBuilderTest()
        {
            mBounds.mMin = osg::Vec2f(-std::numeric_limits<float>::max() * std::numeric_limits<float>::epsilon(),
                -std::numeric_limits<float>::max() * std::numeric_limits<float>::epsilon());
            mBounds.mMax = osg::Vec2f(std::numeric_limits<float>::max() * std::numeric_limits<float>::epsilon(),
                std::numeric_limits<float>::max() * std::numeric_limits<float>::epsilon());
        }
    };

    TEST_F(DetourNavigatorRecastMeshBuilderTest, create_for_empty_should_return_empty)
    {
        RecastMeshBuilder builder(mBounds);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_EQ(recastMesh->getMesh().getVertices(), std::vector<float>());
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>());
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>());
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_bhv_triangle_mesh_shape)
    {
        JPH::MeshShapeSettings settings;
        settings.SetEmbedded();
        settings.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settings.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settings.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settings.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        const auto shape = settings.Create().Get();

        RecastMeshBuilder builder(mBounds);
        builder.addObject(static_cast<const JPH::Shape&>(*shape), osg::Matrixd::identity(), AreaType_ground, mSource,
            mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                -1, -1, 0, // vertex 0
                -1, 1, 0, // vertex 1
                1, -1, 0, // vertex 2
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 2, 1, 0 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_ground }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_transformed_bhv_triangle_mesh_shape)
    {
        JPH::MeshShapeSettings settings;
        settings.SetEmbedded();
        settings.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settings.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settings.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settings.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        const auto shape = settings.Create().Get();

        osg::Matrixd transform
            = osg::Matrixd::scale(osg::Vec3f(1, 2, 3)) * osg::Matrixd::translate(osg::Vec3f(1, 2, 3));

        RecastMeshBuilder builder(mBounds);
        builder.addObject(
            static_cast<const JPH::Shape&>(*shape), transform, AreaType_ground, mSource, mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                0, 0, 3, // vertex 0
                0, 4, 3, // vertex 1
                2, 0, 3, // vertex 2
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 2, 1, 0 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_ground }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, off_center_hull_uses_model_origin_for_tile_and_vertices)
    {
        JPH::ConvexHullShapeSettings settings;
        settings.mPoints = { JPH::Vec3(40, 60, 10), JPH::Vec3(44, 60, 10), JPH::Vec3(40, 64, 10),
            JPH::Vec3(40, 60, 18) };
        const auto hull = settings.Create();
        ASSERT_FALSE(hull.HasError());
        const osg::Matrixd transform = osg::Matrixd::scale(2, 3, 1) * osg::Matrixd::translate(1000, -50, 1);
        mBounds.mMin = osg::Vec2f(1079, 129);
        mBounds.mMax = osg::Vec2f(1089, 143);

        RecastMeshBuilder builder(mBounds);
        builder.addObject(*hull.Get(), transform, AreaType_ground, mSource, mObjectTransform);
        const auto mesh = std::move(builder).create(mVersion);
        EXPECT_EQ(mesh->getMesh().getVertices(),
            std::vector<float>({ 1080, 130, 11, 1080, 130, 19, 1080, 142, 11, 1088, 130, 11 }));
        EXPECT_EQ(mesh->getMesh().getIndices().size(), 12u);
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, center_of_mass_decorator_does_not_move_compound_geometry)
    {
        JPH::MutableCompoundShapeSettings settings;
        settings.AddShape(JPH::Vec3(20, 50, 11), JPH::Quat::sIdentity(),
            new JPH::OffsetCenterOfMassShape(new JPH::BoxShape(JPH::Vec3(1, 2, 3)), JPH::Vec3(4, -2, 1)));
        const auto compound = settings.Create();
        ASSERT_FALSE(compound.HasError());
        RecastMeshBuilder builder(mBounds);
        builder.addObject(*compound.Get(), osg::Matrixd::identity(), AreaType_ground, mSource, mObjectTransform);
        const auto mesh = std::move(builder).create(mVersion);
        EXPECT_EQ(mesh->getMesh().getVertices(),
            std::vector<float>({ 19, 48, 8, 19, 48, 14, 19, 52, 8, 19, 52, 14,
                21, 48, 8, 21, 48, 14, 21, 52, 8, 21, 52, 14 }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, clipped_land_preserves_cell_diagonals_and_winding)
    {
        Heightfield tile{};
        tile.mCellPosition = osg::Vec2i(-1, 2);
        tile.mCellSize = 128;
        tile.mOriginalSize = 5;
        tile.mMinX = 1;
        tile.mMinY = 2;
        tile.mLength = 2;
        tile.mHeights = { 1, 2, 3, 4, 5, 6 };
        const Mesh mesh = makeMesh(tile);
        EXPECT_THAT(mesh.getVertices(), testing::ElementsAre(
            -96, 320, 1, -64, 320, 2, -32, 320, 3, -96, 352, 4, -64, 352, 5, -32, 352, 6));
        EXPECT_THAT(mesh.getIndices(), testing::ElementsAre(0, 3, 1, 1, 3, 4, 1, 5, 2, 1, 4, 5));
        EXPECT_EQ(mesh.getAreaTypes(), std::vector<AreaType>(4, AreaType_ground));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_heightfield_terrain_shape)
    {
        // NOTE: this is the smallest Jolt heightfield we can create
        const std::array<float, 16> heightfieldData{ { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 } };

        JPH::Vec3 terrainOffset(-1.5f, 0.0f, -1.5f);
        JPH::Vec3 terrainScale = JPH::Vec3::sReplicate(1.0f);
        JPH::HeightFieldShapeSettings shapeSettings(heightfieldData.data(), terrainOffset, terrainScale, 4);
        shapeSettings.mBlockSize = 2;

        auto createdRes = shapeSettings.Create();
        EXPECT_FALSE(createdRes.HasError());
        JPH::ShapeRefC shape = createdRes.Get();

        RecastMeshBuilder builder(mBounds);
        builder.addObject(static_cast<const JPH::Shape&>(*shape), osg::Matrixd::identity(), AreaType_ground, mSource,
            mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);

        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                -1.5, 0.0, -1.5, // vertex 0
                -1.5, 0.0, -0.5, // vertex 1
                -1.5, 0.0, 0.5, // vertex 2
                -1.5, 0.0, 1.5, // vertex 3
                -0.5, 0.0, -1.5, // vertex 4
                -0.5, 0.0, -0.5, // vertex 5
                -0.5, 0.0, 0.5, // vertex 6
                -0.5, 0.0, 1.5, // vertex 7
                0.5, 0.0, -1.5, // vertex 8
                0.5, 0.0, -0.5, // vertex 9
                0.5, 0.0, 0.5, // vertex 10
                0.5, 0.0, 1.5, // vertex 11
                1.5, 0.0, -1.5, // vertex 12
                1.5, 0.0, -0.5, // vertex 13
                1.5, 0.0, 0.5, // vertex 14
                1.5, 0.0, 1.5, // vertex 15
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(),
            std::vector<int>({ 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 4, 5, 9, 4, 9, 8, 5, 6, 10, 5, 10,
                9, 6, 7, 11, 6, 11, 10, 8, 9, 13, 8, 13, 12, 9, 10, 14, 9, 14, 13, 10, 11, 15, 10, 15, 14 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>(18, AreaType_ground));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, throwing_collector_releases_temporary_shape_references)
    {
        // Simulate a failed allocation while TriangleCollector appends to its vector.
        struct ThrowingCollector final : JPH::TransformedShapeCollector
        {
            void AddHit(const JPH::TransformedShape&) override { throw std::bad_alloc(); }
        } collector;

        const JPH::TransformedShape object(JPH::RVec3::sZero(), JPH::Quat::sIdentity(),
            new JPH::BoxShape(JPH::Vec3(1, 1, 2)), JPH::BodyID());
        const auto initialRefs = object.mShape->GetRefCount();
        EXPECT_THROW(object.CollectTransformedShapes(JPH::AABox::sBiggest(), collector), std::bad_alloc);
        EXPECT_EQ(object.mShape->GetRefCount(), initialRefs);
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_box_shape_should_produce_12_triangles)
    {
        JPH::BoxShape shape(JPH::Vec3(1, 1, 2));
        shape.SetEmbedded();

        RecastMeshBuilder builder(mBounds);
        builder.addObject(static_cast<const JPH::Shape&>(shape), osg::Matrixd::identity(), AreaType_ground, mSource,
            mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);

        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                -1, -1, -2, // vertex 0
                -1, -1, 2, // vertex 1
                -1, 1, -2, // vertex 2
                -1, 1, 2, // vertex 3
                1, -1, -2, // vertex 4
                1, -1, 2, // vertex 5
                1, 1, -2, // vertex 6
                1, 1, 2, // vertex 7
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(),
            std::vector<int>({
                0, 4, 2, // triangle 0
                1, 0, 2, // triangle 1
                1, 5, 0, // triangle 2
                3, 1, 2, // triangle 3
                4, 5, 7, // triangle 4
                4, 6, 2, // triangle 5
                5, 1, 3, // triangle 6
                5, 4, 0, // triangle 7
                6, 4, 7, // triangle 8
                6, 7, 2, // triangle 9
                7, 3, 2, // triangle 10
                7, 5, 3, // triangle 11
            }))
            << recastMesh->getMesh().getIndices();
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>(12, AreaType_ground));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_compound_shape)
    {
        JPH::BoxShape box(JPH::Vec3(1, 1, 2));
        box.SetEmbedded();

        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        JPH::MeshShapeSettings settingsTri2;
        settingsTri2.SetEmbedded();
        settingsTri2.mTriangleVertices.push_back(JPH::Float3(1, 1, 0));
        settingsTri2.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri2.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri2.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        const auto triangle1 = settingsTri1.Create().Get();
        const auto triangle2 = settingsTri2.Create().Get();

        JPH::StaticCompoundShapeSettings compoundSettings;
        compoundSettings.SetEmbedded();
        compoundSettings.AddShape(JPH::Vec3(0, 0, 0), JPH::Quat::sIdentity(), triangle1);
        compoundSettings.AddShape(JPH::Vec3(0, 0, 0), JPH::Quat::sIdentity(), &box);
        compoundSettings.AddShape(JPH::Vec3(0, 0, 0), JPH::Quat::sIdentity(), triangle2);
        const auto shape = compoundSettings.Create().Get();

        RecastMeshBuilder builder(mBounds);
        builder.addObject(static_cast<const JPH::Shape&>(*shape), osg::Matrixd::identity(), AreaType_ground, mSource,
            mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);

        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                -1, -1, -2, // vertex 0
                -1, -1, 0, // vertex 1
                -1, -1, 2, // vertex 2
                -1, 1, -2, // vertex 3
                -1, 1, 0, // vertex 4
                -1, 1, 2, // vertex 5
                1, -1, -2, // vertex 6
                1, -1, 0, // vertex 7
                1, -1, 2, // vertex 8
                1, 1, -2, // vertex 9
                1, 1, 0, // vertex 10
                1, 1, 2, // vertex 11
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(),
            std::vector<int>({
                0, 6, 3, // triangle 0
                2, 0, 3, // triangle 1
                2, 8, 0, // triangle 2
                5, 2, 3, // triangle 3
                6, 8, 11, // triangle 4
                6, 9, 3, // triangle 5
                7, 4, 1, // triangle 6
                7, 4, 10, // triangle 7
                8, 2, 5, // triangle 8
                8, 6, 0, // triangle 9
                9, 6, 11, // triangle 10
                9, 11, 3, // triangle 11
                11, 5, 3, // triangle 12
                11, 8, 5, // triangle 13
            }))
            << recastMesh->getMesh().getIndices();
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>(14, AreaType_ground));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_transformed_compound_shape)
    {
        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        const auto triangle1 = settingsTri1.Create().Get();

        JPH::StaticCompoundShapeSettings compoundSettings;
        compoundSettings.SetEmbedded();
        compoundSettings.AddShape(JPH::Vec3(0, 0, 0), JPH::Quat::sIdentity(), triangle1);
        const auto shape = compoundSettings.Create().Get();

        osg::Matrixd transform
            = osg::Matrixd::scale(osg::Vec3f(1, 2, 3)) * osg::Matrixd::translate(osg::Vec3f(1, 2, 3));
        RecastMeshBuilder builder(mBounds);
        builder.addObject(
            static_cast<const JPH::Shape&>(*shape), transform, AreaType_ground, mSource, mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                0, 0, 3, // vertex 0
                0, 4, 3, // vertex 1
                2, 0, 3, // vertex 2
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 2, 1, 0 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_ground }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_transformed_compound_shape_with_transformed_bhv_triangle_shape)
    {
        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        const auto triangle1 = settingsTri1.Create().Get();

        JPH::StaticCompoundShapeSettings compoundSettings;
        compoundSettings.SetEmbedded();
        compoundSettings.AddShape(
            JPH::Vec3(1, 2, 3), JPH::Quat::sIdentity(), new JPH::ScaledShape(triangle1, JPH::Vec3(1, 2, 3)));
        const auto shape = compoundSettings.Create().Get();

        osg::Matrixd transform
            = osg::Matrixd::scale(osg::Vec3f(1, 2, 3)) * osg::Matrixd::translate(osg::Vec3f(1, 2, 3));

        RecastMeshBuilder builder(mBounds);
        builder.addObject(
            static_cast<const JPH::Shape&>(*shape), transform, AreaType_ground, mSource, mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                1, 2, 12, // vertex 0
                1, 10, 12, // vertex 1
                3, 2, 12, // vertex 2
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 2, 1, 0 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_ground }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, without_bounds_add_bhv_triangle_shape_should_not_filter_by_bounds)
    {
        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-3, -3, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-3, -2, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-2, -3, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(3, 4, 5));

        const auto shape = settingsTri1.Create().Get();

        RecastMeshBuilder builder(mBounds);
        builder.addObject(static_cast<const JPH::Shape&>(*shape), osg::Matrixd::identity(), AreaType_ground, mSource,
            mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);

        // NOTE: jolt mesh shape triangle walk causes this inprecision
        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                -3, -3, 0, // vertex 0
                -3, -1.999999523162841796875, 0, // vertex 1
                -1.999999523162841796875, -3, 0, // vertex 2
                -0.99999904632568359375, -0.99999904632568359375, 0, // vertex 3
                -0.99999904632568359375, 1, 0, // vertex 4
                1, -0.99999904632568359375, 0, // vertex 5
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 2, 1, 0, 5, 4, 3 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>(2, AreaType_ground));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, with_bounds_add_bhv_triangle_shape_should_filter_by_bounds)
    {
        mBounds.mMin = osg::Vec2f(-3, -3);
        mBounds.mMax = osg::Vec2f(-2, -2);

        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-3, -3, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-3, -2, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-2, -3, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(3, 4, 5));

        const auto shape = settingsTri1.Create().Get();

        RecastMeshBuilder builder(mBounds);
        builder.addObject(static_cast<const JPH::Shape&>(*shape), osg::Matrixd::identity(), AreaType_ground, mSource,
            mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);

        // NOTE: jolt mesh shape triangle walk causes this inprecision
        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                -3, -3, 0, // vertex 0
                -3, -1.999999523162841796875, 0, // vertex 1
                -1.999999523162841796875, -3, 0, // vertex 2
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 2, 1, 0 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_ground }));
    }

    TEST_F(
        DetourNavigatorRecastMeshBuilderTest, with_bounds_add_rotated_by_x_bhv_triangle_shape_should_filter_by_bounds)
    {
        mBounds.mMin = osg::Vec2f(-5, -5);
        mBounds.mMax = osg::Vec2f(5, -2);

        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(0, -1, -1));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(0, -1, 1));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(0, 1, -1));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        settingsTri1.mTriangleVertices.push_back(JPH::Float3(0, -3, -3));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(0, -3, -2));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(0, -2, -3));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(3, 4, 5));

        const auto shape = settingsTri1.Create().Get();
        osg::Matrixd transform = osg::Matrixd::rotate(osg::Quat(static_cast<float>(-osg::PI_4), osg::Vec3f(1, 0, 0)));

        RecastMeshBuilder builder(mBounds);
        builder.addObject(
            static_cast<const JPH::Shape&>(*shape), transform, AreaType_ground, mSource, mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_THAT(recastMesh->getMesh().getVertices(),
            Pointwise(FloatNear(1e-5f),
                std::vector<float>({
                    0, -4.24264049530029296875f, 4.44089209850062616169452667236328125e-16f, // vertex 0
                    0, -3.535533905029296875f, -0.707106769084930419921875f, // vertex 1
                    0, -3.535533905029296875f, 0.707106769084930419921875f, // vertex 2
                })))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 1, 2, 0 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_ground }));
    }

    TEST_F(
        DetourNavigatorRecastMeshBuilderTest, with_bounds_add_rotated_by_y_bhv_triangle_shape_should_filter_by_bounds)
    {
        mBounds.mMin = osg::Vec2f(-5, -5);
        mBounds.mMax = osg::Vec2f(-3, 5);

        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 0, -1));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 0, 1));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, 0, -1));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-3, 0, -3));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-3, 0, -2));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-2, 0, -3));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(3, 4, 5));

        const auto shape = settingsTri1.Create().Get();
        osg::Matrixd transform = osg::Matrixd::rotate(osg::Quat(static_cast<float>(osg::PI_4), osg::Vec3f(0, 1, 0)));

        RecastMeshBuilder builder(mBounds);
        builder.addObject(
            static_cast<const JPH::Shape&>(*shape), transform, AreaType_ground, mSource, mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_THAT(recastMesh->getMesh().getVertices(),
            Pointwise(FloatNear(1e-5f),
                std::vector<float>({
                    -4.24264049530029296875f, 0, 4.44089209850062616169452667236328125e-16f, // vertex 0
                    -3.535533905029296875f, 0, -0.707106769084930419921875f, // vertex 1
                    -3.535533905029296875f, 0, 0.707106769084930419921875f, // vertex 2
                })))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 1, 2, 0 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_ground }));
    }

    TEST_F(
        DetourNavigatorRecastMeshBuilderTest, with_bounds_add_rotated_by_z_bhv_triangle_shape_should_filter_by_bounds)
    {
        mBounds.mMin = osg::Vec2f(-5, -5);
        mBounds.mMax = osg::Vec2f(-1, -1);

        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-3, -3, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-3, -2, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-2, -3, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(3, 4, 5));

        const auto shape = settingsTri1.Create().Get();
        osg::Matrixd transform = osg::Matrixd::rotate(osg::Quat(static_cast<float>(osg::PI_4), osg::Vec3f(0, 0, 1)));

        RecastMeshBuilder builder(mBounds);
        builder.addObject(
            static_cast<const JPH::Shape&>(*shape), transform, AreaType_ground, mSource, mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_THAT(recastMesh->getMesh().getVertices(),
            Pointwise(FloatNear(1e-5f),
                std::vector<float>({
                    -1.41421353816986083984375f, -1.1102230246251565404236316680908203125e-16f, 0, // vertex 0
                    1.1102230246251565404236316680908203125e-16f, -1.41421353816986083984375f, 0, // vertex 1
                    1.41421353816986083984375f, 1.1102230246251565404236316680908203125e-16f, 0, // vertex 2
                })))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 2, 0, 1 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_ground }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, flags_values_should_be_corresponding_to_added_objects)
    {
        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        JPH::MeshShapeSettings settingsTri2;
        settingsTri2.mTriangleVertices.push_back(JPH::Float3(-3, -3, 0));
        settingsTri2.mTriangleVertices.push_back(JPH::Float3(-3, -2, 0));
        settingsTri2.mTriangleVertices.push_back(JPH::Float3(-2, -3, 0));
        settingsTri2.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        const auto shape1 = settingsTri1.Create().Get();
        const auto shape2 = settingsTri2.Create().Get();

        RecastMeshBuilder builder(mBounds);
        builder.addObject(static_cast<const JPH::Shape&>(*shape1), osg::Matrixd::identity(), AreaType_ground, mSource,
            mObjectTransform);
        builder.addObject(static_cast<const JPH::Shape&>(*shape2), osg::Matrixd::identity(), AreaType_null, mSource,
            mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                -3, -3, 0, // vertex 0
                -3, -2, 0, // vertex 1
                -2, -3, 0, // vertex 2
                -1, -1, 0, // vertex 3
                -1, 1, 0, // vertex 4
                1, -1, 0, // vertex 5
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 2, 1, 0, 5, 4, 3 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_null, AreaType_ground }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_water_then_get_water_should_return_it)
    {
        RecastMeshBuilder builder(mBounds);
        builder.addWater(osg::Vec2i(1, 2), Water{ 1000, 300.0f });
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_EQ(
            recastMesh->getWater(), std::vector<CellWater>({ CellWater{ osg::Vec2i(1, 2), Water{ 1000, 300.0f } } }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_bhv_triangle_mesh_shape_with_duplicated_vertices)
    {
        JPH::MeshShapeSettings settingsTri1;
        settingsTri1.SetEmbedded();
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, -1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(0, 1, 2));

        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(-1, 1, 0));
        settingsTri1.mTriangleVertices.push_back(JPH::Float3(1, -1, 0));
        settingsTri1.mIndexedTriangles.push_back(JPH::IndexedTriangle(3, 4, 5));

        const auto shape = settingsTri1.Create().Get();

        RecastMeshBuilder builder(mBounds);
        builder.addObject(static_cast<const JPH::Shape&>(*shape), osg::Matrixd::identity(), AreaType_ground, mSource,
            mObjectTransform);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_EQ(recastMesh->getMesh().getVertices(),
            std::vector<float>({
                -1, -1, 0, // vertex 0
                -1, 1, 0, // vertex 1
                1, -1, 0, // vertex 2
                1, 1, 0, // vertex 3
            }))
            << recastMesh->getMesh().getVertices();
        EXPECT_EQ(recastMesh->getMesh().getIndices(), std::vector<int>({ 2, 1, 0, 2, 1, 3 }));
        EXPECT_EQ(recastMesh->getMesh().getAreaTypes(), std::vector<AreaType>({ AreaType_ground, AreaType_ground }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_flat_heightfield_should_add_intersection)
    {
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 1000;
        const float height = 10;
        mBounds.mMin = osg::Vec2f(100, 100);
        RecastMeshBuilder builder(mBounds);
        builder.addHeightfield(cellPosition, cellSize, height);
        const auto recastMesh = std::move(builder).create(mVersion);
        EXPECT_EQ(recastMesh->getFlatHeightfields(),
            std::vector<FlatHeightfield>({
                FlatHeightfield{ cellPosition, cellSize, height },
            }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_heightfield_inside_tile)
    {
        constexpr std::size_t size = 3;
        constexpr std::array<float, size * size> heights{ {
            0, 1, 2, // row 0
            3, 4, 5, // row 1
            6, 7, 8, // row 2
        } };
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 1000;
        const float minHeight = 0;
        const float maxHeight = 8;
        RecastMeshBuilder builder(mBounds);
        builder.addHeightfield(cellPosition, cellSize, heights.data(), size, minHeight, maxHeight);
        const auto recastMesh = std::move(builder).create(mVersion);
        Heightfield expected;
        expected.mCellPosition = cellPosition;
        expected.mCellSize = cellSize;
        expected.mLength = size;
        expected.mMinHeight = minHeight;
        expected.mMaxHeight = maxHeight;
        expected.mHeights.assign(heights.begin(), heights.end());
        expected.mOriginalSize = 3;
        expected.mMinX = 0;
        expected.mMinY = 0;
        EXPECT_EQ(recastMesh->getHeightfields(), std::vector<Heightfield>({ expected }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_heightfield_to_shifted_cell_inside_tile)
    {
        constexpr std::size_t size = 3;
        constexpr std::array<float, size * size> heights{ {
            0, 1, 2, // row 0
            3, 4, 5, // row 1
            6, 7, 8, // row 2
        } };
        const osg::Vec2i cellPosition(1, 2);
        const int cellSize = 1000;
        const float minHeight = 0;
        const float maxHeight = 8;
        RecastMeshBuilder builder(maxCellTileBounds(cellPosition, cellSize));
        builder.addHeightfield(cellPosition, cellSize, heights.data(), size, minHeight, maxHeight);
        const auto recastMesh = std::move(builder).create(mVersion);
        Heightfield expected;
        expected.mCellPosition = cellPosition;
        expected.mCellSize = cellSize;
        expected.mLength = size;
        expected.mMinHeight = minHeight;
        expected.mMaxHeight = maxHeight;
        expected.mHeights.assign(heights.begin(), heights.end());
        expected.mOriginalSize = 3;
        expected.mMinX = 0;
        expected.mMinY = 0;
        EXPECT_EQ(recastMesh->getHeightfields(), std::vector<Heightfield>({ expected }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, add_heightfield_should_add_intersection)
    {
        constexpr std::size_t size = 3;
        constexpr std::array<float, 3 * 3> heights{ {
            0, 1, 2, // row 0
            3, 4, 5, // row 1
            6, 7, 8, // row 2
        } };
        const osg::Vec2i cellPosition(0, 0);
        const int cellSize = 1000;
        const float minHeight = 0;
        const float maxHeight = 8;
        mBounds.mMin = osg::Vec2f(750, 750);
        RecastMeshBuilder builder(mBounds);
        builder.addHeightfield(cellPosition, cellSize, heights.data(), size, minHeight, maxHeight);
        const auto recastMesh = std::move(builder).create(mVersion);
        Heightfield expected;
        expected.mCellPosition = cellPosition;
        expected.mCellSize = cellSize;
        expected.mLength = 2;
        expected.mMinHeight = 0;
        expected.mMaxHeight = 8;
        expected.mHeights = {
            4, 5, // row 0
            7, 8, // row 1
        };
        expected.mOriginalSize = 3;
        expected.mMinX = 1;
        expected.mMinY = 1;
        EXPECT_EQ(recastMesh->getHeightfields(), std::vector<Heightfield>({ expected }));
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, prepare_navmesh_water_at_issue_8281_coordinates)
    {
        const Settings settings = Tests::makeSettings();
        const AgentBounds agentBounds{ CollisionShapeType::Aabb, { 29.0f, 29.0f, 66.0f } };
        const ESM::RefId worldspace = ESM::RefId::stringRefId("sys::default");
        // Tile (-52, -52) spans navmesh X/Z around -668.8..-652.8 (exact #8281 crash neighborhood at -657.2)
        // inside exterior cell (-5, -5).
        const TilePosition tilePosition(-52, -52);
        const TileBounds realTileBounds = makeRealTileBoundsWithBorder(settings.mRecast, tilePosition);

        RecastMeshBuilder builder(realTileBounds);
        builder.addWater(osg::Vec2i(-5, -5), Water{ ESM::Land::REAL_SIZE, 0.0f });
        const auto recastMesh = std::move(builder).create(mVersion);

        const auto prepared
            = prepareNavMeshTileData(*recastMesh, worldspace, tilePosition, agentBounds, settings.mRecast);
        ASSERT_NE(prepared, nullptr);
        ASSERT_GT(prepared->mPolyMesh.npolys, 0);
        for (int i = 0; i < prepared->mPolyMesh.npolys; ++i)
        {
            EXPECT_EQ(prepared->mPolyMesh.areas[i], AreaType_water);
            EXPECT_EQ(prepared->mPolyMesh.flags[i], Flag_swim);
        }

        const NavMeshData tileData = makeNavMeshTileData(*prepared, {}, agentBounds, tilePosition, settings.mRecast);
        EXPECT_NE(tileData.mValue, nullptr);
        EXPECT_GT(tileData.mSize, 0);
    }

    TEST_F(DetourNavigatorRecastMeshBuilderTest, prepare_navmesh_water_and_flat_heightfield_at_extreme_coordinates)
    {
        const Settings settings = Tests::makeSettings();
        const AgentBounds agentBounds{ CollisionShapeType::Aabb, { 29.0f, 29.0f, 66.0f } };
        const ESM::RefId worldspace = ESM::RefId::stringRefId("sys::default");

        // Large world coordinates near tile boundaries (navmesh coords ~ +/- 1.28e6, well within 2^22).
        const TilePosition waterTile(100000, -100000);
        const TileBounds waterTileBounds = makeRealTileBoundsWithBorder(settings.mRecast, waterTile);
        const osg::Vec2i waterCell(
            static_cast<int>(std::floor(waterTileBounds.mMin.x() / ESM::Land::REAL_SIZE)),
            static_cast<int>(std::floor(waterTileBounds.mMin.y() / ESM::Land::REAL_SIZE)));

        RecastMeshBuilder waterBuilder(waterTileBounds);
        for (int dx = 0; dx <= 1; ++dx)
            for (int dy = 0; dy <= 1; ++dy)
                waterBuilder.addWater(waterCell + osg::Vec2i(dx, dy), Water{ ESM::Land::REAL_SIZE, -12.5f });
        const auto waterMesh = std::move(waterBuilder).create(mVersion);

        const auto preparedWater
            = prepareNavMeshTileData(*waterMesh, worldspace, waterTile, agentBounds, settings.mRecast);
        ASSERT_NE(preparedWater, nullptr);
        ASSERT_GT(preparedWater->mPolyMesh.npolys, 0);
        for (int i = 0; i < preparedWater->mPolyMesh.npolys; ++i)
        {
            EXPECT_EQ(preparedWater->mPolyMesh.areas[i], AreaType_water);
            EXPECT_EQ(preparedWater->mPolyMesh.flags[i], Flag_swim);
        }

        // Flat heightfield rasterization through the same Rectangle fast path.
        const TilePosition flatTile(-50000, 50000);
        const TileBounds flatTileBounds = makeRealTileBoundsWithBorder(settings.mRecast, flatTile);
        const osg::Vec2i flatCell(
            static_cast<int>(std::floor(flatTileBounds.mMin.x() / ESM::Land::REAL_SIZE)),
            static_cast<int>(std::floor(flatTileBounds.mMin.y() / ESM::Land::REAL_SIZE)));

        RecastMeshBuilder flatBuilder(flatTileBounds);
        for (int dx = 0; dx <= 1; ++dx)
            for (int dy = 0; dy <= 1; ++dy)
                flatBuilder.addHeightfield(flatCell + osg::Vec2i(dx, dy), ESM::Land::REAL_SIZE, 256.0f);
        const auto flatMesh = std::move(flatBuilder).create(mVersion);

        const auto preparedFlat
            = prepareNavMeshTileData(*flatMesh, worldspace, flatTile, agentBounds, settings.mRecast);
        ASSERT_NE(preparedFlat, nullptr);
        ASSERT_GT(preparedFlat->mPolyMesh.npolys, 0);
        for (int i = 0; i < preparedFlat->mPolyMesh.npolys; ++i)
        {
            EXPECT_EQ(preparedFlat->mPolyMesh.areas[i], AreaType_ground);
            EXPECT_EQ(preparedFlat->mPolyMesh.flags[i], Flag_walk);
        }
    }
}
