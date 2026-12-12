
#include <components/detournavigator/recastmeshobject.hpp>
#include <components/misc/convert.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>

#include <gtest/gtest.h>

namespace
{
    using namespace testing;
    using namespace DetourNavigator;
    using Change = RecastMeshObject::Change;

    struct DetourNavigatorRecastMeshObjectTest : Test
    {
        JPH::BoxShape* mBoxShapeImpl;
        JPH::MutableCompoundShape* mCompoundShapeImpl;
        JPH::MutableCompoundShapeSettings mCompoundShapeSettings;

        std::unique_ptr<CollisionShape> mBoxShape;
        std::unique_ptr<CollisionShape> mCompoundShape;
        const ObjectTransform mObjectTransform{ ESM::Position{ { 1, 2, 3 }, { 1, 2, 3 } }, 0.5f };

        osg::Matrixd mTransform{ Misc::Convert::makeOSGTransform(mObjectTransform.mPosition) };

        DetourNavigatorRecastMeshObjectTest()
        {
            mBoxShapeImpl = new JPH::BoxShape(JPH::Vec3(1, 2, 3));
            mCompoundShapeSettings.AddShape(Misc::Convert::toJolt<JPH::Vec3>(mTransform.getTrans()),
                Misc::Convert::toJolt(mTransform.getRotate()), mBoxShapeImpl);

            auto createdRes = mCompoundShapeSettings.Create();
            EXPECT_FALSE(createdRes.HasError());
            JPH::Ref<JPH::Shape> shape = createdRes.Get();
            mCompoundShapeImpl = static_cast<JPH::MutableCompoundShape*>(shape.GetPtr());
            mCompoundShape = std::make_unique<CollisionShape>(nullptr, *mCompoundShapeImpl, mObjectTransform);
            mBoxShape = std::make_unique<CollisionShape>(nullptr, *mBoxShapeImpl, mObjectTransform);
        }
    };

    TEST_F(DetourNavigatorRecastMeshObjectTest, constructed_object_should_have_shape_and_transform)
    {
        const RecastMeshObject object(*mBoxShape, mTransform, AreaType_ground);
        EXPECT_EQ(std::addressof(object.getShape()), std::addressof(*const_cast<const JPH::BoxShape*>(mBoxShapeImpl)));
        EXPECT_EQ(object.getTransform(), mTransform);
    }

    TEST_F(DetourNavigatorRecastMeshObjectTest, update_with_same_transform_for_not_compound_shape_should_report_no_change)
    {
        RecastMeshObject object(*mBoxShape, mTransform, AreaType_ground);
        EXPECT_EQ(object.update(mTransform, AreaType_ground), Change::None);
    }

    TEST_F(DetourNavigatorRecastMeshObjectTest, update_with_different_transform_should_report_change)
    {
        RecastMeshObject object(*mBoxShape, mTransform, AreaType_ground);
        EXPECT_EQ(object.update(osg::Matrixd::identity(), AreaType_ground), Change::Transform);
    }

    TEST_F(DetourNavigatorRecastMeshObjectTest, update_with_different_flags_should_report_change)
    {
        RecastMeshObject object(*mBoxShape, mTransform, AreaType_ground);
        EXPECT_EQ(object.update(mTransform, AreaType_null), Change::Geometry);
    }

    TEST_F(DetourNavigatorRecastMeshObjectTest,
        update_for_compound_shape_with_same_transform_and_not_changed_child_transform_should_report_no_change)
    {
        RecastMeshObject object(*mCompoundShape, mTransform, AreaType_ground);
        EXPECT_EQ(object.update(mTransform, AreaType_ground), Change::None);
    }

    TEST_F(DetourNavigatorRecastMeshObjectTest,
        update_for_compound_shape_with_same_transform_and_changed_child_transform_should_report_change)
    {
        osg::Matrixd idTransform = osg::Matrixd::identity();
        RecastMeshObject object(*mCompoundShape, mTransform, AreaType_ground);
        mCompoundShapeImpl->ModifyShape(0, Misc::Convert::toJolt<JPH::Vec3>(idTransform.getTrans()),
            Misc::Convert::toJolt(idTransform.getRotate()));
        EXPECT_EQ(object.update(mTransform, AreaType_ground), Change::Transform);
    }

    TEST_F(DetourNavigatorRecastMeshObjectTest, repeated_update_for_compound_shape_without_changes_should_report_no_change)
    {
        osg::Matrixd idTransform = osg::Matrixd::identity();
        RecastMeshObject object(*mCompoundShape, mTransform, AreaType_ground);
        mCompoundShapeImpl->ModifyShape(0, Misc::Convert::toJolt<JPH::Vec3>(idTransform.getTrans()),
            Misc::Convert::toJolt(idTransform.getRotate()));
        object.update(mTransform, AreaType_ground);
        EXPECT_EQ(object.update(mTransform, AreaType_ground), Change::None);
    }

    TEST_F(DetourNavigatorRecastMeshObjectTest, collision_switch_keeps_in_flight_mesh_builds_stable)
    {
        RecastMeshObject object(*mCompoundShape, mTransform, AreaType_ground);
        const JPH::ShapeRefC previous = &object.getShape();
        const auto position = Misc::Convert::toJolt<JPH::Vec3>(mTransform.getTrans());
        const auto rotation = Misc::Convert::toJolt(mTransform.getRotate());
        mCompoundShapeImpl->ModifyShape(0, position, rotation, new JPH::EmptyShape());
        EXPECT_EQ(object.update(mTransform, AreaType_ground), Change::Geometry);
        EXPECT_EQ(object.update(mTransform, AreaType_ground), Change::None);

        const auto childType = [](const JPH::Shape& shape) {
            return static_cast<const JPH::CompoundShape&>(shape).GetSubShape(0).mShape->GetSubType();
        };
        EXPECT_EQ(childType(*previous), JPH::EShapeSubType::Box);
        EXPECT_EQ(childType(object.getShape()), JPH::EShapeSubType::Empty);

        const JPH::ShapeRefC disabled = &object.getShape();
        mCompoundShapeImpl->ModifyShape(0, position, rotation, mBoxShapeImpl);
        EXPECT_EQ(object.update(mTransform, AreaType_ground), Change::Geometry);
        EXPECT_EQ(object.update(mTransform, AreaType_ground), Change::None);
        EXPECT_EQ(childType(*disabled), JPH::EShapeSubType::Empty);
        EXPECT_EQ(childType(object.getShape()), JPH::EShapeSubType::Box);
    }

    TEST_F(DetourNavigatorRecastMeshObjectTest, update_for_changed_local_scaling_should_report_change)
    {
        RecastMeshObject object(*mBoxShape, mTransform, AreaType_ground);
        const auto scaled = osg::Matrixd::scale(2, 2, 2) * mTransform;
        EXPECT_EQ(object.update(scaled, AreaType_ground), Change::Transform);
        EXPECT_EQ(object.update(scaled, AreaType_ground), Change::None);
    }
}
