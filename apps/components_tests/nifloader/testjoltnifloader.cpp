#include "../nif/node.hpp"

#include <components/misc/convert.hpp>
#include <components/nif/data.hpp>
#include <components/nif/extra.hpp>
#include <components/nif/node.hpp>
#include <components/nifjolt/joltnifloader.hpp>

#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>

namespace
{
    using namespace testing;
    using namespace Nif::Testing;
    using NifJolt::JoltNifLoader;

    constexpr VFS::Path::NormalizedView testNif("test.nif");
    constexpr VFS::Path::NormalizedView xtestNif("xtest.nif");

    void copy(const JPH::Mat44& src, Nif::NiTransform& dst)
    {
        dst.mTranslation = Misc::Convert::toOsg(src.GetTranslation());
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column)
                dst.mRotation.mValues[row][column] = src(row, column);
    }

    using Triangle = std::array<JPH::Vec3, 3>;
    using Triangles = std::vector<Triangle>;

    Triangles getTriangles(const JPH::Shape* shape)
    {
        Triangles result;
        if (!shape)
            return result;
        JPH::TransformedShape root(JPH::RVec3(shape->GetCenterOfMass()), JPH::Quat::sIdentity(), shape, {});
        JPH::AllHitCollisionCollector<JPH::TransformedShapeCollector> leaves;
        const auto bounds = JPH::AABox::sBiggest();
        root.CollectTransformedShapes(bounds, leaves);
        for (const auto& leaf : leaves.mHits)
        {
            JPH::Shape::GetTrianglesContext context;
            leaf.GetTrianglesStart(context, bounds, JPH::RVec3::sZero());
            JPH::Float3 vertices[3 * 32];
            while (const int count = leaf.GetTrianglesNext(context, 32, vertices))
                for (int i = 0; i < count * 3; i += 3)
                    result.push_back({ JPH::Vec3(vertices[i]), JPH::Vec3(vertices[i+1]), JPH::Vec3(vertices[i+2]) });
        }
        return result;
    }

    struct ExpectedShape
    {
        Triangles mCollisionShape;
        Triangles mAvoidCollisionShape;
        Resource::CollisionBox mCollisionBox;
        std::map<int, int> mAnimatedShapes;
        Resource::VisualCollisionType mVisualCollisionType = Resource::VisualCollisionType::None;
    };

    // The Jolt BVH may reorder triangles or rotate their indices. Check the
    // resulting vertex positions and winding in model space, including scales.
    void checkTriangles(const JPH::Shape* actual, const Triangles& expected)
    {
        ASSERT_EQ(actual == nullptr, expected.empty());
        auto triangles = getTriangles(actual);
        ASSERT_EQ(triangles.size(), expected.size());
        for (const auto& triangle : expected)
        {
            const auto match = std::find_if(triangles.begin(), triangles.end(), [&](const Triangle& candidate) {
                for (int i = 0; i < 3; ++i)
                    if (candidate[i].IsClose(triangle[0], 1e-8f)
                        && candidate[(i + 1) % 3].IsClose(triangle[1], 1e-8f)
                        && candidate[(i + 2) % 3].IsClose(triangle[2], 1e-8f))
                        return true;
                return false;
            });
            ASSERT_NE(match, triangles.end());
            triangles.erase(match);
        }
    }

    void checkShape(const Resource::PhysicsShape& actual, const ExpectedShape& expected)
    {
        EXPECT_EQ(actual.mVisualCollisionType, expected.mVisualCollisionType);
        EXPECT_EQ(actual.mCollisionBox.mCenter, expected.mCollisionBox.mCenter);
        EXPECT_EQ(actual.mCollisionBox.mExtents, expected.mCollisionBox.mExtents);
        EXPECT_EQ(actual.mAnimatedShapes, expected.mAnimatedShapes);
        checkTriangles(actual.mCollisionShape, expected.mCollisionShape);
        checkTriangles(actual.mAvoidCollisionShape, expected.mAvoidCollisionShape);
    }

    Triangle triangleAt(float z, const JPH::Mat44& transform = JPH::Mat44::sIdentity(), float scale = 1.f)
    {
        return { transform * (JPH::Vec3(0, 0, z) * scale), transform * (JPH::Vec3(1, 0, z) * scale),
            transform * (JPH::Vec3(1, 1, z) * scale) };
    }

    struct TestJoltNifLoader : Test
    {
        JoltNifLoader mLoader;
        Nif::NiAVObject mNode;
        Nif::NiAVObject mNode2;
        Nif::NiNode mNiNode;
        Nif::NiNode mNiNode2;
        Nif::NiNode mNiNode3;
        Nif::NiTriShapeData mNiTriShapeData;
        Nif::NiTriShape mNiTriShape;
        Nif::NiTriShapeData mNiTriShapeData2;
        Nif::NiTriShape mNiTriShape2;
        Nif::NiTriStripsData mNiTriStripsData;
        Nif::NiTriStrips mNiTriStrips;
        Nif::NiSkinInstance mNiSkinInstance;
        Nif::NiStringExtraData mNiStringExtraData;
        Nif::NiStringExtraData mNiStringExtraData2;
        Nif::NiIntegerExtraData mNiIntegerExtraData;
        Nif::NiTimeController mController;
        const JPH::Mat44 mTransform = JPH::Mat44::sRotationTranslation(JPH::Quat::sRotation(JPH::Vec3::sAxisX(), .5f), JPH::Vec3(1, 2, 3));
        const JPH::Mat44 mTransformScale2 = JPH::Mat44::sRotationTranslation(JPH::Quat::sRotation(JPH::Vec3::sAxisX(), .5f), JPH::Vec3(2, 4, 6));
        const JPH::Mat44 mTransformScale3 = JPH::Mat44::sRotationTranslation(JPH::Quat::sRotation(JPH::Vec3::sAxisX(), .5f), JPH::Vec3(3, 6, 9));
        const JPH::Mat44 mTransformScale4 = JPH::Mat44::sRotationTranslation(JPH::Quat::sRotation(JPH::Vec3::sAxisX(), .5f), JPH::Vec3(4, 8, 12));
        const std::string mHash = "hash";

        TestJoltNifLoader()
        {
            init(mNode);
            init(mNode2);
            init(mNiNode);
            init(mNiNode2);
            init(mNiNode3);
            init(mNiTriShape);
            init(mNiTriShape2);
            init(mNiTriStrips);
            init(mNiSkinInstance);
            init(mNiStringExtraData);
            init(mNiStringExtraData2);
            init(mController);

            mNiTriShapeData.mRecordType = Nif::RC_NiTriShapeData;
            mNiTriShapeData.mVertices = { osg::Vec3f(0, 0, 0), osg::Vec3f(1, 0, 0), osg::Vec3f(1, 1, 0) };
            mNiTriShapeData.mNumTriangles = 1;
            mNiTriShapeData.mTriangles = { 0, 1, 2 };
            mNiTriShape.mData = Nif::NiGeometryDataPtr(&mNiTriShapeData);

            mNiTriShapeData2.mRecordType = Nif::RC_NiTriShapeData;
            mNiTriShapeData2.mVertices = { osg::Vec3f(0, 0, 1), osg::Vec3f(1, 0, 1), osg::Vec3f(1, 1, 1) };
            mNiTriShapeData2.mNumTriangles = 1;
            mNiTriShapeData2.mTriangles = { 0, 1, 2 };
            mNiTriShape2.mData = Nif::NiGeometryDataPtr(&mNiTriShapeData2);

            mNiTriStripsData.mRecordType = Nif::RC_NiTriStripsData;
            mNiTriStripsData.mVertices
                = { osg::Vec3f(0, 0, 0), osg::Vec3f(1, 0, 0), osg::Vec3f(1, 1, 0), osg::Vec3f(0, 1, 0) };
            mNiTriStripsData.mNumTriangles = 2;
            mNiTriStripsData.mStrips = { { 0, 1, 2, 3 } };
            mNiTriStrips.mData = Nif::NiGeometryDataPtr(&mNiTriStripsData);
        }
    };

    TEST_F(TestJoltNifLoader, StaticStepsRetainTheWalkingRampAndBuildASeparateRigidSurface)
    {
        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        mNiNode2.mRecordType = Nif::RC_RootCollisionNode;
        mNiNode2.mParents.push_back(&mNiNode);
        mNiTriShape.mParents.push_back(&mNiNode2);
        mNiTriShape2.mParents.push_back(&mNiNode);
        mNiNode.mChildren = { Nif::NiAVObjectPtr(&mNiNode2), Nif::NiAVObjectPtr(&mNiTriShape2) };
        mNiNode2.mChildren = { Nif::NiAVObjectPtr(&mNiTriShape) };
        mNiTriShapeData.mVertices = { {0, 0, 0}, {100, 0, 0}, {100, 80, 20}, {0, 80, 20} };
        mNiTriShapeData.mNumTriangles = 2;
        mNiTriShapeData.mTriangles = { 0, 1, 2, 0, 2, 3 };
        mNiTriShapeData2.mVertices = { {0, 0, 0}, {100, 0, 0}, {100, 40, 0}, {0, 40, 0},
            {0, 40, 20}, {100, 40, 20}, {100, 80, 20}, {0, 80, 20} };
        mNiTriShapeData2.mNumTriangles = 6;
        mNiTriShapeData2.mTriangles = { 0, 1, 2, 0, 2, 3, 3, 2, 5, 3, 5, 4, 4, 5, 6, 4, 6, 7 };
        const auto shape = mLoader.load(file);
        ASSERT_NE(shape->mCollisionShape, nullptr);
        ASSERT_NE(shape->mRigidSurface, nullptr);
        EXPECT_EQ(getTriangles(shape->mCollisionShape).size(), 2u);
        EXPECT_EQ(getTriangles(shape->mRigidSurface).size(), 12u);
        const Resource::PhysicsShapeInstance instance(shape);
        EXPECT_EQ(instance.mRigidSurface.GetPtr(), shape->mRigidSurface.GetPtr());

        // Never replace a hand-authored collision with a hidden mesh or
        // small unrelated decoration. The loader is deliberately reused.
        mNiTriShape2.mFlags = Nif::NiAVObject::Flag_Hidden;
        EXPECT_EQ(mLoader.load(file)->mRigidSurface, nullptr);
        mNiTriShape2.mFlags = 0;
        mNiTriShape2.mTransform.mTranslation = osg::Vec3f(300, 0, 0);
        EXPECT_EQ(mLoader.load(file)->mRigidSurface, nullptr);
    }

    TEST_F(TestJoltNifLoader, for_zero_num_roots_should_return_default)
    {
        Nif::NIFFile file(testNif);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
        EXPECT_EQ(result->mFileName, "test.nif");
        EXPECT_EQ(result->mFileHash, mHash);
    }

    TEST_F(TestJoltNifLoader, should_ignore_nullptr_root)
    {
        Nif::NIFFile file(testNif);
        file.mRoots.push_back(nullptr);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_default_root_nif_node_should_return_default)
    {
        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_default_root_collision_node_nif_node_should_return_default)
    {
        mNode.mRecordType = Nif::RC_RootCollisionNode;

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_default_root_nif_node_and_filename_starting_with_x_should_return_default)
    {
        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_root_bounding_box_should_return_shape_with_bounding_box_data)
    {
        mNode.mName = "Bounding Box";
        mNode.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNode.mBounds.mBox.mExtents = osg::Vec3f(1, 2, 3);
        mNode.mBounds.mBox.mCenter = osg::Vec3f(-1, -2, -3);

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionBox.mExtents = osg::Vec3f(1, 2, 3);
        expected.mCollisionBox.mCenter = osg::Vec3f(-1, -2, -3);

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_child_bounding_box_should_return_shape_with_bounding_box_data)
    {
        mNode.mName = "Bounding Box";
        mNode.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNode.mBounds.mBox.mExtents = osg::Vec3f(1, 2, 3);
        mNode.mBounds.mBox.mCenter = osg::Vec3f(-1, -2, -3);
        mNode.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNode) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionBox.mExtents = osg::Vec3f(1, 2, 3);
        expected.mCollisionBox.mCenter = osg::Vec3f(-1, -2, -3);

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_root_with_bounds_and_child_bounding_box_should_use_bounding_box)
    {
        mNode.mName = "Bounding Box";
        mNode.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNode.mBounds.mBox.mExtents = osg::Vec3f(1, 2, 3);
        mNode.mBounds.mBox.mCenter = osg::Vec3f(-1, -2, -3);
        mNode.mParents.push_back(&mNiNode);

        mNiNode.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNiNode.mBounds.mBox.mExtents = osg::Vec3f(4, 5, 6);
        mNiNode.mBounds.mBox.mCenter = osg::Vec3f(-4, -5, -6);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNode) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionBox.mExtents = osg::Vec3f(1, 2, 3);
        expected.mCollisionBox.mCenter = osg::Vec3f(-1, -2, -3);

        checkShape(*result, expected);
    }

    TEST_F(
        TestJoltNifLoader, for_root_and_two_children_where_both_with_bounds_but_one_is_bounding_box_use_bounding_box)
    {
        mNode.mName = "Bounding Box";
        mNode.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNode.mBounds.mBox.mExtents = osg::Vec3f(1, 2, 3);
        mNode.mBounds.mBox.mCenter = osg::Vec3f(-1, -2, -3);
        mNode.mParents.push_back(&mNiNode);

        mNode2.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNode2.mBounds.mBox.mExtents = osg::Vec3f(4, 5, 6);
        mNode2.mBounds.mBox.mCenter = osg::Vec3f(-4, -5, -6);
        mNode2.mParents.push_back(&mNiNode);

        mNiNode.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNiNode.mBounds.mBox.mExtents = osg::Vec3f(7, 8, 9);
        mNiNode.mBounds.mBox.mCenter = osg::Vec3f(-7, -8, -9);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNode), Nif::NiAVObjectPtr(&mNode2) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionBox.mExtents = osg::Vec3f(1, 2, 3);
        expected.mCollisionBox.mCenter = osg::Vec3f(-1, -2, -3);

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader,
        for_root_and_two_children_where_both_with_bounds_but_second_is_bounding_box_use_bounding_box)
    {
        mNode.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNode.mBounds.mBox.mExtents = osg::Vec3f(1, 2, 3);
        mNode.mBounds.mBox.mCenter = osg::Vec3f(-1, -2, -3);
        mNode.mParents.push_back(&mNiNode);

        mNode2.mName = "Bounding Box";
        mNode2.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNode2.mBounds.mBox.mExtents = osg::Vec3f(4, 5, 6);
        mNode2.mBounds.mBox.mCenter = osg::Vec3f(-4, -5, -6);
        mNode2.mParents.push_back(&mNiNode);

        mNiNode.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNiNode.mBounds.mBox.mExtents = osg::Vec3f(7, 8, 9);
        mNiNode.mBounds.mBox.mCenter = osg::Vec3f(-7, -8, -9);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNode), Nif::NiAVObjectPtr(&mNode2) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionBox.mExtents = osg::Vec3f(4, 5, 6);
        expected.mCollisionBox.mCenter = osg::Vec3f(-4, -5, -6);

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_root_nif_node_with_bounds_should_return_shape_with_null_collision_shape)
    {
        mNode.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNode.mBounds.mBox.mExtents = osg::Vec3f(1, 2, 3);
        mNode.mBounds.mBox.mCenter = osg::Vec3f(-1, -2, -3);

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_tri_shape_root_node_should_return_static_shape)
    {
        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiTriShape);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_tri_shape_root_node_with_bounds_should_return_static_shape)
    {
        mNiTriShape.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNiTriShape.mBounds.mBox.mExtents = osg::Vec3f(1, 2, 3);
        mNiTriShape.mBounds.mBox.mCenter = osg::Vec3f(-1, -2, -3);

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiTriShape);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_tri_shape_child_node_should_return_static_shape)
    {
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_nested_tri_shape_child_should_return_static_shape)
    {
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiNode2) };
        mNiNode2.mParents.push_back(&mNiNode);
        mNiNode2.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };
        mNiTriShape.mParents.push_back(&mNiNode2);

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_two_tri_shape_children_should_return_static_shape_with_all_meshes)
    {
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiTriShape2.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape), Nif::NiAVObjectPtr(&mNiTriShape2) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0), triangleAt(1) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader,
        for_tri_shape_child_node_and_filename_starting_with_x_and_not_empty_skin_should_return_static_shape)
    {
        mNiTriShape.mSkin = Nif::NiSkinInstancePtr(&mNiSkinInstance);
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_tri_shape_root_node_and_filename_starting_with_x_should_return_animated_shape)
    {
        copy(mTransform, mNiTriShape.mTransform);
        mNiTriShape.mTransform.mScale = 3;

        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNiTriShape);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0, mTransform, 3) };
        expected.mAnimatedShapes = { { -1, 0 } };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, MirroredAnimatedLimbRetainsItsVerticesAndOutwardNormal)
    {
        // The juvenile river strider mirrors its right legs in the NIF
        // basis. No unit quaternion alone can encode that reflection.
        const auto mirrored = mTransform * JPH::Mat44::sScale(JPH::Vec3(-1, 1, 1));
        copy(mirrored, mNiTriShape2.mTransform);
        mNiTriShape2.mTransform.mScale = 3;
        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNiTriShape2);
        file.mHash = mHash;
        const auto result = mLoader.load(file);
        ExpectedShape expected;
        auto triangle = triangleAt(1, mirrored, 3);
        std::swap(triangle[1], triangle[2]);
        expected.mCollisionShape = { triangle };
        expected.mAnimatedShapes = { { -1, 0 } };
        checkShape(*result, expected);

        Resource::PhysicsShapeInstance instance(result);
        const auto initial = mNiTriShape2.mTransform.toMatrix();
        EXPECT_FALSE(instance.updateAnimatedChild(0, initial));
        EXPECT_TRUE(instance.updateAnimatedChild(0, osg::Matrixf::scale(0, 0, 0)));
        EXPECT_TRUE(getTriangles(instance.mCollisionShape).empty());
        EXPECT_FALSE(instance.updateAnimatedChild(0, std::nullopt));

        // Pass a half turn, then mirror again at a different scale. Repeating
        // a key must not keep invalidating the physics and navigation caches.
        const auto turn = JPH::Mat44::sRotationTranslation(
            JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 3.4f), JPH::Vec3(10, -2, 1));
        copy(turn, mNiTriShape2.mTransform);
        mNiTriShape2.mTransform.mScale = 1;
        const auto turned = mNiTriShape2.mTransform.toMatrix();
        EXPECT_TRUE(instance.updateAnimatedChild(0, turned));
        EXPECT_FALSE(instance.updateAnimatedChild(0, turned));
        checkTriangles(instance.mCollisionShape, { triangleAt(1, turn) });
        EXPECT_TRUE(instance.updateAnimatedChild(0, initial));
        EXPECT_FALSE(instance.updateAnimatedChild(0, initial));
        checkTriangles(instance.mCollisionShape, { triangle });
        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_tri_shape_child_node_and_filename_starting_with_x_should_return_animated_shape)
    {
        copy(mTransform, mNiTriShape.mTransform);
        mNiTriShape.mTransform.mScale = 3;
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };
        mNiNode.mTransform.mScale = 4;

        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0, mTransformScale4, 12) };
        expected.mAnimatedShapes = { { -1, 0 } };

        checkShape(*result, expected);
    }

    TEST_F(
        TestJoltNifLoader, for_two_tri_shape_children_nodes_and_filename_starting_with_x_should_return_animated_shape)
    {
        copy(mTransform, mNiTriShape.mTransform);
        mNiTriShape.mTransform.mScale = 3;
        mNiTriShape.mParents.push_back(&mNiNode);

        copy(mTransform, mNiTriShape2.mTransform);
        mNiTriShape2.mTransform.mScale = 3;
        mNiTriShape2.mParents.push_back(&mNiNode);

        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape), Nif::NiAVObjectPtr(&mNiTriShape2) };

        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0, mTransform, 3), triangleAt(1, mTransform, 3) };
        expected.mAnimatedShapes = { { -1, 0 } };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_tri_shape_child_node_with_controller_should_return_animated_shape)
    {
        mController.mRecordType = Nif::RC_NiKeyframeController;
        mController.mFlags |= Nif::NiTimeController::Flag_Active;
        copy(mTransform, mNiTriShape.mTransform);
        mNiTriShape.mTransform.mScale = 3;
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiTriShape.mController = Nif::NiTimeControllerPtr(&mController);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };
        mNiNode.mTransform.mScale = 4;

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0, mTransformScale4, 12) };
        expected.mAnimatedShapes = { { -1, 0 } };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_two_tri_shape_children_nodes_where_one_with_controller_should_return_animated_shape)
    {
        mController.mRecordType = Nif::RC_NiKeyframeController;
        mController.mFlags |= Nif::NiTimeController::Flag_Active;
        copy(mTransform, mNiTriShape.mTransform);
        mNiTriShape.mTransform.mScale = 3;
        mNiTriShape.mParents.push_back(&mNiNode);
        copy(mTransform, mNiTriShape2.mTransform);
        mNiTriShape2.mTransform.mScale = 3;
        mNiTriShape2.mParents.push_back(&mNiNode);
        mNiTriShape2.mController = Nif::NiTimeControllerPtr(&mController);
        mNiNode.mChildren = Nif::NiAVObjectList{
            Nif::NiAVObjectPtr(&mNiTriShape),
            Nif::NiAVObjectPtr(&mNiTriShape2),
        };
        mNiNode.mTransform.mScale = 4;

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0, mTransformScale4, 12), triangleAt(1, mTransformScale4, 12) };
        expected.mAnimatedShapes = { { -1, 1 } };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, should_add_static_mesh_to_existing_compound_mesh)
    {
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNiNode);
        file.mRoots.push_back(&mNiTriShape2);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0), triangleAt(1) };
        expected.mAnimatedShapes = { { -1, 0 } };

        checkShape(*result, expected);
    }

    TEST_F(
        TestJoltNifLoader, for_root_avoid_node_and_tri_shape_child_node_should_return_shape_with_null_collision_shape)
    {
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };
        mNiNode.mRecordType = Nif::RC_AvoidNode;

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mAvoidCollisionShape = { triangleAt(0) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_tri_shape_child_node_with_empty_data_should_return_shape_with_null_collision_shape)
    {
        mNiTriShape.mData = Nif::NiGeometryDataPtr(nullptr);
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader,
        for_tri_shape_child_node_with_empty_data_triangles_should_return_shape_with_null_collision_shape)
    {
        auto data = static_cast<Nif::NiTriShapeData*>(mNiTriShape.mData.getPtr());
        data->mTriangles.clear();
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader,
        for_root_node_with_extra_data_string_equal_ncc_should_return_shape_with_cameraonly_collision)
    {
        mNiStringExtraData.mData = "NCC__";
        mNiStringExtraData.mRecordType = Nif::RC_NiStringExtraData;
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mExtra = Nif::ExtraPtr(&mNiStringExtraData);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };

        expected.mVisualCollisionType = Resource::VisualCollisionType::Camera;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader,
        for_root_node_with_not_first_extra_data_string_equal_ncc_should_return_shape_with_cameraonly_collision)
    {
        mNiStringExtraData.mNext = Nif::ExtraPtr(&mNiStringExtraData2);
        mNiStringExtraData2.mData = "NCC__";
        mNiStringExtraData2.mRecordType = Nif::RC_NiStringExtraData;
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mExtra = Nif::ExtraPtr(&mNiStringExtraData);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };
        expected.mVisualCollisionType = Resource::VisualCollisionType::Camera;

        checkShape(*result, expected);
    }

    TEST_F(
        TestJoltNifLoader, for_root_node_with_extra_data_string_starting_with_nc_should_return_shape_with_nocollision)
    {
        mNiStringExtraData.mData = "NC___";
        mNiStringExtraData.mRecordType = Nif::RC_NiStringExtraData;
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mExtra = Nif::ExtraPtr(&mNiStringExtraData);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };
        expected.mVisualCollisionType = Resource::VisualCollisionType::Default;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader,
        for_root_node_with_not_first_extra_data_string_starting_with_nc_should_return_shape_with_nocollision)
    {
        mNiStringExtraData.mNext = Nif::ExtraPtr(&mNiStringExtraData2);
        mNiStringExtraData2.mData = "NC___";
        mNiStringExtraData2.mRecordType = Nif::RC_NiStringExtraData;
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mExtra = Nif::ExtraPtr(&mNiStringExtraData);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };
        expected.mVisualCollisionType = Resource::VisualCollisionType::Default;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_tri_shape_child_node_with_extra_data_string_should_ignore_extra_data)
    {
        mNiStringExtraData.mData = "NC___";
        mNiStringExtraData.mRecordType = Nif::RC_NiStringExtraData;
        mNiTriShape.mExtra = Nif::ExtraPtr(&mNiStringExtraData);
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_empty_root_collision_node_without_nc_should_return_shape_with_cameraonly_collision)
    {
        Nif::NiTriShape niTriShape;
        Nif::NiNode emptyCollisionNode;
        init(niTriShape);
        init(emptyCollisionNode);

        niTriShape.mData = Nif::NiGeometryDataPtr(&mNiTriShapeData);
        niTriShape.mParents.push_back(&mNiNode);

        emptyCollisionNode.mRecordType = Nif::RC_RootCollisionNode;
        emptyCollisionNode.mParents.push_back(&mNiNode);

        mNiNode.mChildren
            = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&niTriShape), Nif::NiAVObjectPtr(&emptyCollisionNode) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };
        expected.mVisualCollisionType = Resource::VisualCollisionType::Camera;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, bsx_editor_marker_flag_disables_collision_for_markers)
    {
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiTriShape.mName = "EditorMarker";
        mNiIntegerExtraData.mData = 34; // BSXFlags "has collision" | "editor marker"
        mNiIntegerExtraData.mRecordType = Nif::RC_BSXFlags;
        mNiNode.mExtraList.push_back(Nif::ExtraPtr(&mNiIntegerExtraData));
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;
        file.mVersion = Nif::NIFStream::generateVersion(10, 0, 1, 0);

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, mrk_editor_marker_flag_disables_collision_for_markers)
    {
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiTriShape.mName = "Tri EditorMarker";
        mNiStringExtraData.mData = "MRK";
        mNiStringExtraData.mRecordType = Nif::RC_NiStringExtraData;
        mNiNode.mExtra = Nif::ExtraPtr(&mNiStringExtraData);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_tri_strips_root_node_should_return_static_shape)
    {
        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiTriStrips);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0), Triangle{ JPH::Vec3(1, 0, 0), JPH::Vec3(0, 1, 0), JPH::Vec3(1, 1, 0) } };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, should_ignore_tri_strips_data_with_empty_strips)
    {
        mNiTriStripsData.mStrips.clear();

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiTriStrips);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        const ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_static_mesh_should_ignore_tri_strips_data_with_less_than_3_strips)
    {
        mNiTriStripsData.mStrips.front() = { 0, 1 };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiTriStrips);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        const ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_avoid_collision_mesh_should_ignore_tri_strips_data_with_less_than_3_strips)
    {
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };
        mNiNode.mRecordType = Nif::RC_AvoidNode;
        mNiTriStripsData.mStrips.front() = { 0, 1 };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiTriStrips);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        const ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, for_animated_mesh_should_ignore_tri_strips_data_with_less_than_3_strips)
    {
        mNiTriStripsData.mStrips.front() = { 0, 1 };
        mNiTriStrips.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriStrips) };

        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        const ExpectedShape expected;

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, should_not_add_static_mesh_with_no_triangles_to_compound_shape)
    {
        mNiTriStripsData.mStrips.front() = { 0, 1 };
        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };

        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNiNode);
        file.mRoots.push_back(&mNiTriStrips);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0) };
        expected.mAnimatedShapes = { { -1, 0 } };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, should_handle_node_with_multiple_parents)
    {
        copy(mTransform, mNiTriShape.mTransform);
        mNiTriShape.mTransform.mScale = 4;
        mNiTriShape.mParents = { &mNiNode, &mNiNode2 };
        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };
        mNiNode.mTransform.mScale = 2;
        mNiNode2.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };
        mNiNode2.mTransform.mScale = 3;

        Nif::NIFFile file(xtestNif);
        file.mRoots.push_back(&mNiNode);
        file.mRoots.push_back(&mNiNode2);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0, mTransformScale2, 8), triangleAt(0, mTransformScale3, 12) };
        expected.mAnimatedShapes = { { -1, 0 } };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, dont_assign_invalid_bounding_box_extents)
    {
        copy(mTransform, mNiTriShape.mTransform);
        mNiTriShape.mTransform.mScale = 10;
        mNiTriShape.mParents.push_back(&mNiNode);

        mNiTriShape2.mName = "Bounding Box";
        mNiTriShape2.mBounds.mType = Nif::BoundingVolume::Type::BOX_BV;
        mNiTriShape2.mBounds.mBox.mExtents = osg::Vec3f(-1, -2, -3);
        mNiTriShape2.mParents.push_back(&mNiNode);

        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape), Nif::NiAVObjectPtr(&mNiTriShape2) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);

        const auto result = mLoader.load(file);

        const bool extentsUnassigned
            = std::ranges::all_of(result->mCollisionBox.mExtents._v, [](float extent) { return extent == 0.f; });

        EXPECT_EQ(extentsUnassigned, true);
    }

    TEST_F(TestJoltNifLoader, coarse_bookshelf_root_collision_falls_back_to_visible_geometry)
    {
        Nif::NiNode root;
        Nif::NiNode colNode;
        Nif::NiTriShape colShape;
        Nif::NiTriShapeData colData;
        Nif::NiTriShape visShape;
        Nif::NiTriShapeData visData;
        init(root);
        init(colNode);
        init(colShape);
        init(visShape);

        colNode.mRecordType = Nif::RC_RootCollisionNode;
        colData.mRecordType = Nif::RC_NiTriShapeData;
        colData.mVertices = { osg::Vec3f(0, 0, 0), osg::Vec3f(10, 0, 0), osg::Vec3f(10, 10, 0) };
        colData.mNumTriangles = 1;
        colData.mTriangles = { 0, 1, 2 };
        colShape.mData = Nif::NiGeometryDataPtr(&colData);
        colShape.mParents.push_back(&colNode);
        colNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&colShape) };
        colNode.mParents.push_back(&root);

        visData.mRecordType = Nif::RC_NiTriShapeData;
        for (int i = 0; i < 30; ++i)
        {
            const float x = static_cast<float>(i);
            const unsigned short base = static_cast<unsigned short>(visData.mVertices.size());
            visData.mVertices.push_back(osg::Vec3f(x, 0, 1));
            visData.mVertices.push_back(osg::Vec3f(x + 1, 0, 1));
            visData.mVertices.push_back(osg::Vec3f(x, 1, 1));
            visData.mTriangles.push_back(base);
            visData.mTriangles.push_back(base + 1);
            visData.mTriangles.push_back(base + 2);
        }
        visData.mNumTriangles = 30;
        visShape.mData = Nif::NiGeometryDataPtr(&visData);
        visShape.mParents.push_back(&root);

        root.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&colNode), Nif::NiAVObjectPtr(&visShape) };

        const auto countResultVertices = [](const JPH::Shape* shape) { return getTriangles(shape).size() * 3; };

        Nif::NIFFile shelfFile(VFS::Path::NormalizedView("meshes/f/furn_de_bookshelf_02.nif"));
        shelfFile.mRoots.push_back(&root);
        shelfFile.mHash = mHash;
        const auto shelfResult = mLoader.load(shelfFile);
        ASSERT_NE(shelfResult->mCollisionShape, nullptr);
        EXPECT_EQ(shelfResult->mVisualCollisionType, Resource::VisualCollisionType::None);
        EXPECT_EQ(countResultVertices(shelfResult->mCollisionShape.GetPtr()), 90u);

        // Stepped writing desks and hutches with coarse sloped-wedge RootCollisionNodes also fall back.
        for (const char* path : { "meshes/o/contain_de_desk_01.nif", "meshes/o/contain_com_hutch_01.nif" })
        {
            Nif::NIFFile deskFile{ VFS::Path::NormalizedView(path) };
            deskFile.mRoots.push_back(&root);
            deskFile.mHash = mHash;
            const auto deskResult = mLoader.load(deskFile);
            ASSERT_NE(deskResult->mCollisionShape, nullptr);
            EXPECT_EQ(deskResult->mVisualCollisionType, Resource::VisualCollisionType::None);
            EXPECT_EQ(countResultVertices(deskResult->mCollisionShape.GetPtr()), 90u);
        }

        // Non-shelf meshes must still honor their coarse RootCollisionNode.
        Nif::NIFFile genericFile(testNif);
        genericFile.mRoots.push_back(&root);
        genericFile.mHash = mHash;
        const auto genericResult = mLoader.load(genericFile);
        ASSERT_NE(genericResult->mCollisionShape, nullptr);
        EXPECT_EQ(countResultVertices(genericResult->mCollisionShape.GetPtr()), 3u);
    }

    TEST_F(TestJoltNifLoader, no_rcn_flag_with_immediate_rcn_uses_rcn_for_collision)
    {
        Nif::NiNode rcn;
        init(rcn);
        rcn.mRecordType = Nif::RC_RootCollisionNode;

        mNiTriShape.mParents.push_back(&mNiNode);
        rcn.mParents.push_back(&mNiNode);
        mNiTriShape2.mParents.push_back(&rcn);

        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape), Nif::NiAVObjectPtr(&rcn) };
        rcn.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape2) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(1) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, no_rcn_flag_with_nested_rcn_ignores_rcn_and_uses_all_for_collision)
    {
        Nif::NiNode rcn;
        init(rcn);
        rcn.mRecordType = Nif::RC_RootCollisionNode;

        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode2.mParents.push_back(&mNiNode);
        rcn.mParents.push_back(&mNiNode2);
        mNiTriShape2.mParents.push_back(&rcn);

        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape), Nif::NiAVObjectPtr(&mNiNode2) };
        mNiNode2.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&rcn) };
        rcn.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape2) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(0), triangleAt(1) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, rcn_flag_with_nested_rcn_uses_nested_rcn_for_collision)
    {
        Nif::NiNode rcn;
        init(rcn);
        rcn.mRecordType = Nif::RC_RootCollisionNode;

        mNiStringExtraData.mData = "RCN";
        mNiStringExtraData.mRecordType = Nif::RC_NiStringExtraData;
        mNiNode.mExtra = Nif::ExtraPtr(&mNiStringExtraData);

        mNiTriShape.mParents.push_back(&mNiNode);
        mNiNode2.mParents.push_back(&mNiNode);
        rcn.mParents.push_back(&mNiNode2);
        mNiTriShape2.mParents.push_back(&rcn);

        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape), Nif::NiAVObjectPtr(&mNiNode2) };
        mNiNode2.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&rcn) };
        rcn.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape2) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(1) };

        checkShape(*result, expected);
    }

    TEST_F(TestJoltNifLoader, rcn_flag_with_multiple_nested_rcns_uses_last_rcn)
    {
        Nif::NiNode rcn1;
        init(rcn1);
        rcn1.mRecordType = Nif::RC_RootCollisionNode;

        Nif::NiNode rcn2;
        init(rcn2);
        rcn2.mRecordType = Nif::RC_RootCollisionNode;

        mNiStringExtraData.mData = "RCN";
        mNiStringExtraData.mRecordType = Nif::RC_NiStringExtraData;
        mNiNode.mExtra = Nif::ExtraPtr(&mNiStringExtraData);

        mNiNode2.mParents.push_back(&mNiNode);
        mNiNode3.mParents.push_back(&mNiNode);

        rcn1.mParents.push_back(&mNiNode2);
        mNiTriShape.mParents.push_back(&rcn1);

        rcn2.mParents.push_back(&mNiNode3);
        mNiTriShape2.mParents.push_back(&rcn2);

        mNiNode.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiNode2), Nif::NiAVObjectPtr(&mNiNode3) };
        mNiNode2.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&rcn1) };
        mNiNode3.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&rcn2) };
        rcn1.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape) };
        rcn2.mChildren = Nif::NiAVObjectList{ Nif::NiAVObjectPtr(&mNiTriShape2) };

        Nif::NIFFile file(testNif);
        file.mRoots.push_back(&mNiNode);
        file.mHash = mHash;

        const auto result = mLoader.load(file);

        ExpectedShape expected;
        expected.mCollisionShape = { triangleAt(1) };

        checkShape(*result, expected);
    }
}
