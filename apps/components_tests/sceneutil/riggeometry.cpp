#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/riggeometryosgaextension.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/sceneutil/skinbatchdrawables.hpp>

#include <osg/Light>
#include <osgAnimation/Skeleton>

#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <iostream>
#include <osg/MatrixTransform>
#include <osg/StateSet>
#include <osg/Texture2D>
#include <osgUtil/CullVisitor>
#include <osgUtil/UpdateVisitor>

namespace
{
    // Capture the geometry submitted to culling without a GL context. This
    // exercises the real double-buffered skinning and array upload versions.
    struct SkinVisitor : osgUtil::CullVisitor
    {
        osg::Geometry* geometry = nullptr;
        void apply(osg::Drawable& drawable) override { geometry = drawable.asGeometry(); }
    };

    struct RigGeometryTest : testing::Test
    {
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        osg::ref_ptr<osg::MatrixTransform> bone = new osg::MatrixTransform;
        osg::ref_ptr<osg::MatrixTransform> skin = new osg::MatrixTransform;
        osg::ref_ptr<osg::Geometry> source = new osg::Geometry;
        osg::ref_ptr<SceneUtil::RigGeometry> rig = new SceneUtil::RigGeometry;
        osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array;
        osg::ref_ptr<osg::Vec3Array> normals = new osg::Vec3Array;
        osg::ref_ptr<osg::Vec4Array> tangents = new osg::Vec4Array;

        void SetUp() override
        {
            positions->push_back(osg::Vec3(1, 0, 0));
            normals->push_back(osg::Vec3(0, 1, 0));
            tangents->push_back(osg::Vec4(1, 0, 0, 1));
            bone->setName("bone");
            skin->setName("skin");
            rig->setName("skin");
            skeleton->addChild(bone);
            skeleton->addChild(skin);
            skin->addChild(rig);
            source->setVertexArray(positions);
            source->setNormalArray(normals, osg::Array::BIND_PER_VERTEX);
            source->setTexCoordArray(7, tangents);
            rig->setSourceGeometry(source);
            SceneUtil::RigGeometry::BoneInfo info;
            info.mName = "bone";
            info.mInvBindMatrix.makeIdentity();
            info.mBoundSphere = osg::BoundingSphere(osg::Vec3(), 2);
            rig->setBoneInfo({ info });
            rig->setInfluences({ { { 0, 1.f } } });
            rig->setTransform(osg::Matrixf::identity());
        }

        osg::Geometry* frame(unsigned number)
        {
            osg::NodeVisitor update(osg::NodeVisitor::UPDATE_VISITOR, osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
            update.setTraversalNumber(number);
            skeleton->accept(update);
            osg::ref_ptr<SkinVisitor> cull = new SkinVisitor;
            cull->setTraversalNumber(number);
            rig->accept(*cull);
            return cull->geometry;
        }
    };

    TEST_F(RigGeometryTest, ContactUsesBlendedWeightsOnTheRenderedTriangle)
    {
        osg::ref_ptr<osg::MatrixTransform> head = new osg::MatrixTransform;
        head->setName("Head");
        skeleton->addChild(head);
        for (const auto& p : { osg::Vec3(0, 1, 0), osg::Vec3(0, 0, 0) })
        {
            positions->push_back(p);
            normals->push_back(osg::Vec3(0, 0, 1));
            tangents->push_back(osg::Vec4(1, 0, 0, 1));
        }
        source->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        rig->setSourceGeometry(source);
        SceneUtil::RigGeometry::BoneInfo torso;
        torso.mName = "bone";
        torso.mBoundSphere = osg::BoundingSphere(osg::Vec3(), 2);
        auto skull = torso;
        skull.mName = "Head";
        rig->setBoneInfo({ torso, skull });
        rig->setInfluences({ { { 1, 1.f } }, { { 0, 1.f } }, { { 1, .6f }, { 0, .4f } } });
        ASSERT_NE(frame(1), nullptr);
        EXPECT_EQ(rig->getHitBone(0, { .95, .03, 0 }), "Head");
        EXPECT_EQ(rig->getHitBone(0, { .05, .90, 0 }), "bone");
        // The closest vertex is dominated by Head. The weighted point is not.
        EXPECT_EQ(rig->getHitBone(0, { .01, .3, 0 }), "bone");
        EXPECT_TRUE(rig->getHitBone(1, {}).empty());

        // Iterating the skinning groups does not preserve vertex order.
        // Cut connectivity must still use the original triangle indices.
        const auto vertices = rig->collectDominantBoneVertices({ skeleton.get(), skin.get(), rig.get() },
            [](std::string_view) { return osg::Matrixf::identity(); });
        ASSERT_EQ(vertices.size(), 3u);
        std::array<bool, 3> seen{};
        for (const auto& vertex : vertices)
        {
            ASSERT_LT(vertex.mIndex, seen.size());
            EXPECT_FALSE(seen[vertex.mIndex]);
            seen[vertex.mIndex] = true;
            EXPECT_EQ(vertex.mPosition, (*positions)[vertex.mIndex]);
            EXPECT_EQ(vertex.mBoneName, vertex.mIndex == 1 ? "bone" : "Head");
        }
    }

    TEST_F(RigGeometryTest, SharedVertexRetainsBothUnblendedSupportPoints)
    {
        SceneUtil::RigGeometry::BoneInfo first, second;
        first.mName = "Finger A";
        second.mName = "Finger B";
        first.mInvBindMatrix.makeTranslate(-9, 0, 0);
        second.mInvBindMatrix.makeTranslate(7, 0, 0);
        rig->setBoneInfo({ first, second });
        rig->setInfluences({ { { 0, .75f }, { 1, .25f } } });
        const osg::NodePath path{ skeleton.get(), skin.get(), rig.get() };
        std::vector<SceneUtil::RigGeometry::BoneVertex> supports;
        const auto skinPoints = rig->collectDominantBoneVertices(path,
            [](std::string_view name) { return osg::Matrixf::translate(0, 0, name == "Finger A" ? 0.f : 12.f); },
            &supports);
        ASSERT_EQ(skinPoints.size(), 1u);
        EXPECT_EQ(skinPoints.front().mPosition, osg::Vec3f(-4, 0, 3));
        ASSERT_EQ(supports.size(), 2u);
        osg::Vec3f blend;
        for (const auto& point : supports)
        {
            EXPECT_EQ(point.mIndex, 0);
            EXPECT_EQ(point.mPosition, point.mBoneName == "Finger A" ? osg::Vec3f(-8, 0, 0) : osg::Vec3f(8, 0, 12));
            blend += point.mPosition * point.mWeight;
        }
        EXPECT_EQ(blend, skinPoints.front().mPosition);
    }

    TEST_F(RigGeometryTest, NestedSkinFollowsItsInfluencingBoneOnce)
    {
        osg::ref_ptr<osg::MatrixTransform> base = new osg::MatrixTransform;
        base->setName("Root");
        skeleton->removeChild(skin);
        skeleton->removeChild(bone);
        skeleton->addChild(base);
        base->addChild(bone);
        bone->addChild(skin);
        rig->setRootBone("root");
        skin->setMatrix(osg::Matrix::translate(4, 0, 0));
        rig->setTransform(osg::Matrixf::translate(-4, 0, 0));
        const osg::NodePath path{ skeleton, base, bone, skin, rig };
        for (unsigned i = 1; i <= 3; ++i)
        {
            base->setMatrix(osg::Matrix::translate(0, i, 0));
            bone->setMatrix(osg::Matrix::rotate(i * .6, 0, 0, 1) * osg::Matrix::translate(i * 5, 0, 0));
            const osg::Matrixf world = bone->getMatrix() * base->getMatrix();
            const auto pose = [&](std::string_view) { return std::optional(world); };
            const osg::Vec3f expected = positions->front() * world;
            const auto* drawn = frame(i);
            ASSERT_NE(drawn, nullptr);
            const auto& output = *static_cast<const osg::Vec3Array*>(drawn->getVertexArray());
            const osg::Vec3f visible = output.front() * SceneUtil::computeLocalToWorldUnmasked(path);
            EXPECT_LT((visible - expected).length(), 1.e-4f);
            const auto snapshot = rig->snapshotWorldGeometry(path, pose);
            ASSERT_TRUE(snapshot);
            const auto& vertices = *static_cast<const osg::Vec3Array*>(snapshot->getVertexArray());
            EXPECT_LT((vertices.front() - expected).length(), 1.e-4f);
            const auto collision = rig->collectDominantBoneVertices(path, pose);
            ASSERT_EQ(collision.size(), 1u);
            EXPECT_LT((collision.front().mPosition - expected).length(), 1.e-4f);
        }
    }

    TEST_F(RigGeometryTest, SeparateSkinKeepsItsOwnAttachmentOffset)
    {
        bone->setMatrix(osg::Matrix::translate(7, 0, 0));
        skin->setMatrix(osg::Matrix::translate(0, 3, 0));
        rig->setTransform(osg::Matrixf::translate(0, 0, 2));
        const osg::NodePath path{ skeleton, skin, rig };
        const auto* drawn = frame(1);
        ASSERT_NE(drawn, nullptr);
        const auto& output = *static_cast<const osg::Vec3Array*>(drawn->getVertexArray());
        const osg::Vec3f visible = output.front() * SceneUtil::computeLocalToWorldUnmasked(path);
        EXPECT_EQ(visible, osg::Vec3f(8, 3, 2));
        const auto pose = [&](std::string_view) { return std::optional<osg::Matrixf>(bone->getMatrix()); };
        const auto collision = rig->collectDominantBoneVertices(path, pose);
        ASSERT_EQ(collision.size(), 1u);
        EXPECT_EQ(collision.front().mPosition, visible);
    }

    TEST_F(RigGeometryTest, RestingMeshWithoutDecalsDoesNotUploadEitherBufferAgain)
    {
        auto* first = frame(1);
        const auto version1 = first->getVertexArray()->getModifiedCount();
        auto* second = frame(2);
        const auto version2 = second->getVertexArray()->getModifiedCount();
        ASSERT_NE(first, second);
        EXPECT_EQ(frame(3), first);
        EXPECT_EQ(first->getVertexArray()->getModifiedCount(), version1);
        EXPECT_EQ(frame(4), second);
        EXPECT_EQ(second->getVertexArray()->getModifiedCount(), version2);
        // A culled frame can leave the same buffer selected twice.
        EXPECT_EQ(frame(6)->getVertexArray()->getModifiedCount(), version2);
    }

    TEST_F(RigGeometryTest, SmallBoneMotionAndSourceEditsRefreshBothBuffers)
    {
        frame(1);
        frame(2);
        bone->setMatrix(osg::Matrixf::translate(.0001f, 0, 0));
        for (unsigned n : { 3u, 4u })
        {
            auto* geometry = frame(n);
            const auto* vertices = static_cast<osg::Vec3Array*>(geometry->getVertexArray());
            EXPECT_FLOAT_EQ((*vertices)[0].x(), 1.0001f);
        }
        (*positions)[0].z() = 3;
        positions->dirty();
        (*normals)[0] = osg::Vec3(0, 0, 1);
        normals->dirty();
        (*tangents)[0].w() = -1;
        tangents->dirty();
        for (unsigned n : { 5u, 6u })
        {
            auto* geometry = frame(n);
            EXPECT_FLOAT_EQ((*static_cast<osg::Vec3Array*>(geometry->getVertexArray()))[0].z(), 3);
            EXPECT_EQ((*static_cast<osg::Vec3Array*>(geometry->getNormalArray()))[0], osg::Vec3(0, 0, 1));
            EXPECT_FLOAT_EQ((*static_cast<osg::Vec4Array*>(geometry->getTexCoordArray(7)))[0].w(), -1);
        }
    }

    TEST_F(RigGeometryTest, ReplacingSourceWithMatchingVersionsDoesNotReuseOldVertices)
    {
        frame(1);
        frame(2);
        osg::ref_ptr<osg::Geometry> replacement = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        vertices->push_back(osg::Vec3(5, 6, 7));
        replacement->setVertexArray(vertices);
        rig->setSourceGeometry(replacement);
        for (unsigned n : { 3u, 4u })
            EXPECT_EQ((*static_cast<osg::Vec3Array*>(frame(n)->getVertexArray()))[0], osg::Vec3(5, 6, 7));
    }

    TEST_F(RigGeometryTest, OffscreenPoseChangeBeforeInactiveStillReskinsAndUpdatesBounds)
    {
        // Initial standing frame culled while visible.
        auto* standing = frame(1);
        ASSERT_NE(standing, nullptr);
        EXPECT_FLOAT_EQ((*static_cast<osg::Vec3Array*>(standing->getVertexArray()))[0].x(), 1.f);

        // Bones move off-screen (no cull runs), then skeleton goes Inactive on ragdoll sleep.
        bone->setMatrix(osg::Matrixf::translate(50.f, 0.f, -20.f));
        skeleton->bumpPoseVersion();
        skeleton->setActive(SceneUtil::Skeleton::Inactive);

        // Returning to view must reskin once to the fallen pose and refresh bounds.
        auto* fallen = frame(2);
        ASSERT_NE(fallen, nullptr);
        const auto& v2 = (*static_cast<osg::Vec3Array*>(fallen->getVertexArray()))[0];
        EXPECT_FLOAT_EQ(v2.x(), 51.f);
        EXPECT_FLOAT_EQ(v2.z(), -20.f);
        EXPECT_GT(rig->getBoundingBox().xMax(), 45.f);

        // Subsequent inactive frames with unchanged poseVersion reuse the fallen buffer without re-uploading.
        const unsigned modAfterFall = fallen->getVertexArray()->getModifiedCount();
        auto* cached = frame(3);
        ASSERT_NE(cached, nullptr);
        EXPECT_EQ(cached, fallen);
        EXPECT_EQ(cached->getVertexArray()->getModifiedCount(), modAfterFall);
    }

    TEST_F(RigGeometryTest, EvaluateCurrentSkinDoesNotTouchAnyVBO)
    {
        source->setUseVertexBufferObjects(true);
        osg::ref_ptr<osg::VertexBufferObject> sourceVbo = new osg::VertexBufferObject;
        positions->setVertexBufferObject(sourceVbo);
        normals->setVertexBufferObject(sourceVbo);
        tangents->setVertexBufferObject(sourceVbo);
        osg::ref_ptr<osg::Vec2Array> uvs = new osg::Vec2Array;
        uvs->push_back(osg::Vec2(0.25f, 0.75f));
        uvs->setVertexBufferObject(sourceVbo);
        source->setTexCoordArray(0, uvs, osg::Array::BIND_PER_VERTEX);
        rig->setSourceGeometry(source);

        const unsigned initialDataCount = sourceVbo->getNumBufferData();
        ASSERT_GT(initialDataCount, 0u);

        bone->setMatrix(osg::Matrixf::translate(12.f, -4.f, 7.f));
        skeleton->forceUpdateBoneMatrices();

        osg::NodeVisitor nv(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
        nv.pushOntoNodePath(skeleton.get());
        nv.pushOntoNodePath(rig.get());
        {
            auto evaluated = rig->evaluateCurrentSkin(&nv);
            ASSERT_TRUE(evaluated.has_value());
            ASSERT_NE(evaluated->positions, nullptr);
            EXPECT_EQ(evaluated->positions->getBufferObject(), nullptr);
            EXPECT_EQ(evaluated->normals->getBufferObject(), nullptr);
            EXPECT_EQ(evaluated->tangents->getBufferObject(), nullptr);
            EXPECT_EQ(uvs->getBufferObject(), sourceVbo.get());
            EXPECT_EQ(sourceVbo->getNumBufferData(), initialDataCount);
            const auto& v = (*evaluated->positions)[0];
            EXPECT_FLOAT_EQ(v.x(), 13.f);
            EXPECT_FLOAT_EQ(v.y(), -4.f);
            EXPECT_FLOAT_EQ(v.z(), 7.f);
        }
        EXPECT_EQ(sourceVbo->getNumBufferData(), initialDataCount);
    }

    TEST_F(RigGeometryTest, SparsePoseMatchesFullSkinAcrossMotionAndReusesStorage)
    {
        osg::ref_ptr<osg::MatrixTransform> child = new osg::MatrixTransform;
        child->setName("child");
        skeleton->addChild(child);
        for (unsigned i = 1; i < 5; ++i)
        {
            positions->push_back(osg::Vec3(i, 2 * i, 1));
            normals->push_back(osg::Vec3(0, 0, 1));
            tangents->push_back(osg::Vec4(1, 0, 0, 1));
        }
        rig->setSourceGeometry(source);
        SceneUtil::RigGeometry::BoneInfo torso;
        torso.mName = "bone";
        auto other = torso;
        other.mName = "child";
        rig->setBoneInfo({ torso, other });
        rig->setInfluences({ { { 1, 1.f } }, { { 0, 1.f } }, { { 1, .6f }, { 0, .4f } }, { { 1, 1.f } }, {} });
        osg::NodeVisitor visit(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
        visit.pushOntoNodePath(skeleton.get());
        visit.pushOntoNodePath(skin.get());
        visit.pushOntoNodePath(rig.get());
        SceneUtil::RigGeometry::SkinSamples samples, subsetSamples;
        SceneUtil::RigGeometry::SkinSubset subset;
        const std::array<unsigned short, 3> unique{ 4, 2, 0 };
        ASSERT_TRUE(rig->sampleCurrentSkin(&visit, unique, samples));
        ASSERT_TRUE(rig->sampleCurrentSkin(&visit, unique, subsetSamples, &subset));
        EXPECT_TRUE(subset.valid);
        const auto* allocation = samples.positions.data();
        const auto* bones = samples.matrices.data();
        const auto* subsetAlloc = subsetSamples.positions.data();
        for (unsigned k = 0; k < 4; ++k)
        {
            bone->setMatrix(osg::Matrixf::translate(1 + k, -2, 3));
            child->setMatrix(osg::Matrixf::rotate(.65f * k, osg::Vec3f(1, 0, 0)));
            skeleton->forceUpdateBoneMatrices();
            auto* rendered = frame(k + 1);
            ASSERT_NE(rendered, nullptr);
            const auto* renderedPos = static_cast<const osg::Vec3Array*>(rendered->getVertexArray());
            const auto* renderedNorm = static_cast<const osg::Vec3Array*>(rendered->getNormalArray());
            ASSERT_NE(renderedPos, nullptr);
            ASSERT_NE(renderedNorm, nullptr);
            const auto full = rig->evaluateCurrentSkin(&visit);
            ASSERT_TRUE(full);
            ASSERT_TRUE(rig->sampleCurrentSkin(&visit, unique, samples));
            ASSERT_TRUE(rig->sampleCurrentSkin(&visit, unique, subsetSamples, &subset));
            ASSERT_EQ(samples.positions.size(), unique.size());
            ASSERT_EQ(samples.normals.size(), unique.size());
            EXPECT_EQ(samples.positions.data(), allocation);
            EXPECT_EQ(samples.matrices.data(), bones);
            EXPECT_EQ(subsetSamples.positions.data(), subsetAlloc);
            for (std::size_t i = 0; i < unique.size(); ++i)
            {
                const auto v = unique[i];
                EXPECT_LT(((*renderedPos)[v] - (*full->positions)[v]).length(), 1e-4f);
                EXPECT_LT(((*renderedPos)[v] - samples.positions[i]).length(), 1e-4f);
                EXPECT_LT(((*renderedPos)[v] - subsetSamples.positions[i]).length(), 1e-4f);
                EXPECT_LT(((*renderedNorm)[v] - samples.normals[i]).length(), 1e-4f);
                EXPECT_LT(((*renderedNorm)[v] - subsetSamples.normals[i]).length(), 1e-4f);
                EXPECT_EQ((*full->positions)[v], samples.positions[i]);
                EXPECT_EQ((*full->normals)[v], samples.normals[i]);
                EXPECT_LT(((*full->positions)[v] - subsetSamples.positions[i]).length(), 1e-5f);
                EXPECT_LT(((*full->normals)[v] - subsetSamples.normals[i]).length(), 1e-5f);
            }
        }
        EXPECT_FALSE(rig->sampleCurrentSkin(nullptr, unique, samples));
        EXPECT_FALSE(rig->sampleCurrentSkin(&visit, std::array<unsigned short, 2>{ 0, 0 }, samples));
        EXPECT_FALSE(rig->sampleCurrentSkin(&visit, std::array<unsigned short, 1>{ 5 }, samples));
        EXPECT_FALSE(rig->sampleCurrentSkin(&visit, std::array<unsigned short, 2>{ 0, 0 }, subsetSamples, &subset));
        EXPECT_FALSE(rig->sampleCurrentSkin(&visit, std::array<unsigned short, 1>{ 5 }, subsetSamples, &subset));
    }

    TEST_F(RigGeometryTest, SnapshotWorldGeometryDoesNotTouchAnyVBO)
    {
        source->setUseVertexBufferObjects(true);
        osg::ref_ptr<osg::VertexBufferObject> sourceVbo = new osg::VertexBufferObject;
        positions->setVertexBufferObject(sourceVbo);
        normals->setVertexBufferObject(sourceVbo);
        tangents->setVertexBufferObject(sourceVbo);
        rig->setSourceGeometry(source);

        const unsigned initialDataCount = sourceVbo->getNumBufferData();
        ASSERT_GT(initialDataCount, 0u);

        osg::NodePath path{ skeleton.get(), rig.get() };
        const auto boneWorld = [](std::string_view) -> std::optional<osg::Matrixf> {
            return osg::Matrixf::translate(5.f, 2.f, -3.f);
        };
        for (const bool positionsOnly : { true, false })
        {
            osg::ref_ptr<osg::Geometry> snapped = rig->snapshotWorldGeometry(path, boneWorld, positionsOnly, true);
            ASSERT_NE(snapped, nullptr);
            ASSERT_NE(snapped->getVertexArray(), nullptr);
            EXPECT_NE(snapped->getVertexArray()->getBufferObject(), sourceVbo.get());
            if (!positionsOnly)
            {
                ASSERT_NE(snapped->getNormalArray(), nullptr);
                EXPECT_NE(snapped->getNormalArray()->getBufferObject(), sourceVbo.get());
                ASSERT_NE(snapped->getTexCoordArray(7), nullptr);
                EXPECT_NE(snapped->getTexCoordArray(7)->getBufferObject(), sourceVbo.get());
            }
            EXPECT_EQ(sourceVbo->getNumBufferData(), initialDataCount);
        }
        EXPECT_EQ(sourceVbo->getNumBufferData(), initialDataCount);
    }

    TEST_F(RigGeometryTest, BonePoseOverridesBumpSkeletonStructureVersion)
    {
        ASSERT_NE(frame(1), nullptr);
        const unsigned int beforeSet = skeleton->getStructureVersion();
        SceneUtil::RigGeometry::BonePoseOverrides overrides;
        overrides.emplace("bone", SceneUtil::RigGeometry::BonePoseOverride{ "bone", osg::Matrixf::identity() });
        rig->setBonePoseOverrides(std::move(overrides));
        EXPECT_GT(skeleton->getStructureVersion(), beforeSet);

        ASSERT_NE(frame(2), nullptr);
        const unsigned int beforeClear = skeleton->getStructureVersion();
        rig->clearBonePoseOverrides();
        EXPECT_GT(skeleton->getStructureVersion(), beforeClear);
    }

    TEST_F(RigGeometryTest, SkinningSkipsNonVec3NormalArraySafely)
    {
        osg::ref_ptr<osg::Vec3bArray> byteNormals = new osg::Vec3bArray;
        byteNormals->push_back(osg::Vec3b(0, 127, 0));
        source->setNormalArray(byteNormals, osg::Array::BIND_PER_VERTEX);
        rig->setSourceGeometry(source);
        bone->setMatrix(osg::Matrix::translate(3, 4, 5));

        auto* drawn = frame(1);
        ASSERT_NE(drawn, nullptr);
        const auto* outVerts = dynamic_cast<const osg::Vec3Array*>(drawn->getVertexArray());
        ASSERT_NE(outVerts, nullptr);
        ASSERT_EQ(outVerts->size(), 1u);
        EXPECT_EQ((*outVerts)[0], osg::Vec3f(4, 4, 5));
    }

    TEST_F(RigGeometryTest, BoneHelpersIgnoreOutOfRangeBoneIndices)
    {
        for (const auto& p : { osg::Vec3(0, 1, 0), osg::Vec3(0, 0, 0) })
        {
            positions->push_back(p);
            normals->push_back(osg::Vec3(0, 0, 1));
            tangents->push_back(osg::Vec4(1, 0, 0, 1));
        }
        source->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        rig->setSourceGeometry(source);
        rig->setInfluences({ { { 99, 1.f } }, { { 0, 1.f } }, { { 99, .4f }, { 0, .6f } } });

        const auto maxX = rig->getBoneLocalMaxX("bone");
        ASSERT_TRUE(maxX.has_value());
        EXPECT_FLOAT_EQ(*maxX, 0.f);
        rig->slimAroundBones({ { "bone", 0.5f } });
        rig->removeTrianglesOfBones({ "bone" });
        rig->retainTrianglesOfBones({ "bone" });
    }

    struct BatchCullVisitor : osgUtil::CullVisitor
    {
        std::vector<osg::Drawable*> drawables;
        BatchCullVisitor()
        {
            setCullingMode(osg::CullSettings::NO_CULLING);
            setStateGraph(new osgUtil::StateGraph);
            setRenderStage(new osgUtil::RenderStage);
            pushViewport(new osg::Viewport(0, 0, 64, 64));
            pushProjectionMatrix(new osg::RefMatrix);
            pushModelViewMatrix(new osg::RefMatrix, osg::Transform::ABSOLUTE_RF);
        }
        using osgUtil::CullVisitor::apply;
        void apply(osg::Node& n) override { traverse(n); }
        void apply(osg::Group& g) override { traverse(g); }
        void apply(osg::Transform& t) override { traverse(t); }
        void apply(osg::Drawable& d) override { drawables.push_back(&d); }
    };

    TEST_F(RigGeometryTest, DynamicSkinBatchRejectsStateSetWithCallbacks)
    {
        auto makeTriangleRig = [&] {
            for (const auto& p : { osg::Vec3(0, 1, 0), osg::Vec3(0, 0, 1) })
            {
                positions->push_back(p);
                normals->push_back(osg::Vec3(0, 1, 0));
                tangents->push_back(osg::Vec4(1, 0, 0, 1));
            }
            source->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
            osg::ref_ptr<osg::StateSet> mat = new osg::StateSet;
            mat->setTextureAttribute(0, new osg::Texture2D);
            source->setStateSet(mat);
            rig->setSourceGeometry(source);
            rig->setInfluences({ { { 0, 1.f } }, { { 0, 1.f } }, { { 0, 1.f } } });
        };

        auto runFrame = [&](unsigned int n) {
            osgUtil::UpdateVisitor update;
            update.setTraversalNumber(n);
            skeleton->accept(update);
            SceneUtil::RigGeometry::flushParallelSkinning(n);
            osg::ref_ptr<BatchCullVisitor> cull = new BatchCullVisitor;
            cull->setTraversalNumber(n);
            skeleton->accept(*cull);
            return cull->drawables;
        };

        makeTriangleRig();

        // Warm cull on frame 1 so frame 2 queues parallel skinning and builds DynamicSkinBatch.
        runFrame(1);
        const auto batchedDrawables = runFrame(2);
        const auto hasBatchedDrawable = [](const std::vector<osg::Drawable*>& list) {
            return std::any_of(list.begin(), list.end(),
                [](osg::Drawable* d) { return dynamic_cast<SceneUtil::DynamicSkinDrawable*>(d) != nullptr; });
        };
        ASSERT_TRUE(hasBatchedDrawable(batchedDrawables));

        // Attach an UpdateCallback to an otherwise-empty ancestor StateSet; mergeRigStateSetStack
        // must reject the rig rather than silently dropping the callback.
        osg::ref_ptr<osg::StateSet> ancestorSS = new osg::StateSet;
        ancestorSS->setUpdateCallback(new osg::StateSet::Callback);
        skin->setStateSet(ancestorSS);
        skeleton->bumpStructureVersion();

        const auto rejectedAncestor = runFrame(3);
        EXPECT_FALSE(hasBatchedDrawable(rejectedAncestor));
        skin->setStateSet(nullptr);

        // Also verify a callback on the source Geometry StateSet (merged after a non-empty rigSS) rejects batching.
        osg::ref_ptr<osg::StateSet> rigSS = new osg::StateSet;
        rigSS->setTextureAttribute(0, new osg::Texture2D);
        rig->setStateSet(rigSS);
        source->getStateSet()->setEventCallback(new osg::StateSet::Callback);
        skeleton->bumpStructureVersion();

        const auto rejectedGeom = runFrame(4);
        EXPECT_FALSE(hasBatchedDrawable(rejectedGeom));
    }

    TEST_F(RigGeometryTest, CullFastPathInvalidatesWhenZeroMaskChildBecomesVisible)
    {
        for (const auto& p : { osg::Vec3(0, 1, 0), osg::Vec3(0, 0, 1) })
        {
            positions->push_back(p);
            normals->push_back(osg::Vec3(0, 1, 0));
            tangents->push_back(osg::Vec4(1, 0, 0, 1));
        }
        source->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        osg::ref_ptr<osg::StateSet> mat = new osg::StateSet;
        mat->setTextureAttribute(0, new osg::Texture2D);
        source->setStateSet(mat);
        rig->setSourceGeometry(source);
        rig->setInfluences({ { { 0, 1.f } }, { { 0, 1.f } }, { { 0, 1.f } } });

        osg::ref_ptr<osg::Geometry> hiddenChild = new osg::Geometry;
        hiddenChild->setNodeMask(0u);
        skeleton->addChild(hiddenChild);

        auto runFrame = [&](unsigned int n) {
            osgUtil::UpdateVisitor update;
            update.setTraversalNumber(n);
            skeleton->accept(update);
            SceneUtil::RigGeometry::flushParallelSkinning(n);
            osg::ref_ptr<BatchCullVisitor> cull = new BatchCullVisitor;
            cull->setTraversalNumber(n);
            skeleton->accept(*cull);
            return cull->drawables;
        };

        runFrame(1);
        const auto frame2 = runFrame(2);
        EXPECT_EQ(std::find(frame2.begin(), frame2.end(), hiddenChild.get()), frame2.end());

        // Unhide without bumping cullCacheVersion: fast-path observer must detect 0 -> nonZero.
        hiddenChild->setNodeMask(~0u);
        const auto frame3 = runFrame(3);
        EXPECT_NE(std::find(frame3.begin(), frame3.end(), hiddenChild.get()), frame3.end());
    }

    TEST_F(RigGeometryTest, UpdateFastPathInvalidatesWhenZeroMaskChildBecomesVisible)
    {
        for (const auto& p : { osg::Vec3(0, 1, 0), osg::Vec3(0, 0, 1) })
        {
            positions->push_back(p);
            normals->push_back(osg::Vec3(0, 1, 0));
            tangents->push_back(osg::Vec4(1, 0, 0, 1));
        }
        source->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        osg::ref_ptr<osg::StateSet> mat = new osg::StateSet;
        mat->setTextureAttribute(0, new osg::Texture2D);
        source->setStateSet(mat);
        rig->setSourceGeometry(source);
        rig->setInfluences({ { { 0, 1.f } }, { { 0, 1.f } }, { { 0, 1.f } } });

        struct CountingCallback final : osg::NodeCallback
        {
            int count = 0;
            void operator()(osg::Node* node, osg::NodeVisitor* nv) override
            {
                ++count;
                traverse(node, nv);
            }
        };
        osg::ref_ptr<CountingCallback> cb = new CountingCallback;
        osg::ref_ptr<osg::Group> hiddenGroup = new osg::Group;
        hiddenGroup->setUpdateCallback(cb);
        hiddenGroup->setNodeMask(0u);
        skeleton->addChild(hiddenGroup);

        auto runFrame = [&](unsigned int n) {
            osgUtil::UpdateVisitor update;
            update.setTraversalNumber(n);
            skeleton->accept(update);
            SceneUtil::RigGeometry::flushParallelSkinning(n);
            osg::ref_ptr<BatchCullVisitor> cull = new BatchCullVisitor;
            cull->setTraversalNumber(n);
            skeleton->accept(*cull);
        };

        // Frame 1 warms cull; frame 2 builds DynamicSkinBatch; frame 3 caches UpdateProbe fast-path.
        runFrame(1);
        runFrame(2);
        runFrame(3);
        EXPECT_EQ(cb->count, 0);

        // Unhide without bumping cullCacheVersion: UpdateProbe's updateZeroMaskNodes must invalidate immediately.
        hiddenGroup->setNodeMask(~0u);
        runFrame(4);
        EXPECT_EQ(cb->count, 1);
    }

    TEST_F(RigGeometryTest, MultiParentRigGeometryExcludedFromDynamicSkinBatch)
    {
        for (const auto& p : { osg::Vec3(0, 1, 0), osg::Vec3(0, 0, 1) })
        {
            positions->push_back(p);
            normals->push_back(osg::Vec3(0, 1, 0));
            tangents->push_back(osg::Vec4(1, 0, 0, 1));
        }
        source->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        osg::ref_ptr<osg::StateSet> mat = new osg::StateSet;
        mat->setTextureAttribute(0, new osg::Texture2D);
        source->setStateSet(mat);
        rig->setSourceGeometry(source);
        rig->setInfluences({ { { 0, 1.f } }, { { 0, 1.f } }, { { 0, 1.f } } });

        // Attach the same RigGeometry under a second parent beneath the same Skeleton.
        osg::ref_ptr<osg::MatrixTransform> secondParent = new osg::MatrixTransform;
        secondParent->setName("skin_copy");
        secondParent->addChild(rig);
        skeleton->addChild(secondParent);

        auto runFrame = [&](unsigned int n) {
            osgUtil::UpdateVisitor update;
            update.setTraversalNumber(n);
            skeleton->accept(update);
            SceneUtil::RigGeometry::flushParallelSkinning(n);
            osg::ref_ptr<BatchCullVisitor> cull = new BatchCullVisitor;
            cull->setTraversalNumber(n);
            skeleton->accept(*cull);
            return cull->drawables;
        };

        runFrame(1);
        const auto drawables = runFrame(2);
        const bool hasBatchedDrawable = std::any_of(drawables.begin(), drawables.end(),
            [](osg::Drawable* d) { return dynamic_cast<SceneUtil::DynamicSkinDrawable*>(d) != nullptr; });
        EXPECT_FALSE(hasBatchedDrawable);
        EXPECT_GE(drawables.size(), 2u);
    }

    TEST_F(RigGeometryTest, CullFastPathCachesDistinctTraversalMasksAndPreservesBounds)
    {
        for (const auto& p : { osg::Vec3(0, 1, 0), osg::Vec3(0, 0, 1) })
        {
            positions->push_back(p);
            normals->push_back(osg::Vec3(0, 1, 0));
            tangents->push_back(osg::Vec4(1, 0, 0, 1));
        }
        source->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        osg::ref_ptr<osg::StateSet> mat = new osg::StateSet;
        mat->setTextureAttribute(0, new osg::Texture2D);
        source->setStateSet(mat);
        rig->setSourceGeometry(source);
        rig->setInfluences({ { { 0, 1.f } }, { { 0, 1.f } }, { { 0, 1.f } } });

        constexpr osg::Node::NodeMask kEffectBit = 1u << 2;
        osg::ref_ptr<osg::MatrixTransform> effectXform = new osg::MatrixTransform(osg::Matrix::translate(100, 0, 0));
        effectXform->setNodeMask(kEffectBit);
        osg::ref_ptr<osg::Geometry> effectGeom = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> effectVerts = new osg::Vec3Array;
        effectVerts->push_back(osg::Vec3(0, 0, 0));
        effectVerts->push_back(osg::Vec3(1, 0, 0));
        effectVerts->push_back(osg::Vec3(0, 1, 0));
        effectGeom->setVertexArray(effectVerts);
        effectGeom->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        effectGeom->setNodeMask(kEffectBit);
        effectXform->addChild(effectGeom);
        skeleton->addChild(effectXform);

        auto updateAndFlush = [&](unsigned int n) {
            osg::NodeVisitor update(osg::NodeVisitor::UPDATE_VISITOR, osg::NodeVisitor::TRAVERSE_ALL_CHILDREN);
            update.setTraversalNumber(n);
            skeleton->accept(update);
            SceneUtil::RigGeometry::flushParallelSkinning(n);
        };
        auto cullWithMask = [&](unsigned int n, osg::Node::NodeMask mask) {
            osg::ref_ptr<BatchCullVisitor> cull = new BatchCullVisitor;
            cull->setTraversalNumber(n);
            cull->setTraversalMask(mask);
            skeleton->accept(*cull);
            return cull->drawables;
        };

        updateAndFlush(1);
        cullWithMask(1, ~0u);

        updateAndFlush(2);
        const auto mainPass = cullWithMask(2, ~0u);
        const auto shadowPass = cullWithMask(2, ~kEffectBit);
        const auto mainPassRepeat = cullWithMask(2, ~0u);

        const auto contains = [](const std::vector<osg::Drawable*>& list, const osg::Drawable* target) {
            return std::find(list.begin(), list.end(), target) != list.end();
        };
        const auto hasBatched = [](const std::vector<osg::Drawable*>& list) {
            return std::any_of(list.begin(), list.end(),
                [](osg::Drawable* d) { return dynamic_cast<SceneUtil::DynamicSkinDrawable*>(d) != nullptr; });
        };

        EXPECT_TRUE(hasBatched(mainPass));
        EXPECT_TRUE(contains(mainPass, effectGeom.get()));
        EXPECT_TRUE(hasBatched(shadowPass));
        EXPECT_FALSE(contains(shadowPass, effectGeom.get()));
        EXPECT_TRUE(hasBatched(mainPassRepeat));
        EXPECT_TRUE(contains(mainPassRepeat, effectGeom.get()));

        // Bounding sphere computed after secondary camera pass must still encompass the excluded effect node.
        skeleton->dirtyBound();
        const osg::BoundingSphere bs = skeleton->computeBound();
        EXPECT_TRUE(bs.valid());
        EXPECT_TRUE(bs.contains(osg::Vec3(100, 0, 0)));
    }

    TEST_F(RigGeometryTest, SkinningIgnoresOutOfRangeBoneAndVertexIndices)
    {
        for (const auto& p : { osg::Vec3(0, 1, 0), osg::Vec3(0, 0, 1) })
        {
            positions->push_back(p);
            normals->push_back(osg::Vec3(0, 1, 0));
            tangents->push_back(osg::Vec4(1, 0, 0, 1));
        }
        source->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        rig->setSourceGeometry(source);
        bone->setMatrix(osg::Matrix::translate(5, 0, 0));

        // Out-of-range bone index 99 mixed with valid bone 0.
        rig->setInfluences({ { { 99, 1.f } }, { { 0, 1.f } }, { { 99, 0.5f }, { 0, 1.f } } });
        auto* drawn1 = frame(1);
        ASSERT_NE(drawn1, nullptr);
        const auto* verts1 = dynamic_cast<const osg::Vec3Array*>(drawn1->getVertexArray());
        ASSERT_NE(verts1, nullptr);
        ASSERT_EQ(verts1->size(), 3u);
        EXPECT_FLOAT_EQ((*verts1)[1].x(), 5.f);
        EXPECT_FLOAT_EQ((*verts1)[2].x(), 5.f);

        // Shrinking mBones via setBoneInfo after setInfluences must rebuild flat influences safely.
        SceneUtil::RigGeometry::BoneInfo bone0;
        bone0.mName = "bone";
        bone0.mInvBindMatrix.makeIdentity();
        bone0.mBoundSphere = osg::BoundingSphere(osg::Vec3(), 2);
        SceneUtil::RigGeometry::BoneInfo bone1 = bone0;
        bone1.mName = "extra";
        rig->setBoneInfo({ bone0, bone1 });
        rig->setInfluences({ { { 1, 1.f } }, { { 0, 1.f } }, { { 0, 1.f } } });
        rig->setBoneInfo({ bone0 });
        auto* drawn2 = frame(2);
        ASSERT_NE(drawn2, nullptr);
        const auto* verts2 = dynamic_cast<const osg::Vec3Array*>(drawn2->getVertexArray());
        ASSERT_NE(verts2, nullptr);
        EXPECT_FLOAT_EQ((*verts2)[1].x(), 5.f);

        // Out-of-range vertex indices (more influence entries than source vertices) must not read/write OOB.
        rig->setInfluences({ { { 0, 1.f } }, { { 0, 1.f } }, { { 0, 1.f } }, { { 0, 1.f } }, { { 0, 1.f } } });
        auto* drawn3 = frame(3);
        ASSERT_NE(drawn3, nullptr);
        const auto* verts3 = dynamic_cast<const osg::Vec3Array*>(drawn3->getVertexArray());
        ASSERT_NE(verts3, nullptr);
        ASSERT_EQ(verts3->size(), 3u);
        EXPECT_FLOAT_EQ((*verts3)[0].x(), 6.f);
    }

    TEST(SkinBatchDrawablesTest, DynamicSkinDrawableGuardsFrameZeroAndWorldEmptyClearsRefs)
    {
        auto snap = std::make_shared<SceneUtil::DynamicSkinDrawable::Snapshot>();
        osg::ref_ptr<SceneUtil::DynamicSkinDrawable> dyn = new SceneUtil::DynamicSkinDrawable(snap, nullptr, ~0u);
        EXPECT_EQ(dyn->reserveBinding(0), nullptr);

        auto* binding = dyn->reserveBinding(1);
        ASSERT_NE(binding, nullptr);
        dyn->publishBinding(*binding, 0);
        EXPECT_EQ(binding->frameTag.load(std::memory_order_acquire), 0u);
        dyn->publishBinding(*binding, 1);
        EXPECT_EQ(binding->frameTag.load(std::memory_order_acquire), 1u);

        osg::ref_ptr<SceneUtil::WorldSkinDrawable> world = new SceneUtil::WorldSkinDrawable;
        EXPECT_EQ(world->acquireWriteSlot(0), nullptr);
        auto* slot = world->acquireWriteSlot(1);
        ASSERT_NE(slot, nullptr);
        slot->materials.emplace_back();
        slot->baseUniforms.push_back(new osg::Uniform("uTest", 1.f));
        world->publishEmptySlot(slot, 1);
        EXPECT_TRUE(slot->materials.empty());
        EXPECT_TRUE(slot->baseUniforms.empty());
        EXPECT_EQ(slot->totalIndices, 0u);
    }

    TEST(PPLightBufferTest, applyUniformsSwitchesBuffersAcrossFrames)
    {
        SceneUtil::PPLightBuffer buffer;
        osg::ref_ptr<osg::StateSet> ss = new osg::StateSet;
        SceneUtil::Light light;
        light.setPosition(osg::Vec4f(1.f, 2.f, 3.f, 1.f));
        light.setDiffuse(osg::Vec4f(1.f, 0.5f, 0.25f, 1.f));

        buffer.clear(0);
        buffer.setLight(0, &light, 100.f);
        buffer.updateCount(0);
        buffer.applyUniforms(0, ss);
        int count0 = -1;
        ASSERT_NE(ss->getUniform("omw_PointLightsCount"), nullptr);
        ASSERT_TRUE(ss->getUniform("omw_PointLightsCount")->get(count0));
        EXPECT_EQ(count0, 1);

        buffer.clear(1);
        buffer.setLight(1, &light, 100.f);
        buffer.setLight(1, &light, 200.f);
        buffer.updateCount(1);
        buffer.applyUniforms(1, ss);
        int count1 = -1;
        ASSERT_NE(ss->getUniform("omw_PointLightsCount"), nullptr);
        ASSERT_TRUE(ss->getUniform("omw_PointLightsCount")->get(count1));
        EXPECT_EQ(count1, 2);
    }

    TEST(OsgaRigGeometryHolderTest, handlesDetachedBodyPartWithoutCrashing)
    {
        osg::ref_ptr<osg::Geometry> srcGeom = new osg::Geometry;
        osg::ref_ptr<SceneUtil::OsgaRigGeometry> osgaRig = new SceneUtil::OsgaRigGeometry;
        osgaRig->setSourceGeometry(srcGeom);

        // Case 1: body part holder with no parents at all.
        osg::ref_ptr<SceneUtil::RigGeometryHolder> holder = new SceneUtil::RigGeometryHolder;
        holder->setSourceRigGeometry(osgaRig);
        holder->setBodyPart(true);

        osg::ref_ptr<SkinVisitor> cull = new SkinVisitor;
        cull->setTraversalNumber(1);
        EXPECT_NO_THROW(holder->accept(*cull));

        // Case 2: body part holder with a MatrixTransform parent that has no parents,
        // and a skeleton attached to the per-frame rig geometry.
        osg::ref_ptr<osg::MatrixTransform> parent = new osg::MatrixTransform;
        parent->addChild(holder);
        osg::ref_ptr<osgAnimation::Skeleton> skel = new osgAnimation::Skeleton;
        holder->getGeometry(0)->setSkeleton(skel);
        holder->getGeometry(1)->setSkeleton(skel);
        cull->setTraversalNumber(2);
        EXPECT_NO_THROW(holder->accept(*cull));
    }

    TEST_F(RigGeometryTest, DISABLED_DenseRestingMeshBenchmark)
    {
        // Opt-in CPU benchmark for the high polygon creature replacements in
        // issue #123. No GPU timing or frame-rate claim is made by this test.
        constexpr unsigned vertices = 40000, frames = 500;
        positions->resize(vertices, osg::Vec3(1, 0, 0));
        normals->resize(vertices, osg::Vec3(0, 1, 0));
        tangents->resize(vertices, osg::Vec4(1, 0, 0, 1));
        rig->setSourceGeometry(source);
        rig->setInfluences(std::vector<SceneUtil::RigGeometry::BoneWeights>(vertices, { { 0, 1.f } }));
        frame(1);
        frame(2);
        const auto start = std::chrono::steady_clock::now();
        for (unsigned n = 3; n < frames + 3; ++n)
            frame(n);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        std::cout << "I123_SKIN_BENCH vertices=" << vertices << " frames=" << frames << " milliseconds=" << ms << '\n';
    }
}
