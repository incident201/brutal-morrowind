#include "apps/openmw/mwrender/releasedequipmentcapture.hpp"

#include <gtest/gtest.h>
#include <osg/MatrixTransform>

namespace
{
    TEST(ReleasedEquipment, captureIncludesTheTransformOfADistantMaskedActor)
    {
        const auto actorWorld = osg::Matrixd::rotate(.58, osg::Vec3d(0, 0, 1))
            * osg::Matrixd::translate(678.25, 4272.25, 15808.0);
        const auto handLocal = osg::Matrixd::translate(-23.0, -2.0, 83.0);
        const auto shieldLocal = osg::Matrixd::translate(1.0, 2.0, 5.0);
        osg::ref_ptr<osg::MatrixTransform> actor = new osg::MatrixTransform(actorWorld);
        osg::ref_ptr<osg::MatrixTransform> hand = new osg::MatrixTransform(handLocal);
        osg::ref_ptr<osg::MatrixTransform> shield = new osg::MatrixTransform(shieldLocal);
        osg::ref_ptr<osg::Geometry> mesh = new osg::Geometry;
        auto vertices = new osg::Vec3Array;
        vertices->push_back({ -10, 0, 0 });
        vertices->push_back({ 10, 0, 0 });
        vertices->push_back({ 0, 0, 20 });
        mesh->setVertexArray(vertices);
        mesh->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        shield->addChild(mesh);
        hand->addChild(shield);
        actor->addChild(hand);
        actor->setNodeMask(0);

        ESM::ReleasedEquipmentState saved;
        const osg::Matrixf itemRoot(handLocal * actorWorld);
        const std::function<std::optional<osg::Matrixd>(std::string_view)> bones;
        MWRender::ReleasedEquipmentCapture capture(saved, shield, nullptr, itemRoot, bones, actor);
        capture.snapshot();
        ASSERT_EQ(saved.mDrawables.size(), 1);
        const auto& drawable = saved.mDrawables.front();
        const osg::Matrixd residual(drawable.mTransform.data());
        EXPECT_LT((residual.getTrans() - shieldLocal.getTrans()).length(), .002);
        EXPECT_LT(capture.maxWorldVertexError, .001f);
        const auto restored = residual * osg::Matrixd(itemRoot);
        const auto expected = shieldLocal * handLocal * actorWorld;
        for (const auto& vertex : *vertices)
            EXPECT_LT((osg::Vec3d(vertex) * restored - osg::Vec3d(vertex) * expected).length(), .001);
    }
}
