#include "apps/openmw/mwrender/cutsurface.hpp"
#include "apps/openmw/mwrender/decapitation.hpp"

#include <gtest/gtest.h>
#include <osg/MatrixTransform>
#include <osgUtil/CullVisitor>
#include <osgUtil/IntersectionVisitor>
#include <osgUtil/LineSegmentIntersector>

namespace
{
    class MovingTriangle final : public MWRender::CutSurface
    {
    public:
        MovingTriangle()
        {
            setVertexArray(new osg::Vec3Array(3));
            addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
            setCullingActive(false);
            prepare();
        }

        float mX = 0.f;

        bool pose(osg::Geometry* buffer, unsigned) const override
        {
            auto& points = *static_cast<osg::Vec3Array*>(buffer->getVertexArray());
            points[0].set(mX - 1.f, -1.f, 0.f);
            points[1].set(mX + 1.f, -1.f, 0.f);
            points[2].set(mX, 1.f, 0.f);
            points.dirty();
            buffer->dirtyBound();
            return true;
        }

        bool hit(float x)
        {
            osg::ref_ptr<osgUtil::LineSegmentIntersector> ray
                = new osgUtil::LineSegmentIntersector(osg::Vec3d(x, 0, 1), osg::Vec3d(x, 0, -1));
            osgUtil::IntersectionVisitor visitor(ray);
            accept(visitor);
            if (!ray->containsIntersections())
                return false;
            const auto& path = ray->getIntersections().begin()->nodePath;
            return !path.empty() && path.front() == this;
        }
    };

    class CaptureDraw final : public osgUtil::CullVisitor
    {
    public:
        osg::ref_ptr<osg::Geometry> mDraw;
        using osgUtil::CullVisitor::apply;
        void apply(osg::Geometry& geometry) override { mDraw = &geometry; }
    };

    TEST(CutSurface, DistantHeadCanBePickedUnderScaledBones)
    {
        auto triangle = [] {
            osg::ref_ptr<osg::Geometry> mesh = new osg::Geometry;
            osg::ref_ptr<osg::Vec3Array> points = new osg::Vec3Array;
            points->push_back({ -5, -5, 0 });
            points->push_back({ 5, -5, 0 });
            points->push_back({ 0, 5, 0 });
            mesh->setVertexArray(points);
            mesh->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
            return mesh;
        };
        // A rotated, non-uniformly scaled bone spans the torso and a
        // detached head. Their separation amplifies even a small scale
        // difference when OSG estimates the transformed bounding sphere.
        const auto rotation = osg::Matrix::rotate(osg::DegreesToRadians(45.), 0., 0., 1.);
        const auto frame = rotation * osg::Matrix::scale(1.05, 1., 1.);
        osg::ref_ptr<osg::MatrixTransform> spine = new osg::MatrixTransform(frame);
        osg::ref_ptr<osg::MatrixTransform> head = new osg::MatrixTransform;
        MWRender::DecapitationGeometry cut;
        spine->addChild(triangle());
        spine->addChild(head);
        head->addChild(cut.upper);
        cut.upper->addChild(triangle());
        const osg::Vec3d at(6600, 0, 0);
        head->setMatrix(osg::Matrix::translate(at) * osg::Matrix::inverse(frame));

        const auto pick = [&](double x) {
            osg::ref_ptr<osgUtil::LineSegmentIntersector> ray
                = new osgUtil::LineSegmentIntersector(osg::Vec3d(x, 0, 40), osg::Vec3d(x, 0, -20));
            osgUtil::IntersectionVisitor visitor(ray);
            spine->accept(visitor);
            return ray->containsIntersections();
        };
        EXPECT_TRUE(pick(at.x()));
        EXPECT_FALSE(pick(at.x() + 16));
        cut.upper->setNodeMask(0);
        EXPECT_FALSE(pick(at.x()));
    }

    TEST(CutSurface, IntersectsTheRestoredPoseBeforeFirstCull)
    {
        osg::ref_ptr<MovingTriangle> surface = new MovingTriangle;
        surface->mX = 5.f;
        EXPECT_TRUE(surface->hit(5.f));
        surface->mX = 9.f;
        EXPECT_FALSE(surface->hit(5.f));
        EXPECT_TRUE(surface->hit(9.f));
    }

    TEST(CutSurface, RimFollowsThePosedSkinAndLeavesDistantFoldsClean)
    {
        osg::ref_ptr<MovingTriangle> skin = new MovingTriangle;
        const std::array<osg::Vec3f, 3> contour{ { { -1, -.02f, 0 }, { -1, .02f, 0 }, { 1, 0, 0 } } };
        auto& points = *static_cast<osg::Vec3Array*>(skin->getVertexArray());
        points[0] = contour[0];
        points[1] = contour[1];
        points[2] = osg::Vec3f(-1, 0, -2);
        osg::ref_ptr<MWRender::CutRim> rim = new MWRender::CutRim;
        // The same plane also crosses an unrelated patch elsewhere.
        const osg::Vec3f u(1, 0, 0), v(0, 1, 0);
        rim->add(*skin, osg::Matrixd::translate(10, 0, 0), contour, {}, u, v, 1.f, .75f);
        EXPECT_EQ(rim->getVertexArray()->getNumElements(), 0u);
        rim->add(*skin, {}, contour, {}, u, v, 1.f, .75f);
        const auto& uv = *static_cast<const osg::Vec2Array*>(rim->getTexCoordArray(0));
        ASSERT_EQ(uv.size(), 3u);
        EXPECT_NEAR(uv[0].x(), uv[1].x(), .01f);
        EXPECT_FLOAT_EQ(uv[0].y(), 0.f);
        EXPECT_GT(uv[2].y(), 1.f);

        // Drive the draw buffers directly without a game settings manager.
        rim->prepare();
        osg::ref_ptr<CaptureDraw> visitor = new CaptureDraw;
        for (unsigned frame : { 1u, 2u, 3u })
        {
            skin->mX = float(frame * 5);
            visitor->setTraversalNumber(frame);
            rim->CutSurface::accept(*visitor);
            ASSERT_TRUE(visitor->mDraw);
            const auto& posed = *static_cast<const osg::Vec3Array*>(visitor->mDraw->getVertexArray());
            EXPECT_FLOAT_EQ(posed[0].x(), skin->mX - 1.f);
            EXPECT_FLOAT_EQ(posed[1].x(), skin->mX + 1.f);
        }
        osg::ref_ptr<osgUtil::LineSegmentIntersector> ray
            = new osgUtil::LineSegmentIntersector(osg::Vec3d(15, 0, 1), osg::Vec3d(15, 0, -1));
        osgUtil::IntersectionVisitor pick(ray);
        // The rim is cosmetic. Even a query between two culls must not
        // advance the skin's draw slot or sample a different animation pose.
        skin->mX = 25.f;
        rim->accept(pick);
        skin->accept(*visitor);
        ASSERT_TRUE(visitor->mDraw);
        EXPECT_FLOAT_EQ(visitor->mDraw->getBoundingBox().center().x(), 15.f);
        skin->mX = 15.f;
        EXPECT_FALSE(ray->containsIntersections());
        EXPECT_TRUE(skin->hit(15.f));
    }

    TEST(CutSurface, QueryAfterMotionLeavesBothDrawBuffersIntact)
    {
        osg::ref_ptr<MovingTriangle> surface = new MovingTriangle;
        osg::ref_ptr<CaptureDraw> visitor = new CaptureDraw;
        surface->mX = 3.f;
        visitor->setTraversalNumber(6);
        surface->accept(*visitor);
        const auto first = visitor->mDraw;
        ASSERT_TRUE(first);
        surface->mX = 8.f;
        visitor->setTraversalNumber(7);
        surface->accept(*visitor);
        ASSERT_TRUE(visitor->mDraw);
        ASSERT_NE(first, visitor->mDraw);

        surface->mX = 12.f;
        EXPECT_FALSE(surface->hit(8.f));
        EXPECT_TRUE(surface->hit(12.f));
        EXPECT_FLOAT_EQ(first->getBoundingBox().center().x(), 3.f);
        EXPECT_FLOAT_EQ(visitor->mDraw->getBoundingBox().center().x(), 8.f);
    }

    TEST(CutSurface, QueryOnCutRimDoesNotMutateSkinDrawBufferOrFreezeRim)
    {
        osg::ref_ptr<MovingTriangle> skin = new MovingTriangle;
        const std::array<osg::Vec3f, 3> contour{ { { -1, -.02f, 0 }, { -1, .02f, 0 }, { 1, 0, 0 } } };
        auto& points = *static_cast<osg::Vec3Array*>(skin->getVertexArray());
        points[0] = contour[0];
        points[1] = contour[1];
        points[2] = osg::Vec3f(-1, 0, -2);
        osg::ref_ptr<MWRender::CutRim> rim = new MWRender::CutRim;
        rim->add(*skin, {}, contour, {}, osg::Vec3f(1, 0, 0), osg::Vec3f(0, 1, 0), 1.f, 0.f);
        rim->prepare();

        osg::ref_ptr<CaptureDraw> cull = new CaptureDraw;
        skin->mX = 5.f;
        cull->setTraversalNumber(1);
        rim->CutSurface::accept(*cull);
        ASSERT_TRUE(cull->mDraw);
        const auto rimFrame1 = cull->mDraw;
        EXPECT_FLOAT_EQ((*static_cast<const osg::Vec3Array*>(rimFrame1->getVertexArray()))[0].x(), 4.f);
        skin->accept(*cull);
        ASSERT_TRUE(cull->mDraw);
        const auto skinFrame1 = cull->mDraw;
        EXPECT_FLOAT_EQ(skinFrame1->getBoundingBox().center().x(), 5.f);

        // Move the skin and run a query against the CutRim via CutSurface::accept (sQuery path).
        skin->mX = 15.f;
        osg::ref_ptr<osgUtil::LineSegmentIntersector> ray
            = new osgUtil::LineSegmentIntersector(osg::Vec3d(15, 0, 1), osg::Vec3d(15, 0, -1));
        osgUtil::IntersectionVisitor pick(ray);
        rim->CutSurface::accept(pick);

        // The sQuery path must not overwrite the live frame 1 draw buffers.
        EXPECT_FLOAT_EQ(skinFrame1->getBoundingBox().center().x(), 5.f);
        EXPECT_FLOAT_EQ((*static_cast<const osg::Vec3Array*>(rimFrame1->getVertexArray()))[0].x(), 4.f);

        // Next cull frame must still advance the CutRim to x = 15 (not frozen by sQuery).
        cull->setTraversalNumber(2);
        rim->CutSurface::accept(*cull);
        ASSERT_TRUE(cull->mDraw);
        EXPECT_FLOAT_EQ((*static_cast<const osg::Vec3Array*>(cull->mDraw->getVertexArray()))[0].x(), 14.f);
    }

    TEST(CutSurface, CutRimHandlesSelfReferenceAndInvalidSkinArraysSafely)
    {
        osg::ref_ptr<osg::Geometry> skin = new osg::Geometry;
        const std::array<osg::Vec3f, 3> contour{ { { -1, -.02f, 0 }, { -1, .02f, 0 }, { 1, 0, 0 } } };
        osg::ref_ptr<osg::Vec3Array> points = new osg::Vec3Array;
        points->push_back(contour[0]);
        points->push_back(contour[1]);
        points->push_back(osg::Vec3f(-1, 0, -2));
        skin->setVertexArray(points);
        skin->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));

        osg::ref_ptr<MWRender::CutRim> rim = new MWRender::CutRim;
        rim->add(*skin, {}, contour, {}, osg::Vec3f(1, 0, 0), osg::Vec3f(0, 1, 0), 1.f, 0.f);
        rim->prepare();

        // Replacing the skin vertex array with a shorter array or non-Vec3Array must fail safely:
        // drawBuffer falls back to the un-updated buffer without crashing or out-of-bounds reads,
        // and pickBuffer (IntersectionVisitor) returns no hit.
        skin->setVertexArray(new osg::Vec2Array(3));
        osg::ref_ptr<CaptureDraw> cull = new CaptureDraw;
        cull->setTraversalNumber(1);
        rim->CutSurface::accept(*cull);
        EXPECT_TRUE(cull->mDraw);
        {
            osg::ref_ptr<osgUtil::LineSegmentIntersector> ray
                = new osgUtil::LineSegmentIntersector(osg::Vec3d(-1, 0, 1), osg::Vec3d(-1, 0, -1));
            osgUtil::IntersectionVisitor pick(ray);
            rim->CutSurface::accept(pick);
            EXPECT_FALSE(ray->containsIntersections());
        }

        skin->setVertexArray(new osg::Vec3Array(1));
        cull->mDraw = nullptr;
        cull->setTraversalNumber(2);
        rim->CutSurface::accept(*cull);
        EXPECT_TRUE(cull->mDraw);
        {
            osg::ref_ptr<osgUtil::LineSegmentIntersector> ray
                = new osgUtil::LineSegmentIntersector(osg::Vec3d(-1, 0, 1), osg::Vec3d(-1, 0, -1));
            osgUtil::IntersectionVisitor pick(ray);
            rim->CutSurface::accept(pick);
            EXPECT_FALSE(ray->containsIntersections());
        }

        // Self-referencing CutRim::add must be ignored safely without infinite loop or deadlock.
        osg::ref_ptr<MWRender::CutRim> selfRim = new MWRender::CutRim;
        selfRim->setVertexArray(points);
        selfRim->add(*selfRim, {}, contour, {}, osg::Vec3f(1, 0, 0), osg::Vec3f(0, 1, 0), 1.f, 0.f);
        selfRim->prepare();
        cull->mDraw = nullptr;
        cull->setTraversalNumber(3);
        selfRim->CutSurface::accept(*cull);
        EXPECT_TRUE(cull->mDraw);
    }
}
