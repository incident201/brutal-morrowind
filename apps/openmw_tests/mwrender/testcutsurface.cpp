#include "apps/openmw/mwrender/cutsurface.hpp"

#include <gtest/gtest.h>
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

    TEST(CutSurface, IntersectsTheRestoredPoseBeforeFirstCull)
    {
        osg::ref_ptr<MovingTriangle> surface = new MovingTriangle;
        surface->mX = 5.f;
        EXPECT_TRUE(surface->hit(5.f));
        surface->mX = 9.f;
        EXPECT_FALSE(surface->hit(5.f));
        EXPECT_TRUE(surface->hit(9.f));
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
}
