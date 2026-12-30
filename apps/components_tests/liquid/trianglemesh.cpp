#include <components/liquid/trianglemesh.hpp>
#include <gtest/gtest.h>

namespace
{
    using namespace Liquid;
    // Two sleeves with a clear strip of air between them.
    constexpr float front = 40.f;
    const Triangle geometry[] = {
        { { front, 2, -12 }, { front, 2, 12 }, { front, 14, 0 } },
        { { front, -2, -12 }, { front, -2, 12 }, { front, -14, 0 } },
        { { 65, 2, -12 }, { 65, 2, 12 }, { 65, 14, 0 } },
    };

    TEST(LiquidMesh, GapAndGrazingEdge)
    {
        for (float r : { 0.f, 1.f })
        {
            EXPECT_FALSE(intersectMesh(geometry, { 0, 0, 0 }, { 90, 0, 0 }, r));
            EXPECT_FALSE(intersectMesh(geometry, { 0, 4, 0 }, { 38, 4, 0 }, r));
            const auto hit = intersectMesh(geometry, { 0, 4, 0 }, { 90, 4, 0 }, r);
            ASSERT_TRUE(hit);
            EXPECT_NEAR(hit->point.x(), front, .001f);
            EXPECT_NEAR(hit->normal.x(), -1.f, .001f);
            EXPECT_NEAR(hit->fraction, (front - r) / 90, .0001f);
        }
        const auto edge = intersectMesh(geometry, { 0, 1.3, 0 }, { 90, 1.3, 0 }, 1.f);
        ASSERT_TRUE(edge);
        EXPECT_NEAR(edge->point.x(), front, .001f);
        EXPECT_NEAR(edge->point.y(), 2.f, .001f);
        EXPECT_LT(edge->fraction, front / 90.f);
    }

    TEST(LiquidMesh, BackfaceAndPoseChange)
    {
        auto shifted = geometry[0];
        for (float r : { 0.f, 2.f })
        {
            const auto hit = intersectMesh({ &shifted, 1 }, { 52, 5, 0 }, { 20, 5, 0 }, r);
            ASSERT_TRUE(hit);
            EXPECT_NEAR(hit->point.x(), front, .001f);
            EXPECT_NEAR(hit->normal.x(), 1.f, .001f);
        }
        shifted.a.y() += 24;
        shifted.b.y() += 24;
        shifted.c.y() += 24;
        EXPECT_FALSE(intersectMesh({ &shifted, 1 }, { 52, 5, 0 }, { 20, 5, 0 }, 2.f));
        EXPECT_TRUE(intersectMesh({ &shifted, 1 }, { 52, 29, 0 }, { 20, 29, 0 }, 2.f));
    }
}
