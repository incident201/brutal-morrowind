#include <components/liquid/trianglemesh.hpp>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>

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

    TEST(LiquidMesh, BoundsDoNotMixPartsOrRoundInwards)
    {
        std::vector<osg::BoundingBox> blocks;
        std::array<Triangle, trianglesPerBlock + 1> faces;
        for (unsigned part = 0; part < 4; ++part)
        {
            for (unsigned i = 0; i < faces.size(); ++i)
            {
                const Vec offset(-407.f + 13.125f * part, .75f * i, i % 2 ? .003f : -.003f);
                faces[i] = { offset, offset + Vec(2, 1, 0), offset - Vec(.007f, .05f, .003f) };
            }
            const auto start = blocks.size();
            appendBlockBounds(faces, blocks);
            ASSERT_EQ(blocks.size(), start + 2);
            for (unsigned k = 0; k < 2; ++k)
            {
                osg::BoundingBox expected;
                for (unsigned i = k * trianglesPerBlock;
                     i < std::min<unsigned>(faces.size(), (k + 1) * trianglesPerBlock); ++i)
                {
                    expected.expandBy(faces[i].a);
                    expected.expandBy(faces[i].b);
                    expected.expandBy(faces[i].c);
                }
                EXPECT_EQ(blocks[start + k]._min, expected._min);
                EXPECT_EQ(blocks[start + k]._max, expected._max);
            }
        }
    }

    TEST(LiquidMesh, BlockFilterPreservesFirstHitAndPartialTail)
    {
        std::vector<Triangle> triangles;
        std::vector<osg::BoundingBox> blocks;
        for (int i = -61; i < 62; ++i)
        {
            const Vec offset(i % 3, 5.f * i, 0);
            const auto& t = geometry[0];
            triangles.push_back({ t.a + offset, t.b + offset, t.c + offset });
        }
        appendBlockBounds(triangles, blocks);
        for (float r : { 0.f, .2f, 1.5f })
            for (float y = -312.f; y < 322.f; y += 1.25f)
            {
                const Vec from(0, y, 0), to(90, y + .5f, 1);
                unsigned checks = 0;
                const auto direct = intersectMesh(triangles, from, to, r);
                const auto filtered = intersectMesh(triangles, from, to, r, blocks, &checks);
                EXPECT_LE(checks, 2 * trianglesPerBlock);
                ASSERT_EQ(bool(direct), bool(filtered));
                if (direct)
                {
                    EXPECT_EQ(direct->point, filtered->point);
                    EXPECT_EQ(direct->normal, filtered->normal);
                    EXPECT_EQ(direct->fraction, filtered->fraction);
                }
            }
    }
    TEST(LiquidMesh, SolidSphereHasAContactEvenAtZeroTravel)
    {
        Vec v(39.3f, 5, 0);
        const auto h = intersectMesh(geometry, v, v, 1);
        ASSERT_TRUE(h);
        EXPECT_FLOAT_EQ(h->point.x(), front);
        EXPECT_LT(h->normal.x(), -.99f);
        EXPECT_FALSE(intersectMesh(geometry, { 39.3f, 0, 0 }, { 39.3f, 0, 0 }, 1));
    }
    TEST(LiquidMesh, MovingSleeveCrossesStationarySphereBetweenSnapshots)
    {
        const Sweep frame{ .02f, 0, 1 };
        const MeshPose pose{ geometry };
        const Vec point(30, 5, 0);
        ASSERT_FALSE(intersectMesh(geometry, point, point, 1));
        auto h = intersectMovingMesh(pose, pose, { -18, 0, 0 }, point, point, 1, frame);
        ASSERT_TRUE(h);
        EXPECT_NEAR(h->fraction, 7.f / 18, .001);
        EXPECT_NEAR(h->point.x(), 29, .001);
        EXPECT_NEAR(h->normal.x(), 1, .001);
        EXPECT_NEAR(h->velocity.x(), 900, .01);
        EXPECT_FALSE(intersectMovingMesh(pose, pose, { -18, 0, 0 }, { 30, 0, 0 }, { 30, 0, 0 }, 1, frame));
        // A ray in an individual pose and the capsule across the gap are
        // both wrong for these two cases.
        EXPECT_FALSE(intersectMovingMesh(pose, pose, { -18, 0, 0 }, point, point, 1, { .02f, 0, .3f }));
        h = intersectMovingMesh(pose, pose, { -18, 0, 0 }, point, point, 1, { .02f, .3f, .6f });
        ASSERT_TRUE(h);
        EXPECT_NEAR(h->fraction, (7.f / 18 - .3f) / .3f, .001);
    }

    TEST(LiquidMesh, SkinUsesVelocityAtTheContactAndRejectsTeleports)
    {
        Triangle first{ { -10, -10, -10 }, { -10, 10, -10 }, { -10, 0, 10 } };
        Triangle second{ { 10, -10, -10 }, { 10, 10, -10 }, { 0, 0, 10 } };
        std::vector<osg::BoundingBox> blocks1, blocks2;
        appendBlockBounds({ &first, 1 }, blocks1);
        appendBlockBounds({ &second, 1 }, blocks2);
        MeshPose a{ { &first, 1 }, blocks1 }, b{ { &second, 1 }, blocks2 };
        unsigned checks = 0;
        auto h = intersectMovingMesh(a, b, {}, {}, {}, 1, { .02f }, &checks);
        ASSERT_TRUE(h);
        EXPECT_EQ(checks, 1);
        EXPECT_GT(h->velocity.x(), 745);
        EXPECT_LT(h->velocity.x(), 770);
        EXPECT_NEAR(h->point.length(), 1, .005);
        EXPECT_GT(h->normal.x(), .93f);
        EXPECT_FALSE(intersectMovingMesh(a, b, { -120, 0, 0 }, { -60, 0, 0 }, { -60, 0, 0 }, 1, { .02f }));
        // At the end of the teleport the body can still overlap.
        EXPECT_TRUE(intersectMovingMesh(a, b, { -120, 0, 0 }, { 5, 0, 0 }, { 5, 0, 0 }, 1, { .02f }));
        EXPECT_FALSE(intersectMovingMesh(a, b, {}, { 0, 20, 0 }, { 0, 20, 0 }, 1, { .02f }, &checks));
        EXPECT_EQ(checks, 1);
    }

    TEST(LiquidMesh, SpheroidAlignsItsNoseAndFitsItsWaistThroughAGap)
    {
        const Spheroid longX{ { 1, 0, 0 }, 4, .5f };
        const Spheroid longY{ { 0, 1, 0 }, 4, .5f };
        const Vec a{ 0, 5, 0 }, b{ 60, 5, 0 };
        auto nose = intersectMesh(geometry, a, b, 1, {}, nullptr, longX);
        ASSERT_TRUE(nose);
        EXPECT_NEAR(nose->point.x(), front, .001);
        EXPECT_NEAR(nose->fraction, 36.f / 60, .0001);
        EXPECT_NEAR(nose->normal.x(), -1, .001);
        EXPECT_FALSE(intersectMesh(geometry, { 0, 0, 0 }, { 50, 0, 0 }, 3, {}, nullptr, longX));
        auto tip = intersectMesh(geometry, { 0, 0, 0 }, { 50, 0, 0 }, 1, {}, nullptr, longY);
        ASSERT_TRUE(tip);
        EXPECT_NEAR(std::abs(tip->point.y()), 2, .001);
        EXPECT_NEAR(tip->point.x(), front, .001);
        const auto side = intersectMesh(geometry, a, b, 1, {}, nullptr, longY);
        ASSERT_TRUE(side);
        EXPECT_NEAR(side->fraction, 39.5f / 60, .0001);
    }

    TEST(LiquidMesh, MovingReceiverPreservesPhysicalVelocityUnderAnisotropicSweep)
    {
        Triangle first{ { -8, -10, -10 }, { -8, 10, -10 }, { -8, 0, 10 } };
        Triangle last{ { 8, -10, -10 }, { 8, 10, -10 }, { 8, 0, 10 } };
        Sweep sweep{ .02f };
        sweep.shape = { { 1, 0, 0 }, 4, .5f };
        auto hit = intersectMovingMesh({ { &first, 1 } }, { { &last, 1 } }, {}, {}, {}, 1, sweep);
        ASSERT_TRUE(hit);
        EXPECT_NEAR(hit->fraction, .25f, .0005);
        EXPECT_NEAR(hit->point.x(), -4, .001);
        EXPECT_NEAR(hit->velocity.x(), 800, .005);
        EXPECT_GT(hit->normal.x(), .999f);
        sweep.shape = { { 1, 0, 0 }, .5f, std::sqrt(2.f) };
        hit = intersectMovingMesh({ { &first, 1 } }, { { &last, 1 } }, {}, {}, {}, 1, sweep);
        ASSERT_TRUE(hit);
        EXPECT_NEAR(hit->fraction, 7.5f / 16.f, .0005);
        EXPECT_NEAR(hit->point.x(), -.5f, .001);
    }

}
