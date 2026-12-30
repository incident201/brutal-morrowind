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
}
