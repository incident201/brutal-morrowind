#include <apps/openmw/mwrender/objectpaging.hpp>

#include <components/esm/util.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadstat.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace MWRender
{
    namespace
    {
        // Independent oracle: the full-cache predicate used before key lookup.
        std::vector<ChunkId> scan(const std::vector<ChunkId>& keys, const osg::Vec2f& position)
        {
            std::vector<ChunkId> result;
            for (const auto& [center, size, active] : keys)
            {
                const float halfSize = size / 2;
                if (active && position.x() >= center.x() - halfSize && position.y() >= center.y() - halfSize
                    && position.x() <= center.x() + halfSize && position.y() <= center.y() + halfSize)
                    result.emplace_back(center, size, active);
            }
            return result;
        }

        TEST(PagingChunkTest, IncludesEveryChunkTouchingACellCorner)
        {
            std::vector<ChunkId> expected;
            for (const float size : { 1.f, 0.5f, 0.25f, 0.125f })
                for (const int x : { -1, 1 })
                    for (const int y : { -1, 1 })
                        expected.emplace_back(osg::Vec2f(x * size / 2, y * size / 2), size, true);
            std::sort(expected.begin(), expected.end());
            EXPECT_EQ(getContainingActiveGridChunks(osg::Vec2f(0, 0)), expected);
        }

        TEST(PagingChunkTest, FloorsNegativeCoordinates)
        {
            std::vector<ChunkId> expected{
                { osg::Vec2f(-0.5f, -0.5f), 1.f, true },
                { osg::Vec2f(-0.25f, -0.25f), 0.5f, true },
                { osg::Vec2f(-0.125f, -0.125f), 0.25f, true },
                { osg::Vec2f(-0.0625f, -0.0625f), 0.125f, true },
            };
            std::sort(expected.begin(), expected.end());
            EXPECT_EQ(getContainingActiveGridChunks(osg::Vec2f(-0.1f, -0.1f)), expected);
        }

        TEST(PagingChunkTest, MatchesFullScanForSparseCachesEdgesAndLargeCoordinates)
        {
            std::mt19937 random(7610);
            std::vector<ChunkId> keys;
            std::vector<osg::Vec2f> positions;
            for (const float origin : { -1048576.f, -12.f, 0.f, 12.f, 1048576.f, 16777216.f })
                for (const float size : { 1.f, 0.5f, 0.25f, 0.125f })
                    for (int x = -3; x <= 3; ++x)
                        for (int y = -3; y <= 3; ++y)
                        {
                            const osg::Vec2f center(origin + (x + 0.5f) * size, origin + (y + 0.5f) * size);
                            if (random() % 3 != 0)
                                keys.emplace_back(center, size, true);
                            keys.emplace_back(center, size, false);
                            positions.push_back(center);
                            for (const int dx : { -1, 1 })
                                for (const int dy : { -1, 1 })
                                {
                                    const osg::Vec2f edge(center.x() + dx * size / 2, center.y() + dy * size / 2);
                                    positions.push_back(edge);
                                    positions.emplace_back(
                                        std::nextafter(edge.x(), -std::numeric_limits<float>::infinity()), edge.y());
                                    positions.emplace_back(
                                        std::nextafter(edge.x(), std::numeric_limits<float>::infinity()), edge.y());
                                }
                        }
            keys.emplace_back(osg::Vec2f(0, 0), 16.f, false);
            std::sort(keys.begin(), keys.end());
            keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
            std::uniform_real_distribution<float> distribution(-20, 20);
            for (int i = 0; i < 1000; ++i)
                positions.emplace_back(distribution(random), distribution(random));

            for (const osg::Vec2f& position : positions)
            {
                std::vector<ChunkId> found;
                for (const ChunkId& candidate : getContainingActiveGridChunks(position))
                    if (std::binary_search(keys.begin(), keys.end(), candidate))
                        found.push_back(candidate);
                ASSERT_EQ(found, scan(keys, position)) << position.x() << ", " << position.y();
            }
        }

        TEST(PagingChunkTest, RejectsNonFinitePositions)
        {
            const float nan = std::numeric_limits<float>::quiet_NaN();
            const float infinity = std::numeric_limits<float>::infinity();
            EXPECT_TRUE(getContainingActiveGridChunks(osg::Vec2f(nan, 0)).empty());
            EXPECT_TRUE(getContainingActiveGridChunks(osg::Vec2f(0, infinity)).empty());
        }

        class TestObjectPaging : public ObjectPaging
        {
        public:
            explicit TestObjectPaging(ESM::RefId worldspace = ESM::Cell::sDefaultWorldspaceId)
                : ObjectPaging(nullptr, worldspace)
            {
            }

            CacheType& cache() { return *mCache; }
        };

        TEST(ObjectPagingInvalidationTest, RemovesOnlyIntersectingActiveChunksIncludingNullValues)
        {
            TestObjectPaging paging;
            const ChunkId active{ osg::Vec2f(0.5f, 0.5f), 1.f, true };
            const ChunkId adjacent{ osg::Vec2f(1.5f, 0.5f), 1.f, true };
            const ChunkId distant{ osg::Vec2f(0.5f, 0.5f), 1.f, false };
            const ChunkId coarse{ osg::Vec2f(0, 0), 16.f, false };
            paging.cache().addEntryToObjectCache(active, nullptr);
            paging.cache().addEntryToObjectCache(adjacent, nullptr);
            paging.cache().addEntryToObjectCache(distant, nullptr);
            paging.cache().addEntryToObjectCache(coarse, nullptr);

            EXPECT_TRUE(paging.blacklistObject(ESM::REC_STAT, { 1, 0 }, osg::Vec3f(8192, 4096, 0), { 0, 0 }));
            EXPECT_FALSE(paging.cache().getRefFromObjectCacheOrNone(active).has_value());
            EXPECT_FALSE(paging.cache().getRefFromObjectCacheOrNone(adjacent).has_value());
            EXPECT_TRUE(paging.cache().getRefFromObjectCacheOrNone(distant).has_value());
            EXPECT_TRUE(paging.cache().getRefFromObjectCacheOrNone(coarse).has_value());
        }

        TEST(ObjectPagingInvalidationTest, ClampsPositionToTheReferencedCell)
        {
            TestObjectPaging paging;
            const ChunkId chunk{ osg::Vec2f(-0.0625f, -0.9375f), 0.125f, true };
            paging.cache().addEntryToObjectCache(chunk, nullptr);
            EXPECT_TRUE(paging.blacklistObject(ESM::REC_STAT, { 1, 0 }, osg::Vec3f(100000, -100000, 0), { -1, -1 }));
            EXPECT_EQ(paging.cache().getStats().mSize, 0u);
        }

        TEST(ObjectPagingInvalidationTest, UsesTheWorldspacesCellSize)
        {
            const ESM::RefId worldspace = ESM::RefId::stringRefId("test-worldspace");
            TestObjectPaging paging(worldspace);
            const ChunkId chunk{ osg::Vec2f(4.25f, -2.75f), 0.5f, true };
            paging.cache().addEntryToObjectCache(chunk, nullptr);
            const float cellSize = static_cast<float>(ESM::getCellSize(worldspace));
            EXPECT_TRUE(paging.blacklistObject(
                ESM::REC_STAT, { 1, 0 }, osg::Vec3f(4.25f * cellSize, -2.75f * cellSize, 0), { 4, -3 }));
            EXPECT_EQ(paging.cache().getStats().mSize, 0u);
        }

        TEST(ObjectPagingInvalidationTest, PreservesTypeAndRepeatedReferenceGuards)
        {
            TestObjectPaging paging;
            const ChunkId chunk{ osg::Vec2f(0.5f, 0.5f), 1.f, true };
            const osg::Vec3f position(4096, 4096, 0);
            paging.cache().addEntryToObjectCache(chunk, nullptr);
            EXPECT_FALSE(paging.blacklistObject(ESM::REC_NPC_, { 1, 0 }, position, { 0, 0 }));
            EXPECT_EQ(paging.cache().getStats().mSize, 1u);
            EXPECT_TRUE(paging.blacklistObject(ESM::REC_STAT, { 1, 0 }, position, { 0, 0 }));
            paging.cache().addEntryToObjectCache(chunk, nullptr);
            EXPECT_FALSE(paging.blacklistObject(ESM::REC_STAT, { 1, 0 }, position, { 0, 0 }));
            EXPECT_EQ(paging.cache().getStats().mSize, 1u);
        }

        TEST(ObjectPagingInvalidationTest, ReturnsFalseForExpiredChunksAndDefersWhileLocked)
        {
            TestObjectPaging paging;
            const ChunkId chunk{ osg::Vec2f(0.5f, 0.5f), 1.f, true };
            const osg::Vec3f position(4096, 4096, 0);
            paging.cache().addEntryToObjectCache(chunk, nullptr, 1);
            paging.cache().update(3, 1);
            EXPECT_FALSE(paging.blacklistObject(ESM::REC_STAT, { 1, 0 }, position, { 0, 0 }));

            paging.cache().addEntryToObjectCache(chunk, nullptr);
            paging.clear();
            EXPECT_FALSE(paging.blacklistObject(ESM::REC_STAT, { 2, 0 }, position, { 0, 0 }));
            EXPECT_EQ(paging.cache().getStats().mSize, 1u);
            EXPECT_TRUE(paging.unlockCache());
            EXPECT_EQ(paging.cache().getStats().mSize, 0u);
        }

        TEST(ObjectPagingInvalidationTest, EnableObjectStillInvalidatesCoarseAndInactiveChunks)
        {
            TestObjectPaging paging;
            const ChunkId chunk{ osg::Vec2f(0, 0), 16.f, false };
            paging.cache().addEntryToObjectCache(chunk, nullptr);
            EXPECT_TRUE(paging.enableObject(ESM::REC_STAT, { 1, 0 }, osg::Vec3f(4096, 4096, 0), { 0, 0 }, false));
            EXPECT_EQ(paging.cache().getStats().mSize, 0u);
        }
    }
}
