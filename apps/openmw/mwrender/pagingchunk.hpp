#ifndef OPENMW_MWRENDER_PAGINGCHUNK_H
#define OPENMW_MWRENDER_PAGINGCHUNK_H

#include <osg/Vec2f>

#include <algorithm>
#include <cmath>
#include <tuple>
#include <vector>

namespace MWRender
{
    using ChunkId = std::tuple<osg::Vec2f, float, bool>; // Center, Size, ActiveGrid

    inline std::vector<ChunkId> getContainingActiveGridChunks(const osg::Vec2f& position)
    {
        std::vector<ChunkId> result;
        if (!std::isfinite(position.x()) || !std::isfinite(position.y()))
            return result;
        result.reserve(16);

        // QuadTreeWorld subdivides active-grid chunks to at most one cell. The
        // smallest supported terrain chunk is 1/8 cell; all levels are cell-aligned.
        for (const float size : { 1.f, 0.5f, 0.25f, 0.125f })
        {
            const double x = std::floor(static_cast<double>(position.x()) / size);
            const double y = std::floor(static_cast<double>(position.y()) / size);
            const float halfSize = size / 2;

            // Test neighbours with the original inclusive predicate: a point on
            // a shared edge belongs to both chunks. Double arithmetic preserves
            // fractional offsets before converting the center to the cache key.
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy)
                {
                    const osg::Vec2f center(
                        static_cast<float>((x + dx + 0.5) * size), static_cast<float>((y + dy + 0.5) * size));
                    if (position.x() >= center.x() - halfSize && position.y() >= center.y() - halfSize
                        && position.x() <= center.x() + halfSize && position.y() <= center.y() + halfSize)
                        result.emplace_back(center, size, true);
                }
        }
        std::sort(result.begin(), result.end());
        result.erase(std::unique(result.begin(), result.end()), result.end());
        return result;
    }
}

#endif
