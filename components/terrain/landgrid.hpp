#ifndef OPENMW_COMPONENTS_TERRAIN_LANDGRID_H
#define OPENMW_COMPONENTS_TERRAIN_LANDGRID_H

#include <cstddef>

namespace Terrain
{
    // LAND alternates diagonals in a diamond pattern. A clipped navigation
    // tile keeps the phase of the original cell, even at an odd grid offset.
    constexpr bool hasNorthWestDiagonal(std::size_t x, std::size_t y)
    {
        return (x + y) % 2 != 0;
    }

    // Row-major height samples, facing up in game coordinates.
    template <class Emit>
    void forEachLandTriangle(
        std::size_t width, std::size_t height, std::size_t minX, std::size_t minY, Emit emit)
    {
        for (std::size_t y = 0; y + 1 < height; ++y)
            for (std::size_t x = 0; x + 1 < width; ++x)
            {
                const auto sw = x + y * width;
                const auto se = sw + 1;
                const auto nw = sw + width;
                const auto ne = nw + 1;
                if (hasNorthWestDiagonal(minX + x, minY + y))
                {
                    emit(sw, se, nw);
                    emit(se, ne, nw);
                }
                else
                {
                    emit(sw, se, ne);
                    emit(sw, ne, nw);
                }
            }
    }

    // u and v are distances from the south-west corner in grid units.
    constexpr float interpolateLandHeight(std::size_t x, std::size_t y, float u, float v,
        float sw, float se, float nw, float ne)
    {
        if (hasNorthWestDiagonal(x, y))
            return u + v <= 1 ? sw + u * (se - sw) + v * (nw - sw)
                              : ne + (1 - u) * (nw - ne) + (1 - v) * (se - ne);
        return u >= v ? sw + u * (se - sw) + v * (ne - se)
                      : sw + u * (ne - nw) + v * (nw - sw);
    }
}

#endif
