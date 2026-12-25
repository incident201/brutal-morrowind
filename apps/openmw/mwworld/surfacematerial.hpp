#ifndef OPENMW_MWWORLD_SURFACEMATERIAL_H
#define OPENMW_MWWORLD_SURFACEMATERIAL_H

#include <cctype>
#include <span>
#include <string_view>

namespace MWWorld
{
    /// What a missile struck, as far as sticking and sound are concerned.
    enum class SurfaceMaterial
    {
        Unknown,
        Wood,
        Earth,
        Cloth,
        Flesh,
        Stone,
        Metal,
        Ceramic,
    };

    /// Return the filename component after the last '/' or '\\'.
    inline std::string_view surfaceFileName(std::string_view path)
    {
        const std::size_t slash = path.find_last_of("/\\");
        return slash == std::string_view::npos ? path : path.substr(slash + 1);
    }

    /// Visit each contiguous ASCII alphabetic token in text until predicate returns true.
    template <class Fn>
    bool anyAlphaToken(std::string_view text, Fn&& predicate)
    {
        std::size_t i = 0;
        const std::size_t n = text.size();
        while (i < n)
        {
            while (i < n && !std::isalpha(static_cast<unsigned char>(text[i])))
                ++i;
            const std::size_t start = i;
            while (i < n && std::isalpha(static_cast<unsigned char>(text[i])))
                ++i;
            if (i > start && predicate(text.substr(start, i - start)))
                return true;
        }
        return false;
    }

    bool hasSurfaceToken(std::string_view text, std::span<const std::string_view> exact,
        std::span<const std::string_view> prefixes = {});

    /// Return true when path's filename contains an explicit metal material token.
    bool hasMetalSurfaceToken(std::string_view path);

    std::string_view getSurfaceMaterialName(SurfaceMaterial material);

    /// Relative to water. Only clearly identified wooden props can float.
    float propWaterDensity(std::string_view model, std::string_view recordId);

    /// Arrows and bolts stick in wood, earth, cloth and flesh, and glance off the rest.
    bool takesMissiles(SurfaceMaterial material);

    /// Classify by the struck texture, then the model, falling back when neither names a material.
    SurfaceMaterial classifySurface(std::string_view texture, std::string_view model, SurfaceMaterial fallback);
}

#endif
