#include "surfacematerial.hpp"

#include <span>
#include <string>
#include <utility>

#include <components/misc/strings/lower.hpp>

// Surface keywords derived from sunspotdark/morrowind-modern-physics
// (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40, apps/openmw/mwworld/materials.cpp), GPLv3.

namespace MWWorld
{
    namespace
    {
        using Keywords = std::pair<SurfaceMaterial, std::span<const std::string_view>>;

        // Hard materials first: they win when a name has both.
        constexpr std::string_view metal[] = { "metal", "iron", "steel", "bronze", "silver", "gold", "dwrv", "dwem" };
        constexpr std::string_view ceramic[] = { "glass", "crystal" };
        constexpr std::string_view stone[] = { "stone", "rock", "brick", "cobble", "marble", "granite", "slate",
            "tile", "plaster", "stucco", "chitin", "bone", "shell", "pave", "ice", "lava", "velothi", "daed", "ruin" };
        constexpr std::string_view wood[] = { "wood", "wd_", "bark", "tree", "log", "plank", "board", "timber",
            "branch", "root", "crate", "barrel", "basket", "wicker", "mushroom", "shroom", "fung" };
        constexpr std::string_view cloth[] = { "straw", "thatch", "hay", "fabric", "cloth", "banner", "rug",
            "carpet", "tapestry", "rope", "leather", "hide", "fur", "sack", "burlap", "canvas", "grain", "pillow",
            "cushion", "bedroll", "blanket", "linen", "wool", "silk" };
        constexpr std::string_view earth[] = { "flora", "moss", "dirt", "mud", "sand", "grass", "soil", "ground",
            "kelp" };
        constexpr Keywords keywords[] = { { SurfaceMaterial::Metal, metal }, { SurfaceMaterial::Ceramic, ceramic },
            { SurfaceMaterial::Stone, stone }, { SurfaceMaterial::Wood, wood }, { SurfaceMaterial::Cloth, cloth },
            { SurfaceMaterial::Earth, earth } };

        SurfaceMaterial byName(std::string_view name)
        {
            if (name.empty())
                return SurfaceMaterial::Unknown;
            const std::string lower = Misc::StringUtils::lowerCase(name);
            // Only the file name: folders such as "textures/" or "meshes/x/" say nothing.
            const std::size_t slash = lower.find_last_of("/\\");
            const std::string_view file = slash == std::string::npos ? std::string_view(lower)
                                                                     : std::string_view(lower).substr(slash + 1);
            for (const auto& [material, words] : keywords)
                for (const std::string_view word : words)
                    if (file.find(word) != std::string_view::npos)
                        return material;
            return SurfaceMaterial::Unknown;
        }
    }

    std::string_view getSurfaceMaterialName(SurfaceMaterial material)
    {
        switch (material)
        {
            case SurfaceMaterial::Wood:
                return "wood";
            case SurfaceMaterial::Earth:
                return "earth";
            case SurfaceMaterial::Cloth:
                return "cloth";
            case SurfaceMaterial::Flesh:
                return "flesh";
            case SurfaceMaterial::Stone:
                return "stone";
            case SurfaceMaterial::Metal:
                return "metal";
            case SurfaceMaterial::Ceramic:
                return "ceramic";
            case SurfaceMaterial::Unknown:
                break;
        }
        return "unknown";
    }

    float propWaterDensity(std::string_view model, std::string_view recordId)
    {
        const auto mesh = byName(model);
        const auto record = byName(recordId);
        if (mesh == SurfaceMaterial::Metal || record == SurfaceMaterial::Metal)
            return 7.8f;
        const auto hasAny = [](std::string_view name, std::span<const std::string_view> words) {
            const auto file = Misc::StringUtils::lowerCase(name.substr(name.find_last_of("/\\") + 1));
            for (const auto word : words)
                if (file.find(word) != std::string::npos)
                    return true;
            return false;
        };
        static constexpr std::string_view paperWords[]
            = { "scroll", "paper", "parchment", "note", "letter", "book", "tome", "journal", "pamphlet" };
        if (hasAny(model, paperWords) || hasAny(recordId, paperWords))
            return 0.55f;
        if (mesh == SurfaceMaterial::Cloth || record == SurfaceMaterial::Cloth)
            return 0.48f;
        // The impact classifier also calls mushrooms, roots and bark wood.
        // Require an explicit construction material or a familiar wooden prop.
        static constexpr std::string_view woodenWords[]
            = { "wood", "wd_", "plank", "timber", "crate", "barrel", "basket", "wicker", "bowl_wood", "cork" };
        if ((mesh == SurfaceMaterial::Wood || mesh == SurfaceMaterial::Unknown)
            && (record == SurfaceMaterial::Wood || record == SurfaceMaterial::Unknown)
            && (hasAny(model, woodenWords) || hasAny(recordId, woodenWords)))
            return 0.65f;
        return 1.45f;
    }

    bool takesMissiles(SurfaceMaterial material)
    {
        return material == SurfaceMaterial::Wood || material == SurfaceMaterial::Earth
            || material == SurfaceMaterial::Cloth || material == SurfaceMaterial::Flesh;
    }

    SurfaceMaterial classifySurface(std::string_view texture, std::string_view model, SurfaceMaterial fallback)
    {
        if (const SurfaceMaterial named = byName(texture); named != SurfaceMaterial::Unknown)
            return named;
        if (const SurfaceMaterial named = byName(model); named != SurfaceMaterial::Unknown)
            return named;
        return fallback;
    }
}
