#include "surfacematerial.hpp"

#include <utility>

#include <components/misc/strings/algorithm.hpp>

// Surface keywords derived from sunspotdark/morrowind-modern-physics
// (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40, apps/openmw/mwworld/materials.cpp), GPLv3.

namespace MWWorld
{
    namespace
    {
        struct KeywordSet
        {
            SurfaceMaterial material;
            std::span<const std::string_view> exact;
            std::span<const std::string_view> prefixes;
        };

        // Explicit plant species/markers that beat metal color words (e.g. gold_kanet,
        // marigold) without overriding structural wood/stone/cloth/containers.
        constexpr std::string_view floraSpeciesExact[] = { "flora", "kanet", "marigold", "bloat", "comberry",
            "corkbulb", "heather", "kresh", "marshmerrow", "saltrice", "wickwheat", "trama", "yam", "yams", "blossom",
            "bloom", "petal", "petals" };

        // Containers and furnishings must never be reclassified as paper or flora
        // solely because their names mention contents such as scrolls, books, or herbs.
        constexpr std::string_view containerOrFurnishingExact[] = { "contain", "container", "crate", "crates",
            "barrel", "barrels", "sack", "sacks", "basket", "baskets", "chest", "chests", "case", "cases", "shelf",
            "shelves", "bookshelf", "bookshelves", "bookcase", "bookcases", "cabinet", "cabinets", "desk", "desks",
            "table", "tables", "chair", "chairs", "stool", "stools", "bench", "benches", "rack", "racks", "stand",
            "stands", "furn", "furniture" };

        constexpr std::string_view paperExact[] = { "scroll", "scrolls", "paper", "papers", "parchment", "note",
            "notes", "letter", "letters", "book", "books", "tome", "tomes", "journal", "journals", "pamphlet",
            "pamphlets", "octavo", "folio", "quarto", "missive", "codex" };

        // Hard materials first: they win when a name has both.
        constexpr std::string_view metalExact[] = { "metal", "metallic", "iron", "steel", "bronze", "silver",
            "silverware", "gold", "golden", "gilded", "brass", "copper", "pewter" };
        constexpr std::string_view metalPrefixes[] = { "dwrv", "dwem" };

        constexpr std::string_view ceramicExact[] = { "glass", "glassware", "crystal", "crystalline" };

        constexpr std::string_view stoneExact[] = { "stone", "stones", "rock", "rocks", "rocky", "brick", "bricks",
            "marble", "granite", "slate", "tile", "tiles", "tiled", "tiling", "plaster", "stucco", "chitin", "bone",
            "bones", "shell", "shells", "pave", "paved", "paving", "pavement", "ice", "icy", "lava", "velothi", "ruin",
            "ruins", "ruined" };
        constexpr std::string_view stonePrefixes[] = { "daed", "cobble" };

        constexpr std::string_view woodExact[] = { "wood", "woods", "wooden", "woodwork", "ironwood", "driftwood",
            "hardwood", "firewood", "wd", "bark", "tree", "trees", "log", "logs", "plank", "planks", "board", "boards",
            "timber", "timbers", "branch", "branches", "root", "roots", "crate", "crates", "barrel", "barrels",
            "basket", "baskets", "wicker", "mushroom", "mushrooms", "shroom", "shrooms", "table", "tables", "chair",
            "chairs", "stool", "stools", "bench", "benches", "bookshelf", "bookshelves", "desk", "desks", "cabinet",
            "cabinets", "chest", "chests", "door", "doors", "bed", "beds", "bunkbed", "dock", "docks", "ship",
            "ships", "shack", "shacks", "pier", "piers", "fence", "fences", "beam", "beams", "rafter", "rafters",
            "rafterboards", "woodpillar", "carvedwood" };
        constexpr std::string_view woodPrefixes[] = { "fung" };

        constexpr std::string_view clothExact[] = { "straw", "thatch", "thatched", "hay", "fabric", "cloth", "textile",
            "textiles", "banner", "banners", "rug", "rugs", "carpet", "carpets", "tapestry", "tapestries", "rope",
            "ropes", "leather", "hide", "hides", "fur", "furs", "furry", "sack", "sacks", "burlap", "canvas", "grain",
            "pillow", "pillows", "cushion", "cushions", "bedroll", "bedrolls", "blanket", "blankets", "linen", "wool",
            "woolen", "silk", "silken" };

        // Surface overlays (moss/ivy/vine/fern/kelp) and generic herb/berry/leaf words
        // come after hard materials so mossy stone/metal stays stone/metal.
        constexpr std::string_view earthExact[] = { "moss", "mossy", "ivy", "vine", "vines", "lichen", "fern", "ferns",
            "kelp", "herb", "herbs", "flower", "flowers", "plant", "plants", "leaf", "leaves", "berry", "berries",
            "fruit", "fruits", "weed", "weeds", "reed", "reeds", "dirt", "mud", "muddy", "sand", "sandy", "grass",
            "grassy", "soil", "ground" };

        constexpr KeywordSet keywords[] = {
            { SurfaceMaterial::Metal, metalExact, metalPrefixes },
            { SurfaceMaterial::Ceramic, ceramicExact, {} },
            { SurfaceMaterial::Stone, stoneExact, stonePrefixes },
            { SurfaceMaterial::Wood, woodExact, woodPrefixes },
            { SurfaceMaterial::Cloth, clothExact, {} },
            { SurfaceMaterial::Earth, earthExact, {} },
        };

        SurfaceMaterial byFileName(std::string_view file)
        {
            if (file.empty())
                return SurfaceMaterial::Unknown;
            const bool isFloraSpecies = hasSurfaceToken(file, floraSpeciesExact);
            const bool isContainerOrFurn = hasSurfaceToken(file, containerOrFurnishingExact);
            for (const auto& set : keywords)
            {
                if (set.material == SurfaceMaterial::Metal && isFloraSpecies && !isContainerOrFurn)
                    continue;
                if (hasSurfaceToken(file, set.exact, set.prefixes))
                    return set.material;
            }
            if (isFloraSpecies)
                return SurfaceMaterial::Earth;
            return SurfaceMaterial::Unknown;
        }

        SurfaceMaterial byName(std::string_view name)
        {
            return byFileName(surfaceFileName(name));
        }
    }

    bool hasSurfaceToken(std::string_view text, std::span<const std::string_view> exact,
        std::span<const std::string_view> prefixes)
    {
        return anyAlphaToken(text, [&](std::string_view token) {
            for (const std::string_view word : exact)
                if (Misc::StringUtils::ciEqual(token, word))
                    return true;
            for (const std::string_view prefix : prefixes)
                if (token.size() >= prefix.size() && Misc::StringUtils::ciEqual(token.substr(0, prefix.size()), prefix))
                    return true;
            return false;
        });
    }

    bool hasMetalSurfaceToken(std::string_view path)
    {
        return hasSurfaceToken(surfaceFileName(path), metalExact, metalPrefixes);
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
        const std::string_view modelFile = surfaceFileName(model);
        const std::string_view recordFile = surfaceFileName(recordId);
        const bool isContainerOrFurn = hasSurfaceToken(modelFile, containerOrFurnishingExact)
            || hasSurfaceToken(recordFile, containerOrFurnishingExact);
        // Check paper before metal for standalone books/scrolls so gilded books or
        // gold scrolls float, without overriding metal/wood cases or furniture.
        if (!isContainerOrFurn && (hasSurfaceToken(modelFile, paperExact) || hasSurfaceToken(recordFile, paperExact)))
            return 0.55f;

        const auto mesh = byFileName(modelFile);
        const auto record = byFileName(recordFile);
        if (mesh == SurfaceMaterial::Metal || record == SurfaceMaterial::Metal)
            return 7.8f;
        if (mesh == SurfaceMaterial::Cloth || record == SurfaceMaterial::Cloth)
            return 0.48f;
        // The impact classifier also calls mushrooms, roots and bark wood.
        // Require an explicit construction material or a familiar wooden prop.
        static constexpr std::string_view woodenWords[] = { "wood", "woods", "wooden", "woodwork", "ironwood",
            "driftwood", "hardwood", "firewood", "wd", "plank", "planks", "board", "boards", "timber", "timbers",
            "crate", "crates", "barrel", "barrels", "basket", "baskets", "wicker", "cork", "table", "tables", "chair",
            "chairs", "stool", "stools", "bench", "benches", "bookshelf", "bookshelves", "desk", "desks", "cabinet",
            "cabinets", "chest", "chests" };
        if ((mesh == SurfaceMaterial::Wood || mesh == SurfaceMaterial::Unknown)
            && (record == SurfaceMaterial::Wood || record == SurfaceMaterial::Unknown)
            && (hasSurfaceToken(modelFile, woodenWords) || hasSurfaceToken(recordFile, woodenWords)))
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
