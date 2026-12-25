#include "surfacematerial.hpp"

#include <cctype>
#include <span>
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

        // Explicit flora/organic terms checked before metal so plants such as gold_kanet
        // or marigold are never classified as metal.
        constexpr std::string_view floraExact[] = { "flora", "kanet", "marigold", "flower", "flowers", "herb", "herbs",
            "plant", "plants", "petal", "petals", "leaf", "leaves", "berry", "berries", "fruit", "fruits", "weed",
            "weeds", "fern", "ferns", "moss", "mossy", "kelp", "saltrice", "marshmerrow", "comberry", "corkbulb",
            "heather", "kresh", "wickwheat", "trama", "yam", "yams", "ivy", "vine", "vines", "reed", "reeds", "lichen",
            "blossom", "bloom" };

        constexpr std::string_view paperExact[] = { "scroll", "scrolls", "paper", "papers", "parchment", "note",
            "notes", "letter", "letters", "book", "books", "bk", "tome", "tomes", "journal", "journals", "pamphlet",
            "pamphlets", "octavo", "folio", "quarto", "missive", "codex" };

        // Hard materials first: they win when a name has both.
        constexpr std::string_view metalExact[]
            = { "metal", "metallic", "iron", "steel", "bronze", "silver", "silverware", "gold", "golden", "gilded",
                "brass", "copper", "pewter", "dwrv", "dwem", "dwemer" };
        constexpr std::string_view metalPrefixes[] = { "dwrv", "dwem" };

        constexpr std::string_view ceramicExact[] = { "glass", "glassware", "crystal", "crystalline" };

        constexpr std::string_view stoneExact[] = { "stone", "stones", "rock", "rocks", "rocky", "brick", "bricks",
            "cobble", "cobbled", "cobblestone", "cobblestones", "marble", "granite", "slate", "tile", "tiles", "tiled",
            "tiling", "plaster", "stucco", "chitin", "bone", "bones", "shell", "shells", "pave", "paved", "paving",
            "pavement", "ice", "icy", "lava", "velothi", "daed", "daedric", "daedra", "ruin", "ruins", "ruined" };
        constexpr std::string_view stonePrefixes[] = { "daed", "cobble" };

        constexpr std::string_view woodExact[] = { "wood", "woods", "wooden", "woodwork", "ironwood", "driftwood",
            "hardwood", "firewood", "wd", "bark", "tree", "trees", "log", "logs", "plank", "planks", "board", "boards",
            "timber", "timbers", "branch", "branches", "root", "roots", "crate", "crates", "barrel", "barrels",
            "basket", "baskets", "wicker", "mushroom", "mushrooms", "shroom", "shrooms", "fungus", "fungal", "fungi",
            "table", "tables", "chair", "chairs", "stool", "stools", "bench", "benches", "bookshelf", "bookshelves",
            "desk", "desks", "cabinet", "cabinets", "chest", "chests", "door", "doors", "bed", "beds", "bunkbed" };
        constexpr std::string_view woodPrefixes[] = { "fung" };

        constexpr std::string_view clothExact[] = { "straw", "thatch", "thatched", "hay", "fabric", "cloth", "textile",
            "textiles", "banner", "banners", "rug", "rugs", "carpet", "carpets", "tapestry", "tapestries", "rope",
            "ropes", "leather", "hide", "hides", "fur", "furs", "furry", "sack", "sacks", "burlap", "canvas", "grain",
            "pillow", "pillows", "cushion", "cushions", "bedroll", "bedrolls", "blanket", "blankets", "linen", "wool",
            "woolen", "silk", "silken" };

        constexpr std::string_view earthExact[] = { "flora", "moss", "mossy", "dirt", "mud", "muddy", "sand", "sandy",
            "grass", "grassy", "soil", "ground", "kelp" };

        // Generic furniture tag checked after cloth/earth so furn_de_rug_01 / furn_de_pillow_01
        // still classify as cloth while untyped furn_* meshes classify as wood.
        constexpr std::string_view furnitureFallbackExact[] = { "furn", "furniture" };

        constexpr KeywordSet keywords[] = {
            { SurfaceMaterial::Metal, metalExact, metalPrefixes },
            { SurfaceMaterial::Ceramic, ceramicExact, {} },
            { SurfaceMaterial::Stone, stoneExact, stonePrefixes },
            { SurfaceMaterial::Wood, woodExact, woodPrefixes },
            { SurfaceMaterial::Cloth, clothExact, {} },
            { SurfaceMaterial::Earth, earthExact, {} },
            { SurfaceMaterial::Wood, furnitureFallbackExact, {} },
        };

        std::string_view fileName(std::string_view name)
        {
            // Only the file name: folders such as "textures/" or "meshes/x/" say nothing.
            const std::size_t slash = name.find_last_of("/\\");
            return slash == std::string_view::npos ? name : name.substr(slash + 1);
        }

        template <class Fn>
        bool anyToken(std::string_view text, Fn&& predicate)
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

        bool matchesTokenList(
            std::string_view text, std::span<const std::string_view> exact, std::span<const std::string_view> prefixes)
        {
            return anyToken(text, [&](std::string_view token) {
                for (const std::string_view word : exact)
                    if (Misc::StringUtils::ciEqual(token, word))
                        return true;
                for (const std::string_view prefix : prefixes)
                    if (token.size() >= prefix.size() && Misc::StringUtils::ciEqual(token.substr(0, prefix.size()), prefix))
                        return true;
                return false;
            });
        }

        SurfaceMaterial byName(std::string_view name)
        {
            const std::string_view file = fileName(name);
            if (file.empty())
                return SurfaceMaterial::Unknown;
            if (matchesTokenList(file, floraExact, {}))
                return SurfaceMaterial::Earth;
            for (const auto& set : keywords)
                if (matchesTokenList(file, set.exact, set.prefixes))
                    return set.material;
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
        const std::string_view modelFile = fileName(model);
        const std::string_view recordFile = fileName(recordId);
        // Check paper and flora/organic before metal so gilded books/scrolls and plants
        // like gold_kanet or marigold never receive steel density.
        if (matchesTokenList(modelFile, paperExact, {}) || matchesTokenList(recordFile, paperExact, {}))
            return 0.55f;
        if (matchesTokenList(modelFile, floraExact, {}) || matchesTokenList(recordFile, floraExact, {}))
            return 1.45f;

        const auto mesh = byName(model);
        const auto record = byName(recordId);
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
            "cabinets", "chest", "chests", "furn", "furniture" };
        if ((mesh == SurfaceMaterial::Wood || mesh == SurfaceMaterial::Unknown)
            && (record == SurfaceMaterial::Wood || record == SurfaceMaterial::Unknown)
            && (matchesTokenList(modelFile, woodenWords, {}) || matchesTokenList(recordFile, woodenWords, {})))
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
