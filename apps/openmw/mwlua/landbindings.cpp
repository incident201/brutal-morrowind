#include "landbindings.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>

#include <sol/object.hpp>
#include <sol/table.hpp>
#include <sol/variadic_results.hpp>

#include <components/esm/refid.hpp>
#include <components/esm/util.hpp>
#include <components/esm3/loadland.hpp>
#include <components/esm3/loadltex.hpp>
#include <components/lua/luastate.hpp>
#include <components/vfs/pathutil.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/worldmodel.hpp"

#include "context.hpp"
#include "object.hpp"

namespace
{
    struct TextureCoordinate
    {
        int mCell;
        int mIndex;
    };

    std::optional<TextureCoordinate> textureCoordinate(double position, int cellSize)
    {
        const double normalized = position / cellSize;
        const double cell = std::floor(normalized);
        if (!std::isfinite(cell) || cell < std::numeric_limits<int>::min() || cell > std::numeric_limits<int>::max())
            return std::nullopt;

        // Immediately below zero, the fractional part can round up to one.
        constexpr int size = ESM::Land::LAND_TEXTURE_SIZE;
        const int index = static_cast<int>((normalized - cell) * size);
        return TextureCoordinate{ static_cast<int>(cell), std::min(index, size - 1) };
    }

    const ESM::RefId worldspaceAt(sol::object cellOrId)
    {
        const MWWorld::Cell* cell = nullptr;
        if (cellOrId.is<MWLua::GCell>())
            cell = cellOrId.as<MWLua::GCell>().mStore->getCell();
        else if (cellOrId.is<MWLua::LCell>())
            cell = cellOrId.as<MWLua::LCell>().mStore->getCell();
        else if (cellOrId.is<std::string_view>() && !cellOrId.as<std::string_view>().empty())
            cell = MWBase::Environment::get()
                       .getWorldModel()
                       ->getCell(ESM::RefId::deserializeText(cellOrId.as<std::string_view>()))
                       .getCell();
        if (cell == nullptr)
            throw std::runtime_error("Invalid cell");
        else if (!cell->isExterior())
            throw std::runtime_error("Cell cannot be interior");

        return cell->getWorldSpace();
    }
}

namespace MWLua
{
    sol::table initCoreLandBindings(const Context& context)
    {
        sol::state_view lua = context.sol();
        sol::table landApi(lua, sol::create);

        landApi["getHeightAt"] = [](const osg::Vec3f& pos, sol::object cellOrId) {
            ESM::RefId worldspace = worldspaceAt(cellOrId);
            return MWBase::Environment::get().getWorld()->getTerrainHeightAt(pos, worldspace);
        };

        landApi["getTextureAt"] = [lua = lua](const osg::Vec3f& pos, sol::object cellOrId) {
            sol::variadic_results values;
            const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
            const MWWorld::Store<ESM::Land>& landStore = store.get<ESM::Land>();
            ESM::RefId worldspace = worldspaceAt(cellOrId);

            if (worldspace != ESM::Cell::sDefaultWorldspaceId)
                return values;

            const int cellSize = ESM::getCellSize(worldspace);
            const double offset = (cellSize / ESM::LandRecordData::sLandTextureSize) * 0.25;
            const auto x = textureCoordinate(pos.x() - offset, cellSize);
            const auto y = textureCoordinate(pos.y() + offset, cellSize);
            if (!x || !y)
                return values;

            const ESM::Land* land = landStore.search(x->mCell, y->mCell);
            const auto* landData = land ? land->getLandData(ESM::Land::DATA_VTEX) : nullptr;
            if (!landData)
                return values;

            const auto texture = landData->mTextures[y->mIndex * ESM::Land::LAND_TEXTURE_SIZE + x->mIndex];
            if (texture == 0) // The base texture has no palette entry.
                return values;

            const int plugin = land->getPlugin();
            const ESM::Path* const texturePath = store.get<ESM::LandTexture>().search(texture - 1, plugin);
            if (texturePath == nullptr)
                return values;

            values.push_back(sol::make_object<std::string>(lua, texturePath->getOriginal()));
            const std::vector<std::string>& contentList = MWBase::Environment::get().getWorld()->getContentFiles();
            if (plugin >= 0 && static_cast<size_t>(plugin) < contentList.size())
                values.push_back(sol::make_object<std::string>(lua, contentList[plugin]));

            return values;
        };

        return LuaUtil::makeReadOnly(landApi);
    }
}
