-- Global-side compatibility bridge for Ownly's QuickLoot (2.x).
-- Runs with zero per-frame overhead and zero work when QuickLoot is not installed.
-- Tracks QuickLoot's hover HUD state via its open/close events and global API,
-- keeping Brutal Morrowind's transient native grab-control flag and player bridge
-- synchronized so kicking and grabbing work seamlessly while hovering containers.
local core = require('openmw.core')
local I = require('openmw.interfaces')
local world = require('openmw.world')

local detected = false
local hudOpen = false

local function detectQuickLoot()
    if detected then
        return true
    end
    if (core.contentFiles and core.contentFiles.has('QuickLoot.omwscripts')) or I.QuickLoot ~= nil then
        detected = true
        return true
    end
    return false
end

local function isValidPlayer(player)
    return player and player:isValid()
end

local function queryQuickLootOpen(player)
    if not detectQuickLoot() or not isValidPlayer(player) then
        return false
    end
    local ql = I.QuickLoot
    if ql and type(ql.isHudOpen) == 'function' then
        return ql.isHudOpen(player) ~= nil
    end
    return hudOpen
end

local function publish(open, player)
    local nextOpen = open == true
    hudOpen = nextOpen
    -- Keep quickloot_compat_player.lua as the single writer of native true state
    -- so UI-mode/Fighting guards cannot desync; global only clears false on close/reset.
    if not hudOpen and type(world.setBrutalQuickLootHudOpen) == 'function' then
        world.setBrutalQuickLootHudOpen(false)
    end
    local target = isValidPlayer(player) and player or (world.players and world.players[1])
    if isValidPlayer(target) then
        target:sendEvent('BrutalQuickLootHudState', { open = hudOpen })
    end
end

local function resetState(player)
    hudOpen = false
    if type(world.setBrutalQuickLootHudOpen) == 'function' then
        world.setBrutalQuickLootHudOpen(false)
    end
    local target = isValidPlayer(player) and player or (world.players and world.players[1])
    if isValidPlayer(target) then
        target:sendEvent('BrutalQuickLootHudState', { open = false })
    end
end

return {
    interfaceName = 'BrutalQuickLootCompatGlobal',
    interface = {
        status = function()
            local player = world.players and world.players[1]
            return {
                detected = detectQuickLoot(),
                hudOpen = hudOpen,
                quickLootApiOpen = queryQuickLootOpen(player),
            }
        end,
    },
    engineHandlers = {
        onInit = function()
            detectQuickLoot()
            resetState()
        end,
        onLoad = function()
            detectQuickLoot()
            resetState()
        end,
        onPlayerAdded = function(player)
            detectQuickLoot()
            resetState(player)
        end,
    },
    eventHandlers = {
        OwnlysQuickLoot_openGUI = function(player)
            if not detectQuickLoot() then
                return
            end
            publish(true, player)
        end,
        OwnlysQuickLoot_closeGUI = function(player)
            if not detectQuickLoot() then
                return
            end
            publish(false, player)
        end,
        BrutalQuickLootSyncRequest = function(data)
            if not detectQuickLoot() then
                return
            end
            local player = type(data) == 'table' and data.player or nil
            publish(queryQuickLootOpen(player), player)
        end,
    },
}
