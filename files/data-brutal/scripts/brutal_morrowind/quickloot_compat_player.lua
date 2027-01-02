-- Player-side compatibility bridge for Ownly's QuickLoot (2.x).
-- Runs with zero per-frame overhead and zero work when QuickLoot is not installed.
--
-- QuickLoot disables CONTROL_SWITCH.Fighting while its hover HUD is visible.
-- This bridge:
--   1. Registers a QuickLoot target filter that keeps QuickLoot from opening (or
--      closes it immediately) while the player is carrying/throwing an object,
--      kicking, sliding, clinching, knocked down, or in a finisher slow-motion.
--   2. Tracks QuickLoot's hover HUD synchronously via its HUD modifier hook and
--      global open/close events, exposing isFightingAllowed() so Brutal kicks,
--      object grab/hold, and combat HUDs keep working while hovering containers
--      without bypassing scripted DisablePlayerFighting when QuickLoot is closed.
local core = require('openmw.core')
local I = require('openmw.interfaces')
local self = require('openmw.self')
local types = require('openmw.types')
local S = require('scripts.brutal_morrowind.settings')

local FILTER_ID = 'BrutalMorrowind'

local detected = false
local hudOpen = false
local nativeHudOpen = false
local pendingOpenAck = false
local filterRegistered = false
local modifierRegistered = false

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

local function syncNative(open, force)
    local nextOpen = open == true
    if not force and nextOpen and nativeHudOpen then
        return
    end
    nativeHudOpen = nextOpen
    if type(types.Actor.setBrutalQuickLootHudOpen) == 'function' then
        types.Actor.setBrutalQuickLootHudOpen(self, nextOpen)
    end
end

local function setHudOpen(open, force)
    local nextOpen = open == true
    hudOpen = nextOpen
    if not nextOpen then
        pendingOpenAck = false
    end
    syncNative(nextOpen, force)
end

local function shouldSuppressQuickLoot()
    if not S.get('enabled') then
        return false
    end
    if I.BrutalObjectGrab then
        if type(I.BrutalObjectGrab.isActive) == 'function' then
            if I.BrutalObjectGrab.isActive() then
                return true
            end
        elseif type(I.BrutalObjectGrab.status) == 'function' then
            local st = I.BrutalObjectGrab.status()
            if st and st.active then
                return true
            end
        end
    end
    if I.BrutalMorrowind and type(I.BrutalMorrowind.status) == 'function' then
        local st = I.BrutalMorrowind.status()
        if st and (st.kicking or st.bashing) then
            return true
        end
    end
    if I.BrutalClinch then
        if type(I.BrutalClinch.isBusy) == 'function' then
            if I.BrutalClinch.isBusy() then
                return true
            end
        elseif type(I.BrutalClinch.status) == 'function' then
            local st = I.BrutalClinch.status()
            if st and (st.active or st.pending) then
                return true
            end
        end
    end
    if I.BrutalSlide then
        if type(I.BrutalSlide.getPhase) == 'function' then
            if I.BrutalSlide.getPhase() ~= 0 then
                return true
            end
        elseif type(I.BrutalSlide.status) == 'function' then
            local st = I.BrutalSlide.status()
            if st and st.phase and st.phase ~= 0 then
                return true
            end
        end
    end
    if types.Actor.isHeldByNpc and types.Actor.isHeldByNpc(self) then
        return true
    end
    if types.Actor.getKnockedDown and types.Actor.getKnockedDown(self) then
        return true
    end
    if I.BrutalAdrenaline and type(I.BrutalAdrenaline.isActive) == 'function'
        and I.BrutalAdrenaline.isActive() then
        return true
    end
    return false
end

local function registerHooks()
    if not detectQuickLoot() then
        return
    end
    local ql = I.QuickLoot
    if not ql then
        return
    end
    if not filterRegistered and type(ql.registerTargetFilter) == 'function' then
        ql.registerTargetFilter({
            id = FILTER_ID,
            priority = -100,
            func = function()
                if shouldSuppressQuickLoot() then
                    return false
                end
                return true
            end,
        })
        filterRegistered = true
    end
    if not modifierRegistered and type(ql.registerHudModifier) == 'function' then
        ql.registerHudModifier({
            id = FILTER_ID,
            priority = -100,
            func = function()
                if not I.UI.getMode() then
                    pendingOpenAck = true
                    -- Force native true so a consecutive closeGUI(A) -> openGUI(B) switch
                    -- queues player's true after global's delayed false in the same tick.
                    setHudOpen(true, true)
                end
            end,
        })
        modifierRegistered = true
    end
end

local function isHudOpen()
    if not detectQuickLoot() then
        return false
    end
    if not hudOpen then
        return false
    end
    if I.UI.getMode() then
        setHudOpen(false)
        return false
    end
    if types.Player.getControlSwitch(self, types.Player.CONTROL_SWITCH.Fighting) then
        -- QuickLoot always restores CONTROL_SWITCH.Fighting on closeHud().
        setHudOpen(false)
        return false
    end
    return true
end

local function isFightingAllowed()
    if types.Player.getControlSwitch(self, types.Player.CONTROL_SWITCH.Fighting) then
        if hudOpen then
            setHudOpen(false)
        end
        return true
    end
    return isHudOpen()
end

return {
    interfaceName = 'BrutalQuickLootCompat',
    interface = {
        isHudOpen = isHudOpen,
        isFightingAllowed = isFightingAllowed,
        status = function()
            return {
                detected = detectQuickLoot(),
                hudOpen = isHudOpen(),
                filterRegistered = filterRegistered,
                modifierRegistered = modifierRegistered,
            }
        end,
    },
    engineHandlers = {
        onInit = function()
            registerHooks()
        end,
        onActive = function()
            registerHooks()
            if detectQuickLoot() then
                core.sendGlobalEvent('BrutalQuickLootSyncRequest', { player = self })
            end
        end,
        onLoad = function()
            filterRegistered = false
            modifierRegistered = false
            setHudOpen(false)
            registerHooks()
        end,
    },
    eventHandlers = {
        BrutalQuickLootHudState = function(data)
            if not detectQuickLoot() then
                return
            end
            local open = type(data) == 'table' and data.open == true
            local uiOpen = I.UI.getMode() ~= nil
            local fightingAllowed = types.Player.getControlSwitch(self, types.Player.CONTROL_SWITCH.Fighting)
            if not open and pendingOpenAck and hudOpen and not uiOpen and not fightingAllowed then
                -- Ignore a stale close event from the previous target after QuickLoot already
                -- synchronously reopened on a new target in this cycle.
                syncNative(true, true)
                return
            end
            if open then
                pendingOpenAck = false
                if uiOpen or fightingAllowed then
                    open = false
                end
            end
            setHudOpen(open)
        end,
        UiModeChanged = function(data)
            if data and data.newMode ~= nil then
                setHudOpen(false)
            end
        end,
    },
}
