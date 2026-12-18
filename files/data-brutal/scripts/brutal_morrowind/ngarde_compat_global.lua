-- Compatibility guard for N'Garde (OpenMW Lua Active Block & Parry).
-- Runs with zero overhead when N'Garde is not installed.
-- While Brutal Morrowind's own active block, parry, or NPC combat AI is active,
-- pauses N'Garde's conflicting Lua hooks via its own global switches and runtime
-- API, and restores the user's original N'Garde settings if Brutal is disabled.
local async = require('openmw.async')
local core = require('openmw.core')
local I = require('openmw.interfaces')
local storage = require('openmw.storage')
local S = require('scripts.brutal_morrowind.settings')

local DEBUG_GROUP = 'Settings_NGarde_debugSettingsGroupKey'
local PARRY_GROUP = 'Settings_NGarde_parrySettingsGroupKey'
local DISABLE_MOD_KEY = 'NGarde_disableModKey'
local DISABLE_OFFHAND_KEY = 'NGarde_disableOffHandActionsKey'
local COMPAT_STORAGE = 'BrutalMorrowindNGardeCompat'

local detected = false
local subscribed = false
local loggedSuppress = false
local suppressed = false
local applying = false

local debugSection = nil
local parrySection = nil
local compatSection = nil

local function detectNGarde()
    if detected then
        return true
    end
    if (core.contentFiles and core.contentFiles.has('ngarde.omwscripts')) or I.NGardeGlobal ~= nil then
        detected = true
        return true
    end
    return false
end

local function shouldSuppress()
    local syncSec = storage.globalSection(S.SYNC)
    if not syncSec or syncSec:get('values') == nil then
        return nil -- Player settings snapshot has not arrived yet.
    end
    S.refresh()
    if not S.get('enabled') then
        return false
    end
    return S.get('activeBlockEnabled') or S.get('parryEnabled') or S.get('npcAiTweaks')
end

local function syncNGarde()
    if applying or not detectNGarde() then
        return
    end
    local want = shouldSuppress()
    if want == nil then
        return
    end

    if not debugSection then
        debugSection = storage.globalSection(DEBUG_GROUP)
        parrySection = storage.globalSection(PARRY_GROUP)
        compatSection = storage.globalSection(COMPAT_STORAGE)
    end
    if not subscribed then
        subscribed = true
        local onExternalChange = async:callback(function()
            if not applying then
                syncNGarde()
            end
        end)
        debugSection:subscribe(onExternalChange)
        parrySection:subscribe(onExternalChange)
    end

    applying = true
    if want then
        if compatSection:get('active') ~= true then
            compatSection:set('origDisableMod', debugSection:get(DISABLE_MOD_KEY) == true)
            compatSection:set('origDisableOffHand', parrySection:get(DISABLE_OFFHAND_KEY) == true)
            compatSection:set('active', true)
        end
        if debugSection:get(DISABLE_MOD_KEY) ~= true then
            debugSection:set(DISABLE_MOD_KEY, true)
        end
        if parrySection:get(DISABLE_OFFHAND_KEY) ~= true then
            parrySection:set(DISABLE_OFFHAND_KEY, true)
        end
        suppressed = true
        if not loggedSuppress then
            loggedSuppress = true
            print("[BrutalMorrowind] N'Garde detected: pausing N'Garde combat overrides while Brutal Morrowind active block/parry/NPC combat is enabled.")
        end
    else
        if compatSection:get('active') == true then
            local origDisableMod = compatSection:get('origDisableMod') == true
            local origDisableOffHand = compatSection:get('origDisableOffHand') == true
            debugSection:set(DISABLE_MOD_KEY, origDisableMod)
            parrySection:set(DISABLE_OFFHAND_KEY, origDisableOffHand)
            compatSection:set('active', false)
        end
        suppressed = false
    end
    applying = false
end

local syncStorage = storage.globalSection(S.SYNC)
if syncStorage then
    syncStorage:subscribe(async:callback(function()
        syncNGarde()
    end))
end

return {
    interfaceName = 'BrutalNGardeCompat',
    interface = {
        status = function()
            return {
                detected = detectNGarde(),
                suppressed = suppressed,
                disableMod = debugSection and debugSection:get(DISABLE_MOD_KEY) == true or false,
                disableOffHand = parrySection and parrySection:get(DISABLE_OFFHAND_KEY) == true or false,
            }
        end,
    },
    engineHandlers = {
        onInit = syncNGarde,
        onLoad = syncNGarde,
        onPlayerAdded = syncNGarde,
    },
    eventHandlers = {
        BrutalSettingsChanged = syncNGarde,
    },
}
