-- Compatibility bridge for TTK - Time to Kill (OpenMW Lua mod).
-- Runs with zero overhead when TTK is not installed.
--
-- TTK polls health.current in actor.lua:onUpdate(dt) and subtracts extra damage
-- one frame after Actor._onHit, which bypasses Brutal Morrowind's wrist wounds,
-- dismemberment, wall pins, lethal ragdoll impulses, kill attribution, adrenaline,
-- and fall-damage handling.
--
-- Because builtin.omwscripts (Brutal Morrowind) always loads before external mods
-- (lower mScriptId) and OpenMW delivers global events in descending mScriptId order,
-- TTK/global.lua handles TTK_SetConfig first and this script runs immediately second
-- in the same event dispatch — before any actor onActive/onUpdate runs.
-- While Brutal Morrowind is enabled, we keep TTKRuntime.Enabled = false (putting
-- TTK/actor.lua into idle sleep with zero per-frame polling) and publish the user's
-- TTK settings into the temporary 'BrutalMorrowindTTKBridge' global section so
-- Brutal Morrowind applies them cleanly inside its native/Lua damage pipeline.
local async = require('openmw.async')
local core = require('openmw.core')
local storage = require('openmw.storage')
local S = require('scripts.brutal_morrowind.settings')

local TTK_RUNTIME = 'TTKRuntime'
local BRIDGE_STORAGE = 'BrutalMorrowindTTKBridge'

local DEFAULTS = {
    Enabled = true,
    Health = true,
    Fatigue = true,
    ExemptFall = true,
    Debug = false,
    MinDamage = false,
    BossHandling = false,
    PlayerMult = 3,
    NPCMult = 3,
    CreatureMult = 3,
    BossMult = 3,
}

local detected = false
local loggedBridge = false
local origCfg = nil
local ttkRuntime = nil
local bridgeSection = nil

local function clampMult(value, fallback)
    local n = tonumber(value)
    if not n or n ~= n or math.abs(n) == math.huge then
        return fallback
    end
    return math.max(0.1, math.min(10, n))
end

local function readBool(tbl, key, fallback)
    local v = tbl and tbl[key]
    if type(v) == 'boolean' then
        return v
    end
    return fallback
end

local function sanitizeConfig(raw, base)
    local prev = base or DEFAULTS
    return {
        Enabled = readBool(raw, 'Enabled', prev.Enabled),
        Health = readBool(raw, 'Health', prev.Health),
        Fatigue = readBool(raw, 'Fatigue', prev.Fatigue),
        ExemptFall = readBool(raw, 'ExemptFall', prev.ExemptFall),
        Debug = readBool(raw, 'Debug', prev.Debug),
        MinDamage = readBool(raw, 'MinDamage', prev.MinDamage),
        BossHandling = readBool(raw, 'BossHandling', prev.BossHandling),
        PlayerMult = clampMult(raw and raw.PlayerMult, prev.PlayerMult),
        NPCMult = clampMult(raw and raw.NPCMult, prev.NPCMult),
        CreatureMult = clampMult(raw and raw.CreatureMult, prev.CreatureMult),
        BossMult = clampMult(raw and raw.BossMult, prev.BossMult),
    }
end

local function ensureSections()
    if not ttkRuntime then
        ttkRuntime = storage.globalSection(TTK_RUNTIME)
    end
    if not bridgeSection then
        bridgeSection = storage.globalSection(BRIDGE_STORAGE)
        bridgeSection:setLifeTime(storage.LIFE_TIME.Temporary)
    end
end

local function detectTTK()
    if detected then
        return true
    end
    if core.contentFiles and core.contentFiles.has('ttk.omwscripts') then
        detected = true
        return true
    end
    return false
end

local function wantBrutalBridge()
    local syncSec = storage.globalSection(S.SYNC)
    if not syncSec or syncSec:get('values') == nil then
        -- Before the player's first settings snapshot arrives, assume Brutal's default
        -- enabled state so a stale TTKRuntime.Enabled=true in global_storage.bin never
        -- leaks through TTK/actor.lua:onActive() on load. BrutalSettingsChanged will
        -- immediately restore TTKRuntime if Brutal is actually disabled.
        return true
    end
    S.refresh()
    return S.get('enabled') == true
end

local function captureExistingRuntimeIfNeeded()
    if origCfg ~= nil then
        return
    end
    ensureSections()
    local snapshot = {}
    for key in pairs(DEFAULTS) do
        snapshot[key] = ttkRuntime:get(key)
    end
    origCfg = sanitizeConfig(snapshot, DEFAULTS)
end

local function publishBridge(active)
    ensureSections()
    local cfg = origCfg or DEFAULTS
    bridgeSection:set('values', {
        detected = detected,
        active = active and cfg.Enabled == true,
        health = cfg.Health == true,
        fatigue = cfg.Fatigue == true,
        exemptFall = cfg.ExemptFall == true,
        debug = cfg.Debug == true,
        minDamage = cfg.MinDamage == true,
        bossHandling = cfg.BossHandling == true,
        playerMult = cfg.PlayerMult,
        npcMult = cfg.NPCMult,
        creatureMult = cfg.CreatureMult,
        bossMult = cfg.BossMult,
    })
end

local function syncTTK()
    if not detectTTK() then
        return
    end
    ensureSections()
    captureExistingRuntimeIfNeeded()
    local want = wantBrutalBridge()
    if want then
        if ttkRuntime:get('Enabled') ~= false then
            ttkRuntime:set('Enabled', false)
        end
        publishBridge(true)
        if not loggedBridge then
            loggedBridge = true
            print('[BrutalMorrowind] TTK detected: applying TTK multipliers natively inside Brutal Morrowind combat/magic pipeline.')
        end
    else
        local origEnabled = origCfg and origCfg.Enabled == true or false
        if ttkRuntime:get('Enabled') ~= origEnabled then
            ttkRuntime:set('Enabled', origEnabled)
        end
        publishBridge(false)
    end
end

local function onTtkSetConfig(cfg)
    detected = true
    origCfg = sanitizeConfig(type(cfg) == 'table' and cfg or nil, origCfg or DEFAULTS)
    syncTTK()
end

local syncStorage = storage.globalSection(S.SYNC)
if syncStorage then
    syncStorage:subscribe(async:callback(function()
        syncTTK()
    end))
end

return {
    interfaceName = 'BrutalTTKCompat',
    interface = {
        status = function()
            local bridged = bridgeSection and bridgeSection:getCopy('values') or nil
            return {
                detected = detectTTK(),
                bridged = bridged ~= nil and bridged.active == true,
                ttkRuntimeEnabled = ttkRuntime and ttkRuntime:get('Enabled') == true or false,
                config = bridged,
            }
        end,
    },
    engineHandlers = {
        onInit = syncTTK,
        onLoad = syncTTK,
        onPlayerAdded = syncTTK,
    },
    eventHandlers = {
        TTK_SetConfig = onTtkSetConfig,
        BrutalSettingsChanged = syncTTK,
    },
}
