-- Player-side compatibility bridge for TTK - Time to Kill.
-- Reads TTK's SettingsTTK_Main player storage (read-only) and syncs the active
-- multiplier config into C++ for spells/DoTs, lethal magic compression, ground
-- finisher lethality prediction, and exact fall-damage exemption.
-- Runs with zero per-frame overhead and zero work when TTK is not installed.
local async = require('openmw.async')
local core = require('openmw.core')
local self = require('openmw.self')
local storage = require('openmw.storage')
local types = require('openmw.types')
local S = require('scripts.brutal_morrowind.settings')

local TTK_SETTINGS = 'SettingsTTK_Main'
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
local ttkSection = nil
local subscribedTtk = false
local lastConfig = { active = false }

local bridgeSection = storage.globalSection(BRIDGE_STORAGE)

local function clampMult(value, fallback)
    local n = tonumber(value)
    if not n or n ~= n or math.abs(n) == math.huge then
        return fallback
    end
    return math.max(0.1, math.min(10, n))
end

local function detectTTK()
    if detected then
        return true
    end
    if core.contentFiles and core.contentFiles.has('ttk.omwscripts') then
        detected = true
        return true
    end
    local bridged = bridgeSection and bridgeSection:get('values')
    if bridged and bridged.detected == true then
        detected = true
        return true
    end
    return false
end

local function readBool(sec, key, fallback)
    local v = sec and sec:get(key)
    if type(v) == 'boolean' then
        return v
    end
    return fallback
end

local function syncNative()
    if type(types.Actor.setBrutalTtkConfig) ~= 'function' then
        return
    end
    if not detectTTK() then
        lastConfig = { active = false }
        types.Actor.setBrutalTtkConfig(self, lastConfig)
        return
    end
    if not ttkSection then
        ttkSection = storage.playerSection(TTK_SETTINGS)
    end
    if not subscribedTtk and ttkSection then
        subscribedTtk = true
        ttkSection:subscribe(async:callback(function()
            syncNative()
        end))
    end
    S.refresh()
    local brutalEnabled = S.get('enabled') == true
    local ttkEnabled = readBool(ttkSection, 'Enabled', DEFAULTS.Enabled)
    local cfg = {
        active = brutalEnabled and ttkEnabled,
        health = readBool(ttkSection, 'Health', DEFAULTS.Health),
        fatigue = readBool(ttkSection, 'Fatigue', DEFAULTS.Fatigue),
        exemptFall = readBool(ttkSection, 'ExemptFall', DEFAULTS.ExemptFall),
        debug = readBool(ttkSection, 'Debug', DEFAULTS.Debug),
        minDamage = readBool(ttkSection, 'MinDamage', DEFAULTS.MinDamage),
        bossHandling = readBool(ttkSection, 'BossHandling', DEFAULTS.BossHandling),
        playerMult = clampMult(ttkSection and ttkSection:get('PlayerMult'), DEFAULTS.PlayerMult),
        npcMult = clampMult(ttkSection and ttkSection:get('NPCMult'), DEFAULTS.NPCMult),
        creatureMult = clampMult(ttkSection and ttkSection:get('CreatureMult'), DEFAULTS.CreatureMult),
        bossMult = clampMult(ttkSection and ttkSection:get('BossMult'), DEFAULTS.BossMult),
    }
    lastConfig = cfg
    types.Actor.setBrutalTtkConfig(self, cfg)
end

local sec = S.section()
if sec then
    sec:subscribe(async:callback(function()
        syncNative()
    end))
end
if bridgeSection then
    bridgeSection:subscribe(async:callback(function()
        syncNative()
    end))
end

return {
    interfaceName = 'BrutalTTKCompatPlayer',
    interface = {
        status = function()
            return {
                detected = detectTTK(),
                active = lastConfig.active == true,
                config = lastConfig,
            }
        end,
    },
    engineHandlers = {
        onInit = syncNative,
        onActive = syncNative,
        onLoad = syncNative,
    },
}
