-- Player-side compatibility guard for N'Garde.
-- Runs with zero per-frame overhead and zero work when N'Garde is not installed.
local async = require('openmw.async')
local core = require('openmw.core')
local I = require('openmw.interfaces')
local S = require('scripts.brutal_morrowind.settings')

local lastApplied = nil
local detected = false

local function detectNGarde()
    if detected then
        return true
    end
    if (core.contentFiles and core.contentFiles.has('ngarde.omwscripts')) or I.NGardePlayer ~= nil then
        detected = true
        return true
    end
    return false
end

local function shouldSuppress()
    S.refresh()
    if not S.get('enabled') then
        return false
    end
    return S.get('activeBlockEnabled') or S.get('parryEnabled') or S.get('npcAiTweaks')
end

local function syncPlayer()
    if not detectNGarde() then
        return
    end
    local ng = I.NGardePlayer
    if not ng or type(ng.externalParryControl) ~= 'function' then
        return
    end
    local want = shouldSuppress()
    if lastApplied ~= want then
        lastApplied = want
        ng.externalParryControl(want)
    end
end

local sec = S.section()
if sec then
    sec:subscribe(async:callback(function()
        syncPlayer()
    end))
end

return {
    interfaceName = 'BrutalNGardeCompatPlayer',
    interface = {
        status = function()
            local ng = I.NGardePlayer
            return {
                detected = detectNGarde(),
                suppressed = lastApplied == true,
                ngardeParrying = ng and type(ng.isParrying) == 'function' and ng.isParrying() == true or false,
                ngardeStaggered = ng and type(ng.isStaggered) == 'function' and ng.isStaggered() == true or false,
            }
        end,
    },
    engineHandlers = {
        onInit = syncPlayer,
        onActive = syncPlayer,
        onLoad = function()
            lastApplied = nil
            syncPlayer()
        end,
    },
}
