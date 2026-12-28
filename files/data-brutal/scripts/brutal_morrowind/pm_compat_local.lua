-- Sandbox wrapper for Precision & Momentum local scripts (PLAYER, NPC, CREATURE).
-- Defers loading the real module while Brutal Morrowind is enabled so top-level
-- state, onUpdate/onFrame loops, camera offsets, and Combat onHit hooks stay paused.
-- Original script IDs, save data, load order, and MENU settings remain intact.
local self = require('openmw.self')
local types = require('openmw.types')
local storage = require('openmw.storage')
local async = require('openmw.async')
local I = require('openmw.interfaces')
local sync = storage.globalSection('BrutalMorrowindRuntimeSettings')

return function(modulePath, spec)
    spec = spec or {}
    local announce = spec.notify == true and types.Player.objectIsInstance(self)
    local running, loaded = false, false
    local initPending = false
    local loadPending = false
    local savedData = nil
    local realHandlers, realEvents = nil, nil

    local function isActiveAndAllowed()
        return running and not types.Actor.getBrutalOption('enabled')
    end

    local function gated(fn)
        return function(...)
            if isActiveAndAllowed() then
                return fn(...)
            end
        end
    end

    local function start()
        local combatProxy = I.Combat and setmetatable({
            addOnHitHandler = function(fn)
                I.Combat.addOnHitHandler(gated(fn))
            end,
        }, { __index = I.Combat }) or nil
        local interfaces = setmetatable({
            Combat = combatProxy,
        }, { __index = I })
        local original = require
        require = function(name)
            if name == 'openmw.interfaces' then return interfaces end
            return original(name)
        end
        local ok, script = pcall(original, modulePath)
        require = original
        if not ok then error(script) end
        loaded = true
        if type(script) == 'table' then
            realHandlers = script.engineHandlers
            realEvents = script.eventHandlers
        end
        if realHandlers then
            if loadPending and type(realHandlers.onLoad) == 'function' then
                realHandlers.onLoad(savedData)
            elseif initPending and type(realHandlers.onInit) == 'function' then
                realHandlers.onInit()
            end
            loadPending = false
            initPending = false
            if type(realHandlers.onActive) == 'function' then
                realHandlers.onActive()
            end
        end
    end

    local function cleanupOnPause()
        if realHandlers and type(realHandlers.onInactive) == 'function' then
            pcall(realHandlers.onInactive)
        end
        if spec.isPlayer then
            local okCam, camera = pcall(require, 'openmw.camera')
            if okCam and camera then
                if camera.setExtraPitch then pcall(camera.setExtraPitch, 0) end
                if camera.setExtraRoll then pcall(camera.setExtraRoll, 0) end
            end
        end
    end

    local function update()
        local active = self:isActive()
        local values = active and sync:get('values')
        local want = active and values ~= nil and values.enabled == false
        if announce and values and values.enabled then
            announce = false
            local message = require('openmw.core').l10n('BrutalMorrowind')('precisionAndMomentumPaused')
            print('[BrutalMorrowind] ' .. message)
            require('openmw.ui').showMessage(message)
        end
        local wasRunning = running
        running = want
        if running and not loaded then
            start()
        elseif wasRunning and not running and loaded then
            cleanupOnPause()
        elseif running and not wasRunning and loaded and realHandlers then
            if loadPending and type(realHandlers.onLoad) == 'function' then
                realHandlers.onLoad(savedData)
            end
            loadPending = false
            if type(realHandlers.onActive) == 'function' then
                realHandlers.onActive()
            end
        end
    end

    sync:subscribe(async:callback(update))

    local engineHandlers = {
        onActive = update,
        onInactive = function()
            local wasRunning = running
            running = false
            if wasRunning and loaded then
                cleanupOnPause()
            end
        end,
        onInit = function()
            initPending = true
            update()
        end,
        onLoad = function(data)
            savedData = data
            loadPending = true
            update()
            if loadPending and running and loaded then
                if realHandlers and type(realHandlers.onLoad) == 'function' then
                    realHandlers.onLoad(data)
                end
                loadPending = false
            end
        end,
        onSave = function()
            if loaded and not loadPending and realHandlers and type(realHandlers.onSave) == 'function' then
                return realHandlers.onSave()
            end
            return savedData
        end,
    }
    if spec.hasUpdate then
        engineHandlers.onUpdate = function(dt)
            if isActiveAndAllowed() and loaded and realHandlers and type(realHandlers.onUpdate) == 'function' then
                return realHandlers.onUpdate(dt)
            end
        end
    end
    if spec.hasFrame then
        engineHandlers.onFrame = function(dt)
            if isActiveAndAllowed() and loaded and realHandlers and type(realHandlers.onFrame) == 'function' then
                return realHandlers.onFrame(dt)
            end
        end
    end
    if spec.hasTeleported then
        engineHandlers.onTeleported = function()
            if isActiveAndAllowed() and loaded and realHandlers and type(realHandlers.onTeleported) == 'function' then
                return realHandlers.onTeleported()
            end
        end
    end

    local eventHandlers = {}
    for _, name in ipairs(spec.events or {}) do
        eventHandlers[name] = function(data)
            if isActiveAndAllowed() and loaded and realEvents and type(realEvents[name]) == 'function' then
                return realEvents[name](data)
            end
        end
    end

    local result = {
        engineHandlers = engineHandlers,
        eventHandlers = eventHandlers,
    }
    if spec.interfaceName then
        result.interfaceName = spec.interfaceName
        result.interface = {
            status = function()
                return {
                    detected = true,
                    paused = not running,
                    loaded = loaded,
                }
            end,
        }
    end
    return result
end
