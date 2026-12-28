-- Sandbox wrapper for Precision & Momentum GLOBAL scripts.
-- Defers loading while Brutal Morrowind is enabled so weaponcleave/global.lua
-- never resets simulationTimeScale on load and BodyWeakpoints/global.lua never
-- spawns helper records or visual shields while paused.
local async = require('openmw.async')
local storage = require('openmw.storage')
local sync = storage.globalSection('BrutalMorrowindRuntimeSettings')

return function(modulePath, spec)
    spec = spec or {}
    local running, loaded = false, false
    local initPending = false
    local loadPending = false
    local savedData = nil
    local realHandlers, realEvents = nil, nil

    local function start()
        local ok, script = pcall(require, modulePath)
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
        end
    end

    local function update()
        local values = sync:get('values')
        local want = values ~= nil and values.enabled == false
        local wasRunning = running
        running = want
        if running and not loaded then
            start()
        elseif running and not wasRunning and loaded then
            if loadPending and realHandlers and type(realHandlers.onLoad) == 'function' then
                realHandlers.onLoad(savedData)
            end
            loadPending = false
        elseif wasRunning and not running and loaded then
            if spec.clearShieldOnPause and realEvents and type(realEvents.PM_SyncVisualShieldMesh) == 'function' then
                pcall(realEvents.PM_SyncVisualShieldMesh, { enable = false })
            end
            if spec.resetTimeScaleOnPause then
                local okWorld, world = pcall(require, 'openmw.world')
                if okWorld and world and world.setSimulationTimeScale then
                    pcall(world.setSimulationTimeScale, 1.0)
                end
            end
        end
    end

    sync:subscribe(async:callback(update))

    local engineHandlers = {
        onInit = function()
            initPending = true
            update()
        end,
        onPlayerAdded = update,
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
            if running and loaded and realHandlers and type(realHandlers.onUpdate) == 'function' then
                return realHandlers.onUpdate(dt)
            end
        end
    end

    local eventHandlers = {}
    for _, name in ipairs(spec.events or {}) do
        eventHandlers[name] = function(data)
            if running and loaded and realEvents and type(realEvents[name]) == 'function' then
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
