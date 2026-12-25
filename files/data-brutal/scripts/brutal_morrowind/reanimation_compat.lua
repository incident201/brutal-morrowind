-- ReAnimation v3 uses two separate sandboxes. Keep the public API available
-- to dependent mods, but suspend playback, text keys and per-frame overrides
-- together. The original controller and MSS remain available to other scripts.
local self = require('openmw.self')
local types = require('openmw.types')
local I = require('openmw.interfaces')
local anim = require('openmw.animation')
local async = require('openmw.async')
local sync = require('openmw.storage').globalSection('BrutalMorrowindRuntimeSettings')
local root = 'scripts/MaxYari/ReAnimation_v3/'

return function(module)
    local api = module == 'ReAnimationAPI'
    local player = types.Player.objectIsInstance(self)
    local running, loaded, announced = false, false, false
    local manager, handlers
    local playing = {}

    local function gated(fn)
        return function(...)
            if running and not types.Actor.getBrutalOption('enabled') then
                return fn(...)
            end
        end
    end

    local function loadOriginal()
        local controller = I.AnimationController
        local proxy = setmetatable({
            addPlayBlendedAnimationHandler = function(fn)
                controller.addPlayBlendedAnimationHandler(gated(fn))
            end,
            addAnimationEndedHandler = function(fn)
                controller.addAnimationEndedHandler(gated(function(group, ...)
                    playing[group] = nil
                    return fn(group, ...)
                end))
            end,
            addTextKeyHandler = function(group, fn)
                controller.addTextKeyHandler(group, gated(fn))
            end,
            playBlendedAnimation = gated(function(group, opts)
                playing[group] = true
                controller.playBlendedAnimation(group, opts)
            end),
        }, { __index = controller })
        local interfaces = setmetatable({ AnimationController = proxy }, { __index = I })
        local animation = setmetatable({ cancel = gated(anim.cancel) }, { __index = anim })
        local original = require
        require = function(name)
            if name == 'openmw.interfaces' then return interfaces end
            if name == 'openmw.animation' then return animation end
            return original(name)
        end
        local ok, script = pcall(original, root .. module)
        require = original
        if not ok then error(script) end
        loaded = true
        -- Non-weapon creatures return before loading the manager.
        if not api or script then manager = original(root .. 'scripts/anim_manager') end
        return script
    end

    local script = api and loadOriginal() or nil
    if api and not script then return end
    if script then handlers = script.engineHandlers end

    local function update()
        local active = self:isActive()
        local values = active and sync:get('values')
        local resume = active and values ~= nil and values.enabled == false
        if player and not api and not announced and values and values.enabled then
            announced = true
            local message = require('openmw.core').l10n('BrutalMorrowind')('reAnimationPaused')
            print('[BrutalMorrowind] ' .. message)
            require('openmw.ui').showMessage(message)
        end
        if running == resume then return end
        running = resume
        if running then
            -- All actor interfaces exist by onActive, even in reverse content order.
            if not loaded and I.ReAnimation and I.MSS then loadOriginal() end
            if manager then manager.resetPlayingState() end
            if handlers then
                -- Rebinding the skeleton does not necessarily change stance or
                -- camera. Invalidate the cached armature so the API rebuilds
                -- its per-frame and text-key lists, including late registrations.
                if script.interface and script.interface.state then
                    script.interface.state.armatureType = nil
                end
                if type(handlers.onActive) == 'function' then
                    handlers.onActive()
                end
            end
        else
            -- The player's skeleton is rebuilt on every master switch. Other
            -- actors may retain their skeleton and an API-supplied overlay.
            if active and not player and next(playing) and anim.hasAnimation(self) then
                for group in pairs(playing) do
                    if anim.getCurrentTime(self, group) then anim.cancel(self, group) end
                end
            end
            playing = {}
        end
    end

    sync:subscribe(async:callback(update))
    script = script or {}
    script.engineHandlers = {
        onActive = update,
        onInactive = update,
        onUpdate = handlers and type(handlers.onUpdate) == 'function' and gated(handlers.onUpdate) or nil,
    }
    return script
end
