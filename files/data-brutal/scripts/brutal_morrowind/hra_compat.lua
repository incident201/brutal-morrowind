-- Hit Reactions Animated 2.x registers permanent callbacks on other scripts.
-- Defer loading each actor module until Brutal is switched off. Once loaded,
-- gate its callbacks in its own sandbox and detach its MSS listener on pause.
-- No HRA preferences, shared interfaces or scripts of other mods are changed.
local self = require('openmw.self')
local types = require('openmw.types')
local storage = require('openmw.storage')
local async = require('openmw.async')
local I = require('openmw.interfaces')
local anim = require('openmw.animation')
local sync = storage.globalSection('BrutalMorrowindRuntimeSettings')

return function(module, notify)
    local announce = notify and types.Player.objectIsInstance(self)
    local running, loaded = false, false
    local damageListener, attached
    local clip, onEnded

    local function gated(fn)
        return function(...)
            if running and not types.Actor.getBrutalOption('enabled') then
                return fn(...)
            end
        end
    end

    local function start()
        -- HRA calls both the controller and animation.playBlended directly.
        -- Its stagger handler edits the parent's mask BEFORE playing the clip,
        -- so blocking just the playback would leave an invisible parent.
        local controller = I.AnimationController
        local interfaces = setmetatable({
            Combat = setmetatable({
                addOnHitHandler = function(fn) I.Combat.addOnHitHandler(gated(fn)) end,
            }, { __index = I.Combat }),
            AnimationController = setmetatable({
                addPlayBlendedAnimationHandler = function(fn)
                    controller.addPlayBlendedAnimationHandler(gated(fn))
                end,
                addAnimationEndedHandler = function(fn)
                    onEnded = fn
                    controller.addAnimationEndedHandler(gated(fn))
                end,
                addTextKeyHandler = function(group, fn)
                    controller.addTextKeyHandler(group, gated(fn))
                end,
                playBlendedAnimation = function(group, options)
                    clip = group
                    controller.playBlendedAnimation(group, options)
                end,
            }, { __index = controller }),
            MSS = setmetatable({
                addDamageListener = function(fn) damageListener = gated(fn) end,
            }, { __index = I.MSS }),
        }, { __index = I })
        local animation = setmetatable({
            playBlended = function(actor, group, options)
                clip = group
                anim.playBlended(actor, group, options)
            end,
        }, { __index = anim })

        -- Only this actor script's sandbox sees the proxies while HRA and
        -- its helpers import their dependencies.
        local original = require
        require = function(name)
            if name == 'openmw.interfaces' then return interfaces end
            if name == 'openmw.animation' then return animation end
            return original(name)
        end
        local ok, script = pcall(original, module)
        require = original
        if not ok then error(script) end
        if script and script.engineHandlers and script.engineHandlers.onActive then
            script.engineHandlers.onActive()
        end
    end

    local function update()
        local active = self:isActive()
        local values = active and sync:get('values')
        running = active and values ~= nil and values.enabled == false
        if announce and values and values.enabled then
            announce = false
            local message = require('openmw.core').l10n('BrutalMorrowind')('hraPaused')
            print('[BrutalMorrowind] ' .. message)
            require('openmw.ui').showMessage(message)
        end
        if running and not loaded then
            loaded = true
            start()
        end
        if running and damageListener and not attached and I.MSS and I.MSS.addDamageListener then
            I.MSS.addDamageListener(damageListener)
            attached = true
        elseif not running and attached and I.MSS and I.MSS.removeDamageListener then
            I.MSS.removeDamageListener(damageListener)
            attached = false
        end
        if not running and clip and active then
            -- The end callback is gated now. Clear HRA's current stagger so
            -- a hit after resuming cannot count as a continuation of this one.
            if onEnded then onEnded(clip) end
            if anim.hasAnimation(self) and anim.getCurrentTime(self, clip) then anim.cancel(self, clip) end
            clip = nil
        end
    end

    sync:subscribe(async:callback(update))
    return { engineHandlers = { onActive = update, onInactive = update } }
end
