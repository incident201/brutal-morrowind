local settings=require('scripts.brutal_morrowind.settings')
-- Dark Messiah gait selection for the player. Alt and overencumbrance select
-- walking. The engine owns the speeds and applies sprint fatigue and recovery.
local self = require('openmw.self')
local types = require('openmw.types')
local input = require('openmw.input')
require('scripts.brutal_morrowind.input_bindings')
local I = require('openmw.interfaces')
local C = require('scripts.brutal_morrowind.config')
local exhaustionFx = require('scripts.brutal_morrowind.exhaustion_fx')

local setGait = types.Actor.setKineticGait
local WALK, RUN, SPRINT = 1, 2, 3
local gait, sprinting, shiftWasDown = nil, false, false
local sprintExhausted = false
local scripted -- when set, {shift=, alt=} replaces the keyboard state

local function fatigueFraction()
    local fatigue = types.Actor.stats.dynamic.fatigue(self)
    return fatigue.base > 0 and fatigue.current / fatigue.base or 0
end

local function isExhausted()
    if not settings.get('enabled') or not settings.get('staminaEnabled') then
        sprintExhausted = false
        return false
    end
    if types.Actor.isAttackExhausted and types.Actor.isAttackExhausted(self) then
        sprintExhausted = true
        return true
    end
    if settings.get('staminaSprint') then
        local frac = fatigueFraction()
        if frac <= 0 then
            sprintExhausted = true
        elseif frac >= 0.15 then
            sprintExhausted = false
        end
        return sprintExhausted
    end
    sprintExhausted = false
    return false
end

local function update()
    if not setGait then return end
    if not settings.get('movementEnabled') then
        if gait~=nil then setGait(self,0) end
        gait,sprinting,shiftWasDown=nil,false,false
        return
    end
    local shift, alt = false, false
    if scripted then
        shift, alt = scripted.shift == true, scripted.alt == true
    elseif not I.UI.getMode() then
        shift, alt = input.getBooleanActionValue('BrutalSprint'), input.isAltPressed()
    end
    if I.BrutalClinch and I.BrutalClinch.status().active then shift,alt=false,false end
    local fraction = fatigueFraction()
    local staminaEnabled = settings.get('staminaSprint')
    local overloaded = types.Actor.getEncumbrance(self) > types.Actor.getCapacity(self)
    local exhausted = staminaEnabled and isExhausted()
    -- Unified exhaustion rule (same as kick, slide, and shield bash):
    -- sprint can start whenever not exhausted and fatigue > 0; draining to 0
    -- triggers exhaustion until fatigue recovers to the 15% reserve.
    if not shift or overloaded or (staminaEnabled and fraction <= 0) or types.Actor.isSwimming(self) then
        sprinting = false
    elseif not shiftWasDown and (not staminaEnabled or (not exhausted and fraction > 0)) then
        sprinting = true
    end
    shiftWasDown = shift
    local wanted = sprinting and SPRINT or ((alt or overloaded) and WALK or RUN)
    if wanted ~= gait then
        gait = wanted
        setGait(self, gait)
    end
end

return {
    interfaceName = 'BrutalStamina',
    interface = {
        version = 1,
        status = function()
            return {
                gait = gait,
                sprinting = sprinting,
                fraction = fatigueFraction(),
                exhausted = isExhausted(),
                exhaustionFx = exhaustionFx.status(),
            }
        end,
        setScriptedInput = function(keys) scripted = keys end,
    },
    engineHandlers = {
        onUpdate = update,
        onFrame = function()
            if settings.get('enabled') and settings.get('staminaEnabled') then
                exhaustionFx.draw(isExhausted())
            else
                exhaustionFx.destroy()
            end
        end,
        -- The engine does not save the gait; choose it again on the next update.
        onLoad = function()
            gait, sprinting, shiftWasDown, sprintExhausted = nil, false, false, false
            exhaustionFx.destroy()
        end,
    },
}
