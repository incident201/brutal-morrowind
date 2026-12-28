local settings=require('scripts.brutal_morrowind.settings')
-- Dark Messiah gait selection for the player. The walk action and overencumbrance select
-- walking. The engine owns the speeds and applies sprint fatigue and recovery.
local self = require('openmw.self')
local types = require('openmw.types')
local input = require('openmw.input')
local bindings = require('scripts.brutal_morrowind.input_bindings')
local I = require('openmw.interfaces')
local C = require('scripts.brutal_morrowind.config')
local exhaustionFx = require('scripts.brutal_morrowind.exhaustion_fx')
local okDebug, debugMod = pcall(require, 'openmw.debug')

local setGait = types.Actor.setKineticGait
local WALK, RUN, SPRINT = 1, 2, 3
local gait, sprinting, sprintWasDown = nil, false, false
local sprintExhausted = false
local vanillaExhausted = false
local scripted -- when set, {shift=, alt=} replaces the sprint and walk actions

local function isGodMode()
    return okDebug and debugMod and type(debugMod.isGodMode) == 'function' and debugMod.isGodMode() == true
end

local function fatigueFraction()
    local fatigue = types.Actor.stats.dynamic.fatigue(self)
    return fatigue.base > 0 and fatigue.current / fatigue.base or 0
end

local function sprintUsesStamina()
    if not settings.get('enabled') then return false end
    if settings.get('staminaEnabled') then
        return settings.get('staminaSprint')
    end
    return true
end

local function actionUsesStamina()
    return settings.get('enabled') == true
end

local exhaustionReserve = 0.20 -- BrutalStamina::ExhaustionReserve, including the vanilla fallback
local function updateVanillaExhaustion()
    if not settings.get('enabled') or isGodMode() then
        vanillaExhausted = false
        return false
    end
    local frac = fatigueFraction()
    if frac <= 0 then
        vanillaExhausted = true
    elseif frac >= exhaustionReserve then
        vanillaExhausted = false
    end
    return vanillaExhausted
end

local function isExhausted(fraction)
    if not settings.get('enabled') or not settings.get('staminaEnabled') or isGodMode() then
        sprintExhausted = false
        return false
    end
    if types.Actor.isAttackExhausted and types.Actor.isAttackExhausted(self) then
        sprintExhausted = true
        return true
    end
    if settings.get('staminaSprint') then
        local frac = fraction or fatigueFraction()
        if frac <= 0 then
            sprintExhausted = true
        elseif frac >= exhaustionReserve then
            sprintExhausted = false
        end
        return sprintExhausted
    end
    sprintExhausted = false
    return false
end

local function isActionExhausted()
    if not actionUsesStamina() or isGodMode() then return false end
    if settings.get('staminaEnabled') and (settings.get('staminaCombat') or settings.get('staminaSprint')) then
        return isExhausted() or fatigueFraction() <= 0
    end
    return updateVanillaExhaustion()
end

local function spendActionStamina(units)
    if not actionUsesStamina() or isGodMode() then return end
    local fatigue = types.Actor.stats.dynamic.fatigue(self)
    fatigue.current = math.max(0, fatigue.current - fatigue.base * units / C.staminaMax)
    if fatigue.current <= 0 then
        if settings.get('staminaEnabled') then
            sprintExhausted = true
        else
            vanillaExhausted = true
        end
    end
end

local function update()
    if not settings.get('staminaEnabled') or not (settings.get('staminaCombat') or settings.get('staminaSprint')) then
        updateVanillaExhaustion()
    else
        vanillaExhausted = false
    end
    if not setGait then return end
    if not settings.get('movementEnabled') then
        if gait~=nil then setGait(self,0) end
        gait,sprinting,sprintWasDown=nil,false,false
        return
    end
    local sprint, walk = false, false
    if scripted then
        sprint, walk = scripted.shift == true, scripted.alt == true
    elseif not I.UI.getMode() then
        sprint, walk = input.getBooleanActionValue(bindings.SPRINT), input.getBooleanActionValue(bindings.WALK)
    end
    if types.Actor.isHeldByNpc(self) or types.Actor.getKnockedDown(self)
        or (I.BrutalClinch and I.BrutalClinch.isActive()) then
        sprint,walk=false,false
    end
    local fraction = fatigueFraction()
    local staminaEnabled = sprintUsesStamina() and not isGodMode()
    local overloaded = types.Actor.getEncumbrance(self) > types.Actor.getCapacity(self)
    local exhausted = staminaEnabled and (settings.get('staminaEnabled') and isExhausted() or updateVanillaExhaustion())
    -- Unified exhaustion rule (same as kick, slide, and shield bash):
    -- sprint can start whenever not exhausted and fatigue > 0; draining to 0
    -- triggers exhaustion until fatigue recovers to the 20% reserve.
    if not sprint or overloaded or (staminaEnabled and fraction <= 0) or types.Actor.isSwimming(self) then
        sprinting = false
    elseif not sprintWasDown and (not staminaEnabled or (not exhausted and fraction > 0)) then
        sprinting = true
    end
    sprintWasDown = sprint
    local wanted = sprinting and SPRINT or ((walk or overloaded) and WALK or RUN)
    if wanted ~= gait then
        gait = wanted
        setGait(self, gait)
    end
end

return {
    interfaceName = 'BrutalStamina',
    interface = {
        version = 2,
        getGait = function() return gait end,
        isSprinting = function() return sprinting end,
        status = function()
            return {
                gait = gait,
                sprinting = sprinting,
                fraction = fatigueFraction(),
                exhausted = settings.get('staminaEnabled') and isExhausted() or updateVanillaExhaustion(),
                exhaustionFx = exhaustionFx.status(),
            }
        end,
        actionUsesStamina = actionUsesStamina,
        isActionExhausted = isActionExhausted,
        spendActionStamina = spendActionStamina,
        setScriptedInput = function(keys) scripted = keys end,
    },
    engineHandlers = {
        onUpdate = update,
        onFrame = function()
            if settings.get('enabled') and settings.get('staminaEnabled') then
                local fraction
                if (settings.get('staminaCombat') or settings.get('staminaSprint')) and not isGodMode() then
                    fraction = fatigueFraction()
                end
                exhaustionFx.draw(isExhausted(fraction), fraction)
            else
                exhaustionFx.destroy()
            end
        end,
        -- The engine does not save the gait; choose it again on the next update.
        onLoad = function()
            gait, sprinting, sprintWasDown, sprintExhausted, vanillaExhausted = nil, false, false, false, false
            exhaustionFx.destroy(true)
        end,
    },
}
