-- Authored screen-space streaks; this module only observes slide movement.
local self = require('openmw.self')
local core = require('openmw.core')
local types = require('openmw.types')
local I = require('openmw.interfaces')
local postprocessing = require('openmw.postprocessing')
local shader, checked, warmed, warmFrames = nil, false, false, nil
local active
local alpha, clock, speed, phase, readyFlag = 0, 0, 0, 0, false
local previousRealTime, previousSimulationTime, previousPosition, previousCell, sampleAge

local function clamp(value, low, high)
    return math.max(low, math.min(high, value))
end

local function setEnabled(enabled)
    -- Re-enabling a current member rebuilds OpenMW's postprocess render targets.
    if shader and shader:isEnabled() ~= enabled then
        if enabled then shader:enable() else shader:disable() end
    end
end

local function setActive(value)
    if shader and active ~= value then
        shader:setActive(value)
        active = value
    end
end

local function resetSamples()
    previousSimulationTime, previousPosition, previousCell = nil, nil, nil
    sampleAge = 0
    speed, phase, readyFlag = 0, 0, false
end

local function destroy()
    if shader and alpha ~= 0 then shader:setFloat('brutalSlideAlpha', 0) end
    alpha, clock, previousRealTime = 0, 0, nil
    warmFrames = nil
    warmed = false
    setActive(false)
    setEnabled(false)
    resetSamples()
end

local function visible()
    local fightingOk = types.Player.getControlSwitch(self, types.Player.CONTROL_SWITCH.Fighting)
        or (I.BrutalQuickLootCompat and I.BrutalQuickLootCompat.isHudOpen())
    return not types.Actor.isDead(self) and types.Actor.canMove(self)
        and not I.UI.getMode() and I.UI.isHudVisible()
        and types.Player.getControlSwitch(self, types.Player.CONTROL_SWITCH.Controls)
        and fightingOk
end

local function sampleMovement(state, slideReady, runSpeed, simulationTime, realDt)
    local position = self.position
    local nextPhase = state and state.phase or 0
    local activeMotion = nextPhase ~= 0 or slideReady == true
    local simDt = previousSimulationTime and simulationTime - previousSimulationTime or 0
    sampleAge = (sampleAge or 0) + realDt
    if not activeMotion then
        speed = 0
    elseif previousPosition and previousCell == self.cell and simDt > 0 and simDt <= 0.25
        and sampleAge >= 0.035 then
        local measured = (position - previousPosition):length() / simDt
        -- Ignore teleports and cell changes. Account for downhill travel in 3D.
        if measured == measured and measured < 1600 then
            speed = speed + (measured - speed) * (1 - math.exp(-sampleAge / 0.065))
        else
            speed = 0
        end
    elseif simDt < 0 or simDt > 0.25 or previousCell ~= self.cell then
        speed = 0
    end
    if slideReady == true and runSpeed and runSpeed > speed then
        speed = runSpeed
    end
    -- Average over a few render frames so fixed physics steps at a high render
    -- rate cannot make an unmoving/moving alternation flash the screen effect.
    if not activeMotion or not previousPosition or sampleAge >= 0.035
        or previousCell ~= self.cell or simDt < 0 or simDt > 0.25 then
        previousPosition, previousCell, previousSimulationTime = position, self.cell, simulationTime
        sampleAge = 0
    end
    phase = nextPhase
    readyFlag = slideReady == true
end

local function draw(state, slideReady, runSpeed)
    local now = core.getRealTime()
    local rawDt = previousRealTime and now - previousRealTime or 0
    previousRealTime = now
    if not visible() then
        if shader and alpha ~= 0 then shader:setFloat('brutalSlideAlpha', 0) end
        setActive(false)
        alpha, previousRealTime = 0, nil
        resetSamples()
        return
    end
    -- A resumed frame must not replay an old slide's screen flash.
    if rawDt < 0 or rawDt > 0.5 then
        if shader and alpha ~= 0 then shader:setFloat('brutalSlideAlpha', 0) end
        alpha = 0
        resetSamples()
        rawDt = 0
    end
    local dt = math.max(rawDt, 0)
    sampleMovement(state, slideReady, runSpeed, core.getSimulationTime(), dt)
    if not checked then
        checked = true
        local ok, loaded = pcall(postprocessing.load, 'brutal_slide_speed')
        if ok then shader = loaded end
    end
    if not shader then return end
    -- Re-attach cleanly if PostProcessor::loadChain() cleared dynamic shaders
    -- (e.g. when the user toggles [Post Processing] enabled or reloads shaders).
    if warmed and not shader:isEnabled() then
        shader:setFloat('brutalSlideAlpha', 0)
        shader:setFloat('brutalSlideClock', clock)
        setEnabled(true)
        active = nil
    end
    if not warmed then
        -- Identity warmup avoids compiling the technique on the first slide.
        shader:setFloat('brutalSlideAlpha', 0)
        shader:setFloat('brutalSlideClock', 0)
        setEnabled(true)
        setActive(true)
        warmFrames = (warmFrames or 0) + 1
        if warmFrames >= 4 then
            warmed, warmFrames = true, nil
            setActive(false)
        end
        return
    end
    local motion = clamp((speed - 25) / 545, 0, 1)
    if phase == 0 and readyFlag then
        motion = math.max(motion, 0.65)
    end
    local blend = state and clamp(state.blend or 0, 0, 1) or 0
    local weight = phase == 1 and (0.4 + 0.6 * math.sqrt(blend))
        or phase == 2 and 1 or phase == 3 and math.sqrt(blend) * 0.7
        or (readyFlag and 0.78 or 0)
    local target = weight * math.sqrt(motion)
    local previousAlpha = alpha
    alpha = alpha + clamp(target - alpha, -dt / 0.18, dt / 0.11)
    -- A real-time phase stays fluid during adrenaline's 0.1 simulation scale.
    -- Both shader layers repeat exactly at 1024, avoiding long-session drift.
    clock = (clock + dt * (1.1 + motion * 0.6)) % 1024
    if alpha > 0 or previousAlpha > 0 then
        shader:setFloat('brutalSlideClock', clock)
        shader:setFloat('brutalSlideAlpha', alpha)
    end
    -- Keep allocated targets for fast entry, but skip the pass completely
    -- once the streaks finish fading. No chain rebuild occurs on a slide.
    setActive(alpha > 0)
end

return {
    draw = draw,
    destroy = destroy,
    status = function()
        return {visible=shader and shader:isEnabled() and alpha > 0.001 or false,
            alpha=alpha, clock=clock, speed=speed, phase=phase, ready=readyFlag, warmed=warmed}
    end,
}
