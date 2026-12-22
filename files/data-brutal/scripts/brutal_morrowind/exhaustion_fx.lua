-- Peripheral dark vignette + subtle chromatic aberration + heartbeat while stamina is exhausted.
local self = require('openmw.self')
local core = require('openmw.core')
local types = require('openmw.types')
local I = require('openmw.interfaces')
local postprocessing = require('openmw.postprocessing')
local hasAmbient, ambient = pcall(require, 'openmw.ambient')
local hasVfs, vfs = pcall(require, 'openmw.vfs')
local hasSettings, settings = pcall(require, 'scripts.brutal_morrowind.settings')
local hasAssets, assets = pcall(require, 'scripts.brutal_assets.effects')

local HEARTBEAT_FALLBACK = 'sound/brutal_dm/exhausted_heartbeat_01.wav'
local HEARTBEAT_VOLUME = 1.25

local shader, checked, warmed, warmFrames = nil, false, false, nil
local active
local alpha, pulseClock, previousRealTime = 0, 0, nil
local lastExhausted = false
local heartbeatChecked, heartbeatFile, heartbeatPlaying = false, nil, false

local function clamp(value, low, high)
    return math.max(low, math.min(high, value))
end

local function resolveHeartbeatFile()
    if heartbeatChecked then return heartbeatFile end
    heartbeatChecked = true
    local candidate = nil
    local entry = hasAssets and assets and assets.sounds and assets.sounds.exhausted_heartbeat
    if entry and entry.files and entry.files[1] then
        candidate = entry.files[1]
    else
        candidate = HEARTBEAT_FALLBACK
    end
    if candidate and hasVfs and vfs and vfs.fileExists and vfs.fileExists(candidate) then
        heartbeatFile = candidate
    end
    return heartbeatFile
end

local function setHeartbeat(playing)
    if not hasAmbient or not ambient or not ambient.playSoundFile then
        heartbeatPlaying = false
        return
    end
    local soundOn = not (hasSettings and settings and settings.get) or settings.get('combatSounds')
    local want = playing == true and soundOn
    local file = want and resolveHeartbeatFile() or heartbeatFile
    if not want or not file then
        if heartbeatPlaying and heartbeatFile and ambient.stopSoundFile then
            ambient.stopSoundFile(heartbeatFile)
        end
        heartbeatPlaying = false
        return
    end
    local stillPlaying = heartbeatPlaying
        and (not ambient.isSoundFilePlaying or ambient.isSoundFilePlaying(file))
    if not stillPlaying then
        ambient.playSoundFile(file, { volume = HEARTBEAT_VOLUME, pitch = 1.0, loop = true, scale = false })
        heartbeatPlaying = true
    end
end

local function setEnabled(enabled)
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

local function destroy()
    if shader and alpha ~= 0 then
        shader:setFloat('brutalExhaustAlpha', 0)
        shader:setFloat('brutalExhaustPulse', 0)
    end
    alpha, pulseClock, previousRealTime = 0, 0, nil
    lastExhausted = false
    warmFrames = nil
    warmed = false
    setHeartbeat(false)
    setActive(false)
    setEnabled(false)
end

local function visible()
    return not types.Actor.isDead(self)
        and not I.UI.getMode() and I.UI.isHudVisible()
end

local function draw(exhausted)
    local now = core.getRealTime()
    local rawDt = previousRealTime and now - previousRealTime or 0
    previousRealTime = now
    if not visible() then
        if shader and alpha ~= 0 then
            shader:setFloat('brutalExhaustAlpha', 0)
            shader:setFloat('brutalExhaustPulse', 0)
        end
        setHeartbeat(false)
        setActive(false)
        alpha, previousRealTime = 0, nil
        lastExhausted = false
        return
    end
    if rawDt < 0 or rawDt > 0.5 then
        rawDt = 0
    end
    local dt = math.max(rawDt, 0)
    lastExhausted = exhausted == true
    setHeartbeat(lastExhausted)
    if not checked then
        checked = true
        local ok, loaded = pcall(postprocessing.load, 'brutal_exhaustion')
        if ok then shader = loaded end
    end
    if not shader then return end
    -- Re-attach cleanly if PostProcessor::loadChain() cleared dynamic shaders
    -- (e.g. when the user toggles [Post Processing] enabled or reloads shaders).
    if warmed and not shader:isEnabled() then
        shader:setFloat('brutalExhaustAlpha', 0)
        shader:setFloat('brutalExhaustPulse', 0)
        setEnabled(true)
        active = nil
    end
    if not warmed then
        -- Identity warmup avoids compiling the technique on first exhaustion.
        shader:setFloat('brutalExhaustAlpha', 0)
        shader:setFloat('brutalExhaustPulse', 0)
        setEnabled(true)
        setActive(true)
        warmFrames = (warmFrames or 0) + 1
        if warmFrames >= 4 then
            warmed, warmFrames = true, nil
            setActive(false)
        end
        return
    end
    local target = lastExhausted and 1 or 0
    local previousAlpha = alpha
    alpha = alpha + clamp(target - alpha, -dt / 0.28, dt / 0.16)
    pulseClock = (pulseClock + dt * 4.4) % (math.pi * 2)
    local pulse = 0.5 + 0.5 * math.sin(pulseClock)
    if alpha > 0 or previousAlpha > 0 then
        shader:setFloat('brutalExhaustAlpha', alpha)
        shader:setFloat('brutalExhaustPulse', pulse)
    end
    setActive(alpha > 0)
end

return {
    draw = draw,
    destroy = destroy,
    status = function()
        return {
            visible = shader and shader:isEnabled() and alpha > 0.001 or false,
            alpha = alpha,
            exhausted = lastExhausted,
            warmed = warmed == true,
            heartbeatPlaying = heartbeatPlaying == true,
            heartbeatFile = heartbeatFile,
        }
    end,
}
