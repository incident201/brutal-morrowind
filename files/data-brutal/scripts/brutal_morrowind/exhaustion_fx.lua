-- Low stamina brings in a heartbeat. Only exhaustion activates the vignette and chromatic aberration.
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
local HEARTBEAT_START, HEARTBEAT_MIN = 0.30, 0.06
local HEARTBEAT_ATTACK, HEARTBEAT_RELEASE = 0.35, 0.70

local shader, checked, warmed, warmFrames = nil, false, false, nil
local active
local alpha, pulseClock, previousRealTime = 0, 0, nil
local lastExhausted = false
local heartbeatChecked, heartbeatFile, heartbeatPlaying = false, nil, false
local heartbeatIntensity, retryAt = 0, 0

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

local function stopHeartbeat()
    if heartbeatPlaying and hasAmbient and ambient.stopSoundFile and heartbeatFile then
        ambient.stopSoundFile(heartbeatFile)
    end
    heartbeatPlaying, heartbeatIntensity, retryAt = false, 0, 0
end

local function updateHeartbeat(fraction, dt, now)
    if fraction and fraction > HEARTBEAT_START and not heartbeatPlaying then return end
    if not fraction or not hasAmbient or not ambient.setSoundFileVolume or not core.sound.isEnabled()
        or (hasSettings and not settings.get('combatSounds')) then
        stopHeartbeat()
        return
    end
    local file = resolveHeartbeatFile()
    if not file or dt <= 0 or now < retryAt then return end

    -- Start quietly at 30%, reach full gain at empty, and fade in real time even during slow motion.
    local target = fraction <= HEARTBEAT_START
        and clamp(1 - (1 - HEARTBEAT_MIN) * fraction / HEARTBEAT_START, 0, 1) or 0
    local tau = target > heartbeatIntensity and HEARTBEAT_ATTACK or HEARTBEAT_RELEASE
    heartbeatIntensity = target + (heartbeatIntensity - target) * math.exp(-dt / tau)
    if target == 0 and heartbeatIntensity < 0.001 then
        stopHeartbeat()
        return
    end
    local volume = HEARTBEAT_VOLUME * heartbeatIntensity
    if heartbeatPlaying and ambient.setSoundFileVolume(file, volume) then return end

    -- A cleared audio source must not restart just to finish a fade-out.
    if target == 0 then
        stopHeartbeat()
        return
    end
    ambient.playSoundFile(file, { volume = volume, loop = true, scale = false })
    heartbeatPlaying = ambient.isSoundFilePlaying and ambient.isSoundFilePlaying(file) or false
    if not heartbeatPlaying then
        heartbeatIntensity, retryAt = 0, now + 0.5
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

local function destroy(onLoad)
    if shader and alpha ~= 0 then
        shader:setFloat('brutalExhaustAlpha', 0)
        shader:setFloat('brutalExhaustPulse', 0)
    end
    alpha, pulseClock, previousRealTime = 0, 0, nil
    lastExhausted = false
    warmFrames = nil
    warmed = false
    -- Reloading scripts recreates Lua state but can leave the old loop in the audio manager.
    if onLoad and hasAmbient and ambient.isSoundFilePlaying and resolveHeartbeatFile() then
        heartbeatPlaying = ambient.isSoundFilePlaying(heartbeatFile)
    end
    stopHeartbeat()
    setActive(false)
    setEnabled(false)
end

local function visible()
    return not core.isWorldPaused() and not types.Actor.isDead(self)
        and not I.UI.getMode() and I.UI.isHudVisible()
end

local function draw(exhausted, fraction)
    local now = core.getRealTime()
    local rawDt = previousRealTime and now - previousRealTime or 0
    previousRealTime = now
    if not visible() then
        if shader and alpha ~= 0 then
            shader:setFloat('brutalExhaustAlpha', 0)
            shader:setFloat('brutalExhaustPulse', 0)
        end
        stopHeartbeat()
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
    updateHeartbeat(fraction, dt, now)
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
            heartbeatVolume = HEARTBEAT_VOLUME * heartbeatIntensity,
            heartbeatFile = heartbeatFile,
        }
    end,
}
