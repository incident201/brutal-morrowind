local settings=require('scripts.brutal_morrowind.settings')
-- A transient simulation-speed lease. Timing comes from the player's reference
-- configuration; an unrelated change of speed must never be overwritten on exit.
local core = require('openmw.core')
local world = require('openmw.world')
local types = require('openmw.types')
local lease
local pendingScale
local pendingScaleSeen = false
local pauseStartedAt
local accepted, rejected, restored = 0, 0, 0
local seen, order = {}, {}
local lastReason = 'idle'
local function finite(n) return type(n) == 'number' and n == n and math.abs(n) < math.huge end
local function same(a, b) return math.abs(a-b) < 0.0001 end
local function queueScale(scale)
    pendingScale = scale
    pendingScaleSeen = false
    world.setSimulationTimeScale(scale)
end
local function recordOwned(l, scale)
    if not finite(scale) then return end
    local h = l.ownedHistory
    if not h then h = {}; l.ownedHistory = h end
    for i = 1, #h do
        if same(h[i], scale) then return end
    end
    h[#h + 1] = scale
    if #h > 6 then table.remove(h, 1) end
end
local function validPlayer(p)
    return p and p:isValid() and types.Player.objectIsInstance(p)
end
local function status()
    return {active = lease ~= nil, mode = lease and lease.mode or nil, scale = core.getSimulationTimeScale(),
        previous = lease and lease.previous or nil, owned = lease and lease.owned or nil,
        ramping = lease and lease.rampStart ~= nil or false,
        attackId = lease and lease.attackId or nil, clashId = lease and lease.clashId or nil,
        extended = lease and lease.extended or 0,
        remaining = lease and math.max(0, lease.expires-(pauseStartedAt or core.getRealTime())) or 0,
        accepted = accepted, rejected = rejected, restored = restored, reason = lastReason}
end
local function matchesOwned(current, l)
    if same(current, l.owned) then return true end
    if l.prevOwned and same(current, l.prevOwned) then return true end
    if l.ownedHistory then
        for i = 1, #l.ownedHistory do
            if same(current, l.ownedHistory[i]) then return true end
        end
    end
    return false
end
local function finish(reason)
    pauseStartedAt = nil
    if not lease then return end
    local old = lease
    lease = nil
    local current = core.getSimulationTimeScale()
    -- setSimulationTimeScale is queued. If cancellation arrives before our first
    -- setter runs, queue its inverse only when timescale still matches our owned
    -- target or our captured pre-lease scale — never clobber an external speed change.
    if matchesOwned(current, old) or (old.pending and same(current, old.previous)) then
        queueScale(old.previous)
        restored = restored + 1
    end
    lastReason = reason
    if validPlayer(old.player) then
        old.player:sendEvent('BrutalAdrenalineSlowMotionEnded',
            {attackId = old.attackId, clashId = old.clashId, mode = old.mode, reason = reason, extended = old.extended or 0})
    end
end
local function reject(data, reason)
    rejected = rejected + 1
    if type(data) == 'table' and validPlayer(data.player) then
        data.player:sendEvent('BrutalAdrenalineSlowMotionRejected',
            {attackId = data.attackId, reason = reason})
    end
end
local function startClash(data)
    if not settings.get('adrenalineEnabled') or not settings.get('finisherEnabled') then return end
    if type(data) ~= 'table' or not validPlayer(data.player) or types.Actor.isDead(data.player) then return end
    local clashId = data.clashId
    if not finite(clashId) or clashId <= 0 then return end
    local factor = finite(data.factor) and data.factor >= 0.05 and data.factor < 1 and data.factor or 0.10
    local duration = finite(data.duration) and data.duration > 0 and data.duration <= 6 and data.duration or 3.2
    if lease then
        -- Never downgrade an active lethal finisher slow-motion back into a clash lease.
        if lease.mode == 'finisher' then return end
        local owned = lease.previous * factor
        local currentScale = core.getSimulationTimeScale()
        local effectiveScale = pendingScale or currentScale
        lease.clashId = clashId
        lease.prevOwned = matchesOwned(currentScale, lease) and currentScale or lease.owned
        recordOwned(lease, lease.owned)
        lease.owned = owned
        recordOwned(lease, owned)
        lease.expires = core.getRealTime() + duration
        lease.rampStart = nil
        lease.rampFrom = nil
        lease.rampDuration = 0.45
        lease.endReason = nil
        lease.pending = not same(effectiveScale, owned)
        if lease.pending then
            queueScale(owned)
        end
        return
    end
    local previous = pendingScale or core.getSimulationTimeScale()
    if not finite(previous) or previous <= 0 then return end
    pauseStartedAt = nil
    local owned = previous * factor
    lease = {mode = 'clash', player = data.player, clashId = clashId, previous = previous,
        owned = owned, prevOwned = previous, ownedHistory = {owned}, expires = core.getRealTime() + duration,
        rampDuration = 0.45, pending = true}
    accepted, lastReason = accepted + 1, 'clash'
    queueScale(owned)
    data.player:sendEvent('BrutalAdrenalineSlowMotionStarted',
        {mode = 'clash', clashId = clashId, duration = duration, factor = factor})
end
local CLASH_TAIL = {
    blocked     = {hold = 0.45, ramp = 0.45},
    interrupted = {hold = 0.35, ramp = 0.45},
    hit_resolve = {hold = 0.35, ramp = 0.45},
    hit         = {hold = 0.18, ramp = 0.32},
    dodged      = {hold = 0.18, ramp = 0.35},
    miss        = {hold = 0.20, ramp = 0.40},
    missed      = {hold = 0.05, ramp = 0.20},
    obstructed  = {hold = 0.00, ramp = 0.18},
    aborted     = {hold = 0.00, ramp = 0.18},
    dead        = {hold = 0.00, ramp = 0.18},
    lethal      = {hold = 0.00, ramp = 0.18},
    clinch      = {hold = 0.18, ramp = 0.30},
    wall        = {hold = 0.25, ramp = 0.40},
}
local function endClash(data)
    if not lease or lease.mode ~= 'clash' or type(data) ~= 'table' then return end
    if data.clashId ~= nil and lease.clashId ~= data.clashId then return end
    local reason = data.reason or 'clash_end'
    if reason == 'cancelled' or reason == 'death' or reason == 'disabled' then
        finish(reason)
        return
    end
    -- Keep slow-mo briefly after the clash outcome so the sparks, deflection, block or dodge
    -- read clearly, then smoothly accelerate back to normal speed instead of a 1-frame snap.
    local tail = CLASH_TAIL[reason] or {hold = 0.25, ramp = 0.40}
    local now = core.getRealTime()
    if not lease.rampStart then
        lease.endReason = reason
        lease.rampDuration = tail.ramp
        lease.expires = math.min(lease.expires, now + tail.hold)
    end
end
local function start(data)
    if not settings.get('adrenalineEnabled') or not settings.get('finisherEnabled') then
        reject(data, 'disabled')
        return
    end
    if type(data) ~= 'table' or not validPlayer(data.player)
        or types.Actor.isDead(data.player) or not finite(data.attackId)
        or data.attackId <= 0 or data.attackId % 1 ~= 0
        or not finite(data.duration) or data.duration <= 0 or data.duration > 10
        or not finite(data.factor) or data.factor < 0.01 or data.factor >= 1 then
        reject(data, 'invalid-request')
        return
    end
    if seen[data.attackId] then reject(data, 'duplicate'); return end
    if lease and lease.mode ~= 'clash' then reject(data, 'busy'); return end
    local upgraded = lease ~= nil and lease.mode == 'clash'
    local previous = upgraded and lease.previous or (pendingScale or core.getSimulationTimeScale())
    if not finite(previous) or previous <= 0 then reject(data, 'invalid-clock'); return end
    seen[data.attackId] = true
    order[#order+1] = data.attackId
    if #order > 128 then seen[table.remove(order, 1)] = nil end
    pauseStartedAt = nil
    local owned = previous * data.factor
    local currentScale = core.getSimulationTimeScale()
    local effectiveScale = pendingScale or currentScale
    local alreadyAtTarget = same(effectiveScale, owned)
    local prevOwned = (upgraded and not matchesOwned(currentScale, lease)) and lease.owned or currentScale
    local ownedHistory = {owned}
    if upgraded then
        if lease.ownedHistory then
            for i = 1, #lease.ownedHistory do ownedHistory[#ownedHistory + 1] = lease.ownedHistory[i] end
        end
        recordOwned({ownedHistory = ownedHistory}, lease.owned)
    end
    lease = {mode = 'finisher', player = data.player, attackId = data.attackId, previous = previous,
        owned = owned, prevOwned = prevOwned, ownedHistory = ownedHistory, expires = core.getRealTime()+data.duration,
        rampDuration = 0.45, pending = not alreadyAtTarget}
    accepted, lastReason = accepted+1, 'started'
    if not alreadyAtTarget then
        queueScale(owned)
    end
    data.player:sendEvent('BrutalAdrenalineSlowMotionStarted',
        {mode = 'finisher', attackId = data.attackId, duration = data.duration, factor = data.factor, upgraded = upgraded})
end
return {
    interfaceName = 'BrutalAdrenalineTime', interface = {status = status},
    eventHandlers = {
        BrutalAdrenalineClashStart = startClash,
        BrutalAdrenalineClashEnd = endClash,
        BrutalAdrenalineSlowMotion = start,
        BrutalAdrenalineSlowMotionExtend = function(data)
            if not settings.get('adrenalineEnabled') or not settings.get('finisherEnabled') then return end
            -- A kicked ragdoll during the finisher keeps the world slowed a little longer.
            if not lease or lease.mode ~= 'finisher' or type(data) ~= 'table' or not finite(data.seconds) or data.seconds <= 0
                or not finite(data.maximum) then return end
            local seconds = math.min(data.seconds, data.maximum - (lease.extended or 0))
            if seconds <= 0 then return end
            lease.extended = (lease.extended or 0) + seconds
            if lease.rampStart then
                -- Pull back into full slow-mo if extended during the exit ramp.
                local owned = lease.rampFrom or lease.owned
                local currentScale = core.getSimulationTimeScale()
                local effectiveScale = pendingScale or currentScale
                lease.prevOwned = matchesOwned(currentScale, lease) and currentScale or lease.owned
                recordOwned(lease, lease.owned)
                lease.owned = owned
                recordOwned(lease, owned)
                lease.rampStart = nil
                lease.rampFrom = nil
                lease.expires = core.getRealTime() + seconds
                lease.pending = not same(effectiveScale, owned)
                if lease.pending then
                    queueScale(owned)
                end
            else
                lease.expires = lease.expires + seconds
            end
        end,
        BrutalAdrenalineSlowMotionCancel = function(data)
            if lease and type(data) == 'table' and data.player == lease.player
                and (data.attackId == nil or lease.attackId == data.attackId or (data.clash and lease.mode == 'clash')) then
                finish(data.reason or 'cancelled')
            end
        end,
        BrutalAdrenalineSlowMotionQuery = function(data)
            if type(data) == 'table' and validPlayer(data.player) then
                local s = status(); s.queryId = data.queryId
                data.player:sendEvent('BrutalAdrenalineSlowMotionStatus', s)
            end
        end,
    },
    engineHandlers = {
        onUpdate = function(dt)
            if not settings.get('adrenalineEnabled') or not settings.get('finisherEnabled') then
                finish('disabled')
                return
            end
            if not lease then
                pauseStartedAt = nil
                if pendingScale then
                    if same(core.getSimulationTimeScale(), pendingScale) or pendingScaleSeen then
                        pendingScale = nil
                        pendingScaleSeen = false
                    elseif dt and dt > 0 then
                        -- Wait one full synchronizedUpdate() cycle before clearing a queued restore.
                        pendingScaleSeen = true
                    end
                end
                return
            end
            if not validPlayer(lease.player) or types.Actor.isDead(lease.player) then finish('death'); return end
            if not dt or dt <= 0 then
                pauseStartedAt = pauseStartedAt or core.getRealTime()
                return
            end
            if pauseStartedAt then
                local paused = core.getRealTime() - pauseStartedAt
                if paused > 0 then
                    lease.expires = lease.expires + paused
                    if lease.rampStart then lease.rampStart = lease.rampStart + paused end
                end
                pauseStartedAt = nil
            end
            local current = core.getSimulationTimeScale()
            if same(current, lease.owned) then
                lease.pending = false
                if pendingScale and same(current, pendingScale) then pendingScale = nil end
                if not lease.rampStart then
                    lease.prevOwned = lease.owned
                    lease.ownedHistory = {lease.owned}
                end
            elseif matchesOwned(current, lease) then
                -- Queued scale transition still applying from previous frame(s).
            else
                finish('external-speed-change')
                return
            end
            local now = core.getRealTime()
            if now >= lease.expires then
                local rampDur = lease.rampDuration or 0
                if rampDur <= 0 then
                    finish(lease.endReason or 'expired')
                    return
                end
                if not lease.rampStart then
                    lease.rampStart = now
                    lease.rampFrom = lease.owned
                end
                local u = math.min(1, math.max(0, (now - lease.rampStart) / rampDur))
                if u >= 1 then
                    finish(lease.endReason or 'expired')
                    return
                end
                -- Quadratic ease-in accelerates smoothly from 0.10x to 1.0x without an abrupt initial jump.
                local target = lease.rampFrom + (lease.previous - lease.rampFrom) * (u * u)
                if not same(target, lease.owned) then
                    lease.prevOwned = lease.owned
                    recordOwned(lease, lease.owned)
                    lease.owned = target
                    recordOwned(lease, target)
                    lease.pending = true
                    queueScale(target)
                end
            end
        end,
        onPlayerAdded = function()
            finish('player-added')
            pendingScale = nil
            pendingScaleSeen = false
        end,
        onSave = function()
            if lease then
                return {previous = lease.previous, owned = lease.owned, prevOwned = lease.prevOwned}
            end
        end,
        onLoad = function(data)
            lease = nil
            pendingScale = nil
            pendingScaleSeen = false
            if data and world._isLoadingSave and not world._isLoadingSave()
                and finite(data.previous) and data.previous > 0 and finite(data.owned) then
                local cur = core.getSimulationTimeScale()
                if same(cur, data.owned) or (finite(data.prevOwned) and same(cur, data.prevOwned)) then
                    queueScale(data.previous)
                end
            end
            pauseStartedAt = nil
            seen, order = {}, {}
            accepted, rejected, restored = 0, 0, 0
            lastReason = 'loaded'
        end,
    },
}
