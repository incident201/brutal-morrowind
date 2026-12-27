local self = require('openmw.self')
local core = require('openmw.core')
local types = require('openmw.types')
local util = require('openmw.util')
local nearby = require('openmw.nearby')
local input = require('openmw.input')
local async = require('openmw.async')
local bindings = require('scripts.brutal_morrowind.input_bindings')
local animation = require('openmw.animation')
local ui = require('openmw.ui')
local camera = require('openmw.camera')
local I = require('openmw.interfaces')
local settings = require('scripts.brutal_morrowind.settings')
local C = require('scripts.brutal_morrowind.config')
local materialUtil = require('scripts.brutal_morrowind.material_util')
local cooldown, windup = 0, nil
local activeKick, activeKickSpeed
local nativeKickSweep = type(types.Actor.armBrutalPlayerKick) == 'function'
local nativeBashSweep = type(types.Actor.armBrutalShieldBash) == 'function'
local lastKickContact, lastKickDirection = nil, nil

-- Bullet time: during the finisher's slow motion the kick keeps real-time speed,
-- so its blow lands within the two real seconds. Returns the world time scale.
local function kickTimeScale()
    local scale = core.getSimulationTimeScale()
    return (scale > 0 and scale < 1) and math.max(0.01, scale) or 1
end
local lastResult, strikes = 'ready', 0
local ragdollHits = 0
local physicsAvailable = false
local superKickAvailable, superKickSerial = false, 0
local hasShieldBlock, setShieldBlock = pcall(function() return types.Actor.setShieldBlock end)
local blockHeld = false
local isBlockRaised = types.Actor.isShieldBlockRaised
local bash, bashWindup, bashes, usePrev, guardPress = nil, nil, 0, false, nil
local pendingNpcMove = nil
local lastNpcMoveResult = nil

local VALID_NPC_MOVES = { grab = true, jump = true, kick = true, bash = true, shove = true, shoulder = true }

local function findNearbyActorByQuery(query)
    local q = query:lower()
    local bestExact, bestExactDist = nil, math.huge
    local bestSub, bestSubDist = nil, math.huge
    for _, actor in ipairs(nearby.actors) do
        if actor ~= self and actor:isValid() and not types.Actor.isDead(actor) then
            local id = (actor.recordId or ''):lower()
            local dist = (actor.position - self.position):length()
            if id == q and dist < bestExactDist then
                bestExact, bestExactDist = actor, dist
            elseif id:find(q, 1, true) and dist < bestSubDist then
                bestSub, bestSubDist = actor, dist
            end
        end
    end
    return bestExact or bestSub
end

local function queueNpcMove(target, move)
    if not VALID_NPC_MOVES[move] then
        return false, 'unknown move (use grab, jump, kick, bash, shove, or shoulder)'
    end
    if not target or not target:isValid() or target == self or not types.Actor.objectIsInstance(target) then
        return false, 'select an enemy actor in console (or pass actor id, e.g. "npcjump umbra")'
    end
    if types.Actor.isDead(target) then
        return false, 'selected actor is dead'
    end
    lastNpcMoveResult = nil
    pendingNpcMove = {
        target = target,
        move = move,
        wait = 0,
        engaged = false,
        drawnAt = nil,
    }
    return true
end

local function updatePendingNpcMove(dt)
    local req = pendingNpcMove
    if not req then return end
    local target = req.target
    if not target or not target:isValid() or types.Actor.isDead(target) then
        pendingNpcMove = nil
        return
    end
    req.wait = req.wait + dt
    local stance = types.Actor.getStance(target)
    local drawing = req.move ~= 'grab' and stance ~= types.Actor.STANCE.Weapon
        and not (req.move == 'shove' and stance == types.Actor.STANCE.Spell)
    local jump = req.move == 'jump'
    local far = false
    if jump then
        -- Leave room for movement between this sample and the 420-unit engine check.
        local d = target.position - self.position
        far = d.x * d.x + d.y * d.y > 380 * 380
        if not far then req.nearAt = req.nearAt or req.wait end
    end
    if (drawing or far) and not req.engaged then
        req.engaged = true
        core.sendGlobalEvent('BrutalNpcMovePrepare', { actor = target, player = self })
    end
    if drawing then
        req.drawnAt = nil
        if jump then
            if req.wait < 6 and (far or req.wait - (req.nearAt or 0) < 1.25) then return end
        elseif req.wait < 1.25 then
            return
        end
    elseif req.engaged or jump then
        -- Watch the draw while approaching. Even a drawn weapon may be
        -- entering its holster on the frame the console closes.
        req.drawnAt = req.drawnAt or req.wait
        if req.wait - req.drawnAt < (req.engaged and 0.25 or 0.05) then return end
    end
    if jump and req.wait < 6 and (far or not types.Actor.isOnGround(target) or not types.Actor.isOnGround(self)) then
        return
    end
    pendingNpcMove = nil
    core.sendGlobalEvent('BrutalNpcMoveRequest', { actor = target, player = self, move = req.move })
end

local function handleNpcMoveConsole(mode, command, selectedObject)
    if mode ~= '' then return end
    local trimmed = command:match('^%s*(.-)%s*$')
    if not trimmed or trimmed == '' then return end
    local head, rest = trimmed:match('^(%S+)%s*(.-)$')
    if not head then return end
    head = head:lower()
    local move, query = nil, rest
    if head == 'npcgrab' then move = 'grab'
    elseif head == 'npcjump' then move = 'jump'
    elseif head == 'npckick' then move = 'kick'
    elseif head == 'npcbash' then move = 'bash'
    elseif head == 'npcmove' then
        local m, q = rest:match('^(%S+)%s*(.-)$')
        if not m then
            ui.printToConsole('Usage: npcmove <grab|jump|kick|bash|shove|shoulder> [actor_id]  (or npcgrab / npcjump / npckick / npcbash)', ui.CONSOLE_COLOR.Info)
            return
        end
        move, query = m:lower(), q
    else
        return
    end
    local target = (query and query ~= '') and findNearbyActorByQuery(query) or selectedObject
    local ok, err = queueNpcMove(target, move)
    if not ok then
        ui.printToConsole('[Brutal] ' .. err, ui.CONSOLE_COLOR.Error)
        return
    end
    ui.printToConsole(string.format('[Brutal] Queued "%s" on %s — close console to execute',
        move, target.recordId or tostring(target)), ui.CONSOLE_COLOR.Info)
end

local function sliding()
    if not I.BrutalSlide then return false end
    if I.BrutalSlide.getPhase then return I.BrutalSlide.getPhase() ~= 0 end
    return I.BrutalSlide.status().phase ~= 0
end
local function pairedAction()
    if types.Actor.isHeldByNpc(self) or types.Actor.getKnockedDown(self) then return true end
    if not I.BrutalClinch then return false end
    if I.BrutalClinch.isBusy then return I.BrutalClinch.isBusy() end
    local s=I.BrutalClinch.status()
    return s.active or s.pending
end
local function carrying()
    if not I.BrutalObjectGrab then return false end
    if I.BrutalObjectGrab.isActive then return I.BrutalObjectGrab.isActive() end
    return I.BrutalObjectGrab.status().active
end
local function crouched()
    if self.controls.sneak then return true end
    if not I.BrutalSlide then return false end
    if I.BrutalSlide.isLow then return I.BrutalSlide.isLow() end
    return I.BrutalSlide.status().low
end

local function propAimVectors()
    local camPos = camera.getViewPosition()
    local forward = camera.viewportToWorldVector(util.vector2(.5,.5)):normalize()
    local eyePos = camera.getMode() == camera.MODE.FirstPerson and camPos
        or (self.position + util.vector3(0, 0, 110))
    return eyePos, forward
end

local function isKickableItem(item)
    if not item or not item:isValid() or not item.enabled then return false end
    if types.Light.objectIsInstance(item) then
        local rec = types.Light.record(item)
        return rec ~= nil and rec.isCarriable
    end
    if type(types.Actor.canHoldObject) == 'function' then
        return types.Actor.canHoldObject(item)
    end
    return types.Item.objectIsInstance(item)
end

local kickVisualTarget = nil
local kickVisualSeq = 0
local pendingKickProps = nil
local bashVisualTarget = nil
local bashVisualSeq = 0

local function hasPropLos(eyePos, item, center, halfZ, radius, physMask, visualHint)
    if visualHint == item then return true end
    local function clearTo(pt)
        local delta = pt - eyePos
        local len = delta:length()
        if len <= 4 then return true end
        -- Stop at the item's front face so flat dishes/books flush on a table or shelf
        -- do not clip the supporting furniture behind them.
        local trim = math.min(len * 0.15, math.max(3, radius * 0.5))
        local dest = eyePos + delta * ((len - trim) / len)
        local ray = nearby.castRay(eyePos, dest, {ignore = self, collisionType = physMask})
        return not ray.hit or ray.hitObject == item
    end
    if clearTo(center) then return true end
    if halfZ > 2 then
        -- Items set back on an upper shelf can have their lower center grazed by the
        -- shelf lip from eye level; test the visible upper part as well.
        if clearTo(center + util.vector3(0, 0, math.min(12, halfZ * 0.7))) then return true end
    end
    local horiz = util.vector3(center.x - eyePos.x, center.y - eyePos.y, 0)
    local hLen = horiz:length()
    if hLen > 8 and radius > 3 then
        -- Items tucked under an overhanging upper shelf plank can still expose their front edge.
        local towardEye = horiz * (-math.min(10, radius * 0.6) / hLen)
        if clearTo(center + towardEye) then return true end
    end
    return false
end

-- Static furniture and containers are not in nearby.items. Only strike the
-- first solid surface actually reached by the foot/shield or crosshair.
local function sceneryTarget(direction, bash, aimed)
    if not types.Actor.getSceneryMass then return end
    local mask = nearby.COLLISION_TYPE.World + nearby.COLLISION_TYPE.Door + nearby.COLLISION_TYPE.HeightMap
    local reach = bash and math.min(C.reach, 130) or C.reach
    local function probe(start, delta)
        local hit = nearby.castRay(start, start + delta, {ignore = self, collisionType = mask})
        if not hit.hit or not hit.hitObject or not hit.hitObject:isValid() then return end
        local d = hit.hitPos - self.position
        if d.x*d.x + d.y*d.y > reach*reach or d.z < -15 or d.z > 130 then return end
        if types.Actor.getSceneryMass(hit.hitObject) > 0 then
            -- Keep the actual surface witness through the delayed ragdoll
            -- query. A point just outside the surface also disambiguates
            -- the near side of a thin or hollow shape for the Jolt query.
            return hit.hitObject, hit.hitPos - delta:normalize()
        end
    end
    if aimed then
        local eye, forward = propAimVectors()
        return probe(eye, forward * (reach + 45))
    end
    local heights = bash and {72, 49} or activeKick == 'brutal_kick1h_low' and {20, 8, 40} or {80, 40, 23, 8}
    for _, height in ipairs(heights) do
        local item, contact = probe(self.position + util.vector3(0, 0, height), direction * reach)
        if item then return item, contact end
    end
end

-- Older engines without native strike sweeps still need the Lua target selectors.
local function choosePropTargets(direction)
    local eyePos, aimForward = propAimVectors()
    local physMask = nearby.COLLISION_TYPE.World + nearby.COLLISION_TYPE.Door + nearby.COLLISION_TYPE.HeightMap
    local aimBest, aimScore = nil, -math.huge
    local footBest, footDist = nil, C.reach
    local reachable = {}
    for _, item in ipairs(nearby.items) do
        if isKickableItem(item) then
            local box = item:getBoundingBox()
            local center = box and box.center or item.position
            local halfSize = box and box.halfSize or util.vector3(0, 0, 0)
            local radius = halfSize:length()
            local offset = center - self.position
            local flat = util.vector3(offset.x, offset.y, 0)
            local flatDist = flat:length()
            local toEye = center - eyePos
            local eyeDist = toEye:length()
            if flatDist <= C.reach + 15 and eyeDist > 1 and eyeDist <= C.reach + 35
                and offset.z >= -35 and offset.z <= 155 then
                local aimDot = (toEye / eyeDist):dot(aimForward)
                local aimed = aimDot >= 0.80
                local floorKick = not aimed and flatDist > 1 and flatDist <= C.reach
                    and offset.z <= 75 and (flat / flatDist):dot(direction) >= C.cone
                local entry = {
                    item = item, center = center, halfZ = halfSize.z, radius = radius,
                    flatDist = flatDist, aimDot = aimDot, aimed = aimed, floorKick = floorKick,
                }
                reachable[#reachable + 1] = entry
                if aimed or floorKick then
                    entry.hasLos = hasPropLos(eyePos, item, center, halfSize.z, radius, physMask, kickVisualTarget)
                end
                if entry.hasLos then
                    if aimed then
                        local score = (item == kickVisualTarget and 10 or 0) + aimDot - eyeDist * 0.0005
                        if score > aimScore then aimBest, aimScore = entry, score end
                    elseif flatDist < footDist then
                        footBest, footDist = entry, flatDist
                    end
                end
            end
        end
    end
    local primary = aimBest or footBest
    if not primary or primary.item ~= kickVisualTarget then
        local scenery, contact = sceneryTarget(direction, false, true)
        if not scenery and not primary then scenery, contact = sceneryTarget(direction, false, false) end
        if scenery then return { { item = scenery, contact = contact, dist = 0 } } end
    end
    if not primary then return {} end

    -- Gather densely clustered props around the boot's strike zone so kicking into
    -- a pile of cups, plates or weapons scatters the whole cluster naturally.
    local clusterRadius = 42
    local cluster = { { item = primary.item, center = primary.center, dist = 0 } }
    for _, entry in ipairs(reachable) do
        if entry.item ~= primary.item then
            local d = (entry.center - primary.center):length()
            if d <= clusterRadius or (entry.aimed and entry.aimDot >= 0.86) or (entry.floorKick and d <= 60) then
                -- A failed ray test is also conclusive within this strike.
                if entry.hasLos == nil then
                    entry.hasLos = hasPropLos(eyePos, entry.item, entry.center, entry.halfZ, entry.radius,
                        physMask, kickVisualTarget)
                end
                if entry.hasLos then
                    cluster[#cluster + 1] = { item = entry.item, center = entry.center, dist = d }
                end
            end
        end
    end
    table.sort(cluster, function(a, b) return a.dist < b.dist end)
    local result = {}
    for i = 1, math.min(12, #cluster) do
        result[i] = cluster[i]
    end
    return result
end

local function applyPropKick(props, baseDirection)
    if not props or #props == 0 then return false end
    local baseDir = util.vector3(baseDirection.x, baseDirection.y, 0)
    if baseDir:length() < 0.01 then return false end
    baseDir = baseDir:normalize()
    local primaryCenter = props[1].center
    local sent = 0
    for i, entry in ipairs(props) do
        local item = entry.item
        if item and item:isValid() then
            local dir = baseDir
            local decay = 1.0
            if i > 1 and primaryCenter and entry.center then
                local spread = entry.center - primaryCenter
                spread = util.vector3(spread.x, spread.y, 0)
                local spreadLen = spread:length()
                if spreadLen > 1.0 then
                    local fanWeight = math.min(0.45, spreadLen / 75.0)
                    dir = (baseDir + (spread / spreadLen) * fanWeight):normalize()
                end
                decay = math.max(0.55, 1.0 - (entry.dist or 0) * 0.008)
            end
            core.sendGlobalEvent('BrutalPropImpulse', {
                item = item, attacker = self, direction = dir, decay = decay, contact = entry.contact,
            })
            sent = sent + 1
        end
    end
    if sent > 0 then
        if settings.get('combatSounds') then core.sound.playSound3d('Brutal Kick Hit', self) end
        lastResult = 'prop'
        strikes = strikes + 1
        return true
    end
    return false
end

-- The kick event leads full extension. Sweep the displayed boot until
-- it reaches the selected furnishing, without retargeting through a gap
-- in a chair or changing the timing of hits on actors or ragdolls.
local bootStrike
local function kickPropGroup(props, direction)
    local contact = props[1] and props[1].contact
    local boot = contact and types.Actor.getKickFootPosition(self)
    if not boot then return applyPropKick(props, direction) end
    bootStrike = { props = props, direction = direction, previous = boot, remaining = .11 }
end

local function updateBootStrike(dt)
    local strike = bootStrike
    local primary = strike.props[1]
    if not activeKick or not primary.item:isValid() or not settings.get('dynamicProps') then
        bootStrike = nil
        return
    end
    local boot = types.Actor.getKickFootPosition(self)
    strike.remaining = strike.remaining - dt
    if boot then
        local mask = nearby.COLLISION_TYPE.World + nearby.COLLISION_TYPE.Door + nearby.COLLISION_TYPE.HeightMap
        local hit = nearby.castRay(strike.previous, boot, { radius = 6, collisionType = mask })
        if hit.hitObject == primary.item then
            primary.contact = hit.hitPos + hit.hitNormal
        else
            -- Sample the outgoing stroke one leg length in front of the
            -- player. At full extension the low kick is already lifting.
            -- Interpolate across frames so slower rendering keeps the same
            -- strike height for props beyond the reach of the actual mesh.
            local step = boot - strike.previous
            local distance = (boot - self.position):dot(strike.direction)
            local advance = step:dot(strike.direction)
            if not strike.extension and distance >= 60 and advance > 0 then
                strike.extension = boot - step * math.min(1, (distance - 60) / advance)
            end
            if strike.remaining > 0 then
                strike.previous = boot
                return
            end
            if strike.extension then
                local point = strike.extension
                local reach = C.reach - (point - self.position):dot(strike.direction)
                local projected = nearby.castRay(point, point + strike.direction * reach,
                    { ignore = self, collisionType = mask })
                if projected.hitObject == primary.item then
                    primary.contact = projected.hitPos + projected.hitNormal
                end
            end
        end
    end
    -- For gaps in the collider keep the original surface hit.
    bootStrike = nil
    applyPropKick(strike.props, strike.direction)
end

local function chooseBashPropTargets(direction)
    local eyePos, aimForward = propAimVectors()
    local physMask = nearby.COLLISION_TYPE.World + nearby.COLLISION_TYPE.Door + nearby.COLLISION_TYPE.HeightMap
    local bashReach = math.min(C.reach, 130)
    local candidates = {}
    for _, item in ipairs(nearby.items) do
        if isKickableItem(item) then
            local box = item:getBoundingBox()
            local center = box and box.center or item.position
            local halfSize = box and box.halfSize or util.vector3(0, 0, 0)
            local radius = halfSize:length()
            local offset = center - self.position
            local flat = util.vector3(offset.x, offset.y, 0)
            local flatDist = flat:length()
            local toEye = center - eyePos
            local eyeDist = toEye:length()
            if flatDist <= bashReach + 12 and eyeDist > 1 and eyeDist <= bashReach + 30
                and offset.z >= -35 and offset.z <= 155 then
                local aimDot = (toEye / eyeDist):dot(aimForward)
                local flatDot = flatDist > 1 and (flat / flatDist):dot(direction) or 1
                local inShieldArc = aimDot >= 0.78 or (flatDist <= bashReach and flatDot >= 0.72 and offset.z >= 10)
                if inShieldArc and hasPropLos(eyePos, item, center, halfSize.z, radius, physMask, bashVisualTarget) then
                    local score = (item == bashVisualTarget and 10 or 0) + aimDot - eyeDist * 0.002
                    table.insert(candidates, {item = item, score = score})
                end
            end
        end
    end
    table.sort(candidates, function(a, b) return a.score > b.score end)
    if not candidates[1] or candidates[1].item ~= bashVisualTarget then
        local scenery, contact = sceneryTarget(direction, true, true)
        if not scenery and not candidates[1] then scenery, contact = sceneryTarget(direction, true, false) end
        if scenery then return {scenery}, contact end
    end
    local result = {}
    for i = 1, math.min(4, #candidates) do
        result[i] = candidates[i].item
    end
    return result
end

local function chooseTarget()
    local origin = self.position + util.vector3(0, 0, 55)
    local forward = self.rotation * util.vector3(0, 1, 0)
    forward = util.vector3(forward.x, forward.y, 0):normalize()
    local target, closest = nil, C.reach
    for _, actor in ipairs(nearby.actors) do
        if actor ~= self and not types.Actor.isDead(actor) then
            local offset = actor.position - self.position
            local flat = util.vector3(offset.x, offset.y, 0)
            local half = types.Actor.getPathfindingAgentBounds(actor).halfExtents
            -- Reach ends at the body, not at its centre: a kwama queen's middle is out of any boot's range.
            local distance = math.max(1.01, flat:length() - math.max(0, math.max(half.x, half.y) - 40))
            if distance > 1 and distance <= closest and math.abs(offset.z) < 90 + math.max(0, half.z - 64)
                and flat:normalize():dot(forward) >= C.cone then
                local aim = actor.position + util.vector3(0, 0, math.min(55, half.z))
                local hit = nearby.castRay(origin, aim, {ignore = self})
                if not hit.hit or hit.hitObject == actor then
                    target, closest = actor, distance
                end
            end
        end
    end
    return target, forward
end

local function canKick()
    local switches = types.Player.CONTROL_SWITCH
    return types.Player.getControlSwitch(self, switches.Controls)
        and types.Player.getControlSwitch(self, switches.Fighting) and not I.UI.getMode()
        and not types.Actor.isDead(self) and not types.NPC.isWerewolf(self)
        and types.Actor.canMove(self) and not types.Actor.isSwimming(self)
end

local function isActionExhausted()
    if I.BrutalStamina and type(I.BrutalStamina.isActionExhausted) == 'function' then
        return I.BrutalStamina.isActionExhausted()
    end
    if settings.get('staminaCombat') and types.Actor.isAttackExhausted and types.Actor.isAttackExhausted(self) then
        return true
    end
    local fatigue = types.Actor.stats.dynamic.fatigue(self)
    return fatigue.current <= 0
end

local function spendActionStamina(units)
    if I.BrutalStamina and type(I.BrutalStamina.spendActionStamina) == 'function' then
        I.BrutalStamina.spendActionStamina(units)
        return
    end
    local fatigue = types.Actor.stats.dynamic.fatigue(self)
    fatigue.current = math.max(0, fatigue.current - fatigue.base * units / C.staminaMax)
end

local function tryKick()
    if not settings.get('kickEnabled') then
        lastResult = 'disabled'
        return false, lastResult
    end
    if not canKick() or crouched() then
        lastResult = 'unavailable'
        return false, lastResult
    end
    -- A kick interrupts any sword phase (the engine cancels its pending hit), but
    -- not an unfinished kick: its own animation is the kick's cooldown.
    if bash or sliding() or pairedAction() or carrying() or animation.getCompletion(self, 'brutal_kick') ~= nil
        or animation.getCompletion(self, 'brutal_kick1h') ~= nil
        or animation.getCompletion(self, 'brutal_kick1h_low') ~= nil then
        lastResult = 'busy'
        return false, lastResult
    end
    if cooldown > 0 then lastResult = 'cooldown'; return false, lastResult end
    -- Like a low-stamina slide, a kick still launches while any stamina remains;
    -- stamina is spent upfront (including misses/air kicks), draining to 0 on a
    -- low-stamina kick and locking the next kick until exhaustion recovers.
    if isActionExhausted() then
        lastResult = 'exhausted'
        ui.showMessage('Too exhausted to kick')
        return false, lastResult
    end
    spendActionStamina(C.kickStaminaNpc)
    cooldown, lastResult = C.cooldown, 'windup'
    if nativeKickSweep then
        windup = nil
    else
        windup = C.windup
    end
    kickVisualTarget = nil
    pendingKickProps = nil
    lastKickContact, lastKickDirection = nil, nil
    if not nativeKickSweep then
        kickVisualSeq = kickVisualSeq + 1
        local visualSeq = kickVisualSeq
        local visualEye, visualForward = propAimVectors()
        nearby.asyncCastRenderingRay(async:callback(function(hit)
            if visualSeq == kickVisualSeq and windup and hit and hit.hit and isKickableItem(hit.hitObject) then
                kickVisualTarget = hit.hitObject
            end
        end), visualEye, visualEye + visualForward * (C.reach + 35), {ignore = self})
    end
    self:sendEvent('BreakInvisibility', {})
    local kickGroup = 'brutal_kick'
    local kickMask = animation.BLEND_MASK.All
    local weapon = types.Actor.getEquipment(self, types.Actor.EQUIPMENT_SLOT.CarriedRight)
    if types.Actor.getStance(self)==types.Actor.STANCE.Weapon and weapon and types.Weapon.objectIsInstance(weapon) then
        local t, W = types.Weapon.record(weapon).type, types.Weapon.TYPE
        if (t==W.ShortBladeOneHand or t==W.LongBladeOneHand or t==W.BluntOneHand or t==W.AxeOneHand
            or t==W.BluntTwoWide or t==W.SpearTwoWide)
            and animation.hasGroup(self,'brutal_kick1h') then kickGroup='brutal_kick1h' end
    end
    if kickGroup=='brutal_kick' and settings.get('firstPersonAnimations')=='darkMessiah'
        and camera.getMode()==camera.MODE.FirstPerson and animation.hasGroup(self,'brutal_kick1h') then
        -- Reuse the authored body/camera kick, keeping the current arm pose.
        -- The old generic kick has neither the viewmodel eye carrier nor
        -- the matching body pose, which exposes the top of the raised leg.
        kickGroup='brutal_kick1h'
        kickMask=animation.BLEND_MASK.LowerBody + animation.BLEND_MASK.Torso
    end
    if not nativeKickSweep then
        -- Legacy fallback when running on an older engine without procedural pitch steering.
        if kickGroup=='brutal_kick1h' and camera.getPitch() >= C.lowKickPitch
            and animation.hasGroup(self,'brutal_kick1h_low') then kickGroup='brutal_kick1h_low' end
        if kickGroup=='brutal_kick1h_low' and C.lowWindup then windup = C.lowWindup end
    end
    if animation.hasGroup(self, kickGroup) then
        activeKick, activeKickSpeed = kickGroup, 1 / kickTimeScale()
        I.AnimationController.playBlendedAnimation(kickGroup, {
            priority = animation.PRIORITY.Scripted, blendMask = kickMask,
            startPoint = 0, speed = activeKickSpeed, autoDisable = true, loops = 0,
        })
        if nativeKickSweep then
            local superKickId = 0
            local superKickReady = false
            if I.BrutalAdrenaline then
                if type(I.BrutalAdrenaline.canSuperKick) == 'function' then
                    superKickReady = I.BrutalAdrenaline.canSuperKick() == true
                elseif type(I.BrutalAdrenaline.isReady) == 'function' then
                    superKickReady = I.BrutalAdrenaline.isReady() == true
                else
                    superKickReady = I.BrutalAdrenaline.status().ready == true
                end
            end
            if superKickAvailable and settings.get('superKickEnabled') and settings.get('adrenalineEnabled')
                and settings.get('ragdollEnabled') and superKickReady then
                superKickSerial = superKickSerial + 1
                superKickId = math.floor(core.getRealTime() * 1000) * 256 + superKickSerial % 256
            end
            types.Actor.armBrutalPlayerKick(self, {
                pushSpeed = C.pushSpeed,
                superKickSpeed = settings.get('superKickSpeed'),
                ragdollKickSpeed = C.ragdollKickSpeed,
                healthDamage = C.healthDamage,
                superKickHealthDamage = C.superKickHealthDamage,
                fatigueDamage = C.fatigueDamage,
                superKickId = superKickId,
                ragdollEnabled = settings.get('ragdollEnabled') == true,
                dynamicProps = physicsAvailable and settings.get('dynamicProps') == true,
                combatSounds = settings.get('combatSounds') == true,
                kickAlwaysRagdoll = settings.get('kickAlwaysRagdoll') == true,
            })
        end
    end
    -- The engine plays Dark Messiah's Leg_Swoosh at its own sound-script level.
    if settings.get('combatSounds') then core.sound.playSound3d('Swish', self) end
    return true, lastResult
end

-- Stamina for a kick/bash/slide action: Dark Messiah's stamina_kick_npc or stamina_kick_all.
local function payKick(units)
    spendActionStamina(units)
end

-- Both a foot strike and slide contact use the same hit and native launch receipt.
-- Only the slide requests an unconditional ordinary knockdown on level ground.
-- Kick and slide stamina are both spent up front on launch (including misses).
local function strikeActor(target, direction, slide, chargeStamina)
    if slide and chargeStamina then payKick(C.kickStaminaNpc) end
    local superKickId
    -- A slide only trips; its adrenaline is reserved for the sword finisher.
    if not slide and superKickAvailable and I.BrutalAdrenaline then
        superKickSerial = superKickSerial + 1
        local id = math.floor(core.getRealTime()*1000)*256 + superKickSerial%256
        if I.BrutalAdrenaline.reserveSuperKick(id) then superKickId = id end
    end
    -- The lethal hit must own the boot's full physical handoff. A later
    -- living-only impulse cannot push a target already killed by this damage.
    local lethalKickVelocity
    if not slide and not superKickId then
        lethalKickVelocity = direction * C.pushSpeed + util.vector3(0, 0, C.pushSpeed * C.ledgeKickLift)
    end
    target:sendEvent('Hit', {
        attacker = self, successful = true, sourceType = 'melee', strength = 1,
        brutalRagdollVelocity = lethalKickVelocity,
        brutalKick = true, brutalSlide = slide == true, brutalSuperKick = superKickId ~= nil,
        damage = {health = superKickId and C.superKickHealthDamage or C.healthDamage,
            fatigue = C.fatigueDamage},
        hitPos = target.position + util.vector3(0, 0, slide and 20 or 45),
    })
    if superKickId then
        local vel = direction * settings.get('superKickSpeed')
            + util.vector3(0, 0, settings.get('superKickSpeed') * C.superKickLift)
        local speed = vel:length()
        if speed > 999.5 then vel = vel * (999.5 / speed) end
        core.sendGlobalEvent('BrutalNpcKick', {actor=target,attacker=self,superKickId=superKickId,
            velocity=vel})
    elseif not slide then
        target:sendEvent('BrutalImpulse', {attacker = self, direction = direction, kick = true})
    end
    return true
end

-- Dark Messiah's shield sounds come in metal and wood; share classification with combat_effects.
local function shieldSound()
    local shield = types.Actor.getEquipment(self, types.Actor.EQUIPMENT_SLOT.CarriedLeft)
    if not shield or not types.Armor.objectIsInstance(shield) then return nil end
    return materialUtil.isMetalItem(shield) and 'Brutal Shield Metal' or 'Brutal Shield Wood'
end

-- Shield bash: attack while the shield is raised. The guard stays up throughout.
local function tryBash()
    if not settings.get('shieldBashEnabled') then return false end
    if isActionExhausted() then return false end
    local equipped=types.Actor.getEquipment(self)
    local shield=equipped[types.Actor.EQUIPMENT_SLOT.CarriedLeft]
    if not shield or not types.Armor.objectIsInstance(shield)then return false end
    -- Two-handed weapons keep the shield in its slot, hidden and unavailable.
    local weapon=equipped[types.Actor.EQUIPMENT_SLOT.CarriedRight]
    if weapon and types.Weapon.objectIsInstance(weapon) then
        local kind=types.Weapon.record(weapon).type
        local W=types.Weapon.TYPE
        if kind~=W.ShortBladeOneHand and kind~=W.LongBladeOneHand
            and kind~=W.BluntOneHand and kind~=W.AxeOneHand then return false end
    end
    if bash or windup or sliding() or pairedAction() or carrying() or I.UI.getMode() or not isBlockRaised or not isBlockRaised(self)
        or not animation.hasGroup(self, 'brutal_shieldbash')
        or animation.getCompletion(self, 'brutal_kick') ~= nil
        or animation.getCompletion(self, 'brutal_kick1h') ~= nil
        or animation.getCompletion(self, 'brutal_kick1h_low') ~= nil then return false end
    bash, bashWindup = 1 / kickTimeScale(), C.bashWindup
    -- Spend shield bash stamina up front on launch (including air whiffs) so
    -- kick, slide, and shield bash share uniform stamina and exhaustion rules.
    spendActionStamina(C.bashStaminaCost)
    bashVisualTarget = nil
    if nativeBashSweep then
        bashWindup = nil
        types.Actor.armBrutalShieldBash(self, shield, C.bashPushSpeed,
            physicsAvailable and settings.get('dynamicProps') == true, settings.get('ragdollEnabled') == true)
    else
        bashVisualSeq = bashVisualSeq + 1
        local visualSeq = bashVisualSeq
        local visualEye, visualForward = propAimVectors()
        nearby.asyncCastRenderingRay(async:callback(function(hit)
            if visualSeq == bashVisualSeq and bashWindup and hit and hit.hit and isKickableItem(hit.hitObject) then
                bashVisualTarget = hit.hitObject
            end
        end), visualEye, visualEye + visualForward * (math.min(C.reach, 130) + 30), {ignore = self})
    end
    I.AnimationController.playBlendedAnimation('brutal_shieldbash', {
        priority = animation.PRIORITY.Scripted, blendMask = animation.BLEND_MASK.UpperBody,
        startPoint = 0, speed = bash, autoDisable = true, loops = 0,
    })
    if settings.get('combatSounds') then core.sound.playSound3d('Weapon Swish', self) end
    return true
end

local function updateBash(dt, scale)
    if not bash then return end
    if animation.getCompletion(self, 'brutal_shieldbash') == nil then bash, bashWindup = nil, nil; return end
    if bash ~= 1 / scale then
        bash = 1 / scale
        animation.setSpeed(self, 'brutal_shieldbash', bash)
    end
    if not bashWindup then return end
    bashWindup = bashWindup - dt / scale
    if bashWindup > 0 then return end
    bashWindup = nil
    local target, direction = chooseTarget()
    bashes = bashes + 1
    if not target then
        if physicsAvailable and settings.get('dynamicProps') then
            local props, contact = chooseBashPropTargets(direction)
            bashVisualTarget = nil
            if #props > 0 then
                for i, prop in ipairs(props) do
                    core.sendGlobalEvent('BrutalPropImpulse', {
                        item = prop, attacker = self, direction = direction,
                        kind = 'bash', contact = contact, decay = i == 1 and 1 or math.max(0.65, 1 - 0.12 * (i - 1)),
                    })
                end
                if settings.get('combatSounds') then
                    local snd = shieldSound() or 'Brutal Shield Wood'
                    core.sound.playSound3d(snd, self)
                end
                lastResult = 'bash-prop'
            end
        else
            bashVisualTarget = nil
        end
        return
    end
    bashVisualTarget = nil
    -- A Hit from Lua is not subject to the target's own block: the bash breaks its guard.
    target:sendEvent('Hit', {
        attacker = self, successful = true, sourceType = 'melee', strength = 1,
        brutalBash = shieldSound(),
        damage = {health = C.bashHealthDamage, fatigue = C.bashFatigueDamage},
        hitPos = target.position + util.vector3(0, 0, 70),
    })
    target:sendEvent('BrutalImpulse', {attacker = self, direction = direction, speed = C.bashPushSpeed, bash = true})
end

local function updateBlock()
    if not hasShieldBlock or not setShieldBlock then return end
    local request = settings.get('activeBlockEnabled') or settings.get('parryEnabled')
    if not request and settings.get('enabled')
        and types.Actor.getStance(self)==types.Actor.STANCE.Weapon then
        local weapon=types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedRight)
        local kind=weapon and types.Weapon.objectIsInstance(weapon) and types.Weapon.record(weapon).type
        request=kind==types.Weapon.TYPE.MarksmanBow
            or kind==types.Weapon.TYPE.MarksmanCrossbow
            or kind==types.Weapon.TYPE.MarksmanThrown
    end
    -- For ranged weapons this requests aim/draw cancellation, even when melee guards are disabled.
    local held = not not request and not types.NPC.isWerewolf(self) and not I.UI.getMode() and not pairedAction() and not carrying() and input.isMouseButtonPressed(C.blockButton)
    -- Send changes only; the native controller decides whether the shield can rise.
    if held ~= blockHeld then
        blockHeld = held
        setShieldBlock(self, held)
    end
end

local function update(dt)
    local werewolf = types.NPC.isWerewolf(self)
    if not settings.get('kickEnabled') or werewolf then
        windup, kickVisualTarget, pendingKickProps, bootStrike = nil, nil, nil, nil
        if activeKick then
            animation.cancel(self,activeKick);activeKick,activeKickSpeed=nil,nil
            if nativeKickSweep then types.Actor.cancelBrutalPlayerKick(self) end
        end
    end
    if not settings.get('shieldBashEnabled') or werewolf then
        if bash then
            animation.cancel(self,'brutal_shieldbash')
            if nativeBashSweep then types.Actor.cancelBrutalShieldBash(self) end
        end
        bash,bashWindup,guardPress,bashVisualTarget=nil,nil,nil,nil
    end
    if pairedAction()then
        -- A queued local hit must not leak into the paired action after its
        -- animation was rejected by native ownership.
        if activeKick and nativeKickSweep then types.Actor.cancelBrutalPlayerKick(self) end
        if bash and nativeBashSweep then types.Actor.cancelBrutalShieldBash(self) end
        windup,bash,bashWindup,activeKick,activeKickSpeed,bashVisualTarget=nil,nil,nil,nil,nil,nil
        pendingKickProps, bootStrike = nil, nil
    end
    updateBlock()
    local use = not I.UI.getMode() and input.getBooleanActionValue('Use')
    -- Dark Messiah bashes on a short click from the raised shield; held past
    -- mintime_to_bigslash the native controller strikes the charged swing instead.
    if use and not usePrev then guardPress = blockHeld and 0 or nil end
    if use and guardPress then guardPress = guardPress + math.max(dt, 0) / kickTimeScale() end
    if not use and usePrev and guardPress and blockHeld and guardPress < C.guardChargeTime then tryBash() end
    if not use then guardPress = nil end
    usePrev = use
    if dt <= 0 then return end
    updatePendingNpcMove(dt)
    -- Kick timers and animation run in real time while the world is slowed.
    local scale = kickTimeScale()
    updateBash(dt, scale)
    if activeKick then
        if animation.getCompletion(self, activeKick) == nil then activeKick = nil
        elseif activeKickSpeed ~= 1 / scale then
            activeKickSpeed = 1 / scale
            animation.setSpeed(self, activeKick, activeKickSpeed)
        end
    end
    local kickDt = dt / scale
    if bootStrike then updateBootStrike(kickDt) end
    cooldown = math.max(0, cooldown - kickDt)
    if windup then
        windup = windup - kickDt
        if windup <= 0 then
            windup = nil
            if not canKick() or carrying() then
                kickVisualTarget = nil
                lastResult = 'unavailable'
                return
            end
            local target, direction = chooseTarget()
            local propTargets
            if not target and physicsAvailable and settings.get('dynamicProps') then
                propTargets = choosePropTargets(direction)
            end
            kickVisualTarget = nil
            if not target and settings.get('ragdollEnabled') then
                -- No living actor: try ragdoll corpse/head first; only fall back to propTargets if ragdoll kick misses.
                pendingKickProps = (propTargets and #propTargets > 0) and propTargets or nil
                core.sendGlobalEvent('BrutalRagdollKick', {attacker = self,
                    origin = self.position + util.vector3(0, 0, 40), direction = direction,
                    fallbackProp = propTargets and propTargets[1] and propTargets[1].item or nil})
                if propTargets and #propTargets > 0 then return end
            elseif propTargets and #propTargets > 0 then
                -- The global engine API lazily creates native Jolt bodies for the whole struck cluster.
                kickPropGroup(propTargets, direction)
                return
            end
            if target then
                strikeActor(target, direction, false)
            elseif settings.get('combatSounds') then
                local physMask = nearby.COLLISION_TYPE.World + nearby.COLLISION_TYPE.Door + nearby.COLLISION_TYPE.HeightMap
                local function isKickableSurface(hit)
                    if not hit or not hit.hit then return false end
                    local obj = hit.hitObject
                    if obj and (types.Container.objectIsInstance(obj) or types.Door.objectIsInstance(obj)) then
                        return true
                    end
                    return hit.hitNormal ~= nil and hit.hitNormal.z < 0.75
                end
                local reach = C.reach or 115
                local hitSolid = false
                -- Probe at chest/hip height (52u) and shin/crate height (24u) along the kick direction.
                for _, zOff in ipairs({ 52, 24 }) do
                    local bootOrigin = self.position + util.vector3(0, 0, zOff)
                    if isKickableSurface(nearby.castRay(bootOrigin, bootOrigin + direction * reach, {ignore = self, collisionType = physMask})) then
                        hitSolid = true
                        break
                    end
                end
                if not hitSolid then
                    local eyePos, aimForward = propAimVectors()
                    local eyeHit = nearby.castRay(eyePos, eyePos + aimForward * 155, {ignore = self, collisionType = physMask})
                    if isKickableSurface(eyeHit) then
                        local d = eyeHit.hitPos - self.position
                        local horiz = math.sqrt(d.x * d.x + d.y * d.y)
                        if horiz <= reach + 10 and math.abs(d.z) <= 125 then
                            hitSolid = true
                        end
                    end
                end
                if hitSolid then
                    core.sound.playSound3d('Brutal Kick Hit', self)
                end
            end
            lastResult = target and 'hit' or 'miss'
            strikes = strikes + 1
        end
    end
end

local function tryWipeWeapon()
    if not settings.get('enabled') or I.UI.getMode() or types.Actor.isDead(self)
        or types.NPC.isWerewolf(self)
        or types.Actor.getStance(self) ~= types.Actor.STANCE.Weapon
        or pairedAction() or carrying() then return end
    if type(types.Player._requestWeaponWipe) == 'function' then
        types.Player._requestWeaponWipe(self, true)
    end
end

input.registerTriggerHandler(bindings.KICK,async:callback(tryKick))
input.registerTriggerHandler(bindings.WIPE,async:callback(tryWipeWeapon))

return {
    interfaceName = 'BrutalMorrowind',
    interface = {
        version = 1,
        kick = tryKick,
        bash = tryBash,
        triggerNpcMove = queueNpcMove,
        lastNpcMoveResult = function() return lastNpcMoveResult end,
        slideHit = function(target, direction, chargeStamina)
            if not settings.get('slideEnabled') or types.NPC.isWerewolf(self) or not sliding() or not target
                or not target:isValid() or not types.Actor.objectIsInstance(target) or types.Actor.isDead(target)
                or direction:length() < .01 then return false end
            chargeStamina = chargeStamina ~= false
            if chargeStamina and isActionExhausted() then return false end
            return strikeActor(target, direction:normalize(), true, chargeStamina) ~= false
        end,
        status = function() return {cooldown = cooldown, result = lastResult, strikes = strikes,
            physicsAvailable = physicsAvailable, superKickAvailable = superKickAvailable,
            kicking = windup ~= nil or activeKick ~= nil, bashing = bash ~= nil, bashes = bashes, ragdollHits = ragdollHits,
            lastContact = lastKickContact, lastDirection = lastKickDirection} end,
    },
    eventHandlers = {
        BrutalPhysicsAvailable = function(data)
            physicsAvailable, superKickAvailable = data.available, data.superKick == true
        end,
        BrutalPlayerBashResolved = function(data)
            if not settings.get('shieldBashEnabled') then return end
            if not data.secondary then
                bashes = bashes + 1
                lastResult = data.result
                lastKickContact, lastKickDirection = data.hitPos, data.direction
            elseif data.result == 'bash-hit' then
                lastResult = data.result
                lastKickContact, lastKickDirection = data.hitPos, data.direction
            end
            local target = data.target
            if data.result == 'bash-hit' and target and target:isValid() then
                -- The engine has already applied the impulse at the shield contact.
                target:sendEvent('Hit', {
                    attacker = self, successful = true, sourceType = 'melee', strength = 1,
                    brutalBash = shieldSound(),
                    damage = {health = C.bashHealthDamage, fatigue = C.bashFatigueDamage},
                    hitPos = data.hitPos,
                })
                target:sendEvent('BrutalKickImpactTrack', {attacker = self, speed = C.bashPushSpeed})
            elseif not data.secondary and data.result ~= 'bash-miss' and settings.get('combatSounds') then
                core.sound.playSound3d(shieldSound() or 'Brutal Shield Wood', self)
            end
        end,
        BrutalPlayerKickResolved = function(data)
            if data.superKickId and data.superKickId > 0 and I.BrutalAdrenaline then
                self:sendEvent('BrutalSuperKickResolved', {
                    kickId = data.superKickId,
                    accepted = data.superKickAccepted == true,
                    native = true,
                })
            end
            if not settings.get('kickEnabled') then return end
            if not data.secondary then
                lastResult = data.result or 'miss'
                strikes = strikes + 1
                lastKickContact = data.hitPos
                lastKickDirection = data.direction
            elseif data.result == 'hit' then
                lastResult = data.result
                lastKickContact = data.hitPos
                lastKickDirection = data.direction
            end
        end,
        -- The engine confirmed that this kick struck a ragdoll corpse or severed head.
        BrutalRagdollKickLanded = function(data)
            if not settings.get('kickEnabled') then return end
            pendingKickProps = nil
            lastResult = data.head and 'ragdoll-head' or 'ragdoll'
            ragdollHits = ragdollHits + 1
        end,
        BrutalRagdollKickMissed = function(data)
            if not settings.get('kickEnabled') or not settings.get('dynamicProps') then
                pendingKickProps = nil
                return
            end
            local props = pendingKickProps
            pendingKickProps = nil
            if props and #props > 0 then
                kickPropGroup(props, data and data.direction or (self.rotation * util.vector3(0, 1, 0)))
                return
            end
            local item = data and data.item
            if not item or not item:isValid() then return end
            kickPropGroup({ { item = item, dist = 0 } }, data.direction)
        end,
        -- The engine: this kick sent a living NPC over a ledge into a ragdoll.
        BrutalKickRagdoll = function(data)
            if not settings.get('kickEnabled') then return end
            -- Reward the fall (a third of the gauge) without changing simulation speed.
            self:sendEvent('BrutalAdrenalineBonus', {target = data and data.target})
        end,
        BrutalNpcMoveResult = function(data)
            lastNpcMoveResult = data
            local name = data and data.actor and data.actor:isValid() and data.actor.recordId or 'actor'
            local move = data and data.move or '?'
            if data and data.ok then
                ui.printToConsole(string.format('[Brutal] %s: %s started', name, move), ui.CONSOLE_COLOR.Success)
            else
                local msg = string.format('[Brutal] %s: %s failed (%s)', name, move,
                    (data and data.reason and data.reason ~= '') and data.reason or 'rejected')
                ui.printToConsole(msg, ui.CONSOLE_COLOR.Error)
                ui.showMessage(msg)
            end
        end,
    },
    engineHandlers = {
        onUpdate = update,
        onConsoleCommand = handleNpcMoveConsole,
        -- Save only cooldown. A pending attack is intentionally cancelled on reload.
        onSave = function() return {cooldown = cooldown} end,
        onLoad = function(data)
            core.sendGlobalEvent('BrutalPhysicsQuery', {player = self})
            if nativeKickSweep then types.Actor.cancelBrutalPlayerKick(self) end
            if nativeBashSweep then types.Actor.cancelBrutalShieldBash(self) end
            local savedCooldown = data and type(data.cooldown) == 'number' and data.cooldown == data.cooldown
                and data.cooldown or 0
            cooldown = math.min(C.cooldown, math.max(0, savedCooldown))
            windup, lastResult, pendingKickProps = nil, 'ready', nil
            activeKick, activeKickSpeed, bootStrike = nil, nil, nil
            kickVisualTarget, bashVisualTarget = nil, nil
            guardPress, usePrev, blockHeld = nil, false, false
            bash, bashWindup = nil, nil
            pendingNpcMove, lastNpcMoveResult = nil, nil
            lastKickContact, lastKickDirection = nil, nil
        end,
    },
}
