-- Sprint + the mapped Sneak action. The native controller owns animation,
-- momentum, the shortened collision hull and the safe return to standing.
local self = require('openmw.self')
local types = require('openmw.types')
local input = require('openmw.input')
local util = require('openmw.util')
local nearby = require('openmw.nearby')
local animation = require('openmw.animation')
local core = require('openmw.core')
local I = require('openmw.interfaces')
local C = require('scripts.brutal_morrowind.config')
local speedFx = require('scripts.brutal_morrowind.slide_speed_fx')
local settings = require('scripts.brutal_morrowind.settings')
local ok, request, query, trip = pcall(function()
    return types.Actor.requestKineticSlide, types.Actor.getKineticSlide, types.Actor.tripKineticSlideNpc
end)
local available = ok and type(request) == 'function' and type(query) == 'function' and type(trip) == 'function'
local previousSneak, previousPhase = false, 0
local previousPosition, samplePosition, direction, seen, seenProps, contactSpeed
local previousSimulationTime
local runUp, currentSpeed, currentForwardSpeed, sampleTime, slideStepTime = 0, 0, 0, 0, 0
local slideStepDistance, slideAge, slideDistance = 0, 0, 0
local SPEED_WINDOW = 0.06 -- average several render/async-physics deliveries
local impacted = false
local starts, hits, tripRequests, result = 0, 0, 0, 'ready'

local function sprinting()
    if settings.get('movementEnabled') then
        local stamina = I.BrutalStamina
        if not stamina then return false end
        if stamina.isSprinting then return stamina.isSprinting() end
        return stamina.status().sprinting
    end
    -- The stock controls already resolve Run versus AlwaysRun. Use that
    -- actual run state so either original running preference supports slides.
    return self.controls.run and self.controls.movement > .3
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

local function canSlideNow(state)
    if not settings.get('slideEnabled') or not available then return false end
    -- Keep the exhaustion latch current, but skip the movement and animation
    -- queries while the required uninterrupted run-up is still incomplete.
    if isActionExhausted() or runUp < C.slideRunUpTime then return false end
    local baseSpeed = state.sprintSpeed or types.Actor.getRunSpeed(self)
    local movingForward = self.controls.movement > .3
        or currentForwardSpeed >= baseSpeed * C.slideMinSpeedFraction * 0.85
    if I.UI.getMode() or types.Actor.isDead(self) or types.NPC.isWerewolf(self) or not types.Actor.canMove(self)
        or types.Actor.isSwimming(self) or not types.Actor.isOnGround(self)
        or not sprinting()
        or not movingForward or math.abs(self.controls.sideMovement) > .3
        or animation.getCompletion(self,'brutal_rush') ~= nil
        or (state and state.phase or 0) ~= 0
        or not (animation.hasGroup(self,'brutal_slide') or types.Actor.getBrutalOption('classicFirstPerson')) then
        return false
    end
    return true
end

local function status()
    local state = available and query(self) or {phase=0,moving=false,low=false,blend=0}
    state.available, state.starts, state.hits, state.result = available, starts, hits, result
    state.tripRequests, state.runUp, state.impacted = tripRequests, runUp, impacted
    state.slideReady = canSlideNow(state)
    state.speedFx = speedFx.status()
    return state
end

local function start()
    if not settings.get('slideEnabled') then
        result = 'disabled'
        return false
    end
    if isActionExhausted() then
        result = 'exhausted'
        return false
    end
    if not available or I.UI.getMode() or types.Actor.isDead(self) or types.NPC.isWerewolf(self) or not types.Actor.canMove(self)
        or types.Actor.isSwimming(self) or not types.Actor.isOnGround(self)
        or not sprinting()
        or self.controls.movement <= .3 or math.abs(self.controls.sideMovement) > .3
        or animation.getCompletion(self,'brutal_rush') ~= nil
        or query(self).phase ~= 0
        or not (animation.hasGroup(self,'brutal_slide') or types.Actor.getBrutalOption('classicFirstPerson')) then
        result = 'unavailable'
        return false
    end
    if runUp < C.slideRunUpTime then
        result = 'runup'
        return false
    end
    request(self)
    result = 'requested'
    return true
end

local function processInput()
    if not available then return end
    local sneak = not I.UI.getMode() and input.getBooleanActionValue('Sneak')
    local pressed = sneak and not previousSneak
    if pressed then start() end
    previousSneak = sneak
    return pressed
end

local function hasHandWeapon()
    if types.Actor.getStance(self)~=types.Actor.STANCE.Weapon then return false end
    local weapon=types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedRight)
    if not weapon or not types.Weapon.objectIsInstance(weapon)then return false end
    local kind,W=types.Weapon.record(weapon).type,types.Weapon.TYPE
    return kind==W.ShortBladeOneHand or kind==W.LongBladeOneHand
        or kind==W.AxeOneHand or kind==W.BluntOneHand
        or (not types.Actor.getBrutalOption('classicFirstPerson')
            and (kind==W.BluntTwoWide or kind==W.SpearTwoWide))
end

local function handStrikeRequested()
    return input.getBooleanActionValue('Use') and hasHandWeapon()
end

local function updateRunUp(dt)
    if not available or not settings.get('slideEnabled') or types.NPC.isWerewolf(self) then
        runUp, currentSpeed, currentForwardSpeed, sampleTime, samplePosition = 0, 0, 0, 0, nil
        return
    end
    local pos = self.position
    if not samplePosition then
        samplePosition, sampleTime = pos, 0
    elseif dt > 0 then
        sampleTime = sampleTime + dt
        local flat = util.vector3(pos.x - samplePosition.x, pos.y - samplePosition.y, 0)
        local dist = flat:length()
        if dist >= 300 then
            currentSpeed, currentForwardSpeed, runUp = 0, 0, 0
            samplePosition, sampleTime = pos, 0
        elseif sampleTime >= SPEED_WINDOW then
            local usedTime = math.max(sampleTime, 1e-4)
            currentSpeed = dist / usedTime
            local facing = self.rotation * util.vector3(0, 1, 0)
            facing = util.vector3(facing.x, facing.y, 0)
            local facingLen = facing:length()
            currentForwardSpeed = facingLen > 0.001 and (flat:dot(facing / facingLen) / usedTime) or currentSpeed
            samplePosition, sampleTime = pos, 0
        end
        local state = query(self)
        if state.phase == 0 and sprinting() and not I.UI.getMode() and not types.Actor.isDead(self) and types.Actor.canMove(self)
            and types.Actor.isOnGround(self) and not types.Actor.isSwimming(self)
            and animation.getCompletion(self,'brutal_rush') == nil then
            local baseSpeed = state.sprintSpeed or types.Actor.getRunSpeed(self)
            if currentSpeed >= baseSpeed * C.slideMinSpeedFraction
                and currentForwardSpeed >= baseSpeed * C.slideMinSpeedFraction * 0.85 then
                runUp = runUp + dt
            else
                runUp = 0
            end
        else
            runUp = 0
        end
        return state
    end
end

local function isSlidePropItem(item)
    if not item or not item:isValid() or not item.enabled then return false end
    if types.Light.objectIsInstance(item) then
        if type(types.Actor.canHoldObject) == 'function' then
            return types.Actor.canHoldObject(item)
        end
        local rec = types.Light.record(item)
        return rec ~= nil and rec.isCarriable
    end
    return types.Item.objectIsInstance(item)
end

local PROP_REACH, PROP_HALF_WIDTH = 54, 44
local PROP_RADIUS = math.sqrt(PROP_REACH * PROP_REACH + PROP_HALF_WIDTH * PROP_HALF_WIDTH)
local getSlidePropCandidates = nearby.getSlidePropCandidates

local function scatterSlideProps(prevPos, stepLen)
    if not settings.get('dynamicProps') or not direction then return end
    seenProps = seenProps or {}
    local side = util.vector3(-direction.y, direction.x, 0)
    local feetZ = self.position.z
    -- The front corners are at most PROP_RADIUS from the end of the step, even on a diagonal.
    local candidates = getSlidePropCandidates and getSlidePropCandidates(prevPos, stepLen + PROP_RADIUS)
        or nearby.items
    for _, item in ipairs(candidates) do
        if not seenProps[item.id] and isSlidePropItem(item) then
            local box = item:getBoundingBox()
            local center = box and box.center or item.position
            local halfZ = box and box.halfSize and box.halfSize.z or 4
            if center.z - halfZ <= feetZ + 52 and center.z + halfZ >= feetZ - 8 then
                local rel = util.vector3(center.x - prevPos.x, center.y - prevPos.y, 0)
                local fwd = rel:dot(direction)
                local lat = rel:dot(side)
                if fwd >= -24 and fwd <= stepLen + PROP_REACH and math.abs(lat) <= PROP_HALF_WIDTH then
                    seenProps[item.id] = true
                    local latSign = lat >= 0 and 1 or -1
                    local fan = math.min(0.65, 0.25 + math.abs(lat) / 60)
                    local pushDir = (direction + side * (latSign * fan)):normalize()
                    core.sendGlobalEvent('BrutalPropImpulse', {
                        item = item, attacker = self, direction = pushDir, decay = 0.72,
                    })
                end
            end
        end
    end
end

local function update(dt, state)
    if not settings.get('slideEnabled') or types.NPC.isWerewolf(self) then
        previousPosition,seen,seenProps,previousPhase,impacted,slideStepTime,slideStepDistance,slideAge,slideDistance=nil,nil,nil,0,false,0,0,0,0
        return
    end
    if not available then return end
    state = state or query(self)
    if state.phase ~= 0 and previousPhase == 0 then
        starts, result = starts + 1, 'sliding'
        previousPosition, seen, seenProps, impacted = self.position, {}, {}, false
        contactSpeed, slideStepTime, slideStepDistance, slideAge, slideDistance = currentSpeed, 0, 0, 0, 0
        runUp = 0
        direction = self.rotation * util.vector3(0,1,0)
        direction = util.vector3(direction.x,direction.y,0):normalize()
        -- Spend slide stamina up front when entering the slide (applies to misses
        -- and adrenaline/finisher slides alike).
        spendActionStamina(C.slideStaminaCost)
    end
    previousPhase = state.phase
    if state.phase == 0 then
        previousPosition, seen, seenProps, impacted, slideStepTime, slideStepDistance, slideAge, slideDistance = nil, nil, nil, false, 0, 0, 0, 0
        return state
    end
    if dt <= 0 or I.UI.getMode() or not previousPosition then return state end
    local prevPos = previousPosition
    local step = util.vector3(self.position.x - prevPos.x, self.position.y - prevPos.y, 0)
    previousPosition = self.position
    local stepLen = step:length()
    slideAge = slideAge + dt
    slideDistance = slideDistance + stepLen
    slideStepTime = slideStepTime + dt
    slideStepDistance = slideStepDistance + stepLen
    if slideStepTime >= SPEED_WINDOW then
        contactSpeed = slideStepDistance / slideStepTime
        slideStepTime, slideStepDistance = 0, 0
    end
    -- Only active glide phases above minimum speed can ragdoll-trip an NPC;
    -- rising exit (phase 3) and stalled slides cannot trip.
    if not state.moving or (state.phase ~= 1 and state.phase ~= 2) then return state end
    if contactSpeed >= 80 then
        scatterSlideProps(prevPos, stepLen)
    end
    local minTripSpeed = settings.get('movementEnabled') and C.slideMinTripSpeed
        or math.min(C.slideMinTripSpeed, types.Actor.getRunSpeed(self) * 0.75)
    if contactSpeed < minTripSpeed then return state end
    -- Prevent point-blank slide knockdowns: the player must actually drop low,
    -- extend the boot, and cover real glide distance before tripping an NPC.
    -- Any NPC bumped directly in front during that entry windup is marked seen
    -- so stalling against their capsule cannot cheese a delayed knockdown.
    local minTripDistance = settings.get('movementEnabled') and C.slideMinTripDistance
        or math.min(C.slideMinTripDistance, types.Actor.getRunSpeed(self) * C.slideMinTripTime * 0.85)
    if slideAge < C.slideMinTripTime
        or slideDistance < minTripDistance
        or (state.blend or 0) < C.slideMinTripBlend then
        local side = util.vector3(-direction.y, direction.x, 0)
        for _, lane in ipairs({ -14, 0, 14 }) do
            local offset = util.vector3(0, 0, 20) + side * lane
            local bump = nearby.castRay(prevPos + offset, self.position + offset + direction * 46, { ignore = self })
            local target = bump.hitObject
            if bump.hit and target and types.Actor.objectIsInstance(target) and not types.Actor.isDead(target) then
                seen[target.id] = true
            end
        end
        return state
    end
    local adrenalineReady = false
    if settings.get('adrenalineEnabled') and I.BrutalAdrenaline then
        if type(I.BrutalAdrenaline.isReady) == 'function' then
            adrenalineReady = I.BrutalAdrenaline.isReady() == true
        else
            adrenalineReady = I.BrutalAdrenaline.status().ready == true
        end
    end
    local adrenalineBowling = adrenalineReady
    if not adrenalineBowling and impacted then return state end
    -- Sword ownership suppresses foot damage, never the physical knockdown.
    -- An NPC must yield to the slide while the real blade is still preparing.
    local handOwned = state.attacking==true or handStrikeRequested()
    -- Three low swept rays span the foot's width. They follow actual travelled
    -- distance even at low frame rates. The first physical obstruction wins, so
    -- NPCs behind walls cannot receive this contact.
    local side = util.vector3(-direction.y,direction.x,0)
    local candidates = {}
    for _, lane in ipairs({-14,0,14}) do
        local offset = util.vector3(0,0,20) + side*lane
        local hit = nearby.castRay(prevPos+offset, self.position+offset+direction*66, {ignore=self})
        local target = hit.hitObject
        if hit.hit and target and types.Actor.objectIsInstance(target) and not types.Actor.isDead(target)
            and not seen[target.id] then
            candidates[target.id] = target
        end
    end
    -- An adrenaline slide with a one-handed weapon is a clean trip: the boot
    -- leaves health alone so that a click can still deliver the finisher.
    local finisherReady = handOwned or (settings.get('finisherEnabled') and hasHandWeapon() and adrenalineReady)
    local targets
    if adrenalineBowling then
        targets = {}
        for _, target in pairs(candidates) do targets[#targets + 1] = target end
    else
        -- Ordinary slide stops on the first contacted NPC; pick the closest hit.
        local closest, bestDist2 = nil, math.huge
        for _, target in pairs(candidates) do
            local d = target.position - self.position
            local dist2 = d.x * d.x + d.y * d.y
            if dist2 < bestDist2 then closest, bestDist2 = target, dist2 end
        end
        targets = closest and { closest } or {}
    end
    local tripped = false
    for _, target in ipairs(targets) do
        local speed=math.max(C.slideMinTripSpeed,math.min(500,contactSpeed))
        -- Queue directly in this synchronized input frame, before another
        -- physics batch can run into the standing NPC at a low frame rate.
        -- The engine throws the NPC ahead of the slide with its legs swept
        -- out, so it lands on its back in front of the player. A slide never delivers a super kick, so
        -- full adrenaline stays reserved for a sword finisher.
        -- A ready finisher keeps the thrown body within sword reach: it first
        -- travels at about the slide's own speed instead of outrunning it.
        local throw=finisherReady and .8 or 1
        local brake = not adrenalineBowling
        if trip(self,target,direction*(speed*throw)+util.vector3(0,0,speed*.25*throw),brake) then
            tripped = true
            tripRequests=tripRequests+1
            seen[target.id]=true
            if brake then impacted = true end
            -- An ordinary slide deals the boot's charge-free foot damage at contact
            -- (stamina was already paid up front on slide entry).
            if not finisherReady and I.BrutalMorrowind.slideHit(target,direction,false) then
                hits, result = hits + 1, 'hit'
            end
        end
    end
    return tripped and nil or state
end

local function frame()
    local now=core.getSimulationTime()
    local dt=previousSimulationTime and math.max(0,now-previousSimulationTime) or 0
    previousSimulationTime=now
    -- Reuse the native snapshot within this frame only. A new request
    -- or an active slide hit can change the state before drawing the effect.
    local state = updateRunUp(dt)
    if processInput() then state = nil end
    state = update(dt, state)
    if settings.get('slideEnabled') and settings.get('slideFxEnabled') and not types.NPC.isWerewolf(self) then
        if available and not state then state = query(self) end
        speedFx.draw(state, canSlideNow(state), currentSpeed)
    else speedFx.destroy() end
end

return {
    interfaceName='BrutalSlide',
    interface={
        version=2,
        start=start,
        getPhase=function() return available and query(self).phase or 0 end,
        isLow=function() return available and query(self).low == true or false end,
        status=status,
    },
    -- Builtin controls process crouch in synchronized onFrame. Submit the slide
    -- in that same input frame, before crouching replaces the native sprint.
    engineHandlers={onFrame=frame,onLoad=function()
        previousSneak,previousPhase,previousPosition,samplePosition,seen,seenProps=false,0,nil,nil,nil,nil
        previousSimulationTime=nil
        runUp,currentSpeed,currentForwardSpeed,sampleTime,slideStepTime,slideStepDistance,slideAge,slideDistance,impacted=0,0,0,0,0,0,0,0,false
        starts,hits,tripRequests,result=0,0,0,'ready'
        speedFx.destroy()
    end},
}
