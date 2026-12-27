-- First-person Dark Messiah object grab, hold, drop (G), and throw (LMB).
local self = require('openmw.self')
local core = require('openmw.core')
local types = require('openmw.types')
local util = require('openmw.util')
local input = require('openmw.input')
local camera = require('openmw.camera')
local nearby = require('openmw.nearby')
local animation = require('openmw.animation')
local async = require('openmw.async')
local I = require('openmw.interfaces')
local settings = require('scripts.brutal_morrowind.settings')
local bindings = require('scripts.brutal_morrowind.input_bindings')

local GRAB_SOLO, GRAB_DUAL, GRAB_WEAPON = 'brutal_grab_solo', 'brutal_grab_dual', 'brutal_grab_weapon'
local THROW_SOLO, THROW_DUAL, THROW_WEAPON = 'brutal_throw_solo', 'brutal_throw_dual', 'brutal_throw_weapon'
local PICKUP_REACH = 155
local TAKE_SPEED = 1.2
local BOOK_REACH_SPEED = 0.50
local BOOK_CONTACT_HOLD = 0.05

local state = 'idle'
local heldItem, requestedItem = nil, nil
local heldFragment = nil
local pendingWakeItem = nil
local resumeRequested = false
local activeAnimGroup, activeAnimBaseSpeed, activeAnimSpeed = nil, 1, nil
local dualGrip = false
local meleeWeapon = false
local pocketTake = false
local bookRead = false
local bookTakeApproved = false
local bookUiSeen = false
local bookCloseFrames = 0
local savedStance = nil
local stateTime = 0
local useDown = false
local pickupCuePlayed = false
local throwAfterPickup = false
local throwQueued = false
local throwFromUse = false
local menuInterruptedThrow = false
local releaseFired = false
local throwAdrenaline = false
local throwSerial, throwId, throwRequested = 0, nil, false
local stats = {
    grabs = 0, drops = 0, throws = 0, adrenalineThrows = 0, takes = 0,
    headHits = 0, bodyHits = 0, knockdowns = 0, rejected = 0,
    lastReaction = '', lastHit = nil,
}

local function grabGroup()
    if meleeWeapon then return GRAB_WEAPON end
    return dualGrip and GRAB_DUAL or GRAB_SOLO
end
local function throwGroup()
    if meleeWeapon then return THROW_WEAPON end
    return dualGrip and THROW_DUAL or THROW_SOLO
end

local function grabTimeScale()
    local scale = core.getSimulationTimeScale()
    return (scale > 0 and scale < 1) and math.max(0.01, scale) or 1
end

local function useDmAnims()
    return settings.get('firstPersonAnimations') == 'darkMessiah'
        and animation.hasGroup(self, grabGroup())
        and animation.hasGroup(self, throwGroup())
end

local function textKeyDuration(group, startKey, stopKey, fallback)
    local s = animation.getTextKeyTime(self, group .. ': ' .. startKey)
    local e = animation.getTextKeyTime(self, group .. ': ' .. stopKey)
    if s and e and e > s then return e - s end
    return fallback
end

local function playSection(group, startKey, stopKey, loops, autoDisable, speed)
    if not useDmAnims() then return end
    local other = group == grabGroup() and throwGroup() or grabGroup()
    animation.cancel(self, other)
    animation.cancel(self, group)
    local base = speed or 1
    local effective = (state == 'holding') and base or (base / grabTimeScale())
    activeAnimGroup, activeAnimBaseSpeed, activeAnimSpeed = group, base, effective
    I.AnimationController.playBlendedAnimation(group, {
        priority = animation.PRIORITY.Scripted,
        blendMask = animation.BLEND_MASK.UpperBody,
        startKey = startKey,
        stopKey = stopKey,
        startPoint = 0,
        speed = effective,
        autoDisable = autoDisable == true,
        loops = loops or 0,
        forceLoop = (loops or 0) > 0,
    })
end

local function cancelAnims()
    activeAnimGroup, activeAnimBaseSpeed, activeAnimSpeed = nil, 1, nil
    for _, g in ipairs({ GRAB_SOLO, GRAB_DUAL, GRAB_WEAPON, THROW_SOLO, THROW_DUAL, THROW_WEAPON }) do
        animation.cancel(self, g)
    end
end

local function cancelReservedThrow()
    if throwId and not throwRequested and I.BrutalAdrenaline
        and type(I.BrutalAdrenaline.cancelThrow) == 'function' then
        I.BrutalAdrenaline.cancelThrow(throwId)
        throwId = nil
    end
end

local function restoreStance()
    cancelAnims()
    if types.Actor.setBrutalCarryingObject then
        types.Actor.setBrutalCarryingObject(self, false)
    end
    local prev = savedStance
    savedStance = nil
    if prev and prev ~= types.Actor.STANCE.Nothing and not types.Actor.isDead(self)
        and not types.NPC.isWerewolf(self) then
        types.Actor.setStance(self, prev)
    end
    heldItem, requestedItem, heldFragment = nil, nil, nil
    dualGrip, meleeWeapon, pocketTake = false, false, false
    bookRead, bookTakeApproved, bookUiSeen, bookCloseFrames = false, false, false, 0
    state, stateTime = 'idle', 0
    pickupCuePlayed = false
    throwAfterPickup = false
    throwQueued, throwFromUse, menuInterruptedThrow = false, false, false
    cancelReservedThrow()
    releaseFired, throwAdrenaline = false, false
    throwId, throwRequested = nil, false
end

local function aimVectors()
    return camera.getViewPosition(), camera.viewportToWorldVector(util.vector2(.5,.5)):normalize()
end

local function canGrab(obj)
    if not obj or not obj:isValid() or not obj.enabled or not obj.cell or not obj.cell:isInSameSpace(self) then return false end
    return type(types.Actor.canHoldObject) == 'function' and types.Actor.canHoldObject(obj)
end

local function findTarget()
    local eyePos, forward = aimVectors()
    local far = eyePos + forward * PICKUP_REACH
    -- Honor the object under the crosshair even when it cannot be lifted.
    -- A failed reach or grip is never permission to pick a nearby item.
    local focus = camera.getFocusRay()
    local target = focus.hitObject
    if not target then
        -- A render query is available only in the input handler. Scripted
        -- grabs outside it can still use the same central collision ray.
        local ok, hit = pcall(nearby.castRenderingRay, eyePos, far, { ignore = self })
        if not ok then
            local mask = nearby.COLLISION_TYPE.World + nearby.COLLISION_TYPE.Door + nearby.COLLISION_TYPE.HeightMap
            hit = nearby.castRay(eyePos, far, { ignore = self, collisionType = mask })
        end
        target = hit and hit.hitObject
    end
    if target and not target:isValid() then return end
    -- A detached part is rendered separately. The focus ray can report
    -- the floor under it. Its own Jolt trace still checks occlusion, and
    -- must never displace a targeted item, container or furnishing.
    local backdrop = not target or (target.type == types.Static and types.Actor.getSceneryMass(target) == 0)
    if types.Actor.findDetachedGrabFragment and (backdrop or types.Actor.objectIsInstance(target)) then
        local corpse, fragment = types.Actor.findDetachedGrabFragment(self, eyePos, far)
        if corpse and (backdrop or corpse == target) then return corpse, fragment, eyePos, far end
    end
    return target
end

local function canAct(forPickup)
    if not settings.get('enabled') then return false end
    if forPickup then
        if not settings.get('animatedPickupEnabled') then return false end
    elseif not settings.get('objectGrabEnabled') then
        return false
    end
    local switches = types.Player.CONTROL_SWITCH
    if not types.Player.getControlSwitch(self, switches.Controls)
        or not types.Player.getControlSwitch(self, switches.Fighting)
        or I.UI.getMode() or types.Actor.isDead(self) or types.NPC.isWerewolf(self) or not types.Actor.canMove(self)
        or types.Actor.isHeldByNpc(self) or types.Actor.getKnockedDown(self)
        or camera.getMode() ~= camera.MODE.FirstPerson then
        return false
    end
    if I.BrutalSlide then
        local phase
        if type(I.BrutalSlide.getPhase) == 'function' then
            phase = I.BrutalSlide.getPhase()
        else
            phase = I.BrutalSlide.status().phase
        end
        if phase ~= 0 then return false end
    end
    if I.BrutalClinch then
        if I.BrutalClinch.isBusy then
            if I.BrutalClinch.isBusy() then return false end
        else
            local c = I.BrutalClinch.status()
            if c.active or c.pending then return false end
        end
    end
    return true
end

local function fireRelease(throwSpeed, adrenaline, id, leaveInPlace, expectedObject)
    local eyePos, forward = aimVectors()
    core.sendGlobalEvent('BrutalGrabRelease', {
        player = self,
        eyePos = eyePos,
        throwDir = forward,
        throwSpeed = throwSpeed,
        adrenaline = adrenaline == true,
        throwId = id,
        leaveInPlace = leaveInPlace == true,
        expectedObject = expectedObject,
    })
end

local function requestThrow()
    throwRequested = true
    fireRelease(dualGrip and 920 or 1060, throwAdrenaline, throwId)
end

local function startDrop(immediate)
    if state == 'idle' or state == 'dropping' then return false end
    if state == 'throwing' and releaseFired then
        if immediate then restoreStance() end
        return false
    end
    if state == 'throwing' and throwAdrenaline then cancelReservedThrow() end
    fireRelease(0, false)
    heldItem, requestedItem = nil, nil
    stats.drops = stats.drops + 1
    if immediate then
        restoreStance()
        return true
    end
    self:sendEvent('BrutalObjectGrabSound', { kind = 'drop' })
    if I.BrutalCameraMotion and I.BrutalCameraMotion.pulse then
        I.BrutalCameraMotion.pulse(-0.035, 0.02, -1.5, 0.22)
    end
    state, stateTime = 'dropping', 0
    throwQueued = false
    playSection(grabGroup(), 'drop start', 'drop stop', 0, true)
    return true
end

local function startThrow()
    if not heldItem or (state ~= 'holding' and state ~= 'raising' and state ~= 'picking') or not canAct() then
        return false
    end
    throwSerial = throwSerial + 1
    throwId = throwSerial
    local adrenaline = I.BrutalAdrenaline
    throwAdrenaline = adrenaline and adrenaline.reserveThrow(throwId) == true or false
    throwRequested = false
    releaseFired = false
    throwQueued = false
    throwFromUse = false
    menuInterruptedThrow = false
    state, stateTime = 'throwing', 0
    local hasClip = useDmAnims()
    playSection(throwGroup(), 'start', 'stop', 0, false)
    if hasClip then requestThrow() end
    return true
end

local function commitTake()
    local item = heldItem or requestedItem
    if item and item:isValid() then
        local eyePos, forward = aimVectors()
        core.sendGlobalEvent('BrutalTakeCommit', {
            player = self,
            object = item,
            eyePos = eyePos,
            throwDir = forward,
            isBook = bookRead == true,
        })
        stats.takes = stats.takes + 1
    end
    restoreStance()
end

local function retractEmptyHand(leaveInPlace)
    if heldItem or requestedItem then
        fireRelease(0, false, nil, leaveInPlace == true)
    end
    heldItem, requestedItem = nil, nil
    pocketTake, bookRead, bookTakeApproved, bookUiSeen, bookCloseFrames = false, false, false, false, 0
    state, stateTime = 'dropping', 0
    throwQueued = false
    playSection(grabGroup(), 'drop start', 'drop stop', 0, true)
end

local function fallbackTake(target)
    if target and target:isValid() then
        core.sendGlobalEvent('BrutalTakeFallback', { player = self, object = target })
    end
end

local function startTake(target, isBook)
    if not target or not target:isValid() then return false end
    if state == 'taking' then
        local same = target == (heldItem or requestedItem)
        commitTake()
        if same then return true end
    elseif state == 'book_reach' or state == 'book_reading' then
        if target == (heldItem or requestedItem) then return true end
        fallbackTake(target)
        return false
    end
    if state ~= 'idle' or not canAct(true) or settings.get('firstPersonAnimations') ~= 'darkMessiah' then
        fallbackTake(target)
        return false
    end
    if I.BrutalMorrowind then
        local melee = I.BrutalMorrowind.status()
        if melee.kicking or melee.bashing then
            fallbackTake(target)
            return false
        end
    end
    if not canGrab(target) then
        fallbackTake(target)
        return false
    end
    savedStance = types.Actor.getStance(self)
    if types.Actor.setBrutalCarryingObject then
        types.Actor.setBrutalCarryingObject(self, true)
    end
    if savedStance ~= types.Actor.STANCE.Nothing then
        types.Actor.setStance(self, types.Actor.STANCE.Nothing)
    end
    requestedItem, heldFragment = target, nil
    pocketTake = true
    bookRead = isBook == true
    bookTakeApproved, bookUiSeen, bookCloseFrames = false, false, 0
    pickupCuePlayed = false
    state, stateTime = bookRead and 'book_reach' or 'taking', 0
    core.sendGlobalEvent('BrutalGrabRequest', { player = self, object = target, pocketTake = true })
    return true
end

local function startGrab(explicitTarget)
    if state ~= 'idle' or not canAct() then return false end
    if I.BrutalMorrowind then
        local melee = I.BrutalMorrowind.status()
        if melee.kicking or melee.bashing then return false end
    end
    local target, fragment, eye, far = explicitTarget
    if not target then target, fragment, eye, far = findTarget() end
    if not fragment and not canGrab(target) then
        stats.rejected = stats.rejected + 1
        return false
    end
    savedStance = types.Actor.getStance(self)
    if types.Actor.setBrutalCarryingObject then
        types.Actor.setBrutalCarryingObject(self, true)
    end
    if savedStance ~= types.Actor.STANCE.Nothing then
        types.Actor.setStance(self, types.Actor.STANCE.Nothing)
    end
    requestedItem, heldFragment = target, fragment
    state, stateTime = 'picking', 0
    core.sendGlobalEvent('BrutalGrabRequest', { player = self, object = target, fragment = fragment, eye = eye, far = far })
    return true
end

local function onGrabTrigger()
    if not canAct() then return end
    if state == 'idle' then
        startGrab()
    elseif state == 'picking' or state == 'holding' or state == 'raising' then
        startDrop(false)
    end
end

local function beginThrowWindup(fromUse)
    if not canAct() then return false end
    if state == 'picking' then
        throwAfterPickup = true
        throwFromUse = fromUse == true
        menuInterruptedThrow = false
        return true
    end
    if state == 'holding' then
        state, stateTime = 'raising', 0
        throwQueued = false
        throwFromUse = fromUse == true
        menuInterruptedThrow = false
        playSection(grabGroup(), 'raise start', 'raise stop', 0, false)
        return true
    end
    return false
end

local function cancelThrowWindup()
    throwFromUse = false
    menuInterruptedThrow = false
    throwAfterPickup = false
    throwQueued = false
    useDown = input.getBooleanActionValue('Use') == true
    if state == 'raising' then
        state, stateTime = 'holding', 0
        playSection(grabGroup(), 'hold start', 'hold stop', 100000, false)
    end
end

local function queueThrowRelease()
    if state == 'raising' or (state == 'picking' and throwAfterPickup) then
        throwQueued = true
        return true
    end
    return false
end

local function onUseChanged(down)
    down = down == true
    if down == useDown then return end
    useDown = down
    -- Track the input edge without treating menu clicks as throw controls.
    if not canAct() then
        if not down and throwFromUse and not throwQueued then
            menuInterruptedThrow = true
        end
        return
    end
    if down then
        if heldItem and (state == 'picking' or state == 'holding') then
            beginThrowWindup(true)
        end
    else
        queueThrowRelease()
    end
end

input.registerTriggerHandler(bindings.GRAB, async:callback(onGrabTrigger))
input.registerActionHandler('Use', async:callback(onUseChanged))

-- A saved handle can be unresolved until its cell is active. Reject
-- unrelated Lua values here and check the reference itself on update.
local function savedObject(value)
    if type(value) == 'userdata' and pcall(function() return value:isValid() end) then return value end
end

local function abandonResume()
    if not heldFragment then pendingWakeItem = requestedItem end
    core.sendGlobalEvent('BrutalResumeAbandoned', {})
    restoreStance()
end

local function onUpdate(dt)
    -- Reacquire the saved object or the specific detached part
    -- once the scene is active, without replaying pickup or a queued throw.
    if state == 'resuming' then
        if dt <= 0 or I.UI.getMode() then return end
        stateTime = stateTime + dt
        if resumeRequested then
            if stateTime > .5 then abandonResume() end
            return
        end
        if stateTime > .6 then
            abandonResume()
            return
        end
        if heldFragment then
            -- A local corpse restores its cuts asynchronously. A remote
            -- owner can already have a resident part in the player's cell.
            if not requestedItem:isValid() or not types.Actor.objectIsInstance(requestedItem) then return end
            if heldFragment == 16 then
                if not types.Actor.isHeadSevered(requestedItem) then return end
            elseif math.floor(types.Actor.getSeveredLimbsMask(requestedItem) / heldFragment) % 2 == 0 then
                return
            end
        elseif not canGrab(requestedItem) then
            abandonResume()
            return
        end
        if not canAct() then
            abandonResume()
            return
        end
        resumeRequested = true
        stateTime = 0
        core.sendGlobalEvent('BrutalGrabRequest',
            { player = self, object = requestedItem, fragment = heldFragment, resume = true })
        return
    end
    if pendingWakeItem and not I.UI.getMode() and dt > 0 then
        local item = pendingWakeItem
        pendingWakeItem = nil
        if item:isValid() and item.enabled and item.cell and item.cell:isInSameSpace(self) then
            core.sendGlobalEvent('BrutalWakeDroppedProp', { player = self, object = item })
        end
    end
    if state == 'idle' then return end
    -- Opening a UI mode precedes the simulation pause by a frame. Keep the
    -- grip and its animation clock intact, including for unpaused UI modes,
    -- while remembering if Use was released in the menu.
    if I.UI.getMode() then
        local uiMode = I.UI.getMode()
        if state == 'book_reading' and (uiMode == 'Book' or uiMode == 'Scroll') then
            bookUiSeen = true
        end
        if throwFromUse and not throwQueued and not input.getBooleanActionValue('Use') then
            menuInterruptedThrow = true
        end
        return
    end
    if dt <= 0 then return end
    local scale = grabTimeScale()
    local realDt = dt / scale
    local timedTransition = state == 'picking' or state == 'taking' or state == 'book_reach'
        or state == 'raising' or state == 'throwing' or state == 'dropping'
    if timedTransition then
        stateTime = stateTime + realDt
        if activeAnimGroup and useDmAnims() then
            local desiredSpeed = activeAnimBaseSpeed / scale
            if activeAnimSpeed ~= desiredSpeed and animation.getCompletion(self, activeAnimGroup) ~= nil then
                animation.setSpeed(self, activeAnimGroup, desiredSpeed)
                activeAnimSpeed = desiredSpeed
            end
        end
    elseif state == 'book_reading' then
        stateTime = stateTime + realDt
    else
        stateTime = stateTime + dt
    end

    if state == 'dropping' then
        local dur = textKeyDuration(grabGroup(), 'drop start', 'drop stop', dualGrip and 0.25 or 0.22)
        if stateTime >= dur then restoreStance() end
        return
    end
    local isPickupState = state == 'taking' or state == 'book_reach' or state == 'book_reading'
    if not canAct(isPickupState) then
        if state == 'taking' then
            if types.Actor.isDead(self) then startDrop(true) else commitTake() end
            return
        elseif state == 'book_reach' or state == 'book_reading' then
            fireRelease(0, false, nil, true)
            restoreStance()
            return
        end
        startDrop(true)
        return
    end
    if throwFromUse and (state == 'raising' or (state == 'picking' and throwAfterPickup))
        and (menuInterruptedThrow or (not throwQueued and not input.getBooleanActionValue('Use'))) then
        cancelThrowWindup()
    end

    if state == 'throwing' then
        local tg = throwGroup()
        local relT = textKeyDuration(tg, 'start', 'release', dualGrip and 0.2667 or 0.1333)
        local recT = textKeyDuration(tg, 'start', 'recover', dualGrip and 0.96 or 0.72)
        if not throwRequested and stateTime >= relT then requestThrow() end
        if releaseFired and stateTime >= recT then restoreStance()
        elseif not releaseFired and stateTime >= math.max(recT + 1.5, 2.5) then restoreStance() end
        return
    end

    -- Picking, holding, or raising: the engine publishes the evaluated grip.
    local target = heldItem or requestedItem
    if not target or not target:isValid() or not target.enabled or not target.cell
        or (not heldFragment and not target.cell:isInSameSpace(self)) then
        startDrop(true)
        return
    end

    if state == 'book_reach' then
        local g = grabGroup()
        local contact = useDmAnims() and textKeyDuration(g, 'pickup start', 'pickup contact', dualGrip and 0.20 or 0.17) or 0
        local contactReal = contact / BOOK_REACH_SPEED + BOOK_CONTACT_HOLD
        if heldItem and stateTime >= contactReal then
            state, stateTime = 'book_reading', 0
            bookUiSeen, bookCloseFrames = false, 0
            if I.BrutalCameraMotion and I.BrutalCameraMotion.pulse then
                I.BrutalCameraMotion.pulse(0.015, -0.01, 0.5, 0.14)
            end
            core.sendGlobalEvent('BrutalBookOpen', { player = self, object = heldItem })
            return
        elseif not heldItem and stateTime > 0.55 then
            local fallbackItem = requestedItem
            restoreStance()
            fallbackTake(fallbackItem)
            return
        end
    elseif state == 'book_reading' then
        if bookTakeApproved then
            local g = grabGroup()
            local contact = useDmAnims() and textKeyDuration(g, 'pickup start', 'pickup contact', dualGrip and 0.20 or 0.17) or 0
            state, stateTime = 'taking', contact / TAKE_SPEED
            pickupCuePlayed = true
            bookTakeApproved = false
            playSection(g, 'pickup contact', 'hold stop', 0, false, TAKE_SPEED)
            if I.BrutalCameraMotion and I.BrutalCameraMotion.pulse then
                I.BrutalCameraMotion.pulse(0.025, -0.015, 0.8, 0.18)
            end
            return
        elseif bookUiSeen then
            bookCloseFrames = bookCloseFrames + 1
            if bookCloseFrames >= 2 then
                retractEmptyHand(true)
            end
            return
        elseif stateTime > 0.40 then
            retractEmptyHand(true)
            return
        end
    elseif state == 'taking' then
        local g = grabGroup()
        local pickDur = textKeyDuration(g, 'pickup start', 'pickup stop', dualGrip and 0.46 or 0.40)
        local contact = useDmAnims() and textKeyDuration(g, 'pickup start', 'pickup contact', dualGrip and 0.20 or 0.17) or 0
        local contactReal = contact / TAKE_SPEED
        local takeDur = (contact + (pickDur - contact) * 0.72 + 0.26) / TAKE_SPEED
        if heldItem and not pickupCuePlayed and stateTime >= contactReal then
            pickupCuePlayed = true
            if I.BrutalCameraMotion and I.BrutalCameraMotion.pulse then
                I.BrutalCameraMotion.pulse(0.025, -0.015, 0.8, 0.18)
            end
        end
        if heldItem and stateTime >= takeDur then
            commitTake()
            return
        elseif not heldItem and stateTime > 0.45 then
            local fallbackItem = requestedItem
            restoreStance()
            fallbackTake(fallbackItem)
            return
        end
    elseif state == 'picking' then
        local pickDur = textKeyDuration(grabGroup(), 'pickup start', 'pickup stop', dualGrip and 0.30 or 0.25)
        local contact = useDmAnims() and textKeyDuration(grabGroup(), 'pickup start', 'pickup contact', 0) or 0
        if heldItem and not pickupCuePlayed and stateTime >= contact then
            pickupCuePlayed = true
            self:sendEvent('BrutalObjectGrabSound', { kind = 'pickup', dualGrip = dualGrip })
            if I.BrutalCameraMotion and I.BrutalCameraMotion.pulse then
                I.BrutalCameraMotion.pulse(0.04, -0.025, 1.5, 0.20)
            end
        end
        if heldItem and stateTime >= pickDur then
            state, stateTime = 'holding', 0
            if activeAnimGroup and activeAnimSpeed ~= 1 and useDmAnims()
                and animation.getCompletion(self, activeAnimGroup) ~= nil then
                animation.setSpeed(self, activeAnimGroup, 1)
                activeAnimBaseSpeed, activeAnimSpeed = 1, 1
            end
            if throwAfterPickup then
                local released = throwQueued
                local fromUse = throwFromUse
                throwAfterPickup = false
                beginThrowWindup(fromUse)
                if released then queueThrowRelease() end
            end
        elseif not heldItem and stateTime > 0.6 then
            -- Hold request timed out / rejected cleanly.
            restoreStance()
            return
        end
    elseif state == 'raising' then
        local raiseDur = textKeyDuration(grabGroup(), 'raise start', 'raise stop', dualGrip and 0.24 or 0.20)
        if throwQueued and stateTime >= raiseDur then
            startThrow()
            return
        end
    end


end

return {
    interfaceName = 'BrutalObjectGrab',
    interface = {
        version = 1,
        grab = function(explicitTarget) return startGrab(explicitTarget) end,
        take = function(target, isBook) return startTake(target, isBook) end,
        drop = function() return startDrop(false) end,
        throwStart = function() return beginThrowWindup() end,
        throwRelease = function() return queueThrowRelease() end,
        throwNow = function() return startThrow() end,
        isActive = function() return state ~= 'idle' end,
        status = function()
            return {
                state = state,
                active = state ~= 'idle',
                heldObject = heldItem,
                heldFragment = heldFragment,
                dualGrip = dualGrip,
                meleeWeapon = meleeWeapon,
                pocketTake = pocketTake,
                savedStance = savedStance,
                grabs = stats.grabs,
                takes = stats.takes,
                drops = stats.drops,
                throws = stats.throws,
                adrenalineThrows = stats.adrenalineThrows,
                headHits = stats.headHits,
                bodyHits = stats.bodyHits,
                knockdowns = stats.knockdowns,
                rejected = stats.rejected,
                lastReaction = stats.lastReaction,
                lastHit = stats.lastHit,
            }
        end,
    },
    eventHandlers = {
        BrutalObjectGripLost = function(data)
            if state == 'idle' then return end
            if not data or not data.object or data.object == heldItem or data.object == requestedItem then
                stats.drops = stats.drops + 1
                restoreStance()
            end
        end,
        BrutalTakeRequest = function(data)
            if not data or not data.object then return end
            startTake(data.object, data.isBook == true)
        end,
        BrutalBookTakeApproved = function(data)
            if (state == 'book_reading' or state == 'book_reach')
                and data and data.object == (heldItem or requestedItem) then
                bookTakeApproved = true
            end
        end,
        BrutalObjectHeld = function(data)
            if (state ~= 'picking' and state ~= 'taking' and state ~= 'book_reach' and state ~= 'resuming')
                or not data or data.object ~= requestedItem then
                if data and data.object then fireRelease(0, false, nil, false, data.object) end
                return
            end
            heldItem = data.object
            heldFragment = data.fragment ~= 0 and data.fragment or nil
            dualGrip = data.dualGrip == true
            meleeWeapon = data.meleeWeapon == true
            pocketTake = (state == 'taking' or state == 'book_reach') and data.pocketTake == true
            stateTime = 0
            if state == 'resuming' then
                state = 'holding'
                pickupCuePlayed = true
                playSection(grabGroup(), 'hold start', 'hold stop', 100000, false)
            elseif state == 'book_reach' then
                if not useDmAnims() then
                    local fallbackItem = heldItem
                    fireRelease(0, false, nil, true)
                    restoreStance()
                    fallbackTake(fallbackItem)
                    return
                end
                playSection(grabGroup(), 'pickup start', 'pickup contact', 0, false, BOOK_REACH_SPEED)
            elseif state == 'taking' then
                if not useDmAnims() then
                    commitTake()
                    return
                end
                playSection(grabGroup(), 'pickup start', 'hold stop', 0, false, TAKE_SPEED)
            else
                stats.grabs = stats.grabs + 1
                -- Loop only the hold. Cancelling and restarting at pickup
                -- stop exposes the unfitted hand pose for one rendered frame.
                playSection(grabGroup(), 'pickup start', 'hold stop', 100000, false)
            end
        end,
        BrutalObjectHoldFailed = function(data)
            if data and data.object and requestedItem and data.object ~= requestedItem then return end
            if state == 'resuming' then
                abandonResume()
            elseif state == 'picking' then
                stats.rejected = stats.rejected + 1
                restoreStance()
            elseif state == 'taking' or state == 'book_reach' then
                local fallbackItem = requestedItem
                restoreStance()
                fallbackTake(fallbackItem)
            end
        end,
        BrutalObjectThrowResolved = function(data)
            if not data or data.throwId ~= throwId or state ~= 'throwing' or releaseFired then return end
            if not data.released then restoreStance();return end
            releaseFired = true
            heldItem, heldFragment = nil, nil
            stats.throws = stats.throws + 1
            if throwAdrenaline then stats.adrenalineThrows = stats.adrenalineThrows + 1 end
            self:sendEvent('BrutalObjectGrabSound', { kind = 'throw', adrenaline = throwAdrenaline })
            if not useDmAnims() and I.BrutalCameraMotion and I.BrutalCameraMotion.pulse then
                I.BrutalCameraMotion.pulse(throwAdrenaline and 0.20 or 0.14, 0.07, 0, 0.28)
            end
        end,
        BrutalThrownObjectHit = function(data)
            if type(data) ~= 'table' then return end
            if data.headHit then stats.headHits = stats.headHits + 1 else stats.bodyHits = stats.bodyHits + 1 end
            if data.knockedDown then stats.knockdowns = stats.knockdowns + 1 end
            stats.lastReaction = data.reaction or ''
            stats.lastHit = data
        end,
    },
    engineHandlers = {
        onUpdate = onUpdate,
        onSave = function()
            local item = state == 'resuming' and requestedItem or heldItem
            if bookRead or not item or not item:isValid() then item = nil end
            local carry = state == 'holding' or state == 'raising' or state == 'resuming'
            return {
                stance = savedStance,
                throwSerial = throwSerial,
                carriedItem = carry and item or nil,
                carriedFragment = carry and item and heldFragment or nil,
                droppedItem = not carry and not heldFragment and item or nil,
            }
        end,
        onLoad = function(data)
            if type(data) ~= 'table' then data = {} end
            local previousStance = data.stance
            if previousStance ~= types.Actor.STANCE.Weapon and previousStance ~= types.Actor.STANCE.Spell then
                previousStance = types.Actor.STANCE.Nothing
            end
            heldItem, requestedItem, heldFragment, dualGrip, meleeWeapon, pocketTake, savedStance = nil, nil, nil, false, false, false, nil
            bookRead, bookTakeApproved, bookUiSeen, bookCloseFrames = false, false, false, 0
            resumeRequested = false
            pendingWakeItem = savedObject(data.droppedItem)
            state, stateTime, useDown, throwQueued, releaseFired, throwAdrenaline = 'idle', 0, false, false, false, false
            pickupCuePlayed = false
            throwAfterPickup = false
            throwFromUse, menuInterruptedThrow = false, false
            local savedThrowSerial = type(data.throwSerial) == 'number'
                and data.throwSerial == data.throwSerial and data.throwSerial or 0
            throwSerial, throwId, throwRequested = savedThrowSerial, nil, false
            cancelAnims()
            local carried = savedObject(data.carriedItem)
            local part = data.carriedFragment
            if carried and (part == nil or part == 1 or part == 2 or part == 4 or part == 8 or part == 16) then
                heldFragment = part
                state, requestedItem, savedStance = 'resuming', carried, previousStance
                pendingWakeItem = nil
            end
            if types.Actor.setBrutalCarryingObject then
                types.Actor.setBrutalCarryingObject(self, state == 'resuming')
            end
            if state == 'idle' and previousStance ~= types.Actor.STANCE.Nothing
                and types.Actor.getStance(self) == types.Actor.STANCE.Nothing then
                types.Actor.setStance(self, previousStance)
            end
        end,
    },
}
