local world = require('openmw.world')
local types = require('openmw.types')
local util = require('openmw.util')
local core = require('openmw.core')
local vfs = require('openmw.vfs')
local I = require('openmw.interfaces')
local C = require('scripts.brutal_morrowind.config')
local S = require('scripts.brutal_morrowind.settings')
local storage = require('openmw.storage')
local soundPrefix = 'sound/brutal_dm/'
assert(type(world.applyObjectImpulse) == 'function', 'Brutal Morrowind requires native dynamic props')

local function canAnimateTake(obj, actor)
    if not S.get('enabled') or not S.get('animatedPickupEnabled')
        or S.get('firstPersonAnimations') ~= 'darkMessiah' then
        return false
    end
    if type(world.holdObject) ~= 'function' or type(world.canHoldObject) ~= 'function' then
        return false
    end
    if not actor or actor ~= world.players[1] or not actor:isValid()
        or types.Actor.isDead(actor) or types.NPC.isWerewolf(actor) then
        return false
    end
    if not obj or not obj:isValid() or not obj.enabled or not obj.cell or obj.parentContainer then
        return false
    end
    if not obj.cell:isInSameSpace(actor) then
        return false
    end
    if types.Light.objectIsInstance(obj) then
        local lightRec = types.Light.record(obj)
        if not lightRec or not lightRec.isCarriable then return false end
    end
    if world.mwscript and world.mwscript.getLocalScript(obj) then
        return false
    end
    return world.canHoldObject(obj) == true
end

if I.Activation and type(I.Activation.addHandlerForType) == 'function' then
    local takeTypes = {
        types.Apparatus, types.Armor, types.Book, types.Clothing, types.Ingredient, types.Light,
        types.Lockpick, types.Miscellaneous, types.Potion, types.Probe, types.Repair, types.Weapon,
    }
    local function onTakeActivate(obj, actor)
        if not canAnimateTake(obj, actor) then return true end
        actor:sendEvent('BrutalTakeRequest', {
            object = obj,
            isBook = types.Book and types.Book.objectIsInstance(obj) == true or false,
        })
        return false
    end
    for _, itemType in ipairs(takeTypes) do
        if itemType then
            I.Activation.addHandlerForType(itemType, onTakeActivate)
        end
    end
end
local function sendPhysicsAvailability(player)
    player:sendEvent('BrutalPhysicsAvailable', {available = true,
        superKick = type(world.applyNpcSuperKick) == 'function',
        objectGrab = type(world.holdObject) == 'function'})
end

-- Only the reference physically held at save time may resume without
-- another pickup. A normal grab always uses the usual ownership checks.
local savedGrip, savedFragment
local function savedObject(value)
    return type(value) == 'userdata' and value:isValid() and value or nil
end
return {
    engineHandlers = {
        onPlayerAdded = sendPhysicsAvailability,
        onSave = function()
            local item = world.getHeldObject()
            if item then
                local fragment = type(world.getHeldFragment) == 'function' and world.getHeldFragment() or nil
                return { held = item, fragment = fragment }
            end
            if savedGrip and savedGrip:isValid() then
                return { held = savedGrip, fragment = savedFragment }
            end
        end,
        onLoad = function(data)
            savedGrip = type(data) == 'table' and savedObject(data.held) or nil
            savedFragment = savedGrip and data.fragment or nil
        end,
    },
    eventHandlers = {BrutalPhysicsQuery = function(data)
        if data.player == world.players[1] then sendPhysicsAvailability(data.player) end
    end, BrutalSettingsChanged = function(data)
        if data.player ~= world.players[1] or type(data.values) ~= 'table' then return end
        storage.globalSection(S.SYNC):set('values', data.values)
    end, BrutalPropImpulse = function(data)
        if not S.get('dynamicProps') then return end
        local item, attacker = data.item, data.attacker
        if not item or not item:isValid() or not item.enabled or not item.cell
            or not attacker or not attacker:isValid() or types.Actor.isDead(attacker)
            or not item.cell:isInSameSpace(attacker) then return end
        local scenery = not types.Item.objectIsInstance(item)
        local sceneryMass = scenery and types.Actor.getSceneryMass and types.Actor.getSceneryMass(item) or 0
        if scenery and sceneryMass <= 0 then return end
        if types.Light.objectIsInstance(item) then
            local lightRec = types.Light.record(item)
            if not lightRec or not lightRec.isCarriable then return end
        end
        local box = item:getBoundingBox()
        local center = box and box.center or item.position
        local delta = center - attacker.position
        local flatDist = util.vector3(delta.x, delta.y, 0):length()
        local margin = scenery and box and box.halfSize:length() or 0
        if flatDist > C.reach + 35 + margin or delta.z < -40 - margin or delta.z > 175 + margin then return end
        local direction = util.vector3(data.direction.x, data.direction.y, 0)
        if direction:length() < 0.1 then return end
        if scenery then
            local bash = data.kind == 'bash'
            -- Limit momentum as well as velocity. A heavy cabinet only rocks
            -- under the same impulse that tips a chair or rolls a barrel.
            local push = math.min(sceneryMass * (bash and 290 or 345), bash and 2700 or 3600)
            local lift = math.min(push * 0.26, 420)
            world.applyObjectImpulse(item, direction:normalize() * push + util.vector3(0, 0, lift),
                sceneryMass, data.contact or attacker.position + util.vector3(0, 0, bash and 72 or 40))
            return
        end
        -- Reuse an existing body's mass: released equipment has a lighter proxy
        -- than an ordinary prop, and a kick must not replace its mass/inertia.
        local record = item.type.record(item)
        local weight = math.max(0, record.weight or 1)
        local state = world.getReleasedEquipmentState(item)
        local mass = state and state.mass
        if not mass or mass <= 0 then mass = math.max(0.25, math.min(50, weight * 0.5)) end
        -- Give equipment enough lift to clear floor friction. Response follows
        -- inventory weight consistently for loose and released copies of an item.
        local isBash = data.kind == 'bash'
        local decay = math.max(0.4, math.min(1.0, tonumber(data.decay) or 1.0))
        local baseSpeed = isBash and 410 or 500
        local speed = math.max(isBash and 160 or 220, math.min(isBash and 520 or 650,
            (baseSpeed * decay) / math.sqrt(1 + weight / 12)))
        local liftFrac = isBash and 0.30 or 0.36
        local velocity = direction:normalize() * speed
            + util.vector3(0, 0, math.max(isBash and 75 or 95, math.min(180, speed * liftFrac)))
        local originZ = isBash and 72 or 40
        world.applyObjectImpulse(item, velocity * mass, mass, attacker.position + util.vector3(0, 0, originZ))
    end, BrutalGrabRequest = function(data)
        local item, player = data.object, data.player
        local resume = data.resume == true
        local function rejectResume()
            if resume then
                savedGrip, savedFragment = nil, nil
                if player and player:isValid() then
                    player:sendEvent('BrutalObjectHoldFailed', { object = item })
                end
            end
        end
        if not S.get('enabled') then rejectResume(); return end
        if data.pocketTake then
            if not S.get('animatedPickupEnabled') then return end
        elseif not S.get('objectGrabEnabled') then
            rejectResume()
            return
        end
        if not item or not item:isValid() or not player or not player:isValid()
            or not item.cell or types.Actor.isDead(player) then
            rejectResume()
            return
        end
        -- A detached part can be in a different cell from its owner.
        -- The engine checks the pickup ray or the saved part's reach.
        if not data.fragment and not item.cell:isInSameSpace(player) then
            rejectResume()
            return
        end
        if resume and (item ~= savedGrip or data.fragment ~= savedFragment or data.pocketTake) then
            rejectResume()
            return
        end
        savedGrip, savedFragment = nil, nil
        world.holdObject(item, player, data.fragment, data.eye, data.far, data.pocketTake == true, resume)
    end, BrutalResumeAbandoned = function()
        savedGrip, savedFragment = nil, nil
    end, BrutalBookOpen = function(data)
        local item, player = data and data.object, data and data.player
        if not player or not player:isValid() or not item or not item:isValid() then return end
        if not item.enabled or not item.cell or item.parentContainer or item.count <= 0 then return end
        world._runStandardActivationAction(item, player)
    end, BrutalTakeCommit = function(data)
        local item, player = data and data.object, data and data.player
        if not player or not player:isValid() or not item or not item:isValid() then return end
        if type(world.getHeldObject) == 'function' and world.getHeldObject() == item then
            world.releaseHeldObject(player, data.eyePos or player.position,
                data.throwDir or util.vector3(0, 1, 0), 0, false)
        end
        if not item.enabled or not item.cell or item.parentContainer or item.count <= 0 then return end
        types.Actor.activeEffects(player):remove('invisibility')
        if data.isBook and type(world.takeBookObject) == 'function' then
            world.takeBookObject(item, player)
        else
            world._runStandardActivationAction(item, player)
        end
    end, BrutalTakeFallback = function(data)
        local item, player = data and data.object, data and data.player
        if not player or not player:isValid() or not item or not item:isValid() then return end
        if type(world.getHeldObject) == 'function' and world.getHeldObject() == item then
            world.releaseHeldObject(player, player.position, util.vector3(0, 1, 0), 0, false, nil, true)
        end
        if not item.enabled or not item.cell or item.parentContainer or item.count <= 0 then return end
        types.Actor.activeEffects(player):remove('invisibility')
        world._runStandardActivationAction(item, player)
    end, BrutalGrabRelease = function(data)
        if type(world.releaseHeldObject) ~= 'function' then return end
        local player = data.player
        if not player or not player:isValid() or not data.eyePos or not data.throwDir then return end
        if data.expectedObject and type(world.getHeldObject) == 'function'
            and world.getHeldObject() ~= data.expectedObject then
            return
        end
        world.releaseHeldObject(player, data.eyePos, data.throwDir, data.throwSpeed or 0, data.adrenaline == true,
            data.throwId, data.leaveInPlace == true)
    end, BrutalWakeDroppedProp = function(data)
        if type(world.wakeDynamicProp) ~= 'function' then return end
        local item, player = data.object, data.player
        if not item or not item:isValid() or not item.enabled or not item.cell
            or not player or not player:isValid() or not item.cell:isInSameSpace(player)
            or not types.Item.objectIsInstance(item) then return end
        world.wakeDynamicProp(item)
    end, BrutalPlayObjectSound3d = function(data)
        if not S.get('combatSounds') or type(data) ~= 'table' then return end
        local target = data.object
        if not target or not target:isValid() or not target.enabled or not target.cell then return end
        local opts = {
            volume = math.max(0.05, math.min(1, tonumber(data.volume) or 0.5)),
            pitch = math.max(0.5, math.min(2, tonumber(data.pitch) or 1)),
        }
        if type(data.file) == 'string' and data.file:sub(1, #soundPrefix) == soundPrefix and vfs.fileExists(data.file) then
            core.sound.playSoundFile3d(data.file, target, opts)
        elseif type(data.soundId) == 'string' and data.soundId ~= '' then
            core.sound.playSound3d(data.soundId, target, opts)
        end
    end, BrutalNpcMovePrepare = function(data)
        local actor, player = data and data.actor, data and data.player
        if not actor or not actor:isValid() or not player or not player:isValid() then return end
        if types.Actor.isDead(actor) then return end
        actor:sendEvent('StartAIPackage', { type = 'Combat', target = player })
    end, BrutalNpcMoveRequest = function(data)
        if type(world.triggerBrutalNpcMove) ~= 'function' then return end
        local actor, player = data and data.actor, data and data.player
        if not actor or not actor:isValid() or not player or not player:isValid() or player ~= world.players[1] then return end
        if type(data.move) ~= 'string' then return end
        world.triggerBrutalNpcMove(actor, data.move)
    end},
}
