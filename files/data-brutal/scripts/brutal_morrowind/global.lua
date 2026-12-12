local world = require('openmw.world')
local types = require('openmw.types')
local util = require('openmw.util')
local core = require('openmw.core')
local vfs = require('openmw.vfs')
local C = require('scripts.brutal_morrowind.config')
local S = require('scripts.brutal_morrowind.settings')
local storage = require('openmw.storage')
local soundPrefix = 'sound/brutal_dm/'
assert(type(world.applyObjectImpulse) == 'function', 'Brutal Morrowind requires native dynamic props')
local function sendPhysicsAvailability(player)
    player:sendEvent('BrutalPhysicsAvailable', {available = true,
        superKick = type(world.applyNpcSuperKick) == 'function',
        objectGrab = type(world.holdObject) == 'function'})
end

return {
    engineHandlers = {onPlayerAdded = sendPhysicsAvailability},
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
            or not item.cell:isInSameSpace(attacker) or not types.Item.objectIsInstance(item) then return end
        if types.Light.objectIsInstance(item) then
            local lightRec = types.Light.record(item)
            if not lightRec or not lightRec.isCarriable then return end
        end
        local box = item:getBoundingBox()
        local center = box and box.center or item.position
        local delta = center - attacker.position
        local flatDist = util.vector3(delta.x, delta.y, 0):length()
        if flatDist > C.reach + 35 or delta.z < -40 or delta.z > 175 then return end
        local direction = util.vector3(data.direction.x, data.direction.y, 0)
        if direction:length() < 0.1 then return end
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
        if not S.get('enabled') or not S.get('objectGrabEnabled') then return end
        local item, player = data.object, data.player
        if not item or not item:isValid() or not player or not player:isValid()
            or not item.cell or types.Actor.isDead(player) then return end
        -- The engine verifies the exact fragment and the crosshair ray in
        -- the loaded cell. The shared inventory stays on its original actor.
        if not data.fragment and not item.cell:isInSameSpace(player) then return end
        world.holdObject(item, player, data.fragment, data.eye, data.far)
    end, BrutalGrabRelease = function(data)
        if type(world.releaseHeldObject) ~= 'function' then return end
        local player = data.player
        if not player or not player:isValid() or not data.eyePos or not data.throwDir then return end
        world.releaseHeldObject(player, data.eyePos, data.throwDir, data.throwSpeed or 0, data.adrenaline == true,
            data.throwId)
    end, BrutalWakeDroppedProp = function(data)
        if type(world.wakeDynamicProp) ~= 'function' then return end
        local item, player = data.object, data.player
        if not item or not item:isValid() or not item.enabled or not item.cell
            or not player or not player:isValid() or not item.cell:isInSameSpace(player)
            or not types.Item.objectIsInstance(item) then return end
        world.wakeDynamicProp(item)
    end, BrutalPlayObjectSound3d = function(data)
        if not S.get('combatSounds') or type(data) ~= 'table' or type(data.file) ~= 'string' then return end
        if data.file:sub(1, #soundPrefix) ~= soundPrefix or not vfs.fileExists(data.file) then return end
        local target = data.object
        if not target or not target:isValid() or not target.enabled or not target.cell then return end
        core.sound.playSoundFile3d(data.file, target, {
            volume = math.max(0.05, math.min(1, tonumber(data.volume) or 0.5)),
            pitch = math.max(0.5, math.min(2, tonumber(data.pitch) or 1)),
        })
    end},
}
