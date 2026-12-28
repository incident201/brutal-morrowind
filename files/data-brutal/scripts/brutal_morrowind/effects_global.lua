local settings=require('scripts.brutal_morrowind.settings')
local world = require('openmw.world')
local types = require('openmw.types')
local function available()
    if type(world.spawnBrutalImpact) ~= 'function'
        or type(world.getBrutalImpactStats) ~= 'function' then return false end
    local state = world.getBrutalImpactStats()
    -- Availability describes resources, not the current switches. Local
    -- Combat scripts cache this capability and must resume after re-enabling.
    return state.bloodAvailable == true and state.sparksAvailable == true
end
local function actorBloodType(actor)
    if types.NPC.objectIsInstance(actor) then
        local rec = types.NPC.record(actor)
        return rec and rec.bloodType or 0
    end
    if types.Creature.objectIsInstance(actor) then
        local rec = types.Creature.record(actor)
        return rec and rec.bloodType or 0
    end
    return 0
end
local function setBloodData(data, fromSave)
    if type(world.setBrutalBloodData) == 'function' then world.setBrutalBloodData(data or '', fromSave) end
end
return {
engineHandlers = {
    onInit = function() setBloodData('') end,
    onSave = function()
        return {blood = type(world.getBrutalBloodData) == 'function' and world.getBrutalBloodData() or ''}
    end,
    onLoad = function(data) setBloodData(type(data) == 'table' and type(data.blood) == 'string' and data.blood or '', true) end,
},
eventHandlers = {
    BrutalWeaponBlood = function(data)
        if not settings.get('weaponBlood')
            or type(world.addBrutalWeaponBlood) ~= 'function' then return end
        local attacker, victim, player = data.attacker, data.victim, world.players[1]
        if not attacker or not attacker:isValid() or not victim or not victim:isValid() or not victim.cell
            or not player or not player.cell or not data.position then return end
        local connected = victim.cell == player.cell or (victim.cell.isExterior and player.cell.isExterior)
        if not connected or (victim.position - player.position):length() > 6000 then return end
        world.addBrutalWeaponBlood(attacker, victim, data.position, {
            kind = data.kind, power = data.power == true, weapon = data.weapon,
        })
    end,
    BrutalRestoreBloodDecals = function(data)
        if not settings.get('bloodDecals') then return end
        if type(world.restoreNpcBloodDecals) == 'function' and data.actor and data.actor:isValid()
            and type(data.data) == 'string' then world.restoreNpcBloodDecals(data.actor, data.data, data.requestId or 0) end
    end,
    BrutalFeedbackQuery = function(data)
        if data.actor and data.actor:isValid() then
            data.actor:sendEvent('BrutalFeedbackAvailable', {available = available()})
        end
    end,
    BrutalImpact = function(data)
        if data.kind=='blood' and not (settings.get('bloodEffects') or settings.get('bloodDecals'))
            or data.kind=='sparks' and not settings.get('sparkEffects') then return end
        if type(world.spawnBrutalImpact) ~= 'function' or (data.kind ~= 'blood' and data.kind ~= 'sparks') then return end
        local actor, player = data.actor, world.players[1]
        if not actor or not actor:isValid() or not actor.enabled or not actor.cell
            or not player or not player.cell or not types.Actor.objectIsInstance(actor) then return end
        local bloodType = data.kind == 'blood' and (type(data.bloodType) == 'number' and data.bloodType or actorBloodType(actor)) or nil
        local connected = actor.cell == player.cell or (actor.cell.isExterior and player.cell.isExterior)
        if not connected or not data.position or (data.position - player.position):length() > 2400 then return end
        local maxActorDist = (data.contactExact and types.Actor.isDead(actor)) and 2400 or 450
        if (data.position - actor.position):length() > maxActorDist then return end
        world.spawnBrutalImpact(data.kind, data.position, data.direction, {
            intensity = math.max(0.25, math.min(3, data.intensity or 1)), power = data.power == true,
            contactExact = data.contactExact == true,
            actor = data.kind == 'blood' and data.woundKind ~= 'projectile' and actor
                or not data.contactExact and data.kind == 'sparks' and data.attachment == 'shield' and actor or nil,
            woundKind = data.woundKind, clinchId = data.clinchId,
            woundPart = data.woundPart,
            bloodType = bloodType,
            attachment = not data.contactExact and data.kind == 'sparks' and data.attachment == 'shield' and 'shield' or nil,
        })
    end,
}}
