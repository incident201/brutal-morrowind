local settings=require('scripts.brutal_morrowind.settings')
-- Requires the native ragdoll backport in this project's engine. Creatures with no rig ignore it.
-- Observe ordinary combat without replacing damage, death, inventory or crime.
local self = require('openmw.self')
local types = require('openmw.types')
local core = require('openmw.core')
local nearby = require('openmw.nearby')
local util = require('openmw.util')
local I = require('openmw.interfaces')
local C = require('scripts.brutal_morrowind.config')
local wasAlive, lastDirection, hitAge, hitStrength = nil, nil, 10, 0
local poweredHit = false
local authoredVelocity
local maxPoseBytes = types.Actor.MAX_RAGDOLL_POSE_BYTES
local function staggerOffset()
    local id = tostring(self.id or '')
    local h = 0
    for i = 1, #id do h = (h * 31 + id:byte(i)) % 17 end
    return h * 0.06
end
local ragdollPose, restoreRagdoll, restoreDelay, poseWait, poseStableCount = '', false, 0, 0.5, 0
local wallPin = nil
local announceSavedPose = false
local function capturePose()
    if types.Player.objectIsInstance(self) or not types.Actor.isDead(self) then return end
    if type(types.Actor.getRagdollPoseData) ~= 'function' then return end
    local pose = types.Actor.getRagdollPoseData(self)
    local hasLiveRagdoll = type(pose) == 'string' and #pose > 0 and #pose <= maxPoseBytes
    if hasLiveRagdoll then
        if pose == ragdollPose then
            poseStableCount = poseStableCount + 1
        else
            ragdollPose = pose
            poseStableCount = 0
        end
    end
    if type(types.Actor.getWallPinData) == 'function' then
        local pin = types.Actor.getWallPinData(self)
        if type(pin) == 'table' and type(pin.data) == 'string' and #pin.data > 0 and pin.weapon and pin.weapon:isValid() then
            wallPin = { data = pin.data, weapon = pin.weapon, surface = pin.surface }
        elseif hasLiveRagdoll then
            wallPin = nil
        end
    end
end
local function scheduleRestore()
    if types.Player.objectIsInstance(self) or not types.Actor.isDead(self) then
        restoreRagdoll, restoreDelay = false, 0
        return
    end
    restoreRagdoll = true
    -- Give dismemberment restores and initial death-pose evaluation a brief window first.
    restoreDelay = ragdollPose ~= '' and 0.15 or 0.18
end
local W = types.Weapon.TYPE
local HEAVY_TWO_HAND = {
    [W.LongBladeTwoHand] = true,
    [W.AxeTwoHand] = true,
    [W.BluntTwoClose] = true,
    [W.BluntTwoWide] = true,
    [W.SpearTwoWide] = true,
}
local DIAGONAL_CHOP = {
    [W.LongBladeOneHand] = true,
    [W.LongBladeTwoHand] = true,
    [W.AxeOneHand] = true,
    [W.AxeTwoHand] = true,
    [W.BluntOneHand] = true,
    [W.BluntTwoClose] = true,
}
local function planar(v)
    if not v then return nil end
    local p = util.vector3(v.x, v.y, 0)
    local len = p:length()
    return len > 1e-3 and (p / len) or nil
end
local function deathVelocity()
    if authoredVelocity and hitAge < 3 then return authoredVelocity end
    if lastDirection and hitAge < 3 then
        return lastDirection * (poweredHit and 600 or (120 + 160 * hitStrength))
            + util.vector3(0, 0, poweredHit and 120 or 60)
    end
    return util.vector3(0, 0, 0)
end
I.Combat.addOnHitHandler(function(attack)
    if not settings.get('ragdollEnabled') then return end
    if attack.successful and (not attack.brutalBlocked or attack.brutalOnStrikeMagic)
        and (((attack.damage or {}).health or 0) > 0 or attack.brutalOnStrikeMagic)
        and attack.attacker and attack.attacker:isValid() then
        authoredVelocity = nil
        local fwd = planar(self.position - attack.attacker.position)
            or (attack.attacker ~= self and planar(attack.attacker.rotation * util.vector3(0, 1, 0)))
            or nil
        local actorRight = planar(attack.attacker.rotation * util.vector3(1, 0, 0))
            or (fwd and util.vector3(fwd.y, -fwd.x, 0)) or util.vector3(1, 0, 0)
        local side = attack.brutalImpactDirection and planar(attack.brutalImpactDirection) or nil
        if attack.brutalGroundFinisher then
            -- Ground finishers pin the prone victim beneath the blade rather than launching them away.
            authoredVelocity = util.vector3(0, 0, 0)
            lastDirection = nil
            hitAge = 0
        elseif attack.brutalKick and not attack.brutalSlide and not attack.brutalSuperKick
            and attack.brutalRagdollVelocity then
            authoredVelocity = attack.brutalRagdollVelocity
            hitAge = 0
        elseif attack.sourceType == 'ranged' and attack.brutalFlightDirection
            and attack.brutalFlightDirection:length() > 1e-3 then
            -- The native contact supplies a segment, not a unit vector. Retain
            -- its pitch so downhill and upward shots launch in the right direction.
            local flight = attack.brutalFlightDirection:normalize()
            local ammo = attack.ammo and types.Weapon.records[attack.ammo]
            local strength = math.max(0, math.min(1, attack.strength or 0))
            local speed = 75 + 50 * strength
            if ammo and ammo.type == W.Arrow then speed = 85 + 65 * strength end
            if ammo and ammo.type == W.Bolt then speed = 170 end
            if attack.brutalPowered and not attack.brutalPoweredResisted then speed = 420 end
            authoredVelocity = flight * speed
            hitAge = 0
        elseif attack.brutalPowered and attack.brutalImpactDirection then
            -- The event snapshots the imported player's one-handed slash direction.
            -- Start the lethal pose in that direction, without an earlier forward/up shove.
            authoredVelocity = attack.brutalImpactDirection * (250 * 1.84265547703229)
            hitAge = 0
        elseif fwd and attack.sourceType == 'melee' and attack.brutalPowered then
            local weaponKind = (attack.weapon and attack.weapon:isValid()
                and types.Weapon.objectIsInstance(attack.weapon))
                and types.Weapon.record(attack.weapon).type or nil
            local classicFp = types.Actor.getBrutalOption
                and types.Actor.getBrutalOption('classicFirstPerson') == true
            local dir = fwd
            if attack.brutalAttackType == 'chop' and not attack.brutalFallStrike
                and weaponKind and DIAGONAL_CHOP[weaponKind] and not classicFp then
                dir = planar(fwd * 0.82 - actorRight * 0.57) or fwd
            end
            authoredVelocity = dir * 395 + util.vector3(0, 0, 110)
            hitAge = 0
        elseif fwd and attack.sourceType == 'melee' and attack.brutalCharged
            and not attack.brutalPowered and not attack.brutalWeak then
            local weaponKind = (attack.weapon and attack.weapon:isValid()
                and types.Weapon.objectIsInstance(attack.weapon))
                and types.Weapon.record(attack.weapon).type or nil
            local classicFp = types.Actor.getBrutalOption
                and types.Actor.getBrutalOption('classicFirstPerson') == true
            local dir = fwd
            if attack.brutalRushStrike and side then
                dir = planar(fwd * 0.74 + side * 0.67) or fwd
            elseif attack.brutalAttackType == 'slash' and side then
                dir = planar(side * 0.92 + fwd * 0.38) or side
            elseif attack.brutalAttackType == 'chop' and not attack.brutalFallStrike
                and weaponKind and DIAGONAL_CHOP[weaponKind] and not classicFp then
                dir = planar(fwd * 0.82 - actorRight * 0.57) or fwd
            end
            local speed, lift = 265, 85
            if weaponKind and HEAVY_TWO_HAND[weaponKind] then
                speed, lift = 310, 95
            elseif weaponKind == W.ShortBladeOneHand or not weaponKind then
                speed, lift = 220, 75
            end
            authoredVelocity = dir * speed + util.vector3(0, 0, lift)
            hitAge = 0
        end
        if fwd and not attack.brutalGroundFinisher then
            lastDirection = (attack.sourceType == 'melee' and not attack.brutalPowered and side
                and planar(fwd * 0.55 + side * 0.83)) or fwd
            hitAge = 0
            hitStrength = math.max(0, math.min(1, attack.strength or 0))
            poweredHit = attack.brutalPowered == true
        end
        if not types.Player.objectIsInstance(self) then
            -- Handlers run in reverse registration order. Native Combat reads this
            -- before queueing damage; it starts physics only if that damage is lethal.
            attack.brutalRagdollVelocity = deathVelocity()
        end
    end
end)
return {eventHandlers = {
    -- A kick struck this corpse or its severed head: during the finisher the
    -- slow motion lasts a little longer so the flight can be seen.
    BrutalRagdollKicked = function(data)
        if not settings.get('ragdollEnabled') or not settings.get('kickEnabled') then return end
        poseStableCount, poseWait = 0, 0
        -- Physics confirms the surface actually struck. Corpse kicks bypass the
        -- living Combat path, so their impact feedback belongs to this receipt.
        if (settings.get('bloodEffects') or settings.get('bloodDecals')) and data.position and data.direction then
            core.sendGlobalEvent('BrutalImpact', {actor=self, kind='blood',
                position=data.position, direction=(-data.direction+util.vector3(0,0,.5)):normalize(),
                -- Physics part indices are not ESM armor/skin part tags. Let
                -- decal projection choose the current skin nearest this point.
                contactExact=true, woundKind='kick', intensity=1})
        end
        core.sendGlobalEvent('BrutalAdrenalineSlowMotionExtend',
            {seconds = C.slowMotionKickExtension, maximum = C.slowMotionKickExtensionMax})
        -- Only the player kicks ragdolls; it pays the kick's stamina.
        for _, player in ipairs(nearby.players) do player:sendEvent('BrutalRagdollKickLanded', data) end
    end,
}, engineHandlers = {
    onInit = function()
        wasAlive = not types.Actor.isDead(self)
        poseWait = 0.5 + staggerOffset()
        scheduleRestore()
    end,
    onSave = function()
        capturePose()
        return { ragdollPose = ragdollPose, wallPin = wallPin }
    end,
    onLoad = function(data)
        wasAlive, lastDirection, hitAge = not types.Actor.isDead(self), nil, 10
        poweredHit = false
        authoredVelocity = nil
        ragdollPose = data and type(data.ragdollPose) == 'string' and #data.ragdollPose <= maxPoseBytes
            and data.ragdollPose or ''
        wallPin = (data and type(data.wallPin) == 'table' and type(data.wallPin.data) == 'string'
            and #data.wallPin.data <= 512 and data.wallPin.data:sub(1,4) == 'WPN1'
            and data.wallPin.weapon) and data.wallPin or nil
        poseWait, poseStableCount = 0, 0
        announceSavedPose = ragdollPose ~= ''
        scheduleRestore()
    end,
    onActive = function()
        if types.Actor.isDead(self) then
            scheduleRestore()
        end
    end,
    onInactive = function()
        capturePose()
    end,
    onUpdate = function(dt)
        if announceSavedPose then
            announceSavedPose = false
            -- Merge the saved pose with cut restores before their first native action,
            -- including when only a detached part is near the player.
            core.sendGlobalEvent('BrutalRagdollDeath', { actor = self, velocity = util.vector3(0, 0, 0),
                savedPose = ragdollPose, wallPin = wallPin, fromSave = true, poseOnly = true })
        end
        -- Fast path for dead corpses: avoid per-frame C++ FFI calls
        -- until the staggered pose/resurrection timer expires.
        if wasAlive == false and not restoreRagdoll and poseWait > dt then
            poseWait = poseWait - dt
            hitAge = hitAge + dt
            return
        end
        hitAge = hitAge + dt
        local alive = not types.Actor.isDead(self)
        if alive then
            ragdollPose = ''
            wallPin = nil
            restoreRagdoll, restoreDelay, poseWait, poseStableCount = false, 0, 0, 0
        else
            if settings.get('ragdollEnabled') and wasAlive then
                local velocity = deathVelocity()
                restoreRagdoll = false
                core.sendGlobalEvent('BrutalRagdollDeath', { actor = self, velocity = velocity })
            elseif settings.get('ragdollEnabled') and restoreRagdoll
                and types.Actor.isInActorsProcessingRange(self) then
                -- Distant placed corpses have not evaluated their death pose.
                -- Keep the restore pending until ordinary actor updates resume.
                restoreDelay = math.max(0, restoreDelay - dt)
                if restoreDelay == 0 then
                    restoreRagdoll = false
                    core.sendGlobalEvent('BrutalRagdollDeath', {
                        actor = self,
                        velocity = util.vector3(0, 0, 0),
                        savedPose = ragdollPose,
                        wallPin = wallPin,
                        fromSave = true,
                    })
                end
            end
            poseWait = math.max(0, poseWait - dt)
            if poseWait == 0 then
                capturePose()
                poseWait = (poseStableCount >= 2 and 4.0 or 1.0) + staggerOffset()
            end
        end
        wasAlive = alive
    end,
}}
