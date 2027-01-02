local settings=require('scripts.brutal_morrowind.settings')
local materialUtil=require('scripts.brutal_morrowind.material_util')
-- Observe the completed ordinary Combat path; never apply a second damage event.
local self = require('openmw.self')
local async = require('openmw.async')
local core = require('openmw.core')
local nearby = require('openmw.nearby')
local storage = require('openmw.storage')
local types = require('openmw.types')
local util = require('openmw.util')
local I = require('openmw.interfaces')

local ttkBridgeSection = storage.globalSection('BrutalMorrowindTTKBridge')
local ttkBridge = ttkBridgeSection and ttkBridgeSection:get('values') or nil
if ttkBridgeSection then
    ttkBridgeSection:subscribe(async:callback(function()
        ttkBridge = ttkBridgeSection:get('values')
    end))
end
local ttkActorName = nil
local function getTtkActorName(actor)
    if actor == self and ttkActorName then return ttkActorName end
    local name
    for _, fn in ipairs({ types.Player.record, types.NPC.record, types.Creature.record }) do
        local ok, rec = pcall(fn, actor)
        if ok and rec and rec.name and rec.name ~= '' then
            name = rec.name
            break
        end
    end
    name = name or tostring(actor.recordId or 'Unknown')
    if actor == self then ttkActorName = name end
    return name
end
local function reportTtkDamage(actor, kind, original, result)
    if not ttkBridge or not ttkBridge.debug then return end
    local player = types.Player.objectIsInstance(actor) and actor or nearby.players[1]
    if not player then return end
    player:sendEvent('TTK_Damage', {
        name = getTtkActorName(actor),
        kind = kind,
        original = original,
        result = result,
    })
end
local function applyTtkToAttack(attack, target)
    if not ttkBridge or not ttkBridge.active or not settings.get('enabled') then return end
    if not attack or not attack.damage or not target or not target:isValid() then return end
    local isPlayer = types.Player.objectIsInstance(target)
    local mult
    if isPlayer then
        mult = ttkBridge.playerMult or 3
    else
        local hp = types.Actor.stats.dynamic.health(target)
        if ttkBridge.bossHandling and hp and hp.base >= 1000 then
            mult = ttkBridge.bossMult or 3
        elseif types.NPC.objectIsInstance(target) then
            mult = ttkBridge.npcMult or 3
        else
            mult = ttkBridge.creatureMult or 3
        end
    end
    if type(mult) ~= 'number' or mult == 1 then return end
    if ttkBridge.health and type(attack.damage.health) == 'number' and attack.damage.health > 0 then
        local orig = attack.damage.health
        local scaled = orig * mult
        if ttkBridge.minDamage and scaled < 1 then scaled = 1 end
        attack.damage.health = scaled
        reportTtkDamage(target, 'health', orig, scaled)
    end
    if ttkBridge.fatigue and type(attack.damage.fatigue) == 'number' and attack.damage.fatigue > 0 then
        -- Keep ordinary/hand-to-hand fatigue scaling while exempting Brutal kicks,
        -- shield bashes, slides, and wall impacts so high multipliers don't turn them
        -- into instant knockouts.
        local exemptFatigue = attack.brutalKick == true or attack.brutalBash ~= nil
            or attack.brutalSlide == true or attack.brutalSuperKick == true
            or attack.sourceType == 'unspecified'
        if not exemptFatigue then
            local orig = attack.damage.fatigue
            local scaled = orig * mult
            attack.damage.fatigue = scaled
            reportTtkDamage(target, 'fatigue', orig, scaled)
        end
    end
end
local previous = I.Combat
local interface = require('openmw_aux.util').shallowCopy(previous)
local available, requestAvailability = false, true
local currentAttack, selectedArmor
local pendingLethalBlood = nil
local bloodRequests, sparkRequests = 0, 0
local bloodDecalData, restoreBloodDecals, bloodRestoreAttempts = '', false, 0
local bloodRestoreWait = 0
local bloodRestoreSerial, bloodRestoreRequest = 0, nil
local decapitation = require('scripts.brutal_morrowind.decapitation')
local decapSelected, restoreDecapitation = false, false
local torsoSelected, restoreBisection = false, false
local torsoPoseData = ''
local headCutPoseData, headCutPoseWait = '', 0
local torsoPoseWait = 0
local limbMask, confirmedLimbMask, limbPose, limbPoseWait, restoreLimbs = 0, 0, '', 0, false
local limbAssembly
local cutState, cutStateWait, confirmWait = nil, 0, 0
local corpseCutCooldown, corpseCutPending = 0, false
local lethalCutWait = 0
-- A selected cut is only a request. Only a cut the engine actually made is saved
-- and restored, so a corpse that stayed whole never splits later (on load, on
-- becoming active again or after its clothes change through looting).
local headDone, torsoDone, limbsDone = false, false, false
local function validLimbMask(mask)
    return type(mask)=='number' and mask>=1 and mask<=15 and mask==math.floor(mask)
end
local deadIdleWait, wasDeadIdle = 0, false
local function corpseStagger()
    local id = tostring(self.id or '')
    local h = 0
    for i = 1, #id do h = (h * 31 + id:byte(i)) % 19 end
    return h * 0.05
end
local function confirmCuts()
    if type(types.Actor.isHeadSevered)=='function' and types.Actor.isHeadSevered(self) == true then
        headDone = true
        decapSelected = true
    end
    if type(types.Actor.isTorsoSevered)=='function' and types.Actor.isTorsoSevered(self) == true then
        torsoDone = true
        torsoSelected = true
    end
    if type(types.Actor.getSeveredLimbsMask)=='function' then
        local native = types.Actor.getSeveredLimbsMask(self) or 0
        if validLimbMask(native) then
            confirmedLimbMask = native
            if limbMask == 0 then limbMask = native end
            limbsDone = (native == limbMask)
        end
    end
end
local function cutMask()
    return confirmedLimbMask + (headDone and 16 or 0) + (torsoDone and 32 or 0)
end
local function validCutState(data)
    return type(data)=='string' and #data>=11 and #data<=16384 and data:sub(1,4)=='CUT1'
        and data:byte(11)==cutMask()
end
local function captureCuts()
    if cutState and not validCutState(cutState) then cutState = nil end
    if cutMask()==0 or type(types.Actor.getCutState)~='function' then return end
    local pose = types.Actor.getCutState(self)
    if validCutState(pose) then cutState = pose end
end
local limbSelections, legRoll = 0, nil
local bisectionEligible, bisectionSelections = 0, 0
local decapEligible, decapSelections, decapRoll, decapAttackId = 0, 0, nil, nil
local corpseEligible, corpseSelections = 0, 0
-- Dark Messiah life_tohurt: a blow removing this share of maximum health staggers
-- the whole body. Every smaller damaging hit keeps the native small flinch.
local HEAVY_HIT_FRACTION = 0.1
local rangedDamageMultiplier = { head = 2, body = 1, limb = 0.65 }
local hasStagger, stagger = pcall(function() return types.Actor.stagger end)
local heavyStaggers = 0

local function requestDecapitation(velocity, cutDirection, fromSave, corpseCut)
    if not settings.get('dismemberment') then return end
    core.sendGlobalEvent('BrutalDecapitationDeath', {actor = self, velocity = velocity,
        cutDirection = cutDirection or util.vector3(0, 0, 0), fromSave=fromSave==true,
        corpseCut = corpseCut == true, headCutPoseData = fromSave and headCutPoseData or nil})
end
local function requestBisection(velocity, cutDirection, savedPose, fromSave, corpseCut)
    if not settings.get('dismemberment') then return end
    core.sendGlobalEvent('BrutalBisectionDeath', {actor=self, velocity=velocity,
        cutDirection=cutDirection or util.vector3(0, 0, 0), savedPose=savedPose or '', fromSave=fromSave==true,
        corpseCut = corpseCut == true})
end
local function captureLimbs()
    if confirmedLimbMask == 0 or type(types.Actor.getLimbSeveringPoseData) ~= 'function' then return end
    local pose, assembly = types.Actor.getLimbSeveringPoseData(self)
    if #pose > 0 and #pose <= 2048 then
        limbPose = pose
        limbAssembly = assembly and #assembly > 0 and assembly or nil
    end
end
local function requestLimbs(mask, cutDirection, savedPose, fromSave, corpseCut)
    if not settings.get('dismemberment') then return end
    core.sendGlobalEvent('BrutalLimbSeveringDeath', {actor=self, mask=mask,
        velocity=util.vector3(0,0,0), cutDirection=cutDirection or util.vector3(0,0,0),
        savedPose=savedPose or '', assembly=fromSave and limbAssembly or nil,
        fromSave=fromSave==true, corpseCut=corpseCut==true})
end

local function direction(attack)
    if attack and attack.attacker and attack.attacker:isValid() then
        local delta = self.position - attack.attacker.position
        if delta:length() > 0.01 then return delta:normalize() end
    end
    return util.vector3(0, 1, 0)
end

local metal = materialUtil.isMetalItem
local function weaponClash(attack)
    return materialUtil.isMetalWeaponClash(attack.weapon, attack.brutalGuardWeapon, attack.brutalGuardTexture)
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

local function isRedBloodActor(actor)
    return actorBloodType(actor) == 0
end

local function burst(kind, position, attack)
    if kind=='blood' and not (settings.get('bloodEffects') or settings.get('bloodDecals'))
        or kind=='sparks' and not settings.get('sparkEffects') then return end
    if not available or not position then return end
    local projectileNormal = attack and attack.brutalContactNormal
    local weaponBlock = kind == 'sparks' and attack and attack.brutalGuardPoint ~= nil
    local exact = weaponBlock or (attack and attack.brutalContactExact == true)
    local outward = direction(attack)
    if kind == 'sparks' then
        -- Reflect metal fragments toward the incoming blade, clear of the shield
        -- (and clear of the first-person camera when an unblocked blow hits player armor).
        outward = -outward
        if not exact then
            if types.Player.objectIsInstance(self) and not (attack and attack.brutalBlocked) then
                position = position + outward * 18 - util.vector3(0, 0, 14)
            else
                position = position + outward * 8
            end
        end
    else
        -- Spray back out of the wound toward the attacker, where the view can see
        -- it; drops thrown away from the camera are hidden behind the body.
        outward = projectileNormal or (-outward + util.vector3(0, 0, 0.6)):normalize()
    end
    local meleeBlockSparks = kind == 'sparks' and attack and attack.brutalBlocked and not projectileNormal
    local blockSparkKind = kind == 'sparks' and attack and attack.brutalBlocked
        and (weaponBlock and 'weapon_block' or 'shield_block') or nil
    core.sendGlobalEvent('BrutalImpact', {
        actor = self, kind = kind, position = position, direction = outward,
        woundKind = blockSparkKind or (projectileNormal and 'projectile' or (attack and attack.brutalAttackType or '')),
        woundPart = attack and attack.brutalContactPart or nil,
        bloodType = kind == 'blood' and actorBloodType(self) or nil,
        attachment = kind == 'sparks' and attack and attack.brutalBlocked
            and (weaponBlock and 'weapon' or 'shield') or nil,
        contactExact = exact or false,
        power = not projectileNormal and attack and attack.brutalPowered or false,
        -- Give both weapon parries and shield blocks full, vivid fiery sparks.
        intensity = meleeBlockSparks and (weaponBlock and 2.4 or 2.2)
            or (projectileNormal and 0.85)
            or (types.Player.objectIsInstance(self) and 1.1)
            or (kind == 'blood' and 2 or 1.4),
    })
    if kind == 'blood' then bloodRequests = bloodRequests + 1 else sparkRequests = sparkRequests + 1 end
end

interface.pickRandomArmor = function(actor)
    local item = previous.pickRandomArmor(actor)
    if currentAttack then selectedArmor = item end
    return item
end

local function flushPendingLethalBlood()
    local pending = pendingLethalBlood
    if not pending then return end
    pendingLethalBlood = nil
    if not settings.get('enabled') or not settings.get('bloodEffects') then
        if available and settings.get('enabled') and settings.get('bloodDecals') and isRedBloodActor(self)
            and not types.Player.objectIsInstance(self) and not (pending.attack and pending.attack.brutalContactNormal) then
            burst('blood', pending.position, pending.attack)
        end
        return previous.spawnBloodEffect(pending.position)
    end
    if not types.Player.objectIsInstance(self) and not (pending.attack and pending.attack.brutalContactNormal) then
        burst('blood', pending.position, pending.attack)
    end
end

interface.spawnBloodEffect = function(position)
    flushPendingLethalBlood()
    -- If Brutal blood effects are manually turned off, fall back to vanilla Morrowind blood
    -- while keeping independent red wound decals when enabled.
    if not settings.get('enabled') or not settings.get('bloodEffects') then
        if available and settings.get('enabled') and settings.get('bloodDecals') and isRedBloodActor(self)
            and not types.Player.objectIsInstance(self) and not (currentAttack and currentAttack.brutalContactNormal) then
            burst('blood', position, currentAttack)
        end
        return previous.spawnBloodEffect(position)
    end
    if not available then return previous.spawnBloodEffect(position) end
    -- Defer the ordinary hit blood burst on a potentially dismembering lethal player
    -- melee blow so a successful sever replaces it cleanly with the cut blood fountain.
    local dmg = currentAttack and currentAttack.damage and currentAttack.damage.health or 0
    local curHp = types.Actor.stats.dynamic.health(self).current
    if isRedBloodActor(self) and settings.get('dismemberment')
        and types.Actor.getBrutalOption('dismemberment')
        and not types.Player.objectIsInstance(self)
        and currentAttack and currentAttack.sourceType == 'melee'
        and currentAttack.successful and not currentAttack.brutalBlocked
        and currentAttack.attacker and currentAttack.attacker:isValid()
        and types.Player.objectIsInstance(currentAttack.attacker)
        and dmg > 0 and curHp > 0 and dmg >= curHp then
        pendingLethalBlood = { position = position, attack = currentAttack, ticks = 0 }
        return
    end
    -- Route every bloodType (0 red flesh, 1 skeleton bone/dust, 2 Dwemer sparks,
    -- 3+ custom blood) through the native multi-layer renderer; never spawn vanilla clouds.
    if not types.Player.objectIsInstance(self) and not (currentAttack and currentAttack.brutalContactNormal) then
        burst('blood', position, currentAttack)
    end
    -- Keep the stock first-person choice: world blood belongs on the opponent,
    -- while the normal damage vignette communicates wounds to the player.
end

local function weaponSkillDamageMultiplier(skill)
    skill = math.max(0, math.min(100, skill))
    if skill <= 50 then
        local t = skill / 50
        return 0.30 + 0.30 * t + 0.40 * t * t
    end
    local t = (skill - 50) / 50
    return 1 + 0.20 * (2 * t - t * t)
end

interface.adjustDamageForDifficulty = function(attack, defendant)
    local target = defendant or self
    local hadHealthDamage = attack.damage and (attack.damage.health or 0) > 0
    previous.adjustDamageForDifficulty(attack, target)
    local multiplier = rangedDamageMultiplier[attack.brutalRangedZone]
    if attack.brutalWeaponDamageSkill then
        multiplier = (multiplier or 1) * weaponSkillDamageMultiplier(attack.brutalWeaponDamageSkill)
    end
    if attack.damage and attack.damage.health then
        local diffMult = (type(attack.brutalDifficultyMultiplier) == 'number' and attack.brutalDifficultyMultiplier > 0)
            and attack.brutalDifficultyMultiplier or 1
        if multiplier then
            attack.damage.health = attack.damage.health * multiplier
            -- Preserve Morrowind's 1.0 HP pre-difficulty minimum after armor so
            -- low weapon skill or limb scaling never crushes a connecting hit below 1 HP
            -- while still honoring difficulty scaling.
            if hadHealthDamage and attack.damage.health > 0 and attack.damage.health < diffMult
                and not attack.brutalWeak and not attack.brutalBlocked then
                attack.damage.health = diffMult
            end
        end
        if settings.get('enabled') then
            attack.brutalPreDifficultyDamage = attack.damage.health / diffMult
        end
    end
    applyTtkToAttack(attack, target)
    -- Apply lethal damage after armor and difficulty so the normal hit owns the
    -- kill, including attribution, ragdoll, and the equipment drop.
    local ground = attack.brutalGroundFinisher and settings.get('groundFinisherEnabled')
    local powered = attack.brutalPowered and not attack.brutalPoweredResisted
        and settings.get('finisherEnabled') and settings.get('adrenalineEnabled')
    local ranged = powered and attack.sourceType == 'ranged'
    if (ranged or ((ground or powered) and attack.sourceType == 'melee'))
        and attack.successful and not attack.brutalBlocked and attack.attacker and attack.attacker:isValid()
        and types.Player.objectIsInstance(attack.attacker)
        and not types.Player.objectIsInstance(target)
        and not types.Actor.isDead(target) and attack.damage and (ground or ranged or (attack.damage.health or 0)>0) then
        attack.damage.health=math.max(attack.damage.health or 0,types.Actor.stats.dynamic.health(target).current)
    end
    if attack.brutalWristContact and settings.get('dismemberment') and not ground
        and not attack.brutalWeak and not attack.brutalShieldRush and not attack.brutalBash
        and not attack.brutalKick then
        local key = attack.brutalCharged and 'normalDismembermentChance' or 'fastAttackDismembermentChance'
        local poweredFinisher = attack.brutalPowered and not attack.brutalPoweredResisted
            and settings.get('finisherEnabled') and settings.get('adrenalineEnabled')
        attack.brutalWristChance = poweredFinisher and 100 or settings.get(key)
    end
end

local function reportDamagingHit(attack, receipt)
    local attacker = attack.attacker
    if not attacker or not attacker:isValid() then return end
    if attack.brutalGroundFinisher then return end
    local damage = math.min(receipt.actualHealthDamage, math.max(0, receipt.healthBefore))
    attacker:sendEvent('BrutalDamagingHit', {
        target = self, weapon = attack.weapon, sourceType = attack.sourceType,
        successful = attack.successful, healthDamage = damage,
        targetMaxHealth = receipt.maximumHealth,
        targetWasAlive = receipt.aliveBefore, powered = attack.brutalPowered or false,
        attackId = attack.brutalAttackId,
        strokeId = receipt.strokeId or attack.brutalStrokeId,
        strength = attack.strength,
        fast = attack.brutalFast == true,
        charged = attack.brutalCharged == true,
        rush = attack.brutalRushStrike == true,
        slide = attack.brutalSlideAttack == true,
        fall = attack.brutalFallStrike == true,
        headHit = attack.brutalHeadHit == true or attack.brutalRangedZone == 'head',
    })
end

interface.onHit = function(attack)
    local aliveBefore = not types.Actor.isDead(self)
    -- Physical contact can leave a mark even if resistance absorbs all damage.
    if aliveBefore and attack.successful and attack.brutalContactNormal and not attack.brutalBlocked then
        burst('blood', attack.hitPos, attack)
    end
    local outerAttack, outerArmor = currentAttack, selectedArmor
    currentAttack, selectedArmor = attack, nil
    previous.onHit(attack)
    local hitArmor = selectedArmor
    currentAttack, selectedArmor = outerAttack, outerArmor
    local healthDamage = (attack.damage or {}).health or 0
    if aliveBefore and attack.successful and attack.sourceType == 'ranged' and attack.brutalBlocked then
        -- An arrow, bolt or thrown weapon met the held guard.
        local guard = types.Actor.getEquipment(self, types.Actor.EQUIPMENT_SLOT.CarriedLeft)
        if not (guard and types.Armor.objectIsInstance(guard)) then
            guard = types.Actor.getEquipment(self, types.Actor.EQUIPMENT_SLOT.CarriedRight)
        end
        if metal(guard) then burst('sparks', attack.hitPos, attack) end
    end
    -- A clinch starts at a body hit. Only the paired pose can locate its blade contact.
    if aliveBefore and attack.successful and attack.sourceType == 'melee' and not attack.brutalClinch
        and (attack.weapon or attack.brutalBlocked) then
        if attack.brutalBlocked and attack.brutalGuardWeapon then
            if weaponClash(attack) then burst('sparks', attack.brutalGuardPoint, attack) end
        elseif attack.brutalBlocked then
            local shield = types.Actor.getEquipment(self, types.Actor.EQUIPMENT_SLOT.CarriedLeft)
            if metal(shield) then burst('sparks', attack.hitPos, attack) end
        elseif healthDamage > 0 and metal(hitArmor) then
            burst('sparks', attack.hitPos, attack)
        end
        if healthDamage > 0 and not attack.brutalBlocked and attack.weapon and attack.attacker
            and attack.attacker:isValid() and settings.get('weaponBlood') then
            core.sendGlobalEvent('BrutalWeaponBlood', {
                attacker = attack.attacker, victim = self, weapon = attack.weapon,
                position = attack.hitPos or (self.position + util.vector3(0, 0, 80)),
                kind = attack.brutalAttackType or '',
                power = attack.brutalPowered or false,
            })
        end
        if settings.get('finisherEnabled') and settings.get('adrenalineEnabled') and attack.brutalPowered
            and not attack.brutalPoweredResisted and healthDamage > 0 and not types.Actor.isDead(self) then
            -- This is a physical recoil on the existing actor, not extra damage.
            if not attack.brutalWristChance then
                types.Actor.addExternalVelocity(self, direction(attack) * 420 + util.vector3(0, 0, 70))
            end
        end
    end
    -- The player's shield met the blow inside the parry window.
    if attack.brutalPerfectBlock and aliveBefore and types.Player.objectIsInstance(self) then
        self:sendEvent('BrutalPerfectShieldBlock', {attackId = attack.brutalAttackId, attacker = attack.attacker})
    end
end
interface.brutalFeedbackStats = function()
    return {available = available, bloodRequests = bloodRequests, sparkRequests = sparkRequests,
        decapEligible = decapEligible, decapSelected = decapSelections, decapRoll = decapRoll,
        decapAttackId = decapAttackId, headSevered = decapSelected, heavyStaggers = heavyStaggers,
        bisectionEligible = bisectionEligible, bisectionSelected = bisectionSelections, torsoSevered = torsoSelected,
        limbsMask=confirmedLimbMask ~= 0 and confirmedLimbMask or limbMask, limbSelections=limbSelections, legRoll=legRoll,
        corpseEligible = corpseEligible, corpseSelections = corpseSelections}
end
return {
    interfaceName = 'Combat', interface = interface,
    eventHandlers = {
        BrutalCutSnapshotRejected = function(rejected)
            -- Ignore late replies if a fresh native snapshot is already available.
            if cutState == rejected.snapshot then cutState = nil end
        end,
        BrutalBloodDecalsStored = function(data)
            if not data.restored or type(data.data) ~= 'string' then return end
            if bloodRestoreRequest and data.requestId == bloodRestoreRequest then
                bloodDecalData, restoreBloodDecals, bloodRestoreRequest, bloodRestoreAttempts = data.data, false, nil, 0
            elseif restoreBloodDecals then
                -- A projectile can mark the new animation before the saved wounds have been restored.
                bloodDecalData = types.Actor._mergeBloodDecalData(bloodDecalData, data.data)
            else
                bloodDecalData = data.data
            end
        end,
        BrutalFeedbackAvailable = function(data) available = data.available == true end,
        BrutalHitApplied = function(data)
            local damage = data.actualHealthDamage or 0
            local attack = data.attack
            -- Evaluate Dark Messiah heavy stagger against post-armor, pre-difficulty
            -- health damage so moving the difficulty slider never introduces binary
            -- stagger cliffs on Hard or fast-tap stunlocks on Easy.
            local staggerDamage = (settings.get('enabled') and attack and type(attack.brutalPreDifficultyDamage) == 'number')
                and attack.brutalPreDifficultyDamage or damage
            if data.allowHitReaction ~= false and not (attack and attack.brutalWeak) and settings.get('npcStagger') and hasStagger and stagger and damage > 0 and not data.deadAfter
                and not types.Player.objectIsInstance(self)
                and staggerDamage >= HEAVY_HIT_FRACTION * types.Actor.stats.dynamic.health(self).base then
                local charged = attack and attack.sourceType == 'melee' and attack.brutalCharged
                    and not attack.brutalKick and not attack.brutalBash
                    and attack.attacker and attack.attacker:isValid()
                    and types.Player.objectIsInstance(attack.attacker)
                if stagger(self, data.lightMeleeReaction == true, charged == true) then heavyStaggers = heavyStaggers + 1 end
            end
            if not attack or (damage <= 0 and not data.wristsSevered) then
                flushPendingLethalBlood()
                return
            end
            attack.damage = {health = damage}
            reportDamagingHit(attack, data)
            if attack.sourceType == 'ranged' then
                flushPendingLethalBlood()
                if data.aliveBefore and data.deadAfter and attack.brutalPowered and attack.brutalPoweredResisted
                    and attack.successful and not attack.brutalBlocked
                    and attack.attacker and attack.attacker:isValid() then
                    attack.attacker:sendEvent('BrutalFinisherConfirmed', {
                        target=self, weapon=attack.weapon, sourceType=attack.sourceType,
                        successful=true, targetWasAlive=true, deadAfter=true,
                        wristsSevered=false, powered=true, resisted=true,
                        healthDamage=data.actualHealthDamage, attackId=data.attackId,
                    })
                end
                return
            end
            -- Notify from this native damage action, never from a delayed sample
            -- that could accidentally attribute a later death to this attack.
            if data.aliveBefore and (data.deadAfter or data.wristsSevered) and attack.brutalPowered
                and attack.successful and not attack.brutalBlocked
                and attack.attacker and attack.attacker:isValid() then
                attack.attacker:sendEvent('BrutalFinisherConfirmed', {
                    target=self, weapon=attack.weapon, sourceType=attack.sourceType,
                    successful=true, targetWasAlive=true, deadAfter=data.deadAfter == true,
                    wristsSevered=data.wristsSevered == true, powered=true,
                    resisted=attack.brutalPoweredResisted == true,
                    healthDamage=data.actualHealthDamage, attackId=data.attackId,
                })
            end
            local canDismember
            if type(types.Actor.canBrutalDismember) == 'function' then
                canDismember = types.Actor.canBrutalDismember(self) == true
            else
                canDismember = types.NPC.objectIsInstance(self)
            end
            local armEligible, selectedLimb = decapitation.considerArm(attack,
                data.aliveBefore == true, data.deadAfter == true,
                canDismember, types.Player.objectIsInstance(self))
            local legEligible, selectedLeg, draw = decapitation.considerLegs(attack,
                data.aliveBefore == true, data.deadAfter == true,
                canDismember, types.Player.objectIsInstance(self))
            if armEligible or legEligible then
                local chosen = armEligible and selectedLimb or selectedLeg
                if chosen ~= 0 and limbMask==0 and not decapSelected and not torsoSelected then
                    pendingLethalBlood = nil
                    lethalCutWait = .25
                    limbMask = chosen
                    limbSelections, legRoll = limbSelections+1, draw
                    requestLimbs(limbMask, attack.brutalImpactDirection or attack.brutalAimDirection or direction(attack))
                else
                    flushPendingLethalBlood()
                end
                return
            end
            local waistEligible, waistSelected = decapitation.considerBisection(attack,
                data.aliveBefore == true, data.deadAfter == true,
                canDismember, types.Player.objectIsInstance(self))
            if waistEligible then
                bisectionEligible = bisectionEligible + 1
                if waistSelected and not decapSelected and not torsoSelected and limbMask==0 then
                    pendingLethalBlood = nil
                    lethalCutWait = .25
                    torsoSelected, bisectionSelections = true, bisectionSelections + 1
                    local forceDirection = attack.brutalImpactDirection or attack.brutalAimDirection or direction(attack)
                    requestBisection(forceDirection * (250 * 1.84265547703229), forceDirection)
                else
                    flushPendingLethalBlood()
                end
                return
            end
            local eligible, selected, draw = decapitation.consider(attack,
                data.aliveBefore == true, data.deadAfter == true,
                canDismember, types.Player.objectIsInstance(self))
            if not eligible then
                flushPendingLethalBlood()
                return
            end
            decapEligible, decapRoll, decapAttackId = decapEligible + 1, draw, data.attackId
            if selected and limbMask==0 and not torsoSelected then
                pendingLethalBlood = nil
                lethalCutWait = .25
                decapSelected, decapSelections = true, decapSelections + 1
                local outward = direction(attack)
                local planar = util.vector3(outward.x, outward.y, 0)
                if planar:length() > 0.01 then planar = planar:normalize() end
                local forceDirection = attack.brutalImpactDirection or attack.brutalAimDirection or outward
                local initialVelocity = attack.brutalImpactDirection
                    and forceDirection * (250 * 1.84265547703229)
                    or planar * 600 + util.vector3(0, 0, 120)
                requestDecapitation(initialVelocity, forceDirection)
            else
                flushPendingLethalBlood()
            end
        end,
        BrutalCorpseMeleeHit = function(data)
            if not types.Actor.isDead(self) or types.Player.objectIsInstance(self) then return end
            if corpseCutCooldown > 0 then return end
            confirmCuts()
            local canDismember
            if type(types.Actor.canBrutalDismember) == 'function' then
                canDismember = types.Actor.canBrutalDismember(self) == true
            else
                canDismember = types.NPC.objectIsInstance(self)
            end
            local ok, selected, cutKind, limbBit = decapitation.considerCorpse(data, canDismember, false, {
                headSevered = headDone,
                torsoSevered = torsoDone,
                limbsMask = confirmedLimbMask,
            })
            if not ok then return end
            corpseEligible = corpseEligible + 1
            if not selected then return end
            corpseSelections = corpseSelections + 1
            corpseCutCooldown = 0.25
            corpseCutPending = true
            local forceDirection = data.direction or direction(data)
            if cutKind == 'head' then
                decapSelected, decapSelections = true, decapSelections + 1
                requestDecapitation(util.vector3(0, 0, 0), forceDirection, false, true)
            elseif cutKind == 'waist' then
                torsoSelected, bisectionSelections = true, bisectionSelections + 1
                requestBisection(util.vector3(0, 0, 0), forceDirection, '', false, true)
            elseif cutKind == 'limb' and limbBit ~= 0 then
                local newMask = confirmedLimbMask + limbBit
                if validLimbMask(newMask) then
                    limbMask, limbsDone = newMask, false
                    limbSelections = limbSelections + 1
                    requestLimbs(limbMask, forceDirection, '', false, true)
                end
            end
        end,
    },
    engineHandlers = {
        onUpdate = function(dt)
            if not dt or dt <= 0 then return end
            local dismemberEnabled = settings.get('dismemberment')
            local wantDismemberRestore = dismemberEnabled
                and (restoreLimbs or restoreDecapitation or restoreBisection)
            local wantBloodRestore = settings.get('bloodDecals') and restoreBloodDecals
            local hasActiveCuts = dismemberEnabled
                and (cutMask() ~= 0 or headDone or decapSelected or torsoSelected or limbMask ~= 0)
            if wasDeadIdle and not pendingLethalBlood and not corpseCutPending and corpseCutCooldown == 0
                and not wantBloodRestore and not wantDismemberRestore and not hasActiveCuts
                and deadIdleWait > dt then
                deadIdleWait = deadIdleWait - dt
                return
            end
            if pendingLethalBlood then
                pendingLethalBlood.ticks = (pendingLethalBlood.ticks or 0) + 1
                if pendingLethalBlood.ticks >= 2 then flushPendingLethalBlood() end
            end
            if corpseCutCooldown > 0 then corpseCutCooldown = math.max(0, corpseCutCooldown - dt) end
            local dead = types.Actor.isDead(self)
            wasDeadIdle = dead
            if not dead then
                corpseCutPending = false
                lethalCutWait = 0
                deadIdleWait = 0
                if not pendingLethalBlood and corpseCutCooldown == 0 and not wantBloodRestore
                    and not requestAvailability and not cutState and not decapSelected and not torsoSelected
                    and limbMask == 0 and confirmedLimbMask == 0 and not wantDismemberRestore then
                    return
                end
            elseif not pendingLethalBlood and not corpseCutPending and corpseCutCooldown == 0
                and not wantBloodRestore and not wantDismemberRestore and not hasActiveCuts then
                deadIdleWait = 1.5 + corpseStagger()
            end
            -- A lethal request can fail too. Stop polling every frame after the
            -- normal confirmation window without delaying subsequent corpse hits.
            local waitExpired = lethalCutWait > 0 and lethalCutWait <= dt
            lethalCutWait = math.max(0, lethalCutWait - dt)
            if (corpseCutPending or waitExpired) and corpseCutCooldown == 0 then
                corpseCutPending = false
                confirmCuts()
                if not headDone then decapSelected = false end
                if not torsoDone then torsoSelected = false end
                if limbMask ~= confirmedLimbMask then
                    limbMask = confirmedLimbMask
                    limbsDone = confirmedLimbMask ~= 0
                end
            end
            local cutPending = (decapSelected and not headDone) or (torsoSelected and not torsoDone)
                or (limbMask ~= confirmedLimbMask) or wantDismemberRestore
            if dead then
                if cutPending or corpseCutCooldown > 0 then
                    confirmCuts()
                else
                    confirmWait = (confirmWait or 0) - dt
                    if confirmWait <= 0 then
                        confirmCuts()
                        confirmWait = 1.0
                    end
                end
            end
            if cutState and not dead then cutState = nil end
            if (restoreLimbs or restoreDecapitation or restoreBisection) and validCutState(cutState)
                and settings.get('dismemberment') and dead then
                restoreLimbs, restoreDecapitation, restoreBisection = false, false, false
                core.sendGlobalEvent('BrutalRestoreCuts', {actor=self, cutState=cutState, fromSave=true,
                    head=headDone, waist=torsoDone, limbs=confirmedLimbMask,
                    headCutPoseData=headCutPoseData, torsoPose=torsoPoseData,
                    limbSavedPose=limbPose, limbAssembly=limbAssembly,
                    velocity=util.vector3(0,0,0)})
            end
            if cutMask() ~= 0 then
                cutStateWait = math.max(0, cutStateWait - dt)
                if cutStateWait == 0 or (cutState and not validCutState(cutState)) then
                    local previous = cutState
                    captureCuts()
                    -- Identical snapshots are common once all fragments have settled.
                    -- onSave always takes a fresh snapshot, irrespective of this delay.
                    cutStateWait = cutState and cutState == previous and 1 or .25
                end
            end
            if not cutState and headDone then
                headCutPoseWait = math.max(0, headCutPoseWait - dt)
                if headCutPoseWait == 0 and type(types.Actor.getHeadCutPoseData) == 'function' then
                    local pose = types.Actor.getHeadCutPoseData(self)
                    if #pose == 68 then headCutPoseData = pose end
                    headCutPoseWait = .25
                end
            end
            if wantBloodRestore then
                bloodRestoreWait = math.max(0, bloodRestoreWait - dt)
                if bloodRestoreWait == 0 then
                    if bloodRestoreAttempts >= 5 then
                        restoreBloodDecals, bloodRestoreRequest, bloodRestoreAttempts = false, nil, 0
                    else
                        bloodRestoreAttempts = bloodRestoreAttempts + 1
                        bloodRestoreSerial = bloodRestoreSerial + 1
                        bloodRestoreRequest = bloodRestoreSerial
                        core.sendGlobalEvent('BrutalRestoreBloodDecals', {actor=self, data=bloodDecalData,
                            requestId=bloodRestoreRequest})
                        bloodRestoreWait = 1
                    end
                end
            end
            if torsoSelected and not dead then
                torsoSelected, restoreBisection, torsoDone = false, false, false
                torsoPoseData = ''
            end
            if (limbMask~=0 or confirmedLimbMask~=0) and not dead then
                limbMask, confirmedLimbMask, limbPose, restoreLimbs, limbsDone = 0, 0, '', false, false
                limbAssembly = nil
            end
            if not cutState and confirmedLimbMask ~= 0 then
                limbPoseWait = math.max(0, limbPoseWait - dt)
                if limbPoseWait == 0 then
                    captureLimbs()
                    limbPoseWait = .25
                end
            end
            if restoreLimbs and settings.get('dismemberment') then
                restoreLimbs=false
                if confirmedLimbMask~=0 then requestLimbs(confirmedLimbMask,nil,limbPose,true) end
            end
            torsoPoseWait = math.max(0, torsoPoseWait-dt)
            if not cutState and torsoSelected and torsoPoseWait==0 and type(types.Actor.getTorsoSeveredPoseData)=='function' then
                -- Keep the last active snapshot when the scene/physics unloads
                -- before a later save. Settled fragments need no active bodies.
                local pose=types.Actor.getTorsoSeveredPoseData(self)
                if #pose==60 then torsoPoseData=pose end
                torsoPoseWait=.25
            end
            if restoreBisection and settings.get('dismemberment') then
                restoreBisection = false
                if torsoSelected then requestBisection(util.vector3(0, 0, 0), nil, torsoPoseData,true) end
            end
            if decapSelected and not dead then
                decapSelected, restoreDecapitation, headDone = false, false, false
            end
            if restoreDecapitation and settings.get('dismemberment') then
                restoreDecapitation = false
                if decapSelected then requestDecapitation(util.vector3(0, 0, 0),nil,true) end
            end
            if requestAvailability then
                requestAvailability = false
                core.sendGlobalEvent('BrutalFeedbackQuery', {actor = self})
            end
        end,
        onSave = function()
            confirmCuts()
            -- Native/scripted cuts share the same persisted corpse state.
            -- The chosen policy flag also survives while an actor is inactive.
            local nativeCut = type(types.Actor.isHeadSevered) == 'function' and types.Actor.isHeadSevered(self)
            local nativeTorso = type(types.Actor.isTorsoSevered) == 'function' and types.Actor.isTorsoSevered(self)
            local nativeLimbs = type(types.Actor.getSeveredLimbsMask)=='function'
                and types.Actor.getSeveredLimbsMask(self) or 0
            if validLimbMask(nativeLimbs) then limbMask, confirmedLimbMask, limbsDone = nativeLimbs, nativeLimbs, true end
            captureCuts()
            if not cutState then captureLimbs() end
            if not cutState and nativeTorso and type(types.Actor.getTorsoSeveredPoseData) == 'function' then
                local pose = types.Actor.getTorsoSeveredPoseData(self)
                if #pose == 60 then torsoPoseData = pose end
            end
            if not cutState and nativeCut and type(types.Actor.getHeadCutPoseData)=='function' then
                local pose = types.Actor.getHeadCutPoseData(self)
                if #pose == 68 then headCutPoseData = pose end
            end
            return {headSevered = (decapSelected and headDone) or nativeCut == true,
                cutState = cutState, headCutPoseData = not cutState and headCutPoseData or nil,
                torsoSevered = (torsoSelected and torsoDone) or nativeTorso == true,
                torsoPoseData = not cutState and torsoPoseData or nil, bloodDecals = bloodDecalData,
                bloodRestoreSerial = bloodRestoreSerial,
                limbsMask = confirmedLimbMask, limbPoseData = not cutState and limbPose or nil,
                limbAssembly = not cutState and limbAssembly or nil}
        end,
        onLoad = function(data)
            bloodDecalData = data and type(data.bloodDecals) == 'string' and data.bloodDecals or ''
            -- Validate saved decals even if this actor is currently invisible or decals are disabled.
            if bloodDecalData ~= '' then bloodDecalData = types.Actor._mergeBloodDecalData(bloodDecalData, '') end
            restoreBloodDecals, bloodRestoreWait, bloodRestoreAttempts = bloodDecalData ~= '', 0, 0
            local savedBloodSerial = data and type(data.bloodRestoreSerial) == 'number'
                and data.bloodRestoreSerial == data.bloodRestoreSerial and data.bloodRestoreSerial or 0
            bloodRestoreSerial, bloodRestoreRequest = savedBloodSerial, nil
            available, requestAvailability = false, true
            decapSelected = data and data.headSevered == true or false
            headCutPoseData = data and type(data.headCutPoseData)=='string' and #data.headCutPoseData==68
                and data.headCutPoseData or ''
            headCutPoseWait = 0
            torsoSelected = data and data.torsoSevered == true or false
            torsoPoseData = data and type(data.torsoPoseData) == 'string' and data.torsoPoseData or ''
            if #torsoPoseData ~= 60 then torsoPoseData = '' end
            torsoPoseWait = 0
            limbMask = data and validLimbMask(data.limbsMask) and data.limbsMask or 0
            confirmedLimbMask = limbMask
            limbPose = data and type(data.limbPoseData)=='string' and data.limbPoseData or ''
            if #limbPose>2048 then limbPose='' end
            limbAssembly = data and type(data.limbAssembly)=='string' and #data.limbAssembly<=2048 and data.limbAssembly or nil
            limbPoseWait, limbSelections, legRoll = 0, 0, nil
            corpseEligible, corpseSelections, corpseCutCooldown, corpseCutPending = 0, 0, 0, false
            restoreLimbs = confirmedLimbMask~=0
            restoreDecapitation = decapSelected
            restoreBisection = torsoSelected
            headDone, torsoDone, limbsDone = decapSelected, torsoSelected, confirmedLimbMask~=0
            cutState = data and validCutState(data.cutState) and data.cutState or nil
            cutStateWait, confirmWait, lethalCutWait = 0, 0, 0
            pendingLethalBlood = nil
            deadIdleWait, wasDeadIdle = 0, false
        end,
        onActive = function()
            confirmCuts()
            restoreLimbs = confirmedLimbMask~=0
            restoreDecapitation = decapSelected and headDone
            restoreBisection = torsoSelected and torsoDone
            restoreBloodDecals, bloodRestoreWait, bloodRestoreAttempts = bloodDecalData ~= '', 0, 0
            bloodRestoreRequest = nil
            deadIdleWait = 0
        end,
    },
}
