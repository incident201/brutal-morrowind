-- One draw per confirmed lethal hit. No redraws during scene retries.
local types = require('openmw.types')
local settings = require('scripts.brutal_morrowind.settings')
local roll = math.random
-- math.random() is in [0, 1), so every qualifying lethal adrenaline hit cuts.
local CHANCE = 1.0
-- Slash to the neck/head gets a higher chance on ordinary (non-adrenaline) lethal blows.
local HEAD_CHANCE_MULT = 1.5
local M = {}
local MELEE = {}
for _, name in ipairs({'ShortBladeOneHand', 'LongBladeOneHand', 'LongBladeTwoHand', 'BluntOneHand', 'BluntTwoClose',
    'BluntTwoWide', 'SpearTwoWide', 'AxeOneHand', 'AxeTwoHand'}) do MELEE[types.Weapon.TYPE[name]] = true end
local function isPoweredFinisher(attack)
    return attack.brutalPowered == true and attack.brutalPoweredResisted ~= true
        and settings.get('finisherEnabled') == true
end
local function isWerewolfAttack(attack)
    return attack and not attack.weapon
        and attack.attacker and attack.attacker:isValid()
        and types.Player.objectIsInstance(attack.attacker)
        and types.NPC.isWerewolf(attack.attacker)
end
local function cutChance(attack, headBonus)
    if isPoweredFinisher(attack) then return CHANCE end
    local key = attack.brutalCharged == true and 'normalDismembermentChance' or 'fastAttackDismembermentChance'
    local pct = settings.get(key)
    if type(pct) ~= 'number' or pct <= 0 then return 0 end
    local chance = pct / 100
    if headBonus then chance = chance * HEAD_CHANCE_MULT end
    return math.min(1.0, chance)
end
local function eligible(attack, aliveBefore, deadAfter, victimCanDismember, victimIsPlayer, hit, kind, headBonus)
    if not settings.get('dismemberment') or not types.Actor.getBrutalOption('dismemberment') then return false, 0 end
    local werewolf = isWerewolfAttack(attack)
    local powered = isPoweredFinisher(attack)
    if attack.brutalPowered == true and attack.brutalPoweredResisted ~= true and not powered then return false, 0 end
    if not aliveBefore or not deadAfter or not victimCanDismember or victimIsPlayer
        or not attack.successful or attack.brutalBlocked
        or attack.brutalShieldRush == true
        or attack.brutalGroundFinisher == true
        or attack.brutalKick == true
        or attack.brutalBash
        or not hit
        or attack.sourceType ~= 'melee' or ((attack.damage or {}).health or 0) <= 0
        or not attack.attacker or not attack.attacker:isValid()
        or not types.Player.objectIsInstance(attack.attacker) then return false, 0 end
    if werewolf then
        return true, CHANCE
    end
    if (not powered and attack.brutalWeak == true)
        or attack.brutalAttackType ~= (kind or 'slash')
        or not attack.weapon or not attack.weapon:isValid()
        or not types.Weapon.objectIsInstance(attack.weapon) then return false, 0 end
    if MELEE[types.Weapon.record(attack.weapon).type] ~= true then return false, 0 end
    local chance = cutChance(attack, headBonus)
    if chance <= 0 then return false, 0 end
    return true, chance
end
local CORPSE_LIMB_BITS = { leftLeg = 1, rightLeg = 2, leftArm = 4, rightArm = 8 }
local function hasBit(mask, bit)
    return math.floor((mask or 0) / bit) % 2 == 1
end
function M.considerCorpse(hit, victimCanDismember, victimIsPlayer, state)
    if not settings.get('dismemberment') or not settings.get('corpseDismemberment')
        or not types.Actor.getBrutalOption('dismemberment') then return false, false end
    if not hit or not victimCanDismember or victimIsPlayer
        or not hit.attacker or not hit.attacker:isValid()
        or not types.Player.objectIsInstance(hit.attacker) then return false, false end
    local werewolf = isWerewolfAttack(hit)
    if not werewolf then
        if hit.weak == true
            or (hit.attackType ~= 'slash' and hit.attackType ~= 'chop')
            or not hit.weapon or not hit.weapon:isValid()
            or not types.Weapon.objectIsInstance(hit.weapon) then return false, false end
        if MELEE[types.Weapon.record(hit.weapon).type] ~= true then return false, false end
    end
    state = state or {}
    local zone = hit.zone
    local cutKind, limbBit = nil, 0
    if zone == 'head' then
        if state.headSevered then return false, false end
        cutKind = 'head'
    elseif zone == 'waist' then
        if state.torsoSevered then return false, false end
        cutKind = 'waist'
    elseif CORPSE_LIMB_BITS[zone] then
        limbBit = CORPSE_LIMB_BITS[zone]
        if (limbBit == 1 or limbBit == 2) and hit.legsAllowed ~= true then return false, false end
        if hasBit(state.limbsMask or 0, limbBit) then return false, false end
        cutKind = 'limb'
    else
        return false, false
    end
    local chance = werewolf and CHANCE or cutChance({ brutalCharged = hit.charged == true }, cutKind == 'head')
    if chance <= 0 then return false, false end
    local value = roll()
    return true, value < chance, cutKind, limbBit, value
end
function M.consider(attack, aliveBefore, deadAfter, victimCanDismember, victimIsPlayer)
    local ok, chance = eligible(attack, aliveBefore, deadAfter, victimCanDismember, victimIsPlayer,
        attack.brutalHeadHit == true and attack.brutalSlideAttack ~= true, 'slash', true)
    if not ok then return false, false end
    local value = roll()
    return true, value < chance, value
end
function M.considerBisection(attack, aliveBefore, deadAfter, victimCanDismember, victimIsPlayer)
    if attack.brutalWaistAllowed == false then return false, false end
    local slide = attack.brutalSlideAttack == true
    -- Slide finishers share the broad native leg boundary: lower contacts cut
    -- at the knees; every confirmed upper contact splits at the waist.
    local upperSlide = slide and attack.brutalLegHit == false
        and (not attack.brutalAnimalContact or attack.brutalAnimalContact == 32)
    local ok, chance = eligible(attack, aliveBefore, deadAfter, victimCanDismember, victimIsPlayer,
        upperSlide or (not slide and attack.brutalWaistHit == true
            and attack.brutalHeadHit ~= true and attack.brutalLegHit ~= true))
    if not ok then return false, false end
    if chance >= 1.0 then return true, true end
    local value = roll()
    return true, value < chance, value
end
function M.considerLegs(attack, aliveBefore, deadAfter, victimCanDismember, victimIsPlayer)
    local ok, chance = eligible(attack, aliveBefore, deadAfter, victimCanDismember, victimIsPlayer,
        attack.brutalLegHit == true and attack.brutalLegsAllowed == true)
    if not ok then return false, 0 end
    -- One draw for this confirmed fatal swing. Retrying geometry or restoring
    -- the corpse never changes the selected left/right/both outcome.
    local value = roll()
    if value >= chance then return true, 0, value end
    local u = value / chance
    if attack.brutalAnimalContact == 1 or attack.brutalAnimalContact == 2 then
        return true, attack.brutalAnimalContact, value
    end
    return true, u < 1/3 and 1 or u < 2/3 and 2 or 3, value
end
function M.considerArm(attack, aliveBefore, deadAfter, victimCanDismember, victimIsPlayer)
    local mask = attack.brutalClosestArm
    local hit = mask == 4 or mask == 8
    if isWerewolfAttack(attack) or (attack.brutalLegHit == true and attack.brutalLegsAllowed == false) then
        hit = hit and attack.brutalArmHit == true
    end
    local ok, chance = eligible(attack, aliveBefore, deadAfter, victimCanDismember, victimIsPlayer,
        hit, 'chop')
    if not ok then return false, 0 end
    if chance >= 1.0 then return true, mask end
    local value = roll()
    return true, value < chance and mask or 0, value
end
return M
