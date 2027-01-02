-- Physical health lost fills the gauge relative to the victim's maximum health.
-- Risk & Aggression mode (default) rewards sustained pressure, heavy/risky strikes
-- and clinch/parry ripostes, while draining charge on combat lulls, unblocked hits
-- and active combat healing. A power strike or locked projectile spends a full charge.
local self=require('openmw.self')
local core=require('openmw.core')
local types=require('openmw.types')
local ui=require('openmw.ui')
local I=require('openmw.interfaces')
local hud=require('scripts.brutal_morrowind.adrenaline_ui')
local fx=require('scripts.brutal_morrowind.adrenaline_fx')
local settings=require('scripts.brutal_morrowind.settings')
local C={
    CAPACITY=100,MULTIPLIER=1,MIN_STRENGTH=.8,
    PERFECT_BLOCK_CLASSIC_GAIN=100*2/15,
    -- Environmental kick-over-ledge ragdoll bonus (a third of the gauge).
    BONUS_SHARE=1/3,
    -- Additional kill bonuses (percent of gauge): any kill +10%, ground finisher +15%.
    KILL_BONUS=10,GROUND_FINISHER_KILL_BONUS=15,
    -- Calibrated M2 Risk & Aggression profile (validated via Monte Carlo against real ESM encounters).
    AGGR_MIN_DAMAGE=120,AGGR_HEALTH_FRACTION=.85,
    CLASSIC_MIN_DAMAGE=60,CLASSIC_HEALTH_FRACTION=2/3,
    STYLE_FAST=.55,STYLE_NORMAL=.85,STYLE_CHARGED=1.05,STYLE_RISKY=1.30,
    TEMPO_BASE=.72,TEMPO_MAX=1.15,
    TEMPO_STEP_FAST=.03,TEMPO_STEP_HEAVY=.10,
    TEMPO_WINDOW=3.2,TEMPO_DECAY_RATE=.25,TEMPO_HIT_DROP=.15,
    MULTI_ENEMY_BONUS=.06,MULTI_ENEMY_CAP=.12,
    STRONG_FOE_BONUS=.12,LOW_HP_BONUS=.12,COMBINED_MULT_CAP=1.40,
    CLINCH_IMMEDIATE=4,CLINCH_RIPOSTE=14,CLINCH_RIPOSTE_WINDOW=2.4,
    CLINCH_DR={1,.5,0},
    CLINCH_DR_RESET=45,CLINCH_LOSS_PENALTY=15,
    PBLOCK_IMMEDIATE=2.5,PBLOCK_RIPOSTE=6.5,PBLOCK_RIPOSTE_WINDOW=2.2,
    PBLOCK_DR={1,.5,.25,0},
    PBLOCK_DR_RESET=25,
    -- DM's base charge is 20 points: its 1-point loss every 20 simulation seconds
    -- becomes 5 points on this percent gauge in combat. Outside combat, after a brief
    -- grace period, the gauge drains much faster so charges stay inside one encounter.
    -- In Risk & Aggression mode, disengaging without landing hits triggers lull decay.
    DECAY_INTERVAL=20,DECAY_AMOUNT=5,
    OUT_OF_COMBAT_GRACE=5,OUT_OF_COMBAT_INTERVAL=1,
    LULL_GRACE=4.0,LULL_DECAY_RATE=4.5,
    ACTION_PAUSE_CAP=20.0,
    DMG_PEN_PER_PCT=.35,DMG_PEN_CAP=16,
    HEAL_PEN_PER_PCT=.50,HEAL_LOCKOUT_DURATION=2.5,
    HEAL_LOCKOUT_THRESHOLD=3.0,HEAL_WINDOW_DECAY=2.0,
    -- Weak targets (critters or enemies far below the player's level/health) fill less adrenaline.
    WEAK_HEALTH_FLOOR=40,WEAK_HEALTH_SHARE=.6,
    WEAK_LEVEL_GRACE=3,WEAK_LEVEL_STEP=.10,WEAK_MIN_FACTOR=.15,
    -- Trivial wildlife/critters (e.g. cliff racers, rats, mudcrabs) scale down and suffer
    -- diminishing returns so players cannot quickly farm a full boss-killing gauge on them.
    CRITTER_MAX_HP=60,CRITTER_MAX_LEVEL=4,CRITTER_FACTOR=.45,
    CRITTER_DR={1,.55,.30,.15},CRITTER_DR_RESET=35,
    -- Keep the reference duration/factor, but start on the exact lethal receipt.
    -- The user requested removing the late .2-second pause so the cut is readable.
    SLOW_DELAY=0,SLOW_DURATION=2,SLOW_FACTOR=.1,
}
local S={
    decayElapsed=0,outOfCombatElapsed=0,actionPauseElapsed=0,
    tempo=C.TEMPO_BASE,lastTempoStrokeId=0,
    lastHitLandedAt=-1e9,healLockoutUntil=-1e9,clinchLossIgnoreUntil=-1e9,
    recentHealedPct=0,
    wasInCombat=false,
    prevEffectiveHealth=nil,
    prevActiveHealed=nil,
    prevGameTime=nil,
    prevSimTime=nil,
    dmgLossTotal=0,healLossTotal=0,clinchLossTotal=0,lullLossTotal=0,
    critterKills=0,critterLastKillAt=-1e9,
}
local meter,serial,gains,spent=0,0,0,0
local targetHistory,targetOrder={},{}
local slowAttackId
local clashActive=false
local slowActive,slowStarted,slowEnded=false,0,0
local reservation,reservedWeapon=nil,nil
local reservedProjectile=false
local pendingKick
local pendingThrow, loadingThrow
local superKicks,rejectedKicks,lastKickId=0,0,nil
local seen,seenOrder={},{}
local seenFinishers,finisherOrder={},{}
local seenSuperKicks,superKickOrder={},{}
local seenKills,killOrder={},{}
local arm,cancel,query
local arrestEffectState
local setEffectActive=types.Actor.setAdrenalineEffectActive
local checkPlayerCombat=types.Actor.isPlayerInCombat
local getCombatEnemies=types.Actor.getPlayerCombatEnemyCount
local getActiveHealed=types.Actor.getBrutalActiveHealed
local isStrikeCommitted=types.Actor.isBrutalStrikeCommitted
local isCombatAction=types.Actor.isBrutalCombatAction
local function inCombat()
    return checkPlayerCombat and checkPlayerCombat(self)==true or false
end
local function strikeCommitted()
    return isStrikeCommitted and isStrikeCommitted(self)==true or false
end
local function combatActionActive(inClinch)
    return inClinch==true or (isCombatAction and isCombatAction(self)==true or false)
end
local function combatEnemyCount()
    if getCombatEnemies then return math.max(0,getCombatEnemies(self) or 0) end
    return inCombat() and 1 or 0
end
local function isAggressive()
    return settings.get('adrenalineMode')~='classic'
end
local function gainRate()
    return (settings.get('adrenalineGainRate') or 100)/100
end
local function penaltyMode()
    return settings.get('adrenalinePenalties') or 'standard'
end
local FORTIFY_HEALTH = core.magic and core.magic.EFFECT_TYPE and core.magic.EFFECT_TYPE.FortifyHealth or nil
local function getFortifyHealthEffect()
    return types.Actor.activeEffects(self):getEffect(FORTIFY_HEALTH)
end
local function clinchActive()
    if not I.BrutalClinch then return false end
    if type(I.BrutalClinch.isActive)=='function' then return I.BrutalClinch.isActive()==true end
    local s=I.BrutalClinch.status()
    return s~=nil and s.active==true
end
local function clinchIsLosing()
    if not I.BrutalClinch then return false end
    if type(I.BrutalClinch.isLosing)=='function' then
        return I.BrutalClinch.isLosing()==true
    else
        local s=I.BrutalClinch.status()
        return s~=nil and s.phase=='lose'
    end
end
local function effectivePlayerHealth()
    local stat=types.Actor.stats.dynamic.health(self)
    local cur,maxHp=stat.current,math.max(1,stat.base)
    local fortify=0
    if types.Actor.activeEffects and FORTIFY_HEALTH then
        local ok,eff=pcall(getFortifyHealthEffect)
        if ok and eff and type(eff.magnitude)=='number' then fortify=eff.magnitude end
    end
    return cur-fortify,maxHp,cur
end
local function drScale(tableRef,count)
    local idx=count+1
    return tableRef[idx] or tableRef[#tableRef] or 0
end
local function getTargetEntry(target,now,create)
    if not target or not target:isValid() or not target.id then return nil end
    local id=target.id
    local entry=targetHistory[id]
    if not entry and create then
        entry={clinchCount=0,clinchLastAt=-1e9,clinchRiposteUntil=-1e9,clinchRipostePts=0,
            pblockCount=0,pblockLastAt=-1e9,pblockRiposteUntil=-1e9,pblockRipostePts=0,touchedAt=now}
        targetHistory[id]=entry
        targetOrder[#targetOrder+1]=id
        if #targetOrder>32 then
            local oldest=table.remove(targetOrder,1)
            if oldest~=id then targetHistory[oldest]=nil end
        end
    elseif entry then
        entry.touchedAt=now
    end
    return entry
end
local function clearTransientCombatState()
    S.tempo=C.TEMPO_BASE
    S.lastTempoStrokeId=0
    S.lastHitLandedAt,S.healLockoutUntil,S.clinchLossIgnoreUntil=-1e9,-1e9,-1e9
    S.recentHealedPct=0
    S.actionPauseElapsed=0
    S.wasInCombat=false
    S.prevEffectiveHealth=nil
    S.prevActiveHealed=nil
    S.critterKills=0
    S.critterLastKillAt=-1e9
    targetHistory,targetOrder={},{}
end
local function isWeakCritter(target,targetMaxHealth)
    if not target or not target:isValid() or not types.Actor.objectIsInstance(target) then return false end
    if types.NPC.objectIsInstance(target) then return false end
    local maxHealth=targetMaxHealth
    if type(maxHealth)~='number' or not (maxHealth>0) then
        maxHealth=types.Actor.stats.dynamic.health(target).base
    end
    local targetLevel=types.Actor.stats.level(target).current
    return type(maxHealth)=='number' and maxHealth<=C.CRITTER_MAX_HP
        and type(targetLevel)=='number' and targetLevel<=C.CRITTER_MAX_LEVEL
end
local function weakTargetFactor(target,targetMaxHealth)
    if not target or not target:isValid() or not types.Actor.objectIsInstance(target) then return 1 end
    local playerHealth=types.Actor.stats.dynamic.health(self).base
    local maxHealth=targetMaxHealth
    if type(maxHealth)~='number' or not (maxHealth>0) then
        maxHealth=types.Actor.stats.dynamic.health(target).base
    end
    local healthFactor=1
    if type(maxHealth)=='number' and maxHealth>0 then
        local refHealth=math.max(C.WEAK_HEALTH_FLOOR,
            (type(playerHealth)=='number' and playerHealth>0 and playerHealth or 0)*C.WEAK_HEALTH_SHARE)
        if maxHealth<refHealth then healthFactor=maxHealth/refHealth end
    end
    local levelFactor=1
    if type(maxHealth)~='number' or type(playerHealth)~='number' or maxHealth<playerHealth then
        local playerLevel=types.Actor.stats.level(self).current
        local targetLevel=types.Actor.stats.level(target).current
        if type(playerLevel)=='number' and type(targetLevel)=='number' then
            local gap=playerLevel-targetLevel-C.WEAK_LEVEL_GRACE
            if gap>0 then levelFactor=1-gap*C.WEAK_LEVEL_STEP end
        end
    end
    local factor=math.max(C.WEAK_MIN_FACTOR,math.min(1,healthFactor,levelFactor))
    if isWeakCritter(target,maxHealth) then
        local now=core.getSimulationTime()
        if now-S.critterLastKillAt>C.CRITTER_DR_RESET then S.critterKills=0 end
        factor=factor*C.CRITTER_FACTOR*drScale(C.CRITTER_DR,S.critterKills)
    end
    return factor
end
local available=pcall(function()
    arm=types.Actor.armPowerStrike
    cancel=types.Actor.cancelPowerStrike
    query=types.Actor.getPowerStrikeToken
    assert(arm and cancel and query)
end)
local MELEE={}
for _,name in ipairs({'ShortBladeOneHand','LongBladeOneHand','LongBladeTwoHand','BluntOneHand','BluntTwoClose',
    'BluntTwoWide','SpearTwoWide','AxeOneHand','AxeTwoHand'}) do MELEE[types.Weapon.TYPE[name]]=true end
local function melee(weapon)
    return weapon~=nil and weapon:isValid() and types.Weapon.objectIsInstance(weapon)
        and MELEE[types.Weapon.record(weapon).type]==true
end
local function projectile(weapon)
    if not settings.get('dynamicProps') or not weapon or not weapon:isValid()
        or not types.Weapon.objectIsInstance(weapon) then return false end
    local kind=types.Weapon.record(weapon).type
    return kind==types.Weapon.TYPE.MarksmanBow or kind==types.Weapon.TYPE.MarksmanCrossbow
        or kind==types.Weapon.TYPE.MarksmanThrown
end
local function reservationSpent()
    -- Native melee resolution consumes the token before its asynchronous Lua
    -- receipt arrives, just as a projectile release does. Neither can reserve
    -- a second super action in that gap.
    return reservation and available and query(self,true)==reservation
end
local function fightingAllowed()
    return types.Player.getControlSwitch(self,types.Player.CONTROL_SWITCH.Fighting)
        or (I.BrutalQuickLootCompat and I.BrutalQuickLootCompat.isHudOpen())
end
local function visible()
    return settings.get('adrenalineEnabled') and not types.Actor.isDead(self) and not I.UI.getMode() and I.UI.isHudVisible()
        and types.Player.getControlSwitch(self,types.Player.CONTROL_SWITCH.Controls)
        and fightingAllowed()
end
local HIDE_HUD_MODES={
    Loading=true,LoadingWallpaper=true,
    ChargenName=true,ChargenRace=true,ChargenClass=true,ChargenClassGenerate=true,
    ChargenClassPick=true,ChargenClassCreate=true,ChargenClassReview=true,ChargenBirth=true,
}
local function hudVisible()
    local mode=I.UI.getMode()
    return settings.get('adrenalineEnabled') and settings.get('adrenalineHudEnabled')
        and not types.Actor.isDead(self) and I.UI.isHudVisible()
        and not (mode and HIDE_HUD_MODES[mode])
        and types.Player.getControlSwitch(self,types.Player.CONTROL_SWITCH.Controls)
        and fightingAllowed()
end
local function syncArrestEffect(show)
    local active=show and (meter>=C.CAPACITY or fx.isVisible() or slowAttackId~=nil or clashActive)
    if setEffectActive and active~=arrestEffectState then
        setEffectActive(self,active)
        arrestEffectState=active
    end
end
local function clearReservation(force)
    if not force and not reservation and not reservedWeapon and not reservedProjectile then return end
    if available then
        local nativeToken=query(self)
        if nativeToken~='' then cancel(self,nativeToken) end
        if reservation and reservation~=nativeToken then cancel(self,reservation) end
    end
    reservation,reservedWeapon,reservedProjectile=nil,nil,false
end
local function cancelSlowMotion(reason)
    if slowAttackId or clashActive then
        core.sendGlobalEvent('BrutalAdrenalineSlowMotionCancel',
            {player=self,attackId=slowAttackId,clash=clashActive,reason=reason})
    end
    slowAttackId,slowActive,clashActive=nil,false,false
end
local function disable()
    meter,S.decayElapsed,S.outOfCombatElapsed,S.actionPauseElapsed,pendingKick,pendingThrow=0,0,0,0,nil,nil
    S.prevGameTime,S.prevSimTime=nil,nil
    clearTransientCombatState()
    clearReservation(true)
    cancelSlowMotion('disabled')
    hud.destroy();fx.destroy();syncArrestEffect(false)
end
local function reservationProtected(weapon,allowHidden)
    return reservation~=nil and reservedWeapon~=nil and reservedWeapon==weapon
        and settings.get('finisherEnabled') and (allowHidden or visible()) and not types.Actor.isDead(self)
        and not pendingKick and not pendingThrow and strikeCommitted()
end
local function deduct(amount)
    if not (amount>0) or meter<=0 then return 0 end
    local actual=math.min(meter,amount)
    meter=math.max(0,meter-actual)
    if meter<C.CAPACITY then
        local weapon=types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedRight)
        if not reservationProtected(weapon) then clearReservation() end
    end
    if meter<=0 then meter,S.decayElapsed=0,0 end
    return actual
end
local function applyOutOfCombatDecay(elapsed)
    if not (elapsed>0) or meter<=0 then return end
    if S.outOfCombatElapsed<C.OUT_OF_COMBAT_GRACE then
        S.outOfCombatElapsed=S.outOfCombatElapsed+elapsed
        if S.outOfCombatElapsed>=C.OUT_OF_COMBAT_GRACE then
            local overflow=S.outOfCombatElapsed-C.OUT_OF_COMBAT_GRACE
            S.outOfCombatElapsed=C.OUT_OF_COMBAT_GRACE
            meter=math.max(0,meter-C.DECAY_AMOUNT)
            S.decayElapsed=overflow
        end
    else
        S.decayElapsed=S.decayElapsed+elapsed
    end
    if S.outOfCombatElapsed>=C.OUT_OF_COMBAT_GRACE and S.decayElapsed>=C.OUT_OF_COMBAT_INTERVAL then
        local ticks=math.floor(S.decayElapsed/C.OUT_OF_COMBAT_INTERVAL)
        S.decayElapsed=S.decayElapsed-ticks*C.OUT_OF_COMBAT_INTERVAL
        meter=math.max(0,meter-ticks*C.DECAY_AMOUNT)
    end
    if meter<=0 then
        meter,S.decayElapsed,S.outOfCombatElapsed=0,0,0
    end
    if meter<C.CAPACITY then
        local weapon=types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedRight)
        if not reservationProtected(weapon,true) then clearReservation() end
    end
end
local function applyGameTimeSkip()
    local gameNow=core.getGameTime()
    local simNow=core.getSimulationTime()
    if S.prevGameTime==nil or S.prevSimTime==nil then
        S.prevGameTime,S.prevSimTime=gameNow,simNow
        return
    end
    local gameDelta=gameNow-S.prevGameTime
    local simDelta=math.max(0,simNow-S.prevSimTime)
    S.prevGameTime,S.prevSimTime=gameNow,simNow
    if gameDelta<=0 then return end
    local scale=core.getGameTimeScale()
    local expectedGameDelta=simDelta*math.max(0,scale)
    local extraGameSeconds=gameDelta-expectedGameDelta
    if extraGameSeconds<=0 then return end
    local effectiveScale=scale>0 and scale or 30
    local skippedSeconds=extraGameSeconds/effectiveScale
    if skippedSeconds<=5 then return end
    if meter>0 and not pendingKick and not pendingThrow and settings.get('adrenalineDecay') then
        applyOutOfCombatDecay(skippedSeconds)
    end
    S.tempo=C.TEMPO_BASE
    S.recentHealedPct=0
    S.actionPauseElapsed=0
    S.healLockoutUntil=-1e9
    S.clinchLossIgnoreUntil=-1e9
end
local function update(dt)
    if not dt or dt <= 0 then return end
    -- Loaded events are delivered before onUpdate. A release that succeeded
    -- before saving has already been handled, and an unlaunched prop is gone.
    if loadingThrow then pendingThrow,loadingThrow=nil,false end
    if not settings.get('adrenalineEnabled') then disable();return end
    if not settings.get('finisherEnabled') then cancelSlowMotion('disabled') end
    applyGameTimeSkip()
    local now=core.getSimulationTime()
    local aggressive=isAggressive()
    if types.Actor.isDead(self) then
        meter,S.decayElapsed,S.outOfCombatElapsed,S.actionPauseElapsed,pendingKick,pendingThrow=0,0,0,0,nil,nil
        clearTransientCombatState()
        cancelSlowMotion('death')
    else
        local combat=inCombat()
        local inClinch=clinchActive()
        local rawAction=combatActionActive(inClinch)
        local fullInCombat=combat and meter>=C.CAPACITY
        if combat and not S.wasInCombat then
            -- Grant a full engagement grace when entering combat with carried-over meter.
            if now-S.lastHitLandedAt>C.LULL_GRACE then S.lastHitLandedAt=now end
            S.actionPauseElapsed=0
        end
        S.wasInCombat=combat
        local actionActive=false
        if combat then
            if inClinch or fullInCombat then
                actionActive=inClinch
                if fullInCombat then S.actionPauseElapsed=0 end
            elseif rawAction then
                if S.actionPauseElapsed<C.ACTION_PAUSE_CAP then
                    S.actionPauseElapsed=math.min(C.ACTION_PAUSE_CAP,S.actionPauseElapsed+dt)
                    actionActive=true
                end
            end
        else
            S.actionPauseElapsed=0
        end
        if combat and (actionActive or fullInCombat) then
            -- Pause lull countdown during combat actions (up to ACTION_PAUSE_CAP=20s
            -- between hits when below 100%) and while holding a full (100%) charge in combat.
            S.lastHitLandedAt=math.max(S.lastHitLandedAt,now-C.LULL_GRACE+dt)
        end
        if S.recentHealedPct>0 then
            S.recentHealedPct=math.max(0,S.recentHealedPct-C.HEAL_WINDOW_DECAY*dt)
        end
        if aggressive and (now-S.lastHitLandedAt)>C.TEMPO_WINDOW then
            S.tempo=math.max(C.TEMPO_BASE,S.tempo-C.TEMPO_DECAY_RATE*dt)
        elseif not aggressive then
            S.tempo=1
        end
        -- Track unblocked damage taken (Fortify-adjusted) and active combat healing
        -- (RestoreHealth from spells/potions/scrolls/cast-when-used items only, excluding
        -- passive equipment regen, abilities, and AbsorbHealth lifesteal).
        local effHp,maxHp=effectivePlayerHealth()
        local curActiveHealed=getActiveHealed and getActiveHealed(self) or nil
        local inClinchLose=inClinch and clinchIsLosing()
        if S.prevEffectiveHealth~=nil and combat and not pendingKick and not pendingThrow then
            local pMode=penaltyMode()
            local delta=effHp-S.prevEffectiveHealth
            local activeHealDelta=0
            if curActiveHealed~=nil then
                if S.prevActiveHealed~=nil and curActiveHealed>S.prevActiveHealed then
                    activeHealDelta=curActiveHealed-S.prevActiveHealed
                end
            elseif delta>.05 then
                activeHealDelta=delta
            end
            if pMode~='off' and delta<-.05 and not inClinchLose and now>S.clinchLossIgnoreUntil
                and meter<C.CAPACITY then
                local lostPct=100*(-delta)/maxHp
                local pen=math.min(C.DMG_PEN_CAP,lostPct*C.DMG_PEN_PER_PCT)
                S.dmgLossTotal=S.dmgLossTotal+deduct(pen)
                if aggressive then S.tempo=math.max(C.TEMPO_BASE,S.tempo-C.TEMPO_HIT_DROP) end
            end
            if pMode=='standard' and activeHealDelta>.05 then
                local healedPct=100*activeHealDelta/maxHp
                S.healLossTotal=S.healLossTotal+deduct(healedPct*C.HEAL_PEN_PER_PCT)
                S.recentHealedPct=S.recentHealedPct+healedPct
                if S.recentHealedPct>=C.HEAL_LOCKOUT_THRESHOLD then
                    S.healLockoutUntil=math.max(S.healLockoutUntil,now+C.HEAL_LOCKOUT_DURATION)
                    if aggressive then S.tempo=C.TEMPO_BASE end
                end
            end
        end
        S.prevEffectiveHealth=effHp
        S.prevActiveHealed=curActiveHealed

        if meter>0 and not pendingKick and not pendingThrow and settings.get('adrenalineDecay') then
            if combat then
                S.outOfCombatElapsed=0
                if meter>=C.CAPACITY then
                    -- Full charge stays locked in combat (only active healing, clinch loss,
                    -- leaving combat, or spending it can drain a ready charge).
                    S.decayElapsed=0
                elseif actionActive then
                    -- Pause combat decay and lull drain while actively attacking, winding up,
                    -- blocking/parrying, kicking, sliding, or clinching.
                elseif aggressive and (now-S.lastHitLandedAt)>=C.LULL_GRACE then
                    S.lullLossTotal=S.lullLossTotal+deduct(C.LULL_DECAY_RATE*dt)
                    S.decayElapsed=0
                else
                    S.decayElapsed=S.decayElapsed+dt
                    while S.decayElapsed>=C.DECAY_INTERVAL do
                        S.decayElapsed=S.decayElapsed-C.DECAY_INTERVAL
                        meter=math.max(0,meter-C.DECAY_AMOUNT)
                    end
                end
            else
                applyOutOfCombatDecay(dt)
            end
            if meter<=0 then meter,S.decayElapsed,S.outOfCombatElapsed=0,0,0 end
        else
            S.outOfCombatElapsed=0
        end
    end
    local weapon=types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedRight)
    if not settings.get('superKickEnabled') then pendingKick=nil end
    local ranged=projectile(weapon)
    local eligible=settings.get('finisherEnabled') and available and not pendingKick and not pendingThrow
        and meter>=C.CAPACITY and visible() and types.Actor.canMove(self)
        and not clinchActive()
        and not types.Actor.isSwimming(self) and types.Actor.getStance(self)==types.Actor.STANCE.Weapon
        and (ranged or melee(weapon))
    if not eligible then
        if not reservationProtected(weapon) then clearReservation() end
        return
    end
    if reservedWeapon and reservedWeapon~=weapon then clearReservation() end
    if not reservation then
        serial=serial+1
        reservation=('brutal:%s:%d'):format(tostring(core.getSimulationTime()),serial)
        reservedWeapon=weapon
        reservedProjectile=ranged
    end
    if query(self)~=reservation then arm(self,reservation,C.MULTIPLIER,C.MIN_STRENGTH) end
end
local function canSuperKick()
    return settings.get('superKickEnabled') and settings.get('adrenalineEnabled') and settings.get('ragdollEnabled')
        and not pendingKick and not pendingThrow and not reservationSpent() and meter>=C.CAPACITY and visible()
        and types.Actor.canMove(self) and not types.Actor.isSwimming(self)
end
-- Reserve at the actual foot contact, cancelling the charged sword channel.
-- A native receipt spends only after a real ragdoll handoff. Rejected targets
-- retain the charge; a miss never reserves it in the first place.
local function reserveSuperKick(id)
    if not canSuperKick() or type(id)~='number' or id<1 or id%1~=0
        or id>9007199254740991 then return false end
    clearReservation()
    pendingKick=id
    return true
end
local function superKickResolved(e)
    -- A confirmed native hit has already consumed the charge in combat, even if
    -- the player disabled kicks between contact and delivery of this event.
    if not settings.get('adrenalineEnabled') or (not settings.get('superKickEnabled') and not (e and e.native)) then
        pendingKick=nil
        return
    end
    local id=e and e.kickId
    if type(id)~='number' or id<1 then return end
    if e.native==true then
        if seenSuperKicks[id] then return end
        seenSuperKicks[id]=true;superKickOrder[#superKickOrder+1]=id
        if #superKickOrder>64 then seenSuperKicks[table.remove(superKickOrder,1)]=nil end
        if pendingKick==id then pendingKick=nil end
        lastKickId=id
        if e.accepted~=true then rejectedKicks=rejectedKicks+1;return end
        meter,S.decayElapsed,S.outOfCombatElapsed=0,0,0
        spent,superKicks=spent+1,superKicks+1
        clearReservation()
        syncArrestEffect(visible())
        self:sendEvent('BrutalAdrenalineSpent',{kickId=id,superKick=true})
        return
    end
    if not pendingKick or id~=pendingKick then return end
    if seenSuperKicks[id] then pendingKick=nil;return end
    seenSuperKicks[id]=true;superKickOrder[#superKickOrder+1]=id
    if #superKickOrder>64 then seenSuperKicks[table.remove(superKickOrder,1)]=nil end
    lastKickId,pendingKick=id,nil
    if e.accepted~=true then rejectedKicks=rejectedKicks+1;return end
    meter,S.decayElapsed,S.outOfCombatElapsed=0,0,0
    spent,superKicks=spent+1,superKicks+1
    clearReservation()
    self:sendEvent('BrutalAdrenalineSpent',{kickId=id,superKick=true})
end
local perfectBlocks=0
local function add(amount,ignoreLockout)
    if not (amount>0) then return end
    local now=core.getSimulationTime()
    if not ignoreLockout and now<S.healLockoutUntil then return end
    local before=meter
    meter=math.min(C.CAPACITY,meter+amount)
    if meter>=C.CAPACITY-.001 then meter=C.CAPACITY end
    if meter>before then S.decayElapsed,S.outOfCombatElapsed=0,0 end
    gains=gains+1
    if before<C.CAPACITY and meter>=C.CAPACITY then self:sendEvent('BrutalAdrenalineReady',{}) end
end
local function damaged(e)
    if not settings.get('adrenalineEnabled') then return end
    if types.Actor.isDead(self) or not e.successful or not e.targetWasAlive
        or not e.target or not e.target:isValid() or not types.Actor.objectIsInstance(e.target)
        or type(e.healthDamage)~='number' or not (e.healthDamage>0)
        or type(e.targetMaxHealth)~='number' or not (e.targetMaxHealth>0) then return end
    if e.sourceType~='ranged' and (e.sourceType~='melee' or not melee(e.weapon)) then return end
    if e.powered then return end
    -- Native attack IDs deduplicate hits and tie guided shots to their launch receipt.
    if not e.attackId or e.attackId==0 or seen[e.attackId] then return end
    seen[e.attackId]=true;seenOrder[#seenOrder+1]=e.attackId
    if #seenOrder>128 then seen[table.remove(seenOrder,1)]=nil end
    local now=core.getSimulationTime()
    local aggressive=isAggressive()
    local rate=gainRate()
    local minDmg=aggressive and C.AGGR_MIN_DAMAGE or C.CLASSIC_MIN_DAMAGE
    local hpFrac=aggressive and C.AGGR_HEALTH_FRACTION or C.CLASSIC_HEALTH_FRACTION
    local damageToFill=math.max(minDmg,hpFrac*e.targetMaxHealth)
    local wf=weakTargetFactor(e.target,e.targetMaxHealth)
    local baseGain=C.CAPACITY*e.healthDamage/damageToFill*wf*rate
    if aggressive then
        local risky=e.fast~=true and (e.rush==true or e.slide==true or e.fall==true
            or (e.sourceType=='ranged' and e.headHit==true))
        local charged=e.charged==true or (e.fast~=true and type(e.strength)=='number' and e.strength>=.8)
        local styleMult=e.fast==true and C.STYLE_FAST or (risky and C.STYLE_RISKY or (charged and C.STYLE_CHARGED or C.STYLE_NORMAL))
        local extraEnemies=math.max(0,combatEnemyCount()-1)
        local multiBonus=math.min(C.MULTI_ENEMY_CAP,extraEnemies*C.MULTI_ENEMY_BONUS)
        local _,playerMaxHp,playerCurHp=effectivePlayerHealth()
        local strongBonus=0
        if e.targetMaxHealth>playerMaxHp*1.25 then
            strongBonus=C.STRONG_FOE_BONUS*math.min(1,(e.targetMaxHealth/playerMaxHp-1.25)/1.25)
        end
        local lowHpBonus=(playerCurHp/playerMaxHp<.40 and now>=S.healLockoutUntil) and C.LOW_HP_BONUS or 0
        local totalMult=math.min(C.COMBINED_MULT_CAP,styleMult*S.tempo+multiBonus+strongBonus+lowHpBonus)
        add(baseGain*totalMult)
        local step=e.fast==true and C.TEMPO_STEP_FAST or C.TEMPO_STEP_HEAVY
        local strokeId=type(e.strokeId)=='number' and e.strokeId>0 and e.strokeId or nil
        if not (strokeId and strokeId==S.lastTempoStrokeId) then
            S.tempo=math.min(C.TEMPO_MAX,S.tempo+step)
            if strokeId then S.lastTempoStrokeId=strokeId end
        end
        -- Claim any riposte bonus banked on this target from a recent clinch or perfect shield block.
        local entry=getTargetEntry(e.target,now,false)
        if entry then
            if now<=entry.clinchRiposteUntil and entry.clinchRipostePts>0 then
                add(entry.clinchRipostePts)
                entry.clinchRipostePts,entry.clinchRiposteUntil=0,-1e9
            end
            if now<=entry.pblockRiposteUntil and entry.pblockRipostePts>0 then
                add(entry.pblockRipostePts)
                entry.pblockRipostePts,entry.pblockRiposteUntil=0,-1e9
            end
        end
    else
        add(baseGain)
    end
    S.lastHitLandedAt=now
    S.actionPauseElapsed=0
end
-- The player's shield met a blow inside the perfect window (native receipt).
local seenBlocks,blockOrder={},{}
local function perfectBlock(e)
    if not settings.get('adrenalineEnabled') or types.Actor.isDead(self) then return end
    local id=e and e.attackId
    if id and id~=0 then
        if seenBlocks[id] then return end
        seenBlocks[id]=true;blockOrder[#blockOrder+1]=id
        if #blockOrder>64 then seenBlocks[table.remove(blockOrder,1)]=nil end
    end
    perfectBlocks=perfectBlocks+1
    S.actionPauseElapsed=0
    local attacker=e and e.attacker
    local wf=weakTargetFactor(attacker)
    local rate=gainRate()
    if isAggressive() then
        local now=core.getSimulationTime()
        local entry=getTargetEntry(attacker,now,true)
        local dr=1
        if entry then
            if now-entry.pblockLastAt>C.PBLOCK_DR_RESET then entry.pblockCount=0 end
            dr=drScale(C.PBLOCK_DR,entry.pblockCount)
            entry.pblockCount=entry.pblockCount+1
            entry.pblockLastAt=now
            entry.pblockRiposteUntil=now+C.PBLOCK_RIPOSTE_WINDOW
            entry.pblockRipostePts=C.PBLOCK_RIPOSTE*dr*wf*rate
        end
        add(C.PBLOCK_IMMEDIATE*dr*wf*rate)
    else
        add(C.PERFECT_BLOCK_CLASSIC_GAIN*wf*rate)
    end
end
local function clinchAdrenaline(e)
    if not settings.get('adrenalineEnabled') or types.Actor.isDead(self) or not e then return end
    local now=core.getSimulationTime()
    local target=e.target
    if e.result=='win' then
        S.actionPauseElapsed=0
        local wf=weakTargetFactor(target)
        local rate=gainRate()
        if isAggressive() then
            local entry=getTargetEntry(target,now,true)
            local dr=1
            if entry then
                if now-entry.clinchLastAt>C.CLINCH_DR_RESET then entry.clinchCount=0 end
                dr=drScale(C.CLINCH_DR,entry.clinchCount)
                entry.clinchCount=entry.clinchCount+1
                entry.clinchLastAt=now
                entry.clinchRiposteUntil=now+C.CLINCH_RIPOSTE_WINDOW
                entry.clinchRipostePts=C.CLINCH_RIPOSTE*dr*wf*rate
            end
            add(C.CLINCH_IMMEDIATE*dr*wf*rate)
        else
            add(C.CAPACITY*C.BONUS_SHARE*wf*rate)
        end
    elseif e.result=='lose' then
        S.clinchLossIgnoreUntil=now+.15
        if penaltyMode()~='off' then
            S.clinchLossTotal=S.clinchLossTotal+deduct(C.CLINCH_LOSS_PENALTY)
        end
        if isAggressive() then
            S.tempo=math.max(C.TEMPO_BASE,S.tempo-C.TEMPO_HIT_DROP)
        end
    end
end
local function beginSlowMotion(attackId)
    if slowAttackId or not visible() then return end
    slowAttackId=attackId
    core.sendGlobalEvent('BrutalAdrenalineSlowMotion',
        {player=self,attackId=attackId,duration=C.SLOW_DURATION,factor=C.SLOW_FACTOR})
end
local function confirmedFinisher(e)
    if not settings.get('finisherEnabled') or not settings.get('adrenalineEnabled') then return end
    local validMelee = e.sourceType=='melee' and melee(e.weapon)
    local validRanged = e.sourceType=='ranged' and e.resisted==true
    if not e.powered or not (e.deadAfter or e.wristsSevered) or not e.successful or not e.targetWasAlive
        or not (validMelee or validRanged) or not e.target or not e.target:isValid()
        or not types.Actor.objectIsInstance(e.target)
        or (not e.wristsSevered and (type(e.healthDamage)~='number' or e.healthDamage<=0))
        or not e.attackId or e.attackId==0 or seenFinishers[e.attackId] then return end
    seenFinishers[e.attackId]=true;finisherOrder[#finisherOrder+1]=e.attackId
    if #finisherOrder>128 then seenFinishers[table.remove(finisherOrder,1)]=nil end
    beginSlowMotion(e.attackId)
end
-- Fill the gauge at once (the console), or set it to an
-- amount. Readiness plays the usual cue and the fullscreen effect follows the ready state.
local function fill(amount)
    if not settings.get('adrenalineEnabled') or types.Actor.isDead(self) then return false end
    local before=meter
    meter,S.decayElapsed,S.outOfCombatElapsed,S.actionPauseElapsed=math.max(0,math.min(C.CAPACITY,tonumber(amount) or C.CAPACITY)),0,0,0
    S.lastHitLandedAt=core.getSimulationTime()
    S.prevGameTime,S.prevSimTime=core.getGameTime(),S.lastHitLandedAt
    if meter<C.CAPACITY then clearReservation() end
    if before<C.CAPACITY and meter>=C.CAPACITY then self:sendEvent('BrutalAdrenalineReady',{}) end
    syncArrestEffect(visible())
    return true
end
local function resolved(e,ranged)
    if not settings.get('adrenalineEnabled') or not settings.get('finisherEnabled') then clearReservation();return end
    if not (ranged or e.powered) or not e.attackId or e.attackId==0 or seen[e.attackId] then return end
    seen[e.attackId]=true;seenOrder[#seenOrder+1]=e.attackId
    if #seenOrder>128 then seen[table.remove(seenOrder,1)]=nil end
    -- Native receipts authenticate the swing. DM spends on a living opponent's
    -- contact (including a parry), while an empty swing retains the charge.
    if not ranged and not e.successful and not e.blocked then clearReservation();return end
    if not ranged and e.blocked and not e.disarmed then
        -- Defender held their weapon/shield through the adrenaline strike: spend 50% instead of 100%.
        deduct(C.CAPACITY*0.5)
        S.decayElapsed,S.outOfCombatElapsed=0,0
        clearReservation()
        syncArrestEffect(visible())
        return
    end
    -- Do not require a current reservation: a menu/cancel event can arrive after
    -- an already-resolved native strike but before its notification reaches Lua.
    meter,S.decayElapsed,S.outOfCombatElapsed=0,0,0;spent=spent+1
    clearReservation()
    self:sendEvent('BrutalAdrenalineSpent',{attackId=e.attackId,token=e.token,source=ranged and 'projectile' or nil})
end
local function projectileFinisher(e)
    if e.phase=='launched' or e.phase=='daggerHit' then
        resolved(e,true)
    elseif e.phase=='daggerDefended' then
        if not settings.get('adrenalineEnabled') or not settings.get('finisherEnabled') then clearReservation();return end
        if not e.attackId or e.attackId==0 or seen[e.attackId] then return end
        seen[e.attackId]=true;seenOrder[#seenOrder+1]=e.attackId
        if #seenOrder>128 then seen[table.remove(seenOrder,1)]=nil end
        deduct(C.CAPACITY*0.5)
        S.decayElapsed,S.outOfCombatElapsed=0,0
        clearReservation()
        syncArrestEffect(visible())
    elseif (e.phase=='daggerApproach' or e.phase=='objectApproach'
        or (e.phase=='approach' and settings.get('dynamicProps')))
        and settings.get('finisherEnabled') then
        beginSlowMotion(e.attackId)
    end
end
local function applyThrowSpend()
    meter,S.decayElapsed,S.outOfCombatElapsed=0,0,0;spent=spent+1
    clearReservation()
    self:sendEvent('BrutalAdrenalineSpent',{source='throw'})
    syncArrestEffect(visible())
    return true
end
local function canReserveThrow()
    return settings.get('adrenalineEnabled') and not types.Actor.isDead(self)
        and meter>=C.CAPACITY and not pendingKick and not pendingThrow and not reservationSpent()
end
local function spendThrow()
    return canReserveThrow() and applyThrowSpend()
end
local function reserveThrow(id)
    if not canReserveThrow() or type(id)~='number' or id<1 or id%1~=0 or id>9007199254740991 then return false end
    clearReservation()
    pendingThrow=id
    return true
end
local function throwResolved(e)
    if not pendingThrow or e.throwId~=pendingThrow then return end
    pendingThrow=nil
    if e.released==true and settings.get('adrenalineEnabled') and not types.Actor.isDead(self) then
        applyThrowSpend()
    end
end
local function isReady()
    return meter>=C.CAPACITY and not pendingKick and not pendingThrow and not reservationSpent()
end
return {
    interfaceName='BrutalAdrenaline',
    interface={version=10,bonus=function() self:sendEvent('BrutalAdrenalineBonus',{}) end,fill=fill,
        isReady=isReady,isActive=function() return slowActive or slowAttackId~=nil or clashActive end,
        getPhase=function()
            if slowActive then return 'slow'
            elseif clashActive then return 'clash'
            elseif slowAttackId~=nil then return 'slow_pending'
            elseif isReady() then return 'ready'
            else return 'charging' end
        end,
        canSuperKick=canSuperKick,reserveSuperKick=reserveSuperKick,spendThrow=spendThrow,reserveThrow=reserveThrow,
        cancelThrow=function(id) throwResolved({throwId=id,released=false}) end,status=function()
        local now=core.getSimulationTime()
        local aggressive=isAggressive()
        return {amount=meter,capacity=C.CAPACITY,ready=isReady(),apiAvailable=available,
            superKickPending=pendingKick,superKicks=superKicks,rejectedKicks=rejectedKicks,lastKickId=lastKickId,
            token=available and query(self) or '',gains=gains,spent=spent,hudVisible=hud.isVisible(),
            fxVisible=fx.isVisible(),decayElapsed=S.decayElapsed,decayInterval=C.DECAY_INTERVAL,
            inCombat=inCombat(),outOfCombatElapsed=S.outOfCombatElapsed,
            outOfCombatGrace=C.OUT_OF_COMBAT_GRACE,outOfCombatInterval=C.OUT_OF_COMBAT_INTERVAL,
            arrestDeferred=arrestEffectState==true,
            decayAmount=C.DECAY_AMOUNT,mode=aggressive and 'aggressive' or 'classic',
            gainRate=settings.get('adrenalineGainRate'),penalties=penaltyMode(),
            tempo=aggressive and S.tempo or 1,
            lullActive=aggressive and inCombat() and meter<C.CAPACITY
                and not (clinchActive() or (combatActionActive(false) and S.actionPauseElapsed<C.ACTION_PAUSE_CAP))
                and (now-S.lastHitLandedAt)>=C.LULL_GRACE,
            fullLocked=inCombat() and meter>=C.CAPACITY,
            actionPaused=inCombat() and (clinchActive() or (combatActionActive(false) and S.actionPauseElapsed<C.ACTION_PAUSE_CAP)),
            actionPauseElapsed=S.actionPauseElapsed,
            actionPauseCap=C.ACTION_PAUSE_CAP,
            strikeCommitted=strikeCommitted(),
            healLocked=now<S.healLockoutUntil,
            dmgLossTotal=S.dmgLossTotal,healLossTotal=S.healLossTotal,clinchLossTotal=S.clinchLossTotal,lullLossTotal=S.lullLossTotal,
            perfectBlocks=perfectBlocks,
            slowPending=slowAttackId~=nil and not slowActive,slowActive=slowActive,slowStarted=slowStarted,slowEnded=slowEnded,
            slowDelay=C.SLOW_DELAY,slowDuration=C.SLOW_DURATION,slowFactor=C.SLOW_FACTOR}
    end},
    eventHandlers={BrutalDamagingHit=damaged,BrutalMeleeResolved=resolved,
        BrutalProjectileFinisher=projectileFinisher,
        BrutalSuperKickResolved=superKickResolved,
        BrutalObjectThrowResolved=throwResolved,
        BrutalAdrenalineFill=function() fill() end,
        BrutalClinchAdrenaline=clinchAdrenaline,
        -- Environmental kick that drops an opponent over a ledge or into an obstacle.
        BrutalAdrenalineBonus=function(e)
            if settings.get('adrenalineEnabled') and not types.Actor.isDead(self) then
                add(C.CAPACITY*C.BONUS_SHARE*weakTargetFactor(e and e.target)*gainRate())
            end
        end,
        BrutalAdrenalineKill=function(e)
            if not settings.get('adrenalineEnabled') or types.Actor.isDead(self) then return end
            local target=e and e.target
            if not target or not target:isValid() or not types.Actor.objectIsInstance(target) then return end
            local id=target.id
            if id and seenKills[id] then return end
            if id then
                seenKills[id]=true;killOrder[#killOrder+1]=id
                if #killOrder>64 then seenKills[table.remove(killOrder,1)]=nil end
            end
            local bonus=e.groundFinisher==true and C.GROUND_FINISHER_KILL_BONUS or C.KILL_BONUS
            local wf=weakTargetFactor(target)
            add(bonus*wf*gainRate())
            local now=core.getSimulationTime()
            if isWeakCritter(target) then
                if now-S.critterLastKillAt>C.CRITTER_DR_RESET then S.critterKills=0 end
                S.critterKills=S.critterKills+1
                S.critterLastKillAt=now
            end
            S.lastHitLandedAt=now
            S.actionPauseElapsed=0
        end,
        BrutalPerfectShieldBlock=perfectBlock,
        BrutalAdrenalineInterrupted=function(e)
            if not settings.get('adrenalineEnabled') or types.Actor.isDead(self) then return end
            local amount=type(e)=='table' and type(e.penalty)=='number' and e.penalty or 20
            if amount>0 then
                deduct(amount)
                clearReservation()
                syncArrestEffect(visible())
            end
        end,
        BrutalFinisherConfirmed=confirmedFinisher,
        BrutalAdrenalineSlowMotionStarted=function(e)
            if not settings.get('adrenalineEnabled') or not settings.get('finisherEnabled') then
                cancelSlowMotion('disabled')
                return
            end
            if e and e.mode=='clash' then clashActive=true;return end
            if e and e.attackId==slowAttackId then
                clashActive=false
                slowActive=true;slowStarted=slowStarted+1
            end
        end,
        BrutalAdrenalineSlowMotionEnded=function(e)
            if e and e.mode=='clash' then clashActive=false;return end
            if e and e.attackId==slowAttackId then slowAttackId,slowActive=nil,false;slowEnded=slowEnded+1 end
        end,
        BrutalAdrenalineSlowMotionRejected=function(e)
            if e and e.attackId==slowAttackId then slowAttackId,slowActive=nil,false end
        end,
    },
    engineHandlers={
        onUpdate=update,
        -- Console: "adrenaline" fills the gauge, "adrenaline 0".."adrenaline 100" sets it (the
        -- engine forwards these to Lua); luap: I.BrutalAdrenaline.fill(amount).
        onConsoleCommand=function(mode,command)
            local amount=mode=='' and command:lower():match('^%s*adrenaline%s*(%d*)%s*$')
            if not amount then return end
            if fill(amount~='' and tonumber(amount) or nil) then
                ui.printToConsole(('Adrenaline %d/%d'):format(meter,C.CAPACITY),ui.CONSOLE_COLOR.Success)
            elseif not settings.get('adrenalineEnabled') then
                ui.printToConsole('Adrenaline: disabled in settings',ui.CONSOLE_COLOR.Error)
            else
                ui.printToConsole('Adrenaline: the player is dead',ui.CONSOLE_COLOR.Error)
            end
        end,
        onFrame=function(dt)
            if not settings.get('adrenalineEnabled') then disable();return end
            if not settings.get('finisherEnabled') then clearReservation() end
            if not settings.get('superKickEnabled') then pendingKick=nil end
            if not settings.get('finisherEnabled') then cancelSlowMotion('disabled') end
            applyGameTimeSkip()
            -- Menus may pause simulation updates, so cancel and hide here too.
            local show=visible()
            if not show then
                local weapon=types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedRight)
                if not reservationProtected(weapon,true) then clearReservation() end
                cancelSlowMotion('hidden')
            end
            hud.draw(meter,C.CAPACITY,hudVisible(),core.getRealTime())
            if settings.get('adrenalineFxEnabled') then fx.draw(meter>=C.CAPACITY,show,core.getSimulationTime(),dt)
            else fx.destroy() end
            syncArrestEffect(show)
        end,
        -- A save between contact and its queued receipt must not duplicate a
        -- reserved charge. Pending attacks themselves are transient on reload.
        onSave=function()
            return {amount=(pendingKick or reservationSpent()) and 0 or meter,decayElapsed=S.decayElapsed,
                outOfCombatElapsed=S.outOfCombatElapsed,throwId=pendingThrow}
        end,
        onLoad=function(data)
            pendingKick,lastKickId=nil,nil
            pendingThrow=data and type(data.throwId)=='number' and data.throwId==data.throwId and data.throwId or nil
            loadingThrow=pendingThrow~=nil
            superKicks,rejectedKicks=0,0
            clearReservation(true)
            cancelSlowMotion('load')
            clearTransientCombatState()
            S.dmgLossTotal,S.healLossTotal,S.clinchLossTotal,S.lullLossTotal=0,0,0,0
            local value=data and data.amount or 0
            meter=type(value)=='number' and value==value and math.max(0,math.min(C.CAPACITY,value)) or 0
            local decay=data and data.decayElapsed or 0
            S.decayElapsed=type(decay)=='number' and decay==decay and math.max(0,math.min(C.DECAY_INTERVAL,decay)) or 0
            local ooc=data and data.outOfCombatElapsed or 0
            S.outOfCombatElapsed=type(ooc)=='number' and ooc==ooc and math.max(0,math.min(C.OUT_OF_COMBAT_GRACE,ooc)) or 0
            S.lastHitLandedAt=core.getSimulationTime()
            S.prevGameTime,S.prevSimTime=core.getGameTime(),S.lastHitLandedAt
            gains,spent,serial=0,0,0
            slowStarted,slowEnded=0,0
            seen,seenOrder={},{}
            seenBlocks,blockOrder,perfectBlocks={},{},0
            seenFinishers,finisherOrder={},{}
            seenSuperKicks,superKickOrder={},{}
            seenKills,killOrder={},{}
            hud.destroy()
            fx.destroy()
            arrestEffectState=nil
            syncArrestEffect(visible())
        end,
    },
}
