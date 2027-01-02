local settings=require('scripts.brutal_morrowind.settings')
-- Dark Messiah's sword-versus-sword contest. Native combat owns the pair and
-- counts actual, rebound Attack button edges; Lua supplies the effects/reward.
local self=require('openmw.self')
local core=require('openmw.core')
local types=require('openmw.types')
local animation=require('openmw.animation')
local camera=require('openmw.camera')
local I=require('openmw.interfaces')
local fx=require('scripts.brutal_morrowind.clinch_fx')
local materialUtil=require('scripts.brutal_morrowind.material_util')
local util=require('openmw.util')
local headLoaded,head=pcall(require,'scripts.brutal_assets.clinch_head')
local configuredMode=nil
local awarded,lastResult=0,nil
local wins,losses,cancels=0,0,0
local getState=types.Actor.getSwordClinchState
local configure=types.Actor.configureSwordClinch
local cancel=types.Actor.cancelSwordClinch
local available=getState~=nil and configure~=nil and cancel~=nil
-- Original animation and timing. In Risk & Aggression mode entry clicks are ignored,
-- click requirements scale with opponent strength/skill, and cooldowns/stamina prevent farming.
local DURATION,DISTANCE=43/30,44*1.84265547703229
local AGGRESSIVE_CFG={enabled=true,requiredClicks=4,duration=DURATION,distance=DISTANCE,
    cooldownPerTarget=15,globalCooldown=6,entryGrace=.22,minStamina=.15,staminaCost=.12,
    scaleClicks=true,scaleLossDamage=true}
local CLASSIC_CFG={enabled=true,requiredClicks=3,duration=DURATION,distance=DISTANCE,
    cooldownPerTarget=10,globalCooldown=4,entryGrace=0,minStamina=0,staminaCost=0,
    scaleClicks=false,scaleLossDamage=false}
local function visible()
    local fightingOk = types.Player.getControlSwitch(self,types.Player.CONTROL_SWITCH.Fighting)
        or (I.BrutalQuickLootCompat and I.BrutalQuickLootCompat.isHudOpen())
    return settings.get('clinchEnabled') and not types.Actor.isDead(self) and not I.UI.getMode()
        and types.Player.getControlSwitch(self,types.Player.CONTROL_SWITCH.Controls)
        and fightingOk
end
-- Spear and staff, and the daggers, play their own Dark Messiah contest and camera.
local function headClips()
    local weapon=types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedRight)
    if weapon and types.Weapon.objectIsInstance(weapon) then
        local kind=types.Weapon.record(weapon).type
        if (kind==types.Weapon.TYPE.SpearTwoWide or kind==types.Weapon.TYPE.BluntTwoWide) and head.staff then return head.staff,-.14 end
        if kind==types.Weapon.TYPE.ShortBladeOneHand and head.dagger then return head.dagger end
        local paired=kind==types.Weapon.TYPE.LongBladeTwoHand or kind==types.Weapon.TYPE.AxeTwoHand
            or kind==types.Weapon.TYPE.BluntTwoClose
        return head, paired and .24 or nil
    end
    return head
end
local appliedPitch,appliedYaw,appliedRoll=0,0,0
local function applyHead(p,y,r)
    local dp,dy,dr=p-appliedPitch,y-appliedYaw,r-appliedRoll
    if dp~=0 then camera.setExtraPitch(camera.getExtraPitch()+dp) end
    if dy~=0 then camera.setExtraYaw(camera.getExtraYaw()+dy) end
    if dr~=0 then camera.setExtraRoll(camera.getExtraRoll()+dr) end
    appliedPitch,appliedYaw,appliedRoll=p,y,r
end
local function headMotion(state)
    if not headLoaded or camera.getMode()~=camera.MODE.FirstPerson then applyHead(0,0,0);return end
    local clips,gripPitch=headClips()
    local clip=clips[state.group]
    if not clip or not clip.frames or #clip.frames<1 then applyHead(0,0,0);return end
    local position=math.max(0,math.min(#clip.frames-1,state.elapsed*clip.fps))
    local lo=math.floor(position)+1
    local a,b=clip.frames[lo],clip.frames[math.min(lo+1,#clip.frames)]
    local f=position-math.floor(position)
    local pitch,yaw,roll=a[1]+(b[1]-a[1])*f,a[2]+(b[2]-a[2])*f,a[3]+(b[3]-a[3])*f
    if state.group=='brutal_clinch' then
        -- Ease the authored clinch camera lean in from zero so entering from a mid-swing
        -- or parry never snaps on frame 0.
        local entry=math.max(0,math.min(1,state.elapsed/.18))
        entry=entry*entry*(3-2*entry)
        pitch,yaw,roll=pitch*entry,yaw*entry,roll*entry
    end
    -- Track our applied contribution so paused/zero-dt frames never double-accumulate
    -- extra camera angles when omw/camera/camera.lua skips its onUpdate reset.
    local gripOffset=0
    if gripPitch then
        -- Follow the grip during the contest and ease back into the authored
        -- camera on either exit.
        local t=state.group=='brutal_clinch' and state.elapsed/.22
            or 1-state.elapsed/.5
        t=math.max(0,math.min(1,t))
        gripOffset=gripPitch*t*t*(3-2*t)
        if state.group~='brutal_clinch' then
            local held=clips.brutal_clinch
            local last=held and held.frames and held.frames[#held.frames]
            if last then
                local progress=math.max(0,math.min(1,state.elapsed/.18))
                progress=progress*progress*(3-2*progress)
                pitch=last[1]+(pitch-last[1])*progress
                yaw=last[2]+(yaw-last[2])*progress
                roll=last[3]+(roll-last[3])*progress
            end
        end
    end
    applyHead(pitch+gripOffset,yaw,roll)
end
-- Short irregular bursts where the rendered blades cross, while neither side has
-- won. Only simulation time counts, so menus and pause hold them.
local sparkClinch,sparkMetal,sparkDelay=nil,false,0
local function heldWeapon(actor)
    local item=types.Actor.getEquipment(actor,types.Actor.EQUIPMENT_SLOT.CarriedRight)
    return item and types.Weapon.objectIsInstance(item) and item or nil
end
-- A spear or halberd meets the other blade on its haft. Its name only describes the head.
local function meetsOnHaft(weapon)
    return types.Weapon.record(weapon).type==types.Weapon.TYPE.SpearTwoWide
end
local function metalBlades(opponent)
    local own=heldWeapon(self)
    local other=opponent and opponent:isValid() and heldWeapon(opponent)
    if not own or not other or meetsOnHaft(own) or meetsOnHaft(other) then return false end
    -- Neither blade may be nonmetal; one recognised metal name is enough.
    return materialUtil.isMetalWeaponClash(own,other.recordId)
        or materialUtil.isMetalWeaponClash(other,own.recordId)
end
local function clinchSparks(dt)
    if type(types.Actor._getSwordClinchContact)~='function' or not types.Actor._isSwordClinchActive(self)
        or not settings.get('sparkEffects') or not visible() then return end
    local s=getState(self)
    if s.phase~='align' and s.phase~='contest' then return end
    if sparkClinch~=s.id then
        sparkClinch,sparkMetal=s.id,metalBlades(s.opponent)
        sparkDelay=0 -- The first burst waits for an actual blade contact.
    end
    if not sparkMetal then return end
    sparkDelay=sparkDelay-dt
    if sparkDelay>0 then return end
    local contact=types.Actor._getSwordClinchContact(self,s.id)
    if not contact then return end
    sparkDelay=.1+.15*math.random()
    core.sendGlobalEvent('BrutalImpact',{actor=self,kind='sparks',position=contact,
        direction=util.vector3(math.random()-.5,math.random()-.5,1):normalize(),
        woundKind='weapon_clinch',clinchId=s.id,contactExact=true,intensity=.25+.25*math.random()})
end
return {
    interfaceName='BrutalClinch',
    interface={version=3,isActive=function()
        return available and types.Actor._isSwordClinchActive(self)
    end,isLosing=function()
        if not available then return false end
        if type(types.Actor._isSwordClinchLosing)=='function' then
            return types.Actor._isSwordClinchLosing(self)
        end
        if not types.Actor._isSwordClinchActive(self) then return false end
        return getState(self).phase=='lose'
    end,isBusy=function()
        if not available then return false end
        local s=getState(self)
        return s.active==true or s.pending==true
    end,status=function()
        local s=available and getState(self) or {active=false,phase='idle'}
        s.available=available;s.configured=configuredMode~=nil;s.mode=configuredMode
        s.wins=wins;s.losses=losses;s.cancels=cancels;s.lastReceipt=lastResult
        s.blur=fx.status().weight
        s.progress=math.min(1,(s.clicks or 0)/math.max(1,s.requiredClicks or 4))
        return s
    end},
    eventHandlers={BrutalClinchResolved=function(e)
        if not settings.get('clinchEnabled') or not available or not e or e.id==nil then return end
        local s=getState(self)
        -- Reward the native receipt once, including after the player's short
        -- exit while the opponent is still playing its genuine lost recoil.
        if s.lastResultId~=e.id or s.lastResult~=e.result or lastResult==e.id then return end
        lastResult=e.id
        if e.result=='win' then
            wins=wins+1
            if awarded~=e.id and I.BrutalAdrenaline then
                awarded=e.id;self:sendEvent('BrutalClinchAdrenaline',{result='win',target=e.opponent})
            end
        elseif e.result=='lose' then
            losses=losses+1
            if awarded~=e.id and I.BrutalAdrenaline then
                awarded=e.id;self:sendEvent('BrutalClinchAdrenaline',{result='lose',target=e.opponent})
            end
        elseif e.result=='cancel' then cancels=cancels+1 end
    end},
    engineHandlers={
        onUpdate=function(dt)
            if dt>0 then
                appliedPitch,appliedYaw,appliedRoll=0,0,0
                if available then clinchSparks(dt) end
            end
        end,
        onFrame=function()
            if not available then return end
            if not settings.get('clinchEnabled') then
                if configuredMode~=nil then configure(self,{enabled=false});cancel(self);configuredMode=nil end
                applyHead(0,0,0)
                fx.destroy();return
            end
            local mode=settings.get('adrenalineMode')=='classic' and 'classic' or 'aggressive'
            if configuredMode~=mode and animation.hasGroup(self,'brutal_clinch') then
                configure(self,mode=='classic' and CLASSIC_CFG or AGGRESSIVE_CFG)
                configuredMode=mode
            end
            local s=getState(self)
            local show=visible()
            if s.active and show then headMotion(s) else applyHead(0,0,0) end
            if settings.get('clinchFxEnabled') then fx.draw(s,show) else fx.destroy() end
        end,
        onLoad=function()
            if available then cancel(self) end
            configuredMode=nil;awarded,lastResult=0,nil;wins,losses,cancels=0,0,0
            appliedPitch,appliedYaw,appliedRoll=0,0,0
            sparkClinch=nil
            fx.destroy()
        end,
    },
}
