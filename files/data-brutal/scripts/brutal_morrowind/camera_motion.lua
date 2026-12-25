-- Dark Messiah's first-person camera motion (player_head_mvt, mm_headbobbing).
-- Movement: the walk/run clip of the 8-way movement direction, the sprint clip and the
-- landing tilt, blended like DM's single head entity (optional, on by default).
-- DM adds these clips to an eye that already rides its body's head. Here the engine
-- puts the eye on the visible torso, so its steps, crouch and sprint bob come from
-- that body; the movement clips add only their head turns (strafe roll, backward
-- pitch, landing). Their translation (up to 17 units sideways while sprinting, on a
-- clock of its own) would swing the view across a torso that does not sway.
-- Actions: the head clip DM plays with each arm action (kicks, parries, charged swings,
-- rushes, draws...), found between the text keys of the playing arm group, so it
-- follows re-timed groups. The clinch keeps its own curve in clinch.lua.
local self=require('openmw.self')
local core=require('openmw.core')
local types=require('openmw.types')
local camera=require('openmw.camera')
local animation=require('openmw.animation')
local util=require('openmw.util')
local I=require('openmw.interfaces')
local settings=require('scripts.brutal_morrowind.settings')
local loaded,data=pcall(require,'scripts.brutal_assets.camera_head')
if not loaded or type(data)~='table' or not data.clips then data=nil end

local FADE=.2 -- Source sequence transition
local LAND_AIR=.3 -- Airborne at least this long before a landing plays its clip
local GROUND_FINISHER='brutal_ground_finisher'
local BACKSTAB_OUT='brutal_backstab_out'
local IMPALE_SWORD='brutal_impale_sword'
local DAGGER_THROW='brutal_dagger_throw'
local DIRECTIONS={'N','NE','E','SE','S','SW','W','NW'}
local ZERO={0,0,0,0,0,0}

-- The spear uses the same action mixer as the imported head layers. Each
-- curve segment runs between two arm text keys, so weapon speed, an
-- interrupted combo and a held charge all use the actual game clock.
-- Amplitudes follow DM's own staff thrust (bigslash_staff_B_out: -14 pitch,
-- -20 roll into the drive, +15 pitch rebound) and shield bash (-19/-17 in
-- .13 s), with the pitch sign turned so that the drive dips the eye into
-- the line instead of lifting it off the target (DM's negative pitch looks
-- up): the chamber cocks the head back, the drive dives into the line,
-- contact adds a short kick, then the head rebounds and settles.
-- Values: pitch, yaw, roll in degrees; x right, y forward, z up eye offset.
-- The eye offset stays zero: the arm KF already carries the eye and the arms
-- together on the lunge, and moving the eye alone toward the arms pushes the
-- front hand below the bottom edge of the view. The pitch never looks up for
-- the same reason. Pitch and yaw stay small (2-4 and 1-2 degrees): the arms do
-- not follow these camera extras, so a large pitch or yaw lifts the front hand
-- and swings the point off the aim on screen. Roll turns about the line of
-- sight, keeps the point on the aim and carries most of the impact.
local function addSpearHeadMotion(set, clips)
    local function add(group, from, to, a, b, shape)
        local name='spear_'..group..'_'..from
        local frames={}
        for i=0,12 do
            local u=i/12
            local w
            if shape=='drive' then w=u*u*(2.6-1.6*u)          -- fastest at contact
            elseif shape=='snap' then w=1-(1-u)^3             -- immediate kick
            else w=u*u*(3-2*u) end
            local frame={0,0,0,0,0,0}
            for k=1,3 do frame[k]=math.rad(a[k]+(b[k]-a[k])*w) end
            for k=4,6 do frame[k]=a[k]+(b[k]-a[k])*w end
            frames[#frames+1]=frame
        end
        clips[name]={fps=12,loop=false,frames=frames}
        set[#set+1]={start=group..' '..from,stop=group..' '..to,clip=name,duration=1}
    end
    -- Directional head commitment matching each chamber's strike line.
    -- Roll carries the shoulder drive without pulling the point off-aim.
    local quick={
        fasta={cock={-0.35,-0.25,0.85,0,0,0},drive={1.9,0.35,-2.3,0,0,0},kick={3.4,0.55,-3.6,0,0,0},rebound={0.6,0,0.30,0,0,0}},
        fastb={cock={-0.55, 0.25,1.35,0,0,0},drive={2.2,-0.45,-2.6,0,0,0},kick={3.8,-0.65,-4.0,0,0,0},rebound={0.7,0,0.35,0,0,0}},
        fastc={cock={ 0.45,-0.35,-0.95,0,0,0},drive={1.6,0.45,-2.4,0,0,0},kick={3.1,0.65,-3.8,0,0,0},rebound={0.5,0,0.25,0,0,0}},
        fastd={cock={-0.25,-0.45,1.25,0,0,0},drive={2.0,0.55,-2.8,0,0,0},kick={3.7,0.75,-4.3,0,0,0},rebound={0.7,0,0.40,0,0,0}},
        fastloopa={cock={0.35,0.20,-0.75,0,0,0},drive={1.8,-0.30,-2.4,0,0,0},kick={3.4,-0.45,-3.8,0,0,0},rebound={0.6,0,0.30,0,0,0}},
    }
    for _,group in ipairs({'fasta','fastloopa','fastb','fastc','fastd'}) do
        local q=quick[group]
        add(group,'start','plant',ZERO,q.cock)
        add(group,'plant','thrust hit',q.cock,q.drive,'drive')
        add(group,'thrust hit','weight forward',q.drive,q.kick,'snap')
        add(group,'weight forward','settle end',q.kick,q.rebound)
        add(group,'settle end','stop',q.rebound,ZERO)
    end
    -- Charged: deep coiled draw-back, taut hold breath, then heavy piercing lunge.
    -- Apply identically to both moving ('thrust') and standing ('neutral') charges.
    local charged={0.6,-1.6,4.2,0,0,0}
    local inhale={0.4,-1.85,4.7,0,0,0}
    local drive={2.8,2.0,-8.2,0,0,0}
    local kick={3.6,2.3,-10.0,0,0,0}
    local rebound={0.6,-1.1,-2.6,0,0,0}
    for _,group in ipairs({'thrust','neutral'}) do
        add(group,'start','max attack',ZERO,charged)
        add(group..' hold','start','breath',charged,inhale)
        add(group..' hold','breath','stop',inhale,charged)
        add(group,'plant','hit',charged,drive,'drive')
        add(group,'hit','weight forward',drive,kick,'snap')
        add(group,'weight forward','settle end',kick,rebound)
        add(group,'settle end','large follow stop',rebound,ZERO)
    end
end
local okImpulse, nativeImpulse = pcall(require, 'scripts.brutal_morrowind.native_impulse')
local function addSpearRushHeadMotion(sets, clips)
    local rush={}
    local function add(name, from, to, a, b, shape)
        local key='spear_rush_'..name
        local frames={}
        for i=0,12 do
            local u=i/12
            local w
            if shape=='drive' then w=u*u*(2.6-1.6*u)
            elseif shape=='snap' then w=1-(1-u)^3
            else w=u*u*(3-2*u) end
            local frame={0,0,0,0,0,0}
            for k=1,3 do frame[k]=math.rad(a[k]+(b[k]-a[k])*w) end
            for k=4,6 do frame[k]=a[k]+(b[k]-a[k])*w end
            frames[#frames+1]=frame
        end
        clips[key]={fps=12,loop=false,frames=frames}
        rush[#rush+1]={start=from,stop=to,clip=key,duration=1}
    end
    -- Whole-body forward & downward torso commitment (x, y_forward, z_up in
    -- slots 4..6) so the eye and shoulders surge forward while keeping the
    -- entire outstretched right arm visibly extended in front of the player.
    local coil={1.2,-2.5,4.5,-1.0,3.5,-2.8}
    local drive={4.2,3.0,-11.5,2.2,8.5,-7.5}
    local kick={5.4,3.6,-13.5,2.6,10.5,-9.0}
    local hold={3.4,2.2,-9.8,2.0,8.0,-7.0}
    add('coil','start','swing',ZERO,coil)
    add('drive','swing','hit2',coil,drive,'drive')
    add('kick','hit2','hold start',drive,kick,'snap')
    add('hold','hold start','hold end',kick,hold)
    add('return','hold end','stop',hold,ZERO)
    sets.brutal_rush=rush
end
if data and data.sets and data.sets.brutal_fp_spear then
    addSpearHeadMotion(data.sets.brutal_fp_spear.weapononehand, data.clips)
    addSpearRushHeadMotion(data.sets.brutal_fp_spear, data.clips)
end
if okImpulse and nativeImpulse and nativeImpulse.available and I.AnimationController then
    -- Carry real sprint momentum into the spear rush lunge so starting the
    -- attack never feels like slamming on the brakes.
    I.AnimationController.addTextKeyHandler('brutal_rush', function(_, key)
        if key ~= 'start' and key ~= 'swing' then return end
        if not settings.get('enabled') or not settings.get('movementEnabled')
            or settings.get('firstPersonAnimations') ~= 'darkMessiah' then return end
        if I.UI.getMode() or types.Actor.isDead(self) or types.NPC.isWerewolf(self)
            or not types.Actor.isOnGround(self) or types.Actor.isSwimming(self)
            or types.Actor.isHeldByNpc(self) or types.Actor.getKnockedDown(self)
            or (I.BrutalClinch and I.BrutalClinch.isActive()) then return end
        local weapon = types.Actor.getEquipment(self, types.Actor.EQUIPMENT_SLOT.CarriedRight)
        if not weapon or not types.Weapon.objectIsInstance(weapon)
            or types.Weapon.record(weapon).type ~= types.Weapon.TYPE.SpearTwoWide then return end
        local forward = self.rotation * util.vector3(0, 1, 0)
        forward = util.vector3(forward.x, forward.y, 0)
        if forward:length() < 1e-3 then return end
        forward = forward:normalize()
        nativeImpulse.apply(self, forward * (key == 'start' and 220 or 360))
    end)
end

-- Two-handed swords, battle axes and warhammers: a subtle over-the-back draw
-- weight shift (without the 1H flourish sway) and torso inertia on wide fast swings.
local function addPairedHeadMotion(set, clips, tag)
    if not set then return end
    local function add(name, from, to, a, b, shape)
        local key='paired_'..tag..'_'..name
        local frames={}
        for i=0,12 do
            local u=i/12
            local w
            if shape=='drive' then w=u*u*(2.5-1.5*u)
            elseif shape=='out' then w=1-(1-u)*(1-u)
            else w=u*u*(3-2*u) end
            local frame={0,0,0,0,0,0}
            for k=1,3 do frame[k]=math.rad(a[k]+(b[k]-a[k])*w) end
            for k=4,6 do frame[k]=a[k]+(b[k]-a[k])*w end
            frames[#frames+1]=frame
        end
        clips[key]={fps=12,loop=false,frames=frames}
        set[#set+1]={start=from,stop=to,clip=key,duration=1}
    end
    -- Clean over-the-back draw: slight reach right, then a single weighty settle.
    local reach={-0.6,0.9,1.2,0,0,0}
    local settle={1.0,-0.4,-1.0,0,0,0}
    add('equip_reach','equip start','equip attach',ZERO,reach)
    add('equip_pull','equip attach','equip catch',reach,settle)
    add('equip_settle','equip catch','equip stop',settle,ZERO)
    if tag=='2c' then
        add('unequip_release','unequip start','unequip release',ZERO,settle)
        add('unequip_stow','unequip release','unequip detach',settle,reach)
        add('unequip_return','unequip detach','unequip stop',reach,ZERO)
    end
    -- Heavy two-handed fast chain: anticipation counter-roll -> committed cut drive -> settle.
    local fast={
        fasta={hit='slashright hit',antic={-0.6,1.1,1.8,0,0,0},drive={1.6,-2.2,-4.4,0,0,0}},
        fastb={hit='slash hit',antic={-0.6,-1.1,-1.8,0,0,0},drive={1.5,2.2,4.4,0,0,0}},
        fastc={hit='slashright hit',antic={-1.0,1.0,1.6,0,0,0},drive={2.2,-1.9,-4.6,0,0,0}},
        fastd={hit='slash hit',antic={0.9,-1.0,-1.6,0,0,0},drive={-1.2,2.1,4.2,0,0,0}},
        faste={hit='slashright hit',antic={-0.7,1.1,1.8,0,0,0},drive={1.8,-2.1,-4.5,0,0,0}},
    }
    for name,cfg in pairs(fast) do
        add(name..'_antic',name..' start',name..' swing',ZERO,cfg.antic)
        add(name..'_drive',name..' swing',name..' '..cfg.hit,cfg.antic,cfg.drive,'drive')
        add(name..'_follow',name..' '..cfg.hit,name..' stop',cfg.drive,ZERO,'out')
    end
end
local function addWeaponThrowHeadMotion(baseSet, clips)
    if not baseSet then return end
    local function add(group, tag, from, to, a, b, shape)
        local key='weapon_throw_'..tag
        local frames={}
        for i=0,12 do
            local u=i/12
            local w
            if shape=='drive' then w=u*u*(2.6-1.6*u)
            elseif shape=='out' then w=1-(1-u)*(1-u)
            else w=u*u*(3-2*u) end
            local frame={0,0,0,0,0,0}
            for k=1,3 do frame[k]=math.rad(a[k]+(b[k]-a[k])*w) end
            for k=4,6 do frame[k]=a[k]+(b[k]-a[k])*w end
            frames[#frames+1]=frame
        end
        clips[key]={fps=12,loop=false,frames=frames}
        baseSet[group]=baseSet[group] or {}
        baseSet[group][#baseSet[group]+1]={start=from,stop=to,clip=key,duration=1}
    end
    -- Windup leans back & right with coiled tension; throw commits forward with a strong
    -- body lunge (y: -3.0 -> +5.5u), shoulder-whip roll (+3.2 -> -5.5 deg) and front-foot drop.
    local windup={-1.8, 1.4,  3.2,  1.2, -3.0,  0.5}
    local lunge ={ 3.8,-1.8, -5.5, -1.2,  5.5, -2.2}
    local settle={ 1.0,-0.4, -1.2,  0.0,  1.0, -0.4}
    add('brutal_grab_weapon',  'raise',  'raise start', 'raise stop', ZERO,   windup, 'smooth')
    add('brutal_throw_weapon', 'drive',  'start',       'release',    windup, lunge,  'drive')
    add('brutal_throw_weapon', 'follow', 'release',     'recover',    lunge,  settle, 'out')
    add('brutal_throw_weapon', 'stop',   'recover',     'stop',       settle, ZERO,   'smooth')
end
if data and data.sets then
    if data.sets.brutal_fp then
        addWeaponThrowHeadMotion(data.sets.brutal_fp, data.clips)
    end
    if data.sets.brutal_fp_paired then
        addPairedHeadMotion(data.sets.brutal_fp_paired.weapontwohand, data.clips, '2c')
    end
    if data.sets.brutal_fp_paired_blunt then
        addPairedHeadMotion(data.sets.brutal_fp_paired_blunt.blunttwohand, data.clips, '2b')
    end
end

local function zeroPose(t)
    for k=1,6 do t[k]=0 end
    return t
end
local function copyPose(dst,src)
    for k=1,6 do dst[k]=src[k] end
    return dst
end
local sampleBuf={0,0,0,0,0,0}
local moveOut={0,0,0,0,0,0}
local actionBuf={0,0,0,0,0,0}
local joinBuf={0,0,0,0,0,0}
local mixOut={0,0,0,0,0,0}
local lastActionBuf={0,0,0,0,0,0}

local function sample(clip,t,out)
    local frames=clip.frames
    local n=#frames
    if n==1 then return frames[1] end
    local position=t*clip.fps
    if clip.loop then position=position%(n-1) else position=math.max(0,math.min(n-1,position)) end
    local i=math.floor(position)
    local a,b=frames[i+1],frames[math.min(i+2,n)]
    local f=position-i
    local dst=out or sampleBuf
    for k=1,6 do dst[k]=a[k]+(b[k]-a[k])*f end
    return dst
end
local function length(clip) return (#clip.frames-1)/clip.fps end
local function mix(a,b,w,out)
    local dst=out or mixOut
    for k=1,6 do dst[k]=a[k]+(b[k]-a[k])*w end
    return dst
end

-- Movement layer: one weight per clip, faded towards the current target.
-- The clip set is complete now. Keep its original iteration order when
-- blending, without matching every weapon and finisher name each frame.
local movementClips={}
if data then
    for name in pairs(data.clips) do
        if name:find('^@walk_') or name:find('^@run_') or name:find('^@megasprint_') then
            movementClips[#movementClips+1]=name
        end
    end
end
local weights,phases={},{}
local landing,landingTime,airborne=nil,0,0
local function currentGait()
    local stamina=I.BrutalStamina
    if not stamina then return nil end
    if stamina.getGait then return stamina.getGait() end
    return stamina.status().gait
end
local function movementTarget()
    local forward,side=self.controls.movement,self.controls.sideMovement
    if math.abs(forward)<.1 and math.abs(side)<.1 then return nil end
    if types.Actor.getCurrentSpeed(self)<1 then return nil end
    local gait=currentGait()
    if gait==3 and forward>.3 and math.abs(side)<=.3 and not self.controls.sneak then
        local weapon=types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedRight)
        local kind=weapon and types.Weapon.objectIsInstance(weapon) and types.Weapon.record(weapon).type
        if kind==types.Weapon.TYPE.SpearTwoWide or kind==types.Weapon.TYPE.BluntTwoWide then return '@megasprint_staff' end
        if kind==types.Weapon.TYPE.ShortBladeOneHand then return '@megasprint_daggers' end
        return '@megasprint_sword'
    end
    local running
    if gait then running=gait>=2 else running=self.controls.run end
    if self.controls.sneak then running=false end
    -- DM's 0..315 degree sectors: N forward, E right, S back, W left.
    local angle=math.atan2(side,forward)
    local sector=math.floor((angle/(math.pi/4))+.5)%8
    return (running and '@run_' or '@walk_')..DIRECTIONS[sector+1]
end
local function movementSample(dt)
    local grounded=types.Actor.isOnGround(self)
    local swimming=types.Actor.isSwimming(self)
    local target
    if grounded and not swimming then target=movementTarget() end
    -- The torso, hands and steps follow the animated stride, even when a
    -- Fortify effect lets a sprint cover more ground in each cycle.
    local cadence
    local total,out=0,zeroPose(moveOut)
    for _,name in ipairs(movementClips) do
        local w=weights[name] or 0
        if name==target or w>0 then
            w=name==target and math.min(1,w+dt/FADE) or math.max(0,w-dt/FADE)
            weights[name]=w
            if w>0 then
                cadence=cadence or types.Actor.getKineticCadence(self)
                phases[name]=(phases[name] or 0)+dt*cadence
                local s=sample(data.clips[name],phases[name],sampleBuf)
                for k=1,3 do out[k]=out[k]+s[k]*w end
                total=total+w
            else phases[name]=0 end
        end
    end
    if total>1 then for k=1,6 do out[k]=out[k]/total end end
    -- Landing after a real fall: jump_out_* tilts the view on its own clock.
    local ground=grounded or swimming
    if not ground then airborne=airborne+dt
    else
        if airborne>=LAND_AIR then
            local gait=currentGait()
            local moving=target~=nil
            landing=(gait==3 and moving) and '@jump_out_sprint' or (moving and (target:find('^@run_') and '@jump_out_run' or '@jump_out_walk')) or '@jump_out_idle'
            landingTime=0
        end
        airborne=0
    end
    if landing and data.clips[landing] then
        local clip=data.clips[landing]
        landingTime=landingTime+dt
        if landingTime>=length(clip) then landing=nil
        else
            local s=sample(clip,landingTime,sampleBuf)
            for k=1,6 do out[k]=out[k]+s[k] end
        end
    end
    return out
end

-- Action layer: the arm group playing now and its part between two text keys.
local function weaponKind(weapon)
    return weapon and types.Weapon.objectIsInstance(weapon) and types.Weapon.record(weapon).type
end
local function folder()
    local kind=weaponKind(types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedRight))
    local W=types.Weapon.TYPE
    local staff=kind==W.SpearTwoWide or kind==W.BluntTwoWide
    if kind==W.SpearTwoWide then return 'brutal_fp_spear' end
    if staff then return 'brutal_fp_staff' end
    if kind==W.LongBladeTwoHand then return 'brutal_fp_paired' end
    if kind==W.AxeTwoHand or kind==W.BluntTwoClose then return 'brutal_fp_paired_blunt' end
    local left=types.Actor.getEquipment(self,types.Actor.EQUIPMENT_SLOT.CarriedLeft)
    if left and types.Armor.objectIsInstance(left) and types.Armor.record(left).type==types.Armor.TYPE.Shield then
        return 'brutal_fp_shield'
    end
    -- Only two equipped short blades use the paired dagger head clips.
    if kind==W.ShortBladeOneHand and settings.get('dualWieldEnabled') and weaponKind(left)==W.ShortBladeOneHand then
        return 'brutal_fp_dagger'
    end
    return 'brutal_fp'
end
local function groupSample(group,parts,t)
    for _,part in ipairs(parts) do
        local s=animation.getTextKeyTime(self,group..': '..part.start)
        local e=animation.getTextKeyTime(self,group..': '..part.stop)
        if s and e and e>s and t>=s and t<=e then
            local clip=data.clips[part.clip]
            if clip then
                return sample(clip,math.min((t-s)/(e-s)*part.duration,length(clip)),actionBuf)
            end
        end
    end
    return nil
end
local actionGroups={}
local orderedActionSets={}
if data and data.sets then
    local base=data.sets.brutal_fp or {}
    for family,groups in pairs(data.sets) do
        local familyKeys,baseKeys={},{}
        for group in pairs(groups) do
            actionGroups[group]=true
            familyKeys[#familyKeys+1]=group
        end
        table.sort(familyKeys)
        if groups~=base then
            for group in pairs(base) do
                if not groups[group] then baseKeys[#baseKeys+1]=group end
            end
            table.sort(baseKeys)
        end
        local list={}
        for _,group in ipairs(familyKeys) do
            list[#list+1]={group=group,parts=groups[group]}
        end
        for _,group in ipairs(baseKeys) do
            list[#list+1]={group=group,parts=base[group]}
        end
        orderedActionSets[family]=list
    end
end
local function hasAction(times)
    for group in pairs(times) do
        if actionGroups[group] then return true end
    end
    return false
end
local function actionSample()
    -- Sample only the winning arm action. A charge underneath a jump, parry or
    -- kick must not add another turn, and the old sword head curves must stay out.
    local gaze=animation._getAttackView(self)
    if gaze then
        actionBuf[1],actionBuf[2],actionBuf[3],actionBuf[4],actionBuf[5],actionBuf[6]=gaze.x,gaze.y,gaze.z,0,0,0
        return actionBuf,'attack'
    end
    local sets=data.sets or {}
    -- Query the current groups once per frame. Keep the existing clip priority
    -- and text-key timing, including groups provided by replacement animations.
    local times=animation._getGroupTimes(self)
    if not hasAction(times) then return nil end
    local backstabTime=times[BACKSTAB_OUT]
    if backstabTime then
        local daggerSet=sets.brutal_fp_dagger or {}
        local parts=daggerSet[BACKSTAB_OUT]
        if parts then return groupSample(BACKSTAB_OUT,parts,backstabTime),'backstab' end
    end
    local daggerThrowTime=times[DAGGER_THROW]
    if daggerThrowTime then
        local daggerSet=sets.brutal_fp_dagger or {}
        local parts=daggerSet[DAGGER_THROW]
        if parts then return groupSample(DAGGER_THROW,parts,daggerThrowTime),'dagger_throw' end
    end
    local impaleTime=times[IMPALE_SWORD]
    local groundTime=times[GROUND_FINISHER]
    local family=folder()
    local set,base=sets[family] or {},sets.brutal_fp or {}
    if impaleTime then
        local parts=set[IMPALE_SWORD] or base[IMPALE_SWORD]
        if parts then return groupSample(IMPALE_SWORD,parts,impaleTime),'impale' end
    end
    if groundTime then
        -- The finisher starts from an armed hold. Sample its own active phase
        -- even while a charged attack is blending out underneath it.
        local parts=set[GROUND_FINISHER] or base[GROUND_FINISHER]
        local motion=parts and groupSample(GROUND_FINISHER,parts,groundTime)
        if motion then
            -- The body layer carries the rig down. Frame the sword's close
            -- grip without exposing the upper ends of the first-person sleeves.
            local polearm=family=='brutal_fp_staff' or family=='brutal_fp_spear'
            local weight=0
            if not polearm then
                local stop=animation.getTextKeyTime(self,GROUND_FINISHER..': stop')
                local fade=stop and math.max(0,math.min(1,math.min(groundTime,stop-groundTime)/.30)) or 0
                weight=fade*fade*(3-2*fade)
            end
            actionBuf[1]=motion[1]*(polearm and .85 or .55)
            actionBuf[2]=motion[2]*.55
            actionBuf[3]=motion[3]
            actionBuf[4]=motion[4]*.45
            actionBuf[5]=motion[5]*.45+6*weight
            actionBuf[6]=motion[6]*.45-10*weight
            return actionBuf,'ground'
        end
    end
    local ordered=orderedActionSets[family] or orderedActionSets.brutal_fp
    if ordered then
        for i=1,#ordered do
            local entry=ordered[i]
            local t=times[entry.group]
            if t then
                local motion=groupSample(entry.group,entry.parts,t)
                if motion then return motion,false end
            end
        end
    end
    return nil
end

local current={0,0,0,0,0,0}
local applied={0,0,0,0,0,0}
local actionWeight,focusedAction=0,false
local pulseState=nil
local transientActive=false
local function resetTransientState()
    for k in pairs(weights) do weights[k]=nil end
    for k in pairs(phases) do phases[k]=nil end
    landing,landingTime,airborne,actionWeight,focusedAction,pulseState=nil,0,0,0,false,nil
    zeroPose(lastActionBuf)
    zeroPose(current)
    transientActive=false
end
-- A late continuation can cut from a half-returned pose into the next
-- stroke. Follow that cut at a bounded speed. The uninterrupted view
-- curves, including the quickest hammer accent, stay below this rate.
local function joinStroke(previous,action,dt)
    local x,y,z=action[1]-previous[1],action[2]-previous[2],action[3]-previous[3]
    local distance=math.sqrt(x*x+y*y+z*z)
    local step=math.rad(165)*dt
    if distance<=step then return action end
    return mix(previous,action,step/distance,joinBuf)
end
local function applyPose(out)
    local dp,dy,dr=out[1]-applied[1],out[2]-applied[2],out[3]-applied[3]
    local dx,dyo,dz=out[4]-applied[4],out[5]-applied[5],out[6]-applied[6]
    if dp==0 and dy==0 and dr==0 and dx==0 and dyo==0 and dz==0 then return end
    if dp~=0 then camera.setExtraPitch(camera.getExtraPitch()+dp) end
    if dy~=0 then camera.setExtraYaw(camera.getExtraYaw()+dy) end
    if dr~=0 then camera.setExtraRoll(camera.getExtraRoll()+dr) end
    if dx~=0 or dyo~=0 or dz~=0 then
        camera.setFirstPersonOffset(camera.getFirstPersonOffset()+util.vector3(dx,dyo,dz))
    end
    copyPose(applied,out)
end
return {
    interfaceName='BrutalCameraMotion',
    interface={version=2,pulse=function(pitch,roll,z,duration)
        if type(duration)~='number' or duration<=0 then return end
        pulseState={pitch=tonumber(pitch) or 0,roll=tonumber(roll) or 0,z=tonumber(z) or 0,duration=duration,elapsed=0}
        transientActive=true
    end,status=function()
        local moving={}
        for name,w in pairs(weights) do if w>0 then moving[name]=w end end
        return {available=data~=nil,movement=moving,landing=landing,actionWeight=actionWeight,
            pitch=current[1],yaw=current[2],roll=current[3],x=current[4],y=current[5],z=current[6]}
    end},
    engineHandlers={
        -- omw/camera/camera.lua resets camera extras in onUpdate whenever dt > 0.
        -- Track our applied contribution so opening/closing paused or unpaused
        -- menus re-applies the frozen camera pose without jumping to zero or
        -- double-accumulating across paused frames.
        onUpdate=function(dt)
            if dt>0 then zeroPose(applied) end
        end,
        onFrame=function(dt)
            local werewolf=types.NPC.isWerewolf(self)
            -- The physical eye already follows the head. Discard airborne
            -- time so swimming after a throw cannot replay a landing nod.
            local physical=types.Actor.isHeldByNpc(self) or types.Actor.getKnockedDown(self)
            if not data or not settings.get('enabled')
                or camera.getMode()~=camera.MODE.FirstPerson
                or types.Actor.isDead(self)
                or werewolf or physical
                or settings.get('firstPersonAnimations')~='darkMessiah'
                or (I.BrutalClinch and I.BrutalClinch.isActive()) then
                if transientActive or pulseState then resetTransientState() end
                applyPose(ZERO)
                return
            end
            if dt<=0 or I.UI.getMode() then
                applyPose(current)
                return
            end
            transientActive=true
            dt=math.min(dt,.1)
            local out=settings.get('cameraMotionMovement') and movementSample(dt) or zeroPose(moveOut)
            local action,focus=actionSample()
            if action and actionWeight>0 and (focus=='attack' or focusedAction=='attack') then
                action=joinStroke(lastActionBuf,action,dt)
            end
            -- Actions replace the movement clip, with DM's .2 s transitions either way.
            if action then copyPose(lastActionBuf,action);focusedAction=focus;actionWeight=math.min(1,actionWeight+dt/FADE)
            else actionWeight=math.max(0,actionWeight-dt/FADE) end
            if actionWeight>0 then out=mix(out,lastActionBuf,actionWeight,mixOut) end
            if actionWeight>0 and focusedAction then
                local pitch=camera.getPitch()+camera.getExtraPitch()-applied[1]
                local limit=math.pi/2-.001
                out[1]=math.max(math.min(out[1],math.max(0,limit-pitch)),math.min(0,-limit-pitch))
            end
            if pulseState then
                pulseState.elapsed=pulseState.elapsed+dt
                if pulseState.elapsed>=pulseState.duration then
                    pulseState=nil
                else
                    local w=math.sin(math.pi*pulseState.elapsed/pulseState.duration)
                    out[1]=out[1]+pulseState.pitch*w
                    out[3]=out[3]+pulseState.roll*w
                    out[6]=out[6]+pulseState.z*w
                end
            end
            copyPose(current,out)
            applyPose(current)
        end,
        onLoad=function()
            resetTransientState()
            zeroPose(applied)
        end,
    },
}
