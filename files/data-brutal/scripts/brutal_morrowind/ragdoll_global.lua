local settings=require('scripts.brutal_morrowind.settings')
-- A new hit owns one attempt in its contact pose. Only restores can replay cuts.
-- Ordinary native death notifications and inventory ownership remain intact.
local world = require('openmw.world')
local types = require('openmw.types')
local decapitate = world.startNpcDecapitation
local bisect = world.startNpcBisection
local severLimbs = world.startNpcLimbSevering
local util = require('openmw.util')
-- Object wrappers from separate events are distinct Lua table keys; use stable IDs.
local pending = {}
-- A fresh cut or lethal impulse belongs to the killing blow only. A late retry
-- (after looting changed the clothes that blocked the cut, say) would cut and
-- launch a corpse that had long come to rest. Restored saved poses keep the
-- longer wait, because a loaded scene may need a moment.
local FRESH_WINDOW = 0.5
-- Looting or any other equipment change after death never starts a cut or an
-- impulse that did not happen before: such a request is dropped at once.
local function equipmentKey(actor)
    local parts={}
    local S=types.Actor.EQUIPMENT_SLOT
    -- Held items fall out by themselves when the ragdoll starts; clothes and armor
    -- (what decides the cut) only change through the inventory.
    local held={[S.CarriedRight]=true,[S.CarriedLeft]=true,[S.Ammunition]=true}
    for slot,item in pairs(types.Actor.getEquipment(actor)) do
        if not held[slot] then parts[#parts+1]=tostring(slot)..'='..(item and item:isValid() and item.id or '') end
    end
    table.sort(parts)
    return table.concat(parts,';')
end
local function newEntry(actor,data)
    local pin = type(data.wallPin) == 'table' and type(data.wallPin.data) == 'string' and #data.wallPin.data > 0
        and data.wallPin.weapon and data.wallPin or nil
    return {actor=actor,velocity=data.velocity,age=0,retry=0,equipment=equipmentKey(actor),fromSave=data.fromSave==true,
        poseOnly=data.poseOnly==true,
        savedPose=type(data.savedPose)=='string' and #data.savedPose>0 and data.savedPose or nil,
        ragdollPose=type(data.savedPose)=='string' and data.savedPose:match('^RGB[123]') and data.savedPose or nil,
        wallPin=pin}
end
return {
    eventHandlers = {BrutalRagdollDeath = function(data)
        if not settings.get('ragdollEnabled') then return end
        if data.actor and data.actor:isValid() and types.Actor.objectIsInstance(data.actor) then
            if not pending[data.actor.id] then
                pending[data.actor.id] = newEntry(data.actor,data)
            elseif data.fromSave == true and not pending[data.actor.id].savedPose
                and type(data.savedPose) == 'string' and #data.savedPose > 0 then
                pending[data.actor.id].savedPose = data.savedPose
            end
            if data.fromSave == true and type(data.savedPose)=='string'
                and data.savedPose:match('^RGB[123]') then
                pending[data.actor.id].ragdollPose = data.savedPose
            end
            if data.fromSave == true and type(data.wallPin) == 'table' and type(data.wallPin.data) == 'string'
                and #data.wallPin.data > 0 and data.wallPin.weapon then
                pending[data.actor.id].wallPin = data.wallPin
            end
            if data.poseOnly ~= true then pending[data.actor.id].poseOnly = false end
        end
    end,
    BrutalRestoreCuts = function(data)
        if not settings.get('dismemberment') then return end
        local actor = data.actor
        if not actor or not actor:isValid() or not types.Actor.objectIsInstance(actor)
            or types.Player.objectIsInstance(actor) or type(data.cutState)~='string' or #data.cutState>16384
            or data.cutState:sub(1,4)~='CUT1' then return end
        local entry = pending[actor.id] or newEntry(actor,data)
        entry.fromSave, entry.poseOnly, entry.cutState = true, false, data.cutState
        entry.decapitate, entry.bisect = data.head==true, data.waist==true
        entry.limbs = data.limbs~=0 and data.limbs or nil
        if entry.decapitate then entry.decapFromSave = true end
        if entry.bisect then entry.bisectFromSave = true end
        if entry.limbs then entry.limbsFromSave = true end
        if type(data.headCutPoseData)=='string' and #data.headCutPoseData==68
            and data.headCutPoseData:sub(1,4)=='HCP1' then
            entry.headCutPoseData = data.headCutPoseData
        end
        if type(data.torsoPose)=='string' and #data.torsoPose>0 then entry.torsoPose = data.torsoPose end
        if type(data.limbSavedPose)=='string' and #data.limbSavedPose>0 then entry.limbSavedPose = data.limbSavedPose end
        if type(data.limbAssembly)=='string' and #data.limbAssembly>0 then entry.limbAssembly = data.limbAssembly end
        entry.age, entry.retry = 0, 0
        pending[actor.id] = entry
    end,
    BrutalDecapitationDeath = function(data)
        if not settings.get('dismemberment') then return end
        if data.actor and data.actor:isValid() and types.Actor.objectIsInstance(data.actor)
            and not types.Player.objectIsInstance(data.actor) then
            local existing = pending[data.actor.id]
            local isCorpseCut = data.corpseCut == true
            local isFromSave = data.fromSave == true
            local entry = (existing and not (isCorpseCut and not isFromSave and not existing.fromSave))
                and existing or newEntry(data.actor, data)
            if not isFromSave and existing and existing.fromSave then
                -- Never demote a pending save-restore into a short-lived fresh entry,
                -- but keep per-cut restore provenance so a new live corpse cut is not
                -- muted or stripped of saved pose data on already-pending save cuts.
                entry.fromSave = true
            else
                entry.fromSave = isFromSave
            end
            if not (entry.decapitate and entry.decapFromSave and not isFromSave) then
                entry.decapFromSave = isFromSave
                entry.headCutPoseData = type(data.headCutPoseData)=='string' and #data.headCutPoseData==68
                    and data.headCutPoseData:sub(1,4)=='HCP1' and data.headCutPoseData or nil
                entry.corpseCut = isCorpseCut
                entry.decapDirection = data.cutDirection
            end
            if isCorpseCut then
                entry.velocity = util.vector3(0,0,0)
            elseif not isFromSave and data.velocity then
                entry.velocity = data.velocity
            end
            entry.decapitate = true
            entry.age, entry.retry = 0, 0
            entry.equipment = equipmentKey(data.actor)
            pending[data.actor.id] = entry
        end
    end,
    BrutalBisectionDeath = function(data)
        if not settings.get('dismemberment') then return end
        if data.actor and data.actor:isValid() and types.Actor.objectIsInstance(data.actor)
            and not types.Player.objectIsInstance(data.actor) then
            local existing = pending[data.actor.id]
            local isCorpseCut = data.corpseCut == true
            local isFromSave = data.fromSave == true
            local entry = (existing and not (isCorpseCut and not isFromSave and not existing.fromSave))
                and existing or newEntry(data.actor, data)
            if not isFromSave and existing and existing.fromSave then
                entry.fromSave = true
            else
                entry.fromSave = isFromSave
            end
            if not (entry.bisect and entry.bisectFromSave and not isFromSave) then
                entry.bisectFromSave = isFromSave
                entry.torsoPose = data.savedPose
                entry.bisectCorpseCut = isCorpseCut
                entry.torsoDirection = data.cutDirection
            end
            if isCorpseCut then
                entry.velocity = util.vector3(0,0,0)
            elseif not isFromSave and data.velocity then
                entry.velocity = data.velocity
            end
            entry.bisect = true
            entry.age, entry.retry = 0, 0
            entry.equipment = equipmentKey(data.actor)
            pending[data.actor.id] = entry
        end
    end,
    BrutalLimbSeveringDeath = function(data)
        if not settings.get('dismemberment') then return end
        if data.actor and data.actor:isValid() and types.Actor.objectIsInstance(data.actor)
            and not types.Player.objectIsInstance(data.actor) and type(data.mask)=='number'
            and data.mask>=1 and data.mask<=15 and data.mask==math.floor(data.mask) then
            local existing = pending[data.actor.id]
            local isCorpseCut = data.corpseCut == true
            local isFromSave = data.fromSave == true
            local entry = (existing and not (isCorpseCut and not isFromSave and not existing.fromSave))
                and existing or newEntry(data.actor, data)
            if not isFromSave and existing and existing.fromSave then
                entry.fromSave = true
            else
                entry.fromSave = isFromSave
            end
            if isCorpseCut then
                entry.velocity = util.vector3(0,0,0)
            elseif not isFromSave and data.velocity then
                entry.velocity = data.velocity
            end
            if isFromSave or not (entry.limbs and entry.limbsFromSave) then
                entry.limbsFromSave = isFromSave
                entry.limbSavedPose = data.savedPose
                entry.limbAssembly = data.assembly
                entry.limbCorpseCut = isCorpseCut
            else
                -- Preserve saved pose/assembly for already-queued saved limbs; merge mask bits cleanly.
                entry.limbCorpseCut = isCorpseCut
                if type(data.savedPose)=='string' and #data.savedPose>0 then entry.limbSavedPose = data.savedPose end
                if type(data.assembly)=='string' and #data.assembly>0 then entry.limbAssembly = data.assembly end
            end
            entry.limbs = data.mask
            entry.age, entry.retry = 0, 0
            entry.equipment = equipmentKey(data.actor)
            entry.limbDirection = data.cutDirection
            pending[data.actor.id] = entry
        end
    end},
    engineHandlers = {
        onLoad = function() pending={} end,
        onUpdate = function(dt)
            for key, entry in pairs(pending) do
                local actor = entry.actor
                if not settings.get('dismemberment') then
                    entry.decapitate,entry.bisect,entry.limbs,entry.cutState=nil,nil,nil,nil
                end
                if not settings.get('ragdollEnabled') then pending[key]=nil
                else
                entry.age, entry.retry = entry.age+dt, entry.retry-dt
                local maxAge = (entry.fromSave and not (entry.decapitate or entry.bisect or entry.limbs)) and 1.5 or 10
                if not actor:isValid() or not actor.cell or not actor.enabled
                    or not types.Actor.isDead(actor) or entry.age>maxAge then
                    pending[key]=nil
                else
                local fresh=not entry.fromSave
                if fresh and (entry.age>FRESH_WINDOW or equipmentKey(actor)~=entry.equipment) then
                    entry.decapitate,entry.bisect,entry.limbs,entry.cutState=nil,nil,nil,nil
                    entry.velocity=util.vector3(0,0,0)
                end
                -- Early pose announcements only supply anatomy to simultaneous cut
                -- restores. Whole corpses wait for their local processing-range gate.
                if entry.retry<=0 and (not entry.poseOnly or entry.decapitate or entry.bisect or entry.limbs) then
                    entry.retry = 0.2
                    local state = world.getNpcRagdollStatus(actor)
                    if not state and entry.fromSave and entry.cutState and world.restoreNpcCutState then
                        -- One native action creates all surfaces and Jolt islands. Verify
                        -- the result on the next tick before considering a legacy retry.
                        world.restoreNpcCutState(actor, entry.cutState)
                        entry.cutState, entry.retry = nil, .05
                    else
                    -- A saved limb pose includes every body, even the detached head. Build
                    -- the neck surfaces first, while the shoulders are still in their
                    -- joined pose. Publishing the floor pose here can fold a shoulder
                    -- across the neck and prevent reconstruction on seamless bodies.
                    local limbPose = entry.limbs and type(entry.limbSavedPose)=='string'
                        and entry.limbSavedPose:match('^LSP[123]')
                    local waitingForAssembly = false
                    if not state and entry.fromSave and limbPose=='LSP3' and type(entry.limbAssembly)=='string'
                        and entry.limbAssembly:match('^RGB[123]') then
                        -- Fit the original connected skeleton before restoring its
                        -- separate pieces. The current death animation can have
                        -- different shoulder and neck pivots and joint limits.
                        if not world.startNpcRagdoll(actor,util.vector3(0,0,0),entry.limbAssembly,true) then
                            entry.retry = 0.05
                            waitingForAssembly = true
                        end
                    elseif not state and entry.fromSave and entry.decapitate and entry.ragdollPose
                        and (not entry.limbs or (entry.headCutPoseData and not limbPose)) then
                        if not world.startNpcRagdoll(actor,util.vector3(0,0,0),entry.ragdollPose,true,entry.limbs) then
                            entry.retry = 0.05
                            waitingForAssembly = true
                        end
                    end
                    if waitingForAssembly then
                        -- Wait for main-thread node-map / creature-rig preparation so the
                        -- connected assembly pose runs before decapitation or limb cuts.
                    elseif (entry.bisect and bisect) or (entry.limbs and severLimbs) or (entry.decapitate and decapitate) then
                        local limbsPending = entry.limbs and severLimbs and not (state and state.limbsMask==entry.limbs)
                        local decapPending = entry.decapitate and decapitate and not (state and state.headDetached)
                        local waistPending = entry.bisect and bisect and not (state and state.torsoDetached)
                        if not limbsPending and not decapPending and not waistPending then
                            if entry.fromSave and entry.wallPin and world.restoreNpcWallPin
                                and entry.wallPin.weapon and entry.wallPin.weapon:isValid() then
                                local surf = entry.wallPin.surface
                                if surf and not surf:isValid() then surf = nil end
                                world.restoreNpcWallPin(actor, entry.wallPin.data, entry.wallPin.weapon, surf)
                            end
                            pending[key]=nil
                        else
                            -- The limb snapshot covers the whole ragdoll. Queue it last, after
                            -- removing the neck and spine joints, so it never pulls them apart.
                            local decapFromSave = entry.fromSave
                            if entry.decapFromSave ~= nil then decapFromSave = entry.decapFromSave end
                            local bisectFromSave = entry.fromSave
                            if entry.bisectFromSave ~= nil then bisectFromSave = entry.bisectFromSave end
                            local limbsFromSave = entry.fromSave
                            if entry.limbsFromSave ~= nil then limbsFromSave = entry.limbsFromSave end
                            if decapPending then
                                decapitate(actor,entry.velocity,entry.decapDirection,entry.corpseCut==true,
                                    entry.headCutPoseData,decapFromSave)
                            end
                            if decapFromSave and decapPending and limbsPending and not entry.headCutPoseData
                                and (entry.decapWaitTries or 0) < 3 then
                                -- Old saves without a neck frame need the connected pose first.
                                -- Bound retries so a blocked decapitation cannot starve waist/limb restore.
                                entry.decapWaitTries = (entry.decapWaitTries or 0) + 1
                                entry.retry = 0.05
                            else
                                if waistPending then
                                    bisect(actor,entry.velocity,entry.torsoDirection,
                                        not limbPose and entry.torsoPose or nil,
                                        (entry.bisectCorpseCut or entry.corpseCut)==true,bisectFromSave)
                                end
                                if limbsPending then
                                    severLimbs(actor,entry.limbs,entry.velocity,entry.limbDirection,
                                        entry.limbSavedPose,entry.limbCorpseCut==true,
                                        (limbPose=='LSP1' or limbPose=='LSP2') and entry.ragdollPose or nil,limbsFromSave)
                                end
                            end
                            if fresh then
                                -- Native code tries alternative sections now and hands a
                                -- failed cut to ordinary death physics. Never slice or
                                -- launch the same body again as it falls in slow motion.
                                pending[key] = nil
                            end
                        end
                    -- Only whole bodies can be fitted to the floor as a unit.
                    -- The assembly poses used for cuts are intermediate, and
                    -- detached parts may even be in different cells.
                    -- Wall-pinned corpses keep their exact saved height on the wall instead of dropping to the floor.
                    elseif state or world.startNpcRagdoll(actor,entry.velocity,entry.savedPose,entry.fromSave,nil,entry.wallPin==nil) then
                        if entry.fromSave and entry.wallPin and world.restoreNpcWallPin
                            and entry.wallPin.weapon and entry.wallPin.weapon:isValid() then
                            local surf = entry.wallPin.surface
                            if surf and not surf:isValid() then surf = nil end
                            world.restoreNpcWallPin(actor, entry.wallPin.data, entry.wallPin.weapon, surf)
                        end
                        pending[key]=nil
                    elseif fresh then
                        entry.retry = 0.05
                    end
                    end
                end
                end
                end
            end
        end,
    },
}
