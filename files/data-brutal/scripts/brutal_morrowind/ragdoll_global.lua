local settings=require('scripts.brutal_morrowind.settings')
-- Activate from the lethal pose; retry briefly if the scene is not ready yet.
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
    return {actor=actor,velocity=data.velocity,age=0,retry=0,equipment=equipmentKey(actor),fromSave=data.fromSave==true,
        poseOnly=data.poseOnly==true,
        savedPose=type(data.savedPose)=='string' and #data.savedPose>0 and data.savedPose or nil,
        ragdollPose=type(data.savedPose)=='string' and data.savedPose:match('^RGB[12]') and data.savedPose or nil}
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
                and data.savedPose:match('^RGB[12]') then
                pending[data.actor.id].ragdollPose = data.savedPose
            end
            if data.poseOnly ~= true then pending[data.actor.id].poseOnly = false end
        end
    end,
    BrutalDecapitationDeath = function(data)
        if not settings.get('dismemberment') then return end
        if data.actor and data.actor:isValid() and types.Actor.objectIsInstance(data.actor)
            and not types.Player.objectIsInstance(data.actor) then
            local entry = pending[data.actor.id] or newEntry(data.actor,data)
            entry.decapitate = true
            entry.headCutPoseData = type(data.headCutPoseData)=='string' and #data.headCutPoseData==68
                and data.headCutPoseData:sub(1,4)=='HCP1' and data.headCutPoseData or nil
            entry.corpseCut = data.corpseCut == true
            entry.fromSave = data.fromSave == true
            entry.age, entry.retry = 0, 0
            entry.equipment = equipmentKey(data.actor)
            entry.decapDirection = data.cutDirection
            entry.cutDirection = data.cutDirection
            pending[data.actor.id] = entry
        end
    end,
    BrutalBisectionDeath = function(data)
        if not settings.get('dismemberment') then return end
        if data.actor and data.actor:isValid() and types.Actor.objectIsInstance(data.actor)
            and not types.Player.objectIsInstance(data.actor) then
            local entry = pending[data.actor.id] or newEntry(data.actor,data)
            entry.bisect = true
            entry.corpseCut = data.corpseCut == true
            entry.fromSave = data.fromSave == true
            entry.age, entry.retry = 0, 0
            entry.equipment = equipmentKey(data.actor)
            entry.cutDirection = data.cutDirection
            entry.savedPose = data.savedPose
            pending[data.actor.id] = entry
        end
    end,
    BrutalLimbSeveringDeath = function(data)
        if not settings.get('dismemberment') then return end
        if data.actor and data.actor:isValid() and types.Actor.objectIsInstance(data.actor)
            and not types.Player.objectIsInstance(data.actor) and type(data.mask)=='number'
            and data.mask>=1 and data.mask<=15 and data.mask==math.floor(data.mask) then
            local entry = pending[data.actor.id] or newEntry(data.actor,data)
            entry.limbs, entry.limbSavedPose = data.mask, data.savedPose
            entry.limbAssembly = data.assembly
            entry.limbCorpseCut = data.corpseCut == true
            entry.fromSave = data.fromSave == true
            entry.age, entry.retry = 0, 0
            entry.equipment = equipmentKey(data.actor)
            entry.limbDirection = data.cutDirection
            entry.cutDirection = data.cutDirection
            pending[data.actor.id] = entry
        end
    end},
    engineHandlers = {
        onLoad = function() pending={} end,
        onUpdate = function(dt)
            for key, entry in pairs(pending) do
                local actor = entry.actor
                if not settings.get('dismemberment') then
                    entry.decapitate,entry.bisect,entry.limbs=nil,nil,nil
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
                    entry.decapitate,entry.bisect,entry.limbs=nil,nil,nil
                    entry.velocity=util.vector3(0,0,0)
                end
                -- Early pose announcements only supply anatomy to simultaneous cut
                -- restores. Whole corpses wait for their local processing-range gate.
                if entry.retry<=0 and (not entry.poseOnly or entry.decapitate or entry.bisect or entry.limbs) then
                    -- A moving lethal pose can briefly fail anatomical cut
                    -- clearance. Recheck early without changing any geometry guard.
                    entry.retry=(entry.decapitate or entry.bisect or entry.limbs) and entry.age<FRESH_WINDOW and 0.025 or 0.2
                    local state = world.getNpcRagdollStatus(actor)
                    -- A saved limb pose includes every body, even the detached head. Build
                    -- the neck surfaces first, while the shoulders are still in their
                    -- joined pose. Publishing the floor pose here can fold a shoulder
                    -- across the neck and prevent reconstruction on seamless bodies.
                    local limbPose = entry.limbs and type(entry.limbSavedPose)=='string'
                        and entry.limbSavedPose:match('^LSP[123]')
                    if not state and entry.fromSave and limbPose=='LSP3' and type(entry.limbAssembly)=='string'
                        and entry.limbAssembly:sub(1,4)=='RGB1' then
                        -- Fit the original connected skeleton before restoring its
                        -- separate pieces. The current death animation can have
                        -- different shoulder and neck pivots and joint limits.
                        world.startNpcRagdoll(actor,util.vector3(0,0,0),entry.limbAssembly,true)
                    elseif not state and entry.fromSave and entry.decapitate and entry.ragdollPose
                        and (not entry.limbs or (entry.headCutPoseData and not limbPose)) then
                        world.startNpcRagdoll(actor,util.vector3(0,0,0),entry.ragdollPose,true,entry.limbs)
                    end
                    if entry.bisect and bisect then
                        if state and state.torsoDetached then pending[key]=nil
                        else bisect(actor,entry.velocity,entry.cutDirection,entry.savedPose,entry.corpseCut==true) end
                    elseif (entry.limbs and severLimbs) or (entry.decapitate and decapitate) then
                        local limbsPending = entry.limbs and severLimbs and not (state and state.limbsMask==entry.limbs)
                        local decapPending = entry.decapitate and decapitate and not (state and state.headDetached)
                        if not limbsPending and not decapPending then
                            pending[key]=nil
                        elseif entry.fromSave and decapPending and limbsPending and not entry.headCutPoseData then
                            -- On combined save restores, establish the neck cut first while head
                            -- and neck are still joined; only then snap all bodies (including
                            -- the detached head) to the saved limb pose on the next fast tick.
                            entry.retry = 0.025
                            decapitate(actor,entry.velocity,entry.decapDirection or entry.cutDirection,false,entry.headCutPoseData)
                        else
                            if decapPending then
                                decapitate(actor,entry.velocity,entry.decapDirection or entry.cutDirection,entry.corpseCut==true,entry.headCutPoseData)
                            end
                            if limbsPending then
                                severLimbs(actor,entry.limbs,entry.velocity,entry.limbDirection or entry.cutDirection,
                                    entry.limbSavedPose,entry.limbCorpseCut==true,
                                    (limbPose=='LSP1' or limbPose=='LSP2') and entry.ragdollPose or nil)
                            end
                        end
                    -- Only whole bodies can be fitted to the floor as a unit.
                    -- The assembly poses used for cuts are intermediate, and
                    -- detached parts may even be in different cells.
                    elseif state or world.startNpcRagdoll(actor,entry.velocity,entry.savedPose,entry.fromSave,nil,true) then
                        pending[key]=nil
                    end
                end
                end
                end
            end
        end,
    },
}
