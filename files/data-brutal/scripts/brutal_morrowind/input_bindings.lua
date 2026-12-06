-- Shared by MENU and PLAYER: register before the stock binding renderer/player
-- resolver inspects these IDs. Action/trigger registries are shared globally.
local input=require('openmw.input')
local storage=require('openmw.storage')
local S=require('scripts.brutal_morrowind.settings')
local KICK,SPRINT,GRAB,WIPE='BrutalKick','BrutalSprint','BrutalGrab','BrutalWipe'
if not input.triggers[KICK] then
    input.registerTrigger{key=KICK,l10n='BrutalMorrowind',name='kickBinding',description='kickBindingDescription'}
end
if not input.triggers[GRAB] then
    input.registerTrigger{key=GRAB,l10n='BrutalMorrowind',name='grabBinding',description='grabBindingDescription'}
end
if not input.triggers[WIPE] then
    input.registerTrigger{key=WIPE,l10n='BrutalMorrowind',name='wipeBinding',description='wipeBindingDescription'}
end
if not input.actions[SPRINT] then
    input.registerAction{key=SPRINT,type=input.ACTION_TYPE.Boolean,defaultValue=false,
        l10n='BrutalMorrowind',name='sprintBinding',description='sprintBindingDescription'}
end
local bindings=storage.playerSection('OMWInputBindings')
local initialized=storage.playerSection('BrutalMorrowindBindingDefaults')
bindings:setLifeTime(storage.LIFE_TIME.Persistent)
initialized:setLifeTime(storage.LIFE_TIME.Persistent)
local function default(id,kind,key,button)
    -- A separate marker distinguishes first installation from an intentionally
    -- cleared binding. Never restore a default after Escape/unbind or reload.
    if initialized:get(id) then return end
    if bindings:get(id)==nil then
        bindings:set(id,{device='keyboard',button=button,type=kind,key=key})
    end
    initialized:set(id,true)
end
default(S.DEFAULTS.kickBinding,'trigger',KICK,input.KEY.V)
default(S.DEFAULTS.grabBinding,'trigger',GRAB,input.KEY.G)
default(S.DEFAULTS.sprintBinding,'action',SPRINT,input.KEY.LeftShift)
default(S.DEFAULTS.wipeBinding,'trigger',WIPE,input.KEY.H)
return {KICK=KICK,SPRINT=SPRINT,GRAB=GRAB,WIPE=WIPE}
