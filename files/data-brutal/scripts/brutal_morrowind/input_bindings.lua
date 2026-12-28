-- Shared by MENU and PLAYER: register before the stock binding renderer/player
-- resolver inspects these IDs. Action/trigger registries are shared globally.
local input=require('openmw.input')
local storage=require('openmw.storage')
local S=require('scripts.brutal_morrowind.settings')
local bindings=storage.playerSection('OMWInputBindings')
local initialized=storage.playerSection('BrutalMorrowindBindingDefaults')
bindings:setLifeTime(storage.LIFE_TIME.Persistent)
initialized:setLifeTime(storage.LIFE_TIME.Persistent)

local actions={options={}}
local function register(name,kind,key,device,button,alternateButton)
    if kind=='trigger' then
        if not input.triggers[key] then
            input.registerTrigger{key=key,l10n='BrutalMorrowind',name=name,description=name..'Description'}
        end
    elseif not input.actions[key] then
        input.registerAction{key=key,type=input.ACTION_TYPE.Boolean,defaultValue=false,
            l10n='BrutalMorrowind',name=name,description=name..'Description'}
    end
    -- A separate marker distinguishes first installation from an intentionally
    -- cleared binding. Never restore a default after Escape/unbind or reload.
    local id=S.DEFAULTS[name]
    if not initialized:get(id) then
        if bindings:get(id)==nil then
            bindings:set(id,{device=device,button=button,alternateButton=alternateButton,type=kind,key=key})
        end
        initialized:set(id,true)
    end
    local argument={key=key,type=kind,selfLabelled=true}
    if alternateButton then argument.keyPair={button,alternateButton} end
    actions.options[#actions.options+1]={key=name,renderer='inputBinding',argument=argument,name='Blank',default=id}
    return key
end

actions.KICK=register('kickBinding','trigger','BrutalKick','keyboard',input.KEY.V)
actions.GRAB=register('grabBinding','trigger','BrutalGrab','keyboard',input.KEY.G)
actions.SPRINT=register('sprintBinding','action','BrutalSprint','keyboard',input.KEY.LeftShift)
actions.WALK=register('walkBinding','action','BrutalWalk','keyboard',input.KEY.LeftAlt,input.KEY.RightAlt)
actions.BLOCK=register('blockBinding','action','BrutalBlock','mouse',3)
actions.WIPE=register('wipeBinding','trigger','BrutalWipe','keyboard',input.KEY.H)
return actions
