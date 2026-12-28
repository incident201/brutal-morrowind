-- Options > Scripts > Brutal Morrowind, also available from the main menu.
local I=require('openmw.interfaces')
local ui=require('openmw.ui')
local util=require('openmw.util')
local core=require('openmw.core')
local async=require('openmw.async')
local input=require('openmw.input')
local storage=require('openmw.storage')
local S=require('scripts.brutal_morrowind.settings')
local bindings=require('scripts.brutal_morrowind.input_bindings')
S.migrateLegacySettings()
local L='BrutalMorrowind'
local D=S.DEFAULTS
-- The native inventory conflict check runs before Lua input actions update.
local inputSection=storage.playerSection('OMWInputBindings')
local function syncBlockMouseButton(_,id)
    if id and id~=D.blockBinding then return end
    local binding=inputSection:get(D.blockBinding)
    local mouse=binding and binding.key==bindings.BLOCK and binding.type=='action' and binding.device=='mouse'
    input._setBrutalBlockMouseButton(mouse and binding.button or 0)
end
syncBlockMouseButton()
inputSection:subscribe(async:callback(syncBlockMouseButton))

local labels=core.l10n(L)
local renderers={}
require('scripts.omw.settings.renderers')(function(name,render) renderers[name]=render end)
-- Labels and descriptions follow the actual pane width, with the control at the
-- right edge. This keeps compact windows usable without wasting larger ones.
I.Settings.registerRenderer('brutalCompact',function(value,set,argument)
    local opts=argument.options
    if argument.disabled then
        local copy={disabled=true}
        if opts then
            for k,v in pairs(opts) do copy[k]=v end
        end
        opts=copy
    end
    return {type=ui.TYPE.Flex,props={autoSizeWidth=false},external={stretch=1},content=ui.content{
        {type=ui.TYPE.Flex,external={stretch=1},props={horizontal=true,autoSizeWidth=false,arrange=ui.ALIGNMENT.Center},content=ui.content{
            {template=I.MWUI.templates.textParagraph,external={grow=1},props={text=labels(argument.key),size=util.vector2(185,0)}},
            {template=I.MWUI.templates.interval},
            renderers[argument.renderer](value,set,opts),
        }},
        {template=I.MWUI.templates.textParagraph,external={stretch=1},props={text=labels(argument.key..'Description'),size=util.vector2(0,0),relativeSize=util.vector2(1,0)}},
    }}
end)
-- Without the imported Dark Messiah data the page says which components are off.
I.Settings.registerPage{key='BrutalMorrowind',l10n=L,name='PageName',
    description=S.darkMessiahData and 'PageDescription' or 'PageDescriptionNoDarkMessiah'}
local function settingArg(key,renderer,argument,disabled)
    if renderer=='checkbox' then argument={l10n=L,trueLabel='On',falseLabel='Off'} end
    return {key=key,renderer=renderer,options=argument,disabled=disabled==true}
end
local function setting(key,renderer,argument)
    return {key=key,renderer='brutalCompact',argument=settingArg(key,renderer,argument,false),name='Blank',default=D[key]}
end
local options={setting('enabled','checkbox'),setting('allowThirdPerson','checkbox')}
for _,option in ipairs(bindings.options) do options[#options+1]=option end
for _,key in ipairs({
    'firstPersonBody','firstPersonIdleHands','firstPersonAnimations','cameraMotionMovement','dualWieldEnabled','npcAnimations','guaranteedHits','meleeGeometry','meleeSweepDebug',
    'ragdollEnabled','ragdollWeaponDrop','companionWeaponDrop','deathSceneEnabled','dynamicProps','objectGrabEnabled','animatedPickupEnabled','movementEnabled',
    'kickEnabled','kickAlwaysRagdoll','slideEnabled','activeBlockEnabled','shieldBashEnabled','parryEnabled',
    'clinchEnabled','attackCombosEnabled','fastAttacksEnabled','swapSideAttacks','wallBounceEnabled','npcAiTweaks','npcStagger','hitPoseEnabled','woundedNpcs','npcFlee','npcWeaponPickup','hitRecovery',
    'groundFinisherEnabled','backstabEnabled','groundFinisherHealth',
    'dismemberment','normalDismembermentChance','fastAttackDismembermentChance','corpseDismemberment','damageFlash','lowHealthVignette','bloodEffects','sparkEffects',
    'bloodDecals','weaponBlood','worldBlood','combatSounds','heroVoice','deathVoiceInterrupt','slideFxEnabled','clinchFxEnabled',
}) do
    if key=='ragdollWeaponDrop' or key=='groundFinisherHealth'
        or key=='normalDismembermentChance' or key=='fastAttackDismembermentChance' then
        options[#options+1]=setting(key,'number',{integer=true,min=0,max=100})
    else
        options[#options+1]=setting(key,type(D[key])=='string' and 'select' or 'checkbox',
            type(D[key])=='string' and {l10n=L,items={'darkMessiah','morrowind'}} or nil)
    end
end
I.Settings.registerGroup{key=S.GROUP,page='BrutalMorrowind',l10n=L,name='GroupName',permanentStorage=true,order=0,settings=options}

local lastIdleHandsDisabled=nil
local function updateIdleHandsDisabled()
    local disabled=not (S.section():get('enabled')~=false and S.section():get('firstPersonBody')~=false)
    if disabled==lastIdleHandsDisabled then return end
    lastIdleHandsDisabled=disabled
    I.Settings.updateRendererArgument(S.GROUP,'firstPersonIdleHands',settingArg('firstPersonIdleHands','checkbox',nil,disabled))
end
updateIdleHandsDisabled()
S.section():subscribe(async:callback(updateIdleHandsDisabled))

local jumpSelectOptions={l10n=L,items={'darkMessiah','vanilla','off'}}
local staminaChildren={
    {key='staminaRegen',renderer='checkbox'},
    {key='staminaCombat',renderer='checkbox'},
    {key='staminaSprint',renderer='checkbox'},
    {key='staminaVanillaMovement',renderer='checkbox'},
    {key='staminaJump',renderer='select',options=jumpSelectOptions},
}
local staminaOptions={setting('staminaEnabled','checkbox')}
for _,spec in ipairs(staminaChildren) do
    staminaOptions[#staminaOptions+1]=setting(spec.key,spec.renderer,spec.options)
end
I.Settings.registerGroup{key=S.STAMINA_GROUP,page='BrutalMorrowind',l10n=L,name='StaminaGroupName',
    description='StaminaGroupDescription',permanentStorage=true,order=1,settings=staminaOptions}

local lastStaminaDisabled=nil
local function updateStaminaDisabled()
    local disabled=not (S.section():get('enabled')~=false and S.staminaSection():get('staminaEnabled')~=false)
    if disabled==lastStaminaDisabled then return end
    lastStaminaDisabled=disabled
    for _,spec in ipairs(staminaChildren) do
        I.Settings.updateRendererArgument(S.STAMINA_GROUP,spec.key,settingArg(spec.key,spec.renderer,spec.options,disabled))
    end
end
updateStaminaDisabled()
S.section():subscribe(async:callback(updateStaminaDisabled))
S.staminaSection():subscribe(async:callback(updateStaminaDisabled))

local adrenalineModeOptions={l10n=L,items={'aggressive','classic'}}
local adrenalinePenaltyOptions={l10n=L,items={'standard','damageOnly','off'}}
local adrenalineChildren={
    {key='adrenalineMode',renderer='select',options=adrenalineModeOptions},
    {key='adrenalineGainRate',renderer='number',options={integer=true,min=25,max=200}},
    {key='adrenalinePenalties',renderer='select',options=adrenalinePenaltyOptions},
    {key='adrenalineDecay',renderer='checkbox'},
    {key='finisherEnabled',renderer='checkbox'},
    {key='superKickEnabled',renderer='checkbox'},
    {key='superKickSpeed',renderer='number',options={integer=true,min=460,max=1000}},
    {key='slowMotionEnabled',renderer='checkbox'},
    {key='adrenalineHudEnabled',renderer='checkbox'},
    {key='adrenalineFxEnabled',renderer='checkbox'},
}
local adrenalineOptions={setting('adrenalineEnabled','checkbox')}
for _,spec in ipairs(adrenalineChildren) do
    adrenalineOptions[#adrenalineOptions+1]=setting(spec.key,spec.renderer,spec.options)
end
I.Settings.registerGroup{key=S.ADRENALINE_GROUP,page='BrutalMorrowind',l10n=L,name='AdrenalineGroupName',
    description='AdrenalineGroupDescription',permanentStorage=true,order=2,settings=adrenalineOptions}

local lastAdrenalineDisabled=nil
local function updateAdrenalineDisabled()
    local disabled=not (S.section():get('enabled')~=false and S.adrenalineSection():get('adrenalineEnabled')~=false)
    if disabled==lastAdrenalineDisabled then return end
    lastAdrenalineDisabled=disabled
    for _,spec in ipairs(adrenalineChildren) do
        I.Settings.updateRendererArgument(S.ADRENALINE_GROUP,spec.key,settingArg(spec.key,spec.renderer,spec.options,disabled))
    end
end
updateAdrenalineDisabled()
S.section():subscribe(async:callback(updateAdrenalineDisabled))
S.adrenalineSection():subscribe(async:callback(updateAdrenalineDisabled))
