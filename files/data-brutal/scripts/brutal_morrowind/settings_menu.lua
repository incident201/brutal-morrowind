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
local headerColor=util.color.commaString(core.getGMST('FontColor_color_header'))
local renderers={}
require('scripts.omw.settings.renderers')(function(name,render) renderers[name]=render end)
-- Labels and descriptions follow the actual pane width, with the control at the
-- right edge. Titles use the header color so the page scans cleanly without a
-- heavy divider between every row.
I.Settings.registerRenderer('brutalCompact',function(value,set,argument)
    local opts=argument.options
    if argument.disabled then
        local copy={disabled=true}
        if opts then
            for k,v in pairs(opts) do copy[k]=v end
        end
        opts=copy
    end
    local titleAlpha=argument.disabled and 0.55 or 1
    local descAlpha=argument.disabled and 0.45 or 0.85
    local row={type=ui.TYPE.Flex,props={autoSizeWidth=false},external={stretch=1,grow=1},content=ui.content{
        {type=ui.TYPE.Flex,external={stretch=1},props={horizontal=true,autoSizeWidth=false,arrange=ui.ALIGNMENT.Center},content=ui.content{
            {template=I.MWUI.templates.textParagraph,external={grow=1},props={text=labels(argument.key),textColor=headerColor,alpha=titleAlpha,size=util.vector2(185,0)}},
            {template=I.MWUI.templates.interval},
            renderers[argument.renderer](value,set,opts),
        }},
        {template=I.MWUI.templates.textParagraph,external={stretch=1},props={text=labels(argument.key..'Description'),alpha=descAlpha,size=util.vector2(0,0),relativeSize=util.vector2(1,0)}},
    }}
    local indent=argument.indent or 0
    if indent<=0 then return row end
    local lineAlpha=argument.disabled and 0.35 or 0.65
    local content=ui.content{}
    for level=1,indent do
        content:add{props={size=util.vector2(level==1 and 6 or 14,0)}}
        content:add{template=I.MWUI.templates.verticalLine,external={stretch=1},props={alpha=lineAlpha}}
    end
    content:add{props={size=util.vector2(10,0)}}
    content:add(row)
    return {type=ui.TYPE.Flex,props={horizontal=true,autoSizeWidth=false},external={stretch=1},content=content}
end)
-- Without the imported Dark Messiah data the page says which components are off.
I.Settings.registerPage{key='BrutalMorrowind',l10n=L,name='PageName',
    description=S.darkMessiahData and 'PageDescription' or 'PageDescriptionNoDarkMessiah'}

local layoutMeta={}
local function recordMeta(key,meta)
    layoutMeta[key]=meta
end
local function settingArg(key,renderer,argument,disabled)
    if renderer=='checkbox' then argument={l10n=L,trueLabel='On',falseLabel='Off'} end
    local meta=layoutMeta[key]
    return {
        key=key,
        renderer=renderer,
        options=argument,
        disabled=disabled==true,
        compact=true,
        indent=meta and meta.indent or 0,
        sectionHeader=meta and meta.sectionHeader or nil,
        sectionDescription=meta and meta.sectionDescription or nil,
    }
end
local function setting(key,renderer,argument,meta)
    if meta then recordMeta(key,meta) end
    return {key=key,renderer='brutalCompact',argument=settingArg(key,renderer,argument,false),name='Blank',default=D[key]}
end
local function addSection(target,header,description,specs)
    for i,spec in ipairs(specs) do
        local meta={
            indent=spec.indent or 0,
            sectionHeader=i==1 and header or nil,
            sectionDescription=i==1 and description or nil,
        }
        target[#target+1]=setting(spec.key,spec.renderer,spec.options,meta)
    end
end
local function bool(key,indent)
    return {key=key,renderer='checkbox',indent=indent}
end
local function percent(key,indent)
    return {key=key,renderer='number',options={integer=true,min=0,max=100},indent=indent}
end
local animSelectOptions={l10n=L,items={'darkMessiah','morrowind'}}
local function animSelect(key,indent)
    return {key=key,renderer='select',options=animSelectOptions,indent=indent}
end

local options={
    setting('enabled','checkbox'),
    setting('allowThirdPerson','checkbox'),
}

-- Keep storage keys inside SettingsBrutalMorrowind for compatibility while
-- presenting clear, scannable sections and right-aligned keybindings.
local bindingByKey={}
for _,option in ipairs(bindings.options) do
    bindingByKey[option.key]=option
end
for i,key in ipairs({'blockBinding','kickBinding','sprintBinding','walkBinding','grabBinding','wipeBinding'}) do
    local option=bindingByKey[key]
    if option then
        local arg={}
        for k,v in pairs(option.argument) do arg[k]=v end
        arg.compact=true
        if i==1 then
            arg.sectionHeader='SectionControls'
            arg.sectionDescription='SectionControlsDescription'
        end
        options[#options+1]={key=option.key,renderer=option.renderer,argument=arg,name=option.name,default=option.default}
    end
end

addSection(options,'SectionCamera',nil,{
    bool('firstPersonBody'),
    bool('firstPersonIdleHands',1),
    animSelect('firstPersonAnimations'),
    animSelect('npcAnimations'),
    bool('cameraMotionMovement'),
    bool('deathSceneEnabled'),
})

addSection(options,'SectionMelee',nil,{
    bool('guaranteedHits'),
    bool('meleeGeometry'),
    bool('wallBounceEnabled'),
    bool('dualWieldEnabled'),
    bool('fastAttacksEnabled'),
    bool('attackCombosEnabled'),
    bool('swapSideAttacks'),
    bool('activeBlockEnabled'),
    bool('shieldBashEnabled',1),
    bool('parryEnabled'),
    bool('clinchEnabled',1),
    bool('hitRecovery'),
})

addSection(options,'SectionMovement',nil,{
    bool('movementEnabled'),
    bool('kickEnabled'),
    bool('kickAlwaysRagdoll',1),
    bool('slideEnabled'),
})

addSection(options,'SectionFinishers',nil,{
    bool('groundFinisherEnabled'),
    percent('groundFinisherHealth',1),
    bool('backstabEnabled'),
    bool('dismemberment'),
    percent('normalDismembermentChance',1),
    percent('fastAttackDismembermentChance',1),
    bool('corpseDismemberment',1),
})

addSection(options,'SectionPhysics',nil,{
    bool('ragdollEnabled'),
    percent('ragdollWeaponDrop',1),
    bool('companionWeaponDrop',1),
    bool('dynamicProps'),
    bool('objectGrabEnabled'),
    bool('animatedPickupEnabled'),
})

addSection(options,'SectionNpc',nil,{
    bool('npcAiTweaks'),
    bool('npcStagger'),
    bool('hitPoseEnabled'),
    bool('woundedNpcs'),
    bool('npcWeaponPickup'),
    bool('npcFlee'),
})

addSection(options,'SectionEffects',nil,{
    bool('bloodEffects'),
    bool('bloodDecals'),
    bool('weaponBlood'),
    bool('worldBlood'),
    bool('sparkEffects'),
    bool('damageFlash'),
    bool('lowHealthVignette'),
    bool('slideFxEnabled'),
    bool('clinchFxEnabled'),
})

addSection(options,'SectionAudio',nil,{
    bool('combatSounds'),
    bool('heroVoice',1),
    bool('deathVoiceInterrupt'),
})

addSection(options,'SectionDebug','SectionDebugDescription',{
    bool('meleeSweepDebug'),
})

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
local staminaOptions={setting('staminaEnabled','checkbox',nil,{indent=0})}
for _,spec in ipairs(staminaChildren) do
    staminaOptions[#staminaOptions+1]=setting(spec.key,spec.renderer,spec.options,{indent=0})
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
    {key='adrenalineMode',renderer='select',options=adrenalineModeOptions,sectionHeader='SectionAdrenalineCharge'},
    {key='adrenalineGainRate',renderer='number',options={integer=true,min=25,max=200}},
    {key='adrenalinePenalties',renderer='select',options=adrenalinePenaltyOptions},
    {key='adrenalineDecay',renderer='checkbox'},
    {key='finisherEnabled',renderer='checkbox',sectionHeader='SectionAdrenalineAbilities'},
    {key='superKickEnabled',renderer='checkbox'},
    {key='superKickSpeed',renderer='number',options={integer=true,min=460,max=1000},indent=1},
    {key='slowMotionEnabled',renderer='checkbox'},
    {key='adrenalineHudEnabled',renderer='checkbox',sectionHeader='SectionAdrenalineHud'},
    {key='adrenalineFxEnabled',renderer='checkbox'},
}
local adrenalineOptions={setting('adrenalineEnabled','checkbox',nil,{indent=0})}
for _,spec in ipairs(adrenalineChildren) do
    adrenalineOptions[#adrenalineOptions+1]=setting(spec.key,spec.renderer,spec.options,{
        indent=spec.indent or 0,
        sectionHeader=spec.sectionHeader,
        sectionDescription=spec.sectionDescription,
    })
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
