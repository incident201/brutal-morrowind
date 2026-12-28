-- Preferences survive the master switch. NPC/global scripts read the player's
-- synchronized snapshot because player storage is not exposed in those contexts.
local storage=require('openmw.storage')
local vfs=require('openmw.vfs')
local GROUP='SettingsBrutalMorrowind'
local STAMINA_GROUP='SettingsBrutalMorrowindStamina'
local ADRENALINE_GROUP='SettingsBrutalMorrowindAdrenaline'
local META_GROUP='BrutalMorrowindSettingsMeta'
local SETTINGS_SCHEMA_VERSION=2
local SYNC='BrutalMorrowindRuntimeSettings'
local STAMINA_KEYS={
    staminaEnabled=true,
    staminaRegen=true,
    staminaCombat=true,
    staminaSprint=true,
    staminaVanillaMovement=true,
    staminaJump=true,
}
local ADRENALINE_KEYS={
    adrenalineEnabled=true,
    adrenalineMode=true,
    adrenalineGainRate=true,
    adrenalinePenalties=true,
    adrenalineDecay=true,
    finisherEnabled=true,
    superKickEnabled=true,
    superKickSpeed=true,
    slowMotionEnabled=true,
    adrenalineHudEnabled=true,
    adrenalineFxEnabled=true,
}
local DEFAULTS={
    enabled=true,
    allowThirdPerson=false,
    kickBinding='BrutalMorrowindKick',
    grabBinding='BrutalMorrowindGrab',
    sprintBinding='BrutalMorrowindSprint',
    walkBinding='BrutalMorrowindWalk',
    blockBinding='BrutalMorrowindBlock',
    wipeBinding='BrutalMorrowindWipe',
    firstPersonBody=true,
    firstPersonIdleHands=true,
    cameraMotionMovement=true,
    dualWieldEnabled=true,
    firstPersonAnimations='darkMessiah',
    npcAnimations='darkMessiah',
    guaranteedHits=true,
    meleeGeometry=true,
    meleeSweepDebug=false,
    ragdollEnabled=true,
    deathSceneEnabled=true,
    ragdollWeaponDrop=40,
    companionWeaponDrop=true,
    dynamicProps=true,
    objectGrabEnabled=true,
    animatedPickupEnabled=true,
    movementEnabled=true,
    staminaEnabled=true,
    staminaRegen=true,
    staminaCombat=true,
    staminaSprint=true,
    staminaVanillaMovement=false,
    staminaJump='darkMessiah',
    kickEnabled=true,
    kickAlwaysRagdoll=false,
    slideEnabled=true,
    activeBlockEnabled=true,
    shieldBashEnabled=true,
    parryEnabled=true,
    clinchEnabled=true,
    attackCombosEnabled=true,
    fastAttacksEnabled=true,
    swapSideAttacks=false,
    wallBounceEnabled=true,
    npcAiTweaks=true,
    npcStagger=true,
    hitPoseEnabled=true,
    woundedNpcs=true,
    npcFlee=true,
    npcWeaponPickup=true,
    hitRecovery=true,
    adrenalineEnabled=true,
    finisherEnabled=true,
    groundFinisherEnabled=true,
    backstabEnabled=true,
    groundFinisherHealth=30,
    superKickEnabled=true,
    slowMotionEnabled=true,
    dismemberment=true,
    normalDismembermentChance=50,
    fastAttackDismembermentChance=30,
    corpseDismemberment=true,
    bloodEffects=true,
    sparkEffects=true,
    damageFlash=true,
    lowHealthVignette=true,
    bloodDecals=true,
    weaponBlood=true,
    worldBlood=true,
    combatSounds=true,
    heroVoice=true,
    deathVoiceInterrupt=true,
    adrenalineHudEnabled=true,
    adrenalineFxEnabled=true,
    slideFxEnabled=true,
    clinchFxEnabled=true,
    superKickSpeed=460,
    adrenalineMode='aggressive',
    adrenalineGainRate=100,
    adrenalinePenalties='standard',
    adrenalineDecay=true,
}
-- Components that play Dark Messiah animations or use its sounds and textures.
-- Without the imported data they are off and both animation sets are Morrowind's;
-- the stored preferences stay as they are and apply again once the data exists.
local DARK_MESSIAH_KEYS={'firstPersonBody','firstPersonIdleHands','cameraMotionMovement','dualWieldEnabled','meleeGeometry','dismemberment','corpseDismemberment',
    'kickEnabled','kickAlwaysRagdoll','superKickEnabled','slideEnabled','slideFxEnabled','activeBlockEnabled',
    'shieldBashEnabled','parryEnabled','clinchEnabled','clinchFxEnabled','attackCombosEnabled',
    'fastAttacksEnabled','swapSideAttacks','wallBounceEnabled','adrenalineEnabled','finisherEnabled','groundFinisherEnabled','backstabEnabled',
    'lowHealthVignette','bloodDecals','weaponBlood','worldBlood','combatSounds','heroVoice'}
local darkMessiahData=vfs.fileExists('animations/brutal_npc/brutal_hit.kf')
    and vfs.fileExists('animations/brutal_fp/brutal_blockhit1.kf')
    and vfs.fileExists('sound/brutal_dm/armor_heavy_01.wav')
-- One Ragdoll switch owns every ragdoll component. These keys are derived and
-- never stored; the standup also needs the imported Dark Messiah animations.
local RAGDOLL_KEYS={'ragdollEnhancements','ragdollSoftStops','ragdollNeutralPose','ragdollLimbResponse',
    'ragdollSelfCollision','equipmentPhysics','npcStandupEnabled'}
local function deriveRagdoll(values)
    for _,key in ipairs(RAGDOLL_KEYS) do values[key]=values.ragdollEnabled end
    values.npcStandupEnabled=values.ragdollEnabled and darkMessiahData
end
-- Reads in gameplay are plain table lookups. Refresh only when persistent
-- preferences/the mirrored snapshot changes, or explicitly before native apply.
local async=require('openmw.async')
local playerContext=storage.playerSection~=nil
local section=playerContext and storage.playerSection(GROUP) or storage.globalSection(SYNC)
local staminaSection=playerContext and storage.playerSection(STAMINA_GROUP) or nil
local adrenalineSection=playerContext and storage.playerSection(ADRENALINE_GROUP) or nil
local metaSection=playerContext and storage.playerSection(META_GROUP) or nil
if metaSection then metaSection:setLifeTime(storage.LIFE_TIME.Persistent) end
local rawValues,modeValues,effectiveValues
local refresh
local function migrateLegacySettings()
    if not playerContext then return end
    if metaSection and metaSection:get('schemaVersion')~=SETTINGS_SCHEMA_VERSION then
        -- Major nextgen version: overwrite all mod settings once with the new defaults,
        -- preserving an explicit prior master-switch preference if present.
        local prevEnabled=section:get('enabled')
        local mainDefaults,staminaDefaults,adrenalineDefaults={},{},{}
        for key,value in pairs(DEFAULTS) do
            if STAMINA_KEYS[key] then
                staminaDefaults[key]=value
            elseif ADRENALINE_KEYS[key] then
                adrenalineDefaults[key]=value
            else
                mainDefaults[key]=value
            end
        end
        if type(prevEnabled)=='boolean' then
            mainDefaults.enabled=prevEnabled
        end
        section:reset(mainDefaults)
        section:setLifeTime(storage.LIFE_TIME.Persistent)
        staminaSection:reset(staminaDefaults)
        staminaSection:setLifeTime(storage.LIFE_TIME.Persistent)
        adrenalineSection:reset(adrenalineDefaults)
        adrenalineSection:setLifeTime(storage.LIFE_TIME.Persistent)
        metaSection:set('schemaVersion',SETTINGS_SCHEMA_VERSION)
        if refresh then refresh() end
        return
    end
    local legacy=section:get('physicalProjectiles')
    if legacy~=nil then
        -- Keep the combined preference off if either old switch was off.
        if legacy==false then section:set('dynamicProps',false) end
        section:set('physicalProjectiles',nil)
    end
    local legacyStamina=section:get('staminaEnabled')
    if legacyStamina~=nil then
        if staminaSection:get('staminaEnabled')==nil then
            staminaSection:set('staminaEnabled',legacyStamina)
        end
        section:set('staminaEnabled',nil)
    end
    for key in pairs(ADRENALINE_KEYS) do
        local old=section:get(key)
        if old~=nil then
            if adrenalineSection:get(key)==nil then
                adrenalineSection:set(key,old)
            end
            section:set(key,nil)
        end
    end
    if section:get('adrenalineMinDamage')~=nil then section:set('adrenalineMinDamage',nil) end
    if section:get('adrenalineHealthFraction')~=nil then section:set('adrenalineHealthFraction',nil) end
    if section:get('fastAttackDismemberment')~=nil then section:set('fastAttackDismemberment',nil) end
end
local function validate(key,value)
    local default=DEFAULTS[key]
    if value==nil or type(value)~=type(default) then return default end
    if type(value)=='number' and (value~=value or math.abs(value)==math.huge) then return default end
    if key=='firstPersonAnimations' or key=='npcAnimations' then
        return value=='morrowind' and 'morrowind' or 'darkMessiah'
    end
    if key=='staminaJump' then
        if value=='off' or value=='darkMessiah' or value=='vanilla' then return value end
        return default
    end
    if key=='adrenalineMode' then
        return value=='classic' and 'classic' or 'aggressive'
    end
    if key=='adrenalinePenalties' then
        if value=='standard' or value=='damageOnly' or value=='off' then return value end
        return default
    end
    if key=='ragdollWeaponDrop' or key=='groundFinisherHealth'
        or key=='normalDismembermentChance' or key=='fastAttackDismembermentChance' then
        return math.max(0,math.min(100,math.floor(value)))
    end
    if key=='superKickSpeed' then return math.max(460,math.min(1000,value)) end
    if key=='adrenalineGainRate' then return math.max(25,math.min(200,math.floor(value))) end
    return value
end
refresh=function()
    local stored,storedStamina,storedAdrenaline
    if playerContext then
        stored=section:asTable()
        storedStamina=staminaSection:asTable()
        storedAdrenaline=adrenalineSection:asTable()
    else
        stored=section:get('values')
    end
    local values={}
    local changed=rawValues==nil
    for key in pairs(DEFAULTS) do
        local rawValue
        if playerContext and STAMINA_KEYS[key] then
            rawValue=storedStamina and storedStamina[key]
            if rawValue==nil and key=='staminaEnabled' and stored then rawValue=stored.staminaEnabled end
        elseif playerContext and ADRENALINE_KEYS[key] then
            rawValue=storedAdrenaline and storedAdrenaline[key]
            if rawValue==nil and stored then rawValue=stored[key] end
        else
            rawValue=stored and stored[key]
        end
        local value=validate(key,rawValue)
        if key=='dynamicProps' and stored and stored.physicalProjectiles==false then value=false end
        -- NPC/global contexts fail closed until the player's first snapshot.
        if key=='enabled' and not playerContext and not stored then value=false end
        values[key]=value
        if rawValues and value~=rawValues[key] then changed=true end
    end
    if not changed then return false end
    local mode={}
    for key,value in pairs(values) do mode[key]=value end
    -- A mode preference, not the current camera position: both views use the
    -- same component set, without rig/ownership changes during an attack.
    -- Permanent preferences are untouched and return when this mode is disabled.
    if values.allowThirdPerson then
        mode.firstPersonAnimations='morrowind'
        for _,key in ipairs({'firstPersonBody','firstPersonIdleHands','dualWieldEnabled',
            'meleeGeometry','dismemberment','corpseDismemberment','kickEnabled','kickAlwaysRagdoll','superKickEnabled',
            'slideEnabled','slideFxEnabled','shieldBashEnabled','clinchEnabled',
            'clinchFxEnabled','attackCombosEnabled','fastAttacksEnabled','swapSideAttacks','wallBounceEnabled','groundFinisherEnabled'}) do
            mode[key]=false
        end
    end
    if not darkMessiahData then
        mode.firstPersonAnimations='morrowind'
        mode.npcAnimations='morrowind'
        for _,key in ipairs(DARK_MESSIAH_KEYS) do mode[key]=false end
    end
    local effective={}
    for key,value in pairs(mode) do
        if not values.enabled and type(value)=='boolean' then value=false
        elseif not values.enabled and (key=='firstPersonAnimations' or key=='npcAnimations') then value='morrowind' end
        effective[key]=value
    end
    deriveRagdoll(mode);deriveRagdoll(effective)
    if not effective.firstPersonBody then effective.firstPersonIdleHands=false end
    if not effective.ragdollEnabled then effective.dismemberment=false end
    if not effective.dismemberment then effective.corpseDismemberment=false end
    if not effective.ragdollEnabled or not effective.kickEnabled then effective.kickAlwaysRagdoll=false end
    -- The hero's voice is part of the Dark Messiah sounds and has its own switch.
    if not effective.combatSounds then effective.heroVoice=false end
    if not effective.staminaEnabled then
        effective.staminaRegen=false
        effective.staminaCombat=false
        effective.staminaSprint=false
        effective.staminaVanillaMovement=true
        effective.staminaJump='vanilla'
    end
    rawValues,modeValues,effectiveValues=values,mode,effective
    return true
end
refresh()
section:subscribe(async:callback(refresh))
if staminaSection then staminaSection:subscribe(async:callback(refresh)) end
if adrenalineSection then adrenalineSection:subscribe(async:callback(refresh)) end
local function physicsAlias(key)
    return key=='physicalProjectiles' and 'dynamicProps' or key
end
local function raw(key) return rawValues[physicsAlias(key)] end
local function get(key) return effectiveValues[physicsAlias(key)] end
local function snapshot()
    local values={}
    for key,value in pairs(rawValues) do values[key]=value end
    return values
end
return {GROUP=GROUP,STAMINA_GROUP=STAMINA_GROUP,ADRENALINE_GROUP=ADRENALINE_GROUP,SYNC=SYNC,DEFAULTS=DEFAULTS,darkMessiahData=darkMessiahData,get=get,raw=raw,
    mode=function(key)return modeValues[physicsAlias(key)]end,snapshot=snapshot,refresh=refresh,
    migrateLegacySettings=migrateLegacySettings,migrateLegacyPhysics=migrateLegacySettings,
    section=function() return section end,staminaSection=function() return staminaSection end,
    adrenalineSection=function() return adrenalineSection end}
