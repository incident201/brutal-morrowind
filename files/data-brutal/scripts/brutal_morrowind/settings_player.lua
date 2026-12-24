-- Apply preferences at load and on edits. Effective values honour the master
-- without overwriting the user's individual choices.
local self=require('openmw.self')
local core=require('openmw.core')
local types=require('openmw.types')
local async=require('openmw.async')
local S=require('scripts.brutal_morrowind.settings')
S.migrateLegacySettings()
local native={
    firstPersonBody='firstPersonBody',firstPersonIdleHands='firstPersonIdleHands',guaranteedHits='guaranteedHits',
    dualWieldEnabled='dualWield',meleeGeometry='meleeGeometry',meleeSweepDebug='meleeSweepDebug',equipmentPhysics='equipmentPhysics',
    companionWeaponDrop='companionWeaponDrop',
    npcStandupEnabled='npcStandup',ragdollSoftStops='ragdollSoftStops',ragdollNeutralPose='ragdollNeutralPose',
    ragdollLimbResponse='ragdollLimbResponse',ragdollSelfCollision='ragdollSelfCollision',
    ragdollEnabled='ragdoll',ragdollEnhancements='ragdollEnhancements',dynamicProps='dynamicProps',objectGrabEnabled='objectGrab',
    bloodDecals='bloodDecals',weaponBlood='weaponBlood',worldBlood='worldBlood',movementEnabled='kineticMovement',activeBlockEnabled='activeBlocking',
    parryEnabled='swordParry',attackCombosEnabled='comboAttacks',npcAiTweaks='npcCombatTweaks',
    npcStagger='npcStagger',hitPoseEnabled='hitPose',woundedNpcs='woundedNpcs',npcFlee='npcFlee',npcWeaponPickup='npcWeaponPickup',hitRecovery='hitRecovery',
    staminaEnabled='stamina',staminaRegen='staminaRegen',staminaCombat='staminaCombat',
    staminaSprint='staminaSprint',staminaVanillaMovement='staminaVanillaMovement',
    wallBounceEnabled='wallBounce',clinchEnabled='clinch',dismemberment='dismemberment',
    slideEnabled='slide',combatSounds='combatSounds',heroVoice='heroVoice',deathVoiceInterrupt='deathVoiceInterrupt',fastAttacksEnabled='fastAttacks',
    swapSideAttacks='swapSideAttacks',
    bloodEffects='bloodEffects',sparkEffects='sparkEffects',kickAlwaysRagdoll='kickAlwaysRagdoll',
    groundFinisherEnabled='groundFinisher',backstabEnabled='backstab',
    deathSceneEnabled='playerDeathScene',damageFlash='damageFlash',lowHealthVignette='lowHealthVignette',
}
local function apply()
    -- Storage callbacks are asynchronous; explicit apply must see this edit now.
    S.refresh()
    local set=types.Actor.setBrutalOption
    if not S.raw('enabled') then set(self,'enabled',false) end
    -- The native bridge owns its master/dependency gates. Only the camera-mode
    -- mask changes requested values here; keep its existing independent options.
    for key,option in pairs(native) do set(self,option,S.mode(key)) end
    set(self,'objectGrab',S.mode('objectGrabEnabled') or S.mode('animatedPickupEnabled'))
    set(self,'classicFirstPerson',S.mode('firstPersonAnimations')=='morrowind')
    set(self,'classicNpcAnimations',S.mode('npcAnimations')=='morrowind')
    set(self,'impactEffects',S.mode('bloodEffects') or S.mode('sparkEffects'))
    if types.Actor.setBrutalRagdollWeaponDrop then
        types.Actor.setBrutalRagdollWeaponDrop(self,S.mode('ragdollWeaponDrop')/100)
    end
    types.Actor.setBrutalGroundFinisherHealth(self,S.mode('groundFinisherHealth'))
    if types.Actor.setBrutalStaminaJump then
        local jumpModes={off=0,darkMessiah=1,vanilla=2}
        types.Actor.setBrutalStaminaJump(self,jumpModes[S.mode('staminaJump')] or 1)
    end
    set(self,'adrenalineHud',S.mode('adrenalineEnabled') and S.mode('adrenalineHudEnabled'))
    if S.raw('enabled') then set(self,'enabled',true) end
    core.sendGlobalEvent('BrutalSettingsChanged',{player=self,values=S.snapshot()})
end
S.section():subscribe(async:callback(apply))
if S.staminaSection() then S.staminaSection():subscribe(async:callback(apply)) end
if S.adrenalineSection() then S.adrenalineSection():subscribe(async:callback(apply)) end
return {
    interfaceName='BrutalSettings',
    interface={version=2,get=S.get,raw=S.raw,apply=apply},
    engineHandlers={onActive=apply,onLoad=apply,onInit=apply},
}
