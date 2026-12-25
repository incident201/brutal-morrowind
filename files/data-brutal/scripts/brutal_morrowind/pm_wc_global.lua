return require('scripts.brutal_morrowind.pm_compat_global')('scripts.weaponcleave.global', {
    hasUpdate = true,
    resetTimeScaleOnPause = true,
    events = {
        'WeaponCleave_ApplySwingDrag',
        'PM_ApplyTraumaSpell',
        'PM_KineticFX',
        'PM_DevEnchantGlow',
        'PM_PushActor',
        'PM_SetWeaponBurden',
        'BD_CatchProjectile',
    },
})
