return require('scripts.brutal_morrowind.pm_compat_local')('scripts.BodyWeakpoints.npc', {
    hasUpdate = true,
    events = {
        'BodyWeakpoints_DisarmedWeaponInfo',
        'PM_AllyShock',
        'PM_SyncPlayerPitch',
        'PM_SyncBetaFlags',
        'PM_ReceiveTraumaSpell',
        'BodyWeakpoints_ApplyBurden',
        'BodyWeakpoints_ApplyHeadWeakness',
    },
})
