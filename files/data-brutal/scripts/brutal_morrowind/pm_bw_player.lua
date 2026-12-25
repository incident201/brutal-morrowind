return require('scripts.brutal_morrowind.pm_compat_local')('scripts.BodyWeakpoints.player', {
    notify = true,
    isPlayer = true,
    hasFrame = true,
    hasUpdate = true,
    events = {
        'PM_ClearPlayerDents',
        'PM_ReceiveTraumaSpell',
        'WeaponCleave_NpcSecondaryHit',
        'BodyWeakpoints_ApplyBurden',
        'BodyWeakpoints_ApplyHeadWeakness',
        'BodyWeakpoints_Notify',
    },
})
