return require('scripts.brutal_morrowind.pm_compat_local')('scripts.weaponcleave.actor', {
    events = {
        'PM_SyncBetaFlags',
        'WeaponCleave_TakeHit',
        'WeaponCleave_Parried',
        'PM_BladeClashResult',
        'PM_HandleShove',
    },
})
