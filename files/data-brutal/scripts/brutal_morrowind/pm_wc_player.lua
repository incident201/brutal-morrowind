return require('scripts.brutal_morrowind.pm_compat_local')('scripts.weaponcleave.player', {
    isPlayer = true,
    hasUpdate = true,
    hasTeleported = true,
    interfaceName = 'BrutalPrecisionMomentumCompatPlayer',
    events = {
        'WeaponCleave_Trigger',
        'PM_DevProjectileHit',
        'WeaponCleave_ShieldBlocked',
        'WeaponCleave_ReceiveDrag',
        'PM_ReceiveWeaponBurden',
        'WeaponCleave_GrantRiposte',
    },
})
