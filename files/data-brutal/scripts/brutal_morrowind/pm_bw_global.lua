return require('scripts.brutal_morrowind.pm_compat_global')('scripts.BodyWeakpoints.global', {
    interfaceName = 'BrutalPrecisionMomentumCompat',
    clearShieldOnPause = true,
    events = {
        'BodyWeakpoints_Disarm',
        'BodyWeakpoints_PickupWeapon',
        'BodyWeakpoints_RequestBurden',
        'BodyWeakpoints_RequestHeadWeakness',
        'PM_DamageArmorCondition',
        'PM_SyncVisualShieldMesh',
        'PM_SetUnarmedShieldDummy',
    },
})
