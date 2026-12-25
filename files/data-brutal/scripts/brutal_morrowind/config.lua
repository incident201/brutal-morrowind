-- OpenMW world units. These values are deliberately conservative for the first slice.
return {
    blockButton = 3, -- Right mouse; held to raise the shield (engine setting `player active shield block`).
    reach = 150,
    cone = 0.80,
    -- Dark Messiah stamina, in its own units out of `staminaMax` (player_stamina_base_max);
    -- applied as fractions of the Morrowind fatigue maximum.
    staminaMax = 9,
    kickStaminaNeeded = 1.4, -- 30% below previous 2/9 reserve
    kickStaminaNpc = 1.4, -- 30% below previous 2/9: spent up front on kick launch
    kickStaminaOther = 7 / 15, -- 30% below previous (2/3)/9
    slideStaminaCost = 28 / 15, -- 30% below previous (8/3)/9: spent immediately when the slide starts (misses and finisher slides included)
    slideRunUpTime = 0.35, -- continuous forward sprint/run seconds required before sliding
    slideMinSpeedFraction = 0.80, -- required actual horizontal speed fraction during run-up
    slideMinTripSpeed = 220, -- minimum active slide speed to ragdoll-trip an NPC
    slideMinTripTime = 0.22, -- seconds into slide before the boot is low/extended enough to trip an NPC
    slideMinTripDistance = 95, -- horizontal glide distance required before tripping (blocks point-blank cheese)
    slideMinTripBlend = 0.65, -- minimum slide lowering blend required for knockdown contact
    cooldown = 0.95,
    -- Dark Messiah kick impact event 2117 fires at 0.333s (medium) and 0.250s (low,
    -- sweeping the floor at 0.292-0.333s). Trigger slightly ahead of visual boot
    -- contact to absorb Lua/physics frame latency so targets launch right on impact.
    windup = 0.27,
    lowWindup = 0.28,
    -- mm_player_minangle_to_medium_kick: looking down this far plays the low kick.
    lowKickPitch = math.rad(50),
    healthDamage = 6,
    fatigueDamage = 35,
    pushSpeed = 460,
    -- Full adrenaline always reaches ragdoll; its default speed matches the ordinary push.
    -- The speed itself is the superKickSpeed option on the settings page.
    superKickLift = 0.32,
    superKickHealthDamage = 12,
    pushDrag = 850,
    wallDamage = 12,
    wallMinSpeed = 180,
    -- A kick reaching no living actor strikes a ragdoll corpse or severed head.
    ragdollKickSpeed = 420,
    ragdollKickLift = 0.35,
    -- Shield bash from the raised guard: breaks the target's guard and spends
    -- stamina up front on launch (including misses), uniform with kick and slide.
    bashStaminaCost = 1.75, -- 30% below previous 2.5/9
    bashWindup = 0.30, -- source hit event 2102
    guardChargeTime = 0.36, -- Dark Messiah's mm_player_mintime_to_bigslash, scaled: a longer press charges
    bashHealthDamage = 1,
    bashFatigueDamage = 20,
    bashPushSpeed = 300, -- weaker than the kick's pushSpeed
    -- A kick that sends a living NPC over a ledge lifts it slightly (fraction of
    -- pushSpeed). The confirmed fall fills adrenaline without changing time.
    ledgeKickLift = 0.35,
    -- A ragdoll kick during the finisher's slow motion prolongs it (real seconds).
    slowMotionKickExtension = 1.0,
    slowMotionKickExtensionMax = 2.0,
}
