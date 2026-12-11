Fixes since the published **0.5.0** release.

## Fixes

- **Bloodmoon werewolf form:** Restored the native first-person werewolf skeleton, animations and camera instead of the human Dark Messiah rig. Incompatible human actions are disabled in werewolf form, and transformations clear active combat and animation states.
- **Werewolf claw dismemberment:** Eligible lethal claw hits and corpse cuts now dismember according to the actual hit location, with a 100% chance regardless of charge or attack direction. Dismemberment settings and existing cut restrictions still apply.
- **Large-object throws:** Fixed broad two-handed objects folding into the chest during windup. They now rise over the head with reachable grips, and the hands stay more stable during camera turns near obstacles.
- **Water refraction:** Fixed duplicated submerged legs and arms when looking down from above the water surface with refraction enabled.
- **Shield sheathing:** Fixed shields and offhand weapons briefly reappearing as empty hands return after sheathing. Carried lights retain their normal visibility.

## Updating

Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental; Apple Silicon, macOS 15 or newer) to Applications.

Dark Messiah import recipe remains **51**, unchanged from **0.5.0**. Updating from **0.5.0** requires **no reimport**. Saves and settings carry over.

## Known Limitation

- Bisection cannot yet be combined with head or limb cuts on the same body (#108).
