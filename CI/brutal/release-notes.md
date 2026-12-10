## Changes since 0.5 RC1

- Improved unarmed NPC combat decisions and restored the screen blood effect from incoming melee hits (#109).
- Fixed ranged movement and attack cancellation (#113), recoil arms (#114), first-person camera and throw controls around menus (#112), bow string and arrow settling (#117), and slides with Morrowind animations (#118).
- Reduced creature ragdoll and distant actor overhead (#115, #116). Coordinated contact and joint solving, and prevented forced settling of unsupported bodies in water or air.
- Kept detached heads and limbs visible independently of the torso, including after equipment changes and save/load (#111). Saved cut poses now preserve distant heads and closed limb wounds when restoring separated fragments.
- Improved melee handle fitting (#110), with cached results and bounded work for complex replacement meshes.
- Fixed Windows linking and removed the macOS cross-build's dependency on an expiring Actions artifact.

## Updating

This is **0.5 RC2**, a prerelease for testing. Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental; Apple Silicon, macOS 15 or newer) to Applications.

Updating from **0.5 RC1 or earlier** requires **Import and play** in the launcher to rebuild Dark Messiah import recipe **51**. Saves and settings carry over.

## Known limitation

Bisection cannot yet be combined with head or limb cuts on the same body (#108). We will revisit this in a later update.
