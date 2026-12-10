## Combat & Controls

- **Unarmed NPCs:** Enabled Brutal combat decisions for unarmed NPCs, including aggressive pursuit, varied punches, dodges, and counter-kicks (#109).
- **Screen blood:** Restored the red hit overlay for unarmed melee hits that damage Fatigue (#109).
- **Ranged attacks:** Right-click can now cancel crossbow aim and thrown-weapon windups without interrupting crossbow reloads. Kicks correctly detach nocked arrows while preserving loaded crossbow bolts (#113).
- **Sliding:** Fixed sliding in place when using Morrowind movement speeds, including for slower characters (#118).

## First-Person Body & Weapons

- **Ranged movement:** Fixed walking, crouching, sprinting, jumping, and sliding while holding a ranged shot. Bow and thrown-weapon poses blend correctly with smooth animation transitions both enabled and disabled (#113).
- **Bows & arrows:** Corrected the Dark Messiah first-person bow grip, bowstring, and arm pose, and improved settling of ricocheted arrows (#117).
- **Wall recoil:** Kept recoil arms attached at the shoulders, smoothed reactions in corners, and prevented the hands from folding into the camera. One-handed recoil leaves the opposite arm and shield undisturbed (#114).
- **Menus & throwing:** Opening and closing menus preserves the first-person camera pose. Releasing the throw button in a menu returns to normal holding without a stuck windup or an accidental throw (#112).
- **Weapon grips:** Improved handle detection for melee weapons with detached or unusually shaped guards. Cached fitting results and bounded work for complex replacement models (#110).

## Physics, Gore & Visibility

- **Creature ragdolls:** Reduced physics overhead, improved self-collision and settling, and made living NPCs push creature corpses aside more reliably (#115, #116).
- **Supported settling:** Resting fragments settle on physical support while unsupported bodies remain free to move through water or fall after losing support.
- **Severed parts:** Heads and limbs remain visible and interactive independently of the torso's distance, including after equipment changes and saving/loading (#111).
- **Combined cut restores:** Preserved separated head and limb positions after loading, and fixed open limb wounds on combined restores. Checked vanilla, Better Bodies 2.2/2.5, and Robert's Bodies models.

## Platforms

- **Windows:** Fixed a linker failure affecting release builds.
- **macOS:** Improved Apple Silicon package reproducibility, removed reliance on an expiring build artifact, and added fallback download mirrors for Qt.

## Updating

This is **0.5 RC2**, a prerelease for testing. Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental; Apple Silicon, macOS 15 or newer) to Applications.

Updating from **0.5 RC1 or earlier** requires **Import and play** in the launcher to rebuild Dark Messiah import recipe **51**. Saves and settings carry over.

## Known Limitation

- **Combined bisection:** Bisection cannot yet be combined with head or limb cuts on the same body (#108). We will revisit this in a later update.
