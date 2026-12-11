## Combat & Controls

- **Player living ragdolls:** Exhaustion knockouts and NPC ledge kicks now launch the player into a living first-person ragdoll that keeps held equipment until death and blends cleanly into stand-up recovery.
- **Ground finishers & stamina:** Ground finishers now trigger on lethal charged attacks above the health threshold, accounting for three seconds of on-strike enchantment damage (#97). Increased base Fatigue regeneration by a further 20% and added adrenaline kill bonuses (10%, or 15% for ground finishers).
- **Unarmed NPCs & screen blood:** Enabled Brutal combat decisions for unarmed NPCs, including aggressive pursuit, varied punches, dodges, and counter-kicks, and restored the red hit overlay for incoming unarmed Fatigue hits (#109).
- **External AI overlay & Mercy: CAO:** Added an external Lua combat AI overlay and a built-in Mercy: CAO compatibility bridge for guards, dodges, specials, and weapon recovery.
- **Ranged controls & sliding:** Right-click can now cancel crossbow aim and thrown-weapon windups without interrupting crossbow reloads; kicks detach nocked arrows while preserving loaded crossbow bolts (#113). Fixed sliding in place when using Morrowind movement speeds (#118).
- **Combat & magic fixes:** Prevented single kicks near both a corpse and a prop from double-hitting or charging Fatigue twice, enabled single-target spells to hit knocked-down living ragdolls, and applied Brutal difficulty scaling to lethal magic compression.

## First-Person Body & Weapons

- **Dark Messiah body mechanics:** Added half-steps, eight-way diagonal locomotion, persistent movement cycles, and independent leg, torso, and camera turning (#102).
- **Weapon grips & unarmed arms:** Improved right-hand sword finger grips and geometry-based melee handle seating with detached-guard clustering and bounded caching (#103, #110). Corrected unarmed arm proportions and added a separate **Visible unarmed idle hands** toggle (#106).
- **Ranged movement & bows:** Fixed walking, crouching, sprinting, jumping, and sliding while holding a ranged shot with smooth animation transitions both ON and OFF (#113). Corrected the Dark Messiah first-person bow grip, bowstring, arm pose, and attachment bounds (#117).
- **Wall recoil & menus:** Kept recoil arms anchored at the shoulders in corners without disturbing the off-hand shield (#114). Opening and closing menus now preserves first-person camera pose and handles held or queued throws cleanly without stuck windups (#112).

## Creature Ragdolls, Gore & Visibility

- **Creature ragdolls & dismemberment:** Added geometry-driven creature ragdolls with mass-scaled kicks, supported fleshy humanoid creature dismemberment (vanilla, Tamriel Rebuilt, and mod fallback), persistent creature blood decals, natural equipment drops, and reduced physics overhead with improved self-collision and living-NPC pushing (#47, #115, #116).
- **Corpse & combined cuts:** Added corpse dismemberment, combined head and limb severing with closed wound caps across vanilla, Better Bodies 2.2/2.5, and Robert's Bodies models, and separate charged/light dismemberment chances (50%/30% by default, #93).
- **Independent severed parts:** Detached heads and limbs now stay visible and interactive regardless of torso distance, preserving separated anatomical poses across equipment changes and save/load (#111).
- **Ragdoll settling & sparks:** Restricted forced settling to bodies with physical support so submerged and unsupported ragdolls remain free to move, preserved distant ragdoll handoff motion, and fixed spark depth-postprocessing rectangles and velocity alignment (#104).

## Physics, Props & Importing

- **Weapon & projectile prop impacts:** Added melee weapon, ranged projectile, and shield-bash impacts on world objects (#101).
- **Unified prop & missile physics:** Built dynamic item and ricocheted-missile collision hulls from actual visible mesh geometry (including rigged and morphed models), prevented wall phasing on shelves, preserved natural geometric rolling on slopes, and stabilized flat-floor settling (#98, #99, #117).
- **Held objects across transitions & saves:** Held items are cleanly dropped and settled on the floor using real visual bounds when crossing cell doors (#121), held physics state is cleared on save load, and items saved mid-air wake properly under gravity after loading.
- **Dark Messiah sound language:** Added automatic Dark Messiah sound-language selection in the launcher with English fallback (#100).

## Platforms

- **Windows:** Fixed a linker failure affecting release builds.
- **macOS:** Improved Apple Silicon package reproducibility, pinned runtime dependencies, and added fallback Qt download mirrors.

## Updating

Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental; Apple Silicon, macOS 15 or newer) to Applications.

This release uses Dark Messiah import recipe **51** (unchanged from **0.5 RC2**; updated from recipe **50** in **0.5 RC1** and recipe **47** in **0.4.5**). Updating from **0.5 RC2** requires no reimport; updating from **0.5 RC1**, **0.4.5**, or earlier requires **Import and play** in the launcher to rebuild recipe **51**. Saves and settings carry over.

## Known Limitation

- **Combined bisection:** Bisection cannot yet be combined with head or limb cuts on the same body (#108). We will revisit this in a later update.
