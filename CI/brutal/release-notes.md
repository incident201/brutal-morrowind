## Combat, Weapons & Controls
- **Player knockdowns:** Exhaustion and NPC kicks off ledges now send the player into a full-body first-person ragdoll, followed by a stand-up animation. Held weapons and shields stay in hand while the player is alive.
- **Ground finishers:** Charged attacks can initiate a ground finisher on a prone enemy above the health threshold when the attack would be lethal, including on-strike enchantment damage over the next three seconds (#97).
- **Stamina & adrenaline:** Increased base player Fatigue regeneration by a further 20% while preserving Athletics scaling. Kills grant 10% adrenaline, or 15% for a ground finisher, with reduced rewards for weak targets and no kill bonus from adrenaline-powered attacks.
- **External combat AI:** Added a tactical combat overlay for Lua-controlled NPCs and a built-in Mercy: CAO compatibility bridge, allowing Brutal guards, dodges, kicks, shield bashes, and weapon recovery while respecting Mercy's surrender, retreat, and spellcasting routines.

## First-Person Body & Weapons
- **Dark Messiah body movement:** Added alternating half-steps, persistent movement cycles during short inputs, eight-direction locomotion, and separate leg, torso, and camera turning with planted-foot turn animations (#102).
- **Weapon grips:** Improved right-hand sword finger placement and added geometry-based handle seating for supported first-person melee weapons (#103).
- **Unarmed hands:** Corrected unarmed arm proportions and added a separate idle-hands option. Disabling the visible first-person body also hides the relaxed unarmed hands (#106).

## Creature Physics, Gore & Visuals
- **Creature ragdolls:** Added geometry-driven ragdolls for creatures, including quadrupeds, flying creatures, and aquatic creatures. Collision shapes follow each model, and kicks scale with creature mass.
- **Humanoid creature dismemberment:** Added head, torso, and limb cuts for supported fleshy humanoid creatures, including supported Tamriel Rebuilt models, with persistent blood decals and natural weapon and shield drops (#47).
- **Corpse dismemberment:** Dead ragdoll bodies can now be cut with melee attacks. Head and limb cuts can be combined on vanilla, Better Bodies, and Robert's Bodies models, with closed wound surfaces, including after saving, loading, and removing equipment (#93).
- **Dismemberment chances:** Separated ordinary charged and light-attack chances, defaulting to 50% and 30%, with individual settings. These also apply to corpse cuts.
- **Impact particles:** Fixed opaque particle rectangles in depth-based post-processing and aligned sparks with their flight direction (#104).

## Objects & Importing
- **Weapon and shield impacts:** Melee strikes, missiles, and shield bashes now push physical world objects (#101).
- **Item collisions & settling:** Improved collision handling for objects next to walls and stopped small items from rolling or rocking indefinitely (#98, #99).
- **Dark Messiah sound language:** Added language selection in the launcher with detection of installed sound packs and English fallback for missing localized sounds (#100).

## Updating
This is **0.5 RC1**, a prerelease for testing. Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental; Apple Silicon, macOS 15 or newer) to Applications.

Updating from **0.4.5** or earlier requires **Import and play** in the launcher to rebuild Dark Messiah import recipe **50**. Saves and settings carry over.
