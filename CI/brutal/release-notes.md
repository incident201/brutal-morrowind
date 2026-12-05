## 0.4.4 Hotfix — Missing Quest Corpses
- **Placed corpses:** Fixed ragdoll activation and saved bone transforms for NPCs outside actor processing range, which could send existing corpses far away and make quests such as the missing tax collector impossible to find (#78, related to #50).
- **Automatic save recovery:** Severely displaced pre-placed corpses are returned to their original locations when loading affected saves. The same NPC reference, inventory and quest state are preserved; disposed or disabled bodies are not recreated. Recovery also survives saving again before approaching the corpse.
- **Updating from 0.4.3:** Replace the Linux package or run the Windows installer. No new game or Dark Messiah reimport is required (recipe **45**, unchanged).

## Melee Combat & Weapons
- **Unarmed & weapon draws:** Added *Dark Messiah* first-person unarmed hands (using the relaxed *Dark Messiah* idle pose without equip/unequip camera bob) and full weapon draw animations, with smoothly damped arm pitch blending.
- **Block-canceling:** Ordinary melee attacks and bow draws can now be canceled directly into a block.
- **Airborne attack preparation:** Pressing attack in midair now immediately raises the weapon to prepare a falling strike.
- **Directional attack option:** Added a setting to swap left and right sidestep attacks.
- **Slide rebalance:** Sliding now requires a real run-up and an upfront Fatigue cost, pauses Fatigue regeneration while sliding, stops on the first struck target, and no longer triggers point-blank knockdowns during entry.
- **Adrenaline rebalance:** Reworked adrenaline around risk-reward combat with a higher base charge threshold, multipliers for strike style, combat tempo, and multiple enemies, riposte-gated bonuses with diminishing returns for clinches and perfect shield blocks, faster decay out of combat and during combat lulls, reduced gain from weak critters and low-level foes, and penalties for taking unblocked damage or actively healing mid-fight. Full (100%) adrenaline stays locked in combat (still drained by active healing, clinch loss, leaving combat, or spending), decay/lulls pause during active windups, attacks, blocks, and combat moves (up to 20 seconds between exchanges below 100%), and passive equipment regeneration or Absorb Health no longer count as active healing.
- **Adrenaline vs. active guard:** Adrenaline melee finishers hitting an active parry or shield block on a non-wounded NPC (30% health or higher) now disarm the weapon or knock the shield away with a guard break instead of killing through guard; wounded enemies (below 30% health) are still executed through block.
- **Sword clinches:** Added per-target and global clinch cooldowns, Fatigue entry requirements and cost, entry click grace, strength- and skill-scaled struggle clicks, and weapon-scaled clinch loss damage.
- **Ordinary dismemberment & lethal impact:** Lethal charged melee blows carry directional momentum into ragdoll and now have a configurable chance to dismember without adrenaline (30% by default, 1.5× on neck slashes, without slow motion). An optional setting also allows fast/light killing blows to dismember.

## Ranged Combat & Magic
- **Crossbows:** Added ranged adrenaline finishers (guided lethal headshots with slow motion) for crossbows, isolated crossbows to the vanilla first-person arm skeleton with stabilized camera alignment, and preserved *Dark Messiah* first-person kicks and slides.
- **Thrown weapons:** Compensated throwing stars, darts, and knives for physical projectile gravity so quick throws cross a room cleanly and charged throws maintain a flat, readable arc.
- **Projectiles in ragdolls:** Arrows, bolts, and thrown weapons now collide with and stick into dead corpses and knocked-down ragdolls, can be recovered by looting, and leave blood marks and subtle impulses without granting Marksman XP or triggering crime on corpses.
- **Lethal magic ragdoll:** Lethal magic hits within a 3-second window now transition NPCs directly into ragdoll.
- **Bound Dagger off-hand equip:** Fixed Bound Dagger disappearing when cast with a short blade in the main hand—it now equips in the off-hand and restores the previous off-hand item when the spell expires.

## NPC AI & Difficulty
- **Dark Messiah NPC combat moves:** Melee NPCs now perform physical side and back dodges (without i-frames), shield bashes, and kicks to break prolonged player guards, adapt to repeated kicks, vary their responses when their block is attacked, and chain fourth-direction and fast two-hit attacks.
- **Adaptive shield blocking & stamina:** Shield-bearing NPCs read held charged strikes aimed at them and raise a timed guard that absorbs ordinary charged hits while they have enough Fatigue; adaptive NPCs also regenerate Fatigue steadily in combat after short action delays.
- **Brutal difficulty curve:** Replaced Morrowind's extreme ±6× difficulty scaling with an asymmetric Brutal combat curve across physical weapons, elemental shields, and actor-vs-actor offensive health-damage and absorb magic. Heavy-hit stagger thresholds are evaluated before difficulty scaling, and higher difficulty sharpens NPC combat reactivity and Fatigue recovery.

## Movement, Swimming & Stamina
- **First-person swimming:** Ported *Dark Messiah* bare-handed swimming animations and an upright water-treading body animation, kept armed and spell stances available in water, and stabilized the camera near the water surface.
- **Jump Fatigue cost:** Jumping now spends Fatigue by default in Dark Messiah stamina mode, scaled by Acrobatics and encumbrance without knocking the player out at zero Fatigue.

## Physics, Ragdoll & Dismemberment
- **Interactive resting ragdolls:** Resting corpses and severed heads and limbs now react physically to moving characters' feet, slides, player melee strikes (with hit sound and blood decals), and thrown objects before settling back to sleep.
- **Better Bodies dismemberment:** Added support for Better Bodies in dismemberment and corpse looting, and closed arm cut caps cleanly.
- **Wall collision & recoil:** Prevented ragdolls and recovering actors from phasing through walls, and ignored overhead ceilings and corridor sidewalls during weapon wall-recoil checks.

## Camera & First-Person Visuals
- **First-person shields:** Fixed upside-down *Dark Messiah* first-person shields across vanilla, expansion, and modded shields, and re-centered and bounded tall tower shields so they no longer block the center of the screen.
- **First-person armor visibility:** Only the player's pauldrons are hidden in first-person view instead of hiding additional upper-body armor.
- **Kicks & sprint momentum:** Unarmed kicks now use the authored body and camera motion with synchronized leg blending, and sprint attack impulses stay grounded on slopes and jumps.

## Settings
- **Dark Messiah Stamina subsection:** Moved stamina options into a dedicated **Dark Messiah Stamina** subsection with independent controls for regeneration, combat costs, sprint cost, vanilla run/swim/sneak drain, and jump stamina mode.
- **Adrenaline subsection:** Moved adrenaline options into a dedicated **Adrenaline** subsection with high-level regulators for mode (**Aggressive** / **Classic**), **Gain rate** (25–200%), and **Penalties** (**Standard** / **Damage only** / **Off**), automatically migrating legacy settings.
- Added settings for ordinary lethal dismemberment chance, fast-attack dismemberment, and swapping left/right directional attacks.

## Installer & Bug Fixes
- **Windows upgrades:** The Windows installer now preserves the existing installation directory across upgrades, uses a stable Start Menu folder name, and displays the Brutal Morrowind version.
- Fixed combat, held-attack, kick-knockout, slide (including spell-stance slides with a weapon equipped), on-strike magic, shallow-water NPC ledge checks, and animation/render state transitions.

## Changes Since 0.4.0 Pre-Release
- **Adrenaline combat protection & active-only heal tracking:** Full (100%) adrenaline now stays locked during combat (immune to decay, lull drain, and unblocked damage penalties; still drains on active healing, clinch loss, leaving combat after the 5-second grace period, or spending). Decay and lull timers pause during windups, swings, blocks/parries, kicks, slides, special attacks, and clinches (capped at 20 seconds between active exchanges while below 100%), committed finishers are never canceled mid-swing, and only active healing (spells, potions, scrolls, cast-when-used items) penalizes adrenaline—excluding Constant Effect worn regeneration, permanent abilities, and Absorb Health.
- **Unarmed idle pose & camera fixes:** Retargeted *Dark Messiah* unarmed idle hands to the relaxed *Dark Messiah* stance without look-pitch drift, eliminated equip/unequip camera bob, smoothly damped arm pitch blending across controller rebuilds, stopped unarmed kick torso animations from whipping idle arms, and kept the first-person camera anchored when jumping in place while looking down.
- **Weapon visibility after object grab/throw:** Fixed equipped weapons staying invisible (including during the blood-wipe sheath animation) after grabbing or throwing objects.
- **Sprint rush, ground finishers & kicks:** Sprint rush charges now use the horizontal slash windup and block mid-rush jumping, ground finishers no longer launch prone ragdoll victims away from the blade, kicking while crouched is prevented (keeping standing camera height if sneak is pressed mid-kick), and kick swing/impact audio now plays reliably at normalized volumes against props, crates, doors, and solid surfaces.
- **Object grabbing, item kicks, HUD & ragdoll persistence:** Heavy and long gear (Daedric armor/weapons, polearms, staves) can now be grabbed cleanly, dynamic props and ragdolls collide with floor rugs and mats, ragdoll bone poses save and restore cleanly across save/reload, item kicks aim from the crosshair/eye (supporting alchemy apparatus and carriable lights), and living targets show the enemy health bar when struck by kicks, bashes, slides, ledge falls, and thrown objects.
- **Severed corpse & weapon blood decals:** Blood decals now project onto decapitated, bisected, and limb-severed corpses as well as onto weapons striking red-blooded corpses.
- **Water crash & NSIS Start Menu:** Fixed a water `RefractionCamera` crash when secondary cameras lack a `PostProcessor`, and stabilized the Windows NSIS Start Menu folder name across versions.

## Changes Since 0.4.1 Pre-Release
- **Windows adrenaline hotfix:** Grouped constants and combat-tracking state in `adrenaline.lua` into local tables to stay well under stock LuaJIT's 60-upvalue-per-function limit, fixing the regression in `0.4.1` where adrenaline (HUD bar, fullscreen effect, charging, and finishers) failed to load on Windows builds.

## Changes Since 0.4.2 Pre-Release
- **Ground finishers:** Dual daggers now use Dark Messiah's dedicated ground-finisher animation, including its grip changes and camera motion. Sword finishers keep the left hand on the reversed hilt, and victims react locally to the impact and blade pull-out without being launched away.
- **Unarmed first-person framing:** Corrected the idle arms' alignment with the body and camera, keeping the relaxed hands in their intended position when looking down.
- **Kicks against corpses and items:** Corpse kicks apply their impulse only to the struck body part, with joints carrying the response through the ragdoll. Items rotate from the actual surface contact, including hits near a sword's tip; weapon and shield kicks also preserve their mass, respond to weight, match boot-contact timing, and settle cleanly.
- **Charged attacks at cliffs:** Surviving NPCs struck toward a nearby cliff now fall into ragdoll with the charged blow's directional momentum. This applies to real drops, including bridge ends and ledges; furniture and ordinary stairs do not trigger it.
- **Blood on severed bodies:** Fixed opaque blood rectangles, missing decals, and seams on severed heads, helmets, limbs, and bisected corpses. Post-mortem melee blood marks now survive save/reload.
- **Object grabbing in menus:** Opening the inventory or another menu now preserves a held object and ignores grab/throw input until gameplay resumes.
- **NPC retreat after loading:** Wounded NPCs resume their remaining retreat time after save/load instead of losing or restarting the countdown. Older saves still load, but cannot restore a timer that was never saved.

## Updating
To update from **0.4.3**, replace the Linux package or run the Windows installer; the existing Dark Messiah import (recipe **45**) is reused. Affected saves are repaired automatically, and saves and settings carry over.

Updating from **0.4.2**, **0.4.1**, **0.4.0**, **0.3.4**, or earlier requires **Import and play** in the launcher to rebuild recipe **45**.
