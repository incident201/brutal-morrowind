## Combat & Weapons
- **Shield weapon wipe:** Added a two-pass blade wipe animation for one-handed long and short blades when carrying a shield, along with a manual weapon-wipe keybind (default **H**, configurable in settings).
- **Sleeve blood smear:** Wiping a bloody blade now leaves a directional blood smear on the first-person sleeve and forearm that fades over time, and faster in water and rain.
- **Shield strap fitting:** Vanilla shield straps now dynamically arch around hands, robes, bracers, and gauntlets in first-person view without clipping.
- **Diagonal power attacks:** Moving diagonally during a charged strike now prioritizes sideways power attacks (respecting the swapped-side setting) instead of falling back to the neutral attack (#89).
- **Rush attack jump-cancel:** Sprint rush attacks can now be canceled into a normal jump and follow-up falling attack without extra forward speed boosts (#56).
- **Fatigue regeneration:** Increased base player Fatigue regeneration by 30% while keeping Athletics scaling.
- **Disarmed gear ownership:** Weapons and shields disarmed or dropped by NPCs in combat or on death are no longer flagged as stolen when picked up.
- **Lethal magic on essential & scripted NPCs:** Enabled 3-second lethal magic and on-strike enchantment compression on essential and ordinary scripted NPCs, while preserving native damage ticks on scripts that check health thresholds, heal, or resurrect—such as duel surrenders (#92).

## NPC Combat AI
- **Sustained melee pressure:** Improved NPC reactions to sustained light and heavy attacks, repeated kicks, and prolonged player blocking.
- **Two-handed & spear combat:** Added counter-kicks for two-handed and spear NPCs and improved their guard interception poses.
- **Attack variety & recovery:** Expanded NPC attack and reaction variety, fixed stalled guard-break approaches, and improved post-flee weapon and shield recovery.

## Gore, Audio & Visuals
- **Arterial blood fountain:** Replaced the static dismemberment blood burst with directional arcing arterial spray jets and pulsing stump splashes that continue tapering after the ragdoll settles (#62).
- **Dismemberment sound:** Imported *Dark Messiah*'s dismemberment chop sound for decapitations, torso bisections, and limb severing (#90).
- **Death voice interruption:** Dying NPCs now cut off ongoing speech to play a native death vocalization—or go silent immediately on decapitation and silent backstabs—while companions no longer play friendly-fire warnings on lethal hits (#91). Configurable via **Interrupt voice on death** in settings.
- **Severed-limb hit audio:** Melee strikes on detached heads, limbs, and bisected torso halves now play impact audio at the actual hit point instead of at the distant main corpse (#95).
- **Blood decals in fog:** Blood pools and decals now preserve the scene's fog veil instead of darkening through heavy fog (#88).

## Physics & Object Grabbing
- **Untouched prop collisions:** Held, dropped, thrown, and kicked items now collide with nearby untouched world items and stay cleanly above thin tabletops and shelves (#83).
- **Stacked & nested items:** Stacked objects and items resting inside bowls, baskets, and platters now wake and fall naturally when their supporting item is moved or removed (#83).
- **Open shelves, desks & hutches:** Replaced sealed collision boxes on open bookshelves, wine racks, writing desks, hutches, and colony shelves with visible-geometry collision so items sit inside compartments and on recessed surfaces; improved kick targeting under overhanging shelves (#85).
- **Carried objects near walls:** Held objects now smoothly lower and fade when approaching walls instead of dropping early (#86).
- **Severed-arm grip:** Detached arms are now gripped naturally by the forearm (#82).
- **Grab theft crime:** Grabbing owned world items now triggers standard theft crime checks.
- **Ragdoll collisions with living actors:** Stabilized ragdoll contacts with living actors so resting corpses sleep cleanly without overlap-driven launches (#84).
- **Robert's Bodies bisection:** Fixed waist bisection and corpse looting crashes on Robert's Bodies meshes (#79).

## Platforms
- **macOS (Apple Silicon, experimental):** Added experimental Apple Silicon `.dmg` builds with a bundled importer runtime, Steam and CrossOver *Dark Messiah* detection, and per-pixel lighting enabled by default (#77).

## Updating
Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental) to Applications. This release uses Dark Messiah import recipe **47** (updated from recipe **45** in **0.4.4** and **0.4.3** for first-person shield-arm grip seating and *Dark Messiah* dismemberment sounds).

Updating from **0.4.4**, **0.4.3**, **0.4.2**, **0.4.1**, **0.4.0**, **0.3.4**, or earlier requires **Import and play** in the launcher to rebuild recipe **47**. Saves and settings carry over.
