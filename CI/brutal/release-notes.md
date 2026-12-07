## Combat, Weapons & Controls
- **Shield weapon wipe & sleeve blood smear:** Added a two-pass per-side blade wipe animation for one-handed long and short blades when carrying a shield, along with a manual wipe keybind (default **H**, configurable in settings). Wiping a bloody blade leaves a fading directional blood smear on the first-person sleeve/forearm (fading faster in water and rain), and vanilla shield straps dynamically arch around hands, robes, bracers, and gauntlets without clipping.
- **Diagonal power attacks & rush jump-cancel:** Moving diagonally during a charged strike now prioritizes sideways power attacks (respecting the swapped-side setting) instead of falling back to the neutral strike. Sprint rush attacks can now be canceled by jumping into a normal jump and follow-up falling attack without carrying extra forward speed boosts (#56, #89).
- **Stamina regeneration & disarm ownership:** Increased base player Fatigue regeneration (1.3×) while preserving Athletics scaling. Weapons and shields disarmed or dropped by NPCs in combat or on death are no longer flagged as stolen when picked up.
- **Lethal magic on essential & scripted NPCs:** Enabled 3-second lethal magic and on-strike enchantment compression on essential and ordinary scripted NPCs, while automatically preserving native damage ticks on MWScript actors that check intermediate health thresholds, heal, or resurrect (such as duel surrender scripts) (#92).

## NPC Combat AI
- **Sustained pressure & guard reactions:** Improved NPC responses to sustained light and heavy melee pressure, repeated kicks, and prolonged player blocking—adding counter-kicks for two-handed and spear users, better move and attack-direction variety, cleaner two-handed and spear guard interception, more reliable guard-break approaches, and improved post-flee weapon and shield recovery.

## Gore, Audio & Visuals
- **Dismemberment audio & arterial blood fountain:** Imported *Dark Messiah*'s dismemberment chop sound for fresh decapitations, torso bisections, and limb severing (#90), and replaced the static dismemberment blood cloud with directional arcing arterial spray jets and pulsing stump splashes that continue tapering after the ragdoll settles (#62).
- **Death voice interruption:** Dying NPCs now immediately stop ongoing speech (and lip-sync) to play a native hurt/death vocalization—or cut cleanly to silence on decapitation and silent backstabs—while preventing dying companions from playing friendly-fire warning lines on lethal hits (#91). Configurable via **Interrupt voice on death** in settings.
- **Positional severed-limb hit audio:** Melee strikes on detached heads, severed limbs, and bisected torso halves now play impact sounds at the actual hit point instead of at the distant main corpse (#95).
- **Fog-accurate blood decals:** Blood pools and decals now preserve the scene's fog veil instead of darkening through heavy fog (#88).

## Physics, Props & Object Grabbing
- **Untouched prop collisions & stacked items:** Held, dropped, thrown, and kicked items now collide with nearby untouched world items instead of passing through them, stay cleanly above thin tabletops and shelves, and automatically wake stacked items and props nested inside bowls, baskets, and platters when a supporting item is moved or removed (#83).
- **Open shelves, desks & hutches:** Replaced overly coarse collision boxes on open bookshelves, wine racks, writing desks, hutches, and colony shelves with visible-geometry collision so items sit cleanly inside compartments and on recessed surfaces, and improved crosshair targeting when kicking props under overhanging shelves (#85).
- **Carried objects & severed arms:** Held objects now smoothly lower and fade when approaching walls instead of dropping early, and detached arms are gripped naturally by the forearm (#82, #86). Grabbing owned world items now triggers standard theft crime checks.
- **Living-actor ragdoll collisions & Robert's Bodies:** Improved ragdoll contact stability with living actors so resting corpses sleep cleanly without overlap-driven launches (#84), and fixed waist bisection and corpse looting crashes on Robert's Bodies meshes (#79).

## Platforms
- **macOS (Apple Silicon, experimental):** Added experimental Apple Silicon `.dmg` packaging with a bundled importer runtime, Steam and CrossOver *Dark Messiah* detection, and per-pixel lighting enabled by default on macOS (#77).

## Updating
Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental) to Applications. This release uses Dark Messiah import recipe **47** (updated from recipe **45** in **0.4.4** and **0.4.3** for first-person shield-arm grip seating and *Dark Messiah* dismemberment sounds).

Updating from **0.4.4**, **0.4.3**, **0.4.2**, **0.4.1**, **0.4.0**, **0.3.4**, or earlier requires **Import and play** in the launcher to rebuild recipe **47**. Saves and settings carry over.
