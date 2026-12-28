> [!WARNING]
> **Preview release:** Brutal Morrowind **0.6.0-preview.2** is the second preview build of the next-generation branch (OpenMW 0.52.0, Jolt Physics 5.7.0). It may still contain bugs and regressions — please back up your saves before upgrading and report any issues you encounter.

Brutal Morrowind **0.6.0-preview.2** includes the following changes since **0.6.0-preview.1**.

## Added

- **Rebindable guard and walk controls (#137):** Block/parry (default `RMB`) and walk (default `Left Alt` / `Right Alt`) can now be rebound in **Settings → Scripts → Brutal Morrowind**. Selecting either `Alt` key restores the `Left Alt` / `Right Alt` pair. Pressing `Esc` clears a binding cleanly, and rebinding guard away from `RMB` restores normal `RMB` inventory access. Legacy shared `RMB` bindings continue to coexist with inventory when guard is available.
- **Ranged wall pins and finishers:** Unresisted adrenaline arrows and bolts can now pin killed enemies to walls and doors. The engine checks real surface clearance and missile length, moves pinned bodies with doors, preserves pins across save/load, and recovers the exact arrow or bolt once on pull-out. Guided bow and crossbow finishers now track the body (thrown weapons still aim at the head), and ordinary shots push the struck body part along the incoming flight path, including its vertical component.
- **Book and scroll pocket-take (#138):** Taking an unscripted world book or scroll from its reader in Dark Messiah first person plays the pickup animation while preserving native ownership, crime, stack-count, and save/load semantics. Scripted, container, and out-of-reach books keep the standard `ActionTake` behavior.
- **Dynamic non-carriable lights:** Candles and lamps that cannot be carried can now settle, stack, tip over, and be moved as dynamic physics props.
- **Reorganized settings menu:** Split the Brutal Morrowind settings page (main, Dark Messiah stamina, and Adrenaline groups) into labeled sections with descriptions and compact grouped indentation.
- **Real-time exhaustion heartbeat fading:** Added the `ambient.setSoundFileVolume` Lua API with immediate OpenAL updates so the exhaustion heartbeat fades smoothly in real time.

## Fixed

- **Travelling followers and coincident actors (#135):** After loading the player's destination cell, travelling followers are checked against the floor, horizontal path, and standing hull and moved onto clear footing off the shared marker. Peaceful actors standing at the exact same center can now step apart instead of blocking each other.
- **Player grab throws:** NPC grab throws capture the fitted skeleton pose before disabling the paired clip and apply the final pull to the chest and head while preserving the planned center-of-mass velocity. In-place drops now cleanly separate the two actors.
- **Carried objects and grips:** Kept carried props steady over steps and preserved finger contact during `G` grabs. Two-handed loads slide past obstructions and share elbow corrections across the rim. Reachable stool seats are held from the sides with thumbs braced on top and tuck inward before the elbows run out of room at a wall.
- **Dynamics interpolation:** Severed hands and impaling weapons now interpolate smoothly on the Jolt dynamics clock while keeping saves and wall-pin collision poses authoritative. Render interpolation stays continuous when dynamics switch between full and half steps.
- **First-person halberd:** Carried the first-person halberd beside the left ribs and eased the rear grip smoothly into attacks, alongside halberd animation fixes.
- **Combat, scenery and physics contacts:** Fixed ground-finisher victim recovery (wounded NPCs below the threshold stay down at least 2.75 s on land when ground finishers are enabled, and dropped items no longer block access to the torso), Jolt lateral and furniture contacts, chair armrest and shelf panel triangle clipping, `propStrengthScale` NaN guards, the late-extension kick gate, inset-door material overrides, staff rush elbow/motion, wall bounce material resets, and `RigGeometry` primitive-functor fallback on stale streamed vertices.
- **Safety and documentation:** Tightened Lua/C++ safety guards across ragdoll, combat, exhaustion, slide, and camera scripts. Updated documentation and localization to reflect the 90% health threshold for NPC grabs against an exhausted player (#136), rebindable controls, ground finishers, and ranged wall pins.

## Performance

- Buffered two rendered poses for ragdoll animation sampling and computed bone velocities only when entering ragdoll, clearing stale pose pairs on creature rig changes.
- Checked idle NPC pickup clips on gear refresh and before starting a new search while continuing to validate active claims and animations every frame.
- Shared rigid-piece checks between actors and props, skipping unnecessary downcasts for plain geometry.

## Updating

Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental, Apple Silicon, macOS 15 or newer) to Applications.

Dark Messiah import recipe **79** is unchanged from **0.6.0-preview.1**. Updating from **0.6.0-preview.1** requires **no reimport**; updating from **0.5.2** or older still requires **Import and play** once in the launcher to build recipe **79**.

Existing **0.6.0-preview.1** and **0.5.2** saves remain compatible. Keep a separate save if you plan to return to **0.5.2**, as it cannot load saves written by **0.6.0-preview.x**.
