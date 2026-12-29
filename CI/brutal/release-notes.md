> [!WARNING]
> **Preview release:** Brutal Morrowind **0.6.0-preview.3** is the third preview build of the next-generation branch (OpenMW 0.52.0, Jolt Physics 5.7.0). It may still contain bugs and regressions — please back up your saves before upgrading and report any issues you encounter.

Brutal Morrowind **0.6.0-preview.3** includes the following changes since **0.6.0-preview.2**.

## Added

- **Charge-vs-charge sword clinches and disarms (#139):** Two opposing charged melee swings (at least 80% strength, facing each other, with the opponent already in combat with the player and in its active swing window) can now lock blades into a clinch. Winning a clinch rolls once to disarm a non-shielded opponent based on strength and weapon-skill difference (0% / 10% / 20%, or 30% when wounded). Metal blades throw sparks from their contact point while locked (wooden spear and halberd hafts do not), and the clinch grind sound pauses across menus and fades out when the contest ends.
- **Upright candelabra and lamp-stand grips (#147):** Tall candelabra and lamp stands now use vertical pole grip fitting and stay upright when carried.
- **Open-basin platter and bowl collision shapes (#148):** Recessed platters, plates, and bowls now use open-basin compound shapes so items sit inside them properly. Props also wake and promote reliably during 120 Hz half-steps and over wider support bounds.
- **Sharp thrown-weapon sticking (#146):** Sharp thrown weapons can now stick into doors, furniture, and soft objects and move with the object they are stuck in.

## Fixed

- **Held objects, bow shots, kicks and thrown weapons (#138, #145, #146):**
  - Held-object grip poses now stay frozen while the game is paused and preserve race bone scale during grip blending (#145).
  - First-person bow shots now converge on the reticle, projectile contact checks follow tighter actor silhouettes, and arrows/bolts continue past empty humanoid capsule margins instead of bouncing off as loose props (#138).
  - Bridged the mid-low kick pelvis and reach trough, ignored floor grazes in kick sweeps, and relaxed late-extension kick speed gates at high frame rates (200 FPS) (#138).
  - Fixed chronological `CAMERA_ONLY` contacts, bounded thrown-weapon surface probes, thin cloth overlays over stone/metal, artificial floor bounces, and expanded wood/cloth surface materials (#146).
- **Terrain and navmesh crashes (#141):** Fixed a use-after-free crash in `HeightfieldSurface` (and the matching `navmeshtool` teardown order) when terrain chunks unload while background navmesh workers are running. Hardened navmesh caching, `SpatialJobQueue`, Recast/LZ4 deserialization, and enabled C++ exception unwinding in Jolt so temporary shape references are released if a collector throws.
- **Exterior cell loading and world lifetimes:** Exterior cells now activate only after terrain collision is ready, `Ptr` updates are preserved across exterior cell border crossings, and dangling references in `ContainerStore` script cleanup, `ScriptManager`, and `AiAvoidDoor` are fixed.
- **Save reload, UI and Lua safety:** Fixed a null `Ptr` crash in the inventory preview when reloading a save during a running game, preserved the source stack and script when a queued `moveInto` loses its destination, validated object handles in async Brutal Lua events, cleaned up global map cameras and modal dialogs on close/reload, and fixed `core.sound.say` subtitle timing and `menu_background.bik` retry loops.
- **Audio, rendering and threading stability:** Fixed OpenAL stream teardown races, pooled `stopTrack`, FFmpeg `AVIOContext` UAF, and `MenuVideo` / video player thread races. Synchronized `L10n` caching, `Groundcover` template lifetimes, `ShaderManager` hot-reload locking, and window resize threading, and hardened `mwrender`, `mwphysics`, `components/nif`, `terrain`, `resource`, and `vfs` against invalid data, NaNs, and teardown races.

## Updating

Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental, Apple Silicon, macOS 15 or newer) to Applications.

Dark Messiah import recipe **79** is unchanged from **0.6.0-preview.1** and **0.6.0-preview.2**. Updating from **0.6.0-preview.1** or **0.6.0-preview.2** requires **no reimport**; updating from **0.5.2** or older still requires **Import and play** once in the launcher to build recipe **79**.

Existing **0.6.0-preview.1**, **0.6.0-preview.2**, and **0.5.2** saves remain compatible. Keep a separate save if you plan to return to **0.5.2**, as it cannot load saves written by **0.6.0-preview.x**.
