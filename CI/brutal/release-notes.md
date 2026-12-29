> [!WARNING]
> **Preview release:** Brutal Morrowind **0.6.0-preview.3** is the third preview build of the next-generation branch (OpenMW 0.52.0, Jolt Physics 5.7.0). It may still contain bugs and regressions — please back up your saves before upgrading and report any issues you encounter.

Brutal Morrowind **0.6.0-preview.3** includes the following changes since **0.6.0-preview.2**.

## Added

- **Charge-vs-charge sword clinches and clinch disarms (#139):** Two opposing charged melee swings (at least 80% strength, facing each other, with the opponent already in combat with the player and in its active swing window) can now lock blades into a clinch. Winning a clinch rolls once to disarm a non-shielded opponent based on strength/weapon-skill difference (0% / 10% / 20%, or 30% when wounded), and metal blades throw sparks from their contact point while locked.
- **Upright candelabra and lamp-stand grips (#147):** Added vertical pole fitting and world-vertical carry orientation for tall candelabra and lamp stands.
- **Open-basin platter and bowl shapes (#148):** Recessed platters, plates, and bowls now use open-basin compound collision shapes, with prop promotion on 120 Hz half-steps and widened support wake bounds.
- **Sharp thrown-weapon sticking (#146):** Sharp thrown weapons can now stick into doors, furniture, and soft objects and track the host object's transform.

## Fixed

- **Held objects, bow shots, kicks and thrown weapons (#138, #145, #146):**
  - Froze held-object grip poses while paused and preserved race bone scale during grip blending (#145).
  - Converged first-person bow shots on the reticle, tightened projectile contact silhouette checks, and let physical projectiles continue past empty humanoid capsule margins instead of bouncing off as loose props (#138).
  - Bridged the mid-low kick pelvis/reach trough, ignored floor grazes in kick sphere sweeps, and relaxed 200 FPS late-extension kick speed gates (#138).
  - Handled `CAMERA_ONLY` contacts chronologically, bounded thrown-weapon surface probes, guarded thin cloth overlays over stone/metal, removed synthetic floor bounce floors, and expanded wood/cloth material classification (#146).
- **Clinch audio and edge cases (#139):** Paused clinch grind sound cleanly on its OpenAL source across menus, faded it out on win/loss/cancellation without restarting on the deadline frame, fell back to armour impact audio when the Dark Messiah contact sound is missing, stopped sparks on wooden spear/halberd hafts, excluded adrenaline follow-throughs / offhand dagger strikes / slide slashes / weak first rush cuts from charged clinches, and used the shared wounded rule for clinch disarms.
- **Terrain, navmesh and Jolt stability (#141):**
  - Fixed the `HeightfieldSurface` use-after-free crash root cause by retaining `LandObject` ownership across background `RecastMeshBuilder` work and Jolt heightfields, and fixed the matching `navmeshtool` `WorldspaceData` teardown order.
  - Enabled C++ exception unwinding in Jolt so temporary `TransformedShape` references are released if a collector throws, fixed `SpatialJobQueue::pop()` rtree removal order, fixed `AsyncNavMeshUpdater` use-after-move, locked `TileCachedRecastMeshManager::getLimitedObjectsRange`, and hardened Recast/LZ4 deserialization and non-finite `VHGT` offsets.
  - Activated exterior cells only after terrain collision is ready, preserved updated `Ptr` returns across cell border crossings (`initObjectInCell`, `AiWander`, `AiTravel`, `ResetActorsVisitor`, `brutalwallpins`), and hardened Jolt body/ragdoll/projectile safety and invalid released-equipment hull recovery.
- **Save reload, inventory, dialogue and script fixes:**
  - Fixed a null `Ptr` crash in `InventoryPreview` when reloading a save during a running game and cleared stale `InventoryPreview` animations on empty `Ptr`.
  - Fixed `moveInto()` and `HitAction` when a live target temporarily has `count == 0` during a same-frame `teleport()`, preserved the source stack and script when a queued `moveInto` loses its destination, and validated async event handles with `isValid()` in Brutal Lua scripts.
  - Fixed `ContainerStore` tombstone UAF in `World::removeContainerScripts()`, `ScriptManager` rehash safety, dangling `AiAvoidDoor` door refs, `core.sound.say` subtitle timing, disabled projectile caster attribution, `fFightStealing` integer read, and `World::getPlayerPtr()` null guards.
  - Fixed `StateManager::deleteGame` last-slot deletion, skipped `.protected` markers for nonexistent save paths, cleaned up `GlobalMap` cameras and modal dialogs (`Alchemy`, `Enchanting`, `Repair`, `Recharge`, `Soulgem`, `MessageBoxManager`, `ItemChargeView`), cleared `DialogueManager` actor/choice state, and stopped retrying broken `menu_background.bik` every frame.
- **Rendering, audio and threading fixes:**
  - Fixed OpenAL stream teardown races, pooled `stopTrack`, FFmpeg `AVIOContext` UAF, and `MenuVideo` / video player thread races.
  - Synchronized `L10n` cache, `Engine` GMST miss tracking, `Groundcover` template `ref_ptr`, `NpcAnimation` sword clinch contacts, and `ShaderManager` hot-reload locking; guarded single-axis zero window resizes and viewer threading around `SDL_WINDOWEVENT_SIZE_CHANGED`.
  - Hardened `mwrender` (`PostProcessor`, `MWShadowTechnique`, `CompositeMapRenderer`, `RigGeometry`, `CutSurface`, `CutRim`, `BloodDecalBinCallback`, `SkyManager`, `ObjectPaging`, `DynamicRigidBatcher`), `components/nif` & `nifosg` (bounded reserves, NaN/div-by-zero guards, YAML null shorthand), `resource`, `terrain`, `myguiplatform`, and `vfs` iterators.
  - Consumed pending FBO invalidation on initial creation, reverted coarse preload mutexes so unrelated chunks preload in parallel, and restored `LoadingScreen` continuous framebuffer capture after first use (restoring throughput in Narsis on RTX 3060 laptops).

## Updating

Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental, Apple Silicon, macOS 15 or newer) to Applications.

Dark Messiah import recipe **79** is unchanged from **0.6.0-preview.1** and **0.6.0-preview.2**. Updating from **0.6.0-preview.1** or **0.6.0-preview.2** requires **no reimport**; updating from **0.5.2** or older still requires **Import and play** once in the launcher to build recipe **79**.

Existing **0.6.0-preview.1**, **0.6.0-preview.2**, and **0.5.2** saves remain compatible. Keep a separate save if you plan to return to **0.5.2**, as it cannot load saves written by **0.6.0-preview.x**.
