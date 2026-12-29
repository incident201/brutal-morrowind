> [!WARNING]
> **Preview release:** Brutal Morrowind **0.6.0-preview.4** is the fourth preview build of the next-generation branch (OpenMW 0.52.0, Jolt Physics 5.7.0). It may still contain bugs and regressions — please back up your saves before upgrading and report any issues you encounter.

Brutal Morrowind **0.6.0-preview.4** includes the following changes since **0.6.0-preview.3**.

## Added

- **TTK (Time to Kill) compatibility bridge:** Added a native compatibility bridge for **TTK (Time to Kill)** covering melee/spell difficulty scaling, combat effects, and global/player integration.

## Fixed

- **High-Speed sprinting (#149):** Above Speed 100, forward sprint pace now scales toward `2.3x` (`1144 units/s`) with a smooth fatigue-cost curve capped at `1.4x` (4.29 s per full bar at Athletics 50), so total distance per stamina bar increases monotonically with Speed. This fixes the stamina inversion above Speed 250 that blocked Sotha Sil's Dome of Kasia trap while keeping ordinary running unchanged. First-person Dark Messiah sprint arms and leg IK stride extension stay bounded and synchronized at extreme Speed for both human and beast races.
- **Dynamic prop-NPC impacts:** Fast incoming props no longer turn into ghost sensors on deep actor overlap. Lateral and oblique prop and ragdoll impacts now trigger stagger or living ragdoll knockdowns uniformly based on mass and speed, with per-batch deduplication and stagger cooldown.
- **G-grab poses and object hulls:**
  - Fixed crossbow rear-stock and Huntsman crossbow grips, throwing-star flat pinch, arrow/bolt/dart finger seating inside the fist pocket, stool-seat thumb/finger placement, chair backrest wrap, sack cradle, basket framing, lantern 2H side-cradle, and `urn_01` side grip.
  - Added clean dedicated grips for loose paper sheets, bellows, `dwrv_artifact50`, lute, ash statue, darts, upright candles, welkynd stones, pipes, and hookah.
  - Tall stemmed candelabra and lamp stands now use a 3-section compound collision hull (base, stem, crown), bounded stem-width camera clearance, analytical cylinder finger/thumb wrapping avoiding decorative collars, and steady carry depth without vertical pose snapping.
  - Fixed `curlGripFingers` clamping and eliminated thumb/finger jitter during continuous grip refinement.
- **NPC combat AI:** Clamped 1H and unarmed NPC melee reach, fixed red-zone backstepping, and throttled point-blank leaps.

## Updating

Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental, Apple Silicon, macOS 15 or newer) to Applications.

Dark Messiah import recipe **79** is unchanged from **0.6.0-preview.1**–**0.6.0-preview.3**. Updating from any **0.6.0-preview.x** build requires **no reimport**; updating from **0.5.2** or older still requires **Import and play** once in the launcher to build recipe **79**.

Existing **0.6.0-preview.x** and **0.5.2** saves remain compatible. Keep a separate save if you plan to return to **0.5.2**, as it cannot load saves written by **0.6.0-preview.x**.
