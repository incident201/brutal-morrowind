<p align="center">
  <img src="docs/images/banner.png" alt="Brutal Morrowind" width="520">
</p>

<p align="center"><a href="README.ru.md">Русская версия (RU)</a></p>

**Brutal Morrowind** brings the first-person melee, physics, and gore of *Dark Messiah of Might and Magic* into *Morrowind*: kicks, directional and charged attacks, parries, blade clinches, sliding, adrenaline finishers, ragdolls, and procedural dismemberment — using Dark Messiah's own first-person animations. Brutal Morrowind is based on [OpenMW 0.52.0](https://gitlab.com/OpenMW/openmw/-/tags/openmw-0.52.0).

> [!NOTE]
> No game files are included. Brutal Morrowind uses your own copies of *Morrowind* and *Dark Messiah of Might and Magic*.

## Table of Contents

- [Combat mechanics](#combat-mechanics)
- [Controls](#controls)
- [Engine modifications](#engine-modifications)
- [Requirements](#requirements)
- [Installation](#installation)
- [First run](#first-run)
- [Mod compatibility](#mod-compatibility)
- [Performance](#performance)
- [FAQ](#faq)
- [Building from source](#building-from-source)
- [Credits and license](#credits-and-license)
- [Support](#support)

---

## Combat mechanics

Brutal Morrowind overhauls melee, ranged, and physical combat across one-handed weapons, short blades (including dual daggers), two-handed swords, battle axes, warhammers, spears, halberds, staves, bows, crossbows, and thrown weapons.

* **Contact-based melee & directional strikes:** Guaranteed hit chance by default (weapon skill scales damage instead of RNG misses), swept weapon-arc hit detection, wall recoil, directional light/fast attack chains, charged power attacks, sprint rush strikes, falling strikes, and dual-dagger stealth backstabs.
* **First-person body & weapon animations:** Adapted Dark Messiah first-person animations for every melee weapon family, bows, and thrown weapons, paired with a visible first-person body (FPV), independent leg/torso turning, and sword blood wiping (`H`).
* **Active blocking, parrying & blade clinches:** Hold `RMB` to manually block with a shield or parry with a melee weapon. Click attack while blocking to **shield bash**, counter out of a timed weapon parry into a **blade clinch** struggle, and block or deflect incoming arrows, bolts, and thrown weapons.
* **Kicks, slides & stamina:** Kick (`V`) to stagger enemies, break guard, kick loose objects, or send foes off ledges; crouch out of a sprint (`Shift`) to **slide** and trip opponents (or bowl through multiple enemies at full adrenaline). Dark Messiah-style movement and stamina rules govern sprinting, jumping, attacks, blocks, and exhaustion.
* **Adrenaline & finishers:** Dealing physical damage fills the **Adrenaline** gauge. At full charge, unleash lethal **adrenaline weapon finishers** (with optional slow motion, or guard-breaking disarms against healthy blockers), **adrenaline super kicks**, and **guided ranged finishers**. Adrenaline arrows and bolts can pin a killed enemy to a wall.
* **Ground finishers:** In Dark Messiah first person, stand close to a fallen hostile NPC, face them, hold a melee attack and release while they are still down. No adrenaline is required. The NPC must be below the configured health threshold (30% by default) or the charged strike must be lethal. Allow third person switches to the classic animations, which lack these finishers.
* **Physical projectiles & object grabbing:** Arrows, bolts, and thrown weapons fly on ballistic arcs with locational damage (head/torso/limbs), water drag, sticking in bodies/wood, and ricochets off stone/metal. Grab, carry, and throw loose props, crates, barrels, and furniture (`G`) for momentum-based damage and knockdowns.
* **Ragdolls, blood & procedural dismemberment:** Living and lethal ragdolls for NPCs, creatures (including supported Tamriel Rebuilt creatures), and the player (on exhaustion or ledge kicks). Procedurally sever heads, torsos (waist bisection), limbs, and wrists — on adrenaline finishers, with configurable chances on regular strikes, and on corpses — alongside persistent weapon blood, wall/floor splatters, growing blood pools, and bloody footprints.
* **Dynamic NPC combat AI:** Enemies actively guard and parry with directional IK, dodge, kick, shove with both hands or a shoulder, shield-bash, chain combos, leap from ledges, lunge at retreating targets, recover dropped weapons and shields, fight wounded below 30% health, and grab/throw an exhausted player at 90% health or less. Armed humanoid creatures (such as Dremora and Golden Saints) share these melee tactics alongside their spells and ranged attacks.

> [!TIP]
> **Fully modular:** Every major feature (combat, stamina, adrenaline, ragdolls, dismemberment, FPV, blood, NPC AI) can be toggled independently in **Settings → Scripts → Brutal Morrowind**. Turning all features off restores vanilla Morrowind gameplay while keeping Jolt Physics for collisions and movement. Magic casting itself remains standard Morrowind, with lethal magic transitioning targets into ragdolls.

---

## Controls

In **Settings → Scripts → Brutal Morrowind**, click a binding and press a key, mouse button or digital controller button. Press `Esc` to clear it. By default, hold `RMB` to block or parry, or press it while aiming to cancel a shot. Hold either `Alt` key to walk. These bindings also include sprint (`Left Shift`), kick (`V`), grab/drop (`G`) and wipe weapon (`H`).

## Engine modifications

Because core features like procedural mesh cutting, full-body ragdolls, and directional guard IK cannot be implemented cleanly in Lua alone, Brutal Morrowind modifies OpenMW's C++ subsystems directly:

* **Physics backend replaced with Jolt Physics 5.7.0:** Swapped out Bullet across game modes and tools for multithreaded Jolt Physics, powering actor/creature ragdolls (with joint motors and self-collision), geometry-driven dynamic props and containers, water buoyancy/drag, physical projectile ballistics, and held/thrown object simulation. *(See [Performance](#performance) for worker timings and stress-test results.)*
* **Procedural dismemberment & mesh slicing:** Real-time C++ skeletal mesh cutting with closed wound caps, skin/clothing separation, combined head/waist/limb/wrist cuts in any order, body-replacer support (Better Bodies, Robert's Bodies), and persistent cut poses across save/load and equipment changes.
* **Blood, decal & impact rendering:** Projected world and body blood decals, persistent weapon blood tracking/rendering, growing blood pools with wet-footprint trails, directional arterial spray jets, and velocity-aligned metal impact sparks.
* **First-person body, animation & IK pipeline:** Extended OpenMW's animation and camera systems for visible first-person legs/torso with independent leg/torso/camera rotation, paired animations (clinches, backstabs, ground finishers, throws), procedural directional hit-recoil poses, geometry-based weapon/shield grip fitting, and directional NPC guard IK.
* **Combat geometry, kinetics & NPC AI overlay:** Added swept weapon-segment hit detection, scenery wall-recoil raycasts, sword clinch state handling, Dark Messiah movement/stamina kinetics, and an engine-level NPC combat AI and tactical overlay with control/stance locks for external AI mod compatibility.
* **Dark Messiah asset importer & isolated profile:** Added `brutalmorrowind-import` (extracting and converting animations, sounds, and effects from your own VPK/GCF/loose Dark Messiah files) with launcher integration and separate config/save/data directories so stock OpenMW setups stay untouched.
* **Rendering & hot-path optimizations:** Added scene/skin/decal/particle batching, single-pass cascaded shadow culling, water reflection culling, and OpenMW 0.52 hot-path optimizations — see [Performance](#performance) and [`docs/render-batching.md`](docs/render-batching.md) for details.

---

## Requirements

* **Morrowind** (required).
* **Dark Messiah of Might and Magic** (recommended — provides animations, sounds, and effects; without it, the game falls back to Morrowind animations and disables Dark Messiah-dependent features).

| Platform | Minimum requirements |
| --- | --- |
| **Linux** | Debian 13, Ubuntu 24.04 (updated), Fedora 45 or newer, `x86-64` (glibc 2.38+, GCC 14-compatible C++ runtime, desktop OpenGL libraries) |
| **Windows** | Windows 10 or newer, 64-bit |
| **macOS** *(experimental)* | Apple Silicon (`arm64`), macOS 15 (Sequoia) or newer. Intel Macs are not supported, and macOS builds do not go through the same testing cycle as Windows and Linux. |

---

## Installation

Download the package for your platform from the **Releases** page:

* **Linux:** Unpack `BrutalMorrowind-<version>-Linux-64Bit.tar.gz` anywhere and run `brutalmorrowind-launcher` inside the unpacked folder.
* **Windows:** Run `BrutalMorrowind-<version>-Windows-x64.exe` and launch Brutal Morrowind from the Start menu.
* **macOS *(experimental)*:** Open the `.dmg` image, drag `BrutalMorrowind.app` to Applications, and run it.

> [!TIP]
> **Steam Deck:** Add `brutalmorrowind-launcher` as a non-Steam game and select **Steam Linux Runtime 4.0** as its compatibility tool (the Linux package requires a newer glibc than scout, soldier, or sniper provide). Keep the entire unpacked folder together; Qt and Boost are bundled.

---

## First run

1. **Select Morrowind:** The launcher opens the installation wizard — choose your Morrowind folder.
2. **Select Dark Messiah:** Open the **Dark Messiah** page. If your Steam installation is not detected automatically, choose the game folder or a parent folder containing a single installation.
   * Supports Steam VPK archives (any `*_dir.vpk`), older GCF archives (including inside `mm/`), and an already extracted `mm/` folder. Loose resources override archived copies.
3. **Import and play:** Press **Play** and select **Import and play**. On first run (or when a build requires a newer import recipe), the launcher builds the imported assets from your installed games — allow about a minute.

Run `brutalmorrowind-import --recipe` from the package directory (`./brutalmorrowind-import` on Linux, `brutalmorrowind-import.exe` on Windows) to check the current recipe number. See [`CHANGELOG.md`](CHANGELOG.md) for import changes per release.

### Data locations

Settings, saves, and imported data are stored separately from stock OpenMW:

| Platform | Config / Preferences | Saves & Imported Data |
| --- | --- | --- |
| **Linux** | `~/.config/brutalmorrowind` | `~/.local/share/brutalmorrowind` |
| **Windows** | `Documents\My Games\Brutal Morrowind` | `Documents\My Games\Brutal Morrowind` |
| **macOS** | `~/Library/Preferences/brutalmorrowind` | `~/Library/Application Support/brutalmorrowind` |

> [!NOTE]
> **Upgrading from 0.5.2:** Brutal Morrowind **0.6.0-preview.4** loads Brutal Morrowind 0.5.2 saves. Select **Import and play** once to build the new animations (import recipe **79**). On first load, bodies may shift slightly as they settle. Save in a new slot if you plan to return to 0.5.2, as 0.5.2 cannot load saves written by 0.6.0-preview.4.

---

## Mod compatibility

Ordinary content and graphics mods for OpenMW generally work without issues, while mods that change physics, animations, camera, combat, or controls can conflict.

**Status legend:** 🟢 **Compatible** · 🟡 **Partial / With caveats** · 🔴 **Incompatible (auto-paused)**

| Mod | Status | Notes |
| --- | --- | --- |
| **Better Bodies (2.2 & 2.5)** | 🟢 Compatible | Full support for ragdolls, combined dismemberment with closed wound caps, equipment removal, and save/load. |
| **Robert's Bodies** | 🟢 Compatible | Full support for ragdolls, combined dismemberment with closed wound caps, equipment removal, and save/load. |
| **Tamriel Rebuilt (TR / Tamriel_Data)** | 🟢 Compatible | Works with combat, geometry-driven creature ragdolls/dismemberment on supported TR creatures, and TR model fixes. |
| **Mercy: CAO** | 🟢 Compatible | Works via built-in engine tactical overlay and compatibility bridge (no Mercy fork or patch required). |
| **Take Cover** | 🟢 Compatible | Works standalone and alongside Mercy: CAO; engine control locks prevent steering/evasion conflicts with Brutal moves. |
| **Fair Care** | 🟢 Compatible | Works standalone and alongside Mercy: CAO & Take Cover; engine stance/control locks protect active Brutal moves. |
| **TTK — Time to Kill (1.1)** | 🟢 Compatible | Built-in compatibility bridge applies TTK's health, boss, minimum-damage, magic, fall, and melee/hand-to-hand fatigue multipliers natively inside Brutal's pipeline while keeping dismemberment, wrist wounds, finishers, adrenaline, and kick/bash fatigue balance intact. |
| **QuickLoot (2.09)** | 🟢 Compatible | Built-in compatibility bridge keeps QuickLoot from interrupting active object carry, kicks, slides, clinches, and finishers, and allows kicking or grabbing weapons, props, and containers while hovering over a QuickLoot target while still respecting scripted `DisablePlayerFighting` when QuickLoot is closed. |
| **N'Garde — Active Block and Parry** | 🔴 Incompatible | Direct combat conflict. Conflicting Lua hooks are **auto-paused** while Brutal block, parry, or NPC AI is enabled, and restored when disabled. |
| **Hit Reactions Animated (HRA 2.0.7)** | 🔴 Incompatible | Conflicts with hit/death animations and stagger. Actor scripts are **auto-paused** while Brutal is enabled (menu and Max Yari's Script Services remain active). |
| **ReAnimation v3 (3.3.2)** | 🔴 Incompatible | Conflicts with FP/NPC animation handlers (even with classic FP selected). Handlers and Core/FBA FP clips are **auto-paused** while Brutal is enabled; the API and separate thrown-weapon mesh patches remain active. |
| **Precision & Momentum (2.0.5)** | 🔴 Incompatible | Direct combat, cleave, weakpoint, and time-scale conflict. Local and global scripts are **auto-paused** while Brutal is enabled (menu settings remain preserved) and resume when Brutal is disabled. |

Mods not listed above have not been formally tested — compatibility reports, other body-replacer issues, and bug reports are always welcome.

---

## Performance

In original Morrowind, almost nothing in a scene moves dynamically except NPCs, creatures, and the player. Adding ragdolls, dynamic physics on nearby props, blood decals, and dismemberment naturally carries real CPU overhead.

To keep frame rates high even in demanding areas like Tamriel Rebuilt's Old Ebonheart and Narsis, Brutal Morrowind combines two things:

* **Jolt Physics 5.7.0 is rarely the bottleneck.** Replacing Bullet with multithreaded Jolt cuts background physics time dramatically. In crowded Narsis (103 NPCs + 36 creatures), the physics worker drops from `5.62–7.31 ms` in stock OpenMW 0.52.0 to `0.34–0.43 ms` during walking and combat, and `1.17 ms` while six ragdolls are actively falling. Even in a 378-body free-fall and mass-collision stress test, Jolt `Update()` averages `0.22 ms` in free fall, `0.85 ms` at peak impact, and `0.00 ms` once settled.
* **Additional rendering optimizations offset the cost of Brutal Morrowind's subsystems:**
  * **Sleeping corpse and prop batching:** Merges resting ragdolls and settled dynamic props into static batched drawables, cutting draw calls as bodies and clutter come to rest (waking restores the original nodes).
  * **Dynamic rigid prop and attachment batching:** Batches active dynamic rigid props and rigid equipment attachments into shared draw streams.
  * **Parallel SIMD skinning and skin batching:** Multithreaded CPU skeletal skinning with per-skeleton and world-space streaming vertex batches plus a skeleton traversal fast path.
  * **Batched blood decals and combat particles:** Merges world blood splats and combat particle effects into pooled batched drawables.
  * **Single-pass cascaded shadow culling:** Traverses shadow casters once against the union of all shadow cascades instead of once per cascade, routing drawables via light-space oriented bounding box tests.
  * **Water reflection culling:** Skips the water reflection pass when the water plane does not intersect the view frustum or is completely occluded behind terrain, walls, or buildings (via non-blocking GPU occlusion queries).

Every rendering optimization can be disabled individually via environment variables for diagnostics or A/B testing — see [`docs/render-batching.md`](docs/render-batching.md).

### Benchmarks: OpenMW 0.52.0 vs Brutal Morrowind

Measured on AMD Ryzen 7 6800H + NVIDIA RTX 3060 Laptop (Linux, 1920×1080, VSync off, `3 × 2048` shadows at `8192` distance, distant terrain at `16384` viewing distance, water reflection detail `4`, post-processing enabled) with Tamriel Rebuilt (`TR_Mainland.esm`) and Better Bodies 2.5. Both builds were compiled with the same GCC 14.2 `-O3` / OSG 3.6.5 toolchain; Brutal Morrowind was tested with combat, dynamic props, ragdolls, and gore enabled.

These numbers reflect real measurements on a single hardware and software configuration — actual results and relative gains will vary across different CPUs, GPUs, graphics settings, mod lists, and scenes.

![OpenMW 0.52.0 vs Brutal Morrowind — Frame Rate](docs/images/perf-fps-comparison.png)

![OpenMW 0.52.0 vs Brutal Morrowind — Frame Pipeline and Physics Breakdown](docs/images/perf-frame-breakdown.png)

---

## FAQ

### 1. Is this vibe-coded AI slop?

This mod was created with extensive use of AI. You can call it whatever you like if it amuses you.

It's just a small personal project, and I use the tools that I like and find suitable. I'm not trying to deceive anyone or convince anyone to use them.

So if you hate AI or believe that using AI during mod development is unacceptable, please just ignore this project.

### 2. How does it work? Is it one of those AI merge/passthrough mods where you run two games simultaneously?

This is a modified version of the open-source OpenMW engine that uses animations imported from Dark Messiah of Might and Magic. No passthrough.

It runs just like the normal OpenMW engine. Dark Messiah files are only used as a source of animations and resources.

### 3. Do I really need to have my own copy of Dark Messiah? Why?

You need your own installed copy of the game. Animations and resources from Dark Messiah are not included in this repository for obvious legal reasons.

The launcher imports the resources from your game files when you choose **Import and play**.

### 4. Why do you need these engine modifications? Wasn't Lua scripting enough?

This is a conscious choice. OpenMW's Lua scripting capabilities give you a lot of possibilities, but they were not enough to implement everything planned (e.g. procedural dismemberment) for this mod.

If you think this is the wrong way to do it, feel free to create your own version in whatever way you like.

### 5. Are you planning an MWSE version?

Only OpenMW is supported.

MWSE is great, but it does not provide access to the proprietary Gamebryo engine itself. I chose OpenMW because it's open-source and can be modified directly.

---

## Building from source

Use CMake 3.20 or newer. CMake downloads and verifies [Jolt Physics 5.7.0](https://github.com/jrouwe/JoltPhysics/releases/tag/v5.7.0) and links it statically. To use a local checkout of the same tag, configure with `-DFETCHCONTENT_SOURCE_DIR_JOLTPHYSICS=/path/to/JoltPhysics` (the path must contain `Build/CMakeLists.txt`). The default x86-64 build uses SSE2; on a compatible CPU you can enable `-DOPENMW_JOLT_AVX2=ON` (also requires FMA, F16C, BMI, and LZCNT).

**Linux** (in the release container via Docker or Podman; package is written to `dist/`):

```sh
docker build -t brutal-linux -f CI/brutal/linux.Containerfile CI/brutal
docker run --rm -v "$PWD:/src" -w /src brutal-linux bash CI/brutal/build-linux.sh /src/build-linux /src/dist
```

* **Windows:** Built by `.github/workflows/windows.yml`.
* **macOS *(experimental)*:** Built by `.github/workflows/macos.yml` using `CI/brutal/build-macos.sh`.

Any other build follows the [OpenMW build instructions](https://wiki.openmw.org/index.php?title=Development_Environment_Setup). The Dark Messiah importer also requires its Python runtime:

```sh
python3 tools/dm-import/package_python.py <dir>
cmake -DBRUTAL_PYTHON_RUNTIME=<dir> ...
```

---

## Credits and license

Brutal Morrowind is licensed under the GNU General Public License version 3 (see [`LICENSE`](LICENSE)).
It is built on OpenMW (see [`AUTHORS.md`](AUTHORS.md)) and uses code and libraries from the projects listed in [`CREDITS.md`](CREDITS.md). It was developed with the help of AI.

*Morrowind* is a trademark of Bethesda Softworks. *Dark Messiah of Might and Magic* is a trademark of Ubisoft. Brutal Morrowind is not affiliated with either.

---

## Support

The best way to help the project is to play, test new releases, and report bugs, regressions, mod compatibility issues, and anything else that feels off. Feedback and suggestions on balance and mechanics are also very welcome.

Following requests from the community, optional support is also available via [Boosty](https://boosty.to/incident201/donate). Donations are entirely optional — the project will remain free and open source, with no paywalls, exclusive features, or early access for supporters.
