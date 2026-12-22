<p align="center"><a href="README.ru.md">RU</a></p>

# Brutal Morrowind

Brutal Morrowind is Morrowind with the combat of Dark Messiah of Might and Magic: kicks,
directional and charged attacks, parries, sliding, adrenaline finishers, ragdolls and dismemberment,
with Dark Messiah's own first-person animations. It is a fork of [OpenMW](https://openmw.org) 0.52 RC4.

No game files are included. Brutal Morrowind uses the games you own.

## Requirements

* Morrowind.
* Dark Messiah of Might and Magic, for its animations, sounds and effects. Without it the game runs
  with Morrowind's animations and the features that need Dark Messiah's are turned off.
* Linux: Debian 13, Ubuntu 24.04 with updates, Fedora 45 or a newer distribution,
  x86-64 (glibc 2.38+, GCC 14-compatible C++ runtime and desktop OpenGL libraries).
* Windows: Windows 10 or newer, 64-bit.
* macOS (experimental): Apple Silicon (`arm64`), macOS 15 (Sequoia) or newer.
  Intel Macs are not supported. macOS builds do not go through the same testing cycle as the Windows and Linux builds.

## Installation

Download the package for your system from the Releases page.

* Linux: unpack `BrutalMorrowind-<version>-Linux-64Bit.tar.gz` anywhere and run
  `brutalmorrowind-launcher` in the unpacked folder.
* Windows: run `BrutalMorrowind-<version>-Windows-x64.exe` and start Brutal Morrowind from the
  Start menu.
* macOS (experimental): open the `.dmg` image, drag `BrutalMorrowind.app` to Applications, and run
  it.

On Steam Deck, add the launcher as a non-Steam game and select Steam Linux
Runtime 4.0 as its compatibility tool. The Linux package requires a newer glibc
than the scout, soldier and sniper containers provide. Keep the whole unpacked
folder together; Qt and Boost are bundled.

## First run

1. The launcher opens the installation wizard. Choose your Morrowind folder.
2. Open the Dark Messiah page. If the launcher doesn't find your Steam installation, choose
   the game folder or the parent folder containing a single installation.
   Steam VPK archives, older GCF archives (including those inside `mm/`) and an already
   extracted `mm/` folder are supported. Loose resources override the same files in archives.
   VPK directory archives may have any name ending in `_dir.vpk`.
3. Press Play and choose **Import and play**. The launcher builds the import from your installed
   games on first use or when the build requires a newer recipe. Allow about a minute.

Run `brutalmorrowind-import --recipe` from the package directory to see its recipe number
(`./brutalmorrowind-import` on Linux, `brutalmorrowind-import.exe` on Windows). See the
[changelog](CHANGELOG.md) for the import changes in each release.

Settings, saves and the imported data are kept apart from OpenMW's: in `~/.config/brutalmorrowind`
and `~/.local/share/brutalmorrowind` on Linux, in `Documents\My Games\Brutal Morrowind` on Windows,
and in `~/Library/Preferences/brutalmorrowind` and `~/Library/Application Support/brutalmorrowind`
on macOS.

The `nextgen` branch loads Brutal Morrowind 0.5.2 saves. Select **Import and play** once
to build the new animations with import recipe 54.
When you load an older save, a body can shift slightly as it settles on the ground.
Save in a new slot if you plan to return to 0.5.2. It cannot load saves written by `nextgen`.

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

### 6. Can you play through the entire game like in normal Morrowind, or is this just a staged demo?

Yes you can. The full Morrowind game is still here. You can start a new game, create a new character, and play normally.

Apart from the combat modifications, it's just OpenMW.

### 7. What about balance? Doesn't this mod just make your character OP? How does it integrate with Morrowind's RPG mechanics?

Balance is actively being worked on, is not finished yet, and will keep changing in future versions.

Right now the main focus is improving NPC combat AI so enemies behave more dynamically and react better to what the player does, rather than retuning raw HP and damage numbers for the player or NPCs. The goal isn't to turn Morrowind into a super hardcore, unforgiving game where a couple of mistakes kill you, but to make fights more varied, active, and visually engaging.

In practice, that means prioritizing mechanics that punish passive playstyles (like holding block indefinitely or backpedaling) and mindless light-attack spamming, so you have a reason to use the full moveset and experiment instead of falling back to overly cautious turtle-style combat. The combat system will keep evolving with an effort to stay as flexible and customizable as possible, though if you want tightly tuned vanilla RPG progression right now, keep in mind that balance is still a work in progress.

### 8. I've never played Morrowind before and want to play it for the first time with this mod. Is that a good idea?

I would definitely not recommend that.

This is not some lore-friendly, perfectly balanced mod. Morrowind's RPG system was not designed for this kind of action-style combat. In its current state, this mod will break the game's balance.

Keep that in mind.

### 9. Is the magic system also changed? Do you have any plans for magic?

The combat changes cover melee weapons, bows, and thrown weapons. Two-handed swords,
battle axes, warhammers, spears, and halberds have their own adapted first-person animations.

### 10. I only want ragdoll physics / FPV / (something else) from the mod, but I don't want the other features. Is that possible?

Yes. In the **Scripts → Brutal Morrowind** section of the game settings, you can enable or disable mod features independently.

Turning off all Brutal Morrowind features keeps the original game mechanics.
Jolt Physics 5.7.0 still handles collisions and movement.

## Mod compatibility

Brutal Morrowind is a modified OpenMW engine. Ordinary content and graphics mods that work with OpenMW generally work fine, while mods that modify physics, animations, camera, combat, or controls can conflict.

### Supported and tested

* **Better Bodies (2.2 & 2.5) and Robert's Bodies:** Supported, including ragdolls, combined head and limb dismemberment with closed wound surfaces, equipment removal, and save/load. If you use a different body replacer and something breaks, please open an issue.
* **Tamriel Rebuilt (TR / Tamriel_Data):** Supported. Works alongside Brutal Morrowind's combat, ragdoll physics, and gore, including geometry-driven creature ragdolls and dismemberment on supported TR creatures (animals and fleshy humanoid creatures) as well as TR-specific model fixes (such as Dremora Sharpshooter armor and cattle tail poses on save/load).
* **Mercy: CAO:** Supported via the built-in engine tactical overlay and compatibility bridge (no Mercy fork or patch required). Mercy keeps driving high-level combat behavior (warnings, surrender, retreat, hiding, strafing, custom spells, attack bursts), while Brutal Morrowind preserves active shield/weapon guard with directional IK, missile blocking, reactive dodges, shield bashes, melee/bow kicks, 1H special attacks (`AttackRight` / `AttackFast`), weapon/shield pickup, leaps, lunges, and grabs/throws against an exhausted, badly wounded player. The bridge pauses Mercy's combat and locomotion during locked Brutal moves and returns control afterwards.
* **Take Cover:** Supported standalone and alongside Mercy: CAO. Brutal Morrowind yields while Take Cover runs an actor to cover, keeps them hidden from unreachable enemies, or repositions a ranged attacker for a clear shot. In the other direction, engine-level control locks prevent Take Cover's ranged evasion and steering writes from overwriting active Brutal guards or full-body/paired actions (leaps, lunges, clinches, grabs, pickups, special attacks).
* **Fair Care:** Supported standalone and alongside Mercy: CAO and Take Cover. Brutal Morrowind yields while Fair Care retreats to self-heal, runs to heal a partner, or opens its brief item-heal window. Engine-level stance and control locks prevent Fair Care from forcing a spell-stance switch (`setStance`) or steering overrides in the middle of a locked Brutal full-body or paired action; healing proceeds cleanly once the action ends.

### Direct conflicts

* **N'Garde — Active Block and Parry:** **Direct conflict (automatically paused while Brutal combat is enabled).** Both Brutal Morrowind and N'Garde replace active shield blocking, weapon parrying, shield bash, stagger/hit-recovery, and NPC melee spacing and attack windups. Letting both run at once breaks combat: N'Garde zeroes player movement on stagger, blocks `Use` inputs, plays conflicting guard/idle animations over Dark Messiah clips, cancels hit-recovery animations, intercepts `Hit` events (double-draining fatigue/durability and parrying Brutal kicks/bashes), and fights Brutal's NPC spacing and Mercy: CAO. Because N'Garde is included in common Modding-OpenMW lists and is often left enabled by mistake, Brutal Morrowind detects it and **automatically pauses N'Garde's conflicting Lua hooks** through N'Garde's own switches and runtime interface (without modifying N'Garde's files) whenever Brutal's active block, parry, or NPC combat AI is enabled. If you turn off Brutal Morrowind (or disable its block, parry, and NPC combat AI), your original N'Garde settings are automatically restored.
* **Hit Reactions Animated (HRA)** is automatically paused whenever Brutal Morrowind is enabled. HRA can add a flinch after damage even when an attack should cause no stagger. It also replaces hit and death animations by changing which bones they control. Brutal pauses both HRA actor scripts for the player, NPCs and creatures. Turn off Brutal's main switch to resume HRA with its current settings. The HRA menu and Max Yari's Script Services remain available. Tested with HRA 2.0.7. Its animation files and blend configuration stay mounted while its data directory is enabled.
* **ReAnimation v3** is automatically paused while Brutal Morrowind is enabled, including when you select classic first-person animations. Brutal suspends the API's animation handlers for the player, NPCs and armed creatures. It also skips the first-person clips from Core and the optional FBA pack, even if you have unchecked both ReAnimation scripts. Turn off Brutal's main switch to restore the mounted clips and enabled scripts. The ReAnimation interface stays available to dependent mods. Max Yari's Script Services and separate thrown weapon mesh patches are unaffected. Tested with ReAnimation 3.3.2.

For mods not listed above, you'll have to check compatibility yourself — bug reports and compatibility issues are always welcome.

## Performance

In original Morrowind, almost nothing in a scene moves dynamically except NPCs, creatures, and the player. Adding ragdolls, dynamic physics on nearby props, blood decals, and dismemberment naturally carries real CPU overhead.

To keep frame rates high even in demanding areas like Tamriel Rebuilt's Old Ebonheart and Narsis, Brutal Morrowind combines two things:

* **Jolt Physics 5.7.0 is rarely the bottleneck.** Replacing Bullet with multithreaded Jolt cuts background physics time dramatically. In crowded Narsis (103 NPCs + 36 creatures), the physics worker drops from `5.16–5.92 ms` in stock OpenMW 0.52 RC4 to `0.26–0.31 ms` during walking and combat, and `0.91 ms` while six ragdolls are actively falling. Even in a 378-body free-fall and mass-collision stress test, Jolt `Update()` averages `0.14 ms` in free fall, `0.58 ms` at peak impact, and `0.03–0.04 ms` once settled.
* **Additional rendering optimizations offset the cost of Brutal Morrowind's subsystems.** Alongside optimizing its own physics, ragdoll, and gore paths, the engine adds several OpenMW rendering optimizations:
  * **Sleeping corpse and prop batching:** merges resting ragdolls and settled dynamic props into static batched drawables, cutting draw calls as bodies and clutter come to rest (waking restores the original nodes).
  * **Dynamic rigid prop and attachment batching:** batches active dynamic rigid props and rigid equipment attachments into shared draw streams.
  * **Parallel SIMD skinning and skin batching:** multithreaded CPU skeletal skinning with per-skeleton and world-space streaming vertex batches plus a skeleton traversal fast path.
  * **Batched blood decals and combat particles:** merges world blood splats and combat particle effects into pooled batched drawables.
  * **Single-pass cascaded shadow culling:** traverses shadow casters once against the union of all shadow cascades instead of once per cascade, routing drawables via light-space oriented bounding box tests.
  * **Water reflection culling:** skips the water reflection pass when the water plane does not intersect the view frustum or is completely occluded behind terrain, walls, or buildings (via non-blocking GPU occlusion queries).

Every rendering optimization can be disabled individually via environment variables for diagnostics or A/B testing — see [`docs/render-batching.md`](docs/render-batching.md).

### Benchmarks: OpenMW 0.52 RC4 vs Brutal Morrowind

Measured on AMD Ryzen 7 6800H + NVIDIA RTX 3060 Laptop (Linux, 1920×1080, VSync off, `3 × 2048` shadows at `8192` distance, distant terrain at `16384` viewing distance, water reflection detail `4`, post-processing enabled) with Tamriel Rebuilt (`TR_Mainland.esm`) and Better Bodies 2.5. Both builds were compiled with the same GCC 14.2 `-O3` / OSG 3.6.5 toolchain; Brutal Morrowind was tested with combat, dynamic props, ragdolls, and gore enabled.

These numbers reflect real measurements on a single hardware and software configuration — actual results and relative gains will vary across different CPUs, GPUs, graphics settings, mod lists, and scenes.

![OpenMW 0.52 RC4 vs Brutal Morrowind — Frame Rate](docs/images/perf-fps-comparison.png)

![OpenMW 0.52 RC4 vs Brutal Morrowind — Frame Pipeline and Physics Breakdown](docs/images/perf-frame-breakdown.png)

## Building from source

Use CMake 3.20 or newer. CMake downloads and verifies [Jolt Physics 5.7.0](https://github.com/jrouwe/JoltPhysics/releases/tag/v5.7.0)
and links it statically. To use a local checkout of the same tag, configure with
`-DFETCHCONTENT_SOURCE_DIR_JOLTPHYSICS=/path/to/JoltPhysics`. The path must contain `Build/CMakeLists.txt`.
The default x86-64 build uses SSE2. For a local build on a compatible CPU you can enable
`-DOPENMW_JOLT_AVX2=ON`, which also requires FMA, F16C, BMI and LZCNT.

Linux, in the same container as the release build (Docker or Podman):

```sh
docker build -t brutal-linux -f CI/brutal/linux.Containerfile CI/brutal
docker run --rm -v "$PWD:/src" -w /src brutal-linux bash CI/brutal/build-linux.sh /src/build-linux /src/dist
```

The package is written to `dist/`.

Windows: the installer is built by `.github/workflows/windows.yml`.

macOS (experimental): built by `.github/workflows/macos.yml` using `CI/brutal/build-macos.sh`.

Any other build follows the [OpenMW build instructions](https://wiki.openmw.org/index.php?title=Development_Environment_Setup).
The Dark Messiah importer also needs its Python runtime:

```sh
python3 tools/dm-import/package_python.py <dir>
cmake -DBRUTAL_PYTHON_RUNTIME=<dir> ...
```

## Credits and license

Brutal Morrowind is licensed under the GNU General Public License version 3 (see `LICENSE`).
It is built on OpenMW (see `AUTHORS.md`) and uses code and libraries from the projects listed in
`CREDITS.md`. It was developed with the help of AI.

Morrowind is a trademark of Bethesda Softworks. Dark Messiah of Might and Magic is a trademark of
Ubisoft. Brutal Morrowind is not affiliated with either.

## Support

The best way to help the project is to play, test new releases, and report bugs, regressions, mod compatibility issues, and anything else that feels off. Feedback and suggestions on balance and mechanics are also very welcome.

Also, following some requests from the community, I've added an option to support the project via [Boosty](https://boosty.to/incident201/donate). Donations are entirely optional. The project will remain free and open source, with no paywalls, exclusive features or early access for supporters.
