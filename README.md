<p align="center"><a href="README.ru.md">RU</a></p>

# Brutal Morrowind

Brutal Morrowind is Morrowind with the combat of Dark Messiah of Might and Magic: kicks,
directional and charged attacks, parries, sliding, adrenaline finishers, ragdolls and dismemberment,
with Dark Messiah's own first-person animations. It is a fork of [OpenMW](https://openmw.org) 0.52 RC2.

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

### 11. Is Brutal Morrowind compatible with X mod?

It depends. Brutal Morrowind is just regular OpenMW with some changes.

So content and graphics mods that are compatible with the original OpenMW should work just fine. However, if a mod changes game physics, animations, camera, combat, or controls, there is a risk of conflicts.

A few concrete examples:

* **Body replacers:** There have been compatibility issues in the past with **Better Bodies** and **Robert's Bodies**, and those have been fixed. If you use a different body replacer and something doesn't work right, please open an issue describing the problem.
* **Mercy: CAO (and similar combat AI overhauls):** Supported via a built-in engine tactical overlay and Mercy compatibility bridge (no Mercy fork or patch required). Mercy keeps driving high-level combat behavior (warnings, surrender, retreat, hiding, strafing, custom spells, attack bursts), while Brutal Morrowind preserves active shield/weapon guard with directional IK, missile blocking, reactive dodges, shield bashes, melee/bow kicks, 1H special attack animations (`AttackRight` / `AttackFast`), and dropped weapon/shield pickup during active fights. NPCs can also leap, lunge and grab an exhausted, badly wounded player to throw them. The bridge pauses Mercy’s combat and movement during these moves and returns control afterwards.

For anything else, you'll have to check compatibility yourself.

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
