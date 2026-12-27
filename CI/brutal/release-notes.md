> [!WARNING]
> **First preview release:** Brutal Morrowind **0.6.0-preview.1** is the first preview build of the next-generation branch with major engine, physics, rendering, combat, and dismemberment updates. It may contain bugs and regressions — please back up your saves before upgrading and report any issues you encounter.

Brutal Morrowind **0.6.0-preview.1** includes the following changes since **0.5.2**.

## Engine and physics

- Updated the engine from OpenMW 0.51.0 to **OpenMW 0.52.0**, including clustered forward rendering, in-game shadow settings and support for custom skills and attributes. The OpenMW Lua API revision changed from 129 to 167.
- Replaced Bullet with **Jolt Physics 5.7.0** in all game modes and tools. Jolt handles movement and collisions even with all Brutal Morrowind features disabled.
- Actor movement, collision detection and rigid body simulation now share a pool of worker threads. The engine selects the thread count automatically unless overridden in the launcher.
- Active ragdolls and movable objects now run on a separate time step. With actors updating at the default 60 Hz, Jolt targets 120 Hz for rigid bodies. Under heavy load the engine reduces the update rate and the number of solver iterations.

## Performance

- Optimized cell loading. Background threads now prepare terrain collision meshes and preload clothing, armor and two-handed NPC animations.
- Reduced the cost of pathfinding, collision avoidance, target selection and head tracking. Moving bodies trigger fewer navigation mesh rebuilds.
- Optimized Lua event dispatch, timers and per-actor script updates. Part of Lua garbage collection now runs in parallel with rendering.
- Added multithreaded CPU skinning with SIMD instructions. The renderer batches skinned meshes, rigid equipment, moving objects, blood decals and combat particles to reduce draw calls.
- The renderer groups resting ragdolls and loose objects into static batches until they move again.
- Combined shadow caster culling for all cascades into a single scene traversal. The renderer skips water reflections when the water is outside the view or fully occluded.

## Melee hit detection

- Rewrote melee hit detection for the player and NPCs. With melee geometry enabled, the engine sweeps the weapon mesh between frames throughout the active part of each attack. This replaces the ray tests at a single hit frame in 0.5.2.
- The sweep accounts for translation and rotation and distinguishes the blade or striking head from the shaft and grip. Hits on actors, weapons, shields, scenery and loose objects are resolved in order of contact.
- All melee weapons can now hit several opponents with one swing, once per target. Each stroke in a combo counts separately. Subsequent targets take reduced weapon damage. Only the first contact can trigger an on-strike enchantment or consume a power strike.
- A block, parry or wall impact stops the swing at the point of contact. A strike that clears the edge of a shield can hit an exposed part of the body.
- Added a 3D debug display for weapon geometry, swept volumes, contact points, dismemberment zones and collision shapes for kicks, slides and objects.

## Blocking and hit reactions

- Reworked inverse kinematics for NPCs blocking with two-handed weapons. Both hands follow the weapon as the defender turns it to intercept a blow.
- Blocked strikes deflect the defending weapon. The point of impact determines which way a staff tips. Shields recoil on both melee and projectile hits.
- Added optional procedural hit reactions for NPCs and creatures. Hit location, direction and force determine the rotation applied to individual bones. The target can recoil while completing an attack. Subsequent hits use the resulting pose.

## Kicks, shield bashes and slides

- Kick and shield bash collisions now follow the animated foot and shield. Kick height varies continuously with the player's viewing angle.
- Kicks, shield bashes and slides can scatter several objects in one motion. Each object receives a separate impulse at the point of contact, so the same crate can tip in different directions depending on the height of the kick.
- The speed streaks at the edges of the screen now appear as soon as the player completes the run-up for a slide.

## Adrenaline and finishers

- Added two first-person finishers from Dark Messiah. Both require full adrenaline and a forward or backward charged attack against a standing NPC.
- With a one-handed sword or short blade, the player impales the opponent and kicks them off the blade.
- With dual daggers, the player throws the right-hand dagger into the opponent's throat.
- Strong opponents can counter an adrenaline attack with a kick, shield bash, weapon strike, clinch or throw. They can also dodge or block guided shots. The chance to counter falls with the defender's health and reaches zero at 30%.
- Adrenaline now decays during rest, waiting, travel and jail time.

## First-person weapon animations

- Completely replaced the first-person attack animations for two-handed swords, battleaxes and warhammers. Each weapon class has its own four-hit quick combo, directional charged attacks, jumping attacks and sprint attacks.
- Sprint attacks start with a rising cut from the left for two-handed swords, a downward diagonal cut for battleaxes and an overhead strike for warhammers. On hitting a wall, the weapon recoils from the impact pose.
- Halberds now have their own stance, movement, blocks and attacks. The shaft slides through the forward hand during thrusts. The supporting hand releases and catches the shaft during wide cuts.
- Reworked the four-hit spear combo. Two low, two-handed jabs lead into two one-handed overarm thrusts. For charged thrusts at close range the player shifts the grip toward the point.
- Replaced the quick and charged attacks for single short blades. The point now leads the thrusts and side cuts, with the blade returning directly to a low guard.

## First-person body

- Extended first-person half-steps, diagonal movement and independent torso rotation to Argonians and Khajiit. Foot placement accounts for the different leg joints in the beast skeleton.
- Added separate first-person get-up animations for knockdowns and throws depending on whether the player lands face up or face down.
- The player's shadow now follows the final pose of the first-person body, hands and equipped items.
- Restored the unarmed animation for shielding the face during ash storms.

## Movement

- With Dark Messiah movement enabled, modified Speed now affects forward running and sprinting. Only forward sprinting benefits from Speed above 100.
- Stride length, footstep timing and camera motion adjust to movement speed. Attacks, kicks and blocks keep their own timing.
- NPCs can step over fallen limbs and walk around large bodies.
- Peaceful NPCs check for clearance and move aside to let the player pass in narrow corridors.

## Stamina and exhaustion

- Integrated Restore Fatigue with Dark Messiah stamina. Short effects refill stamina directly. Sustained effects improve regeneration.
- Fortify Fatigue increases maximum stamina while preserving the percentage remaining. Action costs still depend on base fatigue.
- Added a heartbeat, muffled sound and a pulsing vignette during exhaustion.

## NPC melee combat

- Completely replaced NPC attack and block animations for two-handed weapons. Swords, axes, warhammers, polearms and staves have separate animation sets even when they share the same Morrowind animation group.
- Added weapon-specific combinations and counters after a block. Axe users can follow a kick with a chop. Spear and halberd users can strike with the butt of the shaft or thrust while retreating. Staff users can alternate ends.
- NPCs check for clearance before wide swings. They use the position of the weapon tip and the travel of the hands to judge striking distance. A reverse staff strike uses the length of the shaft behind the grip.
- Dremora, Golden Saints and other creatures with compatible skeletons and weapon attachments now use NPC melee attacks, blocks, counters and dodges. They keep their own spellcasting, ranged and unarmed animations.

## NPC lunges and jumping attacks

- NPCs can lunge at a retreating target. They estimate the distance at impact from the target's movement, the length of the step and the weapon's reach. Once the lunge starts, the attacker commits to its direction.
- Added jumping attacks from ledges and over low cover. The AI checks the entire arc with the actor's Jolt collision shape and tests the landing for stable footing. Spear and halberd users stay on the ground.
- A kick, shield bash, charged attack or heavy thrown object can interrupt a jumping attack. The ragdoll inherits the attacker's velocity at impact.

## Shoves, shoulder bashes and throws

- Added two-handed shoves and shoulder bashes for NPCs and compatible humanoid creatures. The choice depends on Strength, stance and equipment.
- Strong opponents can bash with a shoulder while keeping both hands on their weapon. Spellcasters can shove between spells. A timed shield block absorbs the damage and reduces knockback.
- Strong opponents can sidestep or brace behind a shield when a kick or charged blow would send them over a ledge.
- If the player is exhausted and has 30% health or less, a strong opponent can grab and throw them. The AI checks clearance for the lift, turn and throw and favors a clear drop over a ledge.
- Staggering or killing the attacker breaks the hold. On release, the player's ragdoll takes over from the last animated pose. Normal fall damage applies.

## Ranged combat

- Added new NPC animations for drawing and firing bows, reloading crossbows with both hands and throwing weapons overhand.
- Ranged NPCs estimate the target's velocity and calculate the intercept from projectile speed and gravity. Marksman and Fatigue affect aim, reaction time and recovery between shots.
- Archers can draw behind cover, step out and check the projectile's arc for obstacles and other actors before releasing. Crossbow users keep the bolt loaded if the shot is obstructed.
- Ranged attackers take turns moving and providing covering fire. They switch to melee under pressure and return to their ranged weapon once they have enough distance and a clear shot.
- Reworked throwing weapon grips for the player and NPCs. Knives are held near the point and darts by the shaft. Both fly point first. The same model axis determines orientation in flight and on impact.

## Dropped weapons and shields

- Dropped equipment collides with living actors and can be pushed aside by walking or sliding.
- Disarmed NPCs can now pick up and use bows and crossbows.
- Surviving NPCs and companions return for their own dropped weapons and shields after combat.
- Added an option to prevent living companions and escorts from dropping equipment when knocked down or disarmed.

## Ragdolls and collisions

- Reworked ragdolls using Jolt swing and twist motors, angular limits and self-collision.
- Creature collision shapes are fitted to the current pose when the ragdoll takes over. Supported creatures have separate joints for folded wings and elongated feet.
- Ragdolls, loose objects and projectiles now collide with the visible surfaces of supported static meshes, including stairs and rocks. Actor movement and pathfinding retain the original simplified collision shapes.
- Fast-moving objects and limbs use Jolt's continuous collision detection. Rapid rotation can trigger extra simulation steps to prevent thin objects from passing through floors and walls.
- Animated feet now make individual contacts with fallen bodies and severed limbs. The engine limits the force applied to limbs trapped against a floor or wall.
- Falling objects and ragdolls can knock down standing NPCs. The impact calculation uses the mass and relative velocity of the object or connected body parts.

## Movable objects

- Extended object physics to freestanding furniture and containers, including chairs, tables, crates, barrels, baskets and sacks.
- Sacks bend over edges using two rigid bodies connected by a damped joint.
- Loose sheets of paper and parchment flutter as they fall. Air resistance depends on the orientation of the sheet.
- Reworked buoyancy and fluid drag. The engine calculates submerged volume and the center of buoyancy separately for each object and ragdoll segment. Container contents contribute to mass and affect flotation.

## Picking up and throwing objects

- Added an optional first-person pickup animation for items taken with **Activate** (default **E**), including books and scrolls.
- The player can lift and throw smaller pieces of furniture and containers with **G**. Size and loaded weight determine what can be lifted and how far it can be thrown. Tables, benches and cabinets can only be pushed or tipped over.
- Locks and traps stay attached to moving containers. Lifting a locked or trapped container uses the same ownership and witness checks as picking the lock or disarming the trap.
- Held items and severed parts stay in hand through cell transitions. Parts in different cells share the original corpse's inventory.
- Added a two-handed throw for melee weapons picked up with **G**. Sharp weapons can stick in bodies, wood and wooden shields. Heavy blunt weapons can knock down opponents.
- A lethal or adrenaline throw can pin an opponent to a wall or door if the blade or spear passes through the body. Pinned bodies move with the door and fall when the weapon is removed.

## Dismemberment

- Torso bisection can now be combined with decapitation and limb cuts in any order (#108). Both halves remain valid targets. Detached parts collide with each other.
- Cut height and angle vary within each joint. The engine stores the cut planes and reuses them when rebuilding the mesh after equipment changes or loading a save. This applies to vanilla models, Better Bodies (2.2 and 2.5) and Robert's Bodies.
- Lethal and adrenaline strikes with blades and axes can sever hands at the wrist. Each exposed wrist is tested against the path of a slash or chop. A single cut through a close two-handed grip can sever both hands.
- An NPC who loses a hand drops any drawn weapon and retreats until bleeding out or taking another hit. The remaining time until death persists across saves.
- Extended dismemberment to rats, guar, nix-hounds and other animals, including supported Tamriel Rebuilt creatures. The engine checks each joint against the skeleton, skin mesh and limb thickness at the creature's current scale.
- Transformed Bloodmoon werewolves can now lose limbs.

## Blood and impact effects

- Replaced blood clouds with directional sprays and individual droplets. Custom blood colors are sampled from the texture assigned by the mod.
- Blood decals now follow the edges of cuts on both skin and clothing.
- Hits on skeletons produce bone splinters and dust. Hits on Dwemer constructs produce sparks and brass shavings.
- Metal-on-metal blocks and parries produce sparks at the point of contact. Hits on wooden shafts do not.

## Mod compatibility

- Extended Mercy: CAO support to the new melee attacks, throws and ranged tactics.
- Added support for Take Cover and Fair Care, separately and together with Mercy. Take Cover controls ranged evasion and firing positions. NPCs defer new combat actions while Fair Care handles healing.
- Conflicting scripts from Hit Reactions Animated, ReAnimation v3 and Precision & Momentum are automatically paused while Brutal Morrowind is enabled.
- N'Garde's combat scripts pause while Brutal's active block, parry or NPC AI tweaks are enabled.

## Save recovery

- Added per-record checksums and separate checks for optional physics and visual data. A damaged ragdoll pose, wall attachment or blood decal can be discarded without losing the actor or its inventory.
- Saves are written atomically. Before overwriting a slot, the game verifies and keeps one previous copy. If loading fails, the game offers a verified backup when available.
- Recovery protects the original file from quicksave and autosave rotation. The first save after recovery uses a new slot.

## Updating

Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental, Apple Silicon, macOS 15 or newer) to Applications.

Updating from **0.5.2** requires **Import and play** in the launcher to rebuild the Dark Messiah import (recipe **79**, up from **51**). The importer now processes NPC animations and paired animations in parallel.

Brutal Morrowind script settings reset once to the new defaults, except for the main enable/disable switch.

Existing 0.5.2 saves remain compatible. On first load, some bodies may settle into a different pose and the position of older cuts may change. Keep a separate save if you plan to return to 0.5.2, as it cannot load saves written by this version.
