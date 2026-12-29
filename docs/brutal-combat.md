# Brutal Morrowind combat notes

This document tracks detailed engine and Lua combat mechanics (stamina,
weak/exhausted strikes, block costs, sprint/jump attacks, ground finishers,
clinch, throws, and AI pursuit) introduced since 0.3.4.

The 0.6.0-preview.3 engine and launcher expect **Dark Messiah recipe 79**. For
older imports, select **Import and play** once to generate the new animations.
Check the installed package with
`brutalmorrowind-import --recipe`. The [importer](../tools/dm-import/dm_import.py)
and [engine](../components/misc/darkmessiahdata.hpp) must agree.

## First-person spear

Both hands start low with the shaft crossing each palm diagonally.
The thumbs lie over the shaft and the fingers curl underneath. Looking
straight ahead, the rear hand stays below the frame until it drives
the shaft through the left palm.
The guide closes at impact on the first two jabs. As the second jab
withdraws, the left hand drops away. The right gives the shaft a short
toss and opens underneath it. The fingers close over the top with the
thumb toward the butt and the little finger toward the point. The right
hand alone delivers the third and fourth jabs from the shoulder.
Each jab has its own point of aim, wrist roll and withdrawal arc.
The point carries through the hit and springs back as the wrist yields.
The shoulder turns farther forward on high jabs. A charged thrust has
the longest extension and holds it briefly before the catch. The extra
extension leaves the weapon reach stat and hit timing unchanged.

A pause after the second or third jab lowers the point. The left palm
catches the shaft near the hip. A delayed click can reverse that motion.
Isolated clicks still cycle through the four jabs.

Standing, forward and backward charged thrusts use the same one-handed
high guard. When the surface under the crosshair is close, the right
hand catches the shaft closer to the point during the toss. The shoulder
turns the arm inward and down, preserving both local wrist rotations.
The grip distance locks at release and the shaft slides back during
recovery. The focus distance only affects the pose. Contacts follow the
moving mesh, including the shaft even after wall recoil is disarmed.
On a high wall rebound, the left arm stays free until the shaft comes
back in front of the shoulder. This keeps the elbow from flipping when
the point glances up at very short range.
The quick and charged lateral cuts retain the staff swing and contact
timings. Entry and exit pass through middle guard. A wall interrupts a
thrust with a recovery matched to its middle or high line.

## Picking up and kicking scenery

G uses the object under the crosshair. An unsuccessful grip leaves nearby
items alone. The reach and looping hold share a controller so that the
model-specific hand pose remains applied on the transition frame.

A lock or trap stays on a container when it moves. Lifting a locked or
trapped container uses the same ownership and witness checks as an attempt
to pick the lock or disarm the trap. An unsuccessful grip incurs no penalty.
Opening the container still uses the normal key, lock and trap rules.

A kick sweeps the animated boot against the selected furnishing. For a
target beyond the mesh but inside gameplay reach, the engine projects the
outgoing stroke at its measured height. The original ray contact covers
gaps such as chair slats. Jolt applies the resulting torque to the struck
body. Low and medium kicks can tip the same box in opposite directions.

## NPC shield contact during attacks

During the braced part of a shield bash or block attack, the NPC can block
with the moving shield. The melee test uses the shield triangles from the
animation update, including the transition out of a held guard. The usual
four-unit contact margin applies. A frontal hit outside that margin can
reach the body. The usual stamina and guard break rules apply.

## Bloodmoon werewolf form

Player werewolves use Bloodmoon's native first-person skeleton, animations and
camera. The human Dark Messiah arm controllers, garment fitting and camera
motion are bypassed. Human kicks, kinetic slides, ground finishers, backstabs
and object grabbing are unavailable in werewolf form. Transforming clears active
special actions, blocks and buffered attacks before rebuilding the skeleton.

With dismemberment enabled, eligible lethal player claw hits select head, arm,
waist or legs from the actual hit location and use a 100% cut chance without
requiring a charged attack or a particular attack direction. Corpse claw cuts
also require corpse dismemberment to be enabled. Explicit arm contacts take
priority over overlapping hip-height leg classification.

## Dismemberment

An existing wound only blocks a repeat cut at that joint. The upper half of a
bisected corpse can lose its head and arms. The lower half can lose its legs.
The same cuts also work in reverse order. An NPC wearing a skirt or robe
can lose a leg once the garment is removed. Creatures with a built-in robe
that joins the legs keep both legs. Other cuts remain available.
Transformed Bloodmoon NPCs have separate paws. The hidden item in their
robe slot supplies their skin, so it leaves the paws exposed.

Melee hits on a corpse use the part under the crosshair when the central
ray connects. The rest of the swing can still hit if that ray misses.
For a killing blow, the engine tests alternate sections during the same
update. If the skin cannot be closed, the corpse falls normally. A later
change of pose or clothing cannot replay the strike.

The engine varies cut position and angle within the skin around each joint.
Both legs share a plane when they are cut in one strike. Removing equipment,
making a later cut or loading a nextgen save reuses the recorded planes.
The 0.5.2 save format did not record every plane, so the exact pose and
position of an old wound can change on import.

With NPC blood decals enabled, a narrow, irregular stain follows the
moving skin and clothing on each side of the wound. The game rebuilds
this detail from the cut contour when clothing changes or a save loads.
The stain has no collision shape and cannot intercept a hit.

Separated pieces collide with each other, including when self-collision
within a body is disabled. A detached limb retains joint limits and
friction. Its joints stop pulling it back towards the standing pose.

Eligible animals use the struck limb. Available cuts depend on the joints in
the skeleton, their connection to the visible skin and the thickness at each
joint after scaling. For example, a mammoth can lose a foot while its neck
and trunk remain intact. Animals with a single tail fluke have no separate
hind-leg cuts. Creatures without suitable flesh or joints can still ragdoll.

A short trunk leaves less room to vary the waist cut. The engine checks
the space between the pairs of legs in the model's rest pose. On hunched
creatures it also checks the direction of the neck and the position of the
knees. If a candidate cut would leave an existing wound edge on a third
piece, the engine tries another plane for the new cut.

At a moving cut edge, the collision shape follows the link carrying the
largest share of the skin weight when that share exceeds half. This keeps
the edge of a short torso in contact with the ground as the thigh turns.

On creatures such as minotaurs, a long foot bone can run from a high
hock to a hoof. Both legs get an extra joint when the two lower segments
have enough skin for separate collision shapes. A saved pose from 0.5.2
is mapped to the original bones before fitting the new segments.

A skinned wing can have very few vertices between two moving bones.
Each wing link uses one thin convex shell. Where a triangle crosses a
joint, the shell also includes its corners on the neighbouring bone.
This keeps a gap between the bones from becoming a hole in the membrane.

Some creatures have rigid details built into their model. The Dremora
Sharpshooter's belt follows the pelvis. Hircine's spear has its own
animation and drops onto the scenery as a separate Jolt body. It cannot
support the corpse or turn into an extra inventory item.

### Wrist wounds

With ragdolls and dismemberment enabled, chop or slash at an NPC's wrist
with a short blade, long blade or axe. Thrusts, blunt attacks and shield
blocks cannot trigger the effect.

* With a spell ready or fists raised, either wrist is exposed. Aim near
  the hand, wrist or nearby forearm. Each wrist is checked separately
  even when the hands come together. Lowered hands are excluded.
* A one-handed melee weapon exposes the weapon wrist. A close two-handed
  grip lets one blow sever both hands. With a wide grip each wrist is
  checked separately.
* A single swing can take both wrists when the blade crosses both zones.
  Each zone follows the animated hand with a radius of 16 game units.
  A two-handed grip spans the space between the hands when they are at
  most 32 units apart. Both distances scale with the NPC.
* When a slash also reaches the waist, the closer target to the aim line
  wins. Aim near the waist to split the torso or near a wrist or the grip
  to sever every wrist caught in the swing. The two cuts cannot stack.
* Against a two-handed guard, an adrenaline strike disarms the defender
  above 30% health. At 30% or below, a strike through the grip can sever
  both hands. This threshold is independent of the wounded animation setting.
* Against exposed wrists, an adrenaline finisher can trigger the cut at
  any health. An ordinary lethal blow uses the configured quick or charged
  dismemberment chance.

The NPC drops a drawn weapon and retreats with both forearms held together.
A spellcaster keeps any sheathed weapon.
Health stays at 1 until the next damaging hit or the end of a 6–10 second
timer. The game retains control of the retreat even with Mercy enabled.
Saving preserves the original deadline and which hands were severed.
Gauntlets remain in the NPC's inventory. The reaction uses existing disarm
and wounded movement clips with a procedural arm pose.

Dropped equipment collides with living actors from release. Loose items
can be pushed aside by a walking or sliding character. The movement sweep
ignores these items so a weapon on the floor cannot stop the slide.

## Player running and sprinting

Kinetic movement uses modified Speed, including magic and equipment. At 50 the
player keeps the original Dark Messiah pace of 332 units/s running and 498
units/s sprinting. Running forward scales from 88% to 112% of that running pace
and stops gaining at 100. Sideways strafing keeps the base 332 units/s running
pace, and forward-diagonal running combines the scaled forward component with
the unscaled lateral component by vector addition. Walking, backing up,
sneaking, swimming and flying keep their own rules. Overload forces a walk.

Only forward sprinting gains the extra speed above 100. Its maximum approaches
1144 units/s. The first-person movement tracks, camera motion and footstep
events share a cadence capped at 135%. The visible body and shadow extend the
stride within the reach of the legs (capped at 133% extension so extreme Speed
buffs never over-extend human or beast legs). Attacks, kicks and blocks keep
their own timing. Finishing the last step after input stops has no sprint cost.

With sprint costs enabled, Speed 50 and Athletics 50 spend a full fatigue bar
in six seconds. The cost rises more slowly than sprint speed above 100, so
higher Speed always covers more ground on a full bar. The table keeps Athletics
at 50. The 250 and 300 rows include the full +200 effect of the Boots of
Blinding Speed on a character with 50 and 100 natural Speed respectively.

| Modified Speed | Run (units/s) | Sprint (units/s) | Fatigue per second | Full bar |
| --- | ---: | ---: | ---: | ---: |
| 100 | 371 | 572 | 17.67% | 5.66 s |
| 250 | 371 | 840 | 20.32% | 4.92 s |
| 300 | 371 | 921 | 21.12% | 4.73 s |
| 1000 | 371 | 1127 | 23.16% | 4.32 s |

The sprint cost curve approaches 23.33% per second (4.29 s per bar at Athletics
50). Athletics multiplies the cost by `1.2 - 0.004 * clamp(Athletics, 0, 100)`.
At 100 Athletics, sprinting at 250 Speed takes 16.25% per second, giving 6.15
seconds on a full bar. After exhaustion, recover at least 20% and press sprint
again.

## Jump magic and levitation

With kinetic movement, ordinary jumps keep the existing Acrobatics curve.
Jump spells add Morrowind's magical contribution to that base velocity:
`64 * Jump * encumbranceTerm * runMultiplier * fatigueTerm / 3`, using the
existing GMSTs and actor state. With kinetic movement, the run term follows
the selected walk/run/sprint gait rather than the vanilla Always Run flag.
Vanilla `fJumpRunMultiplier` is 1.0, so this distinction matters when content
changes that multiplier. The previous `2 * Jump` bonus and its +580 cap are
removed. Magical levitation uses the same speed calculation as the native
levitation branch, so effect magnitude, Speed and encumbrance apply in both
movement modes. Ordinary ground gaits retain their kinetic speed rules.

While the player actually levitates, the visible first-person body's lower
half plays its jump entry and then holds the airborne pose. The upper-body and
weapon animations keep their own clocks. Each thigh receives a small independent
fore/aft sway (at most 2.5 degrees, periods 3.2 and 3.7 seconds), using simulation
time and smooth entry/exit weights. These visual offsets do not move the actor
or camera; the corresponding first-person shadow mirrors the pose. After the
effect ends, the real controller resumes ownership of falling and landing.
Without levitation the extra rotations are disabled. Third-person actors keep
their normal animation selection. Existing jump clips suffice; no reimport is
required. Activating levitation during a jump landing replaces the old marker
range with the full takeoff-to-stop range before holding the airborne pose.
Water Walking continues to use native water-surface collision.

## Hitting several opponents with one stroke

With melee geometry enabled, any equipped melee weapon can hit several
opponents along its actual path. The engine resolves contacts in time order
and remembers each actor until the stroke ends, even across frames. The
first contact uses normal damage. Each subsequent contact uses half the
weapon damage before the target's own defenses and modifiers. Each target
has its own hit roll when guaranteed hits are disabled.

The attacker pays fatigue and weapon wear once. Only the first contact can
trigger the weapon's on-strike enchantment or consume a power strike. Each
separately animated stroke in a combo starts a new set of contacts.
Cover blocks damage and an intercepted swing stops at the guard. An NPC
can strike several of its combat targets while bystanders still obstruct
the attack. Unarmed blows and fallback attacks without a sampled weapon
path resolve against one target.

## Melee fatigue and repeated blocked attacks

With Brutal stamina enabled, natural fatigue recovery pauses for both player
and NPC melee windups, held charges, strikes and animation recovery. It resumes
0.35 seconds after the attack ends or is cancelled. The delay uses simulation
time and integrates partial frames. Sprint spending still applies during an
attack; Restore Fatigue effects remain separate from natural recovery. Lockpicks
and probes are tools, so their use does not pause melee recovery.

Each executed player melee stroke, including a miss, spends fatigue using the
actual striking weapon's weight `W`. Its base fraction is
`b = clamp(0.012 + 0.0006 * W, 0.015, 0.04)`. The first four quick strokes cost
`b` each; later quick strokes cost
`min(0.045, b * min(1.6, 1 + 0.08 * max(0, n - 4)))`. Charges cost
`min(0.045, b * (1 + 0.75 * clamp(strength, 0, 1)))`, without the quick-series
multiplier. A full charge therefore costs up to 1.75 times the base price. A failed vanilla
accuracy roll retains that performed charge for the fee while still dealing no
hit damage.
All these fractions use the player's base maximum fatigue; any ordinary stroke
costs at most 4.5%, below the cheapest 5% guard contact. An empty hand uses weight
zero. NPC ordinary attack costs retain their vanilla formula.

The ordinary quick counter resets after more than 1.5 seconds without melee
activity. Holding, releasing or cancelling a charge does not itself reset it;
charges do not increment it. Switching hands, weapons, targets or directions
does not reset it either. The engine distinguishes quick actions explicitly:
their native attack strength can also equal one. Holding or cancelling a
windup has no additional per-second attack fee.

A player's light strike into an active guard costs a fraction of the attacker's
base maximum fatigue: `clamp(0.05 * (n - 1), 0.05, 0.25)`. Successive blocked
strikes cost 5%, 5%, 10%, 15%, 20%, then 25%. The series starts over after
more than 1.5 seconds without a melee attack. A defender lowering its guard
does not reset a player who continues attacking. Missing or changing targets
does not immediately clear the series. One native stroke pays once even if it
meets a guard after hitting another opponent. Separate dagger or staff strikes
each pay for their own contact. The blocked counter is separate from the ordinary quick
counter: open hits and misses do not raise the first blocked-contact price.
A guard contact replaces the ordinary stroke fee with its existing guard price;
only the difference is charged at contact, so the two prices never add together.
The same stroke's follow-through targets pay no second attacker fee. Classic
probabilistic shield blocks with melee geometry disabled use the same replacement
accounting and weak-hit exemption. Geometric contacts with a lowered shield
also keep that accounting when NPC AI tweaks are disabled. Their incidental
light-block price remains 2/9 of attacker base fatigue; a charged guard-breaking block remains 1/3.

At zero fatigue the player can still start and chain melee attacks, including
held charges. These exhausted strikes deal 25% of their ordinary physical damage
before armor and difficulty, and cost the defender no block fatigue. They cannot
break a guard or disarm its weapon, including the wounded-guard chance. Fatigue
is sampled before each independent native stroke: a blow that spends the last
reserve remains normal throughout its sweep; subsequent strokes are weak.
Paired dagger/staff strikes take separate samples. On-strike enchantments and
successful scripted finishers retain their existing effects.

Exhaustion persists until 20% of base maximum fatigue has recovered. Weak attacks
still suppress natural recovery, so continuous spam cannot restore full strength;
the player must pause or use Restore Fatigue. Switching equipment does not clear
the reserve. Fatigue writes synchronize the exhaustion latch immediately,
including regeneration, sprint depletion and Restore Fatigue. A recovered
strong stroke can spend below 20% without starting another exhaustion episode
unless it reaches zero; strength snapshots remain per stroke. Depletion from
sprinting or an incidental lowered-shield interception also counts. Non-exhausted charged guard-breaking contacts retain their one-third
attacker cost. The exhaustion rule adds no UI message and is bypassed by god mode.

A kick, shove, shoulder bash or shield bash that hits an already exhausted
player has a 50% chance to knock them down when ragdolls are enabled.
A hit that first empties the reserve does not get this roll.

NPC melee defensive costs are multiplied by 0.85. Block skill still scales
these costs by `1.25 - 0.005 * clamp(Block, 0, 100)`. A light block therefore
costs an NPC with Block 50 about 9.44% of its own base maximum fatigue, and a
heavy contact costs twice that amount. Player defensive costs and projectile
block costs retain their previous formulas. Disabling Brutal stamina restores
the previous recovery and attack-cost behavior. These runtime states reset on
loading a save; the NPC's decision to guard against a drawn bow is separate.

### NPC grabs and throws

An exhausted player at or below 90% of modified maximum health is vulnerable
to a strong melee opponent. The threshold is inclusive. Reaching zero starts
exhaustion. A player with 10% fatigue who has never emptied the bar is safe.

The NPC must be fighting the player with at least 90 modified Strength and
15% of its own base fatigue. Both must be on foot, on solid ground, close,
and facing each other with a clear line of sight. A shield or other occupied
left hand prevents the grab. A two-handed stance can release the supporting
hand. The feature uses the Brutal stamina rules, NPC AI tweaks, Dark Messiah
NPC animations and ragdolls. It is unavailable in werewolf form or god mode.

One eligible opponent can spend up to one second closing to arm’s reach
using ordinary navigation. The reach gives the player half a second to dodge,
interrupt the attacker, heal or restore the reserve. All opponents share one attempt per exhaustion
episode and a twelve-second cooldown, including a missed reach. Once the hand
connects, regeneration does not end the hold. Other melee and ranged hits
cannot strike the held player. Killing or staggering the NPC releases the
player under gravity.

Jolt sweeps check the lift, turn and launch against scenery and other actors.
Directions with clearance and a sustained drop take priority. Stairs, ramps
and narrow trenches do not qualify. If the way out becomes obstructed during
the lift, the NPC can release the player in place. The normal living ragdoll
takes over at the last animated pose after a 1.8-second hold. The swing
carries the body forward. The final pull at the collar accelerates the chest
and, to a lesser extent, the head. The joints draw the limbs along behind
them. A release in place skips this pull. Only ordinary fall damage applies.
A survivor gets up or swims. A fatal fall continues into the death camera.
The grab and cooldown are transient across loads.

The [grab controller](../apps/openmw/mwmechanics/playergrab.cpp) reads contact
and release keys from the [paired animation import](../tools/dm-import/scripts/animation/import_npc.py).
The importer builds both tracks locally from the selected Dark Messiah install.

### Two-handed NPC combat

With Dark Messiah NPC animations selected, the weapon record determines
the stance, footwork, grip, hits and recovery. Each NPC loads a set when
equipping that family, including when switching between two weapons that
share a Morrowind animation group. These sets leave the player's attacks
and one-handed NPC attacks alone.

For claymores, two-handed axes and warhammers, each actor alternates the
starting shoulder across ordinary chops and slashes. The hands keep their
order on the grip. A left-side windup crosses the body and opens out on
the return. Thrusts draw straight back and drive forward without changing
the side of the next swing. Both sides use the same timing and damage type.

| Weapon | Distinctive moves |
| --- | --- |
| Claymore and dai-katana | Overhead cut with both hands above the head, shoulder-to-shoulder sweep and lunging thrust |
| Two-handed axe and pick | Sliding grip, diagonal chop across the body, descending hook and kick into a chop |
| Warhammer | Wide overhead lift, deep downward slam, rising sweep from the hip and short shove |
| Spear and halberd | Thrust, double jab, lunge, retreating thrust, butt strike and hook |
| Staff | Alternating ends, low-to-high strike, sweep and thrust |

[The animation importer](../tools/dm-import/scripts/animation/import_npc_paired.py) combines
locally imported motion with authored weapon paths. It solves the two arms
offline and writes the result in Morrowind's keyframe format. At runtime the
engine fits the model to the hands and measures the tip. The supporting hand
can release for balance during a kick. The two-wrist finisher waits for
that hand to rejoin the grip.

Each two-handed guard has a raise, a settling motion and a breathing loop.
Only the upper body plays this sequence, so the legs and tail can follow
the current gait. Both hands follow the weapon as the NPC turns it to meet
an incoming strike. The guard leaves room in front of the attacker at close
range. During a braced melee guard the Mercy bridge pauses its movement
and attacks. A defender advancing under a missile shield can still move.

A confirmed block turns the NPC's weapon across the attacker's view and
pushes it back. Both hands follow the same rigid weapon. The point of
contact determines which way a staff tips. A low guard with little room
behind it can turn in place. A raised shield tips back on both melee and
projectile hits. The motion peaks after 75 ms and settles by 320 ms if the
defender keeps blocking. The arm solver reduces movement near a joint limit.
A melee counter can start once the impact reaches its peak. A disarm,
guard break or knockdown can interrupt the motion immediately.

A melee weapon block keeps the point on the parrying mesh and the texture
of the struck face, even if the defender drops the weapon. A metal clash
produces a brief spray of sparks there. For example, a blow on the wooden
shaft of an iron spear produces no sparks. The material check uses texture
names and weapon records as TES3 has no dedicated material field.

Argonians and Khajiit use their own walking, running and turning cycles.
The importer compares claw clearance and joint rotations during changes
of pace and direction. It writes entry points for those transitions into
the clips so the engine can continue the stride. During attacks and recovery
the solver places the claws and recalculates the knees and hocks from the
beast skeleton.

Golden Saints, Dremora and other creatures built on the humanoid rig can
use these weapon sets. The engine checks both arms and legs, the spine,
and the attachment points for the shield and weapon in the model's rest
pose. Scaling a whole creature preserves its proportions. The check runs
when the model loads. A tail, wings, a different skeleton or a missing
attachment keeps the original animations. Goblins retain their own attacks.

The equipped melee weapon selects one-handed combat with or without a
shield, or the matching two-handed set. These creatures can guard, counter,
dodge and jump into an attack. A well-timed player parry staggers them.
Kicks and charged hits can interrupt a jump before the landing strike.
Arrows must reach the visible body or shield. Casting, ranged weapons,
unarmed combat and death still use the creature's own animations. Switching
back to classic NPC animations also restores the original creature attacks.
The change does not give creatures NPC dialogue, executions or paired
grapple scenes.

Dark Messiah NPC combat tactics control the choice of special moves
independently of the animation selector. The AI considers the available
space, weapon damage, target distance, fatigue and recent moves. Wide
cuts need room to the sides. Halberds with strong chop damage use more
overhead attacks than thrust-oriented spears. A counter requires an actual
block. The tip position and the travel of the hands set the preferred
starting distance within the weapon's normal reach. With melee geometry
enabled, the engine also checks that distance at the moment of contact.
Stepping back during a windup can make the attacker miss. A reverse staff
strike uses the length behind the grip. The weapon record still limits
reach, and timed defense and attack interruption still apply.

The [Mercy bridge](../files/data-brutal/scripts/brutal_morrowind/mercy_compat.lua)
applies this distance while Mercy runs its fighting decisions. Mercy keeps
charge and release for normal strikes. A committed step pauses strafing,
and a special move takes both movement and attack control until it ends.
The NPC can still enter Mercy's non-fighting, repositioning or casting
states. Losing the weapon interrupts the remaining strikes in a combination.

### NPC jumping attacks and lunges

With Dark Messiah NPC combat enabled, opponents with one-handed weapons,
claymores, battle axes, warhammers and staves can leap down from a ledge or
over low cover. Two-handed NPCs use their own overhead landing stroke.
Spears and halberds can lunge on the ground and never use the leap.

On open ground, a trained NPC can choose a jumping attack from 120 units
away with at least 60 Agility and 60 weapon skill, or 60 Agility, 50 weapon
skill and 45 Acrobatics. The planner can shorten the leap to find safe
footing on a slope. `npcjump` on a selected opponent (or `npcjump umbra`)
also allows a jump in place. A distant opponent gets up to six seconds to
close the gap before the command reports a failure. The arc still needs
clearance and a safe landing.

During a sustained pursuit, a retreating opponent can draw a quick lunge,
a longer windup or an occasional leap. Two-handed fighters can react
earlier to a fast retreat. Before a ground lunge they compare the expected
gap at impact with the distance covered by the step and the weapon.
The attacker commits to a direction.
A sidestep can leave them swinging at empty space. The approach has a
5.5–9 second cooldown per ordinary attacker and a short reservation on the target
so several guards cannot jump into the same landing at once.

The [planner](../apps/openmw/mwmechanics/npcapproach.cpp) checks headroom
and the entire arc with the actor's Jolt collision shape. It requires stable
footing, checks Acrobatics and rejects falls expected to cause damage.
It checks again at takeoff. Gravity and collisions determine the flight.
The strike requires a landing near the planned spot and ordinary melee
contact. Timed defense remains available. A kick, shield bash, charged hit
or heavy throw that connects in flight can send the attacker tumbling
with their current velocity.

With combat fatigue enabled the jump costs 15% of base fatigue at commitment,
including on a miss. Ordinary blocks cost the defender 50% more fatigue.
Jump damage starts at 1.25 times normal and increases with the drop to a
maximum of 1.6 times normal. A damaging hit from a high ledge can topple
the player. A blocked strike or a leap on flat ground cannot trigger that roll.

The Mercy compatibility bridge also protects jumps, lunges and grab throws.
It restores external control when the action ends.

### Stamina settings subsection and jump stamina cost

In **Options → Scripts → Brutal Morrowind**, Dark Messiah stamina lives in its
own **Dark Messiah Stamina** subsection (`SettingsBrutalMorrowindStamina`) so
players can mix Dark Messiah stamina rules with vanilla fatigue and balance mods:

- **Dark Messiah stamina** (`brutal stamina`): master switch for the subsection.
  Turning it off restores pure Morrowind fatigue while preserving the individual
  sub-options below. Existing saved `staminaEnabled` preferences migrate
  automatically.
- **Dark Messiah regeneration** (`brutal stamina regen`, default `on`):
  percentage-based recovery (`1/18` of max fatigue per second, scaled ±20% by
  Athletics) with the `0.35s` recovery delay after attacks, slides and jumps and
  slower recovery while holding a guard. Turning it off restores vanilla/mod
  fatigue regeneration (`player fatigue regen fraction = 0`).
- **Combat stamina costs** (`brutal stamina combat`, default `on`): melee
  swings, fast-attack chains, guard contacts, kicks, slides and the exhaustion
  state.
- **Sprint stamina cost** (`brutal stamina sprint`, default `on`): Dark Messiah
  sprint drain scaled by Speed and Athletics, with a 20% recovery threshold after exhaustion.
- **Vanilla run, swim and sneak drain** (`brutal stamina vanilla movement`,
  default `off`): keeps Morrowind's `fFatigueRun*`, `fFatigueSwim*` and
  `fFatigueSneak*` drain active for the player without double-charging during an
  active Dark Messiah sprint.
- **Jump stamina cost** (`brutal stamina jump`, default `darkMessiah` / `1`):
  - `darkMessiah` (`1`): spends
    `fatigue.base * (0.5 / 9) * (1.25 - 0.005 * clamp(Acrobatics, 0, 100)) * (1 + 0.5 * clamp(encumbrance, 0, 1))`,
    clamped at `0` (never knocking the player out), triggers the `0.35s`
    recovery delay, sets exhaustion at zero when combat stamina is active, and
    deduplicates held jump inputs within `0.08s` across async physics takeoff
    frames.
  - `vanilla` (`2`): uses Morrowind's `fFatigueJumpBase + encumbrance * fFatigueJumpMult`.
  - `off` (`0`): free jumps.

## NPC response to melee exhaustion

A melee NPC that sees an exhausted melee player nearby reserves one ordinary
counterattack per exhaustion episode. It reacts for 0.25 seconds and then gives
that attack priority over its ordinary cooldown, guard re-entry, dodges and
backsteps. Normal pursuit closes to actual attack range. The reservation expires
after 1.5 seconds if the attack cannot start; it does not extend weapon reach.
Once started, the original windup, hit checks, interruption and recovery play
normally. An ordinary attack already in progress counts as the response.

The NPC needs at least 15% of its own base fatigue to reserve the counter.
Loss of visibility, actual hurt/knockdown or other incapacity cancels priority.
If the player recovers before the counter starts, priority is cancelled too.
Sheathing cancels a pending opportunity without clearing its consumed flag;
redrawing cannot grant another response before actual fatigue recovery. Lockpicks
and probes do not qualify as drawn melee weapons. Normal attack cooldowns are
retained; there is no forced follow-up series.
Fast-contact pressure cannot re-raise a guard while the melee player remains
exhausted, even when weak attacks continue. This keeps offence ahead of another
passive guard cycle. Ordinary defence still keeps its 2.4-second cap.

Melee passivity and dodge-threat decisions use actual native attack activity,
including weak attacks, a held charge and recovery, rather than raw Use input.
Ranged and spell attack cadence retains its existing rules. Shield responses to
player missiles use the aim and reaction rules below.

## Close shoves

NPCs and compatible humanoid creatures can shove at close range. An
occupied left hand, including a shield, rules out both moves. A fighter
with a two-handed weapon keeps both hands on the grip.

* A fist fighter below 75 modified Strength can push with both palms.
  A dagger stays in the fist with its point turned outward. Throwers
  hold a knife by the blade with the handle up in the ready stance.
  The knife disappears during the open-palm shove and returns to the
  same grip without consuming a knife. Casters can push between spells
  without drawing a weapon.
  The shove hits at 0.36 s for 3 base damage and costs 8% of base fatigue.
* At 75 modified Strength or above, unarmed fighters and melee fighters
  with weapons other than daggers can drive the left shoulder forward.
  The fighter loads the rear leg, closes up to 28 units of free space
  and plants the left foot at 0.35 s. The hips continue over the bent
  front knee even when the opponent is already close. Contact at 0.44 s
  deals 6 base damage. The move costs 12% of base fatigue.

In melee the shove shares a kick opportunity and its cooldown. At short
range the initial chance is 60% for hands and 55% for the shoulder.
Throwers can replace a defensive kick with a shove (70%). Repeating
the same move is less likely. Both moves push along the ground. A timed
shield block absorbs the damage and halves the push. Stepping out of
reach before contact avoids the impact.

To check the moves, select an opponent in the console and use
`npcmove shove` or `npcmove shoulder`. Equipment and Strength still apply.

## Group responses to the player

A committed kick or shove reserves the first 0.9 seconds of its motion
against the player. Other NPCs exclude kicks and shoves during this
window. They can still attack, bash or reposition. No kick is queued and a
rejected attempt spends no fatigue or personal cooldown.

In a group, NPCs outside the threatened arc continue fighting and can react
if the player turns towards them during the windup. The arc includes a margin
for turning and is wider for weapon swings than for kicks. For each dodge the
AI checks the available routes first. It gives less weight to moves just used
by nearby attackers and to its own last move. A sole safe route stays available.
Group dodges vary their initial pace and recover over the original clip length.
Foot travel and hit events follow the same animation clock. Duels keep their
original dodge selection and timing.

## Shield response to aimed player missiles

A melee NPC with a usable equipped shield reacts to a player preparing a ranged
or thrown attack only when the aim line crosses that NPC's padded body envelope.
The check includes pitch, solid cover, a nearer actor on the same line and the
NPC's front hemisphere. It uses the shooter's projectile orientation and camera
origin. Carrying or equipping a bow without pressing attack does not open a
missile guard, even when aimed at the NPC. The native predicate includes actual
windup, release and shot recovery, preserving defence while a released projectile
is travelling; equip, unequip and spell-casting states are excluded. A shield hidden by a two-handed weapon is unavailable.

Continuous aim starts a reaction timer sampled once per episode between 0.25
and 0.45 simulation seconds. Brief interrupted glances do not accumulate. After
the deadline, the NPC can raise its shield when its ordinary animation permits;
it does not cancel an existing attack just to produce an immediate block.
A ready missile threat is remembered for 0.35 seconds after aim leaves, avoiding
frame-by-frame shield flicker. Stowing/changing the weapon or losing the ability
to defend resets the context. Each NPC has its own timer, so moving aim to another
defender starts that defender's reaction independently. Melee exhaustion only
suppresses melee pressure guards; it does not suppress defence against an
aimed bow, crossbow or thrown weapon.

Missile-owned guards use this short threat memory rather than inheriting the
2.4-second melee guard hold. Existing melee guards keep their ordinary pacing,
and old melee-contact pressure cannot start a new guard after the player switches
to a missile weapon. The shield still has to intercept the projectile.

## Player missiles and wall pins

In the Dark Messiah first-person view an ordinary crossbow shot leaves the
rail aimed at the visible point under the reticle when it covers an actor.
The bolt then follows its normal trajectory. Gravity, shields and cover
still apply. A shot through empty space beside a limb carries on past the
actor's collision shape. A missile that strikes flesh but cannot stick or
break drops forward from the point of contact.

Ordinary lethal shots push the struck body part along the incoming path,
including its vertical component. For a human-sized target the initial
speeds are about 85–150 units/s for arrows, 170 for bolts and 75–125 for
throwing weapons, depending on the draw or throw.

At full adrenaline, bows and crossbows track the body of an exposed NPC
or creature near the reticle. Thrown weapon finishers still aim at the
head. Strong opponents can resist, dodge or block. An unresisted lethal
shot can drive the body into a surface up to 350 units behind it with a
recoverable arrow or bolt. Without a suitable surface the body launches
at about 420 units/s.

Thrown blades, arrows and bolts share the same wall pin. The engine
checks the real surface along the shaft after the body reaches it. The
weapon must reach the surface through the struck part. A sword must also
leave the guard outside the body. The pin follows a moving door and
survives saving and loading. Pulling out the weapon releases the body and
recovers the same item once.

## Hit reactions and light-attack stun locks

An exhausted melee strike cannot cause an NPC's or creature's small hit reaction, full-body
stagger, wounded random stun or fall. The weakness flag belongs to the native
contact and is carried through queued damage and its Lua receipt. Recovery or
further fatigue spending before that action runs cannot reclassify the blow.
Weak unarmed hits also deal no fatigue damage: draining an NPC into a living
knockout must not bypass the reaction rule. Health damage keeps its 0.25 factor.

Exhaustion also prevents kicks, shield bashes and slide trips, with an impact
recheck for actions already winding up. The kick recheck precedes living targets,
corpse kicks and loose-object impulses; a rejected impact records no strike. Sprint/falling attacks keep their weak
damage but skip their separate physical push/knockdown. These rules do not clear
an existing reaction, stop the normal death handoff or replace paired finisher
animations.

Ordinary non-exhausted light attacks still hurt. A full-body damage reaction
cannot restart while it is already playing. After a light-hit reaction ends,
the NPC has 0.8 seconds of protection against another light-hit interruption.
The first ordinary melee attack begun within that window remains protected
through its recovery, capped at 2 seconds from its start. It does not grant a
second protected attack or force an attack to start. Full charged strikes and
kicks can still interrupt; damage continues throughout the protection window.
Kick and shield-bash tags are carried through native damage and feedback,
so these special contacts neither count as light spam nor create its protection
window. They keep their own damage and wounded-impact rules: exempting the
reaction does not mark them as charged weapon blows. Weakness still forbids
a new reaction even for a tagged special contact.
Reaction state is transient and resets on loading a save.

## Falling objects and bodies

A falling crate, barrel, corpse or living ragdoll can knock a standing NPC
off their feet. Dropping an object from a ledge works without charging a
throw. The NPC uses the usual living knockdown, equipment and recovery
rules. An accidental impact adds no scripted damage or attacker. Deliberate
throws and super kicks keep their own hit handling.

Jolt supplies the contact normal and incoming velocity before the solver
stops the fall. The hit must land on the upper 30% of the actor hull with
an upward normal component of at least 0.4. Both downward and closing speed
must reach 125 units/s. The effective mass must reach 3 and its product
with the lower of those speeds must reach 1400. A ragdoll contributes the
striking part and the downward motion of connected parts in the same
fragment. A detached part cannot borrow the mass of the rest of the body.
The downward speed passed to the knockdown is capped at 165 units/s.

The reaction requires Brutal Morrowind and ragdolls. It does not apply to
the player, creatures, dead NPCs or NPCs already falling or getting up.

## First-person kick pose

In Dark Messiah mode, kicks without a weapon-specific arm animation reuse the
one-handed kick's body and camera tracks. The animation mask includes only the
legs and torso, so lowered hands, fists, spell hands and other weapon stances
keep their own arm pose. Looking down selects the existing low kick. The
generic clip remains the fallback outside this mode or when the imported
one-handed clip is unavailable.

With smooth animation transitions enabled, the visible body's entry into a
kick blends on the kick's animation clock. During finisher slow motion the
kick still runs at real-time speed; a world-time body fade would outlast the
kick and leave the boot near the floor. Other body transitions keep their
existing clocks, and disabling smoothing retains the authored kick pose.

Finisher slow motion does not amplify the ordinary kick's physical impulse.
Kicking a corpse or severed head uses the normal ragdoll-kick strength even
while the leg animation runs at real-time speed. A spent adrenaline charge
does not grant a super kick, and its strength setting does not affect that hit.

The shared clip includes its existing return tail; a second kick waits for that
tail to finish. Contact stays at 0.375 seconds, with unchanged damage, fatigue
cost and physical impulse. This uses recipe 38 assets without a reimport.

## Lethal ordinary kicks

A normal kick carries its forward/lift velocity with the health hit. The native
damage action checks the actual result after all Lua handlers: if the target
has just died, it captures that rendered pose and creates the ragdoll with one
mass-scaled physical kick at the hit point. This uses the same chest-contact
profile as a ledge kick, rather than the generic weapon-death impulse. A victim
already in a living ragdoll receives one kick on that connected body; its pose
and existing momentum remain continuous.

The separate living recoil event may be rejected after death without losing
the kick. A surviving NPC whose fatigue crosses below zero receives the same
boot impulse when the damage action starts its living ragdoll. This prevents
the generic exhaustion slump from claiming the body before the delayed recoil
event. The NPC remains alive and recovers through the normal fatigue rules.
Other nonlethal hits retain their grounded recoil or ledge handoff.
This change does not alter damage, fatigue cost, adrenaline ownership
or simulation time. Super kicks and slide trips retain their own channels;
disabling ragdolls retains the normal death animation. Generic lethal melee
hits keep their original impulse.

The fix passed 12 isolated first-person game scenarios (159 checks), plus 11
checks of the actual kick/ragdoll Lua modules. Cases cover unarmed and armed
kicks, sword/imperial and mace/chitin loadouts, surviving hits, a vetoed health
hit, ragdolls/enhancements disabled, super kicks, living/lethal ledge kicks,
an already fallen victim and generic lethal damage. The preceding build
reproduces the weaker generic death impulse for the ordinary killing kick.
Native logs verify the shared death/ragdoll tick, continuous pose, one kick
on an existing body and no ordinary-kick slow motion.

## NPC pursuit and combat distance

Armed melee NPCs keep following a retreating target during their full windup.
Attack entry uses the selected animation set's time to contact and the speed at
which the gap is opening, accounting for the attacker's own continued approach.
Physical weapon reach, movement and turn speeds, hit strength and damage are
unchanged.

Against a retreating target, the choice to run also accounts for the speed
needed to close the remaining gap to a position inside weapon reach. After
closing, navigation input matches the retreat speed whether the NPC is walking
or running. Its stopping distance remains relative to weapon reach, with a small
extra buffer for a moving target, rather than following to body contact.

When a target runs around an NPC, pursuit now continues to the navigator's
existing inner stopping distance. The choice to run also considers the target's
speed, so fast lateral movement does not leave the NPC standing at the range
edge. Guards, dodges and group spacing retain control of their tactical movement.
Armed melee NPCs turn their walking legs toward diagonal travel while keeping
their combat facing toward the target. Wider movement angles use the existing
side-step animations. Direction selection uses separate thresholds (70 degrees
to enter a side step, 50 to leave it), and briefly retains leg orientation
through navigation stops of up to 0.15 seconds. This pose adjustment does not
change actor turning or apply the generic turning speed penalty. Navigation
eases the radial approach while circling near attack range, reducing repeated
full forward steps at its stopping boundary.
The visual side-step state is separate from the native side-speed rule, so the
same effective command has the same requested speed regardless of the preceding
clip. A zero speed factor counts as a stop even when smooth movement retains a
nominal forward direction. The short pose hold and stationary attack's root-motion
correction therefore apply with either movement-smoothing setting.

The importer measures horizontal boot speed during the planted part of
each retargeted human gait and uses it to set root travel. One-handed and
two-handed combat share this calibration. Switching between walk and run
keeps the stride phase on compatible human tracks. A strike can release
while the legs are still blending out of a step. Beast rigs keep their
native root travel and contact mapping.

The four imported one-handed combat walks retain their shared foot-cycle phase
when switching directions. Compatibility uses the actual playing and next selected
sources, their full-loop bounds and normalized left/right foot contacts. Unknown
replacement clips, mismatched contacts and healthy/wounded family changes start
normally. Contact metadata is computed on source loading. Stock movement clips,
which have different phases and intro/outro ranges, retain their own starts. Stock fallback turns and idles
join the imported pose history with a 0.2-second transition. Returning the lower
body to an already playing stock weapon animation uses a 0.1-second visual
transition without restarting the attack clock or delaying its arm strike.
Root bones without a keyframe track return to the skeleton's immutable bind
orientation over 0.1 seconds before procedural rotation; they do not inherit the
last animated tilt. New rotation controllers immediately receive the current
pose. Ragdoll entry removes callbacks while preserving the displayed matrices,
so its bone and limb-surface snapshots refer to the same pose.

These changes use the existing animation controls and recipe 38 clips; player
movement, ranged actors and walking outside combat retain their settings.
The pause between armed melee attacks counts down after animation recovery,
including while pursuing a target outside attack range. The existing calm
2–3.5-second and berserk 0–1-second pauses are retained.

A melee NPC's timed backward step stops when its timer expires or the action is
cancelled. This movement has separate ownership from a ranged NPC's retreat;
ending the melee step does not clear an archer's backing-up movement.

The follow-up native checks use an armored Imperial guard with a spear,
dagger, claymore, sword with a round shield, and mace with a tower shield.
They cover retreat followed by standing still, actual hits, pursuit during
windup and stopping without body contact. Bow and magic distance controls
also pass. The earlier build still landed hits in these scenarios, so these
checks do not establish that every retreating player was previously unhittable.

Unarmed spellcasters choose usable combat magic before searching for a loose
weapon. If their previous offensive spell is still active, they retain the
spell's combat distance and wait to cast again instead of switching to fists
and charging. A ready weapon or another usable action can still take priority.
Weapon pickup remains available when casting is unavailable, for example because
of insufficient magicka or silence. Ranged weapons retain their own combat
distance and retreat logic.

An archer's close-range kick now identifies the equipped weapon by its reference
number. An inventory pointer resolving to another copy of the same item no
longer discards the contact. Changing the equipped weapon still cancels the kick.

Implementation: [AI movement](../apps/openmw/mwmechanics/aicombat.cpp),
[action selection](../apps/openmw/mwmechanics/aicombataction.cpp),
[spell selection](../apps/openmw/mwmechanics/spellpriority.cpp), and
[character controller](../apps/openmw/mwmechanics/character.cpp).

## NPC bows, crossbows and throwing weapons

Recipe 64 includes separate guard and orc stances, walks, runs, dodges,
searches and shots. Orcs use the shorter orc draw and release. Both styles
use the upright parts of their own pickup and drop animations for equipment
changes. Each has four movement directions. The engine rotates movement for
diagonal travel. Both bow styles share a kick.

The vanilla chest follows Spine1 while the clavicles follow the neck.
The importer keeps both upper arms seated in the chest as the head turns.
For stationary clips it fits the pelvis and both knees to a common stance
for that style, using the target leg lengths and each foot's bind height.
The importer checks ankle positions and orientation, shoulder drift during
the draw and arrow alignment at full draw. The renderer seats the actual
bow handle in the left hand and fits the arrow and string to the right
fingers. Classic NPC animations and installations without this import keep
their original attachment.

Crossbow users combine the guard's stance, steps, sidesteps and kick with
the two-handed crossbow motion from the local Morrowind animation file.
The importer seats both shoulders on the torso and solves the arms together
to keep the support hand on the stock. During reload the NPC lowers the
stock, spans the string and seats a bolt at the follow-attach key. The
weapon mesh runs on its original clock. The Tamriel Data chitin crossbow
needs an extra correction on the bolt branch because its stock and bolt
use different parent frames. This correction applies only to the matching
NPC model and hierarchy.

Under native tactical control the aim phase determines when to fire.
The NPC leaves cover with the crossbow already cocked and aims once
it reaches the firing point. Prediction, clearance and release all use
full launch speed. Marksman skill and fatigue still affect aim. If the firing lane
closes just before release, the bolt stays loaded and the NPC skips the
reload. After the last bolt, the NPC finishes recoil and can draw a spare
blade immediately without cycling an empty weapon. The player's
crossbow animation and controls are unchanged.

For darts, throwing knives and stars, the importer builds an original
overarm throw on the guard's stance and movement. The torso turns over
planted feet, the elbow leads the wrist and the hand turns palm down at
release. The left arm can carry a shield. The native release key removes
one item from the stack. The hand opens, follows through and returns for
the next weapon. The importer checks joint rotation between samples and
hand alignment at release. The player keeps the first-person Dark Messiah
dagger throw.

The player and NPCs share [model-specific grips and flight axes](../apps/openmw/mwrender/projectilemodel.cpp).
Knives are held by the blade near the point. Darts and javelins are held
by the shaft, stars by an outer arm. Each rig turns the item about the
contact point during the throw. At release, knives and darts travel
point first. Attachment, flight, embedding and restored projectiles use
the same axis, including meshes whose point is at negative Y. For example,
the base game's steel throwing knife uses a different mesh and the opposite
axis from Tamriel Data's steel knife.

The profiles cover static thrown weapons in Morrowind, Tribunal, Bloodmoon
and Tamriel Data 12 with Tamriel Rebuilt 26.11.19. The two animated Skyrim
axes and the Dwemer junk star retain their mesh controllers. The engine
maps custom throw timings back to the original animation for these controllers.
Unknown meshes keep their authored attachment. A replacement using a known
path keeps its own pivot when its bounds fail the fit check. Flight direction
is keyed by path, so a replacement that reverses the tip needs its own profile.

Throwers use the same tactical decisions, skill and fatigue spread, and
intercept calculation as archers. They use the actual throwing speed for
flight time and arc checks. Their range is capped at 1650 units, 0.7 seconds
of travel or 55% of the level-ground ballistic range, whichever is shortest,
using 90% charge. The cap applies to engagement decisions. It does not
shorten a projectile's flight. A thrower and an archer can cover one another.

Dark Messiah NPC combat enables short retreats, reactive sidesteps and
firing positions. The planner tests ground, a swept actor path, and a
sampled projectile arc including other actors. A cover position needs a
reachable firing point. Archers can draw behind an obstacle, step out and
check again before releasing. They recheck the route and shelter before
returning. If the target disappears nearby, the archer briefly searches
toward the last sighting before normal pursuit resumes. A blocked move
times out and repeated retreats trigger a longer pause.

Between attacks, sustained pressure, close contact or an opponent closing
fast enough to reach melee range within 0.65 seconds can trigger a switch
to a usable melee weapon. The archer keeps it for at least 1.8 seconds and
needs both distance and a clear shot to return to the bow. If the target
breaks away during that delay, the archer holds a clear firing lane instead
of chasing with the backup weapon. Marksman skill and fatigue influence
lead, reaction time and shot recovery. Ranged dodges use the attack phase
and the same aim and occlusion test as shield defence.

Archers measure the time between observations and predict where the target
will be when the arrow arrives, including movement directly away from the
shooter. The air trajectory uses the arrow's launch speed and gravity.

At the start of each draw the NPC samples one angular error. With modified
Marksman divided by 100 as M and remaining fatigue divided by maximum
fatigue as F (both clamped to 0–1), the horizontal limit in degrees is
`0.12 + 2.8 × (1 − M)² + 1.4 × (1 − F)²`. The vertical limit is 65% of
that spread. A uniform direction and uniform radius favour the centre.
The offset stays fixed in aim space as the archer tracks the target.
The same angular error therefore produces a wider miss at longer range.

While drawing, an archer turns toward the visible opponent with the
horizontal lead from the last observation. Turning in place keeps the
bow stance through release so the fallback turn cannot swing the arrow
origin to one side. A moving archer still plays the appropriate steps.
The final obstruction check includes lead and aim error. Once released, an NPC's arrow
follows its launch trajectory even if the player changes direction.
An archer finishes the shot before chasing a visible target beyond bow
range. On re-entry the archer closes to about three quarters of that range
or spends up to four more seconds closing, whichever comes first. This
keeps the pathfinder from steering the shot towards the ground.

Nearby archers with sight of each other and the same opponent share a
temporary line of engagement. They claim separate points on an arc in
lateral order, preserving the original center as each archer moves. One
moves during a partner's early draw. The others keep firing, then can move
in turn. If cover fire never comes, a bounded delay lets the waiting archer
resume shooting. Claimed firing points, shelter and active destinations are
excluded from other archers' choices. Each archer owns its own plan in the
combat package. There is no persistent squad state. A shield bearer can
provide an offset firing position with a clear arc. The planner uses short
direct moves and leaves longer detours to the normal pathfinder.

Take Cover owns ranged evasion and firing positions when its interface is
present. The bridge observes its movement and firing controls, Mercy's
combat state and Fair Care's healing windows. A live control write, an
explicit pause or a non-combat routine still takes precedence. If Mercy
falls back to engine AI with a stale behavior flag, Brutal makes the
combat decision. This lets a cornered archer draw a blade after a kick.
If Mercy then takes over melee, the engine can restore ranged combat
between actions while the same backup weapon is equipped. This includes
throwers and loaded crossbow users who chose a blade at close range before
Mercy first entered combat. NPC ranged attacks use the existing N'Garde compatibility controls.

See [ranged tactics](../apps/openmw/mwmechanics/archertactics.cpp),
[bow conversion](../tools/dm-import/scripts/animation/import_npc_bow.py),
[crossbow animation](../tools/dm-import/scripts/animation/import_npc_crossbow.py) and
[throw animation](../tools/dm-import/scripts/animation/import_npc_thrown.py).

## Ground-finisher victim recovery

Release a held melee attack near a prone hostile NPC. The ordinary charge
input threshold suffices because the finisher has its own windup. A tap
still attacks normally. The target must be either strictly below
the configured ground-finisher health threshold or guaranteed to die from the
released charged melee strike (including physical damage after armor, difficulty
and weapon-skill scaling plus conservative on-strike weapon enchantment and
active health effects within the 3-second lethal-magic compression window).
Starting a ground finisher reserves the selected prone NPC until death or the
animation ends or is cancelled. During that interval, the victim cannot enter
ragdoll recovery, advance an animated knockdown toward getting up, or move and
attack through AI.
Ragdoll physics and damage remain active. The lethal damage still comes from
the imported hit key and its normal contact and eligibility checks.

Failing the finisher's impact checks releases the victim immediately, including
after healing or an obstruction. Accepted contact retains ownership through
the asynchronous Lua damage handlers, preventing recovery between the hit key
and death. A surviving victim is released when the animation finishes, including
when a combat handler vetoes the damage.
Cancelling the attack or destroying the player's controller also releases
it. Paralysis and teleport are validated before animation updates can be skipped
or the teleport flag cleared, so they cannot hold a living victim until a delayed
attack resumes. The reservation is transient and is cleared on loading a save. When ground
finishers are enabled, wounded NPCs below the configured threshold stay down
for at least 2.75 seconds on land. The low part of either get-up animation
is still eligible. Dropped items do not block access to the torso.

Implementation: [character controller](../apps/openmw/mwmechanics/character.cpp),
[ragdoll recovery](../apps/openmw/mwphysics/physicssystem.cpp), and
[AI scheduling](../apps/openmw/mwmechanics/actors.cpp).

## Sprint and jumping attacks

A ground rush starts when a charged attack is released while sprinting forward.
A light click during a sprint keeps the ordinary fast attack. A heavy windup
started on the ground can transition into the falling attack when the player
jumps. Airborne heavy attacks take priority over a ground rush; a light airborne
click keeps its ordinary attack too.

With the first-person two-handed sets, the claymore cuts up from the left,
the battle axe cuts down from the right and the warhammer drops from above.
The charge and release meet on the same held frame. Starting a sprint with
a raised claymore or axe adds a short transfer from overhead to the loaded
side. Each rush has one forward impulse and one full-strength impact. The
hammer uses chop damage and the blades use slash damage. A wall contact
during the swing interrupts it and brings both hands back on the incoming
side. These clips ship with the game and use the existing recipe 79 import.

A fresh attack pressed in the air shows the falling preparation immediately,
instead of first showing a directional ground windup. This preparation alone
does not commit a heavy attack: a short release still takes the ordinary quick
attack path. Once the hold threshold is reached, the falling attack continues
the same preparation clock without restarting it. Landing before that threshold,
blocking, changing animations or unequipping removes the preview.

A jump request alone does not start the airborne clip: the player must have
actually left the floor. Holding Attack through landing returns to the captured
ordinary charged stance without striking. Releasing in the air commits the
falling strike after its minimum raise; landing can finish that queued release.

The fast-chain option controls short-click chains. Turning it off preserves
the imported heavy attack's directions, source speed and charged hold; it does
not replace a forward windup with Morrowind's thrust preparation. Classic mode
and animation sources without the imported attack markers retain their fallback.

Refreshing combat settings during an attack ends its weapon animation before
resetting the controller's hit and charge state. A subsequent short click starts
with a fresh clock instead of inheriting a completed windup. This also clears
buffered bow shots; equipment attach/detach animations retain their own handling.

Each original rush movement event adds an impulse in the player's current
horizontal facing direction while the player is grounded. The impulse has no
upward component: the normal collision solver follows downhill support. Jumping
or walking off a ledge skips subsequent rush impulses without replaying them on
landing; the attack animation continues while ordinary momentum and gravity
control the flight. Turning between grounded blows changes the direction of
the second impulse. Retained momentum uses Dark Messiah's rush surface friction
until the animation ends or is interrupted. A successful first hit no longer
clears that momentum. Actor and world collisions and the existing melee contact
checks still determine travel and hits. Reloading or changing the first-person
animation set also clears the discarded combo, releasing movement input and
natural fatigue recovery even if the combo option itself stays enabled.
Teleporting cancels ground rushes and all falling-combo phases before the
arrival update can apply another combo impulse or hit.

The original movement events (2136) differ from swing sounds (2107) and weapon
contacts (2102/2139). Their times are recovered relative to the existing recipe
38 text keys for sword, shield, dagger and staff clips. The weapon-specific
impulse strengths come from the original QCT data. The adapted spear rush keeps
its own existing entry/drive impulses and single thrust. Spears and halberds
carry their incoming sprint velocity through the same rush friction channel
from the start of the attack. Ordinary running charges do not enter a rush.
No import regeneration is required. Rush friction is transient and is cleared
on interruption, death, controller teardown and save loading. Teardown releases
combo and finisher flags only while the actor's runtime data still exists;
loading a save must not recreate actor data that world cleanup already cleared.
If actor data is already cleared, detaching a controller drops its listener and
animation pointer before cancelling local special-action state. It does not
disable clips or rebuild animation layers during that teardown. Normal live
actors still use the ordinary cancellation path. Repeated detachment returns
before touching an actor whose cell may already have been destroyed.

Implementation: [combo state and events](../apps/openmw/mwmechanics/character.cpp)
and [movement integration](../apps/openmw/mwphysics/movementsolver.cpp).

## Cancelling an attack with block

In Dark Messiah mode, raising the melee guard cancels an ordinary windup,
released swing or follow-through independently of the fast-chain option.
Pending hits, offhand strikes and queued attacks are discarded. Already
delivered damage and its fatigue/adrenaline cost remain in effect. Wall-bounce
recovery and paired or scripted actions keep their existing interruption rules.

The cancelled Attack press stays suppressed until Use is released. Continuing
to hold it, including after lowering the guard or refreshing combat settings,
cannot start another charge. A fresh press can attack again; charged attacks
from an already raised guard retain their existing behavior.

Right-clicking a drawn bow lowers it without firing or consuming its attached
arrow, and clears any buffered repeat shot. An arrow already released remains
in the world. Bow cancellation also works with melee guard options disabled.
The existing ready pose fades in locally in either animation-smoothing mode;
no new import is required. Classic arm mode retains its original behavior.

## Weapon-clinch entry and camera

The arms, item-grip animation and camera motion start together at contact while
the opponent approaches the paired position. Alignment no longer freezes the
first pose or restarts the animation and contest clock. The contest runs once
for the original 43/30-second interval. Classic mode needs three fresh Attack
presses to win. Risk & Aggression needs four to six, depending on the strength
and weapon-skill difference, and ignores presses in the first 0.22 seconds.
Holding Attack does not repeatedly add presses. The outcome is evaluated at the
deadline. Menus pause the contest and animation together.

A weapon deflection plays its short contact impact. The sustained versus grind
starts once when the paired animation actually begins. A late timed parry,
ineligible weapon or interrupted pending pair therefore retains ordinary
deflection feedback without announcing a clinch. Every entry, including
an adrenaline counter, requires the NPC to be fighting the player. A hit
on an NPC fighting someone else can then trigger the usual assault response.

With **Physical weapon hit detection** (`meleeGeometry`) enabled, two charged
swings that meet head-on can also start a clinch. This entry uses the weapon
sweep to determine whether the opponent's blade is moving and has yet to hit.
Disabling the setting leaves the timed parry route available. The combatants
must face each other and both swings must reach 80% strength. A windup, a leap
before landing or a shield braced ahead of the swing does not count. Exhaustion,
an armed or spent adrenaline charge on the current strike, the weak opening
cut of a one-handed rush and slides all exclude a charged clash. This includes
a slash started during a slide and released after standing up.

The weapon, distance, stamina and cooldown checks match a parry. If any check
fails, the blow resolves normally. Otherwise, the blow deals no damage and
starts the contest without awarding a perfect shield block. The engine logs
this entry as `BRUTAL_CHARGED_CLINCH`.

The versus grind uses Dark Messiah's `Sword_Versus_Sword` recordings,
imported as `parry_01` to `parry_03`. A menu pauses the playing sound.
Closing the menu resumes the same recording at the same playback position,
volume and pitch. The sound fades out on a win, loss or cancellation. If
the contest ends while the sound is paused, it stays silent.

Metal blades throw their first sparks when the rendered weapons touch, then
every 0.1 to 0.25 seconds while held together. The engine checks the latest
pose before emitting each burst at the midpoint between the closest points of
the blades. It discards queued bursts after separation or the end of the
contest. Spears and halberds meet the other blade on the wooden haft and
produce no sparks. All clinch entries use the same reduced intensity and
respect the spark effects option.

During entry and contest, Dark Messiah directs the view from the player's eyes
toward the opponent's animated chest, with the separate head-motion track added
on top. The port now follows the corresponding native body head and NPC Spine2
joints throughout both phases. It no longer levels the pitch during alignment.
The angle follows actor proportions and poses; there is no fixed dagger-specific
camera rotation or extra grip turn.

Winning a clinch can disarm the opponent. The chance follows the strength and
weapon-skill difference already used for click scaling: none when the opponent
leads by more than 20, 10% down to -10, and 20% from there. A wounded
opponent has a 30% chance in both lower bands. As for a guard-break disarm, that
means a wrist wound, or health below the wounded fraction while the wounded NPC
option is on. These are final values. An opponent holding a shield is never disarmed; one that stays
equipped behind a two-handed weapon does not count. Without
equipment physics nothing is rolled or logged. Otherwise the result is decided
once, after the winning exit starts, and logged as `BRUTAL_CLINCH_DISARM`. A zero
chance does not consume a random number and is logged with `roll=none`.

## Dual-dagger shoulders

The anatomical arm retarget preserves the palms and native segment lengths by
translating the clavicles. In the high dagger-clinch pose this could bring the
open ends of sleeves in front of the eye. The separate first-person torso is
hidden during the paired animation, making those ends look detached. A wider
first-person field of view makes this more visible; it also occurs at 60 degrees
and with the blade-contact correction disabled.

During this pose the clavicles and shoulder joints now follow the native body
shoulders. Each upper arm spans from that shoulder to its existing elbow. Its
length adapts while the forearm's local transform compensates for the changed
parent. The evaluated world transforms of the forearms, hands, fingers and both
weapons stay in place, preserving the authored grips and blade contact. The
shoulder attachment blends in and returns smoothly on exit or cancellation.
Early cancellation fades from the last applied entry weight rather than jumping
to a fully attached shoulder first.
It does not move the camera or require regenerating animation files.

Implementation: [paired combat](../apps/openmw/mwmechanics/swordclinch.cpp),
[pose correction](../apps/openmw/mwrender/clinchpose.cpp), and
[head motion](../files/data-brutal/scripts/brutal_morrowind/clinch.lua).

## First-person body with extended weapon stances

Animation packs can add first-person locomotion groups such as ReAnimation's
`idle1s` and `walkforward1s` without adding matching third-person body groups.
The visible body uses its own compatible `1h` group when an extended one-handed,
bow or crossbow stance is missing, or `2c` for a missing `2b` stance. The native
base group is the final fallback when available. This applies to known idle,
movement, turn and jump groups; an existing custom body group takes priority.

In the Dark Messiah first-person view the step controller owns the lower
body, including while a weapon pack supplies the arm stance. Drawing a
short blade in sneak and standing up with it drawn must return the pelvis
to standing height and let both feet move on the next step.

For beast races, [the importer](../tools/dm-import/scripts/animation/beast_body.py)
takes the poses from Morrowind’s `xbase_animkna` skeleton and keyframes.
The first-person clips supply the timing. A short tap finishes on the
leading paw. Reversing direction changes the leading side by half a cycle.
Diagonal steps turn the pelvis and counter-rotate the upper back. Both legs
and the tail branch from the first spine joint, so only the two joints
above it follow the camera while the player stands still. Running and
sprinting share the cadence rules above. Sprint reach stays within the
length of the native leg segments. These clips load only on the visible
first-person body and its shadow.

## First-person clothing near the eye

The Dark Messiah view uses a separate arms rig and visible equipped body. Some
native `.1st` robes also contain chest surfaces weighted to Spine2. That bone
lies outside the arms rig's aimed and lowered neck subtree, so crouching and
looking up could expose stationary chest geometry above the eye. Bulky cuirasses
on the separate body can also intersect the view near the camera.

The arm rig now keeps triangles whose vertices are predominantly owned by arm,
clavicle or finger bones. Their retained skin weights are normalized to those
bones, preventing mixed torso weights from stretching a sleeve. Fitting detaches
only the instance's topology and weights; the cached model, NPCs, shadows and
normal world geometry retain their original data. Held weapons and shields are
excluded from this garment fitting.
The same ownership policy handles NIF skins and COLLADA rig holders, including
their dynamic skinning copies. Indexed vertices without retained bone weights
cannot pass the unchanged-weights fast path. Unused vertices keep their original
bind data; shared source rigs and ordinary world instances are not modified.

The secondary visible body also enables an eye-space clipping plane at 20 units,
scaled with the actor transform. The guard fades out smoothly when looking down
and is released 30 degrees below the torso's horizon, preserving close chest and
robe detail. Only that body's near surfaces are clipped;
the world, independent arms, held objects and projection depth keep their ordinary
rendering. The plane uses slot 2, separate from reflection and garment-coverage
planes. Both changes apply in Dark Messiah first-person mode without moving the
eye, changing animation timing, or listing individual equipment IDs. Existing
recipe-38 imports remain compatible.

## Validation

The post-0.5.0 held-object, water and sheathing fixes described below use the
existing recipe-51 assets. They change runtime fitting, equipment visibility
and the water shader; they do not require new animation files or a reimport.

### Large-object throw windup

Broad two-handed props rotate overhead during the raise and throw phases.
Their hand spacing narrows to a reachable span, with underside support for
bulky objects and a forward arc around the face. Shafts and strapped shields
retain their own grip policies. Overhead clearance searches forward and upward
before trying modest downward offsets. Ordinary two-handed side avoidance is
bounded and prefers the previous side, reducing arm jumps during camera turns.
The raise phase uses a higher fitting speed limit so it can follow the authored
windup without lagging towards the chest.

Local Linux first-person checks covered bowls, a bucket scaled to barrel size,
round and tower shields, a warhammer, a basket, a pot and a lantern, including
camera turns and nearby obstacles. With smooth animation transitions ON and OFF
and movement smoothing ON, `object_grab` passed 77/77, `grab_clearance` 240/240
and `object_grab_fragments` 64/64 in each mode. `object_grab_matrix` remained
113/114 in each mode: the left-palm warhammer shaft check also fails on the
unchanged 0.5.0 baseline. Selected first-person bowl, bucket and shield images
were inspected during acceptance.

### Above-water refraction

The reported case has the camera above the surface and the body submerged;
fully underwater viewing is a separate control. Deep-water pixels could use
large refraction offsets to sample the nearby shallow body a second time.
The shader now limits the refraction offset using both the original and sampled
depths, with bounded refinement, and cancels offsets across either direction
of the foreground visibility boundary. Reflections retain their separate offset.
The depth refinement applies to above-water viewing.

The completed local first-person reproduction used the reporter's quicksave,
refraction and postprocessing enabled, with the eye just above the surface.
Armed, unarmed and moving cases were checked for duplicated legs and swimming
arms, alongside shore and reflection controls.

### Carried-left visibility while sheathing

Imported first-person unequip clips append a 0.2-second return to empty hands.
Their early detach key can precede the shield leaving the screen. The runtime
now hides carried-left equipment at the tucked bottom of the motion, before
the empty-hand return, and clears its visibility on interrupted unequip paths.
The ordinary carried-light visibility policy is preserved.

The completed local first-person check inspected sheathing frame by frame at
quarter speed with smooth animation transitions ON and OFF and movement
smoothing ON. Shield drawing and sheathing with a carried torch were controls.
These are local Linux results; Windows and macOS gameplay was not rerun.

### Earlier validation

The first-person clothing fix was checked on 16 native cuirass/robe forms, with
Dark Elf, Khajiit and Argonian bodies, a female-body control and FOV 69/90/110.
First-person block and dual-dagger-clinch regressions preserved weapon contact.
Ten native component checks cover the retained sleeve's actual skin pose and
isolation from the shared world model. Existing Morrowind mode remains a control.

The subsequent review regressions reproduce save loading during active sword
and spear rushes, backstab execution and a ground finisher. Targeted native NPC
checks cover equal movement commands reached from different directions, smooth
stops, stationary spear travel and unkeyed root recovery with round/tower shields.
Average physical movement is compared over complete foot cycles; short samples
can differ because the clips retain their authored stride rhythm. Additional
component checks exercise equivalent NIF/COLLADA sleeves, sparse weights, source
isolation, full bone/surface preservation during ragdoll freeze, and replacement
walk sources with incompatible foot contacts. These are targeted checks, not a
performance profile or certification of arbitrary replacement meshes.

The follow-up Gemini review fixes passed 33 first-person gameplay runs
(2,031 checks) and 645 production-helper scenarios on the final Linux build.
Controls against the preceding engine and isolated content overrides expose
the original failures. Cases include exhausted bow/crossbow/thrown preparation, exact fatigue
recovery/depletion frames, both shield-contact modes with NPC AI off, kick/bash
reactions inside a light-protection window, teleport during rush and all three
falling phases, gait/run-flag combinations with Jump, and levitation activated
after landing has already started. A test-only `fJumpRunMultiplier = 1.2` exposes
the gait difference masked by the installed value 1.0. The short-clinch
hypothesis is rejected: its public duration minimum 0.5 s exceeds the 0.2 s
shoulder entry. No clinch timing or balance constants are changed for it.

The independent post-0.3.3 review corrections passed 27 isolated first-person
gameplay runs (1,817 checks), with selected PNGs and native state/impact logs. Four
control scenarios reproduce the original failures on the preceding engine and
pass on the corrected one: animation-set changes during a rush, paralysis during
a ground finisher, aimed bow equipping without attack, and exhausted hits on a
creature. Additional cases cover same-cell teleport cancellation, normal finisher
completion, full charged accuracy misses in both contact modes, classic light/
heavy/weak shield blocks, exhaustion across repeated sheathe/redraw cycles,
lockpick/probe use, unarmed creature hits, shielded bow/crossbow defence, normal
rush movement, and three early dagger-clinch cancellations. The actual bundled
kick Lua module also passes six contact-path cases covering healthy/exhausted
living, corpse and prop targets; these are event-dispatch tests, not a new native
prop-physics matrix. Production fatigue, swing, counter, reaction and missile
models pass with the existing balance coefficients unchanged.

The Jump/levitation update passed 15 first-person game runs (205 checks) on its
final engine, including an eight-second bounded gameplay recording. Cases cover
movement on/off, Hoptoad, two levitation strengths and vertical flight, native
Water Walking transitions, unarmed/armored/robed and Argonian bodies, paired
daggers, view switching and attacking while airborne. Six rendered-bone audits
confirm a frozen jump clock and independent, bounded leg sway. Ordinary jump
height remains unchanged without Jump magic; rush, ground-finisher and weak-hit
NPC counter regressions also pass.

The ordinary-swing fatigue update passed 24 first-person game scenarios (1,351
checks) on its final engine, plus 108 production swing-state scenarios and the
existing 135 fatigue, 324 counter, 45 reaction and 15 missile schedules. Native
checks cover weighted quick/charged swings, unequal paired daggers, a two-target
staff sweep, active and incidental shield contact, the 4.5% ordinary cap,
pause/reset, mixed quick/charge activity, cancellation, god mode, disabled stamina
and 30/60/144 FPS. Blocked strokes retain their existing total fees without
adding the swing fee. NPC recovery, weak-hit reactions and counters, rushes,
late ground finishers and actual bow release/aimed-shield behaviour also pass.

The aimed-missile guard update passed 23 first-person bow/shield scenarios and
eight melee/sprint/ground-finisher regressions (31 runs, 544 checks) on its final
build. Cases cover off-target/vertical aim, idle bow, brief glimpses, reacquisition,
cover insertion/removal, target changes and a foreground NPC occluding another.
Imperial, tower and chitin shields, sword/mace grips, a hidden two-handed shield,
missing shield, crossbow and thrown preparation, and 30/60/144 FPS caps were used.
Real native arrows were stopped by the raised tower and chitin shield surfaces.
The production aim/state helper passed 15 timing schedules across FPS and reaction
delays, with separate geometry, cancellation, lowering and reset assertions.

The preceding stagger update passed 25 first-person gameplay runs (1,022 checks) on its
final engine and Lua package, plus 45 production reaction-state schedules,
135 fatigue models and 324 counter models. Sustained weak sword, charge, paired
daggers, staff, spear and unarmed probes produced no hit-recovery or knockdown
frames, including wounded NPCs and weak damage above the full-stagger threshold.
NPCs retained their native attack hit keys during these exchanges. Controlled
kick/bash/slide checks and real weak sprint/falling contacts also passed.

A sustained high-damage light series still caused reactions, but the NPC reached
its ordinary hit keys instead of repeatedly restarting full stagger. Normal
charged reactions, recovery of normal strength, stamina-disabled behaviour,
exhaustion counters with sword/mace and different shields, a restored player's
interrupting kick, and sprint/ground-finisher regressions passed. Diagnostic
reaction probes refill only the test NPC's health so a long series can be
observed without killing it; some deliberately raise Strength to cross the
10%-health full-stagger threshold. They do not establish survival against lethal
damage or guarantee that an attempted counter hits.

The preceding soft-exhaustion build passed 30 first-person gameplay runs (891 checks):
14 combat/fatigue scenarios, two controlled active-guard cost probes, 11 weak-hit,
recovery and stamina-disabled probes, and three sprint/ground-finisher regressions.
Native contacts verified the 0.25 physical-damage multiplier for fast and charged
blows, zero defender fatigue loss on active sword/shield guards and lowered
shields, and the return of normal damage after recovery. Weak staff, spear and
paired-dagger contacts also execute normally. The NPC still commits its ordinary
counter while repeated weak attacks or a held charge continue.

AI cases cover longsword/mace and imperial/tower/chitin shields, full/partial
player reserves, approach, distant timeout, loss of sight behind solid crates,
early player recovery, low NPC reserve and kick interruption before the counter
hit. Equipped NPC weapon IDs are checked during combat. Native animation keys
authenticate actual starts and recovery; priority does not guarantee a hit or
prevent ordinary interruption. The production counter helper passed 324 state
simulations; the fatigue helper passed 135 scenarios including weak spam,
reserve boundaries, series continuity and frame integration at 30/60/144 FPS.

Earlier fatigue builds separately passed 21 stamina scenarios plus three
sprint/ground-finisher regressions. Those covered the progressive cost cap,
pause reset, Block 0/50/100 and held-charge recovery. An independent numeric
audit matched 56 native contacts to their fatigue costs. Their former hard
exhaustion input gate is superseded by the weak attacks described above.

The sprint/jump fix passed 18 first-person gameplay runs with 245 checks,
including grounded and airborne light/heavy input, charging before a jump,
turning between rush blows, 30/60 FPS, early/late interruption, sword/shield,
dual daggers, staff and spear, wall collision and native hits against long-sword
and mace NPCs with imperial/tower shields. The same build also passed the late
ground-finisher regression. Six independent trajectory audits compare actual
velocity changes with event times decoded from the original MDLs, including
the changed facing for the second impulse. Original-game behavior is referenced
against the issue author's videos and the original server/event data.

The ground-finisher fix passed 11 additional first-person gameplay runs with
246 checks. These cover late and ordinary entry, one-handed swords, dual
daggers and a staff, three shield shapes, live NPC AI during the execution,
animated knockdowns with ragdolls disabled, cancellation by unequipping,
outside healing, save/load during the finisher and a combat handler vetoing
the hit. Unclaimed NPCs recover normally, and cancelled victims resume native
AI movement. The late-entry checks retain the prone pose through the interval
between the imported hit key and actual death.

The pursuit changes passed 223 real-game checks in isolated Linux profiles,
including circular and backward movement, five melee loadouts with different
weapon grips, round and tower shields, guards, ranged weapons, magic, the archer
kick, low fatigue, long fights and four simultaneous native AI pursuers. Melee
attacks and contacts came from the running game rather than injected NPC hits.

The preceding combined pursuit/clinch build passed another 20 first-person gameplay runs with 430
checks. These covered first-person FOV 60/69/90/110, bare arms, clothing and
steel/ebony/daedric armor; NPC short, long and two-handed blades; round and tower
shields; victory at 30 FPS, loss, outside interference, unequipping, save/load
during a clinch, menu pause/resume and restoration of controls and body visibility.
Sword, staff, spear and claymore runs also checked the shared camera change.

A separate 180-frame diagnostic run compared actual world matrices before and
after shoulder attachment on the same rendered frame. The maximum coefficient
difference for the hands, weapon nodes and camera was 0.000184; shoulder-anchor
error stayed below 0.000187 world units. Only the upper-arm span changed, reaching
approximately 1.433 times its original length in that run. The largest final
blade-contact gap across the accepted gameplay runs was 0.000261 world units.
First-person images were reviewed alongside these measurements. Diagnostic
logging is excluded from the product build.

These are local Linux gameplay results; Windows gameplay was not rerun for these
changes. The released 0.3.3 package predates the fixes described here.
