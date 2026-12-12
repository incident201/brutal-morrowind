Brutal Morrowind **0.5.2** includes the following changes since **0.5.1**.

## Creature physics and performance

- Fixed Bonelords coming apart or staying upright after death. Improved joint placement on rigid creatures and the way quadrupeds fold their legs.
- Walking nudges NPC and creature corpses according to their mass. Kicks and slides retain their own strength.
- Improved how overlapping bodies separate and settle in piles. Resting bodies skip redundant movement and mesh updates.
- Limited the push out of walls and floors that could send large creatures such as bull netches flying.

## NPC combat

- When one opponent starts a kick, nearby fighters can keep attacking or bash with a shield. Flanking NPCs no longer dodge in unison when the player aims elsewhere.
- NPCs track the player during a melee block. Warhammers and battleaxes now follow the same two-handed grip constraints as greatswords.
- During shield bashes and block attacks, the moving shield can intercept melee strikes. Hits to an exposed body part now get through.

## Water

- With physical projectiles enabled, players and NPCs can fire arrows, bolts and thrown weapons underwater. Water slows projectiles and reduces impact damage. NPCs account for drag when aiming underwater.
- Ordinary spent missiles can sink and be recovered. Enchanted missiles are consumed when they lose momentum underwater.
- Recognizable wooden objects such as wooden cups and bowls can float. Metal equipment sinks.

## Updating

Replace the Linux package, run the Windows installer, or drag the updated macOS app (experimental, Apple Silicon, macOS 15 or newer) to Applications.

Dark Messiah import recipe **51** is unchanged. Updating from **0.5.1** requires **no reimport**. Existing saves and settings carry over. Some creature corpses may settle into a different pose on first load. Keep a separate save if you plan to return to 0.5.1.
