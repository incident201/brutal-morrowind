# Brutal Morrowind maintenance

## Save compatibility and recovery

For any change to persisted engine or Lua state, follow [the recovery rules](docs/save-recovery.md).
Classify the data, identify its owner, define a bounded fallback and test the failure path.
A damaged visual or physics snapshot must never prevent loading an otherwise intact character.
Never scan for the next tag, reset a whole cell or inventory, or silently manufacture lost progression.
Keep the original slot out of autosave rotation after recovery.

Include an automated regression for each new saved extension. Exercise a clean round trip,
a damaged entry followed by a valid neighbour, and a second save and reload after recovery.
Check identity, quantity, death state, quest globals and absence of repeated side effects where applicable.
Keep older released Brutal Morrowind and stock OpenMW saves readable. Compatibility between
unreleased nextgen development snapshots is optional.
