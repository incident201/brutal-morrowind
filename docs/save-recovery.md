# Save recovery in Brutal Morrowind

## Invariants

A player should be able to keep playing after a visual or physics snapshot fails.
Keep one authoritative object with its reference ID, cell, alive/dead state, ownership
and inventory. Preserve quest variables, journal entries and ordinary mod state.
A fallback may change the pose, drop a wall attachment or remove one mark.
It must never create a second owner, duplicate loot, replay a death or transfer an
inventory to a display-only fragment.

| State | Recovery boundary and action |
| --- | --- |
| Profile, player, globals, scripts, journal, cell and inventory structure | Stop on a proven loss or an untrusted boundary. Give the reason. Offer a verified previous copy of that slot with its local date and time. Load it only on explicit acceptance. |
| Detached body across cells | Reject an invalid standalone `BFRG` snapshot. Keep the first valid record for duplicate owners. Reuse the dead actor in its own cell. A temporarily absent rig or an unloaded cell keeps its pending snapshot. |
| Local pose, cuts or pin | Preserve the actor and valid cut flags. Retry from ordinary dead-actor state. A rejected snapshot must give way to a fresh capture. |
| Dropped equipment | Preserve the actual item. Revert to the ordinary model when a saved mesh cannot be used. Reset bad motion to rest. A newly staged equipment transfer still uses its existing rollback path. |
| Carried object | The cell owns the item and its transform. The player script saves the grip and previous stance. The global script confirms which reference was physically held. Resume once when both agree and the item is reachable. If either handle is unusable, keep the original item and restore the stance without repeating a pickup, crime or throw. Legacy dropped items stay dropped. |
| Carried head or limb | Both scripts must identify the same dead actor and detached part. Allow up to 0.6 seconds of simulation for cuts to return. Check reach against the loaded part even if the body stayed in another cell. If restoration fails, leave the part loose and restore the player's stance. |
| Projectiles, wound and restore timers | Skip one bounded entry. Never skip the shield, player, neighbouring timer or cell containing it. |
| Blood | Keep independent world marks, soles, pool sources, weapon marks and actor decals. Apply the same geometry and size limits on recovery. |
| Lua callback error while writing | Log the failure, warn the player and publish the remaining progress to a separate protected slot. Keep the previous slot intact. |

## File and slot lifecycle

1. Build the whole file in memory. Validate the output before publishing a slot or replacing any file.
2. On overwrite, check the previous file and atomically write its original bytes to
   `.recovery/<slot filename>` with the original modification time. If verification or backup fails,
   preserve both existing generations and use a new name. Each ordinary slot has one backup generation.
3. Publish the primary with the atomic writer. Update the slot list only after publication succeeds.
4. Before clearing the running world, check file bounds, required records, the profile, supported format
   and content dependencies. For recent formats also decode the player, cell IDs and globals.
   Load the same bytes that passed validation. A later model or script failure can still happen during activation.
5. Report recovered data once to the player during load and log details. Protect the source of a recovery
   with a marker under `.recovery/protected/` and exclude it from quicksave and autosave rotation.
   The first save after recovery uses a fresh slot. Explicit deletion in the save menu owns both generations.

## Extending the format

Format 43 writes a final `BEND` record with a `BSUM` directory. Its trailer holds the directory
length and CRC32. Verify the directory before using its offsets. Each record has its own length,
a checksum over the required spans, and versioned optional ranges with offsets, lengths and checksums.
A damaged standalone transient can be skipped even if its own header is invalid.
The directory covers the Lua envelope separately from known visual strings. The native `BWB4`
and `BMD2` readers check bounded entries individually. CRC32 detects accidental damage.
It provides no authentication.

Register new optional fields in `components/esm3/saverecovery.cpp` at the smallest independent
recovery boundary. Keep unknown fields in the required spans by default. Share value checks between
read and write. Validate sizes before allocating, reject nonfinite transforms and use a temporary
value until decoding succeeds. A full record skip is reserved for standalone transient records.
Never search binary bytes for a plausible tag, especially inside `PLAY`, `CSTA` or nested inventories.

Released formats lack a completion directory. Their record count is an estimate.
Require additional evidence before treating a mismatch as lost progress, such as a missing player
cell or a missing global with matching content. Only skip legacy extensions at known boundaries.
An old file with a plausible but altered value can be indistinguishable from an intact save.
Keep the original if in doubt. A verified backup passes the same structural checks as a normal load.
Legacy files cannot acquire checksums retroactively.

## Regression checks

Run the normal `openmw-tests` and `components-tests` executables. The focused suites include
`SaveRecovery.*`, `SeparatedCorpseTest.*`, `BrutalBloodSaveTest.*`, `ActorBloodRecovery.*`,
`BrutalSaveAtomicity.*` and the ESM save/load tests. Add a damaged neighbour case when adding
a saved field. Confirm that saving and loading the repaired state does not report the same error again.

The Linux integration test requires a current packaged build with its build manifest, the attached
Dark Messiah import, NVIDIA offscreen rendering and the Morrowind data files with both expansions.
It copies settings from the supplied profile. All slots, logs and caches go to a new output directory.

```sh
python3 scripts/test_save_recovery.py --package "$PACKAGE" --data "$DATA_FILES" \
    --profile "$DEMO_PROFILE" --output "$NEW_TEST_DIRECTORY"
```

The test creates a game, saves, overwrites and cold-loads in isolated profiles. It verifies
an inventory count, quest globals, Lua state, original slot bytes, a damaged optional value,
a missing completion record, and both outcomes of backup verification. It stops at the backup
prompt. For changes to the dialog, exercise acceptance and cancellation in the game and check
that accepting returns to gameplay and a subsequent save leaves the source intact.

For actor or item changes also return to the owner's cell after a cross-cell save. Compare actor IDs,
item stacks and loose gear before and after a second save. Include genuine stock OpenMW and
released Brutal Morrowind fixtures when changing format or compatibility checks.
