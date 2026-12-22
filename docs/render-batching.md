# Render batching in Brutal Morrowind

## Choosing a path

The engine reads these environment variables once. Set a variable to `1` before
starting the process to disable the corresponding path. Unset it or use `0` to
leave the path available. A parent switch takes precedence over its children.
The `Render batches` log line lists the effective startup settings. The first
occurrence of each tracked rejection is logged as `Render batch fallback`.
A graphics context can additionally disable streaming at runtime.

| Environment variable | Effect when set to 1 |
| --- | --- |
| `OPENMW_DISABLE_RENDER_OPTIMIZATIONS` | Master switch: disables all render batchers, single-pass shadow culling, and water reflection culling below. |
| `OPENMW_DISABLE_RENDER_BATCHES` | Use the original scene nodes for all four paths below and disable the skeleton fast path. |
| `OPENMW_DISABLE_SLEEPING_BATCH` | Keep sleeping actors and props on their usual render paths. Physics sleep is unchanged. |
| `OPENMW_DISABLE_DYNAMIC_RIGID_BATCH` | Keep rigid props and rigid attachments on their original nodes while active. |
| `OPENMW_DISABLE_SKIN_BATCH` | Skin each rig separately. Also disable world grouping and the skeleton fast path. |
| `OPENMW_DISABLE_WORLD_SKIN_BATCH` | Allow per-skeleton groups only. |
| `OPENMW_DISABLE_SKELETON_FAST_PATH` | Use ordinary skeleton traversal. Per-skeleton groups remain available. World grouping is disabled. |
| `OPENMW_DISABLE_SHADOW_CULL_CAPTURE` | Fall back to per-cascade shadow map culling and `ShadowsBin` sorting instead of single-pass shadow cull capture. |
| `OPENMW_DISABLE_WATER_REFLECTION_CULL` | Always render the water reflection RTT pass and disable both off-frustum reflection skipping and GPU occlusion queries. |
| `OPENMW_DISABLE_WATER_OCCLUSION_QUERY` | Keep CPU off-frustum water reflection skipping, but disable GPU occlusion queries on the water plane. |

The global switch isolates the additional batchers within this fork. Individual
rigs can still use parallel CPU skinning. Gameplay, other engine changes and
OpenMW's own scene optimizations stay in effect. Use a separate stock build for
an upstream comparison.

## Ownership and publication

* `MWRender::Objects` owns the two scene batchers. Detach animations before
  queueing them for background destruction. Only the scene owner can change
  registrations. Destructors running in the unref queue must never call back
  into the batchers.
* `CorpseBatcher` captures the complete visible model or keeps the original.
  A pending snapshot leaves the original visible. Waking cancels either a
  pending or a published registration. Revalidate the owner, skeleton and pose
  before publishing a deferred corpse. A failed corpse capture skips the next
  60 sleep notifications before the normal retry cycle resumes. Waking clears
  this delay. Exhausting the per-frame registration budget does not set it.
* `DynamicRigidBatcher` collects compatible rigid parts, prepares instances
  and optionally transforms small meshes into a shared world-space stream.
  Lack of a stream slot falls back to instance draws. Lack of a command slot
  restores all original rigid nodes and hides the batch root for that frame.
  One owner may span several partitions.
* `skinbatch.cpp` plans per-skeleton groups, shared world groups and individual
  rigs. A busy world command slot returns its members to per-skeleton groups.
  Reserve all bindings and vertex storage before dispatch. Publish frame tags
  only after workers finish. Without a reservation the individual rigs render
  through their original nodes. An idle world group expires after 120 updates
  even if other groups in its tile remain active.
* `RigGeometry` keeps the last pose for hit queries. Local skinning invalidates
  the streamed view, including on reuse of a local pose. Stream readers pin the
  slot for the full query. If it has expired, reconstruct positions from the
  last skin transform and bone matrices.

## Shared code in components/sceneutil

| Module | Responsibility |
| --- | --- |
| `batchgeometry` | Check attributes, extract complete triangles and update padded draw bounds. |
| `batchmaterial` | Check material state, partition compatible draws and deduplicate texture and uniform bindings. Only cache-owned immutable uniforms can be evicted. |
| `batchdrawstate` | Track textures, uniforms and opaque shadow draws for one pass. Each drawable still owns its vertex format and matrix changes. |
| `batchstream` | Reserve and pin four-slot rings. Rigid and skin data use separate rings. OSG's context manager owns the shared GL buffers. |
| `batchexecutor` | Dispatch synchronous CPU jobs with participation by the calling thread. Skin and rigid work retain separate worker sets and thresholds. |
| `skinbatchdrawables` | Submit per-skeleton and world draws using the published bindings. |
| `batchsettings` | Resolve startup switches and report fallback reasons once. |

The streaming path uses the existing buffer functions and shaders. Missing
buffer functions disable both streams at context setup. A buffer name creation
failure detected during Draw disables the affected stream for future updates.
The already submitted draw can be lost for that frame. Do not change scene
masks from a draw thread.

## Checks for the next in-game pass

Compare the same populated area with all paths enabled, all disabled and one
path disabled at a time. Check cell unload and exit with pending registrations,
wake before publication, mixed supported and unsupported geometry, the first
decal followed by another hit, and exhausted stream and command slots. Verify
picking, main view, shadows and reflections. Track memory over repeated routes
and separate timing runs from detailed profiling.
