# Build caches

Dispatch macOS builds from `main`, passing the revision to package as `source-ref`.
GitHub isolates feature-branch caches: a compiler archive saved there cannot warm
a later default-branch build. A successful restore step also does not imply a hit.

`Maintain build caches` removes superseded compiler archives and closed-PR copies,
deduplicates caches already available on main, and targets 8 GiB total storage to
leave room for in-flight builds. It always preserves the latest main compiler
cache for each platform and never deletes Python, Qt or build-image caches. The
policy can be previewed with `GITHUB_REPOSITORY=owner/repo python3
CI/brutal/prune-actions-caches.py`; `--apply` performs the deletions.

macOS also retains the latest two trusted `compiler-cache-macos-*` workflow
artifacts for up to 90 days. If
the shared Actions cache was evicted, the build restores this checkpoint from a
trusted default-branch or release run. Pull-request artifacts are excluded.
Python/Qt caches are saved before compilation so cancelling a long build does
not discard a completed dependency setup.

The build summary and `macos-*-cache-statistics` artifact report compiler hits,
misses and build-stage duration. These counters, rather than an archive match,
are the evidence that a repeat build actually reused compiled objects. A cold
build or compiler/SDK change can still require a full compilation.
