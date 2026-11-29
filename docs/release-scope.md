# Source license and release scope

The approved public scope is the original simulator source under [Apache-2.0](../LICENSE) and the current dimensioned vehicle proxy, including the derived shaft coordinates used for its seven joints. The proxy is not the exact assembly or a wet calibration. The audited development preview can be published to `main` and identified by an alpha prerelease tag. That does not relax either mission gate for v1 or relicense third-party material.

| Input | Disposition for the new main |
|---|---|
| Original simulator packages, tests, tools and docs | Review provenance in the proposed diff, then publish under the project license. Generated proxy meshes are built from the cleared source model. |
| Pinned Pixhawk/Jetson history and course resources | Preserve the archive ref as-is. Ship catalog and importer code, not copied SDF, artwork or generated course bundles. Load pinned assets into ignored run directories for local use; archive availability is not permission to redistribute again. The legacy world manifest declares MIT and the emoji folder contains a Fluent Emoji notice; neither establishes clearance for all course composites or models. |
| Exact Onshape geometry, exports and calibration | Keep STEP, exact mesh leaves, raw responses, measurement receipts and exact appearance overlays local. They are not prerequisites for the portable build. |
| Firmware, allocator, autonomy, vision weights and viewer | Use explicit pinned checkouts or separately built installations; do not bundle source copies, binaries, weights, web assets or modified installs. Their own terms apply. |
| Photos, GIFs, logs and other run artifacts | Do not include in the public diff or README until each source asset and recording is separately cleared. Keep them in ignored local run directories. |

Before pushing, inspect the proposed branch's entire diff and staged manifest for copied third-party content, secrets, private inputs, generated files and machine-only paths. Verify the legacy ref still names the preserved commit. A clean checkout must reproduce the operator workflow via the declared inputs; it must not depend on an existing run directory or a patched production install. For the alpha, verify the installed fixture and document the failed or unrun checks. For v1, the [open mission gates](known-issues.md) and full end-to-end qualification still apply.
