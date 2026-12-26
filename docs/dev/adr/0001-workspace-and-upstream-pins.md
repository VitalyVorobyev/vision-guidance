# ADR 0001: Workspace Structure, Upstream Pins, and Type Unification

- **Status**: Accepted
- **Date**: 2026-12-03

## Context

`vision-guidance` builds on `etendue`, `vision-metrology`, `calibration-rs` (`vision-calibration-core`), and `lab-ui` (`@vitavision/*`). Auditing the actual checkouts revealed:
1. `etendue` is on GitHub and hard-pins `nalgebra = "0.34"` and `vision-calibration-core = "=1.0.0-rc.1"` (re-exported as `etendue_core::calibration`).
2. `vision-metrology` `0.2.0` on crates.io predates the `curve` and closed-prior `EdgeTracker` modules already merged on `vision-metrology` `main`.

## Decision

1. Structure `vision-guidance` as a Rust-first Cargo workspace (`vg-core`, `vg-sim`, `vg-control`, `vg-perception`, `vg-eval`, `vg-cli`, `vg-server`) with a standalone React/Vite frontend in `web/`.
2. Pin `etendue` crates (`c412a90574de95efd1d8cfc2fd1e78f7bac01d85`) and `vision-metrology` (`74faeee364c224157bedd55f5e2b4fac999c64e2`) to immutable Git revisions in root `Cargo.toml`.
3. Pin `nalgebra = "0.34"` and access `vision-calibration-core` strictly through `etendue_core::calibration` so there is a single unified `nalgebra` and camera-parameter type graph across the workspace.
4. Vendor only the BSD-3-Clause UR5e kinematic description (`robot.urdf`, `robot.json`, `LICENSE`, ~19 KB) into `assets/robots/ur5e/` for deterministic offline CI without modifying upstream repos.

## Consequences

- Zero duplicated math/camera/kinematics crates in the lockfile.
- Reproducible builds on any machine and in GitHub Actions CI without local sibling checkouts.
- Upgrading upstream revisions is an explicit, reviewable single-commit change in `Cargo.toml`.

## Amendment (2026-12-05)

"Reproducible builds on any machine" needs two pins: the upstream revisions in `Cargo.toml` and a committed `Cargo.lock` for every other dependency. The lockfile is committed since 2026-12-06. Bit-exact simulation (same seed, same binary) is a separate property and has its own tests.

## Amendment (2026-12-08)

- **`Cargo.lock` is committed.** CI builds with `--locked`, so every crates.io dependency is pinned by the lockfile and "zero duplicated crates in the lockfile" can be checked from the repository.
- A third upstream is pinned to a Git revision: `calib-light-physics` (`calib-light` at `c821bcf0c090bada90763dcf140071b1b068f73e` since 2026-12-10, `d9c4e32a` before), used by the tier B photometric renderers in `vg-sim`.
- `vg_eval::UPSTREAM_GIT_PINS` lists all three pins with full revisions; `crates/vg-eval/tests/upstream_pins.rs` checks it against `Cargo.lock` and the root `Cargo.toml`.
- The `upstream_pins` string recorded in every `ExperimentLog` (`vg_eval::UPSTREAM_PINS`) still names only `etendue` and `vision-metrology`. Adding `calib-light-physics` to it changes every log and every golden log hash, so it is left for a change that re-blesses the golden hashes on purpose. (Done in the next amendment.)

## Amendment (2026-12-22, release pins)

- `etendue` is pinned at the commit of its tag `v0.4.0` (`af1b0096e513af0fa63b1b80a4e1eb179a7bae1f`), 223 commits after the first pin. It brings `vision-calibration-core` 1.3.0.
- `vision-metrology` comes from crates.io at exactly `0.4.1`; the Git pin is gone.
- **One nalgebra.** `vision-metrology` 0.4 accepts nalgebra 0.34 and 0.35. The lockfile resolves it to 0.34.2, the version `etendue` and `calibration-rs` use. A test checks that nalgebra is locked once.
- **No result moved.** All 52 golden log hashes were identical before and after the update (aarch64-macos), with only the dependencies changed.
- `UPSTREAM_PINS` now also names `calib-light`. The golden hashes leave this string out, so a pin change shows only the presets whose numbers move.
- `cargo deny check` runs in CI (`deny.toml`): licences, advisories, and the two allowed Git sources.
- `calib-light-physics` stays at its old revision in this change, because its newer physics moves the photometric presets (`C29`).

## Amendment (2026-12-22, corrected photometric physics)

- `calib-light-physics` is pinned at `cd2021c17f36f0de75ac37cc30b711ae79738819` (`main`, version 0.3.1; there is no release tag with the corrected physics yet).
- `etendue` moves from the tag `v0.4.0` to `d95ad1969dca7343c630cc89bbf65b7cc28abab4`, the revision that `calib-light` uses. Cargo would otherwise build two copies of `etendue`. No golden hash outside the photometric presets changed. Return to a tag when both have one.

## Amendment (2026-12-23, repaired line detector)

- `vision-metrology` is pinned at exactly `0.4.2`. It repairs `LsdDetector`, which skipped most line candidates and could merge two parallel edges into one line between them.
- One of the 52 golden log hashes changed: `e1_external_line_open_loop`, the only user of the detector. Numbers are in [`results/contour.md`](../results/contour.md#e1-with-the-repaired-line-detector-2026-12-23-tier-b).

## Amendment (2026-12-25, releases of etendue and calib-light)

- `etendue` is pinned at the commit of its tag `v0.5.0` (`6105807a0fc18e206cc1e018c1b960cbc558c80c`), and `calib-light-physics` at the commit of its release 0.4.0 (`ad97effce4576f1f0342a9e2154e8155a4c162ad`), which uses the same `etendue`. `vision-calibration-core` follows to 1.6.1.
- `etendue` 0.5.0 lets a camera have a polarising film. A cell file with one is refused, because the simulator does not use it.

## Amendment (2026-12-25, laser and matching of vision-metrology 0.5)

- `vision-metrology` is pinned at exactly `0.5.0`, and with it `corrmatch` 0.3.1.
- The laser extractor gets two settings of its own, because the defaults of 0.5 follow a reflection beside the stripe: `max_jump_px` is the search window (32 px), and `min_lead` is 3. The comparison is in [`laser-seam.md`](../results/laser-seam.md).
- **The same settings mean something else now:**
  - The score of a laser stripe is twice the strength of its weaker edge. It was the sum of both edges. `min_score` stays 6, so a stripe with one weak edge is rejected sooner.
  - `prior_weight` is a fraction per pixel of distance (0.02: a stripe 50 px away counts half). It was a number of grey levels per pixel (0.2).
  - The tracker uses the shift between two images to find a lost edge again. It uses only a shift with the status `Accepted`. With 0.4.2 only a low score was refused. Now a match at the limit of the search (`SearchBoundary`) or at the edge of the image (`ImageEdge`) is dropped too, and one that the texture does not fix in every direction (`NotFixed`), as on a straight edge.
