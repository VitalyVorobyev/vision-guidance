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

## Amendment (2026-12-05, roadmap and docs clean-up)

The consequence "Reproducible builds on any machine" is overstated as written. The original text above is kept as history; the accurate statement is:

- The **upstream source revisions** of `etendue` and `vision-metrology` are pinned to immutable Git commits in `Cargo.toml`, so those two dependencies are reproducible.
- `Cargo.lock` is listed in `.gitignore` and is **not committed**. Every other dependency (crates.io, including `nalgebra 0.34.x` patch releases and all transitive crates) is resolved at build time, so two machines, or the same machine on two days, can build against different versions. Builds are therefore not reproducible in the strict sense, and "zero duplicated crates in the lockfile" cannot be verified from the repository.
- Bit-exact *simulation* reproducibility (same seed, same binary) is a separate property and is tested.

Committing `Cargo.lock` is an open roadmap item (`docs/ROADMAP.md`, engineering hygiene). It is not changed here because it alters CI resolution behaviour and deserves its own PR.
