# ADR 0007: Mode C Replay Datasets and Embedded i.MX95 Parity Contract

- **Status**: Accepted (PR #10, 2026-12-03)
- **Deciders**: `vision-guidance` core maintainers

## Context

Modes A and B evaluate control and perception strictly in closed-loop deterministic simulation. Before deploying to an industrial controller (specifically the NXP **i.MX95** edge compute platform combining ARM Cortex-A55 real-time control, ISP image capture, and **eIQ Neutron NPU** for optional semantic prior inference), we need:

1. A hardware-independent, self-contained **Mode C** (`PhysicallyRendered` / `ReplayedReal`) dataset ingestion contract so recorded camera PNG sequences (photorealistic offline renders or real-world captured streams) replay identically through `vg-perception` and `vg-control`.
2. An explicit, machine-verifiable **Desktop-to-Device Parity Contract** that validates numerical & discrete-state equivalence between desktop reference runs and i.MX95 edge runs.

## Decision

### 1. Mode C Dataset Manifest Schema (`ReplayDatasetManifest`)

Each Mode C dataset consists of a directory containing:
- Grayscale/RGB 8-bit PNG images referenced by relative `image_path`
- `manifest.json` deserializing into `vg_eval::ReplayDatasetManifest`:
  - `schema_version = 2`. The version is checked first, and a manifest of another version is refused with the version found and the one expected. Version 2 has the names of the cell file in `assumed_calibration` (`wrist_camera`, `external_camera`, `wrist_stereo`, `external_stereo`), and each of them is optional. Version 1 had `eye_in_hand`, `external`, `stereo_eih` and `stereo_ext`, and is not converted.
  - `fidelity`: `FidelityTier::PhysicallyRendered` or `FidelityTier::ReplayedReal`
  - `assumed_calibration`: `vg_core::CalibrationSet` (`AssumedCalibration` only; true calibration is never required for deployment execution)
  - `initial_prior_table_mm` + `closed`: initial contour prior in table coordinates (mm)
  - `frames`: ordered `ReplayFrameEntry` array carrying `frame_id`, `capture_time_s`, `arrival_time_s`, `assumed_world_se3_camera`, `q_at_capture`, and `optional_true_world_se3_object` (evaluated offline only when available)

CLI entry point:
```bash
vg-cli replay-dataset --manifest <path/to/manifest.json> --out replay_log.json
```

### 2. i.MX95 Runtime Split & Cross-Device Parity Verification

On the embedded **i.MX95** target:
- **eIQ Neutron NPU (optional)**: executes coarse semantic segmentation only (`PriorProposal` over local IPC/HTTP matching PR #8's schema); neural priors are never consumed directly as control setpoints.
- **ARM Cortex-A55 / Rust Core (`vg-perception` + `vg-control`)**: executes pure-Rust deterministic `EdgeTracker` subpixel extraction, calibrated ray-plane projection (`vg_core::bridge`), covariance propagation, Darboux EKF, and `SafetyMonitor`.

Before promoting any firmware/model build, the CI / HIL verification gate compares the emitted `ExperimentLog` against the desktop reference log via `vg_eval::compare_desktop_vs_device` (exposed via `vg-cli diff-embedded`):

- `max_obs_lat_diff_mm <= 0.05 mm`
- `max_sigma_diff_mm <= 0.05 mm`
- `max_twist_diff_mps <= 0.005 m/s`
- `status_mismatches == 0` and `mode_mismatches == 0` (`ObservationStatus` and `ControllerStatus` must match step-for-step)

## Consequences

- Real-world shop-floor recordings and physically based renders (`Blender` / `PBRT` / `Isaac`) plug directly into `vg-cli`, `vg-eval`, and the Web Studio (`vg-server --log`; corrected 2026-12-05, the text originally named a `--replay` flag that does not exist) with zero code changes.
- Embedded ARM/NPU quantization or float rounding drift that would break subpixel accuracy or alter `Hold` / `Stopped` safety transitions fails `vg-cli diff-embedded` deterministically before hardware motion.

## Amendment (2026-12-05, roadmap and docs clean-up)

The decision above stands as a description of two interfaces. Its wording claimed more than exists, so read it with these corrections. See [ADR 0008](0008-fidelity-vocabulary.md) for the vocabulary.

1. **"Mode C" is retired.** This ADR used "Mode C" for the PNG replay manifest, while the design document of that time (`docs/DESIGN.md`, since deleted) used it for physically based rendering. The replay manifest is an **ingestion format**: it can carry tier B (synthetic), tier C (physically rendered) or tier R (replayed real) images, and its `fidelity` field declares which. It is not a tier.
2. **No tier C or tier R data exists.** The only replay datasets produced so far are written by `vg_eval::write_synthetic_replay_dataset` from the tier B rasteriser. The PR #10 test originally tagged those frames `ReplayedReal`; it now tags them `SyntheticImage` and is named as an ingestion-path test. The path has never been run on a rendered or a real image, so "plug directly ... with zero code changes" is an expectation, not a result.
3. **Replay is open-loop for the robot.** `run_replay_dataset` computes and logs commands, but recorded frames cannot respond to them. It checks perception and controller outputs on fixed inputs; it is not closed-loop evidence.
4. **No device parity has been shown.** No i.MX95 (or any embedded) run has produced a log. The "parity passed" result reported for PR #10 compared a desktop log with a hand-perturbed copy of itself. That is a self-test of `compare_desktop_vs_device`, and is now named so in the test and in `docs/dev/status.md`. The NPU/Cortex-A55 runtime split in section 2 is a design intention; nothing has been built or measured on the device.
5. **What the comparison covers.** `compare_desktop_vs_device` compares, per aligned step: observed lateral error, lateral sigma, the three **linear** components of `tcp_twist_base`, `ObservationStatus` and `ControllerStatus`. It does **not** compare angular twist, joint velocity commands, yaw observations or timing, although the report field was documented as "linear/angular". The doc comments are corrected; the comparison itself is unchanged in this PR and extending it is an open roadmap item (track 5).
6. **Flag name.** The Studio preloads a saved log with `vg-server --log <path>`, not `--replay`.

## Amendment (2026-12-22)

Points "No tier C or tier R data exists" above predate the tier C work and are no longer true. Tier C data exists since 2026-12-07: `assets/datasets/{e4_tier_c_cycles, l3_occlusion_seq, l4_variant_tier_c, q9_stereo_tier_c}`, rendered offline with Blender Cycles and replayed in tests. No real (tier R) image has been processed at this date. Current state: [`status.md`](../status.md).

## Amendment (2026-12-24): the comparison is removed

Section 2 no longer applies. `compare_desktop_vs_device` and `vg-cli diff-embedded` are removed, because no device ever produced a log and the function was only tested on altered copies of a desktop log. Whoever runs the code on a device first should write the comparison then, with tolerances from measured differences. The replay manifest of section 1 stays. The datasets `l3_occlusion_seq` and `l4_variant_tier_c` named above are removed with their studies.
