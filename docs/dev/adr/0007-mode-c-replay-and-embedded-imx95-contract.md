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
  - `schema_version = 1`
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

- Real-world shop-floor recordings and physically based renders (`Blender` / `PBRT` / `Isaac`) plug directly into `vg-cli`, `vg-eval`, and the Web Studio (`vg-server --replay`) with zero code changes.
- Embedded ARM/NPU quantization or float rounding drift that would break subpixel accuracy or alter `Hold` / `Stopped` safety transitions fails `vg-cli diff-embedded` deterministically before hardware motion.
