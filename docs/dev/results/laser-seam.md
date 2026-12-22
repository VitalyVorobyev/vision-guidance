# Laser seam following (E5, G3)

Measured results, moved unchanged from `docs/dev/status.md` on 2026-12-22. Tiers are defined in [ADR 0008](../adr/0008-fidelity-vocabulary.md); the current state and the known limitations are in [`status.md`](../status.md).

## PR #9 & Phase 3 E5 Calibrated 3D Laser-Stripe Surface & Spatial Seam Following (tier B, synthetic image)

| Scenario | Seed | 3D Pos RMS (mm) | Cross-Track RMS (mm) | Standoff RMS (mm) | Normal Err RMS (deg) | Flips / Notes |
|---|---:|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 501 | **0.039** | 0.010 | 0.037 | **0.01** | `9/-10 deg` tilted V-groove plane, **0 normal flips** (`success=true`, `wall=182.43 ms`) |
| `e5_curved_surface_seam` | 502 | **0.379** | 0.011 | 0.379 | **1.62** | `R = 280 mm` cylindrical panel + `8 deg` roll, **0 normal flips** (`success=true`, `wall=197.46 ms`) |
| `e5_laser_calib_mismatch` | 503 | 18.332 | 3.507 | 17.993 | 0.203 (yaw) | Stand-off bias under `1.5 deg / 2.2 mm` laser-sheet mismatch. Fails the 1.0 mm `max_standoff_rms_mm` gate (`H20`: `success=false`, `standoff_rms_mm 17.993 > gate 1.000`, `wall=175.38 ms`) |
| `e5_grazing_ray_guard` | 504 | — | — | — | — | `rejected = 9650`. **The run never tracks:** no valid observation at any of the 250 steps, `Hold` from step 0, latched `Stopped` at 0.50 s (`success=true`, `wall=132.52 ms`; `127 ms` in the `vg-cli regress` baseline) |
| `e5_lap_joint_laser` | 506 | **0.074** | 0.061 | 0.042 | **0.02** | `3.2 mm` lap-step edge with demeaned outer-flank plateau slope fit, **0 normal flips** (`success=true`, `wall=187.93 ms`) |
| `e5_fillet_corner_laser` | 507 | **0.027** | 0.023 | 0.015 | **0.01** | `95 deg` T-fillet corner with two-line OLS hinge & bisector normal, **0 normal flips** (`success=true`, `wall=188.36 ms`) |
| `e5_variable_gap_adaptive_speed` | 508 | **1.327** | 1.326 | 0.054 | **0.02** | `2.0–4.8 mm` V-groove with trailing torch look-ahead & adaptive feed modulation, **0 normal flips** (`success=true`, `wall=237.71 ms`) |
| `e5_blind_search_and_lock` | 509 | — | 0.675 | 0.089 | 0.07 | Wrist-only raster search from `[0, 92 mm, 10°, 6°]` offset; `SeamLocked` at **`0.97 s`** (`coverage=95.9%`, `success=true`, `wall=294.48 ms`) |
| `e5_overhead_guided_laser_lock` | 510 | — | 0.381 | 0.031 | 0.11 | Shifted `[50, -78 mm, 8°]` seam outside wrist FOV; overhead PCA coarse approach → `SeamLocked` at **`1.12 s`** (`coverage=95.1%`, `success=true`, `wall=255.17 ms`) |
| `e5_cross_sensor_calib_watchdog` | 511 | — | 0.074 | 4.405 | 0.024 (yaw) | `1.5° / 2.2 mm` laser fault detected against overhead stripe projection: median residual **`5.24 px`**, latches `Stopped` (`CrossSensorCalibrationFault`, `success=true`, `wall=340.96 ms`). Negative control on nominal cell: **`0.39 px`** |
| `e5_spatter_and_moving_seam` | 512 | — | 1.396 | 0.467 | 1.232 (yaw) | `R = 320 mm` seam with moving conveyor disturbance, burst spatter (`887` blobs rejected) & ghost reflection (`success=true`, `wall=195.19 ms`; passes in `vg-cli regress`) |

Measured on 2026-12-06 via release `vg-cli run <scenario>` (at the time `vg-cli suite --strict` reported 14/14 passing; since 2026-12-08 every E5 preset is a case of `vg-cli regress`, where `e5_laser_calib_mismatch` is recorded as failing its gate by design) and `cargo test --release -p vg-eval --test e5_laser -- --nocapture` (0.85 s wall for all 6 integration tests).

## Seam covariance with the hand-eye rotation (H34, 2026-12-22, tier B)

The laser seam sigma used to leave out the hand-eye rotation, which moves the seam point by the camera distance times the angle. It is now part of `pos_sigma_mm`. Measured with `vg-cli regress` (release, same seeds, one run each). Only the uncertainty numbers move: tracking errors, progress and gates are bit-identical, because the controller does not weight by this sigma.

| Scenario | NEES before | NEES after | 95 % coverage before | after |
|---|---:|---:|---:|---:|
| `e5_tilted_plane_laser` | 0.0061 | 0.0021 | 100.0 % | 100.0 % |
| `e5_curved_surface_seam` | 0.0055 | 0.0019 | 100.0 % | 100.0 % |
| `e5_laser_calib_mismatch` | 1658.7115 | 575.1675 | 38.8 % | 49.0 % |
| `e5_lap_joint_laser` | 0.0079 | 0.0027 | 100.0 % | 100.0 % |
| `e5_fillet_corner_laser` | 0.0019 | 0.0006 | 100.0 % | 100.0 % |
| `e5_variable_gap_adaptive_speed` | 6.1926 | 2.1506 | 29.8 % | 65.5 % |
| `e5_blind_search_and_lock` | 0.4923 | 0.1688 | 99.0 % | 99.0 % |
| `e5_overhead_guided_laser_lock` | 0.1944 | 0.0669 | 97.7 % | 100.0 % |
| `e5_cross_sensor_calib_watchdog` | 1525.4172 | 527.0621 | 100.0 % | 100.0 % |
| `e5_spatter_and_moving_seam` | 1.3854 | 0.4808 | 72.2 % | 97.2 % |

An honest sigma has a NEES near 1. The change is right in what it models, but it does not make the laser covariance calibrated: runs that were already too cautious (NEES well below 1) are now more so, `e5_variable_gap_adaptive_speed` is still overconfident, and the two runs with an injected sheet error stay far outside, as they should, because the declared calibration uncertainty does not contain that error.
