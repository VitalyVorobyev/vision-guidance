# Laser seam following (E5, G3)

Measured results, moved unchanged from `docs/dev/status.md` on 2026-12-22. Tiers are defined in [ADR 0008](../adr/0008-fidelity-vocabulary.md); the current state and the known limitations are in [`status.md`](../status.md).

## PR #9 & Phase 3 E5 Calibrated 3D Laser-Stripe Surface & Spatial Seam Following (tier B, synthetic image)

| Scenario | Seed | 3D Pos RMS (mm) | Cross-Track RMS (mm) | Standoff RMS (mm) | Normal Err RMS (deg) | Flips / Notes |
|---|---:|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 501 | **0.039** | 0.010 | 0.037 | **0.01** | `9/-10 deg` tilted V-groove plane, **0 normal flips** (`success=true`, `wall=182.43 ms`) |
| `e5_curved_surface_seam` | 502 | **0.379** | 0.011 | 0.379 | **1.62** | `R = 280 mm` cylindrical panel + `8 deg` roll, **0 normal flips** (`success=true`, `wall=197.46 ms`) |
| `e5_laser_calib_mismatch` | 503 | 18.332 | 3.507 | 17.993 | 0.203 | Stand-off bias under `1.5 deg / 2.2 mm` laser-sheet mismatch. Fails the 1.0 mm `max_standoff_rms_mm` gate (`H20`: `success=false`, `standoff_rms_mm 17.993 > gate 1.000`, `wall=175.38 ms`) |
| `e5_grazing_ray_guard` | 504 | — | — | — | — | `rejected = 9650`. **The run never tracks:** no valid observation at any of the 250 steps, `Hold` from step 0, latched `Stopped` at 0.50 s (`success=true`, `wall=132.52 ms`; `127 ms` in the `vg-cli regress` baseline) |
| `e5_lap_joint_laser` | 506 | **0.074** | 0.061 | 0.042 | **0.02** | `4 mm` lap-step edge with demeaned outer-flank plateau slope fit, **0 normal flips** (`success=true`, `wall=187.93 ms`) |
| `e5_fillet_corner_laser` | 507 | **0.027** | 0.023 | 0.015 | **0.01** | `100 deg` T-fillet corner with two-line OLS hinge & bisector normal, **0 normal flips** (`success=true`, `wall=188.36 ms`) |
| `e5_variable_gap_adaptive_speed` | 508 | **1.327** | 1.326 | 0.054 | **0.02** | `2.0–4.8 mm` V-groove with trailing torch look-ahead & adaptive feed modulation, **0 normal flips** (`success=true` then; fails since the rotation about the normal is scored, see below; `wall=237.71 ms`) |
| `e5_blind_search_and_lock` | 509 | — | 0.675 | 0.089 | 0.07 | Wrist-only raster search from `[0, 92 mm, 10°, 6°]` offset; `SeamLocked` at **`0.97 s`** (`coverage=95.9%`, `success=true`, `wall=294.48 ms`) |
| `e5_overhead_guided_laser_lock` | 510 | — | 0.381 | 0.031 | 0.11 | Shifted `[50, -78 mm, 8°]` seam outside wrist FOV; overhead PCA coarse approach → `SeamLocked` at **`1.12 s`** (`coverage=95.1%`, `success=true`, `wall=255.17 ms`) |
| `e5_cross_sensor_calib_watchdog` | 511 | — | 0.074 | 4.405 | 0.024 | `1.5° / 2.2 mm` laser fault detected against overhead stripe projection: median residual **`5.51 px`**, latches `Stopped` (`CrossSensorCalibrationFault`, `success=true`, `wall=340.96 ms`). Negative control on nominal cell: **`0.50 px`** |
| `e5_spatter_and_moving_seam` | 512 | — | 1.396 | 0.467 | 1.232 | `R = 320 mm` seam with moving conveyor disturbance, burst spatter (`887` blobs rejected) & ghost reflection (`success=true` then; fails since the rotation about the normal is scored, see below; `wall=195.19 ms`) |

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

## Rotation about the normal (2026-12-22, tier B)

A laser run has two orientation errors: the angle between the tool axis and the surface normal, and the rotation of the tool about that normal, away from the seam direction. Until this date only the first one was scored, under the name "yaw". It is unchanged and is now `normal_rms_deg`; `yaw_rms_deg` is the rotation. Each preset's angle limit applies to both. One run per preset (release, preset seeds, `vg-cli regress`):

| Scenario | Normal error RMS (deg) | Rotation RMS (deg) | Limit (deg) |
|---|---:|---:|---:|
| `e5_tilted_plane_laser` | 0.011 | 0.047 | 2.5 |
| `e5_curved_surface_seam` | 1.619 | 0.284 | 3.5 |
| `e5_laser_calib_mismatch` | 0.203 | **47.97** | 6.0 |
| `e5_lap_joint_laser` | 0.023 | 0.103 | 2.5 |
| `e5_fillet_corner_laser` | 0.006 | 0.010 | 3.0 |
| `e5_variable_gap_adaptive_speed` | 0.021 | **7.007** | 4.5 |
| `e5_blind_search_and_lock` | 0.066 | 2.480 | 3.0 |
| `e5_overhead_guided_laser_lock` | 0.111 | 0.277 | 3.5 |
| `e5_cross_sensor_calib_watchdog` | 0.024 | 0.003 | none |
| `e5_spatter_and_moving_seam` | 1.232 | **8.473** | 3.5 |

- **Two presets fail that passed before**, and the limits stay. `crates/vg-eval/tests/regression_baseline.rs` lists them as known defects of the seam follower.
  - `e5_variable_gap_adaptive_speed` (largest rotation 16.6°), mainly a fault at the start: the first 14 mm of seam get the camera's x axis as their direction, and the tool, 18 mm behind the stripe, steers by those samples until about 1.1 s.
    - *Measured:* the tool keeps its heading exactly until then, while the seam turns by 16°. 93 % of the squared error falls before 2 s; after that the RMS is 2.6°. The turn starts at 0.44, 0.74 and 1.09 s for a look-ahead of 0, 9 and 18 mm, with a rotation RMS of 3.70°, 5.14° and 7.01°. That is roughly (14 mm + look-ahead) / speed. Orientation gains of 2, 8 and 12 1/s instead of 4 give 8.0°, 7.3° and 7.8°.
    - *Read in the code:* until the seam history spans 14 mm, the profile tracker (`laser3d.rs`) returns the camera's x axis and does not mark the direction as unknown.
    - *Not explained:* a look-ahead of 27 to 40 mm fails in a different way, with 38° to 56°.
  - `e5_spatter_and_moving_seam` (largest 13.3°), mainly the motion of the seam. *Measured,* with spatter and ghost off and the panel not turning: 0.07° when it stands still, 9.0° at +5 mm/s, 6.9° with the opposite sign at −5 mm/s. *Expected from the code:* the direction is fitted to points that are fixed in the world. A seam that moves sideways at 5 mm/s under a tool that advances at 32 mm/s turns the fitted line by atan(5/32) = 8.9°. Spatter is a second cause: alone, on a still panel, it gives 3.6° and a cross-track RMS of 3.8 mm.
- `e5_laser_calib_mismatch` fails on purpose and now for one more reason: it turns steadily away from the seam, up to 77°, until it loses the stripe and stops at 2.97 s.
- **Settling** needs both angles below 1°: `e5_blind_search_and_lock` 1.30 s before and 2.07 s now; `e5_variable_gap_adaptive_speed` 2.86 s before and never now.
- **3D position RMS** covers the steps it is divided by. A search that never locks reported 0 mm; the test case now gives 61.5 mm. No preset is affected.
- **Not from the scoring:** the residuals of `e5_cross_sensor_calib_watchdog` moved from 5.24 to 5.51 px, and from 0.39 to 0.50 px in the control, because the watchdog now accepts only a narrow bright section as the stripe.
- **Start pose:** the run starts from the drawing of the panel, not from its true pose. The presets move by round-off only (joint angles within 1.1e-14 rad).

## False alarms fail, progress is travel (2026-12-23, tier B)

**A fault the watchdog reports has to exist.** The gate asked only for a report. With the right calibration and a residual limit of 0.3 px, `e5_cross_sensor_calib_watchdog` stopped on noise and passed. When the watchdog reports a fault, the same disagreement in the overhead image is now computed without noise, from the true and the assumed calibration. If it does not exceed the scenario's limit, the report is a false alarm and the run fails, with or without the gate.

| Calibration error | Limit (px) | Without noise (px) | Verdict |
|---|---:|---:|---|
| preset, 1.5° and 2.2 mm | 3.0 | 5.80 | fault; the watchdog measured 5.50 px at that step |
| a twentieth of it | 0.4 | 0.28 | false alarm |
| none | 0.3 | 0.00 | false alarm |

Joint errors do not count as a calibration error.

The faults of the wrist stereo watchdog are checked with another measure, because its own, the epipolar residual, does not see every rig error: 5° of vergence give 0.07 px. A part point that the true left eye sees is projected into the right eye with the true and with the assumed rig, and the largest shift in the watchdog's window counts. At 0.35 m the shift is 47 px for 5° of vergence, 15 px for 10 mm of baseline, 140 px for 15° of pitch and 2.6 px for 2° of roll; the limit is 0.6 px. A fault counts as real if the rig is wrong by more than this limit, whatever raised it: with 0.1° of pitch, an alarm that only a covered eye causes counts as real. These numbers come from the simulated truth. The watchdog itself does not measure them: at 2.5° and 15° of pitch and at 5° of vergence it stops the run because one eye loses the edge, and its event reads 0.00 px ([#243](https://github.com/VitalyVorobyev/vision-guidance/issues/243)).

**Progress** was the distance between the tool and the start of the path. A tool that stood still 60 mm along the seam had 0.55 and passed. It is now the length of seam between the tool and the lowest position it has been at, counted from the start of the path at the earliest; 110 mm counts as 1. A lead at the outset does not count, and a tool that sets out ahead and first goes back is credited with what it then covers. Progress is relative to the panel: a panel that moves under a tool that stands still makes progress. The motion of every preset is bit-identical. One run per preset (release, preset seeds):

| Scenario | Before | Now |
|---|---:|---:|
| `e5_curved_surface_seam` | 0.4475 | 0.4481 |
| `e5_laser_calib_mismatch` | 0.244 | 0 |
| all other E5 presets | | equal to 7 decimals |

- `e5_laser_calib_mismatch` turns away from the seam (77° at the end), and the tool ends 27 mm **behind** the start. The distance counted that as progress. It fails on purpose, before and now.
- The curved seam is measured along its arc instead of along the chord.
- With the panel 50 mm further back (`panel_pose_offset_mm_deg` x = −50 instead of 50), `e5_overhead_guided_laser_lock` sets out ahead of the start and first goes back. It then follows 112 mm of the seam and has 1.0; counted from where it set out it had 0.73.
