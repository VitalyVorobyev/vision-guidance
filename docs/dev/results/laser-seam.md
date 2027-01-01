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
| `e5_cross_sensor_calib_watchdog` | 511 | — | 0.074 | 4.405 | 0.024 | `1.5° / 2.2 mm` laser fault detected against overhead stripe projection: median residual **`5.51 px`**, latches `Stopped` (`CrossSensorCalibrationFault`, `success=true`, `wall=340.96 ms`). Negative control on nominal cell: **`0.50 px`**. Stops later since 2027-01-01, see [below](#a-fault-arrives-with-its-result-2027-01-01-tier-b) |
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
    - A look-ahead of 27 to 40 mm failed in a different way, with 38° to 56°: the direction came from two neighbouring samples. Now it fails by its cross-track error only, see [below](#the-seam-direction-needs-a-baseline-2026-12-23-tier-b).
  - `e5_spatter_and_moving_seam` (largest 13.3°), mainly the motion of the seam. *Measured,* with spatter and ghost off and the panel not turning: 0.07° when it stands still, 9.0° at +5 mm/s, 6.9° with the opposite sign at −5 mm/s. *Expected from the code:* the direction is fitted to points that are fixed in the world. A seam that moves sideways at 5 mm/s under a tool that advances at 32 mm/s turns the fitted line by atan(5/32) = 8.9°. Spatter is a second cause: alone, on a still panel, it gives 3.6° and a cross-track RMS of 3.8 mm.
- `e5_laser_calib_mismatch` fails on purpose and now for one more reason: it turns steadily away from the seam, up to 77°, until it loses the stripe and stops at 2.97 s. The turn is gone since the direction has [a baseline](#the-seam-direction-needs-a-baseline-2026-12-23-tier-b).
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

A fault that the pitch check of the wrist stereo pair reports is checked in the same way ([contour.md](contour.md)). A part point that the true left eye sees is projected into the right eye with the true and with the assumed rig. What counts is the largest shift across the line on which the point moves with its depth, over the image pairs that led to the fault; the shift along that line looks like another height, and the check does not claim to see it. At 0.35 m the shift is 0.09 px for 0.01° of pitch, 0.45 px for 0.05°, 140 px for 15°, 2.6 px for 2° of roll, 0.07 px for 1° of vergence and 0.00 px for 10 mm of baseline. The limit is that of the check, 0.345 px. These numbers come from the simulated truth.

**Progress** was the distance between the tool and the start of the path. A tool that stood still 60 mm along the seam had 0.55 and passed. It is now the length of seam between the tool and the lowest position it has been at, counted from the start of the path at the earliest; 110 mm counts as 1. A lead at the outset does not count, and a tool that sets out ahead and first goes back is credited with what it then covers. Progress is relative to the panel: a panel that moves under a tool that stands still makes progress. The motion of every preset is bit-identical. One run per preset (release, preset seeds):

| Scenario | Before | Now |
|---|---:|---:|
| `e5_curved_surface_seam` | 0.4475 | 0.4481 |
| `e5_laser_calib_mismatch` | 0.244 | 0 |
| all other E5 presets | | equal to 7 decimals |

- `e5_laser_calib_mismatch` turns away from the seam (77° at the end), and the tool ends 27 mm **behind** the start. The distance counted that as progress. It fails on purpose, before and now.
- The curved seam is measured along its arc instead of along the chord.
- With the panel 50 mm further back (`panel_pose_offset_mm_deg` x = −50 instead of 50), `e5_overhead_guided_laser_lock` sets out ahead of the start and first goes back. It then follows 112 mm of the seam and has 1.0; counted from where it set out it had 0.73.

## The process point of the tool is scored (2026-12-23, tier B)

Until this date an E5 run scored the camera, moved back by the look-ahead. An error of the hand-eye calibration moves camera and tool apart, so it did not show. Now the process point of the tool is scored: the point on the declared camera axis at the desired stand-off, carried by the true tool pose through the **assumed** hand-eye calibration. The seam point nearest to it gives the errors, the tilt and the progress. No limit and no command changed. One run per preset (release, preset seeds), before / after:

| Scenario | Cross-track RMS (mm) | Stand-off RMS (mm) | Normal error RMS (deg) | Rotation RMS (deg) | Progress | Passes |
|---|---:|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 0.010 / 0.011 | 0.037 / 0.037 | 0.011 / 0.011 | 0.047 / 0.047 | 0.919 / 0.919 | yes / yes |
| `e5_curved_surface_seam` | 0.011 / 0.021 | 0.379 / 0.067 | 1.619 / **3.642** | 0.284 / 0.284 | 0.448 / 0.508 | yes / **no** |
| `e5_laser_calib_mismatch` | 3.507 / 3.180 | 17.993 / 17.996 | 0.203 / 0.203 | 47.974 / 47.974 | 0 / 0 | no / no |
| `e5_grazing_ray_guard` (never tracks) | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | yes / yes |
| `e5_lap_joint_laser` | 0.061 / 0.042 | 0.042 / 0.042 | 0.023 / 0.023 | 0.103 / 0.103 | 0.977 / 0.975 | yes / yes |
| `e5_fillet_corner_laser` | 0.023 / 0.013 | 0.015 / 0.015 | 0.006 / 0.006 | 0.010 / 0.010 | 0.978 / 0.978 | yes / yes |
| `e5_variable_gap_adaptive_speed` | 1.326 / 1.302 | 0.054 / 0.054 | 0.021 / 0.021 | 7.007 / 7.004 | 1 / 1 | no / no |
| `e5_blind_search_and_lock` | 0.675 / 0.695 | 0.089 / 0.089 | 0.066 / 0.066 | 2.480 / 2.480 | 1 / 1 | yes / yes |
| `e5_overhead_guided_laser_lock` | 0.381 / 0.114 | 0.031 / 0.032 | 0.111 / 0.111 | 0.277 / 0.277 | 0.864 / 0.864 | yes / yes |
| `e5_cross_sensor_calib_watchdog` | 0.074 / 0.061 | 4.405 / 4.405 | 0.024 / 0.024 | 0.003 / 0.003 | 0.022 / 0.023 | yes / yes |
| `e5_spatter_and_moving_seam` | 1.396 / **3.051** | 0.467 / 0.556 | 1.232 / 1.232 | 8.473 / 8.473 | 0.968 / 0.864 | no / no |

The angles are now compared with the seam frame at the process point in every preset. On a flat panel every point has the same normal, so the normal error changes only on the curved panel.

- **`e5_curved_surface_seam` fails its tilt limit, 3.64° of 3.5°.** It is a known defect of the seam follower, not of the score, and the limit stays. There are two causes:
  - **At the start the seam direction is not measured.** Until the points span 14 mm the tracker returns the camera's x axis as the direction and does not mark it (H75). The estimated normal stays at its first value until about 0.45 s, and the tool, whose process point is 18 mm behind the stripe, steers by these samples until 1.0 s. There the tilt is largest, 6.36°. 60 % of the squared tilt falls into the first 1.5 s.
  - **Later the tool turns too late.** The normal is estimated from the seam already passed, and there is no feedforward for it. This alone leaves 2.4 to 2.8° in the last second, inside the limit. The RMS is 3.03° from 1.5 s on and 2.71° from 2.0 s on.
  - **Correcting the start direction alone does not make the run pass.** A trial put the true direction from the simulator in place of the camera axis (one run, code not kept). The run leaves the seam and stops at 1.87 s. As long as the process point is behind the first sample, the controller steers by that sample, 18 mm ahead, where the normal differs by 3.7° (calculated). The tool turns at once, the stripe swings back along the seam, and the follower does not recover. Today's fallback hides this.
  - With 4.5 s instead of 3.5 s the same preset passes, with 3.41°, because the start then weighs less.
- **The old score hid more than half of the tilt.** It compared the axis with the normal at the camera's foot point. The two values differ by the factor (280 + 350) / 280 = 2.25, from the radius of the panel and the stand-off: 1.62° and 3.64°. The old stand-off error of 0.379 mm came from the same lag.
- **On the curved panel the process point moves more slowly than the camera.** The camera is commanded at 32 mm/s, 630 mm from the axis of the cylinder. A tool that turns with the panel therefore moves its process point at 32 · 280 / 630 = 14.2 mm/s, 7.1 mm in half a second, also without any lag. In the first second the tool does not turn, and the process point covers 31.0 mm, more than twice as much. In the next four half seconds, while the tool catches up, it covers 2.3, 3.5, 6.0 and 6.4 mm. While the tilt lags, the process point is ahead of the camera's foot point by up to 17.3 mm. At the end of the run this is 6.6 mm, or 0.06 of the progress of 0.508. Without it the run would still pass its progress limit of 0.40.
- **`e5_overhead_guided_laser_lock` looks better, 0.114 instead of 0.381 mm.** When it locks on, the tool is still tilted by 0.53°. The camera is then 2.33 mm beside the seam and the process point 0.85 mm, and both errors fade from there.
- **`e5_spatter_and_moving_seam` fails for one more reason.** Before, only the rotation exceeded its limit. Now the cross-track error does too, 3.05 mm of 1.65 mm. The tool is tilted by 1.23° RMS; over the 350 mm to the process point that is a shift of up to 7.5 mm (calculated), which the camera's own position does not show.

**A hand-eye error shows in the score.** Same presets, the true hand-eye transform moved sideways (one run each):

| Preset | Error | Cross-track RMS (mm) | Limit (mm) |
|---|---|---:|---:|
| `e5_tilted_plane_laser` | 1 mm | 0.941 | 0.60: fails |
| `e5_lap_joint_laser` | 1 mm | 0.994 | 0.75: fails |
| `e5_tilted_plane_laser` | +0.15 mm and 0.05° (declared 1σ) | 0.142 | 0.60 |
| `e5_tilted_plane_laser` | −0.15 mm and 0.05° (opposite sign) | 0.429 | 0.60 |

A shift and a rotation add or cancel at the process point, depending on their signs. The simulator takes the process point from the assumed calibration. **This is not the score of every torch:** a torch longer or shorter than the stand-off, or with a calibration error of its own on the flange, is not modelled, and a torch that is not on the camera axis is not represented (H98).

## The seam direction needs a baseline (2026-12-23, tier B)

The follower took the seam direction from the line through two neighbouring samples as soon as they were 0.01 mm apart. While the arm is at rest, such a pair is noise only, and at 1.6 mm per frame a noise of 0.05 mm turns the line by 2.5°. The direction now comes from a chord of at least 14 mm around the tool. That is the span of the tracker's own chord, so that both have a measured direction after the same travel; the number is not tuned. At a point noise of 0.07 mm (1 sigma, the largest on a clean image) the chord turns by 0.4° (1 sigma), and by 1.1° in the worst of 300. With spatter the point noise is 0.26 mm (from the independent review), which gives 1.5° (1 sigma).

Two places still use the direction that the tracker supplies: where there is less than 14 mm of seam, and within about 5 to 7 mm of the newest sample. Before the first sample the follower steers by the direction of that sample, which is invented (H75). That is why `e5_variable_gap_adaptive_speed` does not improve. One run per preset (release, preset seeds, `vg-cli regress`), before / after:

| Scenario | Cross-track RMS (mm) | Stand-off RMS (mm) | Normal error RMS (deg) | Rotation RMS (deg) | Passes |
|---|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 0.011 / 0.009 | 0.037 / 0.037 | 0.011 / 0.011 | 0.047 / 0.018 | yes / yes |
| `e5_curved_surface_seam` | 0.021 / 0.014 | 0.067 / 0.064 | 3.642 / 3.642 | 0.284 / 0.028 | no / no |
| `e5_laser_calib_mismatch` | 3.180 / 0.053 | 17.996 / 14.868 | 0.203 / 0.250 | 47.974 / 0.021 | no / no |
| `e5_lap_joint_laser` | 0.042 / 0.007 | 0.042 / 0.028 | 0.023 / 0.026 | 0.103 / 0.021 | yes / yes |
| `e5_fillet_corner_laser` | 0.013 / 0.008 | 0.015 / 0.014 | 0.006 / 0.006 | 0.010 / 0.009 | yes / yes |
| `e5_variable_gap_adaptive_speed` | 1.302 / 1.281 | 0.054 / 0.047 | 0.021 / 0.021 | 7.004 / 7.042 | no / no |
| `e5_blind_search_and_lock` | 0.695 / 0.695 | 0.089 / 0.089 | 0.066 / 0.066 | 2.480 / 2.475 | yes / yes |
| `e5_overhead_guided_laser_lock` | 0.114 / 0.113 | 0.032 / 0.032 | 0.111 / 0.111 | 0.277 / 0.237 | yes / yes |
| `e5_spatter_and_moving_seam` | 3.051 / 2.966 | 0.556 / 0.535 | 1.232 / 1.244 | 8.473 / 8.636 | no / no |

`e5_grazing_ray_guard` and `e5_cross_sensor_calib_watchdog` do not change. (Since 2026-12-27 the laser of `e5_grazing_ray_guard` is that of the cell `ur5e-grazing-laser` and no longer a flag of the scenario; its hashes stay. In the bench the same scenario fails, because the controller does not stop.)

- **`e5_laser_calib_mismatch` no longer turns away from the seam.** The turn of 48° RMS needed both the wrong laser plane and the short baseline. The wrong depth makes the tool climb, and while it climbs the stripe runs back along the seam, by 0.30 and 0.52 mm between the first frames; the old rule took its direction from such pairs. The run still fails its stand-off limit, on purpose: it settles at 16.0 mm, 14.9 mm RMS with the start, of 1.0 mm. Rotation RMS with other laser planes, before / after:

  | True laser plane | Runs | Rotation RMS (deg) |
  |---|---:|---:|
  | tilted by 1.5°, shifted by 2.2 mm (preset) | 4 seeds | 45.4 to 48.0 / 0.02 to 0.03 |
  | tilted by 1.5° only | 1 | 53.25 / 0.02 |
  | shifted by 2.2 mm only | 1 | 0.08 / 0.03 |
  | as assumed | 4 seeds | 0.08 to 0.10 / 0.01 to 0.02 |

  Image noise is not needed: without it the review found 47.67° before the change.
- **A long look-ahead no longer loses the seam, but the runs still fail.** The cross-track limit is 1.6 mm, the rotation limit 4.5°. `e5_variable_gap_adaptive_speed` with another `tool_lookahead_m` (`vg-cli run --config`, one run each):

  | Look-ahead (mm) | Rotation RMS before / after (deg) | Cross-track RMS before / after (mm) | Progress before / after | After: fails by |
  |---:|---:|---:|---:|---|
  | 9 | 5.12 / 5.14 | 0.59 / 0.61 | 1.00 / 1.00 | rotation |
  | 18 (preset) | 7.00 / 7.04 | 1.30 / 1.28 | 1.00 / 1.00 | rotation |
  | 27 | 52.57 / 2.40 | 20.07 / 2.14 | 0.11 / 1.00 | cross-track |
  | 34 | 41.04 / 2.77 | 4.38 / 3.16 | 0.00 / 0.99 | cross-track |
  | 40 | 38.72 / 3.43 | 8.11 / 4.03 | 0.00 / 0.96 | cross-track |

- **The three known defects stay.** They come from the invented direction at the start, from the motion of the seam and from the lag on the curved panel.
- **The direction of the tracker alone is not enough.** It belongs to the seam some millimetres behind the stripe. With it in place of the chord, the rotation in `e5_variable_gap_adaptive_speed` rises to 10.3° (one run, code not kept).

**Scenes: no run fails that passed before.** `scripts/seam_scenes.py` draws them from the presets: 30 of each kind, 300 in all, with the limits of the preset. Each runs in both cells, and so do the 11 presets, which makes 622 runs. The two cells see the same scenes and are not independent samples. A new seed gives a new scene (tilt of the panel, shape or motion of the seam, start of the search) and new image noise. The seeds are 70000 to 74029; the four radii share their seeds, and so do the three kinds with a moving or spattered seam. Before / after:

| Scene | Passes, UR5e | Passes, ABB | Rotation RMS, median (worst), UR5e (deg) | Cross-track RMS, median (worst), UR5e (mm) |
|---|---:|---:|---:|---:|
| Variable gap | 20 / 20 | 20 / 20 | 3.68 (8.11) / 3.49 (7.95) | 0.70 (1.38) / 0.64 (1.42) |
| Curved panel, radius 180 mm | 0 / 0 | 0 / 0 | 0.33 (0.58) / 0.04 (0.07) | 0.02 (0.03) / 0.01 (0.02) |
| Curved panel, radius 280 mm | 0 / 0 | 0 / 0 | 0.33 (0.53) / 0.04 (0.05) | 0.02 (0.03) / 0.01 (0.02) |
| Curved panel, radius 450 mm | 30 / 30 | 30 / 30 | 0.22 (0.41) / 0.03 (0.04) | 0.02 (0.02) / 0.01 (0.01) |
| Curved panel, radius 900 mm | 30 / 30 | 30 / 30 | 0.15 (0.23) / 0.02 (0.04) | 0.01 (0.02) / 0.01 (0.02) |
| Moving seam, spatter and ghost | 5 / 9 | 5 / 9 | 8.79 (30.82) / 7.80 (10.76) | 2.81 (21.72) / 2.44 (3.40) |
| Moving seam, clean image | 8 / 9 | 9 / 9 | 7.73 (10.82) / 7.67 (10.79) | 2.44 (3.40) / 2.45 (3.41) |
| Still seam, spatter and ghost | 25 / 30 | 25 / 30 | 0.60 (30.22) / 0.33 (1.56) | 0.32 (23.42) / 0.09 (0.25) |
| Flat panel up to 4 mm and 6° misplaced | 15 / 15 | 14 / 14 | 1.39 (2.93) / 1.38 (2.94) | 0.57 (1.85) / 0.57 (1.85) |
| Blind search | 24 / 24 | 25 / 25 | 1.66 (3.42) / 1.65 (3.42) | 0.34 (0.82) / 0.34 (0.82) |

- The curved panels with 180 and 280 mm fail by their tilt, which does not change: 5.89° and 3.64° in the median.
- The rotation RMS grows in 85 of the 622 runs: in 27 by more than 0.05° and in 6 by more than 0.2°. The three largest, 1.3°, 1.1° and 0.7°, are two scenes with a moving seam and spatter; their cross-track RMS falls from 4.4, 5.3 and 4.2 mm to 2.7, 2.7 and 2.2 mm. No cross-track, stand-off or tilt error grows by more than 0.06 mm or 0.06°.
- With the direction of the tracker in place of the chord, 7 of the 30 runs with the UR5e and a radius of 180 mm reach stand-off errors of 1.4 to 6.8 mm. Before, all are at 0.11 mm (code not kept).

## The fillet corner of a turned tool (2026-12-23, tier B)

The laser sheet is inclined by 35°. A point that lies a height *h* below the surface is lit *h* · tan 35° further along the camera's x axis, and with the tool turned against the seam a part of that lies across the seam. The fits dropped it. Off to the side, on images without noise (unit tests):

| Joint | Tool turned by 6° | by 15° | Now |
|---|---:|---:|---|
| Fillet corner of 100°, flanks of up to 60 mm | 3.2 mm | 7.0 mm | below 0.1 mm from the first frame |
| Lap joint, 4 mm | below 0.1 mm | below 0.1 mm (exact points) | not changed |
| V-groove, 3.5 mm deep | 0.28 mm | 0.59 mm | not changed |

- **The fillet corner is measured directly**, so its correction needs no direction of the seam.
- **On a lap joint at +15° the step folds the stripe back by one image row**, and one lit point hides the other: 0.43 mm to the side.
- **The groove is not corrected yet.** Its correction needs the direction of the seam. A trial took the direction from the tracker, whose history held the corrected points: point and direction fed each other. Up to 4.8 mm of depth, the deepest groove of the presets and scenes, the point got better. With a panel turned by 3°, the point error (RMS, UR5e) went from 0.112 to 0.126 mm at a depth of 10 mm, from 0.195 to 0.955 mm at 15 mm and from 0.327 to 4.297 mm at 20 mm. A scenario may ask for 30 mm. The correction needs a direction that does not depend on it (H75).

`scripts/seam_scenes.py`, 360 scenes and 11 presets in each cell, before / after. Only runs with a fillet change:

| | UR5e | ABB |
|---|---:|---:|
| Runs that pass, of 371 | 191 / 194 | 192 / 195 |
| Misplaced fillets that pass, of 30 (new scenes, seeds 76000 to 76029) | 4 / 7 | 4 / 7 |

| Misplaced fillet, UR5e, median (worst) | Before | After |
|---|---:|---:|
| Error of the measured point, first 14 mm, RMS (mm) | 2.419 (3.809) | 0.004 (0.005) |
| The same, later (mm) | 2.240 (2.858) | 0.005 (0.006) |
| Cross-track RMS (mm) | 2.09 (3.13) | 1.25 (2.35) |
| Rotation RMS (deg) | 3.56 (5.13) | 2.70 (3.94) |

- 76002, 76014 and 76029 pass now, in both cells. No run fails that passed before.
- The misplaced lap joint (new scenes, seeds 75000 to 75029) passes in 13 of 30 runs, before and after.
- **Most misplaced fillets still fail.** Their measured point is right now; the start of the run is not (H75).

## A measured start of the seam: not merged (2026-12-24, tier B)

The follower invents the direction of the seam for the first 14 mm. An attempt measured the direction from the first laser profiles before the tool follows the seam, and corrected the point of a V-groove for a turned tool. The limits of its last test were written down before it ran, once, on seeds that nobody had used (from 90000).

| Class | Runs | Pass, before / after | Lost runs (limit) | Result |
|---|---:|---:|---:|---|
| From the wrist, no spatter | 1140 | 378 / 768 | 0 (3) | met |
| From the wrist, spatter | 240 | 195 / 226 | 0 (1) | met |
| From the wrist, moving | 240 | 74 / 76 | 0 (4) | met |
| Search, also with a noisy image | 360 | 273 / 360 | 0 (2) | met |
| Overhead look | 240 | 119 / 193 | 8 (2) | **missed** |
| Overhead look, spatter | 60 | 34 / 51 | 2 (2) | met |
| Overhead look, noisy image | 60 | 42 / 54 | 3 (2) | **missed** |
| Presets | 22 | 14 / 18 | 0 (0) | met |

- A *lost* run passed before and fails after. All 13 start with an overhead look: nine stop because the direction is not known after 18 mm, four follow too short a way.
- In no class do fewer runs pass than before: 1,129 before and 1,746 after, of 2,362. The change was still not merged, because two limits were missed.
- The code and the full tables are in the tag `archive/seam-start-310`. What is left to solve is the start after an overhead look. A new attempt needs new seeds.

## The stripe extractor of vision-metrology 0.5 (2026-12-25, tier B)

Version 0.5 finds the stripe in another way. Both versions got the same images of the seam runs. *Right* is a stripe within 1 px of the true one, *wrong* is a stripe reported at another place than the true one, *false* is one in a row that has none. The table is from the runs with spatter: 13 runs, 156 images, 30,175 rows that hold a stripe and 7,265 that do not.

| Spatter, share of the rows (%) | 0.4.2 | 0.5.0, its defaults | 0.5.0 as set here |
|---|---:|---:|---:|
| Right | 94.15 | 81.93 | 97.62 |
| Wrong | 3.78 | 17.67 | 2.36 |
| Missed | 2.07 | 0.40 | 0.02 |
| False | 3.648 | 3.620 | 3.620 |

- **How it was measured:** the scripts and their limits are in [this comment](https://github.com/VitalyVorobyev/vision-guidance/pull/349#issuecomment-8091707654). The extractor works on the whole image without an expected position, so this is not the tracker in the loop. The rows of an image and the images of a run are not independent, and the numbers with spatter rest on 13 runs only.
- Without spatter every row is right in both versions, with the same error.
- **The defaults of 0.5 do not fit here.** They look for the stripe within 8 px of where it is expected. After a jump they follow a reflection beside it and do not come back. The seam scenes then pass in 155 of 371 runs instead of 194. The tracker therefore searches the whole window of 32 px.
- **The seam scenes pass in 194 of 371 runs, before and after,** and they are the same runs. With spatter and a part that stands still, the median cross-track RMS falls from 0.092 to 0.080 mm and the largest from 0.246 to 0.167 mm.
- **A very weak stripe is found less often.** With the contrast of the images scaled down to 8 % (about 17 grey levels), 95.6 % of the rows are right instead of 98.3 %, and 4.107 % are missed instead of 0.909 %. These are all 83 runs: 1,042 images, 205,863 rows that hold a stripe and 44,217 that do not. Fewer are wrong (0.29 % instead of 0.79 %) and fewer are false (0.17 % instead of 0.19 %). At 5 % both miss most rows: 10.3 % are right instead of 19.3 %. At 15 % of the contrast 0.5.0 is better in all of these. No scenario has such a weak stripe; the true one has about 208 grey levels. `min_score` 5 instead of 6 would find 99.2 % at 8 % of the contrast, and report more false stripes with spatter (3.675 %).
- **The preset `e5_spatter_and_moving_seam` still fails, a little less:** cross-track RMS 2.966 → 2.944 mm, rotation RMS 8.64 → 8.47° (limits 1.65 mm and 3.5°), mean NEES 0.548 → 0.490. The other E5 presets move by 0.001 mm and 0.001° at most.

### The settings on new scenes

`max_jump_px` 32 and `min_lead` 3 were chosen on the 371 runs above and confirmed on the same runs. This is the check on scenes that nobody had used. The rule was written down before the runs:

- **Scenes:** `scripts/seam_scenes.py` with base seed 50000, 20 of each of the 12 kinds, so N = 240. Both versions get the same scenes. The 11 presets run too and do not count. The test runs once.
- **Rule:** the settings hold if 0.5.0 does not pass significantly fewer scenes than 0.4.2: exact McNemar test on the scenes that pass with one version only, two-sided, 5 %.
- **What N can show:** significance needs at least 6 scenes that fail only after, which is 2.5 % of them.

```bash
python3 scripts/seam_scenes.py run before.json --base-seed 50000 --seeds 20 --bin <vg-cli of the last commit with 0.4.2>
python3 scripts/seam_scenes.py run after.json --base-seed 50000 --seeds 20
python3 scripts/seam_scenes.py compare before.json after.json
```

**The settings hold.** Both versions pass the same 128 of 240 scenes. No scene passes with one version only (exact McNemar p = 1; 95 % Wilson interval 0 to 1.6 %).

- Only the 40 scenes with spatter can show much. In 199 of the 200 others no error differs by more than 0.002 mm or 0.002°. For the 40 alone the interval is 0 to 8.8 %.
- With spatter and a part that stands still, the median cross-track RMS falls from 0.106 to 0.084 mm and the largest from 0.757 to 0.752 mm. With a moving part the median falls from 1.752 to 1.737 mm, and the largest rises from 4.143 to 4.156 mm.

## A fault arrives with its result (2027-01-01, tier B)

The simulator told the controller of a wrong calibration at the moment of the exposure. A program on a real robot knows of it only when both images are measured and the result has arrived. The laser runs now use `SeamPerceiver` and `SeamGuide` of `vg-runtime`, where the fault travels with the observation. So the robot moves for two control steps longer before it stops.

`e5_cross_sensor_calib_watchdog`, seed 511, one run each, `vg-cli run` in a release build on macOS:

| | Before | Now |
|---|---:|---:|
| Stop (s) | 0.10 | 0.12 |
| Place of the stop along the seam (mm) | 2.52 | 3.11 |
| Way of the tool from the fault until the arm stands (mm) | 0.64 | 1.66 |
| Cross-track RMS (mm) | 0.0611 | 0.0786 |
| Cross-track p95 (mm) | 0.0494 | 0.0689 |
| Stand-off RMS (mm) | 4.405 | 5.216 |
| Residual in the overhead image, median (px) | 5.51 | 5.50 |
| Mean NEES | 527.1 | 530.5 |
| Passes | yes | yes |

- The stand-off error grows because the wrong laser plane pulls the tool away from the surface until the stop.
- The fault is found in the images of 0.10 s in both versions. The stop now comes at 0.12 s, and the tool goes 1.2 mm in between. It needs another 0.4 mm to stand.
- The place along the seam is that of the last step, when the arm stands.
- `e5_grazing_ray_guard` has a new log hash and the same motion and errors. Only the reason of its holds and its stop is longer: it now says that the camera looks along the light sheet.
- The other nine E5 presets keep their hashes.
