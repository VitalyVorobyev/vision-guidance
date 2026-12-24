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

`e5_grazing_ray_guard` and `e5_cross_sensor_calib_watchdog` do not change.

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

## The start of a seam, and one estimate of its direction (2026-12-23, tier B)

**Limit of the whole start: after an overhead look at a leaning panel, a torch can hit the panel before the laser has seen the seam.** The point where a torch would work goes below the surface: in the runs that were made by up to 7.3 mm with a tilt of up to 5°, 21.9 mm up to 10° and 36.6 mm up to 15°. A torch that works 10 mm above the surface would touch in 45 of 180 runs on the UR5e and 44 on the ABB. 25 and 23 of these runs pass, because only the part after the lock is scored. This was the same before this change (H125, [#329](https://github.com/VitalyVorobyev/vision-guidance/issues/329)). The camera itself stays about 290 mm away or more (calculated). [Numbers and what to do](#the-height-after-an-overhead-look).

[ADR 0023](../adr/0023-one-profile-one-measurement.md) gives the rules. A profile no longer states a direction. The follower fits direction and normal once, to all samples, and says with a sigma when it knows them. Until then the stated travel direction only aims the tool. All values are measured with fixed development seeds.

**Presets**, one run each, UR5e cell, before / after:

| Scenario | Cross-track RMS (mm) | Stand-off RMS (mm) | Normal error RMS (deg) | Rotation RMS (deg) | Progress | Passes |
|---|---:|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 0.009 / 0.006 | 0.037 / 0.046 | 0.011 / 0.006 | 0.018 / 0.013 | 0.92 / 0.92 | yes / yes |
| `e5_curved_surface_seam` | 0.014 / 0.005 | 0.064 / 0.076 | 3.642 / 1.530 | 0.028 / 0.016 | 0.51 / 1.00 | **no / yes** |
| `e5_laser_calib_mismatch` | 0.053 / 0.042 | 14.868 / 13.292 | 0.250 / 0.000 | 0.021 / 0.000 | 0.91 / 0.16 | no / no |
| `e5_lap_joint_laser` | 0.007 / 0.098 | 0.028 / 0.027 | 0.026 / 0.015 | 0.021 / 0.089 | 0.97 / 0.98 | yes / yes |
| `e5_fillet_corner_laser` | 0.007 / 0.024 | 0.014 / 0.004 | 0.004 / 0.005 | 0.016 / 0.013 | 0.98 / 0.98 | yes / yes |
| `e5_variable_gap_adaptive_speed` | 1.281 / 0.386 | 0.047 / 0.045 | 0.021 / 0.015 | 7.042 / 1.718 | 1.00 / 1.00 | **no / yes** |
| `e5_blind_search_and_lock` | 0.695 / 0.398 | 0.089 / 0.122 | 0.066 / 0.037 | 2.475 / 0.170 | 1.00 / 1.00 | yes / yes |
| `e5_overhead_guided_laser_lock` | 0.113 / 0.174 | 0.032 / 0.042 | 0.111 / 0.098 | 0.237 / 0.065 | 0.86 / 0.61 | yes / yes |
| `e5_cross_sensor_calib_watchdog` | 0.061 / 0.187 | 4.405 / 3.833 | 0.024 / 0.070 | 0.003 / 0.010 | 0.02 / 0.02 | yes / yes |
| `e5_spatter_and_moving_seam` | 2.966 / 2.495 | 0.535 / 0.401 | 1.244 / 1.296 | 8.636 / 7.970 | 0.87 / 0.89 | no / no |

`e5_grazing_ray_guard` does not change.

- **`e5_overhead_guided_laser_lock` gets less far**, 0.61 instead of 0.86 (limit 0.40). It locks 37 mm before the start of the seam instead of 15 mm, because the advance ends when the direction is known, so more of the run time goes into the part before the start. The progress of a run is the place that the tool reaches, so it counts the advance.
- **Three presets get worse across the seam, by up to 0.17 mm.** Two stay far inside their limits; the watchdog has no limit across the seam. The condition set beforehand was at most 0.1 mm. It is missed for two of them, the watchdog and the overhead lock. The architect accepted this on 2026-12-24, against more than 300 runs per cell that pass now and failed before.

  | Preset | Before / after, UR5e (mm) | Before / after, ABB (mm) | Limit (mm) | Cause |
  |---|---:|---:|---:|---|
  | `e5_cross_sensor_calib_watchdog` | 0.061 / 0.187 | 0.086 / 0.148 | none | Measured: the tool is 0.004 mm beside the seam when it stops and 0.198 mm while the joints brake, one of them within 10 ms and another in 50 ms (UR5e). A stop is not delayed for a better path. |
  | `e5_overhead_guided_laser_lock` | 0.113 / 0.174 | 0.100 / 0.274 | 0.90 | Measured: the score begins at the lock, while the tool still comes to the seam, and there it is 1.58 mm beside instead of 0.89 mm (ABB); 99 % of the squared error lies in the first 0.5 s. Probable: before, the tool advanced meanwhile in a wrong direction that happened to lead towards the seam. |
  | `e5_lap_joint_laser` | 0.007 / 0.098 | 0.026 / 0.098 | 0.75 | Measured: the step is one image row high in the profile, so its measured place moves by up to 0.05 mm while the tool moves over the rows. Before, this preset happened to stay on one row. |

- **`e5_spatter_and_moving_seam` still fails, with less error than before the change.** The check of the flanks costs a part of the gain: without it the values were 2.328 mm and 7.352°. It refuses 7 of the 72 profiles, because spatter covers the groove. The tool holds in 37 of the 360 steps, and the seam moves on meanwhile. Of the refused points one was 1.6 mm off, five by 0.04 to 0.59 mm, which is usual for a moving seam, and one has no error in the log.
- **`e5_laser_calib_mismatch` stops after 0.7 s**: direction of the seam not known after 18 mm. This is not a check of the calibration. With 0.85 of its error, or with all of it and the opposite sign, the run goes on (chapter 7 of the book).

**Scenes.** `scripts/seam_scenes.py`, 30 of each kind and 11 presets in each cell, development seeds 70000 to 85029, before / after. Of 1181 runs per cell 555 passed on the UR5e and 539 on the ABB, now 865 and 868. The passes are those of the final program. The errors in the table and the tables of lost runs and of changes below are from the state before the last rule, that a flank has to reach the edge of the groove. That rule changed the passes of two rows, by at most one run per cell.

| Scene | Passes of 30, UR5e | Passes of 30, ABB | Cross-track RMS, median (worst), UR5e (mm) | Rotation RMS, median (worst), UR5e (deg) |
|---|---:|---:|---:|---:|
| Variable gap | 20 / 30 | 20 / 30 | 0.64 (1.42) / 0.14 (0.46) | 3.49 (7.95) / 1.01 (2.11) |
| Curved panel, radius 180 mm | 0 / 30 | 0 / 30 | 0.01 (0.02) / 0.01 (0.01) | 0.04 (0.06) / 0.02 (0.03) |
| Curved panel, radius 280 mm | 0 / 30 | 0 / 30 | 0.01 (0.01) / 0.00 (0.02) | 0.04 (0.05) / 0.02 (0.04) |
| Curved panel, radius 450 mm | 30 / 30 | 30 / 30 | 0.01 (0.01) / 0.00 (0.01) | 0.03 (0.04) / 0.02 (0.05) |
| Curved panel, radius 900 mm | 30 / 30 | 30 / 30 | 0.01 (0.01) / 0.00 (0.01) | 0.02 (0.04) / 0.01 (0.02) |
| Moving seam, spatter and ghost | 9 / 8 | 9 / 8 | 2.44 (3.40) / 2.51 (9.34) | 7.80 (10.76) / 7.38 (10.68) |
| Moving seam, clean image | 9 / 9 | 9 / 9 | 2.45 (3.41) / 2.25 (3.27) | 7.67 (10.79) / 7.79 (10.68) |
| Still seam, spatter and ghost | 30 / 30 | 30 / 30 | 0.09 (0.25) / 0.01 (0.11) | 0.33 (1.56) / 0.03 (0.12) |
| Flat panel, misplaced | 15 / 16 | 14 / 16 | 0.57 (1.85) / 0.58 (1.82) | 1.38 (2.94) / 1.14 (2.40) |
| Lap joint, misplaced | 13 / 16 | 13 / 16 | 0.96 (2.48) / 0.45 (1.94) | 1.79 (4.11) / 1.68 (3.13) |
| Fillet corner, misplaced | 7 / 16 | 7 / 16 | 1.25 (2.35) / 0.78 (1.70) | 2.70 (3.94) / 2.16 (2.74) |
| Blind search | 24 / 30 | 26 / 30 | 0.34 (0.82) / 0.36 (0.54) | 1.65 (3.42) / 0.45 (1.25) |
| Groove 3.5 mm deep, turned by 3° | 19 / 30 | 17 / 30 | 0.59 (0.66) / 0.59 (0.60) | 1.44 (1.46) / 1.20 (1.23) |
| Groove 8 mm deep, turned by 3° | 21 / 30 | 24 / 30 | 0.58 (0.65) / 0.58 (0.58) | 1.46 (1.48) / 1.20 (1.22) |
| Groove 15 mm deep, turned by 3° | 2 / 30 | 5 / 30 | 0.61 (0.65) / 0.56 (0.57) | 1.59 (1.60) / 1.20 (1.22) |
| Groove 20 mm deep, turned by 3° | 0 / 30 | 0 / 30 | 0.67 (0.69) / 0.55 (0.57) | 1.76 (1.79) / 1.21 (1.22) |
| Groove 30 mm deep, turned by 3° | 0 / 30 | 0 / 30 | 1.00 (1.03) / 0.55 (0.55) | 2.47 (2.53) / 1.22 (1.24) |
| Groove of these five depths, turned by 6°, each | 0 / 0 | 0 / 0 | 1.19 to 2.02 / 1.11 to 1.19 (medians) | 2.94 to 4.96 / 2.30 to 2.31 (medians) |
| Moving groove, 8 mm deep | 13 / 14 | 13 / 14 | 1.07 (3.00) / 0.85 (2.41) | 3.80 (12.57) / 3.65 (11.08) |
| Moving groove, 12 mm deep | 12 / 14 | 12 / 14 | 0.95 (2.71) / 0.65 (1.86) | 3.97 (13.35) / 3.69 (11.02) |
| Search, tilt up to 15°, 3.5 mm deep | 30 / 30 | 30 / 30 | 0.71 (0.72) / 0.41 (0.43) | 2.48 (2.48) / 0.17 (0.21) |
| Search, tilt up to 15°, 8 mm deep | 28 / 30 | 28 / 30 | 0.74 (0.90) / 0.41 (0.43) | 2.51 (2.51) / 0.18 (0.25) |
| Search, tilt up to 15°, 12 mm deep | 0 / 30 | 0 / 30 | 0.98 (1.25) / 0.41 (0.43) | 2.57 (2.61) / 0.23 (0.25) |
| Search, tilt up to 15°, 16 mm deep | 27 / 30 | 12 / 30 | 0.30 (0.92) / 0.33 (0.43) | 0.20 (3.12) / 0.23 (0.25) |
| Overhead look, tilt up to 15°, 3.5 mm deep | 16 / 22 | 15 / 21 | 0.67 (6.17) / 0.44 (37.50) | 1.06 (2.46) / 0.36 (2.48) |
| Overhead look, tilt up to 15°, 8 mm deep | 14 / 21 | 12 / 22 | 0.67 (4.84) / 0.44 (37.94) | 0.94 (2.51) / 0.33 (2.40) |
| Overhead look, tilt up to 15°, 12 mm deep | 10 / 23 | 11 / 23 | 0.74 (4.18) / 0.43 (34.18) | 0.87 (2.61) / 0.23 (3.62) |
| Overhead look, tilt up to 15°, 16 mm deep | 12 / 23 | 8 / 22 | 0.70 (3.49) / 0.39 (20.84) | 0.44 (3.28) / 0.23 (3.69) |
| Groove up to 25 mm deep, slightly misplaced, spatter | 27 / 27 | 27 / 27 | 0.30 (0.85) / 0.20 (0.75) | 0.93 (2.03) / 0.63 (1.25) |
| Lap joint, slightly misplaced, spatter | 12 / 26 | 12 / 26 | 0.69 (11.79) / 0.36 (0.96) | 1.29 (31.01) / 0.96 (1.87) |
| Fillet corner, slightly misplaced, spatter | 24 / 30 | 24 / 30 | 0.51 (1.21) / 0.35 (0.80) | 0.89 (1.94) / 0.77 (1.70) |
| Overhead look, spatter | 15 / 25 | 15 / 27 | 0.83 (29.79) / 0.38 (4.87) | 2.32 (78.69) / 0.48 (4.01) |
| Feed of 4 to 12 mm/s | 30 / 30 | 30 / 30 | 0.01 (0.01) / 0.01 (0.03) | 0.02 (0.04) / 0.01 (0.02) |
| Search, image noise 5 to 30 grey levels | 28 / 30 | 28 / 30 | 0.71 (0.90) / 0.41 (0.46) | 2.48 (2.78) / 0.23 (0.55) |
| Overhead look, image noise 5 to 30 grey levels | 21 / 26 | 21 / 28 | 0.76 (2.77) / 0.47 (19.41) | 1.81 (2.61) / 0.34 (2.61) |

The largest values belong to runs that stop while the tool is still far from the seam.

**Runs that passed before and fail now.** All development scenes together, these and 1,530 runs of an independent test on other seeds (120000 to 123600), both cells, 3,892 runs. 17 runs are lost, from 12 scenes. A run lost by a stop is counted apart from one that goes on and misses another limit (a larger error, or too short a way):

| Class | Runs | Pass, before / after | Lost by a stop | Lost by another limit | Upper end of the 95 % interval, stop / other / both |
|---|---:|---:|---:|---:|---:|
| From the wrist, no spatter | 1380 | 535 / 916 | 0 | 0 | 0.3 / 0.3 / 0.3 % |
| From the wrist, spatter | 450 | 278 / 436 | 0 | 0 | 0.8 / 0.8 / 0.8 % |
| From the wrist, moving | 500 | 186 / 202 | 0 | 4 | 0.7 / 2.0 / 2.0 % |
| Search | 500 | 348 / 500 | 0 | 0 | 0.7 / 0.7 / 0.7 % |
| Overhead look | 450 | 175 / 320 | 1 | 0 | 1.2 / 0.8 / 1.2 % |
| Overhead look, spatter | 290 | 149 / 250 | 5 | 1 | 4.0 / 1.9 / 4.4 % |
| Overhead look, noisy image | 100 | 63 / 91 | 0 | 0 | 3.6 / 3.6 / 3.6 % |
| Overhead look, stripe lost for up to 0.42 s | 40 | 23 / 27 | 0 | 5 | 8.8 / 26.8 / 26.8 % |
| Overhead look or search, moving | 160 | 62 / 100 | 0 | 1 | 2.3 / 3.4 / 3.4 % |
| Presets | 22 | 14 / 18 | 0 | 0 | the same runs every time |

- **After short losses of the stripe one of eight overhead looks is lost**: 5 of 40, two by a larger error and three because the way is too short (0.36, limit 0.40).
- **Overhead look with spatter:** 6 of 290. Five stop because the direction is not known after 18 mm, one gets too short a way.
- **Overhead look, 79011 (UR5e):** stops after 0.44 s, too few points along the seam. The tool comes from 90 mm beside the seam, and its way there has a part along the stated direction that uses up the 18 mm.
- **Moving seams:** the five lost runs miss a limit by at most 6 %, for example 3.59° or 3.52° of rotation with a limit of 3.5°. Moving seams are the next step. A moving panel of another test (seed 913500) is lost too: 0.83 mm across the seam, limit 0.75 mm; at rest it passes with 0.10 mm.
- **Noise of 45 grey levels**, after a search or an overhead look, UR5e: 5 of 20 runs pass, before 14; see the noise below.
- In both sets 10 of the 290 overhead runs with spatter end with that stop, runs that failed before included.

**Conditions for the last test**, written before it. It runs once, on seeds that nobody has used (base 90000), 30 scenes of each kind in both cells, before and after. Nothing is changed on those scenes afterwards.

1. In each class not more runs are lost than the upper end above allows:

   | Class | Runs | Lost by a stop, at most | Lost by another limit, at most | Both, at most | False alarm |
   |---|---:|---:|---:|---:|---:|
   | From the wrist, no spatter | 1140 | 3 | 3 | 3 | below 1 % |
   | From the wrist, spatter | 240 | 1 | 1 | 1 | 3 % |
   | From the wrist, moving | 240 | 1 | 4 | 4 | 7 % |
   | Search, also with a noisy image | 360 | 2 | 2 | 2 | 1 % |
   | Overhead look | 240 | 2 | 1 | 2 | 5 % |
   | Overhead look, spatter | 60 | 2 | 1 | 2 | 15 % |
   | Overhead look, noisy image | 60 | 2 | 2 | 2 | below 1 % |
   | Presets | 22 | 0 | 0 | 0 | none |

   The last column is the probability that the condition for both is missed although the rate is that of the development scenes. It treats all runs as independent.
2. In no class at rest do fewer runs pass than before.

Short losses of the stripe and moving scenes with a search or an overhead look are not in the last test.

**The last test: not passed.** Run once on 24 December 2026, 4,724 runs. Two of the eight classes lost more runs than allowed, so this change was not merged.

| Class | Runs | Pass, before / after | Lost by a stop (limit) | Lost by another limit (limit) | Both (limit) | Result |
|---|---:|---:|---:|---:|---:|---|
| From the wrist, no spatter | 1140 | 378 / 768 | 0 (3) | 0 (3) | 0 (3) | met |
| From the wrist, spatter | 240 | 195 / 226 | 0 (1) | 0 (1) | 0 (1) | met |
| From the wrist, moving | 240 | 74 / 76 | 0 (1) | 0 (4) | 0 (4) | met |
| Search, also with a noisy image | 360 | 273 / 360 | 0 (2) | 0 (2) | 0 (2) | met |
| Overhead look | 240 | 119 / 193 | 5 (2) | 3 (1) | 8 (2) | **missed** |
| Overhead look, spatter | 60 | 34 / 51 | 1 (2) | 1 (1) | 2 (2) | met |
| Overhead look, noisy image | 60 | 42 / 54 | 3 (2) | 0 (2) | 3 (2) | **missed** |
| Presets | 22 | 14 / 18 | 0 (0) | 0 (0) | 0 (0) | met |

- In no class do fewer runs pass than before; together 1,129 before and 1,746 after.
- All 13 lost runs start with an overhead look. Nine stop because the direction of the seam is not known after 18 mm, and four get too short a way (0.27 to 0.36, limit 0.40).
- The development scenes had 1 lost run in 240 of the overhead look, so they understated the rate.
- The seeds from 90000 are used now. A new attempt needs others.

- **Counting only the commanded advance instead of the way of the tool is not better.** It saves 6 of 120 overhead runs in a clean image and loses 6 of 30 with spatter (tried once with a simple version, UR5e).
- **Runs that pass before and after got worse in places**, inside their limits. The largest differences are in the overhead look at a groove 16 mm deep: cross-track 0.57 mm, tilt 0.63° (at 3.5 mm), stand-off 0.35 mm (at 8 mm, ABB), rotation 0.40° (with spatter). In the search they are 0.41 mm across the seam and 0.25 mm in stand-off. A deep groove is measured later now, because the profile first has to show both of its edges. Most runs got better; the change of the RMS error from before to after, median (95 % of the runs are below):

  | Runs that pass before and after | UR5e / ABB | Cross-track (mm), UR5e | ABB | Stand-off (mm), UR5e | ABB | Tilt (deg), UR5e | ABB | Rotation (deg), UR5e | ABB |
  |---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
  | All | 553 / 538 | −0.06 (+0.14) | −0.07 (+0.08) | 0.00 (+0.06) | 0.00 (+0.07) | −0.03 (+0.06) | −0.03 (+0.08) | −0.25 (+0.04) | −0.26 (+0.03) |
  | Presets | 7 / 7 | +0.02 (+0.13) | 0.00 (+0.17) | 0.00 (+0.03) | 0.00 (+0.04) | 0.00 (+0.05) | −0.01 (+0.02) | 0.00 (+0.07) | 0.00 (+0.04) |
  | Variable gap | 20 / 20 | −0.40 (−0.17) | −0.41 (−0.17) | +0.01 (+0.02) | 0.00 (+0.02) | +0.01 (+0.06) | +0.01 (+0.07) | −1.85 (−0.32) | −1.86 (−0.32) |
  | Curved panel | 60 / 60 | 0.00 (0.00) | −0.02 (−0.01) | −0.01 (0.00) | −0.01 (0.00) | −0.88 (−0.53) | −0.88 (−0.53) | −0.01 (0.00) | −0.01 (0.00) |
  | Moving seam | 43 / 43 | −0.09 (−0.02) | −0.09 (−0.02) | 0.00 (+0.02) | 0.00 (+0.02) | +0.02 (+0.06) | +0.02 (+0.06) | −0.05 (+0.07) | −0.06 (+0.08) |
  | Misplaced panel, lap joint, fillet | 35 / 34 | −0.01 (+0.04) | −0.03 (+0.03) | 0.00 (+0.02) | −0.01 (+0.03) | 0.00 (+0.07) | 0.00 (+0.07) | −0.04 (+0.01) | −0.04 (+0.01) |
  | Turned groove | 42 / 46 | 0.00 (+0.02) | 0.00 (+0.02) | +0.01 (+0.02) | 0.00 (+0.03) | −0.02 (+0.08) | −0.03 (+0.08) | −0.26 (−0.23) | −0.26 (−0.24) |
  | Wrist only, spatter | 93 / 93 | −0.07 (+0.02) | −0.07 (+0.02) | 0.00 (+0.06) | 0.00 (+0.06) | −0.05 (+0.01) | −0.05 (+0.01) | −0.20 (0.00) | −0.20 (0.00) |
  | Slow feed | 30 / 30 | 0.00 (+0.02) | 0.00 (+0.02) | +0.02 (+0.04) | +0.02 (+0.04) | +0.02 (+0.03) | +0.02 (+0.03) | −0.01 (0.00) | −0.01 (0.00) |
  | Search | 109 / 96 | −0.29 (+0.29) | −0.28 (+0.20) | +0.01 (+0.07) | +0.04 (+0.11) | −0.03 (+0.03) | −0.02 (+0.04) | −2.27 (+0.15) | −2.24 (+0.16) |
  | Search, noisy image | 28 / 28 | −0.31 (−0.26) | −0.29 (−0.25) | +0.05 (+0.20) | +0.04 (+0.20) | −0.01 (+0.02) | −0.01 (+0.02) | −2.28 (−2.03) | −2.25 (−1.99) |
  | Overhead look | 51 / 46 | −0.16 (+0.50) | −0.25 (+0.16) | −0.13 (+0.09) | −0.08 (+0.15) | −0.20 (+0.38) | −0.17 (+0.32) | −1.04 (+0.09) | −1.27 (+0.07) |
  | Overhead look, spatter | 14 / 14 | −0.17 (+0.13) | +0.01 (+0.15) | −0.03 (+0.11) | +0.01 (+0.16) | −0.29 (+0.22) | +0.02 (+0.21) | −1.79 (+0.40) | −0.78 (+0.22) |
  | Overhead look, noisy image | 21 / 21 | −0.24 (−0.08) | −0.22 (−0.11) | −0.07 (+0.01) | −0.05 (+0.02) | −0.63 (+0.17) | −0.65 (+0.34) | −1.52 (−1.20) | −1.59 (−0.94) |
- **The tilt on curved panels** falls from 5.88° to 2.50° in the median at a radius of 180 mm and from 3.64° to 1.53° at 280 mm.
- **Grooves turned by 6° miss only the cross-track limit of 0.60 mm.** The reason is the distance and not the angle: the turn is about the table's origin, so the seam starts 5.6 mm beside the tool, and the way to it counts. In the flat preset with this turn the error over the run is 1.17 mm and from 0.5 s on 0.10 mm. At 3° the seam starts 2.8 mm beside, and the grooves pass just inside the limit.

**A groove that the laser line shows only in part** gave a point up to 2.5 mm off. Now it gives none. Refused profiles after the first one with a point, before / after:

| Runs | Refused profiles |
|---|---:|
| 8 presets at rest and moving | 0 / 0 |
| 200 runs of search and overhead look, 3.5 to 16 mm deep, both cells | 0 / 0 |
| 40 overhead runs with a tilt up to 15° | 0 / 0 |
| 90 runs with 2 to 25 grey levels of noise | 0 / 0 |
| 30 lap joints with spatter | 18 / 0 of 2040 |

**A plate beside a groove** moved the point to the side without a sign: the line over the groove ran from the surface on one side to the plate on the other. Now the two surfaces have to be at the same height, to 0.8 mm or two sigma of the step. Synthetic profiles of grooves 3.5 to 12 mm deep with a plate 1 to 10 mm higher or 1 to 3 mm lower, 0 to 15 mm beside the edge, both sides, tool turned by 0° and 4°, 1,920 per row, before / after:

| Noise of the image | No point | More than 0.6 mm off | More than 1 mm off | Largest error (mm) |
|---:|---:|---:|---:|---:|
| none | 0 / 514 | 1608 / 0 | 1284 / 0 | 5.66 / 0.53 |
| 25 grey levels | 0 / 452 | 1655 / 28 | 1260 / 12 | 5.70 / 1.20 |

- The 28 points have a plate of at most 2 mm, whose step is hidden in the noise. Nine of them are worse than before, by 0.11 to 0.26 mm.
- Two plates to be welded that are more than 0.8 mm out of line give no point either.
- **Two raised plates of about the same height, one on each side of the groove**, as clamping strips are, were the worst case: the line ran over the plates, and the point was as wrong in height as they are high and up to 3.5 mm to the side, without a sign. Now the line of each flank has to reach the surface within 2.5 mm of the edge of the groove. Synthetic profiles with random plates, seeds not used before, 400 per row, without / with that rule:

  | Two plates | Noise of the image | Points | More than 1 mm wrong | More than 1 mm to the side |
  |---|---:|---:|---:|---:|
  | same height | none | 288 / 113 | 184 / 18 | 84 / 0 |
  | same height | 25 grey levels | 291 / 113 | 185 / 16 | 88 / 0 |
  | different heights | none | | 12 / 2 | |
  | different heights | 25 grey levels | | 13 / 2 | |

- **What is left of it:** where the strip between groove and plate is about as wide as the plate is high, the line of the flank meets the edge of the plate. The point is then as wrong in height as the plate is high.
- A stricter limit than 2.5 mm refuses grooves with a dip from spatter in them.

**A notch between pieces of spatter** counted as the groove. Now a groove needs two straight flanks that meet at its deepest place. 460 runs on flat panels at rest with spatter, start from the wrist, a search and an overhead look; the old rule was applied to the same profiles afterwards:

| | Before | After |
|---|---:|---:|
| Profiles with a point | 37,984 | 35,913 of 39,660 |
| Points outside the groove | 224 | 0 |
| Points more than 1 mm off across the seam | 1,402 | 438 |

The price is fewer points in spatter. A groove with a flat or a round bottom gives no point, and neither does one with fewer than four points on a flank: with the UR5e camera that is a groove narrower than about 6.5 mm (calculated).

**A panel that is curved across the seam** has no straight surface beside the groove. Synthetic profiles gave no point at a radius of up to 280 mm and in half of the cases at 500 mm; from 1200 mm on all gave one. Before, there was a point, up to 6.8 mm off.

**Spatter beside a lap joint** made the step in the profile too high or too low. The points of the two sheets were averaged, and one blob moved the line. A step of 4 mm, 68 profiles per run, number of profiles more than 0.3 mm off, and stand-off RMS:

| Seed | Before | After |
|---|---:|---:|
| 913401 | 28, 0.347 mm | 0, 0.060 mm |
| 913402 | 20, 0.549 mm | 0, 0.028 mm |
| 913403 | 28, 0.689 mm | 0, 0.040 mm |

**The point of a deep, turned groove** (RMS error, median of 30 runs, UR5e, before / after). It does not grow along the seam any more:

| Depth (mm) | Turned by 3° (mm) | Turned by 6° (mm) | Mean NEES of a run, 6° |
|---:|---:|---:|---:|
| 3.5 | 0.059 / 0.013 | 0.117 / 0.013 | 0.049 / 0.004 |
| 8 | 0.140 / 0.012 | 0.282 / 0.012 | 0.278 / 0.002 |
| 15 | 0.286 / 0.013 | 0.572 / 0.014 | 1.139 / 0.001 |
| 20 | 0.424 / 0.018 | 0.855 / 0.018 | 2.536 / 0.000 |
| 30 | 0.890 / 0.030 | 1.794 / 0.030 | 11.038 / 0.000 |

- **The correction cannot follow itself.** The direction is fitted to the lit points, and those are the same bit by bit with one direction, with another and with none (`what_the_profile_shows_does_not_depend_on_the_direction`).
- **A moving seam is not solved.** Its measured point got worse: 0.38 to 0.47 mm with spatter, 0.29 to 0.38 mm without, 0.37 to 0.41 mm in a groove 8 mm deep and 0.57 to 0.62 mm at 12 mm (median RMS). In each of these kinds of scenes 97.5 % of the frames or more are within 1.96 sigma. In two harder scenes of an independent test, deep grooves that move, only 58 % and 31 % were.

**The height of the tool while the direction is unknown.** It does not come below the height that it had at the first sample, over the surface *as the samples show it*. How the surface slopes along the seam is not known then, so over the true surface it can come lower. Height at the first sample minus the lowest height, runs of the independent test and the overhead looks with spatter, both cells:

| Start | Tilt of the panel | Image | Runs | 95 % of the runs below (mm) | Largest (mm) |
|---|---|---|---:|---:|---:|
| Overhead look | up to 5° | clean | 50 | 0.15 | 0.71 |
| Overhead look | up to 5° | spatter | 140 | 1.31 | 3.92 |
| Overhead look | up to 5° | stripe lost for up to 0.42 s | 18 | 0.83 | 0.83 |
| Overhead look | 5 to 10° | clean | 80 | 0.73 | 3.79 |
| Overhead look | 5 to 10° | spatter | 130 | 2.62 | 6.85 |
| Overhead look | 5 to 10° | stripe lost for up to 0.42 s | 22 | 5.45 | 5.88 |
| Overhead look | 10 to 15° | clean | 120 | 3.06 | **13.90** |
| Overhead look | 10 to 15° | spatter | 20 | 2.03 | 4.07 |
| Search | up to 15° | all | 220 | 0.54 or less | 0.54 |

Overhead looks at a moving panel: at most 1.73 mm in 80 runs.

**These numbers are no bound, and no height to plan with.** They are what a limited number of simulated runs gave, and the largest value grows with the number of runs: 344 earlier runs had a largest value of 7.0 mm. The answer is an approach that does not need them (H125).

### The height after an overhead look

**The approach does not know the tilt of the panel.** The overhead camera gives the place of the seam, and the tool goes there as if the panel were level. The panel reaches 65 mm to either side of the seam, and the tool comes from 90 mm beside it. So it can arrive below the surface, at the edge of the panel.

No run of a laser seam has a torch yet. What is scored is the point where its tip would work, 350 mm in front of the camera. A torch that works at a distance of *g* mm from the surface touches the panel where this point is more than *g* mm below it. Lowest height over the true panel in the development scenes with an overhead look, over the whole run:

| Tilt, larger of the two angles | Runs per cell | Lowest, UR5e / ABB (mm) | Below −5 mm | Below −10 mm | Below −15 mm | Below −20 mm |
|---|---:|---:|---:|---:|---:|---:|
| up to 5° | 38 | −7.3 / −7.1 | 3 / 3 | 0 / 0 | 0 / 0 | 0 / 0 |
| 5 to 10° | 98 | −21.9 / −20.0 | 35 / 34 | 17 / 16 | 2 / 2 | 1 / 0 |
| 10 to 15° | 44 | −36.6 / −35.7 | 28 / 28 | 28 / 28 | 28 / 28 | 24 / 24 |

- **A torch with a distance of 10 mm would touch in 45 of 180 runs on the UR5e and 44 on the ABB.** In 36 and 31 of them it is already that low before the first sample of the seam. The first sample itself is between 36 mm below and 29 mm above the plane.
- **The run does not show it.** Only the part after the lock is scored, and nothing in the simulator checks for contact. Of these runs 25 pass on the UR5e and 23 on the ABB.
- **It is not new.** On the UR5e the same scenes gave 49 runs below −10 mm before this change, with the same lowest value.
- **The search from the wrist does not do this.** Its lowest height is that of its own start, −7.6 mm in these scenes.
- **No height is recommended for a robot.** The values of the table are the lowest of a few runs with this panel and this way to it, and no bound. The approach itself has to change: a safe height for the declared tilt, and closer only when the laser has measured the surface (H125).

**How good the first known direction is.** The limit of 1° is the sigma in the middle of the samples. At the stripe the curvature that is not known adds to it, and the stated sigma is 1.3°. Error there, 60 runs per row (flat panel, search, overhead look), UR5e, declared noise 0.15 px:

| Noise of the image | Noise of a point (px) | Error, RMS (largest) | Within 1.96 sigma |
|---:|---:|---:|---:|
| 2 grey levels (presets) | below 0.05 | 0.17° (0.44°) | 60 of 60 |
| 10 grey levels | 0.11 | 0.58° (1.40°) | 60 of 60 |
| 25 grey levels | 0.35 | 1.16° (3.54°) | 59 of 60 |

An independent test with a pixel noise of 0.15 px found 1.07° RMS before the last changes to the fit.

**Noise and the start.** The direction has to be known to 1° after 18 mm. Two kinds of noise count: the one that the cell file declares, and the one in the image.

Declared with `uncertainty.pixel_noise_floor_px`, the image unchanged, one run per preset and value. **This is a new limitation:** before, the flat preset and the overhead look passed on the UR5e even with 1.5 px.

| Cell (declared: 0.15 px) | Presets | Starts up to | Stops from |
|---|---|---:|---:|
| UR5e, focal length 520 px | tilted plane, curved seam, variable gap | 0.6 px | 0.75 px |
| UR5e | overhead look | 0.75 px | 0.9 px |
| UR5e | moving seam with spatter | 0.15 px | 0.3 px |
| ABB with other cameras, 870 px | tilted plane, curved seam, variable gap | 0.9 px | 1.0 px (variable gap), 1.25 px |
| ABB with other cameras | overhead look | 0.6 px | 0.75 px |
| ABB with other cameras | moving seam with spatter | 0.75 px | 0.9 px |

With more noise the seam is followed later: from 16.5 mm on at 0.6 px, from 9 mm on at 0.15 px (tilted plane, UR5e).

In the image, declared 0.15 px. More noise than declared shows in the scatter of the points, so the sigma grows by itself. Runs that pass, of 10, UR5e, before / after:

| Noise of the image | Noise of a point | Search | Overhead look |
|---:|---:|---:|---:|
| 2 grey levels | below 0.05 px | 10 / 10 | 5 / 9 |
| 10 grey levels | 0.11 px | 9 / 10 | 6 / 9 |
| 25 grey levels | 0.35 px | 8 / 10 | 6 / 10 |
| 45 grey levels | 0.7 px | 9 / 4 | 5 / 1 |

- **At 25 grey levels the slower advance decides.** Without it 7 of the 10 overhead runs passed (an earlier state of this change). The rule: after 12 mm a quarter of the feed, if noise is what hides the direction. It costs accuracy in single runs: in scene 120917 on the ABB the cross-track RMS is 0.98 mm with it and 0.77 mm without.
- **At 45 grey levels most runs stop**, and before most of them passed. The tool then does not start on a direction that it does not know.
- The reason of the stop states the sigma and its limit.
