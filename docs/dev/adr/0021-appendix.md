# ADR 0021, appendix: frames, derivation, evidence

Belongs to [ADR 0021](0021-constant-calibration-error.md).

## Convention

- The error is truth minus estimate, `[δp; δθ]` in metres and radians. `δp` is the error of the **object origin**, `δθ` a left rotation, both in the axes of the robot base.
- A calibrated transform is perturbed on the right, `true = assumed · Exp(r, τ)`, as in `calibration-rs`, which orders it `[r; t]`. The importer reorders it once.
- `[t]×` is the cross-product matrix of `t`.

## H and G per source

For a perturbed frame F with rotation `R` (F in the base) and object origin `t` (in F):

`δθ = s R r`, `δp = s R (τ + r × t)`, so `H = s [[R, −R [t]×], [0, R]]` for the order `[τ; r]`.

| Source | Frame F of `R` and `t` | s |
|---|---|---:|
| Hand-eye `flange_se3_camera` | camera | +1 |
| Hand-eye `flange_se3_rig` | rig | +1 |
| Rig extrinsics `camera_se3_rig` | rig | −1 |
| External camera `base_se3_camera` | camera | +1 |
| Robot, 6×6 at the flange (G) | flange | +1 |

- **Robot, joint form (G):** column i is `[aᵢ × (p − oᵢ); aᵢ]`, with joint axis `aᵢ`, a point `oᵢ` on it and object origin `p`, all in the base. Use the joint form or the flange form, never both.
- **Intrinsics:** `[δp; δθ] = −W (AᵀA)⁻¹ Aᵀ B δK`. `A` and `B` are the weighted Jacobians of the image residuals by object pose (about the object origin, camera axes) and by camera parameters, at the last fused frame. `W` rotates both blocks from camera to base axes.
- **Laser plane** `n · X + o = 0` in the camera frame, for step 5: a seam point `p` on the ray `d` moves by `−d (δo + p · δn) / (n · d)`.
- With several sources, `H` is the row of these blocks and `Σ_cal` the joint matrix, so that correlations between hand-eye and camera parameters (up to 0.70 on DS8) count.

The simulator's `CalibrationMismatch` takes the hand-eye offset along the assumed camera's axes, a turn about its Z axis, then a tilt. A drawn `(r, τ)` is converted to these fields before a run.

All pose rows were checked against a numeric derivative of the full chain, with a rotated hand-eye and an off-axis part. The largest difference was 1.3e-10. The intrinsics row agrees with a refit of the pose within 0.5 % for a change of 2 px.

## Why NEES is 17 to 19

Dome, 0.32 m, lateral / depth, one sigma:

- One measurement: floor 0.25 mm, lever 0.1° · 320 mm = 0.56 mm (lateral only, `F35`), extra 0.3 mm. Together 0.68 / 0.39 mm.
- The filter gain is 0.62 / 0.71, so averaging leaves 0.53 / 0.33 mm. Prediction over 48 ms (latency and frame age) widens it to 1.04 / 0.79 mm.
- Actual DS8 error: 2.1 mm hand-eye, 0.35 mm from its rotation, 0.7 and 0.54 mm from the joints. Together 2.30 / 2.21 mm.
- 2 · (2.30 / 1.04)² + (2.21 / 0.79)² ≈ 18.

The same with full 6×6 matrices and the Jacobian of the UR5e. KUKA and DS8 use the same draws, scaled.

| NEES expected (95 % range of a 20-seed mean) / measured | Dome | Housing |
|---|---:|---:|
| KUKA, ideal timing | 6.0 (4.1–8.3) / 6.7 | 4.5 (3.0–6.3) / 5.7 |
| DS8, ideal timing | 58 (39–82) / 56.3 | 47 (31–68) / 48.9 |
| KUKA, latency and lag | 2.1 (1.4–2.8) / 2.3 | 1.6 (1.1–2.2) / 2.0 |
| DS8, latency and lag | 20 (13–28) / 19.3 | 17 (11–24) / 17.2 |

One unfiltered measurement would give about 55 for DS8.

- **Frame age.** NEES falls while a frame ages, because prediction widens the covariance: from 90 to 32 between 0 and 30 ms after a capture (DS8, dome, ideal timing). A mean over a run mixes these ages.
- **Averaging.** How far the covariance shrinks depends on the filter's process noise, not on whether the part moves. With low process noise, as for the static camera, it shrinks with the memory, and averaging becomes the main cause.
- **`F35`.** At 0.32 m the camera-origin form triples the lateral variance and hides part of the bias. Fixing it without decision 2 would raise the reported NEES.

## Expected after step 4

Memory 1.3 frames (gain 0.79). Position (3 values) / 6 values:

| | Dome | Housing |
|---|---:|---:|
| KUKA, ideal timing | 2.5 / 3.9 | 2.5 / 3.0 |
| DS8, ideal timing | 2.9 / 4.8 | 2.9 / 4.2 |
| KUKA, latency and lag | 1.6 / 1.9 | 1.6 / 1.7 |
| DS8, latency and lag | 2.8 / 3.3 | 2.8 / 3.1 |

The 6-value NEES stays below 6 because the floors are wider than the tracker's real error. For the same reason N4 and N5 have only an upper limit for it.

## Expected of the baseline

The old filter reports no calibration covariance, so N1, N2, N4 and N5 score the covariance of the filter alone. Same linear model, position / 6 values. The last column is the simulated share of 60-seed studies that pass:

| | Expected | Passes |
|---|---:|---:|
| N1 KUKA, dome | 5.1 / 6.0 | 5 % |
| N1 KUKA, housing | 3.9 / 4.5 | 66 % |
| N1 DS8, dome | 54 / 58 | 0 % |
| N1 DS8, housing | 44 / 47 | 0 % |
| N2 KUKA, dome and housing | 1.8 / 2.1 and 1.5 / 1.6 | 100 % |
| N2 DS8, dome and housing | 19 / 20 and 16 / 17 | 0 % |
| N4 | 19 / 30 | 0 % |
| N5 | 3.4 / 8.3 | position 91 %, 6 values 0 % |

- N3, and N5 with single sigmas, change the calibration part only. They have no value here.
- N6 already scores filter plus calibration covariance, and is expected to pass.

## Memory of the filter

Wrist camera at 0.32 m, DS8 hand-eye error, 3,000 draws. RMS in mm, A / B:

| Memory without B | Turn | Absolute pose | Following | NEES of A |
|---:|---:|---:|---:|---:|
| 1.3 frames | 60°/s | 3.7 / 3.7 | 0.39 / 0.39 | 6.0 |
| 2.6 frames | 60°/s | 3.7 / 3.7 | 0.27 / 0.39 | 6.0 |
| 7 frames | 60°/s | 3.9 / 3.2 | 0.32 / 1.75 | 6.5 |
| 21 frames | 10°/s | 3.8 / 3.6 | 0.13 / 0.53 | 6.2 |
| 21 frames | 60°/s | 4.2 / 3.2 | 2.06 / 1.87 | 7.8 |

A Schmidt-Kalman filter treats the turning of the error as information about it. That improves the absolute pose and moves the estimate away from what the camera sees.

## Held-out consistency on the real data

For each view, hand-eye and board pose were re-estimated from the other views with intrinsics fixed (33 views DS8, 30 KUKA). Mean ± standard error over views, ideal 1:

| Predicted from | DS8 | KUKA |
|---|---:|---:|
| Robot sigma, calibration scaled as exported | 0.18 ± 0.03 | 0.82 ± 0.14 |
| Robot sigma, calibration unscaled | 0.57 ± 0.08 | 0.89 ± 0.15 |
| Robot 6×6, calibration unscaled | 1.01 ± 0.15 | 1.02 ± 0.19 |
| Robot 6×6, calibration **zero** | 1.09 ± 0.16 | 1.07 ± 0.20 |

- Rotation and translation corrections of the robot correlate up to 0.72 (DS8) and 0.70 (KUKA). The 6×6 matrix comes from the corrections of the other views, which the same calibration produced.
- The scatter of hand-eye and board between views is 0.8 (DS8) and 1.6 (KUKA) times what their unscaled covariance predicts. This is **conditional**: camera poses and intrinsics were held fixed, so errors they share with the hand-eye do not show.

## Code paths

| Path | Where the sigma enters | Where it is used |
|---|---|---|
| Moving part | `se3_filter.rs`, `measurement_noise` | gain, NIS gate, re-initialisation. The tracker covariance enters about the camera origin at two places: `perceive.rs` (tracking) and `survey.rs` (survey frame) |
| Laser seam | `laser3d.rs`, `sigma_total_mm` | `surface3d.rs`, `too_uncertain`: only while tracking, not during lock or pull-in (`H73`) |
| Edge tracker | `eye_in_hand.rs`, `cal_var_lat_mm2` | log, NEES, overlay; `estimator.rs` reads `measurement_sigma_*` and falls back to the total yaw variance only if the measurement part is zero |
| Simulated edge | `observer.rs`, `cal_var_lat` | as the edge tracker |
| Stereo edge | both eyes' totals, baseline and vergence sigma | `edge_tracker.rs`, `eyes_agree`: a disagreement is `Ambiguous`; it also sets the step of the plane height (0.5, 1 or 0) and whether the height is confirmed |
| Part pose | `part_pose.rs`, `cal_var_xy_mm2` | nowhere outside its tests |
| Static camera | `static_camera.rs`, `systematic_covariance` | `static_cam.rs`, score only |

The laser limit compares the norm of the three sigmas, which is 1.89 times the seam sigma. It is reached at 2.65 mm. In the simulator the controller defines the torch point in the camera frame, so the hand-eye error cancels in its commands; the score counts it. A real torch sits on the flange, where it does not cancel; the limit is kept for that case.

## Limits of this evidence

- The gate's power comes from a linear model in Python with the errors above, not from the simulator.
- N1 to N5 share that model's floors. If the tracker's real error grows, the expected values change.
