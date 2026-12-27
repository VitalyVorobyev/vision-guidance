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

## Why NEES is 23 to 26

Values at the [scored step](0021-constant-calibration-error.md#checks): the frame is 0 ms old with ideal timing, 30 (62 %) or 40 ms with latency. Dome, camera 0.34 m from the object origin, lateral / depth, one sigma:

- One measurement: floor 0.25 mm, lever 0.1° · 340 mm = 0.60 mm (lateral only, `F35`), the edge fit's own covariance, extra 0.3 mm. Together 0.84 / 0.41 mm.
- The filter leaves 0.62 / 0.33 mm at the capture. Prediction widens it to 0.92 / 0.58 mm after 30 ms and 1.04 / 0.69 mm after 40 ms.
- Actual DS8 error: 2.1 mm hand-eye, 0.35 mm from its rotation, 0.7 and 0.54 mm from the joints. Together 2.30 / 2.21 mm.
- 2 · (2.30 / 0.92)² + (2.21 / 0.58)² ≈ 27 after 30 ms, 20 after 40 ms, together 24. Rotation adds about 2.

**Prediction against measurement.** The expected value uses the covariance the runs report, the geometry of the 20 scenes and the **declared sizes** of the errors, not their drawn values. The rest of the error comes from the same scenes without robot errors. Nothing is fitted.

| Mean NEES expected (95 % range of a 20-seed mean) / measured | Dome | Housing |
|---|---:|---:|
| KUKA, ideal timing | 8.7 (6.0–12.1) / 9.6 | 7.6 (5.0–10.8) / 8.1 |
| DS8, ideal timing | 82 (53–117) / 80.0 | 73 (46–107) / 69.1 |
| KUKA, latency and lag | 2.8 (1.9–3.8) / 3.1 | 2.5 (1.7–3.5) / 2.8 |
| DS8, latency and lag | 27 (18–38) / 26.3 | 24 (16–35) / 23.3 |

All eight are inside. That is weak evidence, because the ranges are wide and the cells are not independent: both arms, both timings and both parts use the same random draws.

**Is anything else in the error?** This is a decomposition, not a second confirmation of the prediction: it uses the errors that were drawn. The simulator knows the true and the assumed camera pose at each capture, and so the error that a perfect measurement would have. Without it, the scored NEES is 0.90 (dome) and 0.32 (housing) with ideal timing, as in the runs without robot errors (0.89 and 0.32). These two parts have no further bias or lag that matters here. The linear error model with the drawn values reproduces the eight means within 4 %. KUKA lies above its expected values because the 120 joint errors drawn for the 20 scenes have a mean square of 1.30 instead of 1, and joints matter more for KUKA.

**An earlier comparison** agreed as well (expected 17 to 20, measured 17.2 and 19.3 for DS8 with latency), but both sides were means over all control steps. It confirms nothing about the scored steps. Its model also took only the floor as tracker covariance and left out the edge fit.

- **Frame age.** The scored value falls while a frame ages, because prediction widens the covariance: for DS8 on the dome from 80 at the capture to 26 after 30 to 40 ms.
- **Averaging.** How far the covariance shrinks depends on the filter's process noise, not on whether the part moves. With low process noise, as for the static camera, it shrinks with the memory, and averaging becomes the main cause.
- **`F35`.** At 0.32 m the camera-origin form makes the lateral variance more than four times as large and hides part of the bias. Fixing it without decision 2 would raise the reported NEES.

## Expected after step 4

Memory 1.2 frames (gain 0.83). Position (3 values) / 6 values, at the scored step:

| | Dome | Housing |
|---|---:|---:|
| KUKA, ideal timing | 2.8 / 4.9 | 2.8 / 3.6 |
| DS8, ideal timing | 3.0 / 5.6 | 3.0 / 4.7 |
| KUKA, latency and lag | 2.0 / 2.5 | 2.1 / 2.2 |
| DS8, latency and lag | 2.9 / 3.7 | 2.9 / 3.4 |
| Without the drawn error, on `Σ_filter` (N9) | 0.40 / 2.4 | 0.47 / 0.8 |

- The tracker covariance is that of today's runs, moved to the object origin: 0.25 mm and 0.10 to 0.12°, close to its floor.
- The 6-value NEES stays below 6 because the floors are wider than the tracker's real error. For the same reason N4, N5 and N9 have only an upper limit for it.
- **N5 needs 120 scenes.** Its 6-value NEES is expected at 5.4, close to the limit of 7. With 60 scenes a right implementation fails in 5 % of the studies, with 120 in 0.1 %.
- **N2 has the lower limit too.** A right implementation stays above it in at least 99 % of the studies, and "calibration added twice" fails it where N1 often passes it (4 % against 40 to 54 %).

**Static camera (N6).** The camera is 0.85 m away and its declared pose error is 0.3 mm and 0.02° per axis:

- Constant part per axis: lateral √(0.3² + 0.30²) = 0.42 mm, depth 0.30 mm. Filter: 0.09 mm per axis (from the pilot's filter NEES and position error).
- Expected from the constant part: 2 · 0.42² / (0.42² + 0.09²) + 0.30² / (0.30² + 0.09²) = 2.8. The tracker's own error adds 0.42, measured in 50 runs without a calibration error. Together **3.2**.
- The 95 % range of a 50-run mean is 2.6 to 4.0. The [published study](../results/static-camera.md) measured 2.91.
- The pilot's 4.3 is a mean of 3 runs, for which the range is 1.0 to 6.9; 21 % of such means are higher. Its first run drew a shift of −0.79 mm along one axis, 2.6 sigma, and scores 5.9. From the drawn errors and without correlation to the tracker's error, the three runs should give 5.9, 4.0 and 3.3; measured are 5.9, 3.2 and 3.8.
- A right implementation passes in 99.1 % of the studies.

## Expected of the baseline

The baseline ran with the gate study as it was before a rebase; that commit (`8049267`) is on no branch. An independent review repeated 14 of the 720 runs, from 6 of the 11 cells, on a later version of the branch (`39cca23`), before its last rebase; they agree to 6 digits. The last rebase changed no motion hash of the presets. In a pilot run every run scored at least 99 % of its frames and none stopped.

The old filter reports no calibration covariance, so N1, N2, N4 and N5 score the covariance of the filter alone. Same linear model, position / 6 values. The last column is the simulated share of studies that pass:

| | Expected | Passes |
|---|---:|---:|
| N1 KUKA, dome and housing | 7.0 / 8.7 and 6.5 / 7.5 | 0 % |
| N1 DS8, dome and housing | 74 / 82 and 67 / 73 | 0 % |
| N2 KUKA, dome and housing | 2.4 / 2.8 and 2.3 / 2.6 | 100 % |
| N2 DS8, dome and housing | 25 / 27 and 23 / 24 | 0 % |
| N4 | 26 / 46 | 0 % |
| N5 | 4.8 / 13 | position 10 %, 6 values 0 % |
| N9, dome and housing | 0.17 / 0.82 and 0.22 / 0.33 | 100 % |

- N3, and N5 with single sigmas, change the calibration part only. They have no value here.
- N6 already scores filter plus calibration covariance, and is expected to pass.
- The pilot (3 runs per cell) is inside the 95 % range of a 3-run mean in every cell.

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
| Static camera | `static_camera.rs`, `StaticCameraError`, from the cell | `static_cam.rs`, score only |

The laser limit compares the norm of the three sigmas, which is 1.89 times the seam sigma. It is reached at 2.65 mm. In the simulator the controller defines the torch point in the camera frame, so the hand-eye error cancels in its commands; the score counts it. A real torch sits on the flange, where it does not cancel; the limit is kept for that case.

## Baseline on the old filter

`vg-cli nees-gate baseline`, 720 runs, seeds from 63000, 2026-12-23. The follower reports its filter's covariance only, so N1, N2, N4, N5 and N9 are scored on that. "Expected" is the linear model for this filter. Mean NEES, 95 % interval over seeds. The baseline is no verdict on the gate.

Where runs are missing the table gives the interval of the runs that have a score and, as "at least", the one with 0 for the missing runs. The latter decides. The rule that such a check can fail was added after the baseline ([ADR](0021-constant-calibration-error.md#checks)).

| Check | Cell | Expected | Measured | Verdict |
|---|---|---:|---:|---|
| N1 position | KUKA, dome | 7.0 | 5.7 [4.4, 7.1], 59 runs; at least [4.3, 7.0] | fail |
| N1 position | KUKA, housing | 6.5 | 5.3 [4.1, 6.7] | fail |
| N1 position | DS8, dome | 74 | 63 [50, 77], 58 runs; at least [48, 75] | fail |
| N1 position | DS8, housing | 67 | 56 [44, 69] | fail |
| N2 position | KUKA, dome | 2.4 | 2.0 [1.6, 2.5] | pass |
| N2 position | KUKA, housing | 2.3 | 2.0 [1.6, 2.4] | pass |
| N2 position | DS8, dome | 25 | 22 [17, 26], 59 runs; at least [17, 26] | fail |
| N2 position | DS8, housing | 23 | 20 [16, 24] | fail |
| N4 position | hand-eye 5 mrad | 26 | 22 [17, 27] | fail |
| N4 six values | hand-eye 5 mrad | 46 | 39 [31, 47] | fail |
| N5 position | about the part | 4.8 | 4.6 [3.9, 5.5] | fail |
| N5 six values | about the part | 13 | 1206 [10, 3597]; 11.5 [10.2, 12.8] without one run | fail |
| N6 position | static camera | 3.2 | 3.1 [2.4, 3.7] | pass |
| N9 position | dome, KUKA and DS8 | 0.17 | 0.21 | undecided |
| N9 six values | dome, KUKA and DS8 | 0.82 | 1.00 | undecided |
| N9 position | three housing cells of N1 and N4 | 0.22 | 0.22 | pass |
| N9 six values | the same | 0.33 | 0.32 | pass |
| N9 position | N5 | 0.22 | 0.23 | pass |
| N9 six values | N5 | 0.33 | 1195 [0.3, 3585]; 0.32 without one run | **fail** |

N3, and N5 without correlations, have no value before step 3.

**Runs left out.** The command leaves out none; the numbers beside "runs" and "without one run" come from a script outside the repository, with one rule: a run without a score is left out, and so is a run whose N9 with six values is above 100.

| Text | Seeds left out |
|---|---|
| 59 runs, KUKA, dome | 363922 (stopped, no score) |
| 58 runs, DS8, dome | 363922, 395598 (stopped, no score) |
| 59 runs, DS8, dome, with latency | 363922 (stopped, no score) |
| without one run, N5 | 981604 (wrong pose, N9 143,386) |

- **The model holds.** Once the runs named below are left out, every interval of N1, N2, N4, N5 and N6 contains its expected value, except the six values of N5, which end at 12.8 where 13 was expected. N1, N2 and N4 lie 13 to 19 % below the expectation together. This is one deviation, not eight: the cells share their random draws, and the [errors that were drawn](#the-baseline-with-the-errors-that-were-drawn) explain it. Only the dome's N9 is above its expected value (0.21 and 1.00 against 0.17 and 0.82), far below the limit.
- **Four dome runs never find the part** and stop (`H88`): seed 363922 in three of the four cells, seed 395598 in one. Checks that do not fail without them are undecided.
- **One run follows a wrong pose to the end** (`H89`; N5, seed 981604): the estimated rotation is 95° off, the follower reports no fault and does not stop. The position NEES of that run is 2.6 and looks normal; only N9 with six values and the scenario's own limits show it.

- **The first frame can be scored late.** If the steady window opens while a frame is in use, that frame is scored at the first step of the window: 60 ms old instead of 30 or 40 for seed 86757. This is one frame of 240, in 61 of the 240 runs with latency.

### The baseline with the errors that were drawn

The expected values use the declared sizes of the errors. With the errors that each run really drew, the same linear model gives the measured means. Position, runs of the table above:

| Cell | Declared sizes | Drawn errors, review | Drawn errors, second | Measured |
|---|---:|---:|---:|---:|
| KUKA, dome / housing | 7.0 / 6.5 | 5.7 / 5.3 | 5.9 / 5.5 | 5.7 / 5.3 |
| DS8, dome / housing | 74 / 67 | 63 / 56 | 66 / 58 | 63 / 56 |
| KUKA with latency, dome / housing | 2.4 / 2.3 | 2.0 / 2.0 | 2.1 / 2.0 | 2.0 / 2.0 |
| DS8 with latency, dome / housing | 25 / 23 | 22 / 20 | 22 / 20 | 22 / 20 |
| N4 | 26 | 21.8 | 22.7 | 21.8 |
| N5 | 4.8 | 4.7 | 4.9 | 4.6 |

- "Review" was computed by an independent reviewer and lies within 2.3 % of the measured mean in every cell. "Second" is a separate computation. It takes the covariance of the filter from 20 older scenes and not from the scored runs, and lies 1 to 6 % above, mostly in the depth part. The older scenes probably state a slightly smaller depth sigma; the two covariances were not compared.
- Run by run, model and measurement correlate with 0.94 to 0.998, in both.
- The draws have a mean square of 0.98 (joints), 1.02 (shifts) and 0.88 (turns); 1 is expected. The low NEES of N1 and N5 comes mainly from the depth, which makes 56 to 63 % of it: the shifts along the optical axis have a mean square of 0.83. In N2 the depth makes about half. In N4 it makes only 9 %; that cell is low because the turns about the two lateral axes have mean squares of 0.75 and 0.91.

## Limits of this evidence

- The gate's power comes from a linear model in Python with the errors above, not from the simulator.
- N1 to N5 share that model's floors. If the tracker's real error grows, the expected values change.
