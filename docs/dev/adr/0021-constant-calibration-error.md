# ADR 0021: Report a constant calibration error beside the filter, not inside it

Status: proposed (2026-12-23)

## Context

With DS8 errors the part's position in the robot frame is 3.7 mm off, and the mean NEES of the pose filter is 17 to 19 instead of 6 (`F46`). The joint calibration covariance is unused (`F51`), and the moving-part tracker states its covariance about the wrong point (`F35`). All three move the same results.

## Error model

| Error | Varies with | Carried by |
|---|---|---|
| Hand-eye, external camera, intrinsics, laser plane | nothing during a run | calibration covariance |
| Robot pose (joint zeros, kinematics) | robot pose, so nearly constant while following | 6×6 robot covariance, or `J Σq Jᵀ` |
| Image noise, joint noise | frame | tracker covariance |

The first two enter where a camera pose becomes a world pose. `Se3CvFilter` declares 0.3 mm and 0.2° for them, as noise that is new in every frame.

**Why NEES is 17 to 19.** Dome, 0.32 m, lateral / depth, one sigma:

- One measurement: floor 0.25 mm, lever 0.1° · 320 mm = 0.56 mm (lateral only), extra 0.3 mm. Together 0.68 / 0.39 mm.
- The filter gain is 0.62 / 0.71, so averaging leaves 0.53 / 0.33 mm. Prediction over 48 ms (latency and frame age) widens it to 1.04 / 0.79 mm.
- Actual DS8 error: 2.1 mm hand-eye, 0.35 mm from its rotation, 0.7 and 0.54 mm from the joints. Together 2.30 / 2.21 mm.
- 2 · (2.30 / 1.04)² + (2.21 / 0.79)² ≈ 18.

The same calculation with full matrices:

| Expected / measured NEES | Dome | Housing |
|---|---:|---:|
| DS8, ideal timing | 57 / 56.3 | 47 / 48.9 |
| DS8, latency and lag | 19.8 / 19.3 | 16.9 / 17.2 |
| KUKA, latency and lag | 1.9 / 2.3 | 1.8 / 2.0 |

Averaging is not the main cause here: a single unfiltered measurement would already give about 55. The declared size is wrong, and latency hides part of it. For a static part, averaging does become the cause: white noise shrinks with every frame, this error does not.

## Decision

1. **The filter estimates from per-frame noise only.** Its gain and gate do not see the calibration error.
2. **The calibration part is added once, at the output:** `Σ_abs = Σ_filter + H Σ_cal Hᵀ + G Σ_robot Gᵀ`, with `H` and `G` taken at the last fused capture. The static camera already works this way for its own calibration.
3. **Both parts are reported, never only the sum.** Following with the wrist camera uses `Σ_filter`, because a constant error cancels. Any other use of the pose in the robot frame needs `Σ_abs`.
4. **The calibration covariance is joint**, with labels. A task propagates it through its own measurement. Single sigmas become a diagonal matrix. A missing uncertainty leaves `Σ_abs` missing; no default is filled in (`H72`).

No control law uses a calibration sigma today, so these four points change no command. Only the stereo agreement test decides on one.

## Designs compared

| | A. Add at the output | B. Schmidt-Kalman | C. Bias states | D. Larger noise in the filter |
|---|---|---|---|---|
| Controller sees | same estimate, honest covariance | almost the same estimate | estimate shifted by a guessed bias | slower estimate |
| Bias observable | not needed | not needed | **no** while the camera keeps its pose to the part: a hand-eye error and a shifted part give the same images | no |
| Cost | two 6×6 products | cross-covariance per error parameter | 6 to 12 more states | none |
| Declared sigma half / double | position NEES 10.5 / 0.74 (ideal 3) | same | same, and motion errors leak into the bias | also changes the gain |

A small simulation (4,000 draws, camera turning at up to 60°/s) gave a pose NEES of 6.0 to 6.1 for A and B alike. B would pay only if the error changed quickly with the robot pose. C needs deliberate camera motion: that is calibration (`F64`).

## Convention

- Order `[δp; δθ]`, metres and radians.
- `δp` is the error of the **object origin**, `δθ` a left rotation, both in the axes of the frame the pose is given in.
- Wrist and static camera share one path: `covariance_about_object_origin`, then rotation into the world.
- `calibration-rs` uses `[r; t]`, perturbed on the right. It is converted once, at import. For a hand-eye error `(r, τ)` and object position `t` in the camera: `δθ = R r`, `δp = R (τ + r × t)`.

At 0.32 m the camera-origin form triples the lateral variance and hides part of the bias. Converting alone raises the expected DS8 NEES from 20 to 27, so `F35` must not be published without decision 2.

## Why the joint covariance is too cautious on DS8

Answered from the stored exports of both sets (33 and 30 views). For each view, hand-eye, board pose and the 6×6 robot covariance were re-estimated from the others (mean ± standard error over views):

| Held-out NEES (ideal 1) | DS8 | KUKA |
|---|---:|---:|
| As now (0.161 and 0.816 on the calibration views) | 0.18 ± 0.03 | 0.82 ± 0.14 |
| Without the common scale | 0.57 ± 0.08 | 0.89 ± 0.15 |
| Also with a full 6×6 robot covariance | 1.01 ± 0.15 | 1.02 ± 0.19 |

1. **One scale for all parameters, a factor of 3.** `calibration-rs` multiplies the whole covariance by the average scatter between views, 53 on DS8. Hand-eye and board scatter only 0.8 times as much as their unscaled covariance predicts, so the excess must come from the 36 camera parameters.
2. **Uncorrelated robot sigma, a factor of almost 2.** The robot's rotation and translation corrections are correlated (up to 0.72) and partly cancel at the board.

The importer builds the robot covariance from the exported corrections. A scale per parameter group belongs in `calibration-rs`; until then the scaled matrix is an upper bound.

## Gate

Tier B, dome and housing presets, a new placement and error per seed. **60 seeds**, base 61000, stride 7919, not used before.

- **Error models:** KUKA and DS8 of `g7-realistic`, each with ideal timing and with latency and lag. The declared covariance is the one the errors are drawn from.
- **Statistic:** mean position NEES (3 values) over the steady part of a run, then the mean over runs. The 95 % interval is a bootstrap over **seeds**. The frames of a run share one error and count as one sample.

| Gate | Accepted | Expected |
|---|---|---|
| N1 ideal timing, both arms, both parts | interval inside [1.2, 4.5] | 2.2 (KUKA), 2.9 (DS8) |
| N2 latency and lag | upper end ≤ 4.5 | 1.4, 2.7 |
| N3 same runs scored with half and double sigma | N1 **fails** in all cases | 4.7 to 10.5, and 0.7 |
| N4 static camera, occluded preset, 60 seeds from 61000 | as N1 | 2.9 |
| N5 follow error, paired with the code before step 3 | upper end of the mean difference ≤ 0.02 mm and 0.02° | 0 |
| N6 safety | no new stop, lost lock or rejected frame; every preset verdict unchanged | |

In a simulation of N1 with the filter model above, a correct sigma passes in at least 99 % of the cases and one wrong by a factor of two in at most 2 %. N2 has no lower bound, because the filter's motion allowance dominates there. One failed part or arm fails the gate. Rotation is reported, not gated. The ranges stay as they are after the run.

Cost: 480 runs of about 6 s, once before and once after the change.

## Steps

| Pull request | Moves |
|---|---|
| 1. Joint covariance type, conversion at import, robot 6×6 | DS8 and KUKA consistency in `real-robot.md` |
| 2. Gate study, run once on the old filter | nothing; records the baseline |
| 3. `Σ_abs` in the follower and the static camera | reported covariance, NEES and coverage of the 3D presets; motion identical |
| 4. Object-origin covariance for the wrist camera, then the gate | motion, hashes and NEES of all wrist 3D presets |
| 5. Joint covariance in the planar edge and part-pose measurement | only runs that declare a joint covariance |

Results are published after step 4 only.

## Consequences

- The cell file ([ADR 0020](0020-cell-file-and-task-type.md)) needs a place for a labelled matrix, including external camera and laser plane.
- A wrong edge (`F50`) or a lost corner (`F52`) is an outlier, not a calibration error. No sigma may be raised to cover it.
- **Open:** the normalised innovation averaged 0.01 to 0.1 in eight of ten trial runs, where 6 is expected. The tracker's floors are constant errors too, yet count as frame noise. Correcting that changes the gain and needs its own gate.

## Evidence

- **Measured:** the study's NEES, the held-out values, ten exploratory dome runs.
- **Derived**, with a linear model of the filter: expected NEES, power of the gate, comparison of A and B.
- **Assumed:** Gaussian errors, intrinsics fixed in the held-out test, and independent robot errors at two distant poses. The DS8 level puts the robot's 2.1 mm into a constant hand-eye error, although the data show it changing between views. The robot corrections may also contain lens error.
