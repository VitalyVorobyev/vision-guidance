# Real robot images (tier R)

Tiers are defined in [ADR 0008](../adr/0008-fidelity-vocabulary.md), the method in [ADR 0019](../adr/0019-real-robot-image-evaluation.md). Questions, data and gates were committed before the first run: [`tier-r-preregistration.md`](../../research/tier-r-preregistration.md).

**Data.** Chessboards photographed by cameras on two robot arms: DS8 (Denso VS-6577GM-B, two cameras, 64 images, 31 stereo pairs, 52 mm squares, about 1.7 m away) and `kuka_1` (KUKA, 30 images, 20 mm squares). Reference: the corners `calibration-rs` found in the same image.

**Command** (release, 2026-12-22, first and only run of the pre-registered settings):

```bash
scripts/fetch-real-datasets.sh
cargo run --release -p vg-cli -- real-eval runs/real/ds8 runs/real/kuka_1
```

## Result

| Error per image (RMS over its sides) | DS8 median | DS8 largest | kuka_1 median | kuka_1 largest |
|---|---:|---:|---:|---:|
| A: tracked edge against the reference | 0.155 px / 0.216 mm | 0.224 px / 0.319 mm | 0.269 px / 0.168 mm | 1.196 px / 0.960 mm |
| B: robot chain against the reference (open loop) | 1.883 px / 2.565 mm | 3.357 px / 4.561 mm | 1.469 px / 0.919 mm | 3.542 px / 2.535 mm |

| Gate | DS8 | kuka_1 |
|---|---|---|
| R1: at least 95 % of the sides found | **pass**, 14,846 of 14,848 | **pass**, 25,920 of 25,920 |
| R2: median A ≤ 0.30 px, 90 % of images < 0.50 px | **pass**, 0.155 px, 64 of 64 | **pass**, 0.269 px, 28 of 30 |
| R3: A smaller than B (sign test p < 0.01), ratio ≥ 5 | **pass**, 64 of 64, ratio 11.2 | **pass**, 30 of 30, ratio 5.2 |
| R4: epipolar ≤ 0.5 px, grid ≤ 1.0 mm | **fail**, 0.102 px, **1.886 mm** | no second camera |
| R5: uncorrelated NEES outside [0.3, 3], with correlations inside | **fail**, 0.0044 and **0.161** | **fail**, **2.19** and 0.816 |

B is smaller here than the 2.61 px and 2.08 px in the pre-registration because it counts only the part of the error across the edge.

## What it means

- **The tracker works on these photographs.** It measures a real printed edge to 0.15–0.27 px with the settings used in simulation.
- **The robot's own accuracy matters.** On these two arms, reported pose and hand-eye calibration together miss by 1 to 2.6 mm (median image) and up to 4.6 mm. The image measurement removes 80 to 91 % of it. The simulated presets set this error to zero by default (`F43`).
- **R4 fails, and the gate was badly chosen.** At 1.7 m with a 74 mm baseline, one pixel of disparity is 29.5 mm of depth. 1.9 mm therefore corresponds to about 0.06 px of disparity. The rays agree (0.10 px), but this rig cannot reconstruct the board to 1 mm.
- **R5 fails in both directions.**
  - Uncorrelated sigmas are useless on DS8: they predict 39 mm where the error is 2.6 mm. On `kuka_1` they happen to be usable (NEES 2.19), so the claim that they are always wrong is refuted.
  - The covariance with all correlations is closer on both, but too cautious on DS8: it predicts 6.2 mm (NEES 0.161).

## Diagnostics added after the run

These explain the result; they do not change a gate.

- **The tracker can report a wrong edge as valid.** In two `kuka_1` images 284 of 1,728 sides are more than 2 px off, with full support and a residual below 0.45 px. The reported pose is off by about 4.3 px *along* the edge there. That pushes the 14 mm window past the corner of the 20 mm square, the last station finds the neighbouring side, and the fitted curve bends towards it. With a ±5 mm window the error disappears: 0 gross errors, largest image 0.300 px. Nothing in the tracker's output shows that the window crossed a corner (`F50`).
- **Where DS8's cautious prediction comes from.** With an exact calibration and only the robot's stated error (1.7 mrad, 2.2 mm) the NEES is 0.515 on DS8 and 0.920 on `kuka_1`. The rest is the calibration covariance, which `calibration-rs` had scaled up by 53 for scatter between views (`F51`).
- **The robot's error has a direction, and its corrections are smaller than the stated sigmas** (2026-12-23, one run on all images). The export holds one correction per view: 33 for DS8, 30 for `kuka_1`. Their second moment replaces the two stated sigmas. On DS8 the rotation error is 2.4 mrad about the gripper's x axis and 0.8 mrad about z, and rotation about x and shift along y have a correlation of 0.72. The NEES with correlations rises on both, for two reasons:

  | Robot covariance | DS8 | `kuka_1` |
  |---|---|---|
  | stated sigmas | 0.161 | 0.816 |
  | size of the corrections, no direction | 0.166 | 0.873 |
  | corrections in full | 0.189 | 0.901 |

  On DS8 most of the rise is the direction. On `kuka_1` about two thirds of it, when the size is changed first, is only that the corrections are smaller than the stated sigmas (0.77 mrad and 0.37 mm against 0.80 mrad and 0.41 mm). The corrections are regularised estimates, so their second moment tends to be too small, and a higher NEES is no proof of a better covariance. They also come from the same views. The gate R5 keeps the stated sigmas.
- **Every sigma and NEES here is conditional on `k3`.** Both calibrations held it fixed at 0, so its uncertainty is not known. The report repeats this.

## Committed subset

`vg-cli real-eval` without arguments evaluates `assets/real/ds8` (8 poses, 15 images, 7 pairs): A 0.148 px, B 1.187 px / 1.606 mm (medians), grid 2.496 mm, NEES 0.0028 and 0.099, or 0.116 with the robot's corrections. The same gates pass and fail. `crates/vg-studies/tests/real_robot.rs` checks these numbers in CI.

## Limits

- The calibration used these views, so B is optimistic and the NEES is not a held-out test.
- The reference is another detector on the same image. An error both share does not show.
- A flat, matte, high-contrast board: no gloss, texture or occlusion, and not a workpiece.
- No robot moved in response to a measurement. "Open loop" is a calculation from recorded poses.
