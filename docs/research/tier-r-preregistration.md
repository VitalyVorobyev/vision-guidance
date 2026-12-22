# Tier R: first test on real robot images (pre-registration)

Written on 2026-12-22 and completed the same day (which views lack a camera, how R4 and R5 are averaged), **before** any tracker of this repository was run on these images. What is known at this point: the calibration results that `calibration-rs` published for both datasets, including the residuals of the robot chain listed under *Known beforehand*. What is not known: anything the edge tracker does on them.

## Question

Every perception result so far uses images rendered by this repository. Three claims rest on them:

1. the edge tracker measures an edge to a fraction of a pixel;
2. closing the loop on the image removes the error that the robot chain (joint encoders, kinematic model, hand-eye calibration) leaves;
3. the predicted uncertainty describes the actual error.

This study checks each on photographs taken by cameras on real robot arms.

## Data

| Set | Robot, cameras | Views | Board | Rights |
|---|---|---|---|---|
| DS8 (Tabb and Ahmad Yousef 2017, [doi:10.15482/USDA.ADC/1340592](https://doi.org/10.15482/USDA.ADC/1340592)) | Denso VS-6577GM-B; two JAI BB-500, 1228 × 1029 | 33 of 42; 64 images, 31 stereo pairs | chessboard, 10 × 14 inner corners, 52 mm | US public domain |
| kuka_1 (Ali et al. 2019, Sensors 19(12) 2837) | KUKA arm; one camera, 1928 × 1208 | 30 | chessboard, 17 × 28 inner corners, 20 mm | not redistributed; `scripts/fetch-real-datasets.sh` downloads it |

The views are the ones `calibration-rs` 1.3.0 kept for its calibration. The third DS8 camera (640 × 480, consumer grade) is left out. In two DS8 views one of the two cameras did not see the whole board, so that image is missing. Eight DS8 views (0, 4, …, 28 of the 33, 15 images) are committed so that CI can repeat the measurement; the hypotheses are decided on the full sets, which run locally.

## Inputs

- **Assumed calibration:** intrinsics, hand-eye and board pose from the `calibration-rs` export.
- **Raw robot chain:** the pose the robot reported × hand-eye. This is what the tracker gets as camera pose.
- **Reference:** the chessboard corners `calibration-rs` detected in the same image. A grid line is the line through two neighbouring corners.

The tracker is `vg_perception::track_local_edge` with its default configuration, except `window_half_len_mm`, which must fit on one side of a square: 18 mm for DS8, 7 mm for kuka_1. No other parameter is changed for this study.

**World frame.** The tracker measures in the XY plane of its world frame, so it assumes a level table. The DS8 board stands almost upright in the robot base frame. The world frame of this study is therefore the board frame, and the camera pose is expressed in it through the exported board pose.

**Unit of measurement.** One track per side of a white square between inner corners, centred on the side. The prior is the square of the board design, placed with the raw robot chain. The colour of the first square of a view is read from the image, because the board looks the same after half a turn. A view of one camera is one sample for every statistic; the sides within a view share its pose error.

## Measurements

Errors are perpendicular to the edge, in the image (undistorted, px) and on the board (mm, through the camera-to-board pose of that view).

- **A. Perception error:** the edge point the tracker reports (the point of the tracked side nearest the image centre) against the reference line.
- **B. Robot-chain error:** design line placed with the raw robot chain against the reference line. This is the error an open-loop motion would have made at that view.
- **C. Stereo (DS8):** the reference corners of the two cameras, triangulated with `triangulate_pixel_pair` and the exported rig: epipolar residual, and the residual to the 52 mm grid after the best rigid fit.
- **D. Uncertainty:** the reported edge point in the world frame against the board design, divided by its predicted sigma. Two predictions: (D1) `CalibrationUncertainty` filled with the marginal sigmas of the export, which is all that type can hold; (D2) the joint covariance of intrinsics, hand-eye and board pose propagated through the measurement, plus the robot-pose sigma of the export.

## Hypotheses and gates

| | Statement | Gate |
|---|---|---|
| R1 | The tracker finds the edges. | At least 95 % of the sides give a valid observation, per dataset. |
| R2 | It measures them to a fraction of a pixel. | The median over views of the per-view RMS of A is at most 0.30 px, and at least 90 % of the views are below 0.50 px. |
| R3 | Feedback removes the robot-chain error. | A is smaller than B (per-view RMS) in more views than chance allows: two-sided sign test, p < 0.01, per dataset. The median ratio B / A is at least 5. |
| R4 | Stereo reconstructs the grid. | Over all corners of all pairs: median epipolar residual at most 0.5 px, RMS distance to the grid at most 1.0 mm. |
| R5 | Uncorrelated sigmas cannot describe a real hand-eye calibration; the joint covariance can. | Mean over all sides of a dataset: the normalised squared error of D1 is outside [0.3, 3], that of D2 inside it, on both datasets. |

A gate that fails is reported as failed. Parameters are not changed after the first run; a later change is a new experiment with its own entry.

## Known beforehand

From the published exports: the raw robot chain misses the detected corners by a median of 2.61 px / 3.55 mm on DS8 (largest view 4.67 px / 6.34 mm) and 2.08 px / 1.31 mm on kuka_1 (4.90 px / 3.54 mm). R3 therefore depends only on A. The marginal hand-eye sigmas of DS8 are 30 to 40 mm because hand-eye and board pose trade off against each other, which is why R5 is expected to hold.

## What this cannot show

- **Not independent of the calibration.** The calibration used these views, so the chain error is optimistic and D is not a held-out test.
- **Not a traceable reference.** The reference is another detector on the same image. An error both share, such as a printing or blur bias at the black-to-white transition, does not show.
- **A flat, high-contrast board**, not a workpiece: no gloss, no texture, no occlusion.
- **Not closed loop.** No robot moved in response to a measurement. "What open loop would have cost" is a calculation, not a motion.
