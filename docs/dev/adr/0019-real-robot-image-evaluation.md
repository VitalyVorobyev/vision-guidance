# ADR 0019: Evaluate perception on real robot images (tier R)

Status: accepted (2026-12-22)

## Context

Until now every perception number came from an image this repository rendered. Tier R was listed as blocked by missing hardware. It was not: public hand-eye calibration datasets contain images from cameras on real robot arms, the pose the robot reported for each image, and a target whose geometry is known. `calibration-rs` already calibrates two of them and publishes corners, calibration and covariance.

## Decision

1. **Import, do not recalibrate.** `vg_core::HandEyeCalibration` reads the hand-eye export of `calibration-rs` (`export` schema, eye-in-hand, one or more cameras). Calibration stays upstream.
2. **Keep the joint covariance.** The importer holds the export's `ParameterCovariance` and propagates it through any scalar measurement (`propagate`). `marginal_uncertainty` gives the uncorrelated sigmas that `CalibrationUncertainty` can hold. Hand-eye and board pose are strongly correlated in such a calibration, so the two predictions differ by a large factor.
3. **Dataset format `vg-real-views/1`.** A folder with `views.json` (reported robot pose, image names with SHA-256, reference corners), `calibration.json` and 8-bit grey PNGs, written by `scripts/prepare_real_dataset.py`.
4. **Commit a subset, download the rest.** `assets/real/ds8` holds 15 images (5 MB, US public domain) so CI repeats the measurement. `scripts/fetch-real-datasets.sh` builds the full DS8 and `kuka_1` sets in the ignored `runs/real/`. `kuka_1` states no licence and is never committed.
5. **The world is the calibration board.** `track_local_edge` measures in the XY plane of its world frame, i.e. it assumes a level table. The DS8 board stands upright in the robot base, so the study expresses the camera in the board frame.
6. **Pre-registered.** Data, measurements and gates were committed in [`tier-r-preregistration.md`](../../research/tier-r-preregistration.md) before the tracker ran on any of these images. Later diagnostics are marked as such.

## Consequences

- `vg-cli real-eval` and `crates/vg-studies/tests/real_robot.rs` measure the tracker, the robot chain, the stereo rig and the uncertainty model on real images. Results: [`real-robot.md`](../results/real-robot.md).
- Replayed logs keep `FidelityTier::ReplayedReal`; this evaluation writes a report, not an `ExperimentLog`, because no controller runs.
- The controllers still take `CalibrationUncertainty`. Using the joint covariance in the loop is a separate change (`F51`).
- **What it does not give:** a held-out calibration, a traceable reference, a workpiece edge, or a closed loop.

## Alternatives

- **Use the datasets' own calibration or OpenCV's.** Neither publishes a covariance.
- **Copy the covariance into `CalibrationUncertainty`.** It has no correlations; on DS8 that predicts 39 mm where the error is 2.6 mm.
- **Wait for our own cell.** Needed for a traceable reference and closed loop, not for a first check of the tracker.
