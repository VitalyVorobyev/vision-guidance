# Ecosystem

The repositories this workspace builds on, and those that build on it. What each pinned revision lacks is in [`dev/upstream-gaps.md`](dev/upstream-gaps.md).

## Upstream

| Repository | Used here for |
|---|---|
| [etendue](https://github.com/VitalyVorobyev/etendue) | Robot model, FK/IK, Jacobian, scene frames and camera rigs. |
| [vision-metrology](https://github.com/VitalyVorobyev/vision-metrology) | Subpixel edges, robust fitting, contours, line detection, shape matching, segmentation, registration, metric projection, laser stripes. |
| [calibration-rs](https://github.com/VitalyVorobyev/calibration-rs) | Camera model (through etendue) and the hand-eye export with its covariance. |
| [calib-light](https://github.com/VitalyVorobyev/calib-light) | `calib-light-physics`: light, materials, lens blur and sensor noise behind `Shading::Photometric`. |
| [lab-ui](https://github.com/VitalyVorobyev/lab-ui) | React workbench, 2D stage, charts, overlays and 3D robot-cell components of the Studio. |

Not dependencies, but possible sources of reference measurements: [calib-targets-rs](https://github.com/VitalyVorobyev/calib-targets-rs) (calibration target detection) and [ringgrid](https://github.com/VitalyVorobyev/ringgrid) (subpixel rings with stable IDs).

## Downstream

[visual-anomaly-lab](https://github.com/VitalyVorobyev/visual-anomaly-lab) reads the `vg-survey-scenes/1` documents of this repository and writes `vg-scene-proposals/1`. Changing either schema breaks it, and no shared test checks them.

## Who owns a formula

etendue's [ADR 0013](https://github.com/VitalyVorobyev/etendue/blob/main/docs/adrs/0013-ecosystem-layering.md) gives each formula one home. For this repository:

- Lens and light-transport formulas come from `etendue-optics` and `etendue-radiometry`. Today `vg-sim` still takes them from `calib-light-physics`.
- Robot and scene come from `etendue-kinematics` and `etendue-scene`; `etendue-core` only where a calibration-rs camera is needed.
- Pins should be release tags. Today `etendue` and `calib-light` are pinned at revisions between tags.

## Before you use an upstream API

- Check units: etendue and calibration-rs use metres, vision-metrology millimetres. Convert in `vg_core::bridge`, with a test.
- Check transform direction, pixel-centre convention and the camera model, including sensor tilt.
- Check that the lockfile still holds one `nalgebra`.
- Check the licence of code, robot assets and model weights.
