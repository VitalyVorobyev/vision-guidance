# Existing ecosystem and integration notes

Inspect the current default branches and local checkouts before implementing. The following is based on repository documentation and selected source files, not a build or runtime audit. The upstream APIs may evolve.

| Repository | Reuse / role |
|---|---|
| [etendue](https://github.com/VitalyVorobyev/etendue) | Simulation scene and frames, robot models, FK/IK, Jacobian, jerk-limited trajectories, camera projection, rendering, laser ground truth. |
| [vision-metrology](https://github.com/VitalyVorobyev/vision-metrology) | Subpixel edges, calipers, robust fitting, contours, LSD, shape matching, segmentation, registration, prior-guided bead measurement, metric projection, laser extraction. |
| [calibration-rs](https://github.com/VitalyVorobyev/calibration-rs) | Camera model, calibration, hand-eye, laser planes, parameter covariance, calibration exports and reference pose geometry where applicable. |
| [calib-light](https://github.com/VitalyVorobyev/calib-light) | Radiometry, BRDF, polarization, optical defocus/diffraction and sensor noise; investigate reusable optical operators. |
| [calib-targets-rs](https://github.com/VitalyVorobyev/calib-targets-rs) | Labelled calibration-target detections for reference experiments, verification and known-feature baselines. |
| [ringgrid](https://github.com/VitalyVorobyev/ringgrid) | Subpixel ring detection, stable IDs and photometric refinement for metrology references. |
| [lab-ui](https://github.com/VitalyVorobyev/lab-ui) | React workbench, stage2d, charts, overlays and three.js robot-cell components. |

## etendue: inspect first

- [`etendue-kinematics`](https://github.com/VitalyVorobyev/etendue/blob/main/crates/etendue-kinematics/src/lib.rs) exposes `RobotModel`, FK/IK, TCP Jacobian, manipulability, trajectory compilation and baking. Existing robot assets include UR5e, ABB and igus ReBeL; FAIRINO FR5 is local-only with an unverified flange convention (see [robot documentation](https://github.com/VitalyVorobyev/etendue/blob/main/book/src/robots.md)). Use a supported model initially.
- [`etendue-scene`](https://github.com/VitalyVorobyev/etendue/blob/main/crates/etendue-scene/src/entity.rs) has camera/rig/laser/part entities and parent frame relationships. Reuse these, including camera attachment to `tool0` and external cameras in the world frame.
- [`etendue-synth`](https://github.com/VitalyVorobyev/etendue/blob/main/crates/etendue-synth/src/lib.rs) provides projections, synthetic observations with seeded errors, image remapping, laser synthesis and ground truth. Investigate arbitrary object-edge truth and image providers beyond calibration captures.
- [Rendering documentation](https://github.com/VitalyVorobyev/etendue/blob/main/book/src/rendering.md): Blender Cycles, depth/object-index passes, distortion/tilt remapping, sensor noise. Current documented rendering lacks defocus and vignetting. Avoid duplicating CalibLight's models; verify applicability to non-planar and dynamic scenes.
- Main missing capability to investigate: online incremental execution and observations at arbitrary simulated time, independent moving objects and a fast image provider. Do not confuse the existing closed-loop calibration example with closed-loop motion control.

## vision-metrology: algorithmic gaps to coordinate

See its [module documentation](https://github.com/VitalyVorobyev/vision-metrology/blob/main/crates/vision-metrology/README.md), [roadmap](https://github.com/VitalyVorobyev/vision-metrology/blob/main/docs/dev/roadmap.md) and [scope ADR](https://github.com/VitalyVorobyev/vision-metrology/blob/main/docs/dev/adr/0016-scope-what-we-do-not-build.md).

Previously identified candidate work (verify current issues and implementation before starting):

1. Ordered mask-to-boundary extraction with holes, clipping and topology, followed by native-image refinement.
2. Prior-guided single-boundary tracking using existing calipers, shared min-path and robust smoothing; avoid abusing the two-wall BeadTracker.
3. Reusable metric curve geometry: arc-length sampling, tangents, nearest point, signed offsets and invalid geometry diagnostics.
4. Sparse point tracking research gate: benchmark existing patch registration before adding pyramidal LK or feature selection.
5. Robust pose from externally supplied correspondences: reuse existing solvers, decide ownership before adding a new public API.
6. Calibrated laser stripe to metric 3D profiles, reusing camera/plane geometry.
7. Local 3D tangent and independent surface-normal estimation with observability diagnostics.

Existing issues #73, #89 and #90 cover multi-observation fusion, adaptive measurement placement and metric composition; do not duplicate them. These seven candidate additions were prepared previously, but direct issue creation was rejected by the GitHub integration; check whether they have since been published. The guidance workspace must not wait for all seven to land.

## Compatibility checks

Verify nalgebra versions, metre/mm units, image-centre conventions, transform direction and calibration model support (including tilted sensors) across the actual versions. Etendue's documented geometry uses metres, while vision-metrology's metric module uses millimetres. Use explicit conversion tests. Check whether a shared projection model can be used rather than silently discarding distortion or tilt. Pin reproducible versions or commits for experiments, and verify upstream licenses including pretrained weights and robot assets. Do not require all repositories as direct runtime dependencies: integrate each only where it provides immediate value.

## Upstream Audit (2026-12-03)

Audited local checkouts and published crate/npm registries before bootstrapping `vision-guidance`:

- **`etendue`** (pinned rev `c412a90574de95efd1d8cfc2fd1e78f7bac01d85`): not published on crates.io; consumed via Git. Hard-pins `nalgebra = "0.34"` and `vision-calibration-core = "=1.0.0-rc.1"` (re-exported as `etendue_core::calibration`). `RobotModel` (`from_urdf_str`, `tcp_pose`, `tcp_jacobian`, `manipulability`, `ik`, `link_poses`) and `FrameGraph::resolve` already support per-step incremental queries; `scenario` baking is batch stop-and-shoot and `FrameGraph` does not animate non-robot parts, so `vg-sim` adds incremental actuation, dynamic workpieces, and delayed/lossy observation queues on top.
- **`vision-metrology`** (pinned rev `74faeee364c224157bedd55f5e2b4fac999c64e2`): the guidance geometry track is **already merged on `main`** (PRs through `#169`), including `curve` (`Curve`, `Curve::to_plane`, `Curve::offset`, `OffsetCurve`, `OffsetDefectKind`), `measure::EdgeTracker` (open and closed priors), `segment::boundaries_of_mask`, `fit`, `lsd`, and `metric`. Crates.io `0.2.0` predates `curve`, so we pin the Git commit. `vision-metrology::metric::CameraModel` does not support Scheimpflug sensor tilt; `vg_core::bridge` explicitly rejects tilted sensors rather than silently dropping tilt.
- **`lab-ui`** (`@vitavision/*`): `ui`, `workbench`, `stage2d`, `overlays`, `charts`, `three`, and `three-react` are published on npm and consumed directly by `web/`.
- See [`docs/dev/upstream-gaps.md`](dev/upstream-gaps.md) for full details.

