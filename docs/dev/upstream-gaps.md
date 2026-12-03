# Audited Upstream Gaps & Coordination Notes

Audit conducted 2026-12-03 against local checkouts and published registries. **Do not modify upstream checkouts or open issues without explicit authorization.**

## 1. `etendue` (`c412a90574de95efd1d8cfc2fd1e78f7bac01d85`)

- **What already works well for online guidance**:
  - `etendue-kinematics::RobotModel` (`from_urdf_str`, `tcp_pose`, `tcp_jacobian`, `manipulability`, `ik`, `link_poses`, `active_joints`, `check_q`) runs deterministically per step with `libm` transcendentals and in-order `J·J^T` summation.
  - `etendue-scene::FrameGraph::resolve` resolves the full attachment tree incrementally given per-link poses.
  - `etendue-core::calibration` re-exports `vision-calibration-core` (`=1.0.0-rc.1`) on `nalgebra = "0.34"`.
- **Gaps observed**:
  1. `etendue-kinematics::scenario` (`compile`, `bake`) is offline stop-and-shoot trajectory baking; it does not expose a stateful step-by-step velocity/acceleration-bounded kinematic actuator.
  2. `etendue-scene::FrameGraph` assumes non-robot entities (workpieces, fixtures) are rigidly fixed to their parent frame; moving an independent workpiece requires updating poses externally or adding dynamic entity support.
  3. `etendue-synth` targets calibration boards and laser stripes rather than arbitrary procedural planar contours or fast low-latency grayscale silhouette/edge rendering for closed-loop CI.
  4. Not yet published on crates.io (consumed via pinned Git revision).
- **Local resolution in `vision-guidance`**: `vg-sim` reuses `RobotModel`, `SceneSpec`, and `FrameGraph` directly, adding `KinematicActuator`, `DynamicObject`, `ObservationQueue`, and a fast SDF-based Mode B rasterizer without forking `etendue` internals.

## 2. `vision-metrology` (`74faeee364c224157bedd55f5e2b4fac999c64e2`)

- **Surprising finding**: Contrary to `docs/ECOSYSTEM.md` (written prior to Dec 3 merges), `vision-metrology` `main` has **already completed the guidance geometry track**:
  - `segment::boundaries_of_mask` (with `LoopKind::Outer`/`Hole` and `is_clipped()`).
  - `measure::EdgeTracker` supporting both open and closed priors (PR `#168`).
  - `curve` module (`Curve`, `Curve::to_plane`, `Curve::offset`, `OffsetCurve`, `OffsetDefectKind`, `Curve::nearest`, `Curve::frames`) (PR `#167`).
  - `lsd::LsdDetector`, `fit::{fit_line, fit_circle, fit_rigid, fit_similarity}`, `metric::{CameraModel, Pose3, Plane3, pixel_to_plane}`.
- **Gaps observed**:
  1. Published crates.io `0.2.0` predates `curve` and closed-prior `EdgeTracker`, so `vision-guidance` pins `main` via Git rev.
  2. `vision-metrology::metric::CameraModel` models `PinholeIntrinsics` + `BrownConrady5` (`f32` storage, `f64` accumulation in mm) without Scheimpflug sensor tilt (`SensorParams::Scheimpflug`).
  3. No 3D curve / independent surface-normal estimation yet (deferred to E5).
- **Local resolution**: `vg_core::bridge` enforces unit conversion (`m -> mm`), bridges `nalgebra 0.34` (`etendue`/`calibration-rs`) to `vision-metrology`'s resolved `nalgebra 0.35` (`Vec3f` / `Isometry3f`), and rejects unsupported tilt/distortion models explicitly.

## 3. `calibration-rs` (`v1.0.0-rc.1` via `etendue` vs `v1.0.0-rc.3` on crates.io)

- `etendue` hard-pins `vision-calibration-core = "=1.0.0-rc.1"`. Pulling `1.0.0-rc.3` directly in `vision-guidance` would duplicate `vision-calibration-core` types and break calls into `etendue-scene` / `etendue-core`. We strictly consume `etendue_core::calibration` across `vision-guidance`.

## 4. `lab-ui` (`@vitavision/*`)

- `@vitavision/ui`, `@vitavision/workbench`, `@vitavision/stage2d`, `@vitavision/overlays`, `@vitavision/charts`, `@vitavision/three`, and `@vitavision/three-react` are all published on npm and ready to consume directly in `web/`.
