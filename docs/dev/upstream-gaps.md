# Audited Upstream Gaps & Coordination Notes

Audit conducted 2026-12-03 against local checkouts and published registries; the `vision-metrology` gap list was re-checked against the pinned revision on 2026-12-05 when it was merged in from `docs/ECOSYSTEM.md`. **Do not modify upstream checkouts or open issues without explicit authorization.**

> **Stale (2026-12-22).** The pins below trail upstream: `etendue` by 223 commits (v0.4.0), `vision-metrology` by 18 (0.4.1, on crates.io), `calib-light` by 17 (v0.3.0), and `calibration-rs` is at 1.6.0, not rc.3. This page is rewritten with the pin update (`C28`).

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
- **Local resolution in `vision-guidance`**: `vg-sim` reuses `RobotModel`, `SceneSpec`, and `FrameGraph` directly, adding `KinematicActuator`, `DynamicObject`, `ObservationQueue`, and a fast SDF-based tier B rasterizer without forking `etendue` internals.

## 2. `vision-metrology` (`74faeee364c224157bedd55f5e2b4fac999c64e2`)

- **Finding**: the candidate-work list that used to live in `docs/ECOSYSTEM.md` predated the December 3 merges. At the pinned revision `vision-metrology` already provides most of it:
  - `segment::boundaries_of_mask` (with `LoopKind::Outer`/`Hole` and `is_clipped()`).
  - `measure::EdgeTracker` supporting both open and closed priors (PR `#168`).
  - `curve` module (`Curve`, `Curve::to_plane`, `Curve::offset`, `OffsetCurve`, `OffsetDefectKind`, `Curve::nearest`, `Curve::frames`) (PR `#167`).
  - `lsd::LsdDetector`, `fit::{fit_line, fit_circle, fit_rigid, fit_similarity}`, `metric::{CameraModel, Pose3, Plane3, pixel_to_plane}`.
- **Gaps observed**:
  1. Published crates.io `0.2.0` predates `curve` and closed-prior `EdgeTracker`, so `vision-guidance` pins `main` via Git rev.
  2. `vision-metrology::metric::CameraModel` models `PinholeIntrinsics` + `BrownConrady5` (`f32` storage, `f64` accumulation in mm) without Scheimpflug sensor tilt (`SensorParams::Scheimpflug`).
  3. No 3D curve type and no surface-normal estimation. Upstream stops at the metric laser profile (`metric::laser_line_to_profile`). E5 is implemented on top of it: `vg-perception::laser3d` computes the seam point, the travel tangent and a sign-continuous normal locally (the normal is built from the stripe direction and the travel tangent, not from an independent surface fit). Candidate to upstream once the formulation settles.
  4. No sparse point tracker (pyramidal LK or similar). `corr::displacement` (patch registration) is what `vg-perception::reacquire` uses for local recovery.
- **Local resolution**: `vg_core::bridge` enforces unit conversion (`m -> mm`), bridges `nalgebra 0.34` (`etendue`/`calibration-rs`) to `vision-metrology`'s resolved `nalgebra 0.35` (`Vec3f` / `Isometry3f`), and rejects unsupported tilt/distortion models explicitly.

### Candidate-work list (merged from `docs/ECOSYSTEM.md`, checked against the pinned revision on 2026-12-05)

This is the single list of `vision-metrology` gaps relevant to guidance. Verified by reading the pinned checkout's public API; nothing was built or changed upstream.

| # | Candidate addition (as originally listed) | State at the pinned revision | Used here |
|---:|---|---|---|
| 1 | Ordered mask-to-boundary extraction with holes, clipping and topology, then native-image refinement | **Present**: `segment::boundaries_of_mask` (`LoopKind`, `is_clipped()`), refinement via `measure::EdgeTracker` | `vg-perception::external`, `prior` |
| 2 | Prior-guided single-boundary tracking | **Present**: `measure::EdgeTracker`, open and closed priors | `external`, `eye_in_hand`, `prior` |
| 3 | Metric curve geometry: arc-length sampling, tangents, nearest point, signed offsets, defect diagnostics | **Present**: `curve::{Curve, OffsetCurve, OffsetDefectKind}` | everywhere a path is built |
| 4 | Sparse point tracking research gate | **Absent** (no LK / feature tracker). `corr::displacement` exists | `reacquire` uses `corr::displacement`; a point tracker is a roadmap track 3 candidate |
| 5 | Robust pose from supplied correspondences | **Partly present**: `fit::{fit_rigid, fit_similarity}` (planar). No 6D pose-from-correspondence API | `matching::ShapeMatcher` is used for global relocalization instead |
| 6 | Calibrated laser stripe to metric 3D profiles | **Present**: `laser::LaserExtractor`, `metric::laser_line_to_profile` | `vg-perception::laser3d` |
| 7 | Local 3D tangent and independent surface-normal estimation with observability diagnostics | **Absent** upstream; a narrow local version lives in `vg-perception::laser3d` | E5 |

Upstream issues #73, #89 and #90 (multi-observation fusion, adaptive measurement placement, metric composition) were named in the original list as existing and not to be duplicated; their current state was not re-checked.

## 3. `calibration-rs` (`v1.0.0-rc.1` via `etendue` vs `v1.0.0-rc.3` on crates.io)

- `etendue` hard-pins `vision-calibration-core = "=1.0.0-rc.1"`. Pulling `1.0.0-rc.3` directly in `vision-guidance` would duplicate `vision-calibration-core` types and break calls into `etendue-scene` / `etendue-core`. We strictly consume `etendue_core::calibration` across `vision-guidance`.

## 4. `lab-ui` (`@vitavision/*`)

- `@vitavision/ui`, `@vitavision/workbench`, `@vitavision/stage2d`, `@vitavision/overlays`, `@vitavision/charts`, `@vitavision/three`, and `@vitavision/three-react` are all published on npm and ready to consume directly in `web/`.
- **Lit scenes (lab-ui PR #158, minor release).** The Studio's lit workcell needs opt-in options that lab-ui did not have:
  - `SceneCanvas`: `lighting="none"`, `shadows` (`"soft"` = VSM), `environment="room"` (a PMREM-filtered `RoomEnvironment`, nothing fetched), `background`, `toneMapping` and `exposure`;
  - `Robot`: `materials="source"` (the glTF colours), `castShadow` / `receiveShadow` and a `decorate` hook;
  - `@vitavision/three`: `setShadowFlags` and `createRoomEnvironment`.
  
  Defaults reproduce the earlier look. Released in `@vitavision/three` / `three-react` 0.3.0, which `web/` uses.
  
  Gotcha worth documenting upstream: with VSM shadows three.js also draws every shadow *receiver* into the shadow map, so a mesh with `receiveShadow` casts a shadow even with `castShadow = false`.

## 5. `calib-light` / `calib-light-physics` (`c821bcf0c090bada90763dcf140071b1b068f73e`, since 2026-12-10; `d9c4e32a` before)

- **Shared extraction (`calib-light#18`, 2026-12-07):** Instead of duplicating physical radiometry, BRDF/Fresnel polarization, thin-lens DoF optics, and EMVA 1288 readout in `vg-sim`, pure-Rust physics modules were extracted into `crates/calib-light-physics` inside `VitalyVorobyev/calib-light` (depending strictly on `nalgebra = "0.34"`, `serde`, `thiserror`, and `rand` with `default-features = false` — zero `calib-targets`, `ringgrid`, `microlp`, `rayon`, `image`, or `getrandom`).
- **Generalized occlusion hooks:** `source_irradiance_at_with_occluder_fn` and `evaluate_surface_electrons_with_occluder_fn` accept world-frame segment occlusion closures so `vg-sim::photometric` injects UR5e arm link capsules (`F16`) cleanly without upstream coupling to `etendue`.
- **Re-exports & `wasm32` safety:** `calib-light-core` re-exports every physics module transparently, and `vg-wasm` compiles cleanly (the banded convolution runs inline on wasm32).
- **Moved upstream (`c821bcf0`, 2026-12-10, authorised extension):** `convolve_separable_aniso_banded` (row-banded PSF convolution on scoped threads, bit-identical to the serial one; the mesh renderer's local copy was deleted); `DiffuseCoupling::FresnelComplement` with the new `TargetMaterial::diffuse_coupling` field (default `Independent`, serde-skipped, legacy bit for bit); `TargetMaterial::directional_albedo` (energy check, used by `photometric_mesh_materials_conserve_energy`) and `diffuse_coupling_factor`; `TargetMaterial::brushed_steel_default` (iron `(n, k)`, sheen bounded by `(1 − s) · R(0°)`). The energy problem found was in this project's presets, not upstream's (ADR 0014 addendum 2026-12-10).
- **Gaps met by the photometric mesh renderer (2026-12-09, implemented locally in `vg-sim`, upstream unchanged):**
  - *Fractional (soft) per-source visibility.* `evaluate_surface_electrons_with_occluder_fn` takes a boolean `is_occluded(p_src, p)`; a source seen through a filtered shadow-map edge is partly lit. `vg-sim::mesh_render` calls it once per source (one-element slice) and scales each result by its visibility. A `visibility(p_src, p) -> f64` hook would make that one call.
  - *Separate diffuse share per unit reflectance.* The mesh renderer interpolates the diffuse irradiance between lattice pixels and re-applies each pixel's reflectance, which needs the reflectance the upstream mix uses (`w · ρ_white + (1 − w) · ρ_black`); it is recomputed locally from `TargetMaterial` in the same way. An upstream accessor would keep the two in step.
  - *Parallel deterministic readout.* `readout_pixel_emva1288` draws a data-dependent number of variates (Knuth Poisson below 30 e⁻), so one generator over the frame cannot be split across threads. `vg-sim` forks one `ChaCha8` stream per image row from the frame generator in row order and reads rows out in parallel (wasm32: one thread). An upstream `readout_rows` with per-row streams would serve both repositories.
  - *Panel as an area emitter (remaining gap, upstream candidate, backlog `F40`).* `resolve_photometric_sources` gives each panel sample a 25 mm emitter radius, and upstream uses the emitter radius only to widen the GGX lobe (`α_eff = √(α² + (δ/2)²)`, `δ = atan(r / d)`); the irradiance stays that of a point source (inverse-square), so the energy per sample is kept. Equal-area disks (about 98 mm for 16 samples) on a square grid cover only π/4 of the panel, and a convex glossy face mirrored the 16 samples as separate spots (highlight ripple 22.8 % on the housing's dome). The mesh renderer uses twice the equal-area radius (about 196 mm): neighbouring highlights overlap (ripple 2.2 %), at the price of a mirrored panel about one sample spacing blurrier than its true outline. A true area light needs, upstream, a rectangular source type, polygonal irradiance (the form factor of the rectangle, with the cosine at both ends) and an integrated specular term (for example linearly transformed cosines over the rectangle) instead of point samples.
  - *One cosine for two jobs (upstream candidate).* `evaluate_surface_electrons_with_occluder_fn` takes a single `cos_theta_cam`, passed to the electrons callback (the camera's off-axis cosine, for vignetting) and used in the ambient term as the view cosine of `diffuse_coupling_factor` and `cover_double_pass_transmittance`. With the off-axis cosine a Fresnel-complement dielectric at grazing view got 2.4 times its ambient (`n · wo = 0.1`, specular 0.4). The mesh renderer passes `n · wo` and ignores the callback argument; the planar renderer passes the off-axis cosine, which affects no preset (independent-coupled materials; no preset uses the layered `GlossyGlass`). Separate arguments (or deriving the view cosine from `n` and `wo`, which the function already has) would remove the trap.
  - *Batched BRDF over sources (cost, backlog `F39`).* About 70 % of the single-thread photometric shading time is the per-source upstream BRDF evaluation (16 calls per point). A batch or SIMD evaluation over sources would be the next speed-up.
