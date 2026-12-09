# ADR 0014: Shared Photometric Rendering with `calib-light-physics` (`F24`, `F16`)

- **Date:** 2026-12-07
- **Status:** Accepted
- **Related Issues / Items:** `F24` (Phase 3), `F16` (`#68`), `T6` / `R2` (`#62`)

## Context

Prior to Phase 3, `vg-sim` rendered Tier B images via two analytic models (`Shading::Flat` and ADR 0012 `Shading::Lit`). Neither model used calibrated SI radiometry, physical Fresnel/Conductor `(n, k)` microfacet BRDFs, optical polarization filtering, thin-lens Circle-of-Confusion defocus, EMVA 1288 shot/read noise, or robot-arm occlusion and cast shadows (`F16`). Meanwhile, sibling repository `VitalyVorobyev/calib-light` already implemented verified pure-Rust SI radiometry, polarization-aware BRDFs, thin-lens DoF optics, and EMVA 1288 readout, coupled to heavy target-detection and LP dependencies (`calib-targets`, `ringgrid`, `microlp`, `rayon`, `image`) unsuitable for `vg-sim` or `vg-wasm`.

Copying those equations into `vision-guidance` would violate clean ecosystem boundaries and duplicate physics validation.

## Decision

1. **Extract a lightweight shared physics crate in `calib-light`:**
   - Created `crates/calib-light-physics` (`VitalyVorobyev/calib-light#18`, pinned at `d9c4e32a0ae15a95e23780001ed8a190f4ceadc0`) containing only pure-Rust physics modules: `units`, `error`, `geometry`, `material`, `camera`, `source`, `radiometry`, and single-threaded `wasm32`-safe `sensor` primitives (`readout_pixel_emva1288`, `build_1d_psf_kernel`, `convolve_separable_aniso_serial`).
   - Dependencies are strictly `nalgebra = "0.34"`, `serde`, `thiserror`, and `rand = { version = "0.10", default-features = false }` (zero `getrandom`, zero `rayon`, zero `image`, zero target detectors). `calib-light-core` re-exports all modules transparently with zero breaking changes.
   - Generalize `source_irradiance_at_with_occluder_fn` and `evaluate_surface_electrons_with_occluder_fn` so robot workcells supply custom world-frame segment occlusion callbacks.

2. **Add additive `Shading::Photometric` to `vg-sim` (`PhotometricConfig`):**
   - Preserve `Shading::Lit` (default) and `Shading::Flat` **100% bit-identical** so all M1/M2/Stereo/L1 regression gates remain invariant.
   - Back `Shading::Photometric` with `calib_light_physics`:
     - **Materials:** `BrushedSteel`, `MachinedAluminum` (Conductor `(n, k)` Fresnel + GGX), `AnodizedDark`, `CeramicMatte`, and `GlossyGlass`.
     - **SI Light Rigs:** `OverheadPanel` (stratified from `CellRenderContext::light_samples()`), `CoaxialRing` (8 wrist/camera-mounted coaxial emitters), and `LowAngleDarkfield` (12 perimeter grazing emitters).
     - **Polarization:** `Unpolarized`, `CrossPolarized` (`LinearVertical` emitter / `LinearHorizontal` analyzer), and `ParallelPolarized`.
     - **Thin-Lens DoF & EMVA 1288 Sensor:** `CameraSpec::effective_psf_aniso_px` -> `convolve_separable_aniso_serial`, followed by `readout_pixel_emva1288` driven by `DeterministicRng::inner_mut()` (`ChaCha8Rng`, zero OS entropy).
   - **UR5e Arm Link Occlusion & Cast Shadows (`F16`):** `build_ur5e_arm_capsules(&cell.link_poses_world(&q))` builds physical link capsules (`upper_arm`, `forearm`, `wrist_body`, `end_effector`). Rays intersect visible arm capsules (`t` before plane, skipping capsules within `radius + 0.06 m` of camera center so wrist cameras never self-occlude) and block LED shadow segments via `evaluate_surface_electrons_with_occluder_fn`.

3. **Evidence Tier Discipline (ADR 0008):**
   - `Shading::Photometric` upgrades synthetic image fidelity **within Tier B** (`SyntheticImage`) using real physical optics/BRDF/sensor equations, not multi-bounce global illumination or CAD ray-traced scenes. Offline Blender Cycles path tracing remains **Tier C (`PhysicallyRendered`)**, delivered separately under `R2`/`T6`.

## Consequences

- Shared single source of truth for SI radiometry, BRDF/Fresnel polarization, and EMVA 1288 sensor noise across both repositories (`nalgebra v0.34.2`, `wasm32`-clean).
- Unpolarized coaxial ring light on brushed steel saturates 86.6% of metal pixels (`138.5k e-`, 0.0% tracking coverage), whereas switching strictly the polarizer to `CrossPolarized` on the identical cell cuts specular photo-electrons by 92% (`11.1k e-`) and restores closed-loop UR5e tracking (`e4_photometric_cross_polarized`).
- Existing `Shading::Lit` and `Shading::Flat` baselines and `vg-wasm` demos remain unaffected.

## Addendum (2026-12-09): photometric shading of mesh scenes

`Shading::Photometric` now also drives the G7 mesh renderer (`vg_sim::mesh_render`, its `mesh_photometric` module); before, G7 accepted only `Shading::Lit`.

- **Same physics, one geometry pass.** Visibility, normals and sub-sample silhouettes are the lit model's (ADR 0012 addendum). Each shaded point is evaluated with `evaluate_surface_electrons_with_occluder_fn` per source of the configured rig, then the frame goes through `effective_psf_aniso_px` + `convolve_separable_aniso_serial` (one PSF for the frame, at the first workpiece's depth) and `readout_pixel_emva1288`. No radiometric equation is re-implemented; the local additions (per-source fractional visibility, per-row readout streams, equal-area panel disks) are listed in `docs/dev/upstream-gaps.md`.
- **Materials.** A workpiece keeps its model albedo. `PhotometricConfig::object_material` (optional, not serialised when unset, so existing configs and hashes are unchanged) replaces the BRDF by a preset (conductor `(n, k)`, GGX); without it each model material becomes a Blender-convention dielectric (`F0 = 0.08 · specular`, `α = roughness²`). Platforms are matte; robot links and the held box are dielectrics from their `OccluderSurface`; table and floor use `table_material`.
- **Shadows.** The lit model's 2 mm masks shade the tabletop and the platform tops, now per panel sample. Workpiece faces read one shadow map (`vg_core::DepthRaster`) per panel sample, cast by every workpiece's tracker mesh and the platforms: self-shadowing and object-to-object shadows. The robot's capsules and box shadow per sample. Shadows exist for the overhead panel rig only.
- **Determinism.** The readout draws from one `ChaCha8` stream per row, forked in row order, so frames are identical for every thread count. Lit and flat output, golden log hashes, preset JSON and every existing regression entry are unchanged.
- **Tier.** Still tier B (ADR 0008): no interreflection, no area-light integration beyond 16 samples, no textures beyond the table's albedo map, no lens flare, rolling shutter or colour.
