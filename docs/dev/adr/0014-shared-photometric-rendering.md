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

## Addendum (2026-12-10): energy-conserving materials, panel disks, upstream primitives

Review follow-up of the mesh addendum (`F37`, `SIM-0022`). `calib-light-physics` moved from `d9c4e32a` to `c821bcf0`; the owner authorised extending it instead of copying physics here.

- **Shared with upstream now.** The frame blur is upstream `convolve_separable_aniso_banded` (row bands on the render threads, bit-identical to the serial convolution for any worker count, inline on wasm32); a local banded copy written first was deleted. Energy checks use upstream `TargetMaterial::directional_albedo` (deterministic quadrature, diffuse and specular split). The dielectric coupling is upstream `DiffuseCoupling::FresnelComplement`; brushed steel is upstream `TargetMaterial::brushed_steel_default`. Nothing radiometric is re-derived in `vg-sim`.
- **Materials.** Two of this project's presets reflected more than they received (directional albedo at 0°, 525 nm): `BrushedSteel` was upstream brushed *aluminium* constants with a paint-like diffuse 0.28 (1.055), `MachinedAluminum` had specular scale 1.0 beside diffuse 0.24 (1.162). For a metal the right fix is not a Fresnel-complement diffuse (that is light refracted into the metal and absorbed within its skin depth: almost no diffuse would remain) but an `Independent` diffuse *sheen* of Fresnel-reflected light the finish scatters out of the GGX lobe, `ρ_d ≤ (1 − s) · R(0°)`. `BrushedSteel` is now upstream brushed steel (iron `(n, k)`, Johnson & Christy 1974, `R(0°)` 0.51, `s` 0.85, sheen 0.07); `MachinedAluminum` keeps its `(n, k)` (`R(0°)` 0.923) and roughness 0.14 with `s` 0.9 and sheen 0.09 ≤ 0.092 (albedo 0.920 at 0°). A mesh workpiece of a conductor preset takes the preset's sheen (darker only where the model's albedo is lower), not the model's albedo. Dielectrics built from the Blender convention (model albedo up to one, `F0 = 0.08 · specular`), workpieces, platforms, robot links and the held box, use `FresnelComplement`, as Blender's Principled BSDF weights its diffuse by the transmitted share. `photometric_mesh_materials_conserve_energy` checks every material the mesh model builds from 0° to 85° in 5° steps.
- **Planar scenes unchanged (decision).** The planar renderer uses `PhotometricMaterialPreset::planar_legacy_material`, the old values bit for bit. With the corrected steel the cross-polarised E4 part falls from about 106 to 55 grey levels (table 6.7), `e4_photometric_cross_polarized` moves from 0.4828 to 0.4813 mm and its NEES from 0.0086 to 0.0219, and the planar diagnostics test's contrast assertion fails; `e4_photometric_metallic_glare` still fails to track (2.9209 mm). Those numbers carry ADR 0014's own result, the N = 10 polarisation study and the tier C benchmark (`SIM-0010`, `SIM-0011`), which need their own re-measurement: backlog `F38`.
- **Panel disks (heuristic, not an area light).** Upstream the panel is its 16 stratified samples, each a point source; the emitter radius `r` only widens the GGX lobe (`α_eff = √(α² + (δ/2)²)`, `δ = atan(r / d)`) and the irradiance stays inverse-square, so the energy per sample is kept. Equal-area disks (98 mm) on a square grid cover only π/4 of the panel, and the housing's dome mirrored the 16 samples as separate spots (highlight ripple 22.8 %). The mesh model uses twice that radius (196 mm, `PANEL_DISK_SPREAD`): neighbouring highlights overlap (ripple 2.2 %), at the price of a mirrored panel about one sample spacing blurrier than its true outline. A true area light needs a rectangular source type, polygonal irradiance and an integrated specular term upstream (backlog `F40`, `docs/dev/upstream-gaps.md`).
- **Fixes.** With more than 32 panel samples each sample now takes its nearest shadow light's visibility (half the light shone through shadows with 64). A coarse 4-pixel lattice shades the matte background. Lit and flat output, the planar photometric presets and every golden hash outside `g7_housing_turntable_photometric` are unchanged.
