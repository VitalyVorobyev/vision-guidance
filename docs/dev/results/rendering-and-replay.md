# Photometric rendering, tier C and replay

Measured results, moved unchanged from `docs/dev/status.md` on 2026-12-22. Tiers are defined in [ADR 0008](../adr/0008-fidelity-vocabulary.md); the current state and the known limitations are in [`status.md`](../status.md).

## PR #10 Active Viewpoint (removed), Replay Ingestion Path & Log Comparison Contract

| Scenario / Check | Tier | Kind of evidence | Seed | Cross-Track RMS (mm) | Result | Notes |
|---|---|---|---:|---:|---:|---|
| `e4_active_glare_avoidance` (fixed view) — *scenario removed; the scene is now `e4_specular_glare`* | B | closed-loop simulation | 505 | 0.723 | quality `0.422` | Fixed perpendicular view under directional specular lobes (`360 DN` peak), with the `CovarianceAware` policy of that preset. Last measurement, kept as history |
| `e4_active_glare_avoidance` (`GlareTiltController`) — *removed* | B | closed-loop simulation | 505 | 0.788 | quality `0.426` | Fixed-azimuth glare tilt (`relax_rate_rad_s = 0.12`, `H19`); **0.065 mm worse** on seed 505. Last measurement, kept as history |
| Replay of `e4_eye_in_hand_contour_follow` frames (15 PNG) | B | **synthetic replay** (ingestion-path test) | 401 | 0.179 | `15/15` usable | Sets `assumed_world_se3_{cam,tcp}` separately with `has_ground_truth_poses` (`H18`). No tier C/R data |
| Log comparison (`compare_desktop_vs_device`) | — | **contract self-test** | — | — | accepts small / rejects large differences | Desktop log vs perturbed copy of itself. Not device parity: no embedded run exists. Removed on 2026-12-24 |

Commands: replay and log comparison `cargo test --release -p vg-eval --test replay -- --nocapture` (renamed from `active_view_and_replay`). The two active-view rows came from that test and from `vg-cli study active-view`, both removed on 2026-12-08 with the controller.

**`N = 30` active-viewpoint statistical refutation — closed, negative, code removed 2026-12-08** (`vg-cli study active-view --seeds 30 --base-seed 505 --shading lit`, release, 154.8 s total wall; the command and `GlareTiltController` no longer exist, the code is in git history):

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) | Wall (s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `fixed_view` | 30/30 (91.7%) | **0.702** [0.696, 0.708] | 2.25 | 0.236 | 0.005 | 464.4 | 1.515 | 73.4 [71.6, 75.2] | 79.05 |
| `active_view` | 29/30 (86.4%) | 0.756 [0.718, 0.793] | 2.76 | 0.220 | 0.005 | 794.7 | 1.996 | 64.6 [62.6, 66.5] | 75.78 |

- **`active_view vs fixed_view` (`N = 30`):** `GlareTiltController` wins only **5/30 seeds** (`p = 0.0003`, two-sided exact sign test), mean margin **−0.054 mm** (95% CI `[−0.092, −0.016]`), with higher jerk (`794.7` vs `464.4`) and lower 95% coverage (`64.6%` vs `73.4%`). Fixed perpendicular view is statistically significantly better under `Shading::Lit` (`F17`). **Decision (`SIM-0015`):** the controller made results worse, so it was removed; the glare scene is kept as the fixed-view regression preset `e4_specular_glare`, and view diversity under glare is served by passive wrist stereo (`stereo-glare` study above).

## Shared Photometric Rendering & Coaxial Glare Suppression (Phase 3a/3b, ADR 0014, Tier B `Shading::Photometric`)

Backed by shared `calib-light-physics` (`VitalyVorobyev/calib-light#18`, `d9c4e32a`): `BrushedSteel` workpiece (`AnodizedDark` table) illuminated by a `0.85 W` `CoaxialRing` rig at `2.0 ms` exposure, `f/4.0`, `0.35 m` focus, with thin-lens DoF PSF, EMVA 1288 shot/read noise (IMX287 `33 ke-` full well), and UR5e `ArmCapsule` cast shadows & occlusion (`F16`).

- **Material caveat (2026-12-10, backlog `F38`):** the planar renderer keeps the metal values these numbers were measured with (`PhotometricMaterialPreset::planar_legacy_material`): this `BrushedSteel` is upstream brushed *aluminium* constants with diffuse 0.28 and reflects 1.055 of the light it receives at 0° (525 nm), which the energy check of the mesh model rejects. With the corrected steel (iron, sheen 0.07; measured 2026-12-10, not adopted) the cross-polarised part reads about 55 instead of 106 grey levels (table 6.7), `e4_photometric_cross_polarized` gives 0.4813 instead of 0.4828 mm (NEES 0.0219 instead of 0.0086) and the unpolarised preset still fails (2.9209 mm). The numbers below stand for the legacy material until `F38` re-measures them.

- **Single-seed radiometric check (`seed = 407`, E4 EIH initial pose + closed-loop `vg-cli compare`):**
  - `e4_photometric_metallic_glare` (`Unpolarized`): `138,509 e-` mean specular photo-electrons on part (`86.6%` saturated pixels, `247.1 DN` mean part vs `14.8 DN` table) -> glare overwhelms `EdgeTracker` (`0.0%` coverage, `progress = 0.004`, `hold_fraction = 0.111`, safe `Stopped`, `2.9209 mm` RMS, `wall = 7.99 s`).
  - `e4_photometric_cross_polarized` (`CrossPolarized`, exact same `0.85 W` cell): **`11,081 e-` specular photo-electrons (`-92%`)**, `7.8%` saturation (`106.1 DN` part vs `6.8 DN` table) -> **`99.6%` coverage**, `0.4828 mm` cross-track RMS (`2.90°` yaw RMS, `0.2434 mm` final pos, `progress = 0.302`, **`6.05×` lower RMS**, `wall = 7.92 s`, passes `< 0.55 mm` / `< 4.0°` gates).
- **`N = 10` paired study** (`vg-cli study photometric-polarization --seeds 10 --shading photometric --fixed-scene`, release, 2026-12-23; progress is the [travel of the tool](contour.md#progress-is-the-true-travel-2026-12-22-tier-b)). The NEES was 0.015 in the first run of this study; the new scoring does not touch it, and the cause was not examined.

| Arm | Pass (LB95%) | CT RMS mean [95% CI] (mm) | Yaw RMS (°) | Progress | Hold frac | Jerk (rad/s³) | NEES | Lat Cov95 [95% CI] (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `unpolarized` | 10/10 (78.7%) | 2.916 [2.912, 2.920] | 0.38 | 0.004 | 0.111 | 0.0 | — | — |
| `cross_polarized` | 10/10 (78.7%) | **0.480** [0.479, 0.481] | 2.92 | **0.302** | **0.004** | 459.4 | 0.009 | 100.0 [99.6, 100.0] |

- **`cross_polarized vs unpolarized` (`N = 10`):** Cross-polarization wins **10/10 seeds** (two-sided exact sign test `p = 0.0020`), mean margin **+2.436 mm** (95% CI `[+2.432, +2.441] mm`).
- **With a new part, pose and glare per seed (`N = 20`, 2026-12-22):** cross-polarisation tracks in 20 of 20 scenes with 0.340 mm mean RMS; without it no run starts ([contour.md](contour.md), S5).

## Offline Blender 5.2.2 LTS Cycles Tier C vs. Tier B Benchmark (`R2` / `T6`, `SIM-0011`)

Exported 15 frames (`t = 0.0..4.21 s`, `stride = 30`, `seed = 401`) from `e4_eye_in_hand_contour_follow` via `vg-cli export-blender`, rendered in `scripts/render_tier_c_blender.py` (`Blender 5.2.2 LTS`, `CYCLES`, `64 spp`, `METAL` GPU on Apple M4 Pro, `18.12 s` total, `340 KB` committed in `assets/datasets/e4_tier_c_cycles/`, `7` UR5e `.glb` links, `view_transform = Raw`, padded inverse Brown-Conrady5 warp with `0.0001 px` frame-0 vertex alignment error), and replayed identically through `vg-cli replay-dataset --compare`:

| Dataset / Fidelity Tier | Renderer | Coverage | Mean Perc. Err (mm) | Delta vs. Tier C | CT RMS (mm) | Notes |
|---|---|---:|---:|---:|---:|---|
| `tier_b_lit` (`SyntheticImage`) | `vg-sim` Lit | 100.0% (`15/15`) | 0.072 | −0.055 mm | 0.5008 | Crisp step edge; analytical Phong shading |
| `tier_b_photometric` (`SyntheticImage`) | `vg-sim` + `calib-light-physics` (`CrossPolarized`) | 100.0% (`15/15`) | 0.053 | −0.036 mm | 0.5008 | Closer to Cycles (`delta = −0.036 mm`) |
| `e4_tier_c_cycles` (`PhysicallyRendered`) | Blender `5.2.2 LTS` Cycles (`64 spp`, `METAL`) | **100.0%** (`15/15`) | **0.017** | — | **0.5008** | Linear `Raw` CMOS (`9..216 DN`, `0%` clipped); `crates/vg-studies/tests/tier_c_replay.rs` runs in CI without Blender |

**Coverage limit (2026-12-23).** The camera path of a replay is given, so its cross-track error does not depend on the images. One real frame and two grey ones passed with 0.026 mm at 33 % coverage. Every replay now needs a usable observation in at least 85 % of its frames, unless its manifest sets another limit. The 85 % are the coverage that the test of this dataset already asked for. The three rows above have 100 %.

## Corrected photometric physics (`C29`, 2026-12-22)

`calib-light-physics` moves from `c821bcf0` to `cd2021c1`. Its formulas now come from etendue's leaf crates. What changes for the scenes here:

- **Masking.** Smith's masking function for GGX replaces Schlick's approximation with `k = (α + 1)² / 8`. That form darkens smooth surfaces too much. The specular lobe gets brighter by 4 % at 30° incidence and view, 11 % at 45°, 28 % at 60° and 88 % at 75° (roughness 0.14).
- **Dielectric Fresnel.** The exact formula replaces Schlick's: up to 27 % more at 60° for `F0 = 0.04`, no change at normal incidence. Conductors already used the exact formula.
- **Lens blur, readout and irradiance** come from `etendue-optics` and `etendue-radiometry`. No change of the formulas is known, small numerical differences are possible.

**Expectation, stated before the first run:**

1. Only the four photometric presets change: `e4_harsh_photometric`, `e4_photometric_metallic_glare`, `e4_photometric_cross_polarized` and `g7_housing_turntable_photometric`. Every other golden hash stays identical.
2. The planar presets look almost straight down (incidence below 30°), so they barely move: cross-track RMS within ±10 % of 0.474 and 0.483 mm, both gates pass. The glare preset still ends in its declared safe stop.
3. The housing is seen at about 45°. Its metal faces get brighter by 10 to 25 %. It still locks on at once and is never lost; follow RMS within ±10 % of 0.173 mm, estimate within ±20 % of 0.110 mm and 0.080°.
4. `study g7-photometric --seeds 12`: `photometric` still measures position better than `lit` in at least 10 of 12 pairs, and its mean stays within ±20 % of 0.113 mm.

**Result** (release, 2026-12-22, aarch64-macos):

| Metric | Before | After |
|---|---:|---:|
| `e4_photometric_cross_polarized`: cross-track RMS | 0.4828 mm | 0.4827 mm |
| `e4_photometric_cross_polarized`: yaw RMS | 2.901° | 2.902° |
| `e4_photometric_metallic_glare` | safe stop, 0 % coverage | the same |
| `g7_housing_turntable_photometric`: follow RMS | 0.1733 mm / 0.2046° | 0.1722 mm / 0.2043° |
| `g7_housing_turntable_photometric`: estimate RMS | 0.1096 mm / 0.0797° | 0.1090 mm / 0.0786° |
| `g7_housing_turntable_photometric`: NEES | 0.188 | 0.184 |
| Aluminium housing, electrons per pixel, mean / median | 23,036 / 3,947 | 23,166 / 3,994 |

1. **Held, with a mistake in the list.** Three presets changed, not four: `e4_harsh_photometric` uses the lit renderer in spite of its name. The other 49 golden hashes are identical, also under the newer `etendue` revision.
2. **Held.** Both planar presets moved by less than 0.1 %.
3. **Tracking held, brightness did not.** The housing gets 0.6 % brighter on average (median 1.2 %), not 10 to 25 %. The estimate used the masking change at one face angle; most of the light in this view comes from faces where incidence and view are close to the normal, and from diffuse reflection.
4. **Held.** In `study g7-photometric --seeds 12` the photometric model measures position better than the lit one in 12 of 12 pairs, mean 0.112 mm (0.113 mm before) against 0.158 mm. Its rotation is still worse in 12 of 12 pairs (0.079° against 0.057°). The follow error does not differ clearly (9 of 12, p = 0.15). No frame was lost after lock-on.

Two changes were not foreseen. The exposure now follows the lens's focus setting; before, it used the depth of each target point. The lens blur is weaker out of focus, because `calib-light` replaced its model.

**What this means.** The conclusions of `SIM-0022` do not depend on the masking approximation that `calib-light` corrected.

## Replays and exports state only what they know (2026-12-23)

- A dataset replay reported a stand-off and a rotation error of 0 that nobody had measured. Both, and the stand-off RMS of the summary, are now absent, and a gate on an absent value fails. No number in this file changes.
- `vg-cli export-blender` refuses a scenario with a joint bias or repeatability. It draws the arm at the logged encoder angles, which are then not the true ones. The export of this file has neither.
