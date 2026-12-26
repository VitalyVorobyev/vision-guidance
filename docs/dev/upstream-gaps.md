# Upstream gaps

What the pinned upstream revisions lack for this workspace, and how each gap is bridged here. The overview of the repositories is in [`ECOSYSTEM.md`](../ECOSYSTEM.md), the rules for changing them in [`AGENTS.md`](../../AGENTS.md#sibling-repositories).

## Pins

| Upstream | Pin | Latest release |
|---|---|---|
| `etendue-core`, `-kinematics`, `-scene` | Git `6105807`, the tag `v0.5.0` | 0.5.0 |
| `calib-light-physics` | Git `ad97eff`, version 0.4.0 | 0.4.0 |
| `vision-metrology` | crates.io `=0.5.0` | 0.5.0 |
| `vision-calibration-core` | 1.6.1, the version that `etendue` needs, through `etendue_core::calibration` | 1.6.1 |
| `@vitavision/*` (`lab-ui`) | npm, versions in [`web/package.json`](../../web/package.json) | not checked |

The two Git pins belong together: `calib-light` depends on the same `etendue` revision, and another one would build two copies of `etendue`.

## etendue

Used here: `RobotModel` (URDF, FK, IK, Jacobian, manipulability), `SceneSpec`, `FrameGraph`, `RigLayout` and the re-exported camera model.

| Gap | Bridged by |
|---|---|
| Motion is planned ahead (`compile` gives jerk-limited PTP and straight-line moves, `bake` samples them). There is no actuator that takes a velocity command every step. | `vg_sim::KinematicActuator` |
| `FrameGraph` holds everything except the robot fixed to its parent frame. | `vg-sim` moves the part itself |
| No fast image for a closed loop. Physically based images come from Blender, with defocus, diffraction blur and sensor noise. | tier B renderers in `vg-sim`; `scripts/render_tier_c_blender.py` for tier C |
| Not on crates.io. | Git pin |
| The URDF reader uses `quick-xml` 0.39.4 (`RUSTSEC-2026-0194`, `-0195`). | `deny.toml` exception: it reads only the committed UR5e file |

`etendue-optics` and `etendue-radiometry` hold lens and light-transport formulas: irradiance of a disc, an annulus and a Lambertian polygon (`polygon_irradiance`), Fresnel and GGX reflection, and the EMVA 1288 readout. This workspace does not use them yet.

## calib-light-physics

Used by `Shading::Photometric` for radiometry, materials, lens blur and sensor readout.

| Gap | Bridged by |
|---|---|
| The occlusion hook is boolean; a source behind a soft shadow edge is partly visible. | `mesh_render` evaluates each source separately and scales it |
| The diffuse share per unit of reflectance is not exposed. | recomputed in `mesh_render` from `TargetMaterial` |
| `readout_pixel_emva1288` draws a variable number of random values, so one generator cannot serve several threads. | one `ChaCha8` stream per image row |
| The overhead panel is a set of point sources with an emitter radius. The highlight is widened, but the panel is not an area light. | twice the equal-area radius, which merges the highlights and blurs the mirrored outline. The diffuse part of a true area light exists as `polygon_irradiance`; an integrated specular term does not exist |
| One `cos_theta_cam` serves both vignetting and the ambient view cosine. | the mesh renderer passes `n · wo` |
| Each source is evaluated on its own: about 70 % of the single-thread shading time. | — |

## vision-metrology

Used here: `boundaries_of_mask`, `EdgeTracker` (open and closed priors), `curve`, `LsdDetector`, `fit`, `ShapeMatcher`, `corr::displacement`, `LaserExtractor`, `metric`.

| Gap | Bridged by | Upstream issue |
|---|---|---|
| `metric::CameraModel` has no tilted sensor. | `vg_core::bridge` returns an error | — |
| No import of a laser-plane calibration. | the plane is part of the cell configuration | [#157](https://github.com/VitalyVorobyev/vision-metrology/issues/157) |
| No sparse subpixel point tracker. | `reacquire` uses `corr::displacement` | [#158](https://github.com/VitalyVorobyev/vision-metrology/issues/158) |
| No local 3D tangent, normal or surface geometry. | `vg-perception::laser3d` builds the normal from the stripe and travel directions | [#159](https://github.com/VitalyVorobyev/vision-metrology/issues/159) |

The three issues are conditional: each waits for a consumer that shows the need.

**Open defect upstream:** on image rows without a stripe, the laser extractor of 0.5 can take a visible target for one ([#261](https://github.com/VitalyVorobyev/vision-metrology/issues/261)). The images here show the stripe on a dark background, and `vg-perception::laser3d` scans rows with edge thresholds 0, `max_jump_px` 32 and `min_lead` 3. No scene here has a visible target behind the stripe, so its effect is not measured.

`vision-metrology` works in millimetres and `f32`; all conversions pass through `vg_core::bridge`.

## calibration-rs

Its hand-eye export is imported with the full covariance (`vg_core::HandEyeCalibration`). `vision-geometry` offers P3P, EPnP, DLT, planar pose and RANSAC (`pnp`); no guidance code uses them yet. It exports no laser plane that `vision-metrology` could import.

## lab-ui

No open gap. One trap: with VSM shadows, three.js draws every shadow *receiver* into the shadow map, so a mesh with `receiveShadow` casts a shadow even with `castShadow = false`.
