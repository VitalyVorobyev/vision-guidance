# ADR 0012: Lit cell sensor model for tier B

- **Status**: Accepted
- **Date**: 2026-12-06
- **Amends**: [ADR 0004](0004-fast-image-synthesis-and-metrology-pipeline.md)

## Context

Until now the tier B rasteriser drew the part as one flat grey level on an infinite plane of another (42 / 192 DN), with a linear brightness ramp, optional sine texture, glare spots and noise. It had no light, no tabletop, no part thickness. The Studio's 3D view could not show the same cell: its table was smaller than the external camera's footprint, and nothing in it corresponded to the image's grey levels.

## Decision

1. **One cell appearance** (`vg_sim::appearance::CellAppearance`): an overhead rectangular Lambertian panel light (0.8 × 0.6 m, 1.3 m above the table, offset +0.18 m in table Y), room ambient (25 % of the irradiance at the table centre), a matte tabletop with seeded grain and faint short scratches, and a brushed-metal part 3 mm thick with an anisotropic GGX highlight. The Studio draws the same light, table texture and part.
2. **Geometry contract**: the work plane is table-frame `z = 0` and is the part's **top face**, so perception's plane is unchanged. The tabletop is at `z = -thickness`. The table is finite (`TABLE_TOP_SIZE_M = 0.60 × 0.50 m`, covering the external camera's view with at least 20 mm margin, tested) and stands on a floor at world `z = -0.75 m`; the robot stands on a pedestal of that height.
3. **Shading** (`raster::Shading::Lit`, the default; `vg_sim::lighting::CellRenderContext`):
   - per pixel the ray meets the top plane, the tabletop and the floor; the existing erf edge blur splits the pixel between top face, side wall and tabletop;
   - direct light on horizontal surfaces is Lambert's exact contour integral of the panel; side walls use a 4 × 4 stratified panel sampling;
   - the tabletop gets the part's soft shadow (same 16 panel samples, evaluated only within the shadow's reach of an edge) and contact ambient occlusion;
   - the top face gets the panel's specular reflection (GGX, representative point, roughness widened by the panel's angular size);
   - shading is divided by the irradiance at the table centre, so `bg_dn` / `fg_dn` keep their meaning: the table's and the part's grey levels at nominal irradiance. The legacy knobs (ramp, sine texture, glare spots, occlusion, noise, motion blur) are applied unchanged on top.
4. **Band limit**: surface textures are no finer than the pixel footprint (≈0.6–0.8 mm on the table). Brush marks finer than a pixel aliased into long coherent stripes, and LSD's region growing then merged a whole bar into one "line" along its centre (E1 cross-track 23.8 mm). The brush residue is 1.2 mm across with 0.8 % contrast (≈1.5 DN, below the 2 DN noise). A real brushed part with visible streaks could break LSD the same way; that is noted as a limitation.
5. **Flat stays** (`Shading::Flat`) bit-identical, used only by the L1 learned-prior study, whose recorded results and committed model outputs depend on it.
6. **The robot is not rendered**: tier B images contain neither the arm nor its shadow. The Studio therefore does not let the arm cast a shadow on the table (backlog F16).

This is still **tier B** ([ADR 0008](0008-fidelity-vocabulary.md)): a fast analytic rasteriser with an explicit light model, not a physically based renderer and not real images.

## Consequences

- **Cost**: about 3–4× the flat model per frame. External 640 × 480: ≈25–40 ms lit vs 6–11 ms flat in the optimised test profile; eye-in-hand 320 × 240: ≈6–10 ms vs 1.7–3 ms. The full workspace test suite stays at about 16 s wall-clock.
- **Re-measured numbers**: every tier B number in `docs/dev/status.md` was re-measured under this model. Four gates moved with no renderer defect found (each ablation — no specular, no thickness, ambient-dominated light — moved them a little in both directions). A 10-seed study (`cargo test --release -p vg-studies --test seed_studies -- --ignored --nocapture`) showed two published single-seed comparisons were seed luck **even under the flat model**: active viewpoint beat the fixed view under glare in 6/10 seeds (flat) and 1/10 (lit); covariance-aware beat nominal in 5/10 (flat, mean margin −0.010 mm) and 6/10 (lit). Their tests no longer assert them (backlog F17, F18). E4 yaw RMS averaged 2.96° (flat, max 2.98°) and 3.05° (lit) against a 3.0° gate that sat on the measured value; it is now 3.5°. The E2 hybrid improvement gate went from 3.0× to 2.5× (flat 3.09×, lit 2.88× on its one scene). Before / after values of every changed gate: `docs/BACKLOG.md`, "Re-baselined gates". L1 stays on the flat model until it is re-run (C10).

## Addendum (2026-12-09): the robot in the G7 mesh renderer

Decision 6 ("the robot is not rendered") still holds for the planar `Shading::Lit` and `Flat` renderers. The G7 mesh renderer (`vg_sim::mesh_render`, which draws in this lit cell) can now draw the robot, opt-in:

- `MeshScene.robot` (`RobotOccluders`) lists the UR5e link capsules of ADR 0014 and an optional held box (a calibration plate), each with a grey surface. They are tessellated and drawn like workpieces: they occlude, are lit by the panel and ambient, and have a GGX specular term.
- With shadows on, they cast the panel's shadow onto the tabletop and the platform tops through the existing 2 mm masks and 16 panel samples, and onto the workpieces and the plate per shaded point over the same samples. The links are not shadowed by each other or by the plate; the floor and the platform sides get no robot shadow.
- The default is empty and renders byte-identically to before; no preset, runner or server path sets it yet, so every recorded result is unchanged. `vg_sim::robot_occluders(cell, q, plate)` builds it for the static-camera scenarios that will watch the robot.
