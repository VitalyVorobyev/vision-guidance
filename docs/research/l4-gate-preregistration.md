# L4 / G6 Part-Variant Correspondence Study — Pre-Registered Gate (`Tier C Cycles`)

Written on `2026-12-07` **before** any `l4_variant_tier_c` dataset renders, intermediate-layer sweeps, or held-out prior exports were executed. Matches [ADR 0010](../dev/adr/0010-offline-learned-prior-protocol.md), [ADR 0008](../dev/adr/0008-fidelity-vocabulary.md), and the `T9` statistical protocol in [`CONTRIBUTING.md`](../../CONTRIBUTING.md).

## Canonical Method-Independent Ground-Truth Correspondence (`Q4`)

Every L-bracket variant $B$ belongs to a parametric industrial steel/aluminum weldment family with 6 outer boundary segments ordered counter-clockwise around the part:

1. Segment 0: outer bottom horizontal edge `(0, 0) -> (arm_x_mm, 0)`
2. Segment 1: outer right vertical edge `(arm_x_mm, 0) -> (arm_x_mm, web_y_mm)`
3. Segment 2: inner horizontal step `(arm_x_mm, web_y_mm) -> (web_x_mm, web_y_mm)`
4. Segment 3: inner vertical step `(web_x_mm, web_y_mm) -> (web_x_mm, arm_y_mm)`
5. Segment 4: top vertical-arm cap `(web_x_mm, arm_y_mm) -> (0, arm_y_mm)`
6. Segment 5: outer left vertical spine `(0, arm_y_mm) -> (0, 0)`

(In variants of family `feature_mod`, a chamfer/notch or auxiliary datum hole modifies local geometry while preserving the topological parameterization along the 6 segments.)

Sixteen canonical task keypoints ($K = 16$) are defined purely by normalized segment index `(segment_id, t ∈ [0, 1])` in table millimetres mapped through `pose_table_mm`:

- 3 points on segment 0 (`t = 0.20, 0.50, 0.80`)
- 2 points on segment 1 (`t = 0.35, 0.70`)
- 3 points on segment 2 (`t = 0.20, 0.50, 0.80`)
- 3 points on segment 3 (`t = 0.20, 0.50, 0.80`)
- 2 points on segment 4 (`t = 0.35, 0.70`)
- 3 points on segment 5 (`t = 0.20, 0.50, 0.80`)

This defines exact, method-independent ground-truth correspondence (`Q4`) across non-similarity stretches, aspect changes, appearance/material changes, and clutter without using any learned or classical model's predictions as reference.

## Frozen Tier C Dataset Design

Rendered offline with **Blender 5.2.2 LTS Cycles** (`320×240` RGB PNG, external camera scaled `0.5×` from `Workcell::external` with matching `BrownConrady5` distortion, linear CMOS radiometry):

- **Reference part (`ref_00`):** Nominal brushed-steel L-bracket (`arm_x = 120 mm, arm_y = 140 mm, web = 42 mm`), centered cleanly on the anodized optical table.
- **`dev` split (`N = 8`, seeds `8000..8007`, 2 per family):** Used exclusively to sweep intermediate transformer block indices (`PE-Core-S/16` blocks `{4, 6, 8, 9, 10, 11, 12}` per `LIT-002` and `DINOv3 ViT-S/16` blocks `{6, 8, 10, 12}` per `LIT-016`) and select frozen softmax matcher temperature before any `heldout` run.
- **`heldout` split (`N = 16`, seeds `8100..8115`, 4 per family):**
  1. `aspect_stretch` (4 scenes): non-uniform scaling (`arm_x` vs `arm_y` aspect changes up to `1.45×` / `0.68×`, plus rotation & shift) where global similarity alignment fails.
  2. `feature_mod` (4 scenes): added corner notches / shifted datum holes / modified web widths altering global area & Hu moments.
  3. `appearance_shift` (4 scenes): material & illumination shifts (`BeadBlastedAluminum`, `OiledDarkSteel`, `AnodizedBronze`, oblique raking studio light) testing texture invariance vs contrast sensitivity.
  4. `clutter_variant` (4 scenes): metallic 3D distractors (hex nuts, washers, bar stock) near/partially flanking the target L-bracket.

## Evaluation Metrics & Acceptance Gate (`T9` / `L4`)

For every transferred keypoint $k \in \{0,\dots,15\}$:

- **`raw_err_mm`**: Euclidean distance on the table plane (`z = 0`, projected via assumed `pixel_to_plane`) between the coarse transferred pixel and true `target_keypoints_table_mm[k]`.
- **`snapped_err_mm`**: Euclidean distance after deterministic Rust `vision-metrology` local subpixel edge snapping (`radius <= 12.0 mm`) from the coarse transferred point to the extracted subpixel contour.
- **`wrong_feature_pct`**: fraction of the 16 keypoints where `snapped_err_mm > 3.5 mm` (`> ~1.7 px` equivalent contour mis-assignment).
- **`scene_success`**: `mean_snapped_err_mm <= 2.0 mm` AND `wrong_feature_pct <= 12.5%` (at most 2 of 16 keypoints wrong).

**Held-out gate (`N = 16`, comparator = `classical_similarity`):**

1. Strictly lower wrong-feature rate / per-scene `mean_snapped_err_mm` than `classical_similarity` with **two-sided exact binomial paired sign-test `p < 0.05`** across the `16` held-out variants.
2. Mean `snapped_err_mm` on mutually succeeded scenes is not degraded by more than `0.15 mm` relative to `classical_similarity`.
3. `pe_core_s16_interm` (`L*` frozen on `dev`) vs. `pe_core_s16_final` (block 12) tests the `LIT-002` intermediate-layer hypothesis directly without post-hoc layer tuning on `heldout`.
