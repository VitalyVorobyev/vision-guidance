# Learned perception studies (L0–L4)

Measured results, moved unchanged from `docs/dev/status.md` on 2026-12-22. Tiers are defined in [ADR 0008](../adr/0008-fidelity-vocabulary.md); the current state and the known limitations are in [`status.md`](../status.md).

## L0 / L1 Learned-prior pipeline and clutter/texture acquisition (tier B, synthetic image; models run offline)

Real pretrained models ran **offline** in the sidecar on 49 rendered scenes and wrote frozen prior files; the numbers below are produced by Rust replaying those files (`vg-cli learned-eval --priors assets/priors/learned/l1_clutter`, test `crates/vg-studies/tests/l1_learned_priors.rs`). Acquisition of one static frame only: nothing here is closed-loop. Design, prompts, gate and critique: [`docs/research/learned-vision-track.md`](../../research/learned-vision-track.md).

| Prior source | Hugging Face repo @ weights revision | Licence (as on the card) | Export device | Mean model time per image |
|---|---|---|---|---|
| SAM 3 | `facebook/sam3` @ `3c879f39826c281e95690f02c7821c4de09afae7` | SAM License (custom, gated) | CPU (Apple M4 Pro), float32 | 2.8 s text, 2.5 s click |
| SAM 2.1 Hiera tiny | `facebook/sam2.1-hiera-tiny` @ `de431c4043854a71d8101e17995dfe596bf101a5` | `apache-2.0` | same | 0.26 s |
| DINOv3 ViT-S/16 | `facebook/dinov3-vits16-pretrain-lvd1689m` @ `114c1379950215c8b35dfcd4e90a5c251dde0d32` | DINOv3 License (custom, gated) | same | 0.37 s |

Scenes: the E2 cluttered frame plus 16 each of `clutter`, `low_contrast`, `glare` (seeds `7000 + 100·family + index`); indices 00–03 and the E2 frame are the development split (13), indices 04–15 the held-out split (36). Operator inputs: a fixed text phrase per part, one simulated click per scene, or one teach image per part; no ground truth reaches the sidecar. The gate was written down before the held-out priors were exported ([`l1-gate-preregistration.md`](../../research/l1-gate-preregistration.md)); the work was uncommitted, so git history does not prove that order.

**Held-out split, N = 36** (seeds 7004–7015, 7104–7115, 7204–7215). Failure = no contour or symmetric boundary RMS > 2.0 mm. RMS and p95 are over the successes of that row.

| Method : stage | Prior source | Failures | wrong / none / gross | RMS mean (mm) | RMS median (mm) | p95 mean (mm) | p95 max (mm) | Model time (ms, CPU) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `classical_otsu_largest:native` | classical | 28/36 | 16 / 2 / 10 | 0.334 | 0.111 | 0.652 | 3.065 | — |
| `classical_flat_shape_select:alone` | classical | 12/36 | 2 / 2 / 8 | 0.315 | 0.312 | 0.579 | 0.736 | — |
| `classical_flat_shape_select:refined` | classical | 11/36 | 2 / 2 / 7 | 0.191 | 0.116 | 0.400 | 4.308 | — |
| `classical_flat_click:alone` | classical | 12/36 | 0 / 0 / 12 | 0.315 | 0.312 | 0.579 | 0.736 | — |
| `classical_flat_click:refined` | classical | 11/36 | 0 / 0 / 11 | 0.191 | 0.116 | 0.400 | 4.308 | — |
| `truth_perturbed_sim:alone` | simulated (truth-derived) | 36/36 | 0 / 0 / 36 | — | — | — | — | — |
| `truth_perturbed_sim:refined` | simulated (truth-derived) | 0/36 | 0 / 0 / 0 | 0.714 | 0.623 | 1.509 | 4.069 | — |
| `sam2_click:alone` | SAM 2.1 tiny | 3/36 | 0 / 0 / 3 | 0.404 | 0.387 | 0.809 | 1.467 | 258 |
| `sam2_click:refined` | SAM 2.1 tiny | 3/36 | 0 / 0 / 3 | 0.135 | 0.124 | 0.258 | 0.546 | 258 |
| `sam3_click:alone` | SAM 3 | 4/36 | 0 / 0 / 4 | 0.423 | 0.396 | 0.756 | 1.143 | 2454 |
| `sam3_click:refined` | SAM 3 | 3/36 | 0 / 0 / 3 | 0.207 | 0.126 | 0.361 | 3.688 | 2454 |
| `sam3_text:alone` | SAM 3 | 7/36 | 0 / 4 / 3 | 0.559 | 0.501 | 0.977 | 2.452 | 2845 |
| `sam3_text:refined` | SAM 3 | 7/36 | 0 / 4 / 3 | 0.202 | 0.113 | 0.315 | 1.934 | 2845 |
| `dinov3_ref:alone` | DINOv3 ViT-S/16 | 36/36 | 0 / 0 / 36 | — | — | — | — | 372 |
| `dinov3_ref:refined` | DINOv3 ViT-S/16 | 18/36 | 3 / 6 / 9 | 0.702 | 0.545 | 1.676 | 4.715 | 372 |
| `dinov3_ref+otsu_component:refined` | DINOv3 selection + classical segmentation | 15/36 | 5 / 0 / 10 | 0.203 | 0.115 | 0.428 | 4.308 | 372 |
| `dinov3_ref_sam2:alone` | DINOv3 + SAM 2.1 tiny | 10/36 | 7 / 0 / 3 | 0.408 | 0.387 | 0.788 | 1.536 | 608 |
| `dinov3_ref_sam2:refined` | DINOv3 + SAM 2.1 tiny | 10/36 | 7 / 0 / 3 | 0.137 | 0.132 | 0.257 | 0.443 | 608 |

The Rust-side work (threshold or lift, refinement, scoring) takes 4–13 ms per scene in a release build. The `truth_perturbed_sim:alone` row fails by construction: its 3.6 px bias alone is 2.7 mm.

Failures by family (held-out, `:refined` or `:native`):

| Method | `clutter` | `low_contrast` | `glare` | kidney target | bracket target |
|---|---:|---:|---:|---:|---:|
| `classical_otsu_largest` | 6/12 | 10/12 | 12/12 | 13/18 | 15/18 |
| `classical_flat_shape_select` | 0/12 | 0/12 | 11/12 | 5/18 | 6/18 |
| `classical_flat_click` | 0/12 | 0/12 | 11/12 | 5/18 | 6/18 |
| `sam2_click` | 0/12 | 1/12 | 2/12 | 0/18 | 3/18 |
| `sam3_click` | 0/12 | 0/12 | 3/12 | 1/18 | 2/18 |
| `sam3_text` | 0/12 | 2/12 | 5/12 | 0/18 | 7/18 |
| `dinov3_ref` | 1/12 | 6/12 | 11/12 | 7/18 | 11/18 |
| `dinov3_ref+otsu_component` | 1/12 | 3/12 | 11/12 | 5/18 | 10/18 |
| `dinov3_ref_sam2` | 2/12 | 3/12 | 5/12 | 3/18 | 7/18 |

Gate (held-out):

| Learned row | Comparator | Failures | Comparator | Learned-only / comparator-only successes | RMS on common scenes (mm) | Comparator RMS (mm) | Gate |
|---|---|---:|---:|---:|---:|---:|---|
| `sam2_click:refined` | `classical_flat_click` | 3/36 | 11/36 | 9 / 1 | 0.118 (n = 24) | 0.192 | **pass** |
| `sam3_click:refined` | `classical_flat_click` | 3/36 | 11/36 | 8 / 0 | 0.119 (n = 25) | 0.191 | **pass** |
| `sam3_text:refined` | `classical_flat_shape_select` | 7/36 | 11/36 | 6 / 2 | 0.117 (n = 23) | 0.194 | **pass** (weak) |
| `dinov3_ref_sam2:refined` | `classical_flat_shape_select` | 10/36 | 11/36 | 6 / 5 | 0.119 (n = 20) | 0.209 | **pass by one scene — not a meaningful difference** |
| `dinov3_ref+otsu_component:refined` | `classical_flat_shape_select` | 15/36 | 11/36 | 0 / 4 | 0.203 (n = 21) | 0.203 | **fail** |
| `dinov3_ref:refined` | `classical_flat_shape_select` | 18/36 | 11/36 | 0 / 7 | 0.702 (n = 18) | 0.210 | **fail** |

Reading, in short:

- Clutter and low contrast are solved classically once the baseline flattens illumination and selects by shape or click: 0/24 failures on those held-out scenes, against which no learned row is better.
- The learned rows that pass do so on the `glare` family only (classical 11/12 failures; SAM by click 2/12 and 3/12). The glare is a procedural additive blob, the classical side was given no glare remedy, and N is 12. Only the two click results differ from the comparator beyond chance (sign test p = 0.021 and 0.008); SAM 3 by text (p = 0.29) and DINOv3 → SAM 2.1 (p = 1.0) do not.
- Metric accuracy after the common classical refinement is not degraded: 0.117–0.119 mm mean RMS on common scenes for the learned rows, 0.19–0.21 mm for the classical comparator. Unrefined SAM masks are at about 0.40 mm.
- DINOv3 one-shot selection is a negative result: right object in 29/36 held-out scenes (12/13 on the development split), worse than the classical shape descriptor.
- SAM 3 is not better than SAM 2.1 tiny by click (3/36 each) at ten times the run time.
- Development split (13 scenes; prompts and settings were chosen on it): classical flattened 4/13, `sam2_click` 1/13, `sam3_click` 0/13, `sam3_text` 2/13, `dinov3_ref_sam2` 1/13, `dinov3_ref` 5/13.

Device dependence: the full export was repeated on Apple MPS (float32) and compared with the committed CPU files. All 245 (scene, method) results are the same: identical status, identical polygons vertex for vertex, identical DINOv3 selection points; scores differ by at most 1.2 × 10⁻⁵. A second CPU run of the 13 development scenes also reproduced the polygons exactly. MPS is about twice as fast (mean per image: DINOv3 0.21 s, DINOv3 + SAM 2.1 0.33 s, SAM 2.1 click 0.12 s, SAM 3 click 1.4 s, SAM 3 text 1.5 s). This was measured on one machine with one library set (torch 2.15.0, transformers 5.25.1); it is not a guarantee for other hardware, CUDA or other library versions — float differences that happen not to cross a mask threshold here could cross it elsewhere. Only `wall_ms` and `exported_utc` change between runs.

This baseline study is pinned to the flat shading model (`Shading::Flat`). The **Milestone M2** update (`Q1a, Q1b, C10`) below re-evaluates the classical glare remedies and extends the full 5-model export to `Shading::Lit` plus 16 touching/overlapping scenes.

#### M2 Update — `Q1a` Classical Glare Remedies, `Q1b` Overlapping Parts, & `C10` `Shading::Lit` (`vg-cli learned-eval --priors assets/priors/learned/l1_clutter_lit --shading lit --include-overlap --split heldout --q1a`, tier B, release)

- **Flat held-out (`N = 36`, `vg-cli learned-eval --priors assets/priors/learned/l1_clutter --split heldout --q1a`):**
  - `classical_glare_mask_click:refined` / `classical_glare_mask_shape_select:refined` (`GlareSuppressConfig`: Otsu `< 225` DN, foreground MAD upper fence, hole fill, `close_radius = 2`): **`12/36`** failures (`0.122 mm` mean RMS; negative result — boundary glare skirts match part intensity and still merge into the mask).
  - `classical_outline_match:refined` (`OutlineMatchPriorProvider`: taught masked 360° `ShapeModel`, `flatten` + `225` DN clamp, `75.6 ms` CPU): **`0/36`** failures (`95%` Wilson CI `[0.0%, 9.6%]`, mean RMS `0.137 mm`, p95 max `0.557 mm`), defeating every teach/text learned row (`dinov3_ref` `18/36` `p=0.0000`, `dinov3_ref_sam2` `10/36` `p=0.0020`, `sam3_text` `7/36` `p=0.0156`). Without a teach template, `sam2_click` (`3/36`, `p=0.0215`) and `sam3_click` (`3/36`, `p=0.0078`) still beat `classical_flat_click` (`11/36`).
- **Lit + Overlap held-out (`N = 48`: 36 non-overlap + 12 `overlap`, seeds `7004–7015, 7104–7115, 7204–7215, 7304–7315`, Apple MPS `float32` export in `assets/priors/learned/l1_clutter_lit/`, replayed deterministically in Rust without Python):**

| Method (`:refined` or `:native`) | Operator input | Lit non-overlap (`36`) | `clutter` (`12`) | `low_contrast` (`12`) | `glare` (`12`) | `overlap` (`12`) | Total `N=48` [95% Wilson CI] | RMS mean (mm) | Model / Rust ms |
|---|---|---:|---:|---:|---:|---:|---|---:|---|
| `classical_otsu_largest:native` | none | 26/36 | 6 | 8 | 12 | 12 | 38/48 [65.7%, 88.3%] | 0.203 | — / 8.0 |
| `classical_flat_shape_select:refined` | teach image | 11/36 | 0 | 0 | 11 | 12 | 23/48 [34.5%, 61.7%] | 0.205 | — / 11.2 |
| `classical_flat_click:refined` | click | 11/36 | 0 | 0 | 11 | 12 | 23/48 [34.5%, 61.7%] | 0.205 | — / 14.5 |
| `classical_glare_mask_click:refined` | click | 12/36 | 0 | 0 | 12 | 12 | 24/48 [36.3%, 63.7%] | 0.160 | — / 18.8 |
| `classical_outline_match:refined` | teach image | **0/36** | **0** | **0** | **0** | **0** | **0/48** [0.0%, 7.4%] | 0.196 | — / 80.3 |
| `sam3_click:refined` | click | 1/36 | 0 | 0 | 1 | 2 | **3/48** [2.1%, 16.8%] | 0.218 | 1380 / 8.5 |
| `sam2_click:refined` | click | 2/36 | 0 | 1 | 1 | 3 | **5/48** [4.5%, 22.2%] | 0.219 | 122 / 8.6 |
| `sam3_text:refined` | text phrase | 5/36 | 0 | 2 | 3 | 4 | 9/48 [10.2%, 31.9%] | 0.186 | 1517 / 7.5 |
| `dinov3_ref_sam2:refined` | teach image | 8/36 | 1 | 3 | 4 | 7 | 15/48 [19.9%, 45.3%] | 0.185 | 325 / 8.5 |
| `dinov3_ref:refined` | teach image | 15/36 | 1 | 4 | 10 | 12 | 27/48 [42.3%, 69.3%] | 0.515 | 203 / 9.5 |

- **Gate outcome (`l1_gate_best_classical`, `N = 48`):** With a teach template, `classical_outline_match:refined` beats every teach/text learned method (`0/48`, sign test `p = 0.0000`..`0.0039`). Without a teach template (one operator click on an unseen shape), `sam3_click:refined` (`3/48`, `20/0` wins, `p = 0.0000`) and `sam2_click:refined` (`5/48`, `19/1` wins, `p = 0.0000`) beat click thresholding (`23/48`, which merges `12/12` overlapping parts) at equal or better refined accuracy (`0.153–0.156` vs `0.204–0.205 mm` common RMS).
- **L3/L4 Tier B verdict ([`docs/research/learned-vision-track.md`](../../research/learned-vision-track.md)):** **No-go** for L3 and L4 at tier B because `ShapeMatcher` already solves L1 clutter/low-contrast/glare/overlap cleanly (`0/48`) and Tier B lacks material appearance cues; defer L3/L4 to Tier C (`R2`, `T6`).
- **Studio Vision Lab & live Apple MPS sidecar smoke test (`F23` / `S7`, `2026-12-07`, Tier B `Lit`):** `vg-server` + `vg-ml-server` (`sam2`, Apple M4 Pro `mps`) tested end-to-end on `l1_glare_04` via `POST /api/learned/propose`: `sam2.1_hiera_tiny_click` (`772.4 ms` model inference, `12.61 ms` Rust refinement, `5450.2 ms` cold roundtrip incl. weight load) achieved `status = success` (`0.131 mm` boundary RMS). Closed-loop handoff (`POST /api/learned/run-guidance` on `e2_clutter` with frozen `sam2_click`) passes in `crates/vg-server/tests/api.rs` (`> 50%` tracking coverage, `sam2.1_hiera_tiny_click` provenance preserved).

> **Removed on 2026-12-24:** the code, commands and data of the two sections below (L4 / G6, L3 and the MapMaker tab). Neither study beat its classical comparison clearly, L4 missed its 2 mm target, and no language model ever read the MapMaker digest. The results stay here; the git tag `v0.1.0` has the code. The stereo result Q9 is still tested.

## L4 / G6 Part-Variant Correspondence at Tier C Cycles (`PE-Core` LIT-002 vs `DINOv3` LIT-016 vs `classical_similarity`, `SIM-0012`)

Pre-registered in [`l4-gate-preregistration.md`](../../research/l4-gate-preregistration.md). Dataset `assets/datasets/l4_variant_tier_c/` contains `1` reference (`ref_00`), `8` `dev` variants (`8000..8007`), and `16` `heldout` variants (`8100..8115`) rendered in Blender 5.2.2 LTS Cycles (`320×240` RGB, `48 spp`, `METAL` GPU, `0.0000 px` alignment, 4 PBR metals + clutter), scored on canonical 16-pt contour transfer + Rust subpixel snapping (`vg-cli l4-eval`):

- **Dev Intermediate-Layer Sweep (`N = 8`):**
  - `PE-Core-S/16` (`timm/vit_pe_core_small_patch16_384.fb`, Apache-2.0): `L4 = 18.01 mm` (`66.4%`), **`L6 = 7.73 mm` (`59.4%`, selected)**, `L8 = 9.44 mm`, `L9 = 10.37 mm`, `L10 = 13.70 mm`, `L11 = 21.95 mm`, `L12 = 27.02 mm` (`94.5%`).
  - `DINOv3 ViT-S/16`: `L6 = 7.23 mm` (`53.9%`), **`L8 = 6.73 mm` (`51.6%`, selected)**, `L10 = 8.02 mm`, `L12 = 9.24 mm` (`75.0%`).
- **Held-Out Split (`N = 16`, frozen after `dev` selection):**

| Method | Block | Success (Wilson 95%) | Raw Err (mm) | Snapped Err (mm) | Wrong (`> 3.5 mm`) | vs `classical_similarity` (W/L/T, p) | Gate |
|---|---:|---|---:|---:|---:|---|:---:|
| `classical_similarity` | — | **2/16** (`12.5%` `[3.5%, 36.0%]`) | 11.59 | 10.53 | 62.1% | comparator | base |
| `dinov3_vits16_interm` | L8 | 0/16 (`0.0%` `[0.0%, 19.4%]`) | 7.38 | 6.58 | 59.0% | 10/6/0 (`p=0.4545`) | fail |
| `dinov3_vits16_interm_roi` (**Phase 4c**) | L8 | 0/16 (`0.0%` `[0.0%, 19.4%]`) | **5.82** | **5.81** | **55.9%** | **11/5/0** (`p=0.2101`) | fail |
| `dinov3_vits16_final` | L12 | 0/16 (`0.0%`) | 9.59 | 8.84 | 71.5% | 8/8/0 (`p=1.0000`) | fail |
| `pe_core_s16_interm` | L6 | 0/16 (`0.0%`) | 10.29 | 9.62 | 70.3% | 7/9/0 (`p=0.8036`) | fail |
| `pe_core_s16_interm_roi` (**Phase 4c**) | L6 | 0/16 (`0.0%`) | 9.01 | 8.89 | 62.1% | 10/6/0 (`p=0.4545`) | fail |
| `pe_core_s16_final` | L12 | 0/16 (`0.0%`) | 29.73 | 28.89 | 91.0% | 2/14/0 (`p=0.0042`) | fail |

**Findings:** (1) Strongly confirms `LIT-002`: extracting intermediate block `L6` in `PE-Core-S/16` slashes error by `2.89×` on `heldout` (`29.73 -> 10.29 mm`) and `3.50×` on `dev` (`27.02 -> 7.73 mm`) over final block `L12`, and `DINOv3 L8` (`6.58 mm` snapped) beats `L12` (`8.84 mm`) and cuts mean error vs `classical_similarity` (`10.53 mm`). (2) Adding **Stage-2 tight ROI zoom** (`dinov3_vits16_interm_roi`, `pe_core_s16_interm_roi`, Phase 4c) cuts raw & snapped error across both backbones (`7.38 -> 5.82 mm` and `10.29 -> 9.01 mm`; `11/5/0` vs classical), while unconstrained per-patch cosine peaks still fall short of `<= 2.0 mm` (`0/16`, `p=0.2101`), pointing next toward contour-topology regularization or spatial backbones (`PE-Spatial-S16-512`). Closed-loop `G6` teach-and-repeat (`POST /api/learned/l4/run-guidance`) executes cleanly in Studio (`> 50%` coverage in `l4_variant_transfer.rs`).

## Phase 4c — `L3 / Q3a` Sequence Tracking, `Q9` Tier C Stereo, & `MEANDER MapMaker` (`SIM-0014`)

- **`L3 / Q3a` Sequence Tracking (`assets/datasets/l3_occlusion_seq/`, 24 frames: 19 visible, 5 occluded `9..13`, 3 glare `17..19`, `vg-cli l3-eval`, `--release`):**
  - `classical_template_seq`: **`16/19` (`84.2%` `[62.4%, 94.5%]`)**, `Mean Err 1.399 mm`, `P95 1.558 mm`, `100.0%` occlusion reject, `1`-frame re-acquisition, `5.00 ms` mean latency (cleanly drops the 3 heavy coaxial glare frames).
  - `dinov3_vits16_l8_seq` (`L8`, Stage-2 ROI + weighted 2D Kabsch + `0.85` cosine occlusion gate, Apple MPS): **`15/19` (`78.9%` `[56.7%, 91.5%]`)**, `Mean Err 4.153 mm`, `P95 13.695 mm`, `100.0%` occlusion reject (`0.701–0.728` occluded vs `>= 0.916` visible), `1`-frame re-acquisition, `95.19 ms` mean latency (up from `4/19 = 21.1%`, `6.576 mm`, `0.0%` rejection without ROI+Kabsch+gate).
- **`Q9` Tier C Cycles Calibrated Stereo (`assets/datasets/q9_stereo_tier_c/`, Blender 5.2.2 LTS Cycles `METAL`, `64 spp`, `3.05 s`, `+60 mm / [6°, -4°]` brushed-steel L-bracket, `crates/vg-eval/tests/stereo_tier_c_replay.rs`):** `measure_stereo_part_pose` recovers **`z_est = 60.71 mm`**, **`pos_err = 0.719 mm`**, **`rot_err = 1.441°`**, whereas monocular `z_table = 0` lift fails the scale deviation gate (`999 mm`). (`FoundationStereo` `LIT-019` CUDA-only ops remain unavailable on Apple MPS.)
- **`MEANDER MapMaker` (`LIT-003`, `mapmaker.rs`, `GET /api/runs/{run_id}/mapmaker`, Studio `MapMakerTab.tsx`):** Verified strictly truth-free by byte-identical JSON invariance under arbitrary mutations to `true_world_se3_*`, `TaskError`, and `nees`.

Not done: Tier R real images; embedded-device timing; sub-2 mm contour-regularized L4 matching.
