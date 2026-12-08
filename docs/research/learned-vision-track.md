# Learned vision track — where pretrained models earn a place

Status: research track 3 of [`docs/ROADMAP.md`](../ROADMAP.md); open questions in [`docs/OPEN-PROBLEMS.md`](../OPEN-PROBLEMS.md) (Q1, Q3, Q4, Q8). Protocol: [ADR 0010](../dev/adr/0010-offline-learned-prior-protocol.md). Measured numbers: [`docs/dev/status.md`](../dev/status.md). Written 2026-12-06.

## The rule

Learned models **propose**; classical subpixel refinement **measures**. A model earns a place in a pipeline only where it lowers the failure rate without degrading metric accuracy, against the strongest classical method that receives the same operator input. Real models run offline in the Python sidecar and write frozen prior files with true provenance; the Rust runtime replays them. A negative result is a result.

Everything measured so far is **tier B**: images from the in-process rasteriser. These images are flat grey shapes with a sinusoidal texture, a linear illumination tilt, Gaussian noise and Gaussian "glare" blobs. They are far outside the distribution of natural images the models below were trained on, and they are also much kinder to classical vision than a real cell (no shadows, no specular structure, no depth, uniform albedo). Read every number below as a statement about this simulator.

## What ran (L0)

| Model | Hugging Face repo @ revision | Licence as stated on the card | Weights | Used as | CPU time per 640 × 480 image |
|---|---|---|---|---|---|
| SAM 3 | `facebook/sam3` @ `3c879f39826c281e95690f02c7821c4de09afae7` | "SAM License" (card metadata `license: other`; gated) | `model.safetensors`, 3.28 GB, SHA-256 `6d06f0a5…cc14a` | text phrase → instance (`sam3_text`); one click → mask (`sam3_click`) | 2.8 s (text), 2.5 s (click) |
| SAM 2.1 Hiera tiny | `facebook/sam2.1-hiera-tiny` @ `de431c4043854a71d8101e17995dfe596bf101a5` | `apache-2.0` (not gated) | 0.15 GB, SHA-256 `48c14467…ac2a7` | one click → mask (`sam2_click`); segmenter of `dinov3_ref_sam2` | 0.26 s |
| DINOv3 ViT-S/16 | `facebook/dinov3-vits16-pretrain-lvd1689m` @ `114c1379950215c8b35dfcd4e90a5c251dde0d32` | "DINOv3 License" (card metadata `license: other`, `license_name: dinov3-license`; gated) | 0.08 GB, SHA-256 `4610ad75…4f91d` | one teach image → "which object is the part" (`dinov3_ref`) | 0.37 s |

Device: Apple M4 Pro, **CPU**, float32, eval mode, seed 0. Libraries: torch 2.15.0, transformers 5.25.1, Python 3.13.12. Times are the mean `wall_ms` recorded in the frozen files (processor + forward + post-processing; model load excluded). Full SHA-256 values, licence restrictions and library versions are in `assets/priors/learned/l1_clutter/manifest.json`.

Both Meta licences prohibit, in section 1.b.v, use for "activities subject to the International Traffic in Arms Regulations (ITAR) or end uses prohibited by Trade Controls, including those related to military or warfare purposes, nuclear industries or applications, espionage, or the development or use of guns or illegal weapons". They do not exclude commercial use. This is a reading of the licence files, not legal advice.

Not run: SAM 3.1 (`facebook/sam3.1`, accessible, ships only an original-format checkpoint — no `transformers` weights — and was skipped to stay inside the download budget); larger SAM 2.1 and DINOv3 variants (not needed for a first answer); every model of the other families surveyed below.

MPS versus CPU: the full export was repeated on Apple MPS (float32) and compared with the committed CPU files. All 245 (scene, method) results are the same: identical status, identical polygons vertex for vertex, identical DINOv3 selection points; scores differ by at most 1.2 × 10⁻⁵. A second CPU run of the 13 development scenes also reproduced the polygons exactly. MPS is about twice as fast (mean per image: DINOv3 0.21 s, DINOv3 + SAM 2.1 0.33 s, SAM 2.1 click 0.12 s, SAM 3 click 1.4 s, SAM 3 text 1.5 s). This was measured on one machine with one library set (torch 2.15.0, transformers 5.25.1); it is not a guarantee for other hardware, CUDA or other library versions — float differences that happen not to cross a mask threshold here could cross it elsewhere. Only `wall_ms` and `exported_utc` change between runs.

## L1 — clutter and texture acquisition (tier B)

### Question

On the cluttered, textured external-camera frame of the E2 ablation the existing classical acquisition (Otsu threshold, largest component) returns a distractor. Does a promptable segmenter or a feature-based selector find the right part where classical vision fails, and is the boundary after classical refinement as accurate?

### Scenes

`vg-cli learned-scenes` renders 49 scenes at 640 × 480 from the overhead camera (about 0.76 mm per pixel): the E2 cluttered frame, and 16 scenes in each of three families with random part pose (±90 mm, ±60 mm, any yaw), two or three distractors (plates, plates with a hole, bars, and the *other* target shape) at least 10 mm apart, and random appearance:

| Family | Contrast part − background | Background texture | Illumination tilt | Noise | Extra |
|---|---|---|---|---|---|
| `clutter` | 70–100 DN | 14–28 DN | up to ±165 DN/m | 4–9 DN | — |
| `low_contrast` | 36–52 DN | 16–26 DN | up to ±165 DN/m | 5–9 DN | — |
| `glare` | 70–100 DN | 14–28 DN | up to ±165 DN/m | 4–9 DN | a saturating Gaussian spot (σ 9–16 mm, peak 120–200 DN) centred on the part's edge; in half the scenes a second one on a distractor |

The target alternates between the kidney and the L-bracket. The two have nearly the same area (5556 and 5376 mm²) and compactness, so area alone cannot tell them apart. Development split: `e2_clutter` and indices 00–03 of each family (13 scenes). Held-out split: indices 04–15 (36 scenes).

### Methods

All `:refined` rows use the same classical stage, `extract_contour_from_prior` with default settings. `:alone` rows lift the proposal to the table plane as it is.

| Row | What it is | Operator input |
|---|---|---|
| `classical_otsu_largest:native` | the existing E2 baseline: Otsu, largest component, its own refinement | none |
| `classical_flat_shape_select` | **strongest cheap classical alternative**: blur + planar background removal, Otsu, then the component closest to a descriptor (area, compactness, first Hu invariant) taught from one teach image | one teach image per part |
| `classical_flat_click` | same flattening and threshold; the component under the click | one click per scene |
| `truth_perturbed_sim` | the simulated prior — ground truth projected and perturbed. **Reference only; not a model.** | none (uses truth) |
| `sam3_text` | SAM 3, phrase → highest-scoring instance | one phrase per part |
| `sam3_click`, `sam2_click` | SAM 3 tracker head / SAM 2.1 tiny, best of three masks | one click per scene |
| `dinov3_ref` | DINOv3 patch similarity to the teach image; region-level match; the region itself as the mask | one teach image per part |
| `dinov3_ref+otsu_component` | DINOv3 selects the point, the classical flattened threshold supplies the component | one teach image per part |
| `dinov3_ref_sam2` | DINOv3 selects the point, SAM 2.1 tiny segments at it. Fully automatic. | one teach image per part |

### How prompts are produced, and why they leak no truth

- **Text**: `"C-shaped object"` for the kidney, `"gray L"` for the bracket — one fixed phrase per part, the same for every scene. Chosen on the development split from about twenty candidates per part by how often SAM 3's top instance contained the click. Obvious names failed outright on these images: "kidney-shaped part", "L-shaped bracket", "L-shaped object", "bracket", "corner" and "part" returned no instance on any development scene; "light gray shape" returned every object. A phrase carries no geometry of a particular scene.
- **Click**: one integer pixel drawn uniformly from the pixels at least 6 mm inside the true part. It is generated by the evaluation harness from ground truth and is **declared as an operator input**: it stands for a person pointing at the part on a screen. It carries no boundary, pose or scale. Click-prompted models are compared only with the classical method that gets the same click.
- **Teach image**: the part alone at a fixed pose (−20 mm, 10 mm, 25°) under moderate texture, rendered once per part and not part of the scene set. Its mask is an Otsu threshold computed in the sidecar. The classical shape selector is taught from the same image.
- The sidecar reads `scenes.json` and PNG files only. `scenes.json` has no pose, shape, boundary, seed or render parameter; a Rust test pins its key set and the sidecar refuses an index with truth-like keys.

### Metric and gate (frozen before the held-out run)

Failure: nothing returned, or symmetric boundary RMS against the true part above **2.0 mm** (contour → truth and truth → contour distances together). Classes: wrong object, no object, gross error. Accuracy: RMS and p95 of those distances on the successes.

Gate, per learned `:refined` row on the held-out split: **(a)** strictly fewer failures than the comparator and **(b)** mean refined RMS on the scenes both acquire at most 0.02 mm above the comparator's. Comparator: `classical_flat_click` for click methods, `classical_flat_shape_select` for text and teach-image methods. The gate, the settings and an expectation were written to [`l1-gate-preregistration.md`](l1-gate-preregistration.md) before the held-out priors were exported (file written 05:31:03 UTC; held-out export started 05:31:15 UTC, recorded in the manifest's `exported_utc`). The agent that did this work was not allowed to commit, so git history does not prove the order.

### Result — held-out split, N = 36 (tier B; seeds 7004–7015, 7104–7115, 7204–7215)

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

An exact two-sided sign test on the discordant scenes gives p = 0.021 (`sam2_click`, 9 vs 1), 0.008 (`sam3_click`, 8 vs 0), 0.29 (`sam3_text`, 6 vs 2) and 1.0 (`dinov3_ref_sam2`, 6 vs 5). Only the two click results are distinguishable from chance at N = 36. The gate as written does not ask for significance; it should have, and the next gate will.

Development split (13 scenes, same settings; prompts and thresholds were chosen on these, so the numbers are optimistic): `classical_flat_shape_select` and `classical_flat_click` 4/13, `sam2_click` 1/13, `sam3_click` 0/13, `sam3_text` 2/13, `dinov3_ref_sam2` 1/13, `dinov3_ref` 5/13; DINOv3 selected the right object in 12/13. On the E2 cluttered frame itself: `classical_otsu_largest` takes a distractor (84 mm RMS); the flattened classical methods, both click models, SAM 3 by text and `dinov3_ref_sam2` all acquire the part; `dinov3_ref` alone does not.

### Reading

1. **The failure this study set out to fix — clutter and texture — is fixed classically.** On the 24 held-out `clutter` and `low_contrast` scenes, illumination flattening plus selection by a taught shape descriptor fails 0/24, and the same pipeline with a click fails 0/24. The existing baseline's "94.5 mm" failure on the E2 frame is a missing selection rule and a missing flat-field step, not a limit of classical vision. No learned method does better there; SAM 3 by text (2/24), SAM 2.1 by click (1/24), and DINOv3 selection (5/24 with SAM, 4/24 with the classical component) do worse.
2. **Where the learned segmenters win is glare.** A saturating spot on the part's edge merges with the part under any threshold, and the classical mask is then wrong by several millimetres (11/12 failures, both variants). Click-prompted SAM draws the part's boundary through or around the spot (2/12 and 3/12 failures). That is the whole of the gate result: remove the glare family and the click methods fail 1/24 and 0/24 against the classical 0/24.
3. **The metric accuracy rule holds.** After the same classical refinement the learned proposals give 0.117–0.119 mm mean RMS on common scenes, no worse than the classical 0.19–0.21 mm (the classical mean is inflated by one glare scene that passes at 1.88 mm). The refinement turns a 0.40 mm mask boundary into 0.13 mm, a factor of three. The model contributes *which region*, the refinement contributes the number. "Learned models propose, classical refinement measures" is supported here.
4. **SAM 3 is not better than SAM 2.1 tiny on this task.** By click: 3/36 each, at ten times the run time and twenty times the weights. SAM 3's distinctive capability, text, works for the kidney (0/18 failures) and poorly for the bracket (7/18), with phrases found by trial and error; ordinary part names returned nothing.
5. **DINOv3 as a one-shot selector is a negative result here.** It put its point on the right object in 29/36 held-out scenes (12/13 on development — the development figure did not hold). The classical shape descriptor chose the wrong component in 2/36 and declined in 2/36. On non-glare scenes DINOv3 selection is strictly worse than the classical selector. `dinov3_ref_sam2` passes the gate by a single scene because SAM rescues glare scenes, not because the selection is good. Its patch-resolution region is useless as a boundary on its own (36/36 failures before refinement, 18/36 after).

6. **The simulated prior was a poor stand-in for a model, in both directions.** It never picks the wrong object or misses (0/36 failures after refinement), which no real method achieved; and its boundary is far worse than a real mask (2.7 mm bias before refinement against 0.40 mm for SAM; 0.71 mm against 0.13 mm after). Earlier "hybrid" numbers built on it say little about what a model would deliver.

### How much of this is an artefact of synthetic images

- **The glare is procedural.** It is an additive Gaussian blob in the part's plane with no specular physics. The roadmap already says glare experiments are meaningful only at tier C or R (L5). The learned win is therefore on the least trustworthy part of the simulator. It is a reason to run L5 at tier C, not a result to quote for a real cell.
- **The images are out of distribution for the models, in a direction that hurts text and features.** Flat grey silhouettes with a sinusoidal texture have no material, shading or semantics. That plausibly explains why part names fail in SAM 3 and why DINOv3 features — computed on parts that differ only in outline — separate kidney from bracket poorly. Real parts with real appearance could be easier for both. This cuts against the learned methods and cannot be resolved at tier B.
- **The images are also kinder to classical vision than reality.** Uniform albedo, a strictly linear illumination tilt (exactly what the planar flattening removes), no shadows, no depth, no touching parts. The classical 0/24 is a statement about this rasteriser.
- **The classical glare failure was not attacked.** Settings were frozen before the held-out run. A classical remedy exists in principle — exclude saturated pixels from the mask, or match the taught outline as a template (`ShapeMatcher`, already used for P3) — and was not tried. Until it is, "SAM beats classical under glare" means "SAM beats *thresholding* under glare".
- **N is small.** 36 held-out scenes, 12 per family, two part shapes, one camera, one seed set.

### What this experiment can and cannot show

It can show: that real models run through the offline protocol and that the frozen files replay in Rust; that the classical refinement recovers metric accuracy from a learned mask; that on these images a competent classical pipeline removes the clutter/texture failure; that a thresholded mask breaks under a saturating blob where a promptable segmenter does not.

It cannot show: how any of these models behave on real industrial images; that a learned model is needed in a real cell; that SAM 3 text prompts or DINOv3 features are weak in general; anything about speed on an embedded device.

## DINOv3 — the experiment that ran, and the two that did not

Candidate (i), one-shot "find this part", ran as part of L1 because it could be evaluated on the same scenes with the same discipline (`dinov3_ref`, `dinov3_ref+otsu_component`, `dinov3_ref_sam2`, and the selection table: right object in 29/36 held-out scenes, on a distractor in 7/36).

Method: DINOv3 ViT-S/16 on the image upscaled 2× (feature cell = 8 image pixels). Patches of the teach image that lie at least 60 % on the part form a foreground set, patches clear of it a background set. Each query patch gets `max cosine to foreground − max cosine to background`; connected regions of positive score are candidates; each region is scored by the mean best-match similarity between its patches and the teach foreground in both directions; the best region wins and its strongest patch is the selected point. Rotating the teach image by quarter turns as augmentation was tried on the development split and made selection worse (11/13 against 12/13), so it is off.

Why it lost: the candidates differ only in outline. A patch in the middle of a flat grey bar looks like a patch in the middle of a flat grey bracket. The classical descriptor measures exactly the property that differs. The honest place to test feature-based selection is where appearance, not outline, identifies the part, or where no clean component exists (touching or overlapping parts) — tier C or R.

Candidates (ii) dense correspondence for teach-and-repeat (L4) and (iii) pose initialisation for re-acquisition (L3) were not run; their designs (data, baseline, metric, gate) are in the roadmap. See the M2 update below for the formal go/no-go decision at tier B.

## Milestone M2 update (`Q1a`, `Q1b`, `C10`) — closing L1 at tier B

Milestone M2 directly tested the three remaining tier B caveats on L1 (`vg-cli learned-eval --q1a`, `--shading lit`, `--include-overlap`, stored under `assets/priors/learned/l1_clutter_lit/`, verified without Python by `crates/vg-studies/tests/l1_learned_priors.rs`):

1. **`Q1a` Classical glare remedies (Flat held-out, N = 36):**
   - **Intensity-only glare suppression (`GlareSuppressConfig`, `classical_glare_mask_{click,shape_select}`)** — computes Otsu strictly below `225` DN, trims bright halos above `median + 4.5 * MAD`, fills enclosed interior holes, and closes notches (`radius = 2` px) — **fails to close the glare gap (`12/36` failures, vs `11/36` without it)**. A Gaussian glare skirt centred near the boundary raises adjacent background intensity to part grey levels (~150–180 DN), so any intensity threshold merges the skirt into the foreground blob.
   - **Taught outline template matching (`OutlineMatchPriorProvider`, `classical_outline_match:refined`)** — teaches a masked 360° `vision_metrology::matching::ShapeModel` from the same single reference image used by `ShapeSelectOtsuProvider` and DINOv3, clamping pixels at `225` DN after illumination flattening (`75.6 ms` CPU) — achieves **`0/36` failures** (`95%` Wilson CI `[0.0%, 9.6%]`, mean RMS `0.135 mm`, p95 max `0.439 mm`). Because `ShapeMatcher` correlates oriented gradient edges rather than raw grey thresholds, boundary glare cannot hijack the mask. Against `classical_outline_match:refined`, all reference-image and text learned rows **fail** (`dinov3_ref` `18/36` `p=0.0000`, `dinov3_ref_sam2` `10/36` `p=0.0020`, `sam3_text` `7/36` `p=0.0156`).
2. **`Q1b` Touching & overlapping parts + `C10` (`Shading::Lit`, N = 48 held-out = 36 non-overlap + 12 `overlap`):**
   - Extended `SceneShapeSpec` (`PartRenderStyle`) with per-distractor grey offsets (`±20..38` DN) and painter's `z_order` (`−1` / `+1`), casting soft contact shadows onto occluded parts under `Shading::Lit`.
   - Re-exported all 5 learned models (`325` entries on 65 scenes, Apple M4 Pro `mps`, `float32`) and evaluated both `N = 36` (non-overlap Lit) and `N = 48` (Lit + Overlap):

| Method (`:refined` or `:native`) | Operator input | Lit non-overlap `N=36` | `clutter` (`12`) | `low_contrast` (`12`) | `glare` (`12`) | `overlap` (`12`) | Total `N=48` [95% Wilson CI] | Mean RMS (mm) |
|---|---|---:|---:|---:|---:|---:|---|---:|
| `classical_otsu_largest:native` | none | 26/36 | 6 | 8 | 12 | 12 | 38/48 [65.7%, 88.3%] | 0.203 |
| `classical_flat_shape_select` | reference image | 11/36 | 0 | 0 | 11 | 12 | 23/48 [34.5%, 61.7%] | 0.205 |
| `classical_flat_click` | click | 11/36 | 0 | 0 | 11 | 12 | 23/48 [34.5%, 61.7%] | 0.205 |
| `classical_glare_mask_click` | click | 12/36 | 0 | 0 | 12 | 12 | 24/48 [36.3%, 63.7%] | 0.160 |
| `classical_outline_match` | reference image | **0/36** | **0** | **0** | **0** | **0** | **0/48** [0.0%, 7.4%] | 0.196 |
| `sam2_click` | click | 2/36 | 0 | 1 | 1 | 3 | 5/48 [4.5%, 22.2%] | 0.219 |
| `sam3_click` | click | 1/36 | 0 | 0 | 1 | 2 | 3/48 [2.1%, 16.8%] | 0.218 |
| `sam3_text` | text phrase | 5/36 | 0 | 2 | 3 | 4 | 9/48 [10.2%, 31.9%] | 0.186 |
| `dinov3_ref_sam2` | reference image | 8/36 | 1 | 3 | 4 | 7 | 15/48 [19.9%, 45.3%] | 0.185 |
| `dinov3_ref` | reference image | 15/36 | 1 | 4 | 10 | 12 | 27/48 [42.3%, 69.3%] | 0.515 |

- **Gate outcome (`l1_gate_best_classical`, Lit + Overlap, `N = 48`):**
  - **When a clean teach image is available (`reference_image` or fixed class):** **`classical_outline_match:refined` wins cleanly (`0/48` failures vs `9/48`..`27/48` learned; sign test `p = 0.0000`..`0.0039`)**. All teach/text learned methods **fail** the M2 gate against `ShapeMatcher` on both Flat (`N = 36`) and Lit+Overlap (`N = 48`).
  - **When NO shape template exists (1 operator click on an unseen shape):** **`sam3_click` (`3/48`, `20/0` wins, `p = 0.0000`) and `sam2_click` (`5/48`, `19/1` wins, `p = 0.0000`) decisively beat click-only thresholding (`23/48`, which merges `12/12` touching/overlapping parts and `11/12` glare parts)** with no accuracy degradation (`0.153–0.156` vs `0.204–0.205 mm` common RMS).
  - **Effect of `Shading::Lit` (`C10`):** On the 36 non-overlap scenes, realistic shading + soft contact shadows slightly *improved* learned click/text rows (`sam3_click` `3 -> 1/36`, `sam2_click` `3 -> 2/36`, `sam3_text` `7 -> 5/36`, `dinov3_ref_sam2` `10 -> 8/36`) while leaving `classical_flat_*` (`11/36`) and `classical_outline_match` (`0/36`) unchanged.

### Go / No-Go Decision for L3 and L4 at Tier B

- **L3 (learned re-acquisition after loss) at Tier B — NO-GO (defer to Tier C / Stereo):** `OutlineMatchPriorProvider` (`ShapeMatcher`) is already the classical P3 Tier-3 initialiser and achieves `0/48` failures across clutter, low contrast, procedural glare, and touching/overlapping rigid shapes in `~80 ms` CPU once verified against a live frame (`H16`). Adding an image-sequence export just to run SAM 2 / SAM 3 / CoTracker at Tier B would test against a solved baseline. Revisit L3 only after Tier C physically based rendering (`R2`) introduces genuine material/shadow/motion-blur appearance shifts or multi-object self-occlusion in 3D stereo guidance.
- **L4 (teach-and-repeat dense correspondence across variants) at Tier B — NO-GO (defer to Tier C):** While non-similarity part shape changes (`Bracket` aspect changes, new holes) defeat rigid `ShapeMatcher`, Tier B renders untextured uniform-albedo grey shapes with global sinusoidal shading, stripping out the semantic/textural cues needed for fair correspondence evaluation (`Q1c`/`Q1d`). Defer L4 to Tier C (`R2`) where surface markings, bevels, and physical appearance variation exist.

## G7 scene identity (`U1`, `U4`) — a real proposer against a classical appearance check

[`g7-scene-identity-study.md`](g7-scene-identity-study.md) (pre-registered, tier B, held-out N = 200 per condition). A real proposer — SAM 2.1 Hiera tiny instances (Apache-2.0) plus one-shot identity against a teach image with DINOv3 ViT-S/16 (DINOv3 License, custom Meta, gated) or PE-Core-S/16 (Apache-2.0) — was compared with the strongest classical method given the same teach image: the classical survey search plus a per-material appearance check. The check alone fixes the identity failure (3 → 196/200 with a brighter twin, 19 → 199/200 with a same-brightness marked twin). Every learned arm fails the gate in every condition (12/12, smallest p = 0.50), at 1.1–2.0 s of CPU per frame against 0.45 s for the whole classical search; the learned identity features did no better than plain intensity statistics on SAM's instances. SAM 3 (SAM License, custom Meta, gated) was tried on dev by text and dropped for its 3–14 s per call. **Negative result at tier B**; what would have to be true for a learned proposer to win is listed in the study.

## Next experiments

1. **Tier C (`R2`, T6) for L2–L5 and appearance-identified parts (`Q1c`/`Q1d`)**: re-evaluate zero-shot promptable segmentation, DINOv3 correspondence, and L3/L4 on physically rendered metallic/brushed scenes once `R2` lands.
2. **Distillation target (`E4`)**: only after Tier C establishes a genuine learned win on untaught / open-vocabulary acquisition (or genuine semantic re-acquisition), distil the winning narrow proposal step for the i.MX 95 NPU.

## Survey: candidate model families

Facts in this section were checked on 2026-12-06 against the Hugging Face model cards / repository metadata, the projects' GitHub licence files and arXiv. Parameter counts are the safetensors totals reported by the Hugging Face API unless stated. Where two primary sources disagree it is said. "Uncertain" marks anything not confirmed from a primary source. Latency classes are from the cited sources or from our own measurement on an Apple M4 Pro; **no model in this list has been run on an i.MX 95 by us, and we found no vendor measurement of any of them on that device.**

Embedded reference point: NXP documents the i.MX 95 NPU as an "eIQ Neutron N3-1024S" (data sheet IMX95CEC Rev. 10.0) rated "8 eTOPS at 1 GHz", and the i.MX Machine Learning User's Guide (UG10166) says Neutron-S "targets quantized Convolutional Neural Networks (CNN) and supports 8 bit weights and 8/16 bit activations", runs TFLite models converted offline by the neutron-converter, and falls back to the Cortex-A cores for unsupported operations. Partner listings on NXP's page quote "2 TOPS", which disagrees with the data sheet. Support for attention / vision-transformer operators on the NPU is **uncertain** (not stated in UG10166). The practical reading: a ViT-based foundation model is a desktop-side teacher or an offline tool; what runs on the device would be a small quantised CNN distilled for one narrow task (roadmap E4).

### 1. Promptable segmentation — SAM 2.1, SAM 3

- **What it would replace or augment here.** The acquisition step of E2 / G1 (`extract_unknown_contour`: threshold → connected components → largest loop), as a proposal for `extract_contour_from_prior`. Later: re-acquisition after loss (L3) through the video memory.
- **Classical baseline to beat.** Illumination flattening + Otsu + component selection by taught shape descriptor or by click (`classical_flat_shape_select`, `classical_flat_click`).
- **Failure mode addressed.** A threshold cannot separate the part from something of the same grey level that touches it in the image (glare halo, shadow, a touching part). A segmenter uses shape and boundary continuity.
- **Cost.** SAM 2.1 Hiera tiny: 38.96 M parameters, 156 MB, the project README lists 91.2 FPS on a GPU; measured here 0.26 s per 640 × 480 image on CPU. SAM 3: 859.9 M parameters by the API (the project README says 848 M), 3.28 GB weights; measured here 2.5–2.8 s per image on CPU. Efficient relatives with public weights: EdgeTAM (13.9 M parameters, Apache-2.0, card: "16 FPS on iPhone 15 Pro Max"), EfficientTAM, EfficientSAM, MobileSAM (Apache-2.0 on GitHub). EfficientSAM3 exists; its licence status is unclear (derived from SAM-licensed weights, no licence file in the repository). None is a quantised CNN; NPU feasibility on i.MX 95 is **uncertain**, CPU fallback likely.
- **Licence.** SAM 2.1: `apache-2.0`, not gated. SAM 3: gated, "SAM License" (custom; commercial use is not excluded, but ITAR-controlled, military, nuclear, espionage and weapons uses are prohibited and redistribution must carry the agreement).
- **Papers.** SAM 2: Ravi et al., 2024, arXiv 2408.00714. SAM 3: Carion et al., 2025, arXiv 2511.16719.
- **Verdict: try now — done (L1).** See the results above.

### 2. Self-supervised dense features — DINOv2 / DINOv3 and what is built on them

- **What it would replace or augment.** (i) "Which of these objects is the taught part?" from one teach image — replaces shape-descriptor or template selection; (ii) dense correspondence from a taught image to a new image of a moved or modified part, to transfer taught path points (G6 / L4); (iii) coarse pose initialisation for re-acquisition (L3).
- **Classical baseline to beat.** (i) `ShapeSelectOtsuProvider` (area, compactness, first Hu invariant); (ii) rigid / similarity registration of the taught contour (`ShapeMatcher`); (iii) P3 global shape matching.
- **Failure mode addressed.** Classical selection needs a clean component per object; classical registration needs the variant to be a similarity transform of the reference. Dense features are claimed to give part-level correspondence across appearance and moderate shape change: the DINOv3 abstract claims "high-quality dense features … significantly surpassing previous self- and weakly-supervised foundation models" without fine-tuning (Siméoni et al., 2025, arXiv 2508.10104); Amir et al. (2021, arXiv 2112.05814) show DINO-ViT features carry well-localised part semantics.
- **Built on it.** Reference-based segmentation: CNOS (Nguyen et al., 2023, arXiv 2307.11067; SAM proposals matched to DINOv2 descriptors of CAD renders; MIT), Matcher (Liu et al., 2023, arXiv 2305.13310; BSD-2-Clause), No-Time-To-Train (Espinosa et al., 2025, arXiv 2507.02798; Apache-2.0). Correspondence and robotics: "A Tale of Two Features" (Zhang et al., 2023, arXiv 2305.15347), D³Fields (Wang et al., 2023, arXiv 2309.16118; MIT), DINOBot (Di Palo et al., 2024, arXiv 2402.13181). Pose: FoundPose (below).
- **Cost.** DINOv3 ViT-S/16: 21.6 M parameters, 82 MB; measured here 0.37 s per 1280 × 960 input on CPU (0.2 s on MPS). Patch size 16 px: a feature cell is 8 px of the original image at 2× upscaling, so the output is a *where*, never a boundary. DINOv3 also ships ConvNeXt variants (29–198 M parameters), which are CNNs and therefore the more plausible distillation targets for a Neutron-class NPU; not tried.
- **Licence.** DINOv3: gated, "DINOv3 License" (custom; same prohibited-use clause as the SAM License). DINOv2: Apache-2.0.
- **Verdict: try now — candidate (i) done; (ii) and (iii) designed, see the roadmap.**

### 3. Open-vocabulary detection — Grounding DINO, OWLv2, LLMDet, YOLO-World

- **What it would replace or augment.** Naming the part by text without a template (L2), producing a box that prompts a segmenter. SAM 3 already combines both steps.
- **Classical baseline to beat.** None without a template; with one, shape-descriptor selection.
- **Failure mode addressed.** No template or teach image exists for the part.
- **Cost.** Grounding DINO tiny 172.3 M parameters, base 232.8 M; OWLv2 base 155.0 M; LLMDet tiny 172.9 M. YOLO-World abstract: "35.4 AP with 52.0 FPS on V100"; it can bake a fixed vocabulary into the weights and is the only CNN-style candidate, hence the most plausible on an NPU (**uncertain**, not tested).
- **Licence.** Grounding DINO, OWLv2, LLMDet: `apache-2.0`. YOLO-World: GPL-3.0 (commercial licence on request); the Ultralytics package is AGPL-3.0.
- **Papers.** Liu et al., 2023, arXiv 2303.05499; Minderer et al., 2023, arXiv 2306.09683; Fu et al., 2025, arXiv 2501.18954; Cheng et al., 2024, arXiv 2401.17270.
- **Verdict: try later.** Our SAM 3 text result says shape words work poorly on flat synthetic shapes; a text-prompted detector should be judged on tier C or R images, where parts have names that correspond to appearance.

### 4. Point tracking — CoTracker3, TAPIR / BootsTAPIR / TAPNext

- **What it would replace or augment.** The fast local channel during occlusion or part motion (E3 / L3): carry taught points through frames where the edge tracker loses the contour.
- **Classical baseline to beat.** `corr::displacement` local re-registration plus the Darboux-frame estimator (P3, G4), which already meet their gates at tier B.
- **Failure mode addressed.** Loss of the contour under viewpoint change, partial occlusion or motion blur, where a contour model has no texture to hold on to.
- **Cost.** CoTracker3 checkpoints about 102 MB each, an online mode exists. TAPIR causal checkpoint 127 MB; the project README states online TAPIR runs "~17 fps on 480x480 images on a quadro RTX 4000". GPU-class; embedded feasibility **uncertain**.
- **Licence.** CoTracker3: `cc-by-nc-4.0` (non-commercial). TAPIR / BootsTAPIR / TAPNext: Apache-2.0 for code and checkpoints.
- **Papers.** Karaev et al., 2024, arXiv 2410.11831; Doersch et al., 2023, arXiv 2306.08637; Zholus et al., 2025, arXiv 2504.05579.
- **Verdict: try later.** A tracker needs an image *sequence* with realistic texture. The tier B parts are untextured apart from a global sinusoid that is fixed to the part, which would make the test meaningless. Needs tier C or R, and the offline protocol extended to sequences.

### 5. 6D pose of novel objects — FoundationPose, MegaPose, GigaPose, FoundPose, SAM-6D

- **What it would replace or augment.** `measure_part_pose` (silhouette registration to a nominal planar outline) in G1, for parts that are not planar or not seen fronto-parallel.
- **Classical baseline to beat.** Contour registration: 0.009 mm / 0.040° maximum error on tier B planar parts. Nothing learned will beat that on this task.
- **Failure mode addressed.** Non-planar parts, unknown stand-off, textured or cluttered scenes where the silhouette is not extractable.
- **Cost and inputs.** FoundationPose: RGB-D + intrinsics + first-frame mask + a mesh (or a few reference views). MegaPose: RGB (depth optional) + mesh + 2D box. GigaPose: RGB + templates rendered from CAD. FoundPose: RGB + 3D model, training-free on frozen DINOv2. SAM-6D: RGB-D + CAD. All assume a 3D model and, for the strongest ones, a depth camera; the simulated cell has neither.
- **Licence.** FoundationPose: NVIDIA Source Code License, research / evaluation only. MegaPose: Apache-2.0. GigaPose: MIT. FoundPose: CC BY-NC 4.0. SAM-6D: no licence file (none granted).
- **Papers.** Wen et al., 2023, arXiv 2312.08344; Labbé et al., 2022, arXiv 2212.06870; Nguyen et al., 2023, arXiv 2311.14155; Örnek et al., 2023, arXiv 2311.18809; Lin et al., 2023, arXiv 2311.15707.
- **Verdict (updated 2026-12-08): relevant as a proposer, not as the measurement.** G7 (ADR 0016) now tracks and follows a CAD-known 3D part, and ADR 0017 gives it a survey-and-understand stage with a proposal plug point. A 6D-pose model fits there as a **second proposer** (`F27`, roadmap `U7`): its pose would seed or narrow the classical chamfer search, which still measures and verifies; it never drives the robot by itself. The cell is monocular RGB (no depth), so RGB methods with a mesh come first (MegaPose, Apache-2.0; GigaPose, MIT); FoundationPose and FoundPose stay out for licence reasons. Worth running only on tier C survey frames, and only against the ADR 0017 §6 gate. For planar G1 parts the earlier verdict stands: contour registration is two orders of magnitude finer.

### 6. Monocular and stereo depth — Depth Anything V2 / 3, Depth Pro, FoundationStereo

- **What it would replace or augment.** The constant stand-off / known plane normal that IBVS and the hybrid law take from the task (G1 open item), or a coarse surface estimate for E5.
- **Classical baseline to beat.** Calibrated laser triangulation (G3: ≤ 0.6 mm cross-track on a tilted plane) and the known work plane.
- **Failure mode addressed.** Unknown or varying stand-off without a structured-light sensor.
- **Cost.** Depth Anything V2 Small 24.8 M parameters (relative depth only); Depth Anything 3 Small 34.3 M by the API (its README table says 0.08 B — sources disagree); Depth Pro 952 M, card: "2.25-megapixel depth map in 0.3 seconds on a standard GPU", metric without intrinsics.
- **Licence.** Depth Anything V2 Small: `apache-2.0`; Base / Large: `cc-by-nc-4.0`. Depth Anything 3 Small / Base: `apache-2.0`; Large: `cc-by-nc-4.0`. Depth Pro: `apple-amlr`, research only. FoundationStereo: NVIDIA licence, research only (a commercial variant is offered through NGC).
- **Papers.** Yang et al., 2024, arXiv 2406.09414; Lin et al., 2025, arXiv 2511.10647; Bochkovskii et al., 2024, arXiv 2410.02073; Wen et al., 2025, arXiv 2501.09898.
- **Verdict: revisit alongside Stereo (`F19–F22`) and Tier C (`R2`).** Calibrated stereo (wrist & ceiling) is now an active guidance track (`F19–F22`) providing exact metric depth and 3D surface normals across G1, G2, and G3; learned monocular/stereo depth remains deferred until Tier C and will only earn a place if it improves global initialization/recovery over calibrated triangulation (`Q9`).

### 7. Feature matching — LightGlue (+ SuperPoint / ALIKED / DISK), LoFTR / EfficientLoFTR, RoMa, MASt3R

- **What it would replace or augment.** Teach-and-repeat on the *same* part (rigid transfer of taught points, G6) and re-localisation after a jump (L3).
- **Classical baseline to beat.** Contour / shape registration, which needs no texture.
- **Failure mode addressed.** Textured parts whose outline is occluded or ambiguous (symmetric outlines).
- **Cost.** LightGlue matcher 13.6–13.7 M parameters; project README: "150 FPS @ 1024 keypoints" on an RTX 3080, "20 FPS @ 512 keypoints" on a desktop CPU. EfficientLoFTR 16.05 M parameters, card: 35.6 ms per 640 × 480 pair on an RTX 3090. MASt3R 688.6 M.
- **Licence.** LightGlue code and weights: Apache-2.0; the SuperPoint weights it is usually paired with are non-commercial research only (Magic Leap); ALIKED is BSD-3-Clause and DISK weights Apache-2.0, so ALIKED / DISK + LightGlue is the permissive combination. LoFTR: Apache-2.0. EfficientLoFTR: the Hugging Face card says `apache-2.0` while the GitHub licence file is a "Project Registration License" — sources disagree. RoMa: MIT. MASt3R: CC BY-NC-SA 4.0.
- **Papers.** Lindenberger et al., 2023, arXiv 2306.13643; Sun et al., 2021, arXiv 2104.00680; Wang et al., 2024, arXiv 2403.04765; Edstedt et al., 2023, arXiv 2305.15404; Leroy et al., 2024, arXiv 2406.09756.
- **Verdict: try later, and only on textured real parts.** Keypoint matchers need repeatable texture; the tier B parts have none of their own.

### Summary

| Family | Augments | Verdict | Reason |
|---|---|---|---|
| Promptable segmentation (SAM 2.1, SAM 3) | acquisition proposal | **try now — done** | measured in L1 |
| Dense features (DINOv3) | one-shot part selection; later correspondence | **try now — (i) done** | measured in L1; L4 and L3 designed |
| Open-vocabulary detection | naming a part without a template | try later | meaningful only on tier C / R images |
| Point tracking | fast channel under occlusion | try later | needs textured sequences |
| 6D pose of novel objects | part pose for non-planar parts | not relevant now | planar tasks; needs 3D model and mostly depth |
| Monocular / stereo depth | stand-off, surface | defer learned; stereo active (`F19–F22`) | calibrated stereo active for G1–G3; learned depth waits for tier C |
| Feature matching | rigid teach-and-repeat | try later | needs textured parts |
