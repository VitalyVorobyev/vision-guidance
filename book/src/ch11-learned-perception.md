# Learned perception

## The idea

The perception of chapter 6 is built from fixed rules: threshold, trace, look across
the edge. Rules of this kind measure very well and decide badly. They place an edge to
a few hundredths of a pixel, and they pick "the largest bright region" as the part,
which is wrong as soon as something larger and brighter lies on the table.

Models trained on very large collections of images have the opposite character. A
segmentation model, given a click or a short phrase, returns the region of the object
that was meant, in scenes for which nobody wrote a rule. Its boundary, however, is the
edge of a mask: correct to a pixel or two, with no model of blur, no calibration and
no statement of accuracy.

The two are therefore combined, with a strict division of labour that this project
states as a rule:

> **Learned models propose; classical subpixel refinement measures.**

A model answers *which region is the part*. Its answer is a coarse polygon. The
two-pass edge refinement of chapter 6 then locates the edge near that polygon, and the
calibrated geometry of chapter 4 turns it into millimetres. No number that reaches a
controller comes from a network.

A second rule decides whether a model is worth having at all:

> A model earns a place in a pipeline only where it **lowers the failure rate without
> degrading metric accuracy**, against the **strongest classical method that receives
> the same operator input**.

This chapter describes two families of models, the protocol under which they were run,
and one study that tested them against that rule. The study is small and its images are
synthetic. Its result is mixed, and the reading at the end of the chapter says where
the learned methods helped, where they did not, and how little can be concluded.

## Where a model can add value, and where it cannot

| Step | What is needed | Can a learned model supply it? |
|---|---|---|
| Finding the object among others | a decision about identity | **yes**: this is what such models are trained for |
| Finding the object again after loss | the same, on a later frame | plausibly; not tested here |
| Transferring taught points to a different part | correspondence between two objects | plausibly; not tested here |
| Locating the edge | a position to 0.05 px, with known error behaviour | **no**: a mask boundary is a classification of pixels, not a measurement |
| Lifting to the table | calibrated geometry | **no**: this is a computation, not an inference |
| Deciding to move | determinism, stated uncertainty, fail-closed behaviour | **no** |

The first three rows are *proposals*: an error in them is a wrong hypothesis that a
later, independent check can reject (chapter 10 does exactly this for global
re-localisation). The last three are *measurements and decisions*: an error in them
moves the robot. The rule above keeps models on the upper side of that line.

## Promptable segmentation

### What the model is

A *promptable segmentation* model takes an image and a *prompt*, a cheap indication of
what is meant, and returns a *mask*: one value per pixel saying whether the pixel
belongs to the indicated object. The Segment Anything Model (SAM; Kirillov et al.
2023) introduced the structure that its successors keep:

1. An **image encoder**, a large vision transformer, turns the image into a grid of
   feature vectors (an *embedding*) once per image. This is almost all of the
   computation.
2. A **prompt encoder** turns a point, a box or a rough mask into vectors of the same
   kind.
3. A small **mask decoder** combines the two and outputs masks.

A single click is ambiguous: a point on a bracket could mean the bracket, a hole in it,
or everything that touches it. The decoder therefore returns **three candidate masks**
with a predicted quality for each (an estimate of the intersection-over-union the mask
would have with the intended object). The caller picks one.

**SAM 2** (Ravi et al. 2024) extends this to video with a memory of earlier frames and
uses a hierarchical encoder (Hiera) that comes in several sizes. This project uses the
smallest, **SAM 2.1 Hiera tiny** (about 39 million parameters), on single images only.

**SAM 3** adds a second kind of prompt: a short noun phrase. Given a phrase, the model
returns *every* instance in the image that it judges to match, each with a score. Its
developers call this promptable concept segmentation. The same weights also contain a
click-prompted head of the SAM 2 kind. SAM 3 is much larger (about 860 million
parameters as reported by the model repository).

### What it outputs, and what this project does with it

The sidecar code (`ml/vg_ml/learned.py`) makes the following choices, all recorded in
the manifest of the study.

| Method key | Model | Prompt | Choice among outputs |
|---|---|---|---|
| `sam2_click` | SAM 2.1 Hiera tiny | one positive click | the mask with the highest predicted IoU of the three |
| `sam3_click` | SAM 3, click-prompted head | one positive click | the same |
| `sam3_text` | SAM 3, phrase-prompted | one phrase | instances with score ≥ 0.5; the highest-scoring one; mask threshold 0.5 |

```python
masks = np.asarray(masks).reshape(-1, gray.shape[0], gray.shape[1])
best = int(np.argmax(scores))
return masks[best] > 0, float(scores[best]), wall_ms
```

The mask is then reduced to a polygon in plain NumPy (`ml/vg_ml/masks.py`): the
connected component under the click (or the largest), its outer boundary traced, and
the boundary simplified with the Ramer–Douglas–Peucker algorithm at 0.75 px. That
polygon, with the model's name, weights revision and licence, is a `PriorProposal`
(chapter 6). **If a phrase matches nothing, no file is written** and the scene counts
as a failure; nothing falls back to another method.

A mask is defined on the pixel grid. Its boundary inherits the staircase of chapter 6
and adds the model's own uncertainty about where the object ends. The study measures
this: 0.39–0.50 mm median error for the masks as returned, at 0.76 mm per pixel
(figure 11.2).

## Self-supervised dense features

### What the model is

The second family has no notion of an object or a prompt. A model of the DINO family
(Caron et al. 2021; Oquab et al. 2023 for DINOv2) is a vision transformer trained
*without labels*: two differently cropped and distorted views of the same image are
passed through a "student" and a "teacher" network, and the student is trained to
reproduce the teacher's output. Nothing tells the network what is in the image. It
must nevertheless learn features that are stable under the distortions and that
distinguish one image from another.

A vision transformer cuts the image into square *patches* (16 × 16 px for the model
used here) and outputs one feature vector per patch. The useful empirical finding is
that these **patch features are similar for patches that show similar things**: the
same part of an object in two different images gives nearby vectors. That makes them
usable for *correspondence* and for *finding* a taught object, with no training on the
task.

This project uses **DINOv3 ViT-S/16**, the small variant (about 22 million
parameters), as a frozen feature extractor.

### Similarity of patches

Feature vectors are compared by their *cosine similarity*, the cosine of the angle
between them:

$$
\operatorname{sim}(\mathbf{a}, \mathbf{b}) = \frac{\mathbf{a}\cdot\mathbf{b}}{\lVert\mathbf{a}\rVert\,\lVert\mathbf{b}\rVert}. \tag{11.1}
$$

It is 1 for vectors of the same direction and near 0 for unrelated ones. The code
normalises every feature to unit length once, after which (11.1) is a dot product and
all similarities between two images are one matrix product.

### One-shot selection: "find this part"

The method `dinov3_ref` answers *which object in this image is the part I showed you
once* (class `DinoReference`).

**Teaching.** One *teach image* shows the part alone. Its patches are split by how
much of each lies on the part (the part's mask in the teach image is an Otsu
threshold): at least 60 % gives the *foreground set* $F$, at most 5 % the *background
set* $B$.

**Scoring patches.** For a patch feature $\mathbf{q}$ of the query image,

$$
\text{score}(\mathbf{q}) = \max_{\mathbf{f}\in F}\,\mathbf{q}\cdot\mathbf{f} \;-\; \max_{\mathbf{b}\in B}\,\mathbf{q}\cdot\mathbf{b}. \tag{11.2}
$$

A patch scores positive if it looks more like some patch of the part than like any
patch of the empty table. The score map is smoothed with a 3 × 3 box.

**Scoring regions.** Positive patches form connected regions; regions of fewer than
six patches are dropped. Several objects usually survive, because any grey object
looks more like the grey part than like the background. Each region $R$ is therefore
scored by how well its patches and the taught patches match *in both directions*:

$$
\text{match}(R) = \tfrac12\Bigl(\operatorname*{mean}_{\mathbf{q}\in R}\,\max_{\mathbf{f}\in F}\mathbf{q}\cdot\mathbf{f}
\;+\; \operatorname*{mean}_{\mathbf{f}\in F}\,\max_{\mathbf{q}\in R}\mathbf{q}\cdot\mathbf{f}\Bigr). \tag{11.3}
$$

The first term asks whether everything in the region resembles something on the part.
The second asks whether every piece of the part is found somewhere in the region, so
that a region showing only a fragment of a similar object scores lower.

```python
sim_fg = flat @ taught["fg"].T  # [N, F]
score = (sim_fg.max(axis=1) - (flat @ taught["bg"].T).max(axis=1)).reshape(gh, gw)
...
s = sim_fg[region.reshape(-1)]  # [R, F]
match = 0.5 * (float(s.max(axis=1).mean()) + float(s.max(axis=0).mean()))
```

The best region wins, and its highest-scoring patch is the *selection point*.

**Resolution.** The image is enlarged by a factor of two before the network, so one
feature cell covers 8 × 8 px of the original image, about 6 mm on the table. The
output is a *where*. It is never a boundary. Three methods are built on it:

| Method key | Selection | Boundary proposal |
|---|---|---|
| `dinov3_ref` | DINOv3 | the selected region itself, at patch resolution |
| `dinov3_ref+otsu_component` | DINOv3 | the classical thresholded component under the selection point |
| `dinov3_ref_sam2` | DINOv3 | SAM 2.1 tiny, prompted with the selection point as a click |

The last is fully automatic: one teach image per part type, no input per scene.

## The offline protocol

A learned model brings three problems into a project that insists on reproducible,
seeded results: a very large dependency, behaviour that can change with library
versions and hardware, and the temptation to attribute a result to a model that did
not produce it. The project's answer (ADR 0010) is that **models run offline and their
outputs are frozen**.

```text
vg-cli learned-scenes  ──>  runs/learned/<study>/        tier B PNG images (not committed)
                              scenes.json                 truth-free index
                                     │
                                     ▼
Python sidecar: vg-ml-export-study  (torch, transformers; optional extra)
                                     │
                                     ▼
assets/priors/learned/<study>/       committed, small
    manifest.json                    provenance, one entry per (scene, method)
    <method>/<scene>.json            the coarse polygon
                                     │
                                     ▼
vg-cli learned-eval  ──  refinement  ──  scoring against truth   (Rust only; what CI runs)
```

### Why offline

- **Determinism.** The Rust evaluation reads polygons from files. It gives the same
  tables on every machine, with no Python and no model.
- **A model-free build.** The default installation and continuous integration never
  download `torch` or weights. The test `crates/vg-studies/tests/l1_learned_priors.rs`
  replays the frozen files and compares the outcome with the committed
  `results.json`.
- **Provenance.** Each prior file carries the model's repository, the 40-character
  commit of the weights and the licence. The manifest adds the SHA-256 of the weights
  file, device, numeric type, seed, method parameters, library versions, the prompt
  actually given, the run time, and a fingerprint of the image (48 block means). On
  replay, Rust re-renders the scene from its seed and refuses a prior whose fingerprint
  does not match. A backend that cannot run raises an error; it never substitutes
  another model, so a file cannot carry the name of a model that did not write it.

The cost: a frozen file is as trustworthy as the run that wrote it, and reproducing
that run needs access to the models. The protocol also covers single images only. A
model inside a control loop would need a prior per frame of a fixed sequence, or an
online connection; neither exists.

### Truth isolation, and what a prompt is

The scenes are rendered by the simulator, which knows where everything is. None of
that may reach a model (chapter 2). The index file given to the sidecar contains, per
scene, only:

| Field | What it is |
|---|---|
| `image` | the rendered PNG |
| `target` | which taught part is wanted (kidney or bracket) |
| `text_prompt` | one fixed phrase per part type |
| `operator_click_px` | one pixel inside the part |
| `references` | one teach image per part type |
| `split`, `family`, image size, fingerprint | bookkeeping |

It contains no pose, shape parameter, boundary, seed or render setting. The sidecar
refuses an index that has any such key, and a Rust test pins the exact set of keys.

Two of these fields deserve scrutiny, because a prompt is information.

**The phrase** is the same for every scene with that part: `"C-shaped object"` for the
kidney and `"gray L"` for the bracket. It carries no geometry of any scene. It was,
however, *chosen*: about twenty candidates per part were tried on the development
scenes. The obvious names failed. "Kidney-shaped part", "L-shaped bracket", "bracket"
and "part" returned no instance on any development scene, and "light gray shape"
returned every object.

**The click is generated from ground truth.** The harness draws one pixel uniformly
from those at least 6 mm inside the true part. This is declared, not hidden: the click
is a **simulated operator input**. It stands for a person pointing at the part on a
screen, which is precisely what a click prompt is in use. It tells the method that the
part contains this pixel. It carries no boundary, pose or scale. The consequence for
the experiment is the important part: a method that receives a click may be compared
only with a classical method that **receives the same click**.

**The teach image** shows the part alone at a fixed pose that occurs in no scene. The
classical shape selector described below is taught from the same image.

### The models, exactly

From `assets/priors/learned/l1_clutter/manifest.json`:

| Model | Repository @ weights revision | Licence as recorded | Gated |
|---|---|---|---|
| SAM 3 | `facebook/sam3` @ `3c879f39826c281e95690f02c7821c4de09afae7` | SAM License | yes |
| SAM 2.1 Hiera tiny | `facebook/sam2.1-hiera-tiny` @ `de431c4043854a71d8101e17995dfe596bf101a5` | `apache-2.0` | no |
| DINOv3 ViT-S/16 | `facebook/dinov3-vits16-pretrain-lvd1689m` @ `114c1379950215c8b35dfcd4e90a5c251dde0d32` | DINOv3 License | yes |

All were run on CPU (Apple M4 Pro) in 32-bit floating point, in evaluation mode with
seed 0, with torch 2.15.0 and transformers 5.25.1. Weights files: `model.safetensors`
with SHA-256 beginning `6d06f0a5` (SAM 3, 3.28 GB), `48c14467` (SAM 2.1 tiny, 0.15 GB)
and `4610ad75` (DINOv3, 0.08 GB); the full hashes are in the manifest.

**Licences.** SAM 2.1 is under Apache-2.0. SAM 3 and DINOv3 are under custom licences
of Meta, and their repositories require an access request. The manifest records, for
both, that section 1.b.v prohibits use for activities subject to ITAR or end uses
prohibited by trade controls, "including those related to military or warfare
purposes, nuclear industries or applications, espionage, or the development or use of
guns or illegal weapons", and that redistribution must carry a copy of the agreement.
The project's status file adds that these licences do not exclude commercial use, and
that this is a reading of the licence files and not legal advice. Shipping a product
on these models needs a licence review that nobody here has performed.

## The classical side, strengthened

The existing classical acquisition of chapter 6 is: Otsu threshold, largest bright
region. On the cluttered frame of experiment E2 it returns a distractor (boundary RMS 94.5 mm; tier B, seed 203, one image). Comparing a learned method with *that* would show an enormous improvement and
prove nothing: the baseline has no selection rule and no correction for uneven
lighting, and both are standard, cheap and decades old. A fair comparison first makes
the classical side as good as a competent engineer would. Two pieces were added to
`crates/vg-perception/src/prior/` for this purpose.

### Illumination flattening

A global threshold assumes that "bright" means the same everywhere. Under a lighting
gradient it does not: the background at one end of the image can be brighter than the
part at the other. `flatten_illumination` removes a first-order gradient in three
steps.

1. **Blur** with a 7 × 7 box (radius 3 px) to suppress fine texture.
2. **Sample the background.** The image is cut into blocks of 160 px. In each, the
   20th percentile of the blurred intensity is taken as the local background level:
   as long as the part covers less than 80 % of a block, a low percentile falls on the
   table.
3. **Fit and subtract a plane** $z = a + b\,u + c\,v$ through the block samples by
   least squares, with one pass that discards blocks far above the plane (those mostly
   covered by a part).

The result is the image with its background levelled. This removes exactly a linear
gradient and nothing more complicated.

### Selection by shape

`ShapeSelectOtsuProvider` picks among the thresholded regions the one that looks like
the taught part, using three numbers computed from the region's outline (the
`ShapeDescriptor`):

- the **area** $A$ in pixels;
- the **compactness** $4\pi A/P^{2}$ with $P$ the perimeter, which is 1 for a disc
  and small for elongated or ragged shapes;
- the **first Hu invariant** $(\mu_{20} + \mu_{02})/A^{2}$, where $\mu_{20}$ and
  $\mu_{02}$ are the second moments of the region about its centroid. It measures how
  far the area is spread from the centroid, and does not change under rotation or
  translation (Hu 1962).

The dissimilarity between a candidate and the taught descriptor is the sum of the
absolute logarithms of the three ratios,

$$
D = \left|\ln\frac{A}{A^{*}}\right| + \left|\ln\frac{C}{C^{*}}\right| + \left|\ln\frac{h}{h^{*}}\right|, \tag{11.4}
$$

so that a factor of two too large and a factor of two too small count the same. The
closest candidate wins, and if even that has $D > 0.45$ the provider **declines**
and returns nothing. The reference descriptor comes from the same teach image that
DINOv3 receives.

Area is included, so the selector assumes that the part appears at a known scale,
which holds for a fixed overhead camera. The two parts of the study were chosen to
defeat an area-only rule: the kidney and the L-bracket have nearly the same area (5556
and 5376 mm²).

### The methods under comparison

| Row | What it is | Operator input |
|---|---|---|
| `classical_otsu_largest` | the existing baseline: Otsu, largest region | none |
| `classical_flat_shape_select` | flattening, Otsu, selection by taught shape descriptor | one teach image per part |
| `classical_flat_click` | flattening, Otsu, the region under the click | one click per scene |
| `truth_perturbed_sim` | the simulated prior of chapter 6, derived from ground truth. **Not a model; reference only** | none (uses truth) |
| `sam2_click`, `sam3_click` | click-prompted segmentation | one click per scene |
| `sam3_text` | phrase-prompted segmentation | one phrase per part |
| `dinov3_ref`, `dinov3_ref+otsu_component`, `dinov3_ref_sam2` | one-shot selection, three ways to get a boundary | one teach image per part |

Each row has two stages. `:alone` lifts the proposal to the table as it is. `:refined`
first passes it through `extract_contour_from_prior` with default settings, the same
for every row.

## The experiment

### Scenes

`vg-cli learned-scenes` renders 49 images from the overhead camera (640 × 480 px,
about 0.76 mm per pixel): the cluttered frame of E2, and 16 scenes in each of three
families. In every scene the target (kidney or L-bracket, alternating) lies at a
random pose among two or three distractors: plates, plates with a hole, bars, and the
*other* target shape. Appearance is random within the family:

| Family | Contrast, part against background | Background texture | Lighting gradient | Noise | Extra |
|---|---|---|---|---|---|
| `clutter` | 70–100 grey levels | 14–28 | up to ±165 per metre | 4–9 | — |
| `low_contrast` | 36–52 | 16–26 | the same | 5–9 | — |
| `glare` | 70–100 | 14–28 | the same | 4–9 | a saturating Gaussian spot centred on the part's edge; in half the scenes a second one on a distractor |

### Development and held-out scenes

Every free choice in a study (a phrase, a threshold, the settings of the baseline) is
made by looking at results. If the same scenes are then used to report the outcome,
the outcome is biased towards whatever was tuned. The scenes are therefore split:

- **development**: the E2 frame and the first four scenes of each family (13 scenes).
  Everything was chosen on these.
- **held-out**: the remaining twelve of each family (36 scenes; seeds 7004–7015,
  7104–7115, 7204–7215). They were evaluated once, with frozen settings.

### The gate, written down first

The pass criterion was written to `docs/research/l1-gate-preregistration.md` before any
method, classical or learned, was run on a held-out scene.

**Failure.** An acquisition fails when the method returns nothing, or when the
*symmetric boundary RMS* between the returned contour (lifted to the table) and the
true boundary of the part exceeds **2.0 mm**. Symmetric means that distances from the
contour to the truth and from the truth to the contour are pooled, so that a contour
covering only part of the outline, or the outline plus something else, is penalised.
Failures are classed as *wrong object* (the contour fits a distractor), *no object*,
or *gross error*.

**Gate**, for each learned `:refined` row on the 36 held-out scenes:

- (a) **strictly fewer failures** than its comparator, and
- (b) **accuracy not degraded**: on the scenes that both acquire, mean RMS at most
  0.02 mm above the comparator's.

**Comparator**: `classical_flat_click` for click methods, `classical_flat_shape_select`
for phrase and teach-image methods.

One honest caveat about "written down first": the work was done in an uncommitted
tree, so version history does not prove the order. The evidence is the time stamps in
the manifest (development entries at 05:28:56 UTC, held-out entries at 05:31:15 UTC on
6 December 2026) and the statement in the file itself.

## Results

Everything below is reproduced without any model by one command, which replays the
frozen files:

```bash
vg-cli learned-eval --priors assets/priors/learned/l1_clutter --split heldout
```

```text
L1 clutter/texture acquisition — tier B (synthetic image), split `heldout`, N = 36 scenes, failure = symmetric boundary RMS > 2.0 mm
```

The table as printed, without four of its columns: prior source and operator input are
in the table of methods above, and the two timing columns are in the text below. All
RMS and p95 values are in millimetres; "w / n / g" is the number of failures by class:
wrong object / no object / gross error.

| Method : stage | Failures | w / n / g | RMS mean | RMS median | p95 mean | p95 max |
|---|---:|---:|---:|---:|---:|---:|
| `classical_otsu_largest:native` | 28/36 | 16 / 2 / 10 | 0.334 | 0.111 | 0.652 | 3.065 |
| `classical_flat_shape_select:alone` | 12/36 | 2 / 2 / 8 | 0.315 | 0.312 | 0.579 | 0.736 |
| `classical_flat_shape_select:refined` | 11/36 | 2 / 2 / 7 | 0.191 | 0.116 | 0.400 | 4.308 |
| `classical_flat_click:alone` | 12/36 | 0 / 0 / 12 | 0.315 | 0.312 | 0.579 | 0.736 |
| `classical_flat_click:refined` | 11/36 | 0 / 0 / 11 | 0.191 | 0.116 | 0.400 | 4.308 |
| `truth_perturbed_sim:alone` | 36/36 | 0 / 0 / 36 | — | — | — | — |
| `truth_perturbed_sim:refined` | 0/36 | 0 / 0 / 0 | 0.714 | 0.623 | 1.509 | 4.069 |
| `dinov3_ref:alone` | 36/36 | 0 / 0 / 36 | — | — | — | — |
| `dinov3_ref:refined` | 18/36 | 3 / 6 / 9 | 0.702 | 0.545 | 1.676 | 4.715 |
| `dinov3_ref+otsu_component:alone` | 16/36 | 5 / 0 / 11 | 0.309 | 0.303 | 0.568 | 0.705 |
| `dinov3_ref+otsu_component:refined` | 15/36 | 5 / 0 / 10 | 0.203 | 0.115 | 0.428 | 4.308 |
| `dinov3_ref_sam2:alone` | 10/36 | 7 / 0 / 3 | 0.408 | 0.387 | 0.788 | 1.536 |
| `dinov3_ref_sam2:refined` | 10/36 | 7 / 0 / 3 | 0.137 | 0.132 | 0.257 | 0.443 |
| `sam2_click:alone` | 3/36 | 0 / 0 / 3 | 0.404 | 0.387 | 0.809 | 1.467 |
| `sam2_click:refined` | 3/36 | 0 / 0 / 3 | 0.135 | 0.124 | 0.258 | 0.546 |
| `sam3_click:alone` | 4/36 | 0 / 0 / 4 | 0.423 | 0.396 | 0.756 | 1.143 |
| `sam3_click:refined` | 3/36 | 0 / 0 / 3 | 0.207 | 0.126 | 0.361 | 3.688 |
| `sam3_text:alone` | 7/36 | 0 / 4 / 3 | 0.559 | 0.501 | 0.977 | 2.452 |
| `sam3_text:refined` | 7/36 | 0 / 4 / 3 | 0.202 | 0.113 | 0.315 | 1.934 |

(Tier B, 36 held-out scenes, one image each. RMS and p95 are over the successes of
each row.)

**Run time.** Mean model time per image on the CPU named above, as recorded in the
frozen files: SAM 2.1 tiny 258 ms, DINOv3 372 ms, DINOv3 followed by SAM 2.1 608 ms,
SAM 3 by click 2454 ms, SAM 3 by text 2845 ms. The Rust side (threshold or lift,
refinement, scoring) takes 4–13 ms per scene. These are desktop figures; nothing was
timed on an embedded device.

**Selection.** The command also reports where DINOv3 put its point: on the part in
**29/36** scenes, on a distractor in 7/36.

**Gate.**

| Learned row | Comparator | Failures, learned : comparator | Only learned / only comparator succeeds | RMS on common scenes, learned : comparator (mm) | Gate |
|---|---|---:|---:|---:|---|
| `sam2_click:refined` | flat, click | 3/36 : 11/36 | 9 / 1 | 0.118 (n = 24) : 0.192 | pass |
| `sam3_click:refined` | flat, click | 3/36 : 11/36 | 8 / 0 | 0.119 (n = 25) : 0.191 | pass |
| `sam3_text:refined` | flat, shape select | 7/36 : 11/36 | 6 / 2 | 0.117 (n = 23) : 0.194 | pass |
| `dinov3_ref_sam2:refined` | flat, shape select | 10/36 : 11/36 | 6 / 5 | 0.119 (n = 20) : 0.209 | pass |
| `dinov3_ref+otsu_component:refined` | flat, shape select | 15/36 : 11/36 | 0 / 4 | 0.203 (n = 21) : 0.203 | fail |
| `dinov3_ref:refined` | flat, shape select | 18/36 : 11/36 | 0 / 7 | 0.702 (n = 18) : 0.210 | fail |

Four rows pass the gate as written. The next section explains why only two of them
mean anything.

![Grouped bar chart of failed scenes out of twelve in each family. Clutter: old Otsu baseline 6, flattened classical 0, SAM 2.1 click 0, SAM 3 click 0, SAM 3 text 0, DINOv3 then SAM 2.1 2. Low contrast: 10, 0, 1, 0, 2, 3. Glare: 12, 11, 2, 3, 5, 5.](figures/l1_failures.svg)

*Figure 11.1 — Failures by scene family, refined stage. Tier B, held-out split, 12
scenes per family. Computed from the committed `results.json` by
`book/scripts/make_figures_ch11.py`.*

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

(The family columns of the six methods in figure 11.1 were recomputed from
`results.json`; the remaining cells are quoted from `docs/dev/status.md`.)

![Horizontal bar chart of the median boundary RMS before and after refinement. Flattened classical with click: 0.312 mm as returned, 0.116 mm refined. SAM 2.1 tiny click: 0.387 and 0.124. SAM 3 click: 0.396 and 0.126. SAM 3 text: 0.501 and 0.113. DINOv3 then SAM 2.1: 0.387 and 0.132.](figures/l1_refine.svg)

*Figure 11.2 — Median boundary error of the proposal as returned and after the common
classical refinement, over the successes of each row. Tier B, held-out split.*

## Reading the result

### Is a difference of eight scenes real?

With 36 scenes, a difference in failure counts can arise by chance. The appropriate
test looks only at the *discordant* scenes, those where exactly one of the two methods
succeeds. If the two methods were equally good, each discordant scene would favour
either with probability one half. With $k$ in favour of the learned method out of $n$
discordant scenes, the two-sided probability of a split at least this uneven is

$$
p = 2 \sum_{i=0}^{\min(k,\,n-k)} \binom{n}{i} \left(\tfrac12\right)^{n},
$$

capped at 1. This is the exact *sign test*.

| Learned row | Discordant scenes (learned / comparator) | $p$ |
|---|---:|---:|
| `sam2_click` | 9 / 1 | 0.021 |
| `sam3_click` | 8 / 0 | 0.008 |
| `sam3_text` | 6 / 2 | 0.29 |
| `dinov3_ref_sam2` | 6 / 5 | 1.0 |

**Only the two click results are distinguishable from chance.** SAM 3 by text passes
the gate without being significantly better than the classical selector. The DINOv3
composite passes by a single scene with a nearly even split, which is no difference at
all. The gate as pre-registered did not ask for significance. It should have, and the
project's notes say that the next one will.

### What the numbers say

**1. Clutter and texture are solved classically.** This was the problem the study set
out to address. On the 24 held-out `clutter` and `low_contrast` scenes the flattened
classical pipeline fails **0/24**, with shape selection and with a click alike. The
old baseline's failure on the E2 frame was a missing selection rule and a missing
flat-field correction. No learned method does better on these scenes, and three do
worse: SAM 2.1 by click 1/24, SAM 3 by text 2/24, DINOv3 followed by SAM 2.1 5/24.
Compared with the old baseline (28/36), every learned row would have looked like a
breakthrough. That comparison would have been against a strawman.

**2. The learned win is confined to glare.** A saturating spot on the part's edge
merges with the part under any threshold, and the thresholded region is then wrong by
millimetres: the classical pipeline fails 11/12 glare scenes. Click-prompted
segmentation draws the part's boundary through or around the spot and fails 2/12 (SAM
2.1) and 3/12 (SAM 3). The whole gate result comes from this family. Without it, the
click methods fail 1/24 and 0/24 against the classical 0/24.

**3. The classical side was given no glare remedy.** Its settings were frozen before
the held-out run, and it remained a threshold. Remedies exist in principle: excluding
saturated pixels from the region, or matching the taught outline as a template with
the shape matcher of chapter 10. Neither was tried. Until one is, the finding is that
click-prompted segmentation beats *thresholding* under glare, not that it beats
classical vision.

**4. The glare is the least credible part of the simulator.** It is an additive
Gaussian blob in the plane of the part, without any physics of specular reflection.

**5. The division of labour holds.** After the same refinement, the learned proposals
give 0.117–0.119 mm mean RMS on the scenes common with their comparator, no worse than
the classical 0.19–0.21 mm (a mean inflated by one glare scene that passes at
1.88 mm). Figure 11.2 shows the mechanism: a mask boundary at about 0.39 mm median
error becomes a contour at about 0.125 mm, a factor of three, and this happens equally
for every source of the proposal. The model contributes *which region*; the refinement
contributes the number.

**6. SAM 3 by click is no better than SAM 2.1 tiny.** Three failures of 36 each, at
about ten times the run time (2454 ms against 258 ms) and twenty times the size of the
weights.

**7. Text prompting is uneven.** SAM 3 by phrase finds the kidney in 18/18 held-out
scenes and fails on the bracket in 7/18, with phrases found by trial and error on the
development scenes. Four of its seven failures are scenes in which the phrase matched
nothing.

**8. DINOv3 one-shot selection is a negative result here.** It chose the right object
in 29/36 held-out scenes. On the development scenes it had managed 12/13; that figure
did not hold. The classical shape descriptor chose a wrong region in 2/36 and declined
in 2/36. On scenes without glare, selection by DINOv3 is strictly worse than selection
by three shape numbers. The reason is visible in the scenes: the candidates differ
*only in outline*. A patch in the middle of a flat grey bar looks like a patch in the
middle of a flat grey bracket, and the classical descriptor measures exactly the
property that differs. The region itself is useless as a boundary: 36/36 failures as
returned, 18/36 after refinement.

**9. The simulated prior was a poor stand-in for a model**, in both directions. It
never selects the wrong object (0/36 failures after refinement), which no real method
achieved. And its boundary is far worse than a real mask: a bias of 3.6 px (2.7 mm)
before refinement against about 0.4 mm for a SAM mask, and 0.71 mm against 0.13 mm
after. The "hybrid" results of chapter 6 that rest on it show that refinement works;
they say little about what a model would deliver.

### What limits every statement above

- **Tier B.** All images come from the rasteriser of chapter 4: flat grey shapes with
  a sinusoidal texture, a linear lighting gradient, Gaussian noise and Gaussian
  "glare".
- **Out of distribution for the models.** These networks were trained on photographs.
  Silhouettes without material, shading or meaning are far from that. This plausibly
  explains why part names fail as prompts and why DINOv3 separates the two parts
  poorly, and it cuts *against* the learned methods. Real parts could be easier for
  them. Tier B cannot settle this.
- **Kinder to classical vision than reality.** Uniform albedo, a strictly linear
  gradient (exactly what the flattening removes), no shadows, no depth, no touching
  parts. The classical 0/24 is a statement about this rasteriser. The study is pinned to
  the flat shading model (`Shading::Flat`); it was not re-run on the lit cell model
  that chapter 4 describes and the other tier B results now use.
- **N = 36**, twelve scenes per family, **two part shapes**, one camera, one set of
  seeds.
- **Nothing is closed-loop.** The study acquires one outline from one static image.
  No learned prior has been followed by a robot in any scenario of this project, and
  no model runs inside a control loop.
- **One machine.** A repeat of the export on the same computer's GPU backend (Apple
  MPS) reproduced all 245 results with identical polygons. That is a measurement on
  one machine with one set of library versions, not a guarantee for others.

What the study can support: that real models run through the offline protocol and
replay in Rust; that the classical refinement recovers metric accuracy from a learned
mask; that on these images a competent classical pipeline removes the clutter failure;
and that a thresholded region breaks under a saturating blob where a click-prompted
segmenter does not. It cannot support any statement about real industrial images,
about the need for a learned model in a real cell, or about the general quality of
SAM 3 text prompts or DINOv3 features.

### There is no Studio view

The study is an offline evaluation. The Studio does not show its scenes, proposals or
results; the command above is the only interface.

## Designed and not run

Two further experiments are specified in the roadmap (items L3 and L4) and have not
been carried out.

**Re-acquisition after loss (L3).** After an occlusion or a jump of the part, does a
feature-based pose initialiser or a video segmenter recover more reliably than the
classical shape matching of chapter 10? The design hands a learned proposal to the
*existing* verification gate and counts recovery rate, frames to recovery and false
recoveries accepted, with a sign test required at $p < 0.05$. It needs image
sequences, which the offline protocol does not yet cover, and textured parts.

**Teach and repeat by dense correspondence (L4).** Can patch correspondence transfer
taught path points from a reference part to a variant with changed proportions, where
no similarity transform maps one onto the other? The baseline is similarity
registration of the taught contour, which is exact for moved and uniformly scaled
parts. The design needs an independent definition of "the corresponding point" on a
modified part, and surface detail that the rasteriser cannot draw.

Both were deferred for stated reasons: the simulator cannot produce the images on
which they would be meaningful.

### Milestone M2 addendum (`Q1a`, `Q1b`, `C10`)

The follow-up M2 pass tested the three caveats above directly at tier B
(`vg-cli learned-eval --priors assets/priors/learned/l1_clutter_lit --shading lit --include-overlap --split heldout --q1a`):

- **Classical glare remedies (`Q1a`, N = 36 Flat):** Saturation-aware thresholding (`GlareSuppressConfig`: Otsu below `225` DN, foreground MAD fence, hole fill, `close_radius = 2` px) did **not** close the glare gap (`12/36` failures vs `11/36`), because a Gaussian glare skirt on the background shares the foreground grey level. By contrast, teaching the 360° gradient-orientation `ShapeMatcher` of chapter 10 (`OutlineMatchPriorProvider`) from the single teach image achieved **`0/36` failures** (`0.135 mm` mean RMS), causing all teach-image and text learned methods to fail the gate against it (`p = 0.0000`–`0.0156`).
- **Touching & overlapping parts (`Q1b`) and `Shading::Lit` (`C10`, N = 48 held-out):** Extending the rasteriser with per-part grey levels, painter occlusion order, and soft contact shadows adds 12 held-out `overlap` scenes to the 36 lit scenes. Click thresholding merges all `12/12` overlapping parts (`23/48` failures total); `OutlineMatchPriorProvider` achieves **`0/48` failures** (`0.196 mm` RMS); without a teach template, click-only SAM 3 (`3/48`, `p = 0.0000`) and SAM 2.1 (`5/48`, `p = 0.0000`) beat click thresholding cleanly at equal refined accuracy (`0.153–0.156 mm`).
- **Go / No-Go at tier B:** **No-go** for running L3 or L4 at tier B. Because `ShapeMatcher` already handles all four tier B families (`0/48`) and tier B lacks material appearance cues, both tracks wait for physically based rendering (tier C, `R2`).

## Towards an embedded device

The project's survey marks the following as **uncertain**, and so does this book.

- The intended embedded processor (NXP i.MX 95) has a neural accelerator that its
  documentation describes as targeting quantised convolutional networks with 8-bit
  weights. Whether it supports the attention operations of a vision transformer is not
  stated in the documentation the survey consulted.
- None of the three models is a quantised convolutional network. On such a device they
  would most likely fall back to the processor cores.
- **No model has been run on the device, and the survey found no vendor measurement of
  any of them on it.** The run times in this chapter are from a desktop CPU.

The practical reading in the survey is that a foundation model of this kind is a
desktop-side tool or a teacher, and that what would run on the device is a small
quantised network trained for one narrow step (roadmap item E4). That, too, is a plan
and not a result.

## Limitations

- One study, tier B, 36 held-out scenes, two part shapes, acquisition of a single
  static image.
- The learned advantage is confined to procedural glare, against a classical side
  without a glare remedy.
- Only the two click results are statistically significant; the gate did not require
  significance.
- The click is simulated from ground truth. A real operator clicks near the middle of
  a part, or near its edge, or misses.
- The phrases were tuned on 13 scenes from about twenty candidates each.
- The classical selector uses area and therefore a known image scale.
- Frozen files are as trustworthy as the export run; reproducing it needs access to two
  gated repositories.
- The licences of two of the three models restrict use and have not been reviewed for a
  product.
- No learned model runs in any control loop, on any real image, or on any embedded
  device. (Chapter 13 replays frozen proposals of a real model in a closed-loop preset;
  the model only names a region, and the pose is measured classically.)

## References

Promptable segmentation: Kirillov et al. (2023); Ravi et al. (2024). Self-supervised
vision transformers and their patch features: Caron et al. (2021); Oquab et al.
(2023). Intermediate-layer dense representations (Bolya et al. 2025, Perception
Encoder), few-shot robotic point tracking (Doersch et al. 2023, RoboTAP), fine-tuned
VLA evaluation on feature-following inspection (2026) and recent diagnostics of VLM and
world-model 3D geometry gaps (Kang et al. 2026, MEANDER; Luo et al. 2026, The Flip
Test) frame the next stage beyond L1. Moment invariants: Hu (1962). Thresholding and
polyline simplification as in chapter 6. For SAM 3 and DINOv3 the book cites the model
repositories whose exact revisions are recorded in the manifest. Full entries in
[chapter 15](ch15-references.md). Project documents:
`docs/dev/adr/0010-offline-learned-prior-protocol.md`,
`docs/research/learned-vision-track.md` (results, critique and a survey of five further
model families, none of which was run), `docs/research/l1-gate-preregistration.md` and
`docs/literature/INDEX.md`.

## Exercises

1. A mask boundary is traced on the pixel grid at 0.76 mm per pixel. From chapter 6,
   what RMS error does a perfect mask have against a straight edge at a random
   subpixel position? Compare with the 0.39 mm measured for SAM masks and the 0.31 mm
   of the thresholded region.
2. Compute the compactness $4\pi A/P^{2}$ of a disc, of a square, and of a 4 : 1
   rectangle. Compute the first Hu invariant $(\mu_{20}+\mu_{02})/A^{2}$ of a disc of
   radius $r$ and show that it does not depend on $r$.
3. Two candidates have descriptors (area, compactness, Hu) of (1.10, 0.90, 1.05) and
   (0.80, 1.00, 1.00) relative to the taught part. Evaluate (11.4) for both. Which is
   selected? Is either rejected?
4. Verify the four $p$ values of the sign-test table. How many discordant scenes, all
   in favour of one method, are needed for $p < 0.05$? For $p < 0.01$?
5. `classical_flat_click` and `sam2_click` receive the same click. Explain why
   comparing `sam2_click` with `classical_flat_shape_select` instead would be unfair,
   and in which direction.
6. Equation (11.3) has two terms. Describe a scene in which the first term alone would
   select the wrong region, and one in which the second alone would.
7. Run the command of this chapter with `--split dev`. Which rows look better on the
   development scenes than on the held-out ones, and why is that expected?
8. Design the "classical glare remedy" that the study did not try: state the
   operation, the scenes on which you would tune it, and the gate you would write down
   before running it on the held-out glare scenes.
