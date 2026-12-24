# Detecting and following 3D objects

## The question, and the answer in one paragraph

Chapters 5 to 7 guide a camera relative to a flat outline, a four-point target or a seam.
A workpiece in a cell is usually none of these: it is a solid with holes, steps, domes
and curved shoulders, it lies somewhere in six degrees of freedom, and the only thing the
system is given about it is a triangle mesh from a CAD tool. How does the system find
such an object in an image, measure its full pose, say how well it knows it, and keep a
camera at a fixed place relative to it while it moves?

The answer used here has four parts. The part is known **only by its mesh**; the mesh is
turned into a small model of the edges that show in an image. A **classical** detector
places the model in the first frame by searching over position and yaw on the support
plane, and a classical **edge tracker** refines the pose in every frame and reports a
$6\times 6$ covariance. A **learned** model, if one is used, may *propose* where in the
image to look; it never produces a pose, a depth or a covariance. And when the evidence
is not clear the system **holds** instead of guessing. This is the rule of chapter 11,
"learned models propose, classical geometry measures", applied to an object in space.

This chapter describes the whole path, the measured numbers at each step with their
evidence tier, and what is not done. All numbers here are **tier B** (chapter 4,
preface): the images are drawn by the project's own renderer from the same CAD
geometry the tracker matches. The section "Limitations" says what that means for how far they carry.
The last method section turns the camera around: a static camera on the ceiling guides
the robot to a part that the robot then hides.

![Pipeline of the G7 task. Five boxes in a row: Survey, Understand, Detect, Track, Follow. Above Understand an optional proposals box with an arrow labelled narrow, order, exclude. Above Detect an optional appearance check box. Below Understand a box, hold at the survey pose, reached when the result is ambiguous or not found. A dashed arrow from Track back to Detect, labelled lost for three frames, detect again locally.](figures/g7_pipeline.svg)

*Figure 13.1 — The five stages of a G7 run (ADR 0016 and 0017). Dashed boxes are
optional. Every pose that reaches the controller is measured by classical geometry on image
edges.*

## From mesh to model

The tracker never reads a CAD mesh directly. It reads an **object model**
(`vg_core::ObjectModel`, schema `vg-object-model/1`, `crates/vg-core/src/object_model.rs`):
a compact description of the part in its own frame (origin at the centre of the
underside, $+Z$ up), without a pose. It is task knowledge, like the part model of
chapter 6, and may therefore reach perception and control. For parts known only as a
mesh, `scripts/import_workpiece_mesh.py` builds it from an STL or GLB file. The importer
is deterministic and writes no file name, path or other provenance. What it produces,
and why each piece exists:

| Piece | What it is | Why it exists |
|---|---|---|
| **Tracker mesh** | at most 4,000 triangles by default (the model budget is 5,000), after welding, crack repair, removal of faces no direction sees, and collapse decimation | gives the hidden-line test and the occluding contours; small enough to rasterise many times per frame |
| **Crease chains** | edges where the faces meet at a dihedral angle above 40° (but not above 150°, which are export folds), taken from the *full-resolution* mesh, chained and simplified to 0.05 mm | an image shows a crease as an intensity step; taking them from the full mesh keeps them exact, which decimation would not |
| **Occluding contours** | `occluding_contours`: edge adjacency of the tracker mesh, so that for any camera position the edges where the surface turns away can be found | a smooth shoulder or dome has no crease, yet its outline is the strongest edge in the image, and it moves over the surface with the view |
| **Render mesh** | `render_mesh`: a finer mesh (24,000 triangles by default) with per-vertex normals, split at creases | the simulator draws this one, so the image does not come from the facets the tracker matches. The tracker never reads it |
| **`model_tolerance_um`** | the RMS two-sided distance between the tracker mesh and the cleaned full-resolution mesh, combined in quadrature with the chain simplification error | a decimated model does not fit its own image exactly; the tracker widens its residual tests and its covariance by this much instead of declaring every frame degraded |
| **`yaw_edge_fraction`** | the share of crease-chain length that moves farther than 0.5 mm from every chain when the part turns by $\pm 5^{\circ}$ about $+Z$ | a body of revolution scores 0: most of its edges slide along themselves when it turns, so the yaw is pinned only by a few details. The detector searches such parts more closely (below 0.35) |
| **Symmetry** | exact cyclic order $n$ about $+Z$, or a *near*-cyclic order | a part with exact $n$-fold symmetry has $n$ indistinguishable poses; a near-symmetric one (six arms, one short tip) has $n$ poses that only a small feature tells apart |

Only edges that show in an image are tracking edges. Creases between faces of the same
dark material have no contrast and are left out, and so is the outline at the contact
with the support, whose appearance the part's own cast shadow corrupts. Edges that
carry a material change record their **polarity**: which side is brighter. The tracker
accepts only an image gradient of the expected sign.

The built-in models are generated analytically
(`scripts/build_workpiece_models.py`) rather than decimated, so that creases and
material boundaries are exact: the `dome_fixture` has 992 triangles and 6 edge chains
(and an analytic spherical cap whose silhouette is sampled exactly), the
`bead_snowflake` 3,056 triangles and 286 chains. The public `turned_housing` is the one
asset that goes through the mesh importer: a deliberately messy STL imported like any
other part, with 4,000 tracker triangles, 24k render triangles, a model tolerance of
33 µm and a yaw edge fraction of 0.19 (`docs/dev/results/object-following.md`).

## Cold start: an oriented chamfer search

Before tracking there must be a first pose. The detector (`detect_object_pose`) uses
what the task knows: the object rests on a support plane of known height, so its pose
is $(x, y, \psi)$, two positions and a yaw about $+Z$. It does not search roll, pitch or
height.

**Bring the whole part into view before the start.** With less than 75 % of the part's visible
edges in the image the detector hardly ever starts, because the edges that are left can fit a wrong
pose. The hold then says "Too little of the part is in the image to be sure of its pose. Bring the
whole part into view." A part that needs one small feature to tell its turns apart, as the snowflake
does, needs that feature in the image. If it is not, the hold says "More than one pose fits the part,
and the edges that could tell them apart are outside the image. Bring the whole part into view." A
feature that is in the image but covered gives no such hint, because moving the camera would not help.

**One look from another place.** With `look_again` in the scenario the robot brings the part into view
itself. After three refused images that agree on where the centre of the part is, it moves the camera
sideways once, at most 90 mm at 50 mm/s, without turning it or changing its height, and starts from an
image taken at rest. This is for a single part at rest under the wrist camera. It is off by default,
because no command of the simulator is checked for collisions: whoever switches it on must know that
the space beside the part is free.

**The score.** Take the edge image of the frame (gradient magnitude above a floor, thinned by
non-maximum suppression) and split its edge pixels into four orientation bins of $45^{\circ}$
(modulo $\pi$). For each bin compute a chamfer **distance transform** $d_b(\mathbf{u})$:
the distance, capped at 10 px, from pixel $\mathbf{u}$ to the nearest edge pixel of
orientation $b$. A hypothesis $h = (x, y, \psi)$ projects a set $S$ of model edge samples
(every 3 mm along the top-surface chains, plus the occluding contours seen from the
camera) and scores

$$
C(h) = \frac{1}{\lvert S\rvert}\sum_{s\in S} \min\Bigl( d_{b(\tau_s)}(\pi_h(\mathbf{p}_s)),\; d_{b(\tau_s)\pm 1}(\pi_h(\mathbf{p}_s)) + 2 \Bigr). \tag{13.1}
$$

Here $\mathbf{p}_s$ is a sample point, $\tau_s$ the image orientation of its tangent
under the hypothesis, $b(\tau)$ its orientation bin, and $\pi_h$ the projection. A model
edge only matches an image edge of nearly the same direction: a neighbouring bin is
accepted at a penalty of 2 px, a perpendicular one is not. Equation (13.1) is chamfer
matching (Borgefors 1988) with two additions: a cap, which bounds the damage a missing
edge can do, and an orientation test, which stops a dense field of unrelated edges from
scoring well.

**The grid.** Positions are visited every 4 mm in a window around the expected place, and
yaw in 24 steps per symmetry period. With the default $\pm 40$ mm window that is
$21\times 21\times 24 = 10{,}584$ hypotheses (arithmetic from the default configuration;
the benchmark below uses a $\pm 30$ mm window, 6,144 hypotheses). A symmetric part
needs only one period: the dome's four-fold symmetry is searched over $90^{\circ}$.
The hypotheses are sorted by $C$, and a non-maximum suppression keeps the best five
that differ by more than 10 mm or 20° in yaw. Five more come from places far enough from the
best one for a second part. These are the seeds.

**Refinement and the verdict.** Each seed is refined by the edge tracker (next section).
Each refined pose is then re-checked against *dense* model samples, one every 2 px of
projected edge: a sample is **explained** if an image edge of the right polarity lies
within 1.5 px (plus the model tolerance), otherwise it is a **miss**. Poses are ranked
by their misses. A sample that cannot be checked, because it lies outside the image or behind
the robot, counts with the highest miss rate that the checked ones allow (95 %).

More starts follow from the best pose, because the seeds need not contain the right one. The
tracker can settle a few millimetres too high, on a neighbouring edge of the part or on the border of
its shadow. So the model is laid over the image at 13 heights around the support plane, and each
height that fits better than its neighbours gives a start. A
near-cyclic model (the snowflake) has every near-symmetric copy refined and checked. A model
with a weak yaw edge fraction is turned through the whole circle, and its eight best yaws
are refined and checked in the same way.

The cost is a function of the window, not of the model's detail. Measured on the
workcell's 640 × 480 wrist image (release build, 12-core Apple M4 Pro, criterion
medians, `cargo bench -p vg-eval --bench g7_hot_paths`; a wall time, so
no evidence tier applies to the time itself, and the image is tier B):

| Cold start, $\pm 30$ mm window | Wall time |
|---|---:|
| `dome_cold` (includes refining the best five) | 55.2 ms |
| `snowflake_cold` (includes the five near-symmetric copies) | 61.5 ms |
| `housing_cold` (contours per yaw hypothesis) | 217 ms, on a busier machine |

These times leave out the start on the support plane, the starts from other places and the whole
turn. They add 21 % (housing) to 48 % (snowflake) of CPU time.

**How often is it right?** `vg-cli g7-cold-start <scenario> --trials 2000 --base-seed 2200000`
places the part at 2,000 seeded random positions (within $\pm 25$ mm, any yaw) and
takes one image from the start camera. *Right* means within 1.5 mm and 1.0°. **Tier B,
N = 2,000 per part**, on seeds not used during development, with criteria fixed before the run:

| Part | Right | 1° to 2° off | Ambiguous | More than 3 mm or 5° off | One-sided 95 % bound on the last |
|---|---:|---:|---:|---:|---:|
| `bead_snowflake` | 1,989 | 5 | 6 | 0 | 0.14 % |
| `dome_fixture` | 1,998 | 0 | 2 | 0 | 0.14 % |
| `turned_housing` | 1,991 | 8 | 1 | 0 | 0.14 % |

The bound is the Wilson upper limit for zero events in 2,000 trials, $z^{2}/(N + z^{2})$ with
$z = 1.645$. It is what 2,000 trials can support; it is not a measured rate of zero. The
trials are simulated images of three parts, entirely in view, on a plane of the right height. The
housing row is the instructive one. Without the check of nearby yaw angles, 13 of 50
trials were **confidently wrong**, all within 0.3 mm of the right position and 2° to
11° off in yaw. A body of revolution fits a slightly wrong yaw almost as well as the
right one, and the tracker's search radius does not reach the details that would correct
it. The rule written into the detector is: a competing yaw a few degrees off must be
either rejected on unexplained edges or reported as ambiguity, never hidden.

## The edge tracker

Given a prior pose $T_{co}$ (the pose of the object in the camera frame), the tracker
(`track_object_pose`) is a RAPID-style tracker: the method of Harris and Stennett (1990)
in the form developed by Drummond and Cipolla (2002). It repeats three steps.

**1. Sample visible edges.** The creases, rims, albedo boundaries, the analytic cap
silhouette and, where the model has them, the occluding contours are sampled every 6 px
of projected length, at most 400 samples. A sample is kept only if it is visible: the
**hidden-line test** rasterises the tracker mesh into a depth buffer at full resolution
and compares the sample's depth with the buffer at its own pixel. A sample behind a
wall of the part itself is dropped, not matched to whatever edge lies there.

**2. Search along the normal.** For each sample at image point $\mathbf{u}_0$ with unit
image normal $\mathbf{n}$ (perpendicular to the projected edge), the intensity is read
along $\mathbf{u}_0 + s\,\mathbf{n}$ for $s \in [-r, r]$, averaged over three parallel lines
one pixel apart. The gradient along the line is $g(s)$; candidates are local maxima of
$\lvert g\rvert$ above 6 DN/px, located to a fraction of a pixel by a parabola, at most
three, strongest first. An edge with known polarity discards candidates whose gradient
has the wrong sign. The search is **coarse to fine**: three passes, each re-sampling the
visible edges at the improved pose, with $r = 20$, 10 and 5 px. Figure 13.2 shows one
sample's search.

![Two panels. Left: a dashed arc, the projected model edge, lies a few pixels from a solid arc, the edge in the image; short blue lines are the search normals through seven samples and red arrows are the residuals. Right: along one normal, the intensity profile has a strong step to the right of the model edge and a weaker one to the left; the gradient magnitude shows two peaks, the strong one kept as candidate 1.](figures/g7_normal_search.svg)

*Figure 13.2 — The normal search. (a) Each model sample looks along its own normal
for an image edge; the signed distance to the nearest candidate is the residual
$r_i$. (b) One search: two gradient peaks above the floor; polarity and distance decide
which is used. A diagram, not a measurement.*

**3. Solve on SE(3).** Let $\mathbf{x}_i$ be the sample's 3D point in the camera frame at the
current pose, $\mathbf{J}_i$ the Jacobian of the projection, and
$\mathbf{g}_i = \mathbf{J}_i^{\top}\mathbf{n}_i$. For a left perturbation of the pose
$(\delta\mathbf{p}, \delta\boldsymbol\theta)$, $\mathbf{x}_i \mapsto \mathbf{x}_i + \delta\mathbf{p} +
\delta\boldsymbol\theta\times\mathbf{x}_i$, so the residual $r_i$ (distance along
$\mathbf{n}_i$ to the nearest candidate) is linear in the update with the row

$$
\mathbf{a}_i = \bigl[\;\mathbf{g}_i^{\top},\;\; (\mathbf{x}_i\times\mathbf{g}_i)^{\top}\;\bigr],
\qquad
\Bigl(\sum_i w_i\,\mathbf{a}_i^{\top}\mathbf{a}_i\Bigr)\,\delta\boldsymbol\xi = \sum_i w_i\,\mathbf{a}_i^{\top}r_i. \tag{13.2}
$$

The weights $w_i$ come from iteratively reweighted least squares with a robust scale
$\hat\sigma = \max(1.4826\,\mathrm{median}\lvert r_i\rvert,\ 0.35\ \mathrm{px})$: a Huber
weight on the first iteration (threshold $1.5\hat\sigma$; Huber 1964) and Tukey's
biweight afterwards ($w = (1 - (r/4.685\hat\sigma)^2)^2$, zero beyond). The biweight
gives a wrong candidate, such as the edge of a neighbouring part, no influence at all.
There are six Gauss–Newton iterations per pass, and the step is limited to 2 cm and
about 10°.

**Hidden-line removal and the state.** The tracker reports `Tracked`, `Degraded` or
`Lost` from the share of samples with positive weight (the inlier ratio) and the
weighted residual: below 0.35 inliers, or fewer than 40 visible samples, is `Lost`;
below 0.6 inliers or above 0.5 px residual (widened by the model tolerance) is
`Degraded`. Only samples inside the image count. Edges that are left can all fit while the
pose is wrong, so the share of the model in the image counts too: below 0.75 the track is
`Degraded`, below 0.5 it is `Lost`.

### How honest is the covariance?

The solve also gives $\mathbf{H} = \sum_i w_i \mathbf{a}_i^{\top}\mathbf{a}_i$. If the residuals
were independent with variance $\hat\sigma^{2}$ the pose covariance would be
$\hat\sigma^{2}\mathbf{H}^{-1}$. They are not independent: neighbouring samples on one
edge see the same blur and the same shadow. The reported covariance is therefore

$$
\boldsymbol\Sigma = \kappa\,\hat\sigma^{2}\,\mathbf{H}^{-1} + \boldsymbol\Sigma_{\text{floor}},
\qquad \kappa = 4, \tag{13.3}
$$

in the camera frame with the left-perturbation convention
$p = \hat p + \delta p$, $R = \mathrm{Exp}(\delta\theta)\hat R$.
$\hat\sigma^{2}$ is the weighted residual variance on $\sum w - 6$ degrees of freedom, and
$\boldsymbol\Sigma_{\text{floor}}$ is an accuracy floor at the object's origin of 0.25 mm and
$0.1^{\circ}$, widened by the model tolerance, for the bias that image noise does not
reveal. The factor $\kappa$ was calibrated by Monte Carlo NEES, not chosen by hand: the
mean of $\boldsymbol\epsilon^{\top}\boldsymbol\Sigma^{-1}\boldsymbol\epsilon$ over many noise
seeds should be near the dimension, 6 (chapter 9).

| Check | Result | Tier, N |
|---|---|---|
| Mean pose NEES, tracking from a 3 mm / 3° prior | 4.0 (dome), 6.8 (snowflake); ideal 6 | B, 24 noise seeds |
| Error of that tracking | dome 0.21 mm / 0.009°, snowflake 0.26 mm / 0.003° | B, one seed |
| Mean NEES of the filter during following | 0.81 (dome conveyor), 7.66 (snowflake), 1.59 (occlusion), 1.69 (fast), 0.33 (housing); ideal 6 | B, one seed each |

The dome's tracker covariance is somewhat conservative (4.0 against 6), the snowflake's
slightly optimistic (6.8). These are consistent with an honest covariance of the right
order, not with a calibrated one. The values of the filter are from one run each. The errors
of neighbouring frames in a run are strongly correlated, so one run cannot show whether the
filter's covariance is right. They are the numbers of a simulator that draws
the image from the model being matched, and the floor is where that would show first on a real
camera. The depth along the optical axis is the weakest direction from one camera, and
the covariance reports it as the weakest.

## Verification and ambiguity: when to refuse

The detector returns `ambiguous` unless **all** of the following hold:

- the best refined pose tracks cleanly (`Tracked`, not `Degraded`): a fit that sits in a
  local minimum near the object is not a confident detection;
- it beats every *distinct* rival that overlaps it. The detector looks only at the edges that
  one of the two poses has and the other does not. Shared edges fit both and say nothing. The
  best pose must win with odds of at least 100 to 1. Few telling edges cannot reach these
  odds, whatever they show. Distinct means not related to the best by one of the model's
  symmetry transforms and farther than 5 mm or 10° away (2° for a weak-yaw model). The pose with
  the fewest misses is judged, unless such a rival beats it by the same odds; then the next
  pose that none beats is judged;
- no second part of the same shape lies beside it. Two equal parts are both really there, so
  the edges cannot say which one is meant.

For exact symmetry this is automatic: the four dome poses $90^{\circ}$ apart are the same
detection, so they are never each other's runner-up. The follower fixes which copy it
follows at lock-on, and the filter unwraps later measurements to the copy nearest its
prediction, so the goal does not jump. For the snowflake the near-symmetric copies *are*
runners-up, and only the short tip separates them. On the snowflake turntable preset
there were 0 symmetry flips (tier B, one seed).

An ambiguous result is delivered as an observation that carries no pose: the robot holds
and, depending on the stage, tries again. It never moves on a guess. This is the same
posture as chapter 10's hold and stop, applied to identity: a wrong pose costs more than
a late one.

## Clutter: Survey, Understand, Detect, Track, Follow

The cold start above assumes the target is alone and near a known station. On a real
table several parts lie around, some of them lookalikes, and the target can be anywhere.
Two questions come before metric tracking: **which part** is the target and **roughly
where**. These are what learned perception is good at and what CAD-edge matching is weak
at, and they are exactly where a learned model has the least business in the metric
loop (ADR 0017). The contract is the five stages of figure 13.1:

1. **Survey.** The run starts at a pose straight above the station, 0.55 m above the
   support plane, with the assumed hand-eye. The first wrist frame is the survey frame.
   A straight-down wrist camera reaches about 0.60 m on the UR5e (0.65 m fails inverse
   kinematics); at 0.55 m the frame covers about $338\times 254$ mm of the support plane.
   The $600\times 500$ mm table would need about 1.08 m, so **the survey covers the
   target region and its surroundings, not the table**.
2. **Understand.** One pass on that frame returns a pose and an outcome `Found`,
   `Ambiguous` or `NotFound`.
3. **Detect.** The found pose is refined by the tracker on the survey frame and delivered
   as an ordinary pose observation; the filter initialises from it.
4. **Track** and 5. **Follow** are unchanged. Re-detection after a loss stays local.

When the outcome is `Ambiguous` or `NotFound`, the robot **holds at the survey pose**
and may re-survey. The understand stage is **not free in simulated time**: its result is
delivered after a modelled latency, `proposer + 4.5 ms per 1000 hypotheses + 4 ms per
refined hypothesis`, calibrated against single-thread release wall time on the
development machine. The cost is modelled, not measured per run, so the runs stay
deterministic; the measured wall time is logged beside it.

**The classical baseline.** With no proposals, the stage runs the chamfer search of the
previous sections over the whole survey footprint less a 20 mm margin (about
$\pm 149\times\pm 107$ mm), the same 4 mm grid, 97,200 hypotheses, and refines more seeds than
a search around a known station, since the region holds several objects. The modelled
latency is 0.52 s on average. It is the honest, efficient classical arm, not a
straw man.

### The proposal plug point

A **proposal** (`vg_core::ObjectProposal`) is one region for one part instance: an
axis-aligned pixel box, optionally a polygon and a part label, a confidence, and
provenance (provider, model version, licence, measured wall time). It has no pose.

*What a proposal may do:*

- **restrict the search**: only hypotheses whose projected model centre falls in the
  central half of the box are scored;
- **order the search**: proposals are tried in confidence order;
- **exclude by label**: a proposal labelled as another part is skipped.

*What a proposal may not do:*

- **produce a pose, a depth or a covariance.** The pose always comes from the classical
  refinement on image edges;
- **override verification.** A proposal whose best fit fails the dense check or is
  ambiguous inside it is rejected; when none verifies, the outcome is `Ambiguous` or
  `NotFound` and the robot holds;
- **enter the control path.** The controller sees an ordinary pose observation.

Every proposal and its fate (`Chosen`, `RejectedLabel`, `RejectedVerification`,
`NotTried`) is written to the log. There are three sources: `none` (the classical
baseline), `simulated` (truth-derived boxes with controlled miss, confusion and noise
rates, labelled `truth_perturbed_sim` with no model name, so that it can show what a
proposer of a stated quality would buy and never counts as a model result) and `frozen`
(replay of a file written by a real model offline, under the protocol of chapter 11; a
frame with no entry gets no proposals, never a fallback). Distractor truth reaches only the
renderer, the simulated proposer and the scoring; perception is told neither how many
parts there are nor what they are.

With proposals configured the stage searches **only** inside them. This is a design
choice that keeps a proposer's failures visible, and it has a measured cost: without a
twin in view, a simulated proposer that misses 10 % of instances finds the target in
178 of 200 scenes against 197 for the classical search (**tier B, N = 200**, paired sign
test $p < 0.001$), because a missed target is never searched.

### The failure that geometry cannot fix

Tier B, N = 600 survey frames (`vg-cli g7-scene-study --design identity --scenes 600 --base-seed
2600000`, for the control with `--drop-twins`; right means within 5 mm and 5°, the accuracy of a
survey frame at 0.55 m).
The table is the **dome** among distractors: a 0.85-scale dome, a bead snowflake and,
in the first row, a **same-geometry twin with a brighter finish** (albedo $\times 1.5$).

| Classical search | Found correct (Wilson 95 %) | Wrong object | Ambiguous |
|---|---|---:|---:|
| with the brighter twin in view | 27/600 [3.1, 6.5] % | 0 | 573 |
| twins dropped (control) | 591/600 [97.2, 99.2] % | 0 | 9 |

The search fails on **identity, not on clutter**. The size variant and the snowflake are
mostly rejected by verification, since their edges do not fit the model. The twin has the
target's geometry, so it fits as well as the target does. The detector sees a second part of the
same shape and refuses to choose. More hypotheses would not help; the information is not in the
geometry.

### The appearance identity check

What does tell the twin apart is its appearance. `vg_perception::appearance` compares
the part at a refined pose with a **teach image**: one image of the target alone at the
station, which is the operator's one-time input. The model is rasterised at the pose
(z-buffer), each material's region is **eroded by 3 px** so that no edge or material
boundary is sampled, and the pixels are looked up in the image through the distorted camera
model. Per material the check keeps the mean intensity $m$, the interquartile spread
$q$ and the mean gradient magnitude $\gamma$, and compares them with the teach signature
as log ratios,

$$
\lvert\ln (m/m^{*})\rvert \le 0.25,\qquad
\lvert\ln (q/q^{*})\rvert \le 0.5,\qquad
\lvert\ln (\gamma/\gamma^{*})\rvert \le 0.45, \tag{13.4}
$$

for every material with at least 150 eroded pixels in the teach image. A candidate that
shows such a material with fewer pixels fails: it cannot be verified, so the robot must
not follow it. The check drops refined poses *before* the ranking and the ambiguity gap,
so a twin that fails the check can no longer make the target ambiguous. The bounds were
chosen on the development scenes. A *brightness-only* mode keeps just the pooled mean:
the weakest useful statistic.

The measured result is in the next section, because it is the comparator against which
the learned proposer was judged.

## What learned proposers bought

The question of the track: **is a learned proposer needed once the classical appearance
check exists?** The study is pre-registered: the design and the gate were committed
before any held-out proposal was exported, and the held-out manifests' time stamps say
the same (`docs/research/g7-scene-identity-study.md`).

**Design.** 400 scenes per condition (seed 9100 upward), split by index parity into 200
development and 200 held-out scenes. Three conditions with the same seeds: the brighter
**twin**; the **twins dropped** control; and a **marked** twin with the *target's* finish
plus printed stripes on the cap (12 mm period), so that mean brightness cannot tell them
apart. Every method gets the same operator input, the one teach image. The learned
arms: SAM 2.1 Hiera tiny finds every part instance (a $12\times 9$ grid of points);
DINOv3 ViT-S/16 or PE-Core-S/16 names the instance most like the teach instance; and an
**intensity control** names it with the plain statistics of the appearance check, so
that a gain from the learned feature can be told from a gain from the segmenter. The
labelled proposals are boxes, and the classical detector still refines and verifies
inside them.

**Gate**, per learned arm and condition, against the strongest classical method with the
same input (classical search plus the *full* appearance check): all three must hold.
(a) Fewer failures, by a paired exact one-sided sign test on the discordant scenes,
$p < 0.05$. (b) The upper end of the 95 % interval of the mean position error of correct
finds at most 0.1 mm above the comparator's mean. (c) No more confidently wrong scenes
than the comparator's one-sided 95 % upper bound (1.3 % of 200, 2.7 scenes). Twelve gate
tests; a Holm correction is reported and would change nothing.

**Result.** Held-out, found correct of 200 (**tier B, N = 200 per condition**, the Rust
stage on a single thread). The study used the detector of commit `8c5ea21`, which still
chose between two equal parts. The present one refuses, so its classical row would show
ambiguous scenes in place of most wrong objects; the study has not been repeated with it:

| Arm | brighter twin | twins dropped | marked twin | modelled latency |
|---|---:|---:|---:|---:|
| classical search | 3 (57 wrong object) | 197 | 19 (29 wrong object) | 0.485 s |
| + brightness check | 188 (8 wrong) | 197 | 19 | 0.509 s |
| **+ full check** (comparator) | **196** (0 wrong) | **198** | **199** | 0.509 s |
| simulated oracle (truth-derived, not a model) | 197 | 200 | 197 | 0.213 s |
| SAM 2.1 + DINOv3 | 192 (5 wrong) | 199 | 197 | 1.57 to 1.87 s |
| SAM 2.1 + PE-Core | 190 (7 wrong) | 199 | 197 | 1.71 to 2.08 s |
| SAM 2.1 + intensity control | 197 | 199 | 197 | 1.15 to 1.28 s |

![Grouped bar chart of the held-out found-correct count of 200 in three conditions for six arms. Brighter twin: classical 3, brightness check 188, full check 196, SAM 2.1 with DINOv3 192, with PE-Core 190, with intensity control 197. Twins dropped: 197, 197, 198, 199, 199, 199. Marked twin: 19, 19, 199, 197, 197, 197.](figures/g7_identity.svg)

*Figure 13.3 — Found correct of 200 on held-out survey frames, tier B. Typed from
`docs/dev/results/object-following.md` by `book/scripts/make_figures_ch13.py`.*

**All twelve gate tests fail**; the smallest one-sided $p$ is 0.50 (for example 3 failures
for DINOv3 with the full check against 4 for the comparator: 4 discordant scenes in the
learned arm's favour, 3 against, $p = 0.50$). Against the classical search alone the
check is the large effect: from 3 to 196 of 200 with the brighter twin, and from 19 to
199 with the marked twin. The verdict at tier B:

- **The classical check removes the identity failure.** A brightness-only check fixes
  the brighter twin (188) but does nothing for the marked one (19): the texture
  statistics are needed, and three per-material numbers suffice here.
- **The learned identity feature adds nothing over plain statistics.** On the brighter
  twin DINOv3 and PE-Core named the twin first in 5 and 7 scenes; the intensity control
  in none. What the proposer arms do contribute is the segmenter's instance regions:
  with any identity rule, the classical search inside a region takes 60 to 70 ms instead
  of about 470 ms.
- **Learned without the check is confidently wrong more often** than the comparator on
  the brighter twin (6 and 8 against an upper bound of 2.7), failing the gate on (c)
  as well as (a). Adding the check repairs that.
- **Latency.** The proposers' measured CPU time is 1.1 to 2.0 s per frame, larger than the
  whole classical search it saves (about 0.45 s). Pose error is unchanged by any arm
  (0.93 to 0.94 mm with a twin, 1.06 to 1.09 mm without). In the closed loop the
  `g7_clutter_learned` survey result arrives 1.7 s after capture, older than the
  follower's default 1 s dropout limit, which would stop the controller; the preset
  raises the limit to 2.5 s.

The study states what would have to be true for a learned proposer to win: a failure of
the comparator that the proposer does not share (an appearance shift from lighting,
specular highlights or dirt; a marking whose mean, spread and gradient match, such as
text; or heavy occlusion, which leaves the chamfer search no candidate on the target);
a survey the classical search cannot cover cheaply (the search cost grows with the
area, a segmenter's does not); a proposer cheaper than about 0.4 s end to end; or a
better identity feature than global descriptors of a masked crop. Each is a different
condition, at tier C first. **This is a negative result at tier B on one scene
family**, with models run on a CPU; it does not say that learned proposers are useless,
only that this one, on these images, is not needed.

## Following: filter, feedforward and loss

The pose observation reaches the controller like any other (chapters 8 and 9). Briefly:

- A **constant-velocity error-state Kalman filter on SE(3)** fuses each measurement at its
  *capture* time, drops out-of-order frames, gates on the normalised innovation
  (the $\chi^{2}_{6}$ quantile at 0.999, 22.5) and unwraps symmetric copies. It predicts
  the pose and twist to the control time.
- The follower commands **PBVS on the predicted goal plus velocity feedforward**: the
  twist the camera needs to move rigidly with the object. Without it a proportional law
  lags by $v/\lambda$. The derivation and the paired study (feedforward wins 30 of 30
  seeds) are in the section "Following a moving 3D object" of
  [chapter 5](ch05-visual-servoing.md).
- On a missing measurement the controller **coasts** on the prediction for at most
  `max_coast_s` (0.30 s by default), then **holds**, and latches `Stopped` after
  `max_dropout_s` (1 s). After 3 lost frames the perception goes back to detecting,
  locally. In a cluttered scene this re-detection does not use the appearance check, so a
  lookalike close by can be taken for the part.
- The error is scored **at the workpiece**, not at the camera: a camera-position error
  would multiply any rotation error by the 0.32 m stand-off.

Measured follow errors at the workpiece, **tier B, one seed each** (preset seeds, release,
`vg-cli regress`; steady state from lock-on plus 2 s):

| Scenario | Motion | Follow RMS | NEES (ideal 6) |
|---|---|---|---:|
| `g7_dome_conveyor_wobble` | 15 mm/s, 6°/s, 4° wobble, 3 mm heave | 0.213 mm / 0.231° | 0.81 |
| `g7_snowflake_turntable_tilt` | 20°/s turntable, 8° wobble | 0.570 mm / 0.481° | 7.55 |
| `g7_occlusion_reacquire` | 60 % of the image covered for 0.6 s | 0.527 mm / 0.286° | 1.59 |
| `g7_dome_fast_motion` | 60 mm/s, 30°/s | 0.401 mm / 0.207° | 1.69 |
| `g7_housing_turntable` | imported mesh, 10 mm/s, 10°/s, 4° wobble, 0.45 m | 0.206 mm / 0.199° | 0.33 |
| `g7_clutter_proposals` | cluttered table, simulated labelled proposal | 0.55 mm / 0.17° | 1.04 |
| `g7_clutter_learned` | cluttered table, frozen SAM 2.1 + DINOv3 proposal | 0.75 mm / 0.22° | 1.58 |
| `g7_clutter_classical` | cluttered table, classical search only | no start: two equal parts | — |

In the occlusion preset the occluder hides the part for 18 lost frames; the controller
coasts at most 0.62 s, the part is re-acquired on the first clear frame, and no false
lock occurs. The classical clutter preset **fails its gate on purpose**: the
search finds the target and its brighter twin, refuses to choose, and the robot holds at
the survey pose and stops after 1 s. It is kept as a negative result, like the
calibration-mismatch case of chapter 5. Each
row is a single seed, an illustration of a mechanism, not a statistic.

**With the errors of a real robot.** These presets have no latency, servo lag or
calibration error. The study `g7-realistic` adds them, with sizes taken from two real arms
(**tier B, N = 20 per arm**, pre-registered). The follow error rises from 0.22–0.23 mm to
0.38–0.42 mm: the camera sees the part relative to itself, so a constant robot or hand-eye
error cancels. The estimated position *in the robot's frame* has no such protection. It is
off by 1.2 mm on the better arm and 3.7 mm on the worse one, and there the filter's variance
is about four times too small: it treats a constant error as noise that averages out. Do not
send a second robot to a position estimated this way.

## A static camera guides the robot

Everything above uses the wrist camera. Many cells have the other arrangement: a camera
fixed above the table (eye-to-hand) measures the part once, and the robot brings a tool,
or something it holds, to a pose relative to it. The G8 scenarios run that task in the same
loop as the G7 scenarios, with the static camera as the cell's external camera. Two things change, and
both are about the robot.

**The chain.** The camera measures ${}^{C}\mathbf{T}_{O}$. Perception and control know
only the *assumed* camera pose ${}^{W}\hat{\mathbf{T}}_{C}$, so the part goes to the world
as ${}^{W}\hat{\mathbf{T}}_{O} = {}^{W}\hat{\mathbf{T}}_{C}\,{}^{C}\mathbf{T}_{O}$, into
the SE(3) filter, and the tool goal is

$$
{}^{W}\mathbf{T}_{\text{tool}}^{\star} = {}^{W}\hat{\mathbf{T}}_{O}\;{}^{O}\mathbf{T}_{\text{tool}},
\tag{13.5}
$$

which PBVS drives the tool frame (`tool0_se3_controlled`) to. If the true camera is
${}^{W}\hat{\mathbf{T}}_{C}\,\boldsymbol\Delta$ with a small error
$\boldsymbol\Delta = (\mathbf{t}_c, \delta\boldsymbol\theta_c)$ in the camera frame, the
measured part moves by

$$
\delta\mathbf{p} = -\mathbf{R}\,\mathbf{t}_c + [\mathbf{r}]_{\times}\,\delta\boldsymbol\theta_w ,
\qquad \delta\boldsymbol\theta_w = \mathbf{R}\,\delta\boldsymbol\theta_c ,
\tag{13.6}
$$

with $\mathbf{r}$ the part's position relative to the camera. Nothing in the camera's own
image reveals $\boldsymbol\Delta$, and repeating the measurement does not average it out:
the part and the camera are both static. A wrist camera re-observes the part from the
goal and corrects part of its hand-eye error; a static camera cannot. So the reported
covariance of the measured pose adds the *declared* calibration uncertainty, propagated by
(13.6): with isotropic $\sigma_t$ and $\sigma_r$ per camera axis,
$\boldsymbol\Sigma_{pp} = \sigma_t^{2}\mathbf{I} + \sigma_r^{2}[\mathbf{r}]_{\times}[\mathbf{r}]_{\times}^{\top}$.
At 0.85 m, $\sigma_r = 0.02°$ contributes 0.30 mm, as much as $\sigma_t = 0.3$ mm. It is
added for reporting, never fused. One detail matters here: the tracker
solves for a perturbation about the *camera* origin, so its position block carries the
same lever arm; at the wrist's 0.32 m that is small, at 0.85 m it dominates. G8 converts it
to the object origin before the filter sees it; the wrist-camera scenarios do not.

**The robot in the way.** The camera sees the arm, and in the hardest case the plate the
robot holds ends up exactly between the camera and the part. The tracker must not match
an edge of the plate to the part, must not count a hidden model edge as a miss, and must
say when it no longer sees the part. Perception predicts the robot without truth: the
link capsules and the held plate at the **measured** joint angles (the encoder), through
the nominal robot model and the **assumed** camera pose. Each model edge sample whose line
of sight to the camera passes through a predicted occluder, dilated by 5 mm plus 24 px of
angle, is *masked*: it is not searched, it is neither a match nor a miss, and the inlier
ratio and the normal equations use the rest (Figure 13.4). When less than 40 % of the
visible samples survive, the frame is reported as `Lost`, "occluded by robot", not as a
pose. A blind frame does not start a new detection (the part has not gone anywhere): the
filter coasts on its estimate, with near-zero process noise because the part is static,
and the controller finishes the approach on it.

![Side view. A static camera at the upper left. A part on a fixture plate on the table. Above the part a thin plate held by the arm, with a dashed box around it labelled margin 5 mm plus 24 px. Lines of sight from six edge samples on the part to the camera: three pass beside the plate and end in filled blue dots, three pass through the dashed box and end in hollow grey dots, drawn dashed.](figures/g8_occlusion_mask.svg)

*Figure 13.4 — Masking by the predicted robot. The arm and the plate are predicted from
the encoder joints, the robot model and the assumed camera pose, then dilated. Samples
behind them are masked, not missed. A diagram, not a measurement.*

**The camera.** 1920 × 1200 pixels, $f$ = 2730 px (a 2.3 MP global-shutter sensor with a
16 mm lens), 0.85 m from the work area at 70° elevation, on the far side of the table
looking toward the robot. At the part that is 3.21 px/mm, within 2 % of the wrist
camera's 3.25 px/mm at 0.32 m, so the tracker's pixel thresholds carry over; they are
scaled with the image scale anyway (`for_image_scale`, the identity at the wrist
reference). The detector searches ±70 mm around the camera's aim point, which is task
knowledge, and removes hidden lines from its samples, since an oblique view hides parts
of the housing from itself.

**Results.** One run per preset, tier B: parked, the part is measured
to 0.056 mm / 0.009°; guiding a 100 mm tool to 40 mm above it ends 0.157 mm / 0.022° from
the true goal; guiding the held plate, which hides the part from 2.6 s on (68 % of the
captures after lock-on are blind), ends **0.323 mm / 0.071° from the goal with the part
hidden**. A study with limits fixed before it ran repeats the
occluded case **N = 50** times with the part anywhere within ±50 mm and at any yaw, and
the camera's true pose drawn from the declared σ (0.3 mm, 0.02°) in each trial:

| Gate (tier B, N = 50, seeds 8800–8849) | Threshold | Measured |
|---|---|---|
| Object position error RMS, last visible frame | ≤ 1.0 mm | 0.656 mm |
| Object rotation error RMS | ≤ 0.5° | 0.045° (tilt 0.038°, yaw 0.024°) |
| Confidently wrong cold starts | 0 | 0 of 50 (bound 5.1 %), 0 ambiguous |
| Mean position NEES, 3 DoF (ideal 3) | [1.5, 6] | 2.91 |
| Part hidden by the robot at the end (on truth, see below) | 50 of 50 | 50 of 50 |
| Final tool error, p95, part hidden | ≤ 1.5 mm | 1.09 mm (RMS 0.71, max 1.41) |

All six pass. Read the first and the last row together with the same 50 trials without a
calibration error: the object error is then 0.204 mm RMS and the final tool p95 0.580 mm.
**At this scale eye-to-hand guidance is limited by the camera's calibration, not by the
image.** The `g8_static_guide_calib_error` preset makes the point in one run: a camera 0.92
mm and 0.047° off its calibration, about 2σ, ends 1.31 mm from the goal. The NEES of 2.91
says the declared term is about right; without it the same estimates would claim a few
tenths of a millimetre and be wrong by more. Coasting is not free either: over 5 s blind the
estimate drifts about 0.2 mm, because the filter's velocity estimate is small but not zero.

**Who decides the part is hidden.** Not the tracker: a mask that predicted too large a
plate would then pass with the part in plain view. The robot at its **true** joints, seen
from the **true** camera with no margin, must hide more than 60 % of the true part's edge
samples at the last capture. (This limit replaced the tracker's own verdict after a first
run; ADR 0018 gives both results.) It holds in 50 of 50 trials, with 77–100 % hidden.
Scored the same way, the mask removed 99.98 % of the samples the robot truly hid, and
11.6 % of what it removed was in fact visible: the price of the 5 mm + 24 px margin.

**What the mask buys.** The same 50 trials with the prediction off (`--no-mask`) pass all
six gates too. Paired by seed, the final tool error differs by −0.011 mm (95 % CI −0.029
to +0.007 mm, sign test p = 0.89): no detectable effect. The measured part is worse without
the mask in 33 of 50 trials (sign test p = 0.033), but by about 4 µm on average with an
interval that includes zero, and with two outcomes tested the Bonferroni-corrected p is
0.066: a few micrometres at most, not shown at this N. On the preset's own seed the run
without the mask looked clearly worse (0.48 mm against 0.32 mm final tool error); over 50
trials that was luck. The tracker's robust weights and its lost-frame verdict already keep
most of the plate's edges out of the estimate. What changes is
what the tracker *says*: without the mask it never reports "occluded by robot", calls the
covered frames lost, and starts a new cold search every few frames. Knowing it is blind is
worth having, but at this scene it is not an accuracy gain.

**A wrong robot model.** `g8_static_guide_joint_error` gives every joint a hidden 5 mrad
bias, so the robot predicted from the encoders is not the one drawn. The margin absorbs it
(recall 99.8 %), and the part is measured as well as before (0.123 mm), but the tool ends
3.7 mm from the goal: the same joint error moves the tool, and the static camera does not
look at the tool. Over 50 trials with ±5 mrad per joint the final tool p95 is 6.5 mm.
The preset judges the guidance without this effect: the known bias is taken out as a pose, and
0.33 mm of 1.5 mm allowed are left. A robot with such joints is still off by the full 3.7 mm.

**Limits.** The model that draws the image is the model matched, as everywhere at tier B.
The robot model that predicts the occlusion is the robot that is drawn, apart from the
encoder noise and the joint bias of one preset; link-length error and cables would need a
larger margin. The mask
removes what the robot hides, not the shadow it casts on the part; a shadow edge next to a
model edge can still be matched. The Studio redraws the arm at the logged encoder angles,
so it shows the predicted robot and cannot show where the prediction was wrong. The part
is static, and the approach does not try to keep it in view, it finishes blind. Only the
70° elevation is gated (single frames at 60°, 80° and 90° tracked the housing; the dome on
a dark platform was not detected at 80–90°). Robot-to-world calibration is exact; only the
camera errs.

## Runtime

Measured on one machine: 12-core Apple M4 Pro (8 performance, 4 efficiency cores),
release build, criterion medians, other jobs on the machine so that all-core
cells carry a few percent of noise. 640 × 480 wrist image with 2 × 2 supersampling and
cast shadows (`cargo bench -p vg-eval --bench g7_hot_paths`). Wall times are
measurements, not simulated time (the book keeps the two apart, chapter 8).

| Stage | `dome` | `snowflake` | `housing` |
|---|---:|---:|---:|
| Track, one frame | 2.60 ms | 1.61 ms | 4.38 ms (5.08 ms on a busier machine) |
| Detect, cold start, $\pm 30$ mm window | 55.2 ms | 61.5 ms | 217 ms (busier machine) |
| Render, one thread | 17.4 ms | 16.2 ms | 90.3 ms (24k render triangles) |
| Render, all cores (as the presets run) | 2.98 ms | 2.95 ms | 19.2 ms |

A whole 10 s preset run (300 frames, including writing the log) takes 1.93 s for the dome
and 1.69 s for the snowflake. The runs model the classical
survey-wide search with 0.52 s and the search inside proposals with 0.07 s. The tracker is a per-frame CPU
workload (a hidden-line raster, a few hundred one-dimensional searches and a $6\times 6$
solve per iteration) that suits the intended embedded processor's budget on paper, **but
it has not been profiled on that device**, as chapter 12 states for everything else.

## In the Studio

Open the Studio (`vg-server` and the web app) and choose a `g7_*` showcase. A strip
labelled **Detect · Track · Follow** names the phase and its evidence. What to look at:

- **`g7_dome_conveyor_wobble`.** In the 3D view the detection leaves faint wireframe
  hypotheses for 0.6 s; the true path is solid and the estimated path dashed; the
  ellipsoid is the $3\sigma$ position uncertainty drawn $\times 5$; the goal camera
  and the camera-to-goal error (drawn $\times 10$) show what the follower is chasing.
  Run it once with and once without feedforward and the other camera path appears as a
  ghost. The wrist image outlines the hypotheses with their fit.
- **`g7_snowflake_turntable_tilt`.** Watch the detection odds: the snowflake is the
  case where the detector says ambiguous or picks one of six arms, and the tip decides.
- **`g7_occlusion_reacquire`.** The occluder appears as a dark pane in the camera's
  view. The strip shows the coast time, the controller holding, and the first
  re-acquired frame.
- **`g7_housing_turntable`.** A part imported from a mesh: its smooth outline is an
  occluding contour that moves over the surface as it turns.
- **`g7_clutter_classical`, `g7_clutter_proposals`, `g7_clutter_learned`.** Run the
  classical one: its `Understand` cell says `two equal parts`, and the robot does not
  move; the proposals one says `right part`; the learned one shows the proposal
  outlines with their labels, the model, its version and its licence, and the measured
  proposer time. The wrist survey frame is held until the result arrives plus 1 s. The
  verdict chip uses truth for scoring only.
- **`g8_static_guide_occluded`.** The camera view opens on the static camera (a tab switches
  to the wrist). Masked edge samples are drawn as hollow violet rings and the predicted arm
  and plate as a dashed outline; the strip reads **Detect · Track · Guide**, and its Track
  cell is tagged "occluded by robot" while the plate covers the part; the timeline marks
  those spans as hidden by robot. The 3D view draws the static camera's frustum and the
  plate on the flange. `g8_static_guide_calib_error` is the same run with the camera off its
  calibration: watch the tool land a millimetre off.

The Studio view is a consumer of the logged run: it does not measure anything. The
strip, overlays and chip were looked at in a browser, not measured.

## Limitations

- **The whole part must be in view at the start.** With 0.6 to 0.75 of the part's visible edges in
  the image 973 of 978 starts were refused, and below that all of them.
- **A known support plane, and a yaw search only.** The cold start searches $(x, y,
  \psi)$ on a plane of known height. It does not search roll, pitch or height; a part that
  lies tilted or stacked would not be found. The tracker is 6-DoF once it has a start.
- **The static camera does one task.** G8 measures a static part and guides a tool to
  it (section "A static camera guides the robot"); it does not follow a moving part,
  does not plan to keep the part in view, and predicts the robot with an exact
  kinematic model.
- **One survey frame does not cover the table.** It shows 338 × 254 mm of 600 × 500 mm, and
  the robot takes only one.
- **Tier B.** The model that draws the image is the model that is matched. On the
  imported housing the image comes from a finer mesh than the tracker's, which is the
  honest part of the test, but manufacturing deviation, real materials, real optics and
  lighting are outside it. The thresholds of the appearance check were chosen on simulated
  frames.
- **A cast-shadow bias** in the tracker grows below about 72° camera elevation (with shadows off the dome error drops from about 0.2 mm to 0.01 mm). The presets look
  down at 80°.
- **No depth sensor, no fiducials.** The pose comes from one monocular image of model
  edges. The depth along the optical axis is the weakest direction and the covariance
  says so. Nothing is attached to the part.
- **Identity beyond the teach image.** The appearance check needs the part in view and
  one taught image under similar lighting. It is not used when the part is found again
  after a loss.
- **No learned 6D-pose model was tested.** The proposer that was run is a
  region proposer with a one-shot identity head; the study is on one scene family, CPU
  float32, with one of the two models (DINOv3) under a custom licence that restricts some uses.
- **Single seeds in the preset table; single machine in the timings.** The feedforward
  study (30 seeds) and the cold-start study (N = 200 per part) are multi-seed; the
  presets are not.

## References

The edge tracker follows Harris and Stennett (1990) and the formulation of Drummond and
Cipolla (2002). Chamfer matching is due to Borgefors (1988). The robust loss is Huber
(1964), with Tukey's biweight. NEES and gating: Bar-Shalom, Li and Kirubarajan (2001).
The models of the proposer study: Ravi et al. (2024, SAM 2) and the DINOv3 and
Perception Encoder reports. A learned 6D-pose estimator, not tested here, is
FoundationPose (Wen et al. 2024). Full entries in
[chapter 15](ch15-references.md). Project documents:
`docs/dev/adr/0016-3d-object-model-tracking-and-following.md` (with its addenda on
workpiece identity, mesh-derived models, model tolerance and weak yaw),
`docs/dev/adr/0017-scene-understanding-before-metric-tracking.md`,
`docs/dev/adr/0018-static-camera-guidance-and-predicted-occlusion.md`,
`docs/research/g7-scene-identity-study.md` and `docs/dev/results/object-following.md`.

## Exercises

1. Derive the rotational half of the row in equation (13.2): starting from
   $\mathbf{x}\mapsto\mathbf{x}+\delta\boldsymbol\theta\times\mathbf{x}$, show that
   $\mathbf{n}^{\top}\mathbf{J}(\delta\boldsymbol\theta\times\mathbf{x}) =
   (\mathbf{x}\times\mathbf{J}^{\top}\mathbf{n})^{\top}\delta\boldsymbol\theta$.
2. Count the hypotheses of the cold start for a $\pm 25$ mm window, and for the
   survey footprint $\pm 149\times\pm 107$ mm. Using 4.5 ms per 1000 hypotheses, what
   share of the 0.513 s modelled latency is search and what share refinement
   (19 refinements at 4 ms)?
3. To first order, and ignoring the floor of equation (13.3), by what factor does the mean
   NEES change if $\kappa$ is set to 1? If 4.0 was measured for the dome at $\kappa = 4$,
   what would it have been at $\kappa = 1$, and what does that say about the covariance?
4. Reproduce the 5.1 % bound for 0 confidently wrong in 50 trials from
   $z^{2}/(N+z^{2})$. What is it for 0 in 100? Compare with the rule of three, $3/N$.
5. Verify the one-sided exact sign test of the first gate row: 4 discordant scenes for
   the learned arm and 3 for the comparator give $p = 0.50$. How many discordant scenes,
   all in the learned arm's favour, would give $p < 0.05$?
6. Equation (13.4) bounds three log ratios. The marked twin's spread differs by about
   $+0.78$ and its texture by about $+0.6$ at a gain near 0 (study, development
   scenes). Which of the three checks rejects it, and why does a brightness-only
   check not?
7. A survey result arrives 1.7 s after capture and the follower's dropout limit is 1 s.
   Describe what the controller does, and why raising the limit to 2.5 s changes only
   the learned preset's lock-on. Which assumption of the filter does a 1.7 s old
   measurement stretch?
8. Run `vg-cli run g7_clutter_classical --seed 776` and read the log's `scene` record.
   Which hypotheses are listed, how many were tried, and why was none accepted? Which
   stage would have to change to start on the right part: the search, the verifier or
   the identity check?
9. Using (13.6), compute the position error a 0.02° camera rotation causes at 0.85 m and
   at 0.32 m. Why does the static camera need the calibration term in its reported
   covariance while the G7 wrist camera, re-observing the part at 0.32 m, mostly does
   not?
10. In the occluded study the plate hides the part for about two thirds of the captures.
    Which would hurt the final tool error more: halving the masking margin, or doubling
    the filter's process noise during the blind phase? Argue from what each changes.
11. Design question: the cold start does not search roll and pitch. Describe a part
   placement on the support plane for which this is wrong, and what the detector would
   report. What would you add to the verdict so that it refuses rather than follows?
