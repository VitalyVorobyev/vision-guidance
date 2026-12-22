# Classical perception

## The idea

*Perception* is the step that turns an image into the geometric quantities a guidance
law needs: where an edge is, which way it runs, where a part lies. This chapter covers
the *classical* methods of the project, those that use fixed rules about intensity and
no learned model.

Everything here rests on one fact: **an edge can be located much more finely than one
pixel.** A camera does not record an edge as a jump from one pixel to the next. Optics
and the finite size of a pixel smear the jump over two or three pixels, and the exact
grey values of those pixels encode where, between them, the edge lies. A measurement
that uses this is called *subpixel*.

The methods come in two kinds, and the project always uses them in the same order.

1. **Find roughly where the object is.** Threshold the image, trace the boundary of the
   bright region. The result is right to about one pixel and shaped like a staircase.
2. **Measure exactly where its edge is.** Along the rough boundary, look across the
   edge at many places and locate the edge in each of these one-dimensional cuts to a
   fraction of a pixel.

A third step turns pixels into millimetres: every measured image point is intersected
with the table plane (chapter 4). What follows that depends on the task: an offset path
for the tool, a straight line, or the pose of a known part.

The image operators belong to the pinned upstream library `vision-metrology`; the crate
`vg-perception` composes them. **Where this chapter describes what an operator does
internally, it describes the upstream code at revision `74faeee`**, which was read for this
purpose. The workspace has since moved to release 0.4.1, with identical results for every
preset. The upstream library works in
pixels and millimetres with `f32`; conversion happens in `vg_core::bridge` (chapter 2).

## Why an edge can be located below one pixel

Consider a straight boundary between a dark background of intensity $I_b$ and a bright
part of intensity $I_f$, and let $d$ be the signed distance from the boundary, positive
on the bright side. An ideal camera would record the step $I_b$ for $d < 0$ and $I_f$
for $d > 0$. A real one blurs the image with its *point spread function* (the image of
a point source). If that blur is a Gaussian of standard deviation $\sigma_e$, the
recorded profile across the edge is the step convolved with the Gaussian:

$$
I(d) = I_b + (I_f - I_b)\,\Phi\!\left(\frac{d}{\sigma_e}\right),
\qquad
\Phi(z) = \tfrac{1}{2}\left(1 + \operatorname{erf}\frac{z}{\sqrt{2}}\right). \tag{6.1}
$$

$\Phi$ is the cumulative normal distribution and $\operatorname{erf}$ the error
function. The profile $I(d)$ is called the *edge spread function*. Equation (6.1) is
exactly the model the tier B rasteriser uses (chapter 4; there the sign of the distance
is reversed, with $d$ negative inside the part): `edge_sigma_mm` is $\sigma_e$ measured
on the table, 0.24 mm by default, about 0.4 px at a stand-off of 0.30 m.

The derivative of (6.1) across the edge is a Gaussian bump centred on the edge:

$$
\frac{dI}{dd} = \frac{I_f - I_b}{\sigma_e\sqrt{2\pi}}\,
\exp\!\left(-\frac{d^{2}}{2\sigma_e^{2}}\right). \tag{6.2}
$$

So **the edge is where the derivative is largest**, and finding an edge becomes finding
the peak of a smooth curve from samples taken one pixel apart.

![Two panels. Left: an S-shaped intensity profile from 42 to 192 grey levels with nine dots at integer pixel positions and a dashed line marking the edge at 0.3 pixels. Right: the bell-shaped derivative with the same nine sample positions, and a dashed parabola through the three largest samples whose vertex lies at 0.24 pixels.](figures/edge.svg)

*Figure 6.1 — An edge at 0.3 px, blurred with $\sigma_e = 0.9$ px, as equation (6.1)
gives it. The dots are what a pixel grid records. The parabola through the three
largest derivative samples has its vertex at 0.24 px. Computed from the formulas; not a
measurement.*

The simplest peak estimate fits a parabola through the largest sample $b$ and its two
neighbours $a$ (before) and $c$ (after). With the largest sample at position $i$, the
vertex is at

$$
\hat{d} = i + \frac{1}{2}\,\frac{a - c}{a - 2b + c}. \tag{6.3}
$$

In figure 6.1 this gives 0.24 px for a true position of 0.30 px. The residual 0.06 px
is a systematic error of the parabola, which is not the shape of a Gaussian; it depends
on where the edge falls between pixels. Fitting the parabola to the logarithms of the
samples removes it for an exactly Gaussian peak. The random part of the error is
inversely proportional to the ratio of edge contrast $I_f - I_b$ to image noise: a
150-grey-level edge with 2 grey levels of noise can be placed to a few hundredths of a
pixel, and averaging many such points along an outline improves on that again. Figures
such as "1/26 of a pixel" in chapter 4 are of this origin.

Three conditions must hold for this to work, and each fails somewhere in practice:

- the blur must be at least about half a pixel, or the peak falls between samples and
  its shape is not sampled at all;
- the intensity must not saturate, or the profile is clipped and the peak is flat;
- only one edge may lie within the cut, or the peaks merge.

## Calipers: measuring along one-dimensional cuts

A *caliper* is a short line of samples laid across an expected edge, named after the
measuring tool. It reduces a two-dimensional image problem to the one-dimensional one
above. Three design choices matter.

**Averaging along the edge.** Sampling several parallel lines and averaging them
reduces noise by the square root of their number, provided the edge is straight over
that width. The upstream default uses 3 lines, at −1, 0 and +1 px from the cut.

**The derivative filter.** Differentiating amplifies noise, so the derivative is taken
with smoothing. The upstream default computes, at any real-valued position
$\mathbf{p}$, a locally weighted value and a directional derivative directly from the
surrounding pixels, with a tapered Gaussian weight of $\sigma = 1$ px:

$$
w(\mathbf{d}) = \exp\!\left(-\frac{\lVert\mathbf{d}\rVert^{2}}{2\sigma^{2}}\right)
\left(1 - \frac{\lVert\mathbf{d}\rVert^{2}}{r^{2}}\right)^{2},\qquad r = 4\sigma .
$$

Because the response is defined at any position, the peak can be refined beyond the
parabola (6.3): starting from the parabolic vertex, the upstream code repeatedly fits a
parabola to the response at three points $0.1\sigma$ apart and moves to its vertex, at
most four times. There is **no fit of the erf model** (6.1) in this pipeline; the edge
is the peak of the smoothed derivative.

**Polarity.** A caliper scans in a known direction, so an edge is either *rising* (dark
to bright along the scan) or *falling*. Requiring the expected polarity removes half of
all false candidates. A candidate must also exceed a threshold on the derivative, 5
grey levels per pixel by default.

## From single cuts to a curve: the `EdgeTracker`

One caliper gives one point. An outline needs hundreds, and they must be consistent:
neighbouring cuts should not jump between the true edge and a texture line beside it.
The upstream `EdgeTracker` takes a *prior curve* (a polyline roughly along the edge)
and returns a refined curve. Its steps, at the pinned revision:

1. **Stations.** The prior is resampled at equal arc length (4 px by default). At each
   station the tangent is the chord over ±10 px of arc and the normal is the tangent
   turned by 90°.
2. **Candidates.** A caliper along the normal, reaching `max_offset` (10 px by default)
   to either side, returns every derivative peak of the right polarity.
3. **Selection.** One candidate per station, or "no edge here", is chosen for all
   stations at once by dynamic programming. The cost favours strong edges, favours
   candidates near an expected offset (a Gaussian-shaped penalty of configurable width
   and weight), and charges for changes of offset between neighbouring stations. A
   closed curve is solved as a closed cycle.
4. **Smoothing.** The chosen offsets are smoothed with a penalised least-squares
   (Whittaker) smoother with a Huber loss: `bending_px` sets the length below which
   wiggles are removed, and stations without an edge are bridged.

The summary of a run contains three numbers that this project uses everywhere:

| Field | Meaning |
|---|---|
| `support` | fraction of stations at which an edge was selected |
| `residual_rms` | RMS distance, in pixels, between selected edges and the smoothed curve |
| `reject` | set when the support is below `min_support` (or a gap is too long); the returned curve is then the unmoved prior |

`support` and `residual_rms` are the raw material of the quality score, of the
heuristic policy of chapter 9 and of the recovery gate of chapter 10.

## Finding the object: thresholding and boundary tracing

The tracker needs a prior. For an isolated bright part on a dark table a global
threshold supplies one.

**Otsu's method** chooses the threshold from the histogram alone. For a threshold $t$,
let $\omega_b(t)$ and $\omega_f(t)$ be the fractions of pixels at or below and above
$t$, and $\mu_b(t)$, $\mu_f(t)$ their mean intensities. Otsu (1979) picks the $t$ that
separates the two classes best, in the sense of the largest *between-class variance*

$$
\sigma_B^{2}(t) = \omega_b(t)\,\omega_f(t)\,\bigl(\mu_b(t) - \mu_f(t)\bigr)^{2}. \tag{6.4}
$$

The upstream `otsu_threshold` evaluates (6.4) for all 256 grey levels and
`threshold_binary` marks pixels strictly above $t$ as foreground. The method assumes
that the histogram has two populations. It has no notion of *which* bright region is
the part.

**Boundary tracing.** `boundaries_of_mask` labels the connected foreground regions and
walks around each along the *cracks* between pixels, so every vertex has half-integer
coordinates and every segment is horizontal or vertical. It returns one closed loop per
outer boundary and one per hole, with a flag for loops that touch the image border. The
shoelace area of a loop equals its pixel count.

The traced loop is a **staircase**: correct on average, wrong by up to half a pixel at
each vertex, with a tangent that is only ever horizontal or vertical.

**Simplification.** The Ramer–Douglas–Peucker algorithm (Ramer 1972; Douglas and
Peucker 1973) replaces a polyline by a subset of its vertices such that no dropped
vertex is farther than $\varepsilon$ from the simplified line: keep the two end points,
find the vertex farthest from the segment between them, keep it if its distance exceeds
$\varepsilon$, and recurse on both halves. With $\varepsilon = 0.75$ px
(`rdp_eps_px`) a staircase along a straight edge collapses to its two ends, and the
simplified polygon is a usable prior for the tracker.

## From pixels to millimetres

Every refined image point is mapped to the table by the ray–plane intersection of
chapter 4: undistort the pixel, form the viewing ray, transform it into the table frame
with the **assumed** camera pose, and intersect it with $z = 0$. Upstream this is
`pixel_to_plane`, and `Curve::to_plane` applies it to every vertex. The result is a
polyline in table coordinates, in millimetres.

This is the step at which calibration enters. The image measurement can be exact to a
hundredth of a pixel and the metric result still wrong by millimetres, if the camera
pose or the plane is wrong (chapters 2 and 4).

## How this project implements it

### An unknown outline: `extract_unknown_contour`

`crates/vg-perception/src/external.rs` chains the steps for the overhead camera:

```rust
let thresh = cfg.threshold_override.unwrap_or_else(|| otsu_threshold(image));
let mask = threshold_binary(image, thresh);
let loops = boundaries_of_mask(&mask, Connectivity::C8);
// ... choose one outer loop, simplify it with RDP to `prior` ...
let mut tracker = EdgeTracker::new(rough_cfg)?;      // bending_px = 1.0
let pass1 = tracker.track(image, &prior, None)?;
tracker.set_config(base_cfg)?;                       // upstream defaults, bending_px = 4.0
let pass2 = tracker.track(image, &pass1.curve, None)?;
```

The rules it applies, all visible in the source:

- A candidate is an **outer** loop that does not touch the image border and encloses at
  least 150 px. Among candidates the one containing an optional prompt pixel wins,
  otherwise **the largest**. The others are counted as distractors and ignored.
- The loop is oriented so that the curve normal points into the bright part; the
  tracker then looks for *rising* edges.
- **Two passes.** The first uses a weak smoother so that the curve can leave the
  corners of the staircase polygon; the second starts from the result of the first and
  smooths at the default strength.
- The result is rejected if the second pass reports a reject or a support below 0.70.

The function returns the staircase and the refined curve on the table, an offset path
(next section) and diagnostics.

### Offset paths and their defects

A tool rarely travels on the outline itself. It travels at a fixed distance from it: a
dispensing nozzle 3 mm inside the edge, a cutter one radius outside. The *offset curve*
at distance $d$ of a curve $\mathbf{c}(s)$ with unit normal $\mathbf{n}(s)$ is

$$
\mathbf{c}_d(s) = \mathbf{c}(s) + d\,\mathbf{n}(s). \tag{6.5}
$$

For a smooth curve with curvature $\kappa$ (positive when the curve turns towards
$\mathbf{n}$), differentiating (6.5) with $\mathbf{n}' = -\kappa\,\mathbf{t}$ gives

$$
\mathbf{c}_d'(s) = (1 - \kappa d)\,\mathbf{t}(s).
$$

The offset curve runs in the same direction as the original while $\kappa d < 1$. When
the offset distance exceeds the local radius of curvature $1/\kappa$ on the concave
side, the factor turns negative: the offset curve runs **backwards**. This is a *fold*.
Three defects are distinguished upstream:

| Defect | What happened |
|---|---|
| fold | a stretch of the offset runs against the direction of the source curve |
| self-intersection | a stretch lies closer than $\lvert d\rvert$ to some other part of the source curve |
| collapse | the whole offset of a closed curve is invalid: the shape is narrower than $2\lvert d\rvert$ |

![Two panels showing a plate with a narrow tab. Left: the outline shifted inward by 9 units follows the shape. Right: shifted inward by 21 units, the two walls of the 30 unit wide tab have passed each other and the span across the top of the tab runs backwards.](figures/offset.svg)

*Figure 6.2 — Inward offset of an outline with a tab 30 units wide. At 9 units the
offset is valid. At 21 units the walls of the tab have passed each other, and the span
between them runs against the direction of the outline: a fold. Geometry computed by
shifting each segment and intersecting neighbours.*

`Curve::offset` (upstream) builds the offset segment by segment, rounds outer corners
with short chords, and **reports** the defects with their location; it does not remove
them. `valid_pieces()` returns the valid stretches. `extract_unknown_contour` copies
the defect kinds into `ContourDiagnostics::offset_defects` and sets `offset_valid`
accordingly. A caller must check the flag: a robot sent along a folded path reverses
direction in a corner.

### A straight edge: `extract_line_lsd`

For experiment E1 the overhead image contains one straight edge. `extract_line_lsd`
runs the upstream `LsdDetector`, keeps the **longest** segment of at least 30 px, lifts
its two end points to the table and orders them along world $+x$.

The upstream detector follows the outline of the line segment detector of von Gioi and
co-workers: image gradient, growing regions of pixels whose gradient directions agree
within 22.5°, and a statistical test (the *number of false alarms*, NFA) that rejects
regions likely to arise by chance. It is **not a faithful implementation of the
published algorithm**: it fits the line by the weighted second moments of the region,
has no rectangle refinement, and computes the NFA from the region pixels with different
constants. The book therefore calls it "LSD-like". The field `log10_nfa` holds the
decimal logarithm of the NFA; negative values are significant.

### Tracking a known edge from the wrist camera: `track_local_edge`

During contour following (chapter 7) the wrist camera sees a short piece of an outline
that is already known approximately. `track_local_edge` in
`crates/vg-perception/src/eye_in_hand.rs` measures that piece in every frame.

1. **Project the prior.** A window of ±42 mm of arc length around the current position
   on the known outline is sampled every 2 mm and projected into the image through the
   assumed camera pose **at capture time**. Points closer than 6 px to the border are
   dropped. With fewer than 6 points left the status is `OutOfView`.
2. **Determine the polarity.** A point 2 mm inside the part is projected as well; its
   side of the projected curve decides between rising and falling.
3. **Track.** One pass of the `EdgeTracker` with a search of ±22 px, an expectation of
   zero offset (width 14 px, weight 0.35) and a smoother of 3 px.
4. **Reject glare.** A station is discarded if any pixel in a 3 × 3 neighbourhood
   along the segment from its prior point to its edge point is at or above 248 grey
   levels. The fraction of such stations is kept as `saturated_station_frac`.
5. **Decide.** The status is `Lost` if the tracker rejects, if fewer than 4 stations
   remain, if the remaining support is below 0.7 × 0.50, or if the residual exceeds
   2.5 px.
6. **Lift and reduce.** The tracked curve is mapped to the table. The point of the
   curve nearest to where the optical axis meets the table becomes the *edge point*;
   the tangent there, the curvature and the signed lateral distance complete the
   `LocalEdgeObservation`.

The quality score is $\text{support} \times (1 - 0.5 \times \text{saturated fraction})$.
The same function also computes an uncertainty, which is the subject of chapter 9.

### The pose of a known part: `measure_part_pose`

The pose-reach task of chapter 5 needs the pose of a part whose shape is known.
`measure_part_pose` in `crates/vg-perception/src/part_pose.rs` obtains the refined
outline exactly as above (Otsu, largest unclipped outer loop of at least 400 px, RDP,
two tracker passes, lift to the table) and then **registers** it to the nominal outline
of the part.

*Registration* means finding the planar transform $(x, y, \psi)$ that maps the model
outline onto the measured one. The method is the *iterative closest point* algorithm
(ICP; Besl and McKay 1992) in its point-to-polyline form:

1. with the current pose, map every measured point into the model frame and find the
   nearest point on the model polyline;
2. compute the transform that maps those nearest points onto the measured points in the
   least-squares sense;
3. repeat until the pose stops changing.

Step 2 has a closed form in the plane. With both point sets centred on their centroids,
$\mathbf{a}_i$ the model points and $\mathbf{b}_i$ the measured points,

$$
\psi = \operatorname{atan2}\Bigl(\sum_i \mathbf{a}_i \times \mathbf{b}_i,\ \sum_i \mathbf{a}_i \cdot \mathbf{b}_i\Bigr),
\qquad
s = \frac{\sqrt{\bigl(\sum_i \mathbf{a}_i \cdot \mathbf{b}_i\bigr)^{2} + \bigl(\sum_i \mathbf{a}_i \times \mathbf{b}_i\bigr)^{2}}}{\sum_i \lVert\mathbf{a}_i\rVert^{2}}, \tag{6.6}
$$

where $\times$ is the scalar cross product $a_x b_y - a_y b_x$, and the translation
follows from the centroids. A *rigid* fit fixes $s = 1$; a *similarity* fit also
estimates the scale $s$. These are the upstream `fit_rigid` and `fit_similarity`, used
without robust weighting.

ICP converges to the nearest local minimum, and an outline matched to itself rotated by
180° is often a local minimum. The implementation therefore uses **several starts**:

```rust
for i in 0..k {                         // k = 12 start angles, 30° apart
    let yaw = std::f64::consts::TAU * i as f64 / k as f64;
    // start pose: this yaw, centroids aligned
    coarse.push(icp(&model_curve, &thinned, init, cfg.coarse_iters, false)?);
}
coarse.sort_by(|a, b| a.1.total_cmp(&b.1));
let (best_pose, best_rms) = icp(&model_curve, measured.points(), coarse[0].0, cfg.refine_iters, false)?;
let (similarity, _) = icp(&model_curve, measured.points(), best_pose, cfg.refine_iters, true)?;
```

Twelve short rigid runs (6 iterations on every fourth point), the best one refined
rigidly on all points (up to 30 iterations), and one similarity refinement from there.
The residual of the best start that differs by more than 0.2 rad is kept as
`runner_up_rms_mm`; a runner-up nearly as good as the winner means that the shape is
close to symmetric and the orientation is ambiguous. The measurement is rejected if the
rigid residual exceeds 0.6 mm or the fitted scale differs from 1 by more than 6 %.

**Why two fits are returned.** The function returns the *rigid* pose as the pose of the
part, and separately the image positions of the model's feature points, computed with
the *similarity* fit. The difference matters when the calibration is wrong.

Suppose the true camera is 3 mm closer to the table than assumed. The part then appears
1 % larger. Lifted to the assumed plane, the outline is a 1 % enlarged copy of the
model. A rigid fit cannot represent this; it centres the model in the enlarged outline,
and the model corners projected back into the image **do not lie on the image
corners**: they are about 1 % of their distance from the centre short. A similarity fit
absorbs the scale and reproduces the image corners. Image-based servoing (chapter 5)
compares image features with their goal positions and therefore needs features that
are where the image says they are. This is the reason that unfiltered IBVS and the
hybrid law reach the true stand-off in the mismatch experiment of chapter 5 while every
pose-based path ends 3.0 mm away.

### Coarse prior first, subpixel refinement second

Otsu fails as soon as the background contains something as bright as the part. The
general remedy is to separate *where the object is* from *where exactly its edge is*: a
coarse *prior* from any source, followed by the same subpixel refinement.
`crates/vg-perception/src/prior/` defines the interface (`RegionPriorProvider`
returns a `PriorProposal`, a polygon in pixels with provenance) and the refinement
`extract_contour_from_prior`:

| Pass | Search to either side | Station spacing | Smoother | Minimum support |
|---|---|---|---|---|
| 1, coarse | 15 px | 4 px | weak (1.5 px) | 0.35 |
| 2, fine | 4.5 px | 3 px | 2.0–2.5 px | 0.55 |

The first pass can pull a boundary that is wrong by many pixels onto the true edge; the
second measures it. `mean_refinement_shift_px` reports how far the edges ended up from
the vertices of the prior.

**No provider that runs inside the Rust code is a learned model.** The providers used
in this chapter are the classical threshold above, a *simulated* prior
(`vg_eval::PerturbedMaskPriorProvider`, moved from `vg-perception` to `vg-eval` in M1 / `H5`, which perturbs a polygon derived from the simulation's
ground truth: 3.6 px outward bias, 3.0 px random jitter and 2.2 px slow wobble, and derives its `confidence` from realized RMS perturbation) and a
replay of a polygon from a file. The simulated prior always lies near the right object,
by construction; what the experiments with it measure is the refinement stage.
Chapter 11 uses the file provider to replay proposals that real pretrained models
wrote offline, adds two stronger classical providers, and shows that the simulated
prior was a poor stand-in for a model.

## Showcase

### Staircase against subpixel outline

```bash
vg-cli e2-suite
```

```text
E2 Unknown Contour Suite (seed=202, success=true)
  kidney                 stair_rms=0.3488mm refined_rms=0.0465mm max=0.1350mm holes=0 distractors_ignored=0 offset_defect=true
  bracket_l              stair_rms=0.3708mm refined_rms=0.0533mm max=0.2048mm holes=0 distractors_ignored=0 offset_defect=true
  plate_with_hole        stair_rms=0.3735mm refined_rms=0.0529mm max=0.1688mm holes=1 distractors_ignored=0 offset_defect=true
  plate_with_distractor  stair_rms=0.3661mm refined_rms=0.0562mm max=0.1497mm holes=0 distractors_ignored=1 offset_defect=true
```

Four shapes are rendered into the overhead camera (one pixel covers 0.76 mm on the
table) and their outlines extracted. The evaluator measures the distance of every
outline point from the true analytic boundary. The staircase is off by 0.35–0.37 mm
RMS, about half a pixel, as expected from tracing along pixel cracks. The refined
outline is off by 0.05–0.06 mm RMS, about 1/15 of a pixel, and at most 0.20 mm. The
largest errors are at the concave corner of the L-bracket, where the smoother rounds
what should be sharp. (Tier B, lit cell model, seed 202, one image per shape. Under the
earlier flat model, with no side wall, shadow or texture on the part, the refined
outlines were 0.03–0.04 mm RMS.)

`holes=1` shows that the hole of the third shape was found and not mistaken for a
part; `distractors_ignored=1` that a second, smaller object was passed over by the
largest-area rule. `offset_defect` reports a separate test (`offset_defect_detected_on_large_offset`, M1 `H8`): the suite requests a `-40 mm` inward offset for each shape and requires every shape to report the resulting collapse/self-intersection.
For the plate with a distractor the requested offset produces no defect; the suite
still reports success, because this flag is not part of its pass criterion.

### A straight line, and a path from it

```bash
vg-cli run e1_external_line_open_loop
```

```text
scenario=e1_external_line_open_loop fidelity=SyntheticImage seed=201 steps=280 sim=2.79s wall=54.43ms success=true
  cross_track: rms=0.0391mm p95=0.1027mm max=0.1714mm | yaw: rms=0.0064deg max=0.0064deg | standoff_rms=0.0657mm
```

One overhead image, one detected segment, lifted to the table and followed open-loop
by the robot (chapter 7 explains "open-loop"). The camera ends up 0.039 mm RMS from the
true edge and 0.006° off its direction: this is the accuracy of the line measurement
and of the calibration together, with nothing moving in the scene. (Tier B, seed 201,
one run.)

### Where the threshold fails

```bash
vg-cli e2-hybrid
```

```text
E2 Coarse-Prior-to-Subpixel Ablation, simulated prior (seed=203, improvement=2.88x, success=true)
  otsu_textured_clutter    acq_rms=Some(94.49688211083856) run_rms=None run_max=None
  hybrid_textured_clutter  acq_rms=Some(0.43409229932357984) run_rms=None run_max=None
  coarse_mask_only         acq_rms=None run_rms=Some(1.4141552521253395) run_max=Some(2.9173660039861105)
  hybrid_subpixel          acq_rms=None run_rms=Some(0.4917793840544407) run_max=Some(0.574627121889618)
  frozen_json_hybrid       acq_rms=None run_rms=Some(0.4917793840544407) run_max=Some(0.574627121889618)
```

The first row is the failure. On a textured scene with a bright distractor the
threshold-and-largest-region rule selects the wrong object, and the "outline" is
94.5 mm from the part. The second row starts from the simulated prior on the same
image and ends 0.43 mm RMS from the true boundary. The comparison is not between a
classical and a learned method: **the simulated prior is derived from ground truth**
and cannot select the wrong object. The row shows that the refinement stage recovers a
subpixel outline from a boundary several pixels wrong, on a textured image.

The lower three rows trace the outline with the robot, open-loop. Following the
unrefined prior gives 1.41 mm RMS; following the refined outline 0.49 mm, a factor of
2.88 (3.09 under the earlier flat model; the scenario's gate asks for 2.5). The last row replays the same prior from a file and is identical by construction.
(Tier B, seed 203, one run each.) The 0.49 mm is larger than the 0.05 mm of the first
showcase because this scene has texture, a softer edge ($\sigma_e = 0.34$ mm) and more
noise (6.5 grey levels), and because the figure includes the motion of the robot.

### In the Studio

Choose `e2_unknown_contour_suite` or `e1_external_line_open_loop` in the **Studio**
workspace. The camera view shows the overlays that the perception code returned: the
raw staircase (`raw_mask`), the refined contour and the stations, drawn valid or
invalid. For an E4 scenario the camera view shows the projected prior arc, the tracked
edge and the stations of `track_local_edge` frame by frame; stations rejected for glare
are drawn as invalid.

## Limitations and failure modes

- **Tier B only.** Every number above comes from the rasteriser, whose edges are
  exactly the model (6.1), on a uniform or mildly textured background, with exact
  intrinsics. Real edges have shading, burrs, shadows and chromatic blur. None of the
  accuracy figures transfers to a real camera.
- **Otsu plus largest region is a rule for an isolated bright part.** A brighter or
  larger distractor wins (94.5 mm error above). A dark part on a bright table would
  need the opposite polarity, which is not implemented; the code assumes a bright part.
- **One part.** Loops that touch the image border are discarded, so a part that is not
  fully visible gives no measurement (`OutOfView` in `measure_part_pose`).
- **The smoother rounds corners.** The refined outline is a smooth curve; sharp corners
  are cut by a few tenths of a millimetre. Corner positions are therefore never
  measured directly. In `measure_part_pose` they come from the fitted model.
- **The tracker follows the strongest consistent edge within its search range.** A
  parallel edge within ±22 px (a shadow line, the far side of a thin part, a second
  part) can be selected instead. Nothing verifies that the tracked edge belongs to the
  intended object, except indirectly through the support.
- **Glare rejection is a fixed threshold** of 248 grey levels on 8-bit data. It does
  not detect partial saturation or blooming below that value.
- **ICP needs a good shape model and an unoccluded outline.** There is no robust loss;
  a part outline with a missing stretch biases the fit. Symmetric shapes are ambiguous
  in orientation; `runner_up_rms_mm` reports this and nothing acts on it.
- **Offset defects are reported, not repaired.** The scenario
  `e2_unknown_contour_suite` moreover requests a −3 mm offset and then follows the
  un-offset contour (chapter 14).
- **The line detector is LSD-like, not LSD**, and the E1 scene contains exactly one
  edge. Its behaviour among many lines is untested here.

## References

Thresholding: Otsu (1979). Polyline simplification: Ramer (1972); Douglas and Peucker
(1973). Edge detection by smoothed derivatives and the trade-off between noise and
localisation: Canny (1986). Subpixel extraction of edges and lines: Steger (1998).
Registration by iterative closest point: Besl and McKay (1992); the closed-form fit
of each iteration: Umeyama (1991). The line segment
detector that the upstream implementation follows in outline: Grompone von Gioi,
Jakubowicz, Morel and Randall (2010). Back-projection to a plane: Hartley and Zisserman
(2004). Full entries in [chapter 15](ch15-references.md); the project's design record
is `docs/dev/adr/0004-fast-image-synthesis-and-metrology-pipeline.md`.

## Exercises

1. Derive equation (6.2) from (6.1), and show that the full width at half maximum of
   the derivative is $2\sqrt{2\ln 2}\,\sigma_e \approx 2.35\,\sigma_e$.
2. Samples of a derivative response are $a = 23.5$, $b = 63.0$, $c = 49.0$ at positions
   −1, 0, +1. Compute the parabolic vertex with (6.3). Then apply (6.3) to the
   logarithms of the three values and compare with the true position 0.30.
3. A histogram has two equally populated classes at grey levels 40 and 200. Evaluate
   (6.4) for $t = 100$ and for $t = 30$. What happens to the optimum when the bright
   class holds only 1 % of the pixels and the dark class has a standard deviation of
   20 grey levels?
4. A staircase runs along a straight edge inclined at 45°. What is the largest distance
   of a staircase vertex from the true edge, in pixels? Which $\varepsilon$ makes RDP
   reduce the staircase to its two end points?
5. A circular hole of radius 4 mm is offset by 5 mm towards its centre. Use
   $\mathbf{c}_d' = (1 - \kappa d)\,\mathbf{t}$ to describe the result. Which of the
   three defects is reported?
6. Show that for points related exactly by a rotation $\psi$ and scale $s$ about the
   centroid, equation (6.6) returns $\psi$ and $s$.
7. Run `vg-cli run g1_pose_reach_calib_mismatch --law pbvs` and
   `vg-cli run g1_pose_reach_calib_mismatch --law ibvs`. Using the section on rigid and
   similarity fits, explain which of the two outputs of `measure_part_pose` each law
   consumes, and why one ends 3.000 mm from the goal.
