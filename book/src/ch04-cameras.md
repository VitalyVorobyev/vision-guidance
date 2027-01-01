# Cameras and image formation

## The idea

A camera turns a three-dimensional scene into a grid of numbers. For guidance we need
the geometry of that map in both directions:

- **projection**: where in the image does a given 3D point appear?
- **back-projection**: which 3D points could have produced a given pixel?

Projection loses one dimension. A pixel fixes a *ray* through the camera centre, not a
point. To get a point back we need one more piece of knowledge, and in this project it
is almost always the same one: the point lies on a known plane, the table.

The second half of the chapter describes how the simulator produces observations: an
exact projection with noise (tier A), and a rendered grey-level image (tier B). Knowing
what the simulated camera does and does not model is necessary to judge every result in
the book.

## The pinhole model

![Side view of the pinhole geometry: the camera centre, the normalised plane at unit distance, a point P at depth Z on a plane, and the ray joining them.](figures/pinhole.svg)

*Figure 4.1 — Pinhole projection in the camera's x–z plane. A point at depth $Z$ is
mapped to the normalised plane $z = 1$ by dividing by $Z$. Back-projection runs the
other way: the pixel fixes the ray, and a known plane fixes the point on it.*

Let ${}^{c}\mathbf{p} = (X, Y, Z)$ be a point in the camera frame (chapter 2: $z$
forward, $x$ right, $y$ down), with $Z > 0$. Projection has three steps.

**1. Perspective division.** The *normalised image coordinates* are

$$
x = \frac{X}{Z}, \qquad y = \frac{Y}{Z}.
$$

They are dimensionless: tangents of the angles between the ray and the optical axis.
All points on one ray share one $(x, y)$.

**2. Lens distortion.** A real lens bends rays slightly; the bend grows with distance
from the image centre. The Brown–Conrady model with five coefficients
$(k_1, k_2, k_3, p_1, p_2)$ maps $(x, y)$ to distorted coordinates $(x_d, y_d)$. With
$r^{2} = x^{2} + y^{2}$:

$$
\begin{aligned}
x_d &= x\,(1 + k_1 r^{2} + k_2 r^{4} + k_3 r^{6}) + 2 p_1 x y + p_2 (r^{2} + 2x^{2}),\\
y_d &= y\,(1 + k_1 r^{2} + k_2 r^{4} + k_3 r^{6}) + p_1 (r^{2} + 2y^{2}) + 2 p_2 x y .
\end{aligned}
$$

The $k$ terms are *radial* distortion (barrel for $k_1 < 0$, pincushion for $k_1 > 0$);
the $p$ terms are *tangential* distortion, caused by lens elements that are not
perfectly centred.

**3. Intrinsics.** The sensor samples the image on a pixel grid:

$$
u = f_x\,x_d + c_x, \qquad v = f_y\,y_d + c_y .
$$

$f_x, f_y$ are the focal length expressed in pixel widths and heights; $(c_x, c_y)$ is
the *principal point*, the pixel where the optical axis meets the sensor. In matrix
form, with the *camera matrix* $\mathbf{K}$:

$$
\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} =
\mathbf{K}\begin{bmatrix} x_d \\ y_d \\ 1 \end{bmatrix},
\qquad
\mathbf{K} = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}.
$$

Pixel coordinates follow the convention that pixel $i$ is *centred* at coordinate $i$:
the top-left pixel covers $[-0.5, 0.5]$ in both directions.

### Back-projection

Going from a pixel to a ray inverts the three steps in reverse order. Steps 3 and 1 are
trivial. Step 2 has no closed-form inverse: the distortion polynomial must be inverted
numerically. The camera model used here does it with a fixed number of Newton
iterations (8 for the wrist camera). The result is a direction
$\mathbf{d} = (x, y, 1)$ in the camera frame.

### From a pixel to a point on the table

Let the plane be given in the camera frame by a unit normal $\mathbf{n}$ and a point
$\mathbf{p}_0$ on it. The ray is $s\,\mathbf{d}$ with $s > 0$. It meets the plane where
$\mathbf{n}^{\top}(s\,\mathbf{d} - \mathbf{p}_0) = 0$:

$$
s = \frac{\mathbf{n}^{\top}\mathbf{p}_0}{\mathbf{n}^{\top}\mathbf{d}},
\qquad
{}^{c}\mathbf{p} = s\,\mathbf{d}.
$$

The division fails when the ray is parallel to the plane, and the answer is meaningless
when $s \le 0$ (the plane is behind the camera). For a camera looking straight down
from height $h$, $\mathbf{n}^{\top}\mathbf{p}_0 = h$ and $\mathbf{n}^{\top}\mathbf{d} = 1$,
so the point is simply $h\,(x, y, 1)$: **one normalised unit is $h$ metres on the
table**, and one pixel is $h/f$ metres.

This single-camera reconstruction is the basis of every measurement in the book. Its
accuracy depends on three assumed quantities: the intrinsics, the camera pose (through
the hand-eye transform) and the plane. Chapter 2 worked out what a hand-eye error does
to it.

## The cameras of the simulated cell

Both cameras are defined in the cell file `assets/cells/ur5e-bench.json`, as `cam_eih` and
`cam_ext`.

| | Wrist camera (eye-in-hand) | Overhead camera (external) |
|---|---|---|
| Image size | 320 × 240 px | 640 × 480 px |
| $f_x = f_y$ | 520 px | 950 px |
| Principal point | (160, 120) | (320, 240) |
| Distortion | $k_1 = -0.06$, $k_2 = 0.015$, $k_3 = p_1 = p_2 = 0$ | the same coefficients |
| Mounting | 40 mm along the flange axis, axes parallel to the flange | fixed, 0.72 m above the table |
| Frame rate | 25 Hz in most scenarios | used for single images |

Some derived numbers for the wrist camera, worth having in mind when reading results:

| Stand-off $h$ | Size of one pixel on the table, $h/f$ | Field of view on the table |
|---|---|---|
| 0.30 m | 0.577 mm | 185 × 138 mm |
| 0.35 m | 0.673 mm | 215 × 162 mm |

The image corner has $r^{2} = (160/520)^{2} + (120/520)^{2} = 0.148$, where the radial
factor is $1 - 0.06 \cdot 0.148 + 0.015 \cdot 0.148^{2} = 0.9914$. The corner is drawn
1.7 px closer to the centre than an ideal pinhole would put it. This is a mild barrel
distortion, enough that code which ignores it would be wrong by more than the
measurement noise.

The model types come from the pinned `vision-calibration` library
(`vg_core::calibration` wraps them), so projection and back-projection are the same
code a calibration tool would use:

```rust
/// Project a camera-frame point to pixel coordinates.
pub fn project_point(&self, p_cam: &Point3<f64>) -> Option<Point2<f64>>
/// Back-project a pixel to a camera-frame ray direction with `z = 1`.
pub fn backproject_pixel(&self, pixel: &Point2<f64>) -> Vector3<f64>
```

## Tier A: analytical observations

At tier A no image exists. The simulator projects known model points through the
**true** calibration and adds noise. `observe_point_set_mode_a` in
`crates/vg-sim/src/observer.rs` does the following for each feature point:

1. transform the point from the part frame to the true camera frame;
2. reject the whole observation as `OutOfView` if the point is closer than 0.02 m in
   depth or projects less than 2 px inside the image border;
3. add independent zero-mean Gaussian noise to $u$ and to $v$:

```rust
px[0] += rng.normal(0.0, pixel_noise_std_px);
px[1] += rng.normal(0.0, pixel_noise_std_px);
```

The default standard deviation is 0.15 px, which at 0.30 m stand-off corresponds to
0.087 mm on the table.

Tier A is useful because it isolates control from perception: any failure is a failure
of the control law, the kinematics or the timing. Its noise model is also its weakness.
Real feature errors are not independent between points or between frames; they are
correlated, they depend on blur and contrast, and they include outright mismatches.
Tier A has none of that. **The data association is perfect by construction**: point $i$
of the observation is always point $i$ of the model.

## Tier B: the synthetic image

At tier B the simulator renders an 8-bit grey-level image, and the real perception code
has to find the part in it. The renderer is `render_shape_image` in
`crates/vg-sim/src/raster.rs`. It is a small analytic ray caster, not a general
renderer, and it is fast enough to run inside the control loop (a 5 s run with 125
images takes about one and a half seconds in a release build).

For each pixel:

1. **Ray.** The pixel centre is back-projected through the true camera model, including
   distortion. The rays depend only on the intrinsics, so they are computed once per
   camera and cached (`RayCache`).
2. **Intersection.** The ray is intersected with the part's plane, giving a point in
   part coordinates.
3. **Shape.** The part is described by a *signed distance function* (SDF): a function
   $d(\mathbf{p})$ that returns the distance from $\mathbf{p}$ to the part outline in
   millimetres, negative inside. The L-bracket, for instance, is the union of two
   rounded rectangles, and the SDF of a union is the minimum of the two SDFs.
4. **Edge profile.** The coverage of the pixel by the part is not a hard step but a
   smooth one, the integral of a Gaussian:

$$
\alpha(d) = \tfrac{1}{2}\left(1 + \operatorname{erf}\!\left(\frac{-d}{\sigma_e\sqrt{2}}\right)\right),
$$

```rust
let alpha = 0.5 * (1.0 + libm::erf(-d_mm * inv_sigma_sqrt2));
let mut val = cfg.bg_dn + cfg.grad_x_dn_per_m * px_m + contrast * alpha;
```

   with $\sigma_e = 0.24$ mm by default. The grey value blends background (42 DN) and
   part (192 DN) by $\alpha$, plus a linear illumination gradient across the scene.
   ("DN" is digital number, the 0–255 grey level.)
   This is the edge profile of the *flat* shading model. The default, *lit* model
   (below) keeps it to split a pixel between the part's top face, its side wall and
   the table, and replaces the two constant grey levels by shaded ones.
5. **Optional effects**, each switched on by a scenario: procedural surface texture,
   glare spots (Gaussian blobs, optionally with a specular lobe), a rectangular
   occluder, and motion blur.
6. **Noise and quantisation.** Additive Gaussian noise (2 DN by default), rounding and
   clamping to 0–255.

**Motion blur** is produced by rendering the scene from several camera positions spread
over the exposure time and averaging them. Only the camera's translation during the
exposure is used; its rotation is ignored.

### The lit cell

The default shading (`Shading::Lit`, in `crates/vg-sim/src/lighting.rs`; design record
[ADR 0012](https://github.com/VitalyVorobyev/vision-guidance/blob/main/docs/dev/adr/0012-lit-cell-sensor-model.md))
models a small, explicit cell instead of two grey levels on an infinite plane. One rectangular
Lambertian panel, 0.8 × 0.6 m, hangs 1.3 m above a finite matte table (0.60 × 0.50 m,
with seeded grain and faint scratches), and a room ambient term adds a quarter of the
irradiance at the table centre. The part is brushed metal, 3 mm thick; its top face is
the work plane $z = 0$ that perception assumes, so the geometry of the previous
sections is unchanged, and the tabletop lies 3 mm below it. Per pixel the ray is
intersected with the top face, the tabletop and the floor, and:

- **Direct light on horizontal surfaces** is Lambert's contour integral over the edges
  of the panel, which gives the exact irradiance from a polygonal area light. The
  side walls use 4 × 4 stratified samples of the panel instead.
- **The part's soft shadow** on the table uses the same 16 panel samples, evaluated only
  near an edge, together with a contact ambient-occlusion term at the foot of the wall.
- **The top face reflects the panel**: an anisotropic GGX highlight (rougher across the
  brushing direction than along it), evaluated at a representative point
  of the panel with the roughness widened by the panel's angular size.
- **Normalisation.** The shaded value is divided by the irradiance at the table centre,
  so `bg_dn` and `fg_dn` keep their meaning: the grey levels of the table and of the
  part at nominal irradiance. Ramp, sine texture, glare spots, occluder, noise and motion
  blur are applied on top.
- **Band limit.** No surface texture is finer than a pixel's footprint on the table
  (about 0.6–0.8 mm). Brush marks finer than that aliased into long stripes that the
  line detector merged into one "line" along the middle of a bar, so the brush residue is
  1.2 mm across with 0.8 % contrast, below the noise.

The lit model costs about three to four times as much per frame as the flat one. It is
still tier B: an analytic rasteriser with one explicit light, not a physically based
renderer. The tier B numbers in this book use it unless the text says otherwise. The
exceptions are the first study of chapter 11, which uses the two-level `Shading::Flat`, and
the photometric scenes below.

![A 320 by 240 grey-level image of a bright L-shaped part on a dark background, displaced and rotated from the image centre.](figures/tierb-start.png)

*Figure 4.2 — The image the tracker received at step 0 of `g1_pose_reach_nominal`
(tier B, seed 702, PBVS): the L-bracket seen from the start pose, 63.9 mm and 14.0°
from the goal.*

![The same part seen centred and axis-aligned in the image.](figures/tierb-goal.png)

*Figure 4.3 — The image at 2.0 s of the same run, after convergence: the camera is 0.30 m
above the part origin and aligned with the part axes. Both frames were saved from the
running server (`/api/runs/{id}/frame/{step}`, source `tracker_input`) and are unmodified.
They show the simple two-level shading (`Shading::Flat`); the lit model shows the same part
with a side wall, a soft shadow on a grained table and a brushed highlight.*

### What tier B does not model

This list matters more than the list of what it does.

- **The blur is defined on the object, not in the image.** $\sigma_e$ is a length in
  millimetres on the part. A real lens has a point-spread function in the image, so
  real blur in millimetres grows with distance; here the edge has the same physical
  softness from any distance. There is no defocus.
- **No pixel-area integration.** Each pixel is one ray through its centre. The smooth
  edge profile stands in for the integration a real pixel performs.
- **Noise is additive Gaussian and signal-independent.** Real sensors have shot noise
  that grows with brightness, fixed-pattern noise and quantisation effects.
- **No vignetting, no rolling shutter, no colour, no inter-reflections.** The only
  shadow is the part's own on the table; there is one light and a constant ambient
  term.
- **No robot in the image by default.** In the lit cell model the arm and the tool never
  occlude the part or shade it. The photometric model can draw the arm and its shadow.
- **Simple parts.** A part is a plate of constant thickness (3 mm) with vertical walls;
  its top face is the work plane. There is no bevel, no chamfer and no part whose height
  varies. (The laser-seam scenarios of chapter 7 use a separate surface model,
  `crates/vg-sim/src/surface.rs`, which the lit model does not shade.)
- **Band-limited textures.** Grain, scratches and brush marks are kept coarser than a
  pixel. A real brushed part with visible streaks can break the line detector in a way
  these images cannot show.
- **The scene is one part on a plain table.** There is no clutter and no second object
  (except in the scenarios that add one on purpose). Finding the part is therefore far
  easier than in a real cell.

A measurement made on these images shows that the geometry, the timing and the
algorithms are consistent. It does not show that the perception would work on a real
image. That is the meaning of "tier B". The one check on real photographs so far used
chessboards seen by two robot arms: the edge tracker measured them to 0.16 and 0.27 pixels
(chapter 12). No real workpiece has been measured. Physically rendered (tier C) frames exist only
as a few offline datasets that are replayed in tests (chapter 12), and no simulation
loop runs on them.

### Photometric mesh scenes

The 3D-object scenarios of chapter 13 can also be drawn with the photometric model
(`Shading::Photometric`, ADR 0014), which the planar E4 scenes already used. It keeps the
lit model's geometry (which triangle each sub-sample sees, and its normal) and replaces
the shading and the sensor:

- **Light in physical units.** Each of the 16 panel samples is a source with a power in
  watts. The radiance a point sends to the camera comes from the shared
  `calib-light-physics` crate: a GGX microfacet BRDF with a conductor Fresnel term for
  metals, converted to photo-electrons for the 6.9 µm pixel, f/4 lens and exposure time.
  Every material reflects at most the light it receives, at any angle from 0° to 85°.
  The samples are points, not an area light: each is given a disk twice the size of its
  share of the panel, which only widens its highlight, so that a curved face mirrors one
  panel instead of 16 spots.
- **Shadows on the part itself.** For every panel sample a depth map is rendered from the
  sample's position. A point on the part is lit by the samples whose map does not see
  something closer, so the body shadows the flange and one part shadows another. The arm,
  when present, shadows the same way.
- **A sensor.** The image is blurred by the lens's point-spread function at the part's
  distance, and every pixel is read out with Poisson shot noise, read noise, full-well
  clipping and a 12-bit converter (EMVA 1288). Noise now grows with brightness.

![The turned housing in the lit model: a light grey part, softly shaded, on a dark platform.](figures/g7-housing-lit.png)

*Figure 4.4 — Step 0 of `g7_housing_turntable` (tier B, lit model, seed 775), the image
the tracker received.*

![The same pose in the photometric model: the flat faces of the machined part are bright, the dome is dark except for one soft reflection of the light panel, the platform is nearly black and the table around it is grey.](figures/g7-housing-photometric.png)

*Figure 4.5 — Step 0 of `g7_housing_turntable_photometric` (same seed and pose):
machined aluminium on a matte ceramic table, 0.4 ms exposure. A flat metal face mirrors
the large panel and is bright; the dome mirrors it only in a small region, as one soft
patch slightly blurrier than the panel's outline. Both frames were saved from the running server by
`book/scripts/make_figures_ch04.py` and are unmodified.*

On metal the exposure becomes a perception parameter. At the photometric default of 2 ms,
about 12 % of this frame is clipped; blurred and clipped, the edges of the flat faces move
far enough that the detector rejects its (correct) best pose as ambiguous, and the part is
never acquired. At 0.4 ms nothing on the part clips, and over 12 paired seeds the tracker
followed the photometric part as closely as the lit one (0.222 against 0.232 mm follow
RMS, no lost frame). The photometric estimate was better in position (0.112 against
0.158 mm, better in all 12 pairs) and worse in rotation (0.079° against 0.057°, worse in
all 12 pairs). The position result was not what we expected before the run, and it does
not mean the photometric model is the more faithful one: the two models differ in more
than shading. Giving the lit model the same lens blur closed about a third of the position
gap (0.141 mm) and raised its rotation error even more (0.088°); giving it the
photometric sensor's lower noise changed nothing. The rest is unexplained (tier B,
N = 12, `vg-cli study g7-photometric`). The model still renders no light bounced between
surfaces, no texture other than the table's, no colour, no rolling shutter and no lens
flare, and one point-spread function serves the whole frame.

## Time: capture, arrival and loss

An image describes the scene at the moment of exposure. The controller receives the
result later. The simulator models this with a queue (`ObservationQueue` in
`crates/vg-sim/src/observer.rs`).

Every observation carries a **capture time** and an **arrival time**. The delay between
them is either a single configured value with optional jitter, or the sum of the stages
of a `PipelineLatencyModel`:

$$
t_{\text{arrival}} - t_{\text{capture}} \;=\; \tfrac{1}{2}\,t_{\text{exposure}} + t_{\text{readout}} + t_{\text{inference}} + t_{\text{transport}} .
$$

Half the exposure appears because the capture time is taken as the middle of the
exposure. The scenario `g1_pose_reach_latency` uses 4 ms exposure, 8 ms readout,
100 ± 20 ms inference and 8 ms transport: 118 ms on average.

At each control step the controller polls the queue and receives the newest observation
that has arrived. Frames can also be lost: in fixed time windows, independently with a
given probability, or in bursts.

Two consequences follow, and both are used in chapter 5.

- The *age* of the observation in use, $t_{\text{now}} - t_{\text{capture}}$, is never
  less than the delay and grows by up to one camera period (40 ms at 25 Hz) until the
  next frame arrives.
- The envelope records where the controller believed the camera was **at capture
  time** (`assumed_world_se3_camera_at_capture`). A pixel measured in an old image must
  be back-projected from that pose, not from the present one. The robot has moved in
  between.

Chapter 8 treats delay compensation.

## Showcase

### Measuring a part pose from tier B images

```bash
vg-cli run g1_pose_reach_nominal --law pbvs
```

```text
scenario=g1_pose_reach_nominal fidelity=SyntheticImage seed=702 steps=500 sim=4.99s wall=1570.12ms success=true
  ...
  pose reach: law=pbvs estimator=false start_offset=63.9mm/14.0deg part_pose=[-16.9, 10.6]mm 7.2deg
  final: pos=0.025mm rot=0.021deg (tolerance 1mm / 0.5deg) success=true converge=1.77s path=68.5mm peak=141.6mm/s fov_exit=false lost_frames=0/125 saturated_steps=18 singularity_steps=0 stopped=false
  first part-pose measurement: err=0.018mm / 0.006deg (over the run: rms 0.022mm / 0.020deg, n=125)
```

The last line is the subject of this chapter. In each of the 125 images the perception
code (`vg_perception::measure_part_pose`; chapter 6) found the outline
of the bracket, lifted it to the assumed table plane by the ray–plane intersection
above, and fitted the known part shape to it. The evaluator compared each measured part
pose with the true one: 0.022 mm and 0.020° RMS. With one pixel covering 0.58 mm, that
is about 1/26 of a pixel. (Tier B, scenario `g1_pose_reach_nominal`, seed 702, one run,
125 measurements.)

Such a figure is plausible for an outline of several hundred edge points on a clean
synthetic image with a perfectly known shape, exact intrinsics and an exact table
plane. It must not be read as an accuracy claim for a real camera: every item in the
list of unmodelled effects above would add error.

### What a wrong hand-eye transform does to the same measurement

```bash
vg-cli run g1_pose_reach_calib_mismatch --law pbvs
```

```text
  first part-pose measurement: err=2.103mm / 1.005deg ...
```

Here the true camera is displaced by (2, −1.5, 3) mm and rotated by 1° about the
optical axis relative to the assumed hand-eye transform. The image processing is the
same and just as precise, but the result is placed in the world through a wrong camera
pose, and the measured part pose is off by 2.1 mm and 1.0°. Precision in the image does
not protect against a calibration bias. Whether this error reaches the task depends on
the control law, which is the main result of chapter 5. (Tier B, seed 703, one run.)

### In the Studio

In the **Studio** workspace, run a tier B scenario such as `g1_pose_reach_nominal`. The
camera view shows the frame the tracker received at the selected step, with the measured
features and their goal positions drawn over it; scrub the timeline to see the part move to
the image centre. The *Setup* tab, section *Perturbations*, holds what can be changed
interactively: transport delay, a dropout window, a step disturbance of the part, and the
hand-eye error (not every scenario offers all of them). Blur, glare and noise are fixed by
the scenario. The **Observation age** chart in the timeline dock shows the sawtooth
described above.

## Limitations and failure modes

- **Plane assumption.** Back-projection to a plane is exact only for points on that
  plane. A part of height $t$ seen at normalised radius $r$ from stand-off $h$ is
  displaced by about $t\,r$ on the table. The scenarios of this
  chapter have a flat part on the table, so this error does not appear in them. The option
  `--elevation-mm` of `vg-cli run` raises the part in tier B pose-reach and contour runs. On
  a real part this error is often the largest one.
- **Intrinsics are assumed exact.** No scenario perturbs focal length, principal point
  or distortion.
- **Grazing views.** The ray–plane intersection becomes ill-conditioned as the ray
  approaches the plane. The pose-reach scenarios start the camera within 12° of
  vertical.
- **Tier A has perfect correspondence and independent noise**; tier B has one isolated,
  high-contrast, flat part. See the two lists above.
- **Global shutter.** All pixels of a frame share one capture time.

## References

The pinhole model, the camera matrix and plane-induced geometry: Hartley and Zisserman
(2004). The distortion model: Brown (1971). Calibration of intrinsics from views of a
plane: Zhang (2000). Signed distance functions as used for the shapes are a standard
tool of computer graphics; no specific source is needed for the simple forms used here.
Full entries in [chapter 15](ch15-references.md).

## Exercises

1. The wrist camera is 0.30 m above the table. How many pixels does the 80 mm long arm
   of the bracket span? What is the smallest lateral displacement that moves an edge by
   0.1 px?
2. Compute the distorted pixel position of the normalised point $(0.2, 0.1)$ for the
   wrist camera, and its position without distortion. How many pixels apart are they?
3. A camera looks straight down from 0.30 m at a part that is 5 mm thick. The top edge
   of the part appears 60 mm (on the table) from the image centre. By how much is its
   position wrong if it is back-projected to the table plane?
4. Explain why the staged delay contains half the exposure time and not the whole.
5. The default edge softness is 0.24 mm on the part. Express it in pixels at 0.30 m and
   at 0.35 m stand-off. What would a real lens with a fixed blur in pixels do instead?
6. Run `vg-cli run g1_pose_reach_nominal --law pbvs --seed 9`. Is the part-pose RMS
   error similar to the run above? What does that tell you, and what does it not?
