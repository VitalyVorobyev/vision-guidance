# Uncertainty

## The idea

A measurement without a statement of how good it is invites misuse. "The edge is
0.4 mm to the left" means one thing if the measurement scatters by 0.02 mm and another
if it scatters by 1 mm. In the first case the controller should correct firmly; in the
second it should correct gently, slow down, or wait for a better image.

To make this usable, perception must report an *uncertainty* along with every value,
and the report must be **honest**: the stated spread must match the errors that
actually occur. This chapter shows

- how the spread of a derived quantity follows from the spread of its inputs;
- what this project's perception code actually reports, which is a much simplified
  version of that;
- how to test whether a reported uncertainty is honest;
- how a controller can use it, and what the measurements say about whether that helped.

The results are sobering, and they are reported as measured. The covariance of this
project is far too wide on clean images, it knows nothing of an unexpected calibration
error, and a control policy built on it brought no benefit.

## Variance, covariance and propagation

The **variance** $\sigma^{2}$ of a quantity is the mean squared deviation from its
mean; $\sigma$ is the *standard deviation*. For several quantities collected in a
vector $\mathbf{x}$, the **covariance matrix**

$$
\boldsymbol{\Sigma}_x = \operatorname{E}\bigl[(\mathbf{x}-\bar{\mathbf{x}})(\mathbf{x}-\bar{\mathbf{x}})^{\top}\bigr]
$$

holds the variances on its diagonal and, off the diagonal, the *covariances*, which
say whether two errors tend to occur together.

Suppose a result is computed from the inputs, $\mathbf{y} = f(\mathbf{x})$. For small
deviations the function is nearly linear,

$$
\mathbf{y} - \bar{\mathbf{y}} \approx \mathbf{J}\,(\mathbf{x} - \bar{\mathbf{x}}),
\qquad \mathbf{J} = \frac{\partial f}{\partial\mathbf{x}},
$$

and inserting this into the definition gives the **first-order propagation of
covariance**:

$$
\boldsymbol{\Sigma}_y = \mathbf{J}\,\boldsymbol{\Sigma}_x\,\mathbf{J}^{\top}. \tag{9.1}
$$

Everything in this chapter is an application of (9.1). It is exact for linear
functions and an approximation otherwise, good while the input errors are small
compared with the scale on which $f$ bends.

Three applications are needed.

**A pixel on the table.** Back-projection to the table (chapter 4) maps a pixel to a
point of the plane. For a camera looking straight down from height $h$ with focal
length $f$, the Jacobian is $h/f$ times the identity: a pixel error $\sigma_{px}$
becomes $\sigma_{px}\,h/f$ on the table, 0.67 mm per pixel at 0.35 m.

**An average.** The mean of $N$ independent measurements of equal variance has
$\mathbf{J} = (1/N, \dots, 1/N)$, and (9.1) gives $\sigma^{2}/N$. The lateral position
of an edge, measured at $N$ stations, is such a mean:

$$
\sigma_{\text{lat}}^{2} = \frac{(\sigma_{px}\,h/f)^{2}}{N}. \tag{9.2}
$$

**The direction of a fitted line.** A straight line fitted through $N$ points at
positions $s_i$ along the edge, each with lateral noise $\sigma$, has a slope with
variance $\sigma^{2}/\sum_i (s_i-\bar{s})^{2}$. For points spread evenly over a length
$L$, $\sum_i (s_i - \bar s)^{2} = N L^{2}/12$, so

$$
\sigma_\psi^{2} = \frac{12\,\sigma^{2}}{N\,L^{2}}. \tag{9.3}
$$

The direction of an edge is known better the longer the visible piece. A 60 mm piece
measured with 0.1 mm noise at 20 stations gives 0.0013 rad, or 0.07°.

**Calibration.** The same rule covers errors in calibration. If the camera position
relative to the flange is uncertain by $\sigma_p$ and its orientation by
$\sigma_\theta$, a point seen at distance $h$ is displaced by the position error plus
the rotation error times the lever arm, so

$$
\sigma_{\text{cal}}^{2} = \sigma_p^{2} + (h\,\sigma_\theta)^{2}. \tag{9.4}
$$

There is one essential difference between (9.2) and (9.4). Pixel noise is drawn anew
in every image, and averaging over stations and over frames reduces it. A calibration
error is **the same in every image**. It is a *bias*: it does not average out, the
loop cannot see it (chapter 2), and treating it as if it were noise misdescribes it.
This distinction is at the root of the results below.

## What this project propagates

The observation of the contour follower carries a `TaskCovariance2D`
(`crates/vg-core/src/types/observation.rs`): variances of the lateral position (mm²) and of the
direction (deg²), a covariance between the two, and the measurement and calibration
parts of each as separate standard deviations.

It is computed at the end of `track_local_edge` in
`crates/vg-perception/src/eye_in_hand.rs`. Shortened (`unc` holds the assumed
calibration's uncertainties, `s_bar_mm` is the distance along the edge from the evaluated
point to the middle of the visible piece):

```rust
let sigma_px = f64::from(tracked.summary.residual_rms).max(unc.pixel_noise_floor_px);
let n_eff = (used_pts.len() as f64).max(1.0);
let glare_inflate = 1.0 + 4.0 * saturated_station_frac;
let glare_bias_var_mm2 = (saturated_station_frac * 2.8 * mm_per_px).powi(2);

let meas_var_yaw_rad2 =
    ((sigma_px * mm_per_px) / (span_mm / 12.0_f64.sqrt())).powi(2) / n_eff * glare_inflate;
let meas_var_lat_mm2 = ((sigma_px * mm_per_px).powi(2) / n_eff) * glare_inflate
    + s_bar_mm * s_bar_mm * meas_var_yaw_rad2
    + glare_bias_var_mm2;

let cal_var_lat_mm2 = unc.eih_pos_sigma_mm.powi(2)
    + (standoff_mm * unc.eih_rot_sigma_deg.to_radians()).powi(2)
    + (unc.table_z_sigma_mm * tan_ray).powi(2)
    + intr_var_lat_mm2;
let var_lat_mm2 = meas_var_lat_mm2 + cal_var_lat_mm2;
let cov_lat_yaw = -s_bar_mm * meas_var_yaw_rad2 * (180.0 / PI);   // limited to |ρ| ≤ 0.95
```

Compared with a full application of (9.1), this is a **simplified model**, and the
simplifications should be read as such.

| Term | What the code uses | What it leaves out or changes |
|---|---|---|
| Pixel noise | the tracker's residual RMS, at least 0.15 px | the residual measures roughness about the smoothed curve, not error of the curve |
| Pixel to table | one scalar `mm_per_px`, from displacing the middle point by one pixel in each direction | no Jacobian matrix; the same scale for all stations and both directions |
| Averaging | division by the number of used stations, as in (9.2) | stations are assumed independent; the smoother correlates them |
| Direction | (9.3), plus a curvature term $\max(\lvert\kappa\rvert \cdot 12\ \text{mm},\ 0.75°)^{2}$ | the curvature term is a fixed allowance for the bending of the edge |
| Glare | variance multiplied by $1 + 4 \times$ saturated fraction, plus a bias term of 2.8 px (3.5° in direction) $\times$ saturated fraction | set from observed errors, not derived |
| Hand-eye | equation (9.4) with 0.15 mm and 0.05° at the believed stand-off (350 mm here) | added as variance although it is a bias |
| Table height | 0.20 mm, times the slope of the viewing ray at the edge | near zero, because the tracked edge lies close to the optical axis |
| Intrinsics | focal length and principal point, if the calibration states their uncertainty | zero by default; distortion is not included |
| Lateral–yaw covariance | from the distance to the middle of the visible piece | measurement part only |

The last row deserves a remark. A line fitted to points has an uncertain position and
an uncertain direction, and these are independent only at the centroid of the points.
Evaluated a distance $a$ away, the lateral variance grows by $a^{2}\sigma_\psi^{2}$ and
a covariance of size $a\,\sigma_\psi^{2}$ appears. The code evaluates the edge at the
point nearest to the optical axis, so $a$ is the distance from there to the middle of the
tracked piece.

### What the numbers are

In `e4_eye_in_hand_contour_follow` (tier B, seed 401) the reported lateral standard
deviation is about **0.34 mm on every frame**. The calibration term (9.4) alone is

$$
\sqrt{0.15^{2} + (350 \times 0.05 \times \pi/180)^{2}} = \sqrt{0.0225 + 0.0933} = 0.340\ \text{mm},
$$

which leaves a few hundredths of a millimetre for the measurement term. On clean images the
reported uncertainty is in effect a constant chosen in the calibration file. The direction
is reported with a standard deviation of 10–11°, almost all of it the curvature allowance.

## Is the covariance honest? NEES and coverage

A reported covariance can be tested wherever the true value is known, as it is in
simulation. Let $\mathbf{e}$ be the actual error of a measurement of dimension $n$ and
$\boldsymbol{\Sigma}$ its reported covariance. The **normalised estimation error
squared** (NEES) is

$$
\varepsilon = \mathbf{e}^{\top}\boldsymbol{\Sigma}^{-1}\mathbf{e}. \tag{9.5}
$$

If the errors are Gaussian with exactly the reported covariance, $\varepsilon$ follows
a chi-square distribution with $n$ degrees of freedom, whose mean is $n$. So the
average of $\varepsilon/n$ over many measurements should be close to 1. This chapter divides
by $n$; chapter 13 reports $\varepsilon$ itself, for which a 6-DoF pose should give 6:

| Mean of $\varepsilon/n$ | Interpretation |
|---|---|
| ≈ 1 | consistent |
| ≪ 1 | **conservative**: the stated uncertainty is too large |
| ≫ 1 | **overconfident**: the stated uncertainty is too small |

A second, more direct test is **coverage**: the fraction of measurements whose error
lies within the stated interval. For a Gaussian error, 95 % should lie within
$\pm 1.96\,\sigma$.

The two failures are not equally harmful. A conservative covariance wastes
performance: the controller is more careful than it needs to be. An overconfident one
is dangerous: gates accept outliers, and filters weight bad data heavily.

The evaluator computes both (`crates/vg-eval/src/image_runner.rs` and `metrics.rs`).
The truth is the simulation's exact shape at capture time. The NEES uses the full
$2 \times 2$ covariance and is divided by $n = 2$. Coverage is computed for the lateral
position, for the direction and for both together. Every camera frame counts once,
however many control steps use it.

## Showcase: testing the covariance

The values are part of the `ExperimentLog` summary (`nees_mean`,
`uncertainty_coverage_95_pct`). `vg-cli run` prints them on the line `uncertainty:`,
together with the NEES of a consistent covariance. A test runs the scenario with an exact
and with a wrong calibration:

```bash
cargo test --release -p vg-eval --test contour_covariance -- --nocapture
```

```text
E4 nominal: nees=0.031 lat_cov95=100.0% ct_rms=0.476mm
E4 calibrated mismatch: nees=0.181 cov95=100.0%
```

(Abridged. Tier B, seed 401, one run each. The test also runs the glare scenario discussed
below.)

![Scatter chart of the lateral measurement error of each of 90 camera frames against time. All points lie within plus or minus 0.07 mm of zero. A shaded band from minus 0.668 to plus 0.668 mm marks the reported 95 percent interval, about ten times wider than the scatter.](figures/sigma.svg)

*Figure 9.1 — Actual lateral measurement error per frame (dots) and the reported
±1.96σ interval (band). Tier B, scenario `e4_eye_in_hand_contour_follow`, seed 401,
one run, 90 frames, drawn with the simple two-level shading (`Shading::Flat`). With the
lit cell model the dots lie about 0.06 mm higher; the band is the same.*

**Clean image, exact calibration: conservative by a factor of five.** The measured errors
have an RMS of 0.067 mm and never exceed 0.092 mm; most of that is a constant offset of
+0.062 mm, which comes from the side wall and the shadow of the lit images. The reported
standard deviation is 0.341 mm. The NEES is 0.031 where 1 would be consistent, and the
coverage is 100 % where 95 % would be. The reason is the calibration term: the simulation's
calibration is exact in this scenario, so the 0.340 mm allowed for it describes an error
that is not present.

**With the calibration error the term is meant for: still conservative.** The second
line of output is a run in which the true hand-eye transform differs from the assumed
one by 0.25 mm and 0.15°. NEES 0.181, coverage 100 %. The covariance "covers" the
bias, in the sense that the error is within the band. But the error is the same in
every frame, which a variance cannot express, and nothing in the reported uncertainty
says that the robot now follows a shifted line.

**Under strong glare: honest only with an extra term.** In `e4_specular_glare` highlights
lie on the edge and shift it as a whole. Neither the residual RMS nor a larger noise
variance describes that, so the covariance has the separate bias term of the table above.
With it the NEES is 0.809 and the coverage 96.1 % (tier B, seed 505, one run). The term is an
allowance adjusted to one kind of glare, not a model of the shift.

**With an error larger than the calibration states: grossly overconfident.** The tier A
scenario `e0_calibration_mismatch` displaces the camera by 3 mm and 1.5°, against a stated
0.34 mm. The NEES is 197 and the coverage 0 % (seed 104, one run). Most of that comes from the
rotation. By calculation, the lateral error of 3.0 to 3.3 mm contributes
$\tfrac12 (3/0.34)^2 \approx 39$ to $\tfrac12 (3.3/0.34)^2 \approx 47$. The rest, 150 to
160, comes from the 1.5° error. The model states a standard deviation of only about 0.084° for
the direction (0.05° for the hand-eye rotation and 0.067° for the fitted line), and
$\tfrac12 (1.5/0.084)^2 \approx 160$.

So the reported covariance is a fixed allowance: generous when nothing is wrong, adjusted
for saturating glare, and blind to a calibration that is worse than it claims to be.

## Using uncertainty in control

### Gating by Mahalanobis distance

A *gate* decides whether a new measurement is plausible. The natural test measures the
surprise in units of the expected spread. For a difference $\mathbf{d}$ between the
new measurement and what was expected, with covariance $\mathbf{S}$, the squared
Mahalanobis distance

$$
d^{2} = \mathbf{d}^{\top}\mathbf{S}^{-1}\mathbf{d}
$$

follows a chi-square distribution if the model is right. A threshold is chosen from
its quantiles: for two degrees of freedom, 99 % of consistent measurements have
$d^{2} < 9.21$.

### Attenuation in place of rejection

A hard gate has a cliff: a measurement just outside is ignored completely. *Huber's*
loss (Huber 1964) gives a graded response. Errors up to a threshold $k$ count fully;
beyond it their influence stays constant. As a weight on the measurement:

$$
w(d) = \begin{cases} 1, & d \le k,\\[2pt] k/d, & d > k. \end{cases} \tag{9.6}
$$

A measurement twice as far out as the threshold receives half the weight.

### Gain from relative confidence

When a prior estimate with variance $\sigma_0^{2}$ is combined with a measurement of
variance $\sigma_m^{2}$, the optimal weight of the measurement is the scalar Kalman
gain

$$
K = \frac{\sigma_0^{2}}{\sigma_0^{2} + \sigma_m^{2}}. \tag{9.7}
$$

A noisy measurement ($\sigma_m \gg \sigma_0$) deserves a small correction.

### Where the project uses it

- The **delay filter** of chapter 8 takes its measurement noise from the *measurement* part
  of the covariance and gates each update by (8.5).
- The **object filter** of chapter 13 weights and gates each pose measurement by its reported
  $6 \times 6$ covariance.
- The **seam controller** holds when the reported position uncertainty exceeds
  `max_pos_sigma_mm` (5 mm). While it searches for the seam, such a measurement neither pulls the
  camera nor counts towards the lock.
- The planar contour law itself uses every usable observation at full gain and speed.

## What an experiment with a covariance-aware law taught

An earlier design let the covariance steer the contour law directly: a consistency gate
between consecutive measurements with the Huber weight (9.6), a lateral gain scaled by
(9.7), and a lower speed when the uncertainty rose. It was compared with the plain law and
with a simple rule that holds whenever the tracker's support or residual is poor, over 30
seeds of one scene with glare spots, noise and motion blur (tier B, lit cell model):

| Law | Cross-track RMS (mm) | Steps in `Hold` | Share of the path covered |
|---|---:|---:|---:|
| Plain | 0.203 | 0.4 % | 0.287 |
| Covariance-aware | 0.204 | 0.4 % | 0.279 |
| Simple quality rule | 0.158 | 70.4 % | 0.087 |

The covariance-aware law was better on 13 of 30 seeds ($p = 0.58$): no difference. Neither
variant is in the code any more. Three lessons remain.

- **A policy cannot use information the covariance does not contain.** The total variance was
  a constant, the measurement part tiny, and the glare was not reflected in it. Gain and
  speed hardly changed.
- **An error figure needs a progress figure beside it.** The simple rule has the smallest
  error because the robot stands still for most of the run.
- **Calibrate first, then control.** The question is worth asking again only when the
  covariance is honest on difficult images.

## In the Studio

- **Studio** workspace, an E4 scenario: the camera view has an overlay
  "2σ Uncertainty", a ring of twice the reported lateral standard deviation around the
  measured edge point. It keeps the same size from frame to frame, which is the
  finding above made visible.

## Limitations and failure modes

- **The covariance is a model with fixed allowances, not a full propagation.** The table
  above lists the simplifications.
- **Calibrated for one stress only.** NEES 0.031 on clean images (conservative); under
  strong saturating glare NEES 0.809 and coverage 96.1 %. Single runs, tier B.
- **A calibration error larger than stated makes it grossly overconfident** (NEES 197 above).
- **Bias is treated as variance.** Hand-eye uncertainty is added to the variance of
  every frame. It is constant over a run and cannot be averaged out or gated.
- **Consecutive frames are correlated.** The confidence bounds on coverage assume
  independent frames, so they are too narrow.
- **The part pose of chapter 5 reports variances only**, and no guidance law uses them. The
  laser observation of chapter 7 carries three position standard deviations from a
  similar simplified rule.
- **Real data needs an independent reference.** On photographs from two robot arms
  (chapter 12) the same kind of test failed in both directions: with uncorrelated
  calibration errors the predicted spread was far too wide on one arm and too narrow on the
  other.

## References

Propagation of covariance through geometric computations: Hartley and Zisserman
(2004). Filter consistency, NEES and chi-square gating: Bar-Shalom, Li and Kirubarajan
(2001). Robust estimation and the loss that bears his name: Huber (1964). The Kalman
gain: Kalman (1960). Full entries in [chapter 15](ch15-references.md). Project documents:
`docs/dev/adr/0006-perturbation-model-and-benchmark-metrics.md` and
`docs/dev/results/contour.md`.

## Exercises

1. Derive (9.1) from the linearisation, and use it to show that the mean of $N$
   independent values of variance $\sigma^{2}$ has variance $\sigma^{2}/N$.
2. Derive (9.3) for $N$ points evenly spaced over a length $L$ (use the continuous
   approximation $\sum (s_i-\bar s)^{2} \approx N L^{2}/12$). Evaluate it for
   $\sigma = 0.1$ mm, $N = 30$, $L = 80$ mm.
3. Compute the calibration term (9.4) for $\sigma_p = 0.15$ mm and
   $\sigma_\theta = 0.05°$ at stand-offs of 0.2, 0.35 and 0.5 m. Which contribution
   dominates at each?
4. A line is fitted with position variance $\sigma_c^{2}$ at the centroid and
   direction variance $\sigma_\psi^{2}$. Use (9.1) to obtain the lateral variance and
   the lateral–direction covariance at a point a distance $a$ along the line.
5. A scalar measurement has a true error of standard deviation 0.05 mm plus a constant
   bias of 0.2 mm, and a reported standard deviation of 0.34 mm. Compute the expected
   NEES and the 95 % coverage. Repeat for a bias of 0.6 mm.
6. The delay filter of chapter 8 rejects a two-dimensional innovation with $d^{2} > 36$.
   Using $P(d^{2} > c) = e^{-c/2}$ for two degrees of freedom, how often would a consistent
   measurement be rejected? What threshold gives 1 %?
7. With $\sigma_0 = 0.9$ mm, for which $\sigma_m$ does the gain (9.7) fall to 0.75?
   Compare with the measurement standard deviations quoted in this chapter.
8. Propose a normalisation that makes the three rows of the policy table comparable, and
   state what additional quantity must be logged for it.
