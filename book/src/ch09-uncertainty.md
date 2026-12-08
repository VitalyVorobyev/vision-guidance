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
project is far too wide on clean images, too narrow under strong glare, and the control
policy built on it does not outperform a simple quality threshold.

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
(`crates/vg-core/src/types.rs`): variances of the lateral position (mm²) and of the
direction (deg²), a covariance between the two, and the two lateral contributions
separately as `measurement_sigma_lat_mm` and `calibration_sigma_lat_mm`.

It is computed at the end of `track_local_edge` in
`crates/vg-perception/src/eye_in_hand.rs` (`unc` is the `UncertaintyPriors` of the
assumed calibration):

```rust
let sigma_px = f64::from(tracked.summary.residual_rms).max(unc.pixel_noise_floor_px);
let n_eff = (used_pts.len() as f64).max(1.0);
let glare_inflate = 1.0 + 4.0 * saturated_station_frac;
let meas_var_lat_mm2 = (sigma_px * mm_per_px).powi(2) / n_eff * glare_inflate;
// ... direction term ...
let standoff_mm = m_to_mm(cam_in_table.translation.vector.z).abs();
let cal_var_lat_mm2 =
    unc.eih_pos_sigma_mm.powi(2) + (standoff_mm * unc.eih_rot_sigma_deg.to_radians()).powi(2);
let cal_var_yaw_deg2 = unc.eih_rot_sigma_deg.powi(2);
let var_lat_mm2 = meas_var_lat_mm2 + cal_var_lat_mm2;
let var_yaw_deg2 = meas_var_yaw_deg2 + cal_var_yaw_deg2;

let covariance = TaskCovariance2D {
    var_lat_mm2,
    var_yaw_deg2,
    cov_lat_yaw: 0.0,
    measurement_sigma_lat_mm: meas_var_lat_mm2.sqrt(),
    calibration_sigma_lat_mm: cal_var_lat_mm2.sqrt(),
    saturated_station_frac,
};
```

Compared with a full application of (9.1), this is a **simplified model**, and the
simplifications should be read as such.

| Term | What the code uses | What it leaves out or changes |
|---|---|---|
| Pixel noise | the tracker's residual RMS, at least 0.15 px | the residual measures roughness about the smoothed curve, not error of the curve |
| Pixel to table | one scalar `mm_per_px`, from displacing the middle point by one pixel in each direction | no Jacobian matrix; the same scale for all stations and both directions |
| Averaging | division by the number of used stations, as in (9.2) | stations are assumed independent; the smoother correlates them |
| Glare | variance multiplied by $1 + 4 \times$ saturated fraction | an empirical factor, not derived |
| Direction | $(\sigma/(L/\sqrt{12}))^{2}/\sqrt{N}$ plus a curvature term $\max(\lvert\kappa\rvert \cdot 12\ \text{mm},\ 0.75°)^{2}$ | (9.3) has $1/N$, the code $1/\sqrt{N}$; the curvature term is a fixed allowance for the bending of the edge |
| Hand-eye | equation (9.4) with 0.15 mm and 0.05° at the believed stand-off (350 mm here) | added as variance although it is a bias |
| Table height | not used | the prior `table_z_sigma_mm` (0.20 mm) exists in `UncertaintyPriors` and this function never reads it |
| Intrinsics, distortion | not used | — |
| Lateral–yaw covariance | **set to zero** | the two are correlated whenever the reference point is not at the middle of the visible piece |

The last row deserves a remark. A line fitted to points has an uncertain position and
an uncertain direction, and these are independent only at the centroid of the points.
Evaluated a distance $a$ away, the lateral variance grows by $a^{2}\sigma_\psi^{2}$ and
a covariance $a\,\sigma_\psi^{2}$ appears. The code evaluates the edge at the point
nearest to the optical axis and takes the middle of the tracked piece as
representative. `cov_lat_yaw` is a field that is carried and always zero.

### What the numbers are

In `e4_eye_in_hand_contour_follow` (tier B, seed 401) the logged lateral standard
deviation is **0.3407–0.3408 mm on every one of the 90 frames**. The calibration term
(9.4) alone is

$$
\sqrt{0.15^{2} + (350 \times 0.05 \times \pi/180)^{2}} = \sqrt{0.0225 + 0.0933} = 0.340\ \text{mm},
$$

which leaves about 0.02 mm for the measurement term. The reported uncertainty is, to
three digits, a constant chosen in the calibration file. It hardly responds to the
image. The direction is reported with a standard deviation of 10–11°, almost all of it
the curvature allowance.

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
average of $\varepsilon/n$ over many measurements should be close to 1:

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
The truth is the simulation's exact shape at capture time. The NEES uses the diagonal
covariance and is divided by $n = 2$:

```rust
nees_val = Some(
    0.5 * ((est_lat * est_lat) / cov.var_lat_mm2.max(1e-6)
        + (est_yaw_deg * est_yaw_deg) / cov.var_yaw_deg2.max(1e-6)),
);
```

The coverage (`uncertainty_coverage_95_pct`) is computed for the lateral component
only. Both are accumulated over control steps, so each camera frame is counted for as
many steps as it stays in use.

## Showcase: testing the covariance

The values are part of the `ExperimentLog` metrics (`mean_nees`,
`uncertainty_coverage_95_pct`); `vg-cli run` does not print them. The test suite does:

```bash
cargo test --release -p vg-eval --test contour_covariance -- --nocapture
```

```text
E4 nominal: nees=0.031 cov95=100.0% ct_rms=0.476mm
E4 calibrated mismatch: nees=0.181 cov95=100.0%
```

(Abridged: the test, called `uncertainty_control` in earlier editions, also prints the
frame count and the yaw and joint coverage.)

![Scatter chart of the lateral measurement error of each of 90 camera frames against time. All points lie within plus or minus 0.07 mm of zero. A shaded band from minus 0.668 to plus 0.668 mm marks the reported 95 percent interval, about ten times wider than the scatter.](figures/sigma.svg)

*Figure 9.1 — Actual lateral measurement error per frame (dots) and the reported
±1.96σ interval (band). Tier B, scenario `e4_eye_in_hand_contour_follow`, seed 401,
one run, 90 frames, measured under the flat shading model (before ADR 0012). Under
the lit model the dots move up by about 0.06 mm (text below); the band is unchanged.*

**Clean image, exact calibration: conservative by a factor of five.** The measured
errors have an RMS of 0.067 mm and never exceed 0.092 mm; most of that is a constant
offset of +0.062 mm, which the lit images introduce (under the flat model: RMS
0.041 mm, maximum 0.071 mm, no offset). The reported standard
deviation is 0.341 mm. The NEES is 0.031 where 1 would be consistent, and the coverage
is 100 % where 95 % would be. The reason is the calibration term: the simulation's
calibration is exact in this scenario, so the 0.340 mm allowed for it describes an
error that is not present.

**With the calibration error the term is meant for: still conservative.** The second
line of output is a run in which the true hand-eye transform differs from the assumed
one by 0.25 mm and 0.15°. Under the flat model the measurements then carried a constant bias of −0.22 mm,
inside the stated 0.34 mm; NEES 0.221. Under the lit model: NEES 0.181, coverage 100 %. The covariance "covers" the
bias, in the sense that the error is within the band. But the error is the same in
every frame, which a variance cannot express, and the tracking result was worse (0.585
mm RMS against 0.485 mm, flat model) without any change in the reported uncertainty.

**Under strong glare: overconfident (before the glare-bias term).** In the glare scene
of the former scenario `e4_active_glare_avoidance` (tier B, seed 505; the scene is now
the regression preset `e4_specular_glare`) specular highlights lie on the edge. Under the flat model, with the camera held perpendicular, the
measurement error had an RMS of 0.69 mm with a mean of about −0.6 mm, while the
reported standard deviation stayed at 0.342 mm: NEES 2.04, coverage 59 %. With the
viewpoint adaptation of chapter 10 switched on: error RMS 0.89 mm, NEES 4.25,
coverage 63.5 %. Under the lit model the adaptive run gives error RMS 0.63 mm with a
mean of −0.49 mm over its 76 frames, sigma 0.340–0.351 mm, NEES 1.79 and coverage
66.9 % (`nees_mean` and `uncertainty_coverage_95_pct` in the log written by
`vg-cli run e4_active_glare_avoidance --out log.json`); the fixed-view case was not
re-measured. The glare shifts the detected edge systematically; neither the
residual RMS nor the saturation factor captures a shift of the whole curve. (The
fixed-view figures come from logs of single runs made for this book with the scenario's
configuration; they are not printed by a repository command. The adaptive-viewpoint
figures are historical: that controller and the scenario were removed, and
`vg-cli run e4_active_glare_avoidance` now resolves to the fixed-view `e4_specular_glare`.)

**After the glare-bias term.** Since Phase 4b the tracker adds a systematic-bias
variance to the covariance whenever stations of the edge are saturated. On the fixed-view
`e4_specular_glare` (tier B, lit model, seed 505, one run, release) this gives NEES 0.804
and lateral 95 % coverage 94.7 %, with a cross-track RMS of 0.726 mm. The check is the
test `t1_glare_covariance_is_well_calibrated_without_overconfidence`
(`crates/vg-eval/tests/phase4b_control_and_uncertainty.rs`), which requires NEES ≤ 1.2
and coverage ≥ 80 %. The term is a calibrated allowance for one kind of stress, not a
model of the bias itself.

So the reported covariance, as first built, was not calibrated in either direction. It
was a fixed allowance that is generous when nothing is wrong and insufficient when the
image is actually bad. The glare-bias term repairs the second half for saturating glare;
the clean case is still conservative, and an error larger than the calibration prior is
still grossly overconfident (limitations below).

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

### The three policies this project tried (removed)

Until December 2026, `UncertaintyPolicy` in `crates/vg-control/src/uncertainty.rs`
offered three behaviours for the contour follower. After the multi-seed study below
showed no benefit, the two non-trivial policies, their gate and the scenario that
exercised them were removed; the contour follower now always behaves as `Nominal`. The
code is in the repository's git history. They are described here because the negative
result, and the reason for it, is the useful part.

| Policy | Rule |
|---|---|
| `Nominal` | use every usable observation at full gain and speed |
| `HeuristicConfidenceGate` | `Hold` if the tracker's support is below 0.72 or its residual above 1.8 px; otherwise as `Nominal` |
| `CovarianceAware` | gate, attenuate, and scale gain and speed from the covariance, as below |

The covariance-aware policy (`MeasurementConsistencyGate::evaluate`, renamed from `InnovationGate` in M1 / `H11`) did four things.

1. **Uncertainty limit.** If $\sqrt{\texttt{var\_lat}}$ exceeds `max_sigma_lat_mm`
   (3.5 mm), hold.
2. **Gate on the change between frames.** With $\Delta_{\text{lat}}$ (mm) and
   $\Delta_\psi$ (degrees) the change from the last accepted observation, and
   $\Delta t$ the time between them,

   $$
   d^{2} = \frac{\Delta_{\text{lat}}^{2}}{\sigma_{\text{lat}}^{2} + a_{\text{lat}}^{2}}
         + \frac{\Delta_\psi^{2}}{\sigma_\psi^{2} + a_\psi^{2}},
   \qquad a_{\text{lat}} = 30\,\Delta t + 0.5\ \text{mm},\quad a_\psi = 25\,\Delta t + 1°.
   $$

   The allowances $a$ stand for the motion expected between frames. If $d^{2}$ exceeds
   the gate (11.34), the correction is scaled by the Huber weight (9.6) with
   $k = \sqrt{11.34}$, limited to the range 0.2–1:

   ```rust
   huber_scale = (mahalanobis_gate_sq / dm_sq).sqrt().clamp(0.20, 1.0);
   ```

   After two consecutive outliers the new level is accepted as real.
3. **Gain.** The lateral gain is multiplied by (9.7), with $\sigma_0$ =
   `prior_sigma_lat_mm` and $\sigma_m$ the *measurement* part of the lateral standard
   deviation enlarged by $1 + 3 \times$ saturated fraction, limited to 0.75–1.
4. **Speed.** The term $u$ of equation (7.6) is `uncertainty_slowdown_per_mm` (1.2 per
   mm) times the same enlarged $\sigma_m$, low-pass filtered.

Some remarks on what this is and is not.

- The gate compares **consecutive measurements**. It is not the innovation of a
  filter, which would compare a measurement with a model prediction (chapter 8,
  equation (8.5)). The camera's travel along a curved edge changes the measured
  direction legitimately; the fixed allowances stand in for a prediction.
- The threshold 11.34 is labelled in the source as chi-square with 2 degrees of
  freedom. It is the 99 % point for **3** degrees of freedom; for the 2 that are
  tested it corresponds to about 99.7 %.
- The gate uses the *total* variance, which is dominated by the constant calibration
  term. Gain and speed use the *measurement* part, which is a few hundredths of a
  millimetre on clean images. With a prior of 0.9–1.5 mm, equation (9.7) then gives a
  gain factor very close to 1, and the speed reduction is a few per cent. On most
  frames the policy changes little.
- Note: in M1 (`H11`, `H13`, `T9`), `EdgeStateEstimator` passed real `support` and `residual_rms_px` through, `reject_glare_stations` was enabled identically for `Nominal`, and the 30-seed study `vg-cli study uncertainty-ablation --seeds 30` (since removed) confirmed that `CovarianceAware` (`0.204 mm`) does not beat `Nominal` (`0.203 mm`, wins `13/30`, `p=0.5847`) while `HeuristicConfidenceGate` (`0.158 mm`) holds `70.4%` of steps (`progress 0.087` vs `0.287`).

## Showcase (historical): did the policies help?

This section records the experiment that led to the removal. The scenario
`e4_uncertainty_ablation`, the study `uncertainty-ablation` and the Studio compare preset
no longer exist, so the commands below do not run on the current tree; the outputs are
those printed before the removal.

The scenario followed the static kidney outline with two glare spots on the path, 8.5
grey levels of image noise and motion blur.

```bash
vg-cli run e4_uncertainty_ablation    # removed
```

```text
scenario=e4_uncertainty_ablation fidelity=SyntheticImage seed=406 steps=450 sim=4.49s wall=2972.43ms success=true
  cross_track: rms=0.1921mm p95=0.3370mm max=0.4439mm | yaw: rms=2.6179deg max=4.4390deg | standoff_rms=0.0014mm
  coverage=99.6% lost_steps=2 mean_lat=39.9ms min_manip=0.07283 sat=57.8% final_pos=0.0440mm
```

That is the covariance-aware policy, the scenario's default. `vg-cli` had no switch for
the policy; the three-way comparison was a test and a Studio compare preset:

```text
Glare ablation: Nominal ct=0.188/0.434mm jerk=473.7 cov=99.6% | Heur ct=0.134/0.230mm jerk=459.7 cov=99.6% | CovAware ct=0.192/0.444mm jerk=470.0 cov=99.6%
```

| Policy | Cross-track RMS (mm) | Maximum (mm) | Jerk (rad/s³) | Steps in `Hold` (flat model) | Progress at end (flat model) |
|---|---:|---:|---:|---:|---:|
| Nominal | 0.188 | 0.434 | 473.7 | 0 | 0.284 |
| Heuristic gate | 0.134 | 0.230 | 459.7 | 300 of 450 | 0.096 |
| Covariance-aware | 0.192 | 0.444 | 470.0 | 0 | 0.273 |

(Tier B, lit cell model, seed 406, one run each. "Progress" is `final_progress_frac`, the
normalised progress along the task path at the last step. The hold counts and progress
values are from logs made for this book under the earlier flat shading model and were
not re-measured; under the lit model the covariance-aware run, the scenario's default,
ends at 0.278. Under the flat model the three cross-track figures were 0.267, 0.131 and
0.252 mm.)

Read plainly:

- **The covariance-aware policy does not beat the heuristic gate.** 0.192 mm against
  0.134 mm.
- **Against no policy at all it gains nothing.** On this seed it is 0.004 mm *worse*
  than nominal (under the flat model it was 0.015 mm better). A ten-seed study
  (`cargo test --release -p vg-studies --test seed_studies -- --ignored --nocapture`, seeds
  `406 + 7919·k`) finds covariance-aware better on 5 of 10 seeds under the flat model
  (mean margin −0.010 mm) and 6 of 10 under the lit model (mean +0.003 mm): chance level.
  **No benefit is demonstrated**, and the test no longer asserts one.
- **The heuristic gate's figure is not a like-for-like win either.** Under the flat
  model it held on 300 of 450 steps and covered one third of the distance (on four more
  seeds, 407–410, its progress was likewise 0.093–0.098 against 0.27–0.28). A robot
  that stands still for two thirds of the run accumulates little error. Its advantage
  in RMS is bought with throughput, and the comparison does not normalise for it.
- **The comparison had a confound.** The runner switched the tracker's glare-station
  rejection (chapter 6) off for the `Nominal` policy and on for the other two, so the
  "nominal" row differed from the others in perception as well. M1 (`H13`) removed the
  confound; the un-confounded 30-seed study then found covariance-aware better on 13 of
  30 seeds (`p = 0.58`, mean margin −0.001 mm) and the heuristic gate holding 70 % of
  the steps. On that evidence both policies were removed (2026-12-08).

Why the elaborate policy achieved so little follows from the previous sections. Its
inputs barely varied: the total variance is a constant, the measurement part is tiny,
and under glare, where it should react, the covariance does not reflect the actual
error. A policy cannot extract information that the covariance does not contain. The
heuristic gate used `support` and `residual_rms_px` directly, and these do respond to
a damaged image; it responded by stopping. The question whether a controller gains from
the covariance is worth asking again only once the covariance is calibrated on stressed
scenes (open problems `T1` and `Q2`).

### In the Studio

- **Studio** workspace, an E4 scenario: the camera view has an overlay
  "2σ Uncertainty", a ring of twice the reported lateral standard deviation around the
  measured edge point. It keeps the same size from frame to frame, which is the
  finding above made visible.

## Limitations and failure modes

- **The covariance is a model with fixed allowances, not a propagation.** The table
  above lists the simplifications; the lateral–yaw covariance is zero by
  construction.
- **Calibrated for one stress only.** NEES 0.031 on clean images (conservative); under
  strong saturating glare NEES 0.804 and coverage 94.7 % since the glare-bias term
  (before it: 1.8 and 67 %, 2–4 under the earlier flat model). All single runs, tier B.
- **A calibration error larger than its prior makes it grossly overconfident.** In the
  tier A scenario `e0_calibration_mismatch` (3 mm and 1.5° hand-eye error against a
  prior of 0.34 mm) the logged summary gives a mean NEES of 102 and a coverage of 0 %
  (seed 104, one run; `nees_mean` in the log written with `--out`).
- **Bias is treated as variance.** Hand-eye uncertainty is added to the variance of
  every frame. It is constant over a run and cannot be averaged out or gated.
- **NEES and coverage are counted per control step**, which repeats each frame; the
  coverage is lateral only. Neither is a rigorous consistency test with confidence
  bounds.
- **No controller uses the covariance.** The covariance-aware policy showed no benefit
  at 30 seeds and was removed with its gate; no control decision in the repository now
  depends on the reported uncertainty, apart from the `max_pos_sigma_mm` observability
  hold of the laser controller (`H25`).
- **Uncertainty exists only for the planar edge observation.** The part pose of
  chapter 5 carries no covariance. The laser observation of chapter 7 carries three
  position standard deviations from a similar simplified rule; the only use in control is
  the observability hold mentioned above.
- **Truth is available only in simulation.** None of these tests can be run on real
  data without an independent reference measurement.

## References

Propagation of covariance through geometric computations: Hartley and Zisserman
(2004). Filter consistency, NEES and chi-square gating: Bar-Shalom, Li and Kirubarajan
(2001). Robust estimation and the loss that bears his name: Huber (1964). The Kalman
gain: Kalman (1960). Active view planning and image-quality-driven inspection
trajectory generation (Zeng et al. 2020; *Int. J. Adv. Manuf. Technol.* 2024) are
natural extensions once task covariance is calibrated. Full entries in
[chapter 14](ch14-references.md). Project documents:
`docs/dev/adr/0006-perturbation-model-and-benchmark-metrics.md` and the "Known
limitations" section of `docs/dev/status.md`.

## Exercises

1. Derive (9.1) from the linearisation, and use it to show that the mean of $N$
   independent values of variance $\sigma^{2}$ has variance $\sigma^{2}/N$.
2. Derive (9.3) for $N$ points evenly spaced over a length $L$ (use the continuous
   approximation $\sum (s_i-\bar s)^{2} \approx N L^{2}/12$). Evaluate it for
   $\sigma = 0.1$ mm, $N = 30$, $L = 80$ mm, and compare with the value the code's
   formula gives with $1/\sqrt{N}$.
3. Compute the calibration term (9.4) for $\sigma_p = 0.15$ mm and
   $\sigma_\theta = 0.05°$ at stand-offs of 0.2, 0.35 and 0.5 m. Which contribution
   dominates at each?
4. A line is fitted with position variance $\sigma_c^{2}$ at the centroid and
   direction variance $\sigma_\psi^{2}$. Use (9.1) to obtain the lateral variance and
   the lateral–direction covariance at a point a distance $a$ along the line.
5. A scalar measurement has a true error of standard deviation 0.05 mm plus a constant
   bias of 0.2 mm, and a reported standard deviation of 0.34 mm. Compute the expected
   NEES and the 95 % coverage. Repeat for a bias of 0.6 mm.
6. The gate threshold is 11.34. Using a chi-square table, give the probability that a
   consistent two-dimensional measurement is attenuated. What threshold gives 1 %?
7. With $\sigma_0 = 0.9$ mm, for which $\sigma_m$ does (9.7) reach the lower limit
   0.75 of the gain factor? Compare with the measurement standard deviations quoted in
   this chapter.
8. Propose a normalisation that makes the three rows of the ablation table
   comparable, and state what additional quantity must be logged for it.
