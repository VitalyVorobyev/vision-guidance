# Seams, corners and conveyors

**Question.** How is the seam point measured with a laser line, what happens at a corner, and how is a part followed on a belt?

**How each source was read.** *Text*: relevant sections of the full text. *Abstract*: abstract only. Equations marked *derived* are ours.

| Source | Read |
|---|---|
| LIT-069 [Steger 1998](https://doi.org/10.1109/34.659930) | Abstract |
| LIT-070 [Nilsen, Sikström 2025](https://doi.org/10.1007/s00170-025-15357-6) | Abstract |
| LIT-071 [Adar, Yildiz 2026](https://doi.org/10.1007/s00170-026-18154-x) | Abstract; numbers from a search excerpt |
| LIT-072 [Koch et al. 2011](https://doi.org/10.1109/AIM.2011.6026979) | Abstract |
| LIT-057 [Nobar et al. 2026](https://arxiv.org/abs/2611.19318) | Text, controller and experiments |

## Seam point from a laser line

**1. Centre of the stripe.** LIT-069 finds lines from the second derivative of the smoothed image, and removes the bias that appears when the two sides have different brightness. The basic step is a Taylor expansion (*derived*), with `g` and `H` the smoothed gradient and Hessian, and `n` the eigenvector of `H` with the largest absolute eigenvalue:

```text
offset = −(gᵀ n) / (nᵀ H n) ,     accept if both components of offset · n are within ½ px
```

For a bright line the eigenvalue must be strongly negative. This step alone does **not** contain the correction for uneven sides; that needs the full paper.

**2. Points in space.** Ray and laser plane intersect as on the [calibration page](handeye-tcp-laser-calibration.md#laser-plane).

**3. Feature.** In the laser plane, fit lines to the sheets and flanks with a robust cost. The seam point is where the chosen pair meets (*derived*), with unit normals `n_i`:

```text
[ n1ᵀ ; n2ᵀ ] x = [ c1 ; c2 ] ,     Σ_x ≈ N⁻¹ diag(σ1², σ2²) N⁻ᵀ ,   N = [ n1ᵀ ; n2ᵀ ]
```

`σ_i` is the sigma of line `i` **at the intersection**, including the error of its angle. For `n` points with noise `σ` at distances `t` from the intersection, `σ_i² = σ² ( 1/n + t̄² / Σ(t − t̄)² )`. The sigma of the offset at the centre of the points is too small: by a factor of 3 in a simulated case. The error also grows as `1/sin` of the angle between the lines. The deepest point of the profile is not a substitute: it is one noisy sample, and it is a wrong one if the groove has a gap or a step beside it.

**4. Check the shape.** Compare flank angles, width, depth and residual with the joint that the task declares. A profile that fits no declared joint gives *no seam point*. A nearby step that looks like a flank is otherwise a silent error.

**5. Follow.** The line runs ahead of the tip. Store seam points in the base frame with time and covariance, and steer to the stored curve nearest the tip. The look-ahead is the distance from tip to line ([ADR 0022](../../dev/adr/0022-tool-point.md)).

**What others reach.** LIT-070 reports a mean absolute offset of 0.14 mm for narrow butt joints, seen with a filtered camera and off-axis light instead of a laser line. LIT-071 reports 0.10 to 0.22 mm on a Cartesian machine with matte parts. Neither covers a shiny part on a jointed arm.

**Glare.** Use a narrow filter and a short exposure, vary the exposure from frame to frame if the surface changes, and reject stripe segments by width, saturation and contrast. A second reflection is a clean line in the wrong place, so only the shape check finds it.

## Corners

An edge tracker that fits one smooth curve to its window rounds a corner and reports no problem. All steps here are *derived*.

- **Detect.** Fit one line and two lines to the edge points in the window. Accept the corner if the gain in `χ²` is clearly larger than for a straight edge with the same noise, and both arms are long enough. The result is the corner, the angle `φ` and a covariance.
- **Slow down.** With curvature `κ` and turn limit `ω_max`, `v ≤ ω_max / |κ|`. A sharp corner has no finite `κ`, so the contour law alone cannot pass it with the tool kept tangential.
- **Pass.** Choose one of two ways, as the task states:

| Way | Error at the corner | Cost |
|---|---|---|
| Stop, turn, go | none from the path | time; dwell of the process |
| Arc with radius `r` | `r (1/cos(φ/2) − 1)`, for a turn by `φ` | speed `≤ ω_max r` |

For `φ` = 90° and a tolerance of 0.5 mm, `r` is 1.2 mm. At 1 rad/s this allows 1.2 mm/s, so for tight tolerances stopping is usually as good.

The corner must be seen early: its distance along the path has to exceed the stopping distance plus the path covered during the delay. This sets the minimum image window, or the maximum speed. LIT-072 uses prediction to compensate the delay of robot and sensor, and limits the tool speed by the permitted angular velocity, which is the same bound.

A tracker needs explicit states: *edge*, *corner ahead*, *turning*, *edge found again*, *lost*. After the turn the new edge must agree with the predicted direction before motion continues.

## Conveyor

With encoder count `c`, scale `s` in metres per count and belt direction `u` in the base frame (*derived*):

```text
T_part(t) = Trans( u · s · (c(t) − c(t0)) ) · T_part(t0) ,     v_ff = u · s · dc/dt
```

`c(t0)` is the count **at the exposure**, latched by hardware or interpolated between stamped counts.

**Calibrate `u` and `s`.** Put a target on the belt and measure its position at several counts over the whole working length. Fit `p_i = p_0 + (s u) c_i` by least squares: the length of the slope is `s`, its direction `u`. Residuals show a bent belt or slip.

**Budget** (*derived*), at belt speed `v` and distance `D` since the last image:

| Source | Error | Example |
|---|---|---|
| time offset `δt` | `v δt` | 100 mm/s, 1 ms: 0.1 mm |
| scale `δs/s` | `D δs/s` | 0.1 % over 500 mm: 0.5 mm |
| direction `δu` | `D δu` | 1 mrad over 500 mm: 0.5 mm |
| slip | not seen by the encoder | needs another image |

The last three grow with `D`. An image from the wrist near the part resets them, which is the reason to combine both: the encoder gives the motion, the camera removes what has accumulated. In the filter, the belt motion is a known input and slip a small process noise.

LIT-057, a preprint, follows a part at 28 to 42 mm/s on a real arm. Its PI baseline with a delay-compensating filter has a mean error of 1.1 to 1.4 mm, but uses a kinematic model that is wrong on purpose, by about 0.5 mm and 3°. With the true model the PI controller still has 1.0 mm. A learned correction on top of the wrong model reaches 0.3 to 0.7 mm. The delays of 70 to 150 ms are the range of the simulated training, not a measured result. The paper does not separate the part of the error that comes from delay.

## Comparison and choice

| Need | Options | Choice |
|---|---|---|
| Stripe centre | centre of mass, ridge offset, full Steger | ridge offset with a check of symmetry; full Steger if the bias is visible |
| Seam point | deepest point, split into lines, fitted joint model | **fitted model of the declared joint, with refusal** |
| Corner | smooth curve, one or two lines | **test of two lines against one; stop, turn, go first** |
| Belt | camera only, encoder only, both | **encoder as input, camera as correction** |

**Failure modes.** A tack weld or a gap in the seam; a corner at the edge of the image; a belt that stops or reverses; counts stamped on arrival instead of exposure; a part that lies loosely.

## Licences and gaps

- No code is taken from any source.
- Read the full text of LIT-069 before implementing its bias correction.
- **No peer-reviewed classical study from 2021 to 2026 of encoder and camera on a belt with measured accuracy was found.** The budget above needs its own test in simulation.
