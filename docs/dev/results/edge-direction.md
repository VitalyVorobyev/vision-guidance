# The direction of the measured edge

The wrist camera measures the point and the direction of the edge in each image. On curved edges the direction is wrong by several degrees. This page holds the cause, and the criteria for the correction, written before its first run. No result of a correction is on this page yet.

## The cause, from existing logs

Measured on the logs of the reference runs in [`tool-tip.md`](tool-tip.md). The logs keep the prior, the tracked curve and the points found in each image, so no new run was needed.

Three things act together:

1. **The tracked curve keeps the shape of the prior.** The tracker gives the prior plus a smoothed offset. The smoothing acts on the offset, so corners in the prior stay in the result.
2. **The direction is that of one piece of this curve.** Pieces are about 2.7 mm long, and the direction jumps where two of them meet.
3. **Where the curve bulges towards the camera point, its nearest point is a corner of the polyline.** Rounding then decides which of the two pieces gives the direction.

**The largest error, 37.5 deg**, is image 43 of `e6_prior_guided_acquisition_moved` at its own seed. The prior from the overhead camera is up to 3.9 mm off near the end of an arc. The points found in the image are within 0.08 mm of the true edge, but the tracked curve is off by up to 0.8 mm. The nearest point is a corner between two pieces that are 10 and 40 deg off. With a tool on the camera axis the same image gave 7.5 deg: the camera was 0.0001 mm away, and the other piece was taken. Images 66 (seed 9001) and 67 (seed 9003) show the same: one piece is 10 to 12 deg off, the other −15 deg.

The same images, with three ways to take the direction. The error is against the true edge nearest to the image centre, over 70 images per run. The window is 5.4 mm to each side; no other window was tried on whole runs.

| Run | Direction from | RMS (deg) | 95 % (deg) | Largest (deg) |
|---|---|---:|---:|---:|
| `e6_…_moved`, own seed | one piece, as today | 5.37 | 10.36 | 22.70 |
| | chord of the tracked curve | 1.24 | 2.63 | 4.47 |
| | fit to the points found | 0.63 | 1.12 | 2.43 |
| `e6_…_moved`, 9001 | one piece / chord / fit | 4.26 / 0.80 / 0.67 | 8.28 / 1.85 / 1.25 | 15.42 / 2.93 / 2.21 |
| `e6_…_moved`, 9003 | one piece / chord / fit | 3.59 / 0.89 / 0.68 | 6.17 / 2.21 / 1.17 | 14.67 / 3.31 / 2.37 |
| `e6_…_scaled`, own seed | one piece / chord / fit | 2.24 / 0.53 / 0.53 | 4.20 / 1.05 / 0.83 | 6.44 / 2.01 / 1.31 |

"One piece" is recomputed from the overlay and takes the other piece in some images, so it differs from the logged error (RMS 7.58 deg and largest 37.5 deg at the own seed).

So a wider chord of the tracked curve, the correction planned first, removes most of the error but keeps a part of the prior. **The correction takes the direction from the points found in the image**: a parabola through the points within the window, and its slope at the reported point. The prior says where to search and nothing about the result.

## Criteria, fixed before the first run

Written on 2026-12-24, and completed on the same day after a review: the rules for too few and for false points, the limit for the influence of the prior, and a window from what the controller knows. Nothing had been run in between. A result outside a limit is a finding. No limit, gain or window is changed afterwards.

**Known before they were written:** the tables above, the split below, and the results of the presets with today's program. With the window of 5.4 mm, the fit on the four E6 runs was off by at most 0.99 deg in 95 % of the images on straight sides, 0.83 deg on arcs and 2.13 deg near the ends of arcs. The limit of 0.5 deg is older than these numbers, and at this window it would be missed.

### 1. What is right

The truth is the tangent of the true outline (`nearest_boundary_and_tangent_mm`), at the point of the true outline nearest to the edge point that the tracker reports, with the true poses at the time of exposure. The runner already scores the direction like this. The controller uses the same point.

- **Straight, convex and concave edges:** the tangent of the line or arc.
- **Near a change of curvature** (the end of an arc): the tangent is still defined, but a window that reaches over the change mixes the two sides. "Near" means closer than the window, measured along the outline.
- **At a sharp corner** the true direction jumps and no single value is right. Judged is only how far from the corner the error is above the limit.

### 2. Limits

**Single images (bench).** The camera stands 350 mm above the edge, at steps of 1 mm along the outline of three parts: the kidney (convex 16 and 61 mm, concave 29 mm), the E6 plate (28 mm and straight) and the L-bracket (fillets of 4 mm and a sharp inside corner). The camera is turned against the edge by 0, ±2 and ±5 deg. Six image seeds each. Two priors: the true outline, and a rough one whose points are moved sideways at random by up to 1 mm, with one of them 4 mm off.

| Quantity | Limit |
|---|---|
| Error away from changes of curvature; straight, convex and concave each for itself, and each prior for itself | 95 % of the images within **0.5 deg**, none above 1.5 deg |
| Distance from a change or corner at which the error is above 0.5 deg in more than 5 % of the images | at most the window plus one piece (2.7 mm) |
| Largest error near the end of an arc of 16 mm or more | at most the error of the fit without noise at that window (table below) plus 1 deg |

**Influence of the prior.** This is the fault itself. The same image is measured with the true and with the rough prior. Away from changes of curvature the two directions differ by at most **0.2 deg** in 95 % of the images, and never by more than 0.5 deg.

**Too few points.** A direction is given only if, in the window,

- there are at least four points,
- the reported point lies between two of them, and
- these two are not further apart than the window is long to one side (`w`).

Otherwise the image counts as not measured: status `Lost` and no observation, as today when the tracker finds too few points. The robot then goes on with the last measurement until that is too old, and holds. Neither the prior nor the tracked curve replaces the points.

| Bench case, on a straight side and on the arcs | Limit |
|---|---|
| Three missing points: one side of the reported point is empty (image border, cover) | every image refused |
| A gap around the reported point of one missing point | a direction in at least 95 % of the images, within the limits of the first table |
| A gap of five missing points | every image refused |
| A gap of two or three missing points | refused, or within 1.5 deg |

**False points.** The edge is moved outwards by 1, 1.5 and 2 mm over a length of two or three points, beside or at the reported point. The true edge is not visible there, which is the hard case. The fit first takes all points. If one is further from the parabola than four times the noise, it looks for the parabola through three of the points that has the most points within this distance, and fits these again; they have to be at least four and more than half. If there is no such group, as at a sharp corner, all points stay in the fit.

| Case, reported point on the true edge | Limit |
|---|---|
| Two false points | 95 % of the images within 1 deg or refused |
| Three false points | 95 % within 2 deg or refused |

A window holds five to seven points, so three false ones are close to what any fit can stand. Both cases are measured with and without the search for false points. If the search does not help, it is left out.

**Runs.** All images with an edge, near and away together, at the own seed and the final seeds:

| Quantity | Limit |
|---|---|
| Largest error in the two E6 presets | **4 deg** (3 deg from the end of a 28 mm arc, plus 1 deg) |
| Image 43 of `e6_prior_guided_acquisition_moved`, own seed | 4 deg, on the logged image and in the new run |
| RMS error of the direction, each preset with a tracked edge | below today's value |

Every image above 4 deg in any preset is listed with its cause. A median or an RMS alone never closes this point.

**Stated uncertainty of the direction.** One degree of freedom: error divided by the stated sigma. The denominator is the number of images with a direction.

| Where | Limit |
|---|---|
| Bench, away from changes: mean of the squares (NEES) | 0.5 to 1.5 |
| Bench, away from changes: share within 2 sigma | 90 % to 99.5 % |
| Bench, near changes: share within 2 sigma | at least 90 % |
| Runs, each preset: share within 2 sigma | at least 90 % |
| Runs, each preset: RMS of sigma divided by RMS of the error | at most 3 |

Today's sigma fails in both directions. On the arc of 16 mm its formula gives 43 deg against an error of 1.0 to 3.1 deg RMS. In E6, images with a stated 0.75 to 2 deg are off by up to 8.7 deg. What the correction does to these numbers is reported before the formula of sigma is changed.

### 3. Better, or only different

The correction moves the motion of every preset with a tracked edge. Each is run with the program before and after, with the same seeds: its own and 1 to 5 for development, its own and **9101, 9102, 9103** once at the end. The final seeds are not run before the code is finished. The differences are taken seed by seed, always against the true edge.

- **Better:** the yaw RMS falls by more than twice the standard error of the differences, and nothing in the next line gets worse.
- **Worse:** yaw RMS, tilt RMS, cross-track RMS or largest cross-track rises, or progress falls, by more than twice that standard error and by more than 0.05 deg, 0.02 mm or 0.005 of the path. Also worse: a new stop or hold, a stop at another time (more than one image), more images without an edge, or a gate that changes to fail.
- **Only different:** everything else. It is not called an improvement.

Today's values at the own seed, for the presets with a tracked edge. The gates stay as they are:

| Preset | Yaw RMS / limit (deg) | Cross-track RMS / limit (mm) | Direction error, RMS / largest (deg) |
|---|---:|---:|---:|
| `e3_dynamic_constant_velocity` | 0.86 / 3.0 | 0.121 / 1.2 | 1.03 / 1.8 |
| `e3_dynamic_sinusoidal` | 2.81 / 3.2 | 0.359 / 1.5 | 1.14 / 2.3 |
| `e3_false_proposal_rejection` | 2.36 / 3.5 | 0.364 / 1.0 | 1.11 / 1.9 |
| `e3_multirate_occlusion_recovery` | 3.54 / 6.0 | 5.426 / 7.5 | 1.08 / 2.3 |
| `e4_eye_in_hand_contour_follow` | 3.04 / 3.5 | 0.476 / 1.0 | 1.65 / 2.4 |
| `e4_harsh_photometric` | 2.95 / 3.5 | 0.474 / 1.0 | 1.57 / 2.9 |
| `e4_occlusion_hold_stop` (limits before the event) | 2.28 / 3.5 | 0.214 / 1.0 | 1.48 / 2.3 |
| `e4_photometric_cross_polarized` | 2.90 / 4.0 | 0.483 / 0.55 | 1.54 / 2.3 |
| `e4_servo_lag_burst_loss` | 2.51 / 3.5 | 0.603 / 1.0 | 1.32 / 2.4 |
| `e4_specular_glare` | 2.21 / 10.0 | 0.726 / 0.9 | 1.93 / 9.3 |
| `e6_prior_guided_acquisition_moved` | 3.68 / 4.0 | 0.180 / 0.55 | 7.58 / 37.5 |
| `e6_prior_guided_acquisition_scaled` | 3.58 / 4.0 | 0.196 / 0.60 | 2.11 / 6.0 |

**May change sides:**

- `e6_prior_guided_acquisition_moved` fails today at the seeds 1 and 2 (4.47 and 4.44 deg) and may pass there.
- `e3_dynamic_sinusoidal`, `e4_eye_in_hand_contour_follow`, `e4_harsh_photometric` and both E6 presets are within 0.6 deg of their yaw limit, and `e4_photometric_cross_polarized` is within 0.07 mm of its cross-track limit. They may fail. Much of their yaw error is probably the lag of the control on a curve, so a better direction need not lower it.
- The E3 presets filter the direction with its sigma. A smaller sigma can make the filter refuse images, and so cause a hold.
- `e4_occlusion_hold_stop` has to stop as today. `e4_photometric_metallic_glare` finds no edge today and has to stay so.

Also measured before and after: the stereo rigs, the search for a lost edge, the recorded images and the real-robot study, which use the same tracker. All other presets must keep their log hashes.

### 4. The window

The window follows, in each image, from what the controller has: the points found in this image. The true outline, the settings of the simulator and the prior are not used.

1. **Spacing `h`:** the mean distance between neighbouring points on the plane (2.7 mm at 350 mm height).
2. **Noise `n`:** a parabola through each five neighbouring points, and the RMS of what remains, for two degrees of freedom. `n` is the median over the image, so corners and false points do not count. It is at least 0.03 px.
3. **Radius `R`:** from the parabola through the points within `2 h` of the reported point.
4. **Window:** the slope of the fit has a standard deviation of `n · sqrt(3 h / (2 w³))`. Twice this value may be 0.5 deg, so `w = (1.5 h · (2 · 57.3 · n / 0.5)²)^(1/3)`, to each side.
5. **Bounds:** at least `2 h`, at most `R / 2`, and at most 8 mm. If `R / 2` is below `2 h`, the window is `2 h`.

The upper bound of 8 mm is a design value: beyond it the reach near corners grows further. If the noise asks for more, the limit of 0.5 deg is missed, and that is reported.

The smallest window that the noise allows is taken, because the zone near corners grows with it:

| Noise `n` (px) | 0.03 | 0.05 | 0.07 | 0.085 |
|---|---:|---:|---:|---:|
| Window by the rule (mm at 350 mm height) | 4.4, so 5.4 | 6.2 | 7.8 | 8.9, so 8 |

The error of the fit without noise, by calculation:

| Change of curvature | 5.4 mm: largest / above 0.5 deg up to | 6.8 mm | 8.1 mm |
|---|---:|---:|---:|
| Straight to an arc of 16 mm | 4.3 deg / 3.4 mm | 5.3 / 4.4 | 5.3 / 5.0 |
| Straight to an arc of 28 mm | 2.5 / 2.8 | 3.0 / 3.7 | 3.0 / 3.8 |
| Straight to an arc of 34 mm | 2.0 / 2.5 | 2.5 / 3.4 | 2.5 / 3.5 |
| Convex 16 mm to concave 29 mm | 6.7 / 3.8 | 8.2 / 4.9 | 8.2 / 5.5 |
| 90 deg with a fillet of 4 mm | 17.7 / 4.4 | 21.6 / 5.6 | 21.6 / 6.2 |
| 90 deg, sharp | 59.5 / 5.2 | 58.4 / 6.6 | 57.7 / 7.6 |

So 0.5 deg cannot hold at the ends of arcs with any of these windows. This is a named limit of the method, with its reach in mm in the table. A second model for the ends of arcs is not part of this correction.

**A known limit of the rule:** it takes the noise of neighbouring points as independent. The place error within a pixel is not, and rule 2 sees only a part of it: along an edge that is almost parallel to the pixel rows it changes slowly and looks like a turn of the edge. This is a separate fault with its own correction. The bench turns the camera to show it. If it makes the direction miss 0.5 deg, that is the result here.

## Order of the work

Each step is its own commit and is measured alone:

1. Direction and normal from the fit.
2. The place of the edge and the curvature from the same fit, both at the point nearest to the camera point. Today the curvature is taken at the middle vertex.
3. After a report of what steps 1 and 2 did to it: the stated sigma.
