# The direction of the measured edge

The wrist camera measures the point and the direction of the edge in each image. On curved edges the direction is wrong by several degrees. This page holds the cause, the criteria for the correction, written before its first run, and the first results on single images. **State on 2026-12-24:** the correction removes most of the influence of the prior, but misses the limit of 0.5 deg on straight sides and on the arc of 61 mm. There the simulated image is the limit, not the tracker ([below](#is-the-tracker-or-the-image-the-limit)). No preset has been run with the correction, and it is not merged.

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

1. **Spacing `h`:** the median distance between neighbouring points on the plane (2.7 mm at 350 mm height).
2. **Noise `n`:** a parabola through each five neighbouring points, and the RMS of what remains, for two degrees of freedom. `n` is the median over the image divided by 0.83 (the median of this quantity for normal noise with a standard deviation of 1), so corners and false points hardly count. It is at least 0.03 px. With fewer than five points in the image the window is its upper bound.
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

## Results on single images (2026-12-24)

Step 1 only: the direction. 49,935 images of the bench, each with both priors, with the program before and after. "Away" is more than 8.7 mm from a change of curvature. No limit was changed.

### Two changes after the first look

A first run of the bench was made before these numbers. It led to two changes:

- **The bench:** the edge always lay at the middle of a pixel, so the error within a pixel had the same sign in every image. It now lies anywhere within a pixel. Both programs were measured again.
- **The search for false points:** it looked only at the points of the window, often five, and with two false ones among them no group of four is left. It now looks at the points within 8 mm, before the radius and the window are taken. This is a change of the rule in section 2. If the points that agree would not surround the reported point, all points stay.

### Away from changes of curvature

Error of the direction (deg), 95 % / largest:

| Edge | Prior | Before | After | Limit 0.5 / 1.5 |
|---|---|---:|---:|---|
| Convex, 16 mm | true | 4.50 / 4.83 | 0.21 / 0.32 | met |
| | rough | 37.62 / 51.81 | 0.18 / 0.43 | met |
| Concave, 29 mm | true | 2.64 / 3.20 | 0.44 / 0.85 | met |
| | rough | 33.89 / 45.56 | 0.59 / 0.96 | **missed** |
| Convex, 28 mm (plate) | true | 2.74 / 3.32 | 0.77 / 1.03 | **missed** |
| | rough | 36.65 / 45.75 | 0.75 / 1.34 | **missed** |
| Convex, 61 mm | true | 1.69 / 2.37 | 0.97 / 1.41 | **missed** |
| | rough | 35.41 / 50.49 | 0.92 / 2.34 | **missed** |
| Straight (plate) | true | 1.11 / 1.62 | 0.97 / 1.56 | **missed** |
| | rough | 35.30 / 45.55 | 1.03 / 1.65 | **missed** |
| Straight (bracket) | true | 1.13 / 1.62 | 1.08 / 1.57 | **missed** |
| | rough | 34.71 / 49.71 | 1.03 / 1.65 | **missed** |

### Influence of the prior

Difference between the directions with the true and the rough prior (deg), 95 % / largest; limit 0.2 / 0.5:

| Part | Before | After | |
|---|---:|---:|---|
| Kidney | 35.48 / 50.49 | 0.51 / 1.77 | **missed** |
| Plate | 36.13 / 46.35 | 0.50 / 1.18 | **missed** |
| Bracket | 34.82 / 49.53 | 0.19 / 0.67 | 95 % met, largest **missed** |

What remains is not the shape of the prior. Another prior puts the search lines at other places of the edge, and there the error within a pixel is another one.

### Near changes of curvature

- **Kidney:** the error is above 0.5 deg in more than 5 % of the images up to 4.0 mm from the change, and with the rough prior also in one group at 8 mm. The limit is the window plus 2.7 mm: met.
- **Plate and bracket:** no reach can be given, because the error is above 0.5 deg in 14 to 34 % of the images further away too.
- **Largest error near an arc end:** 8.6 deg at the kidney and 3.4 deg at the plate. By calculation plus 1 deg: 9.2 and 4.0. Met.
- **Corners of the bracket:** at a corner or a fillet of 4 mm about half of the images are refused within 1.5 mm, with the true prior. Where a direction is given, it is off by up to 84 deg.

### Too few and false points

More than 12 mm from a change of curvature, all three parts:

| Case | Limit | Result | |
|---|---|---|---|
| One side covered | all refused | 82 % refused, largest error 35.5 deg | **missed** |
| Image border | all refused | 86 % refused, largest error 5.1 deg | **missed** |
| Gap of one point | direction in 95 % | direction in 79 %, largest error 1.8 deg | **missed** |
| Gap of two or three points | refused or within 1.5 deg | 99.4 %, largest error 35.0 deg | **missed** |
| Gap of five points | all refused | all refused | met |
| Two false points | 95 % within 1 deg or refused | 66 % (without the search 3 %) | **missed** |
| Three false points | 95 % within 2 deg or refused | 53 % (without the search 2 %) | **missed** |

So the fit is **not robust** against a displaced stretch of edge beside the reported point. The search for false points helps much and costs little: without false points at most 0.8 % of the images of any edge away from changes are refused. The values without the search are from a copy of the fit in Python, which gives another answer than the program in 3 to 4 % of the kidney and plate images.

The image border case is not only straight edges: a curved edge can come back into the image behind the reported point.

### Stated uncertainty

Not changed yet. Away from changes the mean of the squared error divided by sigma² is at most 0.25 (limits 0.5 to 1.5), and all errors are within 2 sigma (limit 99.5 %). So sigma is too large everywhere: **missed**, as expected before step 3.

## Is the tracker or the image the limit?

The same bench and the same tracker with other images. The renderer takes the brightness at the centre of each pixel. The other images average 4 x 4 samples over the area of the pixel. Noise and camera poses are the same; 2,750 images of each kind, each with both priors. The images keep their 8 bits: rounding adds 0.3 grey levels to a noise of 2.

Error of the direction away from changes (deg), 95 %, true / rough prior:

| Edge | Pixel centres, as in the runs | Area of the pixel | Area, no noise | Area, blur of 1 px |
|---|---:|---:|---:|---:|
| Convex, 16 mm | 0.11 / 0.20 | 0.09 / 0.19 | 0.07 / 0.15 | 0.18 / 0.26 |
| Concave, 29 mm | 0.42 / 0.56 | 0.29 / 0.34 | 0.27 / 0.37 | 0.25 / 0.33 |
| Convex, 28 mm (plate) | 0.56 / 0.67 | 0.29 / 0.38 | 0.26 / 0.34 | 0.32 / 0.35 |
| Convex, 61 mm | 0.83 / 0.89 | 0.42 / 0.43 | 0.40 / 0.41 | 0.31 / 0.31 |
| Straight (plate) | 0.95 / 0.96 | 0.48 / 0.48 | 0.43 / 0.45 | 0.29 / 0.33 |
| Straight (bracket) | 0.99 / 1.00 | 0.49 / 0.48 | 0.46 / 0.45 | 0.28 / 0.32 |
| Largest of all | 1.59 | 0.65 | 0.64 | 0.54 |
| Influence of the prior, kidney / plate / bracket | 0.45 / 0.39 / 0.18 | 0.22 / 0.20 / 0.18 | 0.22 / 0.20 / 0.17 | 0.17 / 0.14 / 0.18 |

**The simulated image is the limit.** Averaging over the area of the pixel alone halves the error, and every edge is within 0.5 deg. But on straight sides the margin is only 0.01 to 0.02 deg. For an edge turned by 2 deg against the pixel rows, taken for itself, it is 0.51 to 0.52 deg.

- **The noise is not the cause:** without it the values fall by at most 0.05 deg.
- **The rest comes from the sharpness of the edge.** The blur is 0.24 mm, or 0.36 px, and at such an edge the detector has an error of its own. With a blur of 1 px, as a lens may give, all edges are within 0.35 deg. That value is an example here, not a measured lens.
- **Why the straight sides are worst:** at 2 deg against the pixel rows the error repeats only every 19 mm along the edge. No window up to 8 mm averages it.
- **What better images do not change:** the error near changes of curvature (kidney 6.3 deg in 95 % of the images for both), the refused images at corners, and probably the false points, which were not measured with these images.

So the limit of 0.5 deg stays, and is missed with the images of today.
