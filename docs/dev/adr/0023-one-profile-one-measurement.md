# ADR 0023: One laser profile is one measurement

Status: accepted (2026-12-23)

## Context

One laser profile shows the surface across the seam. It does not show the direction of the seam or the slope along it; both need points from several places. Today `LocalSurfaceSeamObservation` always holds a tangent, a normal and a binormal, and two components keep a history of points: the tracker for these vectors, the follower for its reference.

- **The start is invented.** Until the tracker's points span 14 mm it returns the camera's x axis as the tangent, unmarked. The follower steers by it until the tool has passed those points. Rotation in `e5_variable_gap_adaptive_speed`: 6.6° RMS, limit 4.5°.
- **The tracker's direction comes late.** It looks back from the stripe and is smoothed. On a panel of 280 mm radius the normal lags by 1.3°. The tilt there is 3.64° RMS, limit 3.5°; it has more causes than this lag.
- **The seam point of a groove needs the direction.** The laser sheet is inclined, so the bottom of a groove is lit further along than its edges. With a turned tool the point beside it on the surface is off to the side, by 0.28 mm at 6° for a depth of 3.5 mm. The correction starts when the tracker has a direction. The point then steps by up to 0.6 mm at 15°, and the step disturbs the direction for the next 14 mm.

(Tier B, one run per preset, except the last point: images without noise.)

## Decision

1. **The tracker measures one profile and keeps no history.** The follower keeps the only one. It knows time, standstill and resets.
2. **The observation says what one profile shows:**
   - `lit_point_world_m`: the lit bottom of the groove, corner of the fillet or root of the lap step. It never depends on a direction that was passed in;
   - `surface_point_world_m`: the place on the surface beside it, on the lit line, with its own sigma. It is always there;
   - `across_world`: the unit direction of the lit surface line. This is the part of the surface's orientation that a profile measures;
   - `seam: Option<SeamPoint>`: point, sigma and basis. The basis is `measured` (fillet and lap joint, no direction needed) or `with_direction` (groove; the sigma contains the error of the direction). Without a direction a groove has `None`;
   - `frame: Option<SeamFrame>`: tangent, normal and binormal, only here. `None` without a direction.
3. **What is left out is counted.** Without a seam point there is no NEES. The run summary states how many frames had a profile but no seam point, and over what travel of the tool. The path error of the tool is scored from the first step on, whatever the tracker knows.
4. **The direction goes one way round.** The follower fits it to lit points and gives it to `extract` as an `Option`, in place of `travel_hint`. As lit points do not depend on it, there is no loop.
5. **The slope along the seam comes from the surface points**, not from the lit points, which rise and fall with the depth of the groove.
6. **Fit, window and start rule are in `vg-control`**, which does not depend on `vg-perception`. The follower takes the side of the seam from the lit points and the height from the surface points, so its history does not depend on a direction. Only the tracker moves a groove point to the seam line.
7. **The first movement follows a declared assumption.** The task states a travel direction: the camera's x axis at the first sample of the seam. Until the direction is measured, the tool closes its distance to the seam with the normal gain, on a line whose direction combines the stated one with the slope of the points seen so far, each weighted by its sigma. The log names this state `stated_direction`; it is not a measurement.
   - **The stated direction only aims the tool.** Whether the direction is known, the 18 mm below, the correction of the groove point and the logged direction use the measured slope alone. A tracking tool does not turn before the direction is known.
   - **It ends** when the fitted direction has a sigma of at most 1°. If that has not happened after 18 mm of travel, the run stops and says so. 18 mm is the distance from the tool to the stripe without a look-ahead: after it the tool would pass places that it has seen but not understood.
   - **A declared image noise of 0.5 px is too much for the UR5e cell.** The sigma of the direction is about the noise of one point divided by the spread of the points along the seam. At 1.6 mm per image, 0.35 m of distance and a focal length of 520 px, 0.5 px give 1.0° after 18 mm. Measured with `uncertainty.pixel_noise_floor_px` in the cell file (one run per preset and value): at 0.45 px the direction becomes known after 17 mm in the presets that start at the seam, and from 0.5 px on they stop. With the focal length of 870 px of `irb1200-other-cameras.json` they start at 0.75 px and stop at 1.0 px. The declared value is 0.15 px. A slower feed should help, because it gives more points on the same way (not measured).
   - **What the 1° contains:** the scatter of the points and the unknown curvature of the seam. **What it does not contain:** an error of the camera's mount or of the laser plane. Such an error is the same for all samples. While the tool keeps its orientation and height it shifts them all alike, and the direction stays. During an approach the tool turns and climbs, and a part remains. Undeclared errors of the mount moved the first measured direction by at most 0.68° for 1° of yaw and by at most 0.59° for 2 mm (`e5_tilted_plane_laser`, `e5_overhead_guided_laser_lock`, `e5_blind_search_and_lock`, one run per error). That is 20 and 13 times the sigma that the cell declares (0.05°, 0.15 mm), so at one sigma it is about 0.05° and is left out. A wrong laser plane is another matter: it can make the tool climb and bend the direction, without a sign in this sigma. The declared uncertainty of the mount enters the sigma of the seam point and the limit of 5 mm for it.
   - **One estimate and one limit for approach and tracking.** A tool that searches the seam or comes from an overhead look advances with the feed as soon as it sees the seam, and stops advancing when the direction is known. The samples and the 18 mm carry over into tracking. Until then the tool does not come below the height it had at the first sample.
   - **The first millimetres of the seam are used up for the measurement and are not processed.** The run summary states from where the seam is followed by a measured direction (`seam_followed_from_mm`). Who needs the seam from its first millimetre starts the approach that much earlier or adds a run-in. A tool that starts at the seam counts as working from the first step: the feed runs and the path error is scored.
   - **The stated direction may be wrong by up to 30°, three times its sigma of 10°.** The code derives one from the other. If the measured direction is further off by more than two of its own sigmas, the run stops with both values in the reason, because the seam is then probably not the one that the task means.

   What a wrong stated direction costs (tier B, `e5_tilted_plane_laser` turned about its normal, 10 development seeds per angle and sign):

   | Stated direction off by | Largest distance from the seam, UR5e / ABB | Runs that stop, UR5e |
   |---:|---:|---:|
   | 0° | 0.03 / 0.03 mm | 0 of 10 |
   | 10° | 0.64 / 0.63 mm | 0 of 20 |
   | 29° | 1.61 / 1.56 mm | 0 of 20 |
   | 31° | 1.80 / 1.89 mm | 0 of 20 |
   | 32° | 1.82 mm / not run | 14 of 20 |
   | 33° and more | 2.34 mm / not run | 60 of 60 |

   A tool that only heads for the first place that it sees stays closer with a wrong stated direction (0.83 mm at 29°), but it closes a gap of 3 mm so slowly that runs failed which passed before.
8. **One reset.** After a loss that stops the arm, a safety reset or a new approach the history is empty, `extract` gets `None`, and the start begins again. A shorter loss holds the arm and keeps the history. On a moving panel the kept points are then older by the length of the loss, at most the longest hold (0.5 s by default); the drift itself belongs to step 2b.
9. **The joints speed up together while the seam is tracked.** When the direction becomes known, the tool has to turn, and joints that reach their speeds one after the other move the process point off the seam (5 mm in `e5_overhead_guided_laser_lock`). The follower therefore limits the change of the joint speeds to half of the rated acceleration in the robot file. The feed gives way first, because a slower tool stays on its path; then all joints get the same share of their change. Half is a choice, the same share as for the joint speed. A robot file without an acceleration is refused. A stop or a hold is never slowed down.

## Not chosen

**The tracker keeps the only history and fits.** Fewer types change. But the follower needs the frame at the tool, 18 mm and more behind the stripe, so it would have to ask the tracker for it, and control would depend on the state of perception. The tracker also does not know when the arm stands still or when a reset happens.

## Consequences

- **Public API:** the fields above change in `vg-core`, and `LaserSeamTracker::extract` changes in `vg-perception`. Only `laser_runner.rs` uses them outside `vg-control` and `vg-perception`.
- **Log:** the observation itself is not logged. `estimated_normal_world` is optional already and stays absent until the frame is known. New step fields are optional: the source of the direction (`stated_direction` or `measured`), the direction with its sigma, and the basis of the seam point. The schema number stays 2: a test reads an old log and finds its hash unchanged. The new fields go into the hash lists.
- **Other users:** no covariance coverage study, `sim-video`, wasm demo or sensor-only study reads the observation. The Studio's profile inset replaces a missing or degenerate normal by the vertical in two places (`TimelineDock.tsx`). It will draw the profile along the lit line and say "surface direction not known yet", in the same pull request. The 3D view already draws no arrow without a normal.
- **Tests:** lit points are equal bit by bit for two different directions; no direction survives a reset; a groove of changing depth gives the right slope; without a direction there is no frame, no seam point of a groove and no NEES; the start stops after 18 mm without a direction, over approach and tracking together, and beyond 30° plus two sigma; a very sure stated direction does not make the direction known.
- **`nees_mean` changes its meaning a little**, because the first frames of a groove drop out. A comparison with older values uses the same frames on both sides.
- **Open:** a moving panel biases the direction (step 2b), and with it the groove point.
