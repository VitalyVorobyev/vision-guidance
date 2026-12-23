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
6. **`vg-core` holds the step from surface point to seam line** as a pure function of geometry. Fit, window and start rule stay in `vg-control`, which does not depend on `vg-perception`. The follower places all its samples with one direction, so no step remains in its history.
7. **The first movement follows a declared assumption.** Until the direction is known, the tool keeps its orientation and advances along the travel direction that the task states: the camera's x axis at the start of tracking. It steers sideways and in height to the surface points it sees. The log names this state `stated_direction`; it is not a measurement.
   - **It ends** when the fitted direction has a sigma of at most 1°. If that has not happened after 18 mm of travel, the run stops and says so. 18 mm is the distance from the tool to the stripe without a look-ahead: after it the tool would pass places that it has seen but not understood.
   - **The stated direction may be wrong by up to 30°.** If the measured direction is further off, the run stops with both values in the reason, because the seam is then probably not the one that the task means. Tests cover both sides of the limit.
8. **One reset.** After a loss, a safety reset or a new seam the history is empty, `extract` gets `None`, and the start begins again.

## Not chosen

**The tracker keeps the only history and fits.** Fewer types change. But the follower needs the frame at the tool, 18 mm and more behind the stripe, so it would have to ask the tracker for it, and control would depend on the state of perception. The tracker also does not know when the arm stands still or when a reset happens.

## Consequences

- **Public API:** the fields above change in `vg-core`, and `LaserSeamTracker::extract` changes in `vg-perception`. Only `laser_runner.rs` uses them outside `vg-control` and `vg-perception`.
- **Log:** the observation itself is not logged. `estimated_normal_world` is optional already and stays absent until the frame is known. New step fields are optional: the source of the direction (`stated_direction` or `measured`), the direction with its sigma, and the basis of the seam point. The schema number stays 2: a test reads an old log and finds its hash unchanged. The new fields go into the hash lists.
- **Other users:** no covariance coverage study, `sim-video`, wasm demo or sensor-only study reads the observation. The Studio's profile inset replaces a missing or degenerate normal by the vertical in two places (`TimelineDock.tsx`). It will draw the profile along the lit line and say "surface direction not known yet", in the same pull request. The 3D view already draws no arrow without a normal.
- **Tests:** lit points are equal bit by bit for two different directions; no direction survives a reset; a groove of changing depth gives the right slope; without a direction there is no frame, no seam point of a groove and no NEES; the start stops after 18 mm without a direction and beyond 30°.
- **`nees_mean` changes its meaning a little**, because the first frames of a groove drop out. A comparison with older values uses the same frames on both sides.
- **Open:** a moving panel biases the direction (step 2b), and with it the groove point.
