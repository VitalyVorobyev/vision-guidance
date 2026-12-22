# Backlog

Open work only. Direction and gates are in [`ROADMAP.md`](ROADMAP.md); questions that need an experiment first are in [`OPEN-PROBLEMS.md`](OPEN-PROBLEMS.md).

- **H** defect, **C** chore, **F** missing capability. IDs are never reused. Next free: H79, C38, F67.
- **✱** means that the change moves a measured result: re-measure it in the same pull request.
- Every row has a GitHub issue with the same ID in its title. The issue holds the details and the test of done.
- When an item is finished, delete its row, close the issue and add a line to [`CHANGELOG.md`](../CHANGELOG.md). To find a closed ID: `gh issue list --state all --search "H42 in:title"`, or `git log -S"| H42 |" -- docs/BACKLOG.md`.

## M6 Sound base

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| H43 | The edge estimator inflates its covariance on every rejection, so a persistent 10 mm jump passes after about two frames. A rejected frame is then used raw, for example at a 90° corner. | control | ✱ | [#141](https://github.com/VitalyVorobyev/vision-guidance/issues/141) |
| H44 | `TargetPoseFilter` accepts any jump above its reset threshold whole, and its smoothing depends on the frame rate. | control | ✱ | [#142](https://github.com/VitalyVorobyev/vision-guidance/issues/142) |
| H45 | Tier-2 recovery counts the camera's own motion as part motion. | perception | ✱ | [#143](https://github.com/VitalyVorobyev/vision-guidance/issues/143) |
| H46 | The chamfer cold start and `occluders.rs` project without lens distortion: about 5 px near the image edge at k1 = −0.12. | perception | ✱ | [#144](https://github.com/VitalyVorobyev/vision-guidance/issues/144) |
| H47 | Seam look-ahead takes its tangent from two adjacent raw samples instead of the smoothed tangent. | control | ✱ | [#145](https://github.com/VitalyVorobyev/vision-guidance/issues/145) |
| H48 | IBVS with its default damping reports `Converged` 13–16 mm from the goal after a pure 6° tilt. The G1 presets override the default. | control | ✱ | [#146](https://github.com/VitalyVorobyev/vision-guidance/issues/146) |
| H49 | Small defects: a rank-1 fallback covariance in the object tracker, an improper rotation in `pbvs.rs`, an invented 8 mm width for fillet joints, and PBVS, IBVS and hybrid holds that never escalate. | control | ✱ | [#147](https://github.com/VitalyVorobyev/vision-guidance/issues/147) |
| H57 | Stereo fuses two eyes that see different edges. | perception | ✱ | [#181](https://github.com/VitalyVorobyev/vision-guidance/issues/181) |
| H58 | Missing calibration data is invented. | core |  | [#183](https://github.com/VitalyVorobyev/vision-guidance/issues/183) |
| H59 | Laser watchdog reads glare as healthy. | perception |  | [#184](https://github.com/VitalyVorobyev/vision-guidance/issues/184) |
| H60 | 3D tracking coverage uses the limit for two values. | eval | ✱ | [#185](https://github.com/VitalyVorobyev/vision-guidance/issues/185) |
| H61 | Contour progress is the tracker's own estimate. | eval | ✱ | [#186](https://github.com/VitalyVorobyev/vision-guidance/issues/186) |
| H62 | Watching a ceiling-stereo run changes its result. | eval | ✱ | [#187](https://github.com/VitalyVorobyev/vision-guidance/issues/187) |
| H63 | Laser runs start from the truth and cap their noise. | eval | ✱ | [#188](https://github.com/VitalyVorobyev/vision-guidance/issues/188) |
| H64 | Pose-reach detection error leaves out height and tilt. | eval | ✱ | [#189](https://github.com/VitalyVorobyev/vision-guidance/issues/189) |
| H67 | Small defects: zero passes, offset validity, absolute time. | perception |  | [#192](https://github.com/VitalyVorobyev/vision-guidance/issues/192) |
| H69 | Staleness hysteresis (0.02 s) is narrower than one camera period (0.04 s), so tracking and hold may alternate at a constant delay near the limit. Not yet seen in a run. | control | ✱ | [#217](https://github.com/VitalyVorobyev/vision-guidance/issues/217) |
| H71 | Further holds never end in a stop: too few correspondences, failed ray-plane intersection, failed look, degenerate homography, resolver holds. | control |  | [#221](https://github.com/VitalyVorobyev/vision-guidance/issues/221) |
| H73 | One good frame resets the loss timer, so an intermittent loss never ends in a stop. Pull-in and seam lock ignore the position sigma. | control | ✱ | [#224](https://github.com/VitalyVorobyev/vision-guidance/issues/224) |
| H75 | The first 14 mm of a laser seam get an invented direction, and the tangent of a moving seam is biased. Two presets fail their rotation limit. | perception | ✱ | [#226](https://github.com/VitalyVorobyev/vision-guidance/issues/226) |
| H76 | Remaining scores that are not measured or not checked: laser progress, covariance of a static camera, open-loop runs. | eval | ✱ | [#227](https://github.com/VitalyVorobyev/vision-guidance/issues/227) |
| H77 | Small gaps in logging and tests after the safety fixes. | control | ✱ | [#229](https://github.com/VitalyVorobyev/vision-guidance/issues/229) |
| H78 | Stereo can lock on two parallel edges at a false height, and a missing covariance gets a default. Close before a real camera is connected. | perception | ✱ | [#231](https://github.com/VitalyVorobyev/vision-guidance/issues/231) |
| C33 | Documents and comments state current facts. | docs |  | [#207](https://github.com/VitalyVorobyev/vision-guidance/issues/207) |
| C34 | First tagged release with Studio binaries. | ci |  | [#209](https://github.com/VitalyVorobyev/vision-guidance/issues/209) |
| C35 | Adopt vision-metrology 0.4.2, etendue 0.5.0 and current lab-ui. | upstream | ✱ | [#210](https://github.com/VitalyVorobyev/vision-guidance/issues/210) |
| C37 | Remove unused code. | sim |  | [#212](https://github.com/VitalyVorobyev/vision-guidance/issues/212) |

## M7 Your own cell

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| H66 | Misspelled or irrelevant configuration fields are ignored. | eval |  | [#191](https://github.com/VitalyVorobyev/vision-guidance/issues/191) |
| H70 | The Studio reports a failed save as a success, and a latency setting overrides the Delay and Jitter sliders without saying so. | web |  | [#218](https://github.com/VitalyVorobyev/vision-guidance/issues/218) |
| H74 | The contour preview applies height, tilt or start offset where the run ignores them. | eval |  | [#225](https://github.com/VitalyVorobyev/vision-guidance/issues/225) |
| F54 | Describe a cell in a file. | sim |  | [#194](https://github.com/VitalyVorobyev/vision-guidance/issues/194) |
| F55 | Editor generated from the configuration schema. | web |  | [#195](https://github.com/VitalyVorobyev/vision-guidance/issues/195) |
| F56 | Import a part from the Studio. | web |  | [#196](https://github.com/VitalyVorobyev/vision-guidance/issues/196) |
| F57 | Sweeps, trials and export for any scenario. | server |  | [#197](https://github.com/VitalyVorobyev/vision-guidance/issues/197) |
| C3 | Browser smoke tests for the Studio and the book demos run locally only. | web |  | [#40](https://github.com/VitalyVorobyev/vision-guidance/issues/40) |
| C30 | Actions are pinned by tag, the minimum Rust version is untested, and the Studio has no linter or component tests. | ci |  | [#150](https://github.com/VitalyVorobyev/vision-guidance/issues/150) |
| C31 | Truth isolation is only partly enforced by types: add a `TruePose` type. | core |  | [#151](https://github.com/VitalyVorobyev/vision-guidance/issues/151) |
| C36 | Shorten long functions and narrow the public surface. | core |  | [#211](https://github.com/VitalyVorobyev/vision-guidance/issues/211) |

## M8 Accuracy under real errors

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| H56 | Field-of-view governor ignores the part's motion. | control | ✱ | [#182](https://github.com/VitalyVorobyev/vision-guidance/issues/182) |
| H72 | The fused stereo sigma averages the two eyes, and a calibration file without uncertainties gets nominal ones. | perception | ✱ | [#222](https://github.com/VitalyVorobyev/vision-guidance/issues/222) |
| H68 | Suspected: curvature and stand-off taken at the wrong point. | perception | ✱ | [#193](https://github.com/VitalyVorobyev/vision-guidance/issues/193) |
| F26 | Moving 3D part on physically rendered (tier C) images, and the shadow bias below about 72° camera elevation. | perception | ✱ | [#119](https://github.com/VitalyVorobyev/vision-guidance/issues/119) |
| F35 | Convert the moving-part tracker's covariance to the object origin, as the static-camera path already does. | perception | ✱ | [#117](https://github.com/VitalyVorobyev/vision-guidance/issues/117) |
| F44 | Contour delay compensation ignores the camera's own travel along a curve: about 6° of yaw lag at 20 mm radius, 22 mm/s and 100 ms. | control | ✱ | [#154](https://github.com/VitalyVorobyev/vision-guidance/issues/154) |
| F46 | A constant hand-eye error is filtered as white noise, so the pose covariance becomes too small. Mean NEES is 17 to 19 instead of 6 with DS8 errors. | control | ✱ | [#156](https://github.com/VitalyVorobyev/vision-guidance/issues/156) |
| F47 | The simulated calibration error cannot express hand-eye tilt, intrinsic, distortion or table-pose error. | sim |  | [#157](https://github.com/VitalyVorobyev/vision-guidance/issues/157) |
| F48 | Stronger baselines: a fair single-camera arm for stereo pose reach, a wrongly declared sigma for the static camera, laser speckle. | eval |  | [#158](https://github.com/VitalyVorobyev/vision-guidance/issues/158) |
| F50 | The edge tracker reports a valid edge when its window has passed a corner (284 of 1,728 sides in two real images). | perception | ✱ | [#168](https://github.com/VitalyVorobyev/vision-guidance/issues/168) |
| F51 | Use the joint calibration covariance in the controllers, and find out why it is too cautious on DS8 (NEES 0.161). | core | ✱ | [#169](https://github.com/VitalyVorobyev/vision-guidance/issues/169) |
| F52 | The contour follower loses parts that move at constant speed: 11 of 30 new scenes stop, 7 of them L-brackets. | control | ✱ | [#170](https://github.com/VitalyVorobyev/vision-guidance/issues/170) |
| F53 | Compare BoundMPC with a nominal controller slowed to the same average speed. Needs H61 first. | eval |  | [#171](https://github.com/VitalyVorobyev/vision-guidance/issues/171) |
| F64 | Calibrate inside the simulated cell, then guide. | core |  | [#203](https://github.com/VitalyVorobyev/vision-guidance/issues/203) |
| F65 | Error budget for a cell. | eval |  | [#205](https://github.com/VitalyVorobyev/vision-guidance/issues/205) |

## M9 Motion

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| F45 | Joint position and acceleration limits exist only in the simulated actuator. The resolver ignores them and stops in one tick. | control | ✱ | [#155](https://github.com/VitalyVorobyev/vision-guidance/issues/155) |
| F58 | Tool frame and motion segments. | control |  | [#198](https://github.com/VitalyVorobyev/vision-guidance/issues/198) |
| F59 | Workspace and collision limits. | control |  | [#199](https://github.com/VitalyVorobyev/vision-guidance/issues/199) |

## M10 Tasks

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| F12 | Test false re-acquisition proposals close to a real edge. | perception |  | [#58](https://github.com/VitalyVorobyev/vision-guidance/issues/58) |
| F14 | Pose reach beyond one planar part: other shapes, motion, and clutter with partly hidden and touching parts. | control |  | [#60](https://github.com/VitalyVorobyev/vision-guidance/issues/60) |
| F30 | Use the appearance check when a lost part is found again, so that a nearer lookalike is not taken. | perception |  | [#108](https://github.com/VitalyVorobyev/vision-guidance/issues/108) |
| F31 | Survey the whole table with several views; one survey frame covers 338 × 254 mm of 600 × 500 mm. | perception |  | [#109](https://github.com/VitalyVorobyev/vision-guidance/issues/109) |
| F36 | Static camera beyond the first case: a moving part, an approach that keeps the part in view, arm errors beyond a joint bias. | control |  | [#118](https://github.com/VitalyVorobyev/vision-guidance/issues/118) |
| F60 | Pick, place and insertion alignment. | control |  | [#201](https://github.com/VitalyVorobyev/vision-guidance/issues/201) |
| F61 | Conveyor tracking with an encoder. | control |  | [#200](https://github.com/VitalyVorobyev/vision-guidance/issues/200) |
| F62 | Multi-view pose and bead inspection. | perception |  | [#214](https://github.com/VitalyVorobyev/vision-guidance/issues/214) |

## M11 Interfaces

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| F11 | Open-loop replay beyond one task, and verified dataset provenance. | eval |  | [#57](https://github.com/VitalyVorobyev/vision-guidance/issues/57) |
| F49 | Ecosystem links: CaliperBench cases for the edge tracker, etendue's Blender pipeline, a schema test shared with visual-anomaly-lab. | upstream |  | [#159](https://github.com/VitalyVorobyev/vision-guidance/issues/159) |
| F63 | Robot, camera and clock interfaces. | control |  | [#204](https://github.com/VitalyVorobyev/vision-guidance/issues/204) |

## M12 Illustration

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| F66 | Chapters and demos for choosing a method. | book |  | [#206](https://github.com/VitalyVorobyev/vision-guidance/issues/206) |
| C8 | Worked answers to the book's exercises. | book |  | [#45](https://github.com/VitalyVorobyev/vision-guidance/issues/45) |

## Deferred until a task needs it

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| F1 | Dark parts on a bright background. | perception |  | [#47](https://github.com/VitalyVorobyev/vision-guidance/issues/47) |
| F2 | Robust loss in contour registration. | perception |  | [#48](https://github.com/VitalyVorobyev/vision-guidance/issues/48) |
| F3 | Use the computed symmetry ambiguity to refuse or flag a pose. | perception |  | [#49](https://github.com/VitalyVorobyev/vision-guidance/issues/49) |
| F4 | Detect glare below the fixed 248 DN threshold. | perception |  | [#50](https://github.com/VitalyVorobyev/vision-guidance/issues/50) |
| F5 | The local tracker can lock onto a parallel edge within ±22 px. | perception |  | [#51](https://github.com/VitalyVorobyev/vision-guidance/issues/51) |
| F6 | Contour loops that touch the image border are dropped. | perception |  | [#52](https://github.com/VitalyVorobyev/vision-guidance/issues/52) |
| F13 | The classical shape selector needs a known image scale. | perception |  | [#59](https://github.com/VitalyVorobyev/vision-guidance/issues/59) |
| F16 | The default planar renderer draws neither the robot nor its shadow. | sim |  | [#68](https://github.com/VitalyVorobyev/vision-guidance/issues/68) |
| F27 | Learned 6D-pose model as a second proposer. | ml |  | [#96](https://github.com/VitalyVorobyev/vision-guidance/issues/96) |
| F28 | Second offline renderer beside Blender. | sim |  | [#106](https://github.com/VitalyVorobyev/vision-guidance/issues/106) |
| F29 | Learned scene proposer on tier C images. It failed its gate at tier B. | ml |  | [#107](https://github.com/VitalyVorobyev/vision-guidance/issues/107) |
| F38 | Metals in the planar photometric renderer reflect up to 1.16 of the incident light. | sim | ✱ | [#120](https://github.com/VitalyVorobyev/vision-guidance/issues/120) |
| F39 | Cost of photometric mesh rendering (25.7 ms per frame on 12 cores) and automatic exposure. | sim |  | [#121](https://github.com/VitalyVorobyev/vision-guidance/issues/121) |
| F40 | True area light for the overhead panel. `etendue-radiometry` has the diffuse part. | sim |  | [#122](https://github.com/VitalyVorobyev/vision-guidance/issues/122) |
| F41 | Further photometric effects: per-pixel defocus, interreflection, colour, rolling shutter. | sim |  | [#123](https://github.com/VitalyVorobyev/vision-guidance/issues/123) |
| C6 | Upstream candidates: 3D curve and normal, point tracker, moving scene entities, tilted sensors. | upstream |  | [#43](https://github.com/VitalyVorobyev/vision-guidance/issues/43) |
| C29 | Drop `calib-light-physics` once etendue's leaf crates cover polarisation and per-source evaluation. | upstream |  | [#149](https://github.com/VitalyVorobyev/vision-guidance/issues/149) |
