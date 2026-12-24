# Backlog

Open work only. Direction and gates are in [`ROADMAP.md`](ROADMAP.md); questions that need an experiment first are in [`OPEN-PROBLEMS.md`](OPEN-PROBLEMS.md).

- **H** defect, **C** chore, **F** missing capability. IDs are never reused. Next free: H132, C42, F76.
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
| H48 | IBVS with its default damping reports `Converged` 13–16 mm from the goal after a pure 6° tilt. The G1 presets override the default. | control | ✱ | [#146](https://github.com/VitalyVorobyev/vision-guidance/issues/146) |
| H49 | Small defects: a rank-1 fallback covariance in the object tracker, an improper rotation in `pbvs.rs`, an invented 8 mm width for fillet joints, and PBVS, IBVS and hybrid holds that never escalate. | control | ✱ | [#147](https://github.com/VitalyVorobyev/vision-guidance/issues/147) |
| H69 | Staleness hysteresis (0.02 s) is narrower than one camera period (0.04 s), so tracking and hold may alternate at a constant delay near the limit. Not yet seen in a run. | control | ✱ | [#217](https://github.com/VitalyVorobyev/vision-guidance/issues/217) |
| H71 | Further holds never end in a stop: too few correspondences, failed ray-plane intersection, failed look, degenerate homography, resolver holds. | control |  | [#221](https://github.com/VitalyVorobyev/vision-guidance/issues/221) |
| H73 | One good frame resets the loss timer, so an intermittent loss never ends in a stop. Pull-in and seam lock ignore the position sigma. | control | ✱ | [#224](https://github.com/VitalyVorobyev/vision-guidance/issues/224) |
| H75 | The first 14 mm of a laser seam get an invented direction, and the tangent of a moving seam is biased. Two presets fail their rotation limit, and a third its tilt limit. The point of a V-groove is off to the side with a turned tool, by 0.28 mm at 6°. | perception | ✱ | [#226](https://github.com/VitalyVorobyev/vision-guidance/issues/226) |
| H83 | A stereo pitch error of 0.1° tilts the measured part pose by up to 5°, and its covariance does not say so. | perception | ✱ | [#248](https://github.com/VitalyVorobyev/vision-guidance/issues/248) |
| H88 | The cold start refuses right poses: with three quarters or more of the snowflake in the image it loses 36 of 189 starts that were right before. Whether it refuses can depend on noise, so a camera at rest can be refused again and again. | perception | ✱ | [#258](https://github.com/VitalyVorobyev/vision-guidance/issues/258) |
| H89 | The start of part following accepted a wrong pose of the dome at the edge of the image in 4 of about 3,820 starts, by 3.1 to 3.9 mm. With the new starts none of these scenes is wrong. With a lamp in another place wrong poses of 3.3 to 3.7 mm remain; the final test has not run. | perception | ✱ | [#257](https://github.com/VitalyVorobyev/vision-guidance/issues/257) |
| H128 | The first pose of a part depends slightly on where the search began. After #258. | perception | ✱ | [#333](https://github.com/VitalyVorobyev/vision-guidance/issues/333) |
| H102 | In clutter, the first pose of a part is off by 1.3° in the median, against 0.2° without. | perception | ✱ | [#284](https://github.com/VitalyVorobyev/vision-guidance/issues/284) |
| H104 | Two gaps of the cold start with a second part, found by reading and not measured. | perception | ✱ | [#286](https://github.com/VitalyVorobyev/vision-guidance/issues/286) |
| H105 | The robot moves again after a hold when an image without the edge arrives (long prediction, slow camera). | control | ✱ | [#296](https://github.com/VitalyVorobyev/vision-guidance/issues/296) |
| H108 | The edge tracker loses a moving edge with a longer lens, because its search window is fixed in pixels. | perception | ✱ | [#300](https://github.com/VitalyVorobyev/vision-guidance/issues/300) |
| H112 | Analytical contour runs start from the true camera pose, so a hand-eye error does not show at the start. | eval | ✱ | [#309](https://github.com/VitalyVorobyev/vision-guidance/issues/309) |
| H114 | A stop because the seam point is too uncertain does not show in the log how the uncertainty grew. After #310. | control |  | [#312](https://github.com/VitalyVorobyev/vision-guidance/issues/312) |
| H115 | A run that never finds its part reports an error of 0 mm. | eval | ✱ | [#313](https://github.com/VitalyVorobyev/vision-guidance/issues/313) |
| H116 | With a wrong camera clock the survey of a cluttered scene may never end. Found by reading, not reproduced. | eval |  | [#314](https://github.com/VitalyVorobyev/vision-guidance/issues/314) |
| H118 | The measured direction of a curved edge jumps by up to 4.5°, and its stated uncertainty is wrong near the end of an arc. | perception | ✱ | [#317](https://github.com/VitalyVorobyev/vision-guidance/issues/317) |
| H121 | Simulated edges are too sharp and sampled at pixel centres, so a measured edge swings by 0.12 mm. After H118. | sim | ✱ | [#320](https://github.com/VitalyVorobyev/vision-guidance/issues/320) |
| H119 | A run that loses the edge does not say that the image is too dark. | perception |  | [#318](https://github.com/VitalyVorobyev/vision-guidance/issues/318) |
| H122 | An edge measured at the border of the image is wrong, by 1 mm and 5.6° in one run, and does not say so. | perception | ✱ | [#322](https://github.com/VitalyVorobyev/vision-guidance/issues/322) |
| H85 | Glare moves the stereo height by up to 6.4 mm while both eyes agree. | perception | ✱ | [#253](https://github.com/VitalyVorobyev/vision-guidance/issues/253) |
| H90 | Wrist stereo loses the height on a straight edge along its baseline, and ignores a height change of more than 50 mm. | perception | ✱ | [#260](https://github.com/VitalyVorobyev/vision-guidance/issues/260) |
| H91 | On a curved panel the tool lags behind the surface normal by 2.4° to 2.8° even after the start, and the speed is commanded at the camera instead of where the tool touches the seam. After H75. | control | ✱ | [#261](https://github.com/VitalyVorobyev/vision-guidance/issues/261) |
| H125 | With an overhead look at a leaning panel, the point where a torch works goes up to 37 mm below the surface before the laser sees it, and such a run can pass. After #310. | control | ✱ | [#329](https://github.com/VitalyVorobyev/vision-guidance/issues/329) |
| H93 | Some presets pass only with their own seed; the share of passes over seeds is unknown. | eval | ✱ | [#263](https://github.com/VitalyVorobyev/vision-guidance/issues/263) |
| H94 | A run passes with a joint at its limit. | eval | ✱ | [#264](https://github.com/VitalyVorobyev/vision-guidance/issues/264) |
| H76 | Open-loop runs report full coverage although they use no observation, a sudden shift of the part counts as progress, and some render settings are ignored in silence. | eval | ✱ | [#227](https://github.com/VitalyVorobyev/vision-guidance/issues/227) |
| H80 | The line run (E1) follows either of two equal edges, and the score accepts both. | perception |  | [#237](https://github.com/VitalyVorobyev/vision-guidance/issues/237) |
| H77 | Small gaps in logging and tests after the safety fixes. | control | ✱ | [#229](https://github.com/VitalyVorobyev/vision-guidance/issues/229) |
| H78 | Stereo can lock on two parallel edges at a false height, and a missing covariance gets a default. Close before a real camera is connected. | perception | ✱ | [#231](https://github.com/VitalyVorobyev/vision-guidance/issues/231) |
| C33 | Documents and comments state current facts. | docs |  | [#207](https://github.com/VitalyVorobyev/vision-guidance/issues/207) |
| C34 | First tagged release with Studio binaries. | ci |  | [#209](https://github.com/VitalyVorobyev/vision-guidance/issues/209) |
| C35 | Adopt etendue 0.5.0 and current lab-ui. | upstream | ✱ | [#210](https://github.com/VitalyVorobyev/vision-guidance/issues/210) |
| C41 | One checked-in script runs the verification gates. | ci |  | [#330](https://github.com/VitalyVorobyev/vision-guidance/issues/330) |

## M7 Your own cell

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| H98 | Laser seam runs guide the point of the built-in torch, not the tool of the cell file, and are refused in a cell with a tool. Contour runs guide the tip (ADR 0022, steps 3 and 4 are open). | control | ✱ | [#276](https://github.com/VitalyVorobyev/vision-guidance/issues/276) |
| H124 | No run can show a wrong table pose: the true table is always where the cell file says. | sim |  | [#325](https://github.com/VitalyVorobyev/vision-guidance/issues/325) |
| H126 | A hidden window in pose reach with overhead stereo covers only a part of the image. | eval |  | [#331](https://github.com/VitalyVorobyev/vision-guidance/issues/331) |
| H127 | Distractors ignore the height and tilt of the part. | sim |  | [#332](https://github.com/VitalyVorobyev/vision-guidance/issues/332) |
| H97 | The overhead localisation drops a panel that the image border cuts, and does not say so. | perception | ✱ | [#273](https://github.com/VitalyVorobyev/vision-guidance/issues/273) |
| H100 | Frozen prior and proposal files belong to the overhead camera of the built-in cell and do not say so. | eval | ✱ | [#281](https://github.com/VitalyVorobyev/vision-guidance/issues/281) |
| H123 | Contour following becomes inaccurate with a tool tip ahead of its axis: 1.2 mm with 40 mm. After H118. | control | ✱ | [#323](https://github.com/VitalyVorobyev/vision-guidance/issues/323) |
| H117 | After #310: a cell with a declared image noise of 0.5 px or more cannot start a groove-shaped seam. | control |  | [#315](https://github.com/VitalyVorobyev/vision-guidance/issues/315) |
| H66 | Misspelled or irrelevant configuration fields are ignored. | eval |  | [#191](https://github.com/VitalyVorobyev/vision-guidance/issues/191) |
| F74 | Part following uses twice the resolution of the cell's camera: a camera of 1920 × 1200 needs up to 3.4 GB, and larger ones are refused. | sim |  | [#290](https://github.com/VitalyVorobyev/vision-guidance/issues/290) |
| H74 | The contour preview applies height, tilt or start offset where the run ignores them. | eval |  | [#225](https://github.com/VitalyVorobyev/vision-guidance/issues/225) |
| F54 | Replace the closed list of scenarios by a task type ([ADR 0020](dev/adr/0020-cell-file-and-task-type.md), step 3). An ABB IRB 1200 [runs](dev/results/other-robots.md) with the cameras of the UR5e cell; with cameras of its own 26 of 52 presets pass. | sim |  | [#194](https://github.com/VitalyVorobyev/vision-guidance/issues/194) |
| F67 | Draw the laser of a cell file. | sim |  | [#241](https://github.com/VitalyVorobyev/vision-guidance/issues/241) |
| F68 | State the pose and lens uncertainty of a stereo pair in the cell file. | core |  | [#242](https://github.com/VitalyVorobyev/vision-guidance/issues/242) |
| F55 | A form for cell files, generated from their schema. Scenarios have one. | web |  | [#195](https://github.com/VitalyVorobyev/vision-guidance/issues/195) |
| F56 | Import a part from the Studio. | web |  | [#196](https://github.com/VitalyVorobyev/vision-guidance/issues/196) |
| F57 | Sweeps, trials and export for any scenario. | server |  | [#197](https://github.com/VitalyVorobyev/vision-guidance/issues/197) |
| C3 | Browser smoke tests for the Studio and the book demos run locally only. | web |  | [#40](https://github.com/VitalyVorobyev/vision-guidance/issues/40) |
| C30 | Actions are pinned by tag, the minimum Rust version is untested, and the Studio has no linter or component tests. | ci |  | [#150](https://github.com/VitalyVorobyev/vision-guidance/issues/150) |
| C31 | Truth isolation is only partly enforced by types: add a `TruePose` type. | core |  | [#151](https://github.com/VitalyVorobyev/vision-guidance/issues/151) |
| C36 | Shorten long functions and narrow the public surface. | core |  | [#211](https://github.com/VitalyVorobyev/vision-guidance/issues/211) |

## M8 Accuracy under real errors

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| F72 | Move the camera when the part is only partly in view, and replace the fixed visible share by a limit on the predicted pose error. | perception |  | [#274](https://github.com/VitalyVorobyev/vision-guidance/issues/274) |
| H56 | Field-of-view governor ignores the part's motion. | control | ✱ | [#182](https://github.com/VitalyVorobyev/vision-guidance/issues/182) |
| H79 | On the dome, the moving-part tracker declares too much frame noise: the normalised innovation averages 0.01 to 0.1 where 6 is expected. Needs its own gate, after ADR 0021 step 4. | perception | ✱ | [#235](https://github.com/VitalyVorobyev/vision-guidance/issues/235) |
| H72 | The fused stereo sigma averages the two eyes, and a calibration file without uncertainties gets nominal ones. | perception | ✱ | [#222](https://github.com/VitalyVorobyev/vision-guidance/issues/222) |
| H68 | Suspected: curvature and stand-off taken at the wrong point. | perception | ✱ | [#193](https://github.com/VitalyVorobyev/vision-guidance/issues/193) |
| F26 | Moving 3D part on physically rendered (tier C) images, and the shadow bias below about 72° camera elevation. | perception | ✱ | [#119](https://github.com/VitalyVorobyev/vision-guidance/issues/119) |
| F35 | Convert the moving-part tracker's covariance to the object origin, as the static-camera path already does, also in the first look at a cluttered scene. ADR 0021, step 4. | perception | ✱ | [#117](https://github.com/VitalyVorobyev/vision-guidance/issues/117) |
| F44 | Contour delay compensation ignores the camera's own travel along a curve: about 6° of yaw lag at 20 mm radius, 22 mm/s and 100 ms. | control | ✱ | [#154](https://github.com/VitalyVorobyev/vision-guidance/issues/154) |
| F46 | Constant hand-eye and robot errors are declared as 0.3 mm and 0.2° of frame noise, too small for DS8: mean NEES is 23 to 26 with latency and lag and 69 to 80 with ideal timing, instead of 6. [ADR 0021](dev/adr/0021-constant-calibration-error.md), steps 3 and 4. | control | ✱ | [#156](https://github.com/VitalyVorobyev/vision-guidance/issues/156) |
| F47 | The simulated calibration error cannot express hand-eye tilt, intrinsic, distortion or table-pose error. | sim |  | [#157](https://github.com/VitalyVorobyev/vision-guidance/issues/157) |
| F48 | Stronger baselines: a fair single-camera arm for stereo pose reach, a wrongly declared sigma for the static camera, laser speckle. | eval |  | [#158](https://github.com/VitalyVorobyev/vision-guidance/issues/158) |
| F50 | The edge tracker reports a valid edge when its window has passed a corner (284 of 1,728 sides in two real images). | perception | ✱ | [#168](https://github.com/VitalyVorobyev/vision-guidance/issues/168) |
| F51 | Use the labelled calibration covariance on every path that reads a calibration sigma, add a source for the table height, and find out why DS8 is too cautious (NEES 0.161; 0.189 with the full robot covariance). ADR 0021, step 5; step 1 is done. | core | ✱ | [#169](https://github.com/VitalyVorobyev/vision-guidance/issues/169) |
| H82 | The snowflake pose has a constant error of 0.53 mm and 0.42° that its covariance does not contain. | perception | ✱ | [#246](https://github.com/VitalyVorobyev/vision-guidance/issues/246) |
| H130 | Some settings are still limited in silence, and two messages about settings are not exact. | eval | | [#337](https://github.com/VitalyVorobyev/vision-guidance/issues/337) |
| H131 | Without WebGL the whole Studio goes blank, not only the 3D view. | web | | [#339](https://github.com/VitalyVorobyev/vision-guidance/issues/339) |
| F52 | The contour follower loses parts that move at constant speed: 11 of 30 new scenes stop, 7 of them L-brackets. | control | ✱ | [#170](https://github.com/VitalyVorobyev/vision-guidance/issues/170) |
| F53 | Compare BoundMPC with a nominal controller slowed to the same average speed. | eval |  | [#171](https://github.com/VitalyVorobyev/vision-guidance/issues/171) |
| F70 | Let a scenario require a checked stereo rig. | eval |  | [#259](https://github.com/VitalyVorobyev/vision-guidance/issues/259) |
| F64 | Calibrate inside the simulated cell, then guide. | core |  | [#203](https://github.com/VitalyVorobyev/vision-guidance/issues/203) |
| F65 | Error budget for a cell. | eval |  | [#205](https://github.com/VitalyVorobyev/vision-guidance/issues/205) |

## M9 Motion

| ID | Item | Area | ✱ | Issue |
|---|---|---|---|---|
| F45 | Joint position and acceleration limits exist only in the simulated actuator. The resolver ignores them and stops in one tick. | control | ✱ | [#155](https://github.com/VitalyVorobyev/vision-guidance/issues/155) |
| F58 | Approach, process and retract segments. | control |  | [#198](https://github.com/VitalyVorobyev/vision-guidance/issues/198) |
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
