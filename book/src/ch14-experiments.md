# Experiments catalogue

The repository has 52 scenario presets (`vg-cli list`). 30 are *showcases*, listed in
the Studio: practical guidance tasks. 22 are *regression presets*, hidden from the
Studio: baselines, ablations, stress cases and three seams that the follower does not solve yet. `vg-cli regress` runs every preset and
compares the results with a committed baseline.

| Family | Task | Showcases | Regression presets |
|---|---|---:|---:|
| E0 | analytical basics | 0 | 5 |
| E1 | a line from the overhead camera | 1 | 0 |
| E2 | unknown outlines | 1 | 1 |
| E3 | moving parts and recovery | 3 | 1 |
| E4 | outline following with the wrist camera | 2 | 6 |
| E5 | seam following with a laser line | 6 | 5 |
| E6 | acquisition from a coarse prior | 0 | 2 |
| G1 | pose reach with four guidance laws | 3 | 2 |
| G7 | detecting and following 3D parts | 9 | 0 |
| G8 | a static camera guides the robot | 5 | 0 |

This catalogue says for each preset what it is for, how it is set up, the command that
runs it, its pass criterion (the *gate*), and the measured result with its evidence tier,
seed and number of trials. One further entry is the offline study of learned models, which
is not a scenario.

Conventions:

- `vg-cli …` stands for `cargo run --release -p vg-cli -- …`, run from the repository
  root.
- All scenarios use a time step of 10 ms and, unless stated, a 25 Hz camera.
- Results are from release builds. The longer tables, with every column, are in
  `docs/dev/results/`, one file per family.
- Tier B results use the lit cell model of chapter 4 unless stated.
- A gate is the criterion the scenario's `success` flag reports. Passing a gate is a
  statement about one seeded simulation.

## E0: analytical basics (tier A)

The E0 scenarios use the simplest target: four points at the corners of an 80 mm
square on the table, or a straight edge.

### `e0_pbvs_converge`

| | |
|---|---|
| **Goal** | Position-based servoing brings the camera to a pose 0.35 m above a four-point target |
| **Setup** | Start offset (35, −25, 40) mm and 12° from the goal; pixel noise 0.15 px; no delay |
| **Command** | `vg-cli run e0_pbvs_converge` |
| **Gate** | final position error ≤ 0.5 mm |
| **Result** | final error 0.040 mm; minimum manipulability 0.077; 3.7 % saturated steps. **Tier A, seed 101, one run** of 3 s |
| **Used in** | chapters 1 and 3 |

### `e0_ibvs_converge`

| | |
|---|---|
| **Goal** | Image-based servoing on the same target, from the same start offset |
| **Setup** | As above; IBVS with constant depth 0.35 m, gain 2.2 s⁻¹, damping 0.06 |
| **Command** | `vg-cli run e0_ibvs_converge` |
| **Gate** | final position error ≤ 0.8 mm |
| **Result** | final error 0.483 mm; 3.1 % saturated steps. **Tier A, seed 102, one run** of 4.2 s |
| **Note** | The larger error and looser gate against PBVS are the noise sensitivity analysed in chapter 5 (result 1) |

### `e0_line_follow_disturbance`

| | |
|---|---|
| **Goal** | Follow a straight edge; at 1.4 s the edge jumps by 6 mm and 2.5° |
| **Setup** | 20 ms measurement delay; compared against an open-loop baseline that executes the initially planned path |
| **Command** | `vg-cli compare e0_line_follow_disturbance e0_line_follow_disturbance --baseline-controller open_loop_baseline` |
| **Gate** | cross-track RMS ≤ 1.6 mm, yaw RMS ≤ 1.5° and tilt RMS ≤ 1.5° |
| **Result** | closed loop: cross-track RMS 1.343 mm, final error 0.011 mm (pass). Open loop, not gated: RMS 5.896 mm, final error 9.526 mm. **Tier A, seed 103, one run each** of 3.6 s |
| **Used in** | chapter 1 |

### `e0_calibration_mismatch`

| | |
|---|---|
| **Goal** | Quantify the tool-position bias caused by a wrong hand-eye transform in a tool-centred task |
| **Setup** | Edge following; true camera 3 mm sideways and 1.5° rotated relative to the assumed hand-eye transform |
| **Command** | `vg-cli run e0_calibration_mismatch` |
| **Gate** | cross-track RMS ≤ 5.0 mm, yaw RMS ≤ 3.0° and tilt RMS ≤ 3.0° (deliberately loose: the scenario measures a bias) |
| **Result** | constant cross-track error 3.28 mm (RMS 3.281, max 3.325) and yaw error 1.49°; NEES 197 where 1 would be consistent, so the reported uncertainty does not contain the error. **Tier A, seed 104, one run** of 3 s |
| **Used in** | chapter 2 |

### `e0_lost_observation_stop`

| | |
|---|---|
| **Goal** | Check the hold-then-stop policy when the camera stops delivering frames |
| **Setup** | Edge following; all frames dropped from 0.8 s on |
| **Command** | `vg-cli run e0_lost_observation_stop --out log.json` |
| **Gate** | the run ends in a latched `Stopped` state |
| **Result** | `hold` from 0.80 s, `stopped` from 1.30 s (0.50 s later), read from `steps[i].command.status`. **Tier A, seed 105, one run** of 2.5 s |
| **Used in** | chapter 1, exercise 1 |

## G1: pose reach with four guidance laws (tiers A and B)

Common setup (chapter 5): an L-bracket of 80 × 60 mm lies at a random pose within
±30 mm and ±30°; the goal is the camera 0.30 m above the part origin, looking straight
down; the start pose is the goal plus a random offset, redrawn until the part is fully
visible and the pose is reachable. Success is a final pose within **1.0 mm and 0.5°**
of the true goal after 5 s (8 s for the wide start box). Laws: `look_then_move`,
`pbvs`, `ibvs`, `hybrid_2_5d`; the option `--estimator` adds the target pose filter.

Commands:

```bash
vg-cli run <scenario> --law <law> [--estimator] [--seed N] [--delay-ms D]
vg-cli pose-reach-mc <scenario> --trials N [--base-seed 1000] [--out report.json]
```

Monte Carlo trial $k$ uses seed base $+\,k$ for every law.

### `g1_pose_reach_reference` — tier A

| | |
|---|---|
| **Goal** | Isolate the control laws from perception: exact projections of the six corners with independent 0.15 px noise |
| **Start box** | ±35 mm lateral, 0 to +60 mm along the axis, ±25° about the axis, ±6° tilt |
| **Monte Carlo** | `vg-cli pose-reach-mc g1_pose_reach_reference --trials 200` |
| **Result (N = 200, base seed 1000)** | look-then-move 200/200; PBVS 200/200; IBVS 112/200; hybrid 66/200; IBVS + filter 200/200; hybrid + filter 200/200 |
| **Single run (seed 701)** | final error: look-then-move 0.061 mm, PBVS 0.002 mm, IBVS 0.918 mm, hybrid 1.004 mm (fails), IBVS + filter 0.002 mm |
| **Finding** | unfiltered image-space laws are noise-limited near the tolerance |

### `g1_pose_reach_nominal` — tier B

| | |
|---|---|
| **Goal** | The same task with the part pose measured from rendered images |
| **Monte Carlo** | `vg-cli pose-reach-mc g1_pose_reach_nominal --trials 50` |
| **Result (N = 50, base seed 1000)** | every law 50/50; final error p50 0.019–0.027 mm (pose-based and filtered), 0.333 mm (unfiltered IBVS and hybrid) |
| **Single run (seed 702, PBVS)** | final error 0.025 mm, converged at 1.77 s; part-pose measurement error over the run 0.022 mm / 0.020° RMS (125 images) |
| **Used in** | chapters 4 and 5 |

### `g1_pose_reach_calib_mismatch` — tier B

| | |
|---|---|
| **Goal** | Separate the laws by their dependence on the hand-eye transform |
| **Setup** | True camera displaced by (2.0, −1.5, 3.0) mm and 1.0° about the optical axis |
| **Monte Carlo** | `vg-cli pose-reach-mc g1_pose_reach_calib_mismatch --trials 50` |
| **Result (N = 50, base seed 1000)** | IBVS 50/50 and hybrid 50/50 (p50 0.338 mm); look-then-move 0/50 (p50 3.095 mm); PBVS 0/50 (3.000 mm); IBVS + filter 0/50 and hybrid + filter 0/50 (3.000 mm) |
| **Single run (seed 703)** | PBVS 3.000 mm (fails); IBVS 0.336 mm; first part-pose measurement off by 2.103 mm / 1.005° |
| **Finding** | image-based laws reject this error; pose-based laws and the pose filter inherit the stand-off component in full. On rendered images no law rejects a tilt: with 1° instead of this error IBVS ends 5.26 mm and 1.0° off, like PBVS. With corners measured directly in the image, IBVS and the hybrid law do (chapter 5). The goal is a camera pose, and the camera is scored. For a goal in part coordinates the tool would miss by 3.67 mm with IBVS and 2.55 mm with PBVS (seed 703, not scored) |

### `g1_pose_reach_wide_start` — tier A

| | |
|---|---|
| **Goal** | Find where each law stops converging |
| **Start box** | ±60 mm lateral, −40 to +120 mm along the axis, ±170° about the axis, ±12° tilt; 8 s runs |
| **Monte Carlo** | `vg-cli pose-reach-mc g1_pose_reach_wide_start --trials 200` |
| **Result (N = 200, base seed 1000)** | look-then-move 200/200; PBVS 184/200; PBVS + filter 192/200; IBVS 101/200; IBVS + filter 170/200; hybrid 65/200; hybrid + filter 200/200 |
| **Single runs** | seed 1004 with `--law ibvs --estimator`: succeeds after retreating 135 mm (path 258.6 mm). Seed 1109, same law: part leaves the image, singularity guard, latched stop 553 mm from the goal |
| **Finding** | IBVS fails by camera retreat above about 130° of rotation; PBVS can lose the part from view; the filtered hybrid law covers the whole box |

### `g1_pose_reach_latency` — tier B

| | |
|---|---|
| **Goal** | Effect of measurement delay on each law |
| **Setup** | Staged latency: 4 ms exposure, 8 ms readout, 100 ± 20 ms processing, 8 ms transport; about 118 ms from exposure to arrival |
| **Monte Carlo** | `vg-cli pose-reach-mc g1_pose_reach_latency --trials 50` |
| **Result (N = 50, base seed 1000)** | every law 50/50; time to converge p50: PBVS 1.70 s, IBVS 1.09 s, hybrid 0.93 s, IBVS + filter 1.76 s |
| **Delay probe** | `vg-cli run g1_pose_reach_nominal --law ibvs --delay-ms D` (tier B, seed 702, one run each): 160 ms succeeds (0.329 mm); 240 ms stops 63.8 mm away, after 0.5 s of holding; 320 ms stops 0.5 s after the start without moving. The cause is the 0.25 s staleness threshold, see chapters 5 and 8 |

The complete tables are in `docs/dev/results/pose-reach.md`.

## G7: detecting and following 3D objects (tier B)

Chapter 13 describes the method. Every row is **tier B, one seed (the preset's)**, from
`vg-cli regress`; the follow error is scored at the workpiece, steady state from lock-on
plus 2 s (3 s for the cluttered presets). The wrist camera is 640 × 480 at 30 Hz. The NEES is
that of the 6-DoF pose and is not divided by its dimension: 6 would be consistent. Each
camera frame counts once.

### `g7_dome_conveyor_wobble`

| | |
|---|---|
| **Goal** | Detect the dome fixture from a cold start and hold the camera 0.32 m above it at 80° elevation while it rides a conveyor, turns and wobbles |
| **Setup** | 15 mm/s conveyor, 6°/s turntable, 4° wobble, 3 mm heave; 10 s; seed 771 |
| **Command** | `vg-cli run g7_dome_conveyor_wobble` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 1.0 mm / 0.6° RMS and ≤ 2.0 mm / 1.0° p95; estimate ≤ 0.8 mm / 0.4° RMS; lost frames ≤ 2 %; no symmetry flip, no stop, no field-of-view exit |
| **Result** | follow 0.213 mm / 0.231° RMS (p95 0.394 mm); estimate 0.134 mm / 0.148°; NEES 0.81; lock at 0.0 s; 0 lost, 0 exits. **Tier B, seed 771, one run** |
| **Known defects** | The image is drawn from the model the tracker matches, so the figures overstate a real camera. The tracker has a cast-shadow bias below about 72° elevation; the goal looks down at 80° |
| **Used in** | chapters 5 and 13 |

### `g7_snowflake_turntable_tilt`

| | |
|---|---|
| **Goal** | Follow a thin, nearly six-fold symmetric part without jumping to a neighbouring arm |
| **Setup** | `bead_snowflake` on a 20°/s turntable with an 8° wobble; 10 s; seed 772 |
| **Command** | `vg-cli run g7_snowflake_turntable_tilt` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 1.5 mm / 1.2° RMS; estimate ≤ 1.0 mm / 1.0°; lost frames ≤ 2 %; no symmetry flip, no stop, no exit |
| **Result** | follow 0.570 mm / 0.481° RMS (p95 0.713 mm); estimate 0.524 mm / 0.413°; NEES 7.55; 0 symmetry flips. **Tier B, seed 772, one run** |
| **Known defects** | The pose is distinguished from its five near-symmetric copies only by a short tip. Same tier B caveat as above |
| **Used in** | chapter 13 |

### `g7_occlusion_reacquire`

| | |
|---|---|
| **Goal** | Coast briefly, then hold, when the part disappears, and re-acquire it without a false lock |
| **Setup** | the dome on its conveyor; an occluder covers 60 % of the image from 4.0 s to 4.6 s; 8 s; seed 773 |
| **Command** | `vg-cli run g7_occlusion_reacquire` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 1.0 mm / 0.6° RMS; re-acquisition ≤ 0.5 s after the occluder leaves; no symmetry flip; never stopped |
| **Result** | follow 0.527 mm / 0.286° RMS (p95 1.174 mm); NEES 1.59; 18 lost frames during the occluder, re-acquired on the first clear frame, coasted at most 0.62 s, no false lock. **Tier B, seed 773, one run** |
| **Known defects** | One occluder shape, one position; the part is the only object in view, so re-acquisition does not face a lookalike |
| **Used in** | chapter 13 |

### `g7_dome_fast_motion`

| | |
|---|---|
| **Goal** | Show the limit of following: four times the nominal speed, carried by feedforward |
| **Setup** | 60 mm/s conveyor, 30°/s turntable; 4 s; seed 774 |
| **Command** | `vg-cli run g7_dome_fast_motion` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 2.0 mm / 1.0° RMS; no symmetry flip; no field-of-view exit |
| **Result** | follow 0.401 mm / 0.207° RMS (p95 0.610 mm); NEES 1.69; 0 exits. **Tier B, seed 774, one run** |
| **Known defects** | A kinematic robot (chapter 3): real servo dynamics would lag more |
| **Used in** | chapter 13 |

### `g7_housing_turntable`

| | |
|---|---|
| **Goal** | Track a part known only as an imported triangle mesh, whose smooth outline has no crease edges |
| **Setup** | `turned_housing` (a deliberately messy STL imported by `scripts/import_workpiece_mesh.py`); 10 mm/s, 10°/s, 4° wobble; 0.45 m stand-off; 10 s; seed 775. The image is drawn from a finer, smooth-shaded 24k-triangle mesh than the 4,000-triangle tracker mesh |
| **Command** | `vg-cli run g7_housing_turntable` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 1.0 mm / 0.6° RMS; estimate ≤ 0.8 mm / 0.4°; lost frames ≤ 2 %; no symmetry flip, no stop, no exit |
| **Result** | follow 0.206 mm / 0.199° RMS (p95 0.405 mm); estimate 0.157 mm / 0.059°; NEES 0.33; 0 lost. **Tier B, seed 775, one run**. Cold start: see the study below |
| **Known defects** | Same geometry draws and is matched; the model tolerance is 33 µm, so the decimation error is small here |
| **Used in** | chapter 13 |

### `g7_housing_turntable_photometric`

| | |
|---|---|
| **Goal** | The same imported part as machined metal: specular reflections of the panel, the part's own shadows and a real sensor |
| **Setup** | `g7_housing_turntable` with `Shading::Photometric`: machined aluminium BRDF (energy-conserving), matte ceramic table, overhead panel (16 samples with widened disks, per-light shadow maps), 0.4 ms exposure, f/4 focused at 0.45 m, EMVA 1288 readout; seed 775 |
| **Command** | `vg-cli run g7_housing_turntable_photometric`; paired study `vg-cli study g7-photometric --seeds 12` |
| **Gate** | as `g7_housing_turntable` |
| **Result** | follow 0.173 mm / 0.204° RMS (p95 0.343 mm); estimate 0.109 mm / 0.078°; NEES 0.26; 0 lost. **Tier B, seed 775, one run**. Paired with the lit twin (N = 12, expectation stated first): follow 0.222 vs 0.232 mm (sign p = 0.15), estimate 0.112 mm / 0.079° vs 0.158 mm / 0.057° (position better and rotation worse in 12/12 pairs, p = 0.0005 each), 0 lost frames in either arm. The position gain is confounded: the lit model with the same lens PSF reaches 0.141 mm / 0.088°, with the photometric noise level 0.158 mm (unchanged); the rest is unexplained |
| **Known defects** | At the photometric default exposure (2 ms) the part is never acquired (clipped faces); the panel is 16 point samples with widened highlights, not an area light; no interreflection; one PSF per frame |
| **Used in** | chapter 4 |

### `g7_clutter_classical`, `g7_clutter_proposals`, `g7_clutter_learned`

| | |
|---|---|
| **Goal** | Survey a cluttered plate, understand which part is the target, then detect, track and follow it. The three presets differ only in the source of proposals: none (a classical survey-wide search), simulated truth-derived boxes, or frozen output of SAM 2.1 + DINOv3 |
| **Setup** | the dome anywhere in a 160 × 90 mm region of a plate that wobbles 3° and heaves 2 mm; distractors: a same-geometry twin with a brighter finish, a 0.85-scale dome and a bead snowflake on their own plates; survey from 0.55 m; 5 s (6 s for the learned preset); seed 776 |
| **Command** | `vg-cli run g7_clutter_classical` (and `_proposals`, `_learned`) |
| **Gate** | lock-on ≤ 1.0 s (2.5 s learned); follow ≤ 1.5 mm / 1.0° RMS; no symmetry flip |
| **Result** | proposals: found correct (0.75 mm / 0.76° from the survey frame), lock at 0.23 s, follow 0.55 mm / 0.17° RMS (p95 1.16 mm), NEES 1.04, **pass**. Learned: lock at 1.71 s (proposer 1.6 s measured), follow 0.75 mm / 0.22° (p95 1.33 mm), NEES 1.58, **pass**. Classical: finds two equal parts and does not start, **fails by design**. **Tier B, seed 776, one run each** |
| **Known defects** | The classical preset is a negative result (identity cannot be read from geometry). The proposals are a simulation standing in for a model; the learned file is one real proposer's output on this one frame; the follower's dropout limit is raised to 2.5 s for it. The survey covers 338 × 254 mm of the table, not the whole table |
| **Used in** | chapter 13 |

### G7 studies (not scenario presets)

| Study | Command | Result |
|---|---|---|
| Feedforward | `vg-cli study g7-feedforward --seeds 30` | feedforward wins 30/30 (sign test p < 0.0001): follow RMS at the workpiece 0.247 mm against 7.588 mm without. **Tier B, N = 30 paired seeds** (base 771) |
| Cold start | `vg-cli g7-cold-start <scenario> --trials 2000 --base-seed 2200000` | snowflake 1,994 accepted / 6 ambiguous; dome 1,998 / 2; housing 1,999 / 1; none more than 3 mm or 5° off, one-sided 95 % bound 0.14 % per part. The part must be in view: with 0.6 to 0.75 of it in the image 5 of 978 started. **Tier B, N = 2,000 per part**, pre-registered |
| Real robot errors | `vg-cli study g7-realistic --seeds 20` | with latency, servo lag and the errors of two real arms: follow RMS 0.38 to 0.42 mm (ideal 0.22 to 0.23 mm); position in the robot frame off by 1.2 mm (KUKA) and 3.7 mm (DS8). **Tier B, N = 20 per arm**, pre-registered |
| Scene study | `vg-cli g7-scene-study --design identity --scenes 600 --base-seed 2600000`, without the twin `--drop-twins` | classical search right on 27/600 with a brighter twin in view (573 ambiguous, 0 wrong object) and 591/600 without; with the full appearance check 594/600 and 595/600. **Tier B, N = 600**, pre-registered |
| Scene identity study | `vg-cli g7-scene-study --design identity --scenes 400 --split heldout --threads 1` | classical + appearance check 196/200, 198/200 and 199/200 (brighter twin, twins dropped, marked twin); all twelve gate tests of the learned proposers fail (smallest p = 0.50). **Tier B, N = 200 held-out per condition**, pre-registered |

## G8: a static camera guides the robot (tier B)

Chapter 13 ("A static camera guides the robot") describes the method. A static camera,
1920 × 1200 at 0.85 m and 70° elevation (3.21 px/mm at the part), sees the turned housing
on a fixture plate on the table at 15 Hz. It is the external camera of the cell
`ur5e-fixed-camera`, which these scenarios name. Every row is **tier B, one seed (the
preset's)**. "Measured" is the object pose at the last frame the camera saw it, against the
truth. "Hidden at the end" is scored on truth: at the last capture the robot at its true
joints hides more than 60 % of the true part's edge samples from the true camera.

### `g8_static_measure`

| | |
|---|---|
| **Goal** | Measure the part's 6-DoF frame from the static camera; the robot stays parked |
| **Setup** | housing at (18, −12) mm, 35° from the aim point; 3 s; seed 881 |
| **Command** | `vg-cli run g8_static_measure` |
| **Gate** | lock-on ≤ 1 s; measured pose ≤ 1.0 mm / 0.5° |
| **Result** | measured 0.056 mm / 0.009°; lock at 0.0 s. **Tier B, seed 881, one run** |
| **Known defects** | The image is drawn from the model the tracker matches; no calibration error in this preset |
| **Used in** | chapter 13 |

### `g8_static_guide`

| | |
|---|---|
| **Goal** | Guide a 100 mm tool on the flange to 40 mm above the part's top, aligned with its frame, from the static camera's measurement |
| **Setup** | as above; the arm passes through the view (up to 64 of about 300 edge samples masked as hidden by the predicted arm); 8 s; seed 882 |
| **Command** | `vg-cli run g8_static_guide` |
| **Gate** | measured pose ≤ 1.0 mm / 0.5°; final tool error ≤ 1.5 mm / 0.5° against the true goal |
| **Result** | final tool 0.157 mm / 0.022°; measured 0.138 mm / 0.020°; never blind (on truth either). The mask removed every sample the arm truly hid, and 47.0 % of what it removed was visible: the arm only grazes the view, so the margin is most of the mask. **Tier B, seed 882, one run** |
| **Known defects** | The robot model that predicts the occlusion is exact here |
| **Used in** | chapter 13 |

### `g8_static_guide_occluded`

| | |
|---|---|
| **Goal** | Guide a held 200 × 160 mm plate to 30 mm above the part; the plate hides the part as it arrives and the approach finishes blind |
| **Setup** | as above, plate on the flange; 8 s; seed 883 |
| **Command** | `vg-cli run g8_static_guide_occluded` |
| **Gate** | part hidden by the robot at the end (truth); measured pose ≤ 1.0 mm / 0.5°; final tool ≤ 1.5 mm / 0.5° |
| **Result** | blind from 2.6 s, 68 % of the captures after lock by the tracker's verdict, 64 % by truth; final tool 0.323 mm / 0.071° with the part hidden; measured 0.120 mm / 0.019°; the mask removed 100 % of the samples the true robot hid, and 12.4 % of what it removed was in fact visible. **Tier B, seed 883, one run**. Study below |
| **Known defects** | Coasting drifts about 0.2 mm over 5 s (the filter's velocity estimate is not exactly zero) |
| **Used in** | chapter 13 |

### `g8_static_guide_calib_error`

| | |
|---|---|
| **Goal** | Show what an eye-to-hand calibration error costs: the camera is 0.92 mm and 0.047° from where its calibration says |
| **Setup** | as `g8_static_guide_occluded`; seed 884 |
| **Command** | `vg-cli run g8_static_guide_calib_error` |
| **Gate** | final tool ≤ 1.5 mm with the part hidden |
| **Result** | final tool 1.310 mm / 0.145°; measured 1.153 mm / 0.070°: the calibration error, not perception, sets the result. **Tier B, seed 884, one run** |
| **Known defects** | One error vector (1 to 2σ of the declared uncertainty per axis). The covariance is not judged: the NEES of 155 and the coverage of 0 % in the summary are the filter's alone. With the declared calibration uncertainty the position NEES is 9.1 (3 values) and the pose NEES 13.4 (6 values), and one run cannot tell whether that is right |
| **Used in** | chapter 13 |

### `g8_static_guide_joint_error`

| | |
|---|---|
| **Goal** | Make the occlusion prediction wrong the way a real arm's is: the encoder angles that predict the robot are not the angles the robot is drawn at |
| **Setup** | as `g8_static_guide_occluded`, plus a hidden bias of 5 mrad on every joint (alternating signs) and 0.2 mrad (1σ) of per-step repeatability; seed 885 |
| **Command** | `vg-cli run g8_static_guide_joint_error` |
| **Gate** | measured pose ≤ 1.0 mm / 0.5°; part hidden by the robot at the end (truth); final tool ≤ 1.5 mm / 0.5° without the effect of the declared joint error. The full error is reported |
| **Result** | measured 0.123 mm / 0.019°; the mask removed 99.8 % of the samples the true robot hid and 15.6 % of what it removed was visible (12.4 % without the bias); blind 68 % of the captures after lock (truth 63 %); hidden at the end. Final tool 3.699 mm / 0.694°: the joint bias moves the tool, and the static camera does not see the tool. Without the effect of the bias 0.333 mm / 0.074°. **Tier B, seed 885, one run** |
| **Known defects** | One bias vector. The Studio redraws the arm at the encoder angles, so it shows the predicted robot, not the drawn one |
| **Used in** | chapter 13 |

### G8 study (not a scenario preset)

| Study | Command | Result |
|---|---|---|
| Static-camera guidance | `vg-cli g8-study g8_static_guide_occluded --trials 50 --base-seed 8800` | object position RMS 0.656 mm, rotation RMS 0.045°; 0/50 confidently wrong cold starts (one-sided 95 % bound 5.1 %); mean position NEES 2.91 (3 would be consistent); part hidden at the end 50/50; final tool error p95 1.093 mm (RMS 0.712, max 1.407) with the part hidden. All six gates pass. **Tier B, N = 50**, placement ±50 mm and any yaw, camera calibration error drawn per trial (σ 0.3 mm, 0.02°), limits fixed before the run (ADR 0018); mask recall 99.98 %, false-mask fraction 11.6 % |
| Without the mask (ablation) | the same with `--no-mask` | all six gates pass; paired with the main arm by seed (`vg-cli g8-compare`), final tool error −0.011 mm (95 % CI −0.029 to +0.007 mm; sign test p = 0.89): no detectable effect; measured object position +0.004 mm (95 % CI −0.001 to +0.008 mm), worse without the mask in 33 of 50 trials (sign test p = 0.033, 0.066 after a Bonferroni correction for the two outcomes): a few micrometres at most, not shown at this N; the tracker never reports blind (0/50). **Tier B, N = 50**, same seeds |
| Joint error | the same with `--joint-bias-mrad 5` | measured object RMS 0.656 mm (unchanged); mask recall 99.99 %, false-mask 11.9 %; hidden at the end 50/50; final tool p95 6.505 mm (not gated: the joint error moves the tool). **Tier B, N = 50**, same seeds, ±5 mrad per joint drawn per trial |
| No calibration error | the same with `--no-calibration-error` | object position RMS 0.204 mm; final tool p95 0.580 mm; reported NEES 0.42 (the declared calibration term with no error drawn), filter-only NEES 5.19 (3 would be consistent). Not gated. **Tier B, N = 50**, same seeds |

## E1: a straight line from the overhead camera (tier B)

### `e1_external_line_open_loop`

| | |
|---|---|
| **Goal** | Measure one straight edge in a single overhead image and follow it without further feedback |
| **Setup** | Bar of 220 × 48 mm at (10, −14) mm, 16°; LSD-like line detector, longest segment ≥ 30 px, lifted to the assumed table; 51 waypoints over the middle 76 % of the segment; open-loop execution; static scene |
| **Command** | `vg-cli run e1_external_line_open_loop` |
| **Gate** | cross-track RMS ≤ 0.5 mm, yaw RMS ≤ 1.5°, tilt RMS ≤ 1.5° and at least 80 % of the path |
| **Result** | cross-track RMS 0.052 mm, maximum 0.148 mm; yaw RMS 0.004°; 99.3 % of the path. **Tier B, seed 201, one run** of 3.8 s |
| **Note** | The bar has two equally long edges. Either may be followed, and the error counts to the nearest one (chapter 6) |
| **Used in** | chapter 6 |

## E2: unknown outlines (tier B)

### `e2_unknown_contour_suite` (command `e2-suite`)

| | |
|---|---|
| **Goal** | Extract a closed outline of unknown shape to subpixel accuracy; report holes, distractors and offset defects |
| **Setup** | Four shapes (kidney, L-bracket, plate with hole, plate with a smaller distractor), one overhead image each; Otsu threshold, boundary tracing, RDP, two-pass `EdgeTracker`, lift to the table |
| **Command** | `vg-cli e2-suite` |
| **Gate** | every shape: refined RMS ≤ 0.25 mm and smaller than the staircase RMS |
| **Result** | staircase RMS 0.349 / 0.371 / 0.374 / 0.366 mm; refined RMS 0.047 / 0.053 / 0.053 / 0.056 mm; refined maximum 0.135 / 0.205 / 0.169 / 0.150 mm. One hole found, one distractor ignored. **Tier B, seed 202, one image per shape** |
| **Note** | `vg-cli run e2_unknown_contour_suite` is another run: it follows a path 3 mm inside the kidney outline, 0.391 mm RMS, yaw 2.18°, and does not check the four shapes. An inward offset of 40 mm, larger than the parts allow, is reported as a defect on all four shapes |
| **Used in** | chapter 6 |

### `e2_hybrid_textured_ablation` (command `e2-hybrid`)

| | |
|---|---|
| **Goal** | Show that a coarse region prior followed by subpixel refinement yields a usable outline on a textured scene where thresholding fails |
| **Setup** | Kidney on a textured background (edge blur 0.34 mm, noise 6.5 grey levels, texture 14/22 grey levels) with a distractor; **simulated** prior: a polygon derived from ground truth, perturbed by 3.6 px bias, 3.0 px jitter and 2.2 px wobble; two-pass refinement; open-loop execution of the result |
| **Command** | `vg-cli e2-hybrid`; single run: `vg-cli run e2_hybrid_textured_ablation` |
| **Gate** | cross-track RMS ≤ 0.55 mm, yaw RMS ≤ 3.0° and tilt RMS ≤ 3.0°; the `e2-hybrid` command also requires the refined run to beat the unrefined one by at least 2.5× |
| **Result** | acquisition error: threshold 94.5 mm (wrong object), prior + refinement 0.434 mm. Execution: unrefined prior 1.414 mm RMS (max 2.917), refined 0.492 mm RMS (max 0.575), ratio 2.88; yaw RMS 2.95°. The frozen-file variant is identical. **Tier B, seed 203, one run each** of 3.2 s |
| **Note** | No learned model is involved in this scenario (real models are compared in the last entry below). The prior cannot select the wrong object, by construction; the threshold row and the prior row are therefore not a comparison of two methods on equal terms. The yaw result is 0.05° inside its gate |
| **Used in** | chapters 6 and 11 |

## E3: moving parts and recovery (tier B)

### `e3_dynamic_constant_velocity`

| | |
|---|---|
| **Goal** | Follow the outline of a part that moves at constant velocity, with delayed measurements |
| **Setup** | Kidney moving at (8, −5) mm/s and 1.5°/s; 25 Hz camera, 40 ms delay; travel speed 38 mm/s; edge-state estimator on |
| **Command** | `vg-cli run e3_dynamic_constant_velocity`; without the estimator: add `--estimator off` |
| **Gate** | cross-track RMS ≤ 1.2 mm, yaw RMS ≤ 3.0° and tilt RMS ≤ 3.0° |
| **Result** | with estimator 0.121 mm RMS (maximum 0.549 mm, yaw 0.86°), without 0.876 mm (yaw 0.73°). **Tier B, seed 301**, 4.5 s. Study on the same part, 10 noise seeds: better on 10/10 ($p = 0.002$). With a new part, pose and motion per seed (N = 30): 11 runs stop with the estimator and 22 without, mostly on parts with corners. Better on 13 of 13 decided pairs, where a run that stops or covers too little loses to a scored one; the mean errors, 0.268 and 1.446 mm, are over 13 and 5 scored runs and are not a paired comparison |
| **Note** | In the Studio: *Compare*, preset "E3: Delayed vs Delay Filter" |
| **Used in** | chapter 8 |

### `e3_dynamic_sinusoidal`

| | |
|---|---|
| **Goal** | The same with an oscillating part and jittering delay |
| **Setup** | Sinusoidal motion, 6.5 mm amplitude at 0.35 Hz; delay 35 ± 8 ms; estimator on |
| **Command** | `vg-cli run e3_dynamic_sinusoidal --estimator on\|off` |
| **Gate** | cross-track RMS ≤ 1.5 mm, yaw RMS ≤ 3.2° and tilt RMS ≤ 3.2° |
| **Result** | with estimator 0.359 mm RMS (maximum 0.932 mm, yaw 2.81°), without 1.446 mm (yaw 2.96°). **Tier B, seed 302**. With a new part, pose and motion per seed (N = 30): better on 30/30; mean 0.392 mm (30 runs) and 1.349 mm (29 runs; one run without the estimator has no score and counts as lost) |
| **Used in** | chapter 8 |

### `e3_multirate_occlusion_recovery`

| | |
|---|---|
| **Goal** | Survive an occlusion of the wrist camera during which the part jumps, using slow global re-localisation |
| **Setup** | Occlusion 0.85–1.35 s; the part jumps by 21.3 mm and 12° at 1.05 s; overhead shape matching at 4 Hz with 80 ms delay, checked against a live wrist image; estimator on; the robot may hold for 1.2 s before it stops |
| **Command** | `vg-cli run e3_multirate_occlusion_recovery` |
| **Gate** | cross-track RMS ≤ 7.5 mm, yaw RMS ≤ 6.0° and tilt RMS ≤ 3.5° over the whole run, including the time the robot cannot see |
| **Result** | 5.426 mm RMS over the whole run, yaw 3.54°; the global proposal is accepted at 1.59 s; from 2.2 s on 0.047 mm and 2.25° RMS. **Tier B, seed 303, one run** of 4.0 s |
| **Used in** | chapter 10 |

### `e3_false_proposal_rejection`

| | |
|---|---|
| **Goal** | A wrong global proposal with a high score must not be accepted |
| **Setup** | The E4 run with re-localisation at 3 Hz and an injected false proposal: (28, −22) mm, 25°, claimed score 0.91; estimator on |
| **Command** | `vg-cli run e3_false_proposal_rejection` |
| **Gate** | cross-track and yaw gates of E4; any accepted injected proposal fails the run |
| **Result** | no injected proposal accepted; 0.364 mm RMS (p95 0.564 mm), yaw 2.36°. **Tier B, seed 304, one run** of 4.5 s |
| **Note** | One kind of false proposal, far from the truth. A false proposal close to a real edge is not tested |
| **Used in** | chapter 10 |

## E4: following an outline with the wrist camera (tier B)

All E4 scenarios use the kidney outline at (6, −5) mm and 12°, acquired once from the
overhead camera, a 20 Hz wrist camera and a travel speed of 40 mm/s.

### `e4_eye_in_hand_contour_follow`

| | |
|---|---|
| **Goal** | Closed-loop contour following through a step disturbance of the part |
| **Setup** | Step of 4.5 mm and 2° at 2.0 s; 15 ms delay |
| **Command** | `vg-cli run e4_eye_in_hand_contour_follow` |
| **Gate** | cross-track RMS ≤ 1.0 mm, yaw RMS ≤ 3.5° and tilt RMS ≤ 3.5° |
| **Result** | 0.476 mm RMS, maximum 2.747 mm, final 0.236 mm, yaw RMS 3.04°; usable observations 99.6 %. Three seeds from base seed 500 (`vg-cli bench`): mean 0.476 mm, all pass. Reported covariance: NEES 0.031, coverage 100 % (conservative). **Tier B, seed 401, one run** of 4.5 s |
| **Note** | Over ten seeds the yaw RMS averages 3.05°. With a scalar delay of 80 ms or more (`vg-cli sweep`) the yaw gate fails; at 40 ms it passes by 0.06° (chapter 8) |
| **Used in** | chapters 7, 8, 9 |

### `e4_open_loop_baseline`

| | |
|---|---|
| **Goal** | The same task without the wrist camera in the loop |
| **Setup** | As above; the path from the initial overhead image is executed open-loop |
| **Command** | `vg-cli compare e4_open_loop_baseline e4_eye_in_hand_contour_follow` |
| **Gate** | none of its own; the run is a reference |
| **Result** | 1.449 mm RMS, maximum and final 3.292 mm, yaw RMS 3.36°; closed loop better by a factor of 3.05. **Tier B, seed 401, one run** |
| **Used in** | chapter 7 |

### `e4_occlusion_hold_stop`

| | |
|---|---|
| **Goal** | On loss of the image the controller holds and then stops for good |
| **Setup** | Wrist image blanked from 0.8 s to the end; no estimator |
| **Command** | `vg-cli run e4_occlusion_hold_stop` |
| **Gate** | the controller must reach `Stopped`, after at least 2.5 % of the contour |
| **Result** | `Hold` from 0.82 s, `Stopped` from 1.32 s; usable observations 32.0 %; 0.214 mm RMS. **Tier B, seed 403, one run** of 2.5 s |
| **Used in** | chapter 10 |

### `e4_harsh_photometric`

| | |
|---|---|
| **Goal** | Tracking under poor image conditions |
| **Setup** | Background 78, part 136 grey levels; edge blur 0.34 mm; noise 4.5; texture 9/7 grey levels; two glare spots; motion blur; step disturbance as in E4 |
| **Command** | `vg-cli run e4_harsh_photometric`; three seeds: `vg-cli bench --tier photometric` |
| **Gate** | as E4 |
| **Result** | 0.474 mm RMS, maximum 2.823 mm, yaw 2.95° (**seed 404, one run**). Three seeds from base seed 500: mean 0.472 mm, worst maximum 2.838 mm, all pass. **Tier B** |
| **Note** | The conditions are fixed; no sweep finds where tracking fails |
| **Used in** | chapter 10 |

### `e4_servo_lag_burst_loss`

| | |
|---|---|
| **Goal** | Tracking with actuator lag, staged latency and burst loss of frames |
| **Setup** | Servo time constant 35 ms, command delay of 2 steps, joint repeatability noise; latency: exposure 8, readout 4, processing 18 ± 4, transport 3 ms; burst loss with entry probability 0.08 and recovery probability 0.5 |
| **Command** | `vg-cli run e4_servo_lag_burst_loss`; three seeds: `vg-cli bench --tier timing` |
| **Gate** | as E4 |
| **Result** | 0.603 mm RMS, maximum 3.020 mm, usable observations 86.0 %, mean observation age 53.7 ms, yaw 2.51° (**seed 405, one run**). Three seeds from base seed 500: mean 0.616 mm, usable 88.9 %, all pass. **Tier B** |
| **Used in** | chapters 8 and 10 |

### `e4_specular_glare` (regression preset)

| | |
|---|---|
| **Goal** | Follow a contour under directional specular glare with the camera held perpendicular; check that the reported covariance stays honest |
| **Setup** | Static part; three view-dependent specular spots (peak 220–360 grey levels, lobe 0.055 rad) on the path |
| **Command** | `vg-cli run e4_specular_glare`; with stereo: `vg-cli study stereo-glare --seeds 30` |
| **Gate** | cross-track RMS ≤ 0.90 mm, yaw RMS ≤ 10° and tilt RMS ≤ 3.5°; with stereo also the height of the tool, ≤ 0.90 mm RMS and at the end, counted from the end of the approach |
| **Result** | 0.735 mm RMS, yaw RMS 2.21°, NEES 0.809, lateral 95 % coverage 96.1 % (**tier B, seed 505, one run**). Two wrist cameras instead of one, with a new part, pose and glare per seed (N = 30): better on 30/30; mean 0.064 mm (30 runs) and 0.298 mm (27 runs; three runs with a single camera have no score and count as lost). These errors are across the path only. The glare also moves the measured height: with the height limit 24 of 30 stereo runs pass, and none of 30 on the fixed scene |
| **Used in** | chapters 9 and 10 |

### `e4_photometric_metallic_glare` and `e4_photometric_cross_polarized`

| | |
|---|---|
| **Goal** | A steel part under a light beside the camera lens, without and with crossed polarisers |
| **Setup** | Photometric image model with a coaxial light; otherwise as E4 |
| **Command** | `vg-cli run e4_photometric_metallic_glare`, `vg-cli run e4_photometric_cross_polarized` |
| **Gate** | without polarisers: the controller must stop; with them: cross-track RMS ≤ 0.55 mm, yaw RMS ≤ 4.0° and tilt RMS ≤ 3.5° |
| **Result** | without: the edge is never found and the robot stops. With: 0.483 mm RMS, yaw 2.90°. **Tier B, seeds 407 and 408, one run each**. With a new part and pose per seed (N = 20), no run starts without polarisers and all 20 do with them (0.340 mm) |
| **Used in** | chapter 4 |

## E5: seam following with a laser line (tier B)

All E5 scenarios render a laser stripe on a surface and follow the seam in six degrees of
freedom at 32 mm/s, with 20 Hz images and a laser sheet at 35° to the optical axis.
"Normal" is the angle between the viewing direction and the true surface normal, "yaw" the
rotation about that normal, away from the seam direction. The errors are measured at the
process point of the tool. The gate limits cross-track error,
stand-off and both angles, and requires 40 % of the seam.

| Scenario | Seed | Cross-track RMS (mm) | Stand-off RMS (mm) | Normal RMS (°) | Yaw RMS (°) | Gate (mm, mm, °) |
|---|---:|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 501 | 0.009 | 0.037 | 0.01 | 0.02 | 0.60, 0.60, 2.5 |
| `e5_curved_surface_seam` | 502 | 0.014 | 0.064 | 3.64 | 0.03 | 1.0, 1.0, 3.5: **fails** |
| `e5_laser_calib_mismatch` | 503 | 0.053 | 14.868 | 0.25 | 0.02 | 6.0, 1.0, 6.0: **fails** |
| `e5_lap_joint_laser` | 506 | 0.007 | 0.028 | 0.03 | 0.02 | 0.75, 0.75, 2.5 |
| `e5_fillet_corner_laser` | 507 | 0.007 | 0.014 | 0.00 | 0.02 | 0.85, 0.85, 3.0 |
| `e5_variable_gap_adaptive_speed` | 508 | 1.281 | 0.047 | 0.02 | 7.04 | 1.60, 0.95, 4.5: **fails** |
| `e5_blind_search_and_lock` | 509 | 0.695 | 0.089 | 0.07 | 2.48 | 0.80, 0.80, 3.0 |
| `e5_overhead_guided_laser_lock` | 510 | 0.113 | 0.032 | 0.11 | 0.24 | 0.90, 0.90, 3.5 |
| `e5_spatter_and_moving_seam` | 512 | 2.944 | 0.533 | 1.24 | 8.47 | 1.65, 1.0, 3.5: **fails** |

**Tier B, one run each** of 3 to 5 s. Command: `vg-cli run <scenario>`. Chapter 7 describes
the scenarios.

- **`e5_laser_calib_mismatch` fails on purpose.** The true laser plane is tilted by 1.5° and
  shifted by 2.2 mm from the assumed one. The tool holds the seam but settles 16.0 mm
  from the intended stand-off (14.9 mm RMS with the start, limit 1.0 mm). The loop cannot see the error, and the reported
  uncertainty does not contain it (NEES 564 where 1 would be consistent).
- **The curved seam fails its limit on the normal, 3.64° of 3.5°.** The tool does
  not turn for the first second, because the first 14 mm of seam get the camera's $x$ axis as
  their direction; there the tilt grows to 6.4°. Later it lags by 2.4 to 2.8°, because the
  normal is estimated from the seam already passed and there is no feedforward (chapter 7).
- **The variable gap and the moving seam fail their yaw limit**, the moving seam also its
  cross-track limit. The cause is a defect in the
  estimate of the seam direction. The first 14 mm of seam get the camera's $x$ axis as their
  direction, and the tool, 18 mm behind the stripe, steers by those samples until about 1.1 s.
  Later the points are treated as fixed, which is wrong when the seam moves sideways
  (chapter 7).
- **Two more results sit close to their limits.** The cross-track results of the variable gap
  and the blind search are 81 and 87 % of the gate.

### `e5_cross_sensor_calib_watchdog`

| | |
|---|---|
| **Goal** | Detect the wrong laser plane of `e5_laser_calib_mismatch` with the overhead camera |
| **Command** | `vg-cli run e5_cross_sensor_calib_watchdog` |
| **Gate** | the controller must reach `Stopped`, the check must report a calibration fault that exists, and it must be able to judge every reading |
| **Result** | median distance between predicted and seen stripe 5.50 px against a limit of 3 px; stops after 0.12 s. With the correct plane 0.50 px. **Tier B, seed 511, one run** |
| **Used in** | chapter 7 |

### `e5_grazing_ray_guard`

| | |
|---|---|
| **Goal** | Refuse to triangulate when viewing rays are nearly parallel to the laser sheet |
| **Setup** | the cell `ur5e-grazing-laser`, whose light sheet is almost parallel to the viewing rays |
| **Command** | `vg-cli run e5_grazing_ray_guard` |
| **Gate** | the controller must reach `Stopped` |
| **Result** | no valid observation at any step; `Hold` from the first step, `Stopped` at 0.50 s; the robot does not move. **Tier B, seed 504, one run** of 2.5 s |
| **Note** | The run never tracks, so it shows refusal from the start and not a transition from tracking into a grazing condition |
| **Used in** | chapters 7 and 10 |

## E6: acquisition from a coarse prior (tier B)

### `e6_prior_guided_acquisition_moved`

| | |
|---|---|
| **Goal** | Acquire and follow the outline of a plate that is not where it was expected |
| **Setup** | Plate moved by (18, −12) mm and 14°; simulated prior (perturbed ground truth) with two-pass refinement; path 2.5 mm inside the outline; closed-loop following with the wrist camera |
| **Command** | `vg-cli run e6_prior_guided_acquisition_moved` |
| **Gate** | cross-track RMS ≤ 0.55 mm, yaw RMS ≤ 4.0° and tilt RMS ≤ 3.5° |
| **Result** | 0.205 mm RMS (p95 0.372 mm), yaw 3.60°. **Tier B, seed 601, one run** of 3.5 s |
| **Used in** | chapters 6 and 11 |

### `e6_prior_guided_acquisition_scaled`

| | |
|---|---|
| **Goal** | The same for a plate of different proportions |
| **Setup** | Plate variant; prior replayed from a file written by the simulated provider |
| **Command** | `vg-cli run e6_prior_guided_acquisition_scaled` |
| **Gate** | cross-track RMS ≤ 0.60 mm, yaw RMS ≤ 4.0° and tilt RMS ≤ 3.5° |
| **Result** | 0.196 mm RMS (p95 0.310 mm), yaw 3.58°. **Tier B, seed 602, one run** of 3.5 s |
| **Used in** | chapters 6 and 11 |

**What E6 does and does not show.** The prior in both scenarios is derived from the
simulation's ground truth and always lies on the right object. The scenarios show that the
refinement stage of chapter 6 turns such a prior into a path good enough to start the
wrist-camera loop, which then follows a moved or differently shaped part to 0.18–0.20 mm.
They do not show that any model, learned or otherwise, can produce the prior; there is no
taught reference and no learned model in these runs.

## Replay of recorded images

| | |
|---|---|
| **Goal** | Exercise the replay dataset format |
| **Command** | `cargo test --release -p vg-eval --test replay -- --nocapture` |
| **Result** | 15 simulator frames written as PNG and replayed: 15 of 15 tracked, 0.179 mm RMS (**tier B, one run**) |
| **Note** | The images come from the simulator. No recorded sequence of a real camera exists (chapter 12) |
| **Used in** | chapter 12 |

## Offline study of learned models (tier B)

This is not one of the scenario presets. It is an acquisition study on single static
images, evaluated by its own command.

| | |
|---|---|
| **Goal** | Does a pretrained segmentation or feature model find the right part where classical acquisition fails, at equal accuracy after the common classical refinement? |
| **Setup** | 49 overhead images: the E2 cluttered frame and 16 each of `clutter`, `low_contrast` and `glare`; target kidney or L-bracket among 2–3 distractors. Development split 13 scenes, held-out split 36 (seeds 7004–7015, 7104–7115, 7204–7215). Models run offline on CPU and write frozen prior files: SAM 3 (`facebook/sam3` @ `3c879f39…`, SAM License), SAM 2.1 Hiera tiny (`facebook/sam2.1-hiera-tiny` @ `de431c40…`, Apache-2.0), DINOv3 ViT-S/16 (`facebook/dinov3-vits16-pretrain-lvd1689m` @ `114c1379…`, DINOv3 License). Operator input: one simulated click per scene, one phrase per part, or one teach image per part |
| **Command** | `vg-cli learned-eval --priors assets/priors/learned/l1_clutter --split heldout` (no model runs); as a test: `cargo test -p vg-studies --test l1_learned_priors` |
| **Gate** | written before the held-out run: failure = no contour or symmetric boundary RMS > 2.0 mm; a learned refined row passes with strictly fewer failures than the classical method given the same operator input, and mean RMS on common scenes at most 0.02 mm above it |
| **Result** | failures on 36 held-out scenes: plain Otsu baseline 28; flattened classical 11 with shape selection and 11 with a click (0/24 on clutter and low contrast, 11/12 on glare); SAM 2.1 tiny by click 3; SAM 3 by click 3; SAM 3 by text 7; DINOv3 then SAM 2.1 10; DINOv3 then classical component 15; DINOv3 alone 18. DINOv3 selected the right object in 29/36. Refined RMS on common scenes 0.117–0.119 mm for the learned rows, 0.19–0.21 mm for the comparators. **Tier B, N = 36, one image per scene** |
| **Known defects** | Four rows pass the gate; only the two click rows differ from their comparator beyond chance (sign test p = 0.021 and 0.008; text 0.29; DINOv3 then SAM 2.1 1.0), and the gate did not require significance. The learned advantage is confined to procedural glare, against a classical side with no glare remedy; matching the taught outline, tried later, fails on none of the 36 scenes (chapter 11). Two part shapes. The click is simulated from ground truth and declared as operator input. Acquisition only: nothing is closed-loop. The order "gate first, held-out run second" rests on time stamps, not on version history |
| **Used in** | chapter 11 |

## What these experiments do not establish

- **No hardware was moved by this code.** Every closed loop here runs in simulation.
- The presets are tier A and B. Physically rendered images (tier C) were used for replays and
  studies, and photographs from two real robot arms (tier R) for one offline study of
  pose measurement (chapter 12, `docs/dev/results/real-robot.md`).
- Plates of a few fixed shapes, 3 mm thick, and three 3D parts, on a plain lit table; one
  light in most scenes; four kinds of laser seam.
- A kinematic robot without dynamics.
- The studies are small. Their entries state the size, from three seeds (the benchmark) to
  200 trials (tier A pose reach, cold starts and scene studies).
- Single-run results are one seed each; they illustrate mechanisms and are not
  statistics. Several pass their gate by a small margin, as noted in the entries.
- No learned model runs inside a control loop in any preset. In the G7 presets, one (`g7_clutter_learned`)
  replays the frozen output of a real model, which can only name a region to search;
  the studies of learned models are offline.
