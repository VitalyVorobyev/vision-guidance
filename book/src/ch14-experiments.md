# Experiments catalogue

The repository has 52 scenario presets (`vg-cli list`). 33 are *showcases*, listed in
the Studio: practical guidance tasks. 19 are *regression presets*, hidden from the
Studio: baselines, gates, ablations and stress cases. The two tables below list the 38
presets that existed before the G7 and G8 families (19 showcases, 19 regression); the
nine G7 and five G8 presets are all showcases and have their own sections. `vg-cli regress` runs the gate of
every preset, showcase or regression, and compares the results with a committed
baseline.

| Category | Presets |
|---|---|
| Showcase (19) | `e1_external_line_open_loop`, `e2_unknown_contour_suite`, `e3_dynamic_constant_velocity`, `e3_dynamic_sinusoidal`, `e3_multirate_occlusion_recovery`, `e4_eye_in_hand_contour_follow`, `e4_photometric_cross_polarized`, nine E5 laser scenarios (`e5_tilted_plane_laser`, `e5_curved_surface_seam`, `e5_lap_joint_laser`, `e5_fillet_corner_laser`, `e5_variable_gap_adaptive_speed`, `e5_blind_search_and_lock`, `e5_overhead_guided_laser_lock`, `e5_cross_sensor_calib_watchdog`, `e5_spatter_and_moving_seam`), `g1_pose_reach_nominal`, `g1_pose_reach_calib_mismatch`, `g1_pose_reach_wide_start` |
| Regression (19) | the five E0 scenarios, `e2_hybrid_textured_ablation`, `e3_false_proposal_rejection`, `e4_open_loop_baseline`, `e4_occlusion_hold_stop`, `e4_harsh_photometric`, `e4_photometric_metallic_glare`, `e4_servo_lag_burst_loss`, `e4_specular_glare`, `e5_laser_calib_mismatch`, `e5_grazing_ray_guard`, the two E6 scenarios, `g1_pose_reach_reference`, `g1_pose_reach_latency` |

This catalogue describes 29 of them: what each is for, how it is set up, the command
that runs it, its pass criterion (the *gate*), the measured result with its evidence
tier, seed and number of trials, and its known defects. The photometric pair
`e4_photometric_{metallic_glare, cross_polarized}` and the seven E5 scenarios added
after the catalogue was written (lap joint, fillet corner, variable gap, blind search,
overhead-guided lock, cross-sensor watchdog, spatter with moving seam) are listed with
their measured numbers in `docs/dev/status.md`. Two scenarios that were removed are
noted at the end of E4. The nine G7 presets (added later) and the G7 studies have their
own section, and so do the five G8 static-camera presets added after them. One further entry, L1, is the offline study of learned priors, which is not
a scenario.

Conventions:

- `vg-cli …` stands for `cargo run --release -p vg-cli -- …`, run from the repository
  root.
- All scenarios use a time step of 10 ms and, unless stated, a 25 Hz camera.
- Single-run results were produced while writing the book with the commands shown.
  Monte Carlo results are from `docs/dev/status.md` and were re-run with identical
  output.
- Tier B results use the lit cell model of chapter 4 (ADR 0012), re-measured when it
  was introduced; values under the earlier flat model are given where they matter and
  labelled as such.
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
| **Gate** | cross-track RMS ≤ 1.6 mm and yaw RMS ≤ 1.5° |
| **Result** | closed loop: cross-track RMS 1.343 mm, final error 0.011 mm (pass). Open loop: RMS 5.896 mm, final error 9.526 mm (fail). **Tier A, seed 103, one run each** of 3.6 s |
| **Used in** | chapter 1 |

### `e0_calibration_mismatch`

| | |
|---|---|
| **Goal** | Quantify the tool-position bias caused by a wrong hand-eye transform in a tool-centred task |
| **Setup** | Edge following; true camera 3 mm sideways and 1.5° rotated relative to the assumed hand-eye transform |
| **Command** | `vg-cli run e0_calibration_mismatch` |
| **Gate** | cross-track RMS ≤ 5.0 mm and yaw RMS ≤ 3.0° (deliberately loose: the scenario measures a bias) |
| **Result** | constant cross-track error 3.28 mm (RMS 3.281, max 3.325) and yaw error 1.49°. **Tier A, seed 104, one run** of 3 s |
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
| **Finding** | image-based laws reject the error; pose-based laws and the pose filter inherit the stand-off component in full |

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
| **Delay probe** | `vg-cli run g1_pose_reach_nominal --law ibvs --delay-ms D` (tier B, seed 702, one run each): 160 ms succeeds (0.329 mm); 240 ms ends 47.7 mm away; 320 ms stops without moving. The cause is the 0.25 s staleness threshold, see chapter 5 |

The complete tables, with every column, are in `docs/dev/status.md` under "G1 Pose
Reach with Guidance-Law Comparison".

## G7: detecting and following 3D objects (tier B)

The nine G7 presets were added after the counts at the top of this chapter were
written; they are all showcases. Chapter 13 describes the method. Every row is
**tier B, one seed (the preset's), release build**, from `vg-cli regress` on
2026-12-08 as recorded in `docs/dev/status.md`; the follow error is scored at the
workpiece (chapter 13), steady state from lock-on plus 2 s (3 s for the cluttered
presets). The wrist camera is 640 × 480 at 30 Hz.

### `g7_dome_conveyor_wobble`

| | |
|---|---|
| **Goal** | Detect the dome fixture from a cold start and hold the camera 0.32 m above it at 80° elevation while it rides a conveyor, turns and wobbles |
| **Setup** | 15 mm/s conveyor, 6°/s turntable, 4° wobble, 3 mm heave; 10 s; seed 771 |
| **Command** | `vg-cli run g7_dome_conveyor_wobble` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 1.0 mm / 0.6° RMS and ≤ 2.0 mm / 1.0° p95; estimate ≤ 0.8 mm / 0.4° RMS; lost frames ≤ 2 %; no symmetry flip, no stop, no field-of-view exit |
| **Result** | follow 0.213 mm / 0.231° RMS (p95 0.394 mm); estimate 0.134 mm / 0.148°; NEES 0.54; lock at 0.0 s; 0 lost, 0 exits. **Tier B, seed 771, one run** |
| **Known defects** | The image is drawn from the model the tracker matches, so the figures overstate a real camera. The tracker has a cast-shadow bias below about 72° elevation (backlog `F26`); the goal looks down at 80° |
| **Used in** | chapters 5 and 13 |

### `g7_snowflake_turntable_tilt`

| | |
|---|---|
| **Goal** | Follow a thin, nearly six-fold symmetric part without jumping to a neighbouring arm |
| **Setup** | `bead_snowflake` on a 20°/s turntable with an 8° wobble; 10 s; seed 772 |
| **Command** | `vg-cli run g7_snowflake_turntable_tilt` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 1.5 mm / 1.2° RMS; estimate ≤ 1.0 mm / 1.0°; lost frames ≤ 2 %; no symmetry flip, no stop, no exit |
| **Result** | follow 0.580 mm / 0.493° RMS (p95 0.728 mm); estimate 0.526 mm / 0.417°; NEES 5.16; 0 symmetry flips. **Tier B, seed 772, one run** |
| **Known defects** | The pose is distinguished from its five near-symmetric copies only by a short tip. Same tier B caveat as above |
| **Used in** | chapter 13 |

### `g7_occlusion_reacquire`

| | |
|---|---|
| **Goal** | Coast briefly, then hold, when the part disappears, and re-acquire it without a false lock |
| **Setup** | the dome on its conveyor; an occluder covers 60 % of the image from 4.0 s to 4.6 s; 8 s; seed 773 |
| **Command** | `vg-cli run g7_occlusion_reacquire` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 1.0 mm / 0.6° RMS; re-acquisition ≤ 0.5 s after the occluder leaves; no symmetry flip; never stopped |
| **Result** | follow 0.527 mm / 0.286° RMS (p95 1.175 mm); NEES 1.06; 18 lost frames during the occluder, re-acquired on the first clear frame, coasted at most 0.62 s, no false lock. **Tier B, seed 773, one run** |
| **Known defects** | One occluder shape, one position; the part is the only object in view, so re-acquisition does not face a lookalike (`U3`, `F5`) |
| **Used in** | chapter 13 |

### `g7_dome_fast_motion`

| | |
|---|---|
| **Goal** | Show the limit of following: four times the nominal speed, carried by feedforward |
| **Setup** | 60 mm/s conveyor, 30°/s turntable; 4 s; seed 774 |
| **Command** | `vg-cli run g7_dome_fast_motion` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 2.0 mm / 1.0° RMS; no symmetry flip; no field-of-view exit |
| **Result** | follow 0.401 mm / 0.207° RMS (p95 0.610 mm); NEES 1.14; 0 exits. **Tier B, seed 774, one run** |
| **Known defects** | A kinematic robot (chapter 3): real servo dynamics would lag more |
| **Used in** | chapter 13 |

### `g7_housing_turntable`

| | |
|---|---|
| **Goal** | Track a part known only as an imported triangle mesh, whose smooth outline has no crease edges |
| **Setup** | `turned_housing` (a deliberately messy STL imported by `scripts/import_workpiece_mesh.py`); 10 mm/s, 10°/s, 4° wobble; 0.45 m stand-off; 10 s; seed 775. The image is drawn from a finer, smooth-shaded 24k-triangle mesh than the 4,000-triangle tracker mesh |
| **Command** | `vg-cli run g7_housing_turntable` |
| **Gate** | lock-on ≤ 0.5 s; follow ≤ 1.0 mm / 0.6° RMS; estimate ≤ 0.8 mm / 0.4°; lost frames ≤ 2 %; no symmetry flip, no stop, no exit |
| **Result** | follow 0.208 mm / 0.198° RMS (p95 0.408 mm); estimate 0.158 mm / 0.058°; NEES 0.22; 0 lost. **Tier B, seed 775, one run**. Cold start: 50/50 right, 0 confidently wrong (N = 50, seeds 6700–6749) |
| **Known defects** | Same geometry draws and is matched; the model tolerance is 33 µm, so the decimation error is small here. Without the weak-yaw search its cold start was 13/50 confidently wrong |
| **Used in** | chapter 13 |

### `g7_housing_turntable_photometric`

| | |
|---|---|
| **Goal** | The same imported part as machined metal: specular reflections of the panel, the part's own shadows and a real sensor |
| **Setup** | `g7_housing_turntable` with `Shading::Photometric`: machined aluminium BRDF (energy-conserving), matte ceramic table, overhead panel (16 samples with widened disks, per-light shadow maps), 0.4 ms exposure, f/4 focused at 0.45 m, EMVA 1288 readout; seed 775 |
| **Command** | `vg-cli run g7_housing_turntable_photometric`; paired study `vg-cli study g7-photometric --seeds 12` |
| **Gate** | as `g7_housing_turntable` |
| **Result** | follow 0.173 mm / 0.205° RMS (p95 0.361 mm); estimate 0.110 mm / 0.080°; NEES 0.19; 0 lost. **Tier B, seed 775, one run**. Paired with the lit twin (N = 12, expectation stated first): follow 0.219 vs 0.226 mm (sign p = 0.15), estimate 0.112 mm / 0.082° vs 0.157 mm / 0.058° (position better and rotation worse in 12/12 pairs, p = 0.0005 each), 0 lost frames in either arm. The position gain is confounded: the lit model with the same lens PSF reaches 0.137 mm / 0.093°, with the photometric noise level 0.157 mm (unchanged); the rest is unexplained |
| **Known defects** | At the photometric default exposure (2 ms) the part is never acquired (clipped faces); the panel is 16 point samples with widened highlights, not an area light; no interreflection; one PSF per frame |
| **Used in** | chapter 4 (result from `vg-cli regress` on 2026-12-10) |

### `g7_clutter_classical`, `g7_clutter_proposals`, `g7_clutter_learned`

| | |
|---|---|
| **Goal** | Survey a cluttered plate, understand which part is the target, then detect, track and follow it. The three presets differ only in the source of proposals: none (a classical survey-wide search), simulated truth-derived boxes, or frozen output of SAM 2.1 + DINOv3 |
| **Setup** | the dome anywhere in a 160 × 90 mm region of a plate that wobbles 3° and heaves 2 mm; distractors: a same-geometry twin with a brighter finish, a 0.85-scale dome and a bead snowflake on their own plates; survey from 0.55 m; 5 s (6 s for the learned preset); seed 776 |
| **Command** | `vg-cli run g7_clutter_classical` (and `_proposals`, `_learned`) |
| **Gate** | lock-on ≤ 1.0 s (2.5 s learned); follow ≤ 1.5 mm / 1.0° RMS; no symmetry flip |
| **Result** | proposals: found correct (0.75 mm / 0.76° from the survey frame), lock at 0.22 s, follow 0.58 mm / 0.16° RMS (p95 1.22 mm), NEES 0.72, **pass**. Learned: lock at 1.71 s (proposer 1.6 s measured), follow 0.75 mm / 0.22° (p95 1.33 mm), NEES 1.10, **pass**. Classical: picks the brighter twin, lock at 0.49 s, follow 173.6 mm / 35.8°, **fails by design**. **Tier B, seed 776, one run each**; other seeds of the classical preset are ambiguous and hold |
| **Known defects** | The classical preset is a negative result (identity cannot be read from geometry). The proposals are a simulation standing in for a model; the learned file is one real proposer's output on this one frame; the follower's dropout limit is raised to 2.5 s for it. The survey covers 338 × 254 mm of the table, not the table (`F31`) |
| **Used in** | chapter 13 |

### G7 studies (not scenario presets)

| Study | Command | Result |
|---|---|---|
| Feedforward | `vg-cli study g7-feedforward --seeds 10` | feedforward wins 10/10 (sign test p = 0.002): follow RMS at the workpiece 0.235 mm against 7.588 mm without. **Tier B, N = 10 paired seeds** (base 771) |
| Cold start | `vg-cli g7-cold-start <scenario> --trials 200 --base-seed 26700` | snowflake 194 right / 6 ambiguous / 0 wrong; dome 185 / 15 / 0; housing 198 / 2 / 0; one-sided 95 % bound on confidently wrong 1.3 %. **Tier B, N = 200 per part**, seeds not used before |
| Real robot errors | `vg-cli study g7-realistic --seeds 20` | with latency, servo lag and the errors of two real arms: follow RMS 0.38 to 0.42 mm (ideal 0.22 to 0.23 mm); position in the robot frame off by 1.2 mm (KUKA) and 3.7 mm (DS8). **Tier B, N = 20 per arm**, pre-registered |
| Scene study | `vg-cli g7-scene-study --scenes 200 --threads 1` | classical search right on 4/200 with a brighter twin in view (53 wrong object), 196/200 without; a simulated labelled proposer 196/200. **Tier B, N = 200** |
| Scene identity study | `vg-cli g7-scene-study --design identity --scenes 400 --split heldout --threads 1` | classical + appearance check 196/200, 198/200 and 199/200 (brighter twin, twins dropped, marked twin); all twelve gate tests of the learned proposers fail (smallest p = 0.50). **Tier B, N = 200 held-out per condition**, pre-registered |

## G8: a static camera guides the robot (tier B)

Five showcases, added with ADR 0018 (the fifth, `g8_static_guide_joint_error`, with its
review amendment); chapter 13 ("A static camera guides the robot") describes the method. A static camera, 1920 × 1200 at 0.85 m and 70° elevation
(3.21 px/mm at the part), sees the turned housing on a fixture plate on the table at
15 Hz. Every row is **tier B, one seed (the preset's), release build**, re-run 2026-12-10
(unchanged from 2026-12-09 apart from the truth-scored rows). "Measured" is the object pose
at the last frame the camera saw it, against the truth. "Hidden at the end" is scored on
truth: at the last capture the robot at its true joints hides more than 60 % of the true
part's edge samples from the true camera.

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
| **Known defects** | One error vector (about 2σ of the declared uncertainty) |
| **Used in** | chapter 13 |

### `g8_static_guide_joint_error`

| | |
|---|---|
| **Goal** | Make the occlusion prediction wrong the way a real arm's is: the encoder angles that predict the robot are not the angles the robot is drawn at |
| **Setup** | as `g8_static_guide_occluded`, plus a hidden bias of 5 mrad on every joint (alternating signs) and 0.2 mrad (1σ) of per-step repeatability; seed 885 |
| **Command** | `vg-cli run g8_static_guide_joint_error` |
| **Gate** | measured pose ≤ 1.0 mm / 0.5°; part hidden by the robot at the end (truth). The final tool error is reported, not gated |
| **Result** | measured 0.123 mm / 0.019°; the mask removed 99.8 % of the samples the true robot hid and 15.6 % of what it removed was visible (12.4 % without the bias); blind 68 % of the captures after lock (truth 63 %); hidden at the end. Final tool 3.699 mm / 0.694°: the joint bias moves the tool, and the static camera does not see the tool. **Tier B, seed 885, one run** |
| **Known defects** | One bias vector. The Studio redraws the arm at the encoder angles, so it shows the predicted robot, not the drawn one |
| **Used in** | chapter 13 |

### G8 study (not a scenario preset)

| Study | Command | Result |
|---|---|---|
| Static-camera guidance | `vg-cli g8-study g8_static_guide_occluded --trials 50 --base-seed 8800` | object position RMS 0.656 mm, rotation RMS 0.045°; 0/50 confidently wrong cold starts (one-sided 95 % bound 5.1 %); mean position NEES 2.91; part hidden at the end 50/50; final tool error p95 1.093 mm (RMS 0.712, max 1.407) with the part hidden. All six gates pass. **Tier B, N = 50**, placement ±50 mm and any yaw, camera calibration error drawn per trial (σ 0.3 mm, 0.02°), pre-registered in ADR 0018. Re-run 2026-12-10 after the review amendment, which moved the hidden-at-end gate from the tracker's verdict to truth after this run: same numbers, hidden at the end 50/50 on truth; mask recall 99.98 %, false-mask fraction 11.6 % |
| Without the mask (ablation) | the same with `--no-mask` | all six gates pass; paired with the main arm by seed (`vg-cli g8-compare`), final tool error −0.011 mm (95 % CI −0.029 to +0.007 mm; sign test p = 0.89): no detectable effect; measured object position +0.004 mm (95 % CI −0.001 to +0.008 mm), worse without the mask in 33 of 50 trials (sign test p = 0.033, 0.066 after a Bonferroni correction for the two outcomes): a few micrometres at most, not shown at this N; the tracker never reports blind (0/50). **Tier B, N = 50**, same seeds |
| Joint error | the same with `--joint-bias-mrad 5` | measured object RMS 0.656 mm (unchanged); mask recall 99.99 %, false-mask 11.9 %; hidden at the end 50/50; final tool p95 6.505 mm (not gated: the joint error moves the tool). **Tier B, N = 50**, same seeds, ±5 mrad per joint drawn per trial |
| No calibration error | the same with `--no-calibration-error` | object position RMS 0.204 mm; final tool p95 0.580 mm; reported NEES 0.42 (the declared calibration term with no error drawn), filter-only NEES 5.19. Not gated. **Tier B, N = 50**, same seeds |

## E1: a straight line from the overhead camera (tier B)

### `e1_external_line_open_loop`

| | |
|---|---|
| **Goal** | Measure one straight edge in a single overhead image and follow it without further feedback |
| **Setup** | Edge at (10, −14) mm, 16°; LSD-like line detector, longest segment ≥ 30 px, lifted to the assumed table; 51 waypoints over the middle 76 % of the segment; open-loop execution; static scene |
| **Command** | `vg-cli run e1_external_line_open_loop` |
| **Gate** | cross-track RMS ≤ 0.5 mm and yaw RMS ≤ 1.5° |
| **Result** | cross-track RMS 0.039 mm, maximum 0.171 mm; yaw RMS 0.006°. **Tier B, seed 201, one run** of 2.8 s |
| **Note** | The scene contains exactly one edge. The detector is not the full published LSD algorithm (chapter 6) |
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
| **Note** | In M1 (`H1`, `H8`), `vg-cli run e2_unknown_contour_suite` executes the requested `-3.0 mm` offset path cleanly (`0.391 mm` RMS, `2.18°` yaw RMS, `success=true`), and `offset_defect_detected_on_large_offset` now checks an inward `-40 mm` offset (`4/4 offset_defect=true`). |
| **Used in** | chapter 6 |

### `e2_hybrid_textured_ablation` (command `e2-hybrid`)

| | |
|---|---|
| **Goal** | Show that a coarse region prior followed by subpixel refinement yields a usable outline on a textured scene where thresholding fails |
| **Setup** | Kidney on a textured background (edge blur 0.34 mm, noise 6.5 grey levels, texture 14/22 grey levels) with a distractor; **simulated** prior: a polygon derived from ground truth, perturbed by 3.6 px bias, 3.0 px jitter and 2.2 px wobble; two-pass refinement; open-loop execution of the result |
| **Command** | `vg-cli e2-hybrid`; single run: `vg-cli run e2_hybrid_textured_ablation` |
| **Gate** | cross-track RMS ≤ 0.55 mm and yaw RMS ≤ 3.0°; the `e2-hybrid` command also requires the refined run to beat the unrefined one by at least 2.5× (3.0× before the lit cell model) |
| **Result** | acquisition error: threshold 94.5 mm (wrong object), prior + refinement 0.434 mm. Execution: unrefined prior 1.414 mm RMS (max 2.917), refined 0.492 mm RMS (max 0.575), ratio 2.88; yaw RMS 2.95°. The frozen-file variant is identical. **Tier B, seed 203, one run each** of 3.2 s |
| **Note** | No learned model is involved in this scenario (real models are compared in the L1 entry below). The prior cannot select the wrong object, by construction; the threshold row and the prior row are therefore not a comparison of two methods on equal terms. The yaw result is 0.05° inside its gate; the ratio was 3.09 under the flat model and the gate was lowered to 2.5× when it fell to 2.88 |
| **Used in** | chapters 6 and 11 |

## E3: moving parts and recovery (tier B)

### `e3_dynamic_constant_velocity`

| | |
|---|---|
| **Goal** | Follow the outline of a part that moves at constant velocity, with delayed measurements |
| **Setup** | Kidney moving at (8, −5) mm/s and 1.5°/s; 25 Hz camera, 40 ms delay; travel speed 38 mm/s; edge-state estimator on |
| **Command** | `vg-cli run e3_dynamic_constant_velocity`; comparison without the estimator: `cargo test --release -p vg-eval --test e3_dynamic -- --nocapture` |
| **Gate** | cross-track RMS ≤ 1.2 mm and yaw RMS ≤ 3.0° |
| **Result** | with estimator: `0.121 mm` RMS (`0.1209 mm`, `max 0.549 mm`, yaw `0.86°`, M1 2-state velocity filter). Without (`--estimator off`): `0.876 mm` RMS, yaw `0.73°`. 10-seed study on this one scene (`vg-cli study dynamic-estimator --fixed-scene`): wins `10/10` (`p=0.0020`, mean margin `+0.754 mm`). With a new part, pose and motion per seed (N = 30): wins 13 of 13 decided pairs, but 11 runs stop with the estimator and 22 without, mostly on parts with corners. **Tier B, seed 301** of 4.5 s |
| **Note** | Compare with `vg-cli run e3_dynamic_constant_velocity --estimator off` or in Studio (*Compare*, preset "E3: Delayed vs Delay Filter") |
| **Used in** | chapter 8 |

### `e3_dynamic_sinusoidal`

| | |
|---|---|
| **Goal** | The same with an oscillating part and jittering delay |
| **Setup** | Sinusoidal motion, 6.5 mm amplitude at 0.35 Hz; delay 35 ± 8 ms; estimator on |
| **Command** | `vg-cli run e3_dynamic_sinusoidal --estimator on\|off` |
| **Gate** | cross-track RMS ≤ 1.5 mm and yaw RMS ≤ 3.2° |
| **Result** | `0.359 mm` RMS (`max 0.932 mm`, yaw `2.81°`) with estimator vs `1.446 mm` (`--estimator off`, `H26`). 10-seed study on this one scene: wins `10/10` (`p=0.0020`). With a new part, pose and motion per seed (N = 30): wins 30/30, `0.392 mm` against `1.349 mm`. **Tier B, seed 302** |
| **Used in** | chapter 8 |

### `e3_multirate_occlusion_recovery`

| | |
|---|---|
| **Goal** | Survive an occlusion of the wrist camera during which the part jumps, using slow global re-localisation |
| **Setup** | Occlusion 0.85–1.35 s; part step (14.0, 16.0) mm (`21.3 mm`) and 12° at 1.05 s; overhead shape matching at 4 Hz with 80 ms delay, gated against the **live** post-occlusion wrist frame (`H16`); estimator on; `max_dropout_s` raised to 1.2 s |
| **Command** | `vg-cli run e3_multirate_occlusion_recovery` |
| **Gate** | full-run cross-track RMS ≤ 7.5 mm and yaw RMS ≤ 6.0°; `e3_dynamic` test also asserts post-recovery (`t >= 2.2 s`) RMS `< 0.6 mm` / `< 3.5°` |
| **Result** | full-run `5.426 mm` RMS (includes blind occlusion hold), yaw `3.54°`, live Tier-3 accept at `1.59 s`, post-recovery steady-state **`0.047 mm / 2.25°`**, final error `0.032 mm`. **Tier B, seed 303, one run** of 4.0 s |
| **Note** | `recovery_count` now ignores start-up latency and counts post-acquisition recoveries only (`H17`). Near-edge false proposals remain open (`F12`). |
| **Used in** | chapter 10 |

### `e3_false_proposal_rejection`

| | |
|---|---|
| **Goal** | A wrong global proposal with a high score must not be accepted |
| **Setup** | The E4 run with re-localisation at 3 Hz and an injected false proposal: (28, −22) mm, 25°, claimed score 0.91; estimator on |
| **Command** | `vg-cli run e3_false_proposal_rejection` |
| **Gate** | cross-track and yaw gates of E4; any accepted injected proposal fails the run |
| **Result** | three false proposals rejected (one by the distance test, two by the local tracker test), none accepted; one genuine proposal accepted after the part's step. 0.477 mm RMS, maximum 2.964 mm, yaw 2.32°. **Tier B, seed 304, one run** of 4.5 s |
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
| **Gate** | cross-track RMS ≤ 1.0 mm and yaw RMS ≤ 3.5° (3.0° before the lit cell model) |
| **Result** | 0.476 mm RMS, maximum 2.747 mm, final 0.236 mm, yaw RMS 3.04°; usable observations 99.6 %. Three seeds from base seed 500 (`vg-cli bench`): mean 0.476 mm, all pass. Reported covariance: NEES 0.031, coverage 100 % (conservative). **Tier B, seed 401, one run** of 4.5 s |
| **Note** | Under the flat model the yaw result was 2.94°, 0.06° inside the old 3.0° gate; ten seeds put the typical value at 2.96° (flat) and 3.05° (lit), so that gate sat on the measured value and was raised to 3.5°. With an added scalar delay of 80 ms or more (`vg-cli sweep`) the yaw gate fails; at 40 ms it passes by 0.06° (chapter 8) |
| **Used in** | chapters 7, 8, 9 |

### `e4_open_loop_baseline`

| | |
|---|---|
| **Goal** | The same task without the wrist camera in the loop |
| **Setup** | As above; the path from the initial overhead image is executed open-loop |
| **Command** | `vg-cli compare e4_open_loop_baseline e4_eye_in_hand_contour_follow` |
| **Gate** | un-gated reference baseline (`H3`: `max_cross_track_rms_mm = None`, `success=true`) |
| **Result** | 1.449 mm RMS, maximum and final 3.292 mm, yaw RMS 3.36°; closed loop better by a factor of 3.05. **Tier B, seed 401, one run** |
| **Used in** | chapter 7 |

### `e4_occlusion_hold_stop`

| | |
|---|---|
| **Goal** | On loss of the image the controller holds and then stops for good |
| **Setup** | Wrist image blanked from 0.8 s to the end; no estimator |
| **Command** | `vg-cli run e4_occlusion_hold_stop` |
| **Gate** | the controller must reach `Stopped` |
| **Result** | `Hold` from 0.82 s, `Stopped` from 1.32 s; usable observations 32.0 %. **Tier B, seed 403, one run** of 2.5 s |
| **Used in** | chapter 10 |

### `e4_harsh_photometric`

| | |
|---|---|
| **Goal** | Tracking under poor image conditions |
| **Setup** | Background 78, part 136 grey levels; edge blur 0.34 mm; noise 4.5; texture 9/7 grey levels; two glare spots; motion blur; step disturbance as in E4 |
| **Command** | `vg-cli run e4_harsh_photometric`; three seeds: `vg-cli bench --tier photometric` |
| **Gate** | as E4 |
| **Result** | 0.474 mm RMS, maximum 2.823 mm (**seed 404, one run**). Three seeds from base seed 500: mean 0.472 mm, worst maximum 2.838 mm, all pass. **Tier B** |
| **Note** | The conditions are fixed; no sweep finds where tracking fails |
| **Used in** | chapter 10 |

### `e4_servo_lag_burst_loss`

| | |
|---|---|
| **Goal** | Tracking with actuator lag, staged latency and burst loss of frames |
| **Setup** | Servo time constant 35 ms, command delay of 2 steps, joint repeatability noise; latency: exposure 8, readout 4, processing 18 ± 4, transport 3 ms; burst loss with entry probability 0.08 and recovery probability 0.5 |
| **Command** | `vg-cli run e4_servo_lag_burst_loss`; three seeds: `vg-cli bench --tier timing` |
| **Gate** | as E4 |
| **Result** | 0.603 mm RMS, maximum 3.020 mm, usable observations 86.0 %, mean observation age 53.7 ms (**seed 405, one run**). Three seeds from base seed 500: mean 0.616 mm, usable 88.9 %, all pass. **Tier B** |
| **Used in** | chapters 8 and 10 |

### `e4_specular_glare` (regression preset)

| | |
|---|---|
| **Goal** | Follow a contour under directional specular glare with the camera held perpendicular; check that the reported covariance stays calibrated (`T1`) |
| **Setup** | Static part; three view-dependent specular spots (peak 220–360 grey levels, lobe 0.055 rad) on the path; nominal policy; fixed view. The scene of the removed `e4_active_glare_avoidance`, whose ID (and the older `e5_active_glare_avoidance`) still resolves to this preset |
| **Command** | `vg-cli run e4_specular_glare`; with stereo: `vg-cli study stereo-glare --seeds 30 --fixed-scene` |
| **Gate** | cross-track RMS ≤ 0.90 mm and yaw RMS ≤ 10° |
| **Result** | 0.726 mm RMS, yaw RMS 2.21°, NEES 0.804, lateral 95 % coverage 94.7 % (**tier B, seed 505, one run**, release). Thirty seeds: fixed mono 0.701 mm, wrist stereo 0.031 mm; stereo better on 30/30 (sign test p < 0.0001). One scene, 30 noise draws. With a new part, pose and glare per seed (N = 30): 0.064 mm against 0.360 mm, also 30/30 |
| **Used in** | chapters 9 and 10 |

### Removed scenarios

Two E4 scenarios tested controllers that did not help and were removed with them in
December 2026. Their last results are kept here and in `docs/dev/status.md`; the code is
in git history.

- **`e4_uncertainty_ablation`** compared three ways of using measurement quality in
  control (seed 406, two glare spots, noise 8.5 grey levels). Thirty seeds,
  un-confounded (`H13`): covariance-aware 0.204 mm against nominal 0.203 mm, better on
  13 of 30 seeds (p = 0.58); the heuristic gate reached 0.158 mm by holding 70.4 % of
  the steps (progress 0.087 against 0.287). Chapter 9.
- **`e4_active_glare_avoidance`** tilted the camera within a 14° cone to move specular
  highlights off the edge (`GlareTiltController`). Seed 505: active 0.788 mm, fixed
  0.723 mm. Thirty seeds: active better on 5 of 30 (p = 0.0003, mean margin
  −0.054 mm, 0.756 against 0.702 mm). Its glare scene lives on as `e4_specular_glare`.
  Chapter 10.

## E5: seam following with a laser line (tier B)

All E5 scenarios render a laser stripe on a surface with a V-groove (3.5 mm deep) and
follow the seam in six degrees of freedom at 32 mm/s. In their output, "yaw" is the
angle between the viewing direction and the true surface normal.

| Scenario | Seed | Cross-track RMS (mm) | Stand-off RMS (mm) | Normal error RMS (°) | Gate (cross-track, normal) |
|---|---:|---:|---:|---:|---|
| `e5_tilted_plane_laser` | 501 | 0.010 | 0.037 | 0.01 | 0.60 mm, 2.5° |
| `e5_curved_surface_seam` | 502 | 0.020 | 0.254 | 1.61 | 1.0 mm, 3.5° |
| `e5_laser_calib_mismatch` | 503 | 0.054 | 14.799 | 0.23 | 6.0 mm, 6.0° |

**Tier B, one run each** (3.2 s, 3.5 s, 3.2 s). Command: `vg-cli run <scenario>`.

### `e5_tilted_plane_laser` and `e5_curved_surface_seam`

| | |
|---|---|
| **Goal** | Hold seam, stand-off and surface normal on a tilted plane (9° and −10°) and on a cylindrical panel (radius 280 mm, rolled 8°) |
| **Setup** | 20 Hz stripe images; laser sheet at 35° to the optical axis; exact calibration |
| **Result** | see the table |
| **Used in** | chapter 7 |

### `e5_laser_calib_mismatch`

| | |
|---|---|
| **Goal** | Show the effect of a wrong laser plane |
| **Setup** | True plane tilted by 1.5° and shifted by 2.2 mm from the assumed one |
| **Result** | the seam is followed (0.054 mm) at a stand-off wrong by 14.8 mm RMS, 15.96 mm at the end |
| **Known defects** | The gate does not test the stand-off, so the run prints `success=true` |
| **Used in** | chapter 7 |

### `e5_grazing_ray_guard`

| | |
|---|---|
| **Goal** | Refuse to triangulate when viewing rays are nearly parallel to the laser sheet |
| **Setup** | Assumed laser plane forced to a near-parallel orientation |
| **Command** | `vg-cli run e5_grazing_ray_guard` |
| **Gate** | the controller must reach `Stopped` |
| **Result** | no valid observation at any step; `Hold` from the first step, `Stopped` at 0.50 s; the robot does not move. **Tier B, seed 504, one run** of 2.5 s |
| **Note** | The run never tracks, so it shows refusal from the start and not a transition from tracking into a grazing condition |
| **Used in** | chapters 7 and 10 |

**Known defect of all E5 scenarios:** the laser runner reads neither the configured
motion of the part nor the occlusion window. Setting them has no effect.

## E6: acquisition from a coarse prior (tier B)

### `e6_prior_guided_acquisition_moved`

| | |
|---|---|
| **Goal** | Acquire and follow the outline of a plate that is not where it was expected |
| **Setup** | Plate moved by (18, −12) mm and 14°; simulated prior (perturbed ground truth) with two-pass refinement; path offset −2.5 mm from the outline; open-loop execution |
| **Command** | `vg-cli run e6_prior_guided_acquisition_moved` |
| **Gate** | cross-track RMS ≤ 0.55 mm and yaw RMS ≤ 4.0° |
| **Result** | 0.180 mm RMS, maximum 0.387 mm, yaw 3.68°. **Tier B, seed 601, one run** of 3.5 s |
| **Used in** | chapters 6 and 11 |

### `e6_prior_guided_acquisition_scaled`

| | |
|---|---|
| **Goal** | The same for a plate of different proportions |
| **Setup** | Plate variant; prior replayed from a file written by the simulated provider |
| **Command** | `vg-cli run e6_prior_guided_acquisition_scaled` |
| **Gate** | cross-track RMS ≤ 0.60 mm and yaw RMS ≤ 4.0° |
| **Result** | 0.196 mm RMS, maximum 0.341 mm, yaw 3.58°. **Tier B, seed 602, one run** of 3.5 s |
| **Used in** | chapters 6 and 11 |

**What E6 does and does not show.** The prior in both scenarios is derived from the
simulation's ground truth and always lies on the right object. The scenarios show that
the refinement stage of chapter 6 turns such a prior into a path of 0.18–0.20 mm
accuracy for a moved or differently shaped part. They do not show that any model,
learned or otherwise, can produce the prior; there is no taught reference and no
learned model in these runs.

## Replay and parity

| | |
|---|---|
| **Goal** | Exercise the replay dataset format and the log comparison |
| **Command** | `cargo test --release -p vg-eval --test replay -- --nocapture`; `vg-cli diff-embedded --desktop a.json --device b.json` |
| **Result** | 15 simulator frames written as PNG and replayed: 15 of 15 tracked, 0.179 mm RMS (**tier B, one run**). A log compared with itself passes |
| **Note** | No recorded image and no device log exist. The comparison covers linear twist only (chapter 12) |
| **Used in** | chapter 12 |

## L1: offline learned-prior study (tier B)

This is not one of the scenario presets. It is an acquisition study on single static
images, evaluated by its own command.

| | |
|---|---|
| **Goal** | Does a pretrained segmentation or feature model find the right part where classical acquisition fails, at equal accuracy after the common classical refinement? |
| **Setup** | 49 overhead images: the E2 cluttered frame and 16 each of `clutter`, `low_contrast` and `glare`; target kidney or L-bracket among 2–3 distractors. Development split 13 scenes, held-out split 36 (seeds 7004–7015, 7104–7115, 7204–7215). Models run offline on CPU and write frozen prior files: SAM 3 (`facebook/sam3` @ `3c879f39…`, SAM License), SAM 2.1 Hiera tiny (`facebook/sam2.1-hiera-tiny` @ `de431c40…`, Apache-2.0), DINOv3 ViT-S/16 (`facebook/dinov3-vits16-pretrain-lvd1689m` @ `114c1379…`, DINOv3 License). Operator input: one simulated click per scene, one phrase per part, or one teach image per part |
| **Command** | `vg-cli learned-eval --priors assets/priors/learned/l1_clutter --split heldout` (no model runs); as a test: `cargo test -p vg-studies --test l1_learned_priors` |
| **Gate** | written before the held-out run: failure = no contour or symmetric boundary RMS > 2.0 mm; a learned refined row passes with strictly fewer failures than the classical method given the same operator input, and mean RMS on common scenes at most 0.02 mm above it |
| **Result** | failures on 36 held-out scenes: old Otsu baseline 28; flattened classical 11 with shape selection and 11 with a click (0/24 on clutter and low contrast, 11/12 on glare); SAM 2.1 tiny by click 3; SAM 3 by click 3; SAM 3 by text 7; DINOv3 then SAM 2.1 10; DINOv3 then classical component 15; DINOv3 alone 18. DINOv3 selected the right object in 29/36. Refined RMS on common scenes 0.117–0.119 mm for the learned rows, 0.19–0.21 mm for the comparators. **Tier B, N = 36, one image per scene** |
| **Known defects** | Four rows pass the gate; only the two click rows differ from their comparator beyond chance (sign test p = 0.021 and 0.008; text 0.29; DINOv3 then SAM 2.1 1.0), and the gate did not require significance. The learned advantage is confined to procedural glare, against a classical side with no glare remedy. Two part shapes. The click is simulated from ground truth and declared as operator input. Acquisition only: nothing is closed-loop. The order "gate first, held-out run second" rests on time stamps, not on version history |
| **Used in** | chapter 11 |

## What these experiments do not establish

- Nothing here is tier C, R or L: no physically rendered image, no real image and no
  hardware. (Offline tier C datasets exist; they are reported in `docs/dev/status.md`.)
- Plates of a few fixed shapes, 3 mm thick, on a plain lit table (or a mildly textured
  background); one light; no robot in the image; two surfaces for the laser.
- A kinematic robot without dynamics.
- Tier B Monte Carlo results rest on 50 trials from one base seed (G1) or on three
  seeds (the benchmark).
- Single-run results are one seed each; they illustrate mechanisms and are not
  statistics. Several pass their gate by a small margin, as noted in the entries.
- No learned model runs inside a control loop in any of the 52 scenario presets. The L1 study is offline, on single
  tier B images, with 36 held-out scenes. In the G7 presets, one (`g7_clutter_learned`)
  replays the frozen output of a real model, which can only name a region to search;
  the G7 identity study is offline, tier B, with 200 held-out scenes per condition.
