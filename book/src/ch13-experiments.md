# Experiments catalogue

This catalogue lists the 30 scenarios of the repository (`vg-cli list`): what each is
for, how it is set up, the command that runs it, its pass criterion (the *gate*), the
measured result with its evidence tier, seed and number of trials, and its known
defects. One further entry, L1, is the offline study of learned priors, which is not a
scenario.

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
| **Known defects** | (1) `vg-cli run e2_unknown_contour_suite` executes the kidney outline with the robot for 1.0 s and reports `success=false`: yaw RMS 6.07° against a gate of 4.0° (cross-track RMS 0.552 mm passes its 1.0 mm gate). The table of `docs/dev/status.md` lists only the extraction figures. (2) The scenario requests a −3 mm offset path and then follows the un-offset contour (listed under "Known limitations" in the status file). (3) The suite's large-offset test reports no defect for the plate with distractor (`fold_detected=false`) and still reports success |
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
| **Result** | with estimator: 0.140 mm RMS, maximum 0.700 mm, yaw 0.72°. Without: 0.876 mm RMS, yaw 0.73° (its maximum is not printed by the test; 1.505 mm under the flat model). **Tier B, seed 301, one run each** of 4.5 s |
| **Note** | `vg-cli` cannot switch the estimator off; the baseline comes from the test or from the Studio (*Compare*, preset "E3: Delayed vs Darboux EKF") |
| **Used in** | chapter 8 |

### `e3_dynamic_sinusoidal`

| | |
|---|---|
| **Goal** | The same with an oscillating part and jittering delay |
| **Setup** | Sinusoidal motion, 6.5 mm amplitude at 0.35 Hz; delay 35 ± 8 ms; estimator on |
| **Command** | `vg-cli run e3_dynamic_sinusoidal` |
| **Gate** | cross-track RMS ≤ 1.5 mm and yaw RMS ≤ 3.2° |
| **Result** | 0.353 mm RMS, maximum 0.934 mm, yaw 2.80°. **Tier B, seed 302, one run** of 4.5 s |
| **Note** | No baseline without the estimator is recorded, so the benefit on accelerating motion is not quantified |
| **Used in** | chapter 8 |

### `e3_multirate_occlusion_recovery`

| | |
|---|---|
| **Goal** | Survive an occlusion of the wrist camera during which the part jumps, using slow global re-localisation |
| **Setup** | Occlusion 0.85–1.35 s; part step (3.5, 7.5) mm and 2.5° at 1.05 s; overhead shape matching at 4 Hz with 80 ms delay, gated by the local tracker; estimator on; `max_dropout_s` raised to 1.2 s |
| **Command** | `vg-cli run e3_multirate_occlusion_recovery` |
| **Gate** | cross-track RMS ≤ 2.5 mm and yaw RMS ≤ 4.0° |
| **Result** | 2.414 mm RMS, maximum 7.387 mm, yaw 3.05°, final error 0.021 mm; usable observations on 87.2 % of steps; two tier-3 proposals accepted (1.09 s and 1.34 s). **Tier B, seed 303, one run** of 4.0 s |
| **Known defects** | Both accepted proposals were verified against the last unoccluded wrist image, taken before the jump (chapter 10). The RMS is 0.09 mm inside its gate. `recovery_count` (4) counts every transition from unusable to usable observations |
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
| **Gate** | the gate of the closed-loop scenario (1.0 mm, 3.5°) |
| **Result** | 1.449 mm RMS, maximum and final 3.292 mm, yaw RMS 3.36°; closed loop better by a factor of 3.05. **Tier B, seed 401, one run** |
| **Known defects** | The baseline carries a gate it cannot pass and prints `success=false` (the cross-track gate fails; the yaw gate failed too while it was 3.0°). This is a property of the scenario definition, not a result |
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

### `e4_uncertainty_ablation`

| | |
|---|---|
| **Goal** | Compare three policies for using measurement quality in control |
| **Setup** | Static part; two glare spots on the path; noise 8.5 grey levels; motion blur; default policy covariance-aware with prior 0.9 mm |
| **Command** | `vg-cli run e4_uncertainty_ablation` (covariance-aware only); all three: `cargo test --release -p vg-eval --test uncertainty_control -- --nocapture` |
| **Gate** | as E4 |
| **Result** | cross-track RMS / maximum: nominal 0.188 / 0.434 mm, heuristic gate 0.134 / 0.230 mm, covariance-aware 0.192 / 0.444 mm. **Tier B, seed 406, one run each** of 4.5 s. Ten seeds (`cargo test --release -p vg-eval --test seed_studies -- --ignored --nocapture`): covariance-aware beats nominal on 6/10 (lit) and 5/10 (flat model) |
| **Known defects** | The covariance-aware policy beats neither the heuristic gate nor, over ten seeds, the nominal policy; no benefit is claimed (chapter 9). The heuristic gate held on 300 of 450 steps and covered a third of the distance (flat model); the comparison is not normalised for progress. The nominal run also has glare-station rejection switched off in the tracker |
| **Used in** | chapter 9 |

### `e4_active_glare_avoidance`

| | |
|---|---|
| **Goal** | Tilt the camera within a small cone to move specular highlights off the tracked edge |
| **Setup** | Static part; three view-dependent specular spots; covariance-aware policy; tilt rule with 6.5° target inside a 14° cone |
| **Command** | `vg-cli run e4_active_glare_avoidance`; against a fixed camera: `cargo test --release -p vg-eval --test active_view_and_replay -- --nocapture` |
| **Gate** | cross-track RMS ≤ 0.90 mm and yaw RMS ≤ 10° |
| **Result** | active 0.773 mm RMS (maximum 1.216 mm, yaw 3.01°), fixed 0.723 mm: the active camera is 0.050 mm worse. **Tier B, seed 505, one run each** of 3.8 s. Ten seeds (`seed_studies`): active better on 1/10 (lit, mean margin −0.068 mm) and 6/10 (flat model, +0.085 mm) |
| **Known defects** | No advantage over the fixed camera is demonstrated; the test no longer asserts one (chapter 10). The rule is a fixed-direction heuristic, not an optimiser. The reported covariance is overconfident in this scene (coverage 67 %, chapter 9). The gates are wide |
| **Used in** | chapter 10 |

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
| **Command** | `cargo test --release -p vg-eval --test active_view_and_replay -- --nocapture`; `vg-cli diff-embedded --desktop a.json --device b.json` |
| **Result** | 15 simulator frames written as PNG and replayed: 15 of 15 tracked, 0.179 mm RMS (**tier B, one run**). A log compared with itself passes |
| **Note** | No recorded image and no device log exist. The comparison covers linear twist only (chapter 12) |
| **Used in** | chapter 12 |

## L1: offline learned-prior study (tier B)

This is not one of the 30 scenarios. It is an acquisition study on single static
images, evaluated by its own command.

| | |
|---|---|
| **Goal** | Does a pretrained segmentation or feature model find the right part where classical acquisition fails, at equal accuracy after the common classical refinement? |
| **Setup** | 49 overhead images: the E2 cluttered frame and 16 each of `clutter`, `low_contrast` and `glare`; target kidney or L-bracket among 2–3 distractors. Development split 13 scenes, held-out split 36 (seeds 7004–7015, 7104–7115, 7204–7215). Models run offline on CPU and write frozen prior files: SAM 3 (`facebook/sam3` @ `3c879f39…`, SAM License), SAM 2.1 Hiera tiny (`facebook/sam2.1-hiera-tiny` @ `de431c40…`, Apache-2.0), DINOv3 ViT-S/16 (`facebook/dinov3-vits16-pretrain-lvd1689m` @ `114c1379…`, DINOv3 License). Operator input: one simulated click per scene, one phrase per part, or one teach image per part |
| **Command** | `vg-cli learned-eval --priors assets/priors/learned/l1_clutter --split heldout` (no model runs); as a test: `cargo test -p vg-eval --test l1_learned_priors` |
| **Gate** | written before the held-out run: failure = no contour or symmetric boundary RMS > 2.0 mm; a learned refined row passes with strictly fewer failures than the classical method given the same operator input, and mean RMS on common scenes at most 0.02 mm above it |
| **Result** | failures on 36 held-out scenes: old Otsu baseline 28; flattened classical 11 with shape selection and 11 with a click (0/24 on clutter and low contrast, 11/12 on glare); SAM 2.1 tiny by click 3; SAM 3 by click 3; SAM 3 by text 7; DINOv3 then SAM 2.1 10; DINOv3 then classical component 15; DINOv3 alone 18. DINOv3 selected the right object in 29/36. Refined RMS on common scenes 0.117–0.119 mm for the learned rows, 0.19–0.21 mm for the comparators. **Tier B, N = 36, one image per scene** |
| **Known defects** | Four rows pass the gate; only the two click rows differ from their comparator beyond chance (sign test p = 0.021 and 0.008; text 0.29; DINOv3 then SAM 2.1 1.0), and the gate did not require significance. The learned advantage is confined to procedural glare, against a classical side with no glare remedy. Two part shapes. The click is simulated from ground truth and declared as operator input. Acquisition only: nothing is closed-loop. The order "gate first, held-out run second" rests on time stamps, not on version history |
| **Used in** | chapter 11 |

## What these experiments do not establish

- Nothing here is tier C, R or L: no physically rendered image, no real image and no
  hardware.
- Plates of a few fixed shapes, 3 mm thick, on a plain lit table (or a mildly textured
  background); one light; no robot in the image; two surfaces for the laser.
- A kinematic robot without dynamics.
- Tier B Monte Carlo results rest on 50 trials from one base seed (G1) or on three
  seeds (the benchmark).
- Single-run results are one seed each; they illustrate mechanisms and are not
  statistics. Several pass their gate by a small margin, as noted in the entries.
- No learned model runs in any of the 30 scenarios. The L1 study is offline, on single
  tier B images, with 36 held-out scenes.
