# Experiments catalogue

This catalogue lists the experiments that chapters 1–5 use: what each is for, how it is
set up, the command that runs it, its pass criterion (the *gate*), and the measured
result with its evidence tier, seed and number of trials. The repository has 30
scenarios (`vg-cli list`); the remaining ones belong to chapters that are not yet
written and are listed by name at the end.

Conventions:

- `vg-cli …` stands for `cargo run --release -p vg-cli -- …`, run from the repository
  root.
- All scenarios use a time step of 10 ms and, unless stated, a 25 Hz camera.
- Single-run results were produced while writing the book with the commands shown.
  Monte Carlo results are from `docs/dev/status.md` and were re-run with identical
  output.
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
| **Result (N = 50, base seed 1000)** | every law 50/50; final error p50 0.021–0.025 mm (pose-based and filtered), 0.141 mm (unfiltered IBVS and hybrid) |
| **Single run (seed 702, PBVS)** | final error 0.025 mm, converged at 1.77 s; part-pose measurement error over the run 0.022 mm / 0.021° RMS (125 images) |
| **Used in** | chapters 4 and 5 |

### `g1_pose_reach_calib_mismatch` — tier B

| | |
|---|---|
| **Goal** | Separate the laws by their dependence on the hand-eye transform |
| **Setup** | True camera displaced by (2.0, −1.5, 3.0) mm and 1.0° about the optical axis |
| **Monte Carlo** | `vg-cli pose-reach-mc g1_pose_reach_calib_mismatch --trials 50` |
| **Result (N = 50, base seed 1000)** | IBVS 50/50 and hybrid 50/50 (p50 0.145 mm); look-then-move 0/50 (p50 3.097 mm); PBVS 0/50 (3.000 mm); IBVS + filter 0/50 and hybrid + filter 0/50 (3.000 mm) |
| **Single run (seed 703)** | PBVS 3.000 mm (fails); IBVS 0.147 mm; first part-pose measurement off by 2.105 mm / 1.002° |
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
| **Result (N = 50, base seed 1000)** | every law 50/50; time to converge p50: PBVS 1.70 s, IBVS 1.12 s, hybrid 0.94 s, IBVS + filter 1.76 s |
| **Delay probe** | `vg-cli run g1_pose_reach_nominal --law ibvs --delay-ms D` (tier B, seed 702, one run each): 160 ms succeeds (0.146 mm); 240 ms ends 47.7 mm away; 320 ms stops without moving. The cause is the 0.25 s staleness threshold, see chapter 5 |

The complete tables, with every column, are in `docs/dev/status.md` under "G1 Pose
Reach with Guidance-Law Comparison".

## What these experiments do not establish

- Nothing here is tier C, R or L: no physically rendered image, no real image and no
  hardware.
- One part shape, flat, static and alone on a uniform background.
- A kinematic robot without dynamics.
- Tier B Monte Carlo results rest on 50 trials from one base seed.
- Single-run results are one seed each; they illustrate mechanisms and are not
  statistics.

## Scenarios not catalogued yet

These exist and run today; they will be catalogued with the chapters that explain them.

| Family | Scenarios | Chapter |
|---|---|---|
| E1 | `e1_external_line_open_loop` | 6 |
| E2 | `e2_unknown_contour_suite`, `e2_hybrid_textured_ablation` | 6, 11 |
| E3 | `e3_dynamic_constant_velocity`, `e3_dynamic_sinusoidal`, `e3_multirate_occlusion_recovery`, `e3_false_proposal_rejection` | 8, 10 |
| E4 | `e4_eye_in_hand_contour_follow`, `e4_open_loop_baseline`, `e4_occlusion_hold_stop`, `e4_harsh_photometric`, `e4_servo_lag_burst_loss`, `e4_uncertainty_ablation`, `e4_active_glare_avoidance` | 7, 9, 10 |
| E5 | `e5_tilted_plane_laser`, `e5_curved_surface_seam`, `e5_laser_calib_mismatch`, `e5_grazing_ray_guard` | 7 |
| E6 | `e6_prior_guided_acquisition_moved`, `e6_prior_guided_acquisition_scaled` | 11 |
