# Implementation status

The current state on one page: what the evidence is, what works, and what limits it. Measured tables are in [`results/`](results/), open work is in [`BACKLOG.md`](../BACKLOG.md), changes are in [`CHANGELOG.md`](../../CHANGELOG.md).

## Evidence level

Tiers are defined in [ADR 0008](adr/0008-fidelity-vocabulary.md).

- **Every closed loop is simulated**, at tier A (analytical) or tier B (synthetic image). The robot is kinematic: limits and an optional first-order lag, no dynamics and no contact.
- **Tier C (Blender Cycles) is offline.** Four committed datasets are replayed in CI without Blender: `e4_tier_c_cycles` (15 frames), `l3_occlusion_seq` (24), `l4_variant_tier_c` (25) and `q9_stereo_tier_c` (one stereo pair).
- **Tier R (real images) is one open-loop study** on 94 photographs of chessboards from two robot arms. The edge tracker measures 0.16 and 0.27 px (median image), against 1.9 and 1.5 px for the robot chain alone. The stereo gate and the uncertainty gate of that study failed ([real-robot.md](results/real-robot.md)). No real workpiece has been measured.
- **Tier L (live hardware) does not exist.** This code has moved no robot and has run on no embedded device.
- **Learned models run in the Python sidecar, never inside a control loop.** Their output is a region that a classical stage verifies and refines. It reaches a run as a frozen file or from the Vision Lab. CI loads no model.
- **A *simulated prior* is not a model.** It is the true outline, perturbed by `vg-eval` (`truth_perturbed_sim`), and measures only the refinement stage.

## What works, by family

| Family | State | Results |
|---|---|---|
| Set-point and planar contour (E0–E4, E6) | Closed loop at tiers A and B, delay filter, recovery after occlusion | [contour.md](results/contour.md) |
| Laser seam (E5) | V, lap and fillet joints, search and lock-on, wrong-laser-plane watchdog, tier B | [laser-seam.md](results/laser-seam.md) |
| Pose reach (G1) | Four guidance laws, Monte Carlo, one or two cameras | [pose-reach.md](results/pose-reach.md) |
| Moving 3D workpiece (G7) | Detect, track, follow, find again, cluttered scenes, tier B | [object-following.md](results/object-following.md) |
| Static camera (G8) | Guides a held tool to a part that the arm hides, tier B | [static-camera.md](results/static-camera.md) |
| Learned proposals | Offline studies at tiers B and C | [learned.md](results/learned.md) |
| Real robot images | Edge tracker, robot chain, stereo, uncertainty, tier R | [real-robot.md](results/real-robot.md) |
| Rendering and replay | Photometric tier B, tier C datasets, PNG replay | [rendering-and-replay.md](results/rendering-and-replay.md) |
| Crates, Studio, book, timing | 52 presets, 54 regression cases | [tooling.md](results/tooling.md) |

## Known limitations

Tracking and control:

- **The follower often loses parts that move at constant speed.** 11 of 30 new scenes end in a stop, even with the delay filter. The cause is not confirmed.
- **A cold start needs the whole part [in view](results/object-following.md).**
- **The edge tracker does not notice a corner in its window.** In two real images 284/1,728 valid sides were over 2 px off.
- **Thin margins.** `e4_eye_in_hand_contour_follow` has 3.04° yaw of 3.5° and fails from 80 ms delay. `e2_hybrid_textured_ablation` has 2.95° of 3.0°.
- **Staleness needs synchronised clocks.** A camera clock ahead shows only beyond latency plus 40 ms.
- **A stereo pair checks only its own pitch**, not under glare. Other rig errors need a known target.
- **The laser watchdog takes any thin bright line for the stripe.**
- **Three laser presets fail**: rotation 7.0° of 4.5° and 8.5° of 3.5°, tilt 3.6° of 3.5° (curved panel): [laser-seam.md](results/laser-seam.md).
- **BoundMPC and the delay filter at constant speed miss their gates** on new scenes per seed. Most older multi-seed tables use one scene with many noise draws.

Uncertainty:

- **The reported covariance is not calibrated.** From one run per preset (1 is consistent): the E3 and E4 presets without strong glare give 0.009 to 0.05 (too cautious), `e4_specular_glare` 0.80. The covariance is too small in `e5_variable_gap_adaptive_speed` (2.15, 65.5 % coverage, exact calibration) and far too small for a worse-than-declared calibration (197 in `e0_calibration_mismatch`). No planar contour law uses it for its gain or speed.
- **A constant hand-eye error is filtered as noise.** With the errors of two real arms following stays at 0.38 to 0.42 mm, but the part's position in the robot's frame is off by 1.2 and 3.7 mm.

Simulation:

- **The image is drawn from the model that is matched**, so tier B overstates real accuracy.
- **G7 presets use ideal timing and calibration.** They render without exposure blur.
- **One camera model.** Pinhole, five distortion coefficients; a tilted sensor is rejected.
- **Photometric model.** The overhead panel is 16 point samples, metals of the planar renderer reflect up to 1.16 of the incident light, and exposure is never automatic.

Evaluation:

- **Most presets are one seed:** a mechanism, not a statistic.
- **The mono arm of the stereo pose-reach study is a weak baseline**: the part is raised and tilted, which the mono method assumes away.
- **The desktop-to-device comparison leaves out** angular twist, joint commands, yaw observations and timing. Tested only on a perturbed desktop log.
- **A replay dataset declares its own evidence tier.** It is copied into the log unchecked.
