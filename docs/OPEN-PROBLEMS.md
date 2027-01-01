# Open problems

Questions the project cannot answer yet. Each needs a design decision (**T**, technical) or an experiment (**Q**, research) before it can become planned work. Open work is in the [GitHub issues](https://github.com/VitalyVorobyev/vision-guidance/issues), the plan is in [`ROADMAP.md`](ROADMAP.md), and the literature behind these questions is in [`research.md`](research.md). Evidence is quoted with its tier ([ADR 0008](dev/adr/0008-fidelity-vocabulary.md)); the tables are in [`dev/results/`](dev/results/).

## Technical problems

### T1 — A calibrated uncertainty model
- **Question:** How should errors of calibration, local fitting, learned priors and robot pose be represented together, so that NEES is near 1 on easy and on difficult scenes?
- **Why:** a controller can use the covariance only if it is honest. An earlier covariance-aware law showed no benefit (better on 13 of 30 seeds, p = 0.58) and was removed.
- **Evidence:** tier B, one seed each unless stated, exact calibration: NEES 0.009 to 0.05 on planar outlines without strong glare (E3 and E4 presets), 0.81 under strong glare (`e4_specular_glare`), and 2.15 with 65.5 % coverage on the seam with a varying groove (`e5_variable_gap_adaptive_speed`). Tier A, a calibration error beyond the declared one: 197. For a 6-DoF pose the ideal is 6, not 1: a moving 3D part with the errors of a real arm gives 23 to 26 (N = 20), because a constant error is filtered as noise. Tier R, with the joint calibration covariance: 0.16 on one arm, 0.82 on the other.
- **Would answer it:** a state for constant errors, the joint calibration covariance in the loop, and stereo baseline and vergence terms, tested with the calibration drawn per seed. [Issue #77](https://github.com/VitalyVorobyev/vision-guidance/issues/77).

### T2 — Latency and staleness policy
- **Question:** Which rule should decide between tracking, predicting and holding as an observation ages?
- **Evidence:** tier B, one seed each. The limits are 0.25 s of staleness with a hysteresis of 0.02 s. The follower passes its orientation gate up to 40 ms of delay and fails from 80 ms. Pose reach stops at 240 ms.
- **Would answer it:** delay and clock-error sweeps over many scenes, for pose reach and contour following.

### T3 — Observability conditions
- **Question:** Which edge, surface and pose tasks can a given camera geometry recover, and how can the controller notice a loss before it fails?
- **Why:** near a flat part, tilt and translation look alike: 0.15 px of noise becomes millimetres at 0.30 m.
- **Evidence:** tier A, N = 200. Under point noise unfiltered IBVS succeeds in 112 runs and the hybrid law in 66. IBVS fails on large rotations about the optical axis.
- **Would answer it:** an online conditioning measure, tested as a predictor of failure on the Monte Carlo sets of pose reach.

### T4 — Verifying a re-acquisition proposal
- **Question:** What must a global proposal pass before it is accepted, above all when it lies close to a real edge?
- **Evidence:** tier B, one seed: a true proposal is accepted after a jump of 21 mm and 12°, and false ones 36 mm away are rejected.
- **Would answer it:** the rate of false acceptance over proposals 2 to 30 mm from the truth.

### T5 — Drift or a real change of geometry
- **Question:** How can the system tell slow visual drift (tracker bias, a moving glare spot) from a real change of the part?
- **Why:** a tracker can follow a drifting estimate while every quality signal stays good.
- **Evidence:** none.
- **Would answer it:** scenarios with a slow bias and with a real step, and a detector that separates them.

### T7 — A real workpiece with an independent reference
- **Question:** How should real images be recorded so that perception is measured against a reference that does not come from the method under test?
- **Evidence:** tier R, 94 images of calibration boards: the edge tracker holds 0.16 and 0.27 px against detected corners.
- **What is missing:** public datasets give neither a traceable reference nor a workpiece edge nor a closed loop. These need a cell.

### T8 — Deployment on the i.MX95
- **Question:** Does its neural accelerator support the operators a small model needs, attention in particular, and how fast is it? The data sheet says 8 eTOPS, partner pages say 2 TOPS.
- **Evidence:** none; nothing from this repository has run on the device.

## Research questions

### Q1 — When does a learned model choose the feature better, while classical refinement measures it?
- **Evidence:** tier B, 48 held-out scenes. With a teach image, classical outline matching fails on none. With only a click, SAM 3 fails on 3 and a threshold on 23.
- **Open:** parts that differ in appearance and not in outline; realistic materials.

### Q2 — Does using the covariance improve control?
- **Evidence:** no, for the one law that was tested (see T1).
- **Next:** only after T1, with a new controller and a gate set beforehand.

### Q3 — Slow global and fast local feedback
- **Question:** Does the loop stay stable with a global result that is 20 to 200 ms old, dropped frames and false proposals?
- **Evidence:** tier C, one sequence of 24 frames: a classical template was right in 16 of 19 visible frames, DINOv3 features in 15. Both rejected all occluded frames.
- **Open:** false proposals close to an edge (T4), several sequences.

### Q4 — Transfer of a taught path to a part variant
- **Evidence:** tier C, 16 held-out variants: DINOv3 features reach 5.8 mm mean error, similarity registration 10.5 mm (better on 11 of 16, p = 0.21). The target is 2 mm: registration meets it on 2 of 16, the learned features on none.
- **Next:** regularise the correspondences with the contour's topology, or use features of higher resolution.

### Q5 — Which guidance law tolerates which error?
- **Evidence:** tier B, N = 50: a hand-eye error of 3.9 mm and 1° defeats the pose-based laws and not the image-based ones. The 1° is a yaw about the optical axis. On rendered images a tilt of 1° defeats every law: 5.26 mm and 1.0° with IBVS, hybrid and PBVS. For IBVS and hybrid the cause is the outline fit behind the image features, which cannot represent a tilt. With corners measured directly (tier A, N = 200) IBVS and hybrid reject it, in 200 and 196 of 200 trials at 0.05 px of noise and in 112 and 65 at 0.15 px. The camera is scored, because the goal is a camera pose. For a goal given in part coordinates the tool misses with every law (seed 703): by 3.67 mm and 1.0° with the image-based laws, 2.55 mm with PBVS and 2.10 mm with look-then-move. An adaptive image-based law passed 22 of 30 trials against 23 for the fixed one and was removed.
- **Next:** more part shapes, clutter and motion; a goal in part coordinates as a task of its own.

### Q6 — Active optical inspection
- **Question:** Does choosing the view from the expected information beat a fixed view on shiny or curved parts?
- **Evidence:** tier B, N = 30: tilting the camera away from glare lost to the fixed view (better on 5 of 30). A second wrist camera won 30 of 30 on new scenes across the path (0.064 against 0.298 mm), but glare moves the height it measures by up to 6.4 mm: 24 of 30 runs pass with the height scored, and none of 30 on the fixed scene.
- **Next:** a view rule driven by a calibrated covariance; needs T1.

### Q7 — Joint design of optics, algorithm and control in simulation
- **Evidence:** none.

### Q8 — A small distilled model on the i.MX95
- **Question:** Does a distilled INT8 model keep the task error and meet the latency on the device? Which narrow task is worth distilling?
- **Depends on:** T8, and on a task where a learned model helps (Q1).

### Q9 — Learned depth or stereo for uneven surfaces
- **Evidence:** tier C, one stereo pair of a raised, tilted steel bracket: calibrated sparse stereo is off by 0.72 mm and 1.4°.
- **Open:** learned dense stereo on glossy surfaces without texture. The candidate model needs CUDA.

## Not yet an experiment

- Which benchmark exposes the failures that matter in production and that segmentation, pose and tracking metrics hide?
- How can semantic correspondence become traceable local geometry without a CAD model? (Q4)
