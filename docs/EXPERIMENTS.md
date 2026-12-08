# Experiments and demonstrators

Each experiment has a classical baseline, a hypothesis worth testing, a reproducible scenario and independent task-level ground truth. Prefer small experiments that can be shown at a sprint review. Report failure cases, not just selected successful videos.

This document is the experiment **design**. Each section ends with an *Implementation status* note saying what exists, at which evidence tier ([ADR 0008](dev/adr/0008-fidelity-vocabulary.md)), and which called-for comparisons are not implemented. Measured numbers are in [`docs/dev/status.md`](dev/status.md); planned work is in [`docs/ROADMAP.md`](ROADMAP.md). All results so far are tier A or tier B simulation. Learned models have been run in exactly one experiment — the L1 clutter/texture acquisition study under E2 — offline, on tier B images, through frozen prior files ([ADR 0010](dev/adr/0010-offline-learned-prior-protocol.md)); every other experiment is classical.

## E0 — Ideal visual feedback

Use exact projected features with optional perturbations. Start with a fixed target and an eye-in-hand camera; converge from multiple initial errors. Compare PBVS and IBVS on the same task when feasible, then feedforward plus feedback for motion along a straight line. Vary gains, depth assumptions, calibration, delay, dropouts, initial pose and singularity proximity. Measure convergence, overshoot, settling time, residual and command saturation. Establish that the next simulated pose depends on the observation and that an injected disturbance is corrected. Include a lost-observation case.

> **Implementation status (tier A).** Implemented: `e0_pbvs_converge`, `e0_ibvs_converge`, `e0_line_follow_disturbance`, `e0_calibration_mismatch`, `e0_lost_observation_stop`, latency sweep. Convergence from **multiple** initial errors and a hybrid 2.5D law are implemented in the G1 pose-reach family (below). Not implemented: gain / depth-assumption / singularity-proximity sweeps. These are roadmap item G1 (pose reach with guidance-law comparison).

## G1 — Pose reach with guidance-law comparison

Detect a planar part of known shape at an unknown pose and bring the eye-in-hand camera to a specified pose relative to it, from a start pose that is off in position, orientation and stand-off. Run the same seeded conditions through four guidance laws — look-then-move, PBVS, IBVS, hybrid 2.5D — each with and without the target pose filter, and compare them by Monte Carlo: success rate against a declared tolerance, final error quantiles, time to converge, path length, peak speed, loss of the part from view, saturation and singularity events. Vary one perturbation per scenario: none, hand-eye error, measurement latency, a wide start box.

> **Implementation status (tiers A and B).** Implemented: `g1_pose_reach_reference` and `g1_pose_reach_wide_start` (tier A, exact projected model points plus pixel noise), `g1_pose_reach_nominal`, `g1_pose_reach_calib_mismatch`, `g1_pose_reach_latency` (tier B, part pose measured from the rendered image by contour registration); `vg-cli run <scenario> --law <law> [--estimator]` and `vg-cli pose-reach-mc`. Definitions are in [ADR 0009](dev/adr/0009-pose-reach-and-guidance-law-interface.md). Not implemented: other part shapes, clutter/occlusion/photometric stress, a moving part, online depth or plane-normal estimation. The Studio shows single runs, the law comparison and Monte Carlo trials.

## E1 — External-camera metric guidance

A camera observes a table with lines, circles and known planar parts in arbitrary positions. Use LSD, robust fitting, shape matching, segmentation and calibrated pixel-to-plane projection. Generate a metric inspection path and execute it with the simulated robot. Compare nominal paths to the actual edge and executed path in the object's frame. Vary scale, rotation, perspective and calibration error. No live visual feedback is required for the first version; it is an open-loop baseline.

> **Implementation status (tier B).** Implemented: `e1_external_line_open_loop` (LSD line, calibrated pixel-to-plane, open-loop execution). Not implemented in E1 itself: circles, known planar parts by shape matching, and sweeps over scale, rotation, perspective and calibration error. Roadmap item G2a.

## E2 — Unknown planar contour

Generate a procedural part library (plates, brackets, holes, slots, concavities, rounded and sharp corners). Select an object with a click, ROI or prompt. Compare thresholding/connected components with promptable segmentation (e.g. SAM family) and reference-based perception (e.g. DINO features). Extract an ordered mask boundary, then refine on native pixels. Compare raw masks, refined curves and metric offset paths. Test topology, winding, clipping, holes, self-intersections, distractors, blur and partial occlusion. Clearly define which edge or loop is to be followed. No CAD model of the particular test part is provided to the guidance algorithm.

> **Implementation status (tier B).** Implemented: procedural shapes (kidney, L-bracket, plate with hole, plate with distractor), Otsu + boundary tracing + two-pass `EdgeTracker` refinement, offset curves with defect diagnostics (`vg-cli e2-suite`), and a refinement ablation from a **simulated** coarse prior (`vg-cli e2-hybrid`, `e2_hybrid_textured_ablation`).
>
> **Learned comparison (tier B, offline, roadmap L0 / L1).** `vg-cli learned-scenes` renders 49 seeded cluttered scenes (the E2 cluttered frame plus `clutter`, `low_contrast` and `glare` families; 13 development, 36 held-out) with a kidney or L-bracket target among two or three distractors. The Python sidecar runs real models on the PNG files and freezes their proposals: SAM 3 by text phrase, SAM 3 and SAM 2.1 (Hiera tiny) by one click, DINOv3 ViT-S/16 by one teach image (alone, and feeding its selected point to SAM 2.1). `vg-cli learned-eval` replays them, applies the same classical refinement to every proposal and scores them against three classical methods (largest thresholded component; illumination flattening + component selection by a taught shape descriptor; flattening + component at the operator click) and the simulated prior. Selection by click and by reference image are thereby implemented; selection by ROI is not. Design, gate and reading: [`docs/research/learned-vision-track.md`](research/learned-vision-track.md); numbers: [`docs/dev/status.md`](dev/status.md).
>
> **Not implemented:** any learned model on a tier C or R image; self-intersection and partial-occlusion tests; touching parts; text prompts for parts with real names. The suite scenario does not apply its configured path offset. Roadmap items P1, P8, L1, L2 and defect H1.

## E3 — Dynamic object tracking

A part moves and rotates independently of the robot. Compare existing shape/template matching and masked translation/similarity registration with sparse point tracking and learned point trackers (e.g. CoTracker or TAPIR). Test velocity, acceleration, viewpoint changes, occlusion, drift and reacquisition. Investigate combining infrequent global localization with fast local tracking. Measure identity continuity, metric pose error, false locks, latency and resulting robot-following error. Keep external calibration targets as an optional reference baseline, not a requirement for unknown objects.

> **Implementation status (tier B).** Implemented: constant-velocity and sinusoidal part motion with a delay-compensating estimator, local re-registration (`corr::displacement`), slow global `ShapeMatcher` relocalization behind a geometric verification gate, and injected false proposals (`e3_*` scenarios).
>
> **Not implemented:** sparse point tracking and learned point trackers (CoTracker, TAPIR) — the comparison is classical only. Viewpoint change and drift studies are missing. Roadmap items G4, P3, L3.

## E4 — Eye-in-hand contour following (central milestone)

The external camera supplies a rough contour and initial approach pose. A robot-mounted camera sees a local segment; the robot moves tangentially while correcting lateral offset and yaw. Initially assume a known planar surface and fixed working distance. Compare open-loop path execution, classical local calipers/edge tracking, PBVS, IBVS and a hybrid approach. Extend from a straight line to curved edges, corners and a moving part. Test local loss of visibility, distractors, imperfect initialization and calibration mismatch. For a closed contour, explicitly define direction and termination; use a reachable test geometry and a corner policy.

The demonstration succeeds when the simulated robot follows a held-out shape using image-derived observations, maintains the desired offset and orientation within a declared tolerance, and safely holds/stops rather than confidently following a wrong edge. Log truth independently. Show that feedback improves on open-loop execution under at least one controlled disturbance.

> **Implementation status (tier B).** Implemented: `e4_eye_in_hand_contour_follow` vs `e4_open_loop_baseline` under a step disturbance, occlusion hold/stop, photometric and timing stress baselines, and a fixed-view specular-glare scene (`e4_specular_glare`). The uncertainty ablation and the active viewpoint under glare were implemented, found to give no benefit at `N = 30`, and removed on 2026-12-08 (`F17`, `F18`; numbers in `docs/dev/status.md`). The milestone criterion — feedback improves on open loop under a controlled disturbance — is met in simulation (0.485 mm vs 1.466 mm RMS).
>
> **Not implemented:** PBVS / IBVS / hybrid variants of contour following (one contour-following law exists), an explicit corner policy, distractor tests in the live loop. Roadmap items G2, G5, P5–P7.

## E5 — 3D surface and edge following

Use virtual calibrated stereo or laser triangulation to observe spatial curves and nearby surface geometry. Compare reconstruction to exact depth, surface points and normals. Estimate a continuous right-handed local frame, preserving tangent direction and normal sign. Follow at fixed stand-off with desired orientation relative to the surface. Start with a tilted plane, then curved surfaces and spatial seams. Test missing depth, grazing rays, sparse support and degeneracy. Monocular learned depth may be compared, but its metric scale and uncertainty must be independently established; a curve alone cannot provide a physical surface normal.

> **Implementation status (tier B).** Implemented: calibrated laser-stripe triangulation on a tilted plane and a curved panel with a V-groove seam, sign-continuous normal, calibration-mismatch study and a grazing-ray guard (`e5_*` scenarios).
>
> **Not implemented:** virtual stereo, and any learned monocular depth comparison — neither is on the roadmap (laser triangulation is the only 3D sensor modelled). Missing-depth and sparse-support tests are not implemented, and frame dropouts and part disturbances have no effect in the laser runner (defect H2). Roadmap items G3, P4.

## E6 — Visual teach and repeat

Teach an inspection path on a reference part using a selected contour or keypoints. Transfer it first across rigid changes, then across related but geometrically different parts. Compare shape matching/registration with learned dense correspondence (e.g. DINO family), and refine correspondences with classical geometry. Evaluate semantic correctness of the selected feature as well as metric deviation and task success. Split test geometries by part family or design variation to avoid leakage.

> **Implementation status (tier B).** **Teach-and-repeat is not implemented.** There is no teach phase, no stored reference, and no transfer step. The two scenarios in this family, `e6_prior_guided_acquisition_moved` and `e6_prior_guided_acquisition_scaled` (formerly `e6_teach_repeat_rigid` / `e6_teach_repeat_variant`), acquire a moved or scaled plate afresh from a simulated coarse prior and then follow an offset path closed-loop.
>
> **Not implemented:** shape-matching/registration transfer of a taught path, learned dense correspondence (DINO family), semantic-correctness evaluation, part-family splits. Roadmap items G6 and L4. The L4 experiment (DINOv3 dense correspondence against similarity registration on scaled and modified variants) is designed in the roadmap and not run; the one DINOv3 experiment that has run is one-shot part *selection* in the L1 study above, which is not path transfer.

## E7 — Embedded and physical deployment

This track can begin in parallel after the first stable perception pipeline. Compare desktop and embedded outputs using identical recorded inputs and frozen models. Investigate compact models, distillation and quantization for Toradex i.MX95. Measure latency distributions, throughput, memory, supported operators, quality loss and thermal stability on-device. Then bring up physical camera and robot adapters in a controlled cell with verified calibration, conservative limits and independent safety protections. Repeat simulated tests on measured real scenes and report sim-to-real discrepancies.

> **Implementation status.** Nothing in E7 has been run. What exists: a PNG replay manifest (`vg-cli replay-dataset`) tested on tier B frames only, and a log comparison (`vg-cli diff-embedded`) self-tested on a perturbed copy of a desktop log. There are no recorded real inputs, no frozen models, no device measurements and no physical adapters. Roadmap tracks 4 and 5.

## Evaluation protocol

State the evidence tier (A, B, C, R or L) of every reported number. Use seeded parameter sweeps and Monte Carlo scenarios. Separate development and held-out scenes; freeze settings before the held-out comparison. Retain configuration, software versions, model/weight identifiers and licenses, logs and representative failure examples. Add small deterministic CI fixtures and keep expensive renders or model evaluations optional.

| Metric | Definition / reporting |
|---|---|
| Path error | Signed lateral or cross-track error, RMS, p95 and max in mm; measured in the task/object frame against independent truth. Report progress/coverage separately. |
| Orientation error | Signed planar yaw or angular distance on SO(3), with tangent/normal conventions stated. |
| Stand-off error | Distance relative to the actual local surface where observable. |
| Tracking | Coverage, false locks, lost frames, drift and reacquisition time; separate predicted and observed samples. |
| Perception | Boundary distance, bias, mask topology, correspondence or pose error; IoU alone is insufficient. |
| Control | Settling time, overshoot, saturation, command smoothness, joint-limit margins and task completion. |
| Timing | Capture-to-observation, observation-to-command, command-to-motion, end-to-end latency and p50/p95/p99; simulated and wall-clock time separately. |
| Robustness | Success rate with stated scenario distribution, denominators, seeds and failures. |

Initial illustrative planar goals: 1 mm cross-track RMS and 3 degrees orientation error, then investigate 0.1 mm and 0.5 degrees where optics, calibration, motion and measurement support them. These are research targets, not guaranteed tolerances; establish the actual baseline and declare test conditions before using them as gates. Sweep visual update rate and latency rather than assuming a particular controller frequency.
