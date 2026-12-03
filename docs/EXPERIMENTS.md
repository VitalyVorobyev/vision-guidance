# Experiments and demonstrators

Each experiment has a classical baseline, a hypothesis worth testing, a reproducible scenario and independent task-level ground truth. Prefer small experiments that can be shown at a sprint review. Report failure cases, not just selected successful videos.

## E0 — Ideal visual feedback

Use exact projected features with optional perturbations. Start with a fixed target and an eye-in-hand camera; converge from multiple initial errors. Compare PBVS and IBVS on the same task when feasible, then feedforward plus feedback for motion along a straight line. Vary gains, depth assumptions, calibration, delay, dropouts, initial pose and singularity proximity. Measure convergence, overshoot, settling time, residual and command saturation. Establish that the next simulated pose depends on the observation and that an injected disturbance is corrected. Include a lost-observation case.

## E1 — External-camera metric guidance

A camera observes a table with lines, circles and known planar parts in arbitrary positions. Use LSD, robust fitting, shape matching, segmentation and calibrated pixel-to-plane projection. Generate a metric inspection path and execute it with the simulated robot. Compare nominal paths to the actual edge and executed path in the object's frame. Vary scale, rotation, perspective and calibration error. No live visual feedback is required for the first version; it is an open-loop baseline.

## E2 — Unknown planar contour

Generate a procedural part library (plates, brackets, holes, slots, concavities, rounded and sharp corners). Select an object with a click, ROI or prompt. Compare thresholding/connected components with promptable segmentation (e.g. SAM family) and reference-based perception (e.g. DINO features). Extract an ordered mask boundary, then refine on native pixels. Compare raw masks, refined curves and metric offset paths. Test topology, winding, clipping, holes, self-intersections, distractors, blur and partial occlusion. Clearly define which edge or loop is to be followed. No CAD model of the particular test part is provided to the guidance algorithm.

## E3 — Dynamic object tracking

A part moves and rotates independently of the robot. Compare existing shape/template matching and masked translation/similarity registration with sparse point tracking and learned point trackers (e.g. CoTracker or TAPIR). Test velocity, acceleration, viewpoint changes, occlusion, drift and reacquisition. Investigate combining infrequent global localization with fast local tracking. Measure identity continuity, metric pose error, false locks, latency and resulting robot-following error. Keep external calibration targets as an optional reference baseline, not a requirement for unknown objects.

## E4 — Eye-in-hand contour following (central milestone)

The external camera supplies a rough contour and initial approach pose. A robot-mounted camera sees a local segment; the robot moves tangentially while correcting lateral offset and yaw. Initially assume a known planar surface and fixed working distance. Compare open-loop path execution, classical local calipers/edge tracking, PBVS, IBVS and a hybrid approach. Extend from a straight line to curved edges, corners and a moving part. Test local loss of visibility, distractors, imperfect initialization and calibration mismatch. For a closed contour, explicitly define direction and termination; use a reachable test geometry and a corner policy.

The demonstration succeeds when the simulated robot follows a held-out shape using image-derived observations, maintains the desired offset and orientation within a declared tolerance, and safely holds/stops rather than confidently following a wrong edge. Log truth independently. Show that feedback improves on open-loop execution under at least one controlled disturbance.

## E5 — 3D surface and edge following

Use virtual calibrated stereo or laser triangulation to observe spatial curves and nearby surface geometry. Compare reconstruction to exact depth, surface points and normals. Estimate a continuous right-handed local frame, preserving tangent direction and normal sign. Follow at fixed stand-off with desired orientation relative to the surface. Start with a tilted plane, then curved surfaces and spatial seams. Test missing depth, grazing rays, sparse support and degeneracy. Monocular learned depth may be compared, but its metric scale and uncertainty must be independently established; a curve alone cannot provide a physical surface normal.

## E6 — Visual teach and repeat

Teach an inspection path on a reference part using a selected contour or keypoints. Transfer it first across rigid changes, then across related but geometrically different parts. Compare shape matching/registration with learned dense correspondence (e.g. DINO family), and refine correspondences with classical geometry. Evaluate semantic correctness of the selected feature as well as metric deviation and task success. Split test geometries by part family or design variation to avoid leakage.

## E7 — Embedded and physical deployment

This track can begin in parallel after the first stable perception pipeline. Compare desktop and embedded outputs using identical recorded inputs and frozen models. Investigate compact models, distillation and quantization for Toradex i.MX95. Measure latency distributions, throughput, memory, supported operators, quality loss and thermal stability on-device. Then bring up physical camera and robot adapters in a controlled cell with verified calibration, conservative limits and independent safety protections. Repeat simulated tests on measured real scenes and report sim-to-real discrepancies.

## Evaluation protocol

Use seeded parameter sweeps and Monte Carlo scenarios. Separate development and held-out scenes; freeze settings before the held-out comparison. Retain configuration, software versions, model/weight identifiers and licenses, logs and representative failure examples. Add small deterministic CI fixtures and keep expensive renders or model evaluations optional.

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
