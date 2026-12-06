# Roadmap

This is the single planning document for `vision-guidance`. It replaces the earlier increment list (kept as a mapping in [Appendix A](#appendix-a--history-increments-112-and-experiments-e0e7)). Measured numbers live in [`docs/dev/status.md`](dev/status.md); this file says what each item is for, how it is judged, and where it stands.

## Where we are

Everything measured so far is **simulation at evidence tier A (analytical) or tier B (synthetic image)** — see [ADR 0008](dev/adr/0008-fidelity-vocabulary.md) for the five tiers. Inside that limit the platform has a deterministic closed-loop UR5e simulation, classical perception built on `vision-metrology`, PBVS / IBVS / contour / laser-seam controllers, a delay-compensating estimator, covariance propagation, a tested replay format and the Guidance Studio.

What does **not** exist:

- **Learned models have run only offline, on tier B images, in one study** (track 3, L0–L1: SAM 3, SAM 2.1, DINOv3 through frozen prior files). No learned model is in any closed-loop scenario. The older "hybrid" and "frozen prior" results (P8, E6) use a coarse prior that the evaluation harness derives from ground truth and then perturbs (`provider = "truth_perturbed_sim"`).
- **No real image has been processed.** The replay format has only been exercised on frames from the tier B rasteriser.
- **No physically based rendering** (tier C), **no hardware** (tier L), **no embedded device run.** The i.MX95 "parity" check has only compared a desktop log with a perturbed copy of itself.
- Robot motion is kinematic with velocity/acceleration limits and optional first-order lag. There are no dynamics, collisions or contact.

Results at tier A or B are statements about the simulator. None of them is a claim about a real cell.

## How to read the tables

- **Status**: `done` — the acceptance gate is met by a test or command in this repository; `partial` — part of the gate is met, the missing part is stated; `open` — not started.
- **Evidence tier**: the highest tier at which the item has been measured (A, B), or the tier it targets when open. `—` means no measurement is involved.
- Gates marked *proposed* are targets to be frozen before the first held-out run. They are not results.

## Now / Next / Later

| When | Items | Why this order |
|---|---|---|
| **Now** | The open G1 items listed in track 1 | G1 pose reach with guidance-law comparison is implemented and measured at tiers A and B (`g1_pose_reach_*`, `vg-cli pose-reach-mc`, [ADR 0009](dev/adr/0009-pose-reach-and-guidance-law-interface.md)) and shown in the Studio (single run, law comparison, Monte Carlo trials with convergence-basin plots). |
| **Next** | S2 the book; track 3 follow-ups (classical glare remedy on the L1 scenes, then L4) | Each is independent of the others and needs no hardware: the book lacks chapter 11; L0 and the first L1 answer exist at tier B, and the learned win found there (glare) has not been challenged by a classical remedy. (R1, real UR5e meshes in the Studio, is implemented; see track 4 for what is checked by tests and what was only looked at.) |
| **Later** | R2 tier C rendering, R3 tier R real data, E2–E4 embedded device work, tier L hardware | These need a renderer pipeline, recorded data or physical devices. Their interfaces exist; evidence does not. |

Open defects listed under [Engineering hygiene](#engineering-hygiene-open-defects) are small and can be taken at any time.

## Track 1 — Guidance tasks

| Item | Goal | Acceptance gate | Status | Tier |
|---|---|---|---|---|
| **G1 Pose reach with guidance-law comparison** | Bring the camera to a specified pose relative to a **detected** object, starting from an imperfect pose, and compare guidance laws on identical conditions: look-then-move (one measurement, then open-loop motion), PBVS, IBVS, hybrid 2.5D; each with and without the target pose filter. | Met at tiers A and B. Seeded Monte Carlo (`vg-cli pose-reach-mc`, base seed 1000) over random part poses and start poses, tolerance 1.0 mm / 0.5°; per law: success rate with numerator/denominator, final error p50/p95, time to converge, FOV-exit, lost-frame and saturation figures. Part pose measured from tier B images (max error 0.009 mm / 0.040° over 24 draws). Results (full tables in [`status.md`](dev/status.md)): tier B nominal and 118 ms latency — every law 50/50; tier B hand-eye error with 3 mm stand-off component — IBVS and hybrid 50/50, look-then-move, PBVS and every law fed through the pose filter 0/50 (final error 3.0 mm); tier A with independent 0.15 px point noise — unfiltered IBVS 112/200 and hybrid 66/200, all others 200/200; tier A wide start box — hybrid + filter and look-then-move 200/200, PBVS 184/200, IBVS 101/200 (part leaves the image, singularity guard, stop). Gates: `crates/vg-eval/tests/g1_pose_reach.rs`. **Open:** Studio views (frontend); one part shape and a planar, static, untextured part only; IBVS depth is the constant goal stand-off and the hybrid law takes the plane normal from the task (no online depth or normal estimation); no clutter, occlusion or photometric stress in the G1 family; tier B Monte Carlo is N = 50 on one base seed; no moving part; no tier C/R/L evidence. | partial | B |
| G1a Setpoint convergence on exact features | PBVS and IBVS converge on a fixed four-point target from one start offset. | `e0_pbvs_converge` final error ≤ 0.5 mm, `e0_ibvs_converge` ≤ 0.8 mm (measured 0.040 mm and 0.483 mm). One start pose, exact projected features. | done | A |
| **G2 Planar contour following** | Follow a previously unseen planar contour with a wrist camera, correcting lateral offset and yaw live, and beat open-loop execution under a disturbance. | `e4_eye_in_hand_contour_follow` ≤ 1.0 mm cross-track RMS and lower RMS than `e4_open_loop_baseline` (0.485 mm vs 1.466 mm). Hold then stop on loss (`e4_occlusion_hold_stop`). | done | B |
| G2a External-camera open-loop guidance | Locate an edge or contour once in an overhead image and execute the path without feedback. | `e1_external_line_open_loop` ≤ 0.5 mm RMS (0.044 mm); `e2_unknown_contour_suite` boundary RMS per shape (0.028–0.042 mm). | done | B |
| G2b Offset-path following | Follow a path at a metric offset from the measured contour. | Offset applied and verified against truth. Met by the two E6 scenarios (−2.5 mm offset, 0.152 / 0.212 mm RMS). **Not** met by `e2_unknown_contour_suite`, which sets `contour_offset_mm = -3` and then follows the un-offset contour. | partial | B |
| **G3 3D laser seam following** | Follow a seam on a 3D surface with a calibrated laser stripe, holding stand-off and orientation to the estimated surface. | `e5_tilted_plane_laser` ≤ 0.6 mm, `e5_curved_surface_seam` ≤ 1.0 mm cross-track RMS with zero normal flips; grazing rays rejected with Hold → Stopped (`e5_grazing_ray_guard`). Open: dropout and workpiece-disturbance settings have no effect in the laser runner, so loss recovery and moving parts are untested in 3D. | partial | B |
| **G4 Dynamic targets** | Follow a contour on a part that moves while being traced, with delayed measurements. | `e3_dynamic_constant_velocity` ≥ 2× lower RMS with the estimator than without (0.142 mm vs 0.900 mm); `e3_dynamic_sinusoidal` within gate; recovery after occlusion and part jump (`e3_multirate_occlusion_recovery`); zero accepted false relocalization proposals (`e3_false_proposal_rejection`, now enforced by the gate). | done | B |
| G5 Active viewpoint under glare | Tilt the camera within a small cone to move directional glare off the edge while following a planar contour. | `e4_active_glare_avoidance` beats the same run with a fixed view (0.778 mm vs 0.812 mm RMS, mean observation quality 0.503 vs 0.468). The margin is small and comes from one seed; a multi-seed comparison is open. | partial | B |
| G6 Teach and repeat | Teach a path on a reference part and reproduce it on moved or varied parts. | Requires a teach phase that stores a reference and a repeat phase that transfers it. **Neither exists.** The two E6 scenarios acquire the part afresh from a simulated prior; they are prior-guided acquisition, not teach-and-repeat. Depends on L4. | open | B |

## Track 2 — Classical perception and uncertainty

| Item | Goal | Acceptance gate | Status | Tier |
|---|---|---|---|---|
| P1 Contour extraction | Ordered, subpixel, metric contour of an unknown planar part with holes, concavities and distractors handled. | `vg-cli e2-suite` passes on four shapes with refined RMS 0.028–0.042 mm against 0.35–0.37 mm for the pixel staircase. | done | B |
| P2 Local edge tracking | Measure the edge near its predicted position in every wrist-camera frame; report loss explicitly. | Used by every closed-loop tier B scenario; loss reported as `Lost` / `OutOfView`. | done | B |
| P3 Re-acquisition after loss (classical) | Recover tracking after occlusion or a part jump using local re-registration and global shape matching, verified against the live image. | `e3_multirate_occlusion_recovery` passes (4 recoveries, 2 via global proposals); all 3 injected false proposals rejected. This is the classical baseline for L3. | done | B |
| P4 Laser triangulation and surface frame | Stripe extraction, metric 3D profile, seam point, tangent and sign-continuous normal. | E5 gates above. The normal is built from the stripe direction and the travel tangent, not from an independent surface fit. | done | B |
| P5 Uncertainty propagation | Propagate measurement and calibration uncertainty to task space and report it honestly. | NEES near 1 and 95 % coverage near 95 %. **Measured: mean NEES 0.018 (no calibration error) and 0.221 (with mismatch), coverage 100 %.** The covariance is conservative by a wide margin, so it is safe but not calibrated. | partial | B |
| P6 Covariance-aware control | Use the propagated uncertainty to modulate speed, gain and gating. | On `e4_uncertainty_ablation` the covariance-aware policy beats the nominal one (0.252 vs 0.267 mm RMS). It does not beat the simple heuristic hold policy (0.131 mm) on the same scenario. One seed. | partial | B |
| P7 Perturbation models and benchmark | Staged latency, burst drops, servo lag, joint bias, texture, glare, motion blur; multi-seed benchmark. | `vg-cli bench` runs four scenario/tier pairs deterministically. The recorded baseline uses 3 seeds per pair — enough for regression tracking, not for a success-rate claim. | done | A, B |
| P8 Classical coarse-prior refinement | Turn a coarse boundary (several pixels wrong) into a subpixel contour. | `vg-cli e2-hybrid`: refined RMS 0.457 mm vs 1.414 mm for the unrefined prior (3.09×). The coarse boundary is a truth-perturbed simulation, so this measures the refinement stage only. | done | B |

## Track 3 — Learned perception (offline research track)

**Rule of the track.** Learned models run offline in the Python sidecar (`ml/`). They write frozen prior files whose provenance fields name the real model, the exact weights revision and the licence. The Rust runtime only replays those files and refines them with classical geometry ([ADR 0010](dev/adr/0010-offline-learned-prior-protocol.md)). **Learned models propose; classical subpixel refinement measures.** A model earns a place in a pipeline only where it **lowers the failure rate without degrading metric accuracy** against the strongest classical method that receives the same operator input, on the same images. Negative results are recorded.

**State.** Three real models have run, on tier B synthetic images only: SAM 3 (`facebook/sam3`, SAM License), SAM 2.1 Hiera tiny (`facebook/sam2.1-hiera-tiny`, Apache-2.0) and DINOv3 ViT-S/16 (`facebook/dinov3-vits16-pretrain-lvd1689m`, DINOv3 License). The survey of the other candidate families (open-vocabulary detection, point tracking, novel-object 6D pose, depth, feature matching), with licence, cost and a verdict each, and the full reading of the L1 result are in [`docs/research/learned-vision-track.md`](research/learned-vision-track.md). Tier B images are far from the models' training distribution and kinder to classical vision than a real cell; nothing below transfers to tier C, R or L.

| Item | Goal / research question | Classical baseline | Metric and gate | Status | Tier |
|---|---|---|---|---|---|
| **L0 Real-model prior pipeline** | Run real models in the sidecar on rendered frames, export frozen priors with true provenance, replay them in Rust. | — | **Met.** `vg-cli learned-scenes` writes PNG scenes and a truth-free `scenes.json`; `vg-ml-export-study` (extra `learned`) runs SAM 3, SAM 2.1 tiny and DINOv3 ViT-S/16 on CPU and writes 245 (scene, method) entries with model id, weights revision and SHA-256, licence, device, library versions, prompt, image hash and run time; `crates/vg-eval/tests/l1_learned_priors.rs` replays them with no Python and reproduces the committed `results.json` and `gate_heldout.json`; the model-free pytest suite validates every file against the schema and manifest and runs in CI. The single-image backends `sam2` and `sam3` work behind `vg-ml-export` and the HTTP server; `dino` stays reserved there (it needs a teach image). | done | B |
| **L1 Clutter and texture acquisition** | Does a promptable segmenter or a feature-based selector find the right part where classical acquisition fails, at equal accuracy after refinement? | Existing: Otsu + largest component (`classical_otsu_largest`). Strongest cheap alternative, added for this study: illumination flattening + component selection by a taught shape descriptor (`classical_flat_shape_select`) or by click (`classical_flat_click`). | **Gate (frozen before the held-out run, [`l1-gate-preregistration.md`](research/l1-gate-preregistration.md)):** on 36 held-out scenes, failure = symmetric boundary RMS > 2.0 mm; a learned `:refined` row passes with (a) strictly fewer failures than the classical comparator with the same operator input and (b) mean refined RMS on common scenes ≤ comparator + 0.02 mm. **Result (held-out, failures):** existing baseline 28/36; flattened classical 11/36 (0/24 on clutter and low-contrast scenes, 11/12 on glare scenes); SAM 2.1 tiny by click 3/36 — pass; SAM 3 by click 3/36 — pass; SAM 3 by text 7/36 — pass, not significant (6 vs 2 discordant scenes); DINOv3 → SAM 2.1 10/36 — passes by one scene, not a meaningful difference; DINOv3 alone 18/36 and DINOv3 → classical component 15/36 — fail. Refined RMS on common scenes 0.117–0.119 mm for the learned rows against 0.19–0.21 mm classical. **Reading:** the clutter/texture failure is solved classically; the learned win is confined to the procedural glare family, which tier B cannot model credibly, and the classical side was not given a glare remedy. The question is answered at tier B; it stays open where it matters. **Open:** classical glare remedy (saturation-aware mask, outline template matching) on the same scenes; touching / overlapping parts; tier C and R. | partial | B → C/R |
| **L1a DINOv3 one-shot part selection** | From one teach image and no template geometry, which object is the part? (Run inside L1.) | Shape-descriptor selection (`classical_flat_shape_select`). | Selected point on the right object, N/D; and the L1 gate for the pipelines built on it. **Result (held-out):** right object 29/36, distractor 7/36 (development: 12/13); the classical selector took a wrong component in 2/36 and declined in 2/36. **Negative result:** on parts that differ only in outline the classical descriptor is better. Re-test where appearance identifies the part or where no clean component exists. | done (negative) | B |
| L2 Named part with no template | Can a text prompt locate a part for which no shape template or teach image exists, well enough to start G1 pose reach? | None without a template. | Localisation success rate and resulting G1 pose-reach success rate over random scenes; gate: pose reach succeeds at a declared rate, with a lower one-sided 95 % bound stated, where the template-free classical pipeline cannot start. **Evidence so far (from L1):** SAM 3 with a tuned phrase finds the kidney in 18/18 held-out scenes and the bracket in 11/18; plain names ("L-shaped bracket", "bracket", "part") returned nothing on tier B images. Not connected to G1. Judge at tier C/R, where names correspond to appearance. | open | B → C/R |
| L3 Re-acquisition after loss | After occlusion or a jump, does a learned tracker, segmenter or feature-based pose initialiser recover faster or more reliably than classical shape matching? | P3 (`e3_multirate_occlusion_recovery`, `e3_false_proposal_rejection`). | **Design.** *Data:* the E3 occlusion / part-jump scenarios rendered as eye-in-hand sequences with clutter; frames at loss and at the first re-acquisition attempt exported like L1 scenes (protocol extended to sequences: one frozen proposal per exported frame). *Learned:* DINOv3 coarse pose initialisation (match the taught image's feature set to the frame, fit a similarity transform to matched patch centres) handed to the existing geometric verification gate; SAM 2.1 video memory as a second candidate. *Baseline:* P3 global `ShapeMatcher` proposals through the same gate. *Metric:* recovery rate, frames to recovery, false recoveries accepted by the gate. *Gate:* higher recovery rate with zero accepted false recoveries, and a discordant-pair sign test at p < 0.05. Meaningful only with textured parts. | open | B → C/R |
| L4 Teach and repeat on part variants | Can dense correspondence transfer taught path points from a reference part to a moved, scaled or modified variant? Gives E6 a real teach step (G6). | Similarity registration of the taught contour (`ShapeMatcher`), which is exact for rigid and scaled variants. | **Design.** *Data:* teach image of a reference part with K = 8 taught path points on its boundary; test images of (a) the same part moved, (b) uniformly scaled 0.8–1.3×, (c) modified variants — arm length, corner radius, hole position changed — so that no similarity transform maps reference to variant; ≥ 30 held-out images per class, development split separate. *Learned:* DINOv3 dense features, mutual-nearest-neighbour correspondence of taught points, then classical snapping of each transferred point to the refined contour. *Baseline:* similarity registration of the taught contour + the same snapping. *Metric:* per-point transfer error in mm against the variant's true corresponding boundary point; wrong-feature rate (point lands on a different edge or corner than taught). *Gate:* on class (c), lower wrong-feature rate (sign test p < 0.05) at equal metric error after snapping; on (a) and (b) no worse than the baseline. Needs a definition of "corresponding point" on a modified part that does not come from the method under test, and surface detail the rasteriser cannot draw; tier C preferred. | open | B → C/R |
| L5 Glare and low contrast | Does a learned prior keep the correct edge where glare or low contrast breaks thresholding or local edge tracking? | P2 with glare rejection, P6, G5; for acquisition, the flattened classical pipeline plus a glare remedy. | Tracking coverage, cross-track RMS and loss count under the photometric tier; for acquisition, the L1 gate with a significance requirement. **Evidence so far (from L1, tier B procedural glare):** thresholded acquisition fails 11/12 glare scenes, click-prompted SAM 2/12 and 3/12. Meaningful only at tier C or R. | open | C / R |

## Track 4 — Realism

| Item | Goal | Acceptance gate | Status | Tier |
|---|---|---|---|---|
| R1 Real UR5e meshes in the Studio | Draw the robot from its real link meshes instead of primitives. | Meshes with a compatible licence load in the 3D view and match the kinematic model's link poses. Visual only; no effect on results. **Checked by tests** (`crates/vg-server/tests/robot.rs`, `web/src/lib/robotScene.test.ts`): the run response carries one world pose per URDF link per step that equals `Workcell::link_poses_world` and puts `tool0` on the logged true TCP (≤ 1e-6, E4 and G1 runs, N-way comparison); the mesh endpoints serve only the files named by the manifest (present / missing / traversal); the page falls back to primitives when meshes are missing, fail to load or cannot be drawn at an interactive rate. **Only looked at** (Playwright screenshots, not an automated test): that the BSD-3-Clause meshes actually load and sit on those poses in the 3D view, in both themes. The meshes are not committed (`scripts/fetch-robot-meshes.sh` copies them from an `etendue` checkout), so CI cannot load them. | partial | — |
| R2 Physically rendered tracker input | Feed perception with images from an offline physically based renderer. | A tier C dataset in the replay manifest format, replayed through `vg-cli replay-dataset`, with tier B vs tier C error reported side by side on the same trajectory. | open | C |
| R3 Real replay data | Record real camera images with poses and calibration and replay them. | A tier R dataset with documented capture conditions; perception error reported against an independent reference. The ingestion path is tested on tier B frames only (0.187 mm RMS on 15 rasterised frames). | open | R |
| R4 Robot dynamics | Go beyond kinematic integration with limits and first-order lag. | Not planned until a task needs it. | open | — |

## Track 5 — Embedded i.MX95

| Item | Goal | Acceptance gate | Status | Tier |
|---|---|---|---|---|
| E1 Log comparison contract | A machine-checkable comparison between a reference log and a device log. | `compare_desktop_vs_device` / `vg-cli diff-embedded` accept small differences and reject large ones in a self-test on a perturbed copy of a desktop log. | done | — |
| E2 Complete the comparison | Compare everything that drives motion. | Angular twist, joint commands and yaw observations compared in addition to today's lateral error, sigma, linear twist and statuses. | open | — |
| E3 First device run | Build the Rust runtime for the device and replay a dataset on it. | A device-produced log passes E2 against the desktop log for the same replay dataset; latency distribution and memory reported. | open | B on device |
| E4 Compact model on the NPU | Run a distilled model from track 3 on the device. | Task-space error and latency measured on the device. Depends on L0–L1 and E3. | open | — |

**Evidence today: the contract exists; there is no device evidence of any kind.**

## Track 6 — Studio and book

| Item | Goal | Acceptance gate | Status | Tier |
|---|---|---|---|---|
| S1 Studio redesign | One screen that shows the task, the tracker's actual input image, the 3D scene and time-aligned telemetry. | Frames served are the images the tracker processed (`tracker_input`), scenario text comes from the backend, playback is real-time. Done in the Studio redesign PR. | done | — |
| S2 The book | An mdBook that explains the mathematics (frames, visual servoing laws, contour following, estimator, uncertainty), with references and live WebAssembly demos. | Book builds in CI; each chapter states the evidence tier of every result it quotes; at least one demo runs the Rust code in the browser. | partial | `book/`: preface, chapters 1–10 and 12, experiments catalogue (all 30 scenarios) and references written, with tier, seed and N on every number; CI job `book` builds it and checks internal links. Live WebAssembly demos in chapters 3 and 5 run the real Rust code (`crates/vg-wasm`, [ADR 0011](dev/adr/0011-wasm-demo-boundary.md)) with a native-vs-wasm parity check. Open: chapter 11 (stub), and the first CI and Pages runs (the workflows have not executed yet); demos were tried in Chromium only. |
| S3 Studio shows evidence labels | Make tier and prior provenance impossible to miss. | Tier letter in the scenario picker and run header; prior provenance badge shows `truth_perturbed_sim` for simulated priors. | done | — |

## Engineering hygiene (open defects)

Small, concrete, independent of the tracks above.

| Item | Defect | Fix | Status |
|---|---|---|---|
| H1 | `e2_unknown_contour_suite` sets `contour_offset_mm = -3` but the path follows the un-offset contour (the offset is used only when `contour.desired_lateral_offset_mm` is non-zero). | Apply the offset or remove the setting; verify against truth. | open |
| H2 | On the E5 laser scenarios the Studio's dropout and workpiece-disturbance controls are silent no-ops (the laser runner reads neither the occlusion window nor `object_motion`). | Implement them in the laser runner or reject the request. | open |
| H3 | `e4_open_loop_baseline` carries the closed-loop 1.0 mm gate and therefore always reports "failed" (1.466 mm). It is a comparison baseline, not a pass/fail scenario. | Give it its own gate or mark it as a baseline without a gate. | open |
| H4 | `Cargo.lock` is git-ignored, so builds are not reproducible beyond the two pinned upstream revisions (ADR 0001 amendment). | Commit the lockfile. | open |
| H5 | `PerturbedMaskPriorProvider` (a truth-fed simulation) lives in `vg-perception`. | Move it to `vg-eval` or `vg-sim`. | open |
| H6 | `RunSummary::prior_provenance` embeds a wall-clock time, so that one string differs between otherwise identical runs. | Drop the time from the label or zero it for deterministic providers. | open |
| H7 | CI does not run the Studio unit tests (`bun run test`). The sidecar's model-free `pytest` now runs in CI job `ml`. | Add the Studio test step. | partial |
| — | `e3_false_proposal_rejection` did not fail on an accepted false proposal. | Gate now fails when `false_recovery_count > 0`. | done |
| — | `e2_hybrid_textured_ablation` advertised a closed-loop default controller but runs open-loop. | Metadata now says open-loop; a test checks every scenario's advertised controller against its preset. | done |

## Opportunities from `docs/research.md`

[`docs/research.md`](research.md) ranks ten research directions. Each is mapped here to roadmap items or marked out of scope.

| Rank | Direction in `research.md` | Roadmap items | State |
|---:|---|---|---|
| 1 | Hybrid neural-to-subpixel contour following of unknown parts | P8 (classical half, done), L0 (done), L1 (partial) | Real masks refined classically reach 0.12–0.13 mm RMS at tier B (acquisition only, no closed loop). A learned model beats a competent classical pipeline only on procedural glare. Open: tier C/R, and following the acquired contour in the loop. |
| 2 | Uncertainty-aware visual guidance with calibrated geometry | P5, P6 | Partial: covariance is conservative, not calibrated; the benefit over a heuristic is not shown. |
| 3 | Multirate semantic/global + geometric/local feedback | P3 (classical global matcher), L3 | The multirate structure and verification gate exist with a classical slow channel. No semantic channel. |
| 4 | Semantic-to-metric task transfer between part variants | G6, L4 | Open; L4 experiment designed, not run. |
| 5 | Robust visual servoing under calibration/latency error | G1, G4, P7 | Partial: the systematic law comparison under hand-eye error and latency is measured in simulation (G1, tiers A and B). Open: robustness beyond the declared G1 conditions and any evidence above tier B. |
| 6 | Active optical inspection driven by uncertainty | G5 | Partial: glare-driven tilt on one seed; not driven by an information measure. |
| 7 | Simulation-driven optical/algorithm/control co-design | R2 | Open; needs tier C optics. Not planned beyond R2. |
| 8 | Embedded teacher→student perception on i.MX95 | E3, E4 | Open; depends on track 3. |
| 9 | Automatic local trajectory adaptation to varying surfaces | G3 | Partial: seam following on two synthetic surfaces. |
| 10 | VLA-supervised industrial inspection | — | **Out of scope.** No item; revisit only after tracks 1–3 hold at tier R. |

Also out of scope unless a later decision reopens them: stereo and learned monocular depth for E5 (laser triangulation is the only 3D sensor modelled), grasping and contact, reinforcement learning, ROS 2 integration.

## Definition of done for an item

A runnable scenario or command, deterministic tests where applicable, numbers recorded in `docs/dev/status.md` with scenario ID, seed, simulated and wall-clock duration and **evidence tier**, limitations stated next to the result, and the status in this file updated in the same PR. A gate that is not checked by code is not `done`.

## Appendix A — History: increments 1–12 and experiments E0–E7

The earlier roadmap listed twelve increments and marked 7–12 "Done". Their true status against their own gates:

| Increment | Original gate (abridged) | Now | True status | Reason |
|---|---|---|---|---|
| 1 Simulation loop | Observation changes motion; seeded runs reproduce; disturbance, delay, dropout tested | foundation of all tracks | done (A) | — |
| 2 Control baseline | PBVS / IBVS baselines, line following, sweep, explicit failure status | G1a, G4 | done (A) | One start pose only; the multi-start, four-law comparison is G1 (tiers A and B). |
| 3 Real image operators | External-camera localisation, metric motion, open-loop baseline | G2a | done (B) | — |
| 4 Unknown contours | Ordered metric contour and offset path; "compare classical and learned segmentation where practical" | P1, G2b, L1 | **partial** (B) | Learned segmentation is compared offline on tier B acquisition (L1); the suite scenario does not apply its offset (H1). |
| 5 Eye-in-hand feedback | Follow a held-out contour, beat open loop, hold/stop on loss | G2 | done (B) | — |
| 6 Dynamic tracking | "Classical/learned/hybrid tracking comparison"; latency and recovery reported | G4, P3, L3 | **partial** (B) | Classical only; no learned tracker. The false-recovery gate was not enforced until this clean-up. |
| 7 Perturbations and benchmark | Seeded reproducibility, documented baseline degradation | P7 | done (A, B) | 3 seeds per scenario. |
| 8 Uncertainty and covariance-aware control | Covariance-aware beats nominal under glare; "calibrated NEES" | P5, P6 | **partial** (B) | Beats nominal by 0.015 mm on one seed and loses to the heuristic; NEES 0.02–0.22 is conservative, not calibrated. (Not in the original audit; found while checking the numbers.) |
| 9 E3 dynamic tracking and recovery | ≥ 2× dynamic RMS reduction; 0 false recoveries | G4, P3 | done (B) | Gate on false recoveries now enforced. |
| 10 Hybrid neural-to-subpixel, E6 | "Hybrid beats coarse mask by ≥ 3×; cross-variant transfer" | P8, G6, L0, L4 | **partial** (B) | In the scenarios of this increment the prior is a truth-perturbed simulation (real models now run separately, offline, in L0/L1), the "frozen SAM2" fixtures were that simulation relabelled, the sidecar's `sam2` backend returned the NumPy baseline, and E6 has no teach phase. Only the classical refinement is shown. |
| 11 E5 laser surface/seam | ≤ 0.6 / ≤ 1.0 mm RMS; grazing-ray stop | G3, P4 | done (B) | Dropout and disturbance untested in 3D (H2). |
| 12 Active viewpoint, replay and i.MX95 contracts | Active glare improvement; "Mode C / ReplayedReal ingestion"; parity | G5, R2, R3, E1 | **partial** (B) | Active view shown on one seed in a planar E4 scenario (it was named E5). Replay tested on synthetic frames that were tagged as real. Parity compared a log with a perturbed copy of itself. |

Experiments in [`docs/EXPERIMENTS.md`](EXPERIMENTS.md):

| Experiment | Roadmap items | Status |
|---|---|---|
| E0 Ideal visual feedback | G1a, G4 (line following), then G1 | done at tier A for one start pose; multi-start four-law comparison measured in G1 (tiers A and B) |
| E1 External-camera metric guidance | G2a | done (B), line case |
| E2 Unknown planar contour | P1, P8, L1 | classical done (B); learned comparison run offline on tier B acquisition (L1, partial) |
| E3 Dynamic object tracking | G4, P3, L3 | classical done (B); learned comparison open |
| E4 Eye-in-hand contour following | G2, G5, P5–P7 | done (B) |
| E5 3D surface and edge following | G3, P4 | laser done (B); stereo and learned depth out of scope |
| E6 Visual teach and repeat | G6, L4 | open; current E6 scenarios are prior-guided acquisition |
| E7 Embedded and physical deployment | E1–E4, R3, tier L | contract only; no device or physical evidence |
