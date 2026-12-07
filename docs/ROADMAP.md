# Roadmap

The planning documents of `vision-guidance` are split by job:

| Document | Answers |
|---|---|
| **this file** | Where the project is going, in which order, and how each item is judged (goal, acceptance gate, status, evidence tier). |
| [`docs/BACKLOG.md`](BACKLOG.md) | What concrete work is queued: defects (H*), chores (C*), capability gaps (F*), with size and GitHub issue. |
| [`docs/OPEN-PROBLEMS.md`](OPEN-PROBLEMS.md) | What we do not know yet: open technical problems (T*) and research questions (Q*), with the evidence so far and what would answer them. |
| [`docs/dev/status.md`](dev/status.md) | Measured numbers, with scenario, seed, N and evidence tier. |
| [`docs/dev/roadmap-history.md`](dev/roadmap-history.md) | The earlier increments 1–12 and experiments E0–E7, and how they actually stand. |

## Where we are

Everything measured so far is **simulation at evidence tier A (analytical) or tier B (synthetic image)**; the five tiers are defined in [ADR 0008](dev/adr/0008-fidelity-vocabulary.md). Inside that limit there is a deterministic closed-loop UR5e simulation, classical perception on `vision-metrology`, PBVS / IBVS / hybrid 2.5D / look-then-move / contour / laser-seam controllers, a delay-compensating estimator, covariance propagation, a replay format, the Guidance Studio and the book with live WebAssembly demos.

Not yet: a learned model in any closed loop (they ran offline only, in one tier B study, L0–L1); any real or physically rendered image; any embedded-device or hardware run; robot dynamics, collisions or contact. Results at tier A or B are statements about the simulator, not about a real cell.

## Direction

The project's thesis, from [`docs/research.md`](research.md), is **precision intelligent visual guidance**:

- **Learned models propose, classical geometry measures.** A model chooses the feature, the part or the correspondence. Calibrated, subpixel classical methods measure it, and their output is what drives the robot.
- **Uncertainty and time are part of the contract.** Every observation carries its capture time, its quality and a covariance that should be honest. The controller acts on those, and it stops when the geometry is not observable.
- **Evidence before claims.** Each result is labelled with its tier. A comparison only counts against the strongest classical baseline given the same operator input, with N, seeds and bounds stated.

## Milestones

| Milestone | Content | Exit gate |
|---|---|---|
| **M0 Clean slate** (done 2026-12-06) | The work through the book and the L0/L1 study is on `main` (PR #11), the book is published on GitHub Pages, the chores H4 and H7 are done, and the planning docs are split into roadmap, backlog and open problems, with GitHub issues. | Only `main` exists locally and on GitHub. CI is green, including the first runs of the `ml` and `book` jobs. |
| **M1 Honest baselines** (done 2026-12-06) | Fixed all 25 M1 defects and chores (`H1, H3, H5, H6, H8–H19, H21–H26, H28, C9, T9`): 2-state linear velocity Kalman filter, live-frame Tier-3 verification, `1/N` + `table_z_sigma_mm` ray-plane covariance & per-frame NEES/coverage, un-confounded `N=30` `vg-cli study` runs with Wilson/Student-t bounds and sign tests, `SafetyMonitor` reset + staleness hysteresis, and all M1 scenario gates (`14/14` passing in `vg-cli suite --strict`). | Every number in `status.md` can be reproduced by a repository command (`vg-cli`), and `status.md` is re-measured in `--release`. No open H item remains. |
| **M2 Close L1 at tier B** (done 2026-12-06) | Tested classical glare remedies (`Q1a`), touching & overlapping parts (`Q1b`, 16 scenes), and full `Shading::Lit` offline export across all 5 learned models (`C10`, 65 scenes, 325 entries). Taught `OutlineMatchPriorProvider` (`ShapeMatcher`) scored `0/36` (Flat) and `0/48` (Lit+Overlap), closing the L1 gap whenever a teach image exists; click-only SAM (`3/48`, `p<0.0001`) retains a verified edge without a shape template. Published a **no-go** for L3/L4 at tier B (wait for tier C / stereo). | `vg-eval` `l1_learned_priors.rs` replays both `l1_clutter` and `l1_clutter_lit` deterministically without Python; outcome & L3/L4 go/no-go recorded in [`learned-vision-track.md`](research/learned-vision-track.md). |
| **Stereo across guidance** (done 2026-12-06) | Make calibrated stereo (robot wrist, ceiling, and dual rigs via `etendue_scene::RigLayout` + `FrameGraph`) a first-class sensor/pose-measurement axis across `G1`, `G2`, and `G3` (`F19–F22`, [ADR 0013](dev/adr/0013-calibrated-stereo-vision.md)). | `F19–F22` gates met: `< 10 µm` ray triangulation, `N=500` calibrated 3D NEES in `[2.65, 3.35]`, epipolar watchdog catching `>= 0.25°` pitch drift (`0/30` nominal false alarms), `N=30` mono-vs-stereo studies (`p=0.0000`), and Studio stereo UI. |
| **Phase 1 — Research KB, Book Citations & SIM v2** (done 2026-12-07) | Clean `docs/REFERENCES.md`, build structured `docs/literature/` knowledge base (`INDEX.md` + 15 paper cards `LIT-001`–`LIT-015`), sync verified modern references into `book/` (`ch14-references.md` + chapters 3, 5, 7–11), and upgrade SIM v2 ledger + CI validator (`scripts/sim_ledger.py`). | `python3 scripts/sim_ledger.py --check` and `pytest ml/tests` pass; `mdbook build book` succeeds cleanly with updated references. |
| **Phase 2 — Vision Lab & Live ML Studio (`S7`)** (done 2026-12-07) | Expose offline frozen learned priors (`l1_clutter`, `l1_clutter_lit`) and an optional live `vg-ml-server` bridge inside Guidance Studio (`Vision Lab` tab), letting users trigger SAM 2.1 / SAM 3 / DINOv3 proposals and execute closed-loop `G1`/`G2` runs on real neural priors. | Offline frozen explorer + optional live ML-assisted closed-loop run in Studio (`F23`), pure-Rust CI preserved without model downloads. |
| **M3 Tier C — Shared Photometric Rendering & Blender Cycles (`R2`, `T6`, `F16`, `F24`)** (done 2026-12-07) | Shared radiometric LED, multi-layer GGX BRDF/polarization, thin-lens DoF, and EMVA 1288 sensor physics with `calib-light` (`calib-light#18`, ADR 0014) plus UR5e `ArmCapsule` occlusion/shadows (`F16`), paired with an offline Blender 5.2.2 LTS Cycles path-traced Tier C pipeline (`R2`, `T6`). | `photometric-polarization` `10/10` (`p=0.0020`, `0.480` vs `2.916 mm`); Tier C Cycles `e4_tier_c_cycles` (`100%` coverage, `0.017 mm` mean perception error vs `0.053 mm` Tier B Photometric and `0.072 mm` Tier B Lit) verified in CI via `tier_c_replay.rs`. |
| **M4 Modern ML & Continual RSI (`F25`)** (Next) | Solve `L4/G6` (`Perception Encoder` intermediate layers vs. `DINOv3` variant transfer), `L3/Q3` sequence tracking + latency-aware / `BoundMPC` control, `T1` calibrated glare/stereo uncertainty + `FoundationStereo` (`Q9`) + online composite Jacobian IBVS, and a `MEANDER MapMaker`-style geometric supervisory VLM, governed by the SIM v2 continual RSI loop (`F25`). | Pre-registered `T9` held-out gates (`N >= 30` / sign test `p < 0.05`) logged in `sim-memory.jsonl`. |
| **Later** | R3 real replay data (T7); embedded E2 → E3 → E4 (T8); tier L hardware. | Item gates below. |

## How to read the tables

- **Status**: `done` means a test or command in this repository meets the acceptance gate. `partial` means part of the gate is met, and the missing part is linked. `open` means not started.
- **Tier**: the highest tier at which the item has been measured, or the tier it targets when it is open. `—` means no measurement is involved.
- **Open parts** point to backlog (H/C/F) or open-problem (T/Q) IDs instead of restating them.

## Track 1 — Guidance tasks

| Item | Goal | Acceptance gate and evidence | Status | Tier |
|---|---|---|---|---|
| **G1 Pose reach with guidance-law comparison** | Bring the camera to a specified pose relative to a **detected** part from an imperfect start, and compare look-then-move, PBVS, IBVS and hybrid 2.5D, each with and without the target pose filter, under identical conditions. | Seeded Monte Carlo (`vg-cli pose-reach-mc`, base seed 1000), tolerance 1.0 mm / 0.5°. For each law: success N/D, final error p50/p95, convergence time, and FOV-exit, lost-frame and saturation figures. Gates are in `crates/vg-eval/tests/g1_pose_reach.rs`; tables are in `status.md`, and the Studio shows single runs, the law comparison and Monte Carlo trials. Headline: under a 3 mm hand-eye stand-off error only unfiltered IBVS and hybrid succeed (50/50), and the pose filter turns that success into a 3.0 mm failure. **Open:** other part shapes, clutter, motion and online depth/normal (F14); N = 50 from one base seed (T9); tier C and above. | partial | B |
| G1a Setpoint convergence on exact features | PBVS and IBVS converge on a fixed four-point target. | `e0_pbvs_converge` ≤ 0.5 mm, `e0_ibvs_converge` ≤ 0.8 mm (measured 0.040 / 0.483 mm), from one start pose. | done | A |
| **G2 Planar contour following** | Follow an unseen planar contour with a wrist camera and beat open loop under a disturbance. | `e4_eye_in_hand_contour_follow` ≤ 1.0 mm cross-track RMS and below `e4_open_loop_baseline` (0.485 vs 1.466 mm); hold, then stop on loss (`e4_occlusion_hold_stop`). The margin is thin: yaw is 2.938° against a 3.0° gate, and the run fails with 40 ms or more of added delay. | done | B |
| G2a External-camera open-loop guidance | Locate an edge or contour once in an overhead image and execute it without feedback. | `e1_external_line_open_loop` ≤ 0.5 mm (0.039 mm); `vg-cli e2-suite` boundary RMS 0.047–0.056 mm across all 4 shapes (`offset_defect=true`); `vg-cli run e2_unknown_contour_suite` passes (`0.391 mm` / `2.18°`, `-3.0 mm` offset path, `H1`, `H8`). | done | B |
| G2b Offset-path following | Follow a path at a metric offset from the measured contour. | Met by `e2_unknown_contour_suite` (`-3.0 mm` offset, `0.391 mm` RMS) and the two E6 scenarios (`-2.5 mm`, `0.180 / 0.196 mm` RMS, `H1` resolved). | done | B |
| **G3 3D laser seam following** | Follow a seam on a 3D surface with a calibrated laser stripe, holding stand-off and orientation. | All 11 E5 tier-B scenarios meet their gates: V-groove (`0.010 mm`), curved (`0.011 mm`), lap step (`0.061 mm`), fillet corner (`0.023 mm`), variable-gap trailing torch + adaptive feed (`1.326 mm` ct / `0.054 mm` standoff), wrist blind search (`0.97 s` lock), overhead coarse-to-laser handoff (`1.12 s` lock), cross-sensor watchdog (`5.24 px` fault vs `0.39 px` nominal), spatter + moving seam (`1.396 mm` ct, `887` spatter blobs rejected), grazing guard stop, and laser mismatch gate fail (`H20`). | done | B |
| **G4 Dynamic targets** | Follow a contour on a moving part with delayed measurements. | `vg-cli study dynamic-estimator --seeds 10`: 2-state linear velocity Kalman filter (`EdgeStateEstimator`) wins **10/10** on both constant-velocity (`0.121` vs `0.875 mm`, `7.24×`, `p=0.0020`) and sinusoidal (`0.365` vs `1.440 mm`, `3.95×`, `p=0.0020`); `e3_multirate_occlusion_recovery` verifies Tier-3 `ShapeMatcher` on a live post-occlusion frame (`H16`, `0.047 mm` post-recovery steady state); `e3_false_proposal_rejection` rejects 3/3 false proposals. All M1 estimator defects (`H9, H10, H23, H24, H26`) resolved. | done | B |
| G5 Active viewpoint under glare | Tilt the camera within a cone to move glare off the edge while following a contour. | `GlareTiltController` now has `relax_rate_rad_s = 0.12` (`H19`), and `vg-cli study active-view --seeds 30` provides reproducible inference (T9). Under `Shading::Lit`, active tilt wins **5/30** seeds (`p=0.0003`, mean margin `−0.054 mm` `[−0.092, −0.016]`): **no benefit; fixed perpendicular view wins.** **Open:** policy redesign (`F17`) and calibrated glare covariance (`T1, Q6`). | partial (negative) | B |
| G6 Teach and repeat | Teach a path on a reference part and repeat it on moved or varied parts. | Requires a teach phase that stores a reference and a repeat phase that transfers it. Neither exists; the E6 scenarios are prior-guided acquisition. Depends on L4 (Q4). | open | B → C |

## Track 2 — Classical perception and uncertainty

| Item | Goal | Acceptance gate and evidence | Status | Tier |
|---|---|---|---|---|
| P1 Contour extraction | Ordered, subpixel, metric contour of an unknown planar part with holes, concavities and distractors. | `vg-cli e2-suite`: refined RMS 0.028–0.042 mm against 0.35–0.37 mm for the pixel staircase, on four shapes. Known gaps: F1, F6, H28. | done | B |
| P2 Local edge tracking | Measure the edge near its prediction in every frame; report loss explicitly. | Used by every closed-loop tier B scenario; loss is reported as `Lost` / `OutOfView`. Known gaps: F4, F5. | done | B |
| P3 Re-acquisition after loss (classical) | Recover after occlusion or a jump by local re-registration and global shape matching, verified against the live image. | `e3_multirate_occlusion_recovery` now verifies Tier-3 `ShapeMatcher` strictly on live post-occlusion EIH frames (`H16`, `1.59 s` accept after `[0.85, 1.35] s` occlusion + `21.3 mm / 12°` jump -> `0.047 mm` post-recovery RMS); `recovery_count` counts post-startup recoveries only (`H17`); 3/3 false proposals rejected. **Open:** near-edge false proposals and multi-view models (`F12`, `T4`). This is the classical baseline for L3. | partial | B |
| P4 Laser triangulation and surface frame | Stripe → metric 3D profile → seam point, tangent, camera-facing normal, joint metrics. | E5 gates pass across V-groove, lap step, and T-fillet joints with 2D continuity + 15-pt 3D median spatter rejection, overhead coarse localization (`OverheadGuided`), and cross-sensor stripe projection watchdog (`OverheadWatchdog`). | done | B |
| P5 Uncertainty propagation | Propagate measurement and calibration uncertainty to task space, honestly. | M1 (`H12, H22, H25`) fixed `1/N` yaw scaling, `table_z_sigma_mm` ray-plane uncertainty, 2×2 `cov_lat_yaw`, `Surface3dController` `max_pos_sigma_mm` guard + E5 NEES, and per-frame NEES / Wilson 95% coverage. **Open (`T1`, `F9`):** clean-scene NEES (`0.016–0.090`) remains conservative while glare bias (`1.80`, `67.1%`) and large mismatch (`197.1`, `0%`) remain overconfident. | partial | B |
| P6 Covariance-aware control | Use the propagated uncertainty to modulate speed, gain and gating. | Un-confounded `vg-cli study uncertainty-ablation --seeds 30` (`H13`, `T9`) shows `CovarianceAware` (`0.204 mm`) does not beat `Nominal` (`0.203 mm`, wins `13/30`, `p=0.5847`, mean `−0.001 mm`); `HeuristicConfidenceGate` (`0.158 mm`) holds `70.4%` of steps (`progress 0.087` vs `0.287`). **Open (`F18`, `Q2`):** depends on calibrated uncertainty (`T1`). | partial (negative) | B |
| P7 Perturbation models and benchmark | Staged latency, burst drops, servo lag, joint bias, texture, glare, blur; multi-seed benchmark. | `vg-cli bench` runs four scenario/tier pairs deterministically, with 3 seeds per pair (regression tracking, not a success-rate claim). | done | A, B |
| P8 Classical coarse-prior refinement | Turn a boundary that is several pixels wrong into a subpixel contour. | `vg-cli e2-hybrid`: 0.457 vs 1.414 mm (3.09×). The prior is truth-perturbed, so this measures the refinement stage only (H5, H21). | done | B |

## Track 3 — Learned perception (offline research track)

**Rule.** Learned models run offline in the Python sidecar (`ml/`). They write frozen prior files that name the model, the weights revision and the licence, and the Rust runtime only replays and refines them ([ADR 0010](dev/adr/0010-offline-learned-prior-protocol.md)). A model earns a place where it **lowers the failure rate without degrading metric accuracy** against the strongest classical method given the same operator input, on the same images. Negative results are recorded. Model survey and full L1 reading: [`docs/research/learned-vision-track.md`](research/learned-vision-track.md).

| Item | Research question | Gate and evidence | Status | Tier |
|---|---|---|---|---|
| **L0 Real-model prior pipeline** | Run real models on rendered frames, export frozen priors with true provenance, replay them in Rust. | **Met.** `vg-cli learned-scenes` → `vg-ml-export-study` (SAM 3, SAM 2.1 tiny, DINOv3 ViT-S/16; 245 entries with full provenance) → `crates/vg-eval/tests/l1_learned_priors.rs` reproduces the committed results without Python. The model-free pytest suite runs in CI. | done | B |
| **L1 Clutter and texture acquisition** | Does a promptable segmenter or a feature selector find the right part where classical acquisition fails, at equal accuracy after refinement? | Gate pre-registered in [`l1-gate-preregistration.md`](research/l1-gate-preregistration.md). M2 (`Q1a, Q1b, C10`) complete across 36 Flat and 48 Lit+Overlap held-out scenes: taught classical `ShapeMatcher` (`OutlineMatchPriorProvider`) scores **`0/36` (Flat) and `0/48` (Lit+Overlap)**, beating all reference-image & text learned models (`p <= 0.0156`). Without a teach template, click-only SAM 3 (`3/48`) and SAM 2.1 (`5/48`) decisively beat click thresholding (`23/48`, `p = 0.0000`) on glare + overlapping parts, at equal refined accuracy (`0.15–0.16 mm`). Verdict: **no-go for L3/L4 at tier B**; proceed to tier C. | done (B) / open (C/R) | B → C/R |
| L1a DINOv3 one-shot part selection | Given one teach image, which object is the part? | Right object 29/36; the classical descriptor is better when parts differ only in outline. **Negative result.** Re-test where appearance identifies the part (Q1c). | done (negative) | B |
| L2 Named part with no template | Can a text prompt locate a part well enough to start G1? | Pose-reach success with a one-sided 95 % bound where the template-free classical pipeline cannot start. Evidence from L1: tuned phrases work, plain names return nothing at tier B. Judge at tier C/R. | open | C/R |
| L3 Re-acquisition after loss | Does a learned tracker or feature-based initialiser recover faster or more reliably than P3? | Design in [`learned-vision-track.md`](research/learned-vision-track.md): higher recovery rate with 0 accepted false recoveries, sign test p < 0.05. Needs the sequence protocol (Q3a). | open | B → C/R |
| L4 Teach and repeat on part variants | Can dense correspondence transfer taught path points to modified variants? Gives G6 a teach step. | Design in the research track: lower wrong-feature rate on modified variants (sign test p < 0.05), with equal metric error after snapping. Needs a method-independent definition of "corresponding point" (Q4). | open | B → C/R |
| L5 Glare and low contrast | Does a learned prior keep the right edge where glare or low contrast breaks classical tracking? | Tracking coverage, RMS and loss count under the photometric tier, plus the L1 gate with significance. Only meaningful at tier C/R. | open | C/R |

## Track 4 — Realism

| Item | Goal | Acceptance gate | Status | Tier |
|---|---|---|---|---|
| R1 Real UR5e meshes in the Studio | Draw the robot from its real link meshes. | Tests check that link poses equal `Workcell::link_poses_world` and that `tool0` sits on the true TCP (≤ 1e-6), along with the asset endpoints and the fallback. **Open:** that the meshes load and sit correctly was only looked at, with no automated browser test, and CI has no meshes (C3). | partial | — |
| R2 Physically rendered tracker input | Feed perception with images from a physically based renderer. | **Met (Tier C, `SIM-0011`):** `vg-cli export-blender` + `scripts/render_tier_c_blender.py` (`Blender 5.2.2 LTS` Cycles, `64 spp`, `METAL` GPU, `0.0001 px` alignment) exports and replays `assets/datasets/e4_tier_c_cycles/` (`100%` coverage, `0.017 mm` mean perc. err vs `0.053 mm` Tier B Photometric and `0.072 mm` Tier B Lit) via `vg-cli replay-dataset --compare` and CI test `tier_c_replay.rs`, complemented by in-process `Shading::Photometric` (ADR 0014). | done | C |
| R3 Real replay data | Record real images with poses and calibration and replay them. | A tier R dataset with documented capture conditions, and perception error against an independent reference (T7). | open | R |
| R4 Robot dynamics | Go beyond kinematic integration. | Not planned until a task needs it. | open | — |

## Track 5 — Embedded i.MX95

| Item | Goal | Acceptance gate | Status | Tier |
|---|---|---|---|---|
| E1 Log comparison contract | Machine-checkable comparison of a reference log and a device log. | `vg-cli diff-embedded` accepts small and rejects large differences in a self-test. The tolerances were chosen, not derived. | done | — |
| E2 Complete the comparison | Compare everything that drives motion. | Angular twist, joint commands and yaw observations compared as well. | open | — |
| E3 First device run | Build the runtime for the device and replay a dataset on it. | The device log passes E2 against the desktop log; latency distribution and memory are reported (T8). | open | B on device |
| E4 Compact model on the NPU | Run a distilled model from track 3 on the device. | Task-space error and latency on the device (Q8). Depends on L1 and E3. | open | — |

## Track 6 — Studio and book

| Item | Goal | Acceptance gate | Status | Tier |
|---|---|---|---|---|
| S1 Studio redesign | One screen for the task, the tracker's actual input, the 3D scene and time-aligned telemetry. | Frames served are `tracker_input`, scenario text comes from the backend, and playback is real-time. | done | — |
| S2 The book | An mdBook that explains the mathematics, with references and live WebAssembly demos. | It builds in CI, states the evidence tier of every result it quotes, and at least one demo runs the Rust code. Chapters 1–12, the catalogue and references are written; demos are in chapters 3 and 5 with a native-vs-wasm parity check; it is published on GitHub Pages. **Open:** worked answers to the exercises (C8); Firefox/Safari checks (C3). | partial | — |
| S3 Studio shows evidence labels | Make tier and prior provenance impossible to miss. | Tier letter in the picker and run header; provenance badge for simulated priors. | done | — |
| S4 Studio shows the cell the images come from | The 3D view and the camera images show one cell, and both cameras are visible. | Same light, table texture, part outline (holes included) and pose in 3D and image (ADR 0012); an External view through the camera's pose; picture-in-picture second camera; a scenario browser with goal and pass criteria before a run; README media regenerated by a repository command. Still tier B: a fast analytic renderer, not physically based (R2). | done | B |
| S5 Studio UX overhaul & E5 laser visualization | Replace prose walls with tooltips, unify `Live`/`Setup` inspector, add SVG workpiece previews, separate Curated vs. Suite scenarios, and render 3D laser surfaces + overhead laser view + 2D profile cross-section. | 2-tab inspector (`Live` + `Setup`), chart `(i)` tooltips, SVG workpiece/scenario schematics, `SurfaceWorkpiece` 3D V-groove mesh, `render_surface_overhead_image` overhead view, live `(v, z)` laser cross-section chart. | done | B |
| S6 1st-level Scenario Editor & suite separation | Compose/edit arbitrary `ScenarioConfig` runs with live 3D & camera preview, Studio↔CLI JSON portability, and backend `ScenarioCategory` classification (`Experiment` vs. `RegressionSuite`). | Backend endpoints (`GET /api/scenarios/{slug}/config`, `POST /api/run-config`, `POST /api/preview-scene`), `vg-cli {run --config, export-config, suite}`, and 1st-level `Editor` workspace (`ScenarioEditor.tsx`, `EditorPreview3D.tsx`, `useEditorStore.ts`) tested end-to-end. | done | — |
| S7 Studio Vision Lab & optional live ML bridge | Inspect offline frozen learned priors side-by-side (`SAM 2.1`, `SAM 3`, `DINOv3`) and optionally trigger live `vg-ml-server` proposals directly into closed-loop guidance inside the Studio (`F23`). | `Vision Lab` workspace shows raw ML polygon vs. refined subpixel contour vs. truth with provenance/licence badges, and live bridge triggers closed-loop contour guidance when `vg-ml-server` is running. | done | B |

## Out of scope

Unless a later decision reopens them: VLA-supervised inspection (research direction 10); learned monocular depth in the metric loop (defer until tier C); grasping and contact; reinforcement learning; ROS 2 integration. (Calibrated stereo vision — robot-mounted and overhead — was promoted in M2 into the main guidance track under `F19–F22` to improve pose, depth, normal, and contour measurement across `G1`, `G2`, and `G3`.)

## Definition of done for an item

A runnable scenario or command. Deterministic tests where they apply. Numbers recorded in `docs/dev/status.md` with scenario ID, seed, N, simulated and wall-clock duration and **evidence tier**, with the limitations stated next to the result. The status in this file updated in the same PR, and the matching backlog rows and GitHub issues closed. A gate that is not checked by code is not `done`.
