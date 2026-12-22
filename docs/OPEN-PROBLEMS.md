# Open problems

These are the questions the project cannot answer yet. Each needs either a design decision (technical, **T**) or an experiment (research, **Q**) before it can become backlog work. Concrete queued work is in [`BACKLOG.md`](BACKLOG.md), and milestones are in [`ROADMAP.md`](ROADMAP.md). The field landscape and the full ranking of research directions are in [`research.md`](research.md); the learned-model survey is in [`research/learned-vision-track.md`](research/learned-vision-track.md).

Every entry gives the question, why it matters, the evidence so far (with tier and N), what would answer it, what blocks it, and the roadmap items it serves. Entries marked **issue** have a concrete next step and a GitHub issue. The others are kept here until one does.

## Technical problems (T)

### T1 — An uncertainty model that is calibrated, not just propagated
- **Question:** How should uncertainty from calibration, local fitting, learned priors and robot pose be represented together, so that NEES is near 1 on clean scenes and on stressed ones?
- **Why:** P6 (covariance-aware control) could not show a benefit while the covariance was uncalibrated on stressed scenes and conservative on clean ones; its code was removed on 2026-12-08 after the negative `N = 30` study (`F18`, `SIM-0015`). Any controller that uses the covariance needs this problem solved first.
- **Evidence (tier B, M4b re-measured):** Clean scenes remain conservative (NEES `0.016–0.090`, Lat Cov95 `99.9–100%`). Adding calibrated glare-bloom systematic bias variance (`saturated_station_frac > 0`) in M4b brought the active-view `e4_active_glare_avoidance` from `NEES 1.797 / 67.1%` to `NEES 0.881 / Lat Cov95 86.8% / Yaw Cov95 98.7%` (`SIM-0013`); on the fixed-view `e4_specular_glare` that replaced it (same scene, nominal policy, seed 505) **`NEES 0.804 / Lat Cov95 94.7%`** (`SIM-0015`), and `F9` adds intrinsics (`focal_sigma_px`, `principal_sigma_px`) + `PartPoseMeasurement::covariance_xy_yaw`. Unmodeled 3 mm / 1.5° mismatch outside the declared prior stays at NEES `197.1` (`0.0%` coverage). G7 with the hand-eye and joint errors of the DS8 robot: mean NEES 17 to 19 for a 6-DoF pose, because the filter treats a constant error as noise (`F46`, `SIM-0024`).
- **Would answer it:** `H12`, `H22`, `H25`, `F9`, and glare bias variance (M4b) are implemented. Remaining `T1` scope: stereo baseline/vergence calibration uncertainty (`#77`), and calibration on clean scenes and under mismatch beyond the declared prior. A covariance-aware controller would have to be rebuilt (the old one is in git history) and re-tested only after that.
- **Serves:** P5, P6, G5, P9. Research direction 2 (Q2). **issue [#77](https://github.com/VitalyVorobyev/vision-guidance/issues/77)**

### T2 — Latency and staleness policy
- **Question:** Which rule should decide between tracking, predicting and holding as the observation age grows? It needs to cover the staleness limit, the prediction horizon, hysteresis and clock-sync error.
- **Why:** `H15` (staleness hysteresis), `H24` (`max_stale_s = 0.25 s`), and **`F10`** (`clock_offset_s` + `clock_drift_ppm` with interpolated 256-sample `q_history`) are now implemented (`0 ms` bit-identical `0.1209 mm`, `30 ms + 2500 ppm` shifts `E3 CV` to `2.4183 mm`).
- **Evidence:** In `g1_pose_reach_nominal` at `240 ms` delay (`seed 702`), hysteresis eliminates Track/Hold oscillation and latches `Stopped` after 0.5 s (`63.820 mm`). E4 passes its 3.5° yaw gate up to `40 ms` (`3.439°`) and fails from `80 ms` (`4.045°`).
- **Would answer it:** Complete multi-seed latency/clock-skew sweeps across G1 and E4.
- **Serves:** G1, G2, G4.

### T3 — Observability conditions
- **Question:** For a given camera geometry, which edge, surface and pose tasks can be recovered, and how should the controller detect that it has lost observability before it fails?
- **Why:** IBVS uses the constant goal stand-off as its depth, and the hybrid law takes the plane normal from the task (F14). The tilt/translation coupling turns 0.15 px of noise into millimetres at 0.30 m.
- **Evidence:** Tier A G1. Unfiltered IBVS succeeds in 112/200 runs and hybrid in 66/200 under point noise. On the wide start box IBVS fails on large rotations about the optical axis.
- **Would answer it:** A conditioning measure computed online (from the interaction matrix or the pose Fisher information), tested as a predictor of failure on the G1 Monte Carlo sets.
- **Serves:** G1, G3. Research questions in `research.md` ("observability conditions").

### T4 — Verifying a re-acquisition proposal
- **Question:** What must a global proposal pass before it is accepted, especially against false proposals close to a real edge?
- **Why:** `H16` fixed Tier-3 to verify strictly against the live current frame (proven by `21.3 mm / 12°` mid-occlusion jump accepted at `1.59 s` after `[0.85, 1.35] s` occlusion, reaching `0.047 mm` post-recovery RMS). The remaining open gap (`F12`) is testing near-edge false proposals (`2–30 mm`) and varying overhead lighting.
- **Would answer it:** Run a sweep of near-edge false proposals (`2–30 mm`) and measure the false-accept rate of `verify_global_proposal`.
- **Serves:** P3, L3 (Q3).

### T5 — Drift versus real geometry change
- **Question:** How can the system tell gradual visual drift (tracker bias, a moving glare spot) from a real change in the part's geometry?
- **Why:** Without this, a tracker can follow a drifting estimate while every quality signal stays green. The research landscape calls this a main risk of learned features.
- **Evidence:** None yet.
- **Would answer it:** A scenario family that has both a slow perception bias and a real step in geometry, and a detector that separates the two.
- **Serves:** G2, G4, L3.

### T6 — The tier C rendering pipeline (**resolved in M3c**)
- **Resolution:** Answered by M3a–3c (`F24`, `SIM-0010`, `SIM-0011`): (1) in-process `Shading::Photometric` backed by shared `calib-light-physics` (`VitalyVorobyev/calib-light#18`, ADR 0014) provides fast CI-safe physical radiometry, GGX polarization, DoF, EMVA 1288 noise, and UR5e `ArmCapsule` occlusion (`F16`), and (2) `vg-cli export-blender` + `scripts/render_tier_c_blender.py` renders path-traced Tier C datasets in **Blender 5.2.2 LTS Cycles** (`METAL` GPU, `Raw` CMOS, `0.0001 px` Brown-Conrady5 alignment, real UR5e `.glb` links) replayed through `vg-cli replay-dataset --compare`. On the 15-frame E4 trajectory (`assets/datasets/e4_tier_c_cycles/`), all three tiers achieve `100.0%` coverage with mean perception errors of `0.017 mm` (Tier C Cycles), `0.053 mm` (Tier B Photometric), and `0.072 mm` (Tier B Lit).
- **Solved:** R2, M3. **issue [#62](https://github.com/VitalyVorobyev/vision-guidance/issues/62)**

### T7 — Real data with an independent reference
- **Question:** How should a tier R dataset be captured so that perception error can be measured against a reference that does not come from the method being tested? That covers capture, poses, calibration and the reference itself.
- **Why:** The replay path has seen tier B frames (0.187 mm on 15 frames) and tier C renders. Real images were first used on 2026-12-22, and only of a flat calibration board.
- **Correction (2026-12-22):** this was listed as blocked by hardware access. It is not. Public robot datasets with images, robot poses and a calibration target exist and are already used by `calibration-rs`: DS8 (Tabb and Ahmad Yousef 2017, three wrist cameras, US public domain) and `kuka_1` (Ali et al. 2019, licence not stated, so never committed here). Their corner detections give a reference that does not come from our edge tracker. What they cannot give is a traceable reference, a real workpiece edge or a closed loop; those still need a cell.
- **First answer (`F42`, 2026-12-22):** the tracker holds 0.16 / 0.27 px on 94 of these images ([`real-robot.md`](dev/results/real-robot.md)). The question of a traceable reference on a real workpiece stays open. **Serves:** R3.

### T8 — i.MX95 deployment
- **Question:** Does the i.MX95 NPU support the operators a distilled model needs (attention in particular)? And what is its real throughput? The data sheet says 8 eTOPS, and partner pages say 2 TOPS.
- **Why:** This decides whether Q8 is feasible at all, and which model families to distil to.
- **Correction (2026-12-22):** this was listed as blocked by a device. An i.MX95 board is available; nothing from this repository has run on it, and its NPU is currently disabled in the board configuration. The work is unscheduled, not blocked. **Serves:** E3, E4.

### T9 — A statistical protocol for claims (**resolved in M1**)
- **Resolution:** Protocol codified in `CONTRIBUTING.md` ("Statistical Protocol (T9)") and implemented in `vg_studies::studies` / `vg-cli study` (`C9`), reporting Wilson 95% + one-sided 95% lower bounds for proportions/rates, two-sided exact binomial paired sign-test p-values, Student-t 95% CIs on paired differences, and mandatory `final_progress_frac` + `hold_fraction` alongside RMS.
- **Remaining:** Increase G1 Tier B Monte Carlo runs from N = 50 (single base seed) to multiple base seeds when extending G1 (`F14`).
- **Served:** M1. **issue [#63](https://github.com/VitalyVorobyev/vision-guidance/issues/63) (closed)**

## Research questions (Q)

The nine in-scope directions of `research.md`, in its ranking, with the evidence so far. Direction 10 (VLA-supervised inspection) is out of scope.

### Q1 — Hybrid neural-to-subpixel: does a learned model pick the feature better, while classical refinement measures it?
- **Evidence (L1 + M2, tier B, 36 Flat & 48 Lit+Overlap held-out scenes):**
  - **Q1a Classical glare remedy (**done M2**):** Intensity-based saturation masking (`GlareSuppressConfig`) still fails (`12/36` Flat, `24/48` Lit+Overlap) because boundary glare skirts match part grey levels; however, taught `ShapeMatcher` template matching (`OutlineMatchPriorProvider`, `76–80 ms` CPU from one teach image) achieves **`0/36` (Flat) and `0/48` (Lit+Overlap) failures**, beating every reference-image and text learned method (`dinov3_ref_sam2` `10/36` `p=0.0020` / `15/48` `p=0.0001`, `sam3_text` `7/36` `p=0.0156` / `9/48` `p=0.0039`). **issue [#64](https://github.com/VitalyVorobyev/vision-guidance/issues/64) (closed M2)**
  - **Q1b Touching and overlapping parts (**done M2**):** Added `PartRenderStyle` (`fg_dn_offset`, `z_order`) to `vg-sim::raster` and evaluated 12 held-out `overlap` scenes (`Shading::Lit`). Click thresholding fails `12/12`, `classical_outline_match` (with teach image) scores `0/12`, and click-only SAM (`sam3_click` `2/12`, `3/48` overall, `p=0.0000`; `sam2_click` `3/12`, `5/48` overall, `p=0.0000`) wins when **no taught shape template exists**. **issue [#65](https://github.com/VitalyVorobyev/vision-guidance/issues/65) (closed M2)**
- **Q1c Appearance-identified parts:** Does DINOv3 selection win when appearance, not outline, identifies the part? Needs tier C (T6).
- **Q1d Distribution shift:** `C10` (`Shading::Lit`) slightly improved learned click/text rows on non-overlap scenes (`sam3_click` `3 -> 1/36`), but realistic Tier C materials remain open (T6).
- **Serves:** L1, L1a, L5, P8.

### Q2 — Uncertainty-aware guidance: is the propagated covariance calibrated, and does using it improve control?
- **Evidence:** Un-confounded `N = 30` study (`vg-cli study uncertainty-ablation`, `H13`): `CovarianceAware` (`0.204 mm`) showed no benefit over `Nominal` (`0.203 mm`, `13/30` wins, `p = 0.5847`; issue `#70` closed negative), and `HeuristicConfidenceGate` only lowered RMS by holding `70.4%` of steps. The policies, `MeasurementConsistencyGate`, the scenario and the study were removed on 2026-12-08 (`F18`, `SIM-0015`; code in git history). M4b (`SIM-0013`) calibrated glare uncertainty, re-measured on the fixed-view `e4_specular_glare` at `NEES 0.804`, `94.7%`, and added `F9` intrinsics + part-pose covariance.
- **Next:** The first half (is the covariance calibrated?) stays open under `T1`. The second half (does using it improve control?) is closed negative for the removed policy and may be revisited only with uncertainty calibrated on stressed scenes, with a new controller and a pre-registered `N >= 30` study.

### Q3 — Multirate semantic/global and geometric/local feedback: does the loop stay stable with a 20–200 ms semantic delay, dropped frames and false proposals?
- **Evidence:** Live-frame verification is now enforced (`H16`) and `1.59 s` Tier-3 `ShapeMatcher` recovery after a `21.3 mm / 12°` jump passes (`0.047 mm` post-recovery). Near-edge false-proposal sweeps (`F12`, `T4`) remain open.
- **Q3a Sequence protocol (**done M4c**):** Implemented `vg-l3-sequence/1` (`sequence_tracking.rs`, `vg-cli l3-{export-seq,eval}`, `ml/vg_ml/sequence.py`) on 24-frame `l3_occlusion_seq` (`5` occluded + `3` glare frames): `classical_template_seq` gets `16/19 = 84.2%` (`1.399 mm`, `100%` occl reject, `1f` reacquire, `5.0 ms`) vs `dinov3_vits16_l8_seq` (`78.9%`, `4.153 mm`, `100%` occl reject, `1f` reacquire, `95.2 ms`, `SIM-0014`). **issue [#66](https://github.com/VitalyVorobyev/vision-guidance/issues/66)**
- **Serves:** P3, L3, G4.

### Q4 — Semantic-to-metric transfer between part variants: can a taught task transfer to an unseen variant and be judged by task geometry?
- **Evidence (`M4a + 4c`, Tier C `l4_variant_tier_c`, `SIM-0012`, `SIM-0014`):** `PE-Core-S/16` (`L6` `2.89×` gain over `L12`) and `DINOv3 L8` were upgraded with Stage-2 tight ROI zoom in M4c: `dinov3_vits16_interm_roi` improves `7.38 -> 5.82 mm` raw (`5.81 mm` snapped, `11/5/0`, `p=0.2101`) vs `classical_similarity` (`10.53 mm`), and `pe_core_s16_interm_roi` improves `10.29 -> 9.01 mm` (`8.89 mm` snapped), while staying above `<= 2.0 mm` without contour-regularized fitting.
- **Next:** Add affine/contour-topology regularization over ROI correspondence maps or high-resolution `PE-Spatial-512` so variant transfer clears `<= 2.0 mm`.
- **Serves:** L4, G6.

### Q5 — Robust servoing under calibration and latency error: which guidance law tolerates which error?
- **Evidence (G1, tiers A/B, M4b `SIM-0013`):** `FovReferenceGovernor` (`LIT-010`) eliminates wide-start `Pbvs` FOV exit (`50/50`, `0.011 mm` vs `49/50`, `0.970 mm`). Under severe `65°` hand-eye mismatch (`N=30`), right-multiplicative `6×6` `AdaptiveIbvsController` (`LIT-008`) outperformed unconstrained `2N×6` `Delta_L` (`22/30, 10.580 mm` vs `19/30, 15.795 mm`) and had lower error in `21/23` paired trials vs `fixed_ibvs` (`p=0.0001`), but passed fewer trials (`22/30` vs `23/30`, one extra FOV exit) and logged itself as IBVS; it was removed on 2026-12-08 (`SIM-0015`).
- **Next:** Extend the G1 conditions (`F14`) under the T9 protocol. An adaptive-Jacobian law would need to beat fixed IBVS on pass rate, not only on paired error, before it returns.
- **Serves:** G1.

### Q6 — Active optical inspection: does information-driven view control beat fixed or heuristic views on shiny or curved parts?
- **Evidence:** The glare-driven tilt heuristic (`GlareTiltController`) lost to the fixed view at `N = 30` (`5/30` wins, `p = 0.0003`, mean `−0.054 mm`, tier B lit) and was removed on 2026-12-08 (`F17`, `SIM-0015`). Passive wrist stereo on the same scene wins `30/30` against the fixed mono view; on new scenes it also wins `30/30` (0.064 against 0.360 mm, `SIM-0024`).
- **Next:** A view rule driven by expected covariance or a calibrated image-quality measure (needs T1; `LIT-014`), tested against fixed mono and passive stereo on `e4_specular_glare`.
- **Serves:** G5.

### Q7 — Simulation-driven co-design of optics, algorithm and control
- **Evidence:** None. Needs tier C optics (T6). Not planned beyond R2.

### Q8 — Teacher→student on the i.MX95: does a distilled INT8 student keep task-space error and meet latency on the device?
- **Open sub-questions:** Which narrow task to distil (ROI of the relevant edge, or a "tracking confidence / re-acquire" classifier)? Are DINOv3 ConvNeXt variants viable as targets? NPU support (T8).
- **Serves:** E4.

### Q9 — Local trajectory adaptation to varying surfaces, and whether stereo or learned depth adds anything
- **Evidence (`M4c`, Tier C `q9_stereo_tier_c`, `SIM-0014`):** Seam following on five synthetic 3D joint types (G3) plus stereo E5/G1 benchmarks (`F19–F22`). On a Blender 5.2.2 LTS Cycles `METAL` (`64 spp`) calibrated `WristStereo` pair of an elevated (`+60 mm`), tilted (`[6°, -4°]`) brushed-steel L-bracket, `measure_stereo_part_pose` recovers **`z_est = 60.71 mm`**, **`pos_err = 0.719 mm`**, **`rot_err = 1.441°`**, while monocular `z_table = 0` lift fails the scale gate (`999 mm`). `FoundationStereo` (`LIT-019`) requires CUDA-only ops unavailable on Apple MPS.
- **Sub-question:** Remaining comparison: evaluate learned dense stereo (`LIT-019`) on CUDA/Linux hardware against calibrated sparse triangulation on textureless glossy surfaces.
- **Serves:** G1, G2, G3, F19–F22.

## Questions from `research.md` that are not yet turned into experiments

- How can semantic correspondence be turned into traceable local metric geometry without a full CAD model? (Q4)
- Which foundation-model knowledge survives distillation into tiny task-specific models without losing generalisation across parts? (Q8)
- Which benchmark would expose the industrially meaningful failures that segmentation, pose and tracking metrics hide? (T9, Q1)
