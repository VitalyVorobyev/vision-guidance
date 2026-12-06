# Open problems

These are the questions the project cannot answer yet. Each needs either a design decision (technical, **T**) or an experiment (research, **Q**) before it can become backlog work. Concrete queued work is in [`BACKLOG.md`](BACKLOG.md), and milestones are in [`ROADMAP.md`](ROADMAP.md). The field landscape and the full ranking of research directions are in [`research.md`](research.md); the learned-model survey is in [`research/learned-vision-track.md`](research/learned-vision-track.md).

Every entry gives the question, why it matters, the evidence so far (with tier and N), what would answer it, what blocks it, and the roadmap items it serves. Entries marked **issue** have a concrete next step and a GitHub issue. The others are kept here until one does.

## Technical problems (T)

### T1 — An uncertainty model that is calibrated, not just propagated
- **Question:** How should uncertainty from calibration, local fitting, learned priors and robot pose be represented together, so that NEES is near 1 on clean scenes and on stressed ones?
- **Why:** P6 (covariance-aware control) cannot show a benefit while the covariance is a fixed allowance. The lateral sigma is 0.34 mm on every frame, which is almost entirely the constant calibration term.
- **Evidence (tier B, one seed each):** NEES 0.018 / 0.221 on clean scenes (conservative); 4.25 under glare and 102 with a 3 mm hand-eye error (overconfident).
- **Would answer it:** Fix H12, H22 and H25 first. Then decide on a model where a calibration error is a shared bias, not per-frame variance, and where glare inflates variance. Success means consistent NEES and coverage across the E4 family and the G1 calibration-mismatch case.
- **Serves:** P5, P6, G5. Research direction 2 (Q2).

### T2 — Latency and staleness policy
- **Question:** Which rule should decide between tracking, predicting and holding as the observation age grows? It needs to cover the staleness limit, the prediction horizon, hysteresis and clock-sync error.
- **Why:** Today the horizon (0.16 s) is shorter than the staleness limit (0.25 s) (H24). With no hysteresis the loop alternates between track and hold near the limit (H15). There is also no clock-sync error model (F10).
- **Evidence:** In G1 at 240 ms delay every closed-loop law ends about 48–51 mm from the goal (tier B, seed 702, one run). E4 fails its yaw gate from 40 ms of added delay.
- **Would answer it:** A delay sweep over G1 and E4 with a declared policy, reported as success rate against delay with bounds.
- **Serves:** G1, G2, G4.

### T3 — Observability conditions
- **Question:** For a given camera geometry, which edge, surface and pose tasks can be recovered, and how should the controller detect that it has lost observability before it fails?
- **Why:** IBVS uses the constant goal stand-off as its depth, and the hybrid law takes the plane normal from the task (F14). The tilt/translation coupling turns 0.15 px of noise into millimetres at 0.30 m.
- **Evidence:** Tier A G1. Unfiltered IBVS succeeds in 112/200 runs and hybrid in 66/200 under point noise. On the wide start box IBVS fails on large rotations about the optical axis.
- **Would answer it:** A conditioning measure computed online (from the interaction matrix or the pose Fisher information), tested as a predictor of failure on the G1 Monte Carlo sets.
- **Serves:** G1, G3. Research questions in `research.md` ("observability conditions").

### T4 — Verifying a re-acquisition proposal
- **Question:** What must a global proposal pass before it is accepted? It should be checked against a current frame, held up against proposals close to a real edge, and given a declared false-accept rate.
- **Why:** The accepted proposals in E3 were checked against a frame from before the jump (H16). The only false proposal tested lies 36 mm and 25° from the truth (F12).
- **Would answer it:** Fix H16. Then run a sweep of false proposals at 2–30 mm from real edges, and measure the false-accept rate of the gate.
- **Serves:** P3, L3 (Q3).

### T5 — Drift versus real geometry change
- **Question:** How can the system tell gradual visual drift (tracker bias, a moving glare spot) from a real change in the part's geometry?
- **Why:** Without this, a tracker can follow a drifting estimate while every quality signal stays green. The research landscape calls this a main risk of learned features.
- **Evidence:** None yet.
- **Would answer it:** A scenario family that has both a slow perception bias and a real step in geometry, and a detector that separates the two.
- **Serves:** G2, G4, L3.

### T6 — The tier C rendering pipeline
- **Question:** Which physically based renderer, scene description and material model can produce tier C frames in the existing replay-manifest format, at an acceptable cost?
- **Why:** L2–L5, G6 and every appearance question depend on images where a name and an appearance mean something. `etendue-synth` cannot render arbitrary contours (`upstream-gaps.md`).
- **Would answer it:** A spike that renders one E4 trajectory in tier C and reports tier B against tier C error on the same trajectory (R2 gate).
- **Blocked by:** a renderer choice and licence check. **Serves:** R2, M3. **issue [#62](https://github.com/VitalyVorobyev/vision-guidance/issues/62)**

### T7 — Real data with an independent reference
- **Question:** How should a tier R dataset be captured so that perception error can be measured against a reference that does not come from the method being tested? That covers capture, poses, calibration and the reference itself.
- **Why:** The replay path has only seen tier B frames (0.187 mm on 15 frames).
- **Blocked by:** hardware access. **Serves:** R3.

### T8 — i.MX95 deployment
- **Question:** Does the i.MX95 NPU support the operators a distilled model needs (attention in particular)? And what is its real throughput? The data sheet says 8 eTOPS, and partner pages say 2 TOPS.
- **Why:** This decides whether Q8 is feasible at all, and which model families to distil to.
- **Blocked by:** a device, or vendor toolchain documentation. **Serves:** E3, E4.

### T9 — A statistical protocol for claims
- **Question:** What N, how many base seeds and what interval or test does each kind of claim need: success rate, RMS margin, paired comparison?
- **Why:** Several statements rest on one seed (the G5 margin of 0.034 mm, the P6 margin of 0.015 mm) or on scratch programs that no repository command reproduces. The tier B G1 tables use N = 50 from one base seed.
- **Would answer it:** A short protocol in `CONTRIBUTING.md` (one-sided 95 % bounds for success rates; paired sign or Wilcoxon tests for paired comparisons; at least 2 base seeds), applied by C9.
- **Serves:** M1. **issue [#63](https://github.com/VitalyVorobyev/vision-guidance/issues/63)**

## Research questions (Q)

The nine in-scope directions of `research.md`, in its ranking, with the evidence so far. Direction 10 (VLA-supervised inspection) is out of scope.

### Q1 — Hybrid neural-to-subpixel: does a learned model pick the feature better, while classical refinement measures it?
- **Evidence (L1, tier B, 36 held-out scenes):** Clutter and texture are solved classically (0/24 failures). Learned rows win only on procedural glare (SAM by click 2–3/12 failures against 11/12). After refinement the accuracy is not degraded (0.117–0.119 mm against 0.19–0.21 mm).
- **Q1a Classical glare remedy (next, M2):** Does a saturation-aware mask or outline template matching close the glare gap on the same scenes? A negative result is acceptable. **issue [#64](https://github.com/VitalyVorobyev/vision-guidance/issues/64)**
- **Q1b Touching and overlapping parts:** This needs per-object grey level and occlusion order in the rasteriser. **issue [#65](https://github.com/VitalyVorobyev/vision-guidance/issues/65)**
- **Q1c Appearance-identified parts:** Does DINOv3 selection win when appearance, not outline, identifies the part? Needs tier C (T6).
- **Q1d Distribution shift:** Do flat synthetic images unfairly hurt SAM 3 text prompts and DINOv3? To be answered at tier C.
- **Serves:** L1, L1a, L5, P8.

### Q2 — Uncertainty-aware guidance: is the propagated covariance calibrated, and does using it improve control?
- **Evidence:** Not calibrated (T1). No benefit of the covariance-aware policy has been shown (P6, confounded: H13).
- **Next:** T1, then re-run P6 under the T9 protocol.

### Q3 — Multirate semantic/global and geometric/local feedback: does the loop stay stable with a 20–200 ms semantic delay, dropped frames and false proposals?
- **Evidence:** The structure and the verification gate exist, with a classical slow channel. The gate has not been shown to check against a current frame (H16, T4).
- **Q3a Sequence protocol:** Extend the offline prior protocol (ADR 0010) to image sequences, with one frozen proposal per exported frame. This is a prerequisite for L3. **issue [#66](https://github.com/VitalyVorobyev/vision-guidance/issues/66)**
- **Serves:** P3, L3, G4.

### Q4 — Semantic-to-metric transfer between part variants: can a taught task transfer to an unseen variant and be judged by task geometry?
- **Evidence:** None. The L4 design exists, and so does a similarity-registration baseline.
- **Open sub-problem:** a definition of "corresponding point" on a modified part that does not come from the method under test.
- **Serves:** L4, G6. Better at tier C (T6).

### Q5 — Robust servoing under calibration and latency error: which guidance law tolerates which error?
- **Evidence (G1, tiers A/B):** Under a stand-off hand-eye error only unfiltered IBVS and hybrid succeed, and the pose filter removes that advantage. IBVS fails on large optical-axis rotations. Every law fails at about 240 ms delay (T2).
- **Next:** Extend the G1 conditions (F14) under the T9 protocol. Can a filter keep its noise benefit without inheriting the pose-based stand-off bias?
- **Serves:** G1.

### Q6 — Active optical inspection: does information-driven view control beat fixed or heuristic views on shiny or curved parts?
- **Evidence:** A glare-driven tilt heuristic, one seed, 0.034 mm margin, and covariance that is overconfident in that scene.
- **Next:** C9 multi-seed command; then a view rule driven by expected covariance (needs T1).
- **Serves:** G5.

### Q7 — Simulation-driven co-design of optics, algorithm and control
- **Evidence:** None. Needs tier C optics (T6). Not planned beyond R2.

### Q8 — Teacher→student on the i.MX95: does a distilled INT8 student keep task-space error and meet latency on the device?
- **Open sub-questions:** Which narrow task to distil (ROI of the relevant edge, or a "tracking confidence / re-acquire" classifier)? Are DINOv3 ConvNeXt variants viable as targets? NPU support (T8).
- **Serves:** E4.

### Q9 — Local trajectory adaptation to varying surfaces, and whether learned depth adds anything
- **Evidence:** Seam following on two synthetic surfaces (G3). Laser triangulation is the only 3D sensor modelled.
- **Sub-question (expected negative):** Does learned depth add anything over calibrated laser triangulation inside the metric loop, or only as a cue for global recovery?
- **Serves:** G3, F8.

## Questions from `research.md` that are not yet turned into experiments

- How can semantic correspondence be turned into traceable local metric geometry without a full CAD model? (Q4)
- Which foundation-model knowledge survives distillation into tiny task-specific models without losing generalisation across parts? (Q8)
- Which benchmark would expose the industrially meaningful failures that segmentation, pose and tracking metrics hide? (T9, Q1)
