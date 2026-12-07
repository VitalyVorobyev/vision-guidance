# Self-Improvement Memory (SIM) Ledger

Inspired by *Self-Improvement Memory Enables Continual Recursive Self-Improvement* ([arXiv:2611.18856](https://arxiv.org/abs/2611.18856)), this file and [`sim-memory.jsonl`](sim-memory.jsonl) maintain an **untruncated, inspectable memory** of harness changes, experimental hypotheses, accepted improvements, **reverted / negative results**, **confounded ablations**, and **cross-tier transfers**.

Keeping negative and confounded outcomes in view prevents subsequent sessions, agents, and cross-benchmark transfers from repeating refuted ideas or mistaking seed luck for systematic gains.

## Protocol for Agents & Contributors

1. **Read in full before designing changes** to perception, control, simulation, evaluation, or ML harnesses (alongside [`status.md`](status.md), [`../BACKLOG.md`](../BACKLOG.md), and [`../literature/INDEX.md`](../literature/INDEX.md)).
2. **Append both wins and failures** to `docs/dev/sim-memory.jsonl` (one JSON object per line, sequential `SIM-NNNN` IDs, linking `parent_sim_ids` and `literature_refs`), then regenerate the digest table below with `python3 scripts/sim_ledger.py --render` whenever a PR or experiment uncovers:
   - a verified improvement (`verdict: "retained"`),
   - a reverted or bug-exposed hypothesis (`verdict: "reverted"`),
   - a multi-seed refutation (`verdict: "seed_luck"`),
   - a confounded benchmark setup (`verdict: "confounded"`), or
   - a cross-fidelity re-evaluation (`verdict: "transfer_check"`).
3. **Never fabricate metrics:** record exact `fidelity_tier`, `scenarios`, `seeds`, and `n_trials`. Keep this markdown digest compact (`< 150` lines) and validate with `python3 scripts/sim_ledger.py --check`.

## Continual Recursive Self-Improvement Loop

1. **Literature Hypothesis:** Ground the candidate mechanism in a [`docs/literature/`](../literature/INDEX.md) card (`LIT-NNN`).
2. **Pre-Register & Isolate:** Fix the hypothesis, primary metric, and comparator before held-out evaluation; separate unrelated safety/filter toggles (`H13`).
3. **Dev Study -> Held-Out Gate (`T9`):** Tune on dev seeds only; verify on held-out seeds (`N >= 30` for viewpoint/policy claims) via `vg-cli study` with Wilson/Student-t bounds, sign-test `p < 0.05`, and `final_progress_frac` + `hold_fraction`.
4. **Retain or Revert + Record:** Keep only held-out winners; append every outcome (`retained`, `reverted`, `seed_luck`, `confounded`) to `sim-memory.jsonl`.
5. **Cross-Tier Transfer:** When upgrading sensor fidelity (e.g., `Tier B -> Tier C`), re-test prior verdicts (`parent_sim_ids`) rather than extrapolating across tiers.

## Ledger Digest

<!-- BEGIN SIM-LEDGER-DIGEST -->
| ID | Area | Verdict | Context | Refs | Lesson / Transfer Rule |
|---|---|---|---|---|---|
| `SIM-0001` | control | `seed_luck` | tier_b_lit_vs_flat · e4_active_glare_avoidance (`N=10`) | `LIT-001`, `LIT-014` | Never assert or gate a heuristic perception/viewpoint policy on N=1. Require multi-seed evaluation (N>=30) with confidence bounds and verify across lighting models. |
| `SIM-0002` | control | `confounded` | tier_b_lit_vs_flat · e4_uncertainty_ablation (`N=10`) | `LIT-001` | Isolate policy toggles from unrelated safety/glare filters and always report path progress and hold fraction alongside RMS. |
| `SIM-0003` | control | `reverted` | tier_a_and_b · e3_dynamic_sinusoidal (`N=1`) | `LIT-001` | Convert squared-unit quantities once via (pi/180)^2 and unit-test physical units at every filter boundary. |
| `SIM-0004` | sim | `retained` | tier_b_lit · 4 scenarios (`N=1`) | `LIT-001` | Pin rendering/lighting fidelity explicitly on every result (keep L1 on Shading::Flat) and re-measure all baselines whenever the sensor model changes. |
| `SIM-0005` | eval | `retained` | tier_b_laser · 2 scenarios (`N=4`) | `LIT-001` | Every DOF controlled by a runner needs an explicit AcceptanceGate threshold, and every UI/config perturbation field requires an integration test proving the runner honors it. |
| `SIM-0006` | perception / control | `retained` | tier_b_laser · 11 scenarios (`N=11`) | `LIT-001`, `LIT-011` | (1) Orthogonal pull-in stripping avoids chasing the 18 mm forward laser intersection; (2) 2D continuity + 15-pt median cleanly suppresses merged wide spatter blobs without clipping sharp V-grooves; (3) Demeaned outer flanks keep lap plateau normals unbiased; (4) Tilted normals amplify 1.5 deg / 2.2 mm laser sheet errors into >13x overhead reprojection residuals (5.24 vs 0.39 px). |
| `SIM-0007` | control / eval | `retained` | tier_b_lit · 9 scenarios (`N=30`) | `LIT-001`, `LIT-030` | (1) Filtering absolute yaw on curved contours without a spline-curvature predictor introduces phase lag; filtering only workpiece velocity [v_n, omega] with corner-turn variance avoids lag while cutting E3 RMS 4.0-7.2x. (2) Tier-3 reacquire reach must exceed Tier-2 local search, and live-frame gating must check capture_time against occlusion windows. (3) Un-confounded N=30 studies confirm active-view tilt underperforms fixed view on Lit (p=0.0003) and HeuristicConfidenceGate buys lower RMS via 70.4% Hold. |
| `SIM-0008` | perception / ml | `retained` | tier_b_flat_and_lit · 2 scenarios (`N=48`) | `LIT-001`, `LIT-016`, `LIT-017` | (1) Intensity-threshold glare suppression fails when boundary glare skirts equal part grey levels, whereas gradient-orientation template matching (ShapeMatcher) eliminates glare and touching/overlapping failures completely when a teach image exists. (2) Without a shape template, click-only SAM 2.1/3 keeps a genuine robust edge on glare and overlapping parts. |
| `SIM-0009` | control / perception / eval | `retained` | tier_b_lit · 4 scenarios (`N=30`) | `LIT-001`, `LIT-019` | (1) Replacing z_table=0 assumptions with calibrated stereo 3D pose, depths Z_i, and normals turns monocular failure (54.96mm) into sub-millimetre guidance (0.997mm ceiling, <1mm unclipped wrist). (2) Passive wrist-stereo eye diversity eliminates glare errors (0.015mm, 30/30 wins) while reducing jerk ~3.7x vs active tilt. (3) StereoEdgeTracker must check that an absent eye is actually glare-saturated (>=0.05) before falling back, otherwise broken extrinsics look like glare. |
| `SIM-0010` | sim / eval | `retained` | tier_b_photometric · 3 scenarios (`N=10`) | `LIT-001`, `LIT-019` | (1) SI radiometric exposure and optical focus distance must match camera working distance: uncalibrated 14 W coaxial power at 0.35 m fills a 33 ke- IMX287 well 12x over even through crossed polarizers, masking polarization physics until physically exposed. (2) Cross-polarizing coaxial illumination cuts Conductor Fresnel specular electrons by 92% on brushed steel, whereas glare fraction ratio alone can remain >0.5 on specular metals because crossed polarizers also attenuate diffuse albedo by ~58%. |
| `SIM-0011` | sim / eval | `retained` | tier_c_cycles · e4_eye_in_hand_contour_follow (`N=15`) | `LIT-001` | (1) Physically-rendered Tier C validation requires linear Raw view transform + calibrated panel power (15.5 W -> 9..216 DN) matching camera working distance rather than tone-mapped Standard view transforms, otherwise sRGB lift triggers machine-vision glare-saturation guards. (2) Exact OpenCV->Blender camera transforms plus padded inverse Brown-Conrady5 warping achieve 0.0001 px sub-pixel geometric alignment across Tier B and Tier C. |
| `SIM-0012` | ml / perception / eval | `transfer_check` | tier_c_cycles · l4_variant_tier_c (`N=16`) | `LIT-001`, `LIT-002`, `LIT-016` | (1) Intermediate transformer blocks are essential for dense correspondence in contrastive VLMs: PE-Core L6 beats final L12 by 3.5x on dev (7.73 vs 27.02mm) and 2.89x on heldout (10.29 vs 29.73mm), and DINOv3 L8 beats L12. (2) Running 384x384 ViT-S/16 across an uncropped 320x240 cell view yields ~20mm/patch quantization, flooring error at ~6.6mm; clearing the <=2.0mm L4 gate requires a Stage-2 ROI zoom crop or higher-resolution spatial encoder (PE-Spatial-512). |
| `SIM-0013` | perception / sim / control / eval | `retained` | tier_a_and_b_lit · 4 scenarios (`N=50`) | `LIT-001`, `LIT-008`, `LIT-009`, `LIT-010` | (1) BoundMPC must not double-count feedforward omega_ff_world in predicted yaw excursion and must evaluate contour tracking without a simultaneous StepShift transient confound. (2) Right-multiplicative 6x6 twist calibration M_cal with determinant guards prevents the rank-deficient 2Nx6 drift seen in naive additive Broyden IBVS, but severe 65-deg rotational mismatch without coupled FOV governance still risks 1 extra border exit when pure visual updates step aggressively. |
<!-- END SIM-LEDGER-DIGEST -->
