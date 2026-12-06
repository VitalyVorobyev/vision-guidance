# Self-Improvement Memory (SIM) Ledger

Inspired by *Self-Improvement Memory Enables Continual Recursive Self-Improvement* ([arXiv:2611.18856](https://arxiv.org/abs/2611.18856)), this file and [`sim-memory.jsonl`](sim-memory.jsonl) maintain an **untruncated, inspectable memory** of harness changes, experimental hypotheses, accepted improvements, **reverted / negative results**, and **confounded ablations**.

Keeping negative and confounded outcomes in view prevents subsequent sessions, agents, and cross-benchmark transfers from repeating refuted ideas or mistaking seed luck for systematic gains.

## Protocol for Agents & Contributors

1. **Read in full before designing changes** to perception, control, simulation, evaluation, or ML harnesses (alongside [`status.md`](status.md) and [`BACKLOG.md`](../BACKLOG.md)).
2. **Append both wins and failures** to `docs/dev/sim-memory.jsonl` (one JSON object per line) and update the summary table below whenever a PR or experiment uncovers:
   - a verified improvement (`verdict: "retained"`),
   - a reverted or bug-exposed hypothesis (`verdict: "reverted"`),
   - a multi-seed refutation (`verdict: "seed_luck"`), or
   - a confounded benchmark setup (`verdict: "confounded"`).
3. **Never fabricate metrics:** record exact `fidelity_tier`, `scenarios`, `seeds`, and `n_trials`. Keep this markdown digest compact (< 150 lines) so it fits cleanly inside agent onboarding context without lossy retrieval truncation.

## Ledger Digest

| ID | Area | Verdict | Context | Lesson / Transfer Rule |
|---|---|---|---|---|
| `SIM-0001` | control | `seed_luck` | F17 active view under glare (`N=10`, flat vs lit) | Never assert or gate heuristic viewpoint policies on `N=1`; require multi-seed `N >= 30` with CI bounds across lighting models. |
| `SIM-0002` | control | `confounded` | F18 / H13 `e4_uncertainty_ablation` (`N=10`) | Decouple glare/safety filters from policy toggles and report path progress + hold fraction next to RMS. |
| `SIM-0003` | control | `reverted` | H9 estimator yaw variance conversion (`deg^2 -> rad^2`) | Convert variance once via `(pi/180)^2` and unit-test physical units at every filter boundary. |
| `SIM-0004` | sim | `retained` | ADR 0012 Tier B `Shading::Flat` -> `Shading::Lit` | Pin lighting/fidelity explicitly on every study (keep L1 on `Flat`) and re-baseline whenever sensor physics changes. |
| `SIM-0005` | eval | `retained` | PR #73 (`H2`, `H20`) E5 3D laser runner & gates | Every controlled DOF requires an explicit `AcceptanceGate`, and every perturbation field needs a wire-up test proving the runner honors it. |
| `SIM-0006` | perception / control | `retained` | Phase 3 E5 3D laser suite (`F8`, `F15`) | Strip tangential laser lead during pull-in; combine 2D continuity + 15-pt median for spatter; fit lap flanks demeaned; use overhead projection residual (13.4x fault separation) as calibration watchdog. |
| `SIM-0007` | control / eval | `retained` | Milestone M1 Honest Baselines (25 issues, `vg-cli study` N=30) | Filter 2-state workpiece velocity `[v_n, omega]` rather than curved contour yaw; ensure Tier-3 `gate_max_jump_mm` exceeds Tier-2 wide search and gate on live un-stale frames; decouple glare rejection from uncertainty policies and report progress/hold alongside RMS (`N=30`: active tilt loses `5/30`, `p=0.0003`; CovAware `13/30`, `p=0.5847`; Heuristic `70.4%` hold). |
| `SIM-0008` | perception / ml | `retained` | Milestone M2 Close L1 at Tier B (`Q1a`, `Q1b`, `C10`, `N=36` Flat & `N=48` Lit+Overlap) | Intensity glare masking still fails (`12/36` Flat, `24/48` Lit+Overlap) because boundary glare skirts mimic part grey levels; taught masked 360° `ShapeMatcher` (`OutlineMatchPriorProvider`) hits **`0/36` (Flat) & `0/48` (Lit+Overlap)**, defeating all teach/text learned models (`p<=0.0156`). Without a teach template, click-only SAM3 (`3/48`) & SAM2.1 (`5/48`) decisively beat click thresholding (`23/48`, `p=0.0000`). **No-go** for L3/L4 at Tier B; wait for Tier C (`R2`). |
| `SIM-0009` | control / perception / eval | `retained` | Stereo Guidance Integration (`F21`, `N=30` `stereo-pose-reach` & `stereo-glare`, Tier B `Lit`) | Online 3D depth/normal stereo guidance eliminates monocular planar failure (`+60 mm, [6,-4]°` G1: `mono` `0/30` `54.960 mm` vs `ceiling_stereo` `30/30` wins `0.997 mm` `p=0.0000`, `wrist_stereo` `25/25` unclipped wins `10.993 mm` mean / `p=0.0000`) and defeats directional glare passively (`wrist_stereo` `0.015 mm` wins `30/30`, `p=0.0000`, vs `mono_fixed` `0.702 mm` and `mono_active_tilt` `0.756 mm` while cutting jerk 3.7×). In `StereoEdgeTracker`, unsaturated failing eyes (`sat_frac < 0.05`) must increment the epipolar watchdog rather than trigger glare fallback so large extrinsic breaks (`2.5°` pitch) fault safely. |
