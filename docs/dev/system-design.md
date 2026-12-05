# System Design

## Crate Dependency DAG

Direct workspace dependencies, as declared in each crate's `Cargo.toml` (an arrow means "is depended on by"):

```text
vg-core ──────> vg-sim ───────────┐
   │                              ├──> vg-eval ──┬──> vg-cli
   ├──────────> vg-perception ────┤              │
   │                              │              └──> vg-server <── HTTP/JSON ── web/
   └──────────> vg-control ───────┘                      ^
                                                         │
vg-core, vg-sim ─────────────────────────────────────────┘   (direct, besides vg-eval)
vg-core ──────> vg-cli                                        (direct, besides vg-eval)
```

| Crate | Direct workspace dependencies |
|---|---|
| `vg-core` | — |
| `vg-sim` | `vg-core` |
| `vg-perception` | `vg-core` |
| `vg-control` | `vg-core` |
| `vg-eval` | `vg-core`, `vg-sim`, `vg-perception`, `vg-control` |
| `vg-cli` | `vg-core`, `vg-eval` |
| `vg-server` | `vg-core`, `vg-sim`, `vg-eval` |

`vg-server` depends on `vg-sim` directly (not only through `vg-eval`): it re-renders frames with `vg_sim::{render_planar_image, render_laser_stripe_image, RayCache}` when no captured tracker frame exists, uses `Workcell`, `PlanarShape` and `Surface3D` to build the scene geometry it sends to the Studio, and maps request fields onto `ObjectMotion` / `CalibrationMismatch`. It reaches `vg-control` types only through `vg-eval` re-exports and does not depend on `vg-perception`.

Notice the strict separation:
- `vg-perception` and `vg-control` **never** depend on `vg-sim`. They consume `ObservationEnvelope<T>` and `AssumedCalibration` from `vg-core` only.
- `vg-eval` orchestrates `vg-sim`, `vg-perception`, and `vg-control`, logging both `TrueCalibration`/true poses (for independent evaluation only) and controller inputs.
- `vg-cli` is a thin shell over `vg-eval`. `vg-server` runs scenarios through `vg-eval` and additionally uses `vg-sim` for frame re-rendering. The React Studio in `web/` is strictly a visual consumer and replay UI.
- Region priors can come from an isolated `uv`-managed Python sidecar (`ml/`, over HTTP JSON under `vg-perception --features ml-bridge`) or from frozen JSON under `assets/priors/`. **No learned model is integrated**: the sidecar's only backend is a NumPy threshold baseline, and the bundled frozen priors are a truth-perturbed simulation written by `vg-eval` (`provider = "truth_perturbed_sim"`).
- Known boundary wart: `vg_perception::PerturbedMaskPriorProvider` is a simulation component that lives in `vg-perception`. `vg-eval` hands it a polygon projected from ground truth, which it degrades before any refinement sees it. The refinement and control paths receive only the degraded polygon, so invariant 5 holds for them, but the provider itself would sit more honestly in `vg-eval` or `vg-sim` (open item in `docs/ROADMAP.md`).

## Pose reach and guidance laws (G1)

One task, one law interface, one runner ([ADR 0009](adr/0009-pose-reach-and-guidance-law-interface.md)):

| Piece | Where | Role |
|---|---|---|
| `PoseReachTask`, `GuidanceLawKind`, `trait GuidanceLaw`, `build_guidance_law` | `vg-control/src/guidance.rs` | What the controller knows about the task (goal camera pose relative to the part, model points) and the swappable law axis. |
| `LookThenMoveController`, `PbvsController`, `IbvsController`, `Hybrid25dController` | `vg-control/src/{guidance,pbvs,ibvs,hybrid25d}.rs` | The four laws. All consume `ObservationEnvelope<PointSetObservation>` and reuse the DLS resolver and `SafetyMonitor`. |
| `TargetPoseFilter` | `vg-control/src/target_estimator.rs` | Optional static-target filter with delay compensation between the observation queue and the law. |
| `measure_part_pose`, `PartModel` | `vg-perception/src/part_pose.rs` | Tier B measurement: silhouette → metric contour on the assumed plane → registration to the nominal outline → pose and image features. |
| `PoseReachSpec`, `run_pose_reach`, `PoseReachReport`, `run_pose_reach_monte_carlo` | `vg-eval/src/pose_reach.rs` | Seeded draw of part and start pose, the closed-loop run, truth-side scoring, and the Monte Carlo batch. |

`run_scenario` dispatches to `run_pose_reach` when `ScenarioConfig::pose_reach` is set. The law is a field of the spec, not a scenario: the same scenario and seed give the same part pose and start configuration for every law.

## Numbered Invariants

1. **Transform naming (`a_se3_b`)**: Every `Isometry3<f64>` maps coordinates from frame `b` into frame `a` (`p_a = a_se3_b * p_b`), matching `etendue` and `calibration-rs` ADR 0009.
2. **Coordinate frame conventions**:
   - World frame: right-handed, `+Z` up, SI metres.
   - Camera frame: OpenCV (`+Z` forward along optical axis, `+X` right, `+Y` down).
   - Planar target / worktable frame: `z = 0` plane with outward normal along `+Z`.
   - Pixel centres: `PixelCentre::Integer` (pixel `i` centered at coordinate `i`, image spans `[-0.5, W - 0.5] × [-0.5, H - 0.5]`), matching `etendue-synth` and `vision-metrology`.
3. **SI metres vs metrology millimetres**: `vg-core`, `vg-sim`, `vg-control`, and `vg-eval` store poses in metres (`f64`). `vision-metrology::metric` uses millimetres (`f32` storage, `f64` accumulation). All conversions pass through `vg_core::bridge`.
4. **Explicit calibration & camera-model compatibility**: `vg_core::bridge` converts `CameraParams` (`Pinhole`, `None` or `BrownConrady5`, `Identity` sensor) to `vision_metrology::metric::CameraModel` and returns an explicit `CoreError::UnsupportedCameraModel` for Scheimpflug sensor tilt or unsupported models rather than silently discarding parameters.
5. **Type-level truth isolation**: `TrueCalibration` and `AssumedCalibration` are distinct newtypes wrapping `CalibrationSet`. Perception and control APIs only accept `&AssumedCalibration`.
6. **Exposure-time pose association**: Every observation carries `capture_time_s`, `arrival_time_s`, `frame_id`, `assumed_world_se3_camera_at_capture`, `quality`, and `ObservationStatus`. Controllers associate pixel measurements with the camera pose at `capture_time_s`, never `arrival_time_s`.
7. **Simulated vs wall-clock time**: `sim_time_s` advances deterministically in fixed simulation ticks (`dt`), while `wall_step_ms` / `total_wall_ms` measure host execution time independently.
8. **Deterministic seeded RNG**: All noise, dropouts, and initial perturbations use `vg_core::DeterministicRng` (`ChaCha8Rng`), never OS entropy. JSON round-trips use `serde_json`'s `float_roundtrip`.
9. **Explicit failure observability & conservative safety**: Missing, delayed, stale, out-of-view, or ambiguous observations are represented explicitly in `ObservationStatus`; controllers enter `Hold` (zero velocity) on stale/lost frames and latch `Stopped` on prolonged loss rather than hallucinating motion.
10. **Docs move with code**: `docs/dev/status.md` and `CHANGELOG.md` are updated in every PR alongside code changes.

## ADR Index

- [ADR 0001](adr/0001-workspace-and-upstream-pins.md): Workspace structure, upstream Git pins, and `nalgebra`/`vision-calibration-core` unification. Amended 2026-12-05 (`Cargo.lock` is not committed).
- [ADR 0002](adr/0002-closed-loop-simulation-and-truth-isolation.md): Incremental simulation architecture, observation envelopes, and truth isolation.
- [ADR 0003](adr/0003-visual-control-and-safety-policy.md): Visual servoing formulations (PBVS, IBVS, contour follower), Jacobian damping, and `Hold`/`Stopped` safety policy.
- [ADR 0004](adr/0004-fast-image-synthesis-and-metrology-pipeline.md): Tier B SDF image synthesis (`RayCache`) and `vg-perception` (`vision-metrology`) pipeline. Amended 2026-12-05 (measured run times).
- [ADR 0005](adr/0005-replay-log-and-workbench-studio.md): Replay log API (`vg-server`) and `@vitavision/*` Guidance Studio (`web/`).
- [ADR 0006](adr/0006-perturbation-model-and-benchmark-metrics.md): Staged latency, actuator dynamics, tier B photometric hazards, and Monte Carlo benchmark metrics.
- [ADR 0007](adr/0007-mode-c-replay-and-embedded-imx95-contract.md): PNG replay dataset manifest (an ingestion format for tier B/C/R images) and the log comparison contract intended for i.MX95 parity. Amended 2026-12-05: no tier C/R data and no device evidence exist.
- [ADR 0008](adr/0008-fidelity-vocabulary.md): The five evidence tiers (A analytical, B synthetic image, C physically rendered, R replayed real, L live hardware) and the rules for labelling evidence.
- [ADR 0009](adr/0009-pose-reach-and-guidance-law-interface.md): The pose-reach task (G1), the `GuidanceLaw` interface and its four laws, part-pose measurement by contour registration, the target pose filter, and the metric and Monte Carlo definitions.
