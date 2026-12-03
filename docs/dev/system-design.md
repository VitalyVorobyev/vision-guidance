# System Design

## Crate Dependency DAG

```text
          vg-core
        /    |    \
       v     v     v
   vg-sim  vg-perception  vg-control
       \     |     /
        v    v    v
          vg-eval
          /     \
         v       v
      vg-cli   vg-server  <-- consumed by web/ (Guidance Studio)
```

Notice the strict separation:
- `vg-perception` and `vg-control` **never** depend on `vg-sim`. They consume `ObservationEnvelope<T>` and `AssumedCalibration` from `vg-core` only.
- `vg-eval` orchestrates `vg-sim`, `vg-perception`, and `vg-control`, logging both `TrueCalibration`/true poses (for independent evaluation only) and controller inputs.
- `vg-cli` and `vg-server` are thin shells over `vg-eval`; the React Studio in `web/` is strictly a visual consumer and replay UI.
- Optional ML region-prior inference lives in an isolated `uv`-managed Python sidecar (`ml/`, communicating over HTTP JSON under `vg-perception --features ml-bridge` or via frozen JSON `assets/priors/`), strictly separated from the deterministic Rust subpixel metrology core.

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

- [ADR 0001](adr/0001-workspace-and-upstream-pins.md): Workspace structure, upstream Git pins, and `nalgebra`/`vision-calibration-core` unification.
- [ADR 0002](adr/0002-closed-loop-simulation-and-truth-isolation.md): Incremental simulation architecture, observation envelopes, and truth isolation.
- [ADR 0003](adr/0003-visual-control-and-safety-policy.md): Visual servoing formulations (PBVS, IBVS, contour follower), Jacobian damping, and `Hold`/`Stopped` safety policy.
- [ADR 0004](adr/0004-fast-image-synthesis-and-metrology-pipeline.md): Mode B SDF image synthesis (`RayCache`) and `vg-perception` (`vision-metrology`) pipeline.
- [ADR 0005](adr/0005-replay-log-and-workbench-studio.md): Replay log API (`vg-server`) and `@vitavision/*` Guidance Studio (`web/`).
- [ADR 0006](adr/0006-perturbation-model-and-benchmark-metrics.md): Staged latency, actuator dynamics, Mode B photometric hazards, and Monte Carlo benchmark metrics.
- [ADR 0007](adr/0007-mode-c-replay-and-embedded-imx95-contract.md): Mode C replay dataset manifest (`PhysicallyRendered`/`ReplayedReal`) and embedded i.MX95 parity verification contract.
