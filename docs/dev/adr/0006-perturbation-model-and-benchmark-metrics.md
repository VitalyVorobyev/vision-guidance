# ADR 0006 — Realistic Perturbation Models and Closed-Loop Benchmark Metrics

- **Status:** Accepted
- **Date:** 2026-12-03
- **Deciders:** `vision-guidance` core maintainers
- **Related:** `docs/research.md`, `crates/vg-core/src/types.rs`, `crates/vg-sim/src/`, `crates/vg-studies/src/benchmark.rs`

## Context

Phase 1 (`PR #1`–`PR #4`) established closed-loop visual guidance with scalar observation delay, ideal first-step kinematic actuation, and clean Gaussian-blurred Mode B silhouettes. As identified in `docs/research.md`, evaluating robustness and transfer to industrial hardware requires moving beyond scalar Gaussian assumptions:

1. **Latency is a multi-stage distribution**: camera exposure duration, sensor readout/transfer, perception inference time (with jitter), and robot command transport act at different points in the loop.
2. **Packet/frame drops often occur in bursts** rather than strictly independent i.i.d. Bernoulli coin flips.
3. **Physical actuators exhibit finite servo bandwidth, command transport delay, random repeatability scatter, and unmodeled static joint/encoder bias** hidden from the nominal kinematics assumed by the controller.
4. **Industrial scenes introduce photometric hazards**: textured part/background surfaces, low contrast, localized saturated specular glare, and camera motion blur integrated over exposure time.
5. **Benchmarks need smoothness, recovery, speed-regulation, and uncertainty calibration metrics**, evaluated across multi-seed Monte Carlo tiers rather than single hand-picked runs.

## Decision

1. **Backward-Compatible Schema Extensions (`vg-core`):**
   - `ObservationEnvelope<T>` carries `ObservationTimings` (`exposure_s`, `readout_s`, `inference_s`, `transport_s`) defaulting to zeros for legacy logs.
   - `RunSummary` adds `#[serde(default)]` fields for `control_jerk_rms_rad_s3`, `along_track_speed_err_rms_mm_s`, `recovery_count`, `mean_time_to_recovery_s`, `false_recovery_count`, `nees_mean`, and `uncertainty_coverage_95_pct`.
2. **Staged Timing & Markov Burst Drops (`vg-sim`):**
   - `TimingPerturbations` optionally configures `PipelineLatencyModel` and a deterministic 2-state Markov `BurstDropModel` inside `ObservationQueue`. When `None`, scalar `delay_s`/`jitter_s` and i.i.d. `random_dropout_prob` remain bit-identical.
3. **Stateful Actuator Dynamics (`vg-sim`):**
   - `ActuatorLimits` optionally configures `tau_servo_s`, `command_delay_steps`, `repeatability_std_rad`, and hidden `joint_bias_rad`.
   - `ActuatorState` separates controller-observed `q_measured` from physical `true_q = q_measured + joint_bias_rad`, strictly preserving Invariant 1 (no truth leakage).
4. **Photometric Hazards (`vg-sim::raster`):**
   - `RenderConfig` supports deterministic spatial texture (`fg_texture_amp_dn`, `bg_texture_amp_dn`, `texture_freq_per_mm`), localized saturated glare spots (`GlareSpot`), and multi-sample linear camera motion blur over `exposure_s`.
5. **Reproducible Benchmark Harness (`vg-eval::benchmark`, `vg-cli bench`):**
   - Evaluates tiered multi-seed runs (`nominal`, `photometric`, `timing`) and emits JSON + Markdown summary tables for regression tracking before and after algorithmic improvements.

## Consequences

- Existing E0–E4 preset runs remain bit-identical unless perturbation fields are explicitly enabled.
- Harsh baselines (`e4_harsh_photometric`, `e4_servo_lag_burst_loss`) quantify failure modes cleanly before covariance-aware control (PR #6) and EKF/multirate recovery (PR #7) address them.
