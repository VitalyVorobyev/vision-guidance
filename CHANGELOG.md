# Changelog

All notable changes to `vision-guidance` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Added
- Rust workspace scaffold (`Cargo.toml`, `rust-toolchain.toml`, `.github/workflows/ci.yml`, `LICENSE-MIT`, `LICENSE-APACHE`).
- Self-contained BSD-3-Clause UR5e kinematic model assets (`assets/robots/ur5e/`).
- Long-term context documentation: `AGENTS.md`, `CLAUDE.md`, `CONTRIBUTING.md`, `docs/dev/system-design.md`, `docs/dev/status.md`, `docs/dev/upstream-gaps.md`, and ADRs 0001–0003.
- Crate `vg-core`: frame/unit utilities, `CalibrationBridge` (`vision-calibration-core` <-> `vision-metrology::metric`), `TrueCalibration`/`AssumedCalibration` isolation, `DeterministicRng`, and `ExperimentLog` schema.
- Crate `vg-sim`: incremental UR5e workcell (`etendue-kinematics` + `etendue-scene`), velocity/acceleration/position-bounded `KinematicActuator`, `ObjectMotion` disturbances, `CalibrationMismatch`, delayed/lossy `ObservationQueue`, and Mode A analytical point-set and local-edge observers.
- Crate `vg-control`: adaptive DLS Jacobian velocity resolver (`DlsVelocityResolver`), camera-to-TCP twist adjoint, `PbvsController`, `IbvsController`, `ContourFollowerController`, `OpenLoopPathController`, and `SafetyMonitor` (`Hold` -> latched `Stopped`).
- Crates `vg-eval` & `vg-cli`: headless deterministic E0 experiment suite (`e0_pbvs_converge`, `e0_ibvs_converge`, `e0_line_follow_disturbance`, `e0_calibration_mismatch`, `e0_lost_observation_stop`), latency sweeps, side-by-side comparison, and regression tests.
- Mode B image synthesis (`vg-sim::shapes`, `vg-sim::raster` with precomputed `RayCache`), `vg-perception` (`extract_line_lsd`, `extract_unknown_contour`, `track_local_edge` over `vision-metrology`), curvature yaw feedforward in `ContourFollowerController`, and E1/E2/E4 scenarios + regression tests (`ADR 0004`).
- Crate `vg-server` (Axum HTTP/JSON backend + on-demand PNG frame renderer + static SPA host + offline log preload) and `web/` Vision Guidance Studio built on `@vitavision/*` (`ui`, `workbench`, `stage2d`, `overlays`, `charts`, `three`, `three-react`), plus CI `web` job (`ADR 0005`).
- PR #5 (`ADR 0006`): `docs/research.md` research landscape integration, `ObservationTimings`, `RunSummary` smoothness/speed/recovery/NEES fields, staged `PipelineLatencyModel` & Markov `BurstDropModel`, stateful `ActuatorState` (servo lag, FIFO command delay, repeatability, hidden joint bias), Mode B procedural texture/glare/motion-blur synthesis, harsh stress scenarios (`e4_harsh_photometric`, `e4_servo_lag_burst_loss`), and `vg-cli bench` Monte Carlo harness.
- PR #6: `CalibrationUncertainty`, `TaskCovariance2D`, capture-time `StepRecord::nees` & 95%-interval coverage evaluation, `vg-perception` glare saturation detection & ray-plane Jacobian covariance propagation (`uncertainty_2sigma` overlay), `vg-control` `UncertaintyPolicy` + sequence-deduplicated `InnovationGate` (Huber Mahalanobis attenuation & observability `Hold`), `e4_uncertainty_ablation` scenario/test, and Guidance Studio `±2σ` telemetry charts + 2D covariance overlays.
- PR #7: Timestamp-aware Darboux-frame `EdgeStateEstimator` EKF (`vg-control/src/estimator.rs`), 3-tier hierarchical perception & multirate global relocalization (`vg-perception/src/reacquire.rs` over `corr::displacement` & `ShapeMatcher` with geometric consistency gate), E3 scenarios (`e3_dynamic_constant_velocity`, `e3_dynamic_sinusoidal`, `e3_multirate_occlusion_recovery`, `e3_false_proposal_rejection`), and Guidance Studio Multirate Event Track (`PlaybackBar.tsx`).
- PR #8: Hybrid neural-to-subpixel boundary (`vg-perception/src/prior.rs` with `RegionPriorProvider`, `ClassicalOtsuProvider`, `PerturbedMaskPriorProvider`, `JsonFilePriorProvider`, optional `ml-bridge` `HttpPriorClient`, and two-pass `extract_contour_from_prior`), `uv`-managed Python research sidecar (`ml/`), frozen JSON fixtures (`assets/priors/`), E2 textured/clutter ablation & E6 teach-and-repeat scenarios (`e2_hybrid_textured_ablation`, `e6_teach_repeat_rigid`, `e6_teach_repeat_variant`), `vg-cli e2-hybrid`, and 5-layer Studio overlay toggles + provenance badge (`CameraStage2D.tsx`).
