# Time

> **Not yet written.** This page states the planned scope only.

This chapter will treat the loop as a sampled, delayed system: capture time against
arrival time, the stages of pipeline latency, multi-rate operation (25 Hz camera,
100 Hz control), what delay does to a proportional visual loop, and how a
timestamp-aware estimator with a motion model predicts a moving target forward to the
present. It will also work out the interaction between the staleness threshold and the
frame period that chapter 5 found by experiment.

It will draw on:

- `crates/vg-sim/src/observer.rs` (`ObservationQueue`) and `PipelineLatencyModel` in `vg-core`
- `crates/vg-control/src/estimator.rs` and `crates/vg-control/src/target_estimator.rs`
- `crates/vg-control/src/safety.rs`
- `docs/dev/adr/0006-perturbation-model-and-benchmark-metrics.md`
- scenarios `e3_dynamic_constant_velocity`, `e3_dynamic_sinusoidal`, `e4_servo_lag_burst_loss`, `g1_pose_reach_latency`, and `vg-cli sweep`
