# Uncertainty

> **Not yet written.** This page states the planned scope only.

This chapter will explain how measurement uncertainty is carried from pixels to the
task: first-order propagation of pixel noise and calibration priors through
back-projection to a covariance in task coordinates, gating of measurements by
Mahalanobis distance, and control policies that reduce speed or gain when the estimate
is poor. It will separate what the implemented covariance accounts for from what it
leaves out.

It will draw on:

- `crates/vg-control/src/uncertainty.rs` (`UncertaintyPolicy`, `InnovationGate`)
- `TaskCovariance2D` and its propagation in `vg-perception`
- the uncertainty priors in `vg_core::CalibrationSet`
- scenario `e4_uncertainty_ablation`
