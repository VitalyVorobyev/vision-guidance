---
id: LIT-008
title: "A Calibration-Free Feature-to-Joint IBVS Framework with Online Composite Jacobian Update for Cross-Manipulator Deployment"
authors: "Yonghao Huang, Degang Xu, Shiyu Fang"
year: 2026
venue: "Control Engineering Practice"
url: "https://www.sciencedirect.com/science/article/abs/pii/S0967066126003102"
topics: [visual-servoing, ibvs, adaptive-jacobian, calibration-free]
status: summarized
relevance: high
maps_to: [G1, Q5]
---

## Core Problem & Claim

Standard IBVS relies on known camera intrinsics, hand-eye extrinsics, and depth estimates ($L_s$ and $J_q$); errors in any of these degrade convergence or cause instability, and retuning across manipulators is costly. The authors present a **calibration-free feature-to-joint IBVS framework** using an **online composite Jacobian update** for robust cross-manipulator visual tracking.

## Method / Key Mechanism

- Estimates the composite feature-to-joint mapping (or hand-eye/interaction Jacobian) online from observed feature displacements $\Delta s$ and joint increments $\Delta q$ (Broyden-like / recursive least squares / Kalman-style Jacobian update).
- Eliminates static hand-eye calibration assumptions while preserving smooth reactive IBVS updates.

## Evidence & Limitations (Critical Read)

- Peer-reviewed (*Control Engineering Practice*, 2026). Well aligned with industrial rigid manipulators.
- Online Jacobian estimators require **persistent excitation** across independent directions; along poorly excited axes or near image singularities, unregularized updates can drift or become ill-conditioned without damping and covariance bounds.

## Relevance to vision-guidance

Very strong candidate for `vg-control` (`G1` / `Q5`): we already have `DlsVelocityResolver` and `CalibrationMismatch` perturbations (`g1_pose_reach_calib_mismatch`). Adding an **Online Composite Jacobian / Broyden-regularized IBVS** controller lets us test whether online Jacobian adaptation eliminates `3 mm / 1 deg` hand-eye mismatch bias *with* delay filtering enabled (solving the trade-off seen in `status.md`, where `TargetPoseFilter` turned IBVS's `50/50` success into `0/50` failure!).

## Actionable Hypotheses

1. **Online Jacobian IBVS in `vg-control`:** Implement regularized recursive Jacobian estimation (`delta_s` vs `delta_v_cam` or `delta_q`) and run `vg-cli pose-reach-mc g1_pose_reach_calib_mismatch` (`N = 50`) to test whether it preserves delay-filter smoothness while recovering `< 0.5 mm` accuracy under hand-eye errors.
