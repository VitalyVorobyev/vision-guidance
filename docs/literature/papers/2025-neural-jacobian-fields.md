---
id: LIT-007
title: "Controlling Diverse Robots by Inferring Jacobian Fields with Deep Networks"
authors: "Sizhe Lester Li, Vincent Sitzmann, et al."
year: 2025
venue: "Nature (MIT CSAIL)"
url: "https://www.nature.com/articles/s41586-025-09170-0"
topics: [visual-servoing, jacobian-estimation, learned-control]
status: summarized
relevance: high
maps_to: [G1, Q5]
---

## Core Problem & Claim

Classical kinematic/visuomotor Jacobians require accurate kinematic models and hand-eye calibration, breaking on uncalibrated, soft, or unknown mechanisms. **Neural Jacobian Fields** infer the spatial visuomotor Jacobian field directly from generic RGB video streams of exploratory motions, enabling closed-loop vision-based control without prior CAD kinematics or internal joint sensing.

## Method / Key Mechanism

- Observes a robot executing exploratory actuator commands from multi-view/RGB streams.
- Trains a neural field predicting how 3D points on the robot/tool move with respect to actuator commands (spatial Jacobian field).
- Uses the inferred Jacobian directly in a closed-loop velocity controller.

## Evidence & Limitations (Critical Read)

- Peer-reviewed (*Nature*, 2025). Strong generality across rigid, soft, and multi-morphology robots.
- Trades away exact analytical kinematics (`etendue`) and deterministic safety/accuracy guarantees for calibration-free learning; less compelling when a rigid industrial robot like UR5e already has accurate kinematics and only the *hand-eye / task Jacobian* is uncertain.

## Relevance to vision-guidance

Directly motivates our **G1 calibration-mismatch problem** (`g1_pose_reach_calib_mismatch` where PBVS fails `0/50` at `3.0 mm` stand-off error): rather than replacing the whole UR5e Jacobian with a neural field, we can combine known `etendue` kinematics with **learned or online-adapted image/visuomotor Jacobian estimation** (see also `LIT-008`) and benchmark against our existing PBVS/IBVS/Hybrid 2.5D suite.

## Actionable Hypotheses

1. **G1 Law #5 (`Adaptive / Learned Jacobian`):** Benchmark an online/learned Jacobian adaptation law on `g1_pose_reach_calib_mismatch` and `g1_pose_reach_wide_start` against `IbvsController` and `Hybrid25dController` (`N = 200` / `N = 50`).
