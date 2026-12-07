---
id: LIT-009
title: "BoundMPC: Model Predictive Path Following Control with Bounded Path Deviations"
authors: "TU Wien Automation and Control Institute (ACIN) et al."
year: 2025
venue: "The International Journal of Robotics Research (IJRR)"
url: "https://doi.org/10.1177/02783649241309354"
topics: [mpc, path-following, constraint-based-control, lie-theory]
status: summarized
relevance: high
maps_to: [G2, F7]
---

## Core Problem & Claim

Standard robotic path-following controllers either track a rigid time-parameterized trajectory or lack hard guarantees on maximum lateral/orientation deviation from a Cartesian reference path under joint limits and obstacles. **BoundMPC** formulates joint-space predictive path following that tracks Cartesian position and orientation (using Lie theory on $SO(3)$) while strictly enforcing **asymmetric, spatially varying path-deviation bounds**.

## Method / Key Mechanism

- Parameterizes progress along a reference path separately from time, optimizing progress rate and joint motions over a receding horizon.
- Encodes asymmetric error corridors around the reference path (position + orientation) directly as MPC constraints rather than soft quadratic penalties alone.
- Handles joint position/velocity/acceleration bounds and collision-free corridor sets consistently.

## Evidence & Limitations (Critical Read)

- Peer-reviewed (*IJRR*, 2025). Demonstrated on real manipulators with online execution.
- Assumes an explicit geometric corridor/reference path is available; in unknown-contour visual guidance, the path itself is estimated online from noisy/delayed local perception (`EdgeTracker` + `EdgeStateEstimator`).

## Relevance to vision-guidance

Directly addresses `F7` (contour controller lacks look-ahead before corners and bounded-deviation guarantees) and extends `G2` (`ContourFollowerController`): an outer predictive progress/deviation governor around our reactive `DlsVelocityResolver` could prevent corner overshoot and FOV exit while slowing feed speed automatically when curvature or uncertainty tightens the corridor.

## Actionable Hypotheses

1. **Bounded-deviation predictive contour follower (`F7`):** Add a lightweight receding-horizon progress + lateral-bound governor on top of `ContourFollowerController` and test on `e4_eye_in_hand_contour_follow` and sharp-corner `bracket_l` (`N = 30`).
