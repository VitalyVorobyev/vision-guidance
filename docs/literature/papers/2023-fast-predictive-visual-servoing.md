---
id: LIT-010
title: "Fast predictive visual servoing: A reference governor-based approach"
authors: "Control Engineering Practice contributors (2023)"
year: 2023
venue: "Control Engineering Practice (doi:10.1016/j.conengprac.2023.105521)"
url: "https://doi.org/10.1016/j.conengprac.2023.105521"
topics: [visual-servoing, predictive-control, reference-governor, multirate]
status: integrated
relevance: high
maps_to: [G1, G2, T2]
---

## Core Problem & Claim

Full nonlinear visual-servoing MPC is often too slow for high-rate robot control loops, whereas purely reactive IBVS/PBVS violates field-of-view, joint-velocity, and acceleration constraints (e.g., camera retreat or FOV exit on wide starts). A **reference governor** decouples constraint enforcement from the fast reactive inner servo loop.

## Method / Key Mechanism

- Keeps a simple, fast inner visual-servoing controller running at servo rate.
- Inserts an outer/slower predictive **reference governor** that modifies the intermediate visual/pose setpoint along a finite horizon so FOV visibility, joint limits, and velocity/acceleration bounds remain satisfied.

## Evidence & Limitations (Critical Read)

- Peer-reviewed (*Control Engineering Practice*, 2023; `doi:10.1016/j.conengprac.2023.105521`).
- Matches our multirate architecture (`docs/research.md`): inner reactive servo loop at 100 Hz (`dt = 0.01 s`) supervised by a slower constrained governor.

## Relevance to vision-guidance

Directly addresses two concrete failures measured in `docs/dev/status.md`:
1. `g1_pose_reach_wide_start`: IBVS retreats and hits FOV exit / singularity guard in `37/200` trials; PBVS loses the part on straight Cartesian paths in `16/200` trials.
2. `e4` / `g1` latency limit (`240 ms` delay limit, `T2`): a predictive reference governor paired with `TargetPoseFilter` / `EdgeStateEstimator` can enforce FOV margins and smooth transients under delay.

## Actionable Hypotheses

1. **FOV-safe Reference Governor for `G1` (`IBVS`/`PBVS`):** Add an intermediate reference-governor wrapper enforcing projected feature margin `>= 20 px` inside image bounds and test on `g1_pose_reach_wide_start` (`N = 200`, reducing `16/200` PBVS and `37/200` IBVS FOV exits).
