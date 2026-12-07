---
id: LIT-012
title: "Latency-Aware AI-Based Online Trajectory Generation Enabling Real-Time Robotic Laser Welding on Industrial Robot Controllers"
authors: "M. Moscatelli, C. Raffaldi, D. Colombo, M. Tanelli, A. G. Demir"
year: 2026
venue: "Procedia CIRP (14th CIRP Conference on Photonic Technologies, LANE 2026)"
url: "https://www.sciencedirect.com/science/article/pii/S221282712601276X"
topics: [latency-compensation, online-trajectory, laser-welding, industrial-control]
status: summarized
relevance: high
maps_to: [G3, T2, Q3]
---

## Core Problem & Claim

Integrating AI-based perception into closed-loop industrial robotic laser welding introduces non-negligible, variable inference and communication latency that destabilizes high-speed trajectory correction on real robot controllers. The authors present a **latency-aware AI-based online trajectory generation** pipeline designed for real-time execution on industrial controllers.

## Method / Key Mechanism

- Accounts explicitly for perception/AI inference delay and transport timing inside the online trajectory generator rather than treating delayed AI detections as instantaneous.
- Adapts laser welding trajectories smoothly within industrial controller cycle constraints.

## Evidence & Limitations (Critical Read)

- Peer-reviewed (*Procedia CIRP*, LANE 2026). Addresses real industrial robot controller timing constraints directly.
- Reinforces our `T2` and `Q3` focus: latency distribution, clock-synchronization uncertainty (`F10`), and predictor accuracy determine closed-loop bandwidth more than raw network FLOPs.

## Relevance to vision-guidance

Directly complements our `PipelineLatencyModel`, exposure-time pose association (Invariant #6), and `EdgeStateEstimator` (`SIM-0007`), where `e4` fails its `3.5°` yaw gate above `40 ms` added delay and `g1` fails near `240 ms`. Also directly supports **Phase 2 / Phase 4** when running neural proposals asynchronously alongside high-rate Rust control.

## Actionable Hypotheses

1. **Clock-sync & jitter ablation (`F10`, `T2`):** Add explicit timestamp-skew (`F10`) to `vg-sim` and benchmark latency-aware trajectory prediction (`EdgeStateEstimator` / `TargetPoseFilter`) when slow ML inference (`50–150 ms`) runs asynchronously with fast `20–100 Hz` classical tracking.
