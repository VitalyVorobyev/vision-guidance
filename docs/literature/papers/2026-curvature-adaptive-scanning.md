---
id: LIT-015
title: "Curvature-Adaptive Scanning Path Planning of Robot Optical Measurement for Large-Scale Freeform Surfaces"
authors: "RCIM contributors (2026)"
year: 2026
venue: "Robotics and Computer-Integrated Manufacturing (PII: S0736584526000530)"
url: "https://www.sciencedirect.com/science/article/pii/S0736584526000530"
topics: [active-inspection, path-planning, curvature-adaptive, optical-measurement]
status: summarized
relevance: high
maps_to: [G3, G5, Q6]
---

## Core Problem & Claim

Uniform-step or fixed-orientation scanning paths either undersample high-curvature regions of large freeform parts or waste cycle time oversampling flat regions, while violating optical sensor incidence and stand-off bounds. **Curvature-adaptive scanning path planning** modulates viewpoint spacing, sensor orientation, and feed motion according to local surface curvature.

## Method / Key Mechanism

- Estimates local surface curvature and normal variation across the workpiece.
- Adapts scan path density, stand-off, and sensor orientation to keep optical incidence and measurement coverage within bounds on curved/freeform geometry.

## Evidence & Limitations (Critical Read)

- Peer-reviewed (*RCIM*, 2026). Primarily offline/semi-online CAD- or scan-driven surface path planning rather than sub-10 ms reactive visual servoing.

## Relevance to vision-guidance

Connects directly to `G3` (`CurvedVariableGapSeam`, `Surface3dController` feed modulation) and `F7` (contour corner/curvature adaptation): today `Surface3dController` adapts feed speed to **groove area** (`e5_variable_gap_adaptive_speed`), while `ContourFollowerController` has fixed linear speed and no curvature-adaptive stand-off or look-ahead. Combining curvature-adaptive feed/orientation planning with stereo/laser local surface estimates is a natural extension for `G2`/`G3`.

## Actionable Hypotheses

1. **Curvature-adaptive feed & orientation smoothing (`F7` / `G3`):** Test curvature-based speed modulation and look-ahead tangent blending on `e5_curved_surface_seam` and sharp-corner `bracket_l` contours under `vg-cli study` (`N >= 30`).
