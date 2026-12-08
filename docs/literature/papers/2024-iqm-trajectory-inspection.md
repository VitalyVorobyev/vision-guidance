---
id: LIT-014
title: "Exploiting Image Quality Measure for Automatic Trajectory Generation in Robot-Aided Visual Quality Inspection"
authors: "Springer IJAMT contributors (2024)"
year: 2024
venue: "The International Journal of Advanced Manufacturing Technology (doi:10.1007/S00170-024-13609-5)"
url: "https://doi.org/10.1007/S00170-024-13609-5"
topics: [active-vision, image-quality, inspection, trajectory-generation]
status: summarized
relevance: high
maps_to: [G5, Q6, T1]
---

## Core Problem & Claim

Programming robot inspection paths manually or from CAD models is costly and fails to guarantee sharp focus, proper stand-off, and glare-free contrast across unknown 3D parts. The authors use **Image Quality Measures (IQMs)** (such as focus/sharpness and visual quality metrics) directly in the loop to adapt camera distance, pose, and scanning trajectories automatically.

## Method / Key Mechanism

- Evaluates local image quality metrics from live camera views (focus sharpness, contrast/exposure quality).
- Optimizes viewpoint/stand-off and scanning trajectory incrementally to maximize image quality without needing full prior CAD geometry.

## Evidence & Limitations (Critical Read)

- Peer-reviewed (*Int. J. Adv. Manuf. Technol.*, 2024; `doi:10.1007/S00170-024-13609-5`).
- Directly illuminates why our naive `GlareTiltController` failed (removed 2026-12-08, `SIM-0015`; `SIM-0001` / `F17`: `5/30` wins vs. fixed view on `Shading::Lit`): a fixed-azimuth tilt heuristic optimizes neither predicted image quality nor calibrated task covariance!

## Relevance to vision-guidance

Essential input for **Phase 3 (photometric DoF + BRDF glare)** and reopening `G5 / Q6` cleanly: once our shared `calib-light` photometric renderer models real **thin-lens DoF blur, $\cos^4\theta$ falloff, and directional GGX specular lobes**, an **IQM + calibrated uncertainty (`T1`)** active-view controller has a real physical signal to optimize (trading incidence angle against defocus and specular glare).

## Actionable Hypotheses

1. **IQM + Calibrated Uncertainty Viewpoint Rule (`G5`/`Q6` under Tier C-lite):** Replace the refuted `F17` heuristic tilt with a 1-step expected-information / IQM objective combining local edge gradient SNR, saturation fraction, and DoF sharpness once `calib-light` optics are wired into `vg-sim`.
