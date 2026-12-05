# ADR 0004: Mode B Fast Image Synthesis & Metrology Pipeline

- **Status**: Accepted
- **Date**: 2026-12-03

## Context

Closed-loop visual contour following (E1, E2, E4) requires deterministic, sub-millisecond image synthesis in CI (`FidelityTier::SyntheticImage`) that respects the full pinhole + Brown-Conrady distortion chain without leaking ground truth into perception.

## Decision

1. **Mode B SDF Rasterizer (`vg-sim::raster`)**:
   - Precompute per-pixel normalized rays once per camera model via `vision_calibration_core::CameraModel::backproject_pixel` (`PixelCentre::Integer`).
   - Intersect rays with the true moving workpiece `z = 0` plane (`world_se3_object(t)`), evaluate exact analytic SDF (`PlanarShape` + distractors), apply Gaussian-blurred step edge intensity (`libm::erf`), optional spatial gradient, optional pixel occlusion mask, and seeded `ChaCha8Rng` noise into `vision_metrology::Image<u8>`.
2. **Pure Metrology Composition (`vg-perception`)**:
   - External initialization composes `otsu_threshold` -> `boundaries_of_mask` (`LoopKind::Outer`/`Hole`, `is_clipped()`) -> `simplify_polyline_rdp` -> two-pass closed `EdgeTracker` (enforcing clockwise winding in image coordinates so `+n` points inward for `PolaritySelect::Rising`) -> `Curve::to_plane` -> `Curve::offset` with explicit `OffsetDefect` diagnostics.
   - Online eye-in-hand tracking (`track_local_edge`) projects a local arc of the prior metric curve into the current eye-in-hand frame via `AssumedCalibration` at exposure time, runs open-prior `EdgeTracker`, and maps valid stations back to the assumed worktable via `pixel_to_plane`. Failed support or high residuals return `ObservationStatus::Lost` / `OutOfView` explicitly.

## Consequences

- Zero forked edge/contour/offset code; `vision-metrology` handles all image operators.
- Closed-loop E4 tests run deterministically in milliseconds per simulation.

## Amendment (2026-12-05, roadmap and docs clean-up)

- **Vocabulary**: "Mode B" in this ADR is **tier B (synthetic image)** in the vocabulary of [ADR 0008](0008-fidelity-vocabulary.md). The rasteriser is a fast signed-distance renderer with blur, noise, procedural texture and glare. It is not a physically based renderer and its images are not real images.
- **Timing**: "sub-millisecond image synthesis" and "closed-loop E4 tests run deterministically in milliseconds per simulation" are not what is measured. The closed-loop E4 scenario (`e4_eye_in_hand_contour_follow`, 4.49 s simulated, 450 steps, 20 Hz camera) takes about **4–6 s wall-clock in a debug build** (5.8 s measured on the development machine on 2026-12-05) and about **0.36 s in a release build** on the same machine. Analytical (tier A) runs are in the millisecond range (about 20 ms debug, 1.5 ms release for `e0_pbvs_converge`). The run is deterministic for a fixed seed; that part of the claim holds.
