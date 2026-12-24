# ADR 0008: Fidelity Vocabulary — Five Evidence Tiers

- **Status**: Accepted
- **Date**: 2026-12-05
- **Supersedes**: the "Mode A / B / C" wording in `docs/DESIGN.md` (since deleted), ADR 0004, ADR 0006 and ADR 0007, and the stray "Mode D" in `docs/dev/status.md`.

## Context

The word "Mode C" had three meanings in this repository:

1. physically motivated (Blender) rendering — `docs/DESIGN.md`, `vg_core::FidelityTier::PhysicallyRendered`;
2. the PNG replay manifest — ADR 0007, `docs/dev/status.md`;
3. by extension "Mode D" for live hardware — `docs/dev/status.md` only.

On top of that, a test tagged frames from the fast rasteriser as `ReplayedReal`, so a results table reported a "replayed real" row that contained no real image. A reader could not tell from a label what kind of evidence a number was.

## Decision

There are exactly five evidence tiers. Each has one letter, one name, and one `vg_core::FidelityTier` variant. The tier describes **where the observations came from**. Nothing else.

| Tier | Name | `FidelityTier` (JSON) | Observations are | State today |
|---|---|---|---|---|
| **A** | analytical | `Analytical` (`analytical`) | exact projected features with injected noise, bias, delay and dropouts; no image is formed | implemented, measured |
| **B** | synthetic image | `SyntheticImage` (`synthetic_image`) | images from the fast in-process rasteriser (`vg-sim::raster`, `vg-sim::surface`), processed by the real perception operators | implemented, measured |
| **C** | physically rendered | `PhysicallyRendered` (`physically_rendered`) | images from an offline physically based renderer | **not implemented**; no data |
| **R** | replayed real | `ReplayedReal` (`replayed_real`) | recorded images from a real camera, replayed offline | ingestion path exists; **no real data exists** |
| **L** | live hardware | `LivePhysical` (`live_physical`) | a physical camera and robot in the loop | **not implemented**; gated out of CI |

Rules:

1. **Use these names everywhere**: docs, doc comments, scenario metadata shown in the Studio, results tables, PR descriptions. Write "tier B" or "tier B (synthetic image)". Do not write "Mode A/B/C/D". `CONTRIBUTING.md`'s reporting names (`analytical`, `synthetic-image`, `physically-rendered`, `replayed-real`, `live-physical`) are the same five tiers.
2. **The replay manifest is an ingestion format, not a tier.** `vg_eval::ReplayDatasetManifest` (`manifest.json` + PNG frames, `vg-cli replay-dataset`) can carry tier B, C or R images. The manifest's `fidelity` field declares which; the code copies it into the log without checking it. A log's tier is therefore only as trustworthy as whoever wrote the manifest.
3. **Synthetic data is never labelled R.** `vg_eval::write_synthetic_replay_dataset` always writes `SyntheticImage`. Tests that exercise the replay path on rasterised frames are ingestion-path tests on tier B data and are named so.
4. **A tier says nothing about learned models.** Whether a prior came from a learned model, a classical operator or a simulation is recorded separately in `PriorProposal::{provider, model_version, license}` and `RunSummary::prior_provenance`. A simulated prior must be labelled as a simulation (`truth_perturbed_sim`) and must not carry a real model's name or licence.
5. **Results do not transfer between tiers.** A number measured at tier A or B is a statement about the simulation. Re-run at the higher tier before making the claim there.
6. **"Not implemented" is stated in the tier, not hidden.** A document that mentions tier C, R or L must not imply data or a working adapter exists.
7. **Device parity is separate from tiers.** `vg_eval::compare_desktop_vs_device` compares two logs. Until an embedded device has produced a log, results from it are a self-test of the comparison, and are described that way.

## Consequences

- "Mode C" and "Mode D" are retired. ADR 0004 and ADR 0007 carry dated amendments that map their wording onto the tiers; their original text is kept as history.
- Every results table in `docs/dev/status.md` carries a tier column, and rows that depend on a simulated prior, on synthetic replay, or on the comparison self-test say so.
- `FidelityTier::code()` returns the tier letter for CLI and reports; the Studio shows "Tier A · analytical" / "Tier B · synthetic image".
- The `FidelityTier` enum and its serialised names are unchanged, so saved logs remain readable.
- Tiers C, R and L are roadmap items (`docs/ROADMAP.md`, tracks 4 and 5, milestone M3 and later), not capabilities.

## Amendment (2026-12-22)

Points that call tier C "not implemented" above predate the tier C work and are no longer true. Tier C data exists since 2026-12-07: `assets/datasets/{e4_tier_c_cycles, l3_occlusion_seq, l4_variant_tier_c, q9_stereo_tier_c}`, rendered offline with Blender Cycles and replayed in tests. No real (tier R) image has been processed at this date. Current state: [`status.md`](../status.md).

## Amendment (2026-12-24): what is removed

Point 7 no longer has code: the comparison of two logs is removed, because no device ever produced one ([ADR 0007](0007-replay-and-embedded-imx95-contract.md)). The tier C datasets `l3_occlusion_seq` and `l4_variant_tier_c` are removed with their studies; `e4_tier_c_cycles` and `q9_stereo_tier_c` stay.
