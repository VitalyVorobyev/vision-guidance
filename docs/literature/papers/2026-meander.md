---
id: LIT-003
title: "MEANDER: Diagnosing and Bridging the Motion-Geometry Gap in Vision-Language Models"
authors: "Kang et al."
year: 2026
venue: "arXiv:2612.02737 (Google DeepMind, Caltech)"
url: "https://arxiv.org/abs/2612.02737"
topics: [vlm, spatial-reasoning, supervisory-control, geometry]
status: summarized
relevance: high
maps_to: [supervisory-vlm, T3]
---

## Core Problem & Claim

Vision-Language Models (VLMs) perform strongly on 2D appearance cues (`> 97%` under appearance shifts in the paper's benchmark) yet fail sharply on 3D motion reasoning across viewpoint and ego/exo camera changes — a gap the authors term the **motion-geometry gap**, where mid-sized open models (`4B–30B`) fall to or below random chance and models default to 2D screen-space shortcuts.

## Method / Key Mechanism

- **MEANDER** (*Motion Equivalence under Appearance, Novel-view, Domain, Ego/exo, and Rendering shifts*): renders synchronized third-person, egocentric, and moving-camera trajectories (`MEANDER-bench`: 12K QA pairs across synthetic + Ego-Exo4D; `MEANDER-data`: 120K labeled videos).
- **MapMaker**: a modular front-end combining geometric vision tools with two lightweight probes to format ground-plane, image-plane, or camera ego-motion into **structured text maps** fed to a frozen VLM.

## Evidence & Limitations (Critical Read)

- Plugging MapMaker zero-shot into 9 frozen VLMs improved MEANDER accuracy by `+6.8 pp` and `+5.8 pp` across six external motion/navigation benchmarks; LoRA fine-tuning added `+6.8–12.7 pp`.
- Preprint (`arXiv:2612.02737`); demonstrates that even augmented VLMs are high-level reasoning modules (`~5–13 pp` gains on coarse QA), nowhere near sub-millimetre closed-loop servoing accuracy.

## Relevance to vision-guidance

Directly validates our architectural thesis (`docs/research.md`): never rely on an end-to-end VLM for 3D geometry or motion. Conversely, the **MapMaker pattern** provides the clean blueprint for a future **supervisory VLM layer** in Guidance Studio: `vg-core` / `vg-perception` export calibrated 3D poses, stereo diagnostics, uncertainty covariance, and `ObservationStatus` as structured text/JSON maps so an optional VLM can diagnose failures, select tasks, or suggest recovery strategies without touching joint commands.

## Actionable Hypotheses

1. **Structured Geometric Context Export:** Expose a `MapMaker`-style diagnostic summary from `ExperimentLog` / `StereoDiagnostics` in `vg-server` so an optional supervisory assistant reasons over calibrated 3D state rather than raw camera pixels alone.
