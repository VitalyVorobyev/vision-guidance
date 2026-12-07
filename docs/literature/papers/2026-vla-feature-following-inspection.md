---
id: LIT-013
title: "Assessment of a Fine-Tuned Vision-Language-Action Model for Robotic Feature-Following Inspection"
authors: "KIT inspection robotics group (2026)"
year: 2026
venue: "Neural Processing Letters / Springer (doi:10.1007/s11063-026-11860-3)"
url: "https://doi.org/10.1007/s11063-026-11860-3"
topics: [vla, feature-following, inspection, benchmarking]
status: summarized
relevance: medium
maps_to: [G2, L-track]
---

## Core Problem & Claim

While Vision-Language-Action (VLA) models are widely studied for coarse pick-and-place manipulation, their fitness for **precision-critical non-contact inspection** (following a feature trajectory accurately without physical contact) is poorly understood. The paper fine-tunes an open-source manipulation-pretrained VLA on a 2D feature-following inspection task and introduces both action-level and trajectory-level evaluation metrics.

## Method / Key Mechanism

- Adapts a pretrained VLA model via fine-tuning on simplified 2D inspection feature-following demonstrations.
- Evaluates performance using two distinct metrics: an **action-level metric** (monitoring training/fine-tuning) and a **trajectory-level execution metric** (scoring closed-loop physical rollouts against human-operator performance).

## Evidence & Limitations (Critical Read)

- Peer-reviewed (Springer, `doi:10.1007/s11063-026-11860-3`, 2026). Reports execution competitive with a human operator on simplified 2D feature-following.
- Note the crucial metrology distinction: "competitive with a human operator" is far coarser than sub-millimetre industrial metrology (`0.02–0.15 mm` achieved by our classical `EdgeTracker` + `DlsVelocityResolver`), and the paper itself relies on simplified 2D tasks.

## Relevance to vision-guidance

Provides both a **methodological warning** (action-level MSE does not guarantee trajectory-level precision — analogous to our `status.md` rule that mask IoU does not guarantee boundary RMS) and a clean reference point for why `vision-guidance` keeps VLA supervisory control out of the inner servo loop (`ROADMAP.md` Out of scope), unless tested strictly at the supervisory level (`LIT-003` MapMaker).

## Actionable Hypotheses

1. Preserve the strict action/mask-score vs. closed-loop task-space RMS separation in our Studio `Vision Lab` and `L1/L3/L4` benchmarks.
