---
id: LIT-005
title: "Diffusion-Based View Synthesis Revisited"
authors: "Jian Zhang, Bangya Liu, Nuo Chen, et al."
year: 2026
venue: "arXiv:2612.06207"
url: "https://arxiv.org/abs/2612.06207"
topics: [novel-view-synthesis, diffusion, simulation]
status: summarized
relevance: watch
maps_to: [R2]
---

## Core Problem & Claim

Proposes **ViewNeXt**, unifying sparse-view and continuous-trajectory novel view synthesis (NVS) by freezing a pretrained video diffusion backbone and training only a lightweight camera-control routing mechanism with modest compute (`~650` GPU hours).

## Method / Key Mechanism

- Keeps a large video diffusion prior frozen while injecting camera trajectory conditioning via a lightweight routing module.
- Synthesizes continuous novel views from sparse input views with high perceptual fidelity.

## Evidence & Limitations (Critical Read)

- Preprint (`arXiv:2612.06207`); evaluated primarily on perceptual NVS fidelity rather than subpixel edge-localization geometry or calibrated stereo epipolar consistency.
- Diffusion NVS can hallucinate micro-edges or distort specular highlights across views.

## Relevance to vision-guidance

Useful contrast for Milestone `M3 / R2`: for **calibrated metrology and edge guidance**, physically based rendering (`calib-light` radiometry/BRDF + Blender Cycles) gives exact ground-truth geometry and camera poses, whereas diffusion NVS may be explored only as an appearance-augmentation stress test — never as a geometry oracle.

## Actionable Hypotheses

1. Keep `R2` anchored on deterministic physics (`calib-light` + Blender Cycles); treat generative view synthesis as watch-list only until geometric consistency is verified.
