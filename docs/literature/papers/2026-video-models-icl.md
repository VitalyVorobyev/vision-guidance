---
id: LIT-006
title: "Video models are in-context learners"
authors: "Andreas Hochlehnert, Thaddäus Wiedemer, Paul Hayes, et al."
year: 2026
venue: "arXiv:2611.40122 (Google DeepMind)"
url: "https://arxiv.org/abs/2611.40122"
topics: [foundation-models, in-context-learning, video-models]
status: summarized
relevance: watch
maps_to: [L3, L4]
---

## Core Problem & Claim

Demonstrates that off-the-shelf generative video models (e.g., Gemini Omni 1.1, Seedance 2.5) can perform spatiotemporal in-context learning from input-output video demonstrations without weight updates or architectural modifications.

## Method / Key Mechanism

- Conditions a pretrained video model on paired visual demonstration frames/clips and a query sequence to elicit task-conditioned temporal predictions (segmentation, tracking, correspondence-like transformations).

## Evidence & Limitations (Critical Read)

- Preprint (`arXiv:2611.40122`). Generative video models carry heavy latency/compute footprints and produce uncalibrated raster outputs without geometric guarantees.

## Relevance to vision-guidance

Relevant as a long-term reference for **few-shot task transfer (`L4` / `G6`)** at the supervisory/proposal tier (showing a model "teach clip A -> transfer ROI to clip B"), though currently far too heavy for real-time closed-loop execution or i.MX95 deployment (`T8`).

## Actionable Hypotheses

1. Prioritize lightweight correspondence (`Perception Encoder`, `DINOv3`, `XFeat+LightGlue`) for `L3/L4` before testing heavy video-ICL models.
