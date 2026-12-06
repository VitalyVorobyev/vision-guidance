# Roadmap history: increments 1–12 and experiments E0–E7

Moved here from `docs/ROADMAP.md` (Appendix A) in the planning pass of 2026-12-06. The earlier roadmap listed twelve increments and marked 7–12 "Done". Below is how each one actually stands against its own gate. The current plan is in [`docs/ROADMAP.md`](../ROADMAP.md).

| Increment | Original gate (abridged) | Now | True status | Reason |
|---|---|---|---|---|
| 1 Simulation loop | Observation changes motion; seeded runs reproduce; disturbance, delay, dropout tested | foundation of all tracks | done (A) | — |
| 2 Control baseline | PBVS / IBVS baselines, line following, sweep, explicit failure status | G1a, G4 | done (A) | One start pose only; the multi-start, four-law comparison is G1 (tiers A and B). |
| 3 Real image operators | External-camera localisation, metric motion, open-loop baseline | G2a | done (B) | — |
| 4 Unknown contours | Ordered metric contour and offset path; "compare classical and learned segmentation where practical" | P1, G2b, L1 | **partial** (B) | Learned segmentation is compared offline on tier B acquisition (L1); the suite scenario does not apply its offset (H1). |
| 5 Eye-in-hand feedback | Follow a held-out contour, beat open loop, hold/stop on loss | G2 | done (B) | — |
| 6 Dynamic tracking | "Classical/learned/hybrid tracking comparison"; latency and recovery reported | G4, P3, L3 | **partial** (B) | Classical only; no learned tracker. The false-recovery gate was not enforced until this clean-up. |
| 7 Perturbations and benchmark | Seeded reproducibility, documented baseline degradation | P7 | done (A, B) | 3 seeds per scenario. |
| 8 Uncertainty and covariance-aware control | Covariance-aware beats nominal under glare; "calibrated NEES" | P5, P6 | **partial** (B) | Beats nominal by 0.015 mm on one seed in a confounded ablation and loses to the heuristic; NEES 0.02–0.22 on clean scenes is conservative, 4.25 under glare is overconfident. (Not in the original audit; found while checking the numbers and writing the book.) |
| 9 E3 dynamic tracking and recovery | ≥ 2× dynamic RMS reduction; 0 false recoveries | G4, P3 | **partial** (B) | Both gates pass and are enforced. The recovery scenario's accepted proposals were verified against a pre-jump frame (H16), and the estimator has the defects H9–H10. |
| 10 Hybrid neural-to-subpixel, E6 | "Hybrid beats coarse mask by ≥ 3×; cross-variant transfer" | P8, G6, L0, L4 | **partial** (B) | In the scenarios of this increment the prior is a truth-perturbed simulation (real models now run separately, offline, in L0/L1), the "frozen SAM2" fixtures were that simulation relabelled, the sidecar's `sam2` backend returned the NumPy baseline, and E6 has no teach phase. Only the classical refinement is shown. |
| 11 E5 laser surface/seam | ≤ 0.6 / ≤ 1.0 mm RMS; grazing-ray stop | G3, P4 | done (B) | Dropout and disturbance untested in 3D (H2). |
| 12 Active viewpoint, replay and i.MX95 contracts | Active glare improvement; "Mode C / ReplayedReal ingestion"; parity | G5, R2, R3, E1 | **partial** (B) | Active view shown on one seed in a planar E4 scenario (it was named E5). Replay tested on synthetic frames that were tagged as real. Parity compared a log with a perturbed copy of itself. |

Experiments in [`docs/EXPERIMENTS.md`](../EXPERIMENTS.md):

| Experiment | Roadmap items | Status |
|---|---|---|
| E0 Ideal visual feedback | G1a, G4 (line following), then G1 | done at tier A for one start pose; multi-start four-law comparison measured in G1 (tiers A and B) |
| E1 External-camera metric guidance | G2a | done (B), line case |
| E2 Unknown planar contour | P1, P8, L1 | classical done (B); learned comparison run offline on tier B acquisition (L1, partial) |
| E3 Dynamic object tracking | G4, P3, L3 | classical done (B); learned comparison open |
| E4 Eye-in-hand contour following | G2, G5, P5–P7 | done (B) |
| E5 3D surface and edge following | G3, P4 | laser done (B); stereo and learned depth out of scope |
| E6 Visual teach and repeat | G6, L4 | open; current E6 scenarios are prior-guided acquisition |
| E7 Embedded and physical deployment | E1–E4, R3, tier L | contract only; no device or physical evidence |
