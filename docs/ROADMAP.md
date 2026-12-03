# Roadmap

Treat the sequence below as a dependency order, not an inflexible schedule. A two-week sprint is a useful planning unit. The six initial increments assume dedicated R&D capacity; re-estimate after the first working experiment.

| Increment | Demonstrable outcome | Gate |
|---|---|---|
| 1 — Simulation loop | A deterministic virtual robot/camera/target loop backed by etendue, with ideal observations, one simple controller, logs and replay. | Observation changes subsequent motion; seeded runs reproduce; disturbance, delay, dropout and frame conventions tested. |
| 2 — Control baseline | PBVS and IBVS research baselines and an ideal line-following task. | Convergence and error curves, documented observability and control limits, parameter sweep, explicit failure status. |
| 3 — Real image operators | External-camera localization of a known planar part or line and metric motion from a rendered image. | Independent truth confirms metric path/pose errors; no truth leakage into the perception path; report open-loop baseline. |
| 4 — Unknown contours | Select an unfamiliar shape and generate an ordered, refined, metric contour and offset path. | Compare classical and learned segmentation where practical; concavity, holes, clipping and distractors tested; no invalid paths silently accepted. |
| 5 — Eye-in-hand feedback | Virtual robot follows a held-out planar contour with local visual feedback. | Compare with open-loop under perturbation, report metric errors and completion, test hold/stop on lost observations. |
| 6 — Dynamic tracking | Moving objects, timing perturbations, classical/learned/hybrid tracking comparison. | Reproducible tracking and robot-task benchmark; latency and failure/recovery reported. |

## After the first milestone

Advance to calibrated 3D surface/edge following, teach & repeat across object variants, two-camera coordination, more realistic rendering, embedded deployment and physical-cell validation. Choose priority based on experimental evidence and the team's industrial applications. Do not block the central milestone on these tracks.

### Phase 2 Research & Engineering Sequence (aligned with `docs/research.md`)

| Increment | Focus | Primary Gate | Status |
|---|---|---|---|
| 7 — High-fidelity perturbations & benchmark harness | Staged pipeline latency, Markov burst drops, servo lag/bias, Mode B photometric hazards, Monte Carlo `bench` CLI | Seeded reproducibility + documented baseline degradation | **Done (PR #5)** |
| 8 — Uncertainty propagation & covariance-aware control | Analytical ray/hand-eye covariance, glare saturation rejection, Mahalanobis gating, NEES/95% coverage | `CovarianceAware` improves glare RMS over `Nominal`; calibrated NEES | **Done (PR #6)** |
| 9 — E3 dynamic tracking & multirate recovery | Timestamp-aware EKF delay comp + 3-tier recovery (`EdgeTracker` -> `TranslationEstimator` -> `ShapeMatcher` gate) | `>= 2x` dynamic RMS reduction; `0` false recoveries on adversarial proposals | **Done (PR #7)** |
| 10 — Hybrid neural-to-subpixel (E2 ablation & E6) | `RegionPriorProvider` trait, Python ML sidecar (`ml/`), E2 cluttered ablation & E6 cross-variant teach-and-repeat | Hybrid beats coarse mask by `>= 3x`; cross-variant transfer within gate | **Done (PR #8)** |
| 11 — E5 calibrated 3D laser surface/seam following | Calibrated light sheet + `laser_line_to_profile` + continuous Darboux frame + 6-DOF seam servoing | `<= 0.6 mm` tilted / `<= 1.0 mm` curved RMS; grazing-ray `Hold -> Stopped` | **Done (PR #9)** |
| 12 — Active viewpoint & Mode C / i.MX95 contracts | Uncertainty/glare viewpoint optimization + `ReplayDatasetManifest` + Verdin i.MX95 parity schema | Active glare avoidance improvement + offline Mode C/`ReplayedReal` ingestion | **Done (PR #10)** |

## Parallel tracks (optional)

- Geometry: coordinate the existing vision-metrology backlog and missing boundary/curve operators; use a temporary narrow experimental implementation only when necessary to unblock the demonstrator, with a plan to upstream reusable code.
- ML: evaluate pretrained models on held-out rendered and real images, benchmark quality and cost, investigate distillation and lightweight inference; verify licenses.
- Optics: investigate reusable calib-light photometric/defocus operators, and validate simulation against physical images once available.
- Embedded: establish portable input/output contracts; measure actual i.MX95 behaviour early when hardware is available, without making it a dependency for software-only CI.

## Definition of done for an increment

A runnable scenario, deterministic tests where applicable, numerical metrics with declared conditions, documented limitations and a short demonstration. Record whether each result is analytical, synthetic-image, physically rendered, replayed real data, or live physical. Keep changes incremental and avoid building all layers at once.
