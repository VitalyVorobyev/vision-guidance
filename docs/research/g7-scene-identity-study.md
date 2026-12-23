# G7 scene identity study — is a learned proposer needed once a classical appearance check exists?

Roadmap items `U1` and `U4`, backlog `F29` and `F30`, [ADR 0017](../dev/adr/0017-scene-understanding-before-metric-tracking.md) §6 and its addendum. Companion of [`learned-vision-track.md`](learned-vision-track.md).

## Question

On a cluttered table with a **same-geometry twin** of the target, the classical CAD-edge search is right on about 3 % of scenes (`status.md`, `SIM-0017`): the twin fits the model as well as the target does. Two remedies get the **same operator input**, one teach image of the target alone:

- **classical + appearance check** (`F30`): after the classical pose, compare the part's appearance with the teach image (per material: mean intensity, interquartile spread, mean gradient; `vg_perception::appearance`);
- **learned proposer + classical refinement** (`F29`): a real segmenter finds every part instance in the survey frame, a one-shot matcher names the one most like the teach image, and the classical detector searches and verifies only there (`vg-ml-export-g7`, frozen files, replay in Rust).

Is the learned proposer **needed** once the classical check exists, and in which condition?

## Design (frozen before the held-out run)

Written on 2026-12-08 after development on the dev split and **before** any held-out proposal was exported or any arm was run on a held-out scene. The commit that adds this section precedes the commit that adds held-out results; the manifests' `exported_utc` stamps say the same.

**Scenes.** `g7_clutter_classical` (tier B, lit mesh renderer, dome fixture on a vibrating plate among other parts, survey frame from 0.55 m), 400 scenes from seed 9100 per condition; dev = even index (200), held-out = odd index (200). Three conditions, the same seeds in each:

| Condition | Twin | What tells it apart |
|---|---|---|
| `twin` | dome fixture, albedo × 1.5 (brighter finish) | mean brightness |
| `notwin` (control) | dropped (`--drop-twins`) | — (size variant and snowflake only) |
| `marked` (harder) | dome fixture, the target's finish plus printed stripes on the cap (12 mm period, ± 40 %; `--marked-twin`) | texture, **not** mean brightness |

**Operator input.** One teach image per target: the target alone at the station, 30° about the vertical from its nominal pose, from the survey pose, rendered with its own noise seed (`references/dome_fixture.png` in the export). Both the classical check and the learned matcher get only that image.

**Arms** (`vg-cli g7-scene-study --design identity`, paired on the same frames):

| # | Arm | Input |
|---|---|---|
| 0 | classical survey-wide search | model |
| 1 | classical + appearance check, brightness only | model + teach image |
| 2 | **classical + appearance check, full** — the comparator | model + teach image |
| 3 | simulated oracle (truth-derived labels, 6 px box noise; an upper bound, not a model) | truth |
| 4, 5 | `sam2_dinov3` (SAM 2.1 instances, DINOv3 identity) + refinement, without / with the full check | teach image |
| 6, 7 | `sam2_pecore` (SAM 2.1 instances, PE-Core identity) + refinement, without / with the full check | teach image |
| 8, 9 | `sam2_intensity` (SAM 2.1 instances, intensity statistics as identity: the control for the learned feature) + refinement, without / with the full check | teach image |

**Proposer settings** (chosen on dev; `ml/vg_ml/scene_proposals.py`): SAM 2.1 Hiera tiny, 12 × 9 point grid, per point the largest of three masks with predicted IoU ≥ 0.8 and area 0.6–40 % of the frame, mask NMS at 60 % overlap of the smaller mask, largest connected part at quarter resolution; identity by cosine similarity to the teach instance (the instance containing the teach image's centre) over its four quarter turns; DINOv3 ViT-S/16 mean of L2-normalised patch tokens with ≥ 50 % mask cover on a 224 px masked square crop; PE-Core-S/16 image embedding of a 384 px crop; intensity control `exp(−max |ln ratio|)` of mean, IQR and mean gradient of the 3 px-eroded mask. Labelling: the most similar instance and any within **0.05** of it get the target label, the others `other`; proposals are **boxes** (no polygon), target-labelled instances only (`--target-only`). CPU, float32, `torch` seed 0, `HF_HUB_OFFLINE=1`, nothing else running. Modelled proposer latency = the measured `wall_ms` per frame (segmentation + identity).

**Appearance check settings** (chosen on dev; `AppearanceCheckConfig::default()`): erosion 3 px, ≥ 150 px per material, |ln gain| ≤ 0.25, |ln spread| ≤ 0.5, |ln texture| ≤ 0.45, floor 4 DN; brightness mode compares the pooled mean only. The check's cost is modelled as 2 ms per refined candidate.

**Scoring.** As ADR 0017 §6: found correct = within 5 mm / 5° of the target; *failure* = anything else (wrong object, wrong pose, ambiguous, not found); *confidently wrong* = wrong object or wrong pose.

### Gate (per learned arm 4–7 and per condition, held-out N = 200)

A learned arm **passes** against the comparator (arm 2, classical + full appearance check) when all three hold (ADR 0017 §6):

- **(a)** fewer failures, paired exact one-sided sign test on the discordant scenes, p < 0.05;
- **(b)** pose error of found-correct scenes: the upper end of the Student-t 95 % CI of the arm's mean position error ≤ the comparator's mean + 0.1 mm;
- **(c)** confidently wrong ≤ the comparator's one-sided 95 % upper bound.

The learned proposer is **needed** in a condition when at least one of arms 4–7 passes there. Twelve gate tests are run (4 arms × 3 conditions); a pass is also reported with a Holm correction over the twelve. Arms 8–9 are reported but are not learned methods: if they pass where the learned arms pass, the gain comes from the segmenter and the classical statistics, not from the learned feature. Latency (modelled, with the proposer's measured time) is reported for every arm and is **not** part of the gate.

**Deviations from ADR 0017 §6 stated in advance.** The ADR asks for tier C or better; this study is tier B (the tier C plan is in the backlog). The comparator is the strongest classical method with the same input (classical + full check), not the classical search alone; the gate against arm 0 is shown in the per-arm table (`vs classical` column) for reference.

**Detector.** All results on this page were measured with the detector of commit `8c5ea21`. The present one holds where the classical arm here takes the wrong object ([results](../dev/results/object-following.md)).

### Development results (dev split, N = 200 per condition, final settings)

Wall times on dev were measured with eight study threads and the proposer sharing the CPU; they are inflated.

| Arm | `twin` | `notwin` | `marked` |
|---|---:|---:|---:|
| classical | 6/200 (46 wrong, 148 ambiguous) | 196/200 | 27/200 (14 wrong, 159 ambiguous) |
| + brightness check | 193/200 (6 wrong) | 196/200 | 27/200 |
| + full check | **200/200** | 199/200 | **199/200** |
| sim oracle | 197/200 | 199/200 | 197/200 |
| `sam2_dinov3` | 193/200 (4 wrong) | 198/200 | 195/200 |
| `sam2_dinov3` + full check | 197/200 | 198/200 | 195/200 |
| `sam2_pecore` | 192/200 (5 wrong) | 198/200 | 195/200 |
| `sam2_pecore` + full check | 197/200 | 198/200 | 195/200 |
| `sam2_intensity` | 197/200 | 198/200 | 195/200 |
| `sam2_intensity` + full check | 197/200 | 198/200 | 195/200 |

Choices made on dev: (1) **boxes, not polygons** — the understand stage shrinks a polygon about its vertex mean, which is off-centre for an unevenly simplified outline; with polygons one dev scene ended in a wrong pose and DINOv3 had 191/200 instead of 192/200 at margin 0; (2) **margin 0.05** — at margin 0 DINOv3 named the twin in 5 of 200 dev twin scenes (similarity gaps 0.000–0.032), PE-Core in 6; with the margin both are proposed, the twin first when it scores higher, and the appearance check then rejects it (no effect without the check); (3) **appearance thresholds** — on well-aligned target poses the gain lies within −0.14…+0.18, spread ≤ 0.2 and texture ≤ 0.35; the brighter twin's gain is +0.36…+0.42, the marked twin's spread about +0.78 and texture about +0.6 at gain ≈ 0. On the marked twin no identity method ever named the twin first (smallest similarity gap target − twin: DINOv3 0.028, PE-Core 0.008, intensity control 0.049; the control's spread and gradient see the stripes). Three dev twin scenes (five marked) are ambiguous in **every** proposal arm (SAM-based and simulated alike) and found by the survey-wide search: inside a proposal the narrowed search keeps a near-symmetric copy within the ambiguity gap.

### Expectation stated in advance

From dev: the classical + full check is at or near the ceiling in every condition, so **no learned arm can show fewer failures** and every gate is expected to **fail** on (a). The learned arms are expected to be faster in the Rust stage (about 60–100 ms against about 650 ms of search) but slower end to end, because SAM 2.1 tiny + a ViT costs about 1.1–1.8 s per frame on this CPU. DINOv3 and PE-Core are not expected to beat the intensity control on the brighter twin (it differs in brightness, which the control measures directly). If the held-out result differs, it is reported as it comes out.

## Held-out result

Run on 2026-12-08 after the pre-registration commit (`16112e4`, `f88f156` after the rebase onto main; author date 23:01:36 +01:00; the held-out manifests' `exported_utc` starts at 22:01:41Z, i.e. five seconds later). Proposer: `vg-ml-export-g7 --split heldout --target-only` with the settings above, CPU float32, one process. Study: `vg-cli g7-scene-study --design identity --scenes 400 --split heldout --threads 1` (release). Frozen files and manifests: `assets/proposals/g7_identity/<condition>/`. Tier B, Apple M4 Pro laptop shared with other jobs (the proposer times are means over 200 frames and include that contention).

Found correct with Wilson 95 % intervals; failures broken down as W = wrong object, P = wrong pose, A = ambiguous, N = not found; pose error = mean position error of found-correct scenes with its Student-t 95 % CI; wall = the Rust understand stage alone, single thread; latency = modelled understand latency including the proposer's measured time.

**`twin`** (brighter twin; 193/200 scenes have it in the searched area):

| Arm | Found correct (95 % CI) | W / P / A / N | Pose error mm (95 % CI) | Wall ms | Proposer ms | Latency s |
|---|---|---|---|---:|---:|---:|
| classical | 3/200 [0.5, 4.3] % | 57 / 0 / 140 / 0 | 0.79 [0.10, 1.48] (n = 3) | 454 | — | 0.485 |
| + brightness check | 188/200 [89.8, 96.5] % | 8 / 0 / 4 / 0 | 0.94 [0.88, 1.01] | 473 | — | 0.509 |
| **+ full check** (comparator) | **196/200** [95.0, 99.2] % | 0 / 0 / 4 / 0 | 0.94 [0.88, 1.01] | 473 | — | 0.509 |
| sim oracle | 197/200 [95.7, 99.5] % | 0 / 0 / 3 / 0 | 0.93 [0.87, 0.99] | 63 | — | 0.213 |
| `sam2_dinov3` | 192/200 [92.3, 98.0] % | 5 / 1 / 2 / 0 | 0.93 [0.86, 0.99] | 61 | 1809 | 1.869 |
| `sam2_dinov3` + full check | 197/200 [95.7, 99.5] % | 0 / 1 / 2 / 0 | 0.93 [0.87, 0.99] | 70 | 1809 | 1.881 |
| `sam2_pecore` | 190/200 [91.0, 97.3] % | 7 / 1 / 2 / 0 | 0.93 [0.87, 0.99] | 61 | 2015 | 2.076 |
| `sam2_pecore` + full check | 197/200 [95.7, 99.5] % | 0 / 1 / 2 / 0 | 0.93 [0.87, 0.99] | 71 | 2015 | 2.088 |
| `sam2_intensity` (control) | 197/200 [95.7, 99.5] % | 0 / 1 / 2 / 0 | 0.93 [0.87, 0.99] | 60 | 1223 | 1.284 |
| `sam2_intensity` + full check | 197/200 [95.7, 99.5] % | 0 / 1 / 2 / 0 | 0.93 [0.87, 0.99] | 69 | 1223 | 1.294 |

**`notwin`** (control; no same-geometry twin):

| Arm | Found correct (95 % CI) | W / P / A / N | Pose error mm (95 % CI) | Wall ms | Proposer ms | Latency s |
|---|---|---|---|---:|---:|---:|
| classical | 197/200 [95.7, 99.5] % | 0 / 0 / 3 / 0 | 1.09 [1.02, 1.16] | 453 | — | 0.485 |
| + brightness check | 197/200 | 0 / 0 / 3 / 0 | 1.09 [1.02, 1.16] | 473 | — | 0.509 |
| **+ full check** (comparator) | **198/200** [96.4, 99.7] % | 0 / 0 / 2 / 0 | 1.09 [1.02, 1.16] | 472 | — | 0.509 |
| sim oracle | 200/200 [98.1, 100] % | 0 / 0 / 0 / 0 | 1.07 [1.00, 1.13] | 62 | — | 0.213 |
| `sam2_dinov3` (± check) | 199/200 [97.2, 99.9] % | 0 / 0 / 1 / 0 | 1.06 [1.00, 1.13] | 60 / 68 | 1506 | 1.566 / 1.576 |
| `sam2_pecore` (± check) | 199/200 | 0 / 0 / 1 / 0 | 1.06 [1.00, 1.13] | 60 / 69 | 1645 | 1.706 / 1.716 |
| `sam2_intensity` (± check) | 199/200 | 0 / 0 / 1 / 0 | 1.06 [1.00, 1.13] | 60 / 68 | 1124 | 1.185 / 1.195 |

**`marked`** (twin with the target's finish plus printed stripes; 193/200 in the searched area):

| Arm | Found correct (95 % CI) | W / P / A / N | Pose error mm (95 % CI) | Wall ms | Proposer ms | Latency s |
|---|---|---|---|---:|---:|---:|
| classical | 19/200 [6.2, 14.4] % | 29 / 0 / 152 / 0 | 0.95 [0.71, 1.18] | 453 | — | 0.485 |
| + brightness check | 19/200 [6.2, 14.4] % | 29 / 0 / 152 / 0 | 0.95 [0.71, 1.18] | 471 | — | 0.509 |
| **+ full check** (comparator) | **199/200** [97.2, 99.9] % | 0 / 0 / 1 / 0 | 0.94 [0.87, 1.00] | 471 | — | 0.509 |
| sim oracle | 197/200 [95.7, 99.5] % | 0 / 0 / 3 / 0 | 0.93 [0.87, 0.99] | 63 | — | 0.213 |
| `sam2_dinov3` (± check) | 197/200 [95.7, 99.5] % | 0 / 1 / 2 / 0 | 0.94 [0.88, 1.00] | 60 / 68 | 1549 | 1.609 / 1.619 |
| `sam2_pecore` (± check) | 197/200 | 0 / 1 / 2 / 0 | 0.94 [0.88, 1.00] | 60 / 68 | 1719 | 1.779 / 1.789 |
| `sam2_intensity` (± check) | 197/200 | 0 / 1 / 2 / 0 | 0.94 [0.88, 1.00] | 60 / 68 | 1091 | 1.152 / 1.162 |

### Gate

Against classical + full appearance check, paired on the same 200 held-out frames:

| Condition | Learned arm | Failures (arm vs comparator) | Discordant (arm right / comparator right) | p, one-sided | (a) | Pose error upper 95 % vs comparator mean + 0.1 | (b) | Confidently wrong vs comparator upper bound | (c) | Gate |
|---|---|---|---|---:|---|---|---|---|---|---|
| twin | `sam2_dinov3` | 8 vs 4 | 4 / 8 | 0.93 | no | 0.99 ≤ 1.04 mm | yes | 6 vs 2.7 | no | **fail** |
| twin | `sam2_dinov3` + check | 3 vs 4 | 4 / 3 | 0.50 | no | 0.99 ≤ 1.04 | yes | 1 vs 2.7 | yes | **fail** |
| twin | `sam2_pecore` | 10 vs 4 | 4 / 10 | 0.97 | no | 0.99 ≤ 1.04 | yes | 8 vs 2.7 | no | **fail** |
| twin | `sam2_pecore` + check | 3 vs 4 | 4 / 3 | 0.50 | no | 0.99 ≤ 1.04 | yes | 1 vs 2.7 | yes | **fail** |
| notwin | `sam2_dinov3` (± check) | 1 vs 2 | 2 / 1 | 0.50 | no | 1.13 ≤ 1.19 | yes | 0 vs 2.7 | yes | **fail** |
| notwin | `sam2_pecore` (± check) | 1 vs 2 | 2 / 1 | 0.50 | no | 1.13 ≤ 1.19 | yes | 0 vs 2.7 | yes | **fail** |
| marked | `sam2_dinov3` (± check) | 3 vs 1 | 1 / 3 | 0.94 | no | 1.00 ≤ 1.04 | yes | 1 vs 2.7 | yes | **fail** |
| marked | `sam2_pecore` (± check) | 3 vs 1 | 1 / 3 | 0.94 | no | 1.00 ≤ 1.04 | yes | 1 vs 2.7 | yes | **fail** |

All twelve gate tests fail; none comes near p < 0.05 (smallest p = 0.50), so the Holm correction changes nothing. The intensity-control arms (not gated) give the same picture: 3 vs 4, 1 vs 2 and 3 vs 1 failures.

### Verdict

**At tier B, the learned proposer is not needed in any of the three conditions once the classical appearance check exists.** It does not lower the failure rate, it keeps the pose error, and it is three to four times slower end to end (1.15–2.09 s modelled latency against 0.51 s).

- **The classical check removes the identity failure.** It takes the classical search from 3/200 to 196/200 with the brighter twin and from 19/200 to 199/200 with the marked twin. A brightness-only check fixes the brighter twin (188/200) but does nothing for the marked one (19/200): texture statistics are needed, and three per-material numbers suffice here.
- **The learned identity feature adds nothing over plain intensity statistics.** On the brighter twin DINOv3 and PE-Core named the twin first in 5 and 7 held-out scenes; the intensity control never did (197/200 without any check). On the marked twin all three were equal (197/200). What the proposer arms do contribute comes from the **SAM 2.1 instance regions**: with any identity rule, the classical search inside a region is about 60–70 ms instead of about 470 ms.
- **Learned without the check is confidently wrong more often than the comparator** on the brighter twin (6 and 8 against an upper bound of 2.7), failing (c) as well as (a). The check after the proposal repairs that (1 wrong pose left, a near-symmetric copy).
- **The remaining failures are the same kind in every proposal arm**: 1–3 scenes ambiguous inside a correct proposal, where the narrowed search keeps a near-symmetric copy within the ambiguity gap; the survey-wide search with the check resolves some of these, the simulated oracle has the same failure. These decide the 1–4 scene differences in the gate, not identity.
- **Latency.** The proposer's measured CPU time (1.1–2.0 s per frame: SAM 2.1 tiny with a 108-point grid ≈ 1.0–1.2 s, plus 0.4–0.8 s for the identity network and its crops) is larger than the whole classical search it saves (≈ 0.45 s). In the closed loop this matters: in `g7_clutter_learned` the survey result arrives 1.7 s after its capture, older than the follower's default 1 s dropout limit, which would stop the controller (the preset raises the limit to 2.5 s).

### What would have to be true for a learned proposer to win

1. **A failure of the comparator that the proposer does not share.** Here the classical check fails nowhere on identity. It would fail where the target's appearance in the survey frame departs from the teach image by more than its thresholds (lighting, specular highlights, pose-dependent shading, dirt — tier C/R), where a variant differs in a marking whose mean, spread and gradient match (text, a logo, colour seen in grey), or where the chamfer search never produces a candidate on the target (heavy occlusion, a part with no reliable CAD edges). Each is a new condition for this study, at tier C first.
2. **A frame the survey search cannot cover cheaply.** The classical search cost grows with the searched area; a segmenter's does not. On a table-wide survey (`U2`: several frames or a wider view) the trade could reverse.
3. **A proposer that costs less than the search it replaces**: an accelerator or a distilled model under about 0.4 s per frame end to end. On CPU, SAM 2.1 tiny alone already costs twice the classical search.
4. **A better identity feature than DINOv3 / PE-Core global descriptors** for same-geometry variants. On these frames a masked-crop embedding ranked a brighter twin above the target in 2.5–3.5 % of scenes, where intensity statistics did not.

### Models and licences

| Model | Use here | Revision | Licence | Notes |
|---|---|---|---|---|
| SAM 2.1 Hiera tiny (`facebook/sam2.1-hiera-tiny`) | instance proposer (all learned arms and the control) | `de431c4` | Apache-2.0 | public |
| DINOv3 ViT-S/16 (`facebook/dinov3-vits16-pretrain-lvd1689m`) | identity (`sam2_dinov3`, the showcase) | `114c137` | **DINOv3 License** (custom Meta licence) | gated; section 1.b.v prohibits trade-controlled and military / weapons end uses; redistribution must carry the agreement |
| PE-Core-S/16 (`timm/vit_pe_core_small_patch16_384.fb`) | identity (`sam2_pecore`) | `255fa76` | Apache-2.0 | public; via `timm` 1.0.31 |
| SAM 3 (`facebook/sam3`) | tried on dev only (text prompts "square plate", "sphere"), not used | `3c879f3` | **SAM License** (custom Meta licence) | gated; 3–14 s per call on this CPU, so not pursued |

No weights are committed; the manifests record the weight SHA-256 of every model used. The frozen proposal files are derived outputs, not weights; the DINOv3-derived files carry the model name and licence in every proposal.

### Reproduce

`ml/README.md` ("Reproduce the G7 scene identity study"). Without Python: `cargo test -p vg-studies --test g7_learned_replay` replays the committed files and checks recorded outcomes; the tables above are `vg-cli g7-scene-study --design identity --scenes 400 --split heldout --threads 1 [--drop-twins | --marked-twin] --frozen assets/proposals/g7_identity/<condition>/sam2_{dinov3,pecore,intensity}.json`.
