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

(pending)
