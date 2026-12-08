# ADR 0010: Offline Learned-Prior Protocol and Provenance Manifest

- **Status**: Accepted
- **Date**: 2026-12-06
- **Relates to**: [ADR 0002](0002-closed-loop-simulation-and-truth-isolation.md) (truth isolation), [ADR 0008](0008-fidelity-vocabulary.md) (evidence tiers; rule 4: a tier says nothing about learned models), roadmap track 3.

## Context

Until this ADR no learned model had run in the repository. "Hybrid" results used a prior derived from ground truth and perturbed (`truth_perturbed_sim`), and the Python sidecar had only a NumPy threshold backend. The owner decided that real models run **offline**, as a research track that has to show value over classical vision.

Three things must hold at once:

1. the Rust runtime and CI stay pure Rust, model-free and deterministic;
2. a number attributed to a model was produced by that model, at a stated weights revision and licence;
3. no ground truth reaches a model or `vg-perception`.

## Decision

### Division of labour

**Learned models propose; classical subpixel refinement measures.** A model outputs a coarse pixel polygon (`PriorProposal`). `vg_perception::extract_contour_from_prior` locks it onto image gradients and lifts it to the table plane. A model earns a place in a pipeline only where it lowers the failure rate without degrading metric accuracy against the strongest classical method that receives the same operator input.

### Data flow

```text
vg-cli learned-scenes ──> runs/learned/<study>/            (not committed; regenerated from seeds)
                            scenes/*.png  reference/*.png   tier B images
                            scenes.json                     truth-free index
                                   │
                                   ▼
ml/: vg-ml-export-study  (torch + transformers, `learned` extra, offline)
                                   │
                                   ▼
assets/priors/learned/<study>/     (committed, small)
    manifest.json                  provenance + one entry per (scene, method)
    <method>/<scene_id>.json       PriorProposal, existing schema
    results.json, gate_heldout.json   written by vg-cli learned-eval
                                   │
                                   ▼
vg-eval::learned_study::run_l1_study  ── JsonFilePriorProvider ──> refinement ──> truth-side scoring
(cargo test, CI: no Python, no model)
```

### What a model may see

Only what `scenes.json` and the PNG files contain:

| Field | Meaning | Why it is not truth |
|---|---|---|
| `image` | the rendered PNG | it is the sensor output |
| `text_prompt` | a fixed phrase per part type | chosen once on the development split; the same for every scene with that part |
| `operator_click_px` | one pixel inside the part | a **simulated operator input**: the harness draws it uniformly from pixels at least 6 mm inside the true part and rounds to an integer pixel. It encodes "a person pointed at the part", which is exactly what a click prompt is. It carries no boundary, pose or scale. Methods that use it are labelled `click` and are compared only against the classical method that gets the same click. |
| `references[*].image` | one teach image per part type: the part alone | rendered at a fixed pose that is not in the scene set; its foreground mask is computed in the sidecar by an Otsu threshold of the teach image |
| `target` | which taught part the operator wants | selects the teach image / phrase; an operator knows which part they are looking for |
| `split`, `family`, `block_means`, `width`, `height` | bookkeeping and the image fingerprint | — |

`scenes.json` contains no pose, shape parameter, boundary, seed or render setting. The sidecar refuses an index whose scene records carry any of the keys `pose`, `table_pose_obj`, `scene`, `shape`, `boundary`, `truth`, `distractors`, `render`, `seed` (`vg_ml.study.FORBIDDEN_SCENE_KEYS`), and a Rust test pins the exact key set of a scene record.

Ground truth is used in exactly two places, both in `vg-eval`: generating the scenes (including the simulated click) and scoring the result.

### Provenance

A prior file keeps the existing `PriorProposal` schema, so `JsonFilePriorProvider` reads it unchanged:

- `provider` — the method, e.g. `sam3_text`;
- `model_version` — `<hugging-face repo id>@<40-hex commit of the weights repo>`, joined with ` + ` for a composite;
- `license` — the licence name as the model card states it;
- `wall_ms` — measured inference time of that call (processor, forward pass, post-processing; model loading excluded).

`manifest.json` (schema `vg-learned-prior-manifest/1`) adds, per method: repository id, revision, licence name, licence URL, use restrictions, whether the repository is gated, the weights file name and its SHA-256, device, dtype, seed, method parameters, library versions and platform; and per (scene, method) entry: status (`ok` / `no_detection`), prior file, image file SHA-256, the block-mean fingerprint of the image, the prompt actually given, runtime, score, the selected point if the method produces one, and the export time.

A method that finds nothing writes **no** prior file and a `no_detection` entry; that scene counts as a failure. A backend that cannot run (extra not installed, gated repository without access) raises `BackendUnavailable`; nothing falls back to another backend, so a file can never carry the name of a model that did not produce it.

The Rust replay checks, for every entry, that the fingerprint in the manifest matches the image it has just rendered from the seed (tolerance 0.05 DN on 8 × 6 block means) and that the file's `provider` matches the manifest. A prior made from a different image cannot be replayed silently.

### Determinism

- Models run in eval mode with fixed seeds; no sampling is involved. Frozen files are exported on **CPU** in float32. On the export machine a full re-run on Apple MPS gave identical polygons for all 245 results (scores differ by at most 1.2 × 10⁻⁵; `docs/dev/status.md`); that is not guaranteed on other hardware or library versions, so CPU remains the reference configuration and the manifest records device and library versions.
- Committed files are frozen: CI never regenerates them. The model-free pytest suite validates them against the schema and manifest; `crates/vg-studies/tests/l1_learned_priors.rs` replays them and compares with the committed `results.json` and `gate_heldout.json`.
- Tier B rendering uses the platform `sin`/`cos`, so a pixel can differ by one grey level between platforms. The replay test therefore compares outcome classes and counts exactly and RMS values within 0.02 mm.

### Evaluation discipline

- Scenes are split into a **development** set (prompts, thresholds and the classical baselines are chosen on it) and a **held-out** set. The gate is written down before the held-out priors are exported and evaluated. The split is a property of the scene (`scenes.json: split`).
- A learned method is compared with the strongest classical method that receives the same kind of operator input, not with the weakest existing baseline.
- Every results row states the tier, the prior source (classical / simulated / named model with revision and licence), the operator input, and failures with numerator and denominator. A simulated prior is reported for reference only and never as a model result.

### Dependencies and credentials

- `torch`, `torchvision` and `transformers` live in the optional `learned` extra of `ml/pyproject.toml`. The default install and CI do not pull them.
- Gated repositories are accessed only through the Hugging Face libraries' own environment lookup (`HF_TOKEN`). The token is never written to a file, log or manifest; a pytest check scans the committed assets for token-like strings.
- No weights and no images are committed.

## Consequences

- The Rust workspace gains no dependency. `vg-perception` gains two classical providers used as baselines (`ShapeSelectOtsuProvider`, illumination flattening); `vg-eval` gains `learned_study`.
- A learned result is reproducible by anyone in two steps: without models (`cargo test`, `vg-cli learned-eval --priors …`) from the frozen files, and with models (`vg-ml-export-study`) given access to the gated repositories.
- The frozen files are only as trustworthy as the export run that wrote them; the manifest records what a reviewer needs to repeat it (revision, weights hash, library versions, device, prompts).
- Model licences become a tracked property. SAM 3 and DINOv3 are under Meta's custom licences with use restrictions; SAM 2.1 is Apache-2.0. Shipping a product needs a licence review that this ADR does not perform.
- The protocol covers single images. Closed-loop use of a model (tracking, re-acquisition) needs either a frozen prior per frame of a fixed image sequence or an online bridge; the latter is out of scope here.
