# `vg-ml-sidecar`

Optional Python (`uv`-managed) sidecar of `vision-guidance`. It is the only place where a learned model runs. It runs **offline**: real models read rendered images and write frozen prior files with true provenance; the pure-Rust runtime replays those files. Protocol: [ADR 0010](../docs/dev/adr/0010-offline-learned-prior-protocol.md). Research track, results and survey: [`docs/research/learned-vision-track.md`](../docs/research/learned-vision-track.md), [`docs/ROADMAP.md`](../docs/ROADMAP.md) track 3, [`docs/dev/status.md`](../docs/dev/status.md).

Learned models **propose** a coarse region; classical subpixel refinement in Rust **measures**. Nothing here is on the runtime path, and CI never loads a model.

## What is implemented

| Method key | Model (Hugging Face repo @ revision) | Licence as stated on the card | Operator input | Output |
|---|---|---|---|---|
| `sam3_text` | `facebook/sam3` @ `3c879f39826c281e95690f02c7821c4de09afae7` (`Sam3Model`) | SAM License (custom, gated) | text phrase | highest-scoring instance mask → polygon |
| `sam3_click` | `facebook/sam3` @ same (`Sam3TrackerModel`) | SAM License (custom, gated) | one click | mask → polygon |
| `sam2_click` | `facebook/sam2.1-hiera-tiny` @ `de431c4043854a71d8101e17995dfe596bf101a5` (`Sam2Model`) | `apache-2.0` | one click | mask → polygon |
| `dinov3_ref` | `facebook/dinov3-vits16-pretrain-lvd1689m` @ `114c1379950215c8b35dfcd4e90a5c251dde0d32` | DINOv3 License (custom, gated) | one teach image of the part | selected point + coarse region polygon |
| `dinov3_ref_sam2` | the DINOv3 and SAM 2.1 models above | DINOv3 License + `apache-2.0` | one teach image of the part | DINOv3 selects the point, SAM 2.1 segments at it |
| `numpy` (protocol backend) | none — NumPy threshold baseline | MIT OR Apache-2.0 | optional click | ray-cast polygon |

Revisions are pinned in `vg_ml/learned.py`; `from_pretrained` is always called with `revision=`. Licence names, licence URLs and use restrictions are recorded there and copied into every manifest. SAM 3 and DINOv3 are under Meta's custom licences (both prohibit, among other things, military and nuclear end uses and ITAR-controlled activities); read the licence before using them outside research.

Each method sees the grayscale image and its prompt, nothing else. See ADR 0010 for exactly what `scenes.json` contains and how the simulated operator click is produced.

## Install

```bash
# Default: protocol, NumPy baseline, HTTP server, model-free tests (no torch)
uv sync --project ml

# Real models (torch, torchvision, transformers; about 0.8 GB of packages)
uv sync --project ml --extra learned
```

Model access: `facebook/sam3` and `facebook/dinov3-*` are gated repositories; request access on their Hugging Face pages and export `HF_TOKEN` in your shell. The token is read by the Hugging Face libraries from the environment and is never written anywhere by this package. `facebook/sam2.1-hiera-tiny` is public. Weights are downloaded to the Hugging Face cache on first use (`model.safetensors`: SAM 3 about 3.3 GB, SAM 2.1 tiny about 0.15 GB, DINOv3 ViT-S/16 about 0.08 GB). If a repository is not accessible the method raises `BackendUnavailable`; nothing falls back to another model.

## Reproduce the L1 study

Run from the repository root.

```bash
# 1. Render the scenes (tier B PNG files + truth-free scenes.json; not committed)
cargo run --release -p vg-cli -- learned-scenes --out runs/learned/l1_clutter

# 2. Run the real models offline and write the frozen priors + manifest (needs the `learned` extra and model access)
uv run --project ml --extra learned vg-ml-export-study \
    --scenes runs/learned/l1_clutter --out assets/priors/learned/l1_clutter \
    --methods sam3_text,sam3_click,sam2_click,dinov3_ref,dinov3_ref_sam2 --split all --device cpu

# 3. Evaluate without Python or models: classical baselines, simulated prior, frozen learned priors
cargo run --release -p vg-cli -- learned-eval --priors assets/priors/learned/l1_clutter --split heldout
cargo run --release -p vg-cli -- learned-eval --priors assets/priors/learned/l1_clutter --split all \
    --json assets/priors/learned/l1_clutter/results.json
cargo run --release -p vg-cli -- learned-eval --priors assets/priors/learned/l1_clutter --split heldout \
    --gate-json assets/priors/learned/l1_clutter/gate_heldout.json

# 4. The same replay as a test (what CI runs)
cargo test -p vg-studies --test l1_learned_priors
```

Step 2 on CPU is the configuration the committed files were made with. `--device mps` is about twice as fast on Apple silicon; on the machine used, it reproduced all 245 results with identical polygons (scores differ by at most 1.2e-5; see `docs/dev/results/learned.md`). That is a measurement on one machine and one library set, not a guarantee. Re-running step 2 rewrites `wall_ms` and `exported_utc`, so the files are not byte-identical between runs even when the polygons are.

## Reproduce the G7 scene identity study

`vg-ml-export-g7` (`vg_ml/scene_proposals.py`) is the real scene proposer of roadmap `U1`: SAM 2.1 Hiera tiny instances on the survey frame, then one-shot identity against the exported teach image with DINOv3 ViT-S/16, PE-Core-S/16 (`timm/vit_pe_core_small_patch16_384.fb`, Apache-2.0, public) or the intensity control. Study, gate and result: [`docs/research/g7-scene-identity-study.md`](../docs/research/g7-scene-identity-study.md).

```bash
# Per condition: twin (default), --drop-twins (notwin), --marked-twin (marked)
cargo run --release -p vg-cli -- g7-scene-export --out runs/g7_identity/twin --scenes 400 --study g7_twin
HF_HUB_OFFLINE=1 uv run --project ml --extra learned vg-ml-export-g7 \
    --scenes runs/g7_identity/twin --out assets/proposals/g7_identity/twin \
    --split heldout --target-only --device cpu
cargo run --release -p vg-cli -- g7-scene-study --design identity --scenes 400 --split heldout \
    --frozen assets/proposals/g7_identity/twin/sam2_dinov3.json \
    --frozen assets/proposals/g7_identity/twin/sam2_pecore.json \
    --frozen assets/proposals/g7_identity/twin/sam2_intensity.json
```

The showcase file `assets/proposals/g7_clutter_learned.json` is the same exporter (`--identities dinov3`, all instances kept) on the survey frame of `g7_clutter_learned` (`g7-scene-export g7_clutter_learned --scenes 1 --base-seed 776 --study g7_clutter_learned`).

## Tests

```bash
# Model-free: protocol, backend resolution, mask-to-polygon, and validation of the frozen
# prior files against the schema and their manifest. No torch needed. This is what CI runs.
uv run --project ml --with pytest --with httpx pytest ml/tests
```

## Single-image use and HTTP server

```bash
# One frozen prior from one image
uv run --project ml vg-ml-export path/to/frame.png --out prior.json --backend numpy
uv run --project ml --extra learned vg-ml-export path/to/frame.png --out prior.json \
    --backend sam2 --click 320 240
uv run --project ml --extra learned vg-ml-export path/to/frame.png --out prior.json \
    --backend sam3 --label "curved part"

# HTTP sidecar on 127.0.0.1:8765 (VG_ML_HOST / VG_ML_PORT / VG_ML_BACKEND=numpy|sam2|sam3)
uv run --project ml vg-ml-server
```

`POST /propose` is called by `vg-server` (`ml_bridge`, `--ml-url`) for interactive Vision Lab use. No Rust scenario or test uses it; the supported path for learned models in studies is the frozen file. Backend `dino` is reserved and answers 501: the DINOv3 method needs a teach image, which the single-image protocol does not carry.

## What is still not here

- The frozen priors under `assets/priors/e2_textured_prior.json` and `e6_variant_prior.json` are **not** model output. They are the truth-perturbed simulation written by `vg-cli e2-hybrid --write-assets` (`provider = "truth_perturbed_sim"`).
- No training, fine-tuning or distillation code. No video / tracking use of SAM. No ONNX export.
- All images processed so far are renders (tier B, and tier C for L3 and L4), which are far from the natural images these models were trained on.
