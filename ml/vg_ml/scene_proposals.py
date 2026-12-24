"""Real scene proposer for G7 scene understanding (ADR 0017 §5, backlog F29).

Reads the output of `vg-cli g7-scene-export` (survey frames, one teach image per target and a
truth-free `scenes.json`, schema `vg-survey-scenes/1`) and writes one frozen
`vg-scene-proposals/1` file per method, which the Rust understand stage replays
(`ProposalSource::Frozen`) without Python.

Two stages, both offline:

1. **Instances** — SAM 2.1 Hiera tiny (Apache-2.0) as an automatic mask generator: a grid of
   single-point prompts over the frame, the largest confident mask per point, non-maximum
   suppression on mask overlap. On the survey frames this yields one mask per carrier plate
   (the part and the plate it rests on).
2. **Identity** — one-shot matching of every instance against the **teach image** of the
   target (`scenes.json: references`; the operator's one-time input, the same image the
   classical appearance check is taught from). The teach instance is the SAM 2.1 mask that
   contains the teach image's centre (the operator put the part at the station). Methods:

   - `sam2_dinov3`: DINOv3 ViT-S/16 mean patch feature of the masked, square crop;
   - `sam2_pecore`: PE-Core-S/16 image embedding of the same crop;
   - `sam2_intensity`: the control — mean, spread and gradient of the masked intensities,
     no learned feature.

   The instance most similar to the teach image is labelled with the target label, as is any
   other within `margin` of it (0.05, chosen on the dev split; and above `floor`); the rest
   are labelled `other` and are skipped by the understand stage. Confidence is the
   similarity, so the understand stage tries the most similar instance first. A proposal is
   the instance's box (`--polygons` adds a coarse outline; boxes did better on dev).

The proposer never sees a pose, a layout, a seed or a render setting: `scenes.json` is
checked for the forbidden keys of ADR 0010 before anything runs. Everything model-free in this
module (index checks, polygon simplification, mask NMS, labelling, file writing and
validation, the intensity descriptor) is covered by `ml/tests/test_scene_proposals.py`
without torch.

    vg-cli g7-scene-export --out runs/g7/twin --scenes 400 --study g7_twin
    HF_HUB_OFFLINE=1 uv run --project ml --extra learned vg-ml-export-g7 \\
        --scenes runs/g7/twin --out runs/g7/twin_proposals --split heldout --target-only
    vg-cli g7-scene-study --design identity --scenes 400 --split heldout \\
        --frozen runs/g7/twin_proposals/sam2_dinov3.json

The study, its pre-registered gate and the result: `docs/research/g7-scene-identity-study.md`.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import time
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from .learned import ModelCard
from .masks import connected_components, simplify_closed_rdp, trace_outer_boundary
from .study import FORBIDDEN_SCENE_KEYS, image_block_means

SURVEY_SCHEMA = "vg-survey-scenes/1"
PROPOSALS_SCHEMA = "vg-scene-proposals/1"
MANIFEST_SCHEMA = "vg-scene-proposal-manifest/1"
FINGERPRINT_LEN = 48
#: Label given to instances that are not the taught target (skipped by the understand stage).
OTHER_LABEL = "other"


# ------------------------------------------------------------------------------------------
# Index and files (model-free)


def load_survey_index(scenes_dir: Path) -> dict[str, Any]:
    """Load `scenes.json` and refuse it if any scene or reference carries a truth-like key."""
    index = json.loads((Path(scenes_dir) / "scenes.json").read_text(encoding="utf-8"))
    if index.get("schema") != SURVEY_SCHEMA:
        raise ValueError(f"unexpected survey-scene schema: {index.get('schema')!r}")
    for rec in [*index.get("scenes", []), *index.get("references", [])]:
        leaked = FORBIDDEN_SCENE_KEYS & set(rec)
        if leaked:
            raise ValueError(f"record {rec.get('id', rec.get('target'))} carries ground-truth keys: {sorted(leaked)}")
    leaked = FORBIDDEN_SCENE_KEYS & set(index)
    if leaked:
        raise ValueError(f"index carries ground-truth keys: {sorted(leaked)}")
    if not index.get("references"):
        raise ValueError("scenes.json has no teach image (`references`); re-export with a current vg-cli")
    return index


def load_gray(path: Path) -> np.ndarray:
    return np.asarray(Image.open(path).convert("L"), dtype=np.uint8)


def check_fingerprint(gray: np.ndarray, block_means: list[float], tol: float = 0.011) -> None:
    fp = image_block_means(gray)
    if len(fp) != len(block_means) or max(abs(a - b) for a, b in zip(fp, block_means)) > tol:
        raise ValueError("image does not match the fingerprint in scenes.json")


def simplify_polygon(poly: list[list[float]], max_vertices: int = 12, eps_px: float = 1.5) -> list[list[float]]:
    """RDP-simplify a closed polygon until it has at most `max_vertices` vertices; round to
    0.5 px (the files stay small; the search only needs the region)."""
    pts = [(float(p[0]), float(p[1])) for p in poly]
    eps = eps_px
    while len(pts) > max_vertices:
        pts = simplify_closed_rdp(pts, eps)
        eps *= 1.5
    return [[round(u * 2.0) / 2.0, round(v * 2.0) / 2.0] for u, v in pts]


def mask_box(mask: np.ndarray) -> list[float]:
    ys, xs = np.nonzero(mask)
    return [float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())]


#: Instance regions are separated and outlined on a grid this many times coarser than the
#: image (the pure-NumPy component search is slow at full resolution); a proposal is a search
#: region, so a few pixels of outline error do not matter.
REGION_DOWNSAMPLE = 4


def instance_region(
    mask: np.ndarray, min_area_px: int = 400, factor: int = REGION_DOWNSAMPLE
) -> tuple[np.ndarray, list[list[float]] | None] | None:
    """The largest connected part of an instance mask and its outline polygon.

    The mask is reduced by `factor` (a cell is set when at least half of it is), its largest
    8-connected component is found and traced there, and the full-resolution region is the
    mask restricted to that component (grown by one cell). Returns `None` when the region is
    smaller than `min_area_px`.
    """
    h, w = mask.shape
    hh, ww = h // factor, w // factor
    cells = mask[: hh * factor, : ww * factor].reshape(hh, factor, ww, factor).mean(axis=(1, 3)) >= 0.5
    comps = connected_components(cells)
    if not comps:
        return None
    comp = comps[0]
    grown = comp.copy()
    grown[1:, :] |= comp[:-1, :]
    grown[:-1, :] |= comp[1:, :]
    grown[:, 1:] |= comp[:, :-1]
    grown[:, :-1] |= comp[:, 1:]
    up = np.zeros_like(mask)
    up[: hh * factor, : ww * factor] = np.repeat(np.repeat(grown, factor, axis=0), factor, axis=1)
    region = mask & up
    if int(region.sum()) < min_area_px:
        return None
    polygon = None
    boundary = trace_outer_boundary(comp)
    if len(boundary) >= 4:
        off = 0.5 * (factor - 1)
        pts = simplify_closed_rdp([(float(x), float(y)) for x, y in boundary], 0.75)
        if len(pts) >= 3:
            polygon = [[x * factor + off, y * factor + off] for x, y in pts]
    return region, polygon


def make_proposal(
    region: np.ndarray,
    polygon: list[list[float]] | None,
    label: str,
    confidence: float,
    provenance: dict[str, str],
    wall_ms: float,
    with_polygon: bool,
) -> dict[str, Any]:
    """One `ObjectProposal` (Rust `vg_core::ObjectProposal`) for an instance region."""
    p: dict[str, Any] = {"box_px": mask_box(region)}
    if with_polygon and polygon is not None and len(polygon) >= 3:
        p["polygon_px"] = simplify_polygon(polygon)
    p["label"] = label
    p["confidence"] = round(float(min(max(confidence, 0.0), 1.0)), 4)
    p.update(provenance)
    p["wall_ms"] = round(float(wall_ms), 1)
    return p


def label_by_similarity(sims: list[float], target: str, margin: float, floor: float) -> list[str]:
    """The most similar instance and any within `margin` of it (and at least `floor`) get the
    target label; every other instance gets [`OTHER_LABEL`]."""
    if not sims:
        return []
    best = max(sims)
    return [target if (s >= best - margin and s >= floor) else OTHER_LABEL for s in sims]


def nms_masks(areas: np.ndarray, masks: np.ndarray, overlap: float = 0.6) -> list[int]:
    """Greedy non-maximum suppression, largest mask first: a mask is dropped when its overlap
    with a kept mask exceeds `overlap` of the smaller of the two."""
    order = np.argsort(-areas, kind="stable")
    kept: list[int] = []
    for i in order:
        if all((masks[i] & masks[k]).sum() <= overlap * min(areas[i], areas[k]) for k in kept):
            kept.append(int(i))
    return kept


def proposal_file(provenance: dict[str, str], entries: list[dict[str, Any]]) -> dict[str, Any]:
    return {
        "schema": PROPOSALS_SCHEMA,
        "provider": provenance["provider"],
        "model_version": provenance["model_version"],
        "license": provenance["license"],
        "fidelity": "synthetic_image",
        "scenes": entries,
    }


def validate_proposal_file(d: dict[str, Any]) -> None:
    """The checks `SceneProposalFile::check` applies in Rust, plus field types."""
    if d.get("schema") != PROPOSALS_SCHEMA:
        raise ValueError(f"unexpected schema {d.get('schema')!r}")
    for key in ("provider", "model_version", "license", "fidelity"):
        if not isinstance(d.get(key), str) or not d[key]:
            raise ValueError(f"missing `{key}`")
    for e in d["scenes"]:
        if len(e["block_means"]) != FINGERPRINT_LEN:
            raise ValueError(f"scene {e['scene_id']}: fingerprint has the wrong size")
        if e["status"] not in ("ok", "no_detection"):
            raise ValueError(f"scene {e['scene_id']}: bad status")
        if (e["status"] == "ok") != bool(e["proposals"]):
            raise ValueError(f"scene {e['scene_id']}: status does not match the proposals")
        for p in e["proposals"]:
            if any(p[k] != d[k] for k in ("provider", "model_version", "license")):
                raise ValueError(f"scene {e['scene_id']}: a proposal's provenance differs from the file's")
            b = p["box_px"]
            if len(b) != 4 or b[0] > b[2] or b[1] > b[3]:
                raise ValueError(f"scene {e['scene_id']}: bad box")
            if not 0.0 <= p["confidence"] <= 1.0:
                raise ValueError(f"scene {e['scene_id']}: confidence out of range")
            if "polygon_px" in p and len(p["polygon_px"]) < 3:
                raise ValueError(f"scene {e['scene_id']}: degenerate polygon")


def write_proposal_file(path: Path, d: dict[str, Any]) -> None:
    """Compact JSON, one scene entry per line."""
    validate_proposal_file(d)
    head = {k: v for k, v in d.items() if k != "scenes"}
    lines = [json.dumps(e, separators=(",", ":")) for e in d["scenes"]]
    text = json.dumps(head, separators=(",", ":"))[:-1] + ',"scenes":[\n' + ",\n".join(lines) + "\n]}\n"
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(text, encoding="utf-8")


# ------------------------------------------------------------------------------------------
# Identity descriptors that need no model


def erode(mask: np.ndarray, r: int) -> np.ndarray:
    out = mask.copy()
    for _ in range(r):
        m = out
        out = m.copy()
        out[1:, :] &= m[:-1, :]
        out[:-1, :] &= m[1:, :]
        out[:, 1:] &= m[:, :-1]
        out[:, :-1] &= m[:, 1:]
    return out


def intensity_descriptor(gray: np.ndarray, mask: np.ndarray, erode_px: int = 3) -> np.ndarray:
    """`[mean, interquartile range, mean gradient magnitude]` of the eroded masked pixels."""
    g = gray.astype(np.float64)
    inner = erode(mask, erode_px)
    inner[0, :] = inner[-1, :] = False
    inner[:, 0] = inner[:, -1] = False
    if inner.sum() < 50:
        inner = mask
    gx = np.zeros_like(g)
    gy = np.zeros_like(g)
    gx[:, 1:-1] = 0.5 * (g[:, 2:] - g[:, :-2])
    gy[1:-1, :] = 0.5 * (g[2:, :] - g[:-2, :])
    v = g[inner]
    q25, q75 = np.percentile(v, [25, 75])
    return np.array([v.mean(), q75 - q25, np.hypot(gx, gy)[inner].mean()])


def intensity_similarity(a: np.ndarray, b: np.ndarray, floor_dn: float = 4.0) -> float:
    """`exp(−max |ln ratio|)` over the three statistics: 1 for identical, → 0 as they differ."""
    r = np.abs(np.log((np.asarray(a) + floor_dn) / (np.asarray(b) + floor_dn)))
    return float(np.exp(-r.max()))


def square_crop(gray: np.ndarray, mask: np.ndarray, pad: float = 0.08) -> tuple[np.ndarray, np.ndarray]:
    """Square crop around the mask's box (padded, edge-replicated at the frame border); pixels
    outside the mask are filled with the median intensity outside it."""
    u0, v0, u1, v1 = mask_box(mask)
    side = max(u1 - u0, v1 - v0) * (1.0 + 2.0 * pad) + 1.0
    cu, cv = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
    x0, y0 = int(round(cu - side / 2)), int(round(cv - side / 2))
    n = int(round(side))
    h, w = gray.shape
    ys = np.clip(np.arange(y0, y0 + n), 0, h - 1)
    xs = np.clip(np.arange(x0, x0 + n), 0, w - 1)
    inside = np.zeros((n, n), dtype=bool)
    yy, xx = np.arange(y0, y0 + n), np.arange(x0, x0 + n)
    valid = ((yy >= 0) & (yy < h))[:, None] & ((xx >= 0) & (xx < w))[None, :]
    crop = gray[np.ix_(ys, xs)].copy()
    m = mask[np.ix_(ys, xs)] & valid
    fill = np.median(gray[~mask]) if (~mask).any() else 0
    crop[~m] = np.uint8(fill)
    inside[m] = True
    return crop, inside


# ------------------------------------------------------------------------------------------
# Models (torch; `learned` extra)


class Sam2Instances:
    """SAM 2.1 Hiera tiny as an automatic instance proposer (point grid → masks → NMS)."""

    params = {
        "grid": [12, 9],
        "multimask": "largest of the 3 outputs with predicted IoU >= min_iou",
        "min_iou": 0.8,
        "min_area_frac": 0.006,
        "max_area_frac": 0.4,
        "nms_overlap": 0.6,
        "mask_threshold": 0.0,
    }

    def __init__(self, device: str) -> None:
        from .learned import SAM21_TINY, _load

        self.card = SAM21_TINY
        self.model = _load("Sam2Model", SAM21_TINY, device)
        self.proc = _load("Sam2Processor", SAM21_TINY)
        self.device = device

    def __call__(self, gray: np.ndarray) -> tuple[list[np.ndarray], list[float], float]:
        import torch

        from .learned import _rgb, _sync

        h, w = gray.shape
        gx, gy = self.params["grid"]
        t0 = time.perf_counter()
        pts = [[w * (i + 0.5) / gx, h * (j + 0.5) / gy] for j in range(gy) for i in range(gx)]
        inputs = self.proc(
            images=_rgb(gray),
            input_points=[[[p] for p in pts]],
            input_labels=[[[1] for _ in pts]],
            return_tensors="pt",
        ).to(self.device)
        with torch.no_grad():
            out = self.model(**inputs, multimask_output=True)
        low = out.pred_masks[0].cpu()  # [P, 3, 256, 256] logits
        iou = out.iou_scores[0].cpu().numpy()  # [P, 3]
        _sync(self.device)
        # Choose per point at low resolution, then upsample only the survivors.
        lowb = (low > self.params["mask_threshold"]).numpy()
        frac = lowb.reshape(lowb.shape[0], lowb.shape[1], -1).mean(axis=2)
        chosen = []
        for p in range(lowb.shape[0]):
            ok = [
                k
                for k in range(lowb.shape[1])
                if iou[p, k] >= self.params["min_iou"]
                and self.params["min_area_frac"] <= frac[p, k] <= self.params["max_area_frac"]
            ]
            if ok:
                k = max(ok, key=lambda k: frac[p, k])
                chosen.append((p, k))
        if not chosen:
            return [], [], (time.perf_counter() - t0) * 1000.0
        cand = np.stack([lowb[p, k] for p, k in chosen])
        areas = cand.reshape(len(chosen), -1).sum(axis=1)
        kept = nms_masks(areas, cand, self.params["nms_overlap"])
        sel = low[[chosen[i][0] for i in kept], [chosen[i][1] for i in kept]][None, :, None]
        full = self.proc.post_process_masks(sel, inputs["original_sizes"])[0]
        masks = [np.asarray(full[i, 0]) > 0 for i in range(len(kept))]
        scores = [float(iou[chosen[i][0], chosen[i][1]]) for i in kept]
        return masks, scores, (time.perf_counter() - t0) * 1000.0


class DinoEmbedder:
    """DINOv3 ViT-S/16: mean of the L2-normalised patch tokens over the masked crop (224 px)."""

    key = "dinov3"
    params = {"input_px": 224, "pool": "mean of L2-normalised patch tokens with >= 50 % mask cover, then L2"}

    def __init__(self, device: str) -> None:
        from .learned import DINOV3_VITS16, _load

        self.card = DINOV3_VITS16
        self.model = _load("AutoModel", DINOV3_VITS16, device)
        self.device = device
        self.patch = int(self.model.config.patch_size)
        self.n_prefix = 1 + int(self.model.config.num_register_tokens)

    def __call__(self, crop: np.ndarray, inside: np.ndarray) -> np.ndarray:
        import torch

        n = self.params["input_px"]
        a = np.asarray(Image.fromarray(crop).resize((n, n), Image.BICUBIC), dtype=np.float32) / 255.0
        a = (np.stack([a, a, a], -1) - np.array([0.485, 0.456, 0.406], np.float32)) / np.array(
            [0.229, 0.224, 0.225], np.float32
        )
        x = torch.from_numpy(a).permute(2, 0, 1)[None].to(self.device)
        with torch.no_grad():
            tok = self.model(pixel_values=x).last_hidden_state[0, self.n_prefix :]
        g = n // self.patch
        f = torch.nn.functional.normalize(tok, dim=-1).reshape(g, g, -1).cpu().numpy()
        cover = np.asarray(Image.fromarray(inside.astype(np.uint8) * 255).resize((g, g), Image.BOX)) / 255.0
        sel = f[cover >= 0.5] if (cover >= 0.5).sum() >= 4 else f.reshape(-1, f.shape[-1])
        v = sel.mean(axis=0)
        return v / max(np.linalg.norm(v), 1e-12)


PE_CORE_S16 = ModelCard(
    repo_id="timm/vit_pe_core_small_patch16_384.fb",
    revision="255fa76e26fdf8daa47e0d607da46b7051879045",
    license="Apache-2.0",
    license_url="https://huggingface.co/timm/vit_pe_core_small_patch16_384.fb",
    restrictions="Model card metadata: `license: apache-2.0`; Meta Perception Encoder PE-Core-S/16.",
    gated=False,
    weights_file="model.safetensors",
)


class PeCoreEmbedder:
    """PE-Core-S/16 (timm): the image embedding of the masked crop (384 px)."""

    key = "pecore"
    params = {"input_px": 384, "pool": "model head (attention pooling + projection), L2"}

    def __init__(self, device: str) -> None:
        import timm
        import torch

        self.card = PE_CORE_S16
        self.model = timm.create_model(
            f"hf-hub:{PE_CORE_S16.repo_id}@{PE_CORE_S16.revision}", pretrained=True
        ).to(
            device=device, dtype=torch.float32
        ).eval()
        self.device = device

    def __call__(self, crop: np.ndarray, inside: np.ndarray) -> np.ndarray:
        import torch

        n = self.params["input_px"]
        a = np.asarray(Image.fromarray(crop).resize((n, n), Image.BICUBIC), dtype=np.float32) / 255.0
        a = (np.stack([a, a, a], -1) - 0.5) / 0.5
        x = torch.from_numpy(a.astype(np.float32)).permute(2, 0, 1)[None].to(self.device)
        with torch.no_grad():
            v = self.model(x)[0].cpu().numpy().astype(np.float64)
        return v / max(np.linalg.norm(v), 1e-12)


def _rotations(crop: np.ndarray, inside: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
    return [(np.ascontiguousarray(np.rot90(crop, k)), np.ascontiguousarray(np.rot90(inside, k))) for k in range(4)]


IDENTITIES = ("dinov3", "pecore", "intensity")


def method_key(identity: str) -> str:
    return f"sam2_{identity}"


def _provenance(identity: str, sam_card, emb_card) -> dict[str, str]:
    cards = [sam_card] + ([emb_card] if emb_card is not None else [])
    provider = {
        "dinov3": "sam2.1_hiera_tiny_grid+dinov3_vits16_teach_match",
        "pecore": "sam2.1_hiera_tiny_grid+pe_core_s16_teach_match",
        "intensity": "sam2.1_hiera_tiny_grid+intensity_teach_match",
    }[identity]
    return {
        "provider": provider,
        "model_version": " + ".join(c.version for c in cards),
        "license": " + ".join(c.license for c in cards),
    }


def file_sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def export_g7(
    scenes_dir: Path,
    out_dir: Path,
    identities: list[str],
    split: str = "all",
    device: str = "cpu",
    margin: float = 0.0,
    floor: float = 0.0,
    tag: str = "",
    polygons: bool = False,
    target_only: bool = False,
) -> dict[str, Any]:
    """Run the proposer on the selected scenes and write `<out>/sam2_<identity><tag>.json` and
    `<out>/manifest<tag>.json`."""
    from .learned import library_versions, seed_everything, weights_sha256

    seed_everything(0)
    index = load_survey_index(scenes_dir)
    scenes = [s for s in index["scenes"] if split == "all" or s["split"] == split]
    seg = Sam2Instances(device)
    embedders: dict[str, Any] = {}
    if "dinov3" in identities:
        embedders["dinov3"] = DinoEmbedder(device)
    if "pecore" in identities:
        embedders["pecore"] = PeCoreEmbedder(device)

    # Teach: the SAM 2.1 instance containing the teach image's centre (else the largest).
    taught: dict[str, dict[str, Any]] = {}
    for ref in index["references"]:
        gray = load_gray(Path(scenes_dir) / ref["image"])
        masks, _, _ = seg(gray)
        if not masks:
            raise ValueError(f"teach image {ref['image']}: no instance")
        h, w = gray.shape
        centre = [m for m in masks if m[h // 2, w // 2]]
        inst = instance_region(max(centre or masks, key=lambda m: int(m.sum())))
        if inst is None:
            raise ValueError(f"teach image {ref['image']}: instance too small")
        region = inst[0]
        crop, inside = square_crop(gray, region)
        taught[ref["target"]] = {
            "image": ref["image"],
            "image_sha256": file_sha256(Path(scenes_dir) / ref["image"]),
            "intensity": intensity_descriptor(gray, region),
            **{k: [e(c, i) for c, i in _rotations(crop, inside)] for k, e in embedders.items()},
        }

    entries: dict[str, list[dict[str, Any]]] = {i: [] for i in identities}
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    log = []
    for scene in scenes:
        png = Path(scenes_dir) / scene["image"]
        gray = load_gray(png)
        check_fingerprint(gray, scene["block_means"])
        teach = taught[scene["target"]]
        t_seg = time.perf_counter()
        masks, _, _ = seg(gray)
        insts = [r for r in (instance_region(m) for m in masks) if r is not None]
        regions = [r for r, _ in insts]
        outlines = [p for _, p in insts]
        # Segmentation, region extraction and outlines: the shared part of every method.
        seg_ms = (time.perf_counter() - t_seg) * 1000.0
        t_crop = time.perf_counter()
        crops = [square_crop(gray, r) for r in regions]
        crop_ms = (time.perf_counter() - t_crop) * 1000.0
        for ident in identities:
            t0 = time.perf_counter()
            if ident == "intensity":
                sims = [intensity_similarity(intensity_descriptor(gray, r), teach["intensity"]) for r in regions]
            else:
                e = embedders[ident]
                sims = [max(float(np.dot(e(c, i), t)) for t in teach[ident]) for c, i in crops]
            if device == "mps":
                import torch

                torch.mps.synchronize()
            wall_ms = seg_ms + (time.perf_counter() - t0) * 1000.0
            if ident != "intensity":
                wall_ms += crop_ms
            labels = label_by_similarity(sims, scene["target"], margin, floor)
            prov = _provenance(ident, seg.card, embedders[ident].card if ident in embedders else None)
            proposals = [
                make_proposal(r, poly, lab, s, prov, wall_ms, with_polygon=polygons and lab != OTHER_LABEL)
                for r, poly, lab, s in zip(regions, outlines, labels, sims)
                if not (target_only and lab == OTHER_LABEL)
            ]
            entries[ident].append(
                {
                    "scene_id": scene["id"],
                    "width": scene["width"],
                    "height": scene["height"],
                    "block_means": scene["block_means"],
                    "status": "ok" if proposals else "no_detection",
                    "wall_ms": round(wall_ms, 1),
                    "proposals": proposals,
                }
            )
            log.append(
                {
                    "scene_id": scene["id"],
                    "split": scene["split"],
                    "method": method_key(ident),
                    "image_sha256": file_sha256(png),
                    "instances": len(regions),
                    "similarities": [round(s, 4) for s in sims],
                    "wall_ms": round(wall_ms, 1),
                }
            )
            print(
                f"{method_key(ident):16s} {scene['id']:24s} n={len(regions)} "
                f"sims={[round(s, 3) for s in sims]} {wall_ms:.0f} ms",
                flush=True,
            )

    out_dir = Path(out_dir)
    methods = {}
    for ident in identities:
        prov = _provenance(ident, seg.card, embedders[ident].card if ident in embedders else None)
        write_proposal_file(out_dir / f"{method_key(ident)}{tag}.json", proposal_file(prov, entries[ident]))
        cards = [seg.card] + ([embedders[ident].card] if ident in embedders else [])
        methods[method_key(ident)] = {
            **prov,
            "models": [
                {
                    "repo_id": c.repo_id,
                    "revision": c.revision,
                    "license": c.license,
                    "license_url": c.license_url,
                    "restrictions": c.restrictions,
                    "gated": c.gated,
                    "weights_file": c.weights_file,
                    "weights_sha256": weights_sha256(c),
                }
                for c in cards
            ],
            "params": {
                "segmenter": Sam2Instances.params,
                "identity": embedders[ident].params if ident in embedders else {"descriptor": "mean, IQR, mean gradient of the eroded mask (3 px)", "similarity": "exp(-max |ln ratio|), floor 4 DN"},
                "labelling": {
                    "margin": margin,
                    "floor": floor,
                    "other_label": OTHER_LABEL,
                    "polygons": polygons,
                    "target_only": target_only,
                },
                "teach": "SAM 2.1 instance containing the teach image centre; 4 quarter-turn rotations, best match",
            },
        }
    manifest = {
        "schema": MANIFEST_SCHEMA,
        "study": index["study"],
        "fidelity": index.get("fidelity", "synthetic_image"),
        "note": (
            "Frozen scene proposals produced offline by real pretrained models on tier B survey "
            "frames. The models saw only the PNG frames and one teach image per target "
            "(`references`). Regenerate the frames with `vg-cli g7-scene-export`."
        ),
        "split": split,
        "device": device,
        "dtype": "float32",
        "seed": 0,
        "libraries": library_versions(),
        "exported_utc": stamp,
        "references": [{"target": t, "image": v["image"], "image_sha256": v["image_sha256"]} for t, v in taught.items()],
        "methods": methods,
        "entries": log,
    }
    (out_dir / f"manifest{tag}.json").write_text(json.dumps(manifest, indent=1) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenes", required=True, type=Path, help="directory written by `vg-cli g7-scene-export`")
    parser.add_argument("--out", required=True, type=Path, help="output directory for the proposal files")
    parser.add_argument("--identities", default=",".join(IDENTITIES), help=f"comma list of: {', '.join(IDENTITIES)}")
    parser.add_argument("--split", default="all", choices=["dev", "heldout", "all"])
    parser.add_argument("--device", default="cpu", choices=["cpu", "mps", "cuda"])
    parser.add_argument("--margin", type=float, default=0.05, help="similarity margin to the best instance for the target label (0.05: chosen on dev)")
    parser.add_argument("--floor", type=float, default=0.0, help="least similarity for the target label")
    parser.add_argument("--tag", default="", help="suffix of the output file names")
    parser.add_argument(
        "--polygons",
        action="store_true",
        help="also write instance outlines (off: the understand stage shrinks a polygon about its "
        "vertex mean, which is biased for unevenly simplified outlines; boxes were better on dev)",
    )
    parser.add_argument(
        "--target-only",
        action="store_true",
        help="omit instances labelled `other` (the manifest still lists every similarity)",
    )
    args = parser.parse_args()
    export_g7(
        args.scenes,
        args.out,
        [i for i in args.identities.split(",") if i],
        args.split,
        args.device,
        args.margin,
        args.floor,
        args.tag,
        args.polygons,
        args.target_only,
    )


if __name__ == "__main__":
    main()
