"""Real learned-model methods for the offline learned-prior protocol (ADR 0010).

Every method here runs an actual pretrained model through Hugging Face `transformers`
and returns a coarse polygon plus what the manifest needs to state true provenance.
`torch` and `transformers` are imported lazily, so importing this module (and the
model-free test-suite) needs neither. Install them with the `learned` extra.

A method sees **only** the grayscale image and an operator-style prompt:

- `text`            — a fixed phrase per part (`scenes.json: text_prompt`);
- `click`           — one pixel inside the part (`scenes.json: operator_click_px`), which the
                      Rust harness simulates and declares as an operator input;
- `reference_image` — one teach image of the part alone (`scenes.json: references`); its
                      foreground mask is computed here with an Otsu threshold.

No pose, shape, boundary or calibration ever reaches this module.
"""

from __future__ import annotations

import hashlib
import platform
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from .masks import largest_component, mask_to_polygon, otsu_threshold


class BackendUnavailable(RuntimeError):
    """The optional `learned` extra (torch, transformers) is not installed, or a model
    could not be loaded (for example a gated repository without access)."""


@dataclass(frozen=True)
class ModelCard:
    """Identity and licence of one pretrained model, as verified on its model card."""

    repo_id: str
    #: Exact commit hash of the Hugging Face weights repository that is loaded.
    revision: str
    #: Licence name as the model card / licence file states it.
    license: str
    license_url: str
    #: Use restrictions worth knowing, quoted or paraphrased closely from the licence.
    restrictions: str
    gated: bool
    weights_file: str = "model.safetensors"

    @property
    def version(self) -> str:
        return f"{self.repo_id}@{self.revision}"


SAM3 = ModelCard(
    repo_id="facebook/sam3",
    revision="3c879f39826c281e95690f02c7821c4de09afae7",
    license="SAM License",
    license_url="https://huggingface.co/facebook/sam3/blob/main/LICENSE",
    restrictions=(
        "Model card metadata: `license: other`; LICENSE file titled 'SAM License', last "
        "updated November 19, 2025. Gated repository (access request, manual approval). "
        "Section 1.b.v prohibits use for activities subject to ITAR or end uses prohibited by "
        "Trade Controls, 'including those related to military or warfare purposes, nuclear "
        "industries or applications, espionage, or the development or use of guns or illegal "
        "weapons'. Redistribution must carry a copy of the agreement."
    ),
    gated=True,
)

SAM21_TINY = ModelCard(
    repo_id="facebook/sam2.1-hiera-tiny",
    revision="de431c4043854a71d8101e17995dfe596bf101a5",
    license="apache-2.0",
    license_url="https://huggingface.co/facebook/sam2.1-hiera-tiny",
    restrictions="Model card metadata: `license: apache-2.0`. Not gated.",
    gated=False,
)

DINOV3_VITS16 = ModelCard(
    repo_id="facebook/dinov3-vits16-pretrain-lvd1689m",
    revision="114c1379950215c8b35dfcd4e90a5c251dde0d32",
    license="DINOv3 License",
    license_url="https://ai.meta.com/resources/models-and-libraries/dinov3-license",
    restrictions=(
        "Model card metadata: `license: other`, `license_name: dinov3-license`; LICENSE.md "
        "titled 'DINOv3 License', last updated August 19, 2025. Gated repository (access "
        "request, manual approval). Section 1.b.v prohibits use for activities subject to "
        "ITAR or end uses prohibited by Trade Controls, 'including those related to military "
        "or warfare purposes, nuclear industries or applications, espionage, or the "
        "development or use of guns or illegal weapons'. Redistribution must carry a copy of "
        "the agreement."
    ),
    gated=True,
)


@dataclass
class MethodResult:
    """Outcome of one method on one image."""

    polygon: list[list[float]] | None
    score: float
    wall_ms: float
    prompt: dict[str, Any]
    selection_point_px: list[float] | None = None
    extra: dict[str, Any] = field(default_factory=dict)


def _torch():
    try:
        import torch
    except ImportError as exc:  # pragma: no cover - exercised only without the extra
        raise BackendUnavailable(
            "learned backends need the optional `learned` extra: "
            "`uv sync --project ml --extra learned`"
        ) from exc
    return torch


def _transformers():
    try:
        import transformers
    except ImportError as exc:  # pragma: no cover
        raise BackendUnavailable(
            "learned backends need the optional `learned` extra: "
            "`uv sync --project ml --extra learned`"
        ) from exc
    return transformers


def _load(cls_name: str, card: ModelCard, device: str | None = None):
    cls = getattr(_transformers(), cls_name)
    try:
        obj = cls.from_pretrained(card.repo_id, revision=card.revision)
    except Exception as exc:  # gated / offline / missing
        raise BackendUnavailable(f"could not load {card.version}: {exc}") from exc
    if device is not None:
        obj = obj.eval().to(device)
    return obj


def _sync(device: str) -> None:
    torch = _torch()
    if device == "mps":
        torch.mps.synchronize()


def _rgb(gray: np.ndarray):
    from PIL import Image

    return Image.fromarray(np.asarray(gray, dtype=np.uint8)).convert("RGB")


def seed_everything(seed: int = 0) -> None:
    """Fix every RNG a model could touch. Inference here is deterministic anyway (eval mode,
    no sampling); this guards against a library drawing random numbers."""
    torch = _torch()
    np.random.seed(seed)
    torch.manual_seed(seed)


def weights_sha256(card: ModelCard) -> str | None:
    """SHA-256 of the cached weights file (computed from the bytes on disk)."""
    try:
        from huggingface_hub import try_to_load_from_cache
    except ImportError:  # pragma: no cover
        return None
    path = try_to_load_from_cache(card.repo_id, card.weights_file, revision=card.revision)
    if not isinstance(path, str):
        return None
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 22), b""):
            h.update(chunk)
    return h.hexdigest()


def library_versions() -> dict[str, str]:
    import PIL

    torch = _torch()
    transformers = _transformers()
    import huggingface_hub

    return {
        "python": platform.python_version(),
        "platform": f"{platform.system()} {platform.machine()}",
        "torch": torch.__version__,
        "transformers": transformers.__version__,
        "huggingface_hub": huggingface_hub.__version__,
        "numpy": np.__version__,
        "pillow": PIL.__version__,
    }


class LearnedMethod:
    """Base class: a named method built from one or more pretrained models."""

    key: str = ""
    provider: str = ""
    prompt_kind: str = ""
    cards: tuple[ModelCard, ...] = ()
    params: dict[str, Any] = {}

    def __init__(self, device: str = "cpu") -> None:
        self.device = device
        self._loaded = False

    # -- provenance -------------------------------------------------------------------
    @property
    def model_version(self) -> str:
        return " + ".join(c.version for c in self.cards)

    @property
    def license(self) -> str:
        return " + ".join(c.license for c in self.cards)

    def manifest_info(self) -> dict[str, Any]:
        return {
            "provider": self.provider,
            "prompt_kind": self.prompt_kind,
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
                for c in self.cards
            ],
            "device": self.device,
            "dtype": "float32",
            "seed": 0,
            "params": self.params,
            "libraries": library_versions(),
        }

    # -- execution --------------------------------------------------------------------
    def ensure_loaded(self) -> None:
        if not self._loaded:
            seed_everything(0)
            self.load()
            self._loaded = True

    def load(self) -> None:  # pragma: no cover - model code
        raise NotImplementedError

    def teach(self, target: str, reference_gray: np.ndarray, reference_name: str) -> None:
        """Receive one teach image per target part. Ignored by non-reference methods."""

    def run(self, gray: np.ndarray, scene: dict[str, Any]) -> MethodResult:  # pragma: no cover
        raise NotImplementedError


class _PointSegmenter:
    """SAM-style single-click segmentation shared by SAM 2.1 and the SAM 3 tracker head."""

    def __init__(self, model_cls: str, processor_cls: str, card: ModelCard, device: str) -> None:
        self.model = _load(model_cls, card, device)
        self.processor = _load(processor_cls, card)
        self.device = device

    def segment(self, gray: np.ndarray, point_xy: tuple[float, float]):
        """Return `(mask, iou_score, wall_ms)` for one positive click."""
        torch = _torch()
        t0 = time.perf_counter()
        inputs = self.processor(
            images=_rgb(gray),
            input_points=[[[[float(point_xy[0]), float(point_xy[1])]]]],
            input_labels=[[[1]]],
            return_tensors="pt",
        ).to(self.device)
        with torch.no_grad():
            out = self.model(**inputs)
        masks = self.processor.post_process_masks(out.pred_masks.cpu(), inputs["original_sizes"])[0]
        scores = out.iou_scores.cpu().numpy().reshape(-1)
        _sync(self.device)
        wall_ms = (time.perf_counter() - t0) * 1000.0
        masks = np.asarray(masks).reshape(-1, gray.shape[0], gray.shape[1])
        best = int(np.argmax(scores))
        return masks[best] > 0, float(scores[best]), wall_ms


def _click_result(mask, score, wall_ms, point, prompt, rdp_eps_px):
    seed = (int(round(point[0])), int(round(point[1])))
    return MethodResult(
        polygon=mask_to_polygon(mask, seed_xy=seed, rdp_eps_px=rdp_eps_px),
        score=score,
        wall_ms=wall_ms,
        prompt=prompt,
    )


class Sam2Click(LearnedMethod):
    """SAM 2.1 (Hiera tiny), one positive click, best of the three multimask outputs."""

    key = "sam2_click"
    provider = "sam2.1_hiera_tiny_click"
    prompt_kind = "click"
    cards = (SAM21_TINY,)
    params = {"multimask": "best predicted IoU of 3", "rdp_eps_px": 0.75}

    def load(self) -> None:
        self.seg = _PointSegmenter("Sam2Model", "Sam2Processor", SAM21_TINY, self.device)

    def run(self, gray, scene):
        point = scene["operator_click_px"]
        mask, score, ms = self.seg.segment(gray, point)
        return _click_result(
            mask, score, ms, point, {"kind": "click", "point_px": list(point)}, 0.75
        )


class Sam3Click(LearnedMethod):
    """SAM 3 tracker head (promptable visual segmentation), one positive click."""

    key = "sam3_click"
    provider = "sam3_tracker_click"
    prompt_kind = "click"
    cards = (SAM3,)
    params = {"multimask": "best predicted IoU of 3", "rdp_eps_px": 0.75}

    def load(self) -> None:
        self.seg = _PointSegmenter("Sam3TrackerModel", "Sam3TrackerProcessor", SAM3, self.device)

    def run(self, gray, scene):
        point = scene["operator_click_px"]
        mask, score, ms = self.seg.segment(gray, point)
        return _click_result(
            mask, score, ms, point, {"kind": "click", "point_px": list(point)}, 0.75
        )


class Sam3Text(LearnedMethod):
    """SAM 3 promptable concept segmentation: a text phrase, highest-scoring instance."""

    key = "sam3_text"
    provider = "sam3_text"
    prompt_kind = "text"
    cards = (SAM3,)
    params = {"score_threshold": 0.5, "mask_threshold": 0.5, "pick": "highest score", "rdp_eps_px": 0.75}

    def load(self) -> None:
        self.model = _load("Sam3Model", SAM3, self.device)
        self.processor = _load("Sam3Processor", SAM3)

    def instances(self, gray: np.ndarray, text: str):
        """All instances above the score threshold: `(masks[N,H,W] bool, scores[N], wall_ms)`."""
        torch = _torch()
        t0 = time.perf_counter()
        inputs = self.processor(images=_rgb(gray), text=text, return_tensors="pt").to(self.device)
        with torch.no_grad():
            out = self.model(**inputs)
        res = self.processor.post_process_instance_segmentation(
            out,
            threshold=self.params["score_threshold"],
            mask_threshold=self.params["mask_threshold"],
            target_sizes=inputs.get("original_sizes").tolist(),
        )[0]
        masks = np.asarray(res["masks"].cpu()).astype(bool).reshape(-1, gray.shape[0], gray.shape[1])
        scores = np.asarray(res["scores"].cpu(), dtype=np.float64).reshape(-1)
        _sync(self.device)
        return masks, scores, (time.perf_counter() - t0) * 1000.0

    def run(self, gray, scene):
        text = scene["text_prompt"]
        masks, scores, ms = self.instances(gray, text)
        prompt = {"kind": "text", "text": text}
        if len(scores) == 0:
            return MethodResult(None, 0.0, ms, prompt, extra={"instances": 0})
        best = int(np.argmax(scores))
        return MethodResult(
            polygon=mask_to_polygon(masks[best], rdp_eps_px=0.75),
            score=float(scores[best]),
            wall_ms=ms,
            prompt=prompt,
            extra={"instances": int(len(scores))},
        )


class DinoFeatures:
    """Dense DINOv3 ViT-S/16 patch features of a grayscale image (L2-normalised)."""

    MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
    STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)

    def __init__(self, device: str, upscale: int) -> None:
        self.model = _load("AutoModel", DINOV3_VITS16, device)
        self.device = device
        self.upscale = upscale
        self.patch = int(self.model.config.patch_size)
        self.n_prefix = 1 + int(self.model.config.num_register_tokens)

    @property
    def cell_px(self) -> float:
        """Side of one feature cell in original image pixels."""
        return self.patch / self.upscale

    def __call__(self, gray: np.ndarray) -> np.ndarray:
        """Features `[gh, gw, C]` of the image upscaled by `upscale` (bicubic)."""
        from PIL import Image

        torch = _torch()
        h, w = gray.shape
        im = Image.fromarray(np.asarray(gray, dtype=np.uint8)).resize(
            (w * self.upscale, h * self.upscale), Image.BICUBIC
        )
        a = np.asarray(im, dtype=np.float32) / 255.0
        a = (np.stack([a, a, a], axis=-1) - self.MEAN) / self.STD
        x = torch.from_numpy(a).permute(2, 0, 1)[None].to(self.device)
        with torch.no_grad():
            tokens = self.model(pixel_values=x).last_hidden_state[0, self.n_prefix :]
        gh, gw = x.shape[2] // self.patch, x.shape[3] // self.patch
        f = torch.nn.functional.normalize(tokens, dim=-1).reshape(gh, gw, -1)
        return f.cpu().numpy()


def _box3(a: np.ndarray) -> np.ndarray:
    pad = np.pad(a, 1, mode="edge")
    h, w = a.shape
    return sum(pad[i : i + h, j : j + w] for i in range(3) for j in range(3)) / 9.0


def _upsample_bilinear(a: np.ndarray, out_hw: tuple[int, int], cell_px: float) -> np.ndarray:
    """Bilinear resampling of a cell-centred map `a` onto integer-centred pixels."""
    h, w = out_hw
    gy = (np.arange(h) + 0.5) / cell_px - 0.5
    gx = (np.arange(w) + 0.5) / cell_px - 0.5
    gy = np.clip(gy, 0, a.shape[0] - 1)
    gx = np.clip(gx, 0, a.shape[1] - 1)
    y0 = np.floor(gy).astype(int)
    x0 = np.floor(gx).astype(int)
    y1 = np.minimum(y0 + 1, a.shape[0] - 1)
    x1 = np.minimum(x0 + 1, a.shape[1] - 1)
    wy = (gy - y0)[:, None]
    wx = (gx - x0)[None, :]
    top = a[y0][:, x0] * (1 - wx) + a[y0][:, x1] * wx
    bot = a[y1][:, x0] * (1 - wx) + a[y1][:, x1] * wx
    return top * (1 - wy) + bot * wy


class DinoReference(LearnedMethod):
    """One-shot "find this part": DINOv3 patch-feature similarity to one teach image.

    Teach: features of the teach image; patches that lie mostly on the part (Otsu mask of
    the teach image) form the foreground set, patches clear of it the background set.
    Query: every patch is scored by its best cosine similarity to a foreground patch minus
    its best similarity to a background patch (`score = max_fg - max_bg`). Connected
    regions of positive score are candidate objects; each is scored by how well its set
    of patches and the teach foreground set match each other (mean best-match similarity
    in both directions), and the best region wins. The selection point is the patch of
    highest score inside that region; the coarse mask is the region itself, upsampled.
    """

    key = "dinov3_ref"
    provider = "dinov3_vits16_reference"
    prompt_kind = "reference_image"
    cards = (DINOV3_VITS16,)
    params = {
        "upscale": 2,
        "teach_rotations_quarter_turns": [0],
        "teach_fg_min_cover": 0.6,
        "teach_bg_max_cover": 0.05,
        "patch_score": "max cosine to teach fg - max cosine to teach bg",
        "region_min_patches": 6,
        "region_score": "0.5*(mean_q max_f cos + mean_f max_q cos)",
        "mask_level": 0.0,
        "rdp_eps_px": 1.5,
    }

    def load(self) -> None:
        self.features = DinoFeatures(self.device, self.params["upscale"])
        self.taught: dict[str, dict[str, Any]] = {}

    def teach(self, target, reference_gray, reference_name):
        self.ensure_loaded()
        cell = int(round(self.features.cell_px))
        fgs, bgs = [], []
        for k in self.params["teach_rotations_quarter_turns"]:
            gray = np.ascontiguousarray(np.rot90(reference_gray, k))
            f = self.features(gray)
            gh, gw = f.shape[:2]
            mask = largest_component(gray > otsu_threshold(gray))
            cover = mask[: gh * cell, : gw * cell].reshape(gh, cell, gw, cell).mean(axis=(1, 3))
            fgs.append(f[cover >= self.params["teach_fg_min_cover"]])
            bgs.append(f[cover <= self.params["teach_bg_max_cover"]])
        fg, bg = np.concatenate(fgs), np.concatenate(bgs)
        if len(fg) < 8:
            raise ValueError(f"teach image `{reference_name}` has too few foreground patches")
        self.taught[target] = {"fg": fg, "bg": bg, "reference": reference_name}

    def locate(self, gray: np.ndarray, target: str):
        """Return `(point_xy | None, region_mask_px | None, score, wall_ms, n_regions)`."""
        from .masks import connected_components

        t0 = time.perf_counter()
        taught = self.taught[target]
        f = self.features(gray)
        gh, gw, c = f.shape
        flat = f.reshape(-1, c)
        sim_fg = flat @ taught["fg"].T  # [N, F]
        score = (sim_fg.max(axis=1) - (flat @ taught["bg"].T).max(axis=1)).reshape(gh, gw)
        score = _box3(score)
        regions = [
            r
            for r in connected_components(score > self.params["mask_level"])
            if int(r.sum()) >= self.params["region_min_patches"]
        ]
        best = None
        for region in regions:
            s = sim_fg[region.reshape(-1)]  # [R, F]
            match = 0.5 * (float(s.max(axis=1).mean()) + float(s.max(axis=0).mean()))
            if best is None or match > best[0]:
                best = (match, region)
        _sync(self.device)
        if best is None:
            return None, None, 0.0, (time.perf_counter() - t0) * 1000.0, 0
        match, region = best
        masked = np.where(region, score, -np.inf)
        iy, ix = np.unravel_index(int(np.argmax(masked)), masked.shape)
        cell = self.features.cell_px
        point = [float(round((ix + 0.5) * cell - 0.5)), float(round((iy + 0.5) * cell - 0.5))]
        dense = _upsample_bilinear(np.where(region, score, -1.0), gray.shape, cell)
        mask = dense > self.params["mask_level"]
        wall_ms = (time.perf_counter() - t0) * 1000.0
        return point, mask, float(match), wall_ms, len(regions)

    def run(self, gray, scene):
        target = scene["target"]
        prompt = {"kind": "reference_image", "reference": self.taught[target]["reference"]}
        point, mask, score, ms, n_regions = self.locate(gray, target)
        if point is None:
            return MethodResult(None, 0.0, ms, prompt, extra={"regions": 0})
        seed = (int(point[0]), int(point[1]))
        return MethodResult(
            polygon=mask_to_polygon(mask, seed_xy=seed, rdp_eps_px=self.params["rdp_eps_px"]),
            score=min(max(score, 0.0), 1.0),
            wall_ms=ms,
            prompt=prompt,
            selection_point_px=point,
            extra={"regions": n_regions},
        )


class DinoReferenceSam2(LearnedMethod):
    """Fully automatic composite: DINOv3 picks the part from one teach image, SAM 2.1
    (Hiera tiny) segments at the selected point. No per-scene operator input."""

    key = "dinov3_ref_sam2"
    provider = "dinov3_vits16_reference+sam2.1_hiera_tiny_point"
    prompt_kind = "reference_image"
    cards = (DINOV3_VITS16, SAM21_TINY)

    def __init__(self, device: str = "cpu") -> None:
        super().__init__(device)
        self.params = {"selector": DinoReference.params, "segmenter": Sam2Click.params}

    def load(self) -> None:
        self.selector = DinoReference(self.device)
        self.selector.ensure_loaded()
        self.seg = _PointSegmenter("Sam2Model", "Sam2Processor", SAM21_TINY, self.device)

    def teach(self, target, reference_gray, reference_name):
        self.ensure_loaded()
        self.selector.teach(target, reference_gray, reference_name)

    def run(self, gray, scene):
        target = scene["target"]
        prompt = {
            "kind": "reference_image",
            "reference": self.selector.taught[target]["reference"],
        }
        point, _, score, ms, n_regions = self.selector.locate(gray, target)
        if point is None:
            return MethodResult(None, 0.0, ms, prompt, extra={"regions": 0})
        mask, iou, ms2 = self.seg.segment(gray, point)
        res = _click_result(mask, iou, ms + ms2, point, prompt, 0.75)
        res.selection_point_px = point
        res.extra = {"regions": n_regions, "selector_score": score}
        return res


METHODS: dict[str, type[LearnedMethod]] = {
    m.key: m for m in (Sam3Text, Sam3Click, Sam2Click, DinoReference, DinoReferenceSam2)
}


def get_method(key: str, device: str = "cpu") -> LearnedMethod:
    """Instantiate a learned method by key (weights load on first use)."""
    if key not in METHODS:
        raise ValueError(f"Unknown learned method: {key} (known: {', '.join(METHODS)})")
    return METHODS[key](device)


def file_sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
