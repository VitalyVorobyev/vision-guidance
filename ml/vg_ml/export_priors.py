"""Export one frozen `PriorProposal` JSON from one PNG image.

For a whole scene set with a provenance manifest use `vg-ml-export-study` (`vg_ml.study`).
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image

from .backends import get_backend
from .protocol import TaskPrompt


def export_prior(
    image_path: Path,
    out_path: Path,
    label: str,
    backend_name: str = "numpy",
    click_px: list[float] | None = None,
    device: str = "cpu",
) -> None:
    img = np.asarray(Image.open(image_path).convert("L"), dtype=np.uint8)
    backend = get_backend(backend_name, device)
    proposal = backend.propose(img, TaskPrompt(label=label, reference_hint_px=click_px))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(proposal.model_dump_json(indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Export frozen PriorProposal JSON from an image.")
    parser.add_argument("image", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--label", default="primary_workpiece")
    parser.add_argument("--backend", default="numpy", help="numpy, sam2 or sam3 (the last two need the `learned` extra)")
    parser.add_argument("--click", nargs=2, type=float, default=None, metavar=("U", "V"), help="operator click inside the target (px)")
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    export_prior(args.image, args.out, args.label, args.backend, args.click, args.device)


if __name__ == "__main__":
    main()
