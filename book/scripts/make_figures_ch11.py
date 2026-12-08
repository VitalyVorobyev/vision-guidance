#!/usr/bin/env python3
"""Regenerate the figures of chapter 11 (plain SVG, no dependencies).

    python3 book/scripts/make_figures_ch11.py

Both figures are computed from the committed evaluation report
`assets/priors/learned/l1_clutter/results.json`, which
`vg-cli learned-eval --priors assets/priors/learned/l1_clutter --split all --json ...`
writes and the test `crates/vg-studies/tests/l1_learned_priors.rs` checks. Only held-out
scenes (indices 04-15 of each family) are used. Tier B, N = 36.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "src", "figures")
RESULTS = os.path.join(HERE, "..", "..", "assets", "priors", "learned", "l1_clutter", "results.json")

INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
C1, C2, C3, C4 = "#257de0", "#f47230", "#00b894", "#f2a600"
GREY = "#9a9a9a"
FONT = 'font-family="Helvetica, Arial, sans-serif"'


def text(x, y, s, size=12, fill=INK, anchor="start", weight="normal", extra=""):
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{fill}" '
            f'text-anchor="{anchor}" font-weight="{weight}" {extra}>{s}</text>')


def line(x1, y1, x2, y2, col=INK, w=1.0):
    return f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{col}" stroke-width="{w}"/>'


def rect(x, y, w, h, fill):
    return f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{max(h, 0):.1f}" fill="{fill}"/>'


def svg_open(w, h):
    return [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" {FONT}>',
            f'<rect width="{w}" height="{h}" fill="#ffffff"/>']


def write(name, parts):
    parts.append("</svg>")
    with open(os.path.join(OUT, name), "w") as f:
        f.write("\n".join(parts) + "\n")
    print("wrote", name)


def heldout(scene_id):
    if not scene_id.startswith("l1_"):
        return None
    fam, idx = scene_id[3:].rsplit("_", 1)
    return fam if int(idx) >= 4 else None


def median(v):
    # Upper median, the convention of `vg-cli learned-eval`, so the figure and the table agree.
    v = sorted(v)
    return v[len(v) // 2]


def load():
    with open(RESULTS) as f:
        report = json.load(f)
    rows = {}
    for row in report["rows"]:
        fails = {"clutter": 0, "low_contrast": 0, "glare": 0}
        n = dict(fails)
        rms = []
        for s in row["scenes"]:
            fam = heldout(s["scene_id"])
            if fam is None:
                continue
            n[fam] += 1
            if s["status"] != "success":
                fails[fam] += 1
            else:
                rms.append(s["rms_mm"])
        rows[row["row"]] = {"fails": fails, "n": n, "rms": rms}
    return rows


def fig_failures(rows):
    methods = [
        ("classical_otsu_largest:native", "Otsu, largest (old baseline)", GREY),
        ("classical_flat_click:refined", "flattened classical, click", INK),
        ("sam2_click:refined", "SAM 2.1 tiny, click", C1),
        ("sam3_click:refined", "SAM 3, click", C3),
        ("sam3_text:refined", "SAM 3, text", C4),
        ("dinov3_ref_sam2:refined", "DINOv3 then SAM 2.1", C2),
    ]
    fams = [("clutter", "clutter"), ("low_contrast", "low contrast"), ("glare", "glare")]
    w, h = 720, 330
    ox, oy, pw, ph = 60, 26, 640, 200
    p = svg_open(w, h)
    for t in (0, 3, 6, 9, 12):
        y = oy + ph - t / 12 * ph
        p.append(line(ox, y, ox + pw, y, GRID))
        p.append(text(ox - 6, y + 4, str(t), 11, INK2, "end"))
    p.append(text(ox - 38, oy + ph / 2, "failed scenes of 12", 12, INK, "middle",
                  extra=f'transform="rotate(-90 {ox - 38} {oy + ph / 2})"'))
    gw = pw / len(fams)
    bw = 26
    for gi, (fam, label) in enumerate(fams):
        x0 = ox + gi * gw + (gw - bw * len(methods)) / 2
        for mi, (key, _, col) in enumerate(methods):
            r = rows[key]
            assert r["n"][fam] == 12, (key, fam, r["n"])
            v = r["fails"][fam]
            bh = v / 12 * ph
            x = x0 + mi * bw
            p.append(rect(x + 2, oy + ph - bh, bw - 4, bh, col))
            p.append(text(x + bw / 2, oy + ph - bh - 4, str(v), 11, INK, "middle"))
        p.append(text(ox + gi * gw + gw / 2, oy + ph + 18, label, 12, INK, "middle"))
    p.append(line(ox, oy + ph, ox + pw, oy + ph, AXIS))
    lx, ly = ox, oy + ph + 44
    for i, (_, label, col) in enumerate(methods):
        x = lx + (i % 3) * 215
        y = ly + (i // 3) * 20
        p.append(rect(x, y - 10, 12, 12, col))
        p.append(text(x + 18, y, label, 11.5, INK))
    write("l1_failures.svg", p)


def fig_refine(rows):
    pairs = [
        ("classical_flat_click", "flattened classical, click", INK),
        ("sam2_click", "SAM 2.1 tiny, click", C1),
        ("sam3_click", "SAM 3, click", C3),
        ("sam3_text", "SAM 3, text", C4),
        ("dinov3_ref_sam2", "DINOv3 then SAM 2.1", C2),
    ]
    w, h = 720, 290
    ox, oy, pw, ph = 200, 24, 300, 200
    p = svg_open(w, h)
    xmax = 0.6
    for t in (0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6):
        x = ox + t / xmax * pw
        p.append(line(x, oy, x, oy + ph, GRID))
        p.append(text(x, oy + ph + 16, f"{t:g}", 11, INK2, "middle"))
    p.append(text(ox + pw / 2, oy + ph + 36, "median boundary RMS over the successes (mm)", 12, INK, "middle"))
    rh = ph / len(pairs)
    for i, (key, label, col) in enumerate(pairs):
        y = oy + i * rh
        alone = rows[key + ":alone"]["rms"]
        refined = rows[key + ":refined"]["rms"]
        a, r = median(alone), median(refined)
        p.append(text(ox - 10, y + rh / 2 + 4, label, 12, INK, "end"))
        p.append(rect(ox, y + 6, a / xmax * pw, 12, "#cfcfcf"))
        p.append(text(ox + a / xmax * pw + 6, y + 16, f"{a:.3f}  proposal as returned (n = {len(alone)})", 10.5, INK2))
        p.append(rect(ox, y + 21, r / xmax * pw, 12, col))
        p.append(text(ox + r / xmax * pw + 6, y + 31, f"{r:.3f}  after refinement (n = {len(refined)})", 10.5, INK))
    p.append(line(ox, oy, ox, oy + ph, AXIS))
    write("l1_refine.svg", p)


if __name__ == "__main__":
    data = load()
    fig_failures(data)
    fig_refine(data)
