#!/usr/bin/env python3
"""Regenerate the figures of chapter 13 (plain SVG, no dependencies).

    python3 book/scripts/make_figures_ch13.py

Figures 13.1, 13.2 and 13.4 are diagrams (no measured values). Figure 13.3 plots the held-out
"found correct, of 200" counts of the G7 scene identity study, typed from
`docs/dev/results/object-following.md` ("G7 scene identity", held-out table) and
`docs/research/g7-scene-identity-study.md`; tier B, N = 200 scenes per condition.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "src", "figures")

INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
C1, C2, C3, C4 = "#257de0", "#f47230", "#00b894", "#f2a600"
RED = "#ec4647"
GREY = "#9a9a9a"
FONT = 'font-family="Helvetica, Arial, sans-serif"'


def text(x, y, s, size=12, fill=INK, anchor="start", weight="normal", extra=""):
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{fill}" '
            f'text-anchor="{anchor}" font-weight="{weight}" {extra}>{s}</text>')


def line(x1, y1, x2, y2, col=INK, w=1.0, extra=""):
    return (f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
            f'stroke="{col}" stroke-width="{w}" {extra}/>')


def rect(x, y, w, h, fill="none", stroke="none", sw=1.0, rx=0, extra=""):
    return (f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{max(h, 0):.1f}" '
            f'fill="{fill}" stroke="{stroke}" stroke-width="{sw}" rx="{rx}" {extra}/>')


def svg_open(w, h):
    marker = ''.join(
        f'<marker id="{i}" markerWidth="7" markerHeight="7" refX="6" refY="3.5" orient="auto">'
        f'<path d="M0,0 L7,3.5 L0,7 z" fill="{c}"/></marker>'
        for i, c in (("ak", INK), ("ab", C1), ("ao", C2), ("ag", INK2), ("ar", RED)))
    return [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" {FONT}>',
            f'<rect width="{w}" height="{h}" fill="#ffffff"/>', f"<defs>{marker}</defs>"]


def write(name, parts):
    parts.append("</svg>")
    with open(os.path.join(OUT, name), "w") as f:
        f.write("\n".join(parts) + "\n")
    print("wrote", name)


def arrow(x1, y1, x2, y2, col=INK, mk="ak", w=1.4, dash=""):
    d = f'stroke-dasharray="{dash}"' if dash else ""
    return line(x1, y1, x2, y2, col, w, f'marker-end="url(#{mk})" {d}')


def fig_pipeline():
    w, h = 720, 330
    p = svg_open(w, h)
    stages = [("Survey", "frame from 0.55 m"), ("Understand", "which part, where"),
              ("Detect", "chamfer + refine"), ("Track", "edge tracker, 6-DoF"),
              ("Follow", "filter + PBVS + FF")]
    bw, bh, gap, x0, y0 = 118, 62, 20, 20, 150
    xs = []
    for i, (name, sub) in enumerate(stages):
        x = x0 + i * (bw + gap)
        xs.append(x)
        p.append(rect(x, y0, bw, bh, "#f4f8fd", C1, 1.5, 6))
        p.append(text(x + bw / 2, y0 + 26, name, 15, INK, "middle", "bold"))
        p.append(text(x + bw / 2, y0 + 46, sub, 11, INK2, "middle"))
        if i:
            p.append(arrow(x - gap + 1, y0 + bh / 2, x - 1, y0 + bh / 2))
    # Proposal plug point above Understand.
    ux = xs[1]
    p.append(rect(ux - 4, 28, bw + 8, 62, "#fff6ef", C2, 1.5, 6, 'stroke-dasharray="5 3"'))
    p.append(text(ux + bw / 2, 52, "proposals", 13, INK, "middle", "bold"))
    p.append(text(ux + bw / 2, 70, "optional; no pose", 11, INK2, "middle"))
    p.append(arrow(ux + bw / 2, 91, ux + bw / 2, y0 - 1, C2, "ao"))
    p.append(text(ux + bw / 2 + 8, 126, "narrow, order, exclude", 10.5, C2))
    # Appearance check at Understand.
    p.append(rect(xs[2] - 4, 28, bw + 8, 62, "#f1fbf8", C3, 1.5, 6, 'stroke-dasharray="5 3"'))
    p.append(text(xs[2] + bw / 2, 52, "appearance check", 12.5, INK, "middle", "bold"))
    p.append(text(xs[2] + bw / 2, 70, "optional", 11, INK2, "middle"))
    p.append(arrow(xs[2] + bw / 2, 91, xs[2] + bw / 2, y0 - 1, C3, "ab"))
    # Hold at survey pose.
    hx = xs[1] - 6
    p.append(rect(hx, 262, 2 * bw + gap - 40, 44, "#fdf1f1", RED, 1.5, 6))
    p.append(text(hx + (2 * bw + gap - 40) / 2, 282, "hold at the survey pose", 12.5, INK, "middle", "bold"))
    p.append(text(hx + (2 * bw + gap - 40) / 2, 298, "Ambiguous or NotFound", 11, INK2, "middle"))
    p.append(arrow(xs[1] + bw / 2, y0 + bh + 1, xs[1] + bw / 2, 261, RED, "ar"))
    # Re-detection after loss.
    ly = y0 + bh + 28
    p.append(f'<path d="M {xs[3] + bw / 2:.1f} {y0 + bh + 1} L {xs[3] + bw / 2:.1f} {ly} '
             f'L {xs[2] + bw / 2:.1f} {ly} L {xs[2] + bw / 2:.1f} {y0 + bh + 2}" fill="none" '
             f'stroke="{INK2}" stroke-width="1.4" stroke-dasharray="5 3" marker-end="url(#ag)"/>')
    p.append(text((xs[2] + xs[3]) / 2 + bw / 2, ly + 16, "lost for 3 frames: detect again, locally", 11, INK2, "middle"))
    p.append(text(w - 20, 308, "classical geometry measures every pose", 11.5, INK2, "end"))
    write("g7_pipeline.svg", p)


def fig_normal_search():
    w, h = 720, 300
    p = svg_open(w, h)
    # Panel (a): projected model edge, normals, and image edge.
    ax, ay, aw, ah = 20, 26, 330, 250
    p.append(rect(ax, ay, aw, ah, "#fafafa", AXIS, 1))
    p.append(text(ax + 6, ay - 8, "(a) one normal search per edge sample", 12, INK, weight="bold"))

    def model(t):  # projected model edge: a gentle arc
        return ax + 40 + t * 250, ay + 150 - 60 * math.sin(math.pi * t) + 10 * t

    def image(t):  # true image edge: shifted by a few px
        x, y = model(t)
        return x + 6, y + 12

    pts_m = [model(i / 40) for i in range(41)]
    pts_i = [image(i / 40) for i in range(41)]
    p.append('<polyline points="' + " ".join(f"{x:.1f},{y:.1f}" for x, y in pts_i)
             + f'" fill="none" stroke="{INK}" stroke-width="2.4"/>')
    p.append('<polyline points="' + " ".join(f"{x:.1f},{y:.1f}" for x, y in pts_m)
             + f'" fill="none" stroke="{C2}" stroke-width="1.6" stroke-dasharray="6 4"/>')
    for k in range(1, 8):
        t = k / 8
        x, y = model(t)
        x2, y2 = model(t + 0.01)
        tx, ty = x2 - x, y2 - y
        n = math.hypot(tx, ty)
        nx, ny = -ty / n, tx / n
        p.append(line(x - 22 * nx, y - 22 * ny, x + 22 * nx, y + 22 * ny, C1, 1.1))
        p.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3" fill="{C2}"/>')
        # the found candidate: the intersection of the normal with the image edge (approximate)
        ix, iy = image(t)
        s = (ix - x) * nx + (iy - y) * ny
        p.append(f'<circle cx="{x + s * nx:.1f}" cy="{y + s * ny:.1f}" r="3" fill="{INK}"/>')
        p.append(arrow(x, y, x + s * nx * 0.92, y + s * ny * 0.92, RED, "ar", 1.2))
    p.append(text(ax + 12, ay + ah - 44, "dashed: projected model edge at the predicted pose", 10.5, C2))
    p.append(text(ax + 12, ay + ah - 29, "solid: edge in the image", 10.5, INK)
             )
    p.append(text(ax + 12, ay + ah - 14, "blue: search normal; red: residual r", 10.5, C1))
    # Panel (b): profile and gradient along one normal.
    bx, by, bw_, bh = 380, 26, 320, 250
    p.append(rect(bx, by, bw_, bh, "#fafafa", AXIS, 1))
    p.append(text(bx + 6, by - 8, "(b) the search along one normal", 12, INK, weight="bold"))
    pw = bw_ - 50
    x0 = bx + 30
    # intensity profile (smoothed step at s = +6) and a second weaker edge at s = -14
    def prof(s):
        return 60 + 110 / (1 + math.exp(-(s - 6) / 1.2)) + 25 / (1 + math.exp(-(s + 14) / 1.2))

    def sx(s):
        return x0 + (s + 20) / 40 * pw

    def py(v):
        return by + 120 - (v - 40) / 160 * 85

    p.append(line(x0, by + 125, x0 + pw, by + 125, AXIS))
    p.append('<polyline points="' + " ".join(f"{sx(s / 2):.1f},{py(prof(s / 2)):.1f}" for s in range(-40, 41))
             + f'" fill="none" stroke="{INK}" stroke-width="2"/>')
    p.append(text(x0, by + 20, "intensity", 11, INK2))
    # gradient magnitude

    def grad(s):
        return abs(prof(s + 0.5) - prof(s - 0.5))

    gy0 = by + 235
    p.append(line(x0, gy0, x0 + pw, gy0, AXIS))
    gmax = max(grad(s / 2) for s in range(-40, 41))
    p.append('<polyline points="' + " ".join(
        f"{sx(s / 2):.1f},{gy0 - grad(s / 2) / gmax * 80:.1f}" for s in range(-40, 41))
        + f'" fill="none" stroke="{C1}" stroke-width="2"/>')
    p.append(text(x0, by + 163, "gradient |g|", 11, INK2))
    # threshold line and candidates
    p.append(line(x0, gy0 - 14, x0 + pw, gy0 - 14, GREY, 1, 'stroke-dasharray="4 3"'))
    p.append(text(x0 + pw, gy0 - 18, "min gradient", 10, INK2, "end"))
    for s, lab, col in ((6, "candidate 1 (kept)", RED), (-14, "candidate 2 (weaker)", GREY)):
        p.append(line(sx(s), by + 130, sx(s), gy0, col, 1.2, 'stroke-dasharray="3 3"'))
        p.append(text(sx(s), by + 140, lab, 10, col, "middle"))
    p.append(line(sx(0), by + 22, sx(0), by + 125, C2, 1.4))
    p.append(text(sx(0) + 4, by + 34, "model edge, s = 0", 10, C2))
    p.append(text(x0 + pw / 2, by + 248, "offset s along the normal (px)", 10.5, INK2, "middle"))
    write("g7_normal_search.svg", p)


def fig_identity():
    arms = [
        ("classical search", (3, 197, 19), GREY),
        ("+ brightness check", (188, 197, 19), C4),
        ("+ full appearance check", (196, 198, 199), C3),
        ("SAM 2.1 + DINOv3", (192, 199, 197), C1),
        ("SAM 2.1 + PE-Core", (190, 199, 197), C2),
        ("SAM 2.1 + intensity (control)", (197, 199, 197), INK2),
    ]
    conds = ["brighter twin", "twins dropped", "marked twin"]
    w, h = 720, 330
    ox, oy, pw, ph = 60, 20, 640, 190
    p = svg_open(w, h)
    for t in (0, 50, 100, 150, 200):
        y = oy + ph - t / 200 * ph
        p.append(line(ox, y, ox + pw, y, GRID))
        p.append(text(ox - 6, y + 4, str(t), 11, INK2, "end"))
    p.append(text(ox - 40, oy + ph / 2, "found correct of 200", 12, INK, "middle",
                  extra=f'transform="rotate(-90 {ox - 40} {oy + ph / 2})"'))
    gw = pw / len(conds)
    bw = 22
    for gi, cond in enumerate(conds):
        x0 = ox + gi * gw + (gw - bw * len(arms)) / 2
        for ai, (_, vals, col) in enumerate(arms):
            v = vals[gi]
            bh = v / 200 * ph
            p.append(rect(x0 + ai * bw, oy + ph - bh, bw - 2, bh, col))
            p.append(text(x0 + ai * bw + (bw - 2) / 2, oy + ph - bh - 3, str(v), 9, INK, "middle"))
        p.append(text(ox + gi * gw + gw / 2, oy + ph + 18, cond, 12, INK, "middle"))
    p.append(line(ox, oy + ph, ox + pw, oy + ph, AXIS))
    lx, ly = ox, oy + ph + 38
    for i, (name, _, col) in enumerate(arms):
        cx = lx + (i % 3) * 215
        cy = ly + (i // 3) * 18
        p.append(rect(cx, cy - 9, 11, 11, col))
        p.append(text(cx + 16, cy, name, 11, INK))
    write("g7_identity.svg", p)


def fig_static_occlusion():
    """Figure 13.4: masking samples behind the predicted robot (a diagram, side view)."""
    w, h = 720, 330
    p = svg_open(w, h)
    # Table and part (side view): the part is a low block with a rim, on a fixture plate.
    ty = 270
    p.append(line(20, ty, 700, ty, AXIS, 2))
    p.append(text(690, ty + 18, "table", 11, INK2, "end"))
    p.append(rect(400, ty - 10, 200, 10, "#eeeeee", AXIS))
    part = [(430, ty - 10), (430, ty - 70), (570, ty - 70), (570, ty - 10)]
    p.append(rect(430, ty - 70, 140, 60, "#f4f8fd", C1, 1.5, 4))
    p.append(text(500, ty - 34, "part", 12, INK, "middle", "bold"))
    # Static camera, upper left.
    cx, cy = 230, 40
    p.append(f'<polygon points="{cx - 18},{cy - 12} {cx + 14},{cy - 12} {cx + 22},{cy + 10} {cx - 18},{cy + 10}" fill="#ffffff" stroke="{INK}" stroke-width="1.5"/>')
    p.append(text(cx - 24, cy + 4, "static camera (assumed pose)", 11, INK, "end"))
    # Predicted plate (from encoder joints + nominal model + assumed calibration), dilated.
    px0, px1, py = 420, 620, 150
    p.append(rect(px0 - 10, py - 12, px1 - px0 + 20, 22, "none", INK2, 1.0, 3,
                  'stroke-dasharray="4 3"'))
    p.append(rect(px0, py - 4, px1 - px0, 8, "#d9d9d9", INK2, 1.2))
    p.append(line(520, py - 4, 560, 40, INK2, 6, 'stroke-linecap="round"'))
    p.append(text(575, 34, "arm and held plate, predicted", 11, INK2))
    p.append(text(575, 48, "from encoder joints", 11, INK2))
    p.append(text(px1 + 14, py - 2, "margin", 10, INK2, "start"))
    p.append(text(px1 + 14, py + 11, "5 mm + 24 px", 10, INK2, "start"))
    # Edge samples on the part's top edge and rim: rays to the camera.
    samples = [(430, ty - 70), (465, ty - 70), (500, ty - 70), (535, ty - 70), (570, ty - 70),
               (430, ty - 40)]

    def blocked(sx, sy):
        # Ray from the sample to the camera, intersect with the dilated plate box.
        for k in range(1, 400):
            t = k / 400
            x = sx + (cx - sx) * t
            y = sy + (cy - sy) * t
            if px0 - 10 <= x <= px1 + 10 and py - 12 <= y <= py + 10:
                return True
        return False

    for sx, sy in samples:
        b = blocked(sx, sy)
        col = GREY if b else C1
        dash = 'stroke-dasharray="3 3"' if b else ""
        p.append(line(sx, sy, cx + 10, cy + 6, col, 1.0, dash))
        if b:
            p.append(f'<circle cx="{sx}" cy="{sy}" r="4.5" fill="#ffffff" stroke="{GREY}" stroke-width="1.5"/>')
        else:
            p.append(f'<circle cx="{sx}" cy="{sy}" r="4.5" fill="{C1}"/>')
    # Legend.
    lx, ly = 40, 300
    p.append(f'<circle cx="{lx}" cy="{ly}" r="4.5" fill="{C1}"/>')
    p.append(text(lx + 10, ly + 4, "searched: matched or missed", 11, INK))
    p.append(f'<circle cx="{lx + 230}" cy="{ly}" r="4.5" fill="#ffffff" stroke="{GREY}" stroke-width="1.5"/>')
    p.append(text(lx + 240, ly + 4, "masked: neither (counted as hidden)", 11, INK))
    p.append(text(lx + 500, ly + 4, "under 40 % visible: blind", 11, RED))
    write("g8_occlusion_mask.svg", p)


if __name__ == "__main__":
    fig_pipeline()
    fig_normal_search()
    fig_identity()
    fig_static_occlusion()
