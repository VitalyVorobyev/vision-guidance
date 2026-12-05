#!/usr/bin/env python3
"""Regenerate the data-driven figures of the book (plain SVG, no dependencies).

    python3 book/scripts/make_figures.py

The diagrams (loop.svg, frames.svg, pinhole.svg) are hand-written and are not
produced here. Every number embedded below was measured with `vg-cli`; the command is
given next to the data. Re-run the command and update the literals if the code changes.
"""
import math
import os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "figures")

INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
# Categorical slots, fixed order (validated: light surface, adjacent CVD separation >= 8).
C1, C2, C3, C4 = "#257de0", "#f47230", "#00b894", "#f2a600"
FONT = 'font-family="Helvetica, Arial, sans-serif"'


def svg_open(w, h):
    return [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" {FONT}>',
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>',
    ]


def text(x, y, s, size=12, fill=INK, anchor="start", weight="normal", extra=""):
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{fill}" '
            f'text-anchor="{anchor}" font-weight="{weight}" {extra}>{s}</text>')


def write(name, parts):
    parts.append("</svg>")
    with open(os.path.join(OUT, name), "w") as f:
        f.write("\n".join(parts) + "\n")
    print("wrote", name)


# --------------------------------------------------------------------------------------
# Figure 5.2 — image motion produced by each component of the camera twist.
# Columns of the 2x6 point interaction matrix of crates/vg-control/src/ibvs.rs
# (`point_interaction_matrix`), evaluated on a grid covering the wrist camera's field of
# view (|x| <= 160/520, |y| <= 120/520) at Z = 0.30 m.
# --------------------------------------------------------------------------------------
def interaction_row(x, y, z):
    iz = 1.0 / z
    return ([-iz, 0.0, x * iz, x * y, -(1 + x * x), y],
            [0.0, -iz, y * iz, 1 + y * y, -x * y, -x])


def fig_interaction():
    pw, ph, gap = 200, 150, 22
    w, h = 3 * pw + 4 * gap, 2 * (ph + 44) + 14
    p = svg_open(w, h)
    p.append('<defs><marker id="ah" markerWidth="6" markerHeight="6" refX="5" refY="3" orient="auto">'
             f'<path d="M0,0 L6,3 L0,6 z" fill="{C1}"/></marker></defs>')
    labels = ["v_x (translate right)", "v_y (translate down)", "v_z (move forward)",
              "ω_x (tilt about x)", "ω_y (tilt about y)", "ω_z (roll about optical axis)"]
    xs = [-0.27 + 0.09 * i for i in range(7)]
    ys = [-0.18 + 0.09 * i for i in range(5)]
    sx = pw / 0.66
    for k in range(6):
        col, row = k % 3, k // 3
        ox = gap + col * (pw + gap)
        oy = 30 + row * (ph + 44)
        p.append(f'<rect x="{ox}" y="{oy}" width="{pw}" height="{ph}" fill="none" stroke="{AXIS}"/>')
        p.append(text(ox + pw / 2, oy - 8, labels[k], 12, INK, "middle", "bold"))
        vecs = []
        for x in xs:
            for y in ys:
                r0, r1 = interaction_row(x, y, 0.30)
                vecs.append((x, y, r0[k], r1[k]))
        m = max(math.hypot(v[2], v[3]) for v in vecs)
        scale = 0.075 / m  # longest arrow = 0.075 normalised units
        for x, y, dx, dy in vecs:
            x0 = ox + pw / 2 + x * sx
            y0 = oy + ph / 2 + y * sx
            x1 = x0 + dx * scale * sx
            y1 = y0 + dy * scale * sx
            if math.hypot(x1 - x0, y1 - y0) < 1.5:
                p.append(f'<circle cx="{x0:.1f}" cy="{y0:.1f}" r="1.5" fill="{C1}"/>')
            else:
                p.append(f'<line x1="{x0:.1f}" y1="{y0:.1f}" x2="{x1:.1f}" y2="{y1:.1f}" '
                         f'stroke="{C1}" stroke-width="1.4" marker-end="url(#ah)"/>')
    p.append(text(gap, h - 4, "Image axes: x to the right, y down. Arrow lengths are normalised per panel.", 11, INK2))
    write("interaction.svg", p)


# --------------------------------------------------------------------------------------
# Line-chart helper
# --------------------------------------------------------------------------------------
def frame(p, ox, oy, pw, ph, xmin, xmax, ymin, ymax, xticks, yticks, xlabel, ylabel, yfmt="{:g}"):
    def X(v):
        return ox + (v - xmin) / (xmax - xmin) * pw

    def Y(v):
        return oy + ph - (v - ymin) / (ymax - ymin) * ph

    for t in yticks:
        p.append(f'<line x1="{ox}" y1="{Y(t):.1f}" x2="{ox + pw}" y2="{Y(t):.1f}" stroke="{GRID}"/>')
        p.append(text(ox - 6, Y(t) + 4, yfmt.format(t), 11, INK2, "end"))
    for t in xticks:
        p.append(text(X(t), oy + ph + 16, f"{t:g}", 11, INK2, "middle"))
    p.append(f'<line x1="{ox}" y1="{oy + ph}" x2="{ox + pw}" y2="{oy + ph}" stroke="{AXIS}"/>')
    p.append(text(ox + pw / 2, oy + ph + 34, xlabel, 12, INK2, "middle"))
    p.append(text(ox - 40, oy - 10, ylabel, 12, INK2, "start"))
    return X, Y


def polyline(p, pts, colour, dash=""):
    d = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
    extra = f' stroke-dasharray="{dash}"' if dash else ""
    p.append(f'<polyline points="{d}" fill="none" stroke="{colour}" stroke-width="2" '
             f'stroke-linejoin="round" stroke-linecap="round"{extra}/>')


# --------------------------------------------------------------------------------------
# Figure 3.2 — damped least squares: gain per singular value and the damping schedule.
# Formulae from crates/vg-control/src/jacobian.rs (`DlsVelocityResolver::resolve`) with
# DlsConfig::default(): lambda_min = 1e-3, lambda_max = 0.08, threshold w0 = 0.015.
# --------------------------------------------------------------------------------------
def fig_dls():
    w, h = 760, 300
    p = svg_open(w, h)
    # left: gain sigma/(sigma^2+lambda^2)
    X, Y = frame(p, 60, 40, 280, 200, 0, 0.3, 0, 20, [0, 0.1, 0.2, 0.3], [0, 5, 10, 15, 20],
                 "singular value σ of J", "gain σ / (σ² + λ²)")
    sig = [0.0005 * i for i in range(1, 601)]
    for lam, col, lab, ly in [(0.0304, C2, "λ = 0.030", 16.4), (0.081, C3, "λ = 0.081", 6.2)]:
        polyline(p, [(X(s), Y(s / (s * s + lam * lam))) for s in sig], col)
        p.append(text(X(0.045), Y(ly) - 6, lab, 11, INK))
    pts = [(X(s), Y(1 / s)) for s in sig if 1 / s <= 20]
    polyline(p, pts, C1, "5 4")
    p.append(text(X(0.105), Y(11.5), "1/σ (pseudo-inverse, λ = 0)", 11, INK))
    # right: lambda(w)
    X, Y = frame(p, 450, 40, 280, 200, 0, 0.06, 0, 0.1, [0, 0.015, 0.03, 0.045, 0.06],
                 [0, 0.025, 0.05, 0.075, 0.1], "manipulability w", "damping λ(w)")
    ws = [0.0002 * i for i in range(0, 301)]
    polyline(p, [(X(v), Y(1e-3 + 0.08 * math.exp(-(v / 0.015) ** 2))) for v in ws], C1)
    p.append(f'<line x1="{X(0.015):.1f}" y1="40" x2="{X(0.015):.1f}" y2="240" stroke="{AXIS}" stroke-dasharray="3 3"/>')
    p.append(text(X(0.015) + 5, 54, "w₀ = 0.015: SingularityGuard below", 11, INK2))
    p.append(text(X(0.0165), Y(0.0304) - 6, "λ(w₀) = 0.030", 11, INK))
    p.append(f'<circle cx="{X(0.015):.1f}" cy="{Y(0.0304):.1f}" r="4" fill="{C1}" stroke="#fff" stroke-width="2"/>')
    write("dls.svg", p)


# --------------------------------------------------------------------------------------
# Figure 5.4 — camera retreat. Stand-off error of the true camera (mm, positive = farther
# from the part than the goal), sampled every 0.1 s from the logs written by
#   vg-cli run g1_pose_reach_wide_start --seed 1004 --law <law> --estimator --out log.json
# (field steps[i].error.standoff_mm). Tier A, start offset 30.4 mm / 89.7 deg.
# --------------------------------------------------------------------------------------
RETREAT = {
    "IBVS + filter": [19.03, 27.37, 47.09, 71.83, 96.51, 116.92, 129.59, 134.66, 132.41, 122.74, 105.58, 86.57, 69.2, 54.51, 42.63, 33.25, 25.9, 20.16, 15.68, 12.19, 9.47, 7.36, 5.72, 4.44, 3.45, 2.68, 2.08, 1.61, 1.25, 0.97, 0.76, 0.59, 0.46, 0.35, 0.27, 0.21, 0.17, 0.13, 0.1, 0.08, 0.06],
    "Hybrid 2.5D + filter": [19.03, 17.91, 15.98, 14.2, 12.56, 11.01, 9.5, 8.03, 6.59, 5.18, 4.02, 3.12, 2.42, 1.88, 1.46, 1.14, 0.88, 0.68, 0.53, 0.41, 0.32, 0.25, 0.19, 0.15, 0.12, 0.09, 0.07, 0.05, 0.04, 0.03, 0.03, 0.02, 0.02, 0.01, 0.01, 0.01, 0.01, 0.0, 0.0, 0.0, 0.0],
    "PBVS + filter": [19.03, 17.75, 16.04, 14.43, 12.89, 11.4, 9.92, 8.44, 6.95, 5.48, 4.26, 3.3, 2.56, 1.99, 1.55, 1.2, 0.93, 0.72, 0.56, 0.44, 0.34, 0.26, 0.2, 0.16, 0.12, 0.1, 0.07, 0.06, 0.04, 0.03, 0.03, 0.02, 0.02, 0.01, 0.01, 0.01, 0.01, 0.0, 0.0, 0.0, 0.0],
}


def fig_retreat():
    w, h = 640, 330
    p = svg_open(w, h)
    X, Y = frame(p, 60, 44, 420, 220, 0, 4, 0, 150, [0, 1, 2, 3, 4], [0, 50, 100, 150],
                 "simulated time (s)", "stand-off error (mm): how far the camera is beyond the goal distance")
    cols = [C1, C2, C3]
    for (name, vals), col in zip(RETREAT.items(), cols):
        polyline(p, [(X(0.1 * i), Y(v)) for i, v in enumerate(vals)], col,
                 "6 4" if name.startswith("PBVS") else "")
    p.append(text(X(0.95), Y(138), "IBVS + filter: retreats to +135 mm", 11, INK))
    p.append(text(X(1.15), Y(22), "Hybrid 2.5D and PBVS: no retreat (curves overlap)", 11, INK))
    ly = 60
    for name, col in zip(RETREAT, cols):
        dash = ' stroke-dasharray="6 4"' if name.startswith("PBVS") else ""
        p.append(f'<line x1="500" y1="{ly}" x2="524" y2="{ly}" stroke="{col}" stroke-width="2"{dash}/>')
        p.append(text(530, ly + 4, name, 11, INK2))
        ly += 20
    write("retreat.svg", p)


# --------------------------------------------------------------------------------------
# Figure 5.5 — convergence basin against the start rotation. Successes / trials per bin
# of the start orientation offset, from the per-trial records of
#   vg-cli pose-reach-mc g1_pose_reach_wide_start --trials 200 --out wide.json
# (tier A, base seed 1000). Bins: [0,30) [30,60) [60,90) [90,120) [120,150) [150,180).
# --------------------------------------------------------------------------------------
BINS = [15, 45, 75, 105, 135, 165]
TRIALS = [34, 40, 39, 40, 24, 23]
BASIN = {
    "PBVS": [34, 40, 38, 40, 16, 16],
    "IBVS": [20, 28, 21, 24, 7, 1],
    "IBVS + filter": [34, 40, 39, 40, 13, 4],
    "Hybrid 2.5D + filter": [34, 40, 39, 40, 24, 23],
}


def fig_basin():
    w, h = 680, 350
    p = svg_open(w, h)
    X, Y = frame(p, 60, 44, 420, 230, 0, 180, 0, 100, [0, 30, 60, 90, 120, 150, 180], [0, 25, 50, 75, 100],
                 "start orientation offset (deg), 30° bins", "success rate (%) — tier A, N = 200, base seed 1000",
                 "{:g}%")
    cols = [C1, C2, C3, C4]
    ends = {}
    for (name, succ), col in zip(BASIN.items(), cols):
        pts = [(X(b), Y(100.0 * s / n)) for b, s, n in zip(BINS, succ, TRIALS)]
        polyline(p, pts, col)
        for x, y in pts:
            p.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4" fill="{col}" stroke="#ffffff" stroke-width="2"/>')
        ends[name] = pts[-1]
    for name, dy in [("Hybrid 2.5D + filter", 4), ("PBVS", 4), ("IBVS + filter", -2), ("IBVS", 10)]:
        x, y = ends[name]
        last = BASIN[name][-1]
        p.append(text(x + 10, y + dy, f"{name}  {last}/{TRIALS[-1]}", 11, INK))
    ly = 300
    lx = 60
    for name, col in zip(BASIN, cols):
        p.append(f'<line x1="{lx}" y1="{ly + 28}" x2="{lx + 20}" y2="{ly + 28}" stroke="{col}" stroke-width="2"/>')
        p.append(text(lx + 26, ly + 32, name, 11, INK2))
        lx += 50 + 7 * len(name)
    write("basin.svg", p)


if __name__ == "__main__":
    fig_interaction()
    fig_dls()
    fig_retreat()
    fig_basin()
