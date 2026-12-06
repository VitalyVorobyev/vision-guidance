#!/usr/bin/env python3
"""Regenerate the figures of chapters 6-10 (plain SVG, no dependencies).

    python3 book/scripts/make_figures_part2.py

Same conventions as make_figures.py. Diagrams are drawn from the coordinates written
here. Every number in a result plot was measured with the command given next to the data;
re-run the command and update the literals if the code changes.
"""
import math
import os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "figures")

INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
C1, C2, C3, C4 = "#257de0", "#f47230", "#00b894", "#f2a600"
RED = "#ec4647"
FONT = 'font-family="Helvetica, Arial, sans-serif"'


def svg_open(w, h):
    return [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" {FONT}>',
        f'<rect width="{w}" height="{h}" fill="#ffffff"/>',
        '<defs>'
        f'<marker id="ak" markerWidth="7" markerHeight="7" refX="6" refY="3.5" orient="auto"><path d="M0,0 L7,3.5 L0,7 z" fill="{INK}"/></marker>'
        f'<marker id="ab" markerWidth="7" markerHeight="7" refX="6" refY="3.5" orient="auto"><path d="M0,0 L7,3.5 L0,7 z" fill="{C1}"/></marker>'
        f'<marker id="ao" markerWidth="7" markerHeight="7" refX="6" refY="3.5" orient="auto"><path d="M0,0 L7,3.5 L0,7 z" fill="{C2}"/></marker>'
        f'<marker id="ag" markerWidth="7" markerHeight="7" refX="6" refY="3.5" orient="auto"><path d="M0,0 L7,3.5 L0,7 z" fill="{INK2}"/></marker>'
        f'<marker id="ar" markerWidth="7" markerHeight="7" refX="6" refY="3.5" orient="auto"><path d="M0,0 L7,3.5 L0,7 z" fill="{RED}"/></marker>'
        '</defs>',
    ]


def text(x, y, s, size=12, fill=INK, anchor="start", weight="normal", extra=""):
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{fill}" '
            f'text-anchor="{anchor}" font-weight="{weight}" {extra}>{s}</text>')


def line(x1, y1, x2, y2, col=INK, w=1.4, dash="", marker=""):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    m = f' marker-end="url(#{marker})"' if marker else ""
    return f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{col}" stroke-width="{w}"{d}{m}/>'


def poly(pts, col, w=2.0, dash="", fill="none", close=False):
    d = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
    da = f' stroke-dasharray="{dash}"' if dash else ""
    tag = "polygon" if close else "polyline"
    return f'<{tag} points="{d}" fill="{fill}" stroke="{col}" stroke-width="{w}" stroke-linejoin="round"{da}/>'


def write(name, parts):
    parts.append("</svg>")
    with open(os.path.join(OUT, name), "w") as f:
        f.write("\n".join(parts) + "\n")
    print("wrote", name)


def axes(p, ox, oy, pw, ph, xmin, xmax, ymin, ymax, xticks, yticks, xlabel, ylabel, yfmt="{:g}"):
    def X(v):
        return ox + (v - xmin) / (xmax - xmin) * pw

    def Y(v):
        return oy + ph - (v - ymin) / (ymax - ymin) * ph

    for t in yticks:
        p.append(line(ox, Y(t), ox + pw, Y(t), GRID, 1))
        p.append(text(ox - 6, Y(t) + 4, yfmt.format(t), 11, INK2, "end"))
    for t in xticks:
        p.append(line(X(t), oy + ph, X(t), oy + ph + 4, AXIS, 1))
        p.append(text(X(t), oy + ph + 17, f"{t:g}", 11, INK2, "middle"))
    p.append(line(ox, oy + ph, ox + pw, oy + ph, AXIS, 1))
    p.append(line(ox, oy, ox, oy + ph, AXIS, 1))
    p.append(text(ox + pw / 2, oy + ph + 34, xlabel, 12, INK, "middle"))
    p.append(text(ox - 40, oy + ph / 2, ylabel, 12, INK, "middle",
                  extra=f'transform="rotate(-90 {ox - 40:.1f} {oy + ph / 2:.1f})"'))
    return X, Y


def legend(p, x, y, items):
    for i, (label, col, dash) in enumerate(items):
        yy = y + 18 * i
        p.append(line(x, yy, x + 24, yy, col, 2, dash))
        p.append(text(x + 30, yy + 4, label, 11, INK))


# --------------------------------------------------------------------------------------
# Figure 6.1 - an edge, its pixel samples and the derivative response.
# Model: I(d) = bg + (fg - bg) * 0.5 * (1 + erf(d / (sigma * sqrt 2))), the edge profile
# of crates/vg-sim/src/raster.rs with bg = 42, fg = 192, sigma = 0.9 px, edge at 0.3 px.
# --------------------------------------------------------------------------------------
def fig_edge():
    w, h = 688, 300
    p = svg_open(w, h)
    bg, fg, sig, x0 = 42.0, 192.0, 0.9, 0.3

    def inten(x):
        return bg + (fg - bg) * 0.5 * (1 + math.erf((x - x0) / (sig * math.sqrt(2))))

    def deriv(x):
        return (fg - bg) / (sig * math.sqrt(2 * math.pi)) * math.exp(-0.5 * ((x - x0) / sig) ** 2)

    X, Y = axes(p, 60, 30, 260, 210, -4, 4, 0, 240, [-4, -2, 0, 2, 4], [0, 60, 120, 180, 240],
                "position across the edge (px)", "intensity (DN)")
    xs = [-4 + 0.05 * i for i in range(161)]
    p.append(poly([(X(x), Y(inten(x))) for x in xs], C1))
    for i in range(-4, 5):
        p.append(f'<circle cx="{X(i):.1f}" cy="{Y(inten(i)):.1f}" r="3.5" fill="{INK}"/>')
    p.append(line(X(x0), Y(0), X(x0), Y(240), C2, 1.2, "4 3"))
    p.append(text(X(x0) + 5, Y(228), "edge at 0.3 px", 11, C2))
    p.append(text(60, 18, "Edge profile and its pixel samples", 12, INK, "start", "bold"))

    X2, Y2 = axes(p, 400, 30, 260, 210, -4, 4, 0, 80, [-4, -2, 0, 2, 4], [0, 20, 40, 60, 80],
                  "position across the edge (px)", "derivative (DN/px)")
    p.append(poly([(X2(x), Y2(deriv(x))) for x in xs], C1))
    for i in range(-4, 5):
        p.append(f'<circle cx="{X2(i):.1f}" cy="{Y2(deriv(i)):.1f}" r="3.5" fill="{INK}"/>')
    # Parabola through the three samples around the maximum (at -1, 0, 1 here: max at 0).
    a, b, c = deriv(-1), deriv(0), deriv(1)
    delta = 0.5 * (a - c) / (a - 2 * b + c)
    p.append(line(X2(x0), Y2(0), X2(x0), Y2(80), C2, 1.2, "4 3"))
    par = []
    for k in range(-24, 25):
        t = k / 20.0
        par.append((X2(t), Y2(b + 0.5 * (c - a) * t + 0.5 * (a - 2 * b + c) * t * t)))
    p.append(poly(par, C3, 1.6, "5 3"))
    p.append(text(400, 18, "Derivative response and parabolic peak", 12, INK, "start", "bold"))
    p.append(text(X2(1.1), Y2(70), f"parabola vertex: {delta:.2f} px", 11, C3))
    p.append(text(60, 292, "Dots are the values a pixel grid sees. The parabola through the three largest derivative samples "
                           "peaks close to the true edge.", 11, INK2))
    write("edge.svg", p)


# --------------------------------------------------------------------------------------
# Figure 6.2 - inward offset of an outline with a narrow tab: valid, and folded.
# Geometry computed here: each segment is shifted along its normal; neighbouring shifted
# segments are intersected (a miter join, for drawing).
# --------------------------------------------------------------------------------------
def offset_poly(pts, d):
    n = len(pts)
    lines = []
    for i in range(n):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % n]
        L = math.hypot(x2 - x1, y2 - y1)
        nx, ny = -(y2 - y1) / L, (x2 - x1) / L
        lines.append(((x1 + d * nx, y1 + d * ny), (x2 + d * nx, y2 + d * ny)))
    out = []
    for i in range(n):
        (p1, p2), (p3, p4) = lines[i - 1], lines[i]
        den = (p1[0] - p2[0]) * (p3[1] - p4[1]) - (p1[1] - p2[1]) * (p3[0] - p4[0])
        a = p1[0] * p2[1] - p1[1] * p2[0]
        b = p3[0] * p4[1] - p3[1] * p4[0]
        out.append(((a * (p3[0] - p4[0]) - (p1[0] - p2[0]) * b) / den,
                    (a * (p3[1] - p4[1]) - (p1[1] - p2[1]) * b) / den))
    return out


def fig_offset():
    w, h = 688, 270
    p = svg_open(w, h)
    # A plate with a tab 30 units wide, drawn with y down; the order of the vertices makes
    # the segment normal (-ty, tx) point into the part.
    shape = [(0, 40), (60, 40), (60, 0), (90, 0), (90, 40), (150, 40), (150, 100), (0, 100)]
    for k, (d, title, note) in enumerate([
        (9, "offset 9: valid", "distance smaller than half the tab width (15)"),
        (21, "offset 21: fold", "the two tab walls pass each other"),
    ]):
        ox, oy, s = 40 + k * 330, 46, 1.9
        T = lambda q: (ox + q[0] * s, oy + q[1] * s)
        p.append(poly([T(q) for q in shape], INK, 2.0, close=True, fill="#f4f4f4"))
        off = offset_poly(shape, d)
        p.append(poly([T(q) for q in off], C1 if k == 0 else C2, 2.0, close=True))
        p.append(text(ox, 24, title, 12, INK, "start", "bold"))
        p.append(text(ox, 40, note, 11, INK2))
        if k == 1:
            # the reversed stretch is the span between the 3rd and 4th offset vertices
            a, b = T(off[2]), T(off[3])
            p.append(line(a[0], a[1], b[0], b[1], RED, 4))
            p.append(text(ox + 96 * s, oy + 22 * s, "reversed span", 11, RED))
    p.append(text(40, 262, "Grey: the part. Coloured: its outline shifted inward by the offset distance, segment by segment.",
                  11, INK2))
    write("offset.svg", p)


# --------------------------------------------------------------------------------------
# Figure 7.1 - geometry of contour following (diagram).
# --------------------------------------------------------------------------------------
def fig_follow():
    w, h = 688, 300
    p = svg_open(w, h)
    # contour: a circular arc, centre (330, 640), radius 470
    cx, cy, r = 330.0, 640.0, 470.0
    arc = [(cx + r * math.sin(a), cy - r * math.cos(a)) for a in [(-0.62 + 0.02 * i) for i in range(63)]]
    p.append(poly(arc, INK, 2.4))
    p.append(text(arc[2][0] - 4, arc[2][1] + 22, "contour", 12, INK))
    a0 = -0.08
    ex, ey = cx + r * math.sin(a0), cy - r * math.cos(a0)
    tx, ty = math.cos(a0), math.sin(a0)
    nx, ny = ty, -tx  # image y is down: this is the left-hand normal in a y-up drawing
    p.append(f'<circle cx="{ex:.1f}" cy="{ey:.1f}" r="4" fill="{INK}"/>')
    p.append(text(ex - 8, ey + 20, "p (edge point)", 12, INK, "end"))
    p.append(line(ex, ey, ex + 190 * tx, ey + 190 * ty, C1, 2, marker="ab"))
    p.append(text(ex + 200 * tx, ey + 200 * ty - 14, "t (tangent, direction of travel)", 12, C1))
    p.append(line(ex, ey, ex + 100 * nx, ey + 100 * ny, C1, 2, marker="ab"))
    p.append(text(ex + 55 * nx - 10, ey + 55 * ny + 4, "n (normal, to the left)", 12, C1, "end"))
    # camera position projected on the plane
    e_n = 84.0
    qx, qy = ex + e_n * nx + 70 * tx, ey + e_n * ny + 70 * ty
    p.append(f'<rect x="{qx - 7:.1f}" y="{qy - 7:.1f}" width="14" height="14" fill="{C2}"/>')
    p.append(text(qx - 12, qy - 10, "c (camera, from above)", 12, C2, "end"))
    fx, fy = ex + 70 * tx, ey + 70 * ty
    p.append(line(fx, fy, qx, qy, C2, 1.6, "4 3"))
    p.append(text(fx + 8, (fy + qy) / 2 + 4, "e_n = (c − p)·n", 12, C2))
    # camera heading
    hd = a0 - 0.40
    p.append(line(qx, qy, qx + 95 * math.cos(hd), qy + 95 * math.sin(hd), C2, 2, marker="ao"))
    p.append(line(qx, qy, qx + 95 * tx, qy + 95 * ty, INK2, 1.2, "4 3"))
    p.append(text(qx + 100 * math.cos(hd) + 4, qy + 100 * math.sin(hd), "camera x axis", 12, C2))
    p.append(text(qx + 104, qy - 12, "e_ψ", 12, C2))
    # centre of curvature hint
    p.append(line(ex, ey, ex - 60 * nx, ey - 60 * ny, INK2, 1.2, "2 4", marker="ag"))
    p.append(text(ex - 60 * nx + 8, ey - 60 * ny + 6, "to the centre of curvature: κ &lt; 0 here", 11, INK2))
    p.append(text(20, 292, "View from above the table. The curve turns to the right of travel, away from n, "
                           "so its curvature is negative.", 11, INK2))
    write("follow.svg", p)


# --------------------------------------------------------------------------------------
# Figure 7.2 - closed loop against open loop under a step disturbance.
# vg-cli run e0_line_follow_disturbance --out closed.json
# vg-cli run e0_line_follow_disturbance --controller open_loop_baseline --out open.json
# Tier A, seed 103. steps[i].error.cross_track_mm, every 4th step (0.04 s).
# --------------------------------------------------------------------------------------
E0_CLOSED = [4.0, 3.69, 3.137, 2.672, 2.274, 1.931, 1.644, 1.399, 1.188, 1.01, 0.858, 0.734, 0.63, 0.535, 0.458, 0.394, 0.336, 0.284, 0.241, 0.21, 0.184, 0.164, 0.143, 0.121, 0.103, 0.089, 0.08, 0.071, 0.061, 0.051, 0.042, 0.036, 0.031, 0.025, 0.018, -5.177, -4.88, -4.142, -3.518, -2.99, -2.542, -2.163, -1.839, -1.565, -1.334, -1.135, -0.965, -0.82, -0.693, -0.582, -0.494, -0.423, -0.358, -0.308, -0.268, -0.226, -0.192, -0.164, -0.136, -0.112, -0.091, -0.073, -0.058, -0.054, -0.054, -0.052, -0.046, -0.037, -0.03, -0.018, -0.009, -0.003, 0.002, 0.004, 0.006, 0.009, 0.011, 0.003, -0.002, -0.002, -0.006, -0.004, -0.001, -0.003, -0.007, -0.012, -0.015, -0.015, -0.016, -0.01]
E0_OPEN = [4.0, 3.401, 2.889, 2.454, 2.085, 1.771, 1.504, 1.278, 1.085, 0.922, 0.783, 0.665, 0.565, 0.48, 0.408, 0.346, 0.294, 0.25, 0.212, 0.18, 0.153, 0.13, 0.111, 0.094, 0.08, 0.068, 0.058, 0.049, 0.042, 0.035, 0.03, 0.025, 0.022, 0.018, 0.016, -5.214, -5.295, -5.375, -5.455, -5.535, -5.614, -5.694, -5.773, -5.852, -5.931, -6.01, -6.089, -6.168, -6.247, -6.326, -6.404, -6.483, -6.562, -6.64, -6.719, -6.797, -6.876, -6.955, -7.033, -7.112, -7.19, -7.269, -7.347, -7.426, -7.504, -7.583, -7.662, -7.74, -7.819, -7.897, -7.976, -8.054, -8.133, -8.211, -8.29, -8.368, -8.447, -8.525, -8.604, -8.682, -8.761, -8.839, -8.918, -8.996, -9.075, -9.153, -9.232, -9.31, -9.389, -9.467]


def fig_openclosed():
    w, h = 688, 320
    p = svg_open(w, h)
    X, Y = axes(p, 70, 24, 590, 240, 0, 3.6, -10, 5, [0, 0.5, 1, 1.5, 2, 2.5, 3, 3.5], [-10, -7.5, -5, -2.5, 0, 2.5, 5],
                "time (s)", "cross-track error (mm)")
    p.append(line(X(1.4), Y(-10), X(1.4), Y(5), INK2, 1, "4 3"))
    p.append(text(X(1.4) + 5, Y(4.2), "edge shifts by 6 mm and 2.5° at 1.4 s", 11, INK2))
    p.append(poly([(X(0.04 * i), Y(v)) for i, v in enumerate(E0_OPEN)], C2, 2, "6 3"))
    p.append(poly([(X(0.04 * i), Y(v)) for i, v in enumerate(E0_CLOSED)], C1))
    legend(p, X(2.35), Y(-2.4), [("closed loop (camera feedback)", C1, ""), ("open loop (path planned at start)", C2, "6 3")])
    write("openclosed.svg", p)


# --------------------------------------------------------------------------------------
# Figure 7.3 - laser triangulation (diagram, camera x-z plane).
# --------------------------------------------------------------------------------------
def fig_triangulation():
    w, h = 688, 330
    p = svg_open(w, h)
    cxo, cyo = 250.0, 50.0  # camera centre
    p.append(f'<circle cx="{cxo}" cy="{cyo}" r="5" fill="{INK}"/>')
    p.append(text(cxo - 10, cyo - 10, "camera centre", 12, INK, "end"))
    p.append(line(cxo, cyo, cxo, 300, INK2, 1.2, "5 4", marker="ag"))
    p.append(text(cxo - 8, 130, "z (optical axis)", 11, INK2, "end"))
    p.append(line(cxo, cyo, cxo + 110, cyo, INK2, 1.2, "5 4", marker="ag"))
    p.append(text(cxo + 114, cyo + 4, "x", 11, INK2))
    # surface
    sy = 250.0
    p.append(line(60, sy, 640, sy, INK, 2.4))
    p.append(text(64, sy + 18, "surface", 12, INK))
    # laser sheet: crosses the optical axis region at 35 deg to it; hits surface at x0
    hx = cxo + 70.0
    th = math.radians(35)
    lx0, ly0 = hx + (sy - 40) * math.tan(th), 40.0
    p.append(line(lx0, ly0, hx, sy, RED, 2.4))
    p.append(f'<rect x="{lx0 - 9:.1f}" y="{ly0 - 16:.1f}" width="18" height="16" fill="{RED}"/>')
    p.append(text(lx0 + 14, ly0 - 4, "laser (sheet seen edge-on)", 12, RED))
    # viewing ray
    p.append(line(cxo, cyo, hx, sy, C1, 2, marker="ab"))
    p.append(text(cxo + 16, 205, "viewing ray t·r", 12, C1))
    p.append(f'<circle cx="{hx:.1f}" cy="{sy:.1f}" r="4.5" fill="{C1}"/>')
    p.append(text(hx + 8, sy + 18, "P", 12, C1, "start", "bold"))
    # normal of the sheet
    mx, my = (lx0 + hx) / 2, (ly0 + sy) / 2
    nxx, nyy = -math.cos(th), -math.sin(th)
    p.append(line(mx, my, mx + 60 * nxx, my + 60 * nyy, RED, 1.6, marker="ar"))
    p.append(text(mx + 64 * nxx - 4, my + 64 * nyy - 4, "n", 12, RED, "end", "bold"))
    # a lower surface and the shifted intersection
    sy2 = 290.0
    hx2 = hx - (sy2 - sy) * math.tan(th)
    p.append(line(60, sy2, 640, sy2, AXIS, 2, "6 4"))
    p.append(text(636, sy2 + 16, "the same surface, farther away", 11, INK2, "end"))
    p.append(line(hx, sy, hx2, sy2, RED, 1.6, "4 3"))
    p.append(f'<circle cx="{hx2:.1f}" cy="{sy2:.1f}" r="4" fill="{C2}"/>')
    p.append(line(cxo, cyo, hx2, sy2, C2, 1.2, "4 3"))
    p.append(text(hx2 - 10, sy2 - 8, "P′", 12, C2, "end", "bold"))
    p.append(text(470, 170, "The stripe moves sideways", 12, INK))
    p.append(text(470, 187, "in the image when the", 12, INK))
    p.append(text(470, 204, "surface moves along z.", 12, INK))
    p.append(text(470, 227, "Sheet to axis: 35°", 12, INK2))
    write("triangulation.svg", p)


# --------------------------------------------------------------------------------------
# Figure 8.1 - observation age against the staleness limit at 240 ms delay.
# vg-cli run g1_pose_reach_nominal --law ibvs --delay-ms 240 --out log.json
# Tier B, seed 702. steps 100..159: (observation.age_ms, 1 if command.status == tracking).
# --------------------------------------------------------------------------------------
AGE_240 = [(240.0, 1), (250.0, 1), (260.0, 0), (270.0, 0), (240.0, 1), (250.0, 1), (260.0, 0), (270.0, 0), (240.0, 1), (250.0, 0), (260.0, 0), (270.0, 0), (240.0, 1), (250.0, 0), (260.0, 0), (270.0, 0), (240.0, 1), (250.0, 1), (260.0, 0), (270.0, 0), (240.0, 1), (250.0, 1), (260.0, 0), (270.0, 0), (240.0, 1), (250.0, 1), (260.0, 0), (270.0, 0), (240.0, 1), (250.0, 1), (260.0, 0), (270.0, 0), (240.0, 1), (250.0, 1), (260.0, 0), (270.0, 0), (240.0, 1), (250.0, 1), (260.0, 0), (270.0, 0)]


def fig_age():
    w, h = 688, 300
    p = svg_open(w, h)
    X, Y = axes(p, 70, 24, 590, 220, 1.0, 1.4, 220, 290, [1.0, 1.1, 1.2, 1.3, 1.4], [220, 240, 260, 280],
                "time (s)", "age of newest observation (ms)")
    p.append(line(X(1.0), Y(250), X(1.4), Y(250), RED, 1.4, "6 3"))
    p.append(text(X(1.4) - 4, Y(228), "dashed: staleness limit max_stale_s = 250 ms", 11, RED, "end"))
    p.append(poly([(X(1.0 + 0.01 * i), Y(a)) for i, (a, _) in enumerate(AGE_240)], AXIS, 1.2))
    for i, (a, trk) in enumerate(AGE_240):
        col = C1 if trk else C2
        p.append(f'<circle cx="{X(1.0 + 0.01 * i):.1f}" cy="{Y(a):.1f}" r="3.6" fill="{col}"/>')
    p.append(f'<circle cx="{X(1.02):.1f}" cy="{Y(284):.1f}" r="3.6" fill="{C1}"/>')
    p.append(text(X(1.02) + 8, Y(284) + 4, "control step tracks", 11, INK))
    p.append(f'<circle cx="{X(1.14):.1f}" cy="{Y(284):.1f}" r="3.6" fill="{C2}"/>')
    p.append(text(X(1.14) + 8, Y(284) + 4, "control step holds (zero velocity)", 11, INK))
    write("age240.svg", p)


# --------------------------------------------------------------------------------------
# Figure 8.2 - moving part with and without the edge-state estimator.
# Scenario e3_dynamic_constant_velocity (tier B, seed 301), and the same configuration
# with contour.use_ekf_delay_comp = false (the comparison of
# crates/vg-eval/tests/e3_dynamic.rs). steps[i].error.cross_track_mm, every 5th step.
# --------------------------------------------------------------------------------------
E3CV_EKF = [0.031, 0.37, 0.628, 0.697, 0.509, 0.411, 0.389, 0.306, 0.233, 0.148, 0.088, 0.068, 0.071, 0.027, -0.002, -0.002, 0.042, 0.038, 0.008, -0.004, 0.009, 0.021, 0.001, 0.002, 0.009, -0.001, 0.01, 0.006, 0.008, -0.002, -0.006, 0.005, 0.001, 0.002, 0.006, -0.004, -0.005, -0.007, 0.013, 0.005, -0.009, -0.002, -0.008, 0.012, 0.003, -0.002, 0.003, -0.011, -0.014, 0.013, 0.005, 0.001, -0.007, -0.008, -0.003, -0.005, -0.001, 0.007, -0.01, -0.001, -0.004, 0.001, 0.012, 0.0, -0.005, 0.001, -0.007, -0.005, -0.004, -0.005, 0.0, 0.002, 0.002, 0.002, 0.013, 0.015, 0.003, 0.004, -0.005, 0.001, 0.007, 0.01, 0.018, 0.022, 0.006, 0.0, -0.003, -0.0, 0.018, 0.009]
E3CV_NOEKF = [0.031, 0.37, 0.65, 0.905, 1.095, 1.221, 1.325, 1.391, 1.425, 1.447, 1.464, 1.489, 1.505, 1.482, 1.439, 1.408, 1.412, 1.401, 1.38, 1.346, 1.328, 1.309, 1.289, 1.273, 1.254, 1.23, 1.207, 1.186, 1.165, 1.141, 1.117, 1.092, 1.07, 1.038, 1.0, 0.962, 0.919, 0.886, 0.853, 0.815, 0.773, 0.725, 0.703, 0.686, 0.666, 0.637, 0.604, 0.59, 0.575, 0.553, 0.534, 0.506, 0.476, 0.446, 0.412, 0.383, 0.359, 0.32, 0.283, 0.25, 0.206, 0.166, 0.134, 0.096, 0.058, 0.031, 0.001, -0.03, -0.048, -0.067, -0.098, -0.116, -0.119, -0.13, -0.137, -0.16, -0.174, -0.203, -0.212, -0.252, -0.331, -0.401, -0.496, -0.635, -0.77, -0.902, -1.029, -1.154, -1.274, -1.391]


def fig_ekf():
    w, h = 688, 320
    p = svg_open(w, h)
    X, Y = axes(p, 70, 24, 590, 240, 0, 4.5, -1.5, 2.0, [0, 1, 2, 3, 4], [-1.5, -1, -0.5, 0, 0.5, 1, 1.5, 2],
                "time (s)", "cross-track error (mm)")
    p.append(poly([(X(0.05 * i), Y(v)) for i, v in enumerate(E3CV_NOEKF)], C2, 2, "6 3"))
    p.append(poly([(X(0.05 * i), Y(v)) for i, v in enumerate(E3CV_EKF)], C1))
    legend(p, X(2.2), Y(1.8), [("with the edge-state estimator", C1, ""), ("without (feedback only)", C2, "6 3")])
    write("ekf.svg", p)


# --------------------------------------------------------------------------------------
# Figure 9.1 - reported interval against the actual measurement error.
# vg-cli run e4_eye_in_hand_contour_follow --out log.json   (tier B, seed 401)
# One point per camera frame (90 frames): observation.perception_lat_err_mm; the reported
# observation.sigma_lat_mm is 0.3407-0.3408 mm on every frame.
# --------------------------------------------------------------------------------------
E4_ERR = [0.046, 0.058, 0.039, 0.058, 0.051, 0.061, 0.071, 0.069, 0.06, 0.031, 0.035, 0.04, 0.053, 0.062, 0.046, 0.042, 0.038, 0.045, 0.039, 0.035, 0.034, 0.035, 0.042, 0.033, 0.035, 0.026, 0.033, 0.035, 0.037, 0.034, 0.03, 0.027, 0.032, 0.04, 0.033, 0.023, 0.024, 0.032, 0.035, 0.042, -0.018, 0.022, 0.023, 0.013, 0.019, -0.025, 0.061, -0.0, -0.025, -0.029, -0.001, 0.035, 0.035, 0.054, 0.051, 0.064, 0.065, 0.054, 0.053, 0.05, 0.054, 0.052, 0.048, 0.052, 0.038, 0.05, 0.041, 0.042, 0.044, 0.041, 0.041, 0.033, 0.041, 0.035, 0.025, 0.032, 0.038, 0.055, 0.047, 0.045, 0.031, 0.013, 0.022, 0.027, 0.041, 0.038, 0.036, 0.03, 0.026, 0.033]
E4_SIGMA = 0.3407


def fig_sigma():
    w, h = 688, 320
    p = svg_open(w, h)
    X, Y = axes(p, 70, 24, 590, 240, 0, 4.5, -0.8, 0.8, [0, 1, 2, 3, 4], [-0.8, -0.4, 0, 0.4, 0.8],
                "time (s)", "lateral measurement error (mm)", "{:.1f}")
    b = 1.96 * E4_SIGMA
    p.append(f'<rect x="{X(0):.1f}" y="{Y(b):.1f}" width="{X(4.5) - X(0):.1f}" height="{Y(-b) - Y(b):.1f}" fill="{C1}" fill-opacity="0.12"/>')
    p.append(line(X(0), Y(b), X(4.5), Y(b), C1, 1.2, "5 3"))
    p.append(line(X(0), Y(-b), X(4.5), Y(-b), C1, 1.2, "5 3"))
    p.append(text(X(4.5) - 4, Y(b) + 14, "reported 95 % interval, ±1.96 σ = ±0.668 mm", 11, C1, "end"))
    for i, v in enumerate(E4_ERR):
        p.append(f'<circle cx="{X(0.02 + 0.05 * i):.1f}" cy="{Y(v):.1f}" r="2.8" fill="{INK}"/>')
    p.append(text(X(0.1), Y(0.16), "actual error of each frame (RMS 0.041 mm)", 11, INK))
    write("sigma.svg", p)


# --------------------------------------------------------------------------------------
# Figure 10.1 - the safety state machine (diagram).
# --------------------------------------------------------------------------------------
def fig_safety():
    w, h = 688, 250
    p = svg_open(w, h)

    def box(x, y, title, sub, col):
        p.append(f'<rect x="{x}" y="{y}" width="150" height="62" rx="6" fill="#ffffff" stroke="{col}" stroke-width="2"/>')
        p.append(text(x + 75, y + 27, title, 13, INK, "middle", "bold"))
        p.append(text(x + 75, y + 46, sub, 11, INK2, "middle"))

    box(40, 70, "Tracking", "law commands motion", C1)
    box(270, 70, "Hold", "zero velocity", C4)
    box(500, 70, "Stopped", "zero velocity, latched", RED)
    p.append(line(190, 90, 268, 90, INK, 1.6, marker="ak"))
    p.append(text(229, 36, "no payload, status not", 11, INK, "middle"))
    p.append(text(229, 50, "usable, or age &gt; max_stale_s", 11, INK, "middle"))
    p.append(line(270, 116, 192, 116, INK, 1.6, marker="ak"))
    p.append(text(229, 146, "a usable, fresh", 11, INK, "middle"))
    p.append(text(229, 160, "observation arrives", 11, INK, "middle"))
    p.append(line(420, 101, 498, 101, INK, 1.6, marker="ak"))
    p.append(text(459, 36, "unhealthy for", 11, INK, "middle"))
    p.append(text(459, 50, "max_dropout_s", 11, INK, "middle"))
    p.append(text(575, 160, "no way out: a new", 11, INK2, "middle"))
    p.append(text(575, 174, "controller must be built", 11, INK2, "middle"))
    p.append(text(40, 226, "Defaults: max_stale_s = 0.25 s, max_dropout_s = 0.50 s (SafetyConfig). "
                           "The dropout clock starts at the first unhealthy step.", 11, INK2))
    write("safety.svg", p)


if __name__ == "__main__":
    fig_edge()
    fig_offset()
    fig_follow()
    fig_openclosed()
    fig_triangulation()
    fig_age()
    fig_ekf()
    fig_sigma()
    fig_safety()
