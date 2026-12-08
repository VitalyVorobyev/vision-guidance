#!/usr/bin/env python3
"""Write the public stand-in part ``turned_housing`` as a binary STL (G7, ADR 0016).

A procedurally generated turned housing, about 160 mm across and 70 mm tall, in millimetres
with the object frame of the mesh importer (origin at the centre of the underside, +Z up):

* a flange (r = 80 mm) with a 1.5 mm top chamfer and a milled flat (72 mm from the axis);
* a body (r = 62 mm) with a 12 mm convex shoulder fillet into a flat top;
* a spherical cap on the top (a concave crease where it meets the flat top);
* asymmetric details: the flat, two round bosses on the flange, a key block on the top and a
  radial port on the body wall, so the part has no rotational symmetry.

It is written the way CAD exports often are, so the importer's clean-up is exercised: every
face is tessellated on its own (different angular resolutions, so neighbouring faces meet in
T-junctions and hairline cracks), the details are open shells resting on the surface, and
the file carries a few degenerate and duplicated triangles. Standard-library Python and
deterministic: the same command writes byte-identical files.

Usage::

    python3 scripts/make_turned_housing_stl.py OUT.stl
"""

from __future__ import annotations

import math
import struct
import sys
from pathlib import Path

Tri = tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]

# Profile of the body of revolution (r, z), mm, from the underside centre outwards and up.
R_FLANGE = 80.0
Z_FLANGE = 8.0
CHAMFER = 1.5
R_BODY = 62.0
Z_SHOULDER = 46.0
FILLET = 12.0
Z_TOP = Z_SHOULDER + FILLET  # 58
R_CAP = 30.0
Z_APEX = 70.0
FLAT_AZ = 270.0
FLAT_DIST = 72.0


def ring_point(r: float, z: float, k: int, n: int) -> tuple[float, float, float]:
    a = 2.0 * math.pi * k / n
    return (r * math.cos(a), r * math.sin(a), z)


def mill_flat(p: tuple[float, float, float]) -> tuple[float, float, float]:
    a = math.radians(FLAT_AZ)
    ux, uy = math.cos(a), math.sin(a)
    excess = p[0] * ux + p[1] * uy - FLAT_DIST
    if excess <= 0.0:
        return p
    return (p[0] - excess * ux, p[1] - excess * uy, p[2])


def revolve(profile: list[tuple[float, float]], n: int) -> list[Tri]:
    """Surface of revolution of ``profile`` (r, z) about +Z in ``n`` segments. A profile that
    runs counter-clockwise in the (r, z) half-plane (outwards along the bottom, up the side,
    inwards along the top) gives outward-facing triangles."""
    tris: list[Tri] = []
    for (r0, z0), (r1, z1) in zip(profile, profile[1:]):
        for k in range(n):
            a0, b0 = ring_point(r0, z0, k, n), ring_point(r0, z0, k + 1, n)
            a1, b1 = ring_point(r1, z1, k, n), ring_point(r1, z1, k + 1, n)
            if r0 > 0.0:
                tris.append((a0, b0, b1) if r1 > 0.0 else (a0, b0, a1))
            if r1 > 0.0:
                tris.append((a0, b1, a1) if r0 > 0.0 else (a0, b1, a1))
    return tris


def arc(cx: float, cz: float, radius: float, a0: float, a1: float, steps: int) -> list[tuple[float, float]]:
    return [
        (cx + radius * math.cos(a0 + (a1 - a0) * i / steps), cz + radius * math.sin(a0 + (a1 - a0) * i / steps))
        for i in range(steps + 1)
    ]


def frame_points(origin, ex, ey, ez, pts):
    return [
        tuple(origin[i] + p[0] * ex[i] + p[1] * ey[i] + p[2] * ez[i] for i in range(3)) for p in pts
    ]


def boss(cx: float, cy: float, z0: float, radius: float, height: float, n: int) -> list[Tri]:
    """Open cylinder (wall and top, no bottom) standing on the plane z = z0."""
    tris: list[Tri] = []
    top = (cx, cy, z0 + height)
    for k in range(n):
        p = [ring_point(radius, 0.0, j, n) for j in (k, k + 1)]
        a0, b0 = (cx + p[0][0], cy + p[0][1], z0), (cx + p[1][0], cy + p[1][1], z0)
        a1, b1 = (a0[0], a0[1], z0 + height), (b0[0], b0[1], z0 + height)
        tris += [(a0, b0, b1), (a0, b1, a1), (a1, b1, top)]
    return tris


def key_block(radius: float, azimuth_deg: float, z0: float, size: tuple[float, float, float]) -> list[Tri]:
    """Open box (no bottom) on the plane z = z0, centred at ``radius`` along ``azimuth``."""
    a = math.radians(azimuth_deg)
    ex, ey, ez = (math.cos(a), math.sin(a), 0.0), (-math.sin(a), math.cos(a), 0.0), (0.0, 0.0, 1.0)
    o = (radius * ex[0], radius * ex[1], z0)
    hx, hy, h = size[0] / 2, size[1] / 2, size[2]
    lo = [(-hx, -hy, 0.0), (hx, -hy, 0.0), (hx, hy, 0.0), (-hx, hy, 0.0)]
    hi = [(x, y, h) for x, y, _ in lo]
    lo, hi = frame_points(o, ex, ey, ez, lo), frame_points(o, ex, ey, ez, hi)
    tris: list[Tri] = [(hi[0], hi[1], hi[2]), (hi[0], hi[2], hi[3])]
    for i in range(4):
        j = (i + 1) % 4
        tris += [(lo[i], lo[j], hi[j]), (lo[i], hi[j], hi[i])]
    return tris


def radial_port(azimuth_deg: float, z: float, radius: float, length: float, n: int) -> list[Tri]:
    """Capped cylinder along the radial direction, open where it meets the body wall: its
    inner rim is the exact intersection curve with the cylinder r = R_BODY."""
    a = math.radians(azimuth_deg)
    ex, ey, ez = (math.cos(a), math.sin(a), 0.0), (-math.sin(a), math.cos(a), 0.0), (0.0, 0.0, 1.0)
    o = (0.0, 0.0, z)
    tris: list[Tri] = []
    x_out = R_BODY + length
    cap = frame_points(o, ex, ey, ez, [(x_out, 0.0, 0.0)])[0]
    for k in range(n):
        pts = []
        for j in (k, k + 1):
            t = 2.0 * math.pi * j / n
            y, zz = radius * math.cos(t), radius * math.sin(t)
            x_in = math.sqrt(R_BODY * R_BODY - y * y)
            pts.append(((x_in, y, zz), (x_out, y, zz)))
        (i0, o0), (i1, o1) = pts
        i0, o0, i1, o1 = frame_points(o, ex, ey, ez, [i0, o0, i1, o1])
        tris += [(i0, o1, o0), (i0, i1, o1), (o0, o1, cap)]
    return tris


def housing() -> list[Tri]:
    tris: list[Tri] = []
    # Underside disc and flange wall (shared ring of 480 segments).
    tris += revolve([(0.0, 0.0), (R_FLANGE, 0.0), (R_FLANGE, Z_FLANGE)], 480)
    # Chamfer, tessellated separately at the same resolution.
    tris += revolve([(R_FLANGE, Z_FLANGE), (R_FLANGE - CHAMFER, Z_FLANGE + CHAMFER)], 480)
    z_ledge = Z_FLANGE + CHAMFER
    # Flange top annulus: its inner ring has every other vertex of the body wall's ring, so
    # the body's odd vertices sit in T-junctions on the annulus' inner edges.
    tris += revolve([(R_FLANGE - CHAMFER, z_ledge), (R_BODY, z_ledge)], 240)
    # A milled flat on the flange: the plane at FLAT_DIST along FLAT_AZ cuts the turned
    # profile (points beyond it move onto it). A long straight edge that fixes the yaw.
    tris = [tuple(mill_flat(p) for p in t) for t in tris]
    # Body wall, shoulder fillet (tangent at both ends) and flat top at 480 segments.
    fillet = arc(R_BODY - FILLET, Z_SHOULDER, FILLET, 0.0, math.pi / 2, 16)
    body_start = len(tris)
    tris += revolve([(R_BODY, z_ledge), (R_BODY, Z_SHOULDER)], 480)
    tris += revolve(fillet, 480)
    tris += revolve([(R_BODY - FILLET, Z_TOP), (R_CAP, Z_TOP)], 360)
    # Spherical cap: sphere through the rim (R_CAP, Z_TOP) and the apex, 24 rings.
    h = Z_APEX - Z_TOP
    rs = (R_CAP * R_CAP + h * h) / (2.0 * h)
    zc = Z_APEX - rs
    a0 = math.atan2(Z_TOP - zc, R_CAP)
    cap = arc(0.0, zc, rs, a0, math.pi / 2, 24)
    cap[-1] = (0.0, Z_APEX)
    tris += revolve(cap, 480)
    # Asymmetric details (open shells resting on the surface).
    for az, rad, hgt in ((25.0, 7.0, 16.0), (150.0, 6.0, 11.0)):
        a = math.radians(az)
        tris += boss(71.0 * math.cos(a), 71.0 * math.sin(a), z_ledge, rad, hgt, 48)
    tris += key_block(40.0, 290.0, Z_TOP, (16.0, 14.0, 8.0))
    tris += radial_port(220.0, 28.0, 8.0, 12.0, 64)
    # Export defects: a sliver, a collapsed triangle and two duplicated wall triangles.
    p = ring_point(R_BODY, 20.0, 7, 480)
    q = ring_point(R_BODY, 30.0, 7, 480)
    tris.append((p, q, ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2, 25.0)))
    tris.append((p, p, q))
    tris.append(tris[body_start + 11])
    tris.append(tris[body_start + 12])
    return tris


def normal(t: Tri) -> tuple[float, float, float]:
    a, b, c = t
    u = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    v = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    s = math.sqrt(n[0] ** 2 + n[1] ** 2 + n[2] ** 2)
    return (0.0, 0.0, 0.0) if s == 0.0 else (n[0] / s, n[1] / s, n[2] / s)


def stl_bytes(tris: list[Tri]) -> bytes:
    out = bytearray(b"turned_housing stand-in".ljust(80, b" "))
    out += struct.pack("<I", len(tris))
    for t in tris:
        out += struct.pack("<3f", *normal(t))
        for p in t:
            out += struct.pack("<3f", *p)
        out += b"\0\0"
    return bytes(out)


def main() -> int:
    if len(sys.argv) != 2 or sys.argv[1].startswith("-"):
        print(__doc__, file=sys.stderr)
        return 0 if sys.argv[1:] in (["-h"], ["--help"]) else 2
    data = stl_bytes(housing())
    Path(sys.argv[1]).write_bytes(data)
    print(f"{(len(data) - 84) // 50} triangles -> {sys.argv[1]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
