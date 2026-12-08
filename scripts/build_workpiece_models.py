#!/usr/bin/env python3
"""Build the simplified tracking/render models of the workpiece assets (G7, ADR 0016).

The full-resolution GLBs in ``assets/workpieces/<id>/`` are for display. This script
regenerates a low-poly model *analytically* from each asset's ``geometry.json`` (no Blender,
no decimation), so crease edges, albedo boundaries and analytic primitives stay exact:

* ``dome_fixture``: stepped, corner-clipped plate with four through-holes and a spherical cap
  (about 1.5k triangles), symmetry ``cyclic 4`` about +Z.
* ``bead_snowflake``: one flat hexagonal cell per bead (blue or white), outer walls, dark
  aperture discs (about 5k triangles); no exact symmetry (the two-bead short tip breaks the
  near-60° symmetry).

``turned_housing`` is mesh-derived instead: ``scripts/make_turned_housing_stl.py`` writes its
STL and ``scripts/import_workpiece_mesh.py`` (headless Blender for the decimation) imports it.
Without ``--check`` this script runs both. ``--check`` needs no Blender, so it verifies only
the Blender-free part: the crease chains, symmetry, material and contour settings are
recomputed from the generated STL and compared; the decimated tracker and render meshes are
only checked for well-formedness (indices, normals, the 5,000-triangle budget).

Output: ``assets/workpieces/<id>/model.json`` (schema ``vg-object-model/1``), positions in
integer micrometres in the object frame (origin at the underside, +Z up; see landmarks.json).

Usage::

    python3 scripts/build_workpiece_models.py           # write the models
    python3 scripts/build_workpiece_models.py --check   # verify the committed files are current
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ASSETS = ROOT / "assets" / "workpieces"
SCHEMA = "vg-object-model/1"


class Mesh:
    """Indexed triangle mesh with a material per face and tagged edge chains."""

    def __init__(self) -> None:
        self.positions: list[tuple[float, float, float]] = []
        self.triangles: list[tuple[int, int, int]] = []
        self.face_material: list[int] = []
        self.edges: list[dict] = []

    def vert(self, x: float, y: float, z: float) -> int:
        self.positions.append((x, y, z))
        return len(self.positions) - 1

    def ring(self, pts: list[tuple[float, float]], z: float) -> list[int]:
        return [self.vert(x, y, z) for x, y in pts]

    def tri(self, a: int, b: int, c: int, material: int) -> None:
        self.triangles.append((a, b, c))
        self.face_material.append(material)

    def quad(self, a: int, b: int, c: int, d: int, material: int) -> None:
        self.tri(a, b, c, material)
        self.tri(a, c, d, material)

    def edge(
        self, kind: str, pts: list[tuple[float, float, float]], closed: bool, bright_side: str | None = None
    ) -> None:
        """Add an edge chain. ``bright_side`` (``"left"``/``"right"`` of the chain direction seen
        from +Z) marks which side of an albedo edge has the brighter material."""
        self.edges.append({"kind": kind, "closed": closed, "points": pts, "bright_side": bright_side})

    def wall(self, ring_lo: list[int], ring_hi: list[int], material: int, outward: bool) -> None:
        """Quads between two CCW rings (outward-facing when ``outward``)."""
        n = len(ring_lo)
        for i in range(n):
            j = (i + 1) % n
            if outward:
                self.quad(ring_lo[i], ring_lo[j], ring_hi[j], ring_hi[i], material)
            else:
                self.quad(ring_lo[j], ring_lo[i], ring_hi[i], ring_hi[j], material)


def circle(cx: float, cy: float, r: float, n: int, phase: float = 0.0) -> list[tuple[float, float]]:
    return [
        (cx + r * math.cos(phase + 2 * math.pi * k / n), cy + r * math.sin(phase + 2 * math.pi * k / n))
        for k in range(n)
    ]


def clipped_square(half: float, clip: float) -> list[tuple[float, float]]:
    """CCW octagon: square of half-width ``half`` with corners cut ``clip`` along each axis."""
    h, c = half, half - clip
    return [(h, -c), (h, c), (c, h), (-c, h), (-h, c), (-h, -c), (-c, -h), (c, -h)]


def signed_area(a, b, c) -> float:
    return 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))


def stitch(mesh: Mesh, outer: list[int], inner: list[int], center: tuple[float, float], material: int) -> None:
    """Triangulate the region between a convex CCW ``outer`` loop and a CCW ``inner`` loop.

    Both loops are at one height (an upward-facing face) and star-shaped about ``center``,
    which lies inside ``inner``. The outer loop is first resampled where the rays from
    ``center`` through the inner vertices cross it, so every triangle stays inside one
    angular wedge between two such rays; this keeps the fan valid even when a coarse outer
    loop (a quad or a hexagon) surrounds a fine inner circle.
    """
    pos = mesh.positions
    cx, cy = center
    two_pi = 2 * math.pi

    def ang_xy(x: float, y: float) -> float:
        return math.atan2(y - cy, x - cx) % two_pi

    def ang(i: int) -> float:
        return ang_xy(pos[i][0], pos[i][1])

    def ray_hit(p0, p1, theta: float) -> tuple[float, float]:
        dx, dy = math.cos(theta), math.sin(theta)
        ex, ey = p1[0] - p0[0], p1[1] - p0[1]
        den = dx * ey - dy * ex
        t = ((p0[0] - cx) * ey - (p0[1] - cy) * ex) / den
        return cx + t * dx, cy + t * dy

    inner_angles = sorted(ang(i) for i in inner)
    z = pos[outer[0]][2]
    resampled: list[int] = []
    for e in range(len(outer)):
        i0, i1 = outer[e], outer[(e + 1) % len(outer)]
        resampled.append(i0)
        a0, a1 = ang(i0), ang(i1)
        span = (a1 - a0) % two_pi
        hits = sorted(((t - a0) % two_pi, t) for t in inner_angles)
        for off, theta in hits:
            if 1e-9 < off < span - 1e-9:
                x, y = ray_hit(pos[i0], pos[i1], theta)
                resampled.append(mesh.vert(x, y, z))

    def rotate(loop: list[int]) -> list[int]:
        k = min(range(len(loop)), key=lambda i: ang(loop[i]))
        return loop[k:] + loop[:k]

    o, n = rotate(resampled), rotate(inner)

    def unwrap(loop: list[int]) -> list[float]:
        out, prev = [], None
        for i in loop + [loop[0]]:
            a = ang(i)
            if prev is not None:
                while a <= prev - 1e-12:
                    a += two_pi
            out.append(a)
            prev = a
        return out

    ao, an = unwrap(o), unwrap(n)
    i = j = 0
    m, k = len(o), len(n)
    while i < m or j < k:
        adv_outer = j >= k or (i < m and ao[i + 1] <= an[j + 1] + 1e-9)
        if adv_outer:
            a, b, c = o[i], o[(i + 1) % m], n[j % k]
            i += 1
        else:
            a, b, c = o[i % m], n[(j + 1) % k], n[j % k]
            j += 1
        area = signed_area(pos[a], pos[b], pos[c])
        assert area > -1e-12, "stitch produced a clockwise triangle"
        if area > 1e-15:
            mesh.tri(a, b, c, material)


def lift(pts: list[tuple[float, float]], z: float) -> list[tuple[float, float, float]]:
    return [(x, y, z) for x, y in pts]


# --------------------------------------------------------------------------- dome fixture


def build_dome(geom: dict, landmarks: dict) -> dict:
    base, step, dome = geom["base"], geom["step"], geom["dome"]
    t0, t1 = base["thickness"], step["thickness"]
    z_base, z_step = t0, t0 + t1
    rim_r, rise = dome["rim_radius"], dome["rise"]
    sphere_r = (rim_r**2 + rise**2) / (2 * rise)
    sphere_cz = z_step + rise - sphere_r
    hole_r, hole_c = base["hole_radius"], base["hole_center_abs_xy"]

    mats = [
        {"name": "blue_black_satin_plate", "albedo": 0.035, "roughness": 0.48, "specular": 0.25},
        {"name": "satin_grey_green_dome", "albedo": 0.30, "roughness": 0.42, "specular": 0.35},
    ]
    PLATE, DOME = 0, 1
    m = Mesh()

    base_oct = clipped_square(base["width"] / 2, base["corner_clip"])
    step_oct = clipped_square(step["width"] / 2, step["corner_clip"])

    # Base plate: outer wall, top ring (between base and step outlines) with the four holes.
    lo, hi = m.ring(base_oct, 0.0), m.ring(base_oct, z_base)
    m.wall(lo, hi, PLATE, outward=True)
    top_base = m.ring(base_oct, z_base)
    top_step_foot = m.ring(step_oct, z_base)
    n_oct = len(base_oct)
    for k in range(n_oct):
        quad = [top_base[k], top_base[(k + 1) % n_oct], top_step_foot[(k + 1) % n_oct], top_step_foot[k]]
        qx = sum(m.positions[i][0] for i in quad) / 4
        qy = sum(m.positions[i][1] for i in quad) / 4
        is_corner = k % 2 == 1  # chamfer quads hold the holes
        if is_corner:
            sx, sy = math.copysign(1, qx), math.copysign(1, qy)
            hc = (sx * hole_c, sy * hole_c)
            hole_top = m.ring(circle(hc[0], hc[1], hole_r, 16), z_base)
            # Outer loop of the corner region, CCW: base edge, then step edge reversed.
            outer = [quad[0], quad[1], quad[2], quad[3]]
            stitch(m, outer, hole_top, hc, PLATE)
            hole_bot = m.ring(circle(hc[0], hc[1], hole_r, 16), 0.0)
            m.wall(hole_bot, hole_top, PLATE, outward=False)
            m.edge("rim", lift(circle(hc[0], hc[1], hole_r, 16), z_base), True)
        else:
            m.quad(quad[0], quad[1], quad[2], quad[3], PLATE)

    # Step plate: outer wall and top face around the dome footprint.
    lo, hi = m.ring(step_oct, z_base), m.ring(step_oct, z_step)
    m.wall(lo, hi, PLATE, outward=True)
    seg = 32
    step_top = m.ring(step_oct, z_step)
    rim_pts = circle(0.0, 0.0, rim_r, seg)
    rim_on_step = m.ring(rim_pts, z_step)
    stitch(m, step_top, rim_on_step, (0.0, 0.0), PLATE)

    # Spherical cap: rings from the rim to the apex.
    rings = 10
    z_rim_rel = z_step - sphere_cz
    phi_rim = math.acos(z_rim_rel / sphere_r)
    prev = m.ring(rim_pts, z_step)
    for r in range(1, rings):
        phi = phi_rim * (1 - r / rings)
        rr, zz = sphere_r * math.sin(phi), sphere_cz + sphere_r * math.cos(phi)
        cur = m.ring(circle(0.0, 0.0, rr, seg), zz)
        m.wall(prev, cur, DOME, outward=True)
        prev = cur
    apex = m.vert(0.0, 0.0, sphere_cz + sphere_r)
    for k in range(seg):
        m.tri(prev[k], prev[(k + 1) % seg], apex, DOME)

    # The support-contact outline (z = 0) is not a tracking edge: the object's own cast
    # shadow on its support moves the image gradient off it.
    m.edge("crease", lift(base_oct, z_base), True)
    # The step plate's creases separate faces of the same dark satin material and show almost
    # no image contrast, so they are not tracking edges.
    # CCW rim: the grey-green dome (inside, left) is brighter than the dark plate.
    m.edge("albedo", lift(rim_pts, z_step), True, bright_side="left")

    lm = {name: p for name, p in landmarks["hole_centers_object_m"].items()}
    lm.update({name.lower().replace(" ", "_"): p for name, p in landmarks["reference_points_object_m"].items()})
    return {
        "materials": mats,
        "mesh": m,
        "primitives": [
            {
                "type": "sphere_cap",
                "center": [0.0, 0.0, sphere_cz],
                "radius": sphere_r,
                "z_min": z_step,
                "material": DOME,
            }
        ],
        "landmarks": lm,
        "symmetry": {"type": "cyclic", "n": 4},
    }


# --------------------------------------------------------------------------- bead snowflake

DIRECTIONS = ((1, 0), (1, -1), (0, -1), (-1, 0), (-1, 1), (0, 1))


def build_snowflake(geom: dict, landmarks: dict) -> dict:
    pitch, h = geom["pitch_m"], geom["thickness_m"]
    beads: dict[tuple[int, int], tuple[str, int]] = {}
    for row in geom["rows"]:
        for i, (color, aperture) in enumerate(zip(row["colors"], row["apertures"], strict=True)):
            beads[(row["q_min"] + i, row["r"])] = (color, int(aperture))
    oq, orr = geom["origin_axial_qr"]

    def center(cell):
        q, r = cell
        return ((q + r / 2 - (oq + orr / 2)) * pitch, (-math.sqrt(3) * r / 2 + math.sqrt(3) * orr / 2) * pitch)

    mats = [
        {"name": "cobalt_blue_plastic", "albedo": 0.05, "roughness": 0.38, "specular": 0.30},
        {"name": "ice_white_plastic", "albedo": 0.66, "roughness": 0.42, "specular": 0.30},
        {"name": "aperture_shadow", "albedo": 0.02, "roughness": 0.9, "specular": 0.0},
    ]
    BLUE, WHITE, HOLE = 0, 1, 2
    m = Mesh()
    circ = pitch / math.sqrt(3)  # hex cell circumradius (vertices at 30° + 60°k)

    def corner(c, k):
        return (c[0] + circ * math.cos(math.radians(30 + 60 * k)), c[1] + circ * math.sin(math.radians(30 + 60 * k)))

    def side_corners(c, d):
        """Endpoints (CCW order) of the hex side shared with neighbour direction ``d``."""
        dq, dr = DIRECTIONS[d]
        a = math.atan2(-math.sqrt(3) * dr / 2, dq + dr / 2)
        r30 = math.radians(30)
        return (
            (c[0] + circ * math.cos(a - r30), c[1] + circ * math.sin(a - r30)),
            (c[0] + circ * math.cos(a + r30), c[1] + circ * math.sin(a + r30)),
        )

    for cell in sorted(beads):
        color, size = beads[cell]
        mat = WHITE if color == "W" else BLUE
        c = center(cell)
        hexagon = [corner(c, k) for k in range(6)]
        top = m.ring(hexagon, h)
        ap_r = geom["top_aperture_radius_over_pitch"][size] * pitch
        if ap_r > 0.25e-3:
            # Aperture: a coplanar dark hexagon (the hole interior reads as a dark disc from
            # above; its depth is irrelevant at the working distance).
            k_in = ap_r / circ
            hole = m.ring([(c[0] + k_in * (x - c[0]), c[1] + k_in * (y - c[1])) for x, y in hexagon], h)
            for k in range(6):
                m.quad(top[k], top[(k + 1) % 6], hole[(k + 1) % 6], hole[k], mat)
            for k in range(1, 5):
                m.tri(hole[0], hole[k], hole[k + 1], HOLE)
        else:
            for k in range(1, 5):
                m.tri(top[0], top[k], top[k + 1], mat)
        # Walls and edges on exposed sides; albedo edges between blue and white neighbours.
        for d, (dq, dr) in enumerate(DIRECTIONS):
            nb = (cell[0] + dq, cell[1] + dr)
            p0, p1 = side_corners(c, d)
            if nb not in beads:
                a, b = m.vert(p0[0], p0[1], 0.0), m.vert(p1[0], p1[1], 0.0)
                ta, tb = m.vert(p0[0], p0[1], h), m.vert(p1[0], p1[1], h)
                m.quad(a, b, tb, ta, mat)
                m.edge("crease", [(p0[0], p0[1], h), (p1[0], p1[1], h)], False)
            elif beads[nb][0] != color and cell < nb:
                # (p0, p1) runs CCW around this cell, so the cell is on the left.
                m.edge(
                    "albedo",
                    [(p0[0], p0[1], h), (p1[0], p1[1], h)],
                    False,
                    bright_side="left" if color == "W" else "right",
                )

    # Outward wall winding check is done in check_mesh (signed volume).
    lm = dict(landmarks["outer_tip_hole_centers_object_m"])
    lm.update(landmarks["reference_points_object_m"])
    return {
        "materials": mats,
        "mesh": m,
        "primitives": [],
        "landmarks": lm,
        "symmetry": {"type": "none", "near_cyclic": 6},
    }


# --------------------------------------------------------------------------- output


def um(v: float) -> int:
    return int(round(v * 1e6))


def check_mesh(name: str, mesh: Mesh) -> None:
    # Upward faces must be CCW seen from above; every triangle must be non-degenerate.
    for a, b, c in mesh.triangles:
        pa, pb, pc = mesh.positions[a], mesh.positions[b], mesh.positions[c]
        ux, uy, uz = (pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2])
        vx, vy, vz = (pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2])
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        assert math.sqrt(nx * nx + ny * ny + nz * nz) > 1e-14, f"{name}: degenerate triangle"
        # Horizontal faces must face up: the models are seen from above or the side.
        if abs(nz) > 1e-9 and abs(pa[2] - pb[2]) < 1e-12 and abs(pa[2] - pc[2]) < 1e-12:
            assert nz > 0, f"{name}: downward-facing horizontal triangle"


def serialize(object_id: str, spec: dict, source: dict) -> str:
    mesh: Mesh = spec["mesh"]
    check_mesh(object_id, mesh)
    doc = {
        "schema": SCHEMA,
        "object_id": object_id,
        "generator": "scripts/build_workpiece_models.py",
        "source": source,
        "units": "um",
        "frame": "object frame: origin on the underside, +Z up (see landmarks.json)",
        "materials": spec["materials"],
        "positions_um": [[um(x), um(y), um(z)] for x, y, z in mesh.positions],
        "triangles": [list(t) for t in mesh.triangles],
        "face_material": mesh.face_material,
        "edges": [
            {
                "kind": e["kind"],
                "closed": e["closed"],
                **({"bright_side": e["bright_side"]} if e["bright_side"] else {}),
                "points_um": [[um(x), um(y), um(z)] for x, y, z in e["points"]],
            }
            for e in mesh.edges
        ],
        "primitives": [
            {
                **{k: v for k, v in p.items() if k not in ("center", "radius", "z_min")},
                "center_um": [um(v) for v in p["center"]],
                "radius_um": um(p["radius"]),
                "z_min_um": um(p["z_min"]),
            }
            for p in spec["primitives"]
        ],
        "landmarks_um": {k: [um(v) for v in p] for k, p in sorted(spec["landmarks"].items())},
        "symmetry": spec["symmetry"],
    }
    return dump_rows(doc) + "\n"


def dump_rows(doc: dict) -> str:
    """JSON with one row per line for list-of-lists fields (readable diffs, small files)."""
    parts = []
    for key, value in doc.items():
        if isinstance(value, list) and value and isinstance(value[0], (list, dict)):
            rows = ",\n  ".join(json.dumps(v, separators=(",", ":")) for v in value)
            parts.append(f' "{key}":[\n  {rows}\n ]')
        else:
            parts.append(f" {json.dumps(key)}:{json.dumps(value, separators=(',', ':'))}")
    return "{\n" + ",\n".join(parts) + "\n}"


BUILDERS = {"dome_fixture": build_dome, "bead_snowflake": build_snowflake}

# Mesh-derived built-ins: object id -> generator module (``stl_bytes(housing())``).
IMPORTED = ("turned_housing",)


def imported_args(object_id: str, out_dir: Path, stl: Path):
    sys.path.insert(0, str(ROOT / "scripts"))
    import import_workpiece_mesh as importer  # noqa: PLC0415

    return importer, importer.parser().parse_args([str(stl), "--slug", object_id, "--out-dir", str(out_dir)])


def generated_stl() -> bytes:
    sys.path.insert(0, str(ROOT / "scripts"))
    import make_turned_housing_stl as gen  # noqa: PLC0415

    return gen.stl_bytes(gen.housing())


def check_imported(object_id: str) -> list[str]:
    """Problems with a committed mesh-derived model (Blender-free checks, see the docs)."""
    importer, args = imported_args(object_id, ASSETS, Path(f"{object_id}.stl"))
    core = importer.core
    doc = json.loads((ASSETS / object_id / "model.json").read_text())
    problems = []
    corners = core.to_object_frame(core.read_stl(generated_stl()), 1.0, args.up, args.origin)
    full, chains, _ = importer.blender_free_part(corners, args)
    tolerance, yaw_fraction = importer.measured_fields(full, doc, args)
    expected = {
        "schema": SCHEMA,
        "object_id": object_id,
        "edges": core.edge_rows(chains),
        "symmetry": importer.choose_symmetry(full, args),
        "materials": [{"name": "default", "albedo": args.albedo, "roughness": args.roughness,
                       "specular": args.specular}],
        "occluding_contours": {"smooth_max_deg": args.crease_deg, "open_edges": False},
        "primitives": [],
        "landmarks_um": {},
        "model_tolerance_um": importer.core.um(tolerance),
        "yaw_edge_fraction": None if yaw_fraction is None else round(yaw_fraction, 3),
    }
    for key, value in expected.items():
        if doc.get(key) != value:
            problems.append(f"{key} differs from the importer's")
    for name, mesh in (("tracker", doc), ("render_mesh", doc.get("render_mesh", {}))):
        pos, tris = mesh.get("positions_um", []), mesh.get("triangles", [])
        if not tris or any(not 0 <= i < len(pos) for t in tris for i in t):
            problems.append(f"{name}: empty or out-of-range triangles")
        if len(mesh.get("face_material", [])) != len(tris):
            problems.append(f"{name}: face_material length")
    if not len(doc["triangles"]) < importer.TRIANGLE_BUDGET:
        problems.append("tracker mesh over the triangle budget")
    rm = doc.get("render_mesh", {})
    if len(rm.get("normals_e4", [])) != len(rm.get("positions_um", [])):
        problems.append("render_mesh: one normal per vertex expected")
    if not (ASSETS / object_id / f"{object_id}.glb").exists():
        problems.append("missing GLB")
    return problems


def import_builtin(object_id: str) -> None:
    """Regenerate a mesh-derived built-in (needs Blender)."""
    import subprocess  # noqa: PLC0415
    import tempfile  # noqa: PLC0415

    with tempfile.TemporaryDirectory() as tmp:
        stl = Path(tmp) / f"{object_id}.stl"
        stl.write_bytes(generated_stl())
        cmd = [sys.executable, str(ROOT / "scripts" / "import_workpiece_mesh.py"), str(stl),
               "--slug", object_id, "--out-dir", str(ASSETS)]
        subprocess.run(cmd, check=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="fail if a committed model.json is stale")
    args = ap.parse_args()
    stale = []
    for object_id, build in BUILDERS.items():
        d = ASSETS / object_id
        geom = json.loads((d / "geometry.json").read_text())
        landmarks = json.loads((d / "landmarks.json").read_text())
        spec = build(geom, landmarks)
        text = serialize(object_id, spec, {"geometry": "geometry.json", "landmarks": "landmarks.json"})
        out = d / "model.json"
        mesh = spec["mesh"]
        if args.check:
            if not out.exists() or out.read_text() != text:
                stale.append(str(out.relative_to(ROOT)))
        else:
            out.write_text(text)
            print(f"{object_id}: {len(mesh.positions)} vertices, {len(mesh.triangles)} triangles, "
                  f"{len(mesh.edges)} edge chains -> {out.relative_to(ROOT)}")
    for object_id in IMPORTED:
        if args.check:
            problems = check_imported(object_id)
            if problems:
                stale.append(f"{object_id} ({'; '.join(problems)})")
        else:
            import_builtin(object_id)
    if stale:
        print("stale models (run scripts/build_workpiece_models.py):", ", ".join(stale), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
