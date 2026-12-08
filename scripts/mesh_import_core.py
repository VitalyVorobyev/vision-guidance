"""Blender-free core of the workpiece mesh importer (G7, ADR 0016).

Standard-library Python only, deterministic (no hashing of floats into unordered sets, no
randomness), in millimetres. ``scripts/import_workpiece_mesh.py`` runs it inside Blender, which
only loads GLB files and decimates; everything here also runs in plain Python, so CI checks
the parts of a committed model that do not depend on Blender
(``scripts/build_workpiece_models.py --check``).

Pipeline pieces:

* :func:`read_stl` (binary or ASCII) and :func:`to_object_frame` (scale, up axis, origin);
* :func:`weld` (merge vertices within a tolerance), :func:`repair_t_junctions` (split the
  edges of hairline cracks between separately tessellated faces at the vertices of the other
  side) and :func:`clean` (degenerate and duplicated triangles, unused vertices);
* :func:`crease_chains`: sharp edges by dihedral angle on the cleaned full-resolution mesh,
  chained, short fragments dropped, simplified, bounded, the support-contact outline left out;
* :func:`estimate_symmetry`: cyclic order about +Z by a robust point-to-surface test;
* :func:`smooth_normals`: per-vertex normals split at creases (the render mesh);
* :func:`model_document` / :func:`write_glb`: the ``vg-object-model/1`` file and a Y-up GLB.
"""

from __future__ import annotations

import json
import math
import struct
from collections import defaultdict

Vec = tuple[float, float, float]
Tri = tuple[int, int, int]

SCHEMA = "vg-object-model/1"

# --------------------------------------------------------------------------- vector helpers


def sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def scale(a: Vec, s: float) -> Vec:
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a: Vec) -> float:
    return math.sqrt(dot(a, a))


def unit(a: Vec) -> Vec:
    n = norm(a)
    return (0.0, 0.0, 0.0) if n == 0.0 else (a[0] / n, a[1] / n, a[2] / n)


def face_normal(p: list[Vec], t: Tri) -> Vec:
    """Area-weighted normal (twice the area, not normalised)."""
    a, b, c = p[t[0]], p[t[1]], p[t[2]]
    return cross(sub(b, a), sub(c, a))


# --------------------------------------------------------------------------- input


def read_stl(data: bytes) -> list[Vec]:
    """Triangle corners (three per triangle) of a binary or ASCII STL."""
    if len(data) >= 84:
        n = struct.unpack_from("<I", data, 80)[0]
        if len(data) == 84 + 50 * n:
            out: list[Vec] = []
            for i in range(n):
                v = struct.unpack_from("<9f", data, 84 + 50 * i + 12)
                out += [(v[0], v[1], v[2]), (v[3], v[4], v[5]), (v[6], v[7], v[8])]
            return out
    out = []
    for line in data.decode("ascii", errors="replace").splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[0] == "vertex":
            out.append((float(parts[1]), float(parts[2]), float(parts[3])))
    if not out or len(out) % 3:
        raise ValueError("not a readable STL file")
    return out


# Rotations taking the named source up axis to +Z (right-handed).
UP_AXES = {
    "+z": lambda p: (p[0], p[1], p[2]),
    "-z": lambda p: (p[0], -p[1], -p[2]),
    "+y": lambda p: (p[0], -p[2], p[1]),  # glTF: object (x, y, z) = (x, -z, y)
    "-y": lambda p: (p[0], p[2], -p[1]),
    "+x": lambda p: (-p[2], p[1], p[0]),
    "-x": lambda p: (p[2], p[1], -p[0]),
}


def to_object_frame(corners: list[Vec], unit_scale: float, up: str, origin: str) -> list[Vec]:
    """Scale to millimetres, rotate ``up`` to +Z, and optionally move the origin to the centre
    of the underside (``origin="underside"``: bounding-box centre in x, y; lowest z)."""
    rot = UP_AXES[up]
    pts = [scale(rot(p), unit_scale) for p in corners]
    if origin == "underside":
        lo = [min(p[k] for p in pts) for k in range(3)]
        hi = [max(p[k] for p in pts) for k in range(3)]
        o = (0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]), lo[2])
        pts = [sub(p, o) for p in pts]
    elif origin != "keep":
        raise ValueError(f"unknown origin mode {origin}")
    return pts


# --------------------------------------------------------------------------- clean-up


def weld(corners: list[Vec], tol: float) -> tuple[list[Vec], list[Tri]]:
    """Indexed mesh: corners within ``tol`` (mm) share a vertex (first one wins)."""
    exact: dict[Vec, int] = {}
    uniq: list[Vec] = []
    idx = []
    for c in corners:
        i = exact.get(c)
        if i is None:
            i = exact[c] = len(uniq)
            uniq.append(c)
        idx.append(i)
    # Merge distinct positions closer than tol through a grid of cell size tol.
    grid: dict[tuple[int, int, int], list[int]] = defaultdict(list)
    remap = list(range(len(uniq)))
    out: list[Vec] = []
    tol2 = tol * tol
    for i, p in enumerate(uniq):
        key = (math.floor(p[0] / tol), math.floor(p[1] / tol), math.floor(p[2] / tol))
        found = -1
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    for j in grid.get((key[0] + dx, key[1] + dy, key[2] + dz), ()):
                        q = out[j]
                        d = (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2
                        if d <= tol2 and (found < 0 or j < found):
                            found = j
        if found < 0:
            found = len(out)
            out.append(p)
            grid[key].append(found)
        remap[i] = found
    tris = [(remap[idx[3 * k]], remap[idx[3 * k + 1]], remap[idx[3 * k + 2]]) for k in range(len(idx) // 3)]
    return out, tris


def clean(positions: list[Vec], tris: list[Tri], min_area: float = 1e-9) -> tuple[list[Vec], list[Tri]]:
    """Drop triangles with a repeated vertex or (near-)zero area and duplicated triangles (the
    same three vertices in any order: the first is kept), then unused vertices."""
    seen: set[tuple[int, int, int]] = set()
    kept: list[Tri] = []
    for t in tris:
        if t[0] == t[1] or t[1] == t[2] or t[0] == t[2]:
            continue
        if 0.5 * norm(face_normal(positions, t)) <= min_area:
            continue
        key = tuple(sorted(t))
        if key in seen:
            continue
        seen.add(key)
        kept.append(t)
    used = sorted({i for t in kept for i in t})
    new_of = {old: new for new, old in enumerate(used)}
    return [positions[i] for i in used], [(new_of[a], new_of[b], new_of[c]) for a, b, c in kept]


def edge_faces(tris: list[Tri]) -> dict[tuple[int, int], list[int]]:
    """Undirected edge ``(min, max)`` → faces using it, in face order."""
    out: dict[tuple[int, int], list[int]] = defaultdict(list)
    for f, (a, b, c) in enumerate(tris):
        for u, v in ((a, b), (b, c), (c, a)):
            out[(u, v) if u < v else (v, u)].append(f)
    return out


def repair_t_junctions(positions: list[Vec], tris: list[Tri], tol: float, passes: int = 3) -> tuple[list[Vec], list[Tri]]:
    """Close hairline cracks: split every open (single-face) edge at the open-edge vertices
    lying within ``tol`` of its interior, so separately tessellated faces share their common
    edges. A triangle split on one edge becomes a fan from its opposite vertex; one split on
    several edges a fan from its centroid (a new vertex on its plane)."""
    positions = list(positions)
    cell = max(1.0, 20.0 * tol)
    for _ in range(passes):
        ef = edge_faces(tris)
        boundary = sorted(e for e, fs in ef.items() if len(fs) == 1)
        if not boundary:
            break
        bverts = sorted({v for e in boundary for v in e})
        grid: dict[tuple[int, int, int], list[int]] = defaultdict(list)
        for v in bverts:
            p = positions[v]
            grid[(math.floor(p[0] / cell), math.floor(p[1] / cell), math.floor(p[2] / cell))].append(v)
        splits: dict[tuple[int, int], list[tuple[float, int]]] = {}
        for u, v in boundary:
            a, b = positions[u], positions[v]
            d = sub(b, a)
            l2 = dot(d, d)
            if l2 <= 0.0:
                continue
            lo = [math.floor((min(a[k], b[k]) - tol) / cell) for k in range(3)]
            hi = [math.floor((max(a[k], b[k]) + tol) / cell) for k in range(3)]
            found = []
            for i in range(lo[0], hi[0] + 1):
                for j in range(lo[1], hi[1] + 1):
                    for k in range(lo[2], hi[2] + 1):
                        for w in grid.get((i, j, k), ()):
                            if w in (u, v):
                                continue
                            pw = sub(positions[w], a)
                            t = dot(pw, d) / l2
                            if t <= 1e-6 or t >= 1.0 - 1e-6:
                                continue
                            if norm(sub(pw, scale(d, t))) <= tol:
                                found.append((t, w))
            if found:
                splits[(u, v)] = sorted(found)
        if not splits:
            break
        new_tris: list[Tri] = []
        for t in tris:
            corners = list(t)
            loop: list[int] = []
            n_split = 0
            for k in range(3):
                u, v = corners[k], corners[(k + 1) % 3]
                loop.append(u)
                key = (u, v) if u < v else (v, u)
                s = splits.get(key)
                if s:
                    n_split += 1
                    seq = [w for _, w in s]
                    loop += seq if u < v else seq[::-1]
            if n_split == 0:
                new_tris.append(t)
            elif n_split == 1:
                # Fan from the corner opposite the split edge.
                apex_k = next(
                    k for k in range(3)
                    if (min(corners[(k + 1) % 3], corners[(k + 2) % 3]), max(corners[(k + 1) % 3], corners[(k + 2) % 3])) in splits
                )
                apex = corners[apex_k]
                i0 = loop.index(apex)
                ring = loop[i0:] + loop[:i0]
                for k in range(1, len(ring) - 1):
                    new_tris.append((apex, ring[k], ring[k + 1]))
            else:
                c = scale(add(add(positions[t[0]], positions[t[1]]), positions[t[2]]), 1.0 / 3.0)
                ci = len(positions)
                positions.append(c)
                for k in range(len(loop)):
                    new_tris.append((ci, loop[k], loop[(k + 1) % len(loop)]))
        tris = new_tris
    return positions, tris


def corner_angle_deg(positions: list[Vec], t: Tri, k: int) -> float:
    a, b, c = positions[t[k]], positions[t[(k + 1) % 3]], positions[t[(k + 2) % 3]]
    u, v = sub(b, a), sub(c, a)
    nu, nv = norm(u), norm(v)
    if nu == 0.0 or nv == 0.0:
        return 0.0
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(u, v) / (nu * nv)))))


def flip_caps(positions: list[Vec], tris: list[Tri], max_angle_deg: float = 170.0, passes: int = 8) -> list[Tri]:
    """Remove *caps*: sliver triangles with a corner near 180° (a vertex almost on the
    opposite edge), common along the seams of CAD exports. Their normals are numerically
    meaningless and would make random sharp edges. Each cap's long edge is flipped with the
    neighbour across it, which only re-triangulates the region (no vertex moves)."""
    tris = list(tris)
    for _ in range(passes):
        ef = edge_faces(tris)
        touched: set[int] = set()
        created: set[tuple[int, int]] = set()
        flips = 0
        for f, t in enumerate(tris):
            if f in touched:
                continue
            k = max(range(3), key=lambda i: corner_angle_deg(positions, t, i))
            if corner_angle_deg(positions, t, k) < max_angle_deg:
                continue
            w, u, v = t[k], t[(k + 1) % 3], t[(k + 2) % 3]
            fs = ef.get((min(u, v), max(u, v)), [])
            if len(fs) != 2:
                continue
            g = fs[0] if fs[1] == f else fs[1]
            if g in touched:
                continue
            x = next((i for i in tris[g] if i not in (u, v)), None)
            diagonal = (min(w, x), max(w, x))
            if x is None or x == w or diagonal in ef or diagonal in created:
                continue
            # f = (w, u, v) runs u→v; g runs v→u with apex x: the quad is u, x, v, w.
            new_a, new_b = (u, x, w), (x, v, w)
            na, nb = face_normal(positions, new_a), face_normal(positions, new_b)
            old = face_normal(positions, tris[g])
            if dot(na, old) <= 0.0 or dot(nb, old) <= 0.0:
                continue
            tris[f], tris[g] = new_a, new_b
            touched.update((f, g))
            created.add(diagonal)
            flips += 1
        if flips == 0:
            break
    return tris


def clean_mesh(corners: list[Vec], weld_tol: float, crack_tol: float) -> tuple[list[Vec], list[Tri]]:
    """Weld, clean, close cracks, flip caps, clean again: the full-resolution mesh the
    features come from."""
    pos, tris = weld(corners, weld_tol)
    pos, tris = clean(pos, tris)
    pos, tris = repair_t_junctions(pos, tris, crack_tol)
    pos, tris = clean(pos, tris)
    return clean(pos, flip_caps(pos, tris))


def mesh_stats(positions: list[Vec], tris: list[Tri]) -> dict:
    ef = edge_faces(tris)
    counts = defaultdict(int)
    for fs in ef.values():
        counts[min(len(fs), 3)] += 1
    return {
        "vertices": len(positions),
        "triangles": len(tris),
        "open_edges": counts[1],
        "manifold_edges": counts[2],
        "non_manifold_edges": counts[3],
    }


# --------------------------------------------------------------------------- feature edges


def dihedral_deg(positions: list[Vec], tris: list[Tri], f0: int, f1: int, u: int, v: int) -> float:
    """Angle between the normals of two faces sharing edge (u, v); a pair that runs the edge
    in the same direction (inconsistent winding) has one normal flipped first."""
    n0 = unit(face_normal(positions, tris[f0]))
    n1 = unit(face_normal(positions, tris[f1]))

    def runs_forward(t: Tri) -> bool:
        return any(t[k] == u and t[(k + 1) % 3] == v for k in range(3))

    if runs_forward(tris[f0]) == runs_forward(tris[f1]):
        n1 = scale(n1, -1.0)
    return math.degrees(math.acos(max(-1.0, min(1.0, dot(n0, n1)))))


def sharp_edges(
    positions: list[Vec],
    tris: list[Tri],
    crease_deg: float,
    contact_z: float,
    fold_deg: float = 150.0,
) -> list[tuple[int, int]]:
    """Edges that show as image edges, except the support-contact outline (both ends below
    ``contact_z``):

    * a manifold edge whose dihedral angle lies in ``(crease_deg, fold_deg]``: sharper
      *folds* (the faces nearly back to back) come from slivers and overlapping shells of
      CAD exports, not from creases of a solid;
    * an open edge (one face);
    * a non-manifold edge (three or more faces) on which some face has no partner within
      ``crease_deg`` (either orientation): where shells merely touch along a smooth seam,
      every face has one.
    """
    out = []
    for (u, v), fs in sorted(edge_faces(tris).items()):
        if positions[u][2] < contact_z and positions[v][2] < contact_z:
            continue
        if len(fs) == 2:
            if not crease_deg < dihedral_deg(positions, tris, fs[0], fs[1], u, v) <= fold_deg:
                continue
        elif len(fs) > 2:
            ns = [unit(face_normal(positions, tris[f])) for f in fs]
            cos_c = math.cos(math.radians(crease_deg))
            if all(any(abs(dot(a, b)) >= cos_c for j, b in enumerate(ns) if j != i) for i, a in enumerate(ns)):
                continue
        out.append((u, v))
    return out


def chain_edges(edges: list[tuple[int, int]]) -> list[tuple[list[int], bool]]:
    """Polylines through a set of edges: maximal paths between vertices whose degree is not
    2, then the remaining closed loops. Deterministic (sorted starts and neighbours)."""
    adj: dict[int, list[int]] = defaultdict(list)
    for u, v in edges:
        adj[u].append(v)
        adj[v].append(u)
    for k in adj:
        adj[k].sort()
    used: set[tuple[int, int]] = set()

    def take(u: int, v: int) -> bool:
        key = (u, v) if u < v else (v, u)
        if key in used:
            return False
        used.add(key)
        return True

    chains: list[tuple[list[int], bool]] = []
    for s in sorted(adj):
        if len(adj[s]) == 2:
            continue
        for n in adj[s]:
            if not take(s, n):
                continue
            path = [s, n]
            while len(adj[path[-1]]) == 2:
                a, b = adj[path[-1]]
                nxt = b if a == path[-2] else a
                if not take(path[-1], nxt):
                    break
                path.append(nxt)
            chains.append((path, False))
    for s in sorted(adj):
        for n in adj[s]:
            if not take(s, n):
                continue
            path = [s, n]
            while True:
                a, b = adj[path[-1]]
                nxt = b if a == path[-2] else a
                if not take(path[-1], nxt):
                    break
                if nxt == s:
                    break
                path.append(nxt)
            chains.append((path, True))
    return chains


def point_segment_distance(p: Vec, a: Vec, b: Vec) -> float:
    d = sub(b, a)
    l2 = dot(d, d)
    t = 0.0 if l2 == 0.0 else max(0.0, min(1.0, dot(sub(p, a), d) / l2))
    return norm(sub(p, add(a, scale(d, t))))


def simplify(points: list[Vec], tol: float) -> list[Vec]:
    """Douglas–Peucker simplification of an open polyline."""
    if len(points) < 3:
        return list(points)
    keep = [False] * len(points)
    keep[0] = keep[-1] = True
    stack = [(0, len(points) - 1)]
    while stack:
        i, j = stack.pop()
        best, best_k = -1.0, -1
        for k in range(i + 1, j):
            d = point_segment_distance(points[k], points[i], points[j])
            if d > best:
                best, best_k = d, k
        if best > tol:
            keep[best_k] = True
            stack += [(i, best_k), (best_k, j)]
    return [p for p, k in zip(points, keep) if k]


def simplify_closed(points: list[Vec], tol: float) -> list[Vec]:
    """Douglas–Peucker on a closed loop, split at its first point and the point farthest
    from it."""
    if len(points) < 4:
        return list(points)
    far = max(range(len(points)), key=lambda k: (norm(sub(points[k], points[0])), -k))
    a = simplify(points[: far + 1], tol)
    b = simplify(points[far:] + [points[0]], tol)
    return a[:-1] + b[:-1]


def polyline_length(points: list[Vec], closed: bool) -> float:
    n = len(points)
    total = sum(norm(sub(points[k + 1], points[k])) for k in range(n - 1))
    if closed and n > 2:
        total += norm(sub(points[0], points[-1]))
    return total


def crease_chains(
    positions: list[Vec],
    tris: list[Tri],
    crease_deg: float,
    contact_z: float,
    min_length: float,
    simplify_tol: float,
    max_chains: int,
    views: "ViewSet | None" = None,
    fold_deg: float = 150.0,
    min_separation: float = 0.0,
) -> list[dict]:
    """Tracking edge chains of the cleaned full-resolution mesh (see :func:`sharp_edges`):
    with ``views``, only edges that some view from above the support plane sees; chained,
    shorter than ``min_length`` dropped, simplified to ``simplify_tol``, at most
    ``max_chains`` (the longest), in a deterministic order. With ``min_separation``, a chain
    that runs within that distance of a longer kept one for half its length is dropped too:
    edges that close (a narrow chamfer's two creases, a fillet's) image as one blurred edge,
    and a 1-D normal search cannot tell which one it found."""
    edges = sharp_edges(positions, tris, crease_deg, contact_z, fold_deg)
    if views is not None:
        edges = [e for e in edges if views.edge_seen_from_above(positions[e[0]], positions[e[1]])]
    chains = []
    for path, closed in chain_edges(edges):
        pts = [positions[i] for i in path]
        length = polyline_length(pts, closed)
        if length < min_length:
            continue
        pts = simplify_closed(pts, simplify_tol) if closed else simplify(pts, simplify_tol)
        if closed and len(pts) < 3:
            continue
        chains.append({"kind": "crease", "closed": closed, "points": pts, "length": length})
    chains.sort(key=lambda c: (-round(c["length"], 6), [tuple(round(x, 6) for x in p) for p in c["points"][:2]]))
    chains = drop_duplicate_chains(chains, max(4.0 * simplify_tol, 0.1))
    if min_separation > 0.0:
        chains = drop_duplicate_chains(chains, min_separation, 0.5)
    return chains[:max_chains]


def drop_duplicate_chains(chains: list[dict], tol: float, coverage: float = 0.9) -> list[dict]:
    """Drop chains that run along an earlier (longer) one within ``tol`` for at least
    ``coverage`` of their length (by default coincident copies of a shell in the export)."""
    cell = max(1.0, tol)
    grid: dict[tuple[int, int, int], list[Vec]] = defaultdict(list)
    kept = []
    for c in chains:
        pts = c["points"] + ([c["points"][0]] if c["closed"] else [])
        samples = []
        for a, b in zip(pts, pts[1:]):
            n = max(1, int(norm(sub(b, a)) / 0.5))
            samples += [add(a, scale(sub(b, a), k / n)) for k in range(n)]

        def covered(q: Vec) -> bool:
            key = (math.floor(q[0] / cell), math.floor(q[1] / cell), math.floor(q[2] / cell))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        for r in grid.get((key[0] + dx, key[1] + dy, key[2] + dz), ()):
                            if norm(sub(q, r)) <= tol:
                                return True
            return False

        if samples and sum(1 for q in samples if covered(q)) >= coverage * len(samples):
            continue
        kept.append(c)
        for q in samples:
            grid[(math.floor(q[0] / cell), math.floor(q[1] / cell), math.floor(q[2] / cell))].append(q)
    return kept


# --------------------------------------------------------------------------- visibility


def sphere_directions(n: int) -> list[Vec]:
    """``n`` unit directions spread evenly over the sphere (Fibonacci lattice)."""
    golden = math.pi * (3.0 - math.sqrt(5.0))
    out = []
    for k in range(n):
        z = 1.0 - (2.0 * k + 1.0) / n
        r = math.sqrt(max(0.0, 1.0 - z * z))
        out.append((r * math.cos(golden * k), r * math.sin(golden * k), z))
    return out


class DepthView:
    """Orthographic depth buffer of a mesh seen from direction ``d`` (towards the viewer):
    per texel the largest ``w = p·d`` (the nearest surface). Triangles smaller than a texel
    are splatted at their centroid, so fine tessellation leaves no holes."""

    def __init__(self, positions: list[Vec], tris: list[Tri], d: Vec, texel: float) -> None:
        helper = (1.0, 0.0, 0.0) if abs(d[0]) < 0.9 else (0.0, 1.0, 0.0)
        u = unit(cross(helper, d))
        v = cross(d, u)
        self.u, self.v, self.d, self.texel = u, v, d, texel
        pu = [dot(p, u) for p in positions]
        pv = [dot(p, v) for p in positions]
        pw = [dot(p, d) for p in positions]
        self.u0, self.v0 = min(pu) - 2 * texel, min(pv) - 2 * texel
        self.nx = int((max(pu) - self.u0) / texel) + 3
        self.ny = int((max(pv) - self.v0) / texel) + 3
        nx, ny = self.nx, self.ny
        depth = [-math.inf] * (nx * ny)
        inv = 1.0 / texel
        u0, v0 = self.u0, self.v0
        for a, b, c in tris:
            xa, ya, wa = (pu[a] - u0) * inv - 0.5, (pv[a] - v0) * inv - 0.5, pw[a]
            xb, yb, wb = (pu[b] - u0) * inv - 0.5, (pv[b] - v0) * inv - 0.5, pw[b]
            xc, yc, wc = (pu[c] - u0) * inv - 0.5, (pv[c] - v0) * inv - 0.5, pw[c]
            i0 = max(0, math.ceil(min(xa, xb, xc)))
            i1 = min(nx - 1, math.floor(max(xa, xb, xc)))
            j0 = max(0, math.ceil(min(ya, yb, yc)))
            j1 = min(ny - 1, math.floor(max(ya, yb, yc)))
            area = (xb - xa) * (yc - ya) - (yb - ya) * (xc - xa)
            if i0 > i1 or j0 > j1 or abs(area) < 1e-12:
                # Sub-texel (or edge-on) triangle: splat its nearest depth at the centroid.
                i = min(nx - 1, max(0, round((xa + xb + xc) / 3.0)))
                j = min(ny - 1, max(0, round((ya + yb + yc) / 3.0)))
                w = max(wa, wb, wc)
                if w > depth[j * nx + i]:
                    depth[j * nx + i] = w
                continue
            s = 1.0 / area
            for j in range(j0, j1 + 1):
                row = j * nx
                for i in range(i0, i1 + 1):
                    l1 = ((xc - xb) * (j - yb) - (yc - yb) * (i - xb)) * s
                    l2 = ((xa - xc) * (j - yc) - (ya - yc) * (i - xc)) * s
                    l3 = 1.0 - l1 - l2
                    if l1 < -1e-9 or l2 < -1e-9 or l3 < -1e-9:
                        continue
                    w = l1 * wa + l2 * wb + l3 * wc
                    if w > depth[row + i]:
                        depth[row + i] = w
        self.depth = depth

    def sees(self, p: Vec, tol: float) -> bool:
        """Whether ``p`` is not hidden: some texel of its 3×3 neighbourhood holds no surface
        nearer than ``tol`` in front of it (liberal near silhouettes and on creases)."""
        i = round((dot(p, self.u) - self.u0) / self.texel - 0.5)
        j = round((dot(p, self.v) - self.v0) / self.texel - 0.5)
        w = dot(p, self.d) + tol
        nx, ny, depth = self.nx, self.ny, self.depth
        for jj in (j - 1, j, j + 1):
            if 0 <= jj < ny:
                for ii in (i - 1, i, i + 1):
                    if 0 <= ii < nx and depth[jj * nx + ii] <= w:
                        return True
        return False


class ViewSet:
    """Depth buffers of a mesh from ``count`` directions over the whole sphere, to find the
    parts no camera can see: internal faces (seen from no direction) and edges a camera
    above the support plane never sees (underside, inside)."""

    def __init__(self, positions: list[Vec], tris: list[Tri], count: int = 48, resolution: int = 320) -> None:
        lo = [min(p[k] for p in positions) for k in range(3)]
        hi = [max(p[k] for p in positions) for k in range(3)]
        size = max(hi[k] - lo[k] for k in range(3))
        self.texel = size / resolution
        self.tol = 2.0 * self.texel
        self.views = [DepthView(positions, tris, d, self.texel) for d in sphere_directions(count)]
        # From above the support: directions at least 5° over the horizon.
        self.upper = [v for v in self.views if v.d[2] >= math.sin(math.radians(5.0))]

    def point_seen(self, p: Vec, views: list[DepthView], prefer: Vec | None = None) -> bool:
        order = views if prefer is None else sorted(views, key=lambda v: -dot(v.d, prefer))
        return any(v.sees(p, self.tol) for v in order)

    def edge_seen_from_above(self, a: Vec, b: Vec) -> bool:
        """At least half of the points along the edge (every texel or so) are seen."""
        n = max(1, int(norm(sub(b, a)) / (2.0 * self.texel)))
        pts = [add(a, scale(sub(b, a), (k + 0.5) / n)) for k in range(n)]
        seen = sum(1 for p in pts if self.point_seen(p, self.upper))
        return 2 * seen >= len(pts)

    def visible_faces(self, positions: list[Vec], tris: list[Tri]) -> list[bool]:
        """Faces some direction sees (at the centroid or near a corner)."""
        out = []
        for t in tris:
            pa, pb, pc = (positions[i] for i in t)
            c = scale(add(add(pa, pb), pc), 1.0 / 3.0)
            n = face_normal(positions, t)
            pts = [c] + [add(scale(q, 0.8), scale(c, 0.2)) for q in (pa, pb, pc)]
            out.append(any(self.point_seen(p, self.views, n) for p in pts))
        return out


def drop_small_components(positions: list[Vec], tris: list[Tri], min_area_frac: float) -> tuple[list[Vec], list[Tri]]:
    """Remove connected pieces (faces joined through shared vertices) whose area is below
    ``min_area_frac`` of the total: specks and loose fragments that a few-thousand-triangle
    tracker mesh cannot hold and that do not shape its outline."""
    parent = list(range(len(positions)))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b, c in tris:
        for u, v in ((a, b), (b, c)):
            ru, rv = find(u), find(v)
            if ru != rv:
                parent[max(ru, rv)] = min(ru, rv)
    areas = [0.5 * norm(face_normal(positions, t)) for t in tris]
    by_root: dict[int, float] = defaultdict(float)
    for t, a in zip(tris, areas):
        by_root[find(t[0])] += a
    limit = min_area_frac * sum(areas)
    return clean(positions, [t for t in tris if by_root[find(t[0])] >= limit])


def drop_hidden_faces(positions: list[Vec], tris: list[Tri], views: ViewSet) -> tuple[list[Vec], list[Tri]]:
    """Remove the faces no direction sees (internal shells, faces buried in other shells)."""
    keep = views.visible_faces(positions, tris)
    return clean(positions, [t for t, k in zip(tris, keep) if k])


# --------------------------------------------------------------------------- symmetry


def closest_point_triangle(p: Vec, a: Vec, b: Vec, c: Vec) -> Vec:
    """Closest point to ``p`` on triangle abc (Ericson, Real-Time Collision Detection 5.1.5)."""
    ab, ac, ap = sub(b, a), sub(c, a), sub(p, a)
    d1, d2 = dot(ab, ap), dot(ac, ap)
    if d1 <= 0.0 and d2 <= 0.0:
        return a
    bp = sub(p, b)
    d3, d4 = dot(ab, bp), dot(ac, bp)
    if d3 >= 0.0 and d4 <= d3:
        return b
    vc = d1 * d4 - d3 * d2
    if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
        return add(a, scale(ab, d1 / (d1 - d3)))
    cp = sub(p, c)
    d5, d6 = dot(ab, cp), dot(ac, cp)
    if d6 >= 0.0 and d5 <= d6:
        return c
    vb = d5 * d2 - d1 * d6
    if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
        return add(a, scale(ac, d2 / (d2 - d6)))
    va = d3 * d6 - d5 * d4
    if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
        return add(b, scale(sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))))
    denom = 1.0 / (va + vb + vc)
    return add(a, add(scale(ab, vb * denom), scale(ac, vc * denom)))


class SurfaceIndex:
    """Uniform grid over triangles for "is this point within ``tol`` of the surface?"."""

    def __init__(self, positions: list[Vec], tris: list[Tri], tol: float, cell: float) -> None:
        self.p, self.t, self.tol, self.cell = positions, tris, tol, cell
        self.grid: dict[tuple[int, int, int], list[int]] = defaultdict(list)
        for f, t in enumerate(tris):
            pts = [positions[i] for i in t]
            lo = [math.floor((min(q[k] for q in pts) - tol) / cell) for k in range(3)]
            hi = [math.floor((max(q[k] for q in pts) + tol) / cell) for k in range(3)]
            for i in range(lo[0], hi[0] + 1):
                for j in range(lo[1], hi[1] + 1):
                    for k in range(lo[2], hi[2] + 1):
                        self.grid[(i, j, k)].append(f)

    def near(self, q: Vec) -> bool:
        key = (math.floor(q[0] / self.cell), math.floor(q[1] / self.cell), math.floor(q[2] / self.cell))
        tol2 = self.tol * self.tol
        for f in self.grid.get(key, ()):
            a, b, c = (self.p[i] for i in self.t[f])
            x = closest_point_triangle(q, a, b, c)
            if (x[0] - q[0]) ** 2 + (x[1] - q[1]) ** 2 + (x[2] - q[2]) ** 2 <= tol2:
                return True
        return False


def surface_samples(positions: list[Vec], tris: list[Tri], count: int) -> list[Vec]:
    """About ``count`` points spread over the surface by area (deterministic: a point at the
    centroid of every triangle whose accumulated area crosses a multiple of the step)."""
    areas = [0.5 * norm(face_normal(positions, t)) for t in tris]
    total = sum(areas)
    if total <= 0.0:
        return []
    step = total / count
    out = []
    acc = 0.5 * step
    for t, a in zip(tris, areas):
        acc += a
        while acc >= step:
            acc -= step
            p = [positions[i] for i in t]
            out.append(scale(add(add(p[0], p[1]), p[2]), 1.0 / 3.0))
    return out


def edge_samples(positions: list[Vec], edges: list[tuple[int, int]], spacing: float, count: int) -> list[Vec]:
    out = []
    for u, v in edges:
        a, b = positions[u], positions[v]
        n = max(1, int(norm(sub(b, a)) / spacing))
        out += [add(a, scale(sub(b, a), (k + 0.5) / n)) for k in range(n)]
    if len(out) > count:
        stride = len(out) / count
        out = [out[int(k * stride)] for k in range(count)]
    return out


def surface_distance(index: "SurfaceIndex", q: Vec, cap: float) -> float:
    """Distance from ``q`` to the surface of ``index``, at most ``cap`` (searches the grid
    cells within ``cap``)."""
    cell = index.cell
    key = [math.floor(q[k] / cell) for k in range(3)]
    reach = math.ceil(cap / cell)
    best2 = cap * cap
    for i in range(key[0] - reach, key[0] + reach + 1):
        for j in range(key[1] - reach, key[1] + reach + 1):
            for k in range(key[2] - reach, key[2] + reach + 1):
                for f in index.grid.get((i, j, k), ()):
                    a, b, c = (index.p[x] for x in index.t[f])
                    x = closest_point_triangle(q, a, b, c)
                    best2 = min(best2, (x[0] - q[0]) ** 2 + (x[1] - q[1]) ** 2 + (x[2] - q[2]) ** 2)
    return math.sqrt(best2)


def model_tolerance(
    full: tuple[list[Vec], list[Tri]],
    tracker: tuple[list[Vec], list[Tri]],
    chain_tol: float,
    count: int = 2000,
    cap: float = 1.0,
) -> float:
    """The model's own expected fit error (mm): how far the tracker model departs from the
    source surface. The RMS of the two-sided surface distance between the tracker mesh (whose
    occluding contours the tracker samples, and whose depth decides which edges are visible)
    and the cleaned full-resolution mesh (area-weighted samples on each, distances capped at
    ``cap``: a detail the decimation removed is an outlier for the tracker, not a bias),
    combined in quadrature with the RMS of a uniform deviation within the chain simplification
    tolerance (``chain_tol / sqrt(3)``). Deterministic."""
    def one_way(src: tuple[list[Vec], list[Tri]], dst: tuple[list[Vec], list[Tri]]) -> list[float]:
        pos, tris = dst
        tris = [t for t in tris if norm(face_normal(pos, t)) > 1e-12]
        index = SurfaceIndex(pos, tris, 0.0, max(2.0 * cap, 1.0))
        return [surface_distance(index, q, cap) for q in surface_samples(*src, count)]

    d = one_way(tracker, full) + one_way(full, tracker)
    if not d:
        return chain_tol / math.sqrt(3.0)
    return math.sqrt(sum(x * x for x in d) / len(d) + chain_tol * chain_tol / 3.0)


def yaw_edge_fraction(chains: list[dict], turn_deg: float = 5.0, tol: float = 0.5) -> float | None:
    """How well the crease chains pin the part's yaw about +Z: the fraction of chain length
    that lands farther than ``tol`` from every chain when the part turns by ``+turn_deg`` and
    by ``-turn_deg``. A body of revolution scores 0 (its circles slide along themselves), a
    part whose edges all turn off themselves 1. ``None`` without chains."""
    samples, weights = [], []
    for c in chains:
        pts = c["points"] + ([c["points"][0]] if c["closed"] else [])
        for a, b in zip(pts, pts[1:]):
            n = max(1, int(norm(sub(b, a)) / 0.25))
            samples += [add(a, scale(sub(b, a), k / n)) for k in range(n)]
            weights += [norm(sub(b, a)) / n] * n
    if not samples or sum(weights) <= 0.0:
        return None
    cell = max(1.0, tol)
    grid: dict[tuple[int, int, int], list[Vec]] = defaultdict(list)
    for q in samples:
        grid[(math.floor(q[0] / cell), math.floor(q[1] / cell), math.floor(q[2] / cell))].append(q)

    def near(q: Vec) -> bool:
        key = (math.floor(q[0] / cell), math.floor(q[1] / cell), math.floor(q[2] / cell))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    for r in grid.get((key[0] + dx, key[1] + dy, key[2] + dz), ()):
                        if norm(sub(q, r)) <= tol:
                            return True
        return False

    moved = 0.0
    for p, w in zip(samples, weights):
        hits = 0
        for sign in (1.0, -1.0):
            a = math.radians(turn_deg) * sign
            ca, sa = math.cos(a), math.sin(a)
            hits += near((ca * p[0] - sa * p[1], sa * p[0] + ca * p[1], p[2]))
        if hits == 0:
            moved += w
    return moved / sum(weights)


def estimate_symmetry(
    positions: list[Vec],
    tris: list[Tri],
    crease_deg: float,
    max_order: int = 24,
    tol: float | None = None,
    outlier_frac: float = 0.002,
) -> tuple[dict, list[int]]:
    """Cyclic symmetry about the object +Z axis.

    Samples the surface (by area) and its sharp edges (where asymmetric details show), turns
    them by ``360°/n`` and counts the samples farther than ``tol`` from the surface: order
    ``n`` holds when at most ``outlier_frac`` of them (and at most 2) are. Returns the
    ``symmetry`` value of the model file (the largest order that holds, or none) and every
    order that held (a body of revolution passes all of them).
    """
    lo = [min(p[k] for p in positions) for k in range(3)]
    hi = [max(p[k] for p in positions) for k in range(3)]
    size = max(hi[k] - lo[k] for k in range(3))
    if tol is None:
        tol = max(0.1, 1.5e-3 * size)
    index = SurfaceIndex(positions, tris, tol, max(4.0 * tol, size / 64.0))
    samples = surface_samples(positions, tris, 3000)
    samples += edge_samples(positions, sharp_edges(positions, tris, crease_deg, -math.inf), 1.0, 3000)
    # Interleave deterministically so an early exit sees every region.
    order_idx = sorted(range(len(samples)), key=lambda k: ((k * 2654435761) % 4294967296, k))
    samples = [samples[k] for k in order_idx]
    limit = max(2, int(outlier_frac * len(samples)))
    held = []
    for n in range(2, max_order + 1):
        a = 2.0 * math.pi / n
        c, s = math.cos(a), math.sin(a)
        bad = 0
        for p in samples:
            q = (c * p[0] - s * p[1], s * p[0] + c * p[1], p[2])
            if not index.near(q):
                bad += 1
                if bad > limit:
                    break
        if bad <= limit:
            held.append(n)
    if not held:
        return {"type": "none", "near_cyclic": None}, held
    return {"type": "cyclic", "n": max(held)}, held


# --------------------------------------------------------------------------- normals


def smooth_normals(positions: list[Vec], tris: list[Tri], crease_deg: float) -> tuple[list[Vec], list[Vec], list[Tri]]:
    """Split vertices at creases and give each copy the area-weighted normal of the faces
    around it that are joined across smooth edges (dihedral at most ``crease_deg``). Returns
    ``(positions, unit normals, triangles)`` of the split mesh."""
    ef = edge_faces(tris)
    fn = [face_normal(positions, t) for t in tris]
    smooth = set()
    for (u, v), fs in ef.items():
        if len(fs) == 2 and dihedral_deg(positions, tris, fs[0], fs[1], u, v) <= crease_deg:
            smooth.add((u, v))
    vfaces: dict[int, list[int]] = defaultdict(list)
    for f, t in enumerate(tris):
        for v in t:
            vfaces[v].append(f)
    corner_vertex: dict[tuple[int, int], int] = {}
    out_p: list[Vec] = []
    out_n: list[Vec] = []
    for v in range(len(positions)):
        faces = vfaces.get(v, [])
        parent = {f: f for f in faces}

        def find(f: int) -> int:
            while parent[f] != f:
                parent[f] = parent[parent[f]]
                f = parent[f]
            return f

        # Faces around v that share a smooth edge (v, w) belong to one wedge.
        by_edge: dict[int, list[int]] = defaultdict(list)
        for f in faces:
            for w in tris[f]:
                if w != v:
                    by_edge[w].append(f)
        for w, fs in sorted(by_edge.items()):
            key = (v, w) if v < w else (w, v)
            if key in smooth and len(fs) == 2:
                ra, rb = find(fs[0]), find(fs[1])
                if ra != rb:
                    parent[max(ra, rb)] = min(ra, rb)
        wedges: dict[int, list[int]] = defaultdict(list)
        for f in faces:
            wedges[find(f)].append(f)
        for root in sorted(wedges):
            fs = wedges[root]
            n = (0.0, 0.0, 0.0)
            for f in fs:
                n = add(n, fn[f])
            idx = len(out_p)
            out_p.append(positions[v])
            out_n.append(unit(n))
            for f in fs:
                corner_vertex[(f, v)] = idx
    out_t = [tuple(corner_vertex[(f, v)] for v in t) for f, t in enumerate(tris)]
    return out_p, out_n, out_t  # type: ignore[return-value]


# --------------------------------------------------------------------------- output


def um(v: float) -> int:
    """Millimetres to integer micrometres."""
    return int(round(v * 1000.0))


def _rows(key: str, rows: list, indent: str) -> str:
    if not rows:
        return f'{indent}"{key}":[]'
    body = f",\n{indent} ".join(json.dumps(r, separators=(",", ":")) for r in rows)
    return f'{indent}"{key}":[\n{indent} {body}\n{indent}]'


def dump_document(doc: dict) -> str:
    """JSON with one row per line for list-of-lists fields, recursing into nested objects
    whose values are such lists (readable diffs; the layout of the built-in models)."""

    def is_rows(v) -> bool:
        return isinstance(v, list) and bool(v) and isinstance(v[0], (list, dict))

    def obj(d: dict, indent: str) -> str:
        parts = []
        for k, v in d.items():
            if is_rows(v):
                parts.append(_rows(k, v, indent))
            elif isinstance(v, dict) and any(is_rows(x) for x in v.values()):
                parts.append(f'{indent}"{k}":{{\n{obj(v, indent + " ")}\n{indent}}}')
            else:
                parts.append(f"{indent}{json.dumps(k)}:{json.dumps(v, separators=(',', ':'))}")
        return ",\n".join(parts)

    return "{\n" + obj(doc, " ") + "\n}\n"


def edge_rows(chains: list[dict]) -> list[dict]:
    """The ``edges`` field of a model document."""
    return [
        {"kind": c["kind"], "closed": c["closed"], "points_um": [[um(x), um(y), um(z)] for x, y, z in c["points"]]}
        for c in chains
    ]


def model_document(
    slug: str,
    material: dict,
    tracker: tuple[list[Vec], list[Tri]],
    chains: list[dict],
    symmetry: dict,
    contour_smooth_deg: float,
    render: tuple[list[Vec], list[Vec], list[Tri]],
    tolerance_mm: float | None = None,
    yaw_fraction: float | None = None,
) -> dict:
    """The ``vg-object-model/1`` document of an imported mesh (no provenance fields)."""
    tp, tt = tracker
    rp, rn, rt = render
    doc = {
        "schema": SCHEMA,
        "object_id": slug,
        "units": "um",
        "frame": "object frame: origin at the centre of the underside, +Z up",
        "materials": [material],
        "positions_um": [[um(x), um(y), um(z)] for x, y, z in tp],
        "triangles": [list(t) for t in tt],
        "face_material": [0] * len(tt),
        "edges": edge_rows(chains),
        "primitives": [],
        "landmarks_um": {},
        "symmetry": symmetry,
        # Open edges of an imported tracker mesh are repair leftovers and the seams of removed
        # hidden faces, not outlines; genuine boundaries are crease chains already.
        "occluding_contours": {"smooth_max_deg": contour_smooth_deg, "open_edges": False},
        "render_mesh": {
            "positions_um": [[um(x), um(y), um(z)] for x, y, z in rp],
            "normals_e4": [[int(round(c * 1e4)) for c in n] for n in rn],
            "triangles": [list(t) for t in rt],
            "face_material": [0] * len(rt),
        },
    }
    if tolerance_mm is not None:
        doc["model_tolerance_um"] = um(tolerance_mm)
    if yaw_fraction is not None:
        doc["yaw_edge_fraction"] = round(yaw_fraction, 3)
    return doc


def write_glb(positions_um: list[list[int]], normals_e4: list[list[int]], tris: list[list[int]], base_color: list[float], roughness: float) -> bytes:
    """A minimal glTF 2.0 binary of one mesh in metres, Y-up (``glb = (x, z, -y)`` in
    object coordinates, as ``ObjectModel::object_se3_glb`` assumes). No generator or
    provenance strings."""
    pos = [(p[0] * 1e-6, p[2] * 1e-6, -p[1] * 1e-6) for p in positions_um]
    nrm = [unit((n[0] * 1e-4, n[2] * 1e-4, -n[1] * 1e-4)) for n in normals_e4]
    pos_b = b"".join(struct.pack("<3f", *p) for p in pos)
    nrm_b = b"".join(struct.pack("<3f", *n) for n in nrm)
    idx_b = b"".join(struct.pack("<3I", *t) for t in tris)
    # min/max of the float32 values actually stored.
    stored = [struct.unpack("<3f", pos_b[12 * k : 12 * k + 12]) for k in range(len(pos))]
    lo = [min(p[k] for p in stored) for k in range(3)]
    hi = [max(p[k] for p in stored) for k in range(3)]
    binary = pos_b + nrm_b + idx_b
    gltf = {
        "asset": {"version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1}, "indices": 2, "material": 0}]}],
        "materials": [
            {"pbrMetallicRoughness": {"baseColorFactor": base_color, "metallicFactor": 0.0, "roughnessFactor": roughness}}
        ],
        "buffers": [{"byteLength": len(binary)}],
        "bufferViews": [
            {"buffer": 0, "byteOffset": 0, "byteLength": len(pos_b), "target": 34962},
            {"buffer": 0, "byteOffset": len(pos_b), "byteLength": len(nrm_b), "target": 34962},
            {"buffer": 0, "byteOffset": len(pos_b) + len(nrm_b), "byteLength": len(idx_b), "target": 34963},
        ],
        "accessors": [
            {"bufferView": 0, "componentType": 5126, "count": len(pos), "type": "VEC3", "min": lo, "max": hi},
            {"bufferView": 1, "componentType": 5126, "count": len(nrm), "type": "VEC3"},
            {"bufferView": 2, "componentType": 5125, "count": 3 * len(tris), "type": "SCALAR"},
        ],
    }
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    binary += b"\0" * (-len(binary) % 4)
    total = 12 + 8 + len(js) + 8 + len(binary)
    return (
        struct.pack("<4sII", b"glTF", 2, total)
        + struct.pack("<I4s", len(js), b"JSON")
        + js
        + struct.pack("<I4s", len(binary), b"BIN\0")
        + binary
    )
