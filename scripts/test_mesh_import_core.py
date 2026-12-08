#!/usr/bin/env python3
"""Unit tests of the Blender-free mesh importer core (``scripts/mesh_import_core.py``).

Run: ``python3 -m unittest discover -s scripts -p 'test_*.py'`` (standard library only).
"""

from __future__ import annotations

import json
import math
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import mesh_import_core as core  # noqa: E402


def box_corners(lo, hi):
    """Triangle corners of an axis-aligned box, outward faces."""
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    quads = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    out = []
    for a, b, c, d in quads:
        out += [v[a], v[b], v[c], v[a], v[c], v[d]]
    return out


def cylinder_corners(r, h, n):
    """Closed cylinder on z = 0, ``n`` sides."""
    out = []
    ring = [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    for k in range(n):
        (xa, ya), (xb, yb) = ring[k], ring[(k + 1) % n]
        out += [(xa, ya, 0.0), (xb, yb, 0.0), (xb, yb, h), (xa, ya, 0.0), (xb, yb, h), (xa, ya, h)]
        out += [(0.0, 0.0, h), (xa, ya, h), (xb, yb, h)]
        out += [(0.0, 0.0, 0.0), (xb, yb, 0.0), (xa, ya, 0.0)]
    return out


def binary_stl(corners):
    body = b"".join(
        struct.pack("<12fH", 0.0, 0.0, 0.0, *corners[i], *corners[i + 1], *corners[i + 2], 0)
        for i in range(0, len(corners), 3)
    )
    return b"\0" * 80 + struct.pack("<I", len(corners) // 3) + body


class StlAndFrame(unittest.TestCase):
    def test_binary_and_ascii_stl_read_the_same_corners(self):
        corners = box_corners((0, 0, 0), (1, 2, 3))
        self.assertEqual(core.read_stl(binary_stl(corners)), [tuple(map(float, c)) for c in corners])
        ascii_lines = ["solid s"]
        for i in range(0, len(corners), 3):
            ascii_lines += ["facet normal 0 0 0", "outer loop"]
            ascii_lines += [f"vertex {x} {y} {z}" for x, y, z in corners[i : i + 3]]
            ascii_lines += ["endloop", "endfacet"]
        ascii_lines.append("endsolid s")
        self.assertEqual(core.read_stl("\n".join(ascii_lines).encode()), core.read_stl(binary_stl(corners)))
        with self.assertRaises(ValueError):
            core.read_stl(b"not an stl")

    def test_up_axis_and_underside_origin(self):
        # A Y-up box (glTF convention) 10 high along +Y, 20 deep along Z.
        pts = core.to_object_frame(box_corners((0, 5, 0), (4, 15, 20)), 2.0, "+y", "underside")
        lo = [min(p[k] for p in pts) for k in range(3)]
        hi = [max(p[k] for p in pts) for k in range(3)]
        self.assertEqual(lo[2], 0.0)
        self.assertAlmostEqual(hi[2], 20.0)  # height 10 × scale 2
        self.assertAlmostEqual(lo[0] + hi[0], 0.0)
        self.assertAlmostEqual(lo[1] + hi[1], 0.0)
        self.assertAlmostEqual(hi[1] - lo[1], 40.0)


class CleanUp(unittest.TestCase):
    def test_weld_and_clean_make_a_closed_box_from_a_triangle_soup(self):
        corners = box_corners((0, 0, 0), (10, 10, 10))
        # Duplicate a triangle and add a degenerate one, as exports do.
        corners += corners[:3] + [(1.0, 1.0, 10.0), (2.0, 2.0, 10.0), (3.0, 3.0, 10.0)]
        pos, tris = core.clean_mesh(corners, 1e-3, 0.05)
        stats = core.mesh_stats(pos, tris)
        self.assertEqual((stats["vertices"], stats["triangles"]), (8, 12))
        self.assertEqual((stats["open_edges"], stats["non_manifold_edges"]), (0, 0))

    def test_t_junction_crack_is_closed(self):
        # Two quads side by side; the right one has an extra vertex on the shared edge.
        left = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 0, 0), (1, 1, 0), (0, 1, 0)]
        right = [(1, 0, 0), (2, 0, 0), (1, 0.5, 0), (1, 0.5, 0), (2, 0, 0), (2, 1, 0), (1, 0.5, 0), (2, 1, 0), (1, 1, 0)]
        pos, tris = core.weld([tuple(map(float, p)) for p in left + right], 1e-6)
        before = core.mesh_stats(pos, tris)["open_edges"]
        pos, tris = core.repair_t_junctions(pos, tris, 0.01)
        after = core.mesh_stats(pos, tris)["open_edges"]
        self.assertEqual(before, 9)  # outline (6) and the shared edge, open on both sides (3)
        self.assertEqual(after, 6)  # only the outline of the 2 × 1 rectangle

    def test_cap_triangle_is_flipped_away(self):
        # A square split through a vertex that sits almost on the diagonal: a cap (≈180°).
        pts = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0), (0.5, 0.5001, 0.0)]
        tris = [(0, 1, 4), (1, 2, 4), (4, 2, 3), (0, 4, 3)]
        flipped = core.flip_caps(pts, tris)
        worst = max(core.corner_angle_deg(pts, t, k) for t in flipped for k in range(3))
        self.assertLess(worst, 170.0)
        area = sum(0.5 * core.norm(core.face_normal(pts, t)) for t in flipped)
        self.assertAlmostEqual(area, 1.0)

    def test_hidden_inner_shell_is_dropped(self):
        outer = box_corners((-10, -10, 0), (10, 10, 20))
        inner = box_corners((-3, -3, 5), (3, 3, 10))
        pos, tris = core.clean_mesh(outer + inner, 1e-3, 0.05)
        vis_pos, vis_tris = core.drop_hidden_faces(pos, tris, core.ViewSet(pos, tris, count=24, resolution=64))
        self.assertEqual(len(vis_tris), 12)
        self.assertTrue(all(abs(p[0]) == 10.0 for p in vis_pos))

    def test_small_loose_pieces_are_dropped(self):
        big = box_corners((0, 0, 0), (10, 10, 10))
        speck = box_corners((20, 20, 0), (20.1, 20.1, 0.1))
        pos, tris = core.clean_mesh(big + speck, 1e-4, 0.0)
        _, kept = core.drop_small_components(pos, tris, 0.002)
        self.assertEqual(len(kept), 12)


class Features(unittest.TestCase):
    def test_box_creases_leave_out_the_support_contact(self):
        pos, tris = core.clean_mesh(box_corners((0, 0, 0), (10, 20, 5)), 1e-3, 0.05)
        sharp = core.sharp_edges(pos, tris, 40.0, 0.5)
        self.assertEqual(len(sharp), 8)  # 4 top + 4 vertical; the 4 bottom edges touch z = 0
        chains = core.crease_chains(pos, tris, 40.0, 0.5, 1.0, 0.05, 64)
        total = sum(c["length"] for c in chains)
        self.assertAlmostEqual(total, 2 * (10 + 20) + 4 * 5)

    def test_cylinder_side_is_smooth_and_its_rims_are_creases(self):
        pos, tris = core.clean_mesh(cylinder_corners(10.0, 8.0, 48), 1e-6, 0.0)
        sharp = core.sharp_edges(pos, tris, 40.0, 0.5)
        # Only the top rim (48 edges): side generators are 7.5° apart, the bottom rim is contact.
        self.assertEqual(len(sharp), 48)
        self.assertTrue(all(pos[u][2] == 8.0 and pos[v][2] == 8.0 for u, v in sharp))

    def test_symmetry_of_a_square_box_and_a_keyed_box(self):
        pos, tris = core.clean_mesh(box_corners((-5, -5, 0), (5, 5, 4)), 1e-6, 0.0)
        sym, _ = core.estimate_symmetry(pos, tris, 40.0, max_order=8)
        self.assertEqual(sym, {"type": "cyclic", "n": 4})
        key = box_corners((2, -1, 4), (4, 1, 6))
        pos, tris = core.clean_mesh(box_corners((-5, -5, 0), (5, 5, 4)) + key, 1e-6, 0.0)
        sym, _ = core.estimate_symmetry(pos, tris, 40.0, max_order=8)
        self.assertEqual(sym["type"], "none")

    def test_smooth_normals_split_at_creases(self):
        pos, tris = core.clean_mesh(cylinder_corners(10.0, 8.0, 48), 1e-6, 0.0)
        rp, rn, rt = core.smooth_normals(pos, tris, 40.0)
        self.assertEqual(len(rp), len(rn))
        self.assertEqual(len(rt), len(tris))
        for p, n in zip(rp, rn):
            self.assertAlmostEqual(core.norm(n), 1.0, places=9)
            r = math.hypot(p[0], p[1])
            if r > 9.0 and abs(n[2]) < 0.5:  # a side copy of a rim vertex: horizontal, radial
                self.assertAlmostEqual(n[2], 0.0, places=9)
                self.assertAlmostEqual((p[0] * n[0] + p[1] * n[1]) / r, 1.0, places=3)
        # Rim vertices are split: one copy for the side, one for the cap.
        self.assertGreater(len(rp), len(pos))

    def test_crowded_chains_keep_the_longer_one(self):
        def line(y, length):
            return {"kind": "crease", "closed": False, "points": [(0.0, y, 5.0), (length, y, 5.0)], "length": length}

        chains = [line(0.0, 40.0), line(0.6, 30.0), line(3.0, 20.0)]
        self.assertEqual(len(core.drop_duplicate_chains(chains, 0.2)), 3)
        kept = core.drop_duplicate_chains(chains, 1.0, 0.5)
        self.assertEqual([c["length"] for c in kept], [40.0, 20.0])

    def test_yaw_edge_fraction_of_a_revolution_body_and_of_a_keyed_one(self):
        ring = [(20.0 * math.cos(2 * math.pi * k / 360), 20.0 * math.sin(2 * math.pi * k / 360), 5.0) for k in range(360)]
        circle = {"closed": True, "points": ring}
        self.assertAlmostEqual(core.yaw_edge_fraction([circle]), 0.0)
        radial = {"closed": False, "points": [(5.0, 0.0, 5.0), (25.0, 0.0, 5.0)]}
        f = core.yaw_edge_fraction([circle, radial])
        # The radial edge (20 mm of ~146 mm) moves off itself except within 0.5 mm of the axis.
        self.assertGreater(f, 0.10)
        self.assertLess(f, 0.15)
        self.assertIsNone(core.yaw_edge_fraction([]))

    def test_model_tolerance_measures_the_tracker_mesh_departure(self):
        full = core.clean_mesh(box_corners((-5, -5, 0), (5, 5, 4)), 1e-6, 0.0)
        self.assertAlmostEqual(core.model_tolerance(full, full, 0.05), 0.05 / math.sqrt(3.0), places=9)
        grown = core.clean_mesh(box_corners((-5.2, -5.2, 0), (5.2, 5.2, 4.2)), 1e-6, 0.0)
        tol = core.model_tolerance(full, grown, 0.0)
        self.assertGreater(tol, 0.17)
        self.assertLess(tol, 0.21)


class Output(unittest.TestCase):
    def document(self):
        pos, tris = core.clean_mesh(box_corners((-5, -5, 0), (5, 5, 4)), 1e-6, 0.0)
        chains = core.crease_chains(pos, tris, 40.0, 0.5, 1.0, 0.05, 64)
        material = {"name": "default", "albedo": 0.6, "roughness": 0.5, "specular": 0.4}
        render = core.smooth_normals(pos, tris, 40.0)
        sym = {"type": "cyclic", "n": 4}
        return core.model_document("box", material, (pos, tris), chains, sym, 40.0, render)

    def test_document_is_deterministic_parseable_and_carries_no_provenance(self):
        a, b = core.dump_document(self.document()), core.dump_document(self.document())
        self.assertEqual(a, b)
        doc = json.loads(a)
        self.assertEqual(doc["schema"], "vg-object-model/1")
        self.assertEqual(doc["occluding_contours"], {"smooth_max_deg": 40.0, "open_edges": False})
        self.assertNotIn("source", doc)
        self.assertNotIn("generator", doc)
        self.assertEqual(len(doc["render_mesh"]["normals_e4"]), len(doc["render_mesh"]["positions_um"]))

    def test_glb_is_valid_and_has_no_generator(self):
        rm = self.document()["render_mesh"]
        glb = core.write_glb(rm["positions_um"], rm["normals_e4"], rm["triangles"], [0.6, 0.6, 0.6, 1.0], 0.5)
        magic, version, length = struct.unpack_from("<4sII", glb)
        self.assertEqual((magic, version, length), (b"glTF", 2, len(glb)))
        json_len = struct.unpack_from("<I", glb, 12)[0]
        gltf = json.loads(glb[20 : 20 + json_len])
        self.assertNotIn("generator", gltf["asset"])
        # Y-up: the box's 4 mm height is along glTF +Y.
        self.assertAlmostEqual(gltf["accessors"][0]["max"][1], 0.004, places=6)


if __name__ == "__main__":
    unittest.main()
