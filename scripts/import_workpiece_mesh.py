#!/usr/bin/env python3
"""Import a CAD mesh (STL or GLB) as a G7 workpiece model (ADR 0016, mesh-derived models).

Writes ``<out-dir>/<slug>/model.json`` (``vg-object-model/1``) and ``<out-dir>/<slug>/<slug>.glb``
(Y-up display mesh). The model holds:

* a **tracker mesh** (weld, crack repair, clean-up, removal of faces no direction sees, then
  Blender's collapse decimation to at most ``--tracker-tris`` triangles; the model budget is
  5,000), whose occluding contours the tracker samples (``occluding_contours``);
* **crease chains**: sharp edges (dihedral above ``--crease-deg``) of the cleaned
  full-resolution mesh, chained, fragments shorter than ``--min-chain`` dropped, simplified to
  ``--chain-tol``, at most ``--max-chains``; edges at the support contact (``z <
  --contact-z``) and edges no view from above the support sees are left out, and so is a chain
  that runs within ``--min-separation`` of a longer one for half its length (edges that close
  image as one); one default material, so no albedo edges;
* a finer **render mesh** (decimated to ``--render-tris``) with per-vertex normals split at
  creases, which the simulator draws with smooth shading, so the image does not come from the
  facets the tracker matches;
* a **symmetry** estimate about +Z (``auto``: the largest cyclic order whose rotation maps the
  surface and its sharp edges onto the surface; or forced with ``--symmetry``);
* the **model tolerance** ``model_tolerance_um``: the RMS two-sided surface distance between the
  tracker mesh and the cleaned full-resolution mesh, with the chain simplification in
  quadrature, the fit residual the model itself explains no better (the tracker widens its
  residual tests and its covariance floor by it);
* the **yaw edge fraction** ``yaw_edge_fraction``: the share of crease-chain length that moves
  off every chain when the part turns ±5° about +Z (low on a near body of revolution, whose
  yaw the detector then searches more closely).

The output carries no file name, path or other provenance and is deterministic.

Input conventions: millimetres (``--scale`` converts other units; GLB files are in metres and
default to ``--scale 1000``), object frame with the origin at the centre of the underside and +Z
up (``--up`` names the source up axis, ``--origin underside`` moves the origin there).

Runs headless in Blender (used for GLB loading and decimation; the rest is
``scripts/mesh_import_core.py``, plain Python). Started with plain ``python3`` it re-launches
itself in Blender (``$BLENDER_BIN``, ``blender`` on the PATH, or the macOS app)::

    python3 scripts/import_workpiece_mesh.py part.stl --slug my_part --out-dir assets/privatepieces
    /Applications/Blender.app/Contents/MacOS/Blender --background --factory-startup \\
        --python-exit-code 1 --python scripts/import_workpiece_mesh.py -- \\
        part.stl --slug my_part --out-dir assets/privatepieces

Then run G7 with the part: ``vg-cli run <g7 scenario> --asset my_part --workpiece-dir
assets/privatepieces`` (see *Local workpieces* in crates/vg-cli/README.md).
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import mesh_import_core as core  # noqa: E402

try:
    import bpy  # type: ignore[import-not-found]

    IN_BLENDER = True
except ImportError:
    IN_BLENDER = False

# Tracker meshes must stay below this (vg-core's model test).
TRIANGLE_BUDGET = 5000


def parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("input", type=Path, help="STL or GLB file")
    ap.add_argument("--slug", required=True, help="workpiece slug: 1-64 characters of [a-z0-9_-]")
    ap.add_argument("--out-dir", required=True, type=Path, help="writes <out-dir>/<slug>/")
    ap.add_argument("--scale", type=float, default=None, help="input units to mm (default 1; GLB 1000)")
    ap.add_argument("--up", choices=sorted(core.UP_AXES), default="+z", help="source up axis (default +z)")
    ap.add_argument("--origin", choices=["keep", "underside"], default="keep",
                    help="keep the source origin, or move it to the centre of the underside")
    ap.add_argument("--weld-tol", type=float, default=1e-3, help="vertex weld tolerance (mm)")
    ap.add_argument("--crack-tol", type=float, default=0.05, help="T-junction / crack tolerance (mm)")
    ap.add_argument("--crease-deg", type=float, default=40.0, help="sharp-edge dihedral angle (deg)")
    ap.add_argument("--fold-deg", type=float, default=150.0,
                    help="dihedral angles above this are export folds, not creases (deg)")
    ap.add_argument("--contact-z", type=float, default=0.5, help="support-contact height (mm)")
    ap.add_argument("--min-chain", type=float, default=4.0, help="shortest kept edge chain (mm)")
    ap.add_argument("--chain-tol", type=float, default=0.05, help="chain simplification tolerance (mm)")
    ap.add_argument("--max-chains", type=int, default=256, help="most edge chains kept (longest first)")
    ap.add_argument("--min-separation", type=float, default=1.0,
                    help="drop a chain within this of a longer one for half its length (mm; 0 = off)")
    ap.add_argument("--min-piece", type=float, default=0.002,
                    help="tracker mesh: drop loose pieces below this share of the surface area")
    ap.add_argument("--tracker-tris", type=int, default=4000, help="tracker mesh triangles (< 5000)")
    ap.add_argument("--render-tris", type=int, default=24000, help="render mesh triangles")
    ap.add_argument("--albedo", type=float, default=0.6, help="material albedo")
    ap.add_argument("--roughness", type=float, default=0.5, help="material roughness")
    ap.add_argument("--specular", type=float, default=0.4, help="material specular")
    ap.add_argument("--symmetry", default="auto", help="auto, none, or a cyclic order n >= 2")
    return ap


def valid_slug(s: str) -> bool:
    return 0 < len(s) <= 64 and all(c.islower() or c.isdigit() or c in "_-" for c in s) and s.isascii()


def find_blender() -> str:
    env = os.environ.get("BLENDER_BIN")
    if env and Path(env).exists():
        return env
    which = shutil.which("blender")
    if which:
        return which
    mac = "/Applications/Blender.app/Contents/MacOS/Blender"
    if Path(mac).exists():
        return mac
    raise SystemExit("Blender not found: set BLENDER_BIN or put blender on the PATH")


def load_corners(path: Path, unit_scale: float, up: str, origin: str) -> list[core.Vec]:
    suffix = path.suffix.lower()
    if suffix == ".stl":
        corners = core.read_stl(path.read_bytes())
    elif suffix in (".glb", ".gltf"):
        corners = blender_gltf_corners(path)
    else:
        raise SystemExit("input must be .stl or .glb")
    return core.to_object_frame(corners, unit_scale, up, origin)


def blender_gltf_corners(path: Path) -> list[core.Vec]:
    """World-space triangle corners of every mesh in a glTF file (Blender converts glTF's Y-up
    to Z-up on import)."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=str(path))
    corners: list[core.Vec] = []
    dg = bpy.context.evaluated_depsgraph_get()
    for obj in sorted(bpy.context.scene.objects, key=lambda o: o.name):
        if obj.type != "MESH":
            continue
        ev = obj.evaluated_get(dg)
        mesh = ev.to_mesh()
        mesh.calc_loop_triangles()
        mw = obj.matrix_world
        co = [mw @ v.co for v in mesh.vertices]
        for t in mesh.loop_triangles:
            corners += [tuple(co[i]) for i in t.vertices]
        ev.to_mesh_clear()
    return corners


def blender_decimate(positions: list[core.Vec], tris: list[core.Tri], target: int) -> tuple[list[core.Vec], list[core.Tri]]:
    """Blender's collapse decimation to at most ``target`` triangles, then clean-up."""
    if len(tris) <= target:
        return positions, tris
    bpy.ops.wm.read_factory_settings(use_empty=True)
    ratio = target / len(tris)
    for _ in range(8):
        mesh = bpy.data.meshes.new("workpiece")
        mesh.from_pydata([list(p) for p in positions], [], [list(t) for t in tris])
        mesh.update()
        obj = bpy.data.objects.new("workpiece", mesh)
        bpy.context.scene.collection.objects.link(obj)
        mod = obj.modifiers.new("decimate", "DECIMATE")
        mod.decimate_type = "COLLAPSE"
        mod.ratio = ratio
        mod.use_collapse_triangulate = True
        dg = bpy.context.evaluated_depsgraph_get()
        ev = obj.evaluated_get(dg)
        out = ev.to_mesh()
        out.calc_loop_triangles()
        pos = [tuple(v.co) for v in out.vertices]
        tri = [tuple(t.vertices) for t in out.loop_triangles]
        ev.to_mesh_clear()
        bpy.data.objects.remove(obj)
        bpy.data.meshes.remove(mesh)
        pos, tri = core.clean(pos, tri)
        if len(tri) <= target:
            return pos, tri
        ratio *= 0.97 * target / len(tri)
    raise SystemExit(
        f"decimation did not reach {target} triangles (many small loose pieces? raise --min-piece)"
    )


def blender_free_part(corners: list[core.Vec], args: argparse.Namespace):
    """Everything that does not need Blender: ``(visible mesh, chains, summary)``. The crease
    chains come from the cleaned full-resolution mesh (only edges a camera above the support
    sees); the faces no direction sees (internal shells) are then removed for the meshes."""
    full = core.clean_mesh(corners, args.weld_tol, args.crack_tol)
    summary = {"source": core.mesh_stats(*full)}
    views = core.ViewSet(*full)
    chains = core.crease_chains(
        *full, args.crease_deg, args.contact_z, args.min_chain, args.chain_tol, args.max_chains, views,
        args.fold_deg, args.min_separation,
    )
    visible = core.drop_hidden_faces(*full, views)
    summary["visible"] = core.mesh_stats(*visible)
    return visible, chains, summary


def choose_symmetry(full: tuple[list[core.Vec], list[core.Tri]], args: argparse.Namespace) -> dict:
    """The model's ``symmetry`` field (``--symmetry``)."""
    if args.symmetry == "auto":
        symmetry, held = core.estimate_symmetry(*full, args.crease_deg)
        if len(held) == 23:
            print("warning: the part looks rotationally symmetric about +Z; its yaw is not observable",
                  file=sys.stderr)
        return symmetry
    if args.symmetry == "none":
        return {"type": "none", "near_cyclic": None}
    return {"type": "cyclic", "n": int(args.symmetry)}


def rows_as_chains(rows: list[dict]) -> list[dict]:
    """The ``edges`` rows of a model document back as chains in mm."""
    return [{"closed": r["closed"], "points": [[v / 1000.0 for v in p] for p in r["points_um"]]} for r in rows]


def measured_fields(full: tuple[list[core.Vec], list[core.Tri]], doc: dict, args: argparse.Namespace) -> tuple[float, float | None]:
    """``(model tolerance in mm, yaw edge fraction)`` of a model document, from its stored
    (micrometre) tracker mesh and chains, so the Blender-free check reproduces them."""
    tracker = ([[v / 1000.0 for v in p] for p in doc["positions_um"]], [tuple(t) for t in doc["triangles"]])
    tolerance = core.model_tolerance(full, tracker, args.chain_tol)
    return tolerance, core.yaw_edge_fraction(rows_as_chains(doc["edges"]))


def import_mesh(args: argparse.Namespace) -> dict:
    """Run the importer; returns a summary (counts only, no names or paths)."""
    if not valid_slug(args.slug):
        raise SystemExit("invalid slug (1-64 characters of [a-z0-9_-])")
    if args.tracker_tris >= TRIANGLE_BUDGET:
        raise SystemExit(f"--tracker-tris must stay below {TRIANGLE_BUDGET}")
    unit_scale = args.scale
    if unit_scale is None:
        unit_scale = 1000.0 if args.input.suffix.lower() in (".glb", ".gltf") else 1.0
    corners = load_corners(args.input, unit_scale, args.up, args.origin)
    full, chains, summary = blender_free_part(corners, args)
    symmetry = choose_symmetry(full, args)
    tracker = blender_decimate(*core.drop_small_components(*full, args.min_piece), args.tracker_tris)
    render_pos, render_tri = blender_decimate(*full, args.render_tris)
    render = core.smooth_normals(render_pos, render_tri, args.crease_deg)
    material = {"name": "default", "albedo": args.albedo, "roughness": args.roughness, "specular": args.specular}
    doc = core.model_document(args.slug, material, tracker, chains, symmetry, args.crease_deg, render)
    tolerance, yaw_fraction = measured_fields(full, doc, args)
    doc = core.model_document(args.slug, material, tracker, chains, symmetry, args.crease_deg, render,
                              tolerance, yaw_fraction)
    out = args.out_dir / args.slug
    out.mkdir(parents=True, exist_ok=True)
    (out / "model.json").write_text(core.dump_document(doc))
    rm = doc["render_mesh"]
    grey = max(0.0, min(1.0, args.albedo))
    glb = core.write_glb(rm["positions_um"], rm["normals_e4"], rm["triangles"], [grey, grey, grey, 1.0], args.roughness)
    (out / f"{args.slug}.glb").write_bytes(glb)
    summary.update(
        tracker_triangles=len(tracker[1]),
        render_triangles=len(render[2]),
        render_vertices=len(render[0]),
        chains=len(chains),
        chain_points=sum(len(c["points"]) for c in chains),
        symmetry=symmetry,
        model_tolerance_um=doc["model_tolerance_um"],
        yaw_edge_fraction=doc.get("yaw_edge_fraction"),
    )
    return summary


def main(argv: list[str]) -> int:
    args = parser().parse_args(argv)
    if not IN_BLENDER:
        cmd = [find_blender(), "--background", "--factory-startup", "--python-exit-code", "1",
               "--python", str(Path(__file__).resolve()), "--", *argv]
        return subprocess.call(cmd)
    summary = import_mesh(args)
    print(json.dumps(summary, separators=(",", ":")))
    return 0


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else sys.argv[1:]
    sys.exit(main(argv))
