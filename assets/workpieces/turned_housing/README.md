# Turned housing (mesh-derived stand-in)

A public stand-in for a real CAD part, used to show that a workpiece known only as a triangle mesh can be detected and followed by G7 ([ADR 0016](../../../docs/dev/adr/0016-3d-object-model-tracking-and-following.md), addendum on mesh-derived models). It is procedural, not a real part.

| File | Purpose |
|---|---|
| `model.json` | `vg-object-model/1` model written by the mesh importer: 4,000-triangle tracker mesh, crease chains, `occluding_contours`, and a 24,000-triangle `render_mesh` with per-vertex normals |
| `turned_housing.glb` | Display mesh (the render mesh, Y-up, metres) for the Studio |

Neither file is edited by hand. Both come from two commands:

```bash
python3 scripts/make_turned_housing_stl.py /tmp/turned_housing.stl   # plain Python, deterministic
python3 scripts/import_workpiece_mesh.py /tmp/turned_housing.stl --slug turned_housing --out-dir assets/workpieces
```

`python3 scripts/build_workpiece_models.py` runs both (the importer needs Blender: `$BLENDER_BIN`, `blender` on the PATH, or the macOS app). `--check` needs no Blender and checks only the Blender-free part: it recomputes the crease chains, the symmetry estimate, the material and the contour settings from the generated STL, and checks that the tracker and render meshes are well formed. The decimated meshes themselves are not recomputed.

## Geometry

Millimetres in the generator, object frame with the origin at the centre of the underside and +Z up (glTF: `(x, z, -y)`). About 160 mm across and 70 mm tall:

- flange r = 80 mm, 8 mm thick, 1.5 mm top chamfer, with a milled flat 72 mm from the axis (towards −Y);
- body r = 62 mm up to z = 46 mm, a 12 mm convex shoulder fillet into a flat top at z = 58 mm, and a spherical cap (rim r = 30 mm, apex z = 70 mm);
- yaw cues besides the flat: two bosses on the flange (r 7 mm × 16 mm at 25°, r 6 mm × 11 mm at 150°), a 16 × 14 × 8 mm key block on the top at 290°, and a radial port (r 8 mm, 12 mm long) on the body wall at 220°.

The shoulder, the body wall and the cap have no creases. Their outline is an occluding contour that moves over the surface with the view, and the tracker finds it from the tracker mesh's edge adjacency.

The STL is deliberately messy, the way CAD exports often are. Every surface is tessellated on its own, at different angular resolutions, so neighbouring surfaces meet in T-junctions. The details are open shells resting on the surface. There is a sliver, a collapsed triangle and two duplicated triangles. The importer's clean-up has to handle all of this.

## Importing your own part

See *Local workpieces* in [`crates/vg-cli/README.md`](../../../crates/vg-cli/README.md): import the STL or GLB into `assets/privatepieces/` (git-ignored) with `scripts/import_workpiece_mesh.py`, then run any G7 scenario with `--asset <slug> --workpiece-dir assets/privatepieces`. `g7_housing_turntable` is the scenario sized for parts of this size.
