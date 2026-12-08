# Dome fixture

Photo-based model with a satin spherical cap, a dark stepped plate, clipped corners, and four through-holes. The scale is nominal. Measure the physical base width, hole spacing, bore diameter, cap rim diameter, and cap height before fitting a metric model to real data. The faint engraving is omitted.

| File | Purpose |
|---|---|
| `dome_fixture.blend` | Editable mesh, separate preview setup, and a hidden **Pose landmarks** collection |
| `dome_fixture.glb` | Workpiece meshes and basic PBR materials for importing into other scenes |
| `geometry.json` | Nominal source dimensions in metres |
| `landmarks.json` | Object-frame reference points, hole centers, and yaw equivalence |
| `build.py` | Regenerate the asset with Blender Python |

Run `blender -b --python-exit-code 1 --python assets/workpieces/dome_fixture/build.py` from the repository root. Pass `-- /absolute/path/preview.png` to also render the studio camera. The Blender file carries the procedural surface grain.

## Geometry and pose

The object frame is right-handed and centered at the underside of the base. X and Y follow the plate edges and +Z points toward the apex. The GLB uses glTF's Y-up convention, so its native coordinates are `(x, z, -y)` for a point `(x, y, z)` in the object frame. The nominal assembly is 120 × 120 × 44 mm with a 79 mm dome rim diameter.

With calibrated imagery, fit the projected hole rims and chamfered plate outline to the nominal model. The dome silhouette can contribute a consistency check. The four mounting holes are identical and the outline repeats every 90° in yaw, so the geometry alone gives four equivalent heading choices. A distinguishable corner is needed for a task with unique yaw. The apex is a 3D reference point and typically has no directly identifiable pixel.

For guidance experiments, a task pose expressed in the object frame composes as `world_se3_goal = world_se3_object * object_se3_goal`. Use the estimated object pose for control and keep the simulator pose for rendering and evaluation. Align the base underside with the physical support plane when placing the mesh. The native Tier B scenarios currently use their own parametric geometry. The asset is ready to import into an offline Blender scene for image generation.
