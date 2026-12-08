"""Build the Blender scene, GLB and pose landmarks from geometry.json."""

import json
import sys
from math import acos, cos, sin, sqrt, tau
from pathlib import Path

import bmesh
import bpy
from mathutils import Vector

ASSET_DIR = Path(__file__).resolve().parent


def material(name, color, roughness, metallic, grain=None):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    shader = next(node for node in nodes if node.type == "BSDF_PRINCIPLED")
    shader.inputs["Base Color"].default_value = mat.diffuse_color
    shader.inputs["Roughness"].default_value = roughness
    shader.inputs["Metallic"].default_value = metallic
    if grain:
        scale, depth = grain
        coords = nodes.new("ShaderNodeTexCoord")
        noise = nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = scale
        noise.inputs["Detail"].default_value = 2.0
        bump = nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = 0.25
        bump.inputs["Distance"].default_value = depth
        links = mat.node_tree.links
        links.new(coords.outputs["Object"], noise.inputs["Vector"])
        links.new(noise.outputs["Fac"], bump.inputs["Height"])
        links.new(bump.outputs["Normal"], shader.inputs["Normal"])
    return mat


def mesh_object(collection, name, vertices, faces, mat):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    assert not mesh.validate(), name
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    if mat:
        mesh.materials.append(mat)
    return obj


def clipped_square(width, clip, z):
    a = width / 2
    b = a - clip
    return [(x, y, z) for x, y in (
        (-b, -a), (b, -a), (a, -b), (a, b),
        (b, a), (-b, a), (-a, b), (-a, -b),
    )]


def hole_centers(base):
    offset = base["hole_center_abs_xy"]
    return [(x, y, base["thickness"]) for x, y in (
        (-offset, -offset), (offset, -offset), (offset, offset), (-offset, offset),
    )]


def bridge_rings(lower, upper, count):
    for i in range(count):
        j = (i + 1) % count
        yield (lower + i, lower + j, upper + j, upper + i)


def build_base(collection, base, step, mat):
    z = base["thickness"]
    vertices = (
        clipped_square(base["width"], base["corner_clip"], 0)
        + clipped_square(base["width"], base["corner_clip"], z)
        + clipped_square(step["width"], step["corner_clip"], z)
        + clipped_square(step["width"], step["corner_clip"], z + step["thickness"])
    )
    faces = [tuple(reversed(range(8))), tuple(range(24, 32))]
    for ring in range(3):
        faces.extend(bridge_rings(8 * ring, 8 * (ring + 1), 8))
    obj = mesh_object(collection, "Stepped mounting plate", vertices, faces, mat)
    bpy.context.view_layer.objects.active = obj
    for x, y, _ in hole_centers(base):
        bpy.ops.mesh.primitive_cylinder_add(
            vertices=96, radius=base["hole_radius"], depth=3 * z, location=(x, y, z / 2)
        )
        cutter = bpy.context.active_object
        bpy.context.view_layer.objects.active = obj
        hole = obj.modifiers.new("Through hole", "BOOLEAN")
        hole.operation = "DIFFERENCE"
        hole.object = cutter
        bpy.ops.object.modifier_apply(modifier=hole.name)
        bpy.data.objects.remove(cutter, do_unlink=True)

    bevel = obj.modifiers.new("Machined edge breaks", "BEVEL")
    bevel.width = base["edge_bevel"]
    bevel.segments = 3
    bevel.harden_normals = True
    return obj


def build_dome(collection, spec, seat_z, mat):
    rim, rise = spec["rim_radius"], spec["rise"]
    radius = (rim * rim + rise * rise) / (2 * rise)
    center_z = seat_z + rise - radius
    rim_angle = acos((seat_z - center_z) / radius)
    segments, rings = 192, 64
    vertices = []
    for ring in range(rings):
        theta = rim_angle * (1 - ring / rings)
        r = radius * sin(theta)
        z = center_z + radius * cos(theta)
        vertices.extend((r * cos(tau * i / segments), r * sin(tau * i / segments), z)
                        for i in range(segments))
    apex = len(vertices)
    vertices.append((0, 0, seat_z + rise))
    faces = [tuple(reversed(range(segments)))]
    for ring in range(rings - 1):
        faces.extend(bridge_rings(ring * segments, (ring + 1) * segments, segments))
    last = (rings - 1) * segments
    faces.extend((last + i, last + (i + 1) % segments, apex) for i in range(segments))
    obj = mesh_object(collection, "Satin spherical cap", vertices, faces, mat)
    for polygon in obj.data.polygons[1:]:
        polygon.use_smooth = True
    # Keep the invisible seat flat without influencing the visible rim normals.
    for edge in obj.data.edges:
        if all(index < segments for index in edge.vertices):
            edge.use_edge_sharp = True
    obj["sphere_radius_m"] = radius
    obj["sphere_center_z_m"] = center_z
    return obj


def aim(obj, point):
    obj.rotation_euler = (Vector(point) - obj.location).to_track_quat("-Z", "Y").to_euler()


def add_landmarks(scene, spec):
    base = spec["base"]
    seat_z = base["thickness"] + spec["step"]["thickness"]
    holes = {f"H{i + 1}": point for i, point in enumerate(hole_centers(base))}
    references = {
        "Object origin": (0, 0, 0),
        "Dome seat center": (0, 0, seat_z),
        "Dome apex": (0, 0, seat_z + spec["dome"]["rise"]),
    }

    guides = bpy.data.collections.new("Pose landmarks")
    scene.collection.children.link(guides)
    for name, point in (holes | references).items():
        guide = bpy.data.objects.new(name, None)
        guides.objects.link(guide)
        guide.location = point
        guide.empty_display_type = "ARROWS" if name == "Object origin" else "SPHERE"
        guide.empty_display_size = 0.013 if name == "Object origin" else 0.0014
        guide.show_in_front = True
        guide.show_name = True
    bpy.context.view_layer.layer_collection.children[guides.name].hide_viewport = True

    landmarks = {
        "object_id": "dome_fixture",
        "units": spec["units"],
        "scale_verified": spec["scale_verified"],
        "dimension_source": spec["dimension_source"],
        "origin": spec["origin"],
        "axes": spec["axes"],
        "glb_coordinates_from_object_xyz": ["+X", "+Z", "-Y"],
        "yaw_equivalence_deg": [0, 90, 180, 270],
        "hole_centers_object_m": holes,
        "hole_rim_plane_z_m": base["thickness"],
        "nominal_bore_radius_m": base["hole_radius"],
        "reference_points_object_m": references,
        "hole_observation": "Fit the projected hole rims. A fitted image ellipse center can differ from the projection of the 3D circle center.",
        "reference_point_observation": "The origin, seat center and apex are geometric references. Use the projected cap silhouette for image fitting.",
    }
    (ASSET_DIR / "landmarks.json").write_text(json.dumps(landmarks, indent=2) + "\n")


def add_preview(scene):
    stage = bpy.data.collections.new("Studio preview")
    scene.collection.children.link(stage)
    stage.color_tag = "COLOR_04"
    mat = material("Slate backdrop", (0.092, 0.109, 0.127), 0.82, 0.0)
    mesh_object(stage, "Backdrop", [(-2, -2, -0.0001), (2, -2, -0.0001),
                                  (2, 2, -0.0001), (-2, 2, -0.0001)],
                [(0, 1, 2, 3)], mat)
    camera_data = bpy.data.cameras.new("Product camera")
    camera_data.lens = 67
    camera = bpy.data.objects.new(camera_data.name, camera_data)
    stage.objects.link(camera)
    camera.location = (0.190, -0.240, 0.218)
    aim(camera, (0, 0, 0.010))
    scene.camera = camera

    for name, pos, power, size, color in (
        ("Key softbox", (-0.09, -0.13, 0.23), 3.2, 0.16, (1.0, 0.96, 0.88)),
        ("Cool rim", (0.04, 0.16, 0.17), 2.2, 0.13, (0.80, 0.91, 1.0)),
        ("Fill", (0.17, -0.045, 0.13), 0.85, 0.12, (0.94, 0.98, 1.0)),
    ):
        light = bpy.data.lights.new(name, "AREA")
        light.energy, light.size, light.color = power, size, color
        obj = bpy.data.objects.new(name, light)
        stage.objects.link(obj)
        obj.location = pos
        aim(obj, (0, 0, 0.012))

    scene.world = bpy.data.worlds.new("Studio ambient")
    scene.world.use_nodes = True
    background = next(node for node in scene.world.node_tree.nodes if node.type == "BACKGROUND")
    background.inputs["Strength"].default_value = 0.28
    scene.render.engine = "CYCLES"
    scene.cycles.samples = 32
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1100
    scene.render.resolution_y = 900
    scene.render.resolution_percentage = 100

    # Keep the mesh unobstructed when opening the file in the solid viewport.
    for obj in stage.objects:
        obj.hide_set(True)
    for area in bpy.context.screen.areas:
        if area.type == "VIEW_3D":
            view = area.spaces.active
            view.region_3d.view_rotation = camera.rotation_euler.to_quaternion()
            view.region_3d.view_location = (0, 0, 0.013)
            view.region_3d.view_distance = 0.28
            view.shading.color_type = "MATERIAL"
            view.shading.show_cavity = True
            view.overlay.show_floor = False
            view.overlay.show_axis_x = False
            view.overlay.show_axis_y = False
            view.overlay.show_cursor = False


def verify(base, dome, spec):
    depsgraph = bpy.context.evaluated_depsgraph_get()
    plate, step = spec["base"], spec["step"]
    offset, radius = plate["hole_center_abs_xy"], plate["hole_radius"]
    outer_clearance = min(plate["width"] / 2 - offset,
                          (plate["width"] - plate["corner_clip"] - 2 * offset) / sqrt(2))
    step_clearance = (2 * offset - step["width"] + step["corner_clip"]) / sqrt(2)
    assert min(outer_clearance, step_clearance) > radius + 2 * plate["edge_bevel"], (
        "Mounting holes require clearance from the outer plate edge and raised step."
    )
    for obj in (base, dome):
        mesh = bmesh.new()
        mesh.from_mesh(obj.evaluated_get(depsgraph).data)
        assert all(edge.is_manifold for edge in mesh.edges), obj.name
        assert mesh.calc_volume(signed=True) > 0, obj.name
        mesh.free()
    for x, y, _ in hole_centers(plate):
        hit, *_ = base.evaluated_get(depsgraph).ray_cast((x, y, 0.03), (0, 0, -1))
        assert not hit, (x, y)
    hit, apex, *_ = dome.ray_cast((0, 0, 0.1), (0, 0, -1))
    height = spec["base"]["thickness"] + spec["step"]["thickness"] + spec["dome"]["rise"]
    assert hit and abs(apex.z - height) < 1e-6, apex


def build():
    spec = json.loads((ASSET_DIR / "geometry.json").read_text())
    scene = bpy.data.scenes.new("Dome fixture")
    bpy.context.window.scene = scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.length_unit = "METERS"
    collection = bpy.data.collections.new("Dome fixture asset")
    scene.collection.children.link(collection)
    collection["dimensions"] = "Nominal photo-based estimates in metres"
    plate_mat = material("Blue-black satin base", (0.009, 0.019, 0.023), 0.48, 0.55)
    dome_mat = material("Satin grey-green dome", (0.26, 0.31, 0.27), 0.42, 0.41, (4200, 0.00005))
    base = build_base(collection, spec["base"], spec["step"], plate_mat)
    seat_z = spec["base"]["thickness"] + spec["step"]["thickness"]
    dome = build_dome(collection, spec["dome"], seat_z, dome_mat)
    bpy.context.view_layer.update()
    verify(base, dome, spec)
    add_landmarks(scene, spec)
    add_preview(scene)

    bpy.ops.object.select_all(action="DESELECT")
    for obj in (base, dome):
        obj.select_set(True)
    bpy.context.view_layer.objects.active = dome
    bpy.ops.export_scene.gltf(
        filepath=str(ASSET_DIR / "dome_fixture.glb"), export_format="GLB",
        use_selection=True, export_apply=True,
    )
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.view_layer.objects.active = None
    return scene


def save_scene(scene):
    if bpy.app.background:
        bpy.context.preferences.filepaths.save_version = 0
        bpy.ops.wm.save_as_mainfile(filepath=str(ASSET_DIR / "dome_fixture.blend"))
    else:
        # Save only this scene and its dependencies, preserving the open project.
        bpy.data.libraries.write(str(ASSET_DIR / "dome_fixture.blend"), {scene}, fake_user=True)


if __name__ == "__main__":
    if bpy.app.background:
        bpy.ops.wm.read_factory_settings(use_empty=True)
        initial_scene = bpy.context.scene
    scene = build()
    if bpy.app.background:
        bpy.data.scenes.remove(initial_scene)
    save_scene(scene)
    if "--" in sys.argv:
        scene.render.filepath = sys.argv[sys.argv.index("--") + 1]
        bpy.ops.render.render(write_still=True)
