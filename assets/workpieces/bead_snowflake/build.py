"""Rebuild the nominal snowflake mesh, Blender scene and object-frame landmarks."""

import json
import sys
from math import atan2, cos, sin, sqrt, tau
from pathlib import Path

import bmesh
import bpy
from mathutils import Vector

ASSET_DIR = Path(__file__).resolve().parent
DIRECTIONS = ((1, 0), (1, -1), (0, -1), (-1, 0), (-1, 1), (0, 1))
SEGMENTS_PER_SIDE = 8
SEGMENTS = 6 * SEGMENTS_PER_SIDE


def read_layout(spec):
    beads = {}
    for row in spec["rows"]:
        for i, (color, aperture) in enumerate(zip(row["colors"], row["apertures"], strict=True)):
            beads[row["q_min"] + i, row["r"]] = (color, int(aperture))
    return beads


def point_in_pitches(cell):
    q, r = cell
    return Vector((q + r / 2, -sqrt(3) * r / 2))


def make_material(name, color, roughness, grain=0, specular=0.5):
    material = bpy.data.materials.new(name)
    material.diffuse_color = (*color, 1)
    material.use_nodes = True
    nodes = material.node_tree.nodes
    shader = next(node for node in nodes if node.type == "BSDF_PRINCIPLED")
    shader.inputs["Base Color"].default_value = material.diffuse_color
    shader.inputs["Roughness"].default_value = roughness
    shader.inputs["Specular IOR Level"].default_value = specular
    if grain:
        coords = nodes.new("ShaderNodeTexCoord")
        noise = nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = 5400
        noise.inputs["Detail"].default_value = 2.2
        bump = nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = 0.38
        bump.inputs["Distance"].default_value = grain
        links = material.node_tree.links
        links.new(coords.outputs["Object"], noise.inputs["Vector"])
        links.new(noise.outputs["Fac"], bump.inputs["Height"])
        links.new(bump.outputs["Normal"], shader.inputs["Normal"])
    return material


def add_mesh(collection, name, verts, faces):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    assert not mesh.validate(), name
    obj = bpy.data.objects.new(name, mesh)
    collection.objects.link(obj)
    return obj


def neighbor(cell, side):
    dq, dr = DIRECTIONS[side % 6]
    return cell[0] + dq, cell[1] + dr


def outer_corner(cell, side, beads, radius):
    triangle = sorted((cell, neighbor(cell, side - 1), neighbor(cell, side)))
    points = [point_in_pitches(index) for index in triangle]
    junction = sum(points, Vector((0, 0))) / 3
    occupied = [point for index, point in zip(triangle, points) if index in beads]
    if len(occupied) == 3:
        return junction
    if len(occupied) == 2:
        midpoint = (occupied[0] + occupied[1]) / 2
        return midpoint + (junction - midpoint).normalized() * sqrt(radius * radius - 0.25)
    return occupied[0] + (junction - occupied[0]).normalized() * radius


def outer_perimeter(cell, beads, radius):
    center = point_in_pitches(cell)
    corners = [outer_corner(cell, side, beads, radius) for side in range(6)]
    for side in range(6):
        start, end = corners[side], corners[(side + 1) % 6]
        if neighbor(cell, side) in beads:
            for i in range(SEGMENTS_PER_SIDE):
                yield start.lerp(end, i / SEGMENTS_PER_SIDE)
        else:
            a = atan2(start.y - center.y, start.x - center.x)
            b = (atan2(end.y - center.y, end.x - center.x) - a) % tau
            yield start
            for i in range(1, SEGMENTS_PER_SIDE):
                angle = a + b * i / SEGMENTS_PER_SIDE
                yield center + radius * Vector((cos(angle), sin(angle)))


def build_snowflake(collection, beads, spec):
    pitch, h = spec["pitch_m"], spec["thickness_m"]
    origin = point_in_pitches(spec["origin_axial_qr"])
    verts, faces, face_materials = [], [], []

    def ring(xy, z):
        start = len(verts)
        for x, y in xy:
            verts.append(((x - origin.x) * pitch, (y - origin.y) * pitch, z))
        assert len(verts) - start == SEGMENTS
        return start

    def bridge(a, b, color, sides=range(6)):
        for side in sides:
            for i in range(side * SEGMENTS_PER_SIDE, (side + 1) * SEGMENTS_PER_SIDE):
                j = (i + 1) % SEGMENTS
                faces.append((a + i, a + j, b + j, b + i))
                face_materials.append(color)

    profile = ((0.519, 0.00), (0.547, 0.08), (0.522, 0.45), (0.552, 0.83), (0.550, 0.95))
    for cell, (bead_color, size) in beads.items():
        color = int(bead_color == "W")
        center = point_in_pitches(cell)
        exposed = [side for side in range(6) if neighbor(cell, side) not in beads]
        perimeters = [list(outer_perimeter(cell, beads, radius)) for radius, _ in profile]
        bottom = ring(perimeters[0], 0)
        top = ring(perimeters[-1], 0.95 * h)
        if exposed:
            side_rings = [bottom]
            for i in range(1, len(profile) - 1):
                side_rings.append(ring(perimeters[i], profile[i][1] * h))
            side_rings.append(top)
            for lower, upper in zip(side_rings, side_rings[1:]):
                bridge(lower, upper, color, exposed)

        phase = cell[0] * 1.79 + cell[1] * 2.31
        aperture = spec["top_aperture_radius_over_pitch"][size]

        def bore(radius, variation):
            for i in range(SEGMENTS):
                angle = (i / SEGMENTS - 1 / 12) * tau
                r = radius * (1 + variation * (0.65 * sin(3 * angle + phase)
                                                + 0.35 * cos(5 * angle - phase)))
                yield center + Vector((r * cos(angle), r * sin(angle)))

        rim = list(bore(aperture, 0.12 if size <= 1 else 0.05))
        shoulder = ring((a.lerp(b, 0.70) for a, b in zip(rim, perimeters[-1])), h * 0.993)
        rim_bevel = ring(bore(aperture + 0.057, 0.07), h * 0.999)
        top_lip = ring(rim, h)
        throat = ring(bore(aperture * 0.84, 0.08), h * 0.88)
        inner = ring(bore(max(aperture * 0.94, 0.14), 0.05), h * 0.55)
        exit_lip = ring(bore(max(aperture, 0.16), 0.03), 0.0)

        bridge(top, shoulder, color)
        bridge(shoulder, rim_bevel, color)
        bridge(rim_bevel, top_lip, color)
        bridge(top_lip, throat, color)
        bridge(throat, inner, color)
        bridge(inner, exit_lip, color)
        bridge(exit_lip, bottom, color)

    obj = add_mesh(collection, "Fused blue and white beads", verts, faces)
    obj.data.materials.append(make_material("Cobalt blue plastic", (0.002, 0.024, 0.21), 0.38, 0.00008, 0.19))
    obj.data.materials.append(make_material("Ice white plastic", (0.58, 0.70, 0.76), 0.42, 0.000085, 0.30))
    for face, color in zip(obj.data.polygons, face_materials, strict=True):
        face.material_index = color
        face.use_smooth = True

    mesh = bmesh.new()
    mesh.from_mesh(obj.data)
    bmesh.ops.remove_doubles(mesh, verts=list(mesh.verts), dist=3e-8)
    bmesh.ops.delete(mesh, geom=[v for v in mesh.verts if not v.link_edges], context="VERTS")
    bmesh.ops.recalc_face_normals(mesh, faces=list(mesh.faces))
    assert all(edge.is_manifold for edge in mesh.edges)
    assert mesh.calc_volume(signed=True) > 0
    euler_characteristic = len(mesh.verts) - len(mesh.edges) + len(mesh.faces)
    assert euler_characteristic == 2 - 2 * len(beads), euler_characteristic
    seen = set()
    pending = [next(iter(mesh.verts))]
    while pending:
        vertex = pending.pop()
        if vertex not in seen:
            seen.add(vertex)
            pending.extend(edge.other_vert(vertex) for edge in vertex.link_edges)
    assert len(seen) == len(mesh.verts), "Expected one connected snowflake"
    mesh.to_mesh(obj.data)
    mesh.free()
    obj.data.update()
    return obj


def write_landmarks(scene, beads, spec):
    origin = point_in_pitches(spec["origin_axial_qr"])
    pitch, height = spec["pitch_m"], spec["thickness_m"]
    tip_cells = {
        "tip_1": (0, 0),
        "short_tip_left": (4, 5),
        "short_tip_right": (4, 6),
        "tip_3": (0, 15),
        "tip_4": (-10, 20),
        "tip_5": (-15, 15),
        "tip_6": (-10, 5),
    }

    def xyz(cell):
        x, y = (point_in_pitches(cell) - origin) * pitch
        return [round(x, 8), round(y, 8), height]

    guides = bpy.data.collections.new("Pose landmarks")
    scene.collection.children.link(guides)
    reference_points = {"object_origin": [0, 0, 0], "top_center": xyz(spec["origin_axial_qr"])}
    tips = {name: xyz(cell) for name, cell in tip_cells.items()}
    for name, point in (reference_points | tips).items():
        guide = bpy.data.objects.new(name, None)
        guides.objects.link(guide)
        guide.location = point
        guide.empty_display_type = "ARROWS" if name == "object_origin" else "SPHERE"
        guide.empty_display_size = 0.004 if name == "object_origin" else 0.00065
        guide.show_in_front = True
        guide.show_name = True
    bpy.context.view_layer.layer_collection.children[guides.name].hide_viewport = True

    record = {
        "object_id": "bead_snowflake",
        "units": spec["units"],
        "scale_verified": spec["scale_verified"],
        "dimension_source": spec["dimension_source"],
        "origin": "On the underside below the central white bead",
        "axes": "Right-handed. +Y points from the center to tip_1. +Z points toward the photographed face. The short tip is in the +X, +Y quadrant.",
        "glb_coordinates_from_object_xyz": ["+X", "+Z", "-Y"],
        "yaw_equivalence_deg": [0],
        "yaw_observation": "The missing apex bead leaves a two-bead short tip. Test the other 60 degree yaw hypotheses when that tip is obscured or unresolved.",
        "hole_observation": "The locations are nominal 3D top-rim centers. For calibrated image fitting use the projected rims or silhouette and account for pinched apertures.",
        "reference_points_object_m": reference_points,
        "outer_tip_hole_centers_object_m": tips,
        "bead_holes": [
            {
                "axial_qr": [q, r],
                "color": "white" if color == "W" else "blue",
                "top_center_object_m": xyz((q, r)),
                "nominal_top_radius_m": round(pitch * spec["top_aperture_radius_over_pitch"][size], 8),
            }
            for (q, r), (color, size) in beads.items()
        ],
    }
    (ASSET_DIR / "landmarks.json").write_text(json.dumps(record, indent=2) + "\n")


def add_preview(scene):
    stage = bpy.data.collections.new("Studio preview")
    scene.collection.children.link(stage)
    stage.color_tag = "COLOR_04"
    mat = make_material("Warm stone grey", (0.16, 0.149, 0.134), 0.8)
    floor = add_mesh(stage, "Backdrop", [(-1, -1, -0.00005), (1, -1, -0.00005),
                                         (1, 1, -0.00005), (-1, 1, -0.00005)],
                     [(0, 1, 2, 3)])
    floor.data.materials.append(mat)

    def aim(obj, point):
        obj.rotation_euler = (Vector(point) - obj.location).to_track_quat("-Z", "Y").to_euler()

    camera_data = bpy.data.cameras.new("Product camera")
    camera_data.lens = 62
    camera_data.clip_start = 0.002
    camera = bpy.data.objects.new(camera_data.name, camera_data)
    stage.objects.link(camera)
    camera.location = (0.066, -0.080, 0.147)
    aim(camera, (0, 0, 0.002))
    scene.camera = camera

    for name, location, energy, size, color in (
        ("Large warm softbox", (-0.095, -0.075, 0.16), 2.3, 0.17, (1.0, 0.93, 0.84)),
        ("Cool rim", (0.071, 0.075, 0.094), 1.0, 0.12, (0.85, 0.93, 1.0)),
        ("Front fill", (0.060, -0.09, 0.055), 0.34, 0.11, (0.98, 0.98, 1.0)),
    ):
        light = bpy.data.lights.new(name, "AREA")
        light.energy, light.size, light.color = energy, size, color
        obj = bpy.data.objects.new(name, light)
        stage.objects.link(obj)
        obj.location = location
        aim(obj, (0, 0, 0))

    scene.world = bpy.data.worlds.new("Ambient studio")
    scene.world.use_nodes = True
    background = next(node for node in scene.world.node_tree.nodes if node.type == "BACKGROUND")
    background.inputs["Strength"].default_value = 0.27
    scene.render.engine = "CYCLES"
    scene.cycles.samples = 32
    scene.cycles.use_denoising = True
    scene.view_settings.exposure = -0.37
    scene.render.resolution_x = 1100
    scene.render.resolution_y = 1030
    scene.render.resolution_percentage = 100

    for obj in stage.objects:
        obj.hide_set(True)
    for area in bpy.context.screen.areas:
        if area.type == "VIEW_3D":
            view = area.spaces.active
            view.clip_start = 0.001
            view.region_3d.view_rotation = camera.rotation_euler.to_quaternion()
            view.region_3d.view_location = (0, 0, 0.002)
            view.region_3d.view_distance = 0.155
            view.shading.color_type = "MATERIAL"
            view.shading.show_cavity = True
            view.overlay.show_floor = False
            view.overlay.show_axis_x = False
            view.overlay.show_axis_y = False
            view.overlay.show_cursor = False


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    spec = json.loads((ASSET_DIR / "geometry.json").read_text())
    beads = read_layout(spec)
    scene = bpy.context.scene
    scene.name = "Bead snowflake"
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.length_unit = "MILLIMETERS"
    collection = bpy.data.collections.new("Bead snowflake asset")
    scene.collection.children.link(collection)
    collection["dimensions"] = "Nominal photo-based estimates in metres"

    obj = build_snowflake(collection, beads, spec)
    bpy.context.view_layer.update()
    origin = point_in_pitches(spec["origin_axial_qr"])
    for cell in beads:
        x, y = (point_in_pitches(cell) - origin) * spec["pitch_m"]
        assert not obj.ray_cast((x, y, 0.02), (0, 0, -1))[0], cell
    print(f"Verified one manifold mesh with {len(beads)} through-holes")

    write_landmarks(scene, beads, spec)
    add_preview(scene)
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.export_scene.gltf(
        filepath=str(ASSET_DIR / "bead_snowflake.glb"), export_format="GLB", use_selection=True,
    )
    obj.select_set(False)
    bpy.context.view_layer.objects.active = None

    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(ASSET_DIR / "bead_snowflake.blend"))
    if "--" in sys.argv:
        scene.render.filepath = sys.argv[sys.argv.index("--") + 1]
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
