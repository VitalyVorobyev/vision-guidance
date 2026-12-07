#!/usr/bin/env python3
"""Offline Blender Cycles Tier C renderer for vision-guidance trajectories (R2 / T6).

Usage (from normal Python or Blender background mode):
    python3 scripts/render_tier_c_blender.py \\
        --scene /path/to/blender_scene.json \\
        --out assets/datasets/e4_tier_c_cycles \\
        --samples 64 --device AUTO
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import time
import zlib
from pathlib import Path

try:
    import bpy  # type: ignore[import-not-found]
    import bmesh  # type: ignore[import-not-found]
    from bpy_extras.object_utils import world_to_camera_view  # type: ignore[import-not-found]
    from mathutils import Matrix, Quaternion, Vector  # type: ignore[import-not-found]

    IN_BLENDER = True
except ImportError:
    IN_BLENDER = False


def find_blender_binary() -> str:
    env_bin = os.environ.get("BLENDER_BIN")
    if env_bin and Path(env_bin).exists():
        return env_bin
    which_bin = shutil.which("blender")
    if which_bin:
        return which_bin
    mac_bin = "/Applications/Blender.app/Contents/MacOS/Blender"
    if Path(mac_bin).exists():
        return mac_bin
    raise RuntimeError(
        "Blender executable not found. Set BLENDER_BIN or install Blender 4.x/5.x."
    )


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Render Tier C PNG dataset via Blender Cycles")
    parser.add_argument("--scene", required=True, help="Path to blender_scene.json")
    parser.add_argument("--out", required=True, help="Output Tier C dataset directory")
    parser.add_argument("--samples", type=int, default=64, help="Cycles samples per pixel")
    parser.add_argument(
        "--device",
        default="AUTO",
        choices=["AUTO", "METAL", "CUDA", "OPTIX", "CPU"],
        help="Cycles compute device",
    )
    parser.add_argument(
        "--max-frames",
        type=int,
        default=0,
        help="Optional cap on rendered frames (0 = all exported frames)",
    )
    return parser.parse_args(argv)


def write_gray_png(path: Path, gray_u8: "numpy.ndarray") -> None:
    """Write a 2D uint8 array as a lossless 8-bit grayscale PNG using stdlib zlib."""
    import numpy as np

    h, w = gray_u8.shape
    arr = np.ascontiguousarray(gray_u8, dtype=np.uint8)
    raw_rows = b"".join(b"\x00" + arr[y].tobytes() for y in range(h))

    def chunk(tag: bytes, data: bytes) -> bytes:
        return (
            struct.pack(">I", len(data))
            + tag
            + data
            + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
        )

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0)
    idat = zlib.compress(raw_rows, level=9)
    png_bytes = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png_bytes)


def iso_to_matrix(iso: dict) -> "Matrix":
    qx, qy, qz, qw = [float(v) for v in iso["rotation"]]
    tx, ty, tz = [float(v) for v in iso["translation"]]
    rot = Quaternion((qw, qx, qy, qz)).normalized().to_matrix().to_4x4()
    return Matrix.Translation(Vector((tx, ty, tz))) @ rot


def build_distortion_remap(cam_spec: dict, pad: int) -> "tuple[numpy.ndarray, numpy.ndarray] | None":
    import numpy as np

    dist = cam_spec.get("distortion")
    if not dist:
        return None
    w = int(cam_spec["width"])
    h = int(cam_spec["height"])
    fx = float(cam_spec["fx"])
    fy = float(cam_spec["fy"])
    cx = float(cam_spec["cx"])
    cy = float(cam_spec["cy"])
    k1 = float(dist["k1"])
    k2 = float(dist["k2"])
    k3 = float(dist["k3"])
    p1 = float(dist["p1"])
    p2 = float(dist["p2"])
    iters = max(4, int(dist.get("iters", 8)))

    uu, vv = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    xd = (uu - cx) / fx
    yd = (vv - cy) / fy
    xu = xd.copy()
    yu = yd.copy()
    for _ in range(iters):
        r2 = xu * xu + yu * yu
        radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        dx = 2.0 * p1 * xu * yu + p2 * (r2 + 2.0 * xu * xu)
        dy = p1 * (r2 + 2.0 * yu * yu) + 2.0 * p2 * xu * yu
        xu = (xd - dx) / radial
        yu = (yd - dy) / radial

    u_pin = fx * xu + cx + float(pad)
    v_pin = fy * yu + cy + float(pad)
    return u_pin, v_pin


def distort_forward_point(u_pin: float, v_pin: float, cam_spec: dict) -> tuple[float, float]:
    dist = cam_spec.get("distortion")
    if not dist:
        return u_pin, v_pin
    fx = float(cam_spec["fx"])
    fy = float(cam_spec["fy"])
    cx = float(cam_spec["cx"])
    cy = float(cam_spec["cy"])
    k1 = float(dist["k1"])
    k2 = float(dist["k2"])
    k3 = float(dist["k3"])
    p1 = float(dist["p1"])
    p2 = float(dist["p2"])
    x = (u_pin - cx) / fx
    y = (v_pin - cy) / fy
    r2 = x * x + y * y
    radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
    xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return fx * xd + cx, fy * yd + cy


def bilinear_sample(img_f32: "numpy.ndarray", u_map: "numpy.ndarray", v_map: "numpy.ndarray") -> "numpy.ndarray":
    import numpy as np

    h, w = img_f32.shape
    u = np.clip(u_map, 0.0, float(w - 1))
    v = np.clip(v_map, 0.0, float(h - 1))
    x0 = np.floor(u).astype(np.int32)
    y0 = np.floor(v).astype(np.int32)
    x1 = np.minimum(x0 + 1, w - 1)
    y1 = np.minimum(y0 + 1, h - 1)
    tx = u - x0
    ty = v - y0
    top = img_f32[y0, x0] * (1.0 - tx) + img_f32[y0, x1] * tx
    bot = img_f32[y1, x0] * (1.0 - tx) + img_f32[y1, x1] * tx
    out = (top * (1.0 - ty) + bot * ty) * 255.0
    return np.clip(np.rint(out), 0.0, 255.0).astype(np.uint8)


def clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def make_brushed_metal_material(name: str) -> "bpy.types.Material":
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = (0.55, 0.57, 0.60, 1.0)
    bsdf.inputs["Metallic"].default_value = 0.45
    bsdf.inputs["Roughness"].default_value = 0.42
    if "Anisotropic" in bsdf.inputs:
        bsdf.inputs["Anisotropic"].default_value = 0.60

    tex_coord = nt.nodes.new("ShaderNodeTexCoord")
    mapping = nt.nodes.new("ShaderNodeMapping")
    mapping.inputs["Scale"].default_value = (12.0, 140.0, 12.0)
    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 28.0
    noise.inputs["Detail"].default_value = 6.0

    ramp = nt.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.2
    ramp.color_ramp.elements[0].color = (0.34, 0.34, 0.34, 1.0)
    ramp.color_ramp.elements[1].position = 0.85
    ramp.color_ramp.elements[1].color = (0.50, 0.50, 0.50, 1.0)

    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.14
    bump.inputs["Distance"].default_value = 0.00012

    nt.links.new(tex_coord.outputs["Object"], mapping.inputs["Vector"])
    nt.links.new(mapping.outputs["Vector"], noise.inputs["Vector"])
    nt.links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    nt.links.new(ramp.outputs["Color"], bsdf.inputs["Roughness"])
    nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return mat


def make_anodized_table_material(name: str) -> "bpy.types.Material":
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = (0.045, 0.048, 0.055, 1.0)
    bsdf.inputs["Metallic"].default_value = 0.12
    bsdf.inputs["Roughness"].default_value = 0.65

    tex_coord = nt.nodes.new("ShaderNodeTexCoord")
    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 180.0
    noise.inputs["Detail"].default_value = 5.0
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.06
    bump.inputs["Distance"].default_value = 0.00015

    nt.links.new(tex_coord.outputs["Object"], noise.inputs["Vector"])
    nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    return mat


def make_matte_material(name: str, color: tuple[float, float, float, float], roughness: float) -> "bpy.types.Material":
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = color
    bsdf.inputs["Metallic"].default_value = 0.1
    bsdf.inputs["Roughness"].default_value = roughness
    return mat


def build_workpiece_object(outline_mm: dict, thickness_m: float, mat: "bpy.types.Material") -> "bpy.types.Object":
    curve_data = bpy.data.curves.new(name="WorkpieceCurve", type="CURVE")
    curve_data.dimensions = "2D"
    curve_data.fill_mode = "BOTH"
    curve_data.extrude = thickness_m * 0.5
    curve_data.bevel_depth = 0.00018
    curve_data.bevel_resolution = 2

    def add_loop(pts_mm: list[list[float]]) -> None:
        spline = curve_data.splines.new("POLY")
        spline.points.add(len(pts_mm) - 1)
        for i, (px, py) in enumerate(pts_mm):
            spline.points[i].co = (px * 1e-3, py * 1e-3, 0.0, 1.0)
        spline.use_cyclic_u = True

    add_loop(outline_mm["outer"])
    for hole in outline_mm.get("holes", []):
        if len(hole) >= 3:
            add_loop(hole)

    curve_obj = bpy.data.objects.new("WorkpieceCurveObj", curve_data)
    bpy.context.collection.objects.link(curve_obj)
    bpy.context.view_layer.objects.active = curve_obj
    curve_obj.select_set(True)
    bpy.ops.object.convert(target="MESH")
    part_obj = bpy.context.active_object
    part_obj.name = "Workpiece"
    # Extruded curve spans [-thickness/2, +thickness/2] around Z=0 -> shift down so top face sits at z=0.0.
    for v in part_obj.data.vertices:
        v.co.z -= thickness_m * 0.5
    part_obj.data.materials.append(mat)
    return part_obj


def add_box(
    name: str,
    size_xyz: tuple[float, float, float],
    local_offset: tuple[float, float, float],
    world_matrix: "Matrix",
    mat: "bpy.types.Material",
) -> "bpy.types.Object":
    mesh = bpy.data.meshes.new(name + "_mesh")
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co.x = v.co.x * size_xyz[0] + local_offset[0]
        v.co.y = v.co.y * size_xyz[1] + local_offset[1]
        v.co.z = v.co.z * size_xyz[2] + local_offset[2]
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    obj.matrix_world = world_matrix
    obj.data.materials.append(mat)
    bpy.context.collection.objects.link(obj)
    return obj


def load_ur5e_links(repo_root: Path) -> dict[str, "bpy.types.Object"]:
    manifest_path = repo_root / "assets" / "robots" / "ur5e" / "robot.json"
    links_map: dict[str, bpy.types.Object] = {}
    if not manifest_path.exists():
        return links_map
    manifest = json.loads(manifest_path.read_text())
    robot_dir = manifest_path.parent
    for entry in manifest.get("visuals", []):
        link_name = entry["link"]
        glb_path = robot_dir / entry["mesh"]
        if not glb_path.exists():
            continue
        before = set(bpy.data.objects.keys())
        bpy.ops.import_scene.gltf(filepath=str(glb_path))
        new_objs = [bpy.data.objects[k] for k in bpy.data.objects.keys() if k not in before]
        mesh_objs = [o for o in new_objs if o.type == "MESH"]
        if not mesh_objs:
            for o in new_objs:
                bpy.data.objects.remove(o, do_unlink=True)
            continue
        for o in mesh_objs:
            bpy.ops.object.select_all(action="DESELECT")
            o.select_set(True)
            bpy.context.view_layer.objects.active = o
            bpy.ops.object.parent_clear(type="CLEAR_KEEP_TRANSFORM")
            bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
        bpy.ops.object.select_all(action="DESELECT")
        for o in mesh_objs:
            o.select_set(True)
        bpy.context.view_layer.objects.active = mesh_objs[0]
        if len(mesh_objs) > 1:
            bpy.ops.object.join()
        root_mesh = bpy.context.active_object
        root_mesh.name = f"ur5e_{link_name}"
        after_names = [k for k in bpy.data.objects.keys() if k not in before]
        for obj_name in after_names:
            obj = bpy.data.objects.get(obj_name)
            if obj is not None and obj != root_mesh:
                bpy.data.objects.remove(obj, do_unlink=True)
        links_map[link_name] = root_mesh
    return links_map


def configure_cycles(scene: "bpy.types.Scene", samples: int, device_pref: str) -> str:
    scene.render.engine = "CYCLES"
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 6
    scene.cycles.diffuse_bounces = 3
    scene.cycles.glossy_bounces = 4

    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.refresh_devices()
    chosen_device = "CPU"
    if device_pref == "AUTO":
        candidates = ["METAL", "OPTIX", "CUDA"]
    elif device_pref == "CPU":
        candidates = []
    else:
        candidates = [device_pref]

    for dev_type in candidates:
        try:
            prefs.compute_device_type = dev_type
            prefs.get_devices()
            matching = [d for d in prefs.devices if d.type == dev_type]
            if matching:
                for d in prefs.devices:
                    d.use = d.type == dev_type or d.type == "CPU"
                scene.cycles.device = "GPU"
                chosen_device = dev_type
                break
        except Exception:
            continue

    if chosen_device == "CPU":
        scene.cycles.device = "CPU"
    return chosen_device


def render_scene(args: argparse.Namespace) -> None:
    import numpy as np

    scene_path = Path(args.scene).resolve()
    out_dir = Path(args.out).resolve()
    repo_root = Path(__file__).resolve().parent.parent
    data = json.loads(scene_path.read_text())

    clear_scene()
    scene = bpy.context.scene
    chosen_device = configure_cycles(scene, args.samples, args.device)

    cam_spec = data["camera"]
    w = int(cam_spec["width"])
    h = int(cam_spec["height"])
    fx = float(cam_spec["fx"])
    fy = float(cam_spec["fy"])
    cx = float(cam_spec["cx"])
    cy = float(cam_spec["cy"])

    has_dist = cam_spec.get("distortion") is not None
    pad = 32 if has_dist else 0
    w_r = w + 2 * pad
    h_r = h + 2 * pad
    cx_r = cx + float(pad)
    cy_r = cy + float(pad)

    cam_data = bpy.data.cameras.new(name="EihCamera")
    cam_data.sensor_fit = "HORIZONTAL"
    cam_data.sensor_width = 36.0
    cam_data.lens = fx * 36.0 / float(w_r)
    cam_data.shift_x = (0.5 * w_r - 0.5 - cx_r) / float(w_r)
    cam_data.shift_y = (cy_r - (0.5 * h_r - 0.5)) / float(w_r)
    cam_data.clip_start = 0.02
    cam_data.clip_end = 10.0
    cam_obj = bpy.data.objects.new("EihCamera", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    scene.render.resolution_x = w_r
    scene.render.resolution_y = h_r
    scene.render.resolution_percentage = 100
    scene.render.pixel_aspect_x = 1.0
    scene.render.pixel_aspect_y = fx / fy
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "BW"
    scene.render.image_settings.color_depth = "8"
    scene.view_settings.view_transform = "Raw"
    scene.view_settings.exposure = 0.0

    # Neutral workshop world lighting (low linear ambient so anodized table stays dark ~25-55 DN)
    world = bpy.data.worlds.new("WorkshopWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.08, 0.08, 0.085, 1.0)
    bg.inputs["Strength"].default_value = 0.32

    cell = data["cell"]
    world_se3_table = iso_to_matrix(cell["world_se3_table"])
    table_mat = make_anodized_table_material("AnodizedTable")
    part_mat = make_brushed_metal_material("BrushedSteelWorkpiece")
    floor_mat = make_matte_material("WorkshopFloor", (0.10, 0.10, 0.11, 1.0), 0.75)

    t_w, t_h = [float(v) for v in cell["table_size_m"]]
    thickness_m = float(cell["part_thickness_m"])
    add_box(
        "Worktable",
        (t_w, t_h, 0.04),
        (0.0, 0.0, -thickness_m - 0.02),
        world_se3_table,
        table_mat,
    )
    ped_w, ped_h = [float(v) for v in cell["pedestal_size_m"]]
    floor_z = float(cell["floor_z_world_m"])
    add_box(
        "Pedestal",
        (ped_w, ped_h, abs(floor_z)),
        (0.0, 0.0, floor_z * 0.5),
        Matrix.Identity(4),
        floor_mat,
    )
    add_box(
        "Floor",
        (4.0, 4.0, 0.05),
        (0.0, 0.0, floor_z - 0.025),
        Matrix.Identity(4),
        floor_mat,
    )

    part_obj = build_workpiece_object(data["part_outline_mm"], thickness_m, part_mat)

    light_data = bpy.data.lights.new(name="OverheadPanel", type="AREA")
    light_data.shape = "RECTANGLE"
    light_data.size = float(cell["light_size_m"][0])
    light_data.size_y = float(cell["light_size_m"][1])
    light_data.energy = 15.5
    light_data.color = (1.0, 0.99, 0.97)
    light_obj = bpy.data.objects.new("OverheadPanel", light_data)
    light_obj.matrix_world = world_se3_table @ iso_to_matrix(cell["light_table_se3_panel"])
    bpy.context.collection.objects.link(light_obj)

    ur5e_links = load_ur5e_links(repo_root)

    # OpenCV (+Z forward, +Y down) -> Blender camera (-Z forward, +Y up)
    opencv_to_blender_cam = Matrix.Diagonal((1.0, -1.0, -1.0, 1.0))

    remap = build_distortion_remap(cam_spec, pad)
    frames = data["frames"]
    if args.max_frames > 0:
        frames = frames[: args.max_frames]

    out_frames_dir = out_dir / "frames"
    out_frames_dir.mkdir(parents=True, exist_ok=True)
    tmp_raw_png = out_dir / "_tmp_pinhole.png"

    max_pinhole_err_px = 0.0
    max_dist_err_px = 0.0
    t0 = time.perf_counter()

    for idx, frame in enumerate(frames):
        part_m = iso_to_matrix(frame["true_world_se3_object"])
        cam_m = iso_to_matrix(frame["true_world_se3_camera"])
        part_obj.matrix_world = part_m
        cam_obj.matrix_world = cam_m @ opencv_to_blender_cam
        cam_pos = cam_m.to_translation()

        pose_by_name = {lp["name"]: iso_to_matrix(lp["world_se3_link"]) for lp in frame.get("link_poses", [])}
        for link_name, mesh_obj in ur5e_links.items():
            if link_name in pose_by_name:
                m_link = pose_by_name[link_name]
                mesh_obj.matrix_world = m_link
                # Avoid blocking EIH lens from inside the wrist housing.
                dist_cam = (m_link.to_translation() - cam_pos).length
                mesh_obj.hide_render = dist_cam < 0.08
            else:
                mesh_obj.hide_render = True

        bpy.context.view_layer.update()

        if idx == 0:
            for vert_mm, exp_pin, exp_dist in zip(
                frame["check_vertices_obj_mm"],
                frame["pinhole_check_pixels"],
                frame["expected_check_pixels"],
            ):
                p_world = part_m @ Vector((vert_mm[0] * 1e-3, vert_mm[1] * 1e-3, 0.0))
                ndc = world_to_camera_view(scene, cam_obj, p_world)
                u_b = ndc.x * float(w_r) - 0.5 - float(pad)
                v_b = (1.0 - ndc.y) * float(h_r) - 0.5 - float(pad)
                err_pin = math.hypot(u_b - exp_pin[0], v_b - exp_pin[1])
                max_pinhole_err_px = max(max_pinhole_err_px, err_pin)
                u_d, v_d = distort_forward_point(u_b, v_b, cam_spec)
                err_d = math.hypot(u_d - exp_dist[0], v_d - exp_dist[1])
                max_dist_err_px = max(max_dist_err_px, err_d)

            print(
                f"[blender-tier-c] Frame 0 camera alignment: pinhole_max_err={max_pinhole_err_px:.4f}px "
                f"distorted_max_err={max_dist_err_px:.4f}px device={chosen_device}"
            )
            if max_dist_err_px > 0.5:
                raise RuntimeError(
                    f"Camera alignment check failed: distorted error {max_dist_err_px:.4f}px > 0.5px"
                )

        scene.render.filepath = str(tmp_raw_png)
        bpy.ops.render.render(write_still=True)

        bl_img = bpy.data.images.load(str(tmp_raw_png), check_existing=False)
        px_flat = np.empty(w_r * h_r * 4, dtype=np.float32)
        bl_img.pixels.foreach_get(px_flat)
        bpy.data.images.remove(bl_img)

        # Blender stores pixels bottom-to-top -> flip vertically so row 0 is image top (+Y down).
        img_top = px_flat.reshape(h_r, w_r, 4)[::-1, :, 0]
        if remap is not None:
            u_map, v_map = remap
            out_u8 = bilinear_sample(img_top, u_map, v_map)
        else:
            out_u8 = np.clip(np.rint(img_top * 255.0), 0.0, 255.0).astype(np.uint8)

        out_path = out_dir / frame["image_path"]
        write_gray_png(out_path, out_u8)

    if tmp_raw_png.exists():
        tmp_raw_png.unlink()

    wall_s = time.perf_counter() - t0
    manifest = dict(data["manifest_template"])
    manifest["frames"] = manifest["frames"][: len(frames)]
    manifest["provenance"] = {
        "renderer": "blender_cycles",
        "renderer_version": bpy.app.version_string,
        "samples_per_pixel": args.samples,
        "device": chosen_device,
        "source_scenario": data["scenario_id"],
        "seed": data["seed"],
        "notes": (
            f"Rendered {len(frames)} frames in {wall_s:.2f}s on {chosen_device}; "
            f"frame0 pinhole_err={max_pinhole_err_px:.4f}px, distorted_err={max_dist_err_px:.4f}px; "
            f"ur5e_links_loaded={len(ur5e_links)}"
        ),
    }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(
        f"[blender-tier-c] Wrote {len(frames)} Tier C Cycles frames to {out_dir} in {wall_s:.2f}s"
    )


def main() -> None:
    if IN_BLENDER:
        argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
        args = parse_args(argv)
        render_scene(args)
    else:
        args = parse_args(sys.argv[1:])
        blender_bin = find_blender_binary()
        cmd = [
            blender_bin,
            "--background",
            "--factory-startup",
            "--python",
            str(Path(__file__).resolve()),
            "--",
            "--scene",
            args.scene,
            "--out",
            args.out,
            "--samples",
            str(args.samples),
            "--device",
            args.device,
            "--max-frames",
            str(args.max_frames),
        ]
        subprocess.run(cmd, check=True)


if __name__ == "__main__":
    main()
