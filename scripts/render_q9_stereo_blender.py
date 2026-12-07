#!/usr/bin/env python3
"""Render a calibrated Tier C Cycles WristStereo pair (`q9_stereo_tier_c`) for Q9 validation.

Reuses physical Cycles/Raw/BrushedSteel/AnodizedTable utilities from `render_tier_c_blender.py`.
Usage:
    python3 scripts/render_q9_stereo_blender.py --out assets/datasets/q9_stereo_tier_c
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import render_tier_c_blender as rtc  # noqa: E402


def bracket_l_outline_mm(
    outer_w: float = 80.0,
    outer_h: float = 60.0,
    arm: float = 26.0,
    fillet: float = 4.0,
) -> list[list[float]]:
    """Exact filleted BracketL outer polygon matching `vg_eval::pose_reach::PartSpec::default()`."""
    x0, y0 = -0.5 * outer_w, -0.5 * outer_h
    x1, y1 = x0 + outer_w, y0 + outer_h
    xa, ya = x0 + arm, y0 + arm
    corners = [[x0, y0], [x1, y0], [x1, ya], [xa, ya], [xa, y1], [x0, y1]]
    r = max(0.0, min(fillet, 0.5 * arm))
    n = len(corners)
    pts: list[list[float]] = []
    for i in range(n):
        vx, vy = corners[i]
        px, py = corners[(i - 1) % n]
        nx, ny = corners[(i + 1) % n]
        u_px, u_py = px - vx, py - vy
        u_nx, u_ny = nx - vx, ny - vy
        lp = math.hypot(u_px, u_py)
        ln = math.hypot(u_nx, u_ny)
        u_px, u_py = u_px / lp, u_py / lp
        u_nx, u_ny = u_nx / ln, u_ny / ln
        cross = u_nx * u_py - u_ny * u_px
        if r < 1e-6 or cross <= 0.0:
            pts.append([vx, vy])
            continue
        p_in = [vx + u_px * r, vy + u_py * r]
        p_out = [vx + u_nx * r, vy + u_ny * r]
        cx = p_in[0] + u_nx * r
        cy = p_in[1] + u_ny * r
        a0 = math.atan2(p_in[1] - cy, p_in[0] - cx)
        a1 = math.atan2(p_out[1] - cy, p_out[0] - cx)
        d_ang = (a1 - a0) % (2.0 * math.pi)
        if d_ang > math.pi:
            d_ang -= 2.0 * math.pi
        for s in range(9):
            a = a0 + d_ang * (s / 8.0)
            pts.append([cx + r * math.cos(a), cy + r * math.sin(a)])
    return pts


def run_blender_render(out_dir: Path, samples: int, device: str) -> None:
    import bpy  # type: ignore[import-not-found]
    import numpy as np
    from mathutils import Euler, Matrix, Vector  # type: ignore[import-not-found]

    rtc.clear_scene()
    scene = bpy.context.scene
    chosen_dev = rtc.configure_cycles(scene, samples, device)

    w, h = 320, 240
    fx = fy = 450.0
    cx, cy = 160.0, 120.0
    baseline_m = 0.065

    cam_data = bpy.data.cameras.new(name="StereoCam")
    cam_data.sensor_fit = "HORIZONTAL"
    cam_data.sensor_width = 36.0
    cam_data.lens = fx * 36.0 / float(w)
    cam_data.shift_x = (0.5 * w - 0.5 - cx) / float(w)
    cam_data.shift_y = (cy - (0.5 * h - 0.5)) / float(w)
    cam_data.clip_start = 0.02
    cam_data.clip_end = 5.0
    cam_obj = bpy.data.objects.new("StereoCam", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    scene.render.resolution_x = w
    scene.render.resolution_y = h
    scene.render.resolution_percentage = 100
    scene.render.pixel_aspect_x = 1.0
    scene.render.pixel_aspect_y = 1.0
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "BW"
    scene.render.image_settings.color_depth = "8"
    scene.view_settings.view_transform = "Raw"
    scene.view_settings.exposure = 0.0

    world = bpy.data.worlds.new("WorkshopWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.08, 0.08, 0.085, 1.0)
    bg.inputs["Strength"].default_value = 0.32

    table_mat = rtc.make_anodized_table_material("AnodizedTable")
    part_mat = rtc.make_brushed_metal_material("BrushedSteelWorkpiece")

    rtc.add_box("Worktable", (0.60, 0.50, 0.04), (0.0, 0.0, -0.020), Matrix.Identity(4), table_mat)
    # Dark narrow standoff block below the center of the L-bracket so elevation matches a physical fixture.
    rtc.add_box("FixtureBlock", (0.022, 0.022, 0.056), (0.008, -0.006, 0.028), Matrix.Identity(4), table_mat)

    outline_pts = bracket_l_outline_mm()
    thickness_m = 0.003
    part_obj = rtc.build_workpiece_object({"outer": outline_pts, "holes": []}, thickness_m, part_mat)

    # Elevated +60 mm above table, shifted (+12 mm, -8 mm), yaw +18 deg, tilt [6 deg, -4 deg].
    euler_part = Euler((math.radians(6.0), math.radians(-4.0), math.radians(18.0)), "XYZ")
    part_m = Matrix.Translation(Vector((0.012, -0.008, 0.060))) @ euler_part.to_matrix().to_4x4()
    part_obj.matrix_world = part_m

    light_data = bpy.data.lights.new(name="OverheadPanel", type="AREA")
    light_data.shape = "RECTANGLE"
    light_data.size = 0.80
    light_data.size_y = 0.60
    light_data.energy = 15.5
    light_data.color = (1.0, 0.99, 0.97)
    light_obj = bpy.data.objects.new("OverheadPanel", light_data)
    light_obj.matrix_world = Matrix.Translation(Vector((0.0, 0.0, 1.30)))
    bpy.context.collection.objects.link(light_obj)

    # Cameras at Z = 0.45 m looking straight down (-Z): OpenCV rot = RotX(pi).
    opencv_to_blender_cam = Matrix.Diagonal((1.0, -1.0, -1.0, 1.0))
    cam_rot = Matrix.Rotation(math.pi, 4, "X")
    left_cv_m = Matrix.Translation(Vector((-0.5 * baseline_m, 0.0, 0.45))) @ cam_rot
    right_cv_m = Matrix.Translation(Vector((+0.5 * baseline_m, 0.0, 0.45))) @ cam_rot

    out_dir.mkdir(parents=True, exist_ok=True)
    for label, cv_m in [("left", left_cv_m), ("right", right_cv_m)]:
        cam_obj.matrix_world = cv_m @ opencv_to_blender_cam
        bpy.context.view_layer.update()
        tmp_path = out_dir / f"_tmp_{label}.png"
        scene.render.filepath = str(tmp_path)
        bpy.ops.render.render(write_still=True)
        bl_img = bpy.data.images.load(str(tmp_path), check_existing=False)
        px_flat = np.empty(h * w * 4, dtype=np.float32)
        bl_img.pixels.foreach_get(px_flat)
        bpy.data.images.remove(bl_img)
        gray_u8 = np.clip(np.rint(px_flat.reshape(h, w, 4)[::-1, :, 0] * 255.0), 0.0, 255.0).astype(
            np.uint8
        )
        rtc.write_gray_png(out_dir / f"{label}.png", gray_u8)
        tmp_path.unlink(missing_ok=True)

    def mat_to_iso(m: Matrix) -> dict:
        q = m.to_quaternion().normalized()
        t = m.to_translation()
        return {
            "rotation": [float(q.x), float(q.y), float(q.z), float(q.w)],
            "translation": [float(t.x), float(t.y), float(t.z)],
        }

    manifest = {
        "schema": "vg-q9-stereo-tier-c/1",
        "fidelity": "PhysicallyRendered",
        "renderer": "blender_cycles",
        "renderer_version": bpy.app.version_string,
        "device": chosen_dev,
        "samples_per_pixel": samples,
        "camera": {"width": w, "height": h, "fx": fx, "fy": fy, "cx": cx, "cy": cy},
        "baseline_m": baseline_m,
        "world_se3_table": mat_to_iso(Matrix.Identity(4)),
        "world_se3_cam_left": mat_to_iso(left_cv_m),
        "world_se3_cam_right": mat_to_iso(right_cv_m),
        "expected_world_se3_part": mat_to_iso(part_m),
        "left_image": "left.png",
        "right_image": "right.png",
    }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"rendered Q9 Tier C stereo pair into {out_dir} ({chosen_dev}, {samples} spp)")


def main() -> None:
    p = argparse.ArgumentParser(description="Render Q9 Tier C stereo pair via Blender Cycles")
    p.add_argument("--out", default="assets/datasets/q9_stereo_tier_c")
    p.add_argument("--samples", type=int, default=64)
    p.add_argument("--device", default="AUTO", choices=["AUTO", "METAL", "CUDA", "OPTIX", "CPU"])
    args, unknown = p.parse_known_args(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else sys.argv[1:])
    if rtc.IN_BLENDER:
        run_blender_render(Path(args.out).resolve(), args.samples, args.device)
    else:
        blender_bin = rtc.find_blender_binary()
        cmd = [
            blender_bin,
            "--background",
            "--python-exit-code",
            "1",
            "--python",
            str(Path(__file__).resolve()),
            "--",
            "--out",
            args.out,
            "--samples",
            str(args.samples),
            "--device",
            args.device,
        ]
        subprocess.run(cmd, check=True)


if __name__ == "__main__":
    main()
