import { describe, expect, it } from "vitest";
import { buildCliCommand, slugifyTitle, validateDraftLocal } from "./useEditorStore";
import type { ScenarioConfig } from "../types/api";

function sampleConfig(): ScenarioConfig {
  return {
    id: "e5_tilted_plane_laser",
    fidelity: "synthetic_image",
    seed: 501,
    dt_s: 0.01,
    duration_s: 3.2,
    controller: "contour_closed_loop",
    initial_offset_mm_deg: [0, 0, 0, 0],
    initial_object_pose: { x_m: 0, y_m: 0, yaw_rad: 0 },
    object_motion: { type: "static" },
    timing: {
      camera_fps: 20,
      delay_s: 0.015,
      jitter_s: 0,
      dropout_windows: [],
      random_dropout_prob: 0,
      pixel_noise_std_px: 0.15,
    },
    calibration_mismatch: {
      eih_dx_mm: 0,
      eih_dy_mm: 0,
      eih_dz_mm: 0,
      eih_dyaw_deg: 0,
    },
    actuator: {
      velocity_scale: 0.5,
      accel_scale: 0.6,
      position_margin_rad: 0.05,
      tau_servo_s: 0,
      command_delay_steps: 0,
      repeatability_std_rad: 0,
      joint_bias_rad: [],
    },
    pbvs: { gain_pos: 2.5, gain_rot: 2.5, converge_pos_mm: 0.2, converge_rot_deg: 0.2, safety: {}, dls: {} },
    ibvs: {
      gain: 2.2,
      assumed_depth_m: 0.35,
      interaction_damping: 0.06,
      converge_pixel_rms: 0.5,
      safety: {},
      dls: {},
    },
    contour: {
      nominal_speed_m_s: 0.045,
      desired_lateral_offset_mm: 0,
      desired_standoff_m: 0.35,
      gain_lateral: 4,
      gain_standoff: 3,
      gain_yaw: 3.5,
      curvature_slowdown_mm: 20,
      uncertainty_policy: "nominal",
      uncertainty_slowdown_per_mm: 1.2,
      max_sigma_lat_mm: 3.5,
      mahalanobis_gate_sq: 11.34,
      prior_sigma_lat_mm: 1.5,
      use_delay_filter: false,
      delay_filter: {},
      active_view: {},
      safety: {},
      dls: {},
    },
    shape_preset: "kidney",
    contour_offset_mm: 0,
    render_occlusion_window: null,
    render: {
      bg_dn: 42,
      fg_dn: 192,
      edge_sigma_mm: 0.24,
      grad_x_dn_per_m: 15,
      noise_std_dn: 2,
      occlusion_rect_px: null,
      fg_texture_amp_dn: 0,
      bg_texture_amp_dn: 0,
      texture_freq_per_mm: 0.25,
      glare_spots: [],
      motion_blur_samples: 1,
      shading: "lit",
    },
    global_reloc_fps: 0,
    global_reloc_delay_s: 0.08,
    inject_false_proposals: false,
    external_prior_mode: { mode: "otsu" },
    laser_mismatch: {
      normal_tilt_deg: 0,
      offset_mm: 0,
      force_grazing_incidence: false,
    },
    surface_3d: {
      kind: "tilted_plane_seam",
      origin_world_m: [0.5, 0, 0.015],
      tilt_x_deg: 9,
      tilt_y_deg: -10,
      seam_half_length_m: 0.14,
      groove_depth_m: 0.0035,
      groove_half_width_m: 0.0055,
    },
    custom_title: "Steep V-Groove Test",
    gate: {
      max_cross_track_rms_mm: 0.6,
      max_final_pos_mm: null,
      max_yaw_rms_deg: 2.5,
      max_standoff_rms_mm: 0.6,
      expect_stopped: false,
    },
  };
}

describe("useEditorStore helpers", () => {
  it("validates healthy configs with zero errors", () => {
    expect(validateDraftLocal(sampleConfig())).toEqual([]);
  });

  it("flags out-of-range duration, occlusion window, and surface tilt", () => {
    const bad = sampleConfig();
    bad.duration_s = 0.05;
    bad.render_occlusion_window = [2.0, 1.0];
    if (bad.surface_3d?.kind === "tilted_plane_seam") {
      bad.surface_3d.tilt_x_deg = 60;
    }
    const errs = validateDraftLocal(bad);
    expect(errs.some((e) => e.includes("duration_s"))).toBe(true);
    expect(errs.some((e) => e.includes("render_occlusion_window"))).toBe(true);
    expect(errs.some((e) => e.includes("tilt"))).toBe(true);
  });

  it("validates new joint surfaces and laser control bounds", () => {
    const lap = sampleConfig();
    lap.surface_3d = {
      kind: "lap_joint_seam",
      origin_world_m: [0.5, 0, 0.015],
      tilt_x_deg: 7,
      tilt_y_deg: -8,
      seam_half_length_m: 0.14,
      step_height_m: 0.004,
    };
    expect(validateDraftLocal(lap)).toEqual([]);

    const fillet = sampleConfig();
    fillet.surface_3d = {
      kind: "fillet_corner_seam",
      origin_world_m: [0.5, 0, 0.015],
      tilt_x_deg: 6,
      tilt_y_deg: -7,
      seam_half_length_m: 0.14,
      dihedral_deg: 170,
    };
    expect(validateDraftLocal(fillet).some((e) => e.includes("dihedral_deg"))).toBe(true);
  });

  it("slugifies titles cleanly and formats reproducible CLI commands", () => {
    expect(slugifyTitle("Steep V-Groove Test!")).toBe("steep_v_groove_test");
    expect(buildCliCommand(sampleConfig())).toBe(
      "cargo run --release -p vg-cli -- run --config steep_v_groove_test.json",
    );
    const stereo = sampleConfig();
    stereo.stereo_rig = "wrist_stereo";
    stereo.part_elevation_mm = 60;
    stereo.part_tilt_deg = [6, -4];
    expect(buildCliCommand(stereo)).toBe(
      "cargo run --release -p vg-cli -- run --config steep_v_groove_test.json --stereo wrist --elevation-mm 60 --tilt-deg 6,-4",
    );
  });

  it("validates stereo part elevation and tilt bounds", () => {
    const bad = sampleConfig();
    bad.part_elevation_mm = 200;
    bad.part_tilt_deg = [30, 0];
    const errs = validateDraftLocal(bad);
    expect(errs.some((e) => e.includes("part_elevation_mm"))).toBe(true);
    expect(errs.some((e) => e.includes("part_tilt_deg"))).toBe(true);
  });
});
