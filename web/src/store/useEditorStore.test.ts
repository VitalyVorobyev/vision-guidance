import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ApiRequestError } from "../lib/apiError";
import type { PreviewSceneResponse, ScenarioConfig } from "../types/api";

/** Check requests the test answers by hand, in any order. */
const pending: {
  config: ScenarioConfig;
  resolve: (r: PreviewSceneResponse) => void;
  reject: (e: unknown) => void;
}[] = [];

/** Requests to read JSON text, answered by hand too. */
const reads: { config: unknown; resolve: (c: ScenarioConfig) => void; reject: (e: unknown) => void }[] = [];

vi.mock("../api/client", () => ({
  api: {
    previewScene: (config: ScenarioConfig) =>
      new Promise((resolve, reject) => pending.push({ config, resolve, reject })),
    readConfig: (config: unknown) =>
      new Promise((resolve, reject) => reads.push({ config, resolve, reject })),
    scenarioConfig: async () => {
      throw new ApiRequestError(null, ["no server"]);
    },
  },
}));

const { CHECK_DELAY_MS, buildCliCommand, slugifyTitle, useEditorStore } = await import("./useEditorStore");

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
      use_delay_filter: false,
      delay_filter: {},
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
});

describe("the server decides whether the draft is valid", () => {
  const accepted = { image_width: 320 } as unknown as PreviewSceneResponse;
  const flush = () => vi.advanceTimersByTimeAsync(0);
  const store = () => useEditorStore.getState();

  beforeEach(() => {
    vi.useFakeTimers();
    pending.length = 0;
    reads.length = 0;
    useEditorStore.setState({ draft: sampleConfig(), entry: null, preview: null });
    void store().requestPreview();
  });
  afterEach(() => vi.useRealTimers());

  it("is checking until the server answers, then valid with a preview", async () => {
    expect(store().check).toEqual({ state: "checking" });
    pending[0]!.resolve(accepted);
    await flush();
    expect(store().check).toEqual({ state: "valid" });
    expect(store().preview).toBe(accepted);
  });

  it("reports the server's messages for a refused configuration and keeps the last preview", async () => {
    pending[0]!.resolve(accepted);
    await flush();
    store().updateDraft((c) => ({ ...c, part_elevation_mm: 200 }));
    await vi.advanceTimersByTimeAsync(CHECK_DELAY_MS);
    pending[1]!.reject(new ApiRequestError(400, ["part_elevation_mm is out of range", "b"]));
    await flush();
    expect(store().check).toEqual({ state: "invalid", messages: ["part_elevation_mm is out of range", "b"] });
    expect(store().preview).toBe(accepted);
  });

  it("calls a configuration unchecked, not invalid, when the server fails or is away", async () => {
    for (const status of [null, 403, 429, 500]) {
      void store().requestPreview();
      pending.pop()!.reject(new ApiRequestError(status, ["busy"]));
      await flush();
      expect(store().check).toEqual({ state: "unavailable", messages: ["busy"] });
    }
  });

  it("sends one request for a burst of edits and is not valid meanwhile", async () => {
    pending[0]!.resolve(accepted);
    await flush();
    for (const mm of [10, 20, 30]) store().updateDraft((c) => ({ ...c, part_elevation_mm: mm }));
    expect(store().check).toEqual({ state: "checking" });
    await vi.advanceTimersByTimeAsync(CHECK_DELAY_MS);
    expect(pending).toHaveLength(2);
    expect(pending[1]!.config.part_elevation_mm).toBe(30);
  });

  it("ignores an answer about an older draft, even before the new one is sent", async () => {
    store().updateDraft((c) => ({ ...c, duration_s: 99 }));
    pending[0]!.resolve(accepted);
    await flush();
    expect(store().check).toEqual({ state: "checking" });
  });

  it("reads JSON text on the server before it becomes the draft", async () => {
    store().setRawJson('{"id":"x"}');
    expect(store().entry).toEqual({ state: "reading" });
    await vi.advanceTimersByTimeAsync(CHECK_DELAY_MS);
    expect(reads[0]!.config).toEqual({ id: "x" });
    const read = { ...sampleConfig(), seed: 77 };
    reads[0]!.resolve(read);
    await flush();
    expect(store()).toMatchObject({ draft: read, entry: null, rawJson: '{"id":"x"}', check: { state: "checking" } });
    expect(pending.pop()!.config).toBe(read);
  });

  it("keeps broken text and the draft apart, and lets nothing overwrite the text", async () => {
    const draft = store().draft;
    store().setRawJson("{ broken");
    await vi.advanceTimersByTimeAsync(CHECK_DELAY_MS);
    expect(reads).toHaveLength(0);
    expect(store().entry).toMatchObject({ state: "refused" });
    store().updateDraft((c) => ({ ...c, seed: 1 }));
    store().formatRawJson();
    expect(store().saveCurrent("x")).toBeNull();
    expect(store()).toMatchObject({ rawJson: "{ broken", draft });
  });

  it("ignores what the server read from older text", async () => {
    void store().openText('{"id":"old"}');
    void store().openText('{"id":"new"}');
    reads[1]!.reject(new ApiRequestError(null, ["no server"]));
    reads[0]!.resolve(sampleConfig());
    await flush();
    expect(store().entry).toEqual({ state: "unavailable", messages: ["no server"] });
  });

  it("says why a preset could not be loaded", async () => {
    await store().loadPreset("e4_eye_in_hand_contour_follow");
    expect(store().loadError).toEqual({ slug: "e4_eye_in_hand_contour_follow", messages: ["no server"] });
    expect(store().loadingConfig).toBe(false);
  });
});
