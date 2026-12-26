// @vitest-environment happy-dom
/**
 * Every number of the Editor's form: what is typed, and the one place in the configuration it
 * lands in, in the configuration's unit. A field without a row fails the test.
 */
import { type ComponentType, act, useState } from "react";
import { type Root, createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import type { LaserSensorMode, ObjectMotion, RunResponse, ScenarioConfig, Surface3D } from "../../types/api";
import e4 from "../../types/__fixtures__/runResponse.e4";
import g7 from "../../types/__fixtures__/runResponse.g7";
import { configFamily, taskOf } from "../../lib/runFamily";
import { type SectionProps, laserOf } from "./shared";

vi.mock("../../api/client", () => ({ api: { workpieces: () => new Promise(() => {}) } }));

const { ControlSection } = await import("./ControlSection");
const { SceneSection } = await import("./SceneSection");
const { SensorsSection } = await import("./SensorsSection");
const { TaskSection } = await import("./TaskSection");

const TABS: Record<string, ComponentType<SectionProps>> = {
  task: TaskSection,
  scene: SceneSection,
  sensors: SensorsSection,
  control: ControlSection,
};

/**
 * `[tab, label, typed, path, value]`; a slider takes one of its track's ends. A tab written
 * `tab/family` holds for that family only, before the row of the tab itself.
 */
type Row = readonly [tab: string, label: string, typed: number, path: string, value: number, also?: string];

const ROWS: readonly Row[] = [
  ["task", "Duration (s)", 7, "duration_s", 7],
  ["task", "dt (s)", 0.004, "dt_s", 0.004],
  ["task", "Seed", 77, "seed", 77],
  ["task", "Max cross-track RMS (mm)", 1.7, "gate.max_cross_track_rms_mm", 1.7],
  ["task", "Max yaw RMS (°)", 1.7, "gate.max_yaw_rms_deg", 1.7],
  ["task", "Max tilt RMS (°)", 1.7, "gate.max_tilt_rms_deg", 1.7],
  ["task", "Max normal error RMS (°)", 1.7, "gate.max_normal_rms_deg", 1.7],
  ["task", "Max rotation about normal RMS (°)", 1.7, "gate.max_yaw_rms_deg", 1.7],
  ["task", "Max standoff RMS (mm)", 1.7, "gate.max_standoff_rms_mm", 1.7],
  ["task", "Max final pos error (mm)", 1.7, "gate.max_final_pos_mm", 1.7],
  ["task", "Max cross-track before the loss (mm)", 1.7, "gate.max_cross_track_before_event_mm", 1.7],
  ["task", "Max yaw before the loss (°)", 1.7, "gate.max_yaw_before_event_deg", 1.7],

  ["scene/object_follow", "Part X (mm)", 12.5, "task.initial_object_pose.x_m", 0.0125],
  ["scene/object_follow", "Part Y (mm)", -12.5, "task.initial_object_pose.y_m", -0.0125],
  ["scene/object_follow", "Part yaw (°)", 90, "task.initial_object_pose.yaw_rad", Math.PI / 2],
  ["scene/pose_reach", "Elevation (mm)", 60, "task.part_elevation_mm", 60],
  ["scene/pose_reach", "Plane roll (°)", 6, "task.part_tilt_deg.0", 6],
  ["scene/pose_reach", "Plane pitch (°)", -4, "task.part_tilt_deg.1", -4],
  ["scene", "Part X (mm)", 12.5, "initial_object_pose.x_m", 0.0125],
  ["scene", "Part Y (mm)", -12.5, "initial_object_pose.y_m", -0.0125],
  ["scene", "Part yaw (°)", 90, "initial_object_pose.yaw_rad", Math.PI / 2],
  ["scene", "Elevation (mm)", 60, "part_elevation_mm", 60],
  ["scene", "Plane roll (°)", 6, "part_tilt_deg.0", 6],
  ["scene", "Plane pitch (°)", -4, "part_tilt_deg.1", -4],
  // The controller follows the offset contour, so both change.
  ["scene", "Contour offset (mm)", 2.5, "contour_offset_mm", 2.5, "contour.desired_lateral_offset_mm"],
  ["scene", "Start ΔZ (mm)", 35, "initial_offset_mm_deg.2", 35],

  ["scene", "At (s)", 1.2, "object_motion.at_s", 1.2],
  ["scene", "ΔY (mm)", 3, "object_motion.delta_y_mm", 3],
  ["scene", "ΔYaw (°)", 8, "object_motion.delta_yaw_deg", 8],
  ["scene", "Vx (mm/s)", 11, "object_motion.vx_mm_s", 11],
  ["scene", "Vy (mm/s)", 12, "object_motion.vy_mm_s", 12],
  ["scene", "ω (°/s)", 13, "object_motion.omega_deg_s", 13],
  ["scene", "Amp Y (mm)", 14, "object_motion.amp_y_mm", 14],
  ["scene", "Freq (Hz)", 1.5, "object_motion.freq_hz", 1.5],
  ["scene", "Start (s)", 0.9, "object_motion.start_s", 0.9],

  ["scene", "Conveyor X (mm/s)", 21, "object_motion.conveyor_vx_mm_s", 21],
  ["scene", "Conveyor Y (mm/s)", 22, "object_motion.conveyor_vy_mm_s", 22],
  ["scene", "Turntable (°/s)", 23, "object_motion.turntable_deg_s", 23],
  ["scene", "Wobble roll (°)", 24, "object_motion.wobble_roll_deg", 24],
  ["scene", "Wobble pitch (°)", 25, "object_motion.wobble_pitch_deg", 25],
  ["scene", "Wobble rate (Hz)", 2.6, "object_motion.wobble_freq_hz", 2.6],
  ["scene", "Heave (mm)", 27, "object_motion.heave_amp_mm", 27],
  ["scene", "Heave rate (Hz)", 2.8, "object_motion.heave_freq_hz", 2.8],
  ["scene", "Rest height (mm)", 129, "object_motion.base_height_mm", 129],
  ["scene", "Moves from (s)", 3.1, "object_motion.start_s", 3.1],

  ["scene", "Cylinder radius", 600, "task.surface_3d.radius_m", 0.6],
  ["scene", "Roll angle", 25, "task.surface_3d.roll_deg", 25],
  ["scene", "Tilt X (roll)", 25, "task.surface_3d.tilt_x_deg", 25],
  ["scene", "Tilt Y (pitch)", -25, "task.surface_3d.tilt_y_deg", -25],
  ["scene", "Seam ±len (mm)", 175, "task.surface_3d.seam_half_length_m", 0.175],
  ["scene", "Groove depth (mm)", 4.25, "task.surface_3d.groove_depth_m", 0.00425],
  ["scene", "Half-width (mm)", 6.5, "task.surface_3d.groove_half_width_m", 0.0065],
  ["scene", "Step height (mm)", 5.5, "task.surface_3d.step_height_m", 0.0055],
  ["scene", "Dihedral (°)", 95, "task.surface_3d.dihedral_deg", 95],
  ["scene", "S-amp (mm)", 18, "task.surface_3d.lateral_amp_m", 0.018],
  ["scene", "Max depth (mm)", 5.2, "task.surface_3d.groove_depth_max_m", 0.0052],
  ["scene", "Panel ΔX (mm)", 31, "task.laser.panel_pose_offset_mm_deg.0", 31],
  ["scene", "Panel ΔY (mm)", 32, "task.laser.panel_pose_offset_mm_deg.1", 32],
  ["scene", "Panel ΔYaw (°)", 13, "task.laser.panel_pose_offset_mm_deg.2", 13],

  ["sensors", "Camera FPS", 60, "timing.camera_fps", 60],
  ["sensors", "Delay", 200, "timing.delay_s", 0.2],
  ["sensors", "Timing jitter", 50, "timing.jitter_s", 0.05],
  ["sensors", "Pixel noise", 2, "timing.pixel_noise_std_px", 2],
  ["sensors", "Start (s)", 0.3, "render_occlusion_window.0", 0.3],
  ["sensors", "End (s)", 1.9, "render_occlusion_window.1", 1.9],
  ["sensors", "Wrist baseline err (mm)", 1.1, "stereo_mismatch.eih_baseline_mm", 1.1],
  ["sensors", "Wrist pitch drift (°)", 1.2, "stereo_mismatch.eih_pitch_deg", 1.2],
  ["sensors", "Wrist vergence err (°)", 1.3, "stereo_mismatch.eih_vergence_deg", 1.3],
  ["sensors", "Ceiling pitch drift (°)", 1.4, "stereo_mismatch.ext_pitch_deg", 1.4],
  ["sensors", "Power", 60, "render.photometric.total_optical_power_w", 60],
  ["sensors", "Exposure", 15, "render.photometric.exposure_ms", 15],
  ["sensors", "f-number", 11, "render.photometric.f_number", 11],
  ["sensors", "Readout noise", 12, "render.noise_std_dn", 12],
  ["sensors", "Part albedo (fg)", 240, "render.fg_dn", 240],
  ["sensors", "Fg texture", 60, "render.fg_texture_amp_dn", 60],
  ["sensors", "Bg clutter", 60, "render.bg_texture_amp_dn", 60],
  ["sensors", "EIH ΔX", 10, "calibration_mismatch.eih_dx_mm", 10],
  ["sensors", "EIH ΔY", 10, "calibration_mismatch.eih_dy_mm", 10],
  ["sensors", "EIH ΔZ", 15, "calibration_mismatch.eih_dz_mm", 15],
  ["sensors", "EIH ΔYaw", -5, "calibration_mismatch.eih_dyaw_deg", -5],
  ["sensors", "Laser tilt", 5, "task.laser_mismatch.normal_tilt_deg", 5],
  ["sensors", "Laser offset", 10, "task.laser_mismatch.offset_mm", 10],
  ["sensors", "Ghost stripe", 100, "task.laser.hazards.ghost_reflection_strength", 1],
  ["sensors", "Spatter sparks", 12, "task.laser.hazards.spatter_blob_count", 12],

  ["control", "Speed", 100, "contour.nominal_speed_m_s", 0.1],
  ["control", "Stand-off", 550, "contour.desired_standoff_m", 0.55],
  ["control", "Tool gap", 50, "tool_gap_mm", 50],
  ["control", "Lateral gain", 10, "contour.gain_lateral", 10],
  ["control", "Yaw gain", 0.5, "contour.gain_yaw", 0.5],
  ["control/laser", "Speed", 100, "task.laser.control.nominal_speed_m_s", 0.1],
  ["control/laser", "Stand-off", 550, "task.laser.control.desired_standoff_m", 0.55],
  ["control", "Tool look-ahead", 40, "task.laser.control.tool_lookahead_m", 0.04],
  ["control", "Watchdog px limit", 10, "task.laser.control.watchdog_max_residual_px", 10],
  ["control", "Velocity scale", 100, "actuator.velocity_scale", 1],
  ["control", "Accel scale", 100, "actuator.accel_scale", 1],
  ["control", "Servo lag τ", 120, "actuator.tau_servo_s", 0.12],
  ["control", "Cmd delay (steps)", 4, "actuator.command_delay_steps", 4],
];

const configOf = (run: unknown) => structuredClone((run as RunResponse).log.config) as unknown as ScenarioConfig;

/** `cfg` with every optional number of the form switched on. */
function withAllFields(cfg: ScenarioConfig): ScenarioConfig {
  return {
    ...cfg,
    gate: { ...cfg.gate, max_cross_track_rms_mm: 1, max_yaw_rms_deg: 1, max_tilt_rms_deg: 1, max_normal_rms_deg: 1, max_standoff_rms_mm: 1, max_final_pos_mm: 1 },
    render_occlusion_window: [0.5, 0.7],
    stereo_rig: "dual_stereo",
    render: { ...cfg.render, shading: "photometric" },
  };
}
const contour = withAllFields(configOf(e4));
const platform = withAllFields(configOf(g7));
const moving = (object_motion: ObjectMotion): ScenarioConfig => ({ ...contour, object_motion });
const at = { origin_world_m: [0.5, 0, 0.015] as [number, number, number], seam_half_length_m: 0.14 };
const tilt = { ...at, tilt_x_deg: 7, tilt_y_deg: -8 };
const seam = (surface_3d: Surface3D, sensor_mode: LaserSensorMode = "wrist_only"): ScenarioConfig => {
  const laser_mismatch = { normal_tilt_deg: 0, offset_mm: 0, force_grazing_incidence: false };
  return { ...contour, task: { kind: "seam", surface_3d, laser: { ...laserOf(contour), sensor_mode }, laser_mismatch } };
};

const SCENARIOS: Record<string, ScenarioConfig> = {
  "contour, step shift": moving({ type: "step_shift", at_s: 2, delta_x_mm: 1, delta_y_mm: 4.5, delta_yaw_deg: 2 }),
  "contour, constant velocity": moving({ type: "constant_velocity", vx_mm_s: 1, vy_mm_s: 6, omega_deg_s: 1.5 }),
  "contour, sinusoid": moving({ type: "sinusoidal", amp_y_mm: 4, freq_hz: 0.6, start_s: 0.5 }),
  "contour, lit cell": { ...contour, render: { ...contour.render, shading: "lit" } },
  "contour, has to stop": {
    ...contour,
    gate: {
      ...contour.gate,
      expect_stopped: "observation_lost",
      max_cross_track_before_event_mm: 1,
      max_yaw_before_event_deg: 1,
    },
  },
  "contour, no images": { ...contour, fidelity: "analytical" },
  "contour, with a tool": { ...contour, tool_gap_mm: 5 },
  "pose reach": { ...contour, task: { kind: "pose_reach", law: "pbvs", use_estimator: true, part_elevation_mm: 0, part_tilt_deg: [0, 0] } as never },
  "3D part on a platform": platform,
  "laser, V-groove": seam(
    { kind: "tilted_plane_seam", ...tilt, groove_depth_m: 0.0035, groove_half_width_m: 0.0055 },
    "overhead_watchdog",
  ),
  "laser, cylinder": seam({
    kind: "cylindrical_fillet_seam", ...at, radius_m: 0.28, roll_deg: 8, groove_depth_m: 0.0035, groove_half_width_m: 0.0055,
  }),
  "laser, lap step": seam({ kind: "lap_joint_seam", ...tilt, step_height_m: 0.004 }, "overhead_guided"),
  "laser, fillet": seam({ kind: "fillet_corner_seam", ...tilt, dihedral_deg: 100 }),
  "laser, S-curve": seam({
    kind: "curved_variable_gap_seam", ...tilt, lateral_amp_m: 0.012, lateral_wavelength_m: 0.24, groove_depth_min_m: 0.002,
    groove_depth_max_m: 0.0048, groove_half_width_min_m: 0.0038, groove_half_width_max_m: 0.008,
  }),
};

(globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

let root: Root;
let page: HTMLElement;
let current: ScenarioConfig;
let reset: (draft: ScenarioConfig) => void;

function Form({ tab, draft }: { tab: string; draft: ScenarioConfig }) {
  const [config, setConfig] = useState(draft);
  current = config;
  reset = setConfig;
  const Tab = TABS[tab]!;
  return <Tab draft={config} update={setConfig} />;
}

async function open(tab: string, draft: ScenarioConfig) {
  await act(async () => root.render(null));
  await act(async () =>
    root.render(
      <TooltipProvider>
        <Form tab={tab} draft={draft} />
      </TooltipProvider>,
    ),
  );
}

/** The number fields and sliders on screen, by label. */
function fields(): Map<string, HTMLElement> {
  const found = new Map<string, HTMLElement>();
  for (const el of page.querySelectorAll<HTMLElement>('input:not([type="checkbox"]), [role="slider"], [role="spinbutton"]')) {
    const label = el.getAttribute("aria-label") ?? el.closest("label")?.querySelector("span span")?.textContent ?? "";
    expect(label, "a number field without a label").not.toBe("");
    expect(found.has(label), `two fields called "${label}"`).toBe(false);
    found.set(label, el);
  }
  return found;
}

const shown = (el: HTMLElement) => Number(el instanceof HTMLInputElement ? el.value : el.getAttribute("aria-valuenow"));

/** Type `value`, or move the slider to the end of its track that has it. */
async function enter(el: HTMLElement, value: number) {
  await act(async () => {
    el.focus();
    if (el instanceof HTMLInputElement) {
      Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")!.set!.call(el, String(value));
      el.dispatchEvent(new Event("input", { bubbles: true }));
    } else {
      const key = Number(el.getAttribute("aria-valuemax")) === value ? "End" : "Home";
      el.dispatchEvent(new KeyboardEvent("keydown", { key, bubbles: true }));
    }
  });
  await act(async () => el.blur());
}

function leaves(v: unknown, path = "", out = new Map<string, unknown>()): Map<string, unknown> {
  if (typeof v === "object" && v !== null) {
    for (const [k, x] of Object.entries(v)) leaves(x, path ? `${path}.${k}` : k, out);
  } else out.set(path, v);
  return out;
}

/** Every path whose value differs, with its new value (15 digits, past the noise of a unit conversion). */
function changes(before: ScenarioConfig, after: ScenarioConfig): Record<string, unknown> {
  const [a, b] = [leaves(before), leaves(after)];
  const out: Record<string, unknown> = {};
  for (const path of new Set([...a.keys(), ...b.keys()])) {
    if (!Object.is(a.get(path), b.get(path))) out[path] = rounded(b.get(path));
  }
  return out;
}
const rounded = (v: unknown) => (typeof v === "number" ? Number(v.toPrecision(15)) : v);

beforeEach(() => {
  page = document.body.appendChild(document.createElement("div"));
  root = createRoot(page);
});
afterEach(async () => {
  await act(async () => root.unmount());
  page.remove();
});

describe("a number of the form changes its own entry of the configuration and nothing else", () => {
  const used = new Set<Row>();

  for (const [name, draft] of Object.entries(SCENARIOS)) {
    it(name, async () => {
      for (const tab of Object.keys(TABS)) {
        await open(tab, draft);
        for (const [label, field] of fields()) {
          const row =
            ROWS.find((r) => r[0] === `${tab}/${configFamily(draft)}` && r[1] === label) ??
            ROWS.find((r) => r[0] === tab && r[1] === label);
          expect(row, `"${label}" (${tab}) has no row in the table of this test`).toBeDefined();
          // Once is enough: the scenarios share the fields they have in common.
          if (used.has(row!)) continue;
          used.add(row!);
          const [, , typed, path, value, also] = row!;
          await act(async () => reset(draft));
          await enter(field, typed);
          const expected: Record<string, unknown> = { [path]: rounded(value) };
          if (also) expected[also] = rounded(value);
          expect(changes(draft, current), `${label} = ${typed}`).toEqual(expected);
          expect(shown(field), `${label} on screen`).toBe(typed);
        }
      }
    }, 20_000);
  }

  it("and every row was seen in a scenario", () => {
    expect(ROWS.filter((r) => !used.has(r)).map((r) => `${r[0]}: ${r[1]}`)).toEqual([]);
  });

  it("also for a field that none of these scenarios shows", () => {
    const sources = import.meta.glob<string>(["./*.tsx", "!./*.test.tsx", "!./shared.tsx"], {
      query: "?raw",
      import: "default",
      eager: true,
    });
    expect(Object.keys(sources).length).toBeGreaterThan(10);
    const labels = new Set(ROWS.map((r) => r[1]));
    for (const [file, source] of Object.entries(sources)) {
      // Only the shared fields: their labels are read here.
      expect(source, file).not.toMatch(/<(NumberInput|Slider|input|VectorInput|PoseInput)\b/);
      for (const tag of source.matchAll(/<(?:NumberField|RangeField|OptionalNumberField)\b([^]*?)\/>/g)) {
        const label = /\blabel="([^"]*)"/.exec(tag[1]!)?.[1];
        if (label !== undefined) expect(labels, `${file}: "${label}" has no row`).toContain(label);
        else expect(tag[1], `${file}: a number field without a label`).toMatch(/\blabel=\{/);
      }
    }
  });
});

it("another reason of the stop drops the limits that only a lost observation has", async () => {
  const stops = SCENARIOS["contour, has to stop"]!;
  const choose = async (cause: string) => {
    await act(async () => reset(stops));
    const select = page.querySelector<HTMLSelectElement>('[aria-label="Safe stop"]')!;
    await act(async () => {
      select.value = cause;
      select.dispatchEvent(new Event("change", { bubbles: true }));
    });
    return current.gate;
  };
  await open("task", stops);
  expect(await choose("observation_lost")).toEqual(stops.gate);
  expect(await choose("clock_fault")).toEqual({ ...contour.gate, expect_stopped: "clock_fault" });
  expect(await choose("")).toEqual(contour.gate);
});

it("the shading of a 3D part is one its renderer has", async () => {
  await open("sensors", platform);
  expect(page.textContent).toContain("Lit cell");
  expect(page.textContent).not.toContain("Flat 2-level");
});

it("a raised part can be put back on the table after a change to a run without images", async () => {
  await open("scene", { ...contour, fidelity: "analytical", part_elevation_mm: 60 });
  expect(page.textContent).toContain("Elevation (mm)");
  await open("scene", { ...contour, fidelity: "analytical" });
  expect(page.textContent).not.toContain("Elevation (mm)");
});

it("a limit of an error that the run does not measure can be removed", async () => {
  const gate = { ...platform.gate, max_yaw_rms_deg: 1, max_tilt_rms_deg: null, max_normal_rms_deg: null };
  const limited = { ...platform, gate };
  await open("task", limited);
  expect(page.textContent).toContain("This kind of run does not measure the yaw error, so it fails while such a limit is set.");
  expect(page.textContent).toContain("Max yaw RMS (°)");
  await open("task", { ...limited, gate: { ...gate, max_yaw_rms_deg: null } });
  expect(page.textContent).not.toMatch(/does not measure|Max yaw RMS/);
});

it("a noise that the server refuses because nothing reads it can be put back", async () => {
  const photometric = { ...contour, render: { ...contour.render, shading: "photometric" as const } };
  await open("sensors", photometric);
  expect(page.textContent).not.toMatch(/Pixel noise|Readout noise/);
  await open("sensors", {
    ...photometric,
    timing: { ...contour.timing, pixel_noise_std_px: 1 },
    render: { ...photometric.render, noise_std_dn: 6 },
  });
  expect(page.textContent).toMatch(/Pixel noise.*Readout noise/s);
});

describe("the form offers nothing that the scenario's runner never reads", () => {
  const CONTOUR_FOLLOWER = /^(contour\.(?!safety\.|dls\.)|controller$|external_prior_mode)/;
  const NO_IMAGE = /^(render\.|render_occlusion_window|stereo_)/;
  const PLANAR_LOOK = /^render\.(fg_dn|fg_texture_amp_dn|bg_texture_amp_dn)$/;
  const PIXELS = /^timing\.pixel_noise_std_px$/;
  const staticCamera: ScenarioConfig = {
    ...platform,
    task: { ...taskOf(platform, "part_following")!, static_camera: {} as never },
  };
  const lit = (cfg: ScenarioConfig): ScenarioConfig => ({ ...cfg, render: { ...cfg.render, shading: "lit" } });
  const laser = (name: string) => lit(SCENARIOS[name]!);

  /** Scenario, a setting that it must offer, and the ones it must not. */
  const CASES: Record<string, [ScenarioConfig, offered: string, never: RegExp[]]> = {
    "laser, wrist only": [
      laser("laser, cylinder"), "task.laser.control.nominal_speed_m_s", [CONTOUR_FOLLOWER, PLANAR_LOOK, PIXELS, /^stereo_/, /watchdog/],
    ],
    "laser, watchdog": [
      laser("laser, V-groove"), "task.laser.control.watchdog_max_residual_px", [CONTOUR_FOLLOWER, PLANAR_LOOK, PIXELS, /^stereo_/],
    ],
    "laser, overhead": [
      laser("laser, lap step"), "stereo_mismatch.ext_pitch_deg",
      [CONTOUR_FOLLOWER, PLANAR_LOOK, PIXELS, /^stereo_mismatch\.eih/, /search_enabled/],
    ],
    "3D part": [
      // A limit that is set stays on the page, because it fails the run.
      lit({ ...platform, gate: { ...platform.gate, max_yaw_rms_deg: null } }), "calibration_mismatch.eih_dx_mm",
      [CONTOUR_FOLLOWER, PLANAR_LOOK, PIXELS, /^stereo_/, /^gate\.max_yaw/],
    ],
    "3D part, static camera": [
      lit(staticCamera), "render.noise_std_dn", [CONTOUR_FOLLOWER, PLANAR_LOOK, PIXELS, /^stereo_/, /^calibration_mismatch/],
    ],
    "pose reach, images": [lit(SCENARIOS["pose reach"]!), "render.fg_dn", [CONTOUR_FOLLOWER, PIXELS]],
    "pose reach, no images": [
      { ...SCENARIOS["pose reach"]!, fidelity: "analytical" }, "timing.pixel_noise_std_px", [CONTOUR_FOLLOWER, NO_IMAGE],
    ],
    "contour, images": [lit(contour), "external_prior_mode.mode", [PIXELS, /^initial_offset/]],
    "contour, wrist pair": [
      { ...contour, stereo_rig: "wrist_stereo" }, "stereo_mismatch.eih_pitch_deg", [PIXELS, /^stereo_mismatch\.ext/],
    ],
    "contour, ceiling pair": [
      { ...contour, stereo_rig: "ceiling_stereo" }, "stereo_mismatch.ext_pitch_deg", [PIXELS, /^stereo_mismatch\.eih/],
    ],
    "contour, no images": [
      { ...contour, fidelity: "analytical" }, "contour.nominal_speed_m_s", [/^external_prior_mode/, NO_IMAGE, /^shape_preset$|^part_(elevation|tilt)/],
    ],
  };
  const CONTROLS = 'input, button, select, [role="slider"], [role="combobox"]';

  /** What each control of every tab can change: numbers get a new value, the rest are clicked. */
  async function offered(draft: ScenarioConfig): Promise<Set<string>> {
    const paths = new Set<string>();
    for (const tab of Object.keys(TABS)) {
      await open(tab, draft);
      const count = page.querySelectorAll(CONTROLS).length;
      for (let i = 0; i < count; i++) {
        await act(async () => reset(draft));
        const el = page.querySelectorAll<HTMLElement>(CONTROLS)[i]!;
        const number = el.matches('[role="slider"], [role="spinbutton"], input[type="number"], input[type="text"], input:not([type])');
        if (number) {
          const top = Number(el.getAttribute("aria-valuemax"));
          await enter(el, el instanceof HTMLInputElement ? shown(el) + 1 : shown(el) === top ? Number.NaN : top);
        } else await act(async () => el.click());
        for (const path of Object.keys(changes(draft, current))) paths.add(path);
      }
    }
    return paths;
  }

  for (const [name, [draft, must, never]] of Object.entries(CASES)) {
    it(name, async () => {
      const paths = [...(await offered(draft))];
      expect(paths).toContain(must);
      expect(paths.filter((p) => never.some((n) => n.test(p)))).toEqual([]);
    }, 20_000);
  }
});
