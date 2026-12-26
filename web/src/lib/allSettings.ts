/**
 * How the form of all settings is laid out: the settings come with their explanations from the
 * server (`GET /api/scenario-schema`), the groups and their order from here.
 */

import { type FieldUi, type JsonSchema, diffPaths, fieldAt, fieldsAt, getAtPath, resolveSchema, setAtPath } from "@vitavision/forms";
import type { ConfigError, ScenarioConfig } from "../types/api";
import { configFamily } from "./runFamily";
import { UNMEASURED_LIMIT, runnerReads, unmeasuredLimits } from "./runnerReads";

export interface SettingsGroup {
  id: string;
  title: string;
  /** Dot paths of its settings, in the order of the form. */
  fields: string[];
}

/** From what a run is, over what it sees, to how it is judged. */
export const GROUPS: readonly SettingsGroup[] = [
  { id: "run", title: "Run", fields: ["custom_title", "task", "fidelity", "controller", "seed", "duration_s", "dt_s"] },
  {
    id: "part",
    title: "Part and its motion",
    fields: ["shape_preset", "custom_scene", "initial_object_pose", "part_elevation_mm", "part_tilt_deg", "seam_kind", "surface_3d", "object_motion"],
  },
  { id: "timing", title: "Frame rate, delay and lost frames", fields: ["timing", "render_occlusion_window"] },
  { id: "images", title: "Images", fields: ["render", "reject_glare_stations"] },
  {
    id: "calibration",
    title: "Stereo and calibration errors",
    fields: ["stereo_rig", "stereo_mismatch", "calibration_mismatch", "laser_mismatch", "tool_error_mm_deg"],
  },
  {
    id: "finding",
    title: "Finding the contour",
    fields: ["external_prior_mode", "global_reloc_fps", "global_reloc_delay_s", "inject_false_proposals", "false_proposal_times_s"],
  },
  {
    id: "contour",
    title: "Contour following",
    fields: ["contour_offset_mm", "tool_gap_mm", "initial_offset_mm_deg", "contour"],
  },
  { id: "laser", title: "Laser seam following", fields: ["laser"] },
  { id: "target", title: "Point target", fields: ["set_point_height_m", "pbvs", "ibvs"] },
  { id: "pose_reach", title: "Pose reach", fields: ["pose_reach"] },
  { id: "object_follow", title: "Object following", fields: ["object_follow"] },
  { id: "arm", title: "Arm", fields: ["actuator"] },
  { id: "gate", title: "Limits for a passed run", fields: ["gate"] },
];

/** `id` is the scenario itself, chosen above the form; a change of the others changes no run. */
export const LEFT_OUT: readonly string[] = ["id", "ibvs.assumed_depth_m", "laser.control.dls", "laser.control.safety"];

/** Choices whose few names are too long to stand side by side in the column of the form. */
const LONG_NAMES = [
  "task",
  "controller",
  "fidelity",
  "stereo_rig",
  "laser.sensor_mode",
  "render.shading",
  "render.photometric.light_rig",
  "render.photometric.polarization",
];
export const AS_LIST: Record<string, FieldUi> = Object.fromEntries(LONG_NAMES.map((path) => [path, { widget: "select" }]));

/** The groups, and one more with the settings that no group names, so that none is missing. */
export function settingsGroups(schema: JsonSchema): SettingsGroup[] {
  const placed = new Set([...LEFT_OUT, ...GROUPS.flatMap((g) => g.fields)]);
  const rest = fieldsAt(schema, "").map((f) => f.key).filter((key) => !placed.has(key));
  return rest.length === 0 ? [...GROUPS] : [...GROUPS, { id: "other", title: "Other settings", fields: rest }];
}

/** The settings that the run of `cfg` does not read, as dot paths of settings or whole blocks. */
export function unreadSettings(schema: JsonSchema, cfg: ScenarioConfig): string[] {
  const reads = runnerReads(cfg);
  const family = configFamily(cfg);
  const [contour, setPoint, laser] = [family === "contour", family === "set_point", family === "laser"];
  const poseReach = family === "pose_reach";
  const object = family === "object_follow";
  /** Everything in `contour` but the settings named. */
  const contourBut = (...kept: string[]) =>
    fieldsAt(schema, "contour").map((f) => f.key).filter((key) => !kept.includes(key)).map((key) => `contour.${key}`);

  const table: [read: boolean, ...paths: string[]][] = [
    [reads.controllers.length > 0, "controller"],
    // Both render their images whatever the tier says.
    [!laser && !object, "fidelity"],
    [contour || setPoint || object, "initial_object_pose"],
    [contour && reads.image, "shape_preset", "custom_scene", "reject_glare_stations", "external_prior_mode"],
    [contour && reads.image, "global_reloc_fps", "global_reloc_delay_s", "inject_false_proposals", "false_proposal_times_s"],
    [(contour && reads.image) || poseReach, "part_elevation_mm", "part_tilt_deg"],
    [laser, "laser", "laser_mismatch", "seam_kind", "surface_3d"],
    [reads.laserSearch, "laser.control.search_enabled"],
    [reads.laserWatchdog, "laser.control.watchdog_max_residual_px", "laser.control.watchdog_fault_frames"],
    // A block that is missing cannot be typed in: the message above the form offers that of a scenario.
    [poseReach && cfg.pose_reach != null, "pose_reach"],
    [object && cfg.object_follow != null, "object_follow"],
    [setPoint || poseReach, "pbvs", "ibvs"],
    [setPoint, "set_point_height_m"],
    [contour, "contour_offset_mm", "tool_gap_mm", "tool_error_mm_deg"],
    [contour || setPoint || laser, "contour"],
    [!setPoint, ...contourBut("desired_standoff_m")],
    [!laser, ...contourBut("safety", "dls")],
    [(contour || setPoint) && !reads.image, "initial_offset_mm_deg"],
    [reads.stereoRigs.length > 1, "stereo_rig", "stereo_mismatch"],
    [reads.stereoRigs.includes("wrist_stereo"), ...["baseline_mm", "pitch_deg", "roll_deg", "vergence_deg"].map((k) => `stereo_mismatch.eih_${k}`)],
    [reads.image, "render", "render_occlusion_window"],
    [reads.pixelNoise, "timing.pixel_noise_std_px"],
    [reads.readoutNoise, "render.noise_std_dn"],
    [reads.partAlbedo, "render.fg_dn"],
    [reads.textures, "render.fg_texture_amp_dn", "render.bg_texture_amp_dn", "render.texture_freq_per_mm"],
    // The laser and the 3D part have renderers of their own.
    [reads.image && !laser, "render.bg_dn", "render.motion_blur_samples", "render.shading", "render.photometric"],
    [reads.image && !laser && !object, "render.edge_sigma_mm", "render.occlusion_rect_px"],
    [reads.partAlbedo, "render.grad_x_dn_per_m", "render.glare_spots"],
    [object && cfg.render.shading === "lit", "render.lit_lens_psf"],
    // With a static camera they move only the logged true pose of the wrist camera, which that run
    // does not use.
    [reads.handEyeError, ...["dx_mm", "dy_mm", "dz_mm", "dyaw_deg", "dtilt_deg"].map((k) => `calibration_mismatch.eih_${k}`)],
    [reads.yawGate, "gate.max_yaw_rms_deg"],
    [reads.tiltGate, "gate.max_tilt_rms_deg"],
    [reads.normalGate, "gate.max_normal_rms_deg"],
  ];
  const failing = unmeasuredLimits(cfg).map((key) => `gate.${key}`);
  return [...new Set(table.flatMap(([read, ...paths]) => (read ? [] : paths)))].filter((path) => !failing.includes(path));
}

/** Remarks under the fields of limits that fail the run because it does not measure their error. */
export function limitRemarks(cfg: ScenarioConfig): Record<string, FieldUi> {
  return Object.fromEntries(unmeasuredLimits(cfg).map((key) => [`gate.${key}`, { hint: UNMEASURED_LIMIT, descriptionAs: "inline" }]));
}

/** The settings that `cfg` leaves out and the values in use, where the schema states them. */
function leftOut(schema: JsonSchema, cfg: ScenarioConfig): [path: string, value: unknown][] {
  const visit = (at: string): [string, unknown][] =>
    fieldsAt(schema, at, schema, cfg).flatMap(({ key, schema: field }) => {
      const path = at === "" ? key : `${at}.${key}`;
      const value = getAtPath(cfg, path);
      if (value === undefined) return field.default == null ? [] : [[path, field.default]];
      return value !== null && typeof value === "object" && !Array.isArray(value) ? visit(path) : [];
    });
  return visit("");
}

/**
 * `cfg` with the settings that it leaves out. Without them the form shows empty fields, and an edit
 * of one entry of a list leaves the others without a value.
 */
export function withDefaults(schema: JsonSchema, cfg: ScenarioConfig): ScenarioConfig {
  return leftOut(schema, cfg).reduce<unknown>((full, [path, value]) => setAtPath(full, path, value), cfg) as ScenarioConfig;
}

/**
 * `edited`, made from `withDefaults` of `cfg`, as a configuration that leaves out what `cfg` or its
 * `preset` leaves out, as long as the value is the same as without the setting.
 */
export function withoutDefaults(
  schema: JsonSchema,
  cfg: ScenarioConfig,
  preset: ScenarioConfig | null,
  edited: unknown,
): ScenarioConfig {
  const known = [...leftOut(schema, cfg), ...(preset ? leftOut(schema, preset) : [])];
  const same = known.filter(([path, value]) => JSON.stringify(getAtPath(edited, path)) === JSON.stringify(value)).map(([path]) => path);
  // Without a default of its own, an absent setting is one that is switched off.
  const isOff = (path: string) =>
    getAtPath(edited, path) === null && getAtPath(preset, path) === undefined && !known.some(([at]) => at === path);
  const off = preset ? diffPaths(edited, preset).filter(isOff) : [];
  return [...same, ...off].reduce((next, path) => setAtPath(next, path, undefined), edited) as ScenarioConfig;
}

/** Whether `path` is `at`, or lies in the block `at`. */
const within = (path: string, at: string) => path === at || path.startsWith(`${at}.`);

/**
 * What the form does not show: the settings left out, and those that the run does not read. One
 * with a problem is shown, so that it can be corrected where the message is.
 */
export function hiddenFields(schema: JsonSchema, cfg: ScenarioConfig, problems: readonly ConfigError[]): Record<string, FieldUi> {
  const unread = unreadSettings(schema, cfg).filter((at) => !problems.some((p) => p.path !== "" && (within(p.path, at) || within(at, p.path))));
  return Object.fromEntries([...LEFT_OUT, ...unread].map((path) => [path, { hidden: true }]));
}

/** Whether the form leaves out the setting at `path`, alone or with its block. */
export function isHidden(hidden: Record<string, FieldUi>, path: string): boolean {
  return Object.keys(hidden).some((at) => within(path, at));
}

/**
 * The schema with the values that this run can use: a choice keeps the one in use, whatever it is.
 * The block that the task needs cannot be switched off, because it would take all its settings with
 * it. One that belongs to another task can: the server refuses it.
 */
export function schemaFor(schema: JsonSchema, cfg: ScenarioConfig): JsonSchema {
  const reads = runnerReads(cfg);
  const properties = { ...schema.properties };
  const only = (key: "controller" | "fidelity" | "stereo_rig", values: readonly string[]) => {
    const node = properties[key];
    if (!node) return;
    const { schema: choice } = resolveSchema(node, schema);
    const { $ref: _, ...own } = choice;
    const usable = (v: unknown) => values.includes(v as string) || v === cfg[key];
    properties[key] = { ...own, oneOf: (choice.oneOf ?? []).filter((v) => usable(v.const)) };
  };
  only("controller", reads.controllers);
  only("fidelity", ["analytical", "synthetic_image"]);
  only("stereo_rig", reads.stereoRigs);
  for (const [key, task] of [["pose_reach", "pose_reach"], ["object_follow", "part_following"]] as const) {
    const node = properties[key];
    if (node && cfg.task === task) properties[key] = resolveSchema(node, schema).schema;
  }
  return { ...schema, properties };
}

/**
 * The messages at their fields. A problem inside a list or a block that is edited as one field is
 * shown there; one that no field shows is left to the list above the form.
 */
export function fieldMessages(
  schema: JsonSchema,
  cfg: ScenarioConfig,
  hidden: Record<string, FieldUi>,
  problems: readonly ConfigError[],
): Record<string, string> {
  const messages: Record<string, string> = {};
  const shown = (path: string) => {
    if (fieldAt(schema, path, schema, cfg) === undefined) return false;
    if (isHidden(hidden, path)) return false;
    // Nothing is shown inside a block that is switched off.
    const parent = path.split(".").slice(0, -1).join(".");
    return parent === "" || getAtPath(cfg, parent) != null;
  };
  for (const { path, text } of problems) {
    let at = path;
    while (at !== "" && !shown(at)) at = at.split(".").slice(0, -1).join(".");
    if (at !== "") messages[at] = messages[at] === undefined ? text : `${messages[at]} ${text}`;
  }
  return messages;
}

/** How many of the dot paths lie in the settings of a group. */
export function countIn(group: SettingsGroup, paths: readonly string[]): number {
  return paths.filter((path) => group.fields.some((at) => within(path, at))).length;
}
