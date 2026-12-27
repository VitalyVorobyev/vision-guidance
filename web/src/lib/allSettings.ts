/**
 * How the form of all settings is laid out: the settings come with their explanations from the
 * server (`GET /api/scenario-schema`), the groups and their order from here.
 */

import { type FieldUi, type JsonSchema, diffPaths, fieldAt, fieldsAt, getAtPath, resolveSchema, setAtPath } from "@vitavision/forms";
import type { ConfigError, ScenarioConfig, TaskKind } from "../types/api";
import { configFamily, controllerOf, fidelityOf } from "./runFamily";
import { UNMEASURED_LIMIT, runnerReads, unmeasuredLimits } from "./runnerReads";

export interface SettingsGroup {
  id: string;
  title: string;
  /** Dot paths of its settings, in the order of the form. */
  fields: readonly string[];
  /** It also has the settings of this task that no group names, in the order of the schema. */
  restOf?: TaskKind;
}

/** The choice of the task. The other settings in `task` belong to one task each. */
export const KIND = "task.kind";

/** From what a run is, over what it sees and does, to how it is judged. */
export const GROUPS: readonly SettingsGroup[] = [
  { id: "run", title: "Run", fields: ["custom_title", "cell", KIND, "task.fidelity", "task.controller", "seed", "duration_s", "dt_s"] },
  {
    id: "part",
    title: "Part and its motion",
    fields: [
      ...["shape_preset", "custom_scene", "initial_object_pose", "part_elevation_mm", "part_tilt_deg", "seam_kind", "surface_3d"].map((key) => `task.${key}`),
      "object_motion",
    ],
  },
  { id: "timing", title: "Frame rate, delay and lost frames", fields: ["timing", "render_occlusion_window"] },
  { id: "images", title: "Images", fields: ["render", "task.reject_glare_stations"] },
  {
    id: "calibration",
    title: "Stereo and calibration errors",
    fields: ["stereo_rig", "stereo_mismatch", "calibration_mismatch", "task.laser_mismatch", "task.tool_error_mm_deg"],
  },
  {
    id: "finding",
    title: "Finding the contour",
    fields: ["external_prior_mode", "global_reloc_fps", "global_reloc_delay_s", "inject_false_proposals", "false_proposal_times_s"].map((key) => `task.${key}`),
  },
  {
    id: "contour",
    title: "Contour following",
    fields: ["task.contour_offset_mm", "task.tool_gap_mm", "task.initial_offset_mm_deg", "task.contour"],
    restOf: "planar_contour",
  },
  { id: "laser", title: "Laser seam following", fields: ["task.laser"], restOf: "seam" },
  { id: "target", title: "Point target", fields: ["task.height_m", "task.initial_offset_mm_deg", "task.pbvs", "task.ibvs"], restOf: "set_point" },
  { id: "pose_reach", title: "Pose reach", fields: [], restOf: "pose_reach" },
  { id: "part_following", title: "Object following", fields: [], restOf: "part_following" },
  { id: "arm", title: "Arm", fields: ["actuator"] },
  { id: "gate", title: "Limits for a passed run", fields: ["gate"] },
];

/** `id` is the scenario that this one comes from, chosen above the form; a change of the others changes no run. */
export const LEFT_OUT: readonly string[] = ["id", "task.ibvs.assumed_depth_m"];

/** Choices whose few names are too long to stand side by side in the column of the form. */
const LONG_NAMES = [
  "task.controller",
  "task.fidelity",
  "stereo_rig",
  "task.laser.sensor_mode",
  "render.shading",
  "render.photometric.light_rig",
  "render.photometric.polarization",
];
export const AS_LIST: Record<string, FieldUi> = Object.fromEntries(LONG_NAMES.map((path) => [path, { widget: "select" }]));

const axes = (path: string, unit: string) =>
  ["X", "Y", "Z"].map((label, i): [string, FieldUi] => [`${path}.${i}`, { label, unit }]);

/** Names for settings whose own ones say too little. */
export const NAMES: Record<string, FieldUi> = {
  custom_title: { label: "Name of your scenario" },
  "calibration_mismatch.ext_d_mm": { label: "Shift of the external camera" },
  "calibration_mismatch.ext_drot_deg": { label: "Turn of the external camera" },
  ...Object.fromEntries([
    ...axes("calibration_mismatch.ext_d_mm", "mm"),
    ...axes("calibration_mismatch.ext_drot_deg", "°"),
  ]),
};

/**
 * The groups of the form of `cfg`, with the settings that it can have, and one more with those that
 * no group names, so that none is missing.
 */
export function settingsGroups(schema: JsonSchema, cfg: ScenarioConfig): SettingsGroup[] {
  const mine = GROUPS.filter(({ restOf }) => restOf === undefined || restOf === cfg.task.kind);
  const placed = new Set([...LEFT_OUT, "task", ...mine.flatMap((g) => g.fields)]);
  const topLevel = fieldsAt(schema, "", schema, cfg).map((f) => f.key);
  const ofTask = fieldsAt(schema, "task", schema, cfg).map((f) => `task.${f.key}`);
  const known = new Set([KIND, ...topLevel, ...ofTask]);
  const rest = (paths: string[]) => paths.filter((path) => !placed.has(path));
  const groups = mine.map((g) => ({ ...g, fields: [...g.fields.filter((path) => known.has(path)), ...(g.restOf ? rest(ofTask) : [])] }));
  return [...groups, { id: "other", title: "Other settings", fields: rest(topLevel) }].filter((g) => g.fields.length > 0);
}

/** The settings that the run of `cfg` does not read, as dot paths of settings or whole blocks. */
export function unreadSettings(cfg: ScenarioConfig): string[] {
  const reads = runnerReads(cfg);
  const family = configFamily(cfg);
  const [contour, laser] = [family === "contour", family === "laser"];
  const object = family === "object_follow";
  const onImages = ["shape_preset", "custom_scene", "part_elevation_mm", "part_tilt_deg", "reject_glare_stations", "external_prior_mode"];
  const relocation = ["global_reloc_fps", "global_reloc_delay_s", "inject_false_proposals", "false_proposal_times_s"];

  const table: [read: boolean, ...paths: string[]][] = [
    [!contour || reads.image, ...[...onImages, ...relocation].map((key) => `task.${key}`)],
    [!contour || !reads.image, "task.initial_offset_mm_deg"],
    [!laser || reads.laserSearch, "task.laser.control.search_enabled"],
    [!laser || reads.laserWatchdog, "task.laser.control.watchdog_max_residual_px", "task.laser.control.watchdog_fault_frames"],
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
  // Another task has other settings, also under the same name.
  const { task } = edited as ScenarioConfig;
  const base = preset && preset.task.kind !== task.kind ? { ...preset, task } : preset;
  const known = [...leftOut(schema, cfg), ...(base ? leftOut(schema, base) : [])];
  const same = known.filter(([path, value]) => JSON.stringify(getAtPath(edited, path)) === JSON.stringify(value)).map(([path]) => path);
  // Without a default of its own, an absent setting is one that is switched off.
  const isOff = (path: string) =>
    getAtPath(edited, path) === null && getAtPath(base, path) === undefined && !known.some(([at]) => at === path);
  const off = base ? diffPaths(edited, base).filter(isOff) : [];
  return [...same, ...off].reduce((next, path) => setAtPath(next, path, undefined), edited) as ScenarioConfig;
}

/** Whether `path` is `at`, or lies in the block `at`. */
const within = (path: string, at: string) => path === at || path.startsWith(`${at}.`);

/**
 * What the form does not show: the settings left out, and those that the run does not read. One
 * with a problem is shown, so that it can be corrected where the message is.
 */
export function hiddenFields(cfg: ScenarioConfig, problems: readonly ConfigError[]): Record<string, FieldUi> {
  const unread = unreadSettings(cfg).filter((at) => !problems.some((p) => p.path !== "" && (within(p.path, at) || within(at, p.path))));
  return Object.fromEntries([...LEFT_OUT, ...unread].map((path) => [path, { hidden: true }]));
}

/** Whether the form leaves out the setting at `path`, alone or with its block. */
export function isHidden(hidden: Record<string, FieldUi>, path: string): boolean {
  return Object.keys(hidden).some((at) => within(path, at));
}

/**
 * The schema with the values that this run can use: a choice keeps the one in use, whatever it is.
 */
export function schemaFor(schema: JsonSchema, cfg: ScenarioConfig): JsonSchema {
  const reads = runnerReads(cfg);
  const only = (block: JsonSchema, key: string, values: readonly string[], inUse: unknown): JsonSchema => {
    const node = block.properties?.[key];
    if (!node) return block;
    const { schema: choice } = resolveSchema(node, schema);
    const { $ref: _, ...own } = choice;
    const usable = (v: unknown) => values.includes(v as string) || v === inUse;
    const property = { ...own, oneOf: (choice.oneOf ?? []).filter((v) => usable(v.const)) };
    return { ...block, properties: { ...block.properties, [key]: property } };
  };
  const $defs = { ...schema.$defs };
  // The other values lead to a contour run.
  const target = $defs.SetPointSpec;
  if (target?.properties?.controller && $defs.ControllerMode) {
    const { description } = target.properties.controller;
    $defs.SetPointSpec = { ...target, properties: { ...target.properties, controller: { description, $ref: "#/$defs/ControllerMode" } } };
  }
  for (const name of ["PlanarContourSpec", "SetPointSpec", "PoseReachSpec"]) {
    const spec = $defs[name];
    if (spec) $defs[name] = only(only(spec, "controller", reads.controllers, controllerOf(cfg)), "fidelity", ["analytical", "synthetic_image"], fidelityOf(cfg));
  }
  return { ...only(schema, "stereo_rig", reads.stereoRigs, cfg.stereo_rig), $defs };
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
    if (path === KIND) return true;
    // The block of the task has no frame of its own.
    if (path === "task") return false;
    if (fieldAt(schema, path, schema, cfg) === undefined) return false;
    if (isHidden(hidden, path)) return false;
    // Nothing is shown inside a block that is switched off.
    const parent = path.split(".").slice(0, -1).join(".");
    return parent === "" || getAtPath(cfg, parent) != null;
  };
  for (const { path, text } of problems) {
    let at = path;
    while (at !== "" && !shown(at)) at = at === "task" ? KIND : at.split(".").slice(0, -1).join(".");
    if (at !== "") messages[at] = messages[at] === undefined ? text : `${messages[at]} ${text}`;
  }
  return messages;
}

/** The choice of the task as a setting of its own: with the block it would be several hundred. */
export function kindSchema(schema: JsonSchema): JsonSchema {
  const block = schema.properties?.task;
  const kinds = block ? resolveSchema(block, schema).schema.oneOf : undefined;
  const choice: JsonSchema = {
    title: "Task",
    description: "What the run does. Each task has settings of its own, which come from a scenario of that task.",
    oneOf: (kinds ?? []).map(({ description, properties }) => ({ type: "string", const: properties?.kind?.const, description })),
  };
  return { type: "object", properties: { kind: choice }, required: ["kind"] };
}

/** How many of the dot paths lie in the settings of a group. */
export function countIn(group: SettingsGroup, paths: readonly string[]): number {
  return paths.filter((path) => group.fields.some((at) => within(path, at))).length;
}
