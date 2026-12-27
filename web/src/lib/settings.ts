import type { ControllerMode, RunRequest, ScenarioDescriptor, ScenarioSettings } from "../types/api";

/** A setting of the Studio: a field of a run request that the scenario has a value for. */
export type SettingKey = Exclude<keyof ScenarioSettings, "motion" | "takes_step">;

/** The settings that the user has changed. The scenario decides about all others. */
export type Changes = Partial<Pick<RunRequest, SettingKey>>;

type Value = NonNullable<ScenarioSettings[SettingKey]>;

const mm = (v: Value) => `${Number(v).toFixed(1)} mm`;
const deg = (v: Value) => `${Number(v).toFixed(2)}°`;
const onOff = (v: Value) => (v ? "on" : "off");
const words = (v: Value) => String(v).replaceAll("_", " ");

/** Name and value text of each setting, in the order of a request. */
export const SETTINGS: Record<SettingKey, { label: string; text: (v: Value) => string }> = {
  seed: { label: "Seed", text: String },
  shape_preset: { label: "Target geometry", text: words },
  controller: { label: "Controller mode", text: words },
  guidance_law: { label: "Guidance law", text: words },
  use_estimator: { label: "Target pose filter", text: onOff },
  bound_mpc: { label: "BoundMPC speed governor", text: onOff },
  feedforward: { label: "Velocity feedforward", text: onOff },
  fov_governor: { label: "FOV governor", text: onOff },
  stereo_rig: { label: "Stereo camera rig", text: words },
  disturbance_mm: { label: "Step shift ΔY", text: mm },
  disturbance_yaw_deg: { label: "Step shift Δψ", text: deg },
  delay_ms: { label: "Transport delay", text: (v) => `${Number(v).toFixed(0)} ms` },
  dropout_enabled: { label: "Occlusion / dropout window", text: onOff },
  calib_mismatch_mm: { label: "Hand-eye ΔY", text: mm },
  calib_mismatch_deg: { label: "Hand-eye Δψ", text: deg },
  calib_mismatch_z_mm: { label: "Hand-eye ΔZ", text: mm },
  part_elevation_mm: { label: "Part elevation", text: mm },
  part_tilt_deg: { label: "Part roll and pitch", text: (v) => (v as [number, number]).map((a) => deg(a)).join(", ") },
};
const KEYS = Object.keys(SETTINGS) as SettingKey[];

/** Whether two values of a setting are the same. */
export function sameValue(a: unknown, b: unknown): boolean {
  return JSON.stringify(a) === JSON.stringify(b);
}

/** Whether a request can have this setting. */
function takes(own: ScenarioSettings, key: SettingKey): boolean {
  return own[key] !== null || (own.takes_step && (key === "disturbance_mm" || key === "disturbance_yaw_deg"));
}

/** What the user has changed of a scenario. */
export interface Changed {
  /** The part that the next run has. */
  changes: Changes;
  /** The rest, which a run with the chosen controller does not have. It comes back with a controller that has it. */
  setAside: Changes;
}

export const NOTHING_CHANGED: Changed = { changes: {}, setAside: {} };

/** `changed` with `patch`. A setting that has the value of the scenario again is not changed. */
export function withChanges(changed: Changed, patch: Changes, scenario: ScenarioDescriptor | undefined): Changed {
  const next: Record<string, unknown> = { ...changed.setAside, ...changed.changes, ...patch };
  const own = settingsOf(scenario, next.controller as ControllerMode | undefined);
  // One order, so that equal requests have equal texts.
  const pick = (is: (k: SettingKey) => boolean) =>
    Object.fromEntries(KEYS.filter((k) => next[k] !== undefined && is(k)).map((k) => [k, next[k]]));
  return {
    changes: pick((k) => !own || (takes(own, k) && !sameValue(next[k], own[k]))),
    setAside: pick((k) => own !== undefined && !takes(own, k)),
  };
}

/**
 * The scenario's own values, if the server has listed it. With another `controller` they are those
 * of the run that it leads to, except the controller itself.
 */
export function settingsOf(scenario: ScenarioDescriptor | undefined, controller?: ControllerMode): ScenarioSettings | undefined {
  const run = controller && scenario?.with_controller.find((s) => s.controller === controller);
  return run ? { ...run, controller: scenario!.settings.controller } : scenario?.settings;
}
