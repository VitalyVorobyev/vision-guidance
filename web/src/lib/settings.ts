import type { RunRequest, ScenarioDescriptor, ScenarioSettings } from "../types/api";

/** A setting of the Studio: a field of a run request that the scenario has a value for. */
export type SettingKey = Exclude<keyof ScenarioSettings, "motion">;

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

/** `changes` with `patch`. A setting that has the value of the scenario again is not changed. */
export function withChanges(changes: Changes, patch: Changes, scenario: ScenarioSettings | undefined): Changes {
  const next: Record<string, unknown> = { ...changes, ...patch };
  // One order, so that equal requests have equal texts.
  return Object.fromEntries(
    KEYS.filter((k) => next[k] !== undefined && !(scenario && sameValue(next[k], scenario[k]))).map((k) => [k, next[k]]),
  );
}

/** The scenario's own values, if the server has listed it. */
export function settingsOf(scenarios: readonly ScenarioDescriptor[], slug: string): ScenarioSettings | undefined {
  return scenarios.find((d) => d.slug === slug)?.settings;
}
