/**
 * Which parts of a scenario's scene the Editor offers for its task. Follows what each runner
 * reads from the configuration (`crates/vg-eval`); whether a value is allowed is the server's
 * decision, not this module's.
 */

import type { Motion6Dof, ObjectMotion, ScenarioConfig } from "../types/api";
import { type RunFamily, configFamily } from "./runFamily";

export type SceneKind =
  /** A 3D part on a moving platform, followed or seen by a static camera. */
  | "object"
  /** A 3D seam under the laser sensor. */
  | "surface"
  /** The pose-reach bracket: its shape and start pose come from the task and the seed. */
  | "pose_reach"
  /** A flat workpiece of a chosen shape. */
  | "planar";

const SCENE_OF: Record<RunFamily, SceneKind> = {
  object_follow: "object",
  laser: "surface",
  pose_reach: "pose_reach",
  contour: "planar",
  set_point: "planar",
};

export function sceneKind(cfg: Pick<ScenarioConfig, "id" | "object_follow" | "pose_reach">): SceneKind {
  return SCENE_OF[configFamily(cfg)];
}

const PLANAR_MOTIONS: readonly ObjectMotion["type"][] = ["static", "step_shift", "constant_velocity", "sinusoidal"];

/**
 * The motions to choose from. A 3D part always rides on its 6-DoF platform; the others move in
 * the table plane, and keep a 6-DoF motion that an imported configuration already has.
 */
export function motionChoices(
  cfg: Pick<ScenarioConfig, "id" | "object_follow" | "pose_reach" | "object_motion">,
): readonly ObjectMotion["type"][] {
  if (sceneKind(cfg) === "object") return ["rigid6_dof"];
  return cfg.object_motion.type === "rigid6_dof" ? [...PLANAR_MOTIONS, "rigid6_dof"] : PLANAR_MOTIONS;
}

/** The 6-DoF platform settings the form shows; the wobble's phase, pivot and ramp stay in the JSON. */
export const PLATFORM_FIELDS: readonly { key: keyof Motion6Dof; label: string; step: number }[] = [
  { key: "conveyor_vx_mm_s", label: "Conveyor X (mm/s)", step: 1 },
  { key: "conveyor_vy_mm_s", label: "Conveyor Y (mm/s)", step: 1 },
  { key: "turntable_deg_s", label: "Turntable (°/s)", step: 1 },
  { key: "wobble_roll_deg", label: "Wobble roll (°)", step: 0.5 },
  { key: "wobble_pitch_deg", label: "Wobble pitch (°)", step: 0.5 },
  { key: "wobble_freq_hz", label: "Wobble rate (Hz)", step: 0.05 },
  { key: "heave_amp_mm", label: "Heave (mm)", step: 0.5 },
  { key: "heave_freq_hz", label: "Heave rate (Hz)", step: 0.05 },
  { key: "base_height_mm", label: "Rest height (mm)", step: 1 },
  { key: "start_s", label: "Moves from (s)", step: 0.1 },
];
