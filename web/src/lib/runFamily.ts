/**
 * Which runner family a scenario or run belongs to, and the few capabilities components branch
 * on. One place instead of `startsWith("e5_")` / `run.object_follow != null` checks scattered
 * over the views. Pure; the server stays the source of truth for what a run contains.
 */

import type { ControllerMode, FidelityTier, ShownRun, ScenarioConfig, ScenarioDescriptor } from "../types/api";

/**
 * `contour`: E0-E4/E6 contour following; `set_point`: E0 with a guidance law to a camera pose;
 * `laser`: E5 triangulation; `pose_reach`: G1; `object_follow`: G7, and G8 (the same runner with a
 * static camera, see `isStaticCamera`).
 */
export type RunFamily = "contour" | "set_point" | "laser" | "pose_reach" | "object_follow";

export interface FamilyFlags {
  laser: boolean;
  poseReach: boolean;
  objectFollow: boolean;
  /**
   * The run is to a pose of the camera and follows no contour: its path is the camera's, not the
   * tool's, and its error is the one to the pose.
   */
  cameraPath: boolean;
}

export function familyFlags(family: RunFamily): FamilyFlags {
  const poseReach = family === "pose_reach";
  const objectFollow = family === "object_follow";
  const cameraPath = poseReach || objectFollow || family === "set_point";
  return { laser: family === "laser", poseReach, objectFollow, cameraPath };
}

/**
 * Whether the runner without images guides the camera to a pose (`ControllerMode::guidance_law`).
 * The runner with images follows contours only.
 */
function toSetPoint(controller: ControllerMode | undefined, fidelity: FidelityTier | undefined): boolean {
  return fidelity === "analytical" && (controller === "pbvs" || controller === "ibvs");
}

/**
 * `cfg` with the task that its controller and its fidelity ask for, after a change of one of them:
 * the runner without images follows a contour or guides the camera to a pose, by the controller.
 */
export function withTaskOfController(cfg: ScenarioConfig): ScenarioConfig {
  if (cfg.task !== "planar_contour" && cfg.task !== "set_point") return cfg;
  return { ...cfg, task: toSetPoint(cfg.controller, cfg.fidelity) ? "set_point" : "planar_contour" };
}

/** Family of a scenario: by the server's descriptor, or by slug for one that the page has not listed. */
export function scenarioFamily(
  slug: string,
  meta?: Partial<Pick<ScenarioDescriptor, "experiment" | "guidance_laws" | "default_controller" | "fidelity">> | undefined,
): RunFamily {
  if (meta?.experiment === "G7" || slug.startsWith("g7_") || staticCameraScenario(slug, meta)) return "object_follow";
  if ((meta?.guidance_laws?.length ?? 0) > 0 || slug.startsWith("g1_")) return "pose_reach";
  if (slug.startsWith("e5_")) return "laser";
  if (!meta) return /^e0_[pi]bvs_/.test(slug) ? "set_point" : "contour";
  return toSetPoint(meta.default_controller, meta.fidelity) ? "set_point" : "contour";
}

/**
 * A G8 catalogue scenario: a static camera guides the tool (ADR 0018). It runs as an object
 * follower but takes no follower switches: the preset's own tuning is what runs.
 */
export function staticCameraScenario(
  slug: string,
  meta?: Partial<Pick<ScenarioDescriptor, "experiment">> | undefined,
): boolean {
  return meta?.experiment === "G8" || slug.startsWith("g8_");
}

/** Family of a scenario config being edited: the runner the server picks (`vg_eval::runner_kind`). */
export function configFamily(
  cfg: Pick<ScenarioConfig, "id" | "pose_reach" | "object_follow"> &
    Partial<Pick<ScenarioConfig, "controller" | "fidelity">>,
): RunFamily {
  if (cfg.object_follow != null) return "object_follow";
  if (cfg.id.startsWith("e5_")) return "laser";
  if (cfg.pose_reach != null) return "pose_reach";
  return toSetPoint(cfg.controller, cfg.fidelity) ? "set_point" : "contour";
}

/** Family of a computed run, from what the server put in it. */
export function runFamily(run: ShownRun | null | undefined): RunFamily {
  if (run == null) return "contour";
  // A saved run has no reports, and one that is not drawn has only its log.
  const cfg: Partial<ScenarioConfig> | null = run.log.config;
  if (run.object_follow != null || run.object_asset != null || cfg?.object_follow != null) return "object_follow";
  if (run.pose_reach != null) return "pose_reach";
  if (run.surface_mesh != null || run.log.scenario_id.startsWith("e5_")) return "laser";
  if (cfg?.pose_reach != null) return "pose_reach";
  return toSetPoint(cfg?.controller, cfg?.fidelity) ? "set_point" : "contour";
}
