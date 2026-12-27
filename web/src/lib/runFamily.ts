/**
 * What a run or a scenario does, and the few capabilities that components branch on. It follows
 * from the setting `task` alone, never from the name of a scenario or from the blocks that a
 * configuration has. Pure.
 */

import type { ControllerMode, FidelityTier, KeptSettings, PlanarContourSpec, ScenarioConfig, ScenarioDescriptor, ShownRun, Task, TaskKind } from "../types/api";

/**
 * `object_follow` is a moving part under the wrist camera, and also a part that a static camera sees
 * while the tool is guided (the same runner, see `isStaticCamera`).
 */
export type RunFamily = "contour" | "set_point" | "laser" | "pose_reach" | "object_follow";

const FAMILY_OF: Record<TaskKind, RunFamily> = {
  planar_contour: "contour",
  set_point: "set_point",
  seam: "laser",
  pose_reach: "pose_reach",
  part_following: "object_follow",
};

/** The settings that only the task `kind` has, or undefined if `cfg` has another task. */
export function taskOf<K extends TaskKind>(cfg: Partial<Pick<ScenarioConfig, "task">>, kind: K): Extract<Task, { kind: K }> | undefined {
  return cfg.task?.kind === kind ? (cfg.task as Extract<Task, { kind: K }>) : undefined;
}

/** `cfg` with other values of settings that its task has. */
export const withTask = (cfg: ScenarioConfig, changed: object): ScenarioConfig => ({ ...cfg, task: { ...cfg.task, ...changed } as Task });

type PartPlane = Partial<Pick<PlanarContourSpec, "part_elevation_mm" | "part_tilt_deg">>;

/** Height and tilt of the plane under the part, empty for a task that has none. */
export const partPlane = (cfg: ScenarioConfig): PartPlane => taskOf(cfg, "pose_reach") ?? taskOf(cfg, "planar_contour") ?? {};

const FLAT: PlanarContourSpec["initial_object_pose"] = { x_m: 0, y_m: 0, yaw_rad: 0 };

/** Where the part lies on the table at the start. */
export const startPose = (cfg: ScenarioConfig) =>
  (taskOf(cfg, "part_following") ?? taskOf(cfg, "planar_contour") ?? taskOf(cfg, "set_point"))?.initial_object_pose ?? FLAT;
export const withStartPose = (cfg: ScenarioConfig, changed: Partial<PlanarContourSpec["initial_object_pose"]>): ScenarioConfig =>
  withTask(cfg, { initial_object_pose: { ...startPose(cfg), ...changed } });

/** How the run measures. Only two tasks have a choice. */
export function fidelityOf(cfg: Partial<Pick<ScenarioConfig, "task">>): FidelityTier {
  const chosen = (taskOf(cfg, "planar_contour") ?? taskOf(cfg, "pose_reach"))?.fidelity;
  return chosen ?? (cfg.task?.kind === "set_point" ? "analytical" : "synthetic_image");
}

/** The setting `controller`, which only two tasks have. */
export const controllerOf = (cfg: Partial<Pick<ScenarioConfig, "task">>): ControllerMode | undefined =>
  (taskOf(cfg, "planar_contour") ?? taskOf(cfg, "set_point"))?.controller;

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

/** What is kept until a task has a place for it, in sentences. */
export function keptTexts({ tasks, object_motion: motion, shading, at_tool }: KeptSettings): string[] {
  const kinds = tasks.map(({ kind }) => kind);
  const texts: string[] = [];
  if (kinds.length === 1) texts.push(`The settings of task ${kinds[0]} come back with it.`);
  if (kinds.length > 1) texts.push(`The settings of each of these tasks come back with it: ${kinds.join(", ")}.`);
  if (motion) {
    texts.push(
      motion.type === "rigid6_dof"
        ? "object_motion rigid6_dof is the motion of the 3D part of task part_following."
        : `object_motion ${motion.type}: task part_following needs rigid6_dof, the motion of a platform.`,
    );
  }
  if (shading) texts.push(`render.shading ${shading}: task seam has a renderer of its own.`);
  if (at_tool) texts.push(`task.tool_gap_mm ${at_tool[0]} comes back with task planar_contour in a cell with a tool.`);
  return texts;
}

/** The names of what is kept. */
export const keptNames = ({ tasks, object_motion, shading, at_tool }: KeptSettings): string[] => [
  ...tasks.map(({ kind }) => `the settings of task ${kind}`),
  ...(object_motion ? ["object_motion"] : []),
  ...(shading ? ["render.shading"] : []),
  ...(at_tool ? ["task.tool_gap_mm"] : []),
];

/** Family of a scenario of the list; one that is not listed counts as contour following. */
export function scenarioFamily(scenario: Pick<ScenarioDescriptor, "task"> | undefined): RunFamily {
  return scenario ? FAMILY_OF[scenario.task] : "contour";
}

/**
 * Family of a configuration. Without a `task` that this page knows it counts as contour following:
 * the log of a replay of recorded images has none.
 */
export function configFamily(cfg: Partial<Pick<ScenarioConfig, "task">>): RunFamily {
  return (cfg.task && FAMILY_OF[cfg.task.kind]) ?? "contour";
}

/**
 * The configuration of a run as the server reads it. The log of an older version has another form,
 * for example without a `task`, and the server sends its reading of it along.
 */
export const runConfig = (run: Pick<ShownRun, "log" | "config">): ScenarioConfig =>
  run.config ?? run.log.config ?? NOTHING;

/** For a saved log, which may hold anything. */
const NOTHING = {} as ScenarioConfig;

/** Family of a run on screen. */
export function runFamily(run: Pick<ShownRun, "log" | "config"> | null | undefined): RunFamily {
  return run ? configFamily(runConfig(run)) : "contour";
}
