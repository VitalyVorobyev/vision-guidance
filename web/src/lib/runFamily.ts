/**
 * What a run or a scenario does, and the few capabilities that components branch on. It follows
 * from the setting `task` alone, never from the name of a scenario or from the blocks that a
 * configuration has. Pure.
 */

import type { ControllerMode, FidelityTier, PlanarContourSpec, ScenarioConfig, ScenarioDescriptor, ShownRun, Task, TaskKind } from "../types/api";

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

/** What a contour run and a run to a set point both have. */
const SHARED = ["fidelity", "controller", "initial_offset_mm_deg", "initial_object_pose"] as const;

/**
 * `cfg` with another fidelity or controller. Without images the controller decides between following
 * a contour and moving to a set point, so the task can change with it. The new one has only what both
 * have, until its other settings are taken from a scenario.
 */
export function withChoice(cfg: ScenarioConfig, choice: { fidelity?: FidelityTier; controller?: ControllerMode }): ScenarioConfig {
  if (cfg.task.kind !== "planar_contour" && cfg.task.kind !== "set_point") return "fidelity" in cfg.task ? withTask(cfg, choice) : cfg;
  const { fidelity, controller } = { fidelity: fidelityOf(cfg), controller: controllerOf(cfg), ...choice };
  const kind = fidelity === "analytical" && (controller === "pbvs" || controller === "ibvs") ? "set_point" : "planar_contour";
  const own = kind === "set_point" ? { controller } : { fidelity, controller };
  if (kind === cfg.task.kind) return withTask(cfg, own);
  const { initial_offset_mm_deg, initial_object_pose } = cfg.task;
  return { ...cfg, task: { kind, ...own, initial_offset_mm_deg, initial_object_pose } as Task };
}

/**
 * Settings that a form holds back, because the task cannot have them. `object_motion` is the motion
 * of the user while a 3D part has the one of a scenario, and after that the one of the part. `tasks`
 * has the settings of the tasks that the user has left.
 */
export type Withheld = Partial<Pick<ScenarioConfig, "object_motion">> & {
  tasks?: Partial<Record<TaskKind, Task>>;
};

/** Whether `task` has settings of its own. */
const hasSettings = (task: Task) => Object.keys(task).length > 1;

/** A 3D part moves only with its platform. */
export const isPlatformMotion = (motion: ScenarioConfig["object_motion"]) => motion.type === "rigid6_dof";

/**
 * `cfg`, whose task a form has changed from `was`, with the settings that the user had for the new
 * task before, and without a motion that it cannot have. What was `withheld` comes back if the new
 * task can have it. In a cell with a tool, the settings of a tool stay as they were, and the server
 * refuses them if they do not fit.
 */
export function withholdForeign(cfg: ScenarioConfig, before: Withheld, was: Task): { config: ScenarioConfig; withheld: Withheld } {
  const config = { ...cfg };
  const withheld: Withheld = {};
  const tasks: Withheld["tasks"] = { ...before.tasks };
  const kept = tasks[cfg.task.kind];
  if (kept) {
    const chosen = Object.entries(cfg.task).filter(([name]) => (SHARED as readonly string[]).includes(name));
    const between = [was.kind, cfg.task.kind].every((kind) => kind === "planar_contour" || kind === "set_point");
    config.task = { ...kept, ...(between ? Object.fromEntries(chosen) : {}) } as Task;
  }
  delete tasks[cfg.task.kind];
  if (was.kind !== cfg.task.kind && hasSettings(was)) tasks[was.kind] = was;
  if (Object.keys(tasks).length > 0) withheld.tasks = tasks;
  if (before.object_motion) {
    const platform = cfg.task.kind === "part_following";
    if (isPlatformMotion(before.object_motion) !== platform) withheld.object_motion = before.object_motion;
    else if (isPlatformMotion(cfg.object_motion) !== platform) {
      config.object_motion = before.object_motion;
      withheld.object_motion = cfg.object_motion;
    }
  }
  return { config, withheld };
}

/** One sentence for each setting that is `withheld`. */
export function withheldTexts(withheld: Withheld): string[] {
  const texts: string[] = [];
  for (const kind of Object.keys(withheld.tasks ?? {})) texts.push(`The settings of task ${kind} were taken out with it.`);
  const motion = withheld.object_motion;
  if (motion) {
    texts.push(
      isPlatformMotion(motion)
        ? `object_motion ${motion.type} was taken out: it is the motion of the 3D part of task part_following.`
        : `object_motion ${motion.type} was taken out: task part_following needs rigid6_dof, the motion of a platform.`,
    );
  }
  return texts;
}

/** The names of what is `withheld`. */
export const withheldNames = ({ tasks, ...settings }: Withheld): string[] => [
  ...Object.keys(settings),
  ...Object.keys(tasks ?? {}).map((kind) => `the settings of task ${kind}`),
];

/** Family of a scenario of the list; one that is not listed counts as contour following. */
export function scenarioFamily(scenario: Pick<ScenarioDescriptor, "task"> | undefined): RunFamily {
  return scenario ? FAMILY_OF[scenario.task] : "contour";
}

/** A scenario with values that fit the task of `cfg`: the one that it names, or else the first of that task. */
export function scenarioForTask(
  scenarios: readonly ScenarioDescriptor[],
  cfg: Pick<ScenarioConfig, "id" | "task">,
): ScenarioDescriptor | undefined {
  const fitting = scenarios.filter((sc) => sc.task === cfg.task.kind);
  return fitting.find((sc) => sc.slug === cfg.id) ?? fitting[0];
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
