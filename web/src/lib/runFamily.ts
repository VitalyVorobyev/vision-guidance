/**
 * What a run or a scenario does, and the few capabilities that components branch on. It follows
 * from the setting `task` alone, never from the name of a scenario or from the blocks that a
 * configuration has. Pure.
 */

import type { ScenarioConfig, ScenarioDescriptor, ShownRun, Task, TaskKind } from "../types/api";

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

/** Height and tilt of the plane under the part. */
export const partPlane = (cfg: ScenarioConfig) => taskOf(cfg, "pose_reach") ?? cfg;
export const withPartPlane = (cfg: ScenarioConfig, plane: Partial<Pick<ScenarioConfig, "part_elevation_mm" | "part_tilt_deg">>) =>
  cfg.task.kind === "pose_reach" ? withTask(cfg, plane) : { ...cfg, ...plane };

/** Where the part lies on the table at the start. */
export const startPose = (cfg: ScenarioConfig) => (taskOf(cfg, "part_following") ?? cfg).initial_object_pose;
export const withStartPose = (cfg: ScenarioConfig, changed: Partial<ScenarioConfig["initial_object_pose"]>): ScenarioConfig => {
  const initial_object_pose = { ...startPose(cfg), ...changed };
  return cfg.task.kind === "part_following" ? withTask(cfg, { initial_object_pose }) : { ...cfg, initial_object_pose };
};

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
 * `cfg` with the task that its controller and its fidelity ask for, after a change of one of them:
 * the runner without images follows a contour or guides the camera to a pose, by the controller.
 */
export function withTaskOfController(cfg: ScenarioConfig): ScenarioConfig {
  if (cfg.task.kind !== "planar_contour" && cfg.task.kind !== "set_point") return cfg;
  const toSetPoint = cfg.fidelity === "analytical" && (cfg.controller === "pbvs" || cfg.controller === "ibvs");
  const kind = toSetPoint ? "set_point" : "planar_contour";
  return kind === cfg.task.kind ? cfg : { ...cfg, task: { kind } };
}

/**
 * The task that a setting belongs to: `vg-eval` refuses it with another one. A test compares this
 * with what it refuses.
 */
export const TASK_OF_SETTING = {
  seam_kind: "seam",
  surface_3d: "seam",
  custom_scene: "planar_contour",
  set_point_height_m: "set_point",
} as const satisfies Partial<Record<keyof ScenarioConfig, TaskKind>>;

/**
 * Settings that a form holds back, because the task cannot have them. `object_motion` is the motion
 * of the user while a 3D part has the one of a scenario, and after that the one of the part. `tasks`
 * has the settings of the tasks that the user has left.
 */
export type Withheld = Partial<Pick<ScenarioConfig, keyof typeof TASK_OF_SETTING | "external_prior_mode" | "object_motion">> & {
  tasks?: Partial<Record<TaskKind, Task>>;
};

/** Whether `task` has settings of its own. */
const hasSettings = (task: Task) => Object.keys(task).length > 1;

/** A 3D part moves only with its platform. */
export const isPlatformMotion = (motion: ScenarioConfig["object_motion"]) => motion.type === "rigid6_dof";

const SETTINGS = Object.keys(TASK_OF_SETTING) as (keyof typeof TASK_OF_SETTING)[];

/**
 * `cfg`, whose task a form has changed from `was`, without the settings that the new task cannot have: that form
 * no longer shows them, and the server would refuse what the user did not touch and cannot see.
 * What was `withheld` before comes back if the new task can have it. In a cell with a tool,
 * `tool_gap_mm` and `contour.desired_standoff_m` stay, and the server refuses them if they do not fit.
 */
export function withholdForeign(cfg: ScenarioConfig, before: Withheld, was: Task): { config: ScenarioConfig; withheld: Withheld } {
  const config = { ...cfg };
  for (const name of SETTINGS) if (config[name] == null && before[name] != null) Object.assign(config, { [name]: before[name] });
  if (config.external_prior_mode.mode === "otsu" && before.external_prior_mode) config.external_prior_mode = before.external_prior_mode;

  const withheld: Withheld = {};
  const tasks: Withheld["tasks"] = { ...before.tasks };
  const kept = tasks[cfg.task.kind];
  if (kept) config.task = kept;
  delete tasks[cfg.task.kind];
  if (was.kind !== cfg.task.kind && hasSettings(was)) tasks[was.kind] = was;
  if (Object.keys(tasks).length > 0) withheld.tasks = tasks;
  for (const name of SETTINGS) {
    if (config[name] == null || TASK_OF_SETTING[name] === cfg.task.kind) continue;
    Object.assign(withheld, { [name]: config[name] });
    delete config[name];
  }
  if (cfg.task.kind !== "planar_contour" && config.external_prior_mode.mode === "straight_line") {
    withheld.external_prior_mode = config.external_prior_mode;
    config.external_prior_mode = { mode: "otsu" };
  }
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
  const texts = SETTINGS.filter((name) => withheld[name] != null).map(
    (name) => `${name} was taken out: it belongs to task ${TASK_OF_SETTING[name]}.`,
  );
  if (withheld.external_prior_mode) {
    texts.push("external_prior_mode is otsu, the default, instead of straight_line, which belongs to task planar_contour.");
  }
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
