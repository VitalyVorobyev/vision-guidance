/**
 * What a run or a scenario does, and the few capabilities that components branch on. It follows
 * from the setting `task` alone, never from the name of a scenario or from the blocks that a
 * configuration has. Pure.
 */

import type { ScenarioConfig, ScenarioDescriptor, ShownRun, Task } from "../types/api";

/**
 * `object_follow` is a moving part under the wrist camera, and also a part that a static camera sees
 * while the tool is guided (the same runner, see `isStaticCamera`).
 */
export type RunFamily = "contour" | "set_point" | "laser" | "pose_reach" | "object_follow";

const FAMILY_OF: Record<Task, RunFamily> = {
  planar_contour: "contour",
  set_point: "set_point",
  seam: "laser",
  pose_reach: "pose_reach",
  part_following: "object_follow",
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
  if (cfg.task !== "planar_contour" && cfg.task !== "set_point") return cfg;
  const toSetPoint = cfg.fidelity === "analytical" && (cfg.controller === "pbvs" || cfg.controller === "ibvs");
  return { ...cfg, task: toSetPoint ? "set_point" : "planar_contour" };
}

/** The task that a block belongs to; `foreign_blocks` of `vg-eval` refuses it with another one. */
const TASK_OF_BLOCK = {
  pose_reach: "pose_reach",
  object_follow: "part_following",
  seam_kind: "seam",
  surface_3d: "seam",
  custom_scene: "planar_contour",
} as const satisfies Partial<Record<keyof ScenarioConfig, Task>>;

/** Settings that a form holds back, because the task cannot have them. */
export type Withheld = Partial<Pick<ScenarioConfig, keyof typeof TASK_OF_BLOCK | "external_prior_mode">>;

const BLOCKS = Object.keys(TASK_OF_BLOCK) as (keyof typeof TASK_OF_BLOCK)[];

/**
 * `cfg`, whose task a form has changed, without the settings that the new task cannot have: that form
 * no longer shows them, and the server would refuse what the user did not touch and cannot see.
 * What was `withheld` before comes back if the new task can have it.
 */
export function withholdForeign(cfg: ScenarioConfig, before: Withheld): { config: ScenarioConfig; withheld: Withheld } {
  const config = { ...cfg };
  for (const block of BLOCKS) if (config[block] == null && before[block] != null) Object.assign(config, { [block]: before[block] });
  if (config.external_prior_mode.mode === "otsu" && before.external_prior_mode) config.external_prior_mode = before.external_prior_mode;

  const withheld: Withheld = {};
  for (const block of BLOCKS) {
    if (config[block] == null || TASK_OF_BLOCK[block] === cfg.task) continue;
    Object.assign(withheld, { [block]: config[block] });
    delete config[block];
  }
  if (cfg.task !== "planar_contour" && config.external_prior_mode.mode === "straight_line") {
    withheld.external_prior_mode = config.external_prior_mode;
    config.external_prior_mode = { mode: "otsu" };
  }
  return { config, withheld };
}

/** One sentence for each setting that is `withheld`. */
export function withheldTexts(withheld: Withheld): string[] {
  const texts = BLOCKS.filter((block) => withheld[block] != null).map(
    (block) => `${block} was taken out: it belongs to task ${TASK_OF_BLOCK[block]}.`,
  );
  if (withheld.external_prior_mode) {
    texts.push("external_prior_mode is otsu, the default, instead of straight_line, which belongs to task planar_contour.");
  }
  return texts;
}

/** Family of a scenario of the list; one that is not listed counts as contour following. */
export function scenarioFamily(scenario: Pick<ScenarioDescriptor, "task"> | undefined): RunFamily {
  return scenario ? configFamily(scenario) : "contour";
}

/** A scenario with values that fit the task of `cfg`: the one that it names, or else the first of that task. */
export function scenarioForTask(
  scenarios: readonly ScenarioDescriptor[],
  cfg: Pick<ScenarioConfig, "id" | "task">,
): ScenarioDescriptor | undefined {
  const fitting = scenarios.filter((sc) => sc.task === cfg.task);
  return fitting.find((sc) => sc.slug === cfg.id) ?? fitting[0];
}

/**
 * Family of a configuration. Without a `task` that this page knows it counts as contour following:
 * the log of a replay of recorded images has none.
 */
export function configFamily(cfg: Partial<Pick<ScenarioConfig, "task">>): RunFamily {
  return (cfg.task && FAMILY_OF[cfg.task]) ?? "contour";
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
