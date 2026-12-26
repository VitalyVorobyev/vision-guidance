import { describe, expect, it } from "vitest";
import e4 from "../types/__fixtures__/runResponse.e4";
import g8 from "../types/__fixtures__/runResponse.g8";
import scenarioList from "../types/__fixtures__/scenarioList";
import taskSettings from "../types/__fixtures__/taskSettings";
import type { RunResponse, ScenarioConfig, ScenarioDescriptor, Task, TaskKind } from "../types/api";
import {
  TASK_OF_SETTING,
  type Withheld,
  configFamily,
  familyFlags,
  runConfig,
  runFamily,
  scenarioFamily,
  scenarioForTask,
  withTaskOfController,
  withheldNames,
  withheldTexts,
  withholdForeign,
} from "./runFamily";

const run = (config: object, id = "e4_eye_in_hand_contour_follow", over: object = {}) =>
  ({ log: { scenario_id: id, config }, ...over }) as unknown as RunResponse;

describe("scenarioFamily", () => {
  it("is what the scenario runs", () => {
    const families = scenarioList.map((d) => [d.experiment, scenarioFamily(d)].join(" "));
    expect([...new Set(families)].sort()).toEqual([
      "E0 contour", "E0 set_point", "E1 contour", "E2 contour", "E3 contour", "E4 contour", "E5 laser", "E6 contour",
      "G1 pose_reach", "G7 object_follow", "G8 object_follow",
    ]);
    expect(scenarioFamily(undefined)).toBe("contour");
  });
});

describe("configFamily and runFamily", () => {
  it("follow from the task, whatever the scenario is called and whatever blocks there are", () => {
    const family: [TaskKind, string][] = [
      ["planar_contour", "contour"],
      ["set_point", "set_point"],
      ["seam", "laser"],
      ["pose_reach", "pose_reach"],
      ["part_following", "object_follow"],
    ];
    for (const [task, expected] of family) {
      for (const id of ["e5_tilted_plane_laser", "g1_pose_reach_nominal", "g7_dome_fast_motion"]) {
        const config = { id, task: { kind: task }, pose_reach: {}, controller: "pbvs", fidelity: "analytical" };
        expect(configFamily(config as never), `${id} ${task}`).toBe(expected);
        expect(runFamily(run(config, id)), `${id} ${task}`).toBe(expected);
      }
    }
  });

  it("take the server's reading of the configuration in an older log", () => {
    const older = run({ id: "e1_external_line_open_loop", external_prior_mode: { mode: "otsu" } }, "e1_external_line_open_loop", {
      config: { task: { kind: "planar_contour" }, external_prior_mode: { mode: "straight_line" } },
    });
    expect(runConfig(older).external_prior_mode).toEqual({ mode: "straight_line" });
    expect(runFamily(run({ id: "e5_tilted_plane_laser" }, "e5_tilted_plane_laser", { config: { task: { kind: "seam" } } }))).toBe("laser");
  });

  it("take a run without a task that the page knows for contour following", () => {
    expect(runFamily(null)).toBe("contour");
    expect(runFamily(run({}))).toBe("contour");
    expect(runFamily(run({ task: { kind: "of_a_later_version" } }))).toBe("contour");
    expect(runFamily({ log: { config: null } } as unknown as RunResponse)).toBe("contour");
  });
});

describe("scenarioForTask", () => {
  const scenarios = scenarioList as ScenarioDescriptor[];
  it("prefers the scenario that the configuration names, if it has that task", () => {
    const g8Config = (g8 as unknown as RunResponse).log.config;
    expect(scenarioForTask(scenarios, g8Config)?.slug).toBe("g8_static_guide_occluded");
    expect(scenarioForTask(scenarios, { ...g8Config, task: { kind: "seam" } })?.slug).toBe("e5_tilted_plane_laser");
    expect(scenarioForTask([], g8Config)).toBeUndefined();
  });
});

describe("withholdForeign", () => {
  const line: ScenarioConfig = {
    ...(e4 as unknown as RunResponse).log.config,
    external_prior_mode: { mode: "straight_line" },
    custom_scene: { shape: "x" },
  };
  const change = (cfg: ScenarioConfig, task: Task, withheld: Withheld) => withholdForeign({ ...cfg, task }, withheld, cfg.task);
  const following = (g8 as unknown as RunResponse).log.config.task;

  it("takes out what the new task cannot have, says so, and gives it back", () => {
    const { config, withheld } = change(line, { kind: "set_point" }, {});
    expect(config.external_prior_mode).toEqual({ mode: "otsu" });
    expect(config).not.toHaveProperty("custom_scene");
    const texts = withheldTexts(withheld);
    expect(texts).toHaveLength(2);
    expect(texts[0]).toMatch(/custom_scene was taken out/);
    expect(texts[1]).toMatch(/external_prior_mode is otsu, the default, instead of straight_line/);
    // By way of a third task.
    const seam = change({ ...config, surface_3d: null }, { kind: "seam" }, withheld);
    expect(withheldTexts(seam.withheld)).toEqual(texts);
    expect(change(seam.config, { kind: "planar_contour" }, seam.withheld)).toEqual({
      config: { ...line, surface_3d: null },
      withheld: {},
    });
  });

  it("does not put back what has another value by now", () => {
    const { withheld } = change(line, { kind: "set_point" }, {});
    const chosen: ScenarioConfig = { ...line, external_prior_mode: { mode: "coarse_mask_only" }, custom_scene: { shape: "y" } };
    expect(withholdForeign(chosen, withheld, { kind: "set_point" })).toEqual({ config: chosen, withheld: {} });
  });

  it("knows the task of every setting that the server takes with one task only", () => {
    const known = Object.entries({ ...TASK_OF_SETTING, external_prior_mode: "planar_contour" });
    expect(Object.fromEntries(known.map(([name, task]) => [name, [task]]))).toEqual(taskSettings);
  });

  it("takes the height of a set point out of a contour run, and gives it back", () => {
    const point: ScenarioConfig = { ...line, task: { kind: "set_point" }, external_prior_mode: { mode: "otsu" }, custom_scene: null, set_point_height_m: 0.4 };
    const { config, withheld } = change(point, { kind: "planar_contour" }, {});
    expect(config).not.toHaveProperty("set_point_height_m");
    expect(withheldTexts(withheld)).toEqual(["set_point_height_m was taken out: it belongs to task set_point."]);
    expect(change(config, { kind: "set_point" }, withheld)).toEqual({ config: point, withheld: {} });
  });

  it("changes between the motion of the user and the one of the 3D part, whatever its values are by then", () => {
    const own = line.object_motion;
    const platform = { type: "rigid6_dof", wobble_deg: 3 } as unknown as ScenarioConfig["object_motion"];
    const part: ScenarioConfig = { ...line, task: following, object_motion: platform };
    const back = change(part, { kind: "seam" }, { object_motion: own });
    expect(back.config.object_motion).toEqual(own);
    expect(back.withheld.object_motion).toEqual(platform);
    expect(withheldTexts(back.withheld).join()).toContain("object_motion rigid6_dof was taken out");
    const third = change(back.config, { kind: "planar_contour" }, back.withheld);
    expect(third.withheld.object_motion).toEqual(platform);
    const again = change(third.config, { kind: "part_following" } as Task, third.withheld);
    expect([again.config.object_motion, again.withheld.object_motion]).toEqual([platform, own]);
    // Nothing is held back of a configuration that had a platform motion all along.
    expect(change(part, { kind: "seam" }, {}).config.object_motion).toEqual(platform);
  });

  it("keeps the settings of a task while the run has another one", () => {
    const { config, withheld } = change({ ...line, task: following }, { kind: "seam" }, {});
    expect([config.task, withheld.tasks]).toEqual([{ kind: "seam" }, { part_following: following }]);
    expect(withheldTexts(withheld).join()).toContain("The settings of task part_following were taken out");
    expect(withheldNames(withheld)).toContain("the settings of task part_following");
    // Also those that the form has just made from the defaults give way to them.
    const made = { ...following, eih_scale: 1 } as Task;
    const back = change(config, made, withheld);
    expect([back.config.task, back.withheld.tasks]).toEqual([following, undefined]);
  });

  it("keeps every block with its own task only", () => {
    const blocks = { pose_reach: {}, seam_kind: "lap_joint_seam", surface_3d: {}, custom_scene: {} };
    const kept = (kind: TaskKind) => Object.keys(blocks).filter((b) => b in change({ ...line, ...blocks } as never, { kind } as Task, {}).config);
    expect(kept("planar_contour")).toEqual(["custom_scene"]);
    expect(kept("set_point")).toEqual([]);
    expect(kept("seam")).toEqual(["seam_kind", "surface_3d"]);
    expect(kept("pose_reach")).toEqual(["pose_reach"]);
    expect(kept("part_following")).toEqual([]);
  });
});

describe("familyFlags", () => {
  it("marks the camera-travelled families", () => {
    expect(familyFlags("contour")).toEqual({ laser: false, poseReach: false, objectFollow: false, cameraPath: false });
    expect(familyFlags("laser").laser).toBe(true);
    expect(familyFlags("pose_reach").cameraPath).toBe(true);
    expect(familyFlags("object_follow").cameraPath).toBe(true);
  });
});

describe("withTaskOfController", () => {
  it("moves a run between a contour and a camera pose, and leaves every other task as it is", () => {
    const task = (over: Partial<ScenarioConfig>) => withTaskOfController(over as ScenarioConfig).task.kind;
    expect(task({ task: { kind: "planar_contour" }, fidelity: "analytical", controller: "pbvs" })).toBe("set_point");
    expect(task({ task: { kind: "set_point" }, fidelity: "analytical", controller: "open_loop_baseline" })).toBe("planar_contour");
    expect(task({ task: { kind: "set_point" }, fidelity: "synthetic_image", controller: "pbvs" })).toBe("planar_contour");
    expect(task({ task: { kind: "pose_reach" }, fidelity: "analytical", controller: "pbvs" })).toBe("pose_reach");
  });
});
