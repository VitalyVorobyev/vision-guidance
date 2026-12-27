import { describe, expect, it } from "vitest";
import scenarioList from "../types/__fixtures__/scenarioList";
import type { KeptSettings, ObjectMotion, RunResponse, Task, TaskKind } from "../types/api";
import { configFamily, familyFlags, keptNames, keptTexts, runConfig, runFamily, scenarioFamily } from "./runFamily";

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
        const config = { id, task: { kind: task, controller: "pbvs", fidelity: "analytical" } };
        expect(configFamily(config as never), `${id} ${task}`).toBe(expected);
        expect(runFamily(run(config, id)), `${id} ${task}`).toBe(expected);
      }
    }
  });

  it("take the server's reading of the configuration in an older log", () => {
    const task = { kind: "planar_contour", external_prior_mode: { mode: "straight_line" } };
    const older = run({ id: "e1_external_line_open_loop", external_prior_mode: { mode: "otsu" } }, "e1_external_line_open_loop", {
      config: { task },
    });
    expect(runConfig(older).task).toEqual(task);
    expect(runFamily(run({ id: "e5_tilted_plane_laser" }, "e5_tilted_plane_laser", { config: { task: { kind: "seam" } as Task } }))).toBe("laser");
  });

  it("take a run without a task that the page knows for contour following", () => {
    expect(runFamily(null)).toBe("contour");
    expect(runFamily(run({}))).toBe("contour");
    expect(runFamily(run({ task: { kind: "of_a_later_version" } }))).toBe("contour");
    expect(runFamily({ log: { config: null } } as unknown as RunResponse)).toBe("contour");
  });
});

describe("what is kept for another task", () => {
  it("is named for the page and for a saved scenario", () => {
    const kept: KeptSettings = { tasks: [{ kind: "seam" } as Task], object_motion: { type: "static" }, shading: "photometric" };
    expect(keptNames(kept)).toEqual(["the settings of task seam", "object_motion", "render.shading"]);
    expect(keptTexts(kept)).toEqual([
      "The settings of task seam come back with it.",
      expect.stringContaining("object_motion static: task part_following needs rigid6_dof"),
      expect.stringContaining("render.shading photometric"),
    ]);
    const two = [{ kind: "seam" }, { kind: "set_point" }] as Task[];
    expect(keptTexts({ tasks: two })).toEqual(["The settings of each of these tasks come back with it: seam, set_point."]);
    const platform = { type: "rigid6_dof" } as unknown as ObjectMotion;
    expect(keptTexts({ tasks: [], object_motion: platform })).toEqual([expect.stringContaining("the motion of the 3D part")]);
    const atTool: KeptSettings = { tasks: [], cells: [["seam", "a"]], at_tool: [25, null] };
    expect(keptNames(atTool)).toEqual(["task.tool_gap_mm"]);
    expect(keptTexts(atTool)).toEqual(["task.tool_gap_mm 25 comes back with task planar_contour in a cell with a tool."]);
    expect([keptNames({ tasks: [] }), keptTexts({ tasks: [] })]).toEqual([[], []]);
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
