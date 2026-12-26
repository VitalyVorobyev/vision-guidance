import { describe, expect, it } from "vitest";
import scenarioList from "../types/__fixtures__/scenarioList";
import type { RunResponse, ScenarioConfig } from "../types/api";
import { configFamily, familyFlags, runFamily, scenarioFamily, staticCameraScenario, withTaskOfController } from "./runFamily";

const run = (over: Record<string, unknown>, id = "e1_x") =>
  ({ log: { scenario_id: id }, ...over }) as unknown as RunResponse;

describe("scenarioFamily", () => {
  it("uses the server's descriptor, falling back to the slug prefix", () => {
    expect(scenarioFamily("g7_dome_fast_motion")).toBe("object_follow");
    expect(scenarioFamily("custom", { experiment: "G7" })).toBe("object_follow");
    expect(scenarioFamily("g1_pose_reach_nominal")).toBe("pose_reach");
    expect(scenarioFamily("custom", { guidance_laws: [{ id: "pbvs" }] as never })).toBe("pose_reach");
    expect(scenarioFamily("e5_tilted_plane_laser")).toBe("laser");
    expect(scenarioFamily("e1_external_line_open_loop", { experiment: "E1" })).toBe("contour");
  });

  it("runs G8 (static camera) as an object follower without the follower switches", () => {
    expect(scenarioFamily("g8_static_guide_occluded")).toBe("object_follow");
    expect(scenarioFamily("custom", { experiment: "G8" })).toBe("object_follow");
    expect(staticCameraScenario("g8_static_measure")).toBe(true);
    expect(staticCameraScenario("custom", { experiment: "G8" })).toBe(true);
    expect(staticCameraScenario("g7_dome_conveyor_wobble", { experiment: "G7" })).toBe(false);
  });
});

describe("configFamily", () => {
  it("is the runner the server picks for the edited config", () => {
    expect(configFamily({ id: "g8_static_guide", object_follow: {} as never })).toBe("object_follow");
    expect(configFamily({ id: "e5_x", pose_reach: {} as never })).toBe("laser");
    expect(configFamily({ id: "mine", pose_reach: {} as never })).toBe("pose_reach");
    expect(configFamily({ id: "e5_curved_surface_seam" })).toBe("laser");
    expect(configFamily({ id: "e4_x" })).toBe("contour");
    expect(configFamily({ id: "e0_x", controller: "ibvs", fidelity: "analytical" })).toBe("set_point");
    expect(configFamily({ id: "e4_x", controller: "ibvs", fidelity: "synthetic_image" })).toBe("contour");
  });
});

describe("runFamily", () => {
  it("reads what the server put in the run", () => {
    expect(runFamily(null)).toBe("contour");
    expect(runFamily(run({ object_follow: {} }))).toBe("object_follow");
    expect(runFamily(run({ object_asset: {} }))).toBe("object_follow");
    expect(runFamily(run({ pose_reach: {} }))).toBe("pose_reach");
    expect(runFamily(run({ surface_mesh: {} }))).toBe("laser");
    expect(runFamily(run({}, "e5_tilted_plane_laser"))).toBe("laser");
    expect(runFamily(run({}))).toBe("contour");
  });
});

describe("a run without images", () => {
  const e0 = (controller: string) => ({ log: { scenario_id: "e0", config: { controller, fidelity: "analytical" } } }) as never;
  it("goes to a pose with a guidance law, and follows a line without one", () => {
    expect(runFamily(e0("pbvs"))).toBe("set_point");
    expect(runFamily(e0("contour_closed_loop"))).toBe("contour");
    const meta = scenarioList.find((d) => d.slug === "e0_ibvs_converge");
    expect(scenarioFamily("e0_ibvs_converge", meta)).toBe("set_point");
    // The Studio does not list the regression scenarios, but it can show and sweep them.
    for (const d of scenarioList) expect(scenarioFamily(d.slug), d.slug).toBe(scenarioFamily(d.slug, d));
    expect(familyFlags("set_point").cameraPath).toBe(true);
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
    const task = (over: Partial<ScenarioConfig>) => withTaskOfController(over as ScenarioConfig).task;
    expect(task({ task: "planar_contour", fidelity: "analytical", controller: "pbvs" })).toBe("set_point");
    expect(task({ task: "set_point", fidelity: "analytical", controller: "open_loop_baseline" })).toBe("planar_contour");
    expect(task({ task: "set_point", fidelity: "synthetic_image", controller: "pbvs" })).toBe("planar_contour");
    expect(task({ task: "pose_reach", fidelity: "analytical", controller: "pbvs" })).toBe("pose_reach");
  });
});
