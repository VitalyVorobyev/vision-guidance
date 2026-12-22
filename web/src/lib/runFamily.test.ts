import { describe, expect, it } from "vitest";
import type { RunResponse } from "../types/api";
import { configFamily, familyFlags, runFamily, scenarioFamily, staticCameraScenario } from "./runFamily";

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

describe("familyFlags", () => {
  it("marks the camera-travelled families", () => {
    expect(familyFlags("contour")).toEqual({ laser: false, poseReach: false, objectFollow: false, cameraPath: false });
    expect(familyFlags("laser").laser).toBe(true);
    expect(familyFlags("pose_reach").cameraPath).toBe(true);
    expect(familyFlags("object_follow").cameraPath).toBe(true);
  });
});
