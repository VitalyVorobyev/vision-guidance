import { describe, expect, it } from "vitest";
import {
  CAMERA_FRAME,
  EST_OBJECT_FRAME,
  GOAL_FRAME,
  HEALTHY,
  LINK_POSE_STRIDE,
  OBJECT_FRAME,
  TCP_FRAME,
  bakeRunFrames,
  fallbackHint,
  stageLabel,
  toolFrame,
  linkFramesProblem,
  meshUrl,
  robotDrawing,
} from "./robotScene";
import type { Isometry3Json, LinkFramesWire, RobotInfo, RunResponse, StepRecord } from "../types/api";

function iso(x: number): Isometry3Json {
  return { rotation: [0, 0, 0, 1], translation: [x, 0, 0] };
}

/** A run of `n` steps whose poses encode the step index, so a mix-up shows. */
function run(n: number, linkFrames?: LinkFramesWire): RunResponse {
  const steps = Array.from({ length: n }, (_, k) => ({
    step: k,
    sim_time_s: k * 0.02,
    true_world_se3_tcp: iso(100 + k),
    true_world_se3_cam: iso(200 + k),
    true_world_se3_object: iso(300 + k),
  })) as unknown as StepRecord[];
  return { log: { steps }, ...(linkFrames ? { link_frames: linkFrames } : {}) } as unknown as RunResponse;
}

/** Packed poses of `frames` for `n` steps: translation x = 10·frame + step, a distinct quaternion. */
function links(n: number, frames = ["world", "ur5e/base", "ur5e/tool0"]): LinkFramesWire {
  const samples = Array.from({ length: n }, (_, k) =>
    frames.flatMap((_, f) => (f === 0 ? [0, 0, 0, 0, 0, 0, 1] : [10 * f + k, 0.5, -0.5, 0.1 * f, 0.2, 0.3, 0.9])),
  );
  return { robot_id: "ur5e", dt: 0.01, frames, samples };
}

function info(patch: Partial<RobotInfo> = {}): RobotInfo {
  return {
    id: "ur5e",
    name: "UR5e",
    base_link: "base",
    tcp_link: "tool0",
    assets_url: "/api/robot/assets/",
    visuals: [
      { link: "base", mesh: "meshes/base.glb", available: true, bytes: 1 },
      { link: "tool0", mesh: "meshes/tool0.glb", available: true, bytes: 1 },
    ],
    meshes_available: true,
    meshes_hint: "Run scripts/fetch-robot-meshes.sh and reload.",
    license: null,
    source: null,
    ...patch,
  };
}

describe("linkFramesProblem", () => {
  it("accepts one aligned sample per step", () => {
    expect(linkFramesProblem(links(4), 4)).toBeNull();
  });
  it("rejects absent, misnamed, short and misaligned data", () => {
    expect(linkFramesProblem(undefined, 4)).toMatch(/no link poses/);
    expect(linkFramesProblem(links(4, ["base", "ur5e/tool0"]), 4)).toMatch(/world/);
    expect(linkFramesProblem(links(3), 4)).toMatch(/3 link-pose samples for 4 steps/);
    const ragged = links(4);
    ragged.samples[2] = ragged.samples[2]!.slice(0, -1);
    expect(linkFramesProblem(ragged, 4)).toMatch(/sample 2 has 20 numbers, expected 21/);
  });
});

describe("bakeRunFrames", () => {
  it("lists world, the links in server order, then the true frames", () => {
    const baked = bakeRunFrames(run(3, links(3)));
    expect(baked.frames).toEqual(["world", "ur5e/base", "ur5e/tool0", TCP_FRAME, CAMERA_FRAME, OBJECT_FRAME]);
    expect(baked.robotId).toBe("ur5e");
    expect(baked.dt).toBe(0.01);
    expect(baked.samples).toHaveLength(3);
  });

  it("unpacks each link pose of each step and keeps every sample aligned with the frames", () => {
    const baked = bakeRunFrames(run(3, links(3)));
    for (const [k, sample] of baked.samples.entries()) {
      expect(sample.t).toBeCloseTo(k * 0.02);
      expect(sample.world_se3_frame).toHaveLength(baked.frames.length);
      expect(sample.world_se3_frame[0]).toEqual({ rotation: [0, 0, 0, 1], translation: [0, 0, 0] });
      expect(Array.from(sample.world_se3_frame[1]!.translation)).toEqual([10 + k, 0.5, -0.5]);
      expect(Array.from(sample.world_se3_frame[1]!.rotation)).toEqual([0.1, 0.2, 0.3, 0.9]);
      expect(Array.from(sample.world_se3_frame[2]!.translation)).toEqual([20 + k, 0.5, -0.5]);
      expect(Array.from(sample.world_se3_frame[2]!.rotation)).toEqual([0.2, 0.2, 0.3, 0.9]);
      // The true frames come from the log's own poses of that step.
      expect(Array.from(sample.world_se3_frame[3]!.translation)).toEqual([100 + k, 0, 0]);
      expect(Array.from(sample.world_se3_frame[4]!.translation)).toEqual([200 + k, 0, 0]);
      expect(Array.from(sample.world_se3_frame[5]!.translation)).toEqual([300 + k, 0, 0]);
    }
  });

  it("uses the pose stride the server documents", () => {
    expect(LINK_POSE_STRIDE).toBe(7);
  });

  it("still bakes the true frames when the run has no usable link poses", () => {
    for (const r of [run(3), run(3, links(2))]) {
      const baked = bakeRunFrames(r);
      expect(baked.frames).toEqual(["world", TCP_FRAME, CAMERA_FRAME, OBJECT_FRAME]);
      expect(baked.robotId).toBeNull();
      expect(baked.dt).toBeCloseTo(0.02);
      expect(baked.samples.every((s) => s.world_se3_frame.length === 4)).toBe(true);
      expect(Array.from(baked.samples[2]!.world_se3_frame[1]!.translation)).toEqual([102, 0, 0]);
    }
  });

  it("handles an empty run", () => {
    const baked = bakeRunFrames(run(0));
    expect(baked.samples).toEqual([]);
    expect(baked.dt).toBe(0.01);
  });
});

describe("bakeRunFrames (G7 object following)", () => {
  it("adds the estimate and goal frames, held over gaps, with per-step visibility", () => {
    const r = run(4);
    const ops = [
      null,
      { est_world_se3_object: iso(500), goal_world_se3_cam: iso(600) },
      { est_world_se3_object: iso(501) },
      { est_world_se3_object: iso(502), goal_world_se3_cam: iso(602) },
    ];
    r.log.steps.forEach((s, k) => {
      if (ops[k]) s.object_pose = { detection: false, coast_s: 0, object_in_view: true, ...ops[k] };
    });
    const baked = bakeRunFrames(r);
    expect(baked.frames.slice(-2)).toEqual([EST_OBJECT_FRAME, GOAL_FRAME]);
    const est = baked.frames.indexOf(EST_OBJECT_FRAME);
    const goal = baked.frames.indexOf(GOAL_FRAME);
    expect(baked.samples.map((s) => s.world_se3_frame[est]!.translation[0])).toEqual([500, 500, 501, 502]);
    expect(baked.samples.map((s) => s.world_se3_frame[goal]!.translation[0])).toEqual([600, 600, 600, 602]);
    expect(baked.objectTrack).toEqual({ est: [false, true, true, true], goal: [false, true, false, true] });
    // The true object frame is untouched by the estimate.
    const obj = baked.frames.indexOf(OBJECT_FRAME);
    expect(baked.samples.map((s) => s.world_se3_frame[obj]!.translation[0])).toEqual([300, 301, 302, 303]);
  });

  it("adds nothing for runs without object poses", () => {
    const baked = bakeRunFrames(run(3));
    expect(baked.frames).not.toContain(EST_OBJECT_FRAME);
    expect(baked.objectTrack).toBeUndefined();
  });
});

describe("robotDrawing", () => {
  const baked = bakeRunFrames(run(2, links(2)));

  it("draws meshes when the server has them and the run has a frame for every meshed link", () => {
    expect(robotDrawing(info(), baked)).toEqual({ kind: "meshes" });
  });
  it("falls back without robot info (older server or failed request)", () => {
    expect(robotDrawing(null, baked)).toEqual({ kind: "primitives", reason: "no_robot_info" });
  });
  it("falls back when a mesh is missing on the server", () => {
    expect(robotDrawing(info({ meshes_available: false }), baked)).toEqual({
      kind: "primitives",
      reason: "meshes_missing",
    });
    expect(robotDrawing(info({ visuals: [] }), baked).kind).toBe("primitives");
  });
  it("falls back after a failed load", () => {
    expect(robotDrawing(info(), baked, { ...HEALTHY, loadError: "404" })).toEqual({
      kind: "primitives",
      reason: "load_failed",
    });
  });
  it("falls back when the view is too slow with meshes, unless the viewer insists", () => {
    const slow = { ...HEALTHY, slowFrameMs: 50 };
    expect(robotDrawing(info(), baked, slow)).toEqual({ kind: "primitives", reason: "too_slow" });
    expect(robotDrawing(info(), baked, { ...slow, forced: true })).toEqual({ kind: "meshes" });
  });
  it("falls back when the run lacks link poses, or lacks one meshed link", () => {
    const noLinks = { kind: "primitives", reason: "no_link_poses" };
    expect(robotDrawing(info(), null)).toEqual(noLinks);
    expect(robotDrawing(info(), bakeRunFrames(run(2)))).toEqual(noLinks);
    expect(robotDrawing(info({ id: "other" }), baked)).toEqual(noLinks);
    const partial = bakeRunFrames(run(2, links(2, ["world", "ur5e/base"])));
    expect(robotDrawing(info(), partial)).toEqual(noLinks);
  });
});

describe("fallbackHint", () => {
  it("says nothing when meshes are drawn", () => {
    expect(fallbackHint({ kind: "meshes" }, info())).toBeNull();
  });
  it("says what the server says when meshes are missing or failed", () => {
    for (const reason of ["meshes_missing", "load_failed"] as const) {
      expect(fallbackHint({ kind: "primitives", reason }, info())).toContain("scripts/fetch-robot-meshes.sh");
    }
  });
  it("calls the robot by the name in its manifest", () => {
    const drawing = { kind: "primitives", reason: "meshes_missing" } as const;
    expect(fallbackHint(drawing, info({ name: "Arm 7" }))).toMatch(/^Arm 7: /);
  });
  it("reports the measured frame time when the meshes are too slow, and not the script", () => {
    const hint = fallbackHint({ kind: "primitives", reason: "too_slow" }, info(), { ...HEALTHY, slowFrameMs: 49.6 });
    expect(hint).toContain("50 ms per frame");
    expect(hint).not.toContain("fetch-robot-meshes");
  });
  it("does not send the user to the script when the script would not help", () => {
    expect(fallbackHint({ kind: "primitives", reason: "no_robot_info" }, null)).not.toContain("fetch-robot-meshes");
  });
});

describe("toolFrame", () => {
  const arm = info({ id: "arm-7", tcp_link: "wrist_plate" });
  const baked = (frames: string[]) =>
    bakeRunFrames(run(2, { ...links(2, ["world", ...frames]), robot_id: "arm-7" }));

  it("is the tool link that the manifest names", () => {
    expect(toolFrame(arm, baked(["arm-7/base", "arm-7/wrist_plate"]))).toBe("arm-7/wrist_plate");
  });
  it("is the logged tool pose without that link, or for another robot", () => {
    expect(toolFrame(arm, baked(["arm-7/base", "arm-7/tool0"]))).toBe(TCP_FRAME);
    expect(toolFrame(info(), baked(["arm-7/base", "arm-7/tool0"]))).toBe(TCP_FRAME);
    expect(toolFrame(null, baked(["arm-7/base", "arm-7/tool0"]))).toBe(TCP_FRAME);
  });
});

describe("stageLabel", () => {
  it("names the robot in the robot's stage only", () => {
    const stage = { stage: "robot", label: "Kinematic model", detail: "" } as const;
    expect(stageLabel(stage, info({ name: "Arm 7" }))).toBe("Kinematic model: Arm 7");
    expect(stageLabel(stage, null)).toBe("Kinematic model");
    expect(stageLabel({ ...stage, stage: "camera" }, info())).toBe("Kinematic model");
  });
});

describe("meshUrl", () => {
  it("joins the assets URL and the manifest-relative path", () => {
    expect(meshUrl(info(), "meshes/base.glb")).toBe("/api/robot/assets/meshes/base.glb");
    expect(meshUrl(info({ assets_url: "/a" }), "meshes/x y.glb")).toBe("/a/meshes/x%20y.glb");
  });
});
