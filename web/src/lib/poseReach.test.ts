import { describe, expect, it } from "vitest";
import { basinPanels, bestIndices, cameraGoalText, expectedWaitS, failureModes } from "./poseReach";
import type { McRecord, McSummary, RunSummary } from "../types/api";

describe("bestIndices", () => {
  it("marks the lowest value, including ties", () => {
    expect(bestIndices([3, 1, 2, 1], [true, true, true, true], "low")).toEqual([1, 3]);
  });
  it("ignores nulls", () => {
    expect(bestIndices([null, 2, 5], [false, true, true], "low")).toEqual([1]);
  });
  it("does not mark a lone value", () => {
    expect(bestIndices([null, 2, null], [false, true, false], "low")).toEqual([]);
  });
  it("excludes failed columns when requested and someone succeeded", () => {
    expect(bestIndices([10, 30, 20], [false, true, true], "low", true)).toEqual([2]);
  });
  it("falls back to all columns when nobody succeeded", () => {
    expect(bestIndices([10, 30], [false, false], "low", true)).toEqual([0]);
  });
});

describe("cameraGoalText", () => {
  const text = (mm?: number, deg?: number) =>
    cameraGoalText({ tool_miss_if_goal_from_part_mm: mm, tool_miss_if_goal_from_part_deg: deg } as RunSummary);

  it("says that the camera is scored, and by how much the tool would miss", () => {
    expect(text(3.6701, 1.013)).toBe(
      "The goal is a camera pose, so the camera is scored. For a goal given in part coordinates " +
        "the tool would miss by 3.67 mm and 1.01° (not scored).",
    );
    expect(text(0, 0)).toContain("0.00 mm and 0.00°");
  });

  it("is absent for a run without a camera goal", () => {
    expect(text()).toBeNull();
  });
});

const rec = (law: string, est: boolean, success: boolean, failure: string | null): McRecord => ({
  trial: 0, seed: 0, law, use_estimator: est, start_offset_pos_mm: 1, start_offset_rot_deg: 2,
  part_pose_mm_deg: [0, 0, 0], success, final_pos_err_mm: 0, final_rot_err_deg: 0,
  time_to_converge_s: null, path_length_mm: 0, peak_speed_mm_s: 0, fov_exit: false, lost_frames: 0,
  saturation_fraction: 0, singularity_guard_steps: 0, stopped: false, failure,
});

describe("basin shaping", () => {
  const summary = [{ law: "pbvs", use_estimator: false, label: "PBVS" }, { law: "pbvs", use_estimator: true, label: "PBVS + est" }] as McSummary[];
  const records = [rec("pbvs", false, true, null), rec("pbvs", false, false, "fov"), rec("pbvs", false, false, "fov"), rec("pbvs", true, false, "stop")];
  it("splits records per variant and outcome", () => {
    const p = basinPanels(summary, records);
    expect(p).toHaveLength(2);
    expect(p[0]!.successes).toHaveLength(1);
    expect(p[0]!.failures).toHaveLength(2);
    expect(p[1]!.failures).toHaveLength(1);
  });
  it("counts failure modes", () => {
    expect(failureModes(records, "pbvs", false)).toEqual([["fov", 2]]);
  });
});

describe("expectedWaitS", () => {
  it("scales with trials and variants", () => {
    expect(expectedWaitS(true, 50, 7)).toBeCloseTo(40.25, 1);
    expect(expectedWaitS(false, 200, 4)).toBeLessThan(5);
  });
});
