// @vitest-environment happy-dom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { expect, it, vi } from "vitest";
import g7Clutter from "../types/__fixtures__/runResponse.g7Clutter";
import g8 from "../types/__fixtures__/runResponse.g8";
import type { RunResponse } from "../types/api";
import { taskOf } from "../lib/runFamily";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { TaskTab } from "./TaskTab";

vi.mock("../api/client", () => ({ api: new Proxy({}, { get: () => () => new Promise(() => {}) }) }));

/** The task tab as text, for a guided run with this result of the joint error. */
async function shown(tool_without_joint_error?: object): Promise<string> {
  const run = structuredClone(g8) as unknown as RunResponse;
  Object.assign(run.object_follow!.static_guide!, { guide: true, final_tool_mm: 3.7, final_tool_deg: 0.69, tool_without_joint_error });
  return textOf(run);
}

async function textOf(run: RunResponse): Promise<string> {
  vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);
  useGuidanceStore.setState({ runData: run, stepIndex: 0 });
  const page = document.body.appendChild(document.createElement("div"));
  const root = createRoot(page);
  await act(async () => root.render(<TooltipProvider><TaskTab /></TooltipProvider>));
  const text = page.textContent;
  await act(async () => root.unmount());
  return text;
}

it("shows the full error of the tool next to the one that is judged", async () => {
  const text = await shown({ pos_mm: 0.33, rot_deg: 0.07, effect_mm: 3.78, effect_deg: 0.7 });
  expect(text).toContain("Final tool position3.70");
  expect(text).toContain("Without the joint error0.33");
  expect(text).toMatch(/robot with this joint error is really off by the full 3\.70 mm and 0\.69°/);
});

it("says nothing about a joint error in a run without one", async () => {
  expect(await shown()).not.toContain("joint error");
});

const zeros = { n: 0, rms_mm: 0, rms_deg: 0, p95_mm: 0, p95_deg: 0, max_mm: 0, max_deg: 0 };
const nothing = { follow: undefined, follow_camera: undefined, estimate: undefined };

it.each([
  ["now", { ...nothing, symmetry_flips: undefined, fov_exit_steps: undefined, max_coast_s: undefined }],
  // A report from before has zeros, and says with `n` that they are no measurement.
  [
    "before",
    { follow: zeros, follow_camera: zeros, estimate: zeros, symmetry_flips: 0, fov_exit_steps: 0, max_coast_s: 0 },
  ],
])("shows no error for a part that was never found, in a report from %s", async (_, report) => {
  const run = structuredClone(g7Clutter) as unknown as RunResponse;
  Object.assign(run.object_follow!, { lock_time_s: null, reacquire_s: null, coverage_95_pct: null, ...report });
  taskOf(run.log.config, "part_following")!.gates = {
    max_follow_rms_mm: 1.5,
    max_symmetry_flips: 0,
    max_fov_exit_steps: 0,
    min_coverage_95_pct: 80,
  };
  const text = await textOf(run);
  for (const row of ["Follow RMS, position", "Estimate RMS, position", "Lock-on", "Symmetry flips", "FOV exits", "95 % coverage", "Longest coast"])
    expect(text).toContain(`${row}not measured`);
  expect(text).not.toMatch(/\b0\.00 (mm|°)/);
  expect(text).toContain("The part was never found");
});

it("shows the joint limits apart, and one number for a log that does not tell them apart", async () => {
  const run = structuredClone(g8) as unknown as RunResponse;
  // This run only measures. A robot that moves is in the pipeline.
  run.description.pipeline.push({ stage: "robot", label: "Robot", detail: "" });
  Object.assign(run.log.summary, {
    min_joint_margin_rad: 0.05,
    saturation_fraction: 0.3,
    joint_limits: { at_position: [{ joint: 3, time_s: 3.2 }], steps_at_speed_limit_frac: 0, steps_at_acceleration_limit_frac: 0.125 },
  });
  Object.assign(run.log.steps[0]!, { actuator_saturated: true, joint_limits: { at_position: [3], acceleration: true } });
  const now = await textOf(run);
  expect(now).toContain("Smallest distance to a limit of the robot2.9°");
  expect(now).toContain("Held at the position limitjoint 3: 3.20 s");
  expect(now).toContain("Steps at the speed limit0.0 %");
  expect(now).toContain("Steps at the acceleration limit12.5 %");
  expect(now).toContain("joint 3 at the position limit");

  delete run.log.summary.joint_limits;
  delete run.log.steps[0]!.joint_limits;
  const before = await textOf(run);
  expect(before).toContain("Steps at any limit of the motion30.0 %");
  expect(before).not.toContain("Held at the position limit");
});

it("shows no distance to a joint limit for a replay, which moves no joint", async () => {
  const run = structuredClone(g8) as unknown as RunResponse;
  // A replay has no scenario in its configuration. Its log from before has pi in place of a distance.
  delete (run.log.config as Partial<typeof run.log.config>).id;
  delete run.log.summary.joint_limits;
  run.log.summary.min_joint_margin_rad = Math.PI;
  for (const step of run.log.steps) {
    step.min_joint_margin_rad = Math.PI;
    delete step.joint_limits;
  }
  const text = await textOf(run);
  expect(text).toContain("Smallest distance to a limit of the robotnot measured");
  expect(text).not.toContain("180.0°");
  expect(text).not.toContain("margin 3.14");
  expect(text).not.toContain("Steps at any limit of the motion");
});

it("names every reason of a failed run once, those of the report and those of the general limits", async () => {
  const run = structuredClone(g8) as unknown as RunResponse;
  run.object_follow!.failure_reasons = ["the tool is off"];
  Object.assign(run.log.summary, { success: false, failure_reasons: ["the tool is off", "the run is too slow"] });
  const text = await textOf(run);
  expect(text.split("the tool is off")).toHaveLength(2);
  expect(text.split("the run is too slow")).toHaveLength(2);
});
