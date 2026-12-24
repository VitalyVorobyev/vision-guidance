// @vitest-environment happy-dom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { expect, it, vi } from "vitest";
import g8 from "../types/__fixtures__/runResponse.g8";
import type { RunResponse } from "../types/api";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { TaskTab } from "./TaskTab";

vi.mock("../api/client", () => ({ api: new Proxy({}, { get: () => () => new Promise(() => {}) }) }));

/** The task tab as text, for a guided run with this result of the joint error. */
async function shown(tool_without_joint_error?: object): Promise<string> {
  vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);
  const run = structuredClone(g8) as unknown as RunResponse;
  Object.assign(run.object_follow!.static_guide!, { guide: true, final_tool_mm: 3.7, final_tool_deg: 0.69, tool_without_joint_error });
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
