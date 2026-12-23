// @vitest-environment happy-dom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { expect, it, vi } from "vitest";
import logOnly from "../types/__fixtures__/savedRun.logOnly";
import type { RobotInfo } from "../types/api";
import { useCellStore } from "../store/useCellStore";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { TaskTab } from "./TaskTab";
import { Viewport3D } from "./Viewport3D";

vi.mock("../api/client", () => ({ api: new Proxy({}, { get: () => () => new Promise(() => {}) }) }));

it("says why a saved run is not drawn, and shows what its log holds", async () => {
  vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);
  useCellStore.setState({ robots: { "": { name: "Built-in arm" } as RobotInfo } });
  useGuidanceStore.setState({ runData: logOnly, stepIndex: 0 });
  const page = document.body.appendChild(document.createElement("div"));
  const root = createRoot(page);
  await act(async () =>
    root.render(
      <TooltipProvider>
        <Viewport3D />
        <TaskTab />
      </TooltipProvider>,
    ),
  );
  expect(page.querySelector("[role=status]")?.textContent).toContain(logOnly.no_scene);
  expect(page.textContent).toContain("Cross-track RMS");
  expect(page.querySelector("[aria-label='Guidance pipeline']")).toBeTruthy();
  expect(page.textContent).not.toContain("Built-in arm");
  await act(async () => root.unmount());
});
