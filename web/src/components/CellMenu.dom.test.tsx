// @vitest-environment happy-dom
import { type ReactElement, act } from "react";
import { type Root, createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import cellList from "../types/__fixtures__/cellList";
import scenarioList from "../types/__fixtures__/scenarioList";
import type { CellList, ScenarioConfig } from "../types/api";

let list = cellList as CellList;
vi.mock("../api/client", () => ({
  api: new Proxy({}, { get: (_, name: string) => (name === "cells" ? async () => list : () => new Promise(() => {})) }),
}));

const { useCellStore } = await import("../store/useCellStore");
const { useEditorStore } = await import("../store/useEditorStore");
const { useGuidanceStore } = await import("../store/useGuidanceStore");
const { CellButton, CellNotesList, CellNotice, NotItsCell } = await import("./CellMenu");
const { MonteCarloPanel } = await import("./MonteCarloPanel");
const { SweepPanel } = await import("./SweepPanel");

(globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

const file = list.cells.find((c) => !c.built_in && c.id)!;
const broken = list.cells.filter((c) => !c.id);
let root: Root;
let page: HTMLElement;

const show = (el: ReactElement) => act(async () => root.render(<TooltipProvider>{el}</TooltipProvider>));
const button = (name: string) => [...document.querySelectorAll("button")].find((b) => b.textContent?.trim() === name)!;
const option = (name: string) =>
  [...document.querySelectorAll('[role="option"]')].find((o) => o.textContent?.includes(name)) as HTMLElement | undefined;
const click = (el: HTMLElement) => act(async () => el.click());

beforeEach(() => {
  list = cellList as CellList;
  useGuidanceStore.setState({ workspaceTab: "sweep" });
  useCellStore.setState({ list, listError: null, selected: null });
  page = document.body.appendChild(document.createElement("div"));
  root = createRoot(page);
});
afterEach(async () => {
  await act(async () => root.unmount());
  page.remove();
});

it("offers the usable cells and says everything that is wrong with the others", async () => {
  await show(<CellButton />);
  const trigger = page.querySelector("button")!;
  expect(trigger.textContent).toContain(list.cells[0]!.name);
  await click(trigger);
  expect(document.querySelectorAll('[role="option"]')).toHaveLength(1 + list.cells.length - broken.length);
  for (const cell of broken) {
    expect(option(cell.name)).toBeUndefined();
    expect(document.body.textContent).toContain(cell.name);
    for (const problem of cell.problems) expect(document.body.textContent).toContain(problem);
  }
  await click(option(file.name)!);
  expect(useCellStore.getState().selected).toEqual(file.id);
  expect(document.querySelector('[role="listbox"]')).toBeNull();
  expect(trigger.textContent).toContain(file.name);
  await click(trigger);
  await click(option("As the scenario says")!);
  expect(useCellStore.getState().selected).toBeNull();
});

it("without a choice names the cell of the scenario", async () => {
  const fixed = list.cells.filter((c) => c.built_in)[1]!;
  const { activeScenario, activeCustomConfig } = useGuidanceStore.getState();
  useGuidanceStore.setState({ scenarios: scenarioList, activeScenario: "g8_static_guide", activeCustomConfig: null });
  await show(<CellButton />);
  const trigger = page.querySelector("button")!;
  expect(trigger.textContent).toContain(fixed.name);
  await click(trigger);
  expect(option("As the scenario says")!.textContent).toContain(`now ${fixed.name}`);
  // A configuration says it itself.
  const config = { id: "g8_static_guide" } as unknown as ScenarioConfig;
  await act(async () => useGuidanceStore.setState({ activeCustomConfig: config }));
  expect(trigger.textContent).toContain(list.cells[0]!.name);
  await act(async () => useGuidanceStore.setState({ activeCustomConfig: { ...config, cell: null } }));
  expect(trigger.textContent).toContain(list.cells[0]!.name);
  // The Editor has a draft of its own.
  await act(async () => {
    useEditorStore.setState({ draft: { ...config, cell: fixed.name } });
    useGuidanceStore.setState({ workspaceTab: "editor" });
  });
  expect(trigger.textContent).toContain(fixed.name);
  useEditorStore.setState({ draft: null });
  useGuidanceStore.setState({ activeScenario, activeCustomConfig });
});

it("says before the run that the chosen cell is not the one of the scenario", async () => {
  const { activeScenario } = useGuidanceStore.getState();
  useGuidanceStore.setState({ scenarios: scenarioList, activeScenario: "g8_static_guide", runData: null });
  await show(<><CellButton /><NotItsCell isShownWithRun={false} /></>);
  expect(page.textContent).not.toContain("next run");
  await act(async () => useCellStore.setState({ selected: file.id }));
  expect(page.textContent).toContain(`The next run is made in the cell ${file.name}`);
  expect(page.textContent).toContain("made for the cell ur5e-fixed-camera");
  expect(page.querySelector('[aria-label="Not the cell of the scenario"]')).not.toBeNull();
  // One that names no cell may be made for the user's own one, but not for another built-in one.
  await act(async () => useGuidanceStore.setState({ activeScenario: "e4_eye_in_hand_contour_follow" }));
  expect(page.textContent).not.toContain("next run");
  expect(page.querySelector('[aria-label="Not the cell of the scenario"]')).toBeNull();
  await act(async () => useCellStore.setState({ selected: list.cells.filter((c) => c.built_in)[1]!.id }));
  expect(page.textContent).toContain(`made for the cell ${list.cells[0]!.name}`);
  expect(page.querySelector('[aria-label="Not the cell of the scenario"]')).not.toBeNull();
  // The Vision Lab runs no scenario.
  await act(async () => useGuidanceStore.setState({ workspaceTab: "vision" }));
  expect(page.querySelector('[aria-label="Not the cell of the scenario"]')).toBeNull();
  await act(async () => useGuidanceStore.setState({ workspaceTab: "sweep" }));
  await act(async () => useCellStore.setState({ selected: file.id }));
  await act(async () => useGuidanceStore.setState({ activeScenario: "g8_static_guide" }));
  await click(button("Use the cell of the scenario"));
  expect(useCellStore.getState().selected).toBeNull();
  expect(page.textContent).not.toContain("next run");
  useGuidanceStore.setState({ activeScenario });
});

it("says in the list what to know about a usable cell", async () => {
  const note = "the wrist camera is beside the tool";
  list = { ...list, cells: list.cells.map((c) => (c === file ? { ...c, notes: [note] } : c)) };
  await show(<CellButton />);
  await click(page.querySelector("button")!);
  expect(document.querySelector('[aria-label="Robot cells"]')).not.toBeNull();
  expect(document.body.textContent).toContain(`${file.name}: ${note}.`);
});

it("shows the list of an older server, which sends no notes about a cell", async () => {
  list = {
    ...list,
    cells: list.cells.map((c) => {
      const older = { ...c };
      delete older.notes;
      return older;
    }),
  };
  await show(<CellButton />);
  await click(page.querySelector("button")!);
  expect(document.querySelector('[aria-label="Robot cells"]')!.textContent).toContain(file.name);
});

it("says that the file of the chosen cell has changed, and takes the new version on request", async () => {
  const older = { name: file.name, content_hash: "0123456789abcdef" };
  useCellStore.setState({ selected: older });
  await show(<CellNotice />);
  expect(page.textContent).toContain(`${file.name} has changed`);
  await click(button("Use the new version"));
  expect(useCellStore.getState().selected).toEqual(file.id);
  expect(page.textContent).toBe("");
});

it("names the errors when the chosen file has some now, and leads back to the cell of the scenario", async () => {
  useCellStore.setState({ selected: { name: broken[0]!.name, content_hash: "0" } });
  await show(<CellNotice />);
  expect(page.textContent).toContain(broken[0]!.problems[0]!);
  await click(button("Use the cell of the scenario"));
  expect(useCellStore.getState().selected).toBeNull();
});

it("shows at once what matters for the result, and the other unused values on demand", async () => {
  const notes = { mismatch: ["panel elsewhere"], ignored: ["uncertainty not used"], unused: ["a", "b"] };
  await show(<CellNotesList notes={notes} />);
  const details = page.querySelector("details")!;
  expect(details.open).toBe(false);
  expect(details.querySelector("summary")!.textContent).toBe("2 entries of the cell file not used in this run");
  expect([...page.querySelectorAll("li")].filter((li) => !details.contains(li)).map((li) => li.textContent)).toEqual([
    "panel elsewhere",
    "uncertainty not used",
  ]);
});

for (const [name, Panel, run] of [
  ["a sweep", SweepPanel, "Run 0–120 ms Sweep"],
  ["a Monte Carlo study", MonteCarloPanel, "Run Monte Carlo"],
] as const) {
  it(`blocks ${name} in another cell, before the click and with the way out`, async () => {
    useCellStore.setState({ selected: file.id });
    await show(<Panel />);
    expect(button(run).disabled).toBe(true);
    expect(page.textContent).toContain("can only use the cell of the scenario");
    await click(button("Use the cell of the scenario"));
    expect(button(run).disabled).toBe(false);
    expect(page.textContent).not.toContain("can only use the cell of the scenario");
  });
}

it("a sweep keeps the name of its scenario when another one is chosen", async () => {
  const point = { param_name: "delay_ms", param_value: 0, success: true, failure_reasons: [], wall_time_ms: 1 };
  useGuidanceStore.setState({ sweepData: [point], sweepScenario: "e0_line_follow_disturbance", activeScenario: "e0_line_follow_disturbance" });
  await show(<SweepPanel />);
  expect(page.textContent).toContain("Result for e0_line_follow_disturbance");
  expect(page.textContent).not.toContain("Another scenario is chosen now");
  await act(async () => useGuidanceStore.setState({ activeScenario: "g1_pose_reach_nominal" }));
  expect(page.textContent).toContain("Result for e0_line_follow_disturbance. Another scenario is chosen now.");
  expect(page.textContent).toContain("CT RMS (mm)");
});

it("a sweep of runs to a pose shows how the pose error grows with the delay", async () => {
  const point = { param_name: "delay_ms", param_value: 0, success: true, failure_reasons: [], wall_time_ms: 1 };
  const failure_reasons = ["follow_rms_mm 1.234 > gate 1.000", "the controller stopped"];
  const sweepData = [
    { ...point, final_pose_pos_mm: 0.04, final_pose_rot_deg: 0.01 },
    { ...point, param_value: 120, success: false, failure_reasons, final_pose_pos_mm: 35.5, final_pose_rot_deg: 2.25 },
  ];
  useGuidanceStore.setState({ sweepData, sweepScenario: "e0_pbvs_converge" });
  await show(<SweepPanel />);
  const rows = [...page.querySelectorAll("tr")].map((r) => r.textContent ?? "");
  expect(rows).toContain("120" + "35.500" + "2.250" + "failed" + failure_reasons.join(""));
  expect(page.textContent).not.toContain("CT RMS");
  const charts = [...page.querySelectorAll("svg[role=img]")].map((c) => c.getAttribute("aria-label"));
  expect(charts).toEqual(["Position error to the goal at the end, by delay", "Rotation error to the goal at the end, by delay"]);
});

it("a sweep says at which delay the time of the stop was not judged", async () => {
  const point = { param_name: "delay_ms", param_value: 0, success: true, failure_reasons: [], wall_time_ms: 1 };
  const why = "Neither the time of the stop nor the path before it is judged: the frames arrive too late or out of order.";
  useGuidanceStore.setState({ sweepData: [point, { ...point, param_value: 240, stop_not_judged: why }] });
  await show(<SweepPanel />);
  const rows = [...page.querySelectorAll("tr")].map((r) => r.textContent ?? "");
  expect(rows.filter((r) => r.includes("passed"))).toHaveLength(2);
  expect(rows.filter((r) => r.includes("time of the stop not judged"))).toHaveLength(1);
});
