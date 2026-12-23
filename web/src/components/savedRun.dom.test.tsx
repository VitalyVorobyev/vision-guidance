// @vitest-environment happy-dom
import { type ReactElement, act } from "react";
import { createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { beforeAll, beforeEach, expect, it, vi } from "vitest";
import e4 from "../types/__fixtures__/runResponse.e4";
import g7 from "../types/__fixtures__/runResponse.g7";
import scenarioList from "../types/__fixtures__/scenarioList";
import logOnly from "../types/__fixtures__/savedRun.logOnly";
import type { LoggedRun, RunResponse, ShownRun } from "../types/api";

const asked: string[] = [];
vi.mock("../api/client", () => ({
  api: new Proxy({}, { get: (_, name: string) => () => (asked.push(name), new Promise(() => {})) }),
}));
vi.mock("./Viewport3D", () => ({ Viewport3D: () => null }));

const { useGuidanceStore } = await import("../store/useGuidanceStore");
const { App } = await import("../App");
const { MapMakerTab } = await import("./MapMakerTab");
const { SweepPanel } = await import("./SweepPanel");
const { TaskTab } = await import("./TaskTab");
const { TimelineDock } = await import("./TimelineDock");

/** The run as it is after it was saved: without the reports. */
const saved = ({ run_id, log, events }: RunResponse): LoggedRun => ({
  run_id,
  log,
  events: events ?? [],
  no_scene: "Not here.",
});

async function textOf(run: ShownRun, view: ReactElement): Promise<string> {
  useGuidanceStore.setState({
    runData: run,
    activeScenario: run.log.scenario_id,
    activeCustomConfig: run.log.config,
    stepIndex: 0,
  });
  const page = document.body.appendChild(document.createElement("div"));
  const root = createRoot(page);
  await act(async () => root.render(<TooltipProvider>{view}</TooltipProvider>));
  const text = page.textContent ?? "";
  await act(async () => root.unmount());
  page.remove();
  return text;
}

beforeAll(() => vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true));
beforeEach(() => void (asked.length = 0));

it("shows no contour numbers for a saved run that follows no contour", async () => {
  const views = [
    <App key="app" />,
    <TaskTab key="task" />,
    <TimelineDock key="timeline" open onToggleOpen={() => {}} />,
    <SweepPanel key="sweep" />,
  ];
  const contour = /cross-track|CT RMS|True CT|Yaw|standoff/i;
  for (const view of views) {
    expect(await textOf(saved(e4 as unknown as RunResponse), view)).toMatch(contour);
    const text = await textOf(saved(g7 as unknown as RunResponse), view);
    expect(text).not.toMatch(contour);
    expect(text).toMatch(/Pos err|Position error|Error to goal/);
  }
});

it("asks for no MapMaker digest of a run that only the log is left of", async () => {
  expect(await textOf(logOnly, <MapMakerTab />)).toContain(logOnly.no_scene);
  expect(asked).not.toContain("mapmaker");
});

it("names every reason why a saved run cannot be repeated, and does not show a rounded seed", async () => {
  const reasons = ["The log does not name its cell.", "This version does not know `warp_drive`."];
  const log = { ...logOnly.log, seed: Number("9007199254740993") };
  const run = { ...logOnly, log, no_repeat: reasons };
  const text = await textOf(run, <App />);
  for (const reason of [logOnly.no_scene, ...reasons]) expect(text).toContain(reason);
  expect(text).not.toContain("up to date");
  expect(text).toContain("above 9007199254740991");
  expect(text).not.toContain("9007199254740992");
});

it("says of a saved run also what its verdict does not cover", async () => {
  const why = "The view was lost before the first image.";
  const summary = { ...logOnly.log.summary, success: true, stop_not_judged: why };
  for (const run of [logOnly, saved(g7 as unknown as RunResponse)]) {
    const text = await textOf({ ...run, log: { ...run.log, summary } }, <App />);
    expect(text).toContain("saved run");
    expect(text).toContain("Previous run passed, time of the stop not judged");
    expect(text).toContain("Gatepassed, time of the stop not judged");
    expect(text).toContain(`Passed, time of the stop not judged. ${why}`);
  }
});

it("names what was changed of the scenario next to the result of a run", async () => {
  const run = e4 as unknown as RunResponse;
  const scenario = run.log.scenario_id;
  const own = scenarioList.find((d) => d.slug === scenario)!.settings;
  const show = (changes: object) => {
    const asked = JSON.stringify({ scenario, ...changes });
    useGuidanceStore.setState({ scenarios: scenarioList, made: { runId: run.run_id, asked } });
    return textOf(run, <App />);
  };
  const changed = await show({ controller: "open_loop_baseline", delay_ms: 60 });
  expect(changed).toContain(`${scenario} (settings changed)`);
  expect(changed).toContain("This run is not the scenario as it is.");
  expect(changed).toContain("Controller mode open loop baseline (scenario: contour closed loop)");
  expect(changed).toContain(`Transport delay 60 ms (scenario: ${own.delay_ms} ms)`);
  const plain = await show({});
  expect(plain).not.toContain("(settings changed)·");
  expect(plain).not.toContain("This run is not the scenario");
});
