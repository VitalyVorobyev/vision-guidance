// @vitest-environment happy-dom
import { type ReactElement, act } from "react";
import { createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { beforeAll, beforeEach, expect, it, vi } from "vitest";
import e4 from "../types/__fixtures__/runResponse.e4";
import g7 from "../types/__fixtures__/runResponse.g7";
import scenarioList from "../types/__fixtures__/scenarioList";
import logOnly from "../types/__fixtures__/savedRun.logOnly";
import type { CellId, CellList, LoggedRun, RunResponse, ScenarioDescriptor, ShownRun } from "../types/api";

const asked: string[] = [];
vi.mock("../api/client", () => ({
  api: new Proxy({}, { get: (_, name: string) => () => (asked.push(name), new Promise(() => {})) }),
}));
vi.mock("./Viewport3D", () => ({ Viewport3D: () => null }));

const { useGuidanceStore } = await import("../store/useGuidanceStore");
const { useCellStore } = await import("../store/useCellStore");
const { useViewStore } = await import("../store/useViewStore");
const { App } = await import("../App");
const { PresentView } = await import("./PresentView");
const { ScenarioBrowser } = await import("./ScenarioBrowser");
const { SweepPanel } = await import("./SweepPanel");
const { TaskTab } = await import("./TaskTab");
const { TimelineDock } = await import("./TimelineDock");

/** The run as it is after it was saved: without the reports. */
const saved = ({ run_id, log, events }: RunResponse): LoggedRun => ({
  run_id,
  log,
  events: events ?? [],
  changes: [],
  changes_total: 0,
  no_scene: "Not here.",
});

/** Markup of the view that `textOf` rendered last. */
let lastMarkup = "";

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
  // With the dialogs, which are not in the page itself.
  const text = document.body.textContent ?? "";
  lastMarkup = page.innerHTML;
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

it("names what was left out of the configuration of an older log", async () => {
  const left_out = ["surface_3d is left out: this configuration is older."];
  expect(await textOf({ ...(e4 as unknown as RunResponse), left_out }, <App />)).toContain(left_out[0]);
});

it("says as information that another version made a saved run, and not that it is out of date", async () => {
  const program_note = "This is a saved run of version 0.1.0 (0123456789ab).";
  const { log } = e4 as unknown as RunResponse;
  const run = { ...(e4 as unknown as RunResponse), program_note };
  const { useCellStore } = await import("../store/useCellStore");
  useCellStore.setState({ selected: log.cell ?? null });
  const { staleReason } = await import("../store/useGuidanceStore");
  const status = async (shown: RunResponse) => {
    useGuidanceStore.setState({
      runData: shown,
      activeScenario: log.scenario_id,
      activeCustomConfig: log.config,
      made: { runId: shown.run_id, asked: log.config },
    });
    expect(staleReason(useGuidanceStore.getState(), useCellStore.getState())).toBeNull();
    return textOf(shown, <App />);
  };
  const text = await status(run);
  expect(text).toContain(program_note);
  expect(text).toContain("Runsaved run");
  expect(text).not.toContain("up to date");
  expect(lastMarkup).not.toContain("Showing saved run");
  expect(await status(e4 as unknown as RunResponse)).toContain("Runup to date");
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

it("names what differs from the scenario, and why a scenario fails as it is, next to the result", async () => {
  const run = e4 as unknown as RunResponse;
  const known_failure = {
    as_is: "This scenario fails today.",
    changed: "Without your changes it fails.",
    scenario: "The scenario as it is fails.",
  };
  const scenarios = [{ ...scenarioList[0]!, slug: run.log.scenario_id, known_failure }];
  useGuidanceStore.setState({ scenarios });
  const show = (success: boolean, changes: string[]) =>
    textOf({ ...run, changes, log: { ...run.log, summary: { ...run.log.summary, success } } }, <App />);
  const changed = await show(false, ["Seed: 7 (scenario: 401)"]);
  expect(changed).toContain(`${run.log.scenario_id} (changed)`);
  expect(changed).toContain("This run is not the scenario as it is. Changed:Seed: 7 (scenario: 401)");
  expect(changed).toContain(known_failure.changed);
  expect(changed).not.toContain(known_failure.as_is);
  expect(await show(false, [])).toContain(known_failure.as_is);
  const plain = await show(true, []);
  expect(plain).not.toContain("(changed)");
  expect(plain).not.toContain("This run is not the scenario");
  expect(plain).not.toContain(known_failure.as_is);

  // A saved run, drawn or only its log, may be of an older version or of values nobody knows.
  useGuidanceStore.setState({ savedRunId: run.run_id });
  const summary = { ...run.log.summary, success: false };
  for (const shown of [{ ...run, changes: [] }, saved(run)]) {
    const text = await textOf({ ...shown, log: { ...run.log, summary } }, <App />);
    expect(text).toContain(known_failure.scenario);
    expect(text).not.toContain(known_failure.as_is);
  }
  expect(await show(false, ["Seed: 7 (scenario: 401)"])).toContain(known_failure.changed);
  useGuidanceStore.setState({ savedRunId: null });

  // So may a run in another cell.
  const cells = [{ name: "ur5e-bench", built_in: true, state: "ready", id: { name: "ur5e-bench", content_hash: "1" } }];
  useCellStore.setState({ list: { cells, notes: [] } as unknown as CellList });
  expect(await show(false, [])).toContain(known_failure.scenario);

  // The list of scenarios names the cell of which it is known.
  useViewStore.setState({ browserOpen: true });
  const listed = async (selected: CellId | null) => {
    useCellStore.setState({ selected });
    return textOf(run, <ScenarioBrowser />);
  };
  expect(await listed(null)).toContain(known_failure.as_is);
  const elsewhere = await listed({ name: "long-arm", content_hash: "2" });
  expect(elsewhere).toContain(`Cell ur5e-bench: ${known_failure.scenario}`);
  expect(elsewhere).not.toContain(known_failure.as_is);
  useViewStore.setState({ browserOpen: false });
  useCellStore.setState({ list: null, selected: null });
});

it("puts neither mark on a limit that was not judged", async () => {
  const gate = { ...logOnly.log.config.gate, max_cross_track_before_event_mm: 1, max_yaw_before_event_deg: 3.5 };
  const config = { ...logOnly.log.config, gate };
  const marks = async (stop_not_judged: string | undefined) => {
    const summary = { ...logOnly.log.summary, success: true, stop_not_judged };
    const run = { ...logOnly, log: { ...logOnly.log, config, summary } } as unknown as ShownRun;
    expect(await textOf(run, <TaskTab />)).toContain("Cross-track before the loss");
    return ["fail", "not judged"].map((m) => lastMarkup.split(`aria-label="${m}"`).length - 1);
  };
  const [failed, open] = await marks(undefined);
  expect(await marks("The frames arrive too late.")).toEqual([failed! - 2, open! + 2]);
});

it("calls a run by the name that the user gave, with where it comes from beside it", async () => {
  useGuidanceStore.setState({ scenarios: scenarioList as unknown as ScenarioDescriptor[] });
  const { log } = saved(e4 as unknown as RunResponse);
  const slug = log.scenario_id;
  const title = useGuidanceStore.getState().scenarios.find((s) => s.slug === slug)!.title;
  const name = "Slow start, 2nd try";
  const changes = ["Seed: 5 (scenario: 401)", "Duration: 2 (scenario: 4)"];
  const named = { ...saved(e4 as unknown as RunResponse), changes, changes_total: 2, log: { ...log, config: { ...log.config, custom_title: name } } };
  const from = `from ${slug}, 2 changed`;

  const app = await textOf(named, <App />);
  expect(app).toContain(`Scenario${name}(own)${from}`);
  expect(await textOf(named, <TaskTab />)).toContain(from);
  expect(lastMarkup).toMatch(new RegExp(`<h2[^>]*>${name}</h2>`));
  for (const view of [<PresentView key="long" />, <PresentView key="short" short />]) {
    const text = await textOf(named, view);
    expect(text).toContain(name + from);
    expect(text).not.toContain(title);
  }

  // Without a name of its own it is called as before.
  const unnamed = { ...named, log };
  expect(await textOf(unnamed, <App />)).toContain(`Scenario${slug} (changed)`);
  expect(await textOf(unnamed, <TaskTab />)).not.toContain(`from ${slug}`);
  expect(lastMarkup).toMatch(new RegExp(`<h2[^>]*>${title}</h2>`));
  expect(await textOf(unnamed, <PresentView />)).toContain(title);
});
