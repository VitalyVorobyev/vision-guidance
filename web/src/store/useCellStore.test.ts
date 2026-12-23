import { beforeEach, describe, expect, it, vi } from "vitest";
import { ApiRequestError } from "../lib/apiError";
import cellList from "../types/__fixtures__/cellList";
import type { CellId, CellList, RobotInfo, ScenarioConfig } from "../types/api";

const list = cellList as CellList;
const cell = list.cells.find((c) => !c.built_in && c.id)!.id!;
const builtIn = list.cells.find((c) => c.built_in)!.id!;

/** Every request, as its name and arguments; `answers` decides what comes back. */
const asked: [string, ...unknown[]][] = [];
let answers: Record<string, (...args: unknown[]) => Promise<unknown>> = {};
const never = () => new Promise(() => {});
vi.mock("../api/client", () => ({
  api: new Proxy(
    {},
    {
      get: (_, name: string) => (...args: unknown[]) => {
        asked.push([name, ...args]);
        return (answers[name] ?? never)(...args);
      },
    },
  ),
}));

const { useCellStore } = await import("./useCellStore");
const { runOutOfDate, useGuidanceStore } = await import("./useGuidanceStore");
const { useEditorStore } = await import("./useEditorStore");
const { usePoseReachStore } = await import("./usePoseReachStore");

const tick = () => new Promise((r) => setTimeout(r, 0));
const requests = (name: string) => asked.filter(([n]) => n === name).map(([, ...args]) => args);
const latest = (name: string) => requests(name).slice(-1)[0];
const select = (id: CellId | null) => useCellStore.getState().select(id);
const outOfDate = () => runOutOfDate(useGuidanceStore.getState(), useCellStore.getState());
const run = (scenario: string, ranIn: CellId = builtIn) => ({
  run_id: scenario,
  capture_stride_steps: 1,
  cell_notes: { mismatch: [], ignored: [], unused: [] },
  log: { scenario_id: scenario, steps: [], cell: ranIn },
});

beforeEach(async () => {
  answers = { cells: async () => list };
  useGuidanceStore.setState({ workspaceTab: "studio", runData: null, running: false, activeCustomConfig: null });
  useEditorStore.setState({ draft: null, entry: null, rawJson: "", loadError: null, loadingConfig: false });
  useCellStore.setState({ list, listError: null, selected: null });
  await tick();
  asked.length = 0;
});

describe("the list", () => {
  it("keeps the last one when a new one does not arrive, and says why", async () => {
    answers.cells = () => Promise.reject(new ApiRequestError(null, ["no server"]));
    await useCellStore.getState().loadList();
    expect(useCellStore.getState()).toMatchObject({ list, listError: ["no server"], loadingList: false });
    answers.cells = async () => ({ cells: [], notes: [] });
    await useCellStore.getState().loadList();
    expect(useCellStore.getState()).toMatchObject({ list: { cells: [] }, listError: null });
  });
});

describe("choosing a cell", () => {
  it("names the built-in cell by absence", () => {
    select(cell);
    expect(useCellStore.getState().selected).toEqual(cell);
    select({ ...builtIn });
    expect(useCellStore.getState().selected).toBeNull();
  });

  it("runs the scenario again in the Studio, with the cell in the request", () => {
    select(cell);
    expect(requests("run")).toEqual([[expect.objectContaining({ cell })]]);
    // The same cell again is no change.
    select({ ...cell });
    expect(requests("run")).toHaveLength(1);
    select(null);
    expect(requests("run")[1]![0]).not.toHaveProperty("cell");
  });

  it("runs the Editor's configuration in the new cell when that is on screen", () => {
    const config = { id: "x" } as unknown as ScenarioConfig;
    useGuidanceStore.setState({ activeCustomConfig: config });
    select(cell);
    expect(requests("runConfig")).toEqual([[config, cell]]);
    void useGuidanceStore.getState().runLive();
    expect(requests("live")).toEqual([[{ config, cell }]]);
  });

  it("only marks the run as out of date while another tab is open", () => {
    useGuidanceStore.setState({ workspaceTab: "sweep", runData: run("e4") as never, paramsDirty: false });
    select(cell);
    expect(requests("run")).toEqual([]);
    expect(outOfDate()).toBe(true);
  });

  it("compares the cell that the run names with the chosen one, name and content", () => {
    const shown = (ranIn: CellId | undefined, chosen: CellId | null) => {
      useGuidanceStore.setState({ workspaceTab: "sweep", runData: run("e4", ranIn) as never, paramsDirty: false });
      if (!ranIn) delete useGuidanceStore.getState().runData!.log.cell;
      select(chosen);
      return outOfDate();
    };
    expect(shown(cell, cell)).toBe(false);
    expect(shown(builtIn, null)).toBe(false);
    expect(shown(undefined, null)).toBe(false);
    expect(shown(cell, null)).toBe(true);
    expect(shown(builtIn, cell)).toBe(true);
    expect(shown(undefined, cell)).toBe(true);
    expect(shown({ ...cell, content_hash: "0" }, cell)).toBe(true);
    useGuidanceStore.setState({ runData: null });
    expect(outOfDate()).toBe(false);
  });

  it("knows a run from the Vision Lab as one of the built-in cell", () => {
    useGuidanceStore.setState({ workspaceTab: "vision" });
    select(cell);
    useGuidanceStore.getState().loadExternalRun(run("e2") as never);
    expect(outOfDate()).toBe(true);
    select(null);
    expect(outOfDate()).toBe(false);
  });

  it("does not take a live run that starts late for one with the present settings", async () => {
    const heard: Record<string, (e: unknown) => void> = {};
    vi.stubGlobal("cancelAnimationFrame", () => {});
    vi.stubGlobal(
      "EventSource",
      class {
        close() {}
        addEventListener(name: string, on: (e: unknown) => void) {
          heard[name] = on;
        }
      },
    );
    for (const change of [
      () => select(cell),
      () => useGuidanceStore.getState().setParams({ seed: 7 }),
    ]) {
      select(null);
      useGuidanceStore.setState({ workspaceTab: "editor", runData: null, paramsDirty: false });
      let answer = (_: unknown) => {};
      answers.live = () => new Promise((resolve) => (answer = resolve));
      void useGuidanceStore.getState().runLive();
      change();
      answer({ live_id: "1", events_url: "/x" });
      await tick();
      heard.start!({ data: JSON.stringify({ response: run("e4") }) });
      expect(useGuidanceStore.getState().runData).not.toBeNull();
      expect(outOfDate()).toBe(true);
    }
    useGuidanceStore.getState().stopLive();
    vi.unstubAllGlobals();
  });

  it("does not take a run of the previous cell for one of the new cell", async () => {
    let arrive = (_: unknown) => {};
    answers.run = () => new Promise((resolve) => (arrive = resolve));
    void useGuidanceStore.getState().runSimulation();
    useGuidanceStore.setState({ workspaceTab: "editor" });
    select(cell);
    arrive(run("e4"));
    await tick();
    expect(useGuidanceStore.getState()).toMatchObject({ running: false });
    expect(outOfDate()).toBe(true);
  });

  it("drops comparisons of the previous cell, also one that arrives later", async () => {
    const arrive: ((v: unknown) => void)[] = [];
    answers.comparePreset = answers.poseCompare = () => new Promise((resolve) => arrive.push(resolve));
    void useGuidanceStore.getState().runCompare("e0_pbvs_vs_ibvs");
    void usePoseReachStore.getState().runCmp();
    select(cell);
    for (const a of arrive) a({ older: true });
    await tick();
    expect(useGuidanceStore.getState()).toMatchObject({ compareData: null, loadingCompare: false });
    expect(usePoseReachStore.getState()).toMatchObject({ cmpData: null, cmpLoading: false });
    void useGuidanceStore.getState().runCompare();
    void usePoseReachStore.getState().runCmp();
    expect(latest("comparePreset")).toEqual(["e0_pbvs_vs_ibvs", cell]);
    expect(latest("poseCompare")).toEqual([expect.objectContaining({ cell })]);
  });
});

describe("the Editor in another cell", () => {
  const preset = (origin: number) => ({ id: "e5_tilted_plane_laser", origin }) as unknown as ScenarioConfig;

  it("loads a preset without edits again, because its geometry belongs to the cell", async () => {
    answers.scenarioConfig = async (_slug, id) => preset(id ? 2 : 1);
    await useEditorStore.getState().loadPreset("e5_tilted_plane_laser");
    select(cell);
    await tick();
    expect(requests("scenarioConfig")).toEqual([["e5_tilted_plane_laser", null], ["e5_tilted_plane_laser", cell]]);
    expect(useEditorStore.getState().draft).toEqual(preset(2));
    expect(latest("previewScene")).toEqual([preset(2), cell]);
  });

  it("keeps what the user changed and has it judged again", async () => {
    answers.scenarioConfig = async () => preset(1);
    await useEditorStore.getState().loadPreset("e5_tilted_plane_laser");
    useEditorStore.getState().updateDraft((d) => ({ ...d, seed: 7 }));
    const draft = useEditorStore.getState().draft;
    select(cell);
    await tick();
    expect(requests("scenarioConfig")).toHaveLength(1);
    expect(useEditorStore.getState().draft).toBe(draft);
    expect(latest("previewScene")).toEqual([draft, cell]);
  });

  it("judges the older draft when the preset does not arrive for the new cell", async () => {
    answers.scenarioConfig = async (_slug, id) => {
      if (id) throw new ApiRequestError(422, ["the cell has changed"]);
      return preset(1);
    };
    answers.previewScene = async (_config, id) => {
      if (id) throw new ApiRequestError(422, ["the cell has changed"]);
      return {};
    };
    await useEditorStore.getState().loadPreset("e5_tilted_plane_laser");
    await tick();
    expect(useEditorStore.getState().check.state).toBe("valid");
    select(cell);
    await tick();
    expect(useEditorStore.getState()).toMatchObject({
      loadError: { messages: ["the cell has changed"] },
      check: { state: "invalid", messages: ["the cell has changed"] },
    });
    // The server says why; the list shows what the file is now.
    expect(requests("cells").length).toBeGreaterThan(0);
  });

  it("does nothing before the Editor was opened", async () => {
    select(cell);
    await tick();
    expect(requests("scenarioConfig")).toEqual([]);
    expect(requests("previewScene")).toEqual([]);
  });
});

describe("robots", () => {
  it("are asked for once per cell, and again after a failure", async () => {
    const { loadRobot } = useCellStore.getState();
    const key = `${cell.name}/${cell.content_hash}`;
    answers.robot = () => Promise.reject(new ApiRequestError(null, ["no server"]));
    await loadRobot(cell);
    expect(useCellStore.getState().robots[key]).toBeNull();
    answers.robot = async () => ({ name: "Long arm" }) as RobotInfo;
    await loadRobot(cell);
    await loadRobot({ ...cell });
    expect(useCellStore.getState().robots[key]).toEqual({ name: "Long arm" });
    expect(requests("robot")).toEqual([[cell], [cell]]);
  });
});
