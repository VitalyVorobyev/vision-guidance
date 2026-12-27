import { beforeEach, describe, expect, it, vi } from "vitest";
import { ApiRequestError } from "../lib/apiError";
import cellList from "../types/__fixtures__/cellList";
import scenarioList from "../types/__fixtures__/scenarioList";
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
const { staleReason, useGuidanceStore } = await import("./useGuidanceStore");
const { useEditorStore } = await import("./useEditorStore");
const { usePoseReachStore } = await import("./usePoseReachStore");

const tick = () => new Promise((r) => setTimeout(r, 0));
const requests = (name: string) => asked.filter(([n]) => n === name).map(([, ...args]) => args);
const latest = (name: string) => requests(name).slice(-1)[0];
const select = (id: CellId | null) => useCellStore.getState().select(id);
const stale = () => staleReason(useGuidanceStore.getState(), useCellStore.getState());
const E4 = "e4_eye_in_hand_contour_follow";
let runs = 0;
const run = (scenario: string, ranIn: CellId = builtIn, seed = 401) => ({
  run_id: `run-${runs++}`,
  capture_stride_steps: 1,
  description: { tags: [], pipeline: [], fidelity_note: "" },
  cell_notes: { mismatch: [], ignored: [], unused: [] },
  log: { scenario_id: scenario, seed, steps: [], summary: {}, cell: ranIn },
});
/** Run the scenario on screen; the server answers with `answer`. */
const runNow = async (answer: unknown) => {
  answers.run = async () => answer;
  await useGuidanceStore.getState().runSimulation();
};

beforeEach(async () => {
  answers = { cells: async () => list };
  useGuidanceStore.setState({ workspaceTab: "studio", runData: null, made: null, running: false, activeCustomConfig: null });
  useGuidanceStore.setState({ scenarios: scenarioList, activeScenario: E4, changes: {} });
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

/** A request that a newer one can end. */
const signal = expect.any(AbortSignal);

describe("choosing a cell", () => {
  it("names a built-in cell too, because a scenario can be made for another one", () => {
    select({ ...builtIn });
    expect(useCellStore.getState().selected).toEqual(builtIn);
    expect(requests("run")).toEqual([[expect.objectContaining({ cell: builtIn }), signal]]);
  });

  it("without a choice, a run belongs to the cell of its scenario", async () => {
    const made = list.cells.filter((c) => c.built_in)[1]!;
    const activeScenario = "g8_static_guide";
    expect(scenarioList.find((d) => d.slug === activeScenario)!.cell).toBe(made.name);
    useGuidanceStore.setState({ activeScenario });
    await runNow(run(activeScenario, made.id!, scenarioList.find((d) => d.slug === activeScenario)!.settings.seed!));
    expect(latest("run")![0]).not.toHaveProperty("cell");
    expect(stale()).toBeNull();
    await runNow(run(activeScenario, builtIn, scenarioList.find((d) => d.slug === activeScenario)!.settings.seed!));
    expect(stale()).toBe("cell");
  });

  it("runs the scenario again in the Studio, with the cell in the request", () => {
    select(cell);
    expect(requests("run")).toEqual([[expect.objectContaining({ cell }), signal]]);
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
    expect(requests("runConfig")).toEqual([[config, cell, signal]]);
    void useGuidanceStore.getState().runLive();
    expect(requests("live")).toEqual([[{ config, cell }]]);
  });

  it("only marks the run as out of date while another tab is open", async () => {
    await runNow(run(E4));
    useGuidanceStore.setState({ workspaceTab: "sweep" });
    select(cell);
    expect(requests("run")).toHaveLength(1);
    expect(stale()).toBe("cell");
  });

  it("compares the cell that the run names with the chosen one, name and content", async () => {
    useGuidanceStore.setState({ workspaceTab: "sweep" });
    const shown = async (ranIn: CellId | undefined, chosen: CellId | null) => {
      await runNow(run(E4, ranIn));
      if (!ranIn) delete useGuidanceStore.getState().runData!.log.cell;
      select(chosen);
      return stale();
    };
    expect(await shown(cell, cell)).toBe(null);
    expect(await shown(builtIn, null)).toBe(null);
    expect(await shown(undefined, null)).toBe(null);
    expect(await shown(cell, null)).toBe("cell");
    expect(await shown(builtIn, cell)).toBe("cell");
    expect(await shown(undefined, cell)).toBe("cell");
    expect(await shown({ ...cell, content_hash: "0" }, cell)).toBe("cell");
    useGuidanceStore.setState({ runData: null });
    expect(stale()).toBeNull();
  });

  it("does not take a run from the Vision Lab for one with the settings on screen", async () => {
    for (const seed of [7204, 401]) {
      await useGuidanceStore.getState().runExternal(async () => run("e6_prior_guided_acquisition_moved", builtIn, seed) as never);
      expect(useGuidanceStore.getState().activeScenario).toBe("e6_prior_guided_acquisition_moved");
      expect(stale()).toBe("settings");
    }
  });

  it("keeps the older run apart from a scenario that the server refuses to run", async () => {
    await runNow(run(E4));
    expect(stale()).toBeNull();
    answers.run = () => Promise.reject(new ApiRequestError(429, ["too many simulations"]));
    useGuidanceStore.getState().selectScenario("e1_external_line_open_loop");
    await tick();
    expect(useGuidanceStore.getState()).toMatchObject({ running: false, error: { messages: ["too many simulations"] } });
    expect(stale()).toBe("scenario");
  });

  it("compares every setting that the page asks for, and the seed of the log", async () => {
    const { changeSettings } = useGuidanceStore.getState();
    await runNow(run(E4));
    changeSettings({ disturbance_mm: 9 });
    expect(stale()).toBe("settings");
    changeSettings({ disturbance_mm: 4.5 });
    expect(stale()).toBeNull();
    changeSettings({ seed: 7 });
    expect(stale()).toBe("settings");
    await runNow(run(E4));
    expect(stale(), "the server used another seed").toBe("settings");
    // An answer that a future path shows without saying what was asked.
    await runNow(run(E4, builtIn, 7));
    expect(stale()).toBeNull();
    useGuidanceStore.setState({ runData: run(E4, builtIn, 7) as never });
    expect(stale()).toBe("settings");
  });

  it("knows the run of a configuration from the Editor", async () => {
    const config = { id: E4, seed: 5 } as unknown as ScenarioConfig;
    answers.runConfig = async () => run(E4, builtIn, 5);
    await useGuidanceStore.getState().runCustomConfig(config);
    expect(stale()).toBeNull();
    useGuidanceStore.setState({ activeCustomConfig: { ...config } });
    expect(stale()).toBe("settings");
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
    for (const [change, reason] of [
      [() => {}, null],
      [() => select(cell), "cell"],
      [() => useGuidanceStore.getState().changeSettings({ disturbance_mm: 9 }), "settings"],
    ] as const) {
      select(null);
      useGuidanceStore.setState({ workspaceTab: "editor", runData: null });
      let answer = (_: unknown) => {};
      answers.live = () => new Promise((resolve) => (answer = resolve));
      void useGuidanceStore.getState().runLive();
      change();
      answer({ live_id: "1", events_url: "/x" });
      await tick();
      heard.start!({ data: JSON.stringify({ response: run(E4) }) });
      expect(useGuidanceStore.getState().runData).not.toBeNull();
      expect(stale()).toBe(reason);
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
    arrive(run(E4));
    await tick();
    expect(useGuidanceStore.getState()).toMatchObject({ running: false });
    expect(stale()).toBe("cell");
  });

  it("drops comparisons of the previous cell, also one that arrives later", async () => {
    const arrive: ((v: unknown) => void)[] = [];
    answers.comparePreset = answers.poseCompare = () => new Promise((resolve) => arrive.push(resolve));
    void useGuidanceStore.getState().runCompare("e0_pbvs_vs_ibvs");
    void usePoseReachStore.getState().runCmp();
    select(cell);
    for (const kind of ["comparePreset", "poseCompare"]) expect(latest(kind)!.slice(-1)[0]).toMatchObject({ aborted: true });
    for (const a of arrive) a({ older: true });
    await tick();
    expect(useGuidanceStore.getState()).toMatchObject({ compareData: null, loadingCompare: false });
    expect(usePoseReachStore.getState()).toMatchObject({ cmpData: null, cmpLoading: false });
    void useGuidanceStore.getState().runCompare();
    void usePoseReachStore.getState().runCmp();
    expect(latest("comparePreset")).toEqual(["e0_pbvs_vs_ibvs", cell, signal]);
    expect(latest("poseCompare")).toEqual([expect.objectContaining({ cell }), signal]);
  });
});

describe("the Editor in another cell", () => {
  const preset = (origin: number) => ({ id: "e5_tilted_plane_laser", origin, task: { kind: "seam" } }) as unknown as ScenarioConfig;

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
      check: { state: "invalid", messages: ["the cell has changed"], problems: [{ path: "", text: "the cell has changed" }] },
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
