import { expect, it, vi } from "vitest";
import type { CellId, CellList, LoggedRun, RunResponse, ShownRun } from "../types/api";

const builtIn: CellId = { name: "ur5e-bench", content_hash: "1" };
const other: CellId = { name: "long-arm", content_hash: "2" };
const fixed: CellId = { name: "fixed-camera", content_hash: "4" };
const list = {
  cells: [
    { name: builtIn.name, built_in: true, state: "ready", id: builtIn },
    { name: fixed.name, built_in: true, state: "ready", id: fixed },
    { name: other.name, built_in: false, state: "ready", id: other },
  ],
  notes: [],
} as unknown as CellList;

let saved: ShownRun | null = null;
const ran: unknown[] = [];

vi.mock("../api/client", () => ({
  api: {
    scenarios: async () => [],
    allScenarios: async () => [{ slug: config.id, title: "Not offered", settings: {} }],
    cells: async () => list,
    savedRun: async () => saved,
    run: async (req: unknown) => {
      ran.push(req);
      return logged({ cell: { id: builtIn } } as Partial<RunResponse>);
    },
    runConfig: async (config: unknown, cell: CellId | null) => {
      ran.push({ config, cell });
      return logged({ cell: { id: cell ?? builtIn } } as Partial<RunResponse>);
    },
    comparePreset: () => new Promise(() => {}),
    frame: vi.fn(() => new Promise(() => {})),
    stereoFrame: () => new Promise(() => {}),
  },
}));

const config = { id: "e4_eye_in_hand_contour_follow", seed: 77 };
function logged(more: Partial<RunResponse> | Pick<LoggedRun, "no_scene">, cell?: CellId): ShownRun {
  return {
    run_id: "replay-0",
    description: { tags: [], pipeline: [], fidelity_note: "" },
    log: { scenario_id: config.id, seed: 77, steps: [], config, ...(cell ? { cell } : {}) },
    ...more,
  } as unknown as ShownRun;
}

/** The page as it opens on a server that was started with `run`. */
async function open(run: ShownRun | null, scenario?: string) {
  vi.resetModules();
  saved = run;
  ran.length = 0;
  const { api } = await import("../api/client");
  vi.mocked(api.frame).mockClear();
  const store = await import("./useGuidanceStore");
  const cells = await import("./useCellStore");
  await store.useGuidanceStore.getState().init(scenario ? { scenario } : undefined);
  const page = () => store.useGuidanceStore.getState();
  const stale = () => store.staleReason(page(), cells.useCellStore.getState());
  return { page, stale, chosen: () => cells.useCellStore.getState().selected, api };
}

it("opens with the saved run in its cell, and repeats it", async () => {
  // The file of the cell has another name now.
  const run = logged({ cell: { id: other } } as Partial<RunResponse>, { ...other, name: "old name" });
  const { page, stale, chosen } = await open(run);
  expect(page().runData).toBe(run);
  expect(page().running).toBe(false);
  expect(chosen()).toEqual(other);
  expect(stale()).toBeNull();
  expect(ran).toEqual([]);

  await page().runSimulation();
  expect(ran).toEqual([{ config, cell: other }]);
});

it("repeats an older log in the cell that the server reads out of it, without choosing one", async () => {
  const read = { ...config, cell: fixed.name };
  const run = logged({ cell: { id: fixed }, config: read } as unknown as Partial<RunResponse>, builtIn);
  const { page, stale, chosen } = await open(run);
  expect(chosen()).toBeNull();
  expect(stale()).toBeNull();
  await page().runSimulation();
  expect(ran).toEqual([{ config, cell: null }]);
});

it("never calls a run up to date that the server cannot draw or repeat, and asks for no images", async () => {
  const run = logged({ no_scene: "The run was made in the cell `gone`." }, { name: "gone", content_hash: "3" });
  const { page, stale, chosen, api } = await open(run);
  expect(page().runData).toBe(run);
  expect(chosen()).toBeNull();
  expect(stale()).toBe("saved");
  page().setPlaying(true);
  page().swapCameras();
  expect(api.frame).not.toHaveBeenCalled();

  // Its cell is the chosen one, but its configuration cannot be run.
  expect((await open(logged({ no_scene: "duration_s" }, builtIn))).stale()).toBe("saved");
  // It is drawn, but the server knows that a new run differs.
  const drawn = logged({ cell: { id: builtIn }, no_repeat: ["No cell is named."] } as Partial<RunResponse>);
  const opened = await open(drawn);
  expect(opened.stale()).toBe("saved");
  await opened.page().runSimulation();
  expect(opened.stale()).toBeNull();
});

it("runs the default scenario without a saved run, and a scenario named in the address before it", async () => {
  await open(null);
  expect(ran).toMatchObject([{ scenario: "e4_eye_in_hand_contour_follow" }]);
  await open(logged({ no_scene: "x" }), "e0_pbvs_converge");
  expect(ran).toHaveLength(1);
});

it("repeats a run of the Vision Lab with the configuration of its log, in its cell", async () => {
  const { page, stale, chosen } = await open(null);
  const { useCellStore } = await import("./useCellStore");
  page().setWorkspaceTab("vision");
  useCellStore.getState().select(other);
  ran.length = 0;

  const run = logged({ cell: { id: builtIn } } as Partial<RunResponse>, builtIn);
  await page().runExternal(async () => run as RunResponse);
  expect(page()).toMatchObject({ runData: run, workspaceTab: "studio", running: false });
  expect(chosen()).toBeNull();
  expect(stale()).toBeNull();
  expect(ran).toEqual([]);

  await page().runSimulation();
  expect(ran).toEqual([{ config, cell: null }]);
});

it("finds a scenario that the list does not offer, for a saved run and for an address", async () => {
  const run = logged({ cell: { id: builtIn } } as Partial<RunResponse>);
  expect((await open(run)).page().scenarios.map((s) => s.title)).toEqual(["Not offered"]);
  const { page } = await open(null, config.id);
  expect(page().activeScenario).toBe(config.id);
  expect(page().scenarios).toHaveLength(1);
  expect((await open(null, "no_such_scenario")).page().scenarios).toEqual([]);
});
