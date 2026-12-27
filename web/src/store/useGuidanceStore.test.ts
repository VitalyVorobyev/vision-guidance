import { beforeEach, describe, expect, it, vi } from "vitest";
import { ApiRequestError } from "../lib/apiError";
import scenarioList from "../types/__fixtures__/scenarioList";
import type { Changes } from "../lib/settings";
import type { CompareResponse, RunRequest, RunResponse, ScenarioConfig } from "../types/api";

/** Run requests the test answers by hand, in any order. */
const pending: { req: RunRequest; signal: AbortSignal; resolve: (r: RunResponse) => void }[] = [];

/** Requests for a live run. */
const lives: RunRequest[] = [];

/** Comparison requests, answered by hand too. */
const compares: { preset: string; resolve: (r: CompareResponse) => void; reject: (e: unknown) => void }[] = [];

vi.mock("../api/client", () => ({
  api: {
    run: (req: RunRequest, signal: AbortSignal) =>
      new Promise<RunResponse>((resolve) => pending.push({ req, signal, resolve })),
    runConfig: () => Promise.reject(new ApiRequestError(400, ["a", "b"])),
    live: async (req: RunRequest) => {
      lives.push(req);
      return { live_id: "1", events_url: "/x" };
    },
    cancelLive: async () => {},
    sweep: () => Promise.reject(new ApiRequestError(429, ["busy"])),
    scenarios: async () => [],
    cells: () => new Promise(() => {}),
    poseCompare: async () => Promise.reject(new Error("not run")),
    poseMonteCarlo: async () => Promise.reject(new Error("not run")),
    comparePreset: (preset: string) =>
      new Promise((resolve, reject) => compares.push({ preset, resolve, reject })),
    // Frames are not under test: never answer.
    frame: () => new Promise(() => {}),
    stereoFrame: () => new Promise(() => {}),
  },
}));

const { api } = await import("../api/client");
const { nextFamily, useGuidanceStore } = await import("./useGuidanceStore");
const { usePoseReachStore } = await import("./usePoseReachStore");

function fakeRun(scenario: string): RunResponse {
  return {
    run_id: `run-${scenario}`,
    capture_stride_steps: 1,
    description: { tags: [], pipeline: [], fidelity_note: "" },
    log: { scenario_id: scenario, steps: [] },
  } as unknown as RunResponse;
}

/** Answer the pending request for `scenario` and let the store's continuation run. */
async function answer(scenario: string) {
  const i = pending.findIndex((p) => p.req.scenario === scenario);
  pending.splice(i, 1)[0]!.resolve(fakeRun(scenario));
  await new Promise((r) => setTimeout(r, 0));
}

describe("run requests are latest-wins", () => {
  beforeEach(() => {
    pending.length = 0;
    useGuidanceStore.setState({ runData: null, running: false });
  });

  it("drops the default run's response when it lands after a newer pick", async () => {
    const { selectScenario } = useGuidanceStore.getState();
    selectScenario("e4_eye_in_hand_contour_follow");
    selectScenario("e1_external_line_open_loop");
    await answer("e1_external_line_open_loop");
    await answer("e4_eye_in_hand_contour_follow");
    const s = useGuidanceStore.getState();
    expect(s.activeScenario).toBe("e1_external_line_open_loop");
    expect(s.runData?.log.scenario_id).toBe("e1_external_line_open_loop");
    expect(s.running).toBe(false);
  });

  it("runs every scenario of the server as it is: the request has only its name", () => {
    useGuidanceStore.setState({ scenarios: scenarioList });
    const { selectScenario, changeSettings, runLive } = useGuidanceStore.getState();
    expect(scenarioList.length).toBeGreaterThan(40);
    for (const { slug } of scenarioList) {
      // What was changed for the scenario before does not stay.
      changeSettings({ seed: 5, calib_mismatch_mm: 1 });
      selectScenario(slug);
      expect(pending[pending.length - 1]!.req).toEqual({ scenario: slug });
      void runLive();
      expect(lives[lives.length - 1]).toEqual({ scenario: slug });
    }
    // Ends the last live run before its stream is opened.
    selectScenario(scenarioList[0]!.slug);
  });

  it("compares the laws of every scenario with nothing but its name and the laws", async () => {
    const asked = vi.spyOn(api, "poseCompare");
    const study = vi.spyOn(api, "poseMonteCarlo");
    const own = usePoseReachStore.getState();
    const { cmpLaws: laws, mcLaws, mcTrials: trials, mcBaseSeed: base_seed } = own;
    const scenarios = scenarioList.filter((d) => d.settings.guidance_law);
    expect(scenarios.length).toBeGreaterThan(4);
    for (const { slug: scenario } of scenarios) {
      own.setCmp({ cmpScenario: scenario });
      await own.runCmp();
      expect(asked.mock.lastCall![0]).toEqual({ scenario, laws });
      own.setMc({ mcScenario: scenario });
      await own.runMc();
      expect(study.mock.lastCall![0]).toEqual({ scenario, laws: mcLaws, trials, base_seed, estimator: "off" });
    }
    own.setCmp({ cmpEstimator: true });
    await own.runCmp();
    expect(asked.mock.lastCall![0]).toMatchObject({ use_estimator: true });
    usePoseReachStore.setState(own);
    vi.restoreAllMocks();
  });

  it("sweeps every scenario as it is, and takes a seed only from its own settings", async () => {
    useGuidanceStore.setState({ scenarios: scenarioList });
    const sweep = vi.spyOn(api, "sweep").mockResolvedValue([]);
    const { selectScenario, changeSettings, runLatencySweep, runCustomConfig } = useGuidanceStore.getState();
    for (const { slug } of scenarioList) {
      selectScenario(slug);
      await runLatencySweep();
      expect(sweep.mock.lastCall).toEqual([slug, expect.any(Array), undefined]);
      changeSettings({ seed: 402 });
      await runLatencySweep();
      expect(sweep.mock.lastCall![2]).toBe(402);
    }
    // A configuration of the user is another scenario, which the changed seed was not for.
    const id = "e1_external_line_open_loop";
    vi.spyOn(api, "runConfig").mockResolvedValue(fakeRun(id));
    await runCustomConfig({ id, seed: 9 } as ScenarioConfig);
    expect(useGuidanceStore.getState().activeScenario).toBe(id);
    await runLatencySweep();
    expect(sweep.mock.lastCall).toEqual([id, expect.any(Array), undefined]);
    useGuidanceStore.setState({ activeCustomConfig: null });
    vi.restoreAllMocks();
  });

  it("knows what the next run does from its task, not from its name", async () => {
    useGuidanceStore.setState({ scenarios: scenarioList, activeCustomConfig: null });
    const next = () => nextFamily(useGuidanceStore.getState());
    const { selectScenario, runCustomConfig } = useGuidanceStore.getState();
    selectScenario("g1_pose_reach_nominal");
    expect(next()).toBe("pose_reach");

    const answer = fakeRun("g1_pose_reach_nominal");
    answer.description.tags = ["external camera"];
    // An older configuration has no task: the server reads it.
    answer.config = { task: { kind: "part_following" } } as ScenarioConfig;
    vi.spyOn(api, "runConfig").mockResolvedValue(answer);
    await runCustomConfig({ id: "g1_pose_reach_nominal" } as ScenarioConfig);
    expect(next()).toBe("object_follow");
    expect(useGuidanceStore.getState().activeCamera).toBe("ext");
    useGuidanceStore.setState({ activeCustomConfig: { id: "g1_pose_reach_nominal", task: { kind: "seam" } } as ScenarioConfig });
    expect(next()).toBe("laser");
    useGuidanceStore.setState({ activeCustomConfig: null });
    vi.restoreAllMocks();
  });

  it("leaves out a shape in the address that the scenario has no use for", async () => {
    vi.spyOn(api, "scenarios").mockResolvedValue(scenarioList);
    for (const { slug, settings } of scenarioList) {
      const shape = settings.shape_preset === "kidney" ? "plate" : "kidney";
      void useGuidanceStore.getState().init({ scenario: slug, shape, skipCompare: true });
      await vi.waitFor(() => expect(pending[pending.length - 1]?.req).toMatchObject({ scenario: slug }));
      const expected = settings.shape_preset === null ? { scenario: slug } : { scenario: slug, shape_preset: shape };
      expect(pending[pending.length - 1]!.req, slug).toEqual(expected);
    }
    vi.restoreAllMocks();
  });

  it("sends what the user has changed, and nothing for a value given back", () => {
    useGuidanceStore.setState({ scenarios: scenarioList });
    const { selectScenario, changeSettings, resetSettings, runSimulation } = useGuidanceStore.getState();
    const asked = () => {
      void runSimulation();
      return pending[pending.length - 1]!.req;
    };
    const scenario = "e4_eye_in_hand_contour_follow";
    const own = scenarioList.find((d) => d.slug === scenario)!.settings;
    selectScenario(scenario);
    changeSettings({ delay_ms: 40, disturbance_mm: 9 });
    expect(asked()).toEqual({ scenario, delay_ms: 40, disturbance_mm: 9 });
    changeSettings({ disturbance_mm: own.disturbance_mm! });
    expect(asked()).toEqual({ scenario, delay_ms: 40 });
    changeSettings({ part_tilt_deg: [3, 0] });
    resetSettings("delay_ms");
    expect(asked()).toEqual({ scenario, part_tilt_deg: [3, 0] });
    resetSettings();
    expect(asked()).toEqual({ scenario });
  });

  it("sends only settings that the run with the chosen controller has, whatever was changed before", () => {
    useGuidanceStore.setState({ scenarios: scenarioList });
    const { selectScenario, changeSettings, runSimulation } = useGuidanceStore.getState();
    const asked = () => {
      void runSimulation();
      const { scenario: _, seed: __, ...sent } = pending[pending.length - 1]!.req;
      return sent;
    };
    /** A change of every setting but the controller, also of those that the page does not offer. */
    const all = {
      ...{ shape_preset: "plate", disturbance_mm: 7, disturbance_yaw_deg: 5, delay_ms: 145, calib_mismatch_mm: 3.5 },
      ...{ calib_mismatch_deg: 2.25, calib_mismatch_z_mm: 5.5, stereo_rig: "dual_stereo", part_elevation_mm: 115 },
      ...{ part_tilt_deg: [14, 13], guidance_law: "ibvs", use_estimator: true, fov_governor: true, feedforward: false },
      ...{ bound_mpc: true, dropout_enabled: true },
    } as Changes;
    for (const { slug, settings, with_controller } of scenarioList) {
      for (const run of [settings, ...with_controller]) {
        selectScenario(slug);
        changeSettings({ ...all, controller: "contour_closed_loop" });
        if (run.controller) changeSettings({ controller: run.controller });
        for (const [name, value] of Object.entries(asked())) {
          const mine = run[name as keyof typeof run];
          const isStep = name.startsWith("disturbance_") && run.takes_step;
          expect(name === "controller" || isStep || mine !== null, `${slug} ${run.controller} ${name}: ${String(value)}`).toBe(true);
        }
      }
    }
  });

  it("takes the governor of the contour follower out with the controller, and brings it back with it", () => {
    useGuidanceStore.setState({ scenarios: scenarioList });
    const { selectScenario, changeSettings, resetSettings } = useGuidanceStore.getState();
    const changes = () => useGuidanceStore.getState().changes;
    selectScenario("e0_line_follow_disturbance");
    changeSettings({ bound_mpc: true });
    changeSettings({ controller: "pbvs" });
    expect(changes()).toEqual({ controller: "pbvs" });
    resetSettings("controller");
    expect(changes()).toEqual({ bound_mpc: true });
    changeSettings({ controller: "open_loop_baseline" });
    resetSettings();
    changeSettings({ controller: "contour_closed_loop" });
    expect(changes()).toEqual({});
    // The scenario itself does not have it, and it does not follow the user to another one.
    selectScenario("e0_pbvs_converge");
    for (const bound_mpc of [true, false]) {
      changeSettings({ controller: "contour_closed_loop" });
      changeSettings({ bound_mpc });
      resetSettings("controller");
      expect(changes()).toEqual({});
    }
  });

  it("sends every delay that differs from the scenario's, whatever the slider showed before", () => {
    useGuidanceStore.setState({ scenarios: scenarioList });
    const { selectScenario, changeSettings, runSimulation } = useGuidanceStore.getState();
    for (const { slug, settings } of scenarioList) {
      selectScenario(slug);
      for (const delay_ms of [0, 15, 40]) {
        changeSettings({ delay_ms });
        void runSimulation();
        const sent = delay_ms === settings.delay_ms ? { scenario: slug } : { scenario: slug, delay_ms };
        expect(pending[pending.length - 1]!.req, slug).toEqual(sent);
      }
    }
  });

  it("ends the older request, so that the server stops its run", () => {
    const { selectScenario, runExternal } = useGuidanceStore.getState();
    selectScenario("e4_eye_in_hand_contour_follow");
    selectScenario("e1_external_line_open_loop");
    const [older, newer] = pending;
    expect(older!.signal.aborted).toBe(true);
    expect(newer!.signal.aborted).toBe(false);
    void runExternal(async () => fakeRun("g1_pose_reach_nominal"));
    expect(newer!.signal.aborted).toBe(true);
  });

  it("keeps the newer pick loading while a stale response lands first", async () => {
    const { selectScenario } = useGuidanceStore.getState();
    selectScenario("e4_eye_in_hand_contour_follow");
    selectScenario("e1_external_line_open_loop");
    await answer("e4_eye_in_hand_contour_follow");
    let s = useGuidanceStore.getState();
    expect(s.runData).toBeNull();
    expect(s.running).toBe(true);
    await answer("e1_external_line_open_loop");
    s = useGuidanceStore.getState();
    expect(s.runData?.log.scenario_id).toBe("e1_external_line_open_loop");
    expect(s.running).toBe(false);
  });
});

it("a live run that is stopped before its first event leaves nothing running", async () => {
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
  const s = useGuidanceStore.getState;
  await s().runLive();
  expect(s()).toMatchObject({ running: true, live: { status: "connecting" } });
  s().stopLive();
  expect(s()).toMatchObject({ running: false, live: null });
  const before = s().runData;
  heard.start!({ data: JSON.stringify({ response: fakeRun("e4_eye_in_hand_contour_follow") }) });
  expect(s()).toMatchObject({ running: false, live: null });
  expect(s().runData).toBe(before);
  vi.unstubAllGlobals();
});

describe("failures are kept for the place that caused them", () => {
  const tick = () => new Promise((r) => setTimeout(r, 0));
  const config = { id: "g7_dome_conveyor_wobble" } as unknown as ScenarioConfig;

  beforeEach(() => {
    compares.length = 0;
    useGuidanceStore.setState({ error: null, running: false, compareError: null, sweepError: null });
  });

  it("marks a failed run with where it was started", async () => {
    await useGuidanceStore.getState().runCustomConfig(config);
    expect(useGuidanceStore.getState().error).toEqual({ source: "editor", messages: ["a", "b"] });
    useGuidanceStore.setState({ activeCustomConfig: config });
    await useGuidanceStore.getState().runSimulation();
    expect(useGuidanceStore.getState().error).toEqual({ source: "studio", messages: ["a", "b"] });
    useGuidanceStore.setState({ activeCustomConfig: null });
  });

  it("does not report a failed comparison or sweep as a failed run", async () => {
    const run = useGuidanceStore.getState().runCompare("e0_pbvs_vs_ibvs");
    compares[0]!.reject(new ApiRequestError(500, ["no"]));
    await run;
    await useGuidanceStore.getState().runLatencySweep();
    const s = useGuidanceStore.getState();
    expect(s).toMatchObject({ compareError: ["no"], compareData: null, sweepError: ["busy"], sweepData: [], error: null });
    expect(s.sweepScenario).toBe(s.activeScenario);
  });

  it("shows the comparison picked last, whichever answers first", async () => {
    const { runCompare } = useGuidanceStore.getState();
    void runCompare("e0_pbvs_vs_ibvs");
    void runCompare("contour_bound_mpc");
    const answer = { baseline: null } as unknown as CompareResponse;
    compares[1]!.resolve(answer);
    compares[0]!.resolve({ baseline: "older" } as unknown as CompareResponse);
    await tick();
    expect(useGuidanceStore.getState()).toMatchObject({ comparePreset: "contour_bound_mpc", compareError: null });
    expect(useGuidanceStore.getState().compareData).toBe(answer);
  });
});
