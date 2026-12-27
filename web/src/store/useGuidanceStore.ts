import { create } from "zustand";
import { api } from "../api/client";
import { errorMessages } from "../lib/apiError";
import { DEMO } from "../lib/demo";
import { FrameScheduler } from "../lib/frameScheduler";
import { frameStepFor } from "../lib/g7Story";
import { otherCamera, primaryCamera, hasStereoPairForCamera, withRunOverlay } from "../lib/frameOverlay";
import { Latest } from "../lib/latest";
import { type RunFamily, configFamily, runConfig, runFamily, scenarioFamily } from "../lib/runFamily";
import { type FollowRecord, recordFollow } from "../lib/objectFollow";
import {
  type LiveStats,
  appendSteps,
  initialLiveStats,
  onStart,
  reduceStep,
} from "../lib/liveRun";
import { type Changes, NOTHING_CHANGED, type SettingKey, withChanges } from "../lib/settings";
import { cellKey, ownCell, ranInChosenCell } from "../lib/cells";
import { checkSelectedCell, useCellStore } from "./useCellStore";
import { useViewStore } from "./useViewStore";
import type {
  CompareResponse,
  FrameResponse,
  LiveDoneEvent,
  LiveFrameEvent,
  LiveStartEvent,
  LiveStepEvent,
  RunRequest,
  RunResponse,
  ShownRun,
  ScenarioConfig,
  ScenarioDescriptor,
  ShapePreset,
  StereoFrameResponse,
  SweepPoint,
} from "../types/api";

export type WorkspaceTab = "studio" | "vision" | "editor" | "compare" | "mc" | "sweep";

export type PlaybackSpeed = 0.25 | 0.5 | 1 | 2;
export type { CameraId } from "../lib/frameOverlay";
import type { CameraId } from "../lib/frameOverlay";

/** Sim step length in seconds, from the run's own config (falls back to the step spacing). */
export function stepDtS(run: ShownRun | null): number {
  const cfg = run && (runConfig(run) as { dt_s?: unknown });
  if (typeof cfg?.dt_s === "number" && cfg.dt_s > 0) return cfg.dt_s;
  const st = run?.log.steps;
  if (st && st.length > 1) return Math.max(1e-6, st[1]!.sim_time_s - st[0]!.sim_time_s);
  return 0.01;
}

export type ComparePresetId =
  | "e4_feedback_vs_open"
  | "e3_ekf_vs_no_ekf"
  | "e2_coarse_vs_hybrid"
  | "e5_nominal_vs_calib_mismatch"
  | "contour_bound_mpc"
  | "stereo_vs_mono_pose_reach"
  | "stereo_vs_mono_glare"
  | "e0_pbvs_vs_ibvs"
  | "e0_calib_mismatch";

/** Where a run was started, so its failure is shown there. */
export type RunSource = "studio" | "editor";

/** Why the last run failed; cleared when the next one starts. */
export interface RunError {
  source: RunSource;
  messages: string[];
}

interface GuidanceState {
  workspaceTab: WorkspaceTab;
  setWorkspaceTab: (t: WorkspaceTab) => void;

  scenarios: ScenarioDescriptor[];
  activeScenario: string;
  /** What the user has changed of the chosen scenario; only this is sent with its name. */
  changes: Changes;
  /** What the user has changed and the run with the chosen controller does not have. */
  setAside: Changes;
  /** Change settings. One that gets the value of the scenario again is no longer changed. */
  changeSettings: (patch: Changes) => void;
  /** Give the settings, or the one named, back to the scenario. */
  resetSettings: (key?: SettingKey) => void;
  selectScenario: (slug: string) => void;

  runData: ShownRun | null;
  activeCustomConfig: ScenarioConfig | null;
  running: boolean;
  error: RunError | null;
  runSimulation: () => Promise<void>;
  /**
   * Run the scenario on screen live (F33): the server streams steps and tracker images while it
   * computes, paced to simulated time; the run on screen grows with them and, at `done`, is
   * replaced by the cached run for normal replay.
   */
  runLive: () => Promise<void>;
  /** Stop the live run (the steps received so far stay on screen; they are not replayable). */
  stopLive: () => void;
  /** Budget statistics of the live run on screen or just finished; null for normal runs. */
  live: LiveStats | null;
  /** Forget why the Editor's last run failed: another configuration is open there. */
  dismissEditorError: () => void;
  /** Run a configuration from the Editor (or, with `source`, again from the Studio). */
  runCustomConfig: (config: ScenarioConfig, source?: RunSource) => Promise<void>;
  /**
   * Ask for a run in another way (the Vision Lab) and open it in the Studio. It is the newest run
   * from the request on: one that is started after it takes its place. Throws why it failed.
   */
  runExternal: (request: (signal: AbortSignal) => Promise<RunResponse>) => Promise<void>;
  /** What the page asked for to get the run `runId`, as `nextRun` gives it. See `staleReason`. */
  made: { runId: string; asked: string | ScenarioConfig } | null;
  /** Id of the saved run that the server was started with. */
  savedRunId: string | null;
  /** Follow statistics of the runs of this session that follow a 3D part. */
  followHistory: readonly FollowRecord[];

  stepIndex: number;
  setStepIndex: (idx: number) => void;
  playing: boolean;
  setPlaying: (p: boolean) => void;
  /** Play the recording; at the last step this restarts from the beginning. */
  togglePlay: () => void;
  /** Real-time ratio: 1 = one simulated second per wall-clock second. */
  playbackSpeed: PlaybackSpeed;
  setPlaybackSpeed: (s: PlaybackSpeed) => void;

  activeCamera: CameraId;
  setActiveCamera: (c: CameraId) => void;
  /** Only ever a frame of `activeCamera` (or null while the first one loads). */
  frameData: FrameResponse | null;
  /** A frame request is outstanding. UI should debounce before showing it. */
  loadingFrame: boolean;
  /** The other camera's frame for the picture-in-picture inset (null while folded or loading). */
  insetFrame: FrameResponse | null;
  /** Side-by-side L | R stereo viewport toggle when active camera has a calibrated stereo rig. */
  stereoSplit: boolean;
  setStereoSplit: (split: boolean) => void;
  /** Synchronized L | R stereo frame pair for the active rig. */
  stereoFrameData: StereoFrameResponse | null;
  /** Make the inset camera the main one (and vice versa), keeping both images. */
  swapCameras: () => void;

  comparePreset: ComparePresetId;
  compareData: CompareResponse | null;
  loadingCompare: boolean;
  /** Why the last comparison failed. */
  compareError: string[] | null;
  runCompare: (preset?: ComparePresetId) => Promise<void>;

  sweepData: SweepPoint[];
  /** The scenario that the last sweep was made for; the chosen one may be another by now. */
  sweepScenario: string | null;
  loadingSweep: boolean;
  /** Why the last sweep failed. */
  sweepError: string[] | null;
  runLatencySweep: () => Promise<void>;

  /** Load the cells and scenarios, then run: the default scenario, or the one in `opts`. */
  init: (opts?: InitOptions) => Promise<void>;
}

/** What the first run should be (presentation mode); the Studio default otherwise. */
export interface InitOptions {
  scenario?: string | undefined;
  shape?: ShapePreset | undefined;
  seed?: number | undefined;
  /** Skip the background comparison run (it is only for the Compare tab). */
  skipCompare?: boolean | undefined;
}

/**
 * The run that was started or loaded last. An older one (e.g. the default scenario's run, after
 * the user picked another one) never replaces the newer selection or clears its loading state.
 */
const latestRun = new Latest();
const latestCompare = new Latest();

type ScheduledStereoFrame = StereoFrameResponse & { camera: CameraId };

const frameScheduler = new FrameScheduler<FrameResponse>({
  fetchFrame: (k) => api.frame(k.runId, k.step, k.camera),
  onFrame: (frame) => useGuidanceStore.setState((s) => ({ frameData: withRunOverlay(s.runData, frame) })),
  onPending: (loadingFrame) => useGuidanceStore.setState({ loadingFrame }),
});

const stereoScheduler = new FrameScheduler<ScheduledStereoFrame>({
  fetchFrame: async (k) => {
    const s = await api.stereoFrame(k.runId, k.step, k.camera);
    return { ...s, camera: s.rig };
  },
  onFrame: (pair) =>
    useGuidanceStore.setState({
      stereoFrameData: pair,
      frameData: pair.left,
    }),
  onPending: (loadingFrame) => useGuidanceStore.setState({ loadingFrame }),
});

/**
 * The inset's own scheduler: one request at a time and no prefetch, so it never competes much
 * with the main camera. During playback it simply shows the newest step it managed to fetch.
 */
const insetScheduler = new FrameScheduler<FrameResponse>({
  fetchFrame: (k) => api.frame(k.runId, k.step, k.camera),
  onFrame: (frame) => useGuidanceStore.setState((s) => ({ insetFrame: withRunOverlay(s.runData, frame) })),
});

/** A live run is streaming, or ended without a cached run to fetch frames from. */
function liveFramesOnly(live: LiveStats | null): boolean {
  return live != null && live.status !== "done";
}

/** Ask the schedulers for the frames matching the current step: main camera, then the inset. */
function requestFrame(): void {
  const { runData, stepIndex, activeCamera, playing, stereoSplit, live } = useGuidanceStore.getState();
  // A live run has no cached frames to fetch: its tracker images arrive as `frame` events.
  if (!runData || runData.no_scene !== undefined || liveFramesOnly(live)) return;
  const stride = runData.capture_stride_steps;
  const last = runData.log.steps.length - 1;
  // The survey frame stays up while its proposals are held (G7 cluttered scenes).
  const step = frameStepFor(runData.log.steps, stepIndex, stride);
  // Stride 1 means every step is its own (re-rendered) frame: prefetching would only queue work.
  const next = step + Math.max(1, stride ?? 1);
  if (stereoSplit && hasStereoPairForCamera(runData, activeCamera)) {
    stereoScheduler.want(
      { runId: runData.run_id, camera: activeCamera, step },
      playing && (stride ?? 1) > 1 && next <= last
        ? { runId: runData.run_id, camera: activeCamera, step: next }
        : null,
    );
  } else {
    frameScheduler.want(
      { runId: runData.run_id, camera: activeCamera, step },
      playing && (stride ?? 1) > 1 && next <= last
        ? { runId: runData.run_id, camera: activeCamera, step: next }
        : null,
    );
  }
  const view = useViewStore.getState();
  if (!view.insetFolded && !view.presenting) {
    insetScheduler.want({ runId: runData.run_id, camera: otherCamera(activeCamera), step });
  }
}

// Unfolding the inset fetches its frame for the playhead.
useViewStore.subscribe((s, prev) => {
  if (s.insetFolded !== prev.insetFolded && !s.insetFolded) requestFrame();
});

/** The chosen scenario, if the server has listed it. */
function activeOf(s: GuidanceState): ScenarioDescriptor | undefined {
  return s.scenarios.find((d) => d.slug === s.activeScenario);
}

/** The `POST /api/run` (or `/api/live`) body for the scenario and settings on screen. */
function buildRunRequest(s: GuidanceState): RunRequest {
  return { ...scenarioRequest(s), ...chosenCell() };
}

/** What the next run would be asked for, without the cell: a configuration, or the request as text. */
function nextRun(s: GuidanceState): string | ScenarioConfig {
  return s.activeCustomConfig ?? JSON.stringify(scenarioRequest(s));
}

/** Family of the next run. */
export function nextFamily(s: GuidanceState): RunFamily {
  const config = s.activeCustomConfig;
  if (!config) return scenarioFamily(s.scenarios.find((d) => d.slug === s.activeScenario));
  // The configuration of an older log has no `task`; its run came with the server's reading of it.
  return s.made?.asked === config ? runFamily(s.runData) : configFamily(config);
}

/**
 * Name of the built-in cell that the scenario of the next run is made for; none for the bench.
 * The configuration of an older log does not have it; its run came with the server's reading of it.
 */
export function ownCellName(s: GuidanceState): string | null | undefined {
  const config = s.activeCustomConfig;
  if (!config) return activeOf(s)?.cell;
  const read = s.runData && s.made?.asked === config ? runConfig(s.runData) : config;
  return read.cell;
}

/** The chosen cell as a request field; without a choice the server takes that of the scenario. */
function chosenCell(): Pick<RunRequest, "cell"> {
  const { selected } = useCellStore.getState();
  return selected ? { cell: selected } : {};
}

/** The scenario by its name and what the user has changed. The server has all other values. */
function scenarioRequest(s: GuidanceState): RunRequest {
  return { scenario: s.activeScenario, ...s.changes };
}

/** The open event stream of the live run, and what arrived since the last screen update. */
interface LiveHandle {
  es: EventSource;
  liveId: string;
  steps: LiveStepEvent[];
  frame: LiveFrameEvent | null;
  raf: number;
}

let liveHandle: LiveHandle | null = null;

/** Close the stream and tell the server to stop. The stats keep the reason. */
function abortLive(status: "stopped" | "failed" = "stopped", error?: string): void {
  const h = liveHandle;
  if (!h) return;
  liveHandle = null;
  h.es.close();
  cancelAnimationFrame(h.raf);
  void api.cancelLive(h.liveId);
  const live = useGuidanceStore.getState().live;
  if (live && (live.status === "running" || live.status === "connecting")) {
    useGuidanceStore.setState({ live: { ...live, status, error } });
  }
}

/** Apply the events received since the last animation frame to the screen in one update. */
function flushLive(h: LiveHandle): void {
  h.raf = 0;
  if (h !== liveHandle) return;
  const steps = h.steps.splice(0);
  const frame = h.frame;
  h.frame = null;
  useGuidanceStore.setState((s) => {
    if (!s.runData || s.runData.no_scene !== undefined || !s.live) return s;
    const runData = appendSteps(s.runData, steps);
    return {
      runData,
      live: steps.reduce(reduceStep, s.live),
      stepIndex: Math.max(0, runData.log.steps.length - 1),
      ...(frame
        ? {
            frameData: {
              run_id: frame.run_id,
              step_index: frame.step_index,
              requested_step_index: frame.step_index,
              sim_time_s: frame.sim_time_s,
              source: frame.source,
              camera: frame.camera,
              width: frame.width,
              height: frame.height,
              png_base64: frame.png_base64,
              overlay: frame.overlay,
            },
          }
        : {}),
    };
  });
}

function scheduleFlush(h: LiveHandle): void {
  if (h.raf === 0) h.raf = requestAnimationFrame(() => flushLive(h));
}

/** Make `slug` the scenario on screen with its defaults, without running it. */
function applyScenario(slug: string): void {
  const { getState: get, setState } = useGuidanceStore;
  const meta = get().scenarios.find((d) => d.slug === slug);
  setState({ activeScenario: slug, ...NOTHING_CHANGED });
  // Lead with the camera that drives perception; the other one goes to the inset.
  get().setActiveCamera(primaryCamera(meta?.tags));
}

/** The cell is being chosen for a run that is on screen already: it needs no new one. */
let cellOfShownRun = false;

/**
 * Show a run that was not made with the settings on screen, and take over the configuration of
 * its log and its cell: the next run repeats it.
 */
function showWithItsSettings(run: ShownRun): void {
  const { log, run_id } = run;
  // A saved log may hold anything; the server judges the configuration when it is run.
  const given: Partial<ScenarioConfig> | null = log.config;
  const config = typeof given?.id === "string" ? log.config : null;
  frameScheduler.reset();
  stereoScheduler.reset();
  insetScheduler.reset();
  useGuidanceStore.setState({
    activeScenario: log.scenario_id,
    // The settings on screen belonged to the scenario that was chosen before.
    ...NOTHING_CHANGED,
    activeCustomConfig: config,
    runData: run,
    live: null,
    stepIndex: 0,
    playing: false,
    running: false,
    error: null,
    frameData: null,
    stereoFrameData: null,
    insetFrame: null,
    loadingFrame: false,
    made: config && { runId: run_id, asked: config },
    activeCamera: primaryCamera(run.description?.tags),
  });
  if (run.cell) {
    const { list, select } = useCellStore.getState();
    const own = ownCell(list, config ? runConfig(run).cell : undefined);
    cellOfShownRun = true;
    select(own && cellKey(own.id) === cellKey(run.cell.id) ? null : run.cell.id);
    cellOfShownRun = false;
  }
  requestFrame();
}

/**
 * Whether there is a scenario of this name. One that the Studio does not offer joins the list when
 * an address or a saved run names it, so that its title and its known failure can be shown.
 */
async function isKnown(slug: string): Promise<boolean> {
  const listed = () => useGuidanceStore.getState().scenarios.some((d) => d.slug === slug);
  if (listed()) return true;
  const found = (await api.allScenarios().catch(() => [])).find((d) => d.slug === slug);
  if (found && !listed()) useGuidanceStore.setState((s) => ({ scenarios: [...s.scenarios, found] }));
  return found !== undefined;
}

export const useGuidanceStore = create<GuidanceState>((set, get) => ({
  workspaceTab: "studio",
  setWorkspaceTab: (workspaceTab) => set({ workspaceTab }),

  scenarios: [],
  activeScenario: "e4_eye_in_hand_contour_follow",
  ...NOTHING_CHANGED,

  made: null,
  savedRunId: null,
  changeSettings: (patch) =>
    set((s) => withChanges(s, patch, activeOf(s))),
  resetSettings: (key) => set((s) => (key ? withChanges(s, { [key]: undefined }, activeOf(s)) : NOTHING_CHANGED)),

  selectScenario: (slug) => {
    applyScenario(slug);
    set({ activeCustomConfig: null });
    void get().runSimulation();
  },

  runData: null,
  activeCustomConfig: null,
  running: false,
  error: null,
  followHistory: [],

  live: null,

  dismissEditorError: () => {
    if (get().error?.source === "editor") set({ error: null });
  },

  runCustomConfig: async (config, source = "editor") => {
    abortLive();
    const signal = latestRun.start();
    set({ running: true, error: null, playing: false, live: null });
    try {
      const data = await api.runConfig(config, useCellStore.getState().selected, signal);
      if (signal.aborted) return;
      frameScheduler.reset();
      stereoScheduler.reset();
      insetScheduler.reset();
      set({
        activeScenario: config.id,
        ...NOTHING_CHANGED,
        activeCustomConfig: config,
        runData: data,
        followHistory: recordFollow(get().followHistory, data),
        stepIndex: 0,
        running: false,
        frameData: null,
        stereoFrameData: null,
        insetFrame: null,
        loadingFrame: false,
        made: { runId: data.run_id, asked: config },
        workspaceTab: "studio",
        activeCamera: primaryCamera(data.description.tags),
      });
      requestFrame();
    } catch (err) {
      if (signal.aborted) return;
      set({ running: false, error: { source, messages: errorMessages(err) } });
      checkSelectedCell();
    }
  },

  runSimulation: async () => {
    const s = get();
    if (s.activeCustomConfig) {
      await get().runCustomConfig(s.activeCustomConfig, "studio");
      return;
    }
    abortLive();
    const asked = nextRun(s);
    const signal = latestRun.start();
    set({ running: true, error: null, playing: false, live: null });
    const req = buildRunRequest(s);
    try {
      const data = await api.run(req, signal);
      if (signal.aborted) return;
      frameScheduler.reset();
      stereoScheduler.reset();
      insetScheduler.reset();
      set({
        runData: data,
        followHistory: recordFollow(get().followHistory, data),
        stepIndex: 0,
        running: false,
        frameData: null,
        stereoFrameData: null,
        insetFrame: null,
        loadingFrame: false,
        made: { runId: data.run_id, asked },
      });
      requestFrame();
      // A visitor of the demo came to watch.
      if (DEMO) get().setPlaying(true);
    } catch (err) {
      if (signal.aborted) return;
      set({ running: false, error: { source: "studio", messages: errorMessages(err) } });
      checkSelectedCell();
    }
  },

  runLive: async () => {
    abortLive();
    const s = get();
    const asked = nextRun(s);
    const signal = latestRun.start();
    set({ running: true, error: null, playing: false, live: null });
    let started;
    try {
      started = await api.live(
        s.activeCustomConfig ? { config: s.activeCustomConfig, ...chosenCell() } : buildRunRequest(s),
      );
    } catch (err) {
      if (signal.aborted) return;
      set({ running: false, error: { source: "studio", messages: errorMessages(err) } });
      checkSelectedCell();
      return;
    }
    if (signal.aborted) {
      void api.cancelLive(started.live_id);
      return;
    }
    const es = new EventSource(started.events_url);
    const h: LiveHandle = { es, liveId: started.live_id, steps: [], frame: null, raf: 0 };
    liveHandle = h;
    set({ live: initialLiveStats(started.live_id) });
    const fail = (message: string) => {
      if (h !== liveHandle) return;
      abortLive("failed", message);
      set({ running: false, error: { source: "studio", messages: [message] } });
      checkSelectedCell();
    };
    const json = <T,>(e: Event): T => JSON.parse((e as MessageEvent<string>).data) as T;

    es.addEventListener("start", (e) => {
      if (h !== liveHandle) return;
      const ev = json<LiveStartEvent>(e);
      frameScheduler.reset();
      stereoScheduler.reset();
      insetScheduler.reset();
      set((st) => ({
        runData: ev.response,
        stepIndex: 0,
        running: false,
        frameData: null,
        stereoFrameData: null,
        insetFrame: null,
        loadingFrame: false,
        made: { runId: ev.response.run_id, asked },
        activeCamera: primaryCamera(ev.response.description.tags),
        live: st.live ? onStart(st.live, ev) : st.live,
      }));
    });
    es.addEventListener("step", (e) => {
      if (h !== liveHandle) return;
      h.steps.push(json<LiveStepEvent>(e));
      scheduleFlush(h);
    });
    es.addEventListener("frame", (e) => {
      if (h !== liveHandle) return;
      h.frame = json<LiveFrameEvent>(e);
      scheduleFlush(h);
    });
    es.addEventListener("run_error", (e) => {
      fail(json<{ error: string }>(e).error);
    });
    es.addEventListener("done", (e) => {
      if (h !== liveHandle) return;
      const done = json<LiveDoneEvent>(e);
      cancelAnimationFrame(h.raf);
      flushLive(h);
      liveHandle = null;
      es.close();
      // The finished run is cached under its own id: from here on it is a normal run.
      void api
        .runById(done.run_id)
        .then((data) => {
          if (signal.aborted) return;
          frameScheduler.reset();
          stereoScheduler.reset();
          insetScheduler.reset();
          set((st) => ({
            runData: data,
            followHistory: recordFollow(st.followHistory, data),
            stepIndex: Math.max(0, data.log.steps.length - 1),
            frameData: null,
            stereoFrameData: null,
            insetFrame: null,
            loadingFrame: false,
            made: { runId: data.run_id, asked },
            live: st.live ? { ...st.live, status: "done", rtf: done.rtf, overBudget: done.over_budget_steps, encodeTotalMs: done.encode_total_ms } : st.live,
          }));
          requestFrame();
        })
        .catch((err: unknown) => {
          if (signal.aborted) return;
          set({ error: { source: "studio", messages: errorMessages(err) } });
        });
    });
    es.onerror = () => {
      // EventSource reconnects by itself, which would meet a 409; a stream is one-shot.
      if (h === liveHandle) fail("lost the live connection to the server");
    };
  },

  stopLive: () => {
    if (!liveHandle) return;
    // Before its first event the run still counts as being computed, and an older one is on screen.
    const unseen = get().live?.status === "connecting";
    abortLive("stopped");
    set(unseen ? { running: false, live: null } : { running: false });
  },

  runExternal: async (request) => {
    abortLive();
    const signal = latestRun.start();
    set({ running: true, error: null, playing: false });
    let data: RunResponse;
    try {
      data = await request(signal);
    } catch (err) {
      if (signal.aborted) return;
      // The caller shows the reason where it was asked; the user may have gone to the Studio.
      const seen = get().workspaceTab === "studio";
      set({ running: false, error: seen ? { source: "studio", messages: errorMessages(err) } : null });
      throw err;
    }
    if (signal.aborted) return;
    showWithItsSettings(data);
    set({ workspaceTab: "studio" });
  },

  stepIndex: 0,
  setStepIndex: (idx) => {
    const maxIdx = (get().runData?.log.steps.length ?? 1) - 1;
    const clamped = Math.max(0, Math.min(maxIdx, idx));
    if (clamped === get().stepIndex) return;
    set({ stepIndex: clamped });
    requestFrame();
  },
  playing: false,
  setPlaying: (playing) => {
    set({ playing });
    if (playing) requestFrame(); // starts prefetching
  },
  togglePlay: () => {
    const { playing, runData, stepIndex } = get();
    if (playing) {
      set({ playing: false });
      return;
    }
    const last = (runData?.log.steps.length ?? 1) - 1;
    if (stepIndex >= last) get().setStepIndex(0);
    get().setPlaying(true);
  },
  playbackSpeed: 1,
  setPlaybackSpeed: (playbackSpeed) => set({ playbackSpeed }),

  activeCamera: "eih",
  setActiveCamera: (activeCamera) => {
    if (activeCamera === get().activeCamera) return;
    // The two images trade places: the inset's frame is the new main camera's frame, so it
    // shows at once. Never keep showing the other camera's image under the new tab.
    const { frameData, insetFrame, runData, stereoFrameData } = get();
    const reuse = (f: FrameResponse | null, cam: CameraId) =>
      f && runData && f.run_id === runData.run_id && f.camera === cam ? f : null;
    const reuseStereo = (s: StereoFrameResponse | null, cam: CameraId) =>
      s && runData && s.run_id === runData.run_id && s.rig === cam ? s : null;
    set({
      activeCamera,
      frameData: reuse(insetFrame, activeCamera),
      stereoFrameData: reuseStereo(stereoFrameData, activeCamera),
      insetFrame: reuse(frameData, otherCamera(activeCamera)),
    });
    frameScheduler.invalidateDisplay();
    stereoScheduler.invalidateDisplay();
    insetScheduler.invalidateDisplay();
    requestFrame();
  },
  swapCameras: () => get().setActiveCamera(otherCamera(get().activeCamera)),
  frameData: null,
  loadingFrame: false,
  insetFrame: null,
  stereoSplit: true,
  setStereoSplit: (stereoSplit) => {
    set({ stereoSplit });
    frameScheduler.invalidateDisplay();
    stereoScheduler.invalidateDisplay();
    requestFrame();
  },
  stereoFrameData: null,

  comparePreset: "e4_feedback_vs_open",
  compareData: null,
  loadingCompare: false,
  compareError: null,
  runCompare: async (preset) => {
    const p = preset ?? get().comparePreset;
    const signal = latestCompare.start();
    set({ comparePreset: p, loadingCompare: true, compareError: null });
    try {
      const data = await api.comparePreset(p, useCellStore.getState().selected, signal);
      if (signal.aborted) return;
      set({ compareData: data, loadingCompare: false });
    } catch (err) {
      if (signal.aborted) return;
      // The older result belongs to another preset: it must not stand under this one's name.
      set({ compareData: null, loadingCompare: false, compareError: errorMessages(err) });
      checkSelectedCell();
    }
  },

  sweepData: [],
  sweepScenario: null,
  loadingSweep: false,
  sweepError: null,
  runLatencySweep: async () => {
    const s = get();
    set({ loadingSweep: true, sweepError: null });
    try {
      const pts = await api.sweep(s.activeScenario, [0, 20, 40, 60, 80, 100, 120], s.changes.seed);
      set({ sweepData: pts, sweepScenario: s.activeScenario, loadingSweep: false });
    } catch (err) {
      set({
        sweepData: [],
        sweepScenario: s.activeScenario,
        loadingSweep: false,
        sweepError: errorMessages(err),
      });
    }
  },

  init: async (opts) => {
    const cells = useCellStore.getState().loadList();
    try {
      const scenarios = await api.scenarios();
      set({ scenarios });
    } catch {
      // Initial scenarios fetch failure surfaces on first run.
    }
    if (opts?.scenario && (await isKnown(opts.scenario))) applyScenario(opts.scenario);
    get().changeSettings({
      ...(opts?.shape ? { shape_preset: opts.shape } : {}),
      ...(opts?.seed != null ? { seed: opts.seed } : {}),
    });
    // A scenario in the address is asked for by name; else the server may have a saved run.
    const signal = latestRun.start();
    set({ running: true });
    try {
      const saved = opts?.scenario ? null : await api.savedRun();
      // The list says which cells are built in.
      if (saved) await Promise.all([cells, isKnown(saved.log.scenario_id)]);
      if (!signal.aborted) {
        if (saved) {
          set({ savedRunId: saved.run_id });
          showWithItsSettings(saved);
        } else await get().runSimulation();
      }
    } catch (err) {
      if (!signal.aborted) set({ running: false, error: { source: "studio", messages: errorMessages(err) } });
    }
    if (!opts?.skipCompare) void get().runCompare("e4_feedback_vs_open");
  },
}));

/**
 * Another cell was chosen: what is on screen belongs to the previous one. In the Studio the
 * scenario runs again at once, as after choosing a scenario; elsewhere its run is out of date
 * (`staleReason`). A comparison of the previous cell goes away.
 */
useCellStore.subscribe((s, prev) => {
  if (s.selected === prev.selected) return;
  const { workspaceTab, runSimulation } = useGuidanceStore.getState();
  latestCompare.stop();
  useGuidanceStore.setState({ error: null, compareData: null, compareError: null, loadingCompare: false });
  if (workspaceTab === "studio" && !cellOfShownRun) void runSimulation();
});

/** What differs between the run on screen and the run that the page would start now. */
export type StaleReason = "scenario" | "saved" | "settings" | "cell";

/**
 * Why the run on screen is not what a run would give now, or null if it is. The scenario, the seed
 * and the cell are those of its log. All other settings follow from what the page asked for to
 * get this run, or from the configuration that it took over from the log. A saved run that the
 * server cannot draw or calls not repeatable is out of date in any case.
 */
export function staleReason(
  g: GuidanceState,
  c: Pick<ReturnType<typeof useCellStore.getState>, "selected" | "list">,
): StaleReason | null {
  if (!g.runData) return null;
  const { log, run_id } = g.runData;
  const custom = g.activeCustomConfig;
  const next = custom
    ? { scenario: custom.id, seed: custom.seed }
    : { scenario: g.activeScenario, seed: g.changes.seed ?? activeOf(g)?.settings.seed };
  if (log.scenario_id !== next.scenario) return "scenario";
  if (g.runData.no_scene !== undefined || g.runData.no_repeat?.length) return "saved";
  const known = g.made?.runId === run_id && g.made.asked === nextRun(g);
  if (!known || (next.seed != null && next.seed !== log.seed)) return "settings";
  // By the cell it is drawn in: that of a saved log may have another name now.
  return ranInChosenCell(g.runData.cell?.id ?? log.cell, c.selected, c.list, ownCellName(g)) ? null : "cell";
}

export function useStaleReason(): StaleReason | null {
  const selected = useCellStore((s) => s.selected);
  const list = useCellStore((s) => s.list);
  return useGuidanceStore((g) => staleReason(g, { selected, list }));
}
