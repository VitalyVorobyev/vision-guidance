import { create } from "zustand";
import { api } from "../api/client";
import { errorMessages } from "../lib/apiError";
import { FrameScheduler } from "../lib/frameScheduler";
import { frameStepFor } from "../lib/g7Story";
import { otherCamera, primaryCamera, hasStereoPairForCamera, withRunOverlay } from "../lib/frameOverlay";
import { Latest } from "../lib/latest";
import { type FollowRecord, recordFollow } from "../lib/objectFollow";
import {
  type LiveStats,
  appendSteps,
  initialLiveStats,
  onStart,
  reduceStep,
} from "../lib/liveRun";
import { familyFlags, scenarioFamily, staticCameraScenario } from "../lib/runFamily";
import { ranInChosenCell } from "../lib/cells";
import { checkSelectedCell, useCellStore } from "./useCellStore";
import { useViewStore } from "./useViewStore";
import type {
  CompareResponse,
  ControllerMode,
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
  StereoRigMode,
  SweepPoint,
} from "../types/api";

export type WorkspaceTab = "studio" | "vision" | "editor" | "compare" | "mc" | "sweep";

export type PlaybackSpeed = 0.25 | 0.5 | 1 | 2;
export type { CameraId } from "../lib/frameOverlay";
import type { CameraId } from "../lib/frameOverlay";

/** Sim step length in seconds, from the run's own config (falls back to the step spacing). */
export function stepDtS(run: ShownRun | null): number {
  const cfg = run?.log.config as { dt_s?: unknown } | undefined;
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
  seed: number;
  shapePreset: ShapePreset;
  controllerOverride: ControllerMode;
  disturbanceMm: number;
  disturbanceYawDeg: number;
  delayMs: number;
  dropoutEnabled: boolean;
  calibMismatchMm: number;
  calibMismatchDeg: number;
  /** G1 pose-reach only. */
  guidanceLaw: string;
  useEstimator: boolean;
  /** G1 pose-reach and G7 object-follow only: FOV-safe reference governor. */
  fovGovernor: boolean;
  /** G7 object-follow only: velocity feedforward of the follower. */
  feedforward: boolean;
  /** Planar contour follower only: BoundMPC corridor speed governor. */
  boundMpc: boolean;
  calibMismatchZMm: number;
  stereoRig: StereoRigMode;
  partElevationMm: number;
  partTiltRollDeg: number;
  partTiltPitchDeg: number;
  /** G1 and G7: false means "use the scenario's own seed" (it is not sent). */
  seedTouched: boolean;

  setParams: (patch: Partial<GuidanceParamsPatch>) => void;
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
  /** G7: follow statistics of this session's runs by scenario, seed and switches (`followKey`). */
  followHistory: Record<string, FollowRecord>;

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

export interface GuidanceParamsPatch {
  guidanceLaw: string;
  useEstimator: boolean;
  /** G1 pose-reach and G7 object-follow only: FOV-safe reference governor. */
  fovGovernor: boolean;
  /** G7 object-follow only: velocity feedforward of the follower. */
  feedforward: boolean;
  /** Planar contour follower only: BoundMPC corridor speed governor. */
  boundMpc: boolean;
  calibMismatchZMm: number;
  stereoRig: StereoRigMode;
  partElevationMm: number;
  partTiltRollDeg: number;
  partTiltPitchDeg: number;
  seed: number;
  shapePreset: ShapePreset;
  controllerOverride: ControllerMode;
  disturbanceMm: number;
  disturbanceYawDeg: number;
  delayMs: number;
  dropoutEnabled: boolean;
  calibMismatchMm: number;
  calibMismatchDeg: number;
}

function defaultsForSlug(slug: string): Partial<GuidanceParamsPatch> {
  if (slug === "e4_eye_in_hand_contour_follow") {
    return {
      seed: 401,
      shapePreset: "kidney",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 4.5,
      disturbanceYawDeg: 2.0,
      delayMs: 15,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e4_open_loop_baseline") {
    return {
      seed: 401,
      shapePreset: "kidney",
      controllerOverride: "open_loop_baseline",
      disturbanceMm: 4.5,
      disturbanceYawDeg: 2.0,
      delayMs: 15,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e4_occlusion_hold_stop") {
    return {
      seed: 403,
      shapePreset: "kidney",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 15,
      dropoutEnabled: true,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e0_pbvs_converge") {
    return {
      seed: 101,
      shapePreset: "straight_edge",
      controllerOverride: "pbvs",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 0,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e0_ibvs_converge") {
    return {
      seed: 102,
      shapePreset: "straight_edge",
      controllerOverride: "ibvs",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 0,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e0_line_follow_disturbance") {
    return {
      seed: 103,
      shapePreset: "straight_edge",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 6.0,
      disturbanceYawDeg: 2.5,
      delayMs: 20,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (slug === "e0_calibration_mismatch") {
    return {
      seed: 104,
      shapePreset: "straight_edge",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 0,
      dropoutEnabled: false,
      calibMismatchMm: 3.0,
      calibMismatchDeg: 1.5,
    };
  }
  if (slug === "e0_lost_observation_stop") {
    return {
      seed: 105,
      shapePreset: "straight_edge",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 0,
      dropoutEnabled: true,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  if (scenarioFamily(slug) === "laser") {
    const seed =
      slug === "e5_tilted_plane_laser"
        ? 501
        : slug === "e5_curved_surface_seam"
          ? 502
          : slug === "e5_laser_calib_mismatch"
            ? 503
            : 504;
    return {
      seed,
      shapePreset: "kidney",
      controllerOverride: "contour_closed_loop",
      disturbanceMm: 0,
      disturbanceYawDeg: 0,
      delayMs: 15,
      dropoutEnabled: false,
      calibMismatchMm: 0,
      calibMismatchDeg: 0,
    };
  }
  return {
    seed: 201,
    shapePreset: slug === "e1_external_line_open_loop" ? "straight_edge" : "kidney",
    controllerOverride: "open_loop_baseline",
    disturbanceMm: 0,
    disturbanceYawDeg: 0,
    delayMs: 0,
    dropoutEnabled: false,
    calibMismatchMm: 0,
    calibMismatchDeg: 0,
  };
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

/** The `POST /api/run` (or `/api/live`) body for the scenario and settings on screen. */
function buildRunRequest(s: GuidanceState): RunRequest {
  return { ...scenarioRequest(s), ...chosenCell() };
}

/** What the next run would be asked for, without the cell: a configuration, or the request as text. */
function nextRun(s: GuidanceState): string | ScenarioConfig {
  return s.activeCustomConfig ?? JSON.stringify(scenarioRequest(s));
}

/** The chosen cell as a request field; the built-in one is not named. */
function chosenCell(): Pick<RunRequest, "cell"> {
  const { selected } = useCellStore.getState();
  return selected ? { cell: selected } : {};
}

function scenarioRequest(s: GuidanceState): RunRequest {
  const meta = s.scenarios.find((d) => d.slug === s.activeScenario);
  const {
    poseReach: isPoseReach,
    laser: isLaser,
    objectFollow: isObjectFollow,
  } = familyFlags(scenarioFamily(s.activeScenario, meta));
  // Pose-reach scenarios take their perturbations from the scenario; the contour-run fields
  // must not be sent (the server rejects the pose-reach ones on every other scenario).
  const stereoPatch: Partial<RunRequest> = {
    ...(s.stereoRig !== "mono" ? { stereo_rig: s.stereoRig } : {}),
    ...(s.partElevationMm !== 0 ? { part_elevation_mm: s.partElevationMm } : {}),
    ...(s.partTiltRollDeg !== 0 || s.partTiltPitchDeg !== 0
      ? { part_tilt_deg: [s.partTiltRollDeg, s.partTiltPitchDeg] as [number, number] }
      : {}),
  };
  // Object following (G7) takes only its own switches and the seed; the server answers 400
  // for the contour, stereo and pose-reach knobs. A static camera (G8) runs its preset's own
  // follower tuning (no feedforward, no wrist-camera FOV governor): only the seed.
  return isObjectFollow && staticCameraScenario(s.activeScenario, meta)
    ? { scenario: s.activeScenario, ...(s.seedTouched ? { seed: s.seed } : {}) }
    : isObjectFollow
    ? {
        scenario: s.activeScenario,
        feedforward: s.feedforward,
        fov_governor: s.fovGovernor,
        ...(s.seedTouched ? { seed: s.seed } : {}),
      }
    : isPoseReach
    ? {
        scenario: s.activeScenario,
        guidance_law: s.guidanceLaw,
        use_estimator: s.useEstimator,
        ...(s.fovGovernor ? { fov_governor: true } : {}),
        ...(s.seedTouched ? { seed: s.seed } : {}),
        ...(s.calibMismatchZMm !== 0 ? { calib_mismatch_z_mm: s.calibMismatchZMm } : {}),
        ...stereoPatch,
      }
    : isLaser
      ? {
          scenario: s.activeScenario,
          seed: s.seed,
          disturbance_mm: s.disturbanceMm,
          disturbance_yaw_deg: s.disturbanceYawDeg,
          delay_ms: s.delayMs,
          dropout_enabled: s.dropoutEnabled,
          calib_mismatch_mm: s.calibMismatchMm,
          calib_mismatch_deg: s.calibMismatchDeg,
          ...(s.stereoRig !== "mono" ? { stereo_rig: s.stereoRig } : {}),
        }
      : {
          scenario: s.activeScenario,
          seed: s.seed,
          shape_preset: s.shapePreset,
          controller: s.controllerOverride,
          disturbance_mm: s.disturbanceMm,
          disturbance_yaw_deg: s.disturbanceYawDeg,
          delay_ms: s.delayMs,
          dropout_enabled: s.dropoutEnabled,
          calib_mismatch_mm: s.calibMismatchMm,
          calib_mismatch_deg: s.calibMismatchDeg,
          ...(s.boundMpc && s.controllerOverride === "contour_closed_loop" ? { bound_mpc: true } : {}),
          ...stereoPatch,
        };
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
  const defaults = defaultsForSlug(slug);
  const meta = get().scenarios.find((d) => d.slug === slug);
  setState((s) => ({
    ...s,
    activeScenario: slug,
    ...defaults,
    // G1: start from the scenario's own default law, no estimator, scenario seed.
    guidanceLaw: meta?.default_guidance_law ?? meta?.guidance_laws?.[0]?.id ?? "pbvs",
    useEstimator: false,
    // The G7 presets run with the FOV governor and feedforward on; G1 starts with the governor
    // off. G7 always sends both, so what runs is what the switches show.
    fovGovernor: scenarioFamily(slug, meta) === "object_follow",
    feedforward: true,
    boundMpc: false,
    calibMismatchZMm: 0,
    stereoRig: "mono",
    partElevationMm: 0,
    partTiltRollDeg: 0,
    partTiltPitchDeg: 0,
    seedTouched: false,
  }));
  // Lead with the camera that drives perception; the other one goes to the inset.
  get().setActiveCamera(primaryCamera(slug, meta?.tags));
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
  const meta = useGuidanceStore.getState().scenarios.find((d) => d.slug === log.scenario_id);
  frameScheduler.reset();
  stereoScheduler.reset();
  insetScheduler.reset();
  useGuidanceStore.setState({
    activeScenario: log.scenario_id,
    activeCustomConfig: config,
    stereoRig: config?.stereo_rig ?? "mono",
    partElevationMm: config?.part_elevation_mm ?? 0,
    partTiltRollDeg: config?.part_tilt_deg?.[0] ?? 0,
    partTiltPitchDeg: config?.part_tilt_deg?.[1] ?? 0,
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
    activeCamera: primaryCamera(log.scenario_id, meta?.tags),
  });
  if (run.cell) {
    cellOfShownRun = true;
    useCellStore.getState().select(run.cell.id);
    cellOfShownRun = false;
  }
  requestFrame();
}

export const useGuidanceStore = create<GuidanceState>((set, get) => ({
  workspaceTab: "studio",
  setWorkspaceTab: (workspaceTab) => set({ workspaceTab }),

  scenarios: [],
  activeScenario: "e4_eye_in_hand_contour_follow",
  seed: 401,
  shapePreset: "kidney",
  controllerOverride: "contour_closed_loop",
  disturbanceMm: 4.5,
  disturbanceYawDeg: 2.0,
  delayMs: 15,
  dropoutEnabled: false,
  calibMismatchMm: 0,
  calibMismatchDeg: 0,
  guidanceLaw: "pbvs",
  useEstimator: false,
  fovGovernor: false,
  feedforward: true,
  boundMpc: false,
  calibMismatchZMm: 0,
  stereoRig: "mono",
  partElevationMm: 0,
  partTiltRollDeg: 0,
  partTiltPitchDeg: 0,
  seedTouched: false,

  made: null,
  setParams: (patch) => {
    const cur = get() as unknown as Record<string, unknown>;
    const changed = Object.entries(patch).some(([k, v]) => cur[k] !== v);
    if (!changed) return;
    set((s) => ({ ...s, ...patch, seedTouched: s.seedTouched || "seed" in patch }));
  },

  selectScenario: (slug) => {
    applyScenario(slug);
    set({ activeCustomConfig: null });
    void get().runSimulation();
  },

  runData: null,
  activeCustomConfig: null,
  running: false,
  error: null,
  followHistory: {},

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
      const meta = get().scenarios.find((d) => d.slug === config.id);
      frameScheduler.reset();
      stereoScheduler.reset();
      insetScheduler.reset();
      set({
        activeScenario: config.id,
        activeCustomConfig: config,
        stereoRig: config.stereo_rig ?? "mono",
        partElevationMm: config.part_elevation_mm ?? 0,
        partTiltRollDeg: config.part_tilt_deg?.[0] ?? 0,
        partTiltPitchDeg: config.part_tilt_deg?.[1] ?? 0,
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
        activeCamera: primaryCamera(config.id, meta?.tags),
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
      const meta = get().scenarios.find((d) => d.slug === ev.response.log.scenario_id);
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
        activeCamera: primaryCamera(ev.response.log.scenario_id, meta?.tags),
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
    const slug = data.log.scenario_id;
    const meta = get().scenarios.find((d) => d.slug === slug);
    frameScheduler.reset();
    stereoScheduler.reset();
    insetScheduler.reset();
    set({
      activeScenario: slug,
      activeCustomConfig: null,
      runData: data,
      live: null,
      stepIndex: 0,
      playing: false,
      running: false,
      error: null,
      frameData: null,
      stereoFrameData: null,
      insetFrame: null,
      loadingFrame: false,
      workspaceTab: "studio",
      activeCamera: primaryCamera(slug, meta?.tags),
    });
    requestFrame();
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
  loadingSweep: false,
  sweepError: null,
  runLatencySweep: async () => {
    const s = get();
    set({ loadingSweep: true, sweepError: null });
    try {
      const pts = await api.sweep(s.activeScenario, [0, 20, 40, 60, 80, 100, 120], s.seed);
      set({ sweepData: pts, loadingSweep: false });
    } catch (err) {
      set({ sweepData: [], loadingSweep: false, sweepError: errorMessages(err) });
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
    if (opts?.scenario && get().scenarios.some((d) => d.slug === opts.scenario)) applyScenario(opts.scenario);
    if (opts?.shape) set({ shapePreset: opts.shape });
    if (opts?.seed != null) set({ seed: opts.seed, seedTouched: true });
    // A scenario in the address is asked for by name; else the server may have a saved run.
    const signal = latestRun.start();
    set({ running: true });
    try {
      const saved = opts?.scenario ? null : await api.savedRun();
      // The list says which cell is the built-in one.
      if (saved) await cells;
      if (!signal.aborted) {
        if (saved) showWithItsSettings(saved);
        else await get().runSimulation();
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
  if (s.selected === prev.selected || cellOfShownRun) return;
  const { workspaceTab, runSimulation } = useGuidanceStore.getState();
  latestCompare.stop();
  useGuidanceStore.setState({ error: null, compareData: null, compareError: null, loadingCompare: false });
  if (workspaceTab === "studio") void runSimulation();
});

/** What differs between the run on screen and the run that the page would start now. */
export type StaleReason = "scenario" | "saved" | "settings" | "cell";

/**
 * Why the run on screen is not what a run would give now, or null if it is. The scenario, the seed
 * and the cell are those of its log. All other settings follow from what the page asked for to
 * get this run. A run that the page got in another way, as from the Vision Lab, is out of date: no
 * run with the settings on screen gives it. So is a saved run that the server cannot draw or
 * calls not repeatable.
 */
export function staleReason(
  g: GuidanceState,
  c: Pick<ReturnType<typeof useCellStore.getState>, "selected" | "list">,
): StaleReason | null {
  if (!g.runData) return null;
  const { log, run_id } = g.runData;
  const custom = g.activeCustomConfig;
  const next = custom ? { scenario: custom.id, seed: custom.seed } : scenarioRequest(g);
  if (log.scenario_id !== next.scenario) return "scenario";
  if (g.runData.no_scene !== undefined || g.runData.no_repeat?.length) return "saved";
  const known = g.made?.runId === run_id && g.made.asked === nextRun(g);
  if (!known || (next.seed != null && next.seed !== log.seed)) return "settings";
  // By the cell it is drawn in: that of a saved log may have another name now.
  return ranInChosenCell(g.runData.cell?.id ?? log.cell, c.selected, c.list) ? null : "cell";
}

export function useStaleReason(): StaleReason | null {
  const selected = useCellStore((s) => s.selected);
  const list = useCellStore((s) => s.list);
  return useGuidanceStore((g) => staleReason(g, { selected, list }));
}
