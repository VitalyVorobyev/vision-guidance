import type {
  CellId,
  ChangeTaskResponse,
  CellList,
  CompareResponse,
  FrameCameraId,
  FrameResponse,
  JsonSchema,
  KeptSettings,
  L1SceneInspection,
  L1StudyCatalog,
  LiveStarted,
  LiveProposeRequest,
  LiveProposeResponse,
  McResponse,
  MlSidecarStatus,
  PoseCompareResponse,
  PreviewSceneResponse,
  ReadConfigResponse,
  RobotInfo,
  RunLearnedGuidanceRequest,
  RunRequest,
  RunResponse,
  ScenarioConfig,
  ScenarioDescriptor,
  ShownRun,
  StereoFrameResponse,
  SweepPoint,
  TaskChange,
  WorkpieceEntry,
} from "../types/api";
import { ApiRequestError, parseErrorBody } from "../lib/apiError";
import { DEMO } from "../lib/demo";
import { recorded } from "./recorded";

/** Throws `ApiRequestError` when the server refuses the request or does not answer. */
async function requestJson<T>(url: string, init?: RequestInit): Promise<T> {
  let res: Response;
  try {
    res = await fetch(url, {
      headers: { "Content-Type": "application/json", ...init?.headers },
      ...init,
    });
  } catch {
    throw new ApiRequestError(null, ["Cannot reach the Studio server. Check that vg-server is running."]);
  }
  if (!res.ok) throw new ApiRequestError(res.status, parseErrorBody(res.status, await res.text()));
  return (await res.json()) as T;
}

/** `id` as the server takes it in a body; `null`, the cell that the scenario names, is not sent. */
const inCell = (id: CellId | null) => (id ? { cell: id } : {});

/**
 * Every request that runs or draws something takes the cell it is for; `null` is the one that the scenario names.
 * The server ends a run when its request is aborted (`signal`) or the page is closed.
 */
const server = {
  scenarios: () => requestJson<ScenarioDescriptor[]>("/api/scenarios"),
  /** With those that the Studio does not offer. */
  allScenarios: () => requestJson<ScenarioDescriptor[]>("/api/scenarios?include=regression"),

  /** The built-in cells and those of the server's cell folder, which it reads again for this. */
  cells: () => requestJson<CellList>("/api/cells"),

  /** Every setting of a scenario with its explanation; the same for every scenario and cell. */
  scenarioSchema: () => requestJson<JsonSchema>("/api/scenario-schema"),

  scenarioConfig: (slug: string, cell: CellId | null) => {
    const query = cell ? `?${new URLSearchParams({ cell: cell.name, content_hash: cell.content_hash })}` : "";
    return requestJson<ScenarioConfig>(`/api/scenarios/${encodeURIComponent(slug)}/config${query}`);
  },

  robot: (cell: CellId | null) =>
    requestJson<RobotInfo>(
      cell
        ? `/api/cells/${encodeURIComponent(cell.name)}/${encodeURIComponent(cell.content_hash)}/robot`
        : "/api/robot",
    ),

  workpieces: () => requestJson<WorkpieceEntry[]>("/api/workpieces"),

  run: (req: RunRequest, signal: AbortSignal) =>
    requestJson<RunResponse>("/api/run", {
      method: "POST",
      signal,
      body: JSON.stringify(req),
    }),

  /** Register a live run; its steps then stream from `events_url` (Server-Sent Events). */
  live: (body: RunRequest | { config: ScenarioConfig; cell?: CellId }) =>
    requestJson<LiveStarted>("/api/live", { method: "POST", body: JSON.stringify(body) }),

  /** Stop a live run; the server frees it. Best effort: a run that already ended answers 404. */
  cancelLive: async (liveId: string): Promise<void> => {
    await fetch(`/api/live/${encodeURIComponent(liveId)}`, { method: "DELETE" }).catch(() => undefined);
  },

  /** A cached run as `POST /api/run` returned it (a finished live run). */
  runById: (runId: string) => requestJson<RunResponse>(`/api/runs/${encodeURIComponent(runId)}`),

  /** The run that the server was started with, or null. */
  savedRun: () => requestJson<ShownRun | null>("/api/saved-run"),

  runConfig: (config: ScenarioConfig, cell: CellId | null, signal: AbortSignal) =>
    requestJson<RunResponse>("/api/run-config", {
      method: "POST",
      signal,
      body: JSON.stringify({ config, ...inCell(cell) }),
    }),

  /**
   * The configuration in `text` as the server reads it: complete, but not validated. `text` is
   * JSON and goes out as written: parsing it here could already change a number. A setting that the
   * server does not know is refused, or left out with `ignoreUnknown`. `left_out` says what
   * an older configuration has and its run never used.
   */
  readConfig: (text: string, cell: CellId | null, ignoreUnknown = false) =>
    requestJson<ReadConfigResponse>("/api/read-config", {
      method: "POST",
      body: `{"config":${text}${cell ? `,"cell":${JSON.stringify(cell)}` : ""}${ignoreUnknown ? `,"ignore_unknown_fields":true` : ""}}`,
    }),

  /** `config` after `change`, not validated. `kept` is what the answer to the change before had in it. */
  changeTask: (config: ScenarioConfig, change: TaskChange, kept: KeptSettings, cell: CellId | null) =>
    requestJson<ChangeTaskResponse>("/api/change-task", {
      method: "POST",
      body: JSON.stringify({ config, change, kept, ...inCell(cell) }),
    }),

  previewScene: (config: ScenarioConfig, cell: CellId | null) =>
    requestJson<PreviewSceneResponse>("/api/preview-scene", {
      method: "POST",
      body: JSON.stringify({ config, ...inCell(cell) }),
    }),

  comparePreset: (
    preset:
      | "e4_feedback_vs_open"
      | "e3_ekf_vs_no_ekf"
      | "e2_coarse_vs_hybrid"
      | "e5_nominal_vs_calib_mismatch"
      | "contour_bound_mpc"
      | "stereo_vs_mono_pose_reach"
      | "stereo_vs_mono_glare"
      | "e0_pbvs_vs_ibvs"
      | "e0_calib_mismatch",
    cell: CellId | null,
    signal: AbortSignal,
  ) =>
    requestJson<CompareResponse>("/api/compare", {
      method: "POST",
      signal,
      body: JSON.stringify({ preset, ...inCell(cell) }),
    }),

  poseCompare: (body: RunRequest & { laws: string[] }, signal: AbortSignal) =>
    requestJson<PoseCompareResponse>("/api/pose-reach/compare", {
      method: "POST",
      signal,
      body: JSON.stringify(body),
    }),

  poseMonteCarlo: (
    body: RunRequest & {
      trials: number;
      base_seed?: number;
      laws?: string[];
      estimator?: "off" | "on" | "both";
    },
  ) =>
    requestJson<McResponse>("/api/pose-reach/monte-carlo", {
      method: "POST",
      body: JSON.stringify(body),
    }),

  sweep: (scenario: string, delays_ms: number[], seed?: number) =>
    requestJson<SweepPoint[]>("/api/sweep", {
      method: "POST",
      body: JSON.stringify({ scenario, delays_ms, seed }),
    }),

  frame: (runId: string, stepIndex: number, camera: FrameCameraId) =>
    requestJson<FrameResponse>(`/api/runs/${encodeURIComponent(runId)}/frame/${stepIndex}?camera=${camera}`),

  stereoFrame: (runId: string, stepIndex: number, rig: "eih" | "ext") =>
    requestJson<StereoFrameResponse>(
      `/api/runs/${encodeURIComponent(runId)}/stereo-frame/${stepIndex}?rig=${rig}`,
    ),

  mlStatus: () => requestJson<MlSidecarStatus>("/api/ml/status"),

  learnedStudies: () => requestJson<L1StudyCatalog[]>("/api/learned/studies"),

  learnedScene: (study: string, sceneId: string) =>
    requestJson<L1SceneInspection>(
      `/api/learned/studies/${encodeURIComponent(study)}/scenes/${encodeURIComponent(sceneId)}`,
    ),

  learnedPropose: (req: LiveProposeRequest) =>
    requestJson<LiveProposeResponse>("/api/learned/propose", {
      method: "POST",
      body: JSON.stringify(req),
    }),

  runLearnedGuidance: (req: RunLearnedGuidanceRequest, signal: AbortSignal) =>
    requestJson<RunResponse>("/api/learned/run-guidance", {
      method: "POST",
      signal,
      body: JSON.stringify(req),
    }),

};

/** The server, or in the hosted demo the recordings. */
export const api: typeof server = DEMO ? { ...server, ...(recorded as Partial<typeof server>) } : server;
