import type {
  CompareResponse,
  McResponse,
  PoseCompareResponse,
  FrameResponse,
  RobotInfo,
  RunRequest,
  RunResponse,
  ScenarioDescriptor,
  SweepPoint,
} from "../types/api";

async function requestJson<T>(url: string, init?: RequestInit): Promise<T> {
  const res = await fetch(url, {
    headers: { "Content-Type": "application/json", ...init?.headers },
    ...init,
  });
  if (!res.ok) {
    const text = await res.text();
    throw new Error(text || `HTTP ${res.status}`);
  }
  return (await res.json()) as T;
}

export const api = {
  scenarios: () => requestJson<ScenarioDescriptor[]>("/api/scenarios"),

  robot: () => requestJson<RobotInfo>("/api/robot"),

  run: (req: RunRequest) =>
    requestJson<RunResponse>("/api/run", {
      method: "POST",
      body: JSON.stringify(req),
    }),

  comparePreset: (
    preset:
      | "e4_feedback_vs_open"
      | "e4_uncertainty_ablation"
      | "e3_ekf_vs_no_ekf"
      | "e2_coarse_vs_hybrid"
      | "e5_nominal_vs_calib_mismatch"
      | "active_view_vs_fixed"
      | "e0_pbvs_vs_ibvs"
      | "e0_calib_mismatch",
  ) =>
    requestJson<CompareResponse>("/api/compare", {
      method: "POST",
      body: JSON.stringify({ preset }),
    }),

  poseCompare: (body: RunRequest & { laws: string[] }) =>
    requestJson<PoseCompareResponse>("/api/pose-reach/compare", {
      method: "POST",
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

  frame: (runId: string, stepIndex: number, camera: "eih" | "ext") =>
    requestJson<FrameResponse>(`/api/runs/${encodeURIComponent(runId)}/frame/${stepIndex}?camera=${camera}`),
};
