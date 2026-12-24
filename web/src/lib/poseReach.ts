import type { McRecord, McSummary, PoseReachMetrics, RunSummary } from "../types/api";

/**
 * One colour per guidance law, used everywhere (3D paths, curves, table headers, basin panels).
 * Chosen to stay distinguishable on light and dark themes and not to collide with the
 * amber/emerald status colours.
 */
const LAW_COLOURS: Record<string, string> = {
  look_then_move: "#8b5cf6",
  pbvs: "#0ea5e9",
  ibvs: "#f97316",
  hybrid_2_5d: "#10b981",
};
const FALLBACK = ["#ec4899", "#eab308", "#64748b", "#14b8a6"];

export function lawColour(law: string, index = 0): string {
  return LAW_COLOURS[law] ?? FALLBACK[index % FALLBACK.length]!;
}

/** Which body had to reach the goal and the error of the tool; `null` for a run with another goal. */
export function cameraGoalText(summary: RunSummary): string | null {
  const { tool_miss_if_goal_from_part_mm: mm, tool_miss_if_goal_from_part_deg: deg } = summary;
  if (mm == null || deg == null) return null;
  return (
    "The goal is a camera pose, so the camera is scored. For a goal given in part coordinates " +
    `the tool would miss by ${mm.toFixed(2)} mm and ${deg.toFixed(2)}° (not scored).`
  );
}

/** Law id plus estimator flag, e.g. a Monte Carlo variant key. */
export const variantKey = (law: string, estimator: boolean) => `${law}${estimator ? "+est" : ""}`;

export type Better = "low" | "high";

export interface MetricRowSpec {
  key: string;
  label: string;
  unit?: string;
  /** Which direction counts as better. Omitted: no "best" is marked (not a quality ordering). */
  better?: Better;
  /** Only laws that succeeded may be marked best (a failed run's short path is not good). */
  successOnly?: boolean;
  value: (m: PoseReachMetrics) => number | null;
}

const percent = (share: number | undefined) => (share == null ? null : share * 100);

export const METRIC_ROWS: MetricRowSpec[] = [
  { key: "pos", label: "Final position error", unit: "mm", better: "low", value: (m) => m.final_pos_err_mm },
  { key: "rot", label: "Final orientation error", unit: "°", better: "low", value: (m) => m.final_rot_err_deg },
  { key: "ttc", label: "Time to converge", unit: "s", better: "low", value: (m) => m.time_to_converge_s },
  { key: "path", label: "Path length", unit: "mm", better: "low", successOnly: true, value: (m) => m.path_length_mm },
  { key: "speed", label: "Peak speed", unit: "mm/s", value: (m) => m.peak_speed_mm_s },
  { key: "speed_limit", label: "Steps at the speed limit of a joint", unit: "%", value: (m) => percent(m.joint_limits?.steps_at_speed_limit_frac) },
  { key: "acceleration_limit", label: "Steps at the acceleration limit of a joint", unit: "%", value: (m) => percent(m.joint_limits?.steps_at_acceleration_limit_frac) },
];

/**
 * Indices of the best value in a row (ties all count). `null` values never win; with
 * `successOnly`, failed columns are excluded unless nobody succeeded.
 */
export function bestIndices(
  values: (number | null)[],
  success: boolean[],
  better: Better,
  successOnly = false,
  eps = 1e-9,
): number[] {
  const anySuccess = success.some(Boolean);
  const eligible = values
    .map((v, i) => ({ v, i }))
    .filter(({ v, i }) => v != null && Number.isFinite(v) && (!successOnly || !anySuccess || success[i]));
  if (eligible.length < 2) return []; // a lone value is not "best" of anything
  const target = better === "low" ? Math.min(...eligible.map((e) => e.v!)) : Math.max(...eligible.map((e) => e.v!));
  const scale = Math.max(1, Math.abs(target));
  return eligible.filter((e) => Math.abs(e.v! - target) <= eps * scale).map((e) => e.i);
}

export interface BasinPanel {
  key: string;
  law: string;
  useEstimator: boolean;
  label: string;
  successes: McRecord[];
  failures: McRecord[];
}

/** Group Monte Carlo records into one panel per (law, estimator) variant, in summary order. */
export function basinPanels(summary: McSummary[], records: McRecord[]): BasinPanel[] {
  return summary.map((s) => {
    const mine = records.filter((r) => r.law === s.law && r.use_estimator === s.use_estimator);
    return {
      key: variantKey(s.law, s.use_estimator),
      law: s.law,
      useEstimator: s.use_estimator,
      label: s.label,
      successes: mine.filter((r) => r.success),
      failures: mine.filter((r) => !r.success),
    };
  });
}

/** Counts of the distinct failure strings in a variant, most frequent first. */
export function failureModes(records: McRecord[], law: string, useEstimator: boolean): [string, number][] {
  const counts = new Map<string, number>();
  for (const r of records) {
    if (r.law !== law || r.use_estimator !== useEstimator || r.success) continue;
    // The first number differs per trial (the error it ended with); group on the wording.
    const k = (r.failure ?? "unspecified").replace(/-?\d+(\.\d+)?/, "…");
    counts.set(k, (counts.get(k) ?? 0) + 1);
  }
  return [...counts.entries()].sort((a, b) => b[1] - a[1]);
}

/** Rough wall-time estimate (seconds) from the measured release-build costs per trial-variant. */
export function expectedWaitS(synthetic: boolean, trials: number, variants: number): number {
  return trials * variants * (synthetic ? 0.115 : 0.005);
}

export function trialLimit(synthetic: boolean): number {
  return synthetic ? 60 : 500;
}
