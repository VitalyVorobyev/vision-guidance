/**
 * Per-stage wall time of a run (`StepRecord.stage_wall_ms`): the summary the Inspector shows
 * and the stacked series of the timeline plot. The numbers are measured on the host that
 * computed the run; they are not simulated time.
 */

import { seriesColour, type Series } from "@vitavision/charts";
import type { StageWallMs } from "../types/api";

export const STAGES = ["render", "understand", "detect", "track", "capture", "control"] as const;
export type StageName = (typeof STAGES)[number];

export const STAGE_LABEL: Record<StageName, string> = {
  render: "Render",
  understand: "Understand",
  detect: "Detect",
  track: "Track",
  capture: "Capture (render + perception)",
  control: "Control",
};

/** The stages whose sum is the perception cost of one frame. */
const PERCEPTION: readonly StageName[] = ["understand", "detect", "track"];

export interface StageStat {
  stage: StageName;
  /** Steps that ran the stage. */
  n: number;
  p50: number;
  p95: number;
}

export interface TimingSummary {
  stages: StageStat[];
  /**
   * Perception plus control per frame (steps that ran a perception stage), the cost of a
   * deployed pipeline; `null` when perception is not split from the render (non-G7 runners).
   */
  pipeline: { n: number; p50Ms: number; p95Ms: number; hzPossible: number } | null;
  /** Render p95 (ms): simulator cost, absent from a deployed pipeline. */
  renderP95Ms: number | null;
  /** Camera frame rate of the scenario (Hz), when known. */
  cameraHz: number | null;
}

/** Nearest-rank percentile of an ascending list (the Rust side's definition). */
export function percentile(sorted: readonly number[], p: number): number {
  if (sorted.length === 0) return NaN;
  const rank = Math.min(sorted.length, Math.max(1, Math.ceil(p * sorted.length)));
  return sorted[rank - 1]!;
}

const asc = (v: number[]): number[] => v.sort((a, b) => a - b);

const valueOf = (t: StageWallMs | null | undefined, k: StageName): number | null => {
  const v = t?.[k];
  return v != null && Number.isFinite(v) ? v : null;
};

/** Perception + control of one step, or `null` when the step ran no perception stage. */
export function pipelineMs(t: StageWallMs | null | undefined): number | null {
  const parts = PERCEPTION.map((k) => valueOf(t, k)).filter((v): v is number => v != null);
  if (parts.length === 0) return null;
  return parts.reduce((a, b) => a + b, 0) + (valueOf(t, "control") ?? 0);
}

/** Per-stage p50/p95 and the achievable rate; `null` when the run carries no timing. */
export function summariseTiming(
  steps: readonly { stage_wall_ms?: StageWallMs | null }[],
  cameraFps?: number | null,
): TimingSummary | null {
  const stages: StageStat[] = [];
  for (const stage of STAGES) {
    const v = asc(steps.map((s) => valueOf(s.stage_wall_ms, stage)).filter((x): x is number => x != null));
    if (v.length > 0) stages.push({ stage, n: v.length, p50: percentile(v, 0.5), p95: percentile(v, 0.95) });
  }
  if (stages.length === 0) return null;
  const frames = asc(steps.map((s) => pipelineMs(s.stage_wall_ms)).filter((x): x is number => x != null));
  const split = !stages.some((s) => s.stage === "capture");
  const p95 = percentile(frames, 0.95);
  const pipeline =
    split && frames.length > 0
      ? { n: frames.length, p50Ms: percentile(frames, 0.5), p95Ms: p95, hzPossible: p95 > 0 ? 1000 / p95 : Infinity }
      : null;
  return {
    stages,
    pipeline,
    renderP95Ms: stages.find((s) => s.stage === "render")?.p95 ?? null,
    cameraHz: cameraFps != null && cameraFps > 0 ? cameraFps : null,
  };
}

/** One sentence: what rate the measured perception + control cost would allow. */
export function rateText(t: TimingSummary): string | null {
  if (!t.pipeline) return null;
  const hz = t.pipeline.hzPossible;
  const rate = Number.isFinite(hz) ? `${Math.round(hz)} Hz possible` : "no measurable cost";
  const cam = t.cameraHz != null ? `; camera ${t.cameraHz.toFixed(0)} Hz` : "";
  return `p95 ${t.pipeline.p95Ms.toFixed(1)} ms → ${rate}${cam}`;
}

const GROUPS: { name: string; stages: readonly StageName[] }[] = [
  { name: "Control", stages: ["control"] },
  { name: "Perception", stages: PERCEPTION },
  { name: "Capture (unsplit)", stages: ["capture"] },
  { name: "Render (simulator)", stages: ["render"] },
];

/** Per-step totals of each plotted group (absent stages count as 0 in the stack). */
export function groupTotals(step: { stage_wall_ms?: StageWallMs | null }): { name: string; ms: number }[] {
  return GROUPS.map((g) => ({
    name: g.name,
    ms: g.stages.reduce((a, k) => a + (valueOf(step.stage_wall_ms, k) ?? 0), 0),
  }));
}

/** Stacked bands of the groups over time (bottom to top: control, perception, capture, render). */
export function stackedSeries(steps: readonly { stage_wall_ms?: StageWallMs | null; sim_time_s: number }[]): Series[] {
  const per = steps.map(groupTotals);
  const used = GROUPS.map((_, gi) => per.some((p) => p[gi]!.ms > 0));
  const out: Series[] = [];
  let below = steps.map(() => 0);
  GROUPS.forEach((g, gi) => {
    if (!used[gi]) return;
    const upper = below.map((b, i) => b + per[i]![gi]!.ms);
    out.push({
      name: g.name,
      colour: seriesColour(out.length),
      points: steps.map((s, i) => ({ x: s.sim_time_s, y: upper[i]! })),
      band: { lower: below, upper, label: g.name },
    });
    below = upper;
  });
  return out;
}
