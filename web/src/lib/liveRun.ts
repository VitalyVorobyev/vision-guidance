/**
 * Live run bookkeeping (backlog F33): the event reducer behind the budget readout and the
 * helper that grows a run on screen one batch of `step` events at a time. Pure; the Studio
 * holds no simulation logic (ADR 0005), these only count and append what the server streamed.
 */

import type { LiveStepEvent, LiveStartEvent, RunResponse, StageWallMs } from "../types/api";

export type LiveStatus = "connecting" | "running" | "done" | "stopped" | "failed";

/** The stage that cost the most in a step's perception + control. */
export type WorstStage = "understand" | "detect" | "track" | "control";

export interface WorstStep {
  step: number;
  simTimeS: number;
  /** Perception + control time of the step (ms). */
  ms: number;
  stage: WorstStage;
}

export interface LiveStats {
  status: LiveStatus;
  liveId: string;
  /** Planned number of steps. */
  nSteps: number;
  /** Steps received so far. */
  steps: number;
  cameraPeriodMs: number;
  /** Real-time factor so far (simulated seconds per wall second, at most 1). */
  rtf: number;
  /** Perception + control steps that exceeded the camera period. */
  overBudget: number;
  /** Steps that ran a perception stage (the ones the budget applies to). */
  perceptionSteps: number;
  worst: WorstStep | null;
  /** The latest step that ran perception: the bar of the readout. */
  last: { step: number; pipelineMs: number | null; renderMs: number | null; captureMs: number | null; over: boolean } | null;
  /** Wall time spent PNG-encoding frames so far (ms); reported apart from the pipeline. */
  encodeTotalMs: number;
  /** How far emission runs behind simulated time (ms). */
  lagMs: number;
  error?: string | undefined;
}

export function initialLiveStats(liveId: string): LiveStats {
  return {
    status: "connecting",
    liveId,
    nSteps: 0,
    steps: 0,
    cameraPeriodMs: 0,
    rtf: 1,
    overBudget: 0,
    perceptionSteps: 0,
    worst: null,
    last: null,
    encodeTotalMs: 0,
    lagMs: 0,
  };
}

export function onStart(stats: LiveStats, ev: Pick<LiveStartEvent, "n_steps" | "camera_period_ms">): LiveStats {
  return { ...stats, status: "running", nSteps: ev.n_steps, cameraPeriodMs: ev.camera_period_ms };
}

const WORST_STAGES: readonly WorstStage[] = ["understand", "detect", "track", "control"];

/** The most expensive of the perception + control stages of a step. */
export function dominantStage(t: StageWallMs | null | undefined): WorstStage {
  let best: WorstStage = "track";
  let bestMs = -1;
  for (const k of WORST_STAGES) {
    const v = t?.[k];
    if (v != null && v > bestMs) {
      best = k;
      bestMs = v;
    }
  }
  return best;
}

/** Fold one `step` event into the stats. */
export function reduceStep(stats: LiveStats, ev: LiveStepEvent): LiveStats {
  const { live, record } = ev;
  const hasPerception = live.pipeline_ms != null;
  const worse = hasPerception && (stats.worst == null || live.pipeline_ms! > stats.worst.ms);
  return {
    ...stats,
    steps: stats.steps + 1,
    cameraPeriodMs: live.camera_period_ms,
    rtf: live.rtf,
    lagMs: live.lag_ms,
    encodeTotalMs: live.encode_total_ms,
    overBudget: stats.overBudget + (live.over_budget ? 1 : 0),
    perceptionSteps: stats.perceptionSteps + (hasPerception ? 1 : 0),
    worst: worse
      ? {
          step: record.step,
          simTimeS: record.sim_time_s,
          ms: live.pipeline_ms!,
          stage: dominantStage(record.stage_wall_ms),
        }
      : stats.worst,
    last:
      hasPerception || record.stage_wall_ms?.capture != null
        ? {
            step: record.step,
            pipelineMs: live.pipeline_ms,
            renderMs: live.render_ms,
            captureMs: record.stage_wall_ms?.capture ?? null,
            over: live.over_budget,
          }
        : stats.last,
  };
}

/** Segments of the budget bar as fractions of its span, and where the camera period falls. */
export interface BudgetBar {
  /** Total span of the bar (ms): twice the camera period, or more for a longer step. */
  spanMs: number;
  pipelinePct: number;
  /** Simulator cost (render, or the unsplit capture block), drawn muted after the pipeline. */
  simulatorPct: number;
  periodPct: number;
  over: boolean;
}

export function budgetBar(last: LiveStats["last"], periodMs: number): BudgetBar {
  const pipeline = last?.pipelineMs ?? 0;
  const simulator = last?.renderMs ?? last?.captureMs ?? 0;
  const span = Math.max(2 * periodMs, pipeline + simulator, 1);
  return {
    spanMs: span,
    pipelinePct: (100 * pipeline) / span,
    simulatorPct: (100 * simulator) / span,
    periodPct: (100 * periodMs) / span,
    over: last?.over ?? false,
  };
}

/** `1.00×`, or `0.87×` when the host cannot keep up. */
export function formatRtf(rtf: number): string {
  return `${rtf.toFixed(2)}×`;
}

/**
 * The run on screen grown by a batch of `step` events: the log steps, the 3D arm key frames
 * and the packed link poses. A new object (the stores compare by identity); the skeleton's
 * static scene is shared.
 */
export function appendSteps(run: RunResponse, events: readonly LiveStepEvent[]): RunResponse {
  if (events.length === 0) return run;
  const frames = run.link_frames;
  return {
    ...run,
    log: { ...run.log, steps: [...run.log.steps, ...events.map((e) => e.record)] },
    link_keyframes: [...run.link_keyframes, ...events.map((e) => e.link_keyframe)],
    ...(frames
      ? { link_frames: { ...frames, samples: [...frames.samples, ...events.map((e) => e.link_sample)] } }
      : {}),
  };
}
