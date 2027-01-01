import type { Band, Marker } from "@vitavision/charts";
import type { RecoveryEventKind, RunSummary, ScenarioConfig, ScenarioDescriptor, ShownRun, StopCause } from "../types/api";
import { controllerOf, fidelityOf, runConfig, runFamily } from "./runFamily";

/** Pass/fail limits recorded in the run's own config. Every field is optional. */
export interface RunGates {
  crossTrackRmsMm?: number | undefined;
  standoffRmsMm?: number | undefined;
  finalStandoffMm?: number | undefined;
  yawRmsDeg?: number | undefined;
  normalRmsDeg?: number | undefined;
  tiltRmsDeg?: number | undefined;
  finalPosMm?: number | undefined;
  /** Limits over the last 0.3 s before the scenario takes the observation away. */
  crossTrackBeforeEventMm?: number | undefined;
  yawBeforeEventDeg?: number | undefined;
  /** Why the run has to stop, in words. */
  expectStopped?: string | undefined;
  manipulabilityGuard?: number | undefined;
}

const num = (v: unknown): number | undefined =>
  typeof v === "number" && Number.isFinite(v) ? v : undefined;

/** The verdict of a run, with what it does not cover. */
export function verdictText(summary: Pick<RunSummary, "success" | "stop_not_judged">): string {
  if (!summary.success) return "failed";
  return summary.stop_not_judged ? "passed, time of the stop not judged" : "passed";
}

/** Whether a run passed: every limit of its `gate`, and what the report of its task judges. */
export function runPassed(run: ShownRun): boolean {
  const reported = [run.pose_reach?.metrics, run.object_follow].every((r) => !r?.failure_reasons.length);
  return run.log.summary.success && reported;
}

/** The reasons of a stop, as the reports name them. */
export const STOP_CAUSE_TEXT: Record<StopCause, string> = {
  observation_lost: "lost observations",
  robot_state_lost: "lost robot states",
  calibration_fault: "a calibration fault",
  acquisition_timeout: "a target that was not found",
  clock_fault: "a clock fault",
  no_path: "a missing path",
};

/** The seed of a run. One that the page cannot hold exactly is not shown as another number. */
export function seedText(seed: number): string {
  return Number.isSafeInteger(seed) ? String(seed) : `above ${Number.MAX_SAFE_INTEGER}`;
}

export function gatesOf(run: ShownRun | null): RunGates {
  const cfg = (run && runConfig(run)) as
    | {
        gate?: Record<string, unknown>;
        task?: { contour?: { dls?: { manipulability_threshold?: unknown } } };
      }
    | null;
  const g = cfg?.gate;
  return {
    crossTrackRmsMm: num(g?.max_cross_track_rms_mm),
    standoffRmsMm: num(g?.max_standoff_rms_mm),
    finalStandoffMm: num(g?.max_final_standoff_mm),
    yawRmsDeg: num(g?.max_yaw_rms_deg),
    normalRmsDeg: num(g?.max_normal_rms_deg),
    tiltRmsDeg: num(g?.max_tilt_rms_deg),
    finalPosMm: num(g?.max_final_pos_mm),
    crossTrackBeforeEventMm: num(g?.max_cross_track_before_event_mm),
    yawBeforeEventDeg: num(g?.max_yaw_before_event_deg),
    expectStopped: STOP_CAUSE_TEXT[g?.expect_stopped as StopCause],
    manipulabilityGuard: num(cfg?.task?.contour?.dls?.manipulability_threshold),
  };
}

/** Whether no wrist pair guides a planar contour run; as `ScenarioConfig::height_is_declared`. */
export function heightIsDeclared(run: ShownRun): boolean {
  const cfg = runConfig(run);
  return (
    runFamily(run) === "contour" &&
    controllerOf(cfg) !== "pbvs" &&
    controllerOf(cfg) !== "ibvs" &&
    (fidelityOf(cfg) === "analytical" || !["wrist_stereo", "dual_stereo"].includes(cfg.stereo_rig ?? "mono"))
  );
}

/**
 * Share of the steps with a usable observation (%), absent for an open-loop run: its controller
 * uses none. The log of an older version has 100 there.
 */
export function trackingCoverage(run: Pick<ShownRun, "log" | "config">): number | undefined {
  const openLoop = controllerOf(runConfig(run)) === "open_loop_baseline" && runFamily(run) === "contour";
  return openLoop ? undefined : (run.log.summary.tracking_coverage_pct ?? undefined);
}

/** A replay of recorded images moves no joint. Its configuration names no scenario. */
export const isReplay = (run: Pick<ShownRun, "log">): boolean =>
  (run.log.config as Partial<ScenarioConfig> | null)?.id == null;

/**
 * Distance of the joints to their limits (rad) from a step or the summary of `run`, absent in a
 * replay. The log of an older version has pi there.
 */
export const jointMargin = (
  run: Pick<ShownRun, "log">,
  from: { min_joint_margin_rad?: number },
): number | undefined => (isReplay(run) ? undefined : (from.min_joint_margin_rad ?? undefined));

export interface TimelineEvent {
  id: string;
  label: string;
  t0: number;
  t1: number | null;
  tone: "warn" | "normal" | "defect" | "muted";
}

const RECOVERY_TONE: Record<RecoveryEventKind, TimelineEvent["tone"]> = {
  tier2_local_recovered: "normal",
  tier3_global_proposal_accepted: "normal",
  tier3_global_proposal_rejected: "defect",
  safe_stop_latched: "defect",
  seam_locked: "normal",
  overhead_coarse_localized: "normal",
  cross_sensor_calibration_fault: "defect",
  stereo_pitch_fault: "defect",
  image_without_pose: "warn",
};

/** Server-declared events (disturbance, dropout) plus recovery events found in step records. */
export function timelineEvents(run: ShownRun | null): TimelineEvent[] {
  if (!run) return [];
  const out: TimelineEvent[] = [];
  (run.events ?? []).forEach((e, i) => {
    out.push({
      id: `srv-${i}`,
      label: e.label || e.kind,
      t0: e.t_start_s,
      t1: e.t_end_s,
      tone: "warn",
    });
  });
  for (const s of run.log.steps) {
    const ev = s.recovery_event;
    if (!ev) continue;
    out.push({
      id: `rec-${s.step}`,
      label: ev.detail ? `${ev.kind.replace(/_/g, " ")}: ${ev.detail}` : ev.kind.replace(/_/g, " "),
      t0: s.sim_time_s,
      t1: null,
      tone: RECOVERY_TONE[ev.kind] ?? "muted",
    });
  }
  const ttc = run.pose_reach?.metrics.time_to_converge_s;
  if (ttc != null) {
    out.push({ id: "converged", label: "Within tolerance for good", t0: ttc, t1: null, tone: "normal" });
  }
  return out.sort((a, b) => a.t0 - b.t0);
}

export function chartOverlays(events: TimelineEvent[]): { bands: Band[]; markers: Marker[] } {
  const bands: Band[] = [];
  const markers: Marker[] = [];
  for (const e of events) {
    if (e.t1 != null && e.t1 > e.t0) bands.push({ from: e.t0, to: e.t1, tone: e.tone, label: e.label });
    else markers.push({ position: e.t0, tone: e.tone, label: `${e.label} (${e.t0.toFixed(2)} s)` });
  }
  return { bands, markers };
}

/** Nearest step to a sim time (steps are uniformly spaced and sorted). */
export function stepAtTime(run: ShownRun, t: number): number {
  const steps = run.log.steps;
  if (steps.length < 2) return 0;
  const t0 = steps[0]!.sim_time_s;
  const dt = steps[1]!.sim_time_s - t0;
  const i = Math.round((t - t0) / (dt > 0 ? dt : 0.01));
  return Math.max(0, Math.min(steps.length - 1, i));
}

/** Scenario metadata for the run on screen, falling back to the selected scenario. */
export function scenarioMeta(
  scenarios: ScenarioDescriptor[],
  run: ShownRun | null,
  selected: string,
): ScenarioDescriptor | undefined {
  const id = run?.log.scenario_id ?? selected;
  return scenarios.find((s) => s.id === id || s.slug === id);
}

/** Group key when the server does not provide `experiment`: the slug prefix, e.g. "e4" -> "E4". */
export function experimentOf(s: ScenarioDescriptor): string {
  return s.experiment ?? (s.slug.split("_")[0] ?? "other").toUpperCase();
}
