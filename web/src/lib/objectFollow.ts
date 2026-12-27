/**
 * G7 object following: what the Studio draws and plots from a run, shaped from the server's
 * `object_asset`, `object_follow` report and per-step `object_pose`. Pure. Nothing here
 * computes a metric: errors and statistics come from the Rust runner's report.
 */

import type { Band } from "@vitavision/charts";
import { cellKey } from "./cells";
import { runConfig, taskOf } from "./runFamily";
import { ownName } from "./runName";
import type {
  Isometry3Json,
  ObjectFollowGates,
  ObjectFollowReport,
  PoseErrorStats,
  ShownRun,
  StaticGuideReport,
  StepRecord,
} from "../types/api";

/**
 * What the tracker is doing at a step, for colour and the state band:
 * - `none`: no measurement has been delivered yet (no estimate to show),
 * - `detecting` / `tracked` / `degraded` / `lost`: the perception state of the latest measurement,
 * - `ambiguous`: the last detection could not tell symmetric poses apart (no state is reported).
 */
export type TrackPhase = "none" | "detecting" | "tracked" | "degraded" | "lost" | "ambiguous";

export const TRACK_PHASES: readonly TrackPhase[] = ["detecting", "tracked", "degraded", "lost", "ambiguous"];

export const TRACK_PHASE_COLOUR: Record<TrackPhase, string> = {
  none: "#94a3b8",
  detecting: "#38bdf8",
  tracked: "#22d3ee",
  degraded: "#f59e0b",
  lost: "#f43f5e",
  ambiguous: "#a855f7",
};

export const TRACK_PHASE_LABEL: Record<TrackPhase, string> = {
  none: "no measurement yet",
  detecting: "detecting",
  tracked: "tracked",
  degraded: "degraded",
  lost: "lost",
  ambiguous: "ambiguous",
};

/** Chart band tone of a phase (`@vitavision/ui` measurement tones); null draws no band. */
const PHASE_TONE: Record<TrackPhase, Band["tone"] | null> = {
  none: null,
  tracked: null,
  detecting: "signal",
  degraded: "warn",
  lost: "defect",
  ambiguous: "defect",
};

export function trackPhase(step: Pick<StepRecord, "object_pose" | "observation"> | undefined): TrackPhase {
  const op = step?.object_pose;
  if (!op) return "none";
  if (op.track_state) return op.track_state;
  if (step.observation.status === "ambiguous") return "ambiguous";
  return op.est_world_se3_object ? "lost" : "none";
}

export interface PhaseSpan {
  phase: TrackPhase;
  /** First step of the span. */
  from: number;
  /** Last step of the span (inclusive). */
  to: number;
  t0: number;
  /** Time where the span ends: the next span's first step, or the last step. */
  t1: number;
}

/** Runs of equal phase over the steps. */
export function phaseSpans(steps: readonly Pick<StepRecord, "object_pose" | "observation" | "sim_time_s">[]): PhaseSpan[] {
  const out: PhaseSpan[] = [];
  steps.forEach((s, k) => {
    const phase = trackPhase(s);
    const last = out[out.length - 1];
    if (last && last.phase === phase) {
      last.to = k;
      last.t1 = s.sim_time_s;
    } else {
      if (last) last.t1 = s.sim_time_s;
      out.push({ phase, from: k, to: k, t0: s.sim_time_s, t1: s.sim_time_s });
    }
  });
  return out;
}

/** Chart bands for the phases that are not healthy tracking (tracked and "none" draw nothing). */
export function phaseBands(spans: readonly PhaseSpan[]): Band[] {
  return spans.flatMap((s) => {
    const tone = PHASE_TONE[s.phase];
    if (tone == null || s.t1 <= s.t0) return [];
    // No label: the bands are narrow and the track-state strip above the plots names them.
    return [{ from: s.t0, to: s.t1, tone }];
  });
}

/** Steps whose capture ran a cold-start detection. */
export function detectionTimes(steps: readonly Pick<StepRecord, "object_pose" | "sim_time_s">[]): number[] {
  return steps.filter((s) => s.object_pose?.detection).map((s) => s.sim_time_s);
}

/** `null` (serde's NaN) and non-finite values as `NaN`, so a chart lifts the pen. */
export function finiteOrNaN(v: number | null | undefined): number {
  return v != null && Number.isFinite(v) ? v : NaN;
}

export interface FollowSeries {
  t: number[];
  followMm: number[];
  followDeg: number[];
  estMm: number[];
  estDeg: number[];
}

/** The report's per-step error series with gaps as `NaN`. */
export function followSeries(report: ObjectFollowReport): FollowSeries {
  const n = report.time_s.length;
  const pick = (v: readonly (number | null)[]) => Array.from({ length: n }, (_, i) => finiteOrNaN(v[i]));
  return {
    t: [...report.time_s],
    followMm: pick(report.follow_pos_mm),
    followDeg: pick(report.follow_rot_deg),
    estMm: pick(report.est_pos_mm),
    estDeg: pick(report.est_rot_deg),
  };
}

/**
 * G8 (ADR 0018): a static, eye-to-hand camera measures the part and guides the tool. Same
 * object-follow run family as G7; only G8 records a static camera in its config.
 */
export function isStaticCamera(run: Pick<ShownRun, "log" | "object_follow"> | null | undefined): boolean {
  return run?.object_follow?.static_guide != null || (run != null && taskOf(runConfig(run), "part_following")?.static_camera != null);
}

/**
 * "Part hidden by the robot at the end" of a static-camera (G8) run: scored on truth when the
 * log carries it (ADR 0018 amendment), else the tracker's own verdict from the predicted mask
 * (older logs), labelled as such.
 */
export function hiddenAtEnd(sg: Pick<StaticGuideReport, "hidden_at_end" | "true_hidden_at_end">): {
  hidden: boolean;
  onTruth: boolean;
  label: string;
} {
  const onTruth = sg.true_hidden_at_end != null;
  return {
    hidden: sg.true_hidden_at_end ?? sg.hidden_at_end,
    onTruth,
    label: onTruth ? "Hidden at the end (truth)" : "Hidden at the end (tracker's verdict)",
  };
}

/** The camera whose frames the object tracker used: the static camera on G8, else the wrist camera. */
export function trackerCamera(run: Pick<ShownRun, "log" | "object_follow"> | null | undefined): "eih" | "ext" {
  return isStaticCamera(run) ? "ext" : "eih";
}

/**
 * G8: what the robot hides from the static camera, in one colour everywhere: the predicted
 * robot outline and the masked edge samples in the image, the "hidden by robot" state in the
 * strip and on the timeline.
 */
export const ROBOT_MASK_COLOUR = "#a78bfa";

/** The gates recorded in the run's own config (all optional). */
export function objectFollowGates(run: ShownRun | null | undefined): ObjectFollowGates {
  return (run && taskOf(runConfig(run), "part_following")?.gates) ?? {};
}

/** The occluder window of the run's config, if it has one. */
export function occluderWindow(run: ShownRun | null | undefined): [number, number] | null {
  const o = run && taskOf(runConfig(run), "part_following")?.occluder;
  return o && typeof o.start_s === "number" && typeof o.end_s === "number" ? [o.start_s, o.end_s] : null;
}

/**
 * Per-step pose of an optional quantity, held over gaps so a frame tree always has one: the
 * last known pose, or before the first one the first one. `visible[k]` says whether step `k`
 * really had it. `null` when no step has one.
 */
export function heldPoses(
  steps: readonly StepRecord[],
  get: (s: StepRecord) => Isometry3Json | null | undefined,
): { poses: Isometry3Json[]; visible: boolean[] } | null {
  const raw = steps.map((s) => get(s) ?? null);
  const first = raw.find((p) => p != null);
  if (!first) return null;
  let last = first;
  const poses = raw.map((p) => (p ? (last = p) : last));
  return { poses, visible: raw.map((p) => p != null) };
}

/** Polylines as a flat list of segment end points (`a0, b0, a1, b1, …`), for one segments draw call. */
export function polylineSegments(polylines: readonly (readonly [number, number, number][])[]): [number, number, number][] {
  const out: [number, number, number][] = [];
  for (const pl of polylines) {
    for (let i = 0; i + 1 < pl.length; i++) out.push(pl[i]!, pl[i + 1]!);
  }
  return out;
}

/** Midpoint of the box around the true object positions over the run (world, metres). */
export function objectTravelCentre(steps: readonly Pick<StepRecord, "true_world_se3_object">[]): [number, number, number] | null {
  if (steps.length === 0) return null;
  const lo = [Infinity, Infinity, Infinity];
  const hi = [-Infinity, -Infinity, -Infinity];
  for (const s of steps) {
    s.true_world_se3_object.translation.forEach((v, a) => {
      lo[a] = Math.min(lo[a]!, v);
      hi[a] = Math.max(hi[a]!, v);
    });
  }
  return [(lo[0]! + hi[0]!) / 2, (lo[1]! + hi[1]!) / 2, (lo[2]! + hi[2]!) / 2];
}

/** `stats` if they come from a measurement: a report from before has zeros with `n` = 0. */
export const measuredStats = (stats: PoseErrorStats | undefined): PoseErrorStats | undefined =>
  stats && stats.n > 0 ? stats : undefined;

/** What a finished G7 run measured, kept to compare it with a run that differs in one switch. */
export interface FollowRecord {
  /** What the run is called: the user's own name, or its scenario. */
  scenario: string;
  /** All that a run must have in common with it to be compared, as text. */
  settings: string;
  /** The source of the proposals in a cluttered scene, as text; absent without one. */
  proposals: string | undefined;
  feedforward: boolean;
  fovGovernor: boolean;
  /** Absent if the run did not measure it. */
  follow?: PoseErrorStats | undefined;
  /** The true camera path, every `CAM_PATH_STRIDE`-th step (world, m), for a ghost in 3D. */
  camPath: [number, number, number][];
}

/** Steps between kept points of a recorded camera path. */
export const CAM_PATH_STRIDE = 4;

/** The run's switches as its own config recorded them. */
export function followSwitches(run: ShownRun): { feedforward: boolean; fovGovernor: boolean } {
  const f = taskOf(runConfig(run), "part_following")?.follow;
  return {
    feedforward: run.object_follow?.feedforward ?? f?.feedforward !== false,
    fovGovernor: f?.fov?.enabled === true,
  };
}

/**
 * What makes two runs comparable: their cell and all settings but the ones that they are compared
 * by, which are the two switches and the source of the proposals in a cluttered scene. The names of
 * the scenarios do not count.
 */
function comparedAs(run: ShownRun): { settings: string; proposals: string | undefined } {
  const { id: _id, custom_title: _title, task, ...others } = runConfig(run);
  const { scene, follow, ...spec } = taskOf({ task }, "part_following") ?? {};
  const { proposals, ...clutter } = scene ?? {};
  const { feedforward: _on, fov, ...tuning } = follow ?? {};
  const governor = { ...fov, enabled: undefined };
  return {
    settings: JSON.stringify([cellKey(run.log.cell), others, spec, scene ? clutter : null, tuning, governor]),
    proposals: scene ? JSON.stringify(proposals ?? null) : undefined,
  };
}

/** `history` with `run` in place of an earlier one of the same settings (unchanged when `run` is not an object-follow run). */
export function recordFollow(history: readonly FollowRecord[], run: ShownRun): readonly FollowRecord[] {
  const rep = run.object_follow;
  if (!rep) return history;
  const record: FollowRecord = {
    ...followSwitches(run),
    ...comparedAs(run),
    scenario: ownName(runConfig(run)) ?? run.log.scenario_id,
    follow: measuredStats(rep.follow),
    camPath: run.log.steps
      .filter((_, k) => k % CAM_PATH_STRIDE === 0)
      .map((s) => [...s.true_world_se3_cam.translation] as [number, number, number]),
  };
  const isSame = (r: FollowRecord) =>
    r.settings === record.settings &&
    r.proposals === record.proposals &&
    r.feedforward === record.feedforward &&
    r.fovGovernor === record.fovGovernor;
  return [...history.filter((r) => !isSame(r)), record];
}

/** The two cluttered showcases have one scene with different sources of proposals (ADR 0017). */
const SCENE_TWIN: Record<string, string> = {
  g7_clutter_classical: "g7_clutter_proposals",
  g7_clutter_proposals: "g7_clutter_classical",
};

/**
 * The run of the same cluttered scene with another source of proposals: its scenario and its record.
 * Before there is one, a showcase as it is names the other showcase to run.
 */
export function sceneCounterpart(
  history: readonly FollowRecord[],
  run: ShownRun,
): { slug: string; record: FollowRecord | null } | null {
  const { settings, proposals } = comparedAs(run);
  const { feedforward, fovGovernor } = followSwitches(run);
  const others = history.filter(
    (r) =>
      r.settings === settings &&
      r.proposals !== proposals &&
      r.feedforward === feedforward &&
      r.fovGovernor === fovGovernor,
  );
  const record = others[others.length - 1];
  if (record) return { slug: record.scenario, record };
  const slug = run.changes?.length ? undefined : SCENE_TWIN[run.log.scenario_id];
  return slug ? { slug, record: null } : null;
}

/** The recorded run of the same settings with feedforward the other way, if any. */
export function feedforwardCounterpart(history: readonly FollowRecord[], run: ShownRun): FollowRecord | null {
  const { settings, proposals } = comparedAs(run);
  const { feedforward, fovGovernor } = followSwitches(run);
  const other = history.find(
    (r) =>
      r.settings === settings &&
      r.proposals === proposals &&
      r.feedforward !== feedforward &&
      r.fovGovernor === fovGovernor,
  );
  return other ?? null;
}

/**
 * The filter's own 1σ per step as one number each for position (mm) and rotation (deg): the
 * root sum of squares of the per-axis σ, i.e. the RMS error a consistent filter would show.
 * `NaN` on steps without an estimate.
 */
export function sigmaNorms(steps: readonly Pick<StepRecord, "object_pose">[]): { posMm: number[]; rotDeg: number[] } {
  const posMm: number[] = [];
  const rotDeg: number[] = [];
  for (const s of steps) {
    const sg = s.object_pose?.est_world_se3_object ? s.object_pose.est_sigma_mm_deg : null;
    posMm.push(sg ? Math.hypot(sg[0], sg[1], sg[2]) : NaN);
    rotDeg.push(sg ? Math.hypot(sg[3], sg[4], sg[5]) : NaN);
  }
  return { posMm, rotDeg };
}
