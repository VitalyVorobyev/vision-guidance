/**
 * G7 detect → track → follow: what the Studio says about a run at the playhead, shaped from
 * the runner's per-step `object_pose` record and report. Pure.
 *
 * Estimates and truth stay apart: detection candidates, the estimate trail and σ come from
 * perception and the filter; only the true trail reads the simulator's truth. Anything drawn
 * larger than it is carries its scale factor here, so the legend can state it.
 */

import type { Isometry3Json, ObjectDetectEvidence, RunResponse, StepRecord } from "../types/api";
import { TRACK_PHASE_COLOUR, finiteOrNaN, trackPhase } from "./objectFollow";

/** A detection's candidates stay on screen this long after it ran (s, simulated time). */
export const DETECT_HOLD_S = 0.6;
/** The 3σ position ellipsoid is drawn this many times larger than it is. */
export const SIGMA_SCALE = 5;
/** The camera-to-goal error vector is drawn this many times longer than it is. */
export const ERROR_SCALE = 10;

export type Vec3 = [number, number, number];

export type StoryPhase = "detect" | "track" | "follow";

/** Per step, the index of the latest step at or before it that ran a detection (-1: none yet). */
export function latestDetection(steps: readonly Pick<StepRecord, "object_pose">[]): Int32Array {
  const out = new Int32Array(steps.length);
  let last = -1;
  steps.forEach((s, k) => {
    if (s.object_pose?.detection) last = k;
    out[k] = last;
  });
  return out;
}

/** The detection step whose candidates are shown at step `k` (within `holdS`), or -1. */
export function shownDetection(
  steps: readonly Pick<StepRecord, "sim_time_s">[],
  latest: Int32Array,
  k: number,
  holdS = DETECT_HOLD_S,
): number {
  const d = latest[k] ?? -1;
  if (d < 0) return -1;
  return steps[k]!.sim_time_s - steps[d]!.sim_time_s <= holdS + 1e-9 ? d : -1;
}

/**
 * The story phase of a step: `detect` while there is no estimate, a detection is on screen or
 * the tracker is (re)detecting; `track` while the estimate is coasting or degraded, or the
 * controller is not following; `follow` otherwise.
 */
export function storyPhase(
  step: Pick<StepRecord, "object_pose" | "observation" | "command"> | undefined,
  detectionShown: boolean,
): StoryPhase {
  const phase = trackPhase(step);
  if (detectionShown || !step?.object_pose?.est_world_se3_object) return "detect";
  if (phase === "detecting" || phase === "ambiguous" || phase === "none") return "detect";
  if (phase !== "tracked" || step.command.status !== "tracking") return "track";
  return "follow";
}

/** Why a detection has no winner, or its decision margin. */
export function detectVerdict(ev: ObjectDetectEvidence): string {
  const m = ev.margin_misses;
  const margin = m != null ? `margin ${m}/${ev.min_margin_misses}` : "no runner-up";
  if (!ev.ambiguous) return `${ev.candidates.length} cand. · ${margin}`;
  return m != null && m < ev.min_margin_misses ? `ambiguous · ${margin}` : "ambiguous · fit unclear";
}

export interface StripCell {
  value: string;
  colour: string;
}

export interface StripReadout {
  phase: StoryPhase;
  detect: StripCell;
  track: StripCell;
  follow: StripCell;
}

const FOLLOW_COLOUR = "#10b981";
const HOLD_COLOUR = "#f59e0b";

const fmt = (v: number, d: number) => (Number.isFinite(v) ? v.toFixed(d) : "—");
/** Two decimals below 10, one above: the strip stays narrow during a large error. */
const fmt2 = (v: number) => fmt(v, Math.abs(v) < 10 ? 2 : 1);

/** The strip's three cells at step `k`: key number per phase, the current phase. */
export function stripReadout(run: RunResponse, latest: Int32Array, k: number): StripReadout {
  const steps = run.log.steps;
  const step = steps[k];
  const op = step?.object_pose;
  const d = latest[k] ?? -1;
  const shown = shownDetection(steps, latest, k) >= 0;
  const ev = d >= 0 ? steps[d]!.object_pose?.detect : null;

  const detect: StripCell = ev
    ? { value: detectVerdict(ev), colour: TRACK_PHASE_COLOUR[ev.ambiguous ? "ambiguous" : "detecting"] }
    : { value: d >= 0 ? "ran" : "searching", colour: TRACK_PHASE_COLOUR.detecting };

  const tp = trackPhase(step);
  const sg = op?.est_world_se3_object ? op.est_sigma_mm_deg : null;
  const sigma = sg ? `σ ${fmt(Math.hypot(sg[0], sg[1], sg[2]), 1)} mm` : "no estimate";
  const track: StripCell = {
    colour: TRACK_PHASE_COLOUR[tp],
    value:
      tp === "lost" || tp === "ambiguous" || (op?.coast_s ?? 0) > 0.1
        ? `${tp === "lost" ? "lost · " : ""}coast ${fmt(op?.coast_s ?? NaN, 2)} s · ${sigma}`
        : op?.inlier_ratio != null
          ? `${(op.inlier_ratio * 100).toFixed(0)} % inl. · ${sigma}`
          : sigma,
  };

  const rep = run.object_follow;
  const mm = finiteOrNaN(rep?.follow_pos_mm[k]);
  const deg = finiteOrNaN(rep?.follow_rot_deg[k]);
  const status = step?.command.status;
  const follow: StripCell =
    status === "tracking"
      ? { value: `${fmt2(mm)} mm · ${fmt2(deg)}°`, colour: FOLLOW_COLOUR }
      : { value: status ?? "—", colour: HOLD_COLOUR };

  return { phase: storyPhase(step, shown), detect, track, follow };
}

/** `iso · p` (rotation `[x, y, z, w]`, then translation). */
export function applyIso(iso: Isometry3Json, p: Vec3): Vec3 {
  const [x, y, z, w] = iso.rotation;
  const [px, py, pz] = p;
  // v' = v + 2w (q × v) + 2 q × (q × v)
  const cx = y * pz - z * py;
  const cy = z * px - x * pz;
  const cz = x * py - y * px;
  const ccx = y * cz - z * cy;
  const ccy = z * cx - x * cz;
  const ccz = x * cy - y * cx;
  const t = iso.translation;
  return [px + 2 * (w * cx + ccx) + t[0], py + 2 * (w * cy + ccy) + t[1], pz + 2 * (w * cz + ccz) + t[2]];
}

/**
 * The path of `pointObj` (object frame, m) under per-step poses: one point per step from the
 * first step with a pose (`first`), gaps held at the last pose. Null when no step has one.
 */
export function posePath(poses: readonly (Isometry3Json | null | undefined)[], pointObj: Vec3): { points: Vec3[]; first: number } | null {
  const first = poses.findIndex((p) => p != null);
  if (first < 0) return null;
  let last = poses[first]!;
  const points = poses.slice(first).map((p) => applyIso((last = p ?? last), pointObj));
  return { points, first };
}

/** Semi-axes (m) of the drawn 3σ position ellipsoid: per world axis, 3σ × `SIGMA_SCALE`. */
export function sigmaRadii(sigmaMmDeg: readonly number[], scale = SIGMA_SCALE): Vec3 {
  const r = (i: number) => Math.max(1e-5, (3 * (sigmaMmDeg[i] ?? 0) * scale) / 1000);
  return [r(0), r(1), r(2)];
}

/** End point of the vector `from → to` drawn `scale` times longer. */
export function scaledEnd(from: readonly number[], to: readonly number[], scale = ERROR_SCALE): Vec3 {
  return [0, 1, 2].map((i) => from[i]! + (to[i]! - from[i]!) * scale) as Vec3;
}

/**
 * Corners (camera frame, m) of the image rectangle `rectFrac` `[u0, v0, u1, v1]` (fractions of
 * the image) at `depth` in front of the lens, from the camera's border rays on `z = 1`
 * (flat `[x, y, 1, …]`). Pinhole approximation: the rays' bounding box spans the image.
 */
export function occluderCorners(borderRays: readonly number[], rectFrac: readonly number[], depth: number): Vec3[] {
  let x0 = Infinity;
  let x1 = -Infinity;
  let y0 = Infinity;
  let y1 = -Infinity;
  for (let i = 0; i + 2 < borderRays.length; i += 3) {
    x0 = Math.min(x0, borderRays[i]!);
    x1 = Math.max(x1, borderRays[i]!);
    y0 = Math.min(y0, borderRays[i + 1]!);
    y1 = Math.max(y1, borderRays[i + 1]!);
  }
  const x = (u: number) => (x0 + (x1 - x0) * u) * depth;
  const y = (v: number) => (y0 + (y1 - y0) * v) * depth;
  const [u0, v0, u1, v1] = rectFrac as [number, number, number, number];
  return [
    [x(u0), y(v0), depth],
    [x(u1), y(v0), depth],
    [x(u1), y(v1), depth],
    [x(u0), y(v1), depth],
  ];
}
