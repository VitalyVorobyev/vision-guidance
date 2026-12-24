/**
 * G7 detect → track → follow: what the Studio says about a run at the playhead, shaped from
 * the runner's per-step `object_pose` record and report. Pure.
 *
 * Estimates and truth stay apart: detection candidates, the estimate trail and σ come from
 * perception and the filter; only the true trail reads the simulator's truth. Anything drawn
 * larger than it is carries its scale factor here, so the legend can state it.
 */

import type {
  ControllerStatus,
  Isometry3Json,
  ObjectDetectEvidence,
  RunResponse,
  SceneRunReport,
  SceneUnderstandingRecord,
  StaticViewStep,
  StepRecord,
} from "../types/api";
import { snapToCapture } from "./frameScheduler";
import { ROBOT_MASK_COLOUR, TRACK_PHASE_COLOUR, finiteOrNaN, isStaticCamera, trackPhase } from "./objectFollow";

/** A detection's candidates stay on screen this long after it ran (s, simulated time). */
export const DETECT_HOLD_S = 0.6;
/** The survey frame and its proposals stay on screen this long after the result arrived (s). */
export const UNDERSTAND_HOLD_S = 1;
/** The 3σ position ellipsoid is drawn this many times larger than it is. */
export const SIGMA_SCALE = 5;
/** The camera-to-goal error vector is drawn this many times longer than it is. */
export const ERROR_SCALE = 10;

export type Vec3 = [number, number, number];

export type StoryPhase = "understand" | "detect" | "track" | "follow";

/**
 * The robot follows its target, possibly slowed down to a speed limit (`ControllerStatus::is_following`
 * in `vg-core`).
 */
export function isFollowing(status: ControllerStatus | undefined): boolean {
  return status === "tracking" || status === "limit_saturated";
}

/** Per step, the index of the latest step at or before it for which `has` holds (-1: none yet). */
function latestWhere(steps: readonly Pick<StepRecord, "object_pose">[], has: (s: Pick<StepRecord, "object_pose">) => boolean): Int32Array {
  const out = new Int32Array(steps.length);
  let last = -1;
  steps.forEach((s, k) => {
    if (has(s)) last = k;
    out[k] = last;
  });
  return out;
}

/** Per step, the index of the latest step at or before it that ran a detection (-1: none yet). */
export const latestDetection = (steps: readonly Pick<StepRecord, "object_pose">[]) =>
  latestWhere(steps, (s) => Boolean(s.object_pose?.detection));

const sceneIndex = new WeakMap<object, Int32Array>();
/** Per step, the index of the latest step at or before it that carries a scene record (-1: none). */
export function latestScene(steps: readonly Pick<StepRecord, "object_pose">[]): Int32Array {
  let idx = sceneIndex.get(steps);
  if (!idx) sceneIndex.set(steps, (idx = latestWhere(steps, (s) => s.object_pose?.scene != null)));
  return idx;
}

/**
 * The scene step whose survey frame and proposals are on screen at step `k`: from its capture
 * until its result arrived plus `holdS`; -1 otherwise (always, for a run without a scene).
 */
export function shownScene(steps: readonly Pick<StepRecord, "object_pose" | "sim_time_s">[], k: number, holdS = UNDERSTAND_HOLD_S): number {
  const d = latestScene(steps)[k] ?? -1;
  const rec = d >= 0 ? steps[d]!.object_pose?.scene : undefined;
  return rec && steps[k]!.sim_time_s - steps[d]!.sim_time_s <= rec.modelled_latency_s + holdS + 1e-9 ? d : -1;
}

const captureIndex = new WeakMap<object, Int32Array>();
/** G8: per step, the index of the latest static-camera capture at or before it (-1: none yet). */
export function latestCapture(steps: readonly Pick<StepRecord, "object_pose">[]): Int32Array {
  let idx = captureIndex.get(steps);
  if (!idx) captureIndex.set(steps, (idx = latestWhere(steps, (s) => s.object_pose?.static_view?.captured === true)));
  return idx;
}

/**
 * G8: the static view of the capture that holds at step `k` (the latest one at or before it):
 * whether the robot hid the part on it, and how much of the model stayed visible.
 */
export function shownStaticView(steps: readonly Pick<StepRecord, "object_pose">[], k: number): StaticViewStep | undefined {
  const c = latestCapture(steps)[k] ?? -1;
  return c >= 0 ? steps[c]!.object_pose?.static_view : undefined;
}

/** G8: per step, whether the capture that holds there was blind (the part hidden by the robot). */
export function hiddenByRobot(steps: readonly Pick<StepRecord, "object_pose">[]): boolean[] {
  return steps.map((_, k) => shownStaticView(steps, k)?.blind === true);
}

/** Runs of steps hidden by the robot as time spans `[t0, t1]` (to the next step's time). */
export function hiddenSpans(steps: readonly Pick<StepRecord, "object_pose" | "sim_time_s">[]): [number, number][] {
  const hidden = hiddenByRobot(steps);
  const out: [number, number][] = [];
  hidden.forEach((h, k) => {
    if (!h) return;
    const t1 = steps[Math.min(k + 1, steps.length - 1)]!.sim_time_s;
    const last = out[out.length - 1];
    if (last && hidden[k - 1]) last[1] = t1;
    else out.push([steps[k]!.sim_time_s, t1]);
  });
  return out;
}

/** The capture step whose camera frame belongs at step `k`: the survey frame while it is held. */
export function frameStepFor(steps: readonly Pick<StepRecord, "object_pose" | "sim_time_s">[], k: number, stride: number | undefined): number {
  const held = shownScene(steps, k);
  return snapToCapture(held >= 0 ? held : k, stride);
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
 * The story phase of a step: `understand` while the survey result is pending (`understanding`);
 * `detect` while there is no estimate, a detection is on screen or
 * the tracker is (re)detecting; `track` while the estimate is coasting or degraded, or the
 * controller is not following; `follow` otherwise. A static camera's part hidden by the
 * robot (`hidden`, G8) is expected: the tool keeps being guided on the held estimate, so that
 * is still `follow` (the "Guide" phase) while the controller follows.
 */
export function storyPhase(
  step: Pick<StepRecord, "object_pose" | "observation" | "command"> | undefined,
  detectionShown: boolean,
  understanding = false,
  hidden = false,
): StoryPhase {
  if (understanding) return "understand";
  const phase = trackPhase(step);
  if (detectionShown || !step?.object_pose?.est_world_se3_object) return "detect";
  if (hidden && isFollowing(step.command.status)) return "follow";
  if (phase === "detecting" || phase === "ambiguous" || phase === "none") return "detect";
  if (phase !== "tracked" || !isFollowing(step.command.status)) return "track";
  return "follow";
}

/**
 * Why a detection has no winner, or the odds of its winner against the closest rival as powers of
 * ten. A log without the odds gives only the verdict.
 */
export function detectVerdict(ev: ObjectDetectEvidence): string {
  const min = ev.min_choice_log10_odds;
  const cand = `${ev.candidates.length} cand.`;
  if (min == null) return ev.ambiguous ? "ambiguous" : cand;
  const o = ev.choice_log10_odds;
  const odds = o != null ? `odds 10^${Math.floor(o)}, needs 10^${min}` : "no rival";
  if (!ev.ambiguous) return `${cand} · ${odds}`;
  switch (ev.refusal) {
    case "second_part":
      return "ambiguous · two equal parts";
    case "poses_tie":
      return `ambiguous · ${odds}${ev.needs_more_in_view ? " · edges that could decide are outside the image" : ""}`;
    case "fit_unclear":
      return `ambiguous · fit unclear${ev.needs_more_in_view ? " · too much outside the image" : ""}`;
    default:
      return ev.refusal ? `ambiguous · ${ev.refusal}` : "ambiguous";
  }
}

export interface StripCell {
  value: string;
  colour: string;
  /** Hover text. */
  title?: string;
  /** Small outlined tag after the value (a model's licence). */
  badge?: string;
}

export interface StripReadout {
  phase: StoryPhase;
  /** Cluttered scenes only (ADR 0017). */
  understand?: StripCell;
  /** The run's verdict on which part was found, scored against truth (cluttered scenes only). */
  score?: StripCell;
  /** G8: the robot hides the part from the static camera on the capture that holds (value: the reason). */
  hidden?: StripCell;
  /** G8: the last phase is "Guide" (the tool to its goal), not "Follow". */
  staticCamera?: boolean;
  detect: StripCell;
  track: StripCell;
  follow: StripCell;
}

const FOLLOW_COLOUR = "#10b981";
const HOLD_COLOUR = "#f59e0b";

const fmt = (v: number, d: number) => (Number.isFinite(v) ? v.toFixed(d) : "—");
/** Two decimals below 10, one above: the strip stays narrow during a large error. */
const fmt2 = (v: number) => fmt(v, Math.abs(v) < 10 ? 2 : 1);

/** Hypothesis count as `11.1k`. */
export const fmtHyp = (n: number) => (n >= 1000 ? `${(n / 1000).toFixed(1)}k` : String(n));

/**
 * A model version for one line: each `org/name@revision` part (joined by ` + ` when several
 * models were used) becomes `name@rev7`; anything else is kept. The full string stays in the
 * cell's title.
 */
export function shortModelVersion(version: string): string {
  return version
    .split(" + ")
    .map((v) => v.replace(/^(?:[^/@\s]+\/)?([^@\s]+)@([0-9a-f]{7})[0-9a-f]*$/, "$1@$2"))
    .join(" + ");
}

/** Who proposed the regions: the classical search, a simulation, or a model's frozen output. */
export function sceneSourceLabel(rec: Pick<SceneUnderstandingRecord, "source" | "proposals">): string {
  if (rec.source === "none") return "classical search";
  if (rec.source === "simulated") return "simulated proposals";
  const p = rec.proposals?.[0]?.proposal;
  return p ? `${p.provider} ${shortModelVersion(p.model_version)}` : "frozen proposals";
}

/** The Understand cell: source, outcome, modelled latency, hypotheses searched; provenance on hover. */
export function understandCell(rec: SceneUnderstandingRecord): StripCell {
  const p = rec.proposals?.[0]?.proposal;
  const outcome = rec.outcome === "found" ? "" : `${rec.outcome.replace("_", " ")} · `;
  return {
    value: `${sceneSourceLabel(rec)} · ${outcome}${fmt(rec.modelled_latency_s, 2)} s · ${fmtHyp(rec.hypotheses)} hyp`,
    colour: TRACK_PHASE_COLOUR[rec.outcome === "found" ? "tracked" : rec.outcome === "ambiguous" ? "ambiguous" : "lost"],
    title: p
      ? `${p.provider} · ${p.model_version} · licence ${p.license}`
      : "Classical search of the whole survey frame: no proposer, no model.",
    ...(rec.source === "frozen" && p ? { badge: p.license } : {}),
  };
}

const SCORE_TEXT: Record<NonNullable<SceneRunReport["score"]>, { text: string; colour: string }> = {
  found_correct: { text: "right part", colour: "#047857" },
  wrong_object: { text: "wrong part", colour: "#be123c" },
  wrong_pose: { text: "right part, wrong pose", colour: "#b45309" },
  ambiguous: { text: "ambiguous", colour: "#7e22ce" },
  not_found: { text: "not found", colour: "#be123c" },
};

/** The run-level verdict chip, with the error to the target when there is one. */
export function scoreCell(rep: SceneRunReport): StripCell | undefined {
  const t = rep.score ? SCORE_TEXT[rep.score] : undefined;
  if (!t) return undefined;
  const mm = rep.error_mm_deg?.[0];
  return {
    value: mm != null && rep.score !== "not_found" ? `${t.text} · ${fmt2(mm)} mm` : t.text,
    colour: t.colour,
    title: "Scored against the true target after the run (truth, not available to the robot).",
  };
}

/**
 * Colour factor (linear) of a distractor's finish: half as bright as the target, unless it is
 * the brighter twin, whose extra albedo is exaggerated ×3 so that it reads at a glance.
 */
export const instanceTint = (albedoScale: number) => (albedoScale > 1 ? 1 + 3 * (albedoScale - 1) : 0.5 * albedoScale);

/** The strip's cells at step `k`: key number per phase, the current phase. */
export function stripReadout(run: RunResponse, latest: Int32Array, k: number): StripReadout {
  const steps = run.log.steps;
  const step = steps[k];
  const op = step?.object_pose;
  const d = latest[k] ?? -1;
  const shown = shownDetection(steps, latest, k) >= 0;
  const ev = d >= 0 ? steps[d]!.object_pose?.detect : null;

  // The wrist camera moves before the first track only to look from another place.
  const moving = step?.command.status === "searching";
  const detect: StripCell = moving
    ? { value: "looks again from another place", colour: TRACK_PHASE_COLOUR.detecting }
    : ev
    ? { value: detectVerdict(ev), colour: TRACK_PHASE_COLOUR[ev.ambiguous ? "ambiguous" : "detecting"] }
    : { value: d >= 0 ? "ran" : "searching", colour: TRACK_PHASE_COLOUR.detecting };

  const tp = trackPhase(step);
  const sg = op?.est_world_se3_object ? op.est_sigma_mm_deg : null;
  const sigma = sg ? `σ ${fmt(Math.hypot(sg[0], sg[1], sg[2]), 1)} mm` : "no estimate";
  // G8: the static capture that holds here; blind when the robot hid too much of the part.
  const fol = run.object_follow;
  const staticCam = isStaticCamera(run);
  const view = staticCam ? shownStaticView(steps, k) : undefined;
  const blind = view?.blind === true;
  const visPct = view?.visible_fraction != null ? `${(view.visible_fraction * 100).toFixed(0)} % vis.` : null;
  // Blind: the reason is the cell's `hidden` tag, the value what the filter does meanwhile.
  const track: StripCell = blind
    ? { colour: ROBOT_MASK_COLOUR, value: `coast ${fmt(op?.coast_s ?? NaN, 2)} s · ${sigma}` }
    : {
        colour: TRACK_PHASE_COLOUR[tp],
        value:
          tp === "lost" || tp === "ambiguous" || (op?.coast_s ?? 0) > 0.1
            ? `${tp === "lost" ? "lost · " : ""}coast ${fmt(op?.coast_s ?? NaN, 2)} s · ${sigma}`
            : op?.inlier_ratio != null
              ? `${(op.inlier_ratio * 100).toFixed(0)} % inl. · ${(view?.n_masked ?? 0) > 0 && visPct ? `${visPct} · ` : ""}${sigma}`
              : sigma,
      };

  // G8 guides the tool frame: its error to the goal (truth) is the per-step record's own.
  const mm = finiteOrNaN(op?.static_view?.tool_err_mm ?? fol?.follow_pos_mm[k]);
  const deg = finiteOrNaN(op?.static_view?.tool_err_deg ?? fol?.follow_rot_deg[k]);
  const status = step?.command.status;
  const follow: StripCell =
    staticCam && fol?.static_guide?.guide === false
      ? { value: "measure only · robot parked", colour: HOLD_COLOUR }
      : isFollowing(status)
        ? { value: `${fmt2(mm)} mm · ${fmt2(deg)}°`, colour: FOLLOW_COLOUR }
        : { value: status ?? "—", colour: HOLD_COLOUR };

  const out: StripReadout = {
    phase: storyPhase(step, shown, shownScene(steps, k, 0) >= 0, blind),
    detect,
    track,
    follow,
  };
  if (staticCam) out.staticCamera = true;
  if (blind) {
    out.hidden = {
      value: view.blind_reason ?? "hidden by robot",
      colour: ROBOT_MASK_COLOUR,
      title: `Hidden by the robot: ${visPct ?? "too little"} of the model edges left after masking the predicted robot${
        view.n_masked != null ? ` (${view.n_masked} samples masked)` : ""
      }. No measurement: the filter coasts and the tool is guided on the held estimate.`,
    };
  }
  const rep = fol?.scene;
  if (rep) {
    const sc = latestScene(steps)[k] ?? -1;
    const rec = sc >= 0 ? steps[sc]!.object_pose?.scene : undefined;
    out.understand = rec ? understandCell(rec) : { value: "surveying", colour: TRACK_PHASE_COLOUR.detecting };
    const score = scoreCell(rep);
    if (score) out.score = score;
  }
  return out;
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
